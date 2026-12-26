/* ESP32-S3 repeater CPU override. Keep the boot PLL running and never retune it
 * under USB or Wi-Fi. All PLL CPU rates use an 80 MHz APB.
 * Register and trim reference: ESP-IDF v5.5.1, esp32s3/{rtc_init,rtc_clk}.c,
 * soc/regi2c_dig_reg.h and esp32s3.rom.ld. No SDK runtime dependencies. */
#include "mc_cpu_freq.h"
#if MC_HAS_CPU_FREQ
#include "mc_consts.h"
#include "mc_hal.h"

#define PLL_480       (1u << 2)
#define CLK_PLL       (1u << 10)
#define LDO_MASK      (63u << 13)
#define TRIM_RTC      4u
#define TRIM_DIG      6u
#define HOP_PAUSE     (1u << 25)
#define HOP_BUSY      (1u << 31)

#ifdef MC_CPU_FREQ_TEST
/* The console suite substitutes registers and ROM calls, never physical clocks. */
extern volatile u32 cpu_test_sys, cpu_test_per, cpu_test_ldo, cpu_test_efuse[];
extern volatile u32 cpu_test_hop, cpu_test_busy;
extern volatile u32 cpu_test_reset, cpu_test_request;
#define RESET_CAUSE   cpu_test_reset
#define reboot_request cpu_test_request
extern u32 cpu_test_ticks, cpu_test_trim[], cpu_test_stuck;
#define HOP_CTRL      cpu_test_hop
#define HOP_STATUS    cpu_test_busy
static bool ble_running(void) { return true; }
#define SYSCLK        cpu_test_sys
#define CPU_PER       cpu_test_per
#define LDO           cpu_test_ldo
#define EFUSE(off)    cpu_test_efuse[((off) - 0x50u) / 4u]
static u32 trim_read(u32 reg) { return cpu_test_trim[reg]; }
static void trim_write(u32 reg, u32 value) {
    if (reg != cpu_test_stuck) cpu_test_trim[reg] = value;
}
static u32 lock_clock(void) { return 0u; }
static void unlock_clock(u32 ps) { (void)ps; }
static void update_ticks(u32 mhz) { cpu_test_ticks = mhz; }
static void settle(void) {}
#else
#define REG32(addr)   (*(volatile u32 *)(uintptr_t)(addr))
#define SYSCLK        REG32(0x600C0060u)
#define RESET_CAUSE   (REG32(0x60008038u) & 63u)
static volatile u32 reboot_request __attribute__((section(".noinit")));
#define CPU_PER       REG32(0x600C0010u)
#define LDO           REG32(0x600081FCu)
#define EFUSE(off)    REG32(0x60007000u + (off))
#define HOP_CTRL      REG32(0x6000E0C4u)
#define HOP_STATUS    REG32(0x6000E168u)
static bool ble_running(void) {
    extern u32 g_s3_ble_running __attribute__((weak));
    volatile u32 *running = mc_weak_ptr(&g_s3_ble_running);
    return running && *running;
}
typedef u8   (*read_mask_fn)(u8, u8, u8, u8, u8);
typedef void (*write_mask_fn)(u8, u8, u8, u8, u8, u8);
typedef void (*rom_u32_fn)(u32);
/* ROM lies outside the reach of Xtensa call8. Force an indirect callx8. */
#define ROM_FN(type, addr) ((type)mc_weak_ptr((void *)(uintptr_t)(addr)))
static u32 trim_read(u32 reg) {
    return ROM_FN(read_mask_fn, 0x40005D54u)(0x6Du, 1u, reg, 4u, 0u);
}
static void trim_write(u32 reg, u32 value) {
    ROM_FN(write_mask_fn, 0x40005D6Cu)(0x6Du, 1u, reg, 4u, 0u, value);
}
static void settle(void) { ROM_FN(rom_u32_fn, 0x40000600u)(40u); }
static void update_ticks(u32 mhz) {
    __asm__ volatile ("memw" ::: "memory");
    ROM_FN(rom_u32_fn, 0x40001A4Cu)(mhz);
}
/* Single core. Keep the BLE ISR out of the analog bus and timer update. */
static u32 lock_clock(void) {
    u32 ps;
    __asm__ volatile ("rsil %0, 3" : "=a"(ps) :: "memory");
    return ps;
}
static void unlock_clock(u32 ps) {
    /* Preserve OWB and CALLINC across the intervening ROM calls. */
    u32 current;
    __asm__ volatile ("rsr %0, ps" : "=a"(current) :: "memory");
    current = (current & ~15u) | (ps & 15u);
    __asm__ volatile ("memw\n\twsr %0, ps\n\trsync" :: "a"(current) : "memory");
}
#endif

typedef struct { u32 rtc, dig; } Bias;
/* Nonzero while 240 MHz trim is active or waiting for the BLE bus to clear. */
static Bias normal_bias;
static bool wifi_awake;
static u32 fixed_mhz;

u32 mc_cpu_freq_mode(void) { return fixed_mhz; }

static int signed_trim(u32 field, u32 sign) {
    int mag = (int)(field & (sign - 1u));
    return (field & sign) ? -mag : mag;
}

/* S3 PVT scheme 1. Find the digital code capped at 1.30 V, then match the
 * RTC regulator to within 25 mV below it. Voltages are in 0.1 mV units. */
static Bias bias_240(void) {
    u32 major = EFUSE(0x6C) & 3u, minor = (EFUSE(0x50) >> 24) & 7u;
    u32 lo = EFUSE(0x54), hi = EFUSE(0x58);
    u32 hvt = (hi >> 11) & 31u;
    if (!hvt || !(major > 1u || minor == 1u || (major == 1u && minor >= 2u)))
        return (Bias){28u, 28u};
    int dig20 = 10841 + 20 * signed_trim(hi >> 3, 128u);
    int rtc20 = 10181 + 20 * signed_trim((lo >> 27) | (hi << 5), 128u);
    int dstep = 211 + signed_trim(lo >> 20, 64u);
    int rstep = 198 + signed_trim(lo >> 13, 64u);
    int dig = 15, rtc = 15;
    while (dig < 31 && dig20 + (dig - 20) * dstep < 13000) ++dig;
    if ((int)hvt + 3 < dig) dig = (int)hvt + 3;
    int target = dig20 + (dig - 20) * dstep - 250;
    while (rtc < 31 && rtc20 + (rtc - 20) * rstep < target) ++rtc;
    return (Bias){(u32)rtc, (u32)dig};
}

static bool set_bias(Bias bias) {
    trim_write(TRIM_RTC, bias.rtc);
    trim_write(TRIM_DIG, bias.dig);
    settle();
    return trim_read(TRIM_RTC) == bias.rtc && trim_read(TRIM_DIG) == bias.dig;
}

static bool restore_bias(void) {
    if (!normal_bias.dig) return true;
    if (!set_bias(normal_bias)) return false;
    normal_bias = (Bias){0u, 0u};
    return true;
}

u32 hal_cpu_freq_get(void) {
#ifndef MC_CPU_FREQ_TEST
    if (hal_is_sim()) return 0u;
#endif
    u32 sys = SYSCLK & 0xFFFu;
    if (sys == 0u) return 40u;
    if (sys == 3u) return 10u;
    if (sys != CLK_PLL) return 0u;
    u32 per = CPU_PER;
    switch (per & 3u) {
        case 0u: return 80u;
        case 1u: return 160u;
        case 2u: return (per & PLL_480) ? 240u : 0u;
        default: return 0u;
    }
}

static void set_ldo(u32 mhz) {
    /* Enable 3/4/5/6 regulator branches at 40/80/160/240 MHz. */
    u32 pd = mhz == 240u ? 0u : mhz == 160u ? 1u : mhz == 80u ? 3u : 7u;
    LDO = (LDO & ~LDO_MASK) | (pd << 13);
}

static bool switch_clock(u32 mhz) {
    if (mhz && mhz != 80u && mhz != 160u && mhz != 240u) return false;
    u32 old = hal_cpu_freq_get();
    if (!old || old == 10u) return false;
    u32 target = mhz ? mhz : (wifi_awake ? 80u : 40u);
    if (target == old && (target == 240u || !normal_bias.dig)) return true;
    if (target == 240u && !(CPU_PER & PLL_480)) return false;

    Bias high = {0u, 0u};
    if (target == 240u) high = bias_240();
    bool ok = false, resume_hop = false;
    u32 ps = lock_clock();
    /* BLE auto-hop also owns analog I2C host 1. Follow _s3_i2c_write_mask_safe
     * across the entire trim transaction, including reads and rollback. */
    if ((target == 240u || normal_bias.dig) && ble_running()) {
        resume_hop = !(HOP_CTRL & HOP_PAUSE);
        if (resume_hop) HOP_CTRL |= HOP_PAUSE;
        u32 timeout = 2000u;
        while (HOP_STATUS & HOP_BUSY) {
            if (!--timeout) goto done;
        }
    }
    if (target == 240u) {
        if (!normal_bias.dig) {
            Bias saved = {trim_read(TRIM_RTC), trim_read(TRIM_DIG)};
            if (!saved.rtc || !saved.dig) goto done;
            normal_bias = saved;
        }
        if (!set_bias(high)) {
            restore_bias();
            goto done;
        }
    }
    if (target > old) set_ldo(target);
    u32 per = CPU_PER, sys = SYSCLK;
    if (target != 40u) {
        u32 sel = target == 240u ? 2u : target == 160u ? 1u : 0u;
        CPU_PER = (per & ~3u) | sel;
    }
    SYSCLK = (sys & ~0xFFFu) | (target == 40u ? 0u : CLK_PLL);
    ok = hal_cpu_freq_get() == target;
    if (!ok) {
        SYSCLK = sys;
        CPU_PER = per;
    }
    u32 actual = ok ? target : old;
    update_ticks(actual);
    /* A failed trim readback must cancel the override. Keep the lower clock
     * and the saved trim so the auto guard can retry without returning to 240. */
    if (actual != 240u && !restore_bias()) ok = false;
    if (!ok || target < old) set_ldo(actual);
done:
    if (resume_hop) HOP_CTRL &= ~HOP_PAUSE;
    unlock_clock(ps);
    return ok;
}

/* Remember what Wi-Fi requested even while the administrator holds a fixed
 * clock. Returning to auto immediately selects the correct live power state. */
void hal_cpu_wifi_clock(u32 awake) {
    wifi_awake = awake != 0u;
    if (fixed_mhz) return;
    extern void hal_cpu_set_xtal40(void);
    extern void hal_cpu_set_pll80(void);
    if (wifi_awake) hal_cpu_set_pll80();
    else hal_cpu_set_xtal40();
}

/* A conservative software limit within the configured -10..80 C TSENS range. */
static bool temp_ok(i32 temp_dc) {
    return temp_dc != MC_TEMP_INVALID && temp_dc < 750;
}

bool mc_cpu_freq_apply(u32 mhz, i32 temp_dc) {
    if (mhz && temp_ok(temp_dc) && switch_clock(mhz)) {
        fixed_mhz = mhz;
        return true;
    }
    /* A rejected hardware change must not leave the previous override active.
     * The stock 40/80 MHz paths also work if clock readback is unavailable. */
    fixed_mhz = 0u;
    if (!switch_clock(0u)) hal_cpu_wifi_clock(wifi_awake);
    return !mhz && !normal_bias.dig && hal_cpu_freq_get() == (wifi_awake ? 80u : 40u);
}

/* True only when an active override was cancelled, never re-arm on cooling. */
bool mc_cpu_freq_guard(i32 temp_dc) {
    if (!fixed_mhz) {
        /* Stock clock already restored on a timeout. Retry just the pending
         * trim when the analog bus is available again. */
        if (normal_bias.dig) switch_clock(0u);
        return false;
    }
    if (temp_ok(temp_dc) && hal_cpu_freq_get() == fixed_mhz) return false;
    mc_cpu_freq_apply(0u, temp_dc);
    return true;
}

/* Deliberate software reboot only. The S3 reports some supply failures as
 * power-on (0x01), and exceptions use the same 0x03 reset as hal_reboot.
 * Consume the one-shot request before any attempt to raise the clock. */
#define REBOOT_TAG 0x43505500u
void mc_cpu_freq_prepare_reboot(void) {
    u32 mhz = fixed_mhz;
    reboot_request = 0u;
    if (mhz && hal_cpu_freq_get() == mhz && mc_cpu_freq_apply(0u, MC_TEMP_INVALID))
        reboot_request = REBOOT_TAG | mhz;
}

void mc_cpu_freq_boot(i32 temp_dc) {
    u32 req = reboot_request;
    reboot_request = 0u;
    fixed_mhz = 0u;
    if ((req & ~255u) != REBOOT_TAG || !temp_ok(temp_dc)) return;
#ifndef MC_CPU_FREQ_TEST
    if (hal_is_sim()) return;
#endif
    if (RESET_CAUSE == 3u) mc_cpu_freq_apply(req & 255u, temp_dc);
}
#endif
