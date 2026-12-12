/* ============================================================================
 * MeshCore Freestanding C — Shared App Runtime (FlashOps, OTA Vtable, Button)
 * Replaces arch/{arm,rv32,xtensa}/app/app_common.S.
 * ============================================================================ */
#include "mc_core.h"
#include "mc_ota.h"
#include "mc_ui.h"

#if !defined(TARGET_BOARD_XIAO_C6)
extern u32 mc_ui_btn_event(void *st, u32 down, u32 now_ms);
#endif

#if defined(ARCH_ARM)
/* ============================================================================
 * ARM Cortex-M4 (nRF52840): NVMC FlashOps, OTA Staging + SRAM Self-Updater
 * ============================================================================ */
#define SD_APP_VECTORS          0x00026000u
#if defined(ROLE_COMPANION)
/* Companion flash map (promicro/t114/t096/mesh-pocket):
 *   0x26000..0x4FFFF (168 KiB) running app
 *   0x50000..0x89FFF (232 KiB std / 224 KiB t096) OTA staging (below BLE_BONDS @ 0x8A000) */
#define OTA_NRF_STAGE_BASE      0x00050000u
#define OTA_NRF_STAGE_CAP_STD   0x0003A000u
#define OTA_NRF_STAGE_CAP_T096  0x00038000u
#else
/* Repeater flash map (promicro/t114):
 *   0x26000..0x5FFFF (232 KiB) running app
 *   0x60000..0xD7FFF (480 KiB) OTA staging (below SAVED_FIRST @ 0xD8000 / flash_data @ 0xDA000) */
#define OTA_NRF_STAGE_BASE      0x00060000u
#define OTA_NRF_STAGE_CAP_STD   0x00078000u
#define OTA_NRF_STAGE_CAP_T096  0x00038000u
#endif
#define OTA_NRF_MAX_APP_LEN     (OTA_NRF_STAGE_BASE - SD_APP_VECTORS)
#define OTA_TECHO_STAGE_BASE    0x01110000u
#define OTA_TECHO_STAGE_CAP     0x000E0000u
#define OTA_TECHO_SAVED_FIRST   0x011FE000u
#define OTA_TECHO_RECORD        0x011FF000u
#define OTA_TECHO_INSTALLER     0x000ED000u
#define FLASH_LOG_BYTES         16384u
#define BCFG_BOARD_ID           0u
#define BCFG_BTN_PIN            20u
#define BCFG_DISP_BL            34u

extern const u8 board_config[];

extern void hal_flash_read(u32 addr, u8 *out, u32 len);
extern void hal_flash_write(u32 addr, const u8 *src, u32 len);
extern void hal_flash_erase_page(u32 addr);
extern void hal_wdt_feed(void);
extern void hal_usbd_poll(void);
extern void hal_delay_ms(u32 ms);
extern u32  hal_gpio_read(u32 pin);
extern void hal_gpio_write(u32 pin, u32 val);
extern void sd_ble_stop(void);
extern void sd_disable_if_enabled(void);
extern const u8 g_techo_inst_bin[] __attribute__((weak));
extern const u8 g_techo_inst_end[] __attribute__((weak));

extern u32 mc_storage_save_pair_safe(const void *fl, u32 sec_a, u32 sec_b,
                                     const u8 *data, u32 len);

u8  g_ota_sess[4096] __attribute__((aligned(8)));
u8  g_plan_buf[4160] __attribute__((aligned(8)));
u8  g_fw_st[16]      __attribute__((aligned(4)));
u32 g_ota_apply_len;
u32 g_nrf_sim_flash_ptr;
u32 g_nrf_sim_rebooted;
static u8 g_techo_touch_st[4]; /* [0]=inited, [1]=idle_lvl */

static u32 nrf_sim_off(u32 addr) {
    if (addr >= 0x01000000u) return (addr - 0x01000000u) + 0x00100000u;
    return addr;
}

u32 _app_fl_read(void *ctx, u32 addr, u8 *out, u32 len) {
    (void)ctx;
    if (addr == 0u) return 1u;
    if (g_nrf_sim_flash_ptr != 0u) {
        const u8 *src = (const u8 *)(uintptr_t)g_nrf_sim_flash_ptr + nrf_sim_off(addr);
        memcpy(out, src, len);
        return 0u;
    }
    hal_flash_read(addr, out, len);
    return 0u;
}

u32 _app_fl_write(void *ctx, u32 addr, const u8 *src, u32 len) {
    (void)ctx;
    if (addr == 0u) return 1u;
    if (g_nrf_sim_flash_ptr != 0u) {
        u8 *dst = (u8 *)(uintptr_t)g_nrf_sim_flash_ptr + nrf_sim_off(addr);
        for (u32 i = 0; i < len; i++) dst[i] &= src[i];
        return 0u;
    }
    hal_flash_write(addr, src, len);
    return 0u;
}

u32 _app_fl_erase(void *ctx, u32 addr, u32 len) {
    (void)ctx;
    if (addr == 0u) return 1u;
    if (g_nrf_sim_flash_ptr != 0u) {
        u8 *dst = (u8 *)(uintptr_t)g_nrf_sim_flash_ptr + nrf_sim_off(addr);
        memset(dst, 0xFF, len);
        return 0u;
    }
    i32 rem = (i32)len;
    while (rem > 0) {
        hal_wdt_feed();
        hal_flash_erase_page(addr);
        addr += OTA_SECTOR_SIZE;
        rem  -= (i32)OTA_SECTOR_SIZE;
    }
    return 0u;
}

typedef struct {
    u32 (*read)(void *, u32, u8 *, u32);
    u32 (*write)(void *, u32, const u8 *, u32);
    u32 (*erase)(void *, u32, u32);
    void *ctx;
    u32 base;
    u32 size;
} ArmFlashOps;

ArmFlashOps g_app_flash_ops = {
    _app_fl_read, _app_fl_write, _app_fl_erase, 0, 0u, FLASH_LOG_BYTES
};

static void _app_ota_stage_geom(const void *ctx, u32 *out_base, u32 *out_cap) {
    u8 bid = ctx ? ((const u8 *)ctx)[BCFG_BOARD_ID] : 0u;
    if (bid == BOARD_TECHO) {
        *out_base = OTA_TECHO_STAGE_BASE;
        *out_cap  = OTA_TECHO_STAGE_CAP;
    } else if (bid == BOARD_T096) {
        *out_base = OTA_NRF_STAGE_BASE;
        *out_cap  = OTA_NRF_STAGE_CAP_T096;
    } else {
        *out_base = OTA_NRF_STAGE_BASE;
        *out_cap  = OTA_NRF_STAGE_CAP_STD;
    }
}

static u32 _app_find_running_len(u32 max_cap) {
    if (max_cap < 64u) return 0u;
    u32 limit = max_cap - 64u;
    for (u32 off = 0u; off <= limit; off += 4u) {
        u8 hdr[20];
        if (_app_fl_read(0, SD_APP_VECTORS + off, hdr, 20u) != 0u) return 0u;
        if (mc_rd_le32(hdr + 0u) == 0x5352434Du &&  /* "MCRS" */
            mc_rd_le32(hdr + 4u) == 0x46524E2Du &&  /* "-NRF" */
            mc_rd_le32(hdr + 8u) == off &&
            mc_rd_le32(hdr + 12u) == SD_APP_VECTORS &&
            mc_rd_le32(hdr + 16u) == (u32)OTA_NRF_CHIP_NRF52840) {
            return off + 64u;
        }
    }
    return 0u;
}

u32 _app_ota_cap(void *ctx) {
    u32 base, cap;
    _app_ota_stage_geom(ctx, &base, &cap);
    return cap;
}

u32 _app_ota_erase(void *ctx, u32 off, u32 len) {
    u32 base, cap;
    _app_ota_stage_geom(ctx, &base, &cap);
    if (off + len > cap) return 0u;
    return 1u - _app_fl_erase(0, base + off, len);
}

u32 _app_ota_write(void *ctx, u32 off, const u8 *src, u32 len) {
    u32 base, cap;
    _app_ota_stage_geom(ctx, &base, &cap);
    if (off + len > cap) return 0u;
    return 1u - _app_fl_write(0, base + off, src, len);
}

u32 _app_ota_read(void *ctx, u32 off, u8 *dst, u32 len) {
    u32 base, cap;
    _app_ota_stage_geom(ctx, &base, &cap);
    if (off + len > cap) return 0u;
    return 1u - _app_fl_read(0, base + off, dst, len);
}

u32 _app_ota_activate(void *ctx, u32 img_len, u32 allow_no_rollback) {
    (void)allow_no_rollback;
    const u8 *bcfg = (const u8 *)ctx;
    u8 bid = bcfg[BCFG_BOARD_ID];

    if (bid == BOARD_TECHO) {
        /* T-Echo QSPI swap: write SAVED_FIRST (QSPI+0x1FE000) + MCRS-IN2 RECORD (QSPI+0x1FF000) */
        u32 old_len = _app_find_running_len(0x000C7000u);
        if (old_len == 0u) old_len = 0x00020000u;

        _app_fl_read(0, SD_APP_VECTORS, g_plan_buf, OTA_SECTOR_SIZE);
        _app_fl_erase(0, OTA_TECHO_SAVED_FIRST, OTA_SECTOR_SIZE);
        _app_fl_write(0, OTA_TECHO_SAVED_FIRST, g_plan_buf, OTA_SECTOR_SIZE);

        _app_fl_erase(0, OTA_TECHO_RECORD, OTA_SECTOR_SIZE);
        u8 rec[24];
        mc_wr_le32(rec + 0u,  0x5352434Du); /* "MCRS" */
        mc_wr_le32(rec + 4u,  0x324E492Du); /* "-IN2" */
        mc_wr_le32(rec + 8u,  img_len);
        mc_wr_le32(rec + 12u, ~img_len);
        mc_wr_le32(rec + 16u, old_len);
        mc_wr_le32(rec + 20u, ~old_len);
        _app_fl_write(0, OTA_TECHO_RECORD, rec, 24u);
    } else {
        if (img_len > OTA_NRF_MAX_APP_LEN) return OTA_ERR_TOO_LARGE;
        if (g_nrf_sim_flash_ptr == 0u) {
            mc_inplace_build_plan((const u8 *)(uintptr_t)SD_APP_VECTORS, OTA_SECTOR_SIZE,
                                  (const u8 *)(uintptr_t)OTA_NRF_STAGE_BASE, OTA_SECTOR_SIZE,
                                  OTA_SECTOR_SIZE, g_plan_buf, sizeof(g_plan_buf));
        }
    }

    u32 trial_sec = 0x000E2000u;
    if (bid == BOARD_T096 || bid == BOARD_MESHPOCKET) trial_sec = 0x00090000u;
    else if (bid == BOARD_TECHO)                      trial_sec = 0x01008000u;

    u8 trial_blob[4] = { 0u, 0u, 0u, 0u };
    mc_storage_save_pair_safe(&g_app_flash_ops, trial_sec, trial_sec + 0x1000u, trial_blob, 3u);

    g_ota_apply_len = img_len;
    g_fw_st[0] = 1u;
    mc_fwstate_boot_trial(g_fw_st);
    return OTA_ERR_OK;
}

u32 _app_ota_run_cap(void *ctx) {
    u8 bid = ((const u8 *)ctx)[BCFG_BOARD_ID];
    if (bid == BOARD_T096)       return 0x0005E000u;
    if (bid == BOARD_MESHPOCKET) return 0x00066000u;
    if (bid == BOARD_TECHO)      return 0x000C7000u;
    return 0x00069000u;
}

u32 _app_ota_run_read(void *ctx, u32 off, u8 *dst, u32 len) {
    (void)ctx;
    return 1u - _app_fl_read(0, SD_APP_VECTORS + off, dst, len);
}

u32 _app_ota_fmt(void *ctx) { (void)ctx; return 0u; }

const OtaTargetVtable g_app_ota_vt = {
    _app_ota_cap,
    _app_ota_erase,
    _app_ota_write,
    _app_ota_read,
    _app_ota_activate,
    _app_ota_run_cap,
    _app_ota_run_read,
    _app_ota_fmt,
    SD_APP_VECTORS,
    OTA_NRF_CHIP_NRF52840,
};

/* SRAM-resident installer handover: erases 0x26000, writes installer (reset, sp), resets.
 * Args: r0 = app_start (0x26000), r1 = installer_sp, r2 = installer_reset */
__attribute__((section(".data.sram_ota_apply"), naked, noinline))
void _sram_switch_to_installer(u32 app_start, u32 inst_sp, u32 inst_reset) {
    __asm__ volatile(
        "cpsid   i\n"
        "movw    r3, #0x0600\n"
        "movt    r3, #0x4001\n"
        "movw    r4, #0x4635\n"
        "movt    r4, #0x6E52\n"
        "str     r4, [r3, #0]\n"
        "movw    r3, #0xE000\n"
        "movt    r3, #0x4001\n"
        "1: ldr r4, [r3, #0x400]; tst r4, #1; beq 1b\n"
        "movs    r4, #2; str r4, [r3, #0x504]\n"
        "2: ldr r4, [r3, #0x400]; tst r4, #1; beq 2b\n"
        "str     r0, [r3, #0x508]\n"
        "3: ldr r4, [r3, #0x400]; tst r4, #1; beq 3b\n"
        "movs    r4, #1; str r4, [r3, #0x504]\n"
        "4: ldr r4, [r3, #0x400]; tst r4, #1; beq 4b\n"
        "str     r2, [r0, #4]\n"
        "5: ldr r4, [r3, #0x400]; tst r4, #1; beq 5b\n"
        "str     r1, [r0, #0]\n"
        "6: ldr r4, [r3, #0x400]; tst r4, #1; beq 6b\n"
        "movs    r4, #0; str r4, [r3, #0x504]\n"
        "movw    r3, #0x051C\n"
        "movt    r3, #0x4000\n"
        "str     r4, [r3, #0]\n"
        "dsb\n"
        "movw    r3, #0xED0C\n"
        "movt    r3, #0xE000\n"
        "movw    r4, #0x0004\n"
        "movt    r4, #0x05FA\n"
        "str     r4, [r3, #0]\n"
        "dsb\n"
        "7: b    7b\n"
    );
}

/* SRAM-resident NVMC self-updater: copies stage_base.. -> 0x26000.. and resets.
 * Copies pages 1..N-1 FIRST, then page 0 (0x26000) LAST with word 0 (SP) written last!
 * Precondition: len_aligned <= stage_base - 0x26000 so src and dst are strictly disjoint. */
__attribute__((section(".data.sram_ota_apply"), naked, noinline))
void _sram_nvmc_apply_app(u32 len_aligned, u32 stage_base) {
    __asm__ volatile(
        "cpsid   i\n"
        "mov     r8, r1\n"
        "movw    r1, #0x0600\n"
        "movt    r1, #0x4001\n"
        "movw    r2, #0x4635\n"
        "movt    r2, #0x6E52\n"
        "str     r2, [r1, #0]\n"
        "movw    r7, #4095\n"
        "adds    r0, r0, r7\n"
        "bic     r0, r0, r7\n"
        "cmp     r0, #4096\n"
        "blo     30f\n"
        "movw    r3, #0xE000\n"
        "movt    r3, #0x4001\n"
        "movw    r4, #0x7000\n"
        "movt    r4, #0x0002\n"
        "add.w   r5, r8, #4096\n"
        "movw    r6, #0x6000\n"
        "movt    r6, #0x0002\n"
        "adds    r6, r6, r0\n"
        "10:\n"
        "cmp     r4, r6\n"
        "bhs     20f\n"
        "str     r2, [r1, #0]\n"
        "11: ldr r7, [r3, #0x400]; tst r7, #1; beq 11b\n"
        "movs    r7, #2; str r7, [r3, #0x504]\n"
        "12: ldr r7, [r3, #0x400]; tst r7, #1; beq 12b\n"
        "str     r4, [r3, #0x508]\n"
        "13: ldr r7, [r3, #0x400]; tst r7, #1; beq 13b\n"
        "movs    r7, #1; str r7, [r3, #0x504]\n"
        "14: ldr r7, [r3, #0x400]; tst r7, #1; beq 14b\n"
        "movw    r12, #1024\n"
        "15:\n"
        "ldr     r7, [r5], #4\n"
        "str     r7, [r4], #4\n"
        "16: ldr r7, [r3, #0x400]; tst r7, #1; beq 16b\n"
        "subs    r12, r12, #1\n"
        "bne     15b\n"
        "movs    r7, #0; str r7, [r3, #0x504]\n"
        "b       10b\n"
        "20:\n"
        "movw    r4, #0x6000\n"
        "movt    r4, #0x0002\n"
        "mov     r5, r8\n"
        "str     r2, [r1, #0]\n"
        "21: ldr r7, [r3, #0x400]; tst r7, #1; beq 21b\n"
        "movs    r7, #2; str r7, [r3, #0x504]\n"
        "22: ldr r7, [r3, #0x400]; tst r7, #1; beq 22b\n"
        "str     r4, [r3, #0x508]\n"
        "23: ldr r7, [r3, #0x400]; tst r7, #1; beq 23b\n"
        "movs    r7, #1; str r7, [r3, #0x504]\n"
        "24: ldr r7, [r3, #0x400]; tst r7, #1; beq 24b\n"
        "movw    r12, #4096\n"
        "25:\n"
        "subs    r12, r12, #4\n"
        "ldr     r7, [r5, r12]\n"
        "str     r7, [r4, r12]\n"
        "26: ldr r7, [r3, #0x400]; tst r7, #1; beq 26b\n"
        "cmp     r12, #0\n"
        "bne     25b\n"
        "movs    r7, #0; str r7, [r3, #0x504]\n"
        "30:\n"
        "dsb\n"
        "movw    r1, #0xED0C\n"
        "movt    r1, #0xE000\n"
        "movw    r2, #0x0004\n"
        "movt    r2, #0x05FA\n"
        "str     r2, [r1, #0]\n"
        "dsb\n"
        "31: b   31b\n"
    );
}

void _app_apply_ota_if_ready(void) {
    u32 st = mc_rd_le32(g_ota_sess + 12u);
    if (st != 2u) return;
    u32 len = g_ota_apply_len;
    if (len == 0u) return;
    g_ota_apply_len = 0u;

    u8 bid = board_config[BCFG_BOARD_ID];
    if (g_nrf_sim_flash_ptr != 0u) {
        u32 n = (len + 4095u) & ~4095u;
        u8 *base = (u8 *)(uintptr_t)g_nrf_sim_flash_ptr;
        if (bid == BOARD_TECHO) {
            u32 *a = (u32 *)(base + SD_APP_VECTORS);
            u32 *b = (u32 *)(base + 0x00210000u); /* QSPI + 0x110000 */
            for (u32 i = 0u; i < n / 4u; i++) {
                u32 tmp = a[i];
                a[i] = b[i];
                b[i] = tmp;
            }
        } else {
            memcpy(base + SD_APP_VECTORS, base + OTA_NRF_STAGE_BASE, n);
        }
        g_nrf_sim_rebooted = 1u;
        return;
    }

    hal_usbd_poll();
    hal_delay_ms(120u);
    hal_usbd_poll();
#ifdef ROLE_COMPANION
    sd_ble_stop();
#else
    sd_disable_if_enabled();
#endif
    if (bid == BOARD_TECHO) {
        const volatile u32 *inst = (const volatile u32 *)(uintptr_t)OTA_TECHO_INSTALLER;
        u32 sp_v = inst[0];
        u32 rs_v = inst[1];
        if ((sp_v & 0xFFF00000u) != 0x20000000u) {
            const u8 *ib = (const u8 *)mc_weak_ptr((void *)g_techo_inst_bin);
            const u8 *ie = (const u8 *)mc_weak_ptr((void *)g_techo_inst_end);
            if (ib && ie && ie > ib) {
                u32 ilen = (u32)(ie - ib);
                if (ilen <= 12288u) {
                    for (u32 off = 0u; off < ilen; off += 4096u) {
                        hal_flash_erase_page(OTA_TECHO_INSTALLER + off);
                    }
                    hal_flash_write(OTA_TECHO_INSTALLER, ib, (ilen + 3u) & ~3u);
                    sp_v = inst[0];
                    rs_v = inst[1];
                }
            }
        }
        if ((sp_v & 0xFFF00000u) == 0x20000000u) {
            _sram_switch_to_installer(SD_APP_VECTORS, sp_v, rs_v);
        }
        return;
    }
    _sram_nvmc_apply_app((len + 3u) & ~3u, OTA_NRF_STAGE_BASE);
}

u32 app_techo_rollback(void) {
    if (board_config[BCFG_BOARD_ID] != BOARD_TECHO) return 0u;

    /* Scan QSPI staging (0x01110000..+0xC7000) for MCRS-NRF trailer -> prev_len */
    u32 prev_len = 0u;
    for (u32 off = 0u; off <= 0x000C6FC0u; off += 4u) {
        u8 hdr[20];
        if (_app_fl_read(0, OTA_TECHO_STAGE_BASE + off, hdr, 20u) != 0u) return 0u;
        if (mc_rd_le32(hdr + 0u) == 0x5352434Du &&
            mc_rd_le32(hdr + 4u) == 0x46524E2Du &&
            mc_rd_le32(hdr + 8u) == off &&
            mc_rd_le32(hdr + 12u) == SD_APP_VECTORS &&
            mc_rd_le32(hdr + 16u) == (u32)OTA_NRF_CHIP_NRF52840) {
            prev_len = off + 64u;
            break;
        }
    }
    if (prev_len == 0u) return 0u;

    u32 cur_len = _app_find_running_len(0x000C7000u);
    if (cur_len == 0u) cur_len = 0x00020000u;

    _app_fl_read(0, SD_APP_VECTORS, g_plan_buf, OTA_SECTOR_SIZE);
    _app_fl_erase(0, OTA_TECHO_SAVED_FIRST, OTA_SECTOR_SIZE);
    _app_fl_write(0, OTA_TECHO_SAVED_FIRST, g_plan_buf, OTA_SECTOR_SIZE);

    _app_fl_erase(0, OTA_TECHO_RECORD, OTA_SECTOR_SIZE);
    u8 rec[24];
    mc_wr_le32(rec + 0u,  0x5352434Du); /* "MCRS" */
    mc_wr_le32(rec + 4u,  0x324E492Du); /* "-IN2" */
    mc_wr_le32(rec + 8u,  prev_len);
    mc_wr_le32(rec + 12u, ~prev_len);
    mc_wr_le32(rec + 16u, cur_len);
    mc_wr_le32(rec + 20u, ~cur_len);
    _app_fl_write(0, OTA_TECHO_RECORD, rec, 24u);

    /* Mark Blob::OtaTrial = 0xFE (FAILED) so next boot knows rollback happened */
    u8 tb[4] = { 0xFEu, 0u, 0u, 0u };
    mc_storage_save_pair_safe(&g_app_flash_ops, 0x01008000u, 0x01009000u, tb, 3u);

    if (g_nrf_sim_flash_ptr != 0u) {
        u32 n = (prev_len + 4095u) & ~4095u;
        u8 *base = (u8 *)(uintptr_t)g_nrf_sim_flash_ptr;
        u32 *a = (u32 *)(base + SD_APP_VECTORS);
        u32 *b = (u32 *)(base + 0x00210000u);
        for (u32 i = 0u; i < n / 4u; i++) {
            u32 tmp = a[i];
            a[i] = b[i];
            b[i] = tmp;
        }
        g_nrf_sim_rebooted = 1u;
        return 1u;
    }

#ifdef ROLE_COMPANION
    sd_ble_stop();
#else
    sd_disable_if_enabled();
#endif
    const volatile u32 *inst = (const volatile u32 *)(uintptr_t)OTA_TECHO_INSTALLER;
    u32 sp_v = inst[0];
    u32 rs_v = inst[1];
    if ((sp_v & 0xFFF00000u) == 0x20000000u) {
        _sram_switch_to_installer(SD_APP_VECTORS, sp_v, rs_v);
    }
    return 0u;
}

i32 app_poll_button(const void *board_cfg, void *ui_btn, void *ui_st, u32 now_ms) {
    const u8 *bcfg = (const u8 *)board_cfg;
    u8       *us   = (u8 *)ui_st;

    /* T-Echo capacitive touch pad (P0.11, auto-calibrated polarity) -> momentary frontlight */
    if (bcfg[BCFG_BOARD_ID] == BOARD_TECHO) {
        u32 lvl = hal_gpio_read(11u);
        u32 on = 0u;
        if (!g_techo_touch_st[0]) {
            g_techo_touch_st[0] = 1u;
            g_techo_touch_st[1] = (u8)lvl;
        } else {
            on = (lvl ^ g_techo_touch_st[1]) & 1u;
        }
        if (us[0] == 2u) on = 0u;
        hal_gpio_write(bcfg[BCFG_DISP_BL], on);
    }

    u8 bpin = bcfg[BCFG_BTN_PIN];
    if (bpin == 0xFFu) return 0;

    u32 down     = hal_gpio_read(bpin) ^ 1u;
    u8  was_down = ((const u8 *)ui_btn)[8];
    u32 ev       = mc_ui_btn_event(ui_btn, down, now_ms);
    if (ev != 0u) return (i32)ev;

    if (down && !was_down) {
        u32 dark = 0u;
        u32 lit_until = mc_rd_le32(us + 8u);
        if (us[0] == 0u) {
            if (lit_until == 0u || (i32)(now_ms - lit_until) >= 0) dark = 1u;
        } else if (us[0] == 1u) {
            if (us[16] != 0u || (lit_until != 0u && (i32)(now_ms - lit_until) >= 0)) {
                dark = 1u;
            }
        }
        if (dark) {
            u32 dl = now_ms + UI_DEFAULT_TIMEOUT_MS;
            if (dl == 0u) dl = 1u;
            us[2]  = 1u;
            us[16] = 0u;
            mc_wr_le32(us + 8u, dl);
            return -1;
        }
    }
    return 0;
}

#elif defined(ARCH_RV32)
/* ============================================================================
 * RISC-V RV32IMAC (ESP32-C6): 4 KiB Flash Scratch & GPIO9 Button
 * ============================================================================ */
#define OTA_SLOT_SIZE   4096u

extern u32 g_esp_sim_flash_ptr;

u8 g_app_ota_slot[OTA_SLOT_SIZE] __attribute__((aligned(16)));

void app_strcpy(u8 *dst, const u8 *src, u32 cap) {
    if (cap == 0u) return;
    u32 n = cap - 1u;
    while (n > 0u && *src != 0u) { *dst++ = *src++; n--; }
    *dst = 0u;
}

void app_memcpy(u8 *dst, const u8 *src, u32 len) {
    memcpy(dst, src, len);
}

u32 app_poll_button(void *ui_state, u32 now_ms) {
#if defined(TARGET_BOARD_XIAO_C6)
    (void)ui_state; (void)now_ms;
    return 0u;
#else
    if (g_esp_sim_flash_ptr != 0u) return 0u;
    u32 gpio_in = *(const volatile u32 *)(uintptr_t)0x6009103Cu;
    u32 down = ((gpio_in >> 9) & 1u) ^ 1u;
    return mc_ui_btn_event(ui_state, down, now_ms);
#endif
}

#else /* ARCH_XTENSA (ESP32-S3) */
/* ============================================================================
 * Xtensa LX7 (ESP32-S3): 4 KiB Flash Scratch, Display Blit/Off & PRG Button
 * ============================================================================ */
#define NVM_STAGE_SIZE  4096u
#define BCFG_OFF_BTN    18u

extern void hal_display_blit_1bit(const u8 *fb) __attribute__((weak));
extern void hal_display_off(void)               __attribute__((weak));
extern u32  hal_gpio_read(u32 pin);
extern u8   g_board_cfg[];

u8 g_oled_fb[1024]               __attribute__((aligned(4)));
u8 g_nvm_stage[NVM_STAGE_SIZE]   __attribute__((aligned(4)));

void app_blit_ui(void) {
    void (*fn)(const u8 *) = (void (*)(const u8 *))mc_weak_ptr(hal_display_blit_1bit);
    if (fn) fn(g_oled_fb);
}

void app_off_ui(void) {
    void (*fn)(void) = (void (*)(void))mc_weak_ptr(hal_display_off);
    if (fn) fn();
}

i32 app_poll_button(void *ui, u32 now_ms) {
    u8 bpin = g_board_cfg[BCFG_OFF_BTN];
    if (bpin == 0xFFu) return 0;
    u32 down     = (hal_gpio_read(bpin) == 0u) ? 1u : 0u;
    u8  was_down = ((const u8 *)ui)[4];
    u32 ev       = mc_ui_btn_event(ui, down, now_ms);
    if (ev != 0u) return (i32)ev;
    if (down && !was_down) return -1;
    return 0;
}
#endif
