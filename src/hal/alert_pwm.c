/* Tri-ISA companion alert hardware PWM & optional external LED driver.
 * - ARM (nRF52840): PWM1 EasyDMA (2 kHz & autonomous Tiny 3000/3367 Hz) +
 *   PWM2 EasyDMA (autonomous 2x500 ms external LED flashes).
 * - Xtensa (ESP32-S3): LEDC hardware PWM (40 MHz XTAL_CLK, CH0 + GPIO matrix
 *   hardware OUT_INV_SEL bridge) + high-Z external LED GPIO.
 * - RV32 (ESP32-C6): LEDC hardware PWM (40 MHz XTAL_CLK via PCR, CH0 + GPIO
 *   matrix hardware OUT_INV_SEL bridge) + high-Z external LED GPIO.
 * No sample IRQs, no CPU bit-banging, zero DC idle across piezo pins, and
 * high-Z external LED pin when idle. */
#include "mc_alerts.h"
#ifdef MC_ALERT_FEATURE

#if defined(ARCH_ARM)
/* ============================================================================
 * ARM Cortex-M4F (nRF52840) — PWM1 / PWM2 EasyDMA
 * ============================================================================ */
#ifdef MC_ALERT_TEST_REGS
extern volatile u32 mc_alert_test_regs[];
#define PWM1_REG(off) mc_alert_test_regs[(off)/4u]
#define hal_gpio_cfg_out mc_alert_test_gpio
extern void mc_alert_test_piezo_hiz(u32 pin) __attribute__((weak));
static inline void nrf_pin_hiz(u32 pin) {
    if (mc_alert_test_piezo_hiz) mc_alert_test_piezo_hiz(pin);
}
#else
#define PWM1_REG(off) (*(volatile u32 *)(uintptr_t)(0x40021000u + (off)))
static inline void nrf_pin_hiz(u32 pin) {
    *(volatile u32 *)(uintptr_t)(
        ((pin >= 32u) ? 0x50000300u : 0x50000000u) + 0x700u +
        (pin & 31u) * 4u) = 2u; /* DIR=input, INPUT=disconnect (High-Z) */
}
#endif
#define DISCONNECTED 0x80000000u
extern void hal_gpio_cfg_out(u32 pin, u32 initial_level);

#ifdef MC_ALERT_EXT_LED
#ifdef MC_ALERT_TEST_REGS
extern volatile u32 mc_alert_test_ext_cnf;
extern volatile u32 mc_alert_test_ext_regs[];
#define EXT_PIN_CNF(p) (*((void)(p), &mc_alert_test_ext_cnf))
#define PWM2_REG(off) mc_alert_test_ext_regs[(off)/4u]
#else
#define EXT_PIN_CNF(p) (*(volatile u32 *)(uintptr_t)( \
    (((p) >= 32u) ? 0x50000300u : 0x50000000u) + 0x700u + \
    ((p) & 31u) * 4u))
#define PWM2_REG(off) (*(volatile u32 *)(uintptr_t)(0x40022000u + (off)))
#endif

/* 16 MHz / 128 / 125 = 1000 Hz -> 500 periods = 500 ms per slot (ON/OFF/ON/OFF). */
static volatile u16 ext_samples[4] __attribute__((aligned(4))) = {
    0x8000u | 125u, 0x8000u, 0x8000u | 125u, 0x8000u
};
u32 mc_alert_board_ext_stopped(void) { return PWM2_REG(0x104) != 0u; }

void mc_alert_board_ext_led(u8 on) {
    u32 ext_pin = mc_alert_ext_led_pin();
    if (ext_pin == BDESC_PIN_NONE) return;
    if (!on) {
        EXT_PIN_CNF(ext_pin) = 2u; /* High-Z immediately (DIR=input, INPUT=disconnect). */
        PWM2_REG(0x200) = 0u; /* Clear SHORTS before STOP */
        if (!mc_alert_board_ext_stopped()) {
            PWM2_REG(0x004) = 1u; /* STOP completes after the <=1 ms current period. */
#ifndef MC_ALERT_TEST_REGS
            for (u32 budget = 32768u; budget && !mc_alert_board_ext_stopped(); --budget) {}
#endif
        }
        PWM2_REG(0x500) = 0u; /* ENABLE */
        PWM2_REG(0x104) = 0u; /* Clear EVENTS_STOPPED */
        PWM2_REG(0x560) = DISCONNECTED;
#ifndef MC_ALERT_TEST_REGS
        __asm__ volatile ("dsb" ::: "memory");
#endif
        return;
    }
    hal_gpio_cfg_out(ext_pin, 0u);
    PWM2_REG(0x560) = ext_pin;
    PWM2_REG(0x564) = PWM2_REG(0x568) = PWM2_REG(0x56c) = DISCONNECTED;
    PWM2_REG(0x104) = 0u;     /* EVENTS_STOPPED */
    PWM2_REG(0x504) = 0u;     /* Up counter */
    PWM2_REG(0x508) = 125u;   /* COUNTERTOP */
    PWM2_REG(0x50c) = 7u;     /* PRESCALER: /128 */
    PWM2_REG(0x510) = 0u;     /* DECODER: common, refresh count */
    PWM2_REG(0x514) = 0u;     /* LOOP disabled */
    PWM2_REG(0x200) = 1u;     /* SHORTS.SEQEND0_STOP */
    PWM2_REG(0x520) = (u32)(uintptr_t)ext_samples;
    PWM2_REG(0x524) = 4u;
    PWM2_REG(0x528) = 499u;
    PWM2_REG(0x52c) = 0u;
    PWM2_REG(0x500) = 1u;
    __asm__ volatile ("dmb" ::: "memory");
    PWM2_REG(0x008) = 1u;     /* TASKS_SEQSTART[0] */
}
#endif /* MC_ALERT_EXT_LED */

/* A zero COMPARE actually drives low only with FallingEdge polarity. */
#define PWM_LOW 0x8000u

/* 1 MHz / 500 = 2 kHz. A and B have opposite polarity, zero-duty tail before STOP. */
static volatile u16 samples[8] __attribute__((aligned(4))) =
    {250u, 0x8000u | 250u, PWM_LOW, PWM_LOW, PWM_LOW, PWM_LOW, PWM_LOW, PWM_LOW};
static u8 claimed, held;

static void piezo_release_unused(u8 keep_mode) {
    if (held == 2u && keep_mode < 2u) {
        u32 pb = mc_alert_piezo_b_pin();
        if (pb != BDESC_PIN_NONE) nrf_pin_hiz(pb);
        held = 1u;
    }
    if (held >= 1u && keep_mode == 0u) {
        u32 pa = mc_alert_piezo_a_pin();
        if (pa != BDESC_PIN_NONE) nrf_pin_hiz(pa);
        held = 0u;
    }
}

static void tone_stop(void) {
    if (claimed) {
        PWM1_REG(0x200) = 0u; /* SHORTS: clear before STOP to avoid LOOPSDONE/SEQEND race */
        PWM1_REG(0x514) = 0u; /* LOOP */
        if (!PWM1_REG(0x104)) {
            PWM1_REG(0x004) = 1u; /* TASKS_STOP */
#ifndef MC_ALERT_TEST_REGS
            for (u32 budget = 65536u; budget && !PWM1_REG(0x104); --budget) {}
#endif
        }
        PWM1_REG(0x500) = 0u; /* ENABLE */
        PWM1_REG(0x104) = 0u; /* Clear EVENTS_STOPPED */
        PWM1_REG(0x560) = DISCONNECTED;
        PWM1_REG(0x564) = DISCONNECTED;
        PWM1_REG(0x568) = DISCONNECTED;
        PWM1_REG(0x56c) = DISCONNECTED;
#ifndef MC_ALERT_TEST_REGS
        __asm__ volatile ("dsb" ::: "memory");
#endif
        claimed = 0u;
    }
    /* Keep configured piezo pin(s) clamped LOW (OUT=0, INPUT=disconnect, 0 uA DC on passive
     * piezo) to shunt adjacent I2C/BLE crosstalk; release unconfigured/preview pins to Hi-Z. */
    piezo_release_unused(mc_alert_config[1]);
}

static void tone_pins(u8 mode) {
    u32 pa = mc_alert_piezo_a_pin();
    u32 pb = mc_alert_piezo_b_pin();
    /* Do not touch B in single-ended mode or claim any pins on quiet boot. */
    hal_gpio_cfg_out(pa, 0);
    if (mode == 2u) hal_gpio_cfg_out(pb, 0);
    if (mode > held) held = mode;
    PWM1_REG(0x560) = pa;
    PWM1_REG(0x564) = (mode == 2u) ? pb : DISCONNECTED;
    PWM1_REG(0x568) = DISCONNECTED;
    PWM1_REG(0x56c) = DISCONNECTED;
    PWM1_REG(0x104) = 0u;
    PWM1_REG(0x500) = 1u; /* ENABLE */
    PWM1_REG(0x504) = 0u; /* up counter */
}

void mc_alert_board_tone(u8 mode, u32 duration_ms) {
    tone_stop();
    if ((mode != 1u && mode != 2u) || !duration_ms) return;
    if (duration_ms > 100u) duration_ms = 100u;
    tone_pins(mode);
    PWM1_REG(0x508) = 500u; /* COUNTERTOP */
    PWM1_REG(0x50c) = 4u;   /* PRESCALER: 16 MHz / 16 */
    PWM1_REG(0x510) = 2u;   /* DECODER: individual, refresh count */
    PWM1_REG(0x514) = 0u;   /* LOOP disabled */
    PWM1_REG(0x200) = 1u;   /* SHORTS.SEQEND0_STOP */
    PWM1_REG(0x520) = (u32)(uintptr_t)samples;
    PWM1_REG(0x524) = 8u;
    PWM1_REG(0x528) = 2u * duration_ms - 1u;
    PWM1_REG(0x52c) = 0u;
    __asm__ volatile ("dmb" ::: "memory");
    PWM1_REG(0x008) = 1u;
    claimed = mode;
}

/* 165*5333/16MHz = 54.997 ms (~3000 Hz); 165*4364/16MHz = 45.004 ms (gap);
 * 252*4752/16MHz = 74.844 ms (~3367 Hz). Autonomous PWM1 WaveForm sequence. */
static volatile u16 tiny0[8] __attribute__((aligned(4))) =
    {2666u, 0x8000u | 2666u, PWM_LOW, 5333u, PWM_LOW, PWM_LOW, PWM_LOW, 4364u};
static volatile u16 tiny1[8] __attribute__((aligned(4))) =
    {2376u, 0x8000u | 2376u, PWM_LOW, 4752u, PWM_LOW, PWM_LOW, PWM_LOW, 4752u};

void mc_alert_board_tiny_start(u8 mode) {
    tone_stop();
    if (mode != 1u && mode != 2u) return;
    tone_pins(mode);
    PWM1_REG(0x50c) = 0u;   /* 16 MHz */
    PWM1_REG(0x510) = 3u;   /* WaveForm */
    PWM1_REG(0x514) = 1u;   /* one complete pair */
    PWM1_REG(0x200) = 16u;  /* LOOPSDONE_STOP */
    PWM1_REG(0x520) = (u32)(uintptr_t)tiny0;
    PWM1_REG(0x524) = 8u;
    PWM1_REG(0x528) = 164u;
    PWM1_REG(0x52c) = 0u;
    PWM1_REG(0x540) = (u32)(uintptr_t)tiny1;
    PWM1_REG(0x544) = 8u;
    PWM1_REG(0x548) = 251u;
    PWM1_REG(0x54c) = 0u;
    __asm__ volatile ("dmb" ::: "memory");
    PWM1_REG(0x008) = 1u;
    claimed = mode;
}

void mc_alert_board_freq(u8 mode, u32 freq_hz) {
    (void)mode; (void)freq_hz; /* Unused on ARM (EasyDMA handles Tiny). */
}

#else
/* ============================================================================
 * Espressif ESP32-S3 (Xtensa) & ESP32-C6 (RV32) — LEDC Hardware PWM + GPIO Matrix
 * ============================================================================ */
#if defined(ARCH_XTENSA)
#define ESP_GPIO_BASE       0x60004000u
#define ESP_IO_MUX_BASE     0x60009000u
#define ESP_LEDC_BASE       0x60019000u
#define ESP_SYS_CLK_EN0     0x600C0018u
#define ESP_SYS_RST_EN0     0x600C0020u
#define ESP_SIG_GPIO_OUT    256u
#define ESP_SIG_LEDC_OUT0   73u
#define ESP_OUT_INV_BIT     (1u << 9)
#define ESP_LEDC_CONF_OFF   0x00D0u
#define ESP_IOMUX_OUT_VAL   0x00001800u /* MCU_SEL=1 (GPIO) | FUN_DRV=2 */
#define ESP_IOMUX_HIZ_VAL   0x00001000u /* MCU_SEL=1 (GPIO), input/pull disabled */
#else /* ARCH_RV32 — ESP32-C6 */
#define ESP_GPIO_BASE       0x60091000u
#define ESP_IO_MUX_BASE     0x60090000u
#define ESP_LEDC_BASE       0x60007000u
#define ESP_PCR_LEDC_CONF   0x60096034u
#define ESP_PCR_LEDC_SCLK   0x60096038u
#define ESP_SIG_GPIO_OUT    128u
#define ESP_SIG_LEDC_OUT0   0u
#define ESP_OUT_INV_BIT     (1u << 8)
#define ESP_LEDC_CONF_OFF   0x01F0u
#define ESP_IOMUX_OUT_VAL   0x00001800u /* MCU_SEL=1 (GPIO) | FUN_DRV=2 */
#define ESP_IOMUX_HIZ_VAL   0x00001000u /* MCU_SEL=1 (GPIO), input/pull disabled */
#endif

#ifdef MC_ALERT_TEST_REGS
extern volatile u32 mc_alert_test_regs[];      /* LEDC mock bank [0..0x200) */
extern volatile u32 mc_alert_test_gpio_out[];  /* FUNC_OUT_SEL[0..48] */
extern volatile u32 mc_alert_test_iomux[];     /* IO_MUX[0..48] */
extern volatile u32 mc_alert_test_gpio_en[2];  /* ENABLE / ENABLE1 */
extern volatile u32 mc_alert_test_gpio_lv[2];  /* OUT / OUT1 */
extern volatile u32 mc_alert_test_clk[2];      /* CLK_EN / RST_EN or PCR */
#define LEDC_REG(off)       mc_alert_test_regs[(off)/4u]
#else
#define LEDC_REG(off)       (*(volatile u32 *)(uintptr_t)(ESP_LEDC_BASE + (off)))
#endif

#if MC_ALERT_HAS_PIEZO || defined(MC_ALERT_EXT_LED)
static void esp_pin_level(u32 pin, u32 hi) {
    if (pin >= 49u) return;
#ifdef MC_ALERT_TEST_REGS
    u32 w = pin >> 5, b = 1u << (pin & 31u);
    if (hi) mc_alert_test_gpio_lv[w] |= b; else mc_alert_test_gpio_lv[w] &= ~b;
#else
    if (pin < 32u) {
        *(volatile u32 *)(uintptr_t)(ESP_GPIO_BASE + (hi ? 0x08u : 0x0Cu)) = 1u << pin;
    } else {
        *(volatile u32 *)(uintptr_t)(ESP_GPIO_BASE + (hi ? 0x14u : 0x18u)) = 1u << (pin - 32u);
    }
#endif
}

static void esp_pin_enable(u32 pin, u32 en) {
    if (pin >= 49u) return;
#ifdef MC_ALERT_TEST_REGS
    u32 w = pin >> 5, b = 1u << (pin & 31u);
    if (en) mc_alert_test_gpio_en[w] |= b; else mc_alert_test_gpio_en[w] &= ~b;
#else
    if (pin < 32u) {
        *(volatile u32 *)(uintptr_t)(ESP_GPIO_BASE + (en ? 0x24u : 0x28u)) = 1u << pin;
    } else {
        *(volatile u32 *)(uintptr_t)(ESP_GPIO_BASE + (en ? 0x30u : 0x34u)) = 1u << (pin - 32u);
    }
#endif
}

static void esp_pin_func(u32 pin, u32 sig) {
    if (pin >= 49u) return;
#ifdef MC_ALERT_TEST_REGS
    mc_alert_test_gpio_out[pin] = sig;
#else
    *(volatile u32 *)(uintptr_t)(ESP_GPIO_BASE + 0x554u + pin * 4u) = sig;
#endif
}

static void esp_pin_iomux(u32 pin, u32 val) {
    if (pin >= 49u) return;
#ifdef MC_ALERT_TEST_REGS
    mc_alert_test_iomux[pin] = val;
#else
    *(volatile u32 *)(uintptr_t)(ESP_IO_MUX_BASE + 4u + pin * 4u) = val;
#endif
}
#endif

#if MC_ALERT_HAS_PIEZO
static void esp_ledc_clk(u32 on) {
#if defined(ARCH_XTENSA)
#ifdef MC_ALERT_TEST_REGS
    if (on) { mc_alert_test_clk[0] |= (1u << 11); mc_alert_test_clk[1] &= ~(1u << 11); }
    else    { mc_alert_test_clk[0] &= ~(1u << 11); }
#else
    volatile u32 *clk = (volatile u32 *)(uintptr_t)ESP_SYS_CLK_EN0;
    volatile u32 *rst = (volatile u32 *)(uintptr_t)ESP_SYS_RST_EN0;
    if (on) { *clk |= (1u << 11); *rst &= ~(1u << 11); }
    else    { *clk &= ~(1u << 11); }
#endif
#else /* ESP32-C6 PCR */
#ifdef MC_ALERT_TEST_REGS
    if (on) { mc_alert_test_clk[0] = 1u; mc_alert_test_clk[1] = (1u << 22) | (3u << 20); }
    else    { mc_alert_test_clk[0] = 0u; mc_alert_test_clk[1] = 0u; }
#else
    volatile u32 *conf = (volatile u32 *)(uintptr_t)ESP_PCR_LEDC_CONF;
    volatile u32 *sclk = (volatile u32 *)(uintptr_t)ESP_PCR_LEDC_SCLK;
    if (on) { *conf = (*conf | 1u) & ~2u; *sclk = (1u << 22) | (3u << 20); }
    else    { *conf &= ~1u; *sclk = 0u; }
#endif
#endif
}
#endif /* MC_ALERT_HAS_PIEZO */

#ifdef MC_ALERT_EXT_LED
void mc_alert_board_ext_led(u8 on) {
    u32 ext_pin = mc_alert_ext_led_pin();
    if (ext_pin >= 49u) return;
    if (!on) {
        esp_pin_enable(ext_pin, 0u);
        esp_pin_level(ext_pin, 0u);
        esp_pin_func(ext_pin, ESP_SIG_GPIO_OUT);
        esp_pin_iomux(ext_pin, ESP_IOMUX_HIZ_VAL);
        return;
    }
    esp_pin_iomux(ext_pin, ESP_IOMUX_OUT_VAL);
    esp_pin_func(ext_pin, ESP_SIG_GPIO_OUT);
    esp_pin_level(ext_pin, 1u);
    esp_pin_enable(ext_pin, 1u);
}
u32 mc_alert_board_ext_stopped(void) { return 0u; }
#endif

static u8 esp_claimed_mode, esp_held_mode;

#if MC_ALERT_HAS_PIEZO
static void esp_piezo_release_unused(u8 keep_mode) {
    if (esp_held_mode == 2u && keep_mode < 2u) {
        u32 pb = mc_alert_piezo_b_pin();
        esp_pin_enable(pb, 0u);
        esp_pin_iomux(pb, ESP_IOMUX_HIZ_VAL);
        esp_held_mode = 1u;
    }
    if (esp_held_mode >= 1u && keep_mode == 0u) {
        u32 pa = mc_alert_piezo_a_pin();
        esp_pin_enable(pa, 0u);
        esp_pin_iomux(pa, ESP_IOMUX_HIZ_VAL);
        esp_held_mode = 0u;
    }
}
#endif

static void esp_tone_stop(void) {
#if MC_ALERT_HAS_PIEZO
    if (esp_claimed_mode) {
        u32 pa = mc_alert_piezo_a_pin();
        u32 pb = mc_alert_piezo_b_pin();
        /* Drive claimed piezo line(s) equal-low before disabling LEDC. */
        esp_pin_level(pa, 0u);
        esp_pin_func(pa, ESP_SIG_GPIO_OUT);
        if (esp_claimed_mode == 2u) {
            esp_pin_level(pb, 0u);
            esp_pin_func(pb, ESP_SIG_GPIO_OUT);
        }
        LEDC_REG(0x00) = (1u << 4); /* SIG_OUT_EN=0, IDLE_LV=0, PARA_UP=1 */
#if defined(ARCH_XTENSA)
        LEDC_REG(0xA0) = (1u << 22) | (1u << 23); /* PAUSE | RST */
#else
        LEDC_REG(0xA0) = (1u << 23) | (1u << 24); /* PAUSE | RST */
#endif
        LEDC_REG(ESP_LEDC_CONF_OFF) = 0u;
        esp_ledc_clk(0u);
        esp_claimed_mode = 0u;
    }
    esp_piezo_release_unused(mc_alert_config[1]);
#else
    esp_claimed_mode = 0u;
    esp_held_mode = 0u;
#endif
}

#if MC_ALERT_HAS_PIEZO
/* 40 MHz XTAL_CLK with DUTY_RES=8 (256 steps) -> clk_div = 40,000,000 / freq_hz
 * (exact 10.8 fixed-point: 2^8 cancels the 256 divisor, zero runtime division). */
static u32 esp_freq_div(u32 freq_hz) {
    if (freq_hz == 3000u) return 13333u;
    if (freq_hz == 3367u) return 11880u;
    return 20000u; /* 2000 Hz default */
}
#endif

void mc_alert_board_freq(u8 mode, u32 freq_hz) {
    esp_tone_stop();
#if MC_ALERT_HAS_PIEZO
    if ((mode != 1u && mode != 2u) || !freq_hz) return;
    u32 div = esp_freq_div(freq_hz);
    esp_ledc_clk(1u);
    LEDC_REG(ESP_LEDC_CONF_OFF) = (1u << 31) | 3u; /* CLK_EN=1, XTAL_CLK (40 MHz) */
#if defined(ARCH_XTENSA)
    LEDC_REG(0xA0) = 8u | (div << 4) | (1u << 23); /* DUTY_RES=8, RST=1 */
    LEDC_REG(0xA0) = 8u | (div << 4) | (1u << 25); /* RST=0, PARA_UP=1 */
#else /* ESP32-C6 */
    LEDC_REG(0xA0) = 8u | (div << 5) | (1u << 24); /* DUTY_RES=8, RST=1 */
    LEDC_REG(0xA0) = 8u | (div << 5) | (1u << 26); /* RST=0, PARA_UP=1 */
#endif
    LEDC_REG(0x04) = 0u;           /* HPOINT = 0 */
    LEDC_REG(0x08) = 128u << 4;    /* 50% duty (128 / 256) */
    LEDC_REG(0x00) = (1u << 2) | (1u << 4); /* TIMER_SEL=0, SIG_OUT_EN=1, PARA_UP=1 */
    LEDC_REG(0x0C) = (1u << 31);   /* DUTY_START=1 */

    u32 pa = mc_alert_piezo_a_pin();
    u32 pb = mc_alert_piezo_b_pin();
    esp_pin_iomux(pa, ESP_IOMUX_OUT_VAL);
    esp_pin_level(pa, 0u);
    esp_pin_func(pa, ESP_SIG_LEDC_OUT0);
    esp_pin_enable(pa, 1u);
    if (mode == 2u) {
        /* Bridge B gets hardware-inverted LEDC CH0 (exact 180 deg phase). */
        esp_pin_iomux(pb, ESP_IOMUX_OUT_VAL);
        esp_pin_level(pb, 0u);
        esp_pin_func(pb, ESP_SIG_LEDC_OUT0 | ESP_OUT_INV_BIT);
        esp_pin_enable(pb, 1u);
    }
    esp_claimed_mode = mode;
    if (mode > esp_held_mode) esp_held_mode = mode;
#else
    (void)mode; (void)freq_hz;
#endif
}

void mc_alert_board_tone(u8 mode, u32 duration_ms) {
    if ((mode != 1u && mode != 2u) || !duration_ms) {
        esp_tone_stop();
        return;
    }
    mc_alert_board_freq(mode, 2000u);
}

void mc_alert_board_tiny_start(u8 mode) {
    mc_alert_board_freq(mode, 3000u);
}
#endif /* ARCH_ARM vs ESP32-S3/C6 */
#endif /* MC_ALERT_FEATURE */
