/* ============================================================================
 * MeshCore Pure Xtensa LX6 Assembly — Classic ESP32 Watchdogs, TIMG0 1 MHz
 * Monotonic Clock, Idle Sleep & Reboot HAL
 *
 * Registers verified against ESP-IDF components/soc/esp32/register/soc/:
 *   DPORT     = 0x3FF00000 (PERIP_CLK_EN +0x0C0)
 *   RTC_CNTL  = 0x3FF48000 (OPTIONS0 +0x00, SLP_TIMER0 +0x04, SLP_TIMER1 +0x08,
 *                           TIME_UPDATE +0x0C, TIME0 +0x10, TIME1 +0x14,
 *                           STATE0 +0x18, WAKEUP_STATE +0x38, STORE0 +0x4C,
 *                           WDTCONFIG0 +0x8C, WDTFEED +0xA0, WDTWPROTECT +0xA4)
 *   TIMG0     = 0x3FF5F000 (T0CONFIG +0x00, T0LO +0x04, T0HI +0x08,
 *                           T0UPDATE +0x0C, T0LOADLO +0x18, T0LOADHI +0x1C,
 *                           T0LOAD +0x20, WDTCONFIG0 +0x48, WDTCONFIG1 +0x4C,
 *                           WDTCONFIG2 +0x50, WDTFEED +0x60, WDTWPROTECT +0x64)
 *   TIMG1     = 0x3FF60000
 *
 * Windowed ABI, dc232b + ESP32 LX6 compatible (ZERO muluh/mulsh/quou/remu/salt).
 * ============================================================================ */

.equ DPORT_PERIP_CLK_EN_REG,    0x3FF000C0
.equ DPORT_TIMG0_CLK_BIT,       (1 << 13)
.equ DPORT_TIMG1_CLK_BIT,       (1 << 15)

.equ RTC_CNTL_BASE,             0x3FF48000
.equ RTC_CNTL_OPTIONS0_OFF,     0x00
.equ RTC_CNTL_SLP_TIMER0_OFF,   0x04
.equ RTC_CNTL_SLP_TIMER1_OFF,   0x08
.equ RTC_CNTL_TIME_UPDATE_OFF,  0x0C
.equ RTC_CNTL_TIME0_OFF,        0x10
.equ RTC_CNTL_TIME1_OFF,        0x14
.equ RTC_CNTL_STATE0_OFF,       0x18
.equ RTC_CNTL_WAKEUP_STATE_OFF, 0x38
.equ RTC_CNTL_STORE0_OFF,       0x4C
.equ RTC_CNTL_WDTCONFIG0_OFF,   0x8C
.equ RTC_CNTL_WDTFEED_OFF,      0xA0
.equ RTC_CNTL_WDTWPROTECT_OFF,  0xA4
.equ RTC_WDT_UNLOCK,            0x50D83AA1
.equ LOW_BATT_RTC_MAGIC,        0x4C424154

.equ TIMG0_BASE,                0x3FF5F000
.equ TIMG1_BASE,                0x3FF60000
.equ TIMG_T0CONFIG_OFF,         0x00
.equ TIMG_T0LO_OFF,             0x04
.equ TIMG_T0HI_OFF,             0x08
.equ TIMG_T0UPDATE_OFF,         0x0C
.equ TIMG_T0LOADLO_OFF,         0x18
.equ TIMG_T0LOADHI_OFF,         0x1C
.equ TIMG_T0LOAD_OFF,           0x20
.equ TIMG_WDTCONFIG0_OFF,       0x48
.equ TIMG_WDTCONFIG1_OFF,       0x4C
.equ TIMG_WDTCONFIG2_OFF,       0x50
.equ TIMG_WDTFEED_OFF,          0x60
.equ TIMG_WDTWPROTECT_OFF,      0x64

/* T0CONFIG: EN(31) | INCREASE(30) | DIVIDER=80 (80 MHz APB / 80 = 1 MHz = 1 us/tick) */
.equ TIMG_T0_1MHZ_CFG,          ((1 << 31) | (1 << 30) | (80 << 13))

    .weak g_esp_sim_flash_ptr

    .bss
    .align 4
g_esp32_sim_ms: .space 4

    .text

/* ----------------------------------------------------------------------------
 * void hal_wdt_disable(void)
 *   Disables RTC WDT, TIMG0 WDT, TIMG1 WDT and starts TIMG0 T0 @ 1 MHz.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_wdt_disable, "ax", @progbits
    .align 4
    .literal_position
    .global hal_wdt_disable
    .type hal_wdt_disable, @function
hal_wdt_disable:
    entry   sp, 16

    /* 1. Disable RTC WDT */
    movi    a4, RTC_CNTL_BASE
    movi    a5, RTC_WDT_UNLOCK
    movi    a6, 0
    s32i    a5, a4, RTC_CNTL_WDTWPROTECT_OFF
    memw
    s32i    a6, a4, RTC_CNTL_WDTCONFIG0_OFF
    s32i    a6, a4, RTC_CNTL_WDTFEED_OFF
    memw
    s32i    a6, a4, RTC_CNTL_WDTWPROTECT_OFF

    /* 2. Ensure TIMG0 & TIMG1 peripheral clocks are enabled in DPORT */
    movi    a4, DPORT_PERIP_CLK_EN_REG
    l32i    a7, a4, 0
    movi    a8, (DPORT_TIMG0_CLK_BIT | DPORT_TIMG1_CLK_BIT)
    or      a7, a7, a8
    s32i    a7, a4, 0
    memw

    /* 3. Disable TIMG0 WDT */
    movi    a4, TIMG0_BASE
    s32i    a5, a4, TIMG_WDTWPROTECT_OFF
    memw
    s32i    a6, a4, TIMG_WDTCONFIG0_OFF
    memw
    s32i    a6, a4, TIMG_WDTWPROTECT_OFF

    /* 4. Disable TIMG1 WDT */
    movi    a4, TIMG1_BASE
    s32i    a5, a4, TIMG_WDTWPROTECT_OFF
    memw
    s32i    a6, a4, TIMG_WDTCONFIG0_OFF
    memw
    s32i    a6, a4, TIMG_WDTWPROTECT_OFF

    /* 5. Configure & start TIMG0 Timer0 free-running up-counter at 1 MHz */
    movi    a4, TIMG0_BASE
    s32i    a6, a4, TIMG_T0CONFIG_OFF
    s32i    a6, a4, TIMG_T0LOADLO_OFF
    s32i    a6, a4, TIMG_T0LOADHI_OFF
    movi    a7, 1
    s32i    a7, a4, TIMG_T0LOAD_OFF
    memw
    movi    a7, TIMG_T0_1MHZ_CFG
    s32i    a7, a4, TIMG_T0CONFIG_OFF
    memw

    retw.n
    .size hal_wdt_disable, .-hal_wdt_disable


/* ----------------------------------------------------------------------------
 * void hal_wdt_arm_20s(void)
 *   Arms TIMG0 WDT for 20-second system reset (prescaler=40000 -> 0.5 ms/tick,
 *   stage0 hold=40000 ticks = 20 s).
 * ---------------------------------------------------------------------------- */
    .section .text.hal_wdt_arm_20s, "ax", @progbits
    .align 4
    .literal_position
    .global hal_wdt_arm_20s
    .type hal_wdt_arm_20s, @function
hal_wdt_arm_20s:
    entry   sp, 16
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Lwdt_arm_done
1:
    movi    a4, TIMG0_BASE
    movi    a5, RTC_WDT_UNLOCK
    s32i    a5, a4, TIMG_WDTWPROTECT_OFF
    memw
    movi    a6, 0
    s32i    a6, a4, TIMG_WDTCONFIG0_OFF
    /* WDTCONFIG1[31:16] = clk_prescale = 40000 (80 MHz / 40000 = 2 kHz = 0.5 ms) */
    movi    a7, (40000 << 16)
    s32i    a7, a4, TIMG_WDTCONFIG1_OFF
    /* WDTCONFIG2 = stage0 hold = 40000 ticks = 20,000 ms */
    movi    a7, 40000
    s32i    a7, a4, TIMG_WDTCONFIG2_OFF
    /* WDTCONFIG0: EN(31) | STG0=3 (sys reset, bits 30:29) | SYS_RESET_LEN=7(17:15) | CPU_RESET_LEN=7(20:18) */
    movi    a7, 0xE01F8000
    s32i    a7, a4, TIMG_WDTCONFIG0_OFF
    movi    a7, 1
    s32i    a7, a4, TIMG_WDTFEED_OFF
    memw
    s32i    a6, a4, TIMG_WDTWPROTECT_OFF
    memw
.Lwdt_arm_done:
    retw.n
    .size hal_wdt_arm_20s, .-hal_wdt_arm_20s


/* ----------------------------------------------------------------------------
 * void hal_wdt_feed(void)
 * ---------------------------------------------------------------------------- */
    .section .text.hal_wdt_feed, "ax", @progbits
    .align 4
    .literal_position
    .global hal_wdt_feed
    .type hal_wdt_feed, @function
hal_wdt_feed:
    entry   sp, 16
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Lwdt_feed_done
1:
    movi    a4, TIMG0_BASE
    movi    a5, RTC_WDT_UNLOCK
    movi    a6, 1
    movi    a7, 0
    s32i    a5, a4, TIMG_WDTWPROTECT_OFF
    memw
    s32i    a6, a4, TIMG_WDTFEED_OFF
    memw
    s32i    a7, a4, TIMG_WDTWPROTECT_OFF
.Lwdt_feed_done:
    retw.n
    .size hal_wdt_feed, .-hal_wdt_feed


/* ----------------------------------------------------------------------------
 * u32 hal_millis(void)
 *   Returns monotonic milliseconds from TIMG0 Timer0 (1 MHz / 1000 via xt_udiv64_32).
 * ---------------------------------------------------------------------------- */
    .section .text.hal_millis, "ax", @progbits
    .align 4
    .literal_position
    .global hal_millis
    .type hal_millis, @function
hal_millis:
    entry   sp, 32
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, .Lms_hw
    l32i    a4, a4, 0
    beqz    a4, .Lms_hw
    movi    a4, g_esp32_sim_ms
    l32i    a2, a4, 0
    addi    a2, a2, 1
    s32i    a2, a4, 0
    retw.n
.Lms_hw:
    movi    a4, TIMG0_BASE
    movi    a5, 1
    s32i    a5, a4, TIMG_T0UPDATE_OFF
    memw
    l32i    a10, a4, TIMG_T0LO_OFF
    l32i    a11, a4, TIMG_T0HI_OFF
    movi    a12, 1000
    call8   xt_udiv64_32
    mov     a2, a10
    retw.n
    .size hal_millis, .-hal_millis


/* ----------------------------------------------------------------------------
 * void hal_delay_ms(u32 ms)
 * ---------------------------------------------------------------------------- */
    .section .text.hal_delay_ms, "ax", @progbits
    .align 4
    .literal_position
    .global hal_delay_ms
    .type hal_delay_ms, @function
hal_delay_ms:
    entry   sp, 32
    beqz    a2, .Ldly_done
    mov     a4, a2
    movi    a5, g_esp_sim_flash_ptr
    beqz    a5, 1f
    l32i    a5, a5, 0
    beqz    a5, 1f
    movi    a6, g_esp32_sim_ms
    l32i    a7, a6, 0
    add     a7, a7, a4
    s32i    a7, a6, 0
    retw.n
1:
    call8   hal_millis
    mov     a5, a10                 /* t0 */
.Ldly_loop:
    call8   hal_millis
    sub     a6, a10, a5
    bltu    a6, a4, .Ldly_loop
.Ldly_done:
    retw.n
    .size hal_delay_ms, .-hal_delay_ms


/* ----------------------------------------------------------------------------
 * u32 hal_idle_sleep_ms(u32 max_ms) / void hal_idle_ms(u32 ms) / hal_idle_yield_ms
 *   Light sleep using Xtensa TIMER0 (ccompare0, IRQ 6) + waiti 0 in <= 10 ms slices.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_idle_sleep_ms, "ax", @progbits
    .align 4
    .literal_position
    .global hal_idle_sleep_ms
    .type hal_idle_sleep_ms, @function
hal_idle_sleep_ms:
    entry   sp, 32
    beqz    a2, .Lislp_zero
    mov     a4, a2
    movi    a5, 10
    bltu    a4, a5, 1f
    mov     a4, a5                  /* cap single idle slice to 10 ms for UART/BTN/DIO1 */
1:
    movi    a5, g_esp_sim_flash_ptr
    beqz    a5, .Lislp_hw
    l32i    a5, a5, 0
    beqz    a5, .Lislp_hw
    movi    a6, g_esp32_sim_ms
    l32i    a7, a6, 0
    add     a7, a7, a4
    s32i    a7, a6, 0
    mov     a2, a4
    retw.n

.Lislp_hw:
    call8   hal_millis
    mov     a5, a10                 /* t_start */

    /* Arm Xtensa CCOMPARE0 = CCOUNT + slice_ms * 80000 (assuming 80 MHz CPU;
     * if running at 160 MHz slice is half as long, still completely safe). */
    movi    a6, 80000
    mull    a6, a4, a6
    rsr     a7, ccount
    add     a7, a7, a6
    wsr     a7, ccompare0
    rsr     a7, intenable
    movi    a8, (1 << 6)
    or      a7, a7, a8
    wsr     a7, intenable
    rsync
    waiti   0
    /* Disable TIMER0 IRQ after wakeup */
    rsr     a7, intenable
    movi    a8, ~(1 << 6)
    and     a7, a7, a8
    wsr     a7, intenable
    movi    a7, 0
    wsr     a7, ccompare0
    rsync

    call8   hal_millis
    sub     a2, a10, a5
    retw.n
.Lislp_zero:
    movi    a2, 0
    retw.n
    .size hal_idle_sleep_ms, .-hal_idle_sleep_ms

    .section .text.hal_idle_ms, "ax", @progbits
    .align 4
    .literal_position
    .global hal_idle_ms
    .type hal_idle_ms, @function
hal_idle_ms:
    entry   sp, 32
    mov     a10, a2
    call8   hal_idle_sleep_ms
    retw.n
    .size hal_idle_ms, .-hal_idle_ms

    .section .text.hal_idle_yield_ms, "ax", @progbits
    .align 4
    .literal_position
    .global hal_idle_yield_ms
    .type hal_idle_yield_ms, @function
hal_idle_yield_ms:
    entry   sp, 32
    mov     a10, a2
    call8   hal_idle_sleep_ms
    retw.n
    .size hal_idle_yield_ms, .-hal_idle_yield_ms


/* ----------------------------------------------------------------------------
 * Clock scaling hooks (keep APB steady on classic ESP32 for UART0 + TIMG0)
 * ---------------------------------------------------------------------------- */
    .section .text.hal_cpu_set_xtal10, "ax", @progbits
    .align 4
    .global hal_cpu_set_xtal10
    .type hal_cpu_set_xtal10, @function
hal_cpu_set_xtal10:
    entry   sp, 16
    retw.n
    .size hal_cpu_set_xtal10, .-hal_cpu_set_xtal10

    .section .text.hal_cpu_set_xtal40, "ax", @progbits
    .align 4
    .global hal_cpu_set_xtal40
    .type hal_cpu_set_xtal40, @function
hal_cpu_set_xtal40:
    entry   sp, 16
    retw.n
    .size hal_cpu_set_xtal40, .-hal_cpu_set_xtal40

    .section .text.hal_cpu_restore_clock, "ax", @progbits
    .align 4
    .global hal_cpu_restore_clock
    .type hal_cpu_restore_clock, @function
hal_cpu_restore_clock:
    entry   sp, 16
    retw.n
    .size hal_cpu_restore_clock, .-hal_cpu_restore_clock


/* ----------------------------------------------------------------------------
 * u32 hal_is_sim(void)
 * ---------------------------------------------------------------------------- */
    .section .text.hal_is_sim, "ax", @progbits
    .align 4
    .literal_position
    .global hal_is_sim
    .type hal_is_sim, @function
hal_is_sim:
    entry   sp, 16
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, .Lsim_no
    l32i    a4, a4, 0
    beqz    a4, .Lsim_no
    movi    a2, 1
    retw.n
.Lsim_no:
    movi    a2, 0
    retw.n
    .size hal_is_sim, .-hal_is_sim


/* ----------------------------------------------------------------------------
 * void hal_reboot(void) — placed in IRAM so crash/OTA reboot never needs flash
 * ---------------------------------------------------------------------------- */
    .section .iram0.text, "ax"
    .align 4
    .literal_position
    .global hal_reboot
    .type hal_reboot, @function
hal_reboot:
    entry   sp, 16
    movi    a4, RTC_CNTL_BASE
    l32i    a5, a4, RTC_CNTL_OPTIONS0_OFF
    movi    a6, 0x80000000          /* RTC_CNTL_SW_SYS_RST */
    or      a5, a5, a6
    s32i    a5, a4, RTC_CNTL_OPTIONS0_OFF
    memw
.Lreb_spin:
    j       .Lreb_spin
    .size hal_reboot, .-hal_reboot


/* ----------------------------------------------------------------------------
 * void hal_power_off(void) / u32 hal_deep_sleep_sec(u32 secs) / hal_woke_from_low_batt
 * ---------------------------------------------------------------------------- */
    .section .text.hal_power_off, "ax", @progbits
    .align 4
    .literal_position
    .global hal_power_off
    .type hal_power_off, @function
hal_power_off:
    entry   sp, 16
    movi    a4, RTC_CNTL_BASE
    movi    a5, 0
    s32i    a5, a4, RTC_CNTL_WAKEUP_STATE_OFF
    l32i    a5, a4, RTC_CNTL_STATE0_OFF
    movi    a6, 0x80000000          /* RTC_CNTL_SLEEP_EN */
    or      a5, a5, a6
    s32i    a5, a4, RTC_CNTL_STATE0_OFF
    memw
.Lpo_spin:
    waiti   0
    j       .Lpo_spin
    .size hal_power_off, .-hal_power_off

    .section .text.hal_deep_sleep_sec, "ax", @progbits
    .align 4
    .literal_position
    .global hal_deep_sleep_sec
    .type hal_deep_sleep_sec, @function
hal_deep_sleep_sec:
    entry   sp, 32
    movi    a4, RTC_CNTL_BASE
    /* Mark low-battery deep sleep in RTC_CNTL_STORE0_REG */
    movi    a5, LOW_BATT_RTC_MAGIC
    s32i    a5, a4, RTC_CNTL_STORE0_OFF

    /* Latch current 48-bit RTC slow clock (~150 kHz internal RC) */
    movi    a5, 0x80000000
    s32i    a5, a4, RTC_CNTL_TIME_UPDATE_OFF
    memw
    l32i    a6, a4, RTC_CNTL_TIME0_OFF
    l32i    a7, a4, RTC_CNTL_TIME1_OFF

    /* delta = secs * 150000 (computed without muluh: secs * 150000 <= 32b for <= 28633 s) */
    movi    a8, 28000
    bltu    a2, a8, 1f
    mov     a2, a8
1:
    movi    a8, 150000
    mull    a8, a2, a8
    add     a9, a6, a8
    bgeu    a9, a6, 2f
    addi    a7, a7, 1
2:
    s32i    a9, a4, RTC_CNTL_SLP_TIMER0_OFF
    movi    a8, 0xFFFF
    and     a7, a7, a8
    movi    a8, (1 << 16)           /* MAIN_TIMER_ALARM_EN */
    or      a7, a7, a8
    s32i    a7, a4, RTC_CNTL_SLP_TIMER1_OFF

    /* Enable timer wakeup (bit 3 shifted by WAKEUP_ENA_S=11 -> BIT(14)) */
    movi    a5, (1 << 14)
    s32i    a5, a4, RTC_CNTL_WAKEUP_STATE_OFF
    memw
    l32i    a5, a4, RTC_CNTL_STATE0_OFF
    movi    a6, 0x80000000
    or      a5, a5, a6
    s32i    a5, a4, RTC_CNTL_STATE0_OFF
    memw
    movi    a2, 0
    retw.n
    .size hal_deep_sleep_sec, .-hal_deep_sleep_sec

    .section .text.hal_woke_from_low_batt, "ax", @progbits
    .align 4
    .literal_position
    .global hal_woke_from_low_batt
    .type hal_woke_from_low_batt, @function
hal_woke_from_low_batt:
    entry   sp, 16
    movi    a4, RTC_CNTL_BASE
    l32i    a5, a4, RTC_CNTL_STORE0_OFF
    movi    a6, LOW_BATT_RTC_MAGIC
    bne     a5, a6, .Lwlb_no
    movi    a6, 0
    s32i    a6, a4, RTC_CNTL_STORE0_OFF
    memw
    movi    a2, 1
    retw.n
.Lwlb_no:
    movi    a2, 0
    retw.n
    .size hal_woke_from_low_batt, .-hal_woke_from_low_batt
