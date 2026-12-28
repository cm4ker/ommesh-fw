/* ============================================================================
 * MeshCore Pure ARM Thumb-2 — nRF52840 CLOCK, RTC1 Millisecond Timer & WDT
 * ============================================================================ */
    .syntax unified
    .thumb
    .include "meshcore_consts.inc"

    .equ NRF_CLOCK_BASE,        0x40000000
    .equ CLK_TASKS_HFCLKSTART,  0x000
    .equ CLK_TASKS_HFCLKSTOP,   0x004
    .equ CLK_TASKS_LFCLKSTART,  0x008
    .equ CLK_TASKS_LFCLKSTOP,   0x00C
    .equ CLK_EVENTS_HFSTARTED,  0x100
    .equ CLK_EVENTS_LFSTARTED,  0x104
    .equ CLK_LFCLKSTAT,         0x418
    .equ POWER_USBREGSTATUS,    0x438
    .equ CLK_LFCLKSRC,          0x518
    .equ PWR_DCDCEN,            0x578

    .ifndef NRF_RTC1_BASE           /* the ARM harness supplies a RAM peripheral */
    .equ NRF_RTC1_BASE,         0x40011000
    .endif
    .equ RTC_TASKS_START,       0x000
    .equ RTC_TASKS_STOP,        0x004
    .equ RTC_TASKS_CLEAR,       0x008
    .equ RTC_EVENTS_OVRFLW,     0x104
    .equ RTC_EVENTS_COMPARE0,   0x140
    .equ RTC_INTENSET,          0x304
    .equ RTC_COUNTER,           0x504
    .equ RTC_WRAP_MS,           16384000     /* 2^24 ticks at 1024 Hz */
    .equ RTC_PRESCALER,         0x508
    .equ RTC_CC0,               0x540

    .equ NRF_WDT_BASE,          0x40010000
    .equ WDT_TASKS_START,       0x000
    .equ WDT_RR0,               0x600
    .equ WDT_RELOAD_VAL,        0x6E524635
    .equ WDT_CRV,               0x504
    .equ WDT_RREN,              0x508
    .equ WDT_CONFIG,            0x50C
    .equ WDT_CONFIG_RUN_SLEEP,  (1 << 0)
    .equ WDT_CONFIG_RUN_HALT,   (1 << 3)

    .equ NVIC_ISER0,            0xE000E100
    .equ NVIC_ICPR1,            0xE000E284
    .equ NVIC_IPR_RTC1,         0xE000E411  /* IRQ 17 priority byte (P3 = 0x60 for SoftDevice!) */
    .equ RTC1_IRQ_BIT,          (1 << 17)
    .equ FPU_IRQ_BIT,           (1 << 6)  /* nRF52840 IRQ 38 = FPU (38 - 32 = 6) */
    .equ SVC_SD_APP_EVT_WAIT,   0x41

    .include "board_desc_consts.inc"

    .weak usbd_rx_head
    .weak usbd_rx_tail
    .weak gps_rx_head
    .weak gps_rx_tail
    .weak sd_evt_pending
    .weak sd_enabled_flag
    .weak hal_radio_irq
    .weak hal_gpio_read
    .weak g_board_desc

    .bss
    .align 2
rtc1_ms_epoch:
    .word 0                         /* completed overflows in ms; bit 0 = ISR handoff */

    .text

/* ----------------------------------------------------------------------------
 * void hal_clock_init()
 * Enables DC/DC, starts HFCLK (32 MHz XTAL) and LFCLK (XTAL/RC per g_board_desc),
 * and starts RTC1 at 1024 Hz (prescaler = 31) with overflow IRQ enabled.
 * ---------------------------------------------------------------------------- */
    .global hal_clock_init
    .type hal_clock_init, %function
    .thumb_func
hal_clock_init:
    push    {r4-r5, lr}
    ldr     r4, =NRF_CLOCK_BASE

    /* Enable REG1 DC/DC converter ONLY on boards with external DCC inductor (HW_CAP_DCDC),
     * cutting active CPU/radio power nearly in half; keep LDO on boards without inductor! */
    ldr     r5, =g_board_desc
    cmp     r5, #0
    beq     0f
    ldr     r0, [r5, #BDESC_HW_CAPS]
    tst     r0, #HW_CAP_DCDC
    beq     0f
    movs    r0, #1
    str     r0, [r4, #PWR_DCDCEN]
0:

    /* Start 32 MHz HFCLK crystal ONLY when USB VBUS is present (bit 0 of POWER->USBREGSTATUS);
     * on battery, keep HFINT (auto-off in WFE -> ~2-3 uA) and let SoftDevice manage HFXO! */
    ldr     r0, [r4, #POWER_USBREGSTATUS]
    tst     r0, #1
    beq     2f
    movs    r0, #0
    str     r0, [r4, #CLK_EVENTS_HFSTARTED]
    movs    r0, #1
    str     r0, [r4, #CLK_TASKS_HFCLKSTART]
    ldr     r1, =200000
1:
    ldr     r0, [r4, #CLK_EVENTS_HFSTARTED]
    cmp     r0, #0
    bne     2f
    subs    r1, r1, #1
    bne     1b
2:
    /* Stop LFCLK before modifying LFCLKSRC (nRF52840 PS §5.4.2.3), then start.
     * If WDT is already running across a soft reset, TASKS_LFCLKSTOP is ignored
     * by hardware and LFCLKSTAT.STATE stays 1: keep LFCLK started and proceed. */
    movs    r0, #1
    str     r0, [r4, #CLK_TASKS_LFCLKSTOP]
    ldr     r1, =200000
21:
    ldr     r0, [r4, #CLK_LFCLKSTAT]
    tst     r0, #(1 << 16)
    beq     22f
    subs    r1, r1, #1
    bne     21b
    movs    r0, #1
    str     r0, [r4, #CLK_TASKS_LFCLKSTART]
    b       4f                      /* LFCLK already running (e.g. WDT-locked) */
22:
    ldr     r5, =g_board_desc
    ldrb    r0, [r5, #BDESC_LFCLK_SRC]
    str     r0, [r4, #CLK_LFCLKSRC]
    movs    r0, #0
    str     r0, [r4, #CLK_EVENTS_LFSTARTED]
    movs    r0, #1
    str     r0, [r4, #CLK_TASKS_LFCLKSTART]
    ldr     r1, =8000000            /* ~625 ms max guard for 32.768 kHz LFXO startup */
3:
    ldr     r0, [r4, #CLK_EVENTS_LFSTARTED]
    cmp     r0, #0
    bne     4f
    subs    r1, r1, #1
    bne     3b
4:
    /* Configure RTC1: prescaler=31 -> 32768 / 32 = 1024 Hz */
    ldr     r4, =NRF_RTC1_BASE
    movs    r0, #1
    str     r0, [r4, #RTC_TASKS_STOP]
    str     r0, [r4, #RTC_TASKS_CLEAR]
    movs    r0, #31
    str     r0, [r4, #RTC_PRESCALER]
    movs    r0, #10                 /* Initial 10ms wake compare */
    str     r0, [r4, #RTC_CC0]
    movs    r0, #0
    str     r0, [r4, #RTC_EVENTS_OVRFLW]
    str     r0, [r4, #RTC_EVENTS_COMPARE0]
    ldr     r0, =0x00010002         /* OVRFLW (bit 1) | COMPARE0 (bit 16) */
    str     r0, [r4, #RTC_INTENSET]

    /* Set RTC1 IRQ (17) priority = P3 (0x60) BEFORE enabling in NVIC so SoftDevice S140
     * never faults on an app interrupt at priority 0! */
    ldr     r1, =NVIC_IPR_RTC1
    movs    r0, #0x60
    strb    r0, [r1]
    ldr     r1, =NVIC_ISER0
    mov     r0, #RTC1_IRQ_BIT
    str     r0, [r1]

    movs    r0, #1
    str     r0, [r4, #RTC_TASKS_START]

    pop     {r4-r5, pc}
    .size hal_clock_init, . - hal_clock_init


/* ----------------------------------------------------------------------------
 * RTC1_IRQHandler: handles OVRFLW (upper epoch) and periodic 10ms COMPARE0 wake
 * ---------------------------------------------------------------------------- */
    .global RTC1_IRQHandler
    .type RTC1_IRQHandler, %function
    .thumb_func
RTC1_IRQHandler:
    ldr     r0, =NRF_RTC1_BASE
    ldr     r1, [r0, #RTC_EVENTS_OVRFLW]
    cmp     r1, #0
    beq     1f
    ldr     r2, =rtc1_ms_epoch
    ldr     r3, [r2]
    adds    r1, r3, #1              /* mark carry before clearing hardware latch */
    str     r1, [r2]
    movs    r1, #0
    str     r1, [r0, #RTC_EVENTS_OVRFLW]
    ldr     r1, [r0, #RTC_EVENTS_OVRFLW]   /* nRF52 event-clear readback */
    add.w   r3, r3, #RTC_WRAP_MS    /* even epoch replaces the handoff marker */
    str     r3, [r2]
1:
    ldr     r1, [r0, #RTC_EVENTS_COMPARE0]
    cmp     r1, #0
    beq     2f
    movs    r1, #10                 /* re-arm ~10ms wake so WFE never stalls */
3:
    movs    r2, #0
    str     r2, [r0, #RTC_EVENTS_COMPARE0]
    ldr     r2, [r0, #RTC_COUNTER]
    adds    r3, r2, r1
    bic     r3, r3, #0xFF000000
    str     r3, [r0, #RTC_CC0]
    dsb
    /* Guard against S140 (P0/P1) / USBD (P2) preemption between COUNTER read and CC0 write
     * and nRF52840 PS §6.22.7 (+1 tick margin): retry unless (CC0 - COUNTER) in [2, r1]. */
    ldr     r2, [r0, #RTC_COUNTER]
    subs    r2, r3, r2
    bic     r2, r2, #0xFF000000
    cmp     r2, #2
    blo     3b
    cmp     r2, r1
    bhi     3b
2:
    dsb
    bx      lr
    .size RTC1_IRQHandler, . - RTC1_IRQHandler


/* ----------------------------------------------------------------------------
 * u32 hal_millis()
 * Returns monotonic milliseconds since boot (mod 2^32, natural wrap 49.71 days).
 * The RTC overflow ISR accumulates completed overflows in milliseconds
 * (2^24 ticks = 16,384,000 ms exactly); the 24-bit counter remainder is
 * converted by mc_rtc_to_ms(). A 32-bit *tick* value must NOT be reconstructed:
 * it wraps after 48.54 days, 1.17 days before the millisecond word wraps, which
 * made hal_millis() jump by +100,663,297 ms (F-STAB-001).
 * A pending hardware overflow already counts even if its IRQ is masked. While
 * clearing the latch, the ISR keeps bit 0 of its old (even) epoch set so a
 * preempting reader sees that same pending carry. Readers never clear the event
 * or wait for the handler. Like the hardware latch, this covers one unserviced
 * rollover (IRQ must run at least once per 4 h 33 min).
 * ------------------------------------------------------------------------- */
    .global hal_millis
    .type hal_millis, %function
    .thumb_func
hal_millis:
    ldr     r12, =rtc1_ms_epoch
1:  ldr     r3, =NRF_RTC1_BASE
    ldr     r0, [r12]
    ldr     r1, [r3, #RTC_COUNTER]
    ldr     r2, [r3, #RTC_EVENTS_OVRFLW]
    orrs    r2, r0                    /* pending event OR ISR handoff bit */
    lsls    r2, r2, #31
    beq     2f
    ldr     r1, [r3, #RTC_COUNTER]    /* first counter may predate the pending wrap */
2:  ldr     r3, [r12]
    cmp     r3, r0
    bne     1b
    cbz     r2, 3f
    bic     r0, r0, #1
    add.w   r0, r0, #RTC_WRAP_MS     /* account for pending wrap, never acknowledge it */
3:  b.w     mc_rtc_to_ms
    .size hal_millis, . - hal_millis


/* ----------------------------------------------------------------------------
 * void hal_delay_ms(u32 ms)
 * Waits ms milliseconds using RTC1 (feeds WDT while spinning).
 * ---------------------------------------------------------------------------- */
    .global hal_delay_ms
    .type hal_delay_ms, %function
    .thumb_func
hal_delay_ms:
    push    {r4-r6, lr}
    mov     r4, r0                  /* target ms */
    cmp     r4, #0
    beq     2f
    bl      hal_millis
    mov     r5, r0                  /* start ms */
    ldr     r6, =100000             /* guard per ms if RTC halted */
    mul     r6, r6, r4
1:
    bl      hal_wdt_feed
    bl      hal_millis
    subs    r0, r0, r5
    cmp     r0, r4
    bhs     2f
    subs    r6, r6, #1
    bne     1b
2:
    pop     {r4-r6, pc}
    .size hal_delay_ms, . - hal_delay_ms


/* ----------------------------------------------------------------------------
 * void hal_wdt_feed()
 * Reloads nRF52840 WDT channel 0 (safe no-op if WDT not running).
 * ---------------------------------------------------------------------------- */
    .global hal_wdt_feed
    .type hal_wdt_feed, %function
    .thumb_func
hal_wdt_feed:
    ldr     r0, =NRF_WDT_BASE
    ldr     r1, =WDT_RELOAD_VAL
    str     r1, [r0, #WDT_RR0]
    bx      lr
    .size hal_wdt_feed, . - hal_wdt_feed


/* ----------------------------------------------------------------------------
 * void hal_wdt_arm_20s()
 * Arms the nRF52840 watchdog for a 20 s safety reset (F-STAB-002).
 * CONFIG = HALT|SLEEP keeps it running while the CPU is halted/sleeping;
 * CRV = 20 s * 32768 Hz = 655360; RREN0 = 1; channel 0 is fed by hal_wdt_feed().
 * CRV, RREN, and CONFIG are locked once the WDT starts.
 * ------------------------------------------------------------------------- */
    .global hal_wdt_arm_20s
    .type hal_wdt_arm_20s, %function
    .thumb_func
hal_wdt_arm_20s:
    ldr     r0, =NRF_WDT_BASE
    movs    r1, #1
    str     r1, [r0, #WDT_RREN]     /* enable reload channel 0 */
    ldr     r1, =655360             /* 20 s at 32768 Hz */
    str     r1, [r0, #WDT_CRV]
    movs    r1, #(WDT_CONFIG_RUN_SLEEP | WDT_CONFIG_RUN_HALT)
    str     r1, [r0, #WDT_CONFIG]
    movs    r1, #1
    str     r1, [r0, #WDT_TASKS_START]
    ldr     r1, =WDT_RELOAD_VAL
    str     r1, [r0, #WDT_RR0]      /* initial feed */
    bx      lr
    .size hal_wdt_arm_20s, . - hal_wdt_arm_20s

/* void hal_wdt_disable(void) — no-op on nRF52840 (WDT cannot be stopped once armed) */
    .section .text.hal_wdt_disable, "ax", %progbits
    .global hal_wdt_disable
    .type hal_wdt_disable, %function
    .thumb_func
hal_wdt_disable:
    bx      lr
    .size hal_wdt_disable, . - hal_wdt_disable

/* u32 hal_woke_from_low_batt(void) — ARM System ON WFE returns directly (always 0) */
    .section .text.hal_woke_from_low_batt, "ax", %progbits
    .global hal_woke_from_low_batt
    .type hal_woke_from_low_batt, %function
    .thumb_func
hal_woke_from_low_batt:
    movs    r0, #0
    bx      lr
    .size hal_woke_from_low_batt, . - hal_woke_from_low_batt
    .text


/* ----------------------------------------------------------------------------
 * void hal_sleep_wfe()
 * nRF52840 Errata 87 FPU sleep fix (dev.16):
 * Clear FPSCR cumulative exception bits (0x9F), read back FPSCR, clear NVIC
 * FPU_IRQn pending bit (IRQ 38 -> ICPR1 bit 6), DSB, then enter System ON WFE.
 * ---------------------------------------------------------------------------- */
    .global hal_sleep_wfe
    .type hal_sleep_wfe, %function
    .thumb_func
hal_sleep_wfe:
    vmrs    r0, fpscr
    bic     r0, r0, #0x9F
    vmsr    fpscr, r0
    vmrs    r0, fpscr               /* flush FPU write before clearing NVIC pending */
    ldr     r1, =NVIC_ICPR1
    movs    r0, #FPU_IRQ_BIT
    str     r0, [r1]                /* unpend FPU_IRQn (IRQ 38) */
    dsb
    /* When SoftDevice S140 is active, use sd_app_evt_wait() so internal BLE radio/timer
     * interrupts stay asleep instead of waking app_main() on every BLE packet. */
    ldr     r0, =sd_enabled_flag
    cmp     r0, #0
    beq     1f
    ldr     r0, [r0]
    cmp     r0, #0
    beq     1f
    svc     #SVC_SD_APP_EVT_WAIT
    bx      lr
1:
    wfe
    bx      lr
    .size hal_sleep_wfe, . - hal_sleep_wfe

/* ----------------------------------------------------------------------------
 * u32 hal_sleep_wfe_ms(u32 max_ms)
 * Dynamic RTC1 System ON WFE sleep:
 *   - Feeds WDT, clamps max_ms <= 2000 ms (well below WDT timeout)
 *   - Programs RTC1->CC0 = (COUNTER + max(2, (max_ms * 1024) / 1000)) & 0xFFFFFF
 *   - Runs nRF52840 Errata 87 FPU clear + WFE (USB IRQ 39, SoftDevice BLE,
 *     GPIOTE DIO1 & BTN remain 100% live and wake in <5 us!)
 *   - Re-arms default 10ms RTC1->CC0 on exit so normal hal_sleep_wfe never stalls
 *   - Returns elapsed ms slept
 * ---------------------------------------------------------------------------- */
    .global hal_idle_sleep_ms
    .type hal_idle_sleep_ms, %function
    .thumb_func
hal_idle_sleep_ms:
    .global hal_idle_yield_ms
    .type hal_idle_yield_ms, %function
    .thumb_func
hal_idle_yield_ms:
    .global hal_sleep_wfe_ms
    .type hal_sleep_wfe_ms, %function
    .thumb_func
hal_sleep_wfe_ms:
    push    {r4-r6, lr}
    mov     r5, r0                  /* max_ms */
    bl      hal_wdt_feed
    cmp     r5, #0
    beq     .Lsms_zero
    movw    r1, #2000
    cmp     r5, r1
    it      hi
    movhi   r5, r1

    bl      hal_millis
    mov     r4, r0                  /* t0 */

    /* ticks = max(3, (max_ms * 1024) / 1000) — >=3 gives safe PS §6.22.7 margin */
    lsls    r1, r5, #10
    movw    r2, #1000
    udiv    r1, r1, r2
    cmp     r1, #3
    it      lo
    movlo   r1, #3

    /* Program dynamic RTC1->CC0 safely against higher-priority IRQ preemption */
    ldr     r6, =NRF_RTC1_BASE
.Lsms_arm:
    movs    r0, #0
    str     r0, [r6, #RTC_EVENTS_COMPARE0]
    ldr     r2, [r6, #RTC_COUNTER]
    adds    r3, r2, r1
    bic     r3, r3, #0xFF000000
    str     r3, [r6, #RTC_CC0]
    dsb
    ldr     r2, [r6, #RTC_COUNTER]
    subs    r2, r3, r2
    bic     r2, r2, #0xFF000000
    cmp     r2, #2
    blo     .Lsms_arm
    cmp     r2, r1
    bhi     .Lsms_arm
    /* Clear latched ARM Cortex-M4 event register (from prior IRQ returns)
     * so the subsequent WFE genuinely sleeps until RTC1 / USBD / BLE / DIO1! */
    sev
    wfe

    /* Race-free check AFTER sev;wfe and BEFORE WFE: if USB RX, SoftDevice BLE,
     * LoRa DIO1, or BTN arrived since app_main polled them, skip WFE immediately. */
    ldr     r0, =usbd_rx_head
    ldr     r1, =usbd_rx_tail
    cmp     r0, #0
    beq     1f
    cmp     r1, #0
    beq     1f
    ldr     r0, [r0]
    ldr     r1, [r1]
    cmp     r0, r1
    bne     .Lsms_wake
1:  ldr     r0, =gps_rx_head
    ldr     r1, =gps_rx_tail
    cmp     r0, #0
    beq     15f
    cmp     r1, #0
    beq     15f
    ldr     r0, [r0]
    ldr     r1, [r1]
    cmp     r0, r1
    bne     .Lsms_wake
15: ldr     r0, =sd_evt_pending
    cmp     r0, #0
    beq     2f
    ldr     r0, [r0]
    cmp     r0, #0
    bne     .Lsms_wake
2:  ldr     r0, =hal_radio_irq
    cmp     r0, #0
    beq     3f
    bl      hal_radio_irq
    cmp     r0, #0
    bne     .Lsms_wake
3:  ldr     r0, =g_board_desc
    ldr     r1, =hal_gpio_read
    cmp     r0, #0
    beq     4f
    cmp     r1, #0
    beq     4f
    ldrb    r0, [r0, #BDESC_BTN_PIN]
    cmp     r0, #0xFF
    beq     4f
    bl      hal_gpio_read
    cmp     r0, #0
    beq     .Lsms_wake
4:
    /* Enter System ON WFE with Errata 87 FPU pending clear */
    bl      hal_sleep_wfe

.Lsms_wake:
    /* Restore default ~10ms RTC1->CC0 cadence after wake (preemption-safe) */
    movs    r1, #10
.Lsms_rearm:
    movs    r0, #0
    str     r0, [r6, #RTC_EVENTS_COMPARE0]
    ldr     r2, [r6, #RTC_COUNTER]
    adds    r3, r2, r1
    bic     r3, r3, #0xFF000000
    str     r3, [r6, #RTC_CC0]
    dsb
    ldr     r2, [r6, #RTC_COUNTER]
    subs    r2, r3, r2
    bic     r2, r2, #0xFF000000
    cmp     r2, #2
    blo     .Lsms_rearm
    cmp     r2, r1
    bhi     .Lsms_rearm

    bl      hal_wdt_feed
    bl      hal_millis
    subs    r0, r0, r4
    pop     {r4-r6, pc}

.Lsms_zero:
    movs    r0, #0
    pop     {r4-r6, pc}
    .ltorg
    .size hal_sleep_wfe_ms, . - hal_sleep_wfe_ms
