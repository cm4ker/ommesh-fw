/* ============================================================================
 * ESP32-S3 (Xtensa LX7) CPU Interrupt Assignments (shared by startup.S & wdt_clk.S)
 *
 * Verified against Espressif esp32s3/include/xtensa/config/core-isa.h:
 *   XCHAL_INTLEVEL1_MASK            = 0x000637FF (bits 0..10, 12, 13, 17, 18)
 *   XCHAL_INTTYPE_MASK_EXTERN_LEVEL = 0x8FBE333F
 *   IRQ 6  = Level 1, TIMER0 (internal CCOMPARE0)
 *   IRQ 9  = Level 1, EXTERN_LEVEL (free external level-triggered IRQ)
 *   IRQ 12 = Level 1, EXTERN_LEVEL (BT_BB source 5)
 *   IRQ 13 = Level 1, EXTERN_LEVEL (RWBLE source 8)
 *   IRQ 14 = Level 7, NMI (NEVER route level-1 peripherals to IRQ 14!)
 * ============================================================================ */

.equ S3_TIMER0_CPU_IRQ,         6
.equ S3_WAKE_CPU_IRQ,           9
.equ S3_BLE_BTBB_CPU_IRQ,       12
.equ S3_BLE_RWBLE_CPU_IRQ,      13
.equ S3_WAKE_INTENABLE_MASK,    ((1 << S3_TIMER0_CPU_IRQ) | (1 << S3_WAKE_CPU_IRQ))

/* Before ROM acknowledges INTSTAT. a6 = COEX clock, a7 = INTSTAT.
 * a8..a11 scratch. Keep the physical IRQ count for liveness/abort.
 * Preserve FINETGT across RX/TX until END on every 7.5..4000 ms link.
 * event = period (in progress), -period (closed), 1 (untrusted),
 * 0 (unlinked). A skipped event is never a completion. */
    .macro S3_RWBLE_STAMP
    /* A FINETGT can preempt even an advertising grant. Close the Wi-Fi
     * receive path before ROM handles the event, leaving PTI intact. */
    bbci    a7, 11, 92f
    movi    a8, 0x6002600C
    l32i    a9, a8, 0
    bbci    a9, 1, 92f
    movi    a10, -3
    and     a9, a9, a10
    s32i    a9, a8, 0
    memw
92:
    movi    a8, g_xt_irq_event
    movi    a11, 0
    movi    a9, g_s3_conn_intv_ms
    beqz    a9, 94f
    l32i    a9, a9, 0
    movi    a10, 4000
    bltu    a10, a9, 94f
    bltui   a9, 7, 94f
    movi    a11, 1
    bbsi    a7, 6, 94f
    l32i    a10, a8, 0
    bbsi    a7, 11, 93f
    bne     a9, a10, 94f
    bbci    a7, 5, 95f
    neg     a9, a9
    s32i    a9, a8, 0
    j       95f
93: bbsi    a7, 5, 94f
    beq     a9, a10, 94f           /* ambiguous second target: no extension */
    mov     a11, a9
94: s32i    a11, a8, 0
    movi    a8, g_xt_irq_rwble_us
    s32i    a6, a8, 0
95:
    .endm
