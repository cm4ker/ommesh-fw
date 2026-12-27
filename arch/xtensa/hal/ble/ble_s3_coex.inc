/* ESP32-S3 only. The three MASK ROM leaf functions below use the hardware
 * timer bank directly (esp32s3.rom.ld, IDF v5.5). The higher-level ROM
 * coex_core_* entry points require SDK-owned dispatch and state tables.
 * Timer 0 is our bounded Wi-Fi request. Slots 1 and 11 belong to BLE. */
#include "wifi_consts.inc"
    .equ ROM_S3_COEX_TIMER_DISABLE, 0x40005BEC
    .equ ROM_S3_COEX_TIMER_ENABLE,  0x40005BF8
    .equ ROM_S3_COEX_TIMER_SET,     0x40005C04
    .weak g_xt_irq_rwble_us
    .weak s3_wifi_short_pending
    .weak s3_wifi_short_done
    .weak mc_wifi_rt_short_defer
    .weak mc_wifi_rt_coex_hint
    .weak g_s3_wifi_queue_stats

    .section .bss.s3_coex, "aw", @nobits
    .align 4
    .globl g_s3_coex_grants
g_s3_coex_grants:       .space 16   /* granted, elevated, beacon, sticky HW failure */
    .globl g_s3_short_us
/* Neither duration exceeds 1000 us. Keep the active timer and the
 * last confirmed fragmentation hint independent in the same word.
 * A new connection can discard the hint without changing handback. */
g_s3_short_us:          .space 2
    .globl g_s3_short_hint
g_s3_short_hint:        .space 2    /* 9:0 duration, 15:10 narrow launches */
    .globl g_s3_tdm_p0_grace
g_s3_tdm_p0_grace:      .space 4    /* 0 = drain within grant, else extra wait in ms */

/* PTI for a candidate Wi-Fi grant. Called with IRQs enabled, only in BLE
 * phase and outside LLCP/GATT priority. Never call the network stack under
 * the handover mask. A single queued frame is normal for short BLE links. */
    .section .text._s3_coex_request, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_coex_request, @function
_s3_coex_request:
    entry   sp, 32
    movi    a4, g_s3_coex_grants
    l32i    a4, a4, 12
    bnez    a4, .Lreq_basic
    movi    a8, mc_wifi_rt_coex_hint
    beqz    a8, .Lreq_basic
    mov     a10, a2
    movi    a11, 20
    movi    a4, g_s3_hci_conn_valid
    l32i    a4, a4, 0
    beqz    a4, 1f
    movi    a11, 32
1:  callx8  a8
    mov     a2, a10
    bgeui   a2, WIFI_PTI_QUEUE, 2f
    movi    a4, g_s3_wifi_queue_stats
    beqz    a4, 2f
    l32i    a4, a4, 0
    bltui   a4, 2, 2f
    movi    a2, WIFI_PTI_QUEUE
2:  retw.n
.Lreq_basic:
    movi    a2, WIFI_PTI_DATA
    retw.n
    .size _s3_coex_request, .-_s3_coex_request

/* _s3_coex_grant(duration_ms, pti), called with BLE IRQs masked.
 * Match the software deadline, without FORCE. set() preserves bits 29:28.
 * Check the static fields before enable, then check enable separately.
 * A mismatch disables timer use and accelerated scheduling until reboot. */
    .section .text._s3_coex_grant, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_coex_grant, @function
_s3_coex_grant:
    entry   sp, 32
    movi    a4, g_s3_coex_grants
    l32i    a5, a4, 12
    bnez    a5, .Lgrant_done
    movi    a8, ROM_S3_COEX_TIMER_DISABLE
    movi    a10, 0
    callx8  a8
    movi    a5, 0x600350A8
    l32i    a6, a5, 0
    movi    a7, 0x20000000
    and     a6, a6, a7
    s32i    a6, a5, 0
    memw
    movi    a6, 1000
    mull    a6, a2, a6
    bnei    a2, 1, 3f
    movi    a6, g_s3_short_us
    l16ui   a6, a6, 0
3:  movi    a8, ROM_S3_COEX_TIMER_SET
    movi    a10, 0                         /* timer */
    movi    a11, 1                         /* Wi-Fi */
    mov     a12, a3                        /* PTI */
    movi    a13, 0                         /* latency in us */
    mov     a14, a6                        /* duration in us */
    callx8  a8
    memw
    l32i    a7, a5, 0
    movi    a8, 0xDFFFFFFF
    and     a7, a7, a8
    slli    a8, a3, 24
    or      a6, a6, a8
    bne     a7, a6, .Lgrant_fail
    /* The IRQ may precede the poll tick by almost 1ms and START0
     * may lag the grant tick by another 1ms. Trim an accelerated
     * request before enabling it. Never convert a 2ms grant into
     * an unchecked 1ms launch. Preserve the ROM's reserved bit. */
    movi    a7, g_s3_tdm_p0_grace
    l32i    a7, a7, 0
    bnez    a7, 1f
    movi    a7, 0x600350AC
    l32i    a10, a7, 0
    bnei    a2, 1, 2f
    call8   _s3_short_on_time
    beqz    a10, .Lgrant_done
    /* The plan used the full idle time. Subtract the actual setup
     * delay from TIMER0 before enabling. Never round up or extend.
     * The FIFO checks the rate again with this smaller allowance. */
    extui   a7, a6, 0, 16
    beq     a10, a7, 1f
    sub     a7, a7, a10
    sub     a6, a6, a7
    l32i    a8, a5, 0
    sub     a8, a8, a7
    s32i    a8, a5, 0
    memw
    l32i    a7, a5, 0
    movi    a8, 0xDFFFFFFF
    and     a7, a7, a8
    bne     a7, a6, .Lgrant_fail
    movi    a7, g_s3_short_us
    s16i    a10, a7, 0
    j       1f
2:  call8   _s3_coex_left_us
    extui   a7, a6, 0, 16               /* duration <= 36000us */
    bgeu    a10, a7, 1f
    bltui   a2, 3, .Lgrant_done
    addi    a7, a7, -1000
    bltu    a10, a7, .Lgrant_done
    l32i    a7, a5, 0
    addi    a7, a7, -1000
    s32i    a7, a5, 0
    memw
    l32i    a7, a5, 0
    movi    a8, 0xDFFFFFFF
    and     a7, a7, a8
    addi    a6, a6, -1000
    bne     a7, a6, .Lgrant_fail
    movi    a7, g_s3_tdm_p0_len
    addi    a2, a2, -1
    s32i    a2, a7, 0
1:  movi    a8, ROM_S3_COEX_TIMER_ENABLE
    movi    a10, 0
    callx8  a8
    memw
    l32i    a7, a5, 0
    bgez    a7, .Lgrant_fail
    movi    a8, 0x5FFFFFFF
    and     a7, a7, a8
    bne     a7, a6, .Lgrant_fail
    /* Only the enabled TIMER0 can replace the last usable hint.
     * A normal (multi-ms) grant clears any pressure indication. */
    movi    a6, 0
    bnei    a2, 1, 2f
    extui   a6, a7, 0, 16
2:  movi    a7, g_s3_short_hint
    beqz    a6, 3f
    movi    a8, 448
    bgeu    a6, a8, 3f
    l16ui   a8, a7, 0
    movi    a9, -1024
    and     a8, a8, a9
    or      a6, a6, a8
3:  s16i    a6, a7, 0
    l32i    a6, a4, 0
    addi    a6, a6, 1
    s32i    a6, a4, 0
    beqi    a3, WIFI_PTI_DATA, .Lgrant_done
    l32i    a6, a4, 4
    addi    a6, a6, 1
    s32i    a6, a4, 4
    movi    a7, WIFI_PTI_BEACON
    bne     a3, a7, .Lgrant_done
    l32i    a6, a4, 8
    addi    a6, a6, 1
    s32i    a6, a4, 8
.Lgrant_done:
    retw.n
.Lgrant_fail:
    movi    a6, g_s3_short_hint
    movi    a7, 0
    s16i    a7, a6, 0
    movi    a8, ROM_S3_COEX_TIMER_DISABLE
    movi    a10, 0
    callx8  a8
    l32i    a6, a5, 0
    movi    a7, 0x20000000
    and     a6, a6, a7
    s32i    a6, a5, 0
    memw
    movi    a6, 1
    s32i    a6, a4, 12
    retw.n
    .size _s3_coex_grant, .-_s3_coex_grant

/* Remaining microseconds before a 5ms early event. The shortest
 * period (7.5ms) is the only one rounded to 7. Use the lower integer
 * bound otherwise. Unsigned subtraction tolerates one clock wrap. */
    .section .text._s3_coex_left_us, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_coex_left_us, @function
_s3_coex_left_us:
    entry   sp, 16
    movi    a4, g_xt_irq_rwble_us
    beqz    a4, 2f
    l32i    a4, a4, 0
    sub     a4, a2, a4
    movi    a5, g_s3_conn_intv_ms
    l32i    a5, a5, 0
    bltui   a5, 7, 2f
    addi    a6, a5, -5
    movi    a7, 1000
    mull    a6, a6, a7
    bnei    a5, 7, 1f
    movi    a6, 2500
1:  bltu    a6, a4, 2f
    sub     a2, a6, a4
    retw.n
2:  movi    a2, 0
    retw.n
    .size _s3_coex_left_us, .-_s3_coex_left_us

/* Select a one-tick grant from the IRQ clock. Keep the existing 250us
 * cushion for 1ms. Only the exact 7.5ms period can use the late path.
 * Charge the actual ROM lag. The last PLCP0 check charges setup time. */
    .section .text._s3_short_plan, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_short_plan, @function
_s3_short_plan:
    entry   sp, 32
    movi    a4, 0x60035000
    memw
    l32i    a10, a4, 0
    movi    a4, g_xt_irq_rwble_us
    beqz    a4, 2f
    l32i    a4, a4, 0
    beq     a10, a4, 2f
    call8   _s3_coex_left_us
    movi    a2, 1000
    movi    a4, 1250
    bgeu    a10, a4, 1f
    movi    a4, g_s3_conn_intv_ms
    l32i    a4, a4, 0
    bnei    a4, 7, 2f
    movi    a4, 354
    bltu    a10, a4, 2f
    movi    a4, 992
    min     a2, a10, a4
1:  retw.n                                  /* tentative until ET and IRQ checks pass */
2:  movi    a2, 0
    retw.n
    .size _s3_short_plan, .-_s3_short_plan

    .section .text._s3_short_on_time, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_short_on_time, @function
_s3_short_on_time:
    entry   sp, 32
    movi    a4, g_xt_irq_rwble_us
    beqz    a4, 2f
    l32i    a4, a4, 0
    beq     a2, a4, 2f
    mov     a10, a2
    call8   _s3_coex_left_us
    movi    a4, g_s3_short_us
    l16ui   a4, a4, 0
    movi    a5, 1000
    bne     a4, a5, 1f
    movi    a4, 1250
    bltu    a10, a4, 2f
    mov     a2, a5
    retw.n
1:  movi    a5, 354
    bltu    a10, a5, 2f
    min     a2, a10, a4
    retw.n
2:  movi    a2, 0
    retw.n
    .size _s3_short_on_time, .-_s3_short_on_time

/* Return unsigned age or UINT_MAX if the timer is invalid or expired.
 * Both launch and drain use the same sub-ms boundary, even across wrap. */
    .section .text._s3_short_age, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_short_age, @function
_s3_short_age:
    entry   sp, 16
    movi    a4, 0x600350A8
    memw
    l32i    a5, a4, 0
    bgez    a5, 1f
    bbsi    a5, 28, 1f
    slli    a5, a5, 8
    srli    a5, a5, 8
    movi    a6, g_s3_short_us
    l16ui   a6, a6, 0
    bne     a5, a6, 1f
    l32i    a4, a4, 4
    movi    a6, 0x60035000
    memw
    l32i    a2, a6, 0
    sub     a2, a2, a4
    bltu    a2, a5, 2f
1:  movi    a2, -1
2:  retw.n
    .size _s3_short_age, .-_s3_short_age

/* A connected receiver can contend for an idle RF path without issuing
 * another timer request or suppressing a BLE packet. The WMAC and BLE
 * PTI fields are independent. Both beacon priorities are below BLE 15.
 * Call with IRQs masked, before TX or while TX is forbidden in phase 1. */
    .weak mc_wifi_rt_coex_rx
    .weak g_s3_wifi_rx_quiesced
    .weak g_s3_rf_asleep
    .section .bss.s3_coex, "aw", @nobits
    .align 4
g_s3_coex_shared: .space 4    /* bit 8 valid, three saved RX PTI nibbles */

/* Return only the RX fields we borrowed. A channel reset or the MAC
 * may have changed unrelated bits since the first passive request. */
    .section .text._s3_coex_drop_rx, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_coex_drop_rx, @function
_s3_coex_drop_rx:
    entry   sp, 16
    movi    a4, g_s3_coex_shared
    l32i    a5, a4, 0
    beqz    a5, 1f
    movi    a6, 0x60035094
    l32i    a7, a6, 0
    movi    a8, 0xffff0fff
    and     a7, a7, a8
    movi    a8, 0xf000
    and     a8, a8, a5
    or      a7, a7, a8
    s32i    a7, a6, 0
    movi    a8, -16
    movi    a6, 0x60035090
    l32i    a7, a6, 0
    and     a7, a7, a8
    extui   a9, a5, 0, 4
    or      a7, a7, a9
    s32i    a7, a6, 0
    movi    a6, 0x600332AC
    l32i    a7, a6, 0
    and     a7, a7, a8
    extui   a9, a5, 4, 4
    or      a7, a7, a9
    s32i    a7, a6, 0
    movi    a5, 0
    s32i    a5, a4, 0
    memw
1:  retw.n
    .size _s3_coex_drop_rx, .-_s3_coex_drop_rx

    .section .text._s3_coex_link_rx, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_coex_link_rx, @function
_s3_coex_link_rx:
    entry   sp, 16
    movi    a2, g_s3_coex_shared
    l32i    a3, a2, 0
    bnez    a3, 1f
    movi    a4, 0x60035094
    l32i    a3, a4, 0
    movi    a5, 0xf000
    and     a3, a3, a5
    movi    a4, 0x60035090
    l32i    a5, a4, 0
    extui   a5, a5, 0, 4
    or      a3, a3, a5
    movi    a4, 0x600332AC
    l32i    a5, a4, 0
    extui   a5, a5, 0, 4
    slli    a5, a5, 4
    or      a3, a3, a5
    movi    a5, 0x100
    or      a3, a3, a5
    s32i    a3, a2, 0
1:
    movi    a4, 0x6003115C
    movi    a5, -1
    s32i    a5, a4, 0
    s32i    a5, a4, 4
    movi    a4, 0x60031150
    l32i    a5, a4, 0
    movi    a6, -3
    and     a5, a5, a6
    movi    a6, 0xf1
    or      a5, a5, a6
    s32i    a5, a4, 0
    /* hal_set_rx_beacon_pti uses [15:12] and [3:0] respectively.
     * Keep the existing default RX and ACK fields intact. */
    movi    a4, 0x60035094
    l32i    a5, a4, 0
    movi    a6, 0xffff0fff
    and     a5, a5, a6
    movi    a6, (WIFI_PTI_BEACON << 12)
    or      a5, a5, a6
    s32i    a5, a4, 0
    movi    a4, 0x60035090
    l32i    a5, a4, 0
    movi    a6, -16
    and     a5, a5, a6
    movi    a7, WIFI_PTI_BEACON
    or      a5, a5, a7
    s32i    a5, a4, 0
    movi    a4, 0x600332AC
    l32i    a5, a4, 0
    and     a5, a5, a6
    movi    a7, WIFI_PTI_DATA
    or      a5, a5, a7
    s32i    a5, a4, 0
    movi    a4, 0x60035084
    l32i    a5, a4, 0
    movi    a6, 3
    or      a5, a5, a6
    s32i    a5, a4, 0
    movi    a4, 0x6002600C
    l32i    a5, a4, 0
    movi    a6, 2
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw
    /* Remove the forced BLE reservations only after both clients
     * have priorities. No FORCE bit, no TX permission on this path. */
    movi    a4, 0x600350B0
    movi    a6, 0x20ffffff
    l32i    a5, a4, 0
    and     a5, a5, a6
    s32i    a5, a4, 0
    movi    a4, 0x60035100
    l32i    a5, a4, 0
    and     a5, a5, a6
    s32i    a5, a4, 0
    memw
    retw.n
    .size _s3_coex_link_rx, .-_s3_coex_link_rx

/* Phase 1 remains a hard TX/retune gate. Never infer that a particular
 * beacon arrived. Only allow the hardware to arbitrate for a connected STA and
 * idle BLE link or advertiser. No network callback under mask. */
    .section .text._s3_coex_idle_rx, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_coex_idle_rx, @function
_s3_coex_idle_rx:
    entry   sp, 32
    movi    a4, g_s3_coex_phase
    l32i    a4, a4, 0
    beqz    a4, .Lrx_ret
    movi    a4, g_s3_coex_shared
    movi    a5, g_s3_wifi_up
    beqz    a5, .Lrx_close
    l32i    a5, a5, 0
    beqz    a5, .Lrx_close
    movi    a5, g_s3_hci_conn_valid
    l32i    a5, a5, 0
    bnez    a5, 2f
    movi    a5, g_s3_ble_adv_active
    l32i    a5, a5, 0
    beqz    a5, .Lrx_close
2:  movi    a8, mc_wifi_rt_coex_rx
    beqz    a8, .Lrx_close
    callx8  a8
    beqz    a10, .Lrx_close
    /* An already armed receiver may have to span a foreground
     * stall after an IRQ. Check the actual prediction outside the
     * mask. This is never permission to start RX on a live ET. */
    movi    a2, 0
    l32i    a5, a4, 0
    beqz    a5, 3f
    movi    a5, g_s3_hci_conn_valid
    l32i    a5, a5, 0
    beqz    a5, 3f
    movi    a5, g_s3_tdm_irq_ms
    l32i    a5, a5, 0
    movi    a6, g_s3_tdm_sample_ms
    l32i    a10, a6, 0
    bne     a5, a10, 3f
    movi    a8, mc_wifi_rt_coex_hint
    beqz    a8, 3f
    movi    a11, 8
    callx8  a8
    movi    a6, WIFI_PTI_BEACON
    bne     a10, a6, 3f
    movi    a2, 1
3:
    call8   s3_osi_int_disable
    movi    a5, g_s3_coex_grants
    l32i    a5, a5, 12
    bnez    a5, .Lrx_off
    .irp state, g_s3_coex_llcp_hold_ms, g_s3_coex_bt_boost_ms
    movi    a5, \state
    l32i    a5, a5, 0
    bnez    a5, .Lrx_off
    .endr
    .irp state, g_s3_wifi_ch_pend, g_s3_wifi_rx_quiesced, g_s3_rf_asleep
    movi    a5, \state
    beqz    a5, 1f
    l32i    a5, a5, 0
    bnez    a5, .Lrx_off
1:
    .endr
    movi    a5, g_xt_irq_rwble
    l32i    a5, a5, 0
    movi    a6, g_s3_tdm_irq_seen
    l32i    a6, a6, 0
    bne     a5, a6, .Lrx_off
    movi    a5, 0x60033D08
    memw
    l32i    a5, a5, 0
    movi    a6, 0xc0000000
    bany    a5, a6, .Lrx_off
    call8   _s3_et_is_active
    beqz    a10, 4f
    /* Do not touch the live controller. Retain the previous
     * lower-priority request only on a predicted beacon. RFPLL
     * and FINETGTINT still force a complete return to BLE. */
    beqz    a2, .Lrx_off
    movi    a5, 0x6000E168
    memw
    l32i    a5, a5, 0
    bltz    a5, .Lrx_off
    movi    a5, 0x6003100C
    memw
    l32i    a5, a5, 0
    bbsi    a5, 11, .Lrx_unlock
    j       .Lrx_off
4:  l32i    a5, a4, 0
    bnez    a5, .Lrx_unlock
    call8   _s3_coex_link_rx
    j       .Lrx_unlock
.Lrx_close:
    l32i    a5, a4, 0
    beqz    a5, .Lrx_ret
    call8   s3_osi_int_disable
.Lrx_off:
    l32i    a5, a4, 0
    beqz    a5, .Lrx_unlock
    call8   s3_coex_route_bt
.Lrx_unlock:
    call8   s3_osi_int_restore
.Lrx_ret:
    retw.n
    .size _s3_coex_idle_rx, .-_s3_coex_idle_rx

/* All paths returning the radio to BLE must cancel a Wi-Fi request
 * before unmuting the controller. Caller holds the BLE interrupt mask. */
    .section .text.s3_coex_route_bt, "ax", @progbits
    .align 4
    .literal_position
    .globl s3_coex_route_bt
    .type s3_coex_route_bt, @function
s3_coex_route_bt:
    entry   sp, 32
    movi    a4, g_s3_coex_grants
    l32i    a4, a4, 12
    bnez    a4, 1f
    movi    a8, ROM_S3_COEX_TIMER_DISABLE
    movi    a10, 0
    callx8  a8
    memw
1:
    call8   _s3_coex_drop_rx
    movi    a4, 0x60035084
    l32i    a9, a4, 0; movi a10, -3; and a9, a9, a10; s32i a9, a4, 0
    movi    a4, 0x6002600C
    l32i    a9, a4, 0; movi a10, -3; and a9, a9, a10; s32i a9, a4, 0
    movi    a4, 0x600350B0
    l32i    a9, a4, 0; movi a10, 0xF0FFFFFF; and a9, a9, a10; movi a10, 0xDF000000; or a9, a9, a10; s32i a9, a4, 0
    movi    a4, 0x60035100
    l32i    a9, a4, 0; movi a10, 0xF0FFFFFF; and a9, a9, a10; movi a10, 0xDF000000; or a9, a9, a10; s32i a9, a4, 0
    movi    a4, 0x6003115C; movi a9, -1; s32i a9, a4, 0
    movi    a4, 0x60031160;              s32i a9, a4, 0
    movi    a4, 0x60031150
    l32i    a9, a4, 0; movi a10, -4; and a9, a9, a10; s32i a9, a4, 0
    memw
    retw.n
    .size s3_coex_route_bt, .-s3_coex_route_bt

/* A timeout can bypass READY only. The controller may already have
 * pushed the next slot before its STARTED status reaches exchange RAM. */
    .macro S3_COEX_CHECK_LIVE fail
    movi    a8, 0x6003100C
    memw
    l32i    a9, a8, 0
    bbci    a9, 11, \fail
    call8   _s3_et_stuck
    bnez    a10, \fail
    .endm

/* Final validation, after copying a packet or immediately before RFPLL.
 * Returns zero on refusal, otherwise the unlock function. The caller must
 * release after arming TXQ0 or finishing the bounded LUT transaction. */
    .section .text.s3_coex_wifi_lock, "ax", @progbits
    .align 4
    .literal_position
    .globl s3_coex_wifi_lock
    .type s3_coex_wifi_lock, @function
s3_coex_wifi_lock:
    entry   sp, 32
    call8   s3_osi_int_disable
    movi    a4, g_s3_ble_running
    l32i    a4, a4, 0
    beqz    a4, .Llock_ok
    call8   _s3_et_is_active
    beqz    a10, .Llock_budget
    movi    a4, g_s3_coex_skip_pend
    l32i    a4, a4, 0
    bbci    a4, 0, .Llock_no
    movi    a4, 0x6000E168
    memw
    l32i    a4, a4, 0
    bltz    a4, .Llock_no
    S3_COEX_CHECK_LIVE .Llock_no
.Llock_budget:
    mov     a10, a2
    call8   s3_coex_wifi_allowed
    beqz    a10, .Llock_no
    /* Debit the one short launch under the same mask as the commit.
     * TXQ0 may finish before the millisecond counter changes. */
    movi    a4, g_s3_tdm_p0_len
    l32i    a4, a4, 0
    bgeui   a4, 3, .Llock_ok
    movi    a4, g_s3_tdm_p0_grace
    l32i    a4, a4, 0
    bnez    a4, .Llock_ok
    movi    a4, g_s3_coex_skip_pend
    movi    a5, 2
    s32i    a5, a4, 0
.Llock_ok:
    movi    a2, s3_osi_int_restore
    retw.n
.Llock_no:
    call8   s3_osi_int_restore
    movi    a2, 0
    retw.n
    .size s3_coex_wifi_lock, .-s3_coex_wifi_lock

/* A cache-off flash operation may outlast a complete BLE interval.
 * Return RF before masking interrupts. Do not start a new TX here.
 * Wait for TXQ0 at most until its existing deadline, without recursively
 * invoking the scheduler or entering flash again. */
    .section .text.s3_coex_prepare_flash, "ax", @progbits
    .align 4
    .literal_position
    .globl s3_coex_prepare_flash
    .type s3_coex_prepare_flash, @function
s3_coex_prepare_flash:
    entry   sp, 32
    movi    a4, g_s3_ble_running
    l32i    a4, a4, 0
    beqz    a4, 9f
    movi    a4, g_s3_hci_conn_valid
    l32i    a4, a4, 0
    beqz    a4, 9f
    movi    a4, g_s3_coex_phase
    l32i    a4, a4, 0
    bnez    a4, 2f
    movi    a4, g_s3_tdm_p0_len
    l32i    a4, a4, 0
    movi    a5, g_s3_tdm_p0_grace
    l32i    a5, a5, 0
    add     a4, a4, a5
    movi    a5, g_s3_coex_last_us
    l32i    a5, a5, 0
    movi    a6, 32768
1:  movi    a8, 0x60033D08
    memw
    l32i    a9, a8, 0
    movi    a8, 0xC0000000
    bnone   a9, a8, 2f
    movi    a8, g_s3_coex_llcp_hold_ms
    l32i    a8, a8, 0
    bnez    a8, 2f
    movi    a8, g_xt_irq_rwble
    l32i    a8, a8, 0
    movi    a9, g_s3_coex_sw_irq
    l32i    a9, a9, 0
    bne     a8, a9, 2f
    bnei    a4, 1, 3f
    call8   _s3_short_age
    bltz    a10, 2f
3:  call8   hal_millis
    sub     a10, a10, a5
    bgeu    a10, a4, 2f
    addi    a6, a6, -1
    bnez    a6, 1b
2:  call8   s3_coex_force_bt
9:  retw.n
    .size s3_coex_prepare_flash, .-s3_coex_prepare_flash
