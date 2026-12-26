/* ESP32-S3 only. The three MASK ROM leaf functions below use the hardware
 * timer bank directly (esp32s3.rom.ld, IDF v5.5). The higher-level ROM
 * coex_core_* entry points require SDK-owned dispatch and state tables.
 * Timer 0 is our bounded Wi-Fi request. Slots 1 and 11 belong to BLE. */
#include "wifi_consts.inc"
    .equ ROM_S3_COEX_TIMER_DISABLE, 0x40005BEC
    .equ ROM_S3_COEX_TIMER_ENABLE,  0x40005BF8
    .equ ROM_S3_COEX_TIMER_SET,     0x40005C04
    .weak mc_wifi_rt_coex_hint
    .weak g_s3_wifi_queue_stats

    .section .bss.s3_coex, "aw", @nobits
    .align 4
    .globl g_s3_coex_grants
g_s3_coex_grants:       .space 16   /* granted, elevated, beacon, sticky HW failure */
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
    movi    a8, ROM_S3_COEX_TIMER_SET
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
    movi    a8, ROM_S3_COEX_TIMER_ENABLE
    movi    a10, 0
    callx8  a8
    memw
    l32i    a7, a5, 0
    bgez    a7, .Lgrant_fail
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
    bgeui   a4, 5, .Llock_ok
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
    bnez    a4, 9f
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
    call8   hal_millis
    sub     a10, a10, a5
    bgeu    a10, a4, 2f
    addi    a6, a6, -1
    bnez    a6, 1b
2:  call8   s3_coex_force_bt
9:  retw.n
    .size s3_coex_prepare_flash, .-s3_coex_prepare_flash
