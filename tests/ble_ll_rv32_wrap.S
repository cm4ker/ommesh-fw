/* ============================================================================
 * QEMU Test Wrapper for the RV32 ESP32-C6 BLE Link Layer (ble_c6_ll.inc)
 * tests/test_ble_c6_ll.c maps plain RAM over the BLE MAC register page.
 * ============================================================================ */
#include "ble_consts.inc"

.equ C6_BLE_MAC_BASE,           0x600A1000
.equ C6_BM_SCHED_START,         0x028
.equ C6_BM_INT_EN0,             0x304
.equ C6_BM_INT_CLR0,            0x308
.equ C6_BM_INT_ST0,             0x30C
.equ C6_BM_INT_EN1,             0x314
.equ C6_BM_INT_CLR1,            0x318
.equ C6_BM_INT_ST1,             0x31C
.equ C6_BM_SCHED_HEAD,          0x8FC
.equ C6_BM_SCHED_CUR,           0x900
.equ C6_BM_TIME_CUR,            0x924

/* qemu-user has no machine-mode CSRs: the MIE bracket is a no-op here. */
.macro csrci csr, imm
.endm
.macro csrsi csr, imm
.endm

    .globl c6_ll_init
    .globl c6_ll_start_adv
    .globl c6_ll_stop
    .globl c6_ll_poll
    .globl c6_ll_tx_l2cap_pdu
    .globl c6_ll_tx_free_slots
    .globl c6_ll_is_connected
    .globl c6_ll_is_encrypted
    .globl c6_ll_set_ltk
    .globl g_c6_adv_rx_buf
    .globl g_c6_conn_rx_buf
    .globl g_c6_conn_tx_buf
    .globl g_c6_conn_tx_tail
    .globl g_c6_conn_enc_rx
    .globl g_c6_conn_enc_state
    .globl g_c6_conn_timeout_ms
    .globl g_c6_conn_itvl_us
    .globl g_c6_ll_state
    .globl g_c6_ll_disc_pend
    .globl g_c6_ll_conn_pend_evt
    .globl g_c6_ll_enc_pend_evt

/* Channel -> RF frequency index table lives in ble_c6_bb.inc; its values are irrelevant here. */
    .section .rodata.ble_ll_test, "a", @progbits
.Lc6_ble_chan_freq_tbl:
    .space 40

#include "../arch/rv32/hal/ble/ble_c6_ll.inc"
