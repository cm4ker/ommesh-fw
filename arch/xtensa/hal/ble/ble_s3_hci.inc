/* ============================================================================
 * ESP32-S3 Pure-Assembly HCI / L2CAP <-> mc_ble_* (ATT/NUS + SMP LESC) Bridge
 *
 * Included by arch/xtensa/hal/ble_s3.S.
 * Bridges the ESP32-S3 Mask ROM BLE 5.0 Link Layer (via s3_ble_ctrl_*) to our
 * pure-ASM BLE Host stack (arch/xtensa/ble/att.S + smp.S) and exports the
 * ARM-parity HAL BLE API for Companion & Repeater firmware:
 *
 *   u32  hal_ble_start(const char *node_name, u32 pin,
 *                      const u8 *bonds, u32 bonds_len, u32 is_ota) -> 1=ok,0=err
 *   void hal_ble_stop(void)
 *   void hal_ble_poll(u32 now_ms)
 *   u32  hal_ble_recv_frame(u8 *out_buf, u32 max_len) -> u32 len
 *   u32  hal_ble_send_frame(const u8 *buf, u32 len)   -> 1=queued, 0=dropped
 *   u32  hal_ble_tx_has_room(void)                    -> 1/0
 *   u32  hal_ble_is_connected(void)                   -> 1/0
 *   void hal_ble_set_pin(u32 pin)
 *   void hal_ble_update_name(const char *node_name, u32 is_ota)
 *   u32  hal_ble_take_bonds_dirty(const u8 **out_ptr) -> byte_len (0 if clean)
 *   void hal_ble_diag(u32 *out4)
 *
 * ZERO muluh/mulsh/quou/remu instructions (dc232b + ESP32-S3 compatible).
 * ============================================================================ */

    .weak g_comp_ble_name
    .weak g_esp_sim_flash_ptr
    .weak g_s3_coex_phase
    .weak g_s3_coex_last_us
    .weak g_s3_coex_sw_ms
    .weak g_s3_coex_sw_info
    .weak g_s3_ble_isr_err
    .weak g_s3_rf_ref_cap
    .weak g_s3_rf_cal_cnt
    .weak g_s3_rf_track_timeouts
    .weak g_s3_em_et
    .weak g_xt_irq_rwble
    .weak s3_bt_track_rfpll
    .weak _s3_et_is_active
    .weak hal_delay_ms
    .weak hal_millis
    .weak s3_osi_int_disable
    .weak s3_osi_int_restore
    .weak s3_coex_yield_bt
    .weak mc_ble_smp_precompute
    .weak mc_ble_smp_key_ready
    .weak g_s3_wifi_up
    .weak g_s3_wifi_ch_pend

/* Canonical BleHost offsets (matching include/ble_consts.inc & src/include/mc_ble.h) */
.equ S3_BLE_OFF_PRNG,           24
.equ S3_BLE_OFF_SMP_STAGE,      32
.equ S3_BLE_OFF_SMP_ROUND,      33
.equ S3_BLE_OFF_BOND_COUNT,     34
.equ S3_BLE_OFF_NAME_LEN,       35
.equ S3_BLE_OFF_LAST_BOND,      37
.equ S3_BLE_OFF_NOTIFY_BOND,    91
.equ S3_BOND_OFF_NOTIFY,        42
.equ S3_BLE_OFF_NAME,           48
.equ S3_BLE_OFF_LTK,            300
.equ S3_BLE_OFF_RX_LEN,         364
.equ S3_BLE_OFF_RX_BUF,         372
.equ S3_BLE_OFF_PREP_LEN,       368
.equ S3_BLE_OFF_BONDS,          552
.equ S3_BLE_HOST_SIZE,          728

.equ S3_BLE_MAX_PAYLOAD,        244
.equ S3_RXQ_SLOTS,              4
.equ S3_TXQ_SLOTS,              32
.equ S3_CTLQ_SLOTS,             4
.equ S3_CTLQ_PDU_MAX,           264
.equ S3_CTLQ_STRIDE,            272     /* +0: u32 len, +4: u32 cid, +8..+271: pdu[264] */
.equ S3_ACL_FRAG_MAX,           27
.equ S3_BOND_MCRS_LEN,          50

    .section .rodata.s3_ble_hci, "a", @progbits
    .align 4
.Ls3_mc_pfx:        .asciz "MeshCore-"
.Ls3_ota_pfx:       .asciz "MeshCore-OTA-"

/* 21-byte Advertising Data: Flags(0x06) + Complete 128-bit NUS UUID (6E400001-...) */
    .align 4
.Ls3_adv_data:
    .byte 0x02, 0x01, 0x06
    .byte 0x11, 0x07
    .byte 0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0
    .byte 0x93, 0xF3, 0xA3, 0xB5, 0x01, 0x00, 0x40, 0x6E
.equ S3_ADV_DATA_LEN, 21

/* 2-byte SMP Security Request PDU: opcode 0x0B, AuthReq = Bonding|MITM|SC (0x0D) */
    .align 4
.Ls3_sec_req_pdu:
    .byte 0x0B, 0x0D

/* 12-byte L2CAP LE Signaling Connection Parameter Update Request (CID 0x0005):
 * code 0x12, identifier 0x5A, length 8, interval 36..48 (45..60ms), latency 0,
 * supervision 500 (5000ms). Fits Apple's accessory rules (min >= 15ms,
 * min + 15ms <= max, 2s <= timeout <= 6s, max * 3 < timeout) and leaves a
 * 20-28ms gap after every connection event for the event-synchronous TDM. */
    .align 4
.Ls3_cpu_req_pdu:
    .byte 0x12, 0x5A, 0x08, 0x00
    .byte 36, 0, 48, 0, 0, 0, 0xF4, 0x01

/* 3-byte ATT Exchange MTU Request (our RX MTU = 251) */
    .align 4
.Ls3_mtu_req_pdu:
    .byte 0x02, 0xFB, 0x00

    .section .bss.s3_ble_hci, "aw", @nobits
    .align 4
    .globl g_s3_hci_conn_valid
g_s3_hci_conn_valid:    .space 4        /* 1 while LE link active */
g_s3_hci_conn_handle:   .space 4        /* 12-bit conn handle (0xFFFF when idle) */
g_s3_hci_encrypted:     .space 4        /* 1 after HCI Encryption Change */
g_s3_hci_tx_credits:    .space 4        /* Remaining ACL TX packets (max 4) */
g_s3_ble_open_mode:     .space 4        /* 1 if pin == 0 (unauthenticated NUS allowed) */
g_s3_ble_now_ms:        .space 4        /* Cached timestamp for SMP lockout */
/* Pending adv state: 0=idle, 1=deferred post-disconnect/fail (waits for
 * g_s3_adv_restart_at), ARM=await fresh poll timestamp, COOLDOWN=30s idle
 * retry, otherwise the delay in ms of the scheduled exponential backoff. */
    .equ S3_ADV_ARM,       2
    .equ S3_ADV_COOLDOWN,  3
    .equ S3_ADV_SLOW_MS,   30000
    .equ S3_ADV_FIRST_MS,  50
    .equ S3_ADV_LAST_MS,   800
g_s3_adv_restart_pend:  .space 4
g_s3_adv_restart_at:    .space 4        /* Target now_ms to attempt start_adv */
g_s3_sec_req_pend:      .space 4        /* 1 -> send SMP Security Request on next poll */
g_s3_sec_req_sent:      .space 4        /* 1 -> SMP Security Request already sent on conn */
g_s3_bonds_dirty:       .space 4        /* 1 -> new/updated bond ready to persist */
g_s3_hci_rx_cnt:        .space 4        /* Diagnostic counter: C2H packets seen */
    .globl g_s3_supervision_ms
g_s3_supervision_ms:    .space 4        /* Active link only, 0 = unknown */
    .globl g_s3_tdm_cadence
/* Signed cadence. Positive = candidate. Negative magnitude =
 * period (7..4000ms) + min(consecutive_events - 2, 2) * 4096.
 * Losing a sample invalidates both period and run length together. */
g_s3_tdm_cadence:       .space 4
    .globl g_s3_conn_intv_ms
g_s3_conn_intv_ms:      .space 4        /* Active link interval in ms, 0 = unknown */
    .globl g_s3_link_epoch
g_s3_link_epoch:        .space 4        /* Never reset by a controller restart */
    .globl g_s3_coex_llcp_hold_ms
g_s3_coex_llcp_hold_ms: .space 4        /* Hold TDM Phase 1 (BLE) across LLCP instant window */
    .globl g_s3_coex_llcp_holds
g_s3_coex_llcp_holds:   .space 4        /* Diagnostic count of LLCP instant holds */
g_s3_hci_last_evt:      .space 4        /* Diagnostic: last [type,evt,subevt,status] */
g_s3_ble_last_adv_rc:   .space 4        /* Diagnostic: return code of start_adv */
g_s3_last_disc_reason:  .space 4        /* Persistent last HCI Disconnect reason byte */
g_s3_smp_trace:         .space 4        /* Diagnostic: [smp_rx|smp_tx<<8|flags<<16] */
g_s3_hci_log_idx:       .space 4        /* Ring index into 16-entry compact HCI/ACL log */
g_s3_hci_log:           .space 64       /* 16 x 4B entries */
g_s3_rf_track_ms:       .space 4        /* Last s3_bt_track_rfpll() timestamp */
g_s3_rf_prev_irq:       .space 4        /* Snapshot of g_xt_irq_rwble for post-event RFPLL sync */
g_s3_ble_in_poll:       .space 4        /* Re-entrancy guard for hal_ble_poll */
    .globl g_ui_ble_pin
g_ui_ble_pin:           .space 4        /* Live 6-digit passkey for scr_ble_pin */
    .globl g_ui_ble_pin_active
g_ui_ble_pin_active:    .space 4        /* 1 while BLE passkey modal screen is active */
/* Per-link maintenance (reset on every connect/disconnect) */
g_s3_cpu_req_at:        .space 4        /* now_ms to send the L2CAP conn param request (0 = none) */
g_s3_cpu_req_sent:      .space 4        /* 1 = conn param request already sent on this link */
g_s3_mtu_req_sent:      .space 4        /* 1 = our ATT Exchange MTU Request was sent on this link */
g_s3_mtu_req_ms:        .space 4        /* now_ms when it was sent */
/* Credit-safe control TX FIFO: up to 4 ATT/SMP/L2CAP replies/requests waiting for ROM ACL buffers */
g_s3_ctlq_head:         .space 4
g_s3_ctlq_tail:         .space 4
g_s3_ctlq_count:        .space 4
g_s3_ctlq_buf:          .space (S3_CTLQ_SLOTS * S3_CTLQ_STRIDE)
/* Advertising held off while flash is written with all IRQs masked */
g_s3_adv_quiet_until:   .space 4
/* RWBLE wedge detector (EM_ET slot stuck in STARTED with no RWBLE IRQ) */
g_s3_wedge_irq:         .space 4
g_s3_wedge_ms:          .space 4
g_s3_wedge_last_ms:     .space 4        /* Cooldown timestamp between self-restarts */
    .globl g_s3_ble_wedge_cnt
g_s3_ble_wedge_cnt:     .space 4        /* self-recoveries done by hal_ble_poll */
/* Arguments of the last hal_ble_start / hal_ble_update_name (for self-recovery) */
g_s3_ble_name_ptr:      .space 4
g_s3_ble_is_ota:        .space 4

/* Scan Response buffer (AD Complete Local Name, up to 31B) */
g_s3_srsp_buf:          .space 32
g_s3_srsp_len:          .space 4

/* L2CAP RX reassembly + TX staging buffers */
g_s3_l2_rx_cid:         .space 4
g_s3_l2_rx_need:        .space 4
g_s3_l2_rx_pos:         .space 4
g_s3_l2_rx_buf:         .space 264
g_s3_l2_tx_buf:         .space 264
g_s3_hci_pkt_buf:       .space 40       /* HCI CMD / ACL fragment staging (<=32B) */

/* NUS RX ring (4 x 256B: u16 len @ +0, payload @ +4) */
g_s3_rxq_head:          .space 4
g_s3_rxq_tail:          .space 4
g_s3_rxq_count:         .space 4
g_s3_rxq_buf:           .space (S3_RXQ_SLOTS * 256)

/* NUS TX ring (32 x 256B: u16 len @ +0, payload @ +4) */
g_s3_txq_head:          .space 4
    .globl g_s3_txq_tail
g_s3_txq_tail:          .space 4
g_s3_txq_count:         .space 4
g_s3_txq_buf:           .space (S3_TXQ_SLOTS * 256)

/* MCRS CompBlob::Bonds export buffer (4 x 50B = 200B) */
g_s3_bonds_export:      .space 204

/* Our pure-ASM BLE ATT/SMP host instance (728B) */
    .align 4
    .globl g_s3_ble_host
g_s3_ble_host:          .space S3_BLE_HOST_SIZE

/* ============================================================================
 * Internal Byte Helpers & Advertising Name Builder
 * ============================================================================ */
    .section .text.s3_ble_hci_util, "ax", @progbits
    .align 4
    .literal_position

/* _s3_memcpy(dst=a2, src=a3, len=a4) */
    .align 4
_s3_memcpy:
    entry   sp, 16
1:  beqz    a4, 2f
    l8ui    a5, a3, 0
    s8i     a5, a2, 0
    addi    a2, a2, 1
    addi    a3, a3, 1
    addi    a4, a4, -1
    j       1b
2:  retw.n

/* _s3_build_srsp_name(node_name=a2, is_ota=a3) -> name_len (stored in g_s3_srsp_buf & g_s3_ble_host)
 * Matches ARM _sd_build_and_set_name:
 *   - is_ota == 0 && g_comp_ble_name non-empty -> use g_comp_ble_name verbatim
 *   - else "<MeshCore- | MeshCore-OTA-><node_name>" truncated UTF-8-safely to <=29B */
    .align 4
_s3_build_srsp_name:
    entry   sp, 32
    mov     a4, a2                  /* src name */
    movi    a6, g_s3_srsp_buf + 2   /* dst */
    movi    a7, 0                   /* len */

    bnez    a3, .Lbsn_ota
    movi    a5, g_comp_ble_name
    beqz    a5, .Lbsn_mc
    l8ui    a8, a5, 0
    beqz    a8, .Lbsn_mc
    mov     a4, a5
    j       .Lbsn_copy_name

.Lbsn_ota:
    movi    a5, .Ls3_ota_pfx
    j       .Lbsn_copy_pfx
.Lbsn_mc:
    movi    a5, .Ls3_mc_pfx
.Lbsn_copy_pfx:
    l8ui    a8, a5, 0
    beqz    a8, .Lbsn_copy_name
    add     a9, a6, a7
    s8i     a8, a9, 0
    addi    a5, a5, 1
    addi    a7, a7, 1
    j       .Lbsn_copy_pfx

.Lbsn_copy_name:
    beqz    a4, .Lbsn_done_name
.Lbsn_nl:
    movi    a9, 29
    bgeu    a7, a9, .Lbsn_utf8_trim
    l8ui    a8, a4, 0
    beqz    a8, .Lbsn_done_name
    add     a9, a6, a7
    s8i     a8, a9, 0
    addi    a4, a4, 1
    addi    a7, a7, 1
    j       .Lbsn_nl

.Lbsn_utf8_trim:
    /* If next byte is UTF-8 continuation (10xxxxxx), back up to lead byte */
    l8ui    a8, a4, 0
    movi    a9, 0xC0
    and     a8, a8, a9
    bnei    a8, 0x80, .Lbsn_done_name
.Lbsn_utl:
    bltui   a7, 10, .Lbsn_done_name
    addi    a7, a7, -1
    add     a9, a6, a7
    l8ui    a8, a9, 0
    movi    a9, 0xC0
    and     a8, a8, a9
    beqi    a8, 0x80, .Lbsn_utl

.Lbsn_done_name:
    movi    a5, g_s3_srsp_buf
    addi    a8, a7, 1
    s8i     a8, a5, 0               /* AD length = name_len + 1 */
    movi    a8, 0x09                /* AD Complete Local Name */
    s8i     a8, a5, 1
    addi    a8, a7, 2
    movi    a5, g_s3_srsp_len
    s32i    a8, a5, 0

    /* Copy up to 22 bytes into g_s3_ble_host GAP Device Name (0x2A00) + NUL-terminate */
    mov     a4, a7
    movi    a9, 23
    bltu    a4, a9, 1f
    movi    a4, 22
1:  movi    a5, g_s3_ble_host
    s8i     a4, a5, S3_BLE_OFF_NAME_LEN
    addi    a10, a5, S3_BLE_OFF_NAME
    mov     a11, a6
    mov     a12, a4
    call8   _s3_memcpy
    addi    a8, a5, S3_BLE_OFF_NAME
    add     a8, a8, a4
    movi    a9, 0
    s8i     a9, a8, 0               /* NUL-terminate for shorter renames */
    mov     a2, a7
    retw.n

/* _s3_rxq_push(const u8 *src=a2, u32 len=a3) */
    .align 4
_s3_rxq_push:
    entry   sp, 32
    beqz    a3, .Lrxp_done
    movi    a4, S3_BLE_MAX_PAYLOAD
    bltu    a3, a4, 1f
    mov     a3, a4
1:  movi    a4, g_s3_rxq_count
    l32i    a5, a4, 0
    bgeui   a5, S3_RXQ_SLOTS, .Lrxp_done
    movi    a6, g_s3_rxq_head
    l32i    a7, a6, 0
    slli    a8, a7, 8               /* slot * 256 */
    movi    a9, g_s3_rxq_buf
    add     a8, a9, a8
    s16i    a3, a8, 0               /* len */
    addi    a7, a7, 1
    extui   a7, a7, 0, 2            /* & 3 */
    s32i    a7, a6, 0
    addi    a5, a5, 1
    s32i    a5, a4, 0
    addi    a10, a8, 4
    mov     a11, a2
    mov     a12, a3
    call8   _s3_memcpy
.Lrxp_done:
    retw.n

/* ============================================================================
 * HCI ACL TX Fragmentation (L2CAP PDU -> <=27B HCI ACL fragments)
 *   void _s3_l2cap_tx(u32 cid=a2, const u8 *pld=a3, u32 len=a4)       raw, no credit check
 *   void s3_hci_send_l2cap(u32 cid=a2, const u8 *pld=a3, u32 len=a4)  control traffic
 * ============================================================================ */
    .section .text.s3_hci_send_l2cap, "ax", @progbits
    .align 4
    .literal_position
_s3_l2cap_tx:
    /* Register map: a4=rem, a5=src_ptr, a6=first_flag(1/0), a7=handle, a14=cid, a15=total_len */
    entry   sp, 64
    movi    a8, g_s3_hci_conn_valid
    l32i    a8, a8, 0
    beqz    a8, .Lsl2_done
    movi    a8, g_s3_hci_conn_handle
    l32i    a7, a8, 0
    mov     a5, a3                  /* src */
    mov     a6, a4                  /* rem */
    s32i    a2, sp, 0               /* save cid */
    s32i    a4, sp, 4               /* save total_len */
    movi    a8, 1
    s32i    a8, sp, 8               /* first = 1 */

.Lsl2_loop:
    movi    a9, g_s3_hci_pkt_buf
    movi    a8, 0x02                /* H4 ACL Data */
    s8i     a8, a9, 0
    s8i     a7, a9, 1               /* handle_lo */
    srli    a8, a7, 8
    extui   a8, a8, 0, 4            /* handle_hi */

    l32i    a10, sp, 8              /* first? */
    beqz    a10, .Lsl2_cont

    /* First fragment: PB = 0b00 (non-auto-flushable), 4B L2CAP header + up to 23B */
    s8i     a8, a9, 2
    movi    a10, 0
    s32i    a10, sp, 8              /* first = 0 */
    l32i    a10, sp, 4              /* total L2CAP len */
    s8i     a10, a9, 5
    srli    a10, a10, 8
    s8i     a10, a9, 6
    l32i    a10, sp, 0              /* L2CAP CID */
    s8i     a10, a9, 7
    srli    a10, a10, 8
    s8i     a10, a9, 8

    mov     a11, a6                 /* chunk = min(rem, 23) */
    movi    a12, 24
    bltu    a11, a12, 1f
    movi    a11, 23
1:  addi    a12, a11, 4             /* acl_len = chunk + 4 */
    s8i     a12, a9, 3
    srli    a10, a12, 8
    s8i     a10, a9, 4
    s32i    a11, sp, 12             /* save chunk */
    s32i    a12, sp, 16             /* save acl_len */

    addi    a10, a9, 9
    mov     a12, a11
    mov     a11, a5
    call8   _s3_memcpy
    j       .Lsl2_emit

.Lsl2_cont:
    /* Continuation fragment: PB = 0b01 (bit 4 of byte 2), up to 27B */
    movi    a10, 0x10
    or      a8, a8, a10
    s8i     a8, a9, 2
    mov     a11, a6                 /* chunk = min(rem, 27) */
    movi    a12, 28
    bltu    a11, a12, 2f
    movi    a11, 27
2:  s8i     a11, a9, 3
    movi    a10, 0
    s8i     a10, a9, 4
    s32i    a11, sp, 12             /* chunk */
    s32i    a11, sp, 16             /* acl_len */

    addi    a10, a9, 5
    mov     a12, a11
    mov     a11, a5
    call8   _s3_memcpy

.Lsl2_emit:
    l32i    a11, sp, 16             /* acl_len */
    addi    a11, a11, 5             /* total H4 packet = 5 + acl_len */
    movi    a10, g_s3_hci_pkt_buf
    call8   s3_ble_ctrl_send_hci

    /* Decrement TX credit (saturating at 0) */
    movi    a8, g_s3_hci_tx_credits
    l32i    a9, a8, 0
    beqz    a9, 3f
    addi    a9, a9, -1
    s32i    a9, a8, 0
3:
    l32i    a11, sp, 12             /* chunk */
    add     a5, a5, a11
    sub     a6, a6, a11
    bnez    a6, .Lsl2_loop

.Lsl2_done:
    retw.n

/* Control traffic (ATT responses, SMP, LE signaling, Security/MTU requests).
 * Every 27B fragment takes one of the 12 ROM ACL TX buffers; overrunning them drops a
 * fragment (the ROM asserts are no-ops), which leaves the peer waiting 30s for an ATT
 * response (Android GATT 133 / disconnect 0x13). Send immediately ONLY when the control
 * FIFO is empty AND there are credits for every fragment; otherwise enqueue into the
 * 4-slot strict-FIFO control queue drained strictly by ACL credit availability (B22). */
    .align 4
    .type s3_hci_send_l2cap, @function
s3_hci_send_l2cap:
    /* Register map: a2=cid, a3=payload, a4=len (all preserved across call8) */
    entry   sp, 32
    beqz    a4, .Lscl_ret
    movi    a8, g_s3_hci_conn_valid
    l32i    a8, a8, 0
    beqz    a8, .Lscl_ret
    call8   _s3_ctl_flush
    movi    a5, g_s3_ctlq_count
    l32i    a6, a5, 0
    bnez    a6, .Lscl_enq               /* preserve FIFO order; never bypass credits */
    addi    a9, a4, 4                   /* L2CAP header + payload */
    movi    a10, 0
    movi    a11, 0
1:  addi    a10, a10, 1
    addi    a9, a9, -27
    blt     a11, a9, 1b                 /* a10 = fragments */
    movi    a9, g_s3_hci_tx_credits
    l32i    a9, a9, 0
    bgeu    a9, a10, .Lscl_raw
.Lscl_enq:
    movi    a9, S3_CTLQ_PDU_MAX
    bltu    a9, a4, .Lscl_ret           /* drop oversized control PDU rather than overflowing */
    bgeui   a6, S3_CTLQ_SLOTS, .Lscl_ret/* queue full: never overrun 12-buf ROM ACL pool */
    movi    a7, g_s3_ctlq_head
    l32i    a8, a7, 0
    movi    a9, S3_CTLQ_STRIDE
    mull    a9, a8, a9
    movi    a10, g_s3_ctlq_buf
    add     a9, a10, a9                 /* slot ptr */
    s32i    a4, a9, 0                   /* slot.len */
    s32i    a2, a9, 4                   /* slot.cid */
    addi    a8, a8, 1
    extui   a8, a8, 0, 2                /* & (S3_CTLQ_SLOTS - 1) */
    s32i    a8, a7, 0
    addi    a6, a6, 1
    s32i    a6, a5, 0
    addi    a10, a9, 8                  /* slot.pdu */
    mov     a11, a3
    mov     a12, a4
    call8   _s3_memcpy
    retw.n
.Lscl_raw:
    mov     a10, a2
    mov     a11, a3
    mov     a12, a4
    call8   _s3_l2cap_tx
.Lscl_ret:
    retw.n
    .size s3_hci_send_l2cap, .-s3_hci_send_l2cap

/* Drain queued control PDUs in strict FIFO order while ROM ACL credits suffice. */
    .align 4
    .type _s3_ctl_flush, @function
_s3_ctl_flush:
    entry   sp, 32
.Lcfl_loop:
    movi    a4, g_s3_ctlq_count
    l32i    a5, a4, 0
    beqz    a5, .Lcfl_ret
    movi    a6, g_s3_hci_conn_valid
    l32i    a6, a6, 0
    bnez    a6, 1f
    movi    a6, 0
    s32i    a6, a4, 0                   /* link gone: drop queued control PDUs */
    movi    a4, g_s3_ctlq_head; s32i a6, a4, 0
    movi    a4, g_s3_ctlq_tail; s32i a6, a4, 0
    retw.n
1:  movi    a6, g_s3_ctlq_tail
    l32i    a7, a6, 0
    movi    a8, S3_CTLQ_STRIDE
    mull    a8, a7, a8
    movi    a9, g_s3_ctlq_buf
    add     a8, a9, a8                  /* slot ptr */
    l32i    a3, a8, 0                   /* a3 = slot.len */
    addi    a9, a3, 4
    movi    a10, 0
    movi    a11, 0
2:  addi    a10, a10, 1
    addi    a9, a9, -27
    blt     a11, a9, 2b                 /* a10 = required fragments */
    movi    a9, g_s3_hci_tx_credits
    l32i    a9, a9, 0
    bltu    a9, a10, .Lcfl_ret          /* wait for credits; preserve FIFO order */
    addi    a7, a7, 1
    extui   a7, a7, 0, 2                /* & (S3_CTLQ_SLOTS - 1) */
    s32i    a7, a6, 0
    addi    a5, a5, -1
    s32i    a5, a4, 0
    l32i    a10, a8, 4                  /* slot.cid */
    addi    a11, a8, 8                  /* slot.pdu */
    mov     a12, a3                     /* slot.len */
    call8   _s3_l2cap_tx
    j       .Lcfl_loop
.Lcfl_ret:
    retw.n
    .size _s3_ctl_flush, .-_s3_ctl_flush

/* ============================================================================
 * Controller -> Host HCI Dispatcher (called from s3_vhci_send_to_host)
 *   void s3_hci_on_rx_from_ctrl(const u8 *data=a2, u32 len=a3)
 * ============================================================================ */
    .section .text.s3_hci_on_rx_from_ctrl, "ax", @progbits
    .align 4
    .literal_position
    .globl s3_hci_on_rx_from_ctrl
    .type s3_hci_on_rx_from_ctrl, @function
s3_hci_on_rx_from_ctrl:
    entry   sp, 48
    beqz    a2, .Lhrx_ret
    bltui   a3, 3, .Lhrx_ret

    /* Diagnostic counter + snapshot first 4 bytes */
    movi    a4, g_s3_hci_rx_cnt
    l32i    a5, a4, 0
    addi    a5, a5, 1
    s32i    a5, a4, 0

    l8ui    a4, a2, 0               /* H4 packet type */
    beqi    a4, 0x04, .Lhrx_evt
    beqi    a4, 0x02, .Lhrx_acl
    retw.n

/* --- HCI Event (type == 0x04) --- */
.Lhrx_evt:
    bltui   a3, 4, .Lhrx_ret
    l8ui    a5, a2, 2               /* H4 event parameter length */
    addi    a5, a5, 3
    bne     a5, a3, .Lhrx_ret
    l8ui    a5, a2, 1               /* evt_code */
    l8ui    a6, a2, 3               /* param[0] (subevt or status) */
    movi    a7, 0
    bltui   a3, 5, 1f
    l8ui    a7, a2, 4               /* param[1] */
1:  slli    a8, a5, 8;  or a8, a8, a4
    slli    a9, a6, 16; or a8, a8, a9
    slli    a9, a7, 24; or a8, a8, a9
    movi    a9, g_s3_hci_last_evt
    s32i    a8, a9, 0

    /* Record non-0x13 HCI events as compact u32: [evt<<24 | p0<<16 | p1<<8 | p3_or_p2] */
    movi    a9, 0x13
    beq     a5, a9, .Lhrx_evt_disp
    movi    a11, 0
    movi    a9, 0x05
    bne     a5, a9, 10f
    bltui   a3, 7, 11f
    l8ui    a11, a2, 6              /* Disconn reason */
    j       11f
10: bltui   a3, 6, 11f
    l8ui    a11, a2, 5
11: slli    a12, a5, 24
    slli    a13, a6, 16; or a12, a12, a13
    slli    a13, a7, 8;  or a12, a12, a13
    or      a12, a12, a11
    movi    a8, g_s3_hci_log_idx
    l32i    a9, a8, 0
    extui   a10, a9, 0, 4
    addi    a9, a9, 1
    s32i    a9, a8, 0
    slli    a10, a10, 2
    movi    a11, g_s3_hci_log
    add     a10, a11, a10
    s32i    a12, a10, 0

.Lhrx_evt_disp:
    movi    a9, 0x3E; beq a5, a9, .Lhrx_le_meta
    beqi    a5, 0x05, .Lhrx_disconn
    beqi    a5, 0x08, .Lhrx_enc_chg
    movi    a9, 0x0E; beq a5, a9, .Lhrx_cmd_cmp
    movi    a9, 0x30; beq a5, a9, .Lhrx_key_ref
    movi    a9, 0x13; beq a5, a9, .Lhrx_num_comp
    retw.n

/* Command Complete (0x0E): trace LTK_Request_Reply (0x201A) status into g_s3_smp_trace[15:8] */
.Lhrx_cmd_cmp:
    bltui   a3, 7, .Lhrx_ret
    l8ui    a8, a2, 4
    movi    a9, 0x1A; bne a8, a9, .Lhrx_ret
    l8ui    a8, a2, 5
    movi    a9, 0x20; bne a8, a9, .Lhrx_ret
    l8ui    a8, a2, 6               /* status (0=OK) */
    beqz    a8, 1f
    /* Do not retain a binding if the controller rejected this LTK. */
    movi    a9, 9
    bne     a3, a9, 1f
    l8ui    a9, a2, 7
    l8ui    a10, a2, 8
    slli    a10, a10, 8
    or      a9, a9, a10
    movi    a10, g_s3_hci_conn_handle
    l32i    a10, a10, 0
    bne     a9, a10, 1f
    movi    a9, g_s3_ble_host
    l8ui    a10, a9, BLE_OFF_KEYED
    beqz    a10, 1f                 /* already encrypted, ignore a delayed status */
    movi    a10, 0
    s8i     a10, a9, S3_BLE_OFF_NOTIFY_BOND
1:  movi    a9, 0x80; or a8, a8, a9
    slli    a8, a8, 8
    movi    a9, g_s3_smp_trace; l32i a10, a9, 0; movi a11, 0xFFFF00FF; and a10, a10, a11; or a10, a10, a8; s32i a10, a9, 0
    retw.n

.Lhrx_le_meta:
    /* a6 = subevent code */
    beqi    a6, 0x01, .Lhrx_le_conn
    beqi    a6, 0x0A, .Lhrx_le_conn
    beqi    a6, 0x03, .Lhrx_le_updated
    beqi    a6, 0x05, .Lhrx_ltk_req
    beqi    a6, 0x06, .Lhrx_conn_param_req
    retw.n

/* Use controller-confirmed parameters only. A request may be rejected,
 * or a completion from the previous peer may arrive after reconnect. */
.Lhrx_le_updated:
    movi    a4, 13
    bne     a3, a4, .Lhrx_ret
    l8ui    a4, a2, 4
    bnez    a4, .Lhrx_ret
    movi    a4, g_s3_hci_conn_valid
    l32i    a4, a4, 0
    beqz    a4, .Lhrx_ret
    l8ui    a4, a2, 5
    l8ui    a5, a2, 6
    slli    a5, a5, 8
    or      a4, a4, a5
    movi    a5, g_s3_hci_conn_handle
    l32i    a5, a5, 0
    bne     a4, a5, .Lhrx_ret
    /* Connection update instant completed on this link: release LLCP Phase-1 hold early */
    call8   _s3_hci_clear_llcp_hold
    addi    a10, a2, 7
    call8   _s3_conn_intv
    addi    a10, a2, 11
    call8   _s3_supervision
    retw.n

/* LE Remote Connection Parameter Request (subevt 0x06): accept peer parameters via 0x2020 */
.Lhrx_conn_param_req:
    movi    a9, 14
    bne     a3, a9, .Lhrx_ret
    /* A delayed request must not change parameters after a reconnect. */
    movi    a4, g_s3_hci_conn_valid
    l32i    a4, a4, 0
    beqz    a4, .Lhrx_ret
    l8ui    a4, a2, 4
    l8ui    a5, a2, 5
    slli    a5, a5, 8
    or      a4, a4, a5
    movi    a5, g_s3_hci_conn_handle
    l32i    a5, a5, 0
    bne     a4, a5, .Lhrx_ret
    /* Hold TDM Phase 1 (BLE) across the upcoming LL_CONNECTION_UPDATE_IND instant */
    movi    a10, 650
    call8   _s3_hci_arm_llcp_hold
    movi    a8, g_s3_hci_pkt_buf
    movi    a9, 0x01; s8i a9, a8, 0
    movi    a9, 0x20; s8i a9, a8, 1
    s8i     a9, a8, 2               /* opcode = 0x2020 */
    movi    a9, 14;   s8i a9, a8, 3 /* param_len = 14 */
    addi    a10, a8, 4
    addi    a11, a2, 4
    movi    a12, 10                 /* handle + intv_min + intv_max + latency + timeout */
    call8   _s3_memcpy
    movi    a8, g_s3_hci_pkt_buf
    movi    a9, 0
    s8i     a9, a8, 14              /* min_ce_len = 0 */
    s8i     a9, a8, 15
    s8i     a9, a8, 16              /* max_ce_len = 0 */
    s8i     a9, a8, 17
    mov     a10, a8
    movi    a11, 18
    call8   s3_ble_ctrl_send_hci
    retw.n

/* LE Connection Complete (0x01) / LE Enhanced Connection Complete (0x0A) */
.Lhrx_le_conn:
    bltui   a3, 5, .Lhrx_ret
    l8ui    a4, a2, 4               /* status */
    bnez    a4, .Lhrx_le_conn_fail
    movi    a9, 15
    bltu    a3, a9, .Lhrx_ret
    l8ui    a4, a2, 8               /* types 2/3 require Enhanced Connection Complete */
    bgeui   a4, 4, .Lhrx_ret
    bltui   a4, 2, 1f
    beqi    a6, 1, .Lhrx_ret
    movi    a9, 34
    bne     a3, a9, .Lhrx_ret
1:  l8ui    a4, a2, 7               /* peripheral role (1), one live handle only */
    bnei    a4, 1, .Lhrx_le_conn_fail
    movi    a4, g_s3_hci_conn_valid
    l32i    a4, a4, 0
    bnez    a4, .Lhrx_ret
    l8ui    a5, a2, 5               /* handle_lo */
    l8ui    a6, a2, 6               /* handle_hi */
    slli    a6, a6, 8
    or      a5, a5, a6
    movi    a6, 0x0f00              /* maximum HCI connection handle is 0x0eff */
    bgeu    a5, a6, .Lhrx_ret
    movi    a6, g_s3_hci_conn_handle; s32i a5, a6, 0
    /* H4 + LE Meta: interval, latency, timeout start at 15 (legacy)
       or 27 (enhanced, two extra 6-byte RPAs). Never reuse a prior timer. */
    movi    a5, g_s3_supervision_ms
    movi    a6, 0
    s32i    a6, a5, 0
    movi    a5, g_s3_conn_intv_ms
    s32i    a6, a5, 0
    l8ui    a6, a2, 3
    movi    a5, 22
    beqi    a6, 1, .Lhrx_link_size
    movi    a5, 34
.Lhrx_link_size:
    bne     a3, a5, .Lhrx_link_set
    add     a10, a2, a5
    addi    a10, a10, -7
    call8   _s3_conn_intv
    add     a10, a2, a5
    addi    a10, a10, -3
    call8   _s3_supervision
.Lhrx_link_set:
    movi    a6, g_s3_link_epoch
    l32i    a5, a6, 0
    addi    a5, a5, 1
    s32i    a5, a6, 0
    movi    a5, 1
    movi    a6, g_s3_hci_conn_valid;  s32i a5, a6, 0
    /* Trace bit0 = LE Connection Complete seen */
    movi    a6, g_s3_smp_trace; movi a5, 0x00010000; s32i a5, a6, 0
    /* Boost BLE TDM (160ms BT / 25ms Wi-Fi) for up to 3.5s on fresh connection for instant
     * LL + MTU + GATT discovery (cleared early once CCCD is subscribed; Wi-Fi stays alive!),
     * plus a brief 200ms immediate Phase-1 hold so the first 6 connection events never hit 0x3E! */
    movi    a6, g_s3_ble_now_ms; l32i a5, a6, 0
    movi    a6, 3500; add a5, a5, a6
    movi    a6, g_s3_coex_bt_boost_ms; s32i a5, a6, 0
    movi    a10, 200
    call8   _s3_hci_arm_llcp_hold
    movi    a5, 0
    movi    a6, g_s3_ble_adv_active;   s32i a5, a6, 0
    movi    a6, g_s3_hci_encrypted;    s32i a5, a6, 0
    movi    a6, g_s3_adv_restart_pend; s32i a5, a6, 0
    movi    a6, g_s3_sec_req_pend;     s32i a5, a6, 0
    movi    a6, g_s3_sec_req_sent;     s32i a5, a6, 0
    movi    a6, g_s3_l2_rx_need;       s32i a5, a6, 0
    movi    a6, g_s3_l2_rx_pos;        s32i a5, a6, 0
    movi    a6, g_s3_rxq_head;         s32i a5, a6, 0
    movi    a6, g_s3_rxq_tail;         s32i a5, a6, 0
    movi    a6, g_s3_rxq_count;        s32i a5, a6, 0
    movi    a5, 12
    movi    a6, g_s3_hci_tx_credits;   s32i a5, a6, 0
    movi    a5, 0
    movi    a6, g_s3_cpu_req_at;       s32i a5, a6, 0
    movi    a6, g_s3_cpu_req_sent;     s32i a5, a6, 0
    movi    a6, g_s3_mtu_req_sent;     s32i a5, a6, 0
    movi    a6, g_s3_ctlq_head;        s32i a5, a6, 0
    movi    a6, g_s3_ctlq_tail;        s32i a5, a6, 0
    movi    a6, g_s3_ctlq_count;       s32i a5, a6, 0
    movi    a6, g_s3_wedge_ms;         s32i a5, a6, 0

    /* Reset per-connection ATT/SMP fields (APP-4: clear AUTH/KEYED BEFORE set_peer_addr) */
    movi    a4, g_s3_ble_host
    movi    a5, ATT_MTU_DEFAULT
    s16i    a5, a4, BLE_OFF_MTU
    movi    a5, 0
    s32i    a5, a4, BLE_OFF_CCCD        /* u16 CCCD + AUTH + KEYED */
    s16i    a5, a4, BLE_OFF_LTK_FRESH   /* fresh LTK + per-link notify_bond */
    s16i    a5, a4, S3_BLE_OFF_SMP_STAGE /* stage + round */
    s32i    a5, a4, S3_BLE_OFF_RX_LEN
    s32i    a5, a4, S3_BLE_OFF_PREP_LEN

    /* Set peer address (sets BLE_OFF_KEYED=1 if bonded) */
    l8ui    a11, a2, 8
    extui   a11, a11, 0, 1          /* 0=public, 1=random */
    movi    a10, g_s3_ble_host
    addi    a12, a2, 9              /* peer_addr[6] */
    call8   mc_ble_set_peer_addr

    /* Open mode (pin == 0): authorize NUS immediately without SMP */
    movi    a4, g_s3_ble_open_mode
    l32i    a4, a4, 0
    bnez    a4, .Lhrx_le_open

    /* APP-1: Bonded peer reconnecting (pin != 0 && KEYED != 0) -> arm SMP_OP_SECURITY_REQ */
    movi    a4, g_s3_ble_host
    l8ui    a5, a4, BLE_OFF_KEYED
    beqz    a5, .Lhrx_ret
    movi    a5, 1
    movi    a6, g_s3_sec_req_pend
    s32i    a5, a6, 0
    retw.n

.Lhrx_le_open:
    movi    a4, g_s3_ble_host
    movi    a5, 1
    s8i     a5, a4, BLE_OFF_AUTH
    movi    a5, 0
    s8i     a5, a4, BLE_OFF_KEYED
    /* No encryption in open mode: ask for coex-friendly parameters after discovery */
    movi    a6, g_s3_ble_now_ms; l32i a5, a6, 0
    movi    a6, 3000; add a5, a5, a6
    bnez    a5, 1f
    movi    a5, 1
1:  movi    a6, g_s3_cpu_req_at; s32i a5, a6, 0
    retw.n

.Lhrx_le_conn_fail:
    /* RC-1: Failed-to-Establish (e.g. 0x3E) stops HW adv without emitting 0x05!
     * Don't disturb a live connection or an already-armed retry backoff. */
    movi    a5, g_s3_hci_conn_valid
    l32i    a6, a5, 0
    bnez    a6, .Lhrx_ret
    l8ui    a4, a2, 4
    beqz    a4, 1f
    movi    a6, g_s3_last_disc_reason; s32i a4, a6, 0
1:  movi    a5, 0
    movi    a6, g_s3_ble_adv_active;   s32i a5, a6, 0
    movi    a6, g_s3_hci_encrypted;    s32i a5, a6, 0
    movi    a6, g_s3_sec_req_pend;     s32i a5, a6, 0
    movi    a6, g_s3_sec_req_sent;     s32i a5, a6, 0
    movi    a5, g_s3_adv_restart_pend
    l32i    a6, a5, 0
    bnez    a6, .Lhrx_ret
    movi    a6, 1
    s32i    a6, a5, 0
    movi    a6, g_s3_ble_now_ms; l32i a5, a6, 0
    addi    a5, a5, 40
    movi    a6, g_s3_adv_restart_at;   s32i a5, a6, 0
    retw.n

/* LE Long Term Key Request (subevt 0x05): reply with fresh or bonded LTK */
.Lhrx_ltk_req:
    bnei    a3, 16, .Lhrx_ret
    movi    a6, g_s3_hci_conn_valid
    l32i    a6, a6, 0
    beqz    a6, .Lhrx_ret
    l8ui    a4, a2, 4               /* handle_lo */
    l8ui    a5, a2, 5               /* handle_hi */
    slli    a7, a5, 8               /* HCI event handles have no ACL flags */
    or      a7, a4, a7
    movi    a6, g_s3_hci_conn_handle
    l32i    a6, a6, 0
    bne     a7, a6, .Lhrx_ret
    /* Hold TDM Phase 1 (BLE) across LL_ENC_RSP -> LL_START_ENC_REQ -> LL_START_ENC_RSP
     * (released early on Encryption Change 0x08 / Key Refresh 0x30; prevents 0x3D MIC_FAILURE). */
    movi    a10, 500
    call8   _s3_hci_arm_llcp_hold
    movi    a6, g_s3_smp_trace; l32i a7, a6, 0; movi a8, 0x00020000; or a7, a7, a8; s32i a7, a6, 0
    movi    a6, g_s3_ble_host
    movi    a7, 0                   /* ltk_ptr = NULL */

    /* RC-4: In open mode (pin == 0), BLE_OFF_AUTH is pre-set without SMP/LTK.
     * If BLE_OFF_KEYED == 0, send Negative Reply instead of stale/zero S3_BLE_OFF_LTK. */
    movi    a8, g_s3_ble_open_mode
    l32i    a8, a8, 0
    beqz    a8, .Lltk_chk_auth
    l8ui    a8, a6, BLE_OFF_KEYED
    beqz    a8, .Lltk_neg

.Lltk_chk_auth:
    /* Prefer the LTK of a pairing that was finished on this link */
    l8ui    a8, a6, BLE_OFF_LTK_FRESH
    beqz    a8, .Lltk_try_bond
    movi    a8, S3_BLE_OFF_LTK
    add     a7, a6, a8
    j       .Lltk_have

.Lltk_try_bond:
    s8i     a7, a6, S3_BLE_OFF_NOTIFY_BOND
    mov     a10, a6
    addi    a11, a6, BLE_OFF_PEER_ADDR
    call8   mc_ble_match_rpa
    bltz    a10, .Lltk_neg
    /* Follow the actual LTK through LRU, including any reordering. */
    mov     a7, a10
    mov     a11, a10
    mov     a10, a6
    call8   mc_ble_bond_touch
    beq     a10, a7, 1f
    movi    a8, 1
    movi    a9, g_s3_bonds_dirty
    s32i    a8, a9, 0
1:  movi    a8, BLE_BOND_STRIDE
    mull    a8, a10, a8
    movi    a9, g_s3_ble_host + S3_BLE_OFF_BONDS
    add     a7, a9, a8
    /* Keep a binding only for a typed public/static identity (including
     * controller-resolved types 2/3) or an RPA resolved by the host. A raw
     * random address match alone must not restore a previous subscription. */
    addi    a10, a7, BOND_OFF_ADDR
    addi    a11, a6, BLE_OFF_PEER_ADDR
    movi    a12, 6
    call8   ble_ct_memeq
    l8ui    a8, a6, BLE_OFF_PEER_ADDR_TYPE
    beqz    a10, 2f
    l8ui    a9, a7, BOND_OFF_ADDR_TYPE
    bne     a8, a9, .Lltk_no_bind
    beqz    a8, 3f
    l8ui    a9, a7, BOND_OFF_ADDR + 5
    srli    a9, a9, 6
    bnei    a9, 3, .Lltk_no_bind
    j       3f
2:  /* A non-identical address could only match via mc_ble_rpa_resolves. */
    beqz    a8, .Lltk_no_bind
3:  movi    a8, g_s3_ble_host + S3_BLE_OFF_BONDS
    sub     a8, a7, a8
    addi    a8, a8, S3_BOND_OFF_NOTIFY
    s8i     a8, a6, S3_BLE_OFF_NOTIFY_BOND
.Lltk_no_bind:
    addi    a7, a7, BOND_OFF_LTK

.Lltk_have:
    movi    a8, g_s3_smp_trace; l32i a9, a8, 0; movi a10, 0x00040000; or a9, a9, a10; s32i a9, a8, 0
    /* Build HCI_LE_LTK_Request_Reply (0x201A, 22 bytes) */
    movi    a8, g_s3_hci_pkt_buf
    movi    a9, 0x01; s8i a9, a8, 0
    movi    a9, 0x1A; s8i a9, a8, 1
    movi    a9, 0x20; s8i a9, a8, 2
    movi    a9, 18;   s8i a9, a8, 3
    s8i     a4, a8, 4
    s8i     a5, a8, 5
    addi    a10, a8, 6
    mov     a11, a7
    movi    a12, 16
    call8   _s3_memcpy
    movi    a10, g_s3_hci_pkt_buf
    movi    a11, 22
    call8   s3_ble_ctrl_send_hci
    beqz    a10, .Lhrx_ret
    movi    a8, 0
    s8i     a8, a6, S3_BLE_OFF_NOTIFY_BOND
    retw.n

.Lltk_neg:
    movi    a8, g_s3_smp_trace; l32i a9, a8, 0; movi a10, 0x00080000; or a9, a9, a10; s32i a9, a8, 0
    /* Build HCI_LE_LTK_Request_Negative_Reply (0x201B, 6 bytes) */
    movi    a8, g_s3_hci_pkt_buf
    movi    a9, 0x01; s8i a9, a8, 0
    movi    a9, 0x1B; s8i a9, a8, 1
    movi    a9, 0x20; s8i a9, a8, 2
    movi    a9, 2;    s8i a9, a8, 3
    s8i     a4, a8, 4
    s8i     a5, a8, 5
    movi    a10, g_s3_hci_pkt_buf
    movi    a11, 6
    call8   s3_ble_ctrl_send_hci
    retw.n

/* Disconnection Complete (0x05) */
.Lhrx_disconn:
    /* Only a successful disconnect of our current handle can tear
     * down ATT/SMP and re-advertise. Ignore stale/failed events. */
    bltui   a3, 7, .Lhrx_ret
    l8ui    a4, a2, 3               /* status */
    bnez    a4, .Lhrx_ret
    movi    a4, g_s3_hci_conn_valid
    l32i    a5, a4, 0
    beqz    a5, .Lhrx_ret
    l8ui    a5, a2, 4
    l8ui    a6, a2, 5
    slli    a6, a6, 8
    or      a5, a5, a6
    movi    a4, g_s3_hci_conn_handle
    l32i    a4, a4, 0
    bne     a4, a5, .Lhrx_ret
    /* Save exact disconnect reason (a2[6]) for the link we are ending */
    l8ui    a5, a2, 6
    movi    a6, g_s3_last_disc_reason; s32i a5, a6, 0
    slli    a5, a5, 24
    movi    a6, g_s3_hci_last_evt; l32i a7, a6, 0; movi a8, 0x00FFFFFF; and a7, a7, a8; or a7, a7, a5; s32i a7, a6, 0
    movi    a4, 0
    movi    a5, g_s3_llc_enc_state;   s32i a4, a5, 0
    movi    a5, g_s3_supervision_ms;  s32i a4, a5, 0
    movi    a5, g_s3_tdm_cadence;     s32i a4, a5, 0
    movi    a5, g_s3_conn_intv_ms;    s32i a4, a5, 0
    movi    a5, g_s3_ble_adv_active;  s32i a4, a5, 0
    movi    a5, g_s3_hci_conn_valid;  s32i a4, a5, 0
    movi    a5, g_s3_hci_encrypted;   s32i a4, a5, 0
    movi    a5, g_s3_sec_req_pend;    s32i a4, a5, 0
    movi    a5, g_s3_sec_req_sent;    s32i a4, a5, 0
    movi    a5, g_s3_l2_rx_need;      s32i a4, a5, 0
    movi    a5, g_s3_l2_rx_pos;       s32i a4, a5, 0
    movi    a5, g_s3_rxq_head;        s32i a4, a5, 0
    movi    a5, g_s3_rxq_tail;        s32i a4, a5, 0
    movi    a5, g_s3_rxq_count;       s32i a4, a5, 0
    movi    a5, g_s3_txq_count;       s32i a4, a5, 0
    movi    a5, g_s3_txq_head;        s32i a4, a5, 0
    movi    a5, g_s3_txq_tail;        s32i a4, a5, 0
    movi    a5, 0xFFFF
    movi    a6, g_s3_hci_conn_handle; s32i a5, a6, 0
    movi    a5, 12
    movi    a6, g_s3_hci_tx_credits;  s32i a5, a6, 0
    movi    a5, g_s3_cpu_req_at;      s32i a4, a5, 0
    movi    a5, g_s3_cpu_req_sent;    s32i a4, a5, 0
    movi    a5, g_s3_mtu_req_sent;    s32i a4, a5, 0
    movi    a5, g_s3_ctlq_head;       s32i a4, a5, 0
    movi    a5, g_s3_ctlq_tail;       s32i a4, a5, 0
    movi    a5, g_s3_ctlq_count;      s32i a4, a5, 0
    movi    a5, g_s3_wedge_ms;        s32i a4, a5, 0

    movi    a5, g_s3_ble_host
    s32i    a4, a5, BLE_OFF_CCCD        /* u16 CCCD + AUTH + KEYED */
    s16i    a4, a5, BLE_OFF_LTK_FRESH   /* fresh LTK + per-link notify_bond */
    s32i    a4, a5, S3_BLE_OFF_PREP_LEN
    s16i    a4, a5, S3_BLE_OFF_SMP_STAGE /* stage + round */
    movi    a6, ATT_MTU_DEFAULT
    s16i    a6, a5, BLE_OFF_MTU

    /* RC-2 + APP-3: Defer advertising restart by 40ms so post-disconnect rsil 15
     * flash saves & ROM lld_con/llm teardown complete BEFORE advertising restarts. */
    movi    a4, 1
    movi    a5, g_s3_adv_restart_pend
    s32i    a4, a5, 0
    movi    a5, g_s3_ble_now_ms; l32i a4, a5, 0
    addi    a6, a4, 40
    movi    a5, g_s3_adv_restart_at;   s32i a6, a5, 0
    addi    a4, a4, 200
    movi    a5, g_s3_coex_bt_boost_ms; s32i a4, a5, 0
    call8   _s3_hci_clear_llcp_hold
    movi    a5, g_ui_ble_pin_active
    beqz    a5, 1f
    movi    a4, 0
    s32i    a4, a5, 0
1:  retw.n

/* Encryption Change (0x08) */
.Lhrx_enc_chg:
    bnei    a3, 7, .Lhrx_ret
    movi    a6, g_s3_hci_conn_valid
    l32i    a6, a6, 0
    beqz    a6, .Lhrx_ret
    l8ui    a5, a2, 4               /* handle_lo */
    l8ui    a6, a2, 5               /* handle_hi */
    slli    a7, a6, 8
    or      a7, a5, a7
    movi    a8, g_s3_hci_conn_handle
    l32i    a8, a8, 0
    bne     a7, a8, .Lhrx_ret
    /* Ignore reserved Encryption_Enabled values on a successful LE event. */
    l8ui    a4, a2, 3               /* status */
    bnez    a4, 1f
    l8ui    a5, a2, 6
    bgeui   a5, 2, .Lhrx_ret
1:  /* Encryption procedure finished on active handle -> release LLCP hold */
    call8   _s3_hci_clear_llcp_hold
    beqz    a4, .Lenc_auth
    /* RC-4: Failed re-encryption on active handle -> queue HCI_Disconnect (0x0406, reason=0x05) */
    movi    a7, g_s3_hci_pkt_buf
    movi    a8, 0x01; s8i a8, a7, 0
    movi    a8, 0x06; s8i a8, a7, 1
    movi    a8, 0x04; s8i a8, a7, 2
    movi    a8, 3;    s8i a8, a7, 3
    s8i     a5, a7, 4
    s8i     a6, a7, 5
    movi    a8, 0x05; s8i a8, a7, 6 /* reason = 0x05 Authentication Failure */
    mov     a10, a7
    movi    a11, 7
    call8   s3_ble_ctrl_send_hci
    movi    a5, 0
.Lenc_auth:
    movi    a6, g_s3_hci_encrypted
    s32i    a5, a6, 0
    movi    a6, g_s3_ble_host
    s8i     a5, a6, BLE_OFF_AUTH
    movi    a7, 0
    l8ui    a8, a6, BLE_OFF_KEYED
    s8i     a7, a6, BLE_OFF_KEYED
    bnez    a5, 1f
    s32i    a7, a6, S3_BLE_OFF_PREP_LEN
    s16i    a7, a6, BLE_OFF_CCCD
    s8i     a7, a6, S3_BLE_OFF_NOTIFY_BOND
    retw.n
1:  /* One successful encryption change after this link's bonded LTK reply. */
    beqz    a8, 2f
    l8ui    a8, a6, S3_BLE_OFF_NOTIFY_BOND
    beqz    a8, 2f
    movi    a9, g_s3_ble_host + S3_BLE_OFF_BONDS
    add     a9, a9, a8
    l8ui    a8, a9, 0
    s16i    a8, a6, BLE_OFF_CCCD
2:
    movi    a6, g_s3_smp_trace; l32i a8, a6, 0; movi a9, 0x00100000; or a8, a8, a9; s32i a8, a6, 0
    /* Encrypted: ask once per link for coex-friendly connection parameters (sent 2s
     * later from hal_ble_poll so MTU/discovery still run at the central's fast interval) */
    movi    a6, g_s3_cpu_req_sent; l32i a8, a6, 0
    bnez    a8, 3f
    movi    a6, g_s3_ble_now_ms; l32i a8, a6, 0
    movi    a9, 2000; add a8, a8, a9
    bnez    a8, 4f
    movi    a8, 1
4:  movi    a6, g_s3_cpu_req_at; s32i a8, a6, 0
3:
    movi    a6, g_ui_ble_pin_active
    beqz    a6, 2f
    s32i    a7, a6, 0
2:  j       .Ll2_att_rxchk          /* Restored CCCD also negotiates MTU and ends boost */

/* Encryption Key Refresh Complete (0x30) */
.Lhrx_key_ref:
    bltui   a3, 6, .Lhrx_ret
    l8ui    a4, a2, 3               /* status */
    bnez    a4, .Lhrx_ret
    movi    a6, g_s3_hci_conn_valid
    l32i    a6, a6, 0
    beqz    a6, .Lhrx_ret
    l8ui    a4, a2, 4
    l8ui    a5, a2, 5
    slli    a5, a5, 8
    or      a4, a4, a5
    movi    a6, g_s3_hci_conn_handle
    l32i    a6, a6, 0
    bne     a4, a6, .Lhrx_ret
    /* Key refresh procedure finished -> release LLCP hold */
    call8   _s3_hci_clear_llcp_hold
    movi    a5, 1
    movi    a6, g_s3_hci_encrypted; s32i a5, a6, 0
    movi    a6, g_s3_ble_host
    s8i     a5, a6, BLE_OFF_AUTH
    movi    a5, 0
    s8i     a5, a6, BLE_OFF_KEYED
    retw.n

/* Number of Completed Packets (0x13) */
.Lhrx_num_comp:
    bltui   a3, 8, .Lhrx_ret
    movi    a4, g_s3_hci_conn_valid; l32i a4, a4, 0
    beqz    a4, .Lhrx_ret
    l8ui    a4, a2, 3               /* num_handles */
    beqz    a4, .Lhrx_ret
    addi    a7, a4, 1
    slli    a7, a7, 2
    bne     a3, a7, .Lhrx_ret
    movi    a7, g_s3_hci_conn_handle; l32i a7, a7, 0
    addi    a8, a2, 4
.Lhrx_credit_find:
    l8ui    a5, a8, 0
    l8ui    a6, a8, 1
    slli    a6, a6, 8
    or      a5, a5, a6
    beq     a5, a7, .Lhrx_credit_found
    addi    a8, a8, 4
    addi    a4, a4, -1
    bnez    a4, .Lhrx_credit_find
    retw.n
.Lhrx_credit_found:
    l8ui    a5, a8, 2
    l8ui    a6, a8, 3
    slli    a6, a6, 8
    or      a5, a5, a6              /* completed */
    movi    a6, g_s3_hci_tx_credits
    l32i    a7, a6, 0
    add     a7, a7, a5
    movi    a8, 12
    bgeu    a8, a7, 1f
    movi    a7, 12
1:  s32i    a7, a6, 0
    call8   _s3_ctl_flush           /* a parked ATT/SMP reply can go out now */
    retw.n

/* --- HCI ACL Data (type == 0x02) --- */
.Lhrx_acl:
    bltui   a3, 5, .Lhrx_ret
    /* ACL never creates a connection. A late packet after disconnect
     * must not inhibit the pending advertising restart. */
    movi    a8, g_s3_hci_conn_valid
    l32i    a9, a8, 0
    beqz    a9, .Lhrx_ret
    l8ui    a4, a2, 1
    l8ui    a5, a2, 2
    extui   a5, a5, 0, 4
    slli    a5, a5, 8
    or      a4, a4, a5
    movi    a9, g_s3_hci_conn_handle
    l32i    a9, a9, 0
    bne     a4, a9, .Lhrx_ret
    l8ui    a4, a2, 2               /* hi byte: PB in bits [5:4] */
    extui   a4, a4, 4, 2            /* pb */
    l8ui    a5, a2, 3
    l8ui    a6, a2, 4
    slli    a6, a6, 8
    or      a5, a5, a6              /* acl_len */
    addi    a7, a3, -5
    bne     a5, a7, .Lhrx_ret

    /* Log compact ACL RX: 0xAC=first [len, att_op, b1], 0xAD=cont [len, b0, b1] */
    movi    a12, 0xAC
    beqi    a4, 1, 12f
    movi    a10, 0; movi a11, 0
    movi    a9, 10; bltu a3, a9, 13f; l8ui a10, a2, 9
    movi    a9, 11; bltu a3, a9, 13f; l8ui a11, a2, 10
    j       13f
12: movi    a12, 0xAD
    movi    a10, 0; movi a11, 0
    movi    a9, 6; bltu a3, a9, 13f; l8ui a10, a2, 5
    movi    a9, 7; bltu a3, a9, 13f; l8ui a11, a2, 6
13: slli    a12, a12, 24
    extui   a9, a5, 0, 8; slli a9, a9, 16; or a12, a12, a9
    slli    a10, a10, 8; or a12, a12, a10
    or      a12, a12, a11
    movi    a8, g_s3_hci_log_idx
    l32i    a9, a8, 0
    extui   a10, a9, 0, 4
    addi    a9, a9, 1
    s32i    a9, a8, 0
    slli    a10, a10, 2
    movi    a11, g_s3_hci_log
    add     a10, a11, a10
    s32i    a12, a10, 0

    addi    a6, a2, 5               /* acl_pld */
    beqi    a4, 1, .Lacl_cont

    /* Start of L2CAP PDU (PB == 0 or 2): need >= 4B L2CAP header */
    bltui   a5, 4, .Lacl_drop
    l8ui    a7, a6, 0
    l8ui    a8, a6, 1
    slli    a8, a8, 8
    or      a7, a7, a8              /* l2_len */
    l8ui    a8, a6, 2
    l8ui    a9, a6, 3
    slli    a9, a9, 8
    or      a8, a8, a9              /* l2_cid */
    beqz    a7, .Lacl_drop
    movi    a9, 260
    bltu    a9, a7, .Lacl_drop

    movi    a9, g_s3_l2_rx_cid;  s32i a8, a9, 0
    movi    a9, g_s3_l2_rx_need; s32i a7, a9, 0
    addi    a5, a5, -4              /* avail payload */
    bltu    a5, a7, 2f
    mov     a5, a7
2:  movi    a9, g_s3_l2_rx_pos;  s32i a5, a9, 0
    movi    a10, g_s3_l2_rx_buf
    addi    a11, a6, 4
    mov     a12, a5
    call8   _s3_memcpy
    j       .Lacl_chk_full

.Lacl_cont:
    movi    a7, g_s3_l2_rx_need
    l32i    a7, a7, 0
    beqz    a7, .Lhrx_ret
    movi    a8, g_s3_l2_rx_pos
    l32i    a9, a8, 0
    sub     a10, a7, a9             /* remaining */
    bltu    a5, a10, 3f
    mov     a5, a10
3:  add     a10, a9, a5
    s32i    a10, a8, 0
    movi    a10, g_s3_l2_rx_buf
    add     a10, a10, a9
    mov     a11, a6
    mov     a12, a5
    call8   _s3_memcpy

.Lacl_chk_full:
    movi    a7, g_s3_l2_rx_need; l32i a4, a7, 0
    movi    a8, g_s3_l2_rx_pos;  l32i a5, a8, 0
    beqz    a4, .Lhrx_ret
    bltu    a5, a4, .Lhrx_ret

    /* Complete L2CAP PDU ready: consume & dispatch by CID */
    movi    a6, 0
    s32i    a6, a7, 0
    s32i    a6, a8, 0
    movi    a9, g_s3_l2_rx_cid; l32i a6, a9, 0
    beqi    a6, 4, .Ll2_att
    beqi    a6, 6, .Ll2_smp
    beqi    a6, 5, .Ll2_sig
    retw.n

.Lacl_drop:
    movi    a7, g_s3_l2_rx_need; movi a8, 0; s32i a8, a7, 0
    movi    a7, g_s3_l2_rx_pos;              s32i a8, a7, 0
    retw.n

/* L2CAP CID 0x0004: ATT Server (mc_ble_handle_att) */
.Ll2_att:
    movi    a7, g_s3_ble_host
    movi    a8, 0
    s32i    a8, a7, S3_BLE_OFF_RX_LEN

    mov     a10, a7
    movi    a11, g_s3_l2_rx_buf
    mov     a12, a4                 /* req_len */
    movi    a13, g_s3_l2_tx_buf
    movi    a14, 256
    call8   mc_ble_handle_att
    beqz    a10, .Ll2_att_norsp

    /* Refuse a write before acknowledging it if the RX ring is full. */
    movi    a4, g_s3_ble_host
    l32i    a5, a4, S3_BLE_OFF_RX_LEN
    beqz    a5, .Latt_submit
    movi    a6, g_s3_rxq_count
    l32i    a6, a6, 0
    bltui   a6, S3_RXQ_SLOTS, .Latt_submit
    movi    a5, 0
    s32i    a5, a4, S3_BLE_OFF_RX_LEN
    movi    a4, g_s3_l2_tx_buf
    movi    a6, 1                   /* ATT Error Response */
    s8i     a6, a4, 0
    movi    a6, g_s3_l2_rx_buf
    l8ui    a6, a6, 0
    s8i     a6, a4, 1
    movi    a6, 9                   /* NUS RX */
    s8i     a6, a4, 2
    s8i     a5, a4, 3
    movi    a6, 0x11                /* Insufficient Resources */
    s8i     a6, a4, 4
    movi    a10, 5
.Latt_submit:
    mov     a12, a10                /* rsp_len */
    movi    a10, 4                  /* CID = ATT */
    movi    a11, g_s3_l2_tx_buf
    call8   s3_hci_send_l2cap
    j       .Ll2_att_rxchk

.Ll2_att_norsp:
    /* If the peer answered our peripheral Exchange MTU Request (0x03 MTU_RSP or 0x01 ERR for 0x02),
     * end the 2 s tx_has_room wait immediately even if the peer stayed at MTU 23. */
    movi    a8, g_s3_l2_rx_buf
    l8ui    a8, a8, 0
    bnei    a8, 0x03, 1f
    movi    a9, g_s3_mtu_req_sent; movi a10, 2; s32i a10, a9, 0
    j       .Ll2_att_rxchk
1:  /* APP-1: Unauthenticated ATT_OP_WRITE_CMD (0x52) is silently dropped by ATT spec.
     * Trigger SMP_OP_SECURITY_REQ once per connection so GATT-cached phones re-encrypt! */
    movi    a9, 0x52
    bne     a8, a9, .Ll2_att_rxchk
    movi    a8, g_s3_ble_open_mode; l32i a8, a8, 0; bnez a8, .Ll2_att_rxchk
    movi    a8, g_s3_sec_req_sent;  l32i a8, a8, 0; bnez a8, .Ll2_att_rxchk
    movi    a7, g_s3_ble_host
    l8ui    a8, a7, BLE_OFF_AUTH
    bnez    a8, .Ll2_att_rxchk
    movi    a8, 1
    movi    a9, g_s3_sec_req_sent; s32i a8, a9, 0
    movi    a8, 0
    movi    a9, g_s3_sec_req_pend; s32i a8, a9, 0
    movi    a10, 6                  /* CID = SMP */
    movi    a11, .Ls3_sec_req_pdu
    movi    a12, 2
    call8   s3_hci_send_l2cap

.Ll2_att_rxchk:
    /* Once client enables NUS TX notifications (CCCD != 0), GATT discovery is done -> resume TDM! */
    movi    a7, g_s3_ble_host
    l16ui   a8, a7, BLE_OFF_CCCD
    /* RAM-only consent. Never overwrite it before encryption, including
     * during discovery or on a rejected write. Only exact 0x0001 opts in. */
    l8ui    a9, a7, S3_BLE_OFF_NOTIFY_BOND
    beqz    a9, 2f
    movi    a10, g_s3_hci_encrypted
    l32i    a10, a10, 0
    beqz    a10, 2f
    movi    a11, g_s3_ble_host + S3_BLE_OFF_BONDS
    add     a11, a11, a9
    beqi    a8, 1, 3f
    movi    a10, 0
3:  s8i     a10, a11, 0
2:  beqz    a8, 1f
    movi    a8, g_s3_coex_bt_boost_ms
    movi    a9, 0
    s32i    a9, a8, 0
    /* Client subscribed without ever exchanging the MTU: ask for it ourselves (once), so
     * replies longer than 20 bytes are not dropped; tx_has_room holds replies meanwhile. */
    l16ui   a9, a7, BLE_OFF_MTU
    movi    a10, ATT_MTU_DEFAULT
    bltu    a10, a9, 1f
    movi    a9, g_s3_mtu_req_sent
    l32i    a10, a9, 0
    bnez    a10, 1f
    movi    a10, 1
    s32i    a10, a9, 0
    movi    a9, g_s3_ble_now_ms; l32i a10, a9, 0
    movi    a9, g_s3_mtu_req_ms; s32i a10, a9, 0
    movi    a10, 4                  /* CID = ATT */
    movi    a11, .Ls3_mtu_req_pdu
    movi    a12, 3
    call8   s3_hci_send_l2cap
1:  /* If NUS RX characteristic was written, enqueue payload into RX ring */
    l32i    a11, a7, S3_BLE_OFF_RX_LEN
    beqz    a11, .Lhrx_ret
    movi    a8, 0
    s32i    a8, a7, S3_BLE_OFF_RX_LEN
    movi    a8, S3_BLE_OFF_RX_BUF
    add     a10, a7, a8
    call8   _s3_rxq_push
    retw.n

/* L2CAP CID 0x0006: SMP LESC Passkey (mc_ble_handle_smp) */
.Ll2_smp:
    /* Record last SMP RX opcode in g_s3_smp_trace[7:0] */
    movi    a7, g_s3_l2_rx_buf
    l8ui    a8, a7, 0
    movi    a9, g_s3_smp_trace; l32i a10, a9, 0; movi a11, 0xFFFFFF00; and a10, a10, a11; or a10, a10, a8; s32i a10, a9, 0
    /* On PAIRING_REQ (0x01), publish passkey to UI screen (scr_ble_pin) */
    bnei    a8, 0x01, .Ll2_smp_chk_fail
    movi    a7, g_s3_ble_host
    movi    a8, 0
    s8i     a8, a7, S3_BLE_OFF_NOTIFY_BOND
    s16i    a8, a7, BLE_OFF_CCCD
    l32i    a8, a7, BLE_OFF_PASSKEY
    movi    a9, g_ui_ble_pin
    s32i    a8, a9, 0
    movi    a9, g_ui_ble_pin_active
    movi    a8, 1
    s32i    a8, a9, 0
    j       .Ll2_smp_run
.Ll2_smp_chk_fail:
    bnei    a8, 0x05, .Ll2_smp_run
    movi    a9, g_ui_ble_pin_active
    movi    a8, 0
    s32i    a8, a9, 0
.Ll2_smp_run:
    /* PUBLIC_KEY runs an ECDH (plus a key generation if none was pre-computed) inside this
     * VHCI callback, freezing the ROM kernel and the TDM for a whole scalar multiplication.
     * Withdraw Wi-Fi TX first. Keep hardware PTI and the PHY unchanged. */
    movi    a8, g_s3_l2_rx_buf
    l8ui    a8, a8, 0
    bnei    a8, 0x0C, 1f
    movi    a10, 2500
    call8   _s3_hci_arm_llcp_hold
    movi    a8, s3_coex_yield_bt
    beqz    a8, 1f
    callx8  a8
1:  movi    a7, g_s3_ble_host
    l8ui    a5, a7, S3_BLE_OFF_BOND_COUNT
    l8ui    a6, a7, S3_BLE_OFF_SMP_STAGE
    mov     a10, a7
    movi    a8, g_s3_ble_now_ms; l32i a11, a8, 0
    movi    a12, g_s3_l2_rx_buf
    mov     a13, a4
    movi    a14, g_s3_l2_tx_buf
    movi    a15, 256
    call8   mc_ble_handle_smp

    /* Detect bond table change (new slot, in-place LTK update on DHKEY_CHECK, or ID_ADDR) */
    l8ui    a8, a7, S3_BLE_OFF_BOND_COUNT
    bne     a8, a5, 1f
    bnei    a6, 7, 4f               /* SMP_STAGE_ID_ADDR == 7 */
    beqz    a10, 1f                 /* 0-byte reply = valid ID_ADDR stored bond */
4:  bnei    a6, 4, 2f               /* SMP_STAGE_CHECK == 4 */
    l8ui    a8, a7, BLE_OFF_LTK_FRESH
    beqz    a8, 2f
1:  movi    a8, 1
    movi    a9, g_s3_bonds_dirty
    s32i    a8, a9, 0
    /* Fresh pairing, after the new LTK or identity has actually been stored. */
    l8ui    a8, a7, S3_BLE_OFF_LAST_BOND
    bgeui   a8, 4, 2f
    movi    a9, BLE_BOND_STRIDE
    mull    a8, a8, a9
    addi    a8, a8, S3_BOND_OFF_NOTIFY
    s8i     a8, a7, S3_BLE_OFF_NOTIFY_BOND
2:
    /* Record last SMP TX opcode in g_s3_smp_trace[15:8]; clear PIN modal on PAIRING_FAILED */
    movi    a8, 0xFE
    beqz    a10, 3f
    movi    a9, g_s3_l2_tx_buf; l8ui a8, a9, 0
    bnei    a8, 0x05, 3f
    movi    a9, g_ui_ble_pin_active; movi a11, 0; s32i a11, a9, 0
3:  slli    a8, a8, 8
    movi    a9, g_s3_smp_trace; l32i a11, a9, 0; movi a12, 0xFFFF00FF; and a11, a11, a12; or a11, a11, a8; s32i a11, a9, 0
    /* ID_ADDR can complete bonding after an encrypted CCCD write. */
    beqz    a10, .Ll2_att_rxchk
    mov     a12, a10
    movi    a10, 6                  /* CID = SMP */
    movi    a11, g_s3_l2_tx_buf
    call8   s3_hci_send_l2cap
    retw.n

/* L2CAP CID 0x0005: LE Signaling (accept Connection Parameter Update Req 0x12) */
.Ll2_sig:
    bltui   a4, 4, .Lhrx_ret
    movi    a7, g_s3_l2_rx_buf
    l8ui    a8, a7, 0
    movi    a9, 0x12
    bne     a8, a9, .Lhrx_ret
    l8ui    a9, a7, 1               /* identifier */
    movi    a8, g_s3_l2_tx_buf
    movi    a7, 0x13; s8i a7, a8, 0 /* Conn Param Update Rsp */
    s8i     a9, a8, 1               /* identifier */
    movi    a7, 2;    s8i a7, a8, 2 /* len = 2 */
    movi    a7, 0;    s8i a7, a8, 3
    s8i     a7, a8, 4               /* result = 0 (Accepted) */
    s8i     a7, a8, 5
    movi    a10, 5
    movi    a11, g_s3_l2_tx_buf
    movi    a12, 6
    call8   s3_hci_send_l2cap
.Lhrx_ret:
    retw.n
    .size s3_hci_on_rx_from_ctrl, .-s3_hci_on_rx_from_ctrl

/* ============================================================================
 * Public HAL BLE API (ARM sd_ble_* parity)
 * ============================================================================ */
    .section .text.hal_ble_api, "ax", @progbits
    .align 4
    .literal_position

/* _s3_txq_drain(): emit queued NUS TX frames as ATT Notifications if credits & CCCD allow */
_s3_txq_drain:
    entry   sp, 32

.Ltxd_loop:
    /* Re-validate link, auth, CCCD & ATT Prepare Write on EVERY iteration:
     * s3_ble_ctrl_poll() below can process a disconnect, CCCD=0, or Prepare Write. */
    movi    a4, g_s3_hci_conn_valid; l32i a4, a4, 0
    beqz    a4, .Ltxd_done
    movi    a4, g_s3_ble_host
    l8ui    a5, a4, BLE_OFF_AUTH
    beqz    a5, .Ltxd_done
    l16ui   a5, a4, BLE_OFF_CCCD
    bbci    a5, 0, .Ltxd_done
    /* Pause NUS TX drain while an ATT Prepare Write sequence is staged */
    l32i    a5, a4, S3_BLE_OFF_PREP_LEN
    bnez    a5, .Ltxd_done

    call8   _s3_ctl_flush
    movi    a4, g_s3_ctlq_count; l32i a5, a4, 0
    bnez    a5, .Ltxd_done              /* queued ATT/SMP control PDUs go out first */
    movi    a4, g_s3_txq_count; l32i a5, a4, 0
    beqz    a5, .Ltxd_done
    movi    a6, g_s3_txq_tail; l32i a7, a6, 0
    slli    a8, a7, 8
    movi    a9, g_s3_txq_buf
    add     a8, a9, a8              /* slot ptr */
    l16ui   a12, a8, 0              /* frame len */

    /* Require enough HCI ACL TX credits for ALL fragments of this ATT Notify:
     * total L2CAP bytes = frame_len + 3 (ATT Notify hdr) + 4 (L2CAP hdr) = frame_len + 7;
     * frags = ceil((frame_len + 7) / 27) + 4 credits reserved for SMP/ATT control replies! */
    addi    a9, a12, 7
    movi    a10, 4                  /* +4 headroom reserved for SMP/ATT control replies */
    movi    a11, 0
1:  addi    a10, a10, 1
    addi    a9, a9, -27
    blt     a11, a9, 1b
    movi    a11, 12
    bgeu    a11, a10, 2f
    mov     a10, a11
2:  movi    a9, g_s3_hci_tx_credits; l32i a9, a9, 0
    bltu    a9, a10, .Ltxd_done

    /* Peek tail first: build ATT Handle Value Notification (0x1B) into g_s3_l2_tx_buf
     * and ONLY advance g_s3_txq_tail & decrement g_s3_txq_count AFTER mc_ble_build_notify()
     * succeeds (> 0) so queued NUS frames are never dropped! */
    movi    a10, g_s3_ble_host
    addi    a11, a8, 4              /* frame payload */
    movi    a13, g_s3_l2_tx_buf
    movi    a14, 256
    call8   mc_ble_build_notify
    beqz    a10, .Ltxd_done

    /* Commit dequeue after successful notify build (a4..a7 preserved across call8) */
    addi    a7, a7, 1
    extui   a7, a7, 0, 5            /* & 31 (S3_TXQ_SLOTS - 1) */
    s32i    a7, a6, 0
    addi    a5, a5, -1
    s32i    a5, a4, 0

    mov     a12, a10
    movi    a10, 4                  /* CID = ATT */
    movi    a11, g_s3_l2_tx_buf
    call8   _s3_l2cap_tx            /* credits were checked above */
    call8   s3_ble_ctrl_poll
    j       .Ltxd_loop

.Ltxd_done:
    retw.n

/* Decode 10ms-unit LE supervision timeout (valid 100ms..32000ms) into g_s3_supervision_ms */
    .align 4
_s3_supervision:
    entry   sp, 16
    l8ui    a4, a2, 0
    l8ui    a5, a2, 1
    slli    a5, a5, 8
    or      a4, a4, a5
    movi    a5, 10
    movi    a6, 3200
    bltu    a4, a5, .Lsv_invalid
    bltu    a6, a4, .Lsv_invalid
    mull    a4, a4, a5
    j       .Lsv_save
.Lsv_invalid:
    movi    a4, 0
.Lsv_save:
    movi    a5, g_s3_supervision_ms
    s32i    a4, a5, 0
    retw.n

/* Decode 1.25ms-unit LE connection interval (valid 6..3200 -> 7..4000ms) into g_s3_conn_intv_ms */
    .align 4
_s3_conn_intv:
    entry   sp, 16
    l8ui    a4, a2, 0
    l8ui    a5, a2, 1
    slli    a5, a5, 8
    or      a4, a4, a5
    movi    a5, 6
    movi    a6, 3200
    bltu    a4, a5, .Lci_invalid
    bltu    a6, a4, .Lci_invalid
    addx4   a4, a4, a4              /* val * 5 */
    srli    a4, a4, 2               /* / 4 = ms */
    j       .Lci_save
.Lci_invalid:
    movi    a4, 0
.Lci_save:
    movi    a5, g_s3_tdm_cadence
    movi    a6, 0
    s32i    a6, a5, 0
    movi    a5, g_s3_conn_intv_ms
    s32i    a4, a5, 0
    retw.n

/* Atomically clear g_s3_coex_llcp_hold_ms under nesting-safe IRQ mask */
    .align 4
_s3_hci_clear_llcp_hold:
    entry   sp, 32
    movi    a8, s3_osi_int_disable
    beqz    a8, 1f
    callx8  a8
1:  movi    a5, g_s3_coex_llcp_hold_ms
    movi    a6, 0
    s32i    a6, a5, 0
    movi    a8, s3_osi_int_restore
    beqz    a8, 2f
    callx8  a8
2:  retw.n

/* Atomically arm g_s3_coex_llcp_hold_ms (a2 = min_dur_ms, scaled by 8*conn_intv_ms <= 2500ms) */
    .align 4
_s3_hci_arm_llcp_hold:
    entry   sp, 32
    mov     a6, a2                  /* min_dur_ms (survives callx8) */
    movi    a4, g_s3_conn_intv_ms
    l32i    a5, a4, 0
    slli    a5, a5, 3               /* 8 * conn_intv_ms */
    bltu    a5, a6, 1f
    mov     a6, a5
1:  movi    a5, 2500
    bgeu    a5, a6, 2f
    mov     a6, a5
2:  movi    a8, s3_osi_int_disable
    beqz    a8, 3f
    callx8  a8
3:  movi    a8, hal_millis
    beqz    a8, 4f
    callx8  a8
    j       5f
4:  movi    a4, g_s3_ble_now_ms
    l32i    a10, a4, 0
5:  add     a4, a10, a6
    bnez    a4, 6f
    movi    a4, 1
6:  movi    a5, g_s3_coex_llcp_hold_ms
    l32i    a8, a5, 0
    beqz    a8, 7f
    sub     a9, a8, a4
    bgez    a9, 8f
7:  s32i    a4, a5, 0
8:  movi    a5, g_s3_coex_llcp_holds
    l32i    a8, a5, 0
    addi    a8, a8, 1
    s32i    a8, a5, 0
    movi    a8, s3_osi_int_restore
    beqz    a8, 9f
    callx8  a8
9:  retw.n

/* Try once to start advertising and return controller status.
 * On failure schedule exponential backoff (50/100/200/400/800ms -> 30s cooldown)
 * in hal_ble_poll. a2 = next delay in ms, or S3_ADV_ARM for calls outside poll. */
    .align 4
    .type _s3_try_adv, @function
_s3_try_adv:
    entry   sp, 32
    movi    a4, g_s3_adv_restart_pend
    movi    a5, 0
    s32i    a5, a4, 0
    movi    a10, .Ls3_adv_data
    movi    a11, S3_ADV_DATA_LEN
    movi    a12, g_s3_srsp_buf
    movi    a13, g_s3_srsp_len
    l32i    a13, a13, 0
    call8   s3_ble_ctrl_start_adv
    movi    a4, g_s3_ble_last_adv_rc
    s32i    a10, a4, 0
    beqz    a10, .Ladv_ret
    movi    a4, g_s3_hci_conn_valid
    l32i    a4, a4, 0
    bnez    a4, .Ladv_ret
    movi    a4, S3_ADV_LAST_MS
    bltu    a4, a2, .Ladv_slow
    beqi    a2, S3_ADV_ARM, .Ladv_queue
    movi    a4, g_s3_ble_now_ms
    l32i    a5, a4, 0
    add     a5, a5, a2
    movi    a4, g_s3_adv_restart_at
    s32i    a5, a4, 0
.Ladv_queue:
    movi    a4, g_s3_adv_restart_pend
    s32i    a2, a4, 0
    j       .Ladv_ret
.Ladv_slow:
    movi    a4, g_s3_ble_now_ms
    l32i    a5, a4, 0
    movi    a6, S3_ADV_SLOW_MS
    add     a5, a5, a6
    movi    a4, g_s3_adv_restart_at
    s32i    a5, a4, 0
    movi    a5, S3_ADV_COOLDOWN
    movi    a4, g_s3_adv_restart_pend
    s32i    a5, a4, 0
.Ladv_ret:
    mov     a2, a10
    retw.n
    .size _s3_try_adv, .-_s3_try_adv

/* Pre-compute the LESC P-256 key pair while BLE is idle (no-op in open mode or if ready). */
    .align 4
    .type _s3_precompute_key, @function
_s3_precompute_key:
    entry   sp, 32
    movi    a4, g_s3_ble_open_mode
    l32i    a4, a4, 0
    bnez    a4, 9f
    movi    a4, g_s3_hci_conn_valid
    l32i    a4, a4, 0
    bnez    a4, 9f
    movi    a8, mc_ble_smp_key_ready
    beqz    a8, 9f
    callx8  a8
    bnez    a10, 9f
    movi    a8, mc_ble_smp_precompute
    beqz    a8, 9f
    movi    a10, g_s3_ble_host
    callx8  a8
9:  retw.n
    .size _s3_precompute_key, .-_s3_precompute_key

/* u32 _s3_et_stuck(void) -> 1 if any used EM Exchange Table slot is STARTED (1) or
 * UNDER_PROCESS (2). READY (0) is a normally programmed future event and is ignored. */
    .pushsection .text._s3_et_stuck, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_et_stuck, @function
_s3_et_stuck:
    entry   sp, 16
    movi    a2, 0
    movi    a4, g_s3_em_et
    beqz    a4, 9f
    movi    a5, 16
1:  memw
    l32i    a6, a4, 0
    l32i    a7, a4, 4
    l32i    a8, a4, 8
    l32i    a9, a4, 12
    or      a7, a7, a8
    or      a7, a7, a9
    or      a7, a7, a6
    beqz    a7, 2f                  /* virgin slot */
    extui   a6, a6, 3, 3
    beqz    a6, 2f                  /* READY */
    bgeui   a6, 3, 2f               /* terminated / skipped */
    movi    a2, 1
    j       9f
2:  addi    a4, a4, 16
    addi    a5, a5, -1
    bnez    a5, 1b
9:  retw.n
    .size _s3_et_stuck, .-_s3_et_stuck
    .popsection

/* u32 _s3_wedge_check(u32 now_ms=a2) -> 1 when a link/advertising event has been stuck in
 * STARTED/UNDER_PROCESS with g_xt_irq_rwble frozen for max(500ms, 2 * interval) <= 3000ms.
 * Register map: a2=now, a3=irq, a4/a5 scratch addresses, a6=threshold. */
    .align 4
    .type _s3_wedge_check, @function
_s3_wedge_check:
    entry   sp, 32
    movi    a4, g_s3_hci_conn_valid
    l32i    a4, a4, 0
    bnez    a4, 1f
    movi    a4, g_s3_ble_adv_active
    l32i    a4, a4, 0
    beqz    a4, .Lwdg_reset
1:  movi    a4, g_xt_irq_rwble
    beqz    a4, .Lwdg_reset
    l32i    a3, a4, 0
    call8   _s3_et_stuck
    beqz    a10, .Lwdg_reset
    movi    a4, g_s3_wedge_irq
    l32i    a5, a4, 0
    bne     a3, a5, .Lwdg_reset
    movi    a4, g_s3_wedge_ms
    l32i    a5, a4, 0
    bnez    a5, 2f
    mov     a5, a2
    bnez    a5, 3f
    movi    a5, 1
3:  s32i    a5, a4, 0
    movi    a2, 0
    retw.n
2:  movi    a6, g_s3_conn_intv_ms
    l32i    a6, a6, 0
    slli    a6, a6, 1
    movi    a7, 500
    bgeu    a6, a7, 4f
    mov     a6, a7
4:  movi    a7, 3000
    bgeu    a7, a6, 5f
    mov     a6, a7
5:  sub     a7, a2, a5
    bltu    a7, a6, .Lwdg_no
    /* Rate-limit self-restarts to at most once per 10 s so a persistent fault cannot
     * trap hal_ble_poll callers (_usb_jtag_put / sx1262_cad) in a restart loop. */
    movi    a6, g_s3_wedge_last_ms
    l32i    a7, a6, 0
    beqz    a7, 7f
    sub     a8, a2, a7
    movi    a9, 10000
    bltu    a8, a9, .Lwdg_no
7:  mov     a7, a2
    bnez    a7, 8f
    movi    a7, 1
8:  s32i    a7, a6, 0
    movi    a5, 0
    s32i    a5, a4, 0
    movi    a2, 1
    retw.n
.Lwdg_reset:
    movi    a4, g_xt_irq_rwble
    movi    a5, 0
    beqz    a4, 6f
    l32i    a5, a4, 0
6:  movi    a4, g_s3_wedge_irq
    s32i    a5, a4, 0
    movi    a4, g_s3_wedge_ms
    movi    a5, 0
    s32i    a5, a4, 0
.Lwdg_no:
    movi    a2, 0
    retw.n
    .size _s3_wedge_check, .-_s3_wedge_check

/* Restart the wedged ROM controller and the host with the same name, PIN, OTA mode and
 * bonds (a pending bond flush stays pending). Counted in g_s3_ble_wedge_cnt. */
    .align 4
    .type _s3_ble_self_restart, @function
_s3_ble_self_restart:
    /* Register map: a2=bonds_len, a3=dirty, a4=pin, a5=name, a6=is_ota */
    entry   sp, 48
    movi    a4, g_s3_ble_wedge_cnt
    l32i    a5, a4, 0
    addi    a5, a5, 1
    s32i    a5, a4, 0
    addi    a10, sp, 0              /* &bonds_ptr */
    addi    a11, sp, 4              /* &dirty */
    call8   hal_s3_ble_snapshot_bonds
    mov     a2, a10
    l32i    a3, sp, 4
    movi    a4, g_s3_ble_host
    l32i    a4, a4, BLE_OFF_PASSKEY
    movi    a5, g_s3_ble_name_ptr
    l32i    a5, a5, 0
    movi    a6, g_s3_ble_is_ota
    l32i    a6, a6, 0
    call8   hal_ble_stop
    mov     a10, a5
    mov     a11, a4
    movi    a12, g_s3_bonds_export
    mov     a13, a2
    mov     a14, a6
    call8   hal_ble_start
    beqz    a3, 1f
    movi    a4, g_s3_bonds_dirty
    movi    a5, 1
    s32i    a5, a4, 0
1:  retw.n
    .size _s3_ble_self_restart, .-_s3_ble_self_restart

/* void hal_s3_ble_flash_quiet(void)
 * Call before every flash erase/write. Flash runs with all interrupts masked (rsil 15):
 * a CONNECT_IND taken while it erases cannot be served (no ISR, no kernel) and fails with
 * 0x3E. While not connected, stop advertising and keep it off until 300ms after the last
 * flash operation (hal_ble_poll restarts it). No-op while connected or stopped. */
    .align 4
    .globl hal_s3_ble_flash_quiet
    .type hal_s3_ble_flash_quiet, @function
hal_s3_ble_flash_quiet:
    entry   sp, 32
    movi    a4, g_s3_ble_running
    l32i    a4, a4, 0
    beqz    a4, 9f
    movi    a4, g_s3_hci_conn_valid
    l32i    a4, a4, 0
    bnez    a4, 9f
    movi    a8, hal_millis
    beqz    a8, 1f
    callx8  a8
    mov     a5, a10
    j       2f
1:  movi    a4, g_s3_ble_now_ms
    l32i    a5, a4, 0
2:  movi    a4, 300
    add     a5, a5, a4
    bnez    a5, 3f
    movi    a5, 1
3:  movi    a4, g_s3_adv_quiet_until
    s32i    a5, a4, 0
    movi    a4, g_s3_ble_adv_active
    l32i    a4, a4, 0
    beqz    a4, 4f
    call8   s3_ble_ctrl_stop_adv
    call8   s3_ble_ctrl_poll        /* drain the asynchronous ROM adv stop */
    call8   s3_ble_ctrl_poll
    movi    a4, g_s3_hci_conn_valid
    l32i    a4, a4, 0
    bnez    a4, 9f                  /* a connection slipped in before the stop */
    j       5f
4:  movi    a4, g_s3_adv_restart_pend
    l32i    a4, a4, 0
    beqz    a4, 9f                  /* advertising is intentionally off */
    movi    a4, g_s3_adv_restart_at
    l32i    a6, a4, 0
    sub     a6, a6, a5
    bgez    a6, 6f                  /* already scheduled later */
5:  movi    a4, g_s3_adv_restart_at
    s32i    a5, a4, 0
6:  movi    a4, g_s3_adv_restart_pend
    movi    a6, 1
    s32i    a6, a4, 0
9:  retw.n
    .size hal_s3_ble_flash_quiet, .-hal_s3_ble_flash_quiet

/* u32 hal_ble_start(const char *node_name=a2, u32 pin=a3,
 *                   const u8 *bonds=a4, u32 bonds_len=a5, u32 is_ota=a6) -> 1=ok, 0=err */
    .align 4
    .globl hal_ble_start
    .type hal_ble_start, @function
hal_ble_start:
    entry   sp, 64
    /* QEMU guard: never touch ESP32-S3 Mask ROM / BT MMIO under QEMU */
    movi    a7, g_esp_sim_flash_ptr
    beqz    a7, 1f
    l32i    a7, a7, 0
    bnez    a7, .Lhbs_fail
1:
    s32i    a2, sp, 0               /* node_name */
    s32i    a3, sp, 4               /* pin */
    s32i    a4, sp, 8               /* bonds */
    s32i    a5, sp, 12              /* bonds_len */
    s32i    a6, sp, 16              /* is_ota */
    movi    a7, g_s3_ble_name_ptr;  s32i a2, a7, 0   /* kept for wedge self-recovery */
    movi    a7, g_s3_ble_is_ota;    s32i a6, a7, 0

    /* If already running, just refresh PIN + name + adv without rebooting controller */
    movi    a7, g_s3_ble_running
    l32i    a7, a7, 0
    bnez    a7, .Lhbs_already

    /* Reset HCI & ring state */
    movi    a7, 0
    movi    a8, g_s3_hci_conn_valid;  s32i a7, a8, 0
    movi    a8, g_s3_supervision_ms;  s32i a7, a8, 0
    movi    a8, g_s3_conn_intv_ms;    s32i a7, a8, 0
    movi    a8, g_s3_ble_in_poll;     s32i a7, a8, 0
    movi    a8, g_s3_hci_encrypted;   s32i a7, a8, 0
    movi    a8, g_s3_adv_restart_pend; s32i a7, a8, 0
    movi    a8, g_s3_adv_restart_at;   s32i a7, a8, 0
    movi    a8, g_s3_sec_req_pend;     s32i a7, a8, 0
    movi    a8, g_s3_sec_req_sent;     s32i a7, a8, 0
    movi    a8, g_s3_bonds_dirty;      s32i a7, a8, 0
    movi    a8, g_s3_l2_rx_need;      s32i a7, a8, 0
    movi    a8, g_s3_l2_rx_pos;       s32i a7, a8, 0
    movi    a8, g_s3_rxq_head;        s32i a7, a8, 0
    movi    a8, g_s3_rxq_tail;        s32i a7, a8, 0
    movi    a8, g_s3_rxq_count;       s32i a7, a8, 0
    movi    a8, g_s3_txq_head;        s32i a7, a8, 0
    movi    a8, g_s3_txq_tail;        s32i a7, a8, 0
    movi    a8, g_s3_txq_count;       s32i a7, a8, 0
    movi    a8, g_s3_hci_rx_cnt;      s32i a7, a8, 0
    movi    a8, g_s3_hci_last_evt;    s32i a7, a8, 0
    movi    a8, g_s3_last_disc_reason; s32i a7, a8, 0
    movi    a8, g_s3_hci_log_idx;     s32i a7, a8, 0
    movi    a8, g_s3_rf_track_ms;     s32i a7, a8, 0
    movi    a8, g_s3_rf_prev_irq;     s32i a7, a8, 0
    movi    a8, g_ui_ble_pin;         s32i a7, a8, 0
    movi    a8, g_ui_ble_pin_active;  s32i a7, a8, 0
    movi    a8, g_s3_cpu_req_at;      s32i a7, a8, 0
    movi    a8, g_s3_cpu_req_sent;    s32i a7, a8, 0
    movi    a8, g_s3_mtu_req_sent;    s32i a7, a8, 0
    movi    a8, g_s3_ctlq_head;       s32i a7, a8, 0
    movi    a8, g_s3_ctlq_tail;       s32i a7, a8, 0
    movi    a8, g_s3_ctlq_count;      s32i a7, a8, 0
    movi    a8, g_s3_adv_quiet_until; s32i a7, a8, 0
    movi    a8, g_s3_wedge_ms;        s32i a7, a8, 0
    movi    a8, g_s3_wedge_irq;       s32i a7, a8, 0
    movi    a7, 0xFFFF
    movi    a8, g_s3_hci_conn_handle; s32i a7, a8, 0
    movi    a7, 12
    movi    a8, g_s3_hci_tx_credits;  s32i a7, a8, 0

    /* 1. Start ESP32-S3 Mask ROM BLE 5.0 Link Layer */
    call8   s3_ble_ctrl_start
    bnez    a10, .Lhbs_fail

    /* 2. Init pure-ASM ATT/SMP BleHost with our Public BD_ADDR & PIN */
    movi    a10, g_s3_ble_host
    movi    a11, g_s3_ble_bdaddr
    l32i    a12, sp, 4              /* pin */
    call8   mc_ble_init
    /* We advertise with Public BD_ADDR (type 0), so match local_addr_type = 0 */
    movi    a7, g_s3_ble_host
    movi    a8, 0
    s8i     a8, a7, BLE_OFF_LOCAL_TYPE

    /* Seed BleHost PRNG from hardware TRNG */
    call8   s3_osi_rand
    bnez    a10, 2f
    movi    a10, 0xA5A55A5A
2:  s32i    a10, a7, S3_BLE_OFF_PRNG

    /* 3. Import persisted MCRS bonds (50B/slot: +0 addr7, +7 irk16, +23 ltk16) */
    l32i    a4, sp, 8               /* bonds */
    l32i    a5, sp, 12              /* bonds_len */
    beqz    a4, .Lhbs_cfg
.Lhbs_imp:
    movi    a9, S3_BOND_MCRS_LEN
    bltu    a5, a9, .Lhbs_cfg
    l8ui    a11, a4, 0
    extui   a11, a11, 0, 1          /* addr_type */
    movi    a10, g_s3_ble_host
    addi    a12, a4, 1              /* addr6 */
    addi    a13, a4, 23             /* ltk16 */
    addi    a14, a4, 7              /* irk16 */
    call8   mc_ble_bond_store
    addi    a4, a4, S3_BOND_MCRS_LEN
    addi    a5, a5, -S3_BOND_MCRS_LEN
    j       .Lhbs_imp

.Lhbs_already:
    /* Update PIN on existing host */
    l32i    a10, sp, 4
    call8   hal_ble_set_pin

.Lhbs_cfg:
    /* Set open_mode = 1 when pin == 0 */
    l32i    a7, sp, 4
    movi    a8, 0
    bnez    a7, 3f
    movi    a8, 1
3:  movi    a9, g_s3_ble_open_mode
    s32i    a8, a9, 0

    /* 3b. Pre-compute the LESC P-256 key pair now (not advertising yet), so a pairing only
     * runs the ECDH inside the VHCI callback. No-op in open mode or if a pair is ready. */
    call8   _s3_precompute_key

    /* 4. Build SCAN_RSP name and start 2.4 GHz BLE advertising */
    l32i    a10, sp, 0              /* node_name */
    l32i    a11, sp, 16             /* is_ota */
    call8   _s3_build_srsp_name

    movi    a7, g_s3_hci_conn_valid
    l32i    a7, a7, 0
    bnez    a7, .Lhbs_ok            /* connected: new name applies on next disconnect */

    movi    a10, S3_ADV_ARM
    call8   _s3_try_adv
    bnez    a10, .Lhbs_fail

.Lhbs_ok:
    movi    a2, 1
    retw.n
.Lhbs_fail:
    movi    a2, 0
    retw.n
    .size hal_ble_start, .-hal_ble_start

/* void hal_ble_stop(void) */
    .align 4
    .globl hal_ble_stop
    .type hal_ble_stop, @function
hal_ble_stop:
    entry   sp, 32
    movi    a4, g_s3_ble_running
    l32i    a5, a4, 0
    beqz    a5, .Lhbsp_done

    /* APP-2: If connected, flush pending replies (~20ms), send HCI_Disconnect (0x0406),
     * then pump up to 150ms (breaking early once conn_valid==0) so LL_TERMINATE_IND
     * actually transmits OTA before stopping RWBLE hardware! */
    movi    a4, g_s3_hci_conn_valid
    l32i    a5, a4, 0
    beqz    a5, .Lhbsp_ctrl

    call8   _s3_txq_drain
    movi    a6, 4                   /* 4 x 5ms = ~20ms TX flush */
.Lhbsp_flush:
    call8   s3_ble_ctrl_poll
    movi    a4, g_s3_hci_conn_valid; l32i a5, a4, 0
    beqz    a5, .Lhbsp_ctrl
    movi    a8, hal_delay_ms
    beqz    a8, 2f
    movi    a10, 5
    callx8  a8
2:  addi    a6, a6, -1
    bnez    a6, .Lhbsp_flush

    /* Send HCI_Disconnect (0x0406, reason = 0x13 Remote User Terminated) */
    movi    a6, g_s3_hci_conn_handle; l32i a6, a6, 0
    movi    a7, g_s3_hci_pkt_buf
    movi    a8, 0x01; s8i a8, a7, 0
    movi    a8, 0x06; s8i a8, a7, 1
    movi    a8, 0x04; s8i a8, a7, 2
    movi    a8, 3;    s8i a8, a7, 3
    s8i     a6, a7, 4
    srli    a8, a6, 8; s8i a8, a7, 5
    movi    a8, 0x13; s8i a8, a7, 6
    mov     a10, a7
    movi    a11, 7
    call8   s3_ble_ctrl_send_hci

    movi    a6, 30                  /* up to 30 x 5ms = 150ms for LL_TERMINATE_IND */
.Lhbsp_discw:
    call8   s3_ble_ctrl_poll
    movi    a4, g_s3_hci_conn_valid; l32i a5, a4, 0
    beqz    a5, .Lhbsp_ctrl
    movi    a8, hal_delay_ms
    beqz    a8, 3f
    movi    a10, 5
    callx8  a8
3:  addi    a6, a6, -1
    bnez    a6, .Lhbsp_discw

.Lhbsp_ctrl:
    call8   s3_ble_ctrl_stop_adv
    call8   s3_ble_ctrl_stop
    movi    a4, 0
    movi    a5, g_s3_hci_conn_valid;   s32i a4, a5, 0
    movi    a5, g_s3_supervision_ms;   s32i a4, a5, 0
    movi    a5, g_s3_conn_intv_ms;     s32i a4, a5, 0
    movi    a5, g_s3_ble_in_poll;      s32i a4, a5, 0
    movi    a5, g_s3_rf_prev_irq;      s32i a4, a5, 0
    movi    a5, g_s3_hci_encrypted;    s32i a4, a5, 0
    movi    a5, g_s3_adv_restart_pend; s32i a4, a5, 0
    movi    a5, g_s3_sec_req_pend;     s32i a4, a5, 0
    movi    a5, g_s3_sec_req_sent;     s32i a4, a5, 0
    movi    a5, g_s3_rxq_head;         s32i a4, a5, 0
    movi    a5, g_s3_rxq_tail;         s32i a4, a5, 0
    movi    a5, g_s3_rxq_count;        s32i a4, a5, 0
    movi    a5, g_s3_txq_head;         s32i a4, a5, 0
    movi    a5, g_s3_txq_tail;         s32i a4, a5, 0
    movi    a5, g_s3_txq_count;        s32i a4, a5, 0
    movi    a5, g_s3_ctlq_head;        s32i a4, a5, 0
    movi    a5, g_s3_ctlq_tail;        s32i a4, a5, 0
    movi    a5, g_s3_ctlq_count;       s32i a4, a5, 0
    movi    a5, g_s3_cpu_req_at;       s32i a4, a5, 0
    movi    a5, g_s3_adv_quiet_until;  s32i a4, a5, 0
    movi    a5, g_s3_wedge_ms;         s32i a4, a5, 0
    call8   _s3_hci_clear_llcp_hold
.Lhbsp_done:
    retw.n
    .size hal_ble_stop, .-hal_ble_stop

/* void hal_ble_poll(u32 now_ms=a2) */
    .align 4
    .globl hal_ble_poll
    .type hal_ble_poll, @function
hal_ble_poll:
    entry   sp, 32
    movi    a4, g_s3_ble_running
    l32i    a4, a4, 0
    beqz    a4, .Lhbp_ret
    movi    a4, g_s3_ble_in_poll
    l32i    a5, a4, 0
    bnez    a5, .Lhbp_ret
    movi    a5, 1
    s32i    a5, a4, 0

    movi    a4, g_s3_ble_now_ms
    s32i    a2, a4, 0

    /* 1. Pump Mask ROM RWIP scheduler FIRST (processes IRQs, RX ACL, HCI events, TDM) */
    call8   s3_ble_ctrl_poll

    /* 1a. RWBLE wedge: an EM_ET slot stuck in STARTED/UNDER_PROCESS with no RWBLE IRQ for
     * max(500ms, 2 intervals) means the baseband will never finish that event. Restart the
     * controller right here (bonds, PIN and name kept) instead of letting the phone hit its
     * supervision timeout and waiting for the 8s app watchdog. */
    mov     a10, a2
    call8   _s3_wedge_check
    bnez    a10, .Lhbp_wedge
    call8   _s3_ctl_flush

    /* 1b. Periodic thermal VCO cap tracking (post-poll, synchronized to completed BLE events):
     *   - While advertising: every 15s when idle in Phase 1.
     *   - While connected:   every 60s when idle in Phase 1 with no active LLCP hold,
     *     GATT boost, pending scheduler work, or queued NUS TX, AND immediately AFTER an
     *     RWBLE activity followed by an idle ET. The final RFPLL busy
     *     test must still succeed after pausing automatic tuning. */
    movi    a4, g_s3_rf_track_ms
    l32i    a5, a4, 0
    bnez    a5, 10f
    s32i    a2, a4, 0
    j       .Lrft_sync_irq
10: sub     a6, a2, a5
    movi    a7, g_s3_hci_conn_valid
    l32i    a7, a7, 0
    bnez    a7, .Lrft_conn
    movi    a7, 15000
    bltu    a6, a7, .Lrft_sync_irq
    movi    a7, g_s3_ble_adv_active
    l32i    a7, a7, 0
    beqz    a7, .Lrft_sync_irq
    j       .Lrft_common
.Lrft_conn:
    movi    a7, 60000
    bltu    a6, a7, .Lrft_sync_irq
    movi    a7, g_s3_coex_llcp_hold_ms
    l32i    a7, a7, 0
    bnez    a7, .Lrft_sync_irq
    movi    a7, g_s3_coex_bt_boost_ms
    l32i    a7, a7, 0
    bnez    a7, .Lrft_sync_irq
    movi    a7, g_s3_txq_count
    l32i    a7, a7, 0
    bnez    a7, .Lrft_sync_irq
.Lrft_common:
    movi    a7, g_s3_ble_sched_pend
    l32i    a7, a7, 0
    bnez    a7, .Lrft_sync_irq
    movi    a7, g_s3_coex_phase
    beqz    a7, .Lrft_sync_irq
    l32i    a7, a7, 0
    beqz    a7, .Lrft_sync_irq
    movi    a8, _s3_et_is_active
    beqz    a8, 12f
    callx8  a8
    bnez    a10, 11f                /* ET/RFPLL busy: preserve prev_irq until event completes */
12: movi    a7, g_s3_hci_conn_valid
    l32i    a7, a7, 0
    beqz    a7, 13f
    movi    a7, g_xt_irq_rwble
    beqz    a7, 13f                 /* QEMU stub without live g_xt_irq_rwble */
    l32i    a6, a7, 0
    beqz    a6, 13f                 /* no live RWBLE IRQ counter */
    movi    a7, g_s3_rf_prev_irq
    l32i    a5, a7, 0
    beq     a6, a5, 11f             /* mid-interval: wait for next completed connection event */
    s32i    a6, a7, 0
13: movi    a8, s3_bt_track_rfpll
    beqz    a8, 11f
    s32i    a2, a4, 0
    callx8  a8
    /* s3_bt_track_rfpll() retunes RFPLL via I2C to 2437 MHz (CH 6); re-arm
     * Wi-Fi channel restore so Phase 0 immediately re-locks g_s3_wifi_ch. */
    movi    a7, g_s3_wifi_up
    beqz    a7, 11f
    l32i    a7, a7, 0
    beqz    a7, 11f
    movi    a7, g_s3_wifi_ch_pend
    beqz    a7, 11f
    movi    a6, 1
    s32i    a6, a7, 0
    j       11f
.Lrft_sync_irq:
    movi    a7, g_xt_irq_rwble
    beqz    a7, 11f
    l32i    a6, a7, 0
    movi    a7, g_s3_rf_prev_irq
    s32i    a6, a7, 0
11:

    /* 2. RC-2 + APP-3: Deferred grace delay (40ms after disconnect/fail so rsil 15
     * flash saves complete before adv starts), then exponential backoff
     * (50/100/200/400/800ms -> 30s idle cooldown) if start_adv returns error. */
    movi    a4, g_s3_adv_restart_pend
    l32i    a5, a4, 0
    beqz    a5, .Ladv_done
    movi    a6, g_s3_hci_conn_valid
    l32i    a6, a6, 0
    beqz    a6, .Ladv_chk
    movi    a6, 0
    s32i    a6, a4, 0
    j       .Ladv_done
.Ladv_chk:
    movi    a10, S3_ADV_FIRST_MS
    movi    a6, g_s3_adv_restart_at
    bnei    a5, S3_ADV_ARM, .Ladv_wait
    /* Startup or rename: no reliable clock until the next poll. */
    add     a7, a2, a10
    s32i    a7, a6, 0
    s32i    a10, a4, 0
    j       .Ladv_done
.Ladv_wait:
    l32i    a7, a6, 0
    sub     a7, a2, a7              /* signed delta: tolerate u32 wrap */
    bltz    a7, .Ladv_done
    beqi    a5, 1, .Ladv_run        /* post-disconnect/fail grace expired -> next retry 50ms */
    slli    a10, a5, 1              /* exponential backoff 50->100->200->400->800->1600 */
    bnei    a5, S3_ADV_COOLDOWN, .Ladv_run
    movi    a10, S3_ADV_SLOW_MS
.Ladv_run:
    mov     a3, a10                 /* backoff delay survives the key generation */
    call8   _s3_precompute_key      /* adv is off: a long P-256 here cannot cost a 0x3E */
    mov     a10, a3
    call8   _s3_try_adv
.Ladv_done:
    /* 2b. APP-1: Send pending SMP_OP_SECURITY_REQ on bonded reconnect */
    movi    a4, g_s3_sec_req_pend
    l32i    a5, a4, 0
    beqz    a5, 2f
    movi    a6, 0
    s32i    a6, a4, 0
    movi    a5, g_s3_hci_conn_valid; l32i a5, a5, 0; beqz a5, 2f
    movi    a5, g_s3_ble_open_mode;  l32i a5, a5, 0; bnez a5, 2f
    movi    a5, g_s3_sec_req_sent;   l32i a5, a5, 0; bnez a5, 2f
    movi    a5, g_s3_ble_host;       l8ui a5, a5, BLE_OFF_AUTH; bnez a5, 2f
    movi    a5, 1
    movi    a6, g_s3_sec_req_sent;   s32i a5, a6, 0
    movi    a10, 6                  /* CID = SMP */
    movi    a11, .Ls3_sec_req_pdu
    movi    a12, 2
    call8   s3_hci_send_l2cap
2:
    /* 2c. Once per link (2s after encryption): L2CAP Connection Parameter Update Request
     * for 45..60ms / latency 0 / 5s unless the link already has such parameters. */
    movi    a4, g_s3_cpu_req_at
    l32i    a5, a4, 0
    beqz    a5, 3f
    movi    a6, g_s3_hci_conn_valid; l32i a6, a6, 0
    beqz    a6, 3f
    sub     a6, a2, a5
    bltz    a6, 3f
    movi    a6, 0
    s32i    a6, a4, 0
    movi    a6, g_s3_cpu_req_sent; l32i a7, a6, 0
    bnez    a7, 3f
    movi    a7, 1
    s32i    a7, a6, 0
    movi    a6, g_s3_conn_intv_ms; l32i a6, a6, 0
    movi    a7, 45
    bltu    a6, a7, 4f
    movi    a7, 61
    bgeu    a6, a7, 4f
    movi    a6, g_s3_supervision_ms; l32i a6, a6, 0
    movi    a7, 2000
    bgeu    a6, a7, 3f
4:  movi    a10, 5                  /* CID = LE signaling */
    movi    a11, .Ls3_cpu_req_pdu
    movi    a12, 12
    call8   s3_hci_send_l2cap
3:
    /* 3. Drain queued NUS TX notifications & pump scheduler once more if queued */
    call8   _s3_txq_drain
    movi    a4, g_s3_ble_sched_pend
    l32i    a4, a4, 0
    beqz    a4, .Lhbp_done
    call8   s3_ble_ctrl_poll
.Lhbp_done:
    movi    a4, g_s3_ble_in_poll
    movi    a5, 0
    s32i    a5, a4, 0
.Lhbp_ret:
    retw.n
.Lhbp_wedge:
    call8   _s3_ble_self_restart
    j       .Lhbp_done
    .size hal_ble_poll, .-hal_ble_poll

/* Schedule immediate re-advertising through hal_ble_poll; no ROM call here. */
    .align 4
    .globl hal_s3_ble_rearm_idle
    .type hal_s3_ble_rearm_idle, @function
hal_s3_ble_rearm_idle:
    entry   sp, 16
    movi    a2, 0
    movi    a4, g_s3_ble_running; l32i a5, a4, 0
    beqz    a5, 1f
    movi    a4, g_s3_hci_conn_valid; l32i a5, a4, 0
    bnez    a5, 1f
    movi    a4, g_s3_adv_restart_pend; l32i a5, a4, 0
    bnez    a5, 1f
    movi    a4, g_s3_ble_adv_active; l32i a5, a4, 0
    beqz    a5, 1f
    movi    a4, g_s3_ble_now_ms; l32i a5, a4, 0
    movi    a4, g_s3_adv_restart_at; s32i a5, a4, 0
    movi    a4, g_s3_adv_restart_pend
    movi    a2, 1
    s32i    a2, a4, 0
1:  retw.n
    .size hal_s3_ble_rearm_idle, .-hal_s3_ble_rearm_idle

/* u32 hal_ble_recv_frame(u8 *out_buf=a2, u32 max_len=a3) -> u32 len (0 if empty) */
    .align 4
    .globl hal_ble_recv_frame
    .type hal_ble_recv_frame, @function
hal_ble_recv_frame:
    entry   sp, 32
    movi    a4, g_s3_rxq_count
    l32i    a5, a4, 0
    beqz    a5, .Lhbr_empty
    movi    a6, g_s3_rxq_tail
    l32i    a7, a6, 0
    slli    a8, a7, 8
    movi    a9, g_s3_rxq_buf
    add     a8, a9, a8
    l16ui   a9, a8, 0               /* stored len */
    bltu    a9, a3, 1f
    mov     a9, a3
1:  mov     a3, a9                  /* preserve len in a3 across call8! */
    mov     a10, a2
    addi    a11, a8, 4
    mov     a12, a3
    call8   _s3_memcpy

    addi    a7, a7, 1
    extui   a7, a7, 0, 2            /* & 3 */
    s32i    a7, a6, 0
    addi    a5, a5, -1
    s32i    a5, a4, 0
    mov     a2, a3
    retw.n
.Lhbr_empty:
    movi    a2, 0
    retw.n
    .size hal_ble_recv_frame, .-hal_ble_recv_frame

/* u32 hal_ble_send_frame(const u8 *buf=a2, u32 len=a3) -> 1=queued, 0=dropped */
    .align 4
    .globl hal_ble_send_frame
    .type hal_ble_send_frame, @function
hal_ble_send_frame:
    entry   sp, 32
    beqz    a3, .Lhbsf_drop
    movi    a4, S3_BLE_MAX_PAYLOAD
    bltu    a4, a3, .Lhbsf_drop
    movi    a4, g_s3_hci_conn_valid
    l32i    a4, a4, 0
    beqz    a4, .Lhbsf_drop

    /* A NUS packet has no continuation marker. Never report success
     * for a prefix: higher layers must retain an unaccepted message. */
    movi    a4, g_s3_ble_host
    /* Match _s3_txq_drain before the caller commits its inbox head. */
    l8ui    a5, a4, BLE_OFF_AUTH
    beqz    a5, .Lhbsf_drop
    l16ui   a5, a4, BLE_OFF_CCCD
    bbci    a5, 0, .Lhbsf_drop
    l16ui   a5, a4, BLE_OFF_MTU
    addi    a6, a3, 3
    bltu    a5, a6, .Lhbsf_drop

    movi    a4, g_s3_txq_count
    l32i    a5, a4, 0
    bgeui   a5, S3_TXQ_SLOTS, .Lhbsf_drop
    movi    a6, g_s3_txq_head
    l32i    a7, a6, 0
    slli    a8, a7, 8
    movi    a9, g_s3_txq_buf
    add     a8, a9, a8
    s16i    a3, a8, 0
    addi    a7, a7, 1
    extui   a7, a7, 0, 5            /* & 31 (S3_TXQ_SLOTS - 1) */
    s32i    a7, a6, 0
    addi    a5, a5, 1
    s32i    a5, a4, 0

    addi    a10, a8, 4
    mov     a11, a2
    mov     a12, a3
    call8   _s3_memcpy

    call8   _s3_txq_drain
    movi    a2, 1
    retw.n
.Lhbsf_drop:
    movi    a2, 0
    retw.n
    .size hal_ble_send_frame, .-hal_ble_send_frame

/* Non-sensitive per-link state: MTU[15:0], CCCD[16], auth[17],
 * controller credits[23:20], TX queue depth[27:24]. */
    .align 4
    .globl hal_s3_ble_link_info
    .type hal_s3_ble_link_info, @function
hal_s3_ble_link_info:
    entry   sp, 16
    movi    a2, 0
    movi    a4, g_s3_hci_conn_valid
    l32i    a4, a4, 0
    beqz    a4, 1f
    movi    a4, g_s3_ble_host
    l16ui   a2, a4, BLE_OFF_MTU
    l16ui   a5, a4, BLE_OFF_CCCD
    extui   a5, a5, 0, 1
    slli    a5, a5, 16
    or      a2, a2, a5
    l8ui    a5, a4, BLE_OFF_AUTH
    slli    a5, a5, 17
    or      a2, a2, a5
    movi    a4, g_s3_hci_tx_credits
    l32i    a5, a4, 0
    slli    a5, a5, 20
    or      a2, a2, a5
    movi    a4, g_s3_txq_count
    l32i    a5, a4, 0
    movi    a4, 15
    bgeu    a4, a5, 2f
    mov     a5, a4                  /* clamp depth to 4-bit field [27:24] */
2:  slli    a5, a5, 24
    or      a2, a2, a5
1:  retw.n
    .size hal_s3_ble_link_info, .-hal_s3_ble_link_info

/* Keep early commands in RX until the peer can receive replies. The link's
 * queues are flushed on disconnect, so a new session cannot inherit them. */
    .align 4
    .globl hal_ble_tx_has_room
    .type hal_ble_tx_has_room, @function
hal_ble_tx_has_room:
    entry   sp, 16
    movi    a4, g_s3_hci_conn_valid
    l32i    a4, a4, 0
    beqz    a4, 1f
    movi    a4, g_s3_ble_host
    l8ui    a5, a4, BLE_OFF_AUTH
    beqz    a5, 2f
    l16ui   a5, a4, BLE_OFF_CCCD
    bbci    a5, 0, 2f
    /* Our MTU request is outstanding (client never exchanged): hold replies <= 2s */
    l16ui   a5, a4, BLE_OFF_MTU
    movi    a6, ATT_MTU_DEFAULT
    bltu    a6, a5, 3f
    movi    a5, g_s3_mtu_req_sent
    l32i    a5, a5, 0
    bnei    a5, 1, 3f
    movi    a5, g_s3_mtu_req_ms; l32i a5, a5, 0
    movi    a6, g_s3_ble_now_ms; l32i a6, a6, 0
    sub     a6, a6, a5
    movi    a5, 2000
    bltu    a6, a5, 2f
3:  movi    a4, g_s3_txq_count
    l32i    a4, a4, 0
    bgeui   a4, S3_TXQ_SLOTS, 2f
1:  movi    a2, 1
    retw.n
2:  movi    a2, 0
    retw.n
    .size hal_ble_tx_has_room, .-hal_ble_tx_has_room

/* u32 hal_ble_is_connected(void) -> 0 or 1 */
    .align 4
    .globl hal_ble_is_connected
    .type hal_ble_is_connected, @function
hal_ble_is_connected:
    entry   sp, 16
    movi    a4, g_s3_hci_conn_valid
    l32i    a2, a4, 0
    retw.n
    .size hal_ble_is_connected, .-hal_ble_is_connected

/* void hal_ble_set_pin(u32 pin=a2) */
    .align 4
    .globl hal_ble_set_pin
    .type hal_ble_set_pin, @function
hal_ble_set_pin:
    entry   sp, 16
    movi    a4, g_s3_ble_host
    s32i    a2, a4, BLE_OFF_PASSKEY
    movi    a5, 0
    s32i    a5, a4, BLE_HOST_OFF_FAIL_COUNT     /* owner action: lift the pairing lockout */
    s32i    a5, a4, BLE_HOST_OFF_LOCKOUT
    bnez    a2, 1f
    movi    a5, 1
1:  movi    a4, g_s3_ble_open_mode
    s32i    a5, a4, 0
    retw.n
    .size hal_ble_set_pin, .-hal_ble_set_pin

/* void hal_ble_update_name(const char *node_name=a2, u32 is_ota=a3) */
    .align 4
    .globl hal_ble_update_name
    .type hal_ble_update_name, @function
hal_ble_update_name:
    entry   sp, 32
    movi    a4, g_s3_ble_name_ptr;  s32i a2, a4, 0
    movi    a4, g_s3_ble_is_ota;    s32i a3, a4, 0
    mov     a10, a2
    mov     a11, a3
    call8   _s3_build_srsp_name
    movi    a4, g_s3_ble_running
    l32i    a4, a4, 0
    beqz    a4, 1f
    movi    a4, g_s3_hci_conn_valid
    l32i    a4, a4, 0
    bnez    a4, 1f
    /* RC-3: If adv is active, stop & drain async ROM_LLD_ADV_STOP before restarting */
    movi    a4, g_s3_ble_adv_active
    l32i    a4, a4, 0
    beqz    a4, 2f
    call8   s3_ble_ctrl_stop_adv
    call8   s3_ble_ctrl_poll
    movi    a8, hal_delay_ms
    beqz    a8, 3f
    movi    a10, 5
    callx8  a8
3:  call8   s3_ble_ctrl_poll
2:  movi    a10, S3_ADV_ARM
    call8   _s3_try_adv
1:  retw.n
    .size hal_ble_update_name, .-hal_ble_update_name

/* Snapshot all current pairings without consuming the dirty bit. */
    .align 4
    .globl hal_s3_ble_snapshot_bonds
    .type hal_s3_ble_snapshot_bonds, @function
hal_s3_ble_snapshot_bonds:
    entry   sp, 32
    movi    a4, g_s3_bonds_dirty
    l32i    a5, a4, 0
    s32i    a5, a3, 0
    j       .Lhtbd_pack
    .size hal_s3_ble_snapshot_bonds, .-hal_s3_ble_snapshot_bonds

    .align 4
    .globl hal_s3_ble_mark_bonds_dirty
    .type hal_s3_ble_mark_bonds_dirty, @function
hal_s3_ble_mark_bonds_dirty:
    entry   sp, 16
    movi    a4, g_s3_bonds_dirty
    movi    a5, 1
    s32i    a5, a4, 0
    retw.n
    .size hal_s3_ble_mark_bonds_dirty, .-hal_s3_ble_mark_bonds_dirty

/* u32 hal_ble_take_bonds_dirty(const u8 **out_ptr=a2) -> byte_len (0 if clean) */
    .align 4
    .globl hal_ble_take_bonds_dirty
    .type hal_ble_take_bonds_dirty, @function
hal_ble_take_bonds_dirty:
    entry   sp, 32
    movi    a4, g_s3_bonds_dirty
    l32i    a5, a4, 0
    beqz    a5, .Lhtbd_none
    movi    a5, 0
    s32i    a5, a4, 0

.Lhtbd_pack:

    /* Pack valid BleHost bond slots into MCRS 50B format in g_s3_bonds_export */
    movi    a4, g_s3_ble_host
    movi    a5, S3_BLE_OFF_BONDS
    add     a4, a4, a5              /* src slot */
    movi    a5, g_s3_bonds_export   /* dst */
    movi    a6, 0                   /* slot idx 0..3 */
    movi    a7, 0                   /* out bytes */
.Lhtbd_lp:
    bgeui   a6, 4, .Lhtbd_done
    l8ui    a8, a4, BOND_OFF_VALID
    beqz    a8, .Lhtbd_next
    /* Zero 50B entry */
    movi    a8, 0
    movi    a9, 0
    movi    a11, S3_BOND_MCRS_LEN
1:  add     a10, a5, a8; s8i a9, a10, 0
    addi    a8, a8, 1
    bltu    a8, a11, 1b
    /* +0 addr_type, +1..6 addr, +7..22 irk, +23..38 ltk */
    l8ui    a8, a4, BOND_OFF_ADDR_TYPE
    s8i     a8, a5, 0
    addi    a10, a5, 1;  addi a11, a4, BOND_OFF_ADDR; movi a12, 6;  call8 _s3_memcpy
    addi    a10, a5, 7;  addi a11, a4, BOND_OFF_IRK;  movi a12, 16; call8 _s3_memcpy
    addi    a10, a5, 23; addi a11, a4, BOND_OFF_LTK;  movi a12, 16; call8 _s3_memcpy
    addi    a5, a5, S3_BOND_MCRS_LEN
    addi    a7, a7, S3_BOND_MCRS_LEN
.Lhtbd_next:
    addi    a4, a4, BLE_BOND_STRIDE
    addi    a6, a6, 1
    j       .Lhtbd_lp

.Lhtbd_done:
    movi    a5, g_s3_bonds_export
    s32i    a5, a2, 0
    mov     a2, a7
    retw.n
.Lhtbd_none:
    movi    a2, 0
    retw.n
    .size hal_ble_take_bonds_dirty, .-hal_ble_take_bonds_dirty

/* void hal_ble_diag(u32 *out4=a2)
 *   out[0] = diag_stage (1..8)
 *   out[1] = adv_active | (conn_valid<<8) | (encrypted<<16) | (adv_rc[3:0]<<20) | (disconnect_reason<<24)
 *   out[2] = hci_rx_cnt
 *   out[3] = hci_last_evt */
    .align 4
    .globl hal_ble_diag
    .type hal_ble_diag, @function
hal_ble_diag:
    entry   sp, 16
    /* out[0] = RWBLECNTL (0x60031000) or diag_stage if not running */
    movi    a4, g_s3_ble_running; l32i a5, a4, 0
    beqz    a5, 1f
    movi    a4, g_s3_ble_diag_stage; l32i a5, a4, 0
    movi    a4, g_s3_smp_trace; l32i a6, a4, 0; slli a6, a6, 8; or a5, a5, a6
    s32i    a5, a2, 0
    movi    a4, g_s3_ble_adv_active; l32i a5, a4, 0
    movi    a4, g_s3_hci_conn_valid; l32i a6, a4, 0; slli a6, a6, 8; or a5, a5, a6
    movi    a4, g_s3_hci_encrypted;  l32i a6, a4, 0; slli a6, a6, 16; or a5, a5, a6
    movi    a4, g_s3_ble_last_adv_rc; l32i a6, a4, 0; extui a6, a6, 0, 4; slli a6, a6, 20; or a5, a5, a6
    movi    a4, g_s3_last_disc_reason; l32i a6, a4, 0; extui a6, a6, 0, 8; slli a6, a6, 24; or a5, a5, a6
    s32i    a5, a2, 4
    movi    a4, g_s3_hci_rx_cnt;     l32i a5, a4, 0
    slli    a5, a5, 16
    /* Sum the two source counters on demand instead of maintaining
     * an additional shared total on every IRQ12 and IRQ13 entry. */
    movi    a4, g_xt_irq_rwble;      l32i a6, a4, 0
    movi    a4, g_xt_irq_btbb;       l32i a7, a4, 0
    add     a6, a6, a7
    extui   a6, a6, 0, 16
    or      a5, a5, a6
    s32i    a5, a2, 8
    movi    a4, g_s3_hci_last_evt;   l32i a5, a4, 0; s32i a5, a2, 12
    retw.n
1:  movi    a4, g_s3_ble_diag_stage; l32i a5, a4, 0; s32i a5, a2, 0
    movi    a5, 0; s32i a5, a2, 4; s32i a5, a2, 8; s32i a5, a2, 12
    retw.n
    .size hal_ble_diag, .-hal_ble_diag

/* Read-only companion snapshot. No HCI payloads, pairing material or MMIO writes. */
    .pushsection .text.hal_s3_ble_diag_coex, "ax", @progbits
    .align 4
    .literal_position
    .globl hal_s3_ble_diag_coex
    .type hal_s3_ble_diag_coex, @function
hal_s3_ble_diag_coex:
    entry   sp, 16
    movi    a4, g_s3_ble_running;     l32i a5, a4, 0; s32i a5, a2, 0
    movi    a4, g_s3_adv_restart_pend; l32i a5, a4, 0; s32i a5, a2, 4
    movi    a4, g_s3_coex_phase;      l32i a5, a4, 0; s32i a5, a2, 8
    movi    a4, g_s3_coex_last_us;    l32i a5, a4, 0; s32i a5, a2, 12
    movi    a4, g_xt_irq_rwble;       l32i a5, a4, 0; s32i a5, a2, 16
    movi    a4, g_xt_irq_btbb;        l32i a5, a4, 0; s32i a5, a2, 20
    rsr     a5, intenable
    s32i    a5, a2, 24
    retw.n
    .size hal_s3_ble_diag_coex, .-hal_s3_ble_diag_coex
    .popsection

/* Read-only RWBLE error / RFPLL / Exchange Table diagnostic snapshot (15 words). */
    .pushsection .text.hal_s3_ble_diag_err, "ax", @progbits
    .align 4
    .literal_position
    .globl hal_s3_ble_diag_err
    .type hal_s3_ble_diag_err, @function
hal_s3_ble_diag_err:
    entry   sp, 16
    movi    a5, 0
    movi    a6, 0
    movi    a4, g_s3_ble_isr_err
    beqz    a4, 1f
    l32i    a5, a4, 0
    l32i    a6, a4, 68
1:  s32i    a5, a2, 0               /* out[0] = g_s3_ble_isr_err[0] (ROM ERRORTYPESTAT) */
    s32i    a6, a2, 4               /* out[1] = g_s3_ble_isr_err[68] (ROM ISR error count) */
    movi    a5, 0
    movi    a6, 0
    movi    a7, 0
    movi    a9, 0
    movi    a4, g_s3_ble_running; l32i a8, a4, 0; beqz a8, 2f
    movi    a4, g_esp_sim_flash_ptr; beqz a4, 11f; l32i a8, a4, 0; bnez a8, 2f
11: movi    a4, 0x60031060; memw; l32i a5, a4, 0
    movi    a4, 0x6003100C;       l32i a6, a4, 0
    movi    a4, 0x60031010;       l32i a7, a4, 0
    movi    a4, 0x6000E168;       l32i a9, a4, 0
2:  s32i    a5, a2, 8               /* out[2] = RWBLE ERRORTYPESTAT (0x60031060) */
    s32i    a6, a2, 12              /* out[3] = RWBLE INTCNTL0 (0x6003100C) */
    s32i    a7, a2, 16              /* out[4] = RWBLE INTSTAT  (0x60031010) */
    s32i    a9, a2, 56              /* out[14] = RFPLL_BUSY    (0x6000E168) */
    movi    a5, 0; movi a4, g_s3_coex_phase;   beqz a4, 3f; l32i a5, a4, 0
3:  s32i    a5, a2, 20              /* out[5] = g_s3_coex_phase */
    movi    a5, 0; movi a4, g_s3_coex_last_us; beqz a4, 4f; l32i a5, a4, 0
4:  s32i    a5, a2, 24              /* out[6] = g_s3_coex_last_us */
    movi    a4, g_s3_rf_track_ms; l32i a5, a4, 0
    s32i    a5, a2, 28              /* out[7] = g_s3_rf_track_ms */
    movi    a5, 0
    movi    a4, g_s3_rf_ref_cap; beqz a4, 5f; l32i a5, a4, 0; slli a5, a5, 16
5:  movi    a4, g_s3_rf_cal_cnt; beqz a4, 6f; l32i a6, a4, 0; extui a6, a6, 0, 16; or a5, a5, a6
6:  s32i    a5, a2, 32              /* out[8] = (ref_cap << 16) | cal_cnt */
    movi    a5, 0; movi a4, g_s3_rf_track_timeouts; beqz a4, 7f; l32i a5, a4, 0
7:  extui   a5, a5, 0, 16
    movi    a4, g_s3_ble_wedge_cnt; l32i a6, a4, 0; slli a6, a6, 16; or a5, a5, a6
    s32i    a5, a2, 36              /* out[9] = rf_track_timeouts | (wedge_recoveries << 16) */
    movi    a5, 0; movi a4, g_s3_coex_sw_ms;   beqz a4, 12f; l32i a5, a4, 0
12: s32i    a5, a2, 48              /* out[12] = g_s3_coex_sw_ms (last live TDM switch ms) */
    movi    a5, 0; movi a4, g_s3_coex_sw_info; beqz a4, 13f; l32i a5, a4, 0
13: s32i    a5, a2, 52              /* out[13] = [phase | forced<<8 | total_forced<<16] */
    movi    a5, 0
    movi    a6, 0
    movi    a4, g_s3_em_et
    beqz    a4, 9f
    addi    a7, a4, 112             /* &et[7] */
    movi    a8, 8
8:  memw
    l16ui   a9, a7, 0
    extui   a9, a9, 3, 3
    slli    a5, a5, 4
    or      a5, a5, a9
    addi    a7, a7, -16
    addi    a8, a8, -1
    bnez    a8, 8b
    movi    a7, 240
    add     a7, a4, a7              /* &et[15] */
    movi    a8, 8
10: memw
    l16ui   a9, a7, 0
    extui   a9, a9, 3, 3
    slli    a6, a6, 4
    or      a6, a6, a9
    addi    a7, a7, -16
    addi    a8, a8, -1
    bnez    a8, 10b
9:  s32i    a5, a2, 40              /* out[10] = packed EM_ET[0..7] status nibbles */
    s32i    a6, a2, 44              /* out[11] = packed EM_ET[8..15] status nibbles */
    retw.n
    .size hal_s3_ble_diag_err, .-hal_s3_ble_diag_err
    .popsection

/* void hal_ble_log(u32 *out16=a2)
 *   out[0..11] = last 12 compact HCI/ACL log entries (chronological)
 *   out[12] = credits | (txq<<8) | (rxq<<16) | (cccd<<24)
 *   out[13] = g_s3_ble_isr_err[0]
 *   out[14] = g_s3_ble_isr_err[68]
 *   out[15] = (g_s3_rf_ref_cap << 16) | g_s3_rf_cal_cnt */
    .align 4
    .globl hal_ble_log
    .type hal_ble_log, @function
hal_ble_log:
    entry   sp, 16
    movi    a4, g_s3_hci_log_idx
    l32i    a5, a4, 0
    addi    a5, a5, -12             /* start from oldest of last 12 */
    movi    a6, g_s3_hci_log
    movi    a7, 0                   /* i = 0..11 */
.Lhbl_lp:
    extui   a8, a5, 0, 4
    slli    a8, a8, 2
    add     a8, a6, a8
    l32i    a9, a8, 0
    slli    a11, a7, 2
    add     a11, a2, a11
    s32i    a9, a11, 0
    addi    a5, a5, 1
    addi    a7, a7, 1
    movi    a10, 12
    bltu    a7, a10, .Lhbl_lp
    movi    a4, g_s3_hci_tx_credits; l32i a5, a4, 0; extui a5, a5, 0, 8
    movi    a4, g_s3_txq_count;      l32i a6, a4, 0; extui a6, a6, 0, 8; slli a6, a6, 8;  or a5, a5, a6
    movi    a4, g_s3_rxq_count;      l32i a6, a4, 0; extui a6, a6, 0, 8; slli a6, a6, 16; or a5, a5, a6
    movi    a4, g_s3_ble_host;      l16ui a6, a4, BLE_OFF_CCCD; extui a6, a6, 0, 8; slli a6, a6, 24; or a5, a5, a6
    s32i    a5, a2, 48
    movi    a5, 0
    movi    a6, 0
    movi    a4, g_s3_ble_isr_err
    beqz    a4, 1f
    l32i    a5, a4, 0
    l32i    a6, a4, 68
1:  s32i    a5, a2, 52
    s32i    a6, a2, 56
    movi    a5, 0
    movi    a4, g_s3_rf_ref_cap
    beqz    a4, 2f
    l32i    a5, a4, 0
    slli    a5, a5, 16
2:  movi    a4, g_s3_rf_cal_cnt
    beqz    a4, 3f
    l32i    a6, a4, 0
    extui   a6, a6, 0, 16
    or      a5, a5, a6
3:  s32i    a5, a2, 60
    retw.n
    .size hal_ble_log, .-hal_ble_log
