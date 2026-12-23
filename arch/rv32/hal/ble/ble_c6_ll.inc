/* ============================================================================
 * MeshCore Pure Assembly (RISC-V RV32IMAC, ESP32-C6)
 * Pure-ASM BLE 5.0/5.3 Peripheral Link Layer for ESP32-C6 Hardware BLE MAC
 *
 * Included by arch/rv32/hal/ble_c6.S.
 * Drives the ESP32-C6 hardware BLE MAC (0x600A1000) directly via HP SRAM DMA
 * descriptors (sch_entry, link_state, buf_hdr, data_buf) with ZERO Espressif
 * .a blobs:
 *   - Legacy Advertising (ADV_IND + SCAN_RSP on channels 37/38/39, ChSel=0)
 *   - CONNECT_IND capture & Slave Connection Event scheduling in ISR
 *   - CSA#1 channel hopping & Channel Map remapping
 *   - Hardware AES-CCM encryption (LL_ENC_REQ/RSP/START_ENC_REQ/RSP)
 *   - Minimal LLCP (VERSION, FEATURE, LENGTH, PING, CONN_UPDATE, CHMAP, TERM)
 *   - Direct L2CAP PDU handoff to ble_c6_host.inc (no HCI serialization overhead)
 *
 * Exports (internal to ble_c6.S):
 *   c6_ll_init(const u8 *bdaddr6)
 *   c6_ll_start_adv(const u8 *adv_data, u32 adv_len,
 *                   const u8 *srsp_data, u32 srsp_len)
 *   c6_ll_stop(void)
 *   c6_ll_poll(u32 now_ms)
 *   c6_ll_tx_l2cap_pdu(u32 llid, const u8 *data, u32 len) -> i32 (1=ok,0=full)
 *   c6_ll_tx_free_slots(void) -> u32
 *   c6_ll_is_connected(void) -> u32
 *   c6_ll_is_encrypted(void) -> u32
 *   c6_ll_set_ltk(const u8 *ltk16, u32 valid)
 *   c6_ble_mac_isr(void)          [global IRQ handler called from startup.S]
 * ============================================================================ */

/* --- Link Layer States --- */
.equ C6_LL_ST_IDLE,             0
.equ C6_LL_ST_ADV,              1
.equ C6_LL_ST_CONN,             2

/* --- BLE LLCP Opcodes --- */
.equ LL_OP_CONN_UPD_IND,        0x00
.equ LL_OP_CHMAP_IND,           0x01
.equ LL_OP_TERM_IND,            0x02
.equ LL_OP_ENC_REQ,             0x03
.equ LL_OP_ENC_RSP,             0x04
.equ LL_OP_START_ENC_REQ,       0x05
.equ LL_OP_START_ENC_RSP,       0x06
.equ LL_OP_UNKNOWN_RSP,         0x07
.equ LL_OP_FEATURE_REQ,         0x08
.equ LL_OP_FEATURE_RSP,         0x09
.equ LL_OP_VERSION_IND,         0x0C
.equ LL_OP_REJECT_IND,          0x0D
.equ LL_OP_SLAVE_FEAT_REQ,      0x0E
.equ LL_OP_PING_REQ,            0x12
.equ LL_OP_PING_RSP,            0x13
.equ LL_OP_LENGTH_REQ,          0x14
.equ LL_OP_LENGTH_RSP,          0x15

/* --- Buffer Pool Sizing --- */
.equ C6_CONN_RX_CNT,            5
.equ C6_CONN_RX_STRIDE,         96          /* 30B hdr + 64B max payload + pad */
.equ C6_CONN_TX_CNT,            8
.equ C6_CONN_TX_STRIDE,         64          /* 18B hdr + 31B max payload + pad */
.equ C6_HOST_RXQ_CNT,           8
.equ C6_HOST_RXQ_STRIDE,        40          /* +0=llid, +1=len, +2=rx_enc, +4..=payload(32B) */

/* --- Static HP SRAM Hardware DMA Descriptors & LL State --- */
    .section .bss.ble_c6_ll, "aw", @nobits
    .balign 16
/* Legacy ADV hardware descriptors (3-channel chain: ch37 -> ch38 -> ch39) */
g_c6_adv_sch:           .space (3 * 64)     /* 3 x 64B sch_entry */
    .balign 16
g_c6_adv_ls:            .space 128          /* 112B+ link_state for ADV */
    .balign 16
g_c6_adv_tx_hdr:        .space (2 * 16)     /* [0]=ADV_IND, [1]=SCAN_RSP */
    .balign 16
g_c6_adv_tx_buf:        .space (2 * 64)     /* +16=hdr0, +17=len, +18..=AdvA+data */
    .balign 16
g_c6_adv_rx_hdr:        .space (4 * 16)     /* 4 RX buf_hdr (1 sentinel + 3 slots for ch37/38/39) */
    .balign 16
g_c6_adv_rx_buf:        .space (4 * 96)     /* +12=status, +28=hdr0, +29=len, +30..=pld */

/* Slave Connection hardware descriptors */
    .balign 16
g_c6_conn_sch:          .space 64           /* 64B sch_entry for Slave Conn */
    .balign 16
g_c6_conn_ls:           .space 128          /* 112B+ link_state for Slave Conn */
    .balign 16
g_c6_conn_rx_hdr:       .space (C6_CONN_RX_CNT * 16)
    .balign 16
g_c6_conn_rx_buf:       .space (C6_CONN_RX_CNT * C6_CONN_RX_STRIDE)
    .balign 16
g_c6_conn_tx_hdr:       .space (C6_CONN_TX_CNT * 16)
    .balign 16
g_c6_conn_empty_tx_hdr: .space 16           /* dummy empty TX buf_hdr (+0 u16 = 0x0002) */
    .balign 16
g_c6_conn_tx_buf:       .space (C6_CONN_TX_CNT * C6_CONN_TX_STRIDE)

/* ISR -> Poll RX PDU ring (8 x 40B) */
    .balign 4
g_c6_ll_rxq_head:       .space 4
g_c6_ll_rxq_tail:       .space 4
g_c6_ll_rxq_buf:        .space (C6_HOST_RXQ_CNT * C6_HOST_RXQ_STRIDE)

/* Link Layer State & Connection Parameters */
    .balign 4
g_c6_ll_state:          .space 4            /* 0=IDLE, 1=ADV, 2=CONN */
g_c6_ll_bdaddr:         .space 8            /* 6-byte public BD_ADDR (air LE) */
g_c6_ll_peer_addr:      .space 8            /* 6-byte peer InitA + type at +6 */
g_c6_ll_adv_next_us:    .space 4            /* next ADV schedule tick (us) */
g_c6_ll_adv_armed:      .space 4            /* 1 while ADV chain executing in HW */
g_c6_ll_conn_ind_pend:  .space 4            /* 1 when ISR captured CONNECT_IND */
g_c6_ll_conn_ind_ts:    .space 4            /* timestamp (us) of CONNECT_IND RX */
g_c6_ll_conn_ind_buf:   .space 40           /* raw 34-byte CONNECT_IND payload */

/* Active Connection Context */
g_c6_conn_aa:           .space 4            /* Access Address */
g_c6_conn_crcinit:      .space 4            /* 24-bit CRCInit */
g_c6_conn_win_size:     .space 4            /* WinSize (us) */
g_c6_conn_win_off:      .space 4            /* WinOffset (us) */
g_c6_conn_itvl_us:      .space 4            /* Interval (us = raw * 1250) */
g_c6_conn_latency:      .space 4            /* Slave latency */
g_c6_conn_timeout_ms:   .space 4            /* Supervision timeout (ms) */
g_c6_conn_hop:          .space 4            /* Hop increment (5..16) */
g_c6_conn_unmapped:     .space 4            /* CSA#1 unmapped channel (0..36) */
g_c6_conn_event_cnt:    .space 4            /* 16-bit connEventCounter */
g_c6_conn_anchor_us:    .space 4            /* current anchor time (1 MHz us) */
g_c6_conn_last_rx_ms:   .space 4            /* last valid RX timestamp (ms) */
g_c6_conn_first_rx:     .space 4            /* 1 once first master packet received */
g_c6_conn_chm:          .space 8            /* 5-byte channel map */
g_c6_conn_remapped:     .space 40           /* active channel indices (0..36) */
g_c6_conn_num_used:     .space 4            /* count of used channels (1..37) */

/* Pending Connection / Channel Map Updates (at Instant) */
g_c6_upd_conn_pend:     .space 4
g_c6_upd_conn_inst:     .space 4
g_c6_upd_conn_win_sz:   .space 4
g_c6_upd_conn_win_off:  .space 4
g_c6_upd_conn_itvl_us:  .space 4
g_c6_upd_conn_lat:      .space 4
g_c6_upd_conn_tmo_ms:   .space 4
g_c6_upd_chm_pend:      .space 4
g_c6_upd_chm_inst:      .space 4
g_c6_upd_chm_new:       .space 8

/* Connection TX Ring Indices (ring of C6_CONN_TX_CNT slots) */
g_c6_conn_tx_head:      .space 4            /* next slot for HW to TX */
g_c6_conn_tx_tail:      .space 4            /* next free slot for SW to write */
g_c6_conn_tx_cnt:       .space 4            /* queued TX PDUs (0..C6_CONN_TX_CNT) */
g_c6_conn_tx_in_hw:     .space 4            /* number of TX PDUs handed to HW */

/* Encryption State */
g_c6_conn_enc_rx:       .space 4            /* 1 when RX encrypted */
g_c6_conn_enc_tx:       .space 4            /* 1 when TX encrypted */
g_c6_conn_enc_state:    .space 4            /* 0=clear, 1=wait_start_rsp, 2=enc */
g_c6_conn_ce_rx_enc:    .space 4            /* enc_rx as armed in HW for the current CE */
g_c6_conn_tx_pkt_cnt:   .space 8            /* 64-bit TX CCM packet counter */
g_c6_conn_rx_pkt_cnt:   .space 8            /* 64-bit RX CCM packet counter */
g_c6_conn_ltk_valid:    .space 4
g_c6_conn_ltk:          .space 16           /* 16-byte LTK (air LE) */
g_c6_conn_sk:           .space 16           /* 16-byte Session Key */
g_c6_conn_iv:           .space 8            /* 8-byte IVm(4) || IVs(4) */
g_c6_conn_skd:          .space 16           /* 16-byte SKDm(8) || SKDs(8) */
g_c6_aes_rk:            .space 176          /* AES-128 expanded round keys */
g_c6_ll_disc_pend:      .space 4            /* 1 -> notify host disconnect */
g_c6_ll_conn_pend_evt:  .space 4            /* 1 -> notify host connected */
g_c6_ll_enc_pend_evt:   .space 4            /* 1 -> notify host encrypted */

/* Live Diagnostic Counters (exposed by hal_ble_diag) */
    .globl g_c6_ll_irq_cnt
g_c6_ll_irq_cnt:        .space 4
g_c6_ll_adv_cnt:        .space 4
g_c6_ll_rx_cnt:         .space 4
g_c6_ll_ce_cnt:         .space 4
g_c6_ll_last_st0:       .space 4
g_c6_ll_last_st1:       .space 4
g_c6_ll_last_rx_hdr:    .space 4

/* ============================================================================
 * Internal Helper: _c6_ll_kick_hw(void *sch_entry)
 *   Arms BLE MAC IRQs, writes 20-bit SRAM offset of sch_entry to 0x600A18FC,
 *   and triggers 0x600A1028 = 1.
 * ============================================================================ */
    .section .text.ble_c6_ll, "ax", @progbits
    .balign 4
_c6_ll_kick_hw:
    li      t0, (C6_BLE_MAC_BASE + C6_BM_SCHED_HEAD)
    li      t1, 0x000FFFFF
    and     t2, a0, t1
    sw      t2, 0(t0)                       /* 0x600A18FC = sch_entry & 0xFFFFF */
    li      t0, C6_BLE_MAC_BASE

    /* Enable main & sub BLE MAC interrupts (matching r_ble_lll_sched_run) */
    lw      t1, C6_BM_INT_EN1(t0)
    ori     t1, t1, 0x188                   /* bits 3, 7, 8 */
    sw      t1, C6_BM_INT_EN1(t0)
    lw      t1, C6_BM_INT_EN0(t0)
    li      t2, 0x18208000                  /* bits 15, 21, 27, 28 (matches r_ble_lll_sched_run) */
    or      t1, t1, t2
    sw      t1, C6_BM_INT_EN0(t0)

    /* Kick HW scheduler */
    li      t1, 1
    sw      t1, C6_BM_SCHED_START(t0)       /* 0x600A1028 = 1 */
    ret

/* ============================================================================
 * Internal Helper: _c6_ll_reset_rx_buf(void *buf_hdr, void *data_buf, void *next_hdr)
 *   Initializes one RX buf_hdr (16B) and its data_buf sentinel words.
 *   Note: HW DMA pointer starts at (buf_hdr + 4)!
 * ============================================================================ */
    .balign 4
_c6_ll_reset_rx_buf:
    /* buf_hdr: +0=0, +4=(next_hdr? (next_hdr+4)&0xFFFFF : 0), +8=data_buf&0xFFFFF, +12=0 */
    sw      zero, 0(a0)
    li      t0, 0
    beqz    a2, 1f
    addi    t0, a2, 4
    li      t1, 0x000FFFFF
    and     t0, t0, t1
1:  sw      t0, 4(a0)
    li      t1, 0x000FFFFF
    and     t2, a1, t1
    sw      t2, 8(a0)
    sw      zero, 12(a0)

    /* Set HW RX default sentinels in data_buf (matching r_ble_lll_set_rxbuf_default_value) */
    sw      zero, 0(a1)
    sw      zero, 4(a1)
    sw      zero, 8(a1)
    li      t0, 0x00FFFFFF
    sw      t0, 12(a1)                      /* +12 bits[23:0] = 0xFFFFFF (unwritten) */
    sw      zero, 16(a1)
    sw      zero, 20(a1)
    li      t0, 0xFFFF
    sh      t0, 24(a1)                      /* +24 u16 = 0xFFFF */
    sh      zero, 26(a1)
    sw      zero, 28(a1)
    ret

/* ============================================================================
 * Internal Helper: _c6_ll_rebuild_chm(void)
 *   Populates g_c6_conn_remapped[0..N-1] and g_c6_conn_num_used from g_c6_conn_chm.
 * ============================================================================ */
    .balign 4
_c6_ll_rebuild_chm:
    la      t0, g_c6_conn_chm
    la      t1, g_c6_conn_remapped
    li      t2, 0                           /* ch = 0..36 */
    li      t3, 0                           /* used count */
    li      t6, 37
.Lrcm_lp:
    srli    t4, t2, 3                       /* byte idx */
    add     t4, t0, t4
    lbu     t4, 0(t4)
    andi    t5, t2, 7
    srl     t4, t4, t5
    andi    t4, t4, 1
    beqz    t4, .Lrcm_nx
    add     t5, t1, t3
    sb      t2, 0(t5)
    addi    t3, t3, 1
.Lrcm_nx:
    addi    t2, t2, 1
    bltu    t2, t6, .Lrcm_lp
    bnez    t3, .Lrcm_ok
    /* Safety fallback: channel 0 if all zero */
    sb      zero, 0(t1)
    li      t3, 1
.Lrcm_ok:
    la      t0, g_c6_conn_num_used
    sw      t3, 0(t0)
    ret

/* ============================================================================
 * Internal Helper: _c6_ll_next_data_chan(void) -> u32 chan (0..36)
 *   CSA#1: unmapped = (unmapped + hop) % 37; if unused -> remapped[unmapped % num_used].
 * ============================================================================ */
    .balign 4
_c6_ll_next_data_chan:
    la      t0, g_c6_conn_unmapped
    lw      t1, 0(t0)
    la      t2, g_c6_conn_hop
    lw      t2, 0(t2)
    add     t1, t1, t2
    li      t3, 37
    bltu    t1, t3, 1f
    sub     t1, t1, t3
1:  sw      t1, 0(t0)

    /* Test bit t1 in g_c6_conn_chm */
    la      t2, g_c6_conn_chm
    srli    t3, t1, 3
    add     t3, t2, t3
    lbu     t3, 0(t3)
    andi    t4, t1, 7
    srl     t3, t3, t4
    andi    t3, t3, 1
    bnez    t3, .Lndc_ret

    /* Remap: idx = unmapped % num_used */
    la      t2, g_c6_conn_num_used
    lw      t2, 0(t2)
    remu    t3, t1, t2
    la      t2, g_c6_conn_remapped
    add     t2, t2, t3
    lbu     t1, 0(t2)
.Lndc_ret:
    mv      a0, t1
    ret

/* ============================================================================
 * Internal Helper: _c6_ll_push_host_rx(u32 llid, const u8 *pld, u32 len)
 *   Pushes a received data/LLCP PDU into ISR->Poll ring (drops if full).
 * ============================================================================ */
    .balign 4
_c6_ll_push_host_rx:
    la      t0, g_c6_ll_rxq_tail
    lw      t1, 0(t0)
    addi    t2, t1, 1
    andi    t2, t2, (C6_HOST_RXQ_CNT - 1)
    la      t3, g_c6_ll_rxq_head
    lw      t3, 0(t3)
    beq     t2, t3, .Lphr_full

    li      t3, C6_HOST_RXQ_STRIDE
    mul     t3, t1, t3
    la      t4, g_c6_ll_rxq_buf
    add     t4, t4, t3
    li      t5, 32
    bleu    a2, t5, 1f
    mv      a2, t5
1:  sb      a0, 0(t4)                       /* llid */
    sb      a2, 1(t4)                       /* len */
    la      t5, g_c6_conn_ce_rx_enc
    lw      t5, 0(t5)
    sb      t5, 2(t4)                       /* 1 = HW decrypted & MIC-checked this PDU */
    addi    t4, t4, 4
    li      t5, 0
2:  bgeu    t5, a2, 3f
    add     t6, a1, t5
    lbu     t6, 0(t6)
    add     t3, t4, t5
    sb      t6, 0(t3)
    addi    t5, t5, 1
    j       2b
3:  sw      t2, 0(t0)
.Lphr_full:
    ret

/* ============================================================================
 * void c6_ll_init(const u8 *bdaddr6)
 *   Initializes Link Layer state & hardware descriptors.
 * ============================================================================ */
    .balign 4
c6_ll_init:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    sw      s0, 8(sp)
    mv      s0, a0

    /* Copy 6-byte BD_ADDR */
    la      t0, g_c6_ll_bdaddr
    li      t1, 0
    li      t2, 6
1:  add     t3, s0, t1
    lbu     t4, 0(t3)
    add     t3, t0, t1
    sb      t4, 0(t3)
    addi    t1, t1, 1
    bltu    t1, t2, 1b

    la      t0, g_c6_ll_state
    sw      zero, 0(t0)
    la      t0, g_c6_ll_adv_armed
    sw      zero, 0(t0)
    la      t0, g_c6_ll_conn_ind_pend
    sw      zero, 0(t0)
    la      t0, g_c6_ll_rxq_head
    sw      zero, 0(t0)
    la      t0, g_c6_ll_rxq_tail
    sw      zero, 0(t0)
    la      t0, g_c6_ll_disc_pend
    sw      zero, 0(t0)
    la      t0, g_c6_ll_conn_pend_evt
    sw      zero, 0(t0)
    la      t0, g_c6_ll_enc_pend_evt
    sw      zero, 0(t0)

    lw      s0, 8(sp)
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret

/* ============================================================================
 * Internal: _c6_ll_arm_adv_event(void)
 *   Prepares 3-channel Legacy ADV chain (ch37 -> ch38 -> ch39) and kicks HW.
 *   Safe to call from main loop when g_c6_ll_adv_armed == 0.
 * ============================================================================ */
    .balign 4
_c6_ll_arm_adv_event:
    addi    sp, sp, -32
    sw      ra, 28(sp)
    sw      s0, 24(sp)
    sw      s1, 20(sp)
    sw      s2, 16(sp)

    /* Reset all 4 ADV RX buffers (1 sentinel + 3 slots for ch37/38/39 SCAN_REQ/CONNECT_IND) */
    la      s0, g_c6_adv_rx_hdr
    la      s1, g_c6_adv_rx_buf
    li      s2, 0
.Laae_rx_lp:
    slli    t0, s2, 4
    add     a0, s0, t0
    li      t0, 96
    mul     t0, s2, t0
    add     a1, s1, t0
    li      a2, 0
    li      t1, 3
    bgeu    s2, t1, 1f
    addi    a2, a0, 16
1:  call    _c6_ll_reset_rx_buf
    addi    s2, s2, 1
    li      t1, 4
    bltu    s2, t1, .Laae_rx_lp

    /* Reset ADV link_state (g_c6_adv_ls, 112B) matching r_ble_lll_adv_reset_link_state */
    la      s0, g_c6_adv_ls
    li      t0, 0
    li      t1, 112
1:  add     t2, s0, t0
    sw      zero, 0(t2)
    addi    t0, t0, 4
    bltu    t0, t1, 1b

    /* link_state + 0: bit31=1 | ((adv_ind_hdr + 4) & 0xFFFFF) | (0x1FF0 << 16? no, +2 u16 |= 0x1FF0) */
    li      t6, 0x000FFFFF
    la      t0, g_c6_adv_tx_hdr
    addi    t1, t0, 4
    and     t1, t1, t6
    li      t2, 0x9FF00000                  /* bit31=1 + (+2 u16 bits 12..4 = 0x1FF -> 0x1FF0<<16) */
    or      t1, t1, t2
    sw      t1, 0(s0)

    /* link_state + 4: TX power level 11 (+9 dBm, matches reg_dump) @ bits[27:20], 1M rate (0) @ [31:28],
     *                 bits[19:0] = (scan_rsp_hdr + 4) & 0xFFFFF */
    addi    t1, t0, (16 + 4)                /* scan_rsp_hdr + 4 */
    and     t1, t1, t6
    li      t2, (12 << 20)                  /* txpwr index 12 (+9 dBm) */
    or      t1, t1, t2
    sw      t1, 4(s0)

    /* link_state + 8: 0xCFF00000 | ((adv_rx_hdr + 4) & 0xFFFFF) */
    la      t0, g_c6_adv_rx_hdr
    addi    t1, t0, 4
    and     t1, t1, t6
    li      t2, 0xCFF00000
    or      t1, t1, t2
    sw      t1, 8(s0)

    /* link_state + 12: bit29 (0x20000000) */
    li      t1, 0x20000000
    sw      t1, 12(s0)

    /* link_state + 20: bit26 (0x04000000) */
    li      t1, 0x04000000
    sw      t1, 20(s0)

    /* link_state + 28: bit25 (0x02000000) | bit20 (0x00100000) */
    li      t1, 0x02100000
    sw      t1, 28(s0)

    /* link_state + 36: BLE Advertising CRCInit = 0x00555555 */
    li      t1, 0x00555555
    sw      t1, 36(s0)

    /* link_state + 40: Coex PTI = 0x00007777 */
    li      t1, 0x00007777
    sw      t1, 40(s0)

    /* link_state + 48: BLE Advertising Access Address = 0x8E89BED6 */
    li      t1, 0x8E89BED6
    sw      t1, 48(s0)

    /* Compute start_time = now_us + 1500 us (> 0x3E8 HW prepare threshold) */
    call    c6_ble_hw_now_us
    addi    s1, a0, 1500                    /* ch37 start_us */

    /* Build 3 sch_entry structs for ch37 (freq=0), ch38 (freq=24), ch39 (freq=78) */
    la      s2, g_c6_adv_sch
    li      t6, 0x000FFFFF
    and     t5, s0, t6                      /* link_state 20-bit offset */
    li      t4, 0x00600000                  /* Legacy ADV_IND HW event type = 6 in bits[23:20]! */
    or      t5, t5, t4

    /* Entry 0: ch 37 (freq_idx = 0), next = Entry 1 */
    addi    t0, s2, 64
    and     t0, t0, t6
    li      t1, 0x00300000                  /* alloc_sch bits[21:20]=3 + TX-first ADV */
    or      t0, t0, t1
    sw      t0, 0(s2)
    sw      t5, 4(s2)                       /* 0x00600000 | link_state offset */
    sw      s1, 8(s2)                       /* start_time_us */
    addi    t2, s1, 1400                    /* end_time_us (+1400 us window for SCAN_RSP/CONN_IND) */
    sw      t2, 12(s2)
    li      t1, 0x00100000                  /* +18 u16 |= 0x0010 (Legacy ADV) -> bit20 of +16 */
    sw      t1, 16(s2)
    li      t1, ((0 << 8) | 0x11)           /* ch37 = 2402 MHz (idx 0), PTI=0x11 */
    sw      t1, 20(s2)
    li      t1, 0xFFDF7FFF                  /* r_ble_lll_mmgmt_alloc_sch HW mask! */
    sw      t1, 24(s2)
    sw      zero, 28(s2)
    sw      zero, 32(s2)
    li      t1, 0x00006000                  /* bits 13|14 = HW VALID/OWN */
    sw      t1, 40(s2)

    /* Entry 1: ch 38 (freq_idx = 24), next = Entry 2 */
    addi    s2, s2, 64
    addi    s1, s1, 2000                    /* +2000 us after ch37 */
    addi    t0, s2, 64
    and     t0, t0, t6
    li      t1, 0x00300000
    or      t0, t0, t1
    sw      t0, 0(s2)
    sw      t5, 4(s2)
    sw      s1, 8(s2)
    addi    t2, s1, 1400
    sw      t2, 12(s2)
    li      t1, 0x00100000
    sw      t1, 16(s2)
    li      t1, ((24 << 8) | 0x11)          /* ch38 = 2426 MHz (idx 24), PTI=0x11 */
    sw      t1, 20(s2)
    li      t1, 0xFFDF7FFF
    sw      t1, 24(s2)
    sw      zero, 28(s2)
    sw      zero, 32(s2)
    li      t1, 0x00006000
    sw      t1, 40(s2)

    /* Entry 2: ch 39 (freq_idx = 78), next = NULL */
    addi    s2, s2, 64
    addi    s1, s1, 2000
    li      t1, 0x00300000
    sw      t1, 0(s2)
    sw      t5, 4(s2)
    sw      s1, 8(s2)
    addi    t2, s1, 1400
    sw      t2, 12(s2)
    li      t1, 0x00100000
    sw      t1, 16(s2)
    li      t1, ((78 << 8) | 0x11)          /* ch39 = 2480 MHz (idx 78), PTI=0x11 */
    sw      t1, 20(s2)
    li      t1, 0xFFDF7FFF
    sw      t1, 24(s2)
    sw      zero, 28(s2)
    sw      zero, 32(s2)
    li      t1, 0x00006000
    sw      t1, 40(s2)

    /* Mark armed & bump diagnostic counter */
    la      t0, g_c6_ll_adv_armed
    li      t1, 1
    sw      t1, 0(t0)
    la      t0, g_c6_ll_adv_cnt
    lw      t1, 0(t0)
    addi    t1, t1, 1
    sw      t1, 0(t0)

    /* Kick HW BLE MAC scheduler on Entry 0 (ch37) */
    la      a0, g_c6_adv_sch
    call    _c6_ll_kick_hw

    lw      s2, 16(sp)
    lw      s1, 20(sp)
    lw      s0, 24(sp)
    lw      ra, 28(sp)
    addi    sp, sp, 32
    ret

/* ============================================================================
 * void c6_ll_start_adv(const u8 *adv_data, u32 adv_len,
 *                      const u8 *srsp_data, u32 srsp_len)
 *   Builds ADV_IND and SCAN_RSP TX buffers and starts 100 ms legacy advertising.
 * ============================================================================ */
    .balign 4
c6_ll_start_adv:
    addi    sp, sp, -32
    sw      ra, 28(sp)
    sw      s0, 24(sp)
    sw      s1, 20(sp)
    sw      s2, 16(sp)
    sw      s3, 12(sp)
    mv      s0, a0                          /* adv_data */
    mv      s1, a1                          /* adv_len (<=31) */
    mv      s2, a2                          /* srsp_data */
    mv      s3, a3                          /* srsp_len (<=31) */

    li      t0, 31
    bleu    s1, t0, 1f
    mv      s1, t0
1:  bleu    s3, t0, 2f
    mv      s3, t0
2:
    /* Build TX buf 0 (ADV_IND): +16=0x00 (ADV_IND, TxAdd=0, ChSel=0), +17=6+adv_len, +18..=adv_data
     * (ESP32-C6 BLE MAC HW automatically injects the 6-byte AdvA from 0x600A180C..10 before +18!) */
    la      t0, g_c6_adv_tx_buf
    sb      zero, 16(t0)                    /* PDU type 0 = ADV_IND, ChSel=0 (forces CSA#1!) */
    addi    t1, s1, 6
    sb      t1, 17(t0)                      /* wire payload len = 6 (HW AdvA) + adv_len */
    li      t3, 0
4:  bgeu    t3, s1, 5f
    add     t5, s0, t3
    lbu     t6, 0(t5)
    add     t5, t0, t3
    sb      t6, 18(t5)
    addi    t3, t3, 1
    j       4b
5:
    /* Build TX buf 1 (SCAN_RSP): +16=0x04 (SCAN_RSP, TxAdd=0), +17=6+srsp_len, +18..=srsp_data */
    la      t0, (g_c6_adv_tx_buf + 64)
    li      t1, 0x04                        /* PDU type 4 = SCAN_RSP */
    sb      t1, 16(t0)
    addi    t1, s3, 6
    sb      t1, 17(t0)
    li      t3, 0
7:  bgeu    t3, s3, 8f
    add     t5, s2, t3
    lbu     t6, 0(t5)
    add     t5, t0, t3
    sb      t6, 18(t5)
    addi    t3, t3, 1
    j       7b
8:
    /* Wire ADV_IND buf_hdr[0] and SCAN_RSP buf_hdr[1] */
    li      t6, 0x000FFFFF
    la      t0, g_c6_adv_tx_hdr
    /* hdr[0]: +0 = adv_len<<3, +4 = (hdr[1]+4)&0xFFFFF, +8 = tx_buf[0]&0xFFFFF */
    slli    t1, s1, 3
    sh      t1, 0(t0)
    sh      zero, 2(t0)
    addi    t1, t0, (16 + 4)
    and     t1, t1, t6
    sw      t1, 4(t0)
    la      t1, g_c6_adv_tx_buf
    and     t1, t1, t6
    sw      t1, 8(t0)
    sw      zero, 12(t0)

    /* hdr[1]: +0 = srsp_len<<3, +4 = 0, +8 = tx_buf[1]&0xFFFFF */
    addi    t0, t0, 16
    slli    t1, s3, 3
    sh      t1, 0(t0)
    sh      zero, 2(t0)
    sw      zero, 4(t0)
    la      t1, (g_c6_adv_tx_buf + 64)
    and     t1, t1, t6
    sw      t1, 8(t0)
    sw      zero, 12(t0)

    /* Switch LL state to ADV & kick first event immediately */
    la      t0, g_c6_ll_state
    li      t1, C6_LL_ST_ADV
    sw      t1, 0(t0)
    la      t0, g_c6_ll_adv_armed
    sw      zero, 0(t0)
    la      t0, g_c6_ll_conn_ind_pend
    sw      zero, 0(t0)
    call    c6_ble_hw_now_us
    la      t0, g_c6_ll_adv_next_us
    sw      a0, 0(t0)
    call    _c6_ll_arm_adv_event

    lw      s3, 12(sp)
    lw      s2, 16(sp)
    lw      s1, 20(sp)
    lw      s0, 24(sp)
    lw      ra, 28(sp)
    addi    sp, sp, 32
    ret

/* ============================================================================
 * void c6_ll_stop(void)
 * ============================================================================ */
    .balign 4
c6_ll_stop:
    la      t0, g_c6_ll_state
    sw      zero, 0(t0)
    la      t0, g_c6_ll_adv_armed
    sw      zero, 0(t0)
    li      t0, C6_BLE_MAC_BASE
    sw      zero, C6_BM_INT_EN0(t0)
    sw      zero, C6_BM_INT_EN1(t0)
    /* If HW scheduler is busy (0x600A1900 bit31 == 1), issue HW abort key 0xAF95 */
    li      t2, (C6_BLE_MAC_BASE + C6_BM_SCHED_CUR)
    lw      t3, 0(t2)
    bgez    t3, 1f
    li      t4, (C6_BLE_MAC_BASE + 0xB00)
    li      t5, 0xAF95
    sw      t5, 0(t4)
    li      t5, 50000
2:  lw      t3, 0(t2)
    bgez    t3, 1f
    addi    t5, t5, -1
    bnez    t5, 2b
1:  li      t1, -1
    sw      t1, C6_BM_INT_CLR0(t0)
    sw      t1, C6_BM_INT_CLR1(t0)
    ret

/* ============================================================================
 * Internal: _c6_ll_arm_conn_event(void)
 *   Arms g_c6_conn_sch + g_c6_conn_ls for the next Slave Connection Event.
 *   Called from ISR (right after previous event finishes) and on CONNECT_IND.
 * ============================================================================ */
    .balign 4
_c6_ll_arm_conn_event:
    addi    sp, sp, -32
    sw      ra, 28(sp)
    sw      s0, 24(sp)
    sw      s1, 20(sp)
    sw      s2, 16(sp)

    /* Reset all 4 connection RX buffers & chain them */
    la      s0, g_c6_conn_rx_hdr
    la      s1, g_c6_conn_rx_buf
    li      s2, 0
.Lace_rx_lp:
    li      t0, 16
    mul     t0, s2, t0
    add     a0, s0, t0
    li      t0, C6_CONN_RX_STRIDE
    mul     t0, s2, t0
    add     a1, s1, t0
    li      a2, 0
    li      t1, (C6_CONN_RX_CNT - 1)
    bgeu    s2, t1, 1f
    addi    a2, a0, 16
1:  call    _c6_ll_reset_rx_buf
    /* If RX encrypted, stamp expected 64-bit RX CCM counter (+direction bit 39 = 1).
     * Note: rx_buf[0] is the HW sentinel; rx_buf[1..4] receive packets cnt+0..cnt+3! */
    beqz    s2, 2f
    la      t0, g_c6_conn_enc_rx
    lw      t0, 0(t0)
    beqz    t0, 2f
    li      t0, C6_CONN_RX_STRIDE
    mul     t0, s2, t0
    add     t1, s1, t0
    la      t2, g_c6_conn_rx_pkt_cnt
    lw      t3, 0(t2)
    lw      t4, 4(t2)
    addi    t6, s2, -1
    add     t5, t3, t6
    sltu    t6, t5, t3
    add     t4, t4, t6
    sw      t5, 0(t1)                       /* pure 64-bit RX CCM counter (HW inserts dir bit!) */
    sw      t4, 4(t1)
2:  addi    s2, s2, 1
    li      t0, C6_CONN_RX_CNT
    bltu    s2, t0, .Lace_rx_lp

    /* Clear per-event HW status bits[19:8] & RX-slot bit27 in link_state+20
     * (matching r_ble_lll_conn_reschedule_event; PRESERVES bit26 TX_UNACKED!) */
    la      s0, g_c6_conn_ls
    lw      t0, 20(s0)
    li      t1, 0xF7F000FF
    and     t0, t0, t1
    sw      t0, 20(s0)

    /* TX descriptor chain (matches r_ble_lll_current_tx_info_get / r_ble_lll_get_txed_buffer):
     *   - If link_state+20 bit26 (TX_UNACKED) is 1 and tx_cnt > 0, HW still owns
     *     tx_hdr[head] at link_state+0 awaiting Master's ACK/retransmit on this CE!
     *     DO NOT overwrite link_state+0; just chain tx_hdr[head..tail-1].
     *   - Otherwise (bit26 == 0), place dummy empty sentinel TX buf_hdr (+0=0x0002,
     *     +8=0) at link_state+0 and chain all pending TX PDUs after it. */
    li      t6, 0x000FFFFF
    la      t0, g_c6_conn_tx_cnt
    lw      t1, 0(t0)
    la      t2, g_c6_conn_tx_in_hw
    sw      t1, 0(t2)

    lw      t4, 20(s0)
    srli    t4, t4, 26
    andi    t4, t4, 1                       /* t4 = tx_unacked */
    beqz    t4, .Lace_tx_sentinel
    beqz    t1, .Lace_tx_clr_unack
    /* Keep link_state+0 pointing at in-flight tx_hdr[head]; chain head -> head+1 -> ... */
    la      t2, g_c6_conn_tx_head
    lw      t2, 0(t2)
    li      t3, 0
    la      s1, g_c6_conn_tx_hdr
    j       .Lace_tx_ch

.Lace_tx_clr_unack:
    lw      t4, 20(s0)
    li      t5, 0xFBFFFFFF                  /* clear stale bit26 if queue empty */
    and     t4, t4, t5
    sw      t4, 20(s0)
.Lace_tx_sentinel:
    la      t0, g_c6_conn_empty_tx_hdr
    li      t4, 2
    sh      t4, 0(t0)
    sh      zero, 2(t0)
    sw      zero, 4(t0)
    sw      zero, 8(t0)
    sw      zero, 12(t0)

    /* link_state + 0 bits[19:0] = (empty_tx_hdr + 4) & 0xFFFFF (preserve SN/NESN in [31:20]) */
    addi    t4, t0, 4
    and     t4, t4, t6
    lw      t5, 0(s0)
    li      a0, 0xFFF00000
    and     t5, t5, a0
    or      t5, t5, t4
    sw      t5, 0(s0)

    beqz    t1, .Lace_rx_ptr

    la      t2, g_c6_conn_tx_head
    lw      t2, 0(t2)                       /* first idx */
    li      t3, 0                           /* i = 0 */
    la      s1, g_c6_conn_tx_hdr
    /* Point sentinel->next (empty_tx_hdr + 4) to (first_tx_hdr + 4) & 0xFFFFF */
    slli    t4, t2, 4
    add     t4, s1, t4
    addi    t4, t4, 4
    and     t4, t4, t6
    la      t0, g_c6_conn_empty_tx_hdr
    sw      t4, 4(t0)
.Lace_tx_ch:
    add     t4, t2, t3
    andi    t4, t4, (C6_CONN_TX_CNT - 1)
    slli    t5, t4, 4
    add     t5, s1, t5                      /* hdr_i */
    /* Link next ptr */
    addi    a0, t3, 1
    bgeu    a0, t1, .Lace_tx_last
    add     a1, t2, a0
    andi    a1, a1, (C6_CONN_TX_CNT - 1)
    slli    a1, a1, 4
    add     a1, s1, a1
    addi    a1, a1, 4
    and     a1, a1, t6
    sw      a1, 4(t5)
    j       .Lace_tx_nx
.Lace_tx_last:
    sw      zero, 4(t5)
.Lace_tx_nx:
    addi    t3, t3, 1
    bltu    t3, t1, .Lace_tx_ch
    j       .Lace_rx_ptr

.Lace_rx_ptr:
    /* link_state + 8: 0x0FF00000 | ((conn_rx_hdr[0] + 4) & 0xFFFFF) */
    la      t0, g_c6_conn_rx_hdr
    addi    t1, t0, 4
    and     t1, t1, t6
    lw      t2, 8(s0)
    li      t3, 0xF0000000
    and     t2, t2, t3
    li      t3, 0x0FF00000
    or      t2, t2, t3
    or      t2, t2, t1
    sw      t2, 8(s0)

    /* Program encryption enable bits in link_state+36 & 0x600A18AC (matches r_ble_lll_conn_update_link_state:
     *   bit28 = TX enc enable, bit29 = RX enc enable, 0x600A18AC bit1 = 0 when RX enc enabled!) */
    lw      t1, 36(s0)
    li      t2, 0x80FFFFFF
    and     t1, t1, t2
    li      t2, 0x80000000
    or      t1, t1, t2
    la      t2, g_c6_conn_enc_tx
    lw      t2, 0(t2)
    beqz    t2, 1f
    li      t3, 0x10000000                  /* bit28 = TX enc enable */
    or      t1, t1, t3
1:  la      t2, g_c6_conn_enc_rx
    lw      t2, 0(t2)
    la      t3, g_c6_conn_ce_rx_enc
    sw      t2, 0(t3)                       /* what this CE really decrypts with */
    beqz    t2, 2f
    li      t3, 0x20000000                  /* bit29 = RX enc enable */
    or      t1, t1, t3
    /* Clear bit1 of 0x600A18AC when RX enc enabled */
    li      t3, (C6_BLE_MAC_BASE + 0x8AC)
    lw      t4, 0(t3)
    andi    t4, t4, -3
    sw      t4, 0(t3)
    j       3f
2:  li      t3, (C6_BLE_MAC_BASE + 0x8AC)
    lw      t4, 0(t3)
    ori     t4, t4, 2
    sw      t4, 0(t3)
3:  sw      t1, 36(s0)

    /* Compute CSA#1 channel for this connection event & map to RF freq idx */
    call    _c6_ll_next_data_chan           /* a0 = data chan 0..36 */
    la      t0, .Lc6_ble_chan_freq_tbl
    add     t0, t0, a0
    lbu     s1, 0(t0)                       /* s1 = RF freq idx */

    /* Build g_c6_conn_sch (Slave CONN: sch+0 = 0x00300000, sch+4 = 0x00200000 | ls, sch+40 = 0x2000) */
    la      s2, g_c6_conn_sch
    li      t0, 0x00300000                  /* alloc_sch bits[21:20]=3, next=0 */
    sw      t0, 0(s2)
    and     t0, s0, t6
    li      t1, 0x00200000                  /* Slave CONN HW event type = 2 in bits[23:20] */
    or      t0, t0, t1
    sw      t0, 4(s2)                       /* 0x00200000 | link_state 20-bit offset */

    /* Anchor & RX window widening */
    la      t0, g_c6_conn_anchor_us
    lw      t1, 0(t0)
    la      t2, g_c6_conn_first_rx
    lw      t2, 0(t2)
    bnez    t2, .Lace_steady_win
    /* First event after CONNECT_IND: wide window = WinSize + 2500 us */
    la      t3, g_c6_conn_win_size
    lw      t3, 0(t3)
    li      t4, 2500
    add     t3, t3, t4
    addi    t4, t1, -800                    /* start slightly early */
    j       .Lace_set_times
.Lace_steady_win:
    /* Steady-state window widening (~600 us each side for robust crystal tolerance) */
    li      t3, 1400
    addi    t4, t1, -600
.Lace_set_times:
    /* Ensure start_time_us is at least now_us + 150 (never in the past) */
    li      t5, (C6_BLE_MAC_BASE + C6_BM_TIME_CUR)
    lw      t5, 0(t5)
    addi    t5, t5, 150
    sub     t6, t4, t5
    bgez    t6, 1f
    mv      t4, t5
1:  sw      t4, 8(s2)                       /* start_time_us */
    la      t5, g_c6_conn_itvl_us
    lw      t5, 0(t5)
    addi    t6, t5, -500
    sw      t6, 44(s0)                      /* link_state + 44 = interval_us - margin */
    addi    t5, t5, -1500                   /* max event end = anchor + itvl - 1.5ms */
    add     t5, t1, t5
    /* Guarantee end_time_us >= start_time_us + rx_window_us + 1000 */
    add     t6, t4, t3
    addi    t6, t6, 1000
    sub     a0, t5, t6
    bgez    a0, 2f
    mv      t5, t6
2:  sw      t5, 12(s2)                      /* end_time_us */
    li      t5, 0x00100000                  /* 1M TX/RX, bit20=1 */
    sw      t5, 16(s2)
    slli    t5, s1, 8
    ori     t5, t5, 0xFF                    /* freq_idx<<8 | PTI=0xFF (max conn priority) */
    sw      t5, 20(s2)
    li      t5, 0xFFDF7FFF                  /* only event-end IRQs (bits 15,21), mask mid-event 27,28 */
    sw      t5, 24(s2)
    sh      t3, 28(s2)                      /* +28 u16 = rx_window_us */
    li      t5, 15
    sh      t5, 30(s2)                      /* +30 u16 = 15 (max subevents / retry) */
    li      t5, 1
    sw      t5, 32(s2)                      /* +32 u16 = sm_num (1) */
    sw      zero, 36(s2)                    /* +36 = HW first-RX anchor timestamp (clear before event) */
    li      t5, 0x00006000                  /* bits 13|14 = HW VALID/OWN */
    sw      t5, 40(s2)

    /* Kick HW scheduler */
    mv      a0, s2
    call    _c6_ll_kick_hw

    lw      s2, 16(sp)
    lw      s1, 20(sp)
    lw      s0, 24(sp)
    lw      ra, 28(sp)
    addi    sp, sp, 32
    ret

/* ============================================================================
 * Internal: _c6_ll_conn_params_ok(a0 = &WinSize) -> 1 valid / 0 out of spec
 *   WinSize(1) WinOffset(2) Interval(2) Latency(2) Timeout(2): the same layout in
 *   CONNECT_IND (+19) and LL_CONNECTION_UPDATE_IND (+1). Core 5.3 Vol 6 Part B 4.5.
 *   Leaf, called from the ISR: clobbers a0, t0-t5 only.
 * ============================================================================ */
    .balign 4
_c6_ll_conn_params_ok:
    lbu     t0, 0(a0)                       /* WinSize 1..8 (1.25..10 ms) */
    addi    t0, t0, -1
    li      t1, 8
    bgeu    t0, t1, .Lcpo_bad
    lbu     t2, 3(a0)                       /* Interval 6..3200 (7.5 ms..4 s) */
    lbu     t0, 4(a0)
    slli    t0, t0, 8
    or      t2, t2, t0
    addi    t0, t2, -6
    li      t1, 3195
    bgeu    t0, t1, .Lcpo_bad
    lbu     t3, 1(a0)                       /* WinOffset 0..Interval */
    lbu     t0, 2(a0)
    slli    t0, t0, 8
    or      t3, t3, t0
    bltu    t2, t3, .Lcpo_bad
    lbu     t4, 5(a0)                       /* Latency 0..499 */
    lbu     t0, 6(a0)
    slli    t0, t0, 8
    or      t4, t4, t0
    li      t1, 500
    bgeu    t4, t1, .Lcpo_bad
    lbu     t5, 7(a0)                       /* Timeout 10..3200 (100 ms..32 s) */
    lbu     t0, 8(a0)
    slli    t0, t0, 8
    or      t5, t5, t0
    addi    t0, t5, -10
    li      t1, 3191
    bgeu    t0, t1, .Lcpo_bad
    addi    t4, t4, 1                       /* Timeout > (1 + Latency) * Interval * 2 */
    mul     t4, t4, t2
    slli    t5, t5, 2
    bgeu    t4, t5, .Lcpo_bad
    li      a0, 1
    ret
.Lcpo_bad:
    li      a0, 0
    ret

/* Internal: _c6_ll_chm_ok(a0 = 5-byte ChM) -> nonzero when at least 2 data channels are used.
 * Leaf, called from the ISR: clobbers a0, t0-t2 only. */
    .balign 4
_c6_ll_chm_ok:
    lbu     t0, 0(a0)
    lbu     t1, 1(a0)
    slli    t1, t1, 8
    or      t0, t0, t1
    lbu     t1, 2(a0)
    slli    t1, t1, 16
    or      t0, t0, t1
    lbu     t1, 3(a0)
    slli    t1, t1, 24
    or      t0, t0, t1                      /* channels 0..31 */
    lbu     t1, 4(a0)
    andi    t1, t1, 0x1F                    /* channels 32..36 */
    beqz    t0, 1f
    beqz    t1, 1f
    li      a0, 1                           /* one in each part */
    ret
1:  or      t0, t0, t1
    addi    t2, t0, -1
    and     a0, t0, t2                      /* nonzero if two or more bits are set */
    ret

/* ============================================================================
 * Internal: _c6_ll_enter_conn_from_ind(void)
 *   Parses captured 34-byte CONNECT_IND in g_c6_ll_conn_ind_buf, initializes
 *   g_c6_conn_ls & CSA#1 state, and schedules the very first connection event.
 * ============================================================================ */
    .balign 4
_c6_ll_enter_conn_from_ind:
    addi    sp, sp, -32
    sw      ra, 28(sp)
    sw      s0, 24(sp)
    sw      s1, 20(sp)

    la      s0, g_c6_ll_conn_ind_buf
    /* CONNECT_IND payload (34B):
     *   +0..5:   InitA (6B)
     *   +6..11:  AdvA (6B)
     *   +12..15: AA (u32 LE)
     *   +16..18: CRCInit (u24 LE)
     *   +19:     WinSize (u8, units of 1.25 ms)
     *   +20..21: WinOffset (u16 LE, units of 1.25 ms)
     *   +22..23: Interval (u16 LE, units of 1.25 ms)
     *   +24..25: Latency (u16 LE)
     *   +26..27: Timeout (u16 LE, units of 10 ms)
     *   +28..32: ChM (5B)
     *   +33:     Hop[4:0] | SCA[7:5] */

    /* Save peer InitA */
    la      t0, g_c6_ll_peer_addr
    li      t1, 0
    li      t2, 6
1:  add     t3, s0, t1
    lbu     t4, 0(t3)
    add     t3, t0, t1
    sb      t4, 0(t3)
    addi    t1, t1, 1
    bltu    t1, t2, 1b

    /* AA (+12..15) */
    lbu     t0, 12(s0)
    lbu     t1, 13(s0)
    slli    t1, t1, 8
    or      t0, t0, t1
    lbu     t1, 14(s0)
    slli    t1, t1, 16
    or      t0, t0, t1
    lbu     t1, 15(s0)
    slli    t1, t1, 24
    or      t0, t0, t1
    la      t2, g_c6_conn_aa
    sw      t0, 0(t2)

    /* CRCInit (+16..18) */
    lbu     t0, 16(s0)
    lbu     t1, 17(s0)
    slli    t1, t1, 8
    or      t0, t0, t1
    lbu     t1, 18(s0)
    slli    t1, t1, 16
    or      t0, t0, t1
    la      t2, g_c6_conn_crcinit
    sw      t0, 0(t2)

    /* WinSize, WinOffset, Interval (* 1250 us) */
    li      t3, 1250
    lbu     t0, 19(s0)
    mul     t0, t0, t3
    la      t2, g_c6_conn_win_size
    sw      t0, 0(t2)

    lbu     t0, 20(s0)
    lbu     t1, 21(s0)
    slli    t1, t1, 8
    or      t0, t0, t1
    mul     t0, t0, t3
    la      t2, g_c6_conn_win_off
    sw      t0, 0(t2)

    lbu     t0, 22(s0)
    lbu     t1, 23(s0)
    slli    t1, t1, 8
    or      t0, t0, t1
    mul     t0, t0, t3
    la      t2, g_c6_conn_itvl_us
    sw      t0, 0(t2)

    lbu     t0, 24(s0)
    lbu     t1, 25(s0)
    slli    t1, t1, 8
    or      t0, t0, t1
    la      t2, g_c6_conn_latency
    sw      t0, 0(t2)

    lbu     t0, 26(s0)
    lbu     t1, 27(s0)
    slli    t1, t1, 8
    or      t0, t0, t1
    li      t3, 10
    mul     t0, t0, t3
    la      t2, g_c6_conn_timeout_ms
    sw      t0, 0(t2)

    /* ChM (+28..32) */
    la      t0, g_c6_conn_chm
    li      t1, 0
    li      t2, 5
2:  add     t3, s0, t1
    lbu     t4, 28(t3)
    add     t3, t0, t1
    sb      t4, 0(t3)
    addi    t1, t1, 1
    bltu    t1, t2, 2b
    call    _c6_ll_rebuild_chm

    /* Hop (+33 bits[4:0]) */
    lbu     t0, 33(s0)
    andi    t0, t0, 0x1F
    la      t1, g_c6_conn_hop
    sw      t0, 0(t1)

    /* Reset connection counters & queues */
    la      t0, g_c6_ll_ce_cnt
    sw      zero, 0(t0)
    la      t0, g_c6_ll_rx_cnt
    sw      zero, 0(t0)
    la      t0, g_c6_conn_unmapped
    sw      zero, 0(t0)
    la      t0, g_c6_conn_event_cnt
    sw      zero, 0(t0)
    la      t0, g_c6_conn_first_rx
    sw      zero, 0(t0)
    la      t0, g_c6_conn_tx_head
    sw      zero, 0(t0)
    la      t0, g_c6_conn_tx_tail
    sw      zero, 0(t0)
    la      t0, g_c6_conn_tx_cnt
    sw      zero, 0(t0)
    la      t0, g_c6_conn_tx_in_hw
    sw      zero, 0(t0)
    la      t0, g_c6_conn_enc_rx
    sw      zero, 0(t0)
    la      t0, g_c6_conn_enc_tx
    sw      zero, 0(t0)
    la      t0, g_c6_conn_enc_state
    sw      zero, 0(t0)
    la      t0, g_c6_conn_tx_pkt_cnt
    sw      zero, 0(t0)
    sw      zero, 4(t0)
    la      t0, g_c6_conn_rx_pkt_cnt
    sw      zero, 0(t0)
    sw      zero, 4(t0)
    la      t0, g_c6_upd_conn_pend
    sw      zero, 0(t0)
    la      t0, g_c6_upd_chm_pend
    sw      zero, 0(t0)

    /* Initialize g_c6_conn_ls (112B) matching r_ble_lll_conn_reset_link_state */
    la      s1, g_c6_conn_ls
    li      t0, 0
    li      t1, 112
3:  add     t2, s1, t0
    sw      zero, 0(t2)
    addi    t0, t0, 4
    bltu    t0, t1, 3b

    /* link_state + 0: 0x9FF00000 (bit31=1, bit28=1, +2 u16 |= 0x8FF0 -> 0x9FF0) */
    li      t0, 0x9FF0
    sh      t0, 2(s1)
    /* link_state + 4: TX power level 12 (+9 dBm) @ bits[27:20], 1M rate = 0 */
    li      t0, (12 << 20)
    sw      t0, 4(s1)
    /* link_state + 12: max RX/TX MD packets per event (4 RX @ [27:24], 4 TX @ [23:20]) */
    li      t0, 0x04400000
    sw      t0, 12(s1)
    /* link_state + 36: bit31=1 | CRCInit[23:0] (matches r_ble_lll_conn_reset_link_state) */
    la      t0, g_c6_conn_crcinit
    lw      t0, 0(t0)
    li      t1, 0x80000000
    or      t0, t0, t1
    sw      t0, 36(s1)
    /* link_state + 40: Coex PTI = 0x0000C177 */
    li      t0, 0x0000C177
    sw      t0, 40(s1)
    /* link_state + 48: Access Address */
    la      t0, g_c6_conn_aa
    lw      t0, 0(t0)
    sw      t0, 48(s1)
    /* link_state + 84: byte = 15 (matches r_ble_lll_conn_reset_link_state) */
    li      t0, 15
    sb      t0, 84(s1)

    /* First anchor = CONNECT_IND_rx_end_us + 1250 + WinOffset */
    la      t0, g_c6_ll_conn_ind_ts
    lw      t1, 0(t0)
    la      t2, g_c6_conn_win_off
    lw      t2, 0(t2)
    addi    t1, t1, 1250
    add     t1, t1, t2
    la      t0, g_c6_conn_anchor_us
    sw      t1, 0(t0)

    call    hal_millis
    la      t0, g_c6_conn_last_rx_ms
    sw      a0, 0(t0)

    /* Transition state to CONN & signal host */
    la      t0, g_c6_ll_state
    li      t1, C6_LL_ST_CONN
    sw      t1, 0(t0)
    la      t0, g_c6_ll_adv_armed
    sw      zero, 0(t0)
    la      t0, g_c6_ll_conn_pend_evt
    li      t1, 1
    sw      t1, 0(t0)

    /* Arm the first Slave Connection Event in HW! */
    call    _c6_ll_arm_conn_event

    lw      s1, 20(sp)
    lw      s0, 24(sp)
    lw      ra, 28(sp)
    addi    sp, sp, 32
    ret

/* ============================================================================
 * void c6_ble_mac_isr(void)
 *   Machine External Interrupt Handler for ESP32-C6 BT_MAC (INTMTX source 4).
 *   Clears BLE MAC status registers, harvests RX buffers, and immediately
 *   reschedules the next Slave Connection Event when connected.
 * ============================================================================ */
    .balign 4
    .globl c6_ble_mac_isr
    .type c6_ble_mac_isr, @function
c6_ble_mac_isr:
    addi    sp, sp, -32
    sw      ra, 28(sp)
    sw      s0, 24(sp)
    sw      s1, 20(sp)
    sw      s2, 16(sp)
    sw      s3, 12(sp)
    sw      s4, 8(sp)

    li      s0, C6_BLE_MAC_BASE
    lw      s1, C6_BM_INT_ST0(s0)           /* 0x600A130C */
    lw      s2, C6_BM_INT_ST1(s0)           /* 0x600A131C */

    /* Clear all latched BLE MAC interrupts */
    sw      s1, C6_BM_INT_CLR0(s0)
    sw      s2, C6_BM_INT_CLR1(s0)

    /* Update diagnostic counters */
    la      t0, g_c6_ll_irq_cnt
    lw      t1, 0(t0)
    addi    t1, t1, 1
    sw      t1, 0(t0)
    la      t0, g_c6_ll_last_st0
    sw      s1, 0(t0)
    la      t0, g_c6_ll_last_st1
    sw      s2, 0(t0)

    /* Dispatch based on g_c6_ll_state */
    la      t0, g_c6_ll_state
    lw      t0, 0(t0)
    li      t1, C6_LL_ST_CONN
    beq     t0, t1, .Lisr_chk_conn
    li      t1, C6_LL_ST_ADV
    bne     t0, t1, .Lisr_done
    /* ADV is a 3-entry chain: wait until HW scheduler clears bit31 of SCHED_CUR */
    li      t0, (C6_BLE_MAC_BASE + C6_BM_SCHED_CUR)
    lw      t0, 0(t0)
    bltz    t0, .Lisr_done
    j       .Lisr_adv_end

.Lisr_chk_conn:
    /* CONN is a single sch_entry: if bit15|bit21 fired, wait briefly for SCHED_CUR bit31->0 */
    li      t0, 0x00208000
    and     t0, s1, t0
    bnez    t0, .Lisr_conn_wait
    /* Also allow poll fallback if SCHED_CUR bit31 is already 0 */
    li      t0, (C6_BLE_MAC_BASE + C6_BM_SCHED_CUR)
    lw      t0, 0(t0)
    bltz    t0, .Lisr_done
    j       .Lisr_conn_end
.Lisr_conn_wait:
    li      t0, (C6_BLE_MAC_BASE + C6_BM_SCHED_CUR)
    li      t2, 2000
1:  lw      t1, 0(t0)
    bgez    t1, .Lisr_conn_end
    addi    t2, t2, -1
    bnez    t2, 1b
    j       .Lisr_conn_end

/* --- Advertising Event End --- */
.Lisr_adv_end:
    la      t0, g_c6_ll_adv_armed
    sw      zero, 0(t0)

    /* Inspect both ADV RX buffers for a valid CONNECT_IND (type 5, len 34) */
    la      s3, g_c6_adv_rx_buf
    li      t6, 0
.Lisr_adv_rx_lp:
    lw      t0, 12(s3)
    li      t1, 0x00FFFFFF
    and     t2, t0, t1
    beq     t2, t1, .Lisr_adv_rx_nx         /* untouched sentinel -> no RX */
    /* Valid RX packet! Check CRC/err bits (bits 0,1,2,4 -> 0x17) */
    andi    t3, t2, 0x17
    bnez    t3, .Lisr_adv_rx_nx
    la      t4, g_c6_ll_rx_cnt
    lw      t5, 0(t4)
    addi    t5, t5, 1
    sw      t5, 0(t4)
    lbu     t4, 28(s3)                      /* PDU header byte 0 */
    lbu     t5, 29(s3)                      /* PDU len byte 1 */
    slli    t3, t5, 8
    or      t3, t3, t4
    la      a0, g_c6_ll_last_rx_hdr
    sw      t3, 0(a0)
    /* Is it CONNECT_IND? (type = hdr0 & 0x0F == 5, len == 34) */
    andi    t4, t4, 0x0F
    li      t3, 5
    bne     t4, t3, .Lisr_adv_rx_nx
    li      t3, 34
    bne     t5, t3, .Lisr_adv_rx_nx

    /* Capture CONNECT_IND immediately & switch to Connection! */
    la      t0, g_c6_ll_conn_ind_buf
    li      t1, 0
.Lisr_cp_ci:
    add     t2, s3, t1
    lbu     t3, 30(t2)
    add     t2, t0, t1
    sb      t3, 0(t2)
    addi    t1, t1, 1
    li      t2, 34
    bltu    t1, t2, .Lisr_cp_ci

    /* Out-of-spec parameters (e.g. a 655 s timeout) would block BLE for minutes: skip the PDU */
    la      a0, g_c6_ll_conn_ind_buf + 19
    call    _c6_ll_conn_params_ok
    beqz    a0, .Lisr_adv_rx_nx
    la      a0, g_c6_ll_conn_ind_buf + 28
    call    _c6_ll_chm_ok
    beqz    a0, .Lisr_adv_rx_nx
    la      t0, g_c6_ll_conn_ind_buf
    lbu     t0, 33(t0)
    andi    t0, t0, 0x1F                    /* Hop 5..16 */
    addi    t0, t0, -5
    li      t1, 12
    bgeu    t0, t1, .Lisr_adv_rx_nx

    /* Record Peer TxAdd bit (hdr0 bit 6) at peer_addr+6 */
    lbu     t4, 28(s3)
    srli    t4, t4, 6
    andi    t4, t4, 1
    la      t0, g_c6_ll_peer_addr
    sb      t4, 6(t0)

    /* Capture exact HW RX timestamp from rx_buf+16 (add ~312 us to end of 44B CONNECT_IND) */
    lw      a0, 16(s3)
    addi    a0, a0, 312
    la      t0, g_c6_ll_conn_ind_ts
    sw      a0, 0(t0)
    call    _c6_ll_enter_conn_from_ind
    j       .Lisr_done

.Lisr_adv_rx_nx:
    addi    s3, s3, 96
    addi    t6, t6, 1
    li      t0, 4
    bltu    t6, t0, .Lisr_adv_rx_lp
    j       .Lisr_done

/* --- Slave Connection Event End --- */
.Lisr_conn_end:
    la      t0, g_c6_ll_ce_cnt
    lw      t1, 0(t0)
    addi    t1, t1, 1
    sw      t1, 0(t0)

    /* 1. Harvest all valid RX packets from g_c6_conn_rx_buf[0..C6_CONN_RX_CNT-1] */
    la      s3, g_c6_conn_rx_buf
    li      s4, 0                           /* idx = 0..4 (callee-saved across _c6_ll_push_host_rx!) */
    li      s2, 0                           /* got_valid_rx = 0 */
    li      s1, 0                           /* first_valid_rx_ts (1 MHz us) */
.Lisr_crx_lp:
    lw      t0, 12(s3)
    li      t1, 0x00FFFFFF
    and     t2, t0, t1
    beq     t2, t1, .Lisr_crx_nx            /* sentinel untouched -> check remaining slots too */
    la      t4, g_c6_ll_last_rx_hdr
    sw      t0, 0(t4)                       /* record raw RX status word for diag */
    andi    t3, t2, 0x37                    /* bits 0=CRC, 1=err, 2=sync, 4=len, 5=MIC error */
    bnez    t3, .Lisr_crx_nx
    bnez    s2, 1f
    lw      s1, 16(s3)                      /* capture exact HW RX timestamp from FIRST valid RX slot! */
1:  li      s2, 1
    la      t4, g_c6_ll_rx_cnt
    lw      t5, 0(t4)
    addi    t5, t5, 1
    sw      t5, 0(t4)

    /* Advance RX CCM packet counter if encrypted & non-empty PDU */
    lbu     a0, 28(s3)                      /* hdr0 */
    lbu     a2, 29(s3)                      /* len */
    andi    t3, a0, 3                       /* llid: 1=cont/empty, 2=start, 3=LLCP */
    la      t4, g_c6_conn_enc_rx
    lw      t4, 0(t4)
    beqz    t4, .Lisr_crx_no_mic
    beqz    a2, .Lisr_crx_no_mic
    /* Subtract 4-byte MIC if len >= 4 (HW may strip or retain MIC; check len) */
    la      t4, g_c6_conn_rx_pkt_cnt
    lw      t5, 0(t4)
    addi    t5, t5, 1
    sw      t5, 0(t4)
    bnez    t5, .Lisr_crx_no_mic
    lw      t5, 4(t4)
    addi    t5, t5, 1
    sw      t5, 4(t4)
.Lisr_crx_no_mic:
    /* Ignore empty PDUs (len == 0) */
    beqz    a2, .Lisr_crx_nx
    mv      a0, t3                          /* llid */
    addi    a1, s3, 30                      /* payload ptr */
    call    _c6_ll_push_host_rx

.Lisr_crx_nx:
    addi    s3, s3, C6_CONN_RX_STRIDE
    addi    s4, s4, 1
    li      t0, C6_CONN_RX_CNT
    bltu    s4, t0, .Lisr_crx_lp
.Lisr_crx_done:

    /* 2. Consume TX PDUs that HW actually transmitted & got ACKed!
     *    Matches r_ble_lll_current_tx_info_get / r_ble_lll_get_txed_buffer:
     *      - Every slot strictly before link_state+0[19:0] was 100% ACKed.
     *      - The slot AT link_state+0[19:0] was ACKed ONLY if link_state+20 bit26 == 0.
     *        If bit26 == 1, it is still in-flight (awaiting Master's ACK on next CE)
     *        so we MUST keep it at tx_head for HW retransmit/ACK matching! */
    la      t0, g_c6_conn_tx_in_hw
    lw      t1, 0(t0)
    beqz    t1, .Lisr_tx_done
    la      a5, g_c6_conn_ls
    lw      t2, 0(a5)
    li      t3, 0x000FFFFF
    and     t2, t2, t3                      /* current HW TX desc offset */
    lw      a6, 20(a5)
    srli    a6, a6, 26
    andi    a6, a6, 1                       /* a6 = 1 if current HW TX desc still UNACKED */
    la      t4, g_c6_conn_empty_tx_hdr
    addi    t4, t4, 4
    and     t4, t4, t3
    beq     t2, t4, .Lisr_tx_clear          /* still at sentinel -> 0 ACKed */
    la      t4, g_c6_conn_tx_head
    lw      t5, 0(t4)
    la      t6, g_c6_conn_tx_cnt
    lw      a0, 0(t6)
    la      a1, g_c6_conn_tx_hdr
.Lisr_tx_adv:
    beqz    t1, .Lisr_tx_save
    slli    a2, t5, 4
    add     a2, a1, a2
    addi    a2, a2, 4
    and     a2, a2, t3
    bne     a2, t2, .Lisr_tx_do_pop         /* strictly before HW ptr -> definitely ACKed */
    bnez    a6, .Lisr_tx_save               /* AT HW ptr & bit26==1 -> still UNACKED, keep! */
.Lisr_tx_do_pop:
    /* Slot t5 was transmitted & ACKed! Advance head & TX CCM counter if encrypted */
    addi    t5, t5, 1
    andi    t5, t5, (C6_CONN_TX_CNT - 1)
    addi    a0, a0, -1
    addi    t1, t1, -1
    la      a3, g_c6_conn_enc_tx
    lw      a3, 0(a3)
    beqz    a3, .Lisr_tx_chk_end
    la      a3, g_c6_conn_tx_pkt_cnt
    lw      a4, 0(a3)
    addi    a4, a4, 1
    sw      a4, 0(a3)
    bnez    a4, .Lisr_tx_chk_end
    lw      a4, 4(a3)
    addi    a4, a4, 1
    sw      a4, 4(a3)
.Lisr_tx_chk_end:
    beq     a2, t2, .Lisr_tx_save           /* reached last ACKed slot -> stop */
    j       .Lisr_tx_adv
.Lisr_tx_save:
    sw      t5, 0(t4)
    sw      a0, 0(t6)
.Lisr_tx_clear:
    la      t0, g_c6_conn_tx_in_hw
    sw      zero, 0(t0)
.Lisr_tx_done:

    /* 3. Update first_rx, anchor clock lock, & last_rx_ms if valid master PDU received */
    beqz    s2, .Lisr_adv_anchor
    /* Prefer HW dedicated first-RX timestamp at sch_entry+36 (never overwritten by
     * multi-packet Empty PDUs in the same CE!). Fallback to s1 only on 1-RX CEs. */
    la      t0, g_c6_conn_sch
    lw      t1, 36(t0)
    bnez    t1, .Lisr_got_ts
    la      t0, g_c6_conn_ls
    lw      t2, 20(t0)
    srli    t2, t2, 8
    andi    t2, t2, 0xFF                    /* hw_rx_cnt in this CE */
    li      t3, 1
    bne     t2, t3, .Lisr_skip_lock
    mv      t1, s1
.Lisr_got_ts:
    addi    t1, t1, -40                     /* -40 us AA offset */
    la      t2, g_c6_conn_first_rx
    lw      t3, 0(t2)
    la      t0, g_c6_conn_anchor_us
    beqz    t3, .Lisr_do_lock               /* first valid RX -> always lock */
    /* Steady-state sanity guard: ignore impossible >400 us anchor jumps */
    lw      t4, 0(t0)
    sub     t5, t1, t4
    li      t6, 400
    bgt     t5, t6, .Lisr_skip_lock
    li      t6, -400
    blt     t5, t6, .Lisr_skip_lock
.Lisr_do_lock:
    sw      t1, 0(t0)
    li      t1, 1
    sw      t1, 0(t2)
.Lisr_skip_lock:
    call    hal_millis
    la      t0, g_c6_conn_last_rx_ms
    sw      a0, 0(t0)

    /* 4. Advance connEventCounter, apply pending Instant updates, advance anchor */
.Lisr_adv_anchor:
    la      t0, g_c6_conn_event_cnt
    lw      t1, 0(t0)
    addi    t1, t1, 1
    li      t2, 0xFFFF
    and     t1, t1, t2
    sw      t1, 0(t0)

    /* Pending LL_CHANNEL_MAP_IND at instant? */
    la      t2, g_c6_upd_chm_pend
    lw      t3, 0(t2)
    beqz    t3, .Lisr_chk_cupd
    la      t3, g_c6_upd_chm_inst
    lw      t3, 0(t3)
    bne     t1, t3, .Lisr_chk_cupd
    sw      zero, 0(t2)
    la      t3, g_c6_upd_chm_new
    la      t4, g_c6_conn_chm
    lw      t5, 0(t3)
    sw      t5, 0(t4)
    lbu     t5, 4(t3)
    sb      t5, 4(t4)
    call    _c6_ll_rebuild_chm

.Lisr_chk_cupd:
    /* Advance anchor += interval_us */
    la      t0, g_c6_conn_anchor_us
    lw      t2, 0(t0)
    la      t3, g_c6_conn_itvl_us
    lw      t3, 0(t3)
    add     t2, t2, t3

    /* Pending LL_CONNECTION_UPDATE_IND at instant? */
    la      t4, g_c6_upd_conn_pend
    lw      t5, 0(t4)
    beqz    t5, .Lisr_store_anchor
    la      t5, g_c6_upd_conn_inst
    lw      t5, 0(t5)
    bne     t1, t5, .Lisr_store_anchor
    sw      zero, 0(t4)
    la      t5, g_c6_upd_conn_win_off
    lw      t5, 0(t5)
    add     t2, t2, t5
    la      t5, g_c6_upd_conn_itvl_us
    lw      t5, 0(t5)
    la      t6, g_c6_conn_itvl_us
    sw      t5, 0(t6)
    la      t5, g_c6_upd_conn_lat
    lw      t5, 0(t5)
    la      t6, g_c6_conn_latency
    sw      t5, 0(t6)
    la      t5, g_c6_upd_conn_tmo_ms
    lw      t5, 0(t5)
    la      t6, g_c6_conn_timeout_ms
    sw      t5, 0(t6)
    la      t5, g_c6_conn_first_rx
    sw      zero, 0(t5)                     /* widen RX window for updated instant */
    la      t5, g_c6_upd_conn_win_sz
    lw      t5, 0(t5)
    la      t6, g_c6_conn_win_size
    sw      t5, 0(t6)

.Lisr_store_anchor:
    sw      t2, 0(t0)

    /* Arm next connection event right here in ISR! */
    call    _c6_ll_arm_conn_event

.Lisr_done:
    lw      s4, 8(sp)
    lw      s3, 12(sp)
    lw      s2, 16(sp)
    lw      s1, 20(sp)
    lw      s0, 24(sp)
    lw      ra, 28(sp)
    addi    sp, sp, 32
    ret
    .size c6_ble_mac_isr, .-c6_ble_mac_isr

/* ============================================================================
 * i32 c6_ll_tx_l2cap_pdu(u32 llid, const u8 *data, u32 len)
 *   Enqueues a Data Channel PDU (llid=1 cont, 2 start, 3 LLCP, len <= 27) into
 *   the connection TX ring. Returns 1=queued, 0=full/disconnected.
 * ============================================================================ */
    .balign 4
c6_ll_tx_l2cap_pdu:
    /* Disable MIE briefly to protect TX ring tail/cnt against ISR */
    csrci   mstatus, 8

    la      t0, g_c6_ll_state
    lw      t0, 0(t0)
    li      t1, C6_LL_ST_CONN
    bne     t0, t1, .Ltxp_fail

    la      t0, g_c6_conn_tx_cnt
    lw      t1, 0(t0)
    li      t2, C6_CONN_TX_CNT
    bgeu    t1, t2, .Ltxp_fail

    la      t2, g_c6_conn_tx_tail
    lw      t3, 0(t2)                       /* slot idx */

    /* Data buffer address = g_c6_conn_tx_buf + slot * 64 */
    li      t4, C6_CONN_TX_STRIDE
    mul     t4, t3, t4
    la      t5, g_c6_conn_tx_buf
    add     t5, t5, t4

    /* Stamp 64-bit TX CCM counter (+0..7, direction bit39 = 0 for Slave->Master) */
    la      t4, g_c6_conn_tx_pkt_cnt
    lw      t6, 0(t4)
    lw      a4, 4(t4)
    add     t6, t6, t1                      /* offset by queued count */
    sltu    a5, t6, t1
    add     a4, a4, a5
    sw      t6, 0(t5)
    sw      a4, 4(t5)

    /* PDU header @ +16, len @ +17, payload @ +18.. */
    andi    a0, a0, 3
    sb      a0, 16(t5)
    sb      a2, 17(t5)
    li      t4, 0
1:  bgeu    t4, a2, 2f
    add     t6, a1, t4
    lbu     t6, 0(t6)
    add     a4, t5, t4
    sb      t6, 18(a4)
    addi    t4, t4, 1
    j       1b
2:
    /* Populate buf_hdr[slot]: +0 u16 = (len<<3) | 2 (complete) | (llid==3 ? 4 : 0) */
    slli    t4, t3, 4
    la      t6, g_c6_conn_tx_hdr
    add     t6, t6, t4
    slli    a4, a2, 3
    ori     a4, a4, 2
    li      a5, 3
    bne     a0, a5, 3f
    ori     a4, a4, 4
3:  sh      a4, 0(t6)
    sh      zero, 2(t6)
    sw      zero, 4(t6)
    li      a4, 0x000FFFFF
    and     a5, t5, a4
    sw      a5, 8(t6)
    sw      zero, 12(t6)

    /* Advance tail & cnt */
    addi    t3, t3, 1
    andi    t3, t3, (C6_CONN_TX_CNT - 1)
    sw      t3, 0(t2)
    addi    t1, t1, 1
    sw      t1, 0(t0)

    csrsi   mstatus, 8
    li      a0, 1
    ret

.Ltxp_fail:
    csrsi   mstatus, 8
    li      a0, 0
    ret

/* ============================================================================
 * Internal: _c6_ll_handle_llcp(const u8 *pdu, u32 len, u32 rx_encrypted)
 *   Handles received LLCP Control PDUs (LLID=3) in main-loop poll context.
 * ============================================================================ */
    .balign 4
_c6_ll_handle_llcp:
    addi    sp, sp, -48
    sw      ra, 44(sp)
    sw      s0, 40(sp)
    sw      s1, 36(sp)
    mv      s0, a0
    mv      s1, a1
    beqz    s1, .Lllcp_ret

    lbu     t0, 0(s0)                       /* opcode */

    /* LL_TERMINATE_IND (0x02) -> disconnect cleanly */
    li      t1, LL_OP_TERM_IND
    beq     t0, t1, .Lllcp_term

    /* LL_VERSION_IND (0x0C) -> reply LL_VERSION_IND (BLE 5.0, Espressif 0x02E5) */
    li      t1, LL_OP_VERSION_IND
    beq     t0, t1, .Lllcp_ver

    /* LL_FEATURE_REQ (0x08) -> reply LL_FEATURE_RSP (LE Encryption bit0 = 1) */
    li      t1, LL_OP_FEATURE_REQ
    beq     t0, t1, .Lllcp_feat

    /* LL_PING_REQ (0x12) -> reply LL_PING_RSP (0x13) */
    li      t1, LL_OP_PING_REQ
    beq     t0, t1, .Lllcp_ping

    /* LL_LENGTH_REQ (0x14) -> reply LL_LENGTH_RSP (27B / 328us) */
    li      t1, LL_OP_LENGTH_REQ
    beq     t0, t1, .Lllcp_len

    /* LL_CONNECTION_UPDATE_IND (0x00) -> latch pending update at Instant */
    li      t1, LL_OP_CONN_UPD_IND
    beq     t0, t1, .Lllcp_cupd

    /* LL_CHANNEL_MAP_IND (0x01) -> latch pending ChM at Instant */
    li      t1, LL_OP_CHMAP_IND
    beq     t0, t1, .Lllcp_chm

    /* LL_ENC_REQ (0x03) -> compute Session Key & send LL_ENC_RSP + LL_START_ENC_REQ */
    li      t1, LL_OP_ENC_REQ
    beq     t0, t1, .Lllcp_enc_req

    /* LL_START_ENC_RSP (0x06) -> send LL_START_ENC_RSP & mark encrypted */
    li      t1, LL_OP_START_ENC_RSP
    beq     t0, t1, .Lllcp_start_enc_rsp

    /* LL_FEATURE_RSP / LL_UNKNOWN_RSP / LL_REJECT_IND: ignore */
    li      t1, LL_OP_FEATURE_RSP
    beq     t0, t1, .Lllcp_ret
    li      t1, LL_OP_UNKNOWN_RSP
    beq     t0, t1, .Lllcp_ret
    li      t1, LL_OP_REJECT_IND
    beq     t0, t1, .Lllcp_ret

    /* All other LLCP opcodes -> LL_UNKNOWN_RSP (0x07, opcode) */
    li      t1, LL_OP_UNKNOWN_RSP
    sb      t1, 0(sp)
    sb      t0, 1(sp)
    li      a0, 3
    mv      a1, sp
    li      a2, 2
    call    c6_ll_tx_l2cap_pdu
    j       .Lllcp_ret

.Lllcp_term:
    call    c6_ll_stop
    la      t0, g_c6_ll_disc_pend
    li      t1, 1
    sw      t1, 0(t0)
    j       .Lllcp_ret

.Lllcp_ver:
    li      t1, LL_OP_VERSION_IND
    sb      t1, 0(sp)
    li      t1, 0x09                        /* VersNr = 0x09 (BLE 5.0) */
    sb      t1, 1(sp)
    li      t1, 0xE5                        /* CompId = 0x02E5 (Espressif) */
    sb      t1, 2(sp)
    li      t1, 0x02
    sb      t1, 3(sp)
    li      t1, 0x01                        /* SubVersNr = 0x0001 */
    sb      t1, 4(sp)
    sb      zero, 5(sp)
    li      a0, 3
    mv      a1, sp
    li      a2, 6
    call    c6_ll_tx_l2cap_pdu
    j       .Lllcp_ret

.Lllcp_feat:
    li      t1, LL_OP_FEATURE_RSP
    sb      t1, 0(sp)
    li      t1, 0x01                        /* Bit 0: LE Encryption only (cleanest interop!) */
    sb      t1, 1(sp)
    sb      zero, 2(sp)
    sb      zero, 3(sp)
    sb      zero, 4(sp)
    sb      zero, 5(sp)
    sb      zero, 6(sp)
    sb      zero, 7(sp)
    sb      zero, 8(sp)
    li      a0, 3
    mv      a1, sp
    li      a2, 9
    call    c6_ll_tx_l2cap_pdu
    j       .Lllcp_ret

.Lllcp_ping:
    li      t1, LL_OP_PING_RSP
    sb      t1, 0(sp)
    li      a0, 3
    mv      a1, sp
    li      a2, 1
    call    c6_ll_tx_l2cap_pdu
    j       .Lllcp_ret

.Lllcp_len:
    /* Reply LL_LENGTH_RSP (0x15): maxRxOctets=27, maxRxTime=328, maxTxOctets=27, maxTxTime=328 */
    li      t1, LL_OP_LENGTH_RSP
    sb      t1, 0(sp)
    li      t1, 27
    sb      t1, 1(sp)
    sb      zero, 2(sp)
    li      t1, 0x48                        /* 328 = 0x0148 */
    sb      t1, 3(sp)
    li      t1, 0x01
    sb      t1, 4(sp)
    li      t1, 27
    sb      t1, 5(sp)
    sb      zero, 6(sp)
    li      t1, 0x48
    sb      t1, 7(sp)
    li      t1, 0x01
    sb      t1, 8(sp)
    li      a0, 3
    mv      a1, sp
    li      a2, 9
    call    c6_ll_tx_l2cap_pdu
    j       .Lllcp_ret

.Lllcp_cupd:
    li      t1, 12
    bltu    s1, t1, .Lllcp_ret
    addi    a0, s0, 1
    call    _c6_ll_conn_params_ok
    beqz    a0, .Lllcp_term                 /* the peer switches at Instant anyway: drop the link */
    li      t3, 1250
    lbu     t0, 1(s0)
    mul     t0, t0, t3
    la      t2, g_c6_upd_conn_win_sz
    sw      t0, 0(t2)
    lbu     t0, 2(s0)
    lbu     t1, 3(s0)
    slli    t1, t1, 8
    or      t0, t0, t1
    mul     t0, t0, t3
    la      t2, g_c6_upd_conn_win_off
    sw      t0, 0(t2)
    lbu     t0, 4(s0)
    lbu     t1, 5(s0)
    slli    t1, t1, 8
    or      t0, t0, t1
    mul     t0, t0, t3
    la      t2, g_c6_upd_conn_itvl_us
    sw      t0, 0(t2)
    lbu     t0, 6(s0)
    lbu     t1, 7(s0)
    slli    t1, t1, 8
    or      t0, t0, t1
    la      t2, g_c6_upd_conn_lat
    sw      t0, 0(t2)
    lbu     t0, 8(s0)
    lbu     t1, 9(s0)
    slli    t1, t1, 8
    or      t0, t0, t1
    li      t3, 10
    mul     t0, t0, t3
    la      t2, g_c6_upd_conn_tmo_ms
    sw      t0, 0(t2)
    lbu     t0, 10(s0)
    lbu     t1, 11(s0)
    slli    t1, t1, 8
    or      t0, t0, t1
    la      t2, g_c6_upd_conn_inst
    sw      t0, 0(t2)
    la      t2, g_c6_upd_conn_pend
    li      t0, 1
    sw      t0, 0(t2)
    j       .Lllcp_ret

.Lllcp_chm:
    li      t1, 8
    bltu    s1, t1, .Lllcp_ret
    addi    a0, s0, 1
    call    _c6_ll_chm_ok
    beqz    a0, .Lllcp_term
    la      t0, g_c6_upd_chm_new
    li      t1, 0
    li      t2, 5
1:  add     t3, s0, t1
    lbu     t4, 1(t3)
    add     t3, t0, t1
    sb      t4, 0(t3)
    addi    t1, t1, 1
    bltu    t1, t2, 1b
    lbu     t0, 6(s0)
    lbu     t1, 7(s0)
    slli    t1, t1, 8
    or      t0, t0, t1
    la      t2, g_c6_upd_chm_inst
    sw      t0, 0(t2)
    la      t2, g_c6_upd_chm_pend
    li      t0, 1
    sw      t0, 0(t2)
    j       .Lllcp_ret

.Lllcp_enc_req:
    /* LL_ENC_REQ (23B): +0=0x03, +1..8=Rand(8), +9..10=EDIV(2), +11..18=SKDm(8), +19..22=IVm(4) */
    li      t1, 23
    bltu    s1, t1, .Lllcp_ret
    /* Check if we have a valid LTK (from SMP or bond) */
    la      t0, g_c6_conn_ltk_valid
    lw      t0, 0(t0)
    bnez    t0, .Lllcp_enc_ok
    /* No key -> LL_REJECT_IND (0x0D, err=0x06 PIN or Key Missing) */
    li      t1, LL_OP_REJECT_IND
    sb      t1, 0(sp)
    li      t1, 0x06
    sb      t1, 1(sp)
    li      a0, 3
    mv      a1, sp
    li      a2, 2
    call    c6_ll_tx_l2cap_pdu
    j       .Lllcp_ret

.Lllcp_enc_ok:
    /* Copy SKDm (+11..18) -> g_c6_conn_skd[0..7], IVm (+19..22) -> g_c6_conn_iv[0..3] */
    la      t0, g_c6_conn_skd
    li      t1, 0
    li      t2, 8
1:  add     t3, s0, t1
    lbu     t4, 11(t3)
    add     t3, t0, t1
    sb      t4, 0(t3)
    addi    t1, t1, 1
    bltu    t1, t2, 1b
    la      t0, g_c6_conn_iv
    li      t1, 0
    li      t2, 4
2:  add     t3, s0, t1
    lbu     t4, 19(t3)
    add     t3, t0, t1
    sb      t4, 0(t3)
    addi    t1, t1, 1
    bltu    t1, t2, 2b

    /* Generate random SKDs (8B -> skd+8) and IVs (4B -> iv+4) via TRNG */
    la      a0, (g_c6_conn_skd + 8)
    li      a1, 8
    call    hal_rng_fill
    la      a0, (g_c6_conn_iv + 4)
    li      a1, 4
    call    hal_rng_fill

    /* Compute BLE Session Key: SK = AES128_E(rev(LTK), rev(SKDm||SKDs)) reversed back to LE */
    /* Reverse LTK (air LE -> AES BE) into sp+0..15, reverse SKD into g_c6_conn_sk[0..15] */
    la      t0, g_c6_conn_ltk
    la      t1, g_c6_conn_skd
    la      a3, g_c6_conn_sk
    li      t2, 0
    li      t3, 16
3:  li      t4, 15
    sub     t4, t4, t2
    add     t5, t0, t4
    lbu     t6, 0(t5)
    add     t5, sp, t2
    sb      t6, 0(t5)
    add     t5, t1, t4
    lbu     t6, 0(t5)
    add     t5, a3, t2
    sb      t6, 0(t5)
    addi    t2, t2, 1
    bltu    t2, t3, 3b

    mv      a0, sp                          /* key16 (BE) */
    la      a1, g_c6_aes_rk                 /* rk176 */
    call    mc_aes128_expand_key
    la      a0, g_c6_aes_rk                 /* rk176 */
    la      a1, g_c6_conn_sk                /* in/out block16 (BE) */
    call    mc_aes128_encrypt_block

    /* ESP32-C6 BLE MAC HW takes SK in MSB-first (BE) at link_state+52 (direct AES-128 output,
     * matching r_ble_hw_encrypt_block -> r_ble_lll_conn_update_link_state) and IV at +28! */
    la      t0, g_c6_conn_ls
    la      t1, g_c6_conn_sk
    li      t2, 0
    li      t3, 16
5:  add     t4, t1, t2
    lbu     t5, 0(t4)
    add     t4, t0, t2
    sb      t5, 52(t4)                      /* link_state + 52 = SK[16] (BE) */
    addi    t2, t2, 1
    bltu    t2, t3, 5b

    la      t1, g_c6_conn_iv
    li      t2, 0
    li      t3, 8
6:  add     t4, t1, t2
    lbu     t5, 0(t4)
    add     t4, t0, t2
    sb      t5, 28(t4)                      /* link_state + 28 = IV[8] */
    addi    t2, t2, 1
    bltu    t2, t3, 6b

    /* Send LL_ENC_RSP (13B: 0x04 + SKDs[8] + IVs[4]) UNENCRYPTED */
    li      t1, LL_OP_ENC_RSP
    sb      t1, 0(sp)
    la      t0, (g_c6_conn_skd + 8)
    li      t1, 0
    li      t2, 8
7:  add     t3, t0, t1
    lbu     t4, 0(t3)
    add     t3, sp, t1
    sb      t4, 1(t3)
    addi    t1, t1, 1
    bltu    t1, t2, 7b
    la      t0, (g_c6_conn_iv + 4)
    li      t1, 0
    li      t2, 4
8:  add     t3, t0, t1
    lbu     t4, 0(t3)
    add     t3, sp, t1
    sb      t4, 9(t3)
    addi    t1, t1, 1
    bltu    t1, t2, 8b

    li      a0, 3
    mv      a1, sp
    li      a2, 13
    call    c6_ll_tx_l2cap_pdu

    /* Reset CCM counters, enable RX encryption, send LL_START_ENC_REQ (0x05) */
    la      t0, g_c6_conn_tx_pkt_cnt
    sw      zero, 0(t0)
    sw      zero, 4(t0)
    la      t0, g_c6_conn_rx_pkt_cnt
    sw      zero, 0(t0)
    sw      zero, 4(t0)
    la      t0, g_c6_conn_enc_rx
    li      t1, 1
    sw      t1, 0(t0)
    la      t0, g_c6_conn_enc_state
    sw      t1, 0(t0)

    li      t1, LL_OP_START_ENC_REQ
    sb      t1, 0(sp)
    li      a0, 3
    mv      a1, sp
    li      a2, 1
    call    c6_ll_tx_l2cap_pdu
    j       .Lllcp_ret

.Lllcp_start_enc_rsp:
    /* This PDU unlocks ATT, so it proves nothing unless we asked for it (enc_state == 1 is
     * only reachable from LL_ENC_REQ with a valid LTK) and HW decrypted it with that LTK. */
    la      t0, g_c6_conn_enc_state
    lw      t0, 0(t0)
    li      t1, 1
    bne     t0, t1, .Lllcp_ret              /* unsolicited or repeated -> ignore */
    beqz    a2, .Lllcp_term                 /* plaintext during encryption start -> drop link */
    /* Master sent encrypted LL_START_ENC_RSP -> enable TX encryption & reply LL_START_ENC_RSP! */
    la      t0, g_c6_conn_enc_tx
    li      t1, 1
    sw      t1, 0(t0)
    la      t0, g_c6_conn_enc_state
    li      t1, 2
    sw      t1, 0(t0)
    li      t1, LL_OP_START_ENC_RSP
    sb      t1, 0(sp)
    li      a0, 3
    mv      a1, sp
    li      a2, 1
    call    c6_ll_tx_l2cap_pdu
    la      t0, g_c6_ll_enc_pend_evt
    li      t1, 1
    sw      t1, 0(t0)

.Lllcp_ret:
    lw      s1, 36(sp)
    lw      s0, 40(sp)
    lw      ra, 44(sp)
    addi    sp, sp, 48
    ret

/* ============================================================================
 * void c6_ll_poll(u32 now_ms)
 *   Drains ISR->Poll RX ring (LLCP & L2CAP), re-arms 100 ms ADV chain when idle,
 *   and enforces connection supervision timeout.
 * ============================================================================ */
    .balign 4
c6_ll_poll:
    addi    sp, sp, -32
    sw      ra, 28(sp)
    sw      s0, 24(sp)
    sw      s1, 20(sp)
    mv      s0, a0                          /* now_ms */

    /* 1. Drain RX PDU ring (LLCP -> _c6_ll_handle_llcp, L2CAP -> _c6_host_on_l2cap_frag) */
.Llp_rx_loop:
    la      t0, g_c6_ll_rxq_head
    lw      t1, 0(t0)
    la      t2, g_c6_ll_rxq_tail
    lw      t2, 0(t2)
    beq     t1, t2, .Llp_rx_done

    li      t3, C6_HOST_RXQ_STRIDE
    mul     t3, t1, t3
    la      s1, g_c6_ll_rxq_buf
    add     s1, s1, t3

    lbu     a0, 0(s1)                       /* llid */
    lbu     a2, 1(s1)                       /* len */
    addi    a1, s1, 4                       /* payload */

    addi    t1, t1, 1
    andi    t1, t1, (C6_HOST_RXQ_CNT - 1)
    sw      t1, 0(t0)

    li      t4, 3
    beq     a0, t4, .Llp_do_llcp
    /* Data PDU (llid 1 or 2) -> host L2CAP reassembly */
    call    _c6_host_on_l2cap_frag
    j       .Llp_rx_loop
.Llp_do_llcp:
    mv      a0, a1
    mv      a1, a2
    lbu     a2, 2(s1)                       /* received encrypted? */
    call    _c6_ll_handle_llcp
    j       .Llp_rx_loop
.Llp_rx_done:

    /* 2. State-specific maintenance */
    la      t0, g_c6_ll_state
    lw      t0, 0(t0)
    li      t1, C6_LL_ST_ADV
    beq     t0, t1, .Llp_chk_adv
    li      t1, C6_LL_ST_CONN
    beq     t0, t1, .Llp_chk_conn
    j       .Llp_ret

.Llp_chk_adv:
    /* Re-arm next 3-channel ADV event every 100 ms (100,000 us) */
    la      t0, g_c6_ll_adv_armed
    lw      t1, 0(t0)
    bnez    t1, .Llp_adv_check_stuck
    call    c6_ble_hw_now_us
    la      t2, g_c6_ll_adv_next_us
    lw      t3, 0(t2)
    sub     t4, a0, t3
    bltz    t4, .Llp_ret                    /* not yet time */
    li      t5, 30000                       /* 30 ms fast connectable ADV interval */
    add     t5, a0, t5
    sw      t5, 0(t2)
    call    _c6_ll_arm_adv_event
    j       .Llp_ret

.Llp_adv_check_stuck:
    /* Fallback: if HW scheduler already finished (bit31==0) without IRQ, harvest & clear */
    li      t0, (C6_BLE_MAC_BASE + C6_BM_SCHED_CUR)
    lw      t1, 0(t0)
    bltz    t1, .Llp_ret
    call    c6_ble_mac_isr
    j       .Llp_ret

.Llp_chk_conn:
    /* Fallback: if single CONN sch_entry already finished (bit13==0 & SCHED_CUR>=0) without IRQ */
    li      t0, (C6_BLE_MAC_BASE + C6_BM_SCHED_CUR)
    lw      t1, 0(t0)
    bltz    t1, .Llp_chk_tmo
    la      t0, g_c6_conn_sch
    lw      t1, 40(t0)
    li      t2, 0x2000
    and     t1, t1, t2
    bnez    t1, .Llp_chk_tmo
    csrci   mstatus, 8
    call    c6_ble_mac_isr
    csrsi   mstatus, 8
.Llp_chk_tmo:
    /* Check supervision timeout (guard against ISR advancing last_rx_ms while polling!) */
    call    hal_millis
    la      t0, g_c6_conn_last_rx_ms
    lw      t1, 0(t0)
    sub     t2, a0, t1
    bltz    t2, .Llp_ret
    la      t3, g_c6_conn_timeout_ms
    lw      t3, 0(t3)
    li      t4, 2000
    bgeu    t3, t4, 1f
    mv      t3, t4
1:  bltu    t2, t3, .Llp_ret
    /* Supervision timeout -> disconnect! */
    call    c6_ll_stop
    la      t0, g_c6_ll_disc_pend
    li      t1, 1
    sw      t1, 0(t0)

.Llp_ret:
    lw      s1, 20(sp)
    lw      s0, 24(sp)
    lw      ra, 28(sp)
    addi    sp, sp, 32
    ret

/* ============================================================================
 * Small Accessors
 * ============================================================================ */
    .balign 4
c6_ll_tx_free_slots:
    la      t0, g_c6_conn_tx_cnt
    lw      t0, 0(t0)
    li      a0, C6_CONN_TX_CNT
    sub     a0, a0, t0
    bgez    a0, 1f
    li      a0, 0
1:  ret

    .balign 4
c6_ll_is_connected:
    la      t0, g_c6_ll_state
    lw      t0, 0(t0)
    li      t1, C6_LL_ST_CONN
    xor     t0, t0, t1
    seqz    a0, t0
    ret

    .balign 4
c6_ll_is_encrypted:
    la      t0, g_c6_conn_enc_tx
    lw      a0, 0(t0)
    ret

    .balign 4
c6_ll_set_ltk:
    la      t0, g_c6_conn_ltk_valid
    sw      a1, 0(t0)
    beqz    a1, 2f
    la      t0, g_c6_conn_ltk
    li      t1, 0
    li      t2, 16
1:  add     t3, a0, t1
    lbu     t4, 0(t3)
    add     t3, t0, t1
    sb      t4, 0(t3)
    addi    t1, t1, 1
    bltu    t1, t2, 1b
2:  ret
