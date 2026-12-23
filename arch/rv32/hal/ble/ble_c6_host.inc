/* ============================================================================
 * MeshCore Pure Assembly (RISC-V RV32IMAC, ESP32-C6)
 * L2CAP <-> mc_ble_* (ATT/NUS + SMP LESC) Bridge & ARM/Xtensa Parity hal_ble_* API
 *
 * Included by arch/rv32/hal/ble_c6.S.
 * Exports:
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
 * ============================================================================ */

    .weak g_comp_ble_name
    .weak g_ui_ble_pin
    .weak g_ui_ble_pin_active
    .weak hal_wifi_read_mac

/* Canonical BleHost offsets (matching include/ble_consts.inc & src/include/mc_ble.h) */
.equ C6_BLE_OFF_NAME,           48
.equ C6_BLE_OFF_NAME_LEN,       35
.equ C6_BLE_OFF_SMP_STAGE,      32
.equ C6_BLE_OFF_SMP_ROUND,      33
.equ C6_BLE_OFF_RNG_LO,         24
.equ C6_BLE_OFF_RSP_FEAT,       78
.equ C6_BLE_OFF_SESSION_LTK,    300
.equ C6_BLE_OFF_RX_LEN,         364
.equ C6_BLE_OFF_RX_BUF,         372
.equ C6_BLE_OFF_BOND_COUNT,     34
.equ C6_BLE_OFF_BONDS,          552
.equ C6_BLE_OFF_LOCAL_IRK,      348
.equ C6_BLE_OFF_PREP_LEN,       368
.equ C6_BLE_HOST_SIZE,          728

.equ C6_BLE_MAX_PAYLOAD,        244
.equ C6_RXQ_SLOTS,              4
.equ C6_TXQ_SLOTS,              32
.equ C6_BOND_MCRS_LEN,          50

    .section .rodata.ble_c6_host, "a", @progbits
    .balign 4
.Lc6_mc_pfx:        .asciz "MeshCore-"
.Lc6_ota_pfx:       .asciz "MeshCore-OTA-"

/* 21-byte Advertising Data: Flags(0x06) + Complete 128-bit NUS UUID (6E400001-...) */
    .balign 4
.Lc6_adv_data:
    .byte 0x02, 0x01, 0x06
    .byte 0x11, 0x07
    .byte 0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0
    .byte 0x93, 0xF3, 0xA3, 0xB5, 0x01, 0x00, 0x40, 0x6E
.equ C6_ADV_DATA_LEN, 21

    .section .bss.ble_c6_host, "aw", @nobits
    .balign 4
g_c6_ble_open_mode:     .space 4        /* 1 if pin == 0 (open NUS allowed) */
g_c6_ble_now_ms:        .space 4        /* cached timestamp for SMP lockout */
g_c6_bonds_dirty:       .space 4        /* 1 -> new/updated bond ready */
g_c6_ble_bdaddr:        .space 8        /* 6-byte BT public MAC (air LE) */

/* Scan Response buffer (AD Complete Local Name, up to 31B) */
g_c6_srsp_buf:          .space 32
g_c6_srsp_len:          .space 4

/* L2CAP RX reassembly + TX staging buffers */
g_c6_l2_rx_cid:         .space 4
g_c6_l2_rx_need:        .space 4
g_c6_l2_rx_pos:         .space 4
g_c6_l2_rx_buf:         .space 264
g_c6_l2_tx_buf:         .space 264

/* NUS RX ring (4 x 256B: u16 len @ +0, payload @ +4) */
g_c6_rxq_head:          .space 4
g_c6_rxq_tail:          .space 4
g_c6_rxq_count:         .space 4
g_c6_rxq_buf:           .space (C6_RXQ_SLOTS * 256)

/* NUS TX ring (8 x 256B: u16 len @ +0, payload @ +4) */
g_c6_txq_head:          .space 4
g_c6_txq_tail:          .space 4
g_c6_txq_count:         .space 4
g_c6_txq_buf:           .space (C6_TXQ_SLOTS * 256)

/* MCRS CompBlob::Bonds export buffer (4 x 50B = 200B) */
g_c6_bonds_export:      .space 204

/* Pure-ASM BLE ATT/SMP Host instance (720B) */
    .balign 16
g_c6_ble_host:          .space C6_BLE_HOST_SIZE

/* ============================================================================
 * Internal Helpers: Byte Copy, Name Builder & L2CAP TX Fragmentation
 * ============================================================================ */
    .section .text.ble_c6_host, "ax", @progbits
    .balign 4
_c6_memcpy:
    li      t0, 0
1:  bgeu    t0, a2, 2f
    add     t1, a1, t0
    lbu     t2, 0(t1)
    add     t1, a0, t0
    sb      t2, 0(t1)
    addi    t0, t0, 1
    j       1b
2:  ret

/* _c6_build_srsp_name(node_name=a0, is_ota=a1) -> srsp_len
 * Builds Scan Response AD (len, 0x09, "MeshCore[-OTA]-<node_name>") <= 31B
 * and copies name into g_c6_ble_host GAP Device Name (<= 24B). */
    .balign 4
_c6_build_srsp_name:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    sw      s0, 8(sp)
    sw      s1, 4(sp)
    mv      s0, a0                          /* node_name */

    la      t0, (g_c6_srsp_buf + 2)         /* dst */
    li      t1, 0                           /* len */

    bnez    a1, .Lbsn_ota
    /* If g_comp_ble_name exists and non-empty, use verbatim */
    la      t2, g_comp_ble_name
    beqz    t2, .Lbsn_mc
    lbu     t3, 0(t2)
    beqz    t3, .Lbsn_mc
    mv      s0, t2
    j       .Lbsn_copy_name

.Lbsn_ota:
    la      t2, .Lc6_ota_pfx
    j       .Lbsn_pfx_lp
.Lbsn_mc:
    la      t2, .Lc6_mc_pfx
.Lbsn_pfx_lp:
    lbu     t3, 0(t2)
    beqz    t3, .Lbsn_copy_name
    add     t4, t0, t1
    sb      t3, 0(t4)
    addi    t1, t1, 1
    addi    t2, t2, 1
    j       .Lbsn_pfx_lp

.Lbsn_copy_name:
    beqz    s0, .Lbsn_done
    li      t5, 29                          /* max 29 name bytes + 2 AD hdr = 31B */
.Lbsn_nm_lp:
    bgeu    t1, t5, .Lbsn_done
    lbu     t3, 0(s0)
    beqz    t3, .Lbsn_done
    add     t4, t0, t1
    sb      t3, 0(t4)
    addi    t1, t1, 1
    addi    s0, s0, 1
    j       .Lbsn_nm_lp

.Lbsn_done:
    la      t2, g_c6_srsp_buf
    addi    t3, t1, 1                       /* AD len = 1 (type) + name_len */
    sb      t3, 0(t2)
    li      t3, 0x09                        /* AD Type: Complete Local Name */
    sb      t3, 1(t2)
    addi    t3, t1, 2
    la      t4, g_c6_srsp_len
    sw      t3, 0(t4)

    /* Mirror into g_c6_ble_host GAP Device Name (<= 24B) */
    li      t4, 24
    mv      s1, t1
    bleu    s1, t4, 1f
    mv      s1, t4
1:  la      a0, (g_c6_ble_host + C6_BLE_OFF_NAME)
    la      a1, (g_c6_srsp_buf + 2)
    mv      a2, s1
    call    _c6_memcpy
    la      t4, g_c6_ble_host
    sb      s1, C6_BLE_OFF_NAME_LEN(t4)

    la      t4, g_c6_srsp_len
    lw      a0, 0(t4)
    lw      s1, 4(sp)
    lw      s0, 8(sp)
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret

/* _c6_host_send_l2cap(cid=a0, pld=a1, len=a2) -> 1=ok, 0=dropped
 * Prepends 4-byte L2CAP header (len LE16, cid LE16) and fragments into 27B
 * Link Layer Data Channel PDUs (LLID=2 start, LLID=1 continuation). */
    .balign 4
_c6_host_send_l2cap:
    addi    sp, sp, -32
    sw      ra, 28(sp)
    sw      s0, 24(sp)
    sw      s1, 20(sp)
    sw      s2, 16(sp)
    sw      s3, 12(sp)

    li      t0, 256
    bleu    a2, t0, 1f
    mv      a2, t0
1:  la      s0, g_c6_l2_tx_buf
    sb      a2, 0(s0)
    srli    t0, a2, 8
    sb      t0, 1(s0)
    sb      a0, 2(s0)
    srli    t0, a0, 8
    sb      t0, 3(s0)
    addi    s1, a2, 4                       /* total bytes = len + 4 */
    addi    a0, s0, 4
    call    _c6_memcpy

    /* Check required LL fragments fit in TX ring */
    addi    t0, s1, 26
    li      t1, 27
    divu    s2, t0, t1                      /* frags needed */
    call    c6_ll_tx_free_slots
    bltu    a0, s2, .Lsl2_drop

    li      s2, 0                           /* offset */
    li      s3, 2                           /* first fragment LLID = 2 (start) */
.Lsl2_lp:
    bgeu    s2, s1, .Lsl2_ok
    sub     a2, s1, s2
    li      t0, 27
    bleu    a2, t0, 2f
    mv      a2, t0
2:  mv      a0, s3
    add     a1, s0, s2
    call    c6_ll_tx_l2cap_pdu
    beqz    a0, .Lsl2_drop
    addi    s2, s2, 27
    li      s3, 1                           /* subsequent fragments LLID = 1 (cont) */
    j       .Lsl2_lp

.Lsl2_ok:
    li      a0, 1
    j       .Lsl2_ret
.Lsl2_drop:
    li      a0, 0
.Lsl2_ret:
    lw      s3, 12(sp)
    lw      s2, 16(sp)
    lw      s1, 20(sp)
    lw      s0, 24(sp)
    lw      ra, 28(sp)
    addi    sp, sp, 32
    ret

/* _c6_host_push_rxq(src=a0, len=a1) */
    .balign 4
_c6_host_push_rxq:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    sw      s0, 8(sp)
    sw      s1, 4(sp)
    mv      s0, a0
    mv      s1, a1
    beqz    s1, .Lprx_ret
    li      t0, C6_BLE_MAX_PAYLOAD
    bleu    s1, t0, 1f
    mv      s1, t0
1:  la      t0, g_c6_rxq_count
    lw      t1, 0(t0)
    li      t2, C6_RXQ_SLOTS
    bgeu    t1, t2, .Lprx_ret

    la      t2, g_c6_rxq_tail
    lw      t3, 0(t2)
    slli    t4, t3, 8
    la      t5, g_c6_rxq_buf
    add     t5, t5, t4
    sh      s1, 0(t5)
    addi    a0, t5, 4
    mv      a1, s0
    mv      a2, s1
    call    _c6_memcpy

    addi    t3, t3, 1
    andi    t3, t3, (C6_RXQ_SLOTS - 1)
    la      t2, g_c6_rxq_tail
    sw      t3, 0(t2)
    la      t0, g_c6_rxq_count
    lw      t1, 0(t0)
    addi    t1, t1, 1
    sw      t1, 0(t0)
.Lprx_ret:
    lw      s1, 4(sp)
    lw      s0, 8(sp)
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret

/* ============================================================================
 * _c6_host_on_l2cap_frag(llid=a0, data=a1, len=a2)
 *   Reassembles L2CAP SDUs from LL Data PDUs and dispatches:
 *     CID 0x0004 -> mc_ble_handle_att (ATT/GATT NUS)
 *     CID 0x0006 -> mc_ble_handle_smp (SMP LESC Passkey Pairing)
 * ============================================================================ */
    .balign 4
_c6_host_on_l2cap_frag:
    addi    sp, sp, -288
    sw      ra, 284(sp)
    sw      s0, 280(sp)
    sw      s1, 276(sp)
    sw      s2, 272(sp)

    li      t0, 2
    bne     a0, t0, .Ll2_cont

    /* Start of L2CAP SDU: need >= 4 bytes header */
    li      t0, 4
    bltu    a2, t0, .Ll2_ret
    lbu     t1, 0(a1)
    lbu     t2, 1(a1)
    slli    t2, t2, 8
    or      t1, t1, t2                      /* l2_len */
    lbu     t3, 2(a1)
    lbu     t4, 3(a1)
    slli    t4, t4, 8
    or      t3, t3, t4                      /* l2_cid */
    li      t0, 260
    bltu    t0, t1, .Ll2_ret                /* drop oversized */

    la      t0, g_c6_l2_rx_cid
    sw      t3, 0(t0)
    la      t0, g_c6_l2_rx_need
    sw      t1, 0(t0)
    la      t0, g_c6_l2_rx_pos
    sw      zero, 0(t0)

    addi    a1, a1, 4
    addi    a2, a2, -4

.Ll2_cont:
    la      t0, g_c6_l2_rx_need
    lw      s0, 0(t0)
    beqz    s0, .Ll2_ret
    la      t1, g_c6_l2_rx_pos
    lw      s1, 0(t1)
    sub     t2, s0, s1
    bleu    a2, t2, 1f
    mv      a2, t2
1:  la      t3, g_c6_l2_rx_buf
    add     a0, t3, s1
    mv      s2, a2
    call    _c6_memcpy
    add     s1, s1, s2
    la      t1, g_c6_l2_rx_pos
    sw      s1, 0(t1)
    bltu    s1, s0, .Ll2_ret                /* wait for more continuation frags */

    /* Complete L2CAP SDU in g_c6_l2_rx_buf[0..s0-1]! */
    la      t0, g_c6_l2_rx_need
    sw      zero, 0(t0)
    la      t0, g_c6_l2_rx_cid
    lw      t0, 0(t0)
    li      t1, 0x0004
    beq     t0, t1, .Ll2_att
    li      t1, 0x0006
    beq     t0, t1, .Ll2_smp
    j       .Ll2_ret

.Ll2_att:
    /* Call mc_ble_handle_att(&g_c6_ble_host, rx_buf, s0, sp+0, 256) */
    la      t0, g_c6_ble_host
    sw      zero, C6_BLE_OFF_RX_LEN(t0)
    mv      a0, t0
    la      a1, g_c6_l2_rx_buf
    mv      a2, s0
    mv      a3, sp
    li      a4, 256
    call    mc_ble_handle_att
    beqz    a0, .Ll2_att_chk_rx
    /* Refuse a write before acknowledging it if the RX ring is full (as on S3) */
    la      t0, g_c6_ble_host
    lw      t1, C6_BLE_OFF_RX_LEN(t0)
    beqz    t1, .Ll2_att_submit
    la      t1, g_c6_rxq_count
    lw      t1, 0(t1)
    li      t2, C6_RXQ_SLOTS
    bltu    t1, t2, .Ll2_att_submit
    sw      zero, C6_BLE_OFF_RX_LEN(t0)
    li      t1, 0x01                        /* ATT Error Response */
    sb      t1, 0(sp)
    la      t1, g_c6_l2_rx_buf
    lbu     t1, 0(t1)
    sb      t1, 1(sp)
    li      t1, 9                           /* NUS RX */
    sb      t1, 2(sp)
    sb      zero, 3(sp)
    li      t1, 0x11                        /* Insufficient Resources */
    sb      t1, 4(sp)
    li      a0, 5
.Ll2_att_submit:
    mv      a2, a0
    li      a0, 0x0004
    mv      a1, sp
    call    _c6_host_send_l2cap

.Ll2_att_chk_rx:
    /* Did client write a NUS RX frame? */
    la      t0, g_c6_ble_host
    lw      a1, C6_BLE_OFF_RX_LEN(t0)
    beqz    a1, .Ll2_ret
    sw      zero, C6_BLE_OFF_RX_LEN(t0)
    addi    a0, t0, C6_BLE_OFF_RX_BUF
    call    _c6_host_push_rxq
    j       .Ll2_ret

.Ll2_smp:
    /* Call mc_ble_handle_smp(&g_c6_ble_host, now_ms, rx_buf, s0, sp+0, 256) */
    la      a0, g_c6_ble_host
    la      t1, g_c6_ble_now_ms
    lw      a1, 0(t1)
    la      a2, g_c6_l2_rx_buf
    mv      a3, s0
    mv      a4, sp
    li      a5, 256
    call    mc_ble_handle_smp
    mv      s1, a0
    beqz    s1, .Ll2_smp_no_rsp

    /* DHKEY_CHECK reply = the PIN is proven: hand the new LTK to the LL before the peer
     * can start encryption, and save the bond table (the bond may be updated in place). */
    lbu     t0, 0(sp)
    li      t1, 0x0D                        /* SMP_OP_DHKEY_CHECK */
    bne     t0, t1, .Ll2_smp_send
    la      t0, g_c6_ble_host
    addi    a0, t0, C6_BLE_OFF_SESSION_LTK
    li      a1, 1
    call    c6_ll_set_ltk
    la      t2, g_c6_bonds_dirty
    li      t3, 1
    sw      t3, 0(t2)
.Ll2_smp_send:
    li      a0, 0x0006
    mv      a1, sp
    mv      a2, s1
    call    _c6_host_send_l2cap
    j       .Ll2_ret

.Ll2_smp_no_rsp:
    /* ID_ADDR accepted without a reply = bond stored with the peer identity */
    la      t0, g_c6_l2_rx_buf
    lbu     t0, 0(t0)
    li      t1, SMP_OP_ID_ADDR
    bne     t0, t1, .Ll2_ret
    la      t2, g_c6_bonds_dirty
    li      t3, 1
    sw      t3, 0(t2)

.Ll2_ret:
    lw      s2, 272(sp)
    lw      s1, 276(sp)
    lw      s0, 280(sp)
    lw      ra, 284(sp)
    addi    sp, sp, 288
    ret

/* ============================================================================
 * Public API: u32 hal_ble_start(node_name, pin, bonds, bonds_len, is_ota)
 * ============================================================================ */
    .balign 4
    .globl hal_ble_start
    .type hal_ble_start, @function
hal_ble_start:
    addi    sp, sp, -48
    sw      ra, 44(sp)
    sw      s0, 40(sp)
    sw      s1, 36(sp)
    sw      s2, 32(sp)
    sw      s3, 28(sp)
    sw      s4, 24(sp)
    mv      s0, a0                          /* node_name */
    mv      s1, a1                          /* pin */
    mv      s2, a2                          /* bonds ptr */
    mv      s3, a3                          /* bonds_len */
    mv      s4, a4                          /* is_ota */

    /* Derive 6-byte ESP32-C6 BT Public MAC from factory Wi-Fi MAC (+2 on last byte, air LE!) */
    la      t0, hal_wifi_read_mac
    beqz    t0, .Lhst_fallback_mac
    mv      a0, sp                          /* sp[0..5] = big-endian MAC */
    jalr    t0
    lbu     t1, 5(sp)
    addi    t1, t1, 2
    sb      t1, 5(sp)
    /* Store reversed (air LSB-first) in g_c6_ble_bdaddr[0..5] */
    la      t0, g_c6_ble_bdaddr
    li      t1, 0
    li      t2, 6
1:  li      t3, 5
    sub     t3, t3, t1
    add     t4, sp, t3
    lbu     t5, 0(t4)
    add     t4, t0, t1
    sb      t5, 0(t4)
    addi    t1, t1, 1
    bltu    t1, t2, 1b
    j       .Lhst_mac_ok

.Lhst_fallback_mac:
    la      t0, g_c6_ble_bdaddr
    li      t1, 0xC6
    sb      t1, 0(t0)
    li      t1, 0x21
    sb      t1, 1(t0)
    li      t1, 0x14
    sb      t1, 2(t0)
    li      t1, 0xC5
    sb      t1, 3(t0)
    li      t1, 0xE6
    sb      t1, 4(t0)
    li      t1, 0x58
    sb      t1, 5(t0)

.Lhst_mac_ok:
    /* Init pure-ASM BLE Host (ATT/SMP) with public BD_ADDR & PIN */
    la      a0, g_c6_ble_host
    la      a1, g_c6_ble_bdaddr
    mv      a2, s1
    call    mc_ble_init

    /* Local address type = 0 (Public) */
    la      t0, g_c6_ble_host
    sb      zero, BLE_OFF_LOCAL_TYPE(t0)

    /* Seed SMP PRNG & local IRK from hardware TRNG */
    addi    a0, t0, C6_BLE_OFF_RNG_LO
    li      a1, 8
    call    hal_rng_fill
    la      t0, g_c6_ble_host
    lw      t1, C6_BLE_OFF_RNG_LO(t0)
    ori     t1, t1, 1
    sw      t1, C6_BLE_OFF_RNG_LO(t0)
    addi    a0, t0, C6_BLE_OFF_LOCAL_IRK
    li      a1, 16
    call    hal_rng_fill

    /* Set open mode (pin == 0) */
    seqz    t1, s1
    la      t2, g_c6_ble_open_mode
    sw      t1, 0(t2)
    beqz    t1, 2f
    sb      t1, BLE_OFF_AUTH(t0)
2:
    /* Import persisted MCRS bonds (N x 50B: +0 addr7, +7 irk16, +23 ltk16) */
    beqz    s2, .Lhst_no_bonds
    li      t0, C6_BOND_MCRS_LEN
    bltu    s3, t0, .Lhst_no_bonds
.Lhst_imp_lp:
    li      t0, C6_BOND_MCRS_LEN
    bltu    s3, t0, .Lhst_no_bonds
    la      a0, g_c6_ble_host
    lbu     a1, 0(s2)
    addi    a2, s2, 1                       /* addr6 */
    addi    a3, s2, 23                      /* ltk16 */
    addi    a4, s2, 7                       /* irk16 */
    call    mc_ble_add_bond
    addi    s2, s2, C6_BOND_MCRS_LEN
    addi    s3, s3, -C6_BOND_MCRS_LEN
    j       .Lhst_imp_lp
.Lhst_no_bonds:

    /* Clear queues & build Scan Response Name */
    la      t0, g_c6_rxq_head; sw zero, 0(t0)
    la      t0, g_c6_rxq_tail; sw zero, 0(t0)
    la      t0, g_c6_rxq_count; sw zero, 0(t0)
    la      t0, g_c6_txq_head; sw zero, 0(t0)
    la      t0, g_c6_txq_tail; sw zero, 0(t0)
    la      t0, g_c6_txq_count; sw zero, 0(t0)
    la      t0, g_c6_l2_rx_need; sw zero, 0(t0)
    la      t0, g_c6_bonds_dirty; sw zero, 0(t0)

    mv      a0, s0
    mv      a1, s4
    call    _c6_build_srsp_name

    /* Bring up ESP32-C6 BLE 5.3 Hardware (clocks, PHY, RFPLL LUT, BT_BB, MAC, PLIC) */
    la      a0, g_c6_ble_bdaddr
    call    c6_ble_hw_init
    bnez    a0, .Lhst_err

    /* Initialize Link Layer & start 2.4 GHz Legacy Advertising */
    la      a0, g_c6_ble_bdaddr
    call    c6_ll_init
    la      a0, .Lc6_adv_data
    li      a1, C6_ADV_DATA_LEN
    la      a2, g_c6_srsp_buf
    la      t0, g_c6_srsp_len
    lw      a3, 0(t0)
    call    c6_ll_start_adv

    li      a0, 1
    j       .Lhst_ret
.Lhst_err:
    li      a0, 0
.Lhst_ret:
    lw      s4, 24(sp)
    lw      s3, 28(sp)
    lw      s2, 32(sp)
    lw      s1, 36(sp)
    lw      s0, 40(sp)
    lw      ra, 44(sp)
    addi    sp, sp, 48
    ret
    .size hal_ble_start, .-hal_ble_start

/* Internal helper: flush RX/TX/L2CAP queues and reset per-link ATT/SMP state */
    .balign 4
_c6_reset_link_state:
    la      t0, g_c6_l2_rx_need;  sw zero, 0(t0)
    la      t0, g_c6_l2_rx_pos;   sw zero, 0(t0)
    la      t0, g_c6_rxq_head;    sw zero, 0(t0)
    la      t0, g_c6_rxq_tail;    sw zero, 0(t0)
    la      t0, g_c6_rxq_count;   sw zero, 0(t0)
    la      t0, g_c6_txq_head;    sw zero, 0(t0)
    la      t0, g_c6_txq_tail;    sw zero, 0(t0)
    la      t0, g_c6_txq_count;   sw zero, 0(t0)
    la      t0, g_c6_ble_host
    li      t1, ATT_MTU_DEFAULT
    sh      t1, BLE_OFF_MTU(t0)
    sh      zero, BLE_OFF_CCCD(t0)
    sb      zero, BLE_OFF_AUTH(t0)
    sb      zero, BLE_OFF_LTK_FRESH(t0)
    sb      zero, BLE_OFF_KEYED(t0)
    sb      zero, C6_BLE_OFF_SMP_STAGE(t0)
    sb      zero, C6_BLE_OFF_SMP_ROUND(t0)
    sw      zero, C6_BLE_OFF_RX_LEN(t0)
    sw      zero, C6_BLE_OFF_PREP_LEN(t0)
    ret

/* ============================================================================
 * Public API: void hal_ble_stop(void)
 * ============================================================================ */
    .balign 4
    .globl hal_ble_stop
    .type hal_ble_stop, @function
hal_ble_stop:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    call    c6_ll_stop
    call    c6_ble_hw_deinit
    call    _c6_reset_link_state
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret
    .size hal_ble_stop, .-hal_ble_stop

/* ============================================================================
 * Public API: void hal_ble_poll(u32 now_ms)
 * ============================================================================ */
    .balign 4
    .globl hal_ble_poll
    .type hal_ble_poll, @function
hal_ble_poll:
    addi    sp, sp, -288
    sw      ra, 284(sp)
    sw      s0, 280(sp)
    sw      s1, 276(sp)

    la      t0, g_c6_ble_now_ms
    sw      a0, 0(t0)

    la      t0, g_c6_ble_up
    lw      t0, 0(t0)
    beqz    t0, .Lhp_ret

    /* 1. Handle pending Connect event from ISR FIRST (before draining CE #1 RX PDUs!)
     *    so BLE_OFF_PEER_ADDR, BLE_OFF_PEER_TYPE, MTU, SMP stage & bond LTK are ready. */
    la      t0, g_c6_ll_conn_pend_evt
    lw      t1, 0(t0)
    beqz    t1, .Lhp_do_ll_poll
    sw      zero, 0(t0)

    /* Reset ATT/SMP link state & check if peer matches a stored bond */
    call    _c6_reset_link_state
    la      s0, g_c6_ble_host
    la      t1, g_c6_ble_open_mode
    lw      t1, 0(t1)
    sb      t1, BLE_OFF_AUTH(s0)

    /* Copy peer address & type into BleHost */
    la      t1, g_c6_ll_peer_addr
    lbu     t2, 6(t1)
    sb      t2, BLE_OFF_PEER_TYPE(s0)
    addi    a0, s0, BLE_OFF_PEER_ADDR
    mv      a1, t1
    li      a2, 6
    call    _c6_memcpy

    /* Check bond table for matching identity/RPA -> preload LTK into LL */
    mv      a0, s0
    addi    a1, s0, BLE_OFF_PEER_ADDR
    call    mc_ble_match_rpa
    bltz    a0, .Lhp_no_bond_match
    li      t1, BLE_BOND_STRIDE
    mul     t1, a0, t1
    addi    t2, s0, C6_BLE_OFF_BONDS
    add     t2, t2, t1
    addi    a0, t2, BOND_OFF_LTK
    li      a1, 1
    call    c6_ll_set_ltk
    li      t1, 1
    sb      t1, BLE_OFF_KEYED(s0)
    j       .Lhp_do_ll_poll
.Lhp_no_bond_match:
    li      a0, 0
    li      a1, 0
    call    c6_ll_set_ltk

.Lhp_do_ll_poll:
    /* 2. Poll Link Layer (drains RX ring -> LLCP/L2CAP, re-arms ADV, checks timeout) */
    la      t0, g_c6_ble_now_ms
    lw      a0, 0(t0)
    call    c6_ll_poll

.Lhp_chk_enc:
    /* 3. Handle pending Encryption Active event from LL */
    la      t0, g_c6_ll_enc_pend_evt
    lw      t1, 0(t0)
    beqz    t1, .Lhp_chk_disc
    sw      zero, 0(t0)
    la      s0, g_c6_ble_host
    li      t2, 1
    sb      t2, BLE_OFF_AUTH(s0)
    sb      zero, BLE_OFF_KEYED(s0)
    /* If Responder Key Distribution negotiated IdKey (rsp_feat[5] & 2) during active pairing,
     * BLE Vol 3 Part H §3.6.1 requires Slave to send SMP_ID_INFO + SMP_ID_ADDR FIRST! */
    lbu     t2, C6_BLE_OFF_SMP_STAGE(s0)
    li      t3, 6                           /* SMP_STAGE_ID_INFO */
    bltu    t2, t3, .Lhp_chk_disc
    lbu     t2, (C6_BLE_OFF_RSP_FEAT + 5)(s0)
    andi    t2, t2, 0x02
    beqz    t2, .Lhp_chk_disc
    /* Send SMP_ID_INFO (0x08 + 16B local IRK) on CID 0x0006 */
    li      t2, SMP_OP_ID_INFO
    sb      t2, 0(sp)
    addi    a0, sp, 1
    addi    a1, s0, C6_BLE_OFF_LOCAL_IRK
    li      a2, 16
    call    _c6_memcpy
    li      a0, 0x0006
    mv      a1, sp
    li      a2, 17
    call    _c6_host_send_l2cap
    /* Send SMP_ID_ADDR (0x09 + local_type + 6B local BD_ADDR) on CID 0x0006 */
    li      t2, SMP_OP_ID_ADDR
    sb      t2, 0(sp)
    lbu     t2, BLE_OFF_LOCAL_TYPE(s0)
    sb      t2, 1(sp)
    addi    a0, sp, 2
    addi    a1, s0, BLE_OFF_LOCAL_ADDR
    li      a2, 6
    call    _c6_memcpy
    li      a0, 0x0006
    mv      a1, sp
    li      a2, 8
    call    _c6_host_send_l2cap

.Lhp_chk_disc:
    /* 4. Handle pending Disconnect event -> cleanup & restart advertising! */
    la      t0, g_c6_ll_disc_pend
    lw      t1, 0(t0)
    beqz    t1, .Lhp_drain_tx
    sw      zero, 0(t0)
    call    _c6_reset_link_state
    la      a0, .Lc6_adv_data
    li      a1, C6_ADV_DATA_LEN
    la      a2, g_c6_srsp_buf
    la      t0, g_c6_srsp_len
    lw      a3, 0(t0)
    call    c6_ll_start_adv
    j       .Lhp_ret

.Lhp_drain_tx:
    /* 5. Drain NUS TX ring -> ATT Notification (0x1B) -> L2CAP CID 0x0004 */
    call    c6_ll_is_connected
    beqz    a0, .Lhp_ret
    la      t0, g_c6_txq_count
    lw      t1, 0(t0)
    beqz    t1, .Lhp_ret
    la      t2, g_c6_ble_host
    lhu     t3, BLE_OFF_CCCD(t2)
    andi    t3, t3, 1
    beqz    t3, .Lhp_ret                    /* wait until client enables notifications */

    la      t3, g_c6_txq_head
    lw      s0, 0(t3)
    slli    t4, s0, 8
    la      s1, g_c6_txq_buf
    add     s1, s1, t4

    la      a0, g_c6_ble_host
    addi    a1, s1, 4
    lhu     a2, 0(s1)
    mv      a3, sp
    li      a4, 256
    call    mc_ble_build_notify
    beqz    a0, .Lhp_pop_tx

    mv      a2, a0
    li      a0, 0x0004
    mv      a1, sp
    call    _c6_host_send_l2cap
    beqz    a0, .Lhp_ret                    /* LL TX ring full, retry next poll */

.Lhp_pop_tx:
    addi    s0, s0, 1
    andi    s0, s0, (C6_TXQ_SLOTS - 1)
    la      t3, g_c6_txq_head
    sw      s0, 0(t3)
    la      t0, g_c6_txq_count
    lw      t1, 0(t0)
    addi    t1, t1, -1
    sw      t1, 0(t0)
    bnez    t1, .Lhp_drain_tx       /* keep draining queued notifies while LL has room */

.Lhp_ret:
    lw      s1, 276(sp)
    lw      s0, 280(sp)
    lw      ra, 284(sp)
    addi    sp, sp, 288
    ret
    .size hal_ble_poll, .-hal_ble_poll

/* ============================================================================
 * Public API: u32 hal_ble_recv_frame(u8 *out_buf, u32 max_len)
 * ============================================================================ */
    .balign 4
    .globl hal_ble_recv_frame
    .type hal_ble_recv_frame, @function
hal_ble_recv_frame:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    sw      s0, 8(sp)
    sw      s1, 4(sp)
    la      t0, g_c6_rxq_count
    lw      t1, 0(t0)
    beqz    t1, .Lrf_empty

    la      t2, g_c6_rxq_head
    lw      s0, 0(t2)
    slli    t3, s0, 8
    la      t4, g_c6_rxq_buf
    add     t4, t4, t3
    lhu     s1, 0(t4)
    bleu    s1, a1, 1f
    mv      s1, a1
1:  addi    a1, t4, 4
    mv      a2, s1
    call    _c6_memcpy

    addi    s0, s0, 1
    andi    s0, s0, (C6_RXQ_SLOTS - 1)
    la      t2, g_c6_rxq_head
    sw      s0, 0(t2)
    la      t0, g_c6_rxq_count
    lw      t1, 0(t0)
    addi    t1, t1, -1
    sw      t1, 0(t0)
    mv      a0, s1
    j       .Lrf_ret
.Lrf_empty:
    li      a0, 0
.Lrf_ret:
    lw      s1, 4(sp)
    lw      s0, 8(sp)
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret
    .size hal_ble_recv_frame, .-hal_ble_recv_frame

/* ============================================================================
 * Public API: u32 hal_ble_send_frame(const u8 *buf, u32 len) -> 1=queued, 0=drop
 * ============================================================================ */
    .balign 4
    .globl hal_ble_send_frame
    .type hal_ble_send_frame, @function
hal_ble_send_frame:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    sw      s0, 8(sp)
    sw      s1, 4(sp)
    mv      s0, a0
    mv      s1, a1
    beqz    s1, .Lsf_drop
    li      t0, C6_BLE_MAX_PAYLOAD
    bgtu    s1, t0, .Lsf_drop
    call    c6_ll_is_connected
    beqz    a0, .Lsf_drop

    /* Match Xtensa/ARM: require authenticated + CCCD enabled + len + 3 <= MTU */
    la      t1, g_c6_ble_host
    lbu     t0, BLE_OFF_AUTH(t1)
    beqz    t0, .Lsf_drop
    lhu     t0, BLE_OFF_CCCD(t1)
    andi    t0, t0, 1
    beqz    t0, .Lsf_drop
    lhu     t0, BLE_OFF_MTU(t1)
    addi    t2, s1, 3
    bltu    t0, t2, .Lsf_drop

    la      t0, g_c6_txq_count
    lw      t1, 0(t0)
    li      t2, C6_TXQ_SLOTS
    bgeu    t1, t2, .Lsf_drop

    la      t2, g_c6_txq_tail
    lw      t3, 0(t2)
    slli    t4, t3, 8
    la      t5, g_c6_txq_buf
    add     t5, t5, t4
    sh      s1, 0(t5)
    addi    a0, t5, 4
    mv      a1, s0
    mv      a2, s1
    call    _c6_memcpy

    addi    t3, t3, 1
    andi    t3, t3, (C6_TXQ_SLOTS - 1)
    la      t2, g_c6_txq_tail
    sw      t3, 0(t2)
    la      t0, g_c6_txq_count
    lw      t1, 0(t0)
    addi    t1, t1, 1
    sw      t1, 0(t0)
    li      a0, 1
    j       .Lsf_ret
.Lsf_drop:
    li      a0, 0
.Lsf_ret:
    lw      s1, 4(sp)
    lw      s0, 8(sp)
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret
    .size hal_ble_send_frame, .-hal_ble_send_frame

/* ============================================================================
 * Public API: tx_has_room, is_connected, set_pin, update_name, take_bonds_dirty, diag
 * ============================================================================ */
    .balign 4
    .globl hal_ble_tx_has_room
    .type hal_ble_tx_has_room, @function
hal_ble_tx_has_room:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    call    c6_ll_is_connected
    beqz    a0, 1f
    la      t1, g_c6_ble_host
    lbu     t0, BLE_OFF_AUTH(t1)
    beqz    t0, 2f
    lhu     t0, BLE_OFF_CCCD(t1)
    andi    t0, t0, 1
    beqz    t0, 2f
    la      t0, g_c6_txq_count
    lw      t0, 0(t0)
    li      t1, C6_TXQ_SLOTS
    bgeu    t0, t1, 2f
1:  li      a0, 1
    j       3f
2:  li      a0, 0
3:  lw      ra, 12(sp)
    addi    sp, sp, 16
    ret
    .size hal_ble_tx_has_room, .-hal_ble_tx_has_room

    .balign 4
    .globl hal_ble_is_connected
    .type hal_ble_is_connected, @function
hal_ble_is_connected:
    j       c6_ll_is_connected
    .size hal_ble_is_connected, .-hal_ble_is_connected

    .balign 4
    .globl hal_ble_set_pin
    .type hal_ble_set_pin, @function
hal_ble_set_pin:
    la      t0, g_c6_ble_host
    sw      a0, BLE_OFF_PASSKEY(t0)
    sw      zero, BLE_HOST_OFF_FAIL_COUNT(t0)   /* owner action: lift the pairing lockout */
    sw      zero, BLE_HOST_OFF_LOCKOUT(t0)
    seqz    t1, a0
    la      t2, g_c6_ble_open_mode
    sw      t1, 0(t2)
    ret
    .size hal_ble_set_pin, .-hal_ble_set_pin

    .balign 4
    .globl hal_ble_update_name
    .type hal_ble_update_name, @function
hal_ble_update_name:
    addi    sp, sp, -16
    sw      ra, 12(sp)
    call    _c6_build_srsp_name
    la      t0, g_c6_ll_state
    lw      t0, 0(t0)
    li      t1, C6_LL_ST_ADV
    bne     t0, t1, 1f
    la      a0, .Lc6_adv_data
    li      a1, C6_ADV_DATA_LEN
    la      a2, g_c6_srsp_buf
    la      t0, g_c6_srsp_len
    lw      a3, 0(t0)
    call    c6_ll_start_adv
1:  lw      ra, 12(sp)
    addi    sp, sp, 16
    ret
    .size hal_ble_update_name, .-hal_ble_update_name

    .balign 4
    .globl hal_ble_take_bonds_dirty
    .type hal_ble_take_bonds_dirty, @function
hal_ble_take_bonds_dirty:
    addi    sp, sp, -32
    sw      ra, 28(sp)
    sw      s0, 24(sp)
    sw      s1, 20(sp)
    sw      s2, 16(sp)
    sw      s3, 12(sp)

    la      t0, g_c6_bonds_dirty
    lw      t1, 0(t0)
    beqz    t1, .Ltbd_clean
    sw      zero, 0(t0)

    mv      s0, a0                          /* out_ptr */
    la      s1, (g_c6_ble_host + C6_BLE_OFF_BONDS)
    la      s2, g_c6_bonds_export
    li      s3, 0                           /* exported count */
    li      t6, 0                           /* i = 0..3 */
.Ltbd_lp:
    li      t0, 4
    bgeu    t6, t0, .Ltbd_done
    lbu     t1, BOND_OFF_VALID(s1)
    beqz    t1, .Ltbd_nx

    /* Zero 50-byte export slot */
    li      t1, 0
    li      t2, C6_BOND_MCRS_LEN
1:  add     t3, s2, t1
    sb      zero, 0(t3)
    addi    t1, t1, 1
    bltu    t1, t2, 1b

    lbu     t1, BOND_OFF_ADDR_TYPE(s1)
    sb      t1, 0(s2)
    addi    a0, s2, 1
    addi    a1, s1, BOND_OFF_ADDR
    li      a2, 6
    call    _c6_memcpy
    addi    a0, s2, 7
    addi    a1, s1, BOND_OFF_IRK
    li      a2, 16
    call    _c6_memcpy
    addi    a0, s2, 23
    addi    a1, s1, BOND_OFF_LTK
    li      a2, 16
    call    _c6_memcpy

    addi    s2, s2, C6_BOND_MCRS_LEN
    addi    s3, s3, 1
.Ltbd_nx:
    addi    s1, s1, BLE_BOND_STRIDE
    addi    t6, t6, 1
    j       .Ltbd_lp

.Ltbd_done:
    la      t0, g_c6_bonds_export
    beqz    s0, 2f
    sw      t0, 0(s0)
2:  li      t1, C6_BOND_MCRS_LEN
    mul     a0, s3, t1
    j       .Ltbd_ret
.Ltbd_clean:
    li      a0, 0
.Ltbd_ret:
    lw      s3, 12(sp)
    lw      s2, 16(sp)
    lw      s1, 20(sp)
    lw      s0, 24(sp)
    lw      ra, 28(sp)
    addi    sp, sp, 32
    ret
    .size hal_ble_take_bonds_dirty, .-hal_ble_take_bonds_dirty

    .balign 4
    .globl hal_ble_diag
    .type hal_ble_diag, @function
hal_ble_diag:
    /* Returns 4 live diagnostic words:
     *   out[0] = (ll_state << 24) | ((rx_cnt & 0xFF) << 16) | (adv_cnt & 0xFFFF)
     *   out[1] = ((ce_cnt & 0xFFFF) << 16) | (irq_cnt & 0xFFFF)
     *   out[2] = g_c6_ll_last_st0
     *   out[3] = g_c6_ble_hw_now_us (0x600A1924) */
    la      t0, g_c6_ll_state
    lw      t1, 0(t0)
    slli    t1, t1, 24
    la      t0, g_c6_ll_rx_cnt
    lw      t2, 0(t0)
    andi    t2, t2, 0xFF
    slli    t2, t2, 16
    or      t1, t1, t2
    la      t0, g_c6_ll_adv_cnt
    lw      t2, 0(t0)
    li      t3, 0xFFFF
    and     t2, t2, t3
    or      t1, t1, t2
    sw      t1, 0(a0)

    la      t0, g_c6_ll_ce_cnt
    lw      t1, 0(t0)
    slli    t1, t1, 16
    la      t0, g_c6_ll_irq_cnt
    lw      t2, 0(t0)
    and     t2, t2, t3
    or      t1, t1, t2
    sw      t1, 4(a0)

    la      t0, g_c6_ll_last_st0
    lw      t1, 0(t0)
    sw      t1, 8(a0)

    li      t0, (C6_BLE_MAC_BASE + C6_BM_TIME_CUR)
    lw      t1, 0(t0)
    sw      t1, 12(a0)
    ret
    .size hal_ble_diag, .-hal_ble_diag
