/* ============================================================================
 * RX / TX Frame Queues & BLE Event Loop (sd_ble_poll)
 * ============================================================================ */

/* Internal: enqueue incoming NUS RX frame (ptr=r0, len=r1) */
    .section .text._ble_rxq_push, "ax", %progbits
    .balign 4
    .type _ble_rxq_push, %function
    .thumb_func
_ble_rxq_push:
    push    {r4-r6, lr}
    cmp     r1, #0
    beq     2f
    cmp     r1, #BLE_MAX_PAYLOAD
    it      hi
    movhi   r1, #BLE_MAX_PAYLOAD
    ldr     r4, =ble_rxq_count
    ldr     r2, [r4]
    cmp     r2, #BLE_RXQ_SLOTS
    bhs     2f

    /* Request fast connection interval (7.5..15 ms) when OTA BEGIN (0xF0) arrives */
    ldrb    r3, [r0, #0]
    cmp     r3, #REQ_TYPE_OTA_BEGIN
    bne     1f
    mov     r5, r0
    mov     r6, r1
    ldr     r0, =ble_conn_handle
    ldrh    r0, [r0]
    ldr     r1, =.Lupload_conn_params
    svc     #SVC_SD_GAP_CONN_PARAM_UPD
    mov     r0, r5
    mov     r1, r6
1:
    ldr     r5, =ble_rxq_head
    ldr     r3, [r5]
    movs    r6, #BLE_RXQ_STRIDE
    ldr     r12, =ble_rxq_buf
    mla     r6, r3, r6, r12
    strh    r1, [r6, #0]
    adds    r3, r3, #1
    and     r3, r3, #(BLE_RXQ_SLOTS - 1)
    str     r3, [r5]
    ldr     r2, [r4]
    adds    r2, r2, #1
    str     r2, [r4]

    mov     r2, r1
    mov     r1, r0
    adds    r0, r6, #4
    bl      _sd_memcpy
2:  pop     {r4-r6, pc}
    .size _ble_rxq_push, . - _ble_rxq_push
    .ltorg

/* u32 sd_ble_recv_frame(u8 *out_buf=r0, u32 max_len=r1) -> u32 len (0 if empty) */
    .section .text.sd_ble_recv_frame, "ax", %progbits
    .balign 4
    .global hal_ble_recv_frame
    .type hal_ble_recv_frame, %function
    .thumb_func
hal_ble_recv_frame:
    .global sd_ble_recv_frame
    .type sd_ble_recv_frame, %function
    .thumb_func
sd_ble_recv_frame:
    push    {r4-r6, lr}
    ldr     r4, =ble_rxq_count
    ldr     r2, [r4]
    cmp     r2, #0
    beq     2f
    ldr     r5, =ble_rxq_tail
    ldr     r3, [r5]
    movs    r6, #BLE_RXQ_STRIDE
    ldr     r12, =ble_rxq_buf
    mla     r6, r3, r6, r12
    ldrh    r2, [r6, #0]
    cmp     r2, r1
    it      hi
    movhi   r2, r1
    mov     r12, r2
    adds    r1, r6, #4
    bl      _sd_memcpy

    ldr     r3, [r5]
    adds    r3, r3, #1
    and     r3, r3, #(BLE_RXQ_SLOTS - 1)
    str     r3, [r5]
    ldr     r2, [r4]
    subs    r2, r2, #1
    str     r2, [r4]
    mov     r0, r12
    pop     {r4-r6, pc}
2:  movs    r0, #0
    pop     {r4-r6, pc}
    .size sd_ble_recv_frame, . - sd_ble_recv_frame
    .ltorg

/* Internal: drain queued TX notifications via SD_BLE_GATTS_HVX */
    .section .text._ble_txq_drain, "ax", %progbits
    .balign 4
    .type _ble_txq_drain, %function
    .thumb_func
_ble_txq_drain:
    push    {r4-r7, lr}
    sub     sp, sp, #24             /* HvxParams (16B) @ sp+0, u16 hvx_len @ sp+16 */
    ldr     r0, =g_ble_connected
    ldr     r0, [r0]
    cmp     r0, #0
    beq     .Lbtd_done

    ldr     r4, =ble_txq_count
    ldr     r5, =ble_txq_tail
.Lbtd_loop:
    ldr     r0, [r4]
    cmp     r0, #0
    beq     .Lbtd_done

    ldr     r6, [r5]
    movs    r7, #BLE_TXQ_STRIDE
    ldr     r1, =ble_txq_buf
    mla     r7, r6, r7, r1          /* slot ptr */
    ldrh    r0, [r7, #0]
    strh    r0, [sp, #16]           /* hvx_len */

    /* Build HvxParams (16B) @ sp+0 */
    ldr     r0, =ble_tx_handle
    ldrh    r0, [r0]
    strh    r0, [sp, #0]            /* handle */
    movs    r0, #1                  /* BLE_GATT_HVX_NOTIFICATION */
    strb    r0, [sp, #2]
    movs    r0, #0
    strb    r0, [sp, #3]
    strh    r0, [sp, #4]            /* offset = 0 */
    strh    r0, [sp, #6]
    add     r0, sp, #16
    str     r0, [sp, #8]            /* p_len = &hvx_len */
    adds    r0, r7, #4
    str     r0, [sp, #12]           /* p_data = slot + 4 */

    ldr     r0, =ble_conn_handle
    ldrh    r0, [r0]
    mov     r1, sp
    svc     #SVC_SD_GATTS_HVX
    cmp     r0, #19                 /* NRF_ERROR_RESOURCES -> SoftDevice queue full, wait */
    beq     .Lbtd_done
    cmp     r0, #17                 /* NRF_ERROR_BUSY -> wait */
    beq     .Lbtd_done
    movw    r1, #0x3401             /* BLE_ERROR_GATTS_SYS_ATTR_MISSING -> init sys_attr & retry */
    cmp     r0, r1
    bne     .Lbtd_adv
    ldr     r0, =ble_conn_handle
    ldrh    r0, [r0]
    movs    r1, #0
    movs    r2, #0
    movs    r3, #0
    svc     #SVC_SD_GATTS_SYS_ATTR_SET
    b       .Lbtd_loop
.Lbtd_adv:

    /* Sent (or dropped if peer hasn't subscribed CCCD yet): advance tail */
    adds    r6, r6, #1
    and     r6, r6, #(BLE_TXQ_SLOTS - 1)
    str     r6, [r5]
    ldr     r0, [r4]
    subs    r0, r0, #1
    str     r0, [r4]
    b       .Lbtd_loop

.Lbtd_done:
    add     sp, sp, #24
    pop     {r4-r7, pc}
    .size _ble_txq_drain, . - _ble_txq_drain
    .ltorg

/* u32 sd_ble_send_frame(const u8 *buf=r0, u32 len=r1) -> 1=queued, 0=dropped */
    .section .text.sd_ble_send_frame, "ax", %progbits
    .balign 4
    .global hal_ble_send_frame
    .type hal_ble_send_frame, %function
    .thumb_func
hal_ble_send_frame:
    .global sd_ble_send_frame
    .type sd_ble_send_frame, %function
    .thumb_func
sd_ble_send_frame:
    push    {r4-r6, lr}
    cmp     r1, #0
    beq     2f
    cmp     r1, #BLE_MAX_PAYLOAD
    bhi     2f
    ldr     r2, =g_ble_connected
    ldr     r2, [r2]
    cmp     r2, #0
    beq     2f

    ldr     r4, =ble_txq_count
    ldr     r2, [r4]
    cmp     r2, #BLE_TXQ_SLOTS
    bhs     2f

    ldr     r5, =ble_txq_head
    ldr     r3, [r5]
    movs    r6, #BLE_TXQ_STRIDE
    ldr     r12, =ble_txq_buf
    mla     r6, r3, r6, r12
    strh    r1, [r6, #0]
    adds    r3, r3, #1
    and     r3, r3, #(BLE_TXQ_SLOTS - 1)
    str     r3, [r5]
    adds    r2, r2, #1
    str     r2, [r4]

    mov     r2, r1
    mov     r1, r0
    adds    r0, r6, #4
    bl      _sd_memcpy

    bl      _ble_txq_drain
    movs    r0, #1
    pop     {r4-r6, pc}
2:  movs    r0, #0
    pop     {r4-r6, pc}
    .size sd_ble_send_frame, . - sd_ble_send_frame
    .ltorg

#if defined(ROLE_COMPANION)
#include "sd_ble_alert_notify.inc"
#endif

/* u32 sd_ble_tx_has_room() -> 1 if TX queue has room (or BLE disconnected), 0 if full */
    .section .text.sd_ble_tx_has_room, "ax", %progbits
    .balign 4
    .global hal_ble_tx_has_room
    .type hal_ble_tx_has_room, %function
    .thumb_func
hal_ble_tx_has_room:
    .global sd_ble_tx_has_room
    .type sd_ble_tx_has_room, %function
    .thumb_func
sd_ble_tx_has_room:
    ldr     r0, =g_ble_connected
    ldr     r0, [r0]
    cmp     r0, #0
    beq     1f
    ldr     r0, =ble_txq_count
    ldr     r0, [r0]
    cmp     r0, #BLE_TXQ_SLOTS
    bhs     2f
1:  movs    r0, #1
    bx      lr
2:  movs    r0, #0
    bx      lr
    .size sd_ble_tx_has_room, . - sd_ble_tx_has_room
    .ltorg

/* u32 sd_ble_is_connected() -> 0 or 1 */
    .section .text.sd_ble_is_connected, "ax", %progbits
    .balign 4
    .global hal_ble_is_connected
    .type hal_ble_is_connected, %function
    .thumb_func
hal_ble_is_connected:
    .global sd_ble_is_connected
    .type sd_ble_is_connected, %function
    .thumb_func
sd_ble_is_connected:
    ldr     r0, =g_ble_connected
    ldr     r0, [r0]
    bx      lr
    .size sd_ble_is_connected, . - sd_ble_is_connected
    .ltorg

/* u32 sd_ble_take_bonds_dirty(const u8 **out_ptr=r0) -> byte_len (0 if clean) */
    .section .text.sd_ble_take_bonds_dirty, "ax", %progbits
    .balign 4
    .global hal_ble_take_bonds_dirty
    .type hal_ble_take_bonds_dirty, %function
    .thumb_func
hal_ble_take_bonds_dirty:
    .global sd_ble_take_bonds_dirty
    .type sd_ble_take_bonds_dirty, %function
    .thumb_func
sd_ble_take_bonds_dirty:
    ldr     r1, =g_sd_bonds_dirty
    ldr     r2, [r1]
    cmp     r2, #0
    beq     1f
    movs    r2, #0
    str     r2, [r1]
    ldr     r1, =g_sd_bonds
    str     r1, [r0]
    ldr     r0, =g_sd_bond_cnt
    ldr     r0, [r0]
    movs    r1, #BLE_BOND_LEN
    mul     r0, r0, r1
    bx      lr
1:  movs    r0, #0
    bx      lr
    .size sd_ble_take_bonds_dirty, . - sd_ble_take_bonds_dirty
    .ltorg

/* void sd_ble_poll(u32 now_ms=r0) — drains SoC events, BLE events, and TX notifications */
    .section .text.sd_ble_poll, "ax", %progbits
    .balign 4
    .global hal_ble_poll
    .type hal_ble_poll, %function
    .thumb_func
hal_ble_poll:
    .global sd_ble_poll
    .type sd_ble_poll, %function
    .thumb_func
sd_ble_poll:
    push    {r4-r10, lr}            /* 32B */
    /* Stack (112B -> 32+112 = 144B, 8B aligned):
     *   [sp+0..3]    u16 evt_len / scratch
     *   [sp+4..11]   sec_params[8]
     *   [sp+12..43]  KeySet (32B) / AuthorizeReply (16B)
     *   [sp+44..107] peer_be[64]
     *   [sp+76..107] dhkey[32] (shares after peer_be consumed -> use sp+44 & sp+12!) */
    sub     sp, sp, #112
    mov     r8, r0                  /* now_ms */

    ldr     r0, =sd_enabled_flag
    ldr     r0, [r0]
    cmp     r0, #0
    beq     .Lsbp_exit

    /* Clear SWI2 pending flag BEFORE draining events so any SoftDevice IRQ firing
     * during or after drain re-sets it and prevents hal_sleep_wfe_ms() from sleeping. */
    ldr     r0, =sd_evt_pending
    movs    r1, #0
    str     r1, [r0]

    bl      _sd_poll_soc

    ldr     r0, =sd_ble_running
    ldr     r0, [r0]
    cmp     r0, #0
    beq     .Lsbp_exit

    ldr     r4, =sh_evt_buf
.Lsbp_evt_loop:
    movw    r0, #512
    strh    r0, [sp, #0]
    mov     r0, r4
    mov     r1, sp
    svc     #SVC_SD_BLE_EVT_GET
    cmp     r0, #0
    bne     .Lsbp_after_evts

    ldrh    r5, [r4, #0]            /* evt_id */
    ldrh    r6, [r4, #4]            /* conn_handle */

    /* Record last 4 BLE event IDs in ble_diag_w2 for `ble diag` */
    ldr     r0, =ble_diag_w2
    ldr     r1, [r0]
    lsls    r1, r1, #8
    and     r2, r5, #0xFF
    orrs    r1, r1, r2
    str     r1, [r0]

    cmp     r5, #BLE_GAP_EVT_CONNECTED
    beq     .Levt_connected
    cmp     r5, #BLE_GAP_EVT_DISCONNECTED
    beq     .Levt_disconnected
    cmp     r5, #BLE_GAP_EVT_SEC_PARAMS_REQ
    beq     .Levt_sec_params
    cmp     r5, #BLE_GAP_EVT_SEC_INFO_REQ
    beq     .Levt_sec_info
    cmp     r5, #BLE_GAP_EVT_PASSKEY_DISPLAY
    beq     .Levt_passkey
    cmp     r5, #BLE_GAP_EVT_LESC_DHKEY_REQ
    beq     .Levt_dhkey
    cmp     r5, #BLE_GAP_EVT_AUTH_STATUS
    beq     .Levt_auth_status
    cmp     r5, #BLE_GAP_EVT_CONN_SEC_UPDATE
    beq     .Levt_conn_sec
    cmp     r5, #BLE_GAP_EVT_PHY_UPD_REQ
    beq     .Levt_phy_upd
    cmp     r5, #BLE_GAP_EVT_DATA_LEN_UPD_REQ
    beq     .Levt_dlen_upd
    cmp     r5, #BLE_EVT_USER_MEM_REQ
    beq     .Levt_user_mem
    cmp     r5, #BLE_GATTS_EVT_SYS_ATTR_MISS
    beq     .Levt_sys_attr
    cmp     r5, #BLE_GATTS_EVT_MTU_REQ
    beq     .Levt_mtu_req
    cmp     r5, #BLE_GATTS_EVT_TIMEOUT
    beq     .Levt_timeout
    cmp     r5, #BLE_GATTS_EVT_WRITE
    beq     .Levt_gatts_write
    cmp     r5, #BLE_GATTS_EVT_RW_AUTH_REQ
    beq     .Levt_rw_auth
    b       .Lsbp_evt_loop

/* --- 0x10 BLE_GAP_EVT_CONNECTED --- */
.Levt_connected:
    ldr     r0, =ble_diag_w0
    ldr     r1, [r0]
    add     r1, r1, #0x00010000     /* conn_cnt++ */
    str     r1, [r0]
    ldr     r0, =ble_conn_handle;     strh r6, [r0]
    movs    r0, #0
#if defined(ROLE_COMPANION)
    bl      sd_ble_alert_reset_rx
#endif
    ldr     r1, =ble_authenticated;   strb r0, [r1]
    ldr     r1, =ble_pairing_started; strb r0, [r1]
    ldr     r1, =ble_txq_head;        str  r0, [r1]
    ldr     r1, =ble_txq_tail;        str  r0, [r1]
    ldr     r1, =ble_txq_count;       str  r0, [r1]
    ldr     r0, =ble_peer_addr
    adds    r1, r4, #8
    movs    r2, #7
    bl      _sd_memcpy
    movs    r0, #3                  /* BLE_GAP_TX_POWER_ROLE_CONN */
    mov     r1, r6
    movs    r2, #4                  /* +4 dBm (matches official MeshCore BLE_TX_POWER) */
    svc     #SVC_SD_GAP_TX_POWER_SET
    b       .Lsbp_evt_loop

/* --- 0x11 BLE_GAP_EVT_DISCONNECTED --- */
.Levt_disconnected:
    ldr     r0, =ble_diag_w0
    ldr     r1, [r0]
    bic     r1, r1, #0xFF
    add     r1, r1, #0x00000100     /* disc_cnt++ */
    ldrb    r2, [r4, #8]            /* HCI disconnect reason */
    orr     r1, r1, r2
    str     r1, [r0]
    /* If pairing began but ended before completion (abandoned prompt), undo lockout! */
    ldr     r0, =ble_pairing_started
    ldrb    r1, [r0]
    cmp     r1, #0
    beq     1f
    movs    r1, #0
    strb    r1, [r0]
    ldr     r0, =ble_pair_failures
    ldr     r2, [r0]
    cmp     r2, #0
    it      hi
    subhi   r2, r2, #1
    str     r2, [r0]
    ldr     r0, =ble_pair_lock_until_ms
    str     r1, [r0]
1:
    ldr     r0, =g_ui_ble_pin_active
    ldr     r1, [r0]
    movs    r2, #0
    str     r2, [r0]
    ldr     r0, =g_ui_ble_pin;    str r2, [r0]
    cmp     r1, #0
    beq     2f
    ldr     r0, =g_ui_ble_redraw; movs r1, #1; str r1, [r0]
2:
    movw    r0, #BLE_NO_CONN
    ldr     r1, =ble_conn_handle;   strh r0, [r1]
    movs    r0, #0
    ldr     r1, =ble_authenticated; strb r0, [r1]
    ldr     r1, =g_ble_connected;   str  r0, [r1]
    ldr     r1, =ble_txq_count;     str  r0, [r1]
#if defined(ROLE_COMPANION)
    /* A deferred pull or command from the old central cannot cross reconnect. */
    bl      sd_ble_alert_reset_rx
#endif
    bl      _sd_start_advertising
    b       .Lsbp_evt_loop

/* --- 0x13 BLE_GAP_EVT_SEC_PARAMS_REQUEST --- */
.Levt_sec_params:
    ldr     r0, =ble_diag_w1
    ldr     r1, [r0]
    add     r1, r1, #0x00010000     /* sec_params_cnt++ */
    str     r1, [r0]
    /* Brute-force backoff check (3 free attempts, then 60s..3600s) */
    ldr     r0, =ble_pair_lock_until_ms
    ldr     r1, [r0]
    cmp     r1, #0
    beq     1f
    subs    r2, r1, r8              /* an expired deadline wraps to a huge value */
    beq     1f
    ldr     r3, =3600000
    cmp     r2, r3
    bhi     1f
    mov     r0, r6
    movs    r1, #0x85               /* BLE_GAP_SEC_STATUS_PAIRING_NOT_SUPP */
    movs    r2, #0
    movs    r3, #0
    svc     #SVC_SD_GAP_SEC_PARAMS_REPLY
    mov     r0, r6
    movs    r1, #0x13
    svc     #SVC_SD_GAP_DISCONNECT
    b       .Lsbp_evt_loop
1:
    ldr     r2, =ble_pair_failures
    ldr     r3, [r2]
    adds    r3, r3, #1
    str     r3, [r2]
    cmp     r3, #3
    blo     2f
    subs    r3, r3, #3
    cmp     r3, #6; it hi; movhi r3, #6
    ldr     r1, =60000
    lsls    r1, r1, r3
    ldr     r2, =3600000
    cmp     r1, r2; it hi; movhi r1, r2
    ldr     r2, =ble_fixed_pin      /* 0 = random PIN per pairing: short flat pause */
    ldr     r2, [r2]
    cmp     r2, #0
    bne     4f
    ldr     r1, =BLE_LOCKOUT_RANDOM_MS
4:
    adds    r1, r8, r1
    cbnz    r1, 3f
    movs    r1, #1
3:  str     r1, [r0]
2:
    ldr     r0, =ble_pairing_started
    movs    r1, #1
    strb    r1, [r0]

    /* sec_params: [0x07 (bond|mitm|lesc, DISPLAY_ONLY), 7, 16, 0x01 (own enc), 0x02 (peer id)] */
    movs    r0, #0x07; strb r0, [sp, #4]
    movs    r0, #7;    strb r0, [sp, #5]
    movs    r0, #16;   strb r0, [sp, #6]
    movs    r0, #0x01; strb r0, [sp, #7]
    movs    r0, #0x02; strb r0, [sp, #8]

    /* KeySet (32B = 8 pointers) @ sp+12 */
    movs    r0, #0
    ldr     r1, =sh_own_enc; str r1, [sp, #12]
    str     r0, [sp, #16]
    str     r0, [sp, #20]
    ldr     r1, =sh_own_pk;  str r1, [sp, #24]
    str     r0, [sp, #28]
    ldr     r1, =sh_peer_id; str r1, [sp, #32]
    str     r0, [sp, #36]
    ldr     r1, =sh_peer_pk; str r1, [sp, #40]

    mov     r0, r6
    movs    r1, #0
    add     r2, sp, #4
    add     r3, sp, #12
    svc     #SVC_SD_GAP_SEC_PARAMS_REPLY
    b       .Lsbp_evt_loop

/* --- 0x15 BLE_GAP_EVT_PASSKEY_DISPLAY --- */
.Levt_passkey:
    movs    r0, #0
    movs    r1, #0
    movs    r2, #10
1:  adds    r3, r1, #8
    ldrb    r3, [r4, r3]
    subs    r3, r3, #'0'
    cmp     r3, #9; it hi; movhi r3, #0
    mla     r0, r0, r2, r3
    adds    r1, r1, #1
    cmp     r1, #6
    blo     1b
    ldr     r1, =g_ui_ble_pin;        str r0, [r1]
    movs    r0, #1
    ldr     r1, =g_ui_ble_pin_active; str r0, [r1]
    ldr     r1, =g_ui_ble_redraw;     str r0, [r1]
    b       .Lsbp_evt_loop

/* --- 0x14 BLE_GAP_EVT_SEC_INFO_REQUEST (Bonded Reconnect!) --- */
.Levt_sec_info:
    ldr     r0, =ble_diag_w1
    ldr     r1, [r0]
    add     r1, r1, #0x01000000     /* sec_info_cnt++ */
    str     r1, [r0]
    /* ev[8..15]=addr7, ev[16..18]=ediv, ev[18..26]=rand8 */
    ldrh    r7, [r4, #16]           /* ediv */
    mov     r0, r7
    movs    r1, #18
1:  ldrb    r2, [r4, r1]
    orrs    r0, r0, r2
    adds    r1, r1, #1
    cmp     r1, #26
    blo     1b
    mov     r9, r0                  /* r9 != 0 -> legacy bond lookup; r9 == 0 -> LESC addr/IRK lookup */

    ldr     r10, =g_sd_bond_cnt
    ldr     r10, [r10]
    movs    r5, #0                  /* idx */
.Lsi_loop:
    cmp     r5, r10
    bhs     .Lsi_none
    movs    r0, #BLE_BOND_LEN
    ldr     r1, =g_sd_bonds
    mla     r7, r5, r0, r1          /* r7 = &bonds[idx] */

    cmp     r9, #0
    beq     .Lsi_lesc
    /* Legacy: match ediv (@+40) & rand[8] (@+42) */
    ldrh    r0, [r7, #40]
    ldrh    r1, [r4, #16]
    cmp     r0, r1
    bne     .Lsi_next
    movs    r1, #0
2:  adds    r2, r1, #42; ldrb r2, [r7, r2]
    adds    r3, r1, #18; ldrb r3, [r4, r3]
    cmp     r2, r3
    bne     .Lsi_next
    adds    r1, r1, #1
    cmp     r1, #8
    blo     2b
    b       .Lsi_found

.Lsi_lesc:
    mov     r0, r7
    adds    r1, r4, #8
    bl      _sd_bond_match_peer
    cmp     r0, #0
    bne     .Lsi_found

.Lsi_next:
    adds    r5, r5, #1
    b       .Lsi_loop

.Lsi_found:
    adds    r1, r7, #23             /* &bond.enc_info */
    b       .Lsi_reply
.Lsi_none:
    movs    r1, #0
.Lsi_reply:
    mov     r0, r6
    movs    r2, #0
    movs    r3, #0
    svc     #SVC_SD_GAP_SEC_INFO_REPLY
    b       .Lsbp_evt_loop

/* --- 0x18 BLE_GAP_EVT_LESC_DHKEY_REQUEST --- */
.Levt_dhkey:
    ldr     r7, [r4, #8]            /* peer_pk_le ptr (X_le[32] || Y_le[32]) */
    /* Reverse X_le -> peer_be[0..32] and Y_le -> peer_be[32..64] @ sp+44 */
    add     r0, sp, #44
    mov     r1, r7
    movs    r2, #32
    bl      _sd_rev_copy
    add     r0, sp, #(44 + 32)
    adds    r1, r7, #32
    movs    r2, #32
    bl      _sd_rev_copy

    ldr     r0, =ble_priv_be
    add     r1, sp, #44
    add     r2, sp, #12             /* dhkey_be[32] @ sp+12 */
    bl      mc_p256_ecdh
    cmp     r0, #1
    bne     1f
    /* Reverse dhkey_be @ sp+12 -> dhkey_le @ sp+44 */
    add     r0, sp, #44
    add     r1, sp, #12
    movs    r2, #32
    bl      _sd_rev_copy
    b       2f
1:  /* Bad peer key: a DHKey nobody knows makes the DHKey Check fail. Never reply with a constant. */
    add     r0, sp, #44
    movs    r1, #32
    bl      hal_rng_fill
2:  mov     r0, r6
    add     r1, sp, #44
    svc     #SVC_SD_GAP_LESC_DHKEY_REPLY
    b       .Lsbp_evt_loop

/* --- 0x19 BLE_GAP_EVT_AUTH_STATUS --- */
.Levt_auth_status:
    ldr     r0, =ble_diag_w1
    ldr     r1, [r0]
    bic     r1, r1, #0xFF
    add     r1, r1, #0x00000100     /* auth_cnt++ */
    ldrb    r2, [r4, #8]            /* auth status */
    orr     r1, r1, r2
    str     r1, [r0]
    movs    r0, #0
    ldr     r1, =ble_pairing_started; strb r0, [r1]
    ldr     r1, =g_ui_ble_pin_active
    ldr     r2, [r1]
    str     r0, [r1]
    ldr     r1, =g_ui_ble_pin; str r0, [r1]
    cmp     r2, #0
    beq     1f
    ldr     r1, =g_ui_ble_redraw; movs r2, #1; str r2, [r1]
1:
    ldrb    r0, [r4, #8]            /* status */
    cmp     r0, #0
    bne     .Lsbp_evt_loop

    ldrb    r0, [r4, #10]           /* sm1_levels */
    tst     r0, #0x0C               /* lv3 or lv4 */
    beq     2f
    movs    r0, #0
    ldr     r1, =ble_pair_failures;      str r0, [r1]
    ldr     r1, =ble_pair_lock_until_ms; str r0, [r1]
2:
    ldrb    r0, [r4, #9]            /* flags: bit 2 = bonded */
    tst     r0, #0x04
    beq     .Lsbp_evt_loop

    /* Build 50-byte Bond in sp+12..61: [addr7 | irk16 | enc_info17 | ediv2 | rand8] */
    ldrb    r0, [r4, #13]           /* kdist_peer: bit 1 = id */
    tst     r0, #0x02
    beq     3f
    add     r0, sp, #12
    ldr     r1, =(sh_peer_id + 16)  /* peer_id.addr[7] */
    movs    r2, #7
    bl      _sd_memcpy
    add     r0, sp, #(12 + 7)
    ldr     r1, =sh_peer_id         /* peer_id.irk[16] */
    movs    r2, #16
    bl      _sd_memcpy
    b       4f
3:  add     r0, sp, #12
    ldr     r1, =ble_peer_addr
    movs    r2, #7
    bl      _sd_memcpy
    add     r0, sp, #(12 + 7)
    movs    r1, #16
    bl      _sd_memzero
4:  ldr     r7, =sh_own_enc
    add     r0, sp, #(12 + 23)
    mov     r1, r7                  /* own_enc.enc_info[17] */
    movs    r2, #17
    bl      _sd_memcpy
    ldrh    r0, [r7, #18]           /* own_enc.ediv */
    strb    r0, [sp, #(12 + 40)]
    lsrs    r0, r0, #8
    strb    r0, [sp, #(12 + 41)]
    add     r0, sp, #(12 + 42)
    adds    r1, r7, #20             /* own_enc.rand[8] */
    movs    r2, #8
    bl      _sd_memcpy

    /* Replace matching addr[7] in g_sd_bonds or append (evicting oldest at 0 if full) */
    ldr     r9, =g_sd_bond_cnt
    ldr     r10, [r9]
    movs    r5, #0
.Lbs_find:
    cmp     r5, r10
    bhs     .Lbs_append
    movs    r0, #BLE_BOND_LEN
    ldr     r1, =g_sd_bonds
    mla     r7, r5, r0, r1
    movs    r2, #0
5:  ldrb    r0, [r7, r2]
    add     r3, sp, #12
    ldrb    r3, [r3, r2]
    cmp     r0, r3
    bne     6f
    adds    r2, r2, #1
    cmp     r2, #7
    blo     5b
    /* Overwrite existing slot r7 */
    mov     r0, r7
    add     r1, sp, #12
    movs    r2, #BLE_BOND_LEN
    bl      _sd_memcpy
    b       .Lbs_mark_dirty
6:  adds    r5, r5, #1
    b       .Lbs_find

.Lbs_append:
    cmp     r10, #BLE_MAX_BONDS
    blo     7f
    /* Shift slots 1..3 -> 0..2 */
    ldr     r0, =g_sd_bonds
    adds    r1, r0, #BLE_BOND_LEN
    movs    r2, #(3 * BLE_BOND_LEN)
    bl      _sd_memcpy
    movs    r10, #(BLE_MAX_BONDS - 1)
7:  movs    r0, #BLE_BOND_LEN
    ldr     r1, =g_sd_bonds
    mla     r0, r10, r0, r1
    add     r1, sp, #12
    movs    r2, #BLE_BOND_LEN
    bl      _sd_memcpy
    adds    r10, r10, #1
    str     r10, [r9]

.Lbs_mark_dirty:
    ldr     r1, =g_sd_bonds_dirty
    movs    r0, #1
    str     r0, [r1]
    b       .Lsbp_evt_loop

/* --- 0x1A BLE_GAP_EVT_CONN_SEC_UPDATE --- */
.Levt_conn_sec:
    ldrb    r0, [r4, #8]            /* sec_mode: low nibble=sm, high nibble=lv */
    and     r1, r0, #0x0F
    lsrs    r0, r0, #4
    movs    r2, #0
    cmp     r1, #1
    bne     1f
    cmp     r0, #3
    it      hs
    movhs   r2, #1
1:  ldr     r1, =ble_authenticated; strb r2, [r1]
    ldr     r1, =g_ble_connected;   str  r2, [r1]
    /* Request low-power 15..30 ms latency=4 BLE connection interval once authenticated */
    cmp     r2, #0
    beq     .Lsbp_evt_loop
    mov     r0, r6
    ldr     r1, =.Lactive_conn_params
    svc     #SVC_SD_GAP_CONN_PARAM_UPD
    b       .Lsbp_evt_loop

/* --- 0x21 / 0x23 / 0x01 / 0x52 / 0x55 / 0x56 Protocol Plumbing --- */
.Levt_phy_upd:
    movs    r0, #0
    strh    r0, [sp, #4]
    mov     r0, r6
    add     r1, sp, #4
    svc     #SVC_SD_GAP_PHY_UPDATE
    b       .Lsbp_evt_loop

.Levt_dlen_upd:
    mov     r0, r6
    movs    r1, #0
    movs    r2, #0
    svc     #SVC_SD_GAP_DATA_LEN_UPDATE
    b       .Lsbp_evt_loop

.Levt_user_mem:
    mov     r0, r6
    movs    r1, #0
    svc     #SVC_SD_BLE_USER_MEM_REPLY
    b       .Lsbp_evt_loop

.Levt_sys_attr:
    mov     r0, r6
    movs    r1, #0
    movs    r2, #0
    movs    r3, #0
    svc     #SVC_SD_GATTS_SYS_ATTR_SET
    b       .Lsbp_evt_loop

.Levt_mtu_req:
    mov     r0, r6
    movs    r1, #BLE_ATT_MTU
    svc     #SVC_SD_GATTS_MTU_REPLY
    b       .Lsbp_evt_loop

.Levt_timeout:
    mov     r0, r6
    movs    r1, #0x13
    svc     #SVC_SD_GAP_DISCONNECT
    b       .Lsbp_evt_loop

/* --- 0x50 BLE_GATTS_EVT_WRITE (Write Without Response) --- */
.Levt_gatts_write:
    ldrh    r0, [r4, #6]            /* handle */
    ldr     r1, =ble_rx_handle
    ldrh    r1, [r1]
    cmp     r0, r1
    bne     .Lsbp_evt_loop
    ldrh    r1, [r4, #16]           /* len */
    cmp     r1, #BLE_MAX_PAYLOAD
    it      hi
    movhi   r1, #BLE_MAX_PAYLOAD
    adds    r0, r4, #18             /* data */
    bl      _ble_rxq_push
    b       .Lsbp_evt_loop

/* --- 0x51 BLE_GATTS_EVT_RW_AUTHORIZE_REQUEST (Write Request) --- */
.Levt_rw_auth:
    ldrb    r0, [r4, #6]            /* type */
    cmp     r0, #2                  /* BLE_GATTS_AUTHORIZE_TYPE_WRITE */
    bne     .Lsbp_evt_loop

    ldrh    r0, [r4, #8]            /* handle */
    ldrb    r1, [r4, #14]           /* op */
    ldrh    r2, [r4, #16]           /* offset */
    ldrh    r7, [r4, #18]           /* len */
    cmp     r7, #BLE_MAX_PAYLOAD
    it      hi
    movhi   r7, #BLE_MAX_PAYLOAD

    movs    r9, #0                  /* ok = 0 */
    cmp     r1, #1                  /* BLE_GATTS_OP_WRITE_REQ */
    bne     1f
    cmp     r2, #0
    bne     1f
    ldr     r3, =ble_rx_handle
    ldrh    r3, [r3]
    cmp     r0, r3
    bne     1f
    movs    r9, #1
    adds    r0, r4, #20
    mov     r1, r7
    bl      _ble_rxq_push
1:
    /* Build AuthorizeReply (16B) @ sp+12 */
    movs    r0, #2; strb r0, [sp, #12]          /* kind = WRITE */
    movs    r0, #0
    strb    r0, [sp, #13]; strb r0, [sp, #14]; strb r0, [sp, #15]
    cmp     r9, #0
    ite     ne
    movne   r0, #0
    movweq  r0, #0x0106                         /* ATTERR_REQUEST_NOT_SUPPORTED */
    strh    r0, [sp, #16]                       /* gatt_status */
    strb    r9, [sp, #18]                       /* update */
    movs    r0, #0; strb r0, [sp, #19]
    ldrh    r2, [r4, #16]
    strh    r2, [sp, #20]                       /* offset */
    strh    r7, [sp, #22]                       /* len */
    adds    r0, r4, #20
    str     r0, [sp, #24]                       /* data */

    mov     r0, r6
    add     r1, sp, #12
    svc     #SVC_SD_GATTS_RW_AUTH_REPLY
    b       .Lsbp_evt_loop

.Lsbp_after_evts:
    bl      _ble_txq_drain

.Lsbp_exit:
    add     sp, sp, #112
    pop     {r4-r10, pc}
    .size sd_ble_poll, . - sd_ble_poll
    .ltorg

/* void hal_ble_diag(u32 out[4]) — live S140 diagnostics for `ble diag` CLI:
 *   out[0] = (conn_cnt<<16) | (disc_cnt<<8) | last_disc_reason
 *   out[1] = (sec_info_cnt<<24) | (sec_params_cnt<<16) | (auth_cnt<<8) | last_auth_status
 *   out[2] = last 4 BLE event IDs (most recent in LSB)
 *   out[3] = (dcdc_rc<<24) | (bond_cnt<<22) | (has_conn<<21) | (connected<<20) | (lfclkstat&0x1FFFF) */
    .section .text.hal_ble_diag, "ax", %progbits
    .balign 4
    .global hal_ble_diag
    .type hal_ble_diag, %function
    .thumb_func
hal_ble_diag:
    ldr     r1, =ble_diag_w0
    ldr     r2, [r1]
    str     r2, [r0, #0]
    ldr     r1, =ble_diag_w1
    ldr     r2, [r1]
    str     r2, [r0, #4]
    ldr     r1, =ble_diag_w2
    ldr     r2, [r1]
    str     r2, [r0, #8]
    ldr     r1, =sd_boot_lfclkstat
    ldr     r2, [r1]
    ldr     r3, =0x0001FFFF
    and     r2, r2, r3
    ldr     r1, =sd_dcdc_rc
    ldr     r3, [r1]
    orr     r2, r2, r3, lsl #24
    ldr     r1, =g_ble_connected
    ldr     r3, [r1]
    cmp     r3, #0
    it      ne
    orrne   r2, r2, #(1 << 20)
    ldr     r1, =ble_conn_handle
    ldrh    r3, [r1]
    movw    r1, #BLE_NO_CONN
    cmp     r3, r1
    it      ne
    orrne   r2, r2, #(1 << 21)
    ldr     r1, =g_sd_bond_cnt
    ldr     r3, [r1]
    and     r3, r3, #3
    orr     r2, r2, r3, lsl #22
    str     r2, [r0, #12]
    bx      lr
    .size hal_ble_diag, . - hal_ble_diag
    .ltorg
