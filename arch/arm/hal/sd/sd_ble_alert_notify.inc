/* T096 companion inbox notification admission (no general TX queue change). */
    .pushsection .text.sd_ble_try_notify, "ax", %progbits
/* Send only when earlier replies have drained, and only report actual HVX
 * admission. The legacy software queue cannot tell whether a later HVX
 * call failed (e.g. unsubscribed CCCD). The caller retains the inbox slot
 * and retries a refused next-message reply separately. */
    .global sd_ble_try_notify
    .type sd_ble_try_notify, %function
    .thumb_func
sd_ble_try_notify:
    cbz     r1, 2f
    cmp     r1, #BLE_MAX_PAYLOAD
    bhi     2f
    ldr     r2, =g_ble_connected
    ldr     r2, [r2]
    cbz     r2, 2f
    ldr     r2, =ble_txq_count
    ldr     r2, [r2]
    cbnz    r2, 2f
    push    {r4, lr}
    sub     sp, #24
    mov     r4, r1
    strh    r4, [sp, #16]          /* p_len in/out */
    str     r0, [sp, #12]          /* p_data */
    ldr     r0, =ble_tx_handle
    ldrh    r0, [r0]
    strh    r0, [sp, #0]           /* handle */
    movs    r0, #1                 /* notification type, flags zero */
    strh    r0, [sp, #2]
    movs    r0, #0
    str     r0, [sp, #4]           /* offset and padding */
    add     r0, sp, #16
    str     r0, [sp, #8]
    ldr     r0, =ble_conn_handle
    ldrh    r0, [r0]
    mov     r1, sp
#ifdef MC_ALERT_TEST_REGS
    bl      mc_alert_test_hvx
#else
    svc     #SVC_SD_GATTS_HVX
#endif
    cmp     r0, #0
    bne     1f
    ldrh    r1, [sp, #16]
    cmp     r1, r4
    it      eq
    moveq   r0, #1
    b       3f
1:  movs    r0, #0
3:  add     sp, #24
    pop     {r4, pc}
2:  movs    r0, #0
    bx      lr
    .size sd_ble_try_notify, . - sd_ble_try_notify
    .ltorg
    .popsection

/* An unauthenticated connection is still a live physical BLE link. */
    .pushsection .text.sd_ble_alert_has_link, "ax", %progbits
    .balign 4
    .global sd_ble_alert_has_link
    .type sd_ble_alert_has_link, %function
    .thumb_func
sd_ble_alert_has_link:
    ldr     r0, =ble_conn_handle
    ldrh    r0, [r0]
    movw    r1, #BLE_NO_CONN
    cmp     r0, r1
    ite     eq
    moveq   r0, #0
    movne   r0, #1
    bx      lr
    .size sd_ble_alert_has_link, . - sd_ble_alert_has_link
    .ltorg
    .popsection

/* Clear pending requests, not the radio inbox, on a physical disconnect. */
    .pushsection .text.sd_ble_alert_reset_rx, "ax", %progbits
#ifdef MC_ALERT_TEST_REGS
    .global sd_ble_alert_reset_rx
#endif
    .type sd_ble_alert_reset_rx, %function
    .thumb_func
sd_ble_alert_reset_rx:
    movs    r0, #0
    ldr     r1, =g_comp_ble_sync_pending
    strb    r0, [r1]
    ldr     r1, =ble_rxq_count
    str     r0, [r1]
    ldr     r1, =ble_rxq_head
    str     r0, [r1]
    ldr     r1, =ble_rxq_tail
    str     r0, [r1]
    bx      lr
    .size sd_ble_alert_reset_rx, . - sd_ble_alert_reset_rx
    .ltorg
    .popsection
