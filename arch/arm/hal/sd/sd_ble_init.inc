/* ============================================================================
 * Internal Byte & Crypto Helpers for BLE S140 Stack
 * ============================================================================ */

/* _sd_memcpy(dst=r0, src=r1, len=r2) */
    .section .text._sd_memcpy, "ax", %progbits
    .balign 4
    .type _sd_memcpy, %function
    .thumb_func
_sd_memcpy:
    cmp     r2, #0
    beq     2f
1:  ldrb    r3, [r1], #1
    strb    r3, [r0], #1
    subs    r2, r2, #1
    bne     1b
2:  bx      lr
    .size _sd_memcpy, . - _sd_memcpy

/* _sd_memzero(dst=r0, len=r1) */
    .section .text._sd_memzero, "ax", %progbits
    .balign 4
    .type _sd_memzero, %function
    .thumb_func
_sd_memzero:
    movs    r2, #0
    cmp     r1, #0
    beq     2f
1:  strb    r2, [r0], #1
    subs    r1, r1, #1
    bne     1b
2:  bx      lr
    .size _sd_memzero, . - _sd_memzero

/* _sd_rev_copy(dst=r0, src=r1, len=r2) — reverses byte order */
    .section .text._sd_rev_copy, "ax", %progbits
    .balign 4
    .type _sd_rev_copy, %function
    .thumb_func
_sd_rev_copy:
    cmp     r2, #0
    beq     2f
    adds    r1, r1, r2
1:  ldrb    r3, [r1, #-1]!
    strb    r3, [r0], #1
    subs    r2, r2, #1
    bne     1b
2:  bx      lr
    .size _sd_rev_copy, . - _sd_rev_copy

/* _sd_cfg_set(id=r0, bytes_ptr=r1, len=r2) -> r0 (NRF_SUCCESS=0) */
    .section .text._sd_cfg_set, "ax", %progbits
    .balign 4
    .type _sd_cfg_set, %function
    .thumb_func
_sd_cfg_set:
    push    {r4-r6, lr}
    sub     sp, sp, #20
    mov     r4, r0
    mov     r5, r1
    mov     r6, r2
    mov     r0, sp
    movs    r1, #16
    bl      _sd_memzero
    mov     r0, sp
    mov     r1, r5
    mov     r2, r6
    bl      _sd_memcpy
    mov     r0, r4
    mov     r1, sp
    ldr     r2, =SD_APP_RAM_BASE
    svc     #SVC_SD_BLE_CFG_SET
    add     sp, sp, #20
    pop     {r4-r6, pc}
    .size _sd_cfg_set, . - _sd_cfg_set
    .ltorg

/* _sd_add_nus_char(svc_h=r0, vs_kind=r1, uuid16=r2, props=r3, [sp+0]=md_ptr, [sp+4]=cccd_ptr) -> val_handle or 0 */
    .section .text._sd_add_nus_char, "ax", %progbits
    .balign 4
    .type _sd_add_nus_char, %function
    .thumb_func
_sd_add_nus_char:
    push    {r4-r7, lr}             /* 20B */
    /* Stack (68B -> 20+68 = 88B, 8B aligned):
     *   [sp+0..3]    Uuid (4B)
     *   [sp+4..11]   CharHandles (8B)
     *   [sp+12..31]  Attr (20B)
     *   [sp+32..59]  CharMd (28B)
     *   [sp+88]      md_ptr
     *   [sp+92]      cccd_ptr */
    sub     sp, sp, #68
    mov     r4, r0                  /* svc_h */
    mov     r5, r1                  /* vs_kind */
    mov     r6, r2                  /* uuid16 */
    mov     r7, r3                  /* props */

    mov     r0, sp
    movs    r1, #60
    bl      _sd_memzero

    /* Uuid @ sp+0 */
    strh    r6, [sp, #0]
    strb    r5, [sp, #2]

    /* CharMd @ sp+32 (28B) */
    strb    r7, [sp, #32]           /* props */
    ldr     r0, [sp, #92]           /* cccd_ptr */
    str     r0, [sp, #(32 + 20)]    /* cccd_md */

    /* Attr @ sp+12 (20B) */
    mov     r0, sp
    str     r0, [sp, #(12 + 0)]     /* uuid = &Uuid */
    ldr     r0, [sp, #88]           /* md_ptr */
    str     r0, [sp, #(12 + 4)]     /* md */
    movs    r0, #1
    strh    r0, [sp, #(12 + 8)]     /* init_len = 1 */
    movs    r0, #BLE_MAX_PAYLOAD
    strh    r0, [sp, #(12 + 12)]    /* max_len = 244 */

    mov     r0, r4
    add     r1, sp, #32             /* &CharMd */
    add     r2, sp, #12             /* &Attr */
    add     r3, sp, #4              /* &CharHandles */
    svc     #SVC_SD_GATTS_CHAR_ADD
    cmp     r0, #0
    ite     eq
    ldrheq  r0, [sp, #4]            /* handles.value_handle */
    movne   r0, #0
    add     sp, sp, #68
    pop     {r4-r7, pc}
    .size _sd_add_nus_char, . - _sd_add_nus_char

/* _sd_gen_lesc_keypair() -> 1=ok, 0=err */
    .section .text._sd_gen_lesc_keypair, "ax", %progbits
    .balign 4
    .type _sd_gen_lesc_keypair, %function
    .thumb_func
_sd_gen_lesc_keypair:
    push    {r4, lr}
    sub     sp, sp, #64             /* pub64_be */
    movs    r4, #4
1:  ldr     r0, =ble_priv_be
    movs    r1, #32
    bl      hal_rng_fill
    ldr     r0, =ble_priv_be
    mov     r1, sp
    bl      mc_p256_pubkey
    cmp     r0, #1
    beq     2f
    subs    r4, r4, #1
    bne     1b
    movs    r0, #0
    add     sp, sp, #64
    pop     {r4, pc}
2:  /* Reverse X_be -> X_le and Y_be -> Y_le into sh_own_pk[64] */
    ldr     r0, =sh_own_pk
    mov     r1, sp
    movs    r2, #32
    bl      _sd_rev_copy
    ldr     r0, =(sh_own_pk + 32)
    add     r1, sp, #32
    movs    r2, #32
    bl      _sd_rev_copy
    movs    r0, #1
    add     sp, sp, #64
    pop     {r4, pc}
    .size _sd_gen_lesc_keypair, . - _sd_gen_lesc_keypair
    .ltorg

/* _sd_start_advertising() -> r0 (0 = NRF_SUCCESS) */
    .section .text._sd_start_advertising, "ax", %progbits
    .balign 4
    .type _sd_start_advertising, %function
    .thumb_func
_sd_start_advertising:
    push    {r4, lr}
    /* Stack (40B, 8B aligned):
     *   [sp+0..15]  AdvData (16B)
     *   [sp+16..39] AdvParams (24B) */
    sub     sp, sp, #40
    mov     r0, sp
    movs    r1, #40
    bl      _sd_memzero

    /* AdvData @ sp+0 */
    ldr     r0, =sh_adv_buf
    str     r0, [sp, #0]
    movs    r0, #21
    strh    r0, [sp, #4]
    ldr     r0, =sh_scan_buf
    str     r0, [sp, #8]
    ldr     r0, =ble_scan_len
    ldrb    r0, [r0]
    strh    r0, [sp, #12]

    /* AdvParams @ sp+16: 152.5 ms (244 * 0.625 ms, matches official MeshCore & Apple QA1931) */
    movs    r0, #0x01               /* connectable scannable undirected */
    strb    r0, [sp, #16]
    movs    r0, #244                /* 152.5 ms (0.625 ms units) */
    str     r0, [sp, #(16 + 8)]
    movs    r0, #1                  /* 1M PHY */
    strb    r0, [sp, #(16 + 21)]
    strb    r0, [sp, #(16 + 22)]

    ldr     r0, =ble_adv_handle
    mov     r1, sp
    add     r2, sp, #16
    svc     #SVC_SD_GAP_ADV_CONFIGURE
    cmp     r0, #0
    bne     1f

    ldr     r0, =ble_adv_handle
    ldrb    r1, [r0]
    movs    r0, #1                  /* BLE_GAP_TX_POWER_ROLE_ADV */
    movs    r2, #4                  /* +4 dBm (matches official MeshCore BLE_TX_POWER) */
    svc     #SVC_SD_GAP_TX_POWER_SET

    ldr     r0, =ble_adv_handle
    ldrb    r0, [r0]
    movs    r1, #BLE_CONN_TAG
    svc     #SVC_SD_GAP_ADV_START
1:  add     sp, sp, #40
    pop     {r4, pc}
    .size _sd_start_advertising, . - _sd_start_advertising
    .ltorg

/* Build UTF-8-safe truncated name "<pfx><node_name>" (<=29B) into sh_scan_buf+2,
 * set GAP device name & sh_scan_buf header -> returns name_len in r0 */
    .section .text._sd_build_and_set_name, "ax", %progbits
    .balign 4
    .type _sd_build_and_set_name, %function
    .thumb_func
_sd_build_and_set_name:
    /* r0 = node_name (cstr), r1 = is_ota (0="MeshCore-", 1="MeshCore-OTA-") */
    push    {r4-r7, lr}
    sub     sp, sp, #8
    mov     r4, r0                  /* node_name */
    ldr     r6, =(sh_scan_buf + 2)
    movs    r7, #0                  /* len */
    /* v1.19 (#3754): custom BLE name overrides "MeshCore-<node_name>" when is_ota == 0 */
    cmp     r1, #0
    bne     .Lsbn_ota_pfx
    ldr     r0, =g_comp_ble_name
    cmp     r0, #0
    beq     .Lsbn_mc_pfx
    ldrb    r2, [r0, #0]
    cmp     r2, #0
    beq     .Lsbn_mc_pfx
    mov     r4, r0
    b       2f
.Lsbn_ota_pfx:
    ldr     r5, =.Ls_ota_pfx
    b       1f
.Lsbn_mc_pfx:
    ldr     r5, =.Ls_mc_pfx
1:  ldrb    r0, [r5], #1
    cbz     r0, 2f
    strb    r0, [r6, r7]
    adds    r7, r7, #1
    b       1b
2:  cmp     r4, #0
    beq     6f
3:  cmp     r7, #29
    bhs     4f
    ldrb    r0, [r4], #1
    cbz     r0, 6f
    strb    r0, [r6, r7]
    adds    r7, r7, #1
    b       3b
4:  /* Truncated at 29B: if next byte [r4] is UTF-8 continuation (10xxxxxx), back up to lead byte */
    ldrb    r0, [r4, #0]
    and     r0, r0, #0xC0
    cmp     r0, #0x80
    bne     6f
5:  cmp     r7, #9
    bls     6f
    subs    r7, r7, #1
    ldrb    r0, [r6, r7]
    and     r0, r0, #0xC0
    cmp     r0, #0x80
    beq     5b

6:  /* Populate sh_scan_buf[0..2] */
    ldr     r0, =sh_scan_buf
    adds    r1, r7, #1
    strb    r1, [r0, #0]
    movs    r1, #0x09               /* AD_TYPE_COMPLETE_LOCAL_NAME */
    strb    r1, [r0, #1]
    adds    r1, r7, #2
    ldr     r0, =ble_scan_len
    strb    r1, [r0]

    /* SD_BLE_GAP_DEVICE_NAME_SET(&sec_none, sh_scan_buf+2, name_len) */
    movs    r0, #0
    str     r0, [sp, #0]
    mov     r0, sp
    mov     r1, r6
    mov     r2, r7
    svc     #SVC_SD_GAP_DEV_NAME_SET

    mov     r0, r7
    add     sp, sp, #8
    pop     {r4-r7, pc}
    .size _sd_build_and_set_name, . - _sd_build_and_set_name

    .ltorg

/* ============================================================================
 * Bond Matching & IRK RPA Resolution (50-byte MCRS CompBlob::Bonds format)
 *   Bond[50]: +0 addr[7], +7 irk[16], +23 enc_info[17], +40 ediv(u16), +42 rand[8]
 * ============================================================================ */

/* _sd_bond_match_peer(bond_ptr=r0, addr7=r1) -> 1=match, 0=no */
    .section .text._sd_bond_match_peer, "ax", %progbits
    .balign 4
    .type _sd_bond_match_peer, %function
    .thumb_func
_sd_bond_match_peer:
    push    {r4-r7, lr}
    /* Stack (212B -> 20+212 = 232B, 8B aligned):
     *   [sp+0..175]   aes_rk[176]
     *   [sp+176..191] key_be[16]
     *   [sp+192..207] block[16] (encrypted in-place by mc_aes128_encrypt_block!) */
    sub     sp, sp, #212
    mov     r4, r0                  /* bond */
    mov     r5, r1                  /* addr7 */

    /* 1. Direct identity address match: (a[0]>>1)==(b[0]>>1) && a[1..7]==b[1..7] */
    ldrb    r0, [r5, #0]
    ldrb    r1, [r4, #0]
    lsrs    r2, r0, #1
    lsrs    r3, r1, #1
    cmp     r2, r3
    bne     .Lbmp_chk_rpa
    movs    r3, #1
1:  ldrb    r6, [r5, r3]
    ldrb    r7, [r4, r3]
    cmp     r6, r7
    bne     .Lbmp_chk_rpa
    adds    r3, r3, #1
    cmp     r3, #7
    blo     1b
    b       .Lbmp_yes

.Lbmp_chk_rpa:
    /* 2. Resolvable Private Address: kind == 2 && bond->irk != [0; 16] */
    cmp     r2, #2
    bne     .Lbmp_no
    movs    r0, #0
    movs    r3, #7
2:  ldrb    r1, [r4, r3]
    orrs    r0, r0, r1
    adds    r3, r3, #1
    cmp     r3, #23
    blo     2b
    cmp     r0, #0
    beq     .Lbmp_no

    /* ah(IRK, prand) per ble.rs:381-388:
     *   key_be = reverse(bond->irk[0..16])
     *   block  = [0*13, addr[6], addr[5], addr[4]]
     *   out    = AES128_ECB(key_be, block)
     *   match if [out[15], out[14], out[13]] == [addr[1], addr[2], addr[3]] */
    add     r0, sp, #176
    adds    r1, r4, #7
    movs    r2, #16
    bl      _sd_rev_copy

    add     r0, sp, #192
    movs    r1, #16
    bl      _sd_memzero
    ldrb    r0, [r5, #6]; strb r0, [sp, #(192 + 13)]
    ldrb    r0, [r5, #5]; strb r0, [sp, #(192 + 14)]
    ldrb    r0, [r5, #4]; strb r0, [sp, #(192 + 15)]

    add     r0, sp, #176
    mov     r1, sp
    bl      mc_aes128_expand_key
    mov     r0, sp
    add     r1, sp, #192
    bl      mc_aes128_encrypt_block

    ldrb    r0, [sp, #(192 + 15)]; ldrb r1, [r5, #1]; cmp r0, r1; bne .Lbmp_no
    ldrb    r0, [sp, #(192 + 14)]; ldrb r1, [r5, #2]; cmp r0, r1; bne .Lbmp_no
    ldrb    r0, [sp, #(192 + 13)]; ldrb r1, [r5, #3]; cmp r0, r1; bne .Lbmp_no

.Lbmp_yes:
    movs    r0, #1
    add     sp, sp, #212
    pop     {r4-r7, pc}
.Lbmp_no:
    movs    r0, #0
    add     sp, sp, #212
    pop     {r4-r7, pc}
    .size _sd_bond_match_peer, . - _sd_bond_match_peer
    .ltorg

/* ============================================================================
 * Public BLE API: Start, Stop, Set PIN, Update Name, Poll, Send/Recv Frames
 * ============================================================================ */

/* void sd_ble_set_pin(u32 pin) — 0 = random screen passkey; 1..999999 = fixed PIN */
    .section .text.sd_ble_set_pin, "ax", %progbits
    .balign 4
    .global hal_ble_set_pin
    .type hal_ble_set_pin, %function
    .thumb_func
hal_ble_set_pin:
    .global sd_ble_set_pin
    .type sd_ble_set_pin, %function
    .thumb_func
sd_ble_set_pin:
    push    {r4-r5, lr}
    sub     sp, sp, #16
    ldr     r1, =ble_fixed_pin
    str     r0, [r1]
    movs    r2, #0                  /* owner action: lift the pairing lockout */
    ldr     r1, =ble_pair_failures;      str r2, [r1]
    ldr     r1, =ble_pair_lock_until_ms; str r2, [r1]
    ldr     r1, =sd_ble_running
    ldr     r1, [r1]
    cmp     r1, #0
    beq     3f
    cmp     r0, #0
    beq     2f

    /* Format 6 ASCII digits into sh_passkey[0..5] */
    ldr     r1, =1000000
    udiv    r2, r0, r1
    mls     r0, r2, r1, r0
    ldr     r4, =sh_passkey
    movs    r5, #6
    movs    r1, #10
1:  subs    r5, r5, #1
    udiv    r2, r0, r1
    mls     r3, r2, r1, r0
    adds    r3, r3, #'0'
    strb    r3, [r4, r5]
    mov     r0, r2
    cmp     r5, #0
    bne     1b

    str     r4, [sp, #0]
    movs    r0, #0
    str     r0, [sp, #4]
    str     r0, [sp, #8]
    str     r0, [sp, #12]
    movs    r0, #0x22               /* BLE_GAP_OPT_PASSKEY */
    mov     r1, sp
    svc     #SVC_SD_BLE_OPT_SET
    b       3f
2:  /* Clear static passkey option (NULL ptr -> SoftDevice generates random PIN per pairing) */
    movs    r0, #0
    str     r0, [sp, #0]
    str     r0, [sp, #4]
    str     r0, [sp, #8]
    str     r0, [sp, #12]
    movs    r0, #0x22
    mov     r1, sp
    svc     #SVC_SD_BLE_OPT_SET
3:  add     sp, sp, #16
    pop     {r4-r5, pc}
    .size sd_ble_set_pin, . - sd_ble_set_pin
    .ltorg

/* void sd_ble_update_name(const char *node_name, u32 is_ota) */
    .section .text.sd_ble_update_name, "ax", %progbits
    .balign 4
    .global hal_ble_update_name
    .type hal_ble_update_name, %function
    .thumb_func
hal_ble_update_name:
    .global sd_ble_update_name
    .type sd_ble_update_name, %function
    .thumb_func
sd_ble_update_name:
    push    {r4-r5, lr}
    mov     r4, r0
    mov     r5, r1
    ldr     r2, =sd_ble_running
    ldr     r2, [r2]
    cmp     r2, #0
    beq     2f
    ldr     r0, =ble_conn_handle
    ldrh    r0, [r0]
    movw    r1, #BLE_NO_CONN
    cmp     r0, r1
    bne     1f
    ldr     r0, =ble_adv_handle
    ldrb    r0, [r0]
    svc     #SVC_SD_GAP_ADV_STOP
1:  mov     r0, r4
    mov     r1, r5
    bl      _sd_build_and_set_name
    ldr     r0, =ble_conn_handle
    ldrh    r0, [r0]
    movw    r1, #BLE_NO_CONN
    cmp     r0, r1
    bne     2f
    bl      _sd_start_advertising
2:  pop     {r4-r5, pc}
    .size sd_ble_update_name, . - sd_ble_update_name
    .ltorg

/* u32 sd_ble_start(const char *node_name=r0, u32 pin=r1, const u8 *bonds=r2, u32 bonds_len=r3, [sp+0]=is_ota)
 * Returns 1 if BLE started and advertising, 0 if SoftDevice absent/skipped. */
    .section .text.sd_ble_start, "ax", %progbits
    .balign 4
    .global hal_ble_start
    .type hal_ble_start, %function
    .thumb_func
hal_ble_start:
    .global sd_ble_start
    .type sd_ble_start, %function
    .thumb_func
sd_ble_start:
    push    {r4-r9, lr}             /* 28B */
    sub     sp, sp, #36             /* +36 = 64B (8B aligned); is_ota at [sp, #64] */
    mov     r4, r0                  /* node_name */
    mov     r5, r1                  /* pin */
    mov     r6, r2                  /* bonds_in */
    mov     r7, r3                  /* bonds_len */
    ldr     r8, [sp, #64]           /* is_ota */

    bl      sd_present
    cmp     r0, #0
    beq     .Lsbs_fail

    /* If already running, just update PIN & advertised name and succeed */
    ldr     r0, =sd_ble_running
    ldr     r0, [r0]
    cmp     r0, #0
    beq     .Lsbs_fresh
    mov     r0, r5
    bl      sd_ble_set_pin
    mov     r0, r4
    mov     r1, r8
    bl      sd_ble_update_name
    movs    r0, #1
    b       .Lsbs_ret

.Lsbs_fresh:
    /* Reset queues & connection state */
    movs    r0, #0
    ldr     r1, =ble_rxq_head;       str r0, [r1]
    ldr     r1, =ble_rxq_tail;       str r0, [r1]
    ldr     r1, =ble_rxq_count;      str r0, [r1]
    ldr     r1, =ble_txq_head;       str r0, [r1]
    ldr     r1, =ble_txq_tail;       str r0, [r1]
    ldr     r1, =ble_txq_count;      str r0, [r1]
    ldr     r1, =g_ble_connected;    str r0, [r1]
    ldr     r1, =g_ui_ble_pin;       str r0, [r1]
    ldr     r1, =g_ui_ble_pin_active;str r0, [r1]
    ldr     r1, =g_sd_bonds_dirty;   str r0, [r1]
    ldr     r1, =ble_authenticated;  strb r0, [r1]
    ldr     r1, =ble_pairing_started;strb r0, [r1]
    movw    r0, #BLE_NO_CONN
    ldr     r1, =ble_conn_handle;    strh r0, [r1]
    movs    r0, #0xFF
    ldr     r1, =ble_adv_handle;     strb r0, [r1]

    /* Load initial 50-byte bonds (up to 4) */
    movs    r0, #0
    cmp     r6, #0
    beq     1f
    movs    r1, #BLE_BOND_LEN
    udiv    r0, r7, r1
    cmp     r0, #BLE_MAX_BONDS
    it      hi
    movhi   r0, #BLE_MAX_BONDS
1:  ldr     r1, =g_sd_bond_cnt
    str     r0, [r1]
    cmp     r0, #0
    beq     2f
    movs    r2, #BLE_BOND_LEN
    mul     r2, r0, r2
    ldr     r0, =g_sd_bonds
    mov     r1, r6
    bl      _sd_memcpy
2:
    /* 1. Enable SoftDevice if not yet enabled */
    ldr     r0, =sd_enabled_flag
    ldr     r0, [r0]
    cmp     r0, #0
    bne     .Lsbs_sd_up

    /* Mask all SoftDevice-owned IRQs in NVIC_ICER0 and clear POWER VBUS INTEN */
    ldr     r1, =NVIC_ICER0
    ldr     r0, =0x0200F903
    str     r0, [r1]
    ldr     r1, =NRF_POWER_BASE
    mov     r0, #0x0380
    str     r0, [r1, #PWR_INTENCLR]

    /* Route interrupts through MBR (0x0) -> SoftDevice -> 0x00026000 */
    ldr     r1, =SCB_VTOR
    movs    r0, #0
    str     r0, [r1]
    dsb
    isb
    ldr     r0, =SD_APP_VECTORS
    svc     #SVC_SD_VTOR_SET

    /* LFCLK config from g_board_desc[BDESC_LFCLK_SRC]: XTAL [1,0,0,5=50ppm] or RC [0,16,2,1=500ppm].
     * If LFCLK is already WDT-locked to RC (e.g. soft-reset upgrade from old RC firmware),
     * LFCLKSTAT (0x40000418) reads STATE=1, SRC=0 -> stay on RC this boot instead of failing! */
    ldr     r1, =NRF_POWER_BASE
    ldr     r1, [r1, #0x418]        /* CLOCK->LFCLKSTAT (safe before SD enable) */
    ldr     r2, =sd_boot_lfclkstat
    str     r1, [r2]
    ldr     r0, =g_board_desc
    ldrb    r0, [r0, #BDESC_LFCLK_SRC]
    cmp     r0, #1
    bne     3f
    tst     r1, #(1 << 16)          /* running? */
    beq     29f
    ands    r1, r1, #3              /* SRC: 0=RC, 1=XTAL */
    cmp     r1, #1
    bne     3f                      /* WDT-locked to RC: stay on RC for this soft-reset boot */
29:
    movs    r0, #1; strb r0, [sp, #16]
    movs    r0, #0; strb r0, [sp, #17]; strb r0, [sp, #18]
    movs    r0, #5; strb r0, [sp, #19]  /* NRF_CLOCK_LF_ACCURACY_50_PPM */
    b       4f
3:  movs    r0, #0;  strb r0, [sp, #16]
    movs    r0, #16; strb r0, [sp, #17]
    movs    r0, #2;  strb r0, [sp, #18]
    movs    r0, #1;  strb r0, [sp, #19]
4:  add     r0, sp, #16
    ldr     r1, =_sd_fault_handler
    svc     #SVC_SD_ENABLE
    cmp     r0, #0
    bne     .Lsbs_restore_vtor

    ldr     r1, =sd_enabled_flag
    movs    r0, #1
    str     r0, [r1]

    /* Re-enable REG1 DC/DC under SoftDevice on DCDC-capable boards (SD enable resets DCDCEN=0!) */
    ldr     r0, =g_board_desc
    ldr     r0, [r0, #BDESC_HW_CAPS]
    tst     r0, #HW_CAP_DCDC
    beq     41f
    movs    r0, #1                  /* NRF_POWER_DCDC_ENABLE */
    svc     #SVC_SD_POWER_DCDC_MODE_SET
    ldr     r1, =sd_dcdc_rc
    str     r0, [r1]
41:

    /* Enable SoftDevice USB VBUS events & keep 32 MHz HFCLK alive if USB plugged in! */
    movs    r0, #1; svc #SVC_SD_USBDETECTED_EN
    movs    r0, #1; svc #SVC_SD_USBREMOVED_EN
    movs    r0, #1; svc #SVC_SD_USBPWRRDY_EN
    bl      sd_usbregstatus_get
    tst     r0, #1
    beq     5f
    bl      sd_ensure_usb_hfclk
5:
    /* Enable SWI2_EGU2 (IRQ 22) at priority P6 (0xC0) */
    ldr     r1, =NVIC_IPR_SWI2
    movs    r0, #0xC0
    strb    r0, [r1]
    mov     r0, #SWI2_IRQ_BIT
    ldr     r1, =NVIC_ICPR0; str r0, [r1]
    ldr     r1, =NVIC_ISER0; str r0, [r1]

.Lsbs_sd_up:
    /* 2. Configure & enable BLE stack (RAM base = 0x20004000) */
    movs    r0, #0x20; ldr r1, =.Lcfg_gap;    movs r2, #6; bl _sd_cfg_set
    movs    r0, #0x23; ldr r1, =.Lcfg_gatt;   movs r2, #4; bl _sd_cfg_set
    movs    r0, #0x22; ldr r1, =.Lcfg_gatts;  movs r2, #3; bl _sd_cfg_set
    movs    r0, #0x40; ldr r1, =.Lcfg_roles;  movs r2, #5; bl _sd_cfg_set
    movs    r0, #0x01; ldr r1, =.Lcfg_vsuuid; movs r2, #1; bl _sd_cfg_set

    ldr     r0, =SD_APP_RAM_BASE
    str     r0, [sp, #16]
    add     r0, sp, #16
    svc     #SVC_SD_BLE_ENABLE
    cmp     r0, #0
    bne     .Lsbs_fail_sd

    /* 3. Register Nordic UART Service (0x0001), RX (0x0002), TX (0x0003) */
    movs    r0, #0
    str     r0, [sp, #16]           /* sp+16: vs_kind (u8) */
    str     r0, [sp, #20]           /* sp+20: svc_handle (u16) */
    ldr     r0, =.Lnus_base_uuid
    add     r1, sp, #16
    svc     #SVC_SD_BLE_UUID_VS_ADD
    cmp     r0, #0
    bne     .Lsbs_fail_sd

    ldrb    r9, [sp, #16]           /* r9 = vs_kind */
    movs    r0, #1
    strh    r0, [sp, #24]           /* Uuid.uuid = 0x0001 */
    strb    r9, [sp, #26]           /* Uuid.kind = vs_kind */
    movs    r0, #1                  /* BLE_GATTS_SRVC_TYPE_PRIMARY */
    add     r1, sp, #24
    add     r2, sp, #20
    svc     #SVC_SD_GATTS_SERVICE_ADD
    cmp     r0, #0
    bne     .Lsbs_fail_sd

    /* RX AttrMd @ sp+24: read=0x00, write=0x31 (SEC_AUTH), flags=0x13 (vlen|stack|wr_auth) */
    movs    r0, #0x00; strb r0, [sp, #24]
    movs    r0, #0x31; strb r0, [sp, #25]
    movs    r0, #0x13; strb r0, [sp, #26]
    add     r0, sp, #24; str r0, [sp, #0]
    movs    r0, #0;      str r0, [sp, #4]
    ldrh    r0, [sp, #20]
    mov     r1, r9
    movs    r2, #0x0002             /* NUS_RX */
    movs    r3, #0x0C               /* Write | WriteNoRsp */
    bl      _sd_add_nus_char
    cmp     r0, #0
    beq     .Lsbs_fail_sd
    ldr     r1, =ble_rx_handle
    strh    r0, [r1]

    /* TX AttrMd @ sp+24: read=0x31, write=0x00, flags=0x03; CCCD @ sp+28: [0x11, 0x31, 0x02] */
    movs    r0, #0x31; strb r0, [sp, #24]
    movs    r0, #0x00; strb r0, [sp, #25]
    movs    r0, #0x03; strb r0, [sp, #26]
    movs    r0, #0x11; strb r0, [sp, #28]
    movs    r0, #0x31; strb r0, [sp, #29]
    movs    r0, #0x02; strb r0, [sp, #30]
    add     r0, sp, #24; str r0, [sp, #0]
    add     r0, sp, #28; str r0, [sp, #4]
    ldrh    r0, [sp, #20]
    mov     r1, r9
    movs    r2, #0x0003             /* NUS_TX */
    movs    r3, #0x12               /* Read | Notify */
    bl      _sd_add_nus_char
    cmp     r0, #0
    beq     .Lsbs_fail_sd
    ldr     r1, =ble_tx_handle
    strh    r0, [r1]

    /* 4. Mark running, set GAP Device Name, Passkey, and generate LESC P-256 keypair */
    ldr     r1, =sd_ble_running
    movs    r0, #1
    str     r0, [r1]

    mov     r0, r4
    mov     r1, r8
    bl      _sd_build_and_set_name

    cmp     r5, #0
    beq     6f
    mov     r0, r5
    bl      sd_ble_set_pin
6:
    bl      _sd_gen_lesc_keypair
    cmp     r0, #0
    beq     .Lsbs_fail_sd

    /* 5. Build 21-byte Advertising Data: Flags(0x06) + Complete 128b UUID(NUS 0x0001) */
    ldr     r4, =sh_adv_buf
    movs    r0, #2;    strb r0, [r4, #0]
    movs    r0, #0x01; strb r0, [r4, #1]
    movs    r0, #0x06; strb r0, [r4, #2]
    movs    r0, #17;   strb r0, [r4, #3]
    movs    r0, #0x07; strb r0, [r4, #4]
    adds    r0, r4, #5
    ldr     r1, =.Lnus_base_uuid
    movs    r2, #16
    bl      _sd_memcpy
    movs    r0, #0x01; strb r0, [r4, #(5 + 12)]
    movs    r0, #0x00; strb r0, [r4, #(5 + 13)]

    bl      _sd_start_advertising
    cmp     r0, #0
    bne     .Lsbs_fail_sd

    movs    r0, #1
    b       .Lsbs_ret

.Lsbs_restore_vtor:
    ldr     r1, =SCB_VTOR
    ldr     r0, =SD_APP_VECTORS
    str     r0, [r1]
    dsb
    isb
    b       .Lsbs_fail

.Lsbs_fail_sd:
    bl      sd_disable_if_enabled
.Lsbs_fail:
    movs    r0, #0
.Lsbs_ret:
    add     sp, sp, #36
    pop     {r4-r9, pc}
    .size sd_ble_start, . - sd_ble_start
    .ltorg

/* Legacy 0-arg hook (starts OTA window with random PIN if called directly) */
    .section .text.sd_ble_init_hook, "ax", %progbits
    .balign 4
    .global sd_ble_init_hook
    .type sd_ble_init_hook, %function
    .thumb_func
sd_ble_init_hook:
    push    {lr}
    sub     sp, sp, #8
    movs    r0, #1
    str     r0, [sp, #0]
    movs    r0, #0
    ldr     r1, =123456
    movs    r2, #0
    movs    r3, #0
    bl      sd_ble_start
    add     sp, sp, #8
    pop     {pc}
    .size sd_ble_init_hook, . - sd_ble_init_hook
    .ltorg

/* void sd_ble_stop() — disconnects active link and stops SoftDevice */
    .section .text.sd_ble_stop, "ax", %progbits
    .balign 4
    .global hal_ble_stop
    .type hal_ble_stop, %function
    .thumb_func
hal_ble_stop:
    .global sd_ble_stop
    .type sd_ble_stop, %function
    .thumb_func
sd_ble_stop:
    push    {lr}
    ldr     r0, =sd_ble_running
    ldr     r0, [r0]
    cmp     r0, #0
    beq     2f
    ldr     r0, =ble_conn_handle
    ldrh    r0, [r0]
    movw    r1, #BLE_NO_CONN
    cmp     r0, r1
    beq     1f
    movs    r1, #0x13               /* REMOTE_USER_TERMINATED_CONNECTION */
    svc     #SVC_SD_GAP_DISCONNECT
    movs    r0, #150
    bl      hal_delay_ms
1:  bl      sd_disable_if_enabled
2:  pop     {pc}
    .size sd_ble_stop, . - sd_ble_stop

    .ltorg
