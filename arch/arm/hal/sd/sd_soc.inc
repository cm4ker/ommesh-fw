/* ============================================================================
 * MeshCore Pure ARM Thumb-2 — Nordic SoftDevice S140 6.1.1 BLE NUS + LESC Driver
 *
 * Full over-the-air 2.4 GHz Bluetooth LE peripheral stack over S140 6.1.1 SVCs
 * (resident below 0x00026000 on Heltec T096, ProMicro, T114, MeshPocket):
 *   - Safe coexistence with bare-metal USBD CDC-ACM, RTC1, WDT, SAADC, SX1262:
 *       * Priority-safe NVIC setup (SWI2_EGU2 @ P6 = 0xC0)
 *       * VBUS + HFCLK management via SVC (keeps USB 32 MHz XTAL alive!)
 *       * Synchronous flash erase/write via SVC 0x28/0x29 + SoC event poll
 *       * Clean SoftDevice teardown before 1200-baud UF2 reset or SRAM OTA
 *   - Nordic UART Service (6E400001-B5A3-F393-E0A9-E50E24DCCA9E):
 *       * RX (0x0002, Write + WriteNoRsp, SEC_AUTHENTICATED, wr_auth flow ctrl)
 *       * TX (0x0003, Read + Notify, SEC_AUTHENTICATED, CCCD)
 *       * ATT MTU 247, DLE + 1M/2M PHY negotiation, +8 dBm TX power
 *       * 8-slot RX frame queue + 16-slot TX notification FIFO (lossless sync!)
 *   - LE Secure Connections (LESC) Passkey Pairing:
 *       * Constant-time NIST P-256 keypair & ECDH via mc_p256_pubkey/mc_p256_ecdh
 *       * Live 6-digit passkey display (g_ui_ble_pin / g_ui_ble_pin_active)
 *       * 4-slot 50-byte MCRS-compatible Bond store + AES-128 IRK RPA resolution
 *       * Exponential brute-force lockout (3 free -> 60s..3600s; abandoned reset)
 * ============================================================================ */
    .syntax unified
    .cpu cortex-m4
    .thumb
    .include "meshcore_consts.inc"

    .equ SD_INFO_BASE,                  0x00003000
    .equ SD_INFO_MAGIC,                 0x51B1E5DB
    .equ SD_APP_VECTORS,                0x00026000
    .equ SD_APP_RAM_BASE,               0x20004000
    .equ SD_FWID_S140_6_1_1,            0x00B6

    .equ SCB_VTOR,                      0xE000ED08
    .equ NVIC_ISER0,                    0xE000E100
    .equ NVIC_ICER0,                    0xE000E180
    .equ NVIC_ICPR0,                    0xE000E280
    .equ NVIC_IPR_SWI2,                 0xE000E416  /* IRQ 22 priority byte */
    .equ SWI2_IRQ_BIT,                  (1 << 22)

    .equ NRF_POWER_BASE,                0x40000000
    .equ CLK_TASKS_HFCLKSTART,          0x000
    .equ CLK_EVENTS_HFSTARTED,          0x100
    .equ PWR_INTENCLR,                  0x308
    .equ POWER_USBREGSTATUS,            0x438
    .equ PWR_DCDCEN,                    0x578

    .include "board_desc_consts.inc"

    /* --- S140 6.1.1 Supervisor Call Numbers --- */
    .equ SVC_SD_ENABLE,                 0x10
    .equ SVC_SD_DISABLE,                0x11
    .equ SVC_SD_VTOR_SET,               0x13
    .equ SVC_SD_FLASH_ERASE,            0x28
    .equ SVC_SD_FLASH_WRITE,            0x29
    .equ SVC_SD_RAND_GET,               0x31
    .equ SVC_SD_SYS_OFF,                0x33
    .equ SVC_SD_POWER_DCDC_MODE_SET,    0x3F
    .equ SVC_SD_APP_EVT_WAIT,           0x41
    .equ SVC_SD_HFCLK_REQ,              0x42
    .equ SVC_SD_HFCLK_REL,              0x43
    .equ SVC_SD_HFCLK_IS_RUN,           0x44
    .equ SVC_SD_EVT_GET,                0x4B
    .equ SVC_SD_TEMP_GET,               0x4C
    .equ SVC_SD_USBPWRRDY_EN,           0x4D
    .equ SVC_SD_USBDETECTED_EN,         0x4E
    .equ SVC_SD_USBREMOVED_EN,          0x4F
    .equ SVC_SD_USBREGSTATUS_GET,       0x50

    .equ SVC_SD_BLE_ENABLE,             0x60
    .equ SVC_SD_BLE_EVT_GET,            0x61
    .equ SVC_SD_BLE_UUID_VS_ADD,        0x62
    .equ SVC_SD_BLE_USER_MEM_REPLY,     0x66
    .equ SVC_SD_BLE_OPT_SET,            0x67
    .equ SVC_SD_BLE_CFG_SET,            0x69
    .equ SVC_SD_GAP_ADV_CONFIGURE,      0x72
    .equ SVC_SD_GAP_ADV_START,          0x73
    .equ SVC_SD_GAP_ADV_STOP,           0x74
    .equ SVC_SD_GAP_CONN_PARAM_UPD,     0x75
    .equ SVC_SD_GAP_DISCONNECT,         0x76
    .equ SVC_SD_GAP_TX_POWER_SET,       0x77
    .equ SVC_SD_GAP_DEV_NAME_SET,       0x7C
    .equ SVC_SD_GAP_SEC_PARAMS_REPLY,   0x7F
    .equ SVC_SD_GAP_LESC_DHKEY_REPLY,   0x81
    .equ SVC_SD_GAP_SEC_INFO_REPLY,     0x86
    .equ SVC_SD_GAP_PHY_UPDATE,         0x8F
    .equ SVC_SD_GAP_DATA_LEN_UPDATE,    0x90
    .equ SVC_SD_GATTS_SERVICE_ADD,      0xA8
    .equ SVC_SD_GATTS_CHAR_ADD,         0xAA
    .equ SVC_SD_GATTS_HVX,              0xAE
    .equ SVC_SD_GATTS_RW_AUTH_REPLY,    0xB0
    .equ SVC_SD_GATTS_SYS_ATTR_SET,     0xB1
    .equ SVC_SD_GATTS_MTU_REPLY,        0xB5

    /* --- S140 SoC & BLE Event IDs --- */
    .equ NRF_EVT_FLASH_OP_SUCCESS,      2
    .equ NRF_EVT_FLASH_OP_ERROR,        3
    .equ NRF_EVT_USB_DETECTED,          10
    .equ NRF_EVT_USB_REMOVED,           11
    .equ NRF_ERROR_BUSY,                17
    .equ FAULT_MAGIC_SD,                0x46554C54

    .weak g_fault_marker

    .equ BLE_EVT_USER_MEM_REQ,          0x01
    .equ BLE_GAP_EVT_CONNECTED,         0x10
    .equ BLE_GAP_EVT_DISCONNECTED,      0x11
    .equ BLE_GAP_EVT_SEC_PARAMS_REQ,    0x13
    .equ BLE_GAP_EVT_SEC_INFO_REQ,      0x14
    .equ BLE_GAP_EVT_PASSKEY_DISPLAY,   0x15
    .equ BLE_GAP_EVT_LESC_DHKEY_REQ,    0x18
    .equ BLE_GAP_EVT_AUTH_STATUS,       0x19
    .equ BLE_GAP_EVT_CONN_SEC_UPDATE,   0x1A
    .equ BLE_GAP_EVT_PHY_UPD_REQ,       0x21
    .equ BLE_GAP_EVT_DATA_LEN_UPD_REQ,  0x23
    .equ BLE_GATTS_EVT_WRITE,           0x50
    .equ BLE_GATTS_EVT_RW_AUTH_REQ,     0x51
    .equ BLE_GATTS_EVT_SYS_ATTR_MISS,   0x52
    .equ BLE_GATTS_EVT_MTU_REQ,         0x55
    .equ BLE_GATTS_EVT_TIMEOUT,         0x56

    /* --- BLE Config & Queue Constants --- */
    .equ BLE_CONN_TAG,                  1
    .equ BLE_ATT_MTU,                   247
    .equ BLE_MAX_PAYLOAD,               244
    .equ BLE_NO_CONN,                   0xFFFF
    .equ BLE_BOND_LEN,                  50
    .equ BLE_MAX_BONDS,                 4

    .equ BLE_RXQ_SLOTS,                 8
    .equ BLE_RXQ_STRIDE,                248     /* u16 len + u16 pad + u8 data[244] */
    .equ BLE_TXQ_SLOTS,                 16
    .equ BLE_TXQ_STRIDE,                248     /* u16 len + u16 pad + u8 data[244] */

/* ============================================================================
 * BSS State (4-byte aligned for SoftDevice DMA & struct pointers)
 * ============================================================================ */
    .bss
    .balign 4
    .global sd_enabled_flag
sd_enabled_flag:        .word 0
sd_ble_running:         .word 0
sd_usb_hfclk:           .word 0
sd_flash_busy:          .word 0
sd_flash_bounce_buf:    .space 256      /* 64-word static RAM bounce for S140 flash writes */
    .global sd_evt_pending
sd_evt_pending:         .word 0

    .global g_ble_connected
g_ble_connected:        .word 0
    .global g_ui_ble_pin
g_ui_ble_pin:           .word 0
    .global g_ui_ble_pin_active
g_ui_ble_pin_active:    .word 0
    .global g_ui_ble_redraw
g_ui_ble_redraw:        .word 0

/* BLE Link / Pairing State */
    .section .data.sd_ble_state, "aw", %progbits
    .balign 2
ble_conn_handle:        .hword 0xFFFF
ble_adv_handle:         .byte 0xFF
    .bss
    .balign 2
ble_rx_handle:          .hword 0
ble_tx_handle:          .hword 0
ble_authenticated:      .byte 0
ble_pairing_started:    .byte 0
ble_scan_len:           .byte 0
    .balign 4
ble_fixed_pin:          .word 0
ble_pair_failures:      .word 0
ble_pair_lock_until_ms: .word 0
ble_peer_addr:          .space 8        /* 7B ble_gap_addr_t + 1B pad */
sd_boot_lfclkstat:      .word 0         /* CLOCK->LFCLKSTAT captured before SVC_SD_ENABLE */
sd_dcdc_rc:             .word 0         /* SVC_SD_POWER_DCDC_MODE_SET return code */
ble_diag_w0:            .word 0         /* (conn<<16)|(disc<<8)|disc_reason */
ble_diag_w1:            .word 0         /* (sec_info<<24)|(sec_params<<16)|(auth<<8)|auth_st */
ble_diag_w2:            .word 0         /* last 4 BLE event IDs (most recent in LSB) */

/* Persistent SoftDevice Shared Buffers (must remain valid across SVCs!) */
    .balign 4
sh_evt_buf:             .space 512      /* BLE_EVT_LEN_MAX */
sh_adv_buf:             .space 32       /* 21B used */
sh_scan_buf:            .space 32       /* 2 + name_len used */
sh_passkey:             .space 8        /* 6 ASCII digits */
sh_own_enc:             .space 28       /* EncKey (28B): enc_info[17], pad, ediv(2), rand[8] */
sh_own_pk:              .space 64       /* Own P-256 public key (X_le[32] || Y_le[32]) */
sh_peer_id:             .space 24       /* IdKey (23B + 1B pad): irk[16], addr[7] */
sh_peer_pk:             .space 64       /* Peer P-256 public key (X_le[32] || Y_le[32]) */
ble_priv_be:            .space 32       /* Own P-256 secret scalar (big-endian) */

/* 4-slot MCRS-compatible Bond Table (4 x 50 = 200B) */
    .balign 4
g_sd_bonds:             .space (BLE_MAX_BONDS * BLE_BOND_LEN)
g_sd_bond_cnt:          .word 0
g_sd_bonds_dirty:       .word 0

/* Lockless RX (8 x 248B) and TX (16 x 248B) Frame Queues */
    .balign 4
ble_rxq_head:           .word 0
ble_rxq_tail:           .word 0
ble_rxq_count:          .word 0
ble_rxq_buf:            .space (BLE_RXQ_SLOTS * BLE_RXQ_STRIDE)

    .balign 4
ble_txq_head:           .word 0
ble_txq_tail:           .word 0
ble_txq_count:          .word 0
ble_txq_buf:            .space (BLE_TXQ_SLOTS * BLE_TXQ_STRIDE)

/* ============================================================================
 * Read-Only Constants & UUIDs
 * ============================================================================ */
    .section .rodata.sd_ble, "a", %progbits
    .balign 4
/* Nordic UART Service base UUID (little-endian; bytes 12..13 take u16 UUID) */
.Lnus_base_uuid:
    .byte 0x9E,0xCA,0xDC,0x24,0x0E,0xE5,0xA9,0xE0,0x93,0xF3,0xA3,0xB5,0x00,0x00,0x40,0x6E

/* Low-power active connection parameters (matches official MeshCore):
 * 15..30 ms interval, slave latency 4 (idle wake every 75..150 ms), timeout 5 s */
    .balign 2
.Lactive_conn_params:
    .hword 12, 24, 4, 500
/* Fast connection parameters for OTA upload: 7.5..15 ms, latency 0, timeout 20 s */
    .balign 2
.Lupload_conn_params:
    .hword 6, 12, 0, 2000

/* Config byte templates for SD_BLE_CFG_SET */
.Lcfg_gap:      .byte BLE_CONN_TAG, 0, 1, 0, 6, 0
.Lcfg_gatt:     .byte BLE_CONN_TAG, 0, 247, 0
.Lcfg_gatts:    .byte BLE_CONN_TAG, 0, 2
.Lcfg_roles:    .byte 1, 1, 0, 0, 0
.Lcfg_vsuuid:   .byte 1

.Ls_mc_pfx:     .asciz "MeshCore-"
.Ls_ota_pfx:    .asciz "MeshCore-OTA-"

/* ============================================================================
 * Direct S140 SVC Wrappers & Low-Level SoC Helpers
 * ============================================================================ */
    .section .text.sd_present, "ax", %progbits
    .balign 4
    .weak sd_present
    .type sd_present, %function
    .thumb_func
sd_present:
    ldr     r0, =SD_INFO_BASE
    ldr     r1, [r0, #4]
    ldr     r2, =SD_INFO_MAGIC
    cmp     r1, r2
    bne     1f
    ldr     r1, [r0, #8]
    ldr     r2, =SD_APP_VECTORS
    cmp     r1, r2
    bne     1f
    ldrh    r1, [r0, #12]
    movw    r2, #SD_FWID_S140_6_1_1
    cmp     r1, r2
    bne     1f
    movs    r0, #1
    bx      lr
1:  movs    r0, #0
    bx      lr
    .size sd_present, . - sd_present
    .ltorg

    .section .text.sd_is_enabled, "ax", %progbits
    .balign 4
    .global sd_is_enabled
    .type sd_is_enabled, %function
    .thumb_func
sd_is_enabled:
    ldr     r0, =sd_enabled_flag
    ldr     r0, [r0]
    bx      lr
    .size sd_is_enabled, . - sd_is_enabled
    .ltorg

    .section .text.sd_softdevice_enable, "ax", %progbits
    .balign 4
    .global sd_softdevice_enable
    .type sd_softdevice_enable, %function
    .thumb_func
sd_softdevice_enable:
    svc     #SVC_SD_ENABLE
    bx      lr
    .size sd_softdevice_enable, . - sd_softdevice_enable

    .section .text.sd_softdevice_disable, "ax", %progbits
    .balign 4
    .global sd_softdevice_disable
    .type sd_softdevice_disable, %function
    .thumb_func
sd_softdevice_disable:
    svc     #SVC_SD_DISABLE
    bx      lr
    .size sd_softdevice_disable, . - sd_softdevice_disable

    .section .text.sd_softdevice_vector_table_base_set, "ax", %progbits
    .balign 4
    .global sd_softdevice_vector_table_base_set
    .type sd_softdevice_vector_table_base_set, %function
    .thumb_func
sd_softdevice_vector_table_base_set:
    svc     #SVC_SD_VTOR_SET
    bx      lr
    .size sd_softdevice_vector_table_base_set, . - sd_softdevice_vector_table_base_set

    .section .text.sd_flash_page_erase, "ax", %progbits
    .balign 4
    .global sd_flash_page_erase
    .type sd_flash_page_erase, %function
    .thumb_func
sd_flash_page_erase:
    svc     #SVC_SD_FLASH_ERASE
    bx      lr
    .size sd_flash_page_erase, . - sd_flash_page_erase

    .section .text.sd_flash_write, "ax", %progbits
    .balign 4
    .global sd_flash_write
    .type sd_flash_write, %function
    .thumb_func
sd_flash_write:
    svc     #SVC_SD_FLASH_WRITE
    bx      lr
    .size sd_flash_write, . - sd_flash_write

    .section .text.sd_rand_application_vector_get, "ax", %progbits
    .balign 4
    .global sd_rand_application_vector_get
    .type sd_rand_application_vector_get, %function
    .thumb_func
sd_rand_application_vector_get:
    svc     #SVC_SD_RAND_GET
    bx      lr
    .size sd_rand_application_vector_get, . - sd_rand_application_vector_get

    .section .text.sd_power_system_off, "ax", %progbits
    .balign 4
    .global sd_power_system_off
    .type sd_power_system_off, %function
    .thumb_func
sd_power_system_off:
    svc     #SVC_SD_SYS_OFF
    bx      lr
    .size sd_power_system_off, . - sd_power_system_off

    .section .text.sd_clock_hfclk_request, "ax", %progbits
    .balign 4
    .global sd_clock_hfclk_request
    .type sd_clock_hfclk_request, %function
    .thumb_func
sd_clock_hfclk_request:
    svc     #SVC_SD_HFCLK_REQ
    bx      lr
    .size sd_clock_hfclk_request, . - sd_clock_hfclk_request

    .section .text.sd_temp_get, "ax", %progbits
    .balign 4
    .global sd_temp_get
    .type sd_temp_get, %function
    .thumb_func
sd_temp_get:
    svc     #SVC_SD_TEMP_GET
    bx      lr
    .size sd_temp_get, . - sd_temp_get

    .section .text.sd_ble_enable, "ax", %progbits
    .balign 4
    .global sd_ble_enable
    .type sd_ble_enable, %function
    .thumb_func
sd_ble_enable:
    svc     #SVC_SD_BLE_ENABLE
    bx      lr
    .size sd_ble_enable, . - sd_ble_enable

    .section .text.sd_ble_gap_adv_start, "ax", %progbits
    .balign 4
    .global sd_ble_gap_adv_start
    .type sd_ble_gap_adv_start, %function
    .thumb_func
sd_ble_gap_adv_start:
    svc     #SVC_SD_GAP_ADV_START
    bx      lr
    .size sd_ble_gap_adv_start, . - sd_ble_gap_adv_start

/* Default fault handler for SoftDevice assertions: record {FULT, pc, id, info} -> reboot */
    .section .text._sd_fault_handler, "ax", %progbits
    .balign 4
    .type _sd_fault_handler, %function
    .thumb_func
_sd_fault_handler:
    ldr     r3, =g_fault_marker
    cmp     r3, #0
    beq     1f
    ldr     r12, =FAULT_MAGIC_SD
    str     r12, [r3, #0]
    str     r1,  [r3, #4]           /* pc */
    str     r0,  [r3, #8]           /* SoftDevice fault id */
    str     r2,  [r3, #12]          /* SoftDevice fault info */
    dsb
1:  b       hal_reboot
    .size _sd_fault_handler, . - _sd_fault_handler
    .ltorg

/* SWI2_EGU2_IRQHandler: latches SoftDevice BLE/SoC event wakeup */
    .section .text.SWI2_EGU2_IRQHandler, "ax", %progbits
    .balign 4
    .global SWI2_EGU2_IRQHandler
    .type SWI2_EGU2_IRQHandler, %function
    .thumb_func
SWI2_EGU2_IRQHandler:
    ldr     r0, =sd_evt_pending
    movs    r1, #1
    str     r1, [r0]
    sev
    bx      lr
    .size SWI2_EGU2_IRQHandler, . - SWI2_EGU2_IRQHandler
    .ltorg

/* u32 sd_usbregstatus_get() -> POWER->USBREGSTATUS (via SVC if SD active) */
    .section .text.sd_usbregstatus_get, "ax", %progbits
    .balign 4
    .global sd_usbregstatus_get
    .type sd_usbregstatus_get, %function
    .thumb_func
sd_usbregstatus_get:
    push    {lr}
    sub     sp, sp, #8
    ldr     r0, =sd_enabled_flag
    ldr     r0, [r0]
    cmp     r0, #0
    beq     1f
    movs    r0, #0
    str     r0, [sp, #0]
    mov     r0, sp
    svc     #SVC_SD_USBREGSTATUS_GET
    ldr     r0, [sp, #0]
    add     sp, sp, #8
    pop     {pc}
1:  ldr     r0, =NRF_POWER_BASE
    ldr     r0, [r0, #POWER_USBREGSTATUS]
    add     sp, sp, #8
    pop     {pc}
    .size sd_usbregstatus_get, . - sd_usbregstatus_get
    .ltorg

/* void sd_ensure_usb_hfclk() — keeps 32 MHz crystal running for USBD while SD is on */
    .section .text.sd_ensure_usb_hfclk, "ax", %progbits
    .balign 4
    .global sd_ensure_usb_hfclk
    .type sd_ensure_usb_hfclk, %function
    .thumb_func
sd_ensure_usb_hfclk:
    push    {r4, lr}
    sub     sp, sp, #8
    ldr     r0, =sd_enabled_flag
    ldr     r0, [r0]
    cmp     r0, #0
    beq     .Luhf_done
    ldr     r1, =sd_usb_hfclk
    ldr     r0, [r1]
    cmp     r0, #0
    bne     .Luhf_done
    movs    r0, #1
    str     r0, [r1]
    svc     #SVC_SD_HFCLK_REQ
    bl      hal_millis
    mov     r4, r0
1:  movs    r0, #0
    str     r0, [sp, #0]
    mov     r0, sp
    svc     #SVC_SD_HFCLK_IS_RUN
    ldr     r0, [sp, #0]
    cmp     r0, #0
    bne     .Luhf_done
    bl      hal_millis
    subs    r0, r0, r4
    cmp     r0, #15
    blo     1b
.Luhf_done:
    add     sp, sp, #8
    pop     {r4, pc}
    .size sd_ensure_usb_hfclk, . - sd_ensure_usb_hfclk
    .ltorg

/* void sd_release_usb_hfclk() — releases 32 MHz crystal when USB VBUS is removed */
    .section .text.sd_release_usb_hfclk, "ax", %progbits
    .balign 4
    .global sd_release_usb_hfclk
    .type sd_release_usb_hfclk, %function
    .thumb_func
sd_release_usb_hfclk:
    ldr     r0, =sd_enabled_flag
    ldr     r0, [r0]
    cmp     r0, #0
    beq     1f
    ldr     r1, =sd_usb_hfclk
    ldr     r0, [r1]
    cmp     r0, #0
    beq     1f
    movs    r0, #0
    str     r0, [r1]
    svc     #SVC_SD_HFCLK_REL
1:  bx      lr
    .size sd_release_usb_hfclk, . - sd_release_usb_hfclk
    .ltorg

/* void sd_disable_if_enabled() — clean teardown before UF2 reset or SRAM OTA */
    .section .text.sd_disable_if_enabled, "ax", %progbits
    .balign 4
    .weak sd_disable_if_enabled
    .type sd_disable_if_enabled, %function
    .thumb_func
sd_disable_if_enabled:
    push    {r4, lr}
    ldr     r4, =sd_enabled_flag
    ldr     r0, [r4]
    cmp     r0, #0
    beq     2f
    movs    r0, #0
    str     r0, [r4]
    ldr     r1, =sd_ble_running;     str r0, [r1]
    ldr     r1, =sd_usb_hfclk;       str r0, [r1]
    ldr     r1, =sd_flash_busy;      str r0, [r1]
    ldr     r1, =g_ble_connected;    str r0, [r1]
    ldr     r1, =g_ui_ble_pin_active;str r0, [r1]
    ldr     r1, =g_ui_ble_pin;       str r0, [r1]

    /* Mask SWI2_EGU2 before disabling SoftDevice */
    ldr     r1, =NVIC_ICER0
    mov     r0, #SWI2_IRQ_BIT
    str     r0, [r1]
    svc     #SVC_SD_DISABLE

    /* Restore VTOR to application vector table 0x00026000 */
    ldr     r1, =SCB_VTOR
    ldr     r0, =SD_APP_VECTORS
    str     r0, [r1]
    dsb
    isb

    /* Restore REG1 DC/DC if board supports it (SoftDevice disable leaves DCDCEN=0) */
    ldr     r0, =g_board_desc
    ldr     r0, [r0, #BDESC_HW_CAPS]
    tst     r0, #HW_CAP_DCDC
    beq     0f
    ldr     r1, =NRF_POWER_BASE
    movs    r0, #1
    str     r0, [r1, #PWR_DCDCEN]
0:

    /* Re-start 32 MHz HFCLK directly ONLY if USB VBUS is present */
    ldr     r1, =NRF_POWER_BASE
    ldr     r0, [r1, #POWER_USBREGSTATUS]
    tst     r0, #1
    beq     2f
    movs    r0, #0
    str     r0, [r1, #CLK_EVENTS_HFSTARTED]
    movs    r0, #1
    str     r0, [r1, #CLK_TASKS_HFCLKSTART]
    ldr     r2, =100000
1:  ldr     r0, [r1, #CLK_EVENTS_HFSTARTED]
    cmp     r0, #0
    bne     2f
    subs    r2, r2, #1
    bne     1b
2:  pop     {r4, pc}
    .size sd_disable_if_enabled, . - sd_disable_if_enabled
    .ltorg

/* Internal: dispatch SoC events (USB VBUS + stray flash completion clearing) */
    .section .text._sd_handle_soc_evt, "ax", %progbits
    .balign 4
    .type _sd_handle_soc_evt, %function
    .thumb_func
_sd_handle_soc_evt:
    push    {lr}
    cmp     r0, #NRF_EVT_FLASH_OP_SUCCESS
    beq     0f
    cmp     r0, #NRF_EVT_FLASH_OP_ERROR
    bne     1f
0:  ldr     r1, =sd_flash_busy
    movs    r0, #0
    str     r0, [r1]
    pop     {pc}
1:  cmp     r0, #NRF_EVT_USB_DETECTED
    bne     2f
    bl      sd_ensure_usb_hfclk
    pop     {pc}
2:  cmp     r0, #NRF_EVT_USB_REMOVED
    bne     3f
    ldr     r1, =sd_usb_hfclk
    ldr     r0, [r1]
    cmp     r0, #0
    beq     3f
    movs    r0, #0
    str     r0, [r1]
    svc     #SVC_SD_HFCLK_REL
3:  pop     {pc}
    .size _sd_handle_soc_evt, . - _sd_handle_soc_evt
    .ltorg

/* Internal: poll and dispatch pending SoC events */
    .section .text._sd_poll_soc, "ax", %progbits
    .balign 4
    .type _sd_poll_soc, %function
    .thumb_func
_sd_poll_soc:
    push    {lr}
    sub     sp, sp, #8
1:  mov     r0, sp
    svc     #SVC_SD_EVT_GET
    cmp     r0, #0
    bne     2f
    ldr     r0, [sp, #0]
    bl      _sd_handle_soc_evt
    b       1b
2:  add     sp, sp, #8
    pop     {pc}
    .size _sd_poll_soc, . - _sd_poll_soc

/* Internal: wait up to 5000 ms for NRF_EVT_FLASH_OP_SUCCESS(2) / ERROR(3).
 * Returns: 1=SUCCESS (busy cleared), 0=OP_ERROR (busy cleared), 2=TIMEOUT (still busy!). */
    .section .text._sd_wait_flash_done, "ax", %progbits
    .balign 4
    .type _sd_wait_flash_done, %function
    .thumb_func
_sd_wait_flash_done:
    push    {r4, lr}
    sub     sp, sp, #8
    bl      hal_millis
    mov     r4, r0
1:  bl      hal_wdt_feed
    mov     r0, sp
    svc     #SVC_SD_EVT_GET
    cmp     r0, #0
    bne     2f
    ldr     r0, [sp, #0]
    cmp     r0, #NRF_EVT_FLASH_OP_SUCCESS
    beq     .Lwfd_ok
    cmp     r0, #NRF_EVT_FLASH_OP_ERROR
    beq     .Lwfd_err
    bl      _sd_handle_soc_evt
    b       1b
2:  bl      hal_millis
    subs    r0, r0, r4
    movw    r1, #5000
    cmp     r0, r1
    blo     1b
    movs    r0, #2                  /* timeout: op may still be queued in S140! */
    add     sp, sp, #8
    pop     {r4, pc}
.Lwfd_err:
    ldr     r1, =sd_flash_busy
    movs    r0, #0
    str     r0, [r1]
    add     sp, sp, #8
    pop     {r4, pc}
.Lwfd_ok:
    ldr     r1, =sd_flash_busy
    movs    r0, #0
    str     r0, [r1]
    movs    r0, #1
    add     sp, sp, #8
    pop     {r4, pc}
    .size _sd_wait_flash_done, . - _sd_wait_flash_done
    .ltorg

/* Internal: drain stale SoC events and wait out any previously timed-out flash op.
 * Returns: 1=idle/ready, 0=still busy (timed out again). */
    .section .text._sd_drain_flash_pending, "ax", %progbits
    .balign 4
    .type _sd_drain_flash_pending, %function
    .thumb_func
_sd_drain_flash_pending:
    push    {r4, lr}
    bl      _sd_poll_soc
    ldr     r4, =sd_flash_busy
    ldr     r0, [r4]
    cmp     r0, #0
    beq     1f
    bl      _sd_wait_flash_done
    cmp     r0, #2
    beq     2f
1:  movs    r0, #1
    pop     {r4, pc}
2:  movs    r0, #0
    pop     {r4, pc}
    .size _sd_drain_flash_pending, . - _sd_drain_flash_pending
    .ltorg

/* u32 sd_flash_erase_sync(u32 page_addr) -> 1=ok, 0=err */
    .section .text.sd_flash_erase_sync, "ax", %progbits
    .balign 4
    .global sd_flash_erase_sync
    .type sd_flash_erase_sync, %function
    .thumb_func
sd_flash_erase_sync:
    push    {r4-r6, lr}
    lsrs    r4, r0, #12             /* page number = addr / 4096 */
    bl      _sd_drain_flash_pending
    cmp     r0, #0
    beq     .Lfes_fail
    ldr     r6, =sd_flash_busy
    movs    r5, #32                 /* up to 32 attempts (800 ms) under BLE contention */
1:  bl      _sd_poll_soc
    mov     r0, r4
    svc     #SVC_SD_FLASH_ERASE
    cmp     r0, #0
    bne     .Lfes_svc_err
    movs    r0, #1
    str     r0, [r6]
    bl      _sd_wait_flash_done
    cmp     r0, #1
    beq     .Lfes_ok
    cmp     r0, #2
    beq     .Lfes_fail              /* timed out while still in flight: do not re-issue */
    b       .Lfes_retry             /* OP_ERROR: S140 rejected due to radio; safe to retry */
.Lfes_svc_err:
    cmp     r0, #NRF_ERROR_BUSY
    bne     .Lfes_fail              /* permanent error (invalid addr / forbidden) */
.Lfes_retry:
    movs    r0, #25
    bl      hal_delay_ms
    bl      _sd_poll_soc
    subs    r5, r5, #1
    bne     1b
.Lfes_fail:
    movs    r0, #0
    pop     {r4-r6, pc}
.Lfes_ok:
    movs    r0, #1
    pop     {r4-r6, pc}
    .size sd_flash_erase_sync, . - sd_flash_erase_sync
    .ltorg

/* u32 sd_flash_write_sync(u32 addr, const u8 *src, u32 word_cnt) -> 1=ok, 0=err
 * Always stages <=64-word (~2.6 ms) chunks through static RAM sd_flash_bounce_buf:
 *   - Eliminates stack UAF on timeout and .rodata/flash p_src rejections
 *   - Keeps each S140 flash timeslot well under 7.5..15 ms BLE connection intervals. */
    .section .text.sd_flash_write_sync, "ax", %progbits
    .balign 4
    .global sd_flash_write_sync
    .type sd_flash_write_sync, %function
    .thumb_func
sd_flash_write_sync:
    push    {r4-r10, lr}
    tst     r0, #3
    bne     .Lfws_fail
    mov     r4, r0                  /* dst */
    mov     r5, r1                  /* src */
    mov     r6, r2                  /* rem_words */
    bl      _sd_drain_flash_pending
    cmp     r0, #0
    beq     .Lfws_fail
    ldr     r9,  =sd_flash_bounce_buf
    ldr     r10, =sd_flash_busy
.Lfws_chunk:
    cmp     r6, #0
    beq     .Lfws_ok
    /* Cap chunk to min(rem_words, words_left_in_4KB_page, 64) */
    ubfx    r0, r4, #2, #10         /* word offset in page */
    movw    r7, #1024
    subs    r7, r7, r0
    cmp     r7, r6
    it      hi
    movhi   r7, r6
    cmp     r7, #64
    it      hi
    movhi   r7, #64                 /* chunk_words <= 64 (~2.6 ms NVMC write) */

    mov     r0, r9
    mov     r1, r5
    lsls    r2, r7, #2
    bl      _sd_memcpy

    movs    r8, #32                 /* up to 32 attempts (800 ms) under BLE contention */
1:  bl      _sd_poll_soc
    mov     r0, r4
    mov     r1, r9
    mov     r2, r7
    svc     #SVC_SD_FLASH_WRITE
    cmp     r0, #0
    bne     .Lfws_svc_err
    movs    r0, #1
    str     r0, [r10]
    bl      _sd_wait_flash_done
    cmp     r0, #1
    beq     3f
    cmp     r0, #2
    beq     .Lfws_fail              /* timed out while still in flight: do not double-write */
    b       .Lfws_retry
.Lfws_svc_err:
    cmp     r0, #NRF_ERROR_BUSY
    bne     .Lfws_fail
.Lfws_retry:
    movs    r0, #25
    bl      hal_delay_ms
    bl      _sd_poll_soc
    subs    r8, r8, #1
    bne     1b
.Lfws_fail:
    movs    r0, #0
    pop     {r4-r10, pc}
3:  add     r4, r4, r7, lsl #2
    add     r5, r5, r7, lsl #2
    subs    r6, r6, r7
    b       .Lfws_chunk
.Lfws_ok:
    movs    r0, #1
    pop     {r4-r10, pc}
    .size sd_flash_write_sync, . - sd_flash_write_sync

    .ltorg
