/* ============================================================================
 * Board Config: LilyGO T-Echo (nRF52840 + SX1262 + SSD1681 200x200 E-Paper)
 * Pinout from C:\projects\meshcore_rust\firmware\models\t-echo\src\
 * ============================================================================ */
    .syntax unified
    .thumb
    .include "meshcore_consts.inc"
    .include "board_desc_consts.inc"

    .section .rodata
    .align 2
    .global g_board_desc
g_board_desc:
    /* +0..+7   Core identity & enums */
    .byte BOARD_TECHO               /* +0  board_id */
    .byte MCEP_BOARD_T_ECHO         /* +1  mcep_board_id */
    .byte RADIO_CHIP_SX1262         /* +2  radio_chip */
    .byte 0x07                      /* +3  radio_flags: rx_boost | use_tcxo | rx_patch */
    .byte 22                        /* +4  default_tx_dbm */
    .byte DISP_TYPE_SSD1681         /* +5  disp_type: SSD1681 200x200 E-Paper */
    .byte SERIAL_TYPE_USB           /* +6  serial_type */
    .byte 1                         /* +7  lfclk_src: 1 (External XTAL) */
    /* +8..+11  Hardware capability flags */
    .word (HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_BLE | HW_CAP_GPS | \
           HW_CAP_ADC_MULT | HW_CAP_QSPI | HW_CAP_OTA_ROLLBACK | HW_CAP_TOUCH | \
           HW_CAP_LED_ACT_LOW | HW_CAP_ALERT_EXT_LED | HW_CAP_DCDC)
    /* +12..+25 Radio SPI & Control pins */
    .byte 19                        /* +12 radio_sck:  P0.19 */
    .byte 22                        /* +13 radio_mosi: P0.22 */
    .byte 23                        /* +14 radio_miso: P0.23 */
    .byte 24                        /* +15 radio_nss:  P0.24 */
    .byte 25                        /* +16 radio_rst:  P0.25 */
    .byte 20                        /* +17 radio_dio_irq: P0.20 */
    .byte 17                        /* +18 radio_busy: P0.17 */
    .byte BDESC_PIN_NONE            /* +19 radio_rxen: DIO2 */
    .byte 12                        /* +20 radio_pwr:  P0.12 (3.3V peripherals) */
    .byte 21                        /* +21 tcxo_pwr:   P0.21 (TCXO enable) */
    .byte BDESC_PIN_NONE            /* +22 fem_pwr */
    .byte BDESC_PIN_NONE            /* +23 fem_csd */
    .byte BDESC_PIN_NONE            /* +24 fem_cps */
    .byte BDESC_PIN_NONE            /* +25 fem_ctx */
    /* +26..+33 Board IO & Companion Alert pins */
    .byte BDESC_PIN_NONE            /* +26 vext_pin */
    .byte 15                        /* +27 led_pin:    P0.15 (green LED, active low) */
    .byte (32 + 10)                 /* +28 btn_pin:    P1.10 */
    .byte 11                        /* +29 touch_pin:  P0.11 (capacitive touch pad) */
    .byte 6                         /* +30 piezo_a_pin: P0.06 */
    .byte 39                        /* +31 piezo_b_pin: P1.07 */
    .byte 38                        /* +32 ext_led_pin: P1.06 */
    .byte 7                         /* +33 alert_outputs */
    /* +34..+39 Battery ADC & Radio sync */
    .byte 3                         /* +34 batt_ain:   AIN2 (P0.04) */
    .byte BDESC_PIN_NONE            /* +35 batt_en_pin */
    .byte 1                         /* +36 batt_gain:  1/5 (3.0V FS) */
    .byte 0x14                      /* +37 sync_word_hi */
    .hword 1465                     /* +38 batt_scale: 1.465 mV/LSB */
    /* +40..+51 I2C, Display & UART pins */
    .byte 26                        /* +40 i2c_sda:    P0.26 */
    .byte 27                        /* +41 i2c_scl:    P0.27 */
    .byte 31                        /* +42 disp_sck:   P0.31 */
    .byte 29                        /* +43 disp_mosi:  P0.29 */
    .byte 30                        /* +44 disp_cs:    P0.30 */
    .byte 28                        /* +45 disp_dc:    P0.28 */
    .byte 2                         /* +46 disp_rst:   P0.02 */
    .byte 3                         /* +47 disp_busy:  P0.03 */
    .byte (32 + 11)                 /* +48 disp_bl:    P1.11 (frontlight) */
    .byte 0                         /* +49 disp_i2c_addr */
    .byte (32 + 8)                  /* +50 uart_tx:    P1.08 */
    .byte (32 + 9)                  /* +51 uart_rx:    P1.09 */
    /* +52..+79 Strings & Flash/Storage geometry */
    .word .Ls_name                  /* +52 name_ptr */
    .word .Ls_mfr                   /* +56 mfr_ptr */
    .word 0x000DA000                /* +60 flash_data_addr */
    .word 0x00010000                /* +64 flash_data_size */
    .word 0x01010000                /* +68 comp_store_base (QSPI) */
    .word 0x00100000                /* +72 comp_store_size */
    .byte 0x24                      /* +76 sync_word_lo */
    .byte OTA_STAGE_NRF_TECHO_QSPI  /* +77 ota_stage_kind */
    .byte 1                         /* +78 flash_mb */
    .byte 0                         /* +79 _reserved */
    .size g_board_desc, . - g_board_desc

.Ls_name: .asciz "T-Echo"
.Ls_mfr:  .asciz "T-Echo (ommesh-fw)"

    .text
    .global board_init
    .type board_init, %function
    .thumb_func
board_init:
    push    {r4, lr}
    /* Enable REG1 DC/DC (T-Echo has L2/L3 DCC inductor; matches meshcore-rs & TechoBoard) */
    ldr     r0, =0x40000578
    movs    r1, #1
    str     r1, [r0]
    /* Power peripherals P0.12 high, TCXO P0.21 high, GPS P1.02/P1.05 low, RGB LEDs P0.13/14/15 off (high) */
    movs    r0, #12;        movs r1, #1; bl hal_gpio_cfg_out
    movs    r0, #21;        movs r1, #1; bl hal_gpio_cfg_out
    movs    r0, #(32 + 2);  movs r1, #0; bl hal_gpio_cfg_out /* GPS enable off */
    movs    r0, #(32 + 5);  movs r1, #0; bl hal_gpio_cfg_out /* GPS reset low */
    movs    r0, #13;        movs r1, #1; bl hal_gpio_cfg_out
    movs    r0, #14;        movs r1, #1; bl hal_gpio_cfg_out
    movs    r0, #15;        movs r1, #1; bl hal_gpio_cfg_out
    movs    r0, #(32 + 11); movs r1, #0; bl hal_gpio_cfg_out /* frontlight off */
    movs    r0, #11;        movs r1, #3; bl hal_gpio_cfg_in  /* capacitive touch pad (pull-up) */
    movs    r0, #(32 + 10); movs r1, #3; bl hal_gpio_cfg_in
    movs    r0, #10;                     bl hal_delay_ms
    bl      hal_radio_gpio_spi_init
    pop     {r4, pc}
    .size board_init, . - board_init

    /* Optional weak board hook called by hal_power_off / hal_deep_sleep_sec:
     * cut T-Echo RGB LEDs (P0.13/14/15 high), GPS (P1.02/05 low), frontlight (P1.11 low). */
    .section .text.board_power_quiesce, "ax", %progbits
    .balign 4
    .global board_power_quiesce
    .type board_power_quiesce, %function
    .thumb_func
board_power_quiesce:
    push    {lr}
    movs    r0, #13;        movs r1, #1; bl hal_gpio_write
    movs    r0, #14;        movs r1, #1; bl hal_gpio_write
    movs    r0, #15;        movs r1, #1; bl hal_gpio_write
    movs    r0, #(32 + 2);  movs r1, #0; bl hal_gpio_write
    movs    r0, #(32 + 5);  movs r1, #0; bl hal_gpio_write
    movs    r0, #(32 + 11); movs r1, #0; bl hal_gpio_write
    pop     {pc}
    .size board_power_quiesce, . - board_power_quiesce

    /* Embedded ~2.2 KiB pure-ASM QSPI OTA installer for UF2-flashed T-Echo boards
     * whose 0xED000 page is empty (Adafruit UF2 stops at 0xEA000). */
    .section .rodata.techo_installer, "a", %progbits
    .align 4
    .globl g_techo_inst_bin
    .globl g_techo_inst_end
g_techo_inst_bin:
    .incbin "t-echo-installer.bin"
g_techo_inst_end:
