/* ============================================================================
 * Board Config: Heltec Mesh Node T114 (nRF52840 + SX1262 + ST7789 240x135 TFT)
 * Pinout from C:\projects\meshcore_rust\firmware\models\t114\src\board.rs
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
    .byte BOARD_T114                /* +0  board_id */
    .byte MCEP_BOARD_HELTEC_T114    /* +1  mcep_board_id */
    .byte RADIO_CHIP_SX1262         /* +2  radio_chip */
    .byte 0x03                      /* +3  radio_flags: rx_boost | use_tcxo */
    .byte 22                        /* +4  default_tx_dbm */
    .byte DISP_TYPE_ST7789          /* +5  disp_type: ST7789 240x135 SPI TFT */
    .byte SERIAL_TYPE_USB           /* +6  serial_type */
    .byte 1                         /* +7  lfclk_src: 1 (External 32.768 kHz XTAL) */
    /* +8..+11  Hardware capability flags */
    .word (HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_BLE | HW_CAP_GPS | \
           HW_CAP_ADC_MULT | HW_CAP_LED_ACT_LOW | HW_CAP_BATT_EN_ACT_HIGH | \
           HW_CAP_ALERT_EXT_LED | HW_CAP_DCDC)
    /* +12..+25 Radio SPI & Control pins */
    .byte 19                        /* +12 radio_sck:  P0.19 */
    .byte 22                        /* +13 radio_mosi: P0.22 */
    .byte 23                        /* +14 radio_miso: P0.23 */
    .byte 24                        /* +15 radio_nss:  P0.24 */
    .byte 25                        /* +16 radio_rst:  P0.25 */
    .byte 20                        /* +17 radio_dio_irq: P0.20 */
    .byte 17                        /* +18 radio_busy: P0.17 */
    .byte BDESC_PIN_NONE            /* +19 radio_rxen: DIO2 */
    .byte BDESC_PIN_NONE            /* +20 radio_pwr */
    .byte BDESC_PIN_NONE            /* +21 tcxo_pwr:   DIO3 internal */
    .byte BDESC_PIN_NONE            /* +22 fem_pwr */
    .byte BDESC_PIN_NONE            /* +23 fem_csd */
    .byte BDESC_PIN_NONE            /* +24 fem_cps */
    .byte BDESC_PIN_NONE            /* +25 fem_ctx */
    /* +26..+33 Board IO & Companion Alert pins */
    .byte 21                        /* +26 vext_pin:   P0.21 (VEXT screen/GPS/I2C) */
    .byte (32 + 3)                  /* +27 led_pin:    P1.03 (active low) */
    .byte (32 + 10)                 /* +28 btn_pin:    P1.10 */
    .byte BDESC_PIN_NONE            /* +29 touch_pin */
    .byte 31                        /* +30 piezo_a_pin: P0.31 */
    .byte 29                        /* +31 piezo_b_pin: P0.29 */
    .byte 30                        /* +32 ext_led_pin: P0.30 */
    .byte 7                         /* +33 alert_outputs */
    /* +34..+39 Battery ADC & Radio sync */
    .byte 3                         /* +34 batt_ain:   AIN2 (P0.04) */
    .byte 6                         /* +35 batt_en_pin: P0.06 (divider enable) */
    .byte 0                         /* +36 batt_gain:  1/6 (3.6V FS) */
    .byte 0x14                      /* +37 sync_word_hi */
    .hword 4307                     /* +38 batt_scale: 4.307 mV/LSB */
    /* +40..+51 I2C, Display & UART pins */
    .byte 26                        /* +40 i2c_sda:    P0.26 */
    .byte 27                        /* +41 i2c_scl:    P0.27 */
    .byte (32 + 8)                  /* +42 disp_sck:   P1.08 */
    .byte (32 + 9)                  /* +43 disp_mosi:  P1.09 */
    .byte 11                        /* +44 disp_cs:    P0.11 */
    .byte 12                        /* +45 disp_dc:    P0.12 */
    .byte 2                         /* +46 disp_rst:   P0.02 */
    .byte 3                         /* +47 disp_busy:  P0.03 (TFT power active low) */
    .byte 15                        /* +48 disp_bl:    P0.15 (TFT backlight active low) */
    .byte 0                         /* +49 disp_i2c_addr */
    .byte (32 + 7)                  /* +50 uart_tx:    P1.07 */
    .byte (32 + 5)                  /* +51 uart_rx:    P1.05 */
    /* +52..+79 Strings & Flash/Storage geometry */
    .word .Ls_name                  /* +52 name_ptr */
    .word .Ls_mfr                   /* +56 mfr_ptr */
    .word 0x000DA000                /* +60 flash_data_addr */
    .word 0x00010000                /* +64 flash_data_size */
    .word 0x0008F000                /* +68 comp_store_base */
    .word 0x00042000                /* +72 comp_store_size */
    .byte 0x24                      /* +76 sync_word_lo */
    .byte OTA_STAGE_NRF_STD         /* +77 ota_stage_kind */
    .byte 1                         /* +78 flash_mb */
    .byte 0                         /* +79 _reserved */
    .size g_board_desc, . - g_board_desc

.Ls_name: .asciz "Heltec T114"
.Ls_mfr:  .asciz "Heltec-T114 (ommesh-fw)"

    .text
    .global board_init
    .type board_init, %function
    .thumb_func
board_init:
    push    {r4, lr}
    /* LED P1.03 off (high), VEXT/GPS_EN P0.21 low (off), GPS_RST P1.06 low, BATT_EN P0.06 low, BTN P1.10 pull-up */
    movs    r0, #(32 + 3);  movs r1, #1; bl hal_gpio_cfg_out
    movs    r0, #21;        movs r1, #0; bl hal_gpio_cfg_out
    movs    r0, #(32 + 6);  movs r1, #0; bl hal_gpio_cfg_out
    movs    r0, #6;         movs r1, #0; bl hal_gpio_cfg_out
    movs    r0, #(32 + 10); movs r1, #3; bl hal_gpio_cfg_in
    bl      hal_radio_gpio_spi_init
    pop     {r4, pc}
    .size board_init, . - board_init
