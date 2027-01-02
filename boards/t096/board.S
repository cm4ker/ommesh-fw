/* ============================================================================
 * Board Config: Heltec Mesh Node T096 (nRF52840 + SX1262 + KCT8103L FEM + ST7735)
 * Pinout from C:\projects\meshcore_rust\firmware\models\t096\src\board.rs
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
    .byte BOARD_T096                /* +0  board_id */
    .byte MCEP_BOARD_HELTEC_T096    /* +1  mcep_board_id */
    .byte RADIO_CHIP_SX1262         /* +2  radio_chip */
    .byte 0x0B                      /* +3  radio_flags: rx_boost | use_tcxo | has_fem */
    .byte 9                         /* +4  default_tx_dbm: 9 dBm before KCT8103L PA */
    .byte DISP_TYPE_ST7735          /* +5  disp_type: ST7735 160x80 SPI TFT */
    .byte SERIAL_TYPE_USB           /* +6  serial_type */
    .byte 0                         /* +7  lfclk_src: 0 (RC) */
    /* +8..+11  Hardware capability flags */
    .word (HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_BLE | HW_CAP_FEM_LNA | \
           HW_CAP_ADC_MULT | HW_CAP_BATT_EN_ACT_HIGH | HW_CAP_ALERT_EXT_LED)
    /* +12..+25 Radio SPI & Control pins */
    .byte (32 + 8)                  /* +12 radio_sck:  P1.08 */
    .byte 11                        /* +13 radio_mosi: P0.11 */
    .byte 14                        /* +14 radio_miso: P0.14 */
    .byte 5                         /* +15 radio_nss:  P0.05 */
    .byte 16                        /* +16 radio_rst:  P0.16 */
    .byte 21                        /* +17 radio_dio_irq: P0.21 */
    .byte 19                        /* +18 radio_busy: P0.19 */
    .byte BDESC_PIN_NONE            /* +19 radio_rxen: FEM controlled */
    .byte BDESC_PIN_NONE            /* +20 radio_pwr */
    .byte BDESC_PIN_NONE            /* +21 tcxo_pwr:   DIO3 internal */
    .byte 30                        /* +22 fem_pwr:    P0.30 (KCT8103L power) */
    .byte 12                        /* +23 fem_csd:    P0.12 (KCT8103L chip enable) */
    .byte BDESC_PIN_NONE            /* +24 fem_cps */
    .byte (32 + 9)                  /* +25 fem_ctx:    P1.09 (KCT8103L TX/RX switch) */
    /* +26..+33 Board IO & Companion Alert pins */
    .byte 26                        /* +26 vext_pin:   P0.26 (VEXT TFT/GNSS) */
    .byte 28                        /* +27 led_pin:    P0.28 (active high) */
    .byte (32 + 10)                 /* +28 btn_pin:    P1.10 */
    .byte BDESC_PIN_NONE            /* +29 touch_pin */
    .byte 31                        /* +30 piezo_a_pin: P0.31 */
    .byte 29                        /* +31 piezo_b_pin: P0.29 */
    .byte 45                        /* +32 ext_led_pin: P1.13 */
    .byte 7                         /* +33 alert_outputs */
    /* +34..+39 Battery ADC & Radio sync */
    .byte 2                         /* +34 batt_ain:   AIN1 (P0.03) */
    .byte (32 + 15)                 /* +35 batt_en_pin: P1.15 (divider enable) */
    .byte 0                         /* +36 batt_gain:  1/6 (3.6V FS) */
    .byte 0x14                      /* +37 sync_word_hi */
    .hword 4307                     /* +38 batt_scale: 4.307 mV/LSB */
    /* +40..+51 I2C, Display & UART pins */
    .byte 4                         /* +40 i2c_sda:    P0.04 */
    .byte 27                        /* +41 i2c_scl:    P0.27 */
    .byte 20                        /* +42 disp_sck:   P0.20 */
    .byte 17                        /* +43 disp_mosi:  P0.17 */
    .byte 22                        /* +44 disp_cs:    P0.22 */
    .byte 15                        /* +45 disp_dc:    P0.15 */
    .byte 13                        /* +46 disp_rst:   P0.13 */
    .byte BDESC_PIN_NONE            /* +47 disp_busy */
    .byte (32 + 12)                 /* +48 disp_bl:    P1.12 (backlight active low) */
    .byte 0                         /* +49 disp_i2c_addr */
    .byte 25                        /* +50 uart_tx:    P0.25 */
    .byte 23                        /* +51 uart_rx:    P0.23 */
    /* +52..+79 Strings & Flash/Storage geometry */
    .word .Ls_name                  /* +52 name_ptr */
    .word .Ls_mfr                   /* +56 mfr_ptr */
    .word 0x000DA000                /* +60 flash_data_addr */
    .word 0x00010000                /* +64 flash_data_size */
    .word 0x0009C000                /* +68 comp_store_base */
    .word 0x00038000                /* +72 comp_store_size */
    .byte 0x24                      /* +76 sync_word_lo */
    .byte OTA_STAGE_NRF_T096        /* +77 ota_stage_kind */
    .byte 1                         /* +78 flash_mb */
    .byte 0                         /* +79 _reserved */
    .size g_board_desc, . - g_board_desc

.Ls_name: .asciz "Heltec T096"
.Ls_mfr:  .asciz "Heltec-T096 (ommesh-fw)"

    .text
    .global board_init
    .type board_init, %function
    .thumb_func
board_init:
    push    {r4, lr}
    /* Power KCT8103L FEM: fem_pwr P0.30 high, wait 2ms, fem_csd P0.12 high, fem_ctx P1.09 low (RX LNA ON) */
    movs    r0, #30;        movs r1, #1; bl hal_gpio_cfg_out
    movs    r0, #2;                      bl hal_delay_ms
    movs    r0, #12;        movs r1, #1; bl hal_gpio_cfg_out
    movs    r0, #(32 + 9);  movs r1, #0; bl hal_gpio_cfg_out
    /* LED P0.28 brief boot pulse, VEXT P0.26 low, BATT_EN P1.15 low, BTN P1.10 pull-up */
    movs    r0, #28;        movs r1, #1; bl hal_gpio_cfg_out
    movs    r0, #26;        movs r1, #0; bl hal_gpio_cfg_out
    movs    r0, #(32 + 15); movs r1, #0; bl hal_gpio_cfg_out
    movs    r0, #(32 + 10); movs r1, #3; bl hal_gpio_cfg_in
    bl      hal_radio_gpio_spi_init
    movs    r0, #28;        movs r1, #0; bl hal_gpio_write
    pop     {r4, pc}
    .size board_init, . - board_init
