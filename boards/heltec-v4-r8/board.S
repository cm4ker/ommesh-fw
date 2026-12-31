/* ============================================================================
 * MeshCore Pure Xtensa LX7 Assembly — Heltec WiFi LoRa 32 V4 R8 (ESP32-S3R8)
 * Pinout from meshcore-dev/MeshCore variants/heltec_v4_r8 & Meshtastic heltec_v4_r8:
 *   - NOTE: ESP32-S3R8 Octal PSRAM occupies GPIO33..GPIO37 — NEVER touch them!
 *   - SX1262 (SPI2): NSS=8, SCK=9, MOSI=10, MISO=11, RST=12, BUSY=13, DIO1=14
 *   - FEM (KCT8103L only): LDO=7, CSD=2, CTX=5 (CPS wired to SX1262 DIO2)
 *   - VEXT=40 (active LOW; also feeds OLED & LoRa antenna boost rail)
 *   - TX LED=46 (active HIGH), PRG BTN=0 (active LOW)
 *   - OLED SSD1306 (I2C0): SDA=17, SCL=18, RST=21
 *   - GNSS (SH1.25-8P): RX=39, TX=38, EN=42 (active LOW), no RST pin
 *   - Battery: ADC1 GPIO1, always-connected divider (scale 5.0715x, no ADC_Ctrl)
 *   - Console: Native USB-Serial/JTAG (0x60038000), 16 MB Flash
 * ============================================================================ */

#include "meshcore_consts.inc"
#include "board_desc_consts.inc"

    .section .rodata
    .align 4
.Lboard_name:
    .asciz "Heltec V4 R8"
.Lboard_mfr:
    .asciz "ommesh-fw ESP32-S3"

    .align 4
    .global g_board_desc
g_board_desc:
    /* +0..+7   Core identity & enums */
    .byte BOARD_HELTEC_V4_R8        /* +0  board_id */
    .byte MCEP_BOARD_HELTEC_V4_R8   /* +1  mcep_board_id */
    .byte RADIO_CHIP_SX1262         /* +2  radio_chip */
    .byte 0x0F                      /* +3  radio_flags: boost|tcxo|rx_patch|fem */
    .byte 10                        /* +4  default_tx_dbm (10dBm + ~12dB KCT8103L PA) */
    .byte DISP_TYPE_SSD1306         /* +5  disp_type: SSD1306 I2C OLED */
    .byte SERIAL_TYPE_USB           /* +6  serial_type: USB_SERIAL_JTAG */
    .byte 0                         /* +7  lfclk_src */
    /* +8..+11  Hardware capability flags */
    .word (HW_CAP_SCREEN | HW_CAP_LED | HW_CAP_WIFI | HW_CAP_BLE | \
           HW_CAP_GPS | HW_CAP_FEM_LNA | HW_CAP_ADC_MULT | HW_CAP_OTA_ROLLBACK | \
           HW_CAP_VEXT_ACT_LOW | HW_CAP_ALERT_EXT_LED | HW_CAP_DEFAULT_PIN_123456)
    /* +12..+25 Radio SPI & Control pins */
    .byte 9                         /* +12 radio_sck */
    .byte 10                        /* +13 radio_mosi */
    .byte 11                        /* +14 radio_miso */
    .byte 8                         /* +15 radio_nss */
    .byte 12                        /* +16 radio_rst */
    .byte 14                        /* +17 radio_dio_irq */
    .byte 13                        /* +18 radio_busy */
    .byte BDESC_PIN_NONE            /* +19 radio_rxen */
    .byte BDESC_PIN_NONE            /* +20 radio_pwr */
    .byte BDESC_PIN_NONE            /* +21 tcxo_pwr */
    .byte 7                         /* +22 fem_pwr (LDO = GPIO7) */
    .byte 2                         /* +23 fem_csd (GPIO2, KCT8103L enable) */
    .byte BDESC_PIN_NONE            /* +24 fem_cps (none — KCT8103L only; GPIO46 is LED) */
    .byte 5                         /* +25 fem_ctx (GPIO5, KCT8103L CTX) */
    /* +26..+33 Board IO & Companion Alert pins */
    .byte 40                        /* +26 vext_pin (GPIO40, active LOW; OLED + LoRa boost) */
    .byte 46                        /* +27 led_pin (GPIO46, active HIGH) */
    .byte 0                         /* +28 btn_pin (GPIO0, PRG) */
    .byte BDESC_PIN_NONE            /* +29 touch_pin */
    .byte 4                         /* +30 piezo_a_pin: GPIO4 */
    .byte 6                         /* +31 piezo_b_pin: GPIO6 */
    .byte 47                        /* +32 ext_led_pin: GPIO47 */
    .byte 7                         /* +33 alert_outputs */
    /* +34..+39 Battery ADC & Radio sync */
    .byte 1                         /* +34 batt_ain (GPIO1 / ADC1) */
    .byte BDESC_PIN_NONE            /* +35 batt_en_pin (none on R8; GPIO37 is Octal PSRAM) */
    .byte 0                         /* +36 batt_gain */
    .byte 0x14                      /* +37 sync_word_hi */
    .hword 5072                     /* +38 batt_scale: 4.9 * 1.035 = 5.0715x divider */
    /* +40..+51 I2C, Display & UART pins */
    .byte 17                        /* +40 i2c_sda (I2C0 SDA = GPIO17) */
    .byte 18                        /* +41 i2c_scl (I2C0 SCL = GPIO18) */
    .byte BDESC_PIN_NONE            /* +42 disp_sck */
    .byte BDESC_PIN_NONE            /* +43 disp_mosi */
    .byte BDESC_PIN_NONE            /* +44 disp_cs */
    .byte BDESC_PIN_NONE            /* +45 disp_dc */
    .byte 21                        /* +46 disp_rst (OLED RST = GPIO21) */
    .byte BDESC_PIN_NONE            /* +47 disp_busy */
    .byte BDESC_PIN_NONE            /* +48 disp_bl */
    .byte 0x3C                      /* +49 disp_i2c_addr */
    .byte BDESC_PIN_NONE            /* +50 uart_tx */
    .byte BDESC_PIN_NONE            /* +51 uart_rx */
    /* +52..+79 Strings & Flash/Storage geometry */
    .word .Lboard_name              /* +52 name_ptr */
    .word .Lboard_mfr               /* +56 mfr_ptr */
    .word 0                         /* +60 flash_data_addr */
    .word 0                         /* +64 flash_data_size */
    .word 0                         /* +68 comp_store_base */
    .word 0                         /* +72 comp_store_size */
    .byte 0x24                      /* +76 sync_word_lo */
    .byte OTA_STAGE_ESP_PART        /* +77 ota_stage_kind */
    .byte 16                        /* +78 flash_mb */
    .byte 10                        /* +79 max_tx_dbm: conservative existing FEM drive */
    .size g_board_desc, . - g_board_desc

    .text

    .align 4
    .global board_init
    .type board_init, @function
board_init:
    entry   sp, 32

    /* Enable VEXT rail (GPIO40 LOW; powers OLED & LoRa antenna boost) + 20ms settle */
    movi    a10, 40
    movi    a11, 0
    call8   hal_gpio_write
    movi    a10, 40
    call8   hal_gpio_set_output
    movi    a10, 20
    call8   hal_delay_ms

    /* TX LED (GPIO46 output LOW) and PRG button (GPIO0 input pullup) */
    movi    a10, 46
    movi    a11, 0
    call8   hal_gpio_write
    movi    a10, 46
    call8   hal_gpio_set_output
    movi    a10, 0
    movi    a11, 1
    call8   hal_gpio_set_input

    /* Initialize USB-Serial/JTAG, GPSPI2, KCT8103L FEM, and SSD1306 OLED */
    call8   hal_serial_init
    call8   hal_spi_init
    call8   hal_radio_fem_init
    call8   hal_display_init

    retw.n
    .size board_init, .-board_init
