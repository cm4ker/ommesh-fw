/* ============================================================================
 * MeshCore Pure Xtensa LX6 Assembly — M5Stack Core Basic + EByte E22-900M30S
 * Pinout from https://github.com/ar0kis/meshtastic-m5stack-e22:
 *   - SX1262 (VSPI / SPI3, shared with TFT):
 *       SCK=18, MISO=19, MOSI=23, NSS=26, NRST=25, BUSY=35, DIO1=36
 *   - E22 RF switch (DIO2 disconnected): RXEN=GPIO2, TXEN=GPIO5, TCXO 1.8V (DIO3)
 *   - ILI9342C 320x240 SPI TFT (shared VSPI): CS=14, DC=27, RST=33, BL=32
 *   - I2C0 (Port A + internal PMIC): SDA=21, SCL=22 (IP5306 @ 0x75, ENV II)
 *   - Optional GNSS (UART2): RX=16, TX=17
 *   - User Button: BtnB = GPIO38 (active LOW, external pull-up)
 *   - Console: UART0 (0x3FF40000, CP2104 / CH9102 bridge @ 115200), 4MB+ Flash
 * ============================================================================ */

#include "meshcore_consts.inc"
#include "board_desc_consts.inc"

    .section .rodata
    .align 4
.Lboard_name:
    .asciz "M5Stack E22"
.Lboard_mfr:
    .asciz "ommesh-fw ESP32"

    .align 4
    .global g_board_desc
g_board_desc:
    /* +0..+7   Core identity & enums */
    .byte BOARD_M5STACK_E22         /* +0  board_id */
    .byte MCEP_BOARD_M5STACK_E22    /* +1  mcep_board_id */
    .byte RADIO_CHIP_SX1262         /* +2  radio_chip */
    .byte 0x1B                      /* +3  radio_flags: boost|tcxo|fem|no_dio2_rf_sw */
    .byte 22                        /* +4  default_tx_dbm (E22-900M30S) */
    .byte DISP_TYPE_ILI9342         /* +5  disp_type: ILI9342C 320x240 SPI TFT */
    .byte SERIAL_TYPE_UART0         /* +6  serial_type: UART0 (CP2104/CH9102) */
    .byte 0                         /* +7  lfclk_src */
    /* +8..+11  Hardware capability flags */
    .word (HW_CAP_SCREEN | HW_CAP_GPS | HW_CAP_OTA_ROLLBACK)
    /* +12..+25 Radio SPI & Control pins */
    .byte 18                        /* +12 radio_sck  (VSPI SCK) */
    .byte 23                        /* +13 radio_mosi (VSPI MOSI) */
    .byte 19                        /* +14 radio_miso (VSPI MISO) */
    .byte 26                        /* +15 radio_nss  (E22 NSS) */
    .byte 25                        /* +16 radio_rst  (E22 NRST) */
    .byte 36                        /* +17 radio_dio_irq (E22 DIO1) */
    .byte 35                        /* +18 radio_busy (E22 BUSY) */
    .byte 2                         /* +19 radio_rxen (E22 RXEN) */
    .byte BDESC_PIN_NONE            /* +20 radio_pwr */
    .byte BDESC_PIN_NONE            /* +21 tcxo_pwr (DIO3 1.8V) */
    .byte BDESC_PIN_NONE            /* +22 fem_pwr */
    .byte BDESC_PIN_NONE            /* +23 fem_csd */
    .byte BDESC_PIN_NONE            /* +24 fem_cps */
    .byte 5                         /* +25 fem_ctx (E22 TXEN) */
    /* +26..+33 Board IO & Companion Alert pins */
    .byte BDESC_PIN_NONE            /* +26 vext_pin */
    .byte BDESC_PIN_NONE            /* +27 led_pin */
    .byte 38                        /* +28 btn_pin (M5Stack BtnB, active LOW) */
    .byte BDESC_PIN_NONE            /* +29 touch_pin */
    .byte BDESC_PIN_NONE            /* +30 piezo_a_pin */
    .byte BDESC_PIN_NONE            /* +31 piezo_b_pin */
    .byte BDESC_PIN_NONE            /* +32 ext_led_pin */
    .byte 0                         /* +33 alert_outputs */
    /* +34..+39 Battery ADC & Radio sync */
    .byte BDESC_PIN_NONE            /* +34 batt_ain (read via IP5306 I2C 0x75) */
    .byte BDESC_PIN_NONE            /* +35 batt_en_pin */
    .byte 0                         /* +36 batt_gain */
    .byte 0x14                      /* +37 sync_word_hi */
    .hword 0                        /* +38 batt_scale */
    /* +40..+51 I2C, Display & UART pins */
    .byte 21                        /* +40 i2c_sda (I2C0 SDA: IP5306 + Port A) */
    .byte 22                        /* +41 i2c_scl (I2C0 SCL: IP5306 + Port A) */
    .byte 18                        /* +42 disp_sck  (shared VSPI SCK) */
    .byte 23                        /* +43 disp_mosi (shared VSPI MOSI) */
    .byte 14                        /* +44 disp_cs   (ILI9342C CS) */
    .byte 27                        /* +45 disp_dc   (ILI9342C DC) */
    .byte 33                        /* +46 disp_rst  (ILI9342C RST) */
    .byte BDESC_PIN_NONE            /* +47 disp_busy */
    .byte 32                        /* +48 disp_bl   (ILI9342C Backlight) */
    .byte 0                         /* +49 disp_i2c_addr */
    .byte 17                        /* +50 uart_tx   (optional GPS UART2 TX) */
    .byte 16                        /* +51 uart_rx   (optional GPS UART2 RX) */
    /* +52..+79 Strings & Flash/Storage geometry */
    .word .Lboard_name              /* +52 name_ptr */
    .word .Lboard_mfr               /* +56 mfr_ptr */
    .word 0                         /* +60 flash_data_addr */
    .word 0                         /* +64 flash_data_size */
    .word 0                         /* +68 comp_store_base */
    .word 0                         /* +72 comp_store_size */
    .byte 0x24                      /* +76 sync_word_lo */
    .byte OTA_STAGE_ESP_PART        /* +77 ota_stage_kind */
    .byte 4                         /* +78 flash_mb (4 MB safe fallback; PT overrides) */
    .byte 0                         /* +79 _reserved */
    .size g_board_desc, . - g_board_desc

    .text

    .section .text.board_init, "ax", @progbits
    .align 4
    .literal_position
    .global board_init
    .type board_init, @function
board_init:
    entry   sp, 32

    /* Release RTC analog mux on DAC1/2, XTAL_32K, SENSOR_PADS & TOUCH_PADs */
    call8   _esp32_rtcio_digital_all

    /* Configure M5Stack middle button BtnB (GPIO38, input-only with external pull-up) */
    movi    a10, 38
    movi    a11, 0
    call8   hal_gpio_set_input

    /* Initialize UART0 (115200), I2C0 + IP5306 keep-alive, shared VSPI, E22 FEM, ILI9342C */
    call8   hal_serial_init
    call8   hal_i2c_init
    call8   esp32_ip5306_init
    call8   hal_spi_init
    call8   hal_radio_fem_init
    call8   hal_display_init

    retw.n
    .size board_init, .-board_init
