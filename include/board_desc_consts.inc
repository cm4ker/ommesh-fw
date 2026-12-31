/* ============================================================================
 * Unified 80-Byte Board Descriptor (McBoardDesc / g_board_desc) Constants
 * Shared across ARM Thumb-2, RISC-V RV32IMAC, and Xtensa LX7 (all 10 boards).
 * After editing, regenerate src/include/mc_consts.h: python tools/gen_c_consts.py
 * ============================================================================ */

/* --- Sentinel for unused GPIO / ADC pin --- */
.equ BDESC_PIN_NONE,            0xFF

/* --- Radio Chip Type (+2 radio_chip) --- */
.equ RADIO_CHIP_SX1262,         0
.equ RADIO_CHIP_LR2021,         1

/* --- Serial Console Type (+6 serial_type) --- */
.equ SERIAL_TYPE_USB,           0
.equ SERIAL_TYPE_UART0,         1

/* --- Unified Display Type (+5 disp_type; EPD iff DISP_TYPE_SSD1681..SSD1682_FC1) --- */
.equ DISP_TYPE_NONE,            0
.equ DISP_TYPE_SSD1306,         1
.equ DISP_TYPE_ST7789,          2
.equ DISP_TYPE_ST7735,          3
.equ DISP_TYPE_SSD1681,         4
.equ DISP_TYPE_SSD1680,         5
.equ DISP_TYPE_SSD1682_FC1,     6
.equ DISP_TYPE_ILI9342,         7

/* --- OTA Staging Layout Kind (+77 ota_stage_kind) --- */
.equ OTA_STAGE_ESP_PART,        0
.equ OTA_STAGE_NRF_STD,         1
.equ OTA_STAGE_NRF_T096,        2
.equ OTA_STAGE_NRF_MESHPOCKET,  3
.equ OTA_STAGE_NRF_TECHO_QSPI,  4

/* --- Hardware Capability Bitmask (+8 hw_caps, u32) --- */
.equ HW_CAP_SCREEN,             0x0001
.equ HW_CAP_LED,                0x0002
.equ HW_CAP_WIFI,               0x0004
.equ HW_CAP_BLE,                0x0008
.equ HW_CAP_GPS,                0x0010
.equ HW_CAP_FEM_LNA,            0x0020
.equ HW_CAP_ADC_MULT,           0x0040
.equ HW_CAP_QSPI,               0x0080
.equ HW_CAP_OTA_ROLLBACK,       0x0100
.equ HW_CAP_TOUCH,              0x0200
.equ HW_CAP_VEXT_ACT_LOW,       0x0400
.equ HW_CAP_LED_ACT_LOW,        0x0800
.equ HW_CAP_BATT_EN_ACT_HIGH,   0x1000
.equ HW_CAP_BATT_POL_FLIP,      0x2000
.equ HW_CAP_ALERT_EXT_LED,      0x4000
.equ HW_CAP_DEFAULT_PIN_123456, 0x8000
.equ HW_CAP_DCDC,               0x00010000

/* --- McBoardDesc Exact Byte Offsets (sizeof == 80, 4-byte aligned) --- */
.equ BDESC_BOARD_ID,            0
.equ BDESC_MCEP_BOARD_ID,       1
.equ BDESC_RADIO_CHIP,          2
.equ BDESC_RADIO_FLAGS,         3
.equ BDESC_DEFAULT_TX_DBM,      4
.equ BDESC_DISP_TYPE,           5
.equ BDESC_SERIAL_TYPE,         6
.equ BDESC_LFCLK_SRC,           7
.equ BDESC_HW_CAPS,             8
.equ BDESC_RADIO_SCK,           12
.equ BDESC_RADIO_MOSI,          13
.equ BDESC_RADIO_MISO,          14
.equ BDESC_RADIO_NSS,           15
.equ BDESC_RADIO_RST,           16
.equ BDESC_RADIO_DIO_IRQ,       17
.equ BDESC_RADIO_BUSY,          18
.equ BDESC_RADIO_RXEN,          19
.equ BDESC_RADIO_PWR,           20
.equ BDESC_TCXO_PWR,            21
.equ BDESC_FEM_PWR,             22
.equ BDESC_FEM_CSD,             23
.equ BDESC_FEM_CPS,             24
.equ BDESC_FEM_CTX,             25
.equ BDESC_VEXT_PIN,            26
.equ BDESC_LED_PIN,             27
.equ BDESC_BTN_PIN,             28
.equ BDESC_TOUCH_PIN,           29
.equ BDESC_PIEZO_A_PIN,         30
.equ BDESC_PIEZO_B_PIN,         31
.equ BDESC_EXT_LED_PIN,         32
.equ BDESC_ALERT_OUTPUTS,       33
.equ BDESC_BATT_AIN,            34
.equ BDESC_BATT_EN_PIN,         35
.equ BDESC_BATT_GAIN,           36
.equ BDESC_SYNC_WORD_HI,        37
.equ BDESC_BATT_SCALE,          38
.equ BDESC_I2C_SDA,             40
.equ BDESC_I2C_SCL,             41
.equ BDESC_DISP_SCK,            42
.equ BDESC_DISP_MOSI,           43
.equ BDESC_DISP_CS,             44
.equ BDESC_DISP_DC,             45
.equ BDESC_DISP_RST,            46
.equ BDESC_DISP_BUSY,           47
.equ BDESC_DISP_BL,             48
.equ BDESC_DISP_I2C_ADDR,       49
.equ BDESC_UART_TX,             50
.equ BDESC_UART_RX,             51
.equ BDESC_NAME_PTR,            52
.equ BDESC_MFR_PTR,             56
.equ BDESC_FLASH_DATA_ADDR,     60
.equ BDESC_FLASH_DATA_SIZE,     64
.equ BDESC_COMP_STORE_BASE,     68
.equ BDESC_COMP_STORE_SIZE,     72
.equ BDESC_SYNC_WORD_LO,        76
.equ BDESC_OTA_STAGE_KIND,      77
.equ BDESC_FLASH_MB,            78
.equ BDESC_MAX_TX_DBM,           79
.equ BDESC_SIZE,                80
