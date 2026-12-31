/* ============================================================================
 * MeshCore Freestanding C — Unified 80-Byte Board Descriptor (g_board_desc)
 * Single canonical .rodata descriptor exported by all 10 boards/<board>/board.S.
 * Layout offsets are compile-time verified against include/board_desc_consts.inc.
 * ============================================================================ */
#ifndef MC_BOARD_H
#define MC_BOARD_H

#include "mc_types.h"
#include "mc_consts.h"

typedef struct McBoardDesc {
    /* +0..+7   Core identity & enums */
    u8          board_id;         /* +0  Internal BOARD_* (1..10) */
    u8          mcep_board_id;    /* +1  Wire MCEP_BOARD_* (1..10) */
    u8          radio_chip;       /* +2  RADIO_CHIP_SX1262 (0) / RADIO_CHIP_LR2021 (1) */
    u8          radio_flags;      /* +3  bit0=rx_boost, bit1=tcxo, bit2=rx_patch, bit3=has_fem */
    i8          default_tx_dbm;   /* +4  22 (std), 10 (Heltec V4), 9 (T096) */
    u8          disp_type;        /* +5  Unified DISP_TYPE_* (EPD iff SSD1681..SSD1682_FC1) */
    u8          serial_type;      /* +6  SERIAL_TYPE_USB (0) / SERIAL_TYPE_UART0 (1) */
    u8          lfclk_src;        /* +7  nRF: 0=RC, 1=XTAL; ESP: 0 */

    /* +8..+11  Hardware capability flags */
    u32         hw_caps;          /* +8  HW_CAP_* bitmask */

    /* +12..+25 Radio SPI & Control pins (BDESC_PIN_NONE = 0xFF if unused) */
    u8          radio_sck;        /* +12 */
    u8          radio_mosi;       /* +13 */
    u8          radio_miso;       /* +14 */
    u8          radio_nss;        /* +15 */
    u8          radio_rst;        /* +16 */
    u8          radio_dio_irq;    /* +17 DIO1 (SX1262) / DIO11 (LR2021) */
    u8          radio_busy;       /* +18 */
    u8          radio_rxen;       /* +19 */
    u8          radio_pwr;        /* +20 */
    u8          tcxo_pwr;         /* +21 */
    u8          fem_pwr;          /* +22 FEM LDO / power */
    u8          fem_csd;          /* +23 FEM chip-enable / probe pin */
    u8          fem_cps;          /* +24 GC1109 PA mode pin */
    u8          fem_ctx;          /* +25 KCT8103L TX/RX switch pin */

    /* +26..+33 Board IO & Companion Alert pins (0xFF if unused) */
    u8          vext_pin;         /* +26 Polarity via HW_CAP_VEXT_ACT_LOW */
    u8          led_pin;          /* +27 Polarity via HW_CAP_LED_ACT_LOW */
    u8          btn_pin;          /* +28 Active-LOW user/BOOT/PRG button */
    u8          touch_pin;        /* +29 T-Echo capacitive touch (P0.11), else 0xFF */
    u8          piezo_a_pin;      /* +30 Piezo channel A GPIO */
    u8          piezo_b_pin;      /* +31 Piezo channel B GPIO */
    u8          ext_led_pin;      /* +32 External alert LED GPIO */
    u8          alert_outputs;    /* +33 Alert output mask (7 or 1) */

    /* +34..+39 Battery ADC & Radio sync word hi */
    u8          batt_ain;         /* +34 nRF SAADC AIN (1..8), ESP ADC GPIO, 0xFF=none */
    u8          batt_en_pin;      /* +35 Divider enable pin; polarity via HW_CAP_BATT_EN_ACT_HIGH */
    u8          batt_gain;        /* +36 nRF SAADC gain (0=1/6, 1=1/5), 0 on ESP */
    u8          sync_word_hi;     /* +37 0x14 (SX1262) or 0x12 (LR2021) */
    u16         batt_scale;       /* +38 nRF: mV/LSB*1000; S3: div*1000; C6: 0 */

    /* +40..+51 I2C, Display & UART pins (0xFF if unused) */
    u8          i2c_sda;          /* +40 */
    u8          i2c_scl;          /* +41 */
    u8          disp_sck;         /* +42 */
    u8          disp_mosi;        /* +43 */
    u8          disp_cs;          /* +44 */
    u8          disp_dc;          /* +45 */
    u8          disp_rst;         /* +46 */
    u8          disp_busy;        /* +47 EPD BUSY or T114 TFT power pin */
    u8          disp_bl;          /* +48 TFT backlight / EPD frontlight */
    u8          disp_i2c_addr;    /* +49 0x3C for SSD1306, else 0 */
    u8          uart_tx;          /* +50 */
    u8          uart_rx;          /* +51 */

    /* +52..+79 Strings & Flash/Storage geometry (4-byte aligned) */
    const char *name_ptr;         /* +52 Short board name ("ProMicro", "Xiao C6", ...) */
    const char *mfr_ptr;          /* +56 Companion CMD_DEVICE_QUERY mfr string */
    u32         flash_data_addr;  /* +60 nRF legacy/log base; 0 on ESP */
    u32         flash_data_size;  /* +64 nRF data size; 0 on ESP */
    u32         comp_store_base;  /* +68 nRF companion MCRS base; 0 on ESP */
    u32         comp_store_size;  /* +72 nRF companion MCRS size; 0 on ESP */
    u8          sync_word_lo;     /* +76 0x24 (SX1262) or 0x00 (LR2021) */
    u8          ota_stage_kind;   /* +77 OTA_STAGE_* (0..4) */
    u8          flash_mb;         /* +78 Flash size in MiB (1, 4, 8, 16) */
    u8          max_tx_dbm;       /* +79 SX1262 input-power cap; 0 = legacy 22 dBm */
} McBoardDesc;

_Static_assert(sizeof(McBoardDesc) == BDESC_SIZE, "McBoardDesc size must be 80 bytes");
_Static_assert(offsetof(McBoardDesc, board_id)        == BDESC_BOARD_ID,        "board_id offset");
_Static_assert(offsetof(McBoardDesc, mcep_board_id)   == BDESC_MCEP_BOARD_ID,   "mcep_board_id offset");
_Static_assert(offsetof(McBoardDesc, radio_chip)      == BDESC_RADIO_CHIP,      "radio_chip offset");
_Static_assert(offsetof(McBoardDesc, radio_flags)     == BDESC_RADIO_FLAGS,     "radio_flags offset");
_Static_assert(offsetof(McBoardDesc, default_tx_dbm)  == BDESC_DEFAULT_TX_DBM,  "default_tx_dbm offset");
_Static_assert(offsetof(McBoardDesc, disp_type)       == BDESC_DISP_TYPE,       "disp_type offset");
_Static_assert(offsetof(McBoardDesc, serial_type)     == BDESC_SERIAL_TYPE,     "serial_type offset");
_Static_assert(offsetof(McBoardDesc, lfclk_src)       == BDESC_LFCLK_SRC,       "lfclk_src offset");
_Static_assert(offsetof(McBoardDesc, hw_caps)         == BDESC_HW_CAPS,         "hw_caps offset");
_Static_assert(offsetof(McBoardDesc, radio_sck)       == BDESC_RADIO_SCK,       "radio_sck offset");
_Static_assert(offsetof(McBoardDesc, fem_ctx)         == BDESC_FEM_CTX,         "fem_ctx offset");
_Static_assert(offsetof(McBoardDesc, vext_pin)        == BDESC_VEXT_PIN,        "vext_pin offset");
_Static_assert(offsetof(McBoardDesc, led_pin)         == BDESC_LED_PIN,         "led_pin offset");
_Static_assert(offsetof(McBoardDesc, btn_pin)         == BDESC_BTN_PIN,         "btn_pin offset");
_Static_assert(offsetof(McBoardDesc, touch_pin)       == BDESC_TOUCH_PIN,       "touch_pin offset");
_Static_assert(offsetof(McBoardDesc, piezo_a_pin)     == BDESC_PIEZO_A_PIN,     "piezo_a_pin offset");
_Static_assert(offsetof(McBoardDesc, piezo_b_pin)     == BDESC_PIEZO_B_PIN,     "piezo_b_pin offset");
_Static_assert(offsetof(McBoardDesc, ext_led_pin)     == BDESC_EXT_LED_PIN,     "ext_led_pin offset");
_Static_assert(offsetof(McBoardDesc, alert_outputs)   == BDESC_ALERT_OUTPUTS,   "alert_outputs offset");
_Static_assert(offsetof(McBoardDesc, batt_ain)        == BDESC_BATT_AIN,        "batt_ain offset");
_Static_assert(offsetof(McBoardDesc, sync_word_hi)    == BDESC_SYNC_WORD_HI,    "sync_word_hi offset");
_Static_assert(offsetof(McBoardDesc, batt_scale)      == BDESC_BATT_SCALE,      "batt_scale offset");
_Static_assert(offsetof(McBoardDesc, i2c_sda)         == BDESC_I2C_SDA,         "i2c_sda offset");
_Static_assert(offsetof(McBoardDesc, disp_sck)        == BDESC_DISP_SCK,        "disp_sck offset");
_Static_assert(offsetof(McBoardDesc, disp_i2c_addr)   == BDESC_DISP_I2C_ADDR,   "disp_i2c_addr offset");
_Static_assert(offsetof(McBoardDesc, uart_rx)         == BDESC_UART_RX,         "uart_rx offset");
_Static_assert(offsetof(McBoardDesc, name_ptr)        == BDESC_NAME_PTR,        "name_ptr offset");
_Static_assert(offsetof(McBoardDesc, mfr_ptr)         == BDESC_MFR_PTR,         "mfr_ptr offset");
_Static_assert(offsetof(McBoardDesc, flash_data_addr) == BDESC_FLASH_DATA_ADDR, "flash_data_addr offset");
_Static_assert(offsetof(McBoardDesc, flash_data_size) == BDESC_FLASH_DATA_SIZE, "flash_data_size offset");
_Static_assert(offsetof(McBoardDesc, comp_store_base) == BDESC_COMP_STORE_BASE, "comp_store_base offset");
_Static_assert(offsetof(McBoardDesc, comp_store_size) == BDESC_COMP_STORE_SIZE, "comp_store_size offset");
_Static_assert(offsetof(McBoardDesc, sync_word_lo)    == BDESC_SYNC_WORD_LO,    "sync_word_lo offset");
_Static_assert(offsetof(McBoardDesc, ota_stage_kind)  == BDESC_OTA_STAGE_KIND,  "ota_stage_kind offset");
_Static_assert(offsetof(McBoardDesc, flash_mb)        == BDESC_FLASH_MB,        "flash_mb offset");

_Static_assert(offsetof(McBoardDesc, max_tx_dbm)      == BDESC_MAX_TX_DBM,      "max_tx_dbm offset");

extern const McBoardDesc g_board_desc __attribute__((weak));
extern u32 g_fem_kind __attribute__((weak));

static inline const McBoardDesc *mc_board_desc(void) {
    return (const McBoardDesc *)mc_weak_ptr((void *)&g_board_desc);
}

/* A board may impose a conservative radio-drive ceiling below the chip limit. */
static inline i32 mc_board_tx_limit(const McBoardDesc *bd) {
    return (bd && bd->max_tx_dbm > 0u && bd->max_tx_dbm < 22u) ? (i32)bd->max_tx_dbm : 22;
}

static inline i8 mc_board_clamp_tx(const McBoardDesc *bd, i32 tx) {
    i32 max = mc_board_tx_limit(bd);
    return (i8)(tx < -9 ? -9 : tx > max ? max : tx);
}

/* GPIO2 identifies the FEM at boot. The user can switch the LNA off on V4.3. */
static inline bool mc_heltec_v4_has_kct8103l(void) {
#if MC_HAS_WIFI
    const u32 *kind = (const u32 *)mc_weak_ptr((void *)&g_fem_kind);
    return kind && *kind == 1u;
#else
    return false;
#endif
}

/* MQTT and DEVICE_INFO use the observer model names. GC1109 is shared by
 * V4.0 and V4.2, so only KCT8103L identifies a specific revision. */
static inline const char *mc_board_model(u8 board_id, const char *fallback) {
#if MC_HAS_WIFI
    if (board_id == BOARD_HELTEC_V4) {
        return mc_heltec_v4_has_kct8103l() ? "Heltec V4.3 OLED" : "Heltec V4 OLED";
    }
#else
    (void)board_id;
#endif
    return fallback;
}

static inline const char *mc_board_desc_model(const McBoardDesc *bd, bool companion,
                                              const char *fallback) {
    if (!bd) return fallback;
    const char *name = companion ? bd->mfr_ptr : bd->name_ptr;
    return mc_board_model(bd->board_id, name ? name : fallback);
}

static inline u32 mc_board_has_cap(u32 cap) {
    const McBoardDesc *bd = mc_board_desc();
    return (bd && (bd->hw_caps & cap) != 0u) ? 1u : 0u;
}

static inline u32 mc_board_is_epd(void) {
    const McBoardDesc *bd = mc_board_desc();
    return (bd && bd->disp_type >= DISP_TYPE_SSD1681 && bd->disp_type <= DISP_TYPE_SSD1682_FC1) ? 1u : 0u;
}

#endif /* MC_BOARD_H */
