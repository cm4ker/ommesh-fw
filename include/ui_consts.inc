/* ============================================================================
 * Shared ommesh-fw UI, Display Canvas & Sensor Constants (ARM, RV32, Xtensa)
 * Requires: meshcore_consts.inc (for OTA_UI_*, OTA_DECISION_*, UI_MODE_*)
 * ============================================================================ */

/* --- UI Page & Action Constants --- */
.equ UI_COMP_PAGES,          7
.equ UI_RPTR_PAGES,          5
.equ UI_RPTR_MAX_PAGES,      6
.equ UI_PAGE_RPTR_ARCHIVE,   5
.equ UI_PAGE_COMP_OTA,       5
.equ UI_PAGE_COMP_ADV,       6
.equ UI_PAGE_OTA_STATUS,     7
.equ UI_PAGE_BLE_PIN,        8
.equ UI_PAGE_OTA_PROMPT,     9
.equ UI_PAGE_POWEROFF,       10
.equ UI_PAGE_CATCHUP,        11
.equ UI_ACTION_OTA_ACCEPT,   0x81
.equ UI_ACTION_OTA_REJECT,   0x82
.equ UI_ACTION_CATCHUP_STOP, 0x83
.equ UI_HOME_AFTER_MS,       60000
.equ UI_LONG_PRESS_MS,       1000
.equ UI_MULTI_CLICK_MS,      280

/* --- Companion OTA Check UI States (g_ui_ota_chk) --- */
.equ OTA_CHK_IDLE,           0
.equ OTA_CHK_CHECKING,       1
.equ OTA_CHK_NO_ROOT,        2
.equ OTA_CHK_NO_RPTR,        3
.equ OTA_CHK_UP_TO_DATE,     4
.equ OTA_CHK_NO_REPLY,       5
.equ OTA_CHK_FETCHING,       6
.equ OTA_CHK_UNAVAIL,        7
.equ OTA_CHK_TOO_LARGE,      8
.equ OTA_CHK_AVAILABLE,      9

/* --- UI Message Ring & Contact Stride --- */
.equ UI_MSG_RING_CAP,        4
.equ UI_MSG_STRIDE,          228
.equ UI_MSG_OFF_TS,          0
.equ UI_MSG_OFF_FROM,        4
.equ UI_MSG_OFF_TEXT,        36
.equ UI_MSG_TEXT_CAP,        192
.equ COMP_CONT_STRIDE_UI,    152

/* --- Canvas Context Offsets (32 bytes) --- */
.equ CV_BUF,                 0
.equ CV_W,                   4
.equ CV_H,                   6
.equ CV_BY0,                 8
.equ CV_BY1,                 10
.equ CV_MODE,                12
.equ CV_SCALE,               13
.equ CV_STRIDE,              14
.equ CV_FG,                  16
.equ CV_BG,                  18
.equ CV_ACC,                 20
.equ CV_DIM,                 22
.equ CV_CARDBG,              24
.equ CV_CARDBD,              26
.equ CV_XMAX,                28
.equ CV_FONT,                30
.equ CV_FLAGS,               31

.equ UI_FONT_5X7,            0
.equ UI_FONT_8X11,           1
.equ CV_F_RGB565,            1
.equ CV_F_EPD,               2
.equ CV_F_TRUNC,             4

/* --- TFT RGB565 Palette --- */
.equ COL_TFT_BG,             0x0862
.equ COL_TFT_HDR,            0x10E4
.equ COL_TFT_CARDBG,         0x10E5
.equ COL_TFT_CARDBD,         0x29EB
.equ COL_TFT_FG,             0xF7BE
.equ COL_TFT_DIM,            0x8D39
.equ COL_TFT_DARKTXT,        0x0841
.equ COL_TFT_BAROFF,         0x2189
.equ COL_TFT_COMP,           0x073F
.equ COL_TFT_RPTR,           0x072E
.equ COL_TFT_AMBER,          0xFD80
.equ COL_TFT_RED,            0xFA8A
.equ COL_TFT_BLE,            0x2BDF

/* --- GPS & Sensor Constants --- */
.equ GPS_FRESH_MS,           5000
.equ EPOCH_2000,             946684800
.equ INA226_CFG_TRIGGERED,   0x4523
