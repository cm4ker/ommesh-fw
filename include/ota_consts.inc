/* ============================================================================
 * Shared OTA, Release Envelope, In-Place Planner & Storage VTable Constants
 * Shared across ARM Thumb-2, RISC-V RV32IMAC, and Xtensa LX7.
 * ============================================================================ */

/* --- OTA Trial Boot & Error Codes (supplementing meshcore_consts.inc) --- */
.equ FW_MAX_TRIAL_BOOTS,     3
.equ OTA_ERR_NOT_OWNER,      15
.equ OTA_ERR_NO_ROOT,        16
.equ OTA_ERR_INSTALLED,      17
.equ OTA_ERR_BUSY,           19   /* another channel is updating right now */

/* Who sent an OTA request; a running session belongs to the channel that opened it */
.equ OTA_SRC_NONE,           0
.equ OTA_SRC_SERIAL,         1    /* physical access: may always take over */
.equ OTA_SRC_BLE,            2
.equ OTA_SRC_TCP,            3
.equ OTA_SRC_HTTP,           4
.equ OTA_SRC_LORA,           5
.equ OTA_SRC_PULL,           6
.equ OTA_SRC_IDLE_MS,        120000   /* silent this long = other channels may take over */

/* --- Release Metadata Struct Offsets (84 bytes) --- */
.equ RM_OFF_BOARD,           0
.equ RM_OFF_ROLE,            1
.equ RM_OFF_FLAGS,           2
.equ RM_OFF_VER_LEN,         3
.equ RM_OFF_COUNTER,         4
.equ RM_OFF_IMAGE_LEN,       8
.equ RM_OFF_ISSUED,          12
.equ RM_OFF_SHA256,          16
.equ RM_OFF_VERSION,         48
.equ RM_OFF_WIRE_LEN,        80

/* --- Release Policy Struct Offsets --- */
.equ RP_OFF_ROOTS,           0
.equ RP_OFF_OWNERS,          8
.equ RP_OFF_BOARD,           16
.equ RP_OFF_ROLE,            17

/* --- OTA Storage VTable Offsets --- */
.equ VT_CAPACITY,            0
.equ VT_ERASE,               4
.equ VT_WRITE,               8
.equ VT_READ,                12

/* --- In-Place Plan Header Offsets --- */
.equ IPH_OFF_OLD_LEN,        0
.equ IPH_OFF_NEW_LEN,        4
.equ IPH_OFF_SHIFT,          8
.equ IPH_OFF_PAGES,          12
.equ IPH_OFF_LEN,            16
.equ IPH_OFF_SHA256,         20
