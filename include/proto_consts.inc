/* ============================================================================
 * Shared MeshCore-RS Protocol Extensions, Companion, Room, Bridge & FS Constants
 * Shared across ARM Thumb-2, RISC-V RV32IMAC, and Xtensa LX7.
 * ============================================================================ */

/* --- Companion Table Strides & Limits --- */
.equ COMP_CONT_DISK_LEN,     151
.equ COMP_CONT_STRIDE,       152
.equ COMP_MAX_CONTACTS,      350
.equ COMP_CHAN_STRIDE,       68
.equ COMP_MAX_CHANNELS,      40
.equ COMP_MSGQ_STRIDE,       180
.equ COMP_ADV_PATH_STRIDE,   76
.equ COMP_MAX_ADV_PATHS,     16
.equ COMP_BLOB_STRIDE,       260
.equ COMP_MAX_BLOBS,         16
.equ COMP_MAX_CONNS,         16
.equ COMP_MAX_SIGN_LEN,      8192

/* --- MCRS Extensions (ACK Table, Duty Budget, Flood Guard, Peer Data) --- */
.equ ACK_PRIMARY_SLOTS,      8
.equ ACK_OVERFLOW_SLOTS,     24
.equ DUTY_WINDOW_MS,         3600000
.equ DUTY_OFF_INIT,          12
.equ FG_OFF_DCOUNT,          4
.equ FG_OFF_DEDUP,           8
.equ FG_PEER_MAX,            16
.equ FG_PEER_STRIDE,         16
.equ PDQ_SLOTS,              8
.equ NODE_OFF_PASS_WIN_MS,   2628
.equ NODE_OFF_PASS_FAILS,    2632

/* --- Region / Room / Bridge / TimeSync --- */
.equ BR_MAGIC_HI,            0xC0
.equ BR_MAGIC_LO,            0x3E
.equ BR_MAX_FRAME,           250
.equ BR_OFF_SEEN,            0
.equ BR_OFF_SECRET,          1036
.equ ROOM_MAX_SUBS,          8
.equ TS_GW_MAX,              4
.equ TS_GW_STRIDE,           112

/* --- Safe Storage / LittleFS / Crash Record --- */
.equ CRASH_MAGIC,            0x43525348
.equ FOPS_READ,              0
.equ FOPS_WRITE,             4
.equ FOPS_ERASE,             8
.equ FOPS_CTX,               12
.equ LFS_TYPE_REG,           0x11
.equ LFS_TYPE_SUPERBLOCK,    0x2E
.equ NF_OFF_FLOOR,           0
