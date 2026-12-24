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
.equ COMP_MSGQ_SLOTS,        256
.equ COMP_ADV_PATH_STRIDE,   76
.equ COMP_MAX_ADV_PATHS,     16
.equ COMP_BLOB_STRIDE,       260
.equ COMP_MAX_BLOBS,         16
.equ COMP_MAX_CONNS,         16
.equ COMP_MAX_SIGN_LEN,      8192
.equ RESP_CODE_STATS_V14,    24
.equ RESP_CODE_AUTOADD_CFG,  25
.equ RESP_CODE_REPEAT_FREQ,  26
.equ PUSH_CODE_TELEM_RESP,   0x8B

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

/* --- MCSP v2.1 Offline Catch-Up / Spooler Constants --- */
.equ REQ_TYPE_MCSP_PAGE,     0x0A
.equ REQ_TYPE_MCSP_ACK,      0x0C
.equ RESP_MCSP_PAGE,         0x8A
.equ MCSP_PROTO_VER,         2
.equ MCSP_FLASH_MAGIC,       0x5053434D  /* "MCSP" LE */
.equ MCSP_FLASH_HDR_SIZE,    32
.equ MCSP_PLAIN_MAX,         176
.equ MCSP_UNFRAG_RAW_MAX,    148
.equ MCSP_FRAG_CHUNK_MAX,    146
.equ MCSP_MAX_CHANNELS,      16
.equ MCSP_LIVE_RESERVE,      6
.equ MCSP_ACL_MAX,           16
.equ MCSP_DEFAULT_TTL_S,     259200      /* 72 hours */
.equ MCSP_FLAG_ZONE_DM,      0x01
.equ MCSP_FLAG_ZONE_GRP,     0x02
.equ MCSP_FLAG_RESUME_FRAG,  0x04
.equ MCSP_FLAG_INDEX_ONLY,   0x08
.equ MCSP_FLAG_FETCH_LIST,   0x10
.equ MCSP_STATUS_OK_DATA,    0x00
.equ MCSP_STATUS_EMPTY,      0x01
.equ MCSP_STATUS_FRAG_DATA,  0x02
.equ MCSP_STATUS_STALE_EPOCH, 0x03
.equ MCSP_STATUS_BUSY,       0x04
.equ MCSP_STATUS_BAD_REQ,    0x05
.equ MCSP_STATUS_FORBIDDEN,  0x06
.equ MCSP_STATUS_INDEX_DATA, 0x07
.equ MCSP_STATUS_HISTORY_GAP, 0x80
.equ MCSP_STATUS_TYPE_MASK,  0x7F
.equ MCSP_ACK_FLAG_DONE,     0x01
.equ MCSP_ACK_FLAG_PAUSED,   0x02
.equ MCSP_INGEST_ACCEPTED,   0
.equ MCSP_INGEST_DUP,        1
.equ MCSP_INGEST_IGNORED,    2
.equ MCSP_INGEST_NO_KEY,     3
.equ MCSP_INGEST_FOREIGN_TAG, 4
.equ MCSP_INGEST_QUEUE_FULL, 5
.equ MCSP_INGEST_CORRUPT,    6
.equ MCSP_MODE_PUBLIC,       0           /* Open to any ommesh-fw companion via ANON_REQ */
.equ MCSP_MODE_ACL,          1           /* Restricted to explicit spooler_acl entries */
/* Public mode: at most this many clients without an ACL entry may start per window. DMs are
 * selected by one key byte, so trying 256 keys would otherwise list everybody's ciphertexts. */
.equ MCSP_PUBLIC_NEW_MAX,    16
.equ MCSP_PUBLIC_NEW_WIN_MS, 600000
.equ MCSP_RATE_MIN_MS,       400         /* Min interval per client / public anon session */
