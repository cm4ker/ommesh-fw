/* ============================================================================
 * MeshCore Pure Assembly — Shared Protocol, Crypto, Radio & Struct Constants
 * Compatible with GNU as / LLVM integrated assembler across ARM, RV32, Xtensa.
 * Matches C:\projects\meshcore_rust (MeshCore v1.19 wire format).
 * ============================================================================ */

/* --- MeshCore Core Sizes --- */
.equ MC_MAX_HASH_SIZE,          8
.equ MC_PUB_KEY_SIZE,           32
.equ MC_PRV_KEY_SIZE,           64
.equ MC_SEED_SIZE,              32
.equ MC_SIGNATURE_SIZE,         64
.equ MC_MAX_ADVERT_DATA_SIZE,   32
.equ MC_CIPHER_KEY_SIZE,        16
.equ MC_CIPHER_BLOCK_SIZE,      16
.equ MC_CIPHER_MAC_SIZE,        2
.equ MC_PATH_HASH_SIZE,         1
.equ MC_MAX_PACKET_PAYLOAD,     184
.equ MC_MAX_PATH_SIZE,          64
.equ MC_MAX_TRANS_UNIT,         255

/* --- Packet Header Bitfields --- */
.equ MC_PH_ROUTE_MASK,          0x03
.equ MC_PH_TYPE_SHIFT,          2
.equ MC_PH_TYPE_MASK,           0x0F
.equ MC_PH_VER_SHIFT,           6
.equ MC_PH_VER_MASK,            0x03
.equ MC_PATH_HASH_COUNT_MASK,   0x3F
.equ MC_PAYLOAD_VER_1,          0x00

/* --- Route Types --- */
.equ MC_ROUTE_TRANSPORT_FLOOD,  0x00
.equ MC_ROUTE_FLOOD,            0x01
.equ MC_ROUTE_DIRECT,           0x02
.equ MC_ROUTE_TRANSPORT_DIRECT, 0x03

/* --- Payload Types --- */
.equ MC_PT_REQ,                 0x00
.equ MC_PT_RESPONSE,            0x01
.equ MC_PT_TXT_MSG,             0x02
.equ MC_PT_ACK,                 0x03
.equ MC_PT_ADVERT,              0x04
.equ MC_PT_GRP_TXT,             0x05
.equ MC_PT_GRP_DATA,            0x06
.equ MC_PT_ANON_REQ,            0x07
.equ MC_PT_PATH,                0x08
.equ MC_PT_TRACE,               0x09
.equ MC_PT_MULTIPART,           0x0A
.equ MC_PT_CONTROL,             0x0B
.equ MC_PT_RAW_CUSTOM,          0x0F

/* --- Advert AppData Flags & Types --- */
.equ MC_ADV_TYPE_NONE,          0
.equ MC_ADV_TYPE_CHAT,          1
.equ MC_ADV_TYPE_REPEATER,      2
.equ MC_ADV_TYPE_ROOM,          3
.equ MC_ADV_TYPE_SENSOR,        4
.equ MC_ADV_LATLON_MASK,        0x10
.equ MC_ADV_FEAT1_MASK,         0x20
.equ MC_ADV_FEAT2_MASK,         0x40
.equ MC_ADV_NAME_MASK,          0x80

/* --- Struct Packet Layout (260 bytes, 4-byte aligned) ---
 *   +0   u8   header
 *   +1   u8   path_len
 *   +2   i8   snr          (SNR * 4)
 *   +3   u8   rssi_abs     (-RSSI in dBm)
 *   +4   u16  transport_code0
 *   +6   u16  transport_code1
 *   +8   u16  payload_len
 *   +10  u16  _pad
 *   +12  u8[64]  path
 *   +76  u8[184] payload
 * Total: 260 bytes
 */
.equ PKT_OFF_HEADER,            0
.equ PKT_OFF_PATH_LEN,          1
.equ PKT_OFF_SNR,               2
.equ PKT_OFF_RSSI,              3
.equ PKT_OFF_TC0,               4
.equ PKT_OFF_TC1,               6
.equ PKT_OFF_PAYLOAD_LEN,       8
.equ PKT_OFF_PATH,              12
.equ PKT_OFF_PAYLOAD,           76
.equ PKT_STRUCT_SIZE,           260

/* --- Struct RadioParams Layout (16 bytes, 4-byte aligned) ---
 *   +0   u32  freq_hz      (e.g. 869618000)
 *   +4   u32  bw_hz        (e.g. 62500)
 *   +8   u8   sf           (5..12, default 8)
 *   +9   u8   cr           (5..8, default 5)
 *   +10  i8   tx_power     (-9..22 dBm, default 22)
 *   +11  u8   flags        (bit0: rx_boost, bit1: use_tcxo, bit2: rx_patch, bit3: has_fem)
 *   +12  u16  preamble_len (32 if sf<=8 else 16)
 *   +14  u8   sync_word_hi (0x14 for SX1262)
 *   +15  u8   sync_word_lo (0x24 for SX1262)
 */
.equ RCFG_OFF_FREQ_HZ,          0
.equ RCFG_OFF_BW_HZ,            4
.equ RCFG_OFF_SF,               8
.equ RCFG_OFF_CR,               9
.equ RCFG_OFF_TX_POWER,         10
.equ RCFG_OFF_FLAGS,            11
.equ RCFG_OFF_PREAMBLE,         12
.equ RCFG_OFF_SW_HI,            14
.equ RCFG_OFF_SW_LO,            15
.equ RCFG_STRUCT_SIZE,          16

/* --- Struct SeenTable Layout (4104 bytes) ---
 *   +0   u32  head         (ring index 0..cap-1)
 *   +4   u32  count        (0..cap)
 *   +8   u8[512 * 8] entries (4096 bytes)
 */
.equ SEEN_CAPACITY,             512
.equ SEEN_OFF_HEAD,             0
.equ SEEN_OFF_COUNT,            4
.equ SEEN_OFF_ENTRIES,          8
.equ SEEN_STRUCT_SIZE,          4104

/* --- Struct NodeState Layout (2048 bytes) ---
 *   +0    u8[64]  prv_key       (orlp expanded 64-byte private key)
 *   +64   u8[32]  pub_key       (Ed25519 public key)
 *   +96   u8[32]  node_name     (NUL-terminated UTF-8, max 31 chars)
 *   +128  u8[16]  admin_pass    (NUL-terminated, default "password")
 *   +144  u8[16]  guest_pass    (NUL-terminated)
 *   +160  RadioParams (16 bytes)
 *   +176  i32     lat_udeg      (latitude * 1e6)
 *   +180  i32     lon_udeg      (longitude * 1e6)
 *   +184  u32     rtc_sec       (current epoch seconds)
 *   +188  u32     uptime_ms
 *   +192  u32     rx_count
 *   +196  u32     tx_count
 *   +200  u32     fwd_count
 *   +204  u32     dup_drop_count
 *   +208  u32     err_count
 *   +212  u8      role          (MC_ADV_TYPE_REPEATER=2, MC_ADV_TYPE_CHAT=1, MC_ADV_TYPE_ROOM=3)
 *   +213  u8      max_hops      (default 64)
 *   +214  u8      tx_delay_factor (default 10 -> 1.0x)
 *   +215  u8      board_id
 *   +216  u16     batt_mv       (battery millivolts)
 *   +218  u16     flags         (bit0: repeat_enabled, bit1: powersaving, bit2: room_enabled)
 *   +220  u32     last_admin_ts
 *   +224  u32     neighbor_count
 *   +228  u8[50*48] neighbors   (50 neighbors x 48 bytes: 32B pubkey, 4B last_seen, 1B snr, 1B rssi, 1B hops, 1B flags, 8B reserved)
 *   +2628 u8[20]  _pad / extensions
 *   +2648 SeenTable (4104 bytes)
 * Total: 6752 bytes
 */
.equ NODE_OFF_PRV_KEY,          0
.equ NODE_OFF_PUB_KEY,          64
.equ NODE_OFF_NAME,             96
.equ NODE_OFF_ADMIN_PASS,       128
.equ NODE_OFF_GUEST_PASS,       144
.equ NODE_OFF_RADIO,            160
.equ NODE_OFF_LAT,              176
.equ NODE_OFF_LON,              180
.equ NODE_OFF_RTC_SEC,          184
.equ NODE_OFF_UPTIME_MS,        188
.equ NODE_OFF_RX_COUNT,         192
.equ NODE_OFF_TX_COUNT,         196
.equ NODE_OFF_FWD_COUNT,        200
.equ NODE_OFF_DUP_COUNT,        204
.equ NODE_OFF_ERR_COUNT,        208
.equ NODE_OFF_ROLE,             212
.equ NODE_OFF_MAX_HOPS,         213
.equ NODE_OFF_TX_DELAY,         214
.equ NODE_OFF_BOARD_ID,         215
.equ NODE_OFF_BATT_MV,          216
.equ NODE_OFF_FLAGS,            218
.equ NODE_OFF_LAST_ADMIN_TS,    220
.equ NODE_OFF_NEIGHBOR_COUNT,   224
.equ NODE_OFF_NEIGHBORS,        228
/* v1.19 NodeState extensions inside _pad (2634..2647) */
.equ NODE_OFF_SEEN_SIZE,          2634  /* u16 */
.equ NODE_OFF_FLOOD_TTL,          2636  /* u8 */
.equ NODE_OFF_TEMP_VALID,         2637  /* u8 (0=no reading, 1=valid internal temp in NODE_OFF_TEMP_DC) */
.equ NODE_OFF_FLOOD_MAX_UNSCOPED, 2638  /* u8 (0=default/off; 1..63=unscoped & scope-0 flood cap, #3682) */
.equ NODE_OFF_FLOOD_MAX_ADVERT,   2639  /* u8 (0=default/off; 1..63=advert flood cap) */
.equ NODE_OFF_ADVERT_LOC_POLICY,  2640  /* u8 (0=none, 1=share, 2=prefs, #3815) */
.equ NODE_OFF_TZ_QUARTER_HRS,     2641  /* i8 (-48..+56 = -12.00..+14.00h in 15-min steps, #3610/#3617) */
.equ NODE_OFF_ADC_MULT_X1000,     2642  /* u16 (0=board default; high bit selects mV/LSB on ARM) */
.equ MC_ADC_SCALE_LSB,            0x8000
.equ NODE_OFF_GPS_PERIOD_S,       2644  /* u16 (0=continuous; >0=periodic GPS interval secs, #3753) */
.equ NODE_OFF_TEMP_DC,            2646  /* i16 (signed 0.1 degC internal MCU die temperature) */
.equ NODE_OFF_SEEN,               2648
.equ NODE_STRUCT_SIZE,            6752
.equ MC_TEMP_INVALID,             -32768  /* i16/i32 sentinel when MCU temp sensor unavailable */

/* v1.19 ACL permission roles (#4014) */
.equ PERM_ACL_GUEST,            1
.equ PERM_ACL_RO,               2
.equ PERM_ACL_ADMIN,            3
.equ PERM_ACL_ROLE_MASK,        3

/* v1.19 advert.loc policies (#3815) */
.equ ADVERT_LOC_NONE,           0
.equ ADVERT_LOC_SHARE,          1
.equ ADVERT_LOC_PREFS,          2

.equ NEIGHBOR_STRIDE,           48
.equ NEIGHBOR_MAX,              50

/* --- Companion App Binary Protocol (v14) --- */
.equ COMP_FRAME_IN,             0x3C   /* '<' host -> radio */
.equ COMP_FRAME_OUT,            0x3E   /* '>' radio -> host */

.equ CMD_APP_START,             1
.equ CMD_SEND_TXT_MSG,          2
.equ CMD_SEND_CHANNEL_TXT_MSG,  3
.equ CMD_GET_CONTACTS,          4
.equ CMD_GET_DEVICE_TIME,       5
.equ CMD_SET_DEVICE_TIME,       6
.equ CMD_SEND_SELF_ADVERT,      7
.equ CMD_SET_ADVERT_NAME,       8
.equ CMD_ADD_UPDATE_CONTACT,    9
.equ CMD_SYNC_NEXT_MESSAGE,     10
.equ CMD_SET_RADIO_PARAMS,      11
.equ CMD_SET_RADIO_TX_POWER,    12
.equ CMD_RESET_PATH,            13
.equ CMD_SET_ADVERT_LATLON,     14
.equ CMD_REMOVE_CONTACT,        15
.equ CMD_SHARE_CONTACT,         16
.equ CMD_EXPORT_CONTACT,        17
.equ CMD_IMPORT_CONTACT,        18
.equ CMD_REBOOT,                19
.equ CMD_GET_BATT_AND_STORAGE,  20
.equ CMD_SET_TUNING_PARAMS,     21
.equ CMD_DEVICE_QUERY,          22
.equ CMD_EXPORT_PRIVATE_KEY,    23
.equ CMD_IMPORT_PRIVATE_KEY,    24
.equ CMD_SEND_RAW_DATA,         25
.equ CMD_SEND_LOGIN,            26
.equ CMD_SEND_STATUS_REQ,       27
.equ CMD_HAS_CONNECTION,        28
.equ CMD_LOGOUT,                29
.equ CMD_GET_CONTACT_BY_KEY,    30
.equ CMD_GET_CHANNEL,           31
.equ CMD_SET_CHANNEL,           32
.equ CMD_SIGN_START,            33
.equ CMD_SIGN_DATA,             34
.equ CMD_SIGN_FINISH,           35
.equ CMD_SEND_TRACE_PATH,       36
.equ CMD_SET_DEVICE_PIN,        37
.equ CMD_SET_OTHER_PARAMS,      38
.equ CMD_SEND_TELEMETRY_REQ,    39
.equ CMD_GET_CUSTOM_VARS,       40
.equ CMD_SET_CUSTOM_VAR,        41
.equ CMD_GET_ADVERT_PATH,       42
.equ CMD_GET_TUNING_PARAMS,     43
.equ CMD_SEND_BINARY_REQ,       50
.equ CMD_FACTORY_RESET,         51
.equ CMD_SEND_PATH_DISCOVERY_REQ, 52
.equ CMD_SET_FLOOD_SCOPE_KEY,   54
.equ CMD_SET_FLOOD_SCOPE,       54
.equ CMD_SEND_CONTROL_DATA,     55
.equ CMD_GET_STATS,             56
.equ CMD_SEND_ANON_REQ,         57
.equ CMD_SET_AUTOADD_CONFIG,    58
.equ CMD_GET_AUTOADD_CONFIG,    59
.equ CMD_GET_ALLOWED_REPEAT_FREQ, 60
.equ CMD_SET_PATH_HASH_MODE,    61
.equ CMD_SEND_CHANNEL_DATA,     62
.equ CMD_SET_DEFAULT_FLOOD_SCOPE, 63
.equ CMD_GET_DEFAULT_FLOOD_SCOPE, 64
.equ CMD_SEND_RAW_PACKET,       65
.equ CMD_RUN_CLI_COMMAND,       66

.equ RESP_CODE_OK,              0
.equ RESP_CODE_ERR,             1
.equ RESP_CODE_CONTACTS_START,  2
.equ RESP_CODE_CONTACT,         3
.equ RESP_CODE_END_OF_CONTACTS, 4
.equ RESP_CODE_SELF_INFO,       5
.equ RESP_CODE_SENT,            6
.equ RESP_CODE_CONTACT_MSG_RX,  7
.equ RESP_CODE_CHANNEL_MSG_RX,  8
.equ RESP_CODE_CURR_TIME,       9
.equ RESP_CODE_NO_MORE_MSGS,    10
.equ RESP_CODE_EXPORT_CONTACT,  11
.equ RESP_CODE_BATT_STORAGE,    12
.equ RESP_CODE_DEVICE_INFO,     13
.equ RESP_CODE_PRIVATE_KEY,     14
.equ RESP_CODE_DISABLED,        15
.equ RESP_CODE_CONTACT_MSG_V3,  16
.equ RESP_CODE_CHANNEL_MSG_V3,  17
.equ RESP_CODE_CHANNEL_INFO,    18
.equ RESP_CODE_SIGN_START,      19
.equ RESP_CODE_SIGNATURE,       20
.equ RESP_CODE_CUSTOM_VARS,     21
.equ RESP_CODE_ADVERT_PATH,     22
.equ RESP_CODE_TUNING_PARAMS,   23
.equ RESP_CODE_STATS,           24
.equ RESP_CODE_AUTOADD_CONFIG,  25
.equ RESP_CODE_ALLOWED_REPEAT_FREQ, 26
.equ RESP_ALLOWED_REPEAT_FREQ,  26
.equ RESP_CODE_CHANNEL_DATA_RECV, 27
.equ RESP_CODE_DEFAULT_FLOOD_SCOPE, 28
.equ RESP_CODE_CLI_REPLY,       29

.equ PUSH_CODE_ADVERT,          0x80
.equ PUSH_CODE_PATH_UPDATED,    0x81
.equ PUSH_CODE_SEND_CONFIRMED,  0x82
.equ PUSH_CODE_MSG_WAITING,     0x83
.equ PUSH_CODE_RAW_DATA,        0x84
.equ PUSH_CODE_LOGIN_SUCCESS,   0x85
.equ PUSH_CODE_LOGIN_FAIL,      0x86
.equ PUSH_CODE_STATUS_RESPONSE, 0x87
.equ PUSH_CODE_LOG_RX_DATA,     0x88
.equ PUSH_CODE_TRACE_DATA,      0x89
.equ PUSH_CODE_NEW_ADVERT,      0x8A
.equ PUSH_CODE_TELEMETRY_RESPONSE, 0x8B
.equ PUSH_CODE_BINARY_RESPONSE, 0x8C
.equ PUSH_CODE_PATH_DISCOVERY_RESPONSE, 0x8D
.equ PUSH_CODE_PATH_DISCOVERY_RESP, 0x8D
.equ PUSH_CODE_CONTROL_DATA,    0x8E
.equ PUSH_CODE_CONTACT_DELETED, 0x8F
.equ PUSH_CODE_CONTACTS_FULL,   0x90

.equ ERR_CODE_UNSUPPORTED_CMD,  1
.equ ERR_CODE_NOT_FOUND,        2
.equ ERR_CODE_TABLE_FULL,       3
.equ ERR_CODE_BAD_STATE,        4
.equ ERR_CODE_FILE_IO_ERROR,    5
.equ ERR_CODE_ILLEGAL_ARG,      6

.equ OUT_PATH_UNKNOWN,          0xFF
.equ MAX_GROUP_DATA_LENGTH,     165
.equ MAX_CHANNEL_DATA_LENGTH,   167
.equ REACTION_DATA_TYPE,        0xFF0E

.equ REQ_TYPE_GET_STATUS,       0x01
.equ REQ_TYPE_KEEP_ALIVE,       0x02
.equ REQ_TYPE_GET_TELEMETRY_DATA, 0x03
.equ REQ_TYPE_GET_TELEMETRY,    0x03
.equ REQ_TYPE_GET_ACCESS_LIST,  0x05
.equ REQ_TYPE_GET_NEIGHBOURS,   0x06
.equ REQ_TYPE_GET_OWNER_INFO,   0x07
.equ REQ_TYPE_SUBSCRIBE,        0x08  /* v1.19 (#3892): repeater telemetry push subscribe */
.equ REQ_TYPE_UNSUBSCRIBE,      0x09  /* v1.19 (#3892): repeater telemetry push unsubscribe */
.equ ANON_REQ_TYPE_REGIONS,     0x01
.equ ANON_REQ_TYPE_OWNER,       0x02
.equ ANON_REQ_TYPE_BASIC,       0x03
.equ TELEM_SUBSCRIBE_MAX_SECS,  3600
.equ TELEM_SUB_MAX,             4
.equ TELEM_SUB_STRIDE,          96
.equ GPS_PERIODIC_ACQ_TIMEOUT_MS, 300000
.equ GPS_SETTLE_MS,             5000
.equ GPS_FIRST_FIX_DEFAULT_S,   3600
.equ CTL_TYPE_NODE_DISCOVER_REQ,  0x80
.equ CTL_TYPE_NODE_DISCOVER_RESP, 0x90

.equ NODE_FLAG_LED_OFF,           0x0008
.equ NODE_FLAG_HASH_MODE_SHIFT,   4       /* bits 4..5: path.hash.mode (0=1B, 1=2B, 2=3B hop hash) */
.equ NODE_FLAG_HASH_MODE_MASK,    0x0030
.equ MC_DEFAULT_PATH_HASH_MODE,   1       /* default path.hash.mode: 1 = 2-byte hop hash */
.equ NODE_FLAG_FLOOD_MAX_SET,     0x0040  /* max_hops explicitly configured (0 = block all flood) */
.equ NODE_FLAG_FLOOD_UNSCOPED_SET, 0x0080 /* flood_max_unscoped explicitly configured (0 = block) */
.equ NODE_FLAG_ADVERT,            0x0100
.equ NODE_FLAG_REBOOT,            0x0200
.equ NODE_FLAG_RADIO_DIRTY,       0x0400
.equ NODE_FLAG_TX_PENDING,        0x0800
.equ NODE_FLAG_ADVERT_FLOOD,      0x1000
.equ NODE_FLAG_POWEROFF,          0x2000
.equ NODE_FLAG_ADVERT_ZEROHOP,    0x4000
.equ NODE_FLAG_FLOOD_ADVERT_SET,  0x8000  /* flood_max_advert explicitly configured (0 = block) */

/* --- SX1262 Opcodes & Registers --- */
.equ SX1262_CMD_SET_SLEEP,              0x84
.equ SX1262_CMD_SET_STANDBY,            0x80
.equ SX1262_CMD_SET_TX,                 0x83
.equ SX1262_CMD_SET_RX,                 0x82
.equ SX1262_CMD_SET_REGULATOR_MODE,     0x96
.equ SX1262_CMD_CALIBRATE,              0x89
.equ SX1262_CMD_CALIBRATE_IMAGE,        0x98
.equ SX1262_CMD_SET_PA_CONFIG,          0x95
.equ SX1262_CMD_WRITE_REGISTER,         0x0D
.equ SX1262_CMD_READ_REGISTER,          0x1D
.equ SX1262_CMD_WRITE_BUFFER,           0x0E
.equ SX1262_CMD_READ_BUFFER,            0x1E
.equ SX1262_CMD_SET_DIO_IRQ_PARAMS,     0x08
.equ SX1262_CMD_GET_IRQ_STATUS,         0x12
.equ SX1262_CMD_CLEAR_IRQ_STATUS,       0x02
.equ SX1262_CMD_SET_DIO2_RF_SWITCH,     0x9D
.equ SX1262_CMD_SET_DIO3_TCXO,          0x97
.equ SX1262_CMD_SET_RF_FREQUENCY,       0x86
.equ SX1262_CMD_SET_PACKET_TYPE,        0x8A
.equ SX1262_CMD_SET_TX_PARAMS,          0x8E
.equ SX1262_CMD_SET_MODULATION_PARAMS,  0x8B
.equ SX1262_CMD_SET_PACKET_PARAMS,      0x8C
.equ SX1262_CMD_SET_BUFFER_BASE,        0x8F
.equ SX1262_CMD_GET_RX_BUFFER_STATUS,   0x13
.equ SX1262_CMD_GET_PACKET_STATUS,      0x14
.equ SX1262_CMD_GET_RSSI_INST,          0x15
.equ SX1262_CMD_GET_DEVICE_ERRORS,      0x17
.equ SX1262_CMD_CLEAR_DEVICE_ERRORS,    0x07
.equ SX1262_CMD_SET_CAD_PARAMS,         0x88
.equ SX1262_CMD_SET_CAD,                0xC5

.equ SX1262_REG_SYNC_WORD,              0x0740
.equ SX1262_REG_IQ_POLARITY,            0x0736
.equ SX1262_REG_RANDOM,                 0x0819
.equ SX1262_REG_RX_GAIN,                0x08AC
.equ SX1262_REG_TX_CLAMP,               0x08D8
.equ SX1262_REG_OCP,                    0x08E7
.equ SX1262_REG_HELTEC_V4_PATCH,        0x08B5
.equ SX1262_REG_RX_HEADER_CRC,          0x076B /* bit 4 = CRC present in LoRa RX header (#3739) */

.equ SX1262_IRQ_TX_DONE,                0x0001
.equ SX1262_IRQ_RX_DONE,                0x0002
.equ SX1262_IRQ_PREAMBLE_DETECTED,      0x0004
.equ SX1262_IRQ_HEADER_VALID,           0x0010
.equ SX1262_IRQ_HEADER_ERR,             0x0020
.equ SX1262_IRQ_CRC_ERR,                0x0040
.equ SX1262_IRQ_CAD_DONE,               0x0080
.equ SX1262_IRQ_CAD_DETECTED,           0x0100
.equ SX1262_IRQ_TIMEOUT,                0x0200
.equ SX1262_IRQ_ALL,                    0x43FF

/* --- Semtech LR2021 16-bit Opcodes --- */
.equ LR2021_CMD_NOP,                    0x0000
.equ LR2021_CMD_READ_RX_FIFO,           0x0001
.equ LR2021_CMD_WRITE_TX_FIFO,          0x0002
.equ LR2021_CMD_GET_VERSION,            0x0101
.equ LR2021_CMD_WRITE_REG_MEM_MASK32,   0x0105
.equ LR2021_CMD_GET_ERRORS,             0x0110
.equ LR2021_CMD_CLEAR_ERRORS,           0x0111
.equ LR2021_CMD_SET_DIO_FUNCTION,       0x0112
.equ LR2021_CMD_SET_DIO_IRQ_CONFIG,     0x0115
.equ LR2021_CMD_CLEAR_IRQ,              0x0116
.equ LR2021_CMD_CLEAR_RX_FIFO,          0x011E
.equ LR2021_CMD_CLEAR_TX_FIFO,          0x011F
.equ LR2021_CMD_SET_TCXO_MODE,          0x0120
.equ LR2021_CMD_CALIBRATE,              0x0122
.equ LR2021_CMD_CALIB_FRONT_END,        0x0123
.equ LR2021_CMD_GET_RANDOM,             0x0126
.equ LR2021_CMD_SET_SLEEP,              0x0127
.equ LR2021_CMD_SET_STANDBY,            0x0128
.equ LR2021_CMD_SET_XOSC_CP_TRIM,       0x0131
.equ LR2021_CMD_SET_TEMP_COMP_CFG,      0x0132
.equ LR2021_CMD_SET_RF_FREQUENCY,       0x0200
.equ LR2021_CMD_SET_RX_PATH,            0x0201
.equ LR2021_CMD_SET_PA_CONFIG,          0x0202
.equ LR2021_CMD_SET_TX_PARAMS,          0x0203
.equ LR2021_CMD_SET_FALLBACK_MODE,      0x0206
.equ LR2021_CMD_SET_PACKET_TYPE,        0x0207
.equ LR2021_CMD_GET_RSSI_INST,          0x020B
.equ LR2021_CMD_SET_RX,                 0x020C
.equ LR2021_CMD_SET_TX,                 0x020D
.equ LR2021_CMD_GET_RX_PKT_LENGTH,      0x0212
.equ LR2021_CMD_SET_LORA_MOD_PARAMS,    0x0220
.equ LR2021_CMD_SET_LORA_PKT_PARAMS,    0x0221
.equ LR2021_CMD_SET_LORA_SYNCWORD,      0x0223
.equ LR2021_CMD_SET_LORA_CAD_PARAMS,    0x0227
.equ LR2021_CMD_SET_LORA_CAD,           0x0228
.equ LR2021_CMD_GET_LORA_PKT_STATUS,    0x022A

/* --- Board IDs (matching all 10 boards from meshcore_rust) --- */
.equ BOARD_PROMICRO,            1
.equ BOARD_TECHO,               2
.equ BOARD_T114,                3
.equ BOARD_T096,                4
.equ BOARD_MESHPOCKET,          5
.equ BOARD_XIAO_C6,             6
.equ BOARD_HELTEC_V4,           7
.equ BOARD_HELTEC_V3,           8
.equ BOARD_HELTEC_PAPER,        9
.equ BOARD_T3S3,                10
.equ BOARD_M5STACK_E22,         11
.equ BOARD_HELTEC_V4_R8,        12

/* --- Forward/Routing Action Return Codes --- */
.equ ROUTE_DROP,                0
.equ ROUTE_LOCAL,               1
.equ ROUTE_FORWARD_FLOOD,       2
.equ ROUTE_FORWARD_DIRECT,      3
.equ ROUTE_FORWARD_TRACE,       4

/* ============================================================================
 * Phase 2 — Full meshcore-rs (0.9.0-dev.28) Constants & Wire Formats
 * ============================================================================ */

/* --- MCEP Wire Board IDs (MeshCore Extension Protocol) --- */
.equ MCEP_BOARD_HELTEC_V4,          1
.equ MCEP_BOARD_HELTEC_V3,          2
.equ MCEP_BOARD_XIAO_C6,            3
.equ MCEP_BOARD_T_ECHO,             4
.equ MCEP_BOARD_PROMICRO,           5
.equ MCEP_BOARD_HELTEC_PAPER,       6
.equ MCEP_BOARD_HELTEC_T114,        7
.equ MCEP_BOARD_T3S3,               8
.equ MCEP_BOARD_HELTEC_T096,        9
.equ MCEP_BOARD_HELTEC_MESH_POCKET, 10
.equ MCEP_BOARD_M5STACK_E22,        11
.equ MCEP_BOARD_HELTEC_V4_R8,       12

.equ MCEP_ROLE_REPEATER,            1
.equ MCEP_ROLE_COMPANION,           2

/* --- MCEP v4 Extension Protocol (opcode 0x70, push 0xE0) --- */
.equ MCEP_VERSION,                  4
.equ MCEP_OPCODE,                   0x70
.equ MCEP_PUSH_OPCODE,              0xE0
.equ MCEP_SUB_INFO,                 0x00
.equ MCEP_SUB_SEND_PEER_DATA,       0x01
.equ MCEP_SUB_SYNC_PEER_DATA,       0x02
.equ MCEP_SUB_PEER_DATA_WAITING,    0x03
.equ MCEP_SUB_ACL_PAGE,             0x04
.equ MCEP_SUB_SCREEN,               0x05
.equ MCEP_SUB_ALERT_FOCUS,          0x07
.equ MCEP_SUB_TX_QUEUE,             0x09
.equ MCEP_SUB_TX_QUEUE_SEND,        0x0A
.equ MCEP_SUB_MCSP,                 0x0B
.equ MCEP_MCSP_OP_SEND_REQ,         0x01
.equ MCEP_MCSP_OP_DECRYPT_DM,       0x02
.equ MCEP_MCSP_OP_LIVE_HASHES,      0x03
.equ MCEP_MCSP_DECRYPT_NEED_MORE,   0xFF
.equ MCEP_MAX_PEER_DATA_LEN,        150
.equ MC_TXT_TYPE_PEER_DATA,         0x38

/* MCEP v4 versioned feature IDs: (u8 feat_id, u8 feat_ver) pairs in SUB_INFO */
.equ MCEP_FEAT_SCREEN,              0x01
.equ MCEP_FEAT_LED,                 0x02
.equ MCEP_FEAT_GPS,                 0x03
.equ MCEP_FEAT_WIFI,                0x04
.equ MCEP_FEAT_FEM_LNA,             0x05
.equ MCEP_FEAT_ADC_MULT,            0x06
.equ MCEP_FEAT_OTA,                 0x07
.equ MCEP_FEAT_ROLLBACK,            0x08
.equ MCEP_FEAT_TIMESYNC,            0x09
.equ MCEP_FEAT_SENSORS,             0x0A
.equ MCEP_FEAT_ROOM,                0x0B
.equ MCEP_FEAT_BLE_OTA,             0x0C
.equ MCEP_FEAT_WIFI_OTA,            0x0D
.equ MCEP_FEAT_POWERSAVE,           0x0E
.equ MCEP_FEAT_MQTT,                0x0F
.equ MCEP_FEAT_PEER_DATA,           0x10
.equ MCEP_FEAT_ACL_PAGES,           0x11
.equ MCEP_FEAT_ALERTS,              0x12
.equ MCEP_FEAT_ALERT_PIEZO,         0x13
.equ MCEP_FEAT_ALERT_EXT_LED,       0x14
.equ MCEP_FEAT_ALERT_FOCUS,         0x15
.equ MCEP_FEAT_ALERT_REMINDER,      0x16
.equ MCEP_FEAT_TX_QUEUE,            0x17
.equ MCEP_FEAT_SPOOLER,             0x18
.equ MCEP_FEAT_SPOOLER_CLIENT,      0x19
.equ MCEP_FEAT_MAX,                 0x19

/* --- OTA Protocol (crates/meshcore/src/ota.rs) --- */
.equ OTA_SECTOR_SIZE,               4096
.equ OTA_LORA_CHUNK_SIZE,           140
.equ OTA_MAX_MISSING,               60
.equ OTA_MAX_ENVELOPE,              1024
.equ OTA_ESP_IMAGE_MAGIC,           0xE9
.equ OTA_ESP_CHIP_ESP32,            0x0000
.equ OTA_ESP_CHIP_ESP32S3,          0x0009
.equ OTA_ESP_CHIP_ESP32C6,          0x000D
.equ OTA_NRF_CHIP_NRF52840,         0x52840
.equ OTA_NRF_TRAILER_LEN,           64

.equ REQ_TYPE_OTA_BEGIN,            0xF0
.equ REQ_TYPE_OTA_DATA,             0xF1
.equ REQ_TYPE_OTA_STATUS,           0xF2
.equ REQ_TYPE_OTA_COMMIT,           0xF3
.equ REQ_TYPE_OTA_ABORT,            0xF4
.equ REQ_TYPE_OTA_INFO,             0xF5
.equ REQ_TYPE_OTA_MANIFEST,         0xF6

.equ OTA_FLAG_ZLIB,                 (1 << 0)
.equ OTA_FLAG_DELTA,                (1 << 1)
.equ OTA_FLAG_CRC32,                (1 << 2)
.equ OTA_COMMIT_ALLOW_NO_ROLLBACK,  (1 << 0)

.equ OTA_ERR_OK,                    0
.equ OTA_ERR_NO_TARGET,             1
.equ OTA_ERR_TOO_LARGE,             2
.equ OTA_ERR_BAD_PARAMS,            3
.equ OTA_ERR_NO_SESSION,            4
.equ OTA_ERR_FLASH_ERROR,           5
.equ OTA_ERR_INCOMPLETE,            6
.equ OTA_ERR_HASH_MISMATCH,         7
.equ OTA_ERR_BAD_IMAGE,             8
.equ OTA_ERR_BASE_MISMATCH,         9
.equ OTA_ERR_UNSIGNED,              10
.equ OTA_ERR_UNTRUSTED,             11
.equ OTA_ERR_WRONG_TARGET,          12
.equ OTA_ERR_DOWNGRADE,             13
.equ OTA_ERR_BAD_MANIFEST,          14
.equ OTA_ERR_NO_ROLLBACK_SPACE,     18

/* --- In-Place Plan Format (crates/inplace/src/lib.rs) --- */
.equ INPLACE_PAGE,                  4096
.equ INPLACE_VERSION,               1
.equ INPLACE_FIXED_HDR,             60
.equ INPLACE_OP_COPY,               1
.equ INPLACE_OP_LITERAL,            2
.equ INPLACE_REQ_LOG_OFF,           32

/* --- Release Manifest Format (crates/meshcore/src/release.rs) --- */
.equ MCFW_FORMAT,                   1
.equ MCFW_FIXED_LEN,                53
.equ MCFW_VERSION_MAX,              31
.equ MCFW_MAX_SIGNATURES,           8
.equ MCFW_MAX_ROOTS,                4
.equ MCFW_FLAG_DEV,                 0x01

/* --- Network Time Sync & Firmware Pull (crates/meshcore/src/{timesync.rs, fwshare.rs}) --- */
.equ ANON_REQ_TYPE_FW_QUERY,        0x1C
.equ ANON_REQ_TYPE_FW_GET,          0x1D
.equ ANON_REQ_TYPE_TIME,            0x1E
.equ ANON_REQ_TYPE_MCSP,            0x1F
.equ FEAT1_TIME_SERVER,             0x4000
.equ TIME_BEACON_DATA_TYPE,         0xFF01
.equ TIME_CHAN_HASH,                0xE4
.equ TIME_GATEWAY_PREFIX,           6
.equ TIME_NONCE_LEN,                8
.equ TIME_TOKEN_LEN,                85
.equ TIME_BEACON_PAYLOAD_LEN,       91
.equ TIME_BEACON_PLAIN_LEN,         94
.equ TIME_BEACON_MIN_RAW_LEN,       99
.equ TIME_TOKEN_VERSION,            1
.equ TIME_MAX_RTT_MS,               30000
.equ TIME_MIN_STEP_MS,              250
.equ TIME_AHEAD_MS,                 60000
.equ TIME_MAX_CORRECTED_HOPS,       8
.equ TIME_STATUS_READY,             0
.equ TIME_STATUS_UNAVAILABLE,       1
.equ TIME_STATUS_BUSY,              2
.equ TIME_MODE_OFF,                 0
.equ TIME_MODE_LISTEN,              1
.equ TIME_MODE_AUTO,                2
.equ TIME_CLOCK_UNKNOWN,            0
.equ TIME_CLOCK_APPROX,             1
.equ TIME_CLOCK_TRUSTED,            2

/* --- Direct Text Message Flags (txt_type = data[4] >> 2) --- */
.equ MC_TXT_TYPE_PLAIN,             0
.equ MC_TXT_TYPE_CLI_DATA,          1
.equ MC_TXT_TYPE_SIGNED_PLAIN,      2
.equ MC_TXT_TYPE_CLI_COMMAND,       3

/* --- Companion Contact Permission Flags (CompContact.flags) --- */
.equ MC_CONTACT_FLAG_FAV,           0x01
.equ MC_CONTACT_FLAG_TELEM_BASE,    0x02
.equ MC_CONTACT_FLAG_TELEM_LOC,     0x04
.equ MC_CONTACT_FLAG_TELEM_ENV,     0x08
.equ MC_CONTACT_FLAG_REMOTE_CLI,    0x10
.equ MC_CLI_REPLY_DELAY_MS,         600

/* --- Shared OLED/E-Ink UI Ring Buffer & OTA Prompt/Progress Contract --- */
.equ UI_MSG_RING_SLOTS,             4
.equ UI_MSG_SLOT_STRIDE,            228
.equ OTA_UI_IDLE,                   0
.equ OTA_UI_PROMPT,                 1
.equ OTA_UI_RECEIVING,             2
.equ OTA_UI_VERIFYING,             3
.equ OTA_UI_READY,                  4
.equ OTA_UI_ERROR,                  5
.equ OTA_DECISION_NONE,             0
.equ OTA_DECISION_ACCEPT,           1
.equ OTA_DECISION_REJECT,           2
/* One BEGIN started by the node itself (firmware pull, owner's AP upload): no prompt */
.equ OTA_DECISION_LOCAL,            3
/* The owner's consent covers only the image shown in the prompt, for this long */
.equ OTA_CONSENT_MS,                600000

/* --- Companion & Repeater Bug-Fix Limits (0.9.0-dev.23..26) --- */
.equ COMP_ACK_SLOTS,                32
.equ COMP_FLOOD_GUARD_DEDUP,        32
.equ COMP_FLOOD_GUARD_WINDOW_MS,    20000
.equ COMP_SHORT_ROUTE_GUARD_MS,     180000
.equ COMP_MAX_FRAME_SIZE,           176
.equ MC_COMP_FRAME_IN_MAX,          180
.equ RPTR_MAX_TRACE_HOPS,           63
.equ RPTR_MAX_FLOOD_HOPS,           63
.equ RPTR_SEEN_MIN,                 160
.equ RPTR_SEEN_MAX,                 512
.equ RPTR_PASS_MAX_FAILS,           10
.equ RPTR_PASS_LOCKOUT_MS,          600000

/* --- BLE ATT & SMP Opcodes (firmware/ble/src/) --- */
.equ ATT_OP_ERROR_RSP,              0x01
.equ ATT_OP_EXCHANGE_MTU_REQ,       0x02
.equ ATT_OP_EXCHANGE_MTU_RSP,       0x03
.equ ATT_OP_FIND_INFO_REQ,          0x04
.equ ATT_OP_FIND_INFO_RSP,          0x05
.equ ATT_OP_READ_BY_TYPE_REQ,       0x08
.equ ATT_OP_READ_BY_TYPE_RSP,       0x09
.equ ATT_OP_READ_REQ,               0x0A
.equ ATT_OP_READ_RSP,               0x0B
.equ ATT_OP_READ_BY_GROUP_REQ,      0x10
.equ ATT_OP_READ_BY_GROUP_RSP,      0x11
.equ ATT_OP_WRITE_REQ,              0x12
.equ ATT_OP_WRITE_RSP,              0x13
.equ ATT_OP_WRITE_CMD,              0x52
.equ ATT_OP_HANDLE_VALUE_NTF,       0x1B

.equ SMP_OP_PAIRING_REQ,            0x01
.equ SMP_OP_PAIRING_RSP,            0x02
.equ SMP_OP_PAIRING_CONFIRM,        0x03
.equ SMP_OP_PAIRING_RANDOM,         0x04
.equ SMP_OP_PAIRING_FAILED,         0x05
.equ SMP_OP_PUBLIC_KEY,             0x0C
.equ SMP_OP_DHKEY_CHECK,            0x0D
.equ BLE_MAX_BONDS,                 4
/* Passkey value "new random PIN for every pairing, shown on the screen". A fixed PIN
 * leaks bit by bit to anyone who records one successful LESC passkey pairing. */
.equ BLE_PIN_RANDOM,                0xFFFFFFFF
/* Pause after 3 failed pairings: flat for a random PIN (a stranger must not lock the owner
 * out, yet cannot try more than ~3000 PINs a day), growing for a fixed PIN. */
.equ BLE_LOCKOUT_RANDOM_MS,         30000
.equ BLE_LOCKOUT_BASE_MS,           60000
.equ BLE_LOCKOUT_MAX_MS,            3600000

/* --- CayenneLPP Data Types (crates/meshcore/src/lpp.rs) --- */
.equ LPP_DIGITAL_IN,                0x00
.equ LPP_ANALOG_IN,                 0x02
.equ LPP_TEMPERATURE,               0x67
.equ LPP_HUMIDITY,                  0x68
.equ LPP_BAROMETER,                 0x73
.equ LPP_VOLTAGE,                   0x74
.equ LPP_CURRENT,                   0x75
.equ LPP_POWER,                     0x80
.equ LPP_DISTANCE,                  0x82
.equ LPP_GPS,                       0x88

/* --- Crash Reset Codes (firmware/fw-core/src/crash.rs) --- */
.equ CRASH_NONE,                    0
.equ CRASH_HARDFAULT,               1
.equ CRASH_WDT,                     2
.equ CRASH_BROWNOUT,                3
.equ CRASH_STACK_OVF,               4
.equ CRASH_PANIC,                   5
.equ CRASH_OTA_ROLLBACK,            6
.equ CRASH_RADIO_HANG,              7
.equ CRASH_FLASH_ERR,               8

/* --- Power Saving State (arch/<isa>/core/powersave.S) --- */
.equ NODE_FLAG_POWERSAVING,         0x0002  /* bit 1 of NODE_OFF_FLAGS (+218) */
.equ PS_OFF_SLEEP_MS_LO,            0       /* u32 total slept ms low */
.equ PS_OFF_SLEEP_MS_HI,            4       /* u32 total slept ms high */
.equ PS_OFF_WAKE_COUNT,             8       /* u32 completed sleep spans */
.equ PS_OFF_STARTED_MS,             12      /* u32 uptime_ms when stats started */
.equ PS_OFF_AWAKE_UNTIL_MS,         16      /* u32 activity/boot grace deadline */
.equ PS_OFF_LAST_SOF_MS,            20      /* u32 last USB SOF change ms */
.equ PS_OFF_LAST_SOF_NUM,           24      /* u16 last USB FRAM_NUM & 0x7FF */
.equ PS_OFF_BRIDGE_ACTIVE,          26      /* u8  1 = ESP-NOW bridge active */
.equ PS_OFF_PREFS_DIRTY,            27      /* u8  1 = persist toggle to flash */
.equ PS_OFF_SUPPORTED,              28      /* u8  1 = board supports powersaving */
.equ PS_OFF_USB_ACTIVE,             29      /* u8  cached USB host active (0/1) */
.equ PS_OFF_SLEEP_PCT,              30      /* u8  0..100 sleep percentage */
.equ PS_OFF_FLAGS,                  31      /* u8  bit0 = initialized */
.equ PS_STRUCT_SIZE,                32
