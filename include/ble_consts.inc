/* ============================================================================
 * Shared BLE ATT / SMP / LESC Constants & Canonical BLE_HOST Header Layout
 * Shared across ARM Thumb-2, RISC-V RV32IMAC, and Xtensa LX7.
 * ============================================================================ */

/* --- Canonical BLE_HOST Public Header (bytes 0..23, identical on all 3 ISAs) --- */
.equ BLE_OFF_LOCAL_ADDR,     0      /* u8[6]  static random addr (air LE) */
.equ BLE_OFF_LOCAL_TYPE,     6      /* u8     1 = static random */
.equ BLE_OFF_LOCAL_ADDR_TYPE, 6     /* alias */
.equ BLE_OFF_PEER_TYPE,      7      /* u8     0 = public, 1 = random */
.equ BLE_OFF_PEER_ADDR_TYPE, 7      /* alias */
.equ BLE_OFF_PEER_ADDR,      8      /* u8[6]  peer addr (air LE) */
.equ BLE_OFF_MTU,            14     /* u16    default 23, max 251 */
.equ BLE_OFF_CCCD,           16     /* u16    TX CCCD (bit0 = notify) */
.equ BLE_OFF_AUTH,           18     /* u8     1 = authenticated MITM link */
.equ BLE_OFF_AUTHENTICATED,  18     /* alias */
.equ BLE_OFF_KEYED,          19     /* u8     1 = bonded peer, unencrypted */
.equ BLE_OFF_PASSKEY,        20     /* u32    0..999999 */

/* --- Canonical BLE_HOST Internal Layout (728 bytes, identical on all 3 ISAs) --- */
.equ BLE_HOST_OFF_PRNG,        24   /* u32    prng_state */
.equ BLE_HOST_OFF_PRNG_HI,     28   /* u32    prng_hi */
.equ BLE_HOST_OFF_SMP_STAGE,   32   /* u8     smp_stage */
.equ BLE_HOST_OFF_SMP_ROUND,   33   /* u8     smp_round */
.equ BLE_HOST_OFF_BOND_COUNT,  34   /* u8     bond_count */
.equ BLE_HOST_OFF_NAME_LEN,    35   /* u8     name_len */
.equ BLE_HOST_OFF_SMP_FLAGS,   36   /* u8     smp_flags */
.equ BLE_HOST_OFF_FAIL_COUNT,  40   /* u32    smp_fail_count */
.equ BLE_OFF_LTK_FRESH,        90   /* u8     1 = smp_ltk is from a pairing on this link */
.equ BLE_HOST_OFF_LOCKOUT,     44   /* u32    lockout_until_ms */
.equ BLE_HOST_OFF_NAME,        48   /* u8[24] device_name */
.equ BLE_HOST_OFF_SMP_REQ,     72   /* u8[6]  smp_req */
.equ BLE_HOST_OFF_SMP_RSP,     78   /* u8[6]  smp_rsp */
.equ BLE_HOST_OFF_LTK,         300  /* u8[16] smp_ltk */
.equ BLE_HOST_OFF_LOCAL_IRK,   348  /* u8[16] local_irk */
.equ BLE_HOST_OFF_RX_LEN,      364  /* u32    rx_len */
.equ BLE_HOST_OFF_PREP_LEN,    368  /* u32    prepared_len */
.equ BLE_HOST_OFF_RX_BUF,      372  /* u8[180] rx_buf */
.equ BLE_HOST_OFF_BONDS,       552  /* BleBond[4] (176 B) */
.equ BLE_HOST_SIZE,            728

/* --- Bond Slot Layout (44 bytes, identical across all 3 ISAs) --- */
.equ BLE_BOND_STRIDE,        44
.equ BOND_SLOT_STRIDE,       44
.equ BOND_OFF_VALID,         0      /* u8     1=valid */
.equ BOND_OFF_ADDR_TYPE,     1      /* u8     0=public, 1=random */
.equ BOND_OFF_ADDR,          2      /* u8[6]  identity addr (air LE) */
.equ BOND_OFF_LTK,           8      /* u8[16] LTK (air LE) */
.equ BOND_OFF_IRK,           24     /* u8[16] IRK (air LE) */
.equ BOND_OFF_AUTH,          40     /* u8     1=authenticated */
.equ BOND_OFF_AUTHENTICATED, 40     /* alias */
.equ BOND_OFF_BONDED,        41     /* u8     1=bonded */

/* --- ATT Constants & Error Codes --- */
.equ ATT_MTU_DEFAULT,        23
.equ ATT_MTU_MAX,            251
.equ ATT_OP_FIND_BY_TYPE_REQ, 0x06
.equ ATT_OP_FIND_BY_TYPE_RSP, 0x07
.equ ATT_OP_READ_BLOB_REQ,   0x0C
.equ ATT_OP_READ_BLOB_RSP,   0x0D
.equ ATT_ERR_INVALID_HANDLE, 0x01
.equ ATT_ERR_READ_NOT_PERM,  0x02
.equ ATT_ERR_WRITE_NOT_PERM, 0x03
.equ ATT_ERR_INVALID_PDU,    0x04
.equ ATT_ERR_INSUFF_AUTH,    0x05
.equ ATT_ERR_REQ_NOT_SUPP,   0x06
.equ ATT_ERR_INVALID_OFFSET, 0x07
.equ ATT_ERR_ATTR_NOT_FOUND, 0x0A
.equ ATT_ERR_INVALID_LEN,    0x0D
.equ ATT_ERR_INSUFF_ENC,     0x0F
.equ ATT_ERR_UNSUPP_GROUP,   0x10

/* --- SMP Constants, Opcodes & Error Codes --- */
.equ SMP_OP_ID_INFO,         0x08
.equ SMP_OP_ID_ADDR,         0x09
.equ SMP_OP_KEYPRESS,        0x0E
.equ SMP_ERR_OOB_UNAVAIL,    0x02
.equ SMP_ERR_AUTH_REQ,       0x03
.equ SMP_ERR_CONFIRM_FAIL,   0x04
.equ SMP_ERR_ENC_KEY_SIZE,   0x06
.equ SMP_ERR_CMD_NOT_SUPP,   0x07
.equ SMP_ERR_UNSPECIFIED,    0x08
.equ SMP_ERR_REPEATED_ATTEMPTS, 0x09
.equ SMP_ERR_INVALID_PARAMS, 0x0A
.equ SMP_STAGE_IDLE,         0
.equ SMP_STAGE_PUBKEY,       1
.equ SMP_STAGE_PUBLIC_KEY,   1
.equ SMP_STAGE_CONFIRM,      2
.equ SMP_STAGE_RANDOM,       3
