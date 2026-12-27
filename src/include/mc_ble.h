/* ============================================================================
 * MeshCore Shared Freestanding C — BLE LESC Crypto, ATT/GATT & SMP Host ABI
 * Note: Constant-time NIST P-256 (mc_p256_pubkey / mc_p256_ecdh) stays in ASM
 *       under arch/<isa>/ble/p256.S.
 * ============================================================================ */
#ifndef MC_BLE_H
#define MC_BLE_H

#include "mc_types.h"
#include "mc_consts.h"

/* External ASM crypto primitives (arch/<isa>/crypto/aes128.S + ble/p256.S) */
extern void mc_aes128_expand_key(const u8 *key16, u8 *rk176);
extern void mc_aes128_encrypt_block(const u8 *rk176, u8 *block16);
extern u32  mc_p256_pubkey(const u8 *priv32_be, u8 *pub64_be);
extern u32  mc_p256_ecdh(const u8 *priv32_be, const u8 *peer_pub64_be, u8 *dhkey32_be);

/* Canonical 44-byte Bond Slot (identical across ARM, RV32, Xtensa) */
typedef struct __attribute__((packed)) {
    u8 valid;           /* +0 */
    u8 addr_type;       /* +1: 0=public, 1=random */
    u8 addr[6];         /* +2: identity addr (air LE) */
    u8 ltk[16];         /* +8: LTK (air LE) */
    u8 irk[16];         /* +24: IRK (air LE) */
    u8 authenticated;   /* +40 */
    u8 bonded;          /* +41 */
    u8 notify;          /* +42: S3 NUS CCCD, RAM only, follows bond through LRU */
    u8 _pad;            /* +43 */
} BleBond;

_Static_assert(sizeof(BleBond) == BLE_BOND_STRIDE, "BleBond size");
_Static_assert(offsetof(BleBond, ltk) == BOND_OFF_LTK, "BOND_OFF_LTK");
_Static_assert(offsetof(BleBond, irk) == BOND_OFF_IRK, "BOND_OFF_IRK");

/* Canonical 728-byte BleHost Struct (identical across ARM, RV32, Xtensa) */
typedef struct {
    u8      local_addr[6];      /* +0 */
    u8      local_addr_type;    /* +6 */
    u8      peer_addr_type;     /* +7 */
    u8      peer_addr[6];       /* +8 */
    u16     mtu;                /* +14 */
    u16     cccd;               /* +16 */
    u8      authenticated;      /* +18 */
    u8      keyed;              /* +19 */
    u32     passkey;            /* +20 */
    u32     prng_state;         /* +24 */
    u32     prng_hi;            /* +28 */
    u8      smp_stage;          /* +32 */
    u8      smp_round;          /* +33 */
    u8      bond_count;         /* +34 */
    u8      name_len;           /* +35 */
    u8      smp_flags;          /* +36 */
    u8      smp_last_bond_idx;  /* +37 */
    u8      smp_peer_id_kind;   /* +38 */
    u8      write_pending;      /* +39 */
    u32     smp_fail_count;     /* +40 */
    u32     lockout_until_ms;   /* +44 */
    u8      device_name[24];    /* +48 */
    u8      smp_req[6];         /* +72 */
    u8      smp_rsp[6];         /* +78 */
    u8      smp_peer_id_addr[6];/* +84 */
    u8      ltk_fresh;          /* +90: smp_ltk was agreed on this very link */
    u8      notify_bond;        /* +91: byte offset of notify in bonds[], 0 if unbound */
    u8      smp_priv[32];       /* +92 */
    u8      smp_pub[64];        /* +124 (X-coord at +124..+155) */
    u8      smp_peer_x[32];     /* +188 */
    u8      smp_dhkey[32];      /* +220 */
    u8      smp_confirm[16];    /* +252 */
    u8      smp_nonce[16];      /* +268 */
    u8      smp_peer_nonce[16]; /* +284 */
    u8      smp_ltk[16];        /* +300 */
    u8      smp_mackey[16];     /* +316 */
    u8      smp_peer_irk[16];   /* +332 */
    u8      local_irk[16];      /* +348 */
    u32     rx_len;             /* +364 */
    u32     prepared_len;       /* +368 */
    u8      rx_buf[180];        /* +372 */
    BleBond bonds[BLE_MAX_BONDS];/* +552 (176B) -> 728 */
} BleHost;

_Static_assert(sizeof(BleHost) == BLE_HOST_SIZE,                     "BleHost size");
_Static_assert(offsetof(BleBond, notify) == 42 && offsetof(BleHost, notify_bond) == 91 &&
               offsetof(BleHost, smp_last_bond_idx) == 37 && sizeof(((BleHost *)0)->bonds) <= 256,
               "S3 CCCD offsets");
_Static_assert(offsetof(BleHost, cccd) == 16 && offsetof(BleHost, authenticated) == 18 &&
               offsetof(BleHost, keyed) == 19, "S3 link reset word");
_Static_assert(sizeof(((BleHost *)0)->rx_buf) >= MC_COMP_FRAME_IN_MAX, "NUS RX frame capacity");
_Static_assert(offsetof(BleHost, prng_state)       == BLE_HOST_OFF_PRNG,       "BLE_HOST_OFF_PRNG");
_Static_assert(offsetof(BleHost, smp_stage)        == BLE_HOST_OFF_SMP_STAGE,  "BLE_HOST_OFF_SMP_STAGE");
_Static_assert(offsetof(BleHost, smp_round)        == BLE_HOST_OFF_SMP_ROUND,  "BLE_HOST_OFF_SMP_ROUND");
_Static_assert(offsetof(BleHost, bond_count)       == BLE_HOST_OFF_BOND_COUNT, "BLE_HOST_OFF_BOND_COUNT");
_Static_assert(offsetof(BleHost, name_len)         == BLE_HOST_OFF_NAME_LEN,   "BLE_HOST_OFF_NAME_LEN");
_Static_assert(offsetof(BleHost, smp_fail_count)   == BLE_HOST_OFF_FAIL_COUNT, "BLE_HOST_OFF_FAIL_COUNT");
_Static_assert(offsetof(BleHost, ltk_fresh)        == BLE_OFF_LTK_FRESH,       "BLE_OFF_LTK_FRESH");
_Static_assert(offsetof(BleHost, lockout_until_ms) == BLE_HOST_OFF_LOCKOUT,    "BLE_HOST_OFF_LOCKOUT");
_Static_assert(offsetof(BleHost, device_name)      == BLE_HOST_OFF_NAME,       "BLE_HOST_OFF_NAME");
_Static_assert(offsetof(BleHost, smp_req)          == BLE_HOST_OFF_SMP_REQ,    "BLE_HOST_OFF_SMP_REQ");
_Static_assert(offsetof(BleHost, smp_rsp)          == BLE_HOST_OFF_SMP_RSP,    "BLE_HOST_OFF_SMP_RSP");
_Static_assert(offsetof(BleHost, smp_ltk)          == BLE_HOST_OFF_LTK,        "BLE_HOST_OFF_LTK");
_Static_assert(offsetof(BleHost, local_irk)        == BLE_HOST_OFF_LOCAL_IRK,  "BLE_HOST_OFF_LOCAL_IRK");
_Static_assert(offsetof(BleHost, rx_len)           == BLE_HOST_OFF_RX_LEN,     "BLE_HOST_OFF_RX_LEN");
_Static_assert(offsetof(BleHost, prepared_len)     == BLE_HOST_OFF_PREP_LEN,   "BLE_HOST_OFF_PREP_LEN");
_Static_assert(offsetof(BleHost, rx_buf)           == BLE_HOST_OFF_RX_BUF,     "BLE_HOST_OFF_RX_BUF");
_Static_assert(offsetof(BleHost, bonds)            == BLE_HOST_OFF_BONDS,      "BLE_HOST_OFF_BONDS");

/* BLE Security Manager Crypto Toolbox (src/ble/ble_crypto.c) */
void mc_ble_cmac(const u8 *key16, const u8 *msg, u32 msg_len, u8 *mac16);
void mc_ble_f4(const u8 *u32_p, const u8 *v32_p, const u8 *x16, u8 z, u8 *out16);
void mc_ble_f5(const u8 *w32, const u8 *n1_16, const u8 *n2_16,
               const u8 *a1_7, const u8 *a2_7, u8 *mackey16, u8 *ltk16);
void mc_ble_f6(const u8 *w16, const u8 *n1_16, const u8 *n2_16,
               const u8 *r16, const u8 *iocap3, const u8 *a1_7,
               const u8 *a2_7, u8 *out16);
u32  mc_ble_g2(const u8 *u32_p, const u8 *v32_p, const u8 *x16, const u8 *y16);
void mc_ble_ah(const u8 *irk16, const u8 *prand3, u8 *hash3);
u32  mc_ble_rpa_resolves(const u8 *irk16_air, const u8 *addr6_air);

/* BLE ATT/GATT Server & Host Init (src/ble/att.c) */
void mc_ble_init(BleHost *h, const u8 *addr6, u32 passkey);
u32  mc_ble_handle_att(BleHost *h, const u8 *req, u32 req_len, u8 *rsp, u32 rsp_cap);
u32  mc_ble_build_notify(const BleHost *h, const u8 *data, u32 len, u8 *out, u32 out_cap);

/* BLE SMP LESC Pairing & Bond Management (src/ble/smp.c) */
u32  mc_ble_handle_smp(BleHost *h, u32 now_ms, const u8 *req, u32 req_len, u8 *rsp, u32 rsp_cap);
/* For test tunnels without a link layer: nobody else reports the start of encryption */
static inline u32 mc_ble_handle_smp_no_ll(BleHost *h, u32 now_ms, const u8 *req, u32 req_len,
                                          u8 *rsp, u32 rsp_cap) {
    u32 n = mc_ble_handle_smp(h, now_ms, req, req_len, rsp, rsp_cap);
    if (n != 0u && h->ltk_fresh != 0u) h->authenticated = 1u;
    return n;
}
u32  mc_ble_add_bond(BleHost *h, u8 addr_type, const u8 *addr6_air, const u8 *ltk16, const u8 *irk16);
void mc_ble_bond_store(BleHost *h, u8 kind, const u8 *addr6_air, const u8 *ltk16, const u8 *irk16);
void mc_ble_set_peer_addr(BleHost *h, u8 kind, const u8 *addr6_air);
i32  mc_ble_find_bond(const BleHost *h, u8 addr_type, const u8 *addr6_air);
i32  mc_ble_match_rpa(const BleHost *h, const u8 *addr6_air);

/* Internal shared helpers (src/ble/att.c -> src/ble/smp.c) */
u32  ble_ct_memeq(const u8 *a, const u8 *b, u32 len);
void ble_flip_copy(u8 *dst, const u8 *src, u32 len);
void ble_prng_bytes(BleHost *h, u8 *dst, u32 len);

#endif /* MC_BLE_H */
