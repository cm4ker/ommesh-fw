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
    u8 _pad[2];         /* +42 */
} BleBond;

_Static_assert(sizeof(BleBond) == BLE_BOND_STRIDE, "BleBond size");
_Static_assert(offsetof(BleBond, ltk) == BOND_OFF_LTK, "BOND_OFF_LTK");
_Static_assert(offsetof(BleBond, irk) == BOND_OFF_IRK, "BOND_OFF_IRK");

/* Per-ISA BleHost Struct (bytes 0..23 unified; internal layout matches existing HAL/app/tests) */
#if defined(ARCH_ARM)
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
    u8      device_name[24];    /* +24 */
    u8      local_irk[16];      /* +48 */
    u16     rx_len;             /* +64 */
    u8      write_pending;      /* +66 */
    u8      smp_stage;          /* +67 */
    u8      smp_round;          /* +68 */
    u8      smp_fail_count;     /* +69 */
    u8      smp_bonded_flag;    /* +70 */
    u8      bond_count;         /* +71 */
    u32     lockout_until_ms;   /* +72 */
    u32     prng_state;         /* +76 */
    u8      smp_req[6];         /* +80 */
    u8      smp_rsp[6];         /* +86 */
    u8      smp_priv[32];       /* +92 */
    u8      smp_pub[64];        /* +124 */
    u8      smp_peer_x[32];     /* +188 */
    u8      smp_dhkey[32];      /* +220 */
    u8      smp_confirm[16];    /* +252 */
    u8      smp_peer_nonce[16]; /* +268 */
    u8      smp_nonce[16];      /* +284 */
    u8      smp_ltk[16];        /* +300 */
    u8      smp_mackey[16];     /* +316 */
    u8      smp_peer_irk[16];   /* +332 */
    u8      smp_peer_id_kind;   /* +348 */
    u8      smp_peer_id_addr[6];/* +349 */
    u8      smp_last_bond_idx;  /* +355 */
    BleBond bonds[BLE_MAX_BONDS];/* +356 (176B) */
    u8      rx_buf[180];        /* +532 */
    u8      _reserved[56];      /* +712 -> 768 */
} BleHost;
_Static_assert(sizeof(BleHost) == 768u, "ARM BleHost size");
_Static_assert(offsetof(BleHost, rx_len)           == 64u,  "ARM BLE_OFF_RX_LEN");
_Static_assert(offsetof(BleHost, smp_fail_count)   == 69u,  "ARM BLE_OFF_SMP_FAIL_COUNT");
_Static_assert(offsetof(BleHost, bond_count)       == 71u,  "ARM BLE_OFF_BOND_COUNT");
_Static_assert(offsetof(BleHost, lockout_until_ms) == 72u,  "ARM BLE_OFF_LOCKOUT_UNTIL_MS");
_Static_assert(offsetof(BleHost, smp_ltk)          == 300u, "ARM BLE_OFF_SMP_LTK");
_Static_assert(offsetof(BleHost, bonds)            == 356u, "ARM BLE_OFF_BONDS");
_Static_assert(offsetof(BleHost, rx_buf)           == 532u, "ARM BLE_OFF_RX_BUF");

#elif defined(ARCH_RV32)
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
    u8      device_name[24];    /* +24 */
    u8      name_len;           /* +48 */
    u8      smp_stage;          /* +49 */
    u8      smp_round;          /* +50 */
    u8      smp_flags;          /* +51 */
    u32     smp_fail_count;     /* +52 */
    u32     lockout_until_ms;   /* +56 */
    u32     prng_state;         /* +60 */
    u32     prng_hi;            /* +64 */
    u8      smp_req[6];         /* +68 */
    u8      smp_rsp[6];         /* +74 */
    u8      smp_priv[32];       /* +80 */
    u8      smp_pub[64];        /* +112 */
    u8      smp_peer_x[32];     /* +176 */
    u8      smp_dhkey[32];      /* +208 */
    u8      smp_confirm[16];    /* +240 */
    u8      smp_peer_nonce[16]; /* +256 */
    u8      smp_nonce[16];      /* +272 */
    u8      smp_ltk[16];        /* +288 */
    u8      smp_mackey[16];     /* +304 */
    u8      smp_peer_irk[16];   /* +320 */
    u32     rx_len;             /* +336 */
    u8      rx_buf[180];        /* +340 */
    u32     bond_count;         /* +520 */
    BleBond bonds[BLE_MAX_BONDS];/* +524 (176B) */
    u8      local_irk[16];      /* +700 */
    u8      _pad[4];            /* +716 -> 720 */
} BleHost;
_Static_assert(sizeof(BleHost) == 720u, "RV32 BleHost size");
_Static_assert(offsetof(BleHost, smp_fail_count)   == 52u,  "RV32 BLE_OFF_FAIL_COUNT");
_Static_assert(offsetof(BleHost, lockout_until_ms) == 56u,  "RV32 BLE_OFF_LOCKOUT_UNTIL");
_Static_assert(offsetof(BleHost, smp_ltk)          == 288u, "RV32 BLE_OFF_SESSION_LTK");
_Static_assert(offsetof(BleHost, rx_len)           == 336u, "RV32 BLE_OFF_RX_LEN");
_Static_assert(offsetof(BleHost, rx_buf)           == 340u, "RV32 BLE_OFF_RX_BUF");
_Static_assert(offsetof(BleHost, bond_count)       == 520u, "RV32 BLE_OFF_BOND_COUNT");
_Static_assert(offsetof(BleHost, bonds)            == 524u, "RV32 BLE_OFF_BONDS");

#else /* ARCH_XTENSA */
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
    u8      smp_stage;          /* +28 */
    u8      smp_round;          /* +29 */
    u8      bond_count;         /* +30 */
    u8      name_len;           /* +31 */
    u32     smp_fail_count;     /* +32 */
    u32     lockout_until_ms;   /* +36 */
    u8      smp_req[6];         /* +40 */
    u8      smp_rsp[6];         /* +46 */
    u8      device_name[24];    /* +52 */
    u8      smp_pub_x[32];      /* +76 */
    u8      smp_peer_x[32];     /* +108 */
    u8      smp_dhkey[32];      /* +140 */
    u8      smp_confirm[16];    /* +172 */
    u8      smp_nonce[16];      /* +188 */
    u8      smp_peer_nonce[16]; /* +204 */
    u8      smp_ltk[16];        /* +220 */
    u8      smp_peer_irk[16];   /* +236 */
    u32     rx_len;             /* +252 */
    u8      rx_buf[180];        /* +256 */
    BleBond bonds[BLE_MAX_BONDS];/* +436 (176B) */
    u32     prepared_len;       /* +612, bytes staged in rx_buf for ATT Execute */
    u8      _tail[24];          /* +616 -> 640 */
} BleHost;
_Static_assert(sizeof(BleHost) == 640u, "Xtensa BleHost size");
_Static_assert(offsetof(BleHost, prepared_len) == 612u, "Xtensa prepared write length");
_Static_assert(sizeof(((BleHost *)0)->rx_buf) >= COMP_MAX_FRAME_SIZE, "NUS RX frame capacity");
_Static_assert(offsetof(BleHost, bond_count)       == 30u,  "Xtensa BLE_OFF_BOND_COUNT");
_Static_assert(offsetof(BleHost, smp_fail_count)   == 32u,  "Xtensa BLE_OFF_FAIL_COUNT");
_Static_assert(offsetof(BleHost, lockout_until_ms) == 36u,  "Xtensa BLE_OFF_LOCKOUT_UNTIL");
_Static_assert(offsetof(BleHost, smp_ltk)          == 220u, "Xtensa BLE_OFF_LTK");
_Static_assert(offsetof(BleHost, rx_len)           == 252u, "Xtensa BLE_OFF_RX_LEN");
_Static_assert(offsetof(BleHost, rx_buf)           == 256u, "Xtensa BLE_OFF_RX_BUF");
_Static_assert(offsetof(BleHost, bonds)            == 436u, "Xtensa BLE_OFF_BONDS");
#endif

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
u32  mc_ble_add_bond(BleHost *h, u8 addr_type, const u8 *addr6_air, const u8 *ltk16, const u8 *irk16);
void mc_ble_bond_store(BleHost *h, u8 kind, const u8 *addr6_air, const u8 *ltk16, const u8 *irk16);
void mc_ble_set_peer_addr(BleHost *h, u8 kind, const u8 *addr6_air);
i32  mc_ble_find_bond(const BleHost *h, u8 addr_type, const u8 *addr6_air);
#if defined(ARCH_RV32)
i32  mc_ble_match_rpa(const BleHost *h, u8 peer_type, const u8 *addr6_air);
#else
i32  mc_ble_match_rpa(const BleHost *h, const u8 *addr6_air);
#endif

/* Internal shared helpers (src/ble/att.c -> src/ble/smp.c) */
u32  ble_ct_memeq(const u8 *a, const u8 *b, u32 len);
void ble_flip_copy(u8 *dst, const u8 *src, u32 len);
void ble_prng_bytes(BleHost *h, u8 *dst, u32 len);

#endif /* MC_BLE_H */
