/* ============================================================================
 * MeshCore Shared Freestanding C — WPA3-Personal SAE (Group 19, NIST P-256)
 * IEEE 802.11-2020: Hunting-and-Pecking (status 0) + Hash-to-Element H2E
 * (SSWU, status 126) + Anti-Clogging Token + Commit/Confirm -> PMK & PMKID.
 * Portable across ARM Thumb-2, RV32IMAC & Xtensa LX7 (zero muluh/quou/remu).
 * ============================================================================ */
#include "mc_net.h"
#include "mc_hal.h"

extern void hal_wdt_feed(void)   __attribute__((weak));
extern void hal_ble_poll(u32 ms) __attribute__((weak));
extern u32  hal_millis(void)     __attribute__((weak));

static void sae_yield(void) {
    void (*wdt)(void) = (void (*)(void))mc_weak_ptr((void *)hal_wdt_feed);
    if (wdt) wdt();
    void (*bp)(u32) = (void (*)(u32))mc_weak_ptr((void *)hal_ble_poll);
    if (bp) {
        u32 (*ms)(void) = (u32 (*)(void))mc_weak_ptr((void *)hal_millis);
        bp(ms ? ms() : 0u);
    }
}

/* ============================================================================
 * NIST P-256 Field & Scalar Arithmetic (8 x u32 LE limbs, Xtensa-safe 16b mul)
 * ============================================================================ */
typedef struct { u32 w[8]; } Fe256;
typedef struct { Fe256 x, y, z; u32 inf; } JacPt;

static const Fe256 k_p256_p = {{
    0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000001u, 0xFFFFFFFFu
}};
static const Fe256 k_p256_b = {{
    0x27D2604Bu, 0x3BCE3C3Eu, 0xCC53B0F6u, 0x651D06B0u,
    0x769886BCu, 0xB3EBBD55u, 0xAA3A93E7u, 0x5AC635D8u
}};
static const Fe256 k_p256_n = {{
    0xFC632551u, 0xF3B9CAC2u, 0xA7179E84u, 0xBCE6FAADu,
    0xFFFFFFFFu, 0xFFFFFFFFu, 0x00000000u, 0xFFFFFFFFu
}};
static const Fe256 k_p256_z = {{ /* -10 mod p (RFC 9380 / IEEE 802.11 H2E) */
    0xFFFFFFF5u, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000001u, 0xFFFFFFFFu
}};
static const Fe256 k_p256_sqrt_exp = {{ /* (p + 1) / 4 */
    0x00000000u, 0x00000000u, 0x40000000u, 0x00000000u,
    0x00000000u, 0x40000000u, 0xC0000000u, 0x3FFFFFFFu
}};
static const Fe256 k_p256_inv_exp = {{ /* p - 2 */
    0xFFFFFFFDu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000001u, 0xFFFFFFFFu
}};

/* Xtensa-safe 32x32->64 multiply using 16-bit limbs (never emits muluh) */
static u64 sae_mul32(u32 a, u32 b) {
    u32 a0 = a & 0xFFFFu, a1 = a >> 16;
    u32 b0 = b & 0xFFFFu, b1 = b >> 16;
    u32 p0 = a0 * b0;
    u32 p1 = a0 * b1;
    u32 p2 = a1 * b0;
    u32 p3 = a1 * b1;
    u32 mid = (p0 >> 16) + (p1 & 0xFFFFu) + (p2 & 0xFFFFu);
    u32 lo = (p0 & 0xFFFFu) | (mid << 16);
    u32 hi = p3 + (p1 >> 16) + (p2 >> 16) + (mid >> 16);
    return ((u64)hi << 32) | (u64)lo;
}

static void fe_from_be(const u8 b32[32], Fe256 *r) {
    for (u32 i = 0u; i < 8u; i++) r->w[7u - i] = mc_rd_be32(b32 + i * 4u);
}

static void fe_to_be(const Fe256 *a, u8 out32[32]) {
    for (u32 i = 0u; i < 8u; i++) mc_wr_be32(out32 + i * 4u, a->w[7u - i]);
}

static u32 fe_is_zero(const Fe256 *a) {
    u32 x = 0u;
    for (u32 i = 0u; i < 8u; i++) x |= a->w[i];
    return x == 0u;
}

static i32 fe_cmp(const Fe256 *a, const Fe256 *b) {
    for (i32 i = 7; i >= 0; i--) {
        if (a->w[i] != b->w[i]) return (a->w[i] > b->w[i]) ? 1 : -1;
    }
    return 0;
}

static u32 fe_add_raw(const Fe256 *a, const Fe256 *b, Fe256 *r) {
    u64 c = 0u;
    for (u32 i = 0u; i < 8u; i++) {
        c += (u64)a->w[i] + (u64)b->w[i];
        r->w[i] = (u32)c;
        c >>= 32;
    }
    return (u32)c;
}

static u32 fe_sub_raw(const Fe256 *a, const Fe256 *b, Fe256 *r) {
    i64 br = 0;
    for (u32 i = 0u; i < 8u; i++) {
        i64 d = (i64)a->w[i] - (i64)b->w[i] - br;
        r->w[i] = (u32)d;
        br = (d < 0) ? 1 : 0;
    }
    return (u32)br;
}

static void fe_add(const Fe256 *a, const Fe256 *b, Fe256 *r) {
    u32 c = fe_add_raw(a, b, r);
    if (c || fe_cmp(r, &k_p256_p) >= 0) (void)fe_sub_raw(r, &k_p256_p, r);
}

static void fe_sub(const Fe256 *a, const Fe256 *b, Fe256 *r) {
    if (fe_sub_raw(a, b, r)) (void)fe_add_raw(r, &k_p256_p, r);
}

static void fe_neg(const Fe256 *a, Fe256 *r) {
    if (fe_is_zero(a)) { *r = *a; return; }
    (void)fe_sub_raw(&k_p256_p, a, r);
}

/* FIPS 186-4 D.2.3 NIST P-256 512-bit -> 256-bit fast Solinas reduction */
static void fe_reduce512(const u32 c[16], Fe256 *r) {
    i64 acc[8];
    acc[0] = (i64)c[0] + (i64)c[8]  + (i64)c[9]  - (i64)c[11] - (i64)c[12] - (i64)c[13] - (i64)c[14];
    acc[1] = (i64)c[1] + (i64)c[9]  + (i64)c[10] - (i64)c[12] - (i64)c[13] - (i64)c[14] - (i64)c[15];
    acc[2] = (i64)c[2] + (i64)c[10] + (i64)c[11] - (i64)c[13] - (i64)c[14] - (i64)c[15];
    acc[3] = (i64)c[3] + 2*(i64)c[11] + 2*(i64)c[12] + (i64)c[13] - (i64)c[8]  - (i64)c[9]  - (i64)c[15];
    acc[4] = (i64)c[4] + 2*(i64)c[12] + 2*(i64)c[13] + (i64)c[14] - (i64)c[9]  - (i64)c[10];
    acc[5] = (i64)c[5] + 2*(i64)c[13] + 2*(i64)c[14] + (i64)c[15] - (i64)c[10] - (i64)c[11];
    acc[6] = (i64)c[6] + 2*(i64)c[14] + 2*(i64)c[15] + (i64)c[14] + (i64)c[13] - (i64)c[8]  - (i64)c[9];
    acc[7] = (i64)c[7] + 2*(i64)c[15] + (i64)c[15] + (i64)c[8]  - (i64)c[10] - (i64)c[11] - (i64)c[12] - (i64)c[13];

    i64 carry = 0;
    for (u32 i = 0u; i < 8u; i++) {
        i64 v = acc[i] + carry;
        r->w[i] = (u32)v;
        carry = v >> 32;
    }
    while (carry > 0) {
        u32 b = fe_sub_raw(r, &k_p256_p, r);
        carry -= (i64)b;
    }
    while (carry < 0) {
        u32 ca = fe_add_raw(r, &k_p256_p, r);
        carry += (i64)ca;
    }
    while (fe_cmp(r, &k_p256_p) >= 0) (void)fe_sub_raw(r, &k_p256_p, r);
}

static void fe_mul(const Fe256 *a, const Fe256 *b, Fe256 *r) {
    u32 prod[16];
    memset(prod, 0, sizeof(prod));
    for (u32 i = 0u; i < 8u; i++) {
        u64 c = 0u;
        for (u32 j = 0u; j < 8u; j++) {
            u64 cur = sae_mul32(a->w[i], b->w[j]) + (u64)prod[i + j] + c;
            prod[i + j] = (u32)cur;
            c = cur >> 32;
        }
        prod[i + 8u] = (u32)c;
    }
    fe_reduce512(prod, r);
}

static void fe_sqr(const Fe256 *a, Fe256 *r) { fe_mul(a, a, r); }

static void fe_pow(const Fe256 *base, const Fe256 *exp, Fe256 *r) {
    Fe256 acc, b;
    memset(&acc, 0, sizeof(acc));
    acc.w[0] = 1u;
    b = *base;
    for (u32 i = 0u; i < 256u; i++) {
        if ((i & 31u) == 0u) sae_yield();
        if ((exp->w[i >> 5] >> (i & 31u)) & 1u) fe_mul(&acc, &b, &acc);
        fe_sqr(&b, &b);
    }
    *r = acc;
}

static void fe_inv(const Fe256 *a, Fe256 *r)  { fe_pow(a, &k_p256_inv_exp, r); }
static void fe_sqrt(const Fe256 *a, Fe256 *r) { fe_pow(a, &k_p256_sqrt_exp, r); }

static void fe_rhs(const Fe256 *x, Fe256 *out) {
    Fe256 x2, x3, three_x;
    fe_sqr(x, &x2);
    fe_mul(&x2, x, &x3);
    fe_add(x, x, &three_x);
    fe_add(&three_x, x, &three_x);
    fe_sub(&x3, &three_x, out);
    fe_add(out, &k_p256_b, out);
}

/* ============================================================================
 * NIST P-256 Jacobian Point Arithmetic (a = -3)
 * ============================================================================ */
static void ec_double(const JacPt *p, JacPt *r) {
    if (p->inf || fe_is_zero(&p->y)) { r->inf = 1u; return; }
    Fe256 delta, gamma, beta, alpha, t1, t2;
    fe_sqr(&p->z, &delta);
    fe_sqr(&p->y, &gamma);
    fe_mul(&p->x, &gamma, &beta);
    fe_sub(&p->x, &delta, &t1);
    fe_add(&p->x, &delta, &t2);
    fe_mul(&t1, &t2, &alpha);
    fe_add(&alpha, &alpha, &t1);
    fe_add(&alpha, &t1, &alpha); /* 3*(X-Z^2)*(X+Z^2) */

    Fe256 x3, y3, z3;
    fe_sqr(&alpha, &x3);
    fe_add(&beta, &beta, &t1); /* 2*beta */
    fe_add(&t1, &t1, &t1);     /* 4*beta */
    fe_add(&t1, &t1, &t2);     /* 8*beta */
    fe_sub(&x3, &t2, &x3);     /* X3 = alpha^2 - 8*beta */

    fe_add(&p->y, &p->z, &z3);
    fe_sqr(&z3, &z3);
    fe_sub(&z3, &gamma, &z3);
    fe_sub(&z3, &delta, &z3);  /* Z3 = (Y+Z)^2 - Y^2 - Z^2 */

    fe_sub(&t1, &x3, &y3);     /* 4*beta - X3 */
    fe_mul(&alpha, &y3, &y3);
    fe_sqr(&gamma, &t2);       /* gamma^2 */
    fe_add(&t2, &t2, &t2);
    fe_add(&t2, &t2, &t2);
    fe_add(&t2, &t2, &t2);     /* 8*gamma^2 */
    fe_sub(&y3, &t2, &y3);     /* Y3 = alpha*(4*beta - X3) - 8*gamma^2 */

    r->x = x3; r->y = y3; r->z = z3; r->inf = 0u;
}

static void ec_add(const JacPt *p, const JacPt *q, JacPt *r) {
    if (p->inf) { *r = *q; return; }
    if (q->inf) { *r = *p; return; }
    Fe256 z1z1, z2z2, u1, u2, s1, s2, h, hh, hhh, rr, v, x3, y3, z3;
    fe_sqr(&p->z, &z1z1);
    fe_sqr(&q->z, &z2z2);
    fe_mul(&p->x, &z2z2, &u1);
    fe_mul(&q->x, &z1z1, &u2);
    fe_mul(&p->y, &q->z, &s1); fe_mul(&s1, &z2z2, &s1);
    fe_mul(&q->y, &p->z, &s2); fe_mul(&s2, &z1z1, &s2);

    if (fe_cmp(&u1, &u2) == 0) {
        if (fe_cmp(&s1, &s2) == 0) { ec_double(p, r); return; }
        r->inf = 1u;
        return;
    }
    fe_sub(&u2, &u1, &h);
    fe_sub(&s2, &s1, &rr);
    fe_sqr(&h, &hh);
    fe_mul(&h, &hh, &hhh);
    fe_mul(&u1, &hh, &v);

    fe_sqr(&rr, &x3);
    fe_sub(&x3, &hhh, &x3);
    fe_sub(&x3, &v, &x3);
    fe_sub(&x3, &v, &x3);

    fe_sub(&v, &x3, &y3);
    fe_mul(&rr, &y3, &y3);
    fe_mul(&s1, &hhh, &s2);
    fe_sub(&y3, &s2, &y3);

    fe_mul(&p->z, &q->z, &z3);
    fe_mul(&z3, &h, &z3);

    r->x = x3; r->y = y3; r->z = z3; r->inf = 0u;
}

static void ec_from_affine(const u8 pt64[64], JacPt *out) {
    fe_from_be(pt64, &out->x);
    fe_from_be(pt64 + 32u, &out->y);
    memset(&out->z, 0, sizeof(out->z));
    out->z.w[0] = 1u;
    out->inf = 0u;
}

static u32 ec_to_affine(const JacPt *p, u8 out64[64]) {
    if (p->inf || fe_is_zero(&p->z)) return 0u;
    Fe256 zi, zi2, zi3, ax, ay;
    fe_inv(&p->z, &zi);
    fe_sqr(&zi, &zi2);
    fe_mul(&zi2, &zi, &zi3);
    fe_mul(&p->x, &zi2, &ax);
    fe_mul(&p->y, &zi3, &ay);
    fe_to_be(&ax, out64);
    fe_to_be(&ay, out64 + 32u);
    return 1u;
}

static void ec_mul(const Fe256 *k, const JacPt *base, JacPt *out) {
    JacPt acc, cur;
    acc.inf = 1u;
    cur = *base;
    for (u32 i = 0u; i < 256u; i++) {
        if ((i & 31u) == 0u) sae_yield();
        if ((k->w[i >> 5] >> (i & 31u)) & 1u) ec_add(&acc, &cur, &acc);
        ec_double(&cur, &cur);
    }
    *out = acc;
}

static u32 ec_on_curve(const u8 pt64[64]) {
    Fe256 x, y, lhs, rhs;
    fe_from_be(pt64, &x);
    fe_from_be(pt64 + 32u, &y);
    if (fe_cmp(&x, &k_p256_p) >= 0 || fe_cmp(&y, &k_p256_p) >= 0) return 0u;
    fe_sqr(&y, &lhs);
    fe_rhs(&x, &rhs);
    return fe_cmp(&lhs, &rhs) == 0;
}

static void scalar_add_n(const Fe256 *a, const Fe256 *b, Fe256 *r) {
    u32 c = fe_add_raw(a, b, r);
    if (c || fe_cmp(r, &k_p256_n) >= 0) (void)fe_sub_raw(r, &k_p256_n, r);
}

/* Map arbitrary 32B big-endian value into [2, n - 1] */
static void scalar_from_be_safe(const u8 in32[32], Fe256 *out) {
    fe_from_be(in32, out);
    while (fe_cmp(out, &k_p256_n) >= 0) (void)fe_sub_raw(out, &k_p256_n, out);
    if (out->w[0] < 2u && (out->w[1] | out->w[2] | out->w[3] |
                           out->w[4] | out->w[5] | out->w[6] | out->w[7]) == 0u) {
        out->w[0] = 2u;
    }
}

/* ============================================================================
 * SAE PWE Derivation: Hunting-and-Pecking (status 0) & H2E SSWU (status 126)
 * ============================================================================ */
static void sae_sort_macs(const u8 *a6, const u8 *b6, u8 out12[12]) {
    if (memcmp(a6, b6, 6u) >= 0) {
        memcpy(out12, a6, 6u);
        memcpy(out12 + 6u, b6, 6u);
    } else {
        memcpy(out12, b6, 6u);
        memcpy(out12 + 6u, a6, 6u);
    }
}

static u32 sae_derive_pwe_hnp(const u8 *sta_mac6, const u8 *ap_mac6,
                              const u8 *pwd, u32 pwd_len, u8 out_pwe64[64]) {
    u8 macs[12], msg[68], p_be[32], pwd_seed[32], pwd_val[32];
    sae_sort_macs(sta_mac6, ap_mac6, macs);
    fe_to_be(&k_p256_p, p_be);
    if (pwd_len > 63u) pwd_len = 63u;
    memcpy(msg, pwd, pwd_len);

    for (u32 ctr = 1u; ctr <= 40u; ctr++) {
        msg[pwd_len] = (u8)ctr;
        mc_hmac_sha256(macs, 12u, msg, pwd_len + 1u, pwd_seed, 32u);
        mc_wpa2_kdf_sha256(pwd_seed, 32u, "SAE Hunting and Pecking", p_be, 32u, pwd_val, 32u);

        Fe256 x, rhs, y, y2;
        fe_from_be(pwd_val, &x);
        if (fe_cmp(&x, &k_p256_p) >= 0) continue;
        fe_rhs(&x, &rhs);
        fe_sqrt(&rhs, &y);
        fe_sqr(&y, &y2);
        if (fe_cmp(&y2, &rhs) != 0) continue;

        if ((y.w[0] & 1u) != (u32)(pwd_seed[31] & 1u)) fe_neg(&y, &y);
        fe_to_be(&x, out_pwe64);
        fe_to_be(&y, out_pwe64 + 32u);
        return 1u;
    }
    return 0u;
}

/* Simplified SWU map onto NIST P-256 (a = -3, z = -10) per IEEE 802.11-2020 */
static void sae_sswu_p256(const u8 u48[48], JacPt *out) {
    u32 tmp16[16];
    memset(tmp16, 0, sizeof(tmp16));
    for (u32 i = 0u; i < 12u; i++) tmp16[11u - i] = mc_rd_be32(u48 + i * 4u);
    Fe256 u, u2, zu2, m, x1, x2, gx1, gx2, y, y2, inv3, one, t;
    fe_reduce512(tmp16, &u);

    /* inv3 = 3^(-1) mod p -> (-b / a) = b / 3 mod p (since a = -3) */
    memset(&one, 0, sizeof(one)); one.w[0] = 1u;
    memset(&t, 0, sizeof(t));     t.w[0] = 3u;
    fe_inv(&t, &inv3);

    fe_sqr(&u, &u2);
    fe_mul(&k_p256_z, &u2, &zu2);       /* z * u^2 */
    fe_sqr(&zu2, &m);
    fe_add(&m, &zu2, &m);               /* m = z^2*u^4 + z*u^2 */

    if (fe_is_zero(&m)) {
        /* x1 = b / (z * a) = -b / (3 * z) = b / 30 mod p */
        memset(&t, 0, sizeof(t)); t.w[0] = 30u;
        fe_inv(&t, &t);
        fe_mul(&k_p256_b, &t, &x1);
    } else {
        fe_inv(&m, &t);
        fe_add(&t, &one, &t);           /* 1 + 1/m */
        fe_mul(&k_p256_b, &inv3, &x1);  /* -b / a = b / 3 */
        fe_mul(&x1, &t, &x1);
    }
    fe_rhs(&x1, &gx1);
    fe_mul(&zu2, &x1, &x2);
    fe_rhs(&x2, &gx2);

    fe_sqrt(&gx1, &y);
    fe_sqr(&y, &y2);
    Fe256 x;
    if (fe_cmp(&y2, &gx1) == 0) {
        x = x1;
    } else {
        x = x2;
        fe_sqrt(&gx2, &y);
    }
    if ((y.w[0] & 1u) != (u.w[0] & 1u)) fe_neg(&y, &y);

    out->x = x; out->y = y; out->z = one; out->inf = 0u;
}

static u32 sae_derive_pwe_h2e(const u8 *sta_mac6, const u8 *ap_mac6,
                              const u8 *ssid, u32 ssid_len,
                              const u8 *pwd, u32 pwd_len, u8 out_pwe64[64]) {
    u8 pwd_seed[32], u1[48], u2[48], macs[12], zero32[32], val_be[32];
    mc_hmac_sha256(ssid, ssid_len, pwd, pwd_len, pwd_seed, 32u);
    mc_hkdf_expand_sha256(pwd_seed, "SAE Hash to Element u1 P1", 25u, u1, 48u);
    mc_hkdf_expand_sha256(pwd_seed, "SAE Hash to Element u2 P2", 25u, u2, 48u);

    JacPt p1, p2, pt, pwe;
    sae_sswu_p256(u1, &p1);
    sae_sswu_p256(u2, &p2);
    ec_add(&p1, &p2, &pt);
    if (pt.inf) return 0u;

    /* val = HKDF-Extract(0, max(macs) || min(macs)) mod (n - 1) + 1 */
    memset(zero32, 0, sizeof(zero32));
    sae_sort_macs(sta_mac6, ap_mac6, macs);
    mc_hmac_sha256(zero32, 32u, macs, 12u, val_be, 32u);

    Fe256 val, n_minus_1, one;
    fe_from_be(val_be, &val);
    memset(&one, 0, sizeof(one)); one.w[0] = 1u;
    (void)fe_sub_raw(&k_p256_n, &one, &n_minus_1);
    if (fe_cmp(&val, &n_minus_1) >= 0) (void)fe_sub_raw(&val, &n_minus_1, &val);
    (void)fe_add_raw(&val, &one, &val);

    ec_mul(&val, &pt, &pwe);
    return ec_to_affine(&pwe, out_pwe64);
}

/* ============================================================================
 * Public WPA3-SAE Handshake API
 * ============================================================================ */
static u32 sae_prepare_commit_inner(WifiSaeCtx *ctx, const u8 *sta_mac6, const u8 *ap_mac6,
                                    const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len,
                                    u32 use_h2e, const u8 *rand32, const u8 *mask32) {
    u8 saved_tok[60];
    u8 saved_tlen = ctx->token_len;
    if (saved_tlen > sizeof(saved_tok)) saved_tlen = 0u;
    if (saved_tlen) memcpy(saved_tok, ctx->token, saved_tlen);

    memset(ctx, 0, sizeof(*ctx));
    if (saved_tlen) {
        memcpy(ctx->token, saved_tok, saved_tlen);
        ctx->token_len = saved_tlen;
    }

    u32 ok = use_h2e
        ? sae_derive_pwe_h2e(sta_mac6, ap_mac6, ssid, ssid_len, pwd, pwd_len, ctx->pwe)
        : sae_derive_pwe_hnp(sta_mac6, ap_mac6, pwd, pwd_len, ctx->pwe);
    if (!ok) return 0u;

    Fe256 r, m, sc;
    scalar_from_be_safe(rand32, &r);
    scalar_from_be_safe(mask32, &m);
    scalar_add_n(&r, &m, &sc);
    if (sc.w[0] < 2u && (sc.w[1] | sc.w[2] | sc.w[3] |
                         sc.w[4] | sc.w[5] | sc.w[6] | sc.w[7]) == 0u) {
        r.w[0] ^= 0x5Au;
        scalar_add_n(&r, &m, &sc);
    }

    JacPt pwe_j, elem_j;
    ec_from_affine(ctx->pwe, &pwe_j);
    ec_mul(&m, &pwe_j, &elem_j);
    if (!ec_to_affine(&elem_j, ctx->own_elem)) return 0u;
    /* own_elem = -(mask * PWE) -> negate Y coordinate mod p */
    Fe256 ey;
    fe_from_be(ctx->own_elem + 32u, &ey);
    fe_neg(&ey, &ey);
    fe_to_be(&ey, ctx->own_elem + 32u);

    fe_to_be(&r, ctx->rand);
    fe_to_be(&sc, ctx->own_scalar);
    ctx->send_confirm = 0u;
    ctx->flags = (u8)(0x03u | (use_h2e ? 0x08u : 0x00u));
    return 1u;
}

u32 mc_sae_prepare_commit(WifiSaeCtx *ctx, const u8 *sta_mac6, const u8 *ap_mac6,
                          const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len,
                          u32 use_h2e, const u8 *rand32, const u8 *mask32) {
    mc_cpu_boost_enter();
    u32 rc = sae_prepare_commit_inner(ctx, sta_mac6, ap_mac6, ssid, ssid_len,
                                      pwd, pwd_len, use_h2e, rand32, mask32);
    mc_cpu_boost_exit();
    return rc;
}

u32 mc_sae_build_commit_body(const WifiSaeCtx *ctx, u8 *out, u32 cap) {
    u32 h2e = (ctx->flags & 0x08u) ? 1u : 0u;
    u32 tok_extra = ctx->token_len ? (h2e ? (3u + (u32)ctx->token_len) : (u32)ctx->token_len) : 0u;
    u32 need = 2u + 32u + 64u + tok_extra;
    if (!(ctx->flags & 0x02u) || cap < need) return 0u;
    out[0] = 19u; out[1] = 0u; /* Group 19 = NIST P-256 */
    u32 pos = 2u;
    if (ctx->token_len && !h2e) {
        memcpy(out + pos, ctx->token, ctx->token_len);
        pos += ctx->token_len;
    }
    memcpy(out + pos, ctx->own_scalar, 32u); pos += 32u;
    memcpy(out + pos, ctx->own_elem,   64u); pos += 64u;
    if (ctx->token_len && h2e) {
        /* IEEE 802.11-2020 Anti-Clogging Token Container Element (255, len, ext=93) */
        out[pos++] = 255u;
        out[pos++] = (u8)(1u + ctx->token_len);
        out[pos++] = 93u;
        memcpy(out + pos, ctx->token, ctx->token_len);
        pos += ctx->token_len;
    }
    return pos;
}

static i32 sae_process_commit_inner(WifiSaeCtx *ctx, const u8 *body, u32 body_len,
                                    u8 *out_pmk32, u8 *out_pmkid16) {
    if (!(ctx->flags & 0x02u) || body_len < 98u) return -1;
    if (mc_rd_le16(body) != 19u) return -1;

    const u8 *psc_be  = body + 2u;
    const u8 *pelem   = body + 34u;
    Fe256 psc, osc, r, sum_sc;
    fe_from_be(psc_be, &psc);
    fe_from_be(ctx->own_scalar, &osc);
    if (fe_cmp(&psc, &k_p256_n) >= 0) return -1;
    if (psc.w[0] < 2u && (psc.w[1] | psc.w[2] | psc.w[3] |
                          psc.w[4] | psc.w[5] | psc.w[6] | psc.w[7]) == 0u) return -1;
    if (!ec_on_curve(pelem)) return -1;
    if (memcmp(psc_be, ctx->own_scalar, 32u) == 0 &&
        memcmp(pelem, ctx->own_elem, 64u) == 0) return -1;

    /* K = rand * (peer_scalar * PWE + peer_elem) */
    JacPt pwe_j, pelem_j, t1, t2, k_pt;
    ec_from_affine(ctx->pwe, &pwe_j);
    ec_from_affine(pelem, &pelem_j);
    ec_mul(&psc, &pwe_j, &t1);
    ec_add(&t1, &pelem_j, &t2);
    if (t2.inf) return -1;
    fe_from_be(ctx->rand, &r);
    ec_mul(&r, &t2, &k_pt);
    u8 k_xy[64];
    if (!ec_to_affine(&k_pt, k_xy)) return -1;

    u8 zero32[32], keyseed[32], val_be[32], kck_pmk[64];
    memset(zero32, 0, sizeof(zero32));
    mc_hmac_sha256(zero32, 32u, k_xy, 32u, keyseed, 32u);

    scalar_add_n(&osc, &psc, &sum_sc);
    fe_to_be(&sum_sc, val_be);
    mc_wpa2_kdf_sha256(keyseed, 32u, "SAE KCK and PMK", val_be, 32u, kck_pmk, 64u);

    memcpy(ctx->peer_scalar, psc_be, 32u);
    memcpy(ctx->peer_elem,   pelem,  64u);
    memcpy(ctx->kck,         kck_pmk, 32u);
    if (out_pmk32)   memcpy(out_pmk32,   kck_pmk + 32u, 32u);
    if (out_pmkid16) memcpy(out_pmkid16, val_be, 16u);
    ctx->flags |= 0x04u;
    return 0;
}

i32 mc_sae_process_commit(WifiSaeCtx *ctx, const u8 *body, u32 body_len,
                          u8 *out_pmk32, u8 *out_pmkid16) {
    mc_cpu_boost_enter();
    i32 rc = sae_process_commit_inner(ctx, body, body_len, out_pmk32, out_pmkid16);
    mc_cpu_boost_exit();
    return rc;
}

static void sae_calc_confirm(const u8 kck32[32], u16 sc,
                             const u8 s1[32], const u8 e1[64],
                             const u8 s2[32], const u8 e2[64], u8 out32[32]) {
    u8 msg[194];
    mc_wr_le16(msg, sc);
    memcpy(msg + 2u,   s1, 32u);
    memcpy(msg + 34u,  e1, 64u);
    memcpy(msg + 98u,  s2, 32u);
    memcpy(msg + 130u, e2, 64u);
    mc_hmac_sha256(kck32, 32u, msg, sizeof(msg), out32, 32u);
}

u32 mc_sae_build_confirm_body(WifiSaeCtx *ctx, u8 *out, u32 cap) {
    if (!(ctx->flags & 0x04u) || cap < 34u) return 0u;
    if (ctx->send_confirm < 0xFFFFu) ctx->send_confirm++;
    mc_wr_le16(out, ctx->send_confirm);
    sae_calc_confirm(ctx->kck, ctx->send_confirm,
                     ctx->own_scalar, ctx->own_elem,
                     ctx->peer_scalar, ctx->peer_elem, out + 2u);
    return 34u;
}

u32 mc_sae_verify_confirm(const WifiSaeCtx *ctx, const u8 *body, u32 body_len) {
    if (!(ctx->flags & 0x04u) || body_len < 34u) return 0u;
    u16 peer_sc = mc_rd_le16(body);
    u8 calc[32];
    sae_calc_confirm(ctx->kck, peer_sc,
                     ctx->peer_scalar, ctx->peer_elem,
                     ctx->own_scalar, ctx->own_elem, calc);
    u32 diff = 0u;
    for (u32 i = 0u; i < 32u; i++) diff |= (u32)(calc[i] ^ body[2u + i]);
    return diff == 0u;
}
