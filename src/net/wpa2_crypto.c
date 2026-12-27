/* ============================================================================
 * MeshCore Shared Freestanding C — WPA2/WPA3-PSK & TKIP Crypto Primitives
 * SHA-1, HMAC-SHA1, PBKDF2-SHA1, IEEE 802.11i PRF-384/512,
 * HMAC-SHA256, IEEE 802.11 KDF-SHA256, RFC 5869 HKDF-Expand, RFC 4493 AES-CMAC,
 * RFC 3394 AES-128 Key Wrap/Unwrap, IEEE 802.11i/w AES-128-CCMP, TKIP+Michael.
 * Reuses arch/<isa>/crypto/aes128.S and sha256.S.
 * ============================================================================ */
#include "mc_net.h"
#include "mc_hal.h"

extern void mc_sha256(const u8 *data, u32 len, u8 *out32);
extern void hal_wdt_feed(void)     __attribute__((weak));
extern void hal_ble_poll(u32 ms)   __attribute__((weak));
extern u32  hal_millis(void)       __attribute__((weak));

static inline void wpa2_yield_bg(void) {
    void (*wdt)(void) = (void (*)(void))mc_weak_ptr((void *)hal_wdt_feed);
    if (wdt) wdt();
    void (*bp)(u32) = (void (*)(u32))mc_weak_ptr((void *)hal_ble_poll);
    if (bp) {
        u32 (*ms)(void) = (u32 (*)(void))mc_weak_ptr((void *)hal_millis);
        bp(ms ? ms() : 0u);
    }
}

static inline u32 rotl32(u32 x, u32 n) { return (x << n) | (x >> (32u - n)); }

typedef struct {
    u32 state[5];
    u32 total_len;
    u32 buf_len;
    u8  buf[64];
} Sha1Ctx;

static void sha1_transform(u32 state[5], const u8 block[64]) {
    u32 w[16];
    for (u32 i = 0; i < 16u; i++) w[i] = mc_rd_be32(block + i * 4u);

    u32 a = state[0], b = state[1], c = state[2], d = state[3], e = state[4];
    for (u32 t = 0; t < 80u; t++) {
        u32 wt;
        if (t < 16u) {
            wt = w[t];
        } else {
            wt = rotl32(w[(t - 3u) & 15u] ^ w[(t - 8u) & 15u] ^
                        w[(t - 14u) & 15u] ^ w[t & 15u], 1u);
            w[t & 15u] = wt;
        }
        u32 f, k;
        if (t < 20u)      { f = ((c ^ d) & b) ^ d;             k = 0x5A827999u; }
        else if (t < 40u) { f = b ^ c ^ d;                     k = 0x6ED9EBA1u; }
        else if (t < 60u) { f = (b & c) | ((b | c) & d);       k = 0x8F1BBCDCu; }
        else              { f = b ^ c ^ d;                     k = 0xCA62C1D6u; }

        u32 tmp = rotl32(a, 5u) + f + e + k + wt;
        e = d; d = c; c = rotl32(b, 30u); b = a; a = tmp;
    }
    state[0] += a; state[1] += b; state[2] += c; state[3] += d; state[4] += e;
}

static void sha1_init(Sha1Ctx *c) {
    c->state[0] = 0x67452301u;
    c->state[1] = 0xEFCDAB89u;
    c->state[2] = 0x98BADCFEu;
    c->state[3] = 0x10325476u;
    c->state[4] = 0xC3D2E1F0u;
    c->total_len = 0u;
    c->buf_len   = 0u;
}

static void sha1_update(Sha1Ctx *c, const u8 *data, u32 len) {
    c->total_len += len;
    for (u32 i = 0; i < len; i++) {
        c->buf[c->buf_len++] = data[i];
        if (c->buf_len == 64u) {
            sha1_transform(c->state, c->buf);
            c->buf_len = 0u;
        }
    }
}

static void sha1_final(Sha1Ctx *c, u8 out20[20]) {
    u32 n = c->buf_len;
    c->buf[n++] = 0x80u;
    if (n > 56u) {
        memset(c->buf + n, 0, 64u - n);
        sha1_transform(c->state, c->buf);
        n = 0u;
    }
    memset(c->buf + n, 0, 56u - n);
    mc_wr_be32(c->buf + 56u, c->total_len >> 29);
    mc_wr_be32(c->buf + 60u, c->total_len << 3);
    sha1_transform(c->state, c->buf);
    for (u32 i = 0; i < 5u; i++) mc_wr_be32(out20 + i * 4u, c->state[i]);
}

void mc_sha1(const u8 *data, u32 len, u8 *out20) {
    Sha1Ctx c;
    sha1_init(&c);
    sha1_update(&c, data, len);
    sha1_final(&c, out20);
}

void mc_hmac_sha1(const u8 *key, u32 key_len, const u8 *msg, u32 msg_len, u8 *out20) {
    u8 kpad[64], inner[20];
    memset(kpad, 0, sizeof(kpad));
    if (key_len > 64u) mc_sha1(key, key_len, kpad);
    else               memcpy(kpad, key, key_len);

    for (u32 i = 0; i < 64u; i++) kpad[i] ^= 0x36u;
    Sha1Ctx c;
    sha1_init(&c);
    sha1_update(&c, kpad, 64u);
    sha1_update(&c, msg, msg_len);
    sha1_final(&c, inner);

    for (u32 i = 0; i < 64u; i++) kpad[i] ^= 0x6Au; /* 0x36 ^ 0x5C */
    sha1_init(&c);
    sha1_update(&c, kpad, 64u);
    sha1_update(&c, inner, 20u);
    sha1_final(&c, out20);
}

static void sha1_hmac_20_fast(const u32 ipad_st[5], const u32 opad_st[5],
                              const u8 in20[20], u8 out20[20]) {
    u32 st[5];
    u8 blk[64];
    for (u32 i = 0; i < 5u; i++) st[i] = ipad_st[i];
    memcpy(blk, in20, 20u);
    blk[20] = 0x80u;
    memset(blk + 21u, 0, 41u);
    blk[62] = 0x02u; /* (64 + 20) * 8 = 672 = 0x02A0 */
    blk[63] = 0xA0u;
    sha1_transform(st, blk);

    for (u32 i = 0; i < 5u; i++) mc_wr_be32(blk + i * 4u, st[i]);
    for (u32 i = 0; i < 5u; i++) st[i] = opad_st[i];
    sha1_transform(st, blk);
    for (u32 i = 0; i < 5u; i++) mc_wr_be32(out20 + i * 4u, st[i]);
}

void mc_pbkdf2_sha1(const u8 *pass, u32 pass_len, const u8 *salt, u32 salt_len,
                    u32 iter, u8 *out32) {
    if (salt_len > 60u) salt_len = 60u;
    mc_cpu_boost_enter();

    /* Precompute SHA-1 states after ipad and opad blocks once (halves SHA-1 calls) */
    u8 kpad[64];
    memset(kpad, 0, sizeof(kpad));
    if (pass_len > 64u) mc_sha1(pass, pass_len, kpad);
    else                memcpy(kpad, pass, pass_len);

    Sha1Ctx c;
    for (u32 i = 0; i < 64u; i++) kpad[i] ^= 0x36u;
    sha1_init(&c);
    sha1_transform(c.state, kpad);
    u32 ipad_st[5];
    for (u32 i = 0; i < 5u; i++) ipad_st[i] = c.state[i];

    for (u32 i = 0; i < 64u; i++) kpad[i] ^= 0x6Au; /* 0x36 ^ 0x5C */
    sha1_init(&c);
    sha1_transform(c.state, kpad);
    u32 opad_st[5];
    for (u32 i = 0; i < 5u; i++) opad_st[i] = c.state[i];

    u8 sblk[64], u[20], t[20];
    memcpy(sblk, salt, salt_len);

    for (u32 blk = 1u; blk <= 2u; blk++) {
        mc_wr_be32(sblk + salt_len, blk);
        mc_hmac_sha1(pass, pass_len, sblk, salt_len + 4u, u);
        memcpy(t, u, 20u);
        for (u32 it = 1u; it < iter; it++) {
            if ((it & 63u) == 0u) wpa2_yield_bg();
            sha1_hmac_20_fast(ipad_st, opad_st, u, u);
            for (u32 i = 0; i < 20u; i++) t[i] ^= u[i];
        }
        if (blk == 1u) memcpy(out32, t, 20u);
        else           memcpy(out32 + 20u, t, 12u);
    }
    mc_cpu_boost_exit();
}

void mc_wpa2_prf512(const u8 *pmk32, const u8 *data, u32 data_len, u8 *out, u32 out_len) {
    if (data_len > 96u) data_len = 96u;
    u8 msg[128], dig[20];
    memcpy(msg, "Pairwise key expansion", 23u); /* includes NUL byte */
    memcpy(msg + 23u, data, data_len);

    u32 written = 0u;
    for (u32 ctr = 0u; written < out_len; ctr++) {
        msg[23u + data_len] = (u8)ctr;
        mc_hmac_sha1(pmk32, 32u, msg, data_len + 24u, dig);
        u32 n = out_len - written;
        if (n > 20u) n = 20u;
        memcpy(out + written, dig, n);
        written += n;
    }
}

/* ============================================================================
 * RFC 3394 AES-128 Key Wrap & Unwrap
 * ============================================================================ */
u32 mc_aes_key_wrap(const u8 *kek16, const u8 *plain, u32 n_blocks, u8 *out) {
    u8 rk[176], b[16];
    mc_aes128_expand_key(kek16, rk);
    memset(out, 0xA6, 8u);
    memcpy(out + 8u, plain, n_blocks * 8u);

    for (u32 j = 0; j < 6u; j++) {
        for (u32 i = 1u; i <= n_blocks; i++) {
            memcpy(b, out, 8u);
            memcpy(b + 8u, out + i * 8u, 8u);
            mc_aes128_encrypt_block(rk, b);
            u32 t = n_blocks * j + i;
            b[7] ^= (u8)(t & 0xFFu);
            b[6] ^= (u8)((t >> 8) & 0xFFu);
            memcpy(out, b, 8u);
            memcpy(out + i * 8u, b + 8u, 8u);
        }
    }
    return (n_blocks + 1u) * 8u;
}

u32 mc_aes_key_unwrap(const u8 *kek16, const u8 *cipher, u32 n_blocks, u8 *out) {
    u8 rk[176], b[16], a[8];
    mc_aes128_expand_key(kek16, rk);
    memcpy(a, cipher, 8u);
    memcpy(out, cipher + 8u, n_blocks * 8u);

    for (i32 j = 5; j >= 0; j--) {
        for (u32 i = n_blocks; i >= 1u; i--) {
            u32 t = n_blocks * (u32)j + i;
            memcpy(b, a, 8u);
            b[7] ^= (u8)(t & 0xFFu);
            b[6] ^= (u8)((t >> 8) & 0xFFu);
            memcpy(b + 8u, out + (i - 1u) * 8u, 8u);
            mc_aes128_decrypt_block(rk, b);
            memcpy(a, b, 8u);
            memcpy(out + (i - 1u) * 8u, b + 8u, 8u);
        }
    }
    u32 diff = 0u;
    for (u32 i = 0; i < 8u; i++) diff |= (u32)(a[i] ^ 0xA6u);
    return (diff == 0u) ? 1u : 0u;
}

/* ============================================================================
 * IEEE 802.11 KDF-SHA256, RFC 5869 HKDF-Expand & RFC 4493 AES-CMAC
 * (Reuses pure-ASM mc_hmac_sha256 from arch/<isa>/crypto/sha256.S)
 * ============================================================================ */
void mc_wpa2_kdf_sha256(const u8 *key, u32 key_len, const char *label,
                        const u8 *data, u32 data_len, u8 *out, u32 out_len) {
    u32 llen = 0u;
    while (label[llen] != 0) llen++;
    if (llen + data_len + 4u > 256u) return;

    u8 msg[256], dig[32];
    memcpy(msg + 2u, label, llen);
    if (data_len) memcpy(msg + 2u + llen, data, data_len);
    mc_wr_le16(msg + 2u + llen + data_len, (u16)(out_len * 8u));

    u32 written = 0u;
    for (u16 ctr = 1u; written < out_len; ctr++) {
        mc_wr_le16(msg, ctr);
        mc_hmac_sha256(key, key_len, msg, llen + data_len + 4u, dig, 32u);
        u32 n = out_len - written;
        if (n > 32u) n = 32u;
        memcpy(out + written, dig, n);
        written += n;
    }
}

void mc_hkdf_expand_sha256(const u8 *prk32, const char *info, u32 info_len,
                           u8 *out, u32 out_len) {
    u8 msg[128], t[32];
    if (info_len > 64u) info_len = 64u;
    u32 written = 0u;
    for (u8 ctr = 1u; written < out_len; ctr++) {
        u32 mlen = 0u;
        if (ctr > 1u) { memcpy(msg, t, 32u); mlen = 32u; }
        if (info_len) { memcpy(msg + mlen, info, info_len); mlen += info_len; }
        msg[mlen++] = ctr;
        mc_hmac_sha256(prk32, 32u, msg, mlen, t, 32u);
        u32 n = out_len - written;
        if (n > 32u) n = 32u;
        memcpy(out + written, t, n);
        written += n;
    }
}

static void cmac_dbl(const u8 in16[16], u8 out16[16]) {
    u8 carry = 0u;
    for (i32 i = 15; i >= 0; i--) {
        u8 v = in16[i];
        out16[i] = (u8)((v << 1) | carry);
        carry = (u8)(v >> 7);
    }
    if (carry) out16[15] ^= 0x87u;
}

void mc_aes128_cmac(const u8 *key16, const u8 *msg, u32 msg_len, u8 *out16) {
    u8 rk[176], l[16], k1[16], k2[16], x[16], blk[16];
    mc_aes128_expand_key(key16, rk);
    memset(l, 0, 16u);
    mc_aes128_encrypt_block(rk, l);
    cmac_dbl(l, k1);
    cmac_dbl(k1, k2);

    u32 n_blocks = (msg_len == 0u) ? 1u : ((msg_len + 15u) >> 4);
    u32 complete = (msg_len != 0u && (msg_len & 15u) == 0u) ? 1u : 0u;

    memset(x, 0, 16u);
    for (u32 b = 0u; b + 1u < n_blocks; b++) {
        for (u32 i = 0u; i < 16u; i++) x[i] ^= msg[b * 16u + i];
        mc_aes128_encrypt_block(rk, x);
    }

    u32 last_off = (n_blocks - 1u) * 16u;
    u32 last_len = msg_len - last_off;
    memset(blk, 0, 16u);
    if (last_len) memcpy(blk, msg + last_off, last_len);
    if (complete) {
        for (u32 i = 0u; i < 16u; i++) blk[i] ^= k1[i];
    } else {
        blk[last_len] = 0x80u;
        for (u32 i = 0u; i < 16u; i++) blk[i] ^= k2[i];
    }
    for (u32 i = 0u; i < 16u; i++) x[i] ^= blk[i];
    mc_aes128_encrypt_block(rk, x);
    memcpy(out16, x, 16u);
}

/* ============================================================================
 * IEEE 802.11i/w AES-128-CCMP Encrypt & Decrypt (non-QoS, QoS & PMF Mgmt)
 * ============================================================================ */
static void ccmp_build_blk(const u8 *hdr, const u8 pn6[6], u8 b[16], u8 flags, u16 val) {
    u32 is_mgmt = ((hdr[0] & 0x0Cu) == 0x00u) ? 1u : 0u;
    u32 is_qos  = (!is_mgmt && (hdr[0] & 0x80u)) ? 1u : 0u;
    b[0] = flags;
    b[1] = is_mgmt ? 0x10u : (is_qos ? (u8)(hdr[24] & 0x0Fu) : 0u);
    memcpy(b + 2u, hdr + 10u, 6u);
    b[8]  = pn6[5]; b[9]  = pn6[4]; b[10] = pn6[3];
    b[11] = pn6[2]; b[12] = pn6[1]; b[13] = pn6[0];
    b[14] = (u8)(val >> 8);
    b[15] = (u8)(val & 0xFFu);
}

static void ccmp_cbc_mac(const u8 rk[176], const u8 *hdr, const u8 pn6[6],
                         const u8 *pt, u32 pt_len, u8 out_t8[8]) {
    u32 is_mgmt = ((hdr[0] & 0x0Cu) == 0x00u) ? 1u : 0u;
    u32 is_qos  = (!is_mgmt && (hdr[0] & 0x80u)) ? 1u : 0u;
    u8 x[16], tmp[16];
    ccmp_build_blk(hdr, pn6, x, 0x59u, (u16)pt_len);
    mc_aes128_encrypt_block(rk, x);

    /* AAD block 1 (22B non-QoS/Mgmt, 24B QoS) */
    tmp[0] = 0u;
    tmp[1] = is_qos ? 24u : 22u;
    tmp[2] = is_mgmt ? hdr[0] : (u8)(hdr[0] & 0x8Fu);
    tmp[3] = (u8)((hdr[1] & 0xC7u) | 0x40u);
    memcpy(tmp + 4u, hdr + 4u, 12u);
    for (u32 i = 0; i < 16u; i++) x[i] ^= tmp[i];
    mc_aes128_encrypt_block(rk, x);

    /* AAD block 2 */
    memset(tmp, 0, 16u);
    memcpy(tmp, hdr + 16u, 6u);
    tmp[6] = hdr[22] & 0x0Fu;
    if (is_qos) tmp[8] = hdr[24] & 0x0Fu;
    for (u32 i = 0; i < 16u; i++) x[i] ^= tmp[i];
    mc_aes128_encrypt_block(rk, x);

    /* Plaintext blocks */
    u32 off = 0u;
    while (off < pt_len) {
        u32 n = pt_len - off;
        if (n > 16u) n = 16u;
        for (u32 i = 0; i < n; i++) x[i] ^= pt[off + i];
        mc_aes128_encrypt_block(rk, x);
        off += n;
    }
    memcpy(out_t8, x, 8u);
}

static void ccmp_ctr(const u8 rk[176], const u8 *hdr, const u8 pn6[6],
                     const u8 *src, u8 *dst, u32 len, u8 s0_out8[8]) {
    u8 blk[16];
    ccmp_build_blk(hdr, pn6, blk, 0x01u, 0u);
    mc_aes128_encrypt_block(rk, blk);
    memcpy(s0_out8, blk, 8u);

    u32 off = 0u;
    for (u16 ctr = 1u; off < len; ctr++) {
        ccmp_build_blk(hdr, pn6, blk, 0x01u, ctr);
        mc_aes128_encrypt_block(rk, blk);
        u32 n = len - off;
        if (n > 16u) n = 16u;
        for (u32 i = 0; i < n; i++) dst[off + i] = (u8)(src[off + i] ^ blk[i]);
        off += n;
    }
}

u32 mc_ccmp_encrypt(const u8 *tk16, const u8 *hdr24, const u8 *pn6,
                    const u8 *pt, u32 pt_len, u8 *out) {
    u8 rk[176], t8[8], s0[8];
    mc_aes128_expand_key(tk16, rk);

    out[0] = pn6[0]; out[1] = pn6[1]; out[2] = 0u; out[3] = 0x20u;
    out[4] = pn6[2]; out[5] = pn6[3]; out[6] = pn6[4]; out[7] = pn6[5];

    ccmp_cbc_mac(rk, hdr24, pn6, pt, pt_len, t8);
    ccmp_ctr(rk, hdr24, pn6, pt, out + 8u, pt_len, s0);
    for (u32 i = 0; i < 8u; i++) out[8u + pt_len + i] = (u8)(t8[i] ^ s0[i]);
    return pt_len + 16u;
}

i32 mc_ccmp_decrypt(const u8 *tk16, const u8 *hdr24, const u8 *in, u32 in_len, u8 *out_pt) {
    if (in_len < 16u) return -1;
    u32 pt_len = in_len - 16u;
    u8 rk[176], t8[8], s0[8], pn6[6];
    mc_aes128_expand_key(tk16, rk);

    pn6[0] = in[0]; pn6[1] = in[1];
    pn6[2] = in[4]; pn6[3] = in[5]; pn6[4] = in[6]; pn6[5] = in[7];

    ccmp_ctr(rk, hdr24, pn6, in + 8u, out_pt, pt_len, s0);
    ccmp_cbc_mac(rk, hdr24, pn6, out_pt, pt_len, t8);

    u32 diff = 0u;
    for (u32 i = 0; i < 8u; i++) diff |= (u32)((t8[i] ^ s0[i]) ^ in[8u + pt_len + i]);
    return (diff == 0u) ? (i32)pt_len : -1;
}

/* ============================================================================
 * IEEE 802.11i TKIP RX Decryption + Michael MIC (for WPA/WPA2 Mixed GTK)
 * Computes the AES/TKIP S-box algebraically in GF(2^8) (zero 512B LUT bloat).
 * ============================================================================ */
static u8 gf256_mul(u8 a, u8 b) {
    u8 p = 0u;
    for (u32 i = 0u; i < 8u; i++) {
        if (b & 1u) p ^= a;
        u8 hi = (u8)(a & 0x80u);
        a = (u8)(a << 1);
        if (hi) a ^= 0x1Bu;
        b >>= 1;
    }
    return p;
}

static u8 tkip_aes_sbox(u8 x) {
    /* Multiplicative inverse x^254 in GF(2^8) (0 -> 0) + AES affine transform */
    u8 inv = 1u, base = x;
    if (x == 0u) {
        inv = 0u;
    } else {
        u32 e = 254u;
        while (e != 0u) {
            if (e & 1u) inv = gf256_mul(inv, base);
            base = gf256_mul(base, base);
            e >>= 1;
        }
    }
    u8 s = inv;
    s ^= (u8)((inv << 1) | (inv >> 7));
    s ^= (u8)((inv << 2) | (inv >> 6));
    s ^= (u8)((inv << 3) | (inv >> 5));
    s ^= (u8)((inv << 4) | (inv >> 4));
    return (u8)(s ^ 0x63u);
}

static u16 tkip_sbox_lo(u8 x) {
    u8 s  = tkip_aes_sbox(x);
    u8 s2 = (u8)((s << 1) ^ ((s & 0x80u) ? 0x1Bu : 0u));
    return (u16)(((u16)s2 << 8) | (u8)(s2 ^ s));
}

static u16 tkip_S(u16 v) {
    u16 a = tkip_sbox_lo((u8)(v & 0xFFu));
    u16 b = tkip_sbox_lo((u8)(v >> 8));
    return (u16)(a ^ (u16)((b >> 8) | (b << 8)));
}

static inline u16 rotr16_1(u16 v) { return (u16)((v >> 1) | (v << 15)); }
static inline u32 rotr32(u32 x, u32 n) { return (x >> n) | (x << (32u - n)); }

static void michael_block(u32 *l, u32 *r) {
    u32 L = *l, R = *r;
    R ^= rotl32(L, 17u); L += R;
    R ^= ((L & 0x00FF00FFu) << 8) | ((L & 0xFF00FF00u) >> 8); L += R;
    R ^= rotl32(L, 3u);  L += R;
    R ^= rotr32(L, 2u);  L += R;
    *l = L; *r = R;
}

void mc_tkip_michael(const u8 *key8, const u8 *da6, const u8 *sa6, u8 prio,
                     const u8 *data, u32 len, u8 out8[8]) {
    u32 l = mc_rd_le32(key8 + 0u);
    u32 r = mc_rd_le32(key8 + 4u);

    u8 hdr[16];
    memcpy(hdr + 0u, da6, 6u);
    memcpy(hdr + 6u, sa6, 6u);
    hdr[12] = prio; hdr[13] = 0u; hdr[14] = 0u; hdr[15] = 0u;
    for (u32 i = 0u; i < 16u; i += 4u) {
        l ^= mc_rd_le32(hdr + i);
        michael_block(&l, &r);
    }

    u32 off = 0u;
    while (off + 4u <= len) {
        l ^= mc_rd_le32(data + off);
        michael_block(&l, &r);
        off += 4u;
    }

    u8 tail[8];
    memset(tail, 0, sizeof(tail));
    u32 rem = len - off;
    if (rem) memcpy(tail, data + off, rem);
    tail[rem] = 0x5Au;
    l ^= mc_rd_le32(tail + 0u);
    michael_block(&l, &r);
    l ^= mc_rd_le32(tail + 4u);
    michael_block(&l, &r);

    mc_wr_le32(out8 + 0u, l);
    mc_wr_le32(out8 + 4u, r);
}

static u32 tkip_crc32(const u8 *buf, u32 len) {
    u32 crc = 0xFFFFFFFFu;
    for (u32 i = 0u; i < len; i++) {
        crc ^= (u32)buf[i];
        for (u32 b = 0u; b < 8u; b++) {
            crc = (crc >> 1) ^ ((crc & 1u) ? 0xEDB88320u : 0u);
        }
    }
    return ~crc;
}

i32 mc_tkip_decrypt(const u8 *tk16, const u8 *rx_mic8, const u8 *hdr24,
                    const u8 *in, u32 in_len, u8 *out_pt) {
    /* 8B TKIP IV/ExtIV + >=1B payload + 8B Michael MIC + 4B WEP ICV */
    if (in_len < 20u || !(in[3] & 0x20u)) return -1;
    u16 iv16 = (u16)(((u16)in[0] << 8) | in[2]);
    u32 iv32 = mc_rd_le32(in + 4u);
    const u8 *ta = hdr24 + 10u;

    /* Phase 1: TTAK / P1K */
    u16 p1k[5];
    p1k[0] = (u16)(iv32 & 0xFFFFu);
    p1k[1] = (u16)(iv32 >> 16);
    p1k[2] = mc_rd_le16(ta + 0u);
    p1k[3] = mc_rd_le16(ta + 2u);
    p1k[4] = mc_rd_le16(ta + 4u);
    for (u32 i = 0u; i < 8u; i++) {
        u32 j = (i & 1u) << 1;
        p1k[0] = (u16)(p1k[0] + tkip_S((u16)(p1k[4] ^ mc_rd_le16(tk16 + 0u  + j))));
        p1k[1] = (u16)(p1k[1] + tkip_S((u16)(p1k[0] ^ mc_rd_le16(tk16 + 4u  + j))));
        p1k[2] = (u16)(p1k[2] + tkip_S((u16)(p1k[1] ^ mc_rd_le16(tk16 + 8u  + j))));
        p1k[3] = (u16)(p1k[3] + tkip_S((u16)(p1k[2] ^ mc_rd_le16(tk16 + 12u + j))));
        p1k[4] = (u16)(p1k[4] + tkip_S((u16)(p1k[3] ^ mc_rd_le16(tk16 + 0u  + j))) + (u16)i);
    }

    /* Phase 2: Per-packet RC4 key (16 bytes) */
    u16 ppk[6];
    for (u32 i = 0u; i < 5u; i++) ppk[i] = p1k[i];
    ppk[5] = (u16)(p1k[4] + iv16);

    ppk[0] = (u16)(ppk[0] + tkip_S((u16)(ppk[5] ^ mc_rd_le16(tk16 + 0u))));
    ppk[1] = (u16)(ppk[1] + tkip_S((u16)(ppk[0] ^ mc_rd_le16(tk16 + 2u))));
    ppk[2] = (u16)(ppk[2] + tkip_S((u16)(ppk[1] ^ mc_rd_le16(tk16 + 4u))));
    ppk[3] = (u16)(ppk[3] + tkip_S((u16)(ppk[2] ^ mc_rd_le16(tk16 + 6u))));
    ppk[4] = (u16)(ppk[4] + tkip_S((u16)(ppk[3] ^ mc_rd_le16(tk16 + 8u))));
    ppk[5] = (u16)(ppk[5] + tkip_S((u16)(ppk[4] ^ mc_rd_le16(tk16 + 10u))));

    ppk[0] = (u16)(ppk[0] + rotr16_1((u16)(ppk[5] ^ mc_rd_le16(tk16 + 12u))));
    ppk[1] = (u16)(ppk[1] + rotr16_1((u16)(ppk[0] ^ mc_rd_le16(tk16 + 14u))));
    ppk[2] = (u16)(ppk[2] + rotr16_1(ppk[1]));
    ppk[3] = (u16)(ppk[3] + rotr16_1(ppk[2]));
    ppk[4] = (u16)(ppk[4] + rotr16_1(ppk[3]));
    ppk[5] = (u16)(ppk[5] + rotr16_1(ppk[4]));

    u8 rc4k[16];
    rc4k[0] = (u8)(iv16 >> 8);
    rc4k[1] = (u8)(((iv16 >> 8) | 0x20u) & 0x7Fu);
    rc4k[2] = (u8)(iv16 & 0xFFu);
    rc4k[3] = (u8)(((ppk[5] ^ mc_rd_le16(tk16 + 0u)) >> 1) & 0xFFu);
    for (u32 i = 0u; i < 6u; i++) {
        rc4k[4u + i * 2u]      = (u8)(ppk[i] & 0xFFu);
        rc4k[4u + i * 2u + 1u] = (u8)(ppk[i] >> 8);
    }

    /* RC4 KSA + PRGA decrypt into out_pt (includes trailing 8B Michael + 4B ICV) */
    u8 s[256];
    for (u32 i = 0u; i < 256u; i++) s[i] = (u8)i;
    u8 j = 0u;
    for (u32 i = 0u; i < 256u; i++) {
        j = (u8)(j + s[i] + rc4k[i & 15u]);
        u8 tmp = s[i]; s[i] = s[j]; s[j] = tmp;
    }
    u32 body_len = in_len - 8u;
    u8 ii = 0u;
    j = 0u;
    for (u32 k = 0u; k < body_len; k++) {
        ii = (u8)(ii + 1u);
        j  = (u8)(j + s[ii]);
        u8 tmp = s[ii]; s[ii] = s[j]; s[j] = tmp;
        out_pt[k] = (u8)(in[8u + k] ^ s[(u8)(s[ii] + s[j])]);
    }

    /* Verify 4-byte WEP ICV (CRC-32 over plaintext + 8B Michael MIC) */
    u32 data_mic_len = body_len - 4u;
    if (tkip_crc32(out_pt, data_mic_len) != mc_rd_le32(out_pt + data_mic_len)) return -1;

    /* Verify 8-byte Michael MIC (FromDS: DA=hdr+4, SA=hdr+16; ToDS: DA=hdr+16, SA=hdr+10) */
    u32 pt_len = data_mic_len - 8u;
    u8 ds = (u8)(hdr24[1] & (WLAN_FC1_TODS | WLAN_FC1_FROMDS));
    const u8 *da = (ds == (u8)WLAN_FC1_TODS) ? (hdr24 + 16u) : (hdr24 + 4u);
    const u8 *sa = (ds == (u8)WLAN_FC1_TODS) ? (hdr24 + 10u) : (hdr24 + 16u);
    u8 prio = (hdr24[0] & 0x80u) ? (u8)(hdr24[24] & 0x07u) : 0u;
    u8 calc_mic[8];
    mc_tkip_michael(rx_mic8, da, sa, prio, out_pt, pt_len, calc_mic);
    u32 diff = 0u;
    for (u32 k = 0u; k < 8u; k++) diff |= (u32)(calc_mic[k] ^ out_pt[pt_len + k]);
    return (diff == 0u) ? (i32)pt_len : -1;
}
