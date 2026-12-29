/* ============================================================================
 * MeshCore Shared Freestanding C — BLE SMP LESC Passkey Pairing & Bond Table
 * - 20-round LESC Passkey pairing (P-256 ECDH, f4/f5/f6, DHKey Check)
 * - 4-slot Bond Table with IRK RPA resolution & LRU/oldest eviction
 * - Exponential lockout backoff after 3 failed pairings: 60s -> 120s -> 3600s
 * ============================================================================ */
#include "mc_ble.h"

#define SMP_STAGE_CHECK   4u
#define SMP_STAGE_ID_INFO 6u
#define SMP_STAGE_ID_ADDR 7u

#define SMP_ERR_DHKEY_CHECK_FAIL 0x0Bu

static u32 is_all_zero16(const u8 p[16]) {
    u32 acc = 0;
    for (u32 i = 0; i < 16u; i++) acc |= p[i];
    return (acc == 0u) ? 1u : 0u;
}

/* Called from the S3 HCI bridge (assembly); no shared header prototype needed. */
i32 mc_ble_bond_touch(BleHost *h, i32 idx);
u32 mc_ble_smp_precompute(BleHost *h);
u32 mc_ble_smp_key_ready(void);

/* ============================================================================
 * 4-Slot Bond Table (LRU) & IRK RPA Resolution
 * ============================================================================ */
u32 mc_ble_add_bond(BleHost *h, u8 addr_type, const u8 *addr6_air,
                    const u8 *ltk16, const u8 *irk16) {
    u32 irk_zero = irk16 ? is_all_zero16(irk16) : 1u;
    u32 slot = BLE_MAX_BONDS;

    /* 1. Update matching peer in place (by addr, non-zero IRK, or LTK) */
    for (u32 i = 0; i < (u32)BLE_MAX_BONDS; i++) {
        BleBond *b = &h->bonds[i];
        if (!b->valid) {
            if (slot == BLE_MAX_BONDS) slot = i;
            continue;
        }
        if ((b->addr_type == addr_type && ble_ct_memeq(b->addr, addr6_air, 6u)) ||
            (!irk_zero && !is_all_zero16(b->irk) && ble_ct_memeq(b->irk, irk16, 16u)) ||
            ble_ct_memeq(b->ltk, ltk16, 16u)) {
            slot = i;
            break;
        }
    }

    /* 2. Full table -> evict the least recently used slot 0, shift down */
    if (slot == BLE_MAX_BONDS) {
        for (u32 i = 0; i + 1u < (u32)BLE_MAX_BONDS; i++) {
            h->bonds[i] = h->bonds[i + 1u];
        }
        slot = BLE_MAX_BONDS - 1u;
    }

    BleBond *dst = &h->bonds[slot];
    dst->valid         = 1u;
    dst->addr_type     = addr_type & 1u;
    memcpy(dst->addr, addr6_air, 6u);
    memcpy(dst->ltk,  ltk16, 16u);
    if (irk16) memcpy(dst->irk, irk16, 16u);
    else       memset(dst->irk, 0, 16u);
    dst->authenticated = 1u;
    dst->bonded        = 1u;
#if defined(ARCH_XTENSA)
    /* A replacement (including re-pairing in place) never inherits consent. */
    dst->notify = 0u;
    h->notify_bond = 0u;
#endif

    /* A new or re-paired peer is the most recently used one */
    slot = (u32)mc_ble_bond_touch(h, (i32)slot);

    u32 cnt = 0;
    for (u32 i = 0; i < (u32)BLE_MAX_BONDS; i++) {
        if (h->bonds[i].valid) cnt++;
    }
    h->bond_count = (u8)cnt;
    h->smp_last_bond_idx = (u8)slot;
    return slot;
}

/* LRU order: slot 0 is the least recently used bond and is the one evicted
 * when the table is full. Move a bond that was just used (re-encryption with
 * its LTK, or a re-pairing) behind the last valid slot and return its new
 * index. A second phone, a PC or a browser can no longer push out the phone
 * that reconnects every day. */
i32 mc_ble_bond_touch(BleHost *h, i32 idx) {
    if (idx < 0 || idx >= (i32)BLE_MAX_BONDS || !h->bonds[idx].valid) return idx;
    u32 last = (u32)idx;
    for (u32 i = (u32)idx + 1u; i < (u32)BLE_MAX_BONDS; i++) {
        if (h->bonds[i].valid) last = i;
    }
    if (last == (u32)idx) return idx;
#if defined(ARCH_XTENSA)
    h->notify_bond = 0u;
#endif
    BleBond tmp = h->bonds[idx];
    for (u32 i = (u32)idx; i < last; i++) h->bonds[i] = h->bonds[i + 1u];
    h->bonds[last] = tmp;
    return (i32)last;
}

void mc_ble_bond_store(BleHost *h, u8 kind, const u8 *addr6_air,
                       const u8 *ltk16, const u8 *irk16) {
    (void)mc_ble_add_bond(h, kind, addr6_air, ltk16, irk16);
}

static i32 ble_match_rpa_impl(const BleHost *h, const u8 *addr6_air) {
    for (u32 i = 0; i < (u32)BLE_MAX_BONDS; i++) {
        const BleBond *b = &h->bonds[i];
        if (!b->valid) continue;
        if (ble_ct_memeq(b->addr, addr6_air, 6u)) return (i32)i;
        if (!is_all_zero16(b->irk) && mc_ble_rpa_resolves(b->irk, addr6_air)) return (i32)i;
    }
    return -1;
}

i32 mc_ble_match_rpa(const BleHost *h, const u8 *addr6_air) {
    return ble_match_rpa_impl(h, addr6_air);
}

i32 mc_ble_find_bond(const BleHost *h, u8 addr_type, const u8 *addr6_air) {
    for (u32 i = 0; i < (u32)BLE_MAX_BONDS; i++) {
        const BleBond *b = &h->bonds[i];
        if (b->valid && b->addr_type == addr_type && ble_ct_memeq(b->addr, addr6_air, 6u)) {
            return (i32)i;
        }
    }
    if (addr_type == 1u) return ble_match_rpa_impl(h, addr6_air);
    return -1;
}

void mc_ble_set_peer_addr(BleHost *h, u8 kind, const u8 *addr6_air) {
    h->peer_addr_type = kind & 1u;
    memcpy(h->peer_addr, addr6_air, 6u);
    h->keyed = (ble_match_rpa_impl(h, addr6_air) >= 0) ? 1u : 0u;
}

/* ============================================================================
 * SMP LESC Passkey Pairing State Machine + Lockout Backoff
 * ============================================================================ */
extern u32 g_ui_ble_pin __attribute__((weak));

static u32 s_smp_random_pin;

static inline u32 smp_passkey(const BleHost *h) {
    return (h->passkey == BLE_PIN_RANDOM) ? s_smp_random_pin : h->passkey;
}

/* 0..999999 without modulo bias; the UI modal already shows g_ui_ble_pin */
static void smp_new_random_pin(BleHost *h) {
    u8 r[4];
    u32 v;
    do {
        ble_prng_bytes(h, r, sizeof(r));
        v = mc_rd_le32(r) & 0xFFFFFu;
    } while (v > 999999u);
    s_smp_random_pin = v;
    u32 *ui = (u32 *)mc_weak_ptr((void *)&g_ui_ble_pin);
    if (ui) *ui = v;
}

static u32 smp_locked_out(const BleHost *h, u32 now_ms) {
    if (h->smp_fail_count < 3u) return 0u;
    u32 left = h->lockout_until_ms - now_ms;    /* an expired deadline wraps to a huge value */
    return (left != 0u && left <= (u32)BLE_LOCKOUT_MAX_MS) ? 1u : 0u;
}

static void smp_record_fail(BleHost *h, u32 now_ms) {
    if (h->smp_fail_count < 255u) h->smp_fail_count++;
    if (h->smp_fail_count >= 3u) {
        u32 shift = h->smp_fail_count - 3u;
        if (shift > 6u) shift = 6u;
        u32 wait = (u32)BLE_LOCKOUT_BASE_MS << shift;
        if (wait > (u32)BLE_LOCKOUT_MAX_MS) wait = (u32)BLE_LOCKOUT_MAX_MS;
        if (h->passkey == BLE_PIN_RANDOM) wait = (u32)BLE_LOCKOUT_RANDOM_MS;
        h->lockout_until_ms = now_ms + wait;
    }
}

static u32 smp_fail_rsp(BleHost *h, u8 reason, u8 *rsp, u32 rsp_cap) {
    h->smp_stage = (u8)SMP_STAGE_IDLE;
    if (rsp_cap < 2u) return 0u;
    rsp[0] = (u8)SMP_OP_PAIRING_FAILED;
    rsp[1] = reason;
    return 2u;
}

static inline u8 *smp_pub_x_ptr(BleHost *h) {
    return h->smp_pub;
}

static inline u32 smp_wants_bond(const BleHost *h) {
    return (h->smp_req[2] & 1u) ? 1u : 0u;
}

/* Pre-computed ephemeral P-256 key pair. On the S3 the SMP handler runs inside
 * the controller's VHCI callback, so a key generation there freezes the link
 * layer kernel and the BLE/Wi-Fi TDM for a whole scalar multiplication at
 * 40-80 MHz. The HAL calls mc_ble_smp_precompute() while not advertising and
 * not connected; PUBLIC_KEY then runs only the ECDH. The pair is used for one
 * pairing attempt and then discarded. Without a pre-computed pair the handler
 * generates one inline, as before. */
static u8 s_pre_priv[32];
static u8 s_pre_pub[64];
static u8 s_pre_ready;

u32 mc_ble_smp_precompute(BleHost *h) {
    if (s_pre_ready) return 1u;
    u8 priv[32];
    do {
        ble_prng_bytes(h, priv, 32u);
        priv[0] &= 0x7Fu;
    } while (!mc_p256_pubkey(priv, s_pre_pub));
    memcpy(s_pre_priv, priv, 32u);
    memset(priv, 0, sizeof(priv));
    s_pre_ready = 1u;
    return 1u;
}

u32 mc_ble_smp_key_ready(void) {
    return s_pre_ready;
}

u32 mc_ble_handle_smp(BleHost *h, u32 now_ms, const u8 *req, u32 req_len, u8 *rsp, u32 rsp_cap) {
    if (req_len == 0u) return 0u;
    u8 op = req[0];
    u32 exp_len;
    switch (op) {
        case SMP_OP_PAIRING_REQ:
        case SMP_OP_PAIRING_RSP:     exp_len = 7u;  break;
        case SMP_OP_PAIRING_CONFIRM:
        case SMP_OP_PAIRING_RANDOM:
        case SMP_OP_DHKEY_CHECK:
        case SMP_OP_ID_INFO:         exp_len = 17u; break;
        case SMP_OP_PAIRING_FAILED:
        case SMP_OP_KEYPRESS:        exp_len = 2u;  break;
        case SMP_OP_ID_ADDR:         exp_len = 8u;  break;
        case SMP_OP_PUBLIC_KEY:      exp_len = 65u; break;
        default: return smp_fail_rsp(h, (u8)SMP_ERR_CMD_NOT_SUPP, rsp, rsp_cap);
    }
    if (req_len != exp_len) return smp_fail_rsp(h, (u8)SMP_ERR_INVALID_PARAMS, rsp, rsp_cap);

    if (op == (u8)SMP_OP_PAIRING_FAILED) {
        if (h->smp_stage >= (u8)SMP_STAGE_RANDOM ||
            (h->smp_stage == (u8)SMP_STAGE_CONFIRM && h->smp_round > 0u)) {
            smp_record_fail(h, now_ms);
        }
        h->smp_stage = (u8)SMP_STAGE_IDLE;
        return 0u;
    }
    if (op == (u8)SMP_OP_KEYPRESS) return 0u;

    /* ---- 0x01 PAIRING_REQ ---- */
    if (op == (u8)SMP_OP_PAIRING_REQ) {
        if (h->smp_stage != (u8)SMP_STAGE_IDLE) {
            /* The central abandoned the previous attempt (its SMP timer expired,
             * or it gave up after the DHKey check without sending its keys) and
             * starts over on the same link. Restart instead of failing every new
             * request until a disconnect. An abort in the middle of the passkey
             * rounds still counts as a failed attempt for the lockout. */
            if ((h->smp_stage >= (u8)SMP_STAGE_RANDOM && h->smp_stage <= SMP_STAGE_CHECK) ||
                (h->smp_stage == (u8)SMP_STAGE_CONFIRM && h->smp_round > 0u)) {
                smp_record_fail(h, now_ms);
            }
            h->smp_stage = (u8)SMP_STAGE_IDLE;
            h->smp_round = 0u;
        }
        if (smp_locked_out(h, now_ms)) {
            return smp_fail_rsp(h, (u8)SMP_ERR_REPEATED_ATTEMPTS, rsp, rsp_cap);
        }
        u8 io = req[1], oob = req[2], auth = req[3], ksz = req[4];
        if (ksz < 7u || ksz > 16u) return smp_fail_rsp(h, (u8)SMP_ERR_INVALID_PARAMS, rsp, rsp_cap);
        if ((auth & 0x08u) == 0u)  return smp_fail_rsp(h, (u8)SMP_ERR_AUTH_REQ, rsp, rsp_cap);
        if (ksz < 16u)             return smp_fail_rsp(h, (u8)SMP_ERR_ENC_KEY_SIZE, rsp, rsp_cap);
        if (oob != 0u)             return smp_fail_rsp(h, (u8)SMP_ERR_OOB_UNAVAIL, rsp, rsp_cap);
        if (io != 0x02u && io != 0x04u) return smp_fail_rsp(h, (u8)SMP_ERR_AUTH_REQ, rsp, rsp_cap);

        if (h->passkey == BLE_PIN_RANDOM) smp_new_random_pin(h);
        memcpy(h->smp_req, req + 1u, 6u);
        h->smp_rsp[0] = 0x00u; /* DisplayOnly */
        h->smp_rsp[1] = 0x00u; /* OOB = 0 */
        h->smp_rsp[2] = 0x0Du; /* Bonding | MITM | SC */
        h->smp_rsp[3] = 16u;
        h->smp_rsp[4] = req[5] & 0x02u;
        /* A responder using a fixed Public BD_ADDR (local_addr_type == 0) does not
         * distribute a responder IRK/Identity Address after encryption. */
        h->smp_rsp[5] = (h->local_addr_type == 0u) ? 0u : (u8)(req[6] & 0x02u);
        memset(h->smp_peer_irk, 0, 16u);
        h->smp_flags = (u8)((auth & 1u) | ((req[5] & 2u) ? 2u : 0u) | ((h->smp_rsp[5] & 2u) ? 4u : 0u));
        h->smp_peer_id_kind  = h->peer_addr_type;
        memcpy(h->smp_peer_id_addr, h->peer_addr, 6u);
        h->smp_last_bond_idx = 0xFFu;
        h->smp_stage = (u8)SMP_STAGE_PUBKEY;
        if (rsp_cap < 7u) return 0u;
        rsp[0] = (u8)SMP_OP_PAIRING_RSP;
        memcpy(rsp + 1u, h->smp_rsp, 6u);
        return 7u;
    }

    /* ---- 0x0C PUBLIC_KEY ---- */
    if (op == (u8)SMP_OP_PUBLIC_KEY) {
        if (h->smp_stage != (u8)SMP_STAGE_PUBKEY) {
            return smp_fail_rsp(h, (u8)SMP_ERR_UNSPECIFIED, rsp, rsp_cap);
        }
        u8 peer_pub_be[64], priv[32], pub_be[64];
        ble_flip_copy(peer_pub_be,        req + 1u,  32u);
        ble_flip_copy(peer_pub_be + 32u,  req + 33u, 32u);

        if (s_pre_ready) {
            memcpy(priv, s_pre_priv, 32u);
            memcpy(pub_be, s_pre_pub, 64u);
            memset(s_pre_priv, 0, sizeof(s_pre_priv));
            s_pre_ready = 0u;
        } else {
            do {
                ble_prng_bytes(h, priv, 32u);
                priv[0] &= 0x7Fu;
            } while (!mc_p256_pubkey(priv, pub_be));
        }

        if (!mc_p256_ecdh(priv, peer_pub_be, h->smp_dhkey)) {
            smp_record_fail(h, now_ms);
            return smp_fail_rsp(h, SMP_ERR_DHKEY_CHECK_FAIL, rsp, rsp_cap);
        }
        memcpy(h->smp_priv, priv, 32u);
        memcpy(h->smp_pub,  pub_be, 64u);
        memcpy(h->smp_peer_x, peer_pub_be, 32u);
        h->smp_stage = (u8)SMP_STAGE_CONFIRM;
        h->smp_round = 0u;

        if (rsp_cap < 65u) return 0u;
        rsp[0] = (u8)SMP_OP_PUBLIC_KEY;
        ble_flip_copy(rsp + 1u,  pub_be,       32u);
        ble_flip_copy(rsp + 33u, pub_be + 32u, 32u);
        return 65u;
    }

    /* ---- 0x03 PAIRING_CONFIRM ---- */
    if (op == (u8)SMP_OP_PAIRING_CONFIRM) {
        if (h->smp_stage != (u8)SMP_STAGE_CONFIRM) {
            return smp_fail_rsp(h, (u8)SMP_ERR_UNSPECIFIED, rsp, rsp_cap);
        }
        ble_flip_copy(h->smp_confirm, req + 1u, 16u);
        ble_prng_bytes(h, h->smp_nonce, 16u);
        u8 z = (u8)(0x80u | ((smp_passkey(h) >> h->smp_round) & 1u));
        u8 our_c[16];
        mc_ble_f4(smp_pub_x_ptr(h), h->smp_peer_x, h->smp_nonce, z, our_c);
        h->smp_stage = (u8)SMP_STAGE_RANDOM;
        if (rsp_cap < 17u) return 0u;
        rsp[0] = (u8)SMP_OP_PAIRING_CONFIRM;
        ble_flip_copy(rsp + 1u, our_c, 16u);
        return 17u;
    }

    /* ---- 0x04 PAIRING_RANDOM ---- */
    if (op == (u8)SMP_OP_PAIRING_RANDOM) {
        if (h->smp_stage != (u8)SMP_STAGE_RANDOM) {
            return smp_fail_rsp(h, (u8)SMP_ERR_UNSPECIFIED, rsp, rsp_cap);
        }
        ble_flip_copy(h->smp_peer_nonce, req + 1u, 16u);
        u8 z = (u8)(0x80u | ((smp_passkey(h) >> h->smp_round) & 1u));
        u8 exp_c[16];
        mc_ble_f4(h->smp_peer_x, smp_pub_x_ptr(h), h->smp_peer_nonce, z, exp_c);
        if (!ble_ct_memeq(exp_c, h->smp_confirm, 16u)) {
            smp_record_fail(h, now_ms);
            return smp_fail_rsp(h, (u8)SMP_ERR_CONFIRM_FAIL, rsp, rsp_cap);
        }
        h->smp_round++;
        h->smp_stage = (h->smp_round == 20u) ? SMP_STAGE_CHECK : (u8)SMP_STAGE_CONFIRM;
        if (rsp_cap < 17u) return 0u;
        rsp[0] = (u8)SMP_OP_PAIRING_RANDOM;
        ble_flip_copy(rsp + 1u, h->smp_nonce, 16u);
        return 17u;
    }

    /* ---- 0x0D DHKEY_CHECK ---- */
    if (op == (u8)SMP_OP_DHKEY_CHECK) {
        if (h->smp_stage != SMP_STAGE_CHECK) {
            return smp_fail_rsp(h, (u8)SMP_ERR_UNSPECIFIED, rsp, rsp_cap);
        }
        h->ltk_fresh = 0u;
        u8 a1[7], a2[7], mackey[16], ltk_be[16], r16[16], ioc[3], exp_ea[16], rx_ea[16], eb[16];
        a1[0] = h->peer_addr_type;
        ble_flip_copy(a1 + 1u, h->peer_addr, 6u);
        a2[0] = h->local_addr_type;
        ble_flip_copy(a2 + 1u, h->local_addr, 6u);

        mc_ble_f5(h->smp_dhkey, h->smp_peer_nonce, h->smp_nonce, a1, a2, mackey, ltk_be);
        ble_flip_copy(h->smp_ltk, ltk_be, 16u);
        memcpy(h->smp_mackey, mackey, 16u);
        memset(r16, 0, 12u);
        mc_wr_be32(r16 + 12u, smp_passkey(h));

        ioc[0] = h->smp_req[2]; ioc[1] = h->smp_req[1]; ioc[2] = h->smp_req[0];
        mc_ble_f6(mackey, h->smp_peer_nonce, h->smp_nonce, r16, ioc, a1, a2, exp_ea);
        ble_flip_copy(rx_ea, req + 1u, 16u);
        if (!ble_ct_memeq(rx_ea, exp_ea, 16u)) {
            smp_record_fail(h, now_ms);
            return smp_fail_rsp(h, SMP_ERR_DHKEY_CHECK_FAIL, rsp, rsp_cap);
        }

        ioc[0] = h->smp_rsp[2]; ioc[1] = h->smp_rsp[1]; ioc[2] = h->smp_rsp[0];
        mc_ble_f6(mackey, h->smp_nonce, h->smp_peer_nonce, r16, ioc, a2, a1, eb);

        /* The peer knows the PIN, but the link is still in the clear: access opens when the
         * link layer reports that encryption with this key is on. */
        h->ltk_fresh        = 1u;
        h->keyed            = 1u;
        h->smp_fail_count   = 0u;
        h->lockout_until_ms = 0u;

        if ((h->smp_rsp[4] & 0x02u) != 0u) {
            h->smp_stage = SMP_STAGE_ID_INFO;
        } else {
            if (smp_wants_bond(h)) {
                (void)mc_ble_add_bond(h, h->peer_addr_type, h->peer_addr, h->smp_ltk, h->smp_peer_irk);
            }
            h->smp_stage = (u8)SMP_STAGE_IDLE;
        }

        if (rsp_cap < 17u) return 0u;
        rsp[0] = (u8)SMP_OP_DHKEY_CHECK;
        ble_flip_copy(rsp + 1u, eb, 16u);
        return 17u;
    }

    /* ---- 0x08 IDENTITY_INFO ---- */
    if (op == (u8)SMP_OP_ID_INFO) {
        if (h->smp_stage != SMP_STAGE_ID_INFO) {
            return smp_fail_rsp(h, (u8)SMP_ERR_UNSPECIFIED, rsp, rsp_cap);
        }
        memcpy(h->smp_peer_irk, req + 1u, 16u);
        h->smp_stage = SMP_STAGE_ID_ADDR;
        return 0u;
    }

    /* ---- 0x09 IDENTITY_ADDR_INFO ---- */
    if (op == (u8)SMP_OP_ID_ADDR) {
        if (h->smp_stage != SMP_STAGE_ID_ADDR) {
            return smp_fail_rsp(h, (u8)SMP_ERR_UNSPECIFIED, rsp, rsp_cap);
        }
        if (req[1] > 1u) return smp_fail_rsp(h, (u8)SMP_ERR_INVALID_PARAMS, rsp, rsp_cap);
        h->smp_peer_id_kind = req[1];
        memcpy(h->smp_peer_id_addr, req + 2u, 6u);
        if (smp_wants_bond(h)) {
            (void)mc_ble_add_bond(h, req[1], req + 2u, h->smp_ltk, h->smp_peer_irk);
        }
        h->smp_stage = (u8)SMP_STAGE_IDLE;
        return 0u;
    }

    return smp_fail_rsp(h, (u8)SMP_ERR_UNSPECIFIED, rsp, rsp_cap);
}
