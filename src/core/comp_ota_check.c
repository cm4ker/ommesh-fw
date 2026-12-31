/* ============================================================================
 * MeshCore Freestanding C — Companion On-Device OTA Check & Advert Feedback
 * Replaces arch/{arm,rv32,xtensa}/core/companion/comp_ota_check.inc.
 * ============================================================================ */
#include "mc_comp.h"
#include "mc_ota.h"

/* g_ota_chk_ctx (64 bytes):
 *   +0  u32 start_ms
 *   +4  u32 wait_ms
 *   +8  u32 tag
 *   +12 u32 nonce_ctr
 *   +16 u32 adv_start_ms
 *   +20 u8  active       (0=idle, 1=local timer, 2=awaiting LoRa reply, 3=queued)
 *   +21 u8  pending_res
 *   +22 u8  rptr_pub0
 *   +23 u8  adv_armed
 *   +24 u8  secret32[32]
 *   +56 u8  _pad[8]
 */
typedef struct {
    u32 start_ms;
    u32 wait_ms;
    u32 tag;
    u32 nonce_ctr;
    u32 adv_start_ms;
    u8  active;
    u8  pending_res;
    u8  rptr_pub0;
    u8  adv_armed;
    u8  secret32[32];
    u8  _pad[8];
} OtaChkCtx;

_Static_assert(sizeof(OtaChkCtx) == 64, "OtaChkCtx size");

static const u8 k_mcrs_board_map[11] = {
    5, 5, 4, 7, 9, 10, 3, 1, 2, 6, 8
};

static inline OtaChkCtx *ota_ctx(void) {
    return (OtaChkCtx *)g_ota_chk_ctx;
}

void mc_companion_note_advert(const NodeState *node) {
    OtaChkCtx *ctx = ota_ctx();
    g_ui_adv_feedback = 1u;
    ctx->adv_armed = 1u;
    ctx->adv_start_ms = node ? node->uptime_ms : 0u;
    g_comp_ts_dirty = 1u;
}

u32 mc_companion_ota_check_poll(NodeState *node) {
    if (!node) return 0u;
    u32 now = node->uptime_ms;
    OtaChkCtx *ctx = ota_ctx();
    u32 changed = 0u;

    /* 1. Auto-clear g_ui_adv_feedback after 2500 ms */
    if (g_ui_adv_feedback == 0u) {
        ctx->adv_armed = 0u;
    } else if (ctx->adv_armed == 0u) {
        ctx->adv_armed = 1u;
        ctx->adv_start_ms = now;
    } else if ((now - ctx->adv_start_ms) >= 2500u) {
        g_ui_adv_feedback = 0u;
        ctx->adv_armed = 0u;
        changed = 1u;
    }

    /* 2. Check pending OTA check timer */
    if ((ctx->active == 1u || ctx->active == 2u) && (now - ctx->start_ms) >= ctx->wait_ms) {
        ctx->active = 0u;
        g_ui_ota_chk = ctx->pending_res;
        changed = 1u;
    }

    if (changed) g_comp_ts_dirty = 1u;
    return changed;
}

static void arm_local_result(NodeState *node, OtaChkCtx *ctx, u8 res) {
    u8 *src = (u8 *)mc_weak_ptr(g_ui_ota_src);
    if (src) src[0] = 0u;
    ctx->start_ms    = node->uptime_ms;
    ctx->wait_ms     = 600u;
    ctx->pending_res = res;
    ctx->active      = 1u;
}

u32 mc_companion_ota_check_trigger(NodeState *node, void *ota_sess, Packet *out_pkt) {
    if (!node) return 0u;
    OtaChkCtx *ctx = ota_ctx();

    g_ui_ota_chk = OTA_CHK_CHECKING;
    g_comp_ts_dirty = 1u;

    if (g_comp_ota_policy.root_cnt == 0u) {
        arm_local_result(node, ctx, OTA_CHK_NO_ROOT);
        return 0u;
    }

    /* Find highest-SNR direct (0-hop) Repeater neighbor */
    u32 ncnt = node->neighbor_count;
    if (ncnt > NEIGHBOR_MAX) ncnt = NEIGHBOR_MAX;
    u32 ccnt = g_comp_contact_cnt;
    if (ccnt > COMP_MAX_CONTACTS) ccnt = COMP_MAX_CONTACTS;

    const Neighbor *best_nb = 0;
    const CompContact *best_ct = 0;
    i32 best_snr = -128;

    for (u32 i = 0; i < ncnt; i++) {
        const Neighbor *nb = &node->neighbors[i];
        if (nb->hops != 0u) continue;
        const CompContact *ct = 0;
        for (u32 j = 0; j < ccnt; j++) {
            if (memcmp(nb->pub_key, g_comp_contacts[j].pub_key, 32u) == 0) {
                ct = &g_comp_contacts[j];
                break;
            }
        }
        int is_rptr = ((nb->flags & 0x0Fu) == MC_ADV_TYPE_REPEATER) ||
                      (ct && ct->type == MC_ADV_TYPE_REPEATER);
        if (!is_rptr) continue;
        if (!best_nb || (i32)nb->snr > best_snr) {
            best_snr = (i32)nb->snr;
            best_nb  = nb;
            best_ct  = ct;
        }
    }

    if (!best_nb || !out_pkt) {
        arm_local_result(node, ctx, OTA_CHK_NO_RPTR);
        return 0u;
    }

    if (!mc_ed25519_key_exchange(node->prv_key, best_nb->pub_key, ctx->secret32)) {
        arm_local_result(node, ctx, OTA_CHK_NO_RPTR);
        return 0u;
    }

    u8 *src = (u8 *)mc_weak_ptr(g_ui_ota_src);
    if (src) {
        if (best_ct && best_ct->name[0] != 0u) {
            u32 i = 0;
            while (i < 23u && best_ct->name[i] != 0u) {
                src[i] = best_ct->name[i];
                i++;
            }
            src[i] = 0u;
        } else {
            cmp_fmt_short_hex(best_nb->pub_key, src);
        }
    }

    u8 plain[40];
    memset(plain, 0, sizeof(plain));

    /* Deterministic 4B tag = SHA256(nonce_ctr || uptime_ms || self_pub32)[0..3] */
    ctx->nonce_ctr++;
    u8 seed[40];
    mc_wr_le32(seed + 0u, ctx->nonce_ctr);
    mc_wr_le32(seed + 4u, node->uptime_ms);
    memcpy(seed + 8u, node->pub_key, 32u);
    u8 hash[32];
    mc_sha256(seed, 40u, hash);
    u32 tag = mc_rd_le32(hash);
    if (tag == 0u) tag = 1u;
    ctx->tag = tag;

    mc_wr_le32(plain + 0u, tag);
    plain[4] = (u8)ANON_REQ_TYPE_FW_QUERY;
    plain[5] = 0u; /* reply_path_len = 0 (direct 0-hop) */

    u32 max_file = 163840u;
    u32 got_meta = 0u;
    if (ota_sess && mc_ota_handle_req) {
        u8 info[64];
        u32 ilen = mc_ota_handle_req(ota_sess, REQ_TYPE_OTA_INFO, 0, 0u, info, 64u);
        if (ilen >= 26u) {
            const u8 *tail = info + ilen - 20u;
            plain[6] = tail[12];
            plain[7] = tail[13];
            memcpy(plain + 8u,  tail + 14u, 4u);
            memcpy(plain + 12u, tail + 0u,  12u);
            u32 cap = mc_rd_le32(info + 1u);
            if (cap != 0u && cap < max_file) max_file = cap;
            u32 bid = node->board_id;
            if (cap != 0u && (bid == BOARD_PROMICRO || bid == BOARD_T114 ||
                              bid == BOARD_T096 || bid == BOARD_MESHPOCKET)) {
                u32 cap23 = mc_udiv32(cap * 2u, 3u);
                if (max_file > cap23) max_file = cap23;
                u32 rlen = mc_rd_le32(tail + 0u);
                if (rlen != 0u) {
                    u32 arun = (rlen + 4095u) & ~4095u;
                    u32 floor_img = (arun > 16384u) ? (arun - 16384u) : 0u;
                    u32 room = (cap > floor_img) ? (cap - floor_img) : 0u;
                    if (room != 0u && max_file > room) max_file = room;
                }
            }
            got_meta = 1u;
        }
    }
    if (!got_meta) {
        u32 bid = node->board_id;
        plain[6] = (bid <= 10u) ? k_mcrs_board_map[bid] : 5u;
        plain[7] = MCEP_ROLE_COMPANION;
    }

    plain[24] = (u8)((g_cli_prefs.fw_channel & 1u) | 0x80u); /* FRESH | channel */
    if (g_comp_ota_policy.owner_cnt > 0u && g_comp_ota_policy.owners) {
        memcpy(plain + 25u, g_comp_ota_policy.owners, 8u);
    }
    mc_wr_le32(plain + 33u, max_file);
    plain[37] = FWSHARE_CAP_RAW; /* FW_QUERY raw capability */

    memset(out_pkt, 0, 12u);
    u32 enc_len = mc_encrypt_then_mac(ctx->secret32, out_pkt->payload + 33u, plain, 38u);
    if (enc_len == 0u) {
        arm_local_result(node, ctx, OTA_CHK_NO_RPTR);
        return 0u;
    }
    out_pkt->payload_len = (u16)(enc_len + 33u);
    out_pkt->header      = (u8)((MC_PT_ANON_REQ << 2) | MC_ROUTE_DIRECT);
    out_pkt->path_len    = 0u;
    out_pkt->payload[0]  = best_nb->pub_key[0];
    ctx->rptr_pub0       = best_nb->pub_key[0];
    memcpy(out_pkt->payload + 1u, node->pub_key, 32u);

    cmp_mark_own_pkt(node, out_pkt);
    node->flags |= NODE_FLAG_TX_PENDING;

    out_pkt->fw_kind = ANON_REQ_TYPE_FW_QUERY;
    ctx->wait_ms = mc_fwpull_wait_ms(&node->radio, out_pkt->payload_len + 2u, 0u, g_cli_prefs.af_x1000);
    ctx->pending_res = OTA_CHK_NO_REPLY;
    ctx->active = 3u;
    return 1u;
}

void mc_companion_ota_check_tx_result(u32 now_ms, u32 sent) {
    OtaChkCtx *ctx = ota_ctx();
    if (ctx->active != 3u) return;
    ctx->start_ms = now_ms;
    ctx->active = sent ? 2u : 1u;
    if (!sent) ctx->wait_ms = 0u;
}

u32 mc_companion_ota_check_rx(NodeState *node, const Packet *pkt) {
    if (!node || !pkt) return 0u;
    OtaChkCtx *ctx = ota_ctx();
    if (ctx->active != 2u) return 0u;

    u32 ptype = (pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK;
    if (ptype != MC_PT_RESPONSE) return 0u;
    u32 plen = pkt->payload_len;
    if (plen < 20u || plen > MC_MAX_PACKET_PAYLOAD) return 0u;
    if (pkt->payload[0] != node->pub_key[0]) return 0u;
    if (pkt->payload[1] != ctx->rptr_pub0) return 0u;

    u8 plain[184];
    i32 dlen = mc_mac_then_decrypt(ctx->secret32, plain, pkt->payload + 2u, plen - 2u);
    if (dlen < 5) return 0u;
    if (mc_rd_le32(plain) != ctx->tag) return 0u;

    ctx->active = 0u;
    u8 status = plain[4];
    u8 res;
    if (status == 0u) { /* READY */
        if (dlen < 18) {
            res = OTA_CHK_UNAVAIL;
        } else if (mc_rd_le32(plain + 5u) > 163840u) {
            res = OTA_CHK_TOO_LARGE;
        } else {
            u8 *ver = (u8 *)mc_weak_ptr(g_ui_ota_ver);
            if (ver) {
                u32 vlen = plain[17];
                u32 avail = (u32)(dlen - 18);
                if (vlen > avail) vlen = avail;
                if (vlen > 31u)   vlen = 31u;
                memcpy(ver, plain + 18u, vlen);
                ver[vlen] = 0u;
            }
            res = OTA_CHK_AVAILABLE;
        }
    } else if (status == 1u) {
        res = OTA_CHK_FETCHING;
    } else if (status == 2u) {
        res = OTA_CHK_UP_TO_DATE;
    } else if (status == 6u) {
        res = OTA_CHK_TOO_LARGE;
    } else {
        res = OTA_CHK_UNAVAIL;
    }

    g_ui_ota_chk = res;
    g_comp_ts_dirty = 1u;
    return 1u;
}
