/* ============================================================================
 * MeshCore Freestanding C — Companion Over-The-Air RX Decryption & Auto-ACK
 * Replaces arch/{arm,rv32,xtensa}/core/companion/comp_rx.inc.
 * ============================================================================ */
#include "mc_comp.h"
#include "mc_alerts.h"
#include "mc_spooler.h"

extern void mc_spool_pkt_hash8(u8 ptype, const u8 *raw_payload, u32 raw_len, u8 out8[8]) __attribute__((weak));
extern void mc_mcsp_client_note_delivered_pkt(McspClient *cli, const u8 pkt_hash8[8], u32 spool_seq) __attribute__((weak));
extern u32  mc_mcsp_client_is_delivered_pkt(const McspClient *cli, const u8 pkt_hash8[8]) __attribute__((weak));
extern void mc_mcsp_client_note_delivered_dm(McspClient *cli, const u8 sender_pub6[6],
                                             u8 txt_type, u32 sender_ts,
                                             const u8 *text, u32 text_len, u32 spool_seq) __attribute__((weak));
extern u32  mc_mcsp_client_is_delivered_dm(const McspClient *cli, const u8 sender_pub6[6],
                                           u8 txt_type, u32 sender_ts,
                                           const u8 *text, u32 text_len) __attribute__((weak));
extern u32  mc_mcsp_client_handle_resp(McspClient *cli, NodeState *node,
                                       const u8 peer_pub32[32],
                                       const u8 *plain, u32 dec_len, u32 now_ms) __attribute__((weak));
extern void mc_mcsp_client_note_rx_path(McspClient *cli, u8 rx_hdr, u8 rx_path_len,
                                        const u8 *rx_path) __attribute__((weak));
extern McspClient g_mcsp_client __attribute__((weak));

typedef struct {
    u8           secret32[32];
    u8           peer_pub32[32];
    u8           plain[184];
    u8           peer_name[32];
    CompContact *slot;
} RxPeerCtx;

/* Use the first eight bytes of the attempt-zero ACK digest as a bounded
 * admission history. No message bodies or additional peer records are kept. */
static u8 plain_history[8][8];
static u8 plain_count, plain_next;

static void rx_text_digest(const RxPeerCtx *rc, u32 len, const u8 *pub, u8 *out) {
    u8 ctx[108];
    mc_sha256_init(ctx);
    mc_sha256_update(ctx, rc->plain, len);
    mc_sha256_update(ctx, pub, 32u);
    mc_sha256_final(ctx, out);
}

static i32 rx_decrypt_peer_dg(const NodeState *node, const Packet *pkt,
                              RxPeerCtx *rc, i32 min_dec_len) {
    u32 plen = pkt->payload_len;
    if (plen < 20u) return 0;
    if (pkt->payload[0] != node->pub_key[0]) return 0;

    u8 src_hash = pkt->payload[1];
    u32 ccnt = g_comp_contact_cnt;
    if (ccnt > COMP_MAX_CONTACTS) ccnt = COMP_MAX_CONTACTS;
    u32 ncnt = node->neighbor_count;
    if (ncnt > NEIGHBOR_MAX) ncnt = NEIGHBOR_MAX;

    for (u32 i = 0; i < ccnt + ncnt; i++) {
        const u8 *cand_pub;
        CompContact *slot = 0;
        if (i < ccnt) {
            slot = &g_comp_contacts[i];
            cand_pub = slot->pub_key;
        } else {
            cand_pub = node->neighbors[i - ccnt].pub_key;
        }
        if (cand_pub[0] != src_hash) continue;

        u32 nz = 0;
        for (u32 k = 0; k < 32u; k++) nz |= cand_pub[k];
        if (nz == 0u) continue; /* v1.19 (#3639): skip empty/all-zero pub_key */

        memcpy(rc->peer_pub32, cand_pub, 32u);
        if (!mc_ed25519_key_exchange(node->prv_key, rc->peer_pub32, rc->secret32)) continue;
        i32 dlen = mc_mac_then_decrypt(rc->secret32, rc->plain, pkt->payload + 2u, plen - 2u);
        if (dlen < min_dec_len) continue;

        rc->slot = slot;
        if (slot && slot->name[0] != 0u) {
            memcpy(rc->peer_name, slot->name, 32u);
        } else {
            cmp_fmt_short_hex(rc->peer_pub32, rc->peer_name);
        }
        return dlen;
    }
    /* Fallback: active MCSP public catchup peer even if not yet in g_comp_contacts */
    {
        McspClient *mcli = (McspClient *)mc_weak_ptr(&g_mcsp_client);
        if (mcli && (mcli->active || mcli->tx_state != MCSP_TX_IDLE) &&
            mcli->peer_pub32[0] == src_hash) {
            memcpy(rc->peer_pub32, mcli->peer_pub32, 32u);
            if (mc_ed25519_key_exchange(node->prv_key, rc->peer_pub32, rc->secret32)) {
                i32 dlen = mc_mac_then_decrypt(rc->secret32, rc->plain, pkt->payload + 2u, plen - 2u);
                if (dlen >= min_dec_len) {
                    rc->slot = 0;
                    cmp_fmt_short_hex(rc->peer_pub32, rc->peer_name);
                    return dlen;
                }
            }
        }
    }
    return 0;
}

#define PATH_STICKINESS_SECS    10u

static void rx_build_return_pkt(NodeState *node, const Packet *rx_pkt,
                                const RxPeerCtx *rc, Packet *out_ack_pkt,
                                u8 extra_type, const u8 *extra_ptr, u32 extra_len,
                                u32 force_flood_ack) {
    if (!out_ack_pkt) return;
    memset(out_ack_pkt, 0, 12u);

    u8 route = rx_pkt->header & MC_PH_ROUTE_MASK;
    int try_path = (route <= 1u && rc->slot != 0);
    if (try_path && extra_type == MC_PT_ACK) {
        if ((rx_pkt->path_len & MC_PATH_HASH_COUNT_MASK) == 0u) try_path = 0;
    }
    if (try_path) {
        u32 valid = 0;
        u32 pbytes = cmp_path_bytes(rx_pkt->path_len, &valid);
        if (valid && pbytes + extra_len + 2u <= 160u) {
            u8 pbuf[164];
            pbuf[0] = rx_pkt->path_len;
            if (pbytes > 0u) memcpy(pbuf + 1u, rx_pkt->path, pbytes);
            pbuf[1u + pbytes] = extra_type;
            if (extra_len > 0u) memcpy(pbuf + 2u + pbytes, extra_ptr, extra_len);

            out_ack_pkt->header = (u8)((MC_PT_PATH << 2) | MC_ROUTE_FLOOD);
            out_ack_pkt->payload[0] = rc->peer_pub32[0];
            out_ack_pkt->payload[1] = node->pub_key[0];
            u32 elen = mc_encrypt_then_mac(rc->secret32, out_ack_pkt->payload + 2u,
                                           pbuf, 2u + pbytes + extra_len);
            out_ack_pkt->payload_len = (u16)(elen + 2u);
            mc_companion_apply_flood_scope(out_ack_pkt);
            cmp_mark_own_pkt(node, out_ack_pkt);
            return;
        }
    }

    if (extra_type == MC_PT_ACK) {
        out_ack_pkt->header = (u8)(MC_PT_ACK << 2);
        out_ack_pkt->payload_len = (u16)extra_len;
        if (extra_len > 0u) memcpy(out_ack_pkt->payload, extra_ptr, extra_len);
    } else {
        out_ack_pkt->header = (u8)(MC_PT_RESPONSE << 2);
        out_ack_pkt->payload[0] = rc->peer_pub32[0];
        out_ack_pkt->payload[1] = node->pub_key[0];
        u32 elen = mc_encrypt_then_mac(rc->secret32, out_ack_pkt->payload + 2u,
                                       extra_ptr, extra_len);
        out_ack_pkt->payload_len = (u16)(elen + 2u);
    }

    /* PR #3260: when a DM arrives as a retry (attempt > 0), flood the ACK so
     * asymmetric/broken reverse paths still deliver confirmation to the sender. */
    int direct = 0;
    if (!(extra_type == MC_PT_ACK && force_flood_ack != 0u) &&
        rc->slot && rc->slot->out_path_len != OUT_PATH_UNKNOWN) {
        u32 valid = 0;
        u32 pbytes = cmp_path_bytes(rc->slot->out_path_len, &valid);
        if (valid) {
            out_ack_pkt->header |= MC_ROUTE_DIRECT;
            out_ack_pkt->path_len = rc->slot->out_path_len;
            if (pbytes > 0u) memcpy(out_ack_pkt->path, rc->slot->out_path, pbytes);
            direct = 1;
        }
    }
    if (!direct) {
        out_ack_pkt->header |= MC_ROUTE_FLOOD;
        out_ack_pkt->path_len = 0u;
        mc_companion_apply_flood_scope(out_ack_pkt);
    }
    cmp_mark_own_pkt(node, out_ack_pkt);
}

static void rx_build_reciprocal_path(NodeState *node, const Packet *rx_pkt,
                                     const CompContact *slot, const u8 *secret32,
                                     Packet *out_path_pkt, u32 delay_ms) {
    if (!node || !rx_pkt || !slot || !secret32 || !out_path_pkt) return;
    if (slot->out_path_len == OUT_PATH_UNKNOWN) return;

    u32 in_valid = 0u, out_valid = 0u;
    u32 in_bytes  = cmp_path_bytes(rx_pkt->path_len, &in_valid);
    u32 out_bytes = cmp_path_bytes(slot->out_path_len, &out_valid);
    if (!in_valid || !out_valid || in_bytes + 6u > 160u) return;

    u8 pbuf[164];
    pbuf[0] = rx_pkt->path_len;
    if (in_bytes > 0u) memcpy(pbuf + 1u, rx_pkt->path, in_bytes);
    pbuf[1u + in_bytes] = 0xFFu; /* dummy extra_type (Mesh::createPathReturn) */
    u32 uniq = node->uptime_ms ^ (node->rtc_sec * 2654435761u) ^ (node->rx_count << 16);
    mc_wr_le32(pbuf + 2u + in_bytes, uniq);

    memset(out_path_pkt, 0, PKT_OFF_PATH);
    out_path_pkt->header = (u8)((MC_PT_PATH << 2) | MC_ROUTE_DIRECT);
    out_path_pkt->path_len = slot->out_path_len;
    if (out_bytes > 0u) memcpy(out_path_pkt->path, slot->out_path, out_bytes);
    out_path_pkt->payload[0] = slot->pub_key[0];
    out_path_pkt->payload[1] = node->pub_key[0];
    u32 elen = mc_encrypt_then_mac(secret32, out_path_pkt->payload + 2u, pbuf, 6u + in_bytes);
    out_path_pkt->payload_len = (u16)(elen + 2u);
    cmp_mark_own_pkt(node, out_path_pkt);
    g_comp_ack_delay_ms = delay_ms;
}

static u32 emit_ack_match(const NodeState *node, u32 ack_crc, u8 *out_push,
                          u8 *out_pfx6, u32 *out_matched) {
    u32 sent_ms = 0u;
    u8 pfx6[6];
    memset(pfx6, 0, sizeof(pfx6));
    if (out_matched) *out_matched = 0u;
    if (mc_comp_txq_tracked_ack_pending(&g_comp_txq, ack_crc)) return 0u;

    u32 ok = 0u;
    if (mc_ack_table_match_ex) {
        ok = mc_ack_table_match_ex(0, ack_crc, &sent_ms, pfx6);
    } else if (mc_ack_table_match) {
        u8 tmp32[32];
        memset(tmp32, 0, sizeof(tmp32));
        ok = mc_ack_table_match(0, ack_crc, &sent_ms, tmp32);
        memcpy(pfx6, tmp32, 6u);
    }
    if (ok != 1u) return 0u;
    if (out_matched) *out_matched = 1u;
    if (out_pfx6) memcpy(out_pfx6, pfx6, 6u);

#if defined(ARCH_XTENSA)
    if (mc_flood_guard_check) {
        mc_flood_guard_check(g_comp_fg_state, 2u, node->uptime_ms, pfx6, 0u);
    }
#endif
    if (!out_push) return 0u;
    u32 rtt = node->uptime_ms - sent_ms;
    out_push[0] = COMP_FRAME_OUT;
    out_push[1] = 9u;
    out_push[2] = 0u;
    out_push[3] = PUSH_CODE_SEND_CONFIRMED;
    mc_wr_le32(out_push + 4u, ack_crc);
    mc_wr_le32(out_push + 8u, rtt);
    return 12u;
}

static u32 handle_rx_ack(NodeState *node, const Packet *pkt, u32 ack_crc,
                         u8 *out_push_frame, Packet *out_ack_pkt) {
    u8 pfx6[6];
    u32 matched = 0u;
    u32 plen = emit_ack_match(node, ack_crc, out_push_frame, pfx6, &matched);
    if (matched) {
        /* Upstream PR #3903: test flood route BEFORE marking do-not-retransmit */
        u8 route = pkt->header & MC_PH_ROUTE_MASK;
        if (route == MC_ROUTE_FLOOD || route == MC_ROUTE_TRANSPORT_FLOOD) {
            u8 peer_pub32[32];
            CompContact *slot = 0;
            if (cmp_lookup_peer_slot(node, pfx6, 6u, peer_pub32, 0, &slot) == 1 &&
                slot && slot->out_path_len != OUT_PATH_UNKNOWN) {
                u8 secret32[32];
                if (mc_ed25519_key_exchange(node->prv_key, slot->pub_key, secret32)) {
                    rx_build_reciprocal_path(node, pkt, slot, secret32, out_ack_pkt, 3000u);
                }
            }
        }
        g_comp_rx_consumed = 1u;
    }
    return plen;
}

static u32 emit_msg_waiting(u8 *out_push);

static u32 handle_resp_data(NodeState *node, const Packet *pkt, const RxPeerCtx *rc,
                            const u8 *data, u32 dlen, u8 *out_push) {
    McspClient *mcli = (McspClient *)mc_weak_ptr(&g_mcsp_client);
    if (dlen >= 6u && mcli && mc_mcsp_client_handle_resp) {
        u32 prev_q = g_msgq_count;
        if (mc_mcsp_client_handle_resp(mcli, node, rc->peer_pub32,
                                       data, dlen, node ? node->uptime_ms : 0u)) {
            if (pkt && mc_mcsp_client_note_rx_path) {
                mc_mcsp_client_note_rx_path(mcli, pkt->header, pkt->path_len, pkt->path);
            }
            if (g_msgq_count > prev_q) return emit_msg_waiting(out_push);
            return 0u; /* Consumed (or dropped as stale MCSP) before LOGIN/STATUS */
        }
    }
    if (!out_push || dlen < 4u) return 0u;
    u32 tag4 = mc_rd_le32(data);
    u32 pfx4 = mc_rd_le32(rc->peer_pub32);

    /* 1. Pending login */
    if (g_comp_pending_login != 0u && g_comp_pending_login == pfx4) {
        g_comp_pending_login = 0u;
        if (dlen >= 6u && data[4] == 'O' && data[5] == 'K') {
            cmp_conn_upsert(rc->peer_pub32, 1u);
            out_push[0] = COMP_FRAME_OUT;
            out_push[1] = 8u;
            out_push[2] = 0u;
            out_push[3] = PUSH_CODE_LOGIN_SUCCESS;
            out_push[4] = 0u;
            memcpy(out_push + 5u, rc->peer_pub32, 6u);
            return 11u;
        }
        if (dlen >= 5u && data[4] == 0u) { /* RESP_SERVER_LOGIN_OK */
            cmp_conn_upsert(rc->peer_pub32, 1u);
            out_push[0] = COMP_FRAME_OUT;
            out_push[1] = 14u;
            out_push[2] = 0u;
            out_push[3] = PUSH_CODE_LOGIN_SUCCESS;
            out_push[4] = (dlen >= 7u) ? data[6] : 0u;
            memcpy(out_push + 5u, rc->peer_pub32, 6u);
            mc_wr_le32(out_push + 11u, tag4);
            out_push[15] = (dlen >= 8u)  ? data[7]  : 0u;
            out_push[16] = (dlen >= 13u) ? data[12] : 0u;
            return 17u;
        }
        out_push[0] = COMP_FRAME_OUT;
        out_push[1] = 8u;
        out_push[2] = 0u;
        out_push[3] = PUSH_CODE_LOGIN_FAIL;
        out_push[4] = 0u;
        memcpy(out_push + 5u, rc->peer_pub32, 6u);
        return 11u;
    }

    /* 2. Pending status or telemetry */
    if (dlen >= 5u) {
        u8 push_code = 0u;
        if (g_comp_pending_status != 0u && g_comp_pending_status == pfx4) {
            g_comp_pending_status = 0u;
            push_code = PUSH_CODE_STATUS_RESPONSE;
        } else if (g_comp_pending_telem != 0u && g_comp_pending_telem == tag4) {
            g_comp_pending_telem = 0u;
            push_code = PUSH_CODE_TELEM_RESP;
        }
        if (push_code != 0u) {
            u32 tail = dlen - 4u;
            if (tail > 168u) tail = 168u;
            out_push[0] = COMP_FRAME_OUT;
            out_push[1] = (u8)(tail + 8u);
            out_push[2] = 0u;
            out_push[3] = push_code;
            out_push[4] = 0u;
            memcpy(out_push + 5u, rc->peer_pub32, 6u);
            memcpy(out_push + 11u, data + 4u, tail);
            return tail + 11u;
        }
    }

    if (g_comp_pending_req == tag4) g_comp_pending_req = 0u;

    /* 3. Binary response fallback */
    u32 n = (dlen > 174u) ? 174u : dlen;
    out_push[0] = COMP_FRAME_OUT;
    out_push[1] = (u8)(n + 2u);
    out_push[2] = 0u;
    out_push[3] = PUSH_CODE_BINARY_RESPONSE;
    out_push[4] = 0u;
    memcpy(out_push + 5u, data, n);
    return n + 5u;
}

static u32 emit_msg_waiting(u8 *out_push) {
    if (!out_push) return 0u;
    out_push[0] = COMP_FRAME_OUT;
    out_push[1] = 1u;
    out_push[2] = 0u;
    out_push[3] = PUSH_CODE_MSG_WAITING;
    return 4u;
}

/* A local routed packet is marked seen before companion admission. If the
 * direct inbox rejects it, drop only this packet's own hash so a retry after
 * draining the queue can be admitted instead of silently deduplicated. */
static void rx_unsee_rejected_local(NodeState *node, const Packet *pkt) {
    u8 hash8[MC_MAX_HASH_SIZE];
    mc_mesh_dedup_hash(pkt, hash8);
    mc_seen_remove(&node->seen, hash8);
}

u32 mc_companion_rx_packet(NodeState *node, const Packet *pkt,
                           u8 *out_push_frame, Packet *out_ack_pkt) {
    if (out_ack_pkt) out_ack_pkt->payload_len = 0u;
    g_comp_ack_delay_ms = 200u;
    g_comp_rx_consumed  = 0u;
    mc_companion_init_channels();

    u8 ptype = (u8)((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);

    /* Offer packet to Network Time Sync engine first */
    if (mc_timesync_rx_packet) {
        u32 tr = mc_timesync_rx_packet(node, pkt);
        if (tr != 0u) {
            if (tr == 2u) g_comp_ts_dirty = 1u;
            if (ptype == MC_PT_RESPONSE || ptype == MC_PT_PATH) return 0u;
        }
    }

    RxPeerCtx rc;
    u8 msg_body[184];

    if (ptype == MC_PT_GRP_DATA) {
        u32 plen = pkt->payload_len;
        if (plen < 19u) return 0u;
        u8 ch_hash = pkt->payload[0];
        for (u32 i = 0; i < COMP_MAX_CHANNELS; i++) {
            CompChannel *ch = &g_comp_channels[i];
            if (!ch->used || ch->hash != ch_hash) continue;
            i32 dlen = mc_mac_then_decrypt(ch->secret, rc.plain, pkt->payload + 1u, plen - 1u);
            if (dlen < 3) continue;
            u8 data_len = rc.plain[2];
            if ((u32)data_len > (u32)(dlen - 3) || data_len > MAX_CHANNEL_DATA_LENGTH) continue;
            msg_body[0] = RESP_CODE_CHANNEL_DATA_RECV;
            msg_body[1] = (u8)pkt->snr;
            msg_body[2] = 0u;
            msg_body[3] = 0u;
            msg_body[4] = (u8)i;
            msg_body[5] = ((pkt->header & MC_PH_ROUTE_MASK) <= 1u) ? pkt->path_len : 0xFFu;
            memcpy(msg_body + 6u, rc.plain, (u32)data_len + 3u);
            if (!mc_companion_push_msg(msg_body, (u32)data_len + 9u)) return 0u;
            return emit_msg_waiting(out_push_frame);
        }
        return 0u;
    }

    if (ptype == MC_PT_GRP_TXT) {
        u32 plen = pkt->payload_len;
        if (plen < 19u) return 0u;
        u8 ch_hash = pkt->payload[0];
        for (u32 i = 0; i < COMP_MAX_CHANNELS; i++) {
            CompChannel *ch = &g_comp_channels[i];
            if (!ch->used || ch->hash != ch_hash) continue;
            i32 dlen = mc_mac_then_decrypt(ch->secret, rc.plain, pkt->payload + 1u, plen - 1u);
            if (dlen < 5) continue;
            if ((rc.plain[4] >> 2) != 0u) continue;

            u32 pos = 0;
            if (g_comp_app_ver >= 3u) {
                msg_body[pos++] = RESP_CODE_CHANNEL_MSG_V3;
                msg_body[pos++] = (u8)pkt->snr;
                msg_body[pos++] = 0u;
                msg_body[pos++] = 0u;
            } else {
                msg_body[pos++] = RESP_CODE_CHANNEL_MSG_RX;
            }
            msg_body[pos++] = (u8)i;
            msg_body[pos++] = ((pkt->header & MC_PH_ROUTE_MASK) <= 1u) ? pkt->path_len : 0xFFu;
            msg_body[pos++] = 0u;
            memcpy(msg_body + pos, rc.plain, 4u);
            pos += 4u;

            u32 tpos = 5u;
            while (tpos < (u32)dlen && pos < COMP_MAX_FRAME_SIZE && rc.plain[tpos] != 0u) {
                msg_body[pos++] = rc.plain[tpos++];
            }
            if (!mc_companion_push_msg(msg_body, pos)) return 0u;
            {
                McspClient *mcli = (McspClient *)mc_weak_ptr(&g_mcsp_client);
                if (mcli && mc_spool_pkt_hash8 && mc_mcsp_client_note_delivered_pkt) {
                    u8 h8[8];
                    mc_spool_pkt_hash8(MC_PT_GRP_TXT, pkt->payload, pkt->payload_len, h8);
                    mc_mcsp_client_note_delivered_pkt(mcli, h8, 0u);
                }
            }
#ifdef MC_ALERT_FEATURE
            if (mc_alert_group(node, rc.plain + 5u, tpos - 5u, 1u) && mc_alert_config[1])
                mc_alert_queue_mark_latest();
#endif
            u32 ts = node->rtc_sec ? node->rtc_sec : mc_rd_le32(rc.plain);
            mc_companion_record_ui_msg(ts, ch->name, rc.plain + 5u, tpos - 5u);
            return emit_msg_waiting(out_push_frame);
        }
        return 0u;
    }

    if (ptype == MC_PT_TXT_MSG) {
        i32 dlen = rx_decrypt_peer_dg(node, pkt, &rc, 5);
        if (dlen < 5) return 0u;
        g_comp_rx_consumed = 1u;
        u32 sender_ts = mc_rd_le32(rc.plain);
        u8  txt_type  = (u8)(rc.plain[4] >> 2);
        u32 is_retry  = ((rc.plain[4] & 3u) != 0u) ? 1u : 0u;

        if (txt_type == MC_TXT_TYPE_PEER_DATA) {
            if (dlen < 8) return 0u;
            u16 app_id = mc_rd_le16(rc.plain + 5u);
            if (app_id == 0u) return 0u;
            u8 pay_len = rc.plain[7];
            if (pay_len > MCEP_MAX_PEER_DATA_LEN || (i32)(pay_len + 8u) > dlen) return 0u;
            u8 ext_attempt = ((i32)(pay_len + 8u) < dlen) ? rc.plain[8u + pay_len] : 0u;
            if (rc.slot) cmp_touch_contact(rc.slot, node->rtc_sec);

            u32 is_dup = 0u;
            if (mc_flood_guard_peer_is_seen) {
                is_dup = mc_flood_guard_peer_is_seen(g_comp_fg_state, rc.peer_pub32,
                                                     sender_ts, app_id, rc.plain + 8u, pay_len);
            }
            if (!is_dup) {
                msg_body[0] = MCEP_OPCODE;
                msg_body[1] = MCEP_SUB_SYNC_PEER_DATA;
                msg_body[2] = (u8)pkt->snr;
                memcpy(msg_body + 3u, rc.peer_pub32, 6u);
                msg_body[9] = ((pkt->header & MC_PH_ROUTE_MASK) <= 1u) ? pkt->path_len : 0xFFu;
                memcpy(msg_body + 10u, rc.plain, 4u);
                memcpy(msg_body + 14u, rc.plain + 5u, (u32)pay_len + 3u);
                u32 admitted = 0u;
                if (mc_mcep_push_peer_data) {
                    admitted = mc_mcep_push_peer_data(msg_body, (u32)pay_len + 17u);
                } else if (mc_mcep_queue_peer_data) {
                    admitted = mc_mcep_queue_peer_data(msg_body, (u32)pay_len + 17u);
                }
                if (!admitted) {
                    rx_unsee_rejected_local(node, pkt);
                    return 0u;
                }
                if (mc_flood_guard_peer_mark_seen) {
                    mc_flood_guard_peer_mark_seen(g_comp_fg_state, rc.peer_pub32,
                                                  sender_ts, app_id, rc.plain + 8u, pay_len);
                }
            }

            /* Auto-ACK: SHA256(plain[0..8+pay_len] || [ext_attempt] || peer_pub32)[0..4] + [ext_attempt, rand1] */
            u8 sha_ctx[108], hash[32];
            mc_sha256_init(sha_ctx);
            mc_sha256_update(sha_ctx, rc.plain, (u32)pay_len + 8u);
            mc_sha256_update(sha_ctx, &ext_attempt, 1u);
            mc_sha256_update(sha_ctx, rc.peer_pub32, 32u);
            mc_sha256_final(sha_ctx, hash);
            u8 ack6[6];
            memcpy(ack6, hash, 4u);
            ack6[4] = ext_attempt;
            ack6[5] = (u8)(hash[6] ^ (u8)node->uptime_ms ^ (u8)node->rx_count);
            u32 peer_retry = (is_retry != 0u || ext_attempt != 0u) ? 1u : 0u;
            rx_build_return_pkt(node, pkt, &rc, out_ack_pkt, MC_PT_ACK, ack6, 6u, peer_retry);

            if (is_dup || !out_push_frame) return 0u;
            out_push_frame[0] = COMP_FRAME_OUT;
            out_push_frame[1] = 2u;
            out_push_frame[2] = 0u;
            out_push_frame[3] = MCEP_PUSH_OPCODE;
            out_push_frame[4] = MCEP_SUB_PEER_DATA_WAITING;
            return 5u;
        }

        /* Upstream MeshCore v1.18+ BaseChatMesh::onPeerDataRecv / MyMesh::onCLICommandRecv:
         * When TXT_TYPE_CLI_COMMAND arrives from a contact with Remote CLI permission
         * (flags & 0x10), execute it locally and reply with TXT_TYPE_CLI_DATA (no ACK,
         * no local inbox push). Unauthorized senders fall through to the app inbox. */
        if (txt_type == MC_TXT_TYPE_CLI_COMMAND && rc.slot &&
            (rc.slot->flags & MC_CONTACT_FLAG_REMOTE_CLI) != 0u) {
            u32 cmd_len = 0u;
            while (5u + cmd_len < (u32)dlen && rc.plain[5u + cmd_len] != 0u) cmd_len++;
            /* A recorded or retried command must not run twice, not even after a reboot. */
            if (!mc_cli_ts_plausible(node, sender_ts) ||
                !cmp_rcli_accept(rc.peer_pub32, sender_ts)) return 0u;
            u32 tag = (cmd_len > 4u && rc.plain[7] == '|') ? 3u : 0u; /* "NN|" app prefix */
            if (mc_str_starts(rc.plain + 5u + tag, cmd_len - tag, "get ") == 0u) {
                g_cli_prefs.prefs_dirty = 1u; /* save the new timestamp with the change */
            }
            cmp_conn_upsert(rc.peer_pub32, 1u);
            cmp_touch_contact(rc.slot, node->rtc_sec);

            u8 reply_plain[168];
            u32 rlen = mc_companion_exec_cli(node, rc.plain + 5u, cmd_len,
                                             reply_plain + 5u, 163u, 1u);
            if (rlen > 0u && out_ack_pkt) {
                u32 rts = cmp_unique_ts(node);
                if (rts == sender_ts) rts = cmp_unique_ts(node);
                mc_wr_le32(reply_plain, rts);
                reply_plain[4] = (u8)(MC_TXT_TYPE_CLI_DATA << 2);

                memset(out_ack_pkt, 0, PKT_OFF_PATH);
                out_ack_pkt->header     = (u8)(MC_PT_TXT_MSG << MC_PH_TYPE_SHIFT);
                out_ack_pkt->payload[0] = rc.peer_pub32[0];
                out_ack_pkt->payload[1] = node->pub_key[0];
                u32 elen = mc_encrypt_then_mac(rc.secret32, out_ack_pkt->payload + 2u,
                                               reply_plain, 5u + rlen);
                out_ack_pkt->payload_len = (u16)(elen + 2u);

                int direct = 0;
                if (rc.slot->out_path_len != OUT_PATH_UNKNOWN) {
                    u32 valid = 0u;
                    u32 pbytes = cmp_path_bytes(rc.slot->out_path_len, &valid);
                    if (valid) {
                        out_ack_pkt->header |= MC_ROUTE_DIRECT;
                        out_ack_pkt->path_len = rc.slot->out_path_len;
                        if (pbytes > 0u) memcpy(out_ack_pkt->path, rc.slot->out_path, pbytes);
                        direct = 1;
                    }
                }
                if (!direct) {
                    out_ack_pkt->header |= MC_ROUTE_FLOOD;
                    out_ack_pkt->path_len = 0u;
                    mc_companion_apply_flood_scope(out_ack_pkt);
                }
                cmp_mark_own_pkt(node, out_ack_pkt);
                g_comp_ack_delay_ms = MC_CLI_REPLY_DELAY_MS;
            }
            return 0u;
        }

        u32 text_start;
        if (txt_type == MC_TXT_TYPE_SIGNED_PLAIN) {
            if (dlen < 9) return 0u;
            text_start = 9u;
        } else if (txt_type == MC_TXT_TYPE_PLAIN ||
                   txt_type == MC_TXT_TYPE_CLI_DATA ||
                   txt_type == MC_TXT_TYPE_CLI_COMMAND) {
            text_start = 5u;
        } else {
            return 0u;
        }

        u8 ack_hash[32], plain_key[8];
        if (txt_type == MC_TXT_TYPE_PLAIN) {
            u32 end = text_start;
            while (end < (u32)dlen && rc.plain[end]) end++;
            /* Extended attempts are stored after the text terminator. */
            if (end + 1u < (u32)dlen && rc.plain[end + 1u] > 3u) is_retry = 1u;
            u8 type_attempt = rc.plain[4];
            rc.plain[4] &= 0xFCu;
            rx_text_digest(&rc, end, rc.peer_pub32, ack_hash);
            memcpy(plain_key, ack_hash, sizeof(plain_key));
            rc.plain[4] = type_attempt;
            if (is_retry && (type_attempt & 3u)) rx_text_digest(&rc, end, rc.peer_pub32, ack_hash);
            /* Same sender, time and text = the same message, also with attempt number 0: it may
             * be a recording. Confirm it again, but do not show it twice. */
            for (u32 i = 0u; i < plain_count; i++) {
                if (memcmp(plain_history[i], plain_key, sizeof(plain_key)) != 0) continue;
                rx_build_return_pkt(node, pkt, &rc, out_ack_pkt, MC_PT_ACK, ack_hash, 4u, is_retry);
                return 0u;
            }
        }

        u32 pos = 0;
        if (g_comp_app_ver >= 3u) {
            msg_body[pos++] = RESP_CODE_CONTACT_MSG_V3;
            msg_body[pos++] = (u8)pkt->snr;
            msg_body[pos++] = 0u;
            msg_body[pos++] = 0u;
        } else {
            msg_body[pos++] = RESP_CODE_CONTACT_MSG_RX;
        }
        memcpy(msg_body + pos, rc.peer_pub32, 6u);
        pos += 6u;
        msg_body[pos++] = ((pkt->header & MC_PH_ROUTE_MASK) <= 1u) ? pkt->path_len : 0xFFu;
        msg_body[pos++] = txt_type;
        memcpy(msg_body + pos, rc.plain, 4u);
        pos += 4u;
        if (text_start == 9u) {
            memcpy(msg_body + pos, rc.plain + 5u, 4u);
            pos += 4u;
        }
        u32 tend = text_start;
        while (tend < (u32)dlen && pos < COMP_MAX_FRAME_SIZE && rc.plain[tend] != 0u) {
            msg_body[pos++] = rc.plain[tend++];
        }
        if (!mc_companion_push_msg(msg_body, pos)) {
            rx_unsee_rejected_local(node, pkt);
            return 0u;
        }
        {
            McspClient *mcli = (McspClient *)mc_weak_ptr(&g_mcsp_client);
            if (mcli && mc_spool_pkt_hash8 && mc_mcsp_client_note_delivered_pkt) {
                u8 h8[8];
                mc_spool_pkt_hash8(MC_PT_TXT_MSG, pkt->payload, pkt->payload_len, h8);
                mc_mcsp_client_note_delivered_pkt(mcli, h8, 0u);
                if (txt_type == MC_TXT_TYPE_PLAIN && mc_mcsp_client_note_delivered_dm) {
                    mc_mcsp_client_note_delivered_dm(mcli, rc.peer_pub32, txt_type,
                                                     sender_ts, rc.plain + text_start,
                                                     tend - text_start, 0u);
                }
            }
        }

        if (txt_type == MC_TXT_TYPE_PLAIN || txt_type == MC_TXT_TYPE_SIGNED_PLAIN) {
#ifdef MC_ALERT_FEATURE
            u32 audible;
            if (txt_type == MC_TXT_TYPE_SIGNED_PLAIN || (rc.slot && rc.slot->type == MC_ADV_TYPE_ROOM))
                audible = mc_alert_group(node, rc.plain + text_start, tend - text_start, 0u);
            else
                audible = mc_alert_for_peer(node, rc.peer_pub32);
            if (audible && mc_alert_config[1]) mc_alert_queue_mark_latest();
#endif
            if (rc.slot) cmp_touch_contact(rc.slot, node->rtc_sec);
            u32 ts = node->rtc_sec ? node->rtc_sec : sender_ts;
            mc_companion_record_ui_msg(ts, rc.peer_name, rc.plain + text_start, tend - text_start);

            if (txt_type == MC_TXT_TYPE_PLAIN) {
                memcpy(plain_history[plain_next], plain_key, sizeof(plain_key));
                plain_next = (plain_next + 1u) & 7u;
                if (plain_count < 8u) plain_count++;
            } else {
                rx_text_digest(&rc, tend, node->pub_key, ack_hash);
            }
            rx_build_return_pkt(node, pkt, &rc, out_ack_pkt, MC_PT_ACK, ack_hash, 4u, is_retry);
        }
        return emit_msg_waiting(out_push_frame);
    }

    if (ptype == MC_PT_ADVERT) {
        if (pkt->payload_len < 101u) return 0u;
        /* Upstream PR #3946: ignore adverts with ADV_TYPE_NONE (0) */
        if ((pkt->payload[100] & 0x0Fu) == MC_ADV_TYPE_NONE) return 0u;
        int manual_push = 0;
        /* The path counts relays. Limit 1 means direct only, 0 is unlimited. */
        u32 too_far = g_comp_autoadd_hops != 0u &&
                      (pkt->path_len & MC_PATH_HASH_COUNT_MASK) >= g_comp_autoadd_hops;
        if (too_far || (g_comp_manual_add & 1u)) {
            u8 tmp_pub[32];
            if (cmp_lookup_peer_slot(node, pkt->payload, 32u, tmp_pub, 0, 0) != 1) {
                u8 adv_type = pkt->payload[100] & 0x0Fu;
                u8 mask = 0u;
                if (adv_type == 1u) mask = 2u;
                else if (adv_type == 2u) mask = 4u;
                else if (adv_type == 3u) mask = 8u;
                else if (adv_type == 4u) mask = 16u;
                if (too_far || mask == 0u || (g_comp_autoadd_cfg & mask) == 0u) manual_push = 1;
            }
        }

        /* Manual discovery needs the raw advert even without a contact slot. */
        if (!manual_push) {
            u8 err = mc_companion_upsert_advert(node, pkt);
            if (err) {
                if (err != ERR_CODE_TABLE_FULL || !out_push_frame) return 0u;
                out_push_frame[0] = COMP_FRAME_OUT;
                out_push_frame[1] = 1u;
                out_push_frame[2] = 0u;
                out_push_frame[3] = PUSH_CODE_CONTACTS_FULL;
                return 4u;
            }
        }

        /* A rejected auto-add must not evict an accepted route. */
        u32 valid = 0;
        cmp_path_bytes(pkt->path_len, &valid);
        if (valid) {
            cmp_adv_path_save(pkt->payload, pkt->path_len, node->rtc_sec, pkt->path);
        }

        Packet canon = *pkt;
        canon.header = (u8)((MC_PT_ADVERT << 2) | MC_ROUTE_FLOOD);
        canon.tc0 = 0u;
        canon.tc1 = 0u;
        u8 raw_adv[256];
        i32 rlen = mc_packet_encode(&canon, raw_adv);
        if (rlen > 0) cmp_blob_put(pkt->payload, raw_adv, (u32)rlen);

        if (manual_push) {
            if (!out_push_frame) return 0u;
            memset(out_push_frame, 0, 151u);
            out_push_frame[0] = COMP_FRAME_OUT;
            out_push_frame[1] = 148u;
            out_push_frame[2] = 0u;
            out_push_frame[3] = PUSH_CODE_NEW_ADVERT;
            memcpy(out_push_frame + 4u, pkt->payload, 32u);
            u8 flags = pkt->payload[100];
            out_push_frame[36] = flags & 0x0Fu;
            out_push_frame[38] = OUT_PATH_UNKNOWN;
            memcpy(out_push_frame + 135u, pkt->payload + 32u, 4u);
            mc_wr_le32(out_push_frame + 147u, node->rtc_sec);

            u32 off = 101u;
            u32 plen = pkt->payload_len;
            if (flags & MC_ADV_LATLON_MASK) {
                if (off + 8u <= plen) {
                    memcpy(out_push_frame + 139u, pkt->payload + off, 8u);
                    off += 8u;
                } else {
                    return 151u;
                }
            }
            if (flags & MC_ADV_FEAT1_MASK) off += 2u;
            if (flags & MC_ADV_FEAT2_MASK) off += 2u;
            if (flags & MC_ADV_NAME_MASK) {
                u32 i = 0;
                while (off < plen && i < 31u && pkt->payload[off] != 0u) {
                    out_push_frame[103u + i++] = pkt->payload[off++];
                }
            }
            return 151u;
        }

        if (!out_push_frame) return 0u;
        out_push_frame[0] = COMP_FRAME_OUT;
        out_push_frame[1] = 33u;
        out_push_frame[2] = 0u;
        out_push_frame[3] = PUSH_CODE_ADVERT;
        memcpy(out_push_frame + 4u, pkt->payload, 32u);
        return 36u;
    }

    if (ptype == MC_PT_MULTIPART) {
        /* Upstream PR #3573 / Mesh.cpp: unwrap multipart ACK */
        if (pkt->payload_len < 5u || (pkt->payload[0] & 0x0Fu) != MC_PT_ACK) return 0u;
        return handle_rx_ack(node, pkt, mc_rd_le32(pkt->payload + 1u), out_push_frame, out_ack_pkt);
    }

    if (ptype == MC_PT_ACK) {
        if (pkt->payload_len < 4u) return 0u;
        return handle_rx_ack(node, pkt, mc_rd_le32(pkt->payload), out_push_frame, out_ack_pkt);
    }

    if (ptype == MC_PT_REQ) {
        i32 dlen = rx_decrypt_peer_dg(node, pkt, &rc, 5);
        if (dlen < 5) return 0u;
        g_comp_rx_consumed = 1u;
        u8 req_type = rc.plain[4];
        if (req_type == REQ_TYPE_GET_TELEMETRY) {
            u8 mode = g_comp_telem_modes & 3u;
            if (mode == 0u) return 0u;
            if (mode != 2u && (!rc.slot || (rc.slot->flags & MC_CONTACT_FLAG_TELEM_BASE) == 0u)) return 0u;
            if (dlen >= 6 && (rc.plain[5] & 1u) != 0u) return 0u;

            memcpy(msg_body, rc.plain, 4u);
            u32 rlen = 4u + mc_node_telem_lpp(node, msg_body + 4u, 140u);
            if (hal_sensors_poll_lpp) {
                rlen = hal_sensors_poll_lpp(msg_body + 4u, 140u, rlen - 4u) + 4u;
            }
            rx_build_return_pkt(node, pkt, &rc, out_ack_pkt, MC_PT_RESPONSE, msg_body, rlen, 0u);
            return 0u;
        }
        if (req_type == MCEP_OPCODE && dlen >= 6 && rc.plain[5] == MCEP_SUB_INFO && mc_mcep_handle_cmd) {
            memcpy(msg_body, rc.plain, 4u);
            u32 mlen = mc_mcep_handle_cmd(node, rc.plain + 4u, 2u, msg_body + 4u, 120u);
            if (mlen >= 2u && msg_body[4] == MCEP_OPCODE) {
                memmove(msg_body + 4u, msg_body + 5u, mlen - 1u);
                rx_build_return_pkt(node, pkt, &rc, out_ack_pkt, MC_PT_RESPONSE, msg_body, mlen + 3u, 0u);
            }
            return 0u;
        }
        return 0u;
    }

    if (ptype == MC_PT_RESPONSE) {
        if (mc_companion_ota_check_rx(node, pkt)) return 0u;
        i32 dlen = rx_decrypt_peer_dg(node, pkt, &rc, 4);
        if (dlen < 4) return 0u;
        g_comp_rx_consumed = 1u;
        u8 route = pkt->header & MC_PH_ROUTE_MASK;
        if ((route == MC_ROUTE_FLOOD || route == MC_ROUTE_TRANSPORT_FLOOD) &&
            rc.slot && rc.slot->out_path_len != OUT_PATH_UNKNOWN) {
            rx_build_reciprocal_path(node, pkt, rc.slot, rc.secret32, out_ack_pkt, 3000u);
        }
        return handle_resp_data(node, pkt, &rc, rc.plain, (u32)dlen, out_push_frame);
    }

    if (ptype == MC_PT_PATH) {
        i32 dlen = rx_decrypt_peer_dg(node, pkt, &rc, 2);
        if (dlen < 2) return 0u;
        g_comp_rx_consumed = 1u;
        u8 out_plen = rc.plain[0];
        u32 valid = 0;
        u32 out_bytes = cmp_path_bytes(out_plen, &valid);
        if (!valid || out_plen == 0xFFu) return 0u;
        u32 k = 1u + out_bytes;
        if (k >= (u32)dlen) return 0u;
        u8 extra_type = rc.plain[k] & 0x0Fu;

        /* Pending path discovery does NOT overwrite contact out_path */
        if (extra_type == MC_PT_RESPONSE && k + 5u <= (u32)dlen && g_comp_pending_disc != 0u) {
            if (mc_rd_le32(rc.plain + k + 1u) == g_comp_pending_disc) {
                g_comp_pending_disc = 0u;
                if (!out_push_frame) return 0u;
                u32 in_valid = 0;
                u32 in_bytes = cmp_path_bytes(pkt->path_len, &in_valid);
                if (!in_valid) return 0u;
                out_push_frame[0] = COMP_FRAME_OUT;
                out_push_frame[1] = (u8)(out_bytes + in_bytes + 10u);
                out_push_frame[2] = 0u;
                out_push_frame[3] = PUSH_CODE_PATH_DISCOVERY_RESP;
                out_push_frame[4] = 0u;
                memcpy(out_push_frame + 5u, rc.peer_pub32, 6u);
                out_push_frame[11] = out_plen;
                if (out_bytes > 0u) memcpy(out_push_frame + 12u, rc.plain + 1u, out_bytes);
                u32 pos = 12u + out_bytes;
                out_push_frame[pos++] = pkt->path_len;
                if (in_bytes > 0u) {
                    memcpy(out_push_frame + pos, pkt->path, in_bytes);
                    pos += in_bytes;
                }
                return pos;
            }
        }

        u32 path_locked = 0u;
        if (rc.slot) {
            /* Refined PR #2569: 10-second blanket stickiness window protects a freshly
             * accepted path from being clobbered by late-arriving multipath flood copies,
             * while still processing any embedded ACK/RESPONSE below. */
            if (rc.slot->out_path_len != OUT_PATH_UNKNOWN && rc.slot->out_path_ts != 0u &&
                node->rtc_sec >= rc.slot->out_path_ts &&
                (node->rtc_sec - rc.slot->out_path_ts) < PATH_STICKINESS_SECS) {
                path_locked = 1u;
            }
            if (!path_locked) {
                rc.slot->out_path_len = out_plen;
                rc.slot->out_path_ts  = node->rtc_sec ? node->rtc_sec : 1u;
                cmp_touch_contact(rc.slot, node->rtc_sec);
                if (out_bytes > 0u) memcpy(rc.slot->out_path, rc.plain + 1u, out_bytes);
                g_comp_contacts_dirty = 1u;
                u8 route = pkt->header & MC_PH_ROUTE_MASK;
                if (route == MC_ROUTE_FLOOD || route == MC_ROUTE_TRANSPORT_FLOOD) {
                    /* Upstream Mesh.cpp:175-179: send reciprocal return path directly after 500 ms */
                    rx_build_reciprocal_path(node, pkt, rc.slot, rc.secret32, out_ack_pkt, 500u);
                }
            }
        }

        if (extra_type == MC_PT_ACK && k + 5u <= (u32)dlen) {
            return emit_ack_match(node, mc_rd_le32(rc.plain + k + 1u), out_push_frame, 0, 0);
        }
        if (extra_type == MC_PT_RESPONSE && k + 1u < (u32)dlen) {
            return handle_resp_data(node, pkt, &rc, rc.plain + k + 1u, (u32)dlen - (k + 1u), out_push_frame);
        }
        if (!rc.slot || !out_push_frame || path_locked) return 0u;
        out_push_frame[0] = COMP_FRAME_OUT;
        out_push_frame[1] = 33u;
        out_push_frame[2] = 0u;
        out_push_frame[3] = PUSH_CODE_PATH_UPDATED;
        memcpy(out_push_frame + 4u, rc.slot->pub_key, 32u);
        return 36u;
    }

    if (ptype == MC_PT_TRACE) {
        u32 plen = pkt->payload_len;
        if (plen < 9u || !out_push_frame) return 0u;
        u32 hash_bytes = plen - 9u;
        u8  flags      = pkt->payload[8];
        u32 n_snrs     = hash_bytes >> (flags & 3u);
        if (n_snrs > pkt->path_len) n_snrs = pkt->path_len;
        u32 body_len = 13u + hash_bytes + n_snrs;
        if (body_len > COMP_MAX_FRAME_SIZE) return 0u;

        out_push_frame[0] = COMP_FRAME_OUT;
        out_push_frame[1] = (u8)body_len;
        out_push_frame[2] = 0u;
        out_push_frame[3] = PUSH_CODE_TRACE_DATA;
        out_push_frame[4] = 0u;
        out_push_frame[5] = (u8)hash_bytes;
        out_push_frame[6] = flags;
        memcpy(out_push_frame + 7u, pkt->payload, 8u);
        if (hash_bytes > 0u) memcpy(out_push_frame + 15u, pkt->payload + 9u, hash_bytes);
        u32 pos = 15u + hash_bytes;
        if (n_snrs > 0u) {
            memcpy(out_push_frame + pos, pkt->path, n_snrs);
            pos += n_snrs;
        }
        out_push_frame[pos++] = (u8)pkt->snr;
        return pos;
    }

    if (ptype == MC_PT_CONTROL || ptype == MC_PT_RAW_CUSTOM) {
        if (!out_push_frame) return 0u;
        u32 plen = pkt->payload_len;
        if (plen + 4u > COMP_MAX_FRAME_SIZE) return 0u;
        out_push_frame[0] = COMP_FRAME_OUT;
        out_push_frame[1] = (u8)(plen + 4u);
        out_push_frame[2] = 0u;
        out_push_frame[3] = (ptype == MC_PT_CONTROL) ? PUSH_CODE_CONTROL_DATA : PUSH_CODE_RAW_DATA;
        out_push_frame[4] = (u8)pkt->snr;
        out_push_frame[5] = (u8)(-pkt->rssi);
        out_push_frame[6] = (ptype == MC_PT_CONTROL) ? pkt->path_len : 0xFFu;
        if (plen > 0u) memcpy(out_push_frame + 7u, pkt->payload, plen);
        return plen + 7u;
    }

    return 0u;
}

u8 mc_companion_upsert_advert(NodeState *node, const Packet *pkt) {
    u32 plen = pkt->payload_len;
    if (plen < 101u) return ERR_CODE_ILLEGAL_ARG;
    const u8 *pay = pkt->payload;
    /* Upstream PR #3946: ignore adverts with ADV_TYPE_NONE (0) */
    if ((pay[100] & 0x0Fu) == MC_ADV_TYPE_NONE) return ERR_CODE_ILLEGAL_ARG;

    u32 cnt = g_comp_contact_cnt;
    if (cnt > COMP_MAX_CONTACTS) cnt = COMP_MAX_CONTACTS;
    CompContact *slot = 0;
    for (u32 i = 0; i < cnt; i++) {
        if (memcmp(g_comp_contacts[i].pub_key, pay, 32u) == 0) {
            slot = &g_comp_contacts[i];
            break;
        }
    }
    /* Replay guard: an existing contact only accepts newer signed adverts */
    u32 adv_ts = mc_rd_le32(pay + 32u);
    if (slot && adv_ts <= slot->last_advert_ts) return 0u;
    if (!slot) {
        if (cnt >= COMP_MAX_CONTACTS) return ERR_CODE_TABLE_FULL;
        slot = &g_comp_contacts[cnt];
        g_comp_contact_cnt = cnt + 1u;
        memset(slot, 0, sizeof(*slot));
        slot->out_path_len = OUT_PATH_UNKNOWN;
        memcpy(slot->pub_key, pay, 32u);
    }

    u8 flags = pay[100];
    if (mc_timesync_learn_pub) mc_timesync_learn_pub(pay);

    slot->last_advert_ts = adv_ts;
    cmp_touch_contact(slot, node->rtc_sec);
    slot->type           = flags & 0x0Fu;
    g_comp_contacts_dirty = 1u;

    u32 off = 101u;
    if (flags & MC_ADV_LATLON_MASK) {
        if (off + 8u > plen) return 0u;
        slot->out_lat = (i32)mc_rd_le32(pay + off);
        slot->out_lon = (i32)mc_rd_le32(pay + off + 4u);
        off += 8u;
    }
    if (flags & MC_ADV_FEAT1_MASK) off += 2u;
    if (flags & MC_ADV_FEAT2_MASK) off += 2u;
    if (!(flags & MC_ADV_NAME_MASK) || off >= plen) return 0u;

    u32 nlen = 0;
    while (off < plen && nlen < 31u && pay[off] != 0u) {
        slot->name[nlen++] = pay[off++];
    }
    slot->name[nlen] = 0u;
    return 0u;
}

/* ============================================================================
 * MCSP v2.1 Isolated Archived Ingest (NO routing, NO ACK/PATH, NO CLI/timesync)
 * ============================================================================ */
u32 mc_companion_ingest_archived(NodeState *node, u32 spool_seq,
                                 u8 ptype, const u8 *raw, u32 raw_len) {
    if (!node || !raw || raw_len == 0u || raw_len > MC_MAX_PACKET_PAYLOAD) {
        return MCSP_INGEST_CORRUPT;
    }
    if (mc_companion_msgq_free_slots() <= MCSP_LIVE_RESERVE) {
        return MCSP_INGEST_QUEUE_FULL;
    }

    mc_companion_init_channels();
    McspClient *mcli = (McspClient *)mc_weak_ptr(&g_mcsp_client);
    u8 hash8[8];
    memset(hash8, 0, sizeof(hash8));
    if (mc_spool_pkt_hash8) {
        mc_spool_pkt_hash8(ptype, raw, raw_len, hash8);
    }
    if (mcli && mc_mcsp_client_is_delivered_pkt &&
        mc_mcsp_client_is_delivered_pkt(mcli, hash8)) {
        return MCSP_INGEST_DUP;
    }

    u8 plain[184];
    u8 msg_body[184];

    if (ptype == MC_PT_GRP_TXT) {
        if (raw_len < 19u) return MCSP_INGEST_CORRUPT;
        u8 ch_hash = raw[0];
        for (u32 i = 0u; i < COMP_MAX_CHANNELS; i++) {
            CompChannel *ch = &g_comp_channels[i];
            if (!ch->used || ch->hash != ch_hash) continue;
            i32 dlen = mc_mac_then_decrypt(ch->secret, plain, raw + 1u, raw_len - 1u);
            if (dlen < 5) continue;
            if ((plain[4] >> 2) != 0u) return MCSP_INGEST_IGNORED;

            /* Never echo our own outgoing channel messages back as incoming (even after reboot) */
            u32 nlen = 0u;
            while (nlen < 31u && node->node_name[nlen] != 0u) nlen++;
            if (nlen > 0u && (u32)dlen > 5u + nlen + 1u &&
                memcmp(plain + 5u, node->node_name, nlen) == 0 &&
                plain[5u + nlen] == ':' && plain[5u + nlen + 1u] == ' ') {
                if (mcli && mc_mcsp_client_note_delivered_pkt) {
                    mc_mcsp_client_note_delivered_pkt(mcli, hash8, spool_seq);
                }
                return MCSP_INGEST_DUP;
            }

            u32 pos = 0u;
            if (g_comp_app_ver >= 3u) {
                msg_body[pos++] = RESP_CODE_CHANNEL_MSG_V3;
                msg_body[pos++] = 0u; /* archived SNR = 0 */
                msg_body[pos++] = 0u;
                msg_body[pos++] = 0u;
            } else {
                msg_body[pos++] = RESP_CODE_CHANNEL_MSG_RX;
            }
            msg_body[pos++] = (u8)i;
            msg_body[pos++] = 0xFFu;
            msg_body[pos++] = 0u;
            memcpy(msg_body + pos, plain, 4u);
            pos += 4u;
            u32 tpos = 5u;
            while (tpos < (u32)dlen && pos < COMP_MAX_FRAME_SIZE && plain[tpos] != 0u) {
                msg_body[pos++] = plain[tpos++];
            }
            if (!mc_companion_push_msg_ex(msg_body, pos, 1u, spool_seq, hash8)) {
                return MCSP_INGEST_QUEUE_FULL;
            }
            if (mcli && mc_mcsp_client_note_delivered_pkt) {
                mc_mcsp_client_note_delivered_pkt(mcli, hash8, spool_seq);
            }
            return MCSP_INGEST_ACCEPTED;
        }
        return MCSP_INGEST_NO_KEY;
    }

    if (ptype == MC_PT_TXT_MSG) {
        if (raw_len < 20u) return MCSP_INGEST_CORRUPT;
        if (raw[0] != node->pub_key[0]) return MCSP_INGEST_FOREIGN_TAG;

        Packet synth;
        memset(&synth, 0, PKT_OFF_PATH);
        synth.header = (u8)((MC_PT_TXT_MSG << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
        synth.payload_len = (u16)raw_len;
        memcpy(synth.payload, raw, raw_len);

        RxPeerCtx rc;
        i32 dlen = rx_decrypt_peer_dg(node, &synth, &rc, 5);
        if (dlen < 5) {
            /* Incomplete contact table cannot distinguish missing contact from 1/256 collision */
            return MCSP_INGEST_NO_KEY;
        }

        u32 sender_ts = mc_rd_le32(rc.plain);
        u8  txt_type  = (u8)(rc.plain[4] >> 2);
        if (txt_type != MC_TXT_TYPE_PLAIN) {
            /* Pilot strictly admits plain text DM only; CLI / PEER_DATA / SIGNED ignored */
            return MCSP_INGEST_IGNORED;
        }

        u32 tend = 5u;
        while (tend < (u32)dlen && rc.plain[tend] != 0u) tend++;
        u32 text_len = tend - 5u;

        /* Repeat DM dedup (different attempt changes pkt_hash8, same sender_ts+text matches) */
        if (mcli && mc_mcsp_client_is_delivered_dm &&
            mc_mcsp_client_is_delivered_dm(mcli, rc.peer_pub32, txt_type,
                                           sender_ts, rc.plain + 5u, text_len)) {
            return MCSP_INGEST_DUP;
        }

        u32 pos = 0u;
        if (g_comp_app_ver >= 3u) {
            msg_body[pos++] = RESP_CODE_CONTACT_MSG_V3;
            msg_body[pos++] = 0u;
            msg_body[pos++] = 0u;
            msg_body[pos++] = 0u;
        } else {
            msg_body[pos++] = RESP_CODE_CONTACT_MSG_RX;
        }
        memcpy(msg_body + pos, rc.peer_pub32, 6u);
        pos += 6u;
        msg_body[pos++] = 0xFFu;
        msg_body[pos++] = txt_type;
        memcpy(msg_body + pos, rc.plain, 4u);
        pos += 4u;
        for (u32 k = 5u; k < tend && pos < COMP_MAX_FRAME_SIZE; k++) {
            msg_body[pos++] = rc.plain[k];
        }
        if (!mc_companion_push_msg_ex(msg_body, pos, 1u, spool_seq, hash8)) {
            return MCSP_INGEST_QUEUE_FULL;
        }
        if (mcli && mc_mcsp_client_note_delivered_pkt) {
            mc_mcsp_client_note_delivered_pkt(mcli, hash8, spool_seq);
        }
        if (mcli && mc_mcsp_client_note_delivered_dm) {
            mc_mcsp_client_note_delivered_dm(mcli, rc.peer_pub32, txt_type,
                                             sender_ts, rc.plain + 5u, text_len, spool_seq);
        }
        return MCSP_INGEST_ACCEPTED;
    }

    return MCSP_INGEST_IGNORED;
}
