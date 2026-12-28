/* ============================================================================
 * MeshCore Freestanding C — Ultra-Thin Companion MCEP 0x0B MCSP Proxy
 * Zero-heap, Tri-ISA (ARM / RV32 / Xtensa) Direct-to-App sync bridge:
 *  - OP 0x01 SEND_REQ:    encrypts & transmits MCSP frame over LoRa (ANON/REQ,
 *                         cached direct path or flood); matching MC_PT_RESPONSE
 *                         is pushed straight to BLE/USB via 0xE0 0x0B (no msgq!)
 *  - OP 0x02 DECRYPT_DM:  read-only DM decryption via radio prv_key (supports
 *                         1-shot <=171B and 2-chunk 172..180B; zero side effects)
 *  - OP 0x03 LIVE_HASHES: returns 5-byte SHA-256 prefixes of recent live RX/TX
 *                         packets (512-slot ring) for persistent App dedup
 * ============================================================================ */
#include "mc_spooler.h"
#include "mc_comp.h"

extern u32           g_comp_contact_cnt __attribute__((weak));
extern CompContact   g_comp_contacts[COMP_MAX_CONTACTS] __attribute__((weak));
extern Packet        g_comp_tx_pkt __attribute__((weak));
extern McCompTxQueue g_comp_txq __attribute__((weak));
extern u32           mc_comp_txq_non_ack_full(const McCompTxQueue *q) __attribute__((weak));
extern u32           mc_comp_txq_est_timeout_ms(const McCompTxQueue *q, const NodeState *node,
                                                const Packet *pkt) __attribute__((weak));
extern void          mc_packet_hash(const Packet *pkt, u8 *hash8) __attribute__((weak));
extern u32           mc_seen_check_add(SeenTable *tbl, const u8 *hash8) __attribute__((weak));
extern u32           mc_companion_decrypt_dm_ro(const NodeState *node, const u8 *raw, u32 raw_len,
                                                u8 out_pub6[6], u8 *out_txt_type, u32 *out_sender_ts,
                                                u8 *out_text, u32 text_cap, u32 *out_text_len) __attribute__((weak));

McspProxy g_mcsp_proxy;

/* MCEP v4 capability: version 2 = MCEP 0x0B Direct-to-App Proxy */
u32 mc_spool_mcep_client_ready(void) {
    return 2u;
}

void mc_mcsp_proxy_init(McspProxy *p) {
    if (!p) return;
    memset(p, 0, sizeof(*p));
}

static void proxy_pkt_hash5(u8 ptype, const u8 *raw_payload, u32 raw_len, u8 out5[MCSP_INDEX_HASH_LEN]) {
    u8 sha_ctx[108];
    u8 digest[32];
    mc_sha256_init(sha_ctx);
    mc_sha256_update(sha_ctx, &ptype, 1u);
    if (raw_payload && raw_len > 0u) {
        mc_sha256_update(sha_ctx, raw_payload, raw_len);
    }
    mc_sha256_final(sha_ctx, digest);
    memcpy(out5, digest, MCSP_INDEX_HASH_LEN);
}

void mc_mcsp_proxy_note_live_pkt(McspProxy *p, u8 ptype, const u8 *raw_payload, u32 raw_len) {
    if (!p || !raw_payload || raw_len == 0u || raw_len > MC_MAX_PACKET_PAYLOAD) return;
    if (ptype != MC_PT_TXT_MSG && ptype != MC_PT_GRP_TXT) return;
    u32 slot = p->live_seq & (MCSP_LIVE_HASH_CAP - 1u);
    proxy_pkt_hash5(ptype, raw_payload, raw_len, p->live_h5[slot]);
    p->live_seq++;
}

static u32 proxy_reverse_path(u8 path_len, const u8 *in_path, u8 *out_path) {
    u32 hsz = (u32)(path_len >> 6) + 1u;
    if (hsz > 3u) return 0u;
    u32 cnt = (u32)(path_len & MC_PATH_HASH_COUNT_MASK);
    if (cnt * hsz > MC_MAX_PATH_SIZE) return 0u;
    for (u32 i = 0u; i < cnt; i++) {
        memcpy(out_path + i * hsz, in_path + (cnt - 1u - i) * hsz, hsz);
    }
    return 1u;
}

static u32 proxy_copy_contact_path(const u8 peer_pub32[32], u8 *out_plen, u8 *out_path) {
    u32 *ccnt_p = (u32 *)mc_weak_ptr((void *)&g_comp_contact_cnt);
    CompContact *ctbl = (CompContact *)mc_weak_ptr((void *)g_comp_contacts);
    u32 ccnt = ccnt_p ? *ccnt_p : 0u;
    if (ccnt > COMP_MAX_CONTACTS) ccnt = COMP_MAX_CONTACTS;
    for (u32 i = 0u; i < ccnt && ctbl; i++) {
        if (memcmp(ctbl[i].pub_key, peer_pub32, 32u) == 0) {
            u8 pl = ctbl[i].out_path_len;
            if (pl == 0xFFu) return 0u;
            u32 hsz = (u32)(pl >> 6) + 1u;
            u32 cnt = (u32)(pl & MC_PATH_HASH_COUNT_MASK);
            if (hsz > 3u || cnt * hsz > MC_MAX_PATH_SIZE) return 0u;
            *out_plen = pl;
            if (cnt > 0u) memcpy(out_path, ctbl[i].out_path, cnt * hsz);
            return 1u;
        }
    }
    return 0u;
}

static void proxy_record_tag(McspProxy *p, u32 tag, u8 peer_pub0) {
    u32 idx = p->recent_pos & (MCSP_PROXY_TAGS - 1u);
    p->recent_pos++;
    p->recent_tags[idx] = tag;
    p->recent_pub0[idx] = peer_pub0;
}

static u32 proxy_err(u8 *out, u32 out_cap, u8 code) {
    if (!out || out_cap < 2u) return 0u;
    out[0] = RESP_CODE_ERR;
    out[1] = code;
    return 2u;
}

static u32 proxy_handle_send_req(McspProxy *p, NodeState *node,
                                 const u8 *in, u32 in_len, u8 *out, u32 out_cap) {
    /* [0x70][0x0B][0x01][peer_pub32 (32B)][tx_flags (1B)][mcsp_plain (16..140B)] */
    if (in_len < 52u || out_cap < 9u) return proxy_err(out, out_cap, ERR_CODE_ILLEGAL_ARG);
    const u8 *peer_pub32 = in + 3u;
    u8 tx_flags = in[35];
    const u8 *plain = in + 36u;
    u32 plain_len = in_len - 36u;
    if (plain_len < 16u || plain_len > 140u) return proxy_err(out, out_cap, ERR_CODE_ILLEGAL_ARG);
    if ((tx_flags & (u8)~(MCSP_MCEP_SEND_TX_ANON | MCSP_MCEP_SEND_TX_FLOOD)) != 0u) {
        return proxy_err(out, out_cap, ERR_CODE_ILLEGAL_ARG);
    }

    /* Strictly limit proxy TX to MCSP page/ACK opcodes (never arbitrary remote commands) */
    u8 mop = plain[4];
    if (mop != (u8)REQ_TYPE_MCSP_PAGE && mop != (u8)REQ_TYPE_MCSP_ACK) {
        return proxy_err(out, out_cap, ERR_CODE_ILLEGAL_ARG);
    }
    u32 use_anon = ((tx_flags & MCSP_MCEP_SEND_TX_ANON) != 0u && mop == (u8)REQ_TYPE_MCSP_PAGE) ? 1u : 0u;
    u32 force_flood = (tx_flags & MCSP_MCEP_SEND_TX_FLOOD) ? 1u : 0u;

    Packet *txp = (Packet *)mc_weak_ptr((void *)&g_comp_tx_pkt);
    McCompTxQueue *txq = (McCompTxQueue *)mc_weak_ptr((void *)&g_comp_txq);
    u32 (*full_fn)(const McCompTxQueue *) =
        (u32 (*)(const McCompTxQueue *))mc_weak_ptr((void *)mc_comp_txq_non_ack_full);
    if (!txp || (node->flags & NODE_FLAG_TX_PENDING) != 0u ||
        (txq && full_fn && full_fn(txq) != 0u)) {
        return proxy_err(out, out_cap, ERR_CODE_TABLE_FULL);
    }

    u8 secret[32];
    if (!mc_ed25519_key_exchange(node->prv_key, peer_pub32, secret)) {
        return proxy_err(out, out_cap, ERR_CODE_ILLEGAL_ARG);
    }

    if (!p->peer_pub_valid || memcmp(p->peer_pub32, peer_pub32, 32u) != 0 || force_flood) {
        memcpy(p->peer_pub32, peer_pub32, 32u);
        p->peer_pub_valid  = 1u;
        p->peer_path_valid = 0u;
        p->peer_path_len   = 0u;
    }

    memset(txp, 0, PKT_OFF_PATH);
    u32 hm = ((u32)node->flags >> NODE_FLAG_HASH_MODE_SHIFT) & 3u;
    if (hm > 2u) hm = MC_DEFAULT_PATH_HASH_MODE;
    u8 out_route = MC_ROUTE_FLOOD;
    u8 out_plen  = (u8)(hm << 6);

    if (!force_flood && p->peer_path_valid) {
        u32 hsz = (u32)(p->peer_path_len >> 6) + 1u;
        u32 cnt = (u32)(p->peer_path_len & MC_PATH_HASH_COUNT_MASK);
        if (hsz <= 3u && cnt * hsz <= MC_MAX_PATH_SIZE) {
            out_route = MC_ROUTE_DIRECT;
            out_plen  = p->peer_path_len;
            if (cnt > 0u) memcpy(txp->path, p->peer_path, cnt * hsz);
        }
    } else if (!force_flood && proxy_copy_contact_path(peer_pub32, &out_plen, txp->path)) {
        out_route = MC_ROUTE_DIRECT;
    }

    txp->path_len = out_plen;
    if (use_anon) {
        u8 aplain[140];
        memcpy(aplain, plain, plain_len);
        aplain[4] = (u8)ANON_REQ_TYPE_MCSP;
        txp->header = (u8)((MC_PT_ANON_REQ << MC_PH_TYPE_SHIFT) | out_route);
        txp->payload[0] = peer_pub32[0];
        memcpy(txp->payload + 1u, node->pub_key, 32u);
        u32 elen = mc_encrypt_then_mac(secret, txp->payload + 33u, aplain, plain_len);
        txp->payload_len = (u16)(elen + 33u);
    } else {
        txp->header = (u8)((MC_PT_REQ << MC_PH_TYPE_SHIFT) | out_route);
        txp->payload[0] = peer_pub32[0];
        txp->payload[1] = node->pub_key[0];
        u32 elen = mc_encrypt_then_mac(secret, txp->payload + 2u, plain, plain_len);
        txp->payload_len = (u16)(elen + 2u);
    }

    void (*hash_fn)(const Packet *, u8 *) =
        (void (*)(const Packet *, u8 *))mc_weak_ptr((void *)mc_packet_hash);
    u32 (*seen_fn)(SeenTable *, const u8 *) =
        (u32 (*)(SeenTable *, const u8 *))mc_weak_ptr((void *)mc_seen_check_add);
    if (hash_fn && seen_fn) {
        u8 ph[8];
        hash_fn(txp, ph);
        seen_fn(&node->seen, ph);
    }
    if (txq) {
        txq->staged_ack  = 0u;
        txq->staged_kind = 0u;
    }
    node->flags |= NODE_FLAG_TX_PENDING;

    if (mop == (u8)REQ_TYPE_MCSP_PAGE) {
        proxy_record_tag(p, mc_rd_le32(plain), peer_pub32[0]);
    }

    u32 is_flood = (out_route == MC_ROUTE_FLOOD) ? 1u : 0u;
    u32 hops = is_flood ? 0u : (u32)(out_plen & MC_PATH_HASH_COUNT_MASK);
    u32 (*est_fn)(const McCompTxQueue *, const NodeState *, const Packet *) =
        (u32 (*)(const McCompTxQueue *, const NodeState *, const Packet *))
            mc_weak_ptr((void *)mc_comp_txq_est_timeout_ms);
    u32 timeout_ms = (txq && est_fn) ? est_fn(txq, node, txp) : (is_flood ? 6000u : 3500u);

    out[0] = MCEP_OPCODE;
    out[1] = MCEP_SUB_MCSP;
    out[2] = MCEP_MCSP_OP_SEND_REQ;
    out[3] = 0u; /* status = OK */
    out[4] = (u8)((is_flood & 1u) | ((hops & 0x7Fu) << 1));
    mc_wr_le32(out + 5u, timeout_ms);
    return 9u;
}

static u32 proxy_handle_decrypt_dm(McspProxy *p, NodeState *node,
                                   const u8 *in, u32 in_len, u8 *out, u32 out_cap) {
    /* [0x70][0x0B][0x02][off (1B)][total_len (1B)][chunk (1..171B)] */
    if (in_len < 6u || out_cap < 15u) return proxy_err(out, out_cap, ERR_CODE_ILLEGAL_ARG);
    u8 off = in[3];
    u8 total = in[4];
    u32 clen = in_len - 5u;
    if (total < 20u || total > MC_MAX_PACKET_PAYLOAD || clen == 0u ||
        (u32)off + clen > (u32)total) {
        p->dm_stage_total = 0u;
        p->dm_stage_have  = 0u;
        return proxy_err(out, out_cap, ERR_CODE_ILLEGAL_ARG);
    }

    const u8 *raw = NULL;
    if (off == 0u && clen == (u32)total) {
        p->dm_stage_total = 0u;
        p->dm_stage_have  = 0u;
        raw = in + 5u;
    } else {
        if (off == 0u) {
            p->dm_stage_total = total;
            p->dm_stage_have  = 0u;
        }
        if (total != p->dm_stage_total || off != p->dm_stage_have) {
            p->dm_stage_total = 0u;
            p->dm_stage_have  = 0u;
            out[0] = MCEP_OPCODE;
            out[1] = MCEP_SUB_MCSP;
            out[2] = MCEP_MCSP_OP_DECRYPT_DM;
            out[3] = MCSP_INGEST_CORRUPT;
            return 4u;
        }
        memcpy(p->dm_stage + off, in + 5u, clen);
        p->dm_stage_have = (u8)(off + clen);
        if (p->dm_stage_have < p->dm_stage_total) {
            out[0] = MCEP_OPCODE;
            out[1] = MCEP_SUB_MCSP;
            out[2] = MCEP_MCSP_OP_DECRYPT_DM;
            out[3] = MCEP_MCSP_DECRYPT_NEED_MORE;
            return 4u;
        }
        p->dm_stage_total = 0u;
        p->dm_stage_have  = 0u;
        raw = p->dm_stage;
    }

    u32 (*dec_fn)(const NodeState *, const u8 *, u32, u8 *, u8 *, u32 *, u8 *, u32, u32 *) =
        (u32 (*)(const NodeState *, const u8 *, u32, u8 *, u8 *, u32 *, u8 *, u32, u32 *))
            mc_weak_ptr((void *)mc_companion_decrypt_dm_ro);
    if (!dec_fn) return proxy_err(out, out_cap, ERR_CODE_UNSUPPORTED_CMD);

    u8 pub6[6];
    u8 txt_type = 0u;
    u32 sender_ts = 0u;
    u32 text_len = 0u;
    u32 text_cap = (out_cap > 15u) ? (out_cap - 15u) : 0u;
    if (text_cap > 160u) text_cap = 160u;

    u32 rc = dec_fn(node, raw, total, pub6, &txt_type, &sender_ts,
                    out + 15u, text_cap, &text_len);
    out[0] = MCEP_OPCODE;
    out[1] = MCEP_SUB_MCSP;
    out[2] = MCEP_MCSP_OP_DECRYPT_DM;
    out[3] = (u8)rc;
    if (rc != MCSP_INGEST_ACCEPTED) return 4u;

    memcpy(out + 4u, pub6, 6u);
    out[10] = txt_type;
    mc_wr_le32(out + 11u, sender_ts);
    return 15u + text_len;
}

static u32 proxy_handle_live_hashes(const McspProxy *p, const u8 *in, u32 in_len,
                                    u8 *out, u32 out_cap) {
    /* [0x70][0x0B][0x03][since_seq (4B LE)] */
    if (in_len != 7u || out_cap < 13u) return proxy_err(out, out_cap, ERR_CODE_ILLEGAL_ARG);
    u32 since_seq = mc_rd_le32(in + 3u);
    u32 head = p->live_seq;
    u32 avail = (head > MCSP_LIVE_HASH_CAP) ? (head - MCSP_LIVE_HASH_CAP) : 0u;

    u8 flags = 0u;
    u32 start = since_seq;
    if (since_seq > head || since_seq < avail) {
        /* Companion rebooted (since_seq > head) or ring wrapped past since_seq */
        start = avail;
        flags |= 0x01u; /* truncated */
    }
    u32 rem = head - start;
    u32 max_fit = mc_udiv32(out_cap - 13u, MCSP_INDEX_HASH_LEN);
    if (max_fit > MCSP_LIVE_HASH_PAGE_MAX) max_fit = MCSP_LIVE_HASH_PAGE_MAX;
    u32 cnt = (rem > max_fit) ? max_fit : rem;
    if (rem > cnt) flags |= 0x02u; /* has_more */

    out[0] = MCEP_OPCODE;
    out[1] = MCEP_SUB_MCSP;
    out[2] = MCEP_MCSP_OP_LIVE_HASHES;
    out[3] = flags;
    mc_wr_le32(out + 4u, head);
    mc_wr_le32(out + 8u, start);
    out[12] = (u8)cnt;
    for (u32 i = 0u; i < cnt; i++) {
        u32 slot = (start + i) & (MCSP_LIVE_HASH_CAP - 1u);
        memcpy(out + 13u + i * MCSP_INDEX_HASH_LEN, p->live_h5[slot], MCSP_INDEX_HASH_LEN);
    }
    return 13u + cnt * MCSP_INDEX_HASH_LEN;
}

u32 mc_mcsp_proxy_handle_mcep(McspProxy *p, NodeState *node,
                              const u8 *in, u32 in_len, u8 *out, u32 out_cap) {
    if (!p || !node || !in || !out || in_len < 3u) return proxy_err(out, out_cap, ERR_CODE_ILLEGAL_ARG);
    u8 op = in[2];
    if (op == (u8)MCEP_MCSP_OP_SEND_REQ)    return proxy_handle_send_req(p, node, in, in_len, out, out_cap);
    if (op == (u8)MCEP_MCSP_OP_DECRYPT_DM)  return proxy_handle_decrypt_dm(p, node, in, in_len, out, out_cap);
    if (op == (u8)MCEP_MCSP_OP_LIVE_HASHES) return proxy_handle_live_hashes(p, in, in_len, out, out_cap);
    return proxy_err(out, out_cap, ERR_CODE_UNSUPPORTED_CMD);
}

u32 mc_mcsp_proxy_handle_resp(McspProxy *p, const u8 peer_pub32[32],
                              const Packet *pkt, const u8 *plain, u32 dlen,
                              u8 *out_push_frame) {
    if (!p || !peer_pub32 || !plain || dlen < 6u || dlen > MCSP_PLAIN_MAX) return 0u;
    if (plain[4] != (u8)RESP_MCSP_PAGE) return 0u;

    u32 tag = mc_rd_le32(plain);
    u32 matched = 0u;
    for (u32 i = 0u; i < MCSP_PROXY_TAGS; i++) {
        if (p->recent_tags[i] == tag && p->recent_pub0[i] == peer_pub32[0]) {
            matched = 1u;
            break;
        }
    }
    if (!matched) return 0u;

    /* Learn direct return route from response header so page 2+ runs DIRECT */
    if (pkt && p->peer_pub_valid && memcmp(p->peer_pub32, peer_pub32, 32u) == 0) {
        u8 route = pkt->header & MC_PH_ROUTE_MASK;
        if (route == MC_ROUTE_FLOOD || route == MC_ROUTE_TRANSPORT_FLOOD) {
            if (proxy_reverse_path(pkt->path_len, pkt->path, p->peer_path)) {
                p->peer_path_len   = pkt->path_len;
                p->peer_path_valid = 1u;
            }
        } else if (!p->peer_path_valid) {
            p->peer_path_len   = (u8)(pkt->path_len & 0xC0u);
            p->peer_path_valid = 1u;
        }
    }

    if (!out_push_frame) return 1u; /* consumed silently */
    u32 body_len = 3u + dlen; /* [0xE0][0x0B][peer_pub0][plain[0..dlen-1]] (<= 179B <= iOS 182B MTU) */
    out_push_frame[0] = COMP_FRAME_OUT;
    out_push_frame[1] = (u8)(body_len & 0xFFu);
    out_push_frame[2] = (u8)(body_len >> 8);
    out_push_frame[3] = MCEP_PUSH_OPCODE;
    out_push_frame[4] = MCEP_SUB_MCSP;
    out_push_frame[5] = peer_pub32[0];
    memcpy(out_push_frame + 6u, plain, dlen);
    return 3u + body_len;
}
