/* ============================================================================
 * MeshCore Freestanding C — MCSP v2.3 Offline Catch-Up / Spooler Server
 * Zero-heap, Tri-ISA (ARM / RV32 / Xtensa) Repeater Spooler engine:
 *  - Self-contained 32B-header 2-zone NOR archive (power-fail commit, CRC-32)
 *  - Unified per-epoch seq_id + per-zone max_evicted_seq (HISTORY_GAP bit7)
 *  - Read-only spooler_acl + public ANON_REQ mode (dst_hash = client_pub32[0])
 *  - MCSP v2.3 codec: OK_DATA, 2-part FRAG_DATA, INDEX_ONLY, FETCH_LIST,
 *    REVERSE (newest-first with timestamps & exact remaining count), MAX_AGE
 *  - Recent archive hash ring (deduplicates overheard multi-hop DIRECT frames)
 * ============================================================================ */
#include "mc_spooler.h"
#include "mc_comp.h"
#include "mc_ui.h"

extern CliPrefs g_cli_prefs __attribute__((weak));
extern u32 mc_timesync_get_clock_state(void) __attribute__((weak));
extern u8  g_rptr_screen_dirty __attribute__((weak));

SpoolServer g_spool_server;

static void spool_mark_rptr_ui_dirty(void) {
    u8 *p = (u8 *)mc_weak_ptr((void *)&g_rptr_screen_dirty);
    if (p) *p = 1u;
}

static u32 spool_zone_fill_pct(const SpoolZone *z) {
    if (!z || z->sector_count == 0u) return 0u;
    if (z->max_evicted_seq != 0u) return 100u;
    if (z->live_count == 0u) return 0u;
    u32 total_b = z->sector_count * SPOOL_SECTOR_SIZE;
    u32 used_b  = z->wr_sector * SPOOL_SECTOR_SIZE + z->wr_off;
    if (used_b >= total_b) return 100u;
    u32 pct = (u32)mc_u64_div(mc_u64_mul((u64)used_b, 100ULL), (u64)total_b);
    return (pct == 0u) ? 1u : pct;
}

static u32 spool_total_fill_pct(const SpoolServer *srv) {
    if (!srv || !srv->partition_valid) return 0u;
    u32 tot_sec = srv->zones[0].sector_count + srv->zones[1].sector_count;
    if (tot_sec == 0u) return 0u;
    u32 total_b = tot_sec * SPOOL_SECTOR_SIZE;
    u32 used_b  = 0u;
    for (u32 i = 0u; i < 2u; i++) {
        const SpoolZone *z = &srv->zones[i];
        if (z->max_evicted_seq != 0u) {
            used_b += z->sector_count * SPOOL_SECTOR_SIZE;
        } else if (z->live_count != 0u) {
            u32 zb = z->wr_sector * SPOOL_SECTOR_SIZE + z->wr_off;
            u32 zm = z->sector_count * SPOOL_SECTOR_SIZE;
            used_b += (zb > zm) ? zm : zb;
        }
    }
    if (used_b == 0u) return 0u;
    if (used_b >= total_b) return 100u;
    u32 pct = (u32)mc_u64_div(mc_u64_mul((u64)used_b, 100ULL), (u64)total_b);
    return (pct == 0u) ? 1u : pct;
}

static u32 spool_is_timesync_ok(const NodeState *node) {
    if (g_spool_server.sync_anchored != 0u) return 1u;
    if (node && node->rtc_sec >= 1700000000u) {
        u32 (*clk_fn)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_timesync_get_clock_state);
        if (clk_fn && clk_fn() == TIME_CLOCK_TRUSTED) return 1u;
    }
    return 0u;
}

/* MCEP v4 capability: version 2 = MCSP v2.3 (REVERSE + MAX_AGE + INDEX timestamps) */
u32 mc_spool_mcep_server_active(void) {
    return (g_spool_server.enabled != 0u && g_spool_server.partition_valid != 0u) ? 2u : 0u;
}

u32 mc_spool_ui_get_server_info(const NodeState *node, UiSpoolInfo *out) {
    if (!out) return 0u;
    memset(out, 0, sizeof(*out));
    out->enabled      = (g_spool_server.enabled != 0u && g_spool_server.partition_valid != 0u) ? 1u : 0u;
    out->needs_format = g_spool_server.needs_format ? 1u : 0u;
    out->public_mode  = g_spool_server.public_mode ? 1u : 0u;
    out->timesync_ok  = (u8)spool_is_timesync_ok(node);
    u32 dm = g_spool_server.zones[SPOOL_ZONE_DM].live_count;
    u32 gr = g_spool_server.zones[SPOOL_ZONE_GRP].live_count;
    out->dm_cnt       = (u16)(dm > 65535u ? 65535u : dm);
    out->grp_cnt      = (u16)(gr > 65535u ? 65535u : gr);
    out->fill_pct     = (u16)spool_total_fill_pct(&g_spool_server);
    u32 ttl_h         = mc_udiv32(g_spool_server.ttl_secs, 3600u);
    out->ttl_hours    = (u16)(ttl_h > 65535u ? 65535u : ttl_h);
    out->epoch_id     = g_spool_server.epoch_id;
    out->served_cnt   = g_spool_server.stat_served;
    out->dm_pct       = (u16)spool_zone_fill_pct(&g_spool_server.zones[SPOOL_ZONE_DM]);
    out->grp_pct      = (u16)spool_zone_fill_pct(&g_spool_server.zones[SPOOL_ZONE_GRP]);
    return (out->enabled || out->needs_format) ? 1u : 0u;
}

/* ============================================================================
 * 1. CRC-32, Hashing & Alignment Helpers
 * ============================================================================ */
static u32 crc32_update(u32 crc, const u8 *buf, u32 len) {
    for (u32 i = 0u; i < len; i++) {
        crc ^= buf[i];
        for (u32 b = 0u; b < 8u; b++) {
            crc = (crc >> 1) ^ ((crc & 1u) ? 0xEDB88320u : 0u);
        }
    }
    return crc;
}

u32 mc_spool_crc32(const u8 *buf, u32 len) {
    return ~crc32_update(0xFFFFFFFFu, buf, len);
}

u32 mc_spool_record_aligned_size(u8 payload_len) {
    return MCSP_FLASH_HDR_SIZE + (((u32)payload_len + 3u) & ~3u);
}

void mc_spool_pkt_hash8(u8 ptype, const u8 *raw_payload, u32 raw_len, u8 out8[8]) {
    u8 sha_ctx[108];
    u8 digest[32];
    mc_sha256_init(sha_ctx);
    mc_sha256_update(sha_ctx, &ptype, 1u);
    if (raw_payload && raw_len > 0u) {
        mc_sha256_update(sha_ctx, raw_payload, raw_len);
    }
    mc_sha256_final(sha_ctx, digest);
    memcpy(out8, digest, 8u);
}

static u32 spool_read_hdr(const SpoolFlashOps *fl, u32 addr, SpoolFlashHdr *h) {
    u8 raw[MCSP_FLASH_HDR_SIZE];
    if (!fl->read(fl->ctx, addr, raw, MCSP_FLASH_HDR_SIZE)) return 0u;
    h->magic       = mc_rd_le32(raw + 0u);
    h->seq_id      = mc_rd_le32(raw + 4u);
    h->rx_ts       = mc_rd_le32(raw + 8u);
    h->boot_gen    = mc_rd_le16(raw + 12u);
    h->clock_qual  = raw[14];
    h->flags       = raw[15];
    h->ptype       = raw[16];
    h->tag0        = raw[17];
    h->tag1        = raw[18];
    h->payload_len = raw[19];
    memcpy(h->pkt_hash8, raw + 20u, 8u);
    h->crc32       = mc_rd_le32(raw + 28u);
    return 1u;
}

static void spool_pack_hdr(const SpoolFlashHdr *h, u8 raw[MCSP_FLASH_HDR_SIZE]) {
    mc_wr_le32(raw + 0u,  h->magic);
    mc_wr_le32(raw + 4u,  h->seq_id);
    mc_wr_le32(raw + 8u,  h->rx_ts);
    mc_wr_le16(raw + 12u, h->boot_gen);
    raw[14] = h->clock_qual;
    raw[15] = h->flags;
    raw[16] = h->ptype;
    raw[17] = h->tag0;
    raw[18] = h->tag1;
    raw[19] = h->payload_len;
    memcpy(raw + 20u, h->pkt_hash8, 8u);
    mc_wr_le32(raw + 28u, h->crc32);
}

static u32 spool_verify_record(const SpoolFlashOps *fl, u32 addr, u32 sec_end,
                               SpoolFlashHdr *h, u8 *out_payload) {
    if (addr + MCSP_FLASH_HDR_SIZE > sec_end) return 0u;
    if (!spool_read_hdr(fl, addr, h)) return 0u;
    if (h->magic != MCSP_FLASH_MAGIC) return 0u;
    if (h->seq_id == 0u || h->payload_len == 0u || h->payload_len > MC_MAX_PACKET_PAYLOAD) {
        return 0u;
    }
    u32 rec_sz = mc_spool_record_aligned_size(h->payload_len);
    if (addr + rec_sz > sec_end) return 0u;

    u8 tmp_pay[MC_MAX_PACKET_PAYLOAD + 4u];
    u32 aligned_pay = ((u32)h->payload_len + 3u) & ~3u;
    if (!fl->read(fl->ctx, addr + MCSP_FLASH_HDR_SIZE, tmp_pay, aligned_pay)) return 0u;

    u8 hdr_raw[MCSP_FLASH_HDR_SIZE];
    spool_pack_hdr(h, hdr_raw);
    u32 crc = 0xFFFFFFFFu;
    crc = crc32_update(crc, hdr_raw + 4u, 24u);
    crc = crc32_update(crc, tmp_pay, h->payload_len);
    crc = ~crc;
    if (crc != h->crc32) return 0u;

    if (out_payload) memcpy(out_payload, tmp_pay, h->payload_len);
    return rec_sz;
}

/* ============================================================================
 * 2. Normative MCSP v2.3 Wire Codec (Strict Validation)
 * ============================================================================ */
static u32 check_zero_pad(const u8 *plain, u32 used_len, u32 dec_len) {
    if (dec_len < used_len) return 0u;
    u32 max_padded = (used_len + 15u) & ~15u;
    if (dec_len > max_padded) return 0u;
    for (u32 i = used_len; i < dec_len; i++) {
        if (plain[i] != 0u) return 0u;
    }
    return 1u;
}

#define MCSP_FLAGS_VALID_MASK   (MCSP_FLAG_ZONE_DM | MCSP_FLAG_ZONE_GRP | \
                                 MCSP_FLAG_RESUME_FRAG | MCSP_FLAG_INDEX_ONLY | \
                                 MCSP_FLAG_FETCH_LIST | MCSP_FLAG_REVERSE | \
                                 MCSP_FLAG_MAX_AGE)

static u32 varint_u32_size(u32 v) {
    u32 n = 1u;
    while (v >= 0x80u) { v >>= 7; n++; }
    return n;
}

static u32 varint_u32_write(u8 *dst, u32 cap, u32 pos, u32 v) {
    while (v >= 0x80u) {
        if (pos >= cap) return 0u;
        dst[pos++] = (u8)((v & 0x7Fu) | 0x80u);
        v >>= 7;
    }
    if (pos >= cap) return 0u;
    dst[pos++] = (u8)v;
    return pos;
}

static u32 varint_u32_read(const u8 *src, u32 len, u32 *pos_io, u32 *out_v) {
    u32 pos = *pos_io;
    u32 val = 0u;
    u32 shift = 0u;
    for (u32 i = 0u; i < 5u; i++) {
        if (pos >= len) return 0u;
        u8 b = src[pos++];
        if (i == 4u && (b & 0xF0u) != 0u) return 0u; /* >32-bit overflow */
        if (i > 0u && b == 0u) return 0u;            /* non-canonical trailing zero */
        val |= ((u32)(b & 0x7Fu)) << shift;
        if ((b & 0x80u) == 0u) {
            *pos_io = pos;
            *out_v = val;
            return 1u;
        }
        shift += 7u;
    }
    return 0u;
}

static u32 mcsp_req_flags_valid(u8 flags) {
    if ((flags & (u8)~MCSP_FLAGS_VALID_MASK) != 0u) return 0u;
    u32 modes = ((flags & MCSP_FLAG_RESUME_FRAG) ? 1u : 0u) +
                ((flags & MCSP_FLAG_INDEX_ONLY)  ? 1u : 0u) +
                ((flags & MCSP_FLAG_FETCH_LIST)  ? 1u : 0u);
    if (modes > 1u) return 0u;
    if ((flags & (MCSP_FLAG_REVERSE | MCSP_FLAG_MAX_AGE)) != 0u &&
        (flags & (MCSP_FLAG_RESUME_FRAG | MCSP_FLAG_FETCH_LIST)) != 0u) {
        return 0u;
    }
    return 1u;
}

u32 mc_mcsp_encode_req(const McspReqPage *req, u8 *out_plain, u32 cap) {
    if (!req || !out_plain) return 0u;
    if (req->ver != MCSP_PROTO_VER) return 0u;
    if (!mcsp_req_flags_valid(req->flags)) return 0u;
    if (req->max_items == 0u || req->max_items > (COMP_MSGQ_SLOTS - MCSP_LIVE_RESERVE)) return 0u;
    if (req->ch_cnt > MCSP_MAX_CHANNELS) return 0u;
    if ((req->flags & MCSP_FLAG_RESUME_FRAG) == 0u && req->frag_want != 0u) return 0u;
    if ((req->flags & MCSP_FLAG_RESUME_FRAG) != 0u &&
        (req->frag_want == 0u || req->frag_want >= MC_MAX_PACKET_PAYLOAD)) return 0u;
    if ((req->flags & MCSP_FLAG_MAX_AGE) == 0u && req->max_age_s != 0u) return 0u;

    u32 is_fetch = (req->flags & MCSP_FLAG_FETCH_LIST) ? 1u : 0u;
    if (is_fetch) {
        if (req->fetch_cnt == 0u || req->fetch_cnt > MCSP_FETCH_MAX_SEQS) return 0u;
    } else if (req->fetch_cnt != 0u) {
        return 0u;
    }

    u32 pos = 24u + (u32)req->ch_cnt;
    u32 lim = (cap < MCSP_PLAIN_MAX) ? cap : MCSP_PLAIN_MAX;
    if (pos > lim) return 0u;

    mc_wr_le32(out_plain + 0u,  req->req_tag);
    out_plain[4]  = REQ_TYPE_MCSP_PAGE;
    out_plain[5]  = req->ver;
    out_plain[6]  = req->flags;
    out_plain[7]  = req->max_items;
    mc_wr_le16(out_plain + 8u,  req->sess_id);
    mc_wr_le16(out_plain + 10u, req->page_seq);
    mc_wr_le32(out_plain + 12u, req->epoch_id);
    mc_wr_le32(out_plain + 16u, req->after_seq);
    out_plain[20] = req->sub_ver;
    out_plain[21] = req->ch_cnt;
    mc_wr_le16(out_plain + 22u, req->frag_want);
    if (req->ch_cnt > 0u) {
        memcpy(out_plain + 24u, req->ch_hashes, req->ch_cnt);
    }
    if (req->flags & MCSP_FLAG_MAX_AGE) {
        if (pos + 4u > lim) return 0u;
        mc_wr_le32(out_plain + pos, req->max_age_s);
        pos += 4u;
    }
    if (is_fetch) {
        if (pos >= lim) return 0u;
        out_plain[pos++] = req->fetch_cnt;
        u32 prev = req->after_seq;
        for (u32 i = 0u; i < req->fetch_cnt; i++) {
            if (req->fetch_seqs[i] <= prev) return 0u;
            u32 delta = req->fetch_seqs[i] - prev;
            pos = varint_u32_write(out_plain, lim, pos, delta);
            if (pos == 0u) return 0u;
            prev = req->fetch_seqs[i];
        }
    }
    return pos;
}

u32 mc_mcsp_decode_req(const u8 *plain, u32 dec_len, McspReqPage *out) {
    if (!plain || !out || dec_len < 24u || dec_len > MCSP_PLAIN_MAX) return 0u;
    if (plain[4] != REQ_TYPE_MCSP_PAGE || plain[5] != MCSP_PROTO_VER) return 0u;

    u8 flags = plain[6];
    u8 max_items = plain[7];
    u8 ch_cnt = plain[21];
    u16 frag_want = mc_rd_le16(plain + 22u);

    if (!mcsp_req_flags_valid(flags)) return 0u;
    if ((flags & (MCSP_FLAG_ZONE_DM | MCSP_FLAG_ZONE_GRP)) == 0u) return 0u;
    if (max_items == 0u || max_items > (COMP_MSGQ_SLOTS - MCSP_LIVE_RESERVE)) return 0u;
    if (ch_cnt > MCSP_MAX_CHANNELS) return 0u;
    if ((flags & MCSP_FLAG_RESUME_FRAG) == 0u && frag_want != 0u) return 0u;
    if ((flags & MCSP_FLAG_RESUME_FRAG) != 0u &&
        (frag_want == 0u || frag_want >= MC_MAX_PACKET_PAYLOAD)) return 0u;

    u32 after_seq = mc_rd_le32(plain + 16u);
    u32 used = 24u + (u32)ch_cnt;
    if (used > dec_len) return 0u;

    u32 max_age_s = 0u;
    if (flags & MCSP_FLAG_MAX_AGE) {
        if (used + 4u > dec_len) return 0u;
        max_age_s = mc_rd_le32(plain + used);
        used += 4u;
    }

    u8  fcnt = 0u;
    u32 fseqs[MCSP_FETCH_MAX_SEQS];
    if (flags & MCSP_FLAG_FETCH_LIST) {
        if (used >= dec_len) return 0u;
        fcnt = plain[used++];
        if (fcnt == 0u || fcnt > MCSP_FETCH_MAX_SEQS) return 0u;
        u32 prev = after_seq;
        for (u32 i = 0u; i < fcnt; i++) {
            u32 delta = 0u;
            if (!varint_u32_read(plain, dec_len, &used, &delta) || delta == 0u) return 0u;
            u32 seq = prev + delta;
            if (seq <= prev) return 0u; /* u32 wrap */
            fseqs[i] = seq;
            prev = seq;
        }
    }
    if (!check_zero_pad(plain, used, dec_len)) return 0u;

    memset(out, 0, sizeof(*out));
    out->req_tag   = mc_rd_le32(plain + 0u);
    out->op        = plain[4];
    out->ver       = plain[5];
    out->flags     = flags;
    out->max_items = max_items;
    out->sess_id   = mc_rd_le16(plain + 8u);
    out->page_seq  = mc_rd_le16(plain + 10u);
    out->epoch_id  = mc_rd_le32(plain + 12u);
    out->after_seq = after_seq;
    out->sub_ver   = plain[20];
    out->ch_cnt    = ch_cnt;
    out->frag_want = frag_want;
    out->max_age_s = max_age_s;
    if (ch_cnt > 0u) memcpy(out->ch_hashes, plain + 24u, ch_cnt);
    if (fcnt > 0u) {
        out->fetch_cnt = fcnt;
        memcpy(out->fetch_seqs, fseqs, fcnt * sizeof(u32));
    }
    return 1u;
}

u32 mc_mcsp_encode_ack(const McspPageAck *ack, u8 *out_plain, u32 cap) {
    if (!ack || !out_plain || cap < 16u) return 0u;
    if (ack->ver != MCSP_PROTO_VER) return 0u;
    if ((ack->flags & (u8)~(MCSP_ACK_FLAG_DONE | MCSP_ACK_FLAG_PAUSED)) != 0u) return 0u;

    mc_wr_le32(out_plain + 0u,  ack->req_tag);
    out_plain[4] = REQ_TYPE_MCSP_ACK;
    out_plain[5] = ack->ver;
    out_plain[6] = ack->flags;
    out_plain[7] = ack->reason;
    mc_wr_le16(out_plain + 8u,  ack->sess_id);
    mc_wr_le16(out_plain + 10u, ack->page_seq);
    mc_wr_le32(out_plain + 12u, ack->acked_seq);
    return 16u;
}

u32 mc_mcsp_decode_ack(const u8 *plain, u32 dec_len, McspPageAck *out) {
    if (!plain || !out || dec_len < 16u || dec_len > MCSP_PLAIN_MAX) return 0u;
    if (plain[4] != REQ_TYPE_MCSP_ACK || plain[5] != MCSP_PROTO_VER) return 0u;
    if ((plain[6] & (u8)~(MCSP_ACK_FLAG_DONE | MCSP_ACK_FLAG_PAUSED)) != 0u) return 0u;
    if (!check_zero_pad(plain, 16u, dec_len)) return 0u;

    out->req_tag   = mc_rd_le32(plain + 0u);
    out->op        = plain[4];
    out->ver       = plain[5];
    out->flags     = plain[6];
    out->reason    = plain[7];
    out->sess_id   = mc_rd_le16(plain + 8u);
    out->page_seq  = mc_rd_le16(plain + 10u);
    out->acked_seq = mc_rd_le32(plain + 12u);
    return 1u;
}

u32 mc_mcsp_decode_resp_hdr(const u8 *plain, u32 dec_len, McspRespHdr *out) {
    if (!plain || !out || dec_len < 22u || dec_len > MCSP_PLAIN_MAX) return 0u;
    if (plain[4] != RESP_MCSP_PAGE || plain[5] != MCSP_PROTO_VER) return 0u;
    u8 st_type = plain[6] & MCSP_STATUS_TYPE_MASK;
    if (st_type > MCSP_STATUS_INDEX_DATA) return 0u;

    out->req_tag      = mc_rd_le32(plain + 0u);
    out->op           = plain[4];
    out->ver          = plain[5];
    out->status       = plain[6];
    out->item_cnt     = plain[7];
    out->sess_id      = mc_rd_le16(plain + 8u);
    out->page_seq     = mc_rd_le16(plain + 10u);
    out->epoch_id     = mc_rd_le32(plain + 12u);
    out->scan_end_seq = mc_rd_le32(plain + 16u);
    out->snap_rem     = mc_rd_le16(plain + 20u);
    return 1u;
}

/* ============================================================================
 * 3. Server Archive, 2-Zone Ring, Index, Dedup Ring & ACL
 * ============================================================================ */
void mc_spool_server_init(SpoolServer *srv) {
    if (!srv) return;
    memset(srv, 0, sizeof(*srv));
    srv->allow_grp   = 1u;
    srv->strict_ttl  = 1u;
    srv->public_mode = 1u; /* open for all companions via ANON_REQ by default */
    srv->ttl_secs    = MCSP_DEFAULT_TTL_S;
    srv->next_seq    = 1u;
}

static void recent_arch_push(SpoolServer *srv, const u8 h8[8]) {
    u32 p = srv->recent_arch_pos & (SPOOL_RECENT_ARCH_CAP - 1u);
    srv->recent_arch_pos++;
    memcpy(srv->recent_arch_h8[p], h8, 8u);
    if (srv->recent_arch_cnt < SPOOL_RECENT_ARCH_CAP) srv->recent_arch_cnt++;
}

static u32 recent_arch_has(const SpoolServer *srv, const u8 h8[8]) {
    u32 cnt = srv->recent_arch_cnt;
    if (cnt > SPOOL_RECENT_ARCH_CAP) cnt = SPOOL_RECENT_ARCH_CAP;
    for (u32 i = 0u; i < cnt; i++) {
        if (memcmp(srv->recent_arch_h8[i], h8, 8u) == 0) return 1u;
    }
    return 0u;
}

static void idx_push(SpoolServer *srv, u32 seq_id, u32 flash_off,
                     u8 tag0, u8 ptype, u8 payload_len, u8 zone_dm, u8 clock_qual) {
    u32 pos;
    if (srv->idx_count < SPOOL_IDX_CAP) {
        pos = srv->idx_count++;
    } else {
        pos = srv->idx_head;
        srv->idx_head = (srv->idx_head + 1u) & (SPOOL_IDX_CAP - 1u);
        if (srv->idx[pos].seq_id > srv->idx_floor_seq) {
            srv->idx_floor_seq = srv->idx[pos].seq_id;
        }
    }
    SpoolIdxEntry *e = &srv->idx[pos];
    e->seq_id      = seq_id;
    e->flash_off   = flash_off;
    e->tag0        = tag0;
    e->ptype       = ptype;
    e->payload_len = payload_len;
    e->flags       = (u8)((zone_dm & 1u) | ((clock_qual & 3u) << 1));
}

static void zone_scan_mount(SpoolServer *srv, u32 z_idx) {
    SpoolZone *z = &srv->zones[z_idx];
    u32 best_seq = 0u;
    u32 best_sec = 0u;
    u32 best_end = 0u;

    for (u32 s = 0u; s < z->sector_count; s++) {
        u32 s_base = z->base_addr + s * SPOOL_SECTOR_SIZE;
        u32 s_end  = s_base + SPOOL_SECTOR_SIZE;
        u32 off    = 0u;
        while (off + MCSP_FLASH_HDR_SIZE <= SPOOL_SECTOR_SIZE) {
            SpoolFlashHdr h;
            u32 rsz = spool_verify_record(&srv->fl, s_base + off, s_end, &h, NULL);
            if (rsz == 0u) break;
            z->live_count++;
            if (h.seq_id >= srv->next_seq) srv->next_seq = h.seq_id + 1u;
            if (h.boot_gen > srv->max_flash_boot_gen) srv->max_flash_boot_gen = h.boot_gen;
            if (h.clock_qual == 0u && (srv->boot_gen == 0u || h.boot_gen != srv->boot_gen) &&
                h.seq_id > z->max_evicted_seq) {
                z->max_evicted_seq = h.seq_id; /* undatable from now on, see ttl_check_visible_eff() */
            }
            if (h.seq_id > best_seq) {
                best_seq = h.seq_id;
                best_sec = s;
                best_end = off + rsz;
            }
            idx_push(srv, h.seq_id, s_base + off, h.tag0, h.ptype,
                     h.payload_len, (u8)z_idx, h.clock_qual);
            off += rsz;
        }
    }
    z->wr_sector = best_sec;
    z->wr_off    = best_end;

    /* The eviction mark lives in RAM only. A zone writes its sectors in a circle, so if the
     * sector after the newest one is in use, older records have been erased before: report a
     * gap to clients that ask for something older than what is left. */
    if (best_seq != 0u) {
        SpoolFlashHdr h;
        u32 nxt = (best_sec + 1u < z->sector_count) ? best_sec + 1u : 0u;
        u32 nb  = z->base_addr + nxt * SPOOL_SECTOR_SIZE;
        u32 used = spool_verify_record(&srv->fl, nb, nb + SPOOL_SECTOR_SIZE, &h, NULL);
        /* Power lost right after the next sector was erased: the oldest records are in the one
         * behind it. (Not across the end of the zone: a zone never filled looks the same.) */
        if (used == 0u && nxt + 1u < z->sector_count && nxt + 1u != best_sec) {
            nb  += SPOOL_SECTOR_SIZE;
            used = spool_verify_record(&srv->fl, nb, nb + SPOOL_SECTOR_SIZE, &h, NULL);
        }
        if (used != 0u &&
            h.seq_id > 1u && h.seq_id - 1u > z->max_evicted_seq) {
            z->max_evicted_seq = h.seq_id - 1u;
        }
    }
}

u32 mc_spool_server_mount(SpoolServer *srv, const SpoolFlashOps *fl,
                          u32 base_addr, u32 total_bytes, u32 dm_pct,
                          u32 default_epoch, u16 boot_gen) {
    if (!srv || !fl || !fl->read || !fl->write || !fl->erase_sector) return 0u;
    if ((base_addr & (SPOOL_SECTOR_SIZE - 1u)) != 0u) return 0u;
    if ((total_bytes & (SPOOL_SECTOR_SIZE - 1u)) != 0u) return 0u;
    u32 total_sec = total_bytes >> 12;
    if (total_sec < 4u) return 0u;

    srv->fl = *fl;
    srv->boot_gen = boot_gen;
    srv->max_flash_boot_gen = 0u;
    srv->sync_anchored = 0u;
    srv->sync_utc_s = 0u;
    srv->sync_uptime_s = 0u;
    srv->epoch_id = (default_epoch != 0u) ? default_epoch : 1u;
    srv->next_seq = 1u;
    srv->idx_head = 0u;
    srv->idx_count = 0u;
    srv->idx_floor_seq = 0u;
    srv->recent_arch_pos = 0u;
    srv->recent_arch_cnt = 0u;
    memset(srv->sessions, 0, sizeof(srv->sessions));

    if (dm_pct < 15u) dm_pct = 15u;
    if (dm_pct > 50u) dm_pct = 50u;
    u32 dm_sec = mc_udiv32(total_sec * dm_pct + 50u, 100u);
    if (dm_sec < 2u) dm_sec = 2u;
    if (dm_sec > total_sec - 2u) dm_sec = total_sec - 2u;
    u32 grp_sec = total_sec - dm_sec;

    memset(srv->zones, 0, sizeof(srv->zones));
    srv->zones[SPOOL_ZONE_DM].base_addr     = base_addr;
    srv->zones[SPOOL_ZONE_DM].sector_count  = dm_sec;
    srv->zones[SPOOL_ZONE_GRP].base_addr    = base_addr + dm_sec * SPOOL_SECTOR_SIZE;
    srv->zones[SPOOL_ZONE_GRP].sector_count = grp_sec;

    zone_scan_mount(srv, SPOOL_ZONE_DM);
    zone_scan_mount(srv, SPOOL_ZONE_GRP);

    if (srv->zones[SPOOL_ZONE_DM].live_count + srv->zones[SPOOL_ZONE_GRP].live_count > SPOOL_IDX_CAP) {
        srv->idx_floor_seq = (srv->next_seq > 1u) ? (srv->next_seq - 1u) : 0u;
    } else {
        srv->idx_floor_seq = 0u;
    }

    if (srv->boot_gen == 0u) {
        u16 nxt = (u16)(srv->max_flash_boot_gen + 1u);
        if (nxt == 0u) nxt = 1u;
        srv->boot_gen = nxt;
    }

    srv->partition_valid = 1u;
    srv->needs_format    = 0u;
    srv->pending_base    = base_addr;
    srv->pending_size    = total_bytes;
    srv->pending_dm_pct  = dm_pct;
    return 1u;
}

static u32 ranges_overlap(u32 a_base, u32 a_size, u32 b_base, u32 b_size) {
    if (a_size == 0u || b_size == 0u) return 0u;
    u32 a_end = a_base + a_size;
    u32 b_end = b_base + b_size;
    if (a_end < a_base || b_end < b_base) return 1u;
    return (a_base < b_end && b_base < a_end) ? 1u : 0u;
}

u32 mc_spool_esp_mount_safe(SpoolServer *srv, const SpoolFlashOps *fl,
                            u32 comp_base, u32 comp_size,
                            u32 run_base, u32 run_size,
                            u32 tgt_base, u32 tgt_size,
                            u32 mc_base, u32 mc_size,
                            u32 default_epoch, u16 boot_gen) {
    if (!srv || !fl || !fl->read || !fl->write || !fl->erase_sector) return 0u;

    u32 spool_size = 0u;
    if (comp_size >= 0x100000u)      spool_size = 0x80000u;
    else if (comp_size >= 0x60000u)  spool_size = 0x40000u;
    else return 0u;

    u32 spool_base = comp_base + (comp_size - spool_size);
    if (spool_base < 0x10000u) return 0u;
    if ((spool_base & (SPOOL_SECTOR_SIZE - 1u)) != 0u) return 0u;
    if (spool_base + spool_size < spool_base) return 0u;

    if (ranges_overlap(spool_base, spool_size, 0u, 0x10000u)) return 0u;
    if (ranges_overlap(spool_base, spool_size, run_base, run_size)) return 0u;
    if (ranges_overlap(spool_base, spool_size, tgt_base, tgt_size)) return 0u;
    if (ranges_overlap(spool_base, spool_size, mc_base, mc_size)) return 0u;

    u32 total_sec = spool_size >> 12;
    u32 dm_sec = mc_udiv32(total_sec * 30u + 50u, 100u);
    u8 probe0[4], probe1[4];
    if (!fl->read(fl->ctx, spool_base, probe0, 4u)) return 0u;
    if (!fl->read(fl->ctx, spool_base + dm_sec * SPOOL_SECTOR_SIZE, probe1, 4u)) return 0u;
    u32 m0 = mc_rd_le32(probe0);
    u32 m1 = mc_rd_le32(probe1);
    u32 ok0 = (m0 == MCSP_FLASH_MAGIC || m0 == 0xFFFFFFFFu) ? 1u : 0u;
    u32 ok1 = (m1 == MCSP_FLASH_MAGIC || m1 == 0xFFFFFFFFu) ? 1u : 0u;

    srv->fl             = *fl;
    srv->pending_base   = spool_base;
    srv->pending_size   = spool_size;
    srv->pending_dm_pct = 30u;
    srv->boot_gen       = boot_gen;
    srv->epoch_id       = (default_epoch != 0u) ? default_epoch : 1u;

    if (!ok0 || !ok1) {
        srv->partition_valid = 0u;
        srv->needs_format    = 1u;
        srv->enabled         = 0u;
        return 0u;
    }
    return mc_spool_server_mount(srv, fl, spool_base, spool_size, 30u, default_epoch, boot_gen);
}

static void spool_wdt_feed(void);

u32 mc_spool_server_format(SpoolServer *srv) {
    if (!srv || srv->pending_size < 4u * SPOOL_SECTOR_SIZE ||
        !srv->fl.read || !srv->fl.write || !srv->fl.erase_sector) {
        return 0u;
    }
    u32 total_sec = srv->pending_size >> 12;
    for (u32 s = 0u; s < total_sec; s++) {
        spool_wdt_feed();
        if (!srv->fl.erase_sector(srv->fl.ctx, srv->pending_base + s * SPOOL_SECTOR_SIZE)) {
            return 0u;
        }
    }
    u32 next_ep = srv->epoch_id + 1u;
    if (next_ep == 0u) next_ep = 1u;
    return mc_spool_server_mount(srv, &srv->fl, srv->pending_base, srv->pending_size,
                                 srv->pending_dm_pct ? srv->pending_dm_pct : 30u,
                                 next_ep, srv->boot_gen);
}

u32 mc_spool_enqueue_rx(SpoolServer *srv, const Packet *pkt, u32 rx_ts, u8 clock_qual) {
    if (!srv || !pkt || !srv->enabled || !srv->partition_valid) return 0u;
    u8 ptype = (u8)((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    if (ptype == MC_PT_TXT_MSG) {
        if (pkt->payload_len < 20u || pkt->payload_len > MC_MAX_PACKET_PAYLOAD) return 0u;
    } else if (ptype == MC_PT_GRP_TXT) {
        if (!srv->allow_grp) return 0u;
        if (pkt->payload_len < 19u || pkt->payload_len > MC_MAX_PACKET_PAYLOAD) return 0u;
    } else {
        return 0u;
    }

    u8 h8[8];
    mc_spool_pkt_hash8(ptype, pkt->payload, pkt->payload_len, h8);

    /* Deduplicate against pending RAM queue AND recently flushed records (fixes multi-hop DIRECT) */
    for (u32 i = 0u; i < srv->pend_count; i++) {
        u32 idx = (srv->pend_head + i) & (SPOOL_PENDING_RX_CAP - 1u);
        if (srv->pend_rx[idx].used && memcmp(srv->pend_rx[idx].pkt_hash8, h8, 8u) == 0) {
            return 0u;
        }
    }
    if (recent_arch_has(srv, h8)) return 0u;

    if (srv->pend_count >= SPOOL_PENDING_RX_CAP) {
        srv->stat_rx_dropped++;
        return 0u;
    }
    u32 tail = (srv->pend_head + srv->pend_count) & (SPOOL_PENDING_RX_CAP - 1u);
    SpoolPendingRx *slot = &srv->pend_rx[tail];
    slot->used        = 1u;
    slot->ptype       = ptype;
    slot->payload_len = (u8)pkt->payload_len;
    slot->clock_qual  = clock_qual;
    slot->rx_ts       = rx_ts;
    memcpy(slot->pkt_hash8, h8, 8u);
    memcpy(slot->payload, pkt->payload, pkt->payload_len);
    srv->pend_count++;
    return 1u;
}

u32 mc_spool_poll_flush(SpoolServer *srv) {
    if (!srv || srv->pend_count == 0u || !srv->enabled || !srv->partition_valid) return 0u;
    SpoolPendingRx *slot = &srv->pend_rx[srv->pend_head];
    Packet p;
    memset(&p, 0, PKT_OFF_PATH);
    p.header = (u8)((slot->ptype << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
    p.payload_len = slot->payload_len;
    memcpy(p.payload, slot->payload, slot->payload_len);
    u32 rx_ts = slot->rx_ts;
    u8  cq    = slot->clock_qual;
    slot->used = 0u;
    srv->pend_head = (srv->pend_head + 1u) & (SPOOL_PENDING_RX_CAP - 1u);
    srv->pend_count--;
    return mc_spool_archive_pkt(srv, &p, rx_ts, cq);
}

/* Erasing a large archive takes longer than the 20 s watchdog allows */
static void spool_wdt_feed(void) {
    extern void hal_wdt_feed(void) __attribute__((weak));
    void (*feed)(void) = (void (*)(void))mc_weak_ptr((void *)hal_wdt_feed);
    if (feed) feed();
}

void mc_spool_server_clear(SpoolServer *srv, u32 new_epoch) {
    if (!srv || !srv->partition_valid) return;
    for (u32 z = 0u; z < 2u; z++) {
        for (u32 s = 0u; s < srv->zones[z].sector_count; s++) {
            spool_wdt_feed();
            srv->fl.erase_sector(srv->fl.ctx, srv->zones[z].base_addr + s * SPOOL_SECTOR_SIZE);
        }
        srv->zones[z].wr_sector = 0u;
        srv->zones[z].wr_off = 0u;
        srv->zones[z].max_evicted_seq = 0u;
        srv->zones[z].live_count = 0u;
    }
    srv->epoch_id = (new_epoch != 0u) ? new_epoch : (srv->epoch_id + 1u);
    if (srv->epoch_id == 0u) srv->epoch_id = 1u;
    srv->next_seq = 1u;
    srv->idx_head = 0u;
    srv->idx_count = 0u;
    srv->idx_floor_seq = 0u;
    srv->recent_arch_pos = 0u;
    srv->recent_arch_cnt = 0u;
    memset(srv->sessions, 0, sizeof(srv->sessions));
}

u32 mc_spool_acl_add(SpoolServer *srv, const u8 pub32[32]) {
    if (!srv || !pub32) return 0u;
    u32 free_i = MCSP_ACL_MAX;
    for (u32 i = 0u; i < MCSP_ACL_MAX; i++) {
        if (srv->acl[i].used) {
            if (memcmp(srv->acl[i].pub32, pub32, 32u) == 0) return 1u;
        } else if (free_i == MCSP_ACL_MAX) {
            free_i = i;
        }
    }
    if (free_i >= MCSP_ACL_MAX) return 0u;
    memcpy(srv->acl[free_i].pub32, pub32, 32u);
    srv->acl[free_i].used = 1u;
    return 1u;
}

u32 mc_spool_acl_del(SpoolServer *srv, const u8 pub32[32]) {
    if (!srv || !pub32) return 0u;
    for (u32 i = 0u; i < MCSP_ACL_MAX; i++) {
        if (srv->acl[i].used && memcmp(srv->acl[i].pub32, pub32, 32u) == 0) {
            memset(&srv->acl[i], 0, sizeof(srv->acl[i]));
            return 1u;
        }
    }
    return 0u;
}

u32 mc_spool_acl_find(const SpoolServer *srv, u8 src_hash, u32 start_idx) {
    if (!srv) return MCSP_ACL_MAX;
    for (u32 i = start_idx; i < MCSP_ACL_MAX; i++) {
        if (srv->acl[i].used && srv->acl[i].pub32[0] == src_hash) return i;
    }
    return MCSP_ACL_MAX;
}

static u32 spool_is_blank(const SpoolServer *srv, u32 addr, u32 len) {
    u8 buf[64];
    while (len > 0u) {
        u32 n = (len < (u32)sizeof(buf)) ? len : (u32)sizeof(buf);
        if (!srv->fl.read(srv->fl.ctx, addr, buf, n)) return 0u;
        for (u32 i = 0u; i < n; i++) {
            if (buf[i] != 0xFFu) return 0u;
        }
        addr += n;
        len  -= n;
    }
    return 1u;
}

static u32 zone_prepare_write(SpoolServer *srv, u32 z_idx, u32 rec_sz, u32 *out_addr) {
    SpoolZone *z = &srv->zones[z_idx];
    /* A record cut off by a power loss leaves programmed bytes behind the last good record.
     * Writing over them would damage the new record and hide the rest of the sector. */
    if (z->wr_off + rec_sz <= SPOOL_SECTOR_SIZE &&
        !spool_is_blank(srv, z->base_addr + z->wr_sector * SPOOL_SECTOR_SIZE + z->wr_off, rec_sz)) {
        z->wr_off = SPOOL_SECTOR_SIZE;
    }
    if (z->wr_off + rec_sz > SPOOL_SECTOR_SIZE) {
        u32 next_sec = z->wr_sector + 1u;
        if (next_sec >= z->sector_count) next_sec = 0u;
        u32 s_base = z->base_addr + next_sec * SPOOL_SECTOR_SIZE;
        u32 s_end  = s_base + SPOOL_SECTOR_SIZE;

        u32 off = 0u;
        while (off + MCSP_FLASH_HDR_SIZE <= SPOOL_SECTOR_SIZE) {
            SpoolFlashHdr h;
            u32 rsz = spool_verify_record(&srv->fl, s_base + off, s_end, &h, NULL);
            if (rsz == 0u) break;
            if (h.seq_id > z->max_evicted_seq) z->max_evicted_seq = h.seq_id;
            if (z->live_count > 0u) z->live_count--;
            off += rsz;
        }
        if (!srv->fl.erase_sector(srv->fl.ctx, s_base)) return 0u;
        for (u32 i = 0u; i < srv->idx_count; i++) {
            u32 fo = srv->idx[i].flash_off;
            if (srv->idx[i].seq_id != 0u && fo >= s_base && fo < s_end) {
                srv->idx[i].seq_id = 0u;
            }
        }
        z->wr_sector = next_sec;
        z->wr_off = 0u;
    }
    *out_addr = z->base_addr + z->wr_sector * SPOOL_SECTOR_SIZE + z->wr_off;
    return 1u;
}

/* Is this very packet in the archive already? Otherwise replaying one recorded packet over and
 * over would push everything else out. Reads flash only for entries that look the same. */
static u32 spool_is_archived(const SpoolServer *srv, u8 ptype, u8 tag0, u8 payload_len,
                             const u8 hash8[8]) {
    for (u32 i = 0u; i < srv->idx_count; i++) {
        const SpoolIdxEntry *e = &srv->idx[i];
        if (e->seq_id == 0u || e->ptype != ptype || e->tag0 != tag0 || e->payload_len != payload_len) continue;
        SpoolFlashHdr h;
        if (spool_read_hdr(&srv->fl, e->flash_off, &h) && h.magic == MCSP_FLASH_MAGIC &&
            h.seq_id == e->seq_id && memcmp(h.pkt_hash8, hash8, 8u) == 0) {
            return 1u;
        }
    }
    return 0u;
}

u32 mc_spool_archive_pkt(SpoolServer *srv, const Packet *pkt,
                         u32 rx_ts, u8 clock_qual) {
    if (!srv || !pkt || !srv->partition_valid || !srv->enabled) return 0u;
    u8 ptype = (u8)((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    u32 z_idx;
    u8 tag0 = 0u, tag1 = 0u;

    if (ptype == MC_PT_TXT_MSG) {
        if (pkt->payload_len < 20u || pkt->payload_len > MC_MAX_PACKET_PAYLOAD) return 0u;
        z_idx = SPOOL_ZONE_DM;
        tag0  = pkt->payload[0];
        tag1  = pkt->payload[1];
    } else if (ptype == MC_PT_GRP_TXT) {
        if (!srv->allow_grp) return 0u;
        if (pkt->payload_len < 19u || pkt->payload_len > MC_MAX_PACKET_PAYLOAD) return 0u;
        z_idx = SPOOL_ZONE_GRP;
        tag0  = pkt->payload[0];
        tag1  = 0u;
    } else {
        return 0u;
    }

    u8 hash8[8];
    mc_spool_pkt_hash8(ptype, pkt->payload, pkt->payload_len, hash8);
    if (spool_is_archived(srv, ptype, tag0, (u8)pkt->payload_len, hash8)) return 0u;

    u32 rec_sz = mc_spool_record_aligned_size((u8)pkt->payload_len);
    u32 addr = 0u;
    if (!zone_prepare_write(srv, z_idx, rec_sz, &addr)) return 0u;

    SpoolFlashHdr h;
    memset(&h, 0, sizeof(h));
    h.magic       = MCSP_FLASH_MAGIC;
    h.seq_id      = srv->next_seq;
    h.rx_ts       = rx_ts;
    h.boot_gen    = srv->boot_gen;
    h.clock_qual  = clock_qual;
    h.flags       = (u8)(z_idx & 1u);
    h.ptype       = ptype;
    h.tag0        = tag0;
    h.tag1        = tag1;
    h.payload_len = (u8)pkt->payload_len;
    memcpy(h.pkt_hash8, hash8, 8u);

    u8 hdr_raw[MCSP_FLASH_HDR_SIZE];
    spool_pack_hdr(&h, hdr_raw);
    u32 crc = 0xFFFFFFFFu;
    crc = crc32_update(crc, hdr_raw + 4u, 24u);
    crc = crc32_update(crc, pkt->payload, pkt->payload_len);
    h.crc32 = ~crc;
    spool_pack_hdr(&h, hdr_raw);

    u8 pay_pad[MC_MAX_PACKET_PAYLOAD + 4u];
    u32 aligned_pay = ((u32)pkt->payload_len + 3u) & ~3u;
    memcpy(pay_pad, pkt->payload, pkt->payload_len);
    for (u32 i = pkt->payload_len; i < aligned_pay; i++) pay_pad[i] = 0xFFu;

    /* Power-fail atomic commit: write bytes [+4..end] FIRST, magic [+0..+3] LAST */
    if (!srv->fl.write(srv->fl.ctx, addr + 4u, hdr_raw + 4u, MCSP_FLASH_HDR_SIZE - 4u)) return 0u;
    if (!srv->fl.write(srv->fl.ctx, addr + MCSP_FLASH_HDR_SIZE, pay_pad, aligned_pay)) return 0u;
    if (!srv->fl.write(srv->fl.ctx, addr, hdr_raw, 4u)) return 0u;

    srv->zones[z_idx].wr_off += rec_sz;
    srv->zones[z_idx].live_count++;
    srv->next_seq++;
    srv->stat_archived++;
    recent_arch_push(srv, hash8);
    idx_push(srv, h.seq_id, addr, tag0, ptype, h.payload_len, (u8)z_idx, clock_qual);
    return h.seq_id;
}

/* ============================================================================
 * 4. Server Request Handling (v2.3: Forward + REVERSE + MAX_AGE + INDEX/FETCH)
 * ============================================================================ */
u32 mc_spool_clock_sample(SpoolServer *srv, const NodeState *node,
                          u32 now_ms, u8 *out_clock_qual) {
    u32 up_s = mc_udiv32(now_ms, 1000u);
    u8 cq = 0u;
    if (node && node->rtc_sec >= 1700000000u) {
        u32 (*clk_fn)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_timesync_get_clock_state);
        if (clk_fn && clk_fn() == TIME_CLOCK_TRUSTED) {
            cq = 2u;
        }
    }
    if (out_clock_qual) *out_clock_qual = cq;
    if (cq >= 2u && node) {
        if (srv && !srv->sync_anchored) {
            srv->sync_utc_s    = node->rtc_sec;
            srv->sync_uptime_s = up_s;
            srv->sync_anchored = 1u;
        }
        return node->rtc_sec;
    }
    return up_s;
}

static u32 ttl_check_visible_eff(const SpoolServer *srv, const SpoolFlashHdr *h,
                                 u32 ref_ts, u8 ref_clock_qual, u32 eff_ttl,
                                 u32 *out_uncertain, u32 *out_utc_ts) {
    if (out_uncertain) *out_uncertain = 0u;
    if (out_utc_ts) *out_utc_ts = 0u;
    u32 age_known = 0u;
    u32 age = 0u;

    if (h->clock_qual >= 2u && ref_clock_qual >= 2u) {
        if (out_utc_ts) *out_utc_ts = h->rx_ts;
        if (ref_ts >= h->rx_ts) {
            age = ref_ts - h->rx_ts;
            age_known = 1u;
        }
    } else if (h->clock_qual == 0u && ref_clock_qual == 0u && h->boot_gen == srv->boot_gen) {
        if (ref_ts >= h->rx_ts) {
            age = ref_ts - h->rx_ts;
            age_known = 1u;
        }
    } else if (h->clock_qual == 0u && ref_clock_qual >= 2u &&
               h->boot_gen == srv->boot_gen && srv->sync_anchored) {
        if (srv->sync_uptime_s >= h->rx_ts) {
            u32 delta = srv->sync_uptime_s - h->rx_ts;
            if (srv->sync_utc_s >= delta) {
                u32 est_rx_utc = srv->sync_utc_s - delta;
                if (out_utc_ts) *out_utc_ts = est_rx_utc;
                if (ref_ts >= est_rx_utc) {
                    age = ref_ts - est_rx_utc;
                    age_known = 1u;
                }
            }
        }
    }
    if (eff_ttl == 0u) return 1u;
    if (age_known) return (age > eff_ttl) ? 0u : 1u;
    /* Uptime-stamped records of an earlier boot can never be dated again: skip them for good
     * (mount reported them as HISTORY_GAP), or they would hide every newer record. */
    if (srv->strict_ttl && h->clock_qual == 0u && h->boot_gen != srv->boot_gen) return 0u;
    if (srv->strict_ttl) {
        if (out_uncertain) *out_uncertain = 1u;
        return 0u;
    }
    return 1u;
}

static u32 req_matches_hdr(const SpoolServer *srv, const McspReqPage *req,
                           u8 client_dm_tag, const SpoolFlashHdr *h) {
    if (h->ptype == MC_PT_TXT_MSG) {
        if ((req->flags & MCSP_FLAG_ZONE_DM) == 0u) return 0u;
        return (h->tag0 == client_dm_tag) ? 1u : 0u;
    }
    if (h->ptype == MC_PT_GRP_TXT) {
        if (!srv->allow_grp || (req->flags & MCSP_FLAG_ZONE_GRP) == 0u) return 0u;
        for (u32 i = 0u; i < req->ch_cnt; i++) {
            if (req->ch_hashes[i] == h->tag0) return 1u;
        }
        return 0u;
    }
    return 0u;
}

typedef struct {
    u32 seq_id;
    u32 addr;
    u32 sec_end;
    u32 utc_ts;
} SpoolCand;

static void cand_insert_sorted(SpoolCand *cands, u32 *cnt, u32 max_cands,
                               u32 seq_id, u32 addr, u32 sec_end, u32 utc_ts) {
    if (max_cands == 0u) return;
    u32 n = *cnt;
    if (n > max_cands) n = max_cands;
    if (n >= max_cands && seq_id >= cands[n - 1u].seq_id) return;
    u32 pos = 0u;
    while (pos < n && cands[pos].seq_id < seq_id) pos++;
    if (pos >= max_cands) return;
    if (pos < n && cands[pos].seq_id == seq_id) return;
    u32 end = (n < max_cands) ? n : (max_cands - 1u);
    for (u32 j = end; j > pos; j--) cands[j] = cands[j - 1u];
    cands[pos].seq_id  = seq_id;
    cands[pos].addr    = addr;
    cands[pos].sec_end = sec_end;
    cands[pos].utc_ts  = utc_ts;
    if (n < max_cands) *cnt = n + 1u;
}

static void cand_insert_sorted_desc(SpoolCand *cands, u32 *cnt, u32 max_cands,
                                    u32 seq_id, u32 addr, u32 sec_end, u32 utc_ts) {
    if (max_cands == 0u) return;
    u32 n = *cnt;
    if (n > max_cands) n = max_cands;
    if (n >= max_cands && seq_id <= cands[n - 1u].seq_id) return;
    u32 pos = 0u;
    while (pos < n && cands[pos].seq_id > seq_id) pos++;
    if (pos >= max_cands) return;
    if (pos < n && cands[pos].seq_id == seq_id) return;
    u32 end = (n < max_cands) ? n : (max_cands - 1u);
    for (u32 j = end; j > pos; j--) cands[j] = cands[j - 1u];
    cands[pos].seq_id  = seq_id;
    cands[pos].addr    = addr;
    cands[pos].sec_end = sec_end;
    cands[pos].utc_ts  = utc_ts;
    if (n < max_cands) *cnt = n + 1u;
}

static u32 idx_matches_entry(const SpoolServer *srv, const McspReqPage *req,
                             u8 client_dm_tag, const SpoolIdxEntry *e) {
    if (e->ptype == MC_PT_TXT_MSG) {
        if ((req->flags & MCSP_FLAG_ZONE_DM) == 0u) return 0u;
        return (e->tag0 == client_dm_tag) ? 1u : 0u;
    }
    if (e->ptype == MC_PT_GRP_TXT) {
        if (!srv->allow_grp || (req->flags & MCSP_FLAG_ZONE_GRP) == 0u) return 0u;
        for (u32 i = 0u; i < req->ch_cnt; i++) {
            if (req->ch_hashes[i] == e->tag0) return 1u;
        }
        return 0u;
    }
    return 0u;
}

/* Forward collector: up to max_cands lowest-seq_id matching & TTL-visible records in (min_seq..max_seq]. */
static u32 spool_collect_candidates(const SpoolServer *srv, const McspReqPage *req,
                                    u8 client_dm_tag, u32 min_seq, u32 max_seq,
                                    u32 ref_ts, u8 ref_clock_qual, u32 eff_ttl,
                                    SpoolCand *cands, u32 max_cands,
                                    u32 *out_uncertain_blocked) {
    if (out_uncertain_blocked) *out_uncertain_blocked = 0u;
    if (max_cands == 0u || min_seq >= max_seq) return 0u;
    if (max_cands > MCSP_PAGE_MAX_ITEMS) max_cands = MCSP_PAGE_MAX_ITEMS;

    if (min_seq >= srv->idx_floor_seq) {
        u32 out_cnt = 0u;
        u32 scan_min = min_seq;
        while (out_cnt < max_cands && scan_min < max_seq) {
            SpoolCand raw[MCSP_PAGE_MAX_ITEMS];
            u32 raw_cnt = 0u;
            u32 need = max_cands - out_cnt;
            for (u32 i = 0u; i < srv->idx_count; i++) {
                const SpoolIdxEntry *e = &srv->idx[i];
                if (e->seq_id == 0u || e->seq_id <= scan_min || e->seq_id > max_seq) continue;
                if (!idx_matches_entry(srv, req, client_dm_tag, e)) continue;
                u32 sec_end = (e->flash_off & ~(SPOOL_SECTOR_SIZE - 1u)) + SPOOL_SECTOR_SIZE;
                cand_insert_sorted(raw, &raw_cnt, need, e->seq_id, e->flash_off, sec_end, 0u);
            }
            if (raw_cnt == 0u) break;
            for (u32 i = 0u; i < raw_cnt; i++) {
                SpoolFlashHdr h;
                scan_min = raw[i].seq_id;
                if (!spool_read_hdr(&srv->fl, raw[i].addr, &h)) continue;
                if (h.magic != MCSP_FLASH_MAGIC || h.seq_id != raw[i].seq_id ||
                    h.payload_len == 0u || h.payload_len > MC_MAX_PACKET_PAYLOAD) continue;
                u32 unc = 0u, utc = 0u;
                if (ttl_check_visible_eff(srv, &h, ref_ts, ref_clock_qual, eff_ttl, &unc, &utc)) {
                    raw[i].utc_ts = utc;
                    cands[out_cnt++] = raw[i];
                    if (out_cnt >= max_cands) break;
                } else if (unc) {
                    if (out_cnt == 0u && out_uncertain_blocked) *out_uncertain_blocked = h.seq_id;
                    return out_cnt;
                }
            }
            if (raw_cnt < need) break;
        }
        return out_cnt;
    }

    u32 out_cnt = 0u;
    u32 unc_seq = 0xFFFFFFFFu;
    for (u32 z = 0u; z < 2u; z++) {
        if (z == SPOOL_ZONE_DM && (req->flags & MCSP_FLAG_ZONE_DM) == 0u) continue;
        if (z == SPOOL_ZONE_GRP && (req->flags & MCSP_FLAG_ZONE_GRP) == 0u) continue;
        const SpoolZone *zn = &srv->zones[z];
        for (u32 s = 0u; s < zn->sector_count; s++) {
            u32 s_base = zn->base_addr + s * SPOOL_SECTOR_SIZE;
            u32 s_end  = s_base + SPOOL_SECTOR_SIZE;
            u32 off = 0u;
            while (off + MCSP_FLASH_HDR_SIZE <= SPOOL_SECTOR_SIZE) {
                SpoolFlashHdr h;
                if (!spool_read_hdr(&srv->fl, s_base + off, &h)) break;
                if (h.magic != MCSP_FLASH_MAGIC || h.seq_id == 0u ||
                    h.payload_len == 0u || h.payload_len > MC_MAX_PACKET_PAYLOAD) break;
                u32 rsz = mc_spool_record_aligned_size(h.payload_len);
                if (off + rsz > SPOOL_SECTOR_SIZE) break;
                if (h.seq_id > min_seq && h.seq_id <= max_seq &&
                    req_matches_hdr(srv, req, client_dm_tag, &h)) {
                    u32 unc = 0u, utc = 0u;
                    if (ttl_check_visible_eff(srv, &h, ref_ts, ref_clock_qual, eff_ttl, &unc, &utc)) {
                        cand_insert_sorted(cands, &out_cnt, max_cands, h.seq_id, s_base + off, s_end, utc);
                    } else if (unc && h.seq_id < unc_seq) {
                        unc_seq = h.seq_id;
                    }
                }
                off += rsz;
            }
        }
    }
    while (out_cnt > 0u && cands[out_cnt - 1u].seq_id >= unc_seq) out_cnt--;
    if (out_cnt == 0u && unc_seq != 0xFFFFFFFFu) {
        if (out_uncertain_blocked) *out_uncertain_blocked = unc_seq;
        return 0u;
    }
    return out_cnt;
}

/* Reverse collector (MCSP v2.3): up to max_cands HIGHEST seq_id <= max_seq_incl
 * sorted strictly descending, plus remaining visible match count below the returned page. */
static u32 spool_collect_candidates_rev(const SpoolServer *srv, const McspReqPage *req,
                                        u8 client_dm_tag, u32 max_seq_incl,
                                        u32 ref_ts, u8 ref_clock_qual, u32 eff_ttl,
                                        SpoolCand *cands, u32 max_cands,
                                        u32 *out_rem_below, u32 *out_hit_expired,
                                        u32 *out_uncertain_blocked) {
    if (out_rem_below) *out_rem_below = 0u;
    if (out_hit_expired) *out_hit_expired = 0u;
    if (out_uncertain_blocked) *out_uncertain_blocked = 0u;
    if (max_cands == 0u || max_seq_incl == 0u) return 0u;
    if (max_cands > MCSP_REV_INDEX_MAX_ITEMS) max_cands = MCSP_REV_INDEX_MAX_ITEMS;

    /* Fast path: scan in-RAM idx[] for records > idx_floor_seq.
     * Exact when idx_floor_seq == 0; also avoids full flash scan whenever >= max_cands
     * visible matches exist strictly above idx_floor_seq. */
    if (srv->idx_floor_seq == 0u || max_seq_incl > srv->idx_floor_seq) {
        u32 out_cnt = 0u;
        u32 vis_total = 0u;
        u32 unc_max = 0u;
        u32 hit_exp = 0u;
        for (u32 i = 0u; i < srv->idx_count; i++) {
            const SpoolIdxEntry *e = &srv->idx[i];
            if (e->seq_id == 0u || e->seq_id > max_seq_incl || e->seq_id <= srv->idx_floor_seq) continue;
            if (!idx_matches_entry(srv, req, client_dm_tag, e)) continue;
            SpoolFlashHdr h;
            if (!spool_read_hdr(&srv->fl, e->flash_off, &h)) continue;
            if (h.magic != MCSP_FLASH_MAGIC || h.seq_id != e->seq_id ||
                h.payload_len == 0u || h.payload_len > MC_MAX_PACKET_PAYLOAD) continue;
            u32 unc = 0u, utc = 0u;
            if (ttl_check_visible_eff(srv, &h, ref_ts, ref_clock_qual, eff_ttl, &unc, &utc)) {
                u32 sec_end = (e->flash_off & ~(SPOOL_SECTOR_SIZE - 1u)) + SPOOL_SECTOR_SIZE;
                vis_total++;
                cand_insert_sorted_desc(cands, &out_cnt, max_cands, h.seq_id, e->flash_off, sec_end, utc);
            } else if (unc) {
                if (h.seq_id > unc_max) unc_max = h.seq_id;
            } else if (!(srv->strict_ttl && h.clock_qual == 0u && h.boot_gen != srv->boot_gen)) {
                hit_exp = 1u;
            }
        }
        while (out_cnt > 0u && cands[out_cnt - 1u].seq_id <= unc_max) out_cnt--;
        if (srv->idx_floor_seq == 0u) {
            if (out_hit_expired) *out_hit_expired = hit_exp;
            if (out_cnt == 0u && unc_max != 0u) {
                if (out_uncertain_blocked) *out_uncertain_blocked = unc_max;
                return 0u;
            }
            if (out_rem_below) {
                if (unc_max != 0u) *out_rem_below = 1u;
                else *out_rem_below = (vis_total > out_cnt) ? (vis_total - out_cnt) : 0u;
            }
            return out_cnt;
        }
        /* idx_floor_seq > 0: complete page strictly above floor -> zero full-flash scan! */
        if (out_cnt == max_cands) {
            if (out_hit_expired) *out_hit_expired = hit_exp;
            u32 rem_idx = (vis_total > out_cnt) ? (vis_total - out_cnt) : 0u;
            if (out_rem_below) *out_rem_below = (rem_idx > 0u) ? rem_idx : 1u;
            return out_cnt;
        }
        /* Otherwise need records <= idx_floor_seq -> single exact cold header pass below */
    }

    u32 out_cnt = 0u;
    u32 vis_total = 0u;
    u32 unc_max = 0u;
    u32 hit_exp = 0u;
    for (u32 z = 0u; z < 2u; z++) {
        if (z == SPOOL_ZONE_DM && (req->flags & MCSP_FLAG_ZONE_DM) == 0u) continue;
        if (z == SPOOL_ZONE_GRP && (req->flags & MCSP_FLAG_ZONE_GRP) == 0u) continue;
        const SpoolZone *zn = &srv->zones[z];
        for (u32 s = 0u; s < zn->sector_count; s++) {
            u32 s_base = zn->base_addr + s * SPOOL_SECTOR_SIZE;
            u32 s_end  = s_base + SPOOL_SECTOR_SIZE;
            u32 off = 0u;
            while (off + MCSP_FLASH_HDR_SIZE <= SPOOL_SECTOR_SIZE) {
                SpoolFlashHdr h;
                if (!spool_read_hdr(&srv->fl, s_base + off, &h)) break;
                if (h.magic != MCSP_FLASH_MAGIC || h.seq_id == 0u ||
                    h.payload_len == 0u || h.payload_len > MC_MAX_PACKET_PAYLOAD) break;
                u32 rsz = mc_spool_record_aligned_size(h.payload_len);
                if (off + rsz > SPOOL_SECTOR_SIZE) break;
                if (h.seq_id <= max_seq_incl && req_matches_hdr(srv, req, client_dm_tag, &h)) {
                    u32 unc = 0u, utc = 0u;
                    if (ttl_check_visible_eff(srv, &h, ref_ts, ref_clock_qual, eff_ttl, &unc, &utc)) {
                        vis_total++;
                        cand_insert_sorted_desc(cands, &out_cnt, max_cands, h.seq_id, s_base + off, s_end, utc);
                    } else if (unc) {
                        if (h.seq_id > unc_max) unc_max = h.seq_id;
                    } else if (!(srv->strict_ttl && h.clock_qual == 0u && h.boot_gen != srv->boot_gen)) {
                        hit_exp = 1u;
                    }
                }
                off += rsz;
            }
        }
    }
    while (out_cnt > 0u && cands[out_cnt - 1u].seq_id <= unc_max) out_cnt--;
    if (out_hit_expired) *out_hit_expired = hit_exp;
    if (out_cnt == 0u && unc_max != 0u) {
        if (out_uncertain_blocked) *out_uncertain_blocked = unc_max;
        return 0u;
    }
    if (out_rem_below) {
        if (unc_max != 0u) *out_rem_below = 1u;
        else *out_rem_below = (vis_total > out_cnt) ? (vis_total - out_cnt) : 0u;
    }
    return out_cnt;
}

static u32 spool_find_next_record(const SpoolServer *srv, const McspReqPage *req,
                                  u8 client_dm_tag, u32 min_seq, u32 max_seq,
                                  u32 ref_ts, u8 ref_clock_qual, u32 eff_ttl,
                                  SpoolFlashHdr *out_h, u8 *out_pay,
                                  u32 *out_uncertain_blocked) {
    u32 cur_min = min_seq;
    while (cur_min < max_seq) {
        SpoolCand c;
        u32 unc = 0u;
        if (!spool_collect_candidates(srv, req, client_dm_tag, cur_min, max_seq,
                                      ref_ts, ref_clock_qual, eff_ttl, &c, 1u, &unc)) {
            if (out_uncertain_blocked) *out_uncertain_blocked = unc;
            return 0u;
        }
        if (spool_verify_record(&srv->fl, c.addr, c.sec_end, out_h, out_pay)) return 1u;
        cur_min = c.seq_id;
    }
    return 0u;
}

static SpoolSession *spool_get_session(SpoolServer *srv, const u8 pub32[32],
                                       u16 sess_id, u32 now_ts, u8 now_cq,
                                       u32 now_ms, u32 create) {
    SpoolSession *oldest = &srv->sessions[0];
    for (u32 i = 0u; i < SPOOL_SESS_MAX; i++) {
        SpoolSession *s = &srv->sessions[i];
        if (s->used && s->sess_id == sess_id && memcmp(s->client_pub32, pub32, 32u) == 0) {
            s->last_act_ms = now_ms;
            if (now_cq >= 2u && s->snapshot_clock_qual < 2u) {
                s->snapshot_ts = now_ts;
                s->snapshot_clock_qual = now_cq;
            }
            return s;
        }
        if (!s->used) oldest = s;
        else if (oldest->used && (i32)(s->last_act_ms - oldest->last_act_ms) < 0) oldest = s;
    }
    if (!create) return NULL;
    memset(oldest, 0, sizeof(*oldest));
    oldest->used = 1u;
    oldest->sess_id = sess_id;
    memcpy(oldest->client_pub32, pub32, 32u);
    oldest->snapshot_head_seq   = (srv->next_seq > 1u) ? (srv->next_seq - 1u) : 0u;
    oldest->snapshot_ts         = now_ts;
    oldest->snapshot_clock_qual = now_cq;
    oldest->last_act_ms         = now_ms;
    return oldest;
}

static u32 write_resp_hdr(u8 *out, u32 req_tag, u8 status, u8 item_cnt,
                          u16 sess_id, u16 page_seq, u32 epoch_id,
                          u32 scan_end_seq, u16 snap_rem) {
    mc_wr_le32(out + 0u,  req_tag);
    out[4] = RESP_MCSP_PAGE;
    out[5] = MCSP_PROTO_VER;
    out[6] = status;
    out[7] = item_cnt;
    mc_wr_le16(out + 8u,  sess_id);
    mc_wr_le16(out + 10u, page_seq);
    mc_wr_le32(out + 12u, epoch_id);
    mc_wr_le32(out + 16u, scan_end_seq);
    mc_wr_le16(out + 20u, snap_rem);
    return 22u;
}

static u8 spool_rev_gap_bit(const SpoolServer *srv, const McspReqPage *req,
                            u32 total_rem, u32 hit_expired) {
    if (total_rem != 0u || hit_expired != 0u) return 0u;
    if ((req->flags & MCSP_FLAG_ZONE_DM) && srv->zones[SPOOL_ZONE_DM].max_evicted_seq != 0u) {
        return MCSP_STATUS_HISTORY_GAP;
    }
    if ((req->flags & MCSP_FLAG_ZONE_GRP) && srv->zones[SPOOL_ZONE_GRP].max_evicted_seq != 0u) {
        return MCSP_STATUS_HISTORY_GAP;
    }
    return 0u;
}

u32 mc_spool_handle_req_plain(SpoolServer *srv, const u8 client_pub32[32],
                              const u8 *plain, u32 dec_len,
                              u32 now_ts, u8 now_clock_qual, u32 now_ms,
                              u8 *out_plain, u32 out_cap) {
    if (!srv || !client_pub32 || !plain || !out_plain || out_cap < MCSP_PLAIN_MAX) return 0u;
    if (dec_len < 6u) return 0u;

    /* Handle MCSP_PAGE_ACK (0x0C) */
    if (plain[4] == REQ_TYPE_MCSP_ACK) {
        McspPageAck ack;
        if (!mc_mcsp_decode_ack(plain, dec_len, &ack)) {
            srv->stat_rejected++;
            return 0u;
        }
        SpoolSession *s = spool_get_session(srv, client_pub32, ack.sess_id,
                                            now_ts, now_clock_qual, now_ms, 0u);
        if (!s || s->last_page_seq != ack.page_seq) return 0u;
        if (ack.flags & MCSP_ACK_FLAG_DONE) {
            s->used = 0u;
        } else if (ack.flags & MCSP_ACK_FLAG_PAUSED) {
            s->last_frag_seq = 0u;
        }
        return 0u;
    }

    if (plain[4] != REQ_TYPE_MCSP_PAGE) return 0u;

    McspReqPage req;
    if (!mc_mcsp_decode_req(plain, dec_len, &req)) {
        srv->stat_rejected++;
        u32 tag = mc_rd_le32(plain);
        return write_resp_hdr(out_plain, tag, MCSP_STATUS_BAD_REQ, 0u,
                              0u, 0u, srv->epoch_id, 0u, 0u);
    }

    if (!srv->partition_valid || !srv->enabled) {
        return write_resp_hdr(out_plain, req.req_tag, MCSP_STATUS_BUSY, 0u,
                              req.sess_id, req.page_seq, srv->epoch_id, req.after_seq, 0u);
    }

    if (req.epoch_id != 0u && req.epoch_id != srv->epoch_id) {
        return write_resp_hdr(out_plain, req.req_tag, MCSP_STATUS_STALE_EPOCH, 0u,
                              req.sess_id, req.page_seq, srv->epoch_id, 0u, 0u);
    }

    u8 gap_bit = 0u;
    if ((req.flags & MCSP_FLAG_REVERSE) == 0u) {
        if ((req.flags & MCSP_FLAG_ZONE_DM) && req.after_seq < srv->zones[SPOOL_ZONE_DM].max_evicted_seq) {
            gap_bit = MCSP_STATUS_HISTORY_GAP;
        }
        if ((req.flags & MCSP_FLAG_ZONE_GRP) && req.after_seq < srv->zones[SPOOL_ZONE_GRP].max_evicted_seq) {
            gap_bit = MCSP_STATUS_HISTORY_GAP;
        }
    }

    SpoolSession *sess = spool_get_session(srv, client_pub32, req.sess_id,
                                           now_ts, now_clock_qual, now_ms,
                                           (req.flags & MCSP_FLAG_RESUME_FRAG) ? 0u : 1u);
    if (!sess) {
        return write_resp_hdr(out_plain, req.req_tag,
                              (u8)(MCSP_STATUS_STALE_EPOCH | gap_bit), 0u,
                              req.sess_id, req.page_seq, srv->epoch_id, req.after_seq, 0u);
    }

    u32 snap_head = sess->snapshot_head_seq;
    u8 dm_tag = client_pub32[0];
    u32 eff_ttl = srv->ttl_secs;
    u32 ref_ts = now_ts;
    u8  ref_cq = now_clock_qual;
    if ((req.flags & MCSP_FLAG_MAX_AGE) != 0u && req.max_age_s > 0u) {
        if (eff_ttl == 0u || req.max_age_s < eff_ttl) eff_ttl = req.max_age_s;
        ref_ts = sess->snapshot_ts;
        ref_cq = sess->snapshot_clock_qual;
    }

    /* 1. Resume fragment continuation (works for forward, FETCH_LIST, and REVERSE) */
    if (req.flags & MCSP_FLAG_RESUME_FRAG) {
        if (sess->last_frag_seq == 0u) {
            return write_resp_hdr(out_plain, req.req_tag,
                                  (u8)(MCSP_STATUS_BAD_REQ | gap_bit), 0u,
                                  req.sess_id, req.page_seq, srv->epoch_id, req.after_seq, 0u);
        }
        SpoolFlashHdr fh;
        u8 fpay[MC_MAX_PACKET_PAYLOAD];
        u32 unc = 0u;
        if (!spool_find_next_record(srv, &req, dm_tag, sess->last_frag_seq - 1u,
                                    sess->last_frag_seq, now_ts, now_clock_qual, srv->ttl_secs,
                                    &fh, fpay, &unc) ||
            fh.seq_id != sess->last_frag_seq || req.frag_want >= fh.payload_len) {
            sess->last_frag_seq = 0u;
            return write_resp_hdr(out_plain, req.req_tag,
                                  (u8)(MCSP_STATUS_STALE_EPOCH | MCSP_STATUS_HISTORY_GAP), 0u,
                                  req.sess_id, req.page_seq, srv->epoch_id, req.after_seq, 0u);
        }
        u32 rem = (u32)fh.payload_len - (u32)req.frag_want;
        if (rem > MCSP_FRAG_CHUNK_MAX) rem = MCSP_FRAG_CHUNK_MAX;
        u32 is_final = ((u32)req.frag_want + rem >= (u32)fh.payload_len) ? 1u : 0u;
        u32 scan_end = is_final ? fh.seq_id : req.after_seq;
        u32 snap_rem = sess->last_frag_rev
            ? (u32)sess->last_frag_rem
            : ((snap_head > scan_end) ? (snap_head - scan_end) : 0u);
        if (snap_rem > 0xFFFFu) snap_rem = 0xFFFFu;

        u32 pos = write_resp_hdr(out_plain, req.req_tag,
                                 (u8)(MCSP_STATUS_FRAG_DATA | gap_bit), 1u,
                                 req.sess_id, req.page_seq, srv->epoch_id,
                                 scan_end, (u16)snap_rem);
        mc_wr_le32(out_plain + pos, fh.seq_id);
        out_plain[pos + 4u] = fh.ptype;
        out_plain[pos + 5u] = fh.payload_len;
        out_plain[pos + 6u] = (u8)req.frag_want;
        out_plain[pos + 7u] = (u8)rem;
        memcpy(out_plain + pos + 8u, fpay + req.frag_want, rem);
        if (is_final) srv->stat_served++;
        sess->last_page_seq = req.page_seq;
        sess->last_scan_end_seq = scan_end;
        return pos + 8u + rem;
    }

    /* 2a-rev. MCSP v2.3 REVERSE compact hash index scan (newest-first, up to 23 items + timestamps) */
    if ((req.flags & MCSP_FLAG_REVERSE) != 0u && (req.flags & MCSP_FLAG_INDEX_ONLY) != 0u) {
        u32 max_seq_incl = 0u;
        if (req.after_seq == 0u) max_seq_incl = snap_head;
        else if (req.after_seq > 1u) {
            u32 b = req.after_seq - 1u;
            max_seq_incl = (b < snap_head) ? b : snap_head;
        }
        if (max_seq_incl == 0u) {
            u8 rgap = spool_rev_gap_bit(srv, &req, 0u, 0u);
            sess->last_page_seq = req.page_seq;
            sess->last_after_seq = req.after_seq;
            sess->last_scan_end_seq = 0u;
            sess->last_frag_seq = 0u;
            return write_resp_hdr(out_plain, req.req_tag, (u8)(MCSP_STATUS_EMPTY | rgap), 0u,
                                  req.sess_id, req.page_seq, srv->epoch_id, 0u, 0u);
        }

        u32 max_idx = (req.max_items < MCSP_REV_INDEX_MAX_ITEMS)
                      ? (u32)req.max_items : (u32)MCSP_REV_INDEX_MAX_ITEMS;
        SpoolCand cands[MCSP_REV_INDEX_MAX_ITEMS];
        u32 rem_below = 0u, hit_exp = 0u, unc_blocked = 0u;
        u32 ccnt = spool_collect_candidates_rev(srv, &req, dm_tag, max_seq_incl,
                                                ref_ts, ref_cq, eff_ttl,
                                                cands, max_idx,
                                                &rem_below, &hit_exp, &unc_blocked);
        if (ccnt == 0u && unc_blocked != 0u) {
            sess->last_page_seq = req.page_seq;
            return write_resp_hdr(out_plain, req.req_tag, MCSP_STATUS_BUSY, 0u,
                                  req.sess_id, req.page_seq, srv->epoch_id,
                                  req.after_seq, 1u);
        }
        if (ccnt == 0u) {
            u32 scan_end = (req.after_seq == 0u) ? snap_head : 0u;
            u8 rgap = spool_rev_gap_bit(srv, &req, 0u, hit_exp);
            sess->last_page_seq = req.page_seq;
            sess->last_after_seq = req.after_seq;
            sess->last_scan_end_seq = scan_end;
            sess->last_frag_seq = 0u;
            return write_resp_hdr(out_plain, req.req_tag, (u8)(MCSP_STATUS_EMPTY | rgap), 0u,
                                  req.sess_id, req.page_seq, srv->epoch_id, scan_end, 0u);
        }

        /* 12-byte reverse subheader: anchor_seq(4) + newest_ts(4) + oldest_ts(4) */
        mc_wr_le32(out_plain + 22u, max_seq_incl);
        u32 pos = 34u;
        u32 item_cnt = 0u;
        u32 prev_emitted = max_seq_incl;
        u32 scan_end = max_seq_incl;
        u32 newest_ts = 0u;
        u32 oldest_ts = 0u;
        u32 consumed = 0u;

        for (u32 ci = 0u; ci < ccnt; ci++) {
            SpoolFlashHdr h;
            if (!spool_read_hdr(&srv->fl, cands[ci].addr, &h) ||
                h.magic != MCSP_FLASH_MAGIC || h.seq_id != cands[ci].seq_id ||
                h.payload_len == 0u || h.payload_len > MC_MAX_PACKET_PAYLOAD) {
                consumed = ci + 1u;
                continue;
            }
            u32 delta = (item_cnt == 0u) ? (max_seq_incl - h.seq_id) : (prev_emitted - h.seq_id);
            if (item_cnt > 0u && delta == 0u) {
                consumed = ci + 1u;
                continue;
            }
            u32 dsz = varint_u32_size(delta);
            if (pos + dsz + MCSP_INDEX_HASH_LEN > MCSP_PLAIN_MAX) break;
            pos = varint_u32_write(out_plain, MCSP_PLAIN_MAX, pos, delta);
            memcpy(out_plain + pos, h.pkt_hash8, MCSP_INDEX_HASH_LEN);
            pos += MCSP_INDEX_HASH_LEN;
            if (item_cnt == 0u) newest_ts = cands[ci].utc_ts;
            oldest_ts = cands[ci].utc_ts;
            prev_emitted = h.seq_id;
            scan_end = h.seq_id;
            item_cnt++;
            consumed = ci + 1u;
        }
        mc_wr_le32(out_plain + 26u, newest_ts);
        mc_wr_le32(out_plain + 30u, oldest_ts);

        u32 total_rem = (ccnt - consumed) + rem_below;
        u8 rgap = spool_rev_gap_bit(srv, &req, total_rem, hit_exp);
        if (item_cnt == 0u) {
            scan_end = (req.after_seq == 0u) ? snap_head : 0u;
            sess->last_page_seq = req.page_seq;
            return write_resp_hdr(out_plain, req.req_tag, (u8)(MCSP_STATUS_EMPTY | rgap), 0u,
                                  req.sess_id, req.page_seq, srv->epoch_id, scan_end, 0u);
        }
        if (total_rem > 0xFFFFu) total_rem = 0xFFFFu;
        write_resp_hdr(out_plain, req.req_tag, (u8)(MCSP_STATUS_INDEX_DATA | rgap), (u8)item_cnt,
                       req.sess_id, req.page_seq, srv->epoch_id, scan_end, (u16)total_rem);
        sess->last_page_seq = req.page_seq;
        sess->last_after_seq = req.after_seq;
        sess->last_scan_end_seq = scan_end;
        sess->last_frag_seq = 0u;
        sess->last_frag_rev = 0u;
        return pos;
    }

    /* 2a-fwd. Forward compact hash index scan (MCSP v2.2 compatible, up to 25 items/page) */
    if (req.flags & MCSP_FLAG_INDEX_ONLY) {
        u32 pos = 22u;
        u32 item_cnt = 0u;
        u32 cur_seq = req.after_seq;
        u32 prev_emitted = req.after_seq;
        u32 scan_end = req.after_seq;
        u32 unc_blocked = 0u;
        u32 max_idx = (req.max_items < MCSP_INDEX_MAX_ITEMS)
                      ? (u32)req.max_items : (u32)MCSP_INDEX_MAX_ITEMS;

        while (item_cnt < max_idx && cur_seq < snap_head) {
            SpoolCand cands[MCSP_PAGE_MAX_ITEMS];
            u32 want = max_idx - item_cnt;
            if (want > MCSP_PAGE_MAX_ITEMS) want = MCSP_PAGE_MAX_ITEMS;
            u32 ccnt = spool_collect_candidates(srv, &req, dm_tag, cur_seq, snap_head,
                                                ref_ts, ref_cq, eff_ttl,
                                                cands, want, &unc_blocked);
            if (ccnt == 0u) {
                if (unc_blocked == 0u) scan_end = snap_head;
                break;
            }
            u32 page_full = 0u;
            for (u32 ci = 0u; ci < ccnt; ci++) {
                SpoolFlashHdr h;
                if (!spool_read_hdr(&srv->fl, cands[ci].addr, &h) ||
                    h.magic != MCSP_FLASH_MAGIC || h.seq_id != cands[ci].seq_id ||
                    h.payload_len == 0u || h.payload_len > MC_MAX_PACKET_PAYLOAD) {
                    cur_seq = cands[ci].seq_id;
                    continue;
                }
                u32 delta = h.seq_id - prev_emitted;
                u32 dsz = varint_u32_size(delta);
                if (delta == 0u || pos + dsz + MCSP_INDEX_HASH_LEN > MCSP_PLAIN_MAX) {
                    page_full = 1u;
                    break;
                }
                pos = varint_u32_write(out_plain, MCSP_PLAIN_MAX, pos, delta);
                memcpy(out_plain + pos, h.pkt_hash8, MCSP_INDEX_HASH_LEN);
                pos += MCSP_INDEX_HASH_LEN;
                item_cnt++;
                cur_seq = h.seq_id;
                prev_emitted = h.seq_id;
                scan_end = h.seq_id;
            }
            if (page_full) break;
            if (ccnt < want) {
                if (unc_blocked == 0u) scan_end = snap_head;
                break;
            }
        }

        if (item_cnt == 0u && unc_blocked != 0u) {
            u32 snap_rem = (snap_head > req.after_seq) ? (snap_head - req.after_seq) : 0u;
            if (snap_rem > 0xFFFFu) snap_rem = 0xFFFFu;
            sess->last_page_seq = req.page_seq;
            return write_resp_hdr(out_plain, req.req_tag,
                                  (u8)(MCSP_STATUS_BUSY | gap_bit), 0u,
                                  req.sess_id, req.page_seq, srv->epoch_id,
                                  req.after_seq, (u16)snap_rem);
        }

        u8 st = (item_cnt > 0u) ? MCSP_STATUS_INDEX_DATA : MCSP_STATUS_EMPTY;
        u32 snap_rem = (snap_head > scan_end) ? (snap_head - scan_end) : 0u;
        if (snap_rem > 0xFFFFu) snap_rem = 0xFFFFu;
        write_resp_hdr(out_plain, req.req_tag, (u8)(st | gap_bit), (u8)item_cnt,
                       req.sess_id, req.page_seq, srv->epoch_id,
                       scan_end, (u16)snap_rem);
        sess->last_page_seq = req.page_seq;
        sess->last_after_seq = req.after_seq;
        sess->last_scan_end_seq = scan_end;
        sess->last_frag_seq = 0u;
        sess->last_frag_rev = 0u;
        return pos;
    }

    /* 2b. Selective fetch of client-requested seq_ids (ACL/TTL/CRC enforced) */
    if (req.flags & MCSP_FLAG_FETCH_LIST) {
        u32 pos = 22u;
        u32 item_cnt = 0u;
        u32 scan_end = req.after_seq;
        u32 unc_blocked = 0u;
        u32 max_page_items = (req.max_items < MCSP_PAGE_MAX_ITEMS)
                             ? (u32)req.max_items : (u32)MCSP_PAGE_MAX_ITEMS;

        for (u32 fi = 0u; fi < req.fetch_cnt; fi++) {
            u32 tseq = req.fetch_seqs[fi];
            if (tseq > snap_head) break;
            if (((req.flags & MCSP_FLAG_ZONE_DM) && tseq <= srv->zones[SPOOL_ZONE_DM].max_evicted_seq) ||
                ((req.flags & MCSP_FLAG_ZONE_GRP) && tseq <= srv->zones[SPOOL_ZONE_GRP].max_evicted_seq)) {
                gap_bit = MCSP_STATUS_HISTORY_GAP;
            }
            if (item_cnt >= max_page_items) break;

            SpoolFlashHdr h;
            u8 pay[MC_MAX_PACKET_PAYLOAD];
            u32 unc = 0u;
            if (!spool_find_next_record(srv, &req, dm_tag, tseq - 1u, tseq,
                                        now_ts, now_clock_qual, srv->ttl_secs,
                                        &h, pay, &unc) ||
                h.seq_id != tseq) {
                if (unc != 0u) {
                    unc_blocked = unc;
                    break;
                }
                scan_end = tseq;
                continue;
            }

            if (h.payload_len > MCSP_UNFRAG_RAW_MAX) {
                if (item_cnt > 0u) break;
                u32 chunk = MCSP_FRAG_CHUNK_MAX;
                if (chunk > h.payload_len) chunk = h.payload_len;
                u32 snap_rem = (snap_head > scan_end) ? (snap_head - scan_end) : 0u;
                if (snap_rem > 0xFFFFu) snap_rem = 0xFFFFu;

                pos = write_resp_hdr(out_plain, req.req_tag,
                                     (u8)(MCSP_STATUS_FRAG_DATA | gap_bit), 1u,
                                     req.sess_id, req.page_seq, srv->epoch_id,
                                     scan_end, (u16)snap_rem);
                mc_wr_le32(out_plain + pos, h.seq_id);
                out_plain[pos + 4u] = h.ptype;
                out_plain[pos + 5u] = h.payload_len;
                out_plain[pos + 6u] = 0u;
                out_plain[pos + 7u] = (u8)chunk;
                memcpy(out_plain + pos + 8u, pay, chunk);
                sess->last_frag_seq = h.seq_id;
                sess->last_frag_rev = 0u;
                sess->last_page_seq = req.page_seq;
                sess->last_after_seq = scan_end;
                return pos + 8u + chunk;
            }

            if (pos + 6u + h.payload_len > MCSP_PLAIN_MAX) break;
            mc_wr_le32(out_plain + pos, h.seq_id);
            out_plain[pos + 4u] = h.ptype;
            out_plain[pos + 5u] = h.payload_len;
            memcpy(out_plain + pos + 6u, pay, h.payload_len);
            pos += 6u + h.payload_len;
            item_cnt++;
            scan_end = h.seq_id;
            srv->stat_served++;
        }

        if (item_cnt == 0u && unc_blocked != 0u) {
            u32 snap_rem = (snap_head > scan_end) ? (snap_head - scan_end) : 0u;
            if (snap_rem > 0xFFFFu) snap_rem = 0xFFFFu;
            sess->last_page_seq = req.page_seq;
            return write_resp_hdr(out_plain, req.req_tag,
                                  (u8)(MCSP_STATUS_BUSY | gap_bit), 0u,
                                  req.sess_id, req.page_seq, srv->epoch_id,
                                  scan_end, (u16)snap_rem);
        }

        u8 st = (item_cnt > 0u) ? MCSP_STATUS_OK_DATA : MCSP_STATUS_EMPTY;
        u32 snap_rem = (snap_head > scan_end) ? (snap_head - scan_end) : 0u;
        if (snap_rem > 0xFFFFu) snap_rem = 0xFFFFu;
        write_resp_hdr(out_plain, req.req_tag, (u8)(st | gap_bit), (u8)item_cnt,
                       req.sess_id, req.page_seq, srv->epoch_id,
                       scan_end, (u16)snap_rem);
        sess->last_page_seq = req.page_seq;
        sess->last_after_seq = req.after_seq;
        sess->last_scan_end_seq = scan_end;
        sess->last_frag_seq = 0u;
        sess->last_frag_rev = 0u;
        return pos;
    }

    /* 2c-rev. MCSP v2.3 REVERSE full-data page scan (newest-first bulk offline catchup) */
    if (req.flags & MCSP_FLAG_REVERSE) {
        u32 max_seq_incl = 0u;
        if (req.after_seq == 0u) max_seq_incl = snap_head;
        else if (req.after_seq > 1u) {
            u32 b = req.after_seq - 1u;
            max_seq_incl = (b < snap_head) ? b : snap_head;
        }
        if (max_seq_incl == 0u) {
            u8 rgap = spool_rev_gap_bit(srv, &req, 0u, 0u);
            sess->last_page_seq = req.page_seq;
            sess->last_scan_end_seq = 0u;
            sess->last_frag_seq = 0u;
            return write_resp_hdr(out_plain, req.req_tag, (u8)(MCSP_STATUS_EMPTY | rgap), 0u,
                                  req.sess_id, req.page_seq, srv->epoch_id, 0u, 0u);
        }

        u32 max_page_items = (req.max_items < MCSP_PAGE_MAX_ITEMS)
                             ? (u32)req.max_items : (u32)MCSP_PAGE_MAX_ITEMS;
        SpoolCand cands[MCSP_PAGE_MAX_ITEMS];
        u32 rem_below = 0u, hit_exp = 0u, unc_blocked = 0u;
        u32 ccnt = spool_collect_candidates_rev(srv, &req, dm_tag, max_seq_incl,
                                                ref_ts, ref_cq, eff_ttl,
                                                cands, max_page_items,
                                                &rem_below, &hit_exp, &unc_blocked);
        if (ccnt == 0u && unc_blocked != 0u) {
            sess->last_page_seq = req.page_seq;
            return write_resp_hdr(out_plain, req.req_tag, MCSP_STATUS_BUSY, 0u,
                                  req.sess_id, req.page_seq, srv->epoch_id,
                                  req.after_seq, 1u);
        }
        u32 pos = 22u;
        u32 item_cnt = 0u;
        u32 scan_end = (req.after_seq == 0u) ? snap_head : 0u;
        u32 consumed = 0u;

        for (u32 ci = 0u; ci < ccnt; ci++) {
            SpoolFlashHdr h;
            u8 pay[MC_MAX_PACKET_PAYLOAD];
            if (!spool_verify_record(&srv->fl, cands[ci].addr, cands[ci].sec_end, &h, pay)) {
                consumed = ci + 1u;
                continue;
            }
            if (h.payload_len > MCSP_UNFRAG_RAW_MAX) {
                if (item_cnt > 0u) break;
                u32 chunk = MCSP_FRAG_CHUNK_MAX;
                if (chunk > h.payload_len) chunk = h.payload_len;
                u32 rem_after = (ccnt - (ci + 1u)) + rem_below;
                u32 rem_now   = rem_after + 1u;
                if (rem_after > 0xFFFFu) rem_after = 0xFFFFu;
                if (rem_now > 0xFFFFu) rem_now = 0xFFFFu;
                u8 rgap = spool_rev_gap_bit(srv, &req, rem_after, hit_exp);
                pos = write_resp_hdr(out_plain, req.req_tag,
                                     (u8)(MCSP_STATUS_FRAG_DATA | rgap), 1u,
                                     req.sess_id, req.page_seq, srv->epoch_id,
                                     req.after_seq, (u16)rem_now);
                mc_wr_le32(out_plain + pos, h.seq_id);
                out_plain[pos + 4u] = h.ptype;
                out_plain[pos + 5u] = h.payload_len;
                out_plain[pos + 6u] = 0u;
                out_plain[pos + 7u] = (u8)chunk;
                memcpy(out_plain + pos + 8u, pay, chunk);
                sess->last_frag_seq = h.seq_id;
                sess->last_frag_rev = 1u;
                sess->last_frag_rem = (u16)rem_after;
                sess->last_page_seq = req.page_seq;
                sess->last_after_seq = req.after_seq;
                return pos + 8u + chunk;
            }
            if (pos + 6u + h.payload_len > MCSP_PLAIN_MAX) break;
            mc_wr_le32(out_plain + pos, h.seq_id);
            out_plain[pos + 4u] = h.ptype;
            out_plain[pos + 5u] = h.payload_len;
            memcpy(out_plain + pos + 6u, pay, h.payload_len);
            pos += 6u + h.payload_len;
            item_cnt++;
            scan_end = h.seq_id;
            consumed = ci + 1u;
            srv->stat_served++;
        }

        u32 total_rem = (ccnt - consumed) + rem_below;
        u8 rgap = spool_rev_gap_bit(srv, &req, total_rem, hit_exp);
        u8 st = (item_cnt > 0u) ? MCSP_STATUS_OK_DATA : MCSP_STATUS_EMPTY;
        if (total_rem > 0xFFFFu) total_rem = 0xFFFFu;
        write_resp_hdr(out_plain, req.req_tag, (u8)(st | rgap), (u8)item_cnt,
                       req.sess_id, req.page_seq, srv->epoch_id,
                       scan_end, (u16)total_rem);
        sess->last_page_seq = req.page_seq;
        sess->last_after_seq = req.after_seq;
        sess->last_scan_end_seq = scan_end;
        sess->last_frag_seq = 0u;
        sess->last_frag_rev = 0u;
        return pos;
    }

    /* 2c-fwd. Normal forward page scan within (after_seq .. snap_head] */
    u32 pos = 22u;
    u32 item_cnt = 0u;
    u32 cur_seq = req.after_seq;
    u32 scan_end = req.after_seq;
    u32 unc_blocked = 0u;
    u32 max_page_items = (req.max_items < MCSP_PAGE_MAX_ITEMS) ? (u32)req.max_items : (u32)MCSP_PAGE_MAX_ITEMS;

    while (item_cnt < max_page_items && cur_seq < snap_head) {
        SpoolCand cands[MCSP_PAGE_MAX_ITEMS];
        u32 want = max_page_items - item_cnt;
        u32 ccnt = spool_collect_candidates(srv, &req, dm_tag, cur_seq, snap_head,
                                            ref_ts, ref_cq, eff_ttl,
                                            cands, want, &unc_blocked);
        if (ccnt == 0u) {
            if (unc_blocked == 0u) scan_end = snap_head;
            break;
        }

        u32 page_full = 0u;
        for (u32 ci = 0u; ci < ccnt; ci++) {
            SpoolFlashHdr h;
            u8 pay[MC_MAX_PACKET_PAYLOAD];
            if (!spool_verify_record(&srv->fl, cands[ci].addr, cands[ci].sec_end, &h, pay)) {
                cur_seq = cands[ci].seq_id;
                continue;
            }

            if (h.payload_len > MCSP_UNFRAG_RAW_MAX) {
                if (item_cnt > 0u) {
                    page_full = 1u;
                    break;
                }
                u32 chunk = MCSP_FRAG_CHUNK_MAX;
                if (chunk > h.payload_len) chunk = h.payload_len;
                u32 snap_rem = (snap_head > req.after_seq) ? (snap_head - req.after_seq) : 0u;
                if (snap_rem > 0xFFFFu) snap_rem = 0xFFFFu;

                pos = write_resp_hdr(out_plain, req.req_tag,
                                     (u8)(MCSP_STATUS_FRAG_DATA | gap_bit), 1u,
                                     req.sess_id, req.page_seq, srv->epoch_id,
                                     req.after_seq, (u16)snap_rem);
                mc_wr_le32(out_plain + pos, h.seq_id);
                out_plain[pos + 4u] = h.ptype;
                out_plain[pos + 5u] = h.payload_len;
                out_plain[pos + 6u] = 0u;
                out_plain[pos + 7u] = (u8)chunk;
                memcpy(out_plain + pos + 8u, pay, chunk);
                sess->last_frag_seq = h.seq_id;
                sess->last_frag_rev = 0u;
                sess->last_page_seq = req.page_seq;
                sess->last_after_seq = req.after_seq;
                return pos + 8u + chunk;
            }

            if (pos + 6u + h.payload_len > MCSP_PLAIN_MAX) {
                page_full = 1u;
                break;
            }
            mc_wr_le32(out_plain + pos, h.seq_id);
            out_plain[pos + 4u] = h.ptype;
            out_plain[pos + 5u] = h.payload_len;
            memcpy(out_plain + pos + 6u, pay, h.payload_len);
            pos += 6u + h.payload_len;
            item_cnt++;
            cur_seq = h.seq_id;
            scan_end = h.seq_id;
            srv->stat_served++;
        }
        if (page_full) break;
        if (ccnt < want) {
            if (unc_blocked == 0u) scan_end = snap_head;
            break;
        }
    }

    if (item_cnt == 0u && unc_blocked != 0u) {
        u32 snap_rem = (snap_head > req.after_seq) ? (snap_head - req.after_seq) : 0u;
        if (snap_rem > 0xFFFFu) snap_rem = 0xFFFFu;
        sess->last_page_seq = req.page_seq;
        return write_resp_hdr(out_plain, req.req_tag,
                              (u8)(MCSP_STATUS_BUSY | gap_bit), 0u,
                              req.sess_id, req.page_seq, srv->epoch_id,
                              req.after_seq, (u16)snap_rem);
    }

    u8 st = (item_cnt > 0u) ? MCSP_STATUS_OK_DATA : MCSP_STATUS_EMPTY;
    u32 snap_rem = (snap_head > scan_end) ? (snap_head - scan_end) : 0u;
    if (snap_rem > 0xFFFFu) snap_rem = 0xFFFFu;
    write_resp_hdr(out_plain, req.req_tag, (u8)(st | gap_bit), (u8)item_cnt,
                   req.sess_id, req.page_seq, srv->epoch_id,
                   scan_end, (u16)snap_rem);
    sess->last_page_seq = req.page_seq;
    sess->last_after_seq = req.after_seq;
    sess->last_scan_end_seq = scan_end;
    sess->last_frag_seq = 0u;
    sess->last_frag_rev = 0u;
    return pos;
}

/* ============================================================================
 * 5. Repeater RX Hooks (Public ANON_REQ + Read-Only ACL + Multi-Hop) & CLI
 * ============================================================================ */
static u32 mcsp_reverse_path(u8 path_len, const u8 *in_path, u8 *out_path) {
    u32 hsz = (u32)(path_len >> 6) + 1u;
    if (hsz > 3u) return 0u;
    u32 cnt = (u32)(path_len & MC_PATH_HASH_COUNT_MASK);
    if (cnt * hsz > MC_MAX_PATH_SIZE) return 0u;
    for (u32 i = 0u; i < cnt; i++) {
        memcpy(out_path + i * hsz, in_path + (cnt - 1u - i) * hsz, hsz);
    }
    return 1u;
}

static u32 spool_acl_has(const SpoolServer *srv, const u8 pub32[32]) {
    if (!srv || !pub32) return 0u;
    for (u32 i = 0u; i < MCSP_ACL_MAX; i++) {
        if (srv->acl[i].used && memcmp(srv->acl[i].pub32, pub32, 32u) == 0) return 1u;
    }
    return 0u;
}

static SpoolSession *spool_find_latest_session(SpoolServer *srv, const u8 pub32[32]) {
    SpoolSession *best = NULL;
    for (u32 i = 0u; i < SPOOL_SESS_MAX; i++) {
        SpoolSession *s = &srv->sessions[i];
        if (s->used && memcmp(s->client_pub32, pub32, 32u) == 0) {
            if (!best || (i32)(s->last_act_ms - best->last_act_ms) >= 0) best = s;
        }
    }
    return best;
}

static void spool_build_reply_pkt(NodeState *node, SpoolServer *srv,
                                  const Packet *in_pkt, const u8 client_pub32[32],
                                  const u8 secret[32], const u8 *reply_plain, u32 rlen,
                                  Packet *out_reply_pkt) {
    u8 in_route = in_pkt->header & MC_PH_ROUTE_MASK;
    u32 in_is_flood = (in_route == MC_ROUTE_FLOOD || in_route == MC_ROUTE_TRANSPORT_FLOOD) ? 1u : 0u;
    u32 in_hops = (u32)(in_pkt->path_len & MC_PATH_HASH_COUNT_MASK);
    SpoolSession *sess = spool_find_latest_session(srv, client_pub32);

    if (sess) {
        if (in_is_flood) {
            if (mcsp_reverse_path(in_pkt->path_len, in_pkt->path, sess->ret_path)) {
                sess->ret_path_len   = in_pkt->path_len;
                sess->ret_path_valid = 1u;
                sess->ret_was_flood  = 1u;
            }
        } else if (!sess->ret_path_valid) {
            sess->ret_path_len   = (u8)(in_pkt->path_len & 0xC0u);
            sess->ret_path_valid = 1u;
            sess->ret_was_flood  = 0u;
        }
    }

    memset(out_reply_pkt, 0, PKT_OFF_PATH);
    u8 out_route = MC_ROUTE_DIRECT;
    u8 out_plen  = 0u;
    if (in_is_flood && in_hops > 0u) {
        u32 hm = ((u32)node->flags >> NODE_FLAG_HASH_MODE_SHIFT) & 3u;
        if (hm > 2u) hm = MC_DEFAULT_PATH_HASH_MODE;
        out_route = MC_ROUTE_FLOOD;
        out_plen  = (u8)(hm << 6);
    } else if (sess && sess->ret_path_valid) {
        out_route = MC_ROUTE_DIRECT;
        out_plen  = sess->ret_path_len;
        u32 hsz = (u32)(out_plen >> 6) + 1u;
        u32 cnt = (u32)(out_plen & MC_PATH_HASH_COUNT_MASK);
        if (hsz <= 3u && cnt * hsz <= MC_MAX_PATH_SIZE && cnt > 0u) {
            memcpy(out_reply_pkt->path, sess->ret_path, cnt * hsz);
        } else {
            out_plen = 0u;
        }
    }

    out_reply_pkt->header     = (u8)((MC_PT_RESPONSE << MC_PH_TYPE_SHIFT) | out_route);
    out_reply_pkt->path_len   = out_plen;
    out_reply_pkt->payload[0] = client_pub32[0];
    out_reply_pkt->payload[1] = node->pub_key[0];
    u32 elen = mc_encrypt_then_mac(secret, &out_reply_pkt->payload[2], reply_plain, rlen);
    out_reply_pkt->payload_len = (u16)(elen + 2u);
}

static u32 spool_dispatch_decrypted(NodeState *node, const Packet *pkt,
                                    const u8 client_pub32[32], const u8 secret[32],
                                    const u8 *plain, u32 dec_len, Packet *out_reply_pkt) {
    u8 reply_plain[MCSP_PLAIN_MAX];
    u8 cq = 0u;
    u32 now_ts = mc_spool_clock_sample(&g_spool_server, node, node->uptime_ms, &cq);
    u32 rlen = mc_spool_handle_req_plain(&g_spool_server, client_pub32, plain, dec_len,
                                         now_ts, cq, node->uptime_ms,
                                         reply_plain, sizeof(reply_plain));
    if (rlen == 0u) {
        out_reply_pkt->payload_len = 0u;
        return 1u;
    }
    spool_build_reply_pkt(node, &g_spool_server, pkt, client_pub32, secret,
                          reply_plain, rlen, out_reply_pkt);
    g_spool_server.last_reply_was_spool = 1u;
    return 1u;
}

static u32 spool_public_client_ok(SpoolServer *srv, const u8 *pub32, u32 now_ms) {
    static u8 s_seen[MCSP_PUBLIC_NEW_MAX][6];   /* clients already counted in this window */
    for (u32 i = 0u; i < SPOOL_SESS_MAX; i++) {
        if (srv->sessions[i].used && memcmp(srv->sessions[i].client_pub32, pub32, 32u) == 0) return 1u;
    }
    if (srv->public_new_cnt == 0u ||
        (now_ms - srv->public_new_since_ms) >= (u32)MCSP_PUBLIC_NEW_WIN_MS) {
        srv->public_new_since_ms = now_ms;
        srv->public_new_cnt = 0u;
    }
    for (u32 i = 0u; i < srv->public_new_cnt && i < (u32)MCSP_PUBLIC_NEW_MAX; i++) {
        if (memcmp(s_seen[i], pub32, 6u) == 0) return 1u;
    }
    if (srv->public_new_cnt >= (u32)MCSP_PUBLIC_NEW_MAX) return 0u;
    memcpy(s_seen[srv->public_new_cnt], pub32, 6u);
    srv->public_new_cnt++;
    return 1u;
}

u32 mc_spooler_rx_anon_req(NodeState *node, const Packet *pkt, const u8 secret32[32],
                           const u8 *plain, u32 dec_len, Packet *out_reply_pkt) {
    if (!node || !pkt || !secret32 || !plain || !out_reply_pkt) return 0u;
    if (!g_spool_server.enabled || !g_spool_server.partition_valid) return 0u;
    if (dec_len < 20u || dec_len > MCSP_PLAIN_MAX) return 0u;
    if (plain[4] != (u8)ANON_REQ_TYPE_MCSP) return 0u;

    const u8 *client_pub32 = &pkt->payload[1];
    u32 in_acl = spool_acl_has(&g_spool_server, client_pub32);
    if (!g_spool_server.public_mode && !in_acl) {
        g_spool_server.stat_rejected++;
        return 0u;
    }

    u32 now_ms = node->uptime_ms;
    if (!in_acl && g_spool_server.last_anon_ms != 0u &&
        (u32)(now_ms - g_spool_server.last_anon_ms) < (u32)MCSP_RATE_MIN_MS) {
        g_spool_server.stat_rejected++;
        return 0u;
    }
    if (!in_acl && !spool_public_client_ok(&g_spool_server, client_pub32, now_ms)) {
        g_spool_server.stat_rejected++;
        return 0u;
    }
    g_spool_server.last_anon_ms = now_ms ? now_ms : 1u;

    u8 req_plain[MCSP_PLAIN_MAX];
    memcpy(req_plain, plain, dec_len);
    req_plain[4] = (u8)REQ_TYPE_MCSP_PAGE;
    return spool_dispatch_decrypted(node, pkt, client_pub32, secret32,
                                    req_plain, dec_len, out_reply_pkt);
}

/* Forged requests reach this point with only a one-byte address match: use the cache */
static u32 spool_peer_secret(const NodeState *node, const u8 *pub32, u8 *secret32) {
    u32 (*cached)(const NodeState *, const u8 *, u8 *) =
        (u32 (*)(const NodeState *, const u8 *, u8 *))mc_weak_ptr((void *)mc_rptr_peer_secret);
    return cached ? cached(node, pub32, secret32) : mc_ed25519_key_exchange(node->prv_key, pub32, secret32);
}

u32 mc_spooler_rx_req(NodeState *node, const Packet *pkt, Packet *out_reply_pkt) {
    if (!node || !pkt || !out_reply_pkt) return 0u;
    if (!g_spool_server.enabled) return 0u;
    u32 plen = pkt->payload_len;
    if (plen < 20u || plen > MC_MAX_PACKET_PAYLOAD) return 0u;
    if (pkt->payload[0] != node->pub_key[0]) return 0u;

    u8 src_hash = pkt->payload[1];
    u8 secret[32];
    u8 plain[MC_MAX_PACKET_PAYLOAD];

    for (u32 idx = mc_spool_acl_find(&g_spool_server, src_hash, 0u);
         idx < MCSP_ACL_MAX;
         idx = mc_spool_acl_find(&g_spool_server, src_hash, idx + 1u)) {
        const u8 *cand = g_spool_server.acl[idx].pub32;
        if (!spool_peer_secret(node, cand, secret)) continue;
        i32 dec_len = mc_mac_then_decrypt(secret, plain, &pkt->payload[2], plen - 2u);
        if (dec_len < 6) continue;
        if (plain[4] != REQ_TYPE_MCSP_PAGE && plain[4] != REQ_TYPE_MCSP_ACK) {
            return 0u;
        }
        return spool_dispatch_decrypted(node, pkt, cand, secret, plain, (u32)dec_len, out_reply_pkt);
    }

    if (g_spool_server.public_mode) {
        for (u32 i = 0u; i < SPOOL_SESS_MAX; i++) {
            const SpoolSession *s = &g_spool_server.sessions[i];
            if (!s->used || s->client_pub32[0] != src_hash) continue;
            if (!spool_peer_secret(node, s->client_pub32, secret)) continue;
            i32 dec_len = mc_mac_then_decrypt(secret, plain, &pkt->payload[2], plen - 2u);
            if (dec_len < 6) continue;
            if (plain[4] != REQ_TYPE_MCSP_PAGE && plain[4] != REQ_TYPE_MCSP_ACK) {
                return 0u;
            }
            return spool_dispatch_decrypted(node, pkt, s->client_pub32, secret,
                                            plain, (u32)dec_len, out_reply_pkt);
        }
    }
    return 0u;
}

static u32 parse_hex_pub32(const u8 *s, u32 len, u8 out32[32]) {
    if (len < 64u) return 0u;
    for (u32 i = 0u; i < 32u; i++) {
        u8 hi = s[i * 2u], lo = s[i * 2u + 1u];
        u8 hv, lv;
        if (hi >= '0' && hi <= '9') hv = (u8)(hi - '0');
        else if (hi >= 'a' && hi <= 'f') hv = (u8)(hi - 'a' + 10u);
        else if (hi >= 'A' && hi <= 'F') hv = (u8)(hi - 'A' + 10u);
        else return 0u;
        if (lo >= '0' && lo <= '9') lv = (u8)(lo - '0');
        else if (lo >= 'a' && lo <= 'f') lv = (u8)(lo - 'a' + 10u);
        else if (lo >= 'A' && lo <= 'F') lv = (u8)(lo - 'A' + 10u);
        else return 0u;
        out32[i] = (u8)((hv << 4) | lv);
    }
    return 1u;
}

static void spool_mark_prefs_dirty(void) {
    CliPrefs *cp = (CliPrefs *)mc_weak_ptr(&g_cli_prefs);
    if (cp) cp->prefs_dirty = 1u;
}

static void put_hex_bytes(u8 *out, u32 cap, u32 *pos, const u8 *src, u32 len) {
    static const char hx[] = "0123456789ABCDEF";
    for (u32 i = 0u; i < len; i++) {
        mc_buf_putc(out, cap, pos, hx[src[i] >> 4]);
        mc_buf_putc(out, cap, pos, hx[src[i] & 0x0Fu]);
    }
}

u32 mc_spooler_cli(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 cap) {
    if (!cmd || !resp || cap == 0u) return 0u;
    u32 pos = 0u;
    u32 pfx;

    if (mc_str_eq(cmd, cmd_len, "get spooler")) {
        if (!g_spool_server.enabled && g_spool_server.needs_format) {
            mc_buf_puts(resp, cap, &pos, "> off (needs_format)");
            return pos;
        }
        mc_buf_puts(resp, cap, &pos, g_spool_server.enabled ? "> on" : "> off");
        mc_buf_puts(resp, cap, &pos, g_spool_server.public_mode ? " (public)" : " (acl)");
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "set spooler mode public")) {
        g_spool_server.public_mode = 1u;
        spool_mark_prefs_dirty();
        spool_mark_rptr_ui_dirty();
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "set spooler mode acl")) {
        g_spool_server.public_mode = 0u;
        spool_mark_prefs_dirty();
        spool_mark_rptr_ui_dirty();
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "set spooler on")) {
        if (!g_spool_server.partition_valid) {
            mc_buf_puts(resp, cap, &pos,
                        g_spool_server.needs_format ? "ERR: run 'spooler format' first"
                                                    : "ERR: no verified flash partition");
            return pos;
        }
        g_spool_server.enabled = 1u;
        spool_mark_prefs_dirty();
        spool_mark_rptr_ui_dirty();
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "spooler format")) {
        u32 ok = mc_spool_server_format(&g_spool_server);
        if (ok) {
            spool_mark_prefs_dirty();
            spool_mark_rptr_ui_dirty();
        }
        mc_buf_puts(resp, cap, &pos, ok ? "OK" : "ERR: no safe partition");
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "set spooler off")) {
        g_spool_server.enabled = 0u;
        spool_mark_prefs_dirty();
        spool_mark_rptr_ui_dirty();
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "spooler stats")) {
        mc_buf_puts(resp, cap, &pos, "> en=");
        mc_buf_put_u32(resp, cap, &pos, g_spool_server.enabled);
        mc_buf_puts(resp, cap, &pos, g_spool_server.public_mode ? " mode=pub" : " mode=acl");
        mc_buf_puts(resp, cap, &pos, " ep=");
        mc_buf_put_u32(resp, cap, &pos, g_spool_server.epoch_id);
        mc_buf_puts(resp, cap, &pos, " dm=");
        mc_buf_put_u32(resp, cap, &pos, g_spool_server.zones[SPOOL_ZONE_DM].live_count);
        mc_buf_puts(resp, cap, &pos, " grp=");
        mc_buf_put_u32(resp, cap, &pos, g_spool_server.zones[SPOOL_ZONE_GRP].live_count);
        mc_buf_puts(resp, cap, &pos, " srv=");
        mc_buf_put_u32(resp, cap, &pos, g_spool_server.stat_served);
        mc_buf_puts(resp, cap, &pos, " ttl=");
        mc_buf_put_u32(resp, cap, &pos, mc_udiv32(g_spool_server.ttl_secs, 3600u));
        mc_buf_puts(resp, cap, &pos, " fill=");
        mc_buf_put_u32(resp, cap, &pos, spool_total_fill_pct(&g_spool_server));
        mc_buf_puts(resp, cap, &pos, " nf=");
        mc_buf_put_u32(resp, cap, &pos, g_spool_server.needs_format ? 1u : 0u);
        mc_buf_puts(resp, cap, &pos, " ts=");
        mc_buf_put_u32(resp, cap, &pos, spool_is_timesync_ok(node));
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "spooler clear")) {
        mc_spool_server_clear(&g_spool_server, g_spool_server.epoch_id + 1u);
        spool_mark_prefs_dirty();
        spool_mark_rptr_ui_dirty();
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "spooler acl list")) {
        u32 cnt = 0u;
        for (u32 i = 0u; i < MCSP_ACL_MAX; i++) {
            if (g_spool_server.acl[i].used) cnt++;
        }
        mc_buf_puts(resp, cap, &pos, "> acl=");
        mc_buf_put_u32(resp, cap, &pos, cnt);
        for (u32 i = 0u; i < MCSP_ACL_MAX && pos + 14u < cap; i++) {
            if (!g_spool_server.acl[i].used) continue;
            mc_buf_putc(resp, cap, &pos, ' ');
            put_hex_bytes(resp, cap, &pos, g_spool_server.acl[i].pub32, 6u);
        }
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "spooler acl add ")) != 0u) {
        u8 pub32[32];
        if (!parse_hex_pub32(cmd + pfx, cmd_len - pfx, pub32)) {
            mc_buf_puts(resp, cap, &pos, "ERR: need 64 hex chars");
            return pos;
        }
        if (mc_spool_acl_add(&g_spool_server, pub32)) {
            spool_mark_prefs_dirty();
            mc_buf_puts(resp, cap, &pos, "OK");
        } else {
            mc_buf_puts(resp, cap, &pos, "ERR: full");
        }
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "spooler acl del ")) != 0u) {
        u8 pub32[32];
        if (!parse_hex_pub32(cmd + pfx, cmd_len - pfx, pub32)) {
            mc_buf_puts(resp, cap, &pos, "ERR: need 64 hex chars");
            return pos;
        }
        if (mc_spool_acl_del(&g_spool_server, pub32)) {
            spool_mark_prefs_dirty();
            mc_buf_puts(resp, cap, &pos, "OK");
        } else {
            mc_buf_puts(resp, cap, &pos, "ERR: not found");
        }
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "spooler ttl ")) != 0u) {
        u32 hrs = 0u;
        const u8 *s = cmd + pfx;
        u32 n = cmd_len - pfx;
        if (n == 0u) { mc_buf_puts(resp, cap, &pos, "ERR"); return pos; }
        for (u32 i = 0u; i < n; i++) {
            if (s[i] < '0' || s[i] > '9') { mc_buf_puts(resp, cap, &pos, "ERR"); return pos; }
            hrs = hrs * 10u + (u32)(s[i] - '0');
            if (hrs > 720u) break;
        }
        if (hrs == 0u || hrs > 720u) {      /* the same limits as when settings are loaded */
            mc_buf_puts(resp, cap, &pos, "ERR: 1-720 hours");
            return pos;
        }
        g_spool_server.ttl_secs = hrs * 3600u;
        spool_mark_prefs_dirty();
        spool_mark_rptr_ui_dirty();
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    return 0u;
}

static const u8 *sp_match_kv(const u8 *line, const char *pfx) {
    while (*pfx) {
        if (*line != (u8)*pfx) return NULL;
        line++; pfx++;
    }
    return line;
}

static u32 sp_parse_u32(const u8 *s) {
    u32 v = 0u;
    while (*s >= '0' && *s <= '9') {
        v = v * 10u + (u32)(*s - '0');
        s++;
    }
    return v;
}

void mc_spool_prefs_load_kv(const u8 *line) {
    if (!line) return;
    const u8 *v;
    if ((v = sp_match_kv(line, "spooler_enabled=")) != NULL) {
        g_spool_server.enabled = sp_parse_u32(v) ? 1u : 0u;
    } else if ((v = sp_match_kv(line, "spooler_mode=")) != NULL) {
        g_spool_server.public_mode = (sp_parse_u32(v) == (u32)MCSP_MODE_ACL) ? 0u : 1u;
    } else if ((v = sp_match_kv(line, "spooler_ttl=")) != NULL) {
        u32 hrs = sp_parse_u32(v);
        if (hrs > 0u && hrs <= 720u) g_spool_server.ttl_secs = hrs * 3600u;
    } else if ((v = sp_match_kv(line, "spooler_epoch=")) != NULL) {
        u32 ep = sp_parse_u32(v);
        if (ep > 0u) g_spool_server.epoch_id = ep;
    } else if ((v = sp_match_kv(line, "spooler_acl=")) != NULL) {
        u32 n = 0u;
        while (v[n] != 0u && n < 64u) n++;
        u8 pub32[32];
        if (n == 64u && parse_hex_pub32(v, 64u, pub32)) {
            mc_spool_acl_add(&g_spool_server, pub32);
        }
    }
}

void mc_spool_prefs_save_kv(u8 *buf, u32 cap, u32 *pos) {
    if (!buf || !pos) return;
    mc_buf_puts(buf, cap, pos, "spooler_enabled=");
    mc_buf_put_u32(buf, cap, pos, g_spool_server.enabled ? 1u : 0u);
    mc_buf_putc(buf, cap, pos, '\n');

    mc_buf_puts(buf, cap, pos, "spooler_mode=");
    mc_buf_put_u32(buf, cap, pos, g_spool_server.public_mode ? (u32)MCSP_MODE_PUBLIC : (u32)MCSP_MODE_ACL);
    mc_buf_putc(buf, cap, pos, '\n');

    u32 hrs = mc_udiv32(g_spool_server.ttl_secs, 3600u);
    if (hrs == 0u) hrs = 72u;
    mc_buf_puts(buf, cap, pos, "spooler_ttl=");
    mc_buf_put_u32(buf, cap, pos, hrs);
    mc_buf_putc(buf, cap, pos, '\n');

    u32 ep = g_spool_server.epoch_id ? g_spool_server.epoch_id : 1u;
    mc_buf_puts(buf, cap, pos, "spooler_epoch=");
    mc_buf_put_u32(buf, cap, pos, ep);
    mc_buf_putc(buf, cap, pos, '\n');

    for (u32 i = 0u; i < MCSP_ACL_MAX; i++) {
        if (!g_spool_server.acl[i].used) continue;
        mc_buf_puts(buf, cap, pos, "spooler_acl=");
        put_hex_bytes(buf, cap, pos, g_spool_server.acl[i].pub32, 32u);
        mc_buf_putc(buf, cap, pos, '\n');
    }
}
