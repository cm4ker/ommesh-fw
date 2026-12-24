/* ============================================================================
 * MeshCore Freestanding C — MCSP v2.1 Offline Catch-Up / Spooler Engine
 * Zero-heap, Tri-ISA (ARM / RV32 / Xtensa) pilot implementation:
 *  - Self-contained 32B-header 2-zone NOR archive (power-fail commit, CRC-32)
 *  - Unified per-epoch seq_id + per-zone max_evicted_seq (HISTORY_GAP bit7)
 *  - Read-only spooler_acl (no admin escalation, dst_hash from client_pub32[0])
 *  - Strict K=1 paged codec (plain[176], 2-part fragmentation for 149..184B)
 *  - Client engine: recent_tags[8], DeliveredRing, deferred NO_KEY, rollback
 * ============================================================================ */
#include "mc_spooler.h"
#include "mc_comp.h"
#include "mc_ui.h"

extern u32 mc_companion_ingest_archived(NodeState *node, u32 spool_seq,
                                        u8 ptype, const u8 *raw, u32 raw_len) __attribute__((weak));
extern u32 mc_companion_msgq_free_slots(void) __attribute__((weak));
extern u32 mc_companion_msgq_archive_count(void) __attribute__((weak));
extern CliPrefs g_cli_prefs __attribute__((weak));
extern u32 mc_timesync_get_clock_state(void) __attribute__((weak));
extern u8  g_rptr_screen_dirty __attribute__((weak));
extern u8  g_comp_screen_dirty __attribute__((weak));

SpoolServer g_spool_server;
McspClient  g_mcsp_client;

static void spool_mark_rptr_ui_dirty(void) {
    u8 *p = (u8 *)mc_weak_ptr((void *)&g_rptr_screen_dirty);
    if (p) *p = 1u;
}

static void spool_mark_comp_ui_dirty(void) {
    u8 *p = (u8 *)mc_weak_ptr((void *)&g_comp_screen_dirty);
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

u32 mc_spool_mcep_server_active(void) {
    return (g_spool_server.enabled != 0u && g_spool_server.partition_valid != 0u) ? 1u : 0u;
}

u32 mc_spool_mcep_client_ready(void) {
    return 1u;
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

static u32 dm_text_hash4(const u8 *text, u32 text_len) {
    u8 digest[32];
    mc_sha256(text ? text : (const u8 *)"", text_len, digest);
    return mc_rd_le32(digest);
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
 * 2. Normative MCSP v2.1 Wire Codec (Strict Validation)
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

/* RFC v2.1 wire cap (1..26) for backward compatibility with older repeaters;
 * server data pages pack at most 6 items per LoRa frame anyway. */
#define MCSP_WIRE_MAX_ITEMS     26u
#define MCSP_FLAGS_VALID_MASK   (MCSP_FLAG_ZONE_DM | MCSP_FLAG_ZONE_GRP | \
                                 MCSP_FLAG_RESUME_FRAG | MCSP_FLAG_INDEX_ONLY | \
                                 MCSP_FLAG_FETCH_LIST)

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

    u32 is_fetch = (req->flags & MCSP_FLAG_FETCH_LIST) ? 1u : 0u;
    if (is_fetch) {
        if (req->fetch_cnt == 0u || req->fetch_cnt > MCSP_FETCH_MAX_SEQS) return 0u;
    } else if (req->fetch_cnt != 0u) {
        return 0u;
    }

    u32 pos = 24u + (u32)req->ch_cnt;
    if (pos > cap || pos > MCSP_PLAIN_MAX) return 0u;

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
    if (is_fetch) {
        u32 lim = (cap < MCSP_PLAIN_MAX) ? cap : MCSP_PLAIN_MAX;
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
 * 3. Server Archive, 2-Zone Ring, Index & ACL
 * ============================================================================ */
void mc_spool_server_init(SpoolServer *srv) {
    if (!srv) return;
    memset(srv, 0, sizeof(*srv));
    srv->allow_grp   = 1u;
    srv->strict_ttl  = 1u;
    srv->public_mode = 1u; /* MCSP v2.2: open for all companions via ANON_REQ by default */
    srv->ttl_secs    = MCSP_DEFAULT_TTL_S;
    srv->next_seq    = 1u;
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
            if (rsz == 0u) {
                /* Check if erased 0xFFFFFFFF -> end of sector writes */
                if (h.magic == 0xFFFFFFFFu) break;
                /* Corrupted/incomplete tail record from power loss: stop scanning this sector */
                break;
            }
            z->live_count++;
            if (h.seq_id >= srv->next_seq) srv->next_seq = h.seq_id + 1u;
            if (h.boot_gen > srv->max_flash_boot_gen) srv->max_flash_boot_gen = h.boot_gen;
            if (h.clock_qual == 0u && (srv->boot_gen == 0u || h.boot_gen != srv->boot_gen) &&
                h.seq_id > z->max_evicted_seq) {
                z->max_evicted_seq = h.seq_id; /* undatable from now on, see ttl_check_visible() */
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
    if (total_sec < 4u) return 0u; /* minimum 2 sectors per zone (1 active + 1 reserve) */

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

    /* Two-zone mount scans DM then GRP out of global seq order: if live records exceed
     * SPOOL_IDX_CAP, trust idx[] only for strictly-ordered appends after mount. */
    if (srv->zones[SPOOL_ZONE_DM].live_count + srv->zones[SPOOL_ZONE_GRP].live_count > SPOOL_IDX_CAP) {
        srv->idx_floor_seq = (srv->next_seq > 1u) ? (srv->next_seq - 1u) : 0u;
    } else {
        srv->idx_floor_seq = 0u;
    }

    /* Auto-assign a strictly unique boot_gen above any record on flash when boot_gen==0 (B1) */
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
    if (a_end < a_base || b_end < b_base) return 1u; /* overflow -> unsafe */
    return (a_base < b_end && b_base < a_end) ? 1u : 0u;
}

u32 mc_spool_esp_mount_safe(SpoolServer *srv, const SpoolFlashOps *fl,
                            u32 comp_base, u32 comp_size,
                            u32 run_base, u32 run_size,
                            u32 tgt_base, u32 tgt_size,
                            u32 mc_base, u32 mc_size,
                            u32 default_epoch, u16 boot_gen) {
    if (!srv || !fl || !fl->read || !fl->write || !fl->erase_sector) return 0u;

    /* Select upper slice of companion partition (unused on ROLE_REPEATER):
     *   comp_size >= 1 MiB (heltec-v3/v4/paper) -> upper 512 KiB (leaves lower 512 KiB untouched)
     *   comp_size >= 384 KiB (t3s3/xiao-c6)     -> upper 256 KiB (leaves lower 128 KiB untouched) */
    u32 spool_size = 0u;
    if (comp_size >= 0x100000u)      spool_size = 0x80000u;
    else if (comp_size >= 0x60000u)  spool_size = 0x40000u;
    else return 0u;

    u32 spool_base = comp_base + (comp_size - spool_size);
    if (spool_base < 0x10000u) return 0u;
    if ((spool_base & (SPOOL_SECTOR_SIZE - 1u)) != 0u) return 0u;
    if (spool_base + spool_size < spool_base) return 0u;

    /* Strictly forbid any overlap with bootloader/nvs/otadata, ota_0, ota_1, or meshcore */
    if (ranges_overlap(spool_base, spool_size, 0u, 0x10000u)) return 0u;
    if (ranges_overlap(spool_base, spool_size, run_base, run_size)) return 0u;
    if (ranges_overlap(spool_base, spool_size, tgt_base, tgt_size)) return 0u;
    if (ranges_overlap(spool_base, spool_size, mc_base, mc_size)) return 0u;

    /* Guard against overwriting foreign Companion data (MCRS/MCLG/LittleFS) without explicit format */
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
        srv->enabled         = 0u; /* Never run over unformatted foreign data */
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

    /* Deduplicate against pending RAM queue before queuing */
    for (u32 i = 0u; i < srv->pend_count; i++) {
        u32 idx = (srv->pend_head + i) & (SPOOL_PENDING_RX_CAP - 1u);
        if (srv->pend_rx[idx].used && memcmp(srv->pend_rx[idx].pkt_hash8, h8, 8u) == 0) {
            return 0u;
        }
    }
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

        /* Scan sector about to be erased to record max_evicted_seq for HISTORY_GAP */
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

    /* Pilot policy: archive ONLY TXT_MSG (DM) and GRP_TXT (Channels) */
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
    h.flags       = (u8)(z_idx & 1u); /* bit0=zone_dm; NO ack_observed */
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
    idx_push(srv, h.seq_id, addr, tag0, ptype, h.payload_len, (u8)z_idx, clock_qual);
    return h.seq_id;
}

/* ============================================================================
 * 4. Server Request Handling (K=1 Paging, Snapshot, 2-Frag, TTL, HISTORY_GAP)
 * ============================================================================ */
/* Unified authoritative clock + trust sampler for archival TTL (B1):
 * - When TimeSync is linked, clock_qual=2 ONLY if clock_state==TIME_CLOCK_TRUSTED
 *   (never treats boot/restored unsynced RTC as trusted UTC!).
 * - Anchors the first trusted UTC to monotonic uptime_s for current boot_gen. */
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

static u32 ttl_check_visible(const SpoolServer *srv, const SpoolFlashHdr *h,
                             u32 now_ts, u8 now_clock_qual, u32 *out_uncertain) {
    if (out_uncertain) *out_uncertain = 0u;
    if (srv->ttl_secs == 0u) return 1u;

    if (h->clock_qual >= 2u && now_clock_qual >= 2u) {
        if (now_ts >= h->rx_ts) {
            return ((now_ts - h->rx_ts) > srv->ttl_secs) ? 0u : 1u;
        }
        /* now_ts < h->rx_ts (lagging/stepped-back RTC): age is unverifiable (B1)! */
    } else if (h->clock_qual == 0u && now_clock_qual == 0u && h->boot_gen == srv->boot_gen) {
        if (now_ts >= h->rx_ts) {
            return ((now_ts - h->rx_ts) > srv->ttl_secs) ? 0u : 1u;
        }
    } else if (h->clock_qual == 0u && now_clock_qual >= 2u &&
               h->boot_gen == srv->boot_gen && srv->sync_anchored) {
        /* Same boot pre-sync record converted to UTC via trusted anchor (B1) */
        if (srv->sync_uptime_s >= h->rx_ts) {
            u32 delta = srv->sync_uptime_s - h->rx_ts;
            if (srv->sync_utc_s >= delta) {
                u32 est_rx_utc = srv->sync_utc_s - delta;
                if (now_ts >= est_rx_utc) {
                    return ((now_ts - est_rx_utc) > srv->ttl_secs) ? 0u : 1u;
                }
            }
        }
    }
    /* Uptime-stamped records of an earlier boot can never be dated again: skip them for good
     * (mount reported them as HISTORY_GAP), or they would hide every newer record. */
    if (srv->strict_ttl && h->clock_qual == 0u && h->boot_gen != srv->boot_gen) return 0u;
    /* Age cannot be verified across reboot/clock-class change/backward skew */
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
        /* DM tag MUST come from authenticated client_pub32[0] */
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
} SpoolCand;

static void cand_insert_sorted(SpoolCand *cands, u32 *cnt, u32 max_cands,
                               u32 seq_id, u32 addr, u32 sec_end) {
    u32 n = *cnt;
    if (n >= max_cands && seq_id >= cands[n - 1u].seq_id) return;
    u32 pos = 0u;
    while (pos < n && cands[pos].seq_id < seq_id) pos++;
    if (pos < n && cands[pos].seq_id == seq_id) return;
    u32 end = (n < max_cands) ? n : (max_cands - 1u);
    for (u32 j = end; j > pos; j--) cands[j] = cands[j - 1u];
    cands[pos].seq_id  = seq_id;
    cands[pos].addr    = addr;
    cands[pos].sec_end = sec_end;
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

/* Collect up to max_cands lowest-seq_id matching & TTL-visible records in (min_seq..max_seq].
 * Fast path uses in-RAM idx[] (0 SPI reads for non-matching records); cold path performs a
 * single header-only flash pass (no payload read / CRC-32 until record emission). */
static u32 spool_collect_candidates(const SpoolServer *srv, const McspReqPage *req,
                                    u8 client_dm_tag, u32 min_seq, u32 max_seq,
                                    u32 now_ts, u8 now_clock_qual,
                                    SpoolCand *cands, u32 max_cands,
                                    u32 *out_uncertain_blocked) {
    if (out_uncertain_blocked) *out_uncertain_blocked = 0u;
    if (max_cands == 0u || min_seq >= max_seq) return 0u;
    if (max_cands > MCSP_PAGE_MAX_ITEMS) max_cands = MCSP_PAGE_MAX_ITEMS;

    /* Fast path: RAM index completely covers (min_seq .. max_seq] */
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
                cand_insert_sorted(raw, &raw_cnt, need, e->seq_id, e->flash_off, sec_end);
            }
            if (raw_cnt == 0u) break;
            for (u32 i = 0u; i < raw_cnt; i++) {
                SpoolFlashHdr h;
                scan_min = raw[i].seq_id;
                if (!spool_read_hdr(&srv->fl, raw[i].addr, &h)) continue;
                if (h.magic != MCSP_FLASH_MAGIC || h.seq_id != raw[i].seq_id ||
                    h.payload_len == 0u || h.payload_len > MC_MAX_PACKET_PAYLOAD) continue;
                u32 unc = 0u;
                if (ttl_check_visible(srv, &h, now_ts, now_clock_qual, &unc)) {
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

    /* Cold path: single header-only pass across selected flash zones */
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
                    u32 unc = 0u;
                    if (ttl_check_visible(srv, &h, now_ts, now_clock_qual, &unc)) {
                        cand_insert_sorted(cands, &out_cnt, max_cands, h.seq_id, s_base + off, s_end);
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

/* Find the lowest seq_id strictly > min_seq and <= max_seq across selected zones */
static u32 spool_find_next_record(const SpoolServer *srv, const McspReqPage *req,
                                  u8 client_dm_tag, u32 min_seq, u32 max_seq,
                                  u32 now_ts, u8 now_clock_qual,
                                  SpoolFlashHdr *out_h, u8 *out_pay,
                                  u32 *out_uncertain_blocked) {
    u32 cur_min = min_seq;
    while (cur_min < max_seq) {
        SpoolCand c;
        u32 unc = 0u;
        if (!spool_collect_candidates(srv, req, client_dm_tag, cur_min, max_seq,
                                      now_ts, now_clock_qual, &c, 1u, &unc)) {
            if (out_uncertain_blocked) *out_uncertain_blocked = unc;
            return 0u;
        }
        if (spool_verify_record(&srv->fl, c.addr, c.sec_end, out_h, out_pay)) return 1u;
        cur_min = c.seq_id;
    }
    return 0u;
}

static SpoolSession *spool_get_session(SpoolServer *srv, const u8 pub32[32],
                                       u16 sess_id, u32 now_ms, u32 create) {
    SpoolSession *oldest = &srv->sessions[0];
    for (u32 i = 0u; i < SPOOL_SESS_MAX; i++) {
        SpoolSession *s = &srv->sessions[i];
        if (s->used && s->sess_id == sess_id && memcmp(s->client_pub32, pub32, 32u) == 0) {
            s->last_act_ms = now_ms;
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
    oldest->snapshot_head_seq = (srv->next_seq > 1u) ? (srv->next_seq - 1u) : 0u;
    oldest->last_act_ms = now_ms;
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
        SpoolSession *s = spool_get_session(srv, client_pub32, ack.sess_id, now_ms, 0u);
        if (!s || s->last_page_seq != ack.page_seq) {
            /* Stale ACK from old session or mismatched page_seq: ignore cleanly */
            return 0u;
        }
        if (ack.flags & MCSP_ACK_FLAG_DONE) {
            s->used = 0u;
        } else if (ack.flags & MCSP_ACK_FLAG_PAUSED) {
            s->last_frag_seq = 0u;
        }
        return 0u; /* ACK does not require a reply frame */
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

    /* Check epoch mismatch (epoch_id == 0 means client initializes to current epoch) */
    if (req.epoch_id != 0u && req.epoch_id != srv->epoch_id) {
        return write_resp_hdr(out_plain, req.req_tag, MCSP_STATUS_STALE_EPOCH, 0u,
                              req.sess_id, req.page_seq, srv->epoch_id, 0u, 0u);
    }

    /* Compute independent HISTORY_GAP bit across every selected zone */
    u8 gap_bit = 0u;
    if ((req.flags & MCSP_FLAG_ZONE_DM) && req.after_seq < srv->zones[SPOOL_ZONE_DM].max_evicted_seq) {
        gap_bit = MCSP_STATUS_HISTORY_GAP;
    }
    if ((req.flags & MCSP_FLAG_ZONE_GRP) && req.after_seq < srv->zones[SPOOL_ZONE_GRP].max_evicted_seq) {
        gap_bit = MCSP_STATUS_HISTORY_GAP;
    }

    /* RESUME_FRAG requires an existing live session (rejects cleanly after spooler reboot!) */
    SpoolSession *sess = spool_get_session(srv, client_pub32, req.sess_id, now_ms,
                                           (req.flags & MCSP_FLAG_RESUME_FRAG) ? 0u : 1u);
    if (!sess) {
        return write_resp_hdr(out_plain, req.req_tag,
                              (u8)(MCSP_STATUS_STALE_EPOCH | gap_bit), 0u,
                              req.sess_id, req.page_seq, srv->epoch_id, req.after_seq, 0u);
    }

    u32 snap_head = sess->snapshot_head_seq;
    u8 dm_tag = client_pub32[0];

    /* 1. Resume fragment continuation */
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
                                    sess->last_frag_seq, now_ts, now_clock_qual,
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
        u32 snap_rem = (snap_head > scan_end) ? (snap_head - scan_end) : 0u;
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
        if (is_final) {
            /* Keep sess->last_frag_seq intact until the next non-RESUME request or ACK
             * so that a dropped final fragment can be retried idempotently! */
            srv->stat_served++;
        }
        sess->last_page_seq = req.page_seq;
        sess->last_scan_end_seq = scan_end;
        return pos + 8u + rem;
    }

    /* 2a. MCSP v2.2 compact hash index scan (up to 25 x [varint delta][hash5] per page) */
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
                                                now_ts, now_clock_qual, cands, want, &unc_blocked);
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
        return pos;
    }

    /* 2b. MCSP v2.2 selective fetch of client-requested seq_ids (with full ACL/TTL/CRC enforcement) */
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
                                        now_ts, now_clock_qual, &h, pay, &unc) ||
                h.seq_id != tseq) {
                if (unc != 0u) {
                    unc_blocked = unc;
                    break;
                }
                /* Record was evicted, TTL-expired, or does not match client's DM tag / channels */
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
        return pos;
    }

    /* 2c. Normal page scan within (after_seq .. snap_head] (single-pass batch up to MCSP_PAGE_MAX_ITEMS) */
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
                                            now_ts, now_clock_qual, cands, want, &unc_blocked);
        if (ccnt == 0u) {
            if (unc_blocked == 0u) {
                /* No more matching records up to snap_head */
                scan_end = snap_head;
            }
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
                    /* Already packed whole item(s); deliver long record on next page */
                    page_full = 1u;
                    break;
                }
                /* Emit Fragment 1 (offset 0, 146B) */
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
            /* Exhausted matching records up to snap_head (unless stopped by strict TTL) */
            if (unc_blocked == 0u) scan_end = snap_head;
            break;
        }
    }

    if (item_cnt == 0u && unc_blocked != 0u) {
        /* Strict TTL temporarily hides a record whose clock cannot be verified yet */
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

    /* Learn reverse DIRECT path whenever a FLOOD request arrives via intermediate repeaters */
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
        /* Reply FLOOD once so Companion also learns the forward [R1..Rn] route through standard repeaters */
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

    /* Public anti-DoS rate-limit on non-ACL ANON_REQ bursts */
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

    /* Translate ANON_REQ_TYPE_MCSP (0x1F) -> REQ_TYPE_MCSP_PAGE (0x0A) and process */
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

    /* 1. Try explicit read-only spooler_acl entries */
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

    /* 2. In public mode, also match active ephemeral sessions opened via MC_PT_ANON_REQ */
    if (g_spool_server.public_mode) {
        for (u32 i = 0u; i < SPOOL_SESS_MAX; i++) {
            const SpoolSession *s = &g_spool_server.sessions[i];
            if (!s->used || s->client_pub32[0] != src_hash) continue;
            if (!spool_peer_secret(node, s->client_pub32, secret)) continue;
            i32 dec_len = mc_mac_then_decrypt(secret, plain, &pkt->payload[2], plen - 2u);
            if (dec_len < 6) continue;
            if (plain[4] != REQ_TYPE_MCSP_PAGE && plain[4] != REQ_TYPE_MCSP_ACK) {
                return 0u; /* Ephemeral public session NEVER grants admin CLI/status */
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

/* ============================================================================
 * 6. Client Engine: DeliveredRing, recent_tags[8], Reassembly, Deferred, Rollback
 * ============================================================================ */
void mc_mcsp_client_init(McspClient *cli) {
    if (!cli) return;
    memset(cli, 0, sizeof(*cli));
}

void mc_mcsp_client_note_delivered_pkt(McspClient *cli, const u8 pkt_hash8[8], u32 spool_seq) {
    if (!cli || !pkt_hash8) return;
    if (spool_seq == 0u) {
        /* Live RX / own TX goes into dedicated live ring (never overwritten by archive ingest!) */
        u32 pos = cli->live_pkt_pos & (SPOOL_LIVE_PKT_CAP - 1u);
        cli->live_pkt_pos++;
        memcpy(cli->live_pkts[pos], pkt_hash8, 8u);
        if (cli->live_pkt_cnt < SPOOL_LIVE_PKT_CAP) cli->live_pkt_cnt++;
        return;
    }
    u32 pos = cli->deliv_pkt_pos & (SPOOL_DELIV_PKT_CAP - 1u);
    cli->deliv_pkt_pos++;
    cli->deliv_pkts[pos].used = 1u;
    memcpy(cli->deliv_pkts[pos].pkt_hash8, pkt_hash8, 8u);
    cli->deliv_pkts[pos].spool_seq = spool_seq;
}

u32 mc_mcsp_client_is_delivered_pkt(const McspClient *cli, const u8 pkt_hash8[8]) {
    if (!cli || !pkt_hash8) return 0u;
    u32 lcnt = cli->live_pkt_cnt;
    if (lcnt > SPOOL_LIVE_PKT_CAP) lcnt = SPOOL_LIVE_PKT_CAP;
    for (u32 i = 0u; i < lcnt; i++) {
        if (memcmp(cli->live_pkts[i], pkt_hash8, 8u) == 0) return 1u;
    }
    for (u32 i = 0u; i < SPOOL_DELIV_PKT_CAP; i++) {
        if (cli->deliv_pkts[i].used &&
            memcmp(cli->deliv_pkts[i].pkt_hash8, pkt_hash8, 8u) == 0) {
            return 1u;
        }
    }
    return 0u;
}

u32 mc_mcsp_client_has_hash5(const McspClient *cli, const u8 hash5[MCSP_INDEX_HASH_LEN]) {
    if (!cli || !hash5) return 0u;
    u32 lcnt = cli->live_pkt_cnt;
    if (lcnt > SPOOL_LIVE_PKT_CAP) lcnt = SPOOL_LIVE_PKT_CAP;
    for (u32 i = 0u; i < lcnt; i++) {
        if (memcmp(cli->live_pkts[i], hash5, MCSP_INDEX_HASH_LEN) == 0) return 1u;
    }
    for (u32 i = 0u; i < SPOOL_DELIV_PKT_CAP; i++) {
        if (cli->deliv_pkts[i].used &&
            memcmp(cli->deliv_pkts[i].pkt_hash8, hash5, MCSP_INDEX_HASH_LEN) == 0) {
            return 1u;
        }
    }
    return 0u;
}

void mc_mcsp_client_note_delivered_dm(McspClient *cli, const u8 sender_pub6[6],
                                      u8 txt_type, u32 sender_ts,
                                      const u8 *text, u32 text_len, u32 spool_seq) {
    if (!cli || !sender_pub6) return;
    u32 th = dm_text_hash4(text, text_len);
    if (spool_seq == 0u) {
        u32 pos = cli->live_dm_pos & (SPOOL_LIVE_DM_CAP - 1u);
        cli->live_dm_pos++;
        McspLiveDm *d = &cli->live_dms[pos];
        d->used       = 1u;
        d->txt_type   = txt_type;
        memcpy(d->sender_pub6, sender_pub6, 6u);
        d->sender_ts  = sender_ts;
        d->text_hash4 = th;
        return;
    }
    u32 pos = cli->deliv_dm_pos & (SPOOL_DELIV_DM_CAP - 1u);
    cli->deliv_dm_pos++;
    McspDelivDm *d = &cli->deliv_dms[pos];
    d->used       = 1u;
    d->txt_type   = txt_type;
    memcpy(d->sender_pub6, sender_pub6, 6u);
    d->sender_ts  = sender_ts;
    d->text_hash4 = th;
    d->spool_seq  = spool_seq;
}

u32 mc_mcsp_client_is_delivered_dm(const McspClient *cli, const u8 sender_pub6[6],
                                   u8 txt_type, u32 sender_ts,
                                   const u8 *text, u32 text_len) {
    if (!cli || !sender_pub6) return 0u;
    u32 th = dm_text_hash4(text, text_len);
    for (u32 i = 0u; i < SPOOL_LIVE_DM_CAP; i++) {
        const McspLiveDm *d = &cli->live_dms[i];
        if (d->used && d->txt_type == txt_type && d->sender_ts == sender_ts &&
            d->text_hash4 == th && memcmp(d->sender_pub6, sender_pub6, 6u) == 0) {
            return 1u;
        }
    }
    for (u32 i = 0u; i < SPOOL_DELIV_DM_CAP; i++) {
        const McspDelivDm *d = &cli->deliv_dms[i];
        if (d->used && d->txt_type == txt_type && d->sender_ts == sender_ts &&
            d->text_hash4 == th && memcmp(d->sender_pub6, sender_pub6, 6u) == 0) {
            return 1u;
        }
    }
    return 0u;
}

void mc_mcsp_client_on_evicted(McspClient *cli, u32 spool_seq, const u8 pkt_hash8[8]) {
    if (!cli) return;
    if (pkt_hash8) {
        for (u32 i = 0u; i < SPOOL_DELIV_PKT_CAP; i++) {
            if (cli->deliv_pkts[i].used &&
                memcmp(cli->deliv_pkts[i].pkt_hash8, pkt_hash8, 8u) == 0) {
                cli->deliv_pkts[i].used = 0u;
            }
        }
    }
    if (spool_seq != 0u) {
        for (u32 i = 0u; i < SPOOL_DELIV_DM_CAP; i++) {
            if (cli->deliv_dms[i].used && cli->deliv_dms[i].spool_seq == spool_seq) {
                cli->deliv_dms[i].used = 0u;
            }
        }
        /* Roll back RAM cursor so evicted archived item will be re-requested cleanly */
        for (u32 c = 0u; c < SPOOL_CURSOR_SLOTS; c++) {
            McspCursorSlot *cs = &cli->cursors[c];
            if (cs->used && cs->cursor_ram >= spool_seq) {
                cs->cursor_ram = spool_seq - 1u;
            }
        }
    }
}

static void mcsp_maybe_commit_flash_cursor(McspClient *cli, McspCursorSlot *cs) {
    if (!cli || !cs || !cs->used) return;
    if (cs->cursor_ram <= cs->cursor_flash) {
        if (cs->cursor_flash > cs->cursor_saved &&
            (!mc_companion_msgq_archive_count || mc_companion_msgq_archive_count() == 0u)) {
            spool_mark_prefs_dirty();
        }
        return;
    }
    if (mc_companion_msgq_archive_count && mc_companion_msgq_archive_count() != 0u) return;
    u32 cap_seq = cs->cursor_ram;
    for (u32 i = 0u; i < SPOOL_DEFERRED_MAX; i++) {
        if (cli->deferred[i].used && cli->deferred[i].rec_seq > 0u) {
            u32 lim = cli->deferred[i].rec_seq - 1u;
            if (lim < cap_seq) cap_seq = lim;
        }
    }
    if (cap_seq > cs->cursor_flash) {
        cs->cursor_flash = cap_seq;
        if (cs->cursor_flash > cs->cursor_saved) {
            spool_mark_prefs_dirty();
        }
    }
}

void mc_mcsp_client_on_drained(McspClient *cli, u32 spool_seq) {
    if (!cli || spool_seq == 0u) return;
    for (u32 c = 0u; c < SPOOL_CURSOR_SLOTS; c++) {
        McspCursorSlot *cs = &cli->cursors[c];
        if (cs->used && spool_seq <= cs->cursor_ram && spool_seq > cs->cursor_flash) {
            cs->cursor_flash = spool_seq;
        }
        mcsp_maybe_commit_flash_cursor(cli, cs);
    }
}

McspCursorSlot *mc_mcsp_client_get_cursor(McspClient *cli, const u8 peer_pub32[32],
                                          u32 epoch_id, u8 zone_mask, u8 sub_ver, u32 create) {
    if (!cli || !peer_pub32) return NULL;
    McspCursorSlot *free_slot = NULL;
    for (u32 i = 0u; i < SPOOL_CURSOR_SLOTS; i++) {
        McspCursorSlot *c = &cli->cursors[i];
        if (c->used && c->epoch_id == epoch_id && c->zone_mask == zone_mask &&
            c->sub_ver == sub_ver && memcmp(c->spooler_pub32, peer_pub32, 32u) == 0) {
            return c;
        }
        if (!c->used && !free_slot) free_slot = c;
    }
    if (!create) return NULL;
    if (!free_slot) free_slot = &cli->cursors[0];
    memset(free_slot, 0, sizeof(*free_slot));
    free_slot->used = 1u;
    memcpy(free_slot->spooler_pub32, peer_pub32, 32u);
    free_slot->epoch_id  = epoch_id;
    free_slot->zone_mask = zone_mask;
    free_slot->sub_ver   = sub_ver;
    return free_slot;
}

static void record_recent_tag(McspClient *cli, u32 tag, u8 peer_pub0) {
    u32 p = cli->recent_tag_pos & (SPOOL_RECENT_TAGS - 1u);
    cli->recent_tag_pos++;
    cli->recent_tags[p] = tag;
    cli->recent_peer_pub0[p] = peer_pub0;
}

u32 mc_mcsp_client_start_session(McspClient *cli, const u8 peer_pub32[32],
                                 u8 zone_mask, u8 sub_ver,
                                 const u8 *ch_hashes, u8 ch_cnt, u16 sess_id) {
    if (!cli || !peer_pub32 || ch_cnt > MCSP_MAX_CHANNELS) return 0u;
    cli->active = 1u;
    cli->paused_queue = 0u;
    cli->history_gap_seen = 0u;
    memcpy(cli->peer_pub32, peer_pub32, 32u);
    cli->zone_mask = zone_mask;
    cli->sub_ver   = sub_ver;
    cli->ch_cnt    = ch_cnt;
    if (ch_cnt > 0u && ch_hashes) memcpy(cli->ch_hashes, ch_hashes, ch_cnt);
    cli->sess_id   = sess_id;
    cli->page_seq  = 0u;
    cli->frag.valid = 0u;
    cli->tx_state  = MCSP_TX_SEND_REQ;
    cli->retry_cnt = 0u;
    cli->session_established = 0u;
    cli->peer_path_valid     = 0u;
    cli->peer_path_len       = 0u;
    cli->final_ack_flags  = 0u;
    cli->final_ack_reason = 0u;
    cli->stat_rx_pages    = 0u;
    cli->stat_rx_items    = 0u;
    cli->last_snap_rem    = 0u;
    cli->snap_total       = 0u;

    /* Find existing cursor for this (peer, zone_mask, sub_ver) if any */
    cli->active_epoch_id = 0u;
    u32 start_cursor = 0u;
    for (u32 i = 0u; i < SPOOL_CURSOR_SLOTS; i++) {
        McspCursorSlot *c = &cli->cursors[i];
        if (c->used && c->zone_mask == zone_mask && c->sub_ver == sub_ver &&
            memcmp(c->spooler_pub32, peer_pub32, 32u) == 0) {
            cli->active_epoch_id = c->epoch_id;
            start_cursor = c->cursor_ram;
            break;
        }
    }
    /* MCSP v2.2: use compact INDEX_ONLY scan whenever we have live packets to skip;
     * cold start (live_pkt_cnt == 0) goes straight to OK_DATA with 0% overhead. */
    cli->use_index         = (cli->live_pkt_cnt > 0u) ? 1u : 0u;
    cli->index_done        = 0u;
    cli->in_fetch          = 0u;
    cli->idx_fallback_done = 0u;
    cli->idx_pages_seen    = 0u;
    cli->want_cnt          = 0u;
    cli->last_req_flags    = 0u;
    cli->scan_cursor       = start_cursor;
    cli->last_req_after_seq = start_cursor;
    return 1u;
}

u32 mc_mcsp_client_build_next_req(McspClient *cli, u32 new_req_tag,
                                  u32 free_msgq_slots, u32 is_retry,
                                  u8 *out_plain, u32 cap) {
    if (!cli || !cli->active || !out_plain) return 0u;
    if (free_msgq_slots <= MCSP_LIVE_RESERVE) {
        cli->paused_queue = 1u;
        return 0u;
    }
    u32 max_items = free_msgq_slots - MCSP_LIVE_RESERVE;
    if (max_items > MCSP_WIRE_MAX_ITEMS) {
        max_items = MCSP_WIRE_MAX_ITEMS;
    }
    if (max_items > (COMP_MSGQ_SLOTS - MCSP_LIVE_RESERVE)) {
        max_items = COMP_MSGQ_SLOTS - MCSP_LIVE_RESERVE;
    }

    if (!is_retry || cli->page_seq == 0u) {
        cli->page_seq++;
    }
    cli->active_req_tag = new_req_tag;
    record_recent_tag(cli, new_req_tag, cli->peer_pub32[0]);

    u32 after_seq = 0u;
    if (cli->active_epoch_id != 0u) {
        McspCursorSlot *c = mc_mcsp_client_get_cursor(cli, cli->peer_pub32,
                                                      cli->active_epoch_id,
                                                      cli->zone_mask, cli->sub_ver, 0u);
        if (c) after_seq = c->cursor_ram;
    }

    McspReqPage req;
    memset(&req, 0, sizeof(req));
    req.req_tag   = new_req_tag;
    req.op        = REQ_TYPE_MCSP_PAGE;
    req.ver       = MCSP_PROTO_VER;
    req.flags     = cli->zone_mask;
    req.max_items = (u8)max_items;
    req.sess_id   = cli->sess_id;
    req.page_seq  = cli->page_seq;
    req.epoch_id  = cli->active_epoch_id;
    req.after_seq = after_seq;
    req.sub_ver   = cli->sub_ver;
    req.ch_cnt    = cli->ch_cnt;
    if (cli->ch_cnt > 0u) memcpy(req.ch_hashes, cli->ch_hashes, cli->ch_cnt);

    if (cli->frag.valid) {
        req.flags |= MCSP_FLAG_RESUME_FRAG;
        req.frag_want = cli->frag.have_len;
    } else if (cli->in_fetch && cli->want_cnt > 0u) {
        req.flags |= MCSP_FLAG_FETCH_LIST;
        req.after_seq = (cli->want_seqs[0] > 0u) ? (cli->want_seqs[0] - 1u) : 0u;
        req.fetch_cnt = cli->want_cnt;
        if (req.fetch_cnt > MCSP_FETCH_MAX_SEQS) req.fetch_cnt = MCSP_FETCH_MAX_SEQS;
        memcpy(req.fetch_seqs, cli->want_seqs, req.fetch_cnt * sizeof(u32));
    } else if (cli->use_index && !cli->index_done) {
        req.flags |= MCSP_FLAG_INDEX_ONLY;
        req.after_seq = (cli->scan_cursor > after_seq) ? cli->scan_cursor : after_seq;
        req.max_items = MCSP_INDEX_MAX_ITEMS;
    }

    cli->last_req_flags     = req.flags;
    cli->last_req_after_seq = req.after_seq;
    return mc_mcsp_encode_req(&req, out_plain, cap);
}

u32 mc_mcsp_client_is_mcsp_resp(McspClient *cli, const u8 peer_pub32[32],
                                const u8 *plain, u32 dec_len) {
    if (!cli || !peer_pub32 || !plain || dec_len < 6u) return 0u;
    if (plain[4] != RESP_MCSP_PAGE) return 0u;
    u32 tag = mc_rd_le32(plain);
    for (u32 i = 0u; i < SPOOL_RECENT_TAGS; i++) {
        if (cli->recent_tags[i] == tag && cli->recent_peer_pub0[i] == peer_pub32[0]) {
            return 1u;
        }
    }
    return 0u;
}

/* Park a record we cannot decrypt yet. The archive also holds traffic of strangers whose
 * one-byte tag matches ours, so these slots do fill up: drop the longest waiting record
 * then, never the cursor's progress. */
static void store_deferred(McspClient *cli, u32 epoch_id, u32 rec_seq,
                           u8 ptype, const u8 *raw, u8 raw_len, u8 reason, u32 now_ms) {
    McspDeferredRec *slot = NULL;
    for (u32 i = 0u; i < SPOOL_DEFERRED_MAX; i++) {
        if (cli->deferred[i].used && cli->deferred[i].rec_seq == rec_seq &&
            cli->deferred[i].epoch_id == epoch_id) {
            return;
        }
    }
    for (u32 i = 0u; i < SPOOL_DEFERRED_MAX; i++) {
        McspDeferredRec *d = &cli->deferred[i];
        if (!d->used) { slot = d; break; }
        if (!slot || (u32)(now_ms - d->stored_ms) > (u32)(now_ms - slot->stored_ms) ||
            (d->stored_ms == slot->stored_ms && d->rec_seq < slot->rec_seq)) slot = d;
    }
    if (slot->used) cli->history_gap_seen = 1u;
    slot->used      = 1u;
    slot->ptype     = ptype;
    slot->raw_len   = raw_len;
    slot->reason    = reason;
    slot->rec_seq   = rec_seq;
    slot->epoch_id  = epoch_id;
    slot->stored_ms = now_ms;
    memcpy(slot->raw, raw, raw_len);
}

static void mcsp_client_drop_want_upto(McspClient *cli, u32 seq_upto) {
    u32 keep = 0u;
    for (u32 i = 0u; i < cli->want_cnt && i < MCSP_FETCH_MAX_SEQS; i++) {
        if (cli->want_seqs[i] > seq_upto) {
            cli->want_seqs[keep++] = cli->want_seqs[i];
        }
    }
    cli->want_cnt = (u8)keep;
}

static void mcsp_client_finish_fetch_step(McspClient *cli, McspCursorSlot *cur,
                                          u32 delivered_upto, u32 halted) {
    mcsp_client_drop_want_upto(cli, delivered_upto);
    if (halted) {
        if (delivered_upto > cur->cursor_ram) cur->cursor_ram = delivered_upto;
        cli->want_cnt   = 0u;
        cli->in_fetch   = 0u;
        cli->index_done = 0u;
        cli->final_ack_flags  = MCSP_ACK_FLAG_PAUSED;
        cli->final_ack_reason = cli->paused_queue ? 1u : 2u;
        cli->tx_state = MCSP_TX_SEND_FINAL_ACK;
        return;
    }
    if (cli->want_cnt > 0u) {
        u32 safe_cur = (cli->want_seqs[0] > 0u) ? (cli->want_seqs[0] - 1u) : 0u;
        if (safe_cur > cur->cursor_ram) cur->cursor_ram = safe_cur;
        mcsp_maybe_commit_flash_cursor(cli, cur);
        cli->tx_state  = MCSP_TX_SEND_REQ;
        cli->retry_cnt = 0u;
        return;
    }
    /* All queued misses up to scan_cursor are now delivered */
    cli->in_fetch = 0u;
    if (cli->scan_cursor > cur->cursor_ram) cur->cursor_ram = cli->scan_cursor;
    mcsp_maybe_commit_flash_cursor(cli, cur);
    if (cli->index_done) {
        cli->active = 0u;
        cli->final_ack_flags  = MCSP_ACK_FLAG_DONE;
        cli->final_ack_reason = 0u;
        cli->tx_state = MCSP_TX_SEND_FINAL_ACK;
    } else {
        cli->tx_state  = MCSP_TX_SEND_REQ;
        cli->retry_cnt = 0u;
    }
}

u32 mc_mcsp_client_handle_resp(McspClient *cli, NodeState *node,
                               const u8 peer_pub32[32],
                               const u8 *plain, u32 dec_len, u32 now_ms) {
    if (!cli || !peer_pub32 || !plain) return 0u;
    if (!mc_mcsp_client_is_mcsp_resp(cli, peer_pub32, plain, dec_len)) return 0u;

    /* Consume late/stale response silently so it NEVER leaks into STATUS/LOGIN */
    McspRespHdr hdr;
    if (!mc_mcsp_decode_resp_hdr(plain, dec_len, &hdr)) return 1u;
    if (!cli->active || hdr.req_tag != cli->active_req_tag ||
        hdr.sess_id != cli->sess_id || hdr.page_seq != cli->page_seq ||
        memcmp(peer_pub32, cli->peer_pub32, 32u) != 0) {
        return 1u; /* Consumed & ignored as stale! */
    }

    cli->last_status = hdr.status;
    if (hdr.status & MCSP_STATUS_HISTORY_GAP) cli->history_gap_seen = 1u;
    u8 st = hdr.status & MCSP_STATUS_TYPE_MASK;

    if (st == MCSP_STATUS_STALE_EPOCH) {
        /* Drop partial fragment & switch to new epoch cursor starting at 0 */
        cli->frag.valid     = 0u;
        cli->in_fetch       = 0u;
        cli->index_done     = 0u;
        cli->want_cnt       = 0u;
        cli->scan_cursor    = 0u;
        cli->idx_pages_seen = 0u;
        cli->active_epoch_id = hdr.epoch_id;
        mc_mcsp_client_get_cursor(cli, peer_pub32, hdr.epoch_id, cli->zone_mask, cli->sub_ver, 1u);
        cli->tx_state = MCSP_TX_SEND_REQ;
        cli->retry_cnt = 0u;
        return 1u;
    }
    if (st == MCSP_STATUS_BAD_REQ &&
        (cli->last_req_flags & (MCSP_FLAG_INDEX_ONLY | MCSP_FLAG_FETCH_LIST)) != 0u &&
        cli->idx_fallback_done == 0u) {
        /* Backward-compat: older v2.1 Spooler rejected v2.2 flags -> fall back to v2.1 DATA */
        cli->use_index         = 0u;
        cli->in_fetch          = 0u;
        cli->index_done        = 0u;
        cli->want_cnt          = 0u;
        cli->idx_fallback_done = 1u;
        cli->frag.valid        = 0u;
        cli->tx_state          = MCSP_TX_SEND_REQ;
        cli->retry_cnt         = 0u;
        return 1u;
    }
    if (st == MCSP_STATUS_BUSY || st == MCSP_STATUS_BAD_REQ || st == MCSP_STATUS_FORBIDDEN) {
        if (st == MCSP_STATUS_BAD_REQ) cli->frag.valid = 0u;
        cli->active = 0u;
        cli->tx_state = MCSP_TX_IDLE;
        return 1u;
    }

    cli->active_epoch_id = hdr.epoch_id;
    cli->session_established = 1u;
    cli->stat_rx_pages++;
    cli->last_snap_rem = hdr.snap_rem;
    {
        u32 est = (u32)cli->stat_rx_items + (u32)hdr.snap_rem;
        if (est > (u32)cli->snap_total) {
            cli->snap_total = (u16)(est > 65535u ? 65535u : est);
        }
    }
    spool_mark_comp_ui_dirty();
    McspCursorSlot *cur = mc_mcsp_client_get_cursor(cli, peer_pub32, hdr.epoch_id,
                                                    cli->zone_mask, cli->sub_ver, 1u);
    if (!cur) return 1u;

    if (st == MCSP_STATUS_INDEX_DATA) {
        u32 pos = 22u;
        u32 prev_seq = cli->last_req_after_seq;
        u32 page_misses = 0u;
        u32 overflowed = 0u;
        u32 last_tracked = prev_seq;
        u32 bad_idx = 0u;

        for (u32 i = 0u; i < hdr.item_cnt; i++) {
            u32 delta = 0u;
            if (!varint_u32_read(plain, dec_len, &pos, &delta) || delta == 0u ||
                pos + MCSP_INDEX_HASH_LEN > dec_len) {
                bad_idx = 1u;
                break;
            }
            u32 rec_seq = prev_seq + delta;
            if (rec_seq <= prev_seq) { bad_idx = 1u; break; }
            prev_seq = rec_seq;
            const u8 *h5 = plain + pos;
            pos += MCSP_INDEX_HASH_LEN;

            if (!mc_mcsp_client_has_hash5(cli, h5)) {
                page_misses++;
                if (cli->want_cnt < MCSP_FETCH_MAX_SEQS) {
                    cli->want_seqs[cli->want_cnt++] = rec_seq;
                    last_tracked = rec_seq;
                } else {
                    overflowed = 1u;
                }
            } else if (!overflowed) {
                last_tracked = rec_seq;
            }
        }

        if (bad_idx) {
            cli->use_index         = 0u;
            cli->in_fetch          = 0u;
            cli->index_done        = 0u;
            cli->want_cnt          = 0u;
            cli->idx_fallback_done = 1u;
            cli->tx_state          = MCSP_TX_SEND_REQ;
            cli->retry_cnt         = 0u;
            return 1u;
        }

        /* Adaptive switch: if 1st full index page has >=90% misses (offline burst),
         * switch remaining catchup directly to classic OK_DATA with <2% overhead. */
        if (cli->idx_pages_seen == 0u && hdr.item_cnt >= 20u &&
            page_misses * 10u >= (u32)hdr.item_cnt * 9u) {
            cli->idx_pages_seen = 1u;
            cli->use_index      = 0u;
            cli->in_fetch       = 0u;
            cli->index_done     = 0u;
            cli->want_cnt       = 0u;
            cli->tx_state       = MCSP_TX_SEND_REQ;
            cli->retry_cnt      = 0u;
            return 1u;
        }
        cli->idx_pages_seen++;

        u32 eff_end = overflowed ? last_tracked : hdr.scan_end_seq;
        u32 reached_end = (!overflowed && hdr.snap_rem == 0u) ? 1u : 0u;
        if (eff_end > cli->scan_cursor) cli->scan_cursor = eff_end;

        if (cli->want_cnt == 0u) {
            if (cli->scan_cursor > cur->cursor_ram) cur->cursor_ram = cli->scan_cursor;
            mcsp_maybe_commit_flash_cursor(cli, cur);
            if (reached_end) {
                cli->active = 0u;
                cli->final_ack_flags  = MCSP_ACK_FLAG_DONE;
                cli->final_ack_reason = 0u;
                cli->tx_state = MCSP_TX_SEND_FINAL_ACK;
            } else {
                cli->tx_state  = MCSP_TX_SEND_REQ;
                cli->retry_cnt = 0u;
            }
        } else {
            u32 safe_cur = (cli->want_seqs[0] > 0u) ? (cli->want_seqs[0] - 1u) : 0u;
            if (safe_cur > cur->cursor_ram) cur->cursor_ram = safe_cur;
            if (reached_end) cli->index_done = 1u;
            if (cli->index_done || overflowed || cli->want_cnt >= 12u) {
                cli->in_fetch = 1u;
            }
            cli->tx_state  = MCSP_TX_SEND_REQ;
            cli->retry_cnt = 0u;
        }
        return 1u;
    }

    if (st == MCSP_STATUS_EMPTY) {
        if (cli->in_fetch) {
            mcsp_client_finish_fetch_step(cli, cur, hdr.scan_end_seq, 0u);
            return 1u;
        }
        if (cli->use_index) {
            if (hdr.scan_end_seq > cli->scan_cursor) cli->scan_cursor = hdr.scan_end_seq;
            if (cli->want_cnt > 0u) {
                if (hdr.snap_rem == 0u) {
                    cli->index_done = 1u;
                    cli->in_fetch   = 1u;
                }
                cli->tx_state  = MCSP_TX_SEND_REQ;
                cli->retry_cnt = 0u;
                return 1u;
            }
            if (cli->scan_cursor > cur->cursor_ram) cur->cursor_ram = cli->scan_cursor;
            mcsp_maybe_commit_flash_cursor(cli, cur);
            if (hdr.snap_rem == 0u) {
                cli->active = 0u;
                cli->final_ack_flags  = MCSP_ACK_FLAG_DONE;
                cli->final_ack_reason = 0u;
                cli->tx_state = MCSP_TX_SEND_FINAL_ACK;
            } else {
                cli->tx_state  = MCSP_TX_SEND_REQ;
                cli->retry_cnt = 0u;
            }
            return 1u;
        }
        if (hdr.scan_end_seq > cur->cursor_ram) cur->cursor_ram = hdr.scan_end_seq;
        mcsp_maybe_commit_flash_cursor(cli, cur);
        if (hdr.snap_rem == 0u) {
            cli->active = 0u;
            cli->final_ack_flags = MCSP_ACK_FLAG_DONE;
            cli->final_ack_reason = 0u;
            cli->tx_state = MCSP_TX_SEND_FINAL_ACK;
        } else {
            cli->tx_state = MCSP_TX_SEND_REQ;
            cli->retry_cnt = 0u;
        }
        return 1u;
    }

    /* Re-check free msgq slots upon arrival (queue may have filled while in flight!) */
    if (st == MCSP_STATUS_FRAG_DATA) {
        if (hdr.item_cnt != 1u || dec_len < 30u) return 1u;
        u32 rec_seq   = mc_rd_le32(plain + 22u);
        u8  ptype     = plain[26];
        u8  total_len = plain[27];
        u8  frag_off  = plain[28];
        u8  frag_len  = plain[29];
        if (total_len == 0u || total_len > MC_MAX_PACKET_PAYLOAD ||
            frag_len == 0u || (u32)frag_off + (u32)frag_len > (u32)total_len ||
            30u + (u32)frag_len > dec_len) {
            cli->frag.valid = 0u;
            return 1u;
        }
        if (frag_off == 0u) {
            cli->frag.valid     = 1u;
            cli->frag.epoch_id  = hdr.epoch_id;
            cli->frag.sess_id   = hdr.sess_id;
            cli->frag.rec_seq   = rec_seq;
            cli->frag.ptype     = ptype;
            cli->frag.total_len = total_len;
            cli->frag.have_len  = frag_len;
            memcpy(cli->frag.buf, plain + 30u, frag_len);
        } else {
            if (!cli->frag.valid || cli->frag.epoch_id != hdr.epoch_id ||
                cli->frag.sess_id != hdr.sess_id || cli->frag.rec_seq != rec_seq ||
                cli->frag.ptype != ptype || cli->frag.total_len != total_len ||
                cli->frag.have_len != frag_off) {
                cli->frag.valid = 0u;
                return 1u;
            }
            memcpy(cli->frag.buf + frag_off, plain + 30u, frag_len);
            cli->frag.have_len = (u8)(frag_off + frag_len);
        }

        if (cli->frag.have_len == cli->frag.total_len) {
            u32 rc = mc_companion_ingest_archived
                ? mc_companion_ingest_archived(node, rec_seq, ptype, cli->frag.buf, total_len)
                : MCSP_INGEST_ACCEPTED;
            if (rc == MCSP_INGEST_QUEUE_FULL) {
                cli->paused_queue = 1u;
                cli->frag.valid = 0u;
                cli->want_cnt   = 0u;
                cli->in_fetch   = 0u;
                cli->index_done = 0u;
                cli->final_ack_flags = MCSP_ACK_FLAG_PAUSED;
                cli->final_ack_reason = 1u;
                cli->tx_state = MCSP_TX_SEND_FINAL_ACK;
                return 1u; /* Do NOT advance cursor! */
            }
            if (rc == MCSP_INGEST_NO_KEY) {
                store_deferred(cli, hdr.epoch_id, rec_seq, ptype,
                               cli->frag.buf, total_len, MCSP_INGEST_NO_KEY, now_ms);
            }
            if (rc == MCSP_INGEST_ACCEPTED && cli->stat_rx_items < 65535u) {
                cli->stat_rx_items++;
                u32 est = (u32)cli->stat_rx_items + (u32)hdr.snap_rem;
                if (est > (u32)cli->snap_total) {
                    cli->snap_total = (u16)(est > 65535u ? 65535u : est);
                }
            }
            cli->frag.valid = 0u;
            if (cli->in_fetch) {
                mcsp_client_finish_fetch_step(cli, cur, hdr.scan_end_seq, 0u);
                return 1u;
            }
            if (hdr.scan_end_seq > cur->cursor_ram) cur->cursor_ram = hdr.scan_end_seq;
            mcsp_maybe_commit_flash_cursor(cli, cur);
            if (hdr.snap_rem == 0u) {
                cli->active = 0u;
                cli->final_ack_flags = MCSP_ACK_FLAG_DONE;
                cli->final_ack_reason = 0u;
                cli->tx_state = MCSP_TX_SEND_FINAL_ACK;
            } else {
                cli->tx_state = MCSP_TX_SEND_REQ;
                cli->retry_cnt = 0u;
            }
        } else {
            /* Part 1 received -> immediately request Part 2 (RESUME_FRAG=1) */
            cli->tx_state = MCSP_TX_SEND_REQ;
            cli->retry_cnt = 0u;
        }
        return 1u;
    }

    if (st == MCSP_STATUS_OK_DATA) {
        u32 pos = 22u;
        u32 last_ok_seq = cur->cursor_ram;
        u32 halted = 0u;
        for (u32 i = 0u; i < hdr.item_cnt; i++) {
            if (pos + 6u > dec_len) { halted = 1u; break; }
            u32 rec_seq = mc_rd_le32(plain + pos);
            u8  ptype   = plain[pos + 4u];
            u8  rlen    = plain[pos + 5u];
            if (rlen == 0u || rlen > MCSP_UNFRAG_RAW_MAX || pos + 6u + rlen > dec_len) {
                halted = 1u;
                break;
            }
            const u8 *raw = plain + pos + 6u;
            pos += 6u + rlen;

            u32 rc = mc_companion_ingest_archived
                ? mc_companion_ingest_archived(node, rec_seq, ptype, raw, rlen)
                : MCSP_INGEST_ACCEPTED;
            if (rc == MCSP_INGEST_QUEUE_FULL) {
                cli->paused_queue = 1u;
                halted = 1u;
                break;
            }
            if (rc == MCSP_INGEST_NO_KEY) {
                store_deferred(cli, hdr.epoch_id, rec_seq, ptype,
                               raw, rlen, MCSP_INGEST_NO_KEY, now_ms);
            }
            if (rc == MCSP_INGEST_ACCEPTED && cli->stat_rx_items < 65535u) {
                cli->stat_rx_items++;
            }
            last_ok_seq = rec_seq;
        }
        {
            u32 est = (u32)cli->stat_rx_items + (u32)hdr.snap_rem;
            if (est > (u32)cli->snap_total) {
                cli->snap_total = (u16)(est > 65535u ? 65535u : est);
            }
        }
        if (cli->in_fetch) {
            mcsp_client_finish_fetch_step(cli, cur, halted ? last_ok_seq : hdr.scan_end_seq, halted);
            return 1u;
        }
        if (!halted) {
            if (hdr.scan_end_seq > cur->cursor_ram) cur->cursor_ram = hdr.scan_end_seq;
            mcsp_maybe_commit_flash_cursor(cli, cur);
            if (hdr.snap_rem == 0u) {
                cli->active = 0u;
                cli->final_ack_flags = MCSP_ACK_FLAG_DONE;
                cli->final_ack_reason = 0u;
                cli->tx_state = MCSP_TX_SEND_FINAL_ACK;
            } else {
                cli->tx_state = MCSP_TX_SEND_REQ;
                cli->retry_cnt = 0u;
            }
        } else {
            if (last_ok_seq > cur->cursor_ram) cur->cursor_ram = last_ok_seq;
            cli->final_ack_flags = MCSP_ACK_FLAG_PAUSED;
            cli->final_ack_reason = cli->paused_queue ? 1u : 2u;
            cli->tx_state = MCSP_TX_SEND_FINAL_ACK;
        }
        return 1u;
    }
    return 1u;
}

u32 mc_mcsp_client_retry_deferred(McspClient *cli, NodeState *node) {
    if (!cli || !mc_companion_ingest_archived) return 0u;
    u32 delivered = 0u;
    for (u32 i = 0u; i < SPOOL_DEFERRED_MAX; i++) {
        McspDeferredRec *d = &cli->deferred[i];
        if (!d->used) continue;
        u32 rc = mc_companion_ingest_archived(node, d->rec_seq, d->ptype, d->raw, d->raw_len);
        if (rc == MCSP_INGEST_ACCEPTED || rc == MCSP_INGEST_DUP ||
            rc == MCSP_INGEST_IGNORED || rc == MCSP_INGEST_CORRUPT) {
            d->used = 0u;
            if (rc == MCSP_INGEST_ACCEPTED) delivered++;
        }
    }
    return delivered;
}

extern u32         g_comp_contact_cnt __attribute__((weak));
extern CompContact g_comp_contacts[COMP_MAX_CONTACTS] __attribute__((weak));
extern CompChannel g_comp_channels[COMP_MAX_CHANNELS] __attribute__((weak));
extern void        mc_companion_init_channels(void) __attribute__((weak));

void mc_mcsp_client_note_rx_path(McspClient *cli, u8 rx_hdr, u8 rx_path_len, const u8 *rx_path) {
    if (!cli) return;
    u8 route = rx_hdr & MC_PH_ROUTE_MASK;
    if (route == MC_ROUTE_FLOOD || route == MC_ROUTE_TRANSPORT_FLOOD) {
        if (rx_path && mcsp_reverse_path(rx_path_len, rx_path, cli->peer_path)) {
            cli->peer_path_len   = rx_path_len;
            cli->peer_path_valid = 1u;
        }
    } else if (!cli->peer_path_valid) {
        cli->peer_path_len   = (u8)(rx_path_len & 0xC0u);
        cli->peer_path_valid = 1u;
    }
}

static u32 client_peer_copy_contact_path(const u8 peer_pub32[32], u8 *out_plen, u8 *out_path) {
    u32 *ccnt_p = (u32 *)mc_weak_ptr(&g_comp_contact_cnt);
    CompContact *ctbl = (CompContact *)mc_weak_ptr(g_comp_contacts);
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

static u32 build_encrypted_mcsp_tx(const McspClient *cli, NodeState *node,
                                   const u8 *plain, u32 plain_len,
                                   u32 use_anon, u32 force_flood, Packet *out_pkt) {
    u8 secret[32];
    if (!mc_ed25519_key_exchange(node->prv_key, cli->peer_pub32, secret)) return 0u;

    memset(out_pkt, 0, PKT_OFF_PATH);
    u32 hm = ((u32)node->flags >> NODE_FLAG_HASH_MODE_SHIFT) & 3u;
    if (hm > 2u) hm = MC_DEFAULT_PATH_HASH_MODE;
    u8 out_route = MC_ROUTE_FLOOD;
    u8 out_plen  = (u8)(hm << 6);
    if (!force_flood && cli->peer_path_valid) {
        u32 hsz = (u32)(cli->peer_path_len >> 6) + 1u;
        u32 cnt = (u32)(cli->peer_path_len & MC_PATH_HASH_COUNT_MASK);
        if (hsz <= 3u && cnt * hsz <= MC_MAX_PATH_SIZE) {
            out_route = MC_ROUTE_DIRECT;
            out_plen  = cli->peer_path_len;
            if (cnt > 0u) memcpy(out_pkt->path, cli->peer_path, cnt * hsz);
        }
    } else if (!force_flood && client_peer_copy_contact_path(cli->peer_pub32, &out_plen, out_pkt->path)) {
        out_route = MC_ROUTE_DIRECT;
    }

    out_pkt->path_len = out_plen;
    if (use_anon && plain_len >= 5u && plain_len <= 144u) {
        u8 aplain[144];
        memcpy(aplain, plain, plain_len);
        aplain[4] = (u8)ANON_REQ_TYPE_MCSP;
        out_pkt->header = (u8)((MC_PT_ANON_REQ << MC_PH_TYPE_SHIFT) | out_route);
        out_pkt->payload[0] = cli->peer_pub32[0];
        memcpy(out_pkt->payload + 1u, node->pub_key, 32u);
        u32 elen = mc_encrypt_then_mac(secret, out_pkt->payload + 33u, aplain, plain_len);
        out_pkt->payload_len = (u16)(elen + 33u);
    } else {
        out_pkt->header = (u8)((MC_PT_REQ << MC_PH_TYPE_SHIFT) | out_route);
        out_pkt->payload[0] = cli->peer_pub32[0];
        out_pkt->payload[1] = node->pub_key[0];
        u32 elen = mc_encrypt_then_mac(secret, out_pkt->payload + 2u, plain, plain_len);
        out_pkt->payload_len = (u16)(elen + 2u);
    }
    return 1u;
}

u32 mc_mcsp_client_poll_tx(McspClient *cli, NodeState *node, u32 now_ms, Packet *out_pkt) {
    if (!cli || !node || !out_pkt || cli->tx_state == MCSP_TX_IDLE) return 0u;

    if (cli->tx_state == MCSP_TX_WAIT_RESP) {
        if ((i32)(now_ms - cli->tx_deadline_ms) < 0) return 0u;
        if (cli->retry_cnt >= 4u) {
            cli->active = 0u;
            cli->tx_state = MCSP_TX_IDLE;
            cli->frag.valid = 0u;
            spool_mark_comp_ui_dirty();
            return 0u;
        }
        cli->retry_cnt++;
        /* 1st retry keeps an established direct route (avoids FLOOD + ANON_REQ storm on
         * a single RF collision); 2nd+ retries reset route/session and self-heal via FLOOD. */
        u32 keep_direct = (cli->retry_cnt == 1u && cli->session_established != 0u &&
                           cli->peer_path_valid != 0u) ? 1u : 0u;
        if (!keep_direct) {
            cli->peer_path_valid     = 0u;
            cli->session_established = 0u;
        }
        u32 tag = (++cli->tag_seq * 2654435761u) ^ now_ms ^ (node->rtc_sec << 8);
        if (tag == 0u) tag = 1u;
        u32 free_slots = mc_companion_msgq_free_slots ? mc_companion_msgq_free_slots() : COMP_MSGQ_SLOTS;
        u8 plain[128];
        u32 plen = mc_mcsp_client_build_next_req(cli, tag, free_slots, 1u, plain, sizeof(plain));
        if (plen == 0u) {
            cli->final_ack_flags = MCSP_ACK_FLAG_PAUSED;
            cli->final_ack_reason = 1u;
            cli->tx_state = MCSP_TX_SEND_FINAL_ACK;
            return 0u;
        }
        u32 hop_cnt = cli->peer_path_valid ? (u32)(cli->peer_path_len & MC_PATH_HASH_COUNT_MASK) : 1u;
        cli->tx_deadline_ms = now_ms + (keep_direct ? ((hop_cnt > 0u) ? 6000u : 4000u) : 6500u);
        return build_encrypted_mcsp_tx(cli, node, plain, plen, keep_direct ? 0u : 1u,
                                       keep_direct ? 0u : 1u, out_pkt);
    }

    if (cli->tx_state == MCSP_TX_SEND_REQ) {
        u32 tag = (++cli->tag_seq * 2654435761u) ^ now_ms ^ (node->rtc_sec << 8);
        if (tag == 0u) tag = 1u;
        u32 free_slots = mc_companion_msgq_free_slots ? mc_companion_msgq_free_slots() : COMP_MSGQ_SLOTS;
        u8 plain[128];
        u32 plen = mc_mcsp_client_build_next_req(cli, tag, free_slots, 0u, plain, sizeof(plain));
        if (plen == 0u) {
            cli->final_ack_flags = MCSP_ACK_FLAG_PAUSED;
            cli->final_ack_reason = 1u;
            cli->tx_state = MCSP_TX_SEND_FINAL_ACK;
            return 0u;
        }
        u32 use_anon = cli->session_established ? 0u : 1u;
        u32 hop_cnt  = cli->peer_path_valid ? (u32)(cli->peer_path_len & MC_PATH_HASH_COUNT_MASK) : 1u;
        cli->tx_state = MCSP_TX_WAIT_RESP;
        cli->tx_deadline_ms = now_ms + ((hop_cnt > 0u) ? 6000u : 3500u);
        return build_encrypted_mcsp_tx(cli, node, plain, plen, use_anon, 0u, out_pkt);
    }

    if (cli->tx_state == MCSP_TX_SEND_FINAL_ACK) {
        u32 acked = 0u;
        if (cli->active_epoch_id != 0u) {
            McspCursorSlot *c = mc_mcsp_client_get_cursor(cli, cli->peer_pub32,
                                                          cli->active_epoch_id,
                                                          cli->zone_mask, cli->sub_ver, 0u);
            if (c) acked = c->cursor_ram;
        }
        u32 tag = (++cli->tag_seq * 2654435761u) ^ now_ms ^ 0xA55A0001u;
        if (tag == 0u) tag = 1u;
        McspPageAck ack;
        ack.req_tag   = tag;
        ack.op        = REQ_TYPE_MCSP_ACK;
        ack.ver       = MCSP_PROTO_VER;
        ack.flags     = cli->final_ack_flags ? cli->final_ack_flags : MCSP_ACK_FLAG_DONE;
        ack.reason    = cli->final_ack_reason;
        ack.sess_id   = cli->sess_id;
        ack.page_seq  = cli->page_seq;
        ack.acked_seq = acked;
        u8 plain[16];
        u32 plen = mc_mcsp_encode_ack(&ack, plain, sizeof(plain));
        cli->tx_state = MCSP_TX_IDLE;
        cli->active   = 0u;
        spool_mark_comp_ui_dirty();
        if (plen == 0u) return 0u;
        return build_encrypted_mcsp_tx(cli, node, plain, plen, 0u, 0u, out_pkt);
    }
    return 0u;
}

static u32 parse_hex_prefix(const u8 *s, u32 len, u8 *out, u32 max_bytes) {
    u32 n = 0u;
    for (u32 i = 0u; i + 1u < len && n < max_bytes; i += 2u) {
        u8 hi = s[i], lo = s[i + 1u];
        u8 hv, lv;
        if (hi >= '0' && hi <= '9') hv = (u8)(hi - '0');
        else if (hi >= 'a' && hi <= 'f') hv = (u8)(hi - 'a' + 10u);
        else if (hi >= 'A' && hi <= 'F') hv = (u8)(hi - 'A' + 10u);
        else return 0u;
        if (lo >= '0' && lo <= '9') lv = (u8)(lo - '0');
        else if (lo >= 'a' && lo <= 'f') lv = (u8)(lo - 'a' + 10u);
        else if (lo >= 'A' && lo <= 'F') lv = (u8)(lo - 'A' + 10u);
        else return 0u;
        out[n++] = (u8)((hv << 4) | lv);
    }
    return n;
}

u32 mc_mcsp_client_cli(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 cap) {
    if (!node || !cmd || !resp || cap == 0u) return 0u;
    u32 pos = 0u;
    u32 pfx;

    if (mc_str_eq(cmd, cmd_len, "catchup status")) {
        u32 cur_ram = 0u, cur_fl = 0u, def_cnt = 0u;
        if (g_mcsp_client.active_epoch_id != 0u) {
            McspCursorSlot *c = mc_mcsp_client_get_cursor(&g_mcsp_client, g_mcsp_client.peer_pub32,
                                                          g_mcsp_client.active_epoch_id,
                                                          g_mcsp_client.zone_mask, g_mcsp_client.sub_ver, 0u);
            if (c) { cur_ram = c->cursor_ram; cur_fl = c->cursor_flash; }
        }
        for (u32 i = 0u; i < SPOOL_DEFERRED_MAX; i++) {
            if (g_mcsp_client.deferred[i].used) def_cnt++;
        }
        mc_buf_puts(resp, cap, &pos, "> act=");
        mc_buf_put_u32(resp, cap, &pos, g_mcsp_client.active);
        mc_buf_puts(resp, cap, &pos, " pg=");
        mc_buf_put_u32(resp, cap, &pos, g_mcsp_client.stat_rx_pages);
        mc_buf_puts(resp, cap, &pos, " ram=");
        mc_buf_put_u32(resp, cap, &pos, cur_ram);
        mc_buf_puts(resp, cap, &pos, " fl=");
        mc_buf_put_u32(resp, cap, &pos, cur_fl);
        mc_buf_puts(resp, cap, &pos, " gap=");
        mc_buf_put_u32(resp, cap, &pos, g_mcsp_client.history_gap_seen);
        mc_buf_puts(resp, cap, &pos, " def=");
        mc_buf_put_u32(resp, cap, &pos, def_cnt);
        mc_buf_puts(resp, cap, &pos, " rx=");
        mc_buf_put_u32(resp, cap, &pos, g_mcsp_client.stat_rx_items);
        mc_buf_puts(resp, cap, &pos, " rem=");
        mc_buf_put_u32(resp, cap, &pos, g_mcsp_client.last_snap_rem);
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "catchup stop")) {
        g_mcsp_client.active = 0u;
        g_mcsp_client.tx_state = MCSP_TX_IDLE;
        g_mcsp_client.frag.valid = 0u;
        spool_mark_comp_ui_dirty();
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "catchup retry")) {
        u32 n = mc_mcsp_client_retry_deferred(&g_mcsp_client, node);
        mc_buf_puts(resp, cap, &pos, "> recovered=");
        mc_buf_put_u32(resp, cap, &pos, n);
        return pos;
    }

    const u8 *arg = NULL;
    u32 arg_len = 0u;
    u32 force_full = 0u;
    if (mc_str_eq(cmd, cmd_len, "catchup")) {
        arg = NULL; arg_len = 0u;
    } else if (mc_str_eq(cmd, cmd_len, "catchup full")) {
        arg = NULL; arg_len = 0u; force_full = 1u;
    } else if ((pfx = mc_str_starts(cmd, cmd_len, "catchup full ")) != 0u) {
        arg = cmd + pfx; arg_len = cmd_len - pfx; force_full = 1u;
    } else if ((pfx = mc_str_starts(cmd, cmd_len, "catchup ")) != 0u) {
        arg = cmd + pfx; arg_len = cmd_len - pfx;
    } else {
        return 0u;
    }

    u8 peer_pub[32];
    u32 found = 0u;
    if (arg && arg_len >= 64u && parse_hex_pub32(arg, arg_len, peer_pub)) {
        found = 1u;
    } else {
        u32 *ccnt_p = (u32 *)mc_weak_ptr(&g_comp_contact_cnt);
        CompContact *ctbl = (CompContact *)mc_weak_ptr(g_comp_contacts);
        u32 ccnt = ccnt_p ? *ccnt_p : 0u;
        if (ccnt > COMP_MAX_CONTACTS) ccnt = COMP_MAX_CONTACTS;
        if (arg && arg_len >= 4u) {
            u8 hpfx[16];
            u32 hlen = parse_hex_prefix(arg, arg_len, hpfx, sizeof(hpfx));
            for (u32 i = 0u; i < ccnt && hlen >= 2u && ctbl; i++) {
                if (memcmp(ctbl[i].pub_key, hpfx, hlen) == 0) {
                    memcpy(peer_pub, ctbl[i].pub_key, 32u);
                    found = 1u;
                    break;
                }
            }
        } else if (ctbl) {
            for (u32 i = 0u; i < ccnt; i++) {
                if (ctbl[i].type == MC_ADV_TYPE_REPEATER) {
                    memcpy(peer_pub, ctbl[i].pub_key, 32u);
                    found = 1u;
                    break;
                }
            }
        }
    }
    if (!found) {
        mc_buf_puts(resp, cap, &pos, "ERR: spooler peer not found");
        return pos;
    }

    u8 ch_hashes[MCSP_MAX_CHANNELS];
    u8 ch_cnt = 0u;
    if (mc_companion_init_channels) mc_companion_init_channels();
    CompChannel *chtbl = (CompChannel *)mc_weak_ptr(g_comp_channels);
    if (chtbl) {
        for (u32 i = 0u; i < COMP_MAX_CHANNELS && ch_cnt < MCSP_MAX_CHANNELS; i++) {
            if (chtbl[i].used) ch_hashes[ch_cnt++] = chtbl[i].hash;
        }
    }
    u16 sid = (u16)((node->uptime_ms ^ (node->rtc_sec << 4) ^ (++g_mcsp_client.tag_seq)) & 0xFFFFu);
    if (sid == 0u) sid = 1u;
    mc_mcsp_client_start_session(&g_mcsp_client, peer_pub,
                                 (u8)(MCSP_FLAG_ZONE_DM | MCSP_FLAG_ZONE_GRP),
                                 0u, ch_hashes, ch_cnt, sid);
    if (force_full) g_mcsp_client.use_index = 0u;
    spool_mark_comp_ui_dirty();
    u32 free_q = mc_companion_msgq_free_slots ? mc_companion_msgq_free_slots() : COMP_MSGQ_SLOTS;
    mc_buf_puts(resp, cap, &pos, "> catchup started (ch=");
    mc_buf_put_u32(resp, cap, &pos, ch_cnt);
    mc_buf_puts(resp, cap, &pos, " free=");
    mc_buf_put_u32(resp, cap, &pos, free_q);
    mc_buf_puts(resp, cap, &pos, ")");
    return pos;
}

u32 mc_spool_ui_get_catchup_info(const NodeState *node, UiCatchupInfo *out) {
    (void)node;
    if (!out) return 0u;
    memset(out, 0, sizeof(*out));
    if (g_mcsp_client.active == 0u) return 0u;
    out->active       = 1u;
    out->paused_queue = g_mcsp_client.paused_queue ? 1u : 0u;
    out->history_gap  = g_mcsp_client.history_gap_seen ? 1u : 0u;
    out->page_seq     = g_mcsp_client.page_seq ? g_mcsp_client.page_seq : 1u;
    out->rx_items     = g_mcsp_client.stat_rx_items;
    out->snap_rem     = g_mcsp_client.last_snap_rem;
    out->snap_total   = g_mcsp_client.snap_total;

    /* Resolve peer display name from companion contacts, else fallback "#XXXX" */
    u32 *ccnt_p = (u32 *)mc_weak_ptr(&g_comp_contact_cnt);
    CompContact *ctbl = (CompContact *)mc_weak_ptr(g_comp_contacts);
    u32 ccnt = ccnt_p ? *ccnt_p : 0u;
    if (ccnt > COMP_MAX_CONTACTS) ccnt = COMP_MAX_CONTACTS;
    u32 named = 0u;
    for (u32 i = 0u; i < ccnt && ctbl; i++) {
        if (memcmp(ctbl[i].pub_key, g_mcsp_client.peer_pub32, 32u) == 0 &&
            ctbl[i].name[0] != 0u) {
            u32 j = 0u;
            while (j < sizeof(out->peer_name) - 1u && ctbl[i].name[j] != 0u) {
                out->peer_name[j] = (char)ctbl[i].name[j];
                j++;
            }
            out->peer_name[j] = '\0';
            named = 1u;
            break;
        }
    }
    if (!named) {
        static const char hx[] = "0123456789ABCDEF";
        out->peer_name[0] = '#';
        out->peer_name[1] = hx[g_mcsp_client.peer_pub32[0] >> 4];
        out->peer_name[2] = hx[g_mcsp_client.peer_pub32[0] & 0x0Fu];
        out->peer_name[3] = hx[g_mcsp_client.peer_pub32[1] >> 4];
        out->peer_name[4] = hx[g_mcsp_client.peer_pub32[1] & 0x0Fu];
        out->peer_name[5] = '\0';
    }
    return 1u;
}

void mc_spool_ui_stop_catchup(void) {
    if (g_mcsp_client.active == 0u) return;
    g_mcsp_client.active = 0u;
    g_mcsp_client.frag.valid = 0u;
    g_mcsp_client.final_ack_flags  = MCSP_ACK_FLAG_DONE;
    g_mcsp_client.final_ack_reason = 3u; /* ABORT */
    g_mcsp_client.tx_state = MCSP_TX_SEND_FINAL_ACK;
    spool_mark_comp_ui_dirty();
}

/* ============================================================================
 * 7. Companion Flash Persistence for MCSP Cursors (mcsp_cur=<pub64>:ep:zm:sv:seq)
 * ============================================================================ */
static u32 sp_parse_colon_u32(const u8 **pp, u32 *out) {
    const u8 *p = *pp;
    if (*p < '0' || *p > '9') return 0u;
    u32 v = 0u;
    while (*p >= '0' && *p <= '9') {
        u32 next = v * 10u + (u32)(*p - '0');
        if (next < v) return 0u;
        v = next;
        p++;
    }
    *out = v;
    *pp = p;
    return 1u;
}

void mc_mcsp_client_prefs_load_kv(const u8 *line) {
    if (!line) return;
    const u8 *v = sp_match_kv(line, "mcsp_cur=");
    if (!v) return;
    u32 hlen = 0u;
    while (hlen < 64u && v[hlen] != 0u && v[hlen] != ':') hlen++;
    if (hlen != 64u || v[64] != ':') return;
    u8 pub32[32];
    if (!parse_hex_pub32(v, 64u, pub32)) return;

    const u8 *p = v + 65u;
    u32 ep = 0u, zm = 0u, sv = 0u, seq = 0u;
    if (!sp_parse_colon_u32(&p, &ep) || *p != ':') return;
    p++;
    if (!sp_parse_colon_u32(&p, &zm) || *p != ':') return;
    p++;
    if (!sp_parse_colon_u32(&p, &sv) || *p != ':') return;
    p++;
    if (!sp_parse_colon_u32(&p, &seq) || (*p != 0u && *p != '\r' && *p != '\n')) return;
    if (ep == 0u || seq == 0u || (zm & (MCSP_FLAG_ZONE_DM | MCSP_FLAG_ZONE_GRP)) == 0u ||
        (zm & ~(MCSP_FLAG_ZONE_DM | MCSP_FLAG_ZONE_GRP)) != 0u || sv > 255u) return;

    McspCursorSlot *c = mc_mcsp_client_get_cursor(&g_mcsp_client, pub32, ep, (u8)zm, (u8)sv, 1u);
    if (!c) return;
    if (seq > c->cursor_ram)   c->cursor_ram   = seq;
    if (seq > c->cursor_flash) c->cursor_flash = seq;
    if (seq > c->cursor_saved) c->cursor_saved = seq;
}

void mc_mcsp_client_prefs_save_kv(u8 *buf, u32 cap, u32 *pos) {
    if (!buf || !pos) return;
    for (u32 i = 0u; i < SPOOL_CURSOR_SLOTS; i++) {
        const McspCursorSlot *c = &g_mcsp_client.cursors[i];
        if (!c->used || c->epoch_id == 0u || c->cursor_flash == 0u) continue;
        /* Keep >= 160 B reserve at end of prefs buffer for trailing alert_v1/alert_r1 lines */
        if (*pos + 120u + 160u > cap) break;
        mc_buf_puts(buf, cap, pos, "mcsp_cur=");
        put_hex_bytes(buf, cap, pos, c->spooler_pub32, 32u);
        mc_buf_putc(buf, cap, pos, ':');
        mc_buf_put_u32(buf, cap, pos, c->epoch_id);
        mc_buf_putc(buf, cap, pos, ':');
        mc_buf_put_u32(buf, cap, pos, c->zone_mask);
        mc_buf_putc(buf, cap, pos, ':');
        mc_buf_put_u32(buf, cap, pos, c->sub_ver);
        mc_buf_putc(buf, cap, pos, ':');
        mc_buf_put_u32(buf, cap, pos, c->cursor_flash);
        mc_buf_putc(buf, cap, pos, '\n');
    }
}

void mc_mcsp_client_prefs_committed(void) {
    for (u32 i = 0u; i < SPOOL_CURSOR_SLOTS; i++) {
        McspCursorSlot *c = &g_mcsp_client.cursors[i];
        if (c->used && c->cursor_flash > c->cursor_saved) {
            c->cursor_saved = c->cursor_flash;
        }
    }
}

u32 mc_mcsp_client_has_unsaved_cursor(void) {
    for (u32 i = 0u; i < SPOOL_CURSOR_SLOTS; i++) {
        const McspCursorSlot *c = &g_mcsp_client.cursors[i];
        if (c->used && c->epoch_id != 0u && c->cursor_flash > c->cursor_saved) return 1u;
    }
    return 0u;
}
