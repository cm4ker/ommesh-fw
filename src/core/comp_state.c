/* ============================================================================
 * MeshCore Freestanding C — Companion State, Buffers, Channels, Contacts & Queue
 * Replaces arch/{arm,rv32,xtensa}/core/companion/comp_state.inc.
 * ============================================================================ */
#include "mc_comp.h"
#include "mc_alerts.h"

u8           g_comp_scope_name[32];
u8           g_comp_scope_key[16];
u8           g_comp_send_scope[16];
u8           g_comp_send_unscoped;
u8           g_comp_hash_mode = MC_DEFAULT_PATH_HASH_MODE;
u32          g_comp_app_ver;
u32          g_comp_ch_inited;
u32          g_comp_channels_dirty;
CompChannel  g_comp_channels[COMP_MAX_CHANNELS];

u32          g_comp_contact_cnt;
u32          g_comp_contact_iter;
u32          g_comp_contact_since;
u32          g_comp_contact_max_ts;
u32          g_comp_contact_floor;
u8           g_comp_active_link;
u8           g_comp_iter_owner;
u32          g_comp_iter_session;
CompContact  g_comp_contacts[COMP_MAX_CONTACTS];

u32          g_msgq_head;
u32          g_msgq_count;
CompMsgQSlot g_msgq_slots[COMP_MSGQ_SLOTS];
#ifdef MC_COMP_T096_BADGE
static u32 ui_pending_count;
u32 mc_companion_ui_pending_messages(void) { return ui_pending_count; }
void mc_companion_ui_mark_seen(void) {
    if (!ui_pending_count) return;
    for (u32 i = 0u; i < g_msgq_count; ++i) {
        g_msgq_slots[(g_msgq_head + i) & (COMP_MSGQ_SLOTS - 1u)].ui_pending = 0u;
    }
    ui_pending_count = 0u;
}
static void cmp_ui_remove_pending(u32 slot) {
    if (g_msgq_slots[slot].ui_pending && ui_pending_count) --ui_pending_count;
    g_msgq_slots[slot].ui_pending = 0u;
}
#endif

Packet       g_comp_tx_pkt;
McCompTxQueue g_comp_txq;

u32          g_ui_msg_count;
CompUiMsg    g_ui_msg_ring[UI_MSG_RING_SLOTS];
u8           g_last_msg_from[32];
u8           g_last_msg_text[192];
u32          g_last_msg_ts;

u32          g_comp_last_unique_ts;
u32          g_comp_rx_delay_ms;
u32          g_comp_airtime_milli;
u32          g_comp_pending_login;
u32          g_comp_pending_status;
u32          g_comp_pending_telem;
u32          g_comp_pending_disc;
u32          g_comp_pending_req;
u32          g_comp_conn_cnt;
CompConn     g_comp_conns[COMP_MAX_CONNS];
u32          g_comp_adv_path_cnt;
CompAdvPath  g_comp_adv_paths[COMP_MAX_ADV_PATHS];
u32          g_comp_blob_cnt;
CompBlob     g_comp_blobs[COMP_MAX_BLOBS];
static u8    s_blob_order[COMP_MAX_BLOBS];
static u8    s_adv_path_order[COMP_MAX_ADV_PATHS];
u32          g_comp_sign_len;
u8           g_comp_sign_buf[COMP_MAX_SIGN_LEN];
u8           g_comp_fg_state[912] __attribute__((aligned(4)));
u8           g_comp_sign_active;
u8           g_comp_manual_add;
u8           g_comp_telem_modes  = 0x02u;
u8           g_comp_led_en       = 1u;
u8           g_comp_buzzer_en    = 1u;
u8           g_comp_gps_en       = 1u;
u8           g_comp_screen_mode  = 0u;
u8           g_comp_autoadd_hops = 64u;
u8           g_comp_screen_dirty;
u8           g_comp_multi_acks;
u8           g_comp_fg_en;
u8           g_comp_fw_auto;
u8           g_comp_fw_chan;
u8           g_ui_ota_chk;
u8           g_ui_adv_feedback;
u8           g_ota_chk_ctx[64] __attribute__((aligned(4)));

u32          g_comp_ble_pin;
extern u32   g_comp_pin __attribute__((alias("g_comp_ble_pin")));
u32          g_comp_pin_dirty;
u32          g_comp_name_dirty;
u8           g_comp_explicit_save_req;
u32          g_comp_contacts_dirty;
u8           g_comp_identity_dirty;
u32          g_comp_mcrs_base;
u32          g_comp_mcrs_size;
u32          g_comp_mclg_off;
u32          g_comp_mcrs_lent;
u32          g_comp_bonds_len;
u8           g_comp_bonds_buf[200];
u8           g_comp_autoadd_cfg;
u8           g_comp_ui_show_clock;
u8           g_comp_ts_dirty;
u8           g_comp_gps_dirty;
u8           g_comp_rx_consumed;
u32          g_comp_ack_delay_ms;
i32          g_comp_tz_sec;

static const u8 k_pub_psk[16] = {
    0x8Bu, 0x33u, 0x87u, 0xE9u, 0xC5u, 0xCDu, 0xEAu, 0x6Au,
    0xC9u, 0xE5u, 0xEDu, 0xBAu, 0xA1u, 0x15u, 0xCDu, 0x72u
};

/* ---- Writer helpers ---- */
void cmp_put8(CompWriter *w, u8 b) {
    if (w->pos < w->cap) w->buf[w->pos++] = b;
}

void cmp_put16(CompWriter *w, u16 v) {
    cmp_put8(w, (u8)(v & 0xFFu));
    cmp_put8(w, (u8)((v >> 8) & 0xFFu));
}

void cmp_put32(CompWriter *w, u32 v) {
    cmp_put8(w, (u8)(v & 0xFFu));
    cmp_put8(w, (u8)((v >> 8) & 0xFFu));
    cmp_put8(w, (u8)((v >> 16) & 0xFFu));
    cmp_put8(w, (u8)((v >> 24) & 0xFFu));
}

void cmp_put_bytes(CompWriter *w, const u8 *src, u32 len) {
    for (u32 i = 0; i < len; i++) cmp_put8(w, src[i]);
}

void cmp_put_padded(CompWriter *w, const u8 *src, u32 total_len) {
    u32 i = 0;
    while (i < total_len && src[i] != 0u) {
        cmp_put8(w, src[i++]);
    }
    while (i < total_len) {
        cmp_put8(w, 0u);
        i++;
    }
}

void cmp_put_str_padded(CompWriter *w, const char *s, u32 total_len) {
    cmp_put_padded(w, (const u8 *)s, total_len);
}

void cmp_put_dec_u32(CompWriter *w, u32 v) {
    mc_buf_put_u32(w->buf, w->cap, &w->pos, v);
}

/* The upper two bits encode bytes per hop minus one, as in packet.c. */
u32 cmp_path_bytes(u8 path_len, u32 *valid_out) {
    u32 width = (u32)(path_len >> 6) + 1u;
    u32 bytes = width * (u32)(path_len & MC_PATH_HASH_COUNT_MASK);
    if (width > 3u || bytes > MC_MAX_PATH_SIZE) {
        if (valid_out) *valid_out = 0u;
        return 0u;
    }
    if (valid_out) *valid_out = 1u;
    return bytes;
}

/* ---- Monotonic unique timestamp ---- */
u32 cmp_unique_ts(const NodeState *node) {
    u32 ts = node->rtc_sec;
    if (ts <= g_comp_last_unique_ts) ts = g_comp_last_unique_ts + 1u;
    g_comp_last_unique_ts = ts;
    return ts;
}

void cmp_clear_pending_reqs(void) {
    g_comp_pending_login  = 0u;
    g_comp_pending_status = 0u;
    g_comp_pending_telem  = 0u;
    g_comp_pending_disc   = 0u;
    g_comp_pending_req    = 0u;
}

void cmp_fmt_short_hex(const u8 *pub2, u8 *dst32) {
    static const char hex[] = "0123456789ABCDEF";
    dst32[0] = '#';
    dst32[1] = (u8)hex[pub2[0] >> 4];
    dst32[2] = (u8)hex[pub2[0] & 0xFu];
    dst32[3] = (u8)hex[pub2[1] >> 4];
    dst32[4] = (u8)hex[pub2[1] & 0xFu];
    dst32[5] = 0u;
}

static u32 cmp_copy_utf8_trunc(u8 *dst, u32 cap, const u8 *src, u32 src_len) {
    if (!cap) return 0u;
    u32 lim = cap - 1u;
    if (!src) { dst[0] = 0u; return 0u; }
    u32 i = 0u;
    while (i < src_len && src[i] != 0u) {
        u8 b = src[i];
        u32 clen = (b < 0x80u) ? 1u : (b < 0xC0u) ? 1u :
                   (b < 0xE0u) ? 2u : (b < 0xF0u) ? 3u : 4u;
        if (i + clen > src_len || i + clen > lim) break;
        u32 ok = 1u;
        for (u32 k = 1u; k < clen; k++) {
            if ((src[i + k] & 0xC0u) != 0x80u) { ok = 0u; break; }
        }
        if (!ok) {
            if (i + 1u > lim) break;
            dst[i] = src[i];
            i++;
            continue;
        }
        for (u32 k = 0u; k < clen; k++) dst[i + k] = src[i + k];
        i += clen;
    }
    dst[i] = 0u;
    return i;
}

void mc_companion_record_ui_msg(u32 ts, const u8 *from_cstr,
                                const u8 *text_ptr, u32 text_len) {
    g_last_msg_ts = ts;
    u32 cnt = g_ui_msg_count;
    CompUiMsg *slot = &g_ui_msg_ring[cnt & (UI_MSG_RING_SLOTS - 1u)];
    memset(slot, 0, sizeof(*slot));
    slot->ts = ts;

    u32 flen = cmp_copy_utf8_trunc(slot->from, sizeof(slot->from), from_cstr, 31u);
    memcpy(g_last_msg_from, slot->from, flen + 1u);

    u32 tlen = cmp_copy_utf8_trunc(slot->text, sizeof(slot->text), text_ptr, text_len);
    memcpy(g_last_msg_text, slot->text, tlen + 1u);

    g_ui_msg_count = cnt + 1u;
#ifdef MC_COMP_T096_BADGE
    /* Both RF text paths record history after successful queue insertion.
     * CLI/control frames do not create history entries or show a badge. */
    if (g_msgq_count) {
        u32 slot_idx = (g_msgq_head + g_msgq_count - 1u) & (COMP_MSGQ_SLOTS - 1u);
        if (!g_msgq_slots[slot_idx].ui_pending) {
            g_msgq_slots[slot_idx].ui_pending = 1u;
            ++ui_pending_count;
        }
    }
#endif
}

extern void mc_spool_pkt_hash8(u8 ptype, const u8 *raw_payload, u32 raw_len, u8 out8[8]) __attribute__((weak));
extern void mc_mcsp_client_note_delivered_pkt(void *cli, const u8 pkt_hash8[8], u32 spool_seq) __attribute__((weak));
extern u8   g_mcsp_client[] __attribute__((weak));

void cmp_mark_own_pkt(NodeState *node, const Packet *pkt) {
    u8 h8[8];
    mc_packet_hash(pkt, h8);
    mc_seen_check_add(&node->seen, h8);
    u8 ptype = (u8)((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    void *mcli = mc_weak_ptr((void *)g_mcsp_client);
    if ((ptype == MC_PT_GRP_TXT || ptype == MC_PT_TXT_MSG) &&
        mcli && mc_spool_pkt_hash8 && mc_mcsp_client_note_delivered_pkt) {
        u8 sh8[8];
        mc_spool_pkt_hash8(ptype, pkt->payload, pkt->payload_len, sh8);
        mc_mcsp_client_note_delivered_pkt(mcli, sh8, 0u);
    }
}

static const u8 *flood_key(u32 default_only) {
    if (!default_only) {
        if (g_comp_send_unscoped) return 0;
        for (u32 i = 0u; i < 16u; ++i)
            if (g_comp_send_scope[i]) return g_comp_send_scope;
    }
    for (u32 i = 0u; i < 16u; ++i)
        if (g_comp_scope_key[i]) return g_comp_scope_key;
    return 0;
}

static void apply_scope_key(Packet *pkt, const u8 *key) {
    pkt->path_len = (u8)(g_comp_hash_mode << 6);
    if (!key) return;

    u32 plen = pkt->payload_len;
    if (plen > MC_MAX_PACKET_PAYLOAD) plen = MC_MAX_PACKET_PAYLOAD;
    u8 msg[1u + MC_MAX_PACKET_PAYLOAD];
    msg[0] = (u8)((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    if (plen > 0u) memcpy(msg + 1u, pkt->payload, plen);

    u8 mac[2];
    mc_hmac_sha256(key, 16u, msg, plen + 1u, mac, 2u);
    u16 tc = mc_rd_le16(mac);
    if (tc == 0u) tc = 1u;
    else if (tc == 0xFFFFu) tc = 0xFFFEu;

    pkt->tc0 = tc;
    pkt->tc1 = 0u;
    pkt->header &= (u8)(~MC_PH_ROUTE_MASK); /* MC_ROUTE_TRANSPORT_FLOOD = 0 */
}

void mc_companion_apply_flood_scope(Packet *pkt) {
    apply_scope_key(pkt, flood_key(0u));
}

u32 cmp_build_self_advert(NodeState *node, Packet *pkt, u32 flood, u32 automatic) {
    const u8 *key = flood ? flood_key(automatic) : 0;
    /* Missing key for a named default scope: do not advertise globally. */
    if (automatic && flood && !key && g_comp_scope_name[0]) return 0u;
    if (!mc_advert_build_packet(node, pkt)) return 0u;
    if (flood) {
        apply_scope_key(pkt, key);
        return 1u;
    }
    pkt->header = (u8)((MC_PT_ADVERT << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
    pkt->path_len = (u8)(g_comp_hash_mode << 6);
    return 1u; /* builder zeroes tc0/tc1 */
}

void mc_companion_set_channel(u32 idx, const u8 *name, const u8 *key, u32 key_len) {
    if (idx >= COMP_MAX_CHANNELS) return;
    CompChannel *slot = &g_comp_channels[idx];
    CompChannel next;
    memset(&next, 0, sizeof(next));
    if (name) {
        u32 nlen = 0;
        while (nlen < 31u && name[nlen] != 0u) {
            next.name[nlen] = name[nlen];
            nlen++;
        }
        if (nlen > 0u) {
            if (key_len > 32u) key_len = 32u;
            if (key && key_len > 0u) memcpy(next.secret, key, key_len);

            u32 hi_or = 0;
            for (u32 i = 16u; i < 32u; i++) hi_or |= next.secret[i];
            u8 digest[32];
            mc_sha256(next.secret, hi_or == 0u ? 16u : 32u, digest);
            next.hash = digest[0];
            next.used = 1u;
        }
    }
    if (memcmp(slot, &next, sizeof(*slot)) != 0) {
        *slot = next;
        g_comp_channels_dirty = 1u;
    }
}

void mc_companion_init_channels(void) {
    if (g_comp_ch_inited) return;
    g_comp_ch_inited = 1u;
    u32 saved_dirty = g_comp_channels_dirty;
    mc_companion_set_channel(0u, (const u8 *)"Public", k_pub_psk, 16u);
    g_comp_channels_dirty = saved_dirty;
}

static u32 cmp_is_channel_frame(u8 code) {
    return (code == RESP_CODE_CHANNEL_MSG_RX ||
            code == RESP_CODE_CHANNEL_MSG_V3 ||
            code == RESP_CODE_CHANNEL_DATA_RECV) ? 1u : 0u;
}

CompMsgQMeta g_msgq_meta[COMP_MSGQ_SLOTS];

extern void mc_mcsp_client_on_evicted(void *cli, u32 spool_seq, const u8 pkt_hash8[8]) __attribute__((weak));
extern void mc_mcsp_client_on_drained(void *cli, u32 spool_seq) __attribute__((weak));

u32 mc_companion_msgq_free_slots(void) {
    return (g_msgq_count < COMP_MSGQ_SLOTS) ? (COMP_MSGQ_SLOTS - g_msgq_count) : 0u;
}

u32 mc_companion_msgq_archive_count(void) {
    u32 arch = 0u;
    u32 head = g_msgq_head;
    u32 cnt  = g_msgq_count;
    for (u32 i = 0u; i < cnt; i++) {
        if (g_msgq_meta[(head + i) & (COMP_MSGQ_SLOTS - 1u)].is_archive != 0u) arch++;
    }
    return arch;
}

u32 mc_companion_push_msg_ex(const u8 *body, u32 body_len,
                             u32 is_archive, u32 spool_seq, const u8 *pkt_hash8) {
    if (!body || body_len == 0u) return 0u;
    if (body_len > COMP_MAX_FRAME_SIZE) body_len = COMP_MAX_FRAME_SIZE;

    u32 head = g_msgq_head;
    u32 cnt  = g_msgq_count;

    if (is_archive != 0u) {
        /* Archive admission strictly respects LIVE_RESERVE and never evicts live traffic */
        if (cnt + MCSP_LIVE_RESERVE >= COMP_MSGQ_SLOTS) {
            return 0u;
        }
    } else if (cnt >= COMP_MSGQ_SLOTS) {
        /* Live traffic priority (Review Item 2): evict an ARCHIVE slot FIRST
         * (newest archive slot minimizes RAM cursor rollback), and ONLY fall back
         * to evicting the oldest live channel message when no archive slots exist. */
        u32 evict_i = COMP_MSGQ_SLOTS;
        for (u32 k = cnt; k > 0u; k--) {
            u32 i = k - 1u;
            u32 slot = (head + i) & (COMP_MSGQ_SLOTS - 1u);
            if (g_msgq_meta[slot].is_archive != 0u) {
                evict_i = i;
                break;
            }
        }
        if (evict_i >= cnt) {
            for (u32 i = 0u; i < cnt; i++) {
                u32 slot = (head + i) & (COMP_MSGQ_SLOTS - 1u);
                if (g_msgq_slots[slot].len > 0u && cmp_is_channel_frame(g_msgq_slots[slot].data[0])) {
                    evict_i = i;
                    break;
                }
            }
        }
        if (evict_i >= cnt) {
            return 0u;
        }
        u32 evict_slot = (head + evict_i) & (COMP_MSGQ_SLOTS - 1u);
        CompMsgQMeta evicted_meta = g_msgq_meta[evict_slot];
#ifdef MC_COMP_T096_BADGE
        cmp_ui_remove_pending(evict_slot);
#endif
        if (evict_i == 0u) {
            head = (head + 1u) & (COMP_MSGQ_SLOTS - 1u);
            g_msgq_head = head;
        } else {
            for (u32 j = evict_i; j + 1u < cnt; j++) {
                u32 dst = (head + j) & (COMP_MSGQ_SLOTS - 1u);
                u32 src = (head + j + 1u) & (COMP_MSGQ_SLOTS - 1u);
                g_msgq_slots[dst] = g_msgq_slots[src];
                g_msgq_meta[dst]  = g_msgq_meta[src];
            }
        }
        cnt--;
        void *mcli = mc_weak_ptr((void *)g_mcsp_client);
        if (evicted_meta.is_archive != 0u && mc_mcsp_client_on_evicted && mcli) {
            mc_mcsp_client_on_evicted(mcli, evicted_meta.spool_seq,
                                      evicted_meta.has_hash ? evicted_meta.pkt_hash8 : NULL);
        }
    }
    u32 idx = (head + cnt) & (COMP_MSGQ_SLOTS - 1u);
    g_msgq_count = cnt + 1u;
    g_msgq_slots[idx].len = (u16)body_len;
#ifdef MC_COMP_T096_BADGE
    g_msgq_slots[idx].ui_pending = 0u;
#endif
    memcpy(g_msgq_slots[idx].data, body, body_len);
    memset(&g_msgq_meta[idx], 0, sizeof(g_msgq_meta[idx]));
    g_msgq_meta[idx].is_archive = (u8)(is_archive ? 1u : 0u);
    g_msgq_meta[idx].spool_seq  = spool_seq;
    if (pkt_hash8) {
        g_msgq_meta[idx].has_hash = 1u;
        memcpy(g_msgq_meta[idx].pkt_hash8, pkt_hash8, 8u);
    }
    return 1u;
}

u32 mc_companion_push_msg(const u8 *body, u32 body_len) {
    return mc_companion_push_msg_ex(body, body_len, 0u, 0u, NULL);
}

static void cmp_drop_message_head(void) {
    CompMsgQMeta dropped = g_msgq_meta[g_msgq_head];
    memset(&g_msgq_meta[g_msgq_head], 0, sizeof(g_msgq_meta[g_msgq_head]));
#ifdef MC_COMP_T096_BADGE
    cmp_ui_remove_pending(g_msgq_head);
#endif
    g_msgq_head = (g_msgq_head + 1u) & (COMP_MSGQ_SLOTS - 1u);
    --g_msgq_count;
    void *mcli = mc_weak_ptr((void *)g_mcsp_client);
    if (dropped.is_archive != 0u && dropped.spool_seq != 0u &&
        mc_mcsp_client_on_drained && mcli) {
        mc_mcsp_client_on_drained(mcli, dropped.spool_seq);
    }
}

#ifdef MC_ALERT_FEATURE
/* Private length bit travels with the slot on ring moves/eviction. Never sent. */
#define COMP_MSGQ_ALERT_FLAG 0x8000u
_Static_assert(COMP_MAX_FRAME_SIZE < COMP_MSGQ_ALERT_FLAG, "queue alert flag");
#endif

static u32 cmp_message_len(const CompMsgQSlot *s) {
#ifdef MC_ALERT_FEATURE
    return s->len & ~COMP_MSGQ_ALERT_FLAG;
#else
    return s->len;
#endif
}

#ifdef MC_ALERT_FEATURE

void mc_alert_queue_mark_latest(void) {
    if (g_msgq_count)
        g_msgq_slots[(g_msgq_head + g_msgq_count - 1u) & (COMP_MSGQ_SLOTS - 1u)].len |= COMP_MSGQ_ALERT_FLAG;
}

u32 mc_alert_queue_waiting(void) {
    for (u32 i = 0u; i < g_msgq_count; ++i)
        if (g_msgq_slots[(g_msgq_head + i) & (COMP_MSGQ_SLOTS - 1u)].len & COMP_MSGQ_ALERT_FLAG)
            return 1u;
    return 0u;
}

static u32 alert_ble_sync(u32 (*send)(const u8 *, u32)) {
    if (!g_msgq_count) {
        const u8 none = RESP_CODE_NO_MORE_MSGS;
        return send(&none, 1u);
    }
    const CompMsgQSlot *s = &g_msgq_slots[g_msgq_head];
    const u32 len = cmp_message_len(s);
    /* SoftDevice refusal must leave the message, badge and repeat flag. */
    if (!len || len > COMP_MAX_FRAME_SIZE || !send(s->data, len)) return 0u;
    cmp_drop_message_head();
    return 1u;
}

u8 g_comp_ble_sync_pending;
static u32 alert_ble_sync_deadline;

void mc_alert_ble_sync_request(u32 now, u32 (*send)(const u8 *, u32)) {
    g_comp_ble_sync_pending = (u8)!alert_ble_sync(send);
    if (g_comp_ble_sync_pending) alert_ble_sync_deadline = now + 500u;
}

u32 mc_alert_ble_sync_poll(u32 now, u32 (*send)(const u8 *, u32)) {
    if (g_comp_ble_sync_pending &&
        ((i32)(now - alert_ble_sync_deadline) >= 0 || alert_ble_sync(send)))
        g_comp_ble_sync_pending = 0u;
    return g_comp_ble_sync_pending;
}
#endif

u32 mc_companion_pop_msg(u8 *out_body) {
    if (!g_msgq_count) return 0u;
    const CompMsgQSlot *s = &g_msgq_slots[g_msgq_head];
    u32 len = cmp_message_len(s);
    if (len > COMP_MAX_FRAME_SIZE) len = COMP_MAX_FRAME_SIZE;
    memcpy(out_body, s->data, len);
    cmp_drop_message_head();
    return len;
}

/* Peek-send-commit for BLE/lossy transports: NEVER drop head message when
 * transport admission fails (e.g. TX ring full or link disconnected). */
u32 mc_companion_send_next_msg(u32 (*queue)(const u8 *, u32)) {
    if (!queue) return 0u;
    if (!g_msgq_count) {
        const u8 empty = RESP_CODE_NO_MORE_MSGS;
        return queue(&empty, 1u);
    }
    const CompMsgQSlot *s = &g_msgq_slots[g_msgq_head];
    const u32 len = cmp_message_len(s);
    if (!len || len > COMP_MAX_FRAME_SIZE || !queue(s->data, len)) return 0u;
    cmp_drop_message_head();
    return 1u;
}

u8 g_comp_ble_msg_sync_pending;
static u32 s_ble_msg_sync_start_ms;

void mc_companion_ble_sync_request(u32 now_ms, u32 (*send)(const u8 *, u32)) {
    if (mc_companion_send_next_msg(send)) {
        g_comp_ble_msg_sync_pending = 0u;
    } else {
        g_comp_ble_msg_sync_pending = 1u;
        s_ble_msg_sync_start_ms = now_ms;
    }
}

u32 mc_companion_ble_sync_poll(u32 now_ms, u32 (*send)(const u8 *, u32)) {
    if (!g_comp_ble_msg_sync_pending) return 0u;
    if (mc_companion_send_next_msg(send) || (u32)(now_ms - s_ble_msg_sync_start_ms) >= 500u) {
        g_comp_ble_msg_sync_pending = 0u;
    }
    return g_comp_ble_msg_sync_pending;
}

void mc_companion_ble_sync_cancel(void) {
    g_comp_ble_msg_sync_pending = 0u;
}

#ifdef MC_COMP_T096_BADGE
u32 mc_companion_send_legacy_next(u32 (*queue)(const u8 *, u32)) {
    return mc_companion_send_next_msg(queue);
}
#endif

/* GET_CONTACTS uses a strict, list-wide "since". The RTC may lag behind
 * a restored snapshot or two syncs may occur in one second. Step past the
 * last visible cursor, not once per packet in a burst. Never adjust UTC. */
void cmp_touch_contact(CompContact *c, u32 rtc_sec) {
    u32 floor = g_comp_contact_floor;
    if (rtc_sec <= floor) rtc_sec = floor + (floor != 0xFFFFFFFFu);
    if (rtc_sec > c->lastmod) c->lastmod = rtc_sec;
}

CompRcliSeen g_comp_rcli_seen[COMP_RCLI_ADMINS];
u32          g_comp_rcli_floor;

u32 cmp_rcli_accept(const u8 *pub32, u32 sender_ts) {
    CompRcliSeen *slot = &g_comp_rcli_seen[0];
    for (u32 i = 0u; i < COMP_RCLI_ADMINS; i++) {
        CompRcliSeen *e = &g_comp_rcli_seen[i];
        if (e->ts != 0u && memcmp(e->pub6, pub32, 6u) == 0) {
            if (sender_ts <= e->ts) return 0u;
            e->ts = sender_ts;
            return 1u;
        }
        if (e->ts < slot->ts) slot = e; /* free (0) or oldest */
    }
    if (sender_ts <= g_comp_rcli_floor) return 0u;
    if (slot->ts > g_comp_rcli_floor) g_comp_rcli_floor = slot->ts;
    memcpy(slot->pub6, pub32, 6u);
    slot->ts = sender_ts;
    return 1u;
}

/* The owner grants remote CLI (again): start afresh, also after a clock far in the future. */
void cmp_rcli_forget(const u8 *pub32, u32 rtc_sec) {
    for (u32 i = 0u; i < COMP_RCLI_ADMINS; i++) {
        CompRcliSeen *e = &g_comp_rcli_seen[i];
        if (e->ts != 0u && memcmp(e->pub6, pub32, 6u) == 0) memset(e, 0, sizeof(*e));
    }
    if (g_comp_rcli_floor > rtc_sec && g_comp_rcli_floor - rtc_sec > 86400u) g_comp_rcli_floor = 0u;
    g_cli_prefs.prefs_dirty = 1u;
}

i32 cmp_lookup_peer_slot(const NodeState *node, const u8 *pfx, u32 pfx_len,
                         u8 *out_pub32, u8 *out_name32, CompContact **out_slot) {
    if (out_slot) *out_slot = 0;

    u32 cnt = g_comp_contact_cnt;
    if (cnt > COMP_MAX_CONTACTS) cnt = COMP_MAX_CONTACTS;
    for (u32 i = 0; i < cnt; i++) {
        CompContact *c = &g_comp_contacts[i];
        if (memcmp(c->pub_key, pfx, pfx_len) != 0) continue;
        u32 nz = 0;
        for (u32 k = 0; k < 32u; k++) nz |= c->pub_key[k];
        if (nz == 0u) continue; /* v1.19 (#3639): skip empty/all-zero pub_key */
        memcpy(out_pub32, c->pub_key, 32u);
        if (out_slot) *out_slot = c;
        if (out_name32) {
            if (c->name[0] != 0u) memcpy(out_name32, c->name, 32u);
            else cmp_fmt_short_hex(out_pub32, out_name32);
        }
        return 1;
    }

    u32 ncnt = node->neighbor_count;
    if (ncnt > NEIGHBOR_MAX) ncnt = NEIGHBOR_MAX;
    for (u32 i = 0; i < ncnt; i++) {
        const Neighbor *nb = &node->neighbors[i];
        if (memcmp(nb->pub_key, pfx, pfx_len) != 0) continue;
        u32 nz = 0;
        for (u32 k = 0; k < 32u; k++) nz |= nb->pub_key[k];
        if (nz == 0u) continue;
        memcpy(out_pub32, nb->pub_key, 32u);
        if (out_name32) cmp_fmt_short_hex(out_pub32, out_name32);
        return 2;
    }
    return 0;
}

/* Oldest update first. Move only slot indices, never whole adverts.
 * Each cache has its own order: importing a contact does not receive a path. */
static void advert_cache_touch(u8 *order, u32 previous_count, u32 slot) {
    if (slot == previous_count) { /* First write to the next free slot. */
        order[slot] = (u8)slot;
        return;
    }
    for (u32 i = 0; i + 1u < previous_count; ++i) {
        if (order[i] == slot) {
            memmove(order + i, order + i + 1u, previous_count - i - 1u);
            order[previous_count - 1u] = (u8)slot;
            return;
        }
    }
}

u32 cmp_route_to_contact(NodeState *node, Packet *pkt, const CompContact *slot) {
    u32 sent_flag = 1u;
    if (slot && slot->out_path_len != OUT_PATH_UNKNOWN) {
        u32 valid = 0;
        u32 pbytes = cmp_path_bytes(slot->out_path_len, &valid);
        if (valid) {
            pkt->header = (u8)((pkt->header & ~MC_PH_ROUTE_MASK) | MC_ROUTE_DIRECT);
            pkt->path_len = slot->out_path_len;
            if (pbytes > 0u) memcpy(pkt->path, slot->out_path, pbytes);
            sent_flag = 0u;
        }
    }
    if (sent_flag != 0u) {
        pkt->header = (u8)((pkt->header & ~MC_PH_ROUTE_MASK) | MC_ROUTE_FLOOD);
        pkt->path_len = 0u;
        mc_companion_apply_flood_scope(pkt);
    }
    cmp_mark_own_pkt(node, pkt);
    node->flags |= NODE_FLAG_TX_PENDING;
    return sent_flag;
}

/* A local update can advance the contact independently of the raw cache.
 * A matching timestamp may still supply a missing signed packet. */
static int blob_behind_contact(const u8 *pub32, u32 ts) {
    for (u32 i = 0; i < g_comp_contact_cnt && i < COMP_MAX_CONTACTS; i++) {
        const CompContact *c = &g_comp_contacts[i];
        if (ts < c->last_advert_ts && memcmp(c->pub_key, pub32, MC_PUB_KEY_SIZE) == 0) return 1;
    }
    return 0;
}

void cmp_blob_put(const u8 payload[static MC_PUB_KEY_SIZE + 4u], const u8 *raw, u32 raw_len) {
    if (raw_len == 0u || raw_len > sizeof(g_comp_blobs[0].raw)) return;
    u32 ts = mc_rd_le32(payload + MC_PUB_KEY_SIZE);
    u32 cnt = g_comp_blob_cnt;
    if (cnt > COMP_MAX_BLOBS) cnt = COMP_MAX_BLOBS;
    CompBlob *dst = 0;
    for (u32 i = 0; i < cnt; i++) {
        if (memcmp(g_comp_blobs[i].pub_key, payload, MC_PUB_KEY_SIZE) == 0) {
            dst = &g_comp_blobs[i];
            if (ts <= dst->advert_ts) return;
            break;
        }
    }
    if (blob_behind_contact(payload, ts)) return;
    if (!dst) {
        if (cnt < COMP_MAX_BLOBS) {
            dst = &g_comp_blobs[cnt];
            g_comp_blob_cnt = cnt + 1u;
        } else {
            dst = &g_comp_blobs[s_blob_order[0]];
        }
        memcpy(dst->pub_key, payload, MC_PUB_KEY_SIZE);
    }
    dst->advert_ts = ts;
    dst->len = (u16)raw_len;
    memcpy(dst->raw, raw, raw_len);
    advert_cache_touch(s_blob_order, cnt, (u32)(dst - g_comp_blobs));
}

u32 cmp_blob_get(const u8 *pub32, const u8 **out_raw) {
    u32 cnt = g_comp_blob_cnt;
    if (cnt > COMP_MAX_BLOBS) cnt = COMP_MAX_BLOBS;
    for (u32 i = 0; i < cnt; i++) {
        if (memcmp(g_comp_blobs[i].pub_key, pub32, 32u) == 0) {
            if (blob_behind_contact(pub32, g_comp_blobs[i].advert_ts)) return 0u;
            *out_raw = g_comp_blobs[i].raw;
            return g_comp_blobs[i].len;
        }
    }
    return 0u;
}

void cmp_conn_upsert(const u8 *pub32, u32 ts) {
    u32 cnt = g_comp_conn_cnt;
    if (cnt > COMP_MAX_CONNS) cnt = COMP_MAX_CONNS;
    for (u32 i = 0; i < cnt; i++) {
        if (memcmp(g_comp_conns[i].pub_key, pub32, 32u) == 0) {
            g_comp_conns[i].last_act = ts;
            return;
        }
    }
    CompConn *slot;
    if (cnt < COMP_MAX_CONNS) {
        slot = &g_comp_conns[cnt];
        g_comp_conn_cnt = cnt + 1u;
    } else {
        slot = &g_comp_conns[0];
    }
    memcpy(slot->pub_key, pub32, 32u);
    slot->last_act = ts;
}

void cmp_adv_path_save(const u8 *pub7, u8 path_len, u32 ts, const u8 *path) {
    u32 valid = 0;
    u32 pbytes = cmp_path_bytes(path_len, &valid);
    if (!valid) pbytes = 0u;
    u32 cnt = g_comp_adv_path_cnt;
    if (cnt > COMP_MAX_ADV_PATHS) cnt = COMP_MAX_ADV_PATHS;
    CompAdvPath *slot = 0;
    for (u32 i = 0; i < cnt; i++) {
        if (memcmp(g_comp_adv_paths[i].pub7, pub7, 7u) == 0) {
            slot = &g_comp_adv_paths[i];
            break;
        }
    }
    if (!slot) {
        if (cnt < COMP_MAX_ADV_PATHS) {
            slot = &g_comp_adv_paths[cnt];
            g_comp_adv_path_cnt = cnt + 1u;
        } else {
            slot = &g_comp_adv_paths[s_adv_path_order[0]];
        }
        memcpy(slot->pub7, pub7, 7u);
    }
    slot->path_len = path_len;
    slot->recv_ts  = ts;
    memset(slot->path, 0, 64u);
    if (pbytes > 0u) memcpy(slot->path, path, pbytes);
    advert_cache_touch(s_adv_path_order, cnt, (u32)(slot - g_comp_adv_paths));
}

/* Deferred Wi-Fi STA auto-start for Companion boot path (Issues #25 & #35) */
u32 mc_comp_wifi_autostart_tick(u32 now_ms, u32 *started_flag,
                                i32 (*start_sta_fn)(const u8 *ssid, u32 ssid_len,
                                                    const u8 *pwd, u32 pwd_len)) {
    return mc_wifi_autostart_tick(now_ms, started_flag, start_sta_fn);
}
