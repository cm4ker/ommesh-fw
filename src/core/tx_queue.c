/* ============================================================================
 * MeshCore Core — Repeater TX Queue, Delay/CAD Retry, Scheduler & Radio Logger
 * Freestanding C (zero libc/heap/FPU, Xtensa dc232b safe via mc_udiv32).
 * Addresses:
 *   - #4:  Unified dutycycle / af lookup across ARM, RV32, Xtensa
 *   - #6:  flood.advert.interval (0 disables scheduled flood; 3..168h honored)
 *   - #7:  Separate txdelay (flood) and direct.txdelay (direct/trace)
 *   - #8:  cad_enabled respected when transmitting/forwarding
 *   - #10: Non-blocking TX queue with CAD busy retry + deadline, fwd_count on
 *          TX_DONE only, and seen-table rollback on drop/failure
 *   - #12: Live USB console radio event logging gated by g_cli_prefs.logging
 * ============================================================================ */
#include "mc_core.h"

extern u32 mc_dutycycle_allow_x1000(void *d_ptr, u32 now_ms, u32 airtime_ms, u32 af_x1000) __attribute__((weak));
extern u32 mc_ack_table_match_ex(void *, u32, u32 *, u8 *) __attribute__((weak));
extern u32 mc_ack_table_touch(void *tbl_ptr, u32 ack, u32 now_ms) __attribute__((weak));

u32 g_rptr_txq_len;

#define MC_TXQ_MAX_DELAY_MS        4000u
#define MC_TXQ_CAD_MIN_WAIT_MS     3000u
#define MC_TXQ_CAD_MAX_WAIT_MS     6000u
#define MC_TXQ_BUSY_MAX_MS         4000u
#define MC_FW_GET_COOLDOWN_MS      1000u
#define MC_TXQ_RESEND_BUSY_MAX_MS  4000u
#define MC_TXQ_RESEND_FIXED_MS     1500u
#define MC_TXQ_RESEND_MARGIN_MS    40u
#define MC_TXQ_RESEND_JITTER_MS    100u
#define MC_TXQ_FLAG_BUSY_WAIT      0x20u /* internal: cad_busy_start valid */
#define MC_COMP_CAD_WINDOW_MS      4000u
#define MC_COMP_DUTY_RETRIES       25u

/* Internal deferral reason; the public executor reports either wait as 1. */
#define COMP_TX_WAIT_CAD           3u

static u32 (*s_txq_rx_busy_cb)(u32 now_ms);
static i32 (*s_txq_rssi_cb)(void);
static u32 (*s_txq_tx_cr_cb)(const u8 *buf, u32 len, u8 cr);
static u32   s_txq_prng;

static u32 txq_rand_u32(u32 mix) {
    u32 x = s_txq_prng ^ mix ^ 0x9E3779B9u;
    if (x == 0u) x = 0x6D2B79F5u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    s_txq_prng = x;
    return x;
}

/* Random LBT busy backoff {120, 240, 360} ms (matches meshcore-dev / meshcore-rs). */
static u32 txq_busy_backoff_ms(u32 seed) {
    return (1u + mc_umod32(txq_rand_u32(seed), 3u)) * 120u;
}

static u32 txq_channel_busy(u32 now_ms, u32 do_cad, u32 (*radio_cad)(void)) {
    if (s_txq_rx_busy_cb != NULL && s_txq_rx_busy_cb(now_ms) != 0u) {
        return 1u;
    }
    if (g_cli_prefs.int_thresh != 0u && s_txq_rssi_cb != NULL) {
        i16 nf = mc_stats_get_noise_floor();
        if (nf < 0) {
            i32 rssi = s_txq_rssi_cb();
            if (rssi < 0 && rssi > (i32)nf + (i32)g_cli_prefs.int_thresh) {
                return 1u;
            }
        }
    }
    if (do_cad && radio_cad != NULL && radio_cad() != 0u) {
        return 1u;
    }
    return 0u;
}

/* ============================================================================
 * Radio Event Logger (Issue #12)
 * Emits single-line events to USB serial when g_cli_prefs.logging != 0.
 * ============================================================================ */
static void log_emit(void (*log_write)(const u8 *buf, u32 len), const u8 *buf, u32 len) {
    if (!log_write || len == 0u || g_cli_prefs.logging == 0u) return;
    log_write(buf, len);
}

static void log_put_snr_x4(u8 *buf, u32 cap, u32 *pos, i8 snr_x4) {
    static const char *const k_q2[4] = { ".00", ".25", ".50", ".75" };
    i32 v = (i32)snr_x4;
    if (v < 0) {
        mc_buf_putc(buf, cap, pos, '-');
        v = -v;
    }
    mc_buf_put_u32(buf, cap, pos, (u32)v >> 2);
    mc_buf_puts(buf, cap, pos, k_q2[(u32)v & 3u]);
}

void mc_rptr_log_rx(void (*log_write)(const u8 *buf, u32 len),
                    const Packet *pkt, u32 raw_len, i16 rssi_dbm) {
    if (!log_write || !pkt || g_cli_prefs.logging == 0u) return;
    u8 line[128];
    u32 pos = 0u;
    u8 ptype = (u8)((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    u8 route = (u8)(pkt->header & MC_PH_ROUTE_MASK);
    mc_buf_puts(line, sizeof(line), &pos, "[LOG] RX len=");
    mc_buf_put_u32(line, sizeof(line), &pos, raw_len);
    mc_buf_puts(line, sizeof(line), &pos, " type=");
    mc_buf_put_u32(line, sizeof(line), &pos, ptype);
    mc_buf_puts(line, sizeof(line), &pos, " route=");
    mc_buf_put_u32(line, sizeof(line), &pos, route);
    mc_buf_puts(line, sizeof(line), &pos, " rssi=");
    mc_buf_put_i32(line, sizeof(line), &pos, (i32)rssi_dbm);
    mc_buf_puts(line, sizeof(line), &pos, " snr=");
    log_put_snr_x4(line, sizeof(line), &pos, pkt->snr);
    mc_buf_puts(line, sizeof(line), &pos, "\r\n");
    log_emit(log_write, line, pos);
}

void mc_rptr_log_rx_err(void (*log_write)(const u8 *buf, u32 len), i32 code) {
    if (!log_write || g_cli_prefs.logging == 0u) return;
    u8 line[64];
    u32 pos = 0u;
    mc_buf_puts(line, sizeof(line), &pos, "[LOG] RX ERR code=");
    mc_buf_put_i32(line, sizeof(line), &pos, code);
    mc_buf_puts(line, sizeof(line), &pos, "\r\n");
    log_emit(log_write, line, pos);
}

void mc_rptr_log_tx_ok(void (*log_write)(const u8 *buf, u32 len),
                       const Packet *pkt, u32 raw_len, u32 air_ms, u32 is_fwd) {
    if (!log_write || !pkt || g_cli_prefs.logging == 0u) return;
    u8 line[128];
    u32 pos = 0u;
    u8 ptype = (u8)((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    u8 route = (u8)(pkt->header & MC_PH_ROUTE_MASK);
    mc_buf_puts(line, sizeof(line), &pos, "[LOG] TX OK len=");
    mc_buf_put_u32(line, sizeof(line), &pos, raw_len);
    mc_buf_puts(line, sizeof(line), &pos, " air=");
    mc_buf_put_u32(line, sizeof(line), &pos, air_ms);
    mc_buf_puts(line, sizeof(line), &pos, "ms type=");
    mc_buf_put_u32(line, sizeof(line), &pos, ptype);
    mc_buf_puts(line, sizeof(line), &pos, " route=");
    mc_buf_put_u32(line, sizeof(line), &pos, route);
    mc_buf_puts(line, sizeof(line), &pos, is_fwd ? " fwd=1\r\n" : " fwd=0\r\n");
    log_emit(log_write, line, pos);
}

void mc_rptr_log_tx_fail(void (*log_write)(const u8 *buf, u32 len),
                         const char *reason, u32 detail) {
    if (!log_write || g_cli_prefs.logging == 0u) return;
    u8 line[96];
    u32 pos = 0u;
    mc_buf_puts(line, sizeof(line), &pos, "[LOG] TX FAIL ");
    mc_buf_puts(line, sizeof(line), &pos, reason ? reason : "err");
    if (detail != 0u) {
        mc_buf_puts(line, sizeof(line), &pos, " code=");
        mc_buf_put_u32(line, sizeof(line), &pos, detail);
    }
    mc_buf_puts(line, sizeof(line), &pos, "\r\n");
    log_emit(log_write, line, pos);
}

void mc_rptr_log_tx_skip(void (*log_write)(const u8 *buf, u32 len),
                         const char *reason, u32 wait_ms) {
    if (!log_write || g_cli_prefs.logging == 0u) return;
    u8 line[96];
    u32 pos = 0u;
    mc_buf_puts(line, sizeof(line), &pos, "[LOG] TX SKIP ");
    mc_buf_puts(line, sizeof(line), &pos, reason ? reason : "skip");
    if (wait_ms != 0u) {
        mc_buf_puts(line, sizeof(line), &pos, " wait=");
        mc_buf_put_u32(line, sizeof(line), &pos, wait_ms);
        mc_buf_puts(line, sizeof(line), &pos, "ms");
    }
    mc_buf_puts(line, sizeof(line), &pos, "\r\n");
    log_emit(log_write, line, pos);
}

/* ============================================================================
 * Duty Cycle & Flood Advert Helpers (Issues #4 & #6)
 * ============================================================================ */
u32 mc_rptr_get_af_x1000(void) {
    mc_cli_prefs_ensure_init();
    return g_cli_prefs.af_x1000;
}

u32 mc_rptr_flood_advert_due(u32 now_ms, u32 last_adv_ms, u8 flood_interval_h) {
    if (flood_interval_h == 0u) return 0u;
    u32 hrs = flood_interval_h;
    if (hrs > 168u) hrs = 168u;
    u32 period_ms = hrs * 3600000u;
    return ((now_ms - last_adv_ms) >= period_ms) ? 1u : 0u;
}

/* ============================================================================
 * TX Queue, Forwarding Delays & CAD Retry (Issues #7, #8, #10)
 * ============================================================================ */
void mc_txq_init(McTxQueue *q) {
    if (!q) return;
    memset(q, 0, sizeof(*q));
    g_rptr_txq_len = 0u;
}

void mc_txq_set_resend_busy_cb(McTxQueue *q, u32 (*cb)(void)) {
    if (!q) return;
    q->resend_busy = cb;
}

void mc_txq_set_rx_busy_cb(u32 (*cb)(u32 now_ms)) {
    s_txq_rx_busy_cb = cb;
}

void mc_txq_set_rssi_cb(i32 (*cb)(void)) {
    s_txq_rssi_cb = cb;
}

void mc_txq_set_tx_cr_cb(u32 (*cb)(const u8 *buf, u32 len, u8 cr)) {
    s_txq_tx_cr_cb = cb;
}

u32 mc_txq_resend_window_ms(u32 airtime_ms, u8 attempt) {
    u32 att = (attempt > 0u) ? (u32)attempt : 1u;
    u32 w = MC_TXQ_RESEND_FIXED_MS + (airtime_ms << 1) + MC_TXQ_RESEND_MARGIN_MS +
            (att - 1u) * MC_TXQ_RESEND_JITTER_MS;
    u32 cap = MC_TXQ_RESEND_FIXED_MS + airtime_ms + (airtime_ms << 1);
    return (w > cap) ? cap : w;
}

static inline u32 txq_pkt_is_direct(const Packet *pkt) {
    u8 route = pkt->header & MC_PH_ROUTE_MASK;
    return (route == MC_ROUTE_DIRECT || route == MC_ROUTE_TRANSPORT_DIRECT) ? 1u : 0u;
}

/* Dynamic CR applies only to forwarded RX packets (their Packet.snr is the
 * received SNR) and never changes the persistent/configured radio profile. */
static u8 txq_effective_cr(const NodeState *node, const Packet *pkt, u8 flags) {
    if (!node || !pkt || !s_txq_tx_cr_cb || !g_cli_prefs.dyncr ||
        (flags & MC_TXQ_FLAG_FWD) == 0u) return 0u;
    return mc_radio_dynamic_cr(&node->radio, pkt->snr);
}

static inline u32 txq_pkt_is_ack_like(const Packet *pkt) {
    u8 ptype = (u8)((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    if (ptype == MC_PT_ACK && pkt->payload_len > 0u) return 1u;
    if (ptype == MC_PT_MULTIPART && pkt->payload_len >= 5u &&
        (pkt->payload[0] & 0x0Fu) == MC_PT_ACK) return 1u;
    return 0u;
}

static u32 txq_next_hop_key(const Packet *pkt, const u8 **out_key, u8 *out_len) {
    if (out_key) *out_key = NULL;
    if (out_len) *out_len = 0u;
    if (!pkt || !txq_pkt_is_direct(pkt)) return 0u;

    u8 ptype = (u8)((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    if (ptype == MC_PT_TRACE) {
        if (pkt->payload_len < 9u) return 0u;
        u32 sz = (u32)(pkt->payload[8] & 3u);
        u32 hlen = 1u << sz;
        if (hlen > 4u) return 0u;
        u32 ofs = 9u + ((u32)(pkt->path_len & 0x3Fu) << sz);
        if (ofs + hlen > (u32)pkt->payload_len) return 0u; /* terminal leg */
        if (out_key) *out_key = &pkt->payload[ofs];
        if (out_len) *out_len = (u8)hlen;
        return 1u;
    }

    u32 hcnt = pkt->path_len & MC_PATH_HASH_COUNT_MASK;
    u32 hsz  = ((u32)(pkt->path_len >> 6) & 3u) + 1u;
    if (hcnt == 0u || hsz > 3u) return 0u;
    if (out_key) *out_key = pkt->path;
    if (out_len) *out_len = (u8)hsz;
    return 1u;
}

static McResendFeedback *txq_fb_find(McTxQueue *q, const u8 *key, u8 key_len) {
    for (u32 i = 0u; i < MC_TXQ_FB_ENTRIES; i++) {
        McResendFeedback *e = &q->fb[i];
        if (e->key_len == key_len && memcmp(e->key, key, key_len) == 0) {
            return e;
        }
    }
    return NULL;
}

static void txq_fb_note_tx2(McTxQueue *q, const Packet *pkt, u8 sending_attempts) {
    if (!q || sending_attempts != 2u) return;
    const u8 *key = NULL;
    u8 klen = 0u;
    if (!txq_next_hop_key(pkt, &key, &klen)) return;

    McResendFeedback *e = txq_fb_find(q, key, klen);
    if (!e) {
        e = &q->fb[0];
        for (u32 i = 0u; i < MC_TXQ_FB_ENTRIES; i++) {
            McResendFeedback *cand = &q->fb[i];
            if (cand->key_len == 0u) { e = cand; break; }
            if (cand->misses < e->misses) e = cand;
        }
        memset(e, 0, sizeof(*e));
        memcpy(e->key, key, klen);
        e->key_len = klen;
    }
    if (e->misses < MC_TXQ_FB_MAX_MISSES) {
        e->misses++;
    }
}

static void txq_fb_note_echo(McTxQueue *q, const Packet *queued_pkt) {
    if (!q || !queued_pkt) return;
    const u8 *key = NULL;
    u8 klen = 0u;
    if (!txq_next_hop_key(queued_pkt, &key, &klen)) return;
    McResendFeedback *e = txq_fb_find(q, key, klen);
    if (e) e->misses = 0u;
}

static u8 txq_resend_attempts_allowed(const McTxQueue *q, const Packet *pkt) {
    mc_cli_prefs_ensure_init();
    u8 max_a = g_cli_prefs.max_resend_attempts;
    if (max_a > 3u) max_a = 3u;
    if (max_a <= 1u || !q) return max_a;

    const u8 *key = NULL;
    u8 klen = 0u;
    if (!txq_next_hop_key(pkt, &key, &klen)) return max_a;

    for (u32 i = 0u; i < MC_TXQ_FB_ENTRIES; i++) {
        const McResendFeedback *e = &q->fb[i];
        if (e->misses >= MC_TXQ_FB_MAX_MISSES && e->key_len == klen &&
            memcmp(e->key, key, klen) == 0) {
            return 1u; /* non-echoing next hop: cap at 1 resend */
        }
    }
    return max_a;
}

static u32 txq_is_retry_match(const Packet *rx, const Packet *queued) {
    u8 rx_pt = (u8)((rx->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    u8 q_pt  = (u8)((queued->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);

    if (rx_pt == MC_PT_TRACE) {
        if (q_pt != MC_PT_TRACE) return 0u;
        if (rx->payload_len != queued->payload_len) return 0u;
        if (memcmp(rx->payload, queued->payload, rx->payload_len) != 0) return 0u;
        if (rx->path_len <= queued->path_len) return 0u;
        if (queued->path_len > 0u &&
            memcmp(rx->path, queued->path, queued->path_len) != 0) {
            return 0u;
        }
        return 1u;
    }

    if (q_pt == MC_PT_TRACE) return 0u;
    u32 same_type = (rx_pt == q_pt) ? 1u : (txq_pkt_is_ack_like(rx) && txq_pkt_is_ack_like(queued));
    if (!same_type) return 0u;

    /* Strictly downstream copy only: fewer remaining relay hashes proves our next hop forwarded it */
    u32 rx_hcnt = rx->path_len & MC_PATH_HASH_COUNT_MASK;
    u32 q_hcnt  = queued->path_len & MC_PATH_HASH_COUNT_MASK;
    if (rx_hcnt >= q_hcnt) return 0u;

    u8 h_rx[MC_MAX_HASH_SIZE];
    u8 h_q[MC_MAX_HASH_SIZE];
    mc_mesh_dedup_hash(rx, h_rx);
    mc_mesh_dedup_hash(queued, h_q);
    return (memcmp(h_rx, h_q, MC_MAX_HASH_SIZE) == 0) ? 1u : 0u;
}

u32 mc_txq_calc_delay_ms(const NodeState *node, const Packet *pkt, u32 route_act, u32 enc_len) {
    if (!node || !pkt) return 0u;
    mc_cli_prefs_ensure_init();
    RadioParams eff_cfg = node->radio;
    if (route_act == ROUTE_FORWARD_FLOOD || route_act == ROUTE_FORWARD_DIRECT ||
        route_act == ROUTE_FORWARD_TRACE) {
        u8 cr = txq_effective_cr(node, pkt, MC_TXQ_FLAG_FWD);
        if (cr != 0u) eff_cfg.cr = cr;
    }
    u32 air_ms = mc_radio_airtime_ms(&eff_cfg, (enc_len > 0u) ? enc_len : ((u32)pkt->payload_len + 8u));
    if (air_ms == 0u) air_ms = 50u;
    if (air_ms > 10000u) air_ms = 10000u;

    u32 mix = ((u32)node->pub_key[0] << 24) ^ ((u32)node->pub_key[1] << 16) ^
              ((u32)pkt->payload[0] << 8) ^ (u32)pkt->path_len ^ node->uptime_ms;

    if (route_act == ROUTE_FORWARD_DIRECT || route_act == ROUTE_FORWARD_TRACE) {
        u32 df = (u32)g_cli_prefs.direct_tx_delay_x1000;
        if (df == 0u) return 0u;
        u32 max_d = mc_udiv32(air_ms * df, 1000u);
        if (max_d > MC_TXQ_MAX_DELAY_MS) max_d = MC_TXQ_MAX_DELAY_MS;
        if (max_d <= 1u) return 1u;
        return 1u + mc_umod32(txq_rand_u32(mix), max_d);
    }

    /* Flood forwarding delay: uniform random in [1, min(5 * airtime * txdelay, 4000ms)]
     * matching meshcore-dev (MyMesh.cpp:547-554) and meshcore-rs (repeater.rs:1402-1412). */
    u32 ff = (u32)g_cli_prefs.tx_delay_x1000;
    if (ff == 0u) return 0u;

    u32 max_d = mc_udiv32(air_ms * ff * 5u, 1000u);
    if (max_d > MC_TXQ_MAX_DELAY_MS) max_d = MC_TXQ_MAX_DELAY_MS;
    if (max_d <= 1u) return 1u;
    return 1u + mc_umod32(txq_rand_u32(mix), max_d);
}

/* Some host suites link the dispatcher without a puller or hardware clock. */
extern u32 hal_millis(void) __attribute__((weak));
extern void mc_fwpull_tx_result(const void *, const void *, u32, u32) __attribute__((weak));
extern u32 mc_fwpull_tx_pending(const void *) __attribute__((weak));
extern void mc_companion_ota_check_tx_result(u32, u32) __attribute__((weak));

static u32 txq_tx_end(u32 now_ms) {
    u32 (*clock_ms)(void) = (u32 (*)(void))mc_weak_ptr((void *)hal_millis);
    return clock_ms ? clock_ms() : now_ms;
}

static u32 txq_fw_stale(const Packet *pkt) {
    return pkt->fw_token && mc_fwpull_tx_pending && !mc_fwpull_tx_pending(pkt);
}

static void txq_fw_result(NodeState *node, const Packet *pkt, u32 now_ms, u32 sent) {
    if (pkt->fw_token && mc_fwpull_tx_result)
        mc_fwpull_tx_result(node, pkt, txq_tx_end(now_ms), sent);
}

static u32 txq_priority(const McTxItem *it) {
    return (it->flags & MC_TXQ_FLAG_FW) ? 2u : (it->sending_attempts != 0u);
}

static void txq_sync_len(const McTxQueue *q) {
    g_rptr_txq_len = q ? (u32)q->count : 0u;
}

static void txq_release_item(McTxQueue *q, McTxItem *it) {
    it->active           = 0u;
    it->sending_attempts = 0u;
    it->cad_busy_start   = 0u;
    it->flags            = 0u;
    it->cr               = 0u;
    if (q->count > 0u) q->count--;
    txq_sync_len(q);
}

static void txq_drop_item(McTxQueue *q, NodeState *node, McTxItem *it,
                          void (*log_write)(const u8 *buf, u32 len),
                          const char *reason, u32 detail, u32 is_skip) {
    if (it->flags & MC_TXQ_FLAG_FW)
        txq_fw_result(node, &it->pkt, node ? node->uptime_ms : 0u, 0u);
    if (it->sending_attempts == 0u) {
        mc_stats_note_err_event();
        if ((it->flags & MC_TXQ_FLAG_FWD) != 0u && node) {
            if (txq_pkt_is_ack_like(&it->pkt)) {
                mc_ack_dedup_remove(node, &it->pkt);
            } else {
                mc_seen_remove(&node->seen, it->hash8);
            }
        }
    }
    if (is_skip) {
        mc_rptr_log_tx_skip(log_write, reason, detail);
    } else {
        mc_rptr_log_tx_fail(log_write, reason, detail);
    }
    txq_release_item(q, it);
}

u32 mc_txq_enqueue(McTxQueue *q, NodeState *node, const Packet *pkt,
                   const u8 *hash8, u32 now_ms, u32 delay_ms, u8 flags,
                   void (*log_write)(const u8 *buf, u32 len)) {
    if (!q || !pkt) return 0u;
    mc_cli_prefs_ensure_init();
    if (flags & MC_TXQ_FLAG_FW) {
        if (q->count >= MC_TXQ_CAP - MC_TXQ_SHED_FREE) return 0u;
        flags |= MC_TXQ_FLAG_NO_RETRY | MC_TXQ_FLAG_CHECK_CAD | MC_TXQ_FLAG_CHECK_DUTY;
    }
    McTxItem *slot = NULL;
    for (u32 i = 0u; i < MC_TXQ_CAP; i++) {
        if (!q->items[i].active) {
            slot = &q->items[i];
            break;
        }
    }
    /* A full queue must still admit ordinary mesh traffic ahead of OTA. */
    if (!slot && !(flags & MC_TXQ_FLAG_FW)) {
        for (u32 i = 0u; i < MC_TXQ_CAP; i++) {
            if (q->items[i].flags & MC_TXQ_FLAG_FW) {
                slot = &q->items[i];
                txq_drop_item(q, node, slot, log_write, "fw_shed", 0u, 1u);
                break;
            }
        }
    }
    if (!slot) {
        mc_stats_note_err_event();
        if ((flags & MC_TXQ_FLAG_FWD) != 0u && node) {
            if (txq_pkt_is_ack_like(pkt)) {
                mc_ack_dedup_remove(node, pkt);
            } else if (hash8) {
                mc_seen_remove(&node->seen, hash8);
            }
        }
        mc_rptr_log_tx_fail(log_write, "qfull", 0u);
        return 0u;
    }

    slot->pkt = *pkt;
    if (hash8) {
        memcpy(slot->hash8, hash8, MC_MAX_HASH_SIZE);
    } else {
        memset(slot->hash8, 0, MC_MAX_HASH_SIZE);
    }
    slot->send_at_ms       = now_ms + delay_ms;
    slot->cr               = node ? txq_effective_cr(node, pkt, flags) : 0u;

    u32 wait_budget = MC_TXQ_CAD_MIN_WAIT_MS;
    if (node) {
        RadioParams eff_cfg = node->radio;
        if (slot->cr != 0u) eff_cfg.cr = slot->cr;
        u32 est_air = mc_radio_airtime_ms(&eff_cfg, (u32)pkt->payload_len + 8u);
        u32 scaled = est_air << 2;
        if (scaled > wait_budget) wait_budget = scaled;
        if (wait_budget > MC_TXQ_CAD_MAX_WAIT_MS) wait_budget = MC_TXQ_CAD_MAX_WAIT_MS;
    }
    slot->deadline_ms      = slot->send_at_ms + wait_budget;
    slot->cad_busy_start   = 0u;
    slot->flags            = (u8)(flags & (u8)~MC_TXQ_FLAG_BUSY_WAIT);
    slot->cad_retries      = 0u;
    slot->sending_attempts = 0u;
    slot->active           = 1u;
    q->count++;
    txq_sync_len(q);
    return 1u;
}

u32 mc_txq_enqueue_direct_ack(McTxQueue *q, NodeState *node, const Packet *pkt,
                              const u8 *hash8, u32 now_ms, u32 base_delay_ms,
                              u8 flags, void (*log_write)(const u8 *buf, u32 len)) {
    if (!q || !pkt) return 0u;
    u8 ptype = (u8)((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    const u8 *ack_pay = pkt->payload;
    u16 ack_len = pkt->payload_len;
    u32 delay = base_delay_ms;

    if (ptype == MC_PT_MULTIPART) {
        if (pkt->payload_len < 5u || (pkt->payload[0] & 0x0Fu) != MC_PT_ACK) {
            return 0u;
        }
        u32 remaining = (u32)(pkt->payload[0] >> 4);
        /* Upstream PR #3573: preserve direct.txdelay + (remaining + 1) * 300 ms */
        delay += (remaining + 1u) * 300u;
        ack_pay = pkt->payload + 1u;
        ack_len = (u16)(pkt->payload_len - 1u);
    } else if (ptype != MC_PT_ACK || pkt->payload_len < 4u) {
        return mc_txq_enqueue(q, node, pkt, hash8, now_ms, base_delay_ms, flags, log_write);
    }

    u32 hcnt = pkt->path_len & MC_PATH_HASH_COUNT_MASK;
    u32 hsz  = ((u32)(pkt->path_len >> 6) & 3u) + 1u;
    u32 pbytes = (hsz <= 3u) ? (hcnt * hsz) : 0u;
    if (pbytes > MC_MAX_PATH_SIZE) pbytes = 0u;

    mc_cli_prefs_ensure_init();
    u32 extra = g_cli_prefs.multi_acks;
    if (extra > 3u) extra = 3u;

    u32 queued = 0u;
    Packet tmp;
    while (extra > 0u) {
        if ((u32)ack_len + 1u <= MC_MAX_PACKET_PAYLOAD) {
            memset(&tmp, 0, PKT_OFF_PATH);
            tmp.header = (u8)((MC_PT_MULTIPART << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
            tmp.path_len = pkt->path_len;
            tmp.snr = pkt->snr;
            tmp.rssi = pkt->rssi;
            if (pbytes > 0u) memcpy(tmp.path, pkt->path, pbytes);
            tmp.payload[0] = (u8)((extra << 4) | MC_PT_ACK);
            memcpy(tmp.payload + 1u, ack_pay, ack_len);
            tmp.payload_len = (u16)(ack_len + 1u);
            if (mc_txq_enqueue(q, node, &tmp, NULL, now_ms, delay,
                               (u8)(flags | MC_TXQ_FLAG_NO_RETRY), log_write) != 0u) {
                queued++;
            }
            /* Upstream PR #3573: 300 ms gap after each multi-ACK before final ACK */
            delay += 300u;
        }
        extra--;
    }

    memset(&tmp, 0, PKT_OFF_PATH);
    tmp.header = (u8)((MC_PT_ACK << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
    tmp.path_len = pkt->path_len;
    tmp.snr = pkt->snr;
    tmp.rssi = pkt->rssi;
    if (pbytes > 0u) memcpy(tmp.path, pkt->path, pbytes);
    memcpy(tmp.payload, ack_pay, ack_len);
    tmp.payload_len = ack_len;
    if (mc_txq_enqueue(q, node, &tmp, hash8, now_ms, delay, flags, log_write) != 0u) {
        queued++;
    }
    return queued;
}

/* PR #2670 echo cancellation: call BEFORE mc_mesh_route_rx() so downstream
 * forwards of packets we already transmitted are seen before dedup drops them.
 * Returns: 0 = no match, 1 = TRACE resend cancelled (keep processing RX),
 *          2 = DIRECT non-TRACE resend cancelled (caller may drop RX). */
u32 mc_txq_cancel_on_rx(McTxQueue *q, const NodeState *node, const Packet *rx_pkt,
                        void (*log_write)(const u8 *buf, u32 len)) {
    if (!q || !node || !rx_pkt || q->count == 0u) return 0u;
    if (!txq_pkt_is_direct(rx_pkt)) return 0u;

    u8 ptype = (u8)((rx_pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    if (ptype == MC_PT_TRACE) {
        if ((rx_pkt->path_len & 0xC0u) != 0u || rx_pkt->payload_len < 9u) return 0u;
        u32 sz = (u32)(rx_pkt->payload[8] & 3u);
        u32 hlen = 1u << sz;
        u32 route_len = (u32)rx_pkt->payload_len - 9u;
        if ((route_len & (hlen - 1u)) != 0u) return 0u;
        if (((u32)rx_pkt->path_len << sz) > route_len) return 0u;

        for (u32 i = 0u; i < MC_TXQ_CAP; i++) {
            McTxItem *it = &q->items[i];
            if (!it->active || it->sending_attempts == 0u || !txq_pkt_is_direct(&it->pkt)) continue;
            u8 qpt = (u8)((it->pkt.header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
            if (qpt != MC_PT_TRACE || it->pkt.payload_len < 9u) continue;
            u32 qsz = (u32)(it->pkt.payload[8] & 3u);
            if (((u32)(it->pkt.path_len & 0x3Fu) << qsz) >= (u32)(it->pkt.payload_len - 9u)) continue;
            if (txq_is_retry_match(rx_pkt, &it->pkt)) {
                txq_fb_note_echo(q, &it->pkt);
                mc_rptr_log_tx_skip(log_write, "trace_echo", 0u);
                txq_release_item(q, it);
                return 1u;
            }
        }
        return 0u;
    }

    u32 rx_hcnt = rx_pkt->path_len & MC_PATH_HASH_COUNT_MASK;
    u32 rx_hsz  = ((u32)(rx_pkt->path_len >> 6) & 3u) + 1u;
    u32 is_next_hop = (rx_hcnt > 0u && rx_hsz <= 3u &&
                       memcmp(rx_pkt->path, node->pub_key, rx_hsz) == 0) ? 1u : 0u;
    if (is_next_hop) return 0u;

    for (u32 i = 0u; i < MC_TXQ_CAP; i++) {
        McTxItem *it = &q->items[i];
        if (!it->active || it->sending_attempts == 0u || !txq_pkt_is_direct(&it->pkt)) continue;
        if (txq_is_retry_match(rx_pkt, &it->pkt)) {
            txq_fb_note_echo(q, &it->pkt);
            mc_rptr_log_tx_skip(log_write, "echo_cancel", 0u);
            txq_release_item(q, it);
            return 2u;
        }
    }
    return 0u;
}

/* PR #2670 final-hop ACK cancel: cancels at most ONE (oldest) queued
 * FINAL_HOP TXT_MSG resend (sending_attempts > 0) when a first-seen ACK
 * arrives from the destination or along the return path. */
u32 mc_txq_cancel_final_hop_ack(McTxQueue *q, void (*log_write)(const u8 *buf, u32 len)) {
    if (!q || q->count == 0u) return 0u;
    McTxItem *oldest = NULL;
    for (u32 i = 0u; i < MC_TXQ_CAP; i++) {
        McTxItem *it = &q->items[i];
        if (!it->active || it->sending_attempts == 0u) continue;
        if ((it->flags & MC_TXQ_FLAG_FINAL_HOP) == 0u) continue;
        if (!txq_pkt_is_direct(&it->pkt)) continue;
        u8 pt = (u8)((it->pkt.header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
        if (pt != MC_PT_TXT_MSG) continue;
        if (!oldest || (i32)(it->send_at_ms - oldest->send_at_ms) < 0) {
            oldest = it;
        }
    }
    if (!oldest) return 0u;
    mc_rptr_log_tx_skip(log_write, "ack_cancel", 0u);
    txq_release_item(q, oldest);
    return 1u;
}

u32 mc_txq_poll(McTxQueue *q, NodeState *node, u32 now_ms, void *duty_st,
                const McTxOps *ops) {
    if (!q || !node || !ops || !ops->radio_tx || q->count == 0u) return 0u;
    if ((node->flags & NODE_FLAG_RADIO_DIRTY) != 0u) return 0u;

    /* Ready mesh sends, then mesh resends, then firmware. Only long GET
     * replies share the FEM cooldown. Queries remain eligible immediately. */
    if (q->fw_cooling && (i32)(now_ms - q->fw_get_at_ms) >= 0) q->fw_cooling = 0u;
    McTxItem *best = NULL;
    for (u32 i = 0u; i < MC_TXQ_CAP; i++) {
        McTxItem *it = &q->items[i];
        if (!it->active) continue;
        if (it->flags & MC_TXQ_FLAG_FW) {
            if (txq_fw_stale(&it->pkt)) { txq_release_item(q, it); continue; }
            if (q->fw_cooling && it->pkt.fw_kind == ANON_REQ_TYPE_FW_GET &&
                it->pkt.payload_len >= 128u) continue;
        }
        if ((i32)(now_ms - it->send_at_ms) < 0) continue;
        if (!best) {
            best = it;
            continue;
        }
        u32 it_pri   = txq_priority(it);
        u32 best_pri = txq_priority(best);
        if (it_pri < best_pri ||
            (it_pri == best_pri && (i32)(it->send_at_ms - best->send_at_ms) < 0)) {
            best = it;
        }
    }
    if (!best) return 0u;

    u8 raw[MC_MAX_TRANS_UNIT];
    i32 n = mc_packet_encode(&best->pkt, raw);
    if (n <= 0) {
        txq_drop_item(q, node, best, ops->log_write, "encode", 0u, 0u);
        return 0u;
    }
    u32 len = (u32)n;
    RadioParams eff_cfg = node->radio;
    u32 use_cr = s_txq_tx_cr_cb && best->cr && best->cr != node->radio.cr;
    if (use_cr) eff_cfg.cr = best->cr;
    u32 air = mc_radio_airtime_ms(&eff_cfg, len);

    mc_cli_prefs_ensure_init();
    u32 is_fw = best->flags & MC_TXQ_FLAG_FW;
    u32 is_resend = (best->sending_attempts > 0u) ? 1u : 0u;
    u32 do_duty = ((best->flags & MC_TXQ_FLAG_CHECK_DUTY) != 0u &&
                   ops->duty_allow != NULL && duty_st != NULL) ? 1u : 0u;
    u32 do_cad  = ((best->flags & MC_TXQ_FLAG_CHECK_CAD) != 0u &&
                   (is_fw || g_cli_prefs.cad_enabled != 0u) && ops->radio_cad != NULL) ? 1u : 0u;
    u32 af_x1000 = do_duty ? mc_rptr_get_af_x1000() : 0u;

    if (is_resend) {
        /* PR #2670 non-invasive resend LBT: keep radio in RX so downstream echo
         * can cancel the resend. Never force a resend onto a busy channel. */
        u32 busy = 0u;
        if (q->resend_busy != NULL) {
            busy = q->resend_busy();
        } else if (do_cad) {
            busy = ops->radio_cad();
        }
        if (busy != 0u) {
            if ((best->flags & MC_TXQ_FLAG_BUSY_WAIT) == 0u) {
                best->flags |= MC_TXQ_FLAG_BUSY_WAIT;
                best->cad_busy_start = now_ms;
            }
            if ((now_ms - best->cad_busy_start) >= MC_TXQ_RESEND_BUSY_MAX_MS ||
                (i32)(now_ms - best->deadline_ms) >= 0) {
                /* No final CAD: it switches out of RX and can hide an echo. */
                mc_rptr_log_tx_skip(ops->log_write, "resend_drop", 0u);
                txq_release_item(q, best);
                return 0u;
            } else {
                u32 hcnt = best->pkt.path_len & MC_PATH_HASH_COUNT_MASK;
                u32 pos  = mc_umod32(hcnt, 3u);
                u32 backoff = (pos + 1u) * 120u; /* {120, 240, 360} ms per hop */
                best->send_at_ms = now_ms + backoff;
                mc_rptr_log_tx_skip(ops->log_write, "resend_busy", backoff);
                return 0u;
            }
        }
        best->flags = (u8)(best->flags & (u8)~MC_TXQ_FLAG_BUSY_WAIT);
        best->cad_busy_start = 0u;

        if (do_duty) {
            u32 wait_ms = ops->duty_allow(duty_st, now_ms, air, af_x1000);
            if (wait_ms != 0u) {
                if ((i32)(now_ms + wait_ms - best->deadline_ms) <= 0) {
                    best->send_at_ms = now_ms + wait_ms;
                    mc_rptr_log_tx_skip(ops->log_write, "duty", wait_ms);
                    return 0u;
                }
                mc_rptr_log_tx_skip(ops->log_write, "resend_duty", wait_ms);
                txq_release_item(q, best);
                return 0u;
            }
        }
    } else {
        u32 check_lbt = ((best->flags & MC_TXQ_FLAG_CHECK_CAD) != 0u &&
                         (s_txq_rx_busy_cb != NULL || do_cad ||
                          (g_cli_prefs.int_thresh != 0u && s_txq_rssi_cb != NULL))) ? 1u : 0u;

        /* 1. Pre-check duty cycle without deducting airtime when LBT/CAD will run (#27) */
        if (do_duty && check_lbt) {
            u32 wait_ms = ops->duty_allow(duty_st, now_ms, 0u, af_x1000);
            if (wait_ms != 0u) {
                if (is_fw || (i32)(now_ms + wait_ms - best->deadline_ms) <= 0) {
                    best->send_at_ms = now_ms + wait_ms;
                    mc_rptr_log_tx_skip(ops->log_write, "duty", wait_ms);
                    return 0u;
                }
                txq_drop_item(q, node, best, ops->log_write, "duty", wait_ms, 1u);
                return 0u;
            }
        }

        /* 2. Non-invasive is_receiving() + optional int_thresh + optional CAD.
         *    Defer randomly {120, 240, 360} ms up to 4000 ms, then force TX
         *    (matching meshcore-dev Dispatcher.cpp:289-304 & meshcore-rs mesh.rs:1087-1098). */
        if (check_lbt) {
            if (txq_channel_busy(now_ms, do_cad, ops->radio_cad) != 0u) {
                if ((best->flags & MC_TXQ_FLAG_BUSY_WAIT) == 0u) {
                    best->flags |= MC_TXQ_FLAG_BUSY_WAIT;
                    best->cad_busy_start = now_ms;
                }
                if ((u32)(now_ms - best->cad_busy_start) < MC_TXQ_BUSY_MAX_MS) {
                    u32 backoff = txq_busy_backoff_ms(now_ms ^ (u32)best->cad_retries ^ (u32)best->pkt.payload[0]);
                    best->cad_retries++;
                    best->send_at_ms = now_ms + backoff;
                    if ((i32)(best->send_at_ms - best->deadline_ms) > 0) {
                        best->deadline_ms = best->send_at_ms;
                    }
                    mc_rptr_log_tx_skip(ops->log_write, "cad_busy", backoff);
                    return 0u;
                }
                if (is_fw) {
                    txq_drop_item(q, node, best, ops->log_write, "fw_busy", 0u, 1u);
                    return 0u;
                }
                /* Reached 4 s busy timeout: record error flag and force TX. */
                mc_stats_note_err_event();
                best->flags = (u8)(best->flags & (u8)~MC_TXQ_FLAG_BUSY_WAIT);
                best->cad_busy_start = 0u;
            } else {
                best->flags = (u8)(best->flags & (u8)~MC_TXQ_FLAG_BUSY_WAIT);
                best->cad_busy_start = 0u;
            }
        }

        /* 3. Consume duty-cycle budget using active CLI/prefs af setting (#4, #27) */
        if (do_duty) {
            u32 wait_ms = ops->duty_allow(duty_st, now_ms, air, af_x1000);
            if (wait_ms != 0u) {
                if (is_fw || (i32)(now_ms + wait_ms - best->deadline_ms) <= 0) {
                    best->send_at_ms = now_ms + wait_ms;
                    mc_rptr_log_tx_skip(ops->log_write, "duty", wait_ms);
                    return 0u;
                }
                txq_drop_item(q, node, best, ops->log_write, "duty", wait_ms, 1u);
                return 0u;
            }
        }
    }

    /* 4. Transmit over radio and account TX / FWD only on TX_DONE (#10) */
    if (ops->led_set && (node->flags & NODE_FLAG_LED_OFF) == 0u) ops->led_set(1u);
    u32 rc = (use_cr != 0u) ? s_txq_tx_cr_cb(raw, len, best->cr)
                            : ops->radio_tx(raw, len);
    if (!use_cr && ops->radio_set_rx) ops->radio_set_rx();
    if (ops->led_set) ops->led_set(0u);

    if (rc == 0u) {
        if (is_fw) {
            txq_fw_result(node, &best->pkt, now_ms, 1u);
            if (best->pkt.fw_kind == ANON_REQ_TYPE_FW_GET && len >= 130u) {
                q->fw_get_at_ms = txq_tx_end(now_ms) + MC_FW_GET_COOLDOWN_MS;
                q->fw_cooling = 1u;
            }
        }
        u32 is_fwd = (!is_resend && (best->flags & MC_TXQ_FLAG_FWD) != 0u) ? 1u : 0u;
        node->tx_count++;
        if (is_fwd) {
            mc_stats_note_fwd_done(node);
        }
        mc_stats_note_tx_packet(&best->pkt, air);
        if (is_resend) {
            g_node_stats.resent_direct++;
            txq_fb_note_tx2(q, &best->pkt, best->sending_attempts);
        }
        mc_rptr_log_tx_ok(ops->log_write, &best->pkt, len, air, is_fwd);

        /* PR #2670: schedule echo-cancellable resend for DIRECT packets if allowed
         * and queue has enough free headroom (pool shedding). */
        u32 free_slots = (q->count <= MC_TXQ_CAP) ? (MC_TXQ_CAP - (u32)q->count) : 0u;
        if ((best->flags & MC_TXQ_FLAG_NO_RETRY) == 0u &&
            txq_pkt_is_direct(&best->pkt) &&
            free_slots >= MC_TXQ_SHED_FREE) {
            u8 max_a = txq_resend_attempts_allowed(q, &best->pkt);
            u32 has_next = txq_next_hop_key(&best->pkt, NULL, NULL);
            u32 final_ok = ((best->flags & MC_TXQ_FLAG_FINAL_HOP) != 0u &&
                            best->sending_attempts == 0u) ? 1u : 0u;
            if (best->sending_attempts < max_a && (has_next || final_ok)) {
                best->sending_attempts++;
                u32 win = mc_txq_resend_window_ms(air, best->sending_attempts);
                best->send_at_ms     = now_ms + win;
                best->deadline_ms    = best->send_at_ms + MC_TXQ_RESEND_BUSY_MAX_MS;
                best->cad_busy_start = 0u;
                best->cad_retries    = 0u;
                /* Clear FWD so resend never double-counts fwd_count or rolls back seen */
                best->flags = (u8)(best->flags & (u8)~(MC_TXQ_FLAG_FWD | MC_TXQ_FLAG_BUSY_WAIT));
                return 1u;
            }
        }

        txq_release_item(q, best);
        return 1u;
    }

    txq_drop_item(q, node, best, ops->log_write, "radio", rc, 0u);
    return 0u;
}

/* ============================================================================
 * Companion TX Executor (Issues #19 & #20)
 * Enforces duty-cycle allow check and CAD before invoking radio_tx, and
 * increments node->tx_count + TX radio stats strictly when radio_tx returns 0.
 * Internal result: 0 = TX OK, 1 = duty wait, 2 = encode/radio error, 3 = CAD wait.
 * ============================================================================ */
static u32 comp_tx_attempt(NodeState *node, const Packet *pkt, u32 now_ms, void *duty_st,
                           u32 af_x1000, const McTxOps *ops, u32 bypass_lbt, u32 fw, u32 *out_wait_ms) {
    if (out_wait_ms) *out_wait_ms = 0u;
    if (!node || !pkt || !ops || !ops->radio_tx) return 2u;

    /* CAD/duty cycle can defer a signed self-advert past a user's opt-out.
     * Drop it rather than editing signed bytes or suppressing forwarded contacts. */
    if (node->advert_loc_policy == ADVERT_LOC_NONE &&
        ((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK) == MC_PT_ADVERT &&
        pkt->payload_len > 100u && (pkt->payload[100] & MC_ADV_LATLON_MASK) &&
        memcmp(pkt->payload, node->pub_key, MC_PUB_KEY_SIZE) == 0) return 2u;

    u8 raw[MC_MAX_TRANS_UNIT];
    i32 n = mc_packet_encode(pkt, raw);
    if (n <= 0) {
        mc_stats_note_err_event();
        return 2u;
    }
    u32 len = (u32)n;
    u32 air = mc_radio_airtime_ms(&node->radio, len);

    mc_cli_prefs_ensure_init();
    u32 do_duty = (ops->duty_allow != NULL && duty_st != NULL) ? 1u : 0u;
    u32 do_cad  = (!bypass_lbt && ops->radio_cad != NULL && (fw || g_cli_prefs.cad_enabled != 0u)) ? 1u : 0u;
    u32 do_lbt  = (!bypass_lbt && (s_txq_rx_busy_cb != NULL || do_cad ||
                                   (g_cli_prefs.int_thresh != 0u && s_txq_rssi_cb != NULL))) ? 1u : 0u;

    /* 1. Pre-check duty cycle without consuming airtime when LBT/CAD will run (#27) */
    if (do_duty && do_lbt) {
        u32 wait_ms = ops->duty_allow(duty_st, now_ms, 0u, af_x1000);
        if (wait_ms != 0u) {
            if (out_wait_ms) *out_wait_ms = wait_ms;
            return 1u;
        }
    }

    /* 2. Non-invasive is_receiving() + optional int_thresh + optional CAD. */
    if (do_lbt && txq_channel_busy(now_ms, do_cad, ops->radio_cad) != 0u) {
        if (out_wait_ms) *out_wait_ms = txq_busy_backoff_ms(now_ms ^ (u32)pkt->payload[0]);
        return COMP_TX_WAIT_CAD;
    }

    /* 3. Consume airtime budget only once ready to transmit (#27) */
    if (do_duty) {
        u32 wait_ms = ops->duty_allow(duty_st, now_ms, air, af_x1000);
        if (wait_ms != 0u) {
            if (out_wait_ms) *out_wait_ms = wait_ms;
            return 1u;
        }
    }

    if (ops->led_set && (node->flags & NODE_FLAG_LED_OFF) == 0u) ops->led_set(1u);
    u32 rc = ops->radio_tx(raw, len);
    if (ops->radio_set_rx) ops->radio_set_rx();
    if (ops->led_set) ops->led_set(0u);

    if (rc == 0u) {
        node->tx_count++;
        mc_stats_note_tx_packet(pkt, air);
        return 0u;
    }

    mc_stats_note_err_event();
    return 2u;
}

u32 mc_comp_tx_exec(NodeState *node, const Packet *pkt, u32 now_ms, void *duty_st,
                    u32 af_x1000, const McTxOps *ops, u32 *out_wait_ms) {
    u32 st = comp_tx_attempt(node, pkt, now_ms, duty_st, af_x1000, ops, 0u, 0u, out_wait_ms);
    return st == COMP_TX_WAIT_CAD ? 1u : st;
}

/* ============================================================================
 * Companion TX FIFO Queue (Issues #26, #29 & #33)
 * Preserves deferred packets while accepting new commands, feeds active CLI
 * dutycycle/af setting (mc_rptr_get_af_x1000()) into mc_comp_tx_exec(), estimates
 * queued + duty-cycle wait time for RESP_CODE_SENT ACK timeout, and refreshes
 * ACK table sent_ms when the packet actually hits the air.
 * ============================================================================ */
static u32 comp_txq_pkt_wire_len(const Packet *pkt) {
    u8 route = pkt->header & MC_PH_ROUTE_MASK;
    u32 has_tc = (route == MC_ROUTE_TRANSPORT_FLOOD || route == MC_ROUTE_TRANSPORT_DIRECT) ? 4u : 0u;
    u32 hcnt = pkt->path_len & MC_PATH_HASH_COUNT_MASK;
    u32 hsz  = ((u32)(pkt->path_len >> 6) & 3u) + 1u;
    return 2u + has_tc + (hcnt * hsz) + (u32)pkt->payload_len;
}

void mc_comp_txq_init(McCompTxQueue *q) {
    if (!q) return;
    memset(q, 0, sizeof(*q));
}

void mc_comp_txq_bind_duty(McCompTxQueue *q, void *duty_st) {
    if (!q) return;
    q->duty_st = duty_st;
}

u32 mc_comp_txq_est_wait_ms(const McCompTxQueue *q, const NodeState *node, u32 now_ms) {
    if (!q || !node) return 0u;
    u32 sim_now = now_ms;
    u32 af_x1000 = mc_rptr_get_af_x1000();

    u32 (*duty_fn)(void *, u32, u32, u32) =
        (u32 (*)(void *, u32, u32, u32))mc_weak_ptr((void *)mc_dutycycle_allow_x1000);
    u32 sim_duty[4];
    u32 has_duty = (q->duty_st != NULL && duty_fn != NULL) ? 1u : 0u;
    if (has_duty) {
        memcpy(sim_duty, q->duty_st, sizeof(sim_duty));
    }

    mc_cli_prefs_ensure_init();
    u32 head_rem = 0u;
    u32 cad_congested = 0u;
    if (q->count > 0u) {
        if (q->duty_retries || q->cad_pending) {
            i32 rem = (i32)(q->retry_at_ms - sim_now);
            if (rem > 0) {
                head_rem = (u32)rem;
                sim_now += head_rem;
            }
        }
        if (q->cad_pending && g_cli_prefs.cad_enabled != 0u) {
            cad_congested = 1u;
            u32 elapsed = now_ms - q->cad_since_ms;
            u32 cad_rem = elapsed < MC_COMP_CAD_WINDOW_MS ? MC_COMP_CAD_WINDOW_MS - elapsed : 0u;
            if (cad_rem > head_rem) sim_now += cad_rem - head_rem;
        }
        for (u32 i = 0u; i < (u32)q->count; i++) {
            u32 s = (q->head + i) & (MC_COMP_TXQ_CAP - 1u);
            if (q->send_at_ms[s] != 0u && (i32)(q->send_at_ms[s] - sim_now) > 0) {
                continue;
            }
            const Packet *p = &q->items[s];
            u32 air = mc_radio_airtime_ms(&node->radio, comp_txq_pkt_wire_len(p));
            if (has_duty) {
                u32 dw = duty_fn(sim_duty, sim_now, 0u, af_x1000);
                if (dw > 0u) sim_now += dw;
                (void)duty_fn(sim_duty, sim_now, air, af_x1000);
            }
            if (i > 0u && cad_congested != 0u) {
                sim_now += MC_COMP_CAD_WINDOW_MS;
            }
            sim_now += air;
        }
    }

    if (has_duty) {
        u32 dw = duty_fn(sim_duty, sim_now, 0u, af_x1000);
        if (dw > 0u) sim_now += dw;
    }

    return sim_now - now_ms;
}

u32 mc_comp_txq_est_timeout_ms(const McCompTxQueue *q, const NodeState *node, const Packet *pkt) {
    if (!node || !pkt) return 0u;
    u32 base = mc_radio_est_timeout_ms(&node->radio, pkt);
    u32 qwait = q ? mc_comp_txq_est_wait_ms(q, node, node->uptime_ms) : 0u;
    if (qwait > 0xFFFFFFFFu - base) return 0xFFFFFFFFu;
    return base + qwait;
}

u32 mc_comp_txq_non_ack_full(const McCompTxQueue *q) {
    if (q->count >= MC_COMP_TXQ_CAP) return 1u;
    if (q->count < MC_COMP_TXQ_CAP - 1u) return 0u;
    for (u32 i = 0u; i < q->count; ++i)
        if (q->kind[(q->head + i) & (MC_COMP_TXQ_CAP - 1u)] == MC_COMP_TX_KIND_ACK) return 0u;
    return 1u;
}

u8 mc_comp_txq_status(const McCompTxQueue *q, u32 token) {
    if (!token) return MC_COMP_TX_UNKNOWN;
    for (u32 i = 0u; i < q->count; ++i)
        if (q->token[(q->head + i) & (MC_COMP_TXQ_CAP - 1u)] == token) return MC_COMP_TX_WAITING;
    for (u32 i = 0u; i < MC_COMP_TXQ_HISTORY; ++i)
        if (q->history_token[i] == token) return q->history_state[i];
    return MC_COMP_TX_UNKNOWN;
}

u32 mc_comp_txq_tracked_ack_pending(const McCompTxQueue *q, u32 ack) {
    if (!ack) return 0u;
    for (u32 i = 0u; i < q->count; ++i) {
        u32 slot = (q->head + i) & (MC_COMP_TXQ_CAP - 1u);
        if (q->token[slot] && q->ack_crc[slot] == ack) return 1u;
    }
    return 0u;
}

static u32 comp_txq_push_ex(McCompTxQueue *q, const Packet *pkt, u32 ack_crc, u32 send_at_ms,
                            u8 kind, u32 now_ms, u32 token) {
    if (!q || !pkt) return 0u;
    if (q->count >= MC_COMP_TXQ_CAP || (kind != MC_COMP_TX_KIND_ACK && mc_comp_txq_non_ack_full(q))) {
        mc_stats_note_err_event();
        return 0u;
    }
    q->items[q->tail] = *pkt;
    q->ack_crc[q->tail] = ack_crc;
    q->send_at_ms[q->tail] = send_at_ms;
    q->queued_at_ms[q->tail] = now_ms;
    q->kind[q->tail] = kind;
    q->token[q->tail] = token;
    q->tail = (u8)((q->tail + 1u) & (MC_COMP_TXQ_CAP - 1u));
    q->count++;
    return 1u;
}

/* Only the periodic producer marks its immediate packet, and only on an empty
 * FIFO. It therefore remains at head until consumed; user items behind it stay put. */
void mc_comp_txq_cancel_periodic(McCompTxQueue *q, u32 kinds) {
    if (!(q->periodic_head & kinds)) return;
    q->periodic_head = 0u;
    q->head = (u8)((q->head + 1u) & (MC_COMP_TXQ_CAP - 1u));
    q->count--;
    q->duty_retries = q->cad_pending = 0u;
}

u32 mc_comp_txq_push_fw(McCompTxQueue *q, const Packet *pkt, u32 now_ms) {
    return comp_txq_push_ex(q, pkt, 0u, 0u, MC_COMP_TX_KIND_FW, now_ms, 0u);
}

u32 mc_comp_txq_push(McCompTxQueue *q, const Packet *pkt) {
    return comp_txq_push_ex(q, pkt, 0u, 0u, MC_COMP_TX_KIND_NORMAL, 0u, 0u);
}

u32 mc_comp_txq_push_delayed(McCompTxQueue *q, const Packet *pkt, u32 now_ms, u32 delay_ms) {
    u32 at = delay_ms ? now_ms + delay_ms : 0u;
    if (delay_ms && !at) at = 1u; /* 0 means immediate */
    return comp_txq_push_ex(q, pkt, 0u, at, MC_COMP_TX_KIND_ACK, now_ms, 0u);
}

u32 mc_comp_txq_push_ack(McCompTxQueue *q, const Packet *pkt, u32 now_ms, u32 delay_ms, u8 multi_acks) {
    if (!q || !pkt) return 0u;
    u8 ptype = (u8)((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    u8 route = pkt->header & MC_PH_ROUTE_MASK;
    u32 d = delay_ms;
    u32 queued = 0u;

    if (multi_acks != 0u && ptype == MC_PT_ACK &&
        (route == MC_ROUTE_DIRECT || route == MC_ROUTE_TRANSPORT_DIRECT) &&
        pkt->payload_len >= 4u && (u32)pkt->payload_len + 1u <= MC_MAX_PACKET_PAYLOAD &&
        (u32)q->count + 2u <= MC_COMP_TXQ_CAP) {
        Packet a1;
        memset(&a1, 0, PKT_OFF_PATH);
        a1.header = (u8)((MC_PT_MULTIPART << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
        a1.path_len = pkt->path_len;
        u32 hcnt = a1.path_len & MC_PATH_HASH_COUNT_MASK;
        u32 hsz  = ((u32)(a1.path_len >> 6) & 3u) + 1u;
        u32 pbytes = (hsz <= 3u) ? (hcnt * hsz) : 0u;
        if (pbytes > 0u && pbytes <= MC_MAX_PATH_SIZE) {
            memcpy(a1.path, pkt->path, pbytes);
        }
        a1.payload[0] = (u8)((1u << 4) | MC_PT_ACK);
        memcpy(a1.payload + 1u, pkt->payload, pkt->payload_len);
        a1.payload_len = (u16)(pkt->payload_len + 1u);
        if (mc_comp_txq_push_delayed(q, &a1, now_ms, d) != 0u) {
            queued++;
        }
        d += 300u; /* Upstream BaseChatMesh::sendAckTo + PR #3573: 300 ms gap */
    }
    if (mc_comp_txq_push_delayed(q, pkt, now_ms, d) != 0u) {
        queued++;
    }
    /* PR #2569 / #1489: when multi_acks is enabled, send 3x staggered flood ACKs
     * (200ms / 800ms / 2000ms relative to RX, i.e. +0 / +600 / +1800ms from d)
     * whenever queue headroom permits. */
    if (multi_acks != 0u && ptype == MC_PT_ACK &&
        (route == MC_ROUTE_FLOOD || route == MC_ROUTE_TRANSPORT_FLOOD) &&
        pkt->payload_len >= 4u) {
        if ((u32)q->count + 2u <= MC_COMP_TXQ_CAP) {
            if (mc_comp_txq_push_delayed(q, pkt, now_ms, d + 600u) != 0u) queued++;
            if (mc_comp_txq_push_delayed(q, pkt, now_ms, d + 1800u) != 0u) queued++;
        } else if ((u32)q->count + 1u <= MC_COMP_TXQ_CAP) {
            if (mc_comp_txq_push_delayed(q, pkt, now_ms, d + 600u) != 0u) queued++;
        }
    }
    return queued;
}

u32 mc_comp_txq_capture_pending(McCompTxQueue *q, NodeState *node, const Packet *staged_pkt) {
    if (!q || !node || !staged_pkt) return 0u;
    if ((node->flags & NODE_FLAG_TX_PENDING) == 0u) return 0u;
    node->flags = (u16)(node->flags & (u16)~NODE_FLAG_TX_PENDING);
    u32 ack = q->staged_ack;
    u32 token = q->staged_token;
    u8 kind = q->staged_kind;
    q->staged_ack = 0u;
    q->staged_token = 0u;
    q->staged_kind = MC_COMP_TX_KIND_NORMAL;
    if (staged_pkt->fw_kind == ANON_REQ_TYPE_FW_QUERY &&
        staged_pkt->header == ((MC_PT_ANON_REQ << 2) | MC_ROUTE_DIRECT)) {
        u32 ok = mc_comp_txq_push_fw(q, staged_pkt, node->uptime_ms);
        if (!ok && mc_companion_ota_check_tx_result)
            mc_companion_ota_check_tx_result(node->uptime_ms, 0u);
        return ok;
    }
    return comp_txq_push_ex(q, staged_pkt, ack, 0u, kind, node->uptime_ms, token);
}

static void comp_txq_remove(McCompTxQueue *q, u32 rel, u8 outcome) {
    const u32 mask = MC_COMP_TXQ_CAP - 1u;
    u32 slot = (q->head + rel) & mask;
    if (q->token[slot]) {
        /* Do not leave an ACK match for a tracked frame never sent. */
        if (outcome != MC_COMP_TX_SENT && q->ack_crc[slot]) {
            u32 (*match_fn)(void *, u32, u32 *, u8 *) =
                (u32 (*)(void *, u32, u32 *, u8 *))mc_weak_ptr((void *)mc_ack_table_match_ex);
            if (match_fn) (void)match_fn(0, q->ack_crc[slot], 0, 0);
        }
        q->history_token[q->history_next] = q->token[slot];
        q->history_state[q->history_next] = outcome;
        q->history_next = (u8)((q->history_next + 1u) & (MC_COMP_TXQ_HISTORY - 1u));
    }
    if (!rel) {
        q->periodic_head = 0u;
        q->head = (u8)((q->head + 1u) & mask);
    } else {
        for (u32 i = rel; i + 1u < q->count; ++i) {
            u32 dst = (q->head + i) & mask;
            u32 src = (dst + 1u) & mask;
            q->items[dst]        = q->items[src];
            q->ack_crc[dst]      = q->ack_crc[src];
            q->send_at_ms[dst]   = q->send_at_ms[src];
            q->queued_at_ms[dst] = q->queued_at_ms[src];
            q->token[dst]        = q->token[src];
            q->kind[dst]         = q->kind[src];
        }
        q->tail = (u8)((q->tail - 1u) & mask);
    }
    q->count--;
}

u32 mc_comp_txq_poll(McCompTxQueue *q, NodeState *node, u32 now_ms, void *duty_st,
                     const McTxOps *ops, const Packet *staged_pkt) {
    if (!q || !node) return 0u;
    if (q->periodic_head) {
        u32 cancel = g_cli_prefs.comp_advert_rearm;
        if (node->flags & (NODE_FLAG_REBOOT | NODE_FLAG_POWEROFF))
            cancel = MC_COMP_ADV_LOCAL | MC_COMP_ADV_FLOOD;
        mc_comp_txq_cancel_periodic(q, cancel);
    }
    if (duty_st) q->duty_st = duty_st;
    if (staged_pkt) (void)mc_comp_txq_capture_pending(q, node, staged_pkt);
    if ((node->flags & NODE_FLAG_RADIO_DIRTY) != 0u) return 0u;
    if (!ops || !ops->radio_tx || !q->count) return 0u;

    const u32 mask = MC_COMP_TXQ_CAP - 1u;
    u32 first = MC_COMP_TXQ_CAP, ack_ready = MC_COMP_TXQ_CAP, fw = MC_COMP_TXQ_CAP;
    for (u32 i = 0u; i < q->count; ) {
        u32 slot = (q->head + i) & mask;
        u8 kind = q->kind[slot];
        if ((kind == MC_COMP_TX_KIND_TEXT &&
             (i32)(now_ms - q->queued_at_ms[slot]) >= (i32)MC_COMP_TXQ_TEXT_MS) ||
            (kind == MC_COMP_TX_KIND_ACK &&
             (i32)(now_ms - q->queued_at_ms[slot]) >= (i32)MC_COMP_TXQ_ACK_TTL_MS)) {
            if (kind == MC_COMP_TX_KIND_TEXT && first == MC_COMP_TXQ_CAP) {
                q->cad_pending = q->duty_retries = 0u;
            }
            comp_txq_remove(q, i, MC_COMP_TX_EXPIRED);
            mc_stats_note_err_event();
            continue;
        }
        if (kind == MC_COMP_TX_KIND_FW) {
            if (txq_fw_stale(&q->items[slot])) {
                comp_txq_remove(q, i, MC_COMP_TX_EXPIRED);
                continue;
            }
            if (!q->send_at_ms[slot] || (i32)(now_ms - q->send_at_ms[slot]) >= 0) fw = i;
        } else if (kind == MC_COMP_TX_KIND_ACK) {
            if (ack_ready == MC_COMP_TXQ_CAP &&
                (!q->send_at_ms[slot] || (i32)(now_ms - q->send_at_ms[slot]) >= 0)) ack_ready = i;
        } else if (first == MC_COMP_TXQ_CAP) {
            first = i;
        }
        ++i;
    }

    /* A ready ACK can pass the deferred data head, never another data frame. */
    u32 rel = ack_ready != MC_COMP_TXQ_CAP ? ack_ready : first;
    if (rel == MC_COMP_TXQ_CAP) rel = fw;
    if (rel == MC_COMP_TXQ_CAP) return 0u;
    u32 slot = (q->head + rel) & mask;
    u8 kind = q->kind[slot];
    if (kind != MC_COMP_TX_KIND_ACK && kind != MC_COMP_TX_KIND_FW && (q->duty_retries || q->cad_pending) &&
        (i32)(now_ms - q->retry_at_ms) < 0) return 0u;

    u32 wait_ms = 0u;
    u32 st = comp_tx_attempt(node, &q->items[slot], now_ms, duty_st, mc_rptr_get_af_x1000(), ops, 0u, kind == MC_COMP_TX_KIND_FW, &wait_ms);
    if ((kind == MC_COMP_TX_KIND_ACK || kind == MC_COMP_TX_KIND_FW) &&
        (st == COMP_TX_WAIT_CAD || st == 1u)) {
        u32 at = now_ms + wait_ms;
        q->send_at_ms[slot] = at ? at : 1u;
        return 0u;
    }
    if (st == COMP_TX_WAIT_CAD) {
        if (!q->cad_pending) {
            q->cad_pending = 1u;
            q->cad_since_ms = now_ms;
        }
        u32 busy_ms = now_ms - q->cad_since_ms;
        if (kind == MC_COMP_TX_KIND_TEXT) {
            /* After four seconds avoid spinning, but keep the accepted text. */
            if (busy_ms >= MC_COMP_CAD_WINDOW_MS) wait_ms = MC_COMP_TXQ_BUSY_BACKOFF_MS + (now_ms & 63u);
            q->retry_at_ms = now_ms + wait_ms;
            return 0u;
        }
        if (busy_ms < MC_COMP_CAD_WINDOW_MS) {
            q->retry_at_ms = now_ms + wait_ms;
            return 0u;
        }
        /* Reached 4 s LBT/CAD deadline for non-text: note error and force TX. */
        mc_stats_note_err_event();
        q->cad_pending = 0u;
        st = comp_tx_attempt(node, &q->items[slot], now_ms, duty_st, mc_rptr_get_af_x1000(), ops, 1u, 0u, &wait_ms);
    }
    if (st == 1u && (kind == MC_COMP_TX_KIND_TEXT || q->duty_retries < MC_COMP_DUTY_RETRIES)) {
        if (q->duty_retries < MC_COMP_DUTY_RETRIES) ++q->duty_retries;
        q->retry_at_ms = now_ms + wait_ms;
        return 0u;
    }

    if (st == 0u && q->ack_crc[slot]) {
        u32 (*touch_fn)(void *, u32, u32) =
            (u32 (*)(void *, u32, u32))mc_weak_ptr((void *)mc_ack_table_touch);
        if (touch_fn) (void)touch_fn(0, q->ack_crc[slot], now_ms);
    } else if (st == 1u) {
        mc_stats_note_err_event();
    }
    if (kind == MC_COMP_TX_KIND_FW) {
        if (!q->items[slot].fw_token && mc_companion_ota_check_tx_result)
            mc_companion_ota_check_tx_result(txq_tx_end(now_ms), st == 0u);
        else txq_fw_result(node, &q->items[slot], now_ms, st == 0u);
    }
    comp_txq_remove(q, rel, st == 0u ? MC_COMP_TX_SENT : MC_COMP_TX_FAILED);
    if (kind != MC_COMP_TX_KIND_ACK) q->duty_retries = q->cad_pending = 0u;
    return (st == 0u) ? 1u : 0u;
}

/* Apply a pending radio profile change (#05): keep NODE_FLAG_RADIO_DIRTY set
 * (keeping TX paused) until BOTH radio init AND return to RX succeed. */
u32 mc_radio_apply_pending(NodeState *node,
                           u32 (*init_fn)(const RadioParams *),
                           u32 (*rx_fn)(void)) {
    if (!node || (node->flags & NODE_FLAG_RADIO_DIRTY) == 0u) return 1u;
    if (!init_fn || init_fn(&node->radio) != 0u) {
        mc_stats_note_err_event();
        return 0u;
    }
    if (rx_fn && rx_fn() != 0u) {
        mc_stats_note_err_event();
        return 0u;
    }
    node->flags = (u16)(node->flags & (u16)~NODE_FLAG_RADIO_DIRTY);
    return 1u;
}
