/* ============================================================================
 * MeshCore Shared Freestanding C — Autonomous Mesh Firmware Puller (`fwpull`)
 * Shared by Companion & Repeater across ARM (nRF52840), RV32 (ESP32-C6), and
 * Xtensa (ESP32-S3). 100% wire-compatible with meshcore-rs fwpull.rs and
 * autoupdate.rs:
 *   - Local FlashFwStore streaming (zero LoRa airtime when Wi-Fi online)
 *   - LoRa direct 0-hop FW_QUERY (0x1C) -> FW_GET (0x1D) pull with adaptive
 *     RTT timeout, PendingTags[6], pause/resume, and multi-neighbor failover
 *   - Verifies Ed25519 root + optional owner key via REQ_TYPE_OTA_MANIFEST
 *     BEFORE downloading the delta patch
 *   - Calm UX: honest source selection, 20s Wi-Fi connect grace, deferred
 *     commit (1.5s TX grace so LoRa reply is sent first), `fw check` never
 *     auto-reboots, and clear boot trial / updated / rollback status.
 * ============================================================================ */
#include "mc_core.h"
#include "mc_board.h"
#include "mc_comp.h"
#include "mc_ota.h"

/* Optional weak UI/storage/Wi-Fi hooks (minimal QEMU suites may omit them) */
extern u32 g_ui_ota_state    __attribute__((weak));
extern u32 g_ui_ota_decision __attribute__((weak));
extern u32 g_ui_ota_done     __attribute__((weak));
extern u32 g_ui_ota_total    __attribute__((weak));
extern u8  g_ui_ota_ver[32]  __attribute__((weak));
extern u8  g_ui_ota_src[24]  __attribute__((weak));
extern void app_ui_mark_dirty(void) __attribute__((weak));
extern u32  mc_ui_ota_page_action(void) __attribute__((weak));
#if !defined(ROLE_REPEATER)
extern u8  g_ui_ota_chk      __attribute__((weak));
extern u8  g_comp_ts_dirty   __attribute__((weak));
extern u8  g_comp_ota_owners[128] __attribute__((weak));
extern u32 g_comp_contact_cnt __attribute__((weak));
extern CompContact g_comp_contacts[COMP_MAX_CONTACTS] __attribute__((weak));
#endif
#if MC_HAS_WIFI
extern u32 mc_wifi_rt_get_ip(void) __attribute__((weak));
extern u32 mc_wifi_rt_get_state(void) __attribute__((weak));
extern u32 mc_wifi_rt_fwfetch_progress(u32 *out_done, u32 *out_total) __attribute__((weak));
extern u32 mc_wifi_rt_is_connecting(void) __attribute__((weak));
#endif
extern u32 g_esp_booted_slot __attribute__((weak));
extern u32 hal_ble_is_connected(void) __attribute__((weak));

#define FWP_FIRST_CHECK_MS    (10u * 60000u)
#define FWP_CHECK_EVERY_MS    (12u * 3600000u)
#define FWP_RETRY_LATER_MS    3600000u
#define FWP_RESUME_RETRY_MS   (5u * 60000u)
#define FWP_WAIT_WIFI_MS      20000u
#define FWP_COMMIT_DELAY_MS   1500u
#define FWP_PROMPT_TIMEOUT_MS 60000u
#define FWP_MAX_RESUME_ROUNDS 24u
#define FWP_QUEUE_MARGIN_MS   5000u /* CAD backoff, peer dispatch and turnaround */
#define FWP_MAX_BASE_WAIT_MS  30000u
#define FWP_MAX_RETRY_WAIT_MS 60000u
#define FWP_QUERY_TRIES_RPTR  2u
#define FWP_QUERY_TRIES_COMP  4u
#define FWP_PIECE_TRIES       6u
#define FWP_GAP_COMP_MS       1200u
#define FWP_GAP_RPTR_MS       2500u
#define FWP_INSTALL_WAIT_MS   30000u
#define FWP_MAX_CANDS         4u
#define FWP_PENDING_MAX       6u
#define FWP_HEAD_CAP          1088u

enum {
    FWP_STEP_SLEEP        = 0,
    FWP_STEP_LOAD         = 1, /* streaming pieces from local FlashFwStore */
    FWP_STEP_QUERY        = 2, /* waiting for LoRa 0x1C FW_QUERY reply */
    FWP_STEP_GET          = 3, /* waiting for LoRa 0x1D FW_GET reply */
    FWP_STEP_READY        = 4, /* downloaded & verified, awaiting fw install */
    FWP_STEP_INSTALL      = 5, /* waiting for active neighbor serve to finish */
    FWP_STEP_WAIT_WIFI    = 6, /* waiting up to 20s for Wi-Fi STA to connect */
    FWP_STEP_COMMIT_DELAY = 7, /* 1.5s TX grace before synchronous commit + reboot */
};

enum {
    FWP_HAND_NONE   = 0,
    FWP_HAND_CHECK  = 1,
    FWP_HAND_UPDATE = 2,
};

typedef struct {
    u8   active;
    u8   started;
    u8   channel;
    u8   _pad;
    u32  file_len;
    u32  head_len;
    u32  patch_off;
    u8   head[FWP_HEAD_CAP];
    FwDeltaHeader hdr;
} FwLoader;

typedef struct {
    u8   inited;
    u8   is_repeater;
    u8   step;
    u8   by_hand;
    u8   fresh;
    u8   server_down;
    u8   tries;
    u8   resume_rounds;
    u8   cand_cnt;
    u8   cand_idx;
    u8   pending_len;
    u8   has_resume;
    u8   boot_outcome;
    u8   has_rollback;
    u8   status_touched;
    u8   wifi_fetching;
    u8   saw_none;
    u8   saw_too_large;
    u8   saw_unavail;
    u8   saw_bad_req;

    u32  at_ms;
    u32  wait_ms;
    u32  last_now_ms;
    u32  last_query_tx_ms;
    u32  tx_tag;
    u8   tx_token;
    u32  wait_wifi_end_ms;
    u32  prompt_until_ms;
    u32  nonce_ctr;
    u32  file_id;
    u32  file_len;
    u32  get_offset;
    u32  rel_counter;
    u32  owned_session;

    u32  res_file_id;
    u32  res_file_len;
    u32  res_counter;
    u32  res_offset;
    u32  res_session;

    u32  pending_tags[FWP_PENDING_MAX];
    u32  pending_sent[FWP_PENDING_MAX];

    u8   peer_pub[32];
    u8   peer_secret[32];
    u8   cands[FWP_MAX_CANDS][32];

    char peer_label[20];
    char last_wifi_err[32];
    char rel_ver[32];
    char status_line[96];

    FwLoader loader;
} FwPullState;

static FwPullState g_fwp;
static u32 s_skip_counter;

void mc_fwpull_skip_release(u32 counter) {
    s_skip_counter = counter;
}
#if MC_HAS_WIFI
static u8 s_prev_fwstore_online;
#endif

/* ============================================================================
 * Board / Transport Capability Helpers
 * ============================================================================ */
static u32 fwp_ota_req(void *ota_sess, u8 req, const u8 *in, u32 in_len, u8 *out, u32 cap) {
    g_ota_req_src = (u8)OTA_SRC_PULL;
    return mc_ota_handle_req(ota_sess, req, in, in_len, out, cap);
}

static u32 fwp_board_has_rollback(const NodeState *node) {
    const McBoardDesc *bd = mc_board_desc();
    if (bd && (!node || node->board_id == 0u || node->board_id == bd->board_id)) {
        return (bd->hw_caps & HW_CAP_OTA_ROLLBACK) ? 1u : 0u;
    }
    if (node && node->board_id >= BOARD_PROMICRO && node->board_id <= BOARD_MESHPOCKET) {
        return (node->board_id == BOARD_TECHO) ? 1u : 0u;
    }
    return 1u;
}

#if MC_HAS_WIFI
static u32 fwp_board_has_wifi(void) {
    const McBoardDesc *bd = mc_board_desc();
    if (bd) return (bd->hw_caps & HW_CAP_WIFI) ? 1u : 0u;
    return (u32)MC_HAS_WIFI;
}

static u32 fwp_wifi_is_up(void) {
    if (!fwp_board_has_wifi()) return 0u;
    if (mc_fwstore_is_ready()) {
        return mc_fwstore_is_online() ? 1u : 0u;
    }
    if (mc_fwstore_is_online()) return 1u;
    u32 (*get_ip)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_wifi_rt_get_ip);
    if (!get_ip || get_ip() == 0u) return 0u;
    u32 (*get_st)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_wifi_rt_get_state);
    if (get_st && get_st() != 6u /* WIFI_ST_CONNECTED */) return 0u;
    return 1u;
}

static u32 fwp_wifi_is_connecting(void) {
    if (!fwp_board_has_wifi()) return 0u;
    if (fwp_wifi_is_up()) return 0u;
    if (mc_fwstore_is_ready() && !mc_fwstore_is_online()) {
        u32 (*get_ip)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_wifi_rt_get_ip);
        u32 (*get_st)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_wifi_rt_get_state);
        if (get_ip && get_ip() != 0u && (!get_st || get_st() == 6u /* WIFI_ST_CONNECTED */)) {
            return 1u;
        }
    }
    u32 (*is_conn)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_wifi_rt_is_connecting);
    if (is_conn) return (is_conn() != 0u) ? 1u : 0u;
    if (g_rptr_wifi_en != 0u && g_rptr_wifi_ssid[0] != 0u) return 1u;
    return 0u;
}

static const char *fwp_server_str(void) {
    return (g_cli_prefs.fw_server[0] != '\0') ? g_cli_prefs.fw_server : "nw.ommesh.ru";
}
#endif

/* ============================================================================
 * Helpers: Status Formatting, PendingTags, Adaptive RTT & Own Query
 * ============================================================================ */
static void fwp_set_status(const char *s) {
    g_fwp.status_touched = 1u;
    u32 i = 0u;
    while (s && s[i] != '\0' && i < sizeof(g_fwp.status_line) - 1u) {
        g_fwp.status_line[i] = s[i];
        i++;
    }
    g_fwp.status_line[i] = '\0';
}

static void fwp_set_status_fmt2(const char *a, const char *b, const char *c) {
    g_fwp.status_touched = 1u;
    u32 pos = 0u;
    const u32 cap = sizeof(g_fwp.status_line) - 1u;
    if (a) mc_buf_puts((u8 *)g_fwp.status_line, cap, &pos, a);
    if (b) mc_buf_puts((u8 *)g_fwp.status_line, cap, &pos, b);
    if (c) mc_buf_puts((u8 *)g_fwp.status_line, cap, &pos, c);
    g_fwp.status_line[pos] = '\0';
}

#if MC_HAS_WIFI
static void fwp_set_wifi_error(const char *err) {
    const char *e = (err && err[0]) ? err : "unreachable";
    u32 i = 0u;
    while (e[i] != '\0' && i < sizeof(g_fwp.last_wifi_err) - 1u) {
        g_fwp.last_wifi_err[i] = e[i];
        i++;
    }
    g_fwp.last_wifi_err[i] = '\0';

    g_fwp.status_touched = 1u;
    u32 pos = 0u;
    const u32 cap = sizeof(g_fwp.status_line) - 1u;
    mc_buf_puts((u8 *)g_fwp.status_line, cap, &pos, "wifi error: ");
    mc_buf_puts((u8 *)g_fwp.status_line, cap, &pos, e);
    mc_buf_puts((u8 *)g_fwp.status_line, cap, &pos, " (");
    mc_buf_puts((u8 *)g_fwp.status_line, cap, &pos, fwp_server_str());
    mc_buf_putc((u8 *)g_fwp.status_line, cap, &pos, ')');
    g_fwp.status_line[pos] = '\0';
}
#endif

static void fwp_format_fallback_msg(char *out, u32 cap, const char *lora_pfx, const char *peer) {
    if (!out || cap == 0u) return;
    u32 pos = 0u;
    const u32 lim = cap - 1u;
#if MC_HAS_WIFI
    if (g_fwp.last_wifi_err[0] != '\0') {
        mc_buf_puts((u8 *)out, lim, &pos, "wifi error: ");
        mc_buf_puts((u8 *)out, lim, &pos, g_fwp.last_wifi_err);
        mc_buf_puts((u8 *)out, lim, &pos, "; ");
    }
#endif
    mc_buf_puts((u8 *)out, lim, &pos, lora_pfx);
    if (peer && peer[0] != '\0') {
        mc_buf_puts((u8 *)out, lim, &pos, " (");
        mc_buf_puts((u8 *)out, lim, &pos, peer);
        mc_buf_putc((u8 *)out, lim, &pos, ')');
    }
    out[pos] = '\0';
}

static void fwp_set_progress_status(const char *pfx, const char *via, const char *from,
                                    u32 done, u32 total) {
    g_fwp.status_touched = 1u;
    u32 pos = 0u;
    const u32 cap = sizeof(g_fwp.status_line) - 1u;
    mc_buf_puts((u8 *)g_fwp.status_line, cap, &pos, pfx);
    if (g_fwp.rel_ver[0]) {
        mc_buf_puts((u8 *)g_fwp.status_line, cap, &pos, g_fwp.rel_ver);
        mc_buf_putc((u8 *)g_fwp.status_line, cap, &pos, ' ');
    }
    if (via && via[0]) {
        mc_buf_puts((u8 *)g_fwp.status_line, cap, &pos, via);
        mc_buf_putc((u8 *)g_fwp.status_line, cap, &pos, ' ');
    }
    if (from && from[0]) {
        mc_buf_puts((u8 *)g_fwp.status_line, cap, &pos, "from ");
        mc_buf_puts((u8 *)g_fwp.status_line, cap, &pos, from);
        mc_buf_putc((u8 *)g_fwp.status_line, cap, &pos, ' ');
    }
    if (total > 0u) {
        u32 pct = mc_udiv32(done * 100u, total);
        if (pct > 100u) pct = 100u;
        mc_buf_put_u32((u8 *)g_fwp.status_line, cap, &pos, pct);
        mc_buf_putc((u8 *)g_fwp.status_line, cap, &pos, '%');
    }
    g_fwp.status_line[pos] = '\0';

    u32 *u_done  = (u32 *)mc_weak_ptr(&g_ui_ota_done);
    u32 *u_total = (u32 *)mc_weak_ptr(&g_ui_ota_total);
    if (u_done)  *u_done  = done;
    if (u_total) *u_total = total;
}

static void fwp_set_ready_status(void) {
    g_fwp.status_touched = 1u;
    u32 pos = 0u;
    const u32 cap = sizeof(g_fwp.status_line) - 1u;
    mc_buf_puts((u8 *)g_fwp.status_line, cap, &pos, "ready: ");
    mc_buf_puts((u8 *)g_fwp.status_line, cap, &pos, g_fwp.rel_ver[0] ? g_fwp.rel_ver : "update");
    mc_buf_puts((u8 *)g_fwp.status_line, cap, &pos, " - run 'fw install'");
    g_fwp.status_line[pos] = '\0';
}

static void fwp_set_ui_chk(u8 code) {
#if !defined(ROLE_REPEATER)
    u8 *p = (u8 *)mc_weak_ptr(&g_ui_ota_chk);
    u8 *d = (u8 *)mc_weak_ptr(&g_comp_ts_dirty);
    if (p) *p = code;
    if (d) *d = 1u;
#else
    (void)code;
#endif
}

static void fwp_format_peer_label(const u8 pub32[32], char out[20]) {
#if !defined(ROLE_REPEATER)
    const u32 *ccnt_p = (const u32 *)mc_weak_ptr(&g_comp_contact_cnt);
    const CompContact *carr = (const CompContact *)mc_weak_ptr(g_comp_contacts);
    if (ccnt_p && carr) {
        u32 ccnt = *ccnt_p;
        if (ccnt > COMP_MAX_CONTACTS) ccnt = COMP_MAX_CONTACTS;
        for (u32 i = 0u; i < ccnt; i++) {
            if (memcmp(carr[i].pub_key, pub32, 32u) == 0 && carr[i].name[0] != 0u) {
                u32 k = 0u;
                while (k < 15u && carr[i].name[k] != 0u) {
                    out[k] = (char)carr[i].name[k];
                    k++;
                }
                out[k] = '\0';
                return;
            }
        }
    }
#endif
    u32 pos = 0u;
    mc_buf_put_hex((u8 *)out, 19u, &pos, pub32, 4u);
    out[pos] = '\0';
}

static void fwp_tags_clear(void) {
    g_fwp.tx_token = 0u;
    g_fwp.pending_len = 0u;
}

static void fwp_tags_push(u32 tag, u32 now_ms) {
    if (g_fwp.pending_len < FWP_PENDING_MAX) {
        u32 n = g_fwp.pending_len++;
        g_fwp.pending_tags[n] = tag;
        g_fwp.pending_sent[n] = now_ms;
    } else {
        for (u32 i = 0u; i + 1u < FWP_PENDING_MAX; i++) {
            g_fwp.pending_tags[i] = g_fwp.pending_tags[i + 1u];
            g_fwp.pending_sent[i] = g_fwp.pending_sent[i + 1u];
        }
        g_fwp.pending_tags[FWP_PENDING_MAX - 1u] = tag;
        g_fwp.pending_sent[FWP_PENDING_MAX - 1u] = now_ms;
    }
}

static i32 fwp_tags_rtt(u32 tag, u32 now_ms) {
    for (u32 i = 0u; i < g_fwp.pending_len; i++) {
        if (g_fwp.pending_tags[i] == tag) {
            return (i32)(now_ms - g_fwp.pending_sent[i]);
        }
    }
    return -1;
}

static u32 fwp_adapt_wait_ms(u32 current, u32 rtt_ms) {
    u32 base = current;
    u32 target = rtt_ms + 4000u;
    if (target > FWP_MAX_BASE_WAIT_MS) target = FWP_MAX_BASE_WAIT_MS;
    if (target >= base) return target;
    u32 decayed = (base * 3u) >> 2;
    return (decayed > target) ? decayed : target;
}

/* Direct 0-hop, including header, addressing, MAC and AES block padding.
 * QUERY: 4-byte tag + up to 46 bytes. GET: tag + 5 + 156 bytes. */
u32 mc_fwpull_wait_ms(const void *radio, u32 req_len, u32 piece, u32 af_x1000) {
    const RadioParams *cfg = (const RadioParams *)radio;
    u32 req = mc_radio_airtime_ms(cfg, req_len);
    u32 rsp = mc_radio_airtime_ms(cfg, piece ? 182u : 70u);
    if (af_x1000 > 99000u) af_x1000 = 99000u;
    /* Allow the peer to recover one response worth of duty credit. */
    u32 rem;
    u32 whole = mc_udivmod32(rsp, 1000u, &rem);
    return FWP_QUEUE_MARGIN_MS + req + rsp + whole * af_x1000 +
           mc_udiv32(rem * af_x1000 + 999u, 1000u);
}

static u32 fwp_retry_wait_ms(const NodeState *node, const Packet *pkt) {
    u32 floor = mc_fwpull_wait_ms(&node->radio, pkt->payload_len + 2u,
                                  g_fwp.step == FWP_STEP_GET, g_cli_prefs.af_x1000);
    u32 w = g_fwp.wait_ms > floor ? g_fwp.wait_ms : floor;
    for (u32 i = 1u; i < g_fwp.tries && w < FWP_MAX_RETRY_WAIT_MS; i++) {
        w = (w * 3u) >> 1;
        if (w > FWP_MAX_RETRY_WAIT_MS) w = FWP_MAX_RETRY_WAIT_MS;
    }
    return w;
}

u32 mc_fwpull_tx_pending(const void *packet) {
    const Packet *pkt = (const Packet *)packet;
    return g_fwp.tx_token && pkt->fw_token == g_fwp.tx_token;
}

/* Enqueue failure, eviction and TX failure do not consume a radio attempt. */
void mc_fwpull_tx_result(const void *node, const void *packet, u32 now_ms, u32 sent) {
    if (!mc_fwpull_tx_pending(packet)) return;
    g_fwp.tx_token = 0u;
    if (!sent) {
        g_fwp.at_ms = now_ms + 500u;
        return;
    }
    fwp_tags_push(g_fwp.tx_tag, now_ms);
    g_fwp.tries++;
    if (g_fwp.step == FWP_STEP_QUERY) g_fwp.last_query_tx_ms = now_ms;
    g_fwp.at_ms = now_ms + fwp_retry_wait_ms((const NodeState *)node, (const Packet *)packet);
}

static u32 fwp_next_tag(const NodeState *node, u32 now_ms) {
    g_fwp.nonce_ctr++;
    u8 seed[40];
    mc_wr_le32(seed + 0u, g_fwp.nonce_ctr);
    mc_wr_le32(seed + 4u, now_ms);
    memcpy(seed + 8u, node->pub_key, 32u);
    u8 h[32];
    mc_sha256(seed, 40u, h);
    u32 tag = mc_rd_le32(h);
    return (tag != 0u) ? tag : 1u;
}

/* Probe own board/role/counter/running image & slot capacity via REQ_TYPE_OTA_INFO */
static u32 fwp_build_own_query(const NodeState *node, void *ota_sess, u32 for_lora, FwQuery *q,
                               u32 *out_roots_cnt, u32 *out_slot_cap) {
    if (!node || !ota_sess || !q) return 0u;
    u8 info[72];
    u32 ilen = fwp_ota_req(ota_sess, (u8)REQ_TYPE_OTA_INFO, NULL, 0u, info, sizeof(info));
    if (ilen < 26u || info[0] == 0u) return 0u;

    u32 slot_cap = mc_rd_le32(info + 1u);
    const u8 *tail = info + ilen - 20u;
    u32 run_len  = mc_rd_le32(tail + 0u);
    u8  board    = tail[12];
    u8  role     = tail[13];
    u32 counter  = mc_rd_le32(tail + 14u);
    u32 roots    = tail[18];
    u32 owners   = tail[19];

    if (out_roots_cnt) *out_roots_cnt = roots;
    if (out_slot_cap)  *out_slot_cap  = slot_cap;
    if (run_len == 0u) return 0u;

    memset(q, 0, sizeof(*q));
    q->board    = board;
    q->role     = role;
    /* The trial journal survives reboot. Tell both HTTP and LoRa peers
     * that a rolled-back counter is already known, before fetching a file. */
    q->counter  = counter > s_skip_counter ? counter : s_skip_counter;
    q->raw      = 1u;
    q->base_len = run_len;
    memcpy(q->base_sha8, tail + 4u, 8u);
    q->channel  = g_cli_prefs.fw_channel ? 1u : 0u;
    q->fresh    = g_fwp.fresh;

    if (owners > 0u) {
#if defined(ROLE_REPEATER)
        const u8 *own = (const u8 *)mc_weak_ptr(g_rptr_ota_owners);
#elif defined(ROLE_COMPANION)
        const u8 *own = (const u8 *)mc_weak_ptr(g_comp_ota_owners);
#else
        const u8 *own = g_fwp.is_repeater
                            ? (const u8 *)mc_weak_ptr(g_rptr_ota_owners)
                            : (const u8 *)mc_weak_ptr(g_comp_ota_owners);
#endif
        if (own) memcpy(q->owner8, own, 8u);
    }

    u32 max_file = slot_cap;
    if (for_lora && g_fwp.by_hand != FWP_HAND_UPDATE && max_file > FWSHARE_MAX_LORA_FILE) {
        max_file = FWSHARE_MAX_LORA_FILE;
    }
    /* On single-slot in-place boards (no rollback), delta staging holds both the
     * compressed patch and reconstructed raw image inside slot_cap:
     *   align4k(patch) + align4k(new_bin) <= slot_cap.
     * Cap by 2/3 of slot_cap AND by remaining staging room above the running image
     * (leaving 16 KiB shrink allowance in case the target build is smaller than base). */
    if (!fwp_board_has_rollback(node)) {
        u32 cap23 = mc_udiv32(slot_cap * 2u, 3u);
        if (max_file > cap23) max_file = cap23;
        if (run_len != 0u) {
            u32 arun = (run_len + 4095u) & ~4095u;
            u32 floor_img = (arun > 16384u) ? (arun - 16384u) : 0u;
            u32 room = (slot_cap > floor_img) ? (slot_cap - floor_img) : 0u;
            if (room != 0u && max_file > room) max_file = room;
        }
    }
    q->max_file = max_file;
    return 1u;
}

/* ============================================================================
 * Delta Loader (exact port of fwshare.rs::Loader)
 * ============================================================================ */
static void fwp_loader_reset(u32 file_len, u8 channel) {
    memset(&g_fwp.loader, 0, sizeof(g_fwp.loader));
    g_fwp.loader.active   = 1u;
    g_fwp.loader.channel  = channel;
    g_fwp.loader.file_len = file_len;
}

static u32 fwp_loader_want(u32 offset) {
    if (offset >= g_fwp.loader.file_len) return 0u;
    u32 rem = g_fwp.loader.file_len - offset;
    return (rem < FWSHARE_PIECE_LEN) ? rem : FWSHARE_PIECE_LEN;
}

/* Returns: >0 = next offset to fetch, 0 = download complete (ready for COMMIT), -1 = error */
static i32 fwp_loader_feed(void *ota_sess, u32 offset, const u8 *piece, u32 piece_len) {
    FwLoader *ld = &g_fwp.loader;
    u32 want = fwp_loader_want(offset);
    if (want == 0u || piece_len < want) {
        fwp_set_status("short piece");
        return -1;
    }

    u32 next = offset + want;
    if (!ld->started) {
        if (ld->head_len + want > sizeof(ld->head)) {
            fwp_set_status("header too large");
            return -1;
        }
        memcpy(ld->head + ld->head_len, piece, want);
        ld->head_len += want;

        i32 need = mc_fwshare_delta_header_size(ld->head, ld->head_len);
        if (need < 0) {
            fwp_set_status("not a delta file");
            return -1;
        }
        if (need == 0 || ld->head_len < (u32)need) {
            return (next < ld->file_len) ? (i32)next : -1;
        }

        if (!mc_fwshare_parse_delta_header(ld->head, ld->head_len, &ld->hdr)) {
            fwp_set_status("bad delta header");
            return -1;
        }
        const ReleaseManifest *m = &ld->hdr.manifest;
        if (s_skip_counter && m->counter <= s_skip_counter) {
            fwp_set_status("release rolled back");
            return -1;
        }
        u8 is_dev = (m->flags & 1u) ? 1u : 0u;
        if (is_dev && ld->channel == 0u) {
            fwp_set_status("dev release refused on stable");
            return -1;
        }

        /* 1. Feed envelope via REQ_TYPE_OTA_MANIFEST in 128B pieces */
        u32 env_len = ld->hdr.envelope_len;
        u8 req[140];
        u8 rsp[16];
        for (u32 off = 0u; off < env_len; off += 128u) {
            u32 plen = env_len - off;
            if (plen > 128u) plen = 128u;
            mc_wr_le16(req + 0u, (u16)off);
            mc_wr_le16(req + 2u, (u16)env_len);
            req[4] = (u8)plen;
            memcpy(req + 5u, ld->head + off, plen);
            u32 rlen = fwp_ota_req(ota_sess, (u8)REQ_TYPE_OTA_MANIFEST, req, 5u + plen, rsp, sizeof(rsp));
            if (rlen < 1u || rsp[0] != (u8)OTA_ERR_OK) {
                fwp_set_status(rlen >= 1u && rsp[0] == (u8)OTA_ERR_BUSY ? "another update is running"
                                                                        : "release refused (bad sig)");
                return -1;
            }
        }

        /* 2. Open OTA session via REQ_TYPE_OTA_BEGIN.
         * Supports both full signed .mcfw (flags=0x00, file_len == env_len + image_len)
         * and signed .mcfd delta (flags=0x03 ZLIB|DELTA, file_len > env_len + 36).
         * Autonomous pull is already authorized by fw.auto / user trigger, so bypass push-OTA prompt. */
        u32 *dec_p = (u32 *)mc_weak_ptr(&g_ui_ota_decision);
        if (dec_p) *dec_p = OTA_DECISION_LOCAL;
        u32 is_full_mcfw = (m->image_len > 64u && ld->file_len >= env_len && ld->file_len - env_len == m->image_len) ? 1u : 0u;
        u32 patch_off;
        u32 rlen;
        if (is_full_mcfw) {
            patch_off = env_len;
            mc_wr_le32(req + 0u, m->image_len);
            memcpy(req + 4u, m->image_sha256, 32u);
            mc_wr_le16(req + 36u, (u16)FWSHARE_PIECE_LEN);
            req[38] = 0x00u; /* raw uncompressed full image */
            rlen = fwp_ota_req(ota_sess, (u8)REQ_TYPE_OTA_BEGIN, req, 39u, rsp, sizeof(rsp));
        } else {
            patch_off = env_len + 36u;
            if (patch_off >= ld->file_len) {
                if (dec_p) *dec_p = OTA_DECISION_NONE;
                fwp_set_status("truncated delta");
                return -1;
            }
            u32 patch_len = ld->file_len - patch_off;
            mc_wr_le32(req + 0u, patch_len);
            memcpy(req + 4u, m->image_sha256, 32u);
            mc_wr_le16(req + 36u, (u16)FWSHARE_PIECE_LEN);
            req[38] = 0x03u; /* ZLIB | DELTA */
            mc_wr_le32(req + 39u, m->image_len);
            mc_wr_le32(req + 43u, ld->hdr.base_len);
            memcpy(req + 47u, ld->hdr.base_sha256, 32u);
            rlen = fwp_ota_req(ota_sess, (u8)REQ_TYPE_OTA_BEGIN, req, 79u, rsp, sizeof(rsp));
        }
        if (dec_p) *dec_p = OTA_DECISION_NONE;
        if (rlen < 1u || rsp[0] != (u8)OTA_ERR_OK) {
            fwp_set_status("ota begin refused");
            return -1;
        }

        g_fwp.owned_session = mc_ota_claim_owner(ota_sess);
        ld->patch_off = patch_off;
        ld->started   = 1u;
        next = patch_off;
    } else {
        if (offset < ld->patch_off) {
            fwp_set_status("piece out of order");
            return -1;
        }
        u32 idx = mc_udiv32(offset - ld->patch_off, FWSHARE_PIECE_LEN);
        u8 req[2u + FWSHARE_PIECE_LEN];
        u8 rsp[8];
        if (!mc_ota_owns_session(ota_sess, g_fwp.owned_session)) {
            fwp_set_status("session taken over");
            return -1;
        }
        mc_wr_le16(req, (u16)idx);
        memcpy(req + 2u, piece, want);
        fwp_ota_req(ota_sess, (u8)REQ_TYPE_OTA_DATA, req, 2u + want, rsp, sizeof(rsp));
        if (!mc_ota_has_chunk(ota_sess, g_fwp.owned_session, idx)) {
            fwp_set_status("flash write failed");
            return -1;
        }
    }

    if (next < ld->file_len) {
        return (i32)next;
    }

    /* Verify all chunks received via REQ_TYPE_OTA_STATUS */
    u8 sreq[2] = { 0u, 0u };
    u8 srsp[32];
    u32 slen = fwp_ota_req(ota_sess, (u8)REQ_TYPE_OTA_STATUS, sreq, 2u, srsp, sizeof(srsp));
    if (slen >= 5u && srsp[0] == (u8)OTA_ERR_OK &&
        mc_rd_le16(srsp + 1u) == mc_rd_le16(srsp + 3u)) {
        return 0;
    }
    fwp_set_status("missing pieces");
    return -1;
}

/* ============================================================================
 * Candidate Repeater Selection & LoRa ANON_REQ Packet Building
 * ============================================================================ */
static u32 fwp_collect_candidates_into(const NodeState *node, u8 out_cands[FWP_MAX_CANDS][32]) {
    u32 cand_cnt = 0u;
    if (!node) return 0u;

    const u8 *src_pfx = g_cli_prefs.fw_source;
    u32 src_len = g_cli_prefs.fw_source_len;

    i32 scores[FWP_MAX_CANDS];
    for (u32 i = 0u; i < FWP_MAX_CANDS; i++) scores[i] = -32768;

    /* 1. Direct 0-hop repeater neighbors in node->neighbors[] */
    u32 ncnt = node->neighbor_count;
    if (ncnt > NEIGHBOR_MAX) ncnt = NEIGHBOR_MAX;
    for (u32 i = 0u; i < ncnt; i++) {
        const Neighbor *nb = &node->neighbors[i];
        if (nb->hops != 0u) continue;
        if (src_len > 0u) {
            if (memcmp(nb->pub_key, src_pfx, src_len) != 0) continue;
        } else {
            if ((nb->flags & 0x0Fu) != MC_ADV_TYPE_REPEATER) continue;
        }
        i32 sc = (i32)nb->snr + 256;
        for (u32 pos = 0u; pos < FWP_MAX_CANDS; pos++) {
            if (pos < cand_cnt && memcmp(out_cands[pos], nb->pub_key, 32u) == 0) break;
            if (pos >= cand_cnt || sc > scores[pos]) {
                if (cand_cnt < FWP_MAX_CANDS) cand_cnt++;
                for (u32 k = cand_cnt - 1u; k > pos; k--) {
                    memcpy(out_cands[k], out_cands[k - 1u], 32u);
                    scores[k] = scores[k - 1u];
                }
                memcpy(out_cands[pos], nb->pub_key, 32u);
                scores[pos] = sc;
                break;
            }
        }
    }

#if !defined(ROLE_REPEATER)
    /* 2. On Companion, also check 0-hop repeater contacts */
    const u32 *ccnt_p = (const u32 *)mc_weak_ptr(&g_comp_contact_cnt);
    const CompContact *carr = (const CompContact *)mc_weak_ptr(g_comp_contacts);
    if (!g_fwp.is_repeater && node->role != MC_ADV_TYPE_REPEATER && ccnt_p && carr) {
        u32 ccnt = *ccnt_p;
        if (ccnt > COMP_MAX_CONTACTS) ccnt = COMP_MAX_CONTACTS;
        for (u32 i = 0u; i < ccnt; i++) {
            const CompContact *c = &carr[i];
            if (c->type != MC_ADV_TYPE_REPEATER) continue;
            if (src_len > 0u) {
                if (memcmp(c->pub_key, src_pfx, src_len) != 0) continue;
            } else if (c->out_path_len != 0u) {
                continue;
            }
            u32 dup = 0u;
            for (u32 j = 0u; j < cand_cnt; j++) {
                if (memcmp(out_cands[j], c->pub_key, 32u) == 0) { dup = 1u; break; }
            }
            if (dup) continue;
            if (cand_cnt < FWP_MAX_CANDS) {
                memcpy(out_cands[cand_cnt], c->pub_key, 32u);
                scores[cand_cnt] = 0;
                cand_cnt++;
            }
        }
    }
#endif
    return cand_cnt;
}

static void fwp_collect_candidates(const NodeState *node) {
    g_fwp.cand_cnt      = (u8)fwp_collect_candidates_into(node, g_fwp.cands);
    g_fwp.cand_idx      = 0u;
    g_fwp.saw_none      = 0u;
    g_fwp.saw_too_large = 0u;
    g_fwp.saw_unavail   = 0u;
    g_fwp.saw_bad_req   = 0u;
    g_fwp.peer_label[0] = '\0';
}

static u32 fwp_retry_resume(void *ota_sess, u32 now_ms);
static void fwp_abort_owned(void *ota_sess);

static void fwp_finish_query_none_or_large(void *ota_sess, u32 now_ms) {
    if (fwp_retry_resume(ota_sess, now_ms)) return;
    if (g_fwp.has_resume) fwp_abort_owned(ota_sess);
    g_fwp.step        = FWP_STEP_SLEEP;
    g_fwp.by_hand     = FWP_HAND_NONE;
    g_fwp.server_down = 0u;
    g_fwp.last_wifi_err[0] = '\0';
    g_fwp.at_ms       = now_ms + FWP_CHECK_EVERY_MS;
    if (g_fwp.saw_too_large) {
        if (g_fwp.rel_ver[0]) {
            fwp_set_status_fmt2(g_fwp.rel_ver, " too large for lora (use usb/ble)", NULL);
        } else {
            fwp_set_status("too large for lora (use usb/ble)");
        }
        fwp_set_ui_chk(OTA_CHK_TOO_LARGE);
    } else {
        fwp_set_status("up to date (via lora)");
        fwp_set_ui_chk(OTA_CHK_UP_TO_DATE);
    }
}

static u32 fwp_select_next_candidate(const NodeState *node) {
    while (g_fwp.cand_idx < g_fwp.cand_cnt) {
        const u8 *pub = g_fwp.cands[g_fwp.cand_idx++];
        if (mc_ed25519_key_exchange(node->prv_key, pub, g_fwp.peer_secret)) {
            memcpy(g_fwp.peer_pub, pub, 32u);
            fwp_format_peer_label(pub, g_fwp.peer_label);
            u8 *usrc = (u8 *)mc_weak_ptr(g_ui_ota_src);
            if (usrc) {
                u32 k = 0u;
                while (k < 19u && g_fwp.peer_label[k] != '\0') {
                    usrc[k] = (u8)g_fwp.peer_label[k];
                    k++;
                }
                usrc[k] = 0u;
            }
            return 1u;
        }
    }
    return 0u;
}

static u32 fwp_build_anon_pkt(const NodeState *node, u32 now_ms, u8 kind,
                              const u8 *body, u32 body_len, Packet *out_pkt) {
    if (!out_pkt || body_len > 100u) return 0u;
    u32 tag = fwp_next_tag(node, now_ms);
    u8 plain[120];
    mc_wr_le32(plain + 0u, tag);
    plain[4] = kind;
    plain[5] = 0u; /* reply_path_len = 0 (direct 0-hop) */
    if (body_len > 0u) memcpy(plain + 6u, body, body_len);

    memset(out_pkt, 0, PKT_OFF_PATH);
    out_pkt->header = (u8)((MC_PT_ANON_REQ << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
    out_pkt->path_len = 0u;
    out_pkt->payload[0] = g_fwp.peer_pub[0];
    memcpy(out_pkt->payload + 1u, node->pub_key, 32u);
    u32 elen = mc_encrypt_then_mac(g_fwp.peer_secret, out_pkt->payload + 33u, plain, 6u + body_len);
    if (elen == 0u) return 0u;
    out_pkt->payload_len = (u16)(33u + elen);

    static u8 token;
    if (++token == 0u) ++token;
    out_pkt->fw_kind = kind;
    out_pkt->fw_token = g_fwp.tx_token = token;
    g_fwp.tx_tag = tag;
    return 1u;
}

/* ============================================================================
 * Session Control: Pause / Reset / Finish / Deferred Commit
 * ============================================================================ */
static void fwp_abort_owned(void *ota_sess) {
    if (ota_sess && g_fwp.owned_session != 0u && mc_ota_owns_session(ota_sess, g_fwp.owned_session)) {
        u8 rsp[8];
        fwp_ota_req(ota_sess, (u8)REQ_TYPE_OTA_ABORT, NULL, 0u, rsp, sizeof(rsp));
    }
    g_fwp.owned_session = 0u;
    g_fwp.has_resume    = 0u;
    g_fwp.wifi_fetching = 0u;
}

static void fwp_record_resume(void *ota_sess, u32 offset) {
    if (g_fwp.loader.started && g_fwp.owned_session != 0u &&
        mc_ota_owns_session(ota_sess, g_fwp.owned_session)) {
        g_fwp.has_resume   = 1u;
        g_fwp.res_file_id  = g_fwp.file_id;
        g_fwp.res_file_len = g_fwp.file_len;
        g_fwp.res_counter  = g_fwp.rel_counter;
        g_fwp.res_offset   = offset;
        g_fwp.res_session  = g_fwp.owned_session;
    }
}

static u32 fwp_prepare_loader(void *ota_sess, u32 id, u32 len, u32 counter, u8 channel) {
    if (g_fwp.has_resume &&
        g_fwp.res_file_id == id &&
        g_fwp.res_file_len == len &&
        g_fwp.res_counter == counter &&
        mc_ota_owns_session(ota_sess, g_fwp.res_session)) {
        return g_fwp.res_offset;
    }
    fwp_abort_owned(ota_sess);
    fwp_loader_reset(len, channel);
    return 0u;
}

static void fwp_ui_mark_dirty(void) {
#if !defined(ROLE_REPEATER)
    u8 *d = (u8 *)mc_weak_ptr(&g_comp_ts_dirty);
    if (d) *d = 1u;
#endif
    void (*dirty_fn)(void) = (void (*)(void))mc_weak_ptr((void *)app_ui_mark_dirty);
    if (dirty_fn) dirty_fn();
}

static void fwp_clear_ui_overlay(void) {
    u32 *st_p    = (u32 *)mc_weak_ptr(&g_ui_ota_state);
    u32 *dec_p   = (u32 *)mc_weak_ptr(&g_ui_ota_decision);
    u32 *u_done  = (u32 *)mc_weak_ptr(&g_ui_ota_done);
    u32 *u_total = (u32 *)mc_weak_ptr(&g_ui_ota_total);
    if (st_p)    *st_p    = OTA_UI_IDLE;
    if (dec_p)   *dec_p   = OTA_DECISION_NONE;
    if (u_done)  *u_done  = 0u;
    if (u_total) *u_total = 0u;
    fwp_ui_mark_dirty();
}

static void fwp_show_ready_prompt(u32 now_ms) {
    u32 *st_p    = (u32 *)mc_weak_ptr(&g_ui_ota_state);
    u32 *dec_p   = (u32 *)mc_weak_ptr(&g_ui_ota_decision);
    u32 *u_done  = (u32 *)mc_weak_ptr(&g_ui_ota_done);
    u32 *u_total = (u32 *)mc_weak_ptr(&g_ui_ota_total);
    u8  *u_ver   = (u8  *)mc_weak_ptr(g_ui_ota_ver);
    if (u_ver && g_fwp.rel_ver[0] != '\0') {
        memcpy(u_ver, g_fwp.rel_ver, sizeof(g_fwp.rel_ver));
    }
    if (u_total) *u_total = g_fwp.file_len;
    if (u_done)  *u_done  = g_fwp.file_len;
    if (dec_p)   *dec_p   = OTA_DECISION_NONE;
    if (st_p)    *st_p    = OTA_UI_PROMPT;
    g_fwp.prompt_until_ms = now_ms + FWP_PROMPT_TIMEOUT_MS;
    fwp_set_ui_chk(OTA_CHK_AVAILABLE);
    fwp_ui_mark_dirty();
}

static u32 fwp_retry_resume(void *ota_sess, u32 now_ms) {
    if (g_fwp.resume_rounds >= FWP_MAX_RESUME_ROUNDS || !g_fwp.has_resume ||
        !mc_ota_owns_session(ota_sess, g_fwp.res_session)) return 0u;
    g_fwp.resume_rounds++;
    g_fwp.step = FWP_STEP_SLEEP;
    g_fwp.at_ms = now_ms + FWP_RESUME_RETRY_MS;
    fwp_set_progress_status("paused ", "(retry 5m)", NULL, g_fwp.res_offset, g_fwp.res_file_len);
    /* Release the modal overlay while rediscovering a source. */
    fwp_clear_ui_overlay();
    fwp_set_ui_chk(OTA_CHK_NO_REPLY);
    fwp_tags_clear();
    return 1u;
}

static void fwp_pause(void *ota_sess, u32 now_ms, const char *why) {
    if (g_fwp.step == FWP_STEP_GET) fwp_record_resume(ota_sess, g_fwp.get_offset);
    if (fwp_retry_resume(ota_sess, now_ms)) return;

    fwp_abort_owned(ota_sess);
    g_fwp.step    = FWP_STEP_SLEEP;
    g_fwp.by_hand = FWP_HAND_NONE;
    g_fwp.at_ms   = now_ms + FWP_RETRY_LATER_MS;
    fwp_set_status(why ? why : "retry later");
    fwp_tags_clear();
}

static u32 fwp_do_commit(NodeState *node, void *ota_sess, u32 now_ms) {
    if (!ota_sess || g_fwp.owned_session == 0u ||
        !mc_ota_owns_session(ota_sess, g_fwp.owned_session)) {
        fwp_set_status("session taken over");
        g_fwp.step    = FWP_STEP_SLEEP;
        g_fwp.by_hand = FWP_HAND_NONE;
        g_fwp.at_ms   = now_ms + FWP_RETRY_LATER_MS;
        return 0u;
    }
    u8 allow_nrb = !fwp_board_has_rollback(node) ? 1u : 0u;
    u8 rsp[8];
    u32 rlen = fwp_ota_req(ota_sess, (u8)REQ_TYPE_OTA_COMMIT, &allow_nrb, 1u, rsp, sizeof(rsp));
    if (rlen >= 1u && rsp[0] == (u8)OTA_ERR_OK) {
        g_fwp.owned_session = 0u;
        g_fwp.has_resume    = 0u;
        g_fwp.by_hand       = FWP_HAND_NONE;
        g_fwp.step          = FWP_STEP_SLEEP;
        g_fwp.at_ms         = now_ms + FWP_CHECK_EVERY_MS;
        if (node) node->flags |= (u16)NODE_FLAG_REBOOT;
        fwp_set_status_fmt2("installing ", g_fwp.rel_ver[0] ? g_fwp.rel_ver : "update", ", rebooting");
        return 1u;
    }
    fwp_abort_owned(ota_sess);
    g_fwp.step    = FWP_STEP_SLEEP;
    g_fwp.by_hand = FWP_HAND_NONE;
    g_fwp.at_ms   = now_ms + FWP_RETRY_LATER_MS;
    fwp_set_status("commit failed");
    return 0u;
}

static void fwp_schedule_commit(u32 now_ms) {
    g_fwp.step            = FWP_STEP_COMMIT_DELAY;
    g_fwp.at_ms           = now_ms + FWP_COMMIT_DELAY_MS;
    g_fwp.prompt_until_ms = 0u;
    fwp_set_status_fmt2("installing ", g_fwp.rel_ver[0] ? g_fwp.rel_ver : "update", ", rebooting");
    u32 *st_p    = (u32 *)mc_weak_ptr(&g_ui_ota_state);
    u32 *dec_p   = (u32 *)mc_weak_ptr(&g_ui_ota_decision);
    u32 *u_done  = (u32 *)mc_weak_ptr(&g_ui_ota_done);
    u32 *u_total = (u32 *)mc_weak_ptr(&g_ui_ota_total);
    if (u_total && g_fwp.file_len != 0u) *u_total = g_fwp.file_len;
    if (u_done  && g_fwp.file_len != 0u) *u_done  = g_fwp.file_len;
    if (dec_p) *dec_p = OTA_DECISION_NONE;
    if (st_p)  *st_p  = OTA_UI_VERIFYING;
    fwp_ui_mark_dirty();
}

static u32 fwp_install_pending(void) {
    return g_fwp.step == FWP_STEP_INSTALL || g_fwp.step == FWP_STEP_COMMIT_DELAY;
}

static void fwp_disarm_auto_install(void) {
    g_fwp.step = FWP_STEP_READY;
    g_fwp.prompt_until_ms = 0u;
    fwp_clear_ui_overlay();
    fwp_set_ready_status();
    fwp_set_ui_chk(OTA_CHK_AVAILABLE);
}

static void fwp_start_install(u32 now_ms) {
#if MC_HAS_WIFI
    u32 now_sec = mc_udiv32(now_ms, 1000u);
    if (g_fwp.is_repeater && mc_fwstore_any_active_transfer(now_sec)) {
        g_fwp.step            = FWP_STEP_INSTALL;
        g_fwp.at_ms           = now_ms + FWP_INSTALL_WAIT_MS;
        g_fwp.prompt_until_ms = 0u;
        fwp_set_status_fmt2("ready: ", g_fwp.rel_ver[0] ? g_fwp.rel_ver : "update", " (waiting for peer)");
        fwp_clear_ui_overlay();
        return;
    }
#endif
    fwp_schedule_commit(now_ms);
}

static void fwp_on_download_done(NodeState *node, void *ota_sess, u32 now_ms) {
    (void)node;
    (void)ota_sess;
    g_fwp.has_resume    = 0u;
    g_fwp.wifi_fetching = 0u;
    fwp_tags_clear();

    /* Sync UI progress to 100% of full .mcfd length (OTA_DATA reports patch_len without header). */
    u32 *u_done  = (u32 *)mc_weak_ptr(&g_ui_ota_done);
    u32 *u_total = (u32 *)mc_weak_ptr(&g_ui_ota_total);
    if (u_total) *u_total = g_fwp.file_len;
    if (u_done)  *u_done  = g_fwp.file_len;

    /* Crucial UX rule: manual `fw check` (FWP_HAND_CHECK) NEVER auto-reboots,
     * even if `fw.auto == install`. Only `fw update` or background auto-install does. */
    u32 want_install = (g_fwp.by_hand == FWP_HAND_UPDATE ||
                        (g_fwp.by_hand == FWP_HAND_NONE && g_cli_prefs.fw_mode == 2u)) ? 1u : 0u;
    if (want_install) {
        fwp_start_install(now_ms);
    } else {
        g_fwp.step    = FWP_STEP_READY;
        g_fwp.by_hand = FWP_HAND_NONE;
        fwp_set_ready_status();
        fwp_show_ready_prompt(now_ms);
    }
}

static void fwp_put_install_ok_msg(const NodeState *node, u8 *resp, u32 cap, u32 *pos) {
    u32 rb = fwp_board_has_rollback(node);
    mc_buf_puts(resp, cap, pos, "OK - installing ");
    mc_buf_puts(resp, cap, pos, g_fwp.rel_ver[0] ? g_fwp.rel_ver : "update");
    mc_buf_puts(resp, cap, pos, rb ? ", rebooting in 2s (~20s offline, rollback ok)"
                                   : ", rebooting in 2s (~40s offline, no rollback)");
}

/* ============================================================================
 * Public API
 * ============================================================================ */
void mc_fwpull_init(u32 now_ms, u8 is_repeater) {
    u8 prev_boot = g_fwp.boot_outcome;
    u8 prev_rb   = g_fwp.has_rollback;
    memset(&g_fwp, 0, sizeof(g_fwp));
#if MC_HAS_WIFI
    s_prev_fwstore_online = 0u;
#endif
    g_fwp.inited       = 1u;
    g_fwp.is_repeater  = is_repeater ? 1u : 0u;
    g_fwp.step         = FWP_STEP_SLEEP;
    g_fwp.at_ms        = now_ms + FWP_FIRST_CHECK_MS;
    g_fwp.last_now_ms  = now_ms;
    g_fwp.boot_outcome = prev_boot;
    g_fwp.has_rollback = prev_rb;
    g_fwp.status_line[0] = 'i'; g_fwp.status_line[1] = 'd';
    g_fwp.status_line[2] = 'l'; g_fwp.status_line[3] = 'e';
    g_fwp.status_line[4] = '\0';
}

void mc_fwpull_set_boot_outcome(u8 outcome, u8 has_rollback) {
    g_fwp.boot_outcome = outcome;
    g_fwp.has_rollback = has_rollback ? 1u : 0u;
}

u32 mc_fwpull_trigger(void *node_p, void *ota_sess, u32 now_ms, u32 install_after) {
    NodeState *node = (NodeState *)node_p;
    if (!g_fwp.inited) mc_fwpull_init(now_ms, (node && node->role == MC_ADV_TYPE_REPEATER) ? 1u : 0u);
    g_fwp.last_now_ms = now_ms;

    u32 roots = 0u, slot_cap = 0u;
    FwQuery q;
    if (!fwp_build_own_query(node, ota_sess, 0u, &q, &roots, &slot_cap) || roots == 0u) {
        fwp_set_ui_chk(OTA_CHK_NO_ROOT);
        fwp_set_status("disabled: no root key (set fw.root)");
        return 0u;
    }

    if (!install_after && fwp_install_pending() && g_fwp.by_hand == FWP_HAND_NONE) {
        fwp_disarm_auto_install();
    }
    if (g_fwp.step == FWP_STEP_READY || fwp_install_pending()) {
        if (install_after) {
            g_fwp.by_hand = FWP_HAND_UPDATE;
            if (g_fwp.step != FWP_STEP_COMMIT_DELAY) fwp_start_install(now_ms);
        } else if (g_fwp.step == FWP_STEP_READY) {
            fwp_show_ready_prompt(now_ms);
        }
        return 1u;
    }
    if (g_fwp.step != FWP_STEP_SLEEP) {
        if (install_after) g_fwp.by_hand = FWP_HAND_UPDATE;
        else if (g_fwp.by_hand == FWP_HAND_NONE) g_fwp.by_hand = FWP_HAND_CHECK;
        /* Allow manual button/CLI re-check during FETCHING/retry wait without waiting a full minute
         * (2s anti-spam guard so rapid presses don't flood LoRa). */
        if (g_fwp.step == FWP_STEP_QUERY && (u32)(now_ms - g_fwp.last_query_tx_ms) >= 2000u) {
            g_fwp.at_ms = now_ms;
            g_fwp.tries = 0u;
            g_fwp.fresh = 1u;
            fwp_set_ui_chk(OTA_CHK_CHECKING);
        }
        return 1u;
    }

    if (install_after || g_fwp.by_hand != FWP_HAND_UPDATE)
        g_fwp.by_hand = install_after ? FWP_HAND_UPDATE : FWP_HAND_CHECK;
    g_fwp.resume_rounds    = 0u;
    g_fwp.fresh            = 1u;
    g_fwp.server_down      = 0u;
    g_fwp.wifi_fetching    = 0u;
    g_fwp.last_wifi_err[0] = '\0';

#if MC_HAS_WIFI
    if (mc_fwstore_is_ready()) {
        mc_fwstore_refresh(&q, mc_udiv32(now_ms, 1000u));
    }

    /* If Wi-Fi is configured and still connecting, give it a 20s grace window */
    if (g_cli_prefs.fw_source_len == 0u && fwp_wifi_is_connecting()) {
        g_fwp.step             = FWP_STEP_WAIT_WIFI;
        g_fwp.at_ms            = now_ms + 500u;
        g_fwp.wait_wifi_end_ms = now_ms + FWP_WAIT_WIFI_MS;
        fwp_set_status("waiting for wifi");
        fwp_set_ui_chk(OTA_CHK_CHECKING);
        return 1u;
    }

    g_fwp.at_ms = now_ms;
    if (g_cli_prefs.fw_source_len == 0u && fwp_wifi_is_up()) {
        fwp_set_status_fmt2("checking wifi (", fwp_server_str(), ")");
    } else {
        fwp_set_status("checking");
    }
#else
    g_fwp.at_ms = now_ms;
    fwp_set_status("checking");
#endif
    fwp_set_ui_chk(OTA_CHK_CHECKING);
    return 1u;
}

/* Unified Companion OTA page hold handler (#88):
 * Uses mc_ui_ota_page_action() so the executed action ALWAYS matches the drawn pill:
 * - 1 (CHECK): triggers check-only (install_after=0, never auto-reboots)
 * - 2 (INSTALL): if OTA_UI_READY returns 2 (caller triggers ready reboot/apply);
 *                otherwise triggers install of the ready FwPull image (install_after=1)
 * - 0 (DISABLED): no-op (returns 0). */
u32 mc_fwpull_ui_ota_press(void *node_p, void *ota_sess, u32 now_ms) {
    const u32 *os_p = (const u32 *)mc_weak_ptr((void *)&g_ui_ota_state);
    u8 os = os_p ? (u8)(*os_p) : (u8)OTA_UI_IDLE;
    u32 (*act_fn)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_ui_ota_page_action);
    u32 act = act_fn ? act_fn()
            : (os == (u8)OTA_UI_READY) ? 2u
            : (os != (u8)OTA_UI_IDLE)  ? 0u
            : mc_fwpull_is_ready()     ? 2u : 1u;
    if (act == 0u) return 0u;
    if (act == 2u) {
        if (os == (u8)OTA_UI_READY) return 2u;
        return mc_fwpull_trigger(node_p, ota_sess, now_ms, 1u) ? 1u : 0u;
    }
    return mc_fwpull_trigger(node_p, ota_sess, now_ms, 0u) ? 1u : 0u;
}

/* Honest CLI entry point for `fw check` (install_after=0) & `fw update` (install_after=1) */
u32 mc_fwpull_cli_start(void *node_p, void *ota_sess, u32 is_comp, u32 install_after,
                        u8 *resp, u32 cap) {
    NodeState *node = (NodeState *)node_p;
    u32 pos = 0u;
    u32 now_ms = node ? node->uptime_ms : 0u;
    if (!g_fwp.inited) mc_fwpull_init(now_ms, is_comp ? 0u : 1u);
    g_fwp.last_now_ms = now_ms;

    if (g_cli_prefs.fw_root_cnt == 0u) {
        mc_buf_puts(resp, cap, &pos, "Error: no root key pinned (run 'set fw.root <64-hex>' on serial)");
        return pos;
    }

    if (!install_after && fwp_install_pending() && g_fwp.by_hand == FWP_HAND_NONE) {
        fwp_disarm_auto_install();
    }
    if (fwp_install_pending() && g_fwp.by_hand == FWP_HAND_UPDATE) {
        mc_buf_puts(resp, cap, &pos, "OK - explicit install pending; poll 'fw' (or run 'fw cancel')");
        return pos;
    }

    /* Already ready in buffer */
    if (g_fwp.step == FWP_STEP_READY || g_fwp.step == FWP_STEP_INSTALL) {
        if (install_after) {
            g_fwp.by_hand = FWP_HAND_UPDATE;
#if MC_HAS_WIFI
            u32 now_sec = mc_udiv32(now_ms, 1000u);
            if (g_fwp.is_repeater && mc_fwstore_any_active_transfer(now_sec)) {
                g_fwp.step  = FWP_STEP_INSTALL;
                g_fwp.at_ms = now_ms + FWP_INSTALL_WAIT_MS;
                mc_buf_puts(resp, cap, &pos, "OK - ");
                mc_buf_puts(resp, cap, &pos, g_fwp.rel_ver[0] ? g_fwp.rel_ver : "update");
                mc_buf_puts(resp, cap, &pos, " queued, will install after peer finishes; poll 'fw'");
            } else
#endif
            {
                fwp_schedule_commit(now_ms);
                fwp_put_install_ok_msg(node, resp, cap, &pos);
            }
        } else {
            mc_buf_puts(resp, cap, &pos, "OK - ");
            mc_buf_puts(resp, cap, &pos, g_fwp.rel_ver[0] ? g_fwp.rel_ver : "update");
            mc_buf_puts(resp, cap, &pos, " already ready; run 'fw install' (or 'fw cancel')");
        }
        return pos;
    }

    if (g_fwp.step == FWP_STEP_COMMIT_DELAY) {
        if (install_after) g_fwp.by_hand = FWP_HAND_UPDATE;
        mc_buf_puts(resp, cap, &pos, "OK - already installing ");
        mc_buf_puts(resp, cap, &pos, g_fwp.rel_ver[0] ? g_fwp.rel_ver : "update");
        mc_buf_puts(resp, cap, &pos, ", rebooting shortly");
        return pos;
    }

    /* Already running an active pull */
    if (g_fwp.step != FWP_STEP_SLEEP || g_fwp.wifi_fetching) {
        if (!install_after && g_fwp.by_hand == FWP_HAND_NONE) g_fwp.by_hand = FWP_HAND_CHECK;
        if (g_fwp.step == FWP_STEP_QUERY && (u32)(now_ms - g_fwp.last_query_tx_ms) >= 2000u) {
            g_fwp.at_ms = now_ms;
            g_fwp.tries = 0u;
            g_fwp.fresh = 1u;
            if (install_after) g_fwp.by_hand = FWP_HAND_UPDATE;
            fwp_set_ui_chk(OTA_CHK_CHECKING);
            mc_buf_puts(resp, cap, &pos, "OK - re-checking lora ");
            mc_buf_puts(resp, cap, &pos, g_fwp.peer_label[0] ? g_fwp.peer_label : "peer");
            mc_buf_puts(resp, cap, &pos, " now; poll 'fw'");
            return pos;
        }
        if (install_after) {
            g_fwp.by_hand = FWP_HAND_UPDATE;
            mc_buf_puts(resp, cap, &pos, "OK - will install and reboot (");
            mc_buf_puts(resp, cap, &pos, fwp_board_has_rollback(node) ? "~20s" : "~40s");
            mc_buf_puts(resp, cap, &pos, " offline) when download finishes");
        } else {
            mc_buf_puts(resp, cap, &pos, "OK - already running: ");
            u8 st_buf[80];
            u32 sl = mc_fwpull_format_status(st_buf, sizeof(st_buf) - 1u);
            for (u32 i = 0u; i < sl; i++) mc_buf_putc(resp, cap, &pos, st_buf[i]);
        }
        return pos;
    }

    /* Paused pulls still have an intent; do not turn an explicit update into a check. */
    if (!install_after && g_fwp.has_resume) {
        if (g_fwp.by_hand == FWP_HAND_NONE) g_fwp.by_hand = FWP_HAND_CHECK;
        if (g_fwp.by_hand == FWP_HAND_UPDATE) {
            mc_buf_puts(resp, cap, &pos, "OK - explicit update paused; poll 'fw' (or run 'fw cancel')");
            return pos;
        }
    }

    /* Idle: inspect real transport before promising anything */
#if MC_HAS_WIFI
    u32 allow_wifi = (g_cli_prefs.fw_source_len == 0u && fwp_board_has_wifi()) ? 1u : 0u;
    u32 wifi_up    = allow_wifi ? fwp_wifi_is_up() : 0u;
    u32 wifi_conn  = (allow_wifi && !wifi_up) ? fwp_wifi_is_connecting() : 0u;
#else
    u32 allow_wifi = 0u, wifi_up = 0u, wifi_conn = 0u;
    (void)allow_wifi; (void)wifi_up; (void)wifi_conn;
#endif

    u8 tmp_cands[FWP_MAX_CANDS][32];
    u32 n_cands = fwp_collect_candidates_into(node, tmp_cands);
    char peer_lbl[20];
    peer_lbl[0] = '\0';
    if (n_cands > 0u) {
        fwp_format_peer_label(tmp_cands[0], peer_lbl);
    }

    if (!wifi_up && !wifi_conn && n_cands == 0u) {
#if MC_HAS_WIFI
        if (allow_wifi) {
            fwp_set_status("no wifi, no lora repeater heard");
            mc_buf_puts(resp, cap, &pos, "Error: no wifi and no lora repeater heard yet");
        } else
#endif
        if (g_cli_prefs.fw_source_len > 0u) {
            fwp_set_status("pinned lora source not heard");
            mc_buf_puts(resp, cap, &pos, "Error: pinned fw.source repeater not heard yet");
        } else {
            fwp_set_status("no lora repeater heard");
            mc_buf_puts(resp, cap, &pos, "Error: no lora repeater heard yet");
        }
        return pos;
    }

    /* Trigger puller now (or arm fw_action_req if ota_sess not bound yet) */
    if (ota_sess) {
        if (!mc_fwpull_trigger(node, ota_sess, now_ms, install_after)) {
            mc_buf_puts(resp, cap, &pos, "Error: ");
            mc_buf_puts(resp, cap, &pos, g_fwp.status_line);
            return pos;
        }
    } else {
        g_cli_prefs.fw_action_req = install_after ? 2u : 1u;
    }

    const char *off_est = fwp_board_has_rollback(node) ? "~25s" : "~40s";
#if MC_HAS_WIFI
    const char *srv = fwp_server_str();
    if (wifi_up) {
        if (install_after) {
            mc_buf_puts(resp, cap, &pos, "OK - updating via ");
            mc_buf_puts(resp, cap, &pos, srv);
            mc_buf_puts(resp, cap, &pos, "; if newer, will reboot (");
            mc_buf_puts(resp, cap, &pos, off_est);
            mc_buf_puts(resp, cap, &pos, " offline)");
        } else {
            mc_buf_puts(resp, cap, &pos, "OK - checking ");
            mc_buf_puts(resp, cap, &pos, srv);
            mc_buf_puts(resp, cap, &pos, " via wifi (no auto-reboot); poll 'fw'");
        }
    } else if (wifi_conn) {
        if (install_after) {
            mc_buf_puts(resp, cap, &pos, "OK - waiting for wifi to update from ");
            mc_buf_puts(resp, cap, &pos, srv);
            mc_buf_puts(resp, cap, &pos, " (will reboot if newer)");
        } else {
            mc_buf_puts(resp, cap, &pos, "OK - waiting for wifi, then checking ");
            mc_buf_puts(resp, cap, &pos, srv);
            mc_buf_puts(resp, cap, &pos, "; poll 'fw'");
        }
    } else
#endif
    {
        if (install_after) {
            mc_buf_puts(resp, cap, &pos, "OK - updating via lora ");
            mc_buf_puts(resp, cap, &pos, peer_lbl);
            mc_buf_puts(resp, cap, &pos, "; 1-5m then reboot (");
            mc_buf_puts(resp, cap, &pos, off_est);
            mc_buf_puts(resp, cap, &pos, " offline)");
        } else {
            mc_buf_puts(resp, cap, &pos, "OK - asking lora repeater ");
            mc_buf_puts(resp, cap, &pos, peer_lbl);
            mc_buf_puts(resp, cap, &pos, " (no auto-reboot); poll 'fw'");
        }
    }
    return pos;
}

u32 mc_fwpull_install_now(void *node_p, void *ota_sess, u8 *resp, u32 cap) {
    NodeState *node = (NodeState *)node_p;
    (void)ota_sess;
    u32 now_ms = node ? node->uptime_ms : g_fwp.last_now_ms;
    u32 pos = 0u;

    if (g_fwp.step == FWP_STEP_COMMIT_DELAY) {
        g_fwp.by_hand = FWP_HAND_UPDATE;
        mc_buf_puts(resp, cap, &pos, "OK - already installing ");
        mc_buf_puts(resp, cap, &pos, g_fwp.rel_ver[0] ? g_fwp.rel_ver : "update");
        mc_buf_puts(resp, cap, &pos, ", rebooting shortly");
        return pos;
    }
    if (g_fwp.step == FWP_STEP_READY || g_fwp.step == FWP_STEP_INSTALL) {
        g_fwp.by_hand = FWP_HAND_UPDATE;
#if MC_HAS_WIFI
        u32 now_sec = mc_udiv32(now_ms, 1000u);
        if (g_fwp.is_repeater && mc_fwstore_any_active_transfer(now_sec)) {
            g_fwp.step  = FWP_STEP_INSTALL;
            g_fwp.at_ms = now_ms + FWP_INSTALL_WAIT_MS;
            mc_buf_puts(resp, cap, &pos, "OK - ");
            mc_buf_puts(resp, cap, &pos, g_fwp.rel_ver[0] ? g_fwp.rel_ver : "update");
            mc_buf_puts(resp, cap, &pos, " queued, will install after peer finishes; poll 'fw'");
            return pos;
        }
#endif
        /* Schedule deferred commit (+1.5s) so this CLI response transmits cleanly over LoRa first! */
        fwp_schedule_commit(now_ms);
        fwp_put_install_ok_msg(node, resp, cap, &pos);
        return pos;
    }
    if (g_fwp.step == FWP_STEP_LOAD || g_fwp.step == FWP_STEP_GET || g_fwp.wifi_fetching) {
        mc_buf_puts(resp, cap, &pos, "Error: still downloading (");
        u8 st_buf[64];
        u32 sl = mc_fwpull_format_status(st_buf, sizeof(st_buf) - 1u);
        for (u32 i = 0u; i < sl; i++) mc_buf_putc(resp, cap, &pos, st_buf[i]);
        mc_buf_puts(resp, cap, &pos, ") - wait or run 'fw update'");
        return pos;
    }
    if (g_fwp.step == FWP_STEP_WAIT_WIFI || g_fwp.step == FWP_STEP_QUERY) {
        mc_buf_puts(resp, cap, &pos, "Error: still checking - wait and poll 'fw'");
        return pos;
    }
#if MC_HAS_WIFI
    if (g_fwp.last_wifi_err[0] != '\0') {
        mc_buf_puts(resp, cap, &pos, "Error: nothing ready (last: wifi ");
        mc_buf_puts(resp, cap, &pos, g_fwp.last_wifi_err);
        mc_buf_puts(resp, cap, &pos, ") - run 'fw check'");
        return pos;
    }
#endif
    mc_buf_puts(resp, cap, &pos, "Error: nothing ready - run 'fw check' or 'fw update' first");
    return pos;
}

u32 mc_fwpull_cancel(void *ota_sess, u8 *resp, u32 cap) {
    u32 pos = 0u;
    if (g_fwp.step == FWP_STEP_SLEEP && g_fwp.by_hand == FWP_HAND_NONE &&
        !g_fwp.wifi_fetching && !g_fwp.has_resume &&
        g_cli_prefs.fw_action_req == 0u) {
        mc_buf_puts(resp, cap, &pos, "OK - nothing to cancel");
        return pos;
    }
    fwp_abort_owned(ota_sess);
    g_fwp.step               = FWP_STEP_SLEEP;
    g_fwp.by_hand            = FWP_HAND_NONE;
    g_fwp.fresh              = 0u;
    g_fwp.wifi_fetching      = 0u;
    g_fwp.has_resume         = 0u;
    g_fwp.prompt_until_ms    = 0u;
    g_cli_prefs.fw_action_req = 0u;
    g_fwp.at_ms              = g_fwp.last_now_ms + FWP_CHECK_EVERY_MS;
    fwp_tags_clear();
    fwp_set_status("cancelled");
    fwp_set_ui_chk(OTA_CHK_IDLE);
    fwp_ui_mark_dirty();
    mc_buf_puts(resp, cap, &pos, "OK - firmware task cancelled (auto mode unchanged)");
    return pos;
}

void mc_fwpull_abort_if_off(void *ota_sess) {
    if (g_cli_prefs.fw_mode == 0u && g_fwp.by_hand == FWP_HAND_NONE && fwp_install_pending()) {
        fwp_disarm_auto_install();
        return;
    }
    if (g_cli_prefs.fw_mode == 0u && g_fwp.by_hand == FWP_HAND_NONE &&
        g_fwp.step != FWP_STEP_READY && g_fwp.step != FWP_STEP_INSTALL &&
        g_fwp.step != FWP_STEP_COMMIT_DELAY) {
        fwp_abort_owned(ota_sess);
        g_fwp.step = FWP_STEP_SLEEP;
        fwp_tags_clear();
        fwp_set_status("off");
    }
}

u32 mc_fwpull_format_status(u8 *out, u32 cap) {
    if (!out || cap == 0u) return 0u;
    u32 pos = 0u;

    /* 1. Dynamic live states (Wi-Fi wait countdown or active HTTP download progress) */
#if MC_HAS_WIFI
    if (g_fwp.step == FWP_STEP_WAIT_WIFI) {
        u32 rem = 0u;
        if (g_fwp.wait_wifi_end_ms > g_fwp.last_now_ms) {
            rem = mc_udiv32((g_fwp.wait_wifi_end_ms - g_fwp.last_now_ms) + 999u, 1000u);
        }
        mc_buf_puts(out, cap, &pos, "waiting for wifi (");
        mc_buf_put_u32(out, cap, &pos, rem);
        mc_buf_puts(out, cap, &pos, "s)");
    } else if (g_fwp.wifi_fetching) {
        u32 (*prog_fn)(u32 *, u32 *) =
            (u32 (*)(u32 *, u32 *))mc_weak_ptr((void *)mc_wifi_rt_fwfetch_progress);
        u32 done = 0u, total = 0u;
        u32 pst = prog_fn ? prog_fn(&done, &total) : 0u;
        if (pst == 2u && total > 0u) {
            u32 pct = mc_udiv32(done * 100u, total);
            if (pct > 100u) pct = 100u;
            mc_buf_puts(out, cap, &pos, "downloading via wifi from ");
            mc_buf_puts(out, cap, &pos, fwp_server_str());
            mc_buf_putc(out, cap, &pos, ' ');
            mc_buf_put_u32(out, cap, &pos, pct);
            mc_buf_putc(out, cap, &pos, '%');
        } else {
            mc_buf_puts(out, cap, &pos, "checking wifi (");
            mc_buf_puts(out, cap, &pos, fwp_server_str());
            mc_buf_putc(out, cap, &pos, ')');
        }
    } else
#endif
    if (g_fwp.step == FWP_STEP_SLEEP && !g_fwp.status_touched) {
        /* Freshly booted: show meaningful boot/trial/rollback outcome */
        if (g_fwp.boot_outcome == FWP_BOOT_TRIAL) {
            mc_buf_puts(out, cap, &pos, g_fwp.has_rollback
                        ? "trial (confirming, rollback ok)"
                        : "trial (confirming)");
        } else if (g_fwp.boot_outcome == FWP_BOOT_UPDATED) {
            mc_buf_puts(out, cap, &pos, g_fwp.has_rollback
                        ? "updated (rollback ok)"
                        : "updated");
        } else if (g_fwp.boot_outcome == FWP_BOOT_ROLLED_BACK) {
            mc_buf_puts(out, cap, &pos, "ROLLED BACK (prev fw failed)");
        } else if (g_fwp.boot_outcome == FWP_BOOT_CONFIRM_ERR) {
            mc_buf_puts(out, cap, &pos, "trial (confirm failed)");
        } else if (g_fwp.boot_outcome == FWP_BOOT_ROLLBACK_PEND) {
            mc_buf_puts(out, cap, &pos, "trial failed (no rollback)");
        } else {
            mc_buf_puts(out, cap, &pos, "idle");
        }
    } else if (g_fwp.status_line[0]) {
        mc_buf_puts(out, cap, &pos, g_fwp.status_line);
    } else {
        mc_buf_puts(out, cap, &pos, "idle");
    }

#if MC_HAS_WIFI
    /* 2. Repeater neighbor serve status — ONLY shown when actually serving/caching for peers */
    const char *st = mc_fwstore_status_str();
    if (g_fwp.is_repeater && g_cli_prefs.fw_serve && st && st[0]) {
        if (pos > 0u) mc_buf_puts(out, cap, &pos, " | ");
        mc_buf_puts(out, cap, &pos, st);
    }
#endif
    return pos;
}

u32 mc_fwpull_format_info(void *node_p, void *ota_sess, u32 serial, u32 is_comp,
                          u8 *out, u32 cap) {
    const NodeState *node = (const NodeState *)node_p;
    (void)ota_sess;
    u32 pos = 0u;
    const CliPrefs *cp = &g_cli_prefs;

    /* Map board_id to readable slug */
    static const u8 k_bmap[11] = { 5, 5, 4, 7, 9, 10, 3, 1, 2, 6, 8 };
    u8 bid = (node && node->board_id <= 10u) ? k_bmap[node->board_id] : 5u;

    mc_buf_puts(out, cap, &pos, "> ");
    mc_buf_puts(out, cap, &pos, mc_fwshare_board_name(bid));
    mc_buf_putc(out, cap, &pos, '/');
    mc_buf_puts(out, cap, &pos, is_comp ? "comp " : "rptr ");
    mc_buf_puts(out, cap, &pos, OMMESH_FW_VER);

    const u32 *booted = (const u32 *)mc_weak_ptr((void *)&g_esp_booted_slot);
    if (booted) {
        mc_buf_puts(out, cap, &pos, " slot:");
        mc_buf_put_u32(out, cap, &pos, *booted);
    }
    mc_buf_puts(out, cap, &pos, fwp_board_has_rollback(node) ? " rb:ok" : " rb:no");

    mc_buf_puts(out, cap, &pos, " | ch:");
    mc_buf_puts(out, cap, &pos, cp->fw_channel ? "dev" : "stable");
    mc_buf_puts(out, cap, &pos, " auto:");
    mc_buf_puts(out, cap, &pos, (cp->fw_mode == 2u) ? "install"
                              : (cp->fw_mode == 1u) ? "download" : "off");
    mc_buf_puts(out, cap, &pos, " root:");
    mc_buf_put_u32(out, cap, &pos, cp->fw_root_cnt);

    mc_buf_puts(out, cap, &pos, " | ");
#if MC_HAS_WIFI
    if (fwp_board_has_wifi() && cp->fw_source_len == 0u) {
        if (fwp_wifi_is_up()) {
            mc_buf_puts(out, cap, &pos, "wifi:up(");
            mc_buf_puts(out, cap, &pos, fwp_server_str());
            mc_buf_putc(out, cap, &pos, ')');
        } else if (fwp_wifi_is_connecting()) {
            mc_buf_puts(out, cap, &pos, "wifi:conn");
        } else {
            mc_buf_puts(out, cap, &pos, "wifi:off");
        }
    } else
#endif
    {
        u8 tmp_cands[FWP_MAX_CANDS][32];
        u32 nc = fwp_collect_candidates_into(node, tmp_cands);
        mc_buf_puts(out, cap, &pos, "lora:");
        mc_buf_put_u32(out, cap, &pos, nc);
        mc_buf_puts(out, cap, &pos, (nc == 1u) ? " peer" : " peers");
    }

    if (!is_comp) {
        mc_buf_puts(out, cap, &pos, cp->fw_serve ? " serve:on" : " serve:off");
    }

    /* On serial (large cap), add a compact second line with state & cache count */
    if (serial && pos + 32u < cap) {
        mc_buf_puts(out, cap, &pos, "\n  state: ");
        u8 st_buf[80];
        u32 sl = mc_fwpull_format_status(st_buf, sizeof(st_buf) - 1u);
        for (u32 i = 0u; i < sl; i++) mc_buf_putc(out, cap, &pos, st_buf[i]);
#if MC_HAS_WIFI
        if (!is_comp) {
            mc_buf_puts(out, cap, &pos, " | cache:");
            mc_buf_put_u32(out, cap, &pos, mc_fwstore_cached_count());
        }
#endif
    }
    return pos;
}

u32 mc_fwpull_is_ready(void) {
    return (g_fwp.step == FWP_STEP_READY || g_fwp.step == FWP_STEP_INSTALL) ? 1u : 0u;
}

/* Main poll step: returns 1 if a LoRa packet was written to out_tx_pkt */
u32 mc_fwpull_poll(void *node_p, void *ota_sess, u32 now_ms, void *out_tx_pkt_p) {
    NodeState *node = (NodeState *)node_p;
    Packet *out_pkt = (Packet *)out_tx_pkt_p;
    if (!node || !ota_sess) return 0u;
    if (!g_fwp.inited) mc_fwpull_init(now_ms, (node->role == MC_ADV_TYPE_REPEATER) ? 1u : 0u);
    g_fwp.last_now_ms = now_ms;

#if MC_HAS_WIFI
    {
        u8 cur_online = mc_fwstore_is_online() ? 1u : 0u;
        if (!cur_online) {
            s_prev_fwstore_online = 0u;
        } else if (g_fwp.step == FWP_STEP_SLEEP) {
            if (!s_prev_fwstore_online && g_cli_prefs.fw_mode != 0u &&
                g_cli_prefs.fw_source_len == 0u &&
                (g_fwp.last_wifi_err[0] != '\0' || g_fwp.saw_too_large)) {
                g_fwp.at_ms         = now_ms;
                g_fwp.server_down   = 0u;
                g_fwp.saw_too_large = 0u;
            }
            s_prev_fwstore_online = 1u;
        }
    }
#endif

    /* Honour deferred CLI fw check / fw update triggers (fallback when ota_sess was NULL at CLI time) */
    if (g_cli_prefs.fw_action_req == 1u || g_cli_prefs.fw_action_req == 2u) {
        u32 inst = (g_cli_prefs.fw_action_req == 2u) ? 1u : 0u;
        g_cli_prefs.fw_action_req = 0u;
        mc_fwpull_trigger(node, ota_sess, now_ms, inst);
    }

    /* Re-check live policy until commit. Explicit installs do not depend on fw.auto. */
    if (fwp_install_pending() && g_fwp.by_hand == FWP_HAND_NONE && g_cli_prefs.fw_mode != 2u) {
        fwp_disarm_auto_install();
    }

    /* Explicit user fw install / fw update runs even if fw.auto == off. */
    if (g_fwp.step == FWP_STEP_COMMIT_DELAY) {
        if ((i32)(now_ms - g_fwp.at_ms) < 0) return 0u;
        fwp_do_commit(node, ota_sess, now_ms);
        return 0u;
    }

    /* STEP_INSTALL: deferred commit while serving neighbor (runs even if fw.auto == off) */
    if (g_fwp.step == FWP_STEP_INSTALL) {
        if ((i32)(now_ms - g_fwp.at_ms) < 0) return 0u;
#if MC_HAS_WIFI
        if (mc_fwstore_any_active_transfer(mc_udiv32(now_ms, 1000u))) {
            g_fwp.at_ms = now_ms + FWP_INSTALL_WAIT_MS;
            return 0u;
        }
#endif
        fwp_do_commit(node, ota_sess, now_ms);
        return 0u;
    }

    /* STEP_READY: handle on-device UI prompt Accept / Reject / 60s timeout even if fw.auto == off */
    if (g_fwp.step == FWP_STEP_READY) {
        u32 *dec_p = (u32 *)mc_weak_ptr(&g_ui_ota_decision);
        u32 *st_p  = (u32 *)mc_weak_ptr(&g_ui_ota_state);
        u8 dec = dec_p ? (u8)(*dec_p) : 0u;
        if (dec == (u8)OTA_DECISION_ACCEPT) {
            *dec_p = OTA_DECISION_NONE;
            g_fwp.by_hand = FWP_HAND_UPDATE;
            fwp_start_install(now_ms);
            return 0u;
        }
        if (dec == (u8)OTA_DECISION_REJECT) {
            g_fwp.prompt_until_ms = 0u;
            fwp_clear_ui_overlay();
            fwp_set_ui_chk(OTA_CHK_AVAILABLE);
            return 0u;
        }
        if (g_fwp.prompt_until_ms != 0u && st_p && (u8)(*st_p) == (u8)OTA_UI_PROMPT &&
            (i32)(now_ms - g_fwp.prompt_until_ms) >= 0) {
            g_fwp.prompt_until_ms = 0u;
            fwp_clear_ui_overlay();
            fwp_set_ui_chk(OTA_CHK_AVAILABLE);
        }
        return 0u;
    }

    if (g_cli_prefs.fw_mode == 0u && g_fwp.by_hand == FWP_HAND_NONE) {
        if (g_fwp.step != FWP_STEP_SLEEP && g_fwp.step != FWP_STEP_READY) {
            mc_fwpull_abort_if_off(ota_sess);
        }
        return 0u;
    }

    if (g_fwp.tx_token || (i32)(now_ms - g_fwp.at_ms) < 0) return 0u;

#if MC_HAS_WIFI
    u32 now_sec = mc_udiv32(now_ms, 1000u);

    /* ---- STEP_WAIT_WIFI: wait up to 20s for Wi-Fi STA + fwstore online ---- */
    if (g_fwp.step == FWP_STEP_WAIT_WIFI) {
        if (mc_fwstore_is_online()) {
            g_fwp.step  = FWP_STEP_SLEEP;
            g_fwp.at_ms = now_ms;
            fwp_set_status_fmt2("checking wifi (", fwp_server_str(), ")");
            /* Fall through into STEP_SLEEP immediately */
        } else if ((i32)(now_ms - g_fwp.wait_wifi_end_ms) >= 0) {
            /* Timed out waiting for Wi-Fi -> remember why, try LoRa fallback if any */
            g_fwp.step = FWP_STEP_SLEEP;
            g_fwp.server_down = 1u;
            fwp_set_wifi_error("not connected");
            /* Fall through to see if a LoRa neighbor can help */
        } else {
            g_fwp.at_ms = now_ms + 500u;
            return 0u;
        }
    }

    /* ---- STEP_LOAD: stream pieces from local FlashFwStore (paced while BLE is connected) ---- */
    if (g_fwp.step == FWP_STEP_LOAD) {
        u32 (*ble_fn)(void) = (u32 (*)(void))mc_weak_ptr((void *)hal_ble_is_connected);
        u32 ble_conn = (ble_fn && ble_fn() != 0u) ? 1u : 0u;
        u32 max_k = ble_conn ? 1u : 8u;
        u32 did_erase = 0u;
        u8 buf[FWSHARE_PIECE_LEN];
        for (u32 k = 0u; k < max_k; k++) {
            u32 want = fwp_loader_want(g_fwp.get_offset);
            if (want == 0u) break;
            u32 prev_sec = (g_fwp.loader.started && g_fwp.get_offset >= g_fwp.loader.patch_off)
                         ? ((g_fwp.get_offset - g_fwp.loader.patch_off) >> 12) : 0xFFFFFFFFu;
            i32 got = mc_fwstore_read(g_fwp.file_id, g_fwp.get_offset, buf, want, now_sec);
            if (got <= 0) {
                fwp_abort_owned(ota_sess);
                g_fwp.step  = FWP_STEP_SLEEP;
                g_fwp.at_ms = now_ms + 60000u;
                fwp_set_status("cache evicted, retrying");
                return 0u;
            }
            i32 nxt = fwp_loader_feed(ota_sess, g_fwp.get_offset, buf, (u32)got);
            if (nxt < 0) {
                fwp_abort_owned(ota_sess);
                g_fwp.step    = FWP_STEP_SLEEP;
                g_fwp.by_hand = FWP_HAND_NONE;
                g_fwp.at_ms   = now_ms + FWP_RETRY_LATER_MS;
                return 0u;
            }
            if (nxt == 0) {
                fwp_on_download_done(node, ota_sess, now_ms);
                return 0u;
            }
            if (g_fwp.loader.started && (u32)nxt >= g_fwp.loader.patch_off) {
                u32 next_sec = (((u32)nxt - g_fwp.loader.patch_off) >> 12);
                if (next_sec != prev_sec) did_erase = 1u;
            }
            g_fwp.get_offset = (u32)nxt;
            fwp_set_progress_status("staging ", "via wifi", fwp_server_str(), g_fwp.get_offset, g_fwp.file_len);
        }
        g_fwp.at_ms = now_ms + (ble_conn ? (did_erase ? 60u : 15u) : 10u);
        return 0u;
    }
#endif

    /* ---- STEP_SLEEP: begin a check (local Wi-Fi FwStore first, else LoRa) ---- */
    if (g_fwp.step == FWP_STEP_SLEEP) {
        u32 roots = 0u, slot_cap = 0u;
        FwQuery q;
        if (!fwp_build_own_query(node, ota_sess, 0u, &q, &roots, &slot_cap) || roots == 0u) {
            g_fwp.by_hand = FWP_HAND_NONE;
            g_fwp.at_ms   = now_ms + FWP_CHECK_EVERY_MS;
            fwp_set_status("disabled: no root key (set fw.root)");
            return 0u;
        }

#if MC_HAS_WIFI
        /* 1. Try local Wi-Fi FlashFwStore unless fw.source pins a LoRa neighbor */
        if (mc_fwstore_is_ready() && g_cli_prefs.fw_source_len == 0u && !g_fwp.server_down) {
            g_fwp.last_wifi_err[0] = '\0';
            g_fwp.peer_label[0]    = '\0';
            if (g_fwp.fresh && mc_fwstore_is_online()) {
                mc_fwstore_refresh(&q, now_sec);
            }
            FwOffer off;
            mc_fwstore_offer_ex(&q, now_sec, 1u, &off);
            if (off.status == FWSHARE_ST_READY && (off.counter > q.counter || !g_fwp.has_resume)) {
                g_fwp.fresh         = 0u;
                g_fwp.wifi_fetching = 0u;
                if (off.counter <= q.counter) {
                    g_fwp.by_hand = FWP_HAND_NONE;
                    g_fwp.at_ms   = now_ms + FWP_CHECK_EVERY_MS;
                    fwp_set_status("up to date (via wifi)");
                    fwp_set_ui_chk(OTA_CHK_UP_TO_DATE);
                    return 0u;
                }
                g_fwp.file_id     = off.id;
                g_fwp.file_len    = off.len;
                g_fwp.rel_counter = off.counter;
                memcpy(g_fwp.rel_ver, off.version, sizeof(g_fwp.rel_ver));
                g_fwp.get_offset  = fwp_prepare_loader(ota_sess, off.id, off.len, off.counter, q.channel);
                g_fwp.step        = FWP_STEP_LOAD;
                g_fwp.at_ms       = now_ms;
                fwp_set_progress_status("staging ", "via wifi", fwp_server_str(), g_fwp.get_offset, g_fwp.file_len);
                return 0u;
            }
            if (off.status == FWSHARE_ST_FETCHING) {
                g_fwp.fresh         = 0u;
                g_fwp.wifi_fetching = 1u;
                g_fwp.at_ms         = now_ms + 1000u;
                fwp_set_status_fmt2("checking wifi (", fwp_server_str(), ")");
                fwp_set_ui_chk(OTA_CHK_FETCHING);
                return 0u;
            }
            if (off.status == FWSHARE_ST_NONE && !g_fwp.has_resume) {
                g_fwp.fresh         = 0u;
                g_fwp.wifi_fetching = 0u;
                g_fwp.by_hand       = FWP_HAND_NONE;
                g_fwp.at_ms         = now_ms + FWP_CHECK_EVERY_MS;
                fwp_set_status("up to date (via wifi)");
                fwp_set_ui_chk(OTA_CHK_UP_TO_DATE);
                return 0u;
            }
            /* UNAVAILABLE -> record real Wi-Fi error before attempting LoRa fallback */
            g_fwp.wifi_fetching = 0u;
            g_fwp.server_down   = 1u;
            const char *werr = mc_fwstore_last_error();
            if (werr && werr[0] != '\0') {
                fwp_set_wifi_error(werr);
            } else if (!mc_fwstore_is_online() && fwp_board_has_wifi()) {
                fwp_set_wifi_error("not connected");
            }
        }
#endif

        /* 2. LoRa neighbor query */
        fwp_collect_candidates(node);
        if (!fwp_select_next_candidate(node)) {
            if (fwp_retry_resume(ota_sess, now_ms)) return 0u;
            if (g_fwp.has_resume) fwp_abort_owned(ota_sess);
            g_fwp.by_hand     = FWP_HAND_NONE;
            g_fwp.server_down = 0u;
            g_fwp.at_ms       = now_ms + FWP_RETRY_LATER_MS;
#if MC_HAS_WIFI
            /* Preserve real Wi-Fi error instead of overwriting with misleading "no repeater heard"! */
            if (g_fwp.last_wifi_err[0] != '\0') {
                fwp_set_wifi_error(g_fwp.last_wifi_err);
            } else if (fwp_board_has_wifi() && g_cli_prefs.fw_source_len == 0u) {
                fwp_set_status("no wifi, no lora repeater heard");
            } else
#endif
            {
                fwp_set_status("no lora repeater heard");
            }
            fwp_set_ui_chk(OTA_CHK_NO_RPTR);
            return 0u;
        }
        g_fwp.step  = FWP_STEP_QUERY;
        g_fwp.tries = 0u;
        fwp_tags_clear();
        /* Fall through immediately to transmit first FW_QUERY */
    }

    /* ---- STEP_QUERY: send / retry ANON_REQ_TYPE_FW_QUERY (0x1C) ---- */
    if (g_fwp.step == FWP_STEP_QUERY) {
        u32 max_q = g_fwp.is_repeater ? FWP_QUERY_TRIES_RPTR : FWP_QUERY_TRIES_COMP;
        if (g_fwp.tries >= max_q) {
            if (fwp_select_next_candidate(node)) {
                g_fwp.tries = 0u;
                fwp_tags_clear();
            } else if (g_fwp.saw_too_large || g_fwp.saw_none) {
                fwp_finish_query_none_or_large(ota_sess, now_ms);
                return 0u;
            } else {
                g_fwp.server_down = 0u;
                char msg[96];
                fwp_format_fallback_msg(msg, sizeof(msg), "lora no reply",
                                        g_fwp.peer_label[0] ? g_fwp.peer_label : "peer");
                fwp_pause(ota_sess, now_ms, msg);
                fwp_set_ui_chk(OTA_CHK_NO_REPLY);
                return 0u;
            }
        }
        FwQuery q;
        if (!fwp_build_own_query(node, ota_sess, 1u, &q, NULL, NULL)) {
            fwp_pause(ota_sess, now_ms, "no ota info");
            return 0u;
        }
        u8 qbuf[32];
        u32 qlen = mc_fwshare_encode_query(&q, qbuf);
        if (!fwp_build_anon_pkt(node, now_ms, (u8)ANON_REQ_TYPE_FW_QUERY, qbuf, qlen, out_pkt)) {
            fwp_pause(ota_sess, now_ms, "tx build err");
            return 0u;
        }
        {
            u32 pos = 0u;
            const u32 cap = sizeof(g_fwp.status_line) - 1u;
            g_fwp.status_touched = 1u;
            mc_buf_puts((u8 *)g_fwp.status_line, cap, &pos, "asking lora ");
            mc_buf_puts((u8 *)g_fwp.status_line, cap, &pos, g_fwp.peer_label[0] ? g_fwp.peer_label : "peer");
            mc_buf_puts((u8 *)g_fwp.status_line, cap, &pos, " (");
            mc_buf_put_u32((u8 *)g_fwp.status_line, cap, &pos, g_fwp.tries + 1u);
            mc_buf_putc((u8 *)g_fwp.status_line, cap, &pos, '/');
            mc_buf_put_u32((u8 *)g_fwp.status_line, cap, &pos, max_q);
            mc_buf_putc((u8 *)g_fwp.status_line, cap, &pos, ')');
            g_fwp.status_line[pos] = '\0';
        }
        return 1u;
    }

    /* ---- STEP_GET: send / retry ANON_REQ_TYPE_FW_GET (0x1D) ---- */
    if (g_fwp.step == FWP_STEP_GET) {
        if (g_fwp.tries >= FWP_PIECE_TRIES) {
            fwp_pause(ota_sess, now_ms, "paused: lora no reply");
            return 0u;
        }
        u32 want = fwp_loader_want(g_fwp.get_offset);
        if (want == 0u) {
            fwp_on_download_done(node, ota_sess, now_ms);
            return 0u;
        }
        u8 gbuf[10];
        mc_wr_le32(gbuf + 0u, g_fwp.file_id);
        mc_wr_le32(gbuf + 4u, g_fwp.get_offset);
        gbuf[8] = (u8)want;
        gbuf[9] = FWSHARE_CAP_RAW; /* raw capability, still one encrypted block */
        if (!fwp_build_anon_pkt(node, now_ms, (u8)ANON_REQ_TYPE_FW_GET, gbuf, sizeof(gbuf), out_pkt)) {
            fwp_pause(ota_sess, now_ms, "tx build err");
            return 0u;
        }
        return 1u;
    }

    return 0u;
}

/* Handle incoming direct MC_PT_RESPONSE for active LoRa FW_QUERY / FW_GET */
u32 mc_fwpull_rx_response(void *node_p, void *ota_sess, const void *pkt_p, u32 now_ms) {
    NodeState *node   = (NodeState *)node_p;
    const Packet *pkt = (const Packet *)pkt_p;
    if (!node || !ota_sess || !pkt) return 0u;
    if (g_fwp.step != FWP_STEP_QUERY && g_fwp.step != FWP_STEP_GET) return 0u;
    g_fwp.last_now_ms = now_ms;

    u8 ptype = (u8)((pkt->header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    if (ptype != MC_PT_RESPONSE) return 0u;
    u32 plen = pkt->payload_len;
    if (plen < 18u || plen > MC_MAX_PACKET_PAYLOAD) return 0u;
    if (pkt->payload[0] != node->pub_key[0] || pkt->payload[1] != g_fwp.peer_pub[0]) return 0u;

    u8 plain[184];
    i32 dlen = mc_mac_then_decrypt(g_fwp.peer_secret, plain, pkt->payload + 2u, plen - 2u);
    if (dlen < 5) return 0u;

    u32 tag = mc_rd_le32(plain);
    i32 rtt = fwp_tags_rtt(tag, now_ms);
    if (rtt < 0) return 0u;

    g_fwp.wait_ms = fwp_adapt_wait_ms(g_fwp.wait_ms, (u32)rtt);
    u8 st = plain[4];

    /* ---- Response to FW_QUERY (0x1C) ---- */
    if (g_fwp.step == FWP_STEP_QUERY) {
        fwp_tags_clear();
        g_fwp.fresh = 0u;
        if (st == FWSHARE_ST_READY && dlen >= 18) {
            u32 flen = mc_rd_le32(plain + 5u);
            u32 fid  = mc_rd_le32(plain + 9u);
            u32 fctr = mc_rd_le32(plain + 13u);
            u32 vlen = plain[17];
            if (vlen > (u32)(dlen - 18)) vlen = (u32)(dlen - 18);
            if (vlen > 31u) vlen = 31u;
            memcpy(g_fwp.rel_ver, plain + 18u, vlen);
            g_fwp.rel_ver[vlen] = '\0';

            u8 *u_ver = (u8 *)mc_weak_ptr(g_ui_ota_ver);
            if (u_ver) {
                memcpy(u_ver, g_fwp.rel_ver, vlen + 1u);
            }

            FwQuery q;
            if (!fwp_build_own_query(node, ota_sess, 1u, &q, NULL, NULL) || fctr <= q.counter) {
                g_fwp.saw_none = 1u;
                if (g_cli_prefs.fw_source_len == 0u && fwp_select_next_candidate(node)) {
                    g_fwp.tries = 0u;
                    g_fwp.at_ms = now_ms + 500u;
                    return 1u;
                }
                fwp_finish_query_none_or_large(ota_sess, now_ms);
                return 1u;
            }
            if (flen == 0u || flen > q.max_file) {
                g_fwp.saw_too_large = 1u;
                if (g_cli_prefs.fw_source_len == 0u && fwp_select_next_candidate(node)) {
                    g_fwp.tries = 0u;
                    g_fwp.at_ms = now_ms + 500u;
                    return 1u;
                }
                fwp_finish_query_none_or_large(ota_sess, now_ms);
                return 1u;
            }

            g_fwp.file_id     = fid;
            g_fwp.file_len    = flen;
            g_fwp.rel_counter = fctr;
            g_fwp.get_offset  = fwp_prepare_loader(ota_sess, fid, flen, fctr, q.channel);
            g_fwp.step        = FWP_STEP_GET;
            g_fwp.tries       = 0u;
            g_fwp.at_ms       = now_ms + 300u;
            fwp_set_progress_status("downloading ", "via lora",
                                    g_fwp.peer_label[0] ? g_fwp.peer_label : "peer",
                                    g_fwp.get_offset, g_fwp.file_len);
            fwp_set_ui_chk(OTA_CHK_AVAILABLE);
            return 1u;
        }
        if (st == FWSHARE_ST_FETCHING) {
            u32 retry_s = (dlen >= 7) ? mc_rd_le16(plain + 5u) : 30u;
            if (retry_s < 5u) retry_s = 5u;
            if (retry_s > 120u) retry_s = 120u;
            g_fwp.tries = 0u;
            g_fwp.at_ms = now_ms + retry_s * 1000u;
            {
                u32 pos = 0u;
                const u32 cap = sizeof(g_fwp.status_line) - 1u;
                g_fwp.status_touched = 1u;
                mc_buf_puts((u8 *)g_fwp.status_line, cap, &pos, "lora ");
                mc_buf_puts((u8 *)g_fwp.status_line, cap, &pos, g_fwp.peer_label[0] ? g_fwp.peer_label : "peer");
                mc_buf_puts((u8 *)g_fwp.status_line, cap, &pos, " fetching, retry ");
                mc_buf_put_u32((u8 *)g_fwp.status_line, cap, &pos, retry_s);
                mc_buf_putc((u8 *)g_fwp.status_line, cap, &pos, 's');
                g_fwp.status_line[pos] = '\0';
            }
            fwp_set_ui_chk(OTA_CHK_FETCHING);
            return 1u;
        }
        if (st == FWSHARE_ST_NONE) {
            g_fwp.saw_none = 1u;
            if (g_cli_prefs.fw_source_len == 0u && fwp_select_next_candidate(node)) {
                g_fwp.tries = 0u;
                g_fwp.at_ms = now_ms + 500u;
                return 1u;
            }
            fwp_finish_query_none_or_large(ota_sess, now_ms);
            return 1u;
        }
        if (st == FWSHARE_ST_TOO_LARGE) {
            g_fwp.saw_too_large = 1u;
            if (g_cli_prefs.fw_source_len == 0u && fwp_select_next_candidate(node)) {
                g_fwp.tries = 0u;
                g_fwp.at_ms = now_ms + 500u;
                return 1u;
            }
            fwp_finish_query_none_or_large(ota_sess, now_ms);
            return 1u;
        }
        /* UNAVAILABLE / BAD_REQUEST -> record reason, try next candidate */
        if (st == FWSHARE_ST_BAD_REQUEST) g_fwp.saw_bad_req = 1u;
        else                              g_fwp.saw_unavail = 1u;
        if (fwp_select_next_candidate(node)) {
            g_fwp.tries = 0u;
            g_fwp.at_ms = now_ms + 500u;
        } else if (g_fwp.saw_too_large || g_fwp.saw_none) {
            fwp_finish_query_none_or_large(ota_sess, now_ms);
        } else {
            if (fwp_retry_resume(ota_sess, now_ms)) return 1u;
            if (g_fwp.has_resume) fwp_abort_owned(ota_sess);
            g_fwp.step        = FWP_STEP_SLEEP;
            g_fwp.by_hand     = FWP_HAND_NONE;
            g_fwp.server_down = 0u; /* Allow next automatic poll to retry recovered Wi-Fi (#69) */
            g_fwp.at_ms       = now_ms + FWP_RETRY_LATER_MS;
            {
                const char *reason = g_fwp.saw_unavail ? "lora peer unavailable" : "lora peer rejected";
                char msg[96];
                fwp_format_fallback_msg(msg, sizeof(msg), reason,
                                        g_fwp.peer_label[0] ? g_fwp.peer_label : "peer");
                fwp_set_status(msg);
            }
            fwp_set_ui_chk(OTA_CHK_UNAVAIL);
        }
        return 1u;
    }

    /* ---- Response to FW_GET (0x1D) ---- */
    if (st == FWSHARE_ST_READY && dlen >= 9) {
        u32 off = mc_rd_le32(plain + 5u);
        if (off != g_fwp.get_offset) return 1u; /* stale duplicate */
        u32 avail = (u32)(dlen - 9);
        u32 want  = fwp_loader_want(off);
        if (avail < want) return 1u;

        fwp_tags_clear();
        i32 nxt = fwp_loader_feed(ota_sess, off, plain + 9u, want);
        if (nxt < 0) {
            fwp_abort_owned(ota_sess);
            g_fwp.step    = FWP_STEP_SLEEP;
            g_fwp.by_hand = FWP_HAND_NONE;
            g_fwp.at_ms   = now_ms + FWP_RETRY_LATER_MS;
            return 1u;
        }
        if (nxt == 0) {
            fwp_on_download_done(node, ota_sess, now_ms);
            return 1u;
        }
        g_fwp.get_offset = (u32)nxt;
        g_fwp.tries      = 0u;
        g_fwp.at_ms      = now_ms + (g_fwp.is_repeater ? FWP_GAP_RPTR_MS : FWP_GAP_COMP_MS);
        fwp_set_progress_status("downloading ", "via lora",
                                    g_fwp.peer_label[0] ? g_fwp.peer_label : "peer",
                                    g_fwp.get_offset, g_fwp.file_len);
        return 1u;
    }
    if (st == FWSHARE_ST_CHANGED) {
        fwp_abort_owned(ota_sess);
        fwp_tags_clear();
        g_fwp.step  = FWP_STEP_QUERY;
        g_fwp.tries = 0u;
        g_fwp.at_ms = now_ms + 5000u;
        fwp_set_status("peer changed file, retrying");
        return 1u;
    }

    fwp_pause(ota_sess, now_ms, "lora get failed");
    return 1u;
}
