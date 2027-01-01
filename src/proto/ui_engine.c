/* ============================================================================
 * MeshCore Shared Freestanding C — Unified Adaptive Russian UI Engine
 * Single layout engine across all 6 hardware display surfaces:
 *   Mode 0: 128x64  SSD1306 OLED (Dual-color Yellow y=0..15 / Blue y=17..63 safe)
 *   Mode 1: 160x80  ST7735  Color IPS TFT RGB565 (Heltec T096, 8x11 base)
 *   Mode 2: 240x135 ST7789  Color IPS TFT RGB565 (Heltec T114, 14px base + 8x11)
 *   Mode 3: 200x200 SSD1681 Square E-Paper (LilyGO T-Echo, 14px bold + 8x11)
 *   Mode 4: 250x122 SSD1680/SSD1682 Wide E-Paper (Wireless Paper / MeshPocket)
 *   Mode 5: 320x240 ILI9342C Native Color IPS TFT RGB565 (M5Stack E22)
 * ============================================================================ */

#include "mc_ui.h"
extern u32 g_app_ble_active __attribute__((weak));
extern u32 g_rptr_ble_en    __attribute__((weak));

static u32 ui_ble_icon_visible(void) {
    const u32 *act = (const u32 *)mc_weak_ptr((void *)&g_app_ble_active);
    if (act) return (*act != 0u) ? 1u : 0u;
    const u32 *en = (const u32 *)mc_weak_ptr((void *)&g_rptr_ble_en);
    if (en) return (*en != 0u) ? 1u : 0u;
    return 1u;
}
#if defined(ROLE_COMPANION)
extern u32  mc_companion_ui_pending_messages(void);
extern void mc_companion_ui_mark_seen(void);
#elif !defined(ROLE_REPEATER)
__attribute__((weak)) u32  mc_companion_ui_pending_messages(void);
__attribute__((weak)) void mc_companion_ui_mark_seen(void);
#endif

/* ============================================================================
 * 1. Per-ISA UiState / UiBtnState Accessors & Button/Intent State Machine
 * ============================================================================ */

static void *g_ui_last_st;
static const NodeState *g_ui_last_node;
static u32 g_ui_last_ms;
static u32 g_ui_ota_err_since_ms;
static u32 g_ui_msg_idx;
static u32 g_ui_msg_last_cnt;
static u32 g_ui_msg_scroll_off;
static u32 g_ui_msg_next_off;
static u8  s_ui_render_ro;

static inline u32 ui_arm_deadline(u32 now_ms, u32 timeout) {
    u32 dl = now_ms + timeout;
    return (dl == 0u) ? 1u : dl;
}
static inline u32 ui_auto_expired(u32 now_ms, u32 lit_until) {
    return (lit_until == 0u || (i32)(now_ms - lit_until) >= 0) ? 1u : 0u;
}
static inline u32 ui_manual_expired(u32 now_ms, u32 lit_until) {
    return (lit_until != 0u && (i32)(now_ms - lit_until) >= 0) ? 1u : 0u;
}
#if !defined(ROLE_REPEATER) && !defined(ROLE_COMPANION)
__attribute__((weak)) u32 g_ui_msg_seen;
#endif
i16 g_ui_noise_dbm;
i16 g_ui_last_rssi;
__attribute__((weak)) extern void app_ui_mark_dirty(void);

/* Canonical McUiState accessors */
static inline u8   ui_get_mode(const void *u) { return ((const McUiState *)u)->mode; }
static inline u8   ui_get_page(const void *u) { return ((const McUiState *)u)->page_idx; }
static inline void ui_set_page(void *u, u8 p) { ((McUiState *)u)->page_idx = p; }
static inline u8   ui_get_waking(const void *u) { return ((const McUiState *)u)->waking; }
static inline void ui_set_waking(void *u, u8 v) { ((McUiState *)u)->waking = v; }
static inline u8   ui_get_unread(const void *u) { return ((const McUiState *)u)->unread; }
#if !defined(ROLE_REPEATER)
static inline void ui_set_unread(void *u, u8 v) { ((McUiState *)u)->unread = v; }
#endif
static inline u32  ui_get_timeout(const void *u) { u32 t = ((const McUiState *)u)->timeout_ms; return t ? t : UI_DEFAULT_TIMEOUT_MS; }
static inline u32  ui_get_lit(const void *u) { return ((const McUiState *)u)->lit_until; }
static inline void ui_set_lit(void *u, u32 v) { ((McUiState *)u)->lit_until = v; }
static inline u32  ui_get_last_press(const void *u) { return ((const McUiState *)u)->last_press; }
static inline void ui_set_last_press(void *u, u32 v) { ((McUiState *)u)->last_press = v; }
static inline u8   ui_get_manoff(const void *u) { return ((const McUiState *)u)->manual_off; }
static inline void ui_set_manoff(void *u, u8 v) { ((McUiState *)u)->manual_off = v; }
static inline u8   ui_get_alert(const void *u) { return ((const McUiState *)u)->alert_code; }

#if !defined(ROLE_COMPANION)
static u32 ui_get_spool_info(const NodeState *node, UiSpoolInfo *out) {
    if (!out) return 0u;
    memset(out, 0, sizeof(*out));
    u32 (*fn)(const NodeState *, UiSpoolInfo *) =
        (u32 (*)(const NodeState *, UiSpoolInfo *))mc_weak_ptr((void *)mc_spool_ui_get_server_info);
    if (fn) return fn(node, out);
    const UiSpoolInfo *gp = (const UiSpoolInfo *)mc_weak_ptr((void *)&g_ui_spool_info);
    if (gp) {
        *out = *gp;
        return (out->enabled != 0u || out->needs_format != 0u) ? 1u : 0u;
    }
    return 0u;
}
#endif

static u32 ui_get_catchup_info(const NodeState *node, UiCatchupInfo *out) {
    if (!out) return 0u;
    memset(out, 0, sizeof(*out));
    u32 (*fn)(const NodeState *, UiCatchupInfo *) =
        (u32 (*)(const NodeState *, UiCatchupInfo *))mc_weak_ptr((void *)mc_spool_ui_get_catchup_info);
    if (fn) return fn(node, out);
    const UiCatchupInfo *gp = (const UiCatchupInfo *)mc_weak_ptr((void *)&g_ui_catchup_info);
    if (gp && gp->active != 0u) {
        *out = *gp;
        return 1u;
    }
    return 0u;
}

static void ui_stop_catchup_action(void) {
    void (*fn)(void) = (void (*)(void))mc_weak_ptr((void *)mc_spool_ui_stop_catchup);
    if (fn) fn();
    UiCatchupInfo *gp = (UiCatchupInfo *)mc_weak_ptr((void *)&g_ui_catchup_info);
    if (gp) gp->active = 0u;
}

#if !defined(ROLE_COMPANION)
static u32 ui_rptr_spool_tab_visible(const NodeState *node) {
    UiSpoolInfo si;
    return ui_get_spool_info(node, &si);
}
#endif

static u32 ui_effective_page_count(const McUiState *s, const NodeState *node, u32 is_comp) {
#if defined(ROLE_COMPANION)
    (void)node;
    (void)is_comp;
    return (s && s->page_count) ? (u32)s->page_count : (u32)UI_COMP_PAGES;
#else
    if (is_comp) {
        return (s && s->page_count) ? (u32)s->page_count : (u32)UI_COMP_PAGES;
    }
    if (ui_rptr_spool_tab_visible(node)) return (u32)UI_RPTR_MAX_PAGES;
    return (s && s->page_count) ? (u32)s->page_count : (u32)UI_RPTR_PAGES;
#endif
}

static inline u8 ui_get_home(const void *u) {
    const McUiState *s = (const McUiState *)u;
    u32 is_comp = (s->role == MC_ADV_TYPE_CHAT) ? 1u : 0u;
    u32 pcnt = ui_effective_page_count(s, g_ui_last_node, is_comp);
    return (s->home_page < pcnt) ? s->home_page : 0u;
}

void mc_ui_init(McUiState *ui, u8 role, u8 page_count) {
    if (!ui) return;
    memset(ui, 0, sizeof(*ui));
    ui->role       = role;
    ui->page_count = page_count;
    ui->timeout_ms = UI_DEFAULT_TIMEOUT_MS;
}

void mc_ui_wake(McUiState *ui, u32 now_ms) {
    if (!ui) return;
    ui->lit_until = ui_arm_deadline(now_ms, ui_get_timeout(ui));
}

void mc_ui_wake_to_home(McUiState *ui, u32 now_ms) {
    if (!ui) return;
    ui->page_idx  = ui_get_home(ui);
    ui->lit_until = ui_arm_deadline(now_ms, ui_get_timeout(ui));
}

void mc_ui_apply_screen_prefs(McUiState *ui, u16 timeout_s, u8 home_page, u32 now_ms) {
    if (!ui) return;
    u32 ms = (timeout_s >= 5u && timeout_s <= 300u) ? ((u32)timeout_s * 1000u) : UI_DEFAULT_TIMEOUT_MS;
    u32 timeout_changed = (ms != ui_get_timeout(ui));
    ui->timeout_ms = ms;
    u32 pcnt = (ui->role == MC_ADV_TYPE_CHAT)
        ? (ui->page_count ? (u32)ui->page_count : (u32)UI_COMP_PAGES)
        : (u32)UI_RPTR_MAX_PAGES;
    u8 hp = (home_page < pcnt) ? home_page : 0u;
    if (ui->home_page != hp) {
        ui->home_page = hp;
        ui->page_idx  = hp;
    }
    if (timeout_changed && now_ms != 0u && ui->mode == UI_MODE_AUTO &&
        mc_ui_is_screen_lit(ui, now_ms)) {
        ui->lit_until = ui_arm_deadline(now_ms, ms);
    }
}

void mc_ui_apply_screen_mode(McUiState *ui, u8 *applied_mode, u8 sm, u32 is_epd, u32 now_ms) {
    if (!ui || !applied_mode || *applied_mode == sm) return;
    *applied_mode = sm;
    if (sm == UI_MODE_OFF) {
        ui->mode      = UI_MODE_OFF;
        ui->lit_until = 0u;
    } else if (sm == UI_MODE_MANUAL) {
        ui->mode       = UI_MODE_MANUAL;
        ui->manual_off = 1u;
        ui->waking     = 0u;
        ui->lit_until  = 0u;
    } else if (is_epd) {
        ui->mode       = UI_MODE_MANUAL;
        ui->manual_off = 0u;
        ui->lit_until  = 0u;
    } else {
        ui->mode       = UI_MODE_AUTO;
        ui->manual_off = 0u;
        ui->waking     = 0u;
        ui->lit_until  = ui_arm_deadline(now_ms, ui_get_timeout(ui));
    }
}

u32 mc_ui_is_screen_lit(const McUiState *ui, u32 now_ms) {
    if (!ui) return 0u;
    if (ui->mode == UI_MODE_OFF) return 0u;
    if (ui->mode == UI_MODE_MANUAL) {
        if (ui->manual_off || ui_manual_expired(now_ms, ui->lit_until)) return 0u;
        return 1u;
    }
    return ui_auto_expired(now_ms, ui->lit_until) ? 0u : 1u;
}

u32 mc_ui_btn_busy(const McUiState *ui) {
    if (!ui) return 0u;
    return (ui->is_down != 0u || ui->clicks != 0u) ? 1u : 0u;
}

u32 mc_ui_btn_event(void *u_ptr, u32 down, u32 now_ms) {
    McUiState *b = (McUiState *)u_ptr;
    if (!b) return UI_INTENT_NONE;
    /* Clear post-release refractory timestamp once idle so u32 wraparound never blocks a press */
    if (!b->is_down && b->clicks == 0u && b->last_up != 0u &&
        (now_ms - b->last_up) >= UI_BTN_DEBOUNCE_MS) {
        b->last_up = 0u;
    }
    if (down) {
        if (!b->is_down) {
            if (b->last_up != 0u && (now_ms - b->last_up) < UI_BTN_DEBOUNCE_MS) {
                return UI_INTENT_NONE;
            }
            b->is_down = 1u;
            b->down_at = now_ms;
            return UI_INTENT_NONE;
        }
        if (!b->long_sent && (now_ms - b->down_at) >= UI_LONG_PRESS_MS) {
            b->long_sent = 1u;
            b->clicks = 0u;
            return UI_INTENT_ACT;
        }
        return UI_INTENT_NONE;
    }
    if (b->is_down) {
        b->is_down = 0u;
        if (b->long_sent) {
            b->long_sent = 0u;
            b->last_up = now_ms ? now_ms : 0xFFFFFFFFu;
            return UI_INTENT_NONE;
        }
        if ((now_ms - b->down_at) < UI_BTN_DEBOUNCE_MS) {
            return UI_INTENT_NONE;
        }
        b->clicks++;
        b->last_up = now_ms ? now_ms : 0xFFFFFFFFu;
        if (b->clicks >= 2u) {
            b->clicks = 0u;
            return UI_INTENT_BACK;
        }
        return UI_INTENT_NONE;
    }
    if (b->clicks == 1u && (now_ms - b->last_up) > UI_MULTI_CLICK_MS) {
        b->clicks = 0u;
        return UI_INTENT_NEXT;
    }
    return UI_INTENT_NONE;
}

u32 mc_ui_on_button(void *ui, u32 intent, u32 role, u32 now_ms) {
    if (!ui || intent == UI_INTENT_NONE) return 0;
    u32 timeout = ui_get_timeout(ui);

    u8 *os = (u8 *)mc_weak_ptr((void *)&g_ui_ota_state);
    if (os && *os != OTA_UI_IDLE) {
        ui_set_last_press(ui, now_ms);
        ui_set_lit(ui, ui_arm_deadline(now_ms, timeout));
        ui_set_waking(ui, 0);
        if (*os == OTA_UI_PROMPT) {
            u8 *dec = (u8 *)mc_weak_ptr((void *)&g_ui_ota_decision);
            if (intent == UI_INTENT_ACT) {
                if (dec) *dec = OTA_DECISION_ACCEPT;
                return UI_ACTION_OTA_ACCEPT;
            }
            if (dec) *dec = OTA_DECISION_REJECT;
            *os = OTA_UI_IDLE;
            return UI_ACTION_OTA_REJECT;
        }
        if (*os == OTA_UI_ERROR) {
            *os = OTA_UI_IDLE;
        }
        return 0;
    }

#if !defined(ROLE_REPEATER)
    if (role == MC_ADV_TYPE_CHAT) {
        UiCatchupInfo ci;
        if (ui_get_catchup_info(g_ui_last_node, &ci) != 0u) {
            ui_set_last_press(ui, now_ms);
            ui_set_lit(ui, ui_arm_deadline(now_ms, timeout));
            ui_set_waking(ui, 0);
            ui_stop_catchup_action();
            return UI_ACTION_CATCHUP_STOP;
        }
    }
#endif

    u32 pcnt = ui_effective_page_count((const McUiState *)ui, g_ui_last_node,
                                       (role == MC_ADV_TYPE_CHAT) ? 1u : 0u);
    u8 mode = ui_get_mode(ui);
    if (mode == UI_MODE_OFF) return 0;
    ui_set_last_press(ui, now_ms);

    if (mode == UI_MODE_AUTO) {
        u32 prev_lit = ui_get_lit(ui);
        ui_set_lit(ui, ui_arm_deadline(now_ms, timeout));
        if (ui_get_waking(ui)) {
            ui_set_waking(ui, 0);
            return 0;
        }
        if (ui_auto_expired(now_ms, prev_lit)) {
            ui_set_page(ui, ui_get_home(ui));
            return 0;
        }
    } else {
        u8 manoff = ui_get_manoff(ui);
        u32 prev_lit = ui_get_lit(ui);
        if ((manoff | prev_lit) != 0) {
            ui_set_manoff(ui, 0);
            ui_set_lit(ui, ui_arm_deadline(now_ms, timeout));
            if (manoff || ui_get_waking(ui) || ui_manual_expired(now_ms, prev_lit)) {
                if (!ui_get_waking(ui)) ui_set_page(ui, ui_get_home(ui));
                ui_set_waking(ui, 0);
                return 0;
            }
        }
    }

    u32 page = ui_get_page(ui);
    if (intent == UI_INTENT_NEXT) {
        page++;
        if (page >= pcnt) page = 0;
        ui_set_page(ui, (u8)page);
        return 0;
    }
    if (intent == UI_INTENT_BACK) {
        page = (page == 0) ? (pcnt - 1u) : (page - 1u);
        ui_set_page(ui, (u8)page);
        return 0;
    }
    if (intent == UI_INTENT_ACT) {
        ((McUiState *)ui)->last_action = (role << 4) | (page + 1u);
        return page + 1u;
    }
    return 0;
}

u32 mc_ui_handle_intent(void *ui, u32 intent, u32 role, u32 now_ms)
    __attribute__((alias("mc_ui_on_button")));

/* ============================================================================
 * 2. Message History, Spooler & Catch-Up Helpers
 * ============================================================================ */

static u32 ui_msg_sync_idx(void) {
    const u32 *mcp = (const u32 *)mc_weak_ptr((void *)&g_ui_msg_count);
    u32 cnt = mcp ? *mcp : 0u;
    if (cnt != g_ui_msg_last_cnt) {
        g_ui_msg_last_cnt = cnt;
        g_ui_msg_idx = 0u;
        g_ui_msg_scroll_off = 0u;
        g_ui_msg_next_off = 0u;
    }
    return cnt;
}

void mc_ui_msg_next(void) {
    ui_msg_sync_idx();
    if (g_ui_msg_next_off != 0u) {
        g_ui_msg_scroll_off = g_ui_msg_next_off;
        g_ui_msg_next_off = 0u;
        return;
    }
    g_ui_msg_scroll_off = 0u;
    g_ui_msg_next_off = 0u;
    const char *f = NULL, *t = NULL;
    u32 ts = 0u;
    u32 avail = ui_get_msg(0u, &f, &t, &ts);
    if (avail > 1u) {
        g_ui_msg_idx++;
        if (g_ui_msg_idx >= avail) g_ui_msg_idx = 0u;
    } else {
        g_ui_msg_idx = 0u;
    }
}

#if !defined(ROLE_REPEATER)
static const char *ui_msg_slice_body(const char *body) {
    if (!body) return "";
    u32 off = g_ui_msg_scroll_off;
    if (off == 0u) return body;
    u32 n = 0u;
    while (body[n] != '\0' && n < off) n++;
    return (n == off && body[n] != '\0') ? (body + off) : body;
}

static u32 ui_cur_msg(const char **out_from, const char **out_text,
                      u32 *out_ts, u32 *out_idx) {
    ui_msg_sync_idx();
    u32 avail = ui_get_msg(g_ui_msg_idx, out_from, out_text, out_ts);
    if (avail == 0u && g_ui_msg_idx != 0u) {
        g_ui_msg_idx = 0u;
        avail = ui_get_msg(0u, out_from, out_text, out_ts);
    }
    if (out_idx) *out_idx = g_ui_msg_idx;
    return avail;
}

static const char *ui_split_channel_sender(const char *from, const char *text,
                                           char *sender_out, u32 sender_cap) {
    sender_out[0] = '\0';
    if (!from || from[0] != '#' || !text) return text ? text : "";
    for (u32 i = 0u; i < 36u && text[i] != '\0'; i++) {
        if (text[i] == ':' && text[i + 1u] == ' ' && i > 0u) {
            u32 n = (i < sender_cap - 1u) ? i : (sender_cap - 1u);
            memcpy(sender_out, text, n);
            sender_out[n] = '\0';
            return text + i + 2u;
        }
        if (text[i] == '\n') break;
    }
    return text;
}
#endif

#if !defined(ROLE_COMPANION)
static void ui_fmt_spool_home_val(char *dst, const UiSpoolInfo *si) {
    if (si->needs_format) {
        ui_fmt_cstr(dst, "\xD0\xA0\xD0\xB0\xD0\xB7\xD0\xBC\xD0\xB5\xD1\x82\xD0\xBA\xD0\xB0!");
        return;
    }
    char *p = ui_fmt_cstr(dst, si->public_mode ? "\xD0\x9E\xD1\x82\xD0\xBA\xD1\x80 (" : "ACL (");
    p = ui_fmt_u32(p, (u32)si->dm_cnt + (u32)si->grp_cnt);
    ui_fmt_chr(p, ')');
}
#endif

static void ui_catchup_progress(const UiCatchupInfo *ci, u32 *done_out, u32 *total_out) {
    u32 done = ci->rx_items;
    u32 total = ci->snap_total;
    if (total < done + (u32)ci->snap_rem) total = done + (u32)ci->snap_rem;
    if (total == 0u) {
        total = 8u;
        done  = ((u32)ci->page_seq & 7u) + 1u;
    }
    *done_out  = done;
    *total_out = total;
}

static void ui_fmt_catchup_lines(const UiCatchupInfo *ci, u32 compact_pg,
                                 const char **st_out, char *pg_buf,
                                 char *cnt_buf, char *cnt_short, const char **peer_out) {
    *st_out = ci->paused_queue
        ? "\xD0\x9F\xD0\xB0\xD1\x83\xD0\xB7\xD0\xB0 \xD0\xBE\xD1\x87\xD0\xB5\xD1\x80\xD0\xB5\xD0\xB4\xD0\xB8"
        : "\xD0\x97\xD0\xB0\xD0\xB3\xD1\x80\xD1\x83\xD0\xB7\xD0\xBA\xD0\xB0...";
    char *p = ui_fmt_cstr(pg_buf, compact_pg ? "\xD1\x81\xD1\x82\xD1\x80." : "\xD1\x81\xD1\x82\xD1\x80. ");
    ui_fmt_u32(p, ci->page_seq ? (u32)ci->page_seq : 1u);

    p = ui_fmt_chr(cnt_buf, '+');
    p = ui_fmt_u32(p, (u32)ci->rx_items);
    p = ui_fmt_cstr(p, " \xD1\x81\xD0\xBE\xD0\xBE\xD0\xB1\xD1\x89.");
    if (ci->history_gap) ui_fmt_cstr(p, " !");

    p = ui_fmt_chr(cnt_short, '+');
    ui_fmt_u32(p, (u32)ci->rx_items);

    *peer_out = (ci->peer_name[0] != '\0') ? ci->peer_name
                                           : "\xD0\xA1\xD0\xBF\xD1\x83\xD0\xBB\xD0\xB5\xD1\x80";
}

/* ============================================================================
 * 3. Unified Adaptive Layout Primitives (UiMetrics + UiFlow)
 * ============================================================================ */

#define ST_5X7  ((UiStyle){ UI_FONT_5X7,  1u })
#define ST_MED  ((UiStyle){ UI_FONT_8X11, 1u })
#define ST_14   ((UiStyle){ UI_FONT_5X7,  2u })
#define ST_21   ((UiStyle){ UI_FONT_5X7,  3u })
#define ST_28   ((UiStyle){ UI_FONT_5X7,  4u })
#define ST_35   ((UiStyle){ UI_FONT_5X7,  5u })
#define ST_42   ((UiStyle){ UI_FONT_5X7,  6u })

typedef struct {
    u16     w;
    u16     h;
    u16     stride;
    u8      flags;    /* CV_F_RGB565 | CV_F_EPD */
    u8      hdr_h;
    u8      pad_x;
    u8      pad_y;
    u8      row_gap;
    u8      pill_h;
    u8      ble_big;
    u8      _pad;
    UiStyle st_hdr;
    UiStyle st_title;
    UiStyle st_body;
    UiStyle st_sub;
    UiStyle st_hero;
} UiMetrics;

#if defined(UI_FIXED_MODE)
static const UiMetrics k_ui_metric_fixed =
#if UI_FIXED_MODE == 0u
    { 128u,  64u,   0u, 0u,          13u,  1u, 1u, 2u, 11u, 0u, 0u, ST_5X7, ST_5X7, ST_5X7, ST_5X7, ST_14 };
#elif UI_FIXED_MODE == 1u
    { 160u,  80u, 320u, CV_F_RGB565, 14u,  4u, 2u, 2u, 16u, 0u, 0u, ST_MED, ST_MED, ST_MED, ST_5X7, ST_14 };
#elif UI_FIXED_MODE == 2u
    { 240u, 135u, 480u, CV_F_RGB565, 22u,  6u, 4u, 3u, 22u, 1u, 0u, ST_14,  ST_14,  ST_14,  ST_MED, ST_21 };
#elif UI_FIXED_MODE == 3u
    { 200u, 200u,  25u, CV_F_EPD,    22u,  7u, 5u, 5u, 24u, 1u, 0u, ST_14,  ST_14,  ST_14,  ST_MED, ST_21 };
#elif UI_FIXED_MODE == 4u
    { 250u, 122u,  32u, CV_F_EPD,    20u,  4u, 3u, 3u, 22u, 1u, 0u, ST_14,  ST_14,  ST_14,  ST_MED, ST_21 };
#else
    { 320u, 240u, 640u, CV_F_RGB565, 26u, 10u, 6u, 5u, 26u, 1u, 0u, ST_14,  ST_21,  ST_14,  ST_MED, ST_21 };
#endif
#else
static const UiMetrics k_ui_metrics[6] = {
    /* 0: OLED 128x64 (Dual-color Yellow y=0..15 / Blue y=17..63 safe!) */
    { 128u,  64u,   0u, 0u,          13u,  1u, 1u, 2u, 11u, 0u, 0u, ST_5X7, ST_5X7, ST_5X7, ST_5X7, ST_14 },
    /* 1: T096 160x80 Color IPS TFT (new 8x11 base) */
    { 160u,  80u, 320u, CV_F_RGB565, 14u,  4u, 2u, 2u, 16u, 0u, 0u, ST_MED, ST_MED, ST_MED, ST_5X7, ST_14 },
    /* 2: T114 240x135 Color IPS TFT (14px base + 8x11 secondary) */
    { 240u, 135u, 480u, CV_F_RGB565, 22u,  6u, 4u, 3u, 22u, 1u, 0u, ST_14,  ST_14,  ST_14,  ST_MED, ST_21 },
    /* 3: T-Echo 200x200 Square E-Paper (14px bold + 8x11 secondary) */
    { 200u, 200u,  25u, CV_F_EPD,    22u,  7u, 5u, 5u, 24u, 1u, 0u, ST_14,  ST_14,  ST_14,  ST_MED, ST_21 },
    /* 4: Wireless Paper / MeshPocket 250x122 Wide E-Paper */
    { 250u, 122u,  32u, CV_F_EPD,    20u,  4u, 3u, 3u, 22u, 1u, 0u, ST_14,  ST_14,  ST_14,  ST_MED, ST_21 },
    /* 5: M5Stack E22 320x240 Native Color IPS TFT */
    { 320u, 240u, 640u, CV_F_RGB565, 26u, 10u, 6u, 5u, 26u, 1u, 0u, ST_14,  ST_21,  ST_14,  ST_MED, ST_21 }
};
#endif

typedef struct {
    CvCtx           *cv;
#if !defined(UI_FIXED_MODE)
    const UiMetrics *m;
#endif
    i32              x0;
    i32              x1;
    i32              y;
    i32              y_bot;
} UiFlow;

typedef struct {
    u8          stacked;
    UiStyle     lst;
    UiStyle     vst;
    i32         h;
    const char *lbl;
} UiKvPlan;

#if defined(UI_FIXED_MODE)
static inline const UiMetrics *fl_metrics(const UiFlow *fl) {
    (void)fl;
    return &k_ui_metric_fixed;
}
static inline u8 fl_mode(const UiFlow *fl) {
    (void)fl;
    return (u8)UI_FIXED_MODE;
}
#else
static inline const UiMetrics *fl_metrics(const UiFlow *fl) { return fl->m; }
static inline u8 fl_mode(const UiFlow *fl)                  { return fl->cv->mode; }
#endif

static inline i32 fl_avail_w(const UiFlow *fl) { return fl->x1 - fl->x0; }
static inline i32 fl_avail_h(const UiFlow *fl) {
    i32 h = (fl->y_bot > fl->y) ? (fl->y_bot - fl->y) : 0;
#if defined(UI_FIXED_MODE)
    /* Bound by physical surface height so -Oz folds tall-screen branches on compact panels. */
    i32 max_h = (i32)k_ui_metric_fixed.h - (i32)k_ui_metric_fixed.hdr_h;
    if (h > max_h) h = max_h;
#endif
    return h;
}
static inline u32 fl_is_color(const UiFlow *fl) { return (fl_metrics(fl)->flags & CV_F_RGB565) ? 1u : 0u; }
static inline u32 fl_is_epd(const UiFlow *fl)   { return (fl_metrics(fl)->flags & CV_F_EPD) ? 1u : 0u; }

static inline UiStyle fl_fit_style(const char *s, i32 max_w, UiStyle pref, UiStyle fallback) {
    if (pref.font == fallback.font && pref.scale == fallback.scale) return pref;
    if (max_w > 0 && (i32)ui_cv_utf8_width_st(s, pref) <= max_w) return pref;
    return fallback;
}

static __attribute__((noinline)) void fl_put_trunc(CvCtx *cv, UiStyle st, i32 x, i32 y,
                                                   const char *s, u32 col) {
    ui_cv_set_style(cv, st);
    ui_cv_text_col_trunc(cv, x, y, s, col);
}

static __attribute__((noinline)) void fl_put_center(CvCtx *cv, UiStyle st, i32 cx, i32 y,
                                                    const char *s, u32 col) {
    ui_cv_set_style(cv, st);
    ui_cv_center_col(cv, cx, y, s, col);
}

static __attribute__((noinline)) void fl_draw_trunc_lim(CvCtx *cv, i32 x, i32 y, i32 lim,
                                                        const char *s, u32 col) {
    cv->xmax = (u16)((lim > x) ? lim : x);
    ui_cv_text_col_trunc(cv, x, y, s, col);
    cv->xmax = cv->w;
}

static __attribute__((noinline)) void fl_draw_lr(CvCtx *cv, i32 x0, i32 x1, i32 y,
                                                 const char *lhs, u32 lcol,
                                                 const char *rhs, u32 rcol, i32 gap) {
    UiStyle st = ui_cv_get_style(cv);
    ui_cv_right_col(cv, x1, y, rhs, rcol);
    i32 lim = x1 - (i32)ui_cv_utf8_width_st(rhs, st) - gap;
    fl_draw_trunc_lim(cv, x0, y, lim, lhs, lcol);
}

static void fl_divider(const UiFlow *fl, i32 y) {
    CvCtx *cv = fl->cv;
    if (fl_is_epd(fl)) {
        ui_cv_hline(cv, fl->x0, fl->x1, y, cv->fg);
        ui_cv_hline(cv, fl->x0, fl->x1, y + 1, cv->fg);
    } else {
        ui_cv_hline(cv, fl->x0, fl->x1, y, fl_is_color(fl) ? cv->cardbd : cv->fg);
    }
}

static void fl_reserve_pill(UiFlow *fl, const char *label, UiStyle pref_st) {
    const UiMetrics *m = fl_metrics(fl);
    i32 py = fl->y_bot - (i32)m->pill_h;
    i32 max_tw = fl_avail_w(fl) - ((ui_style_cap_h(pref_st) >= 12u) ? 30 : 18);
    UiStyle st = fl_fit_style(label, max_tw, pref_st, m->st_sub);
    ui_cv_set_style(fl->cv, st);
    ui_cv_hold_pill(fl->cv, fl->x0, py, (i32)m->pill_h, label);
    fl->y_bot = py - (i32)m->pad_y;
}

static void fl_kv_measure(const UiFlow *fl, i32 max_w,
                          const char *lbl_full, const char *lbl_short,
                          const char *val, u32 allow_stack, UiKvPlan *out) {
    const UiMetrics *m = fl_metrics(fl);
    i32 gap = (ui_style_cap_h(m->st_body) >= 12u) ? 8 : 5;
    i32 vw_b = (i32)ui_cv_utf8_width_st(val, m->st_body);

    if ((i32)ui_cv_utf8_width_st(lbl_full, m->st_body) + gap + vw_b <= max_w) {
        out->stacked = 0u; out->lst = m->st_body; out->vst = m->st_body;
        out->h = (i32)ui_style_cell_h(m->st_body); out->lbl = lbl_full;
        return;
    }
    if (lbl_short && (i32)ui_cv_utf8_width_st(lbl_short, m->st_body) + gap + vw_b <= max_w) {
        out->stacked = 0u; out->lst = m->st_body; out->vst = m->st_body;
        out->h = (i32)ui_style_cell_h(m->st_body); out->lbl = lbl_short;
        return;
    }
#if !(defined(UI_FIXED_MODE) && (UI_FIXED_MODE == 0u || UI_FIXED_MODE == 1u))
    if (allow_stack && vw_b <= max_w) {
        out->stacked = 1u; out->lst = m->st_sub; out->vst = m->st_body;
        out->h = (i32)ui_style_cap_h(m->st_sub) + 4 + (i32)ui_style_cap_h(m->st_body);
        out->lbl = lbl_full;
        return;
    }
#else
    (void)allow_stack;
#endif
    i32 vw_s = (i32)ui_cv_utf8_width_st(val, m->st_sub);
    const char *lbl_s = lbl_full;
    if (lbl_short && (i32)ui_cv_utf8_width_st(lbl_full, m->st_sub) + 5 + vw_s > max_w) {
        lbl_s = lbl_short;
    }
    out->stacked = 0u; out->lst = m->st_sub; out->vst = m->st_sub;
    out->h = (i32)ui_style_cell_h(m->st_sub); out->lbl = lbl_s;
}

static i32 fl_draw_kv(const UiFlow *fl, i32 x0, i32 x1, i32 y,
                      const char *lbl_full, const char *lbl_short,
                      const char *val, u32 allow_stack, u32 val_col) {
    CvCtx *cv = fl->cv;
    UiKvPlan pl;
    fl_kv_measure(fl, x1 - x0, lbl_full, lbl_short, val, allow_stack, &pl);
#if !(defined(UI_FIXED_MODE) && (UI_FIXED_MODE == 0u || UI_FIXED_MODE == 1u))
    if (pl.stacked) {
        ui_cv_set_style(cv, pl.lst);
        cv->xmax = (u16)x1;
        ui_cv_text_col_trunc(cv, x0, y, pl.lbl, cv->dim);
        ui_cv_set_style(cv, pl.vst);
        ui_cv_text_col_trunc(cv, x0, y + (i32)ui_style_cap_h(pl.lst) + 4, val, val_col);
        cv->xmax = cv->w;
    } else
#endif
    {
        ui_cv_set_style(cv, pl.vst);
        ui_cv_right_col(cv, x1, y, val, val_col);
        i32 vw = (i32)ui_cv_utf8_width_st(val, pl.vst);
        ui_cv_set_style(cv, pl.lst);
        fl_draw_trunc_lim(cv, x0, y, x1 - vw - 5, pl.lbl, cv->dim);
    }
    return pl.h;
}

static void fl_draw_header(UiFlow *fl, const NodeState *node, u32 is_comp, u32 page, u32 pcnt) {
    CvCtx *cv = fl->cv;
    const UiMetrics *m = fl_metrics(fl);
    char vbuf[24];
    u16 batt = node->batt_mv;
    const char *title = ui_resolve_title(node, is_comp, page);
    u32 show_ble = (is_comp && page < UI_PAGE_OTA_STATUS && ui_ble_icon_visible()) ? 1u : 0u;

    fl->x0 = (i32)m->pad_x;
    fl->x1 = (i32)m->w - (i32)m->pad_x;
    fl->y_bot = (i32)m->h - (i32)m->pad_y;

    if (fl_mode(fl) == 0u) {
        /* OLED 128x64: Header + divider + tab bar strictly in y=0..15 (100% YELLOW on dual-color OLED).
         * Body begins cleanly at y=17 (100% BLUE on dual-color OLED, zero color-split artifacts!). */
        i32 rx = (i32)m->w - 1;
        ui_cv_set_style(cv, ST_5X7);
        if (batt) {
            ui_fmt_volts(vbuf, batt, 0u);
            ui_cv_right_col(cv, rx, 3, vbuf, cv->fg);
            rx -= (i32)ui_cv_utf8_width_st(vbuf, ST_5X7) + 3;
        }
        if (show_ble) {
            ui_cv_icon_ble(cv, rx - 7, 2, 0u);
            rx -= 9;
        }
        fl_draw_trunc_lim(cv, 1, 3, rx, title, cv->fg);

        ui_cv_hline(cv, 0, 128, 13, 1u);
        if (page < UI_PAGE_OTA_STATUS) {
            i32 x0 = (i32)mc_udiv32(page << 7, pcnt);
            i32 x1 = (i32)mc_udiv32((page + 1u) << 7, pcnt);
            ui_cv_hline(cv, x0, x1, 14, 1u);
            ui_cv_hline(cv, x0, x1, 15, 1u);
        } else {
            ui_cv_hline(cv, 0, 128, 14, 1u);
        }
        fl->y = 17;
        return;
    }

    i32 W = (i32)m->w;
    if (fl_is_color(fl)) ui_cv_fill_rect(cv, 0, 0, W, (i32)m->hdr_h, COL_TFT_HDR);
    u32 dcol = fl_is_color(fl) ? COL_TFT_CARDBD : cv->fg;
    ui_cv_hline(cv, 0, W, (i32)m->hdr_h, dcol);
    if (m->hdr_h >= 20u) ui_cv_hline(cv, 0, W, (i32)m->hdr_h + 1, dcol);

    i32 bar_y = (i32)m->hdr_h + ((m->hdr_h >= 20u) ? 2 : 1);
    i32 bx0 = (page < UI_PAGE_OTA_STATUS) ? (i32)mc_udiv32(page * (u32)W, pcnt) : 0;
    i32 bx1 = (page < UI_PAGE_OTA_STATUS) ? (i32)mc_udiv32((page + 1u) * (u32)W, pcnt) : W;
    ui_cv_hline(cv, bx0, bx1, bar_y, cv->acc);
    ui_cv_hline(cv, bx0, bx1, bar_y + 1, cv->acc);

    i32 rx = W - (i32)m->pad_x;
    i32 ty = ((i32)m->hdr_h - (i32)ui_style_cap_h(m->st_hdr)) >> 1;
    ui_cv_set_style(cv, m->st_hdr);
    if (batt) {
        ui_fmt_volts(vbuf, batt, 0u);
        ui_cv_right_col(cv, rx, ty, vbuf, cv->fg);
        rx -= (i32)ui_cv_utf8_width_st(vbuf, m->st_hdr) + (m->ble_big ? 6 : 4);
    }
    if (show_ble) {
        i32 bw = m->ble_big ? 14 : 7;
        i32 bh = m->ble_big ? 16 : 9;
        ui_cv_icon_ble(cv, rx - bw, ((i32)m->hdr_h - bh) >> 1, m->ble_big);
        rx -= bw + (m->ble_big ? 6 : 4);
    }
    fl_draw_trunc_lim(cv, fl->x0, ty, rx, title, cv->fg);

    fl->y = bar_y + 2 + (i32)m->pad_y;
}

/* ============================================================================
 * 4. Unified Adaptive Screen Renderers (One Implementation for All 6 Surfaces)
 * ============================================================================ */

static void draw_scr_poweroff(UiFlow *fl) {
    CvCtx *cv = fl->cv;
    const UiMetrics *m = fl_metrics(fl);
    const char *s1 = "\xD0\x9F\xD0\xB8\xD1\x82\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 \xD0\xB2\xD1\x8B\xD0\xBA\xD0\xBB.";
    const char *s2 = "\xD0\x9D\xD0\xB0\xD0\xB6\xD0\xBC. \xD0\xB4\xD0\xBB\xD1\x8F \xD0\xB2\xD0\xBA\xD0\xBB.";
    i32 cx = (i32)(m->w >> 1);
    i32 cy = (fl->y + fl->y_bot) >> 1;
    UiStyle st1 = fl_fit_style(s1, fl_avail_w(fl), m->st_title, m->st_body);
    UiStyle st2 = fl_fit_style(s2, fl_avail_w(fl), (m->h >= 180u) ? m->st_body : m->st_sub, m->st_sub);
    i32 gap = (m->h >= 120u) ? 10 : 6;
    i32 y0 = cy - (((i32)ui_style_cap_h(st1) + gap + (i32)ui_style_cap_h(st2)) >> 1);
    fl_put_center(cv, st1, cx, y0, s1, cv->acc);
    fl_put_center(cv, st2, cx, y0 + (i32)ui_style_cap_h(st1) + gap, s2, cv->dim);
}

static void draw_scr_catchup(UiFlow *fl, const NodeState *node) {
    CvCtx *cv = fl->cv;
    const UiMetrics *m = fl_metrics(fl);
    char b_cnt[40], b_cnt_s[16], b_pg[24];
    UiCatchupInfo ci;
    ui_get_catchup_info(node, &ci);
    const char *st = NULL, *peer = NULL;
    u32 done = 0u, total = 0u;
    ui_catchup_progress(&ci, &done, &total);
    u32 compact_pg = (m->w < 220u && fl_is_epd(fl)) ? 1u : 0u;
    ui_fmt_catchup_lines(&ci, compact_pg, &st, b_pg, b_cnt, b_cnt_s, &peer);

    i32 y = fl->y + ((m->h >= 125u) ? 1 : 0);
    i32 aw = fl_avail_w(fl);
    UiStyle st_t = ((i32)ui_cv_utf8_width_st(st, m->st_body) + 6 +
                    (i32)ui_cv_utf8_width_st(b_pg, m->st_body) <= aw) ? m->st_body : m->st_sub;
    ui_cv_set_style(cv, st_t);
    fl_draw_lr(cv, fl->x0, fl->x1, y, st, cv->acc, b_pg, cv->fg, 6);
    y += (i32)ui_style_cap_h(st_t) + ((m->h >= 120u) ? 6 : 3);

    i32 bar_h = (m->h >= 170u) ? 16 : ((m->h >= 115u) ? 14 : 9);
    ui_cv_progress(cv, fl->x0, y, aw, bar_h, done, total);
    y += bar_h + ((m->h >= 120u) ? 7 : 3);

    i32 rh = fl_draw_kv(fl, fl->x0, fl->x1, y, b_cnt, b_cnt_s, peer, 0u, cv->fg);
    y += rh + ((m->h >= 120u) ? 5 : 2);

    const char *s_stop_l = "\xD0\x9D\xD0\xB0\xD0\xB6\xD0\xBC: \xD0\xA1\xD1\x82\xD0\xBE\xD0\xBF";
    const char *s_stop_s = "\xD0\xA1\xD1\x82\xD0\xBE\xD0\xBF";
    const char *s_gap = ci.history_gap
        ? "\xD0\xA0\xD0\xB0\xD0\xB7\xD1\x80\xD1\x8B\xD0\xB2 \xD0\xB8\xD1\x81\xD1\x82\xD0\xBE\xD1\x80\xD0\xB8\xD0\xB8"
        : "";
    UiKvPlan bp;
    fl_kv_measure(fl, aw, s_stop_l, s_stop_s, s_gap, 0u, &bp);
    if (fl->y_bot - y >= bp.h) {
        u32 gcol = fl_is_color(fl) ? COL_TFT_AMBER : cv->fg;
        if (ci.history_gap) {
            fl_draw_kv(fl, fl->x0, fl->x1, fl->y_bot - bp.h, s_stop_l, s_stop_s, s_gap, 0u, gcol);
        } else {
            fl_put_trunc(cv, bp.lst, fl->x0, fl->y_bot - bp.h, s_stop_l, cv->dim);
        }
    }
}

static void draw_scr_ota_prompt(UiFlow *fl, u32 ota_state) {
    CvCtx *cv = fl->cv;
    const UiMetrics *m = fl_metrics(fl);
    char b_rhs[48];
    u32 done = 0u, total = 0u;
    const char *ver = NULL;
    ui_ota_info(ota_state, &done, &total, &ver);

    fl_reserve_pill(fl, "\xD0\xA3\xD0\xB4\xD0\xB5\xD1\x80\xD0\xB6: \xD0\x9F\xD1\x80\xD0\xB8\xD0\xBD\xD1\x8F\xD1\x82\xD1\x8C", m->st_body);

    char *p = b_rhs;
    *p = '\0';
    const u8 *sp = (const u8 *)mc_weak_ptr((void *)g_ui_ota_src);
    if (sp && sp[0] && m->w >= 160u) {
        p = ui_fmt_cstr(p, (const char *)sp);
        if (total != 0u) p = ui_fmt_cstr(p, " \xC2\xB7 ");
    }
    if (total != 0u) {
        p = ui_fmt_u32(p, total >> 10);
        ui_fmt_cstr(p, " \xD0\x9A\xD0\x91");
    } else if (sp && sp[0]) {
        ui_fmt_cstr(p, (const char *)sp);
    }

    i32 y = fl->y + ((m->h >= 125u) ? 1 : 0);
    i32 aw = fl_avail_w(fl);
    UiStyle st_v = fl_fit_style(ver, aw >> 1, m->st_title, m->st_body);
    UiStyle st_s = ((i32)ui_cv_utf8_width_st(ver, st_v) + 8 +
                    (i32)ui_cv_utf8_width_st(b_rhs, m->st_body) <= aw) ? m->st_body : m->st_sub;
    ui_cv_set_style(cv, st_s);
    i32 rh_y = y + (((i32)ui_style_cap_h(st_v) > (i32)ui_style_cap_h(st_s))
                    ? ((i32)ui_style_cap_h(st_v) - (i32)ui_style_cap_h(st_s)) : 0);
    ui_cv_right_col(cv, fl->x1, rh_y, b_rhs, cv->fg);
    i32 vlim = fl->x1 - (i32)ui_cv_utf8_width_st(b_rhs, st_s) - 6;
    ui_cv_set_style(cv, st_v);
    fl_draw_trunc_lim(cv, fl->x0, y, vlim, ver, cv->acc);
    y += (i32)ui_style_cap_h(st_v) + ((m->h >= 120u) ? 5 : 2);

    if (m->h >= 120u) {
        fl_divider(fl, y);
        y += 5;
    }

    i32 rem_h = fl->y_bot - y;
    u32 can_stack = (rem_h >= (i32)ui_style_cap_h(m->st_sub) + 4 +
                     (i32)ui_style_cap_h(m->st_body) + (i32)ui_style_cap_h(m->st_sub) + 18) ? 1u : 0u;
    i32 rh = fl_draw_kv(fl, fl->x0, fl->x1, y,
                        "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F",
                        "\xD0\x92\xD0\xB5\xD1\x80\xD1\x81\xD0\xB8\xD1\x8F",
                        OMMESH_FW_VER, can_stack, cv->fg);
    y += rh + ((m->h >= 120u) ? 5 : 2);

    if (m->h >= 110u && fl->y_bot - y >= (i32)ui_style_cap_h(m->st_body) + (i32)ui_style_cap_h(m->st_sub) + 14) {
        const char *q = "\xD0\xA3\xD1\x81\xD1\x82\xD0\xB0\xD0\xBD\xD0\xBE\xD0\xB2\xD0\xB8\xD1\x82\xD1\x8C \xD0\xBE\xD0\xB1\xD0\xBD\xD0\xBE\xD0\xB2\xD0\xBB\xD0\xB5\xD0\xBD\xD0\xB8\xD0\xB5?";
        UiStyle st_q = fl_fit_style(q, aw, m->st_body, m->st_sub);
        fl_put_trunc(cv, st_q, fl->x0, y + 2, q, cv->fg);
        y += (i32)ui_style_cap_h(st_q) + 8;
    }

    if (fl->y_bot - y >= (i32)ui_style_cap_h(m->st_sub) + 1) {
        const char *hint = "\xD0\x9D\xD0\xB0\xD0\xB6\xD0\xBC: \xD0\x9E\xD1\x82\xD0\xBC\xD0\xB5\xD0\xBD\xD0\xB0";
        UiStyle pref_h = (fl_is_epd(fl) && (fl->y_bot - y >= (i32)ui_style_cap_h(m->st_body) + 4))
            ? m->st_body : m->st_sub;
        UiStyle st_h = fl_fit_style(hint, aw, pref_h, m->st_sub);
        fl_put_trunc(cv, st_h, fl->x0, fl->y_bot - (i32)ui_style_cap_h(st_h) - 2, hint, cv->dim);
    }
}

static void draw_scr_ble_pin(UiFlow *fl) {
    CvCtx *cv = fl->cv;
    const UiMetrics *m = fl_metrics(fl);
    char b_pin[16];
    i32 cx = (i32)(m->w >> 1);
    i32 y = fl->y + ((m->h >= 120u) ? 6 : 2);
    i32 bw = m->ble_big ? 14 : 7;
    i32 bh = m->ble_big ? 16 : 9;
    const char *lbl = "\xD0\x9A\xD0\xBE\xD0\xB4 \xD1\x81\xD0\xBE\xD0\xBF\xD1\x80\xD1\x8F\xD0\xB6\xD0\xB5\xD0\xBD\xD0\xB8\xD1\x8F";
    UiStyle st_l = fl_fit_style(lbl, fl_avail_w(fl) - bw - 8,
                                (m->h >= 160u) ? m->st_body : m->st_sub, m->st_sub);
    i32 tw = bw + 6 + (i32)ui_cv_utf8_width_st(lbl, st_l);
    i32 x0 = cx - (tw >> 1);
    if (x0 < fl->x0) x0 = fl->x0;
    ui_cv_icon_ble(cv, x0, y, m->ble_big);
    fl_put_trunc(cv, st_l, x0 + bw + 6, y + ((bh - (i32)ui_style_cap_h(st_l)) >> 1), lbl, cv->dim);

    i32 row_h = (bh > (i32)ui_style_cap_h(st_l)) ? bh : (i32)ui_style_cap_h(st_l);
    i32 y_pin = y + row_h + ((m->h >= 120u) ? 10 : 5);
    ui_fmt_ble_pin6(b_pin);
    i32 aw = fl_avail_w(fl);
    i32 rem = fl->y_bot - y_pin;
    UiStyle st_p = ST_14;
    if ((i32)ui_cv_utf8_width_st(b_pin, ST_28) <= aw && rem >= 30)      st_p = ST_28;
    else if ((i32)ui_cv_utf8_width_st(b_pin, ST_21) <= aw && rem >= 22) st_p = ST_21;
    i32 py = y_pin + ((rem > (i32)ui_style_cap_h(st_p)) ? ((rem - (i32)ui_style_cap_h(st_p)) >> 1) : 0);
    fl_put_center(cv, st_p, cx, py, b_pin, cv->acc);
}

static void draw_scr_ota_status(UiFlow *fl, u32 ota_state) {
    CvCtx *cv = fl->cv;
    const UiMetrics *m = fl_metrics(fl);
    char b_kb[32], b_rhs[24];
    u32 done = 0u, total = 0u;
    const char *ver = NULL;
    const char *st_txt = ui_ota_info(ota_state, &done, &total, &ver);
    if (ota_state == OTA_UI_READY && m->w < 220u) {
        st_txt = "\xD0\x9F\xD0\xB5\xD1\x80\xD0\xB5\xD0\xB7\xD0\xB0\xD0\xBF\xD1\x83\xD1\x81\xD0\xBA";
    } else if (ota_state == OTA_UI_ERROR && m->w < 220u && fl_is_epd(fl)) {
        st_txt = "\xD0\x9E\xD1\x88\xD0\xB8\xD0\xB1\xD0\xBA\xD0\xB0";
    }
    ui_fmt_ota_right(b_rhs, ota_state, done, total);

    i32 y = fl->y + ((m->h >= 125u) ? 1 : 0);
    i32 aw = fl_avail_w(fl);
    i32 gap_t = (ui_style_cap_h(m->st_title) >= 18u) ? 14 : 10;
    i32 gap_b = (ui_style_cap_h(m->st_body) >= 12u) ? 10 : 6;
    UiStyle st_top = m->st_sub;
    if ((m->st_title.font != m->st_body.font || m->st_title.scale != m->st_body.scale) &&
        (i32)ui_cv_utf8_width_st(st_txt, m->st_title) + gap_t +
        (i32)ui_cv_utf8_width_st(b_rhs, m->st_title) <= aw) {
        st_top = m->st_title;
    } else if ((i32)ui_cv_utf8_width_st(st_txt, m->st_body) + gap_b +
               (i32)ui_cv_utf8_width_st(b_rhs, m->st_body) <= aw) {
        st_top = m->st_body;
    }
    ui_cv_set_style(cv, st_top);
    fl_draw_lr(cv, fl->x0, fl->x1, y, st_txt, cv->acc, b_rhs, cv->fg, 6);
    y += (i32)ui_style_cap_h(st_top) + ((m->h >= 120u) ? 6 : 3);

    i32 bar_h = (m->h >= 200u) ? 18 : ((m->h >= 115u) ? 14 : 9);
    ui_cv_progress(cv, fl->x0, y, aw, bar_h, done, total);
    y += bar_h + ((m->h >= 120u) ? 6 : 3);

    char *p = ui_fmt_u32(b_kb, done >> 10);
    p = ui_fmt_cstr(p, " / ");
    p = ui_fmt_u32(p, total >> 10);
    ui_fmt_cstr(p, " \xD0\x9A\xD0\x91");
    i32 rh = fl_draw_kv(fl, fl->x0, fl->x1, y, b_kb, b_kb, ver, 0u, cv->fg);
    y += rh + ((m->h >= 120u) ? 4 : 2);

    i32 rem_h = fl->y_bot - y;
    u32 can_stack = (m->h >= 180u && rem_h >= (i32)ui_style_cap_h(m->st_sub) + 4 +
                     (i32)ui_style_cap_h(m->st_body) + 24) ? 1u : 0u;
    if (rem_h >= (i32)ui_style_cap_h(m->st_sub)) {
        rh = fl_draw_kv(fl, fl->x0, fl->x1, y,
                        "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F",
                        "\xD0\x92\xD0\xB5\xD1\x80\xD1\x81\xD0\xB8\xD1\x8F",
                        OMMESH_FW_VER, can_stack, cv->fg);
        y += rh + ((m->h >= 170u) ? 6 : 4);
    }

    if (m->h >= 130u && fl->y_bot - y >= (i32)ui_style_cap_h(m->st_body) + 2) {
        const u8 *sp = (const u8 *)mc_weak_ptr((void *)g_ui_ota_src);
        if (sp && sp[0]) {
            fl_draw_kv(fl, fl->x0, fl->x1, y, "\xD0\x9A\xD0\xB0\xD0\xBD\xD0\xB0\xD0\xBB",
                       "\xD0\x9A\xD0\xB0\xD0\xBD\xD0\xB0\xD0\xBB", (const char *)sp, 0u, cv->fg);
        }
    }
}

static void draw_scr_neighbors(UiFlow *fl, const NodeState *node, u32 is_comp) {
    CvCtx *cv = fl->cv;
    const UiMetrics *m = fl_metrics(fl);
    u8 nidx[8];
    char b_l[40], b_rf[32], b_rs[24];
    u32 total = ui_collect_neighbors(node, nidx, 8u);
    if (total == 0u) {
        UiStyle st = (m->h >= 115u) ? m->st_body : m->st_sub;
        i32 cy = (fl->y + fl->y_bot - (i32)ui_style_cap_h(st)) >> 1;
        fl_put_center(cv, st, (i32)(m->w >> 1), cy, "\xD0\x9F\xD1\x83\xD1\x81\xD1\x82\xD0\xBE", cv->dim);
        return;
    }

    i32 y = fl->y;
    i32 aw = fl_avail_w(fl);
    i32 ah = fl_avail_h(fl);
    UiStyle st = m->st_body;
    i32 pitch = (i32)ui_style_cap_h(st) +
        ((m->h >= 170u) ? 8 : ((m->h >= 110u) ? 6 : ((m->h >= 75u) ? 5 : 4)));
    if (mc_udiv32((u32)ah, (u32)pitch) < 3u &&
        (st.font != m->st_sub.font || st.scale != m->st_sub.scale)) {
        st = m->st_sub;
        pitch = (i32)ui_style_cap_h(st) + 4;
    }
    u32 max_rows = mc_udiv32((u32)(ah + 4), (u32)pitch);
    if (max_rows == 0u) max_rows = 1u;
    if (max_rows > 8u) max_rows = 8u;
    u32 has_more = (total > max_rows) ? 1u : 0u;
    u32 shown = has_more ? (max_rows - 1u) : total;
    if (shown == 0u) shown = 1u;

    ui_cv_set_style(cv, st);
    for (u32 i = 0u; i < shown; i++) {
        ui_fmt_nbr_entry_ex(node, nidx[i], is_comp, 1u, b_l, b_rf);
        const char *rhs = b_rf;
        if ((i32)ui_cv_utf8_width_st(b_l, st) + 8 + (i32)ui_cv_utf8_width_st(b_rf, st) > aw) {
            ui_fmt_nbr_entry_ex(node, nidx[i], is_comp, 0u, b_l, b_rs);
            rhs = b_rs;
        }
        i32 ry = y + (i32)(i * (u32)pitch);
        u32 rcol = (i == 0u && fl_is_color(fl)) ? cv->acc : cv->fg;
        fl_draw_lr(cv, fl->x0, fl->x1, ry, b_l, cv->fg, rhs, rcol, 5);

        if (fl_mode(fl) != 0u && (i + 1u < shown || has_more)) {
            i32 dy = ry + pitch - ((m->h >= 170u) ? 4 : 3);
            if (fl_is_epd(fl)) {
                for (i32 dx = fl->x0; dx < fl->x1; dx += 3) ui_cv_pset(cv, dx, dy, cv->fg);
            } else {
                ui_cv_hline(cv, fl->x0, fl->x1, dy, cv->cardbd);
            }
        }
    }
    if (has_more) {
        char *p = ui_fmt_chr(b_l, '+');
        p = ui_fmt_u32(p, total - shown);
        ui_fmt_cstr(p, " \xD0\xB5\xD1\x89\xD1\x91");
        UiStyle mst = fl_is_color(fl) ? m->st_sub : st;
        fl_put_trunc(cv, mst, fl->x0, y + (i32)(shown * (u32)pitch), b_l, cv->dim);
    }
}

#if !defined(ROLE_REPEATER)
static void draw_scr_comp_home(UiFlow *fl, const NodeState *node, u32 unread) {
    CvCtx *cv = fl->cv;
    const UiMetrics *m = fl_metrics(fl);
    char b1[24], b2[16];
    i32 cx = (i32)(m->w >> 1);
    i32 ah = fl_avail_h(fl);
    i32 cy = (fl->y + fl->y_bot) >> 1;

    const u8 *sc = (const u8 *)mc_weak_ptr((void *)&g_comp_ui_show_clock);
    if (sc && *sc) {
        ui_fmt_home_clock(b1, node);
        if (unread == 0u) {
            UiStyle st = (m->w >= 200u && ah >= 60) ? ST_42
                       : ((m->w >= 160u && ah >= 48) ? ST_35 : ST_28);
            fl_put_center(cv, st, cx, cy - ((i32)ui_style_cap_h(st) >> 1), b1, cv->fg);
        } else {
            UiStyle st_c = (ah >= 85) ? ST_28 : ((ah >= 58) ? ST_21 : ST_14);
            UiStyle st_n = (ah >= 85) ? ST_21 : ST_14;
            i32 ew = (ah >= 85) ? 34 : ((ah >= 58) ? 24 : 18);
            i32 eh = (ah >= 85) ? 24 : ((ah >= 58) ? 16 : 12);
            i32 gap_y = (ah >= 85) ? 12 : 6;
            i32 bot_h = (eh > (i32)ui_style_cap_h(st_n)) ? eh : (i32)ui_style_cap_h(st_n);
            i32 y0 = cy - (((i32)ui_style_cap_h(st_c) + gap_y + bot_h) >> 1);
            fl_put_center(cv, st_c, cx, y0, b1, cv->fg);

            i32 y1 = y0 + (i32)ui_style_cap_h(st_c) + gap_y;
            ui_fmt_u32(b2, unread);
            i32 gap_x = (ew >= 30) ? 10 : 6;
            i32 tw = ew + gap_x + (i32)ui_cv_utf8_width_st(b2, st_n);
            i32 x0 = cx - (tw >> 1);
            if (x0 < fl->x0) x0 = fl->x0;
            ui_cv_icon_env(cv, x0, y1, ew, eh, unread);
            ui_cv_set_style(cv, st_n);
            ui_cv_text_col(cv, x0 + ew + gap_x, y1 + ((eh - (i32)ui_style_cap_h(st_n)) >> 1), b2, cv->acc);
        }
        return;
    }

    UiStyle st_n = (m->w >= 240u && ah >= 90) ? ST_28 : ((m->w >= 200u) ? ST_21 : ST_14);
    i32 ew = (st_n.scale >= 4u) ? 40 : ((st_n.scale >= 3u) ? 36 : 24);
    i32 eh = (st_n.scale >= 4u) ? 28 : ((st_n.scale >= 3u) ? 24 : 16);
    ui_fmt_u32(b1, unread);
    i32 gap_x = (ew >= 36) ? 12 : 8;
    i32 tw = ew + gap_x + (i32)ui_cv_utf8_width_st(b1, st_n);
    i32 x0 = cx - (tw >> 1);
    if (x0 < fl->x0) x0 = fl->x0;
    i32 y0 = cy - (eh >> 1);
    ui_cv_icon_env(cv, x0, y0, ew, eh, unread);
    ui_cv_set_style(cv, st_n);
    ui_cv_text_col(cv, x0 + ew + gap_x, y0 + ((eh - (i32)ui_style_cap_h(st_n)) >> 1),
                   b1, unread ? cv->acc : cv->fg);
}

static void draw_scr_comp_msg(UiFlow *fl, const NodeState *node) {
    CvCtx *cv = fl->cv;
    const UiMetrics *m = fl_metrics(fl);
    char b_snd[48], b_ts[32];
    const char *m_from = NULL, *m_text = NULL;
    u32 m_ts = 0u, m_idx = 0u;
    u32 avail = ui_cur_msg(&m_from, &m_text, &m_ts, &m_idx);

    if (avail == 0u) {
        i32 ah = fl_avail_h(fl);
        i32 cx = (i32)(m->w >> 1);
        i32 cy = (fl->y + fl->y_bot) >> 1;
        i32 ew = (ah >= 85) ? 36 : ((ah >= 55) ? 24 : 18);
        i32 eh = (ah >= 85) ? 24 : ((ah >= 55) ? 16 : 12);
        const char *empty_s = "\xD0\x9D\xD0\xB5\xD1\x82 \xD1\x81\xD0\xBE\xD0\xBE\xD0\xB1\xD1\x89\xD0\xB5\xD0\xBD\xD0\xB8\xD0\xB9";
        UiStyle st = fl_fit_style(empty_s, fl_avail_w(fl), m->st_body, m->st_sub);
        i32 gap = (ah >= 85) ? 8 : 5;
        i32 y0 = cy - ((eh + gap + (i32)ui_style_cap_h(st)) >> 1);
        ui_cv_icon_env(cv, cx - (ew >> 1), y0, ew, eh, 0u);
        fl_put_center(cv, st, cx, y0 + eh + gap, empty_s, cv->dim);
        return;
    }

    const char *body = ui_split_channel_sender(m_from, m_text, b_snd, sizeof(b_snd));
    i32 y = fl->y;
    UiStyle meta_st = (m->w >= 200u) ? m->st_sub : ST_5X7;
    i32 pill_h = (i32)ui_style_cap_h(meta_st) + ((m->w >= 160u) ? 4 : 2);
    u32 compact_ts = (m->w < 200u) ? 1u : 0u;
    u32 show_idx = (m->w >= 160u && avail >= 2u) ? 1u : 0u;

    char *p = ui_fmt_msg_ts_ex(b_ts, node, m_ts, compact_ts);
    if (show_idx) {
        if (p != b_ts) p = ui_fmt_cstr(p, " \xC2\xB7 ");
        p = ui_fmt_u32(p, m_idx + 1u);
        p = ui_fmt_chr(p, '/');
        ui_fmt_u32(p, avail);
    }

    ui_cv_set_style(cv, meta_st);
    i32 ty = y + ((pill_h - (i32)ui_style_cap_h(meta_st)) >> 1);
    i32 meta_max = fl->x1;
    if (b_ts[0] != '\0') {
        ui_cv_right_col(cv, fl->x1, ty, b_ts, cv->dim);
        meta_max = fl->x1 - (i32)ui_cv_utf8_width_st(b_ts, meta_st) - 5;
        if (meta_max < fl->x0) meta_max = fl->x0;
    }

    if (m_from && m_from[0] == '#') {
        i32 pad_p = (m->w >= 160u) ? 4 : 2;
        i32 pw = (i32)ui_cv_utf8_width_st(m_from, meta_st) + pad_p * 2;
        if (fl->x0 + pw > meta_max) pw = meta_max - fl->x0;
        if (pw >= 8) {
            ui_cv_round_fill(cv, fl->x0, y, pw, pill_h, cv->acc);
            u32 pfg = fl_is_color(fl) ? COL_TFT_DARKTXT : cv->bg;
            cv->xmax = (u16)(fl->x0 + pw - 1);
            ui_cv_text_col(cv, fl->x0 + pad_p, ty, m_from, pfg);
            i32 sx = fl->x0 + pw + ((m->w >= 160u) ? 5 : 3);
            if (b_snd[0] != '\0' && sx + 12 < meta_max) {
                cv->xmax = (u16)meta_max;
                ui_cv_text_col_trunc(cv, sx, ty, b_snd, cv->fg);
            }
        }
    } else if (m_from) {
        cv->xmax = (u16)meta_max;
        ui_cv_text_col_trunc(cv, fl->x0, ty, m_from, cv->acc);
    }
    cv->xmax = cv->w;

    y += pill_h + ((m->h >= 80u) ? 3 : 2);
    if (m->h >= 80u) {
        fl_divider(fl, y);
        y += (m->h >= 120u) ? 5 : 3;
    }

    i32 bx = fl->x0 + ((m->w >= 160u) ? 6 : 4);
    i32 bw = fl->x1 - bx;
    i32 rem_h = fl->y_bot - y;
    if (rem_h < 10) rem_h = 10;

    u32 step_b = ui_style_line_step(m->st_body);
    u32 step_s = ui_style_line_step(m->st_sub);
    u32 max_lb = mc_udiv32((u32)(rem_h + 4), step_b);
    u32 max_ls = mc_udiv32((u32)(rem_h + 2), step_s);
    if (max_lb == 0u) max_lb = 1u;
    if (max_ls == 0u) max_ls = 1u;

    const char *slice = ui_msg_slice_body(body);
    const char *next_p = NULL;
    u32 lines;
    i32 bar_h;
    if (g_ui_msg_scroll_off == 0u && ui_cv_fits_wrapped_st(slice, bw, m->st_body, max_lb)) {
        ui_cv_set_style(cv, m->st_body);
        lines = ui_cv_draw_wrapped_page(cv, bx, y, bw, step_b, max_lb, slice, 0u, &next_p);
        if (lines == 0u) lines = 1u;
        bar_h = (i32)(lines * step_b - 3u);
    } else {
        ui_cv_set_style(cv, m->st_sub);
        lines = ui_cv_draw_wrapped_page(cv, bx, y, bw, step_s, max_ls, slice, 1u, &next_p);
        if (lines == 0u) lines = 1u;
        bar_h = (i32)(lines * step_s - 2u);
    }
    if (!s_ui_render_ro) {
        g_ui_msg_next_off = (next_p && *next_p) ? (u32)(next_p - body) : 0u;
    }
    if (bar_h > rem_h) bar_h = rem_h;
    if (bar_h < 7) bar_h = 7;
    ui_cv_fill_rect(cv, fl->x0, y, fl_is_epd(fl) ? 3 : 2, bar_h, cv->acc);
}

static void draw_scr_comp_radio(UiFlow *fl, const NodeState *node) {
    CvCtx *cv = fl->cv;
    const UiMetrics *m = fl_metrics(fl);
    char b_freq[32], b_pwr[16], b_mod[36], b_rssi[24], b_noise[24], b_rxtx[32];

    char *p = ui_fmt_freq_mhz(b_freq, node->radio.freq_hz);
    ui_fmt_cstr(p, " \xD0\x9C\xD0\x93\xD1\x86");
    p = ui_fmt_i32(b_pwr, (i32)node->radio.tx_power);
    ui_fmt_cstr(p, " \xD0\xB4\xD0\x91\xD0\xBC");
    p = ui_fmt_cstr(b_mod, "SF"); p = ui_fmt_u32(p, node->radio.sf);
    p = ui_fmt_cstr(p, " \xC2\xB7 BW "); p = ui_fmt_bw_khz(p, node->radio.bw_hz);
    p = ui_fmt_cstr(p, " \xC2\xB7 CR"); ui_fmt_u32(p, node->radio.cr);

    const i16 *rp = (const i16 *)mc_weak_ptr((void *)&g_ui_last_rssi);
    i32 rssi = rp ? (i32)(*rp) : 0;
    if (rssi == 0 && node->neighbor_count > 0u) {
        u8 tidx = 0u;
        if (ui_collect_neighbors(node, &tidx, 1u) > 0u) rssi = (i32)node->neighbors[tidx].rssi;
    }
    p = ui_fmt_cstr(b_rssi, "RSSI ");
    if (rssi == 0) ui_fmt_cstr(p, "--");
    else           ui_fmt_i32(p, rssi);
    ui_fmt_noise(b_noise, 0u);

    i32 y = fl->y;
    i32 aw = fl_avail_w(fl);
    UiStyle st_f = fl_fit_style(b_freq, aw - (i32)ui_cv_utf8_width_st(b_pwr, m->st_body) - 6,
                                (m->w >= 280u) ? m->st_title : m->st_body, m->st_body);
    UiStyle st_p = ((i32)ui_cv_utf8_width_st(b_freq, st_f) + 6 +
                    (i32)ui_cv_utf8_width_st(b_pwr, m->st_body) <= aw) ? m->st_body : m->st_sub;
    fl_put_trunc(cv, st_f, fl->x0, y, b_freq, cv->acc);
    u32 pwr_inline = ((i32)ui_cv_utf8_width_st(b_freq, st_f) + 6 +
                      (i32)ui_cv_utf8_width_st(b_pwr, st_p) <= aw) ? 1u : 0u;
    if (pwr_inline) {
        ui_cv_set_style(cv, st_p);
        i32 py = y + (((i32)ui_style_cap_h(st_f) > (i32)ui_style_cap_h(st_p))
                      ? ((i32)ui_style_cap_h(st_f) - (i32)ui_style_cap_h(st_p)) : 0);
        ui_cv_right_col(cv, fl->x1, py, b_pwr, cv->fg);
    }
    y += (i32)ui_style_cap_h(st_f) + ((m->h >= 120u) ? 6 : 4);

    UiStyle st_m = fl_fit_style(b_mod, aw, (m->w >= 240u) ? m->st_body : m->st_sub, m->st_sub);
    fl_put_trunc(cv, st_m, fl->x0, y, b_mod, fl_is_color(fl) ? cv->dim : cv->fg);
    y += (i32)ui_style_cap_h(st_m) + ((m->h >= 120u) ? 6 : 4);

    if (m->h >= 80u) {
        fl_divider(fl, y);
        y += (m->h >= 120u) ? 6 : 4;
    }

    if (!pwr_inline) {
        y += fl_draw_kv(fl, fl->x0, fl->x1, y,
                        "\xD0\x9C\xD0\xBE\xD1\x89\xD0\xBD\xD0\xBE\xD1\x81\xD1\x82\xD1\x8C", "TX",
                        b_pwr, 0u, cv->fg) + (i32)m->row_gap + 4;
    }

    p = ui_fmt_u32(b_rxtx, node->rx_count);
    p = ui_fmt_cstr(p, (m->h >= 115u) ? " / " : "/");
    ui_fmt_u32(p, node->tx_count);

    i32 rem_h = fl->y_bot - y;
    if (fl_is_color(fl) && m->w >= 220u && rem_h >= 40) {
        i32 mid_x = (fl->x0 + fl->x1) >> 1;
        ui_cv_fill_rect(cv, mid_x, y, 1, rem_h, cv->cardbd);
        i32 lx0 = fl->x0, lx1 = mid_x - 8;
        i32 rx0 = mid_x + 10, rx1 = fl->x1;
        UiStyle val_st = (rem_h >= 72 && m->w >= 280u) ? m->st_hero : m->st_body;
        i32 gap_v = (rem_h >= 60) ? 6 : 4;
        i32 sub_h = (i32)ui_style_cap_h(m->st_sub);

        ui_cv_set_style(cv, m->st_sub);
        ui_cv_text_col(cv, lx0, y, "\xD0\xA1\xD0\xB8\xD0\xB3\xD0\xBD\xD0\xB0\xD0\xBB", cv->dim);
        UiStyle st_r = fl_fit_style(b_rssi, lx1 - lx0, val_st, m->st_body);
        ui_cv_set_style(cv, st_r);
        cv->xmax = (u16)lx1;
        ui_cv_text_col_trunc(cv, lx0, y + sub_h + gap_v, b_rssi, cv->fg);
        if (rem_h >= 42) {
            ui_cv_set_style(cv, m->st_sub);
            ui_cv_text_col_trunc(cv, lx0, y + sub_h + gap_v + (i32)ui_style_cap_h(st_r) + gap_v, b_noise, cv->dim);
        }

        ui_cv_set_style(cv, m->st_sub);
        cv->xmax = (u16)rx1;
        ui_cv_text_col(cv, rx0, y, "RX / TX", cv->dim);
        if ((i32)ui_cv_utf8_width_st(b_rxtx, val_st) > (rx1 - rx0)) {
            p = ui_fmt_u32(b_rxtx, node->rx_count);
            p = ui_fmt_chr(p, '/');
            ui_fmt_u32(p, node->tx_count);
        }
        UiStyle st_t = fl_fit_style(b_rxtx, rx1 - rx0, val_st, m->st_body);
        ui_cv_set_style(cv, st_t);
        ui_cv_text_col_trunc(cv, rx0, y + sub_h + gap_v, b_rxtx, cv->acc);
        if (rem_h >= 42) {
            ui_cv_set_style(cv, m->st_sub);
            ui_cv_text_col_trunc(cv, rx0, y + sub_h + gap_v + (i32)ui_style_cap_h(st_t) + gap_v,
                                 "\xD0\xBF\xD0\xB0\xD0\xBA\xD0\xB5\xD1\x82\xD0\xBE\xD0\xB2", cv->dim);
        }
        cv->xmax = cv->w;
    } else {
        i32 rh = fl_draw_kv(fl, fl->x0, fl->x1, y, b_rssi, b_rssi,
                            (m->h >= 115u) ? b_noise : b_rxtx, 0u, cv->fg);
        y += rh + (i32)m->row_gap + ((m->h >= 115u) ? 4 : 2);
        if (m->h >= 115u && fl->y_bot - y >= (i32)ui_style_cap_h(m->st_sub)) {
            fl_draw_kv(fl, fl->x0, fl->x1, y, "RX / TX", "RX/TX", b_rxtx, 0u, cv->fg);
        }
    }
}

static void draw_scr_comp_gps(UiFlow *fl, const NodeState *node) {
    CvCtx *cv = fl->cv;
    const UiMetrics *m = fl_metrics(fl);
    char b_coord[40], b_st[32];
    u32 st = ui_gps_info(node, b_st);
    const char *pill_lbl = (st == 2u)
        ? "\xD0\x92\xD0\xBA\xD0\xBB GPS"
        : "\xD0\x92\xD1\x8B\xD0\xBA\xD0\xBB GPS";
    fl_reserve_pill(fl, pill_lbl, m->st_body);

    i32 y = fl->y + ((m->h >= 120u) ? 2 : 0);
    i32 sat_sz = (m->h >= 120u) ? 16 : 10;
    i32 aw = fl_avail_w(fl);

    if (st == 1u || st == 3u) {
        if (m->h >= 110u) {
            UiStyle st_c = (m->w >= 280u) ? m->st_title : m->st_body;
            ui_cv_set_style(cv, st_c);
            ui_fmt_udeg(b_coord, node->lat_udeg);
            ui_cv_text_col_trunc(cv, fl->x0, y, b_coord, cv->fg);
            y += (i32)ui_style_cap_h(st_c) + ((m->h >= 130u) ? 6 : 4);
            ui_fmt_udeg(b_coord, node->lon_udeg);
            ui_cv_text_col_trunc(cv, fl->x0, y, b_coord, cv->fg);
            y += (i32)ui_style_cap_h(st_c) + ((m->h >= 130u) ? 7 : 5);
            if (fl->y_bot - y >= sat_sz) {
                ui_cv_sat(cv, fl->x0, y, sat_sz);
                UiStyle st_s = fl_fit_style(b_st, aw - sat_sz - 6,
                                            (m->h >= 120u) ? m->st_body : m->st_sub, m->st_sub);
                ui_cv_set_style(cv, st_s);
                ui_cv_text_col_trunc(cv, fl->x0 + sat_sz + 6,
                                     y + ((sat_sz - (i32)ui_style_cap_h(st_s)) >> 1),
                                     b_st, (st == 1u) ? cv->acc : cv->dim);
            }
        } else {
            ui_cv_sat(cv, fl->x0, y, sat_sz);
            fl_put_trunc(cv, m->st_body, fl->x0 + sat_sz + 4, y + 1, b_st, (st == 1u) ? cv->acc : cv->dim);
            y += sat_sz + 4;
            char *p = ui_fmt_udeg(b_coord, node->lat_udeg);
            p = ui_fmt_cstr(p, ", ");
            ui_fmt_udeg(p, node->lon_udeg);
            fl_put_trunc(cv, fl_fit_style(b_coord, aw, m->st_body, m->st_sub), fl->x0, y, b_coord, cv->fg);
        }
    } else {
        ui_cv_sat(cv, fl->x0, y, sat_sz);
        UiStyle st_h = fl_fit_style(b_st, aw - sat_sz - 6, m->st_body, m->st_sub);
        fl_put_trunc(cv, st_h, fl->x0 + sat_sz + 6,
                     y + ((sat_sz - (i32)ui_style_cap_h(st_h)) >> 1), b_st, cv->fg);
        i32 top_h = (sat_sz > (i32)ui_style_cap_h(st_h)) ? sat_sz : (i32)ui_style_cap_h(st_h);
        y += top_h + ((m->h >= 120u) ? 8 : 4);
        const char *sub = (st == 2u)
            ? "\xD0\x9F\xD0\xB8\xD1\x82\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 \xD0\xBE\xD1\x82\xD0\xBA\xD0\xBB."
            : "\xD0\x9E\xD0\xB6\xD0\xB8\xD0\xB4\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 NMEA";
        fl_put_trunc(cv, fl_fit_style(sub, aw, (m->h >= 120u) ? m->st_body : m->st_sub, m->st_sub),
                     fl->x0, y, sub, cv->dim);
    }
}

static void draw_scr_comp_ota(UiFlow *fl, u32 ota_state) {
    CvCtx *cv = fl->cv;
    const UiMetrics *m = fl_metrics(fl);
    const u32 *tp = (const u32 *)mc_weak_ptr((void *)&g_ui_ota_total);
    if (ota_state != OTA_UI_IDLE || (tp && *tp != 0u)) {
        draw_scr_ota_status(fl, ota_state);
        return;
    }

    const char *top = NULL, *left = NULL, *right = NULL;
    u32 show = ui_ota_chk_info(&top, &left, &right);
    if (show) {
        fl_reserve_pill(fl, (show == UI_OTA_ACT_INSTALL)
            ? "\xD0\xA3\xD1\x81\xD1\x82\xD0\xB0\xD0\xBD\xD0\xBE\xD0\xB2\xD0\xB8\xD1\x82\xD1\x8C"
            : "\xD0\x9F\xD1\x80\xD0\xBE\xD0\xB2\xD0\xB5\xD1\x80\xD0\xB8\xD1\x82\xD1\x8C",
            m->st_body);
    }

    UiStyle st_top = fl_fit_style(top, fl_avail_w(fl), m->st_title, m->st_body);
    if ((i32)ui_cv_utf8_width_st(top, st_top) > fl_avail_w(fl)) st_top = m->st_sub;

    i32 y = fl->y + ((m->h >= 125u) ? 2 : 0);
    fl_put_trunc(cv, st_top, fl->x0, y, top, cv->acc);
    y += (i32)ui_style_cap_h(st_top) + ((m->h >= 120u) ? ((i32)m->pad_y + 1) : 3);
    if (m->h >= 115u) {
        fl_divider(fl, y);
        y += (i32)m->pad_y + 2;
    }

    u32 n_rows = left ? 2u : 1u;
    i32 rem_h = fl->y_bot - y;
    i32 stack_row_h = (i32)ui_style_cap_h(m->st_sub) + 4 + (i32)ui_style_cap_h(m->st_body);
    i32 stack_need = (i32)n_rows * stack_row_h + (left ? ((i32)m->row_gap + 5) : 0);
    u32 allow_stack = (m->h >= 120u && rem_h >= stack_need) ? 1u : 0u;
    i32 gap_r = (i32)m->row_gap + ((m->h >= 120u) ? 4 : 2);

    if (left) {
        i32 rh = fl_draw_kv(fl, fl->x0, fl->x1, y, left, left, right ? right : "",
                            allow_stack, cv->acc);
        y += rh + gap_r;
        fl_draw_kv(fl, fl->x0, fl->x1, y,
                   "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F",
                   "\xD0\x92\xD0\xB5\xD1\x80\xD1\x81\xD0\xB8\xD1\x8F",
                   OMMESH_FW_VER, allow_stack, cv->fg);
    } else {
        fl_draw_kv(fl, fl->x0, fl->x1, y,
                   "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F \xD0\xB2\xD0\xB5\xD1\x80\xD1\x81\xD0\xB8\xD1\x8F",
                   "\xD0\x92\xD0\xB5\xD1\x80\xD1\x81\xD0\xB8\xD1\x8F",
                   OMMESH_FW_VER, allow_stack, cv->fg);
    }
}

static void draw_scr_comp_adv(UiFlow *fl) {
    CvCtx *cv = fl->cv;
    const UiMetrics *m = fl_metrics(fl);
    fl_reserve_pill(fl, "\xD0\x9E\xD1\x82\xD0\xBF\xD1\x80\xD0\xB0\xD0\xB2\xD0\xB8\xD1\x82\xD1\x8C", m->st_body);

    i32 r = (m->h >= 120u) ? 18 : 10;
    i32 bx = fl->x0 + r + ((m->h >= 120u) ? 4 : 2);
    i32 cy = (fl->y + fl->y_bot) >> 1;
    ui_cv_icon_beacon(cv, bx, cy - 3, r, 0u);

    i32 tx = bx + r + ((m->h >= 120u) ? 10 : 6);
    i32 tw = fl->x1 - tx;
    const char *s1 = "\xD0\x9B\xD0\xBE\xD0\xBA\xD0\xB0\xD0\xBB\xD1\x8C\xD0\xBD\xD1\x8B\xD0\xB9";
    const char *s2 = ui_adv_comp_sub();
    UiStyle st1 = fl_fit_style(s1, tw, (m->w >= 280u) ? m->st_title : m->st_body, m->st_body);
    UiStyle st2 = fl_fit_style(s2, tw, m->st_body, m->st_sub);
    i32 gap = (m->h >= 120u) ? 6 : 3;
    i32 y0 = cy - (((i32)ui_style_cap_h(st1) + gap + (i32)ui_style_cap_h(st2)) >> 1);
    fl_put_trunc(cv, st1, tx, y0, s1, cv->fg);
    fl_put_trunc(cv, st2, tx, y0 + (i32)ui_style_cap_h(st1) + gap, s2, cv->dim);
}
#endif /* !ROLE_REPEATER */

#if !defined(ROLE_COMPANION)
static void draw_scr_rptr_home(UiFlow *fl, const NodeState *node) {
    CvCtx *cv = fl->cv;
    const UiMetrics *m = fl_metrics(fl);
    char b1[32], b2[32], b3[32];
    UiSpoolInfo si;
    u32 has_sp = ui_get_spool_info(node, &si);

    i32 y = fl->y + ((m->h >= 125u) ? 1 : 0);
    if (m->h >= 115u) {
        u32 n_nbr = ui_collect_neighbors(node, NULL, 0u);
        char *p = ui_fmt_cstr(b1, "ID #"); ui_fmt_hex(p, node->pub_key, 2u);
        ui_fmt_nbr_count_ru(b2, n_nbr);
        i32 aw = fl_avail_w(fl);
        UiStyle st_id = fl_fit_style(b1, (aw >> 1) + 20, m->st_title, m->st_body);
        UiStyle st_nb = ((i32)ui_cv_utf8_width_st(b1, st_id) + 8 +
                         (i32)ui_cv_utf8_width_st(b2, m->st_body) <= aw) ? m->st_body : m->st_sub;
        ui_cv_set_style(cv, st_id);
        ui_cv_text_col(cv, fl->x0, y, b1, cv->acc);
        ui_cv_set_style(cv, st_nb);
        i32 ny = y + (((i32)ui_style_cap_h(st_id) > (i32)ui_style_cap_h(st_nb))
                      ? ((i32)ui_style_cap_h(st_id) - (i32)ui_style_cap_h(st_nb)) : 0);
        ui_cv_right_col(cv, fl->x1, ny, b2, cv->dim);
        y += (i32)ui_style_cap_h(st_id) + 5;
        fl_divider(fl, y);
        y += 6;

        u32 n_rows = 3u; /* Uptime, FW, Archive or Radio summary */
        i32 rem = fl->y_bot - y - (i32)(n_rows * ui_style_cap_h(m->st_body));
        i32 gap = (rem > 0) ? (i32)mc_udiv32((u32)rem, n_rows) : 3;
        if (gap < 3) gap = 3;
        if (gap > 14) gap = 14;

        ui_fmt_uptime(b2, node->uptime_ms);
        y += fl_draw_kv(fl, fl->x0, fl->x1, y, "\xD0\x90\xD0\xBF\xD1\x82\xD0\xB0\xD0\xB9\xD0\xBC",
                        "\xD0\x90\xD0\xBF\xD1\x82\xD0\xB0\xD0\xB9\xD0\xBC", b2, 0u, cv->fg) + gap;
        y += fl_draw_kv(fl, fl->x0, fl->x1, y, "\xD0\xA1\xD0\xB1\xD0\xBE\xD1\x80\xD0\xBA\xD0\xB0",
                        "\xD0\xA1\xD0\xB1\xD0\xBE\xD1\x80\xD0\xBA\xD0\xB0", OMMESH_FW_VER, 0u, cv->fg) + gap;
        if (has_sp) {
            ui_fmt_spool_home_val(b3, &si);
            fl_draw_kv(fl, fl->x0, fl->x1, y, "\xD0\x90\xD1\x80\xD1\x85\xD0\xB8\xD0\xB2",
                       "\xD0\x90\xD1\x80\xD1\x85\xD0\xB8\xD0\xB2", b3, 0u, cv->fg);
        } else {
            p = ui_fmt_freq_mhz(b1, node->radio.freq_hz);
            ui_fmt_cstr(p, " \xD0\x9C\xD0\x93\xD1\x86");
            p = ui_fmt_i32(b2, (i32)node->radio.tx_power);
            ui_fmt_cstr(p, " \xD0\xB4\xD0\x91\xD0\xBC");
            fl_draw_kv(fl, fl->x0, fl->x1, y, b1, b1, b2, 0u, cv->fg);
        }
        return;
    }

    /* Compact OLED (128x64, y=17..63) & T096 (160x80) */
    char *p = ui_fmt_cstr(b1, "#"); ui_fmt_hex(p, node->pub_key, 2u);
    i32 gap = (m->h <= 64u) ? (has_sp ? 4 : 6) : 3;
    y += fl_draw_kv(fl, fl->x0, fl->x1, y, "ID \xD1\x83\xD0\xB7\xD0\xBB\xD0\xB0", "ID", b1, 0u, cv->acc) + gap;
    ui_fmt_uptime(b2, node->uptime_ms);
    y += fl_draw_kv(fl, fl->x0, fl->x1, y, "\xD0\x90\xD0\xBF\xD1\x82\xD0\xB0\xD0\xB9\xD0\xBC",
                    "\xD0\x90\xD0\xBF\xD1\x82\xD0\xB0\xD0\xB9\xD0\xBC", b2, 0u, cv->fg) + gap;
    y += fl_draw_kv(fl, fl->x0, fl->x1, y, "\xD0\xA1\xD0\xB1\xD0\xBE\xD1\x80\xD0\xBA\xD0\xB0",
                    "\xD0\xA1\xD0\xB1\xD0\xBE\xD1\x80\xD0\xBA\xD0\xB0", OMMESH_FW_VER, 0u, cv->fg) + gap;
    if (has_sp && y + (i32)ui_style_cap_h(m->st_sub) <= (i32)m->h) {
        ui_fmt_spool_home_val(b3, &si);
        fl_draw_kv(fl, fl->x0, fl->x1, y, "\xD0\x90\xD1\x80\xD1\x85\xD0\xB8\xD0\xB2",
                   "\xD0\x90\xD1\x80\xD1\x85\xD0\xB8\xD0\xB2", b3, 0u, cv->fg);
    }
}

static void draw_scr_rptr_traffic(UiFlow *fl, const NodeState *node) {
    CvCtx *cv = fl->cv;
    const UiMetrics *m = fl_metrics(fl);
    char v_rx[16], v_tx[16], v_fwd[16], v_err[16], v_air[32];
    ui_fmt_u32(v_rx, node->rx_count);
    ui_fmt_u32(v_tx, node->tx_count);
    ui_fmt_u32(v_fwd, node->fwd_count);
    ui_fmt_rx_err_pct(v_err, node);
    ui_fmt_airtime_val(v_air);

    if (m->w >= 200u) {
        i32 bot_h = (i32)ui_style_cap_h(m->st_body) + ((m->h >= 160u) ? 10 : 8);
        i32 gy0 = fl->y + 2;
        i32 gh = fl->y_bot - bot_h - gy0;
        if (gh < 32) gh = 32;
        i32 mid_x = (fl->x0 + fl->x1) >> 1;
        i32 mid_y = gy0 + (gh >> 1);
        u32 dcol = fl_is_color(fl) ? cv->cardbd : cv->fg;
        i32 dt = fl_is_epd(fl) ? 2 : 1;

        ui_cv_fill_rect(cv, mid_x, gy0, dt, gh - 4, dcol);
        ui_cv_fill_rect(cv, fl->x0, mid_y, fl_avail_w(fl), dt, dcol);
        ui_cv_fill_rect(cv, fl->x0, gy0 + gh - 2, fl_avail_w(fl), dt, dcol);

        const char *lbls[4] = { "RX", "TX", "FWD", "ERR" };
        const char *vals[4] = { v_rx, v_tx, v_fwd, v_err };
        i32 cx0[4] = { fl->x0, mid_x + 8, fl->x0, mid_x + 8 };
        i32 cx1[4] = { mid_x - 8, fl->x1, mid_x - 8, fl->x1 };
        i32 cy0[4] = { gy0, gy0, mid_y + 4, mid_y + 4 };
        i32 cy1[4] = { mid_y - 4, mid_y - 4, gy0 + gh - 5, gy0 + gh - 5 };

        for (u32 i = 0u; i < 4u; i++) {
            i32 ch = cy1[i] - cy0[i];
            u32 vcol = (i == 0u && fl_is_color(fl)) ? cv->acc : cv->fg;
            if (ch >= 52) {
                UiStyle vst = fl_fit_style(vals[i], cx1[i] - cx0[i], m->st_hero, m->st_body);
                ui_cv_set_style(cv, m->st_body);
                ui_cv_text_col(cv, cx0[i], cy0[i] + 2, lbls[i], cv->dim);
                ui_cv_set_style(cv, vst);
                ui_cv_right_col(cv, cx1[i], cy1[i] - (i32)ui_style_cap_h(vst) - 2, vals[i], vcol);
            } else {
                i32 lw = (i32)ui_cv_utf8_width_st(lbls[i], m->st_sub);
                UiStyle vst = fl_fit_style(vals[i], cx1[i] - cx0[i] - lw - 6, m->st_body, m->st_sub);
                i32 vh = (i32)ui_style_cap_h(vst);
                i32 lh = (i32)ui_style_cap_h(m->st_sub);
                i32 ty = cy0[i] + ((ch > vh) ? ((ch - vh) >> 1) : 0);
                ui_cv_set_style(cv, m->st_sub);
                ui_cv_text_col(cv, cx0[i], ty + ((vh > lh) ? ((vh - lh) >> 1) : 0), lbls[i], cv->dim);
                ui_cv_set_style(cv, vst);
                ui_cv_right_col(cv, cx1[i], ty, vals[i], vcol);
            }
        }

        i32 by = gy0 + gh + ((m->h >= 160u) ? 4 : 3);
        fl_draw_kv(fl, fl->x0, fl->x1, by,
                   "\xD0\xAD\xD1\x84\xD0\xB8\xD1\x80 (TX/RX)", "\xD0\xAD\xD1\x84\xD0\xB8\xD1\x80",
                   v_air, 0u, cv->fg);
        return;
    }

    /* Compact OLED (128x64) & T096 (160x80) */
    i32 y = fl->y;
    i32 gap = (m->h <= 64u) ? 4 : 2;
    y += fl_draw_kv(fl, fl->x0, fl->x1, y, "RX",  "RX",  v_rx,  0u, cv->acc) + gap;
    y += fl_draw_kv(fl, fl->x0, fl->x1, y, "TX",  "TX",  v_tx,  0u, cv->fg) + gap;
    y += fl_draw_kv(fl, fl->x0, fl->x1, y, "FWD", "FWD", v_fwd, 0u, cv->fg) + gap;
    fl_draw_kv(fl, fl->x0, fl->x1, y, "ERR", "ERR", v_err, 0u, cv->fg);
}

static void draw_scr_rptr_radio(UiFlow *fl, const NodeState *node) {
    CvCtx *cv = fl->cv;
    const UiMetrics *m = fl_metrics(fl);
    char b1[40], b2[32];

    i32 y = fl->y + ((m->h >= 120u) ? 2 : 0);
    i32 aw = fl_avail_w(fl);
    ui_fmt_freq_mhz(b1, node->radio.freq_hz);
    const char *unit = "\xD0\x9C\xD0\x93\xD1\x86";
    UiStyle st_f = ((i32)ui_cv_utf8_width_st(b1, m->st_hero) + 6 +
                    (i32)ui_cv_utf8_width_st(unit, m->st_body) <= aw) ? m->st_hero : m->st_body;
    UiStyle st_u = (st_f.scale == m->st_hero.scale && st_f.font == m->st_hero.font) ? m->st_body : m->st_sub;
    ui_cv_set_style(cv, st_f);
    i32 ex = ui_cv_text_col(cv, fl->x0, y, b1, cv->acc);
    ui_cv_set_style(cv, st_u);
    ui_cv_text_col(cv, ex + 5, y + (i32)ui_style_cap_h(st_f) - (i32)ui_style_cap_h(st_u), unit, cv->fg);
    y += (i32)ui_style_cap_h(st_f) + ((m->h >= 120u) ? 8 : 4);

    if (m->h >= 120u) {
        fl_divider(fl, y - 2);
        y += 4;
    }
    char *p = ui_fmt_cstr(b1, "SF"); p = ui_fmt_u32(p, node->radio.sf);
    p = ui_fmt_cstr(p, " \xC2\xB7 CR"); p = ui_fmt_u32(p, node->radio.cr);
    p = ui_fmt_cstr(p, " \xC2\xB7 BW "); ui_fmt_bw_khz(p, node->radio.bw_hz);
    UiStyle st_m = fl_fit_style(b1, aw, m->st_body, m->st_sub);
    ui_cv_set_style(cv, st_m);
    ui_cv_text_col_trunc(cv, fl->x0, y, b1, cv->fg);
    y += (i32)ui_style_cap_h(st_m) + ((m->h >= 120u) ? 8 : 4);

    p = ui_fmt_i32(b1, (i32)node->radio.tx_power); ui_fmt_cstr(p, " \xD0\xB4\xD0\x91\xD0\xBC");
    ui_fmt_noise(b2, 1u);
    fl_draw_kv(fl, fl->x0, fl->x1, y, b1, b1, b2, 0u, cv->fg);
}

static void draw_scr_rptr_power(UiFlow *fl, const NodeState *node) {
    CvCtx *cv = fl->cv;
    const UiMetrics *m = fl_metrics(fl);
    char b2[32];
    fl_reserve_pill(fl, "\xD0\x9E\xD0\xBA\xD0\xBD\xD0\xBE BLE", m->st_body);

    i32 y = fl->y + ((m->h >= 120u) ? 4 : 1);
    ui_fmt_powersave_val(b2, node);
    y += fl_draw_kv(fl, fl->x0, fl->x1, y,
                    "\xD0\xAD\xD0\xBD\xD0\xB5\xD1\x80\xD0\xB3\xD0\xBE\xD1\x81\xD0\xB1.",
                    "\xD0\xAD\xD0\xBD\xD0\xB5\xD1\x80\xD0\xB3\xD0\xBE",
                    b2, 0u, cv->acc) + ((m->h >= 120u) ? 10 : 4);
    if (m->h >= 120u) {
        fl_divider(fl, y - 4);
        y += 2;
    }
    ui_fmt_duty_val(b2);
    fl_draw_kv(fl, fl->x0, fl->x1, y,
               "\xD0\x9B\xD0\xB8\xD0\xBC\xD0\xB8\xD1\x82 \xD1\x8D\xD1\x84\xD0\xB8\xD1\x80\xD0\xB0",
               "\xD0\xAD\xD1\x84\xD0\xB8\xD1\x80", b2, 0u, cv->fg);
}

static void draw_scr_rptr_archive(UiFlow *fl, const NodeState *node) {
    CvCtx *cv = fl->cv;
    const UiMetrics *m = fl_metrics(fl);
    char b1[40], b2[32], b3[32];
    UiSpoolInfo si;
    ui_get_spool_info(node, &si);

    if (si.needs_format) {
        fl_reserve_pill(fl, "\xD0\x9E\xD0\xBA\xD0\xBD\xD0\xBE BLE", m->st_body);
        i32 y = fl->y + ((m->h >= 120u) ? 2 : 0);
        i32 aw = fl_avail_w(fl);
        const char *hdr = "\xD0\x9D\xD1\x83\xD0\xB6\xD0\xBD\xD0\xB0 \xD1\x80\xD0\xB0\xD0\xB7\xD0\xBC\xD0\xB5\xD1\x82\xD0\xBA\xD0\xB0";
        UiStyle st_t = fl_fit_style(hdr, aw, m->st_title, m->st_body);
        ui_cv_set_style(cv, st_t);
        ui_cv_text_col_trunc(cv, fl->x0, y, hdr, cv->acc);
        y += (i32)ui_style_cap_h(st_t) + ((m->h >= 120u) ? 6 : 3);
        UiStyle st_c = fl_fit_style("spooler format", aw, m->st_body, m->st_sub);
        ui_cv_set_style(cv, st_c);
        ui_cv_text_col_trunc(cv, fl->x0, y, "spooler format", cv->fg);
        y += (i32)ui_style_cap_h(st_c) + 4;
        if (fl->y_bot - y >= (i32)ui_style_cap_h(m->st_sub)) {
            ui_cv_set_style(cv, m->st_sub);
            ui_cv_text_col_trunc(cv, fl->x0, y, "\xD1\x87\xD0\xB5\xD1\x80\xD0\xB5\xD0\xB7 USB / BLE", cv->dim);
        }
        return;
    }

    i32 y = fl->y + ((m->h >= 125u) ? 1 : 0);
    i32 aw = fl_avail_w(fl);
    char *p = ui_fmt_cstr(b1, "DM ");
    p = ui_fmt_u32(p, si.dm_cnt);
    p = ui_fmt_cstr(p, " \xC2\xB7 \xD0\x9A\xD0\xB0\xD0\xBD ");
    ui_fmt_u32(p, si.grp_cnt);
    p = ui_fmt_u32(b2, si.fill_pct);
    ui_fmt_chr(p, '%');

    if ((i32)ui_cv_utf8_width_st(b1, m->st_body) + 8 +
        (i32)ui_cv_utf8_width_st(b2, m->st_body) > aw && m->w >= 180u) {
        p = ui_fmt_cstr(b1, "DM ");
        p = ui_fmt_u32(p, si.dm_cnt);
        p = ui_fmt_cstr(p, " \xC2\xB7 \xD0\x9A ");
        ui_fmt_u32(p, si.grp_cnt);
    }
    UiStyle st_r1 = ((i32)ui_cv_utf8_width_st(b1, m->st_body) + 8 +
                     (i32)ui_cv_utf8_width_st(b2, m->st_body) <= aw) ? m->st_body : m->st_sub;
    ui_cv_set_style(cv, st_r1);
    fl_draw_lr(cv, fl->x0, fl->x1, y, b1, cv->acc, b2, cv->fg, 6);
    y += (i32)ui_style_cap_h(st_r1) + ((m->h >= 120u) ? 6 : 3);

    i32 bar_h = (m->h >= 170u) ? 16 : ((m->h >= 115u) ? 14 : 9);
    ui_cv_progress(cv, fl->x0, y, aw, bar_h, si.fill_pct, 100u);
    y += bar_h + ((m->h >= 120u) ? 7 : 3);

    p = ui_fmt_cstr(b1, si.public_mode ? "\xD0\x9E\xD1\x82\xD0\xBA\xD1\x80 \xC2\xB7 " : "ACL \xC2\xB7 ");
    p = ui_fmt_u32(p, si.ttl_hours);
    ui_fmt_cstr(p, "\xD1\x87");
    p = ui_fmt_cstr(b3, si.public_mode ? "\xD0\x9E\xD1\x82\xD0\xBA\xD1\x80 " : "ACL ");
    p = ui_fmt_u32(p, si.ttl_hours);
    ui_fmt_cstr(p, "\xD1\x87");
    p = ui_fmt_cstr(b2, "\xD0\x92\xD1\x8B\xD0\xB4: ");
    ui_fmt_u32(p, si.served_cnt);
    i32 rh = fl_draw_kv(fl, fl->x0, fl->x1, y, b1, b3, b2, 0u, cv->fg);
    y += rh + ((m->h >= 120u) ? 5 : 2);

    if (fl->y_bot - y >= (i32)ui_style_cap_h(m->st_sub)) {
        fl_draw_kv(fl, fl->x0, fl->x1, y, "\xD0\xA7\xD0\xB0\xD1\x81\xD1\x8B",
                   "\xD0\xA7\xD0\xB0\xD1\x81\xD1\x8B",
                   si.timesync_ok ? "TimeSync OK" : "\xD0\x90\xD0\xBF\xD1\x82\xD0\xB0\xD0\xB9\xD0\xBC",
                   0u, si.timesync_ok ? cv->acc : cv->dim);
    }
}
#endif /* !ROLE_COMPANION */

static void draw_unified_body(UiFlow *fl, const NodeState *node, u32 is_comp,
                              u32 page, u32 ota_state, u32 unread) {
    if (page == UI_PAGE_POWEROFF)   { draw_scr_poweroff(fl); return; }
    if (page == UI_PAGE_CATCHUP)    { draw_scr_catchup(fl, node); return; }
    if (page == UI_PAGE_OTA_PROMPT) { draw_scr_ota_prompt(fl, ota_state); return; }
    if (page == UI_PAGE_BLE_PIN)    { draw_scr_ble_pin(fl); return; }
    if (page == UI_PAGE_OTA_STATUS) { draw_scr_ota_status(fl, ota_state); return; }

#if defined(ROLE_COMPANION)
    if (page == 2u) { draw_scr_neighbors(fl, node, 1u); return; }
#elif defined(ROLE_REPEATER)
    if (page == 1u) { draw_scr_neighbors(fl, node, 0u); return; }
#else
    if ((is_comp && page == 2u) || (!is_comp && page == 1u)) {
        draw_scr_neighbors(fl, node, is_comp);
        return;
    }
#endif

#if !defined(ROLE_REPEATER)
    if (is_comp) {
        if (page == 0u)               { draw_scr_comp_home(fl, node, unread); return; }
        if (page == 1u)               { draw_scr_comp_msg(fl, node); return; }
        if (page == 3u)               { draw_scr_comp_radio(fl, node); return; }
        if (page == 4u)               { draw_scr_comp_gps(fl, node); return; }
        if (page == UI_PAGE_COMP_OTA) { draw_scr_comp_ota(fl, ota_state); return; }
        draw_scr_comp_adv(fl);
        return;
    }
#endif

#if !defined(ROLE_COMPANION)
    (void)unread;
    if (page == 0u)                   { draw_scr_rptr_home(fl, node); return; }
    if (page == 2u)                   { draw_scr_rptr_traffic(fl, node); return; }
    if (page == 3u)                   { draw_scr_rptr_radio(fl, node); return; }
    if (page == UI_PAGE_RPTR_ARCHIVE) { draw_scr_rptr_archive(fl, node); return; }
    draw_scr_rptr_power(fl, node);
#endif
}

/* ============================================================================
 * 5. Public Render Entrypoints
 * ============================================================================ */

static u32 ui_surface_supported(u8 mode) {
#if defined(UI_FIXED_MODE)
    return (mode == (u8)UI_FIXED_MODE) ? 1u : 0u;
#else
    return (mode <= 5u) ? 1u : 0u;
#endif
}

typedef struct {
    u32 is_comp;
    u32 page;
    u32 pcnt;
    u32 ota_state;
    u32 unread;
    u8  screen_on;
    u8  pin_act;
    u8  raw_ota;
    u8  _pad;
} UiFramePlan;

static u32 ui_prepare_frame(void *ui, const NodeState *node, u32 now_ms,
                            u32 read_only, UiFramePlan *pl) {
    u8 *os_p = (u8 *)mc_weak_ptr((void *)&g_ui_ota_state);
    u32 raw_ota = os_p ? (u32)(*os_p) : 0u;
    u32 ota_state = raw_ota;
    if (!read_only) {
        if (ota_state == OTA_UI_ERROR) {
            if (g_ui_ota_err_since_ms == 0u) {
                g_ui_ota_err_since_ms = now_ms ? now_ms : 1u;
            } else if (now_ms != 0u && (u32)(now_ms - g_ui_ota_err_since_ms) >= 15000u) {
                u32 *os32 = (u32 *)mc_weak_ptr((void *)&g_ui_ota_state);
                u32 *er32 = (u32 *)mc_weak_ptr((void *)&g_ui_ota_err);
                if (os32) *os32 = OTA_UI_IDLE;
                if (er32) *er32 = 0u;
                g_ui_ota_err_since_ms = 0u;
                ota_state = OTA_UI_IDLE;
                raw_ota = OTA_UI_IDLE;
            }
        } else {
            g_ui_ota_err_since_ms = 0u;
        }
    }
    if (ota_state == OTA_UI_PROMPT) {
        u8 *dec_p = (u8 *)mc_weak_ptr((void *)&g_ui_ota_decision);
        if (dec_p && *dec_p == OTA_DECISION_ACCEPT) ota_state = OTA_UI_RECEIVING;
    }

#if defined(ROLE_COMPANION)
    u32 is_comp = 1u;
#elif defined(ROLE_REPEATER)
    u32 is_comp = 0u;
#else
    u32 is_comp = (node && node->role == MC_ADV_TYPE_CHAT) ? 1u : 0u;
#endif
    UiCatchupInfo cu_chk;
    u32 catchup_act = is_comp ? ui_get_catchup_info(node, &cu_chk) : 0u;

    u32 pwroff = (node && (node->flags & NODE_FLAG_POWEROFF)) ? 1u : 0u;
    const u32 *pin_act_p = (const u32 *)mc_weak_ptr((void *)&g_ui_ble_pin_active);
    u32 pin_act = (pin_act_p && *pin_act_p != 0u) ? 1u : 0u;
    u32 on = 1u;
    if (ui && !pwroff && !pin_act && ota_state == OTA_UI_IDLE) {
        u8 smode = ui_get_mode(ui);
        if (smode == UI_MODE_OFF) {
            on = 0u;
        } else if (!catchup_act) {
            if (smode == UI_MODE_MANUAL) {
                u32 lit = ui_get_lit(ui);
                if (ui_get_manoff(ui)) {
                    on = 0u;
                } else if (ui_manual_expired(now_ms, lit)) {
                    if (!read_only) ui_set_manoff(ui, 1u);
                    on = 0u;
                }
            } else if (ui_auto_expired(now_ms, ui_get_lit(ui))) {
                on = 0u;
            }
        }
    }
    if (!read_only && !on) return 0u;

    u32 page = ui ? ui_get_page(ui) : 0u;
    if (!read_only && ui && ota_state == OTA_UI_IDLE && !catchup_act &&
        ui_get_alert(ui) != 0xFEu) {
        u8 home_pg = ui_get_home(ui);
        if (page != (u32)home_pg) {
            u32 lp = ui_get_last_press(ui);
            u32 elapsed = now_ms - lp;
            if (elapsed >= UI_HOME_AFTER_MS && elapsed < 0x80000000u) {
                page = home_pg;
                ui_set_page(ui, home_pg);
            }
        }
    }

    u32 pcnt = ui_effective_page_count((const McUiState *)ui, node, is_comp);

    if (pwroff) {
        page = UI_PAGE_POWEROFF;
    } else if (pin_act) {
        page = UI_PAGE_BLE_PIN;
    } else if (ota_state == OTA_UI_PROMPT) {
        page = UI_PAGE_OTA_PROMPT;
    } else if (ota_state != OTA_UI_IDLE || (ui && ui_get_alert(ui) == 0xFEu)) {
        page = UI_PAGE_OTA_STATUS;
    } else if (catchup_act) {
        page = UI_PAGE_CATCHUP;
    } else if (page >= pcnt) {
        page = 0u;
    }

    if (!read_only && (!is_comp || page != 1u)) {
        g_ui_msg_idx = 0u;
        g_ui_msg_scroll_off = 0u;
        g_ui_msg_next_off = 0u;
    }

    u32 unread = ui ? ui_get_unread(ui) : 0u;
#if !defined(ROLE_REPEATER)
    if (ui && is_comp) {
#if defined(ROLE_COMPANION)
        if (!read_only && page == 1u) mc_companion_ui_mark_seen();
        unread = mc_companion_ui_pending_messages();
        if (!read_only) ui_set_unread(ui, (u8)(unread > 255u ? 255u : unread));
#else
        u32 (*pend_fn)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_companion_ui_pending_messages);
        if (pend_fn) {
            if (!read_only && page == 1u) {
                void (*seen_fn)(void) = (void (*)(void))mc_weak_ptr((void *)mc_companion_ui_mark_seen);
                if (seen_fn) seen_fn();
            }
            unread = pend_fn();
            if (!read_only) ui_set_unread(ui, (u8)(unread > 255u ? 255u : unread));
        } else {
            const u32 *mcp = (const u32 *)mc_weak_ptr((void *)&g_ui_msg_count);
            if (mcp) {
                u32 total_m = *mcp;
                u32 seen = g_ui_msg_seen;
                if (seen > total_m) seen = 0u;
                if (!read_only) {
                    if (page == 1u) seen = total_m;
                    g_ui_msg_seen = seen;
                }
                unread = total_m - seen;
                if (unread > 9999u) unread = 9999u;
                if (!read_only) ui_set_unread(ui, (u8)(unread > 255u ? 255u : unread));
            }
        }
#endif
    }
#endif
    pl->is_comp   = is_comp;
    pl->page      = page;
    pl->pcnt      = pcnt;
    pl->ota_state = ota_state;
    pl->unread    = unread;
    pl->screen_on = (u8)on;
    pl->pin_act   = (u8)pin_act;
    pl->raw_ota   = (u8)raw_ota;
    return 1u;
}

static void ui_draw_band(const NodeState *node, u8 *buf, u8 mode,
                         u32 by0, u32 bh, const UiFramePlan *pl, u32 read_only) {
#if defined(UI_FIXED_MODE)
    (void)mode;
    mode = (u8)UI_FIXED_MODE;
    const UiMetrics *m = &k_ui_metric_fixed;
#else
    const UiMetrics *m = &k_ui_metrics[mode];
#endif
    CvCtx ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.buf    = buf;
    ctx.mode   = mode;
    ctx.w      = m->w;
    ctx.h      = m->h;
    ctx.stride = m->stride;
    ctx.xmax   = m->w;
    ctx.scale  = 1u;
    ctx.font   = UI_FONT_5X7;
    ctx.flags  = m->flags;

    if (bh == 0u) bh = ctx.h;
    u32 by1 = by0 + bh;
    if (by1 > ctx.h) by1 = ctx.h;
    ctx.by0 = (u16)by0;
    ctx.by1 = (u16)by1;
    u32 band_rows = (by1 > by0) ? (by1 - by0) : 0u;

    if (mode == 0u) {
        memset(buf, 0, 1024u);
    } else if (m->flags & CV_F_RGB565) {
        memset(buf, 0, band_rows * ctx.stride);
    } else {
        memset(buf, 0xFF, band_rows * ctx.stride);
    }

    s_ui_render_ro = (u8)(read_only ? 1u : 0u);

    /* Setup surface palette */
    if (m->flags & CV_F_RGB565) {
        ctx.fg = COL_TFT_FG;
        ctx.bg = COL_TFT_BG;
        ctx.dim = COL_TFT_DIM;
        ctx.cardbg = COL_TFT_CARDBG;
        ctx.cardbd = COL_TFT_CARDBD;
        ctx.acc = pl->is_comp ? COL_TFT_COMP : COL_TFT_RPTR;
        if (pl->page == UI_PAGE_OTA_STATUS || pl->page == UI_PAGE_OTA_PROMPT) {
            ctx.acc = (pl->ota_state == OTA_UI_ERROR) ? COL_TFT_RED : COL_TFT_AMBER;
        } else if (pl->page == UI_PAGE_POWEROFF) {
            ctx.acc = COL_TFT_RED;
#if !defined(ROLE_COMPANION)
        } else if (!pl->is_comp && pl->page == UI_PAGE_RPTR_ARCHIVE) {
            UiSpoolInfo si_col;
            if (ui_get_spool_info(node, &si_col) && si_col.needs_format) {
                ctx.acc = COL_TFT_AMBER;
            }
#endif
        }
        ui_cv_fill_rect(&ctx, 0, 0, ctx.w, ctx.h, COL_TFT_BG);
    } else {
        ctx.fg = 1u; ctx.bg = 0u; ctx.acc = 1u; ctx.dim = 1u; ctx.cardbg = 0u; ctx.cardbd = 1u;
    }

    UiFlow fl;
    memset(&fl, 0, sizeof(fl));
    fl.cv = &ctx;
#if !defined(UI_FIXED_MODE)
    fl.m  = m;
#endif
    fl_draw_header(&fl, node, pl->is_comp, pl->page, pl->pcnt);
    draw_unified_body(&fl, node, pl->is_comp, pl->page, pl->ota_state, pl->unread);
    s_ui_render_ro = 0u;
}

static u32 ui_render_surface_impl(void *ui, const NodeState *node, u32 now_ms,
                                  u8 *buf, u32 mode_and_band, u32 read_only) {
    if (!ui || !node || !buf) return 0u;

    u8 mode = (u8)(mode_and_band & 0xFFu);
    if (!ui_surface_supported(mode)) return 0u;

    UiFramePlan pl;
    if (!ui_prepare_frame(ui, node, now_ms, read_only, &pl)) {
        /* Keep OLED buffer cleared when dark (matches prior behavior on tests/hardware). */
        if (mode == 0u) memset(buf, 0, 1024u);
        return 0u;
    }
    u32 by0 = (mode_and_band >> 8) & 0xFFFu;
    u32 bh  = (mode_and_band >> 20) & 0xFFFu;
    ui_draw_band(node, buf, mode, by0, bh, &pl, read_only);
    return 1u;
}

u32 mc_ui_render_surface(void *ui, const NodeState *node, u32 now_ms,
                         u8 *buf, u32 mode_and_band) {
    return ui_render_surface_impl(ui, node, now_ms, buf, mode_and_band, 0u);
}

u32 mc_ui_render_last_band(u32 mode, u32 band_y0, u32 band_h, u8 *buf) {
    u32 mab = (mode & 0xFFu) | ((band_y0 & 0xFFFu) << 8) | ((band_h & 0xFFFu) << 20);
    return mc_ui_render_surface(g_ui_last_st, g_ui_last_node, g_ui_last_ms, buf, mab);
}

void mc_ui_get_snapshot(const NodeState *node, UiScreenSnapshot *out) {
    memset(out, 0, sizeof(*out));
    const NodeState *nd = node ? node : g_ui_last_node;
    void *ui = g_ui_last_st;
    u32 now_ms = nd ? nd->uptime_ms : g_ui_last_ms;
    if (now_ms == 0u) now_ms = g_ui_last_ms;
    out->now_ms = now_ms;

    UiFramePlan pl;
    ui_prepare_frame(ui, nd, now_ms, 1u, &pl);

    out->is_comp   = (u8)pl.is_comp;
    out->page_cnt  = (u8)pl.pcnt;
    out->ota_state = pl.raw_ota;
    out->pin_act   = pl.pin_act;
    out->page      = (u8)pl.page;
    out->screen_on = pl.screen_on;
    if (ui) {
        out->has_st  = 1u;
        out->ui_mode = ui_get_mode(ui);
        out->unread  = (u8)(pl.unread > 255u ? 255u : pl.unread);
    }

    const u32 *er_p = (const u32 *)mc_weak_ptr((void *)&g_ui_ota_err);
    const u32 *dn_p = (const u32 *)mc_weak_ptr((void *)&g_ui_ota_done);
    const u32 *tt_p = (const u32 *)mc_weak_ptr((void *)&g_ui_ota_total);
#if !defined(ROLE_REPEATER)
    const u8  *ck_p = (const u8  *)mc_weak_ptr((void *)&g_ui_ota_chk);
    out->ota_chk    = ck_p ? *ck_p : 0u;
#endif
    out->ota_err    = er_p ? (u8)(*er_p) : 0u;
    out->ota_done   = dn_p ? *dn_p : 0u;
    out->ota_total  = tt_p ? *tt_p : 0u;
}

u32 mc_ui_remote_render_band(const NodeState *node, u32 mode, u32 band_y0, u32 band_h, u8 *buf) {
    const NodeState *nd = node ? node : g_ui_last_node;
    if (!nd || !buf) return 0u;
    if (!ui_surface_supported((u8)mode)) return 0u;

    McUiState snap_st;
    if (g_ui_last_st) {
        memcpy(&snap_st, g_ui_last_st, sizeof(snap_st));
    } else {
        memset(&snap_st, 0, sizeof(snap_st));
    }
    u32 now_ms = nd->uptime_ms ? nd->uptime_ms : g_ui_last_ms;
    u32 mab = (mode & 0xFFu) | ((band_y0 & 0xFFFu) << 8) | ((band_h & 0xFFFu) << 20);
    return ui_render_surface_impl(&snap_st, nd, now_ms, buf, mab, 1u);
}

void mc_ui_remote_ctl_action(const NodeState *node, u32 action, u32 arg) {
    void *ui = g_ui_last_st;
    const NodeState *nd = node ? node : g_ui_last_node;
    u32 now_ms = nd ? nd->uptime_ms : g_ui_last_ms;
#if defined(ROLE_COMPANION)
    u32 is_comp = 1u;
#elif defined(ROLE_REPEATER)
    u32 is_comp = 0u;
#else
    u32 is_comp = (nd && nd->role == MC_ADV_TYPE_CHAT) ? 1u : 0u;
#endif
    u32 pcnt = ui_effective_page_count((const McUiState *)ui, nd, is_comp);

    if (action == 3u) {
        u32 *os32 = (u32 *)mc_weak_ptr((void *)&g_ui_ota_state);
        u32 *er32 = (u32 *)mc_weak_ptr((void *)&g_ui_ota_err);
        u32 *dc32 = (u32 *)mc_weak_ptr((void *)&g_ui_ota_decision);
        if (os32) *os32 = OTA_UI_IDLE;
        if (er32) *er32 = 0u;
        if (dc32) *dc32 = 0u;
        g_ui_ota_err_since_ms = 0u;
        ui_stop_catchup_action();
    }
    if (ui) {
        u32 timeout = ui_get_timeout(ui);
        if (action == 1u) {
            u8 p = (u8)(ui_get_page(ui) + 1u);
            if (p >= pcnt) p = 0u;
            ui_set_page(ui, p);
        } else if (action == 2u) {
            u8 cur = ui_get_page(ui);
            u8 p = (u8)((cur == 0u) ? (pcnt - 1u) : (cur - 1u));
            ui_set_page(ui, p);
        } else if (action == 4u && arg < pcnt) {
            ui_set_page(ui, (u8)arg);
        }
        ui_set_manoff(ui, 0u);
        ui_set_waking(ui, 0u);
        ui_set_lit(ui, ui_arm_deadline(now_ms, timeout));
        ui_set_last_press(ui, now_ms);
    }
    void (*dirty_fn)(void) = (void (*)(void))mc_weak_ptr((void *)app_ui_mark_dirty);
    if (dirty_fn) dirty_fn();
}

u32 mc_ui_render(void *ui, const NodeState *node, u32 now_ms, u8 *fb) {
    g_ui_last_st = ui;
    g_ui_last_node = node;
    g_ui_last_ms = now_ms;
#if defined(UI_FIXED_MODE) && (UI_FIXED_MODE != 0u)
    if (!ui || !node || !fb) return 0u;
    UiFramePlan pl;
    if (!ui_prepare_frame(ui, node, now_ms, 0u, &pl)) return 0u;
#if UI_FIXED_MODE == 1u || UI_FIXED_MODE == 2u
    /* TFT drivers (T096 ST7735, T114 ST7789) hash fb[0..1023] to skip unchanged frames.
     * Render native TFT bands into fb (<= 960 B/band) and fold an exact FNV-1a digest
     * into fb[0..3] so any visible pixel change triggers a full TFT refresh. */
    const UiMetrics *m = &k_ui_metric_fixed;
    u32 step = (UI_FIXED_MODE == 1u) ? 3u : 2u;
    u32 hval = 0x811C9DC5u;
    for (u32 y = 0u; y < m->h; y += step) {
        u32 bh = m->h - y;
        if (bh > step) bh = step;
        ui_draw_band(node, fb, (u8)UI_FIXED_MODE, y, bh, &pl, 1u);
        u32 nbytes = bh * (u32)m->stride;
        for (u32 i = 0u; i < nbytes; i++) {
            hval ^= fb[i];
            hval *= 0x01000193u;
        }
    }
    memset(fb, 0, 1024u);
    mc_wr_le32(fb, hval | 1u);
#endif
    return 1u;
#else
    return mc_ui_render_surface(ui, node, now_ms, fb, 0u);
#endif
}
