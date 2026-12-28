/* ============================================================================
 * MeshCore Shared Freestanding C — Role-Split Russian UI Engine & Screens
 * Replaces arch/{arm,rv32,xtensa}/proto/ui_engine.S, ui/{ui_state,ui_render}.inc
 * and ui/screens/scr_*.inc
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

/* Compile only the non-OLED display layouts needed by the target board; OLED (mode 0)
 * stays enabled everywhere for fast remote screen capture (`screen_grab.py`) and
 * T096/T114 TFT dirty-frame hashing. QEMU / unit-test builds (no TARGET_BOARD_*)
 * keep all 3 layouts compiled. */
#if defined(TARGET_BOARD_PROMICRO) || defined(TARGET_BOARD_HELTEC_V3) || \
    defined(TARGET_BOARD_HELTEC_V4) || defined(TARGET_BOARD_HELTEC_V4_R8) || \
    defined(TARGET_BOARD_T3S3) || defined(TARGET_BOARD_XIAO_C6)
#  define UI_HAS_TFT160    0
#  define UI_HAS_LARGE     0
#  define UI_HAS_PAPER250  0
#  define UI_HAS_COLOR_TFT 0
#elif defined(TARGET_BOARD_T096)
#  define UI_HAS_TFT160    1
#  define UI_HAS_LARGE     0
#  define UI_HAS_PAPER250  0
#  define UI_HAS_COLOR_TFT 1
#elif defined(TARGET_BOARD_T114) || defined(TARGET_BOARD_M5STACK_E22)
#  define UI_HAS_TFT160    0
#  define UI_HAS_LARGE     1
#  define UI_HAS_PAPER250  0
#  define UI_HAS_COLOR_TFT 1
#elif defined(TARGET_BOARD_T_ECHO)
#  define UI_HAS_TFT160    0
#  define UI_HAS_LARGE     1
#  define UI_HAS_PAPER250  0
#  define UI_HAS_COLOR_TFT 0
#elif defined(TARGET_BOARD_MESH_POCKET) || defined(TARGET_BOARD_HELTEC_PAPER)
#  define UI_HAS_TFT160    0
#  define UI_HAS_LARGE     0
#  define UI_HAS_PAPER250  1
#  define UI_HAS_COLOR_TFT 0
#else
#  define UI_HAS_TFT160    1
#  define UI_HAS_LARGE     1
#  define UI_HAS_PAPER250  1
#  define UI_HAS_COLOR_TFT 1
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

static u32 ui_rptr_spool_tab_visible(const NodeState *node) {
    UiSpoolInfo si;
    return ui_get_spool_info(node, &si);
}

static u32 ui_effective_page_count(const McUiState *s, const NodeState *node, u32 is_comp) {
    if (is_comp) {
        return (s && s->page_count) ? (u32)s->page_count : (u32)UI_COMP_PAGES;
    }
    if (ui_rptr_spool_tab_visible(node)) return (u32)UI_RPTR_MAX_PAGES;
    return (s && s->page_count) ? (u32)s->page_count : (u32)UI_RPTR_PAGES;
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
    /* Dirty also covers preferences and BLE changes. Compare the requested
     * mode, since E-Paper AUTO uses the MANUAL renderer internally. */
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
        /* Auto on E-Paper: always on */
        ui->mode       = UI_MODE_MANUAL;
        ui->manual_off = 0u;
        ui->lit_until  = 0u;
    } else {
        /* Auto on OLED/TFT: wake for timeout_ms */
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
    if (down) {
        if (!b->is_down) {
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
            return UI_INTENT_NONE;
        }
        b->clicks++;
        b->last_up = now_ms;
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
 * 2. Screen Renderers (OLED 128x64, TFT 160x80, Large 240x135 / EPD)
 * ============================================================================ */

static const char *ui_strip_fw_prefix(const char *s) {
    static const char k_pfx[] = "ommesh-fw ";
    if (!s) return "";
    for (u32 i = 0; i < 10u; i++) {
        if (s[i] != k_pfx[i]) return s;
    }
    return s[10] ? (s + 10) : s;
}

static void ui_fmt_ota_transition(char *dst, u32 cap, const char *ver) {
    const char *cur = MCFW_VERSION_STR;
    const char *sep = " -> ";
    const char *tgt = ui_strip_fw_prefix(ver);
    u32 pos = 0;
    while (*cur && pos + 1u < cap) dst[pos++] = *cur++;
    while (*sep && pos + 1u < cap) dst[pos++] = *sep++;
    while (*tgt && pos + 1u < cap) dst[pos++] = *tgt++;
    dst[pos] = '\0';
}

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

static void ui_draw_msg_meta(CvCtx *ctx, const NodeState *node,
                             i32 x0, i32 x1, i32 y, i32 pill_h,
                             u32 compact, u32 show_idx, u32 idx, u32 avail,
                             const char *m_from, const char *sender, u32 m_ts) {
    u32 sc = ctx->scale ? ctx->scale : 1u;
    char rbuf[32];
    char *p = ui_fmt_msg_ts_ex(rbuf, node, m_ts, compact);
    if (show_idx && avail >= 2u) {
        if (p != rbuf) p = ui_fmt_cstr(p, (sc >= 2u) ? " " : " \xC2\xB7 ");
        p = ui_fmt_u32(p, idx + 1u);
        p = ui_fmt_chr(p, '/');
        ui_fmt_u32(p, avail);
    }
    i32 meta_max = x1;
    if (rbuf[0] != '\0') {
        u32 rw = ui_cv_utf8_width(rbuf, sc);
        ui_cv_right_col(ctx, x1, y, rbuf, ctx->dim);
        meta_max = x1 - (i32)rw - ((sc >= 2u) ? 6 : 5);
        if (meta_max < x0) meta_max = x0;
    }

    if (m_from && m_from[0] == '#') {
        i32 pad = (pill_h >= 11) ? 4 : 2;
        i32 pw = (i32)ui_cv_utf8_width(m_from, sc) + pad * 2;
        if (x0 + pw > meta_max) pw = meta_max - x0;
        if (pw >= (i32)(8u * sc)) {
            i32 py = y - ((pill_h - (i32)(7u * sc)) >> 1);
            ui_cv_round_fill(ctx, x0, py, pw, pill_h, ctx->acc);
            u32 pfg = (ctx->mode == 1u || ctx->mode == 2u) ? COL_TFT_DARKTXT : ctx->bg;
            ctx->xmax = (u16)(x0 + pw - (pad >> 1));
            ui_cv_text_col(ctx, x0 + pad, y, m_from, pfg);
            i32 sx = x0 + pw + ((pill_h >= 11) ? 5 : 3);
            if (sender && sender[0] != '\0' && sx + (i32)(12u * sc) < meta_max) {
                ctx->xmax = (u16)meta_max;
                ui_cv_text_fg(ctx, sx, y, sender);
            }
        }
    } else if (m_from) {
        ctx->xmax = (u16)meta_max;
        ui_cv_text_col(ctx, x0, y, m_from, ctx->acc);
    }
    ctx->xmax = ctx->w;
}
#endif /* !ROLE_REPEATER */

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

static void ui_fmt_catchup_lines(const UiCatchupInfo *ci,
                                 const char **st_out, char *pg_buf,
                                 char *cnt_buf, const char **peer_out) {
    *st_out = ci->paused_queue
        ? "\xD0\x9F\xD0\xB0\xD1\x83\xD0\xB7\xD0\xB0 \xD0\xBE\xD1\x87\xD0\xB5\xD1\x80\xD0\xB5\xD0\xB4\xD0\xB8"
        : "\xD0\x97\xD0\xB0\xD0\xB3\xD1\x80\xD1\x83\xD0\xB7\xD0\xBA\xD0\xB0...";
    char *p = ui_fmt_cstr(pg_buf, "\xD1\x81\xD1\x82\xD1\x80. ");
    ui_fmt_u32(p, ci->page_seq ? (u32)ci->page_seq : 1u);

    p = ui_fmt_chr(cnt_buf, '+');
    p = ui_fmt_u32(p, (u32)ci->rx_items);
    p = ui_fmt_cstr(p, " \xD1\x81\xD0\xBE\xD0\xBE\xD0\xB1\xD1\x89.");
    if (ci->history_gap) ui_fmt_cstr(p, " !");

    *peer_out = (ci->peer_name[0] != '\0') ? ci->peer_name
                                           : "\xD0\xA1\xD0\xBF\xD1\x83\xD0\xBB\xD0\xB5\xD1\x80";
}

#if !defined(ROLE_COMPANION)
static void draw_oled_rptr_archive(CvCtx *ctx, const UiSpoolInfo *si) {
    char b1[48], b2[48];
    if (si->needs_format) {
        ui_cv_text_fg(ctx, 1, 15, "\xD0\x9F\xD0\xB0\xD0\xBC\xD1\x8F\xD1\x82\xD1\x8C \xD0\xBD\xD0\xB5 \xD1\x80\xD0\xB0\xD0\xB7\xD0\xBC\xD0\xB5\xD1\x87\xD0\xB5\xD0\xBD\xD0\xB0");
        ui_cv_text_fg(ctx, 1, 29, "spooler format");
        ui_cv_hold_pill(ctx, 0, 48, 13, "\xD0\x9E\xD0\xBA\xD0\xBD\xD0\xBE BLE");
        return;
    }
    char *p = ui_fmt_cstr(b1, "DM: "); ui_fmt_u32(p, si->dm_cnt);
    p = ui_fmt_cstr(b2, "\xD0\x9A\xD0\xB0\xD0\xBD: "); ui_fmt_u32(p, si->grp_cnt);
    ui_cv_kv_row(ctx, 1, 127, 16, b1, b2);

    ui_cv_progress(ctx, 1, 29, 126, 10, si->fill_pct, 100u);

    p = ui_fmt_cstr(b1, si->public_mode ? "\xD0\x9E\xD1\x82\xD0\xBA\xD1\x80 \xC2\xB7 " : "ACL \xC2\xB7 ");
    p = ui_fmt_u32(p, si->ttl_hours);
    ui_fmt_cstr(p, "\xD1\x87");
    p = ui_fmt_cstr(b2, "\xD0\x92\xD1\x8B\xD0\xB4: "); ui_fmt_u32(p, si->served_cnt);
    ui_cv_kv_row(ctx, 1, 127, 48, b1, b2);
}
#endif

static void draw_oled_body(CvCtx *ctx, const NodeState *node, u32 is_comp,
                           u32 page, u32 ota_state, u32 unread) {
    char b1[48], b2[48];

    /* --- Modal screens --- */
    if (page == UI_PAGE_POWEROFF) {
        ui_cv_center_col(ctx, 64, 24, "\xD0\x9F\xD0\xB8\xD1\x82\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 \xD0\xB2\xD1\x8B\xD0\xBA\xD0\xBB.", 1);
        ui_cv_center_col(ctx, 64, 40, "\xD0\x9D\xD0\xB0\xD0\xB6\xD0\xBC. \xD0\xB4\xD0\xBB\xD1\x8F \xD0\xB2\xD0\xBA\xD0\xBB.", 1);
        return;
    }
    if (page == UI_PAGE_CATCHUP) {
        UiCatchupInfo ci;
        ui_get_catchup_info(node, &ci);
        const char *st = NULL, *peer = NULL;
        u32 done = 0u, total = 0u;
        ui_catchup_progress(&ci, &done, &total);
        ui_fmt_catchup_lines(&ci, &st, b2, b1, &peer);
        ui_cv_right_col(ctx, 127, 15, b2, 1);
        ctx->xmax = 84;
        ui_cv_text_fg(ctx, 1, 15, st);
        ctx->xmax = 128;
        ui_cv_progress(ctx, 1, 27, 126, 10, done, total);
        ui_cv_kv_row(ctx, 1, 127, 41, b1, peer);
        ui_cv_center_col(ctx, 64, 53, "\xD0\x9D\xD0\xB0\xD0\xB6\xD0\xBC: \xD0\xA1\xD1\x82\xD0\xBE\xD0\xBF", 1);
        return;
    }
    if (page == UI_PAGE_OTA_PROMPT) {
        u32 done = 0, total = 0;
        const char *ver = NULL;
        ui_ota_info(ota_state, &done, &total, &ver);
        ui_fmt_ota_transition(b1, sizeof(b1), ver);
        ctx->xmax = 96;
        ui_cv_text_fg(ctx, 1, 15, b1);
        ctx->xmax = 128;
        const u8 *sp = (const u8 *)mc_weak_ptr((void *)g_ui_ota_src);
        if (sp && sp[0]) ui_cv_right_col(ctx, 127, 15, (const char *)sp, 1);

        ui_cv_text_fg(ctx, 1, 28, "\xD0\x9D\xD0\xB0\xD0\xB6\xD0\xBC: \xD0\x9E\xD1\x82\xD0\xBC\xD0\xB5\xD0\xBD\xD0\xB0");
        if (total != 0) {
            char *p = ui_fmt_u32(b2, total >> 10);
            ui_fmt_cstr(p, " \xD0\x9A\xD0\xB8\xD0\x91");
            ui_cv_right_col(ctx, 127, 28, b2, 1);
        }
        ui_cv_hold_pill(ctx, 12, 44, 14, "\xD0\xA3\xD0\xB4\xD0\xB5\xD1\x80\xD0\xB6: \xD0\x9F\xD1\x80\xD0\xB8\xD0\xBD\xD1\x8F\xD1\x82\xD1\x8C");
        return;
    }
    if (page == UI_PAGE_BLE_PIN) {
        ui_cv_icon_ble(ctx, 6, 18, 1);
        ui_cv_text_fg(ctx, 26, 17, "\xD0\x9A\xD0\xBE\xD0\xB4 \xD1\x81\xD0\xBE\xD0\xBF\xD1\x80\xD1\x8F\xD0\xB6\xD0\xB5\xD0\xBD\xD0\xB8\xD1\x8F");
        ui_fmt_ble_pin6(b1);
        ctx->scale = 2;
        ui_cv_text_fg(ctx, 26, 32, b1);
        ctx->scale = 1;
        return;
    }
    if (page == UI_PAGE_OTA_STATUS) {
        u32 done = 0, total = 0;
        const char *ver = NULL;
        const char *st = ui_ota_info(ota_state, &done, &total, &ver);
        ui_fmt_ota_right(b2, ota_state, done, total);
        ui_cv_right_col(ctx, 127, 14, b2, 1);
        ctx->xmax = 96;
        ui_cv_text_fg(ctx, 1, 14, st);
        ctx->xmax = 128;
        ui_cv_progress(ctx, 0, 25, 128, 10, done, total);
        char *p = ui_fmt_u32(b1, done >> 10);
        p = ui_fmt_cstr(p, " / ");
        p = ui_fmt_u32(p, total >> 10);
        ui_fmt_cstr(p, " \xD0\x9A\xD0\xB8\xD0\x91");
        ui_cv_kv_row(ctx, 1, 127, 39, b1, ver);
        ui_cv_kv_row(ctx, 1, 127, 51, "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F", OMMESH_FW_VER);
        return;
    }

    /* --- Shared Nodes/Neighbors page --- */
#if defined(ROLE_COMPANION)
    if (page == 2u) {
#elif defined(ROLE_REPEATER)
    if (page == 1u) {
#else
    if ((is_comp && page == 2u) || (!is_comp && page == 1u)) {
#endif
        u8 nidx[3];
        u32 total = ui_collect_neighbors(node, nidx, 3u);
        if (total == 0u) {
            ui_cv_center_col(ctx, 64, 31, "\xD0\x9F\xD1\x83\xD1\x81\xD1\x82\xD0\xBE", 1);
            return;
        }
        u32 shown = (total > 3u) ? 3u : total;
        for (u32 i = 0; i < shown; i++) {
            ui_fmt_nbr_entry(node, nidx[i], b1, b2, 0);
            ui_cv_kv_row(ctx, 2, 126, (i32)(16u + i * 12u), b1, b2);
        }
        return;
    }

#if !defined(ROLE_REPEATER)
    if (is_comp) {
        if (page == 0u) { /* Home */
            const u8 *sc = (const u8 *)mc_weak_ptr((void *)&g_comp_ui_show_clock);
            if (sc && *sc) {
                ui_fmt_home_clock(b1, node);
                if (unread == 0) {
                    ctx->scale = 4;
                    ui_cv_center_col(ctx, 64, 24, b1, 1);
                    ctx->scale = 1;
                } else {
                    ctx->scale = 2;
                    ui_cv_center_col(ctx, 64, 19, b1, 1);
                    ctx->scale = 1;
                    ui_fmt_u32(b2, unread);
                    i32 tw = (i32)ui_cv_utf8_width(b2, 2) + 26;
                    i32 x0 = (128 - tw) >> 1;
                    ui_cv_icon_env(ctx, x0, 41, 20, 14, unread);
                    ctx->scale = 2;
                    ui_cv_text_fg(ctx, x0 + 26, 41, b2);
                    ctx->scale = 1;
                }
            } else {
                ui_fmt_u32(b1, unread);
                i32 tw = (i32)ui_cv_utf8_width(b1, 2) + 32;
                i32 x0 = (128 - tw) >> 1;
                ui_cv_icon_env(ctx, x0, 27, 24, 16, unread);
                ctx->scale = 2;
                ui_cv_text_fg(ctx, x0 + 32, 28, b1);
                ctx->scale = 1;
            }
            return;
        }
        if (page == 1u) { /* Messages */
            const char *m_from = NULL, *m_text = NULL;
            u32 m_ts = 0u, m_idx = 0u;
            u32 avail = ui_cur_msg(&m_from, &m_text, &m_ts, &m_idx);
            if (avail == 0u) {
                ui_cv_icon_env(ctx, 55, 18, 18, 12, 0);
                ui_cv_center_col(ctx, 64, 37, "\xD0\x9D\xD0\xB5\xD1\x82 \xD1\x81\xD0\xBE\xD0\xBE\xD0\xB1\xD1\x89\xD0\xB5\xD0\xBD\xD0\xB8\xD0\xB9", 1);
                return;
            }
            const char *body = ui_split_channel_sender(m_from, m_text, b1, sizeof(b1));
            const char *slice = ui_msg_slice_body(body);
            const char *next_p = NULL;
            ui_draw_msg_meta(ctx, node, 1, 127, 14, 9, 1u, 0u, m_idx, avail, m_from, b1, m_ts);
            u32 lines = ui_cv_draw_wrapped_page(ctx, 5, 26, 122, 11, 3, slice, 1u, &next_p);
            if (!s_ui_render_ro) {
                g_ui_msg_next_off = (next_p && *next_p) ? (u32)(next_p - body) : 0u;
            }
            if (lines == 0u) lines = 1u;
            ui_cv_fill_rect(ctx, 1, 26, 2, (i32)(lines * 11u - 3u), 1);
            return;
        }
        if (page == 3u) { /* Radio */
            char *p = ui_fmt_freq_mhz(b1, node->radio.freq_hz);
            ui_fmt_cstr(p, " \xD0\x9C\xD0\x93\xD1\x86");
            p = ui_fmt_i32(b2, (i32)node->radio.tx_power);
            ui_fmt_cstr(p, " \xD0\xB4\xD0\x91\xD0\xBC");
            ui_cv_kv_row(ctx, 1, 127, 15, b1, b2);

            p = ui_fmt_cstr(b1, "SF"); p = ui_fmt_u32(p, node->radio.sf);
            p = ui_fmt_cstr(p, " \xC2\xB7 BW "); p = ui_fmt_bw_khz(p, node->radio.bw_hz);
            p = ui_fmt_cstr(p, " \xC2\xB7 CR"); ui_fmt_u32(p, node->radio.cr);
            ui_cv_text_fg(ctx, 1, 27, b1);

            ui_fmt_rssi_lbl(b1, node, 0);
            p = ui_fmt_u32(b2, node->rx_count); p = ui_fmt_chr(p, '/'); ui_fmt_u32(p, node->tx_count);
            ui_cv_kv_row(ctx, 1, 127, 39, b1, b2);
            return;
        }
        if (page == 4u) { /* GPS */
            ui_cv_sat(ctx, 1, 15, 10);
            u32 st = ui_gps_info(node, b2);
            ui_cv_text_fg(ctx, 15, 17, b2);
            if (st == 1u || st == 3u) {
                char *p = ui_fmt_udeg(b1, node->lat_udeg);
                p = ui_fmt_chr(p, ','); p = ui_fmt_chr(p, ' ');
                ui_fmt_udeg(p, node->lon_udeg);
                ui_cv_text_fg(ctx, 1, 31, b1);
                ui_cv_hold_pill(ctx, 0, 49, 13, "\xD0\x92\xD1\x8B\xD0\xBA\xD0\xBB GPS");
            } else if (st == 2u) {
                ui_cv_text_fg(ctx, 1, 31, "\xD0\x9F\xD0\xB8\xD1\x82\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 \xD0\xBE\xD1\x82\xD0\xBA\xD0\xBB.");
                ui_cv_hold_pill(ctx, 0, 49, 13, "\xD0\x92\xD0\xBA\xD0\xBB GPS");
            } else {
                ui_cv_text_fg(ctx, 1, 31, "\xD0\x9E\xD0\xB6\xD0\xB8\xD0\xB4\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 NMEA");
                ui_cv_hold_pill(ctx, 0, 49, 13, "\xD0\x92\xD1\x8B\xD0\xBA\xD0\xBB GPS");
            }
            return;
        }
        if (page == UI_PAGE_COMP_OTA) {
            const u32 *tp = (const u32 *)mc_weak_ptr((void *)&g_ui_ota_total);
            if (ota_state != OTA_UI_IDLE || (tp && *tp != 0)) {
                draw_oled_body(ctx, node, is_comp, UI_PAGE_OTA_STATUS, ota_state, unread);
                return;
            }
            const char *top = NULL, *left = NULL, *right = NULL;
            u32 show = ui_ota_chk_info(&top, &left, &right);
            ui_cv_text_fg(ctx, 1, 15, top);
            if (left) {
                ui_cv_kv_row(ctx, 1, 127, 26, left, right);
                ui_cv_kv_row(ctx, 1, 127, 37, "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F", OMMESH_FW_VER);
            } else {
                ui_cv_kv_row(ctx, 1, 127, 30, "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F", OMMESH_FW_VER);
            }
            if (show) ui_cv_hold_pill(ctx, 0, 49, 13,
                                      (show == 2u) ? "\xD0\xA3\xD1\x81\xD1\x82\xD0\xB0\xD0\xBD\xD0\xBE\xD0\xB2\xD0\xB8\xD1\x82\xD1\x8C"
                                                   : "\xD0\x9F\xD1\x80\xD0\xBE\xD0\xB2\xD0\xB5\xD1\x80\xD0\xB8\xD1\x82\xD1\x8C");
            return;
        }
        /* Advert (page 6) */
        ui_cv_icon_beacon(ctx, 16, 25, 10, 0);
        ui_cv_text_fg(ctx, 34, 17, "\xD0\x9B\xD0\xBE\xD0\xBA\xD0\xB0\xD0\xBB\xD1\x8C\xD0\xBD\xD1\x8B\xD0\xB9");
        ui_cv_text_fg(ctx, 34, 29, ui_adv_comp_sub());
        ui_cv_hold_pill(ctx, 0, 49, 13, "\xD0\x9E\xD1\x82\xD0\xBF\xD1\x80\xD0\xB0\xD0\xB2\xD0\xB8\xD1\x82\xD1\x8C");
        return;
    }
#endif

#if !defined(ROLE_COMPANION)
    /* --- Repeater pages --- */
    if (page == 0u) {
        UiSpoolInfo si;
        u32 has_sp = ui_get_spool_info(node, &si);
        char *p = ui_fmt_cstr(b2, "#"); ui_fmt_hex(p, node->pub_key, 2);
        if (has_sp) {
            ui_cv_kv_row(ctx, 1, 127, 15, "ID \xD1\x83\xD0\xB7\xD0\xBB\xD0\xB0", b2);
            ui_fmt_uptime(b2, node->uptime_ms);
            ui_cv_kv_row(ctx, 1, 127, 27, "\xD0\x90\xD0\xBF\xD1\x82\xD0\xB0\xD0\xB9\xD0\xBC", b2);
            ui_cv_kv_row(ctx, 1, 127, 39, "\xD0\xA1\xD0\xB1\xD0\xBE\xD1\x80\xD0\xBA\xD0\xB0", OMMESH_FW_VER);
            ui_fmt_spool_home_val(b2, &si);
            ui_cv_kv_row(ctx, 1, 127, 51, "\xD0\x90\xD1\x80\xD1\x85\xD0\xB8\xD0\xB2", b2);
        } else {
            ui_cv_kv_row(ctx, 1, 127, 16, "ID \xD1\x83\xD0\xB7\xD0\xBB\xD0\xB0", b2);
            ui_fmt_uptime(b2, node->uptime_ms);
            ui_cv_kv_row(ctx, 1, 127, 29, "\xD0\x90\xD0\xBF\xD1\x82\xD0\xB0\xD0\xB9\xD0\xBC", b2);
            ui_cv_kv_row(ctx, 1, 127, 42, "\xD0\xA1\xD0\xB1\xD0\xBE\xD1\x80\xD0\xBA\xD0\xB0", OMMESH_FW_VER);
        }
    } else if (page == 2u) {
        ui_fmt_u32(b2, node->rx_count);  ui_cv_kv_row(ctx, 1, 127, 15, "RX", b2);
        ui_fmt_u32(b2, node->tx_count);  ui_cv_kv_row(ctx, 1, 127, 26, "TX", b2);
        ui_fmt_u32(b2, node->fwd_count); ui_cv_kv_row(ctx, 1, 127, 37, "FWD", b2);
        ui_fmt_rx_err_pct(b2, node);     ui_cv_kv_row(ctx, 1, 127, 48, "ERR", b2);
    } else if (page == 3u) {
        ui_fmt_freq_mhz(b1, node->radio.freq_hz);
        ctx->scale = 2;
        i32 ex = ui_cv_text_fg(ctx, 1, 15, b1);
        ctx->scale = 1;
        ui_cv_text_fg(ctx, ex + 3, 21, "\xD0\x9C\xD0\x93\xD1\x86");
        char *p = ui_fmt_cstr(b1, "SF"); p = ui_fmt_u32(p, node->radio.sf);
        p = ui_fmt_cstr(p, " \xC2\xB7 CR"); p = ui_fmt_u32(p, node->radio.cr);
        p = ui_fmt_cstr(p, " \xC2\xB7 BW "); ui_fmt_bw_khz(p, node->radio.bw_hz);
        ui_cv_text_fg(ctx, 1, 33, b1);
        p = ui_fmt_i32(b1, (i32)node->radio.tx_power); ui_fmt_cstr(p, " \xD0\xB4\xD0\x91\xD0\xBC");
        ui_fmt_noise(b2, 1);
        ui_cv_kv_row(ctx, 1, 127, 45, b1, b2);
    } else if (page == UI_PAGE_RPTR_ARCHIVE) {
        UiSpoolInfo si;
        ui_get_spool_info(node, &si);
        draw_oled_rptr_archive(ctx, &si);
    } else {
        ui_fmt_powersave_val(b2, node);
        ui_cv_kv_row(ctx, 1, 127, 16, "\xD0\xAD\xD0\xBD\xD0\xB5\xD1\x80\xD0\xB3\xD0\xBE\xD1\x81\xD0\xB1.", b2);
        ui_fmt_duty_val(b2);
        ui_cv_kv_row(ctx, 1, 127, 30, "\xD0\x9B\xD0\xB8\xD0\xBC\xD0\xB8\xD1\x82 \xD1\x8D\xD1\x84\xD0\xB8\xD1\x80\xD0\xB0", b2);
        ui_cv_hold_pill(ctx, 0, 49, 13, "\xD0\x9E\xD0\xBA\xD0\xBD\xD0\xBE BLE");
    }
#endif
}

#if UI_HAS_TFT160
#if !defined(ROLE_COMPANION)
static void draw_tft160_rptr_archive(CvCtx *ctx, const UiSpoolInfo *si) {
    char b1[48], b2[48];
    if (si->needs_format) {
        ui_cv_text_col(ctx, 10, 21, "\xD0\x9F\xD0\xB0\xD0\xBC\xD1\x8F\xD1\x82\xD1\x8C \xD0\xBD\xD0\xB5 \xD1\x80\xD0\xB0\xD0\xB7\xD0\xBC\xD0\xB5\xD1\x87\xD0\xB5\xD0\xBD\xD0\xB0", ctx->acc);
        ui_cv_text_col(ctx, 10, 35, "\xD0\x9A\xD0\xBE\xD0\xBC\xD0\xB0\xD0\xBD\xD0\xB4\xD0\xB0: spooler format", ctx->dim);
        ui_cv_hold_pill(ctx, 10, 53, 14, "\xD0\x9E\xD0\xBA\xD0\xBD\xD0\xBE BLE");
        return;
    }
    char *p = ui_fmt_cstr(b1, "DM: "); ui_fmt_u32(p, si->dm_cnt);
    p = ui_fmt_cstr(b2, "\xD0\x9A\xD0\xB0\xD0\xBD: "); ui_fmt_u32(p, si->grp_cnt);
    ui_cv_text_col(ctx, 10, 21, b1, ctx->acc);
    ui_cv_right_col(ctx, 150, 21, b2, ctx->fg);

    ui_cv_progress(ctx, 10, 34, 140, 11, si->fill_pct, 100u);

    p = ui_fmt_cstr(b1, si->public_mode ? "\xD0\x9E\xD1\x82\xD0\xBA\xD1\x80 \xC2\xB7 " : "ACL \xC2\xB7 ");
    p = ui_fmt_u32(p, si->ttl_hours);
    ui_fmt_cstr(p, "\xD1\x87");
    p = ui_fmt_cstr(b2, "\xD0\x92\xD1\x8B\xD0\xB4: "); ui_fmt_u32(p, si->served_cnt);
    ui_cv_kv_row(ctx, 10, 150, 51, b1, b2);

    p = ui_fmt_cstr(b1, "\xD0\xAD\xD0\xBF.#"); ui_fmt_u32(p, si->epoch_id);
    ui_cv_text_col(ctx, 10, 64, b1, ctx->dim);
    ui_cv_right_col(ctx, 150, 64,
                    si->timesync_ok ? "TimeSync OK" : "\xD0\x91\xD0\xB5\xD0\xB7 TimeSync",
                    si->timesync_ok ? ctx->acc : ctx->dim);
}
#endif

static void draw_tft160_body(CvCtx *ctx, const NodeState *node, u32 is_comp,
                             u32 page, u32 ota_state, u32 unread) {
    char b1[48], b2[48];

    if (page == UI_PAGE_POWEROFF) {
        ui_cv_center_col(ctx, 80, 31, "\xD0\x9F\xD0\xB8\xD1\x82\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 \xD0\xB2\xD1\x8B\xD0\xBA\xD0\xBB.", ctx->acc);
        ui_cv_center_col(ctx, 80, 49, "\xD0\x9D\xD0\xB0\xD0\xB6\xD0\xBC. \xD0\xB4\xD0\xBB\xD1\x8F \xD0\xB2\xD0\xBA\xD0\xBB.", ctx->dim);
        return;
    }
    if (page == UI_PAGE_CATCHUP) {
        UiCatchupInfo ci;
        ui_get_catchup_info(node, &ci);
        const char *st = NULL, *peer = NULL;
        u32 done = 0u, total = 0u;
        ui_catchup_progress(&ci, &done, &total);
        ui_fmt_catchup_lines(&ci, &st, b2, b1, &peer);
        ui_cv_right_col(ctx, 150, 20, b2, ctx->fg);
        ctx->xmax = 112;
        ui_cv_text_col(ctx, 10, 20, st, ctx->acc);
        ctx->xmax = 160;
        ui_cv_progress(ctx, 10, 33, 140, 11, done, total);
        ui_cv_kv_row(ctx, 10, 150, 49, b1, peer);
        ui_cv_center_col(ctx, 80, 63, "\xD0\x9D\xD0\xB0\xD0\xB6\xD0\xBC: \xD0\xA1\xD1\x82\xD0\xBE\xD0\xBF", ctx->dim);
        return;
    }
    if (page == UI_PAGE_OTA_PROMPT) {
        u32 done = 0, total = 0;
        const char *ver = NULL;
        ui_ota_info(ota_state, &done, &total, &ver);
        char *p = b2; *p = '\0';
        const u8 *sp = (const u8 *)mc_weak_ptr((void *)g_ui_ota_src);
        if (sp && sp[0]) {
            p = ui_fmt_cstr(p, (const char *)sp);
            if (total != 0) p = ui_fmt_cstr(p, " \xC2\xB7 ");
        }
        if (total != 0) {
            p = ui_fmt_u32(p, total >> 10);
            ui_fmt_cstr(p, " \xD0\x9A\xD0\xB8\xD0\x91");
        }
        ui_cv_right_col(ctx, 150, 20, b2, ctx->fg);
        ctx->xmax = 88;
        ui_cv_text_col(ctx, 10, 20, ver, ctx->acc);
        ctx->xmax = 160;
        ui_cv_kv_row(ctx, 10, 150, 33, "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F", OMMESH_FW_VER);
        ui_cv_text_col(ctx, 10, 45, "\xD0\x9D\xD0\xB0\xD0\xB6\xD0\xBC: \xD0\x9E\xD1\x82\xD0\xBC\xD0\xB5\xD0\xBD\xD0\xB0", ctx->dim);
        ui_cv_hold_pill(ctx, 10, 59, 13, "\xD0\xA3\xD0\xB4\xD0\xB5\xD1\x80\xD0\xB6: \xD0\x9F\xD1\x80\xD0\xB8\xD0\xBD\xD1\x8F\xD1\x82\xD1\x8C");
        return;
    }
    if (page == UI_PAGE_BLE_PIN) {
        ui_cv_icon_ble(ctx, 14, 35, 1);
        ui_cv_text_col(ctx, 36, 25, "\xD0\x9A\xD0\xBE\xD0\xB4 \xD1\x81\xD0\xBE\xD0\xBF\xD1\x80\xD1\x8F\xD0\xB6\xD0\xB5\xD0\xBD\xD0\xB8\xD1\x8F", ctx->dim);
        ui_fmt_ble_pin6(b1);
        ctx->scale = 2;
        ui_cv_text_col(ctx, 36, 40, b1, ctx->acc);
        ctx->scale = 1;
        return;
    }
    if (page == UI_PAGE_OTA_STATUS) {
        u32 done = 0, total = 0;
        const char *ver = NULL;
        const char *st = ui_ota_info(ota_state, &done, &total, &ver);
        ui_fmt_ota_right(b2, ota_state, done, total);
        ui_cv_right_col(ctx, 150, 20, b2, ctx->fg);
        ctx->xmax = 114;
        ui_cv_text_col(ctx, 10, 20, st, ctx->acc);
        ctx->xmax = 160;
        ui_cv_progress(ctx, 10, 32, 140, 11, done, total);
        char *p = ui_fmt_u32(b1, done >> 10);
        p = ui_fmt_cstr(p, " / ");
        p = ui_fmt_u32(p, total >> 10);
        ui_fmt_cstr(p, " \xD0\x9A\xD0\xB8\xD0\x91");
        ui_cv_kv_row(ctx, 10, 150, 48, b1, ver);
        ui_cv_kv_row(ctx, 10, 150, 61, "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F", OMMESH_FW_VER);
        return;
    }

#if defined(ROLE_COMPANION)
    if (page == 2u) {
#elif defined(ROLE_REPEATER)
    if (page == 1u) {
#else
    if ((is_comp && page == 2u) || (!is_comp && page == 1u)) {
#endif
        u8 nidx[3];
        u32 total = ui_collect_neighbors(node, nidx, 3u);
        if (total == 0u) {
            ui_cv_center_col(ctx, 80, 40, "\xD0\x9F\xD1\x83\xD1\x81\xD1\x82\xD0\xBE", ctx->dim);
            return;
        }
        u32 shown = (total > 3u) ? 3u : total;
        for (u32 i = 0; i < shown; i++) {
            ui_fmt_nbr_entry(node, nidx[i], b1, b2, 1);
            ui_cv_kv_row(ctx, 10, 150, (i32)(23u + i * 15u), b1, b2);
        }
        return;
    }

#if !defined(ROLE_REPEATER)
    if (is_comp) {
        if (page == 0u) {
            const u8 *sc = (const u8 *)mc_weak_ptr((void *)&g_comp_ui_show_clock);
            if (sc && *sc) {
                ui_fmt_home_clock(b1, node);
                if (unread == 0) {
                    ctx->scale = 5;
                    ui_cv_center_col(ctx, 80, 30, b1, ctx->fg);
                    ctx->scale = 1;
                } else {
                    ctx->scale = 3;
                    ui_cv_center_col(ctx, 80, 24, b1, ctx->fg);
                    ctx->scale = 1;
                    ui_fmt_u32(b2, unread);
                    i32 tw = (i32)ui_cv_utf8_width(b2, 2) + 29;
                    i32 x0 = (160 - tw) >> 1;
                    ui_cv_icon_env(ctx, x0, 54, 22, 15, unread);
                    ctx->scale = 2;
                    ui_cv_text_col(ctx, x0 + 29, 55, b2, ctx->acc);
                    ctx->scale = 1;
                }
            } else {
                ui_fmt_u32(b1, unread);
                i32 tw = (i32)ui_cv_utf8_width(b1, 2) + 34;
                i32 x0 = (160 - tw) >> 1;
                ui_cv_icon_env(ctx, x0, 37, 26, 18, unread);
                ctx->scale = 2;
                ui_cv_text_col(ctx, x0 + 34, 39, b1, unread ? ctx->acc : ctx->fg);
                ctx->scale = 1;
            }
            return;
        }
        if (page == 1u) {
            const char *m_from = NULL, *m_text = NULL;
            u32 m_ts = 0u, m_idx = 0u;
            u32 avail = ui_cur_msg(&m_from, &m_text, &m_ts, &m_idx);
            if (avail == 0u) {
                ui_cv_icon_env(ctx, 69, 26, 22, 14, 0);
                ui_cv_center_col(ctx, 80, 48, "\xD0\x9D\xD0\xB5\xD1\x82 \xD1\x81\xD0\xBE\xD0\xBE\xD0\xB1\xD1\x89\xD0\xB5\xD0\xBD\xD0\xB8\xD0\xB9", ctx->dim);
                return;
            }
            const char *body = ui_split_channel_sender(m_from, m_text, b1, sizeof(b1));
            const char *slice = ui_msg_slice_body(body);
            const char *next_p = NULL;
            ui_draw_msg_meta(ctx, node, 5, 155, 19, 9, 1u, 1u, m_idx, avail, m_from, b1, m_ts);
            ui_cv_hline(ctx, 5, 155, 29, ctx->cardbd);
            u32 lines = ui_cv_draw_wrapped_page(ctx, 10, 33, 145, 11, 4, slice, 1u, &next_p);
            if (!s_ui_render_ro) {
                g_ui_msg_next_off = (next_p && *next_p) ? (u32)(next_p - body) : 0u;
            }
            if (lines == 0u) lines = 1u;
            ui_cv_fill_rect(ctx, 5, 33, 2, (i32)(lines * 11u - 3u), ctx->acc);
            return;
        }
        if (page == 3u) {
            char *p = ui_fmt_freq_mhz(b1, node->radio.freq_hz);
            ui_fmt_cstr(p, " \xD0\x9C\xD0\x93\xD1\x86");
            p = ui_fmt_i32(b2, (i32)node->radio.tx_power);
            ui_fmt_cstr(p, " \xD0\xB4\xD0\x91\xD0\xBC");
            ui_cv_text_col(ctx, 10, 23, b1, ctx->acc);
            ui_cv_right_col(ctx, 150, 23, b2, ctx->fg);
            p = ui_fmt_cstr(b1, "SF"); p = ui_fmt_u32(p, node->radio.sf);
            p = ui_fmt_cstr(p, " \xC2\xB7 BW "); p = ui_fmt_bw_khz(p, node->radio.bw_hz);
            p = ui_fmt_cstr(p, " \xC2\xB7 CR"); ui_fmt_u32(p, node->radio.cr);
            ui_cv_text_fg(ctx, 10, 38, b1);
            ui_fmt_rssi_lbl(b1, node, 1);
            p = ui_fmt_u32(b2, node->rx_count); p = ui_fmt_chr(p, '/'); ui_fmt_u32(p, node->tx_count);
            ui_cv_kv_row(ctx, 10, 150, 53, b1, b2);
            return;
        }
        if (page == 4u) {
            ui_cv_sat(ctx, 10, 23, 11);
            u32 st = ui_gps_info(node, b2);
            ui_cv_text_col(ctx, 26, 25, b2, ctx->acc);
            if (st == 1u || st == 3u) {
                char *p = ui_fmt_udeg(b1, node->lat_udeg);
                p = ui_fmt_chr(p, ' '); ui_fmt_udeg(p, node->lon_udeg);
                ui_cv_text_fg(ctx, 10, 38, b1);
                ui_cv_hold_pill(ctx, 10, 52, 13, "\xD0\x92\xD1\x8B\xD0\xBA\xD0\xBB GPS");
            } else if (st == 2u) {
                ui_cv_text_col(ctx, 10, 38, "\xD0\x9F\xD0\xB8\xD1\x82\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 \xD0\xBE\xD1\x82\xD0\xBA\xD0\xBB.", ctx->dim);
                ui_cv_hold_pill(ctx, 10, 52, 13, "\xD0\x92\xD0\xBA\xD0\xBB GPS");
            } else {
                ui_cv_text_col(ctx, 10, 38, "\xD0\x9E\xD0\xB6\xD0\xB8\xD0\xB4\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 NMEA", ctx->dim);
                ui_cv_hold_pill(ctx, 10, 52, 13, "\xD0\x92\xD1\x8B\xD0\xBA\xD0\xBB GPS");
            }
            return;
        }
        if (page == UI_PAGE_COMP_OTA) {
            const u32 *tp = (const u32 *)mc_weak_ptr((void *)&g_ui_ota_total);
            if (ota_state != OTA_UI_IDLE || (tp && *tp != 0)) {
                draw_tft160_body(ctx, node, is_comp, UI_PAGE_OTA_STATUS, ota_state, unread);
                return;
            }
            const char *top = NULL, *left = NULL, *right = NULL;
            u32 show = ui_ota_chk_info(&top, &left, &right);
            ui_cv_text_col(ctx, 10, 21, top, ctx->acc);
            if (left) {
                ui_cv_kv_row(ctx, 10, 150, 33, left, right);
                ui_cv_kv_row(ctx, 10, 150, 45, "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F", OMMESH_FW_VER);
            } else {
                ui_cv_kv_row(ctx, 10, 150, 38, "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F", OMMESH_FW_VER);
            }
            if (show) ui_cv_hold_pill(ctx, 10, 59, 13,
                                      (show == 2u) ? "\xD0\xA3\xD1\x81\xD1\x82\xD0\xB0\xD0\xBD\xD0\xBE\xD0\xB2\xD0\xB8\xD1\x82\xD1\x8C"
                                                   : "\xD0\x9F\xD1\x80\xD0\xBE\xD0\xB2\xD0\xB5\xD1\x80\xD0\xB8\xD1\x82\xD1\x8C");
            return;
        }
        ui_cv_icon_beacon(ctx, 26, 33, 11, 0);
        ui_cv_text_fg(ctx, 48, 24, "\xD0\x9B\xD0\xBE\xD0\xBA\xD0\xB0\xD0\xBB\xD1\x8C\xD0\xBD\xD1\x8B\xD0\xB9");
        ui_cv_text_col(ctx, 48, 36, ui_adv_comp_sub(), ctx->dim);
        ui_cv_hold_pill(ctx, 48, 51, 13, "\xD0\x9E\xD1\x82\xD0\xBF\xD1\x80\xD0\xB0\xD0\xB2\xD0\xB8\xD1\x82\xD1\x8C");
        return;
    }
#endif

#if !defined(ROLE_COMPANION)
    /* Repeater TFT160 */
    if (page == 0u) {
        UiSpoolInfo si;
        u32 has_sp = ui_get_spool_info(node, &si);
        char *p = ui_fmt_cstr(b2, "#"); ui_fmt_hex(p, node->pub_key, 2);
        if (has_sp) {
            ui_cv_text_col(ctx, 10, 20, "ID \xD1\x83\xD0\xB7\xD0\xBB\xD0\xB0", ctx->dim);
            ui_cv_right_col(ctx, 150, 20, b2, ctx->acc);
            ui_fmt_uptime(b2, node->uptime_ms);
            ui_cv_kv_row(ctx, 10, 150, 34, "\xD0\x90\xD0\xBF\xD1\x82\xD0\xB0\xD0\xB9\xD0\xBC", b2);
            ui_cv_kv_row(ctx, 10, 150, 48, "\xD0\xA1\xD0\xB1\xD0\xBE\xD1\x80\xD0\xBA\xD0\xB0", OMMESH_FW_VER);
            ui_fmt_spool_home_val(b2, &si);
            ui_cv_kv_row(ctx, 10, 150, 62, "\xD0\x90\xD1\x80\xD1\x85\xD0\xB8\xD0\xB2", b2);
        } else {
            ui_cv_text_col(ctx, 10, 23, "ID \xD1\x83\xD0\xB7\xD0\xBB\xD0\xB0", ctx->dim);
            ui_cv_right_col(ctx, 150, 23, b2, ctx->acc);
            ui_fmt_uptime(b2, node->uptime_ms);
            ui_cv_kv_row(ctx, 10, 150, 38, "\xD0\x90\xD0\xBF\xD1\x82\xD0\xB0\xD0\xB9\xD0\xBC", b2);
            ui_cv_kv_row(ctx, 10, 150, 53, "\xD0\xA1\xD0\xB1\xD0\xBE\xD1\x80\xD0\xBA\xD0\xB0", OMMESH_FW_VER);
        }
    } else if (page == 2u) {
        ui_fmt_u32(b2, node->rx_count);  ui_cv_kv_row(ctx, 10, 76, 23, "RX", b2);
        ui_fmt_u32(b2, node->tx_count);  ui_cv_kv_row(ctx, 84, 150, 23, "TX", b2);
        ui_fmt_u32(b2, node->fwd_count); ui_cv_kv_row(ctx, 10, 76, 38, "FWD", b2);
        ui_fmt_rx_err_pct(b2, node);     ui_cv_kv_row(ctx, 84, 150, 38, "ERR", b2);
        ui_fmt_airtime_val(b2);
        ui_cv_kv_row(ctx, 10, 150, 53, "\xD0\xAD\xD1\x84\xD0\xB8\xD1\x80", b2);
    } else if (page == 3u) {
        ui_fmt_freq_mhz(b1, node->radio.freq_hz);
        ctx->scale = 2;
        i32 ex = ui_cv_text_col(ctx, 10, 22, b1, ctx->acc);
        ctx->scale = 1;
        ui_cv_text_fg(ctx, ex + 4, 28, "\xD0\x9C\xD0\x93\xD1\x86");
        char *p = ui_fmt_cstr(b1, "SF"); p = ui_fmt_u32(p, node->radio.sf);
        p = ui_fmt_cstr(p, " \xC2\xB7 CR"); p = ui_fmt_u32(p, node->radio.cr);
        p = ui_fmt_cstr(p, " \xC2\xB7 BW "); ui_fmt_bw_khz(p, node->radio.bw_hz);
        ui_cv_text_fg(ctx, 10, 40, b1);
        p = ui_fmt_i32(b1, (i32)node->radio.tx_power); ui_fmt_cstr(p, " \xD0\xB4\xD0\x91\xD0\xBC");
        ui_fmt_noise(b2, 1);
        ui_cv_kv_row(ctx, 10, 150, 54, b1, b2);
    } else if (page == UI_PAGE_RPTR_ARCHIVE) {
        UiSpoolInfo si;
        ui_get_spool_info(node, &si);
        draw_tft160_rptr_archive(ctx, &si);
    } else {
        ui_fmt_powersave_val(b2, node);
        ui_cv_kv_row(ctx, 10, 150, 23, "\xD0\xAD\xD0\xBD\xD0\xB5\xD1\x80\xD0\xB3\xD0\xBE\xD1\x81\xD0\xB1.", b2);
        ui_fmt_duty_val(b2);
        ui_cv_kv_row(ctx, 10, 150, 37, "\xD0\x9B\xD0\xB8\xD0\xBC\xD0\xB8\xD1\x82 \xD1\x8D\xD1\x84\xD0\xB8\xD1\x80\xD0\xB0", b2);
        ui_cv_hold_pill(ctx, 10, 52, 13, "\xD0\x9E\xD0\xBA\xD0\xBD\xD0\xBE BLE");
    }
#endif
}
#endif /* UI_HAS_TFT160 */

#if UI_HAS_LARGE
#if !defined(ROLE_COMPANION)
static void draw_large_rptr_archive(CvCtx *ctx, const NodeState *node, const UiSpoolInfo *si) {
    char b1[48], b2[48];
    i32 W = (i32)ctx->w;
    i32 H = (i32)ctx->h;
    u32 sq = (H >= 170);

    if (si->needs_format) {
        ctx->scale = 2;
        ui_cv_text_col(ctx, 14, sq ? 42 : 34, "\xD0\x9D\xD1\x83\xD0\xB6\xD0\xBD\xD0\xB0 \xD1\x80\xD0\xB0\xD0\xB7\xD0\xBC\xD0\xB5\xD1\x82\xD0\xBA\xD0\xB0", ctx->acc);
        ctx->scale = 1;
        ui_cv_draw_wrapped(ctx, 14, sq ? 74 : 56, W - 28, 12, sq ? 3 : 2,
                           "\xD0\x92\xD1\x8B\xD0\xBF\xD0\xBE\xD0\xBB\xD0\xBD\xD0\xB8\xD1\x82\xD0\xB5 spooler format \xD0\xB8\xD0\xBB\xD0\xB8 \xD0\xBF\xD0\xBE\xD0\xB4\xD0\xB3\xD0\xBE\xD1\x82\xD0\xBE\xD0\xB2\xD1\x8C\xD1\x82\xD0\xB5 \xD0\xB2 Ommesh.");
        ui_cv_hold_pill(ctx, 14, H - 30, 16, "\xD0\x9E\xD0\xBA\xD0\xBD\xD0\xBE BLE");
        return;
    }

    if (ctx->mode == 2u) {
        /* Colour IPS TFT 240x135: 2 stat cards + flash bar + meta */
        ui_cv_round_fill(ctx, 12, 34, 103, 40, ctx->cardbg);
        ui_cv_stroke_round(ctx, 12, 34, 103, 40, ctx->cardbd);
        ui_cv_text_col(ctx, 20, 40, "\xD0\x9B\xD0\x98\xD0\xA7\xD0\x9D\xD0\xAB\xD0\x95 (DM)", ctx->dim);
        ui_fmt_u32(b1, si->dm_cnt);
        ctx->scale = 2;
        ui_cv_text_col(ctx, 20, 53, b1, ctx->acc);
        ctx->scale = 1;

        ui_cv_round_fill(ctx, 125, 34, 103, 40, ctx->cardbg);
        ui_cv_stroke_round(ctx, 125, 34, 103, 40, ctx->cardbd);
        ui_cv_text_col(ctx, 133, 40, "\xD0\x9A\xD0\x90\xD0\x9D\xD0\x90\xD0\x9B\xD0\xAB", ctx->dim);
        ui_fmt_u32(b2, si->grp_cnt);
        ctx->scale = 2;
        ui_cv_text_col(ctx, 133, 53, b2, ctx->acc);
        ctx->scale = 1;

        ui_cv_progress(ctx, 12, 83, 216, 12, si->fill_pct, 100u);

        char *p = ui_fmt_cstr(b1, si->public_mode ? "\xD0\x9E\xD1\x82\xD0\xBA\xD1\x80 \xC2\xB7 " : "ACL \xC2\xB7 ");
        p = ui_fmt_u32(p, si->ttl_hours);
        p = ui_fmt_cstr(p, "\xD1\x87 \xC2\xB7 \xD1\x8D\xD0\xBF.#");
        ui_fmt_u32(p, si->epoch_id);
        p = ui_fmt_cstr(b2, "\xD0\x92\xD1\x8B\xD0\xB4: ");
        ui_fmt_u32(p, si->served_cnt);
        ui_cv_kv_row(ctx, 12, 228, 104, b1, b2);

        p = ui_fmt_cstr(b1, "\xD0\x97\xD0\xB0\xD0\xBF\xD0\xBE\xD0\xBB\xD0\xBD\xD0\xB5\xD0\xBD\xD0\xBE: ");
        p = ui_fmt_u32(p, si->fill_pct);
        ui_fmt_chr(p, '%');
        ui_cv_text_col(ctx, 12, 118, b1, ctx->dim);
        ui_cv_right_col(ctx, 228, 118,
                        si->timesync_ok ? "TimeSync OK" : "\xD0\x91\xD0\xB5\xD0\xB7 TimeSync",
                        si->timesync_ok ? ctx->acc : ctx->dim);
        return;
    }

    if (sq) {
        /* Square E-Paper 200x200 (T-Echo) */
        const char *nm = (node->node_name[0] != '\0') ? (const char *)node->node_name
                                                      : "\xD0\xA0\xD0\xB5\xD0\xBF\xD0\xB8\xD1\x82\xD0\xB5\xD1\x80";
        char *p = ui_fmt_cstr(b2, "#"); ui_fmt_hex(p, node->pub_key, 2);
        ui_cv_kv_row(ctx, 14, W - 14, 38, nm, b2);
        ui_cv_hline(ctx, 14, W - 14, 52, ctx->fg);

        ui_fmt_u32(b2, si->dm_cnt);
        ui_cv_kv_row(ctx, 14, W - 14, 62, "\xD0\x9B\xD0\xB8\xD1\x87\xD0\xBD\xD1\x8B\xD0\xB5 (DM)", b2);
        ui_fmt_u32(b2, si->grp_cnt);
        ui_cv_kv_row(ctx, 14, W - 14, 82, "\xD0\x9A\xD0\xB0\xD0\xBD\xD0\xB0\xD0\xBB\xD1\x8B", b2);

        ui_cv_progress(ctx, 14, 102, W - 28, 14, si->fill_pct, 100u);

        p = ui_fmt_cstr(b2, si->public_mode ? "\xD0\x9E\xD1\x82\xD0\xBA\xD1\x80 \xC2\xB7 " : "ACL \xC2\xB7 ");
        p = ui_fmt_u32(p, si->ttl_hours);
        ui_fmt_cstr(p, "\xD1\x87");
        ui_cv_kv_row(ctx, 14, W - 14, 128, "\xD0\xA0\xD0\xB5\xD0\xB6\xD0\xB8\xD0\xBC", b2);

        ui_fmt_u32(b2, si->served_cnt);
        ui_cv_kv_row(ctx, 14, W - 14, 148, "\xD0\x92\xD1\x8B\xD0\xB4\xD0\xB0\xD0\xBD\xD0\xBE", b2);

        ui_cv_kv_row(ctx, 14, W - 14, 168, "\xD0\xA7\xD0\xB0\xD1\x81\xD1\x8B",
                     si->timesync_ok ? "TimeSync OK" : "\xD0\x90\xD0\xBF\xD1\x82\xD0\xB0\xD0\xB9\xD0\xBC");
        return;
    }

    /* Wide E-Paper 250x122 (Wireless Paper / MeshPocket) */
    char *p = ui_fmt_cstr(b1, "DM ");
    p = ui_fmt_u32(p, si->dm_cnt);
    p = ui_fmt_cstr(p, " \xC2\xB7 \xD0\x9A\xD0\xB0\xD0\xBD ");
    ui_fmt_u32(p, si->grp_cnt);
    p = ui_fmt_u32(b2, si->fill_pct);
    ui_fmt_chr(p, '%');
    ui_cv_right_col(ctx, W - 14, 42, b2, ctx->fg);
    ctx->xmax = (u16)(W - 44);
    ctx->scale = 2;
    ui_cv_text_fg(ctx, 14, 36, b1);
    ctx->scale = 1;
    ctx->xmax = (u16)W;

    ui_cv_progress(ctx, 14, 62, W - 28, 13, si->fill_pct, 100u);

    p = ui_fmt_cstr(b1, si->public_mode ? "\xD0\x9E\xD1\x82\xD0\xBA\xD1\x80\xD1\x8B\xD1\x82\xD1\x8B\xD0\xB9 \xC2\xB7 " : "ACL \xC2\xB7 ");
    p = ui_fmt_u32(p, si->ttl_hours);
    p = ui_fmt_cstr(p, "\xD1\x87 \xC2\xB7 \xD1\x8D\xD0\xBF.#");
    ui_fmt_u32(p, si->epoch_id);
    p = ui_fmt_cstr(b2, "\xD0\x92\xD1\x8B\xD0\xB4: ");
    ui_fmt_u32(p, si->served_cnt);
    ui_cv_kv_row(ctx, 14, W - 14, 84, b1, b2);

    ui_cv_kv_row(ctx, 14, W - 14, 101, "\xD0\xA7\xD0\xB0\xD1\x81\xD1\x8B",
                 si->timesync_ok ? "TimeSync OK" : "\xD0\x90\xD0\xBF\xD1\x82\xD0\xB0\xD0\xB9\xD0\xBC");
}
#endif

static void draw_large_body(CvCtx *ctx, const NodeState *node, u32 is_comp,
                            u32 page, u32 ota_state, u32 unread) {
    char b1[48], b2[48];
    i32 W = (i32)ctx->w;
    i32 H = (i32)ctx->h;
    u32 sq = (H >= 170);

    if (page == UI_PAGE_POWEROFF) {
        ctx->scale = 2;
        ui_cv_center_col(ctx, W >> 1, sq ? 84 : 56, "\xD0\x9F\xD0\xB8\xD1\x82\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 \xD0\xB2\xD1\x8B\xD0\xBA\xD0\xBB.", ctx->acc);
        ctx->scale = 1;
        ui_cv_center_col(ctx, W >> 1, sq ? 116 : 84, "\xD0\x9D\xD0\xB0\xD0\xB6\xD0\xBC. \xD0\xB4\xD0\xBB\xD1\x8F \xD0\xB2\xD0\xBA\xD0\xBB.", ctx->dim);
        return;
    }
    if (page == UI_PAGE_CATCHUP) {
        UiCatchupInfo ci;
        ui_get_catchup_info(node, &ci);
        const char *st = NULL, *peer = NULL;
        u32 done = 0u, total = 0u;
        ui_catchup_progress(&ci, &done, &total);
        ui_fmt_catchup_lines(&ci, &st, b2, b1, &peer);
        i32 ty = sq ? 42 : 34;
        ui_cv_right_col(ctx, W - 14, ty + 5, b2, ctx->fg);
        ctx->xmax = (u16)(W - 64);
        ctx->scale = 2;
        ui_cv_text_col(ctx, 14, ty, st, ctx->acc);
        ctx->scale = 1;
        ctx->xmax = (u16)W;
        ui_cv_progress(ctx, 14, sq ? 70 : 56, W - 28, sq ? 16 : 14, done, total);
        ui_cv_kv_row(ctx, 14, W - 14, sq ? 98 : 80, b1, peer);
        ui_cv_text_col(ctx, 14, sq ? 122 : 98, "\xD0\x9D\xD0\xB0\xD0\xB6\xD0\xBC: \xD0\xA1\xD1\x82\xD0\xBE\xD0\xBF", ctx->dim);
        if (ci.history_gap) {
            u32 gcol = (ctx->mode == 2u) ? COL_TFT_AMBER : ctx->fg;
            ui_cv_right_col(ctx, W - 14, sq ? 122 : 98, "\xD0\xA0\xD0\xB0\xD0\xB7\xD1\x80\xD1\x8B\xD0\xB2 \xD0\xB8\xD1\x81\xD1\x82\xD0\xBE\xD1\x80\xD0\xB8\xD0\xB8", gcol);
        }
        return;
    }
    if (page == UI_PAGE_OTA_PROMPT) {
        u32 done = 0, total = 0;
        const char *ver = NULL;
        ui_ota_info(ota_state, &done, &total, &ver);
        char *p = b2; *p = '\0';
        const u8 *sp = (const u8 *)mc_weak_ptr((void *)g_ui_ota_src);
        if (sp && sp[0]) {
            p = ui_fmt_cstr(p, (const char *)sp);
            if (total != 0) p = ui_fmt_cstr(p, " \xC2\xB7 ");
        }
        if (total != 0) {
            p = ui_fmt_u32(p, total >> 10);
            ui_fmt_cstr(p, " \xD0\x9A\xD0\xB8\xD0\x91");
        }
        ui_cv_right_col(ctx, W - 14, sq ? 44 : 36, b2, ctx->fg);
        ctx->xmax = (u16)(W - 78);
        ctx->scale = 2;
        ui_cv_text_col(ctx, 14, sq ? 40 : 32, ver, ctx->acc);
        ctx->scale = 1;
        ctx->xmax = (u16)W;
        ui_cv_kv_row(ctx, 14, W - 14, sq ? 68 : 52, "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F", OMMESH_FW_VER);
        if (H >= 130) {
            ui_cv_text_fg(ctx, 14, sq ? 90 : 66, "\xD0\xA3\xD1\x81\xD1\x82\xD0\xB0\xD0\xBD\xD0\xBE\xD0\xB2\xD0\xB8\xD1\x82\xD1\x8C \xD0\xBE\xD0\xB1\xD0\xBD\xD0\xBE\xD0\xB2\xD0\xBB\xD0\xB5\xD0\xBD\xD0\xB8\xD0\xB5 \xD0\x9F\xD0\x9E?");
            ui_cv_text_col(ctx, 14, sq ? 110 : 80, "\xD0\x9D\xD0\xB0\xD0\xB6\xD0\xBC: \xD0\x9E\xD1\x82\xD0\xBC\xD0\xB5\xD0\xBD\xD0\xB0", ctx->dim);
        } else {
            ui_cv_text_col(ctx, 14, 67, "\xD0\x9D\xD0\xB0\xD0\xB6\xD0\xBC: \xD0\x9E\xD1\x82\xD0\xBC\xD0\xB5\xD0\xBD\xD0\xB0", ctx->dim);
        }
        ui_cv_hold_pill(ctx, 14, H - 36, 16, "\xD0\xA3\xD0\xB4\xD0\xB5\xD1\x80\xD0\xB6: \xD0\x9F\xD1\x80\xD0\xB8\xD0\xBD\xD1\x8F\xD1\x82\xD1\x8C");
        return;
    }
    if (page == UI_PAGE_BLE_PIN) {
        ui_cv_icon_ble(ctx, 16, 42, 1);
        ui_cv_text_col(ctx, 38, 45, "\xD0\x9A\xD0\xBE\xD0\xB4 \xD1\x81\xD0\xBE\xD0\xBF\xD1\x80\xD1\x8F\xD0\xB6\xD0\xB5\xD0\xBD\xD0\xB8\xD1\x8F", ctx->dim);
        ui_fmt_ble_pin6(b1);
        ctx->scale = 3;
        ui_cv_text_col(ctx, 24, 68, b1, ctx->acc);
        ctx->scale = 1;
        return;
    }
    if (page == UI_PAGE_OTA_STATUS) {
        u32 done = 0, total = 0;
        const char *ver = NULL;
        const char *st = ui_ota_info(ota_state, &done, &total, &ver);
        if (ota_state == OTA_UI_READY && W < 220) {
            st = "\xD0\x9F\xD0\xB5\xD1\x80\xD0\xB5\xD0\xB7\xD0\xB0\xD0\xBF\xD1\x83\xD1\x81\xD0\xBA";
        }
        ui_fmt_ota_right(b2, ota_state, done, total);
        ctx->scale = 2;
        ui_cv_right_col(ctx, W - 14, sq ? 42 : 34, b2, ctx->fg);
        ctx->xmax = (u16)(W - 64);
        ui_cv_text_col(ctx, 14, sq ? 42 : 34, st, ctx->acc);
        ctx->scale = 1;
        ctx->xmax = (u16)W;
        ui_cv_progress(ctx, 14, sq ? 68 : 56, W - 28, sq ? 16 : 15, done, total);
        char *p = ui_fmt_u32(b1, done >> 10);
        p = ui_fmt_cstr(p, " / ");
        p = ui_fmt_u32(p, total >> 10);
        ui_fmt_cstr(p, " \xD0\x9A\xD0\xB8\xD0\x91");
        ui_cv_kv_row(ctx, 14, W - 14, sq ? 96 : 80, b1, ver);
        ui_cv_kv_row(ctx, 14, W - 14, sq ? 116 : 96, "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F", OMMESH_FW_VER);
        if (sq) {
            const u8 *sp = (const u8 *)mc_weak_ptr((void *)g_ui_ota_src);
            if (sp && sp[0]) ui_cv_kv_row(ctx, 14, W - 14, 136, "\xD0\x9A\xD0\xB0\xD0\xBD\xD0\xB0\xD0\xBB", (const char *)sp);
        }
        return;
    }

#if defined(ROLE_COMPANION)
    if (page == 2u) {
#elif defined(ROLE_REPEATER)
    if (page == 1u) {
#else
    if ((is_comp && page == 2u) || (!is_comp && page == 1u)) {
#endif
        u8 nidx[4];
        u32 max_r = sq ? 4u : 3u;
        u32 total = ui_collect_neighbors(node, nidx, max_r);
        if (total == 0u) {
            ctx->scale = 2;
            ui_cv_center_col(ctx, W >> 1, (H + 12) >> 1, "\xD0\x9F\xD1\x83\xD1\x81\xD1\x82\xD0\xBE", ctx->dim);
            ctx->scale = 1;
            return;
        }
        u32 shown = (total > max_r) ? max_r : total;
        for (u32 i = 0; i < shown; i++) {
            ui_fmt_nbr_entry(node, nidx[i], b1, b2, 1);
            ui_cv_kv_row(ctx, 14, W - 14, (i32)(40u + i * (sq ? 24u : 20u)), b1, b2);
        }
        return;
    }

#if !defined(ROLE_REPEATER)
    if (is_comp) {
        if (page == 0u) {
            const u8 *sc = (const u8 *)mc_weak_ptr((void *)&g_comp_ui_show_clock);
            if (sc && *sc) {
                ui_fmt_home_clock(b1, node);
                if (unread == 0) {
                    ctx->scale = 6;
                    ui_cv_center_col(ctx, W >> 1, (H - 16) >> 1, b1, ctx->fg);
                    ctx->scale = 1;
                } else if (!sq) {
                    i32 y_clk = (H - 40) >> 1;
                    ctx->scale = 4;
                    ui_cv_center_col(ctx, W >> 1, y_clk, b1, ctx->fg);
                    ctx->scale = 1;
                    ui_fmt_u32(b2, unread);
                    i32 tw = (i32)ui_cv_utf8_width(b2, 3) + 42;
                    i32 x0 = (W - tw) >> 1;
                    ui_cv_icon_env(ctx, x0, y_clk + 44, 32, 22, unread);
                    ctx->scale = 3;
                    ui_cv_text_col(ctx, x0 + 42, y_clk + 45, b2, ctx->acc);
                    ctx->scale = 1;
                } else {
                    ctx->scale = 4;
                    ui_cv_center_col(ctx, 100, 75, b1, ctx->fg);
                    ctx->scale = 1;
                    ui_fmt_u32(b2, unread);
                    i32 tw = (i32)ui_cv_utf8_width(b2, 3) + 46;
                    i32 x0 = (200 - tw) >> 1;
                    ui_cv_icon_env(ctx, x0, 127, 36, 24, unread);
                    ctx->scale = 3;
                    ui_cv_text_col(ctx, x0 + 46, 129, b2, ctx->acc);
                    ctx->scale = 1;
                }
            } else {
                ui_fmt_u32(b1, unread);
                i32 tw = (i32)ui_cv_utf8_width(b1, 3) + 46;
                i32 x0 = (W - tw) >> 1;
                i32 y0 = (H - 10) >> 1;
                ui_cv_icon_env(ctx, x0, y0, 36, 24, unread);
                ctx->scale = 3;
                ui_cv_text_col(ctx, x0 + 46, y0 + 2, b1, unread ? ctx->acc : ctx->fg);
                ctx->scale = 1;
            }
            return;
        }
        if (page == 1u) {
            const char *m_from = NULL, *m_text = NULL;
            u32 m_ts = 0u, m_idx = 0u;
            u32 avail = ui_cur_msg(&m_from, &m_text, &m_ts, &m_idx);
            if (avail == 0u) {
                i32 cy = (H + 26) >> 1;
                ui_cv_icon_env(ctx, (W - 36) >> 1, cy - 24, 36, 24, 0);
                ctx->scale = 2;
                ui_cv_center_col(ctx, W >> 1, cy + 6, "\xD0\x9D\xD0\xB5\xD1\x82 \xD1\x81\xD0\xBE\xD0\xBE\xD0\xB1\xD1\x89\xD0\xB5\xD0\xBD\xD0\xB8\xD0\xB9", ctx->dim);
                ctx->scale = 1;
                return;
            }
            const char *body = ui_split_channel_sender(m_from, m_text, b1, sizeof(b1));
            i32 pad_x = 8;
            i32 meta_y = 30;
            ui_draw_msg_meta(ctx, node, pad_x, W - pad_x, meta_y, 11, 0u, 1u,
                             m_idx, avail, m_from, b1, m_ts);
            i32 sep_y = meta_y + 11;
            if (ctx->mode >= 3u) {
                for (i32 dx = pad_x; dx < W - pad_x; dx += 3) ui_cv_pset(ctx, dx, sep_y, ctx->fg);
            } else {
                ui_cv_hline(ctx, pad_x, W - pad_x, sep_y, ctx->cardbd);
            }

            i32 body_y = sep_y + 4;
            i32 avail_h = H - body_y - 3;
            i32 bx = pad_x + 6;
            i32 bw = W - pad_x - bx;
            u32 max_l2 = mc_udiv32((u32)(avail_h + 4), 18u);
            u32 max_l1 = mc_udiv32((u32)(avail_h + 3), 10u);
            if (max_l2 == 0u) max_l2 = 1u;
            if (max_l1 == 0u) max_l1 = 1u;

            u32 lines;
            i32 bar_h;
            const char *slice = ui_msg_slice_body(body);
            const char *next_p = NULL;
            if (g_ui_msg_scroll_off == 0u && ui_cv_fits_wrapped(slice, bw, 2u, max_l2)) {
                ctx->scale = 2;
                lines = ui_cv_draw_wrapped_page(ctx, bx, body_y, bw, 18u, max_l2, slice, 0u, &next_p);
                ctx->scale = 1;
                if (lines == 0u) lines = 1u;
                bar_h = (i32)(lines * 18u - 4u);
            } else {
                lines = ui_cv_draw_wrapped_page(ctx, bx, body_y, bw, 10u, max_l1, slice, 1u, &next_p);
                if (lines == 0u) lines = 1u;
                bar_h = (i32)(lines * 10u - 3u);
            }
            if (!s_ui_render_ro) {
                g_ui_msg_next_off = (next_p && *next_p) ? (u32)(next_p - body) : 0u;
            }
            if (bar_h > avail_h) bar_h = avail_h;
            ui_cv_fill_rect(ctx, pad_x, body_y, 2, bar_h, ctx->acc);
            return;
        }
        if (page == 3u) {
            char *p = ui_fmt_freq_mhz(b1, node->radio.freq_hz);
            ui_fmt_cstr(p, " \xD0\x9C\xD0\x93\xD1\x86");
            ctx->scale = 2;
            ui_cv_text_col(ctx, 14, 38, b1, ctx->acc);
            ctx->scale = 1;
            p = ui_fmt_i32(b2, (i32)node->radio.tx_power);
            ui_fmt_cstr(p, " \xD0\xB4\xD0\x91\xD0\xBC");
            ui_cv_right_col(ctx, W - 14, 43, b2, ctx->fg);
            p = ui_fmt_cstr(b1, "SF"); p = ui_fmt_u32(p, node->radio.sf);
            p = ui_fmt_cstr(p, " \xC2\xB7 BW "); p = ui_fmt_bw_khz(p, node->radio.bw_hz);
            p = ui_fmt_cstr(p, " \xC2\xB7 CR"); ui_fmt_u32(p, node->radio.cr);
            ui_fmt_noise(b2, 0);
            ui_cv_kv_row(ctx, 14, W - 14, 64, b1, b2);
            ui_fmt_rssi_lbl(b1, node, 1);
            p = ui_fmt_u32(b2, node->rx_count);
            p = ui_fmt_cstr(p, " / ");
            ui_fmt_u32(p, node->tx_count);
            ui_cv_kv_row(ctx, 14, W - 14, 82, b1, b2);
            return;
        }
        if (page == 4u) {
            u32 st = ui_gps_info(node, b2);
            if (st == 1u || st == 3u) {
                ui_fmt_udeg(b1, node->lat_udeg);
                ctx->scale = 2;
                ui_cv_text_fg(ctx, 14, 38, b1);
                ui_fmt_udeg(b1, node->lon_udeg);
                ui_cv_text_fg(ctx, 14, 58, b1);
                ctx->scale = 1;
                ui_cv_sat(ctx, 14, 80, 14);
                ui_cv_text_col(ctx, 34, 84, b2, (st == 1u) ? ctx->acc : ctx->dim);
                ui_cv_hold_pill(ctx, W - 96, H - 38, 17, "\xD0\x92\xD1\x8B\xD0\xBA\xD0\xBB GPS");
            } else {
                ctx->scale = 2;
                ui_cv_text_fg(ctx, 14, 38, b2);
                ui_cv_text_col(ctx, 14, 58,
                               (st == 2u) ? "\xD0\x9F\xD0\xB8\xD1\x82\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 \xD0\xBE\xD1\x82\xD0\xBA\xD0\xBB."
                                          : "\xD0\x9E\xD0\xB6\xD0\xB8\xD0\xB4\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 NMEA",
                               ctx->dim);
                ctx->scale = 1;
                ui_cv_sat(ctx, 14, 82, 14);
                ui_cv_hold_pill(ctx, W - 96, H - 38, 17,
                                (st == 2u) ? "\xD0\x92\xD0\xBA\xD0\xBB GPS" : "\xD0\x92\xD1\x8B\xD0\xBA\xD0\xBB GPS");
            }
            return;
        }
        if (page == UI_PAGE_COMP_OTA) {
            const u32 *tp = (const u32 *)mc_weak_ptr((void *)&g_ui_ota_total);
            if (ota_state != OTA_UI_IDLE || (tp && *tp != 0)) {
                draw_large_body(ctx, node, is_comp, UI_PAGE_OTA_STATUS, ota_state, unread);
                return;
            }
            const char *top = NULL, *left = NULL, *right = NULL;
            u32 show = ui_ota_chk_info(&top, &left, &right);
            ctx->scale = 2;
            ui_cv_text_col(ctx, 14, sq ? 42 : 34, top, ctx->acc);
            ctx->scale = 1;
            if (left) {
                ui_cv_kv_row(ctx, 14, W - 14, sq ? 70 : 54, left, right);
                ui_cv_kv_row(ctx, 14, W - 14, sq ? 92 : 69, "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F", OMMESH_FW_VER);
            } else {
                ui_cv_kv_row(ctx, 14, W - 14, sq ? 74 : 60, "\xD0\xA2\xD0\xB5\xD0\xBA\xD1\x83\xD1\x89\xD0\xB0\xD1\x8F", OMMESH_FW_VER);
            }
            if (show) ui_cv_hold_pill(ctx, 14, H - 36, 16,
                                      (show == 2u) ? "\xD0\xA3\xD1\x81\xD1\x82\xD0\xB0\xD0\xBD\xD0\xBE\xD0\xB2\xD0\xB8\xD1\x82\xD1\x8C"
                                                   : "\xD0\x9F\xD1\x80\xD0\xBE\xD0\xB2\xD0\xB5\xD1\x80\xD0\xB8\xD1\x82\xD1\x8C");
            return;
        }
        /* Advert (page 6) */
        ui_cv_icon_beacon(ctx, 34, 56, 16, 0);
        ctx->scale = 2;
        ui_cv_text_fg(ctx, 66, 40, "\xD0\x9B\xD0\xBE\xD0\xBA\xD0\xB0\xD0\xBB\xD1\x8C\xD0\xBD\xD1\x8B\xD0\xB9");
        ui_cv_text_col(ctx, 66, 60, ui_adv_comp_sub(), ctx->dim);
        ctx->scale = 1;
        ui_cv_hold_pill(ctx, 66, H - 38, 17, "\xD0\x9E\xD1\x82\xD0\xBF\xD1\x80\xD0\xB0\xD0\xB2\xD0\xB8\xD1\x82\xD1\x8C");
        return;
    }
#endif

#if !defined(ROLE_COMPANION)
    /* Repeater Large */
    if (page == 0u) {
        UiSpoolInfo si;
        u32 has_sp = ui_get_spool_info(node, &si);
        char *p = ui_fmt_cstr(b1, "ID #"); ui_fmt_hex(p, node->pub_key, 2);
        ctx->scale = 2;
        ui_cv_text_col(ctx, 14, sq ? 44 : (has_sp ? 34 : 38), b1, ctx->acc);
        ctx->scale = 1;
        ui_cv_hline(ctx, 14, W - 14, sq ? 70 : (has_sp ? 53 : 58), ctx->cardbd);
        ui_fmt_uptime(b2, node->uptime_ms);
        ui_cv_kv_row(ctx, 14, W - 14, sq ? 86 : (has_sp ? 61 : 66), "\xD0\x90\xD0\xBF\xD1\x82\xD0\xB0\xD0\xB9\xD0\xBC", b2);
        ui_cv_kv_row(ctx, 14, W - 14, sq ? 112 : (has_sp ? 79 : 84), "\xD0\xA1\xD0\xB1\xD0\xBE\xD1\x80\xD0\xBA\xD0\xB0", OMMESH_FW_VER);
        if (has_sp) {
            ui_fmt_spool_home_val(b2, &si);
            ui_cv_kv_row(ctx, 14, W - 14, sq ? 138 : 97, "\xD0\x90\xD1\x80\xD1\x85\xD0\xB8\xD0\xB2", b2);
        }
    } else if (page == 2u) {
        ui_fmt_u32(b2, node->rx_count);  ui_cv_kv_row(ctx, 14, (W >> 1) - 8, 40, "RX", b2);
        ui_fmt_u32(b2, node->tx_count);  ui_cv_kv_row(ctx, (W >> 1) + 6, W - 14, 40, "TX", b2);
        ui_fmt_u32(b2, node->fwd_count); ui_cv_kv_row(ctx, 14, (W >> 1) - 8, 62, "FWD", b2);
        ui_fmt_rx_err_pct(b2, node);     ui_cv_kv_row(ctx, (W >> 1) + 6, W - 14, 62, "ERR", b2);
        ui_fmt_airtime_val(b2);
        ui_cv_kv_row(ctx, 14, W - 14, 84, "\xD0\xAD\xD1\x84\xD0\xB8\xD1\x80", b2);
    } else if (page == 3u) {
        ui_fmt_freq_mhz(b1, node->radio.freq_hz);
        ctx->scale = 3;
        i32 ex = ui_cv_text_col(ctx, 14, sq ? 44 : 38, b1, ctx->acc);
        ctx->scale = 2;
        ui_cv_text_fg(ctx, ex + 6, sq ? 51 : 45, "\xD0\x9C\xD0\x93\xD1\x86");
        ctx->scale = 1;
        char *p = ui_fmt_cstr(b1, "SF"); p = ui_fmt_u32(p, node->radio.sf);
        p = ui_fmt_cstr(p, " \xC2\xB7 CR"); p = ui_fmt_u32(p, node->radio.cr);
        p = ui_fmt_cstr(p, " \xC2\xB7 BW "); ui_fmt_bw_khz(p, node->radio.bw_hz);
        ui_cv_text_fg(ctx, 14, sq ? 80 : 68, b1);
        p = ui_fmt_i32(b1, (i32)node->radio.tx_power); ui_fmt_cstr(p, " \xD0\xB4\xD0\x91\xD0\xBC");
        ui_fmt_noise(b2, 1);
        ui_cv_kv_row(ctx, 14, W - 14, sq ? 104 : 86, b1, b2);
    } else if (page == UI_PAGE_RPTR_ARCHIVE) {
        UiSpoolInfo si;
        ui_get_spool_info(node, &si);
        draw_large_rptr_archive(ctx, node, &si);
    } else {
        ui_fmt_powersave_val(b2, node);
        ui_cv_kv_row(ctx, 14, W - 14, sq ? 46 : 40, "\xD0\xAD\xD0\xBD\xD0\xB5\xD1\x80\xD0\xB3\xD0\xBE\xD1\x81\xD0\xB1.", b2);
        ui_fmt_duty_val(b2);
        ui_cv_kv_row(ctx, 14, W - 14, sq ? 70 : 60, "\xD0\x9B\xD0\xB8\xD0\xBC\xD0\xB8\xD1\x82 \xD1\x8D\xD1\x84\xD0\xB8\xD1\x80\xD0\xB0", b2);
        ui_cv_hold_pill(ctx, 14, H - 36, 16, "\xD0\x9E\xD0\xBA\xD0\xBD\xD0\xBE BLE");
    }
#endif
}
#endif /* UI_HAS_LARGE */

#if UI_HAS_PAPER250
/* ============================================================================
 * Dedicated Wide E-Paper 250x122 Layout (Heltec Wireless Paper / MeshPocket)
 * Every text row, border, pill and icon uses >=2px strokes (scale>=2) so the
 * 2.13" e-paper panel renders jet-black, crisp, full-width typography matching
 * meshcore-rs EpaperWide density instead of 1px grey hairlines.
 * ============================================================================ */

#define P250_M      4
#define P250_R      (250 - P250_M)
#define P250_FULL   (250 - P250_M * 2)
#define P250_PILL_Y 96
#define P250_PILL_H 22

#if !defined(ROLE_COMPANION)
static void draw_paper250_rptr_archive(CvCtx *ctx, const UiSpoolInfo *si) {
    char b1[48], b2[48];
    ctx->scale = 2;
    if (si->needs_format) {
        ui_cv_text_fg(ctx, P250_M, 28, "\xD0\x9D\xD0\xB5\xD1\x82 \xD1\x80\xD0\xB0\xD0\xB7\xD0\xBC\xD0\xB5\xD1\x82\xD0\xBA\xD0\xB8");
        ui_cv_text_fg(ctx, P250_M, 50, "spooler format");
        ui_cv_text_fg(ctx, P250_M, 72, "\xD1\x87\xD0\xB5\xD1\x80\xD0\xB5\xD0\xB7 USB / BLE");
        ui_cv_hold_pill(ctx, P250_M, P250_PILL_Y, P250_PILL_H, "\xD0\x9E\xD0\xBA\xD0\xBD\xD0\xBE BLE");
        ctx->scale = 1;
        return;
    }
    char *p = ui_fmt_cstr(b1, "DM ");
    p = ui_fmt_u32(p, si->dm_cnt);
    p = ui_fmt_cstr(p, " \xC2\xB7 \xD0\x9A\xD0\xB0\xD0\xBD ");
    ui_fmt_u32(p, si->grp_cnt);
    p = ui_fmt_u32(b2, si->fill_pct);
    ui_fmt_chr(p, '%');
    ui_cv_kv_row(ctx, P250_M, P250_R, 27, b1, b2);

    ctx->scale = 1;
    ui_cv_progress(ctx, P250_M, 48, P250_FULL, 16, si->fill_pct, 100u);
    ctx->scale = 2;

    p = ui_fmt_cstr(b1, si->public_mode ? "\xD0\x9E\xD1\x82\xD0\xBA\xD1\x80 \xC2\xB7 " : "ACL \xC2\xB7 ");
    p = ui_fmt_u32(p, si->ttl_hours);
    ui_fmt_cstr(p, "\xD1\x87");
    p = ui_fmt_cstr(b2, "\xD0\x92\xD1\x8B\xD0\xB4: ");
    ui_fmt_u32(p, si->served_cnt);
    ui_cv_kv_row(ctx, P250_M, P250_R, 72, b1, b2);

    ui_cv_kv_row(ctx, P250_M, P250_R, 96, "\xD0\xA7\xD0\xB0\xD1\x81\xD1\x8B",
                 si->timesync_ok ? "TimeSync OK" : "\xD0\x90\xD0\xBF\xD1\x82\xD0\xB0\xD0\xB9\xD0\xBC");
    ctx->scale = 1;
}
#endif

static void draw_paper250_body(CvCtx *ctx, const NodeState *node, u32 is_comp,
                               u32 page, u32 ota_state, u32 unread) {
    char b1[48], b2[48];
    i32 W = 250;

    if (page == UI_PAGE_POWEROFF) {
        ctx->scale = 2;
        ui_cv_center_col(ctx, W >> 1, 46, "\xD0\x9F\xD0\xB8\xD1\x82\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 \xD0\xB2\xD1\x8B\xD0\xBA\xD0\xBB.", ctx->acc);
        ui_cv_center_col(ctx, W >> 1, 76, "\xD0\x9D\xD0\xB0\xD0\xB6\xD0\xBC. \xD0\xB4\xD0\xBB\xD1\x8F \xD0\xB2\xD0\xBA\xD0\xBB.", ctx->dim);
        ctx->scale = 1;
        return;
    }
    if (page == UI_PAGE_CATCHUP) {
        UiCatchupInfo ci;
        ui_get_catchup_info(node, &ci);
        const char *st = NULL, *peer = NULL;
        u32 done = 0u, total = 0u;
        ui_catchup_progress(&ci, &done, &total);
        ui_fmt_catchup_lines(&ci, &st, b2, b1, &peer);
        ctx->scale = 2;
        ui_cv_kv_row(ctx, P250_M, P250_R, 27, st, b2);
        ctx->scale = 1;
        ui_cv_progress(ctx, P250_M, 48, P250_FULL, 16, done, total);
        ctx->scale = 2;
        ui_cv_kv_row(ctx, P250_M, P250_R, 72, b1, peer);
        ui_cv_kv_row(ctx, P250_M, P250_R, 96, "\xD0\x9D\xD0\xB0\xD0\xB6\xD0\xBC: \xD0\xA1\xD1\x82\xD0\xBE\xD0\xBF",
                     ci.history_gap ? "\xD0\x9F\xD1\x80\xD0\xBE\xD0\xBF\xD1\x83\xD1\x81\xD0\xBA!" : "");
        ctx->scale = 1;
        return;
    }
    if (page == UI_PAGE_OTA_PROMPT) {
        u32 done = 0, total = 0;
        const char *ver = NULL;
        ui_ota_info(ota_state, &done, &total, &ver);
        char *p = b2; *p = '\0';
        const u8 *sp = (const u8 *)mc_weak_ptr((void *)g_ui_ota_src);
        if (sp && sp[0]) {
            p = ui_fmt_cstr(p, (const char *)sp);
            if (total != 0) p = ui_fmt_cstr(p, " \xC2\xB7 ");
        }
        if (total != 0) {
            p = ui_fmt_u32(p, total >> 10);
            ui_fmt_cstr(p, " \xD0\x9A\xD0\x91");
        }
        ctx->scale = 2;
        ui_cv_kv_row(ctx, P250_M, P250_R, 27, ver, b2);
        ui_cv_kv_row(ctx, P250_M, P250_R, 50, "\xD0\x92\xD0\xB5\xD1\x80\xD1\x81\xD0\xB8\xD1\x8F", OMMESH_FW_VER);
        ui_cv_text_fg(ctx, P250_M, 73, "\xD0\x9D\xD0\xB0\xD0\xB6\xD0\xBC: \xD0\x9E\xD1\x82\xD0\xBC\xD0\xB5\xD0\xBD\xD0\xB0");
        ui_cv_hold_pill(ctx, P250_M, P250_PILL_Y, P250_PILL_H, "\xD0\xA3\xD0\xB4\xD0\xB5\xD1\x80\xD0\xB6: \xD0\x9F\xD1\x80\xD0\xB8\xD0\xBD\xD1\x8F\xD1\x82\xD1\x8C");
        ctx->scale = 1;
        return;
    }
    if (page == UI_PAGE_BLE_PIN) {
        ui_cv_icon_ble(ctx, P250_M, 28, 1);
        ctx->scale = 2;
        ui_cv_text_fg(ctx, P250_M + 20, 29, "\xD0\x9A\xD0\xBE\xD0\xB4 \xD1\x81\xD0\xBE\xD0\xBF\xD1\x80\xD1\x8F\xD0\xB6\xD0\xB5\xD0\xBD\xD0\xB8\xD1\x8F");
        ui_fmt_ble_pin6(b1);
        ctx->scale = 4;
        ui_cv_center_col(ctx, W >> 1, 62, b1, ctx->acc);
        ctx->scale = 1;
        return;
    }
    if (page == UI_PAGE_OTA_STATUS) {
        u32 done = 0, total = 0;
        const char *ver = NULL;
        const char *st = ui_ota_info(ota_state, &done, &total, &ver);
        ui_fmt_ota_right(b2, ota_state, done, total);
        ctx->scale = 2;
        ui_cv_kv_row(ctx, P250_M, P250_R, 27, st, b2);
        ctx->scale = 1;
        ui_cv_progress(ctx, P250_M, 48, P250_FULL, 16, done, total);
        ctx->scale = 2;
        char *p = ui_fmt_u32(b1, done >> 10);
        p = ui_fmt_cstr(p, " / ");
        p = ui_fmt_u32(p, total >> 10);
        ui_fmt_cstr(p, " \xD0\x9A\xD0\x91");
        ui_cv_kv_row(ctx, P250_M, P250_R, 72, b1, ver);
        ui_cv_kv_row(ctx, P250_M, P250_R, 96, "\xD0\x92\xD0\xB5\xD1\x80\xD1\x81\xD0\xB8\xD1\x8F", OMMESH_FW_VER);
        ctx->scale = 1;
        return;
    }

    /* --- Shared Nodes/Neighbors page (up to 5 crisp scale=2 rows, or 4 + "+N") --- */
#if defined(ROLE_COMPANION)
    if (page == 2u) {
#elif defined(ROLE_REPEATER)
    if (page == 1u) {
#else
    if ((is_comp && page == 2u) || (!is_comp && page == 1u)) {
#endif
        u8 nidx[5];
        u32 total = ui_collect_neighbors(node, nidx, 5u);
        ctx->scale = 2;
        if (total == 0u) {
            ui_cv_center_col(ctx, W >> 1, 64, "\xD0\x9F\xD1\x83\xD1\x81\xD1\x82\xD0\xBE", ctx->dim);
            ctx->scale = 1;
            return;
        }
        u32 shown = (total > 5u) ? 4u : total;
        u32 pitch = (total <= 4u) ? 22u : 19u;
        u32 y0    = (total <= 4u) ? 28u : 26u;
        for (u32 i = 0; i < shown; i++) {
            ui_fmt_nbr_entry_paper(node, nidx[i], is_comp, b1, b2);
            ui_cv_kv_row(ctx, P250_M, P250_R, (i32)(y0 + i * pitch), b1, b2);
        }
        if (total > shown) {
            char *p = ui_fmt_chr(b1, '+');
            ui_fmt_u32(p, total - shown);
            ui_cv_text_fg(ctx, P250_M, (i32)(y0 + shown * pitch), b1);
        }
        ctx->scale = 1;
        return;
    }

#if !defined(ROLE_REPEATER)
    if (is_comp) {
        if (page == 0u) {
            const u8 *sc = (const u8 *)mc_weak_ptr((void *)&g_comp_ui_show_clock);
            if (sc && *sc) {
                ui_fmt_home_clock(b1, node);
                if (unread == 0) {
                    ctx->scale = 6;
                    ui_cv_center_col(ctx, W >> 1, 52, b1, ctx->fg);
                    ctx->scale = 1;
                } else {
                    ctx->scale = 4;
                    ui_cv_center_col(ctx, W >> 1, 35, b1, ctx->fg);
                    ctx->scale = 1;
                    ui_fmt_u32(b2, unread);
                    i32 tw = (i32)ui_cv_utf8_width(b2, 3) + 44;
                    i32 x0 = (W - tw) >> 1;
                    ui_cv_icon_env(ctx, x0, 76, 34, 24, unread);
                    ctx->scale = 3;
                    ui_cv_text_col(ctx, x0 + 44, 78, b2, ctx->acc);
                    ctx->scale = 1;
                }
            } else {
                ui_fmt_u32(b1, unread);
                i32 tw = (i32)ui_cv_utf8_width(b1, 4) + 52;
                i32 x0 = (W - tw) >> 1;
                ui_cv_icon_env(ctx, x0, 58, 40, 28, unread);
                ctx->scale = 4;
                ui_cv_text_col(ctx, x0 + 52, 58, b1, unread ? ctx->acc : ctx->fg);
                ctx->scale = 1;
            }
            return;
        }
        if (page == 1u) {
            const char *m_from = NULL, *m_text = NULL;
            u32 m_ts = 0u, m_idx = 0u;
            u32 avail = ui_cur_msg(&m_from, &m_text, &m_ts, &m_idx);
            if (avail == 0u) {
                ui_cv_icon_env(ctx, (W - 38) >> 1, 44, 38, 26, 0);
                ctx->scale = 2;
                ui_cv_center_col(ctx, W >> 1, 78, "\xD0\x9D\xD0\xB5\xD1\x82 \xD1\x81\xD0\xBE\xD0\xBE\xD0\xB1\xD1\x89\xD0\xB5\xD0\xBD\xD0\xB8\xD0\xB9", ctx->dim);
                ctx->scale = 1;
                return;
            }
            const char *body = ui_split_channel_sender(m_from, m_text, b1, sizeof(b1));
            ctx->scale = 2;
            ui_draw_msg_meta(ctx, node, P250_M, P250_R, 28, 18, 1u, (m_idx > 0u) ? 1u : 0u,
                             m_idx, avail, m_from, b1, m_ts);
            ctx->scale = 1;
            ui_cv_hline(ctx, P250_M, P250_R, 47, ctx->fg);
            ui_cv_hline(ctx, P250_M, P250_R, 48, ctx->fg);

            i32 body_y = 51;
            i32 avail_h = 122 - body_y - 2;
            i32 bx = P250_M + 7;
            i32 bw = P250_R - bx;
            u32 max_l2 = mc_udiv32((u32)(avail_h + 4), 18u);
            u32 max_l1 = mc_udiv32((u32)(avail_h + 3), 10u);
            if (max_l2 == 0u) max_l2 = 1u;
            if (max_l1 == 0u) max_l1 = 1u;

            u32 lines;
            i32 bar_h;
            const char *slice = ui_msg_slice_body(body);
            const char *next_p = NULL;
            if (g_ui_msg_scroll_off == 0u && ui_cv_fits_wrapped(slice, bw, 2u, max_l2)) {
                ctx->scale = 2;
                lines = ui_cv_draw_wrapped_page(ctx, bx, body_y, bw, 18u, max_l2, slice, 0u, &next_p);
                ctx->scale = 1;
                if (lines == 0u) lines = 1u;
                bar_h = (i32)(lines * 18u - 4u);
            } else {
                lines = ui_cv_draw_wrapped_page(ctx, bx, body_y, bw, 10u, max_l1, slice, 1u, &next_p);
                if (lines == 0u) lines = 1u;
                bar_h = (i32)(lines * 10u - 3u);
            }
            if (!s_ui_render_ro) {
                g_ui_msg_next_off = (next_p && *next_p) ? (u32)(next_p - body) : 0u;
            }
            if (bar_h > avail_h) bar_h = avail_h;
            ui_cv_fill_rect(ctx, P250_M, body_y, 3, bar_h, ctx->acc);
            return;
        }
        if (page == 3u) {
            ctx->scale = 2;
            char *p = ui_fmt_freq_mhz(b1, node->radio.freq_hz);
            ui_fmt_cstr(p, " \xD0\x9C\xD0\x93\xD1\x86");
            p = ui_fmt_i32(b2, (i32)node->radio.tx_power);
            ui_fmt_cstr(p, " \xD0\xB4\xD0\x91\xD0\xBC");
            ui_cv_kv_row(ctx, P250_M, P250_R, 27, b1, b2);

            p = ui_fmt_cstr(b1, "SF"); p = ui_fmt_u32(p, node->radio.sf);
            p = ui_fmt_cstr(p, " \xC2\xB7 BW "); p = ui_fmt_bw_khz(p, node->radio.bw_hz);
            p = ui_fmt_cstr(p, " \xC2\xB7 CR"); ui_fmt_u32(p, node->radio.cr);
            ui_cv_text_fg(ctx, P250_M, 50, b1);

            const i16 *rp = (const i16 *)mc_weak_ptr((void *)&g_ui_last_rssi);
            i32 rssi = rp ? (i32)(*rp) : 0;
            if (rssi == 0 && node->neighbor_count > 0u) {
                u8 tidx = 0u;
                if (ui_collect_neighbors(node, &tidx, 1u) > 0u) rssi = (i32)node->neighbors[tidx].rssi;
            }
            p = ui_fmt_cstr(b1, "RSSI ");
            if (rssi == 0) ui_fmt_cstr(p, "--");
            else           ui_fmt_i32(p, rssi);
            ui_fmt_noise(b2, 0);
            ui_cv_kv_row(ctx, P250_M, P250_R, 73, b1, b2);

            p = ui_fmt_u32(b2, node->rx_count);
            p = ui_fmt_cstr(p, " / ");
            ui_fmt_u32(p, node->tx_count);
            ui_cv_kv_row(ctx, P250_M, P250_R, 96, "RX / TX", b2);
            ctx->scale = 1;
            return;
        }
        if (page == 4u) {
            u32 st = ui_gps_info(node, b2);
            ctx->scale = 2;
            if (st == 1u || st == 3u) {
                ui_fmt_udeg(b1, node->lat_udeg);
                ui_cv_text_fg(ctx, P250_M, 27, b1);
                ui_fmt_udeg(b1, node->lon_udeg);
                ui_cv_text_fg(ctx, P250_M, 48, b1);
                ui_cv_sat(ctx, P250_M, 71, 16);
                ui_cv_text_fg(ctx, P250_M + 22, 72, b2);
                ui_cv_hold_pill(ctx, P250_M, P250_PILL_Y, P250_PILL_H, "\xD0\x92\xD1\x8B\xD0\xBA\xD0\xBB GPS");
            } else {
                ui_cv_text_fg(ctx, P250_M, 28, b2);
                ui_cv_text_fg(ctx, P250_M, 52,
                              (st == 2u) ? "\xD0\x9F\xD0\xB8\xD1\x82\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 \xD0\xBE\xD1\x82\xD0\xBA\xD0\xBB."
                                         : "\xD0\x9E\xD0\xB6\xD0\xB8\xD0\xB4\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5 NMEA");
                ui_cv_hold_pill(ctx, P250_M, P250_PILL_Y, P250_PILL_H,
                                (st == 2u) ? "\xD0\x92\xD0\xBA\xD0\xBB GPS" : "\xD0\x92\xD1\x8B\xD0\xBA\xD0\xBB GPS");
            }
            ctx->scale = 1;
            return;
        }
        if (page == UI_PAGE_COMP_OTA) {
            const u32 *tp = (const u32 *)mc_weak_ptr((void *)&g_ui_ota_total);
            if (ota_state != OTA_UI_IDLE || (tp && *tp != 0)) {
                draw_paper250_body(ctx, node, is_comp, UI_PAGE_OTA_STATUS, ota_state, unread);
                return;
            }
            const char *top = NULL, *left = NULL, *right = NULL;
            u32 show = ui_ota_chk_info(&top, &left, &right);
            ctx->scale = 2;
            ui_cv_text_fg(ctx, P250_M, 28, top);
            if (left) {
                ui_cv_kv_row(ctx, P250_M, P250_R, 51, left, right);
                ui_cv_kv_row(ctx, P250_M, P250_R, 73, "\xD0\x92\xD0\xB5\xD1\x80\xD1\x81\xD0\xB8\xD1\x8F", OMMESH_FW_VER);
            } else {
                ui_cv_kv_row(ctx, P250_M, P250_R, 56, "\xD0\x92\xD0\xB5\xD1\x80\xD1\x81\xD0\xB8\xD1\x8F", OMMESH_FW_VER);
            }
            if (show) {
                ui_cv_hold_pill(ctx, P250_M, P250_PILL_Y, P250_PILL_H,
                                (show == 2u) ? "\xD0\xA3\xD1\x81\xD1\x82\xD0\xB0\xD0\xBD\xD0\xBE\xD0\xB2\xD0\xB8\xD1\x82\xD1\x8C"
                                             : "\xD0\x9F\xD1\x80\xD0\xBE\xD0\xB2\xD0\xB5\xD1\x80\xD0\xB8\xD1\x82\xD1\x8C");
            }
            ctx->scale = 1;
            return;
        }
        /* Advert (page 6) */
        ui_cv_icon_beacon(ctx, 28, 48, 18, 0);
        ctx->scale = 2;
        ui_cv_text_fg(ctx, 58, 32, "\xD0\x9B\xD0\xBE\xD0\xBA\xD0\xB0\xD0\xBB\xD1\x8C\xD0\xBD\xD1\x8B\xD0\xB9");
        ui_cv_text_fg(ctx, 58, 56, ui_adv_comp_sub());
        ui_cv_hold_pill(ctx, P250_M, P250_PILL_Y, P250_PILL_H, "\xD0\x9E\xD1\x82\xD0\xBF\xD1\x80\xD0\xB0\xD0\xB2\xD0\xB8\xD1\x82\xD1\x8C");
        ctx->scale = 1;
        return;
    }
#endif

#if !defined(ROLE_COMPANION)
    /* Repeater Wide E-Paper 250x122 */
    if (page == 0u) {
        UiSpoolInfo si;
        u32 has_sp = ui_get_spool_info(node, &si);
        u32 n_nbr = ui_collect_neighbors(node, NULL, 0u);
        ctx->scale = 2;
        char *p = ui_fmt_cstr(b1, "ID #"); ui_fmt_hex(p, node->pub_key, 2);
        ui_fmt_nbr_count_ru(b2, n_nbr);
        ui_cv_kv_row(ctx, P250_M, P250_R, 27, b1, b2);

        ui_cv_hline(ctx, P250_M, P250_R, 46, ctx->fg);
        ui_cv_hline(ctx, P250_M, P250_R, 47, ctx->fg);

        ui_fmt_uptime(b2, node->uptime_ms);
        ui_cv_kv_row(ctx, P250_M, P250_R, 53, "\xD0\x90\xD0\xBF\xD1\x82\xD0\xB0\xD0\xB9\xD0\xBC", b2);
        ui_cv_kv_row(ctx, P250_M, P250_R, 76, "\xD0\xA1\xD0\xB1\xD0\xBE\xD1\x80\xD0\xBA\xD0\xB0", OMMESH_FW_VER);
        if (has_sp) {
            ui_fmt_spool_home_val(b2, &si);
            ui_cv_kv_row(ctx, P250_M, P250_R, 99, "\xD0\x90\xD1\x80\xD1\x85\xD0\xB8\xD0\xB2", b2);
        } else {
            p = ui_fmt_freq_mhz(b1, node->radio.freq_hz);
            ui_fmt_cstr(p, " \xD0\x9C\xD0\x93\xD1\x86");
            p = ui_fmt_i32(b2, (i32)node->radio.tx_power);
            ui_fmt_cstr(p, " \xD0\xB4\xD0\x91\xD0\xBC");
            ui_cv_kv_row(ctx, P250_M, P250_R, 99, b1, b2);
        }
        ctx->scale = 1;
    } else if (page == 2u) {
        ctx->scale = 2;
        ui_fmt_u32(b2, node->rx_count);  ui_cv_kv_row(ctx, P250_M, 118, 28, "RX", b2);
        ui_fmt_u32(b2, node->tx_count);  ui_cv_kv_row(ctx, 130, P250_R, 28, "TX", b2);
        ui_fmt_u32(b2, node->fwd_count); ui_cv_kv_row(ctx, P250_M, 118, 51, "FWD", b2);
        ui_fmt_rx_err_pct(b2, node);     ui_cv_kv_row(ctx, 130, P250_R, 51, "ERR", b2);
        ui_cv_fill_rect(ctx, 123, 27, 2, 40, ctx->fg);
        ui_cv_hline(ctx, P250_M, P250_R, 70, ctx->fg);
        ui_cv_hline(ctx, P250_M, P250_R, 71, ctx->fg);
        ui_fmt_airtime_val(b2);
        ui_cv_kv_row(ctx, P250_M, P250_R, 77, "\xD0\xAD\xD1\x84\xD0\xB8\xD1\x80", b2);
        const i16 *np = (const i16 *)mc_weak_ptr((void *)&g_ui_noise_dbm);
        i32 nv = np ? (i32)(*np) : 0;
        if (nv == 0) ui_fmt_cstr(b2, "--");
        else { char *p = ui_fmt_i32(b2, nv); ui_fmt_cstr(p, " \xD0\xB4\xD0\x91\xD0\xBC"); }
        ui_cv_kv_row(ctx, P250_M, P250_R, 100, "\xD0\xA8\xD1\x83\xD0\xBC", b2);
        ctx->scale = 1;
    } else if (page == 3u) {
        ui_fmt_freq_mhz(b1, node->radio.freq_hz);
        ctx->scale = 3;
        i32 ex = ui_cv_text_col(ctx, P250_M, 28, b1, ctx->acc);
        ctx->scale = 2;
        ui_cv_text_fg(ctx, ex + 6, 35, "\xD0\x9C\xD0\x93\xD1\x86");
        char *p = ui_fmt_cstr(b1, "SF"); p = ui_fmt_u32(p, node->radio.sf);
        p = ui_fmt_cstr(p, " \xC2\xB7 CR"); ui_fmt_u32(p, node->radio.cr);
        p = ui_fmt_cstr(b2, "BW "); p = ui_fmt_bw_khz(p, node->radio.bw_hz);
        ui_fmt_cstr(p, " \xD0\xBA\xD0\x93\xD1\x86");
        ui_cv_kv_row(ctx, P250_M, P250_R, 62, b1, b2);
        p = ui_fmt_i32(b1, (i32)node->radio.tx_power); ui_fmt_cstr(p, " \xD0\xB4\xD0\x91\xD0\xBC");
        ui_fmt_noise(b2, 1);
        ui_cv_kv_row(ctx, P250_M, P250_R, 92, b1, b2);
        ctx->scale = 1;
    } else if (page == UI_PAGE_RPTR_ARCHIVE) {
        UiSpoolInfo si;
        ui_get_spool_info(node, &si);
        draw_paper250_rptr_archive(ctx, &si);
    } else {
        ctx->scale = 2;
        ui_fmt_powersave_val(b2, node);
        ui_cv_kv_row(ctx, P250_M, P250_R, 30, "\xD0\xAD\xD0\xBD\xD0\xB5\xD1\x80\xD0\xB3\xD0\xBE\xD1\x81\xD0\xB1.", b2);
        ui_fmt_duty_val(b2);
        ui_cv_kv_row(ctx, P250_M, P250_R, 58, "\xD0\x9B\xD0\xB8\xD0\xBC\xD0\xB8\xD1\x82 \xD1\x8D\xD1\x84\xD0\xB8\xD1\x80\xD0\xB0", b2);
        ui_cv_hold_pill(ctx, P250_M, P250_PILL_Y, P250_PILL_H, "\xD0\x9E\xD0\xBA\xD0\xBD\xD0\xBE BLE");
        ctx->scale = 1;
    }
#endif
}
#endif /* UI_HAS_PAPER250 */

/* ============================================================================
 * 3. Public Render Entrypoints
 * ============================================================================ */

static u32 ui_surface_supported(u8 mode) {
    if (mode == 0u) return 1u;
    if (mode == 1u) return UI_HAS_TFT160 ? 1u : 0u;
    if (mode == 2u || mode == 3u) return UI_HAS_LARGE ? 1u : 0u;
    if (mode == 4u) return UI_HAS_PAPER250 ? 1u : 0u;
    return 0u;
}

static u32 ui_render_surface_impl(void *ui, const NodeState *node, u32 now_ms,
                                  u8 *buf, u32 mode_and_band, u32 read_only) {
    if (!ui || !node || !buf) return 0;

    u8 mode = (u8)(mode_and_band & 0xFFu);
    if (!ui_surface_supported(mode)) return 0;

    u8 *os_p = (u8 *)mc_weak_ptr((void *)&g_ui_ota_state);
    u32 ota_state = os_p ? (u32)(*os_p) : 0u;
    /* Auto-clear transient OTA_UI_ERROR overlay after 15 s so screen never stays stuck */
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
            }
        } else {
            g_ui_ota_err_since_ms = 0u;
        }
    }
    if (ota_state == OTA_UI_PROMPT) {
        u8 *dec_p = (u8 *)mc_weak_ptr((void *)&g_ui_ota_decision);
        if (dec_p && *dec_p == OTA_DECISION_ACCEPT) ota_state = OTA_UI_RECEIVING;
    }

    CvCtx ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.buf = buf;
    ctx.mode = mode;
    ctx.scale = 1;

    switch (mode) {
        case 1: ctx.w = 160; ctx.h = 80;  ctx.stride = 320; break;
        case 2: ctx.w = 240; ctx.h = 135; ctx.stride = 480; break;
        case 3: ctx.w = 200; ctx.h = 200; ctx.stride = 25;  break;
        case 4: ctx.w = 250; ctx.h = 122; ctx.stride = 32;  break;
        default: ctx.w = 128; ctx.h = 64; ctx.stride = 0;   break;
    }
    ctx.xmax = ctx.w;

    u32 by0 = (mode_and_band >> 8) & 0xFFFu;
    u32 bh  = (mode_and_band >> 20) & 0xFFFu;
    if (bh == 0) bh = ctx.h;
    u32 by1 = by0 + bh;
    if (by1 > ctx.h) by1 = ctx.h;
    ctx.by0 = (u16)by0;
    ctx.by1 = (u16)by1;
    u32 band_rows = (by1 > by0) ? (by1 - by0) : 0u;

    /* Clear buffer */
    if (mode == 0u) {
        memset(buf, 0, 1024);
    } else if (mode < 3u) {
        memset(buf, 0, band_rows * ctx.stride);
    } else {
        memset(buf, 0xFF, band_rows * ctx.stride);
    }

#if defined(ROLE_COMPANION)
    u32 is_comp = 1u;
#elif defined(ROLE_REPEATER)
    u32 is_comp = 0u;
#else
    u32 is_comp = (node->role == MC_ADV_TYPE_CHAT) ? 1u : 0u;
#endif
    UiCatchupInfo cu_chk;
    u32 catchup_act = is_comp ? ui_get_catchup_info(node, &cu_chk) : 0u;

    /* Check screen lit state (Power-Off, BLE PIN or OTA auto-wakes; catchup keeps AUTO/MANUAL lit; read_only bypasses sleep) */
    u32 pwroff = (node->flags & NODE_FLAG_POWEROFF) ? 1u : 0u;
    const u32 *pin_act_p = (const u32 *)mc_weak_ptr((void *)&g_ui_ble_pin_active);
    u32 pin_act = pin_act_p ? *pin_act_p : 0u;
    if (!read_only && !pwroff && !pin_act && ota_state == OTA_UI_IDLE) {
        u8 smode = ui_get_mode(ui);
        if (smode == UI_MODE_OFF) return 0;
        if (!catchup_act) {
            if (smode == UI_MODE_MANUAL) {
                if (ui_get_manoff(ui)) return 0;
                u32 lit = ui_get_lit(ui);
                if (ui_manual_expired(now_ms, lit)) {
                    ui_set_manoff(ui, 1);
                    return 0;
                }
            } else {
                if (ui_auto_expired(now_ms, ui_get_lit(ui))) return 0;
            }
        }
    }

    /* Idle return to favorite/home screen after 60s (unsigned wrap-safe; skipped for read-only snapshot) */
    u32 page = ui_get_page(ui);
    u8 home_pg = ui_get_home(ui);
    if (!read_only && ota_state == OTA_UI_IDLE && !catchup_act &&
        ui_get_alert(ui) != 0xFEu && page != (u32)home_pg) {
        u32 lp = ui_get_last_press(ui);
        u32 elapsed = now_ms - lp;
        if (elapsed >= UI_HOME_AFTER_MS && elapsed < 0x80000000u) {
            page = home_pg;
            ui_set_page(ui, home_pg);
        }
    }

    u32 pcnt = ui_effective_page_count((const McUiState *)ui, node, is_comp);

    if (pwroff) {
        page = UI_PAGE_POWEROFF;
    } else if (pin_act) {
        page = UI_PAGE_BLE_PIN;
    } else if (ota_state == OTA_UI_PROMPT) {
        page = UI_PAGE_OTA_PROMPT;
    } else if (ota_state != OTA_UI_IDLE || ui_get_alert(ui) == 0xFEu) {
        page = UI_PAGE_OTA_STATUS;
    } else if (catchup_act) {
        page = UI_PAGE_CATCHUP;
    } else if (page >= pcnt) {
        page = 0;
    }

    if (!read_only && (!is_comp || page != 1u)) {
        g_ui_msg_idx = 0u;
        g_ui_msg_scroll_off = 0u;
        g_ui_msg_next_off = 0u;
    }

    /* Badge reflects queued client-unfetched text messages (cleared by client
     * sync or local Messages view), falling back to g_ui_msg_count - g_ui_msg_seen
     * only in standalone UI-only test/preview harnesses without comp_state.c. */
    u32 unread = ui_get_unread(ui);
#if !defined(ROLE_REPEATER)
    if (is_comp) {
#if defined(ROLE_COMPANION)
        if (!read_only && page == 1u) mc_companion_ui_mark_seen();
        unread = mc_companion_ui_pending_messages();
        if (!read_only) ui_set_unread(ui, (u8)(unread > 255u ? 255u : unread)); /* Saturated to u8. */
#else
        u32 (*pend_fn)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_companion_ui_pending_messages);
        if (pend_fn) {
            if (!read_only && page == 1u) {
                void (*seen_fn)(void) = (void (*)(void))mc_weak_ptr((void *)mc_companion_ui_mark_seen);
                if (seen_fn) seen_fn();
            }
            unread = pend_fn();
            if (!read_only) ui_set_unread(ui, (u8)(unread > 255u ? 255u : unread)); /* Saturated to u8. */
        } else {
            const u32 *mcp = (const u32 *)mc_weak_ptr((void *)&g_ui_msg_count);
            if (mcp) {
                u32 total_m = *mcp;
                u32 seen = g_ui_msg_seen;
                if (seen > total_m) seen = 0;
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
    s_ui_render_ro = (u8)(read_only ? 1u : 0u);

    /* Setup palette */
#if UI_HAS_COLOR_TFT
    if (mode == 1u || mode == 2u) {
        ctx.fg = COL_TFT_FG;
        ctx.bg = COL_TFT_BG;
        ctx.dim = COL_TFT_DIM;
        ctx.cardbg = COL_TFT_CARDBG;
        ctx.cardbd = COL_TFT_CARDBD;
        ctx.acc = is_comp ? COL_TFT_COMP : COL_TFT_RPTR;
        if (page == UI_PAGE_OTA_STATUS || page == UI_PAGE_OTA_PROMPT) {
            ctx.acc = (ota_state == OTA_UI_ERROR) ? COL_TFT_RED : COL_TFT_AMBER;
        } else if (page == UI_PAGE_POWEROFF) {
            ctx.acc = COL_TFT_RED;
        } else if (!is_comp && page == UI_PAGE_RPTR_ARCHIVE) {
            UiSpoolInfo si_col;
            if (ui_get_spool_info(node, &si_col) && si_col.needs_format) {
                ctx.acc = COL_TFT_AMBER;
            }
        }
        ui_cv_fill_rect(&ctx, 0, 0, ctx.w, ctx.h, COL_TFT_BG);
    } else
#endif
    {
        ctx.fg = 1; ctx.bg = 0; ctx.acc = 1; ctx.dim = 1; ctx.cardbg = 0; ctx.cardbd = 1;
    }

    char vbuf[24];
    u16 batt = node->batt_mv;

    if (mode == 0u) {
        /* OLED 128x64 header */
        if (is_comp && page < UI_PAGE_OTA_STATUS && ui_ble_icon_visible()) {
            ui_cv_icon_ble(&ctx, batt ? 90 : 120, 0, 0);
        }
        if (batt) {
            ui_fmt_volts(vbuf, batt, 0);
            ui_cv_right_col(&ctx, 127, 2, vbuf, 1);
        }
        const char *title = ui_resolve_title(node, is_comp, page);
        u16 txmax = (is_comp && page < UI_PAGE_OTA_STATUS) ? 88u : 96u;
        if (!batt) txmax += 28u;
        ctx.xmax = txmax;
        ui_cv_text_fg(&ctx, 1, 2, title);
        ctx.xmax = 128;

        ui_cv_hline(&ctx, 0, 128, 10, 1);
        if (page < UI_PAGE_OTA_STATUS) {
            i32 x0 = (i32)mc_udiv32(page << 7, pcnt);
            i32 x1 = (i32)mc_udiv32((page + 1u) << 7, pcnt);
            ui_cv_hline(&ctx, x0, x1, 11, 1);
        }
        draw_oled_body(&ctx, node, is_comp, page, ota_state, unread);
    } else if (mode == 1u) {
#if UI_HAS_TFT160
        /* TFT 160x80 header */
        ui_cv_fill_rect(&ctx, 0, 0, 160, 14, COL_TFT_HDR);
        ui_cv_hline(&ctx, 0, 160, 14, COL_TFT_CARDBD);
        i32 bx0 = (page < UI_PAGE_OTA_STATUS) ? (i32)mc_udiv32(page * 160u, pcnt) : 0;
        i32 bx1 = (page < UI_PAGE_OTA_STATUS) ? (i32)mc_udiv32((page + 1u) * 160u, pcnt) : 160;
        ui_cv_hline(&ctx, bx0, bx1, 14, ctx.acc);
        ui_cv_hline(&ctx, bx0, bx1, 15, ctx.acc);

        if (is_comp && page < UI_PAGE_OTA_STATUS && ui_ble_icon_visible()) {
            ui_cv_icon_ble(&ctx, batt ? 118 : 149, 2, 0);
        }
        if (batt) {
            ui_fmt_volts(vbuf, batt, 0);
            ui_cv_right_col(&ctx, 156, 3, vbuf, ctx.fg);
        }
        const char *title = ui_resolve_title(node, is_comp, page);
        u16 txmax = (is_comp && page < UI_PAGE_OTA_STATUS) ? 115u : 124u;
        if (!batt) txmax += 28u;
        ctx.xmax = txmax;
        ui_cv_text_fg(&ctx, 4, 3, title);
        ctx.xmax = 160;

        draw_tft160_body(&ctx, node, is_comp, page, ota_state, unread);
#endif
    } else if (mode == 4u) {
#if UI_HAS_PAPER250
        /* Wide E-Paper 250x122 header (compact 22px chrome, 2px black strokes) */
        i32 W = 250;
        ui_cv_hline(&ctx, 0, W, 19, ctx.fg);
        ui_cv_hline(&ctx, 0, W, 20, ctx.fg);

        i32 bx0 = (page < UI_PAGE_OTA_STATUS) ? (i32)mc_udiv32(page * (u32)W, pcnt) : 0;
        i32 bx1 = (page < UI_PAGE_OTA_STATUS) ? (i32)mc_udiv32((page + 1u) * (u32)W, pcnt) : W;
        ui_cv_hline(&ctx, bx0, bx1, 21, ctx.acc);
        ui_cv_hline(&ctx, bx0, bx1, 22, ctx.acc);

        i32 right_end = W - P250_M;
        if (batt) {
            ui_fmt_volts(vbuf, batt, 0);
            ctx.scale = 2;
            ui_cv_right_col(&ctx, right_end, 3, vbuf, ctx.fg);
            right_end -= (i32)ui_cv_utf8_width(vbuf, 2u) + 6;
            ctx.scale = 1;
        }
        if (is_comp && page < UI_PAGE_OTA_STATUS && ui_ble_icon_visible()) {
            ui_cv_icon_ble(&ctx, right_end - 14, 2, 1);
            right_end -= 18;
        }
        const char *title = ui_resolve_title(node, is_comp, page);
        ctx.xmax = (u16)(right_end > P250_M ? right_end : P250_M);
        ctx.scale = 2;
        ui_cv_text_fg(&ctx, P250_M, 3, title);
        ctx.scale = 1;
        ctx.xmax = (u16)W;

        draw_paper250_body(&ctx, node, is_comp, page, ota_state, unread);
#endif
    } else {
#if UI_HAS_LARGE
        /* Large surfaces (240x135 TFT, 200x200 EPD) header */
        i32 W = (i32)ctx.w;
        if (mode == 2u) ui_cv_fill_rect(&ctx, 0, 0, W, 22, COL_TFT_HDR);
        u32 dcol = (mode == 2u) ? COL_TFT_CARDBD : ctx.fg;
        ui_cv_hline(&ctx, 0, W, 22, dcol);
        ui_cv_hline(&ctx, 0, W, 23, dcol);

        i32 bx0 = (page < UI_PAGE_OTA_STATUS) ? (i32)mc_udiv32(page * (u32)W, pcnt) : 0;
        i32 bx1 = (page < UI_PAGE_OTA_STATUS) ? (i32)mc_udiv32((page + 1u) * (u32)W, pcnt) : W;
        ui_cv_hline(&ctx, bx0, bx1, 24, ctx.acc);
        ui_cv_hline(&ctx, bx0, bx1, 25, ctx.acc);

        if (batt) {
            ui_fmt_volts(vbuf, batt, 0);
            ctx.scale = 2;
            ui_cv_right_col(&ctx, W - 6, 4, vbuf, ctx.fg);
            ctx.scale = 1;
        }
        if (is_comp && page < UI_PAGE_OTA_STATUS && ui_ble_icon_visible()) {
            ui_cv_icon_ble(&ctx, batt ? (W - 78) : (W - 20), 3, 1);
        }
        const char *title = ui_resolve_title(node, is_comp, page);
        i32 txmax = (is_comp && page < UI_PAGE_OTA_STATUS) ? (W - 82) : (W - 64);
        if (!batt) txmax += 58;
        ctx.xmax = (u16)txmax;
        ctx.scale = 2;
        ui_cv_text_fg(&ctx, 6, 4, title);
        ctx.scale = 1;
        ctx.xmax = (u16)W;

        draw_large_body(&ctx, node, is_comp, page, ota_state, unread);
#endif
    }

    s_ui_render_ro = 0u;
    return 1;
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

    u32 is_comp = (nd && nd->role == MC_ADV_TYPE_CHAT) ? 1u : 0u;
    u32 pcnt = ui_effective_page_count((const McUiState *)ui, nd, is_comp);
    out->is_comp  = (u8)is_comp;
    out->page_cnt = (u8)pcnt;

    const u8  *os_p  = (const u8  *)mc_weak_ptr((void *)&g_ui_ota_state);
    const u32 *er_p  = (const u32 *)mc_weak_ptr((void *)&g_ui_ota_err);
    const u32 *dn_p  = (const u32 *)mc_weak_ptr((void *)&g_ui_ota_done);
    const u32 *tt_p  = (const u32 *)mc_weak_ptr((void *)&g_ui_ota_total);
#if !defined(ROLE_REPEATER)
    const u8  *ck_p  = (const u8  *)mc_weak_ptr((void *)&g_ui_ota_chk);
#endif
    const u32 *pa_p  = (const u32 *)mc_weak_ptr((void *)&g_ui_ble_pin_active);
    u32 ota_st = os_p ? (u32)(*os_p) : 0u;
    u32 pin_act = (pa_p && *pa_p != 0u) ? 1u : 0u;

    out->ota_state = (u8)ota_st;
    out->ota_err   = er_p ? (u8)(*er_p) : 0u;
#if !defined(ROLE_REPEATER)
    out->ota_chk   = ck_p ? *ck_p : 0u;
#endif
    out->ota_done  = dn_p ? *dn_p : 0u;
    out->ota_total = tt_p ? *tt_p : 0u;
    out->pin_act   = (u8)pin_act;

    u32 page = 0u;
    u32 on = 1u;
    u32 pwroff = (nd && (nd->flags & NODE_FLAG_POWEROFF)) ? 1u : 0u;
    UiCatchupInfo cu_snap;
    u32 catchup_act = is_comp ? ui_get_catchup_info(nd, &cu_snap) : 0u;
    if (ui) {
        out->has_st  = 1u;
        out->ui_mode = ui_get_mode(ui);
        out->unread  = ui_get_unread(ui);
#if !defined(ROLE_REPEATER)
        if (is_comp) {
#if defined(ROLE_COMPANION)
            u32 p = mc_companion_ui_pending_messages();
            out->unread = (u8)(p > 255u ? 255u : p);
#else
            u32 (*pend_fn)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_companion_ui_pending_messages);
            if (pend_fn) {
                u32 p = pend_fn();
                out->unread = (u8)(p > 255u ? 255u : p);
            }
#endif
        }
#endif
        page         = ui_get_page(ui);
        if (!pwroff && !pin_act && ota_st == OTA_UI_IDLE) {
            if (out->ui_mode == UI_MODE_OFF) {
                on = 0u;
            } else if (!catchup_act) {
                if (out->ui_mode == UI_MODE_MANUAL) {
                    u32 lit = ui_get_lit(ui);
                    if (ui_get_manoff(ui) || ui_manual_expired(now_ms, lit)) on = 0u;
                } else {
                    if (ui_auto_expired(now_ms, ui_get_lit(ui))) on = 0u;
                }
            }
        }
    }
    if (pwroff) page = UI_PAGE_POWEROFF;
    else if (pin_act) page = UI_PAGE_BLE_PIN;
    else if (ota_st == OTA_UI_PROMPT) page = UI_PAGE_OTA_PROMPT;
    else if (ota_st != OTA_UI_IDLE || (ui && ui_get_alert(ui) == 0xFEu)) page = UI_PAGE_OTA_STATUS;
    else if (catchup_act) page = UI_PAGE_CATCHUP;
    else if (page >= pcnt) page = 0u;

    out->page      = (u8)page;
    out->screen_on = (u8)on;
}

u32 mc_ui_remote_render_band(const NodeState *node, u32 mode, u32 band_y0, u32 band_h, u8 *buf) {
    const NodeState *nd = node ? node : g_ui_last_node;
    if (!nd || !buf) return 0u;
    if (!ui_surface_supported((u8)mode)) return 0u;

    /* Copy live UiState onto stack and render read-only so remote snapshots
     * NEVER mutate page, sleep timer, history index, or unread/seen counters. */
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
    u32 is_comp = (nd && nd->role == MC_ADV_TYPE_CHAT) ? 1u : 0u;
    u32 pcnt = ui_effective_page_count((const McUiState *)ui, nd, is_comp);

    if (action == 3u) { /* clear OTA error/overlay or catch-up overlay */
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
        if (action == 1u) { /* next page */
            u8 p = (u8)(ui_get_page(ui) + 1u);
            if (p >= pcnt) p = 0u;
            ui_set_page(ui, p);
        } else if (action == 2u) { /* prev page */
            u8 cur = ui_get_page(ui);
            u8 p = (u8)((cur == 0u) ? (pcnt - 1u) : (cur - 1u));
            ui_set_page(ui, p);
        } else if (action == 4u && arg < pcnt) { /* set page */
            ui_set_page(ui, (u8)arg);
        }
        /* Wake display so physical screen reflects remote action */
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
    return mc_ui_render_surface(ui, node, now_ms, fb, 0u);
}
