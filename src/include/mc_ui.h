/* ============================================================================
 * MeshCore Shared Freestanding C — Multi-Surface Russian UI Internal Header
 * ============================================================================ */
#ifndef MC_UI_H
#define MC_UI_H

#include "mc_types.h"
#include "mc_core.h"

/* UI constants not in mc_consts.h */
#define UI_DEFAULT_TIMEOUT_MS   15000u
#define UI_BTN_DEBOUNCE_MS      25u

/* Compile-time single-surface specialization for concrete board firmware builds.
 * Generic builds (QEMU test suites, ui_preview) leave UI_FIXED_MODE undefined
 * so all 6 surfaces and both fonts remain compiled in. */
#if defined(TARGET_BOARD_PROMICRO) || defined(TARGET_BOARD_HELTEC_V4) || \
    defined(TARGET_BOARD_HELTEC_V4_R8) || defined(TARGET_BOARD_HELTEC_V3) || \
    defined(TARGET_BOARD_T3S3)
#define UI_FIXED_MODE   0u
#elif defined(TARGET_BOARD_T096)
#define UI_FIXED_MODE   1u
#elif defined(TARGET_BOARD_T114)
#define UI_FIXED_MODE   2u
#elif defined(TARGET_BOARD_T_ECHO)
#define UI_FIXED_MODE   3u
#elif defined(TARGET_BOARD_MESH_POCKET) || defined(TARGET_BOARD_HELTEC_PAPER)
#define UI_FIXED_MODE   4u
#elif defined(TARGET_BOARD_M5STACK_E22)
#define UI_FIXED_MODE   5u
#endif

#if defined(UI_FIXED_MODE)
#define UI_HAS_OLED     (UI_FIXED_MODE == 0u)
#define UI_HAS_RGB565   (UI_FIXED_MODE == 1u || UI_FIXED_MODE == 2u || UI_FIXED_MODE == 5u)
#define UI_HAS_EPD      (UI_FIXED_MODE == 3u || UI_FIXED_MODE == 4u)
#define UI_HAS_8X11     (UI_FIXED_MODE != 0u)
#else
#define UI_HAS_OLED     1
#define UI_HAS_RGB565   1
#define UI_HAS_EPD      1
#define UI_HAS_8X11     1
#endif

#define UI_INTENT_NONE          0u
#define UI_INTENT_NEXT          1u
#define UI_INTENT_BACK          2u
#define UI_INTENT_ACT           3u

#define UI_MODE_AUTO            0u
#define UI_MODE_MANUAL          1u
#define UI_MODE_OFF             2u
#define UI_MODE_UNSET           0xffu

/* Canonical cross-ISA UI & button state (40 bytes) */
typedef struct {
    u32 down_at;      /* +0:  button press start timestamp (ms) */
    u32 last_up;      /* +4:  button release timestamp (ms) */
    u32 timeout_ms;   /* +8:  auto-off timeout (0 -> UI_DEFAULT_TIMEOUT_MS) */
    u32 lit_until;    /* +12: screen lit deadline (ms) */
    u32 last_press;   /* +16: last button interaction timestamp (ms) */
    u32 alert_until;  /* +20: active alert overlay deadline (ms) */
    u8  mode;         /* +24: UI_MODE_AUTO(0), UI_MODE_MANUAL(1), UI_MODE_OFF(2) */
    u8  page_idx;     /* +25: active carousel page index */
    u8  page_count;   /* +26: total pages (0 -> derived from role) */
    u8  role;         /* +27: MC_ADV_TYPE_CHAT / MC_ADV_TYPE_REPEATER */
    u8  is_down;      /* +28: debounced button currently pressed */
    u8  long_sent;    /* +29: long-press ACT already emitted */
    u8  clicks;       /* +30: pending short-click counter */
    u8  waking;       /* +31: press woke a dark screen (suppresses first intent) */
    u8  manual_off;   /* +32: MANUAL screen explicitly turned off */
    u8  unread;       /* +33: unread message badge count */
    u8  alert_code;   /* +34: active alert overlay code (0xFE = OTA status) */
    u8  home_page;    /* +35: favorite/home screen page index (0..page_count-1) */
    u32 last_action;  /* +36: last dispatched action code */
} McUiState;
_Static_assert(sizeof(McUiState) == 40u, "McUiState size");

/* UI engine core (ui_engine.c) */
void mc_ui_init(McUiState *ui, u8 role, u8 page_count);
void mc_ui_apply_screen_mode(McUiState *ui, u8 *applied_mode, u8 sm, u32 is_epd, u32 now_ms);
void mc_ui_apply_screen_prefs(McUiState *ui, u16 timeout_s, u8 home_page, u32 now_ms);
void mc_ui_wake(McUiState *ui, u32 now_ms);
void mc_ui_wake_to_home(McUiState *ui, u32 now_ms);
u32  mc_ui_is_screen_lit(const McUiState *ui, u32 now_ms);
u32  mc_ui_btn_busy(const McUiState *ui);
u32  mc_ui_btn_event(void *ui, u32 down, u32 now_ms);
u32  mc_ui_on_button(void *ui, u32 intent, u32 role, u32 now_ms);
u32  mc_ui_handle_intent(void *ui, u32 intent, u32 role, u32 now_ms);
u32  mc_ui_render(void *ui, const NodeState *node, u32 now_ms, u8 *fb);
u32  mc_ui_render_surface(void *ui, const NodeState *node, u32 now_ms, u8 *buf, u32 mode_and_band);

/* Canvas rendering context (32 bytes, matches CV_* in ui_consts.inc) */
typedef struct {
    u8  *buf;
    u16  w;
    u16  h;
    u16  by0;
    u16  by1;
    u8   mode;
    u8   scale;
    u16  stride;
    u16  fg;
    u16  bg;
    u16  acc;
    u16  dim;
    u16  cardbg;
    u16  cardbd;
    u16  xmax;
    u8   font;    /* UI_FONT_5X7 (0) or UI_FONT_8X11 (1) */
    u8   flags;   /* CV_F_RGB565 | CV_F_EPD | CV_F_TRUNC */
} CvCtx;
_Static_assert(sizeof(CvCtx) == 32u, "CvCtx size");

typedef struct {
    u8 font;
    u8 scale;
} UiStyle;

static inline u32 ui_style_cap_h(UiStyle st) {
    u32 sc = st.scale ? (u32)st.scale : 1u;
#if UI_HAS_8X11
    return ((st.font == UI_FONT_8X11) ? 9u : 7u) * sc;
#else
    return 7u * sc;
#endif
}
static inline u32 ui_style_cell_h(UiStyle st) {
    u32 sc = st.scale ? (u32)st.scale : 1u;
#if UI_HAS_8X11
    return ((st.font == UI_FONT_8X11) ? 11u : 7u) * sc;
#else
    return 7u * sc;
#endif
}
static inline u32 ui_style_line_step(UiStyle st) {
    u32 sc = st.scale ? (u32)st.scale : 1u;
#if UI_HAS_8X11
    if (st.font == UI_FONT_8X11) return 13u * sc;
#endif
    return (sc == 1u) ? 10u : ((sc == 2u) ? 18u : (9u * sc));
}
static inline void ui_cv_set_style(CvCtx *ctx, UiStyle st) {
    ctx->font  = st.font;
    ctx->scale = st.scale ? st.scale : 1u;
}
static inline UiStyle ui_cv_get_style(const CvCtx *ctx) {
    UiStyle st = { ctx->font, ctx->scale ? ctx->scale : 1u };
    return st;
}

/* Fonts & Icon Glyphs (defined in ui_resources.c) */
extern const u8 k_ui_glyph_flame_5x7[5];
extern const u8 k_ui_glyph_middot_5x7[5];
extern const u8 k_ui_glyph_ble_5x7[5];
extern const u8 k_ui_glyph_ellipsis_5x7[5];
extern const u8 k_ui_font_ascii_5x7[95 * 5];
extern const u8 k_ui_font_cyr_5x7[33 * 5];
extern const u8 k_ui_font_cyr_lo_5x7[33 * 5];
#if UI_HAS_8X11
extern const u8 k_ui_glyph_flame_8x11[11];
extern const u8 k_ui_glyph_middot_8x11[11];
extern const u8 k_ui_glyph_ellipsis_8x11[11];
extern const u8 k_ui_glyph_emdash_8x11[11];
extern const u8 k_ui_font_ascii_8x11[95 * 11];
extern const u8 k_ui_font_cyr_8x11[33 * 11];
extern const u8 k_ui_font_cyr_lo_8x11[33 * 11];
#endif
extern const char * const k_ui_comp_titles[UI_COMP_PAGES];
extern const char * const k_ui_rptr_titles[UI_RPTR_MAX_PAGES];

/* Read-only Spooler / Catch-Up UI snapshots (decouples ui_engine from spooler.c) */
typedef struct {
    u8  enabled;      /* +0:  1 = active Spooler */
    u8  needs_format; /* +1:  1 = unformatted flash partition warning */
    u8  public_mode;  /* +2:  1 = open (public), 0 = acl */
    u8  timesync_ok;  /* +3:  1 = trusted clock (clock_qual >= 2) */
    u16 dm_cnt;       /* +4:  live DM records */
    u16 grp_cnt;      /* +6:  live GRP records */
    u16 fill_pct;     /* +8:  0..100 flash usage percent */
    u16 ttl_hours;    /* +10: TTL in hours */
    u32 epoch_id;     /* +12: active epoch */
    u32 served_cnt;   /* +16: total served records */
    u16 dm_pct;       /* +20: DM zone fill percent 0..100 */
    u16 grp_pct;      /* +22: GRP zone fill percent 0..100 */
} UiSpoolInfo;
_Static_assert(sizeof(UiSpoolInfo) == 24u, "UiSpoolInfo size");

typedef struct {
    u8  active;         /* +0:  1 = catch-up active (UI_PAGE_CATCHUP) */
    u8  paused_queue;   /* +1:  1 = paused on msgq reserve */
    u8  history_gap;    /* +2:  1 = HISTORY_GAP observed */
    u8  _pad;           /* +3 */
    u16 page_seq;       /* +4:  current/completed page number */
    u16 rx_items;       /* +6:  accepted messages in current session */
    u16 snap_rem;       /* +8:  remaining items reported by server */
    u16 snap_total;     /* +10: total estimate (rx_items + snap_rem) */
    char peer_name[20]; /* +12: peer display name or "#XXXX" */
} UiCatchupInfo;
_Static_assert(sizeof(UiCatchupInfo) == 32u, "UiCatchupInfo size");

/* Weak Spooler UI hooks (implemented in spooler.c; test/preview harnesses may use globals) */
__attribute__((weak)) extern UiSpoolInfo   g_ui_spool_info;
__attribute__((weak)) extern UiCatchupInfo g_ui_catchup_info;
__attribute__((weak)) u32  mc_spool_ui_get_server_info(const NodeState *node, UiSpoolInfo *out);
__attribute__((weak)) u32  mc_spool_ui_get_catchup_info(const NodeState *node, UiCatchupInfo *out);
__attribute__((weak)) void mc_spool_ui_stop_catchup(void);

/* Weak runtime UI globals (provided by app/companion/tests) */
__attribute__((weak)) extern u32 g_ui_msg_count;
#ifndef MC_COMP_H
__attribute__((weak)) extern u8  g_ui_msg_ring[];
#endif
__attribute__((weak)) extern u8  g_last_msg_from[];
__attribute__((weak)) extern u8  g_last_msg_text[];
__attribute__((weak)) extern u32 g_last_msg_ts;
__attribute__((weak)) extern u32 g_ui_ota_state;
__attribute__((weak)) extern u32 g_ui_ota_decision;
__attribute__((weak)) extern u32 g_ui_ota_done;
__attribute__((weak)) extern u32 g_ui_ota_total;
__attribute__((weak)) extern u32 g_ui_ota_err;
__attribute__((weak)) extern u8  g_ui_ota_ver[];
__attribute__((weak)) extern u8  g_ui_ota_src[];
__attribute__((weak)) extern u8  g_ui_ota_chk;
__attribute__((weak)) extern u8  g_ui_adv_feedback;
__attribute__((weak)) extern u32 g_ui_ble_pin;
__attribute__((weak)) extern u32 g_ui_ble_pin_active;
__attribute__((weak)) extern i16 g_ui_noise_dbm;
__attribute__((weak)) extern i16 g_ui_last_rssi;
__attribute__((weak)) extern i32 g_ui_last_snr_x4;
__attribute__((weak)) extern u8  g_ui_gps_sats;
__attribute__((weak)) extern u8  g_ui_gps_valid;
__attribute__((weak)) extern u32 g_ui_air_tx_permille;
__attribute__((weak)) extern u32 g_ui_air_rx_permille;
__attribute__((weak)) extern u32 g_ui_duty_pct;
__attribute__((weak)) extern u8  g_ui_sleep_pct;
__attribute__((weak)) extern u8  g_ts_ctx[];
__attribute__((weak)) extern i32 g_comp_tz_sec;
__attribute__((weak)) extern u8  g_comp_ui_show_clock;
#ifndef MC_COMP_H
__attribute__((weak)) extern u8  g_comp_contacts[];
#endif
__attribute__((weak)) extern u32 g_comp_contact_cnt;

/* Canvas primitives & typography (ui_canvas.c) */
void ui_cv_hline(CvCtx *ctx, i32 x0, i32 x1_excl, i32 y, u32 col);
void ui_cv_pset(CvCtx *ctx, i32 x, i32 y, u32 col);
void ui_cv_fill_rect(CvCtx *ctx, i32 x, i32 y, i32 w, i32 h, u32 col);
void ui_cv_round_fill(CvCtx *ctx, i32 x, i32 y, i32 w, i32 h, u32 col);
void ui_cv_stroke_round(CvCtx *ctx, i32 x, i32 y, i32 w, i32 h, u32 col);
u32  ui_cv_utf8_width(const char *s, u32 scale);
u32  ui_cv_utf8_width_st(const char *s, UiStyle st);
void ui_cv_draw_glyph(CvCtx *ctx, i32 x, i32 y, const u8 *glyph5, u32 col);
i32  ui_cv_text_col(CvCtx *ctx, i32 x, i32 y, const char *s, u32 col);
i32  ui_cv_text_col_trunc(CvCtx *ctx, i32 x, i32 y, const char *s, u32 col);
i32  ui_cv_text_fg(CvCtx *ctx, i32 x, i32 y, const char *s);
void ui_cv_right_col(CvCtx *ctx, i32 x_right, i32 y, const char *s, u32 col);
void ui_cv_center_col(CvCtx *ctx, i32 cx, i32 y, const char *s, u32 col);
void ui_cv_kv_row(CvCtx *ctx, i32 x0, i32 x1, i32 y, const char *lbl, const char *val);
u32  ui_cv_draw_wrapped(CvCtx *ctx, i32 x, i32 y, i32 max_w, u32 line_step, u32 max_lines, const char *text);
u32  ui_cv_draw_wrapped_ex(CvCtx *ctx, i32 x, i32 y, i32 max_w, u32 line_step, u32 max_lines, const char *text, u32 add_ellipsis);
u32  ui_cv_draw_wrapped_page(CvCtx *ctx, i32 x, i32 y, i32 max_w, u32 line_step, u32 max_lines, const char *text, u32 add_ellipsis, const char **out_next);
u32  ui_cv_fits_wrapped(const char *text, i32 max_w, u32 scale, u32 max_lines);
u32  ui_cv_fits_wrapped_st(const char *text, i32 max_w, UiStyle st, u32 max_lines);

/* Widgets (ui_canvas.c) */
void ui_cv_icon_ble(CvCtx *ctx, i32 x, i32 y, u32 big);
void ui_cv_icon_env(CvCtx *ctx, i32 x, i32 y, i32 w, i32 h, u32 filled);
void ui_cv_icon_beacon(CvCtx *ctx, i32 x, i32 y, i32 r, u32 flood);
void ui_cv_sat(CvCtx *ctx, i32 x, i32 y, i32 sz);
void ui_cv_hold_pill(CvCtx *ctx, i32 x, i32 y, i32 h, const char *label);
void ui_cv_progress(CvCtx *ctx, i32 x, i32 y, i32 w, i32 h, u32 done, u32 total);

/* Formatters & State Resolvers (ui_canvas.c) */
char *ui_fmt_chr(char *p, char c);
char *ui_fmt_cstr(char *p, const char *s);
char *ui_fmt_u32(char *p, u32 v);
char *ui_fmt_i32(char *p, i32 v);
char *ui_fmt_hex(char *p, const u8 *src, u32 n);
char *ui_fmt_freq_mhz(char *p, u32 freq_hz);
char *ui_fmt_bw_khz(char *p, u32 bw_hz);
char *ui_fmt_ble_pin6(char *p);
char *ui_fmt_volts(char *p, u32 mv, u32 space);
char *ui_fmt_udeg(char *p, i32 udeg);
char *ui_fmt_uptime(char *p, u32 ms);
char *ui_fmt_msg_ts(char *p, const NodeState *node, u32 msg_ts);
char *ui_fmt_msg_ts_ex(char *p, const NodeState *node, u32 msg_ts, u32 compact);
u32   ui_get_msg(u32 age_idx, const char **out_from, const char **out_text, u32 *out_ts);
void  mc_ui_msg_next(void);
u32   ui_collect_neighbors(const NodeState *node, u8 *out_idx, u32 max_out);
void  ui_fmt_nbr_entry(const NodeState *node, u32 idx, char *buf_l, char *buf_r, u32 wide);
void  ui_fmt_nbr_entry_ex(const NodeState *node, u32 idx, u32 is_comp, u32 with_age, char *buf_l, char *buf_r);
void  ui_fmt_nbr_entry_paper(const NodeState *node, u32 idx, u32 is_comp, char *buf_l, char *buf_r);
char *ui_fmt_nbr_count_ru(char *p, u32 n);
char *ui_fmt_noise(char *p, u32 with_unit);
char *ui_fmt_rssi_lbl(char *p, const NodeState *node, u32 wide);
char *ui_fmt_rx_err_pct(char *p, const NodeState *node);
char *ui_fmt_airtime_val(char *p);
char *ui_fmt_powersave_val(char *p, const NodeState *node);
char *ui_fmt_duty_val(char *p);
u32   ui_gps_info(const NodeState *node, char *status_buf);
#define UI_OTA_ACT_DISABLED     0u
#define UI_OTA_ACT_CHECK        1u
#define UI_OTA_ACT_INSTALL      2u

const char *ui_ota_info(u32 ota_state, u32 *done_out, u32 *total_out, const char **ver_out);
u32   mc_ui_ota_page_action(void);
u32   ui_ota_chk_info(const char **out_top, const char **out_left, const char **out_right);
const char *ui_adv_comp_sub(void);
char *ui_fmt_ota_right(char *p, u32 ota_state, u32 done, u32 total);
const char *ui_resolve_title(const NodeState *node, u32 is_comp, u32 page_idx);
void  ui_fmt_home_clock(char *dst, const NodeState *node);

/* Remote screen state inspection & live framebuffer dump (ui_engine.c / ui_remote.c) */
typedef struct {
    u8  has_st;
    u8  screen_on;
    u8  ui_mode;
    u8  page;
    u8  page_cnt;
    u8  ota_state;
    u8  ota_err;
    u8  ota_chk;
    u8  pin_act;
    u8  is_comp;
    u8  unread;
    u8  _pad;
    u32 ota_done;
    u32 ota_total;
    u32 now_ms;
} UiScreenSnapshot;

void mc_ui_get_snapshot(const NodeState *node, UiScreenSnapshot *out);
u32  mc_ui_remote_render_band(const NodeState *node, u32 mode, u32 band_y0, u32 band_h, u8 *buf);
void mc_ui_remote_ctl_action(const NodeState *node, u32 action, u32 arg);
u32  mc_ui_format_state(const NodeState *node, u8 *out, u32 cap);
u32  mc_ui_cli_screen(const NodeState *node, const u8 *arg, u32 arg_len, u8 *out, u32 cap);
u32  mc_ui_handle_screen_bin(const NodeState *node, const u8 *in, u32 in_len, u8 *out, u32 out_cap);

#endif /* MC_UI_H */
