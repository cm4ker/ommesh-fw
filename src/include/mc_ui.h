/* ============================================================================
 * MeshCore Shared Freestanding C — Multi-Surface Russian UI Internal Header
 * ============================================================================ */
#ifndef MC_UI_H
#define MC_UI_H

#include "mc_types.h"
#include "mc_core.h"

/* UI constants not in mc_consts.h */
#define UI_DEFAULT_TIMEOUT_MS   60000u

#define UI_INTENT_NONE          0u
#define UI_INTENT_NEXT          1u
#define UI_INTENT_BACK          2u
#define UI_INTENT_ACT           3u

#define UI_MODE_AUTO            0u
#define UI_MODE_MANUAL          1u
#define UI_MODE_OFF             2u

/* Canvas rendering context */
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
    u16  _pad;
} CvCtx;

/* Fonts & Icon Glyphs (defined in ui_resources.c) */
extern const u8 k_ui_glyph_flame_5x7[5];
extern const u8 k_ui_glyph_middot_5x7[5];
extern const u8 k_ui_glyph_ble_5x7[5];
extern const u8 k_ui_glyph_ellipsis_5x7[5];
extern const u8 k_ui_font_ascii_5x7[95 * 5];
extern const u8 k_ui_font_cyr_5x7[33 * 5];
extern const u8 k_ui_font_cyr_lo_5x7[33 * 5];
extern const char * const k_ui_comp_titles[UI_COMP_PAGES];
extern const char * const k_ui_rptr_titles[UI_RPTR_PAGES];

/* Weak runtime UI globals (provided by app/companion/tests) */
__attribute__((weak)) extern u32 g_ui_msg_count;
__attribute__((weak)) extern u8  g_ui_msg_ring[];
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
__attribute__((weak)) extern u8  g_comp_contacts[];
__attribute__((weak)) extern u32 g_comp_contact_cnt;

/* Canvas primitives & typography (ui_canvas.c) */
void ui_cv_hline(CvCtx *ctx, i32 x0, i32 x1_excl, i32 y, u32 col);
void ui_cv_pset(CvCtx *ctx, i32 x, i32 y, u32 col);
void ui_cv_fill_rect(CvCtx *ctx, i32 x, i32 y, i32 w, i32 h, u32 col);
void ui_cv_round_fill(CvCtx *ctx, i32 x, i32 y, i32 w, i32 h, u32 col);
void ui_cv_stroke_round(CvCtx *ctx, i32 x, i32 y, i32 w, i32 h, u32 col);
u32  ui_cv_utf8_width(const char *s, u32 scale);
void ui_cv_draw_glyph(CvCtx *ctx, i32 x, i32 y, const u8 *glyph5, u32 col);
i32  ui_cv_text_col(CvCtx *ctx, i32 x, i32 y, const char *s, u32 col);
i32  ui_cv_text_fg(CvCtx *ctx, i32 x, i32 y, const char *s);
void ui_cv_right_col(CvCtx *ctx, i32 x_right, i32 y, const char *s, u32 col);
void ui_cv_center_col(CvCtx *ctx, i32 cx, i32 y, const char *s, u32 col);
void ui_cv_kv_row(CvCtx *ctx, i32 x0, i32 x1, i32 y, const char *lbl, const char *val);
u32  ui_cv_draw_wrapped(CvCtx *ctx, i32 x, i32 y, i32 max_w, u32 line_step, u32 max_lines, const char *text);
u32  ui_cv_draw_wrapped_ex(CvCtx *ctx, i32 x, i32 y, i32 max_w, u32 line_step, u32 max_lines, const char *text, u32 add_ellipsis);
u32  ui_cv_draw_wrapped_page(CvCtx *ctx, i32 x, i32 y, i32 max_w, u32 line_step, u32 max_lines, const char *text, u32 add_ellipsis, const char **out_next);
u32  ui_cv_fits_wrapped(const char *text, i32 max_w, u32 scale, u32 max_lines);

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
void  ui_fmt_nbr_entry(const NodeState *node, u32 idx, char *buf_l, char *buf_r, u32 wide);
char *ui_fmt_noise(char *p, u32 with_unit);
char *ui_fmt_rssi_lbl(char *p, const NodeState *node, u32 wide);
char *ui_fmt_airtime_val(char *p);
char *ui_fmt_powersave_val(char *p, const NodeState *node);
char *ui_fmt_duty_val(char *p);
u32   ui_gps_info(const NodeState *node, char *status_buf);
const char *ui_ota_info(u32 ota_state, u32 *done_out, u32 *total_out, const char **ver_out);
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
