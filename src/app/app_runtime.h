/* ============================================================================
 * MeshCore Shared Freestanding C — Unified App Runtime & Platform Seam Header
 *
 * Architecture (zero dynamic vtables; direct link-time seams; ZERO #if ARCH_*):
 *   - app_common.c    : ONLY file in src/app/ with MCU/platform #ifs (app_plat_*)
 *   - app_runtime.c   : Shared BSS, radio/UI/serial/BLE/OTA/telemetry/app_main
 *   - app_companion.c : Thin Companion role callbacks (role_*)
 *   - app_repeater.c  : Thin Repeater role callbacks (role_*)
 * ============================================================================ */
#ifndef MC_APP_RUNTIME_H
#define MC_APP_RUNTIME_H

#include "mc_core.h"
#include "mc_board.h"
#include "mc_hal.h"
#include "mc_fault_marker.h"
#include "mc_ota.h"
#include "mc_ui.h"
#include "mc_ble.h"
#include "mc_radio.h"

/* Compile-time role flag (lets compiler dead-strip the opposite role's branches) */
#if defined(ROLE_REPEATER)
#  define APP_IS_REPEATER 1u
#else
#  define APP_IS_REPEATER 0u
#endif

/* ============================================================================
 * Common Application Constants
 * ============================================================================ */
#define UI_SCREEN_TIMEOUT_MS    60000u
#define BATT_POLL_INTERVAL_MS   60000u
#define DEFAULT_FREQ_HZ         869618000u
#define DEFAULT_BW_HZ           62500u
#define DEFAULT_SF              8u
#define DEFAULT_CR              5u

#define APP_LINK_SERIAL         0u
#define APP_LINK_BLE            1u

/* ============================================================================
 * Shared Core/Proto/Net Externs
 * ============================================================================ */
extern u32  mc_dutycycle_allow_x1000(void *d, u32 now_ms, u32 airtime_ms, u32 af_x1000);
extern u32  mc_timesync_get_clock_state(void) __attribute__((weak));
extern void mc_timesync_note_set(NodeState *node, u32 state);
extern u32  mc_timesync_rx_packet(NodeState *node, const Packet *pkt);
extern u32  mc_timesync_poll(const NodeState *node, Packet *out_pkt);
extern u32  mc_fwpull_next_backoff_ms(u32 retry_idx, u32 rtt_ms);
extern void mc_powersave_init(u32 now_ms);
extern void mc_powersave_note_activity(u32 now_ms, u32 grace_ms);
extern void mc_powersave_record(u32 slept_ms, u32 now_ms);

extern u32  g_ui_ota_state;
extern u32  g_ui_ota_prompt_en;
extern u8   g_ui_ota_src[24] __attribute__((weak));
extern i16  g_ui_noise_dbm   __attribute__((weak));
extern i16  g_ui_last_rssi   __attribute__((weak));
extern void hal_sensors_init(NodeState *node) __attribute__((weak));
extern u32  hal_sensors_poll_lpp(u8 *out, u32 cap, u32 cur_len) __attribute__((weak));

#if MC_HAS_WIFI
extern u32  g_wifi_rx_cnt;
extern void mc_wifi_rt_set_node(void *node);
extern i32  mc_wifi_rt_start_sta(const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len);
extern i32  mc_wifi_rt_poll(u32 now_ms);
extern void mc_wifi_rt_wake_now(void) __attribute__((weak));
extern i32  mc_wifi_rt_mqtt_push(const u8 *raw, u32 raw_len, u32 rx_meta) __attribute__((weak));
extern void mc_wifi_rt_set_noise_floor(i32 nf) __attribute__((weak));
extern u32  mc_wifi_rt_fwfetch_progress(u32 *out_done, u32 *out_total) __attribute__((weak));
extern u32  mc_wifi_rt_cli(const u8 *cmd, u32 cmd_len, u32 now_ms, u8 *out, u32 out_cap) __attribute__((weak));
#endif

/* ============================================================================
 * Shared Runtime State (defined in app_runtime.c / app_common.c)
 * ============================================================================ */
extern NodeState     g_node_state;
extern u8            g_ui_gps_valid;
extern u8            g_ui_gps_sats;
extern u32           g_app_ble_active;

extern Packet        g_pkt;
extern Packet        g_ack_pkt;
extern u8            g_radio_buf[264];
extern u8            g_frm_in[264];
extern u8            g_frm_out[264];
extern u32           g_frm_state;
extern u32           g_frm_need;
extern u32           g_frm_pos;
extern u32           g_frm_last_ms;
extern u32           g_line_len;
extern u32           g_last_sec_ms;
extern u32           g_last_batt_ms;
extern u32           g_last_agc_ms;
extern u64           g_unix_ms;
extern u8            g_batt_low_streak;
extern u8            g_low_batt_sleep_req;
extern u32           g_boot_trial;

extern GpsState      g_gps_st;
extern u32           g_gps_rx_bytes;
extern u32           g_gps_nmea_cnt;
extern u8            g_duty_st[24];
#if !APP_IS_REPEATER
extern u8            g_telem_buf[128];
extern u8            g_app_line_buf[128];
#  define APP_LINE_BUF_CAP 126u
#else
extern u8            g_telem_buf[512];
extern u8            g_app_line_buf[192];
#  define APP_LINE_BUF_CAP 190u
#endif

#if APP_IS_REPEATER
extern u8            g_rptr_telem_lpp[128];
extern u32           g_rptr_telem_lpp_len;
#endif

#if MC_HAS_DISPLAY
extern McUiState     g_ui_st;
extern u8            g_ui_fb[1024];
#endif
#if MC_HAS_SW_BLE
extern BleHost       g_ble_host;
#endif
#if MC_HAS_WIFI
extern u32           g_wifi_auto;
#endif

extern OtaSession    g_ota_sess;
extern FwState       g_fw_st;

/* ============================================================================
 * Platform Environment Descriptor & Seam (defined ONLY in src/app/app_common.c)
 * Direct const struct avoids 1-line getter call overhead on constrained MCUs
 * while keeping ZERO #if ARCH_* / #if TARGET_BOARD_* outside app_common.c.
 * ============================================================================ */
typedef struct {
    const FlashOps        *flash_ops;
    const OtaTargetVtable *ota_vt;
    void                  *ota_ctx;
    u8                    *scratch_4k;
    u32                   *sim_ptr;
    u32                   *ota_pend_ptr;
    u32                   *ble_redraw_ptr;
    u32                   *comp_base_ptr;
    u32                   *comp_size_ptr;
    u32                    ui_prefs_a;
    u32                    ui_prefs_b;
    u32                    ble_bonds_a;
    u32                    ble_bonds_b;
    u8                     ble_blocks_flash;
    u8                     ble_poll_before_wifi;
    u8                     comp_1hz_ui_poll;
    u8                     gps_direct_nmea_rtc;
    u8                     radio_init_tries;
    u8                     comp_ui_adv_flood;
    u16                    _pad;
} AppPlatEnv;

extern const AppPlatEnv g_app_plat;

static inline const FlashOps        *app_plat_flash_ops(void)  { return g_app_plat.flash_ops; }
static inline const OtaTargetVtable *app_plat_ota_vt(void)     { return g_app_plat.ota_vt; }
static inline void                  *app_plat_ota_ctx(void)    { return g_app_plat.ota_ctx; }
static inline u8                    *app_plat_scratch_4k(void) { return g_app_plat.scratch_4k; }
static inline u32                    app_plat_is_sim(void)     { return (*g_app_plat.sim_ptr != 0u); }
static inline u32                    app_plat_ota_pending(void){ return (*g_app_plat.ota_pend_ptr != 0u); }
static inline u32                    app_plat_can_bg_flash(void) {
    if (*g_app_plat.sim_ptr != 0u) return 0u;
#if MC_HAS_WIFI
    if (g_app_plat.ble_blocks_flash && hal_ble_is_connected() != 0u) return 0u;
#endif
    return 1u;
}
static inline u32 app_plat_ble_ui_redraw(void) {
#if !MC_HAS_WIFI
    if (g_app_plat.ble_redraw_ptr && *g_app_plat.ble_redraw_ptr != 0u) {
        *g_app_plat.ble_redraw_ptr = 0u;
        return 1u;
    }
#endif
    return 0u;
}
static inline u32 app_plat_ble_pin_default(u32 pin) {
    /* ESP32 boards with a screen show a fresh PIN per pairing, as SoftDevice boards do. */
    if (pin == 0u && MC_HAS_WIFI && (g_board_desc.hw_caps & HW_CAP_SCREEN)) return BLE_PIN_RANDOM;
    if (pin == 0u && (MC_HAS_WIFI || (g_board_desc.hw_caps & HW_CAP_DEFAULT_PIN_123456))) return 123456u;
    return pin;
}
/* 32 random bytes for a new node identity; slower than hal_rng_fill, see app_runtime.c */
void app_rt_identity_seed(u8 seed32[32]);
static inline u32 app_plat_comp_store_base(void) {
    return g_app_plat.comp_base_ptr ? *g_app_plat.comp_base_ptr : g_board_desc.comp_store_base;
}
static inline u32 app_plat_comp_store_size(void) {
    return g_app_plat.comp_size_ptr ? *g_app_plat.comp_size_ptr : g_board_desc.comp_store_size;
}
static inline u32 app_plat_ui_prefs_addrs(u32 *out_a, u32 *out_b) {
    if (*g_app_plat.sim_ptr != 0u) return 0u;
#if !MC_HAS_WIFI
    *out_a = g_app_plat.ui_prefs_a;
    *out_b = g_app_plat.ui_prefs_b;
    return 1u;
#else
    u32 cb = app_plat_comp_store_base(), cs = app_plat_comp_store_size();
    if (cb == 0u || cs < 0xE000u) return 0u;
    *out_a = cb + 0xC000u;
    *out_b = cb + 0xD000u;
    return 1u;
#endif
}
static inline u32 app_plat_ble_bonds_addrs(u32 *out_a, u32 *out_b) {
    if (*g_app_plat.sim_ptr != 0u) return 0u;
#if !MC_HAS_WIFI
    *out_a = g_app_plat.ble_bonds_a;
    *out_b = g_app_plat.ble_bonds_b;
    return 1u;
#else
    u32 cb = app_plat_comp_store_base(), cs = app_plat_comp_store_size();
    if (cb == 0u || cs < 0xA000u) return 0u;
    *out_a = cb + 0x8000u;
    *out_b = cb + 0x9000u;
    return 1u;
#endif
}

u32                    app_plat_rptr_store_base(void);
u32                    app_plat_trial_boot(u8 *log_buf, u32 log_cap);
void                   app_plat_ota_confirm(u32 trial_boot, u32 radio_ok);
u32                    app_plat_ota_apply_now(void);
u32                    app_plat_migrate_upstream_key(u8 *pub32, u8 *prv64);
#if defined(ARCH_ARM)
u32 app_promicro_wipe_verified(const FlashOps *fl);
#endif
u32                    app_plat_comp_load_mcrs(NodeState *node);
u32                    app_plat_comp_init_native_id_addr(u32 *out_base, u32 *out_size);
void                   app_plat_comp_legacy_id_fallback(NodeState *node);
u32                    app_plat_comp_default_store_geom(u32 *out_base, u32 *out_size);
u32                    app_plat_comp_factory_wipe_extra(const FlashOps *fl);
void                   app_plat_rptr_device_info(u8 *dst82);
u32                    app_plat_boot_outcome(u32 trial_boot);
void                   app_plat_idle_sleep(u32 now_ms, u32 ps_on, u32 busy, u32 active_net,
                                           u32 ble_active, u32 arm_ms, u32 arm_alert_hold);
void                   app_plat_low_batt_sleep(u32 sleep_s);
void                   app_plat_poweroff_hw(void);
void                   app_plat_reboot_hw(void);
i32                    app_poll_button(McUiState *ui, u32 now_ms);

/* Platform-family hooks (ESP32/ESP32-S3/ESP32-C6 & Wi-Fi-enabled unit suites vs nRF52840) */
#if MC_HAS_WIFI || !defined(ARCH_ARM)
void app_plat_ota_deferred_confirm(u32 now_ms, u32 trial_boot);
void app_plat_ota_prime_running_info(void);
void app_plat_ota_request_ready_reboot(void);
void app_plat_fwstore_mount(void);
u32  app_plat_boot_low_batt_check(u16 batt_mv);
void app_plat_ble_pre_start(void);
void app_plat_ble_stop_quiesce(u32 polls, u32 delay_ms);
u32  app_plat_ble_quiesce_for_save(u32 for_reboot, u32 any_dirty, u32 *out_stopped);
void app_plat_ble_stop_if_connected_for_id(u32 id_dirty);
u32  app_plat_ble_link_ready(void);
u32  app_plat_ble_epoch_changed(void);
u32  app_plat_ble_tx_ready(void);
void app_plat_ble_watch(u32 now_ms, u32 enabled, u32 defer,
                        const u8 *name, u32 pin, u32 is_ota,
                        u8 *bonds_buf, u32 bonds_cap,
                        u8 *last_name, u32 last_name_cap, u32 *last_pin);
u32  app_plat_serial_dollar_cmd(const u8 *line, u32 len);
u32  app_plat_radio_rx_gate(u32 now_ms);
static inline u32  app_plat_radio_init_tries(void) { return g_app_plat.radio_init_tries; }
static inline u32  app_plat_ble_poll_before_wifi(void) { return g_app_plat.ble_poll_before_wifi; }
static inline u32  app_plat_comp_adv_flags_on_ui(void) {
    return g_app_plat.comp_ui_adv_flood ? (NODE_FLAG_ADVERT | NODE_FLAG_ADVERT_FLOOD) : NODE_FLAG_ADVERT;
}
static inline u32  app_plat_comp_needs_1hz_ui_poll(void) { return g_app_plat.comp_1hz_ui_poll; }
static inline u32  app_plat_gps_uses_direct_nmea_rtc(void) { return g_app_plat.gps_direct_nmea_rtc; }
static inline u32  app_plat_default_rtc_sec(void) { return 1735689600u; }
static inline void app_plat_early_serial_init(void) {}
static inline void app_plat_display_init(void) {}
static inline u32  app_plat_promicro_guarded_boot(NodeState *n, u32 *l) { (void)n; (void)l; return 0u; }
static inline void app_plat_comp_lnt_take_back(NodeState *n) { (void)n; }
static inline void app_plat_erase_legacy_rptr(u32 b) { (void)b; }
static inline u32  app_plat_rptr_legacy_id_read(NodeState *n) { (void)n; return 0u; }
#else /* !MC_HAS_WIFI (nRF52840 / SoftDevice targets) */
void app_plat_ota_request_ready_reboot(void);
u32  app_plat_promicro_guarded_boot(NodeState *node, u32 *out_loaded);
void app_plat_comp_lnt_take_back(NodeState *node);
void app_plat_erase_legacy_rptr(u32 mcrs_base);
u32  app_plat_rptr_legacy_id_read(NodeState *node);
static inline void app_plat_ota_deferred_confirm(u32 t, u32 b) { (void)t; (void)b; }
static inline void app_plat_ota_prime_running_info(void) {}
static inline void app_plat_fwstore_mount(void) {}
static inline u32  app_plat_boot_low_batt_check(u16 mv) { (void)mv; return 0u; }
static inline u32  app_plat_radio_init_tries(void) { return 1u; }
static inline void app_plat_ble_pre_start(void) {}
static inline void app_plat_ble_stop_quiesce(u32 p, u32 d) { (void)p; (void)d; }
static inline u32  app_plat_ble_quiesce_for_save(u32 r, u32 d, u32 *s) { (void)r; (void)d; if (s) *s = 0u; return 1u; }
static inline void app_plat_ble_stop_if_connected_for_id(u32 d) { (void)d; }
static inline u32  app_plat_ble_link_ready(void) { return 1u; }
static inline u32  app_plat_ble_poll_before_wifi(void) { return 0u; }
static inline u32  app_plat_ble_epoch_changed(void) { return 0u; }
static inline u32  app_plat_ble_tx_ready(void) { return 1u; }
static inline void app_plat_ble_watch(u32 t, u32 e, u32 d, const u8 *nm, u32 p, u32 o,
                                      u8 *bb, u32 bc, u8 *ln, u32 lc, u32 *lp) {
    (void)t;(void)e;(void)d;(void)nm;(void)p;(void)o;(void)bb;(void)bc;(void)ln;(void)lc;(void)lp;
}
static inline u32  app_plat_serial_dollar_cmd(const u8 *l, u32 n) { (void)l; (void)n; return 0u; }
static inline u32  app_plat_radio_rx_gate(u32 t) { (void)t; return 1u; }
static inline u32  app_plat_comp_adv_flags_on_ui(void) { return NODE_FLAG_ADVERT; }
static inline u32  app_plat_comp_needs_1hz_ui_poll(void) { return 0u; }
static inline u32  app_plat_gps_uses_direct_nmea_rtc(void) { return 0u; }
static inline u32  app_plat_default_rtc_sec(void) { return 1700000000u; }
static inline void app_plat_early_serial_init(void) { hal_serial_init(); }
static inline void app_plat_display_init(void) { hal_display_init(); }
#endif

#if MC_HAS_SW_BLE
void app_plat_sw_ble_init(const NodeState *node);
u32  app_plat_ble_tunnel_dispatch(u8 op, const u8 *body, u32 plen, u32 now_ms,
                                  u8 *out, u32 *out_len, u32 ble_allowed);
#else
static inline void app_plat_sw_ble_init(const NodeState *n) { (void)n; }
static inline u32  app_plat_ble_tunnel_dispatch(u8 op, const u8 *b, u32 p, u32 t, u8 *o, u32 *ol, u32 a) {
    (void)op;(void)b;(void)p;(void)t;(void)o;(void)ol;(void)a; return 0u;
}
#endif

#if MC_HAS_DISPLAY
static inline void app_plat_display_blit(const u8 *fb) { hal_display_blit_1bit(fb); }
static inline void app_plat_display_off(void)          { hal_display_off(); }
#else
static inline void app_plat_display_blit(const u8 *fb) { (void)fb; }
static inline void app_plat_display_off(void)          {}
#endif

/* ============================================================================
 * Shared Runtime Helpers (inline fast paths + app_runtime.c)
 * ============================================================================ */
static inline u64 app_rt_sec_to_ms64(u32 sec) {
    /* 1000 = 1024 - 16 - 8; explicit 32-bit hi/lo split avoids Xtensa muluh */
    u32 lo = sec << 10;
    u32 hi = sec >> 22;
    u32 a  = sec << 4;
    u32 b  = sec << 3;
    u32 sub = a + b;
    u32 sub_hi = (sec >> 28) + (sec >> 29) + ((sub < a) ? 1u : 0u);
    if (lo < sub) hi--;
    lo -= sub;
    hi -= sub_hi;
    return ((u64)hi << 32) | (u64)lo;
}

static inline u32  app_rt_radio_is_rx(u32 now_ms) { return mc_radio_is_receiving(now_ms); }
static inline i32  app_rt_radio_rssi(void)        { return mc_radio_get_rssi_inst(); }
static inline u32  app_rt_radio_cad(void)         { return mc_radio_cad(); }
static inline void app_rt_radio_agc_reset(void)   { mc_radio_agc_reset(); }
static inline void app_rt_radio_set_rx(void)      { (void)mc_radio_set_rx(); }
static inline u32  app_rt_radio_tx(const u8 *buf, u32 len) { return mc_radio_tx(buf, len); }
static inline u32  app_rt_radio_tx_cr(const u8 *buf, u32 len, u8 cr) { return mc_radio_tx_cr(buf, len, cr); }

void app_rt_strlcpy(u8 *dst, const char *src, u32 cap);
u32  app_rt_cstrlen(const char *s);
u32  app_rt_has_pfx(const u8 *s, u32 len, const char *pfx);
u32  app_rt_eq_str(const u8 *s, u32 len, const char *lit);
void app_rt_serial_puts(const char *s);
void app_rt_serial_log_cb(const u8 *buf, u32 len);
static inline void app_rt_set_ota_src(const char *s) {
    u8 *dst = (u8 *)mc_weak_ptr(g_ui_ota_src);
    if (dst) app_rt_strlcpy(dst, s, 16u);
}
void app_rt_led_set(u32 on);
void app_rt_refresh_ui(u32 now_ms);
void app_rt_sample_telemetry(u32 sample_temp, u32 poll_sensors);
void app_rt_gps_1hz_tick(u32 now_ms);
void app_rt_handle_nmea(const u8 *line, u32 len, u32 now_ms, u32 set_clk_flag);
u32  app_rt_ota_dispatch(u8 op, const u8 *in, u32 in_len, u8 *out, u32 out_cap,
                         const char *src, u32 now_ms);

/* ============================================================================
 * Direct Link-Time Role Callbacks (implemented by app_companion.c OR app_repeater.c)
 * ============================================================================ */
void role_init_defaults(NodeState *n);
u32  role_load_storage(NodeState *n, const FlashOps *fl, u8 *scratch_4k);
void role_on_boot_ready(NodeState *n, u32 now_ms, u32 trial_boot, u32 radio_ok);
u8   role_get_screen_mode(u8 *out_dirty);
void role_on_ui_render_pre(u32 now_ms);
void role_on_ui_action(u32 action, u32 now_ms);
void role_on_bin_frame(const u8 *body, u32 plen, u32 link, u32 now_ms);
void role_on_cli_line(const u8 *line, u32 len, u32 now_ms);
u32  role_poll_ble(u32 now_ms);
void role_on_ble_disconnect(void);
void role_apply_ble_req(u32 now_ms);
void role_ble_watch(u32 now_ms);
void role_on_radio_rx(const u8 *raw, u32 raw_len, i8 snr, u8 rssi, u32 now_ms);
void role_tick_1hz(u32 now_ms);
void role_tick_loop(u32 now_ms, u32 *active_net);
void role_poll_save(u32 now_ms, u32 force);
u32  role_force_save(u32 for_reboot);
u32  role_factory_reset(void);
#if !APP_IS_REPEATER
void comp_apply_pending_ota(void);
#endif
void role_on_ota_post(u8 op, u32 now_ms);
void role_stop_ble(void);
void role_on_before_poweroff(u32 now_ms);
void role_on_before_reboot(void);
#if APP_IS_REPEATER
u32 role_limit_idle_ms(u32 duration);
#else
static inline u32 role_limit_idle_ms(u32 duration) { return duration; }
#endif
u32  role_is_busy(u32 now_ms, u32 *out_arm_ms, u32 *out_arm_alert_hold);
u32  role_led_allowed(void);
void role_on_serial_byte(u32 now_ms);

#endif /* MC_APP_RUNTIME_H */
