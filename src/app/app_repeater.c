/* ============================================================================
 * MeshCore Shared Freestanding C — Repeater Application (`app_main`)
 * Replaces arch/{arm,rv32,xtensa}/app/app_repeater.S across all 10 boards:
 *   - ARM Cortex-M4 (nRF52840): ProMicro, T-Echo, T114
 *   - RV32IMAC (ESP32-C6):      XIAO ESP32-C6 (LR2021 + Wi-Fi/MQTT + BLE)
 *   - Xtensa LX7 (ESP32-S3):    Heltec V4/V3/Paper, LilyGo T3-S3 (SX1262 + Wi-Fi/MQTT + BLE)
 * ============================================================================ */
#include "mc_core.h"
#include "mc_fault_marker.h"
#include "mc_ota.h"
#include "mc_ble.h"
#include "mc_radio.h"

/* ============================================================================
 * Constants & Cross-Module Declarations
 * ============================================================================ */
#define ADVERT_INTERVAL_MS      300000u
#define BATT_POLL_INTERVAL_MS   60000u
#define UI_SCREEN_TIMEOUT_MS    60000u
#define DEFAULT_FREQ_HZ         869618000u
#define DEFAULT_BW_HZ           62500u
#define DEFAULT_SF              8u
#define DEFAULT_CR              5u

extern u32  g_rptr_af          __attribute__((weak));
extern u32  g_rptr_af_set      __attribute__((weak));
extern Packet g_rptr_ts_tx_pkt __attribute__((weak));
extern u32  g_rptr_ts_tx_ready __attribute__((weak));
extern u8   g_rptr_screen_mode;
extern u8   g_rptr_screen_dirty;
extern u8   g_rptr_hash_dirty;

extern u32  g_ui_ota_state;
extern u32  g_ui_ota_prompt_en;
extern u8   g_ui_ota_src[24]   __attribute__((weak));

extern u32  mc_repeater_cli(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap);
extern u32  mc_repeater_rx_admin_pkt(NodeState *node, const Packet *pkt, Packet *out_reply, Packet *out_ack);
extern u32  mc_mcrs_handle_cmd(NodeState *node, const u8 *in, u32 in_len, u8 *out, u32 out_cap);
extern void mc_mcrs_queue_reset(void);
extern u32  mc_dutycycle_allow(void *d, u32 now_ms, u32 airtime_ms, u32 factor);
extern u32  mc_pass_throttle_check(const NodeState *node, u32 now_ms, u32 is_fail);
extern u32  mc_storage_save_pair_safe(const void *ops, u32 a0, u32 a1, const u8 *data, u32 len);
extern i32  mc_storage_load_pair_safe(const void *ops, u32 a0, u32 a1, u8 *out, u32 cap);
extern u32  mc_lfs_read_upstream_key(const u8 *flash, u32 flash_len, u8 *out_pub32, u8 *out_prv64);
extern u32  mc_gps_parse_nmea(void *g, const u8 *line, u32 len, u32 now_ms);
extern u32  mc_gps_get_fresh_utc(const void *g, u32 now_ms);
extern u32  mc_gps_utc_guard(u32 utc, u32 rtc_now, u32 clock_state);
extern u32  mc_timesync_rx_packet(NodeState *node, const Packet *pkt);
extern u32  mc_timesync_poll(const NodeState *node, Packet *out_pkt);
extern u32  mc_timesync_get_clock_state(void);
extern u32  mc_timeserve_poll(const NodeState *node, Packet *out_pkt) __attribute__((weak));
extern u32  mc_fwstate_boot_trial(void *st);
extern void mc_fwstate_confirm(void *st);
extern u32  mc_fwpull_next_backoff_ms(u32 retry_idx, u32 rtt_ms);
extern void mc_powersave_init(u32 now_ms);
extern void mc_powersave_note_activity(u32 now_ms, u32 grace_ms);
extern void mc_powersave_record(u32 slept_ms, u32 now_ms);
extern u32  mc_repeater_flush_dirty_force(NodeState *node, PowerSaveState *ps,
                                          const FlashOps *fl, u32 data_base, u8 *scratch_4k,
                                          u32 now_ms, McPersistRetry *retry,
                                          void (*log_write)(const u8 *buf, u32 len));

/* Common HAL */
extern u32  hal_millis(void);
extern void hal_delay_ms(u32 ms);
extern void hal_rng_fill(u8 *dst, u32 len);
extern u32  hal_read_batt_mv(void);
extern i32  hal_read_temp_dC(void);
extern void hal_serial_write(const u8 *buf, u32 len);
extern i32  hal_serial_read_byte(void);
extern void hal_reboot(void);
extern void hal_power_off(void) __attribute__((weak));
extern u32  hal_deep_sleep_sec(u32 secs) __attribute__((weak));
extern u32  hal_woke_from_low_batt(void) __attribute__((weak));
extern void hal_sensors_init(NodeState *node) __attribute__((weak));
extern i32  sx1262_get_rssi_inst(void) __attribute__((weak));
extern i32  lr2021_get_rssi_inst(void) __attribute__((weak));
extern i16  g_ui_last_rssi __attribute__((weak));
extern u32  hal_sensors_poll_lpp(u8 *out, u32 cap, u32 cur_len) __attribute__((weak));

#if defined(ARCH_ARM)
#define BCFG_BOARD_ID           0u
#define BCFG_RADIO_FLAGS        1u
#define BCFG_TX_POWER           2u
#define BCFG_DISP_TYPE          3u
#define BCFG_BTN_PIN            20u
#define BCFG_FLASH_ADDR         48u
#define LFS_UPSTREAM_ADDR       0x000ED000u
#define LFS_UPSTREAM_SIZE       0x00007000u

extern const u8 board_config[];
extern u32  g_nrf_sim_flash_ptr;
extern u8   g_ota_sess[4096];
extern u8   g_plan_buf[4160];
extern u8   g_fw_st[16];
extern u32  g_ota_apply_len;
extern u8   g_app_flash_ops[24];
extern const OtaTargetVtable g_app_ota_vt;

extern void hal_wdt_feed(void);
extern void hal_wdt_arm_20s(void);
extern void hal_usbd_poll(void);
extern void hal_serial_init(void);
extern void hal_led_set(u32 on);
extern void hal_display_init(void);
extern void hal_display_status(const u8 *s, u32 len);
extern void hal_display_blit_1bit(const u8 *fb);
extern void hal_display_off(void);
extern void hal_sleep_wfe(void);
extern u32  hal_sleep_wfe_ms(u32 max_ms);
extern void hal_btn_wake_arm(u32 enable);
extern u32  sd_usbregstatus_get(void);
extern u32  sd_ble_start(const u8 *name, u32 pin, const u8 *bonds, u32 bonds_len, u32 is_ota);
extern void sd_ble_stop(void);
extern void sd_ble_poll(u32 now_ms);
extern u32  sd_ble_send_frame(const u8 *buf, u32 len);
extern u32  sd_ble_recv_frame(u8 *dst, u32 cap);
extern u32  sd_ble_is_connected(void);
extern u32  _app_fl_read(void *ctx, u32 addr, u8 *dst, u32 len);
extern u32  _app_fl_erase(void *ctx, u32 addr, u32 len);
extern void _app_apply_ota_if_ready(void);
extern u32  app_techo_rollback(void);
extern i32  app_poll_button(const void *board_cfg, void *ui_btn, void *ui_st, u32 now_ms);

extern void mc_crash_record(void *rec, u32 code, u32 pc, u32 lr, u32 p0, u32 p1, u32 p2);
extern u32  mc_crash_format(const void *rec, u8 *out, u32 cap);
extern u32  mc_log_append_safe(const void *fl, void *st, const u8 *data, u32 len);
extern i32  mc_log_read_latest(const void *fl, u8 *out, u32 cap);
extern u32  mc_noise_floor_update(void *nf, i16 rssi_dbm);
extern u32  mc_room_add_sub(void *r, const u8 *pub32, u8 perm);
extern u32  mc_room_handle_post(void *r, const u8 *author32, u32 ts, const u8 *text, u32 text_len);
extern u32  mc_room_ack_push(void *r, u32 ack);
extern u32  mc_room_cli(void *r, u32 now_sec, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap);
extern i32  mc_bridge_wrap(SeenTable *seen, const u8 *sec, u32 slen, const Packet *pkt, u8 *out250);
extern u32  mc_bridge_unwrap(SeenTable *seen, const u8 *sec, u32 slen, const u8 *frame, u32 flen, Packet *out_pkt);
extern u32  mc_jwt_build_ed25519(const u8 *prv64, const u8 *pub32, const u8 *aud, u32 iat_sec, u8 *out, u32 cap);
extern u32  mc_mqtt_encode_publish(const u8 *topic, const u8 *pay, u32 plen, u32 flags_id, u8 *out, u32 cap);
extern u32  mc_lpp_add_volt(u8 *b, u32 cap, u32 pos, u8 ch, i32 mv);
extern u32  mc_lpp_add_temp(u8 *b, u32 cap, u32 pos, u8 ch, i32 t10);
extern u32  mc_ui_handle_intent(void *ui, u32 intent, u32 role, u32 now_ms);
extern u32  mc_ui_render(void *ui, const NodeState *node, u32 now_ms, u8 *fb);

#elif defined(ARCH_RV32)
#define NVM_ARENA_SIZE          16384u
#define OTA_SLOT_SIZE           16384u
#define INPLACE_PLAN_CAP        8192u

extern u32  g_esp_sim_flash_ptr;
extern u32  g_esp_run_base;
extern u32  g_esp_run_size;
extern u32  g_esp_mc_base;
extern u32  g_esp_ota_reboot_req;
extern const FlashOps        g_esp_flash_ops;
extern const OtaTargetVtable g_esp_ota_vt;
extern const FlashOps        g_app_flash_ops;
extern u8   g_app_nvm_flash[NVM_ARENA_SIZE];
extern u8   g_app_ota_slot[OTA_SLOT_SIZE];
extern u32  g_c6_ble_up  __attribute__((weak));
extern u32  g_c6_wifi_up __attribute__((weak));

extern void hal_led_set(u32 on);
extern void hal_esp_ota_init(void);
extern u32  hal_esp_ota_boot_trial(void);
extern void hal_esp_ota_confirm(void);
extern void hal_ble_start(const u8 *name, u32 pin, const u8 *bonds, u32 bonds_len, u32 is_ota);
extern void hal_ble_stop(void);
extern void hal_wifi_rf_sleep(void) __attribute__((weak));
extern u32  hal_radio_irq(void) __attribute__((weak));
extern void hal_ble_poll(u32 now_ms);
extern u32  hal_ble_send_frame(const u8 *buf, u32 len);
extern u32  hal_ble_recv_frame(u8 *dst, u32 cap);
extern u32  hal_ble_is_connected(void);
extern void hal_ble_diag(u32 *out4);
extern u32  hal_usb_host_active(void);
extern void hal_cpu_set_xtal20(void);
extern void hal_cpu_set_pll160(void);
extern u32  hal_idle_sleep_ms(u32 max_ms);
extern u32  app_poll_button(void *ui_state, u32 now_ms);

extern void mc_wifi_rt_set_node(void *node);
extern i32  mc_wifi_rt_start_sta(const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len);
extern i32  mc_wifi_rt_poll(u32 now_ms);
extern i32  mc_wifi_rt_mqtt_push(const u8 *raw, u32 raw_len, u32 rx_meta);
extern void mc_wifi_rt_set_noise_floor(i32 nf);
extern u32  mc_wifi_rt_cli(const u8 *cmd, u32 cmd_len, u32 now_ms, u8 *out, u32 out_cap);

extern void mc_crash_record(void *log, u32 code, u32 pc, u32 lr, u32 detail);
extern u32  mc_crash_format(const void *log, u8 *out, u32 cap);
extern u32  mc_log_append_safe(void *st, const void *ops, const u8 *data, u32 len);
extern i32  mc_noise_floor_update(void *nf, i32 rssi_sample);
extern void mc_room_init(void *r, const u8 *seed32);
extern u32  mc_room_handle_post(void *r, const u8 *author32, u32 ts, const u8 *text, u32 text_len);
extern u32  mc_room_push_next(void *r, u32 sub_idx, u8 *out, u32 out_cap);
extern u32  mc_room_ack(void *r, u32 ack);
extern u32  mc_room_cli(void *r, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap);
extern void mc_bridge_init(void *b, const u8 *sec, u32 slen);
extern i32  mc_bridge_wrap(void *b, const Packet *pkt, u8 *out, u32 cap);
extern u32  mc_bridge_unwrap(void *b, const u8 *frame, u32 flen, Packet *out_pkt);
extern u32  mc_mqtt_encode_connect(const u8 *cid, u32 clen, const u8 *u, u32 ul, const u8 *p, u32 pl, u32 ka, u8 *out, u32 cap);
extern u32  mc_mqtt_encode_publish(const u8 *topic, u32 tlen, const u8 *pay, u32 plen, u32 flags_id, u8 *out, u32 cap);
extern u32  mc_jwt_build_ed25519(const u8 *prv64, const u8 *pub32, const u8 *aud, u32 aud_len, u32 iat_sec, u8 *out, u32 cap);
extern u32  mc_ws_frame_encode(u8 opcode, const u8 *pay, u32 plen, const u8 *mask4, u8 *out, u32 cap);
extern u32  mc_lpp_add_volt(u8 *b, u32 cap, u8 ch, i32 cv);
extern u32  mc_lpp_add_temp(u8 *b, u32 cap, u8 ch, i32 t10);
extern u32  mc_ui_render(void *ui, const NodeState *node, u8 *fb);

#else /* ARCH_XTENSA (ESP32-S3) */
#define BCFG_OFF_BOARD_ID       0u
#define BCFG_OFF_DISPLAY_TYPE   2u
#define BCFG_OFF_RADIO_FLAGS    3u
#define BCFG_OFF_TX_DBM         4u
#define BCFG_OFF_LED            17u
#define BCFG_OFF_BTN            18u
#define BCFG_OFF_NAME_PTR       28u
#define NVM_STAGE_SIZE          8192u

extern const u8 g_board_cfg[];
extern u32  g_esp_sim_flash_ptr;
extern u32  g_esp_run_base;
extern u32  g_esp_run_size;
extern u32  g_esp_mc_base;
extern u32  g_esp_ota_reboot_req;
extern const FlashOps        g_esp_flash_ops;
extern const OtaTargetVtable g_esp_ota_vt;
extern const FlashOps        g_app_flash_ops;
extern u8   g_oled_fb[1024];
extern u8   g_nvm_stage[NVM_STAGE_SIZE];
extern u32  g_s3_ble_running __attribute__((weak));
extern u32  hal_radio_irq(void) __attribute__((weak));
extern u32  mc_wifi_rt_is_awake(void) __attribute__((weak));

extern void hal_wdt_feed(void);
extern void hal_gpio_write(u32 pin, u32 val);
extern void hal_esp_ota_init(void);
extern u32  hal_esp_ota_boot_trial(void);
extern void hal_esp_ota_confirm(void);
extern void hal_ble_start(const u8 *name, u32 pin, const u8 *bonds, u32 bonds_len, u32 is_ota);
extern void hal_ble_stop(void);
extern void hal_wifi_rf_sleep(void) __attribute__((weak));
extern void hal_ble_poll(u32 now_ms);
extern u32  hal_ble_send_frame(const u8 *buf, u32 len);
extern u32  hal_ble_recv_frame(u8 *dst, u32 cap);
extern u32  hal_ble_is_connected(void);
extern void hal_ble_diag(u32 *out4);
extern u32  hal_usb_host_active(void);
extern void hal_cpu_set_xtal10(void);
extern void hal_cpu_set_xtal40(void);
extern u32  hal_idle_sleep_ms(u32 max_ms);
extern void hal_idle_ms(u32 ms);
extern u32  app_nvm_erase(void *ctx, u32 off, u32 len);
extern void app_blit_ui(void);
extern void app_off_ui(void);
extern i32  app_poll_button(void *ui_state, u32 now_ms);

extern void mc_wifi_rt_set_node(void *node);
extern i32  mc_wifi_rt_start_sta(const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len);
extern i32  mc_wifi_rt_poll(u32 now_ms);
extern i32  mc_wifi_rt_mqtt_push(const u8 *raw, u32 raw_len, u32 rx_meta);
extern void mc_wifi_rt_set_noise_floor(i32 nf);
extern u32  mc_wifi_rt_cli(const u8 *cmd, u32 cmd_len, u32 now_ms, u8 *out, u32 out_cap);

extern void mc_crash_record(void *rec, u32 code, u32 pc, u32 lr, u32 extra, u32 release);
extern u32  mc_log_append_safe(const void *ops, void *st, const u8 *data, u32 len);
extern u32  mc_noise_floor_update(void *nf, i32 rssi_dbm);
extern u32  mc_room_handle_post(void *r, const u8 *author32, u32 ts, const u8 *text, u32 text_len);
extern u32  mc_room_cli(void *r, u32 now_sec, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap);
extern u32  mc_bridge_wrap(void *b, const Packet *pkt, u8 *out, u32 cap);
extern u32  mc_bridge_unwrap(void *b, const u8 *frame, u32 flen, Packet *out_pkt);
extern u32  mc_jwt_build_ed25519(const u8 *prv64, const u8 *pub32, const u8 *aud, u32 iat_sec, u8 *out, u32 cap);
extern u32  mc_mqtt_encode_publish(const u8 *topic, u32 tlen, const u8 *pay, u32 plen, u32 flags_id, u8 *out);
extern u32  mc_lpp_add_volt(u8 *b, u32 pos, u32 cap, u8 ch, i32 cv);
extern u32  mc_lpp_add_temp(u8 *b, u32 pos, u32 cap, u8 ch, i32 t10);
extern u32  mc_ui_handle_intent(void *ui, u32 intent, u32 role, u32 now_ms);
extern u32  mc_ui_render(void *ui, const NodeState *node, u32 now_ms, u8 *fb);
#endif

/* ============================================================================
 * Repeater Application State (BSS)
 * ============================================================================ */
NodeState g_node_state __attribute__((aligned(8)));

static Packet  g_pkt         __attribute__((aligned(4)));
static Packet  g_reply_pkt   __attribute__((aligned(4)));
static Packet  g_ack_pkt     __attribute__((aligned(4)));
static u8      g_radio_buf[264] __attribute__((aligned(4)));
static u8      g_cli_line[192]  __attribute__((aligned(4)));
static u8      g_cli_resp[1280] __attribute__((aligned(4)));
static u8      g_frm_in[264]    __attribute__((aligned(4)));
static u8      g_frm_out[264]   __attribute__((aligned(4)));
static u32     g_frm_state;
static u32     g_frm_need;
static u32     g_frm_pos;
static u32     g_frm_last_ms;
static u32     g_cli_len;
static u32     g_last_sec_ms;
static u32     g_ble_ota_until;
static u32     g_net_reboot_at_ms;
static u8      g_batt_low_streak;
static u8      g_low_batt_sleep_req;

static BleHost g_ble_host    __attribute__((aligned(4)));
#if !defined(ARCH_ARM)
static u8      g_log_st[32]  __attribute__((aligned(4)));
#endif
static u8      g_gps_st[48]  __attribute__((aligned(4)));
static u8      g_nf_st[16]   __attribute__((aligned(4)));
static u8      g_duty_st[24] __attribute__((aligned(4)));
static u8      g_telem_buf[512] __attribute__((aligned(4)));
static McTxQueue      g_txq;
static McPersistRetry g_persist_retry;

#if defined(ARCH_ARM)
static u8      g_room_state[3024] __attribute__((aligned(4)));
static u8      g_ui_fb[1024]      __attribute__((aligned(4)));
static u8      g_ui_btn[16]       __attribute__((aligned(4)));
static u8      g_ui_st[24]        __attribute__((aligned(4)));
static u32     g_last_adv_ms;
static u32     g_last_batt_ms;
static u32     g_rptr_trial;
static u32     g_rptr_reply_link;
#elif defined(ARCH_RV32)
static u8      g_ota_sess[1872]   __attribute__((aligned(4)));
static u8      g_fw_st[16]        __attribute__((aligned(4)));
static u8      g_crash_log[24]    __attribute__((aligned(4)));
static u8      g_room_state[6644] __attribute__((aligned(4)));
static u8      g_bridge[1068]     __attribute__((aligned(4)));
static u8      g_ui_st[32]        __attribute__((aligned(4)));
static u8      g_ui_fb[1024]      __attribute__((aligned(4)));
static u8      g_ble_ntf[260]     __attribute__((aligned(4)));
static u8      g_ble_rx_frame[264] __attribute__((aligned(4)));
static u8      g_ble_tx_frame[264] __attribute__((aligned(4)));
static u8      g_inplace_plan[INPLACE_PLAN_CAP] __attribute__((aligned(4)));
static u32     g_ble_active;
static u32     g_boot_act;
static u32     g_uplink_en;
static u32     g_bridge_en;
static u32     g_wifi_auto;
static u32     g_last_adv_ms;
static u32     g_last_rf_ms;
#else /* ARCH_XTENSA */
static u8      g_ota_sess[1824]   __attribute__((aligned(4)));
static u8      g_fw_st[16]        __attribute__((aligned(4)));
static u8      g_crash_log[24]    __attribute__((aligned(4)));
static u8      g_room_state[2872] __attribute__((aligned(4)));
static u8      g_bridge[1056]     __attribute__((aligned(4)));
static u8      g_ui_st[48]        __attribute__((aligned(4)));
static u8      g_ble_rx_frame[264] __attribute__((aligned(4)));
static u8      g_ble_tx_frame[264] __attribute__((aligned(4)));
static u32     g_ble_active;
static u32     g_wifi_auto;
static u32     g_ota_confirmed;
static u32     g_xt_esp_trial;
static u32     g_last_tel_ms;
static u32     g_last_ui_ms;
static u32     g_last_rf_ms;
static u32     g_adv_sent_boot;
static u32     g_adv_last_ms;
static u32     g_adv_last_rtc;
static u32     g_ota_retries;
static u64     g_unix_ms;
#endif

/* ============================================================================
 * Small Helpers & Hardware Adapters
 * ============================================================================ */
static void rep_strlcpy(u8 *dst, const char *src, u32 cap) {
    if (cap == 0u) return;
    u32 i = 0u;
    if (src) {
        while (i + 1u < cap && src[i] != '\0') {
            dst[i] = (u8)src[i];
            i++;
        }
    }
    dst[i] = 0u;
}

static u32 rep_cstrlen(const char *s) {
    u32 n = 0u;
    while (s && s[n] != '\0') n++;
    return n;
}

static u32 rep_has_pfx(const u8 *s, u32 len, const char *pfx) {
    u32 plen = rep_cstrlen(pfx);
    if (len < plen) return 0u;
    for (u32 i = 0u; i < plen; i++) {
        if (s[i] != (u8)pfx[i]) return 0u;
    }
    return 1u;
}

#if defined(ARCH_ARM)
static u32 rep_eq_str(const u8 *s, u32 len, const char *lit) {
    u32 plen = rep_cstrlen(lit);
    return (len == plen) && rep_has_pfx(s, len, lit);
}
#endif

static void rep_serial_puts(const char *s) {
    u32 n = rep_cstrlen(s);
    if (n > 0u) hal_serial_write((const u8 *)s, n);
}

static void rep_set_ota_src(const char *s) {
    u8 *dst = (u8 *)mc_weak_ptr(g_ui_ota_src);
    if (!dst) return;
    rep_strlcpy(dst, s, 16u);
}

static inline void rep_led_set(u32 on) {
    if (on != 0u && (g_node_state.flags & NODE_FLAG_LED_OFF) != 0u) on = 0u;
#if defined(ARCH_XTENSA)
    hal_gpio_write(g_board_cfg[BCFG_OFF_LED], on);
#else
    hal_led_set(on);
#endif
}

static inline u32 rep_radio_init(const RadioParams *cfg) {
#if defined(ARCH_RV32)
    return lr2021_init(cfg);
#else
    return sx1262_init(cfg);
#endif
}

static inline void rep_radio_set_rx(void) {
#if defined(ARCH_RV32)
    lr2021_set_rx();
#else
    sx1262_set_rx();
#endif
}

static inline u32 rep_radio_tx(const u8 *buf, u32 len) {
#if defined(ARCH_RV32)
    return lr2021_tx(buf, len);
#else
    return sx1262_tx(buf, len);
#endif
}

static inline i32 rep_radio_poll_rx(u8 *buf, u32 cap, i8 *snr, u8 *rssi) {
#if defined(ARCH_RV32)
    return lr2021_poll_rx(buf, cap, snr, rssi);
#else
    return sx1262_poll_rx(buf, cap, snr, rssi);
#endif
}

static inline void rep_radio_sleep(void) {
#if defined(ARCH_RV32)
    (void)lr2021_sleep();
#else
    (void)sx1262_sleep();
#endif
}

static inline u32 rep_radio_cad(void) {
#if defined(ARCH_RV32)
    return lr2021_cad();
#else
    return sx1262_cad();
#endif
}

static u32 rep_tx_cad_cb(void) {
    return rep_radio_cad();
}

/* Keep the existing 12 dB RSSI guard for DIRECT resends, without CAD or
 * clearing a live preamble. A more sensitive configured threshold also applies. */
static u32 rep_tx_resend_busy_cb(void) {
    mc_cli_prefs_ensure_init();
    u32 thresh = g_cli_prefs.int_thresh;
    return mc_radio_lbt_busy(thresh != 0u && thresh < 11u ? thresh : 11u);
}

static u32 rep_tx_lbt_cb(void) {
    mc_cli_prefs_ensure_init();
    return mc_radio_lbt_busy(g_cli_prefs.int_thresh);
}

static u32 rep_tx_send_cb(const u8 *buf, u32 len) {
    return rep_radio_tx(buf, len);
}

static void rep_tx_rx_cb(void) {
    rep_radio_set_rx();
}

static void rep_tx_led_cb(u32 on) {
    rep_led_set(on);
}

static void rep_tx_log_cb(const u8 *buf, u32 len) {
    if (buf && len > 0u) hal_serial_write(buf, len);
}

static const McTxOps g_rep_tx_ops = {
    mc_dutycycle_allow,
    rep_tx_cad_cb,
    rep_tx_send_cb,
    rep_tx_rx_cb,
    rep_tx_led_cb,
    rep_tx_log_cb,
    rep_tx_lbt_cb,
};

static void rep_send_v14(const u8 *frame, u32 body_len) {
    if (body_len == 0u) return;
#if defined(ARCH_ARM)
    if (g_rptr_reply_link != 0u) {
        sd_ble_send_frame(frame + 3, body_len);
        return;
    }
#endif
    u8 *f = (u8 *)frame;
    f[0] = COMP_FRAME_OUT;
    f[1] = (u8)(body_len & 0xFFu);
    f[2] = (u8)(body_len >> 8);
    hal_serial_write(f, body_len + 3u);
}

/* ============================================================================
 * Radio TX Helpers
 * ============================================================================ */
static void rep_tx_packet_raw(const Packet *pkt, u32 check_duty, u32 check_cad) {
    i32 n = mc_packet_encode(pkt, g_radio_buf);
    if (n <= 0) return;
    u32 len = (u32)n;
    u32 air = mc_radio_airtime_ms(&g_node_state.radio, len);
    u32 now_ms = hal_millis();

    /* Record locally originated TX in seen-table so we never rebroadcast our own flood replies/adverts */
    {
        u8 hash8[MC_MAX_HASH_SIZE];
        mc_packet_hash(pkt, hash8);
        u32 seen_cap = g_node_state.seen_size;
        if (seen_cap == 0u) seen_cap = g_rptr_seen_size;
        if (seen_cap < RPTR_SEEN_MIN || seen_cap > RPTR_SEEN_MAX) seen_cap = RPTR_SEEN_MIN;
        mc_seen_check_add_cap(&g_node_state.seen, hash8, seen_cap);
    }

    mc_cli_prefs_ensure_init();
    u32 do_cad = (check_cad != 0u && g_cli_prefs.cad_enabled != 0u) ? 1u : 0u;
    u32 af = 0u;
    if (check_duty) {
#if defined(ARCH_ARM)
        if (g_cli_prefs.dyncr) {
            mc_radio_dynamic_cr(&g_node_state.radio, g_node_state.neighbors[0].snr);
            air = mc_radio_airtime_ms(&g_node_state.radio, len);
        }
#endif
        af = mc_rptr_get_af();
        /* Pre-check duty cycle without deducting budget when CAD will run (#27) */
        if (do_cad) {
            u32 wait_ms = mc_dutycycle_allow(g_duty_st, now_ms, 0u, af);
            if (wait_ms != 0u) {
                mc_stats_note_err_event();
                mc_rptr_log_tx_skip(rep_tx_log_cb, "duty", wait_ms);
                return;
            }
        }
    }

    /* Software LBT: while a frame is arriving, don't start TX/CAD (avoids
     * aborting the in-flight reception); defer via the relay queue instead. */
    if (mc_radio_lbt_busy(g_cli_prefs.int_thresh) != 0u) {
        u8 qf = (u8)(MC_TXQ_FLAG_CHECK_CAD | (check_duty ? MC_TXQ_FLAG_CHECK_DUTY : 0u));
        mc_rptr_log_tx_skip(rep_tx_log_cb, "lbt_busy", 40u);
        mc_txq_enqueue(&g_txq, &g_node_state, pkt, NULL, now_ms, 40u, qf, rep_tx_log_cb);
        return;
    }

    if (do_cad) {
        if (rep_radio_cad() != 0u) {
            /* Channel briefly busy: defer into TX queue without spending duty budget (#27) */
            u8 qf = (u8)(MC_TXQ_FLAG_CHECK_CAD | (check_duty ? MC_TXQ_FLAG_CHECK_DUTY : 0u));
            mc_rptr_log_tx_skip(rep_tx_log_cb, "cad_busy", 40u);
            mc_txq_enqueue(&g_txq, &g_node_state, pkt, NULL, now_ms, 40u, qf, rep_tx_log_cb);
            return;
        }
    }

    if (check_duty) {
        u32 wait_ms = mc_dutycycle_allow(g_duty_st, now_ms, air, af);
        if (wait_ms != 0u) {
            mc_stats_note_err_event();
            mc_rptr_log_tx_skip(rep_tx_log_cb, "duty", wait_ms);
            return;
        }
    }

    rep_led_set(1u);
    u32 rc = rep_radio_tx(g_radio_buf, len);
    rep_radio_set_rx();
    rep_led_set(0u);
    if (rc == 0u) {
        g_node_state.tx_count++;
        mc_stats_note_tx_packet(pkt, air);
        mc_rptr_log_tx_ok(rep_tx_log_cb, pkt, len, air, 0u);
    } else {
        mc_stats_note_err_event();
        mc_rptr_log_tx_fail(rep_tx_log_cb, "radio", rc);
    }
}

static void rep_send_advert(u32 force_direct) {
    if (!mc_advert_build_packet(&g_node_state, &g_pkt)) return;
    if (force_direct) {
        g_pkt.header = (u8)((g_pkt.header & (u8)~MC_PH_ROUTE_MASK) | MC_ROUTE_DIRECT);
    }
    rep_tx_packet_raw(&g_pkt, 1u, 1u);
}

/* ============================================================================
 * UI Screen Mode Sync & Render
 * ============================================================================ */
static void rep_refresh_ui(u32 now_ms) {
#if defined(ARCH_ARM)
    if (g_rptr_screen_dirty != 0u) {
        g_rptr_screen_dirty = 0u;
        u8 sm = g_rptr_screen_mode;
        u8 dt = board_config[BCFG_DISP_TYPE];
        if (sm == 2u) {
            g_ui_st[0] = 2u;
            mc_wr_le32(g_ui_st + 8u, 0u);
        } else if (sm == 1u) {
            g_ui_st[0] = 1u;
            g_ui_st[16] = 1u;
            g_ui_st[2] = 0u;
            mc_wr_le32(g_ui_st + 8u, 0u);
        } else if (dt >= 4u) {
            g_ui_st[0] = 1u;
            g_ui_st[16] = 0u;
            mc_wr_le32(g_ui_st + 8u, 0u);
        } else {
            g_ui_st[0] = 0u;
            g_ui_st[16] = 0u;
            g_ui_st[2] = 0u;
            mc_wr_le32(g_ui_st + 8u, now_ms + UI_SCREEN_TIMEOUT_MS);
        }
    }
    if (mc_ui_render(g_ui_st, &g_node_state, now_ms, g_ui_fb) != 0u) {
        hal_display_blit_1bit(g_ui_fb);
    } else {
        hal_display_off();
    }
#elif defined(ARCH_RV32)
    if (g_rptr_screen_dirty != 0u) {
        g_rptr_screen_dirty = 0u;
        u8 sm = g_rptr_screen_mode;
        g_ui_st[20] = sm;
        if (sm == 1u) {
            g_ui_st[30] = 1u;
            mc_wr_le32(g_ui_st + 8u, 0u);
        } else {
            g_ui_st[30] = 0u;
            u32 lit = now_ms + UI_SCREEN_TIMEOUT_MS;
            if (lit == 0u) lit = 1u;
            mc_wr_le32(g_ui_st + 8u, lit);
        }
    }
    mc_ui_render(g_ui_st, &g_node_state, g_ui_fb);
#else /* ARCH_XTENSA */
    if (g_rptr_screen_dirty != 0u) {
        g_rptr_screen_dirty = 0u;
        u8 sm = g_rptr_screen_mode;
        u8 dt = g_board_cfg[BCFG_OFF_DISPLAY_TYPE];
        if (sm == 2u) {
            mc_wr_le32(g_ui_st + 20u, 2u);
            mc_wr_le32(g_ui_st + 24u, 0u);
        } else if (sm == 1u) {
            mc_wr_le32(g_ui_st + 20u, 1u);
            g_ui_st[38] = 1u;
            mc_wr_le32(g_ui_st + 24u, 0u);
            g_ui_st[7] = 0u;
        } else if (dt == 2u) {
            mc_wr_le32(g_ui_st + 20u, 1u);
            g_ui_st[38] = 0u;
            mc_wr_le32(g_ui_st + 24u, 0u);
        } else {
            mc_wr_le32(g_ui_st + 20u, 0u);
            g_ui_st[38] = 0u;
            g_ui_st[7] = 0u;
            u32 lit = now_ms + UI_SCREEN_TIMEOUT_MS;
            if (lit == 0u) lit = 1u;
            mc_wr_le32(g_ui_st + 24u, lit);
        }
    }
    if (mc_ui_render(g_ui_st, &g_node_state, now_ms, g_oled_fb) != 0u) {
        app_blit_ui();
    } else {
        app_off_ui();
    }
#endif
}

/* ============================================================================
 * OTA Plan/Backoff + Uplink Telemetry Step
 * ============================================================================ */
#if defined(ARCH_RV32)
static void rep_ota_plan_and_backoff(void) {
    mc_fwpull_next_backoff_ms(0u, 250u);
    mc_inplace_build_plan(g_app_ota_slot, 4096u, g_app_ota_slot, 4096u, 4096u,
                          g_inplace_plan, INPLACE_PLAN_CAP);
    mc_inplace_reverse_plan(g_app_ota_slot, 4096u, g_app_ota_slot, 4096u, 4096u,
                            g_inplace_plan, INPLACE_PLAN_CAP);
}

static void rep_uplink_emit(void) {
    mc_mqtt_encode_connect((const u8 *)"mc-rptr", 7u, NULL, 0u, NULL, 0u, 60u, g_telem_buf, 512u);
    u32 jlen = mc_jwt_build_ed25519(g_node_state.prv_key, g_node_state.pub_key,
                                    (const u8 *)"https://meshcore.io", 19u,
                                    g_node_state.rtc_sec, g_telem_buf, 512u);
    if (jlen == 0u) return;
    u32 mlen = mc_mqtt_encode_publish((const u8 *)"meshcore/xiao-c6/rx", 19u,
                                      g_telem_buf, jlen, 0u, g_frm_out, 260u);
    if (mlen == 0u) return;
    mc_ws_frame_encode(0x82u, g_frm_out, mlen, NULL, g_telem_buf, 512u);
}
#endif

static u32 rep_is_ext_powered(void) {
#if defined(ARCH_ARM)
    return ((sd_usbregstatus_get() & 1u) != 0u) ? 1u : 0u;
#else
    PowerSaveState *ps = (PowerSaveState *)mc_weak_ptr(&g_ps_state);
    return (ps && ps->usb_active != 0u) ? 1u : 0u;
#endif
}

static void rep_check_batt_cutoff(void) {
    u32 act = mc_batt_cutoff_check(&g_node_state, g_node_state.batt_mv,
                                   rep_is_ext_powered(), &g_batt_low_streak);
    if (act == 0u) return;
    u8 msg[80];
    u32 pos = 0u;
    mc_buf_puts(msg, sizeof(msg), &pos, "LOW BATT: ");
    mc_buf_put_u32(msg, sizeof(msg), &pos, g_node_state.batt_mv);
    mc_buf_puts(msg, sizeof(msg), &pos, " mV < ");
    mc_buf_put_u32(msg, sizeof(msg), &pos, g_cli_prefs.batt_cutoff_mv);
    if (act == 2u) {
        g_low_batt_sleep_req = 1u;
        mc_buf_puts(msg, sizeof(msg), &pos, " mV, deep sleep ");
        mc_buf_put_u32(msg, sizeof(msg), &pos, g_cli_prefs.batt_sleep_min);
        mc_buf_puts(msg, sizeof(msg), &pos, "m (wake ");
        mc_buf_put_u32(msg, sizeof(msg), &pos, g_cli_prefs.batt_resume_mv);
        mc_buf_puts(msg, sizeof(msg), &pos, "mV)\r\n");
    } else {
        mc_buf_puts(msg, sizeof(msg), &pos, " mV, powering off\r\n");
    }
    hal_serial_write(msg, pos);
}

static void rep_telemetry_step(u32 sample_temp_and_sensors) {
    u32 mv = hal_read_batt_mv();
    g_node_state.batt_mv = (u16)mv;
    u32 (*spoll)(u8 *, u32, u32) = (u32 (*)(u8 *, u32, u32))mc_weak_ptr(hal_sensors_poll_lpp);

#if defined(ARCH_ARM)
    (void)sample_temp_and_sensors;
    u32 lpp_len = mc_lpp_add_volt(g_telem_buf, 128u, 0u, 1u, (i32)mv);
    i32 t = hal_read_temp_dC();
    if (t != (i32)MC_TEMP_INVALID) {
        g_node_state.temp_dc = (i16)t;
        g_node_state.temp_valid = 1u;
        u32 nl = mc_lpp_add_temp(g_telem_buf, 128u, lpp_len, 1u, t);
        if (nl != 0u) lpp_len = nl;
    }
    if (spoll) lpp_len = spoll(g_telem_buf, 128u, lpp_len);

    u32 utc = mc_gps_get_fresh_utc(g_gps_st, hal_millis());
    if (utc != 0u) {
        u32 gps_trust = mc_timesync_get_clock_state();
        if (mc_gps_utc_guard(utc, g_node_state.rtc_sec, gps_trust) != 0u) {
            i32 diff = (i32)(utc - g_node_state.rtc_sec);
            if (diff < 0) diff = -diff;
            if ((u32)diff >= 60u) g_node_state.flags |= 0x0800u;
            g_node_state.rtc_sec = utc;
        }
        g_node_state.lat_udeg = (i32)mc_rd_le32(g_gps_st + 0u);
        g_node_state.lon_udeg = (i32)mc_rd_le32(g_gps_st + 4u);
    }
    mc_jwt_build_ed25519(g_node_state.prv_key, g_node_state.pub_key,
                         (const u8 *)"agent.ommesh.ru", g_node_state.rtc_sec,
                         g_telem_buf + 128, 255u);
    mc_mqtt_encode_publish((const u8 *)"mesh/telemetry", g_telem_buf, lpp_len,
                           0u, g_telem_buf + 128, 255u);
#elif defined(ARCH_RV32)
    mc_lpp_add_volt(g_telem_buf, 128u, 1u, (i32)mc_udiv32(mv, 10u));
    if (sample_temp_and_sensors) {
        i32 t = hal_read_temp_dC();
        if (t != (i32)MC_TEMP_INVALID) {
            g_node_state.temp_dc = (i16)t;
            g_node_state.temp_valid = 1u;
        }
    }
    u32 lpp_len = 4u;
    if (g_node_state.temp_valid != 0u) {
        lpp_len = 4u + mc_lpp_add_temp(g_telem_buf + 4, 124u, 1u, (i32)g_node_state.temp_dc);
    }
    if (sample_temp_and_sensors && spoll) {
        spoll(g_telem_buf, 128u, lpp_len);
    }
    if (g_uplink_en != 0u) rep_uplink_emit();
#else /* ARCH_XTENSA */
    (void)sample_temp_and_sensors;
    u32 lpp_len = mc_lpp_add_volt(g_telem_buf, 0u, 128u, 1u, (i32)mc_udiv32(mv, 10u));
    i32 t = hal_read_temp_dC();
    if (t != (i32)MC_TEMP_INVALID) {
        g_node_state.temp_dc = (i16)t;
        g_node_state.temp_valid = 1u;
        lpp_len = mc_lpp_add_temp(g_telem_buf, lpp_len, 128u, 1u, t);
    }
    if (spoll) lpp_len = spoll(g_telem_buf, 128u, lpp_len);

    mc_jwt_build_ed25519(g_node_state.prv_key, g_node_state.pub_key,
                         (const u8 *)"mqtt.letsmesh.net", g_node_state.rtc_sec,
                         g_telem_buf + 128, 384u);
    mc_mqtt_encode_publish((const u8 *)"meshcore/status", 15u, g_telem_buf, lpp_len,
                           0u, g_telem_buf + 128);
    if (g_ota_retries != 0u) {
        mc_fwpull_next_backoff_ms(g_ota_retries, 1000u);
    }
#endif
}

/* ============================================================================
 * Device Query 82-byte Reply (CMD_DEVICE_QUERY = 22)
 * ============================================================================ */
static u32 rep_build_device_info(u8 *dst82) {
    memset(dst82, 0, 82u);
    dst82[0] = RESP_CODE_DEVICE_INFO;
    dst82[1] = 14u;
#if defined(ARCH_ARM)
    dst82[2] = 8u;
    rep_strlcpy(dst82 + 20, OMMESH_FW_VER " Repeater", 40u);
    rep_strlcpy(dst82 + 60, OMMESH_FW_VER_RS, 20u);
    dst82[80] = 1u;
#elif defined(ARCH_RV32)
    dst82[2] = 100u;
    dst82[3] = 8u;
    rep_strlcpy(dst82 + 8,  "2026-12-06",     12u);
    rep_strlcpy(dst82 + 20, "Xiao-C6",        40u);
    rep_strlcpy(dst82 + 60, OMMESH_FW_VER_RS, 20u);
#else /* ARCH_XTENSA */
    dst82[2] = 100u;
    dst82[3] = 8u;
    const char *bname = *(const char * const *)(g_board_cfg + BCFG_OFF_NAME_PTR);
    rep_strlcpy(dst82 + 8,  "2026-12-06", 12u);
    rep_strlcpy(dst82 + 20, bname ? bname : "ESP32S3", 40u);
    rep_strlcpy(dst82 + 60, OMMESH_FW_VER_RS, 20u);
#endif
    return 82u;
}

/* ============================================================================
 * Shutdown / Reboot Force-Flush Helper (All 3 ISAs)
 * ============================================================================ */
#if defined(ARCH_ARM)
static u32 rep_arm_mcrs_base(void) {
    return (board_config[BCFG_BOARD_ID] == BOARD_TECHO) ? 0x01000000u : 0x000DA000u;
}

static void rep_arm_erase_legacy_if_needed(u32 mcrs_base) {
    u32 flash_base = mc_rd_le32(board_config + BCFG_FLASH_ADDR);
    if (flash_base != 0u && flash_base != mcrs_base) {
        _app_fl_erase(NULL, flash_base, 16384u);
    }
}
#endif

static void rep_flush_all_before_shutdown(void) {
    PowerSaveState *ps = (PowerSaveState *)mc_weak_ptr(&g_ps_state);
    u8 pd = ps ? ps->prefs_dirty : 0u;
    u8 was_erase = g_cli_prefs.erase_req;
    u8 any_dirty = pd | g_rptr_hash_dirty | g_cli_prefs.prefs_dirty |
                   g_cli_prefs.regions_dirty | g_cli_prefs.identity_dirty |
                   g_cli_prefs.acl_dirty | was_erase;
    u8 clk_dirty = (g_node_state.flags & 0x0800u) ? 1u : 0u;
    if ((any_dirty | clk_dirty) == 0u) return;

#if defined(ARCH_ARM)
    if (g_nrf_sim_flash_ptr == 0u) {
        u32 mcrs_base = rep_arm_mcrs_base();
        const FlashOps *fl = (const FlashOps *)g_app_flash_ops;
        if (any_dirty != 0u) {
            u32 res = mc_repeater_flush_dirty_force(&g_node_state, ps, fl, mcrs_base, g_plan_buf,
                                                    hal_millis(), &g_persist_retry, rep_tx_log_cb);
            if ((res & 4u) != 0u) rep_arm_erase_legacy_if_needed(mcrs_base);
        }
        if (clk_dirty != 0u && !was_erase) {
            g_node_state.flags = (u16)(g_node_state.flags & (u16)~0x0800u);
            mc_repeater_save_clock(&g_node_state, fl, mcrs_base);
        }
    }
#elif defined(ARCH_RV32)
    if (g_esp_sim_flash_ptr == 0u && g_esp_mc_base != 0u) {
        if (any_dirty != 0u) {
            if ((pd | g_rptr_hash_dirty | g_cli_prefs.prefs_dirty) != 0u) {
                memcpy(g_ota_sess + 128u, &g_rptr_ota_policy, 16u);
            }
            mc_repeater_flush_dirty_force(&g_node_state, ps, &g_esp_flash_ops, g_esp_mc_base, g_app_ota_slot,
                                          hal_millis(), &g_persist_retry, rep_tx_log_cb);
        }
        if (clk_dirty != 0u && !was_erase) {
            g_node_state.flags = (u16)(g_node_state.flags & (u16)~0x0800u);
            mc_repeater_save_clock(&g_node_state, &g_esp_flash_ops, g_esp_mc_base);
        }
    }
#else /* ARCH_XTENSA */
    if (g_esp_sim_flash_ptr == 0u && g_esp_mc_base != 0u) {
        /* Stop BLE first so hal_ble_is_connected() == 0 and SPI flash erase is safe */
        void (*ble_stop)(void) = (void (*)(void))mc_weak_ptr((void *)hal_ble_stop);
        if (ble_stop) ble_stop();
        g_ble_active = 0u;
        g_ble_ota_until = 0u;
        if (any_dirty != 0u) {
            if ((pd | g_rptr_hash_dirty | g_cli_prefs.prefs_dirty) != 0u) {
                memcpy(g_ota_sess + 8u, &g_rptr_ota_policy, 16u);
            }
            mc_repeater_flush_dirty_force(&g_node_state, ps, &g_esp_flash_ops, g_esp_mc_base, g_nvm_stage,
                                          hal_millis(), &g_persist_retry, rep_tx_log_cb);
        }
        if (clk_dirty != 0u && !was_erase) {
            g_node_state.flags = (u16)(g_node_state.flags & (u16)~0x0800u);
            mc_repeater_save_clock(&g_node_state, &g_esp_flash_ops, g_esp_mc_base);
        }
    }
#endif
}

/* ============================================================================
 * Binary Frame Dispatcher (USB '<' & ARM BLE NUS)
 * ============================================================================ */
static void rep_ota_post(u8 op, u32 now_ms) {
#if defined(ARCH_ARM)
    if (op != REQ_TYPE_OTA_DATA || (mc_rd_le32(g_ota_sess + 44u) & 15u) == 0u) {
        rep_refresh_ui(now_ms);
    }
    if (g_ota_apply_len != 0u) {
        rep_flush_all_before_shutdown();
        _app_apply_ota_if_ready();
    }
#elif defined(ARCH_RV32)
    (void)op; (void)now_ms;
    if (mc_rd_le32(g_ota_sess + 12u) != 0u) {
        rep_ota_plan_and_backoff();
        if (g_esp_ota_reboot_req != 0u) {
            g_esp_ota_reboot_req = 0u;
            if (g_esp_sim_flash_ptr == 0u) {
                hal_delay_ms(100u);
                rep_flush_all_before_shutdown();
                hal_reboot();
            }
        }
    }
#else /* ARCH_XTENSA */
    if (op != REQ_TYPE_OTA_DATA || (mc_rd_le32(g_ota_sess + 64u) & 15u) == 0u) {
        rep_refresh_ui(now_ms);
    }
    if (g_ota_sess[33] != 0u) {
        u32 img_len = mc_rd_le32(g_ota_sess + 48u);
        if (img_len > 0u && img_len <= 4096u) {
            mc_inplace_build_plan((const u8 *)(uintptr_t)0x3C000020u, img_len,
                                  g_nvm_stage, img_len, 0u, g_telem_buf, 384u);
            mc_inplace_reverse_plan((const u8 *)(uintptr_t)0x3C000020u, img_len,
                                    g_nvm_stage, img_len, 0u, g_telem_buf, 384u);
        }
    }
    if (g_esp_ota_reboot_req != 0u) {
        g_esp_ota_reboot_req = 0u;
        if (g_esp_sim_flash_ptr == 0u) {
            hal_delay_ms(100u);
            rep_flush_all_before_shutdown();
            hal_reboot();
        }
    }
#endif
}

static void rep_dispatch_bin_frame(u32 plen, u32 now_ms) {
    if (plen == 0u) return;
    const u8 *body = g_frm_in + 3;
    u8 op = body[0];

    /* 1. Binary OTA (0xF0..0xF6) */
    if (op >= REQ_TYPE_OTA_BEGIN && op <= REQ_TYPE_OTA_MANIFEST) {
#if defined(ARCH_ARM)
        rep_set_ota_src(g_rptr_reply_link ? "BLE" : "USB");
#else
        rep_set_ota_src("USB");
#endif
        g_frm_out[3] = op;
        u32 n = mc_ota_handle_req(g_ota_sess, op, body + 1, plen - 1u, g_frm_out + 4, 255u);
        if (n > 0u) rep_send_v14(g_frm_out, n + 1u);
        rep_ota_post(op, now_ms);
        return;
    }

    /* 2. CMD_DEVICE_QUERY (22) */
    if (op == CMD_DEVICE_QUERY) {
        u32 n = rep_build_device_info(g_frm_out + 3);
        rep_send_v14(g_frm_out, n);
        return;
    }

    /* 3. MCRS v3 (0x70) */
    if (op == MCRS_OPCODE) {
        u32 n = mc_mcrs_handle_cmd(&g_node_state, body, plen, g_frm_out + 3, 256u);
        rep_send_v14(g_frm_out, n);
        return;
    }

    /* 4. Platform-specific BLE ATT/SMP tunnel / Bridge / BLE CLI */
#if defined(ARCH_ARM)
    if (g_ble_ota_until != 0u
        && (g_ble_ota_until == 0xFFFFFFFFu || (i32)(g_ble_ota_until - now_ms) > 0)) {
        if (op == 0xB0u) {
            u32 n = mc_ble_handle_att(&g_ble_host, body + 1, plen - 1u, g_frm_out + 3, 251u);
            rep_send_v14(g_frm_out, n);
            return;
        }
        if (op == 0xB1u) {
            u32 n = mc_ble_handle_smp(&g_ble_host, hal_millis(), body + 1, plen - 1u, g_frm_out + 3, 128u);
            rep_send_v14(g_frm_out, n);
            return;
        }
    }
    if (g_rptr_reply_link != 0u && op >= 0x20u && op <= 0x7Eu) {
        g_rptr_cli_non_serial = 1u;
        u32 n = mc_repeater_cli(&g_node_state, body, plen, g_frm_out + 3, 238u);
        g_rptr_cli_non_serial = 0u;
        if (n > 0u) {
            g_frm_out[3 + n] = '\r';
            g_frm_out[4 + n] = '\n';
            rep_send_v14(g_frm_out, n + 2u);
        }
    }
#elif defined(ARCH_RV32)
    if (op == 'A' && g_ble_active != 0u) {
        rep_set_ota_src("BLE");
        u32 n = mc_ble_handle_att(&g_ble_host, body + 1, plen - 1u, g_frm_out + 3, 256u);
        if (g_ble_host.rx_len != 0u) {
            u32 rlen = g_ble_host.rx_len;
            g_ble_host.rx_len = 0u;
            mc_ble_build_notify(&g_ble_host, g_ble_host.rx_buf, rlen, g_ble_ntf, 260u);
        }
        rep_send_v14(g_frm_out, n);
        return;
    }
    if (op == 'S' && g_ble_active != 0u) {
        u32 n = mc_ble_handle_smp(&g_ble_host, now_ms, body + 1, plen - 1u, g_frm_out + 3, 256u);
        rep_send_v14(g_frm_out, n);
        return;
    }
    if (op == 'B') {
        if (mc_bridge_unwrap(g_bridge, body + 1, plen - 1u, &g_pkt) != 0u) {
            mc_mesh_route_rx(&g_node_state, &g_pkt);
        }
    }
#endif
}

/* ============================================================================
 * Native BLE Poll (ARM SoftDevice / ESP32-C6 / ESP32-S3)
 * ============================================================================ */
void app_ui_mark_dirty(void) {
    rep_refresh_ui(hal_millis());
}

void app_start_ble_ota(u32 pin, u32 now_ms) {
#if defined(ARCH_ARM)
    sd_ble_start(g_node_state.node_name, pin, NULL, 0u, 1u);
    g_ble_ota_until = now_ms + 900000u;
#else
    hal_ble_start(g_node_state.node_name, pin, NULL, 0u, 1u);
    g_ble_active = 1u;
    g_ble_ota_until = now_ms + 900000u;
#endif
}

static u32 rep_poll_ble(u32 now_ms) {
#if defined(ARCH_ARM)
    if (g_ble_ota_until == 0u) return 0u;
    if (g_ble_ota_until != 0xFFFFFFFFu && (i32)(g_ble_ota_until - now_ms) <= 0) {
        g_ble_ota_until = 0u;
        sd_ble_stop();
        return 0u;
    }
    sd_ble_poll(now_ms);
    for (;;) {
        u32 n = sd_ble_recv_frame(g_frm_in + 3, 244u);
        if (n == 0u) break;
        g_frm_in[0] = COMP_FRAME_IN;
        g_frm_in[1] = (u8)(n & 0xFFu);
        g_frm_in[2] = (u8)(n >> 8);
        g_rptr_reply_link = 1u;
        rep_dispatch_bin_frame(n, now_ms);
        mc_powersave_note_activity(now_ms, 2000u);
    }
    return 1u;
#else
    hal_ble_poll(now_ms);
    if (g_ble_active == 0u) return 0u;
    if (g_ble_ota_until != 0u && (i32)(now_ms - g_ble_ota_until) >= 0 && hal_ble_is_connected() == 0u) {
        hal_ble_stop();
        g_ble_active = 0u;
        g_ble_ota_until = 0u;
        return 0u;
    }
    for (;;) {
        u32 n = hal_ble_recv_frame(g_ble_rx_frame, 256u);
        if (n == 0u) break;
        u8 op = g_ble_rx_frame[0];
        if (op >= REQ_TYPE_OTA_BEGIN && op <= REQ_TYPE_OTA_MANIFEST) {
            rep_set_ota_src("BLE");
            g_ble_tx_frame[0] = op;
            u32 rn = mc_ota_handle_req(g_ota_sess, op, g_ble_rx_frame + 1, n - 1u, g_ble_tx_frame + 1, 255u);
            if (rn > 0u) hal_ble_send_frame(g_ble_tx_frame, rn + 1u);
#if defined(ARCH_XTENSA)
            rep_refresh_ui(now_ms);
#endif
        } else if (op == MCRS_OPCODE) {
            u32 rn = mc_mcrs_handle_cmd(&g_node_state, g_ble_rx_frame, n, g_ble_tx_frame, 256u);
            if (rn > 0u) hal_ble_send_frame(g_ble_tx_frame, rn);
        } else {
            while (n > 0u && (g_ble_rx_frame[n - 1u] == '\r' || g_ble_rx_frame[n - 1u] == '\n')) n--;
            if (n == 0u) continue;
            u32 rn = mc_wifi_rt_cli(g_ble_rx_frame, n, now_ms, g_ble_tx_frame, 256u);
            if (rn == 0u) {
                g_rptr_cli_non_serial = 1u;
                rn = mc_repeater_cli(&g_node_state, g_ble_rx_frame, n, g_ble_tx_frame, 256u);
                g_rptr_cli_non_serial = 0u;
            }
            if (rn > 0u) hal_ble_send_frame(g_ble_tx_frame, rn);
        }
    }
    return 1u;
#endif
}

/* ============================================================================
 * Text CLI Line Execution
 * ============================================================================ */
#if !defined(ARCH_ARM)
static void rep_put_hex8(u8 *dst, u32 val) {
    static const char k_hex[] = "0123456789ABCDEF";
    for (u32 i = 0u; i < 8u; i++) {
        dst[i] = (u8)k_hex[(val >> (28u - i * 4u)) & 0xFu];
    }
}

static void rep_serial_reply(const u8 *buf, u32 len) {
    /* Upstream meshcore-rs / MeshCore serial CLI format: "  -> <reply>\r\n" */
    rep_serial_puts("  -> ");
    hal_serial_write(buf, len);
    rep_serial_puts("\r\n");
}

static void rep_serial_reply_str(const char *s) {
    rep_serial_puts("  -> ");
    rep_serial_puts(s);
    rep_serial_puts("\r\n");
}

static void rep_cmd_ble_diag(void) {
    u32 w[4] = {0u, 0u, 0u, 0u};
    hal_ble_diag(w);
    u8 *p = g_cli_resp;
    p[0] = 'B'; p[1] = 'L'; p[2] = 'E'; p[3] = ' ';
    p += 4;
    for (u32 i = 0u; i < 4u; i++) {
        if (i > 0u) *p++ = ' ';
        rep_put_hex8(p, w[i]);
        p += 8;
    }
    rep_serial_reply(g_cli_resp, (u32)(p - g_cli_resp));
}
#else
static void rep_serial_reply(const u8 *buf, u32 len) {
    rep_serial_puts("  -> ");
    hal_serial_write(buf, len);
    rep_serial_puts("\r\n");
}

static void rep_serial_reply_str(const char *s) {
    rep_serial_puts("  -> ");
    rep_serial_puts(s);
    rep_serial_puts("\r\n");
}
#endif

static void rep_exec_cli_line(u32 len, u32 now_ms) {
    if (len == 0u) return;
    u8 *line = g_cli_line;

    /* 1. GPS NMEA sentence ($...) */
    if (line[0] == '$') {
        if (mc_fault_marker_local_command(line, len)) return;
        u32 ok = mc_gps_parse_nmea(g_gps_st, line, len, now_ms);
#if defined(ARCH_RV32)
        if (ok && g_gps_st[26] != 0u) {
            u32 utc = mc_rd_le32(g_gps_st + 12u);
            i32 diff = (i32)(utc - g_node_state.rtc_sec);
            if (diff < 0) diff = -diff;
            if ((u32)diff >= 60u) g_node_state.flags |= 0x0800u;
            g_node_state.rtc_sec = utc;
        }
#else
        (void)ok;
#endif
        return;
    }

#if defined(ARCH_ARM)
    /* ARM BLE & FW CLI commands */
    if (rep_eq_str(line, len, "fw ble") || rep_eq_str(line, len, "ble")) {
        sd_ble_start(g_node_state.node_name, 123456u, NULL, 0u, 1u);
        g_ble_ota_until = now_ms + 300000u;
        rep_serial_reply_str("OK BLE 300s PIN: 123456");
        return;
    }
    if (rep_eq_str(line, len, "ble on")) {
        sd_ble_start(g_node_state.node_name, 123456u, NULL, 0u, 0u);
        g_ble_ota_until = 0xFFFFFFFFu;
        rep_serial_reply_str("OK BLE ON  PIN: 123456");
        return;
    }
    if (rep_eq_str(line, len, "ble off")) {
        g_ble_ota_until = 0u;
        sd_ble_stop();
        rep_serial_reply_str("OK BLE OFF");
        return;
    }
    if (rep_eq_str(line, len, "ble status")) {
        if (g_ble_ota_until == 0u) rep_serial_reply_str("> ble=off");
        else if (sd_ble_is_connected()) rep_serial_reply_str("> ble=on (connected) pin=123456");
        else rep_serial_reply_str("> ble=on (advertising) pin=123456");
        return;
    }
    if (len == 10u && rep_has_pfx(line, len, "fw c")) {
        mc_fwstate_confirm(g_fw_st);
        rep_serial_reply_str("OK FW CONFIRM");
        return;
    }

    u32 n = 0u;
    if (g_node_state.role == MC_ADV_TYPE_ROOM ||
        rep_has_pfx(line, len, "room.") || rep_has_pfx(line, len, "room ")) {
        const u8 *arg = rep_has_pfx(line, len, "room ") ? (line + 5) : line;
        u32 alen = rep_has_pfx(line, len, "room ") ? (len - 5u) : len;
        n = mc_room_cli(g_room_state, g_node_state.rtc_sec, arg, alen, g_cli_resp, (u32)(sizeof(g_cli_resp) - 4u));
    }
    if (n == 0u) n = mc_repeater_cli(&g_node_state, line, len, g_cli_resp, (u32)(sizeof(g_cli_resp) - 4u));
    if (n > 0u) {
        rep_serial_reply(g_cli_resp, n);
    }

#else /* ARCH_RV32 or ARCH_XTENSA */
#if defined(ARCH_XTENSA)
    /* Raw binary OTA/MCRS/BLE PDUs sent on serial line */
    if (line[0] >= REQ_TYPE_OTA_BEGIN && line[0] <= REQ_TYPE_OTA_MANIFEST) {
        u32 n = mc_ota_handle_req(g_ota_sess, line[0], line + 1, len - 1u, g_cli_resp, 256u);
        if (n > 0u) hal_serial_write(g_cli_resp, n);
        return;
    }
    if (line[0] == MCRS_OPCODE && len >= 2u && line[1] < 0x05u) {
        u32 n = mc_mcrs_handle_cmd(&g_node_state, line, len, g_cli_resp, 256u);
        if (n > 0u) hal_serial_write(g_cli_resp, n);
        return;
    }
    if (g_ble_active != 0u && line[0] == 0x04u) {
        rep_set_ota_src("BLE");
        u32 n = mc_ble_handle_att(&g_ble_host, line + 1, len - 1u, g_cli_resp, 256u);
        if (n > 0u) hal_serial_write(g_cli_resp, n);
        return;
    }
    if (g_ble_active != 0u && line[0] == 0x06u) {
        u32 n = mc_ble_handle_smp(&g_ble_host, now_ms, line + 1, len - 1u, g_cli_resp, 256u);
        if (n > 0u) hal_serial_write(g_cli_resp, n);
        return;
    }
#endif

    if (rep_has_pfx(line, len, "ble diag")) {
        rep_cmd_ble_diag();
        return;
    }
    if (rep_has_pfx(line, len, "fw ble open")) {
        hal_ble_start(g_node_state.node_name, 0u, NULL, 0u, 1u);
        g_ble_active = 1u;
        g_ble_ota_until = now_ms + 300000u;
        rep_serial_reply_str("OK - BLE OTA window active");
        return;
    }
    if (rep_has_pfx(line, len, "fw ble stop")) {
        hal_ble_stop();
        g_ble_active = 0u;
        g_ble_ota_until = 0u;
        rep_serial_reply_str("OK - BLE stopped");
        return;
    }
    if (rep_has_pfx(line, len, "fw ble")) {
        hal_ble_start(g_node_state.node_name, 123456u, NULL, 0u, 1u);
        g_ble_active = 1u;
        g_ble_ota_until = now_ms + 300000u;
        rep_serial_reply_str("OK - BLE OTA window active");
        return;
    }
#if defined(ARCH_RV32)
    if (rep_has_pfx(line, len, "fw pull")) {
        rep_ota_plan_and_backoff();
        rep_serial_reply_str("> OTA plan & backoff ready");
        return;
    }
    if (rep_has_pfx(line, len, "uplink")) {
        g_uplink_en = 1u;
        rep_uplink_emit();
        rep_serial_reply_str("> Uplink frame encoded");
        return;
    }
#endif

    u32 n = 0u;
    if (rep_has_pfx(line, len, "room.") || rep_has_pfx(line, len, "room ")) {
        const u8 *arg = rep_has_pfx(line, len, "room ") ? (line + 5) : line;
        u32 alen = rep_has_pfx(line, len, "room ") ? (len - 5u) : len;
#if defined(ARCH_RV32)
        n = mc_room_cli(g_room_state, arg, alen, g_cli_resp, (u32)(sizeof(g_cli_resp) - 4u));
#else
        n = mc_room_cli(g_room_state, g_node_state.rtc_sec, arg, alen, g_cli_resp, (u32)(sizeof(g_cli_resp) - 4u));
#endif
    }
    if (n == 0u) n = mc_wifi_rt_cli(line, len, now_ms, g_cli_resp, (u32)(sizeof(g_cli_resp) - 4u));
    if (n == 0u) n = mc_repeater_cli(&g_node_state, line, len, g_cli_resp, (u32)(sizeof(g_cli_resp) - 4u));
    if (n > 0u) {
        rep_serial_reply(g_cli_resp, n);
#if defined(ARCH_XTENSA)
        if (n >= 10u && g_cli_resp[0] == 'O' && g_cli_resp[5] == 'A') {
            g_adv_sent_boot = 1u;
            g_adv_last_ms = now_ms;
            rep_send_advert(0u);
        }
#endif
    }
#endif
}

/* ============================================================================
 * Serial Console Poll (Multiplexed '<' Binary Frame + Text CLI / NMEA)
 * ============================================================================ */
static void rep_poll_serial(u32 now_ms) {
    for (;;) {
        i32 ch = hal_serial_read_byte();
        if (ch < 0) {
            /* PR #60: reset stalled partial binary frame after 400 ms idle */
            if (g_frm_state != 0u && (now_ms - g_frm_last_ms) >= 400u) {
                g_frm_state = 0u;
            }
            return;
        }
        u8 b = (u8)ch;
        mc_powersave_note_activity(now_ms, 2000u);
        if (g_net_reboot_at_ms != 0u) {
            u32 dl = now_ms + 3000u;
            g_net_reboot_at_ms = (dl != 0u) ? dl : 1u;
        }
        g_frm_last_ms = now_ms;

        if (g_frm_state != 0u) {
            if (g_frm_state == 1u) {
                g_frm_in[1] = b;
                g_frm_need = b;
                g_frm_state = 2u;
            } else if (g_frm_state == 2u) {
                g_frm_in[2] = b;
                g_frm_need |= ((u32)b << 8);
                if (g_frm_need == 0u) {
                    g_frm_state = 0u;
                } else if (g_frm_need > COMP_MAX_FRAME_SIZE) {
                    /* PR #56: discard complete oversized payload */
                    g_frm_state = 4u;
                } else {
                    g_frm_pos = 3u;
                    g_frm_state = 3u;
                }
            } else if (g_frm_state == 4u) {
                if (--g_frm_need == 0u) {
                    g_frm_state = 0u;
                }
            } else {
                g_frm_in[g_frm_pos++] = b;
                if (g_frm_pos >= g_frm_need + 3u) {
                    u32 need = g_frm_need;
                    g_frm_state = 0u;
#if defined(ARCH_ARM)
                    g_rptr_reply_link = 0u;
#endif
                    rep_dispatch_bin_frame(need, now_ms);
                    return;
                }
            }
            continue;
        }

        if (g_cli_len == 0u && b == COMP_FRAME_IN) {
            g_frm_in[0] = b;
            g_frm_state = 1u;
            continue;
        }

        if (b == '\r' || b == '\n') {
            u32 n = g_cli_len;
            g_cli_len = 0u;
            if (n > 0u) {
                rep_exec_cli_line(n, now_ms);
                return;
            }
            continue;
        }
        if (g_cli_len < 190u) {
            g_cli_line[g_cli_len++] = b;
        }
    }
}

/* ============================================================================
 * LoRa Radio RX Pipeline
 * ============================================================================ */
static void rep_poll_radio_rx(u32 now_ms) {
#if defined(ARCH_XTENSA) || defined(ARCH_RV32)
    u32 (*irq_fn)(void) = (u32 (*)(void))mc_weak_ptr(hal_radio_irq);
    if (irq_fn && irq_fn() == 0u) {
        if ((now_ms - g_last_rf_ms) < 200u) return;
        g_last_rf_ms = now_ms;
    }
#endif

    i8 snr = 0;
    u8 rssi = 0;
    i32 n = rep_radio_poll_rx(g_radio_buf, 255u, &snr, &rssi);
    if (n == -1 || n == -2) {
        mc_stats_note_rx_err(&g_node_state);
        mc_rptr_log_rx_err(rep_tx_log_cb, n);
        return;
    }
    if (n <= 0) return;
    u32 raw_len = (u32)n;

    mc_powersave_note_activity(now_ms, 1500u);
    i16 rssi_dbm = (rssi != 0u) ? (i16)(-(i32)rssi) : 0;
    u32 rx_air = mc_radio_airtime_ms(&g_node_state.radio, raw_len);
    mc_stats_note_rx_radio(rssi_dbm, snr, rx_air);
    {
        i16 *lr = (i16 *)mc_weak_ptr((void *)&g_ui_last_rssi);
        if (lr && rssi_dbm < 0) *lr = rssi_dbm;
    }

    /* Unwrap ESP-NOW bridge or parse LoRa packet */
    u32 parsed = 0u;
#if defined(ARCH_XTENSA)
    if (raw_len >= 2u && g_radio_buf[0] == 0xC0u && g_radio_buf[1] == 0x3Eu) {
        parsed = mc_bridge_unwrap(g_bridge, g_radio_buf, raw_len, &g_pkt);
    } else
#endif
    {
        parsed = mc_packet_parse(g_radio_buf, raw_len, &g_pkt);
#if !defined(ARCH_ARM)
        if (parsed) {
            u32 meta = ((u32)rssi << 8) | (u8)snr;
            mc_wifi_rt_mqtt_push(g_radio_buf, raw_len, meta);
        }
#endif
    }
    if (!parsed) {
        mc_stats_note_rx_err(&g_node_state);
        mc_rptr_log_rx_err(rep_tx_log_cb, -3);
        return;
    }

    g_pkt.snr = snr;
    g_pkt.rssi = rssi;
    mc_rptr_log_rx(rep_tx_log_cb, &g_pkt, raw_len, rssi_dbm);

    /* PR #2670: check for downstream echo to cancel queued DIRECT/TRACE resend
     * BEFORE mc_mesh_route_rx() drops duplicates via seen/ack_dedup tables. */
    if (mc_txq_cancel_on_rx(&g_txq, &g_node_state, &g_pkt, rep_tx_log_cb) == 2u) {
        return;
    }
    u8 rx_hash8[MC_MAX_HASH_SIZE];
    mc_mesh_dedup_hash(&g_pkt, rx_hash8);
    u8 orig_plen = g_pkt.path_len;
    u32 route_act = mc_mesh_route_rx(&g_node_state, &g_pkt);
    if (route_act == ROUTE_DROP) return;
    u8 fwd_plen = g_pkt.path_len;
    g_pkt.path_len = orig_plen;

    /* PR #2670: first-seen ACK heard straight from destination (0-hop flood/direct)
     * or returning through us as direct next hop cancels oldest final-hop resend. */
    {
        u8 rx_pt = (u8)((g_pkt.header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
        if (rx_pt == MC_PT_ACK && g_pkt.payload_len >= 4u) {
            if ((orig_plen & MC_PATH_HASH_COUNT_MASK) == 0u || route_act == ROUTE_FORWARD_DIRECT) {
                mc_txq_cancel_final_hop_ack(&g_txq, rep_tx_log_cb);
            }
        }
    }

    /* 1. Signed Network Time Sync */
    {
        u32 prev_rtc = g_node_state.rtc_sec;
        mc_timesync_rx_packet(&g_node_state, &g_pkt);
        if (g_node_state.rtc_sec != prev_rtc) {
            g_node_state.flags |= 0x0800u;
        }
    }

    /* 2. RV32 local Phase 2 filters (ACK / auth throttle / LoRa OTA / RM room post) */
#if defined(ARCH_RV32)
    {
        u8 pt = (u8)((g_pkt.header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
        if (pt == MC_PT_ACK && g_pkt.payload_len >= 4u) {
            mc_room_ack(g_room_state, mc_rd_le32(g_pkt.payload));
        } else if (pt == MC_PT_ANON_REQ || pt == MC_PT_REQ) {
            if (mc_pass_throttle_check(&g_node_state, now_ms, 0u) == 0u) return;
        } else if (pt == MC_PT_RAW_CUSTOM && g_pkt.payload_len >= 3u) {
            /* H1: Raw unauthenticated LoRa OTA is disabled; OTA over LoRa requires
             * authenticated ADMIN MC_PT_REQ (with pinned root) or signed fwpull. */
            if (g_pkt.payload[0] == 'R' && g_pkt.payload[1] == 'M') {
                if (mc_room_handle_post(g_room_state, g_node_state.pub_key, g_node_state.rtc_sec,
                                        g_pkt.payload + 2, (u32)g_pkt.payload_len - 2u) != 0u) {
                    mc_room_push_next(g_room_state, 0u, g_frm_out, 256u);
                }
                return;
            }
        }
    }
#endif

    /* 3. Autonomous Mesh Firmware Puller (0x1C/0x1D direct response) */
    if (mc_fwpull_rx_response(&g_node_state, g_ota_sess, &g_pkt, now_ms) != 0u) {
        return;
    }

    /* 3b. Over-the-Air Admin Login, CLI, Status/Telemetry/MCRS REQ & Node Discover */
    g_reply_pkt.payload_len = 0u;
    g_ack_pkt.payload_len = 0u;
    if (mc_repeater_rx_admin_pkt(&g_node_state, &g_pkt, &g_reply_pkt, &g_ack_pkt) != 0u) {
        if (g_ack_pkt.payload_len != 0u) {
            u8 aq_flags = (u8)(MC_TXQ_FLAG_CHECK_DUTY | MC_TXQ_FLAG_CHECK_CAD);
            u8 ar = g_ack_pkt.header & MC_PH_ROUTE_MASK;
            if (ar == MC_ROUTE_DIRECT || ar == MC_ROUTE_TRANSPORT_DIRECT) {
                mc_txq_enqueue_direct_ack(&g_txq, &g_node_state, &g_ack_pkt, NULL,
                                          now_ms, 200u, aq_flags, rep_tx_log_cb);
            } else {
                mc_txq_enqueue(&g_txq, &g_node_state, &g_ack_pkt, NULL,
                               now_ms, 200u, aq_flags, rep_tx_log_cb);
            }
            g_ack_pkt.payload_len = 0u;
        }
        if (g_reply_pkt.payload_len != 0u) {
#if defined(ARCH_ARM)
            hal_delay_ms(300u);
#else
            if (g_esp_sim_flash_ptr == 0u) hal_delay_ms(300u);
#endif
            rep_tx_packet_raw(&g_reply_pkt, 1u, 1u);
            g_reply_pkt.payload_len = 0u;
#if !defined(ARCH_ARM)
#if defined(ARCH_XTENSA)
            rep_refresh_ui(now_ms);
#endif
            return;
#endif
        }
    }

    /* 4. Local Room / ACK / Bridge handling */
#if defined(ARCH_ARM)
    if (route_act == ROUTE_LOCAL) {
        u8 pt = (u8)((g_pkt.header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
        if (pt == MC_PT_TXT_MSG) {
            if (mc_pass_throttle_check(&g_node_state, now_ms, 0u) != 0u && g_pkt.payload_len >= 2u) {
                mc_room_handle_post(g_room_state, g_node_state.pub_key, g_node_state.rtc_sec,
                                    g_pkt.payload, g_pkt.payload_len);
            }
        } else if (pt == MC_PT_ACK && g_pkt.payload_len >= 4u) {
            mc_room_ack_push(g_room_state, mc_rd_le32(g_pkt.payload));
        } else if (pt == MC_PT_RAW_CUSTOM) {
            if (mc_bridge_unwrap(&g_node_state.seen, NULL, 0u,
                                 g_pkt.payload, g_pkt.payload_len, &g_reply_pkt) == 1u) {
                mc_bridge_wrap(&g_node_state.seen, NULL, 0u, &g_reply_pkt, g_telem_buf);
            }
        }
        return;
    }
#elif defined(ARCH_XTENSA)
    {
        u8 pt = (u8)((g_pkt.header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
        if (pt == MC_PT_TXT_MSG && mc_pass_throttle_check(&g_node_state, now_ms, 0u) != 0u) {
            mc_room_handle_post(g_room_state, g_node_state.pub_key, g_node_state.rtc_sec,
                                g_pkt.payload, g_pkt.payload_len);
        }
    }
#endif

    /* 5. Flood / Direct Forwarding (txdelay/direct.txdelay + CAD retry queue) */
    g_pkt.path_len = fwd_plen;
    if (route_act >= ROUTE_FORWARD_FLOOD) {
#if defined(ARCH_RV32)
        if (g_cli_prefs.dyncr) mc_radio_dynamic_cr(&g_node_state.radio, g_pkt.snr);
        if (g_bridge_en != 0u) mc_bridge_wrap(g_bridge, &g_pkt, g_frm_out, 250u);
#elif defined(ARCH_XTENSA)
        mc_bridge_wrap(g_bridge, &g_pkt, g_telem_buf, 256u);
        if (g_cli_prefs.dyncr) mc_radio_dynamic_cr(&g_node_state.radio, snr);
#else
        if (g_cli_prefs.dyncr) mc_radio_dynamic_cr(&g_node_state.radio, g_pkt.snr);
#endif
        u32 delay_ms = mc_txq_calc_delay_ms(&g_node_state, &g_pkt, route_act, raw_len + 4u);
        u8 qflags = (u8)(MC_TXQ_FLAG_FWD | MC_TXQ_FLAG_CHECK_DUTY | MC_TXQ_FLAG_CHECK_CAD);
        u8 fwd_pt = (u8)((g_pkt.header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
        if (route_act == ROUTE_FORWARD_DIRECT) {
            /* PR #2670: final relay hop of TXT_MSG gets 1 ACK-cancellable resend */
            if (fwd_pt == MC_PT_TXT_MSG &&
                (orig_plen & MC_PATH_HASH_COUNT_MASK) == 1u &&
                (fwd_plen & MC_PATH_HASH_COUNT_MASK) == 0u) {
                qflags |= MC_TXQ_FLAG_FINAL_HOP;
            }
        } else if (route_act == ROUTE_FORWARD_TRACE) {
            /* PR #2670: terminal TRACE forward sends once via normal gate, no retry */
            if (g_pkt.payload_len >= 9u) {
                u32 sz = (u32)(g_pkt.payload[8] & 3u);
                u32 avail = (u32)g_pkt.payload_len - 9u;
                if (((u32)fwd_plen << sz) >= avail) {
                    qflags |= MC_TXQ_FLAG_NO_RETRY;
                }
            }
        }
        if (route_act == ROUTE_FORWARD_DIRECT &&
            (fwd_pt == MC_PT_ACK || fwd_pt == MC_PT_MULTIPART)) {
            mc_txq_enqueue_direct_ack(&g_txq, &g_node_state, &g_pkt, rx_hash8,
                                      now_ms, delay_ms, qflags, rep_tx_log_cb);
        } else {
            mc_txq_enqueue(&g_txq, &g_node_state, &g_pkt, rx_hash8,
                           now_ms, delay_ms, qflags, rep_tx_log_cb);
        }
        if (delay_ms == 0u) {
            mc_txq_poll(&g_txq, &g_node_state, now_ms, g_duty_st, &g_rep_tx_ops);
        }
    }

#if defined(ARCH_XTENSA)
    rep_refresh_ui(now_ms);
#endif
}

/* ============================================================================
 * Button & Power-Saving Idle Sleep
 * ============================================================================ */
static void rep_poll_button(u32 now_ms) {
#if defined(ARCH_ARM)
    i32 ev = app_poll_button(board_config, g_ui_btn, g_ui_st, now_ms);
    if (ev == 0) return;
    mc_powersave_note_activity(now_ms, 3000u);
    if (ev > 0) {
        u32 act = mc_ui_handle_intent(g_ui_st, (u32)ev, MC_ADV_TYPE_REPEATER, now_ms);
        if (act == 1u) {
            g_node_state.flags |= NODE_FLAG_POWEROFF;
        } else if (act == 5u) {
            sd_ble_start(g_node_state.node_name, 123456u, NULL, 0u, 1u);
            g_ble_ota_until = now_ms + 300000u;
        }
    }
    rep_refresh_ui(now_ms);
#elif defined(ARCH_RV32)
    u32 ev = app_poll_button(g_ui_st, now_ms);
    if (ev != 0u) {
        mc_powersave_note_activity(now_ms, 3000u);
        if (ev == 3u && g_ui_st[21] == 0u) {
            g_node_state.flags |= NODE_FLAG_POWEROFF;
        }
        rep_refresh_ui(now_ms);
    }
#else /* ARCH_XTENSA */
    i32 ev = app_poll_button(g_ui_st, now_ms);
    if (ev != 0) {
        mc_powersave_note_activity(now_ms, 3000u);
        if (ev > 0) {
            u32 act = mc_rd_le32(g_ui_st + 44u); /* UI_OFF_ACTION */
            if (act == 0x21u) {
                mc_wr_le32(g_ui_st + 44u, 0u);
                g_node_state.flags |= NODE_FLAG_POWEROFF;
            } else if (act == 0x25u) {
                mc_wr_le32(g_ui_st + 44u, 0u);
                hal_ble_start(g_node_state.node_name, 123456u, NULL, 0u, 1u);
                g_ble_active = 1u;
                g_ble_ota_until = now_ms + 300000u;
            }
        }
        rep_refresh_ui(now_ms);
        return;
    }
    if (g_rptr_screen_dirty != 0u || (now_ms - g_last_ui_ms) >= 1000u) {
        g_last_ui_ms = now_ms;
        rep_refresh_ui(now_ms);
    }
#endif
}

static void rep_idle_sleep(u32 now_ms, u32 active_net) {
    u32 ps_on = (g_node_state.flags & NODE_FLAG_POWERSAVING) != 0u;
    u32 busy = (g_cli_len != 0u) || (g_frm_state != 0u) || (g_ui_ota_state != 0u)
             || (g_txq.count != 0u) || (g_net_reboot_at_ms != 0u);
    PowerSaveState *ps = (PowerSaveState *)mc_weak_ptr(&g_ps_state);
    if (ps && (i32)(now_ms - ps->awake_until_ms) < 0) busy = 1u;

#if defined(ARCH_ARM)
    (void)active_net;
    if (ps_on && !busy) {
        u32 ms = 1000u;
        if ((sd_usbregstatus_get() & 1u) == 0u && sd_ble_is_connected() == 0u) {
            u32 lit = mc_rd_le32(g_ui_st + 8u);
            if (board_config[BCFG_DISP_TYPE] >= 4u || g_ui_st[16] != 0u
                || lit == 0u || (i32)(now_ms - lit) >= 0) {
                ms = 2000u;
            }
        }
        hal_btn_wake_arm(1u);
        u32 slept = hal_sleep_wfe_ms(ms);
        hal_btn_wake_arm(0u);
        mc_powersave_record(slept, hal_millis());
    } else {
        hal_sleep_wfe();
    }
#elif defined(ARCH_RV32)
    (void)active_net;
    if (g_cli_len != 0u || g_frm_state != 0u) return;
    if (!ps_on) {
        hal_idle_sleep_ms(hal_ble_is_connected() ? 2u : 10u);
        return;
    }
    if (busy) {
        hal_idle_sleep_ms(2u);
        return;
    }
    u32 *wifi_up = (u32 *)mc_weak_ptr(&g_c6_wifi_up);
    if (wifi_up && *wifi_up != 0u) {
        hal_idle_sleep_ms(5u);
        return;
    }
    u32 *ble_up = (u32 *)mc_weak_ptr(&g_c6_ble_up);
    if (ble_up && *ble_up != 0u) {
        u32 slept = hal_idle_sleep_ms(hal_ble_is_connected() ? 15u : 100u);
        if (slept > 0u) mc_powersave_record(slept, hal_millis());
        return;
    }
    u32 dur = hal_usb_host_active() ? 250u : 1000u;
    hal_cpu_set_xtal20();
    u32 slept = hal_idle_sleep_ms(dur);
    hal_cpu_set_pll160();
    if (slept > 0u) mc_powersave_record(slept, hal_millis());
#else /* ARCH_XTENSA */
    if (active_net) return;
    u32 (*wifi_awake)(void) = (u32 (*)(void))mc_weak_ptr(mc_wifi_rt_is_awake);
    if (!busy) {
        if (g_ui_st[4] != 0u || g_ui_st[6] != 0u) busy = 1u;
        if (wifi_awake && wifi_awake() != 0u) busy = 1u;
    }
    if (!ps_on || busy) {
        hal_idle_ms((wifi_awake && wifi_awake() != 0u) ? 2u : 20u);
        return;
    }
    u32 *ble_run = (u32 *)mc_weak_ptr(&g_s3_ble_running);
    if (ble_run && *ble_run != 0u) {
        u32 slept = hal_idle_sleep_ms(hal_ble_is_connected() ? 15u : 100u);
        if (slept > 0u) mc_powersave_record(slept, hal_millis());
        return;
    }
    u32 dur = hal_usb_host_active() ? 250u : ((now_ms < 120000u) ? 1000u : 2000u);
    hal_cpu_set_xtal10();
    u32 slept = hal_idle_sleep_ms(dur);
    hal_cpu_set_xtal40();
    if (slept > 0u) mc_powersave_record(slept, hal_millis());
#endif
}

/* ============================================================================
 * Boot Initialization
 * ============================================================================ */
#if defined(ARCH_ARM)
static void rep_boot_init(void) {
    memset(&g_node_state, 0, sizeof(g_node_state));
    g_node_state.advert_loc_policy = ADVERT_LOC_PREFS; /* meshcore-rs default */
    u8 bid = board_config[BCFG_BOARD_ID];
    g_node_state.board_id = bid;
    g_node_state.role = MC_ADV_TYPE_REPEATER;
    g_node_state.max_hops = 64u;
    g_node_state.tx_delay_factor = 10u;
    g_node_state.flags = 1u; /* repeat_enabled */
    g_node_state.rtc_sec = 1700000000u;

    g_node_state.radio.freq_hz = DEFAULT_FREQ_HZ;
    g_node_state.radio.bw_hz = DEFAULT_BW_HZ;
    g_node_state.radio.sf = DEFAULT_SF;
    g_node_state.radio.cr = DEFAULT_CR;
    g_node_state.radio.tx_power = (i8)board_config[BCFG_TX_POWER];
    g_node_state.radio.flags = board_config[BCFG_RADIO_FLAGS];
    g_node_state.radio.preamble_len = 32u;
    g_node_state.radio.sync_word_hi = 0x14u;
    g_node_state.radio.sync_word_lo = 0x24u;
    mc_cli_prefs_ensure_init();
    g_cli_prefs.rx_boosted_gain = (g_node_state.radio.flags & 0x01u) ? 1u : 0u;
    mc_txq_init(&g_txq);
    mc_txq_set_resend_busy_cb(&g_txq, rep_tx_resend_busy_cb);
    memset(&g_persist_retry, 0, sizeof(g_persist_retry));

    rep_strlcpy(g_node_state.node_name, "ommesh-fw", sizeof(g_node_state.node_name));
    rep_strlcpy(g_node_state.admin_pass, "password", sizeof(g_node_state.admin_pass));

    hal_serial_init();

    u32 flash_base = mc_rd_le32(board_config + BCFG_FLASH_ADDR);
    mc_wr_le32(g_app_flash_ops + 16u, flash_base);

    u32 rec_addr  = (bid == BOARD_TECHO) ? 0x011FF000u : 0x000D9000u;
    u32 trial_sec = (bid == BOARD_TECHO) ? 0x01008000u : 0x000E2000u;
    u32 mcrs_base = (bid == BOARD_TECHO) ? 0x01000000u : 0x000DA000u;

    if (rec_addr != 0u) {
        u8 tmp4[4];
        _app_fl_read(NULL, rec_addr, tmp4, 4u);
        if (mc_rd_le32(tmp4) != 0xFFFFFFFFu) {
            _app_fl_erase(NULL, rec_addr, OTA_SECTOR_SIZE);
        }
    }

    u32 rb_hit = 0u;
    i32 tlen = mc_storage_load_pair_safe(g_app_flash_ops, trial_sec, trial_sec + 0x1000u, g_plan_buf, 256u);
    if (tlen >= 1 && g_plan_buf[0] < 0xFEu) {
        if (g_plan_buf[0] >= 3u) {
            g_rptr_trial = 2u;
            rb_hit = 1u;
        } else {
            g_plan_buf[0]++;
            u32 wlen = (tlen < 3) ? 3u : (u32)tlen;
            mc_storage_save_pair_safe(g_app_flash_ops, trial_sec, trial_sec + 0x1000u, g_plan_buf, wlen);
            g_fw_st[0] = 1u;
        }
    }
    if (!rb_hit) g_rptr_trial = mc_fwstate_boot_trial(g_fw_st);
    if (g_rptr_trial == 2u) {
        mc_crash_record(NULL, CRASH_OTA_ROLLBACK, (u32)(uintptr_t)&rep_boot_init, 0u, 0u, 0u, 0u);
        if (bid == BOARD_TECHO) {
            app_techo_rollback();
        }
    }
    u32 clen = mc_crash_format(NULL, g_cli_resp, 128u);
    if (clen > 0u) hal_serial_write(g_cli_resp, clen);
    mc_fault_marker_report();

    mc_ota_init(g_ota_sess, &g_app_ota_vt, (void *)(uintptr_t)board_config);
    mc_fwpull_next_backoff_ms(0u, 0u);

    u32 loaded = mc_repeater_load_mcrs_flash(&g_node_state, (const FlashOps *)g_app_flash_ops, mcrs_base, g_plan_buf);
    if (g_cli_prefs.hosted_room != 0u) {
        g_node_state.role   = MC_ADV_TYPE_ROOM;
        g_node_state.flags |= 0x0004u;
    }
    g_rptr_ota_policy.board_id = g_ota_sess[58];
    *(const void **)(g_ota_sess + 8u) = &g_rptr_ota_policy;

    if (loaded != 1u) {
        u8 id_buf[96];
        if (mc_log_read_latest(g_app_flash_ops, id_buf, 96u) == 96) {
            memcpy(g_node_state.pub_key, id_buf, 32u);
            memcpy(g_node_state.prv_key, id_buf + 32u, 64u);
        } else {
            if (mc_lfs_read_upstream_key((const u8 *)(uintptr_t)LFS_UPSTREAM_ADDR,
                                         LFS_UPSTREAM_SIZE,
                                         g_node_state.pub_key, g_node_state.prv_key) != 1u) {
                u8 seed[MC_SEED_SIZE];
                hal_rng_fill(seed, MC_SEED_SIZE);
                mc_ed25519_from_seed(seed, g_node_state.prv_key, g_node_state.pub_key);
            }
        }
        if (g_nrf_sim_flash_ptr == 0u && mcrs_base != 0u) {
            mc_repeater_save_identity(&g_node_state, (const FlashOps *)g_app_flash_ops, mcrs_base);
        }
    }

    mc_room_add_sub(g_room_state, g_node_state.pub_key, 1u);

    u8 rnd[8];
    hal_rng_fill(rnd, 8u);
    mc_ble_init(&g_ble_host, g_node_state.pub_key, mc_umod32(mc_rd_le32(rnd), 1000000u));
    hal_rng_fill((u8 *)&g_ble_host.prng_state, 4u);
    if (g_ble_host.prng_state == 0u) g_ble_host.prng_state = 1u;
    mc_ble_find_bond(&g_ble_host, 1u, g_node_state.pub_key);

    g_node_state.batt_mv = (u16)hal_read_batt_mv();
#if defined(ARCH_XTENSA)
    if (g_esp_sim_flash_ptr == 0u) {
        u32 (*wlb)(void) = (u32 (*)(void))mc_weak_ptr((void *)hal_woke_from_low_batt);
        u32 (*dslp)(u32) = (u32 (*)(u32))mc_weak_ptr((void *)hal_deep_sleep_sec);
        if (wlb && dslp && wlb() != 0u &&
            mc_batt_resume_should_sleep(g_node_state.batt_mv, rep_is_ext_powered()) != 0u) {
            dslp((u32)g_cli_prefs.batt_sleep_min * 60u);
        }
    }
#endif
    i32 t0 = hal_read_temp_dC();
    if (t0 != (i32)MC_TEMP_INVALID) {
        g_node_state.temp_dc = (i16)t0;
        g_node_state.temp_valid = 1u;
    }

    hal_display_init();
    void (*sinit)(NodeState *) = (void (*)(NodeState *))mc_weak_ptr(hal_sensors_init);
    if (sinit) sinit(&g_node_state);
    hal_display_status((const u8 *)"MeshCore Rptr", 13u);
    g_ui_ota_prompt_en = 0u;
    g_rptr_screen_dirty = 1u;
    rep_refresh_ui(hal_millis());
    rep_serial_puts(OMMESH_FW_VER " Repeater\r\n");

    if (rep_radio_init(&g_node_state.radio) == 0u && g_rptr_trial == 1u) {
        mc_fwstate_confirm(g_fw_st);
        i32 tl = mc_storage_load_pair_safe(g_app_flash_ops, trial_sec, trial_sec + 0x1000u, g_plan_buf, 256u);
        if (tl < 3) {
            g_plan_buf[1] = 0u;
            g_plan_buf[2] = 0u;
            tl = 3;
        }
        g_plan_buf[0] = 0xFFu;
        mc_storage_save_pair_safe(g_app_flash_ops, trial_sec, trial_sec + 0x1000u, g_plan_buf, (u32)tl);
    }
    rep_radio_set_rx();
    rep_send_advert(0u);

    if (sd_ble_start(g_node_state.node_name, 123456u, NULL, 0u, 0u) != 0u) {
        g_ble_ota_until = 0xFFFFFFFFu;
    }

    u32 now = hal_millis();
    g_last_sec_ms = now;
    g_last_adv_ms = now;
    g_last_batt_ms = now;
    g_batt_low_streak = 0u;
    g_low_batt_sleep_req = 0u;
    mc_fwpull_init(now, 1u);
    {
        u8 has_rb = (bid == BOARD_TECHO) ? 1u : 0u;
        u8 outc   = (g_rptr_trial == 2u) ? (u8)FWP_BOOT_ROLLED_BACK
                  : (g_rptr_trial == 1u) ? (u8)FWP_BOOT_UPDATED
                                         : (u8)FWP_BOOT_NORMAL;
        mc_fwpull_set_boot_outcome(outc, has_rb);
    }
    {
        u8 br_act = g_ps_state.bridge_active;
        mc_powersave_init(now);
        g_ps_state.bridge_active = br_act;
    }
}

#else /* ARCH_RV32 or ARCH_XTENSA */

static void rep_boot_init(void) {
    memset(&g_node_state, 0, sizeof(g_node_state));
    g_node_state.advert_loc_policy = ADVERT_LOC_PREFS; /* meshcore-rs default */

#if defined(ARCH_RV32)
    rep_strlcpy(g_node_state.node_name, "XIAO-C6-Rptr", sizeof(g_node_state.node_name));
    g_node_state.board_id = BOARD_XIAO_C6;
    g_node_state.radio.tx_power = 22;
    g_node_state.radio.flags = 0x01u;
    g_node_state.radio.sync_word_hi = 0x12u;
    g_node_state.radio.sync_word_lo = 0x00u;
    g_node_state.tx_delay_factor = 10u;
    g_node_state.flags = (u16)(1u | NODE_FLAG_ADVERT);
#else /* ARCH_XTENSA */
    const char *bname = *(const char * const *)(g_board_cfg + BCFG_OFF_NAME_PTR);
    rep_strlcpy(g_node_state.node_name, bname ? bname : "ESP32S3-Rptr", sizeof(g_node_state.node_name));
    g_node_state.board_id = g_board_cfg[BCFG_OFF_BOARD_ID];
    g_node_state.radio.tx_power = (i8)g_board_cfg[BCFG_OFF_TX_DBM];
    g_node_state.radio.flags = g_board_cfg[BCFG_OFF_RADIO_FLAGS];
    g_node_state.radio.sync_word_hi = 0x14u;
    g_node_state.radio.sync_word_lo = 0x24u;
    g_node_state.flags = 1u;
#endif
    rep_strlcpy(g_node_state.admin_pass, "password", sizeof(g_node_state.admin_pass));
    g_node_state.radio.freq_hz = DEFAULT_FREQ_HZ;
    g_node_state.radio.bw_hz = DEFAULT_BW_HZ;
    g_node_state.radio.sf = DEFAULT_SF;
    g_node_state.radio.cr = DEFAULT_CR;
    g_node_state.radio.preamble_len = 32u;
    g_node_state.role = MC_ADV_TYPE_REPEATER;
    g_node_state.max_hops = RPTR_MAX_FLOOD_HOPS;
    g_node_state.rtc_sec = 1735689600u;
    mc_cli_prefs_ensure_init();
    g_cli_prefs.rx_boosted_gain = (g_node_state.radio.flags & 0x01u) ? 1u : 0u;
    mc_txq_init(&g_txq);
    mc_txq_set_resend_busy_cb(&g_txq, rep_tx_resend_busy_cb);
    memset(&g_persist_retry, 0, sizeof(g_persist_retry));
#if defined(ARCH_RV32)
    g_last_adv_ms = hal_millis();
#endif

    /* Trial rollback FSM + ESP32 otadata */
    hal_esp_ota_init();
    u32 esp_trial = hal_esp_ota_boot_trial();
#if defined(ARCH_XTENSA)
    g_xt_esp_trial = esp_trial;
#endif
    if (esp_trial == 2u) {
#if defined(ARCH_RV32)
        mc_crash_record(g_crash_log, CRASH_OTA_ROLLBACK, 0u, 0u, 2u);
#else
        mc_crash_record(g_crash_log, CRASH_OTA_ROLLBACK, 0u, 0u, 2u, 1u);
#endif
    }

    mc_fault_marker_report();

#if defined(ARCH_RV32)
    if (mc_storage_load_pair_safe(&g_app_flash_ops, 0x0000u, 0x1000u, g_fw_st, 16u) <= 0) {
        g_fw_st[0] = 0xFFu;
    }
    g_boot_act = mc_fwstate_boot_trial(g_fw_st);
    if (g_boot_act == 2u) {
        mc_crash_record(g_crash_log, CRASH_OTA_ROLLBACK, 0u, 0u, 2u);
    }
    mc_storage_save_pair_safe(&g_app_flash_ops, 0x0000u, 0x1000u, g_fw_st, 16u);
    u32 cl = mc_crash_format(g_crash_log, g_cli_resp, 256u);
    if (cl > 0u) {
        hal_serial_write(g_cli_resp, cl);
        rep_serial_puts("\r\n");
    }
    mc_ota_init(g_ota_sess, &g_esp_ota_vt, NULL);
    g_ota_sess[145] = MCRS_ROLE_REPEATER;

    u32 loaded = mc_repeater_load_mcrs_flash(&g_node_state, &g_esp_flash_ops, g_esp_mc_base, g_app_ota_slot);
#else
    mc_fwstate_boot_trial(g_fw_st);
    mc_crash_record(g_crash_log, 8u, 0u, 0u, 1u, 28u);
    mc_ota_init(g_ota_sess, &g_esp_ota_vt, NULL);
    g_ota_sess[25] = MCRS_ROLE_REPEATER;

    u32 loaded = mc_repeater_load_mcrs_flash(&g_node_state, &g_esp_flash_ops, g_esp_mc_base, g_nvm_stage);
#endif
    if (g_cli_prefs.hosted_room != 0u) {
        g_node_state.role   = MC_ADV_TYPE_ROOM;
        g_node_state.flags |= 0x0004u;
    }

    u8 seed[MC_SEED_SIZE];
    memset(seed, 0, sizeof(seed));
#if defined(ARCH_RV32)
    memcpy(g_ota_sess + 128u, &g_rptr_ota_policy, 16u);
#else
    memcpy(g_ota_sess + 8u, &g_rptr_ota_policy, 16u);
#endif
    if (loaded == 0u) {
        u32 migrated = 0u;
#if defined(ARCH_RV32)
        migrated = mc_lfs_read_upstream_key(g_app_nvm_flash, NVM_ARENA_SIZE,
                                            g_node_state.pub_key, g_node_state.prv_key);
#else
        if (g_esp_sim_flash_ptr == 0u) {
            migrated = mc_lfs_read_upstream_key((const u8 *)(uintptr_t)0x3C000020u, 1024u,
                                                g_node_state.pub_key, g_node_state.prv_key);
        }
#endif
        if (!migrated) {
            hal_rng_fill(seed, MC_SEED_SIZE);
            mc_ed25519_from_seed(seed, g_node_state.prv_key, g_node_state.pub_key);
        }
        if (g_esp_sim_flash_ptr == 0u && g_esp_mc_base != 0u) {
            mc_repeater_save_identity(&g_node_state, &g_esp_flash_ops, g_esp_mc_base);
        }
    }

    g_node_state.batt_mv = (u16)hal_read_batt_mv();
#if defined(ARCH_XTENSA)
    if (g_esp_sim_flash_ptr == 0u) {
        u32 (*wlb)(void) = (u32 (*)(void))mc_weak_ptr((void *)hal_woke_from_low_batt);
        u32 (*dslp)(u32) = (u32 (*)(u32))mc_weak_ptr((void *)hal_deep_sleep_sec);
        if (wlb && dslp && wlb() != 0u &&
            mc_batt_resume_should_sleep(g_node_state.batt_mv, rep_is_ext_powered()) != 0u) {
            dslp((u32)g_cli_prefs.batt_sleep_min * 60u);
        }
    }
#endif
    i32 t0 = hal_read_temp_dC();
    if (t0 != (i32)MC_TEMP_INVALID) {
        g_node_state.temp_dc = (i16)t0;
        g_node_state.temp_valid = 1u;
    }
    void (*sinit)(NodeState *) = (void (*)(NodeState *))mc_weak_ptr(hal_sensors_init);
    if (sinit) sinit(&g_node_state);

    /* Init radio (up to 3 attempts on Xtensa) */
#if defined(ARCH_RV32)
    rep_serial_puts("\r\n" OMMESH_FW_VER " Repeater (XIAO ESP32-C6 + LR2021)\r\n");
    rep_radio_init(&g_node_state.radio);
#else
    u32 ok_rf = 0u;
    for (u32 tries = 3u; tries > 0u; tries--) {
        if (rep_radio_init(&g_node_state.radio) == 0u) { ok_rf = 1u; break; }
        hal_delay_ms(50u);
    }
    if (!ok_rf) {
        g_node_state.err_count++;
        mc_stats_note_err_event();
    }
#endif

    /* Phase 2 post-init: BLE host, Room, Bridge, Log, UI */
#if defined(ARCH_RV32)
    u8 addr[6];
    memcpy(addr, g_node_state.pub_key, 6u);
    addr[5] |= 0xC0u;
    u8 r4[4];
    hal_rng_fill(r4, 4u);
    mc_ble_init(&g_ble_host, addr, mc_umod32(mc_rd_le32(r4), 1000000u));
    hal_rng_fill((u8 *)&g_ble_host.prng_state, 8u);
    g_ble_host.prng_state |= 1u;
    hal_rng_fill(g_ble_host.local_irk, 16u);

    mc_room_init(g_room_state, seed);
    mc_bridge_init(g_bridge, NULL, 0u);
    mc_mcrs_queue_reset();

    mc_wr_le32(g_log_st + 0u, 0x2000u);
    mc_wr_le32(g_log_st + 4u, 0x4000u);
    mc_log_append_safe(g_log_st, &g_app_flash_ops, g_node_state.pub_key, MC_PUB_KEY_SIZE);

    if (g_boot_act == 1u) {
        mc_fwstate_confirm(g_fw_st);
        mc_storage_save_pair_safe(&g_app_flash_ops, 0x0000u, 0x1000u, g_fw_st, 16u);
    }
    hal_esp_ota_confirm();

    mc_wr_le32(g_ui_st + 8u, UI_SCREEN_TIMEOUT_MS);
    mc_wr_le32(g_ui_st + 12u, UI_SCREEN_TIMEOUT_MS);
    g_ui_st[22] = 4u;
    g_ui_st[23] = g_node_state.role;
    rep_refresh_ui(0u);
    mc_wifi_rt_set_node(&g_node_state);
#else /* ARCH_XTENSA */
    app_nvm_erase(g_nvm_stage, 0u, NVM_STAGE_SIZE);
    mc_storage_save_pair_safe(&g_app_flash_ops, 0u, 4096u, g_node_state.prv_key, 96u);
    mc_wr_le32(g_log_st + 0u, 0u);
    mc_wr_le32(g_log_st + 4u, 4096u);
    mc_log_append_safe(&g_app_flash_ops, g_log_st, g_node_state.pub_key, MC_PUB_KEY_SIZE);
    memcpy(g_room_state, g_node_state.pub_key, MC_PUB_KEY_SIZE);

    mc_ble_init(&g_ble_host, g_node_state.pub_key, 123456u);
    hal_rng_fill((u8 *)&g_ble_host.prng_state, 4u);
    if (g_ble_host.prng_state == 0u) g_ble_host.prng_state = 0x5A3C9617u;

    g_ui_ota_prompt_en = 0u;
    mc_wr_le32(g_ui_st + 16u, 5u);
    mc_wr_le32(g_ui_st + 32u, 2u);
    mc_wr_le32(g_ui_st + 40u, g_node_state.batt_mv);
    g_rptr_screen_dirty = 1u;
    rep_refresh_ui(0u);
    mc_fwstate_confirm(g_fw_st);

    mc_wifi_rt_set_node(&g_node_state);
    rep_serial_puts("\r\n" OMMESH_FW_VER " Xtensa Repeater ready\r\n");

    u32 now0 = hal_millis();
    g_adv_last_ms = now0;
    g_adv_last_rtc = g_node_state.rtc_sec;
    g_adv_sent_boot = 0u;
    if (g_rptr_wifi_en == 0u || g_rptr_wifi_ssid[0] == 0u) {
        rep_send_advert(0u);
        g_adv_sent_boot = 1u;
    }
#endif

    u32 now = hal_millis();
    g_last_sec_ms = now;
    g_batt_low_streak = 0u;
    g_low_batt_sleep_req = 0u;
#if defined(ARCH_XTENSA)
    g_last_tel_ms = now;
#endif
    if (g_esp_run_size >= 0xC0000u) {
        mc_fwstore_init(&g_esp_flash_ops, g_esp_run_base + g_esp_run_size - 0x80000u,
                        FWSHARE_SLOT_SIZE, 2u);
    } else if (g_esp_run_size >= 0x80000u) {
        mc_fwstore_init(&g_esp_flash_ops, g_esp_run_base + g_esp_run_size - 0x40000u,
                        FWSHARE_SLOT_SIZE, 1u);
    }
    mc_fwpull_init(now, 1u);
    {
#if defined(ARCH_XTENSA)
        u8 outc = (esp_trial == 2u) ? (u8)FWP_BOOT_ROLLED_BACK
                : (esp_trial == 1u) ? (u8)FWP_BOOT_TRIAL
                                    : (u8)FWP_BOOT_NORMAL;
#else
        u8 outc = (esp_trial == 2u || g_boot_act == 2u) ? (u8)FWP_BOOT_ROLLED_BACK
                : (esp_trial == 1u || g_boot_act == 1u) ? (u8)FWP_BOOT_UPDATED
                                                        : (u8)FWP_BOOT_NORMAL;
#endif
        mc_fwpull_set_boot_outcome(outc, 1u);
    }
    {
        u8 br_act = g_ps_state.bridge_active;
        mc_powersave_init(now);
        g_ps_state.bridge_active = br_act;
    }
}
#endif

/* ============================================================================
 * app_main — Repeater Application Entrypoint
 * ============================================================================ */
void app_main(void) {
    rep_boot_init();

#if defined(ARCH_ARM)
    /* F-STAB-002: 20 s watchdog; the main loop feeds it every iteration. */
    hal_wdt_arm_20s();
#endif

    for (;;) {
#if defined(ARCH_ARM)
        hal_wdt_feed();
        hal_usbd_poll();
#elif defined(ARCH_XTENSA)
        hal_wdt_feed();
#endif
        u32 now_ms = hal_millis();
        g_node_state.uptime_ms = now_ms;

        u32 active_net = 0u;

        /* 1 Hz RTC / UI / Telemetry Tick */
        while ((now_ms - g_last_sec_ms) >= 1000u) {
            g_last_sec_ms += 1000u;
            g_node_state.rtc_sec++;
#if defined(ARCH_ARM)
            if ((now_ms - g_last_batt_ms) >= BATT_POLL_INTERVAL_MS) {
                g_last_batt_ms = now_ms;
                rep_telemetry_step(1u);
                rep_check_batt_cutoff();
            }
            {
                i32 (*rssi_fn)(void) = (i32 (*)(void))mc_weak_ptr((void *)sx1262_get_rssi_inst);
                if (rssi_fn) {
                    i32 inst = rssi_fn();
                    if (inst < 0) mc_noise_floor_update(g_nf_st, (i16)inst);
                }
            }
            rep_refresh_ui(now_ms);
#elif defined(ARCH_RV32)
            {
                i32 (*rssi_fn)(void) = (i32 (*)(void))mc_weak_ptr((void *)lr2021_get_rssi_inst);
                if (rssi_fn) {
                    i32 inst = rssi_fn();
                    if (inst < 0) {
                        i32 nf = mc_noise_floor_update(g_nf_st, inst);
                        if (nf < 0) mc_wifi_rt_set_noise_floor(nf);
                    }
                }
            }
            {
                u32 sample_slow = (mc_umod32(g_node_state.rtc_sec, 60u) == 0u) ? 1u : 0u;
                rep_telemetry_step(sample_slow);
                if (sample_slow) rep_check_batt_cutoff();
            }
            rep_refresh_ui(now_ms);
#else
            g_adv_last_rtc++;
            g_unix_ms += 1000u;
            {
                i32 (*rssi_fn)(void) = (i32 (*)(void))mc_weak_ptr((void *)sx1262_get_rssi_inst);
                if (rssi_fn) {
                    i32 inst = rssi_fn();
                    if (inst < 0) {
                        mc_noise_floor_update(g_nf_st, inst);
                        i32 nf = (i32)mc_rd_le32(g_nf_st);
                        mc_wifi_rt_set_noise_floor(nf != 0 ? nf : inst);
                    }
                }
            }
#endif
        }

#if defined(ARCH_XTENSA)
        if ((now_ms - g_last_tel_ms) >= BATT_POLL_INTERVAL_MS) {
            g_last_tel_ms = now_ms;
            rep_telemetry_step(1u);
            rep_check_batt_cutoff();
        }
#endif

        rep_poll_button(now_ms);

#if !defined(ARCH_ARM)
        /* Deferred Wi-Fi STA auto-start at t=2s from MCRS Prefs (retries with pause on init error, #35) */
        mc_wifi_autostart_tick(now_ms, &g_wifi_auto, mc_wifi_rt_start_sta);
#if defined(ARCH_RV32)
        for (u32 k = 0u; k < 8u; k++) {
            if (mc_wifi_rt_poll(now_ms) == 0) break;
        }
#else
        if (mc_wifi_rt_poll(now_ms) != 0) active_net = 1u;
        if (g_ota_confirmed == 0u && now_ms >= 60000u) {
            g_ota_confirmed = 1u;
            hal_esp_ota_confirm();
            if (g_xt_esp_trial == 1u) {
                mc_fwpull_set_boot_outcome((u8)FWP_BOOT_UPDATED, 1u);
            }
        }
#endif
#endif

        if (rep_poll_ble(now_ms) != 0u) active_net = 1u;

        /* Poll LoRa Radio RX, TX Queue & Serial Console */
        rep_poll_radio_rx(now_ms);
        if (g_txq.count != 0u) {
            active_net = 1u;
            mc_txq_poll(&g_txq, &g_node_state, now_ms, g_duty_st, &g_rep_tx_ops);
        }
        rep_poll_serial(now_ms);

        /* Autonomous Mesh Firmware Puller (local Wi-Fi FwStore + LoRa 0x1C/0x1D) */
        if (mc_fwpull_poll(&g_node_state, g_ota_sess, now_ms, &g_reply_pkt) != 0u) {
            rep_tx_packet_raw(&g_reply_pkt, 1u, 1u);
        }

        /* Pending TimeSync / TimeServe outbound TX */
        {
            u32 *ts_ready = (u32 *)mc_weak_ptr(&g_rptr_ts_tx_ready);
            Packet *ts_pkt = (Packet *)mc_weak_ptr(&g_rptr_ts_tx_pkt);
            u32 send_ts = 0u;
            if (ts_ready && *ts_ready != 0u) {
                *ts_ready = 0u;
                send_ts = 1u;
            } else if (ts_pkt) {
                if (mc_timesync_poll(&g_node_state, ts_pkt) != 0u) {
                    send_ts = 1u;
                } else {
                    u32 (*tsrv)(const NodeState *, Packet *) =
                        (u32 (*)(const NodeState *, Packet *))mc_weak_ptr(mc_timeserve_poll);
                    if (tsrv && tsrv(&g_node_state, ts_pkt) != 0u) send_ts = 1u;
                }
            }
            if (send_ts && ts_pkt) {
                rep_tx_packet_raw(ts_pkt, 1u, 1u);
            }
        }

        /* Temporary radio params (tempradio apply / auto-revert) & AGC reset */
        mc_cli_tempradio_tick(&g_node_state, now_ms);
        {
            static u32 s_last_agc_ms = 0u;
            mc_cli_agc_reset_tick(now_ms, &s_last_agc_ms, rep_tx_rx_cb);
        }

        /* Neighbor discovery zero-hop control packet */
        if (g_cli_prefs.discover_req != 0u) {
            g_cli_prefs.discover_req = 0u;
            Packet disc_pkt;
            u32 tag = now_ms ^ (g_node_state.rtc_sec * 2654435761u);
            if (tag == 0u) tag = 1u;
            if (mc_cli_build_discover_pkt(&g_node_state, tag, &disc_pkt)) {
                rep_tx_packet_raw(&disc_pkt, 1u, 1u);
            }
        }

        /* Pending Radio Retune */
        if (g_node_state.flags & NODE_FLAG_RADIO_DIRTY) {
            g_node_state.flags = (u16)(g_node_state.flags & (u16)~NODE_FLAG_RADIO_DIRTY);
            rep_radio_init(&g_node_state.radio);
            rep_radio_set_rx();
        }

        /* Periodic / Requested Self-Advert + Clock Save (honors flood.advert.interval) */
#if defined(ARCH_ARM)
        if ((g_node_state.flags & NODE_FLAG_ADVERT) != 0u
            || mc_rptr_flood_advert_due(now_ms, g_last_adv_ms, g_cli_prefs.flood_advert_interval) != 0u) {
            u32 is_zh = (g_node_state.flags & NODE_FLAG_ADVERT_ZEROHOP) != 0u;
            g_node_state.flags = (u16)(g_node_state.flags & (u16)~(NODE_FLAG_ADVERT | NODE_FLAG_ADVERT_FLOOD | NODE_FLAG_ADVERT_ZEROHOP));
            g_last_adv_ms = now_ms;
            rep_telemetry_step(1u);
            rep_send_advert(is_zh);
        }
        if (g_rptr_screen_dirty != 0u) rep_refresh_ui(now_ms);
        if (g_ota_apply_len != 0u) {
            rep_refresh_ui(now_ms);
            rep_flush_all_before_shutdown();
            _app_apply_ota_if_ready();
        }
        if ((g_node_state.flags & 0x0800u) != 0u) {
            g_node_state.flags = (u16)(g_node_state.flags & (u16)~0x0800u);
            if (g_nrf_sim_flash_ptr == 0u) {
                mc_repeater_save_clock(&g_node_state, (const FlashOps *)g_app_flash_ops, rep_arm_mcrs_base());
            }
        }
#elif defined(ARCH_RV32)
        if (g_rptr_screen_dirty != 0u) rep_refresh_ui(now_ms);
        if ((g_node_state.flags & NODE_FLAG_ADVERT) != 0u
            || mc_rptr_flood_advert_due(now_ms, g_last_adv_ms, g_cli_prefs.flood_advert_interval) != 0u) {
            u32 is_zh = (g_node_state.flags & NODE_FLAG_ADVERT_ZEROHOP) != 0u;
            g_node_state.flags = (u16)(g_node_state.flags & (u16)~(NODE_FLAG_ADVERT | NODE_FLAG_ADVERT_FLOOD | NODE_FLAG_ADVERT_ZEROHOP));
            g_last_adv_ms = now_ms;
            rep_send_advert(is_zh);
        }
        if ((g_node_state.flags & 0x0800u) != 0u) {
            g_node_state.flags = (u16)(g_node_state.flags & (u16)~0x0800u);
            if (g_esp_sim_flash_ptr == 0u && g_esp_mc_base != 0u) {
                mc_repeater_save_clock(&g_node_state, &g_esp_flash_ops, g_esp_mc_base);
            }
        }
#else /* ARCH_XTENSA */
        {
            u32 do_adv = 0u, save_clk = ((g_node_state.flags & 0x0800u) != 0u) ? 1u : 0u, is_zh = 0u;
            if (g_node_state.flags & NODE_FLAG_ADVERT) {
                is_zh = (g_node_state.flags & NODE_FLAG_ADVERT_ZEROHOP) != 0u;
                g_node_state.flags = (u16)(g_node_state.flags & (u16)~(NODE_FLAG_ADVERT | NODE_FLAG_ADVERT_FLOOD | NODE_FLAG_ADVERT_ZEROHOP));
                do_adv = 1u;
            } else {
                i32 rtc_diff = (i32)(g_node_state.rtc_sec - g_adv_last_rtc);
                if (rtc_diff < 0) rtc_diff = -rtc_diff;
                if ((u32)rtc_diff >= 60u) {
                    save_clk = 1u;
                    g_adv_last_rtc = g_node_state.rtc_sec;
                    if (g_adv_sent_boot == 0u || g_cli_prefs.flood_advert_interval != 0u) {
                        do_adv = 1u;
                    }
                } else if (g_adv_sent_boot == 0u) {
                    if (mc_timesync_get_clock_state() == TIME_CLOCK_TRUSTED) {
                        do_adv = 1u; save_clk = 1u;
                    } else if ((now_ms - g_adv_last_ms) >= 15000u) {
                        do_adv = 1u;
                    }
                } else if (mc_rptr_flood_advert_due(now_ms, g_adv_last_ms, g_cli_prefs.flood_advert_interval) != 0u) {
                    do_adv = 1u; save_clk = 1u;
                }
            }
            if (save_clk && hal_ble_is_connected() == 0u
                && g_esp_sim_flash_ptr == 0u && g_esp_mc_base != 0u) {
                mc_repeater_save_clock(&g_node_state, &g_esp_flash_ops, g_esp_mc_base);
                g_node_state.flags = (u16)(g_node_state.flags & (u16)~0x0800u);
            }
            if (do_adv) {
                g_adv_sent_boot = 1u;
                g_adv_last_ms = now_ms;
                g_adv_last_rtc = g_node_state.rtc_sec;
                rep_send_advert(is_zh);
            }
        }
#endif

        /* Periodic zero-hop local advert when set advert.interval > 0 */
        if (g_cli_prefs.advert_interval_2m != 0u) {
            static u32 s_last_local_adv_ms = 0u;
            u32 local_period_ms = (u32)g_cli_prefs.advert_interval_2m * 120000u;
            if ((now_ms - s_last_local_adv_ms) >= local_period_ms) {
                s_last_local_adv_ms = now_ms;
                rep_send_advert(1u);
            }
        }

        /* Persist dirty prefs / regions / identity / ACL & handle CLI `erase` (#13 retry on failure) */
        {
            PowerSaveState *ps = (PowerSaveState *)mc_weak_ptr(&g_ps_state);
            u8 pd = ps ? ps->prefs_dirty : 0u;
            u8 any_dirty = pd | g_rptr_hash_dirty | g_cli_prefs.prefs_dirty |
                           g_cli_prefs.regions_dirty | g_cli_prefs.identity_dirty |
                           g_cli_prefs.acl_dirty | g_cli_prefs.erase_req;
            if (any_dirty != 0u) {
#if defined(ARCH_ARM)
                if (g_nrf_sim_flash_ptr == 0u) {
                    u32 mcrs_base = rep_arm_mcrs_base();
                    const FlashOps *fl = (const FlashOps *)g_app_flash_ops;
                    u32 res = mc_repeater_flush_dirty(&g_node_state, ps, fl, mcrs_base, g_plan_buf,
                                                      now_ms, &g_persist_retry, rep_tx_log_cb);
                    if ((res & 4u) != 0u) rep_arm_erase_legacy_if_needed(mcrs_base);
                }
#elif defined(ARCH_RV32)
                if (g_esp_sim_flash_ptr == 0u && g_esp_mc_base != 0u) {
                    if ((pd | g_rptr_hash_dirty | g_cli_prefs.prefs_dirty) != 0u) {
                        memcpy(g_ota_sess + 128u, &g_rptr_ota_policy, 16u);
                    }
                    mc_repeater_flush_dirty(&g_node_state, ps, &g_esp_flash_ops, g_esp_mc_base, g_app_ota_slot,
                                            now_ms, &g_persist_retry, rep_tx_log_cb);
                }
#else
                if (hal_ble_is_connected() == 0u && g_esp_sim_flash_ptr == 0u && g_esp_mc_base != 0u) {
                    if ((pd | g_rptr_hash_dirty | g_cli_prefs.prefs_dirty) != 0u) {
                        memcpy(g_ota_sess + 8u, &g_rptr_ota_policy, 16u);
                    }
                    mc_repeater_flush_dirty(&g_node_state, ps, &g_esp_flash_ops, g_esp_mc_base, g_nvm_stage,
                                            now_ms, &g_persist_retry, rep_tx_log_cb);
                }
#endif
            }
        }

        /* Pending Reboot (OTA or CLI) */
#if !defined(ARCH_ARM)
        if (g_esp_ota_reboot_req != 0u) {
            g_esp_ota_reboot_req = 0u;
            if (g_esp_sim_flash_ptr == 0u) {
                /* Flush queued BLE GATT notify / TCP FIN before resetting */
                u32 t_end = hal_millis() + 250u;
                while ((i32)(t_end - hal_millis()) > 0) {
                    hal_ble_poll(hal_millis());
                    mc_wifi_rt_poll(hal_millis());
                    hal_delay_ms(5u);
                }
                rep_flush_all_before_shutdown();
                hal_reboot();
            }
        }
#endif
        if (g_low_batt_sleep_req != 0u) {
            g_low_batt_sleep_req = 0u;
            g_batt_low_streak = 0u;
            rep_refresh_ui(now_ms);
            u32 sleep_s = (u32)g_cli_prefs.batt_sleep_min * 60u;
            u32 (*dslp)(u32) = (u32 (*)(u32))mc_weak_ptr((void *)hal_deep_sleep_sec);
#if defined(ARCH_ARM)
            if (g_nrf_sim_flash_ptr == 0u && dslp) {
                for (u32 i = 0u; i < 50u; i++) {
                    hal_wdt_feed();
                    hal_usbd_poll();
                    hal_delay_ms(10u);
                }
                rep_flush_all_before_shutdown();
                rep_radio_sleep();
                sd_ble_stop();
                hal_display_off();
                hal_delay_ms(10u);
                for (;;) {
                    u32 wake = dslp(sleep_s);
                    if (wake != 0u) break;
                    u32 mv = hal_read_batt_mv();
                    if (!mc_batt_resume_should_sleep(mv, rep_is_ext_powered())) break;
                }
                hal_reboot();
            }
#elif defined(ARCH_RV32)
            if (g_esp_sim_flash_ptr == 0u && dslp) {
                hal_delay_ms(500u);
                rep_flush_all_before_shutdown();
                rep_radio_sleep();
                hal_ble_stop();
                for (;;) {
                    u32 wake = dslp(sleep_s);
                    if (wake != 0u) break;
                    u32 mv = hal_read_batt_mv();
                    if (!mc_batt_resume_should_sleep(mv, rep_is_ext_powered())) break;
                }
                hal_reboot();
            }
#else
            if (g_esp_sim_flash_ptr == 0u && dslp) {
                hal_delay_ms(500u);
                rep_flush_all_before_shutdown();
                rep_radio_sleep();
                hal_ble_stop();
                void (*wslp)(void) = (void (*)(void))mc_weak_ptr((void *)hal_wifi_rf_sleep);
                if (wslp) wslp();
                app_off_ui();
                hal_delay_ms(10u);
                dslp(sleep_s);
                hal_reboot();
            }
#endif
        }
        if (g_node_state.flags & NODE_FLAG_POWEROFF) {
            rep_refresh_ui(now_ms);
            g_node_state.flags = (u16)(g_node_state.flags & (u16)~NODE_FLAG_POWEROFF);
#if defined(ARCH_ARM)
            if (g_nrf_sim_flash_ptr == 0u) {
                for (u32 i = 0u; i < 50u; i++) {
                    hal_wdt_feed();
                    hal_usbd_poll();
                    hal_delay_ms(10u);
                }
                rep_flush_all_before_shutdown();
                rep_radio_sleep();
                sd_ble_stop();
                hal_display_off();
                hal_delay_ms(10u);
                void (*pwr)(void) = (void (*)(void))mc_weak_ptr((void *)hal_power_off);
                if (pwr) pwr();
            }
#else
            if (g_esp_sim_flash_ptr == 0u) {
                hal_delay_ms(500u);
                rep_flush_all_before_shutdown();
                rep_radio_sleep();
                hal_ble_stop();
#if defined(ARCH_XTENSA)
                void (*wslp)(void) = (void (*)(void))mc_weak_ptr((void *)hal_wifi_rf_sleep);
                if (wslp) wslp();
                app_off_ui();
                hal_delay_ms(10u);
#endif
                void (*pwr)(void) = (void (*)(void))mc_weak_ptr((void *)hal_power_off);
                if (pwr) pwr();
            }
#endif
        }
        /* Deferred 3s network-config reboot (meshcore-rs parity: resets on every batch command) */
        if (g_cli_prefs.net_reboot_req != 0u) {
            g_cli_prefs.net_reboot_req = 0u;
            u32 dl = now_ms + 3000u;
            g_net_reboot_at_ms = (dl != 0u) ? dl : 1u;
            mc_powersave_note_activity(now_ms, 3500u);
        }
        if (g_net_reboot_at_ms != 0u && (i32)(now_ms - g_net_reboot_at_ms) >= 0) {
            g_net_reboot_at_ms = 0u;
            g_node_state.flags |= NODE_FLAG_REBOOT;
        }
        if (g_node_state.flags & NODE_FLAG_REBOOT) {
            g_net_reboot_at_ms = 0u;
            g_node_state.flags = (u16)(g_node_state.flags & (u16)~NODE_FLAG_REBOOT);
#if defined(ARCH_ARM)
            if (g_nrf_sim_flash_ptr == 0u) {
                hal_wdt_feed();
                rep_flush_all_before_shutdown();
                hal_delay_ms(400u);
            }
            hal_reboot();
#else
            if (g_esp_sim_flash_ptr == 0u) {
                u32 t_end = hal_millis() + 250u;
                while ((i32)(t_end - hal_millis()) > 0) {
#if !defined(ARCH_RV32)
                    hal_wdt_feed();
#endif
                    hal_ble_poll(hal_millis());
                    hal_delay_ms(5u);
                }
                rep_flush_all_before_shutdown();
#if !defined(ARCH_RV32)
                hal_wdt_feed();
#endif
                hal_delay_ms(950u);
                hal_reboot();
            }
#endif
        }

        rep_idle_sleep(now_ms, active_net);
    }
}
