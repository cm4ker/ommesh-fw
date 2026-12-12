/* ============================================================================
 * MeshCore Shared Freestanding C вЂ” Companion Application (`app_main`)
 * Replaces arch/{arm,rv32,xtensa}/app/app_companion.S across all 10 boards:
 *   - ARM Cortex-M4 (nRF52840): ProMicro, T-Echo, T114, T096, Mesh-Pocket
 *   - RV32IMAC (ESP32-C6):      XIAO ESP32-C6 (LR2021 + native BLE + Wi-Fi)
 *   - Xtensa LX7 (ESP32-S3):    Heltec V4/V3/Paper, LilyGo T3-S3 (SX1262 + BLE + Wi-Fi)
 * ============================================================================ */
#include "mc_core.h"
#include "mc_fault_marker.h"
#include "mc_comp.h"
#include "mc_alerts.h"
#include "mc_ota.h"
#include "mc_ble.h"
#include "mc_radio.h"
#if defined(ARCH_XTENSA)
#include "mc_ble_recovery.h"
#endif

/* ============================================================================
 * Cross-module & HAL Declarations
 * ============================================================================ */
#define UI_PREFS_MAGIC          0x4955434Du /* "MCUI" LE */
#define UI_SCREEN_TIMEOUT_MS    60000u
#define BATT_POLL_INTERVAL_MS   60000u
#define DEFAULT_FREQ_HZ         869618000u
#define DEFAULT_BW_HZ           62500u
#define DEFAULT_SF              8u
#define DEFAULT_CR              5u

/* Shared C subsystem prototypes (src/proto/, src/core/, src/net/) */
extern void mc_ack_table_init(void *tbl);
extern u32  mc_dutycycle_allow(void *d, u32 now_ms, u32 airtime_ms, u32 factor);
extern u32  mc_storage_save_pair_safe(const void *ops, u32 a0, u32 a1, const u8 *data, u32 len);
extern u32  mc_lfs_read_upstream_key(const u8 *flash, u32 flash_len, u8 *out_pub32, u8 *out_prv64);
extern u32  mc_gps_parse_nmea(void *g, const u8 *line, u32 len, u32 now_ms);
extern u32  mc_gps_get_fresh_utc(const void *g, u32 now_ms);
extern u32  mc_gps_utc_guard(u32 utc, u32 rtc_now, u32 clock_state);
extern u32  mc_timesync_get_clock_state(void) __attribute__((weak));
extern u32  mc_timesync_poll(const NodeState *node, Packet *out_pkt);
extern u32  mc_fwstate_boot_trial(void *st);
extern void mc_fwstate_confirm(void *st);
extern u32  mc_fwpull_next_backoff_ms(u32 retry_idx, u32 rtt_ms);
extern void mc_powersave_init(u32 now_ms);
extern void mc_powersave_note_activity(u32 now_ms, u32 grace_ms);
extern void mc_powersave_record(u32 slept_ms, u32 now_ms);
extern void mc_ui_msg_next(void);
extern u8   g_comp_ble_name[32];

/* Shared UI/OTA globals (defined in src/ota/ota.c) */
extern u32  g_ui_ota_state;
extern u32  g_ui_ota_prompt_en;

/* Common HAL (arch/<isa>/hal/) */
extern u32  hal_millis(void);
extern void hal_delay_ms(u32 ms);
extern void hal_rng_fill(u8 *dst, u32 len);
extern u32  hal_read_batt_mv(void);
extern i32  hal_read_temp_dC(void);
extern void hal_wdt_feed(void);
extern void hal_serial_write(const u8 *buf, u32 len);
extern i32  hal_serial_read_byte(void);
extern void hal_reboot(void);
extern void hal_power_off(void) __attribute__((weak));
extern u32  hal_deep_sleep_sec(u32 secs) __attribute__((weak));
extern u32  hal_woke_from_low_batt(void) __attribute__((weak));
extern void hal_sensors_init(NodeState *node) __attribute__((weak));
extern i32  sx1262_get_rssi_inst(void) __attribute__((weak));
extern i32  lr2021_get_rssi_inst(void) __attribute__((weak));
extern i16  g_ui_noise_dbm __attribute__((weak));
extern i16  g_ui_last_rssi __attribute__((weak));

#if !(defined(ARCH_ARM) && (defined(ROLE_COMPANION) || defined(ROLE_REPEATER)) && !defined(MC_BLE_SERIAL_TUNNEL))
#define APP_HAS_SW_BLE_TUNNEL 1
#else
#define APP_HAS_SW_BLE_TUNNEL 0
#endif

#if defined(ARCH_ARM)
/* --- ARM Cortex-M4 (nRF52840) HAL & app_common --- */
#define BCFG_BOARD_ID           0u
#define BCFG_RADIO_FLAGS        1u
#define BCFG_TX_POWER           2u
#define BCFG_DISP_TYPE          3u
#define BCFG_BTN_PIN            20u
#define BCFG_FLASH_ADDR         48u
#define BCFG_FLASH_SIZE         52u

#define LFS_UPSTREAM_ADDR       0x000ED000u
#define LFS_UPSTREAM_SIZE       0x00007000u
#define UI_PREFS_FLASH_A        0x0008C000u
#define UI_PREFS_FLASH_B        0x0008D000u
#define BLE_BONDS_FLASH_A       0x0008A000u
#define BLE_BONDS_FLASH_B       0x0008B000u

extern const u8 board_config[];
extern u32  g_fem_lna_en;
extern u32  g_nrf_sim_flash_ptr;
extern u32  g_ui_ble_redraw;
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
extern void sd_ble_start(const u8 *name, u32 pin, const u8 *bonds, u32 bonds_len, u32 is_ota);
extern void sd_ble_stop(void);
extern void sd_ble_poll(u32 now_ms);
extern u32  sd_ble_send_frame(const u8 *buf, u32 len);
#ifdef MC_ALERT_TINY
extern u32 sd_ble_try_notify(const u8 *buf, u32 len);
extern u32 sd_ble_alert_has_link(void);
#endif
extern u32  sd_ble_recv_frame(u8 *dst, u32 cap);
extern u32  sd_ble_is_connected(void);
extern u32  sd_ble_tx_has_room(void);
extern void sd_ble_set_pin(u32 pin);
extern void sd_ble_update_name(const u8 *name, u32 is_ota);
extern u32  sd_ble_take_bonds_dirty(const u8 **out_ptr);
extern u32  sd_usbregstatus_get(void) __attribute__((weak));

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
extern u32  mc_lpp_add_volt(u8 *b, u32 cap, u32 pos, u8 ch, i32 mv);
extern u32  mc_lpp_add_temp(u8 *b, u32 cap, u32 pos, u8 ch, i32 t10);
extern u32  mc_ui_handle_intent(void *ui, u32 intent, u32 role, u32 now_ms);
extern u32  mc_ui_render(void *ui, const NodeState *node, u32 now_ms, u8 *fb);

#elif defined(ARCH_RV32)
/* --- RV32IMAC (ESP32-C6) HAL & app_common --- */
#define OTA_SLOT_SIZE           4096u

extern u32  g_esp_sim_flash_ptr;
extern u32  g_esp_run_base;
extern u32  g_esp_run_size;
extern u32  g_esp_comp_base;
extern u32  g_esp_comp_size;
extern u32  g_esp_ota_reboot_req;
extern const FlashOps        g_esp_flash_ops;
extern const OtaTargetVtable g_esp_ota_vt;
extern u8   g_app_ota_slot[OTA_SLOT_SIZE];
extern u32  g_c6_ble_up  __attribute__((weak));
extern u32  g_c6_wifi_up __attribute__((weak));

extern void hal_led_set(u32 on);
extern void hal_esp_ota_init(void);
extern u32  hal_esp_ota_boot_trial(void);
extern void hal_esp_ota_confirm(void);
extern void hal_ble_start(const u8 *name, u32 pin, const u8 *bonds, u32 bonds_len, u32 is_ota);
extern void hal_ble_stop(void) __attribute__((weak));
extern void hal_wifi_rf_sleep(void) __attribute__((weak));
extern void hal_ble_poll(u32 now_ms);
extern u32  hal_ble_send_frame(const u8 *buf, u32 len);
extern u32  hal_ble_recv_frame(u8 *dst, u32 cap);
extern u32  hal_ble_is_connected(void);
extern u32  hal_ble_tx_has_room(void);
extern void hal_ble_set_pin(u32 pin);
extern void hal_ble_update_name(const u8 *name, u32 is_ota);
extern u32  hal_ble_take_bonds_dirty(const u8 **out_ptr);
extern u32  hal_usb_host_active(void);
extern void hal_cpu_set_xtal20(void);
extern void hal_cpu_set_pll160(void);
extern u32  hal_idle_sleep_ms(u32 max_ms);
extern u32  app_poll_button(void *ui_state, u32 now_ms);
extern void mc_wifi_rt_set_node(void *node);
extern i32  mc_wifi_rt_start_sta(const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len);
extern i32  mc_wifi_rt_poll(u32 now_ms);

extern void mc_flood_guard_init(void *fg);
extern void mc_crash_record(void *log, u32 code, u32 pc, u32 lr, u32 detail);
extern u32  mc_crash_format(const void *log, u8 *out, u32 cap);
extern u32  mc_log_append_safe(void *st, const void *ops, const u8 *data, u32 len);
extern u32  mc_lpp_add_volt(u8 *b, u32 cap, u8 ch, i32 cv);
extern u32  mc_lpp_add_temp(u8 *b, u32 cap, u8 ch, i32 t10);
#if !defined(TARGET_BOARD_XIAO_C6)
extern u32  mc_ui_render(void *ui, const NodeState *node, u8 *fb);
#endif

#else /* ARCH_XTENSA (ESP32-S3) */
#define BCFG_OFF_BOARD_ID       0u
#define BCFG_OFF_DISPLAY_TYPE   2u
#define BCFG_OFF_RADIO_FLAGS    3u
#define BCFG_OFF_TX_DBM         4u
#define BCFG_OFF_LED            17u
#define BCFG_OFF_BTN            18u
#define BCFG_OFF_NAME_PTR       28u
#define NVM_STAGE_SIZE          4096u

extern const u8 g_board_cfg[];
extern u32  g_esp_sim_flash_ptr;
extern u32  g_esp_run_base;
extern u32  g_esp_run_size;
extern u32  g_esp_comp_base;
extern u32  g_esp_comp_size;
extern u32  g_esp_ota_reboot_req;
extern const FlashOps        g_esp_flash_ops;
extern const OtaTargetVtable g_esp_ota_vt;
extern u8   g_oled_fb[1024];
extern u8   g_nvm_stage[NVM_STAGE_SIZE];
extern u32  g_ui_ble_pin_active __attribute__((weak));
extern u32  g_s3_ble_running    __attribute__((weak));
extern u32  mc_wifi_rt_is_awake(void) __attribute__((weak));

extern void hal_wdt_feed(void);
extern void hal_gpio_write(u32 pin, u32 val);
extern void hal_esp_ota_init(void);
extern u32  hal_esp_ota_boot_trial(void);
extern void hal_esp_ota_confirm(void);
extern void hal_ble_start(const u8 *name, u32 pin, const u8 *bonds, u32 bonds_len, u32 is_ota);
extern void hal_ble_stop(void) __attribute__((weak));
extern void hal_wifi_rf_sleep(void) __attribute__((weak));
extern void hal_ble_poll(u32 now_ms);
extern u32  hal_ble_send_frame(const u8 *buf, u32 len);
extern u32  hal_ble_recv_frame(u8 *dst, u32 cap);
extern u32  hal_ble_is_connected(void);
extern u32  hal_ble_tx_has_room(void);
extern void hal_ble_set_pin(u32 pin);
extern void hal_ble_update_name(const u8 *name, u32 is_ota);
extern u32  hal_ble_take_bonds_dirty(const u8 **out_ptr);
extern u32  hal_usb_host_active(void);
extern void hal_cpu_set_xtal10(void);
extern void hal_cpu_set_xtal40(void);
extern u32  hal_idle_sleep_ms(u32 max_ms);
extern void hal_idle_ms(u32 ms);
extern void app_blit_ui(void);
extern void app_off_ui(void);
extern i32  app_poll_button(void *ui_state, u32 now_ms);
extern void mc_wifi_rt_set_node(void *node);
extern i32  mc_wifi_rt_start_sta(const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len);
extern i32  mc_wifi_rt_poll(u32 now_ms);

extern void mc_crash_record(void *rec, u32 code, u32 pc, u32 lr, u32 extra, u32 release);
extern u32  mc_lpp_add_volt(u8 *b, u32 pos, u32 cap, u8 ch, i32 cv);
extern u32  mc_lpp_add_temp(u8 *b, u32 pos, u32 cap, u8 ch, i32 t10);
extern u32  mc_ui_render(void *ui, const NodeState *node, u32 now_ms, u8 *fb);
#endif

/* ============================================================================
 * Companion Application State (BSS / Data)
 * ============================================================================ */
NodeState g_node_state __attribute__((aligned(8)));
u8        g_ui_gps_valid;
u8        g_ui_gps_sats;

static Packet  g_pkt        __attribute__((aligned(4)));
static Packet  g_ack_pkt    __attribute__((aligned(4)));
static u8      g_radio_buf[264] __attribute__((aligned(4)));
static u8      g_frm_in[264]    __attribute__((aligned(4)));
static u8      g_frm_out[264]   __attribute__((aligned(4)));
static u8      g_line_buf[128]  __attribute__((aligned(4)));

static u32     g_frm_state;     /* 0=idle, 1=len_lo, 2=len_hi, 3=body */
static u32     g_frm_need;
static u32     g_frm_pos;
static u32     g_frm_last_ms;
static u32     g_line_len;
static u32     g_last_sec_ms;
static u64     g_unix_ms;
static u8      g_batt_low_streak;
static u8      g_low_batt_sleep_req;

#if APP_HAS_SW_BLE_TUNNEL
static BleHost g_ble_host    __attribute__((aligned(4)));
#endif
#if !defined(ARCH_ARM)
static u8      g_flood_guard[912] __attribute__((aligned(4)));
#else
static u8      g_log_st[32]  __attribute__((aligned(4)));
#endif
static u8      g_gps_st[48]  __attribute__((aligned(4)));
static u8      g_telem_buf[128] __attribute__((aligned(4)));
static u8      g_duty_st[24] __attribute__((aligned(4)));
static u32     g_last_agc_ms;
static McPersistRetry g_comp_persist_retry;
static McPersistRetry g_comp_ui_retry;
#if !defined(ARCH_ARM)
static u32     g_wifi_auto;
#endif

#if defined(ARCH_ARM)
static u8      g_ui_fb[1024] __attribute__((aligned(4)));
static u8      g_nf_st[16]   __attribute__((aligned(4)));
static u8      g_ui_btn[16]  __attribute__((aligned(4)));
static u8      g_ui_st[24]   __attribute__((aligned(4)));
static u32     g_last_batt_ms;
static u32     g_trial_boot;
static u32     g_comp_reply_link; /* 0 = USB serial, 1 = BLE NUS */
static u32     g_comp_msg_lit;
#elif defined(ARCH_RV32)
static u8      g_ota_sess[1872]   __attribute__((aligned(4)));
static u8      g_crash_log[24]    __attribute__((aligned(4)));
static u8      g_ack_table[1416]  __attribute__((aligned(4)));
#if !defined(TARGET_BOARD_XIAO_C6)
static u8      g_ui_st[32]        __attribute__((aligned(4)));
static u8      g_ui_fb[1024]      __attribute__((aligned(4)));
#endif
static u8      g_ble_ntf[260]     __attribute__((aligned(4)));
static u8      g_ble_rx_frame[264] __attribute__((aligned(4)));
static u8      g_ble_tx_frame[264] __attribute__((aligned(4)));
static u8      g_ble_bonds_buf[204] __attribute__((aligned(4)));
static u32     g_ble_last_pin;
static u8      g_ble_last_name[32];
#else /* ARCH_XTENSA */
static u8      g_ota_sess[1824]   __attribute__((aligned(4)));
static u8      g_fw_st[16]        __attribute__((aligned(4)));
static u8      g_crash_log[24]    __attribute__((aligned(4)));
static u8      g_ui_st[48]        __attribute__((aligned(4)));
static u8      g_ble_rx_frame[264] __attribute__((aligned(4)));
static u8      g_ble_tx_frame[264] __attribute__((aligned(4)));
static u8      g_ble_bonds_buf[204] __attribute__((aligned(4)));
static u32     g_ble_last_pin;
static u8      g_ble_last_name[32];
static u32     g_ble_pin_ui_prev;
static u32     g_last_tel_ms;
static u32     g_last_ui_ms;
static u32     g_xt_msg_lit;
#endif

/* ============================================================================
 * Small Platform Adapters
 * ============================================================================ */
static void comp_strlcpy(u8 *dst, const char *src, u32 cap) {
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

static inline u64 sec_to_ms64(u32 sec) {
    u64 s = (u64)sec;
    /* 1000 = 1024 - 16 - 8 (avoids 64-bit mul helper on Xtensa dc232b) */
    return (s << 10) - (s << 4) - (s << 3);
}

static inline void app_led_set(u32 on) {
    if (on != 0u && ((g_node_state.flags & NODE_FLAG_LED_OFF) != 0u || g_comp_led_en == 0u)) {
        on = 0u;
    }
#if defined(ARCH_XTENSA)
    hal_gpio_write(g_board_cfg[BCFG_OFF_LED], on);
#else
    hal_led_set(on);
#endif
}

static inline u32 radio_init_hw(const RadioParams *cfg) {
#if defined(ARCH_RV32)
    return lr2021_init(cfg);
#else
    return sx1262_init(cfg);
#endif
}

static inline void radio_set_rx_hw(void) {
#if defined(ARCH_RV32)
    lr2021_set_rx();
#else
    sx1262_set_rx();
#endif
}

static inline u32 radio_tx_hw(const u8 *buf, u32 len) {
#if defined(ARCH_RV32)
    return lr2021_tx(buf, len);
#else
    return sx1262_tx(buf, len);
#endif
}

static inline i32 radio_poll_rx_hw(u8 *buf, u32 cap, i8 *snr, u8 *rssi) {
#if defined(ARCH_RV32)
    return lr2021_poll_rx(buf, cap, snr, rssi);
#else
    return sx1262_poll_rx(buf, cap, snr, rssi);
#endif
}

static inline void radio_sleep_hw(void) {
#if defined(ARCH_RV32)
    (void)lr2021_sleep();
#else
    (void)sx1262_sleep();
#endif
}

static void comp_set_ota_src(const char *s) {
    u8 *dst = (u8 *)mc_weak_ptr(g_ui_ota_src);
    if (!dst) return;
    u32 i = 0u;
    while (s[i] != '\0' && i < 15u) {
        dst[i] = (u8)s[i];
        i++;
    }
    dst[i] = 0u;
}

/* ============================================================================
 * Radio TX Helpers (Issues #19 & #20: duty-cycle enforcement & rc==0 tx_count)
 * ============================================================================ */
static u32 comp_tx_cad_cb(void) {
#if defined(ARCH_RV32)
    return lr2021_cad();
#else
    return sx1262_cad();
#endif
}

static u32 comp_tx_send_cb(const u8 *buf, u32 len) {
    return radio_tx_hw(buf, len);
}

static void comp_tx_rx_cb(void) {
    radio_set_rx_hw();
}

#ifdef MC_ALERT_FEATURE
void mc_alert_board_led(u32 on) { app_led_set(on); }
u32 mc_alert_board_now(void) { return hal_millis(); }
u32 mc_alert_board_light_allowed(void) {
    return !(g_node_state.flags & NODE_FLAG_LED_OFF) && g_comp_led_en;
}
#endif

static void comp_tx_led_cb(u32 on) {
#ifdef MC_ALERT_FEATURE
    mc_alert_set_tx_led(on);
#else
    app_led_set(on);
#endif
}

static const McTxOps g_comp_tx_ops = {
    mc_dutycycle_allow,
    comp_tx_cad_cb,
    comp_tx_send_cb,
    comp_tx_rx_cb,
    comp_tx_led_cb,
    NULL,
};

/* Piggyback on normal radio/RTC idle wakes; never schedule another wake source. */
static u32 comp_periodic_inhibited(void) {
    return g_batt_low_streak || g_low_batt_sleep_req ||
#if defined(ARCH_ARM)
           g_ota_apply_len ||
#else
           g_esp_ota_reboot_req ||
#endif
           (g_node_state.flags & (NODE_FLAG_POWEROFF | NODE_FLAG_REBOOT));
}

static void comp_flush_pending_tx(void) {
    if (g_comp_txq.periodic_head && comp_periodic_inhibited())
        mc_comp_txq_cancel_periodic(&g_comp_txq, MC_COMP_ADV_LOCAL | MC_COMP_ADV_FLOOD);
#if defined(ARCH_ARM)
    if (g_cli_prefs.dyncr &&
        (g_comp_txq.count != 0u || (g_node_state.flags & NODE_FLAG_TX_PENDING) != 0u)) {
        mc_radio_dynamic_cr(&g_node_state.radio, g_node_state.neighbors[0].snr);
    }
#endif
    (void)mc_comp_txq_poll(&g_comp_txq, &g_node_state, hal_millis(), g_duty_st,
                           &g_comp_tx_ops, &g_comp_tx_pkt);
}

static void comp_tx_packet(const Packet *pkt) {
    if (mc_comp_txq_push(&g_comp_txq, pkt) != 0u) {
        comp_flush_pending_tx();
    }
}

static void comp_send_advert(void) {
    u16 fl = g_node_state.flags;
    if ((fl & NODE_FLAG_ADVERT) == 0u) return;
    g_node_state.flags = (u16)(fl & (u16)~(NODE_FLAG_ADVERT | NODE_FLAG_ADVERT_FLOOD));

    if (!mc_advert_build_packet(&g_node_state, &g_pkt)) return;

#if defined(ARCH_ARM)
    u8 h[8];
    mc_packet_hash(&g_pkt, h);
    mc_seen_check_add(&g_node_state.seen, h);
#else
    if ((fl & NODE_FLAG_ADVERT_FLOOD) == 0u) {
        g_pkt.header = (u8)((g_pkt.header & (u8)~MC_PH_ROUTE_MASK) | MC_ROUTE_DIRECT);
    }
#endif
    comp_tx_packet(&g_pkt);
}

/* ============================================================================
 * Host / BLE Framing Helpers
 * ============================================================================ */
static void comp_send_reply(const u8 *frame, u32 total_len) {
#if defined(ARCH_ARM)
    if (g_comp_reply_link != 0u) {
        if (total_len > 3u) sd_ble_send_frame(frame + 3, total_len - 3u);
    } else {
        hal_serial_write(frame, total_len);
    }
#else
    hal_serial_write(frame, total_len);
#endif
}

#if defined(ARCH_XTENSA)
extern u32 hal_s3_ble_link_info(void);
extern volatile u32 g_s3_link_epoch;
static u32 g_ble_iter_epoch;
static McContactCursor g_ble_contacts;
static u32 g_ble_hello[4]; /* START, SELF admitted, QUERY, DEVICE admitted */
/* WMSG words 15..19. These are counts, never identifiers or data. */
static u32 g_inbox_events[5];

static u32 comp_ble_can_reply(void) {
    return (hal_s3_ble_link_info() & 0x30000u) == 0x30000u && hal_ble_tx_has_room();
}

static void comp_ble_reply_error(void) {
    const u8 err[] = { RESP_CODE_ERR, ERR_CODE_BAD_STATE };
    (void)hal_ble_send_frame(err, sizeof(err));
}

static u32 comp_iter_send_ble(const u8 *, u32);
static void comp_ble_contact_tick(void) {
    if (!g_ble_contacts.iter || g_ble_iter_epoch != g_s3_link_epoch || !comp_ble_can_reply()) return;
    mc_companion_swap_contacts(&g_ble_contacts);
    u32 n = mc_companion_poll_iter_for_link(COMP_LINK_BLE, g_frm_out, comp_iter_send_ble);
    mc_companion_swap_contacts(&g_ble_contacts);
    if (!n && g_ble_contacts.iter && comp_ble_can_reply()) {
        /* Insufficient MTU: never indicate a successfully completed list. */
        g_ble_contacts.iter = 0u;
        comp_ble_reply_error();
    }
}
#endif

#if !defined(ARCH_ARM)
extern void mc_wifi_rt_companion_push(const u8 *, u32) __attribute__((weak));

/* Iterator and client capability state belong to each transport. */
static u32 g_tcp_app_ver, g_tcp_iter, g_tcp_since, g_tcp_max_ts, g_tcp_session;
static u8 g_tcp_owner;
static u8 g_tcp_scope[16], g_tcp_unscoped;

static u32 comp_tcp_readonly_cli(const u8 *s, u32 n) {
    while (n && *s == ' ') { s++; n--; }
    while (n && (s[n-1] == 0 || s[n-1] == '\r' || s[n-1] == '\n' || s[n-1] == ' ')) n--;
    if (n > 4u && s[2] == '|') {
        s += 3u; n -= 3u;
        while (n && *s == ' ') { s++; n--; }
    }
    static const char *const reads[] = {
        "get wifi.ssid", "get wifi.enabled", "get wifi.status", "get wifi.ip",
        "get wifi.app", "get name", "get radio", "get tx",
        "get alert", "get tz.offset", "ver", "board"
    };
    for (u32 i = 0u; i < sizeof(reads)/sizeof(reads[0]); i++) {
        if (mc_str_eq(s, n, reads[i])) return 1u;
    }
    return 0u;
}

static void comp_swap_tcp_scope(void) {
    for (u32 i = 0u; i < 16u; i++) {
        u8 t = g_comp_send_scope[i]; g_comp_send_scope[i] = g_tcp_scope[i]; g_tcp_scope[i] = t;
    }
    u8 t = g_comp_send_unscoped; g_comp_send_unscoped = g_tcp_unscoped; g_tcp_unscoped = t;
}

u32 app_tcp_companion_peer(NodeState *node, const u8 *body, u32 len, u8 *out, u32 cap) {
    comp_swap_tcp_scope();
    u32 n = mc_mcep_handle_cmd(node, body, len, out, cap);
    comp_swap_tcp_scope();
    (void)mc_comp_txq_capture_pending(&g_comp_txq, &g_node_state, &g_comp_tx_pkt);
    return n;
}
static void comp_swap_tcp_cursor(void) {
    u32 t = g_comp_app_ver; g_comp_app_ver = g_tcp_app_ver; g_tcp_app_ver = t;
    t = g_comp_contact_iter; g_comp_contact_iter = g_tcp_iter; g_tcp_iter = t;
    t = g_comp_contact_since; g_comp_contact_since = g_tcp_since; g_tcp_since = t;
    t = g_comp_contact_max_ts; g_comp_contact_max_ts = g_tcp_max_ts; g_tcp_max_ts = t;
    t = g_comp_iter_session; g_comp_iter_session = g_tcp_session; g_tcp_session = t;
    u8 owner = g_comp_iter_owner; g_comp_iter_owner = g_tcp_owner; g_tcp_owner = owner;
}

void app_tcp_companion_reset(u32 version) {
    g_tcp_app_ver = version;
    g_tcp_iter = g_tcp_since = g_tcp_max_ts = g_tcp_session = 0u;
    g_tcp_owner = COMP_LINK_NONE;
    memset(g_tcp_scope, 0, sizeof(g_tcp_scope));
    g_tcp_unscoped = 0u;
}

/* Return the real compatibility/board data but never disclose the BLE PIN. */
u32 app_tcp_companion_device_info(const u8 *frame, u32 len, u8 *out, u32 cap) {
    if (len < 4u || frame[3] != CMD_DEVICE_QUERY) return 0u;
    comp_swap_tcp_cursor();
    u32 n = mc_companion_handle_frame(&g_node_state, frame, len, out, cap);
    comp_swap_tcp_cursor();
    if (n >= 11u) memset(out + 7u, 0, 4u);
    return n >= 11u ? n : 0u;
}

u32 app_tcp_companion(const u8 *frame, u32 len, u8 *out, u32 cap) {
    if (len < 4u) return 0u;
    /* Never expose arbitrary CLI, private key, PIN, signing or factory reset. */
    switch (frame[3]) {
    case CMD_APP_START:
    case CMD_GET_DEVICE_TIME:
    case CMD_SET_DEVICE_TIME:
    case CMD_GET_CONTACTS:
    case CMD_GET_CONTACT_BY_KEY:
    case CMD_GET_BATT_AND_STORAGE:
    case CMD_GET_DEFAULT_FLOOD_SCOPE:
    case CMD_GET_CHANNEL:
    case CMD_SYNC_NEXT_MESSAGE:
    case CMD_GET_STATS:
    case CMD_GET_TUNING_PARAMS:
    case CMD_GET_AUTOADD_CONFIG:
    case CMD_GET_ALLOWED_REPEAT_FREQ:
    case CMD_SEND_TXT_MSG:
    case CMD_SEND_CHANNEL_TXT_MSG:
    case CMD_SEND_CHANNEL_DATA:
    case CMD_RESET_PATH:
        break;
    case CMD_SET_FLOOD_SCOPE_KEY:
        if (!((len == 5u && frame[4] <= 1u) || (len == 21u && frame[4] == 0))) return 0u;
        break;
    case CMD_RUN_CLI_COMMAND:
        if (!comp_tcp_readonly_cli(frame + 4u, len - 4u)) return 0u;
        break;
    default: return 0u;
    }
    u8 old = g_comp_cli_non_serial;
    g_comp_cli_non_serial = 1u;
    comp_swap_tcp_cursor();
    comp_swap_tcp_scope();
    u32 n = mc_companion_handle_frame(&g_node_state, frame, len, out, cap);
    comp_swap_tcp_scope();
    comp_swap_tcp_cursor();
    g_comp_cli_non_serial = old;
    (void)mc_comp_txq_capture_pending(&g_comp_txq, &g_node_state, &g_comp_tx_pkt);
    return n;
}

#if defined(ARCH_XTENSA)
u32 app_tcp_inbox_depth(void) { return g_msgq_count; }
#endif
u32 app_tcp_contacts_next(u8 *out) {
    comp_swap_tcp_cursor();
    u32 n = mc_companion_poll_iter_frame(out);
    comp_swap_tcp_cursor();
    return n;
}
#endif

static void comp_send_push(const u8 *frame, u32 total_len) {
#if defined(ARCH_ARM)
    if (total_len > 3u) sd_ble_send_frame(frame + 3, total_len - 3u);
    hal_serial_write(frame, total_len);
#else
    hal_serial_write(frame, total_len);
    if (total_len > 3u) {
#if defined(ARCH_XTENSA)
        /* Leave two of the eight slots free for command replies under load. */
        u32 link = hal_s3_ble_link_info();
        if ((link & 0x30000u) == 0x30000u && (link >> 24) < 6u)
#endif
            hal_ble_send_frame(frame + 3, total_len - 3u);
        void (*tcp_push)(const u8 *, u32) =
            (void (*)(const u8 *, u32))mc_weak_ptr(mc_wifi_rt_companion_push);
        /* Only asynchronous events are eligible for TCP fan-out. */
        if (frame[3] >= 0x80u && tcp_push) tcp_push(frame, total_len);
    }
#endif
}

static u32 comp_iter_send_serial(const u8 *frame, u32 total_len) {
    hal_serial_write(frame, total_len);
    return 1u;
}

static u32 comp_iter_send_ble(const u8 *frame, u32 total_len) {
    if (total_len <= 3u) return 1u;
#if defined(ARCH_ARM)
    return sd_ble_send_frame(frame + 3, total_len - 3u);
#else
    return hal_ble_send_frame(frame + 3, total_len - 3u);
#endif
}

static void comp_wrap_and_reply(u32 body_len) {
    if (body_len == 0u) return;
    g_frm_out[0] = COMP_FRAME_OUT;
    g_frm_out[1] = (u8)(body_len & 0xFFu);
    g_frm_out[2] = (u8)(body_len >> 8);
    comp_send_reply(g_frm_out, body_len + 3u);
}

/* ============================================================================
 * UI Screen Mode Sync & Render
 * ============================================================================ */
static void comp_refresh_ui(u32 now_ms) {
#if defined(ARCH_ARM)
    if (g_comp_screen_dirty != 0u) {
        g_comp_screen_dirty = 0u;
        u8 sm = g_comp_screen_mode;
        u8 dt = board_config[BCFG_DISP_TYPE];
        if (sm == 2u) {
            g_ui_st[0] = 2u; /* mode = OFF */
            mc_wr_le32(g_ui_st + 8u, 0u);
        } else if (sm == 1u) {
            g_ui_st[0] = 1u; /* mode = MANUAL */
            g_ui_st[16] = 1u; /* manual_off */
            g_ui_st[2] = 0u; /* waking */
            mc_wr_le32(g_ui_st + 8u, 0u);
        } else if (dt >= 4u) {
            /* Auto on E-Paper: always on */
            g_ui_st[0] = 1u;
            g_ui_st[16] = 0u;
            mc_wr_le32(g_ui_st + 8u, 0u);
        } else {
            /* Auto on OLED/TFT: wake 60s */
            g_ui_st[0] = 0u;
            g_ui_st[16] = 0u;
            g_ui_st[2] = 0u;
            mc_wr_le32(g_ui_st + 8u, now_ms + UI_SCREEN_TIMEOUT_MS);
        }
    }
    if (g_ui_msg_count != g_comp_msg_lit) {
        g_comp_msg_lit = g_ui_msg_count;
        if (g_comp_screen_mode == 0u && g_ui_st[0] == 0u) {
            mc_wr_le32(g_ui_st + 8u, now_ms + UI_SCREEN_TIMEOUT_MS);
        }
    }
    if (mc_ui_render(g_ui_st, &g_node_state, now_ms, g_ui_fb) != 0u) {
        hal_display_blit_1bit(g_ui_fb);
    } else {
        hal_display_off();
    }
#elif defined(ARCH_RV32)
#if defined(TARGET_BOARD_XIAO_C6)
    (void)now_ms;
    g_comp_screen_dirty = 0u;
#else
    if (g_comp_screen_dirty != 0u) {
        g_comp_screen_dirty = 0u;
        u8 sm = g_comp_screen_mode;
        g_ui_st[20] = sm; /* UI_SCREEN_MODE */
        if (sm == 1u) {
            g_ui_st[30] = 1u; /* UI_MANUAL_OFF */
            mc_wr_le32(g_ui_st + 8u, 0u);
        } else {
            g_ui_st[30] = 0u;
            u32 lit = now_ms + UI_SCREEN_TIMEOUT_MS;
            if (lit == 0u) lit = 1u;
            mc_wr_le32(g_ui_st + 8u, lit);
        }
    }
    mc_ui_render(g_ui_st, &g_node_state, g_ui_fb);
#endif
#else /* ARCH_XTENSA */
    if (g_comp_screen_dirty != 0u) {
        g_comp_screen_dirty = 0u;
        u8 sm = g_comp_screen_mode;
        u8 dt = g_board_cfg[BCFG_OFF_DISPLAY_TYPE];
        if (sm == 2u) {
            mc_wr_le32(g_ui_st + 20u, 2u);
            mc_wr_le32(g_ui_st + 24u, 0u);
        } else if (sm == 1u) {
            mc_wr_le32(g_ui_st + 20u, 1u);
            g_ui_st[38] = 1u; /* manual_off */
            mc_wr_le32(g_ui_st + 24u, 0u);
            g_ui_st[7] = 0u;  /* waking */
        } else if (dt == 2u) {
            /* E-Paper auto -> always on */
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
    if (g_ui_msg_count != g_xt_msg_lit) {
        g_xt_msg_lit = g_ui_msg_count;
        if (g_comp_screen_mode == 0u && mc_rd_le32(g_ui_st + 20u) == 0u) {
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
 * Persisted "MCUI" v1/v2 Preferences (GPS, Clock, ScreenMode, Powersaving, TZ)
 * ============================================================================ */
static void comp_mcui_load(void) {
    u8 buf[8];
    i32 n = 0;
#if defined(ARCH_ARM)
    if (g_nrf_sim_flash_ptr != 0u) return;
    n = mc_storage_load_pair_safe((const FlashOps *)g_app_flash_ops, UI_PREFS_FLASH_A, UI_PREFS_FLASH_B, buf, 8u);
#else
    if (g_esp_sim_flash_ptr != 0u || g_esp_comp_base == 0u || g_esp_comp_size < 0xE000u) return;
    n = mc_storage_load_pair_safe(&g_esp_flash_ops,
                                  g_esp_comp_base + 0xC000u,
                                  g_esp_comp_base + 0xD000u, buf, 8u);
#endif
    if (n < 6) return;
    if (mc_rd_le32(buf) != UI_PREFS_MAGIC) return;
    u8 ver = buf[4];
    if (ver < 1u || ver > 2u) return;

    u8 flags = buf[5];
    u8 gps_en = (u8)(flags & 1u);
    g_comp_gps_en = gps_en;
    g_ui_gps_valid = gps_en ? 0u : 0xFFu;
    g_ui_gps_sats  = 0u;
    g_gps_cli_cfg.enabled = gps_en;
    g_gps_cli_cfg.hw_on   = gps_en;

    if (ver < 2u || n < 7) return;
    g_comp_ui_show_clock = (u8)((flags >> 1) & 1u);
    u8 sm = (u8)((flags >> 2) & 3u);
    if (sm <= 2u) {
        g_comp_screen_mode = sm;
        g_comp_screen_dirty = 1u;
    }
    if (flags & 0x10u) {
        g_node_state.flags |= NODE_FLAG_POWERSAVING;
    } else {
        g_node_state.flags = (u16)(g_node_state.flags & (u16)~NODE_FLAG_POWERSAVING);
    }
    i8 tz_q = (i8)buf[6];
    if (tz_q >= -48 && tz_q <= 56) {
        g_node_state.tz_quarter_hrs = tz_q;
        g_comp_tz_sec = (i32)tz_q * 900;
    }
}

static u32 s_contacts_dirty_ms;

static void comp_contacts_poll_save(u32 force) {
    if (g_comp_contacts_dirty == 0u) {
        s_contacts_dirty_ms = 0u;
        return;
    }
    u32 now_ms = hal_millis();
    if (!force) {
        if (s_contacts_dirty_ms == 0u) {
            s_contacts_dirty_ms = now_ms ? now_ms : 1u;
            return;
        }
        if ((u32)(now_ms - s_contacts_dirty_ms) < 2000u) return;
#if defined(ARCH_XTENSA)
        /* Defer ESP32-S3 SPI flash erase while BLE is connected (rsil 15 would stall link) */
        if (hal_ble_is_connected() != 0u) return;
#endif
    }
    u32 ok = 1u;
#if !defined(ARCH_RV32)
    hal_wdt_feed();
#endif
#if defined(ARCH_ARM)
    if (g_nrf_sim_flash_ptr == 0u && g_comp_mcrs_lent == 0u &&
        g_comp_mcrs_base != 0u && g_comp_mcrs_size != 0u) {
        ok = mc_companion_save_contacts((const FlashOps *)g_app_flash_ops,
                                        g_comp_mcrs_base, g_comp_mcrs_size);
    }
#else
    if (g_esp_sim_flash_ptr == 0u && g_esp_comp_base != 0u && g_esp_comp_size != 0u) {
        ok = mc_companion_save_contacts(&g_esp_flash_ops, g_esp_comp_base, g_esp_comp_size);
    }
#endif
#if !defined(ARCH_RV32)
    hal_wdt_feed();
#endif
    if (ok != 0u) {
        g_comp_contacts_dirty = 0u;
        s_contacts_dirty_ms = 0u;
    } else {
        s_contacts_dirty_ms = hal_millis();
    }
}

static void comp_persist_log_cb(const u8 *buf, u32 len) {
    if (buf && len > 0u) hal_serial_write(buf, len);
}

static McPersistRetry g_comp_channel_retry;

static void comp_channels_poll_save(u32 force) {
    if (g_comp_channels_dirty == 0u) return;
    u32 now = hal_millis();
    if (!force && g_comp_channel_retry.fail_streak != 0u &&
        (i32)(now - g_comp_channel_retry.next_retry_ms) < 0) return;
    u32 ok = 1u;
#if !defined(ARCH_RV32)
    hal_wdt_feed();
#endif
#if defined(ARCH_ARM)
    if (g_nrf_sim_flash_ptr == 0u && g_comp_mcrs_lent == 0u &&
        g_comp_mcrs_base != 0u && g_comp_mcrs_size >= 0x6000u)
        ok = mc_companion_save_channels((const FlashOps *)g_app_flash_ops,
                                        g_comp_mcrs_base, g_plan_buf);
#elif defined(ARCH_RV32)
    if (g_esp_sim_flash_ptr == 0u && g_esp_comp_base != 0u && g_esp_comp_size >= 0x6000u)
        ok = mc_companion_save_channels(&g_esp_flash_ops, g_esp_comp_base, g_app_ota_slot);
#else
    if (g_esp_sim_flash_ptr == 0u && g_esp_comp_base != 0u && g_esp_comp_size >= 0x6000u)
        ok = mc_companion_save_channels(&g_esp_flash_ops, g_esp_comp_base, g_nvm_stage);
#endif
#if !defined(ARCH_RV32)
    hal_wdt_feed();
#endif
    if (ok != 0u) {
        g_comp_channels_dirty = 0u;
        memset(&g_comp_channel_retry, 0, sizeof(g_comp_channel_retry));
    } else {
        u32 shift = g_comp_channel_retry.fail_streak;
        if (shift > 4u) shift = 4u;
        u32 wait = 2000u << shift;
        if (wait > 30000u) wait = 30000u;
        if (g_comp_channel_retry.fail_streak < 255u) g_comp_channel_retry.fail_streak++;
        g_comp_channel_retry.next_retry_ms = now + wait;
        void (*err_fn)(void) = (void (*)(void))mc_weak_ptr((void *)mc_stats_note_err_event);
        if (err_fn) err_fn();
        u8 line[96];
        u32 lpos = 0u;
        mc_buf_puts(line, sizeof(line), &lpos, "ERR: flash save failed (channels), retry in ");
        mc_buf_put_u32(line, sizeof(line), &lpos, mc_udiv32(wait + 999u, 1000u));
        mc_buf_puts(line, sizeof(line), &lpos, "s\r\n");
        comp_persist_log_cb(line, lpos);
    }
}

static void comp_identity_poll_save(u32 force) {
    if (g_comp_identity_dirty == 0u) return;
#if defined(ARCH_XTENSA)
    if (force == 0u && hal_ble_is_connected() != 0u) return;
#endif
    u8 idb[96];
    memcpy(idb, g_node_state.prv_key, 64u);
    memcpy(idb + 64u, g_node_state.pub_key, 32u);
    u32 ok = 0u;
#if defined(ARCH_ARM)
    if (g_nrf_sim_flash_ptr != 0u || g_comp_mcrs_lent != 0u ||
        g_comp_mcrs_base == 0u || g_comp_mcrs_size == 0u) {
        ok = 1u;
    } else {
        hal_wdt_feed();
        ok = mc_storage_save_pair_safe(g_app_flash_ops, g_comp_mcrs_base,
                                       g_comp_mcrs_base + 0x1000u, idb, 96u);
    }
#else
    if (g_esp_sim_flash_ptr != 0u || g_esp_comp_base == 0u || g_esp_comp_size <= 0x14000u) {
        ok = 1u;
    } else {
#if !defined(ARCH_RV32)
        hal_wdt_feed();
#endif
        ok = mc_storage_save_pair_safe(&g_esp_flash_ops, g_esp_comp_base,
                                       g_esp_comp_base + 0x1000u, idb, 96u);
    }
#endif
    if (ok != 0u) g_comp_identity_dirty = 0u;
}

/* A controlled reset can follow import before the normal save poll runs.
 * On S3, stop BLE before forcing a pending flash write. */
static void comp_reboot(void) {
#if defined(ARCH_XTENSA)
    if (g_comp_identity_dirty != 0u && hal_ble_is_connected() != 0u) {
        void (*stop)(void) = (void (*)(void))mc_weak_ptr((void *)hal_ble_stop);
        if (stop) stop();
    }
#endif
    comp_identity_poll_save(1u);
    hal_reboot();
}

static void comp_mcui_poll_save(u32 force) {
    comp_identity_poll_save(force);
    comp_contacts_poll_save(force);
    PowerSaveState *ps = (PowerSaveState *)mc_weak_ptr(&g_ps_state);
    if (ps && ps->prefs_dirty != 0u) {
        ps->prefs_dirty = 0u;
        g_comp_gps_dirty = 1u;
    }
#if defined(ARCH_XTENSA)
    /* Defer ESP32-S3 SPI flash erase while BLE is connected (rsil 15 would stall link) */
    if (force == 0u && hal_ble_is_connected() != 0u) return;
#endif
    comp_channels_poll_save(force);
#ifdef MC_ALERT_FEATURE
    if (g_cli_prefs.prefs_dirty == 0u) {
#if defined(ARCH_ARM)
        if (g_nrf_sim_flash_ptr == 0u && g_comp_mcrs_lent == 0u &&
            g_comp_mcrs_base != 0u && g_comp_mcrs_size >= 0x4000u)
            mc_alert_store_poll(&g_node_state, (const FlashOps *)g_app_flash_ops,
                                g_comp_mcrs_base, g_plan_buf);
#elif defined(ARCH_RV32)
        if (g_esp_sim_flash_ptr == 0u && g_esp_comp_base != 0u && g_esp_comp_size >= 0x4000u)
            mc_alert_store_poll(&g_node_state, &g_esp_flash_ops,
                                g_esp_comp_base, g_app_ota_slot);
#else
        if (g_esp_sim_flash_ptr == 0u && g_esp_comp_base != 0u && g_esp_comp_size >= 0x4000u)
            mc_alert_store_poll(&g_node_state, &g_esp_flash_ops,
                                g_esp_comp_base, g_nvm_stage);
#endif
    }
#endif
    if (g_comp_gps_dirty == 0u && g_cli_prefs.prefs_dirty == 0u) return;
    u32 now_ms = hal_millis();
    if (force != 0u) {
        g_comp_persist_retry.fail_streak   = 0u;
        g_comp_persist_retry.next_retry_ms = now_ms;
        g_comp_ui_retry.fail_streak        = 0u;
        g_comp_ui_retry.next_retry_ms      = now_ms;
    }
    if (g_cli_prefs.prefs_dirty != 0u) {
#if !defined(ARCH_RV32)
        hal_wdt_feed();
#endif
#if defined(ARCH_ARM)
        if (g_nrf_sim_flash_ptr == 0u && g_comp_mcrs_lent == 0u &&
            g_comp_mcrs_base != 0u && g_comp_mcrs_size >= 0x4000u) {
            mc_companion_flush_prefs(&g_node_state, (const FlashOps *)g_app_flash_ops,
                                     g_comp_mcrs_base, g_plan_buf, now_ms,
                                     &g_comp_persist_retry, comp_persist_log_cb);
        } else {
            g_cli_prefs.prefs_dirty = 0u;
        }
#elif defined(ARCH_RV32)
        if (g_esp_sim_flash_ptr == 0u && g_esp_comp_base != 0u && g_esp_comp_size >= 0x4000u) {
            mc_companion_flush_prefs(&g_node_state, &g_esp_flash_ops,
                                     g_esp_comp_base, g_app_ota_slot, now_ms,
                                     &g_comp_persist_retry, comp_persist_log_cb);
        } else {
            g_cli_prefs.prefs_dirty = 0u;
        }
#else
        if (g_esp_sim_flash_ptr == 0u && g_esp_comp_base != 0u && g_esp_comp_size >= 0x4000u) {
            mc_companion_flush_prefs(&g_node_state, &g_esp_flash_ops,
                                     g_esp_comp_base, g_nvm_stage, now_ms,
                                     &g_comp_persist_retry, comp_persist_log_cb);
        } else {
            g_cli_prefs.prefs_dirty = 0u;
        }
#endif
    }
    if (g_comp_gps_dirty == 0u) return;
    if (force == 0u && g_comp_ui_retry.fail_streak != 0u &&
        (i32)(now_ms - g_comp_ui_retry.next_retry_ms) < 0) {
        return;
    }

    u8 buf[8];
    mc_wr_le32(buf, UI_PREFS_MAGIC);
    buf[4] = 2u;
    u8 f = (u8)((g_comp_gps_en & 1u)
              | ((g_comp_ui_show_clock & 1u) << 1)
              | ((g_comp_screen_mode & 3u) << 2)
              | ((g_node_state.flags & NODE_FLAG_POWERSAVING) ? 0x10u : 0u));
    buf[5] = f;
    buf[6] = (u8)g_node_state.tz_quarter_hrs;
    buf[7] = 0u;

    u32 ui_ok = 1u;
#if defined(ARCH_ARM)
    if (g_nrf_sim_flash_ptr == 0u) {
        ui_ok = mc_storage_save_pair_safe(g_app_flash_ops, UI_PREFS_FLASH_A, UI_PREFS_FLASH_B, buf, 8u);
    }
#else
    if (g_esp_sim_flash_ptr == 0u && g_esp_comp_base != 0u && g_esp_comp_size >= 0xE000u) {
        ui_ok = mc_storage_save_pair_safe(&g_esp_flash_ops,
                                          g_esp_comp_base + 0xC000u,
                                          g_esp_comp_base + 0xD000u, buf, 8u);
    }
#endif
    if (ui_ok != 0u) {
        g_comp_gps_dirty = 0u;
        g_comp_ui_retry.fail_streak   = 0u;
        g_comp_ui_retry.next_retry_ms = 0u;
    } else {
        u32 shift = (u32)g_comp_ui_retry.fail_streak;
        if (shift > 4u) shift = 4u;
        u32 wait_ms = 2000u << shift;
        if (wait_ms > 30000u) wait_ms = 30000u;
        if (g_comp_ui_retry.fail_streak < 255u) g_comp_ui_retry.fail_streak++;
        g_comp_ui_retry.next_retry_ms = now_ms + wait_ms;
        mc_stats_note_err_event();
        u8 line[96];
        u32 lpos = 0u;
        mc_buf_puts(line, sizeof(line), &lpos, "ERR: flash save failed (ui), retry in ");
        mc_buf_put_u32(line, sizeof(line), &lpos, mc_udiv32(wait_ms + 999u, 1000u));
        mc_buf_puts(line, sizeof(line), &lpos, "s\r\n");
        comp_persist_log_cb(line, lpos);
    }
}

static u32 comp_flush_ble_bonds(void) {
#if defined(ARCH_ARM)
    const u8 *bptr = NULL;
    u32 blen = sd_ble_take_bonds_dirty(&bptr);
    if (blen > 0u && bptr != NULL) {
        u32 ok = 1u;
        if (g_nrf_sim_flash_ptr == 0u) {
            ok &= mc_storage_save_pair_safe(g_app_flash_ops, BLE_BONDS_FLASH_A, BLE_BONDS_FLASH_B, bptr, blen);
        }
        if (g_comp_mcrs_lent == 0u && g_comp_mcrs_base != 0u) {
            ok &= mc_storage_save_pair_safe(g_app_flash_ops,
                                            g_comp_mcrs_base + 0x8000u,
                                            g_comp_mcrs_base + 0x9000u, bptr, blen);
        }
        return ok;
    }
    return 1u;
#else
    const u8 *bptr = NULL;
    u32 blen = hal_ble_take_bonds_dirty(&bptr);
    if (blen > 0u && bptr != NULL && g_esp_sim_flash_ptr == 0u &&
        g_esp_comp_base != 0u && g_esp_comp_size >= 0xA000u) {
#if defined(ARCH_XTENSA)
        hal_wdt_feed();
#endif
        u32 ok = mc_storage_save_pair_safe(&g_esp_flash_ops,
                                           g_esp_comp_base + 0x8000u,
                                           g_esp_comp_base + 0x9000u, bptr, blen);
#if defined(ARCH_XTENSA)
        hal_wdt_feed();
#endif
        return ok;
    }
    return 1u;
#endif
}

static void comp_do_poweroff(u32 now_ms) {
#ifdef MC_ALERT_FEATURE
    mc_alert_silence();
#endif
    g_node_state.flags = (u16)(g_node_state.flags & (u16)~NODE_FLAG_POWEROFF);
#if defined(ARCH_ARM)
    comp_mcui_poll_save(1u);
    (void)comp_flush_ble_bonds();
    comp_refresh_ui(now_ms);
    if (g_nrf_sim_flash_ptr == 0u) {
        for (u32 i = 0u; i < 50u; i++) {
            hal_wdt_feed();
            hal_usbd_poll();
            hal_delay_ms(10u);
        }
        radio_sleep_hw();
        sd_ble_stop();
        hal_display_off();
        hal_delay_ms(10u);
        void (*pwr)(void) = (void (*)(void))mc_weak_ptr((void *)hal_power_off);
        if (pwr) pwr();
    }
#else
    if (g_esp_sim_flash_ptr == 0u) {
#if defined(ARCH_XTENSA)
        if (hal_ble_is_connected() != 0u) {
            hal_wdt_feed();
            for (u32 i = 0u; i < 12u; ++i) {
                hal_ble_poll(hal_millis());
                hal_delay_ms(10u);
            }
        } else {
            hal_delay_ms(100u);
        }
#else
        hal_delay_ms(100u);
#endif
        void (*bstop)(void) = (void (*)(void))mc_weak_ptr((void *)hal_ble_stop);
        if (bstop) bstop();
        (void)comp_flush_ble_bonds();
        comp_mcui_poll_save(1u);
        comp_refresh_ui(now_ms);
#if defined(ARCH_XTENSA)
        hal_wdt_feed();
#endif
        hal_delay_ms(400u);
        radio_sleep_hw();
#if defined(ARCH_XTENSA)
        void (*wslp)(void) = (void (*)(void))mc_weak_ptr((void *)hal_wifi_rf_sleep);
        if (wslp) wslp();
        app_off_ui();
        hal_delay_ms(10u);
#endif
        void (*pwr)(void) = (void (*)(void))mc_weak_ptr((void *)hal_power_off);
        if (pwr) pwr();
    } else {
        comp_mcui_poll_save(1u);
        comp_refresh_ui(now_ms);
    }
#endif
}

/* ============================================================================
 * Native BLE Config Sync & Poll
 * ============================================================================ */
void app_ui_mark_dirty(void) {
    comp_refresh_ui(hal_millis());
}

static void comp_sync_ble_cfg(void) {
#if defined(ARCH_ARM)
    if (g_comp_pin_dirty != 0u) {
        g_comp_pin_dirty = 0u;
        u32 pin = g_comp_ble_pin;
        if (pin == 0u && g_node_state.board_id == BOARD_PROMICRO) pin = 123456u;
        sd_ble_set_pin(pin);
    }
    if (g_comp_name_dirty != 0u) {
        g_comp_name_dirty = 0u;
        sd_ble_update_name(g_node_state.node_name, 0u);
    }
#else
    u32 pin = g_comp_ble_pin;
    if (pin == 0u) pin = 123456u;
    if (pin != g_ble_last_pin) {
        g_ble_last_pin = pin;
        hal_ble_set_pin(pin);
    }
    const u8 *nm = (g_comp_ble_name[0] != 0u) ? g_comp_ble_name : g_node_state.node_name;
    u32 diff = 0u;
    for (u32 i = 0u; i < 31u; i++) {
        if (nm[i] != g_ble_last_name[i]) { diff = 1u; break; }
        if (nm[i] == 0u) break;
    }
    if (diff) {
        u32 i = 0u;
        for (; i < 31u && nm[i] != 0u; i++) g_ble_last_name[i] = nm[i];
        g_ble_last_name[i] = 0u;
        hal_ble_update_name(nm, 0u);
    }
#endif
}

/* ============================================================================
 * OTA Request Post-Processing & Activation
 * ============================================================================ */
static void comp_ota_post_handle(u8 req_type, u32 now_ms) {
#if defined(ARCH_ARM)
    if (req_type != REQ_TYPE_OTA_DATA || (mc_rd_le32(g_ota_sess + 44u) & 15u) == 0u) {
        comp_refresh_ui(now_ms);
    }
#elif defined(ARCH_RV32)
    (void)req_type;
    comp_refresh_ui(now_ms);
    if (mc_rd_le32(g_ota_sess + 12u) != 0u) {
        if (g_esp_ota_reboot_req != 0u) {
            g_esp_ota_reboot_req = 0u;
            if (g_esp_sim_flash_ptr == 0u) {
                hal_delay_ms(100u);
                comp_reboot();
            }
        }
    }
#else /* ARCH_XTENSA */
    if (req_type != REQ_TYPE_OTA_DATA || (mc_rd_le32(g_ota_sess + 64u) & 15u) == 0u) {
        comp_refresh_ui(now_ms);
    }
    if (g_esp_ota_reboot_req != 0u) {
        g_esp_ota_reboot_req = 0u;
        if (g_esp_sim_flash_ptr == 0u) {
            hal_delay_ms(100u);
            comp_reboot();
        }
    }
#endif
}

/* ============================================================================
 * Binary Frame Dispatcher (USB / ARM BLE NUS)
 *   g_frm_in[0..plen+3): '<', len_lo, len_hi, body[0..plen-1]
 * ============================================================================ */
#if defined(ARCH_ARM) && defined(TARGET_BOARD_PROMICRO)
static void comp_promicro_erase_range(u32 base, u32 len) {
    for (u32 off = 0u; off + OTA_SECTOR_SIZE <= len; off += OTA_SECTOR_SIZE) {
        hal_wdt_feed();
        _app_fl_erase(NULL, base + off, OTA_SECTOR_SIZE);
    }
}

static void comp_promicro_wipe_storage(void) {
    comp_promicro_erase_range(0x0007B000u, 0x00002000u); /* legacy r90 identity pair */
    comp_promicro_erase_range(0x0008A000u, 0x00004000u); /* BLE bonds + UI prefs */
    comp_promicro_erase_range(0x0008F000u, 0x00042000u); /* Companion MCRS/MCLG + 0x9C000 */
    comp_promicro_erase_range(0x000D1000u, 0x00005000u); /* MCRS-LNT area 0 */
    comp_promicro_erase_range(0x000D9000u, 0x00011000u); /* RECORD + shared log / OTA trial */
    comp_promicro_erase_range(LFS_UPSTREAM_ADDR, LFS_UPSTREAM_SIZE); /* LittleFS */
}
#endif

static void comp_factory_erase_flash(void) {
    if (g_cli_prefs.erase_req == 0u) return;
    g_cli_prefs.erase_req = 0u;
    g_comp_identity_dirty = 0u; /* Do not recreate the identity on factory reset. */
#if defined(ARCH_ARM)
    if (g_nrf_sim_flash_ptr != 0u) return;
#if defined(TARGET_BOARD_PROMICRO)
    comp_promicro_wipe_storage();
#else
    if (g_comp_mcrs_lent == 0u && g_comp_mcrs_base != 0u) {
        u32 sz = (g_comp_mcrs_size != 0u) ? g_comp_mcrs_size : 0x10000u;
        for (u32 off = 0u; off + OTA_SECTOR_SIZE <= sz; off += OTA_SECTOR_SIZE) {
            hal_wdt_feed();
            _app_fl_erase(NULL, g_comp_mcrs_base + off, OTA_SECTOR_SIZE);
        }
    }
    _app_fl_erase(NULL, BLE_BONDS_FLASH_A, OTA_SECTOR_SIZE);
    _app_fl_erase(NULL, BLE_BONDS_FLASH_B, OTA_SECTOR_SIZE);
    _app_fl_erase(NULL, UI_PREFS_FLASH_A, OTA_SECTOR_SIZE);
    _app_fl_erase(NULL, UI_PREFS_FLASH_B, OTA_SECTOR_SIZE);
#endif
#else
    if (g_esp_sim_flash_ptr != 0u || g_esp_comp_base == 0u) return;
    u32 lim = g_esp_comp_size;
    for (u32 off = 0u; off + 0x1000u <= lim; off += 0x1000u) {
#if defined(ARCH_RV32)
        ((i32 (*)(void *, u32))(void *)g_esp_flash_ops.erase)(g_esp_flash_ops.ctx, g_esp_comp_base + off);
#else
        hal_wdt_feed();
        g_esp_flash_ops.erase(g_esp_flash_ops.ctx, g_esp_comp_base + off, 0x1000u);
#endif
    }
#endif
}

static void comp_dispatch_frame(u32 plen, u32 now_ms) {
    if (plen == 0u) return;
    comp_flush_pending_tx();

    const u8 *body = g_frm_in + 3;
    u8 op = body[0];
#if defined(ARCH_ARM) && defined(MC_ALERT_TINY)
    if (g_comp_reply_link && op == CMD_SYNC_NEXT_MESSAGE &&
        mc_alert_repeat_minutes && mc_alert_queue_waiting()) {
        mc_alert_ble_sync_request(hal_millis(), sd_ble_try_notify);
        return;
    }
#endif
#if defined(ARCH_ARM)
    if (g_comp_reply_link && op == CMD_SYNC_NEXT_MESSAGE && plen <= COMP_MAX_FRAME_SIZE) {
        mc_companion_ble_sync_request(now_ms, sd_ble_send_frame);
        return;
    }
#endif
#ifdef MC_COMP_T096_BADGE
    const u32 pending_before = op == CMD_SYNC_NEXT_MESSAGE ? mc_companion_ui_pending_messages() : 0u;
#endif

    /* 1. Binary OTA (0xF0..0xF6) вЂ” reply prefixed with req_type byte */
    if (op >= REQ_TYPE_OTA_BEGIN && op <= REQ_TYPE_OTA_MANIFEST) {
#if defined(ARCH_ARM)
        comp_set_ota_src(g_comp_reply_link ? "BLE" : "USB");
#else
        comp_set_ota_src("USB");
#endif
        g_frm_out[3] = op;
        u32 n = mc_ota_handle_req(g_ota_sess, op, body + 1, plen - 1u, g_frm_out + 4, 255u);
        if (n > 0u) comp_wrap_and_reply(n + 1u);
        comp_ota_post_handle(op, now_ms);
#if defined(ARCH_ARM)
        if (n > 0u) _app_apply_ota_if_ready();
#endif
        return;
    }

    /* 2. Platform-specific BLE ATT/SMP tunnel + MCRS v3 direct opcodes */
#if defined(ARCH_ARM)
#if defined(MC_ALERT_FEATURE) && MC_ALERT_HAS_PIEZO
    if (g_comp_reply_link && op == MCEP_OPCODE && plen >= 2u &&
        body[1] == MCEP_SUB_ALERT_FOCUS) {
        u32 n = mc_alert_focus_command(&g_node_state, body, plen, g_frm_out + 3, 244u);
        if (n) comp_wrap_and_reply(n);
        return;
    }
#endif
#if APP_HAS_SW_BLE_TUNNEL
    if (op == 0xB0u) {
        u32 n = mc_ble_handle_att(&g_ble_host, body + 1, plen - 1u, g_frm_out + 3, 251u);
        comp_wrap_and_reply(n);
        return;
    }
    if (op == 0xB1u) {
        u32 n = mc_ble_handle_smp(&g_ble_host, hal_millis(), body + 1, plen - 1u, g_frm_out + 3, 128u);
        comp_wrap_and_reply(n);
        return;
    }
#endif
#elif defined(ARCH_RV32)
    if (op == MCEP_OPCODE) {
        u32 n = mc_mcep_handle_cmd(&g_node_state, body, plen, g_frm_out + 3, 256u);
        comp_wrap_and_reply(n);
        return;
    }
    if (op == 'A') {
        comp_set_ota_src("BLE");
        u32 n = mc_ble_handle_att(&g_ble_host, body + 1, plen - 1u, g_frm_out + 3, 256u);
        comp_wrap_and_reply(n);
        if (g_ble_host.rx_len != 0u) {
            u32 rlen = g_ble_host.rx_len;
            g_ble_host.rx_len = 0u;
            mc_ble_build_notify(&g_ble_host, g_ble_host.rx_buf, rlen, g_ble_ntf, 260u);
        }
        return;
    }
    if (op == 'S') {
        u32 n = mc_ble_handle_smp(&g_ble_host, now_ms, body + 1, plen - 1u, g_frm_out + 3, 256u);
        comp_wrap_and_reply(n);
        return;
    }
#else /* ARCH_XTENSA */
    if (op == 0xE4u) {
        comp_set_ota_src("BLE");
        u32 n = mc_ble_handle_att(&g_ble_host, body + 1, plen - 1u, g_frm_out + 3, 256u);
        comp_wrap_and_reply(n);
        comp_flush_pending_tx();
        return;
    }
    if (op == 0xE6u) {
        u32 n = mc_ble_handle_smp(&g_ble_host, now_ms, body + 1, plen - 1u, g_frm_out + 3, 256u);
        comp_wrap_and_reply(n);
        comp_flush_pending_tx();
        return;
    }
    if (op == 0xE7u) {
        g_frm_out[3] = (u8)mc_ble_match_rpa(&g_ble_host, body + 1);
        comp_wrap_and_reply(1u);
        comp_flush_pending_tx();
        return;
    }
    if (op == MCEP_OPCODE) {
        u32 n = mc_mcep_handle_cmd(&g_node_state, body, plen, g_frm_out + 3, 256u);
        comp_wrap_and_reply(n);
        comp_flush_pending_tx();
        return;
    }
#endif

    /* 3. Standard Companion v14 (+ MCRS v3 on ARM) */
#if defined(ARCH_ARM)
    g_comp_cli_non_serial = (g_comp_reply_link != 0u) ? 1u : 0u;
    g_comp_active_link    = (g_comp_reply_link != 0u) ? COMP_LINK_BLE : COMP_LINK_SERIAL;
#else
    g_comp_cli_non_serial = 0u;
    g_comp_active_link    = COMP_LINK_SERIAL;
#endif
    u32 out_len = mc_companion_handle_frame(&g_node_state, g_frm_in, plen + 3u, g_frm_out, 260u);
    g_comp_cli_non_serial = 0u;
    g_comp_active_link    = COMP_LINK_SERIAL;
    (void)mc_comp_txq_capture_pending(&g_comp_txq, &g_node_state, &g_comp_tx_pkt);
    if (out_len > 0u) {
        comp_send_reply(g_frm_out, out_len);
        comp_sync_ble_cfg();
#if defined(ARCH_ARM)
        if (g_comp_screen_dirty != 0u
#ifdef MC_COMP_T096_BADGE
            || (op == CMD_SYNC_NEXT_MESSAGE && pending_before != mc_companion_ui_pending_messages())
#endif
        ) comp_refresh_ui(hal_millis());
#elif defined(ARCH_XTENSA)
        comp_flush_pending_tx();
        if (g_node_state.flags & NODE_FLAG_RADIO_DIRTY) {
            g_node_state.flags = (u16)(g_node_state.flags & (u16)~NODE_FLAG_RADIO_DIRTY);
            radio_init_hw(&g_node_state.radio);
        }
        if (g_node_state.flags & NODE_FLAG_ADVERT) comp_send_advert();
        if (g_node_state.flags & NODE_FLAG_POWEROFF) comp_do_poweroff(now_ms);
#endif
    }
}

/* ============================================================================
 * Native BLE Polling (ARM SoftDevice / ESP32-C6 / ESP32-S3)
 * ============================================================================ */
#if !defined(ARCH_ARM)
/* One validated v14 request. Caller owns the shared USB/BLE scratch buffers. */
static void comp_ble_handle_legacy(const u8 *frame, u32 plen) {
#if defined(ARCH_XTENSA)
    const u8 op = frame[0];
    if (op == CMD_SYNC_NEXT_MESSAGE) {
        ++g_inbox_events[3];
        mc_companion_ble_sync_request(hal_millis(), hal_ble_send_frame);
        if (g_comp_ble_msg_sync_pending && comp_ble_can_reply()) {
            /* The queue had room, so the record did not fit this MTU. */
            mc_companion_ble_sync_cancel();
            comp_ble_reply_error();
        }
        return;
    }
    if (op == CMD_APP_START) ++g_ble_hello[0];
    if (op == CMD_DEVICE_QUERY) ++g_ble_hello[2];
    mc_companion_swap_contacts(&g_ble_contacts);
#endif
    g_frm_in[0] = COMP_FRAME_IN;
    g_frm_in[1] = (u8)plen;
    g_frm_in[2] = (u8)(plen >> 8);
    memcpy(g_frm_in + 3, frame, plen);
    g_comp_cli_non_serial = 1u;
    g_comp_active_link = COMP_LINK_BLE;
    u32 n = mc_companion_handle_frame(&g_node_state, g_frm_in, plen + 3u, g_frm_out, 260u);
    g_comp_active_link = COMP_LINK_SERIAL;
    g_comp_cli_non_serial = 0u;
#if defined(ARCH_XTENSA)
    mc_companion_swap_contacts(&g_ble_contacts);
#endif
    (void)mc_comp_txq_capture_pending(&g_comp_txq, &g_node_state, &g_comp_tx_pkt);
    if (n < 4u) return;
#if defined(ARCH_XTENSA)
    if (!hal_ble_send_frame(g_frm_out + 3, n - 3u)) {
        if (op == CMD_GET_CONTACTS) g_ble_contacts.iter = 0u;
        comp_ble_reply_error();
    } else if (op == CMD_APP_START && g_frm_out[3] == RESP_CODE_SELF_INFO) {
        ++g_ble_hello[1];
    } else if (op == CMD_DEVICE_QUERY && g_frm_out[3] == RESP_CODE_DEVICE_INFO) {
        ++g_ble_hello[3];
    }
#else
    hal_ble_send_frame(g_frm_out + 3, n - 3u);
#endif
}
#endif

static void comp_poll_ble(u32 now_ms) {
#if defined(ARCH_ARM)
    sd_ble_poll(now_ms);
#ifdef MC_COMP_T096_BADGE
    const u32 pending_before = mc_companion_ui_pending_messages();
#endif
    if (!sd_ble_is_connected()) {
#ifdef MC_ALERT_TINY
        mc_alert_clear_focus();
        g_comp_ble_sync_pending = 0u;
#endif
        mc_companion_ble_sync_cancel();
        mc_companion_cancel_iter(COMP_LINK_BLE);
    }
#ifdef MC_ALERT_TINY
    mc_alert_repeat_tick(&g_node_state, sd_ble_alert_has_link());
    /* Do not reorder later replies ahead of a pending pull. The bounded
     * retry does not stall the client indefinitely on a missing subscription. */
    if (mc_alert_ble_sync_poll(now_ms, sd_ble_try_notify)) return;
#endif
    if (mc_companion_ble_sync_poll(now_ms, sd_ble_send_frame)) return;
    if (g_ui_ble_redraw != 0u) {
        g_ui_ble_redraw = 0u;
        comp_refresh_ui(now_ms);
    }

    (void)comp_flush_ble_bonds();

    for (;;) {
        /* F-COMP-002/B6: defer BLE RX while the USB frame assembler owns g_frm_in. */
        if (g_frm_state != 0u) break;
        u32 n = sd_ble_recv_frame(g_frm_in + 3, 244u);
        if (n == 0u) break;
        g_frm_in[0] = COMP_FRAME_IN;
        g_frm_in[1] = (u8)(n & 0xFFu);
        g_frm_in[2] = (u8)(n >> 8);
        g_comp_reply_link = 1u;
        comp_dispatch_frame(n, now_ms);
        mc_powersave_note_activity(now_ms, 1500u);
#ifdef MC_ALERT_TINY
        if (g_comp_ble_sync_pending) break;
#endif
        if (g_comp_ble_msg_sync_pending) break;
    }
#ifdef MC_COMP_T096_BADGE
    /* Once per drain burst; do not restart the history-driven screen wake timer. */
    if (pending_before != mc_companion_ui_pending_messages()) comp_refresh_ui(hal_millis());
#endif
#else
    hal_ble_poll(now_ms);
    if (hal_ble_is_connected() == 0u) {
#if defined(MC_ALERT_FEATURE) && MC_ALERT_HAS_PIEZO
        mc_alert_clear_focus();
#endif
        mc_companion_ble_sync_cancel();
        mc_companion_cancel_iter(COMP_LINK_BLE);
    }
#if defined(MC_ALERT_FEATURE) && MC_ALERT_HAS_PIEZO
    mc_alert_repeat_tick(&g_node_state, hal_ble_is_connected());
#endif
#if defined(ARCH_XTENSA)
    if (g_ble_iter_epoch != g_s3_link_epoch || !hal_ble_is_connected()) {
        g_ble_iter_epoch = g_s3_link_epoch;
        g_ble_contacts.iter = 0u;
        mc_companion_ble_sync_cancel();
    }
#endif
    if (mc_companion_ble_sync_poll(now_ms, hal_ble_send_frame)) return;

    /* Persist BLE LESC bonds (deferred while connected on ESP32-S3) */
#if defined(ARCH_XTENSA)
    if (hal_ble_is_connected() == 0u)
#endif
    {
        (void)comp_flush_ble_bonds();
    }

    for (;;) {
        /* F-COMP-002/B6: defer BLE RX while the USB frame assembler owns g_frm_in. */
        if (g_frm_state != 0u) break;
#if defined(ARCH_XTENSA)
        /* Leave the request queued until the reply path is usable. */
        if (!comp_ble_can_reply()) break;
#endif
        u32 plen = hal_ble_recv_frame(g_ble_rx_frame, 256u);
        if (plen == 0u) break;
        mc_powersave_note_activity(now_ms, 3000u);
        u8 op = g_ble_rx_frame[0];

#if defined(MC_ALERT_FEATURE) && MC_ALERT_HAS_PIEZO
        if (op == MCEP_OPCODE && plen >= 2u && g_ble_rx_frame[1] == MCEP_SUB_ALERT_FOCUS) {
            u32 n = mc_alert_focus_command(&g_node_state, g_ble_rx_frame, plen, g_ble_tx_frame, 244u);
            if (n > 0u) hal_ble_send_frame(g_ble_tx_frame, n);
            continue;
        }
#endif


        if (op >= REQ_TYPE_OTA_BEGIN && op <= REQ_TYPE_OTA_MANIFEST) {
            comp_set_ota_src("BLE");
            g_ble_tx_frame[0] = op;
            u32 n = mc_ota_handle_req(g_ota_sess, op, g_ble_rx_frame + 1, plen - 1u, g_ble_tx_frame + 1, 255u);
            if (n > 0u) hal_ble_send_frame(g_ble_tx_frame, n + 1u);
#if defined(ARCH_XTENSA)
            comp_refresh_ui(now_ms);
#endif
        } else if (op == MCEP_OPCODE) {
            comp_flush_pending_tx();
            u32 n = mc_mcep_handle_cmd(&g_node_state, g_ble_rx_frame, plen, g_ble_tx_frame, 256u);
            if (n > 0u) hal_ble_send_frame(g_ble_tx_frame, n);
            comp_flush_pending_tx();
        } else if (plen <= COMP_MAX_FRAME_SIZE) {
            comp_flush_pending_tx();
#if !defined(ARCH_XTENSA)
            if (op == CMD_SYNC_NEXT_MESSAGE) {
                mc_companion_ble_sync_request(now_ms, hal_ble_send_frame);
                if (g_comp_ble_msg_sync_pending) break;
                continue;
            }
#endif
            comp_ble_handle_legacy(g_ble_rx_frame, plen);
            if (g_comp_ble_msg_sync_pending) break;
            comp_sync_ble_cfg();
            comp_flush_pending_tx();
#if defined(ARCH_XTENSA)
            if (g_node_state.flags & NODE_FLAG_RADIO_DIRTY) {
                g_node_state.flags = (u16)(g_node_state.flags & (u16)~NODE_FLAG_RADIO_DIRTY);
                radio_init_hw(&g_node_state.radio);
            }
            if (g_node_state.flags & NODE_FLAG_ADVERT) comp_send_advert();
#endif
        }
    }
#endif
}

/* ============================================================================
 * Telemetry Refresh (Battery mV + Internal Die Temp + CayenneLPP)
 * ============================================================================ */
static u32 comp_is_ext_powered(void) {
#if defined(ARCH_ARM)
    u32 (*usb_fn)(void) = (u32 (*)(void))mc_weak_ptr((void *)sd_usbregstatus_get);
    return (usb_fn && (usb_fn() & 1u) != 0u) ? 1u : 0u;
#else
    PowerSaveState *ps = (PowerSaveState *)mc_weak_ptr(&g_ps_state);
    return (ps && ps->usb_active != 0u) ? 1u : 0u;
#endif
}

static void comp_check_batt_cutoff(void) {
    u32 act = mc_batt_cutoff_check(&g_node_state, g_node_state.batt_mv,
                                   comp_is_ext_powered(), &g_batt_low_streak);
    if (act == 2u) {
        g_low_batt_sleep_req = 1u;
    }
}

static void comp_sample_telemetry(u32 sample_temp) {
    u32 mv = hal_read_batt_mv();
    g_node_state.batt_mv = (u16)mv;
#if defined(ARCH_ARM)
    u32 pos = mc_lpp_add_volt(g_telem_buf, 128u, 0u, 1u, (i32)mv);
    if (sample_temp) {
        i32 t = hal_read_temp_dC();
        if (t != (i32)MC_TEMP_INVALID) {
            g_node_state.temp_dc = (i16)t;
            g_node_state.temp_valid = 1u;
            mc_lpp_add_temp(g_telem_buf, 128u, pos, 1u, t);
        }
    }
#elif defined(ARCH_RV32)
    mc_lpp_add_volt(g_telem_buf, 64u, 1u, (i32)mc_udiv32(mv, 10u));
    if (sample_temp) {
        i32 t = hal_read_temp_dC();
        if (t != (i32)MC_TEMP_INVALID) {
            g_node_state.temp_dc = (i16)t;
            g_node_state.temp_valid = 1u;
        }
    }
    if (g_node_state.temp_valid != 0u) {
        mc_lpp_add_temp(g_telem_buf + 4, 60u, 1u, (i32)g_node_state.temp_dc);
    }
#else /* ARCH_XTENSA */
    u32 pos = mc_lpp_add_volt(g_telem_buf, 0u, 64u, 1u, (i32)mc_udiv32(mv, 10u));
    if (sample_temp) {
        i32 t = hal_read_temp_dC();
        if (t != (i32)MC_TEMP_INVALID) {
            g_node_state.temp_dc = (i16)t;
            g_node_state.temp_valid = 1u;
            mc_lpp_add_temp(g_telem_buf, pos, 64u, 1u, t);
        }
    }
#endif
}

/* ============================================================================
 * Button Action Handler (GPS Toggle / OTA Check-Reboot / Self-Advert)
 * ============================================================================ */
#if !defined(TARGET_BOARD_XIAO_C6)
static void comp_toggle_gps(void) {
    if (g_ui_gps_valid == 0xFFu) {
        g_ui_gps_valid = 0u;
        g_comp_gps_en = 1u;
        g_gps_cli_cfg.enabled = 1u;
        g_gps_cli_cfg.hw_on   = 1u;
        g_gps_cli_cfg.win_start_ms = hal_millis();
        g_gps_cli_cfg.fix_at_ms    = 0u;
    } else {
        g_ui_gps_valid = 0xFFu;
        g_ui_gps_sats  = 0u;
        g_comp_gps_en = 0u;
        g_gps_cli_cfg.enabled = 0u;
        g_gps_cli_cfg.hw_on   = 0u;
        g_gps_cli_cfg.flags  &= (u8)~0x02u;
    }
    g_comp_gps_dirty = 1u;
    g_cli_prefs.prefs_dirty = 1u;
}
#endif

static void comp_poll_button(u32 now_ms) {
#if defined(ARCH_ARM)
    i32 ev = app_poll_button(board_config, g_ui_btn, g_ui_st, now_ms);
    if (ev == 0) return;
    mc_powersave_note_activity(now_ms, 3000u);
    if (ev > 0) {
        u32 act = mc_ui_handle_intent(g_ui_st, (u32)ev, MC_ADV_TYPE_CHAT, now_ms);
        if (act == 1u) {
            g_node_state.flags |= NODE_FLAG_POWEROFF;
        } else if (act == 2u) {
            mc_ui_msg_next();
        } else if (act == 5u) {
            comp_toggle_gps();
        } else if (act == 6u) {
            _app_apply_ota_if_ready();
            mc_fwpull_trigger(&g_node_state, g_ota_sess, now_ms, 1u);
        } else if (act == 7u) {
            g_node_state.flags |= NODE_FLAG_ADVERT;
            mc_companion_note_advert(&g_node_state);
        }
    }
    comp_refresh_ui(now_ms);
#elif defined(ARCH_RV32)
#if defined(TARGET_BOARD_XIAO_C6)
    (void)now_ms;
#else
    u32 ev = app_poll_button(g_ui_st, now_ms);
    if (ev == 0u) return;
    mc_powersave_note_activity(now_ms, 3000u);
    if (ev == 3u) {
        u8 page = g_ui_st[21]; /* UI_PAGE_IDX */
        if (page == 0u) {
            g_node_state.flags |= NODE_FLAG_POWEROFF;
        } else if (page == 1u) {
            mc_ui_msg_next();
        } else if (page == 4u) {
            comp_toggle_gps();
        } else if (page == 5u) {
            if ((u8)g_ui_ota_state == OTA_UI_READY) {
                g_node_state.flags |= NODE_FLAG_REBOOT;
            } else {
                mc_fwpull_trigger(&g_node_state, g_ota_sess, now_ms, 1u);
            }
        } else if (page == 6u) {
            g_node_state.flags |= NODE_FLAG_ADVERT;
            mc_companion_note_advert(&g_node_state);
        }
    }
    comp_refresh_ui(now_ms);
#endif
#else /* ARCH_XTENSA */
    i32 ev = app_poll_button(g_ui_st, now_ms);
    if (ev != 0) {
        mc_powersave_note_activity(now_ms, 3000u);
        if (ev > 0) {
            u32 act = mc_rd_le32(g_ui_st + 44u); /* UI_OFF_ACTION */
            if (act == 0x11u) {
                mc_wr_le32(g_ui_st + 44u, 0u);
                g_node_state.flags |= NODE_FLAG_POWEROFF;
            } else if (act == 0x12u) {
                mc_wr_le32(g_ui_st + 44u, 0u);
                mc_ui_msg_next();
            } else if (act == 0x15u) {
                mc_wr_le32(g_ui_st + 44u, 0u);
                comp_toggle_gps();
            } else if (act == 0x16u) {
                mc_wr_le32(g_ui_st + 44u, 0u);
                if ((u8)g_ui_ota_state == OTA_UI_READY) {
                    g_esp_ota_reboot_req = 1u;
                } else {
                    mc_fwpull_trigger(&g_node_state, g_ota_sess, now_ms, 1u);
                }
            } else if (act == 0x17u) {
                mc_wr_le32(g_ui_st + 44u, 0u);
                g_node_state.flags |= (NODE_FLAG_ADVERT | NODE_FLAG_ADVERT_FLOOD);
                mc_companion_note_advert(&g_node_state);
            }
        }
        comp_refresh_ui(now_ms);
        return;
    }

    mc_companion_ota_check_poll(&g_node_state);
    u32 need_ui = 0u;
    u32 *pin_act = (u32 *)mc_weak_ptr(&g_ui_ble_pin_active);
    if (pin_act && *pin_act != g_ble_pin_ui_prev) {
        g_ble_pin_ui_prev = *pin_act;
        need_ui = 1u;
    } else if (g_comp_screen_dirty != 0u) {
        need_ui = 1u;
    } else if (g_comp_ts_dirty != 0u) {
        g_comp_ts_dirty = 0u;
        need_ui = 1u;
    } else if ((now_ms - g_last_ui_ms) >= 1000u) {
        need_ui = 1u;
    }
    if (need_ui) {
        g_last_ui_ms = now_ms;
        comp_refresh_ui(now_ms);
    }
#endif
}

/* ============================================================================
 * LoRa Radio RX Pipeline
 * ============================================================================ */
static void comp_poll_radio_rx(u32 now_ms) {
    i8 snr = 0;
    u8 rssi = 0;
    i32 n = radio_poll_rx_hw(g_radio_buf, 255u, &snr, &rssi);
    if (n == -1 || n == -2) {
        mc_stats_note_rx_err(&g_node_state);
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

    /* Emit PUSH_CODE_LOG_RX_DATA (0x88) BEFORE SeenTable dedup so repeater echoes reach app */
    if (raw_len <= 173u) {
        g_frm_out[0] = COMP_FRAME_OUT;
        g_frm_out[1] = (u8)(raw_len + 3u);
        g_frm_out[2] = 0u;
        g_frm_out[3] = PUSH_CODE_LOG_RX_DATA;
        g_frm_out[4] = (u8)snr;
        g_frm_out[5] = (u8)(-(i32)rssi);
        memcpy(g_frm_out + 6, g_radio_buf, raw_len);
        comp_send_push(g_frm_out, raw_len + 6u);
    }

    if (!mc_packet_parse(g_radio_buf, raw_len, &g_pkt)) {
        mc_stats_note_rx_err(&g_node_state);
        return;
    }
    g_pkt.snr = snr;
    g_pkt.rssi = rssi;

    /* Preserve incoming path_len before mc_mesh_route_rx appends our hop (client_repeat) */
    u8 orig_plen = g_pkt.path_len;
    u32 route_act = mc_mesh_route_rx(&g_node_state, &g_pkt);
    if (route_act == ROUTE_DROP) return;
    u8 fwd_plen = g_pkt.path_len;
    g_pkt.path_len = orig_plen;

    u32 ui_dirty = 0u;
    u32 consumed = 0u;

    if (mc_fwpull_rx_response(&g_node_state, g_ota_sess, &g_pkt, now_ms) != 0u) {
        ui_dirty = 1u;
        consumed = 1u;
    }

#if !defined(ARCH_ARM)
    u8 ptype = (u8)((g_pkt.header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    u32 ts_res = consumed ? 0u : mc_timesync_rx_packet(&g_node_state, &g_pkt);
    if (ts_res != 0u) {
        if (ts_res == 2u) ui_dirty = 1u;
        if (ptype == MC_PT_GRP_DATA || ptype == MC_PT_RESPONSE || ptype == MC_PT_PATH) {
            consumed = 1u;
        }
    }
    if (!consumed) {
        if (ptype == MC_PT_TXT_MSG && g_pkt.payload_len >= 6u) {
            mc_flood_guard_check(g_flood_guard, 1u, g_pkt.payload, now_ms, 0u, 0u);
        }
    }
#endif

    if (!consumed) {
        u32 push_len = mc_companion_rx_packet(&g_node_state, &g_pkt, g_frm_out, &g_ack_pkt);
#if defined(ARCH_XTENSA)
        if (ptype == MC_PT_GRP_TXT) ++g_inbox_events[0];
        if (push_len == 4u && g_frm_out[3] == PUSH_CODE_MSG_WAITING) {
            if (ptype == MC_PT_GRP_TXT) ++g_inbox_events[1];
            if (ptype == MC_PT_TXT_MSG) ++g_inbox_events[2];
        }
#endif
        if (push_len > 0u) {
            comp_send_push(g_frm_out, push_len);
            ui_dirty = 1u;
        } else if (g_comp_ts_dirty != 0u) {
            g_comp_ts_dirty = 0u;
            ui_dirty = 1u;
        }

        if (g_ack_pkt.payload_len != 0u) {
            if (mc_comp_txq_push_ack(&g_comp_txq, &g_ack_pkt, now_ms,
                                     g_comp_ack_delay_ms, g_comp_multi_acks) != 0u &&
                g_comp_ack_delay_ms == 0u) {
                comp_flush_pending_tx();
            }
        }
    }

    if (!consumed && route_act >= ROUTE_FORWARD_FLOOD && g_comp_rx_consumed == 0u) {
        g_pkt.path_len = fwd_plen;
#if defined(ARCH_ARM)
        hal_delay_ms(50u);
#endif
        comp_tx_packet(&g_pkt);
    }

    if (ui_dirty) {
        comp_refresh_ui(hal_millis());
    }
}

/* ============================================================================
 * USB Serial v14 Binary Frame + NMEA Parser (400 ms inter-byte timeout)
 * ============================================================================ */
#if defined(ARCH_XTENSA)
extern void hal_ble_diag(u32 *out4);
extern void hal_s3_ble_diag_coex(u32 *out7);
extern volatile u32 g_s3_supervision_ms;
extern u32 hal_s3_wifi_txq_sample(u32 *ticket);
extern u32 hal_s3_ble_rearm_idle(void);
extern u32 mc_wifi_rt_ble_recovery_safe(u32 now_ms);
extern u32 hal_s3_ble_snapshot_bonds(const u8 **out_ptr, u32 *dirty);
extern void hal_s3_ble_mark_bonds_dirty(void);

static McBleRecovery g_comp_ble_recovery;
static u32 g_comp_ble_rearms;
static u32 g_comp_ble_restarts;
static u32 g_comp_ble_last_recovery;
static u32 g_comp_ble_irq_before_recovery;

static u32 g_comp_ble_last_sample;
static u32 g_comp_ble_ctrl_at_stall;
static u32 g_comp_ble_irqmask_at_stall;


static void comp_watch_ble_irq(u32 now_ms) {
    if ((u32)(now_ms - g_comp_ble_last_sample) < 250u) return;
    g_comp_ble_last_sample = now_ms;
    u32 h[4], c[7];
    hal_ble_diag(h);
    hal_s3_ble_diag_coex(c);
    /* Never reset during an OTA transfer, a serial command frame, or
       or while reboot, erase or poweroff is pending. Re-evaluate the
       live link and progress after each complete ROM scheduler poll. */
    u32 enabled = c[0] && (c[6] & (1u << 13)) && !g_esp_ota_reboot_req &&
                  !g_cli_prefs.erase_req && !g_low_batt_sleep_req && !g_comp_explicit_save_req &&
                  !(g_node_state.flags & (NODE_FLAG_REBOOT | NODE_FLAG_POWEROFF)) &&
                  g_ui_ota_state == 0u && !mc_ota_session_busy(g_ota_sess) &&
                  !mc_fwpull_transfer_busy() && mc_wifi_rt_ble_recovery_safe(now_ms) &&
                  g_frm_state == 0u && g_line_len == 0u;
    g_comp_ble_recovery.supervision_ms = g_s3_supervision_ms;
    u32 action = mc_ble_recovery_tick(&g_comp_ble_recovery, now_ms, c[4],
                                     h[2] >> 16u, enabled,
                                     (h[1] >> 8u) & 1u, h[1] & 1u, c[1]);
    if (action == MC_BLE_RECOVERY_NONE) return;
    if (g_esp_sim_flash_ptr == 0u) {
        /* ESP32-S3 RWBLE control and IRQ mask are non-clearing reads. */
        g_comp_ble_ctrl_at_stall = *(volatile const u32 *)0x60031000u;
        g_comp_ble_irqmask_at_stall = *(volatile const u32 *)0x6003100Cu;
    }
    g_comp_ble_last_recovery = now_ms;
    g_comp_ble_irq_before_recovery = c[4];
    if (action == MC_BLE_RECOVERY_REARM) {
        if (hal_s3_ble_rearm_idle()) g_comp_ble_rearms++;
        return;
    }
    /* Reuse normal stop/start and carry all pairing state in RAM. Stop
       may deliver one final HCI event and briefly retune shared Wi-Fi RF. */
    hal_wdt_feed();
    hal_ble_stop();
    const u8 *pairs = NULL;
    u32 dirty = 0u;
    u32 n = hal_s3_ble_snapshot_bonds(&pairs, &dirty);
    if (pairs && n && n <= sizeof(g_ble_bonds_buf)) memcpy(g_ble_bonds_buf, pairs, n);
    else n = 0u;
    const u8 *name = (g_comp_ble_name[0] != 0u) ? g_comp_ble_name : g_node_state.node_name;
    u32 pin = g_comp_ble_pin ? g_comp_ble_pin : 123456u;
    comp_strlcpy(g_ble_last_name, (const char *)name, sizeof(g_ble_last_name));
    g_ble_last_pin = pin;
    hal_ble_start(name, pin, n ? g_ble_bonds_buf : NULL, n, 0u);
    if (dirty && n) hal_s3_ble_mark_bonds_dirty();
    hal_wdt_feed();
    g_comp_ble_restarts++;
}


static void comp_report_wifi_serial(u32 link) {
    extern void mc_wifi_rt_coex_diag(u32 out[16]);
    extern void mc_wifi_rt_link_stats(u32 out[8]);
    extern void mc_wifi_rt_comp_diag(u32 out[20]);
    extern void mc_wifi_rt_rx_diag(u32 out[20]);
    extern void mc_wifi_rt_inbox_diag(u32 out[20]);
    extern u32 mc_wifi_rt_dhcp_rejected(void);
    extern volatile u32 g_s3_att_diag[3];
    static const char hex[] = "0123456789abcdef";
    u32 words[20];
    u32 count = link ? 20u : 16u;
    u8 out[7u + 20u * 9u + 2u];
    u32 pos = 7u;
    if (link == 5u) {
        extern volatile u32 g_s3_phase_stats[8], g_s3_rf_track_ms;
        extern volatile u32 g_s3_rf_track_timeouts;
        /* Last negotiated interval (1.25 ms units) and latency, last and
         * total durations (ms) per radio, all and BLE-favoured grants. */
        words[0] = 1u;
        for (u32 i = 0u; i < 8u; ++i) words[1u+i] = g_s3_phase_stats[i];
        words[9] = g_s3_rf_track_ms;
        words[10] = g_s3_rf_track_timeouts;
        words[11] = g_comp_ble_restarts;
        words[12] = g_comp_ble_rearms;
        words[13] = g_comp_ble_last_recovery;
        words[14] = g_comp_ble_recovery.last_progress_ms;
        words[15] = g_comp_ble_recovery.last_irq_ms;
        words[16] = g_s3_link_epoch;
        words[17] = g_s3_supervision_ms;
        words[18] = hal_s3_ble_link_info();
        words[19] = g_comp_ble_irq_before_recovery;
        memcpy(out, "[COEX] ", 7u);
    } else if (link == 4u) {
        mc_wifi_rt_inbox_diag(words);
        memcpy(words + 15u, g_inbox_events, sizeof(g_inbox_events));
        memcpy(out, "[WMSG] ", 7u);
    } else if (link == 3u) {
        mc_wifi_rt_rx_diag(words);
        memcpy(out, "[WRXD] ", 7u);
    } else if (link == 2u) {
        mc_wifi_rt_comp_diag(words);
        memcpy(out, "[WTCP] ", 7u);
    } else if (link) {
        words[0] = 1u;
        words[1] = hal_s3_ble_link_info();
        words[2] = g_s3_supervision_ms;
        words[3] = mc_ble_stall_limit(words[2]);
        memcpy(words + 4, g_ble_hello, sizeof(g_ble_hello));
        mc_wifi_rt_link_stats(words + 8);
        words[16] = mc_wifi_rt_dhcp_rejected();
        for (u32 i = 0u; i < 3u; ++i) words[17u+i] = g_s3_att_diag[i];
        memcpy(out, "[LINK] ", 7u);
    } else {
        mc_wifi_rt_coex_diag(words);
        memcpy(out, "[WIFI] ", 7u);
    }
    for (u32 i = 0u; i < count; i++) {
        for (u32 n = 0u; n < 8u; n++)
            out[pos++] = (u8)hex[(words[i] >> (28u - n * 4u)) & 15u];
        if (i + 1u < count) out[pos++] = ' ';
    }
    out[pos++] = '\r'; out[pos++] = '\n';
    hal_serial_write(out, pos);
}

static void comp_report_ble_serial(void) {
    u32 h[4], c[7], words[20], ticket = 0u;
    hal_ble_diag(h);
    hal_s3_ble_diag_coex(c);
    u32 now_ms = hal_millis();
    words[0] = now_ms;
    words[1] = h[1];
    words[2] = h[2];
    words[3] = c[0];
    words[4] = c[1];
    words[5] = c[2];
    words[6] = now_ms - c[3];
    words[7] = hal_s3_wifi_txq_sample(&ticket);
    words[8] = ticket;
    words[9] = c[4];
    words[10] = c[5];
    words[11] = (c[6] >> 12u) & 3u;
    words[12] = g_comp_ble_rearms;
    words[13] = g_comp_ble_recovery.last_progress_ms;
    words[14] = g_comp_ble_ctrl_at_stall;
    words[15] = g_comp_ble_irqmask_at_stall;
    words[16] = g_comp_ble_restarts;
    words[17] = h[2] >> 16u;
    words[18] = g_comp_ble_last_recovery;
    words[19] = g_comp_ble_irq_before_recovery;
    static const char hex[] = "0123456789abcdef";
    u8 out[7u + (sizeof(words)/sizeof(words[0])) * 9u + 2u];
    u32 pos = 0u;
    memcpy(out, "[BLE] ", 6u); pos = 6u;
    for (u32 i = 0u; i < (u32)(sizeof(words)/sizeof(words[0])); i++) {
        for (u32 n = 0u; n < 8u; n++)
            out[pos++] = (u8)hex[(words[i] >> (28u - n * 4u)) & 15u];
        if (i + 1u < (u32)(sizeof(words)/sizeof(words[0]))) out[pos++] = ' ';
    }
    out[pos++] = '\r'; out[pos++] = '\n';
    hal_serial_write(out, pos);
}
#endif

static void comp_poll_serial(u32 now_ms) {
    for (;;) {
        i32 ch = hal_serial_read_byte();
        if (ch < 0) {
            if ((g_frm_state != 0u || g_line_len != 0u) && (now_ms - g_frm_last_ms) >= 400u) {
                g_frm_state = 0u;
                g_line_len = 0u;
            }
            return;
        }
        u8 b = (u8)ch;
        mc_powersave_note_activity(now_ms, 2000u);
        g_frm_last_ms = now_ms;

        if (g_frm_state == 0u) {
            if (g_line_len != 0u) {
                if (b == '\r' || b == '\n') {
                    u32 n = g_line_len;
                    g_line_len = 0u;
                    if (n > 0u && g_line_buf[0] == '$') {
                        if (mc_fault_marker_local_command(g_line_buf, n)) return;
#if defined(ARCH_XTENSA)
                        if (mc_str_eq(g_line_buf, n, "$OMMESH,BLE")) {
                            comp_report_ble_serial();
                            return;
                        }
                        if (mc_str_eq(g_line_buf, n, "$OMMESH,WIFI")) {
                            comp_report_wifi_serial(0u);
                            return;
                        }
                        if (mc_str_eq(g_line_buf, n, "$OMMESH,LINK")) {
                            comp_report_wifi_serial(1u);
                            return;
                        }
                        if (mc_str_eq(g_line_buf, n, "$OMMESH,WTCP")) {
                            comp_report_wifi_serial(2u);
                            return;
                        }
                        if (mc_str_eq(g_line_buf, n, "$OMMESH,WRXD")) {
                            comp_report_wifi_serial(3u);
                            return;
                        }
                        if (mc_str_eq(g_line_buf, n, "$OMMESH,WMSG")) {
                            comp_report_wifi_serial(4u);
                            return;
                        }
                        if (mc_str_eq(g_line_buf, n, "$OMMESH,COEX")) {
                            comp_report_wifi_serial(5u);
                            return;
                        }
#endif
                        u32 ok = mc_gps_parse_nmea(g_gps_st, g_line_buf, n, now_ms);
#if defined(ARCH_RV32)
                        if (ok && g_gps_st[26] != 0u) {
                            g_node_state.rtc_sec = mc_rd_le32(g_gps_st + 12u);
                            mc_timesync_note_set(&g_node_state, TIME_CLOCK_TRUSTED);
                        }
#else
                        (void)ok;
#endif
                    }
                    return;
                } else if (g_line_len < 126u) {
                    g_line_buf[g_line_len++] = b;
                } else {
                    g_line_len = 0u;
                }
                continue;
            }
            if (b == COMP_FRAME_IN) {
                g_frm_in[0] = b;
                g_frm_state = 1u;
                continue;
            }
            if (b == '$') {
                g_line_buf[0] = b;
                g_line_len = 1u;
                continue;
            }
            continue;
        }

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
                /* PR #56: discard complete oversized payload so embedded delimiters cannot inject commands */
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
                g_comp_reply_link = 0u;
#elif defined(ARCH_XTENSA)
                if (need && g_frm_in[3] == CMD_SYNC_NEXT_MESSAGE) ++g_inbox_events[4];
#endif
                comp_dispatch_frame(need, now_ms);
                return;
            }
        }
    }
}

/* ============================================================================
 * Power-Saving Idle Sleep Policy
 * ============================================================================ */
static void comp_idle_sleep(u32 now_ms) {
    u32 ps_on = (g_node_state.flags & NODE_FLAG_POWERSAVING) != 0u;
    u32 busy = (g_frm_state != 0u) || (g_line_len != 0u) || (g_ui_ota_state != 0u)
             || (g_comp_txq.count != 0u)
             || ((g_node_state.flags & (NODE_FLAG_TX_PENDING | NODE_FLAG_ADVERT | NODE_FLAG_RADIO_DIRTY)) != 0u);
    PowerSaveState *ps = (PowerSaveState *)mc_weak_ptr(&g_ps_state);
    if (ps && (i32)(now_ms - ps->awake_until_ms) < 0) busy = 1u;

#if defined(ARCH_ARM)
#ifdef MC_ALERT_TINY
    if (g_comp_ble_sync_pending && g_frm_state == 0u) {
        /* Wake to retry inside the bounded hold even with no RF/USB events. */
        (void)hal_sleep_wfe_ms(20u);
        return;
    }
#endif
    if (ps_on && !busy && g_comp_contact_iter == 0u) {
        u32 ms = sd_ble_is_connected() ? 100u : 1000u;
#ifdef MC_ALERT_FEATURE
        u32 alert_wait = mc_alert_wait(hal_millis());
        if (alert_wait && alert_wait < ms) ms = alert_wait;
#endif
        hal_btn_wake_arm(1u);
        u32 slept = hal_sleep_wfe_ms(ms);
        hal_btn_wake_arm(0u);
        mc_powersave_record(slept, hal_millis());
    } else {
        hal_sleep_wfe();
    }
#elif defined(ARCH_RV32)
    if (g_frm_state != 0u || g_line_len != 0u) return;
#ifdef MC_ALERT_FEATURE
    u32 alert_wait = mc_alert_wait(hal_millis());
    if (alert_wait != 0u) {
        hal_idle_sleep_ms(alert_wait < 10u ? alert_wait : 10u);
        return;
    }
#endif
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
#ifdef MC_ALERT_FEATURE
    u32 alert_wait = mc_alert_wait(hal_millis());
    if (alert_wait != 0u) {
        hal_idle_ms(alert_wait < 8u ? alert_wait : 8u);
        return;
    }
#endif
    if (!busy) {
        if (g_ui_st[4] != 0u || g_ui_st[6] != 0u) busy = 1u; /* is_down / clicks */
        u32 (*wifi_awake)(void) = (u32 (*)(void))mc_weak_ptr(mc_wifi_rt_is_awake);
        if (wifi_awake && wifi_awake() != 0u) busy = 1u;
    }
    if (!ps_on || busy) {
        hal_idle_ms(hal_ble_is_connected() ? 2u : 8u);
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
 * Boot Initialization Helpers (per-ISA Storage / Trial Rollback / BLE Start)
 * ============================================================================ */
#if defined(ARCH_ARM)
static u32 arm_trial_sector(u8 board_id) {
    if (board_id == BOARD_T096 || board_id == BOARD_MESHPOCKET) return 0x00090000u;
    if (board_id == BOARD_TECHO) return 0x01008000u;
    return 0x000E2000u;
}

#if defined(TARGET_BOARD_PROMICRO)
#include "promicro_recovery_usb.h"
static void comp_promicro_recovery_reset(void) {
    comp_promicro_wipe_storage();
    for (u32 i = 0u; i < 20u; i++) {
        hal_wdt_feed();
        hal_usbd_poll();
        hal_delay_ms(10u);
    }
    hal_reboot();
}

/* The normal protocol dispatcher is never reached. */
static __attribute__((noreturn)) void comp_identity_recovery(void) {
    PromicroRecoveryUsb st = { { 0u }, 0u, 0u };
    for (;;) {
        hal_wdt_feed();
        if (promicro_recovery_usb_poll_ex(&st, hal_usbd_poll, hal_serial_read_byte,
                                          hal_serial_write, comp_promicro_recovery_reset) < 0)
            hal_sleep_wfe();
    }
}

#endif

static void comp_boot_init(void) {
    memset(&g_node_state, 0, sizeof(g_node_state));
    g_node_state.advert_loc_policy = ADVERT_LOC_NONE; /* Companion location is opt-in. */

    u8 bid = board_config[BCFG_BOARD_ID];
    g_node_state.board_id = bid;
    g_node_state.role = MC_ADV_TYPE_CHAT;
    g_node_state.max_hops = 64u;
    g_node_state.tx_delay_factor = 10u;
    g_node_state.rtc_sec = 1700000000u;
    g_unix_ms = sec_to_ms64(g_node_state.rtc_sec);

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

    const char *def_name = (bid == BOARD_T096) ? "ommesh-T096" : "MeshCore-Comp";
    comp_strlcpy(g_node_state.node_name, def_name, sizeof(g_node_state.node_name));

    hal_serial_init();

    /* Configure FlashOps base from board_config[48] */
    u32 flash_base = mc_rd_le32(board_config + BCFG_FLASH_ADDR);
    mc_wr_le32(g_app_flash_ops + 16u, flash_base);

    /* Hardware only; the ARM installer simulator retains its established path.
     * Resolve identity before RECORD cleanup, any trial writes, and RF/BLE init. */
    u32 guarded = 0u;
    u32 loaded = 0u;
#if defined(TARGET_BOARD_PROMICRO)
    guarded = bid == BOARD_PROMICRO && g_nrf_sim_flash_ptr == 0u;
    if (guarded) {
        loaded = mc_promicro_companion_identity_boot(&g_node_state, (const FlashOps *)g_app_flash_ops,
                      g_plan_buf, &g_fem_lna_en, (const u8 *)(uintptr_t)LFS_UPSTREAM_ADDR,
                      LFS_UPSTREAM_SIZE, hal_rng_fill);
        if (loaded != MC_ID_OK) comp_identity_recovery();
    }

#endif

    /* Clear residual meshcore-rs / T-Echo QSPI installer RECORD page */
    u32 rec_addr = 0x000D9000u;
    if (bid == BOARD_T096 || bid == BOARD_MESHPOCKET) rec_addr = 0x0008F000u;
    else if (bid == BOARD_TECHO) rec_addr = 0x011FF000u;
    if (rec_addr != 0u) {
        u8 tmp4[4];
        if (_app_fl_read(NULL, rec_addr, tmp4, 4u) == MC_FL_OK &&
            mc_rd_le32(tmp4) != 0xFFFFFFFFu) {
            _app_fl_erase(NULL, rec_addr, OTA_SECTOR_SIZE);
        }
    }

    /* Check flash Blob::OtaTrial (3-boot rollback FSM #29) */
    u32 trial_sec = arm_trial_sector(bid);
    u32 rb_hit = 0u;
    i32 tlen = mc_storage_load_pair_safe((const FlashOps *)g_app_flash_ops, trial_sec, trial_sec + 0x1000u, g_plan_buf, 256u);
    if (tlen >= 1 && g_plan_buf[0] < 0xFEu) {
        if (g_plan_buf[0] >= 3u) {
            g_trial_boot = 2u;
            rb_hit = 1u;
        } else {
            g_plan_buf[0]++;
            u32 wlen = (tlen < 3) ? 3u : (u32)tlen;
            mc_storage_save_pair_safe(g_app_flash_ops, trial_sec, trial_sec + 0x1000u, g_plan_buf, wlen);
            g_fw_st[0] = 1u;
        }
    }
    if (!rb_hit) {
        g_trial_boot = mc_fwstate_boot_trial(g_fw_st);
    }
    if (g_trial_boot == 2u) {
        mc_crash_record(NULL, CRASH_OTA_ROLLBACK, (u32)(uintptr_t)&comp_boot_init, 0u, 0u, 0u, 0u);
        if (bid == BOARD_TECHO) {
            app_techo_rollback();
        }
    }
    u32 clen = mc_crash_format(NULL, g_frm_out, 128u);
    if (clen > 0u) hal_serial_write(g_frm_out, clen);
    mc_fault_marker_report();

    mc_ota_init(g_ota_sess, &g_app_ota_vt, (void *)(uintptr_t)board_config);
    mc_ack_table_init(NULL);

    /* Load MCRS CompBlob + MCLG contacts */
    if (!guarded)
        loaded = mc_companion_load_mcrs_flash(&g_node_state, (const FlashOps *)g_app_flash_ops,
                                              g_plan_buf, &g_fem_lna_en);
    g_comp_ota_policy.board_id = g_ota_sess[58];
    *(const void **)(g_ota_sess + 8u) = &g_comp_ota_policy;
    g_unix_ms = sec_to_ms64(g_node_state.rtc_sec);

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
            memcpy(id_buf, g_node_state.pub_key, 32u);
            memcpy(id_buf + 32u, g_node_state.prv_key, 64u);
            if (flash_base != 0u && *(const volatile u32 *)(uintptr_t)flash_base == 0xFFFFFFFFu) {
                mc_storage_save_pair_safe(g_app_flash_ops, flash_base + 8192u, flash_base + 12288u, id_buf, 96u);
                mc_log_append_safe(g_app_flash_ops, g_log_st, id_buf, 96u);
            }
        }
        if (g_nrf_sim_flash_ptr == 0u && g_comp_mcrs_base == 0u) {
            u32 cb = 0x0008F000u, cs = 0x00042000u;
            if (bid == BOARD_T096 || bid == BOARD_MESHPOCKET) {
                cb = 0x0009C000u; cs = 0x00038000u;
            } else if (bid == BOARD_TECHO) {
                cb = 0x01010000u; cs = 0x00100000u;
            }
            u32 probe = 0u;
            if (_app_fl_read(NULL, cb, (u8 *)&probe, 4u) == MC_FL_OK &&
                probe == 0xFFFFFFFFu) {
                u8 mcrs_id[96];
                memcpy(mcrs_id, g_node_state.prv_key, 64u);
                memcpy(mcrs_id + 64u, g_node_state.pub_key, 32u);
                if (mc_storage_save_pair_safe(g_app_flash_ops, cb, cb + 0x1000u, mcrs_id, 96u)) {
                    g_comp_mcrs_base = cb;
                    g_comp_mcrs_size = cs;
                    g_comp_mclg_off  = 0u;
#ifdef MC_ALERT_FEATURE
                    /* A freshly created native identity has no prefs yet.
                     * SET will still require both prefs sectors to validate. */
                    mc_alert_store_native(1u);
#endif
                }
            }
        }
    }

    comp_mcui_load();

    /* Start SoftDevice S140 BLE (skip in QEMU sim) */
    if (g_nrf_sim_flash_ptr == 0u) {
        i32 bl = mc_storage_load_pair_safe((const FlashOps *)g_app_flash_ops, BLE_BONDS_FLASH_A, BLE_BONDS_FLASH_B, g_plan_buf, 256u);
        if (bl >= 50) {
            if (bl > 200) bl = 200;
            g_comp_bonds_len = (u32)bl;
            memcpy(g_comp_bonds_buf, g_plan_buf, (u32)bl);
        }
        u32 pin = g_comp_ble_pin;
        if (pin == 0u && bid == BOARD_PROMICRO) pin = 123456u;
        sd_ble_start(g_node_state.node_name, pin, g_comp_bonds_buf, g_comp_bonds_len, 0u);
    }

#if APP_HAS_SW_BLE_TUNNEL
    /* Init BLE ATT/SMP tunnel host + TRNG PRNG seed */
    u8 rnd[8];
    hal_rng_fill(rnd, 8u);
    mc_ble_init(&g_ble_host, g_node_state.pub_key, mc_umod32(mc_rd_le32(rnd), 1000000u));
    hal_rng_fill((u8 *)&g_ble_host.prng_state, 4u);
    if (g_ble_host.prng_state == 0u) g_ble_host.prng_state = 1u;
    mc_ble_find_bond(&g_ble_host, 1u, g_node_state.pub_key);
#endif

    comp_sample_telemetry(1u);
    hal_display_init();
    void (*sinit)(NodeState *) = (void (*)(NodeState *))mc_weak_ptr(hal_sensors_init);
    if (sinit) sinit(&g_node_state);
    hal_display_status((const u8 *)OMMESH_FW_VER, (u32)(sizeof(OMMESH_FW_VER) - 1u));

    if (g_nrf_sim_flash_ptr == 0u && board_config[BCFG_DISP_TYPE] != 0u && board_config[BCFG_BTN_PIN] != 0xFFu) {
        g_ui_ota_prompt_en = 1u;
    }
    g_comp_screen_dirty = 1u;
    comp_refresh_ui(hal_millis());

    if (radio_init_hw(&g_node_state.radio) == 0u) {
        if (g_trial_boot == 1u) {
            mc_fwstate_confirm(g_fw_st);
            i32 tl = mc_storage_load_pair_safe((const FlashOps *)g_app_flash_ops, trial_sec, trial_sec + 0x1000u, g_plan_buf, 256u);
            if (tl < 3) {
                g_plan_buf[1] = 0u;
                g_plan_buf[2] = 0u;
                tl = 3;
            }
            g_plan_buf[0] = 0xFFu;
            mc_storage_save_pair_safe(g_app_flash_ops, trial_sec, trial_sec + 0x1000u, g_plan_buf, (u32)tl);
        }
        if (g_trial_boot != 2u && g_comp_mcrs_lent != 0u) {
            mc_companion_lnt_take_back(&g_node_state, (const FlashOps *)g_app_flash_ops, g_plan_buf);
        }
    }
    radio_set_rx_hw();

    u32 now = hal_millis();
    g_last_sec_ms = now;
    g_last_batt_ms = now;
    g_last_agc_ms = now;
    g_batt_low_streak = 0u;
    g_low_batt_sleep_req = 0u;
    memset(&g_comp_persist_retry, 0, sizeof(g_comp_persist_retry));
    memset(&g_comp_ui_retry, 0, sizeof(g_comp_ui_retry));
    memset(&g_comp_channel_retry, 0, sizeof(g_comp_channel_retry));
    mc_comp_txq_init(&g_comp_txq);
    mc_comp_txq_bind_duty(&g_comp_txq, g_duty_st);
    mc_fwpull_init(now, 0u);
    {
        u8 has_rb = (bid == BOARD_TECHO) ? 1u : 0u;
        u8 outc   = (g_trial_boot == 2u) ? (u8)FWP_BOOT_ROLLED_BACK
                  : (g_trial_boot == 1u) ? (u8)FWP_BOOT_UPDATED
                                         : (u8)FWP_BOOT_NORMAL;
        mc_fwpull_set_boot_outcome(outc, has_rb);
    }
    mc_powersave_init(now);
}

#else /* ARCH_RV32 or ARCH_XTENSA */

static void comp_esp_start_ble(void) {
    u32 blen = 0u;
    if (g_esp_sim_flash_ptr == 0u && g_esp_comp_base != 0u && g_esp_comp_size >= 0xA000u) {
        i32 n = mc_storage_load_pair_safe(&g_esp_flash_ops,
                                          g_esp_comp_base + 0x8000u,
                                          g_esp_comp_base + 0x9000u,
                                          g_ble_bonds_buf, 200u);
        if (n >= 50) {
            if (n > 200) n = 200;
            blen = (u32)n;
        }
    }
    u32 pin = g_comp_ble_pin;
    if (pin == 0u) pin = 123456u;
    g_ble_last_pin = pin;

    const u8 *nm = (g_comp_ble_name[0] != 0u) ? g_comp_ble_name : g_node_state.node_name;
    comp_strlcpy(g_ble_last_name, (const char *)nm, sizeof(g_ble_last_name));
    hal_ble_start(nm, pin, blen ? g_ble_bonds_buf : NULL, blen, 0u);
}

static void comp_boot_init(void) {
    memset(&g_node_state, 0, sizeof(g_node_state));
    g_node_state.advert_loc_policy = ADVERT_LOC_NONE; /* Companion location is opt-in. */

#if defined(ARCH_RV32)
    comp_strlcpy(g_node_state.node_name, "XIAO-C6-Comp", sizeof(g_node_state.node_name));
    g_node_state.board_id = BOARD_XIAO_C6;
    g_node_state.radio.tx_power = 22;
    g_node_state.radio.flags = 0x01u;
    g_node_state.radio.sync_word_hi = 0x12u;
    g_node_state.radio.sync_word_lo = 0x00u;
    g_node_state.tx_delay_factor = 10u;
#else /* ARCH_XTENSA */
    const char *bname = *(const char * const *)(g_board_cfg + BCFG_OFF_NAME_PTR);
    comp_strlcpy(g_node_state.node_name, bname ? bname : "ESP32S3-Comp", sizeof(g_node_state.node_name));
    g_node_state.board_id = g_board_cfg[BCFG_OFF_BOARD_ID];
    g_node_state.radio.tx_power = (i8)g_board_cfg[BCFG_OFF_TX_DBM];
    g_node_state.radio.flags = g_board_cfg[BCFG_OFF_RADIO_FLAGS];
    g_node_state.radio.sync_word_hi = 0x14u;
    g_node_state.radio.sync_word_lo = 0x24u;
#endif
    g_node_state.radio.freq_hz = DEFAULT_FREQ_HZ;
    g_node_state.radio.bw_hz = DEFAULT_BW_HZ;
    g_node_state.radio.sf = DEFAULT_SF;
    g_node_state.radio.cr = DEFAULT_CR;
    g_node_state.radio.preamble_len = 32u;
    g_node_state.role = MC_ADV_TYPE_CHAT;
    g_node_state.max_hops = RPTR_MAX_FLOOD_HOPS;
    g_node_state.rtc_sec = 1735689600u;
    g_unix_ms = sec_to_ms64(g_node_state.rtc_sec);
    mc_cli_prefs_ensure_init();
    g_cli_prefs.rx_boosted_gain = (g_node_state.radio.flags & 0x01u) ? 1u : 0u;

    /* Trial rollback FSM + ESP32 otadata init */
    hal_esp_ota_init();
    u32 esp_trial = hal_esp_ota_boot_trial();
    if (esp_trial == 2u) {
#if defined(ARCH_RV32)
        mc_crash_record(g_crash_log, CRASH_OTA_ROLLBACK, 0u, 0u, 2u);
#else
        mc_crash_record(g_crash_log, CRASH_OTA_ROLLBACK, 0u, 0u, 2u, 1u);
#endif
    }

    mc_fault_marker_report();

#if defined(ARCH_RV32)
    mc_crash_format(g_crash_log, g_frm_out, 256u);

    mc_ota_init(g_ota_sess, &g_esp_ota_vt, NULL);
    g_ota_sess[145] = MCEP_ROLE_COMPANION;
#else
    mc_fwstate_boot_trial(g_fw_st);
    mc_crash_record(g_crash_log, 8u, 0u, 0u, 1u, 28u);
    mc_ota_init(g_ota_sess, &g_esp_ota_vt, NULL);
    g_ota_sess[25] = MCEP_ROLE_COMPANION;
#endif

    /* Load MCRS blobs + MCLG contacts from companion partition */
#if defined(ARCH_RV32)
    u32 loaded = mc_companion_load_mcrs_flash(&g_node_state, &g_esp_flash_ops,
                                              g_esp_comp_base, g_esp_comp_size, g_app_ota_slot);
#else
    u32 loaded = mc_companion_load_mcrs_flash(&g_node_state, &g_esp_flash_ops,
                                              g_esp_comp_base, g_esp_comp_size, g_nvm_stage);
#endif
    comp_mcui_load();

#if defined(ARCH_RV32)
    memcpy(g_ota_sess + 128u, &g_comp_ota_policy, 16u);
#else
    memcpy(g_ota_sess + 8u, &g_comp_ota_policy, 16u);
#endif
    if (loaded == 0u) {
        u32 migrated = 0u;
#if defined(ARCH_XTENSA)
        if (g_esp_sim_flash_ptr == 0u) {
            migrated = mc_lfs_read_upstream_key((const u8 *)(uintptr_t)0x3C000020u, 1024u,
                                                g_node_state.pub_key, g_node_state.prv_key);
        }
#endif
        if (!migrated) {
            u8 seed[MC_SEED_SIZE];
            hal_rng_fill(seed, MC_SEED_SIZE);
            mc_ed25519_from_seed(seed, g_node_state.prv_key, g_node_state.pub_key);
        }
        if (g_esp_sim_flash_ptr == 0u && g_esp_comp_base != 0u && g_esp_comp_size > 0x14000u) {
            u8 mcrs_id[96];
            memcpy(mcrs_id, g_node_state.prv_key, 64u);
            memcpy(mcrs_id + 64u, g_node_state.pub_key, 32u);
            if (mc_storage_save_pair_safe(&g_esp_flash_ops, g_esp_comp_base,
                                          g_esp_comp_base + 0x1000u, mcrs_id, 96u)) {
                g_comp_mcrs_base = g_esp_comp_base;
                g_comp_mcrs_size = g_esp_comp_size;
                g_comp_mclg_off  = 0u;
#ifdef MC_ALERT_FEATURE
                mc_alert_store_native(1u);
#endif
            }
        }
    }

    /* Sample initial telemetry + I2C sensors + radio init */
    g_node_state.batt_mv = (u16)hal_read_batt_mv();
#if defined(ARCH_XTENSA)
    if (g_esp_sim_flash_ptr == 0u) {
        u32 (*wlb)(void) = (u32 (*)(void))mc_weak_ptr((void *)hal_woke_from_low_batt);
        u32 (*dslp)(u32) = (u32 (*)(u32))mc_weak_ptr((void *)hal_deep_sleep_sec);
        if (wlb && dslp && wlb() != 0u &&
            mc_batt_resume_should_sleep(g_node_state.batt_mv, comp_is_ext_powered()) != 0u) {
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
    radio_init_hw(&g_node_state.radio);

    /* Init BLE tunnel host + TRNG seed + logs + UI */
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

    mc_ack_table_init(g_ack_table);
    mc_flood_guard_init(g_flood_guard);
    hal_esp_ota_confirm();

#if !defined(TARGET_BOARD_XIAO_C6)
    mc_wr_le32(g_ui_st + 8u, UI_SCREEN_TIMEOUT_MS);
    mc_wr_le32(g_ui_st + 12u, UI_SCREEN_TIMEOUT_MS);
    g_ui_st[22] = 7u; /* UI_PAGE_CNT */
    g_ui_st[23] = MC_ADV_TYPE_CHAT;
    comp_refresh_ui(0u);
#endif
#else /* ARCH_XTENSA */
    mc_ble_init(&g_ble_host, g_node_state.pub_key, 123456u);
    hal_rng_fill((u8 *)&g_ble_host.prng_state, 4u);
    if (g_ble_host.prng_state == 0u) g_ble_host.prng_state = 0x5A3C9617u;

    if (g_esp_sim_flash_ptr == 0u && g_board_cfg[BCFG_OFF_DISPLAY_TYPE] != 0u
        && g_board_cfg[BCFG_OFF_BTN] != 0xFFu) {
        g_ui_ota_prompt_en = 1u;
    }
    mc_wr_le32(g_ui_st + 16u, 7u); /* page_count */
    mc_wr_le32(g_ui_st + 32u, 1u); /* role = Companion */
    mc_wr_le32(g_ui_st + 40u, g_node_state.batt_mv);
    g_comp_screen_dirty = 1u;
    comp_refresh_ui(0u);
    mc_fwstate_confirm(g_fw_st);
    hal_esp_ota_confirm();
    /* One metadata scan before starting either radio. The active OTA
     * partition on bare-metal S3 is immutable until the next boot. */
    if (!g_esp_sim_flash_ptr) {
        hal_wdt_feed();
        mc_ota_prime_running_info(g_ota_sess);
        hal_wdt_feed();
    }
#endif

    comp_esp_start_ble();
    mc_wifi_rt_set_node(&g_node_state);
    g_wifi_auto = 0u;
    mc_comp_txq_init(&g_comp_txq);
    mc_comp_txq_bind_duty(&g_comp_txq, g_duty_st);
    memset(&g_comp_persist_retry, 0, sizeof(g_comp_persist_retry));
    memset(&g_comp_ui_retry, 0, sizeof(g_comp_ui_retry));
    memset(&g_comp_channel_retry, 0, sizeof(g_comp_channel_retry));
    u32 now = hal_millis();
    g_last_sec_ms = now;
    g_last_agc_ms = now;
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
    mc_fwpull_init(now, 0u);
    {
        u8 outc = (esp_trial == 2u) ? (u8)FWP_BOOT_ROLLED_BACK
                : (esp_trial == 1u) ? (u8)FWP_BOOT_UPDATED
                                    : (u8)FWP_BOOT_NORMAL;
        mc_fwpull_set_boot_outcome(outc, 1u);
    }
    mc_powersave_init(now);
}
#endif

/* ============================================================================
 * app_main вЂ” Companion Application Entrypoint
 * ============================================================================ */
/* A reboot acknowledgement means "requested", not "durably saved".
 * Drain once after quiescing ESP32-S3 BLE, then abort reboot on flash failure. */
static u32 comp_force_save(u32 for_reboot) {
    if (for_reboot && g_cli_prefs.erase_req != 0u) {
#if defined(ARCH_XTENSA)
        void (*bstop)(void) = (void (*)(void))mc_weak_ptr((void *)hal_ble_stop);
        if (hal_ble_is_connected() != 0u) {
            hal_wdt_feed();
            for (u32 i = 0u; i < 12u; ++i) {
                hal_ble_poll(hal_millis());
                hal_delay_ms(10u);
            }
        }
        if (bstop) bstop();
#endif
        return 1u;
    }
    PowerSaveState *ps = (PowerSaveState *)mc_weak_ptr(&g_ps_state);
    u32 ps_dirty = (ps && ps->prefs_dirty != 0u) ? 1u : 0u;
#ifdef MC_ALERT_FEATURE
    u32 alert_dirty = mc_alert_store_is_pending();
#else
    u32 alert_dirty = 0u;
#endif
    u32 any_dirty = (g_comp_identity_dirty != 0u) || (g_comp_contacts_dirty != 0u) ||
                    (g_comp_channels_dirty != 0u) || (g_cli_prefs.prefs_dirty != 0u) ||
                    (g_comp_gps_dirty != 0u) || (ps_dirty != 0u) || (alert_dirty != 0u);
    u32 bonds_ok = 1u;
#if defined(ARCH_XTENSA)
    u32 ble_conn = (hal_ble_is_connected() != 0u) ? 1u : 0u;
    if (!any_dirty && !(for_reboot && ble_conn)) {
        if (for_reboot) {
            bonds_ok = comp_flush_ble_bonds();
            return bonds_ok;
        }
        return 1u;
    }
    u32 ble_stopped = 0u;
    if (ble_conn) {
        void (*bstop)(void) = (void (*)(void))mc_weak_ptr((void *)hal_ble_stop);
        if (!bstop) return 0u;
        hal_wdt_feed();
        for (u32 i = 0u; i < 12u; ++i) {
            hal_ble_poll(hal_millis());
            hal_delay_ms(10u);
        }
        bstop();
        ble_stopped = 1u;
        if (hal_ble_is_connected() != 0u) return 0u;
    }
    bonds_ok = comp_flush_ble_bonds();
#else
    if (!any_dirty) {
#if defined(ARCH_RV32)
        if (for_reboot) return comp_flush_ble_bonds();
#endif
        return 1u;
    }
#if defined(ARCH_RV32)
    bonds_ok = comp_flush_ble_bonds();
#endif
#endif
    if (any_dirty) comp_mcui_poll_save(1u);
    ps_dirty = (ps && ps->prefs_dirty != 0u) ? 1u : 0u;
#ifdef MC_ALERT_FEATURE
    alert_dirty = mc_alert_store_is_pending();
#else
    alert_dirty = 0u;
#endif
    u32 clean = (bonds_ok != 0u) && (g_comp_identity_dirty == 0u) &&
                (g_comp_contacts_dirty == 0u) && (g_comp_channels_dirty == 0u) &&
                (g_cli_prefs.prefs_dirty == 0u) && (g_comp_gps_dirty == 0u) &&
                (ps_dirty == 0u) && (alert_dirty == 0u);
    if (!clean) {
        static const u8 msg[] = "ERR: companion settings not saved\r\n";
        comp_persist_log_cb(msg, sizeof(msg) - 1u);
    }
#if defined(ARCH_XTENSA)
    if (ble_stopped && (!clean || !for_reboot)) comp_esp_start_ble();
#endif
    return clean;
}

void app_main(void) {
    comp_boot_init();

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
#ifdef MC_ALERT_FEATURE
        mc_alert_tick(now_ms);
#endif

#if defined(ARCH_XTENSA)
        /* Publish the current RF window before Wi-Fi can touch WMAC/PHY. */
        comp_poll_ble(now_ms);
#endif

#if !defined(ARCH_ARM)
        mc_comp_wifi_autostart_tick(now_ms, &g_wifi_auto, mc_wifi_rt_start_sta);
#if defined(ARCH_RV32)
        for (u32 k = 0u; k < 8u; k++) {
            if (mc_wifi_rt_poll(now_ms) == 0) break;
        }
#else
        mc_wifi_rt_poll(now_ms);
#endif
#endif
#if !defined(ARCH_XTENSA)
        comp_poll_ble(now_ms);
#else
        comp_watch_ble_irq(now_ms);
#endif
        comp_mcui_poll_save(0u);

#if defined(ARCH_XTENSA)
        comp_ble_contact_tick();
#endif
        /* Stream next CMD_GET_CONTACTS iterator frame strictly to its owning link */
        if (g_comp_contact_iter != 0u) {
            if (g_comp_iter_owner == COMP_LINK_BLE) {
#if defined(ARCH_ARM)
                if (sd_ble_is_connected() == 0u) {
                    mc_companion_cancel_iter(COMP_LINK_BLE);
                } else if (sd_ble_tx_has_room() != 0u) {
                    (void)mc_companion_poll_iter_for_link(COMP_LINK_BLE, g_frm_out, comp_iter_send_ble);
                }
#else
                if (hal_ble_is_connected() == 0u) {
                    mc_companion_cancel_iter(COMP_LINK_BLE);
                } else if (hal_ble_tx_has_room() != 0u) {
                    (void)mc_companion_poll_iter_for_link(COMP_LINK_BLE, g_frm_out, comp_iter_send_ble);
                }
#endif
            } else {
                (void)mc_companion_poll_iter_for_link(COMP_LINK_SERIAL, g_frm_out, comp_iter_send_serial);
            }
        }

        comp_poll_button(now_ms);

        /* 1 Hz RTC / GPS / Telemetry / UI Tick */
        while ((now_ms - g_last_sec_ms) >= 1000u) {
            g_last_sec_ms += 1000u;
            g_node_state.rtc_sec++;
            g_unix_ms += 1000u;
#if defined(ARCH_ARM)
            if ((now_ms - g_last_batt_ms) >= BATT_POLL_INTERVAL_MS) {
                g_last_batt_ms = now_ms;
                comp_sample_telemetry(1u);
                comp_check_batt_cutoff();
            }
            {
                u32 utc = mc_gps_get_fresh_utc(g_gps_st, now_ms);
                u32 trust = mc_timesync_get_clock_state ? mc_timesync_get_clock_state() : TIME_CLOCK_UNKNOWN;
                u32 has_fix = (utc != 0u && mc_gps_utc_guard(utc, g_node_state.rtc_sec, trust) != 0u) ? 1u : 0u;
                u32 gps_on = mc_gps_periodic_tick(now_ms, has_fix, (trust == TIME_CLOCK_TRUSTED) ? 1u : 0u);
                if (!g_gps_cli_cfg.enabled && !gps_on) {
                    g_ui_gps_valid = 0xFFu;
                    g_ui_gps_sats  = 0u;
                } else if (gps_on && has_fix) {
                    g_ui_gps_valid = 1u;
                    g_ui_gps_sats  = g_gps_st[25];
                    g_node_state.rtc_sec = utc;
                    mc_timesync_note_set(&g_node_state, TIME_CLOCK_TRUSTED);
                    g_node_state.lat_udeg = (i32)mc_rd_le32(g_gps_st + 0u);
                    g_node_state.lon_udeg = (i32)mc_rd_le32(g_gps_st + 4u);
                } else {
                    g_ui_gps_valid = 0u;
                    g_ui_gps_sats  = 0u;
                }
            }
            {
                i32 (*rssi_fn)(void) = (i32 (*)(void))mc_weak_ptr((void *)sx1262_get_rssi_inst);
                if (rssi_fn) {
                    i32 inst = rssi_fn();
                    if (inst < 0) mc_noise_floor_update(g_nf_st, (i16)inst);
                }
            }
            comp_refresh_ui(now_ms);
#elif defined(ARCH_RV32)
            {
                i32 (*rssi_fn)(void) = (i32 (*)(void))mc_weak_ptr((void *)lr2021_get_rssi_inst);
                if (rssi_fn) {
                    i32 inst = rssi_fn();
                    if (inst < 0) {
                        i16 nf = (i16)(inst < -120 ? -120 : inst);
                        mc_stats_set_noise_floor(nf);
                        i16 *np = (i16 *)mc_weak_ptr((void *)&g_ui_noise_dbm);
                        if (np) *np = nf;
                    }
                }
            }
            {
                u32 sample_slow = (mc_umod32(g_node_state.rtc_sec, 60u) == 0u) ? 1u : 0u;
                comp_sample_telemetry(sample_slow);
                if (sample_slow) comp_check_batt_cutoff();
            }
            comp_refresh_ui(now_ms);
#else
            {
                i32 (*rssi_fn)(void) = (i32 (*)(void))mc_weak_ptr((void *)sx1262_get_rssi_inst);
                if (rssi_fn) {
                    i32 inst = rssi_fn();
                    if (inst < 0) {
                        i16 nf = (i16)(inst < -120 ? -120 : inst);
                        mc_stats_set_noise_floor(nf);
                        i16 *np = (i16 *)mc_weak_ptr((void *)&g_ui_noise_dbm);
                        if (np) *np = nf;
                    }
                }
            }
#endif
        }

#if defined(ARCH_XTENSA)
        if ((now_ms - g_last_tel_ms) >= BATT_POLL_INTERVAL_MS) {
            g_last_tel_ms = now_ms;
            comp_sample_telemetry(1u);
            comp_check_batt_cutoff();
        }
#endif

        /* Poll LoRa Radio RX & USB Serial */
        comp_poll_radio_rx(now_ms);
        comp_poll_serial(now_ms);

        /* Poll Companion OTA check, fwpull, TimeSync auto-request & pending flags */
        mc_companion_ota_check_poll(&g_node_state);
        if ((g_node_state.flags & NODE_FLAG_TX_PENDING) == 0u && g_comp_txq.count < MC_COMP_TXQ_CAP) {
            if (mc_fwpull_poll(&g_node_state, g_ota_sess, now_ms, &g_comp_tx_pkt) != 0u) {
                g_node_state.flags |= NODE_FLAG_TX_PENDING;
            } else if (mc_timesync_poll(&g_node_state, &g_comp_tx_pkt) != 0u) {
                g_node_state.flags |= NODE_FLAG_TX_PENDING;
            }
        }
#if defined(ARCH_ARM)
        if (g_ota_apply_len != 0u) {
            comp_refresh_ui(now_ms);
            _app_apply_ota_if_ready();
        }
#endif
        if (g_comp_ts_dirty != 0u || g_comp_screen_dirty != 0u) {
            g_comp_ts_dirty = 0u;
            comp_refresh_ui(now_ms);
        }
        if (g_node_state.flags & NODE_FLAG_RADIO_DIRTY) {
            g_node_state.flags = (u16)(g_node_state.flags & (u16)~NODE_FLAG_RADIO_DIRTY);
            radio_init_hw(&g_node_state.radio);
            radio_set_rx_hw();
        }
        mc_cli_agc_reset_tick(now_ms, &g_last_agc_ms, comp_tx_rx_cb);
        mc_companion_periodic_advert_poll(&g_node_state, now_ms, &g_pkt, comp_periodic_inhibited());
        comp_flush_pending_tx();
        comp_send_advert();

#if !defined(ARCH_ARM)
        if (g_esp_ota_reboot_req != 0u) {
            g_esp_ota_reboot_req = 0u;
            if (g_esp_sim_flash_ptr == 0u) {
                hal_delay_ms(100u);
                comp_reboot();
            }
        }
#endif
        if (g_low_batt_sleep_req != 0u) {
            g_low_batt_sleep_req = 0u;
#ifdef MC_ALERT_FEATURE
            mc_alert_silence();
#endif
            g_batt_low_streak = 0u;
            comp_refresh_ui(now_ms);
            u32 sleep_s = (u32)g_cli_prefs.batt_sleep_min * 60u;
            u32 (*dslp)(u32) = (u32 (*)(u32))mc_weak_ptr((void *)hal_deep_sleep_sec);
#if defined(ARCH_ARM)
            (void)comp_force_save(1u);
            if (g_nrf_sim_flash_ptr == 0u && dslp) {
                for (u32 i = 0u; i < 50u; i++) {
                    hal_wdt_feed();
                    hal_usbd_poll();
                    hal_delay_ms(10u);
                }
                radio_sleep_hw();
                sd_ble_stop();
                hal_display_off();
                hal_delay_ms(10u);
                for (;;) {
                    u32 wake = dslp(sleep_s);
                    if (wake != 0u) break;
                    u32 mv = hal_read_batt_mv();
                    if (!mc_batt_resume_should_sleep(mv, comp_is_ext_powered())) break;
                }
                hal_reboot();
            }
#elif defined(ARCH_RV32)
            (void)comp_force_save(1u);
            if (g_esp_sim_flash_ptr == 0u && dslp) {
                hal_delay_ms(500u);
                radio_sleep_hw();
                void (*bstop)(void) = (void (*)(void))mc_weak_ptr((void *)hal_ble_stop);
                if (bstop) bstop();
                for (;;) {
                    u32 wake = dslp(sleep_s);
                    if (wake != 0u) break;
                    u32 mv = hal_read_batt_mv();
                    if (!mc_batt_resume_should_sleep(mv, comp_is_ext_powered())) break;
                }
                hal_reboot();
            }
#else
            if (g_esp_sim_flash_ptr == 0u && dslp) {
                hal_delay_ms(500u);
                radio_sleep_hw();
                (void)comp_force_save(1u);
                void (*wslp)(void) = (void (*)(void))mc_weak_ptr((void *)hal_wifi_rf_sleep);
                if (wslp) wslp();
                app_off_ui();
                hal_delay_ms(10u);
                dslp(sleep_s);
                hal_reboot();
            } else {
                (void)comp_force_save(1u);
            }
#endif
        }
        if (g_node_state.flags & NODE_FLAG_POWEROFF) {
            comp_do_poweroff(now_ms);
        }
        if (g_comp_explicit_save_req != 0u) {
            g_comp_explicit_save_req = 0u;
            if ((g_node_state.flags & NODE_FLAG_REBOOT) == 0u) (void)comp_force_save(0u);
        }
        if (g_node_state.flags & NODE_FLAG_REBOOT) {
#ifdef MC_ALERT_FEATURE
            mc_alert_silence();
#endif
            g_node_state.flags = (u16)(g_node_state.flags & (u16)~NODE_FLAG_REBOOT);
            if (!comp_force_save(1u)) continue;
            comp_factory_erase_flash();
#if defined(ARCH_ARM)
            if (g_nrf_sim_flash_ptr == 0u) {
                hal_wdt_feed();
                hal_delay_ms(400u);
            }
            sd_ble_stop();
            comp_reboot();
#else
            if (g_esp_sim_flash_ptr == 0u) {
#if !defined(ARCH_RV32)
                hal_wdt_feed();
#endif
                hal_delay_ms(1200u);
                comp_reboot();
            }
#endif
        }

        comp_idle_sleep(now_ms);
    }
}
