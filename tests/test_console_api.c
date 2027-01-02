/* ============================================================================
 * Comprehensive Console API (CLI) Test Suite (ARM, RV32, Xtensa)
 *
 * Covers EVERY console command across:
 *   - Original MeshCore C++ (CommonCLI, CommonRadioPrefs, Repeater, Room, Companion)
 *   - meshcore-rs 0.9.0-dev.29 (Repeater, Hosted Room, Companion CLI, Net/OTA/TimeSync)
 *   - v1.19 CLI extensions (ro.password, advert.loc, ble.name, fractional tz, gps periodic)
 *
 * Non-aborting runner: executes ALL checks and prints a full PASS/FAIL matrix
 * plus per-section summary so missing/divergent commands are visible at once.
 * ============================================================================ */
#include "test_harness.h"
#include "mc_noise_floor.h"

/* Core & Proto prototypes */
extern void mc_ed25519_from_seed(const u8 *seed32, u8 *prv64, u8 *pub32);
extern u32  mc_repeater_cli(void *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap);
extern u32  mc_companion_handle_frame(void *node, const u8 *in, u32 in_len, u8 *out, u32 out_cap);
extern void mc_powersave_init(u32 now_ms);
extern u32  mc_mesh_route_rx(void *node, void *pkt);
extern u32  mc_repeater_load_mcrs_flash(void *node, const void *fl, u32 data_base, u8 *scratch_4k);
extern u32  mc_repeater_save_prefs(void *node, const void *fl, u32 data_base, u8 *scratch_4k);
extern u32  mc_repeater_save_regions(const void *fl, u32 data_base, u8 *scratch_4k);
extern u32  mc_repeater_save_identity(const void *node, const void *fl, u32 data_base);
extern u32  mc_repeater_erase_storage(const void *fl, u32 data_base);
extern u32  mc_companion_save_prefs(void *node, const void *fl, u32 comp_base, u8 *scratch_4k);
extern u32  mc_companion_load_prefs(void *node, const void *fl, u32 comp_base, u8 *scratch_4k);
extern u32  mc_companion_save_identity(const void *node, const void *fl, u32 comp_base);
extern u32  mc_companion_save_channels(const void *fl, u32 comp_base, u8 *scratch_4k);
extern u32  mc_companion_load_channels(const void *fl, u32 comp_base, u8 *scratch_4k);
extern u32  mc_companion_save_contacts(const void *fl, u32 comp_base, u32 comp_size);
extern u32  mc_companion_load_contacts(const void *fl, u32 comp_base, u32 comp_size, u8 *scratch_4k);
extern i32  mc_storage_load_pair_safe(const void *fl, u32 a0, u32 a1, u8 *out, u32 cap);
extern void mc_timesync_set_mode(u32 mode);
extern u32  mc_timesync_get_mode(void);
extern u32  g_comp_contact_cnt;
extern u32  g_comp_contacts_dirty;
extern u32  g_comp_name_dirty;
extern u32  g_comp_channels_dirty;
extern u8   g_comp_identity_dirty;
extern u8   g_comp_gps_dirty;
extern u32  g_comp_ch_inited;
extern u8   g_comp_channels[];
extern u8   g_comp_scope_name[];
extern u8   g_comp_scope_key[];
extern u8   g_comp_manual_add;
extern u8   g_comp_telem_modes;
extern u8   g_comp_multi_acks;
extern u8   g_comp_autoadd_cfg;
extern u8   g_comp_autoadd_hops;
extern u32  g_comp_rx_delay_ms;
extern u32  g_comp_airtime_milli;
extern u8   g_comp_led_en;
extern u8   g_comp_ui_show_clock;
extern u8   g_comp_screen_mode;
extern i32  g_comp_tz_sec;
extern u8   g_rptr_wifi_ssid[];
extern u8   g_rptr_wifi_pwd[];
extern u32  g_rptr_wifi_en;
extern u32  g_comp_mclg_off;
extern u8   g_comp_contacts[];
extern void mc_cli_region_reset(void);
extern void mc_cli_prefs_reset(void);
extern u32  mc_batt_cutoff_check(void *node, u32 batt_mv, u32 ext_powered, u8 *low_streak);
extern u32  mc_batt_resume_should_sleep(u32 batt_mv, u32 ext_powered);
extern u32  mc_cli_tempradio_tick(void *node, u32 now_ms);
extern u32  mc_cli_agc_reset_tick(u32 now_ms, u32 *last_ms, void (*set_rx_fn)(void));
extern u32  mc_cli_build_discover_pkt(const void *node, u32 tag, void *out_pkt);
extern u32  mc_advert_build_packet(const void *node, void *pkt);
extern u32  mc_repeater_rx_admin_pkt(void *node, const void *pkt, void *out_reply, void *out_ack);
extern void mc_packet_hash(const void *pkt, u8 *hash8);
extern u32  mc_rtc_to_ms(u32 epoch_ms, u32 counter);
extern u32  mc_rptr_get_af_x1000(void);
extern u32  mc_rptr_flood_advert_due(u32 now_ms, u32 last_adv_ms, u8 flood_interval_h);
extern void mc_txq_init(void *q);
extern u32  mc_txq_calc_delay_ms(const void *node, const void *pkt, u32 route_act, u32 enc_len);
extern void mc_txq_set_rx_busy_cb(u32 (*cb)(u32 now_ms));
extern u32  mc_txq_enqueue(void *q, void *node, const void *pkt, const u8 *hash8,
                           u32 now_ms, u32 delay_ms, u8 flags,
                           void (*log_write)(const u8 *buf, u32 len));
extern u32  mc_txq_poll(void *q, void *node, u32 now_ms, void *duty_st, const void *ops);
extern u32  mc_comp_tx_exec(void *node, const void *pkt, u32 now_ms, void *duty_st,
                            u32 af, const void *ops, u32 *out_wait_ms);
extern void mc_comp_txq_init(void *q);
extern void mc_comp_txq_bind_duty(void *q, void *duty_st);
extern u32  mc_comp_txq_est_wait_ms(const void *q, const void *node, u32 now_ms);
extern u32  mc_comp_txq_capture_pending(void *q, void *node, const void *staged_pkt);
extern u32  mc_comp_txq_poll(void *q, void *node, u32 now_ms, void *duty_st,
                             const void *ops, const void *staged_pkt);
extern u32  mc_wifi_autostart_tick(u32 now_ms, u32 *state,
                                   i32 (*start_sta_fn)(const u8 *ssid, u32 ssid_len,
                                                       const u8 *pwd, u32 pwd_len));
extern u32  mc_comp_wifi_autostart_tick(u32 now_ms, u32 *started_flag,
                                        i32 (*start_sta_fn)(const u8 *ssid, u32 ssid_len,
                                                            const u8 *pwd, u32 pwd_len));
extern i32  mc_wifi_rt_start_sta(const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len);
extern void mc_wifi_rt_stop(void);
extern i32  mc_wifi_rt_get_init_err(void);
extern u32  mc_wifi_rt_get_init_fails(void);
extern u32  mc_wifi_rt_cli(const u8 *cmd, u32 cmd_len, u32 now_ms, u8 *out, u32 out_cap);
extern void mc_ack_table_init(void *tbl);
extern u32  mc_ack_table_match(void *tbl, u32 ack, u32 *out_ms, u8 *out_pub);
extern u8   g_comp_tx_pkt[];
extern u8   g_comp_txq[];
extern u32  mc_radio_airtime_ms(const void *cfg, u32 pkt_len);
extern u32  mc_radio_est_timeout_ms(const void *cfg, const void *pkt);
extern u32  mc_storage_save_pair_safe(const void *fl, u32 a0, u32 a1, const u8 *buf, u32 len);
extern u32  mc_wifi_rt_pick_sntp_ip(u32 attempt);
extern void mc_wifi_rt_get_mqtt_info(u32 out5[5]);
extern u8   g_wifi_mac[];
extern u8   g_wifi_net[];
extern u32  mock_fem_calls;
extern void mc_stats_note_tx_packet(const void *pkt, u32 air_ms);
extern u32  g_node_stats[];
u32 g_fem_lna_en = 1u;
u32 g_fem_kind   = 1u;
static u32 s_mock_batt_mv  = 0u;
static u32 s_ema_reset_cnt = 0u;
void hal_batt_ema_reset(void) { s_ema_reset_cnt++; }
u32  hal_read_batt_mv(void)   { return s_mock_batt_mv; }
extern void mc_rptr_log_rx(void (*log_write)(const u8 *buf, u32 len),
                           const void *pkt, u32 raw_len, i16 rssi_dbm);
extern u32  mc_repeater_flush_dirty(void *node, void *ps, const void *fl, u32 data_base,
                                    u8 *scratch_4k, u32 now_ms, void *retry,
                                    void (*log_write)(const u8 *buf, u32 len));
extern u32  mc_companion_flush_prefs(void *node, const void *fl, u32 comp_base,
                                     u8 *scratch_4k, u32 now_ms, void *retry,
                                     void (*log_write)(const u8 *buf, u32 len));
extern u32  mc_cli_radio_prefs(void *node, u32 serial, u32 is_comp,
                               const u8 *cmd, u32 len, u8 *resp, u32 cap);
extern u32  mc_dutycycle_allow_x1000(void *d_ptr, u32 now_ms, u32 airtime_ms, u32 factor);
extern u32  g_rptr_txq_len;
#if !defined(ARCH_RV32)
extern u32  sx1262_init(const void *cfg);
extern u32  sx1262_set_rx(void);
extern void mock_hal_reset_state(void);
extern u32  mock_reg_rxgain;
extern u32  mock_cmd_count;
extern u8   mock_cmd_log[];
#endif
extern void mc_region_transport_key(const u8 *name, u32 len, u8 *key16);
extern u16  mc_region_pkt_code(const u8 *key16, const void *pkt);
extern u32  g_comp_ble_pin;
extern u8   g_comp_hash_mode;
extern u8   g_comp_fg_en;
extern u8   g_cli_prefs[];

extern u32  mc_room_cli(void *room, u32 now_sec, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap);

extern void mc_stats_reset(void *node);
extern void mc_stats_note_rx_radio(i16 rssi_dbm, i8 snr_x4, u32 air_ms);
extern void mc_stats_note_err_event(void);
extern void mc_stats_set_noise_floor(i16 nf_dbm);

/* Shared CLI globals */
extern u32 g_rptr_cli_sender_ts;
extern u8  g_rptr_admin_acl[];
extern u32 g_rptr_admin_cnt;
extern u8  g_rptr_owner_info[];
extern u8  g_rptr_ro_pass[];
extern u8  g_comp_ble_name[];
extern u8  g_gps_cli_cfg[];
extern u8  g_ps_state[];
extern u8  g_rptr_mqtt_iata[];
extern u32 g_rptr_mqtt_brokers;

/* Aligned test state */
static ALIGN4 u8 t_node_r[NODE_STRUCT_SIZE];
static ALIGN4 u8 t_node_c[NODE_STRUCT_SIZE];
static ALIGN4 u8 t_room[6700];
static ALIGN4 u8 t_in[256];
static ALIGN4 u8 t_out[280];
static ALIGN4 u8 t_resp[280];

static u32 g_total_pass = 0;
static u32 g_total_fail = 0;
static u32 g_sec_pass   = 0;
static u32 g_sec_fail   = 0;
static const char *g_sec_name = "";

static const u8 SEED_R[32] = {
    0x11,0x12,0x13,0x14,0x15,0x16,0x17,0x18,0x19,0x1A,0x1B,0x1C,0x1D,0x1E,0x1F,0x20,
    0x21,0x22,0x23,0x24,0x25,0x26,0x27,0x28,0x29,0x2A,0x2B,0x2C,0x2D,0x2E,0x2F,0x30
};
static const u8 SEED_C[32] = {
    0x41,0x42,0x43,0x44,0x45,0x46,0x47,0x48,0x49,0x4A,0x4B,0x4C,0x4D,0x4E,0x4F,0x50,
    0x51,0x52,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5A,0x5B,0x5C,0x5D,0x5E,0x5F,0x60
};
static const u8 SEED_NEW[32] = {
    0x91,0x92,0x93,0x94,0x95,0x96,0x97,0x98,0x99,0x9A,0x9B,0x9C,0x9D,0x9E,0x9F,0xA0,
    0xA1,0xA2,0xA3,0xA4,0xA5,0xA6,0xA7,0xA8,0xA9,0xAA,0xAB,0xAC,0xAD,0xAE,0xAF,0xB0
};

/* ---------- Output & Assertion Helpers (non-aborting) ---------- */

static void t_put_n(const u8 *buf, u32 len) {
    u32 n = len > 96u ? 96u : len;
    for (u32 i = 0; i < n; i++) {
        u8 c = buf[i];
        if (c == '\n') { t_puts("\\n"); }
        else if (c == '\r') { t_puts("\\r"); }
        else if (c < 0x20u || c >= 0x7Fu) { t_puts("?"); }
        else { sys_write(&c, 1u); }
    }
    if (len > n) t_puts("...");
}

static void sec_begin(const char *title) {
    g_sec_name = title;
    g_sec_pass = 0;
    g_sec_fail = 0;
    t_puts("\n--- ");
    t_puts(title);
    t_puts(" ---\n");
}

static void sec_end(void) {
    t_puts("  >> ");
    t_puts(g_sec_name);
    t_puts(": PASS=");
    t_put_u32(g_sec_pass);
    t_puts(" FAIL=");
    t_put_u32(g_sec_fail);
    t_puts("\n");
}

static void rec_pass(const char *name) {
    g_total_pass++;
    g_sec_pass++;
    t_puts("  [PASS] ");
    t_puts(name);
    t_puts("\n");
}

static void rec_fail(const char *name, const u8 *got, u32 got_len, const char *exp) {
    g_total_fail++;
    g_sec_fail++;
    t_puts("  [FAIL] ");
    t_puts(name);
    t_puts(" | got=\"");
    t_put_n(got, got_len);
    t_puts("\" exp=\"");
    t_puts(exp);
    t_puts("\"\n");
}

static int str_eq_n(const u8 *buf, u32 len, const char *s) {
    u32 sl = (u32)strlen(s);
    if (len != sl) return 0;
    return memcmp(buf, s, sl) == 0;
}

static int str_pfx_n(const u8 *buf, u32 len, const char *pfx) {
    u32 pl = (u32)strlen(pfx);
    if (len < pl) return 0;
    return memcmp(buf, pfx, pl) == 0;
}

static int is_unknown_reply(const u8 *buf, u32 len) {
    if (len == 0u) return 1;
    if (str_eq_n(buf, len, "Unknown command")) return 1;
    if (str_pfx_n(buf, len, "??: ")) return 1;
    if (str_pfx_n(buf, len, "unknown config: ")) return 1;
    return 0;
}

static void expect_eq(const char *name, const u8 *got, u32 len, const char *exp) {
    if (str_eq_n(got, len, exp)) rec_pass(name);
    else rec_fail(name, got, len, exp);
}

static void expect_pfx(const char *name, const u8 *got, u32 len, const char *pfx) {
    if (str_pfx_n(got, len, pfx)) rec_pass(name);
    else rec_fail(name, got, len, pfx);
}

static void expect_has(const char *name, const u8 *got, u32 len, const char *sub) {
    if (t_strfind((const char *)got, len, sub) >= 0) rec_pass(name);
    else rec_fail(name, got, len, sub);
}

static void expect_known(const char *name, const u8 *got, u32 len, const char *desc) {
    if (!is_unknown_reply(got, len)) rec_pass(name);
    else rec_fail(name, got, len, desc);
}

static void expect_rejected(const char *name, const u8 *got, u32 len) {
    if (str_eq_n(got, len, "Unknown command") || str_pfx_n(got, len, "??: ") ||
        str_pfx_n(got, len, "unknown config: ") || str_pfx_n(got, len, "Error")) {
        rec_pass(name);
    } else {
        rec_fail(name, got, len, "Unknown command / Error / ??:");
    }
}

static void expect_cond(const char *name, int cond, const char *desc) {
    if (cond) rec_pass(name);
    else rec_fail(name, (const u8 *)"false", 5u, desc);
}

static void to_hex_lower(const u8 *src, u32 n, char *dst) {
    static const char hx[] = "0123456789abcdef";
    for (u32 i = 0; i < n; i++) {
        dst[i * 2u]      = hx[src[i] >> 4];
        dst[i * 2u + 1u] = hx[src[i] & 0x0Fu];
    }
    dst[n * 2u] = 0;
}

/* ---------- Command Invokers ---------- */

static u32 comp_bin_cmd(const u8 *body, u32 blen);

static u32 rptr_cmd(const char *cmd) {
    g_rptr_cli_sender_ts = 0u;
    memset(t_resp, 0, sizeof(t_resp));
    u32 n = mc_repeater_cli(t_node_r, (const u8 *)cmd, (u32)strlen(cmd), t_resp, sizeof(t_resp) - 1u);
    t_resp[n] = 0;
    return n;
}

static u32 rptr_cmd_remote(u32 sender_ts, const char *cmd) {
    g_rptr_cli_sender_ts = sender_ts;
    memset(t_resp, 0, sizeof(t_resp));
    u32 n = mc_repeater_cli(t_node_r, (const u8 *)cmd, (u32)strlen(cmd), t_resp, sizeof(t_resp) - 1u);
    g_rptr_cli_sender_ts = 0u;
    t_resp[n] = 0;
    return n;
}

static u32 room_cmd(const char *cmd) {
    memset(t_resp, 0, sizeof(t_resp));
    u32 n = mc_room_cli(t_room, 1770000000u, (const u8 *)cmd, (u32)strlen(cmd), t_resp, sizeof(t_resp) - 1u);
    t_resp[n] = 0;
    return n;
}

static u32 comp_cmd(const char *cmd) {
    u32 clen = (u32)strlen(cmd);
    u32 plen = 1u + clen;
    t_in[0] = COMP_FRAME_IN;
    wr_le16(t_in + 1u, (u16)plen);
    t_in[3] = CMD_RUN_CLI_COMMAND;
    memcpy(t_in + 4u, cmd, clen);

    memset(t_out, 0, sizeof(t_out));
    memset(t_resp, 0, sizeof(t_resp));
    u32 flen = mc_companion_handle_frame(t_node_c, t_in, 3u + plen, t_out, sizeof(t_out));
    if (flen < 4u || t_out[0] != COMP_FRAME_OUT || t_out[3] != RESP_CODE_CLI_REPLY) {
        return 0u;
    }
    u32 rplen = rd_le16(t_out + 1u);
    if (rplen < 1u) return 0u;
    u32 tlen = rplen - 1u;
    if (tlen >= sizeof(t_resp)) tlen = sizeof(t_resp) - 1u;
    memcpy(t_resp, t_out + 4u, tlen);
    t_resp[tlen] = 0;
    return tlen;
}

/* ---------- Node Initialization ---------- */

static void init_nodes(void) {
    memset(t_node_r, 0, sizeof(t_node_r));
    memset(t_node_c, 0, sizeof(t_node_c));
    memset(t_room, 0, sizeof(t_room));

    mc_ed25519_from_seed(SEED_R, t_node_r + NODE_OFF_PRV_KEY, t_node_r + NODE_OFF_PUB_KEY);
    strcpy((char *)(t_node_r + NODE_OFF_NAME), "TestRepeater");
    strcpy((char *)(t_node_r + NODE_OFF_ADMIN_PASS), "password");
    wr_le32(t_node_r + NODE_OFF_RADIO + RCFG_OFF_FREQ_HZ, 869618000u);
    wr_le32(t_node_r + NODE_OFF_RADIO + RCFG_OFF_BW_HZ, 62500u);
    t_node_r[NODE_OFF_RADIO + RCFG_OFF_SF] = 8;
    t_node_r[NODE_OFF_RADIO + RCFG_OFF_CR] = 5;
    t_node_r[NODE_OFF_RADIO + RCFG_OFF_TX_POWER] = 20;
    wr_le32(t_node_r + NODE_OFF_RTC_SEC, 1770000000u);
    wr_le32(t_node_r + NODE_OFF_UPTIME_MS, 123000u);
    t_node_r[NODE_OFF_ROLE] = MC_ADV_TYPE_REPEATER;
    t_node_r[NODE_OFF_MAX_HOPS] = 64;
    t_node_r[NODE_OFF_BOARD_ID] = 1; /* promicro */
    wr_le16(t_node_r + NODE_OFF_BATT_MV, 3950u);
    wr_le16(t_node_r + NODE_OFF_FLAGS, 1u); /* repeat ON */
    t_node_r[NODE_OFF_FLOOD_MAX_UNSCOPED] = 64;
    t_node_r[NODE_OFF_FLOOD_MAX_ADVERT] = 8;
    t_node_r[NODE_OFF_ADVERT_LOC_POLICY] = ADVERT_LOC_PREFS;

    mc_ed25519_from_seed(SEED_C, t_node_c + NODE_OFF_PRV_KEY, t_node_c + NODE_OFF_PUB_KEY);
    strcpy((char *)(t_node_c + NODE_OFF_NAME), "TestCompanion");
    wr_le32(t_node_c + NODE_OFF_RADIO + RCFG_OFF_FREQ_HZ, 869618000u);
    wr_le32(t_node_c + NODE_OFF_RADIO + RCFG_OFF_BW_HZ, 62500u);
    t_node_c[NODE_OFF_RADIO + RCFG_OFF_SF] = 8;
    t_node_c[NODE_OFF_RADIO + RCFG_OFF_CR] = 5;
    t_node_c[NODE_OFF_RADIO + RCFG_OFF_TX_POWER] = 20;
    wr_le32(t_node_c + NODE_OFF_RTC_SEC, 1770000000u);
    t_node_c[NODE_OFF_ROLE] = MC_ADV_TYPE_CHAT;
    t_node_c[NODE_OFF_BOARD_ID] = 1;
    wr_le16(t_node_c + NODE_OFF_BATT_MV, 4050u);

    mc_powersave_init(1000u);
}

/* ============================================================================
 * 1. Operational & Framing
 * ============================================================================ */
static void test_sec01_operational(void) {
    sec_begin("01. Operational & Framing");
    u32 n;

    n = rptr_cmd("01|ver");
    expect_pfx("rptr: XX| prefix echo", t_resp, n, "01|");

    n = rptr_cmd("reboot");
    expect_eq("rptr: reboot", t_resp, n, "OK - rebooting (~10s offline)");

    n = rptr_cmd("poweroff");
    expect_eq("rptr: poweroff", t_resp, n, "OK - powering off");

    n = rptr_cmd("shutdown");
    expect_eq("rptr: shutdown", t_resp, n, "OK - powering off");

    wr_le32(t_node_r + NODE_OFF_RTC_SEC, 1770000000u);
    n = rptr_cmd("clkreboot");
    expect_eq("rptr: clkreboot reply", t_resp, n, "OK - rebooting (~10s offline)");
    expect_cond("rptr: clkreboot resets rtc", rd_le32(t_node_r + NODE_OFF_RTC_SEC) < 1770000000u, "rtc reset");
    wr_le32(t_node_r + NODE_OFF_RTC_SEC, 1770000000u);

    n = rptr_cmd("erase");
    expect_eq("rptr: erase (serial)", t_resp, n, "File system erase: pending");

    n = rptr_cmd_remote(1770000100u, "erase");
    expect_eq("rptr: erase (remote rejected)", t_resp, n, "Unknown command");

    n = rptr_cmd("advert");
    expect_eq("rptr: advert", t_resp, n, "OK - Advert sent");

    n = rptr_cmd("advert.zerohop");
    expect_eq("rptr: advert.zerohop", t_resp, n, "OK - zerohop advert sent");

    n = rptr_cmd("start ota");
    expect_known("rptr: start ota", t_resp, n, "Started: / OK OTA / Error: no Wi-Fi");

    n = rptr_cmd("fw wifi");
    expect_known("rptr: fw wifi", t_resp, n, "Started: / OK OTA / Error: no Wi-Fi");

    n = rptr_cmd("start ota ble");
    expect_known("rptr: start ota ble", t_resp, n, "Started: BLE / OK / Error: no Bluetooth");

    n = rptr_cmd("fw ble");
    expect_known("rptr: fw ble", t_resp, n, "Started: BLE / OK / Error: no Bluetooth");

    n = rptr_cmd("nonexistent_cmd_xyz");
    expect_eq("rptr: unknown command", t_resp, n, "Unknown command");

    sec_end();
}

/* ============================================================================
 * 2. Time & Clock
 * ============================================================================ */
static void test_sec02_time_clock(void) {
    sec_begin("02. Time & Clock");
    u32 n;

    wr_le32(t_node_r + NODE_OFF_RTC_SEC, 1770000000u);
    n = rptr_cmd("clock");
    expect_has("rptr: clock UTC format", t_resp, n, " UTC");

    n = rptr_cmd_remote(1770000500u, "clock sync");
    expect_pfx("rptr: clock sync forward", t_resp, n, "OK - clock set: ");
    expect_has("rptr: clock sync UTC format", t_resp, n, " UTC");

    n = rptr_cmd_remote(1770000100u, "clock sync");
    expect_eq("rptr: clock sync backwards rejected", t_resp, n, "ERR: clock cannot go backwards");

    n = rptr_cmd("time 1770001000");
    expect_pfx("rptr: time forward", t_resp, n, "OK - clock set: ");
    expect_has("rptr: time UTC format", t_resp, n, " UTC");

    n = rptr_cmd_remote(1770001001u, "time 1770000500");
    expect_eq("rptr: time backwards remote rejected", t_resp, n, "(ERR: clock cannot go backwards)");

    n = rptr_cmd("time 1770000800");
    expect_pfx("rptr: time serial override > default", t_resp, n, "OK - clock set: ");

    n = rptr_cmd("time sync");
    expect_known("rptr: time sync", t_resp, n, "OK - / Error: no gateway");

    n = rptr_cmd("get time.status");
    expect_pfx("rptr: get time.status", t_resp, n, "> ");

    n = rptr_cmd("set time.sync auto");
    expect_pfx("rptr: set time.sync auto", t_resp, n, "OK");
    n = rptr_cmd("get time.sync");
    expect_eq("rptr: get time.sync -> auto", t_resp, n, "> auto");

    n = rptr_cmd("set time.sync bogus");
    expect_pfx("rptr: set time.sync invalid rejected", t_resp, n, "Error:");

    n = rptr_cmd("get time.key");
    expect_pfx("rptr: get time.key", t_resp, n, "> ");
    n = rptr_cmd("set time.key default");
    expect_pfx("rptr: set time.key default (serial)", t_resp, n, "OK");
    n = rptr_cmd_remote(1770002000u, "set time.key default");
    expect_pfx("rptr: set time.key (remote rejected)", t_resp, n, "Error:");

    n = rptr_cmd("set time.serve on");
    expect_pfx("rptr: set time.serve on", t_resp, n, "OK");
    n = rptr_cmd("get time.serve");
    expect_pfx("rptr: get time.serve", t_resp, n, "> on");
    n = rptr_cmd("set time.serve off");
    expect_pfx("rptr: set time.serve off", t_resp, n, "OK");

    n = rptr_cmd("set time.server time.example.org");
    expect_pfx("rptr: set time.server", t_resp, n, "OK");
    n = rptr_cmd("get time.server");
    expect_eq("rptr: get time.server", t_resp, n, "> time.example.org");

    n = rptr_cmd("set time.beacon 6");
    expect_pfx("rptr: set time.beacon 6", t_resp, n, "OK");
    n = rptr_cmd("get time.beacon");
    expect_eq("rptr: get time.beacon -> 6", t_resp, n, "> 6");
    n = rptr_cmd("set time.beacon 25");
    expect_pfx("rptr: set time.beacon 25 rejected", t_resp, n, "Error:");

    n = rptr_cmd("time beacon");
    expect_known("rptr: time beacon", t_resp, n, "OK / Error:");

    sec_end();
}

/* ============================================================================
 * 3. Info, Identity, Passwords & ACL
 * ============================================================================ */
static void test_sec03_info_identity_acl(void) {
    sec_begin("03. Info, Identity, Passwords & ACL");
    u32 n;

    n = rptr_cmd("ver");
    expect_known("rptr: ver", t_resp, n, "version string");

    n = rptr_cmd("board");
    expect_eq("rptr: board", t_resp, n, "promicro");

    u8 saved_id_r = t_node_r[NODE_OFF_BOARD_ID];
    u8 saved_id_c = t_node_c[NODE_OFF_BOARD_ID];
    u32 saved_fem = g_fem_kind;
    u32 saved_lna = g_fem_lna_en;
    t_node_r[NODE_OFF_BOARD_ID] = BOARD_HELTEC_V4;
    t_node_c[NODE_OFF_BOARD_ID] = BOARD_HELTEC_V4;
    const u8 query[] = {CMD_DEVICE_QUERY};
    const u8 info[] = {MCEP_OPCODE, MCEP_SUB_INFO};
    static const u8 model_v4[40] = "Heltec V4 OLED";
    static const u8 model_v43[40] = "Heltec V4.3 OLED";
    static const u8 model_v4r8[40] = "Heltec V4 R8 OLED";
    g_fem_kind = 0u; /* GC1109 */
    n = rptr_cmd("board");
    expect_eq("rptr: board GC1109", t_resp, n, "heltec-v4");
    n = comp_cmd("board");
    expect_eq("comp: board GC1109", t_resp, n, "heltec-v4");
    n = comp_bin_cmd(query, sizeof(query));
    expect_cond("comp: GC1109 DEVICE_INFO", n == 85u && t_out[3] == RESP_CODE_DEVICE_INFO &&
                memcmp(t_out + 23u, model_v4, 40u) == 0, (const char *)model_v4);
    n = comp_bin_cmd(info, sizeof(info));
    expect_cond("comp: GC1109 keeps V4 wire ID", n > 6u && t_out[3] == MCEP_OPCODE &&
                t_out[6] == MCEP_BOARD_HELTEC_V4, "MCEP V4");
    n = rptr_cmd("mcep");
    expect_has("rptr: mcep GC1109", t_resp, n, "heltec-v4/repeater");
    n = rptr_cmd("mcep features");
    expect_cond("rptr: mcep features GC1109 omits fem_lna",
                t_strfind((const char *)t_resp, n, "fem_lna") < 0, "no fem_lna on V4.2");
    g_fem_kind = 1u; /* KCT8103L */
    g_fem_lna_en = 0u;
    n = rptr_cmd("board");
    expect_eq("rptr: board KCT8103L with LNA off", t_resp, n, "heltec-v4.3");
    n = comp_cmd("board");
    expect_eq("comp: board KCT8103L with LNA off", t_resp, n, "heltec-v4.3");
    n = comp_bin_cmd(query, sizeof(query));
    expect_cond("comp: KCT8103L DEVICE_INFO with LNA off", n == 85u && t_out[3] == RESP_CODE_DEVICE_INFO &&
                memcmp(t_out + 23u, model_v43, 40u) == 0, (const char *)model_v43);
    n = comp_bin_cmd(info, sizeof(info));
    expect_cond("comp: KCT8103L keeps V4 wire ID", n > 6u && t_out[3] == MCEP_OPCODE &&
                t_out[6] == MCEP_BOARD_HELTEC_V4, "MCEP V4");
    n = rptr_cmd("mcep");
    expect_has("rptr: mcep KCT8103L", t_resp, n, "heltec-v4.3/repeater");
    n = rptr_cmd("mcep features");
    expect_has("rptr: mcep features KCT8103L has fem_lna:1", t_resp, n, "fem_lna:1");
    n = comp_cmd("mcrs");
    expect_has("comp: mcrs KCT8103L", t_resp, n, "heltec-v4.3/companion");
    t_node_c[NODE_OFF_BOARD_ID] = BOARD_T114;
    n = comp_bin_cmd(query, sizeof(query));
    expect_cond("comp: other board keeps DEVICE_INFO fallback", n == 85u &&
                memcmp(t_out + 23u, "ommesh-fw", sizeof("ommesh-fw")) == 0, "ommesh-fw");
    n = comp_cmd("mcep");
    expect_has("comp: T114 wire ID is not a V4 board ID", t_resp, n, "t114/companion");
    t_node_r[NODE_OFF_BOARD_ID] = BOARD_HELTEC_V4_R8;
    t_node_c[NODE_OFF_BOARD_ID] = BOARD_HELTEC_V4_R8;
    g_fem_kind = 0u;
    n = rptr_cmd("board");
    expect_eq("rptr: board V4 R8", t_resp, n, "heltec-v4-r8");
    n = comp_cmd("board");
    expect_eq("comp: board V4 R8", t_resp, n, "heltec-v4-r8");
    n = comp_bin_cmd(query, sizeof(query));
    expect_cond("comp: V4 R8 DEVICE_INFO", n == 85u && t_out[3] == RESP_CODE_DEVICE_INFO &&
                memcmp(t_out + 23u, model_v4r8, 40u) == 0, (const char *)model_v4r8);
    n = rptr_cmd("mcep");
    expect_has("rptr: mcep V4 R8 board slug", t_resp, n, "heltec-v4-r8/repeater");
    n = rptr_cmd("mcep features");
    expect_has("rptr: mcep features V4 R8 has fem_lna:1", t_resp, n, "fem_lna:1");
    t_node_r[NODE_OFF_BOARD_ID] = BOARD_T096;
    n = rptr_cmd("board");
    expect_eq("rptr: board other target with KCT8103L test flag", t_resp, n, "t096");
    n = rptr_cmd("mcep features");
    expect_has("rptr: mcep features T096 has fem_lna:1", t_resp, n, "fem_lna:1");
    t_node_r[NODE_OFF_BOARD_ID] = saved_id_r;
    t_node_c[NODE_OFF_BOARD_ID] = saved_id_c;
    g_fem_kind = saved_fem;
    g_fem_lna_en = saved_lna;

    n = rptr_cmd("mcrs");
    expect_pfx("rptr: mcrs", t_resp, n, "> MCEP v4");
    n = rptr_cmd("mcep");
    expect_pfx("rptr: mcep", t_resp, n, "> MCEP v4");
    n = rptr_cmd("mcep features");
    expect_has("rptr: mcep features", t_resp, n, "ota:1");

    n = rptr_cmd("power");
    expect_has("rptr: power", t_resp, n, "batt:");

    n = rptr_cmd("get role");
    expect_eq("rptr: get role", t_resp, n, "> repeater");

    n = rptr_cmd("get public.key");
    expect_cond("rptr: get public.key (66 bytes)", n == 66u && str_pfx_n(t_resp, n, "> "), "> <64 hex>");

    n = rptr_cmd("get prv.key");
    expect_cond("rptr: get prv.key (serial, 130 bytes)", n == 130u && str_pfx_n(t_resp, n, "> "), "> <128 hex>");

    n = rptr_cmd_remote(1770003000u, "get prv.key");
    expect_rejected("rptr: get prv.key (remote MUST be rejected)", t_resp, n);

    /* set prv.key */
    u8 new_prv[64], new_pub[32];
    mc_ed25519_from_seed(SEED_NEW, new_prv, new_pub);
    char cmd_prv[160];
    strcpy(cmd_prv, "set prv.key ");
    to_hex_lower(new_prv, 64u, cmd_prv + 12u);
    n = rptr_cmd(cmd_prv);
    expect_pfx("rptr: set prv.key valid", t_resp, n, "OK, reboot to apply! New pubkey: ");
    n = rptr_cmd("set prv.key deadbeef");
    expect_eq("rptr: set prv.key invalid", t_resp, n, "Error, bad key");
    /* restore SEED_R */
    mc_ed25519_from_seed(SEED_R, t_node_r + NODE_OFF_PRV_KEY, t_node_r + NODE_OFF_PUB_KEY);

    /* passwords */
    n = rptr_cmd("password adminpw1");
    expect_eq("rptr: password", t_resp, n, "password now: adminpw1");

    n = rptr_cmd("set guest.password guestpw1");
    expect_eq("rptr: set guest.password", t_resp, n, "OK");
    n = rptr_cmd("get guest.password");
    expect_eq("rptr: get guest.password", t_resp, n, "> guestpw1");
    n = rptr_cmd("set guest.password");
    expect_eq("rptr: set guest.password (clear #22)", t_resp, n, "OK");
    n = rptr_cmd("get guest.password");
    expect_eq("rptr: get guest.password -> empty", t_resp, n, "> ");

    n = rptr_cmd("set ro.password ropw1");
    expect_eq("rptr: set ro.password", t_resp, n, "OK");
    n = rptr_cmd("get ro.password");
    expect_eq("rptr: get ro.password", t_resp, n, "> ropw1");
    n = rptr_cmd("set ro.password");
    expect_eq("rptr: set ro.password (clear)", t_resp, n, "OK");

    n = rptr_cmd("set allow.read.only on");
    expect_eq("rptr: set allow.read.only on", t_resp, n, "OK");
    n = rptr_cmd("get allow.read.only");
    expect_eq("rptr: get allow.read.only -> on", t_resp, n, "> on");
    n = rptr_cmd("set allow.read.only off");
    expect_eq("rptr: set allow.read.only off", t_resp, n, "OK");

    /* name & invalid chars */
    n = rptr_cmd("set name HillTop1");
    expect_eq("rptr: set name valid", t_resp, n, "OK");
    n = rptr_cmd("get name");
    expect_eq("rptr: get name", t_resp, n, "> HillTop1");
    n = rptr_cmd("set name Bad:Name*");
    expect_eq("rptr: set name bad chars rejected", t_resp, n, "Error, bad chars");

    /* owner.info */
    n = rptr_cmd("set owner.info Line1|Line2");
    expect_eq("rptr: set owner.info", t_resp, n, "OK");
    n = rptr_cmd("get owner.info");
    expect_eq("rptr: get owner.info", t_resp, n, "> Line1|Line2");
    n = rptr_cmd("set owner.info");
    expect_eq("rptr: set owner.info (clear #22)", t_resp, n, "OK");

    /* setperm & get acl */
    char cmd_perm[96];
    strcpy(cmd_perm, "setperm ");
    to_hex_lower(new_pub, 32u, cmd_perm + 8u);
    strcpy(cmd_perm + 72u, " 3");
    n = rptr_cmd(cmd_perm);
    expect_eq("rptr: setperm add admin", t_resp, n, "OK");

    n = rptr_cmd("get acl");
    expect_known("rptr: get acl (serial)", t_resp, n, "ACL dump");
    n = rptr_cmd_remote(1770003100u, "get acl");
    expect_rejected("rptr: get acl (remote MUST be rejected)", t_resp, n);

    strcpy(cmd_perm, "setperm ");
    to_hex_lower(new_pub, 6u, cmd_perm + 8u);
    strcpy(cmd_perm + 20u, " 0");
    n = rptr_cmd(cmd_perm);
    expect_eq("rptr: setperm remove by prefix", t_resp, n, "OK");

    sec_end();
}

/* ============================================================================
 * 4. Radio & RF Parameters
 * ============================================================================ */
static void test_sec04_radio(void) {
    sec_begin("04. Radio & RF Parameters");
    u32 n;

    n = rptr_cmd("get radio");
    expect_pfx("rptr: get radio", t_resp, n, "> 869.618,");
    n = rptr_cmd("set radio 869.525,125,9,5");
    expect_eq("rptr: set radio valid", t_resp, n, "OK - reboot to apply");
    /* [M1] SX1262 boards (promicro/heltec-v4) enforce <= 960 MHz; LR2021 (xiao-c6) allows <= 2500 MHz */
    n = rptr_cmd("set radio 960.0,125,9,5");
    expect_eq("rptr: set radio 960.0MHz SX1262 valid", t_resp, n, "OK - reboot to apply");
    n = rptr_cmd("set radio 960.001,125,9,5");
    expect_eq("rptr: set radio >960MHz SX1262 rejected", t_resp, n, "Error, invalid radio params");
    n = rptr_cmd("set radio 2400.0,250,7,5");
    expect_eq("rptr: set radio 2.4GHz SX1262 rejected", t_resp, n, "Error, invalid radio params");
    {
        u8 saved_bid = t_node_r[NODE_OFF_BOARD_ID];
        t_node_r[NODE_OFF_BOARD_ID] = BOARD_XIAO_C6;
        n = rptr_cmd("set radio 2400.0,250,7,5");
        expect_eq("rptr: set radio 2.4GHz LR2021 valid", t_resp, n, "OK - reboot to apply");
        n = rptr_cmd("set radio 2500.001,250,7,5");
        expect_eq("rptr: set radio >2500MHz LR2021 rejected", t_resp, n, "Error, invalid radio params");
        t_node_r[NODE_OFF_BOARD_ID] = saved_bid;
    }
    n = rptr_cmd("set radio 50.0,125,9,5");
    expect_eq("rptr: set radio invalid", t_resp, n, "Error, invalid radio params");
    /* restore */
    rptr_cmd("set radio 869.618,62.5,8,5");
    /* Simulate main-loop radio reinit applying the new radio profile */
    wr_le16(t_node_r + NODE_OFF_FLAGS, rd_le16(t_node_r + NODE_OFF_FLAGS) & (u16)~NODE_FLAG_RADIO_DIRTY);

    n = rptr_cmd("tempradio 868.5,125,9,5,5");
    expect_eq("rptr: tempradio valid", t_resp, n, "OK - temp params for 5 mins");
    n = rptr_cmd("tempradio 961.0,125,9,5,5");
    expect_eq("rptr: tempradio >960MHz SX1262 rejected", t_resp, n, "Error, invalid params");
    n = rptr_cmd("tempradio 50.0,125,9,5,0");
    expect_eq("rptr: tempradio invalid", t_resp, n, "Error, invalid params");

    n = rptr_cmd("get freq");
    expect_eq("rptr: get freq", t_resp, n, "> 869.618");
    n = rptr_cmd("set freq 869.525");
    expect_pfx("rptr: set freq (serial)", t_resp, n, "OK");
    n = rptr_cmd("set freq 960.001");
    expect_eq("rptr: set freq >960MHz SX1262 rejected", t_resp, n, "Err - out of range");
    {
        u8 saved_bid = t_node_r[NODE_OFF_BOARD_ID];
        t_node_r[NODE_OFF_BOARD_ID] = BOARD_XIAO_C6;
        n = rptr_cmd("set freq 2400.0");
        expect_pfx("rptr: set freq 2.4GHz LR2021 valid", t_resp, n, "OK");
        t_node_r[NODE_OFF_BOARD_ID] = saved_bid;
        rptr_cmd("set freq 869.525");
    }
    n = rptr_cmd_remote(1770004000u, "set freq 869.618");
    expect_rejected("rptr: set freq (remote rejected)", t_resp, n);

    n = rptr_cmd("set tx 14");
    expect_eq("rptr: set tx 14", t_resp, n, "OK");
    n = rptr_cmd("get tx");
    expect_eq("rptr: get tx -> 14", t_resp, n, "> 14");
    n = rptr_cmd("set tx 99");
    expect_pfx("rptr: set tx 99 rejected", t_resp, n, "Err");

    n = rptr_cmd("set af 2");
    expect_eq("rptr: set af 2", t_resp, n, "OK");
    n = rptr_cmd("get af");
    expect_pfx("rptr: get af -> 2", t_resp, n, "> 2");
    n = rptr_cmd("set af 0.5");
    expect_eq("rptr: set af 0.5 (fractional)", t_resp, n, "OK");
    n = rptr_cmd("set af 10");
    expect_pfx("rptr: set af 10 rejected", t_resp, n, "ERROR:");

    n = rptr_cmd("set dutycycle 10");
    expect_eq("rptr: set dutycycle 10", t_resp, n, "OK - 10.0%");
    n = rptr_cmd("get dutycycle");
    expect_eq("rptr: get dutycycle -> 10.0%", t_resp, n, "> 10.0%");
    n = rptr_cmd("set dutycycle 0");
    expect_eq("rptr: set dutycycle 0 rejected", t_resp, n, "ERROR: dutycycle must be 1-100");

    n = rptr_cmd("set int.thresh 14");
    expect_eq("rptr: set int.thresh 14", t_resp, n, "OK");
    n = rptr_cmd("get int.thresh");
    expect_eq("rptr: get int.thresh -> 14", t_resp, n, "> 14");

    n = rptr_cmd("get cad");
    expect_eq("rptr: default cad -> off", t_resp, n, "> off");
    n = rptr_cmd("set cad on");
    expect_eq("rptr: set cad on", t_resp, n, "OK");
    n = rptr_cmd("get cad");
    expect_eq("rptr: get cad -> on", t_resp, n, "> on");
    n = rptr_cmd("set cad off");
    expect_eq("rptr: set cad off", t_resp, n, "OK");

    n = rptr_cmd("set radio.rxgain on");
    expect_eq("rptr: set radio.rxgain on", t_resp, n, "OK");
    n = rptr_cmd("get radio.rxgain");
    expect_eq("rptr: get radio.rxgain -> on", t_resp, n, "> on");

    n = rptr_cmd("get radio.fem.rxgain");
    expect_known("rptr: get radio.fem.rxgain", t_resp, n, "> on|off / Error: unsupported");
    n = rptr_cmd("set radio.fem.rxgain on");
    expect_known("rptr: set radio.fem.rxgain on", t_resp, n, "OK - / Error: unsupported");

    n = rptr_cmd("get radio.fem.txgain");
    expect_known("rptr: get radio.fem.txgain", t_resp, n, "> on|off / Error: unsupported");
    n = rptr_cmd("set radio.fem.txgain on");
    expect_known("rptr: set radio.fem.txgain on", t_resp, n, "OK / Error: unsupported");

    n = rptr_cmd("set rxdelay 2.5");
    expect_eq("rptr: set rxdelay 2.5", t_resp, n, "OK");
    n = rptr_cmd("get rxdelay");
    expect_pfx("rptr: get rxdelay", t_resp, n, "> 2.5");
    n = rptr_cmd("set rxdelay 25");
    expect_eq("rptr: set rxdelay 25 rejected", t_resp, n, "Error, must be 0-20");

    n = rptr_cmd("set txdelay 0.5");
    expect_eq("rptr: set txdelay 0.5", t_resp, n, "OK");
    n = rptr_cmd("get txdelay");
    expect_pfx("rptr: get txdelay", t_resp, n, "> 0.5");
    n = rptr_cmd("set txdelay 3");
    expect_eq("rptr: set txdelay 3 rejected", t_resp, n, "Error, must be 0-2");

    n = rptr_cmd("set direct.txdelay 0.2");
    expect_eq("rptr: set direct.txdelay 0.2", t_resp, n, "OK");
    n = rptr_cmd("get direct.txdelay");
    expect_pfx("rptr: get direct.txdelay", t_resp, n, "> 0.2");
    n = rptr_cmd("set direct.txdelay 3");
    expect_eq("rptr: set direct.txdelay 3 rejected", t_resp, n, "Error, must be 0-2");

    n = rptr_cmd("set agc.reset.interval 17");
    expect_eq("rptr: set agc.reset.interval 17", t_resp, n, "OK - interval rounded to 16");
    n = rptr_cmd("get agc.reset.interval");
    expect_eq("rptr: get agc.reset.interval -> 16", t_resp, n, "> 16");

    n = rptr_cmd("set path.hash.mode 1");
    expect_eq("rptr: set path.hash.mode 1", t_resp, n, "OK");
    n = rptr_cmd("get path.hash.mode");
    expect_eq("rptr: get path.hash.mode -> 1", t_resp, n, "> 1");
    n = rptr_cmd("set path.hash.mode 3");
    expect_eq("rptr: set path.hash.mode 3 rejected", t_resp, n, "Error, must be 0,1, or 2");

    n = rptr_cmd("set multi.acks 1");
    expect_eq("rptr: set multi.acks 1", t_resp, n, "OK");
    n = rptr_cmd("get multi.acks");
    expect_eq("rptr: get multi.acks -> 1", t_resp, n, "> 1");

    n = rptr_cmd("set dyncr on");
    expect_eq("rptr: set dyncr on", t_resp, n, "OK - dynamic coding rate on");
    n = rptr_cmd("get dyncr");
    expect_eq("rptr: get dyncr -> on", t_resp, n, "> on");

    n = rptr_cmd("get extra.sf");
    expect_known("rptr: get extra.sf", t_resp, n, "No extra SF configured / SFs");

    sec_end();
}

/* ============================================================================
 * 5. Routing, Adverts & Flood Control
 * ============================================================================ */
static void test_sec05_routing_flood(void) {
    sec_begin("05. Routing, Adverts & Flood Control");
    u32 n;

    n = rptr_cmd("set repeat off");
    expect_eq("rptr: set repeat off", t_resp, n, "OK - repeat is now OFF");
    n = rptr_cmd("get repeat");
    expect_eq("rptr: get repeat -> off", t_resp, n, "> off");
    n = rptr_cmd("set repeat on");
    expect_eq("rptr: set repeat on", t_resp, n, "OK - repeat is now ON");

    n = rptr_cmd("set loop.detect moderate");
    expect_eq("rptr: set loop.detect moderate", t_resp, n, "OK");
    n = rptr_cmd("get loop.detect");
    expect_eq("rptr: get loop.detect -> moderate", t_resp, n, "> moderate");
    n = rptr_cmd("set loop.detect bogus");
    expect_eq("rptr: set loop.detect invalid", t_resp, n, "Error, must be: off, minimal, moderate, or strict");

    n = rptr_cmd("set advert.interval 120");
    expect_eq("rptr: set advert.interval 120", t_resp, n, "OK");
    n = rptr_cmd("get advert.interval");
    expect_eq("rptr: get advert.interval -> 120", t_resp, n, "> 120");
    n = rptr_cmd("set advert.interval 30");
    expect_eq("rptr: set advert.interval 30 rejected", t_resp, n, "Error: interval range is 60-240 minutes");
    n = rptr_cmd("set advert.interval 0");
    expect_eq("rptr: set advert.interval 0 (off)", t_resp, n, "OK");

    n = rptr_cmd("set flood.advert.interval 12");
    expect_eq("rptr: set flood.advert.interval 12", t_resp, n, "OK");
    n = rptr_cmd("get flood.advert.interval");
    expect_eq("rptr: get flood.advert.interval -> 12", t_resp, n, "> 12");
    n = rptr_cmd("set flood.advert.interval 2");
    expect_eq("rptr: set flood.advert.interval 2 rejected", t_resp, n, "Error: interval range is 3-168 hours");

    n = rptr_cmd("set flood.max 0");
    expect_eq("rptr: set flood.max 0 (allowed)", t_resp, n, "OK");
    n = rptr_cmd("set flood.max 16");
    expect_eq("rptr: set flood.max 16", t_resp, n, "OK");
    n = rptr_cmd("get flood.max");
    expect_eq("rptr: get flood.max -> 16", t_resp, n, "> 16");

    n = rptr_cmd("set flood.max.unscoped 3");
    expect_eq("rptr: set flood.max.unscoped 3", t_resp, n, "OK");
    n = rptr_cmd("get flood.max.unscoped");
    expect_eq("rptr: get flood.max.unscoped -> 3", t_resp, n, "> 3");

    n = rptr_cmd("set flood.max.advert 5");
    expect_eq("rptr: set flood.max.advert 5", t_resp, n, "OK");
    n = rptr_cmd("get flood.max.advert");
    expect_eq("rptr: get flood.max.advert -> 5", t_resp, n, "> 5");

    n = rptr_cmd("set seen.size 256");
    expect_eq("rptr: set seen.size 256", t_resp, n, "OK - seen table size 256");
    n = rptr_cmd("get seen.size");
    expect_eq("rptr: get seen.size -> 256", t_resp, n, "> 256");
    n = rptr_cmd("set seen.size default");
    expect_eq("rptr: set seen.size default", t_resp, n, "OK - seen table size 160");

    n = rptr_cmd("set flood.ttl 20");
    expect_eq("rptr: set flood.ttl 20", t_resp, n, "OK - flood ttl 20s");
    n = rptr_cmd("get flood.ttl");
    expect_eq("rptr: get flood.ttl -> 20", t_resp, n, "> 20");
    n = rptr_cmd("set flood.ttl off");
    expect_eq("rptr: set flood.ttl off", t_resp, n, "OK - flood ttl off");

    n = rptr_cmd("set advert.loc share");
    expect_eq("rptr: set advert.loc share", t_resp, n, "OK");
    n = rptr_cmd("get advert.loc");
    expect_eq("rptr: get advert.loc -> share", t_resp, n, "> share");

    n = rptr_cmd("set lat 54.987654");
    expect_eq("rptr: set lat", t_resp, n, "OK");
    n = rptr_cmd("get lat");
    expect_eq("rptr: get lat", t_resp, n, "> 54.987654");
    n = rptr_cmd("set lon 73.321098");
    expect_eq("rptr: set lon", t_resp, n, "OK");
    n = rptr_cmd("get lon");
    expect_eq("rptr: get lon", t_resp, n, "> 73.321098");

    sec_end();
}

/* ============================================================================
 * 6. Neighbors
 * ============================================================================ */
static void test_sec06_neighbors(void) {
    sec_begin("06. Neighbors");
    u32 n;

    wr_le32(t_node_r + NODE_OFF_NEIGHBOR_COUNT, 0u);
    n = rptr_cmd("neighbors");
    expect_eq("rptr: neighbors empty -> -none-", t_resp, n, "-none-");

    /* Seed 1 zeroed last_seen==0 stub -> MUST be skipped (returns -none-) */
    u8 *nb = t_node_r + NODE_OFF_NEIGHBORS;
    memset(nb, 0, NEIGHBOR_STRIDE);
    nb[0] = 0x81; nb[1] = 0x92; nb[39] = PERM_ACL_ADMIN;
    wr_le32(t_node_r + NODE_OFF_NEIGHBOR_COUNT, 1u);
    n = rptr_cmd("neighbors");
    expect_eq("rptr: neighbors skips last_seen==0 stub -> -none-", t_resp, n, "-none-");

    /* Seed 1 neighbor: pubkey starts with AA BB CC DD, heard 10s ago, snr=24 */
    memset(nb, 0, NEIGHBOR_STRIDE);
    nb[0] = 0xAA; nb[1] = 0xBB; nb[2] = 0xCC; nb[3] = 0xDD;
    wr_le32(nb + 32u, rd_le32(t_node_r + NODE_OFF_RTC_SEC) - 10u);
    nb[36] = 24;
    wr_le32(t_node_r + NODE_OFF_NEIGHBOR_COUNT, 1u);

    n = rptr_cmd("neighbors");
    expect_has("rptr: neighbors format hex8:age:snr", t_resp, n, ":10:24");

    u8 *other = nb + NEIGHBOR_STRIDE;
    memcpy(other, nb, NEIGHBOR_STRIDE);
    other[0] = 0xCC;
    wr_le32(t_node_r + NODE_OFF_NEIGHBOR_COUNT, 2u);

    n = rptr_cmd("neighbor.remove aabb");
    expect_eq("rptr: neighbor.remove valid", t_resp, n, "OK");
    expect_cond("rptr: prefix removal leaves the other neighbor",
                rd_le32(t_node_r + NODE_OFF_NEIGHBOR_COUNT) == 1u && nb[0] == 0xCC, "one left");

    n = rptr_cmd("neighbor.remove zzzz");
    expect_eq("rptr: neighbor.remove bad hex", t_resp, n, "ERR: bad pubkey");
    n = rptr_cmd("neighbor.remove c");
    expect_eq("rptr: neighbor.remove incomplete byte", t_resp, n, "ERR: bad pubkey");
    n = rptr_cmd("neighbors.clear extra");
    expect_eq("rptr: neighbors.clear rejects arguments", t_resp, n, "Unknown command");
    expect_cond("rptr: invalid commands preserve the table",
                rd_le32(t_node_r + NODE_OFF_NEIGHBOR_COUNT) == 1u, "one left");

    n = rptr_cmd("neighbors.clear");
    expect_eq("rptr: clear neighbors", t_resp, n, "OK");
    n = rptr_cmd("neighbors");
    expect_eq("rptr: cleared table is empty", t_resp, n, "-none-");
    n = rptr_cmd("neighbors.clear");
    expect_eq("rptr: clear empty neighbors", t_resp, n, "OK");

    wr_le32(t_node_r + NODE_OFF_NEIGHBOR_COUNT, 1u);
    n = rptr_cmd_remote(100u, "42|neighbor.remove ");
    expect_eq("rptr: tagged app legacy clear", t_resp, n, "42|OK");
    n = rptr_cmd("neighbors");
    expect_eq("rptr: legacy clear emptied table", t_resp, n, "-none-");

    n = rptr_cmd("discover.neighbors");
    expect_eq("rptr: discover.neighbors", t_resp, n, "OK - Discover sent");
    n = rptr_cmd("discover.neighbors extra");
    expect_eq("rptr: discover.neighbors rejects opts", t_resp, n, "Err - discover.neighbors has no options");

    sec_end();
}

/* ============================================================================
 * 7. Statistics & Logging
 * ============================================================================ */
static i32 console_sample_dbm;
static u32 console_nf_clock(void) { return 2000u; }
static i32 console_nf_read(u32 t) { (void)t; return console_sample_dbm; }
static void measure_console_floor(i32 dbm) {
    McNoiseFloor nf = {0};
    console_sample_dbm = dbm;
    do { (void)mc_noise_floor_poll(&nf, 2000u, console_nf_read, console_nf_clock); }
    while (nf.remaining);
}
static void test_sec07_stats_logging(void) {
    sec_begin("07. Statistics & Logging");
    u32 n;

    wr_le32(t_node_r + NODE_OFF_RX_COUNT, 7u);
    wr_le32(t_node_r + NODE_OFF_TX_COUNT, 3u);

    n = rptr_cmd("stats-radio");
    expect_has("rptr: unknown floor before first batch", t_resp, n, "\"noise_floor\":0,");
    measure_console_floor(-117);
    mc_stats_note_rx_radio(-88, -21, 3100u); /* -5.25 dB, 3s RX */
    mc_stats_note_err_event();

    n = rptr_cmd("stats");
    expect_has("rptr: stats (custom summary)", t_resp, n, "rx=7");

    n = rptr_cmd("stats-core");
    expect_has("rptr: stats-core JSON (serial)", t_resp, n, "\"battery_mv\":");
    expect_has("rptr: stats-core live errors", t_resp, n, "\"errors\":1");
    n = rptr_cmd_remote(1770005000u, "stats-core");
    expect_eq("rptr: stats-core (remote rejected)", t_resp, n, "Unknown command");

    n = rptr_cmd("stats-radio");
    expect_has("rptr: stats-radio JSON (serial)", t_resp, n, "\"noise_floor\":-117");
    expect_has("rptr: stats-radio live rssi", t_resp, n, "\"last_rssi\":-88");
    expect_has("rptr: stats-radio live snr", t_resp, n, "\"last_snr\":-5.25");
    expect_has("rptr: stats-radio live rx_air", t_resp, n, "\"rx_air_secs\":3");
    n = rptr_cmd_remote(1770005001u, "stats-radio");
    expect_eq("rptr: stats-radio (remote rejected)", t_resp, n, "Unknown command");

    n = rptr_cmd("stats-packets");
    expect_has("rptr: stats-packets JSON (serial)", t_resp, n, "\"recv\":");
    n = rptr_cmd_remote(1770005002u, "stats-packets");
    expect_eq("rptr: stats-packets (remote rejected)", t_resp, n, "Unknown command");

    n = rptr_cmd("clear stats");
    expect_eq("rptr: clear stats", t_resp, n, "(OK - stats reset)");
    expect_cond("rptr: clear stats zeroes rx_count", rd_le32(t_node_r + NODE_OFF_RX_COUNT) == 0u, "rx==0");
    n = rptr_cmd("stats-radio");
    expect_has("rptr: clear stats zeroes rx_air", t_resp, n, "\"rx_air_secs\":0");

    n = rptr_cmd("log start");
    expect_eq("rptr: log start", t_resp, n, "   logging on");
    n = rptr_cmd("log stop");
    expect_eq("rptr: log stop", t_resp, n, "   logging off");
    n = rptr_cmd("log erase");
    expect_eq("rptr: log erase", t_resp, n, "   log erased");
    n = rptr_cmd("log");
    expect_eq("rptr: log (serial)", t_resp, n, "   EOF");
    n = rptr_cmd_remote(1770005003u, "log");
    expect_eq("rptr: log (remote rejected)", t_resp, n, "Unknown command");

    sec_end();
}

/* ============================================================================
 * 8. Region Management
 * ============================================================================ */
static void test_sec08_regions(void) {
    sec_begin("08. Region Management");
    u32 n;

    n = rptr_cmd("region");
    expect_has("rptr: region dump", t_resp, n, "*");

    n = rptr_cmd("region put #eu");
    expect_eq("rptr: region put #eu", t_resp, n, "OK - (flood allowed)");

    n = rptr_cmd("region put #ru #eu");
    expect_eq("rptr: region put #ru #eu", t_resp, n, "OK - (flood allowed)");

    n = rptr_cmd("region get #ru");
    expect_eq("rptr: region get #ru", t_resp, n, " #ru (#eu) F");

    n = rptr_cmd("region denyf #ru");
    expect_eq("rptr: region denyf #ru", t_resp, n, "OK");

    n = rptr_cmd("region list denied");
    expect_has("rptr: region list denied", t_resp, n, "#ru");

    n = rptr_cmd("region allowf #ru");
    expect_eq("rptr: region allowf #ru", t_resp, n, "OK");

    n = rptr_cmd("region list allowed");
    expect_has("rptr: region list allowed", t_resp, n, "#ru");

    n = rptr_cmd("region home #ru");
    expect_eq("rptr: region home #ru", t_resp, n, " home is now #ru");
    n = rptr_cmd("region home");
    expect_eq("rptr: region home query", t_resp, n, " home is #ru");

    n = rptr_cmd("region default #eu");
    expect_eq("rptr: region default #eu", t_resp, n, " default scope is now #eu");
    n = rptr_cmd("region default");
    expect_eq("rptr: region default query", t_resp, n, " default scope is #eu");
    n = rptr_cmd("region default <null>");
    expect_eq("rptr: region default <null>", t_resp, n, " default scope is now <null>");

    n = rptr_cmd("region remove #eu");
    expect_eq("rptr: region remove non-empty", t_resp, n, "Err - not empty");
    n = rptr_cmd("region remove #ru");
    expect_eq("rptr: region remove #ru", t_resp, n, "OK");
    n = rptr_cmd("region remove #eu");
    expect_eq("rptr: region remove #eu", t_resp, n, "OK");

    n = rptr_cmd("region def #a #b|#a #c");
    expect_has("rptr: region def tree", t_resp, n, "#c");

    n = rptr_cmd("region save");
    expect_eq("rptr: region save", t_resp, n, "OK");

    /* region load interactive sequence */
    rptr_cmd("region load");
    rptr_cmd(" #west F");
    rptr_cmd("  #city");
    n = rptr_cmd("");
    expect_pfx("rptr: region load commit", t_resp, n, "OK - loaded ");

    sec_end();
}

/* ============================================================================
 * 9. GPS
 * ============================================================================ */
static void test_sec09_gps(void) {
    sec_begin("09. GPS");
    u32 n;

    n = rptr_cmd("gps");
    expect_known("rptr: gps status", t_resp, n, "off / on ...");
    n = rptr_cmd("gps on");
    expect_known("rptr: gps on", t_resp, n, "OK / ok");
    n = rptr_cmd("gps off");
    expect_known("rptr: gps off", t_resp, n, "OK / ok");
    n = rptr_cmd("gps sync");
    expect_known("rptr: gps sync", t_resp, n, "OK / ok / no fix");

    n = rptr_cmd("gps setloc");
    expect_known("rptr: gps setloc", t_resp, n, "ok / no fix / Can't find GPS");

    n = rptr_cmd("gps diag");
    expect_known("rptr: gps diag", t_resp, n, "req:... / Can't find GPS");

    n = rptr_cmd("gps advert prefs");
    expect_eq("rptr: gps advert prefs", t_resp, n, "ok");
    n = rptr_cmd("gps advert");
    expect_eq("rptr: gps advert query", t_resp, n, "> prefs");

    n = rptr_cmd("gps interval 6");
    expect_known("rptr: gps interval 6", t_resp, n, "OK - 6 h / Can't find GPS");
    n = rptr_cmd("gps interval");
    expect_known("rptr: gps interval query", t_resp, n, "> 6 h / Can't find GPS");

    /* v1.19 periodic GPS commands */
    n = rptr_cmd("gps period 5m");
    expect_eq("rptr: gps period 5m (v1.19)", t_resp, n, "OK");
    n = rptr_cmd("gps period");
    expect_eq("rptr: gps period query (v1.19)", t_resp, n, "> 300s");
    n = rptr_cmd("gps firstfix 180s");
    expect_eq("rptr: gps firstfix 180s (v1.19)", t_resp, n, "OK");
    n = rptr_cmd("gps firstfix");
    expect_eq("rptr: gps firstfix query (v1.19)", t_resp, n, "> 180s");
    n = rptr_cmd("gps once");
    expect_pfx("rptr: gps once (v1.19)", t_resp, n, "OK - ");
    n = rptr_cmd("gps once -s");
    expect_pfx("rptr: gps once -s (v1.19)", t_resp, n, "OK - ");

    sec_end();
}

/* ============================================================================
 * 10. Sensors
 * ============================================================================ */
static void test_sec10_sensors(void) {
    sec_begin("10. Sensors");
    u32 n;

    n = rptr_cmd("sensor scan");
    expect_known("rptr: sensor scan", t_resp, n, "scan reply");

    n = rptr_cmd("sensor list");
    expect_known("rptr: sensor list", t_resp, n, "sensor list");

    n = rptr_cmd("sensor add temp0 0x48 0x00 u16be 0.0625 0 temp");
    expect_known("rptr: sensor add", t_resp, n, "OK / err:");

    n = rptr_cmd("sensor del nonexistent_s");
    expect_eq("rptr: sensor del missing", t_resp, n, "not found");

    n = rptr_cmd("sensor get custom_foo");
    expect_eq("rptr: sensor get unknown", t_resp, n, "null");

    n = rptr_cmd("sensor set custom_foo 1");
    expect_eq("rptr: sensor set unknown", t_resp, n, "can't find custom var");

    sec_end();
}

/* ============================================================================
 * 11. Power Saving, Hardware & Power Management
 * ============================================================================ */
static void test_sec11_power_hw(void) {
    sec_begin("11. Power Saving, Hardware & Power Mgmt");
    u32 n;

    n = rptr_cmd("powersaving");
    expect_eq("rptr: powersaving -> off", t_resp, n, "off");
    n = rptr_cmd("powersaving on");
    expect_eq("rptr: powersaving on", t_resp, n, "on - After 2 minutes");
    n = rptr_cmd("powersaving stats");
    expect_pfx("rptr: powersaving stats", t_resp, n, "> ");
    n = rptr_cmd("powersaving off");
    expect_eq("rptr: powersaving off", t_resp, n, "off");

    {
        u32 prev_batt = rd_le16(t_node_r + NODE_OFF_BATT_MV);
        u32 rst0 = s_ema_reset_cnt;
        s_mock_batt_mv = 0u;
        n = rptr_cmd("set adc.multiplier 1.250");
        expect_eq("rptr: set adc.multiplier 1.250", t_resp, n, "OK - multiplier set to 1.250");
        expect_cond("rptr: adc.multiplier calls ema_reset", s_ema_reset_cnt == rst0 + 1u, "ema_reset+1");
        expect_cond("rptr: adc.multiplier preserves batt_mv when hal=0",
                    rd_le16(t_node_r + NODE_OFF_BATT_MV) == prev_batt, "batt_mv preserved");
        n = rptr_cmd("get adc.multiplier");
        expect_eq("rptr: get adc.multiplier", t_resp, n, "> 1.250");

        s_mock_batt_mv = 4135u;
        n = rptr_cmd("set adc.multiplier 4.900");
        expect_eq("rptr: set adc.multiplier 4.900", t_resp, n, "OK - multiplier set to 4.900");
        expect_cond("rptr: adc.multiplier refreshes batt_mv immediately",
                    s_ema_reset_cnt == rst0 + 2u && rd_le16(t_node_r + NODE_OFF_BATT_MV) == 4135u,
                    "ema_reset+2 & batt_mv=4135");

        s_mock_batt_mv = 4080u;
        n = rptr_cmd("set adc.multiplier 0");
        expect_eq("rptr: set adc.multiplier 0", t_resp, n, "OK - using default board multiplier");
        expect_cond("rptr: adc.multiplier 0 refreshes batt_mv immediately",
                    s_ema_reset_cnt == rst0 + 3u && rd_le16(t_node_r + NODE_OFF_BATT_MV) == 4080u,
                    "ema_reset+3 & batt_mv=4080");

        s_mock_batt_mv = 0u;
        wr_le16(t_node_r + NODE_OFF_BATT_MV, (u16)prev_batt);
        (void)rptr_cmd("set adc.multiplier 1.250");
    }

    n = rptr_cmd("get bootloader.ver");
    expect_known("rptr: get bootloader.ver", t_resp, n, "> <ver> / Error: unsupported");

    n = rptr_cmd("get pwrmgt.support");
    expect_pfx("rptr: get pwrmgt.support", t_resp, n, "> ");
    n = rptr_cmd("get pwrmgt.source");
    expect_known("rptr: get pwrmgt.source", t_resp, n, "> external|battery / ERROR:");
    n = rptr_cmd("get pwrmgt.bootreason");
    expect_pfx("rptr: get pwrmgt.bootreason", t_resp, n, "> Reset:");
    n = rptr_cmd("get pwrmgt.bootmv");
    expect_known("rptr: get pwrmgt.bootmv", t_resp, n, "> N mV / ERROR:");

    n = rptr_cmd("set screen manual");
    expect_pfx("rptr: set screen manual", t_resp, n, "OK");
    n = rptr_cmd("get screen");
    expect_eq("rptr: get screen -> manual", t_resp, n, "> manual");
    n = rptr_cmd("set screen auto");
    expect_pfx("rptr: set screen auto", t_resp, n, "OK");

    n = rptr_cmd("set led off");
    expect_pfx("rptr: set led off", t_resp, n, "OK");
    n = rptr_cmd("get led");
    expect_eq("rptr: get led -> off", t_resp, n, "> off");
    n = rptr_cmd("set led on");
    expect_pfx("rptr: set led on", t_resp, n, "OK");

    n = rptr_cmd("get buzzer");
    expect_known("rptr: get buzzer", t_resp, n, "> on|off / Error: unsupported");
    n = rptr_cmd("set buzzer off");
    expect_known("rptr: set buzzer off", t_resp, n, "OK - / Error: this board has no speaker");

    sec_end();
}

/* ============================================================================
 * 12. Bridge
 * ============================================================================ */
static void test_sec12_bridge(void) {
    sec_begin("12. Bridge");
    u32 n;

    n = rptr_cmd("get bridge.type");
    expect_pfx("rptr: get bridge.type", t_resp, n, "> ");

    n = rptr_cmd("set bridge.enabled on");
    expect_pfx("rptr: set bridge.enabled on", t_resp, n, "OK");
    n = rptr_cmd("get bridge.enabled");
    expect_eq("rptr: get bridge.enabled -> on", t_resp, n, "> on");
    n = rptr_cmd("set bridge.enabled off");
    expect_pfx("rptr: set bridge.enabled off", t_resp, n, "OK");

    n = rptr_cmd("set bridge.delay 250");
    expect_eq("rptr: set bridge.delay 250", t_resp, n, "OK");
    n = rptr_cmd("get bridge.delay");
    expect_eq("rptr: get bridge.delay -> 250", t_resp, n, "> 250");
    n = rptr_cmd("set bridge.delay 15000");
    expect_pfx("rptr: set bridge.delay 15000 rejected", t_resp, n, "Error:");

    n = rptr_cmd("set bridge.source rx");
    expect_eq("rptr: set bridge.source rx", t_resp, n, "OK");
    n = rptr_cmd("get bridge.source");
    expect_eq("rptr: get bridge.source -> logRx", t_resp, n, "> logRx");

    n = rptr_cmd("set bridge.channel 6");
    expect_pfx("rptr: set bridge.channel 6", t_resp, n, "OK");
    n = rptr_cmd("get bridge.channel");
    expect_eq("rptr: get bridge.channel -> 6", t_resp, n, "> 6");
    n = rptr_cmd("set bridge.channel 15");
    expect_pfx("rptr: set bridge.channel 15 rejected", t_resp, n, "Error:");

    n = rptr_cmd("set bridge.secret TESTSEC");
    expect_eq("rptr: set bridge.secret", t_resp, n, "OK");
    n = rptr_cmd("get bridge.secret");
    expect_eq("rptr: get bridge.secret -> TESTSEC", t_resp, n, "> TESTSEC");

    n = rptr_cmd("get bridge.baud");
    expect_known("rptr: get bridge.baud", t_resp, n, "> <baud>");
    n = rptr_cmd("set bridge.baud 115200");
    expect_known("rptr: set bridge.baud 115200", t_resp, n, "OK");

    sec_end();
}

/* ============================================================================
 * 13. Wi-Fi & MQTT Observer (Repeater)
 * ============================================================================ */
static void test_sec13_wifi_mqtt(void) {
    sec_begin("13. Wi-Fi & MQTT Observer (Repeater)");
    u32 n;

    n = rptr_cmd("set wifi.ssid MeshNetAP");
    expect_pfx("rptr: set wifi.ssid", t_resp, n, "OK");
    n = rptr_cmd("get wifi.ssid");
    expect_eq("rptr: get wifi.ssid", t_resp, n, "> MeshNetAP");

    /* An open network needs an empty password: it must be possible to remove the old one */
    n = rptr_cmd("set wifi.pwd OldSecret");
    n = rptr_cmd("set wifi.pwd");
    expect_cond("rptr: bare set wifi.pwd clears it", g_rptr_wifi_pwd[0] == 0u, "cleared");
    n = rptr_cmd("set wifi.pwd OldSecret");
    n = rptr_cmd("set wifi.clear");
    expect_pfx("rptr: set wifi.clear", t_resp, n, "OK");
    expect_cond("rptr: set wifi.clear clears it", g_rptr_wifi_pwd[0] == 0u, "cleared");
    n = rptr_cmd("set wifi.pwd SuperSecret");
    expect_pfx("rptr: set wifi.pwd", t_resp, n, "OK");

    n = rptr_cmd("set wifi.enabled on");
    expect_pfx("rptr: set wifi.enabled on", t_resp, n, "OK");
    n = rptr_cmd("get wifi.enabled");
    expect_eq("rptr: get wifi.enabled -> on", t_resp, n, "> on");

    n = rptr_cmd("get wifi.status");
    expect_pfx("rptr: get wifi.status", t_resp, n, "> ");

    n = rptr_cmd("get mqtt.status");
    expect_pfx("rptr: get mqtt.status", t_resp, n, "> ");
    n = rptr_cmd("send mqtt.status");
    expect_eq("rptr: send mqtt.status", t_resp, n, "OK");

    n = rptr_cmd("set mqtt.iata oms");
    expect_pfx("rptr: set mqtt.iata", t_resp, n, "OK");
    n = rptr_cmd("get mqtt.iata");
    expect_eq("rptr: get mqtt.iata -> OMS", t_resp, n, "> OMS");

    n = rptr_cmd("set mqtt.status on");
    expect_eq("rptr: set mqtt.status on", t_resp, n, "OK");
    n = rptr_cmd("get mqtt.statuscfg");
    expect_eq("rptr: get mqtt.statuscfg -> on", t_resp, n, "> on");

    n = rptr_cmd("set mqtt.packets on");
    expect_eq("rptr: set mqtt.packets on", t_resp, n, "OK");
    n = rptr_cmd("get mqtt.packets");
    expect_eq("rptr: get mqtt.packets -> on", t_resp, n, "> on");

    n = rptr_cmd("set mqtt.tx on");
    expect_eq("rptr: set mqtt.tx on", t_resp, n, "OK");
    n = rptr_cmd("get mqtt.tx");
    expect_eq("rptr: get mqtt.tx -> on", t_resp, n, "> on");

    n = rptr_cmd("set mqtt.raw on");
    expect_eq("rptr: set mqtt.raw on", t_resp, n, "OK");
    n = rptr_cmd("get mqtt.raw");
    expect_eq("rptr: get mqtt.raw -> on", t_resp, n, "> on");

    n = rptr_cmd("set mqtt.owner 0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef");
    expect_eq("rptr: set mqtt.owner valid", t_resp, n, "OK - rebooting to apply");
    n = rptr_cmd("get mqtt.owner");
    expect_eq("rptr: get mqtt.owner", t_resp, n, "> 0123456789ABCDEF0123456789ABCDEF0123456789ABCDEF0123456789ABCDEF");

    n = rptr_cmd("set mqtt.email ops@ommesh.ru");
    expect_eq("rptr: set mqtt.email", t_resp, n, "OK - rebooting to apply");
    n = rptr_cmd("get mqtt.email");
    expect_eq("rptr: get mqtt.email", t_resp, n, "> ops@ommesh.ru");

    n = rptr_cmd("get mqtt.client_version");
    expect_pfx("rptr: get mqtt.client_version", t_resp, n, "> ");

    n = rptr_cmd("set mqtt.ommesh on");
    expect_eq("rptr: set mqtt.ommesh on", t_resp, n, "OK - rebooting to apply");
    n = rptr_cmd("get mqtt.ommesh");
    expect_eq("rptr: get mqtt.ommesh -> on", t_resp, n, "> on");

    n = rptr_cmd("set mqtt.meshcoretel on");
    expect_eq("rptr: set mqtt.meshcoretel on", t_resp, n, "OK - rebooting to apply");
    n = rptr_cmd("get mqtt.meshcoretel");
    expect_eq("rptr: get mqtt.meshcoretel -> on", t_resp, n, "> on");

    /* Strict on/off validation for MQTT switches (PR #67 parity) */
    {
        static const char *const sw_cmds[] = {
            "set mqtt.status 1",      "set mqtt.status 0",      "set mqtt.status",
            "set mqtt.packets 1",     "set mqtt.packets 0",     "set mqtt.packets",
            "set mqtt.tx 1",          "set mqtt.tx 0",          "set mqtt.tx",
            "set mqtt.raw 1",         "set mqtt.raw 0",         "set mqtt.raw",
            "set mqtt.ommesh 1",      "set mqtt.ommesh 0",      "set mqtt.ommesh",
            "set mqtt.meshcoretel 1", "set mqtt.meshcoretel 0", "set mqtt.meshcoretel",
        };
        for (u32 i = 0u; i < 18u; i++) {
            n = rptr_cmd(sw_cmds[i]);
            expect_eq("rptr: mqtt switch rejects invalid value", t_resp, n, "Err - on or off");
        }
        /* All switches remain 'on' after rejected writes */
        n = rptr_cmd("get mqtt.statuscfg");   expect_eq("rptr: mqtt.statuscfg intact", t_resp, n, "> on");
        n = rptr_cmd("get mqtt.packets");     expect_eq("rptr: mqtt.packets intact", t_resp, n, "> on");
        n = rptr_cmd("get mqtt.tx");          expect_eq("rptr: mqtt.tx intact", t_resp, n, "> on");
        n = rptr_cmd("get mqtt.raw");         expect_eq("rptr: mqtt.raw intact", t_resp, n, "> on");
        n = rptr_cmd("get mqtt.ommesh");      expect_eq("rptr: mqtt.ommesh intact", t_resp, n, "> on");
        n = rptr_cmd("get mqtt.meshcoretel"); expect_eq("rptr: mqtt.meshcoretel intact", t_resp, n, "> on");

        /* Empty / whitespace mqtt.iata resets to UNSET; invalid chars sanitized to '_' */
        n = rptr_cmd("set mqtt.iata   oms!long  ");
        expect_eq("rptr: set mqtt.iata sanitize", t_resp, n, "OK - iata OMS_LON, rebooting to apply");
        n = rptr_cmd("get mqtt.iata");
        expect_eq("rptr: get mqtt.iata -> OMS_LON", t_resp, n, "> OMS_LON");
        n = rptr_cmd("set mqtt.iata");
        expect_eq("rptr: set mqtt.iata empty -> UNSET", t_resp, n, "OK - iata UNSET, rebooting to apply");
        n = rptr_cmd("get mqtt.iata");
        expect_eq("rptr: get mqtt.iata -> UNSET", t_resp, n, "> UNSET");
        n = rptr_cmd("set mqtt.iata oms");
        expect_eq("rptr: restore mqtt.iata oms", t_resp, n, "OK - iata OMS, rebooting to apply");
    }

    sec_end();
}

/* ============================================================================
 * 14. Firmware Auto-Update & OTA Policy (Repeater)
 * ============================================================================ */
static void test_sec14_fw_ota(void) {
    sec_begin("14. Firmware Auto-Update & OTA Policy");
    u32 n;

    n = rptr_cmd("fw");
    expect_known("rptr: fw status", t_resp, n, "fw summary");
    expect_cond("rptr: fw <= 135B", n <= 135u, "lora limit");
    n = rptr_cmd("fw help");
    expect_pfx("rptr: fw help", t_resp, n, "> fw [");
    expect_cond("rptr: fw help <= 135B", n <= 135u, "lora limit");
    n = rptr_cmd("fw ?");
    expect_pfx("rptr: fw ?", t_resp, n, "> fw [");
    n = rptr_cmd("fw info");
    expect_pfx("rptr: fw info", t_resp, n, "> ");
    n = rptr_cmd_remote(1770005990u, "fw info");
    expect_pfx("rptr: fw info remote", t_resp, n, "> ");
    expect_cond("rptr: fw info remote <= 135B", n <= 135u, "lora limit");
    n = rptr_cmd("fw check");
    expect_known("rptr: fw check", t_resp, n, "OK - / Error:");
    n = rptr_cmd("fw update");
    expect_known("rptr: fw update", t_resp, n, "OK - / Error:");
    n = rptr_cmd("fw install");
    expect_known("rptr: fw install", t_resp, n, "OK - / Error: nothing ready");
    n = rptr_cmd("fw cancel");
    expect_pfx("rptr: fw cancel", t_resp, n, "OK - ");
    n = rptr_cmd("fw rollback");
    expect_known("rptr: fw rollback", t_resp, n, "OK - / Error:");
    n = rptr_cmd("fw tcp");
    expect_known("rptr: fw tcp", t_resp, n, "OK - / Error:");

    n = rptr_cmd("get fw.root");
    expect_pfx("rptr: get fw.root", t_resp, n, "> ");
    /* owner before root must fail */
    n = rptr_cmd("set fw.owner 1111111111111111111111111111111111111111111111111111111111111111");
    expect_pfx("rptr: set fw.owner without root rejected", t_resp, n, "Error:");

    n = rptr_cmd("set fw.root aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa");
    expect_pfx("rptr: set fw.root pin", t_resp, n, "OK");
    n = rptr_cmd_remote(1770006000u, "set fw.root off");
    expect_pfx("rptr: set fw.root change remote rejected", t_resp, n, "Error:");

    n = rptr_cmd("set fw.owner bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb");
    expect_pfx("rptr: set fw.owner pin", t_resp, n, "OK");
    n = rptr_cmd("get fw.owner");
    expect_pfx("rptr: get fw.owner", t_resp, n, "> ");
    n = rptr_cmd("set fw.owner off");
    expect_pfx("rptr: set fw.owner off (serial)", t_resp, n, "OK");
    n = rptr_cmd("set fw.root off");
    expect_pfx("rptr: set fw.root off (serial)", t_resp, n, "OK");

    n = rptr_cmd("set fw.auto download");
    expect_pfx("rptr: set fw.auto download", t_resp, n, "OK");
    n = rptr_cmd("get fw.auto");
    expect_eq("rptr: get fw.auto -> download", t_resp, n, "> download");
    n = rptr_cmd("set fw.auto off");
    expect_pfx("rptr: set fw.auto off", t_resp, n, "OK");

    n = rptr_cmd("set fw.channel dev");
    expect_pfx("rptr: set fw.channel dev", t_resp, n, "OK");
    n = rptr_cmd("get fw.channel");
    expect_eq("rptr: get fw.channel -> dev", t_resp, n, "> dev");

    n = rptr_cmd("set fw.source auto");
    expect_pfx("rptr: set fw.source auto", t_resp, n, "OK");
    n = rptr_cmd("get fw.source");
    expect_eq("rptr: get fw.source -> auto", t_resp, n, "> auto");

    n = rptr_cmd("set fw.serve on");
    expect_pfx("rptr: set fw.serve on", t_resp, n, "OK");
    n = rptr_cmd("get fw.serve");
    expect_eq("rptr: get fw.serve -> on", t_resp, n, "> on");

    n = rptr_cmd("set fw.server fw.ommesh.ru");
    expect_pfx("rptr: set fw.server", t_resp, n, "OK");
    n = rptr_cmd("get fw.server");
    expect_eq("rptr: get fw.server", t_resp, n, "> fw.ommesh.ru");

    sec_end();
}

/* ============================================================================
 * 15. Room Server
 * ============================================================================ */
static void test_sec15_room_server(void) {
    sec_begin("15. Room Server");
    u32 n;

    n = rptr_cmd("set room on");
    expect_pfx("rptr: set room on", t_resp, n, "OK - room server on");
    n = rptr_cmd("get room");
    expect_eq("rptr: get room -> on", t_resp, n, "> on");
    n = rptr_cmd("set room off");
    expect_pfx("rptr: set room off", t_resp, n, "OK - room server off");

    n = room_cmd("room.post Maintenance at 5");
    expect_eq("room: room.post message", t_resp, n, "OK");
    n = room_cmd("room.post");
    expect_eq("room: room.post empty", t_resp, n, "ERR empty message");
    n = room_cmd("get role");
    expect_eq("room: get role -> room_server", t_resp, n, "> room_server");
    n = room_cmd("set repeat on");
    expect_eq("room: set repeat on deprecated", t_resp, n, "ERR - repeat now deprecated");
    n = room_cmd("neighbors");
    expect_eq("room: neighbors not supported", t_resp, n, "not supported");
    n = room_cmd("discover.neighbors");
    expect_eq("room: discover.neighbors unknown", t_resp, n, "Unknown command");

    sec_end();
}

/* ============================================================================
 * 16. Companion CLI (CMD_RUN_CLI_COMMAND = 66)
 * ============================================================================ */
static void test_sec16_companion_cli(void) {
    sec_begin("16. Companion CLI (CMD_RUN_CLI_COMMAND)");
    u32 n;

    n = comp_cmd("no_such_comp_cmd");
    expect_eq("comp: unknown command reply", t_resp, n, "Unknown command");

    n = comp_cmd("01|ver");
    expect_pfx("comp: XX| prefix echo", t_resp, n, "01|");

    n = comp_cmd("ver");
    expect_known("comp: ver", t_resp, n, "version");
    n = comp_cmd("board");
    expect_known("comp: board", t_resp, n, "board");
    n = comp_cmd("mcrs");
    expect_pfx("comp: mcrs", t_resp, n, "> MCEP v4");
    n = comp_cmd("mcep");
    expect_pfx("comp: mcep", t_resp, n, "> MCEP v4");
    n = comp_cmd("mcep features");
    expect_has("comp: mcep features", t_resp, n, "peer_data:1");
    expect_has("comp: mcep tx_queue feature", t_resp, n, "tx_queue:1");
    expect_has("comp: mcep spooler_client feature", t_resp, n, "spooler_client:2");
    n = comp_cmd("sensor scan");
    expect_cond("comp: sensor scan (not bare OK)", !is_unknown_reply(t_resp, n) && !str_eq_n(t_resp, n, "OK"), "scan reply");
    n = comp_cmd("log");
    expect_cond("comp: log (not bare OK)", !is_unknown_reply(t_resp, n) && !str_eq_n(t_resp, n, "OK"), "boot log");

    n = comp_cmd("set name MyPhone");
    expect_eq("comp: set name valid", t_resp, n, "OK");
    n = comp_cmd("get name");
    expect_eq("comp: get name", t_resp, n, "> MyPhone");
    n = comp_cmd("set name Bad[Name]");
    expect_eq("comp: set name bad chars rejected", t_resp, n, "Error, bad chars");

    n = comp_cmd("set pin 123456");
    expect_eq("comp: set pin 123456", t_resp, n, "> pin is now 123456");
    n = comp_cmd("set pin 42");
    expect_pfx("comp: set pin 42 rejected", t_resp, n, "Error");

    n = comp_cmd("set rtpath on");
    expect_eq("comp: set rtpath on", t_resp, n, "OK");
    n = comp_cmd("get rtpath");
    expect_eq("comp: get rtpath -> on", t_resp, n, "> on");

    n = comp_cmd("set flood.guard on");
    expect_eq("comp: set flood.guard on", t_resp, n, "OK");
    n = comp_cmd("get flood.guard");
    expect_eq("comp: get flood.guard -> on", t_resp, n, "> on");

    n = comp_cmd("set ui.show_clock 1");
    expect_eq("comp: set ui.show_clock 1", t_resp, n, "> now 1");
    n = comp_cmd("get ui.show_clock");
    expect_eq("comp: get ui.show_clock -> 1", t_resp, n, "> 1");

    n = comp_cmd("set tz.offset 5.75");
    expect_eq("comp: set tz.offset 5.75", t_resp, n, "OK");
    n = comp_cmd("get tz.offset");
    expect_eq("comp: get tz.offset -> 5.75", t_resp, n, "> 5.75");
    n = comp_cmd("set tz.offset 20");
    expect_eq("comp: set tz.offset 20 rejected", t_resp, n, "Error, must be from -12 to +14");

    n = comp_cmd("set ble.name MyBLE");
    expect_has("comp: set ble.name", t_resp, n, "MyBLE");
    n = comp_cmd("get ble.name");
    expect_eq("comp: get ble.name", t_resp, n, "> MyBLE");

    n = comp_cmd("set screen off");
    expect_pfx("comp: set screen off", t_resp, n, "OK");
    n = comp_cmd("get screen");
    expect_eq("comp: get screen -> off", t_resp, n, "> off");

    n = comp_cmd("set led off");
    expect_pfx("comp: set led off", t_resp, n, "OK");
    n = comp_cmd("get led");
    expect_eq("comp: get led -> off", t_resp, n, "> off");

    n = comp_cmd("set adc.multiplier 1.500");
    expect_eq("comp: set adc.multiplier", t_resp, n, "OK - multiplier set to 1.500");
    n = comp_cmd("get adc.multiplier");
    expect_eq("comp: get adc.multiplier", t_resp, n, "> 1.500");

    /* Periodic adverts on companion */
    n = comp_cmd("set advert.interval 120");
    expect_eq("comp: set advert.interval 120", t_resp, n, "OK");
    n = comp_cmd("get advert.interval");
    expect_eq("comp: get advert.interval -> 120", t_resp, n, "> 120");
    n = comp_cmd("set flood.advert.interval 24");
    expect_eq("comp: set flood.advert.interval 24", t_resp, n, "OK");
    n = comp_cmd("get flood.advert.interval");
    expect_eq("comp: get flood.advert.interval -> 24", t_resp, n, "> 24");

    /* TimeSync on companion */
    n = comp_cmd("time sync");
    expect_cond("comp: time sync", str_pfx_n(t_resp, n, "OK - ") || str_pfx_n(t_resp, n, "Error:"), "OK - / Error:");
    n = comp_cmd("get time.status");
    expect_pfx("comp: get time.status", t_resp, n, "> ");
    n = comp_cmd("set time.sync listen");
    expect_pfx("comp: set time.sync listen", t_resp, n, "OK");
    n = comp_cmd("get time.sync");
    expect_eq("comp: get time.sync -> listen", t_resp, n, "> listen");

    /* GPS on companion */
    n = comp_cmd("gps");
    expect_cond("comp: gps", !is_unknown_reply(t_resp, n) && !str_eq_n(t_resp, n, "OK"), "off / on");
    n = comp_cmd("gps advert share");
    expect_eq("comp: gps advert share", t_resp, n, "ok");
    n = comp_cmd("gps setloc");
    expect_cond("comp: gps setloc", str_eq_n(t_resp, n, "ok") || str_eq_n(t_resp, n, "no fix") || str_eq_n(t_resp, n, "Can't find GPS"), "ok / no fix / Can't find GPS");
    n = comp_cmd("gps diag");
    expect_cond("comp: gps diag", str_pfx_n(t_resp, n, "req:") || str_eq_n(t_resp, n, "Can't find GPS"), "req: / Can't find GPS");

    /* Radio prefs on companion */
    n = comp_cmd("get radio");
    expect_pfx("comp: get radio", t_resp, n, "> 869.618,");
    n = comp_cmd("get freq");
    expect_eq("comp: get freq", t_resp, n, "> 869.618");
    n = comp_cmd("set tx 15");
    expect_eq("comp: set tx 15", t_resp, n, "OK");
    n = comp_cmd("get tx");
    expect_eq("comp: get tx -> 15", t_resp, n, "> 15");
    n = comp_cmd("set cad on");
    expect_eq("comp: set cad on", t_resp, n, "OK");
    n = comp_cmd("get cad");
    expect_eq("comp: get cad -> on", t_resp, n, "> on");
    n = comp_cmd("set int.thresh 12");
    expect_eq("comp: set int.thresh 12", t_resp, n, "OK");
    n = comp_cmd("get int.thresh");
    expect_eq("comp: get int.thresh -> 12", t_resp, n, "> 12");
    n = comp_cmd("set radio.rxgain on");
    expect_eq("comp: set radio.rxgain on", t_resp, n, "OK");
    n = comp_cmd("get radio.rxgain");
    expect_eq("comp: get radio.rxgain -> on", t_resp, n, "> on");
    n = comp_cmd("get radio.fem.rxgain");
    expect_cond("comp: get radio.fem.rxgain", str_pfx_n(t_resp, n, "> ") || str_eq_n(t_resp, n, "Error: unsupported"), "> on|off / Error: unsupported");
    n = comp_cmd("set rxdelay 1.5");
    expect_eq("comp: set rxdelay 1.5", t_resp, n, "OK");
    n = comp_cmd("get rxdelay");
    expect_pfx("comp: get rxdelay -> 1.5", t_resp, n, "> 1.5");
    n = comp_cmd("set txdelay 0.4");
    expect_eq("comp: set txdelay 0.4", t_resp, n, "OK");
    n = comp_cmd("get txdelay");
    expect_pfx("comp: get txdelay -> 0.4", t_resp, n, "> 0.4");
    n = comp_cmd("set direct.txdelay 0.2");
    expect_eq("comp: set direct.txdelay 0.2", t_resp, n, "OK");
    n = comp_cmd("get direct.txdelay");
    expect_pfx("comp: get direct.txdelay -> 0.2", t_resp, n, "> 0.2");
    n = comp_cmd("set agc.reset.interval 20");
    expect_eq("comp: set agc.reset.interval 20", t_resp, n, "OK - interval rounded to 20");
    n = comp_cmd("get agc.reset.interval");
    expect_eq("comp: get agc.reset.interval -> 20", t_resp, n, "> 20");
    n = comp_cmd("set multi.acks 1");
    expect_eq("comp: set multi.acks 1", t_resp, n, "OK");
    n = comp_cmd("get multi.acks");
    expect_eq("comp: get multi.acks -> 1", t_resp, n, "> 1");
    n = comp_cmd("set path.hash.mode 2");
    expect_eq("comp: set path.hash.mode 2", t_resp, n, "OK");
    n = comp_cmd("get path.hash.mode");
    expect_eq("comp: get path.hash.mode -> 2", t_resp, n, "> 2");

    /* Wi-Fi CLI on companion */
    n = comp_cmd("set wifi.ssid HomeWifi");
    expect_pfx("comp: set wifi.ssid", t_resp, n, "> wifi.ssid is now HomeWifi");
    n = comp_cmd("get wifi.ssid");
    expect_eq("comp: get wifi.ssid", t_resp, n, "> HomeWifi");
    n = comp_cmd("set wifi.pwd pass1234");
    expect_eq("comp: set wifi.pwd", t_resp, n, "> wifi.pwd updated (reboot to apply)");
    n = comp_cmd("get wifi.pwd");
    expect_eq("comp: get wifi.pwd", t_resp, n, "> pass1234");
    n = comp_cmd("set wifi.enabled 1");
    expect_eq("comp: set wifi.enabled 1", t_resp, n, "> wifi.enabled is now 1 (reboot to apply)");
    n = comp_cmd("get wifi.enabled");
    expect_eq("comp: get wifi.enabled -> 1", t_resp, n, "> 1");
    n = comp_cmd("get wifi.tcp");
    expect_eq("comp: default wifi.tcp -> 0", t_resp, n, "> 0");
    n = comp_cmd("set wifi.tcp on");
    expect_eq("comp: set wifi.tcp on", t_resp, n, "OK - wifi.tcp on");
    n = comp_cmd("get wifi.tcp");
    expect_eq("comp: get wifi.tcp -> 1", t_resp, n, "> 1");
    n = comp_cmd("set wifi.tcp bad");
    expect_pfx("comp: set wifi.tcp invalid", t_resp, n, "Err");
    n = comp_cmd("set wifi.tcp 0");
    expect_eq("comp: set wifi.tcp 0", t_resp, n, "OK - wifi.tcp off");
    n = comp_cmd("get wifi.tcp");
    expect_eq("comp: get wifi.tcp -> 0", t_resp, n, "> 0");
    n = comp_cmd("get wifi.status");
    expect_pfx("comp: get wifi.status", t_resp, n, "> ");
    n = comp_cmd("get wifi.ip");
    expect_pfx("comp: get wifi.ip", t_resp, n, "> ");
    n = comp_cmd("set wifi.clear");
    expect_eq("comp: set wifi.clear", t_resp, n, "> wifi config cleared (reboot to apply)");

    /* Firmware CLI on companion */
    n = comp_cmd("fw");
    expect_cond("comp: fw", !is_unknown_reply(t_resp, n) && !str_eq_n(t_resp, n, "OK"), "fw summary");
    expect_cond("comp: fw <= 135B", n <= 135u, "lora/frame limit");
    n = comp_cmd("fw help");
    expect_pfx("comp: fw help", t_resp, n, "> fw [");
    expect_cond("comp: fw help <= 135B", n <= 135u, "lora/frame limit");
    n = comp_cmd("fw info");
    expect_pfx("comp: fw info", t_resp, n, "> ");
    n = comp_cmd("fw check");
    expect_cond("comp: fw check", str_pfx_n(t_resp, n, "OK - ") || str_pfx_n(t_resp, n, "Error:"), "OK - / Error:");
    n = comp_cmd("fw update");
    expect_cond("comp: fw update", str_pfx_n(t_resp, n, "OK - ") || str_pfx_n(t_resp, n, "Error:"), "OK - / Error:");
    n = comp_cmd("fw install");
    expect_cond("comp: fw install", str_pfx_n(t_resp, n, "OK - ") || str_pfx_n(t_resp, n, "Error:"), "OK - / Error:");
    n = comp_cmd("fw cancel");
    expect_pfx("comp: fw cancel", t_resp, n, "OK - ");
    n = comp_cmd("fw rollback");
    expect_cond("comp: fw rollback", str_pfx_n(t_resp, n, "OK - ") || str_pfx_n(t_resp, n, "Error:"), "OK - / Error:");
    n = comp_cmd("fw ble");
    expect_pfx("comp: fw ble rejected with guidance", t_resp, n, "Error: companion accepts BLE/USB");
    n = comp_cmd("fw wifi");
    expect_pfx("comp: fw wifi rejected with guidance", t_resp, n, "Error: companion accepts BLE/USB");
    n = comp_cmd("get fw.root");
    expect_pfx("comp: get fw.root", t_resp, n, "> ");
    n = comp_cmd("get fw.owner");
    expect_pfx("comp: get fw.owner", t_resp, n, "> ");
    n = comp_cmd("get fw.auto");
    expect_pfx("comp: get fw.auto", t_resp, n, "> ");
    n = comp_cmd("get fw.channel");
    expect_pfx("comp: get fw.channel", t_resp, n, "> ");
    n = comp_cmd("get fw.source");
    expect_pfx("comp: get fw.source", t_resp, n, "> ");
    n = comp_cmd("get fw.server");
    expect_pfx("comp: get fw.server", t_resp, n, "> ");

    /* Reboot / poweroff on companion */
    n = comp_cmd("reboot");
    expect_cond("comp: reboot sets flag", (rd_le16(t_node_c + NODE_OFF_FLAGS) & NODE_FLAG_REBOOT) != 0u, "NODE_FLAG_REBOOT");
    n = comp_cmd("poweroff");
    expect_cond("comp: poweroff sets flag", (rd_le16(t_node_c + NODE_OFF_FLAGS) & NODE_FLAG_POWEROFF) != 0u, "NODE_FLAG_POWEROFF");

    sec_end();
}

/* ============================================================================
 * 17. Flash Persistence Roundtrip (Repeater Prefs/Regions/Identity + Companion)
 * ============================================================================ */
#define CON_SIM_FLASH_SIZE 0x42000u
static ALIGN4 u8 g_con_flash[CON_SIM_FLASH_SIZE];
static ALIGN4 u8 g_con_scratch[4096];

#define CFL_OK  0u
#define CFL_ERR 1u

static u32 g_cfl_fail_writes = 0u;
static u32 g_cfl_fail_wr_lo  = 0u;
static u32 g_cfl_fail_wr_hi  = 0u;
static u32 g_cfl_fail_rd_len = 0u;
static u32 g_cfl_fail_rd_hit = 0u; /* 1-based hit index to fail when len == g_cfl_fail_rd_len */
static u32 g_cfl_rd_len_cnt  = 0u;
static u32 g_cfl_wr_log_cnt  = 0u;
static u32 g_cfl_wr_log_lo   = 0u;
static u32 g_cfl_fail_rd_lo  = 0u;
static u32 g_cfl_fail_rd_hi  = 0u;
static u32 g_cfl_fail_er_lo  = 0u;
static u32 g_cfl_fail_er_hi  = 0u;
static u32 g_cfl_noop_er_lo  = 0u;
static u32 g_cfl_noop_er_hi  = 0u;
static u32 g_cfl_addr_bias   = 0u;
static u32 g_reset_calls;
u32 app_companion_begin_reset(void) { g_reset_calls++; return ERR_CODE_FILE_IO_ERROR; }

static u32 cfl_read(void *ctx, u32 addr, u8 *dst, u32 len) {
    (void)ctx;
    if (addr < g_cfl_addr_bias) return CFL_ERR;
    addr -= g_cfl_addr_bias;
    if (g_cfl_fail_rd_hi > g_cfl_fail_rd_lo &&
        addr < g_cfl_fail_rd_hi && addr + len > g_cfl_fail_rd_lo) {
        return CFL_ERR;
    }
    if (g_cfl_fail_rd_len != 0u && len == g_cfl_fail_rd_len) {
        g_cfl_rd_len_cnt++;
        if (g_cfl_rd_len_cnt == g_cfl_fail_rd_hit) return CFL_ERR;
    }
    if (addr + len > CON_SIM_FLASH_SIZE) return CFL_ERR;
    memcpy(dst, g_con_flash + addr, len);
    return CFL_OK;
}
static u32 cfl_write(void *ctx, u32 addr, const u8 *src, u32 len) {
    (void)ctx;
    if (addr < g_cfl_addr_bias) return CFL_ERR;
    addr -= g_cfl_addr_bias;
    if (g_cfl_fail_wr_hi > g_cfl_fail_wr_lo &&
        addr < g_cfl_fail_wr_hi && addr + len > g_cfl_fail_wr_lo) {
        return CFL_ERR;
    }
    if (g_cfl_fail_writes != 0u) {
        g_cfl_fail_writes--;
        return CFL_ERR;
    }
    if (addr + len > CON_SIM_FLASH_SIZE) return CFL_ERR;
    if (g_cfl_wr_log_lo != 0u && addr >= g_cfl_wr_log_lo) g_cfl_wr_log_cnt++;
    for (u32 i = 0; i < len; i++) g_con_flash[addr + i] &= src[i];
    return CFL_OK;
}
static u32 cfl_erase(void *ctx, u32 addr, u32 len) {
    (void)ctx;
    if (addr < g_cfl_addr_bias) return CFL_ERR;
    addr -= g_cfl_addr_bias;
    if (g_cfl_fail_er_hi > g_cfl_fail_er_lo &&
        addr < g_cfl_fail_er_hi && addr + len > g_cfl_fail_er_lo) {
        return CFL_ERR;
    }
    if ((addr & 4095u) || addr + len > CON_SIM_FLASH_SIZE) return CFL_ERR;
    if (g_cfl_noop_er_hi > g_cfl_noop_er_lo &&
        addr < g_cfl_noop_er_hi && addr + len > g_cfl_noop_er_lo) {
        return CFL_OK; /* simulate silent erase hardware glitch */
    }
    memset(g_con_flash + addr, 0xFF, len);
    return CFL_OK;
}
typedef struct {
    u32 (*read)(void *, u32, u8 *, u32);
    u32 (*write)(void *, u32, const u8 *, u32);
    u32 (*erase)(void *, u32, u32);
    void *ctx;
} ConFlashOps;
static const ConFlashOps k_con_fl = { cfl_read, cfl_write, cfl_erase, 0 };

static void test_sec17_persistence(void) {
    sec_begin("17. Flash Persistence Roundtrip");
    u32 n;

    /* --- 17A. Repeater full prefs + regions + identity save -> reboot -> load --- */
    memset(g_con_flash, 0xFF, sizeof(g_con_flash));
    init_nodes();
    mc_cli_prefs_reset();
    mc_cli_region_reset();

    rptr_cmd("set name PersistedNode");
    rptr_cmd("set ro.password readonly9");
    rptr_cmd("set allow.read.only on");
    rptr_cmd("set owner.info Line1|Line2");
    rptr_cmd("set radio 868.525,62.5,9,6");
    rptr_cmd("set tx 17");
    rptr_cmd("set af 2.5");
    rptr_cmd("set loop.detect moderate");
    rptr_cmd("set advert.interval 90");
    rptr_cmd("set flood.advert.interval 12");
    rptr_cmd("set flood.max 16");
    rptr_cmd("set flood.max.unscoped 3");
    rptr_cmd("set flood.max.advert 2");
    rptr_cmd("set int.thresh 14");
    rptr_cmd("set cad on");
    rptr_cmd("set rxdelay 1.5");
    rptr_cmd("set txdelay 0.75");
    rptr_cmd("set direct.txdelay 0.25");
    rptr_cmd("set agc.reset.interval 60");
    rptr_cmd("set multi.acks 1");
    rptr_cmd("set max.resend 3");
    rptr_cmd("set dyncr on");
    rptr_cmd("set room on");
    rptr_cmd("set led off");
    rptr_cmd("set bridge.enabled on");
    rptr_cmd("set bridge.delay 750");
    rptr_cmd("set bridge.secret MYSECRET");
    rptr_cmd("set bridge.baud 57600");
    rptr_cmd("set mqtt.iata OMS");
    rptr_cmd("set mqtt.owner AABBCCDDEEFF00112233445566778899AABBCCDDEEFF00112233445566778899");
    rptr_cmd("set mqtt.email a@b.c");
    rptr_cmd("set mqtt.raw on");
    rptr_cmd("set fw.auto download");
    rptr_cmd("set fw.channel dev");
    rptr_cmd("set fw.serve on");
    rptr_cmd("set fw.server ota.test");
    rptr_cmd("sensor add temp0 0x48 0x00 u16be 0.0625 0 temp");
    rptr_cmd("region put #eu");
    rptr_cmd("region put #ru");
    rptr_cmd("region denyf #ru");
    rptr_cmd("region home #eu");
    rptr_cmd("region default #eu");
    rptr_cmd("region save");

    u8 saved_pub[32];
    memcpy(saved_pub, t_node_r + NODE_OFF_PUB_KEY, 32u);

    expect_cond("persist: save_identity", mc_repeater_save_identity(t_node_r, &k_con_fl, 0u) == 1u, "ok");
    expect_cond("persist: save_prefs",    mc_repeater_save_prefs(t_node_r, &k_con_fl, 0u, g_con_scratch) == 1u, "ok");
    expect_cond("persist: save_regions",  mc_repeater_save_regions(&k_con_fl, 0u, g_con_scratch) == 1u, "ok");

    /* Simulate cold reboot: wipe RAM state */
    memset(t_node_r, 0, sizeof(t_node_r));
    t_node_r[NODE_OFF_ROLE] = MC_ADV_TYPE_REPEATER;
    memset(g_rptr_ro_pass, 0, 16u);
    memset(g_rptr_owner_info, 0, 128u);
    memset(g_rptr_mqtt_iata, 0, 16u);
    mc_cli_prefs_reset();
    mc_cli_region_reset();

    expect_cond("persist: load_mcrs_flash", mc_repeater_load_mcrs_flash(t_node_r, &k_con_fl, 0u, g_con_scratch) == 1u, "got_id");
    expect_cond("persist: pubkey restored", memcmp(t_node_r + NODE_OFF_PUB_KEY, saved_pub, 32u) == 0, "pub32");

    n = rptr_cmd("get name");                  expect_eq("persist: name", t_resp, n, "> PersistedNode");
    n = rptr_cmd("get allow.read.only");       expect_eq("persist: allow.read.only", t_resp, n, "> on");
    n = rptr_cmd("get owner.info");            expect_eq("persist: owner.info", t_resp, n, "> Line1|Line2");
    n = rptr_cmd("get radio");                 expect_eq("persist: radio", t_resp, n, "> 868.525,62.5,9,6");
    n = rptr_cmd("get tx");                    expect_eq("persist: tx", t_resp, n, "> 17");
    n = rptr_cmd("get af");                    expect_eq("persist: af", t_resp, n, "> 2.5");
    n = rptr_cmd("get loop.detect");           expect_eq("persist: loop.detect", t_resp, n, "> moderate");
    n = rptr_cmd("get advert.interval");       expect_eq("persist: advert.interval", t_resp, n, "> 90");
    n = rptr_cmd("get flood.advert.interval"); expect_eq("persist: flood.advert.interval", t_resp, n, "> 12");
    n = rptr_cmd("get flood.max");             expect_eq("persist: flood.max", t_resp, n, "> 16");
    n = rptr_cmd("get flood.max.unscoped");    expect_eq("persist: flood.max.unscoped", t_resp, n, "> 3");
    n = rptr_cmd("get flood.max.advert");      expect_eq("persist: flood.max.advert", t_resp, n, "> 2");
    n = rptr_cmd("get int.thresh");            expect_eq("persist: int.thresh", t_resp, n, "> 14");
    n = rptr_cmd("get cad");                   expect_eq("persist: cad", t_resp, n, "> on");
    n = rptr_cmd("get rxdelay");               expect_eq("persist: rxdelay", t_resp, n, "> 1.5");
    n = rptr_cmd("get txdelay");               expect_eq("persist: txdelay", t_resp, n, "> 0.75");
    n = rptr_cmd("get direct.txdelay");        expect_eq("persist: direct.txdelay", t_resp, n, "> 0.25");
    n = rptr_cmd("get agc.reset.interval");    expect_eq("persist: agc.reset.interval", t_resp, n, "> 60");
    n = rptr_cmd("get multi.acks");            expect_eq("persist: multi.acks", t_resp, n, "> 1");
    n = rptr_cmd("get max.resend");            expect_has("persist: max.resend", t_resp, n, "> 3, resends ");
    n = rptr_cmd("get dyncr");                 expect_eq("persist: dyncr", t_resp, n, "> on");
    n = rptr_cmd("get room");                  expect_eq("persist: room", t_resp, n, "> on");
    n = rptr_cmd("get led");                   expect_eq("persist: led", t_resp, n, "> off");
    n = rptr_cmd("get bridge.enabled");        expect_eq("persist: bridge.enabled", t_resp, n, "> on");
    n = rptr_cmd("get bridge.delay");          expect_eq("persist: bridge.delay", t_resp, n, "> 750");
    n = rptr_cmd("get bridge.secret");         expect_eq("persist: bridge.secret", t_resp, n, "> MYSECRET");
    n = rptr_cmd("get bridge.baud");           expect_eq("persist: bridge.baud", t_resp, n, "> 57600");
    n = rptr_cmd("get mqtt.iata");             expect_eq("persist: mqtt.iata", t_resp, n, "> OMS");
    n = rptr_cmd("get mqtt.owner");            expect_eq("persist: mqtt.owner", t_resp, n, "> AABBCCDDEEFF00112233445566778899AABBCCDDEEFF00112233445566778899");
    n = rptr_cmd("get mqtt.email");            expect_eq("persist: mqtt.email", t_resp, n, "> a@b.c");
    n = rptr_cmd("get mqtt.raw");              expect_eq("persist: mqtt.raw", t_resp, n, "> on");
    n = rptr_cmd("get fw.auto");               expect_eq("persist: fw.auto", t_resp, n, "> download");
    n = rptr_cmd("get fw.channel");            expect_eq("persist: fw.channel", t_resp, n, "> dev");
    n = rptr_cmd("get fw.serve");              expect_eq("persist: fw.serve", t_resp, n, "> on");
    n = rptr_cmd("get fw.server");             expect_eq("persist: fw.server", t_resp, n, "> ota.test");
    n = rptr_cmd("sensor list");               expect_has("persist: sensor_desc", t_resp, n, "temp0");
    n = rptr_cmd("region home");               expect_eq("persist: region home", t_resp, n, " home is #eu");
    n = rptr_cmd("region default");            expect_eq("persist: region default", t_resp, n, " default scope is #eu");
    n = rptr_cmd("region list denied");        expect_eq("persist: region denied", t_resp, n, "#ru");

    /* Erase storage wipes flash cleanly */
    expect_cond("persist: erase_storage", mc_repeater_erase_storage(&k_con_fl, 0u) == 1u, "ok");
    expect_cond("persist: reload after erase == 0",
                mc_repeater_load_mcrs_flash(t_node_r, &k_con_fl, 0u, g_con_scratch) == 0u, "erased");

    /* Issue #40 regression: Wi-Fi / MQTT / Bridge setters must mark prefs_dirty for
     * automatic flush_dirty() without setting immediate NODE_FLAG_REBOOT mid-batch. */
    memset(g_con_flash, 0xFF, sizeof(g_con_flash));
    init_nodes();
    mc_cli_prefs_reset();
    (void)mc_repeater_flush_dirty(t_node_r, g_ps_state, &k_con_fl, 0u, g_con_scratch, 100u, NULL, NULL);
    {
        static const char *const dirty_cmds[] = {
            "set wifi.ssid BatchNet",
            "set wifi.pwd BatchPass",
            "set wifi.enabled on",
            "set mqtt.iata OMS",
            "set mqtt.ommesh on",
            "set mqtt.status off",
            "set bridge.delay 333",
        };
        for (u32 i = 0u; i < 7u; i++) {
            rptr_cmd(dirty_cmds[i]);
            expect_cond("persist: net cmd no immediate reboot",
                        (rd_le16(t_node_r + NODE_OFF_FLAGS) & NODE_FLAG_REBOOT) == 0u, "deferred");
            u32 fr = mc_repeater_flush_dirty(t_node_r, g_ps_state, &k_con_fl, 0u,
                                             g_con_scratch, 200u + i * 10u, NULL, NULL);
            expect_cond("persist: net cmd sets prefs_dirty", (fr & 1u) != 0u, "flushed");
        }
    }

    /* --- 17B. Companion prefs save -> reboot -> load --- */
    memset(g_con_flash, 0xFF, sizeof(g_con_flash));
    init_nodes();
    mc_cli_prefs_reset();
    comp_cmd("set pin 654321");
    comp_cmd("set rtpath on");
    comp_cmd("set flood.guard on");
    comp_cmd("set path.hash.mode 2");
    comp_cmd("set ble.name MyComp");
    comp_cmd("set int.thresh 12");
    comp_cmd("set cad on");
    comp_cmd("set rxdelay 2.0");
    comp_cmd("set txdelay 0.8");
    comp_cmd("set agc.reset.interval 120");
    comp_cmd("set fw.auto install");
    comp_cmd("set fw.channel dev");
    comp_cmd("set fw.server comp.ota");

    expect_cond("persist: comp pin synced", g_comp_ble_pin == 654321u, "654321");
    expect_cond("persist: comp save_prefs", mc_companion_save_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch) == 1u, "ok");

    /* Wipe Companion RAM state & reload */
    g_comp_ble_pin = 0u;
    g_comp_hash_mode = 0u;
    g_comp_fg_en = 0u;
    memset(g_comp_ble_name, 0, 32u);
    mc_cli_prefs_reset();

    expect_cond("persist: comp load_prefs", mc_companion_load_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch) == 1u, "ok");
    expect_cond("persist: comp pin restored", g_comp_ble_pin == 654321u, "654321");
    n = comp_cmd("get rtpath");             expect_eq("persist: comp rtpath", t_resp, n, "> on");
    n = comp_cmd("get flood.guard");        expect_eq("persist: comp flood.guard", t_resp, n, "> on");
    n = comp_cmd("get path.hash.mode");     expect_eq("persist: comp hash_mode", t_resp, n, "> 2");
    n = comp_cmd("get ble.name");           expect_eq("persist: comp ble.name", t_resp, n, "> MyComp");
    n = comp_cmd("get int.thresh");         expect_eq("persist: comp int.thresh", t_resp, n, "> 12");
    n = comp_cmd("get cad");                expect_eq("persist: comp cad", t_resp, n, "> on");
    n = comp_cmd("get rxdelay");            expect_eq("persist: comp rxdelay", t_resp, n, "> 2.0");
    n = comp_cmd("get txdelay");            expect_eq("persist: comp txdelay", t_resp, n, "> 0.8");
    n = comp_cmd("get agc.reset.interval"); expect_eq("persist: comp agc", t_resp, n, "> 120");
    n = comp_cmd("get fw.auto");            expect_eq("persist: comp fw.auto", t_resp, n, "> install");
    n = comp_cmd("get fw.channel");         expect_eq("persist: comp fw.channel", t_resp, n, "> dev");
    n = comp_cmd("get fw.server");          expect_eq("persist: comp fw.server", t_resp, n, "> comp.ota");

    /* Companion: Rust prefs, old C prefs, and mixed records import safely. */
    static const struct { const char *text; u8 policy; } loc_cases[] = {
        { "adv_loc=2\n", ADVERT_LOC_PREFS },
        { "advert_loc_policy=1\n", ADVERT_LOC_SHARE },
        { "advert_loc_policy=2\n", ADVERT_LOC_NONE }, /* old C implicit default */
        { "adv_loc=0\nadvert_loc_policy=1\n", ADVERT_LOC_NONE },
        { "advert_loc_policy=0\nadv_loc=2\n", ADVERT_LOC_NONE },
        { "adv_loc=1oops\n", ADVERT_LOC_NONE },
        { "name=NoLocationPreference\n", ADVERT_LOC_NONE },
    };
    for (u32 j = 0u; j < sizeof(loc_cases)/sizeof(loc_cases[0]); j++) {
        const char *p = loc_cases[j].text;
        mc_storage_save_pair_safe(&k_con_fl, 0x2000u, 0x3000u, (const u8 *)p, (u32)strlen(p));
        mc_companion_load_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch);
        expect_cond("persist: comp location import", t_node_c[NODE_OFF_ADVERT_LOC_POLICY] == loc_cases[j].policy, p);
    }
    comp_cmd("set advert.loc prefs");
    mc_companion_save_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch);
    t_node_c[NODE_OFF_ADVERT_LOC_POLICY] = ADVERT_LOC_NONE;
    mc_companion_load_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch);
    expect_cond("persist: explicit comp prefs policy survives restart",
                t_node_c[NODE_OFF_ADVERT_LOC_POLICY] == ADVERT_LOC_PREFS, "prefs");

    /* --- 17C. Companion 350 contacts MCLG flash save -> reboot -> load --- */
    memset(g_con_flash, 0xFF, sizeof(g_con_flash));
    init_nodes();
    g_comp_contact_cnt = 0u;
    g_comp_contacts_dirty = 0u;
    g_comp_mclg_off = 0u;

    {
        u8 in[9] = { '<', 6u, 0u, CMD_FACTORY_RESET, 'r','e','s','e','x' };
        u8 out[32];
        g_reset_calls = 0u;
        mc_companion_handle_frame(t_node_c, in, sizeof(in), out, sizeof(out));
        expect_cond("reset: bad confirmation cannot reach flash", !g_reset_calls, "rejected");
        in[8] = 't';
        g_comp_contact_cnt = 4u;
        g_comp_contacts_dirty = 1u;
        wr_le16(t_node_c + NODE_OFF_FLAGS, 0u);
        u32 len = mc_companion_handle_frame(t_node_c, in, sizeof(in), out, sizeof(out));
        expect_cond("reset: failed erase returns FILE_IO_ERROR and keeps RAM",
                    g_reset_calls == 1u && len == 5u && out[3] == RESP_CODE_ERR &&
                    out[4] == ERR_CODE_FILE_IO_ERROR && g_comp_contact_cnt == 4u &&
                    g_comp_contacts_dirty && !(rd_le16(t_node_c + NODE_OFF_FLAGS) & NODE_FLAG_REBOOT),
                    "no reboot");
        g_comp_contact_cnt = 0u;
        g_comp_contacts_dirty = 0u;
    }

    /* Verify CMD_DEVICE_QUERY reports COMP_MAX_CONTACTS (350 => 175 * 2) */
    {
        u8 qin[5] = { '<', 2u, 0u, CMD_DEVICE_QUERY, 3u };
        u8 qout[128];
        u32 qn = mc_companion_handle_frame(t_node_c, qin, 5u, qout, sizeof(qout));
        expect_cond("persist: device_query max_contacts==350",
                    qn >= 7u && qout[3] == RESP_CODE_DEVICE_INFO && qout[5] == (u8)(COMP_MAX_CONTACTS / 2u),
                    "175");
    }

    /* Populate all 350 contacts via CMD_ADD_UPDATE_CONTACT */
    {
        u8 fin[140];
        u8 fout[32];
        for (u32 i = 0u; i < COMP_MAX_CONTACTS; i++) {
            memset(fin, 0, sizeof(fin));
            fin[0] = '<';
            fin[1] = 132u;
            fin[2] = 0u;
            fin[3] = CMD_ADD_UPDATE_CONTACT;
            fin[4] = (u8)(i & 0xFFu);
            fin[5] = (u8)((i >> 8) & 0xFFu);
            fin[6] = 0xA5u;
            fin[35] = (u8)(0x5Au ^ (i & 0xFFu));
            fin[36] = (u8)((i & 3u) ? (i & 3u) : 1u); /* type 1..3 */
            fin[37] = (u8)(i & 3u);                   /* flags */
            fin[38] = (u8)(i & 3u);                   /* out_path_len */
            fin[39] = (u8)(0x10u + (i & 0x3Fu));      /* out_path[0] */
            fin[103] = 'C';
            fin[104] = (u8)('A' + ((i >> 8) & 0x0Fu));
            fin[105] = (u8)('A' + ((i >> 4) & 0x0Fu));
            fin[106] = (u8)('A' + (i & 0x0Fu));
            u32 fn = mc_companion_handle_frame(t_node_c, fin, 135u, fout, sizeof(fout));
            if (fn < 4u || fout[3] != RESP_CODE_OK) break;
        }
        expect_cond("persist: 350 contacts added", g_comp_contact_cnt == COMP_MAX_CONTACTS, "350");
        expect_cond("persist: contacts dirty flag set", g_comp_contacts_dirty == 1u, "dirty");

        /* Save all 350 contacts to 224 KiB (0x38000, t096 worst-case) region @ base=0x2000 */
        expect_cond("persist: save 350 contacts to MCLG",
                    mc_companion_save_contacts(&k_con_fl, 0x2000u, 0x38000u) == 1u, "ok");

        /* Wipe RAM & reload */
        g_comp_contact_cnt = 0u;
        g_comp_mclg_off = 0u;
        memset(g_comp_contacts, 0, COMP_MAX_CONTACTS * COMP_CONT_STRIDE);

        expect_cond("persist: load 350 contacts from MCLG",
                    mc_companion_load_contacts(&k_con_fl, 0x2000u, 0x38000u, g_con_scratch) == 1u, "ok");
        expect_cond("persist: 350 contacts count restored", g_comp_contact_cnt == COMP_MAX_CONTACTS, "350");

        u32 all_match = 1u;
        for (u32 i = 0u; i < COMP_MAX_CONTACTS; i++) {
            const u8 *c = g_comp_contacts + i * COMP_CONT_STRIDE;
            u8 exp_type = (u8)((i & 3u) ? (i & 3u) : 1u);
            if (c[0] != (u8)(i & 0xFFu) || c[1] != (u8)((i >> 8) & 0xFFu) ||
                c[2] != 0xA5u || c[31] != (u8)(0x5Au ^ (i & 0xFFu)) ||
                c[32] != 'C' || c[33] != (u8)('A' + ((i >> 8) & 0x0Fu)) ||
                c[34] != (u8)('A' + ((i >> 4) & 0x0Fu)) || c[35] != (u8)('A' + (i & 0x0Fu)) ||
                c[64] != exp_type || c[65] != (u8)(i & 3u) ||
                c[66] != (u8)(i & 3u) || c[68] != (u8)(0x10u + (i & 0x3Fu))) {
                all_match = 0u;
                break;
            }
        }
        expect_cond("persist: all 350 contacts verified byte-exact", all_match == 1u, "exact");

        /* Remove contact #349, save second snapshot (tests ring ping-pong in 144 KiB), reload */
        memset(fin, 0, 40u);
        fin[0] = '<'; fin[1] = 33u; fin[2] = 0u;
        fin[3] = CMD_REMOVE_CONTACT;
        fin[4] = (u8)(349u & 0xFFu); fin[5] = (u8)(349u >> 8);
        fin[6] = 0xA5u; fin[35] = (u8)(0x5Au ^ (349u & 0xFFu));
        g_comp_contacts_dirty = 0u;
        mc_companion_handle_frame(t_node_c, fin, 36u, fout, sizeof(fout));
        expect_cond("persist: remove contact sets dirty", g_comp_contact_cnt == 349u && g_comp_contacts_dirty == 1u, "349");
        expect_cond("persist: save 349 contacts (ring slot 2)",
                    mc_companion_save_contacts(&k_con_fl, 0x2000u, 0x38000u) == 1u, "ok");
        g_comp_contact_cnt = 0u;
        memset(g_comp_contacts, 0, COMP_MAX_CONTACTS * COMP_CONT_STRIDE);
        mc_companion_load_contacts(&k_con_fl, 0x2000u, 0x38000u, g_con_scratch);
        expect_cond("persist: 349 contacts restored after ring append", g_comp_contact_cnt == 349u, "349");

        /* Save 0 contacts (empty snapshot) -> reload == 0 */
        g_comp_contact_cnt = 0u;
        expect_cond("persist: save 0 contacts",
                    mc_companion_save_contacts(&k_con_fl, 0x2000u, 0x38000u) == 1u, "ok");
        g_comp_contact_cnt = 42u;
        mc_companion_load_contacts(&k_con_fl, 0x2000u, 0x38000u, g_con_scratch);
        expect_cond("persist: 0 contacts restored", g_comp_contact_cnt == 0u, "0");

        /* --- 17D. Contact durability: ring-tag fault, 216->217 upgrade, partial-read guard --- */
        memset(g_con_flash, 0xFF, sizeof(g_con_flash));
        g_comp_contact_cnt = 0u;
        g_comp_mclg_off = 0u;

        /* 1) First write fails ring-tag -> must NOT report success or switch offset; retry commits tag only */
        for (u32 i = 0u; i < 12u; i++) {
            memset(fin, 0, sizeof(fin));
            fin[0] = '<'; fin[1] = 132u; fin[2] = 0u; fin[3] = CMD_ADD_UPDATE_CONTACT;
            fin[4] = (u8)i; fin[5] = 0x42u; fin[36] = 1u;
            fin[103] = 'R'; fin[104] = (u8)('A' + i);
            mc_companion_handle_frame(t_node_c, fin, 135u, fout, sizeof(fout));
        }
        g_cfl_fail_wr_lo = 0x2000u + 0xA000u;
        g_cfl_fail_wr_hi = 0x2000u + 0xC000u;
        expect_cond("persist: ring-tag write failure returns 0",
                    mc_companion_save_contacts(&k_con_fl, 0x2000u, 0x38000u) == 0u &&
                    g_comp_mclg_off == 0u, "fail_tag");
        g_cfl_fail_wr_lo = 0u;
        g_cfl_fail_wr_hi = 0u;
        g_cfl_wr_log_lo  = 0x2000u + 0x14000u;
        g_cfl_wr_log_cnt = 0u;
        expect_cond("persist: ring-tag retry succeeds without duplicating snapshot",
                    mc_companion_save_contacts(&k_con_fl, 0x2000u, 0x38000u) == 1u &&
                    g_cfl_wr_log_cnt == 0u && g_comp_mclg_off == 0x14000u, "retry_tag_only");
        g_cfl_wr_log_lo = 0u;
        g_comp_contact_cnt = 0u;
        g_comp_mclg_off = 0u;
        expect_cond("persist: reload after ring-tag retry restores 12 contacts",
                    mc_companion_load_contacts(&k_con_fl, 0x2000u, 0x38000u, g_con_scratch) == 1u &&
                    g_comp_contact_cnt == 12u, "12");

        /* 2) Legacy 0x28000 (216 contacts) -> 217 upgrade with ring-tag fault preserves legacy 216 on reboot */
        memset(g_con_flash, 0xFF, sizeof(g_con_flash));
        g_comp_contact_cnt = 0u;
        g_comp_mclg_off = 0x28000u;
        for (u32 i = 0u; i < 216u; i++) {
            memset(fin, 0, sizeof(fin));
            fin[0] = '<'; fin[1] = 132u; fin[2] = 0u; fin[3] = CMD_ADD_UPDATE_CONTACT;
            fin[4] = (u8)(i & 0xFFu); fin[5] = (u8)(i >> 8); fin[6] = 0x77u; fin[36] = 1u;
            fin[103] = 'L'; fin[104] = (u8)('A' + (i & 15u));
            mc_companion_handle_frame(t_node_c, fin, 135u, fout, sizeof(fout));
        }
        expect_cond("persist: legacy 216 contacts fit at 0x28000",
                    mc_companion_save_contacts(&k_con_fl, 0x2000u, 0x38000u) == 1u &&
                    g_comp_mclg_off == 0x28000u, "216_legacy");
        /* Add contacts #217..#220 -> triggers 0x28000->0x14000 upgrade AND wraps new snapshot
         * strictly into [0x14000..0x28000); fail ring tag */
        for (u32 i = 216u; i < 220u; i++) {
            memset(fin, 0, sizeof(fin));
            fin[0] = '<'; fin[1] = 132u; fin[2] = 0u; fin[3] = CMD_ADD_UPDATE_CONTACT;
            fin[4] = (u8)(i & 0xFFu); fin[5] = (u8)(i >> 8); fin[6] = 0x77u; fin[36] = 1u; fin[103] = 'U';
            mc_companion_handle_frame(t_node_c, fin, 135u, fout, sizeof(fout));
        }
        g_cfl_fail_wr_lo = 0x2000u + 0xA000u;
        g_cfl_fail_wr_hi = 0x2000u + 0xC000u;
        expect_cond("persist: 216->220 upgrade fails cleanly if ring-tag write fails",
                    mc_companion_save_contacts(&k_con_fl, 0x2000u, 0x38000u) == 0u &&
                    g_comp_mclg_off == 0x28000u, "220_fail_tag");
        g_cfl_fail_wr_lo = 0u;
        g_cfl_fail_wr_hi = 0u;
        /* Simulated reboot before retry -> legacy 216 still intact at 0x28000! */
        g_comp_contact_cnt = 0u;
        g_comp_mclg_off = 0u;
        expect_cond("persist: reboot after aborted 216->220 still loads legacy 216",
                    mc_companion_load_contacts(&k_con_fl, 0x2000u, 0x38000u, g_con_scratch) == 1u &&
                    g_comp_contact_cnt == 216u && g_comp_mclg_off == 0x28000u, "216_safe");
        /* Re-add #217 (exact 216->217 boundary) and commit cleanly */
        memset(fin, 0, sizeof(fin));
        fin[0] = '<'; fin[1] = 132u; fin[2] = 0u; fin[3] = CMD_ADD_UPDATE_CONTACT;
        fin[4] = 216u; fin[5] = 0u; fin[6] = 0x77u; fin[36] = 1u; fin[103] = 'U';
        mc_companion_handle_frame(t_node_c, fin, 135u, fout, sizeof(fout));
        expect_cond("persist: 216->217 upgrade succeeds when ring-tag writable",
                    mc_companion_save_contacts(&k_con_fl, 0x2000u, 0x38000u) == 1u &&
                    g_comp_mclg_off == 0x14000u, "217_ok");
        g_comp_contact_cnt = 0u;
        g_comp_mclg_off = 0u;
        expect_cond("persist: reload after 216->217 restores all 217",
                    mc_companion_load_contacts(&k_con_fl, 0x2000u, 0x38000u, g_con_scratch) == 1u &&
                    g_comp_contact_cnt == 217u, "217_reloaded");

        /* 3) Partial re-read fault at start(1), middle(100), end(217) must NOT truncate or allow save */
        const u32 fail_hits[3] = { 1u, 100u, 217u };
        for (u32 fi = 0u; fi < 3u; fi++) {
            g_comp_contact_cnt = 0u;
            g_cfl_fail_rd_len = 151u;
            g_cfl_fail_rd_hit = fail_hits[fi];
            g_cfl_rd_len_cnt  = 0u;
            u32 lrok = mc_companion_load_contacts(&k_con_fl, 0x2000u, 0x38000u, g_con_scratch);
            g_cfl_fail_rd_len = 0u;
            u32 svok = mc_companion_save_contacts(&k_con_fl, 0x2000u, 0x38000u);
            expect_cond("persist: partial-read fault blocks truncated load and save",
                        lrok == 0u && g_comp_contact_cnt == 0u && svok == 0u, "guarded");
        }
        /* Clean reload after transient read faults recovers all 217 intact */
        expect_cond("persist: clean reload after read faults recovers all 217",
                    mc_companion_load_contacts(&k_con_fl, 0x2000u, 0x38000u, g_con_scratch) == 1u &&
                    g_comp_contact_cnt == 217u, "217_recovered");

        /* 4) Issue #87 regression: repeated failed legacy->ring migration at 271 & 272 contacts
         *    must NEVER erase legacy [0x28000, 0x38000) before the ring tag is committed! */
        const u32 mig_targets[3] = { 271u, 272u, 350u };
        for (u32 ti = 0u; ti < 3u; ti++) {
            u32 target_n = mig_targets[ti];
            memset(g_con_flash, 0xFF, sizeof(g_con_flash));
            g_comp_contact_cnt = 0u;
            g_comp_mclg_off = 0x28000u;
            for (u32 i = 0u; i < 216u; i++) {
                memset(fin, 0, sizeof(fin));
                fin[0] = '<'; fin[1] = 132u; fin[2] = 0u; fin[3] = CMD_ADD_UPDATE_CONTACT;
                fin[4] = (u8)(i & 0xFFu); fin[5] = (u8)(i >> 8); fin[6] = 0x87u; fin[36] = 1u;
                fin[103] = 'O'; fin[104] = (u8)('A' + (i & 15u));
                mc_companion_handle_frame(t_node_c, fin, 135u, fout, sizeof(fout));
            }
            expect_cond("issue87: legacy 216 saved at 0x28000",
                        mc_companion_save_contacts(&k_con_fl, 0x2000u, 0x38000u) == 1u &&
                        g_comp_mclg_off == 0x28000u, "216_saved");

            /* Grow to 271/272 and fail ring-tag write on first migration attempt */
            for (u32 i = 216u; i < target_n; i++) {
                memset(fin, 0, sizeof(fin));
                fin[0] = '<'; fin[1] = 132u; fin[2] = 0u; fin[3] = CMD_ADD_UPDATE_CONTACT;
                fin[4] = (u8)(i & 0xFFu); fin[5] = (u8)(i >> 8); fin[6] = 0x87u; fin[36] = 1u;
                fin[103] = 'N'; fin[104] = (u8)('0' + (i & 7u));
                mc_companion_handle_frame(t_node_c, fin, 135u, fout, sizeof(fout));
            }
            g_cfl_fail_wr_lo = 0x2000u + 0xA000u;
            g_cfl_fail_wr_hi = 0x2000u + 0xC000u;
            expect_cond("issue87: 1st migration attempt fails on ring-tag",
                        mc_companion_save_contacts(&k_con_fl, 0x2000u, 0x38000u) == 0u &&
                        g_comp_mclg_off == 0x28000u, "mig1_fail");
            g_cfl_fail_wr_lo = 0u; g_cfl_fail_wr_hi = 0u;

            /* Reboot #1: still loads legacy 216 (s_ring_tag_pending cleared) */
            g_comp_contact_cnt = 0u;
            g_comp_mclg_off = 0u;
            expect_cond("issue87: reboot #1 restores legacy 216",
                        mc_companion_load_contacts(&k_con_fl, 0x2000u, 0x38000u, g_con_scratch) == 1u &&
                        g_comp_contact_cnt == 216u && g_comp_mclg_off == 0x28000u, "rb1_216");

            /* Re-add up to target_n (271/272) and interrupt 2nd migration mid-body before tag */
            for (u32 i = 216u; i < target_n; i++) {
                memset(fin, 0, sizeof(fin));
                fin[0] = '<'; fin[1] = 132u; fin[2] = 0u; fin[3] = CMD_ADD_UPDATE_CONTACT;
                fin[4] = (u8)(i & 0xFFu); fin[5] = (u8)(i >> 8); fin[6] = 0x87u; fin[36] = 1u;
                fin[103] = 'N'; fin[104] = (u8)('0' + (i & 7u));
                mc_companion_handle_frame(t_node_c, fin, 135u, fout, sizeof(fout));
            }
            g_cfl_fail_wr_lo = 0x2000u + 0x18000u;
            g_cfl_fail_wr_hi = 0x2000u + 0x19000u;
            expect_cond("issue87: 2nd migration interrupted mid-body returns 0",
                        mc_companion_save_contacts(&k_con_fl, 0x2000u, 0x38000u) == 0u &&
                        g_comp_mclg_off == 0x28000u, "mig2_fail");
            g_cfl_fail_wr_lo = 0u; g_cfl_fail_wr_hi = 0u;

            /* Reboot #2: legacy 216 MUST STILL be intact & loadable! */
            g_comp_contact_cnt = 0u;
            g_comp_mclg_off = 0u;
            expect_cond("issue87: reboot #2 after repeated failure still loads legacy 216",
                        mc_companion_load_contacts(&k_con_fl, 0x2000u, 0x38000u, g_con_scratch) == 1u &&
                        g_comp_contact_cnt == 216u && g_comp_mclg_off == 0x28000u, "rb2_216");

            /* 3rd attempt without fault: migrates cleanly and persists all target_n (271/272) */
            for (u32 i = 216u; i < target_n; i++) {
                memset(fin, 0, sizeof(fin));
                fin[0] = '<'; fin[1] = 132u; fin[2] = 0u; fin[3] = CMD_ADD_UPDATE_CONTACT;
                fin[4] = (u8)(i & 0xFFu); fin[5] = (u8)(i >> 8); fin[6] = 0x87u; fin[36] = 1u;
                fin[103] = 'N'; fin[104] = (u8)('0' + (i & 7u));
                mc_companion_handle_frame(t_node_c, fin, 135u, fout, sizeof(fout));
            }
            expect_cond("issue87: clean retry migrates to 0x14000",
                        mc_companion_save_contacts(&k_con_fl, 0x2000u, 0x38000u) == 1u &&
                        g_comp_mclg_off == 0x14000u, "mig3_ok");
            g_comp_contact_cnt = 0u;
            g_comp_mclg_off = 0u;
            expect_cond("issue87: reload after clean migration restores all target_n contacts",
                        mc_companion_load_contacts(&k_con_fl, 0x2000u, 0x38000u, g_con_scratch) == 1u &&
                        g_comp_contact_cnt == target_n && g_comp_mclg_off == 0x14000u, "mig3_loaded");
        }

        /* --- 17E (#01 tail): ring-tag read I/O error & unknown layout tag refuse overwrite --- */
        {
            extern u8 g_comp_contacts_load_err;
            /* Current flash has valid 350 contacts in "ring" layout at 0x2000 + 0x14000 */
            g_cfl_fail_rd_lo = 0x2000u + 0xA000u;
            g_cfl_fail_rd_hi = 0x2000u + 0xC000u;
            g_comp_contact_cnt = 123u;
            expect_cond("audit01: ring-tag I/O error fails load & locks save",
                        mc_companion_load_contacts(&k_con_fl, 0x2000u, 0x38000u, g_con_scratch) == 0u &&
                        g_comp_contacts_load_err == 1u &&
                        mc_companion_save_contacts(&k_con_fl, 0x2000u, 0x38000u) == 0u, "io_err_guard");
            g_cfl_fail_rd_lo = 0u; g_cfl_fail_rd_hi = 0u;

            /* Recovery read restores all 350 contacts cleanly */
            expect_cond("audit01: reload after transient tag read error recovers 350",
                        mc_companion_load_contacts(&k_con_fl, 0x2000u, 0x38000u, g_con_scratch) == 1u &&
                        g_comp_contacts_load_err == 0u && g_comp_contact_cnt == 350u, "io_recover");

            /* Unknown valid layout tag ("v999") must NOT be treated as empty or overwritten */
            static const u8 bad_tag[4] = { 'v', '9', '9', '9' };
            extern u32 mc_storage_save_pair_safe(const void *fl, u32 a, u32 b, const u8 *d, u32 l);
            expect_cond("audit01: write unknown layout tag",
                        mc_storage_save_pair_safe(&k_con_fl, 0x2000u + 0xA000u, 0x2000u + 0xB000u, bad_tag, 4u) == 1u, "bad_tag");
            expect_cond("audit01: unknown layout tag fails load & blocks save",
                        mc_companion_load_contacts(&k_con_fl, 0x2000u, 0x38000u, g_con_scratch) == 0u &&
                        g_comp_contacts_load_err == 1u &&
                        mc_companion_save_contacts(&k_con_fl, 0x2000u, 0x38000u) == 0u, "unk_tag_guard");
            g_comp_contacts_load_err = 0u;
        }

        /* --- 17F (#08): repeater factory erase checks all 16 sectors + read-back --- */
        {
            extern u32 mc_repeater_erase_storage(const void *fl, u32 data_base);
            u32 all16_ok = 1u;
            rptr_cmd("erase");
            for (u32 sec = 0u; sec < 16u; sec++) {
                memset(g_con_flash, 0x55, 0x10000u);
                wr_le16(t_node_r + NODE_OFF_FLAGS, 1u);
                g_cfl_fail_er_lo = sec * 0x1000u;
                g_cfl_fail_er_hi = (sec + 1u) * 0x1000u;
                u32 rc = mc_repeater_flush_dirty(t_node_r, 0, &k_con_fl, 0u, g_con_scratch, 1000u, 0, 0);
                g_cfl_fail_er_lo = 0u; g_cfl_fail_er_hi = 0u;
                if ((rc & 4u) != 0u || (rc & 2u) == 0u ||
                    (rd_le16(t_node_r + NODE_OFF_FLAGS) & NODE_FLAG_REBOOT) != 0u) {
                    all16_ok = 0u;
                    break;
                }
            }
            expect_cond("audit08: single-sector erase failure on each of 16 sectors blocks reset/reboot",
                        all16_ok == 1u, "16sec_fail");

            /* Silent no-op erase on sector 7 caught by 0xFF read-back verification */
            memset(g_con_flash, 0xAA, 0x10000u);
            g_cfl_noop_er_lo = 0x7000u; g_cfl_noop_er_hi = 0x8000u;
            expect_cond("audit08: silent no-op erase caught by read-back",
                        mc_repeater_erase_storage(&k_con_fl, 0u) == 0u, "noop_caught");
            g_cfl_noop_er_lo = 0u; g_cfl_noop_er_hi = 0u;

            /* Clean erase (without re-issuing 'erase', proving erase_req stayed pending!) succeeds & schedules reboot */
            wr_le16(t_node_r + NODE_OFF_FLAGS, 1u);
            u32 rc_ok = mc_repeater_flush_dirty(t_node_r, 0, &k_con_fl, 0u, g_con_scratch, 2000u, 0, 0);
            u32 rc_after = mc_repeater_flush_dirty(t_node_r, 0, &k_con_fl, 0u, g_con_scratch, 3000u, 0, 0);
            expect_cond("audit08: clean 16-sector erase succeeds, clears erase_req & schedules reboot",
                        (rc_ok & 5u) == 5u && rc_after == 0u &&
                        (rd_le16(t_node_r + NODE_OFF_FLAGS) & NODE_FLAG_REBOOT) != 0u, "clean_erase");
        }

#if defined(ARCH_ARM)
        /* --- 17G (#06): MCRS-LNT take_back distinguishes I/O read error from EOF --- */
        {
            extern u32 g_comp_mcrs_lent;
            extern u32 mc_companion_lnt_take_back(void *node, const void *fl, u8 *scratch_4k);
            extern i32 mc_storage_load_pair_safe(const void *fl, u32 a, u32 b, u8 *out, u32 cap);

            /* Map T096 addresses [0x00092000 .. 0x000D4000) into g_con_flash[0 .. 0x42000)
             * (T096 LNT=0x92000..0x9C000 (40K), COMP=0x9C000..0xD4000 (224K), total 264K = 0x42000 <= 0x46000) */
            static const u32 k_t096_off = 0x00092000u;
            u32 lnt_erases_before = 0u;
            (void)lnt_erases_before;
            memset(g_con_flash, 0xFF, sizeof(g_con_flash));

            /* Build MCRS-LNT stream at g_con_flash[0..]: magic + Identity(key=0, 96B) + Prefs(key=1) */
            memcpy(g_con_flash, "MCRS-LNT", 8u);
            wr_le32(g_con_flash + 8u, 1u);
            wr_le32(g_con_flash + 12u, 0u);
            u8 id96[96];
            for (u32 i = 0u; i < 96u; i++) id96[i] = (u8)(0x30u + i);
            static const u8 ptxt[] = "name=LntNode\n";
            u32 plen = sizeof(ptxt) - 1u;

            /* CRC32 helper (IEEE 802.3) */
            u32 crc_id = 0xFFFFFFFFu;
            for (u32 i = 0u; i < 96u; i++) {
                crc_id ^= id96[i];
                for (u32 b = 0u; b < 8u; b++) crc_id = (crc_id >> 1) ^ (0xEDB88320u & -(crc_id & 1u));
            }
            crc_id = ~crc_id;
            u32 crc_pf = 0xFFFFFFFFu;
            for (u32 i = 0u; i < plen; i++) {
                crc_pf ^= ptxt[i];
                for (u32 b = 0u; b < 8u; b++) crc_pf = (crc_pf >> 1) ^ (0xEDB88320u & -(crc_pf & 1u));
            }
            crc_pf = ~crc_pf;

            /* Record 1 @ +16: TAG_BLOB key=0 len=96 (rec_sz = (96+15)&~3 = 108 -> next @ +124) */
            memcpy(g_con_flash + 16u, "MCRR", 4u);
            g_con_flash[20u] = 1u; g_con_flash[21u] = 0u;
            wr_le16(g_con_flash + 22u, 96u);
            wr_le32(g_con_flash + 24u, crc_id);
            memcpy(g_con_flash + 28u, id96, 96u);

            /* Record 2 @ +124: TAG_BLOB key=1 (Prefs) */
            memcpy(g_con_flash + 124u, "MCRR", 4u);
            g_con_flash[128u] = 1u; g_con_flash[129u] = 1u;
            wr_le16(g_con_flash + 130u, (u16)plen);
            wr_le32(g_con_flash + 132u, crc_pf);
            memcpy(g_con_flash + 136u, ptxt, plen);

            /* Translate [0x92000..0xD4000) -> g_con_flash[0..0x42000) */
            u8 saved_bid = t_node_c[NODE_OFF_BOARD_ID];
            t_node_c[NODE_OFF_BOARD_ID] = BOARD_T096;
            g_cfl_addr_bias = k_t096_off;
            g_comp_mcrs_lent = 1u;

            /* 1) Inject read error on 2nd header (@ +124): must abort BEFORE erasing COMP or retiring MCRS-LNT! */
            g_cfl_fail_rd_lo = 124u;
            g_cfl_fail_rd_hi = 136u;
            expect_cond("audit06: read failure on 2nd LNT header aborts & preserves MCRS-LNT",
                        mc_companion_lnt_take_back(t_node_c, &k_con_fl, g_con_scratch) == 0u &&
                        g_comp_mcrs_lent == 1u &&
                        memcmp(g_con_flash, "MCRS-LNT", 8u) == 0, "lnt_abort_safe");
            g_cfl_fail_rd_lo = 0u; g_cfl_fail_rd_hi = 0u;

            /* 2) Clean retry restores BOTH Identity AND Prefs, verifies read-back, then retires MCRS-LNT */
            expect_cond("audit06: clean LNT take_back succeeds & retires MCRS-LNT",
                        mc_companion_lnt_take_back(t_node_c, &k_con_fl, g_con_scratch) == 1u &&
                        g_comp_mcrs_lent == 0u &&
                        memcmp(g_con_flash, "MCRS-LNT", 8u) != 0, "lnt_retry_ok");

            u8 check_id[128], check_pf[64];
            i32 rid = mc_storage_load_pair_safe(&k_con_fl, 0x0009C000u, 0x0009D000u, check_id, sizeof(check_id));
            i32 rpf = mc_storage_load_pair_safe(&k_con_fl, 0x0009E000u, 0x0009F000u, check_pf, sizeof(check_pf));
            expect_cond("audit06: restored Identity & Prefs intact after clean take_back",
                        rid == 96 && memcmp(check_id, id96, 96u) == 0 &&
                        rpf == (i32)plen && memcmp(check_pf, ptxt, plen) == 0, "lnt_both_intact");

            g_cfl_addr_bias = 0u;
            t_node_c[NODE_OFF_BOARD_ID] = saved_bid;
        }
#endif
    }

    sec_end();
}

/* ============================================================================
 * 18. Live Runtime Behavior (loop.detect, RegionMap, tempradio FSM, discover)
 * ============================================================================ */
static ALIGN4 u8 t_pkt[PKT_STRUCT_SIZE];

static void make_loop_pkt(u8 *pkt, u8 seq, u32 hash_size, u32 own_reps, const u8 *own_pub) {
    memset(pkt, 0, PKT_STRUCT_SIZE);
    pkt[PKT_OFF_HEADER]   = (u8)((MC_PT_GRP_TXT << 2) | MC_ROUTE_FLOOD);
    pkt[PKT_OFF_PATH_LEN] = (u8)(((hash_size - 1u) << 6) | own_reps);
    for (u32 k = 0u; k < own_reps; k++) {
        memcpy(pkt + PKT_OFF_PATH + k * hash_size, own_pub, hash_size);
    }
    wr_le16(pkt + PKT_OFF_PAYLOAD_LEN, 4u);
    pkt[PKT_OFF_PAYLOAD + 0] = 0xAAu;
    pkt[PKT_OFF_PAYLOAD + 1] = seq;
}

static void test_sec18_runtime(void) {
    sec_begin("18. Live Runtime Behavior");
    init_nodes();
    mc_cli_region_reset();
    const u8 *pub = t_node_r + NODE_OFF_PUB_KEY;

    /* 18A. loop.detect modes */
    rptr_cmd("set loop.detect off");
    make_loop_pkt(t_pkt, 1u, 1u, 4u, pub);
    expect_cond("rt: loop.detect off forwards 4x 1B", mc_mesh_route_rx(t_node_r, t_pkt) == ROUTE_FORWARD_FLOOD, "fwd");

    rptr_cmd("set loop.detect strict");
    make_loop_pkt(t_pkt, 2u, 1u, 1u, pub);
    expect_cond("rt: loop.detect strict drops 1x 1B", mc_mesh_route_rx(t_node_r, t_pkt) == ROUTE_DROP, "drop");

    rptr_cmd("set loop.detect moderate");
    make_loop_pkt(t_pkt, 3u, 1u, 1u, pub);
    expect_cond("rt: loop.detect moderate forwards 1x 1B", mc_mesh_route_rx(t_node_r, t_pkt) == ROUTE_FORWARD_FLOOD, "fwd");
    make_loop_pkt(t_pkt, 4u, 1u, 2u, pub);
    expect_cond("rt: loop.detect moderate drops 2x 1B", mc_mesh_route_rx(t_node_r, t_pkt) == ROUTE_DROP, "drop");
    make_loop_pkt(t_pkt, 5u, 2u, 1u, pub);
    expect_cond("rt: loop.detect moderate drops 1x 2B", mc_mesh_route_rx(t_node_r, t_pkt) == ROUTE_DROP, "drop");

    rptr_cmd("set loop.detect minimal");
    make_loop_pkt(t_pkt, 6u, 1u, 3u, pub);
    expect_cond("rt: loop.detect minimal forwards 3x 1B", mc_mesh_route_rx(t_node_r, t_pkt) == ROUTE_FORWARD_FLOOD, "fwd");
    make_loop_pkt(t_pkt, 7u, 1u, 4u, pub);
    expect_cond("rt: loop.detect minimal drops 4x 1B", mc_mesh_route_rx(t_node_r, t_pkt) == ROUTE_DROP, "drop");
    make_loop_pkt(t_pkt, 8u, 2u, 1u, pub);
    expect_cond("rt: loop.detect minimal forwards 1x 2B", mc_mesh_route_rx(t_node_r, t_pkt) == ROUTE_FORWARD_FLOOD, "fwd");
    make_loop_pkt(t_pkt, 9u, 2u, 2u, pub);
    expect_cond("rt: loop.detect minimal drops 2x 2B", mc_mesh_route_rx(t_node_r, t_pkt) == ROUTE_DROP, "drop");
    make_loop_pkt(t_pkt, 10u, 3u, 1u, pub);
    expect_cond("rt: loop.detect minimal drops 1x 3B", mc_mesh_route_rx(t_node_r, t_pkt) == ROUTE_DROP, "drop");
    rptr_cmd("set loop.detect off");

    /* 18B. RegionMap flood filtering in mc_mesh_route_rx */
    rptr_cmd("region denyf *");
    make_loop_pkt(t_pkt, 20u, 1u, 0u, pub);
    expect_cond("rt: region denyf * blocks unscoped flood", mc_mesh_route_rx(t_node_r, t_pkt) == ROUTE_LOCAL, "local");

    rptr_cmd("region allowf *");
    make_loop_pkt(t_pkt, 21u, 1u, 0u, pub);
    expect_cond("rt: region allowf * forwards unscoped flood", mc_mesh_route_rx(t_node_r, t_pkt) == ROUTE_FORWARD_FLOOD, "fwd");

    rptr_cmd("region put #eu");
    rptr_cmd("region put #ru");
    rptr_cmd("region denyf #ru");

    u8 key_eu[16], key_ru[16];
    mc_region_transport_key((const u8 *)"#eu", 3u, key_eu);
    mc_region_transport_key((const u8 *)"#ru", 3u, key_ru);

    /* Allowed #eu scoped flood -> FORWARD */
    memset(t_pkt, 0, PKT_STRUCT_SIZE);
    t_pkt[PKT_OFF_HEADER] = (u8)((MC_PT_GRP_TXT << 2) | MC_ROUTE_TRANSPORT_FLOOD);
    wr_le16(t_pkt + PKT_OFF_PAYLOAD_LEN, 4u);
    t_pkt[PKT_OFF_PAYLOAD] = 0x31u;
    wr_le16(t_pkt + PKT_OFF_TC0, mc_region_pkt_code(key_eu, t_pkt));
    expect_cond("rt: region #eu allowed -> fwd", mc_mesh_route_rx(t_node_r, t_pkt) == ROUTE_FORWARD_FLOOD, "fwd");

    /* Denied #ru scoped flood -> LOCAL */
    memset(t_pkt, 0, PKT_STRUCT_SIZE);
    t_pkt[PKT_OFF_HEADER] = (u8)((MC_PT_GRP_TXT << 2) | MC_ROUTE_TRANSPORT_FLOOD);
    wr_le16(t_pkt + PKT_OFF_PAYLOAD_LEN, 4u);
    t_pkt[PKT_OFF_PAYLOAD] = 0x32u;
    wr_le16(t_pkt + PKT_OFF_TC0, mc_region_pkt_code(key_ru, t_pkt));
    expect_cond("rt: region #ru denied -> local", mc_mesh_route_rx(t_node_r, t_pkt) == ROUTE_LOCAL, "local");

    /* Unknown region transport code -> LOCAL */
    memset(t_pkt, 0, PKT_STRUCT_SIZE);
    t_pkt[PKT_OFF_HEADER] = (u8)((MC_PT_GRP_TXT << 2) | MC_ROUTE_TRANSPORT_FLOOD);
    wr_le16(t_pkt + PKT_OFF_PAYLOAD_LEN, 4u);
    t_pkt[PKT_OFF_PAYLOAD] = 0x33u;
    wr_le16(t_pkt + PKT_OFF_TC0, 0x55AAu);
    expect_cond("rt: region unknown tc0 -> local", mc_mesh_route_rx(t_node_r, t_pkt) == ROUTE_LOCAL, "local");

    mc_cli_region_reset();

    /* 18C. tempradio FSM apply & auto-revert */
    wr_le32(t_node_r + NODE_OFF_RADIO + RCFG_OFF_FREQ_HZ, 869618000u);
    wr_le32(t_node_r + NODE_OFF_RADIO + RCFG_OFF_BW_HZ, 62500u);
    t_node_r[NODE_OFF_RADIO + RCFG_OFF_SF] = 8u;
    t_node_r[NODE_OFF_RADIO + RCFG_OFF_CR] = 8u;
    rptr_cmd("tempradio 915.0,125,9,5,2");

    expect_cond("rt: tempradio arm at t=1000", mc_cli_tempradio_tick(t_node_r, 1000u) == 0u, "arm");
    expect_cond("rt: tempradio wait at t=2500", mc_cli_tempradio_tick(t_node_r, 2500u) == 0u, "wait");
    expect_cond("rt: tempradio apply at t=3000", mc_cli_tempradio_tick(t_node_r, 3000u) == 1u, "apply");
    expect_cond("rt: tempradio freq=915MHz", rd_le32(t_node_r + NODE_OFF_RADIO + RCFG_OFF_FREQ_HZ) == 915000000u, "915MHz");
    expect_cond("rt: tempradio bw=125kHz",   rd_le32(t_node_r + NODE_OFF_RADIO + RCFG_OFF_BW_HZ) == 125000u, "125kHz");
    expect_cond("rt: tempradio sf=9 cr=5",   t_node_r[NODE_OFF_RADIO + RCFG_OFF_SF] == 9u && t_node_r[NODE_OFF_RADIO + RCFG_OFF_CR] == 5u, "sf9cr5");
    expect_cond("rt: tempradio hold at +60s", mc_cli_tempradio_tick(t_node_r, 63000u) == 0u, "hold");
    expect_cond("rt: tempradio revert at +120s", mc_cli_tempradio_tick(t_node_r, 123000u) == 2u, "revert");
    expect_cond("rt: tempradio freq restored", rd_le32(t_node_r + NODE_OFF_RADIO + RCFG_OFF_FREQ_HZ) == 869618000u, "869.618MHz");
    expect_cond("rt: tempradio sf=8 cr=8 restored", t_node_r[NODE_OFF_RADIO + RCFG_OFF_SF] == 8u && t_node_r[NODE_OFF_RADIO + RCFG_OFF_CR] == 8u, "sf8cr8");

    /* 18D. discover.neighbors control packet builder */
    expect_cond("rt: build discover pkt", mc_cli_build_discover_pkt(t_node_r, 0xCAFEBABEu, t_pkt) == 1u, "ok");
    expect_cond("rt: discover header CONTROL|DIRECT", t_pkt[PKT_OFF_HEADER] == (u8)((MC_PT_CONTROL << 2) | MC_ROUTE_DIRECT), "hdr");
    expect_cond("rt: discover zero-hop", t_pkt[PKT_OFF_PATH_LEN] == 0u, "0hop");
    expect_cond("rt: discover payload_len=10", rd_le16(t_pkt + PKT_OFF_PAYLOAD_LEN) == 10u, "len10");
    expect_cond("rt: discover opcode=0x80 filter=0x04", t_pkt[PKT_OFF_PAYLOAD + 0] == 0x80u && t_pkt[PKT_OFF_PAYLOAD + 1] == 0x04u, "op");
    expect_cond("rt: discover tag=0xCAFEBABE", rd_le32(t_pkt + PKT_OFF_PAYLOAD + 2) == 0xCAFEBABEu, "tag");

    sec_end();
}

/* ============================================================================
 * 19. Repeater Issues Regression Suite (#2, #4-#13)
 * ============================================================================ */
typedef struct {
    u32  (*duty_allow)(void *duty_st, u32 now_ms, u32 airtime_ms, u32 factor);
    u32  (*radio_cad)(void);
    u32  (*radio_tx)(const u8 *buf, u32 len);
    void (*radio_set_rx)(void);
    void (*led_set)(u32 on);
    void (*log_write)(const u8 *buf, u32 len);
} TestTxOps;

typedef struct {
    u32 next_retry_ms;
    u8  fail_streak;
    u8  _pad[3];
} TestPersistRetry;

static ALIGN4 u8 t_txq[2560];
static ALIGN4 u8 t_duty[24];
static ALIGN4 u8 t_node_aux[NODE_STRUCT_SIZE];
static u32 g_t19_cad_calls;
static u32 g_t19_cad_busy_left;
static u32 g_t19_rx_busy_calls;
static u32 g_t19_rx_busy_left;
static u32 g_t19_tx_calls;
static u32 g_t19_tx_rc;
static u32 g_t19_last_af;
static u32 g_t19_duty_calls;
static u8  g_t19_log_buf[512];
static u32 g_t19_log_len;

static u32 t19_duty_cb(void *d, u32 now_ms, u32 air, u32 factor) {
    g_t19_duty_calls++;
    g_t19_last_af = factor;
    return mc_dutycycle_allow_x1000(d, now_ms, air, factor);
}
static u32 t19_cad_cb(void) {
    g_t19_cad_calls++;
    if (g_t19_cad_busy_left > 0u) {
        g_t19_cad_busy_left--;
        return 1u;
    }
    return 0u;
}
static u32 t19_rx_busy_cb(u32 now_ms) {
    (void)now_ms;
    g_t19_rx_busy_calls++;
    if (g_t19_rx_busy_left > 0u) {
        g_t19_rx_busy_left--;
        return 1u;
    }
    return 0u;
}
static u32 t19_tx_cb(const u8 *buf, u32 len) {
    (void)buf; (void)len;
    g_t19_tx_calls++;
    return g_t19_tx_rc;
}
static void t19_log_cb(const u8 *buf, u32 len) {
    for (u32 i = 0u; i < len && g_t19_log_len + 1u < sizeof(g_t19_log_buf); i++) {
        g_t19_log_buf[g_t19_log_len++] = buf[i];
    }
    g_t19_log_buf[g_t19_log_len] = 0u;
}

static void test_sec19_issues_regression(void) {
    sec_begin("19. Repeater Issues Regression (#2, #4-#13)");
    static ALIGN4 u8 pkt[PKT_STRUCT_SIZE];
    static ALIGN4 u8 rep[PKT_STRUCT_SIZE];
    static ALIGN4 u8 ack[PKT_STRUCT_SIZE];

    init_nodes();
    mc_cli_prefs_reset();
    mc_cli_region_reset();
    mc_stats_reset(t_node_r);
    t_node_r[NODE_OFF_ROLE] = MC_ADV_TYPE_REPEATER;
    wr_le16(t_node_r + NODE_OFF_FLAGS, 1u);
    wr_le32(t_node_r + NODE_OFF_RTC_SEC, 1760000100u);
    wr_le32(t_node_r + NODE_OFF_NEIGHBOR_COUNT, 0u);
    memset(t_node_r + NODE_OFF_SEEN, 0, SEEN_STRUCT_SIZE);

    /* --- Issue #2: Direct neighbors (0-hop repeaters only, oldest eviction, discover resp) --- */
    /* A -> B -> C: relayed Repeater advert (1 hop) MUST NOT enter C's direct neighbors */
    memset(t_node_aux, 0, sizeof(t_node_aux));
    u8 seed_a[32]; memset(seed_a, 0xA1, 32u);
    mc_ed25519_from_seed(seed_a, t_node_aux + NODE_OFF_PRV_KEY, t_node_aux + NODE_OFF_PUB_KEY);
    t_node_aux[NODE_OFF_ROLE] = MC_ADV_TYPE_REPEATER;
    wr_le32(t_node_aux + NODE_OFF_RTC_SEC, 1760000100u);
    memcpy(t_node_aux + NODE_OFF_NAME, "NodeA", 6u);
    mc_advert_build_packet(t_node_aux, pkt);
    pkt[PKT_OFF_PATH_LEN] = 1u; /* relayed via B (1 hop) */
    pkt[PKT_OFF_PATH + 0] = 0xBBu;
    pkt[PKT_OFF_SNR] = 20;
    mc_mesh_route_rx(t_node_r, pkt);
    expect_cond("#2: multi-hop advert excluded from neighbors",
                rd_le32(t_node_r + NODE_OFF_NEIGHBOR_COUNT) == 0u, "cnt==0");

    /* 0-hop CHAT advert MUST NOT enter repeater's direct neighbors */
    t_node_aux[NODE_OFF_ROLE] = MC_ADV_TYPE_CHAT;
    wr_le32(t_node_aux + NODE_OFF_RTC_SEC, 1760000101u);
    mc_advert_build_packet(t_node_aux, pkt);
    pkt[PKT_OFF_PATH_LEN] = 0u;
    mc_mesh_route_rx(t_node_r, pkt);
    expect_cond("#2: 0-hop chat advert excluded from neighbors",
                rd_le32(t_node_r + NODE_OFF_NEIGHBOR_COUNT) == 0u, "cnt==0");

    /* 0-hop REPEATER advert from B MUST enter C's direct neighbors + cache its UTF-8 name */
    u8 seed_b[32]; memset(seed_b, 0xB2, 32u);
    mc_ed25519_from_seed(seed_b, t_node_aux + NODE_OFF_PRV_KEY, t_node_aux + NODE_OFF_PUB_KEY);
    t_node_aux[NODE_OFF_ROLE] = MC_ADV_TYPE_REPEATER;
    wr_le32(t_node_aux + NODE_OFF_RTC_SEC, 1760000102u);
    memcpy(t_node_aux + NODE_OFF_NAME, "\xD0\x9C\xD0\xB0\xD1\x8F\xD0\xBA-\xD0\xAE\xD0\xB3", 14u); /* Маяк-Юг */
    mc_advert_build_packet(t_node_aux, pkt);
    pkt[PKT_OFF_PATH_LEN] = 0u;
    pkt[PKT_OFF_SNR] = 16;
    mc_mesh_route_rx(t_node_r, pkt);
    extern const char *mc_mesh_get_neighbor_name(const u8 *pub32);
    const char *cached_nm = mc_mesh_get_neighbor_name(t_node_aux + NODE_OFF_PUB_KEY);
    expect_cond("#2: 0-hop repeater advert added with cached UTF-8 name",
                rd_le32(t_node_r + NODE_OFF_NEIGHBOR_COUNT) == 1u &&
                memcmp(t_node_r + NODE_OFF_NEIGHBORS, t_node_aux + NODE_OFF_PUB_KEY, 32u) == 0 &&
                cached_nm != 0 && memcmp(cached_nm, "\xD0\x9C\xD0\xB0\xD1\x8F\xD0\xBA-\xD0\xAE\xD0\xB3", 14u) == 0,
                "B added + name");

    /* Issue #67: 50-neighbor table — 50th fills free slot 49, 51st evicts oldest (slot 5) */
    wr_le32(t_node_r + NODE_OFF_NEIGHBOR_COUNT, NEIGHBOR_MAX - 1u);
    for (u32 i = 0u; i < NEIGHBOR_MAX - 1u; i++) {
        u8 *nb = t_node_r + NODE_OFF_NEIGHBORS + i * NEIGHBOR_STRIDE;
        memset(nb, 0, NEIGHBOR_STRIDE);
        nb[0] = (u8)(0x10u + i);
        nb[1] = 0x77u;
        wr_le32(nb + 32u, (i == 5u) ? 1005u : (2000u - i));
    }
    wr_le32(t_node_r + NODE_OFF_RTC_SEC, 2400u);
    u8 seed_50th_nb[32]; memset(seed_50th_nb, 0xC3, 32u);
    mc_ed25519_from_seed(seed_50th_nb, t_node_aux + NODE_OFF_PRV_KEY, t_node_aux + NODE_OFF_PUB_KEY);
    t_node_aux[NODE_OFF_ROLE] = MC_ADV_TYPE_REPEATER;
    wr_le32(t_node_aux + NODE_OFF_RTC_SEC, 2400u);
    mc_advert_build_packet(t_node_aux, pkt);
    pkt[PKT_OFF_PATH_LEN] = 0u;
    mc_mesh_route_rx(t_node_r, pkt);
    expect_cond("#67: 50th neighbor uses free slot 49 without evicting oldest",
                rd_le32(t_node_r + NODE_OFF_NEIGHBOR_COUNT) == 50u &&
                t_node_r[NODE_OFF_NEIGHBORS + 5u * NEIGHBOR_STRIDE] == (u8)(0x10u + 5u) &&
                memcmp(t_node_r + NODE_OFF_NEIGHBORS + (NEIGHBOR_MAX - 1u) * NEIGHBOR_STRIDE,
                       t_node_aux + NODE_OFF_PUB_KEY, 32u) == 0,
                "50th added");

    /* 51st neighbor evicts oldest (slot 5, ts=1005), keeping slot 0 and slot 49 */
    wr_le32(t_node_r + NODE_OFF_RTC_SEC, 2500u);
    u8 seed_new_nb[32]; memset(seed_new_nb, 0xD4, 32u);
    mc_ed25519_from_seed(seed_new_nb, t_node_aux + NODE_OFF_PRV_KEY, t_node_aux + NODE_OFF_PUB_KEY);
    t_node_aux[NODE_OFF_ROLE] = MC_ADV_TYPE_REPEATER;
    wr_le32(t_node_aux + NODE_OFF_RTC_SEC, 2500u);
    mc_advert_build_packet(t_node_aux, pkt);
    pkt[PKT_OFF_PATH_LEN] = 0u;
    mc_mesh_route_rx(t_node_r, pkt);
    expect_cond("#2/#67: 51st overflow evicts oldest (slot 5), keeps slot 0 & 49",
                rd_le32(t_node_r + NODE_OFF_NEIGHBOR_COUNT) == 50u &&
                t_node_r[NODE_OFF_NEIGHBORS + 0 * NEIGHBOR_STRIDE] == 0x10u &&
                rd_le32(t_node_r + NODE_OFF_NEIGHBORS + (NEIGHBOR_MAX - 1u) * NEIGHBOR_STRIDE + 32u) == 2400u &&
                memcmp(t_node_r + NODE_OFF_NEIGHBORS + 5 * NEIGHBOR_STRIDE,
                       t_node_aux + NODE_OFF_PUB_KEY, 32u) == 0,
                "oldest evicted");

    /* discover.neighbors response updates neighbor table (and rejects mismatched tag) */
    wr_le32(t_node_r + NODE_OFF_NEIGHBOR_COUNT, 0u);
    mc_cli_build_discover_pkt(t_node_r, 0x22334455u, pkt);
    u8 pub_e[32]; memset(pub_e, 0xE5, 32u);
    memset(pkt, 0, sizeof(pkt));
    pkt[PKT_OFF_HEADER]   = (u8)((MC_PT_CONTROL << 2) | MC_ROUTE_DIRECT);
    pkt[PKT_OFF_PATH_LEN] = 0u;
    pkt[PKT_OFF_SNR]      = 24;
    wr_le16(pkt + PKT_OFF_PAYLOAD_LEN, 38u);
    pkt[PKT_OFF_PAYLOAD + 0] = (u8)(CTL_TYPE_NODE_DISCOVER_RESP | MC_ADV_TYPE_REPEATER);
    pkt[PKT_OFF_PAYLOAD + 1] = 20u;
    wr_le32(pkt + PKT_OFF_PAYLOAD + 2, 0x99999999u); /* wrong tag */
    memcpy(pkt + PKT_OFF_PAYLOAD + 6, pub_e, 32u);
    mc_repeater_rx_admin_pkt(t_node_r, pkt, rep, ack);
    expect_cond("#2: discover resp wrong tag ignored",
                rd_le32(t_node_r + NODE_OFF_NEIGHBOR_COUNT) == 0u, "wrong tag ignored");
    wr_le32(pkt + PKT_OFF_PAYLOAD + 2, 0x22334455u); /* matching tag */
    mc_repeater_rx_admin_pkt(t_node_r, pkt, rep, ack);
    expect_cond("#2: discover resp updates neighbors",
                rd_le32(t_node_r + NODE_OFF_NEIGHBOR_COUNT) == 1u &&
                memcmp(t_node_r + NODE_OFF_NEIGHBORS, pub_e, 32u) == 0,
                "E added");

    /* --- Issue #4: dutycycle & af respected by mc_rptr_get_af_x1000() & TX queue --- */
    rptr_cmd("set dutycycle 10");
    expect_cond("#4: dutycycle 10 -> af=9", mc_rptr_get_af_x1000() == 9000u, "af=9");
    rptr_cmd("set dutycycle 50");
    expect_cond("#4: dutycycle 50 -> af=1", mc_rptr_get_af_x1000() == 1000u, "af=1");
    rptr_cmd("set af 0");
    expect_cond("#4: af 0 -> af=0", mc_rptr_get_af_x1000() == 0u, "af=0");
    rptr_cmd("set af 4");
    expect_cond("#4: af 4 -> af=4", mc_rptr_get_af_x1000() == 4000u, "af=4");

    rptr_cmd("set dutycycle 1");
    expect_cond("1% uses full factor range", mc_rptr_get_af_x1000() == 99000u, "1pct");
    rptr_cmd("set dutycycle 80");
    expect_cond("80% does not round to unlimited", mc_rptr_get_af_x1000() == 250u, "80pct");
    rptr_cmd("set dutycycle 70");
    expect_cond("non-exact percentage rounds conservatively", mc_rptr_get_af_x1000() == 429u, "70pct");
    rptr_cmd("set af 0.5001");
    expect_cond("extra AF precision never raises duty", mc_rptr_get_af_x1000() == 501u, "af_ceil");
    rptr_cmd("set af 9.0001");
    expect_cond("out-of-range AF preserves previous setting", mc_rptr_get_af_x1000() == 501u, "af_range");

    /* --- Issue #6: flood.advert.interval honored, 0 disables scheduled flood --- */
    expect_cond("#6: flood interval 0 never fires",
                mc_rptr_flood_advert_due(21600000u, 0u, 0u) == 0u &&
                mc_rptr_flood_advert_due(86400000u, 0u, 0u) == 0u, "0=off");
    expect_cond("#6: flood interval 3h fires at 10800000ms",
                mc_rptr_flood_advert_due(10799999u, 0u, 3u) == 0u &&
                mc_rptr_flood_advert_due(10800000u, 0u, 3u) == 1u, "3h");
    expect_cond("#6: flood interval 12h does not fire at 6h, fires at 12h",
                mc_rptr_flood_advert_due(21600000u, 0u, 12u) == 0u &&
                mc_rptr_flood_advert_due(43200000u, 0u, 12u) == 1u, "12h");

    /* --- Issues #5 & #9: radio.rxgain updates radio.flags, RADIO_DIRTY, SX1262 reg --- */
    wr_le16(t_node_r + NODE_OFF_FLAGS, 1u);
    rptr_cmd("set radio.rxgain off");
    expect_cond("#9: radio.rxgain off clears flag & sets RADIO_DIRTY",
                (t_node_r[NODE_OFF_RADIO + RCFG_OFF_FLAGS] & 1u) == 0u &&
                (rd_le16(t_node_r + NODE_OFF_FLAGS) & NODE_FLAG_RADIO_DIRTY) != 0u, "off");
#if !defined(ARCH_RV32)
    mock_hal_reset_state();
    sx1262_init(t_node_r + NODE_OFF_RADIO);
    expect_cond("#9: SX1262 RX_GAIN reg = 0x94 when off", mock_reg_rxgain == 0x94u, "0x94");
#endif
    wr_le16(t_node_r + NODE_OFF_FLAGS, 1u);
    rptr_cmd("set radio.rxgain on");
    expect_cond("#9: radio.rxgain on sets flag & sets RADIO_DIRTY",
                (t_node_r[NODE_OFF_RADIO + RCFG_OFF_FLAGS] & 1u) == 1u &&
                (rd_le16(t_node_r + NODE_OFF_FLAGS) & NODE_FLAG_RADIO_DIRTY) != 0u, "on");
#if !defined(ARCH_RV32)
    mock_hal_reset_state();
    sx1262_init(t_node_r + NODE_OFF_RADIO);
    expect_cond("#9: SX1262 RX_GAIN reg = 0x96 when on", mock_reg_rxgain == 0x96u, "0x96");
    mock_cmd_count = 0u;
    sx1262_set_rx();
    {
        u32 saw_set_rx = 0u;
        for (u32 i = 0u; i < mock_cmd_count; i++) {
            if (mock_cmd_log[i] == SX1262_CMD_SET_RX) saw_set_rx = 1u;
        }
        expect_cond("#5: sx1262_set_rx restarts RX (AGC reset)", saw_set_rx == 1u, "SET_RX");
    }
#endif

    /* --- Issues #7, #8, #10, #12: txdelay/direct.txdelay, CAD toggle, CAD retry, fwd_count, log --- */
    /* Simulate main-loop radio reinit after #9 set radio.rxgain */
    wr_le16(t_node_r + NODE_OFF_FLAGS, rd_le16(t_node_r + NODE_OFF_FLAGS) & (u16)~NODE_FLAG_RADIO_DIRTY);
    TestTxOps ops = { t19_duty_cb, t19_cad_cb, t19_tx_cb, 0, 0, t19_log_cb };
    mc_txq_init(t_txq);
    memset(t_duty, 0, sizeof(t_duty));
    mc_stats_reset(t_node_r);
    memset(t_node_r + NODE_OFF_SEEN, 0, SEEN_STRUCT_SIZE);

    memset(pkt, 0, sizeof(pkt));
    pkt[PKT_OFF_HEADER] = (u8)((MC_PT_TXT_MSG << 2) | MC_ROUTE_FLOOD);
    pkt[PKT_OFF_PATH_LEN] = 0u;
    wr_le16(pkt + PKT_OFF_PAYLOAD_LEN, 12u);
    pkt[PKT_OFF_PAYLOAD + 0] = 0x42u;

    /* #7: separate flood & direct delays */
    rptr_cmd("set txdelay 0");
    rptr_cmd("set direct.txdelay 0");
    expect_cond("#7: flood delay == 0 when txdelay=0",
                mc_txq_calc_delay_ms(t_node_r, pkt, ROUTE_FORWARD_FLOOD, 20u) == 0u, "0ms");
    expect_cond("#7: direct delay == 0 when direct.txdelay=0",
                mc_txq_calc_delay_ms(t_node_r, pkt, ROUTE_FORWARD_DIRECT, 20u) == 0u, "0ms");
    rptr_cmd("set txdelay 1.0");
    rptr_cmd("set direct.txdelay 0.5");
    u32 d_flood = mc_txq_calc_delay_ms(t_node_r, pkt, ROUTE_FORWARD_FLOOD, 20u);
    u32 d_direct = mc_txq_calc_delay_ms(t_node_r, pkt, ROUTE_FORWARD_DIRECT, 20u);
    expect_cond("#7: non-zero flood & direct delays", d_flood > 0u && d_direct > 0u, "delays>0");
    {
        u32 air20 = mc_radio_airtime_ms(t_node_r + NODE_OFF_RADIO, 20u);
        u32 max_f = air20 * 5u;
        if (max_f > 4000u) max_f = 4000u;
        u32 d_min = 0xFFFFFFFFu, d_max = 0u, in_range = 1u;
        for (u32 k = 0u; k < 16u; k++) {
            u32 dk = mc_txq_calc_delay_ms(t_node_r, pkt, ROUTE_FORWARD_FLOOD, 20u);
            if (dk < 1u || dk > max_f) in_range = 0u;
            if (dk < d_min) d_min = dk;
            if (dk > d_max) d_max = dk;
        }
        expect_cond("#7: flood delay randomized across [1, 5*air*txdelay]",
                    in_range == 1u && d_max > d_min, "flood_rand_spread");
    }

    /* #8: CAD off skips radio_cad() */
    rptr_cmd("set cad off");
    rptr_cmd("set af 0.5");
    rptr_cmd("log stop");
    g_t19_cad_calls = 0u; g_t19_cad_busy_left = 5u; g_t19_tx_calls = 0u; g_t19_tx_rc = 0u;
    g_t19_duty_calls = 0u; g_t19_last_af = 99u; g_t19_log_len = 0u;
    mc_txq_enqueue(t_txq, t_node_r, pkt, 0, 1000u, d_direct, 0x06u, t19_log_cb);
    expect_cond("#7: not sent before txdelay expires",
                mc_txq_poll(t_txq, t_node_r, 1000u, t_duty, &ops) == 0u && g_t19_tx_calls == 0u, "held");
    expect_cond("#8+#4: CAD off skips CAD, active af=0.5 passed, TX succeeds",
                mc_txq_poll(t_txq, t_node_r, 1000u + d_direct, t_duty, &ops) == 1u &&
                g_t19_cad_calls == 0u && g_t19_tx_calls == 1u && g_t19_last_af == 500u, "cad_off");
    expect_cond("#12: log stop emits nothing", g_t19_log_len == 0u, "quiet");

    /* #10 + #12: CAD busy twice -> deferred -> 3rd poll free -> TX_DONE increments fwd_count */
    rptr_cmd("set cad on");
    rptr_cmd("log start");
    wr_le32(t_node_r + NODE_OFF_TX_COUNT, 0u);
    wr_le32(t_node_r + NODE_OFF_FWD_COUNT, 0u);
    pkt[PKT_OFF_PAYLOAD + 0] = 0x77u;
    u8 h_fwd[8];
    mc_packet_hash(pkt, h_fwd);
    u32 ract = mc_mesh_route_rx(t_node_r, pkt);
    expect_cond("#10: route_rx does not prematurely increment fwd_count",
                ract == ROUTE_FORWARD_FLOOD && rd_le32(t_node_r + NODE_OFF_FWD_COUNT) == 0u, "fwd==0");
    g_t19_cad_calls = 0u; g_t19_cad_busy_left = 2u; g_t19_tx_calls = 0u; g_t19_tx_rc = 0u; g_t19_log_len = 0u;
    mc_rptr_log_rx(t19_log_cb, pkt, 20u, -75);
    mc_txq_enqueue(t_txq, t_node_r, pkt, h_fwd, 2000u, 0u, 0x07u, t19_log_cb);
    expect_cond("#10: CAD busy #1 defers", mc_txq_poll(t_txq, t_node_r, 2000u, t_duty, &ops) == 0u && g_rptr_txq_len == 1u, "defer1");
    expect_cond("#10: CAD busy #2 defers", mc_txq_poll(t_txq, t_node_r, 2400u, t_duty, &ops) == 0u && g_rptr_txq_len == 1u, "defer2");
    expect_cond("#10: CAD free #3 transmits & increments fwd_count",
                mc_txq_poll(t_txq, t_node_r, 2800u, t_duty, &ops) == 1u &&
                g_t19_cad_calls == 3u && g_t19_tx_calls == 1u &&
                rd_le32(t_node_r + NODE_OFF_FWD_COUNT) == 1u && g_rptr_txq_len == 0u, "tx_done");
    expect_cond("#12: log start emits RX, TX SKIP and TX OK",
                t_strfind((const char *)g_t19_log_buf, g_t19_log_len, "[LOG] RX") >= 0 &&
                t_strfind((const char *)g_t19_log_buf, g_t19_log_len, "[LOG] TX SKIP cad_busy") >= 0 &&
                t_strfind((const char *)g_t19_log_buf, g_t19_log_len, "[LOG] TX OK") >= 0, "logs");

    /* #10: Permanent CAD busy past 4 s deadline -> forces TX (matching meshcore-dev/rs) */
    memset(pkt, 0, sizeof(pkt));
    pkt[PKT_OFF_HEADER] = (u8)((MC_PT_TXT_MSG << 2) | MC_ROUTE_FLOOD);
    pkt[PKT_OFF_PATH_LEN] = 0u;
    wr_le16(pkt + PKT_OFF_PAYLOAD_LEN, 12u);
    pkt[PKT_OFF_PAYLOAD + 0] = 0x88u;
    mc_packet_hash(pkt, h_fwd);
    expect_cond("#10: second flood routed", mc_mesh_route_rx(t_node_r, pkt) == ROUTE_FORWARD_FLOOD, "fwd");
    g_t19_cad_busy_left = 100u; g_t19_tx_calls = 0u; g_t19_log_len = 0u;
    mc_txq_enqueue(t_txq, t_node_r, pkt, h_fwd, 5000u, 0u, 0x07u, t19_log_cb);
    for (u32 t = 5000u; t < 9000u && g_rptr_txq_len > 0u; t += 400u) {
        mc_txq_poll(t_txq, t_node_r, t, t_duty, &ops);
    }
    expect_cond("#10: held during 4 s CAD busy window", g_rptr_txq_len == 1u && g_t19_tx_calls == 0u, "held_4s");
    expect_cond("#10: CAD timeout forces primary TX at 4 s & increments fwd_count",
                mc_txq_poll(t_txq, t_node_r, 9000u, t_duty, &ops) == 1u &&
                g_rptr_txq_len == 0u && g_t19_tx_calls == 1u &&
                rd_le32(t_node_r + NODE_OFF_FWD_COUNT) == 2u, "cad_force_tx");
    rptr_cmd("log stop");

    /* --- Issue #11: seen.size 160 vs 300 controls actual dedup retention --- */
    memset(t_node_r + NODE_OFF_SEEN, 0, SEEN_STRUCT_SIZE);
    rptr_cmd("set seen.size 160");
    memset(pkt, 0, sizeof(pkt));
    pkt[PKT_OFF_HEADER] = (u8)((MC_PT_TXT_MSG << 2) | MC_ROUTE_FLOOD);
    wr_le16(pkt + PKT_OFF_PAYLOAD_LEN, 8u);
    pkt[PKT_OFF_PAYLOAD + 0] = 0xAAu; pkt[PKT_OFF_PAYLOAD + 1] = 0x55u;
    expect_cond("#11: P0 accepted at seen.size=160", mc_mesh_route_rx(t_node_r, pkt) == ROUTE_FORWARD_FLOOD, "p0");
    for (u32 i = 1u; i <= 160u; i++) {
        pkt[PKT_OFF_PATH_LEN] = 0u;
        pkt[PKT_OFF_PAYLOAD + 0] = (u8)(i & 0xFFu);
        pkt[PKT_OFF_PAYLOAD + 1] = (u8)((i >> 8) + 1u);
        mc_mesh_route_rx(t_node_r, pkt);
    }
    pkt[PKT_OFF_PATH_LEN] = 0u;
    pkt[PKT_OFF_PAYLOAD + 0] = 0xAAu; pkt[PKT_OFF_PAYLOAD + 1] = 0x55u;
    expect_cond("#11: P0 evicted after 160 entries at seen.size=160",
                mc_mesh_route_rx(t_node_r, pkt) == ROUTE_FORWARD_FLOOD, "evicted160");

    memset(t_node_r + NODE_OFF_SEEN, 0, SEEN_STRUCT_SIZE);
    rptr_cmd("set seen.size 300");
    pkt[PKT_OFF_PATH_LEN] = 0u;
    pkt[PKT_OFF_PAYLOAD + 0] = 0xAAu; pkt[PKT_OFF_PAYLOAD + 1] = 0x55u;
    expect_cond("#11: P0 accepted at seen.size=300", mc_mesh_route_rx(t_node_r, pkt) == ROUTE_FORWARD_FLOOD, "p0_300");
    for (u32 i = 1u; i <= 160u; i++) {
        pkt[PKT_OFF_PATH_LEN] = 0u;
        pkt[PKT_OFF_PAYLOAD + 0] = (u8)(i & 0xFFu);
        pkt[PKT_OFF_PAYLOAD + 1] = (u8)((i >> 8) + 1u);
        mc_mesh_route_rx(t_node_r, pkt);
    }
    pkt[PKT_OFF_PATH_LEN] = 0u;
    pkt[PKT_OFF_PAYLOAD + 0] = 0xAAu; pkt[PKT_OFF_PAYLOAD + 1] = 0x55u;
    expect_cond("#11: P0 still retained after 160 entries at seen.size=300",
                mc_mesh_route_rx(t_node_r, pkt) == ROUTE_DROP, "retained300");
    for (u32 i = 161u; i <= 300u; i++) {
        pkt[PKT_OFF_PATH_LEN] = 0u;
        pkt[PKT_OFF_PAYLOAD + 0] = (u8)(i & 0xFFu);
        pkt[PKT_OFF_PAYLOAD + 1] = (u8)((i >> 8) + 1u);
        mc_mesh_route_rx(t_node_r, pkt);
    }
    pkt[PKT_OFF_PATH_LEN] = 0u;
    pkt[PKT_OFF_PAYLOAD + 0] = 0xAAu; pkt[PKT_OFF_PAYLOAD + 1] = 0x55u;
    expect_cond("#11: P0 evicted after 300 entries at seen.size=300",
                mc_mesh_route_rx(t_node_r, pkt) == ROUTE_FORWARD_FLOOD, "evicted300");

    /* --- Issue #13: Flash save error preserves dirty flag, reports error, retries after pause --- */
    memset(g_con_flash, 0xFF, sizeof(g_con_flash));
    TestPersistRetry retry;
    memset(&retry, 0, sizeof(retry));
    g_t19_log_len = 0u;
    rptr_cmd("set name RetryFlashOk");
    g_cfl_fail_writes = 1u; /* fail first write */
    u32 f1 = mc_repeater_flush_dirty(t_node_r, g_ps_state, &k_con_fl, 0x00000u,
                                     g_con_scratch, 1000u, &retry, t19_log_cb);
    expect_cond("#13: first flash save fails & reports error",
                (f1 & 2u) != 0u && retry.fail_streak == 1u &&
                t_strfind((const char *)g_t19_log_buf, g_t19_log_len, "flash save failed") >= 0, "fail1");
    u32 f2 = mc_repeater_flush_dirty(t_node_r, g_ps_state, &k_con_fl, 0x00000u,
                                     g_con_scratch, 1500u, &retry, t19_log_cb);
    expect_cond("#13: retry paused during backoff window", f2 == 0u && retry.fail_streak == 1u, "paused");
    u32 f3 = mc_repeater_flush_dirty(t_node_r, g_ps_state, &k_con_fl, 0x00000u,
                                     g_con_scratch, 3500u, &retry, t19_log_cb);
    expect_cond("#13: retry succeeds after backoff & clears dirty",
                (f3 & 1u) != 0u && (f3 & 2u) == 0u && retry.fail_streak == 0u, "retry_ok");
    /* Verify persisted name actually landed in flash */
    memset(t_node_aux, 0, sizeof(t_node_aux));
    mc_repeater_load_mcrs_flash(t_node_aux, &k_con_fl, 0x00000u, g_con_scratch);
    expect_cond("#13: persisted name recovered after retry",
                memcmp(t_node_aux + NODE_OFF_NAME, "RetryFlashOk", 13u) == 0, "recovered");

    /* Only the repeater clock is dirty. Do not lose or repeatedly erase it on a write failure. */
    {
        extern i32 mc_storage_load_pair_safe(const void *fl, u32 a, u32 b, u8 *out, u32 cap);
        extern u32 mc_repeater_flush_dirty_force(void *, void *, const void *, u32, u8 *, u32, void *, void (*)(const u8 *, u32));
        const u16 clock_bit = 0x0800u;
        wr_le32(t_node_r + NODE_OFF_RTC_SEC, 1800000000u);
        wr_le16(t_node_r + NODE_OFF_FLAGS, clock_bit | NODE_FLAG_LED_OFF);
        g_t19_log_len = 0u;
        g_cfl_fail_writes = 1u;
        u32 res = mc_repeater_flush_dirty(t_node_r, g_ps_state, &k_con_fl, 0u, g_con_scratch, 4000u, &retry, t19_log_cb);
        expect_cond("clock: failed save remains pending and reported",
                    (res & 2u) && retry.fail_streak == 1u && (rd_le16(t_node_r + NODE_OFF_FLAGS) & clock_bit) &&
                    t_strfind((const char *)g_t19_log_buf, g_t19_log_len, "(clock)") >= 0, "clk_fail");
        res = mc_repeater_flush_dirty(t_node_r, g_ps_state, &k_con_fl, 0u, g_con_scratch, 4200u, &retry, t19_log_cb);
        expect_cond("clock: no immediate retry", !res && retry.fail_streak == 1u, "clk_wait");
        wr_le32(t_node_r + NODE_OFF_RTC_SEC, 1800000003u);
        res = mc_repeater_flush_dirty(t_node_r, g_ps_state, &k_con_fl, 0u, g_con_scratch, 7000u, &retry, t19_log_cb);
        expect_cond("clock: retry clears only the clock bit",
                    res == 1u && retry.fail_streak == 0u && rd_le16(t_node_r + NODE_OFF_FLAGS) == NODE_FLAG_LED_OFF, "clk_done");
        u8 saved[4];
        expect_cond("clock: retry saved the current time",
                    mc_storage_load_pair_safe(&k_con_fl, 0x6000u, 0x7000u, saved, 4u) == 4 && rd_le32(saved) == 1800000003u, "clk_time");
        g_cfl_fail_writes = 1u;
        res = mc_repeater_flush_dirty(t_node_r, g_ps_state, &k_con_fl, 0u, g_con_scratch, 8000u, &retry, t19_log_cb);
        expect_cond("clock: clean poll skips flash", !res && g_cfl_fail_writes == 1u, "clk_clean");
        wr_le16(t_node_r + NODE_OFF_FLAGS, clock_bit);
        wr_le32(t_node_r + NODE_OFF_RTC_SEC, 0u);
        res = mc_repeater_flush_dirty(t_node_r, g_ps_state, &k_con_fl, 0u, g_con_scratch, 8100u, &retry, t19_log_cb);
        expect_cond("clock: unset time cannot start a flash error loop",
                    !res && !retry.fail_streak && g_cfl_fail_writes == 1u, "clk_unset");
        wr_le32(t_node_r + NODE_OFF_RTC_SEC, 1800000005u);
        wr_le16(t_node_r + NODE_OFF_FLAGS, clock_bit);
        res = mc_repeater_flush_dirty(t_node_r, g_ps_state, &k_con_fl, 0u, g_con_scratch, 9000u, &retry, t19_log_cb);
        expect_cond("clock: previous time survives failed update",
                    (res & 2u) && mc_storage_load_pair_safe(&k_con_fl, 0x6000u, 0x7000u, saved, 4u) == 4 &&
                    rd_le32(saved) == 1800000003u, "clk_previous");
        res = mc_repeater_flush_dirty_force(t_node_r, g_ps_state, &k_con_fl, 0u, g_con_scratch, 9001u, &retry, t19_log_cb);
        expect_cond("clock: shutdown can retry without waiting",
                    res == 1u && !retry.fail_streak && !(rd_le16(t_node_r + NODE_OFF_FLAGS) & clock_bit) &&
                    mc_storage_load_pair_safe(&k_con_fl, 0x6000u, 0x7000u, saved, 4u) == 4 && rd_le32(saved) == 1800000005u,
                    "clk_force");
        memset(t_node_aux, 0, sizeof(t_node_aux));
        mc_repeater_load_mcrs_flash(t_node_aux, &k_con_fl, 0u, g_con_scratch);
        expect_cond("clock: reboot loads the confirmed checkpoint",
                    rd_le32(t_node_aux + NODE_OFF_RTC_SEC) == 1800000006u, "clk_boot");
        g_cfl_fail_writes = 0u;
    }

    sec_end();
}

/* ============================================================================
 * 20. Issues #14-#24 Regression Suite (Radio BW, RS Flood 0, CAD, Airtime,
 *     Companion GET_STATS / DutyCycle / TX Count / ACK Timeout, MQTT, FEM LNA)
 * ============================================================================ */
static u32 g_t20_last_air;
static u32 g_t20_duty_force_wait;
static u32 t20_duty_cb(void *d, u32 now_ms, u32 air, u32 factor) {
    g_t19_duty_calls++;
    g_t19_last_af = factor;
    g_t20_last_air = air;
    if (g_t20_duty_force_wait != 0u) return g_t20_duty_force_wait;
    return mc_dutycycle_allow_x1000(d, now_ms, air, factor);
}

static u32 t20_comp_cmd(const u8 *pay, u32 plen, u8 *out, u32 out_cap) {
    u8 fin[200];
    fin[0] = COMP_FRAME_IN;
    fin[1] = (u8)(plen & 0xFFu);
    fin[2] = (u8)(plen >> 8);
    memcpy(fin + 3u, pay, plen);
    return mc_companion_handle_frame(t_node_c, fin, 3u + plen, out, out_cap);
}

static void test_sec20_issues_14_24(void) {
    sec_begin("20. Issues #14-#24 Regression");
    static ALIGN4 u8 pkt[PKT_STRUCT_SIZE];
    static ALIGN4 u8 frame_in[128];
    static ALIGN4 u8 frame_out[256];
    u32 n;

    init_nodes();
    mc_cli_prefs_reset();
    mc_cli_region_reset();
    mc_stats_reset(t_node_r);
    t_node_r[NODE_OFF_ROLE] = MC_ADV_TYPE_REPEATER;
    wr_le16(t_node_r + NODE_OFF_FLAGS, 1u);
    wr_le32(t_node_r + NODE_OFF_RTC_SEC, 1760000200u);

    /* --- Issue #14: Reject unsupported BW / normalize shorthand BW --- */
    rptr_cmd("set radio 869.618,62.5,8,5");
    /* Simulate main-loop radio reinit applying the new radio profile */
    wr_le16(t_node_r + NODE_OFF_FLAGS, rd_le16(t_node_r + NODE_OFF_FLAGS) & (u16)~NODE_FLAG_RADIO_DIRTY);
    n = rptr_cmd("set radio 869.618,100,8,5");
    expect_eq("#14: set radio rejects unsupported 100 kHz BW", t_resp, n, "Error, invalid radio params");
    n = rptr_cmd("get radio");
    expect_eq("#14: get radio unchanged after bad BW", t_resp, n, "> 869.618,62.5,8,5");
    n = rptr_cmd("tempradio 869.618,100,8,5,5");
    expect_eq("#14: tempradio rejects unsupported 100 kHz BW", t_resp, n, "Error, invalid params");
    n = rptr_cmd("set radio 869.618,31.2,8,5");
    expect_eq("#14: shorthand 31.2 kHz accepted", t_resp, n, "OK - reboot to apply");
    expect_cond("#14: stored bw_hz normalized to exact 31250 Hz",
                rd_le32(t_node_r + NODE_OFF_RADIO + RCFG_OFF_BW_HZ) == 31250u, "31250");
    /* Flash load of legacy non-standard bw=100 snaps to effective chip BW */
    memset(g_con_flash, 0xFF, sizeof(g_con_flash));
    const char *rs_bw = "bw=100.0\n";
    mc_storage_save_pair_safe(&k_con_fl, 0x2000u, 0x3000u, (const u8 *)rs_bw, (u32)strlen(rs_bw));
    memset(t_node_aux, 0, sizeof(t_node_aux));
    mc_repeater_load_mcrs_flash(t_node_aux, &k_con_fl, 0x00000u, g_con_scratch);
    u32 snapped_bw = rd_le32(t_node_aux + NODE_OFF_RADIO + RCFG_OFF_BW_HZ);
#if defined(ARCH_RV32)
    expect_cond("#14: flash bw=100 snaps to LR2021 101563 Hz", snapped_bw == 101563u, "101563");
#else
    expect_cond("#14: flash bw=100 snaps to SX1262 125000 Hz", snapped_bw == 125000u, "125000");
#endif
    rptr_cmd("set radio 869.618,62.5,8,5");
    /* Simulate main-loop radio reinit applying the new radio profile */
    wr_le16(t_node_r + NODE_OFF_FLAGS, rd_le16(t_node_r + NODE_OFF_FLAGS) & (u16)~NODE_FLAG_RADIO_DIRTY);

    /* --- Issue #15: RS zero flood limits block forwarding individually --- */
    /* 15a: flood_max=0 blocks ALL flood forwarding */
    memset(g_con_flash, 0xFF, sizeof(g_con_flash));
    const char *rs_fm0 = "disable_fwd=0\nflood_max=0\n";
    mc_storage_save_pair_safe(&k_con_fl, 0x2000u, 0x3000u, (const u8 *)rs_fm0, (u32)strlen(rs_fm0));
    memset(t_node_aux, 0, sizeof(t_node_aux));
    mc_ed25519_from_seed(SEED_R, t_node_aux + NODE_OFF_PRV_KEY, t_node_aux + NODE_OFF_PUB_KEY);
    mc_repeater_load_mcrs_flash(t_node_aux, &k_con_fl, 0x00000u, g_con_scratch);
    memset(pkt, 0, sizeof(pkt));
    pkt[PKT_OFF_HEADER] = (u8)((MC_PT_GRP_TXT << 2) | MC_ROUTE_FLOOD);
    pkt[PKT_OFF_PATH_LEN] = 0u;
    wr_le16(pkt + PKT_OFF_PAYLOAD_LEN, 8u);
    pkt[PKT_OFF_PAYLOAD] = 0x11u;
    expect_cond("#15: explicit flood_max=0 keeps 0-hop flood local",
                mc_mesh_route_rx(t_node_aux, pkt) == ROUTE_LOCAL, "local_fm0");

    /* 15b: flood_max_unscoped=0 blocks unscoped & scope-0 flood, allows scoped flood */
    memset(g_con_flash, 0xFF, sizeof(g_con_flash));
    const char *rs_fmu0 = "disable_fwd=0\nflood_max=64\nflood_max_unscoped=0\n";
    mc_storage_save_pair_safe(&k_con_fl, 0x2000u, 0x3000u, (const u8 *)rs_fmu0, (u32)strlen(rs_fmu0));
    memset(t_node_aux, 0, sizeof(t_node_aux));
    mc_ed25519_from_seed(SEED_R, t_node_aux + NODE_OFF_PRV_KEY, t_node_aux + NODE_OFF_PUB_KEY);
    mc_repeater_load_mcrs_flash(t_node_aux, &k_con_fl, 0x00000u, g_con_scratch);
    memset(pkt, 0, sizeof(pkt));
    pkt[PKT_OFF_HEADER] = (u8)((MC_PT_GRP_TXT << 2) | MC_ROUTE_FLOOD);
    wr_le16(pkt + PKT_OFF_PAYLOAD_LEN, 8u);
    pkt[PKT_OFF_PAYLOAD] = 0x22u;
    expect_cond("#15: RS flood_max_unscoped=0 blocks 0-hop unscoped flood",
                mc_mesh_route_rx(t_node_aux, pkt) == ROUTE_LOCAL, "blocked_fmu0");
    /* Verify save -> reload preserves flood_max_unscoped=0 */
    mc_repeater_save_prefs(t_node_aux, &k_con_fl, 0x00000u, g_con_scratch);
    memset(t_node_aux, 0, sizeof(t_node_aux));
    mc_ed25519_from_seed(SEED_R, t_node_aux + NODE_OFF_PRV_KEY, t_node_aux + NODE_OFF_PUB_KEY);
    mc_repeater_load_mcrs_flash(t_node_aux, &k_con_fl, 0x00000u, g_con_scratch);
    pkt[PKT_OFF_PAYLOAD] = 0x23u;
    expect_cond("#15: flood_max_unscoped=0 persists across save/load",
                mc_mesh_route_rx(t_node_aux, pkt) == ROUTE_LOCAL, "persist_fmu0");

    /* 15c: flood_max_advert=0 blocks 0-hop ADVERT flood, allows normal flood */
    memset(g_con_flash, 0xFF, sizeof(g_con_flash));
    const char *rs_fma0 = "disable_fwd=0\nflood_max=64\nflood_max_advert=0\n";
    mc_storage_save_pair_safe(&k_con_fl, 0x2000u, 0x3000u, (const u8 *)rs_fma0, (u32)strlen(rs_fma0));
    memset(t_node_aux, 0, sizeof(t_node_aux));
    mc_ed25519_from_seed(SEED_R, t_node_aux + NODE_OFF_PRV_KEY, t_node_aux + NODE_OFF_PUB_KEY);
    mc_repeater_load_mcrs_flash(t_node_aux, &k_con_fl, 0x00000u, g_con_scratch);
    memset(pkt, 0, sizeof(pkt));
    mc_advert_build_packet(t_node_c, pkt);
    pkt[PKT_OFF_HEADER] = (u8)((MC_PT_ADVERT << 2) | MC_ROUTE_FLOOD);
    pkt[PKT_OFF_PATH_LEN] = 0u;
    expect_cond("#15: RS flood_max_advert=0 blocks 0-hop advert flood",
                mc_mesh_route_rx(t_node_aux, pkt) == ROUTE_LOCAL, "blocked_fma0");
    memset(pkt, 0, sizeof(pkt));
    pkt[PKT_OFF_HEADER] = (u8)((MC_PT_GRP_TXT << 2) | MC_ROUTE_FLOOD);
    wr_le16(pkt + PKT_OFF_PAYLOAD_LEN, 8u);
    pkt[PKT_OFF_PAYLOAD] = 0x33u;
    expect_cond("#15: RS flood_max_advert=0 still forwards non-advert flood",
                mc_mesh_route_rx(t_node_aux, pkt) == ROUTE_FORWARD_FLOOD, "allow_grp");

    /* --- Issue #16: busy CAD defers during 4 s window, then forces TX at 4 s --- */
    rptr_cmd("set cad on");
    mc_txq_init(t_txq);
    memset(t_duty, 0, sizeof(t_duty));
    g_t19_cad_calls = 0u; g_t19_cad_busy_left = 100u;
    g_t19_tx_calls = 0u; g_t19_tx_rc = 0u;
    g_t20_duty_force_wait = 0u;
    TestTxOps ops20 = { t20_duty_cb, t19_cad_cb, t19_tx_cb, NULL, NULL, t19_log_cb };
    memset(pkt, 0, sizeof(pkt));
    pkt[PKT_OFF_HEADER] = (u8)((MC_PT_GRP_TXT << 2) | MC_ROUTE_FLOOD);
    wr_le16(pkt + PKT_OFF_PAYLOAD_LEN, 12u);
    mc_txq_enqueue(t_txq, t_node_r, pkt, NULL, 1000u, 0u, 0x06u, NULL);
    for (u32 tm = 1000u; tm < 5000u; tm += 400u) {
        mc_txq_poll(t_txq, t_node_r, tm, t_duty, &ops20);
    }
    expect_cond("#16: repeated busy CAD defers during 4 s window",
                g_t19_cad_calls >= 3u && g_t19_tx_calls == 0u && g_rptr_txq_len == 1u, "defer_on_busy_cad");
    mc_txq_poll(t_txq, t_node_r, 5000u, t_duty, &ops20);
    expect_cond("#16: busy CAD forces TX at 4 s timeout (no silent drop)",
                g_t19_tx_calls == 1u && g_rptr_txq_len == 0u, "force_tx_on_4s_cad");

    /* --- Issue #17: Duty-cycle receives actual per-packet airtime (not constant 80ms) --- */
    rptr_cmd("set cad off");
    mc_txq_init(t_txq);
    memset(t_duty, 0, sizeof(t_duty));
    g_t19_tx_calls = 0u; g_t19_tx_rc = 0u; g_t20_duty_force_wait = 0u;
    memset(pkt, 0, sizeof(pkt));
    pkt[PKT_OFF_HEADER] = (u8)((MC_PT_GRP_TXT << 2) | MC_ROUTE_FLOOD);
    wr_le16(pkt + PKT_OFF_PAYLOAD_LEN, 10u);
    mc_txq_enqueue(t_txq, t_node_r, pkt, NULL, 1000u, 0u, 0x02u, NULL);
    g_t20_last_air = 0u;
    mc_txq_poll(t_txq, t_node_r, 1000u, t_duty, &ops20);
    u32 air_short = g_t20_last_air;
    u32 exp_short = mc_radio_airtime_ms(t_node_r + NODE_OFF_RADIO, 12u);
    wr_le16(pkt + PKT_OFF_PAYLOAD_LEN, 120u);
    mc_txq_enqueue(t_txq, t_node_r, pkt, NULL, 20000u, 0u, 0x02u, NULL);
    g_t20_last_air = 0u;
    mc_txq_poll(t_txq, t_node_r, 20000u, t_duty, &ops20);
    u32 air_long = g_t20_last_air;
    u32 exp_long = mc_radio_airtime_ms(t_node_r + NODE_OFF_RADIO, 122u);
    expect_cond("#17: duty airtime matches packet length (short != long, != 80ms)",
                air_short == exp_short && air_long == exp_long && air_long > air_short && air_long != 80u,
                "exact_airtime");

    /* --- Issue #18: Companion GET_STATS returns live radio metrics & direct counters --- */
    mc_stats_reset(t_node_c);
    measure_console_floor(-107);
    mc_stats_note_rx_radio(-64, 24, 1500u); /* -64 dBm, +6.0 dB SNR, 1.5s RX */
    memset(pkt, 0, sizeof(pkt));
    pkt[PKT_OFF_HEADER] = (u8)((MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT);
    pkt[PKT_OFF_PATH_LEN] = 0u;
    wr_le16(pkt + PKT_OFF_PAYLOAD_LEN, 16u);
    pkt[PKT_OFF_PAYLOAD] = 0x77u;
    mc_mesh_route_rx(t_node_c, pkt);
    mc_stats_note_tx_packet(pkt, 2200u);
    wr_le32(t_node_c + NODE_OFF_TX_COUNT, rd_le32(t_node_c + NODE_OFF_TX_COUNT) + 1u);

    frame_in[0] = CMD_GET_STATS; frame_in[1] = 1u; /* Radio stats */
    n = t20_comp_cmd(frame_in, 2u, frame_out, sizeof(frame_out));
    expect_cond("#18: Companion GET_STATS(radio) returns live NF/RSSI/SNR/airtime",
                n >= 17u && frame_out[3] == RESP_CODE_STATS && frame_out[4] == 1u &&
                (i16)rd_le16(frame_out + 5u) == -107 &&
                (i8)frame_out[7] == -64 && (i8)frame_out[8] == 24 &&
                rd_le32(frame_out + 9u) == 2u && rd_le32(frame_out + 13u) == 1u, "live_radio_stats");

    frame_in[0] = CMD_GET_STATS; frame_in[1] = 2u; /* Packet stats */
    n = t20_comp_cmd(frame_in, 2u, frame_out, sizeof(frame_out));
    expect_cond("#18: Companion GET_STATS(packets) separates direct vs flood",
                n >= 33u && frame_out[3] == RESP_CODE_STATS && frame_out[4] == 2u &&
                rd_le32(frame_out + 13u) == 0u && /* sent_flood == 0 */
                rd_le32(frame_out + 17u) == 1u && /* sent_direct == 1 */
                rd_le32(frame_out + 21u) == 0u && /* recv_flood == 0 */
                rd_le32(frame_out + 25u) == 1u,   /* recv_direct == 1 */
                "direct_vs_flood");

    /* --- Issue #19: Companion duty-cycle block prevents radio_tx_hw --- */
    g_t19_tx_calls = 0u; g_t19_tx_rc = 0u;
    g_t20_duty_force_wait = 750u;
    u32 wait_out = 0u;
    u32 tx_before = rd_le32(t_node_c + NODE_OFF_TX_COUNT);
    u32 cst = mc_comp_tx_exec(t_node_c, pkt, 5000u, t_duty, 1000u, &ops20, &wait_out);
    expect_cond("#19: duty-cycle denial defers TX without calling radio_tx",
                cst == 1u && wait_out == 750u && g_t19_tx_calls == 0u &&
                rd_le32(t_node_c + NODE_OFF_TX_COUNT) == tx_before, "duty_blocks_tx");

    /* --- Issue #20: Companion failed radio_tx does NOT increment tx_count --- */
    g_t20_duty_force_wait = 0u;
    memset(t_duty, 0, sizeof(t_duty));
    g_t19_tx_calls = 0u; g_t19_tx_rc = 2u; /* fail */
    cst = mc_comp_tx_exec(t_node_c, pkt, 10000u, t_duty, 1000u, &ops20, &wait_out);
    expect_cond("#20: failed radio_tx leaves tx_count unchanged",
                cst == 2u && g_t19_tx_calls == 1u &&
                rd_le32(t_node_c + NODE_OFF_TX_COUNT) == tx_before, "fail_no_tx_inc");
    g_t19_tx_rc = 0u; /* succeed */
    cst = mc_comp_tx_exec(t_node_c, pkt, 20000u, t_duty, 1000u, &ops20, &wait_out);
    expect_cond("#20: successful radio_tx increments tx_count by 1",
                cst == 0u && rd_le32(t_node_c + NODE_OFF_TX_COUNT) == tx_before + 1u, "ok_tx_inc");

    /* --- Issue #21: Companion CMD_SEND_TXT_MSG computes dynamic ACK timeout --- */
    /* Add peer contact with 0-hop direct path, then update to 4-hop direct path */
    wr_le32(t_node_c + NODE_OFF_RADIO + RCFG_OFF_FREQ_HZ, 869618000u);
    wr_le32(t_node_c + NODE_OFF_RADIO + RCFG_OFF_BW_HZ, 62500u);
    t_node_c[NODE_OFF_RADIO + RCFG_OFF_SF] = 8u;
    t_node_c[NODE_OFF_RADIO + RCFG_OFF_CR] = 5u;
    g_comp_contact_cnt = 0u;
    u8 addc[105];
    memset(addc, 0, sizeof(addc));
    addc[0] = CMD_ADD_UPDATE_CONTACT;
    memcpy(addc + 1u, t_node_r + NODE_OFF_PUB_KEY, 32u);
    addc[33] = MC_ADV_TYPE_CHAT;
    addc[35] = 0u; /* 0-hop direct */
    memcpy(addc + 100u, "Peer", 5u);
    t20_comp_cmd(addc, 105u, frame_out, sizeof(frame_out));

    u8 sendm[32];
    memset(sendm, 0, sizeof(sendm));
    sendm[0] = CMD_SEND_TXT_MSG;
    sendm[1] = 0u; /* plain txt */
    sendm[2] = 0u; /* attempt 0 */
    wr_le32(sendm + 3u, 1760000300u);
    memcpy(sendm + 7u, t_node_r + NODE_OFF_PUB_KEY, 6u);
    memcpy(sendm + 13u, "Hello!", 6u);
    n = t20_comp_cmd(sendm, 19u, frame_out, sizeof(frame_out));
    u32 to_0hop = (n >= 13u && frame_out[3] == RESP_CODE_SENT) ? rd_le32(frame_out + 9u) : 0u;

    /* Update same contact to 4-hop direct path */
    addc[35] = 4u;
    addc[36] = 0x11u; addc[37] = 0x22u; addc[38] = 0x33u; addc[39] = 0x44u;
    t20_comp_cmd(addc, 105u, frame_out, sizeof(frame_out));
    wr_le32(sendm + 3u, 1760000301u);
    n = t20_comp_cmd(sendm, 19u, frame_out, sizeof(frame_out));
    u32 to_4hop = (n >= 13u && frame_out[3] == RESP_CODE_SENT) ? rd_le32(frame_out + 9u) : 0u;

    /* Update same contact to flood (OUT_PATH_UNKNOWN = 0xFF) */
    addc[35] = 0xFFu;
    t20_comp_cmd(addc, 105u, frame_out, sizeof(frame_out));
    wr_le32(sendm + 3u, 1760000302u);
    n = t20_comp_cmd(sendm, 19u, frame_out, sizeof(frame_out));
    u32 to_flood = (n >= 13u && frame_out[3] == RESP_CODE_SENT) ? rd_le32(frame_out + 9u) : 0u;
    expect_cond("#21: ACK timeout scales with hops & route (0-hop < 4-hop, not fixed 5000ms)",
                to_0hop > 500u && to_0hop != 5000u && to_4hop > to_0hop * 3u && to_flood > to_0hop,
                "dynamic_ack_timeout");

    /* --- Issue #22: SNTP server pool rotation + consistent get mqtt.status --- */
    u32 ip0 = mc_wifi_rt_pick_sntp_ip(0u);
    u32 ip1 = mc_wifi_rt_pick_sntp_ip(1u);
    u32 ip2 = mc_wifi_rt_pick_sntp_ip(2u);
    u32 ip3 = mc_wifi_rt_pick_sntp_ip(3u);
    expect_cond("#22: SNTP pool rotates across 4 distinct servers (RU + global)",
                ip0 != ip1 && ip1 != ip2 && ip2 != ip3 && ip0 != ip3 && ip3 == 0x0023EFD8u,
                "sntp_rotation");
    n = rptr_cmd("get mqtt.status");
    expect_cond("#22: get mqtt.status includes wifi/ntp/iata/meshcoretel/ommesh/pub",
                t_strfind((const char *)t_resp, n, "wifi:") >= 0 &&
                t_strfind((const char *)t_resp, n, "ntp:") >= 0 &&
                t_strfind((const char *)t_resp, n, "meshcoretel:") >= 0 &&
                t_strfind((const char *)t_resp, n, "ommesh:") >= 0 &&
                t_strfind((const char *)t_resp, n, "pub=") >= 0, "mqtt_status_fmt");
    {
        extern u32 mc_cli_get_mqtt_flags(void);
        u32 saved_brk = g_rptr_mqtt_brokers;
        rptr_cmd("set mqtt.iata OMS");
        rptr_cmd("set mqtt.meshcoretel off");
        rptr_cmd("set mqtt.ommesh on");
        n = rptr_cmd("get mqtt.status");
        expect_cond("mqtt.status: meshcoretel:off ommesh:wait",
                    t_strfind((const char *)t_resp, n, "meshcoretel:off") >= 0 &&
                    t_strfind((const char *)t_resp, n, "ommesh:wait") >= 0, "mct_off");
        rptr_cmd("set mqtt.meshcoretel on");
        n = rptr_cmd("get mqtt.status");
        expect_cond("mqtt.status: meshcoretel:wait ommesh:wait",
                    t_strfind((const char *)t_resp, n, "meshcoretel:wait") >= 0 &&
                    t_strfind((const char *)t_resp, n, "ommesh:wait") >= 0, "mct_wait");
        rptr_cmd("set mqtt.iata");
        n = rptr_cmd("get mqtt.status");
        expect_cond("mqtt.status: UNSET -> invalid iata",
                    t_strfind((const char *)t_resp, n, "meshcoretel:invalid iata") >= 0 &&
                    t_strfind((const char *)t_resp, n, "ommesh:invalid iata") >= 0, "mct_inv_iata");
        rptr_cmd("set mqtt.iata OMS");
        rptr_cmd("set mqtt.status off");
        rptr_cmd("set mqtt.packets on");
        rptr_cmd("set mqtt.tx off");
        rptr_cmd("set mqtt.raw on");
        expect_cond("mqtt flags bitmask matches CLI prefs",
                    mc_cli_get_mqtt_flags() == 0x0Au, "mqtt_flags");
        rptr_cmd("set mqtt.status on");
        rptr_cmd("set mqtt.tx on");
        rptr_cmd("set mqtt.raw off");
        g_rptr_mqtt_brokers = saved_brk;
    }

    /* --- Issues #23 & #24 + [M2]: default fem_rxgain=1, live toggle, Companion custom var --- */
    mc_cli_prefs_reset();
    t_node_r[NODE_OFF_BOARD_ID] = BOARD_HELTEC_V4;
    g_fem_kind = 1u; /* V4.3 KCT8103L */
    n = rptr_cmd("get radio.fem.rxgain");
    expect_eq("[M2] V4.3 default radio.fem.rxgain is on (1)", t_resp, n, "> on");
    t_node_r[NODE_OFF_BOARD_ID] = BOARD_HELTEC_V4_R8;
    n = rptr_cmd("get radio.fem.rxgain");
    expect_eq("[M2] V4 R8 default radio.fem.rxgain is on (1)", t_resp, n, "> on");

    t_node_r[NODE_OFF_BOARD_ID] = BOARD_T096;
    g_fem_lna_en = 1u;
    u32 fc0 = mock_fem_calls;
    n = rptr_cmd("set radio.fem.rxgain off");
    expect_eq("#24: T096 set radio.fem.rxgain off OK", t_resp, n, "OK - LoRa FEM RX gain off");
    expect_cond("#24: T096 updates g_fem_lna_en=0 & calls hal_radio_fem_mode(1) live",
                g_fem_lna_en == 0u && mock_fem_calls == fc0 + 1u, "live_off");
    n = rptr_cmd("set radio.fem.rxgain on");
    expect_eq("#24: T096 set radio.fem.rxgain on OK", t_resp, n, "OK - LoRa FEM RX gain on");
    expect_cond("#24: T096 updates g_fem_lna_en=1 & calls hal_radio_fem_mode(1) live",
                g_fem_lna_en == 1u && mock_fem_calls == fc0 + 2u, "live_on");

    t_node_r[NODE_OFF_BOARD_ID] = BOARD_HELTEC_V4;
    g_fem_kind = 1u; /* V4.3 KCT8103L */
    n = rptr_cmd("set radio.fem.rxgain off");
    expect_eq("#23: V4.3 (KCT8103L) set radio.fem.rxgain off OK", t_resp, n, "OK - LoRa FEM RX gain off");
    expect_cond("#23: V4.3 updates g_fem_lna_en=0 & applies FEM RX mode",
                g_fem_lna_en == 0u && mock_fem_calls == fc0 + 3u, "v43_live_off");
    g_fem_kind = 0u; /* V4.2 GC1109 (no switchable RX LNA) */
    n = rptr_cmd("set radio.fem.rxgain on");
    expect_eq("#23: V4.2 (GC1109) rejects set radio.fem.rxgain", t_resp, n, "Error: unsupported");
    n = rptr_cmd("get radio.fem.rxgain");
    expect_eq("#23: V4.2 (GC1109) rejects get radio.fem.rxgain", t_resp, n, "Error: unsupported");

    t_node_r[NODE_OFF_BOARD_ID] = BOARD_HELTEC_V4_R8;
    g_fem_kind = 0u; /* V4 R8 always has KCT8103L */
    n = rptr_cmd("set radio.fem.rxgain on");
    expect_eq("V4 R8 set radio.fem.rxgain on OK", t_resp, n, "OK - LoRa FEM RX gain on");
    n = rptr_cmd("get radio.fem.rxgain");
    expect_eq("V4 R8 get radio.fem.rxgain on", t_resp, n, "> on");
    g_fem_kind = 1u;
    g_fem_lna_en = 1u;

    /* [M2] Companion custom var fem_rxgain: exposed on V4.3/V4 R8/T096, hidden on V4.2/ProMicro */
    {
        u8 saved_cbid = t_node_c[NODE_OFF_BOARD_ID];
        u8 cv_get[1] = { CMD_GET_CUSTOM_VARS };
        u8 cv_set[24];
        u8 cv_out[128];
        u32 fn;
        TestPersistRetry r_m2;
        memset(&r_m2, 0, sizeof(r_m2));
        memset(g_con_flash, 0xFF, sizeof(g_con_flash));
        mc_cli_prefs_reset();

        /* ProMicro (no FEM): omitted from GET, rejected on SET */
        t_node_c[NODE_OFF_BOARD_ID] = BOARD_PROMICRO;
        fn = t20_comp_cmd(cv_get, 1u, cv_out, sizeof(cv_out));
        expect_cond("[M2] ProMicro GET_CUSTOM_VARS omits fem_rxgain",
                    fn > 4u && cv_out[3] == RESP_CODE_CUSTOM_VARS &&
                    t_strfind((const char *)(cv_out + 4u), fn - 4u, "fem_rxgain") < 0, "pm_no_fem");
        cv_set[0] = CMD_SET_CUSTOM_VAR; memcpy(cv_set + 1u, "fem_rxgain:0", 12u);
        fn = t20_comp_cmd(cv_set, 13u, cv_out, sizeof(cv_out));
        expect_cond("[M2] ProMicro SET_CUSTOM_VAR fem_rxgain rejected",
                    fn == 5u && cv_out[3] == RESP_CODE_ERR && cv_out[4] == ERR_CODE_UNSUPPORTED_CMD,
                    "pm_set_rej");

        /* Heltec V4.2 (GC1109, g_fem_kind=0): omitted from GET, rejected on SET */
        t_node_c[NODE_OFF_BOARD_ID] = BOARD_HELTEC_V4;
        g_fem_kind = 0u;
        fn = t20_comp_cmd(cv_get, 1u, cv_out, sizeof(cv_out));
        expect_cond("[M2] V4.2 GC1109 GET_CUSTOM_VARS omits fem_rxgain",
                    fn > 4u && cv_out[3] == RESP_CODE_CUSTOM_VARS &&
                    t_strfind((const char *)(cv_out + 4u), fn - 4u, "fem_rxgain") < 0, "v42_no_fem");
        fn = t20_comp_cmd(cv_set, 13u, cv_out, sizeof(cv_out));
        expect_cond("[M2] V4.2 GC1109 SET_CUSTOM_VAR fem_rxgain rejected",
                    fn == 5u && cv_out[3] == RESP_CODE_ERR && cv_out[4] == ERR_CODE_UNSUPPORTED_CMD,
                    "v42_set_rej");

        /* Heltec V4.3 (KCT8103L, g_fem_kind=1): default fem_rxgain:1, live toggle + persistence */
        g_fem_kind = 1u;
        g_fem_lna_en = 1u;
        fn = t20_comp_cmd(cv_get, 1u, cv_out, sizeof(cv_out));
        expect_cond("[M2] V4.3 GET_CUSTOM_VARS exposes default fem_rxgain:1",
                    fn > 4u && cv_out[3] == RESP_CODE_CUSTOM_VARS &&
                    t_strfind((const char *)(cv_out + 4u), fn - 4u, ",fem_rxgain:1") >= 0, "v43_def1");
        u32 fc_m2 = mock_fem_calls;
        cv_set[0] = CMD_SET_CUSTOM_VAR; memcpy(cv_set + 1u, "fem_rxgain:0", 12u);
        fn = t20_comp_cmd(cv_set, 13u, cv_out, sizeof(cv_out));
        expect_cond("[M2] V4.3 SET_CUSTOM_VAR fem_rxgain:0 applies live & marks dirty",
                    fn == 4u && cv_out[3] == RESP_CODE_OK &&
                    g_fem_lna_en == 0u && mock_fem_calls == fc_m2 + 1u &&
                    mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 5000u, &r_m2, NULL) == 1u,
                    "v43_set0_live_dirty");
        fn = t20_comp_cmd(cv_get, 1u, cv_out, sizeof(cv_out));
        expect_cond("[M2] V4.3 GET_CUSTOM_VARS reflects fem_rxgain:0",
                    fn > 4u && t_strfind((const char *)(cv_out + 4u), fn - 4u, ",fem_rxgain:0") >= 0, "v43_get0");
        /* Simulate reboot and reload persisted fem_rxgain:0 */
        mc_cli_prefs_reset();
        g_fem_lna_en = 1u;
        expect_cond("[M2] V4.3 reload restores fem_rxgain:0",
                    mc_companion_load_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch) == 1u &&
                    g_fem_lna_en == 0u, "v43_reload0");
        fn = t20_comp_cmd(cv_get, 1u, cv_out, sizeof(cv_out));
        expect_cond("[M2] V4.3 GET_CUSTOM_VARS persists fem_rxgain:0 across reboot",
                    fn > 4u && t_strfind((const char *)(cv_out + 4u), fn - 4u, ",fem_rxgain:0") >= 0, "v43_persist0");
        /* Invalid value rejected with ERR_CODE_ILLEGAL_ARG */
        cv_set[0] = CMD_SET_CUSTOM_VAR; memcpy(cv_set + 1u, "fem_rxgain:2", 12u);
        fn = t20_comp_cmd(cv_set, 13u, cv_out, sizeof(cv_out));
        expect_cond("[M2] V4.3 SET_CUSTOM_VAR invalid value rejected",
                    fn == 5u && cv_out[3] == RESP_CODE_ERR && cv_out[4] == ERR_CODE_ILLEGAL_ARG,
                    "v43_bad_val");
        /* V4 R8 always exposes fem_rxgain even if g_fem_kind==0 */
        t_node_c[NODE_OFF_BOARD_ID] = BOARD_HELTEC_V4_R8;
        g_fem_kind = 0u;
        cv_set[0] = CMD_SET_CUSTOM_VAR; memcpy(cv_set + 1u, "fem_rxgain:1", 12u);
        fn = t20_comp_cmd(cv_set, 13u, cv_out, sizeof(cv_out));
        expect_cond("[M2] V4 R8 SET_CUSTOM_VAR fem_rxgain:1 OK",
                    fn == 4u && cv_out[3] == RESP_CODE_OK && g_fem_lna_en == 1u, "r8_set1");
        fn = t20_comp_cmd(cv_get, 1u, cv_out, sizeof(cv_out));
        expect_cond("[M2] V4 R8 GET_CUSTOM_VARS exposes fem_rxgain:1",
                    fn > 4u && t_strfind((const char *)(cv_out + 4u), fn - 4u, ",fem_rxgain:1") >= 0, "r8_get1");

        t_node_c[NODE_OFF_BOARD_ID] = saved_cbid;
        g_fem_kind = 1u;
        g_fem_lna_en = 1u;
    }

    sec_end();
}

/* ============================================================================
 * 21. Issues #25-#30 Regression Suite (Companion Wi-Fi STA Auto-Start,
 *     Pending TX Queue Protection, CAD-Busy Duty Budget Preservation,
 *     Chained tempradio Restore, Companion dutycycle/af TX, Companion AGC Timer)
 * ============================================================================ */
static u32 g_t21_sta_calls;
static u8  g_t21_sta_ssid[36];
static u32 g_t21_sta_ssid_len;
static u8  g_t21_sta_pwd[68];
static u32 g_t21_sta_pwd_len;
static i32 t21_start_sta_cb(const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len) {
    g_t21_sta_calls++;
    g_t21_sta_ssid_len = (ssid_len < 35u) ? ssid_len : 35u;
    if (g_t21_sta_ssid_len > 0u) memcpy(g_t21_sta_ssid, ssid, g_t21_sta_ssid_len);
    g_t21_sta_ssid[g_t21_sta_ssid_len] = 0u;
    g_t21_sta_pwd_len = (pwd_len < 67u) ? pwd_len : 67u;
    if (g_t21_sta_pwd_len > 0u) memcpy(g_t21_sta_pwd, pwd, g_t21_sta_pwd_len);
    g_t21_sta_pwd[g_t21_sta_pwd_len] = 0u;
    return 0;
}

static u32 g_t21_tx_cap_cnt;
static u32 g_t21_tx_cap_lens[10];
static u8  g_t21_tx_cap_bufs[10][64];
static u32 t21_tx_capture_cb(const u8 *buf, u32 len) {
    g_t19_tx_calls++;
    if (g_t21_tx_cap_cnt < 10u) {
        u32 idx = g_t21_tx_cap_cnt++;
        g_t21_tx_cap_lens[idx] = len;
        u32 cl = (len < 64u) ? len : 64u;
        if (cl > 0u) memcpy(g_t21_tx_cap_bufs[idx], buf, cl);
    }
    return g_t19_tx_rc;
}

static u32 g_t21_agc_calls;
static void t21_agc_set_rx_cb(void) {
    g_t21_agc_calls++;
}

static void test_sec21_issues_25_30(void) {
    sec_begin("21. Issues #25-#30 Regression");
    static ALIGN4 u8 pkt[PKT_STRUCT_SIZE];
    static ALIGN4 u8 frame_out[256];
    u32 n;

    init_nodes();
    mc_cli_prefs_reset();
    mc_cli_region_reset();
    mc_stats_reset(t_node_r);
    mc_stats_reset(t_node_c);
    mc_comp_txq_init(g_comp_txq);
    t_node_r[NODE_OFF_ROLE] = MC_ADV_TYPE_REPEATER;
    wr_le16(t_node_r + NODE_OFF_FLAGS, 1u);
    wr_le32(t_node_r + NODE_OFF_RTC_SEC, 1760000400u);
    wr_le16(t_node_c + NODE_OFF_FLAGS, 0u);
    wr_le32(t_node_c + NODE_OFF_RTC_SEC, 1760000400u);

    /* --- Issue #25: Companion Wi-Fi STA auto-start from saved prefs --- */
    memset(g_con_flash, 0xFF, sizeof(g_con_flash));
    comp_cmd("set wifi.ssid HomeTest24");
    comp_cmd("set wifi.pwd PassWord99");
    comp_cmd("set wifi.enabled 1");
    mc_companion_save_prefs(t_node_c, &k_con_fl, 0x00000u, g_con_scratch);
    /* Clear live Wi-Fi prefs, reload via Companion flash load (simulated reboot) */
    comp_cmd("set wifi.clear");
    comp_cmd("set wifi.enabled 0");
    mc_companion_load_prefs(t_node_c, &k_con_fl, 0x00000u, g_con_scratch);

    g_t21_sta_calls = 0u;
    u32 wifi_started = 0u;
    expect_cond("#25: STA does not start before 2000ms boot grace",
                mc_comp_wifi_autostart_tick(1500u, &wifi_started, t21_start_sta_cb) == 0u &&
                g_t21_sta_calls == 0u && wifi_started == 0u, "before_2s");
    expect_cond("#25: Companion boot path starts Wi-Fi STA at >=2000ms with saved SSID/PWD",
                mc_comp_wifi_autostart_tick(2000u, &wifi_started, t21_start_sta_cb) == 1u &&
                g_t21_sta_calls == 1u && wifi_started == 1u &&
                g_t21_sta_ssid_len == 10u && memcmp(g_t21_sta_ssid, "HomeTest24", 10u) == 0 &&
                g_t21_sta_pwd_len == 10u && memcmp(g_t21_sta_pwd, "PassWord99", 10u) == 0,
                "sta_started");
    expect_cond("#25: STA auto-start is one-shot",
                mc_comp_wifi_autostart_tick(5000u, &wifi_started, t21_start_sta_cb) == 0u &&
                g_t21_sta_calls == 1u, "one_shot");
    wifi_started = 0u;
    comp_cmd("set wifi.enabled 0");
    expect_cond("#25: wifi.enabled 0 skips STA auto-start",
                mc_comp_wifi_autostart_tick(3000u, &wifi_started, t21_start_sta_cb) == 0u &&
                g_t21_sta_calls == 1u, "disabled_no_sta");
    wifi_started = 0u;
    comp_cmd("set wifi.clear");
    comp_cmd("set wifi.enabled 1");
    expect_cond("#25: empty SSID skips STA auto-start",
                mc_comp_wifi_autostart_tick(3000u, &wifi_started, t21_start_sta_cb) == 0u &&
                g_t21_sta_calls == 1u, "empty_ssid_no_sta");

    /* --- Issue #26: Companion deferred TX not overwritten by new DM --- */
    mc_comp_txq_init(g_comp_txq);
    memset(t_duty, 0, sizeof(t_duty));
    g_comp_contact_cnt = 0u;
    {
        u8 addc[105];
        memset(addc, 0, sizeof(addc));
        addc[0] = CMD_ADD_UPDATE_CONTACT;
        memcpy(addc + 1u, t_node_r + NODE_OFF_PUB_KEY, 32u);
        addc[33] = MC_ADV_TYPE_CHAT;
        addc[35] = 0u; /* 0-hop direct */
        memcpy(addc + 100u, "Peer", 5u);
        t20_comp_cmd(addc, 105u, frame_out, sizeof(frame_out));
    }
    comp_cmd("set cad on");
    comp_cmd("set af 1");
    TestTxOps ops21 = { t20_duty_cb, t19_cad_cb, t21_tx_capture_cb, NULL, NULL, NULL };
    g_t20_duty_force_wait = 0u;
    g_t19_tx_calls = 0u; g_t19_tx_rc = 0u;
    g_t19_cad_calls = 0u; g_t19_cad_busy_left = 2u;
    g_t21_tx_cap_cnt = 0u;

    /* A delayed self-advert prepared before opting out must not reach radio_tx. */
    comp_cmd("set advert.loc share");
    const u8 self_adv[] = { CMD_SEND_SELF_ADVERT, 1u };
    t20_comp_cmd(self_adv, sizeof(self_adv), frame_out, sizeof(frame_out));
    expect_cond("privacy: self-advert enqueued while opted in",
                mc_comp_txq_capture_pending(g_comp_txq, t_node_c, g_comp_tx_pkt) == 1u, "queued");
    const u8 phone_none[] = { CMD_SET_OTHER_PARAMS, 0u, 0u, ADVERT_LOC_NONE };
    t20_comp_cmd(phone_none, sizeof(phone_none), frame_out, sizeof(frame_out));
    expect_cond("privacy: phone opt-out suppresses already queued own location",
                mc_comp_txq_poll(g_comp_txq, t_node_c, 990u, t_duty, &ops21, g_comp_tx_pkt) == 0u &&
                g_t19_cad_calls == 0u && g_t21_tx_cap_cnt == 0u, "never_sent");
    n = comp_cmd("get advert.loc");
    expect_eq("privacy: CLI sees phone opt-out", t_resp, n, "> none");

    /* DM #1 (shorter text) -> deferred by busy CAD */
    u8 dm[128];
    memset(dm, 0, sizeof(dm));
    dm[0] = CMD_SEND_TXT_MSG; dm[1] = 0u; dm[2] = 0u;
    wr_le32(dm + 3u, 1760000501u);
    memcpy(dm + 7u, t_node_r + NODE_OFF_PUB_KEY, 6u);
    memcpy(dm + 13u, "Hi", 2u);
    n = t20_comp_cmd(dm, 15u, frame_out, sizeof(frame_out));
    expect_cond("#26: DM #1 accepted", n >= 13u && frame_out[3] == RESP_CODE_SENT, "dm1_sent");
    mc_comp_txq_poll(g_comp_txq, t_node_c, 1000u, t_duty, &ops21, g_comp_tx_pkt);
    expect_cond("#26: DM #1 deferred on busy CAD", g_t19_tx_calls == 0u, "dm1_defer");

    /* Before retry expires, send DM #2 (longer text -> distinct encoded length!) */
    wr_le32(dm + 3u, 1760000502u);
    memcpy(dm + 13u, "SecondLongerMessage12345", 24u);
    n = t20_comp_cmd(dm, 37u, frame_out, sizeof(frame_out));
    expect_cond("#26: DM #2 accepted while DM #1 deferred", n >= 13u && frame_out[3] == RESP_CODE_SENT, "dm2_sent");
    mc_comp_txq_poll(g_comp_txq, t_node_c, 1010u, t_duty, &ops21, g_comp_tx_pkt);
    expect_cond("#26: neither sent during backoff", g_t19_tx_calls == 0u, "still_wait");

    /* Second CAD busy at t=1400 (past {120,240,360} ms backoff), then clear at t=1800 and t=1810 */
    mc_comp_txq_poll(g_comp_txq, t_node_c, 1400u, t_duty, &ops21, g_comp_tx_pkt);
    expect_cond("#26: still deferred on 2nd CAD busy", g_t19_tx_calls == 0u, "defer2");
    mc_comp_txq_poll(g_comp_txq, t_node_c, 1800u, t_duty, &ops21, g_comp_tx_pkt);
    mc_comp_txq_poll(g_comp_txq, t_node_c, 1810u, t_duty, &ops21, g_comp_tx_pkt);
    expect_cond("#26: both DM #1 and DM #2 transmitted in FIFO order without overwrite",
                g_t21_tx_cap_cnt == 2u && g_t21_tx_cap_lens[0] < g_t21_tx_cap_lens[1],
                "fifo_preserved");

    /* Queue full (7 data slots + 1 reserved ACK slot) -> 8th DM rejected with ERR_CODE_TABLE_FULL,
     * while an ACK still fits and bypasses deferred data. */
    g_t19_cad_busy_left = 100u;
    g_t21_tx_cap_cnt = 0u;
    g_t19_tx_calls = 0u;
    u32 ok7 = 1u;
    for (u32 qi = 0u; qi < 7u; qi++) {
        wr_le32(t_node_c + NODE_OFF_UPTIME_MS, 2000u + qi);
        wr_le32(dm + 3u, 1760000600u + qi);
        u32 tlen = 2u + qi * 16u;
        memset(dm + 13u, (int)('a' + qi), tlen);
        n = t20_comp_cmd(dm, 13u + tlen, frame_out, sizeof(frame_out));
        if (n < 13u || frame_out[3] != RESP_CODE_SENT) ok7 = 0u;
        mc_comp_txq_poll(g_comp_txq, t_node_c, 2000u + qi, t_duty, &ops21, g_comp_tx_pkt);
    }
    extern u32 mc_comp_txq_non_ack_full(const void *);
    expect_cond("queue: background producers wait when only the ACK slot is free",
                mc_comp_txq_non_ack_full(g_comp_txq) == 1u, "background_wait");
    wr_le32(dm + 3u, 1760000699u);
    n = t20_comp_cmd(dm, 15u, frame_out, sizeof(frame_out));
    expect_cond("#26: full non-ACK queue (7) rejects 8th DM with ERR_CODE_TABLE_FULL",
                ok7 == 1u && n >= 5u && frame_out[3] == RESP_CODE_ERR &&
                frame_out[4] == ERR_CODE_TABLE_FULL, "qfull_busy");
    extern u32 mc_comp_txq_push_ack(void *, const void *, u32, u32, u8);
    u8 urgent_ack[PKT_STRUCT_SIZE];
    memset(urgent_ack, 0, sizeof(urgent_ack));
    urgent_ack[PKT_OFF_HEADER] = (MC_PT_ACK << 2) | MC_ROUTE_DIRECT;
    wr_le16(urgent_ack + PKT_OFF_PAYLOAD_LEN, 4u);
    expect_cond("queue: ACK still fits when 7 data slots are full",
                mc_comp_txq_push_ack(g_comp_txq, urgent_ack, 2100u, 0u, 1u) == 1u, "ack_reserved");
    /* Drain ACK first, then all 7 DMs in FIFO order once channel clears */
    g_t19_cad_busy_left = 0u;
    mc_comp_txq_poll(g_comp_txq, t_node_c, 3000u, t_duty, &ops21, g_comp_tx_pkt);
    expect_cond("queue: ready ACK bypasses deferred data",
                g_t19_tx_calls == 1u && g_t21_tx_cap_cnt == 1u && g_t21_tx_cap_lens[0] == 6u, "ack_first");
    for (u32 qi = 0u; qi < 7u; qi++) {
        mc_comp_txq_poll(g_comp_txq, t_node_c, 3010u + qi * 10u, t_duty, &ops21, g_comp_tx_pkt);
    }
    u32 fifo7 = (g_t21_tx_cap_cnt == 8u);
    for (u32 qi = 2u; qi < 8u; qi++) {
        if (g_t21_tx_cap_lens[qi - 1u] >= g_t21_tx_cap_lens[qi]) fifo7 = 0u;
    }
    expect_cond("#26: all 7 queued DMs drain in FIFO order after reserved ACK",
                g_t19_tx_calls == 8u && fifo7 && !mc_comp_txq_non_ack_full(g_comp_txq), "drain_7_fifo");

    /* Channel text waits past 4 s on busy CAD (up to 60 s across uptime wrap) without forcing TX */
    mc_comp_txq_init(g_comp_txq);
    memset(t_duty, 0, sizeof(t_duty));
    g_t19_cad_busy_left = 10000u;
    g_t19_tx_calls = 0u;
    const u32 wrap_at = 0u - 1000u;
    u8 chtxt[16] = { CMD_SEND_CHANNEL_TXT_MSG, 0u, 0u, 0u, 0u, 0u, 0u, 'H', 'i' };
    wr_le32(chtxt + 3u, 1760000700u);
    wr_le32(t_node_c + NODE_OFF_UPTIME_MS, wrap_at);
    n = t20_comp_cmd(chtxt, 9u, frame_out, sizeof(frame_out));
    expect_cond("queue: channel text accepted", n == 4u && frame_out[3] == RESP_CODE_OK, "chtxt_ok");
    mc_comp_txq_poll(g_comp_txq, t_node_c, wrap_at, t_duty, &ops21, g_comp_tx_pkt);
    for (u32 dt = 400u; dt <= 8400u; dt += 400u)
        mc_comp_txq_poll(g_comp_txq, t_node_c, wrap_at + dt, t_duty, &ops21, g_comp_tx_pkt);
    expect_cond("queue: channel text waits beyond 8.4 s on busy CAD without forcing TX",
                g_t19_tx_calls == 0u, "chtxt_wait_8s");
    mc_comp_txq_poll(g_comp_txq, t_node_c, wrap_at + 59999u, t_duty, &ops21, g_comp_tx_pkt);
    expect_cond("queue: channel text still held at 59999 ms across wrap",
                g_t19_tx_calls == 0u, "chtxt_wait_59s");
    mc_comp_txq_poll(g_comp_txq, t_node_c, wrap_at + 60000u, t_duty, &ops21, g_comp_tx_pkt);
    g_t19_cad_busy_left = 0u;
    mc_comp_txq_poll(g_comp_txq, t_node_c, wrap_at + 60400u, t_duty, &ops21, g_comp_tx_pkt);
    expect_cond("queue: channel text expired at 60000 ms without TX",
                g_t19_tx_calls == 0u, "chtxt_expire_60s");

    /* MCEP v4 tracked TX queue (0x70 0x0A / 0x70 0x09): 7 tracked DMs wait past 8.4 s,
     * ACK bypasses them, FIFO drains to SENT, duplicates rejected, 60 s expiry across wrap,
     * and back-to-back tracked sends drain any prior NODE_FLAG_TX_PENDING cleanly. */
    mc_comp_txq_init(g_comp_txq);
    memset(t_duty, 0, sizeof(t_duty));
    g_t19_cad_busy_left = 10000u;
    g_t21_tx_cap_cnt = 0u;
    g_t19_tx_calls = 0u;
    u8 tracked[144] = { MCEP_OPCODE, MCEP_SUB_TX_QUEUE_SEND };
    u8 pollq[8] = { MCEP_OPCODE, MCEP_SUB_TX_QUEUE, 1u, 0u };
    memcpy(tracked + 6u, dm, 15u);
    u32 tok_ok = 1u;
    for (u32 qi = 0u; qi < 7u; qi++) {
        wr_le32(t_node_c + NODE_OFF_UPTIME_MS, 2000u + qi);
        wr_le32(tracked + 2u, 100u + qi);
        wr_le32(tracked + 9u, 1760000710u + qi);
        u32 tlen = 2u + qi * 16u;
        memset(tracked + 19u, (int)('0' + qi), tlen);
        n = t20_comp_cmd(tracked, 19u + tlen, frame_out, sizeof(frame_out));
        if (n != 13u || frame_out[3] != RESP_CODE_SENT) tok_ok = 0u;
        mc_comp_txq_poll(g_comp_txq, t_node_c, 2000u + qi, t_duty, &ops21, g_comp_tx_pkt);
    }
    wr_le32(tracked + 2u, 199u);
    n = t20_comp_cmd(tracked, 21u, frame_out, sizeof(frame_out));
    expect_cond("mcep txq: 7 tracked DMs accepted, 8th returns TABLE_FULL",
                tok_ok && n == 5u && frame_out[3] == RESP_CODE_ERR && frame_out[4] == ERR_CODE_TABLE_FULL,
                "tracked_qfull7");
    for (u32 tm = 2040u; tm < 10400u; tm += 40u)
        mc_comp_txq_poll(g_comp_txq, t_node_c, tm, t_duty, &ops21, g_comp_tx_pkt);
    u32 all_wait = 1u;
    for (u32 qi = 0u; qi < 7u; qi++) {
        wr_le32(pollq + 4u, 100u + qi);
        n = t20_comp_cmd(pollq, 8u, frame_out, sizeof(frame_out));
        if (n != 12u || frame_out[11] != 1u) all_wait = 0u;
    }
    expect_cond("mcep txq: all 7 tracked DMs WAITING beyond 8.4 s with 0 TX",
                all_wait && g_t19_tx_calls == 0u, "tracked_wait_84s");
    expect_cond("mcep txq: ACK fits while 7 tracked DMs wait",
                mc_comp_txq_push_ack(g_comp_txq, urgent_ack, 10400u, 0u, 1u) == 1u, "tracked_ack_slot");
    g_t19_cad_busy_left = 0u;
    mc_comp_txq_poll(g_comp_txq, t_node_c, 10400u, t_duty, &ops21, g_comp_tx_pkt);
    expect_cond("mcep txq: ACK sent before delayed tracked DMs",
                g_t19_tx_calls == 1u, "tracked_ack_first");
    for (u32 tm = 10410u; tm <= 10800u; tm += 20u)
        mc_comp_txq_poll(g_comp_txq, t_node_c, tm, t_duty, &ops21, g_comp_tx_pkt);
    u32 all_sent = 1u;
    for (u32 qi = 0u; qi < 7u; qi++) {
        wr_le32(pollq + 4u, 100u + qi);
        n = t20_comp_cmd(pollq, 8u, frame_out, sizeof(frame_out));
        if (n != 12u || frame_out[11] != 2u) all_sent = 0u;
    }
    u32 tfifo = (g_t21_tx_cap_cnt == 8u);
    for (u32 qi = 2u; qi < 8u; qi++)
        if (g_t21_tx_cap_lens[qi - 1u] >= g_t21_tx_cap_lens[qi]) tfifo = 0u;
    expect_cond("mcep txq: all 7 tracked DMs SENT in FIFO order",
                all_sent && g_t19_tx_calls == 8u && tfifo, "tracked_sent_fifo");

    /* Duplicate token rejection, uptime wrap 60s expiry, and pending-stage drain */
    mc_comp_txq_init(g_comp_txq);
    memset(t_duty, 0, sizeof(t_duty));
    g_t19_cad_busy_left = 10000u;
    g_t19_tx_calls = 0u;
    wr_le32(t_node_c + NODE_OFF_UPTIME_MS, wrap_at);
    /* Stage an uncaptured legacy DM first, then send a tracked DM without polling in between */
    wr_le32(dm + 3u, 1760000750u);
    memcpy(dm + 13u, "Hi", 2u);
    n = t20_comp_cmd(dm, 15u, frame_out, sizeof(frame_out));
    expect_cond("mcep txq: legacy DM staged before tracked send",
                n == 13u && frame_out[3] == RESP_CODE_SENT, "staged_pre");
    wr_le32(tracked + 2u, 210u);
    wr_le32(tracked + 9u, 1760000751u);
    n = t20_comp_cmd(tracked, 21u, frame_out, sizeof(frame_out));
    expect_cond("mcep txq: tracked send drains prior NODE_FLAG_TX_PENDING cleanly",
                n == 13u && frame_out[3] == RESP_CODE_SENT, "drain_staged");
    /* Clean reset for wrap expiry test */
    mc_comp_txq_init(g_comp_txq);
    g_t19_tx_calls = 0u;
    wr_le32(t_node_c + NODE_OFF_UPTIME_MS, wrap_at);
    wr_le32(tracked + 2u, 211u);
    wr_le32(tracked + 9u, 1760000752u);
    n = t20_comp_cmd(tracked, 21u, frame_out, sizeof(frame_out));
    u32 tracked_ack = (n == 13u && frame_out[3] == RESP_CODE_SENT) ? rd_le32(frame_out + 5u) : 0u;
    n = t20_comp_cmd(tracked, 21u, frame_out, sizeof(frame_out));
    expect_cond("mcep txq: duplicate token rejected",
                tracked_ack != 0u && n == 5u && frame_out[3] == RESP_CODE_ERR, "token_dup");
    extern u32 mc_comp_txq_tracked_ack_pending(const void *, u32);
    expect_cond("mcep txq: premature ACK suppressed while WAITING",
                mc_comp_txq_tracked_ack_pending(g_comp_txq, tracked_ack) == 1u, "ack_suppressed");
    mc_comp_txq_poll(g_comp_txq, t_node_c, wrap_at, t_duty, &ops21, g_comp_tx_pkt);
    mc_comp_txq_poll(g_comp_txq, t_node_c, wrap_at + 59999u, t_duty, &ops21, g_comp_tx_pkt);
    wr_le32(pollq + 4u, 211u);
    n = t20_comp_cmd(pollq, 8u, frame_out, sizeof(frame_out));
    expect_cond("mcep txq: WAITING at 59999 ms across wrap", n == 12u && frame_out[11] == 1u, "wrap_wait");
    mc_comp_txq_poll(g_comp_txq, t_node_c, wrap_at + 60000u, t_duty, &ops21, g_comp_tx_pkt);
    n = t20_comp_cmd(pollq, 8u, frame_out, sizeof(frame_out));
    expect_cond("mcep txq: EXPIRED at 60000 ms without TX",
                n == 12u && frame_out[11] == 3u && g_t19_tx_calls == 0u &&
                mc_comp_txq_tracked_ack_pending(g_comp_txq, tracked_ack) == 0u, "wrap_expiry");
    memcpy(dm + 13u, "Hi", 2u);

    /* LBT/CAD busy timeout: defer {120,240,360} ms during 4 s window, then force TX
     * at 4000 ms (matching meshcore-dev Dispatcher.cpp:289-304 & meshcore-rs mesh.rs:1087-1098). */
    mc_comp_txq_init(g_comp_txq);
    memset(t_duty, 0, sizeof(t_duty));
    g_t19_cad_busy_left = 200u;
    g_t19_tx_calls = 0u; g_t19_cad_calls = 0u;
    const u8 core_stats[] = { CMD_GET_STATS, 0u };
    t20_comp_cmd(core_stats, sizeof(core_stats), frame_out, sizeof(frame_out));
    u32 errs_before = rd_le16(frame_out + 11u);
    wr_le32(t_node_c + NODE_OFF_UPTIME_MS, 0u);
    wr_le32(dm + 3u, 1760000850u);
    n = t20_comp_cmd(dm, 15u, frame_out, sizeof(frame_out));
    expect_cond("LBT-4S: DM accepted into busy queue", n >= 13u && frame_out[3] == RESP_CODE_SENT, "cad_queued");
    u32 idle_timeout = rd_le32(frame_out + 9u);
    mc_comp_txq_poll(g_comp_txq, t_node_c, 0u, t_duty, &ops21, g_comp_tx_pkt);
    wr_le32(dm + 3u, 1760000851u);
    n = t20_comp_cmd(dm, 15u, frame_out, sizeof(frame_out));
    expect_cond("LBT-4S: queued DM advertises the full remaining CAD window",
                n >= 13u && frame_out[3] == RESP_CODE_SENT &&
                rd_le32(frame_out + 9u) >= idle_timeout + 4000u, "cad_estimate");
    for (u32 t = 400u; t < 4000u; t += 400u)
        mc_comp_txq_poll(g_comp_txq, t_node_c, t, t_duty, &ops21, g_comp_tx_pkt);
    expect_cond("LBT-4S: held before 4 s deadline", g_t19_tx_calls == 0u, "cad_held_4s");
    mc_comp_txq_poll(g_comp_txq, t_node_c, 4000u, t_duty, &ops21, g_comp_tx_pkt);
    n = t20_comp_cmd(core_stats, sizeof(core_stats), frame_out, sizeof(frame_out));
    expect_cond("LBT-4S: 4 s busy timeout increments error counter and forces TX",
                n >= 14u && frame_out[3] == RESP_CODE_STATS && frame_out[4] == 0u &&
                rd_le16(frame_out + 11u) == errs_before + 1u && g_t19_tx_calls == 1u, "cad_force_tx");
    mc_comp_txq_poll(g_comp_txq, t_node_c, 4040u, t_duty, &ops21, g_comp_tx_pkt);
    expect_cond("LBT-4S: next queued DM defers on its own busy scan",
                g_t19_tx_calls == 1u, "cad_next_defer");
    g_t19_cad_busy_left = 0u;
    mc_comp_txq_poll(g_comp_txq, t_node_c, 4500u, t_duty, &ops21, g_comp_tx_pkt);
    expect_cond("LBT-4S: next queued DM transmits once channel clears",
                g_t19_tx_calls == 2u, "cad_next_clear");

    /* Busy deferrals straddling 32-bit timer rollover must not consume duty retries or airtime. */
    mc_comp_txq_init(g_comp_txq);
    memset(t_duty, 0, sizeof(t_duty));
    g_t19_tx_calls = 0u; g_t19_cad_calls = 0u; g_t19_cad_busy_left = 3u;
    wr_le32(dm + 3u, 1760000852u);
    t20_comp_cmd(dm, 15u, frame_out, sizeof(frame_out));
    for (u32 k = 0u; k < 3u; k++)
        mc_comp_txq_poll(g_comp_txq, t_node_c, (0u - 900u) + k * 400u, t_duty, &ops21, g_comp_tx_pkt);
    u32 before_rollover = g_t19_duty_calls;
    g_t20_duty_force_wait = 3000u;
    mc_comp_txq_poll(g_comp_txq, t_node_c, 0u - 1u, t_duty, &ops21, g_comp_tx_pkt);
    expect_cond("LBT-4S: 3 CAD deferrals, no early TX at timer rollover",
                g_t19_cad_calls == 3u && g_t19_tx_calls == 0u && g_t20_last_air == 0u &&
                g_t19_duty_calls == before_rollover, "cad_wrap");
    mc_comp_txq_poll(g_comp_txq, t_node_c, 300u, t_duty, &ops21, g_comp_tx_pkt);
    g_t20_duty_force_wait = 0u;
    mc_comp_txq_poll(g_comp_txq, t_node_c, 3299u, t_duty, &ops21, g_comp_tx_pkt);
    expect_cond("LBT-4S: mixed CAD and duty defer until duty wait ends",
                g_t19_tx_calls == 0u && g_t19_cad_calls == 3u, "cad_duty_wait");
    mc_comp_txq_poll(g_comp_txq, t_node_c, 3300u, t_duty, &ops21, g_comp_tx_pkt);
    expect_cond("LBT-4S: retained DM transmits once on duty grant and fresh clear CAD",
                g_t19_tx_calls == 1u && g_t19_cad_calls == 4u && g_t20_last_air != 0u, "cad_duty_release");

    /* --- Issue #27: CAD busy does NOT consume airtime duty-cycle budget --- */
    comp_cmd("set cad on");
    comp_cmd("set af 9"); /* 10% duty cycle: cap = 360000 ms */
    memset(pkt, 0, sizeof(pkt));
    pkt[PKT_OFF_HEADER] = (u8)((MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT);
    wr_le16(pkt + PKT_OFF_PAYLOAD_LEN, 20u);
    u32 air27 = mc_radio_airtime_ms(t_node_c + NODE_OFF_RADIO, 22u);

    /* 27a: Companion mc_comp_tx_exec */
    memset(t_duty, 0, sizeof(t_duty));
    mc_dutycycle_allow_x1000(t_duty, 1000u, 350000u, 9000u); /* leave 10000ms balance */
    i32 bal_start = (i32)rd_le32(t_duty);
    g_t19_cad_busy_left = 4u; g_t19_tx_calls = 0u; g_t19_tx_rc = 0u;
    u32 wait27 = 0u;
    for (u32 k = 0u; k < 4u; k++) {
        mc_comp_tx_exec(t_node_c, pkt, 1000u, t_duty, 9000u, &ops21, &wait27);
    }
    i32 bal_after_busy = (i32)rd_le32(t_duty);
    expect_cond("#27: Companion CAD busy (4x) spends 0ms duty budget",
                g_t19_tx_calls == 0u && bal_after_busy == bal_start, "comp_cad_zero_spend");
    mc_comp_tx_exec(t_node_c, pkt, 1000u, t_duty, 9000u, &ops21, &wait27);
    i32 bal_after_tx = (i32)rd_le32(t_duty);
    expect_cond("#27: Companion single TX after CAD clear deducts airtime once",
                g_t19_tx_calls == 1u && bal_after_tx == bal_start - (i32)air27, "comp_tx_once");

    /* 27b: Repeater mc_txq_poll */
    mc_txq_init(t_txq);
    memset(t_duty, 0, sizeof(t_duty));
    mc_dutycycle_allow_x1000(t_duty, 1000u, 350000u, 9000u); /* 10000ms balance */
    bal_start = (i32)rd_le32(t_duty);
    g_t19_cad_busy_left = 3u; g_t19_tx_calls = 0u;
    mc_txq_enqueue(t_txq, t_node_r, pkt, NULL, 1000u, 0u, 0x06u, NULL);
    mc_txq_poll(t_txq, t_node_r, 1000u, t_duty, &ops21); /* busy #1 -> +{120,240,360}ms */
    mc_txq_poll(t_txq, t_node_r, 1400u, t_duty, &ops21); /* busy #2 -> +{120,240,360}ms */
    mc_txq_poll(t_txq, t_node_r, 1800u, t_duty, &ops21); /* busy #3 -> +{120,240,360}ms */
    bal_after_busy = (i32)rd_le32(t_duty);
    expect_cond("#27: Repeater CAD busy (3x) never deducts airtime budget",
                g_t19_tx_calls == 0u && bal_after_busy >= bal_start, "rptr_cad_zero_spend");
    mc_txq_poll(t_txq, t_node_r, 2200u, t_duty, &ops21); /* free -> TX once */
    bal_after_tx = (i32)rd_le32(t_duty);
    /* Elapsed 400ms from 1800 to 2200 refills 400/10 = 40ms, then deducts air27 once */
    expect_cond("#27: Repeater TX after CAD clear deducts airtime once",
                g_t19_tx_calls == 1u && bal_after_tx == bal_after_busy + 40 - (i32)air27,
                "rptr_tx_once");

    /* 27c: Exhausted duty budget still blocks TX AND skips CAD */
    mc_dutycycle_allow_x1000(t_duty, 2200u, 20000u, 9000u); /* drive balance negative */
    g_t19_cad_calls = 0u; g_t19_tx_calls = 0u; g_t19_cad_busy_left = 0u;
    u32 st_over = mc_comp_tx_exec(t_node_c, pkt, 2200u, t_duty, 9000u, &ops21, &wait27);
    expect_cond("#27: exhausted duty budget blocks TX before CAD",
                st_over == 1u && wait27 > 0u && g_t19_cad_calls == 0u && g_t19_tx_calls == 0u,
                "over_limit_blocks");

    /* 27d: Non-invasive is_receiving() gates TX even with cad=off and forces TX at 4 s */
    comp_cmd("set cad off");
    comp_cmd("set af 1");
    mc_comp_txq_init(g_comp_txq);
    memset(t_duty, 0, sizeof(t_duty));
    g_t19_cad_calls = 0u; g_t19_tx_calls = 0u;
    g_t19_rx_busy_calls = 0u; g_t19_rx_busy_left = 2u;
    mc_txq_set_rx_busy_cb(t19_rx_busy_cb);
    wr_le32(dm + 3u, 1760000860u);
    t20_comp_cmd(dm, 15u, frame_out, sizeof(frame_out));
    mc_comp_txq_poll(g_comp_txq, t_node_c, 10000u, t_duty, &ops21, g_comp_tx_pkt);
    mc_comp_txq_poll(g_comp_txq, t_node_c, 10400u, t_duty, &ops21, g_comp_tx_pkt);
    expect_cond("#27d: is_receiving() defers TX with cad=off (0 CAD calls)",
                g_t19_rx_busy_calls == 2u && g_t19_cad_calls == 0u && g_t19_tx_calls == 0u, "rx_busy_defer");
    mc_comp_txq_poll(g_comp_txq, t_node_c, 10800u, t_duty, &ops21, g_comp_tx_pkt);
    expect_cond("#27d: TX fires once is_receiving() clears (0 CAD calls)",
                g_t19_rx_busy_calls == 3u && g_t19_cad_calls == 0u && g_t19_tx_calls == 1u, "rx_busy_clear");
    /* Stuck is_receiving() forces TX at 4000 ms */
    g_t19_rx_busy_left = 50u;
    wr_le32(dm + 3u, 1760000861u);
    t20_comp_cmd(dm, 15u, frame_out, sizeof(frame_out));
    for (u32 t = 20000u; t < 24000u; t += 400u)
        mc_comp_txq_poll(g_comp_txq, t_node_c, t, t_duty, &ops21, g_comp_tx_pkt);
    expect_cond("#27d: stuck is_receiving() holds < 4 s", g_t19_tx_calls == 1u, "rx_busy_hold");
    mc_comp_txq_poll(g_comp_txq, t_node_c, 24000u, t_duty, &ops21, g_comp_tx_pkt);
    expect_cond("#27d: stuck is_receiving() forces TX at 4 s",
                g_t19_tx_calls == 2u && g_t19_cad_calls == 0u, "rx_busy_force_tx");
    mc_txq_set_rx_busy_cb(NULL);

    /* --- Issue #28: Chained tempradio A -> B -> C reverts to original A --- */
    rptr_cmd("set radio 869.618,62.5,8,5");
    /* Simulate main-loop radio reinit applying the new radio profile */
    wr_le16(t_node_r + NODE_OFF_FLAGS, rd_le16(t_node_r + NODE_OFF_FLAGS) & (u16)~NODE_FLAG_RADIO_DIRTY);
    rptr_cmd("tempradio 915.0,125.0,9,6,5"); /* B */
    mc_cli_tempradio_tick(t_node_r, 1000u);  /* arm 2s delay */
    mc_cli_tempradio_tick(t_node_r, 3000u);  /* apply B */
    expect_cond("#28: tempradio #1 applies profile B",
                rd_le32(t_node_r + NODE_OFF_RADIO + RCFG_OFF_FREQ_HZ) == 915000000u &&
                rd_le32(t_node_r + NODE_OFF_RADIO + RCFG_OFF_BW_HZ) == 125000u &&
                t_node_r[NODE_OFF_RADIO + RCFG_OFF_SF] == 9u &&
                t_node_r[NODE_OFF_RADIO + RCFG_OFF_CR] == 6u, "profile_B");

    /* While B is active, issue second tempradio C */
    rptr_cmd("tempradio 868.1,250.0,7,8,2"); /* C for 2 mins */
    mc_cli_tempradio_tick(t_node_r, 30000u); /* arm 2s delay */
    mc_cli_tempradio_tick(t_node_r, 32000u); /* apply C */
    expect_cond("#28: tempradio #2 applies profile C",
                rd_le32(t_node_r + NODE_OFF_RADIO + RCFG_OFF_FREQ_HZ) == 868100000u &&
                rd_le32(t_node_r + NODE_OFF_RADIO + RCFG_OFF_BW_HZ) == 250000u &&
                t_node_r[NODE_OFF_RADIO + RCFG_OFF_SF] == 7u &&
                t_node_r[NODE_OFF_RADIO + RCFG_OFF_CR] == 8u, "profile_C");

    /* After C expires (32000 + 2*60000 = 152000), must revert to original A, NOT B! */
    u32 rev = mc_cli_tempradio_tick(t_node_r, 152000u);
    expect_cond("#28: chained tempradio reverts to original permanent profile A",
                rev == 2u &&
                rd_le32(t_node_r + NODE_OFF_RADIO + RCFG_OFF_FREQ_HZ) == 869618000u &&
                rd_le32(t_node_r + NODE_OFF_RADIO + RCFG_OFF_BW_HZ) == 62500u &&
                t_node_r[NODE_OFF_RADIO + RCFG_OFF_SF] == 8u &&
                t_node_r[NODE_OFF_RADIO + RCFG_OFF_CR] == 5u, "reverted_to_A");

    /* --- Issue #29: Companion dutycycle & af actually control TX airtime factor --- */
    mc_comp_txq_init(g_comp_txq);
    memset(t_duty, 0, sizeof(t_duty));
    comp_cmd("set cad off");
    g_t19_cad_busy_left = 0u; g_t19_tx_calls = 0u; g_t19_tx_rc = 0u;

    comp_cmd("set dutycycle 10"); /* af = 9 */
    g_t19_last_af = 99u;
    wr_le32(dm + 3u, 1760000701u);
    t20_comp_cmd(dm, 15u, frame_out, sizeof(frame_out));
    mc_comp_txq_poll(g_comp_txq, t_node_c, 5000u, t_duty, &ops21, g_comp_tx_pkt);
    u32 af_dc10 = g_t19_last_af;

    comp_cmd("set dutycycle 80"); /* af = 0.25 */
    g_t19_last_af = 99u;
    wr_le32(dm + 3u, 1760000702u);
    t20_comp_cmd(dm, 15u, frame_out, sizeof(frame_out));
    mc_comp_txq_poll(g_comp_txq, t_node_c, 6000u, t_duty, &ops21, g_comp_tx_pkt);
    u32 af_dc80 = g_t19_last_af;

    comp_cmd("set af 4");
    g_t19_last_af = 99u;
    wr_le32(dm + 3u, 1760000703u);
    t20_comp_cmd(dm, 15u, frame_out, sizeof(frame_out));
    mc_comp_txq_poll(g_comp_txq, t_node_c, 7000u, t_duty, &ops21, g_comp_tx_pkt);
    u32 af_set4 = g_t19_last_af;

    comp_cmd("set af 0");
    g_t19_last_af = 99u;
    wr_le32(dm + 3u, 1760000704u);
    t20_comp_cmd(dm, 15u, frame_out, sizeof(frame_out));
    mc_comp_txq_poll(g_comp_txq, t_node_c, 8000u, t_duty, &ops21, g_comp_tx_pkt);
    u32 af_set0 = g_t19_last_af;

    expect_cond("#29: Companion TX uses configured dutycycle/af (9, 0.25, 4, 0)",
                af_dc10 == 9000u && af_dc80 == 250u && af_set4 == 4000u && af_set0 == 0u,
                "comp_af_applied");

    /* Companion af persistence across save/load */
    memset(g_con_flash, 0xFF, sizeof(g_con_flash));
    comp_cmd("set af 3.125");
    mc_companion_save_prefs(t_node_c, &k_con_fl, 0x00000u, g_con_scratch);
    mc_cli_prefs_reset();
    mc_companion_load_prefs(t_node_c, &k_con_fl, 0x00000u, g_con_scratch);
    expect_cond("#29: Companion af persists across flash save/load",
                mc_rptr_get_af_x1000() == 3125u, "comp_af_persist");

    /* --- Issue #30: Companion agc.reset.interval timer triggers RX restart & 0 disables --- */
    n = comp_cmd("set agc.reset.interval 12");
    expect_eq("#30: Companion set agc.reset.interval 12 OK", t_resp, n, "OK - interval rounded to 12");
    u32 last_agc = 1000u;
    g_t21_agc_calls = 0u;
    expect_cond("#30: no RX restart before 12s interval",
                mc_cli_agc_reset_tick(12999u, &last_agc, t21_agc_set_rx_cb) == 0u &&
                g_t21_agc_calls == 0u, "before_12s");
    expect_cond("#30: RX restart fires at 12s",
                mc_cli_agc_reset_tick(13000u, &last_agc, t21_agc_set_rx_cb) == 1u &&
                g_t21_agc_calls == 1u, "at_12s");
    expect_cond("#30: no RX restart before next 12s",
                mc_cli_agc_reset_tick(24999u, &last_agc, t21_agc_set_rx_cb) == 0u &&
                g_t21_agc_calls == 1u, "before_24s");
    expect_cond("#30: RX restart fires again at 24s",
                mc_cli_agc_reset_tick(25000u, &last_agc, t21_agc_set_rx_cb) == 1u &&
                g_t21_agc_calls == 2u, "at_24s");
    n = comp_cmd("set agc.reset.interval 0");
    expect_eq("#30: Companion set agc.reset.interval 0 OK", t_resp, n, "OK - interval rounded to 0");
    expect_cond("#30: interval 0 disables periodic RX restart",
                mc_cli_agc_reset_tick(37000u, &last_agc, t21_agc_set_rx_cb) == 0u &&
                mc_cli_agc_reset_tick(500000u, &last_agc, t21_agc_set_rx_cb) == 0u &&
                g_t21_agc_calls == 2u, "disabled_0");

    sec_end();
}

/* ============================================================================
 * 22. Issues #31-#32 Regression Suite (FEM RX Gain Persistence & Companion Flash Retry)
 * ============================================================================ */
static void test_sec22_issues_31_32(void) {
    sec_begin("22. Issues #31-#32 Regression Suite");
    u32 n;
    TestPersistRetry retry;

    /* --- Issue #31: set radio.fem.rxgain marks prefs_dirty directly & survives reboot --- */
    /* 31a. Direct mc_cli_radio_prefs() call sets prefs_dirty without outer CLI wrapper */
    memset(g_con_flash, 0xFF, sizeof(g_con_flash));
    mc_cli_prefs_reset();
    t_node_c[NODE_OFF_BOARD_ID] = BOARD_T096;
    g_fem_lna_en = 1u;
    memset(&retry, 0, sizeof(retry));
    /* Nothing dirty yet -> flush returns 0 */
    expect_cond("#31: clean companion prefs do not flush",
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0x00000u, g_con_scratch,
                                         1000u, &retry, t19_log_cb) == 0u, "clean_no_flush");
    n = mc_cli_radio_prefs(t_node_c, 1u, 1u, (const u8 *)"set radio.fem.rxgain off", 24u,
                           t_resp, sizeof(t_resp));
    expect_eq("#31: direct mc_cli_radio_prefs set radio.fem.rxgain off OK",
              t_resp, n, "OK - LoRa FEM RX gain off");
    expect_cond("#31: direct set radio.fem.rxgain marks prefs_dirty & flushes",
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0x00000u, g_con_scratch,
                                         1100u, &retry, t19_log_cb) == 1u, "direct_flushed");
    /* Simulate reboot: reset RAM prefs & restore boot default g_fem_lna_en=1, reload flash */
    mc_cli_prefs_reset();
    g_fem_lna_en = 1u;
    expect_cond("#31: companion flash reload succeeds",
                mc_companion_load_prefs(t_node_c, &k_con_fl, 0x00000u, g_con_scratch) == 1u,
                "reload_ok");
    n = comp_cmd("get radio.fem.rxgain");
    expect_eq("#31: T096 Companion radio.fem.rxgain persists as off after reboot",
              t_resp, n, "> off");
    expect_cond("#31: T096 Companion g_fem_lna_en restored to 0 on reboot",
                g_fem_lna_en == 0u, "lna_restored_0");

    /* 31b. Heltec V4.3 Companion solo command round-trip (off -> reboot -> on -> reboot) */
    memset(g_con_flash, 0xFF, sizeof(g_con_flash));
    mc_cli_prefs_reset();
    t_node_c[NODE_OFF_BOARD_ID] = BOARD_HELTEC_V4;
    g_fem_kind = 1u; /* KCT8103L (V4.3) */
    g_fem_lna_en = 1u;
    memset(&retry, 0, sizeof(retry));
    n = comp_cmd("set radio.fem.rxgain off");
    expect_eq("#31: V4.3 Companion set radio.fem.rxgain off OK",
              t_resp, n, "OK - LoRa FEM RX gain off");
    expect_cond("#31: V4.3 Companion solo command triggers flash save",
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0x00000u, g_con_scratch,
                                         2000u, &retry, t19_log_cb) == 1u, "v43_flushed");
    mc_cli_prefs_reset();
    g_fem_lna_en = 1u;
    mc_companion_load_prefs(t_node_c, &k_con_fl, 0x00000u, g_con_scratch);
    n = comp_cmd("get radio.fem.rxgain");
    expect_eq("#31: V4.3 Companion get radio.fem.rxgain is off after reboot",
              t_resp, n, "> off");
    expect_cond("#31: V4.3 Companion g_fem_lna_en restored to 0 on reboot",
                g_fem_lna_en == 0u, "v43_lna_0");

    /* 31c. Repeater solo command round-trip on Heltec V4.3 */
    memset(g_con_flash, 0xFF, sizeof(g_con_flash));
    mc_cli_prefs_reset();
    t_node_r[NODE_OFF_BOARD_ID] = BOARD_HELTEC_V4;
    g_fem_kind = 1u;
    g_fem_lna_en = 1u;
    memset(&retry, 0, sizeof(retry));
    /* Flush any stale dirty flags from prior tests */
    mc_repeater_flush_dirty(t_node_r, g_ps_state, &k_con_fl, 0x00000u,
                            g_con_scratch, 2500u, &retry, t19_log_cb);
    n = rptr_cmd("set radio.fem.rxgain off");
    expect_eq("#31: V4.3 Repeater set radio.fem.rxgain off OK",
              t_resp, n, "OK - LoRa FEM RX gain off");
    expect_cond("#31: V4.3 Repeater solo command triggers flash save",
                (mc_repeater_flush_dirty(t_node_r, g_ps_state, &k_con_fl, 0x00000u,
                                         g_con_scratch, 3000u, &retry, t19_log_cb) & 1u) != 0u,
                "rptr_flushed");
    mc_cli_prefs_reset();
    g_fem_lna_en = 1u;
    mc_repeater_load_mcrs_flash(t_node_r, &k_con_fl, 0x00000u, g_con_scratch);
    n = rptr_cmd("get radio.fem.rxgain");
    expect_eq("#31: V4.3 Repeater get radio.fem.rxgain is off after reboot",
              t_resp, n, "> off");
    expect_cond("#31: V4.3 Repeater g_fem_lna_en restored to 0 on reboot",
                g_fem_lna_en == 0u, "rptr_lna_0");

    /* 31d. Admin ACL persists across reboot via Blob::Acl (+0x4000/+0x5000) */
    g_rptr_admin_cnt = 0u;
    memset(g_rptr_admin_acl, 0, 16u * 40u);
    n = rptr_cmd("setperm 0102030405060708090A0B0C0D0E0F101112131415161718191A1B1C1D1E1F20 3");
    expect_eq("ACL persist: setperm admin OK", t_resp, n, "OK");
    expect_cond("ACL persist: flush saves Blob::Acl",
                (mc_repeater_flush_dirty(t_node_r, g_ps_state, &k_con_fl, 0x00000u,
                                         g_con_scratch, 3500u, &retry, t19_log_cb) & 1u) != 0u,
                "acl_flushed");
    g_rptr_admin_cnt = 0u;
    memset(g_rptr_admin_acl, 0, 16u * 40u);
    mc_repeater_load_mcrs_flash(t_node_r, &k_con_fl, 0x00000u, g_con_scratch);
    expect_cond("ACL persist: admin entry restored after reboot",
                g_rptr_admin_cnt >= 1u && g_rptr_admin_acl[0] == 0x01u &&
                g_rptr_admin_acl[31] == 0x20u && g_rptr_admin_acl[32] == 3u,
                "acl_restored");

    /* --- Issue #32: Companion flash save error preserves dirty, reports error, retries after pause --- */
    memset(g_con_flash, 0xFF, sizeof(g_con_flash));
    mc_cli_prefs_reset();
    t_node_c[NODE_OFF_BOARD_ID] = BOARD_T096;
    g_fem_lna_en = 1u;
    memset(&retry, 0, sizeof(retry));
    g_t19_log_len = 0u;
    comp_cmd("set radio.fem.rxgain off");
    comp_cmd("set af 5");
    g_cfl_fail_writes = 1u; /* first flash write fails */

    u32 cf1 = mc_companion_flush_prefs(t_node_c, &k_con_fl, 0x00000u, g_con_scratch,
                                       10000u, &retry, t19_log_cb);
    expect_cond("#32: first companion flash save fails & reports error",
                (cf1 & 2u) != 0u && retry.fail_streak == 1u &&
                retry.next_retry_ms == 12000u &&
                t_strfind((const char *)g_t19_log_buf, g_t19_log_len, "flash save failed") >= 0,
                "comp_fail1");

    u32 cf2 = mc_companion_flush_prefs(t_node_c, &k_con_fl, 0x00000u, g_con_scratch,
                                       11000u, &retry, t19_log_cb);
    expect_cond("#32: companion retry paused during backoff window",
                cf2 == 0u && retry.fail_streak == 1u, "comp_paused");

    u32 cf3 = mc_companion_flush_prefs(t_node_c, &k_con_fl, 0x00000u, g_con_scratch,
                                       12500u, &retry, t19_log_cb);
    expect_cond("#32: companion retry succeeds after backoff & clears dirty",
                (cf3 & 1u) != 0u && (cf3 & 2u) == 0u && retry.fail_streak == 0u, "comp_retry_ok");

    u32 cf4 = mc_companion_flush_prefs(t_node_c, &k_con_fl, 0x00000u, g_con_scratch,
                                       15000u, &retry, t19_log_cb);
    expect_cond("#32: subsequent companion flush is no-op once dirty cleared",
                cf4 == 0u, "comp_clean_after");

    /* Read back persisted prefs after simulated reboot */
    mc_cli_prefs_reset();
    g_fem_lna_en = 1u;
    expect_cond("#32: persisted companion prefs read back after retry",
                mc_companion_load_prefs(t_node_c, &k_con_fl, 0x00000u, g_con_scratch) == 1u,
                "comp_reload");
    n = comp_cmd("get radio.fem.rxgain");
    expect_eq("#32: radio.fem.rxgain recovered after companion retry", t_resp, n, "> off");
    expect_cond("#32: af=5 & g_fem_lna_en=0 recovered after companion retry",
                mc_rptr_get_af_x1000() == 5000u && g_fem_lna_en == 0u, "comp_vals_recovered");

    g_fem_lna_en = 1u;
    sec_end();
}

/* Mock Wi-Fi HAL for Issue #35 regression testing */
static u32 g_t23_wifi_hal_en;
static u32 g_t23_wifi_init_fail_left;
static u32 g_t23_wifi_init_calls;
static u32 g_t23_wifi_tx_calls;

void hal_wifi_read_mac(u8 *mac6) {
    mac6[0] = 0x02u; mac6[1] = 0x35u; mac6[2] = 0xAAu;
    mac6[3] = 0xBBu; mac6[4] = 0xCCu; mac6[5] = 0xDDu;
}

i32 hal_wifi_init(const u8 *mac6) {
    (void)mac6;
    if (g_t23_wifi_hal_en == 0u) return -1;
    g_t23_wifi_init_calls++;
    if (g_t23_wifi_init_fail_left > 0u) {
        g_t23_wifi_init_fail_left--;
        return -1;
    }
    return 0;
}

i32 hal_wifi_tx_raw(const u8 *frame, u32 len) {
    (void)frame; (void)len;
    if (g_t23_wifi_hal_en != 0u) g_t23_wifi_tx_calls++;
    return 0;
}

/* ============================================================================
 * SECTION 23: Issues #33 & #35 Regression
 *   - #33: Companion ACK timeout accounts for TX queue / duty-cycle delay and
 *          refreshes ACK sent_ms on actual radio TX
 *   - #35: Repeater Wi-Fi STA auto-start reports init error in status and
 *          retries with pause while wifi.enabled is on
 * ============================================================================ */
static void test_sec23_issues_33_35(void) {
    sec_begin("23. Issues #33 & #35 Regression");
    static ALIGN4 u8 frame_out[256];
    u32 n;

    init_nodes();
    mc_cli_prefs_reset();
    mc_stats_reset(t_node_c);
    mc_comp_txq_init(g_comp_txq);
    mc_ack_table_init(0);
    memset(t_duty, 0, sizeof(t_duty));

    /* --- Issue #33: Companion ACK timeout accounts for TX queue delay --- */
    wr_le32(t_node_c + NODE_OFF_RADIO + RCFG_OFF_FREQ_HZ, 869618000u);
    wr_le32(t_node_c + NODE_OFF_RADIO + RCFG_OFF_BW_HZ, 62500u);
    t_node_c[NODE_OFF_RADIO + RCFG_OFF_SF] = 8u;
    t_node_c[NODE_OFF_RADIO + RCFG_OFF_CR] = 5u;
    wr_le32(t_node_c + NODE_OFF_UPTIME_MS, 1000u);
    g_comp_contact_cnt = 0u;
    {
        u8 addc[105];
        memset(addc, 0, sizeof(addc));
        addc[0] = CMD_ADD_UPDATE_CONTACT;
        memcpy(addc + 1u, t_node_r + NODE_OFF_PUB_KEY, 32u);
        addc[33] = MC_ADV_TYPE_CHAT;
        addc[35] = 0u; /* 0-hop direct */
        memcpy(addc + 100u, "Peer33", 7u);
        t20_comp_cmd(addc, 105u, frame_out, sizeof(frame_out));
    }
    comp_cmd("set cad off");
    comp_cmd("set af 9");

    u8 sendm[32];
    memset(sendm, 0, sizeof(sendm));
    sendm[0] = CMD_SEND_TXT_MSG;
    sendm[1] = 0u;
    sendm[2] = 0u;
    wr_le32(sendm + 3u, 1760000800u);
    memcpy(sendm + 7u, t_node_r + NODE_OFF_PUB_KEY, 6u);
    memcpy(sendm + 13u, "IdleDM", 6u);
    n = t20_comp_cmd(sendm, 19u, frame_out, sizeof(frame_out));
    u32 to_idle = (n >= 13u && frame_out[3] == RESP_CODE_SENT) ? rd_le32(frame_out + 9u) : 0u;
    expect_cond("#33: baseline idle 0-hop ACK timeout computed",
                to_idle > 500u && to_idle < 4000u, "to_idle");

    /* 33a: Deplete duty cycle so packet is delayed in queue LONGER than to_idle (~6000ms) */
    mc_comp_txq_init(g_comp_txq);
    mc_ack_table_init(0);
    memset(t_duty, 0, sizeof(t_duty));
    /* Cap for af=9 is 360000ms; consume 360600ms -> balance = -600ms, min_credit = 1ms -> wait = 6010ms */
    mc_dutycycle_allow_x1000(t_duty, 1000u, 360600u, 9000u);
    mc_comp_txq_bind_duty(g_comp_txq, t_duty);

    TestTxOps ops33 = { t20_duty_cb, t19_cad_cb, t21_tx_capture_cb, NULL, NULL, NULL };
    g_t20_duty_force_wait = 0u;
    g_t19_tx_calls = 0u; g_t19_tx_rc = 0u;
    g_t19_cad_calls = 0u; g_t19_cad_busy_left = 0u;
    g_t21_tx_cap_cnt = 0u;

    wr_le32(t_node_c + NODE_OFF_UPTIME_MS, 1000u);
    u32 dw_exp = mc_comp_txq_est_wait_ms(g_comp_txq, t_node_c, 1000u);
    wr_le32(sendm + 3u, 1760000801u);
    memcpy(sendm + 13u, "WaitDM", 6u);
    n = t20_comp_cmd(sendm, 19u, frame_out, sizeof(frame_out));
    u32 ack_crc1 = (n >= 13u && frame_out[3] == RESP_CODE_SENT) ? rd_le32(frame_out + 5u) : 0u;
    u32 to_delayed = (n >= 13u && frame_out[3] == RESP_CODE_SENT) ? rd_le32(frame_out + 9u) : 0u;
    expect_cond("#33: RESP_CODE_SENT timeout includes duty-cycle queue wait (> base + 6000ms)",
                ack_crc1 != 0u && dw_exp >= 6000u && to_delayed >= to_idle + dw_exp, "to_includes_duty_wait");

    /* Enqueue and poll at t=1000 and after to_idle has already elapsed (t=1000+to_idle+500) */
    mc_comp_txq_poll(g_comp_txq, t_node_c, 1000u, t_duty, &ops33, g_comp_tx_pkt);
    u32 t_mid = 1000u + to_idle + 500u;
    mc_comp_txq_poll(g_comp_txq, t_node_c, t_mid, t_duty, &ops33, g_comp_tx_pkt);
    expect_cond("#33: packet still queued past original to_idle, client timer NOT expired",
                g_t21_tx_cap_cnt == 0u && t_mid < 1000u + to_delayed, "not_expired_before_tx");

    /* Once duty wait clears at t=1000+dw_exp+50, packet transmits well before client timeout */
    u32 t_tx1 = 1000u + dw_exp + 50u;
    u32 sent1 = mc_comp_txq_poll(g_comp_txq, t_node_c, t_tx1, t_duty, &ops33, g_comp_tx_pkt);
    expect_cond("#33: packet transmits after duty wait with full ACK window remaining",
                sent1 == 1u && g_t21_tx_cap_cnt == 1u && (1000u + to_delayed) >= (t_tx1 + to_idle - 100u),
                "tx_within_window");

    /* Verify ACK table sent_ms was refreshed to actual TX time (t_tx1=7050, not enqueue t=1000) */
    u32 ack_sent_ms = 0u;
    u8 ack_pub[32];
    u32 ack_matched = mc_ack_table_match(0, ack_crc1, &ack_sent_ms, ack_pub);
    expect_cond("#33: ACK table sent_ms refreshed on actual TX (real radio RTT, not queue time)",
                ack_matched == 1u && ack_sent_ms == t_tx1, "ack_sent_ms_refreshed");

    /* 33b: Second DM queued behind a deferred DM #1 accounts for DM #1 deferral + airtime */
    mc_comp_txq_init(g_comp_txq);
    memset(t_duty, 0, sizeof(t_duty));
    g_t21_tx_cap_cnt = 0u;
    g_t20_duty_force_wait = 5000u; /* force DM #1 to defer by 5000ms (> to_idle) */
    wr_le32(t_node_c + NODE_OFF_UPTIME_MS, 20000u);
    wr_le32(sendm + 3u, 1760000802u);
    memcpy(sendm + 13u, "First1", 6u);
    t20_comp_cmd(sendm, 19u, frame_out, sizeof(frame_out));
    mc_comp_txq_poll(g_comp_txq, t_node_c, 20000u, t_duty, &ops33, g_comp_tx_pkt); /* deferred until 25000 */
    expect_cond("#33: DM #1 deferred in TX queue", g_t21_tx_cap_cnt == 0u, "dm1_deferred");

    /* Now enqueue DM #2 while DM #1 is waiting until 25000ms */
    g_t20_duty_force_wait = 0u;
    wr_le32(t_node_c + NODE_OFF_UPTIME_MS, 20100u);
    wr_le32(sendm + 3u, 1760000803u);
    memcpy(sendm + 13u, "Secnd2", 6u);
    n = t20_comp_cmd(sendm, 19u, frame_out, sizeof(frame_out));
    u32 to_dm2 = (n >= 13u && frame_out[3] == RESP_CODE_SENT) ? rd_le32(frame_out + 9u) : 0u;
    expect_cond("#33: DM #2 timeout includes DM #1 queue wait + airtime (> to_idle + 4900ms)",
                to_dm2 > to_idle + 4900u, "dm2_includes_qwait");
    mc_comp_txq_capture_pending(g_comp_txq, t_node_c, g_comp_tx_pkt);
    /* Drain DM #1 then DM #2 at t=25000 / t=25050 */
    mc_comp_txq_poll(g_comp_txq, t_node_c, 25000u, t_duty, &ops33, g_comp_tx_pkt);
    u32 sent2 = mc_comp_txq_poll(g_comp_txq, t_node_c, 25050u, t_duty, &ops33, g_comp_tx_pkt);
    expect_cond("#33: DM #2 transmits at t=25050 well before client timeout",
                sent2 == 1u && g_t21_tx_cap_cnt == 2u && 25050u + to_idle <= 20100u + to_dm2,
                "dm2_tx_before_timeout");

    /* 33c: MCRS peer-data SUB_SEND_PEER_DATA uses the same dynamic packet +
     * queue/duty timeout, and refreshes ACK sent_ms on actual radio TX. */
    {
        u8 pcmd[32];
        memset(pcmd, 0, sizeof(pcmd));
        pcmd[0] = MCEP_OPCODE;
        pcmd[1] = MCEP_SUB_SEND_PEER_DATA;
        pcmd[2] = 1u;
        wr_le32(pcmd + 3u, 1760000804u);
        memcpy(pcmd + 7u, t_node_r + NODE_OFF_PUB_KEY, 6u);
        pcmd[13] = 0xEFu;
        pcmd[14] = 0xBEu;
        memcpy(pcmd + 15u, "Peer", 4u);

        mc_comp_txq_init(g_comp_txq);
        mc_ack_table_init(0);
        memset(t_duty, 0, sizeof(t_duty));
        mc_comp_txq_bind_duty(g_comp_txq, t_duty);
        g_t20_duty_force_wait = 0u;
        g_t21_tx_cap_cnt = 0u;
        wr_le32(t_node_c + NODE_OFF_UPTIME_MS, 30000u);
        n = t20_comp_cmd(pcmd, 19u, frame_out, sizeof(frame_out));
        u32 peer_ack = (n >= 14u && frame_out[3] == MCEP_OPCODE &&
                        frame_out[4] == MCEP_SUB_SEND_PEER_DATA) ? rd_le32(frame_out + 6u) : 0u;
        u32 to_peer = (n >= 14u) ? rd_le32(frame_out + 10u) : 0u;
        u32 peer_base = mc_radio_est_timeout_ms(t_node_c + NODE_OFF_RADIO, g_comp_tx_pkt);
        u32 peer_wait_idle = mc_comp_txq_est_wait_ms(g_comp_txq, t_node_c, 30000u);
        expect_cond("#33: peer-data ACK timeout uses dynamic packet estimate (not hardcoded 4000)",
                    peer_ack != 0u && to_peer == peer_base + peer_wait_idle && to_peer != 4000u,
                    "peer_dynamic_timeout");

        /* Deplete duty cycle so peer-data packet is deferred in the queue. */
        (void)mc_comp_txq_capture_pending(g_comp_txq, t_node_c, g_comp_tx_pkt);
        mc_comp_txq_init(g_comp_txq);
        mc_ack_table_init(0);
        memset(t_duty, 0, sizeof(t_duty));
        mc_dutycycle_allow_x1000(t_duty, 1000u, 360600u, 9000u);
        mc_comp_txq_bind_duty(g_comp_txq, t_duty);
        g_t20_duty_force_wait = 0u;
        g_t19_tx_calls = 0u; g_t19_tx_rc = 0u;
        g_t19_cad_calls = 0u; g_t19_cad_busy_left = 0u;
        g_t21_tx_cap_cnt = 0u;
        wr_le32(t_node_c + NODE_OFF_UPTIME_MS, 1000u);
        u32 peer_dw = mc_comp_txq_est_wait_ms(g_comp_txq, t_node_c, 1000u);
        wr_le32(pcmd + 3u, 1760000805u);
        n = t20_comp_cmd(pcmd, 19u, frame_out, sizeof(frame_out));
        u32 peer_ack2 = (n >= 14u && frame_out[3] == MCEP_OPCODE &&
                         frame_out[4] == MCEP_SUB_SEND_PEER_DATA) ? rd_le32(frame_out + 6u) : 0u;
        u32 to_peer2 = (n >= 14u) ? rd_le32(frame_out + 10u) : 0u;
        u32 peer_base2 = mc_radio_est_timeout_ms(t_node_c + NODE_OFF_RADIO, g_comp_tx_pkt);
        expect_cond("#33: peer-data ACK timeout includes duty-cycle queue wait (> base + 6000ms)",
                    peer_ack2 != 0u && peer_dw >= 6000u &&
                    to_peer2 == peer_base2 + peer_dw, "peer_includes_duty_wait");

        mc_comp_txq_poll(g_comp_txq, t_node_c, 1000u, t_duty, &ops33, g_comp_tx_pkt);
        u32 peer_mid = 1000u + peer_dw - 500u;
        mc_comp_txq_poll(g_comp_txq, t_node_c, peer_mid, t_duty, &ops33, g_comp_tx_pkt);
        expect_cond("#33: peer-data packet still queued during duty wait",
                    g_t21_tx_cap_cnt == 0u && peer_mid < 1000u + peer_dw, "peer_not_tx_early");
        u32 peer_tx = 1000u + peer_dw + 50u;
        u32 peer_sent = mc_comp_txq_poll(g_comp_txq, t_node_c, peer_tx, t_duty, &ops33, g_comp_tx_pkt);
        u32 peer_sent_ms = 0u;
        u8 peer_pub32[32];
        u32 peer_matched = mc_ack_table_match(0, peer_ack2, &peer_sent_ms, peer_pub32);
        expect_cond("#33: peer-data ACK sent_ms refreshed on actual TX (real radio RTT, not queue time)",
                    peer_sent == 1u && g_t21_tx_cap_cnt == 1u &&
                    peer_matched == 1u && peer_sent_ms == peer_tx, "peer_ack_sent_ms_refreshed");
    }

    /* --- Issue #35: Repeater Wi-Fi autostart retries after init error & reports in status --- */
    {
        u8 wout[160];
        mc_wifi_rt_stop();
        rptr_cmd("set wifi.ssid RetryAP");
        rptr_cmd("set wifi.pwd Secret123");
        rptr_cmd("set wifi.enabled on");

        g_t23_wifi_hal_en = 1u;
        g_t23_wifi_init_fail_left = 1u; /* first hal_wifi_init() fails, second succeeds */
        g_t23_wifi_init_calls = 0u;
        g_t23_wifi_tx_calls = 0u;
        u32 wifi_auto = 0u;

        /* First attempt at t=2000ms fails */
        u32 r1 = mc_wifi_autostart_tick(2000u, &wifi_auto, mc_wifi_rt_start_sta);
        expect_cond("#35: first Wi-Fi init failure schedules retry instead of locking out",
                    r1 == 0u && wifi_auto > 1u &&
                    g_t23_wifi_init_calls == 1u && g_t23_wifi_tx_calls == 0u &&
                    mc_wifi_rt_get_init_err() != 0 && mc_wifi_rt_get_init_fails() == 1u,
                    "wifi_fail1_retry_sched");

        /* Status commands report the init error */
        n = rptr_cmd("get wifi.status");
        expect_cond("#35: repeater get wifi.status reports init_error",
                    t_strfind((const char *)t_resp, n, "status:init_error") >= 0, "rptr_wifi_err_status");
        n = comp_cmd("get wifi.status");
        expect_cond("#35: companion get wifi.status reports init failed error",
                    t_strfind((const char *)t_resp, n, "error (init failed)") >= 0, "comp_wifi_err_status");
#if !defined(ARCH_ARM)
        u32 wn = mc_wifi_rt_cli((const u8 *)"wifi status", 11u, 3000u, wout, sizeof(wout));
        expect_cond("#35: wifi status includes err & fails counters",
                    t_strfind((const char *)wout, wn, "err=-1") >= 0 &&
                    t_strfind((const char *)wout, wn, "fails=1") >= 0, "wifi_status_err");
#else
        (void)wout;
#endif

        /* During retry pause (<12000ms), no second attempt yet */
        u32 r2 = mc_wifi_autostart_tick(6000u, &wifi_auto, mc_wifi_rt_start_sta);
        u32 r3 = mc_wifi_autostart_tick(11999u, &wifi_auto, mc_wifi_rt_start_sta);
        expect_cond("#35: retry respects backoff pause before 12000ms",
                    r2 == 0u && r3 == 0u && g_t23_wifi_init_calls == 1u, "wifi_retry_paused");

        /* After pause (t=12000ms, well within 120s), retry succeeds and starts scanning! */
        u32 r4 = mc_wifi_autostart_tick(12000u, &wifi_auto, mc_wifi_rt_start_sta);
        expect_cond("#35: second attempt succeeds after pause and sends scan probe",
                    r4 == 1u && wifi_auto == 1u &&
                    g_t23_wifi_init_calls == 2u && g_t23_wifi_tx_calls >= 1u &&
                    mc_wifi_rt_get_init_err() == 0, "wifi_retry_ok_scans");
        n = rptr_cmd("get wifi.status");
        expect_cond("#35: repeater get wifi.status clears init_error once started",
                    t_strfind((const char *)t_resp, n, "status:disconnected") >= 0, "rptr_wifi_err_cleared");

        /* Once started, further ticks do not re-init */
        u32 r5 = mc_wifi_autostart_tick(30000u, &wifi_auto, mc_wifi_rt_start_sta);
        expect_cond("#35: no redundant init after successful start",
                    r5 == 0u && g_t23_wifi_init_calls == 2u, "wifi_started_once");

        /* Disabling Wi-Fi stops retries after an init error */
        mc_wifi_rt_stop();
        wifi_auto = 0u;
        g_t23_wifi_init_fail_left = 2u;
        mc_wifi_autostart_tick(2000u, &wifi_auto, mc_wifi_rt_start_sta);
        rptr_cmd("set wifi.enabled off");
        u32 calls_before_off = g_t23_wifi_init_calls;
        u32 r6 = mc_wifi_autostart_tick(20000u, &wifi_auto, mc_wifi_rt_start_sta);
        expect_cond("#35: disabling wifi.enabled stops pending retries",
                    r6 == 0u && g_t23_wifi_init_calls == calls_before_off, "wifi_off_stops_retry");

        /* Issue #71: Persist repeater Wi-Fi power-save (`wifi ps 0|1` & `get/set wifi.ps`),
         * survive STA restart & reboot, show `ps=0|1` in `wifi status`, and default to ON
         * when loading legacy prefs without `wifi_ps=`. */
        {
            extern u32 g_rptr_wifi_ps;
            memset(g_con_flash, 0xFF, sizeof(g_con_flash));
            static const char k_old_cfg[] = "name=OldR\nwifi_ssid=LegacyNet\nwifi_enabled=1\n";
            expect_cond("#71: seed legacy prefs without wifi_ps",
                        mc_storage_save_pair_safe(&k_con_fl, 0x2000u, 0x3000u,
                                                  (const u8 *)k_old_cfg, (u32)strlen(k_old_cfg)) == 1u, "seed");
            g_rptr_wifi_ps = 0u; /* dirty RAM before load */
            mc_repeater_load_mcrs_flash(t_node_r, &k_con_fl, 0u, g_con_scratch);
            n = rptr_cmd("get wifi.ps");
            expect_eq("#71: legacy config defaults wifi.ps -> on", t_resp, n, "> on");
            n = rptr_cmd("get wifi.ssid");
            expect_eq("#71: legacy config preserves wifi.ssid", t_resp, n, "> LegacyNet");

            /* Disable via `set wifi.ps off` -> persists across reboot & STA restart */
            n = rptr_cmd("set wifi.ps off");
            expect_eq("#71: set wifi.ps off", t_resp, n, "OK - wifi.ps off");
            expect_cond("#71: save prefs with wifi_ps=0",
                        mc_repeater_save_prefs(t_node_r, &k_con_fl, 0u, g_con_scratch) == 1u, "save0");
            g_rptr_wifi_ps = 1u; /* simulate reboot */
            mc_repeater_load_mcrs_flash(t_node_r, &k_con_fl, 0u, g_con_scratch);
            n = rptr_cmd("get wifi.ps");
            expect_eq("#71: wifi.ps stays off after reboot", t_resp, n, "> off");
#if !defined(ARCH_ARM)
            g_t23_wifi_init_fail_left = 0u;
            mc_wifi_rt_start_sta((const u8 *)"LegacyNet", 9u, (const u8 *)"", 0u);
            wn = mc_wifi_rt_cli((const u8 *)"wifi status", 11u, 3000u, wout, sizeof(wout));
            expect_cond("#71: wifi status reports ps=0 after STA restart",
                        t_strfind((const char *)wout, wn, " ps=0") >= 0, "ps0_sta");
            /* Re-enable via `wifi ps 1` CLI -> persists across reboot & STA restart */
            wn = mc_wifi_rt_cli((const u8 *)"wifi ps 1", 9u, 3100u, wout, sizeof(wout));
            expect_eq("#71: wifi ps 1 ok", wout, wn, "OK WIFI PS ON");
            expect_cond("#71: save prefs with wifi_ps=1",
                        mc_repeater_save_prefs(t_node_r, &k_con_fl, 0u, g_con_scratch) == 1u, "save1");
            g_rptr_wifi_ps = 0u;
            mc_repeater_load_mcrs_flash(t_node_r, &k_con_fl, 0u, g_con_scratch);
            mc_wifi_rt_start_sta((const u8 *)"LegacyNet", 9u, (const u8 *)"", 0u);
            wn = mc_wifi_rt_cli((const u8 *)"wifi status", 11u, 3200u, wout, sizeof(wout));
            expect_cond("#71: wifi status reports ps=1 after reboot + STA restart",
                        t_strfind((const char *)wout, wn, " ps=1") >= 0, "ps1_sta");
#endif
        }

        /* Issues #86 & #56: Screen auto-timeout (default 15s, 5..300s) & favorite home screen CLI + flash */
        {
            memset(g_con_flash, 0xFF, sizeof(g_con_flash));
            mc_cli_prefs_reset();
            n = rptr_cmd("get screen.timeout");
            expect_eq("#86: rptr default screen.timeout -> 15", t_resp, n, "> 15");
            n = rptr_cmd("set screen.timeout 12");
            expect_eq("#86: rptr set screen.timeout 12", t_resp, n, "OK");
            n = rptr_cmd("set screen.timeout 2");
            expect_pfx("#86: rptr rejects timeout < 5", t_resp, n, "Err");
            n = rptr_cmd("get screen.home");
            expect_eq("#56: rptr default screen.home -> 0 (home)", t_resp, n, "> 0 (home)");
            n = rptr_cmd("set screen.home archive");
            expect_eq("#56: rptr set screen.home archive", t_resp, n, "OK");
            n = rptr_cmd("get screen.home");
            expect_eq("#56: rptr get screen.home -> 5 (archive)", t_resp, n, "> 5 (archive)");
            n = rptr_cmd("set screen.home radio");
            expect_eq("#56: rptr set screen.home radio", t_resp, n, "OK");
            n = rptr_cmd("get screen.home");
            expect_eq("#56: rptr get screen.home -> 3 (radio)", t_resp, n, "> 3 (radio)");
            expect_cond("#86/#56: rptr save prefs",
                        mc_repeater_save_prefs(t_node_r, &k_con_fl, 0u, g_con_scratch) == 1u, "rptr_save");
            mc_cli_prefs_reset();
            mc_repeater_load_mcrs_flash(t_node_r, &k_con_fl, 0u, g_con_scratch);
            n = rptr_cmd("get screen.timeout");
            expect_eq("#86: rptr screen.timeout persists across reboot", t_resp, n, "> 12");
            n = rptr_cmd("get screen.home");
            expect_eq("#56: rptr screen.home persists across reboot", t_resp, n, "> 3 (radio)");

            /* Companion CLI + flash persistence */
            memset(g_con_flash, 0xFF, sizeof(g_con_flash));
            mc_cli_prefs_reset();
            n = comp_cmd("get screen.timeout");
            expect_eq("#86: comp default screen.timeout -> 15", t_resp, n, "> 15");
            n = comp_cmd("set screen.timeout 10");
            expect_eq("#86: comp set screen.timeout 10", t_resp, n, "OK");
            n = comp_cmd("set screen.home msgs");
            expect_eq("#56: comp set screen.home msgs", t_resp, n, "OK");
            n = comp_cmd("get screen.home");
            expect_eq("#56: comp get screen.home -> 1 (msgs)", t_resp, n, "> 1 (msgs)");
            expect_cond("#86/#56: comp save prefs",
                        mc_companion_save_prefs(t_node_c, &k_con_fl, 0x2000u, g_con_scratch) == 1u, "comp_save");
            mc_cli_prefs_reset();
            mc_companion_load_prefs(t_node_c, &k_con_fl, 0x2000u, g_con_scratch);
            n = comp_cmd("get screen.timeout");
            expect_eq("#86: comp screen.timeout persists across reboot", t_resp, n, "> 10");
            n = comp_cmd("get screen.home");
            expect_eq("#56: comp screen.home persists across reboot", t_resp, n, "> 1 (msgs)");
            mc_cli_prefs_reset();
        }

        mc_wifi_rt_stop();
        g_t23_wifi_hal_en = 0u;
    }

    mc_comp_txq_init(g_comp_txq);
    sec_end();
}

static u32 g_t24_led_on_calls;
static u32 g_t24_led_off_calls;

static void t24_led_cb(u32 on) {
    if (on) g_t24_led_on_calls++;
    else    g_t24_led_off_calls++;
}

static void test_sec24_led_off_tx(void) {
    sec_begin("24. TX LED Honoring set led off (Repeater + Companion)");
    static ALIGN4 u8 pkt[PKT_STRUCT_SIZE];
    static u8 fin[32];
    static u8 fout[256];

    init_nodes();
    mc_cli_prefs_reset();
    mc_txq_init(t_txq);
    memset(t_duty, 0, sizeof(t_duty));
    memset(pkt, 0, sizeof(pkt));
    pkt[PKT_OFF_HEADER] = (u8)((MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT);
    wr_le16(pkt + PKT_OFF_PAYLOAD_LEN, 12u);
    pkt[PKT_OFF_PAYLOAD] = 0x55u;

    TestTxOps ops = { NULL, NULL, t19_tx_cb, NULL, t24_led_cb, NULL };
    g_t19_tx_rc = 0u;

    /* 1. Repeater TX queue: led on -> led_set(1) called; set led off -> led_set(1) NOT called */
    rptr_cmd("set led on");
    g_t19_tx_calls = 0u; g_t24_led_on_calls = 0u; g_t24_led_off_calls = 0u;
    mc_txq_enqueue(t_txq, t_node_r, pkt, NULL, 1000u, 0u, 0u, NULL);
    mc_txq_poll(t_txq, t_node_r, 1000u, t_duty, &ops);
    expect_cond("led: repeater TX lights LED when led=on",
                g_t19_tx_calls == 1u && g_t24_led_on_calls == 1u && g_t24_led_off_calls == 1u,
                "rptr_led_on");

    rptr_cmd("set led off");
    g_t19_tx_calls = 0u; g_t24_led_on_calls = 0u; g_t24_led_off_calls = 0u;
    mc_txq_enqueue(t_txq, t_node_r, pkt, NULL, 2000u, 0u, 0u, NULL);
    mc_txq_poll(t_txq, t_node_r, 2000u, t_duty, &ops);
    expect_cond("led: repeater TX suppresses LED when set led off",
                g_t19_tx_calls == 1u && g_t24_led_on_calls == 0u,
                "rptr_led_off");

    /* 2. Companion TX: led on -> led_set(1) called; set led off -> led_set(1) NOT called */
    comp_cmd("set led on");
    g_t19_tx_calls = 0u; g_t24_led_on_calls = 0u; g_t24_led_off_calls = 0u;
    u32 wait_out = 0u;
    u32 cst = mc_comp_tx_exec(t_node_c, pkt, 3000u, t_duty, 1000u, &ops, &wait_out);
    expect_cond("led: companion TX lights LED when led=on",
                cst == 0u && g_t19_tx_calls == 1u && g_t24_led_on_calls == 1u && g_t24_led_off_calls == 1u,
                "comp_led_on");

    comp_cmd("set led off");
    g_t19_tx_calls = 0u; g_t24_led_on_calls = 0u; g_t24_led_off_calls = 0u;
    cst = mc_comp_tx_exec(t_node_c, pkt, 4000u, t_duty, 1000u, &ops, &wait_out);
    expect_cond("led: companion TX suppresses LED when set led off",
                cst == 0u && g_t19_tx_calls == 1u && g_t24_led_on_calls == 0u,
                "comp_led_off");

    /* 3. Companion CMD_SET_CUSTOM_VAR led:0 syncs NODE_FLAG_LED_OFF, marks dirty, and persists */
    comp_cmd("set led on");
    fin[0] = CMD_SET_CUSTOM_VAR;
    memcpy(fin + 1u, "led:0", 5u);
    u32 fn = t20_comp_cmd(fin, 6u, fout, sizeof(fout));
    u32 n = comp_cmd("get led");
    expect_cond("led: CMD_SET_CUSTOM_VAR led:0 syncs get led -> off",
                fn > 0u && (rd_le16(t_node_c + NODE_OFF_FLAGS) & NODE_FLAG_LED_OFF) != 0u &&
                n == 5u && memcmp(t_resp, "> off", 5u) == 0,
                "cvar_led0_sync");

    g_t19_tx_calls = 0u; g_t24_led_on_calls = 0u;
    cst = mc_comp_tx_exec(t_node_c, pkt, 5000u, t_duty, 1000u, &ops, &wait_out);
    expect_cond("led: companion TX suppresses LED after CMD_SET_CUSTOM_VAR led:0",
                cst == 0u && g_t19_tx_calls == 1u && g_t24_led_on_calls == 0u,
                "cvar_led0_tx");

    mc_companion_save_prefs(t_node_c, &k_con_fl, 0x00000u, g_con_scratch);
    comp_cmd("set led on");
    mc_companion_load_prefs(t_node_c, &k_con_fl, 0x00000u, g_con_scratch);
    fin[0] = CMD_GET_CUSTOM_VARS;
    fn = t20_comp_cmd(fin, 1u, fout, sizeof(fout));
    n = comp_cmd("get led");
    expect_cond("led: companion load_prefs restores both get led -> off and custom_var led:0",
                fn > 4u && fout[3] == RESP_CODE_CUSTOM_VARS &&
                t_strfind((const char *)(fout + 4u), fn - 4u, "led:0") >= 0 &&
                n == 5u && memcmp(t_resp, "> off", 5u) == 0,
                "comp_led_persist_sync");

    sec_end();
}

static void test_sec26_binary_radio_persistence(void) {
    sec_begin("26. Companion binary radio persistence");
    u8 data[11] = { CMD_SET_RADIO_PARAMS };
    u8 resp[32];
    u8 *radio = t_node_c + NODE_OFF_RADIO;
    TestPersistRetry retry;
    memset(&retry, 0, sizeof(retry));
    memset(g_con_flash, 0xFF, sizeof(g_con_flash));
    mc_cli_prefs_reset();
    wr_le32(radio + RCFG_OFF_FREQ_HZ, 869618000u);
    wr_le32(radio + RCFG_OFF_BW_HZ, 62500u);
    radio[RCFG_OFF_SF] = 8u;
    radio[RCFG_OFF_CR] = 5u;
    radio[RCFG_OFF_TX_POWER] = 10u;
    wr_le32(data + 1u, 868731u);
    wr_le32(data + 5u, 62500u);
    data[9] = 4u;
    data[10] = 7u;
    t20_comp_cmd(data, sizeof(data), resp, sizeof(resp));
    expect_cond("radio: rejected parameters do not dirty prefs",
                rd_le32(radio + RCFG_OFF_FREQ_HZ) == 869618000u &&
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 900u, &retry, NULL) == 0u,
                "radio_reject_clean");
    /* [M1] Binary CMD_SET_RADIO_PARAMS rejects >960 MHz on SX1262 without dirtying, allows 2.4 GHz on LR2021 */
    {
        u8 saved_cbid = t_node_c[NODE_OFF_BOARD_ID];
        t_node_c[NODE_OFF_BOARD_ID] = BOARD_HELTEC_V4;
        wr_le32(data + 1u, 960001u);
        wr_le32(data + 5u, 62500u);
        data[9] = 8u; data[10] = 5u;
        u32 rn = t20_comp_cmd(data, sizeof(data), resp, sizeof(resp));
        expect_cond("[M1] binary SET_RADIO_PARAMS rejects 960.001 MHz on SX1262",
                    rn == 5u && resp[3] == RESP_CODE_ERR && resp[4] == ERR_CODE_ILLEGAL_ARG &&
                    rd_le32(radio + RCFG_OFF_FREQ_HZ) == 869618000u &&
                    mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 910u, &retry, NULL) == 0u,
                    "m1_bin_sx1262_rej");
        t_node_c[NODE_OFF_BOARD_ID] = BOARD_XIAO_C6;
        wr_le32(data + 1u, 2400000u);
        wr_le32(data + 5u, 250000u);
        rn = t20_comp_cmd(data, sizeof(data), resp, sizeof(resp));
        expect_cond("[M1] binary SET_RADIO_PARAMS accepts 2400 MHz on LR2021",
                    rn == 4u && resp[3] == RESP_CODE_OK &&
                    rd_le32(radio + RCFG_OFF_FREQ_HZ) == 2400000000u, "m1_bin_lr2021_ok");
        wr_le32(data + 1u, 2500001u);
        rn = t20_comp_cmd(data, sizeof(data), resp, sizeof(resp));
        expect_cond("[M1] binary SET_RADIO_PARAMS rejects >2500 MHz on LR2021",
                    rn == 5u && resp[3] == RESP_CODE_ERR && resp[4] == ERR_CODE_ILLEGAL_ARG &&
                    rd_le32(radio + RCFG_OFF_FREQ_HZ) == 2400000000u, "m1_bin_lr2021_rej");
        /* Restore for remaining test_sec26 assertions */
        t_node_c[NODE_OFF_BOARD_ID] = saved_cbid;
        mc_cli_prefs_reset();
        wr_le32(radio + RCFG_OFF_FREQ_HZ, 869618000u);
        wr_le32(radio + RCFG_OFF_BW_HZ, 62500u);
        radio[RCFG_OFF_SF] = 8u;
        radio[RCFG_OFF_CR] = 5u;
        radio[RCFG_OFF_TX_POWER] = 10u;
        wr_le32(data + 1u, 868731u);
        wr_le32(data + 5u, 62500u);
        data[10] = 7u;
    }
    data[9] = 7u;
    u32 n = t20_comp_cmd(data, sizeof(data), resp, sizeof(resp));
    expect_cond("radio: SET_RADIO_PARAMS ACKs and leaves TX unchanged",
                n == 4u && resp[3] == 0u && radio[RCFG_OFF_TX_POWER] == 10u,
                "radio_ack_tx_unchanged");
    expect_cond("radio: binary set queues prefs for flash",
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1000u, &retry, NULL) == 1u,
                "radio_flushed");
    t20_comp_cmd(data, sizeof(data), resp, sizeof(resp));
    expect_cond("radio: repeated same value does not schedule another flash write",
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1100u, &retry, NULL) == 0u,
                "radio_no_duplicate_write");
    u8 power[2] = { CMD_SET_RADIO_TX_POWER, 9u };
    t20_comp_cmd(power, sizeof(power), resp, sizeof(resp));
    expect_cond("radio: binary power set queues prefs for flash",
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1200u, &retry, NULL) == 1u,
                "radio_power_flushed");
    mc_cli_prefs_reset();
    memset(radio, 0u, 11u);
    expect_cond("radio: new boot loads exact profile and power",
                mc_companion_load_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch) == 1u &&
                rd_le32(radio + RCFG_OFF_FREQ_HZ) == 868731000u &&
                rd_le32(radio + RCFG_OFF_BW_HZ) == 62500u &&
                radio[RCFG_OFF_SF] == 7u && radio[RCFG_OFF_CR] == 7u &&
                radio[RCFG_OFF_TX_POWER] == 9u,
                "radio_reload");
    n = comp_cmd("set radio 869.618,62.5,8,5");
    expect_eq("radio: text console accepts profile", t_resp, n, "OK - reboot to apply");
    expect_cond("radio: text console also schedules save, leaves power unchanged",
                radio[RCFG_OFF_TX_POWER] == 9u &&
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1300u, &retry, NULL) == 1u,
                "radio_cli_scheduled");
    sec_end();
}

extern u32 g_comp_channels_dirty;
extern u8  g_comp_gps_dirty;
extern u32 mc_companion_save_channels(const void *fl, u32 base, u8 *scratch);
extern u32 mc_companion_load_channels(const void *fl, u32 base, u8 *scratch);
extern u32 g_comp_rx_delay_ms, g_comp_airtime_milli;
extern u8 g_comp_autoadd_cfg, g_comp_autoadd_hops;
extern u8 g_comp_manual_add, g_comp_telem_modes, g_comp_multi_acks;

static void test_sec28_cli_prefs(void) {
    sec_begin("28. Companion textual preferences cold-load");
    static const struct { const char *set; const char *get; const char *expected; } cases[] = {
        {"set name Synthetic V4", "get name", "> Synthetic V4"},
        {"set radio.fem.rxgain off", "get radio.fem.rxgain", "> off"},
        {"set flood.max 23", "get flood.max", "> 23"},
        {"set flood.max.unscoped 9", "get flood.max.unscoped", "> 9"},
        {"set flood.max.advert 4", "get flood.max.advert", "> 4"},
        {"set cad off", "get cad", "> off"},
        {"set agc.reset.interval 12", "get agc.reset.interval", "> 12"},
        {"set rtpath on", "get rtpath", "> on"},
        {"set path.hash.mode 2", "get path.hash.mode", "> 2"},
        {"set radio.rxgain off", "get radio.rxgain", "> off"},
    };
    memset(g_con_flash, 0xFF, sizeof(g_con_flash));
    mc_cli_prefs_reset();
    memset(t_node_c, 0, sizeof(t_node_c));
    t_node_c[NODE_OFF_BOARD_ID] = BOARD_HELTEC_V4;
    g_fem_kind = 1u;
    g_fem_lna_en = 1u;
    TestPersistRetry retry;
    memset(&retry, 0, sizeof(retry));
    for (u32 i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        comp_cmd(cases[i].set);
        u32 n = comp_cmd(cases[i].get);
        expect_eq("CLI: set then immediate get", t_resp, n, cases[i].expected);
    }
    comp_cmd("set radio 868.731,62.5,9,7");
    expect_cond("CLI: live SF9 selects matching 16-symbol preamble",
        t_node_c[NODE_OFF_RADIO + RCFG_OFF_SF] == 9u &&
        rd_le16(t_node_c + NODE_OFF_RADIO + RCFG_OFF_PREAMBLE) == 16u, "cli_live_preamble");
    u32 n = comp_cmd("get prefs.status");
    expect_eq("CLI: pending before safe flash flush", t_resp, n, "> pending");
    n = comp_cmd("prefs save");
    expect_eq("CLI: explicit save is transport-neutral", t_resp, n, "OK - save requested");
    expect_cond("CLI: flush updates paired preferences",
        mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1700u, &retry, NULL) == 1u, "cli_flush");
    mc_cli_prefs_reset();
    memset(t_node_c, 0, sizeof(t_node_c));
    t_node_c[NODE_OFF_BOARD_ID] = BOARD_HELTEC_V4;
    g_fem_lna_en = 1u;
    expect_cond("CLI: cold boot reads saved paired preferences",
        mc_companion_load_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch) == 1u, "cli_reload");
    for (u32 i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        n = comp_cmd(cases[i].get);
        expect_eq("CLI: get matches after cold reload", t_resp, n, cases[i].expected);
    }
    expect_cond("CLI: V4 FEM hardware flag cold-loaded off", g_fem_lna_en == 0u, "cli_fem_off");
    expect_cond("CLI: persisted path width applied to packet flags",
        ((t_node_c[NODE_OFF_FLAGS] & NODE_FLAG_HASH_MODE_MASK) >>
        NODE_FLAG_HASH_MODE_SHIFT) == 2u, "cli_path_flags");
    u8 cmd[32] = { CMD_SET_CUSTOM_VAR };
    u8 reply[32];
    comp_cmd("set flood.guard off");
    comp_cmd("set time.sync listen");
    mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1750u, &retry, NULL);
    memcpy(cmd + 1u, "flood_guard:on", 14u);
    u32 got = t20_comp_cmd(cmd, 15u, reply, sizeof(reply));
    expect_cond("CLI: Native flood_guard queues save", got == 4u && reply[3] == 0u &&
         mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1760u, &retry, NULL) == 1u, "native_flood_dirty");
    memcpy(cmd + 1u, "time_sync:off", 13u);
    got = t20_comp_cmd(cmd, 14u, reply, sizeof(reply));
    expect_cond("CLI: Native time_sync queues save", got == 4u && reply[3] == 0u &&
         mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1770u, &retry, NULL) == 1u, "native_time_dirty");
    comp_cmd("set flood.guard off");
    comp_cmd("set time.sync listen");
    mc_cli_prefs_reset();
    mc_companion_load_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch);
    n = comp_cmd("get flood.guard");
    expect_eq("CLI: Native flood_guard cold load", t_resp, n, "> on");
    n = comp_cmd("get time.sync");
    expect_eq("CLI: Native time_sync cold load", t_resp, n, "> off");
    comp_cmd("set name Synthetic V4");
    expect_cond("CLI: identical name does not rewrite flash",
        mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1800u, &retry, NULL) == 0u, "cli_name_no_write");
    n = comp_cmd("set screen bogus");
    expect_pfx("CLI: invalid set screen returns error", t_resp, n, "Error");
    expect_cond("CLI: invalid set screen does not dirty prefs",
        mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1810u, &retry, NULL) == 0u, "cli_screen_err_clean");
    sec_end();
}

static void test_sec27_restore_durability(void) {
    sec_begin("27. Restore durability");
    memset(g_con_flash, 0xFF, sizeof(g_con_flash));
    u8 cmd[50] = { CMD_SET_CHANNEL, 3u };
    u8 out[80];
    cmd[2] = 'A';
    for (u32 i = 0u; i < 16u; ++i) cmd[34u + i] = (u8)(i + 1u);
    g_comp_channels_dirty = 0u;
    u32 n = t20_comp_cmd(cmd, sizeof(cmd), out, sizeof(out));
    expect_cond("restore: accepted channel marks durable work", n == 4u && out[3] == 0u &&
                g_comp_channels_dirty != 0u, "channel_dirty");
    expect_cond("restore: synthetic channel saves",
                mc_companion_save_channels(&k_con_fl, 0u, g_con_scratch) == 1u, "first_save");
    g_comp_channels_dirty = 0u;
    t20_comp_cmd(cmd, sizeof(cmd), out, sizeof(out));
    expect_cond("restore: same channel does not dirty flash", g_comp_channels_dirty == 0u, "unchanged");
    cmd[2] = 'B';
    t20_comp_cmd(cmd, sizeof(cmd), out, sizeof(out));
    g_cfl_fail_writes = 4u;
    expect_cond("restore: failed channel write signaled",
                mc_companion_save_channels(&k_con_fl, 0u, g_con_scratch) == 0u &&
                g_comp_channels_dirty != 0u, "fail_dirty");
    g_cfl_fail_writes = 0u;
    expect_cond("restore: last valid channel image survives failed update",
                mc_companion_load_channels(&k_con_fl, 0u, g_con_scratch) == 1u, "load_previous");
    const u8 get[] = { CMD_GET_CHANNEL, 3u };
    n = t20_comp_cmd(get, sizeof(get), out, sizeof(out));
    expect_cond("restore: old channel remains after simulated reboot", n >= 38u && out[5] == 'A',
                "old_channel");
    cmd[2] = 0u;
    t20_comp_cmd(cmd, sizeof(cmd), out, sizeof(out));
    expect_cond("restore: deletion durable", mc_companion_save_channels(&k_con_fl, 0u, g_con_scratch) == 1u, "save_delete");
    cmd[2] = 'C';
    t20_comp_cmd(cmd, sizeof(cmd), out, sizeof(out));
    mc_companion_load_channels(&k_con_fl, 0u, g_con_scratch);
    n = t20_comp_cmd(get, sizeof(get), out, sizeof(out));
    expect_cond("restore: empty channel reloads as empty", n >= 38u && out[5] == 0u, "delete_reload");

    u8 loc[9] = { CMD_SET_ADVERT_LATLON };
    wr_le32(loc + 1u, (u32)-12345678);
    wr_le32(loc + 5u, 43210987u);
    t20_comp_cmd(loc, sizeof(loc), out, sizeof(out));
    u8 tuning[9] = { CMD_SET_TUNING_PARAMS };
    wr_le32(tuning + 1u, 150u);
    wr_le32(tuning + 5u, 525u);
    t20_comp_cmd(tuning, sizeof(tuning), out, sizeof(out));
    const u8 other[5] = { CMD_SET_OTHER_PARAMS, 1u, 2u, ADVERT_LOC_PREFS, 1u };
    const u8 aa[3] = { CMD_SET_AUTOADD_CONFIG, 3u, 12u };
    t20_comp_cmd(other, sizeof(other), out, sizeof(out));
    t20_comp_cmd(aa, sizeof(aa), out, sizeof(out));
    TestPersistRetry retry;
    memset(&retry, 0, sizeof(retry));
    expect_cond("restore: binary settings are scheduled and save",
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1600u, &retry, NULL) == 1u,
                "settings_saved");
    memset(t_node_c + NODE_OFF_LAT, 0u, 8u);
    g_comp_rx_delay_ms = g_comp_airtime_milli = 0u;
    g_comp_autoadd_cfg = g_comp_autoadd_hops = 0u;
    g_comp_manual_add = g_comp_telem_modes = g_comp_multi_acks = 0u;
    t_node_c[NODE_OFF_ADVERT_LOC_POLICY] = ADVERT_LOC_NONE;
    expect_cond("restore: settings survive simulated reboot",
                mc_companion_load_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch) == 1u &&
                rd_le32(t_node_c + NODE_OFF_LAT) == (u32)-12345678 &&
                rd_le32(t_node_c + NODE_OFF_LAT + 4u) == 43210987u &&
                g_comp_rx_delay_ms == 150u && g_comp_airtime_milli == 525u &&
                g_comp_autoadd_cfg == 3u && g_comp_autoadd_hops == 12u &&
                g_comp_manual_add == 1u && g_comp_telem_modes == 2u &&
                t_node_c[NODE_OFF_ADVERT_LOC_POLICY] == ADVERT_LOC_PREFS && g_comp_multi_acks == 1u, "settings_reload");

    /* Repeated identical CMD_SET_* must not re-dirty flash */
    t20_comp_cmd(tuning, sizeof(tuning), out, sizeof(out));
    t20_comp_cmd(other, sizeof(other), out, sizeof(out));
    t20_comp_cmd(aa, sizeof(aa), out, sizeof(out));
    expect_cond("restore: repeated tuning/other/autoadd stay clean",
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1610u, &retry, NULL) == 0u,
                "repeat_set_clean");

    u8 pin_cmd[5] = { CMD_SET_DEVICE_PIN };
    wr_le32(pin_cmd + 1u, 246810u);
    t20_comp_cmd(pin_cmd, sizeof(pin_cmd), out, sizeof(out));
    expect_cond("restore: new PIN dirties prefs",
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1620u, &retry, NULL) == 1u,
                "pin_dirty");
    t20_comp_cmd(pin_cmd, sizeof(pin_cmd), out, sizeof(out));
    expect_cond("restore: repeated PIN stays clean",
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1630u, &retry, NULL) == 0u,
                "pin_repeat_clean");

    u8 hm_cmd[3] = { CMD_SET_PATH_HASH_MODE, 0u, 1u };
    t20_comp_cmd(hm_cmd, sizeof(hm_cmd), out, sizeof(out));
    expect_cond("restore: new path hash mode dirties prefs",
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1640u, &retry, NULL) == 1u,
                "hm_dirty");
    t20_comp_cmd(hm_cmd, sizeof(hm_cmd), out, sizeof(out));
    expect_cond("restore: repeated path hash mode stays clean",
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1650u, &retry, NULL) == 0u,
                "hm_repeat_clean");

    /* Custom vars: change dirties once, repeat stays clean */
    u8 cv[24] = { CMD_SET_CUSTOM_VAR };
    g_comp_gps_dirty = 0u;
    memcpy(cv + 1u, "gps:1", 5u);
    t20_comp_cmd(cv, 6u, out, sizeof(out));
    g_comp_gps_dirty = 0u;
    t20_comp_cmd(cv, 6u, out, sizeof(out));
    expect_cond("restore: repeated custom_var gps stays clean", g_comp_gps_dirty == 0u, "cv_gps_clean");

    memcpy(cv + 1u, "screen:manual", 13u);
    t20_comp_cmd(cv, 14u, out, sizeof(out));
    g_comp_gps_dirty = 0u;
    t20_comp_cmd(cv, 14u, out, sizeof(out));
    expect_cond("restore: repeated custom_var screen stays clean", g_comp_gps_dirty == 0u, "cv_screen_clean");

    memcpy(cv + 1u, "led:off", 7u);
    t20_comp_cmd(cv, 8u, out, sizeof(out));
    (void)mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1655u, &retry, NULL);
    t20_comp_cmd(cv, 8u, out, sizeof(out));
    expect_cond("restore: repeated custom_var led stays clean",
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1660u, &retry, NULL) == 0u,
                "cv_led_clean");

    /* CMD_SET_DEFAULT_FLOOD_SCOPE: reject CR/LF, accept 31-char name, suppress no-op dirty */
    u8 scope[48];
    memset(scope, 0, sizeof(scope));
    scope[0] = CMD_SET_DEFAULT_FLOOD_SCOPE;
    memcpy(scope + 1u, "bad\nname=evil", 13u);
    n = t20_comp_cmd(scope, sizeof(scope), out, sizeof(out));
    expect_cond("restore: scope rejects LF injection", n == 5u && out[3] == 1u && out[4] == 6u, "scope_lf");
    scope[4] = '\r';
    n = t20_comp_cmd(scope, sizeof(scope), out, sizeof(out));
    expect_cond("restore: scope rejects CR injection", n == 5u && out[3] == 1u && out[4] == 6u, "scope_cr");
    memset(scope + 1u, 'Z', 31u);
    for (u32 i = 0u; i < 16u; ++i) scope[32u + i] = (u8)(0xA0u + i);
    n = t20_comp_cmd(scope, sizeof(scope), out, sizeof(out));
    expect_cond("restore: scope accepts 31-char name and dirties",
                n == 4u && out[3] == 0u &&
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1670u, &retry, NULL) == 1u,
                "scope_31_dirty");
    n = t20_comp_cmd(scope, sizeof(scope), out, sizeof(out));
    expect_cond("restore: repeated scope stays clean",
                n == 4u && out[3] == 0u &&
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1680u, &retry, NULL) == 0u,
                "scope_repeat_clean");

    /* Prefs load bounds: reject out-of-range lat/lon, clamp autoadd hops <= 64 */
    static const char bad_prefs[] =
        "comp_lat_udeg=95000000\n"
        "comp_lon_udeg=-190000000\n"
        "comp_autoadd=51203\n"; /* cfg=3, hops=(51203>>8)=200 -> clamp to 64 */
    mc_storage_save_pair_safe(&k_con_fl, 0x2000u, 0x3000u,
                              (const u8 *)bad_prefs, (u32)(sizeof(bad_prefs) - 1u));
    wr_le32(t_node_c + NODE_OFF_LAT, 11111111u);
    wr_le32(t_node_c + NODE_OFF_LAT + 4u, 22222222u);
    g_comp_autoadd_cfg = 0u;
    g_comp_autoadd_hops = 0u;
    expect_cond("restore: load rejects out-of-range lat/lon and clamps autoadd hops",
                mc_companion_load_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch) == 1u &&
                rd_le32(t_node_c + NODE_OFF_LAT) == 11111111u &&
                rd_le32(t_node_c + NODE_OFF_LAT + 4u) == 22222222u &&
                g_comp_autoadd_cfg == 3u && g_comp_autoadd_hops == 64u,
                "load_bounds");
    sec_end();
}

static void test_sec25_batt_cutoff(void) {
    sec_begin("25. Low-Battery Cutoff CLI, Persistence & Auto-Shutdown (#1)");

    init_nodes();
    mc_cli_prefs_reset();
    wr_le16(t_node_r + NODE_OFF_BATT_MV, 3950u);
    wr_le16(t_node_c + NODE_OFF_BATT_MV, 4050u);

    /* 1. Defaults: cutoff=3.00V, resume=3.60V, sleep=30 min on repeater & companion */
    u32 n = rptr_cmd("get batt.cutoff");
    expect_eq("batt.cutoff: default repeater 3.00V", t_resp, n, "> 3.00V");
    n = comp_cmd("get batt.cutoff");
    expect_eq("batt.cutoff: default companion 3.00V", t_resp, n, "> 3.00V");
    n = rptr_cmd("get batt.resume");
    expect_eq("batt.resume: default repeater 3.60V", t_resp, n, "> 3.60V");
    n = comp_cmd("get batt.resume");
    expect_eq("batt.resume: default companion 3.60V", t_resp, n, "> 3.60V");
    n = rptr_cmd("get batt.sleep");
    expect_eq("batt.sleep: default repeater 30 min", t_resp, n, "> 30 min");
    n = comp_cmd("get batt.sleep");
    expect_eq("batt.sleep: default companion 30 min", t_resp, n, "> 30 min");

    /* 2. Valid range 2.7V..3.4V in Volts and mV */
    n = rptr_cmd("set batt.cutoff 2.7");
    expect_eq("batt.cutoff: set 2.7V", t_resp, n, "OK - batt cutoff 2.70V");
    n = rptr_cmd("get batt.cutoff");
    expect_eq("batt.cutoff: get 2.70V", t_resp, n, "> 2.70V");

    n = rptr_cmd("set batt.cutoff 3.4V");
    expect_eq("batt.cutoff: set 3.4V", t_resp, n, "OK - batt cutoff 3.40V");
    n = rptr_cmd("set batt.cutoff 3");
    expect_eq("batt.cutoff: set 3 -> 3.00V", t_resp, n, "OK - batt cutoff 3.00V");
    n = rptr_cmd("set batt.cutoff 3150");
    expect_eq("batt.cutoff: set 3150 mV", t_resp, n, "OK - batt cutoff 3.15V");
    n = rptr_cmd("set batt.cutoff 2850mV");
    expect_eq("batt.cutoff: set 2850mV", t_resp, n, "OK - batt cutoff 2.85V");
    n = comp_cmd("set batt.cutoff 3.25");
    expect_eq("batt.cutoff: companion set 3.25V", t_resp, n, "OK - batt cutoff 3.25V");
    n = comp_cmd("get batt.cutoff");
    expect_eq("batt.cutoff: companion get 3.25V", t_resp, n, "> 3.25V");

    /* 3. Out-of-range & invalid inputs rejected without mutating stored value */
    n = rptr_cmd("set batt.cutoff 2.69");
    expect_pfx("batt.cutoff: reject 2.69V", t_resp, n, "Error:");
    n = rptr_cmd("set batt.cutoff 3.41");
    expect_pfx("batt.cutoff: reject 3.41V", t_resp, n, "Error:");
    n = rptr_cmd("set batt.cutoff 2699");
    expect_pfx("batt.cutoff: reject 2699mV", t_resp, n, "Error:");
    n = rptr_cmd("set batt.cutoff 3401");
    expect_pfx("batt.cutoff: reject 3401mV", t_resp, n, "Error:");
    n = rptr_cmd("set batt.cutoff -3.0");
    expect_pfx("batt.cutoff: reject negative", t_resp, n, "Error:");
    n = rptr_cmd("set batt.cutoff abc");
    expect_pfx("batt.cutoff: reject non-numeric", t_resp, n, "Error:");
    n = rptr_cmd("set batt.cutoff 3.2mv");
    expect_pfx("batt.cutoff: reject fractional mv", t_resp, n, "Error:");
    n = rptr_cmd("get batt.cutoff");
    expect_eq("batt.cutoff: unchanged after errors", t_resp, n, "> 3.25V");

    /* 4. Cannot set above current battery voltage (protects against bricking remote repeater) */
    wr_le16(t_node_r + NODE_OFF_BATT_MV, 2900u);
    n = rptr_cmd("set batt.cutoff 3.0");
    expect_eq("batt.cutoff: reject above current battery (2.90V)", t_resp, n,
              "Error: cannot exceed current battery (2.90V)");
    n = rptr_cmd("set batt.cutoff 2901");
    expect_eq("batt.cutoff: reject 2901 > 2900", t_resp, n,
              "Error: cannot exceed current battery (2.90V)");
    n = rptr_cmd("set batt.cutoff default");
    expect_eq("batt.cutoff: reject default 3.00V when batt 2.90V", t_resp, n,
              "Error: cannot exceed current battery (2.90V)");
    n = rptr_cmd("set batt.cutoff 2.9");
    expect_eq("batt.cutoff: allow equal to current battery (2.90V)", t_resp, n,
              "OK - batt cutoff 2.90V");
    n = rptr_cmd("set batt.cutoff 2.7");
    expect_eq("batt.cutoff: allow below current battery (2.70V)", t_resp, n,
              "OK - batt cutoff 2.70V");

    /* 5. Disable via off / 0 always allowed even at low battery */
    n = rptr_cmd("set batt.cutoff off");
    expect_eq("batt.cutoff: set off", t_resp, n, "OK - batt cutoff off");
    n = rptr_cmd("get batt.cutoff");
    expect_eq("batt.cutoff: get off", t_resp, n, "> off");
    wr_le16(t_node_r + NODE_OFF_BATT_MV, 3950u);
    n = rptr_cmd("set batt.cutoff default");
    expect_eq("batt.cutoff: set default -> 3.00V", t_resp, n, "OK - batt cutoff 3.00V");
    n = rptr_cmd("set batt.cutoff 0");
    expect_eq("batt.cutoff: set 0 -> off", t_resp, n, "OK - batt cutoff off");

    /* 6. Board without battery ADC (batt_mv == 0) still accepts valid cutoff */
    wr_le16(t_node_r + NODE_OFF_BATT_MV, 0u);
    n = rptr_cmd("set batt.cutoff 3.1");
    expect_eq("batt.cutoff: allow set when batt_mv == 0", t_resp, n, "OK - batt cutoff 3.10V");

    /* 6b. batt.resume & batt.sleep CLI + hysteresis validation */
    wr_le16(t_node_r + NODE_OFF_BATT_MV, 3950u);
    rptr_cmd("set batt.cutoff 3.2");
    n = rptr_cmd("set batt.resume 3.25");
    expect_eq("batt.resume: reject hysteresis < 0.10V above cutoff", t_resp, n,
              "Error: must be at least 0.10V above batt.cutoff (3.20V)");
    n = rptr_cmd("set batt.resume 3.30");
    expect_eq("batt.resume: allow 0.10V above cutoff", t_resp, n, "OK - batt resume 3.30V");
    n = rptr_cmd("set batt.cutoff 3.25");
    expect_eq("batt.cutoff: reject hysteresis < 0.10V below resume", t_resp, n,
              "Error: must be at least 0.10V below batt.resume (3.30V)");
    n = rptr_cmd("set batt.resume 4.1V");
    expect_eq("batt.resume: set 4.1V", t_resp, n, "OK - batt resume 4.10V");
    n = rptr_cmd("set batt.resume 4.11");
    expect_pfx("batt.resume: reject 4.11V", t_resp, n, "Error:");
    n = rptr_cmd("set batt.resume 2.79");
    expect_pfx("batt.resume: reject 2.79V", t_resp, n, "Error:");
    n = rptr_cmd("set batt.resume off");
    expect_eq("batt.resume: set off", t_resp, n, "OK - batt resume off");
    n = rptr_cmd("get batt.resume");
    expect_eq("batt.resume: get off", t_resp, n, "> off");
    n = rptr_cmd("set batt.resume default");
    expect_eq("batt.resume: set default -> 3.60V", t_resp, n, "OK - batt resume 3.60V");

    n = rptr_cmd("set batt.sleep 60");
    expect_eq("batt.sleep: set 60", t_resp, n, "OK - batt sleep 60 min");
    n = rptr_cmd("set batt.sleep 45min");
    expect_eq("batt.sleep: set 45min", t_resp, n, "OK - batt sleep 45 min");
    n = rptr_cmd("set batt.sleep 5m");
    expect_eq("batt.sleep: set 5m", t_resp, n, "OK - batt sleep 5 min");
    n = rptr_cmd("set batt.sleep 4");
    expect_pfx("batt.sleep: reject 4", t_resp, n, "Error:");
    n = rptr_cmd("set batt.sleep 121");
    expect_pfx("batt.sleep: reject 121", t_resp, n, "Error:");
    n = rptr_cmd("set batt.sleep default");
    expect_eq("batt.sleep: default 30 min", t_resp, n, "OK - batt sleep 30 min");

    /* 7. Flash persistence round-trip (Repeater + Companion, cutoff + resume + sleep) */
    wr_le16(t_node_r + NODE_OFF_BATT_MV, 3950u);
    rptr_cmd("set batt.cutoff 2.85");
    rptr_cmd("set batt.resume 3.75");
    rptr_cmd("set batt.sleep 60");
    mc_repeater_save_prefs(t_node_r, &k_con_fl, 0x00000u, g_con_scratch);
    mc_cli_prefs_reset();
    mc_repeater_load_mcrs_flash(t_node_r, &k_con_fl, 0x00000u, g_con_scratch);
    n = rptr_cmd("get batt.cutoff");
    expect_eq("batt.cutoff: repeater flash persists 2.85V", t_resp, n, "> 2.85V");
    n = rptr_cmd("get batt.resume");
    expect_eq("batt.resume: repeater flash persists 3.75V", t_resp, n, "> 3.75V");
    n = rptr_cmd("get batt.sleep");
    expect_eq("batt.sleep: repeater flash persists 60 min", t_resp, n, "> 60 min");

    rptr_cmd("set batt.cutoff off");
    rptr_cmd("set batt.resume off");
    mc_repeater_save_prefs(t_node_r, &k_con_fl, 0x00000u, g_con_scratch);
    mc_cli_prefs_reset();
    mc_repeater_load_mcrs_flash(t_node_r, &k_con_fl, 0x00000u, g_con_scratch);
    n = rptr_cmd("get batt.cutoff");
    expect_eq("batt.cutoff: repeater flash persists off", t_resp, n, "> off");
    n = rptr_cmd("get batt.resume");
    expect_eq("batt.resume: repeater flash persists off", t_resp, n, "> off");

    comp_cmd("set batt.cutoff 3.30");
    comp_cmd("set batt.resume 3.80");
    comp_cmd("set batt.sleep 45");
    mc_companion_save_prefs(t_node_c, &k_con_fl, 0x00000u, g_con_scratch);
    mc_cli_prefs_reset();
    mc_companion_load_prefs(t_node_c, &k_con_fl, 0x00000u, g_con_scratch);
    n = comp_cmd("get batt.cutoff");
    expect_eq("batt.cutoff: companion flash persists 3.30V", t_resp, n, "> 3.30V");
    n = comp_cmd("get batt.resume");
    expect_eq("batt.resume: companion flash persists 3.80V", t_resp, n, "> 3.80V");
    n = comp_cmd("get batt.sleep");
    expect_eq("batt.sleep: companion flash persists 45 min", t_resp, n, "> 45 min");

    comp_cmd("set batt.cutoff off");
    mc_companion_save_prefs(t_node_c, &k_con_fl, 0x00000u, g_con_scratch);
    mc_cli_prefs_reset();
    mc_companion_load_prefs(t_node_c, &k_con_fl, 0x00000u, g_con_scratch);
    n = comp_cmd("get batt.cutoff");
    expect_eq("batt.cutoff: companion flash persists off", t_resp, n, "> off");

    /* 8. Runtime auto-shutdown & timed deep-sleep FSM (3 consecutive low samples, resume wake) */
    mc_cli_prefs_reset();
    wr_le16(t_node_r + NODE_OFF_FLAGS, 1u);
    u8 streak = 0u;
    expect_cond("batt.cutoff FSM: >= cutoff resets streak",
                mc_batt_cutoff_check(t_node_r, 3000u, 0u, &streak) == 0u && streak == 0u, "eq_cutoff");
    expect_cond("batt.cutoff FSM: batt_mv=0 (no ADC) ignored",
                mc_batt_cutoff_check(t_node_r, 0u, 0u, &streak) == 0u && streak == 0u, "zero_mv");
    expect_cond("batt.cutoff FSM: batt_mv=999 (<1V invalid) ignored",
                mc_batt_cutoff_check(t_node_r, 999u, 0u, &streak) == 0u && streak == 0u, "invalid_mv");
    expect_cond("batt.cutoff FSM: dip 1..2 does not trigger",
                mc_batt_cutoff_check(t_node_r, 2950u, 0u, &streak) == 0u && streak == 1u &&
                mc_batt_cutoff_check(t_node_r, 2940u, 0u, &streak) == 0u && streak == 2u &&
                (rd_le16(t_node_r + NODE_OFF_FLAGS) & NODE_FLAG_POWEROFF) == 0u, "dip2");
    expect_cond("batt.cutoff FSM: recovery resets streak",
                mc_batt_cutoff_check(t_node_r, 3050u, 0u, &streak) == 0u && streak == 0u, "recover");
    expect_cond("batt.cutoff FSM: ext_powered resets streak and blocks sleep",
                mc_batt_cutoff_check(t_node_r, 2800u, 0u, &streak) == 0u && streak == 1u &&
                mc_batt_cutoff_check(t_node_r, 2800u, 0u, &streak) == 0u && streak == 2u &&
                mc_batt_cutoff_check(t_node_r, 2800u, 1u, &streak) == 0u && streak == 0u &&
                (rd_le16(t_node_r + NODE_OFF_FLAGS) & NODE_FLAG_POWEROFF) == 0u, "ext_pwr");
    expect_cond("batt.cutoff FSM: default resume=3.60V -> 3 low samples return 2 (timed deep sleep)",
                mc_batt_cutoff_check(t_node_r, 2999u, 0u, &streak) == 0u && streak == 1u &&
                mc_batt_cutoff_check(t_node_r, 2950u, 0u, &streak) == 0u && streak == 2u &&
                mc_batt_cutoff_check(t_node_r, 2900u, 0u, &streak) == 2u && streak == 3u &&
                (rd_le16(t_node_r + NODE_OFF_FLAGS) & NODE_FLAG_POWEROFF) == 0u, "timed_sleep3");

    /* Resume threshold check on timer wakeup */
    expect_cond("batt.resume FSM: below 3.60V stays asleep",
                mc_batt_resume_should_sleep(3200u, 0u) == 1u &&
                mc_batt_resume_should_sleep(3599u, 0u) == 1u, "resume_sleep");
    expect_cond("batt.resume FSM: >= 3.60V or ext_powered or no-ADC wakes up",
                mc_batt_resume_should_sleep(3600u, 0u) == 0u &&
                mc_batt_resume_should_sleep(3800u, 0u) == 0u &&
                mc_batt_resume_should_sleep(3100u, 1u) == 0u &&
                mc_batt_resume_should_sleep(0u, 0u) == 0u &&
                mc_batt_resume_should_sleep(999u, 0u) == 0u, "resume_wake");

    /* With batt.resume=off: 3 low samples return 1 and set NODE_FLAG_POWEROFF (permanent poweroff) */
    wr_le16(t_node_r + NODE_OFF_FLAGS, 1u);
    rptr_cmd("set batt.resume off");
    streak = 0u;
    expect_cond("batt.cutoff FSM: resume=off -> 3 low samples trigger permanent NODE_FLAG_POWEROFF",
                mc_batt_cutoff_check(t_node_r, 2900u, 0u, &streak) == 0u &&
                mc_batt_cutoff_check(t_node_r, 2900u, 0u, &streak) == 0u &&
                mc_batt_cutoff_check(t_node_r, 2900u, 0u, &streak) == 1u &&
                (rd_le16(t_node_r + NODE_OFF_FLAGS) & NODE_FLAG_POWEROFF) != 0u &&
                mc_batt_resume_should_sleep(3100u, 0u) == 0u, "perm_off3");

    /* Disabled cutoff (off) never triggers even on 3+ low samples */
    wr_le16(t_node_r + NODE_OFF_FLAGS, 1u);
    rptr_cmd("set batt.cutoff off");
    streak = 0u;
    expect_cond("batt.cutoff FSM: off never sleeps or powers off",
                mc_batt_cutoff_check(t_node_r, 2500u, 0u, &streak) == 0u &&
                mc_batt_cutoff_check(t_node_r, 2500u, 0u, &streak) == 0u &&
                mc_batt_cutoff_check(t_node_r, 2500u, 0u, &streak) == 0u &&
                (rd_le16(t_node_r + NODE_OFF_FLAGS) & NODE_FLAG_POWEROFF) == 0u, "off_guard");

    sec_end();
}

/* ============================================================================
 * 31. Exhaustive Companion Settings Flash Persistence Roundtrip
 * ============================================================================ */
static u32 comp_bin_cmd(const u8 *body, u32 blen) {
    t_in[0] = COMP_FRAME_IN;
    wr_le16(t_in + 1u, (u16)blen);
    memcpy(t_in + 3u, body, blen);
    memset(t_out, 0, sizeof(t_out));
    return mc_companion_handle_frame(t_node_c, t_in, 3u + blen, t_out, sizeof(t_out));
}

static void test_contact_partial_then_advert(void) {
    extern u32 g_comp_blob_cnt;
    sec_begin("Incomplete phone record followed by a matching signed advert");
    init_nodes();
    u8 self = CMD_EXPORT_CONTACT;
    wr_le32(t_node_c + NODE_OFF_LAT, 12345000u);
    wr_le32(t_node_c + NODE_OFF_LON, 23456000u);
    t_node_c[NODE_OFF_ADVERT_LOC_POLICY] = ADVERT_LOC_SHARE;
    u32 n = comp_bin_cmd(&self, 1u);
    expect_cond("signed fixture", n > 105u && n < 195u && t_out[3] == RESP_CODE_EXPORT_CONTACT, "export");
    if (n <= 105u || n >= 195u) { sec_end(); return; }
    u8 imp[196] = { CMD_IMPORT_CONTACT };
    memcpy(imp + 1u, t_out + 4u, n - 4u);
    u32 off = 3u + (imp[2] & 63u) * ((imp[2] >> 6) + 1u);
    u8 get[33] = { CMD_GET_CONTACT_BY_KEY }, add[144] = { CMD_ADD_UPDATE_CONTACT };
    memcpy(get + 1u, imp + off, 32u);
    memcpy(add + 1u, imp + off, 32u);
    add[33] = MC_ADV_TYPE_CHAT;
    add[35] = OUT_PATH_UNKNOWN;
    memcpy(add + 132u, imp + off + 32u, 4u);
    for (u32 len = 136u; len < 144u; ++len) {
        g_comp_contact_cnt = g_comp_blob_cnt = 0u;
        expect_cond("partial update", comp_bin_cmd(add, len) == 4u && t_out[3] == RESP_CODE_OK, "edit");
        expect_cond("import advert", comp_bin_cmd(imp, n - 3u) == 4u && t_out[3] == RESP_CODE_OK, "import");
        expect_cond("complete pair restored", comp_bin_cmd(get, sizeof(get)) == 151u &&
                    rd_le32(t_out + 135u) == rd_le32(add + 132u) &&
                    rd_le32(t_out + 139u) == 12345000u && rd_le32(t_out + 143u) == 23456000u, "coords");
    }
    g_comp_contact_cnt = g_comp_blob_cnt = 0u;
    sec_end();
}

static void test_contact_record_fields(void) {
    sec_begin("Companion contact record metadata");
    init_nodes();
    memset(g_con_flash, 0xFF, sizeof(g_con_flash));
    g_comp_contact_cnt = g_comp_mclg_off = 0u;
    u8 add[148] = { CMD_ADD_UPDATE_CONTACT, 0x42u };
    u8 get[33] = { CMD_GET_CONTACT_BY_KEY, 0x42u };
    add[33] = MC_ADV_TYPE_CHAT;
    add[35] = OUT_PATH_UNKNOWN;
    memcpy(add + 100u, "Hill", 4u);
    wr_le32(add + 132u, 1769000000u);
    wr_le32(add + 136u, (u32)-33865000);
    wr_le32(add + 140u, 151209000u);
    wr_le32(add + 144u, 12345u); /* Client's edit time is not the local sync cursor. */
    u32 n = comp_bin_cmd(add, sizeof(add));
    expect_cond("contact fields: full add", n == 4u && t_out[3] == RESP_CODE_OK, "OK");
    n = comp_bin_cmd(get, sizeof(get));
    expect_cond("contact fields: advert and signed coordinates",
                n == 151u && t_out[3] == RESP_CODE_CONTACT &&
                memcmp(t_out + 135u, add + 132u, 12u) == 0, "round trip");
    expect_cond("contact fields: local edit time",
                rd_le32(t_out + 147u) >= rd_le32(t_node_c + NODE_OFF_RTC_SEC) &&
                rd_le32(t_out + 147u) != rd_le32(add + 144u), "local sync cursor");

    /* Legacy edits omit the tail. A frame with only latitude cannot replace a pair. */
    add[34] = 1u;
    wr_le32(add + 136u, 0u);
    wr_le32(add + 132u, 1769000005u);
    const u8 lengths[] = { 36u, 100u, 132u, 135u, 136u, 140u, 143u };
    u32 ok = 1u;
    for (u32 i = 0u; i < sizeof(lengths); ++i) {
        n = comp_bin_cmd(add, lengths[i]);
        if (n != 4u || t_out[3] != RESP_CODE_OK) ok = 0u;
    }
    comp_bin_cmd(get, sizeof(get));
    expect_cond("contact fields: short edits preserve metadata",
                ok && t_out[37] == 1u && rd_le32(t_out + 135u) == 1769000000u &&
                rd_le32(t_out + 139u) == (u32)-33865000 && rd_le32(t_out + 143u) == 151209000u,
                "same pair");

    wr_le32(add + 132u, 1769000010u);
    wr_le32(add + 136u, 50000000u);
    wr_le32(add + 140u, (u32)-1234567);
    n = comp_bin_cmd(add, 144u);
    expect_cond("contact fields: save updated record",
                n == 4u && t_out[3] == RESP_CODE_OK &&
                mc_companion_save_contacts(&k_con_fl, 0x2000u, 0x38000u) == 1u, "saved");
    g_comp_contact_cnt = g_comp_mclg_off = 0u;
    memset(g_comp_contacts, 0, COMP_MAX_CONTACTS * COMP_CONT_STRIDE);
    expect_cond("contact fields: reload record",
                mc_companion_load_contacts(&k_con_fl, 0x2000u, 0x38000u, g_con_scratch) == 1u, "loaded");
    n = comp_bin_cmd(get, sizeof(get));
    expect_cond("contact fields: 144-byte update survives restart",
                n == 151u && memcmp(t_out + 135u, add + 132u, 12u) == 0, "updated pair");

    wr_le32(add + 132u, 1769000000u);
    memset(add + 136u, 0, 8u);
    comp_bin_cmd(add, 144u);
    comp_bin_cmd(get, sizeof(get));
    expect_cond("contact fields: old edit preserves newer metadata",
                rd_le32(t_out + 135u) == 1769000010u && rd_le32(t_out + 139u) == 50000000u &&
                rd_le32(t_out + 143u) == (u32)-1234567, "newer pair");
    wr_le32(add + 132u, 1769000011u);
    comp_bin_cmd(add, 136u);
    comp_bin_cmd(get, sizeof(get));
    expect_cond("contact fields: incomplete tail preserves advert",
                rd_le32(t_out + 135u) == 1769000010u && rd_le32(t_out + 139u) == 50000000u &&
                rd_le32(t_out + 143u) == (u32)-1234567, "unchanged tuple");
    comp_bin_cmd(add, 144u);
    comp_bin_cmd(get, sizeof(get));
    expect_cond("contact fields: explicit zero coordinates",
                rd_le32(t_out + 139u) == 0u && rd_le32(t_out + 143u) == 0u, "cleared");
    g_comp_contact_cnt = g_comp_mclg_off = g_comp_contacts_dirty = 0u;
    sec_end();
}

static void test_sec26_comp_full_persistence(void) {
    sec_begin("26. Companion Exhaustive Flash Persistence Roundtrip");
    u32 n, flen;
    TestPersistRetry retry;
    memset(&retry, 0, sizeof(retry));
    memset(g_con_flash, 0xFF, sizeof(g_con_flash));
    init_nodes();
    mc_cli_prefs_reset();
    g_comp_ch_inited = 0u;
    memset(g_comp_channels, 0, COMP_MAX_CHANNELS * COMP_CHAN_STRIDE);
    g_comp_channels_dirty = 0u;
    g_comp_identity_dirty = 0u;
    g_comp_name_dirty = 0u;
    g_comp_gps_dirty = 0u;
    g_comp_screen_mode = 0u;
    g_comp_fg_en = 0u;
    g_comp_led_en = 1u;
    g_comp_hash_mode = 0u;
    memset(g_gps_cli_cfg, 0, 24u);

    /* Ensure initial flush sees clean state */
    expect_cond("c26: clean prefs_dirty before edits",
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1000u, &retry, 0) == 0u, "clean");

    /* --- A. Binary CMD_SET_* opcodes & dirty-flag verification --- */
    u8 b[80];

    /* 1. CMD_SET_ADVERT_NAME */
    b[0] = CMD_SET_ADVERT_NAME;
    memcpy(b + 1u, "CompPersist", 11u);
    g_comp_name_dirty = 0u;
    flen = comp_bin_cmd(b, 12u);
    expect_cond("c26: CMD_SET_ADVERT_NAME OK + dirty",
                flen == 4u && t_out[3] == RESP_CODE_OK && g_comp_name_dirty == 1u &&
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1000u, &retry, 0) == 1u, "name");

    /* 2. CMD_SET_ADVERT_LATLON (signed microdegrees: -33.868820, +151.209295) */
    b[0] = CMD_SET_ADVERT_LATLON;
    wr_le32(b + 1u, (u32)(-33868820));
    wr_le32(b + 5u, 151209295u);
    flen = comp_bin_cmd(b, 9u);
    expect_cond("c26: CMD_SET_ADVERT_LATLON OK + dirty",
                flen == 4u && t_out[3] == RESP_CODE_OK &&
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1000u, &retry, 0) == 1u, "latlon");

    /* 3. CMD_SET_RADIO_PARAMS (915.125 MHz, 125 kHz, SF9, CR6) */
    b[0] = CMD_SET_RADIO_PARAMS;
    wr_le32(b + 1u, 915125u);
    wr_le32(b + 5u, 125000u);
    b[9] = 9u;
    b[10] = 6u;
    flen = comp_bin_cmd(b, 11u);
    expect_cond("c26: CMD_SET_RADIO_PARAMS OK + dirty",
                flen == 4u && t_out[3] == RESP_CODE_OK &&
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1000u, &retry, 0) == 1u, "radio");

    /* 4. CMD_SET_RADIO_TX_POWER (18 dBm) */
    b[0] = CMD_SET_RADIO_TX_POWER;
    b[1] = 18u;
    flen = comp_bin_cmd(b, 2u);
    expect_cond("c26: CMD_SET_RADIO_TX_POWER OK + dirty",
                flen == 4u && t_out[3] == RESP_CODE_OK &&
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1000u, &retry, 0) == 1u, "tx");

    /* 5. CMD_SET_DEVICE_PIN (482910) */
    b[0] = CMD_SET_DEVICE_PIN;
    wr_le32(b + 1u, 482910u);
    flen = comp_bin_cmd(b, 5u);
    expect_cond("c26: CMD_SET_DEVICE_PIN OK + dirty",
                flen == 4u && t_out[3] == RESP_CODE_OK &&
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1000u, &retry, 0) == 1u, "pin");

    /* 6. CMD_SET_DEFAULT_FLOOD_SCOPE ("#eu-west", 16B key) */
    memset(b, 0, 48u);
    b[0] = CMD_SET_DEFAULT_FLOOD_SCOPE;
    memcpy(b + 1u, "#eu-west", 8u);
    for (u32 i = 0u; i < 16u; i++) b[32u + i] = (u8)(0x10u + i);
    flen = comp_bin_cmd(b, 48u);
    expect_cond("c26: CMD_SET_DEFAULT_FLOOD_SCOPE OK + dirty",
                flen == 4u && t_out[3] == RESP_CODE_OK &&
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1000u, &retry, 0) == 1u, "scope");

    /* 7. CMD_SET_PATH_HASH_MODE (2) */
    b[0] = CMD_SET_PATH_HASH_MODE;
    b[1] = 0u;
    b[2] = 2u;
    flen = comp_bin_cmd(b, 3u);
    expect_cond("c26: CMD_SET_PATH_HASH_MODE OK + dirty + flags",
                flen == 4u && t_out[3] == RESP_CODE_OK && g_comp_hash_mode == 2u &&
                ((rd_le16(t_node_c + NODE_OFF_FLAGS) & NODE_FLAG_HASH_MODE_MASK) >> NODE_FLAG_HASH_MODE_SHIFT) == 2u &&
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1000u, &retry, 0) == 1u, "hash_mode");

    /* 8. CMD_SET_TUNING_PARAMS (rx=1234, af=5678) */
    b[0] = CMD_SET_TUNING_PARAMS;
    wr_le32(b + 1u, 1234u);
    wr_le32(b + 5u, 5678u);
    flen = comp_bin_cmd(b, 9u);
    expect_cond("c26: CMD_SET_TUNING_PARAMS OK + dirty",
                flen == 4u && t_out[3] == RESP_CODE_OK &&
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1000u, &retry, 0) == 1u, "tuning");

    /* 9. CMD_SET_OTHER_PARAMS (manual_add=1, telem=0x07, loc=2, multi_acks=1, max_resend=3) */
    b[0] = CMD_SET_OTHER_PARAMS;
    b[1] = 1u; b[2] = 0x07u; b[3] = 2u; b[4] = 1u; b[5] = 3u;
    flen = comp_bin_cmd(b, 6u);
    expect_cond("c26: CMD_SET_OTHER_PARAMS OK + dirty + split-brain sync",
                flen == 4u && t_out[3] == RESP_CODE_OK &&
                t_node_c[NODE_OFF_ADVERT_LOC_POLICY] == 2u &&
                g_comp_multi_acks == 1u &&
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1000u, &retry, 0) == 1u, "other");
    /* Verify CMD_SET_OTHER_PARAMS also dirties when plen==2 (toggle manual_add 1->0->1) */
    b[0] = CMD_SET_OTHER_PARAMS;
    b[1] = 0u;
    flen = comp_bin_cmd(b, 2u);
    expect_cond("c26: CMD_SET_OTHER_PARAMS plen=2 sets dirty",
                flen == 4u && t_out[3] == RESP_CODE_OK &&
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1000u, &retry, 0) == 1u, "other2");
    b[1] = 1u;
    (void)comp_bin_cmd(b, 2u);
    (void)mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1000u, &retry, 0);
    n = comp_cmd("get multi.acks");  expect_eq("c26: CLI sees binary multi_acks", t_resp, n, "> 1");
    n = comp_cmd("get advert.loc");  expect_eq("c26: CLI sees binary advert.loc", t_resp, n, "> prefs");

    /* 10. CMD_SET_AUTOADD_CONFIG (cfg=0x05, hops=12) */
    b[0] = CMD_SET_AUTOADD_CONFIG;
    b[1] = 0x05u;
    b[2] = 12u;
    flen = comp_bin_cmd(b, 3u);
    expect_cond("c26: CMD_SET_AUTOADD_CONFIG OK + dirty",
                flen == 4u && t_out[3] == RESP_CODE_OK &&
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1000u, &retry, 0) == 1u, "autoadd");

    /* 11. CMD_SET_CUSTOM_VAR (led:0, screen:manual, flood_guard:1, time_sync:auto) */
    b[0] = CMD_SET_CUSTOM_VAR;
    memcpy(b + 1u, "led:0", 5u);
    flen = comp_bin_cmd(b, 6u);
    expect_cond("c26: custom led:0 dirty",
                flen == 4u && t_out[3] == RESP_CODE_OK &&
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1000u, &retry, 0) == 1u, "led0");

    memcpy(b + 1u, "screen:manual", 13u);
    flen = comp_bin_cmd(b, 14u);
    expect_cond("c26: custom screen:manual dirty",
                flen == 4u && t_out[3] == RESP_CODE_OK && g_comp_gps_dirty == 1u &&
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1000u, &retry, 0) == 1u, "scr");

    memcpy(b + 1u, "flood_guard:1", 13u);
    flen = comp_bin_cmd(b, 14u);
    expect_cond("c26: custom flood_guard:1 dirty",
                flen == 4u && t_out[3] == RESP_CODE_OK &&
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1000u, &retry, 0) == 1u, "fg1");

    memcpy(b + 1u, "time_sync:auto", 14u);
    flen = comp_bin_cmd(b, 15u);
    expect_cond("c26: custom time_sync:auto dirty",
                flen == 4u && t_out[3] == RESP_CODE_OK &&
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1000u, &retry, 0) == 1u, "ts_auto");

    /* 12. CMD_SET_CHANNEL (slots 1, 7, 39) */
    g_comp_channels_dirty = 0u;
    memset(b, 0, 50u);
    b[0] = CMD_SET_CHANNEL; b[1] = 1u; memcpy(b + 2u, "TeamA", 5u);
    for (u32 i = 0u; i < 16u; i++) b[34u + i] = (u8)(0xA1u + i);
    flen = comp_bin_cmd(b, 50u);
    expect_cond("c26: CMD_SET_CHANNEL #1 OK + dirty",
                flen == 4u && t_out[3] == RESP_CODE_OK && g_comp_channels_dirty == 1u, "ch1");

    memset(b, 0, 50u);
    b[0] = CMD_SET_CHANNEL; b[1] = 7u; memcpy(b + 2u, "Ops7", 4u);
    for (u32 i = 0u; i < 16u; i++) b[34u + i] = (u8)(0x71u + i);
    comp_bin_cmd(b, 50u);

    memset(b, 0, 50u);
    b[0] = CMD_SET_CHANNEL; b[1] = 39u; memcpy(b + 2u, "Edge39", 6u);
    for (u32 i = 0u; i < 16u; i++) b[34u + i] = (u8)(0x39u + i);
    comp_bin_cmd(b, 50u);

    /* 13. CMD_IMPORT_PRIVATE_KEY */
    u8 imp_prv[64], imp_pub[32];
    mc_ed25519_from_seed(SEED_NEW, imp_prv, imp_pub);
    b[0] = CMD_IMPORT_PRIVATE_KEY;
    memcpy(b + 1u, imp_prv, 64u);
    g_comp_identity_dirty = 0u;
    flen = comp_bin_cmd(b, 65u);
    expect_cond("c26: CMD_IMPORT_PRIVATE_KEY OK + dirty",
                flen == 4u && t_out[3] == RESP_CODE_OK && g_comp_identity_dirty == 1u &&
                memcmp(t_node_c + NODE_OFF_PUB_KEY, imp_pub, 32u) == 0, "imp_key");

    /* --- B. Companion CLI settings + split-brain CLI->binary sync --- */
    g_comp_name_dirty = 0u;
    n = comp_cmd("set name CliRename");
    expect_cond("c26: CLI set name sets g_comp_name_dirty",
                str_eq_n(t_resp, n, "OK") && g_comp_name_dirty == 1u, "cli_name_dirty");
    comp_cmd("set name CompPersist");

    comp_cmd("set multi.acks 0");
    expect_cond("c26: CLI set multi.acks 0 mirrors to g_comp_multi_acks", g_comp_multi_acks == 0u, "ma0");
    comp_cmd("set multi.acks 1");
    expect_cond("c26: CLI set multi.acks 1 mirrors to g_comp_multi_acks", g_comp_multi_acks == 1u, "ma1");

    comp_cmd("set advert.loc share");
    expect_cond("c26: CLI set advert.loc share updates node policy", t_node_c[NODE_OFF_ADVERT_LOC_POLICY] == 1u, "loc1");
    comp_cmd("gps advert prefs");
    expect_cond("c26: CLI gps advert prefs updates node policy", t_node_c[NODE_OFF_ADVERT_LOC_POLICY] == 2u, "loc2");

    comp_cmd("set repeat on");
    comp_cmd("set flood.max 11");
    comp_cmd("set flood.max.unscoped 4");
    comp_cmd("set flood.max.advert 2");
    comp_cmd("set ble.name PersistedBLE");
    comp_cmd("set rtpath on");
    comp_cmd("set radio.rxgain on");
    comp_cmd("set int.thresh 15");
    comp_cmd("set cad on");
    comp_cmd("set rxdelay 1.75");
    comp_cmd("set txdelay 0.6");
    comp_cmd("set direct.txdelay 0.3");
    comp_cmd("set af 3.5");
    comp_cmd("set agc.reset.interval 40");
    comp_cmd("set advert.interval 80");
    comp_cmd("set flood.advert.interval 18");
    comp_cmd("set ui.show_clock 1");
    comp_cmd("set tz.offset -3.5");
    comp_cmd("set adc.multiplier 1.725");
    comp_cmd("set batt.cutoff 3.15");
    comp_cmd("set batt.resume 3.75");
    comp_cmd("set batt.sleep 45");
    comp_cmd("set wifi.ssid CompNet");
    comp_cmd("set wifi.pwd SecretPass99");
    comp_cmd("set wifi.enabled 1");
    comp_cmd("set wifi.tcp on");
    comp_cmd("set fw.auto download");
    comp_cmd("set fw.channel dev");
    comp_cmd("set fw.server ota.example.net");
    comp_cmd("set fw.root off");
    comp_cmd("gps on");
    comp_cmd("gps period 300");
    comp_cmd("gps firstfix 900");

    /* --- C. Save identity, prefs, channels to simulated flash --- */
    expect_cond("c26: save_identity", mc_companion_save_identity(t_node_c, &k_con_fl, 0u) == 1u, "id_save");
    expect_cond("c26: save_prefs",    mc_companion_save_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch) == 1u, "prefs_save");
    expect_cond("c26: save_channels", mc_companion_save_channels(&k_con_fl, 0u, g_con_scratch) == 1u, "ch_save");

    /* --- D. Wipe ALL Companion RAM state to defaults --- */
    memset(t_node_c, 0, sizeof(t_node_c));
    t_node_c[NODE_OFF_ROLE] = MC_ADV_TYPE_CHAT;
    mc_cli_prefs_reset();
    g_comp_ble_pin       = 0u;
    memset(g_comp_ble_name, 0, 32u);
    g_comp_hash_mode     = 0u;
    g_comp_fg_en         = 0u;
    g_comp_manual_add    = 0u;
    g_comp_telem_modes   = 0x02u;
    g_comp_multi_acks    = 0u;
    g_comp_autoadd_cfg   = 0u;
    g_comp_autoadd_hops  = 64u;
    g_comp_rx_delay_ms   = 0u;
    g_comp_airtime_milli = 0u;
    memset(g_comp_scope_name, 0, 32u);
    memset(g_comp_scope_key, 0, 16u);
    g_comp_led_en        = 1u;
    g_comp_ui_show_clock = 0u;
    g_comp_screen_mode   = 0u;
    g_comp_tz_sec        = 0;
    g_comp_ch_inited     = 0u;
    memset(g_comp_channels, 0, COMP_MAX_CHANNELS * COMP_CHAN_STRIDE);
    g_comp_channels_dirty = 0u;
    g_comp_identity_dirty = 0u;
    memset(g_gps_cli_cfg, 0, 24u);
    memset(g_rptr_wifi_ssid, 0, 36u);
    memset(g_rptr_wifi_pwd, 0, 68u);
    g_rptr_wifi_en       = 0u;
    mc_timesync_set_mode(TIME_MODE_LISTEN);

    /* Simulate MCFW_DEFAULT_ROOT_EN pre-populating a default root before prefs load */
    comp_cmd("set fw.root bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb");

    /* --- E. Reload identity, prefs, channels from simulated flash --- */
    i32 id_n = mc_storage_load_pair_safe(&k_con_fl, 0u, 0x1000u, g_con_scratch, 128u);
    expect_cond("c26: load identity 96B", id_n == 96, "96B");
    if (id_n == 96) {
        memcpy(t_node_c + NODE_OFF_PRV_KEY, g_con_scratch, 64u);
        memcpy(t_node_c + NODE_OFF_PUB_KEY, g_con_scratch + 64u, 32u);
    }
    expect_cond("c26: load_prefs",    mc_companion_load_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch) == 1u, "prefs_ld");
    expect_cond("c26: load_channels", mc_companion_load_channels(&k_con_fl, 0u, g_con_scratch) == 1u, "ch_ld");
    expect_cond("c26: load_channels does not dirty", g_comp_channels_dirty == 0u, "clean_ch");

    /* --- F. Assert EVERY SINGLE SETTING survived --- */
    /* Identity */
    expect_cond("c26: imported prv_key restored", memcmp(t_node_c + NODE_OFF_PRV_KEY, imp_prv, 64u) == 0, "prv");
    expect_cond("c26: imported pub_key restored", memcmp(t_node_c + NODE_OFF_PUB_KEY, imp_pub, 32u) == 0, "pub");

    /* Binary CMD_APP_START (SELF_INFO) */
    b[0] = CMD_APP_START;
    flen = comp_bin_cmd(b, 1u);
    expect_cond("c26: SELF_INFO frame", flen > 57u && t_out[3] == RESP_CODE_SELF_INFO, "self_info");
    expect_cond("c26: SELF_INFO tx=18", (i8)t_out[5] == 18, "tx18");
    expect_cond("c26: SELF_INFO lat=-33868820", (i32)rd_le32(t_out + 39u) == -33868820, "lat");
    expect_cond("c26: SELF_INFO lon=151209295", (i32)rd_le32(t_out + 43u) == 151209295, "lon");
    expect_cond("c26: SELF_INFO multi_acks=1", t_out[47] == 1u, "ma1");
    expect_cond("c26: SELF_INFO loc_policy=2", t_out[48] == 2u, "loc2");
    expect_cond("c26: SELF_INFO telem_modes=0x07", t_out[49] == 0x07u, "telem7");
    expect_cond("c26: SELF_INFO manual_add=1", t_out[50] == 1u, "madd1");
    expect_cond("c26: SELF_INFO freq=915125kHz", rd_le32(t_out + 51u) == 915125u, "freq");
    expect_cond("c26: SELF_INFO bw=125000", rd_le32(t_out + 55u) == 125000u, "bw");
    expect_cond("c26: SELF_INFO sf=9 cr=6", t_out[59] == 9u && t_out[60] == 6u, "sf9cr6");
    expect_cond("c26: SELF_INFO name=CompPersist", memcmp(t_out + 61u, "CompPersist", 11u) == 0, "nm");

    /* Binary CMD_DEVICE_QUERY (pin, client_repeat, hash_mode) */
    b[0] = CMD_DEVICE_QUERY; b[1] = 3u;
    flen = comp_bin_cmd(b, 2u);
    expect_cond("c26: DEVICE_INFO pin=482910", rd_le32(t_out + 7u) == 482910u, "pin");
    expect_cond("c26: DEVICE_INFO client_repeat=1", t_out[83] == 1u, "repeat1");
    expect_cond("c26: DEVICE_INFO hash_mode=2", t_out[84] == 2u, "hm2");
    expect_cond("c26: node->flags hash_mode=2 restored",
                ((rd_le16(t_node_c + NODE_OFF_FLAGS) & NODE_FLAG_HASH_MODE_MASK) >> NODE_FLAG_HASH_MODE_SHIFT) == 2u, "flag_hm2");

    /* Binary CMD_GET_TUNING_PARAMS */
    b[0] = CMD_GET_TUNING_PARAMS;
    flen = comp_bin_cmd(b, 1u);
    expect_cond("c26: tuning_params restored",
                flen == 12u && t_out[3] == RESP_CODE_TUNING_PARAMS &&
                rd_le32(t_out + 4u) == 1234u && rd_le32(t_out + 8u) == 5678u, "tune");

    /* Binary CMD_GET_AUTOADD_CONFIG */
    b[0] = CMD_GET_AUTOADD_CONFIG;
    flen = comp_bin_cmd(b, 1u);
    expect_cond("c26: autoadd_cfg restored",
                flen == 6u && t_out[3] == 25u &&
                t_out[4] == 0x05u && t_out[5] == 12u, "autoadd");

    /* Binary CMD_GET_DEFAULT_FLOOD_SCOPE */
    b[0] = CMD_GET_DEFAULT_FLOOD_SCOPE;
    flen = comp_bin_cmd(b, 1u);
    {
        u32 key_ok = (flen == 51u && t_out[3] == RESP_CODE_DEFAULT_FLOOD_SCOPE &&
                      memcmp(t_out + 4u, "#eu-west", 8u) == 0);
        for (u32 i = 0u; i < 16u && key_ok; i++) {
            if (t_out[35u + i] != (u8)(0x10u + i)) key_ok = 0u;
        }
        expect_cond("c26: default_flood_scope restored", key_ok, "scope");
    }

    /* Binary CMD_GET_CUSTOM_VARS */
    b[0] = CMD_GET_CUSTOM_VARS;
    flen = comp_bin_cmd(b, 1u);
    expect_has("c26: custom vars screen:manual", t_out + 4u, flen - 4u, "screen:manual");
    expect_has("c26: custom vars led:0", t_out + 4u, flen - 4u, "led:0");
    expect_has("c26: custom vars flood_guard:1", t_out + 4u, flen - 4u, "flood_guard:1");
    expect_has("c26: custom vars time_sync:auto", t_out + 4u, flen - 4u, "time_sync:auto");

    /* Binary CMD_GET_CHANNEL (0=Public, 1=TeamA, 7=Ops7, 39=Edge39) */
    b[0] = CMD_GET_CHANNEL; b[1] = 0u;
    flen = comp_bin_cmd(b, 2u);
    expect_cond("c26: ch0 Public intact", flen == 53u && memcmp(t_out + 5u, "Public", 6u) == 0, "ch0");
    b[1] = 1u; flen = comp_bin_cmd(b, 2u);
    expect_cond("c26: ch1 TeamA restored",
                flen == 53u && memcmp(t_out + 5u, "TeamA", 5u) == 0 && t_out[37] == 0xA1u && t_out[52] == 0xB0u, "ch1");
    b[1] = 7u; flen = comp_bin_cmd(b, 2u);
    expect_cond("c26: ch7 Ops7 restored",
                flen == 53u && memcmp(t_out + 5u, "Ops7", 4u) == 0 && t_out[37] == 0x71u && t_out[52] == 0x80u, "ch7");
    b[1] = 39u; flen = comp_bin_cmd(b, 2u);
    expect_cond("c26: ch39 Edge39 restored",
                flen == 53u && memcmp(t_out + 5u, "Edge39", 6u) == 0 && t_out[37] == 0x39u && t_out[52] == 0x48u, "ch39");

    /* CLI getters verify every single CLI setting */
    n = comp_cmd("get name");                  expect_eq("c26: get name", t_resp, n, "> CompPersist");
    n = comp_cmd("get lat");                   expect_eq("c26: get lat", t_resp, n, "> -33.868820");
    n = comp_cmd("get lon");                   expect_eq("c26: get lon", t_resp, n, "> 151.209295");
    n = comp_cmd("get repeat");                expect_eq("c26: get repeat", t_resp, n, "> on");
    n = comp_cmd("get flood.max");             expect_eq("c26: get flood.max", t_resp, n, "> 11");
    n = comp_cmd("get flood.max.unscoped");    expect_eq("c26: get flood.max.unscoped", t_resp, n, "> 4");
    n = comp_cmd("get flood.max.advert");      expect_eq("c26: get flood.max.advert", t_resp, n, "> 2");
    n = comp_cmd("get ble.name");              expect_eq("c26: get ble.name", t_resp, n, "> PersistedBLE");
    n = comp_cmd("get rtpath");                expect_eq("c26: get rtpath", t_resp, n, "> on");
    n = comp_cmd("get radio.rxgain");          expect_eq("c26: get radio.rxgain", t_resp, n, "> on");
    n = comp_cmd("get int.thresh");            expect_eq("c26: get int.thresh", t_resp, n, "> 15");
    n = comp_cmd("get cad");                   expect_eq("c26: get cad", t_resp, n, "> on");
    n = comp_cmd("get rxdelay");               expect_eq("c26: get rxdelay", t_resp, n, "> 1.75");
    n = comp_cmd("get txdelay");               expect_eq("c26: get txdelay", t_resp, n, "> 0.6");
    n = comp_cmd("get direct.txdelay");        expect_eq("c26: get direct.txdelay", t_resp, n, "> 0.3");
    n = comp_cmd("get af");                    expect_eq("c26: get af", t_resp, n, "> 3.5");
    n = comp_cmd("get agc.reset.interval");    expect_eq("c26: get agc.reset.interval", t_resp, n, "> 40");
    n = comp_cmd("get advert.interval");       expect_eq("c26: get advert.interval", t_resp, n, "> 80");
    n = comp_cmd("get flood.advert.interval"); expect_eq("c26: get flood.advert.interval", t_resp, n, "> 18");
    n = comp_cmd("get multi.acks");            expect_eq("c26: get multi.acks", t_resp, n, "> 1");
    n = comp_cmd("get max.resend");            expect_has("c26: get max.resend", t_resp, n, "> 3, resends ");
    n = comp_cmd("get advert.loc");            expect_eq("c26: get advert.loc", t_resp, n, "> prefs");
    n = comp_cmd("get ui.show_clock");         expect_eq("c26: get ui.show_clock", t_resp, n, "> 1");
    n = comp_cmd("get screen");                expect_eq("c26: get screen", t_resp, n, "> manual");
    n = comp_cmd("get led");                   expect_eq("c26: get led", t_resp, n, "> off");
    n = comp_cmd("get tz.offset");             expect_eq("c26: get tz.offset", t_resp, n, "> -3.5");
    n = comp_cmd("get adc.multiplier");        expect_eq("c26: get adc.multiplier", t_resp, n, "> 1.725");
    n = comp_cmd("get batt.cutoff");           expect_eq("c26: get batt.cutoff", t_resp, n, "> 3.15V");
    n = comp_cmd("get batt.resume");           expect_eq("c26: get batt.resume", t_resp, n, "> 3.75V");
    n = comp_cmd("get batt.sleep");            expect_eq("c26: get batt.sleep", t_resp, n, "> 45 min");
    n = comp_cmd("get wifi.ssid");             expect_eq("c26: get wifi.ssid", t_resp, n, "> CompNet");
    n = comp_cmd("get wifi.pwd");              expect_eq("c26: get wifi.pwd", t_resp, n, "> SecretPass99");
    n = comp_cmd("get wifi.enabled");          expect_eq("c26: get wifi.enabled", t_resp, n, "> 1");
    n = comp_cmd("get wifi.tcp");              expect_eq("c26: get wifi.tcp persisted", t_resp, n, "> 1");
    n = comp_cmd("get fw.auto");               expect_eq("c26: get fw.auto", t_resp, n, "> download");
    n = comp_cmd("get fw.channel");            expect_eq("c26: get fw.channel", t_resp, n, "> dev");
    n = comp_cmd("get fw.server");             expect_eq("c26: get fw.server", t_resp, n, "> ota.example.net");
    n = comp_cmd("get fw.root");               expect_pfx("c26: get fw.root stays off (no default resurrection)", t_resp, n, "> none");
    n = comp_cmd("gps");                       expect_pfx("c26: gps on restored", t_resp, n, "> on");
    n = comp_cmd("gps period");                expect_eq("c26: gps period 300s", t_resp, n, "> 300s");
    n = comp_cmd("gps firstfix");              expect_eq("c26: gps firstfix 900s", t_resp, n, "> 900s");

    /* --- G. Channel deletion (including slot 0 Public) & scope clear persistence --- */
    memset(b, 0, 50u);
    b[0] = CMD_SET_CHANNEL; b[1] = 0u; /* empty name deletes Public */
    comp_bin_cmd(b, 50u);
    b[1] = 7u; /* delete Ops7 */
    comp_bin_cmd(b, 50u);
    expect_cond("c26: channel delete marks dirty", g_comp_channels_dirty == 1u, "ch_del_dirty");
    expect_cond("c26: save deleted channels", mc_companion_save_channels(&k_con_fl, 0u, g_con_scratch) == 1u, "ch_del_save");

    /* Clear default flood scope */
    b[0] = CMD_SET_DEFAULT_FLOOD_SCOPE;
    comp_bin_cmd(b, 1u);
    expect_cond("c26: clear scope flushes prefs",
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1000u, &retry, 0) == 1u, "clr_scope");

    /* Wipe channels & scope, reload */
    g_comp_ch_inited = 0u;
    memset(g_comp_channels, 0, COMP_MAX_CHANNELS * COMP_CHAN_STRIDE);
    memset(g_comp_scope_name, 0, 32u);
    memset(g_comp_scope_key, 0, 16u);
    mc_companion_load_channels(&k_con_fl, 0u, g_con_scratch);
    mc_companion_load_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch);

    b[0] = CMD_GET_CHANNEL; b[1] = 0u; flen = comp_bin_cmd(b, 2u);
    expect_cond("c26: ch0 Public stayed deleted", flen == 53u && t_out[5] == 0u, "ch0_del");
    b[1] = 7u; flen = comp_bin_cmd(b, 2u);
    expect_cond("c26: ch7 Ops7 stayed deleted", flen == 53u && t_out[5] == 0u, "ch7_del");
    b[1] = 1u; flen = comp_bin_cmd(b, 2u);
    expect_cond("c26: ch1 TeamA still intact", flen == 53u && memcmp(t_out + 5u, "TeamA", 5u) == 0, "ch1_ok");
    b[0] = CMD_GET_DEFAULT_FLOOD_SCOPE; flen = comp_bin_cmd(b, 1u);
    expect_cond("c26: default scope stayed cleared", flen == 4u && t_out[3] == RESP_CODE_DEFAULT_FLOOD_SCOPE, "scope_clr");
    sec_end();
}

static void test_sec29_rtc_millis(void) {
    sec_begin("29. RTC 1024 Hz -> ms monotonic wrap");
    /* F-STAB-001: 1024 Hz RTC ticks -> monotonic milliseconds (mod 2^32) */
    expect_cond("rtc: ms(0,0)==0", mc_rtc_to_ms(0u, 0u) == 0u, "rtc0");
    expect_cond("rtc: ms(0,1024)==1000", mc_rtc_to_ms(0u, 1024u) == 1000u, "rtc1s");
    expect_cond("rtc: ms(0,1023)==999", mc_rtc_to_ms(0u, 1023u) == 999u, "rtcfrac");
    expect_cond("rtc: last 24-bit tick == 16,383,999",
                mc_rtc_to_ms(0u, 0xFFFFFFu) == 16383999u, "rtcmax");
    expect_cond("rtc: overflow boundary advances by 1 ms",
                (mc_rtc_to_ms(16384000u, 0u) - mc_rtc_to_ms(0u, 0xFFFFFFu)) == 1u, "rtcwrap");
    expect_cond("rtc: epoch carries whole overflows",
                mc_rtc_to_ms(16384000u, 1024u) == 16385000u, "rtcepoch");
    u32 before = mc_rtc_to_ms(0xFFFFFF00u, 0u);
    u32 after  = mc_rtc_to_ms(0xFFFFFF00u, 1024u);
    expect_cond("rtc: natural 2^32 wrap stays monotonic",
                after == 744u && (u32)(after - before) == 1000u, "rtcu32");
    sec_end();
}

/* ============================================================================
 * 30. GpsGuard: GPS UTC range/window validation before trusting it as clock
 * ============================================================================ */
extern u32 mc_gps_utc_guard(u32 utc, u32 rtc_now, u32 clock_state);

static void test_sec30_gps_guard(void) {
    sec_begin("30. GpsGuard (GPS clock validation)");
    expect_cond("gpsguard: pre-2020 rejected",
                mc_gps_utc_guard(1577836799u, 1700000000u, TIME_CLOCK_UNKNOWN) == 0u, "gps_old");
    expect_cond("gpsguard: post-2100 rejected",
                mc_gps_utc_guard(4102444801u, 1700000000u, TIME_CLOCK_UNKNOWN) == 0u, "gps_future");
    expect_cond("gpsguard: sane UTC with unknown clock accepted",
                mc_gps_utc_guard(1700000000u, 1700000000u, TIME_CLOCK_UNKNOWN) == 1u, "gps_unknown_ok");
    expect_cond("gpsguard: trusted clock accepts +1 day",
                mc_gps_utc_guard(1700000000u + 86400u, 1700000000u, TIME_CLOCK_TRUSTED) == 1u, "gps_window_ok");
    expect_cond("gpsguard: trusted clock rejects +4 days (rollover/spoof)",
                mc_gps_utc_guard(1700000000u + 4u * 86400u, 1700000000u, TIME_CLOCK_TRUSTED) == 0u, "gps_window_fwd");
    expect_cond("gpsguard: trusted clock rejects -4 days",
                mc_gps_utc_guard(1700000000u - 4u * 86400u, 1700000000u, TIME_CLOCK_TRUSTED) == 0u, "gps_window_back");
    sec_end();
}

/* Exercise the periodic producer and the real queue/encoder, not the radio. */
extern void mc_companion_periodic_advert_poll(void *node, u32 now_ms, void *pkt, u32 inhibit);
extern u32 mc_comp_txq_push(void *q, const void *pkt);
extern u32 mc_packet_parse(const u8 *raw, u32 raw_len, void *pkt);
extern u32 mc_advert_verify_packet(const void *pkt);

static ALIGN4 u8 t_adv_pkt[PKT_STRUCT_SIZE];
static u8 t_adv_raw[256];
static u32 t_adv_raw_len;

static u32 t_adv_capture(const u8 *buf, u32 len) {
    t_adv_raw_len = len < sizeof(t_adv_raw) ? len : sizeof(t_adv_raw);
    memcpy(t_adv_raw, buf, t_adv_raw_len);
    return 0u;
}

static u32 t_adv_pop(u32 now) {
    const TestTxOps ops = { NULL, NULL, t_adv_capture, NULL, NULL, NULL };
    t_adv_raw_len = 0u;
    return mc_comp_txq_poll(g_comp_txq, t_node_c, now, t_duty, &ops, g_comp_tx_pkt);
}

static void t_adv_poll(u32 now, u32 inhibit) {
    wr_le32(t_node_c + NODE_OFF_UPTIME_MS, now);
    mc_companion_periodic_advert_poll(t_node_c, now, t_adv_pkt, inhibit);
}

static int t_adv_wire(u32 route, u32 loc) {
    return t_adv_raw_len != 0u &&
           mc_packet_parse(t_adv_raw, t_adv_raw_len, t_adv_pkt) != 0u &&
           (t_adv_pkt[PKT_OFF_HEADER] & MC_PH_ROUTE_MASK) == route &&
           (t_adv_pkt[PKT_OFF_PATH_LEN] & 0x3Fu) == 0u &&
           mc_advert_verify_packet(t_adv_pkt) != 0u &&
           memcmp(t_adv_pkt + PKT_OFF_PAYLOAD, t_node_c + NODE_OFF_PUB_KEY, 32u) == 0 &&
           ((t_adv_pkt[PKT_OFF_PAYLOAD + 100u] & MC_ADV_LATLON_MASK) != 0u) == loc;
}

static void test_sec31_periodic_comp_adverts(void) {
    static const u8 legacy[] = "advert_interval=30\nflood_advert_interval=47\n";
    const u32 hour = 3600000u;
    u32 n;
    TestPersistRetry retry = {0};
    sec_begin("31. Companion periodic self-adverts");
    init_nodes();
    mc_cli_prefs_reset();
    mc_comp_txq_init(g_comp_txq);
    memset(g_con_flash, 0xFF, sizeof(g_con_flash));

    n = rptr_cmd("get flood.advert.interval");
    expect_eq("periodic: repeater default remains 47 h", t_resp, n, "> 47");
    n = comp_cmd("get advert.interval");
    expect_eq("periodic: fresh companion local is off", t_resp, n, "> 0");
    n = comp_cmd("get flood.advert.interval");
    expect_eq("periodic: fresh companion flood is off", t_resp, n, "> 0");
    expect_cond("periodic: legacy prefs pair loads",
                mc_storage_save_pair_safe(&k_con_fl, 0x2000u, 0x3000u, legacy, sizeof(legacy) - 1u) &&
                mc_companion_load_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch), "legacy pair");
    n = comp_cmd("get advert.interval");
    expect_eq("periodic: ignore pre-feature local setting", t_resp, n, "> 0");
    n = comp_cmd("get flood.advert.interval");
    expect_eq("periodic: ignore legacy 47 h", t_resp, n, "> 0");
    t_adv_poll(0u, 0u);
    t_adv_poll(168u * hour, 0u);
    expect_cond("periodic: legacy and fresh prefs never enqueue", t_adv_pop(168u * hour) == 0u, "queue empty");

    static const u8 malformed[] = "comp_local_2m=30oops\ncomp_flood_h=2\n";
    expect_cond("periodic: malformed opt-in prefs pair loads",
                mc_storage_save_pair_safe(&k_con_fl, 0x2000u, 0x3000u, malformed, sizeof(malformed) - 1u) &&
                mc_companion_load_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch), "opt-in pair");
    n = comp_cmd("get advert.interval");
    expect_eq("periodic: malformed local opt-in remains off", t_resp, n, "> 0");
    n = comp_cmd("get flood.advert.interval");
    expect_eq("periodic: out-of-range flood opt-in remains off", t_resp, n, "> 0");

    n = comp_cmd("set advert.interval 59");
    expect_pfx("periodic: local range below 60 rejected", t_resp, n, "Error:");
    n = comp_cmd("set advert.interval 241");
    expect_pfx("periodic: local range above 240 rejected", t_resp, n, "Error:");
    n = comp_cmd("set flood.advert.interval 2");
    expect_pfx("periodic: flood range below 3 rejected", t_resp, n, "Error:");
    n = comp_cmd("set flood.advert.interval 169");
    expect_pfx("periodic: flood range above 168 rejected", t_resp, n, "Error:");
    n = comp_cmd("set advert.interval 61");
    expect_eq("periodic: odd local minutes accepted", t_resp, n, "OK");
    n = comp_cmd("get advert.interval");
    expect_eq("periodic: local interval rounds down to even minutes", t_resp, n, "> 60");
    n = comp_cmd("set flood.advert.interval 168");
    expect_eq("periodic: max flood accepted", t_resp, n, "OK");
    expect_cond("periodic: CLI settings marked dirty and flushed",
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1000u, &retry, NULL) == 1u, "saved");
    mc_cli_prefs_reset();
    expect_cond("periodic: explicit settings reload",
                mc_companion_load_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch) == 1u, "reloaded");
    n = comp_cmd("get advert.interval");
    expect_eq("periodic: reload effective local minutes", t_resp, n, "> 60");
    n = comp_cmd("get flood.advert.interval");
    expect_eq("periodic: reload effective flood hours", t_resp, n, "> 168");
    n = rptr_cmd("get flood.advert.interval");
    expect_eq("periodic: companion update leaves repeater default", t_resp, n, "> 47");

    /* Isolate the longest period and force millis wrap between arm and due. */
    comp_cmd("set advert.interval 0");
    const u32 wrap = 0xFFF00000u;
    const u32 due = wrap + 168u * hour;
    memset(g_comp_scope_key, 0, 16u);
    g_comp_scope_name[0] = 0u;
    t_adv_poll(wrap, 0u);
    expect_cond("periodic: persisted enable waits on first poll", t_adv_pop(wrap) == 0u, "queue empty");
    t_adv_poll(due - 1u, 0u);
    expect_cond("periodic: 168 h not due before boundary across wrap", t_adv_pop(due - 1u) == 0u, "queue empty");
    t_adv_poll(due, 0u);
    expect_cond("periodic: 168 h sends signed unscoped flood on boundary",
                t_adv_pop(due) == 1u && t_adv_wire(MC_ROUTE_FLOOD, 0u), "signed flood");
    t_adv_poll(due, 0u);
    expect_cond("periodic: same-time poll cannot duplicate flood", t_adv_pop(due) == 0u, "queue empty");

    /* Simultaneous due timers, persisted flood scope, and an unrelated phone override. */
    comp_cmd("set flood.advert.interval 3");
    comp_cmd("set advert.interval 180");
    strcpy((char *)g_comp_scope_name, "scoped-no-key");
    t_adv_poll(due, 0u);
    wr_le32(t_node_c + NODE_OFF_RTC_SEC, 1770010800u);
    t_adv_poll(due + 3u * hour, 0u);
    expect_cond("periodic: named scope without key blocks flood but not local",
                t_adv_pop(due + 3u * hour) == 1u &&
                t_adv_wire(MC_ROUTE_DIRECT, 0u), "signed local only");
    t_adv_poll(due + 3u * hour + 5000u, 0u);
    expect_cond("periodic: named scope without key never falls back to public flood",
                t_adv_pop(due + 3u * hour + 5000u) == 0u, "queue empty");
    g_comp_scope_name[0] = 0u;

    const u32 phase = due + 4u * hour;
    comp_cmd("set flood.advert.interval 0");
    comp_cmd("set advert.interval 0");
    t_adv_poll(phase, 0u);
    comp_cmd("set advert.interval 180");
    comp_cmd("set flood.advert.interval 3");
    static const u8 unscoped[] = { CMD_SET_FLOOD_SCOPE_KEY, 1u };
    static const u8 default_scope[] = { CMD_SET_FLOOD_SCOPE_KEY, 0u };
    static const u8 manual_flood[] = { CMD_SEND_SELF_ADVERT, 1u };
    static const u8 manual_local[] = { CMD_SEND_SELF_ADVERT, 0u };
    memset(g_comp_scope_key, 0x6B, 16u);
    (void)comp_bin_cmd(unscoped, sizeof(unscoped));
    u32 at = phase + 30000u;
    t_adv_poll(at, 0u);
    expect_cond("periodic: enabling both does not send immediately", t_adv_pop(at) == 0u, "queue empty");
    at += 3u * hour;
    wr_le32(t_node_c + NODE_OFF_RTC_SEC, 1770025200u);
    t_adv_poll(at, 0u);
    expect_cond("periodic: scoped automatic flood ignores phone unscoped override",
                t_adv_pop(at) == 1u && t_adv_wire(MC_ROUTE_TRANSPORT_FLOOD, 0u) &&
                rd_le16(t_adv_pkt + PKT_OFF_TC0) == mc_region_pkt_code(g_comp_scope_key, t_adv_pkt) &&
                rd_le16(t_adv_pkt + PKT_OFF_TC1) == 0u, "scoped flood");
    u32 flood_ts = rd_le32(t_adv_pkt + PKT_OFF_PAYLOAD + 32u);
    t_adv_poll(at, 0u);
    expect_cond("periodic: simultaneous local does not queue in same poll window", t_adv_pop(at) == 0u, "queue empty");

    at += 5000u;
    wr_le32(t_node_c + NODE_OFF_RTC_SEC, flood_ts + 5u);
    wr_le32(t_node_c + NODE_OFF_LAT, 12345678u);
    wr_le32(t_node_c + NODE_OFF_LAT + 4u, 23456789u);
    t_node_c[NODE_OFF_ADVERT_LOC_POLICY] = ADVERT_LOC_PREFS;
    t_adv_poll(at, 0u);
    expect_cond("periodic: second timer sends distinctly signed zero-hop local",
                t_adv_pop(at) == 1u && t_adv_wire(MC_ROUTE_DIRECT, 1u) &&
                (t_adv_pkt[PKT_OFF_PATH_LEN] & MC_PATH_HASH_COUNT_MASK) == 0u &&
                (t_adv_pkt[PKT_OFF_PATH_LEN] >> 6) == g_comp_hash_mode &&
                rd_le16(t_adv_pkt + PKT_OFF_TC0) == 0u && rd_le16(t_adv_pkt + PKT_OFF_TC1) == 0u &&
                rd_le32(t_adv_pkt + PKT_OFF_PAYLOAD + 32u) == flood_ts + 5u &&
                rd_le32(t_adv_pkt + PKT_OFF_PAYLOAD + 101u) == 12345678u, "signed zero-hop with location");

    (void)comp_bin_cmd(manual_flood, sizeof(manual_flood));
    expect_cond("periodic: manual flood still uses phone unscoped override",
                t_out[3] == RESP_CODE_OK && t_adv_pop(at) == 1u &&
                t_adv_wire(MC_ROUTE_FLOOD, 1u), "manual flood");
    (void)comp_bin_cmd(manual_local, sizeof(manual_local));
    expect_cond("periodic: manual advert still uses zero-hop direct",
                t_out[3] == RESP_CODE_OK && t_adv_pop(at) == 1u &&
                t_adv_wire(MC_ROUTE_DIRECT, 1u), "manual local");
    (void)comp_bin_cmd(default_scope, sizeof(default_scope));
    memset(g_comp_scope_key, 0, 16u);

    /* Live reconfiguration resets this timer, and filling the queue must not overwrite
     * unrelated traffic, create extra packets, or give up on the due advert. */
    comp_cmd("set flood.advert.interval 0");
    comp_cmd("set advert.interval 60");
    t_adv_poll(at, 0u);
    at += hour - 1u;
    t_adv_poll(at, 0u);
    expect_cond("periodic: setting change starts a fresh local countdown", t_adv_pop(at) == 0u, "queue empty");

    (void)comp_bin_cmd(manual_local, sizeof(manual_local));
    (void)mc_comp_txq_capture_pending(g_comp_txq, t_node_c, g_comp_tx_pkt);
    u32 fills = 1u;
    while (fills < 7u && mc_comp_txq_push(g_comp_txq, g_comp_tx_pkt)) ++fills;
    expect_cond("periodic: fill real queue to non-ACK capacity", fills == 7u, "7 items");
    ++at;
    t_adv_poll(at, 1u);
    t_adv_poll(at, 0u);
    u32 drained = 0u;
    while (drained < 9u && t_adv_pop(at)) ++drained;
    expect_cond("periodic: inhibited/full queue does not add or clobber traffic", drained == 7u, "7 original items");

    at += 20000u;
    wr_le32(t_node_c + NODE_OFF_RTC_SEC, flood_ts + 25u);
    t_adv_poll(at, 1u);
    expect_cond("periodic: low-power inhibit prevents due advert", t_adv_pop(at) == 0u, "queue empty");
    at += 20000u;
    t_adv_poll(at, 0u);
    t_node_c[NODE_OFF_ADVERT_LOC_POLICY] = ADVERT_LOC_NONE;
    expect_cond("periodic: already-queued location is dropped on opt-out", t_adv_pop(at) == 0u && t_adv_raw_len == 0u,
                "no encoded frame");
    t_adv_poll(at, 0u);
    expect_cond("periodic: do not retry an already-admitted frame", t_adv_pop(at) == 0u, "queue empty");

    at += 3u * hour;
    wr_le32(t_node_c + NODE_OFF_RTC_SEC, flood_ts + 4u * 3600u);
    t_adv_poll(at, 0u);
    expect_cond("periodic: late poll admits just one fresh local advert",
                t_adv_pop(at) == 1u && t_adv_wire(MC_ROUTE_DIRECT, 0u), "one valid no-location advert");
    t_adv_poll(at + 20000u, 0u);
    expect_cond("periodic: no catch-up emissions for missed periods", t_adv_pop(at + 20000u) == 0u, "queue empty");

    /* The USB setter must suppress a scheduled advert even if idle TX was
     * blocked earlier. A manual advert already behind it is retained. */
    at += hour;
    wr_le32(t_node_c + NODE_OFF_RTC_SEC, flood_ts + 5u * 3600u);
    t_adv_poll(at, 0u);
    const TestTxOps cad_ops = { NULL, t19_cad_cb, t_adv_capture, NULL, NULL, NULL };
    comp_cmd("set cad on");
    g_t19_cad_busy_left = 1u;
    t_adv_raw_len = 0u;
    expect_cond("periodic: CAD busy defers existing periodic packet",
                mc_comp_txq_poll(g_comp_txq, t_node_c, at, t_duty, &cad_ops, g_comp_tx_pkt) == 0u &&
                t_adv_raw_len == 0u && g_t19_cad_busy_left == 0u, "no encoded frame");
    static const u8 data[] = { CMD_SEND_RAW_DATA, 0u, 't', 'a', 'i', 'l' };
    (void)comp_bin_cmd(data, sizeof(data));
    expect_cond("periodic: unrelated data queues behind held advert",
                t_out[3] == RESP_CODE_OK &&
                mc_comp_txq_capture_pending(g_comp_txq, t_node_c, g_comp_tx_pkt) == 1u, "second item");
    comp_cmd("set advert.interval 0");
    expect_cond("periodic: disabling cancels CAD-held advert but retains the tail intact",
                t_adv_pop(at) == 1u &&
                mc_packet_parse(t_adv_raw, t_adv_raw_len, t_adv_pkt) != 0u &&
                t_adv_pkt[PKT_OFF_HEADER] == ((MC_PT_RAW_CUSTOM << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT) &&
                rd_le16(t_adv_pkt + PKT_OFF_PAYLOAD_LEN) == sizeof(data) - 2u &&
                memcmp(t_adv_pkt + PKT_OFF_PAYLOAD, data + 2u, sizeof(data) - 2u) == 0 &&
                t_adv_pop(at) == 0u, "only exact tail remains");
    comp_cmd("set flood.advert.interval 0");
    t_adv_poll(at + 20000u, 0u);
    t_adv_poll(at + 170u * hour, 0u);
    expect_cond("periodic: setting both to zero stops both schedules", t_adv_pop(at + 170u * hour) == 0u, "queue empty");
    expect_cond("periodic: disabling persists",
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 2000u, &retry, NULL) == 1u, "saved");
    mc_cli_prefs_reset();
    (void)mc_companion_load_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch);
    n = comp_cmd("get advert.interval");
    expect_eq("periodic: local remains off after reload", t_resp, n, "> 0");
    n = comp_cmd("get flood.advert.interval");
    expect_eq("periodic: flood remains off after reload", t_resp, n, "> 0");
    sec_end();
}

/* ============================================================================
 * 32. BLE Message Delivery (peek->send->commit) & Contact Walk Link Ownership
 * ============================================================================ */
extern u32  mc_companion_push_msg(const u8 *body, u32 body_len);
extern u32  mc_companion_send_next_msg(u32 (*send_body)(const u8 *body, u32 body_len));
extern void mc_companion_ble_sync_request(u32 now_ms, u32 (*send)(const u8 *, u32));
extern u32  mc_companion_ble_sync_poll(u32 now_ms, u32 (*send)(const u8 *, u32));
extern void mc_companion_ble_sync_cancel(void);
extern u32  mc_companion_poll_iter_for_link(u8 link, u8 *out_frame, u32 (*send_fn)(const u8 *, u32));
extern void mc_companion_cancel_iter(u8 owner);
extern u32  g_msgq_head;
extern u32  g_msgq_count;
extern u8   g_comp_ble_msg_sync_pending;
extern u8   g_comp_active_link;
extern u8   g_comp_iter_owner;
extern u32  g_comp_contact_iter;

static u32 s32_ble_accept;
static u32 s32_ble_sent_cnt;
static u8  s32_ble_last[200];
static u32 s32_ble_last_len;

static u32 s32_mock_ble_send(const u8 *buf, u32 len) {
    if (!s32_ble_accept) return 0u;
    if (len > sizeof(s32_ble_last)) len = sizeof(s32_ble_last);
    memcpy(s32_ble_last, buf, len);
    s32_ble_last_len = len;
    s32_ble_sent_cnt++;
    return 1u;
}

static u32 s32_ser_accept;
static u32 s32_ser_sent_cnt;
static u8  s32_ser_last[220];
static u32 s32_ser_last_len;

static u32 s32_mock_ser_send(const u8 *buf, u32 len) {
    if (!s32_ser_accept) return 0u;
    if (len > sizeof(s32_ser_last)) len = sizeof(s32_ser_last);
    memcpy(s32_ser_last, buf, len);
    s32_ser_last_len = len;
    s32_ser_sent_cnt++;
    return 1u;
}

static void s32_test_app_start(u8 owner, u8 other, const char *path) {
    const u8 get[] = { CMD_GET_CONTACTS };
    const u8 start[8] = { CMD_APP_START, 3u };
    u32 (*send)(const u8 *, u32) = owner == 2u ? s32_mock_ble_send : s32_mock_ser_send;
    s32_ser_accept = s32_ble_accept = 1u;
    g_comp_active_link = owner;
    u32 n = comp_bin_cmd(get, sizeof(get));
    expect_cond("app start: owner begins contact walk",
                n == 8u && t_out[3] == RESP_CODE_CONTACTS_START && rd_le32(t_out + 4u) == 3u, path);
    n = mc_companion_poll_iter_for_link(owner, t_out, send);
    expect_cond("app start: owner receives first contact",
                n == 151u && t_out[3] == RESP_CODE_CONTACT && t_out[4] == 0xC0u, path);
    /* The three fixture contacts were added together. Use their wire timestamp. */
    u32 stamp = rd_le32(t_out + 147u);

    g_comp_active_link = other;
    n = comp_bin_cmd(start, sizeof(start));
    expect_cond("app start: other link gets self info", n > 3u && t_out[3] == RESP_CODE_SELF_INFO, path);
    n = mc_companion_poll_iter_for_link(owner, t_out, send);
    expect_cond("app start: owner continues at second contact",
                n == 151u && t_out[3] == RESP_CODE_CONTACT && t_out[4] == 0xC1u, path);
    n = comp_bin_cmd(get, sizeof(get));
    expect_cond("app start: other link cannot take over",
                n >= 5u && t_out[3] == RESP_CODE_ERR && t_out[4] == ERR_CODE_BAD_STATE, path);
    n = mc_companion_poll_iter_for_link(owner, t_out, send);
    expect_cond("app start: owner receives third contact",
                n == 151u && t_out[3] == RESP_CODE_CONTACT && t_out[4] == 0xC2u, path);
    n = mc_companion_poll_iter_for_link(owner, t_out, send);
    expect_cond("app start: owner receives END with timestamp",
                n == 8u && t_out[3] == RESP_CODE_END_OF_CONTACTS &&
                stamp != 0u && rd_le32(t_out + 4u) == stamp && g_comp_iter_owner == 0u, path);

    n = comp_bin_cmd(get, sizeof(get));
    expect_cond("app start: other link can start after END",
                n == 8u && t_out[3] == RESP_CODE_CONTACTS_START, path);
    n = comp_bin_cmd(start, sizeof(start));
    expect_cond("app start: same link releases its own walk",
                n > 3u && t_out[3] == RESP_CODE_SELF_INFO &&
                g_comp_contact_iter == 0u && g_comp_iter_owner == 0u, path);
    mc_companion_cancel_iter(0u);
}

static void test_sec32_ble_sync_and_iter_owner(void) {
    sec_begin("32. BLE Peek-Commit Delivery & Dual-Interface Contact Walk");
    init_nodes();
    g_msgq_head = 0u;
    g_msgq_count = 0u;
    mc_companion_ble_sync_cancel();
    mc_companion_cancel_iter(0u);

    /* Push 3 distinct messages M1, M2, M3 */
    const u8 m1[5] = { 0x07u, 'M', 'S', 'G', '1' };
    const u8 m2[5] = { 0x07u, 'M', 'S', 'G', '2' };
    const u8 m3[5] = { 0x07u, 'M', 'S', 'G', '3' };
    expect_cond("ble_sync: enqueue 3 messages",
                mc_companion_push_msg(m1, 5u) == 1u &&
                mc_companion_push_msg(m2, 5u) == 1u &&
                mc_companion_push_msg(m3, 5u) == 1u &&
                g_msgq_count == 3u, "3");

    /* BLE TX busy -> message MUST stay at head, pending retry active */
    s32_ble_accept = 0u;
    s32_ble_sent_cnt = 0u;
    mc_companion_ble_sync_request(1000u, s32_mock_ble_send);
    expect_cond("ble_sync: busy BLE keeps head intact",
                g_msgq_count == 3u && g_comp_ble_msg_sync_pending == 1u && s32_ble_sent_cnt == 0u,
                "kept");
    expect_cond("ble_sync: poll while still busy stays pending",
                mc_companion_ble_sync_poll(1200u, s32_mock_ble_send) == 1u && g_msgq_count == 3u,
                "still_pending");

    /* BLE TX frees -> M1 delivered once, FIFO preserved */
    s32_ble_accept = 1u;
    expect_cond("ble_sync: poll delivers M1 when BLE frees",
                mc_companion_ble_sync_poll(1250u, s32_mock_ble_send) == 0u &&
                g_msgq_count == 2u && s32_ble_sent_cnt == 1u &&
                s32_ble_last_len == 5u && memcmp(s32_ble_last, m1, 5u) == 0,
                "M1");

    /* M2, M3, then NO_MORE_MSGS in exact order */
    mc_companion_ble_sync_request(1300u, s32_mock_ble_send);
    expect_cond("ble_sync: M2 delivered in order",
                g_msgq_count == 1u && s32_ble_sent_cnt == 2u && memcmp(s32_ble_last, m2, 5u) == 0,
                "M2");
    mc_companion_ble_sync_request(1350u, s32_mock_ble_send);
    expect_cond("ble_sync: M3 delivered in order",
                g_msgq_count == 0u && s32_ble_sent_cnt == 3u && memcmp(s32_ble_last, m3, 5u) == 0,
                "M3");
    mc_companion_ble_sync_request(1400u, s32_mock_ble_send);
    expect_cond("ble_sync: empty queue sends NO_MORE_MSGS",
                s32_ble_sent_cnt == 4u && s32_ble_last_len == 1u &&
                s32_ble_last[0] == RESP_CODE_NO_MORE_MSGS, "none");

    /* Retry timeout expires pending flag WITHOUT dropping queued message */
    mc_companion_push_msg(m1, 5u);
    s32_ble_accept = 0u;
    mc_companion_ble_sync_request(0xFFFFFF00u, s32_mock_ble_send);
    expect_cond("ble_sync: timeout across u32 wrap clears pending but keeps M1",
                mc_companion_ble_sync_poll(0xFFFFFF00u + 500u, s32_mock_ble_send) == 0u &&
                g_comp_ble_msg_sync_pending == 0u && g_msgq_count == 1u, "wrap_safe");

    /* Dual-interface contact walk isolation */
    g_comp_contact_cnt = 0u;
    u8 fin[140], fout[260];
    for (u32 i = 0u; i < 3u; i++) {
        memset(fin, 0, sizeof(fin));
        fin[0] = '<'; fin[1] = 132u; fin[2] = 0u; fin[3] = CMD_ADD_UPDATE_CONTACT;
        fin[4] = (u8)(0xC0u + i); fin[36] = 1u; fin[103] = (u8)('A' + i);
        mc_companion_handle_frame(t_node_c, fin, 135u, fout, sizeof(fout));
    }
    s32_test_app_start(2u, 1u, "BLE then Serial");
    s32_test_app_start(1u, 2u, "Serial then BLE");
    s32_test_app_start(2u, 0u, "BLE then implicit Serial");

    u8 gc[4] = { '<', 1u, 0u, CMD_GET_CONTACTS };
    g_comp_active_link = 2u; /* COMP_LINK_BLE */
    u32 rn = mc_companion_handle_frame(t_node_c, gc, 4u, fout, sizeof(fout));
    expect_cond("iter: BLE starts contact walk",
                rn >= 8u && fout[3] == RESP_CODE_CONTACTS_START &&
                g_comp_iter_owner == 2u && g_comp_contact_iter == 1u, "ble_owner");

    /* Serial attempting concurrent walk MUST be refused without clobbering BLE cursor */
    g_comp_active_link = 1u; /* COMP_LINK_SERIAL */
    rn = mc_companion_handle_frame(t_node_c, gc, 4u, fout, sizeof(fout));
    expect_cond("iter: concurrent Serial walk rejected with BAD_STATE",
                rn >= 5u && fout[3] == RESP_CODE_ERR && fout[4] == ERR_CODE_BAD_STATE &&
                g_comp_iter_owner == 2u && g_comp_contact_iter == 1u, "rejected");

    /* Polling Serial link MUST NOT emit BLE-owned contacts */
    s32_ser_accept = 1u;
    s32_ser_sent_cnt = 0u;
    expect_cond("iter: Serial poll does not hijack BLE walk",
                mc_companion_poll_iter_for_link(1u, fout, s32_mock_ser_send) == 0u &&
                s32_ser_sent_cnt == 0u && g_comp_contact_iter == 1u, "isolated");

    /* Busy BLE TX MUST NOT advance contact cursor */
    s32_ble_accept = 0u;
    s32_ble_sent_cnt = 0u;
    expect_cond("iter: busy BLE does not skip contact 0",
                mc_companion_poll_iter_for_link(2u, fout, s32_mock_ble_send) == 0u &&
                g_comp_contact_iter == 1u, "no_skip");

    /* Free BLE TX -> drains all 3 contacts + END_OF_CONTACTS and releases ownership */
    s32_ble_accept = 1u;
    u32 got = 0u;
    for (u32 step = 0u; step < 3u; step++) {
        u32 n = mc_companion_poll_iter_for_link(2u, fout, s32_mock_ble_send);
        if (n > 0u && s32_ble_last[3] == RESP_CODE_CONTACT && s32_ble_last[4] == (u8)(0xC0u + step)) got++;
    }
    u32 end_n = mc_companion_poll_iter_for_link(2u, fout, s32_mock_ble_send);
    expect_cond("iter: BLE receives all 3 contacts in order + END_OF_CONTACTS",
                got == 3u && end_n > 0u && s32_ble_last[3] == RESP_CODE_END_OF_CONTACTS &&
                g_comp_contact_iter == 0u && g_comp_iter_owner == 0u, "drained");

    /* Cancel on BLE disconnect frees walk for Serial */
    g_comp_active_link = 2u;
    mc_companion_handle_frame(t_node_c, gc, 4u, fout, sizeof(fout));
    mc_companion_cancel_iter(2u);
    g_comp_active_link = 1u;
    rn = mc_companion_handle_frame(t_node_c, gc, 4u, fout, sizeof(fout));
    expect_cond("iter: BLE disconnect cancel lets Serial start walk",
                rn >= 8u && fout[3] == RESP_CODE_CONTACTS_START && g_comp_iter_owner == 1u,
                "serial_ok");

    /* #04: Busy Serial TX MUST NOT skip contact 0; once ready drains all 3 + END_OF_CONTACTS */
    s32_ser_accept = 0u;
    s32_ser_sent_cnt = 0u;
    expect_cond("iter: busy Serial does not skip contact 0",
                mc_companion_poll_iter_for_link(1u, fout, s32_mock_ser_send) == 0u &&
                s32_ser_sent_cnt == 0u && g_comp_contact_iter == 1u, "ser_no_skip");
    s32_ser_accept = 1u;
    u32 sgot = 0u;
    for (u32 step = 0u; step < 3u; step++) {
        u32 n = mc_companion_poll_iter_for_link(1u, fout, s32_mock_ser_send);
        if (n > 0u && s32_ser_last[3] == RESP_CODE_CONTACT && s32_ser_last[4] == (u8)(0xC0u + step)) sgot++;
    }
    u32 send_n = mc_companion_poll_iter_for_link(1u, fout, s32_mock_ser_send);
    expect_cond("iter: Serial receives all 3 contacts in order + END_OF_CONTACTS",
                sgot == 3u && send_n > 0u && s32_ser_last[3] == RESP_CODE_END_OF_CONTACTS &&
                g_comp_contact_iter == 0u && g_comp_iter_owner == 0u, "ser_drained");

    /* BLE sent A, then stalled on B. Serial removes A and shifts B into its slot. */
    u8 remove[33] = { CMD_REMOVE_CONTACT, 0xC0u };
    g_comp_active_link = 2u;
    mc_companion_handle_frame(t_node_c, gc, sizeof(gc), fout, sizeof(fout));
    rn = mc_companion_poll_iter_for_link(2u, fout, s32_mock_ble_send);
    expect_cond("iter delete: BLE delivered A",
                rn == 151u && fout[3] == RESP_CODE_CONTACT && fout[4] == 0xC0u, "A");
    s32_ble_accept = 0u;
    expect_cond("iter delete: B still pending",
                mc_companion_poll_iter_for_link(2u, fout, s32_mock_ble_send) == 0u, "busy");
    g_comp_active_link = 1u;
    rn = comp_bin_cmd(remove, sizeof(remove));
    expect_cond("iter delete: serial removes A during BLE walk",
                rn == 4u && t_out[3] == RESP_CODE_OK && g_comp_iter_owner == 2u, "removed");
    s32_ble_accept = 1u;
    rn = mc_companion_poll_iter_for_link(2u, fout, s32_mock_ble_send);
    expect_cond("iter delete: retry delivers shifted B",
                rn == 151u && fout[3] == RESP_CODE_CONTACT && fout[4] == 0xC1u, "B");
    rn = mc_companion_poll_iter_for_link(2u, fout, s32_mock_ble_send);
    expect_cond("iter delete: C follows B",
                rn == 151u && fout[3] == RESP_CODE_CONTACT && fout[4] == 0xC2u, "C");
    rn = mc_companion_poll_iter_for_link(2u, fout, s32_mock_ble_send);
    expect_cond("iter delete: BLE walk ends once",
                rn == 8u && fout[3] == RESP_CODE_END_OF_CONTACTS && g_comp_iter_owner == 0u, "end");

    /* Removing the next unsent record must not rewind to the previous one. */
    mc_companion_handle_frame(t_node_c, gc, sizeof(gc), fout, sizeof(fout));
    rn = mc_companion_poll_iter_for_link(1u, fout, s32_mock_ser_send);
    expect_cond("iter delete: serial delivered B",
                rn == 151u && fout[3] == RESP_CODE_CONTACT && fout[4] == 0xC1u, "B");
    remove[1] = 0xC2u;
    comp_bin_cmd(remove, sizeof(remove));
    rn = mc_companion_poll_iter_for_link(1u, fout, s32_mock_ser_send);
    expect_cond("iter delete: deleting pending C does not repeat B",
                rn == 8u && fout[3] == RESP_CODE_END_OF_CONTACTS && g_comp_contact_iter == 0u, "end");

    /* #04: Serial CMD_SYNC_NEXT_MESSAGE peek->send->commit (busy USB must not drop head) */
    g_msgq_head = 0u;
    g_msgq_count = 0u;
    mc_companion_push_msg(m1, 5u);
    mc_companion_push_msg(m2, 5u);
    u32 saved_head = g_msgq_head;
    s32_ser_accept = 0u;
    s32_ser_sent_cnt = 0u;
    expect_cond("ser_sync: busy Serial keeps M1 at head",
                mc_companion_send_next_msg(s32_mock_ser_send) == 0u &&
                g_msgq_count == 2u && g_msgq_head == saved_head && s32_ser_sent_cnt == 0u,
                "ser_kept");
    s32_ser_accept = 1u;
    expect_cond("ser_sync: ready Serial commits M1 once",
                mc_companion_send_next_msg(s32_mock_ser_send) == 1u &&
                g_msgq_count == 1u && s32_ser_sent_cnt == 1u &&
                s32_ser_last_len == 5u && memcmp(s32_ser_last, m1, 5u) == 0,
                "ser_M1");
    expect_cond("ser_sync: ready Serial commits M2 next",
                mc_companion_send_next_msg(s32_mock_ser_send) == 1u &&
                g_msgq_count == 0u && s32_ser_sent_cnt == 2u &&
                s32_ser_last_len == 5u && memcmp(s32_ser_last, m2, 5u) == 0,
                "ser_M2");
    expect_cond("ser_sync: empty queue sends NO_MORE_MSGS on Serial",
                mc_companion_send_next_msg(s32_mock_ser_send) == 1u &&
                s32_ser_last_len == 1u && s32_ser_last[0] == RESP_CODE_NO_MORE_MSGS,
                "ser_none");

    mc_companion_cancel_iter(0u);
    g_comp_active_link = 1u;
    sec_end();
}

/* ============================================================================
 * 33. Chained tempradio Save Safety, Unified GPS State & Read-Only Dirty Guard
 * ============================================================================ */
static void test_sec33_tempradio_gps_readonly(void) {
    sec_begin("33. Chained tempradio, GPS Consistency & Read-Only Dirty Guard");
    memset(g_con_flash, 0xFF, sizeof(g_con_flash));
    init_nodes();
    mc_cli_prefs_reset();

    /* 1) Chained tempradio: save during 2s pending phase (state==1, saved==1) must keep permanent freq */
    rptr_cmd("set radio 869.525,250,11,5");
    rptr_cmd("tempradio 868.1,125,9,5,10");
    mc_cli_tempradio_tick(t_node_r, 1000u); /* arm 2s deadline */
    mc_cli_tempradio_tick(t_node_r, 3100u); /* apply temp #1: state=2, saved=1 */
    expect_cond("tempradio: #1 applied (868.1 MHz)",
                rd_le32(t_node_r + NODE_OFF_RADIO + RCFG_OFF_FREQ_HZ) == 868100000u, "868.1");
    /* Issue second tempradio -> enters state=1 while node->radio is still 868.1 MHz */
    rptr_cmd("tempradio 915.0,125,8,5,10");
    rptr_cmd("set name ChainSafe");
    expect_cond("tempradio: save prefs during chained state==1 succeeds",
                mc_repeater_save_prefs(t_node_r, &k_con_fl, 0u, g_con_scratch) == 1u, "saved");
    /* Simulated reboot -> reload from flash must restore permanent 869.525 MHz, NOT 868.1 MHz! */
    init_nodes();
    mc_cli_prefs_reset();
    mc_repeater_save_identity(t_node_r, &k_con_fl, 0u);
    mc_repeater_load_mcrs_flash(t_node_r, &k_con_fl, 0u, g_con_scratch);
    expect_cond("tempradio: reboot keeps permanent 869.525 MHz (not temp 868.1)",
                rd_le32(t_node_r + NODE_OFF_RADIO + RCFG_OFF_FREQ_HZ) == 869525000u, "869.525");

    /* 2) GPS CLI <-> custom var consistency and OFF != fix:1 */
    init_nodes();
    mc_cli_prefs_reset();
    u32 n = comp_cmd("gps off");
    expect_eq("gps: cli gps off", t_resp, n, "OK");
    n = comp_cmd("gps diag");
    expect_eq("gps: diag while OFF reports req:0 fix:0 sats:0", t_resp, n, "req:0 fix:0 sats:0");
    n = comp_cmd("gps setloc");
    expect_eq("gps: setloc while OFF reports no fix", t_resp, n, "no fix");
    {
        u8 cv_get[4] = { '<', 1u, 0u, CMD_GET_CUSTOM_VARS };
        u8 cv_out[160];
        u32 cn = mc_companion_handle_frame(t_node_c, cv_get, 4u, cv_out, sizeof(cv_out));
        expect_cond("gps: custom vars reflects gps:0 after cli gps off",
                    cn > 8u && memcmp(cv_out + 4u, "gps:0", 5u) == 0, "gps:0");
        u8 cv_set[10] = { '<', 6u, 0u, CMD_SET_CUSTOM_VAR, 'g', 'p', 's', ':', '1', 0u };
        cn = mc_companion_handle_frame(t_node_c, cv_set, 9u, cv_out, sizeof(cv_out));
        expect_cond("gps: custom var gps:1 accepted", cn >= 4u && cv_out[3] == RESP_CODE_OK, "ok");
    }
    n = comp_cmd("gps");
    expect_eq("gps: cli reflects custom var gps:1", t_resp, n, "> on (active)");
    n = comp_cmd("gps diag");
    expect_eq("gps: diag while ON no-fix reports req:1 fix:0 sats:0", t_resp, n, "req:1 fix:0 sats:0");

    /* 3) Read-only CLI commands MUST NOT dirty prefs or trigger flash writes */
    memset(g_con_flash, 0xFF, sizeof(g_con_flash));
    TestPersistRetry retry = { 0u, 0u };
    (void)mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 1000u, &retry, NULL);
    comp_cmd("gps");
    comp_cmd("gps advert");
    comp_cmd("gps period");
    comp_cmd("gps firstfix");
    comp_cmd("gps diag");
    comp_cmd("gps setloc");
    comp_cmd("get radio");
    comp_cmd("get name");
    expect_cond("readonly: read commands leave prefs clean (0 flash writes)",
                mc_companion_flush_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch, 2000u, &retry, NULL) == 0u,
                "clean");

    /* 4) Companion 6-digit Hz frequency persistence (500 Hz remainder survives reboot) */
    wr_le32(t_node_c + NODE_OFF_RADIO + RCFG_OFF_FREQ_HZ, 869618500u);
    expect_cond("freq6: comp save 869.618500 MHz",
                mc_companion_save_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch) == 1u, "saved");
    wr_le32(t_node_c + NODE_OFF_RADIO + RCFG_OFF_FREQ_HZ, 869525000u);
    expect_cond("freq6: comp reload restores exact 869618500 Hz",
                mc_companion_load_prefs(t_node_c, &k_con_fl, 0u, g_con_scratch) == 1u &&
                rd_le32(t_node_c + NODE_OFF_RADIO + RCFG_OFF_FREQ_HZ) == 869618500u, "869618500");

    /* 5) B1: Spooler clock_qual must NOT trust unsynced/approx RTC even if >= 1.7e9 */
    {
        extern u8   g_spool_server[];
        extern void mc_spool_server_init(void *srv);
        extern u32  mc_spool_clock_sample(void *srv, const void *node, u32 now_ms, u8 *out_cq);
        extern void mc_timesync_note_set(const void *node, u32 clock_state);
        u8 cq = 99u;
        mc_spool_server_init(g_spool_server);
        wr_le32(t_node_r + NODE_OFF_RTC_SEC, 1770000500u);
        mc_timesync_note_set(t_node_r, 0u); /* TIME_CLOCK_UNKNOWN */
        u32 ts0 = mc_spool_clock_sample(g_spool_server, t_node_r, 42000u, &cq);
        expect_cond("b1_clock: UNKNOWN rtc>=1.7e9 yields cq=0 uptime",
                    cq == 0u && ts0 == 42u, "cq0_unknown");
        mc_timesync_note_set(t_node_r, 1u); /* TIME_CLOCK_APPROX */
        u32 ts1 = mc_spool_clock_sample(g_spool_server, t_node_r, 43000u, &cq);
        expect_cond("b1_clock: APPROX rtc>=1.7e9 yields cq=0 uptime",
                    cq == 0u && ts1 == 43u, "cq0_approx");
        mc_timesync_note_set(t_node_r, 2u); /* TIME_CLOCK_TRUSTED */
        u32 ts2 = mc_spool_clock_sample(g_spool_server, t_node_r, 44000u, &cq);
        expect_cond("b1_clock: TRUSTED rtc>=1.7e9 yields cq=2 UTC",
                    cq == 2u && ts2 == 1770000500u, "cq2_trusted");
        mc_timesync_note_set(t_node_r, 0u);
    }
    sec_end();
}

extern u32  g_comp_contact_floor;
extern u32  mc_companion_rx_packet(void *node, const void *pkt, u8 *push, void *reply);
extern u32  mc_companion_poll_iter_frame(u8 *out_frame);

static void contact_sync_start(u32 since, u8 *out) {
    u8 cmd[5] = { CMD_GET_CONTACTS };
    wr_le32(cmd + 1u, since);
    expect_cond("contacts: start", t20_comp_cmd(cmd, sizeof(cmd), out, 260u) == 8u &&
                out[3] == RESP_CODE_CONTACTS_START, "start");
}

static void test_contact_sync_interleaved(void) {
    sec_begin("Contacts edited on the other link while streaming");
    init_nodes();
    u8 out[260], add[36] = { CMD_ADD_UPDATE_CONTACT, 1u };
    add[33] = MC_ADV_TYPE_CHAT;
    const u32 now = 1850000000u;
    g_comp_active_link = 1u;
    g_comp_contact_cnt = g_comp_contact_floor = 0u;
    wr_le32(t_node_c + NODE_OFF_RTC_SEC, now);
    for (add[1] = 1u; add[1] <= 2u; ++add[1])
        t20_comp_cmd(add, sizeof(add), out, sizeof(out));
    contact_sync_start(0u, out);
    expect_cond("contacts: streamed A", mc_companion_poll_iter_frame(out) == 151u &&
                out[4] == 1u && out[37] == 0u, "old A");
    g_comp_active_link = 2u;
    add[34] = 1u;
    for (add[1] = 1u; add[1] <= 2u; ++add[1]) {
        wr_le32(t_node_c + NODE_OFF_RTC_SEC, now + add[1]);
        t20_comp_cmd(add, sizeof(add), out, sizeof(out));
    }
    g_comp_active_link = 1u;
    expect_cond("contacts: streamed B", mc_companion_poll_iter_frame(out) == 151u &&
                out[4] == 2u && out[37] == 1u, "live B");
    expect_cond("contacts: cursor cannot pass edited A", mc_companion_poll_iter_frame(out) == 8u &&
                out[3] == RESP_CODE_END_OF_CONTACTS && rd_le32(out + 4u) == now, "bounded END");
    contact_sync_start(rd_le32(out + 4u), out);
    expect_cond("contacts: recover A and converge", mc_companion_poll_iter_frame(out) == 151u &&
                out[4] == 1u && out[37] == 1u && mc_companion_poll_iter_frame(out) == 151u &&
                out[4] == 2u && mc_companion_poll_iter_frame(out) == 8u &&
                rd_le32(out + 4u) == now + 2u, "next sync");
    contact_sync_start(now + 2u, out);
    expect_cond("contacts: no repeated changes", mc_companion_poll_iter_frame(out) == 8u, "empty");
    sec_end();
}

static void test_sec34_contact_clock(void) {
    sec_begin("34. Incremental contacts across a stale clock restore");
    init_nodes();
    const u32 base = 0x9C000u, size = 0x38000u; /* T096 */
    const u32 now = 1780000000u, old = now - 5u * 86400u;
    u8 id[96] = { 1u }, clock[4], out[260];
    u8 add[36] = { CMD_ADD_UPDATE_CONTACT, 0xA1u };
    add[33] = MC_ADV_TYPE_CHAT;
    memset(g_con_flash, 0xff, sizeof(g_con_flash));
    g_cfl_addr_bias = 0x92000u;
    g_comp_contact_cnt = g_comp_mclg_off = g_comp_contact_floor = 0u;
    wr_le32(clock, old);
    expect_cond("contacts: seed identity and old clock",
                mc_storage_save_pair_safe(&k_con_fl, base, base + 0x1000u, id, sizeof(id)) &&
                mc_storage_save_pair_safe(&k_con_fl, base + 0x6000u, base + 0x7000u, clock, sizeof(clock)), "seed");

    /* B determines the client's cursor. Looking only at A's old lastmod is insufficient. */
    wr_le32(t_node_c + NODE_OFF_RTC_SEC, now - 120u);
    t20_comp_cmd(add, sizeof(add), out, sizeof(out));
    add[1] = 0xB2u;
    wr_le32(t_node_c + NODE_OFF_RTC_SEC, now);
    t20_comp_cmd(add, sizeof(add), out, sizeof(out));
    expect_cond("contacts: save two contacts", g_comp_contact_cnt == 2u &&
                mc_companion_save_contacts(&k_con_fl, base, size), "snapshot");
    contact_sync_start(0u, out);
    expect_cond("contacts: full sync before reboot",
                mc_companion_poll_iter_frame(out) == 151u && out[4] == 0xA1u &&
                mc_companion_poll_iter_frame(out) == 151u && out[4] == 0xB2u &&
                mc_companion_poll_iter_frame(out) == 8u && out[3] == RESP_CODE_END_OF_CONTACTS &&
                rd_le32(out + 4u) == now, "initial cursor");

    memset(t_node_c, 0, sizeof(t_node_c));
    t_node_c[NODE_OFF_BOARD_ID] = BOARD_T096;
    memset(g_comp_contacts, 0, COMP_MAX_CONTACTS * COMP_CONT_STRIDE);
    g_comp_contact_cnt = g_comp_mclg_off = g_comp_contacts_dirty = g_comp_contact_floor = 0u;
#if defined(ARCH_ARM)
    extern u32 mc_companion_load_mcrs_flash(void *, const void *, u8 *, u32 *);
    u32 lna = 0u;
    u32 loaded = mc_companion_load_mcrs_flash(t_node_c, &k_con_fl, g_con_scratch, &lna);
#else
    extern u32 mc_companion_load_mcrs_flash(void *, const void *, u32, u32, u8 *);
    u32 loaded = mc_companion_load_mcrs_flash(t_node_c, &k_con_fl, base, size, g_con_scratch);
#endif
    g_cfl_addr_bias = 0u;
    expect_cond("contacts: actual clock and contact journals restored", loaded && g_comp_contact_cnt == 2u &&
                rd_le32(t_node_c + NODE_OFF_RTC_SEC) == old + 1u, "old RTC");

    /* A newer advert is admitted before the phone can correct the RTC. */
    memset(t_adv_pkt, 0, sizeof(t_adv_pkt));
    u8 *pay = t_adv_pkt + PKT_OFF_PAYLOAD;
    wr_le16(t_adv_pkt + PKT_OFF_PAYLOAD_LEN, 102u);
    pay[0] = 0xA1u;
    wr_le32(pay + 32u, now + 30u);
    pay[100] = MC_ADV_TYPE_CHAT | MC_ADV_NAME_MASK;
    pay[101] = 'Z';
    t_adv_pkt[PKT_OFF_HEADER] = (MC_PT_ADVERT << MC_PH_TYPE_SHIFT) | MC_ROUTE_FLOOD;
    mc_companion_rx_packet(t_node_c, t_adv_pkt, out, 0);
    expect_cond("contacts: accepted advert without changing RTC", g_comp_contacts_dirty &&
                g_comp_contacts[32] == 'Z' && rd_le32(t_node_c + NODE_OFF_RTC_SEC) == old + 1u, "accepted");
    contact_sync_start(now, out);
    u32 n = mc_companion_poll_iter_frame(out);
    expect_cond("contacts: changed A survives reboot clock rollback", n == 151u && out[3] == RESP_CODE_CONTACT &&
                out[4] == 0xA1u && out[103] == 'Z' && rd_le32(out + 135u) == now + 30u &&
                rd_le32(out + 147u) > now, "new A");
    u32 stamp = n == 151u ? rd_le32(out + 147u) : now;
    expect_cond("contacts: no unchanged B, cursor follows A", mc_companion_poll_iter_frame(out) == 8u &&
                out[3] == RESP_CODE_END_OF_CONTACTS && rd_le32(out + 4u) == stamp, "cursor");
    mc_companion_rx_packet(t_node_c, t_adv_pkt, out, 0); /* Replay must stay filtered. */
    contact_sync_start(stamp, out);
    expect_cond("contacts: unchanged sync is empty", mc_companion_poll_iter_frame(out) == 8u &&
                out[3] == RESP_CODE_END_OF_CONTACTS, "empty");

    /* A client-supplied future 'since' is a filter, never a source of time. */
    contact_sync_start(0xFFFFFFFFu, out);
    expect_cond("contacts: future filter", mc_companion_poll_iter_frame(out) == 8u &&
                out[3] == RESP_CODE_END_OF_CONTACTS, "empty");
    u8 reset[33] = { CMD_RESET_PATH, 0xB2u };
    t20_comp_cmd(reset, sizeof(reset), out, sizeof(out));
    contact_sync_start(stamp, out);
    expect_cond("contacts: path reset while clock still lags",
                mc_companion_poll_iter_frame(out) == 151u && out[4] == 0xB2u &&
                out[38] == OUT_PATH_UNKNOWN && rd_le32(out + 147u) == stamp + 1u &&
                mc_companion_poll_iter_frame(out) == 8u && rd_le32(out + 4u) == stamp + 1u, "B only");

    /* Once the clock catches up, prefer RTC seconds again. */
    u8 time_cmd[5] = { CMD_SET_DEVICE_TIME };
    wr_le32(time_cmd + 1u, now + 60u);
    t20_comp_cmd(time_cmd, sizeof(time_cmd), out, sizeof(out));
    add[34] = 1u;
    t20_comp_cmd(add, sizeof(add), out, sizeof(out));
    contact_sync_start(stamp + 1u, out);
    expect_cond("contacts: real time resumes", mc_companion_poll_iter_frame(out) == 151u &&
                out[4] == 0xB2u && rd_le32(out + 147u) == now + 60u &&
                mc_companion_poll_iter_frame(out) == 8u && rd_le32(out + 4u) == now + 60u, "RTC");
    add[34] = 2u;
    t20_comp_cmd(add, sizeof(add), out, sizeof(out));
    add[34] = 3u;
    t20_comp_cmd(add, sizeof(add), out, sizeof(out));
    contact_sync_start(now + 60u, out);
    expect_cond("contacts: same-second edits advance once per sync",
                mc_companion_poll_iter_frame(out) == 151u && out[4] == 0xB2u && out[37] == 3u &&
                rd_le32(out + 147u) == now + 61u && mc_companion_poll_iter_frame(out) == 8u &&
                rd_le32(out + 4u) == now + 61u && rd_le32(t_node_c + NODE_OFF_RTC_SEC) == now + 60u, "B changed");
    /* Remove the newest record, reload with an old clock, then remove the
     * final record too. Neither snapshot may lose the phone's cursor. */
    g_cfl_addr_bias = 0x92000u;
    u8 remove[33] = { CMD_REMOVE_CONTACT, 0xB2u };
    for (u32 left = 1u; ; --left) {
        expect_cond("contacts: delete newest", t20_comp_cmd(remove, sizeof(remove), out, sizeof(out)) == 4u &&
                    out[3] == RESP_CODE_OK && g_comp_contact_cnt == left, "remove");
        expect_cond("contacts: save after removal", mc_companion_save_contacts(&k_con_fl, base, size), "save");
        g_comp_contact_cnt = g_comp_mclg_off = g_comp_contact_floor = 0u;
        memset(g_comp_contacts, 0, COMP_MAX_CONTACTS * COMP_CONT_STRIDE);
        expect_cond("contacts: restored cursor after removal",
                    mc_companion_load_contacts(&k_con_fl, base, size, g_con_scratch) &&
                    g_comp_contact_cnt == left && g_comp_contact_floor == now + 61u, "reload");
        if (!left) break;
        remove[1] = 0xA1u;
    }
    g_cfl_addr_bias = 0u;
    wr_le32(t_node_c + NODE_OFF_RTC_SEC, old);
    t20_comp_cmd(add, sizeof(add), out, sizeof(out));
    contact_sync_start(now + 61u, out);
    expect_cond("contacts: first new edit after empty reboot", mc_companion_poll_iter_frame(out) == 151u &&
                rd_le32(out + 147u) == now + 62u && mc_companion_poll_iter_frame(out) == 8u, "visible");
    sec_end();
}

void test_main(void) {
    t_puts("=== MeshCore Full Console API (CLI) Test Suite ===\n");
    init_nodes();

    test_sec01_operational();
    test_sec02_time_clock();
    test_sec03_info_identity_acl();
    test_sec04_radio();
    test_sec05_routing_flood();
    test_sec06_neighbors();
    test_sec07_stats_logging();
    test_sec08_regions();
    test_sec09_gps();
    test_sec10_sensors();
    test_sec11_power_hw();
    test_sec12_bridge();
    test_sec13_wifi_mqtt();
    test_sec14_fw_ota();
    test_sec15_room_server();
    test_sec16_companion_cli();
    test_sec17_persistence();
    test_sec18_runtime();
    test_sec19_issues_regression();
    test_sec20_issues_14_24();
    test_sec21_issues_25_30();
    test_sec22_issues_31_32();
    test_sec23_issues_33_35();
    test_sec24_led_off_tx();
    test_sec25_batt_cutoff();
    test_sec26_binary_radio_persistence();
    test_sec27_restore_durability();
    test_sec28_cli_prefs();
    test_sec29_rtc_millis();
    test_sec30_gps_guard();
    test_contact_record_fields();
    test_contact_partial_then_advert();
    test_sec26_comp_full_persistence();
    test_sec31_periodic_comp_adverts();
    test_sec32_ble_sync_and_iter_owner();
    test_sec33_tempradio_gps_readonly();
    test_sec34_contact_clock();
    test_contact_sync_interleaved();

    t_puts("\n=== CONSOLE API SUMMARY: PASS=");
    t_put_u32(g_total_pass);
    t_puts(" FAIL=");
    t_put_u32(g_total_fail);
    t_puts(" TOTAL=");
    t_put_u32(g_total_pass + g_total_fail);
    t_puts(" ===\n");

    sys_exit(g_total_fail == 0u ? 0 : 1);
}
