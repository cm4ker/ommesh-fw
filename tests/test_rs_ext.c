/* ============================================================================
 * Unified Freestanding C MeshCore-RS Extensions Test Suite (ARM/RV32/Xtensa)
 * Replaces tests/{arm,rv32,xtensa}/test_rs_ext.S (~11,000+ lines -> 1 file)
 *
 * Links REAL arch/<isa>/{crypto,core,proto} modules (no stubs).
 * Covers every Phase 2 meshcore-rs extension and bug fix:
 *   #58 #50 #32 #57 #49 #22 #23 #28 #31 #34 #37 #42 #43 #48 #51 #54 #55 #59
 *   dyncr, MCRS v3, 32-ACK, flood.guard, pass throttle, regions, Room Server,
 *   signed TimeSync, Bridge, MQTT/WS/JWT, safe flash log/pair, LittleFS v1,
 *   Crash log, Noise floor, CayenneLPP, INA219/226/BME280/SHT3x/DS3231/desc,
 *   GPS NMEA coherence, UI button/render.
 * ============================================================================ */
#include "test_harness.h"
#include "mc_noise_floor.h"

/* ---------- Core & Crypto prototypes (identical across all 3 ISAs) ---------- */
extern void mc_sha256(const u8 *data, u32 len, u8 *out32);
extern void mc_ed25519_from_seed(const u8 *seed32, u8 *prv64, u8 *pub32);
extern void mc_ed25519_sign(const u8 *prv64, const u8 *pub32, const u8 *msg, u32 len, u8 *sig64);
extern u32  mc_ed25519_verify(const u8 *pub32, const u8 *msg, u32 len, const u8 *sig64);
extern u32  mc_encrypt_then_mac(const u8 *secret32, u8 *out_buf, const u8 *plain, u32 plain_len);
extern u32  mc_advert_build_packet(void *node, void *out_pkt);
extern u32  mc_advert_verify_packet(const void *pkt);
extern u32  mc_mesh_route_rx(void *node, void *pkt);
extern u32  mc_repeater_cli(void *node, const u8 *cmd, u32 len, u8 *out, u32 cap);
extern u32  mc_repeater_rx_admin_pkt(void *node, const void *pkt, void *out_reply, void *out_ack);
extern void mc_timeserve_set_enabled(const void *node, u32 on);
extern u32  mc_timeserve_is_serving(void);
extern u32  mc_timeserve_build_beacon(const void *node, const u8 *tok85, void *out_pkt);
extern u32  mc_timeserve_poll(void *node, void *out_pkt);
extern u32  mc_companion_handle_frame(void *node, const u8 *in, u32 len, u8 *out, u32 cap);
extern u8   mc_radio_dynamic_cr(const void *rcfg, i8 snr_x4);

/* ---------- mcep_ext prototypes ---------- */
extern u32  mc_mcep_handle_cmd(void *node, const u8 *in, u32 len, u8 *out, u32 cap);
extern u32  mc_pass_throttle_check(void *node, u32 now_ms, u32 failed);
extern u32  mc_dutycycle_allow_x1000(void *duty, u32 now_ms, u32 airtime_ms, u32 factor);
extern void mc_ack_table_init(void *tbl);
extern void mc_ack_table_add(void *tbl, u32 ack, u32 now_ms, const u8 *peer);
extern u32  mc_ack_table_match(void *tbl, u32 ack, u32 *out_ms, u8 *out_pfx6);
extern u32  mc_mcep_queue_peer_data(const u8 *frame, u32 len);
extern void mc_mcep_queue_reset(void);
extern void mc_acl_clear(void);
extern u32  mc_acl_add(const u8 *pub6, u8 perm);
extern void mc_flood_guard_init(void *fg);
extern u32  mc_flood_guard_check(void *fg, u32 mode, u32 now_ms, const u8 *arg1, u32 arg2);

/* ---------- region_room & bridge_net prototypes ---------- */
extern u16  mc_region_transport_code(const u8 *name, u32 len);
extern u32  mc_region_table_add(void *tbl, const u8 *name, u32 len, u8 flags);
extern u32  mc_region_filter_check(const void *tbl, const void *pkt);
extern void mc_room_init(void *room, const u8 *seed32);
extern u32  mc_room_handle_post(void *room, const u8 *author32, u32 ts, const u8 *text, u32 text_len);
extern u32  mc_room_cli(void *room, u32 now_sec, const u8 *cmd, u32 len, u8 *resp, u32 cap);
extern u32  mc_timesync_verify_token(const u8 *tok85, const u8 *pub32, const u8 *nonce8, u64 *out_ms);
extern void mc_timesync_set_key(const u8 *pub32);
extern void mc_timesync_set_mode(u32 mode);
extern u32  mc_timesync_get_clock_state(void);
extern void mc_timesync_note_set(void *node, u32 clock_state);
extern u32  mc_timesync_rx_packet(void *node, const void *pkt);
extern u32  mc_timesync_poll(void *node, void *out_pkt);
extern u32  mc_ws_frame_encode(u8 opcode, const u8 *pay, u32 pay_len, const u8 *mask4, u8 *out, u32 cap);
extern u16  mc_fletcher16(const u8 *data, u32 len);
extern void mc_bridge_init(void *br, const u8 *sec, u32 slen);
extern i32  mc_bridge_wrap(void *br, const void *pkt, u8 *out, u32 cap);
extern u32  mc_bridge_unwrap(void *br, const u8 *frame, u32 flen, void *pkt_out);
extern u32  mc_mqtt_encode_connect(const u8 *cid, u32 clen, const u8 *user, u32 ulen,
                                   const u8 *pass, u32 plen, u32 keepalive, u8 *out, u32 cap);
extern u32  mc_mqtt_encode_publish(const u8 *topic, u32 tlen, const u8 *pay, u32 plen,
                                   u8 qos, u8 retain, u16 pkt_id, u8 *out, u32 cap);
extern u32  mc_jwt_build_ed25519(const u8 *prv64, const u8 *pub32, const u8 *aud, u32 aud_len,
                                 u32 iat, u8 *out, u32 cap);

/* ---------- storage_fs prototypes ---------- */
extern u32  mc_storage_save_pair_safe(const void *ops, u32 addr0, u32 addr1, const u8 *data, u32 len);
extern i32  mc_storage_load_pair_safe(const void *ops, u32 addr0, u32 addr1, u8 *out, u32 cap);
extern u32  mc_lfs_read_upstream_key(const u8 *flash, u32 flash_len, u8 *out_pub32, u8 *out_prv64);
extern u32  mc_log_append_safe(const void *ops, void *st, const u8 *data, u32 len);
extern i32  mc_log_read_latest(const void *ops, u32 start_addr, u32 end_addr, u8 *out, u32 cap);
extern void mc_crash_record(void *rec, u32 code, u32 pc, u32 lr, u32 cfsr, u32 extra, u32 rel);
extern u32  mc_crash_format(const void *rec, u8 *out, u32 cap);


/* ---------- sensors_gps_ui prototypes ---------- */
extern u32  mc_lpp_add_temp(u8 *b, u32 cap, u32 pos, u8 ch, i32 t10);
extern u32  mc_lpp_add_hum(u8 *b, u32 cap, u32 pos, u8 ch, u32 h2);
extern u32  mc_lpp_add_baro(u8 *b, u32 cap, u32 pos, u8 ch, u32 p10);
extern u32  mc_lpp_add_volt(u8 *b, u32 cap, u32 pos, u8 ch, i32 mv);
extern u32  mc_lpp_add_curr(u8 *b, u32 cap, u32 pos, u8 ch, i32 ma);
extern u32  mc_lpp_add_power(u8 *b, u32 cap, u32 pos, u8 ch, i32 w);
extern u32  mc_lpp_add_gps(u8 *b, u32 cap, u32 pos, u8 ch, i32 lat, i32 lon, i32 alt);
extern u32  mc_sensor_decode_ina219(const u8 *regs6, u16 cfg, void *out);
extern u32  mc_sensor_decode_ina226(const u8 *regs6, u16 die_id, u16 cfg, void *out);
extern u32  mc_sensor_decode_bme280(const u8 *cal33, const u8 *d8, void *out);
extern u32  mc_sensor_decode_sht3x_4x(const u8 *raw6, u32 is_sht4x, void *out);
extern u32  mc_sensor_decode_ds3231(const u8 *cal7, u8 ctrl, u8 status, u32 *out_epoch);
extern u32  mc_sensor_eval_descriptor(const void *desc, const u8 *raw, u32 rlen, i32 *out);
extern u32  mc_gps_parse_nmea(void *gps, const u8 *line, u32 len, u32 now_ms);
extern u32  mc_ui_btn_event(void *btn, u32 down, u32 now_ms);
extern u32  mc_ui_render(void *ui, const void *node, u32 now_ms, u8 *fb);
extern u32  mc_ui_format_state(const void *node, u8 *out, u32 cap);
extern u32  mc_companion_push_msg(const u8 *body, u32 body_len);
extern u32  mc_companion_pop_msg(u8 *out_body);
extern u32  mc_companion_send_next_msg(u32 (*queue)(const u8 *, u32));
extern void mc_companion_record_ui_msg(u32 ts, const u8 *from_cstr, const u8 *text_ptr, u32 text_len);
extern u32  mc_companion_ui_pending_messages(void);
extern void mc_companion_ui_mark_seen(void);
extern u32  g_msgq_head;
extern u32  g_msgq_count;
extern u32  g_ui_msg_count;
extern u8   g_comp_ui_badge_dirty;

static u32 g_badge_send_ok;
static u32 g_badge_send_len;
static u8  g_badge_send_op;
static u32 badge_mock_send(const u8 *body, u32 len) {
    g_badge_send_len = len;
    g_badge_send_op = (len > 0u) ? body[0] : 0u;
    return g_badge_send_ok;
}

/* ---------- Shared aligned buffers ---------- */
static ALIGN4 u8 g_nodeA[NODE_STRUCT_SIZE];
static ALIGN4 u8 g_nodeB[NODE_STRUCT_SIZE];
static ALIGN4 u8 g_pkt[PKT_STRUCT_SIZE];
static ALIGN4 u8 g_pkt2[PKT_STRUCT_SIZE];
static ALIGN4 u8 g_out[512];
static ALIGN4 u8 g_tmp[512];
static ALIGN4 u8 g_ack_tbl[2048];
static ALIGN4 u8 g_fg[1024];
static ALIGN4 u8 g_room[4096];
static ALIGN4 u8 g_br[1152];
static ALIGN4 u8 g_fb[1024];

/* Mock HTTP TimeFetch transport for gateway TimeServe end-to-end QEMU test */
static u32 g_tf_mock_online = 0;
static u32 g_tf_mock_ready = 0;
static u8  g_tf_mock_nonce[8];
static u8  g_tf_mock_tok[85];
static u8  g_tf_mock_prv[64];
static u8  g_tf_mock_pub[32];
static u64 g_tf_mock_unix_ms = 0;

u32 mc_wifi_rt_timefetch_online(void) { return g_tf_mock_online; }
u32 mc_wifi_rt_timefetch_start(const u8 *nonce8, const char *server) {
    (void)server;
    if (!g_tf_mock_online || g_tf_mock_ready) return 0;
    u8 keyid[32], msg[32];
    mc_sha256(g_tf_mock_pub, 32, keyid);
    memcpy(g_tf_mock_nonce, nonce8, 8);
    g_tf_mock_tok[0] = 1;
    wr_le32(g_tf_mock_tok + 1, (u32)(g_tf_mock_unix_ms & 0xFFFFFFFFu));
    wr_le32(g_tf_mock_tok + 5, (u32)(g_tf_mock_unix_ms >> 32));
    memcpy(g_tf_mock_tok + 9, nonce8, 8);
    memcpy(g_tf_mock_tok + 17, keyid, 4);
    memcpy(msg, "meshcore-time/1", 15);
    memcpy(msg + 15, g_tf_mock_tok, 17);
    mc_ed25519_sign(g_tf_mock_prv, g_tf_mock_pub, msg, 32, g_tf_mock_tok + 21);
    g_tf_mock_ready = 1;
    return 1;
}
i32 mc_wifi_rt_timefetch_take(u8 *out_nonce8, u8 *out_tok85) {
    if (!g_tf_mock_ready) return 0;
    memcpy(out_nonce8, g_tf_mock_nonce, 8);
    memcpy(out_tok85, g_tf_mock_tok, 85);
    g_tf_mock_ready = 0;
    return 1;
}

/* Mock active OTA dispatcher for LoRa OTA (0xF0..0xF6) admin dispatch test */
static u32 g_ota_mock_calls = 0;
static u8  g_ota_mock_last_req = 0;
static u32 g_ota_mock_last_len = 0;
u32 mc_ota_dispatch_active(u8 req_type, const u8 *in, u32 in_len, u8 *out, u32 out_cap) {
    (void)in;
    g_ota_mock_calls++;
    g_ota_mock_last_req = req_type;
    g_ota_mock_last_len = in_len;
    if (req_type == REQ_TYPE_OTA_DATA) return 0u; /* fire-and-forget chunk */
    if (req_type == REQ_TYPE_OTA_INFO && out_cap >= 7u) {
        out[0] = 1;
        wr_le32(out + 1, 0x003F0000u);
        out[5] = 'v'; out[6] = '1';
        return 7u;
    }
    return 0u;
}

extern u32  mc_repeater_acl_upsert(const u8 *pub32, u8 perm, u32 last_ts);
extern u32  mc_repeater_rx_admin_pkt(void *node, const void *rx_pkt, void *reply_pkt, void *ack_pkt);
extern u32  mc_ed25519_key_exchange(const u8 *prv64, const u8 *pub32, u8 *secret32);
extern u32  mc_encrypt_then_mac(const u8 *sec32, u8 *out, const u8 *plain, u32 plen);
extern i32  mc_mac_then_decrypt(const u8 *sec32, u8 *out, const u8 *ct, u32 clen);

/* ---------- Simulated 64KB NOR flash (1->0 only, nWRITE <= 2) ---------- */
#define SIM_FLASH_SZ 65536u
static ALIGN4 u8 g_flash[SIM_FLASH_SZ];
static u8  g_nwrite[SIM_FLASH_SZ / 4];
static u32 g_fl_viol;
static u32 g_fl_rerr_lo, g_fl_rerr_hi;

static void sim_fl_reset(void) {
    memset(g_flash, 0xFF, sizeof(g_flash));
    memset(g_nwrite, 0, sizeof(g_nwrite));
    g_fl_viol = 0; g_fl_rerr_lo = 0; g_fl_rerr_hi = 0;
}

#define FL_OK  0u
#define FL_ERR 1u

static u32 sim_fl_read(void *ctx, u32 addr, u8 *dst, u32 len) {
    (void)ctx;
    if (g_fl_rerr_lo < g_fl_rerr_hi && addr < g_fl_rerr_hi && addr + len > g_fl_rerr_lo) return FL_ERR;
    if (addr + len > SIM_FLASH_SZ) return FL_ERR;
    memcpy(dst, g_flash + addr, len);
    return FL_OK;
}
static u32 sim_fl_write(void *ctx, u32 addr, const u8 *src, u32 len) {
    (void)ctx;
    if ((addr | len) & 3u) { g_fl_viol++; return FL_ERR; }
    if (addr + len > SIM_FLASH_SZ) { g_fl_viol++; return FL_ERR; }
    for (u32 off = 0; off < len; off += 4) {
        u32 a = addr + off;
        u32 nw = rd_le32(src + off);
        u32 ow = rd_le32(g_flash + a);
        if ((nw & ~ow) != 0) { g_fl_viol++; return FL_ERR; }
        wr_le32(g_flash + a, ow & nw);
        if (++g_nwrite[a >> 2] > 2) { g_fl_viol++; return FL_ERR; }
    }
    return FL_OK;
}
static u32 sim_fl_erase(void *ctx, u32 addr, u32 len) {
    (void)ctx;
    if ((addr & 4095u) || addr + len > SIM_FLASH_SZ) { g_fl_viol++; return FL_ERR; }
    memset(g_flash + addr, 0xFF, len);
    memset(g_nwrite + (addr >> 2), 0, len >> 2);
    return FL_OK;
}
typedef struct {
    u32 (*read)(void *, u32, u8 *, u32);
    u32 (*write)(void *, u32, const u8 *, u32);
    u32 (*erase)(void *, u32, u32);
    void *ctx;
} SimFlashOps;
static const SimFlashOps g_flops = { sim_fl_read, sim_fl_write, sim_fl_erase, 0 };
static ALIGN4 u8 scratch4k[4096];

u32 role_save_trust_prefs(void *node) {
    extern u32 mc_repeater_save_prefs(void *, const void *, u32, u8 *);
    return mc_repeater_save_prefs(node, &g_flops, 0u, scratch4k);
}

static const u8 SEED_A[32] = {
    0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,0x99,0xAA,0xBB,0xCC,0xDD,0xEE,0xFF,0x01,
    0x02,0x03,0x04,0x05,0x06,0x07,0x08,0x09,0x0A,0x0B,0x0C,0x0D,0x0E,0x0F,0x10,0x12
};
static const u8 SEED_B[32] = {
    0xAA,0xBB,0xCC,0xDD,0xEE,0xFF,0x00,0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,0x99,
    0x98,0x87,0x76,0x65,0x54,0x43,0x32,0x21,0x10,0x0F,0x1E,0x2D,0x3C,0x4B,0x5A,0x69
};

static void mk_node(u8 *n, const u8 *seed, u8 role) {
    memset(n, 0, NODE_STRUCT_SIZE);
    mc_ed25519_from_seed(seed, n + NODE_OFF_PRV_KEY, n + NODE_OFF_PUB_KEY);
    n[NODE_OFF_ROLE] = role;
    wr_le16(n + NODE_OFF_FLAGS, 1);
    n[NODE_OFF_MAX_HOPS] = 64;
    strcpy((char *)(n + NODE_OFF_NAME), "Node");
    wr_le16(n + NODE_OFF_BATT_MV, 4137);
    wr_le32(n + NODE_OFF_RADIO + RCFG_OFF_FREQ_HZ, 869618000u);
    wr_le32(n + NODE_OFF_RADIO + RCFG_OFF_BW_HZ, 62500u);
    n[NODE_OFF_RADIO + RCFG_OFF_SF] = 8;
    n[NODE_OFF_RADIO + RCFG_OFF_CR] = 5;
}

static u32 run_cli(const char *cmd) {
    return mc_repeater_cli(g_nodeA, (const u8 *)cmd, (u32)strlen(cmd), g_out, 255);
}

/* ============================================================================
 * Main Test Suite
 * ============================================================================ */
/* Scripted idle radio: zero models an active packet or a failed SPI read. */
static u32 nf_now, nf_calls, nf_stop, nf_cost;
static i32 nf_dbm;
static u32 nf_clock(void) { return nf_now; }
static i32 nf_read(u32 now) {
    (void)now;
    nf_now += nf_cost;
    return ++nf_calls == nf_stop ? 0 : nf_dbm;
}
static u32 nf_run(McNoiseFloor *nf, u32 start) {
    nf_now = start;
    u32 done;
    do { done = mc_noise_floor_poll(nf, nf_now, nf_read, nf_clock); }
    while (nf->remaining);
    return done;
}

void test_noise_floor_bursts(void) {
    McNoiseFloor nf = {0};
    nf_calls = nf_cost = nf_stop = 0u;
    nf_dbm = -130;
    CHECK_EQ(nf_run(&nf, 1999u), 0u, "noise_not_due");
    CHECK_EQ(nf_calls, 0u, "noise_no_early_io");
    nf_now = 2000u;
    CHECK_EQ(mc_noise_floor_poll(&nf, nf_now, nf_read, nf_clock), 0u, "noise_slice");
    CHECK_EQ(nf_calls, 8u, "noise_yield_to_main");
    CHECK_EQ(nf.floor, 0, "noise_no_partial_report");
    nf_stop = 17u;
    CHECK_EQ(nf_run(&nf, nf_now), 0u, "noise_interrupted");
    CHECK_EQ(nf.samples, 16u, "noise_keeps_partial");
    CHECK_EQ(nf_run(&nf, 3999u), 0u, "noise_no_retry_storm");
    CHECK_EQ(nf_calls, 17u, "noise_until_next_interval");
    CHECK_EQ(nf_run(&nf, 4000u), 1u, "noise_resume");
    CHECK_EQ(nf_calls, 65u, "noise_only_remaining_48");
    CHECK_EQ(nf.floor, -120, "noise_clamp");

    nf_dbm = -106; /* exactly floor + 14: reject */
    nf_stop = nf_calls + 101u;
    CHECK_EQ(nf_run(&nf, 6000u), 0u, "noise_reject_then_interrupt");
    CHECK_EQ(nf.filtered, 1u, "noise_100_rejects_do_not_reopen");
    CHECK_EQ(nf.samples, 0u, "noise_boundary_exclusive");
    nf_stop = 0u;
    nf_now = 8000u;
    nf_dbm = -107;
    (void)mc_noise_floor_poll(&nf, nf_now, nf_read, nf_clock);
    CHECK_EQ(nf.samples, 8u, "noise_accept_below_threshold");
    nf_dbm = -106;
    u32 before = nf_calls;
    CHECK_EQ(nf_run(&nf, nf_now), 0u, "noise_budget_ends");
    CHECK_EQ(nf_calls - before, 120u, "noise_128_attempt_budget");
    CHECK_EQ(nf.filtered, 0u, "noise_reopen_for_next_burst");
    CHECK_EQ(nf.samples, 0u, "noise_discard_exhausted_batch");
    CHECK_EQ(nf.floor, -120, "noise_keep_last_published");

    nf_dbm = -89; nf_cost = 4u;
    nf_now = 10000u; before = nf_calls;
    (void)mc_noise_floor_poll(&nf, nf_now, nf_read, nf_clock);
    CHECK_EQ(nf_calls - before, 1u, "noise_yield_slow_spi");
    nf_cost = 0u; nf_dbm = -90;
    CHECK_EQ(nf_run(&nf, nf_now), 1u, "noise_recover_louder_floor");
    CHECK_EQ(nf.floor, -89, "noise_negative_mean_truncates_to_zero");
    before = nf_calls;
    nf_dbm = -108;
    CHECK_EQ(nf_run(&nf, 50000u), 1u, "noise_large_tick_gap");
    CHECK_EQ(nf_run(&nf, 50000u), 0u, "noise_no_catchup");
    CHECK_EQ(nf_calls - before, 64u, "noise_only_one_burst");
    nf.last_start_ms = 0xffffff00u; before = nf_calls;
    CHECK_EQ(nf_run(&nf, nf.last_start_ms + 1999u), 0u, "noise_wrap_not_due");
    CHECK_EQ(nf_run(&nf, nf.last_start_ms + 2000u), 1u, "noise_wrap_due");
    CHECK_EQ(nf_calls - before, 64u, "noise_wrap_once");
}

int test_main(void) {
    t_puts("=== MeshCore Unified RS-Ext Test Suite ===\n");

    /* 1. #58 Oversized ADVERT unsigned tail rejected without poisoning seen table */
    mk_node(g_nodeA, SEED_A, MC_ADV_TYPE_REPEATER);
    mk_node(g_nodeB, SEED_B, MC_ADV_TYPE_CHAT);
    CHECK(mc_advert_build_packet(g_nodeB, g_pkt) != 0, "adv58_build");
    CHECK_EQ(mc_advert_verify_packet(g_pkt), 1u, "adv58_valid");
    wr_le16(g_pkt + PKT_OFF_PAYLOAD_LEN, 100 + MC_MAX_ADVERT_DATA_SIZE + 1);
    CHECK_EQ(mc_advert_verify_packet(g_pkt), 0u, "adv58_oversized_rej");
    u32 seen_before = rd_le32(g_nodeA + NODE_OFF_SEEN + SEEN_OFF_COUNT);
    CHECK_EQ(mc_mesh_route_rx(g_nodeA, g_pkt), ROUTE_DROP, "adv58_mesh_drop");
    CHECK_EQ(rd_le32(g_nodeA + NODE_OFF_SEEN + SEEN_OFF_COUNT), seen_before, "adv58_no_poison");
    mc_advert_build_packet(g_nodeB, g_pkt);
    CHECK_EQ(mc_mesh_route_rx(g_nodeA, g_pkt), ROUTE_FORWARD_FLOOD, "adv58_genuine_fwd");
    t_pass("advert_58_unsigned_tail_reject");

    /* 2. #50/#32 FLOOD 63-hop cap + reserved hash mode 3 dropped */
    memset(g_pkt, 0, PKT_STRUCT_SIZE);
    g_pkt[PKT_OFF_HEADER] = (MC_PT_TXT_MSG << 2) | MC_ROUTE_FLOOD;
    g_pkt[PKT_OFF_PATH_LEN] = 62;
    memset(g_pkt + PKT_OFF_PATH, (u8)(g_nodeA[NODE_OFF_PUB_KEY] ^ 0x5A), MC_MAX_PATH_SIZE);
    wr_le16(g_pkt + PKT_OFF_PAYLOAD_LEN, 4);
    g_pkt[PKT_OFF_PAYLOAD] = 0x11;
    CHECK_EQ(mc_mesh_route_rx(g_nodeA, g_pkt), ROUTE_FORWARD_FLOOD, "hops_62_fwd");
    memset(g_pkt + PKT_OFF_PATH, (u8)(g_nodeA[NODE_OFF_PUB_KEY] ^ 0x5A), MC_MAX_PATH_SIZE);
    g_pkt[PKT_OFF_PATH_LEN] = 63;
    g_pkt[PKT_OFF_PAYLOAD] = 0x22;
    CHECK(mc_mesh_route_rx(g_nodeA, g_pkt) != ROUTE_FORWARD_FLOOD, "hops_63_no_fwd");
    g_pkt[PKT_OFF_PATH_LEN] = 0xC1; /* reserved mode 3 */
    g_pkt[PKT_OFF_PAYLOAD] = 0x33;
    CHECK(mc_mesh_route_rx(g_nodeA, g_pkt) != ROUTE_FORWARD_FLOOD, "hops_mode3_no_fwd");
    t_pass("mesh_hops_50_32_cap_and_mode3");

    /* 3. #22/#23/#28 Repeater CLI & Dynamic CR */
    u32 n = run_cli("mcrs");
    CHECK(n >= 9 && memcmp(g_out, "> MCEP v4", 9) == 0, "cli_mcep");
    n = run_cli("fw");
    CHECK(n >= 10 && t_memfind(g_out, n, "ommesh-fw 1", 11) >= 0, "cli_fw");
    n = run_cli("set seen.size 100");
    CHECK(t_memfind(g_out, n, "Err", 3) >= 0 || t_memfind(g_out, n, "ERR", 3) >= 0, "cli_seen_err");
    n = run_cli("set seen.size 256");
    CHECK(t_memfind(g_out, n, "OK", 2) >= 0, "cli_seen_256_ok");
    n = run_cli("get seen.size");
    CHECK(t_memfind(g_out, n, "256", 3) >= 0, "cli_get_seen_256");
    n = run_cli("set flood.ttl 12");
    CHECK(t_memfind(g_out, n, "OK", 2) >= 0, "cli_fttl_12_ok");
    n = run_cli("get flood.ttl");
    CHECK(t_memfind(g_out, n, "12", 2) >= 0, "cli_get_fttl_12");
    g_nodeA[NODE_OFF_RADIO + RCFG_OFF_SF] = 8; /* floor = -40 (x4) */
    g_nodeA[NODE_OFF_RADIO + RCFG_OFF_CR] = 6;
    CHECK_EQ(mc_radio_dynamic_cr(g_nodeA + NODE_OFF_RADIO, 24), 5u, "dyncr_good_snr");   /* margin=64>=60 -> CR5 */
    CHECK_EQ(mc_radio_dynamic_cr(g_nodeA + NODE_OFF_RADIO, 0), 6u, "dyncr_mid_snr");     /* margin=40 -> cfg CR6 */
    CHECK_EQ(mc_radio_dynamic_cr(g_nodeA + NODE_OFF_RADIO, -20), 8u, "dyncr_poor_snr");  /* margin=20<28 -> CR8 */
    t_pass("repeater_cli_22_23_28_and_dyncr");

    /* 4. MCEP v4 SUB_INFO + Peer Data queue + 32-slot ACK table */
    const u8 mcep_info[] = { MCEP_OPCODE, MCEP_SUB_INFO };
    n = mc_mcep_handle_cmd(g_nodeA, mcep_info, sizeof(mcep_info), g_out, sizeof(g_out));
    CHECK(n >= 16 && g_out[0] == MCEP_OPCODE && g_out[1] == MCEP_SUB_INFO && g_out[2] == MCEP_VERSION, "mcep_info");

    const u8 pd_frame[16] = { MCEP_OPCODE, MCEP_SUB_SYNC_PEER_DATA, 1,2,3,4,5,6,7,8,9,10,11,12,13,14 };
    mc_mcep_queue_reset();
    CHECK_EQ(mc_mcep_queue_peer_data(pd_frame, sizeof(pd_frame)), 1u, "mcep_q_push");
    const u8 mcep_sync[] = { MCEP_OPCODE, MCEP_SUB_SYNC_PEER_DATA };
    n = mc_mcep_handle_cmd(g_nodeA, mcep_sync, sizeof(mcep_sync), g_out, sizeof(g_out));
    CHECK_EQ(n, sizeof(pd_frame), "mcrs_q_pop_len");
    CHECK_MEM(g_out, pd_frame, sizeof(pd_frame), "mcrs_q_pop_data");

    /* 32-slot ACK table (8 primary + 24 overflow) */
    memset(g_ack_tbl, 0, sizeof(g_ack_tbl));
    mc_ack_table_init(g_ack_tbl);
    u8 p32[32]; memset(p32, 0xC1, 32);
    for (u32 i = 1; i <= 32; i++) {
        mc_ack_table_add(g_ack_tbl, 0x1000u + i, 100u * i, p32);
    }
    u32 out_ms = 0;
    u8 out_p[6];
    CHECK_EQ(mc_ack_table_match(g_ack_tbl, 0x1001u, &out_ms, out_p), 1u, "ack32_slot1");
    CHECK_EQ(out_ms, 100u, "ack32_slot1_ms");
    CHECK_EQ(mc_ack_table_match(g_ack_tbl, 0x1020u, &out_ms, out_p), 1u, "ack32_slot32");
    CHECK_EQ(out_ms, 3200u, "ack32_slot32_ms");
    CHECK_EQ(mc_ack_table_match(g_ack_tbl, 0x1001u, &out_ms, out_p), 0u, "ack32_consumed");
    t_pass("mcrs_v3_queue_and_32slot_ack_table");

    /* 5. Flood guard + Password throttle + Shared duty-cycle budget */
    mc_flood_guard_init(g_fg);
    const u8 peer6[6] = { 0xC1, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6 };
    CHECK_EQ(mc_flood_guard_check(g_fg, 1, 1000, peer6, 0), 0u, "fg_path_first");
    CHECK_EQ(mc_flood_guard_check(g_fg, 1, 5000, peer6, 0), 1u, "fg_path_cooldown");
    CHECK_EQ(mc_flood_guard_check(g_fg, 1, 22000, peer6, 0), 0u, "fg_path_after20s");

    mk_node(g_nodeA, SEED_A, MC_ADV_TYPE_REPEATER);
    for (u32 i = 0; i < 9; i++) {
        CHECK_EQ(mc_pass_throttle_check(g_nodeA, 1000u + i * 100u, 1), 1u, "pass_thr_first9");
    }
    mc_pass_throttle_check(g_nodeA, 2000u, 1); /* 10th bad attempt engages lockout */
    CHECK_EQ(mc_pass_throttle_check(g_nodeA, 5000u, 1), 0u, "pass_thr_locked");
    CHECK_EQ(mc_pass_throttle_check(g_nodeA, 700000u, 0), 1u, "pass_thr_unlocked");

    ALIGN4 u8 duty[16];
    memset(duty, 0, sizeof(duty));
    CHECK_EQ(mc_dutycycle_allow_x1000(duty, 1000u, 360000u, 9000u), 0u, "duty_first_ok");
    CHECK(mc_dutycycle_allow_x1000(duty, 1100u, 100u, 9000u) > 0u, "duty_wait_required");
    CHECK_EQ(mc_dutycycle_allow_x1000(duty, 4000000u, 100u, 9000u), 0u, "duty_refilled_ok");
    /* Exhaust capacity, then wait for the existing 100-ms reserve.
     * Starting a frame may overdraw; the next one has to repay that debt. */
    memset(duty, 0, sizeof(duty));
    CHECK_EQ(mc_dutycycle_allow_x1000(duty, 0xfffffff0u, 2400000u, 500u), 0u, "af_half_capacity");
    CHECK_EQ(mc_dutycycle_allow_x1000(duty, 0xfffffff0u, 0u, 500u), 150u, "af_half_wait");
    u32 all_deadlines = 1u;
    for (u32 t = 1; t < 150u; t++) {
        if (mc_dutycycle_allow_x1000(duty, 0xfffffff0u + t, 0u, 500u) != 150u - t)
            all_deadlines = 0u;
    }
    CHECK(all_deadlines, "af_half_one_ms_polls_preserve_remainder_across_wrap");
    CHECK_EQ(mc_dutycycle_allow_x1000(duty, 0xfffffff0u + 150u, 101u, 500u), 0u, "af_half_ready");
    CHECK_EQ(mc_dutycycle_allow_x1000(duty, 0xfffffff0u + 150u, 0u, 500u), 152u, "af_half_round_wait_up");

    memset(duty, 0, sizeof(duty));
    CHECK_EQ(mc_dutycycle_allow_x1000(duty, 0u, 2880000u, 250u), 0u, "dc_80_capacity");
    CHECK_EQ(mc_dutycycle_allow_x1000(duty, 0u, 0u, 250u), 125u, "dc_80_exact_wait");
    CHECK_EQ(mc_dutycycle_allow_x1000(duty, 124u, 0u, 250u), 1u, "dc_80_not_early");
    CHECK_EQ(mc_dutycycle_allow_x1000(duty, 125u, 0u, 250u), 0u, "dc_80_ready");

    memset(duty, 0, sizeof(duty));
    CHECK_EQ(mc_dutycycle_allow_x1000(duty, 0u, 36000u, 99000u), 0u, "dc_1_capacity");
    CHECK_EQ(mc_dutycycle_allow_x1000(duty, 50u, 0u, 0u), 100u, "switch_no_retroactive_refill");
    CHECK_EQ(mc_dutycycle_allow_x1000(duty, 150u, 100u, 0u), 0u, "dc_100_ready");
    /* The longest idle time there is: up to 60 s below the wrap means "clock read earlier" (M15) */
    u32 idle = 150u - 60001u;
    CHECK_EQ(mc_dutycycle_allow_x1000(duty, idle, 36000u, 99000u), 0u, "longest_idle_clamps_to_new_cap");
    CHECK_EQ(mc_dutycycle_allow_x1000(duty, idle, 0u, 99000u), 10000u, "dc_1_wait_after_clamp");
    CHECK_EQ(mc_dutycycle_allow_x1000(duty, idle + 10000u, 0xffffffffu, 99000u), 0x7fffffffu, "impossible_airtime_refused");
    CHECK_EQ(mc_dutycycle_allow_x1000(duty, idle + 10000u, 0x7fffffffu, 99000u), 0u, "large_debit");
    CHECK_EQ(mc_dutycycle_allow_x1000(duty, idle + 10000u, 0u, 99000u), 0x7fffffffu, "large_wait_saturated");
    t_pass("flood_guard_pass_throttle_and_dutycycle");

    /* 6. Regions (#Europe=0xA347, #Russia=0x4068) & Room Server */
    CHECK_EQ(mc_region_transport_code((const u8 *)"#Europe", 7), 0xA347u, "reg_europe");
    CHECK_EQ(mc_region_transport_code((const u8 *)"#Russia", 7), 0x4068u, "reg_russia");

    memset(g_room, 0, sizeof(g_room));
    mc_room_init(g_room, SEED_A);
    u32 ack = mc_room_handle_post(g_room, g_nodeB + NODE_OFF_PUB_KEY, 1792670000u, (const u8 *)"hi all", 6);
    CHECK(ack != 0u, "room_post_ack");
#define CALL_ROOM_CLI(cmd_s, cmd_l) mc_room_cli(g_room, 1792670000u, (const u8 *)(cmd_s), (cmd_l), g_out, sizeof(g_out))
    n = CALL_ROOM_CLI("room.stats", 10);
    CHECK(t_memfind(g_out, n, "posts=1", 7) >= 0, "room_cli_stats");
    n = CALL_ROOM_CLI("get role", 8);
    CHECK(t_memfind(g_out, n, "room_server", 11) >= 0, "room_cli_role");
    n = CALL_ROOM_CLI("neighbors", 9);
    CHECK(t_memfind(g_out, n, "not supported", 13) >= 0, "room_cli_nbrs");
    n = CALL_ROOM_CLI("set repeat on", 13);
    CHECK(t_memfind(g_out, n, "deprecated", 10) >= 0, "room_cli_setrep");
    n = CALL_ROOM_CLI("discover.neighbors", 18);
    CHECK(t_memfind(g_out, n, "Unknown", 7) >= 0, "room_cli_disc");
    n = CALL_ROOM_CLI("room.clear", 10);
    CHECK_EQ(n, 2u, "room_cli_clear_len");
    CHECK_MEM(g_out, "OK", 2, "room_cli_clear_ok");
    n = CALL_ROOM_CLI("room.stats", 10);
    CHECK(t_memfind(g_out, n, "posts=0", 7) >= 0, "room_cli_stats_after_clear");
#undef CALL_ROOM_CLI
    t_pass("regions_and_room_server");

    /* 7. Signed TimeSync (meshcore-time/1 Ed25519 token verify & clock state) */
    u8 ts_prv[64], ts_pub[32], ts_keyid[32], ts_tok[85], ts_msg[64];
    mc_ed25519_from_seed(SEED_B, ts_prv, ts_pub);
    mc_sha256(ts_pub, 32, ts_keyid);
    u64 unix_ms = 1792670000123ULL;
    const u8 nonce8[8] = { 0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF };
    ts_tok[0] = 1;
    wr_le32(ts_tok + 1, (u32)(unix_ms & 0xFFFFFFFFu));
    wr_le32(ts_tok + 5, (u32)(unix_ms >> 32));
    memcpy(ts_tok + 9, nonce8, 8);
    memcpy(ts_tok + 17, ts_keyid, 4);
    /* Signed message is exact 32 bytes: "meshcore-time/1" (15B) || tok[0..16] (17B) */
    memcpy(ts_msg, "meshcore-time/1", 15);
    memcpy(ts_msg + 15, ts_tok, 17);
    mc_ed25519_sign(ts_prv, ts_pub, ts_msg, 32, ts_tok + 21);

    u64 out_unix_ms = 0;
    CHECK_EQ(mc_timesync_verify_token(ts_tok, ts_pub, nonce8, &out_unix_ms), 1u, "ts_verify_ok");
    CHECK_EQ((u32)(out_unix_ms & 0xFFFFFFFFu), (u32)(unix_ms & 0xFFFFFFFFu), "ts_ms_lo");
    CHECK_EQ((u32)(out_unix_ms >> 32), (u32)(unix_ms >> 32), "ts_ms_hi");
    ts_tok[1] ^= 0x01; /* tamper timestamp */
    CHECK_EQ(mc_timesync_verify_token(ts_tok, ts_pub, nonce8, &out_unix_ms), 0u, "ts_tamper_rej");
    ts_tok[1] ^= 0x01; /* restore valid token for beacon test */
    mc_timesync_set_key(ts_pub);
    mc_timesync_set_mode(2); /* TIME_MODE_AUTO */

    /* Discover time-server gateway via ADVERT with FEAT1_TIME_SERVER (0x4000) */
    memset(g_pkt, 0, PKT_STRUCT_SIZE);
    g_pkt[PKT_OFF_HEADER] = (MC_PT_ADVERT << 2) | MC_ROUTE_DIRECT;
    wr_le16(g_pkt + PKT_OFF_PAYLOAD_LEN, 103);
    memcpy(g_pkt + PKT_OFF_PAYLOAD, ts_pub, 32);
    g_pkt[PKT_OFF_PAYLOAD + 100] = MC_ADV_FEAT1_MASK;
    wr_le16(g_pkt + PKT_OFF_PAYLOAD + 101, FEAT1_TIME_SERVER);
    CHECK_EQ(mc_timesync_rx_packet(g_nodeA, g_pkt), 0u, "ts_adv_learn");

    /* Receive #time GRP_DATA beacon 200s behind local clock -> arms ask_due in auto mode */
    u32 saved_rtc = rd_le32(g_nodeA + NODE_OFF_RTC_SEC);
    u32 saved_up  = rd_le32(g_nodeA + NODE_OFF_UPTIME_MS);
    wr_le32(g_nodeA + NODE_OFF_RTC_SEC, 1792670200u);
    wr_le32(g_nodeA + NODE_OFF_UPTIME_MS, 10000u);
    mc_timesync_note_set(g_nodeA, TIME_CLOCK_APPROX);

    u8 ts_chan_sec[32], ts_plain[94];
    mc_sha256((const u8 *)"#time", 5, ts_chan_sec);
    memset(ts_chan_sec + 16, 0, 16);
    wr_le16(ts_plain + 0, TIME_BEACON_DATA_TYPE);
    ts_plain[2] = TIME_BEACON_PAYLOAD_LEN;
    memcpy(ts_plain + 3, ts_pub, 6);
    memcpy(ts_plain + 9, ts_tok, 85);

    memset(g_pkt, 0, PKT_STRUCT_SIZE);
    g_pkt[PKT_OFF_HEADER] = (MC_PT_GRP_DATA << 2) | MC_ROUTE_DIRECT;
    g_pkt[PKT_OFF_PAYLOAD] = TIME_CHAN_HASH;
    u32 ts_enc_len = mc_encrypt_then_mac(ts_chan_sec, g_pkt + PKT_OFF_PAYLOAD + 1, ts_plain, 94);
    CHECK(ts_enc_len >= 98u, "ts_beacon_enc");
    wr_le16(g_pkt + PKT_OFF_PAYLOAD_LEN, (u16)(1u + ts_enc_len));
    CHECK_EQ(mc_timesync_rx_packet(g_nodeA, g_pkt), 1u, "ts_beacon_ahead_rx");

    /* mc_timesync_poll emits ANON_REQ (0x1E), then suppresses until RTT timeout (>30s) */
    memset(g_pkt2, 0, PKT_STRUCT_SIZE);
    CHECK_EQ(mc_timesync_poll(g_nodeA, g_pkt2), 1u, "ts_poll_auto_req");
    CHECK_EQ(g_pkt2[PKT_OFF_HEADER], (u8)((MC_PT_ANON_REQ << 2) | MC_ROUTE_DIRECT), "ts_poll_hdr");
    CHECK_EQ(g_pkt2[PKT_OFF_PAYLOAD], ts_pub[0], "ts_poll_dst");
    CHECK(rd_le16(g_pkt2 + PKT_OFF_PAYLOAD_LEN) > 33u, "ts_poll_plen");
    CHECK_EQ(mc_timesync_poll(g_nodeA, g_pkt2), 0u, "ts_poll_pending_hold");

    wr_le32(g_nodeA + NODE_OFF_UPTIME_MS, 50000u); /* > 30s RTT timeout */
    CHECK_EQ(mc_timesync_rx_packet(g_nodeA, g_pkt), 1u, "ts_beacon_rearm");
    CHECK_EQ(mc_timesync_poll(g_nodeA, g_pkt2), 1u, "ts_poll_after_timeout");

    wr_le32(g_nodeA + NODE_OFF_RTC_SEC, saved_rtc);
    wr_le32(g_nodeA + NODE_OFF_UPTIME_MS, saved_up);
    t_pass("signed_timesync_ed25519_verify");

    /* 7b. Gateway TimeServe: CLI, ADVERT FEAT1_TIME_SERVER, manual "time beacon", ANON_REQ 0x1E -> RESPONSE */
    {
        static ALIGN4 u8 gw_node[NODE_STRUCT_SIZE];
        static ALIGN4 u8 gw_pkt[PKT_STRUCT_SIZE];
        static ALIGN4 u8 gw_ack[PKT_STRUCT_SIZE];
        u8 cli_out[128];
        memset(gw_node, 0, sizeof(gw_node));
        memcpy(gw_node + NODE_OFF_PRV_KEY, ts_prv, 64);
        memcpy(gw_node + NODE_OFF_PUB_KEY, ts_pub, 32);
        gw_node[NODE_OFF_ROLE] = MC_ADV_TYPE_REPEATER;
        memcpy(gw_node + NODE_OFF_NAME, "PKIO", 5);
        wr_le32(gw_node + NODE_OFF_RTC_SEC, 1792670000u);
        wr_le32(gw_node + NODE_OFF_UPTIME_MS, 5000u);

        memcpy(g_tf_mock_prv, ts_prv, 64);
        memcpy(g_tf_mock_pub, ts_pub, 32);
        g_tf_mock_unix_ms = 1792670500000ULL;
        g_tf_mock_online = 0;
        g_tf_mock_ready = 0;

        /* CLI: offline "time beacon" fails cleanly */
        u32 cl = mc_repeater_cli(gw_node, (const u8 *)"time beacon", 11, cli_out, sizeof(cli_out));
        CHECK(cl > 5 && t_strfind((const char *)cli_out, cl, "Error:") == 0, "tsrv_beacon_offline_err");

        /* CLI: get/set time.serve, time.beacon, time.server */
        cl = mc_repeater_cli(gw_node, (const u8 *)"get time.serve", 14, cli_out, sizeof(cli_out));
        CHECK(cl == 5 && memcmp(cli_out, "> off", 5) == 0, "tsrv_get_off");
        cl = mc_repeater_cli(gw_node, (const u8 *)"set time.serve on", 17, cli_out, sizeof(cli_out));
        CHECK(cl > 2 && memcmp(cli_out, "OK", 2) == 0, "tsrv_set_on");
        CHECK_EQ(mc_timeserve_is_serving(), 1u, "tsrv_is_serving");
        cl = mc_repeater_cli(gw_node, (const u8 *)"set time.beacon 6", 17, cli_out, sizeof(cli_out));
        CHECK(cl == 2 && memcmp(cli_out, "OK", 2) == 0, "tsrv_set_beacon6");
        cl = mc_repeater_cli(gw_node, (const u8 *)"get time.beacon", 15, cli_out, sizeof(cli_out));
        CHECK(cl == 3 && memcmp(cli_out, "> 6", 3) == 0, "tsrv_get_beacon6");
        cl = mc_repeater_cli(gw_node, (const u8 *)"set time.server time.test:8080", 30, cli_out, sizeof(cli_out));
        CHECK(cl == 2 && memcmp(cli_out, "OK", 2) == 0, "tsrv_set_server");
        cl = mc_repeater_cli(gw_node, (const u8 *)"get time.server", 15, cli_out, sizeof(cli_out));
        CHECK(cl == 16 && memcmp(cli_out, "> time.test:8080", 16) == 0, "tsrv_get_server");
        cl = mc_repeater_cli(gw_node, (const u8 *)"get time.serve", 14, cli_out, sizeof(cli_out));
        CHECK(t_strfind((const char *)cli_out, cl, "> on, 6/day from time.test:8080") == 0, "tsrv_get_status");

        /* ADVERT carries FEAT1_TIME_SERVER (0x4000) & verifies Ed25519 signature */
        memset(gw_pkt, 0, PKT_STRUCT_SIZE);
        CHECK_EQ(mc_advert_build_packet(gw_node, gw_pkt), 1u, "tsrv_adv_build");
        CHECK_EQ(mc_advert_verify_packet(gw_pkt), 1u, "tsrv_adv_verify");
        CHECK((gw_pkt[PKT_OFF_PAYLOAD + 100] & MC_ADV_FEAT1_MASK) != 0, "tsrv_adv_feat1_bit");
        CHECK_EQ(rd_le16(gw_pkt + PKT_OFF_PAYLOAD + 101), FEAT1_TIME_SERVER, "tsrv_adv_feat1_val");

        /* Immediate manual "time beacon" -> poll starts fetch -> poll emits #time beacon -> client steps clock! */
        g_tf_mock_online = 1;
        cl = mc_repeater_cli(gw_node, (const u8 *)"time beacon", 11, cli_out, sizeof(cli_out));
        CHECK(t_strfind((const char *)cli_out, cl, "OK - fetching time beacon") == 0, "tsrv_manual_beacon_cli");
        memset(gw_pkt, 0, PKT_STRUCT_SIZE);
        CHECK_EQ(mc_timeserve_poll(gw_node, gw_pkt), 0u, "tsrv_poll_start_fetch");
        CHECK_EQ(mc_timeserve_poll(gw_node, gw_pkt), 1u, "tsrv_poll_emit_beacon");
        CHECK_EQ(gw_pkt[PKT_OFF_HEADER], (u8)((MC_PT_GRP_DATA << 2) | MC_ROUTE_FLOOD), "tsrv_beacon_hdr");
        CHECK_EQ(gw_pkt[PKT_OFF_PAYLOAD], TIME_CHAN_HASH, "tsrv_beacon_chash");
        CHECK_EQ(rd_le16(gw_pkt + PKT_OFF_PAYLOAD_LEN), (u16)TIME_BEACON_MIN_RAW_LEN, "tsrv_beacon_len99");
        CHECK_EQ(rd_le32(gw_node + NODE_OFF_RTC_SEC), 1792670500u, "tsrv_gw_rtc_updated");

        /* Feed emitted #time beacon into client g_nodeA (behind at 1792670000) -> steps forward! */
        wr_le32(g_nodeA + NODE_OFF_RTC_SEC, 1792670000u);
        wr_le32(g_nodeA + NODE_OFF_UPTIME_MS, 60000u);
        mc_timesync_note_set(g_nodeA, TIME_CLOCK_APPROX);
        CHECK_EQ(mc_timesync_rx_packet(g_nodeA, gw_pkt), 2u, "tsrv_client_rx_beacon_step");
        CHECK(rd_le32(g_nodeA + NODE_OFF_RTC_SEC) >= 1792670500u, "tsrv_client_rtc_synced");

        /* M20: an old beacon replayed after a cold start left a "trusted" clock two months
         * behind. The next real beacon must repair it. */
        wr_le32(g_nodeA + NODE_OFF_RTC_SEC, 1792670500u - 60u * 86400u);
        mc_timesync_note_set(g_nodeA, TIME_CLOCK_TRUSTED);
        CHECK_EQ(mc_timesync_rx_packet(g_nodeA, gw_pkt), 2u, "tsrv_repairs_replayed_clock");
        CHECK(rd_le32(g_nodeA + NODE_OFF_RTC_SEC) >= 1792670500u, "tsrv_repaired_rtc");
        /* Replaying an older beacon to a trusted clock changes nothing */
        wr_le32(g_nodeA + NODE_OFF_RTC_SEC, 1792670500u + 86400u);
        mc_timesync_note_set(g_nodeA, TIME_CLOCK_TRUSTED);
        CHECK_EQ(mc_timesync_rx_packet(g_nodeA, gw_pkt), 1u, "tsrv_old_beacon_no_step");
        CHECK_EQ(rd_le32(g_nodeA + NODE_OFF_RTC_SEC), 1792670500u + 86400u, "tsrv_old_beacon_rtc_kept");

        /* End-to-end ANON_REQ (0x1E) -> mc_repeater_rx_admin_pkt -> mc_timeserve_poll -> RESPONSE (0x01) -> client! */
        wr_le32(g_nodeA + NODE_OFF_RTC_SEC, 1792670900u); /* ahead by 400s -> needs backward correction */
        wr_le32(g_nodeA + NODE_OFF_UPTIME_MS, 95000u);
        mc_timesync_note_set(g_nodeA, TIME_CLOCK_APPROX);
        CHECK_EQ(mc_timesync_rx_packet(g_nodeA, gw_pkt), 1u, "tsrv_client_ahead_arms_req");
        memset(g_pkt2, 0, PKT_STRUCT_SIZE);
        CHECK_EQ(mc_timesync_poll(g_nodeA, g_pkt2), 1u, "tsrv_client_emits_anon_req");

        /* Gateway receives ANON_REQ (0x1E) via mc_repeater_rx_admin_pkt */
        memset(gw_pkt, 0, PKT_STRUCT_SIZE);
        memset(gw_ack, 0, PKT_STRUCT_SIZE);
        CHECK_EQ(mc_repeater_rx_admin_pkt(gw_node, g_pkt2, gw_pkt, gw_ack), 1u, "tsrv_gw_accepts_anon_req");
        CHECK_EQ(rd_le16(gw_pkt + PKT_OFF_PAYLOAD_LEN), 0u, "tsrv_gw_async_no_sync_reply");

        /* Gateway poll delivers signed RESPONSE (0x01) with TIME_STATUS_READY + 85B token */
        CHECK_EQ(mc_timeserve_poll(gw_node, gw_pkt), 1u, "tsrv_gw_poll_emits_resp");
        CHECK_EQ(gw_pkt[PKT_OFF_HEADER], (u8)((MC_PT_RESPONSE << 2) | MC_ROUTE_DIRECT), "tsrv_resp_hdr");
        CHECK_EQ(rd_le16(gw_pkt + PKT_OFF_PAYLOAD_LEN), 100u, "tsrv_resp_plen100");

        /* Client receives RESPONSE (0x01) -> corrects clock BACKWARD to ~1792670500! */
        wr_le32(g_nodeA + NODE_OFF_UPTIME_MS, 96000u); /* RTT = 1000 ms */
        CHECK_EQ(mc_timesync_rx_packet(g_nodeA, gw_pkt), 2u, "tsrv_client_rx_resp_step");
        u32 synced_rtc = rd_le32(g_nodeA + NODE_OFF_RTC_SEC);
        CHECK(synced_rtc >= 1792670499u && synced_rtc <= 1792670502u, "tsrv_client_rtc_back_corrected");

        /* Clean up gateway state for remaining tests */
        mc_timeserve_set_enabled(gw_node, 0);
        g_tf_mock_online = 0;
        wr_le32(g_nodeA + NODE_OFF_RTC_SEC, saved_rtc);
        wr_le32(g_nodeA + NODE_OFF_UPTIME_MS, saved_up);
        t_pass("timeserve_gateway_beacon_and_anon_req");
    }

    /* 8. Bridge (Fletcher-16 + LVSITANOS wrap/unwrap + anti-loop + tamper reject) */
    CHECK_EQ(mc_fletcher16((const u8 *)"abcde", 5), 0xC8F0u, "bridge_fletcher16");
    memset(g_pkt, 0, PKT_STRUCT_SIZE);
    g_pkt[PKT_OFF_HEADER] = (MC_PT_TXT_MSG << 2) | MC_ROUTE_FLOOD;
    wr_le16(g_pkt + PKT_OFF_PAYLOAD_LEN, 5);
    memcpy(g_pkt + PKT_OFF_PAYLOAD, "hello", 5);
    memset(g_br, 0, sizeof(g_br));
    memset(g_pkt2, 0, PKT_STRUCT_SIZE);
    mc_bridge_init(g_br, (const u8 *)"LVSITANOS", 9);
    i32 flen = mc_bridge_wrap(g_br, g_pkt, g_out, sizeof(g_out));
    CHECK(flen > 6, "br_wrap");
    CHECK_EQ(mc_bridge_unwrap(g_br, g_out, (u32)flen, g_pkt2), 0u, "br_antiloop");
    mc_bridge_init(g_br, (const u8 *)"LVSITANOX", 9);
    CHECK_EQ(mc_bridge_unwrap(g_br, g_out, (u32)flen, g_pkt2), 0u, "br_bad_secret");
    mc_bridge_init(g_br, (const u8 *)"LVSITANOS", 9);
    CHECK_EQ(mc_bridge_unwrap(g_br, g_out, (u32)flen, g_pkt2), 1u, "br_unwrap");
    g_out[flen - 1] ^= 0xFF;
    CHECK_EQ(mc_bridge_unwrap(g_br, g_out, (u32)flen, g_pkt2), 0u, "br_tamper");
    CHECK_MEM(g_pkt2 + PKT_OFF_PAYLOAD, "hello", 5, "br_payload");
    t_pass("bridge_fletcher16_lvsitanos_antiloop");

    /* 9. Uplink: MQTT CONNECT/PUBLISH + WebSocket RFC6455 + Ed25519 JWT */
    const u8 exp_mqtt_pub[] = { 0x33, 9, 0, 3, 'a', '/', 'b', 0, 7, 'h', 'i' };
    n = mc_mqtt_encode_connect((const u8 *)"mqtt_x", 6, (const u8 *)"meshcore", 8,
                               (const u8 *)"s3cret", 6, 30, g_out, sizeof(g_out));
    CHECK(n > 20 && g_out[0] == 0x10 && g_out[4] == 'M', "mqtt_conn");
    n = mc_mqtt_encode_publish((const u8 *)"a/b", 3, (const u8 *)"hi", 2,
                               1u, 1u, 7u, g_out, sizeof(g_out));
    CHECK_EQ(n, sizeof(exp_mqtt_pub), "mqtt_pub_len");
    CHECK_MEM(g_out, exp_mqtt_pub, sizeof(exp_mqtt_pub), "mqtt_pub_bytes");

    const u8 ws_mask[4] = { 0x37, 0xFA, 0x21, 0x3D };
    const u8 ws_exp[] = { 0x81, 0x85, 0x37, 0xFA, 0x21, 0x3D, 0x7F, 0x9F, 0x4D, 0x51, 0x58 };
    n = mc_ws_frame_encode(0x01, (const u8 *)"Hello", 5, ws_mask, g_out, sizeof(g_out));
    CHECK_EQ(n, sizeof(ws_exp), "ws_len");
    CHECK_MEM(g_out, ws_exp, sizeof(ws_exp), "ws_bytes");

    u8 jwt_seed[32], jwt_prv[64], jwt_pub[32];
    memset(jwt_seed, 9, 32);
    mc_ed25519_from_seed(jwt_seed, jwt_prv, jwt_pub);
    n = mc_jwt_build_ed25519(jwt_prv, jwt_pub, (const u8 *)"agent.ommesh.ru", 15,
                             1792670000u, g_out, sizeof(g_out));
    CHECK(n > 200 && memcmp(g_out, "eyJhbGciOiJFZDI1NTE5IiwidHlwIjoiSldUIn0.", 40) == 0, "jwt_hdr");
    t_pass("uplink_mqtt_ws_and_ed25519_jwt");

    /* 10. Power-fail-safe flash log & double-sector blob (#54/#55/#59) */
    sim_fl_reset();
    ALIGN4 u8 logst[32];
    memset(logst, 0, sizeof(logst));
    wr_le32(logst + 0, 0u); wr_le32(logst + 4, 8192u);
    CHECK_EQ(mc_log_append_safe(&g_flops, logst, (const u8 *)"snapA", 5), 1u, "log_app1");
    CHECK_EQ(mc_log_append_safe(&g_flops, logst, (const u8 *)"snapB-longer", 12), 1u, "log_app2");
    i32 lrd = mc_log_read_latest(&g_flops, 0u, 8192u, g_out, sizeof(g_out));
    CHECK_EQ(lrd, 12, "log_read_len");
    CHECK_MEM(g_out, "snapB-longer", 12, "log_read_data");
    CHECK_EQ(g_fl_viol, 0u, "log_nor_rules_ok");

    /* Double-sector blob save/load + peer read error never erases live slot (#59) */
    sim_fl_reset();
    const void *p_ops = &g_flops;
    CHECK_EQ(mc_storage_save_pair_safe(p_ops, 8192u, 12288u, (const u8 *)"cfg-v1", 6), 1u, "pair_save1");
    CHECK_EQ(mc_storage_save_pair_safe(p_ops, 8192u, 12288u, (const u8 *)"cfg-v2", 6), 1u, "pair_save2");
    CHECK_EQ(mc_storage_load_pair_safe(p_ops, 8192u, 12288u, g_out, sizeof(g_out)), 6, "pair_load_len");
    CHECK_MEM(g_out, "cfg-v2", 6, "pair_load_v2");
    CHECK_EQ(g_fl_viol, 0u, "pair_nor_rules_ok");
    t_pass("storage_safe_log_and_double_sector_59");

    /* 11. Crash log (E01..E08) & Noise floor tracker */
    ALIGN4 u8 crash_rec[32];
    memset(crash_rec, 0, sizeof(crash_rec));
    mc_crash_record(crash_rec, 3, 0x00012345u, 0x00023456u, 0, 0x20001000u, 7);
    n = mc_crash_format(crash_rec, g_out, sizeof(g_out));
    CHECK(n >= 15 && t_memfind(g_out, n, "E03 ", 4) >= 0 && t_memfind(g_out, n, "pc=00012345", 11) >= 0, "crash_fmt_e03");

    test_noise_floor_bursts();
    t_pass("crash_log_and_noise_floor_tracker");

    /* 12. CayenneLPP exact wire bytes */
    u8 lpp[32];
    u32 pos = 0;
    pos = mc_lpp_add_volt(lpp, sizeof(lpp), pos, 2, 4130); /* 4.13 V -> 0x019D */
    pos = mc_lpp_add_curr(lpp, sizeof(lpp), pos, 2, -12);  /* -12 mA -> 0xFFF4 */
    pos = mc_lpp_add_temp(lpp, sizeof(lpp), pos, 1, -25);  /* -2.5 C -> 0xFFE7 */
    const u8 exp_lpp[] = { 2, 116, 0x01, 0x9D, 2, 117, 0xFF, 0xF4, 1, 103, 0xFF, 0xE7 };
    CHECK_EQ(pos, sizeof(exp_lpp), "lpp_len");
    CHECK_MEM(lpp, exp_lpp, sizeof(exp_lpp), "lpp_wire");
    t_pass("cayenne_lpp_exact_wire_bytes");

    /* 13. Sensors: SHT3x/4x CRC-8, DS3231 #37 leap/rejects, BME280 Bosch integer, INA226 #43 */
    const u8 sht_ok[6]  = { 0x66, 0x66, 0x93, 0x80, 0x00, 0xA2 };
    const u8 sht_bad[6] = { 0x66, 0x66, 0x94, 0x80, 0x00, 0xA2 };
    ALIGN4 i32 sht_out[2];
    CHECK_EQ(mc_sensor_decode_sht3x_4x(sht_ok, 0, sht_out), 1u, "sht3x_ok");
    CHECK(sht_out[0] >= 2490 && sht_out[0] <= 2510, "sht3x_temp_25c");
    CHECK(sht_out[1] >= 4990 && sht_out[1] <= 5010, "sht3x_hum_50pct");
    CHECK_EQ(mc_sensor_decode_sht3x_4x(sht_bad, 0, sht_out), 0u, "sht3x_bad_crc");

    /* DS3231 #37: 2024-02-29 23:59:59 UTC == 1709251199 */
    const u8 ds_leap[7] = { 0x59, 0x59, 0x23, 5, 0x29, 0x02, 0x24 };
    const u8 ds_feb29_23[7] = { 0, 0, 0, 4, 0x29, 0x02, 0x23 };
    u32 epoch = 0;
    CHECK_EQ(mc_sensor_decode_ds3231(ds_leap, 0, 0, &epoch), 1u, "ds3231_leap_ok");
    CHECK_EQ(epoch, 1709251199u, "ds3231_leap_epoch");
    CHECK_EQ(mc_sensor_decode_ds3231(ds_leap, 0, 0x80, &epoch), 0u, "ds3231_osf_rej");
    CHECK_EQ(mc_sensor_decode_ds3231(ds_feb29_23, 0, 0, &epoch), 0u, "ds3231_nonleap_rej");

    /* BME280 Bosch datasheet golden vector: 25.08 C, 100653 Pa, 69.81% */
    const u8 bme_cal[33] = {
        0x70,0x6B,0x43,0x67,0x18,0xFC, 0x7D,0x8E,0x43,0xD6,0xD0,0x0B,
        0x27,0x0B,0x8C,0x00,0xF9,0xFF, 0x8C,0x3C,0xF8,0xC6,0x70,0x17,
        0x00,75, 0x6A,0x01,0x00,0x13,0x0D,0x00,30
    };
    const u8 bme_d8[8] = { 0x65, 0x5A, 0xC0, 0x7E, 0xED, 0x00, 0x80, 0x00 };
    ALIGN4 i32 bme_out[4];
    CHECK_EQ(mc_sensor_decode_bme280(bme_cal, bme_d8, bme_out), 1u, "bme280_ok");
    CHECK(bme_out[0] >= 2500 && bme_out[0] <= 2520, "bme280_temp");
    CHECK(bme_out[1] >= 100600 && bme_out[1] <= 100700, "bme280_press");

    /* INA226 DIE_ID check (#43) */
    ALIGN4 i32 ina_out[4];
    const u8 ina_regs[6] = { 0x0C, 0x80, 0x10, 0x00, 0x80, 0x00 };
    CHECK_EQ(mc_sensor_decode_ina226(ina_regs, 0x2261, 0x4523, ina_out), 1u, "ina226_ok");
    CHECK_EQ(mc_sensor_decode_ina226(ina_regs, 0x1234, 0x4523, ina_out), 0u, "ina226_bad_id");
    t_pass("sensors_sht_ds3231_bme280_ina226");

    /* 14. #48 GPS NMEA coherent UTC & checksum/date validation */
    ALIGN4 u8 gps[64];
    memset(gps, 0, sizeof(gps));
    const char *rmc_bad  = "$GNRMC,235959.00,A,5501.2345,N,07324.5678,E,0.02,,301126,,,A*56";
    const char *rmc_apr31= "$GNRMC,120000.00,A,5501.2345,N,07324.5678,E,0.02,,310426,,,A*52";
    const char *rmc_ok   = "$GNRMC,235959.00,A,5501.2345,N,07324.5678,E,0.02,,301126,,,A*55";
    const char *gga_next = "$GNGGA,000000.00,5501.2345,N,07324.5678,E,1,09,0.9,130.5,M,0.0,M,,*4A";
    CHECK_EQ(mc_gps_parse_nmea(gps, (const u8 *)rmc_bad, (u32)strlen(rmc_bad), 1000u), 0u, "gps_bad_cksum");
    mc_gps_parse_nmea(gps, (const u8 *)rmc_apr31, (u32)strlen(rmc_apr31), 1000u);
    CHECK_EQ(rd_le32(gps + 12), 0u, "gps_bad_date_no_utc");
    CHECK_EQ(mc_gps_parse_nmea(gps, (const u8 *)rmc_ok, (u32)strlen(rmc_ok), 1000u), 1u, "gps_rmc_ok");
    u32 utc1 = rd_le32(gps + 12);
    CHECK(utc1 > 1790000000u, "gps_utc_valid");
    /* GGA at 00:00:00 MUST NOT corrupt UTC from RMC 23:59:59 (#48 midnight coherence!) */
    mc_gps_parse_nmea(gps, (const u8 *)gga_next, (u32)strlen(gga_next), 1500u);
    CHECK_EQ(rd_le32(gps + 12), utc1, "gps_gga_preserves_utc");
    /* v1.19 (#3972): GpsGuard rejects dates before 2020 (yy < 20) even with valid checksum */
    const char *rmc_2019 = "$GNRMC,120000.00,A,5501.2345,N,07324.5678,E,0.02,,010119,,,A*58";
    CHECK_EQ(mc_gps_parse_nmea(gps, (const u8 *)rmc_2019, (u32)strlen(rmc_2019), 2000u), 1u, "gps_2019_parsed");
    CHECK_EQ(rd_le32(gps + 12), 0u, "gps_2019_utc_rejected");
    t_pass("gps_48_nmea_coherent_utc_and_rejects");

    /* 15. UI button state machine & OLED render smoke */
    ALIGN4 u8 ui[64];
    memset(ui, 0, sizeof(ui));
    /* Single click: press@1000, release@1100, idle@1600 -> NEXT */
    mc_ui_btn_event(ui, 1, 1000u);
    mc_ui_btn_event(ui, 0, 1100u);
    u32 intent = mc_ui_btn_event(ui, 0, 1600u);
    CHECK(intent != 0u, "ui_btn_click");

    memset(ui, 0, sizeof(ui));
    ui[24] = 1u; /* McUiState.mode = MANUAL lit */
    CHECK_EQ(mc_ui_render(ui, g_nodeA, 1000u, g_fb), 1u, "ui_render_lit");
    CHECK(t_popcount_buf(g_fb, sizeof(g_fb)) > 40u, "ui_render_pixels");
    t_pass("ui_button_and_oled_render");

    /* 16. LoRa OTA (MC_PT_REQ 0xF0..0xF6) admin-only dispatch + fire-and-forget DATA */
    {
        u8 adm_seed[32], adm_prv[64], adm_pub[32];
        u8 gst_seed[32], gst_prv[64], gst_pub[32];
        u8 sec_adm[32], sec_gst[32];
        for (u32 i = 0; i < 32; i++) { adm_seed[i] = (u8)(0x71 + i); gst_seed[i] = (u8)(0x91 + i); }
        mc_ed25519_from_seed(adm_seed, adm_prv, adm_pub);
        mc_ed25519_from_seed(gst_seed, gst_prv, gst_pub);
        CHECK_EQ(mc_repeater_acl_upsert(adm_pub, PERM_ACL_ADMIN, 100u), 1u, "ota_acl_admin");
        CHECK_EQ(mc_repeater_acl_upsert(gst_pub, PERM_ACL_GUEST, 100u), 1u, "ota_acl_guest");
        CHECK_EQ(mc_ed25519_key_exchange(adm_prv, g_nodeA + NODE_OFF_PUB_KEY, sec_adm), 1u, "ota_dh_adm");
        CHECK_EQ(mc_ed25519_key_exchange(gst_prv, g_nodeA + NODE_OFF_PUB_KEY, sec_gst), 1u, "ota_dh_gst");

        /* Guest peer MUST be rejected on REQ_TYPE_OTA_INFO (0xF5) */
        u8 plain[32], dec[64];
        wr_le32(plain, 0x11223344u);
        plain[4] = REQ_TYPE_OTA_INFO;
        memset(g_pkt, 0, sizeof(g_pkt));
        memset(g_pkt2, 0, sizeof(g_pkt2));
        g_pkt[PKT_OFF_HEADER] = (u8)((MC_PT_REQ << 2) | MC_ROUTE_DIRECT);
        g_pkt[PKT_OFF_PAYLOAD + 0] = g_nodeA[NODE_OFF_PUB_KEY];
        g_pkt[PKT_OFF_PAYLOAD + 1] = gst_pub[0];
        u32 cl = mc_encrypt_then_mac(sec_gst, g_pkt + PKT_OFF_PAYLOAD + 2, plain, 5);
        wr_le16(g_pkt + PKT_OFF_PAYLOAD_LEN, (u16)(cl + 2));
        g_ota_mock_calls = 0;
        CHECK_EQ(mc_repeater_rx_admin_pkt(g_nodeA, g_pkt, g_pkt2, g_out), 0u, "lora_ota_guest_rejected");
        CHECK_EQ(g_ota_mock_calls, 0u, "lora_ota_guest_not_called");

        /* Admin peer sending REQ_TYPE_OTA_INFO (0xF5) -> encrypted MC_PT_RESPONSE */
        g_pkt[PKT_OFF_PAYLOAD + 1] = adm_pub[0];
        cl = mc_encrypt_then_mac(sec_adm, g_pkt + PKT_OFF_PAYLOAD + 2, plain, 5);
        wr_le16(g_pkt + PKT_OFF_PAYLOAD_LEN, (u16)(cl + 2));
        memset(g_pkt2, 0, sizeof(g_pkt2));
        CHECK_EQ(mc_repeater_rx_admin_pkt(g_nodeA, g_pkt, g_pkt2, g_out), 1u, "lora_ota_info_ok");
        CHECK_EQ(g_ota_mock_calls, 1u, "lora_ota_info_called");
        CHECK_EQ(g_ota_mock_last_req, (u32)REQ_TYPE_OTA_INFO, "lora_ota_info_type");
        u16 rlen = rd_le16(g_pkt2 + PKT_OFF_PAYLOAD_LEN);
        CHECK(rlen >= 20u, "lora_ota_info_reply_len");
        i32 dl = mc_mac_then_decrypt(sec_adm, dec, g_pkt2 + PKT_OFF_PAYLOAD + 2, (u32)(rlen - 2));
        CHECK(dl >= 11, "lora_ota_info_dec_ok");
        CHECK_EQ(rd_le32(dec), 0x11223344u, "lora_ota_info_tag_echo");
        CHECK_EQ(dec[4], 1u, "lora_ota_info_has_slot");
        CHECK_EQ(rd_le32(dec + 5), 0x003F0000u, "lora_ota_info_cap");
        CHECK_EQ(dec[9], (u32)'v', "lora_ota_info_ver");

        /* Admin peer sending REQ_TYPE_OTA_DATA (0xF1) -> handled (1), NO reply (payload_len == 0) */
        plain[4] = REQ_TYPE_OTA_DATA;
        plain[5] = 0; plain[6] = 0; plain[7] = 0xAA; plain[8] = 0x55;
        cl = mc_encrypt_then_mac(sec_adm, g_pkt + PKT_OFF_PAYLOAD + 2, plain, 9);
        wr_le16(g_pkt + PKT_OFF_PAYLOAD_LEN, (u16)(cl + 2));
        wr_le16(g_pkt2 + PKT_OFF_PAYLOAD_LEN, 99u);
        CHECK_EQ(mc_repeater_rx_admin_pkt(g_nodeA, g_pkt, g_pkt2, g_out), 1u, "lora_ota_data_ok");
        CHECK_EQ(g_ota_mock_last_req, (u32)REQ_TYPE_OTA_DATA, "lora_ota_data_type");
        CHECK(g_ota_mock_last_len >= 4u, "lora_ota_data_in_len");
        CHECK_EQ(rd_le16(g_pkt2 + PKT_OFF_PAYLOAD_LEN), 0u, "lora_ota_data_no_reply");
        t_pass("lora_ota_admin_dispatch_and_data_noreply");

        /* The normal encrypted remote CLI, as used by the app. Clear needs
         * admin; non-admin roles leave the table intact. */
        const char clear_cmd[] = "42|neighbor.remove";
        wr_le32(plain, 0x11223345u);
        plain[4] = (u8)(MC_TXT_TYPE_CLI_COMMAND << 2);
        memcpy(plain + 5, clear_cmd, sizeof(clear_cmd));
        g_pkt[PKT_OFF_HEADER] = (u8)((MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT);
        g_pkt[PKT_OFF_PAYLOAD + 1] = gst_pub[0];
        cl = mc_encrypt_then_mac(sec_gst, g_pkt + PKT_OFF_PAYLOAD + 2, plain, 5u + sizeof(clear_cmd));
        wr_le16(g_pkt + PKT_OFF_PAYLOAD_LEN, (u16)(cl + 2u));
        wr_le32(g_nodeA + NODE_OFF_NEIGHBOR_COUNT, 1u);
        CHECK_EQ(mc_repeater_rx_admin_pkt(g_nodeA, g_pkt, g_pkt2, NULL), 0u, "neighbors_clear_guest_denied");
        CHECK_EQ(rd_le32(g_nodeA + NODE_OFF_NEIGHBOR_COUNT), 1u, "neighbors_clear_guest_preserves");
        CHECK_EQ(mc_repeater_acl_upsert(gst_pub, PERM_ACL_RO, 100u), 1u, "neighbors_clear_acl_read_only");
        CHECK_EQ(mc_repeater_rx_admin_pkt(g_nodeA, g_pkt, g_pkt2, NULL), 0u, "neighbors_clear_read_only_denied");
        CHECK_EQ(rd_le32(g_nodeA + NODE_OFF_NEIGHBOR_COUNT), 1u, "neighbors_clear_read_only_preserves");

        g_pkt[PKT_OFF_PAYLOAD + 1] = adm_pub[0];
        cl = mc_encrypt_then_mac(sec_adm, g_pkt + PKT_OFF_PAYLOAD + 2, plain, 5u + sizeof(clear_cmd));
        wr_le16(g_pkt + PKT_OFF_PAYLOAD_LEN, (u16)(cl + 2u));
        memset(g_pkt2, 0, sizeof(g_pkt2));
        CHECK_EQ(mc_repeater_rx_admin_pkt(g_nodeA, g_pkt, g_pkt2, NULL), 1u, "neighbors_clear_admin_accepted");
        CHECK_EQ(rd_le32(g_nodeA + NODE_OFF_NEIGHBOR_COUNT), 0u, "neighbors_clear_admin_emptied");
        rlen = rd_le16(g_pkt2 + PKT_OFF_PAYLOAD_LEN);
        CHECK(rlen >= 20u, "neighbors_clear_admin_reply_len");
        dl = mc_mac_then_decrypt(sec_adm, dec, g_pkt2 + PKT_OFF_PAYLOAD + 2, (u32)(rlen - 2u));
        CHECK(dl >= 10, "neighbors_clear_admin_decrypted_reply");
        CHECK_MEM(dec + 5, "42|OK", 5u, "neighbors_clear_admin_ack");
        t_pass("neighbors_clear_remote_cli_acl");
    }

    /* 17. Exhaustive Repeater / Room Server MCRS Flash Persistence Round-Trip */
    {
        extern u32  mc_repeater_load_mcrs_flash(void *node, const void *fl, u32 data_base, u8 *scratch_4k);
        extern u32  mc_repeater_flush_dirty(void *node, void *ps, const void *fl, u32 data_base,
                                            u8 *scratch_4k, u32 now_ms, void *retry,
                                            void (*log_write)(const u8 *, u32));
        extern u32  mc_repeater_flush_dirty_force(void *node, void *ps, const void *fl, u32 data_base,
                                                  u8 *scratch_4k, u32 now_ms, void *retry,
                                                  void (*log_write)(const u8 *, u32));
        extern u32  mc_cli_tempradio_tick(void *node, u32 now_ms);
        extern void mc_cli_prefs_reset(void);
        extern void mc_cli_region_reset(void);
        extern void mc_powersave_init(u32 now_ms);
        extern u8   g_ps_state[32];
        extern u8   g_gps_cli_cfg[24];
        extern u8   g_comp_ble_name[32];
        extern u8   g_tserve[96];
        extern u8   g_ts_ctx[72];
        extern u32  g_rptr_admin_cnt;
        extern u8   g_rptr_admin_acl[16 * 40];
        extern u8   g_rptr_owner_info[128];
        extern u8   g_rptr_ro_pass[16];
        extern u32  g_rptr_seen_size;
        extern u32  g_rptr_flood_ttl;
        extern u8   g_rptr_screen_mode;
        extern u8   g_rptr_hash_dirty;
        extern u8   g_rptr_wifi_ssid[36];
        extern u8   g_rptr_wifi_pwd[68];
        extern u32  g_rptr_wifi_en;
        extern u8   g_rptr_mqtt_iata[16];
        extern u32  g_rptr_mqtt_brokers;
        extern u8   g_rptr_ota_policy[24];
        extern u8   g_rptr_ota_roots[128];
        extern u8   g_rptr_ota_owners[128];

        static ALIGN4 u8 retry_st[8];
        const void *fl = &g_flops;
        sim_fl_reset();
        memset(retry_st, 0, sizeof(retry_st));
        mc_cli_prefs_reset();
        mc_cli_region_reset();
        memset(g_ps_state, 0, 32);
        mc_powersave_init(5000u);
        memset(g_gps_cli_cfg, 0, 24);
        memset(g_comp_ble_name, 0, 32);
        memset(g_tserve, 0, 96);
        memset(g_ts_ctx, 0, 72);
        g_rptr_admin_cnt = 0;
        memset(g_rptr_admin_acl, 0, sizeof(g_rptr_admin_acl));
        memset(g_rptr_owner_info, 0, sizeof(g_rptr_owner_info));
        memset(g_rptr_ro_pass, 0, sizeof(g_rptr_ro_pass));
        g_rptr_seen_size = 0; g_rptr_flood_ttl = 0;
        g_rptr_screen_mode = 0; g_rptr_hash_dirty = 0;
        memset(g_rptr_wifi_ssid, 0, sizeof(g_rptr_wifi_ssid));
        memset(g_rptr_wifi_pwd, 0, sizeof(g_rptr_wifi_pwd));
        g_rptr_wifi_en = 1u;
        memset(g_rptr_mqtt_iata, 0, sizeof(g_rptr_mqtt_iata));
        g_rptr_mqtt_brokers = 0x08u;
        memset(g_rptr_ota_policy, 0, sizeof(g_rptr_ota_policy));
        memset(g_rptr_ota_roots, 0, sizeof(g_rptr_ota_roots));
        memset(g_rptr_ota_owners, 0, sizeof(g_rptr_ota_owners));
        mc_acl_clear();

        mk_node(g_nodeA, SEED_A, MC_ADV_TYPE_REPEATER);
        g_nodeA[NODE_OFF_BOARD_ID] = BOARD_HELTEC_V4;
        wr_le32(g_nodeA + NODE_OFF_RTC_SEC, 1735689600u);
        wr_le32(g_nodeA + NODE_OFF_UPTIME_MS, 5000u);

        /* Nothing dirty initially */
        CHECK_EQ(mc_repeater_flush_dirty(g_nodeA, g_ps_state, fl, 0u, scratch4k, 5000u, retry_st, 0), 0u, "rt_clean_init");

        /* A. Verify individual dirty triggers: identity, ACL (+ MCRS runtime sync), regions */
        /* A1. set prv.key -> identity_dirty */
        u8 new_prv[64], new_pub[32];
        mc_ed25519_from_seed(SEED_B, new_prv, new_pub);
        {
            char cmd_id[160];
            static const char hx[] = "0123456789abcdef";
            strcpy(cmd_id, "set prv.key ");
            for (u32 i = 0; i < 64u; i++) {
                cmd_id[12u + i * 2u]      = hx[new_prv[i] >> 4];
                cmd_id[12u + i * 2u + 1u] = hx[new_prv[i] & 0x0Fu];
            }
            cmd_id[12u + 128u] = '\0';
            n = run_cli(cmd_id);
            CHECK(n >= 2u && memcmp(g_out, "OK", 2) == 0, "rt_set_prv_key");
        }
        CHECK_EQ(mc_repeater_flush_dirty(g_nodeA, g_ps_state, fl, 0u, scratch4k, 5100u, retry_st, 0), 1u, "rt_flush_id");
        CHECK_EQ(mc_repeater_flush_dirty(g_nodeA, g_ps_state, fl, 0u, scratch4k, 5100u, retry_st, 0), 0u, "rt_id_cleared");

        /* A2. setperm -> acl_dirty AND immediate MCRS ACL page sync */
        const char *acl_hex = "a1b2c3d4e5f60718293a4b5c6d7e8f90112233445566778899aabbccddeeff00";
        {
            char cmd_acl[96];
            strcpy(cmd_acl, "setperm ");
            strcpy(cmd_acl + 8, acl_hex);
            strcpy(cmd_acl + 72, " 3");
            n = run_cli(cmd_acl);
            CHECK(n == 2u && memcmp(g_out, "OK", 2) == 0, "rt_setperm_ok");
        }
        {
            u8 acl_req[3] = { MCEP_OPCODE, MCEP_SUB_ACL_PAGE, 0u };
            u32 alen = mc_mcep_handle_cmd(g_nodeA, acl_req, 3u, g_out, sizeof(g_out));
            CHECK(alen == 11u && g_out[2] == 1u && g_out[3] == 1u &&
                  g_out[4] == 0xA1u && g_out[9] == 0xF6u && g_out[10] == 3u, "rt_setperm_mcrs_sync");
        }
        CHECK_EQ(mc_repeater_flush_dirty(g_nodeA, g_ps_state, fl, 0u, scratch4k, 5200u, retry_st, 0), 1u, "rt_flush_acl");
        CHECK_EQ(mc_repeater_flush_dirty(g_nodeA, g_ps_state, fl, 0u, scratch4k, 5200u, retry_st, 0), 0u, "rt_acl_cleared");

        /* A3. regions -> regions_dirty */
        n = run_cli("region put #testreg");
        CHECK(n >= 2u && memcmp(g_out, "OK", 2) == 0, "rt_reg_put");
        n = run_cli("region allowf #testreg");
        CHECK(n >= 2u && memcmp(g_out, "OK", 2) == 0, "rt_reg_allowf");
        n = run_cli("region save");
        CHECK(n >= 2u && memcmp(g_out, "OK", 2) == 0, "rt_reg_save");
        CHECK_EQ(mc_repeater_flush_dirty(g_nodeA, g_ps_state, fl, 0u, scratch4k, 5300u, retry_st, 0), 1u, "rt_flush_reg");
        CHECK_EQ(mc_repeater_flush_dirty(g_nodeA, g_ps_state, fl, 0u, scratch4k, 5300u, retry_st, 0), 0u, "rt_reg_cleared");

        /* B. Set EVERY Repeater / Room Server pref via CLI */
        const char *prefs_cmds[] = {
            "set name PersistRptr",
            "password AdminSecret1",
            "set guest.password GuestSecret2",
            "set ro.password RoSecret3",
            "set owner.info LineOne|LineTwo",
            "set radio 869.618125,62.5,9,7",
            "set tx 17",
            "set radio.rxgain off",
            "set radio.fem.rxgain off",
            "set repeat off",
            "set af 2.5",
            "set seen.size 256",
            "set flood.ttl 25",
            "set flood.max 12",
            "set flood.max.unscoped 5",
            "set flood.max.advert 3",
            "set allow.read.only on",
            "set loop.detect moderate",
            "set advert.interval 120",
            "set flood.advert.interval 12",
            "set int.thresh 14",
            "set cad off",
            "set rxdelay 1.25",
            "set txdelay 0.75",
            "set direct.txdelay 0.45",
            "set agc.reset.interval 300",
            "set multi.acks 1",
            "set max.resend 3",
            "set dyncr on",
            "set path.hash.mode 2",
            "set room on",
            "set led off",
            "set screen manual",
            "set lat -33.868820",
            "set lon 151.209295",
            "set advert.loc share",
            "set adc.multiplier 1.735",
            "set batt.cutoff 3150",
            "set batt.resume 3750",
            "set batt.sleep 45",
            "set bridge.enabled on",
            "set bridge.delay 750",
            "set bridge.source rx",
            "set bridge.channel 6",
            "set bridge.secret MYBRIDGE",
            "set bridge.baud 57600",
            "set wifi.ssid TestMeshAP",
            "set wifi.pwd SuperSecretWifi",
            "set wifi.enabled off",
            "set mqtt.iata SVO",
            "set mqtt.ommesh on",
            "set mqtt.status off",
            "set mqtt.packets off",
            "set mqtt.tx off",
            "set mqtt.raw on",
            "set mqtt.owner 4444444444444444444444444444444444444444444444444444444444444444",
            "set mqtt.email ops@ommesh.ru",
            "set fw.root 1111111111111111111111111111111111111111111111111111111111111111",
            "set fw.owner 2222222222222222222222222222222222222222222222222222222222222222",
            "set fw.auto download",
            "set fw.channel dev",
            "set fw.serve on",
            "set fw.server ota.example.org:8443",
            "set fw.source aabbccddeeff",
            "set time.sync auto",
            "set time.key 3333333333333333333333333333333333333333333333333333333333333333",
            "set time.serve on",
            "set time.beacon 12",
            "set time.server ntp.example.org",
            "gps on",
            "gps period 15m",
            "gps firstfix 20m",
            "set tz.offset +5.5",
            "set ble.name CustomBleRptr",
            "time 1795000123",
        };
        for (u32 i = 0; i < (u32)(sizeof(prefs_cmds) / sizeof(prefs_cmds[0])); i++) {
            n = run_cli(prefs_cmds[i]);
            CHECK(n >= 2u && memcmp(g_out, "Err", 3) != 0 && memcmp(g_out, "ERR", 3) != 0 &&
                  memcmp(g_out, "Unknown", 7) != 0, prefs_cmds[i]);
        }

        /* Verify set time.key immediately updated runtime g_ts_ctx (Bug #11) */
        CHECK_EQ(g_ts_ctx[18], 1u, "rt_time_key_rt_en");
        CHECK_EQ(g_ts_ctx[40], 0x33u, "rt_time_key_rt_byte0");
        CHECK_EQ(g_ts_ctx[71], 0x33u, "rt_time_key_rt_byte31");

        /* Verify set freq / set tx / set radio.rxgain during active tempradio (Bug #11) */
        n = run_cli("tempradio 915.0,125,7,5,10");
        CHECK(n >= 2u && memcmp(g_out, "OK", 2) == 0, "rt_tempradio_start");
        mc_cli_tempradio_tick(g_nodeA, 6000u);
        mc_cli_tempradio_tick(g_nodeA, 8500u);
        CHECK_EQ(rd_le32(g_nodeA + NODE_OFF_RADIO + RCFG_OFF_FREQ_HZ), 915000000u, "rt_tempradio_active");
        n = run_cli("set freq 868.123456");
        CHECK(n >= 2u && memcmp(g_out, "OK", 2) == 0, "rt_set_freq_during_temp");
        n = run_cli("set tx 14");
        CHECK(n >= 2u && memcmp(g_out, "OK", 2) == 0, "rt_set_tx_during_temp");
        n = run_cli("set radio.rxgain on");
        CHECK(n >= 2u && memcmp(g_out, "OK", 2) == 0, "rt_set_rxgain_during_temp");

        /* Verify backoff honored by normal flush and bypassed by force flush (Bug #5) */
        wr_le32(retry_st + 0u, 50000u); /* next_retry_ms */
        retry_st[4] = 2u;               /* fail_streak */
        CHECK_EQ(mc_repeater_flush_dirty(g_nodeA, g_ps_state, fl, 0u, scratch4k, 6100u, retry_st, 0), 0u, "rt_backoff_skips");
        CHECK((rd_le16(g_nodeA + NODE_OFF_FLAGS) & 0x0800u) != 0u, "rt_clk_flag_set");
        CHECK_EQ(mc_repeater_flush_dirty_force(g_nodeA, g_ps_state, fl, 0u, scratch4k, 6100u, retry_st, 0), 1u, "rt_force_flushes");
        CHECK_EQ(retry_st[4], 0u, "rt_force_clears_streak");
        CHECK_EQ(mc_repeater_flush_dirty(g_nodeA, g_ps_state, fl, 0u, scratch4k, 6200u, retry_st, 0), 0u, "rt_all_clean_after_force");

        /* The normal forced flush above saved Blob::Clock along with the other settings. */
        CHECK_EQ(rd_le16(g_nodeA + NODE_OFF_FLAGS) & 0x0800u, 0u, "rt_clk_flag_cleared");
        CHECK_EQ(g_fl_viol, 0u, "rt_nor_rules_save");

        /* C. WIPE ALL RAM STATE to simulate cold reboot */
        memset(g_nodeA, 0, NODE_STRUCT_SIZE);
        g_nodeA[NODE_OFF_ROLE] = MC_ADV_TYPE_REPEATER;
        g_nodeA[NODE_OFF_BOARD_ID] = BOARD_HELTEC_V4;
        wr_le16(g_nodeA + NODE_OFF_FLAGS, 1u);
        wr_le32(g_nodeA + NODE_OFF_RTC_SEC, 1700000000u);
        mc_cli_prefs_reset();
        mc_cli_region_reset();
        memset(g_ps_state, 0, 32);
        mc_powersave_init(5000u);
        memset(g_gps_cli_cfg, 0, 24);
        memset(g_comp_ble_name, 0, 32);
        memset(g_tserve, 0, 96);
        memset(g_ts_ctx, 0, 72);
        g_rptr_admin_cnt = 0;
        memset(g_rptr_admin_acl, 0, sizeof(g_rptr_admin_acl));
        memset(g_rptr_owner_info, 0, sizeof(g_rptr_owner_info));
        memset(g_rptr_ro_pass, 0, sizeof(g_rptr_ro_pass));
        g_rptr_seen_size = 0; g_rptr_flood_ttl = 0;
        g_rptr_screen_mode = 0; g_rptr_hash_dirty = 0;
        memset(g_rptr_wifi_ssid, 0, sizeof(g_rptr_wifi_ssid));
        memset(g_rptr_wifi_pwd, 0, sizeof(g_rptr_wifi_pwd));
        g_rptr_wifi_en = 1u;
        memset(g_rptr_mqtt_iata, 0, sizeof(g_rptr_mqtt_iata));
        g_rptr_mqtt_brokers = 0u;
        memset(g_rptr_ota_policy, 0, sizeof(g_rptr_ota_policy));
        memset(g_rptr_ota_roots, 0, sizeof(g_rptr_ota_roots));
        memset(g_rptr_ota_owners, 0, sizeof(g_rptr_ota_owners));
        mc_acl_clear();

        /* D. Reload from flash and simulate boot init (preserve bridge_active across powersave_init) */
        CHECK_EQ(mc_repeater_load_mcrs_flash(g_nodeA, fl, 0u, scratch4k), 1u, "rt_reload_id");
        {
            u8 br_act = g_ps_state[PS_OFF_BRIDGE_ACTIVE];
            mc_powersave_init(100u);
            g_ps_state[PS_OFF_BRIDGE_ACTIVE] = br_act;
        }

        /* E. Assert EVERY SINGLE SETTING survived 100% identically */
        CHECK_MEM(g_nodeA + NODE_OFF_PRV_KEY, new_prv, 64, "rt_id_prv");
        CHECK_MEM(g_nodeA + NODE_OFF_PUB_KEY, new_pub, 32, "rt_id_pub");
        CHECK_EQ(rd_le32(g_nodeA + NODE_OFF_RTC_SEC), 1795000124u, "rt_clock_persisted");
        CHECK_MEM(g_nodeA + NODE_OFF_NAME, "PersistRptr", 12, "rt_name");
        CHECK_MEM(g_nodeA + NODE_OFF_ADMIN_PASS, "AdminSecret1", 13, "rt_admin_pass");
        CHECK_MEM(g_nodeA + NODE_OFF_GUEST_PASS, "GuestSecret2", 13, "rt_guest_pass");
        CHECK_MEM(g_rptr_ro_pass, "RoSecret3", 10, "rt_ro_pass");
        CHECK_MEM(g_rptr_owner_info, "LineOne\nLineTwo", 16, "rt_owner_info");

        /* Radio: exact 6-digit Hz precision + tempradio didn't overwrite bw/sf/cr! */
        CHECK_EQ(rd_le32(g_nodeA + NODE_OFF_RADIO + RCFG_OFF_FREQ_HZ), 868123456u, "rt_freq_hz_exact");
        CHECK_EQ(rd_le32(g_nodeA + NODE_OFF_RADIO + RCFG_OFF_BW_HZ), 62500u, "rt_bw_kept");
        CHECK_EQ(g_nodeA[NODE_OFF_RADIO + RCFG_OFF_SF], 9u, "rt_sf_kept");
        CHECK_EQ(g_nodeA[NODE_OFF_RADIO + RCFG_OFF_CR], 7u, "rt_cr_kept");
        CHECK_EQ((i32)(i8)g_nodeA[NODE_OFF_RADIO + RCFG_OFF_TX_POWER], 14, "rt_tx_during_temp");
        CHECK_EQ(g_nodeA[NODE_OFF_RADIO + RCFG_OFF_FLAGS] & 1u, 1u, "rt_rxgain_during_temp");

        /* NodeState fields & flags */
        CHECK_EQ(rd_le16(g_nodeA + NODE_OFF_FLAGS) & 1u, 0u, "rt_repeat_off");
        CHECK((rd_le16(g_nodeA + NODE_OFF_FLAGS) & NODE_FLAG_LED_OFF) != 0u, "rt_led_off");
        CHECK((rd_le16(g_nodeA + NODE_OFF_FLAGS) & NODE_FLAG_POWERSAVING) == 0u, "rt_ps_off_with_bridge");
        CHECK_EQ((rd_le16(g_nodeA + NODE_OFF_FLAGS) >> NODE_FLAG_HASH_MODE_SHIFT) & 3u, 2u, "rt_hash_mode");
        CHECK_EQ(g_nodeA[NODE_OFF_MAX_HOPS], 12u, "rt_flood_max");
        CHECK_EQ(g_nodeA[NODE_OFF_FLOOD_MAX_UNSCOPED], 5u, "rt_flood_unscoped");
        CHECK_EQ(g_nodeA[NODE_OFF_FLOOD_MAX_ADVERT], 3u, "rt_flood_advert");
        CHECK_EQ(rd_le16(g_nodeA + NODE_OFF_SEEN_SIZE), 256u, "rt_seen_size");
        CHECK_EQ(g_nodeA[NODE_OFF_FLOOD_TTL], 25u, "rt_flood_ttl");
        CHECK_EQ((i32)rd_le32(g_nodeA + NODE_OFF_LAT), -33868820, "rt_lat");
        CHECK_EQ((i32)rd_le32(g_nodeA + NODE_OFF_LON), 151209295, "rt_lon");
        CHECK_EQ(g_nodeA[NODE_OFF_ADVERT_LOC_POLICY], (u32)ADVERT_LOC_SHARE, "rt_advert_loc");
        CHECK_EQ(rd_le16(g_nodeA + NODE_OFF_ADC_MULT_X1000), 1735u, "rt_adc_mult");
        CHECK_EQ((i32)(i8)g_nodeA[NODE_OFF_TZ_QUARTER_HRS], 22, "rt_tz_offset");
        CHECK_EQ(rd_le16(g_nodeA + NODE_OFF_GPS_PERIOD_S), 900u, "rt_node_gps_period");

        /* v1.19 GPS periodic, BLE name, TimeServe, TimeSync, Bridge, Wi-Fi, MQTT, OTA, ACL */
        CHECK_EQ(g_gps_cli_cfg[0], 1u, "rt_gps_en");
        CHECK_EQ(rd_le32(g_gps_cli_cfg + 4u), 900u, "rt_gps_period");
        CHECK_EQ(rd_le32(g_gps_cli_cfg + 8u), 1200u, "rt_gps_firstfix");
        CHECK((g_gps_cli_cfg[2] & 0x08u) != 0u, "rt_gps_firstfix_flag");
        CHECK_MEM(g_comp_ble_name, "CustomBleRptr", 14, "rt_ble_name");

        CHECK_EQ(g_tserve[0], 1u, "rt_tserve_en");
        CHECK_EQ(g_tserve[1], 12u, "rt_tserve_beacons");
        CHECK_MEM(g_tserve + 28u, "ntp.example.org", 16, "rt_tserve_server");
        CHECK_EQ(g_ts_ctx[18], 1u, "rt_time_key_reloaded");
        CHECK_EQ(g_ts_ctx[40], 0x33u, "rt_time_key_reloaded_val");

        CHECK_EQ(g_ps_state[PS_OFF_BRIDGE_ACTIVE], 1u, "rt_bridge_en");
        CHECK_EQ(g_rptr_screen_mode, 1u, "rt_screen_manual");
        CHECK_MEM(g_rptr_wifi_ssid, "TestMeshAP", 11, "rt_wifi_ssid");
        CHECK_MEM(g_rptr_wifi_pwd, "SuperSecretWifi", 16, "rt_wifi_pwd");
        CHECK_EQ(g_rptr_wifi_en, 0u, "rt_wifi_en_off");
        CHECK_MEM(g_rptr_mqtt_iata, "SVO", 4, "rt_mqtt_iata");
        CHECK_EQ(rd_le32(g_rptr_ota_policy + 4u), 1u, "rt_fw_root_cnt");
        CHECK_EQ(g_rptr_ota_roots[0], 0x11u, "rt_fw_root_val");
        CHECK_EQ(rd_le32(g_rptr_ota_policy + 12u), 1u, "rt_fw_owner_cnt");
        CHECK_EQ(g_rptr_ota_owners[0], 0x22u, "rt_fw_owner_val");

        CHECK_EQ(g_rptr_admin_cnt, 1u, "rt_acl_cnt");
        CHECK_EQ(g_rptr_admin_acl[0], 0xA1u, "rt_acl_pub0");
        CHECK_EQ(g_rptr_admin_acl[32], 3u, "rt_acl_perm");

        /* CLI get verification for every CliPrefs & region field */
        const char *expect_pairs[][2] = {
            { "get radio.fem.rxgain",      "> off" },
            { "get af",                    "> 2.5" },
            { "get allow.read.only",       "> on" },
            { "get loop.detect",           "> moderate" },
            { "get advert.interval",       "> 120" },
            { "get flood.advert.interval", "> 12" },
            { "get int.thresh",            "> 14" },
            { "get cad",                   "> off" },
            { "get rxdelay",               "> 1.25" },
            { "get txdelay",               "> 0.75" },
            { "get direct.txdelay",        "> 0.45" },
            { "get agc.reset.interval",    "> 300" },
            { "get multi.acks",            "> 1" },
            { "get dyncr",                 "> on" },
            { "get room",                  "> on" },
            { "get batt.cutoff",           "> 3.15V" },
            { "get batt.resume",           "> 3.75V" },
            { "get batt.sleep",            "> 45 min" },
            { "get bridge.delay",          "> 750" },
            { "get bridge.source",         "> logRx" },
            { "get bridge.channel",        "> 6" },
            { "get bridge.secret",         "> MYBRIDGE" },
            { "get bridge.baud",           "> 57600" },
            { "get mqtt.statuscfg",        "> off" },
            { "get mqtt.packets",          "> off" },
            { "get mqtt.tx",               "> off" },
            { "get mqtt.raw",              "> on" },
            { "get mqtt.owner",            "> 4444444444444444444444444444444444444444444444444444444444444444" },
            { "get mqtt.email",            "> ops@ommesh.ru" },
            { "get fw.auto",               "> download" },
            { "get fw.channel",            "> dev" },
            { "get fw.serve",              "> on" },
            { "get fw.server",             "> ota.example.org:8443" },
            { "get fw.source",             "> AABBCCDD" },
            { "get time.sync",             "> auto" },
            { "get time.beacon",           "> 12" },
            { "get time.server",           "> ntp.example.org" },
            { "gps",                       "> on (active)" },
            { "gps period",                "> 900s" },
            { "gps firstfix",              "> 1200s" },
            { "get tz.offset",             "> 5.5" },
            { "get ble.name",              "> CustomBleRptr" },
        };
        for (u32 i = 0; i < (u32)(sizeof(expect_pairs) / sizeof(expect_pairs[0])); i++) {
            n = run_cli(expect_pairs[i][0]);
            u32 elen = (u32)strlen(expect_pairs[i][1]);
            CHECK(n == elen && memcmp(g_out, expect_pairs[i][1], elen) == 0, expect_pairs[i][0]);
        }
        n = run_cli("get max.resend");
        CHECK(n >= 3u && memcmp(g_out, "> 3", 3) == 0, "get max.resend");
        n = run_cli("region");
        CHECK(n > 0u && t_memfind(g_out, n, "#testreg", 8) >= 0, "rt_region_reloaded");

        /* F. Verify `set fw.root off` persists root_cnt == 0 (never resurrects default root),
         *    `set time.key default` clears runtime custom key immediately (Bugs #4 & #11),
         *    and `set bridge.enabled off` + `powersaving on` round-trips cleanly */
        g_fl_rerr_lo = 0x2000u;
        g_fl_rerr_hi = 0x4000u;
        n = run_cli("set fw.root aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa");
        CHECK(n >= 3u && memcmp(g_out, "Err", 3) == 0, "rt_fw_root_save_failed");
        CHECK_EQ(g_rptr_ota_roots[0], 0x11u, "rt_fw_root_rollback");
        g_fl_rerr_lo = g_fl_rerr_hi = 0u;
        n = run_cli("set fw.root off");
        CHECK(n >= 2u && memcmp(g_out, "OK", 2) == 0, "rt_fw_root_off");
        i32 saved = mc_storage_load_pair_safe(fl, 0x2000u, 0x3000u, scratch4k, sizeof(scratch4k));
        CHECK(saved > 0 && t_memfind(scratch4k, (u32)saved, "ota_root=unpinned\n", 18) >= 0,
              "rt_fw_root_saved_before_flush");
        n = run_cli("set time.key default");
        CHECK(n >= 2u && memcmp(g_out, "OK", 2) == 0, "rt_time_key_def");
        CHECK_EQ(g_ts_ctx[18], 0u, "rt_time_key_rt_cleared");
        n = run_cli("set bridge.enabled off");
        CHECK(n >= 2u && memcmp(g_out, "OK", 2) == 0, "rt_bridge_off");
        n = run_cli("powersaving on");
        CHECK(n >= 2u && memcmp(g_out, "on", 2) == 0, "rt_ps_on_cmd");
        CHECK_EQ(mc_repeater_flush_dirty_force(g_nodeA, g_ps_state, fl, 0u, scratch4k, 7000u, retry_st, 0), 1u, "rt_flush_root_off");

        /* Simulate pre-populated built-in root before reload, then reload */
        memset(g_rptr_ota_roots, 0xAA, 32);
        wr_le32(g_rptr_ota_policy + 4u, 1u);
        wr_le16(g_nodeA + NODE_OFF_FLAGS, 1u);
        mc_cli_prefs_reset();
        CHECK_EQ(mc_repeater_load_mcrs_flash(g_nodeA, fl, 0u, scratch4k), 1u, "rt_reload_root_off");
        CHECK_EQ(rd_le32(g_rptr_ota_policy + 4u), 0u, "rt_fw_root_stays_off");
        CHECK((rd_le16(g_nodeA + NODE_OFF_FLAGS) & NODE_FLAG_POWERSAVING) != 0u, "rt_ps_on_reloaded");
        CHECK_EQ(g_ps_state[PS_OFF_BRIDGE_ACTIVE], 0u, "rt_bridge_off_reloaded");
        n = run_cli("get fw.root");
        CHECK(n > 0u && t_memfind(g_out, n, "none", 4) >= 0, "rt_get_fw_root_none");
        CHECK_EQ(g_fl_viol, 0u, "rt_nor_rules_final");

        t_pass("repeater_exhaustive_flash_roundtrip");
    }

    /* 26. Tri-ISA Companion Home pending-message badge (sync decrement/clear + local seen + saturation) */
    {
        ALIGN4 u8 cui[40];
        u8 st[256], pop_buf[260];
        memset(cui, 0, sizeof(cui));
        memset(g_nodeA, 0, sizeof(g_nodeA));
        g_nodeA[NODE_OFF_ROLE] = MC_ADV_TYPE_CHAT;
        wr_le32(g_nodeA + NODE_OFF_UPTIME_MS, 5000u);
        cui[24] = 1u; /* UI_MODE_MANUAL lit */
        cui[25] = 0u; /* page 0: Home */
        cui[27] = MC_ADV_TYPE_CHAT;

        g_msgq_head = 0u;
        g_msgq_count = 0u;
        g_ui_msg_count = 0u;
        g_comp_ui_badge_dirty = 0u;

        /* Render clean 0-unread baseline */
        CHECK_EQ(mc_ui_render(cui, g_nodeA, 5000u, g_fb), 1u, "badge_render_0");
        u32 h0 = t_fnv1a(g_fb, sizeof(g_fb));
        CHECK_EQ(cui[33], 0u, "badge_unread_0");

        /* Enqueue 1 DM (text), 1 CLI frame (non-text), 1 Channel msg (text) */
        const u8 dm1[]  = { RESP_CODE_CONTACT_MSG_V3, 0, 0, 0, 1, 2, 3, 4, 5, 6, 0xFF, 0, 1, 0, 0, 0, 'a' };
        const u8 cli1[] = { RESP_CODE_CONTACT_MSG_V3, 0, 0, 0, 1, 2, 3, 4, 5, 6, 0xFF, 1, 2, 0, 0, 0, 'c' };
        const u8 ch1[]  = { RESP_CODE_CHANNEL_MSG_V3, 0, 0, 0, 0, 0xFF, 0, 3, 0, 0, 0, 'g' };
        CHECK_EQ(mc_companion_push_msg(dm1, sizeof(dm1)), 1u, "badge_push_dm1");
        mc_companion_record_ui_msg(100u, (const u8 *)"Alice", (const u8 *)"hi", 2u);
        CHECK_EQ(mc_companion_push_msg(cli1, sizeof(cli1)), 1u, "badge_push_cli1");
        CHECK_EQ(mc_companion_push_msg(ch1, sizeof(ch1)), 1u, "badge_push_ch1");
        mc_companion_record_ui_msg(101u, (const u8 *)"#Public", (const u8 *)"Bob: yo", 7u);

        CHECK_EQ(mc_companion_ui_pending_messages(), 2u, "badge_two_text_not_cli");
        CHECK_EQ(mc_ui_render(cui, g_nodeA, 5000u, g_fb), 1u, "badge_render_2");
        CHECK_EQ(cui[33], 2u, "badge_ui_unread_2");
        CHECK(t_fnv1a(g_fb, sizeof(g_fb)) != h0, "badge_2_visually_differs_from_0");

        /* Failed client delivery MUST NOT pop or clear badge or dirty flag */
        g_badge_send_ok = 0u;
        CHECK_EQ(mc_companion_send_next_msg(badge_mock_send), 0u, "badge_fail_send");
        CHECK_EQ(mc_companion_ui_pending_messages(), 2u, "badge_fail_keeps_2");
        CHECK_EQ(g_comp_ui_badge_dirty, 0u, "badge_fail_not_dirty");

        /* Successful delivery of DM1 -> badge drops 2 -> 1 and marks dirty */
        g_badge_send_ok = 1u;
        CHECK_EQ(mc_companion_send_next_msg(badge_mock_send), 1u, "badge_send_dm1");
        CHECK_EQ(g_badge_send_op, RESP_CODE_CONTACT_MSG_V3, "badge_dm1_op");
        CHECK_EQ(mc_companion_ui_pending_messages(), 1u, "badge_after_dm1_is_1");
        CHECK_EQ(g_comp_ui_badge_dirty, 1u, "badge_dirty_after_dm1");
        g_comp_ui_badge_dirty = 0u;

        /* Delivery of CLI frame -> badge stays 1, dirty stays 0 */
        CHECK_EQ(mc_companion_send_next_msg(badge_mock_send), 1u, "badge_send_cli1");
        CHECK_EQ(mc_companion_ui_pending_messages(), 1u, "badge_cli_does_not_decrement");
        CHECK_EQ(g_comp_ui_badge_dirty, 0u, "badge_cli_not_dirty");

        /* Delivery of CH1 -> badge drops 1 -> 0, home returns to exact 0-unread render */
        CHECK_EQ(mc_companion_send_next_msg(badge_mock_send), 1u, "badge_send_ch1");
        CHECK_EQ(g_badge_send_op, RESP_CODE_CHANNEL_MSG_V3, "badge_ch1_op");
        CHECK_EQ(mc_companion_ui_pending_messages(), 0u, "badge_cleared_to_0");
        CHECK_EQ(g_comp_ui_badge_dirty, 1u, "badge_dirty_after_ch1");
        CHECK_EQ(g_ui_msg_count, 2u, "badge_history_preserved");
        CHECK_EQ(mc_ui_render(cui, g_nodeA, 5000u, g_fb), 1u, "badge_render_back_0");
        CHECK_EQ(cui[33], 0u, "badge_ui_unread_0_again");
        CHECK_EQ(t_fnv1a(g_fb, sizeof(g_fb)), h0, "badge_home_restored_to_0_pixels");

        /* Local Messages view clears badge without removing phone queue item */
        CHECK_EQ(mc_companion_push_msg(dm1, sizeof(dm1)), 1u, "badge_push_local");
        mc_companion_record_ui_msg(102u, (const u8 *)"Alice", (const u8 *)"local", 5u);
        CHECK_EQ(mc_companion_ui_pending_messages(), 1u, "badge_local_1");
        cui[25] = 1u; /* Messages tab */
        CHECK_EQ(mc_ui_render(cui, g_nodeA, 5000u, g_fb), 1u, "badge_render_msgs_tab");
        CHECK_EQ(mc_companion_ui_pending_messages(), 0u, "badge_local_seen_0");
        CHECK_EQ(g_msgq_count, 1u, "badge_local_seen_keeps_queue");
        CHECK(mc_companion_pop_msg(pop_buf) > 0u, "badge_phone_still_pulls_seen");

        /* Channel eviction at 256 slots + u8 snapshot saturation at 255 */
        cui[25] = 0u;
        for (u32 i = 0u; i < COMP_MSGQ_SLOTS; ++i) {
            CHECK_EQ(mc_companion_push_msg(ch1, sizeof(ch1)), 1u, "badge_fill_ch");
            mc_companion_record_ui_msg(200u + i, (const u8 *)"#Public", (const u8 *)"m", 1u);
        }
        CHECK_EQ(mc_companion_ui_pending_messages(), COMP_MSGQ_SLOTS, "badge_full_256");
        /* One more channel msg evicts oldest channel msg -> pending stays 256 */
        CHECK_EQ(mc_companion_push_msg(ch1, sizeof(ch1)), 1u, "badge_evict_ch");
        mc_companion_record_ui_msg(500u, (const u8 *)"#Public", (const u8 *)"n", 1u);
        CHECK_EQ(mc_companion_ui_pending_messages(), COMP_MSGQ_SLOTS, "badge_evict_stays_256");
        CHECK_EQ(mc_ui_render(cui, g_nodeA, 5000u, g_fb), 1u, "badge_render_256");
        CHECK_EQ(cui[33], 255u, "badge_u8_saturates_255");
        u32 slen = mc_ui_format_state(g_nodeA, st, sizeof(st));
        CHECK(t_memfind(st, slen, " msg=255", 8u) >= 0, "badge_snapshot_saturates_255");

        g_msgq_head = 0u;
        g_msgq_count = 0u;
        g_comp_ui_badge_dirty = 0u;
        t_pass("comp_home_badge_sync_and_eviction");
    }

    t_puts("=== ALL RS-EXT TESTS PASSED ===\n");
    return 0;
}
