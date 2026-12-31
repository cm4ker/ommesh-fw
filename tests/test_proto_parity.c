/* ============================================================================
 * Unified Freestanding C Protocol Parity Test Suite (ARM, RV32, Xtensa)
 * Replaces tests/{arm,rv32,xtensa}/test_proto_parity.S (~4,300 lines -> 1 file)
 *
 * Covers all 7 end-to-end parity tests with meshcore-rs & meshnet:
 *   1. Channel Reactions (CMD_SEND_CHANNEL_DATA=62 flood+scope+hashmode & direct,
 *      self-seen echo tracking, GRP_DATA=0x06 RX -> RESP_CODE_CHANNEL_DATA_RECV=27)
 *   2. Direct Reactions vs Human Chat & UI Message Ring (CLI_DATA no-ACK/no-UI,
 *      human DM & channel chat -> g_ui_msg_ring + g_last_msg_*, return PATH+ACK)
 *   3. MCRS v3 0x70 / 0xE0 Peer Data Roundtrip (SUB_INFO, SUB_SEND_PEER_DATA,
 *      RX [0xE0, 0x03] + auto-ACK, isolated SUB_SYNC_PEER_DATA)
 *   4. Companion v14 Commands (ADVERT->0x80, GET_ADVERT_PATH=42, EXPORT/REMOVE/
 *      IMPORT/SHARE, SIGN_START/DATA/FINISH + Ed25519 verify, PRIVKEY, CLI=66)
 *   5. Over-the-Air Repeater & Discovery (LOGIN/HAS_CONN/LOGOUT, STATUS_REQ,
 *      TELEMETRY_REQ self & remote, CONTROL_DATA, TRACE_PATH, RAW_DATA)
 *   6. OTA UI Confirmation Prompt, Reject/Accept & Live Progress Globals
 *   7. QA Adversarial Edge Cases (40 channels, scope, MCRS scope + illegal arg,
 *      unique DM reaction TS & zero ACK, SIGN_START/REPEAT_FREQ/PATH_DISC/ANON/
 *      RAW_PKT/GET_CONTACTS iterator)
 * ============================================================================ */
#include "test_harness.h"

/* Assembly prototypes & shared globals */
extern void mc_sha256(const u8 *data, u32 len, u8 *out32);
extern void mc_ed25519_from_seed(const u8 *seed32, u8 *prv64, u8 *pub32);
extern u32  mc_ed25519_key_exchange(const u8 *prv64, const u8 *pub32, u8 *shared32);
extern u32  mc_encrypt_then_mac(const u8 *secret32, u8 *dst, const u8 *src, u32 src_len);
extern i32  mc_mac_then_decrypt(const u8 *secret32, u8 *dst, const u8 *src, u32 src_len);
extern u32  mc_ed25519_verify(const u8 *pub32, const u8 *msg, u32 msg_len, const u8 *sig64);
extern i32  mc_packet_encode(const void *pkt, u8 *raw255);
extern u32  cmp_path_bytes(u8 path_len, u32 *valid_out);
extern void mc_packet_hash(const void *pkt, u8 *out8);
extern u32  mc_seen_check_add(void *seen_tbl, const u8 *hash8);
extern u32  mc_advert_build_packet(void *node, void *out_pkt);
extern u32  mc_companion_handle_frame(void *node, const u8 *in, u32 in_len, u8 *out, u32 out_cap);
extern u32  mc_companion_rx_packet(void *node, const void *pkt, u8 *push_out, void *reply_pkt);
extern u32  mc_companion_poll_iter_frame(u8 *out_frame);
extern u32  mc_repeater_rx_admin_pkt(void *node, const void *pkt, void *reply_pkt, void *out_ack_pkt);
extern u32  mc_repeater_acl_upsert(const u8 *pub32, u8 perm, u32 last_ts);
extern u32  mc_repeater_acl_upsert_ex(const u8 *pub32, u8 perm, u32 last_ts, u32 shared_login);
extern u32  mc_mesh_route_rx(void *node, void *pkt);
extern u32  mc_repeater_cli(void *node, const u8 *in, u32 in_len, u8 *out, u32 out_cap);
extern u8   g_rptr_cli_non_serial;
extern u8   g_comp_cli_non_serial;
extern void mc_telem_sub_reset(void);
extern u32  mc_telem_push_check(void *node, const u8 *lpp_buf, u32 lpp_len,
                                u8 *out_pub32, u8 *out_resp, u32 out_cap);
extern u32  mc_gps_periodic_tick(u32 now_ms, u32 has_valid_fix, u32 time_synced);
extern void mc_ota_init(void *s, const void *vt, void *ctx);
extern u32  mc_ota_handle_req(void *s, u8 req_type, const u8 *in, u32 in_len, u8 *out, u32 out_cap);
extern void mc_companion_note_advert(const void *node);
extern u32  mc_companion_ota_check_trigger(void *node, void *ota_sess, void *out_pkt);
extern u32  mc_companion_ota_check_poll(void *node);
extern u32  mc_companion_ota_check_rx(void *node, const void *pkt);
extern void mc_powersave_init(u32 now_ms);
extern void mc_powersave_note_activity(u32 now_ms, u32 grace_ms);
extern void mc_powersave_record(u32 slept_ms, u32 now_ms);
extern u32  mc_powersave_format_stats(u32 now_ms, u8 *out, u32 cap);
extern void mc_ed25519_sign(const u8 *prv64, const u8 *pub32, const u8 *msg, u32 msg_len, u8 *sig64);
extern u32  mc_adler32(u32 state, const u8 *buf, u32 len);
extern void mc_ota_set_policy(void *s, const void *pol, u8 board, u8 role, u32 counter);
extern void mc_fwstore_init(const void *flash_ops, u32 region_base, u32 slot_size, u32 num_slots);
extern void mc_fwstore_sync(u32 online, const char *server, u32 now_sec);
extern u32  mc_fwstore_take_pending_fetch(void *out);
extern u32  mc_fwstore_complete_fetch(const void *job, u32 file_len, u32 now_sec);
extern void mc_fwpull_init(u32 now_ms, u8 is_repeater);
extern u32  mc_fwpull_trigger(void *node, void *ota_sess, u32 now_ms, u32 install_after);
extern u32  mc_fwpull_ui_ota_press(void *node, void *ota_sess, u32 now_ms);
extern u32  mc_fwpull_poll(void *node, void *ota_sess, u32 now_ms, void *out_tx_pkt);
extern u32  mc_fwpull_rx_response(void *node, void *ota_sess, const void *pkt, u32 now_ms);
extern u32  mc_fwpull_format_status(u8 *out, u32 cap);
extern u32  mc_fwpull_is_ready(void);

extern void mc_stats_reset(void *node);
extern void mc_stats_note_rx_radio(i16 rssi_dbm, i8 snr_x4, u32 air_ms);
extern void mc_stats_note_tx_packet(const void *pkt, u32 air_ms);
extern void mc_stats_update_air_ui(const void *node);
extern void mc_stats_note_rx_err(void *node);
extern void mc_stats_note_err_event(void);
extern void mc_stats_set_noise_floor(i16 nf_dbm);

extern u8   g_ps_state[];
extern u8   g_ui_sleep_pct;
extern u32  g_ui_air_tx_permille;
extern u32  g_ui_air_rx_permille;

extern u8  g_comp_tx_pkt[];
extern u8  g_comp_txq[];
extern u8  g_comp_contacts[];
extern u32 g_comp_contact_cnt;
extern u32 g_comp_contacts_dirty, g_comp_blob_cnt;
extern u8  g_comp_manual_add, g_comp_autoadd_cfg;
extern u8  g_comp_rx_consumed;
extern u32 g_comp_ack_delay_ms;
extern u32 g_msgq_head;
extern u32 g_msgq_count;
extern u8  g_comp_fg_en;
extern u8  g_comp_fg_state[];
extern u32 g_comp_pending_login;
extern void mc_comp_txq_init(void *q);
extern u32  mc_comp_txq_push(void *q, const void *pkt);
extern u32  mc_comp_txq_push_delayed(void *q, const void *pkt, u32 now_ms, u32 delay_ms);
extern u32  mc_comp_txq_push_ack(void *q, const void *pkt, u32 now_ms, u32 delay_ms, u8 multi_acks);
extern u32  mc_comp_txq_poll(void *q, void *node, u32 now_ms, void *duty_st, const void *ops, const void *staged_pkt);
extern void mc_txq_init(void *q);
extern void mc_txq_set_resend_busy_cb(void *q, u32 (*cb)(void));
extern u32  mc_txq_resend_window_ms(u32 airtime_ms, u8 attempt);
extern u32  mc_txq_calc_delay_ms(const void *node, const void *pkt, u32 route_act, u32 enc_len);
extern u32  mc_txq_enqueue(void *q, void *node, const void *pkt, const u8 *hash8,
                           u32 now_ms, u32 delay_ms, u8 flags,
                           void (*log_write)(const u8 *buf, u32 len));
extern u32  mc_txq_enqueue_direct_ack(void *q, void *node, const void *pkt, const u8 *hash8,
                                      u32 now_ms, u32 base_delay_ms, u8 flags,
                                      void (*log_write)(const u8 *buf, u32 len));
extern u32  mc_txq_cancel_on_rx(void *q, const void *node, const void *rx_pkt,
                                void (*log_write)(const u8 *buf, u32 len));
extern u32  mc_txq_cancel_final_hop_ack(void *q, void (*log_write)(const u8 *buf, u32 len));
extern u32  mc_txq_poll(void *q, void *node, u32 now_ms, void *duty_st, const void *ops);
extern u32  mc_ack_dedup_check_add(const void *node, const void *pkt);
extern void mc_ack_dedup_reset(const void *node);
extern u32  mc_radio_airtime_ms(const void *cfg, u32 pkt_len);
extern void mc_stats_reset(void *node);
extern u32  g_rptr_txq_len;
extern void mc_mcep_queue_reset(void);
extern void mc_ack_table_init(void *tbl);
extern void mc_ack_table_add(void *tbl, u32 ack, u32 now_ms, const u8 *peer);
extern u32  mc_packet_parse(const u8 *raw, u32 raw_len, void *pkt);
extern u8 mc_companion_upsert_advert(void *node, const void *pkt);
extern u32  mc_flood_guard_peer_is_seen(void *fg, const u8 *sender6, u32 ts, u32 app_id, const u8 *pay, u32 pay_len);
extern u8  g_rptr_admin_acl[];
extern u32 g_rptr_admin_cnt;
extern u8  g_rptr_ro_pass[];
extern u8  g_comp_ble_name[];
extern u8  g_gps_cli_cfg[];
extern i32 g_comp_tz_sec;
extern u8  g_comp_ota_policy[];
extern u8  g_comp_ota_roots[];
extern u8  g_comp_ota_owners[];
extern u8  g_ui_ota_chk;
extern u8  g_ui_adv_feedback;
extern u8  g_ui_ota_src[];
extern u8  g_comp_screen_mode;
extern u8  g_comp_screen_dirty;
extern u8  g_comp_ts_dirty;
extern u8  g_comp_gps_dirty;
extern u8  g_comp_gps_en;
extern u8  g_rptr_screen_mode;
u8 g_ui_gps_valid;
extern u32 g_ui_msg_count;
extern u8  g_ui_msg_ring[];
extern u8  g_last_msg_from[];
extern u8  g_last_msg_text[];

extern u32 g_ui_ota_prompt_en;
extern u32 g_ui_ota_decision;
extern u32 g_ui_ota_state;
extern u32 g_ui_ota_done;
extern u32 g_ui_ota_total;
extern u8  g_ui_ota_ver[];

/* Aligned test buffers */
static ALIGN4 u8 t_node_a[NODE_STRUCT_SIZE];
static ALIGN4 u8 t_node_b[NODE_STRUCT_SIZE];
static ALIGN4 u8 t_node_r[NODE_STRUCT_SIZE];
static ALIGN4 u8 t_pkt1[PKT_STRUCT_SIZE];
static ALIGN4 u8 t_pkt2[PKT_STRUCT_SIZE];
static ALIGN4 u8 t_pkt3[PKT_STRUCT_SIZE];
static ALIGN4 u8 t_in[320];
static ALIGN4 u8 t_out[320];
static ALIGN4 u8 t_push[320];
static ALIGN4 u8 t_blob[320];
static ALIGN4 u8 t_ota_sess[4096];
static ALIGN4 u8 t_ota_slot[16384];
static ALIGN4 u8 t_ota_img[128];
static ALIGN4 u8 t_ota_sha[32];
static ALIGN4 u8 t_ota_env[128];

static const u8 SEED_A[32] = {
    0x11,0x12,0x13,0x14,0x15,0x16,0x17,0x18,0x19,0x1A,0x1B,0x1C,0x1D,0x1E,0x1F,0x20,
    0x21,0x22,0x23,0x24,0x25,0x26,0x27,0x28,0x29,0x2A,0x2B,0x2C,0x2D,0x2E,0x2F,0x30
};
static const u8 SEED_B[32] = {
    0x41,0x42,0x43,0x44,0x45,0x46,0x47,0x48,0x49,0x4A,0x4B,0x4C,0x4D,0x4E,0x4F,0x50,
    0x51,0x52,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5A,0x5B,0x5C,0x5D,0x5E,0x5F,0x60
};
static const u8 SEED_R[32] = {
    0x71,0x72,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7A,0x7B,0x7C,0x7D,0x7E,0x7F,0x80,
    0x81,0x82,0x83,0x84,0x85,0x86,0x87,0x88,0x89,0x8A,0x8B,0x8C,0x8D,0x8E,0x8F,0x90
};
static const u8 CHAN1_SEC[32] = {
    0xA0,0xA1,0xA2,0xA3,0xA4,0xA5,0xA6,0xA7,0xA8,0xA9,0xAA,0xAB,0xAC,0xAD,0xAE,0xAF,
    0xB0,0xB1,0xB2,0xB3,0xB4,0xB5,0xB6,0xB7,0xB8,0xB9,0xBA,0xBB,0xBC,0xBD,0xBE,0xBF
};
static const u8 SCOPE_KEY[16] = {
    0x10,0x20,0x30,0x40,0x50,0x60,0x70,0x80,0x90,0xA0,0xB0,0xC0,0xD0,0xE0,0xF0,0x01
};
static const u8 REACT_PAY[5] = { 0x42, 0xF0, 0x9F, 0x91, 0x8D };

/* Controllable MCU temperature HAL sample (default: no valid MCU sample). */
static i32 t_sim_temp_dc = MC_TEMP_INVALID;
i32 hal_read_temp_dC(void) { return t_sim_temp_dc; }

/* Helpers */
static u32 send_cmd(u8 *node, const u8 *payload, u32 len) {
    t_in[0] = COMP_FRAME_IN;
    t_in[1] = (u8)(len & 0xFF);
    t_in[2] = (u8)((len >> 8) & 0xFF);
    memcpy(t_in + 3, payload, len);
    return mc_companion_handle_frame(node, t_in, len + 3, t_out, 300);
}

static void init_node(u8 *node, const u8 *seed, const char *name, u8 role) {
    memset(node, 0, NODE_STRUCT_SIZE);
    mc_ed25519_from_seed(seed, node + NODE_OFF_PRV_KEY, node + NODE_OFF_PUB_KEY);
    strcpy((char *)(node + NODE_OFF_NAME), name);
    node[NODE_OFF_ROLE] = role;
    node[NODE_OFF_MAX_HOPS] = 8;
    wr_le16(node + NODE_OFF_BATT_MV, 3850);
    wr_le32(node + NODE_OFF_RTC_SEC, 1735689600u);
    wr_le32(node + NODE_OFF_UPTIME_MS, 5000u);
    wr_le32(node + NODE_OFF_RADIO + RCFG_OFF_FREQ_HZ, 869618000u);
    wr_le32(node + NODE_OFF_RADIO + RCFG_OFF_BW_HZ, 62500u);
    node[NODE_OFF_RADIO + RCFG_OFF_SF] = 8;
    node[NODE_OFF_RADIO + RCFG_OFF_CR] = 5;
    node[NODE_OFF_RADIO + RCFG_OFF_TX_POWER] = 22;
}

static void add_contact_cmd(u8 *node, const u8 *peer, u8 type, u8 out_path_len) {
    ALIGN4 u8 cmd[148];
    memset(cmd, 0, sizeof(cmd));
    cmd[0] = CMD_ADD_UPDATE_CONTACT;
    memcpy(cmd + 1, peer + NODE_OFF_PUB_KEY, 32);
    cmd[33] = type;
    cmd[34] = 0;
    cmd[35] = out_path_len;
    memcpy(cmd + 100, peer + NODE_OFF_NAME, 16);
    wr_le32(cmd + 132, 100u);
    wr_le32(cmd + 144, 100u);
    send_cmd(node, cmd, sizeof(cmd));
}

/* Mock ESP32 OTA flash target */
static u32 m_ota_cap(void *c) { (void)c; return 16384u; }
static u32 m_ota_erase(void *c, u32 off, u32 len) { memset((u8 *)c + off, 0xFF, len); return 1; }
static u32 m_ota_write(void *c, u32 off, const u8 *src, u32 len) { memcpy((u8 *)c + off, src, len); return 1; }
static u32 m_ota_read(void *c, u32 off, u8 *dst, u32 len) { memcpy(dst, (const u8 *)c + off, len); return 1; }
static u32 m_ota_act(void *c, u32 sz, u32 allow_no_rb) { (void)c; (void)sz; (void)allow_no_rb; return OTA_ERR_OK; }
typedef struct {
    u32 (*cap)(void *);
    u32 (*erase)(void *, u32, u32);
    u32 (*write)(void *, u32, const u8 *, u32);
    u32 (*read)(void *, u32, u8 *, u32);
    u32 (*activate)(void *, u32, u32);
    u32 (*rcap)(void *);
    u32 (*rread)(void *, u32, u8 *, u32);
    u32 format_type;
    u32 chip_id;
    u32 load_addr;
    const char *fw_ver;
} OtaVt;

static const OtaVt g_ota_vt = {
    m_ota_cap, m_ota_erase, m_ota_write, m_ota_read, m_ota_act, 0, 0,
    0u, 0x0009u, 0u, 0
};

static void receive_cache_advert(u8 id, u8 hop, u32 timestamp, u8 *pub) {
    u8 seed[32] = {0};
    seed[0] = id;
    init_node(t_node_b, seed, "Peer", MC_ADV_TYPE_CHAT);
    wr_le32(t_node_b + NODE_OFF_RTC_SEC, timestamp);
    memcpy(pub, t_node_b + NODE_OFF_PUB_KEY, 32u);
    CHECK(mc_advert_build_packet(t_node_b, t_pkt1), "build cache advert");
    t_pkt1[PKT_OFF_PATH_LEN] = 1u;
    t_pkt1[PKT_OFF_PATH] = hop;
    mc_companion_rx_packet(t_node_a, t_pkt1, t_push, 0);
}

static void check_cached_peer(const u8 *pub, u8 hop) {
    u8 cmd[34] = { CMD_GET_ADVERT_PATH, 0u };
    memcpy(cmd + 2, pub, 32u);
    send_cmd(t_node_a, cmd, sizeof(cmd));
    if (hop) {
        CHECK_EQ(t_out[3], RESP_CODE_ADVERT_PATH, "recent path available");
        CHECK_EQ(t_out[9], hop, "latest hop");
    } else {
        CHECK(t_out[3] == RESP_CODE_ERR && t_out[4] == ERR_CODE_NOT_FOUND, "old path evicted");
    }
    cmd[1] = CMD_EXPORT_CONTACT;
    u32 n = send_cmd(t_node_a, cmd + 1, 33u);
    if (hop) {
        CHECK(n > 4u && t_out[3] == RESP_CODE_EXPORT_CONTACT, "recent advert available");
        CHECK(mc_packet_parse(t_out + 4, n - 4u, t_pkt2), "parse cached advert");
        CHECK_MEM(t_pkt2 + PKT_OFF_PAYLOAD, pub, 32u, "correct peer");
        CHECK_EQ(t_pkt2[PKT_OFF_PATH], hop, "updated advert path");
    } else {
        CHECK(t_out[3] == RESP_CODE_ERR && t_out[4] == ERR_CODE_NOT_FOUND, "old advert evicted");
    }
}

static void test_advert_cache_retention(void) {
    extern u32 g_comp_blob_cnt, g_comp_adv_path_cnt;
    init_node(t_node_a, SEED_A, "Receiver", MC_ADV_TYPE_CHAT);
    g_comp_contact_cnt = g_comp_blob_cnt = g_comp_adv_path_cnt = 0u;
    const u8 automatic[] = { CMD_SET_OTHER_PARAMS, 0u };
    const u8 unlimited[] = { CMD_SET_AUTOADD_CONFIG, 0u, 0u };
    send_cmd(t_node_a, automatic, sizeof(automatic));
    send_cmd(t_node_a, unlimited, sizeof(unlimited));
    /* Fill both 16-entry caches, then insert two more distinct peers. */
    u8 keys[19][32];
    for (u8 i = 0; i < 18u; ++i)
        receive_cache_advert(i + 1u, i + 1u, 1735689600u, keys[i]);
    CHECK_EQ(g_comp_contact_cnt, 18u, "eviction keeps contact records");
    for (u8 i = 0; i < 18u; ++i)
        check_cached_peer(keys[i], i < 2u ? 0u : i + 1u);
    t_pass("companion_recent_adverts_and_routes_after_overflow");

    /* Peer 3 was oldest. A fresh advert moves it behind peer 18. */
    receive_cache_advert(3u, 99u, 1735689601u, keys[2]);
    receive_cache_advert(19u, 19u, 1735689602u, keys[18]);
    check_cached_peer(keys[2], 99u);
    check_cached_peer(keys[3], 0u);
    check_cached_peer(keys[18], 19u);
    CHECK_EQ(g_comp_contact_cnt, 19u, "refresh reuses contact");
    t_pass("companion_refreshed_peer_survives_eviction");

    /* Importing another card consumes only a blob slot. Peer 5 is now oldest. */
    init_node(t_node_b, SEED_B, "Imported", MC_ADV_TYPE_CHAT);
    u8 cmd[34] = { CMD_EXPORT_CONTACT };
    u32 n = send_cmd(t_node_b, cmd, 1u);
    CHECK(n > 4u && t_out[3] == RESP_CODE_EXPORT_CONTACT, "export import fixture");
    t_blob[0] = CMD_IMPORT_CONTACT;
    memcpy(t_blob + 1, t_out + 4, n - 4u);
    send_cmd(t_node_a, t_blob, n - 3u);
    CHECK_EQ(t_out[3], RESP_CODE_OK, "import into full cache");
    memcpy(cmd + 2, keys[4], 32u);
    cmd[1] = CMD_EXPORT_CONTACT;
    send_cmd(t_node_a, cmd + 1, 33u);
    CHECK(t_out[3] == RESP_CODE_ERR && t_out[4] == ERR_CODE_NOT_FOUND, "oldest blob evicted");
    cmd[0] = CMD_GET_ADVERT_PATH;
    cmd[1] = 0u;
    send_cmd(t_node_a, cmd, sizeof(cmd));
    CHECK(t_out[3] == RESP_CODE_ADVERT_PATH && t_out[9] == 5u, "oldest path retained");
    t_pass("companion_import_preserves_radio_path_cache");
    g_comp_contact_cnt = g_comp_blob_cnt = g_comp_adv_path_cnt = 0u;
}

/* ============================================================================
 * TEST 1: Channel Reactions (Flood + Scope + HashMode, Direct Path, Self-Seen)
 * ============================================================================ */
static void test_1_channel_reactions(void) {
    ALIGN4 u8 cmd[80];
    u8 hash[8];

    init_node(t_node_a, SEED_A, "Bob", MC_ADV_TYPE_CHAT);
    init_node(t_node_b, SEED_B, "Alice", MC_ADV_TYPE_CHAT);

    /* Negotiate v14 */
    cmd[0] = CMD_DEVICE_QUERY; cmd[1] = 14;
    CHECK(send_cmd(t_node_a, cmd, 2) >= 10 && t_out[3] == RESP_CODE_DEVICE_INFO, "t1_dev_query");

    /* SET_CHANNEL idx=1 "#dev" */
    memset(cmd, 0, 50);
    cmd[0] = CMD_SET_CHANNEL; cmd[1] = 1;
    memcpy(cmd + 2, "#dev", 4);
    memcpy(cmd + 34, CHAN1_SEC, 16);
    send_cmd(t_node_a, cmd, 50);
    CHECK_EQ(t_out[3], RESP_CODE_OK, "t1_set_ch1");

    cmd[0] = CMD_GET_CHANNEL; cmd[1] = 1;
    CHECK_EQ(send_cmd(t_node_a, cmd, 2), 53u, "t1_get_ch1_len");
    CHECK_EQ(t_out[3], RESP_CODE_CHANNEL_INFO, "t1_get_ch1_code");

    /* SET_FLOOD_SCOPE + SET_PATH_HASH_MODE(1 -> 2B) */
    cmd[0] = CMD_SET_FLOOD_SCOPE; cmd[1] = 0; memcpy(cmd + 2, SCOPE_KEY, 16);
    send_cmd(t_node_a, cmd, 18); CHECK_EQ(t_out[3], RESP_CODE_OK, "t1_scope");
    cmd[0] = CMD_SET_PATH_HASH_MODE; cmd[1] = 0; cmd[2] = 1;
    send_cmd(t_node_a, cmd, 3); CHECK_EQ(t_out[3], RESP_CODE_OK, "t1_hashmode");

    /* CMD_SEND_CHANNEL_DATA (62) Flood */
    cmd[0] = CMD_SEND_CHANNEL_DATA; cmd[1] = 1; cmd[2] = OUT_PATH_UNKNOWN;
    cmd[3] = 0x0E; cmd[4] = 0xFF;
    memcpy(cmd + 5, REACT_PAY, 5);
    send_cmd(t_node_a, cmd, 10); CHECK_EQ(t_out[3], RESP_CODE_OK, "t1_send_flood");

    CHECK_EQ(g_comp_tx_pkt[PKT_OFF_HEADER], (MC_PT_GRP_DATA << 2) | MC_ROUTE_TRANSPORT_FLOOD, "t1_hdr");
    CHECK_EQ(g_comp_tx_pkt[PKT_OFF_PATH_LEN], 0x40, "t1_plen");
    CHECK((rd_le16(g_comp_tx_pkt + PKT_OFF_TC0) | rd_le16(g_comp_tx_pkt + PKT_OFF_TC1)) != 0, "t1_tc");
    CHECK((rd_le16(t_node_a + NODE_OFF_FLAGS) & NODE_FLAG_TX_PENDING) != 0, "t1_tx_pend");

    mc_packet_hash(g_comp_tx_pkt, hash);
    CHECK_EQ(mc_seen_check_add(t_node_a + NODE_OFF_SEEN, hash), 1u, "t1_self_seen");

    /* Deliver to Node B */
    g_comp_tx_pkt[PKT_OFF_SNR] = 28;
    g_comp_tx_pkt[PKT_OFF_RSSI] = 75;
    CHECK_EQ(mc_companion_rx_packet(t_node_b, g_comp_tx_pkt, t_push, t_pkt2), 4u, "t1_rx_len");
    CHECK_EQ(t_push[3], PUSH_CODE_MSG_WAITING, "t1_push_wait");
    CHECK_EQ(g_ui_msg_count, 0u, "t1_no_ui_ring");

    cmd[0] = CMD_SYNC_NEXT_MESSAGE;
    CHECK_EQ(send_cmd(t_node_b, cmd, 1), 17u, "t1_sync_len");
    CHECK_EQ(t_out[3], RESP_CODE_CHANNEL_DATA_RECV, "t1_sync_code");
    CHECK_EQ(t_out[5], 0, "t1_sync_r5"); CHECK_EQ(t_out[6], 0, "t1_sync_r6");
    CHECK_EQ(t_out[7], 1, "t1_sync_ch"); CHECK_EQ(t_out[8], 0x40, "t1_sync_plen");
    CHECK_EQ(t_out[9], 0x0E, "t1_sync_dt0"); CHECK_EQ(t_out[10], 0xFF, "t1_sync_dt1");
    CHECK_EQ(t_out[11], 5, "t1_sync_dlen");
    CHECK_MEM(t_out + 12, REACT_PAY, 5, "t1_sync_pay");

    /* Reset scope & hash mode, then send Direct [0xAA, 0xBB] */
    cmd[0] = CMD_SET_FLOOD_SCOPE; cmd[1] = 0; send_cmd(t_node_a, cmd, 2);
    cmd[0] = CMD_SET_PATH_HASH_MODE; cmd[1] = 0; cmd[2] = 0; send_cmd(t_node_a, cmd, 3);

    cmd[0] = CMD_SEND_CHANNEL_DATA; cmd[1] = 1; cmd[2] = 2;
    cmd[3] = 0xAA; cmd[4] = 0xBB; cmd[5] = 0x0E; cmd[6] = 0xFF;
    memcpy(cmd + 7, REACT_PAY, 5);
    send_cmd(t_node_a, cmd, 12); CHECK_EQ(t_out[3], RESP_CODE_OK, "t1_direct_ok");
    CHECK_EQ(g_comp_tx_pkt[PKT_OFF_HEADER], (MC_PT_GRP_DATA << 2) | MC_ROUTE_DIRECT, "t1_dir_hdr");
    CHECK_EQ(g_comp_tx_pkt[PKT_OFF_PATH_LEN], 2, "t1_dir_plen");
    CHECK_EQ(g_comp_tx_pkt[PKT_OFF_PATH + 0], 0xAA, "t1_dir_p0");
    CHECK_EQ(g_comp_tx_pkt[PKT_OFF_PATH + 1], 0xBB, "t1_dir_p1");

    CHECK_EQ(mc_companion_rx_packet(t_node_b, g_comp_tx_pkt, t_push, t_pkt2), 4u, "t1_dir_rx");
    cmd[0] = CMD_SYNC_NEXT_MESSAGE; send_cmd(t_node_b, cmd, 1);
    CHECK_EQ(t_out[3], RESP_CODE_CHANNEL_DATA_RECV, "t1_dir_sync");
    CHECK_EQ(t_out[8], OUT_PATH_UNKNOWN, "t1_dir_sync_plen");
    t_pass("channel_reactions_flood_and_direct_tx_rx");

    /* The channel data type starts immediately after a three-byte hop. */
    const u8 direct[] = { CMD_SEND_CHANNEL_DATA, 1, 0x81, 0xAA, 0xBB, 0xCC,
                          0x0E, 0xFF, 0x41, 0x42, 0x43 };
    send_cmd(t_node_a, direct, sizeof(direct));
    CHECK_EQ(t_out[3], RESP_CODE_OK, "three-byte channel send");
    CHECK_EQ(mc_companion_rx_packet(t_node_b, g_comp_tx_pkt, t_push, t_pkt2), 4u, "channel RX");
    cmd[0] = CMD_SYNC_NEXT_MESSAGE;
    send_cmd(t_node_b, cmd, 1u);
    CHECK_EQ(t_out[3], RESP_CODE_CHANNEL_DATA_RECV, "channel data frame");
    CHECK_EQ(rd_le16(t_out + 9), 0xFF0Eu, "channel type intact");
    CHECK_EQ(t_out[11], 3u, "channel length intact");
    CHECK_MEM(t_out + 12, "ABC", 3u, "channel payload intact");
    t_pass("companion_three_byte_channel_path");
}

/* ============================================================================
 * TEST 2: Direct Reactions vs Human Chat, UI Message Ring, Return Path+ACK
 * ============================================================================ */
static void test_2_direct_reactions_and_ui_ring(void) {
    ALIGN4 u8 cmd[80];

    add_contact_cmd(t_node_a, t_node_b, MC_ADV_TYPE_CHAT, OUT_PATH_UNKNOWN);
    add_contact_cmd(t_node_b, t_node_a, MC_ADV_TYPE_CHAT, OUT_PATH_UNKNOWN);

    /* 1. Direct Reaction (CLI_DATA=1) Alice -> Bob */
    cmd[0] = CMD_SEND_TXT_MSG; cmd[1] = MC_TXT_TYPE_CLI_DATA; cmd[2] = 0;
    wr_le32(cmd + 3, 1735689610u);
    memcpy(cmd + 7, t_node_a + NODE_OFF_PUB_KEY, 6);
    memcpy(cmd + 13, "r:+", 3);
    CHECK_EQ(send_cmd(t_node_b, cmd, 16), 13u, "t2_dm_react_len");
    CHECK_EQ(t_out[3], RESP_CODE_SENT, "t2_dm_react_sent");
    CHECK_EQ(t_out[4], 1, "t2_dm_react_flood");

    memcpy(t_pkt1, g_comp_tx_pkt, PKT_STRUCT_SIZE);
    memset(t_pkt2, 0, PKT_STRUCT_SIZE);
    CHECK_EQ(mc_companion_rx_packet(t_node_a, t_pkt1, t_push, t_pkt2), 4u, "t2_react_rx");
    CHECK_EQ(t_push[3], PUSH_CODE_MSG_WAITING, "t2_react_push");
    CHECK_EQ(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN), 0u, "t2_react_no_ack");
    CHECK_EQ(g_ui_msg_count, 0u, "t2_react_no_ui");

    cmd[0] = CMD_SYNC_NEXT_MESSAGE;
    CHECK_EQ(send_cmd(t_node_a, cmd, 1), 22u, "t2_react_sync_len");
    CHECK_EQ(t_out[3], RESP_CODE_CONTACT_MSG_V3, "t2_react_v3");
    CHECK_EQ(t_out[14], MC_TXT_TYPE_CLI_DATA, "t2_react_type");
    CHECK_MEM(t_out + 19, "r:+", 3, "t2_react_body");

    /* 2. Human DM ("Privet!") Alice -> Bob over 2-hop flood [0x11, 0x22] */
    cmd[0] = CMD_SEND_TXT_MSG; cmd[1] = MC_TXT_TYPE_PLAIN; cmd[2] = 0;
    wr_le32(cmd + 3, 1735689620u);
    memcpy(cmd + 7, t_node_a + NODE_OFF_PUB_KEY, 6);
    memcpy(cmd + 13, "Privet!", 7);
    send_cmd(t_node_b, cmd, 20);
    CHECK_EQ(t_out[3], RESP_CODE_SENT, "t2_human_sent");
    u32 exp_ack = rd_le32(t_out + 5);

    memcpy(t_pkt1, g_comp_tx_pkt, PKT_STRUCT_SIZE);
    t_pkt1[PKT_OFF_PATH_LEN] = 2;
    t_pkt1[PKT_OFF_PATH + 0] = 0x11;
    t_pkt1[PKT_OFF_PATH + 1] = 0x22;
    memset(t_pkt2, 0, PKT_STRUCT_SIZE);
    CHECK_EQ(mc_companion_rx_packet(t_node_a, t_pkt1, t_push, t_pkt2), 4u, "t2_human_rx");

    CHECK_EQ(g_ui_msg_count, 1u, "t2_ui_cnt1");
    CHECK_MEM(g_ui_msg_ring + 4, "Alice", 6, "t2_ring0_from");
    CHECK_MEM(g_ui_msg_ring + 36, "Privet!", 8, "t2_ring0_text");
    CHECK_MEM(g_last_msg_from, "Alice", 6, "t2_last_from");
    CHECK_MEM(g_last_msg_text, "Privet!", 8, "t2_last_text");

    CHECK(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN) > 0, "t2_ack_built");
    CHECK_EQ((t_pkt2[PKT_OFF_HEADER] >> 2) & 0x0F, MC_PT_PATH, "t2_ack_is_path");

    cmd[0] = CMD_SYNC_NEXT_MESSAGE; send_cmd(t_node_a, cmd, 1);
    CHECK_EQ(t_out[3], RESP_CODE_CONTACT_MSG_V3, "t2_human_sync");

    /* Deliver return PATH+ACK to Alice -> PUSH_CODE_SEND_CONFIRMED */
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt2, t_push, t_pkt3), 12u, "t2_ack_rx");
    CHECK_EQ(t_push[3], PUSH_CODE_SEND_CONFIRMED, "t2_ack_push");
    CHECK_EQ(rd_le32(t_push + 4), exp_ack, "t2_ack_tag");

    /* Next Direct Reaction Alice -> Bob MUST route DIRECT with learned path [0x11, 0x22] */
    cmd[0] = CMD_SEND_TXT_MSG; cmd[1] = MC_TXT_TYPE_CLI_DATA; cmd[2] = 0;
    wr_le32(cmd + 3, 1735689630u);
    memcpy(cmd + 7, t_node_a + NODE_OFF_PUB_KEY, 6);
    memcpy(cmd + 13, "r:+", 3);
    send_cmd(t_node_b, cmd, 16);
    CHECK_EQ(t_out[3], RESP_CODE_SENT, "t2_dir_sent");
    CHECK_EQ(t_out[4], 0, "t2_dir_flag");
    CHECK_EQ(g_comp_tx_pkt[PKT_OFF_HEADER], (MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT, "t2_dir_hdr");
    CHECK_EQ(g_comp_tx_pkt[PKT_OFF_PATH_LEN], 2, "t2_dir_plen");
    CHECK_EQ(g_comp_tx_pkt[PKT_OFF_PATH + 0], 0x11, "t2_dir_p0");
    CHECK_EQ(g_comp_tx_pkt[PKT_OFF_PATH + 1], 0x22, "t2_dir_p1");

    mc_companion_rx_packet(t_node_a, g_comp_tx_pkt, t_push, t_pkt3);
    cmd[0] = CMD_SYNC_NEXT_MESSAGE; send_cmd(t_node_a, cmd, 1);

    /* 3. Human Channel Chat ("Bob: Yo!") -> g_ui_msg_count == 2 */
    cmd[0] = CMD_SEND_CHANNEL_TXT_MSG; cmd[1] = 0; cmd[2] = 1;
    wr_le32(cmd + 3, 1735689640u);
    memcpy(cmd + 7, "Yo!", 3);
    send_cmd(t_node_a, cmd, 10); CHECK_EQ(t_out[3], RESP_CODE_OK, "t2_ch_send");

    CHECK_EQ(mc_companion_rx_packet(t_node_b, g_comp_tx_pkt, t_push, t_pkt3), 4u, "t2_ch_rx");
    CHECK_EQ(g_ui_msg_count, 2u, "t2_ui_cnt2");
    CHECK_MEM(g_ui_msg_ring + UI_MSG_SLOT_STRIDE + 4, "#dev", 5, "t2_ring1_ch");
    CHECK_MEM(g_ui_msg_ring + UI_MSG_SLOT_STRIDE + 36, "Bob: Yo!", 9, "t2_ring1_txt");

    cmd[0] = CMD_SYNC_NEXT_MESSAGE; send_cmd(t_node_b, cmd, 1);
    CHECK_EQ(t_out[3], RESP_CODE_CHANNEL_MSG_V3, "t2_ch_v3");
    t_pass("direct_reactions_vs_human_chat_and_ui_ring");
}

/* ============================================================================
 * TEST 3: MCRS v3 0x70 / 0xE0 Peer Data Roundtrip
 * ============================================================================ */
static void test_3_mcrs_peer_data(void) {
    ALIGN4 u8 cmd[80];

    cmd[0] = MCEP_OPCODE; cmd[1] = MCEP_SUB_INFO;
    CHECK(send_cmd(t_node_a, cmd, 2) >= 19, "t3_info_len");
    CHECK_EQ(t_out[3], MCEP_OPCODE, "t3_info_op");
    CHECK_EQ(t_out[4], MCEP_SUB_INFO, "t3_info_sub");
    CHECK_EQ(t_out[5], MCEP_VERSION, "t3_info_ver");

    cmd[0] = MCEP_OPCODE; cmd[1] = MCEP_SUB_SEND_PEER_DATA; cmd[2] = 2;
    wr_le32(cmd + 3, 0x12345678u);
    memcpy(cmd + 7, t_node_b + NODE_OFF_PUB_KEY, 6);
    cmd[13] = 0xEF; cmd[14] = 0xBE;
    memcpy(cmd + 15, "PING", 4);
    CHECK_EQ(send_cmd(t_node_a, cmd, 19), 14u, "t3_send_len");
    CHECK_EQ(t_out[3], MCEP_OPCODE, "t3_send_op");
    CHECK_EQ(t_out[4], MCEP_SUB_SEND_PEER_DATA, "t3_send_sub");
    u32 exp_ack = rd_le32(t_out + 6);

    memcpy(t_pkt1, g_comp_tx_pkt, PKT_STRUCT_SIZE);
    memset(t_pkt2, 0, PKT_STRUCT_SIZE);
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 5u, "t3_rx_len");
    CHECK_EQ(t_push[3], MCEP_PUSH_OPCODE, "t3_rx_push_op");
    CHECK_EQ(t_push[4], MCEP_SUB_PEER_DATA_WAITING, "t3_rx_push_sub");
    CHECK(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN) >= 4u, "t3_auto_ack");
    CHECK_EQ(g_ui_msg_count, 2u, "t3_no_ui");

    cmd[0] = CMD_SYNC_NEXT_MESSAGE; send_cmd(t_node_b, cmd, 1);
    CHECK_EQ(t_out[3], RESP_CODE_NO_MORE_MSGS, "t3_msgq_isolated");

    cmd[0] = MCEP_OPCODE; cmd[1] = MCEP_SUB_SYNC_PEER_DATA;
    CHECK_EQ(send_cmd(t_node_b, cmd, 2), 24u, "t3_sync_len");
    CHECK_EQ(t_out[3], MCEP_OPCODE, "t3_sync_op");
    CHECK_EQ(t_out[4], MCEP_SUB_SYNC_PEER_DATA, "t3_sync_sub");
    CHECK_EQ(t_out[17], 0xEF, "t3_app0"); CHECK_EQ(t_out[18], 0xBE, "t3_app1");
    CHECK_EQ(t_out[19], 4, "t3_dlen");
    CHECK_MEM(t_out + 20, "PING", 4, "t3_body");

    CHECK_EQ(send_cmd(t_node_b, cmd, 2), 5u, "t3_sync_empty");

    CHECK_EQ(mc_companion_rx_packet(t_node_a, t_pkt2, t_push, t_pkt3), 12u, "t3_ack_rx");
    CHECK_EQ(t_push[3], PUSH_CODE_SEND_CONFIRMED, "t3_ack_push");
    CHECK_EQ(rd_le32(t_push + 4), exp_ack, "t3_ack_tag");
    t_pass("mcrs_peer_data_0x70_0xe0_roundtrip");
}

/* ============================================================================
 * TEST 4: Companion v14 Commands (ADVERT, Path, Export/Import/Share, Sign, CLI)
 * ============================================================================ */
static void test_4_companion_v14_cmds(void) {
    ALIGN4 u8 cmd[80];

    init_node(t_node_r, SEED_R, "Rptr1", MC_ADV_TYPE_REPEATER);
    CHECK(mc_advert_build_packet(t_node_r, t_pkt1) != 0, "t4_adv_build");
    t_pkt1[PKT_OFF_PATH_LEN] = 2;
    t_pkt1[PKT_OFF_PATH + 0] = 0x77;
    t_pkt1[PKT_OFF_PATH + 1] = 0x88;

    CHECK_EQ(mc_companion_rx_packet(t_node_a, t_pkt1, t_push, t_pkt2), 36u, "t4_adv_rx");
    CHECK_EQ(t_push[3], PUSH_CODE_ADVERT, "t4_adv_push");

    cmd[0] = CMD_GET_ADVERT_PATH; cmd[1] = 0;
    memcpy(cmd + 2, t_node_r + NODE_OFF_PUB_KEY, 32);
    CHECK_EQ(send_cmd(t_node_a, cmd, 34), 11u, "t4_adv_path_len");
    CHECK_EQ(t_out[3], RESP_CODE_ADVERT_PATH, "t4_adv_path_code");
    CHECK_EQ(t_out[8], 2, "t4_adv_plen");
    CHECK_EQ(t_out[9], 0x77, "t4_adv_p0"); CHECK_EQ(t_out[10], 0x88, "t4_adv_p1");

    /* EXPORT -> REMOVE -> GET_BY_KEY(NOT_FOUND) -> IMPORT -> GET_BY_KEY(OK) -> SHARE */
    cmd[0] = CMD_EXPORT_CONTACT; memcpy(cmd + 1, t_node_r + NODE_OFF_PUB_KEY, 32);
    CHECK(send_cmd(t_node_a, cmd, 33) >= 105, "t4_exp_len");
    CHECK_EQ(t_out[3], RESP_CODE_EXPORT_CONTACT, "t4_exp_code");
    u32 raw_len = (u32)rd_le16(t_out + 1) - 1u;
    memcpy(t_blob, t_out + 4, raw_len);

    cmd[0] = CMD_REMOVE_CONTACT; send_cmd(t_node_a, cmd, 33);
    CHECK_EQ(t_out[3], RESP_CODE_OK, "t4_rm_ok");
    cmd[0] = CMD_GET_CONTACT_BY_KEY; send_cmd(t_node_a, cmd, 33);
    CHECK(t_out[3] == RESP_CODE_ERR && t_out[4] == ERR_CODE_NOT_FOUND, "t4_rm_gone");

    t_push[0] = CMD_IMPORT_CONTACT; memcpy(t_push + 1, t_blob, raw_len);
    send_cmd(t_node_a, t_push, raw_len + 1); CHECK_EQ(t_out[3], RESP_CODE_OK, "t4_imp_ok");
    cmd[0] = CMD_GET_CONTACT_BY_KEY; send_cmd(t_node_a, cmd, 33);
    CHECK_EQ(t_out[3], RESP_CODE_CONTACT, "t4_imp_found");

    cmd[0] = CMD_SHARE_CONTACT; send_cmd(t_node_a, cmd, 33);
    CHECK_EQ(t_out[3], RESP_CODE_OK, "t4_share_ok");
    CHECK_EQ(g_comp_tx_pkt[PKT_OFF_HEADER], (MC_PT_ADVERT << 2) | MC_ROUTE_FLOOD, "t4_share_hdr");
    CHECK_EQ(g_comp_tx_pkt[PKT_OFF_PATH_LEN], 0, "t4_share_plen");

    /* SIGN_START / SIGN_DATA / SIGN_FINISH + Ed25519 verify */
    cmd[0] = CMD_SIGN_START; send_cmd(t_node_a, cmd, 1);
    CHECK_EQ(t_out[3], RESP_CODE_SIGN_START, "t4_sign_start");
    cmd[0] = CMD_SIGN_DATA; memcpy(cmd + 1, "MeshCoreASM", 11);
    send_cmd(t_node_a, cmd, 12); CHECK_EQ(t_out[3], RESP_CODE_OK, "t4_sign_data");
    cmd[0] = CMD_SIGN_FINISH;
    CHECK_EQ(send_cmd(t_node_a, cmd, 1), 68u, "t4_sign_fin_len");
    CHECK_EQ(t_out[3], RESP_CODE_SIGNATURE, "t4_sign_fin_code");
    CHECK_EQ(mc_ed25519_verify(t_node_a + NODE_OFF_PUB_KEY, (const u8 *)"MeshCoreASM", 11, t_out + 4), 1u, "t4_sign_ver");

    /* EXPORT / IMPORT PRIVATE KEY */
    cmd[0] = CMD_EXPORT_PRIVATE_KEY;
    CHECK_EQ(send_cmd(t_node_a, cmd, 1), 68u, "t4_exp_prv_len");
    CHECK_EQ(t_out[3], RESP_CODE_PRIVATE_KEY, "t4_exp_prv_code");
    cmd[0] = CMD_IMPORT_PRIVATE_KEY; memcpy(cmd + 1, t_out + 4, 64);
    send_cmd(t_node_a, cmd, 65); CHECK_EQ(t_out[3], RESP_CODE_OK, "t4_imp_prv_ok");

    /* CMD_RUN_CLI_COMMAND (66): "01|ver" -> "01|ommesh-fw 1" */
    cmd[0] = CMD_RUN_CLI_COMMAND; memcpy(cmd + 1, "01|ver", 6);
    CHECK(send_cmd(t_node_a, cmd, 7) >= 18, "t4_cli_len");
    CHECK_EQ(t_out[3], RESP_CODE_CLI_REPLY, "t4_cli_code");
    CHECK_MEM(t_out + 4, "01|ommesh-fw 1", 14, "t4_cli_val");

    /* Screen mode custom vars & CLI (default auto=0, off=2, manual=1, on=0) */
    CHECK_EQ(g_comp_screen_mode, 0u, "t4_screen_def_auto");
    cmd[0] = CMD_GET_CUSTOM_VARS;
    u32 cv_len = send_cmd(t_node_a, cmd, 1);
    CHECK(cv_len >= 16 && t_out[3] == RESP_CODE_CUSTOM_VARS, "t4_cv_get");

    cmd[0] = CMD_SET_CUSTOM_VAR; memcpy(cmd + 1, "screen:off", 10);
    send_cmd(t_node_a, cmd, 11);
    CHECK(t_out[3] == RESP_CODE_OK && g_comp_screen_mode == 2u, "t4_screen_set_off");

    cmd[0] = CMD_SET_CUSTOM_VAR; memcpy(cmd + 1, "screen:manual", 13);
    send_cmd(t_node_a, cmd, 14);
    CHECK(t_out[3] == RESP_CODE_OK && g_comp_screen_mode == 1u, "t4_screen_set_manual");

    cmd[0] = CMD_SET_CUSTOM_VAR; memcpy(cmd + 1, "screen:on", 9);
    send_cmd(t_node_a, cmd, 10);
    CHECK(t_out[3] == RESP_CODE_OK && g_comp_screen_mode == 0u, "t4_screen_set_on");

    cmd[0] = CMD_SET_CUSTOM_VAR; memcpy(cmd + 1, "screen:0", 8);
    send_cmd(t_node_a, cmd, 9);
    CHECK(t_out[3] == RESP_CODE_OK && g_comp_screen_mode == 2u, "t4_screen_set_0");

    cmd[0] = CMD_SET_CUSTOM_VAR; memcpy(cmd + 1, "screen:1", 8);
    send_cmd(t_node_a, cmd, 9);
    CHECK(t_out[3] == RESP_CODE_OK && g_comp_screen_mode == 0u, "t4_screen_set_1");

    /* GPS custom var sync (default enabled=1; gps:0/off -> ui=0xFF, gps:1/on -> ui=0) */
    CHECK_EQ(g_comp_gps_en, 1u, "t4_gps_def_on");
    g_comp_ts_dirty = 0;
    cmd[0] = CMD_SET_CUSTOM_VAR; memcpy(cmd + 1, "gps:0", 5);
    send_cmd(t_node_a, cmd, 6);
    CHECK(t_out[3] == RESP_CODE_OK && g_comp_gps_en == 0u && g_ui_gps_valid == 0xFFu && g_comp_ts_dirty == 1u, "t4_gps_set_0");

    cmd[0] = CMD_GET_CUSTOM_VARS;
    cv_len = send_cmd(t_node_a, cmd, 1);
    u32 found_gps0 = 0;
    for (u32 i = 4; i + 5 <= cv_len; i++) {
        if (memcmp(t_out + i, "gps:0", 5) == 0) found_gps0 = 1;
    }
    CHECK(found_gps0 == 1u, "t4_cv_has_gps0");

    g_comp_ts_dirty = 0;
    cmd[0] = CMD_SET_CUSTOM_VAR; memcpy(cmd + 1, "gps:1", 5);
    send_cmd(t_node_a, cmd, 6);
    CHECK(t_out[3] == RESP_CODE_OK && g_comp_gps_en == 1u && g_ui_gps_valid == 0u && g_comp_ts_dirty == 1u, "t4_gps_set_1");

    cmd[0] = CMD_GET_CUSTOM_VARS;
    cv_len = send_cmd(t_node_a, cmd, 1);
    u32 found_gps1 = 0;
    for (u32 i = 4; i + 5 <= cv_len; i++) {
        if (memcmp(t_out + i, "gps:1", 5) == 0) found_gps1 = 1;
    }
    CHECK(found_gps1 == 1u, "t4_cv_has_gps1");

    cmd[0] = CMD_SET_CUSTOM_VAR; memcpy(cmd + 1, "gps:off", 7);
    send_cmd(t_node_a, cmd, 8);
    CHECK(t_out[3] == RESP_CODE_OK && g_comp_gps_en == 0u && g_ui_gps_valid == 0xFFu, "t4_gps_set_off");

    cmd[0] = CMD_SET_CUSTOM_VAR; memcpy(cmd + 1, "gps:on", 6);
    send_cmd(t_node_a, cmd, 7);
    CHECK(t_out[3] == RESP_CODE_OK && g_comp_gps_en == 1u && g_ui_gps_valid == 0u, "t4_gps_set_on");

    /* Repeater CLI get/set screen */
    CHECK_EQ(g_rptr_screen_mode, 0u, "t4_rptr_screen_def");
    u32 rn = mc_repeater_cli(t_node_r, (const u8 *)"get screen", 10, t_out, 64);
    CHECK_EQ(rn, 6u, "t4_rptr_get_auto_len");
    CHECK_MEM(t_out, "> auto", 6, "t4_rptr_get_auto_val");

    rn = mc_repeater_cli(t_node_r, (const u8 *)"set screen off", 14, t_out, 64);
    CHECK(rn >= 2u && g_rptr_screen_mode == 2u, "t4_rptr_set_off");
    rn = mc_repeater_cli(t_node_r, (const u8 *)"set screen manual", 17, t_out, 64);
    CHECK(rn >= 2u && g_rptr_screen_mode == 1u, "t4_rptr_set_manual");
    rn = mc_repeater_cli(t_node_r, (const u8 *)"set screen auto", 15, t_out, 64);
    CHECK(rn >= 2u && g_rptr_screen_mode == 0u, "t4_rptr_set_auto");

    t_pass("companion_v14_commands_sign_contacts_cli");
}

/* ============================================================================
 * TEST 5: Repeater Air Login, Status, Telemetry, Control, Trace & Raw Pushes
 * ============================================================================ */
static void test_5_repeater_air_and_pushes(void) {
    ALIGN4 u8 cmd[80];

    strcpy((char *)(t_node_r + NODE_OFF_ADMIN_PASS), "secret");

    /* 1. LOGIN -> 0x85 + HAS_CONNECTION */
    cmd[0] = CMD_SEND_LOGIN;
    memcpy(cmd + 1, t_node_r + NODE_OFF_PUB_KEY, 32);
    memcpy(cmd + 33, "secret", 6);
    send_cmd(t_node_a, cmd, 39); CHECK_EQ(t_out[3], RESP_CODE_SENT, "t5_login_sent");
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, g_comp_tx_pkt, t_pkt2, 0), 1u, "t5_login_rptr");
    CHECK(mc_companion_rx_packet(t_node_a, t_pkt2, t_push, t_pkt3) >= 5, "t5_login_rx");
    CHECK_EQ(t_push[3], PUSH_CODE_LOGIN_SUCCESS, "t5_login_ok");

    cmd[0] = CMD_HAS_CONNECTION; send_cmd(t_node_a, cmd, 33);
    CHECK_EQ(t_out[3], RESP_CODE_OK, "t5_has_conn");

    /* 2. STATUS_REQ -> 0x87 */
    cmd[0] = CMD_SEND_STATUS_REQ; send_cmd(t_node_a, cmd, 33);
    CHECK_EQ(t_out[3], RESP_CODE_SENT, "t5_stat_sent");
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, g_comp_tx_pkt, t_pkt2, 0), 1u, "t5_stat_rptr");
    CHECK(mc_companion_rx_packet(t_node_a, t_pkt2, t_push, t_pkt3) >= 5, "t5_stat_rx");
    CHECK_EQ(t_push[3], PUSH_CODE_STATUS_RESPONSE, "t5_stat_push");

    /* 3. TELEMETRY_REQ self & remote -> 0x8B */
    cmd[0] = CMD_SEND_TELEMETRY_REQ; cmd[1] = 0; cmd[2] = 0; cmd[3] = 0;
    CHECK_EQ(send_cmd(t_node_a, cmd, 4), 15u, "t5_telem_self_len");
    CHECK_EQ(t_out[3], PUSH_CODE_TELEMETRY_RESPONSE, "t5_telem_self");

    memcpy(cmd + 4, t_node_r + NODE_OFF_PUB_KEY, 32);
    send_cmd(t_node_a, cmd, 36); CHECK_EQ(t_out[3], RESP_CODE_SENT, "t5_telem_rem_sent");
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, g_comp_tx_pkt, t_pkt2, 0), 1u, "t5_telem_rptr");
    mc_companion_rx_packet(t_node_a, t_pkt2, t_push, t_pkt3);
    CHECK_EQ(t_push[3], PUSH_CODE_TELEMETRY_RESPONSE, "t5_telem_rem_push");

    /* 3b. Internal MCU temperature (CayenneLPP ch1 LPP_TEMPERATURE 0x67) self (+36.5 C) & remote (-12.5 C) */
    t_node_a[NODE_OFF_TEMP_VALID] = 1;
    t_node_a[NODE_OFF_TEMP_DC + 0] = (u8)(365u & 0xFFu);
    t_node_a[NODE_OFF_TEMP_DC + 1] = (u8)((365u >> 8) & 0xFFu);
    t_sim_temp_dc = 365; /* self telemetry samples the fresh HAL temperature */
    cmd[0] = CMD_SEND_TELEMETRY_REQ; cmd[1] = 0; cmd[2] = 0; cmd[3] = 0;
    CHECK_EQ(send_cmd(t_node_a, cmd, 4), 19u, "t5_telem_self_temp_len");
    CHECK_EQ(t_out[15], 1u, "t5_telem_self_temp_ch");
    CHECK_EQ(t_out[16], (u8)LPP_TEMPERATURE, "t5_telem_self_temp_type");
    CHECK_EQ(t_out[17], 0x01u, "t5_telem_self_temp_hi");
    CHECK_EQ(t_out[18], 0x6Du, "t5_telem_self_temp_lo");

    t_node_r[NODE_OFF_TEMP_VALID] = 1;
    t_node_r[NODE_OFF_TEMP_DC + 0] = (u8)((u16)(-125) & 0xFFu);
    t_node_r[NODE_OFF_TEMP_DC + 1] = (u8)(((u16)(-125) >> 8) & 0xFFu);
    memcpy(cmd + 4, t_node_r + NODE_OFF_PUB_KEY, 32);
    send_cmd(t_node_a, cmd, 36); CHECK_EQ(t_out[3], RESP_CODE_SENT, "t5_telem_rem_t_sent");
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, g_comp_tx_pkt, t_pkt2, 0), 1u, "t5_telem_rptr_t");
    CHECK(mc_companion_rx_packet(t_node_a, t_pkt2, t_push, t_pkt3) >= 19u, "t5_telem_rem_t_len");
    CHECK_EQ(t_push[3], PUSH_CODE_TELEMETRY_RESPONSE, "t5_telem_rem_t_push");
    CHECK_EQ(t_push[15], 1u, "t5_telem_rem_t_ch");
    CHECK_EQ(t_push[16], (u8)LPP_TEMPERATURE, "t5_telem_rem_t_type");
    CHECK_EQ(t_push[17], 0xFFu, "t5_telem_rem_t_hi");
    CHECK_EQ(t_push[18], 0x83u, "t5_telem_rem_t_lo");
    t_node_a[NODE_OFF_TEMP_VALID] = 0;
    t_node_r[NODE_OFF_TEMP_VALID] = 0;

    /* 3c. Fresh HAL samples: good -> explicit INVALID -> good (no stale cache) */
    cmd[0] = CMD_SEND_TELEMETRY_REQ; cmd[1] = 0; cmd[2] = 0; cmd[3] = 0;
    t_sim_temp_dc = 265; /* 26.5 C */
    CHECK_EQ(send_cmd(t_node_a, cmd, 4), 19u, "t5_telem_temp_good_len");
    CHECK_EQ(t_out[15], 1u, "t5_telem_temp_good_ch");
    CHECK_EQ(t_out[16], (u8)LPP_TEMPERATURE, "t5_telem_temp_good_type");
    CHECK_EQ(t_out[17], 0x01u, "t5_telem_temp_good_hi");
    CHECK_EQ(t_out[18], 0x09u, "t5_telem_temp_good_lo");
    CHECK_EQ(t_node_a[NODE_OFF_TEMP_VALID], 1u, "t5_telem_temp_good_valid");

    t_sim_temp_dc = MC_TEMP_INVALID;
    CHECK_EQ(send_cmd(t_node_a, cmd, 4), 15u, "t5_telem_temp_invalid_len");
    CHECK_EQ(t_node_a[NODE_OFF_TEMP_VALID], 0u, "t5_telem_temp_invalid_cleared");
    CHECK_EQ(rd_le16(t_node_a + NODE_OFF_TEMP_DC), 265u, "t5_telem_temp_invalid_last_good");

    t_sim_temp_dc = 281; /* 28.1 C */
    CHECK_EQ(send_cmd(t_node_a, cmd, 4), 19u, "t5_telem_temp_recovered_len");
    CHECK_EQ(t_out[15], 1u, "t5_telem_temp_recovered_ch");
    CHECK_EQ(t_out[16], (u8)LPP_TEMPERATURE, "t5_telem_temp_recovered_type");
    CHECK_EQ(t_out[17], 0x01u, "t5_telem_temp_recovered_hi");
    CHECK_EQ(t_out[18], 0x19u, "t5_telem_temp_recovered_lo");
    CHECK_EQ(t_node_a[NODE_OFF_TEMP_VALID], 1u, "t5_telem_temp_recovered_valid");

    /* A board without a battery ADC still has valid MCU temperature telemetry. */
    u16 saved_batt_a = rd_le16(t_node_a + NODE_OFF_BATT_MV);
    u16 saved_batt_r = rd_le16(t_node_r + NODE_OFF_BATT_MV);
    wr_le16(t_node_a + NODE_OFF_BATT_MV, 0u);
    CHECK_EQ(send_cmd(t_node_a, cmd, 4), 15u, "t5_telem_no_adc_temp_len");
    CHECK_EQ(t_out[11], 1u, "t5_telem_no_adc_temp_ch");
    CHECK_EQ(t_out[12], LPP_TEMPERATURE, "t5_telem_no_adc_temp_type");
    CHECK_EQ(t_out[13], 0x01u, "t5_telem_no_adc_temp_hi");
    CHECK_EQ(t_out[14], 0x19u, "t5_telem_no_adc_temp_lo");
    t_sim_temp_dc = MC_TEMP_INVALID;
    CHECK_EQ(send_cmd(t_node_a, cmd, 4), 11u, "t5_telem_no_adc_empty");
    CHECK_EQ(t_out[3], PUSH_CODE_TELEMETRY_RESPONSE, "t5_telem_no_adc_self_prefix");
    wr_le16(t_node_a + NODE_OFF_BATT_MV, 3985u);
    CHECK_EQ(send_cmd(t_node_a, cmd, 4), 15u, "t5_telem_adc_recovered");
    CHECK_EQ(t_out[12], LPP_VOLTAGE, "t5_telem_adc_type");
    CHECK_EQ(t_out[13], 0x01u, "t5_telem_adc_hi");
    CHECK_EQ(t_out[14], 0x8fu, "t5_telem_adc_round_nearest");
    wr_le16(t_node_a + NODE_OFF_BATT_MV, saved_batt_a);

    wr_le16(t_node_r + NODE_OFF_BATT_MV, 0u);
    t_node_r[NODE_OFF_TEMP_VALID] = 1u;
    wr_le16(t_node_r + NODE_OFF_TEMP_DC, (u16)(-125));
    memcpy(cmd + 4, t_node_r + NODE_OFF_PUB_KEY, 32);
    send_cmd(t_node_a, cmd, 36);
    CHECK_EQ(t_out[3], RESP_CODE_SENT, "t5_telem_no_adc_remote_sent");
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, g_comp_tx_pkt, t_pkt2, 0), 1u, "t5_telem_no_adc_remote");
    CHECK(mc_companion_rx_packet(t_node_a, t_pkt2, t_push, t_pkt3) >= 15u, "t5_telem_no_adc_remote_len");
    CHECK_EQ(t_push[3], PUSH_CODE_TELEMETRY_RESPONSE, "t5_telem_no_adc_remote_push");
    CHECK_EQ(t_push[12], LPP_TEMPERATURE, "t5_telem_no_adc_remote_type");
    CHECK_EQ(t_push[13], 0xffu, "t5_telem_no_adc_remote_hi");
    CHECK_EQ(t_push[14], 0x83u, "t5_telem_no_adc_remote_lo");
    t_node_r[NODE_OFF_TEMP_VALID] = 0u;
    send_cmd(t_node_a, cmd, 36);
    CHECK_EQ(t_out[3], RESP_CODE_SENT, "t5_telem_no_readings_sent");
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, g_comp_tx_pkt, t_pkt2, 0), 1u, "t5_telem_no_readings_reply");
    u32 empty_push = mc_companion_rx_packet(t_node_a, t_pkt2, t_push, t_pkt3);
    CHECK(empty_push >= 11u, "t5_telem_no_readings_prefix");
    CHECK_EQ(t_push[3], PUSH_CODE_TELEMETRY_RESPONSE, "t5_telem_no_readings_push");
    for (u32 k = 11u; k < empty_push; k++) {
        CHECK_EQ(t_push[k], 0u, "t5_telem_no_readings_only_padding");
    }
    wr_le16(t_node_r + NODE_OFF_BATT_MV, saved_batt_r);
    t_node_a[NODE_OFF_TEMP_VALID] = 0;

    /* LOGOUT -> HAS_CONNECTION ERR */
    cmd[0] = CMD_LOGOUT; memcpy(cmd + 1, t_node_r + NODE_OFF_PUB_KEY, 32);
    send_cmd(t_node_a, cmd, 33); CHECK_EQ(t_out[3], RESP_CODE_OK, "t5_logout_ok");
    cmd[0] = CMD_HAS_CONNECTION; send_cmd(t_node_a, cmd, 33);
    CHECK_EQ(t_out[3], RESP_CODE_ERR, "t5_logout_gone");

    /* 4. CONTROL_DATA 0x80 -> 0x92 -> 0x8E */
    cmd[0] = CMD_SEND_CONTROL_DATA; cmd[1] = 0x80; cmd[2] = 0xFF;
    wr_le32(cmd + 3, 0x44332211u);
    send_cmd(t_node_a, cmd, 7); CHECK_EQ(t_out[3], RESP_CODE_OK, "t5_ctrl_ok");
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, g_comp_tx_pkt, t_pkt2, 0), 1u, "t5_ctrl_rptr");
    CHECK(mc_companion_rx_packet(t_node_a, t_pkt2, t_push, t_pkt3) >= 10, "t5_ctrl_rx");
    CHECK_EQ(t_push[3], PUSH_CODE_CONTROL_DATA, "t5_ctrl_push");

    /* 5. TRACE_PATH -> 0x89 */
    cmd[0] = CMD_SEND_TRACE_PATH;
    wr_le32(cmd + 1, 0xAABBCCDDu); wr_le32(cmd + 5, 0x01020304u);
    cmd[9] = 0; cmd[10] = 0x55;
    send_cmd(t_node_a, cmd, 11); CHECK_EQ(t_out[3], RESP_CODE_SENT, "t5_trace_sent");
    g_comp_tx_pkt[PKT_OFF_PATH_LEN] = 1;
    g_comp_tx_pkt[PKT_OFF_PATH + 0] = 0x14;
    CHECK(mc_companion_rx_packet(t_node_b, g_comp_tx_pkt, t_push, t_pkt3) >= 10, "t5_trace_rx");
    CHECK_EQ(t_push[3], PUSH_CODE_TRACE_DATA, "t5_trace_push");

    /* 6. RAW_DATA -> 0x84 */
    cmd[0] = CMD_SEND_RAW_DATA; cmd[1] = 0; memcpy(cmd + 2, "RAW!", 4);
    send_cmd(t_node_a, cmd, 6); CHECK_EQ(t_out[3], RESP_CODE_OK, "t5_raw_ok");
    CHECK_EQ(mc_companion_rx_packet(t_node_b, g_comp_tx_pkt, t_push, t_pkt3), 11u, "t5_raw_rx");
    CHECK_EQ(t_push[3], PUSH_CODE_RAW_DATA, "t5_raw_push");
    CHECK_EQ(t_push[7], 'R', "t5_raw_byte");
    t_pass("repeater_air_login_status_telem_disc_ctrl_trace_raw");
}

/* ============================================================================
 * TEST 6: OTA UI Prompt, Accept/Reject & Live Progress Globals
 * ============================================================================ */
static void test_6_ota_ui_prompt_and_progress(void) {
    memset(t_ota_sess, 0, sizeof(t_ota_sess));
    memset(t_ota_img, 0, sizeof(t_ota_img));
    memset(t_ota_env, 0, sizeof(t_ota_env));

    mc_ota_init(t_ota_sess, &g_ota_vt, t_ota_slot);
    mc_ota_set_policy(t_ota_sess, 0, MCEP_BOARD_HELTEC_V4, MCEP_ROLE_COMPANION, 0u);

    /* Valid 128B ESP32 image with chip=0x0009, hash_appended=1, sha256@96..127 */
    t_ota_img[0] = 0xE9; t_ota_img[1] = 1;
    t_ota_img[12] = 0x09; t_ota_img[13] = 0x00;
    t_ota_img[23] = 1;
    wr_le32(t_ota_img + 24, 0x3C000020u);
    wr_le32(t_ota_img + 28, 60u);
    memcpy(t_ota_img + 32, "MCRS", 4);
    t_ota_img[36] = MCEP_VERSION;
    t_ota_img[37] = MCEP_BOARD_HELTEC_V4;
    t_ota_img[38] = MCEP_ROLE_COMPANION;
    t_ota_img[48] = 11u;
    memcpy(t_ota_img + 49, "ommesh-fw 1", 11u);
    t_ota_img[95] = 0xEFu;
    for (u32 j = 32u; j < 92u; j++) t_ota_img[95] ^= t_ota_img[j];
    mc_sha256(t_ota_img, 96, t_ota_img + 96);
    mc_sha256(t_ota_img, 128, t_ota_sha);

    /* 64B unsigned MCFW v1 manifest ("v2.0.0-ota") wrapped in MANIFEST chunk header */
    wr_le16(t_ota_env + 0, 0);
    wr_le16(t_ota_env + 2, 64);
    t_ota_env[4] = 64;
    u8 *m = t_ota_env + 5;
    memcpy(m, "MCFW", 4);
    m[4] = 1; m[5] = MCEP_BOARD_HELTEC_V4; m[6] = MCEP_ROLE_COMPANION; m[7] = 0;
    wr_le32(m + 8, 29u); wr_le32(m + 12, 128u);
    memcpy(m + 16, t_ota_sha, 32);
    wr_le32(m + 48, 1735689600u);
    m[52] = 10;
    memcpy(m + 53, "v2.0.0-ota", 10);
    m[63] = 0;

    g_ui_ota_prompt_en = 1;
    g_ui_ota_decision = 0;
    g_ui_ota_state = 0;

    CHECK_EQ(mc_ota_handle_req(t_ota_sess, REQ_TYPE_OTA_MANIFEST, t_ota_env, 69, t_out, 64), 3u, "t6_man_len");
    CHECK_EQ(t_out[0], OTA_ERR_OK, "t6_man_ok");
    CHECK_EQ(g_ui_ota_state, OTA_UI_PROMPT, "t6_state_prompt");
    CHECK_EQ(g_ui_ota_total, 128u, "t6_total");
    CHECK_MEM(g_ui_ota_ver, "v2.0.0-ota", 11, "t6_ver");

    /* OTA_BEGIN payload */
    wr_le32(t_in + 0, 128u);
    memcpy(t_in + 4, t_ota_sha, 32);
    wr_le16(t_in + 36, 64u);

    /* Gated before decision */
    mc_ota_handle_req(t_ota_sess, REQ_TYPE_OTA_BEGIN, t_in, 38, t_out, 64);
    CHECK(t_out[0] != OTA_ERR_OK, "t6_begin_gated");
    CHECK_EQ(g_ui_ota_state, OTA_UI_PROMPT, "t6_still_prompt");

    /* REJECT resets to IDLE */
    g_ui_ota_decision = OTA_DECISION_REJECT;
    mc_ota_handle_req(t_ota_sess, REQ_TYPE_OTA_BEGIN, t_in, 38, t_out, 64);
    CHECK(t_out[0] != OTA_ERR_OK, "t6_begin_rej");
    CHECK_EQ(g_ui_ota_state, OTA_UI_IDLE, "t6_idle");
    CHECK_EQ(g_ui_ota_decision, 0u, "t6_dec_clr");

    /* Re-send MANIFEST -> ACCEPT -> RECEIVING -> 2 chunks -> COMMIT -> READY */
    mc_ota_handle_req(t_ota_sess, REQ_TYPE_OTA_MANIFEST, t_ota_env, 69, t_out, 64);
    CHECK_EQ(g_ui_ota_state, OTA_UI_PROMPT, "t6_prompt2");

    g_ui_ota_decision = OTA_DECISION_ACCEPT;
    CHECK_EQ(mc_ota_handle_req(t_ota_sess, REQ_TYPE_OTA_BEGIN, t_in, 38, t_out, 64), 3u, "t6_acc_len");
    CHECK(t_out[0] == OTA_ERR_OK && rd_le16(t_out + 1) == 2u, "t6_acc_ok");
    CHECK_EQ(g_ui_ota_state, OTA_UI_RECEIVING, "t6_recv");

    wr_le16(t_in, 0); memcpy(t_in + 2, t_ota_img, 64);
    mc_ota_handle_req(t_ota_sess, REQ_TYPE_OTA_DATA, t_in, 66, t_out, 64);
    CHECK_EQ(g_ui_ota_done, 64u, "t6_done64");

    wr_le16(t_in, 1); memcpy(t_in + 2, t_ota_img + 64, 64);
    mc_ota_handle_req(t_ota_sess, REQ_TYPE_OTA_DATA, t_in, 66, t_out, 64);
    CHECK_EQ(g_ui_ota_done, 128u, "t6_done128");

    CHECK_EQ(mc_ota_handle_req(t_ota_sess, REQ_TYPE_OTA_COMMIT, t_in, 0, t_out, 64), 1u, "t6_commit_len");
    CHECK_EQ(t_out[0], OTA_ERR_OK, "t6_commit_ok");
    CHECK_EQ(g_ui_ota_state, OTA_UI_READY, "t6_ready");
    t_pass("ota_ui_prompt_accept_reject_and_progress");
}

static u32 t6_begin(u8 sha_xor) {
    wr_le32(t_in + 0, 128u);
    memcpy(t_in + 4, t_ota_sha, 32);
    t_in[4] ^= sha_xor;
    wr_le16(t_in + 36, 64u);
    CHECK_EQ(mc_ota_handle_req(t_ota_sess, REQ_TYPE_OTA_BEGIN, t_in, 38, t_out, 64), 3u, "t6b_begin_len");
    return t_out[0];
}

/* The owner's consent covers only the image that was on the screen. */
static void test_6b_ota_consent_bound_to_image(void) {
    memset(t_ota_sess, 0, sizeof(t_ota_sess));
    mc_ota_init(t_ota_sess, &g_ota_vt, t_ota_slot);
    mc_ota_set_policy(t_ota_sess, 0, MCEP_BOARD_HELTEC_V4, MCEP_ROLE_COMPANION, 0u);
    g_ui_ota_prompt_en = 1u;

    mc_ota_handle_req(t_ota_sess, REQ_TYPE_OTA_MANIFEST, t_ota_env, 69, t_out, 64);
    CHECK_EQ(g_ui_ota_state, OTA_UI_PROMPT, "t6b_prompt");
    g_ui_ota_decision = OTA_DECISION_ACCEPT;
    /* Another image arrives after the button was pressed: ask again, under its own name */
    CHECK(t6_begin(1u) != OTA_ERR_OK, "t6b_other_image_refused");
    CHECK_EQ(g_ui_ota_state, OTA_UI_PROMPT, "t6b_other_image_prompts");
    CHECK_EQ(g_ui_ota_decision, OTA_DECISION_NONE, "t6b_consent_dropped");
    CHECK_MEM(g_ui_ota_ver, "raw", 4, "t6b_other_image_not_shown_as_v2");

    /* The accepted image itself starts, and restarts after a broken transfer */
    mc_ota_handle_req(t_ota_sess, REQ_TYPE_OTA_MANIFEST, t_ota_env, 69, t_out, 64);
    CHECK_MEM(g_ui_ota_ver, "v2.0.0-ota", 11, "t6b_ver_back");
    g_ui_ota_decision = OTA_DECISION_ACCEPT;
    CHECK_EQ(t6_begin(0u), OTA_ERR_OK, "t6b_accepted_starts");
    mc_ota_handle_req(t_ota_sess, REQ_TYPE_OTA_MANIFEST, t_ota_env, 69, t_out, 64);
    CHECK_EQ(t6_begin(0u), OTA_ERR_OK, "t6b_accepted_restarts");
    /* The transfer broke off; a different image must not ride on the old consent */
    CHECK(t6_begin(1u) != OTA_ERR_OK, "t6b_later_image_refused");
    CHECK_EQ(g_ui_ota_state, OTA_UI_PROMPT, "t6b_later_image_prompts");

    /* An update the node started itself does not ask */
    g_ui_ota_decision = OTA_DECISION_LOCAL;
    CHECK_EQ(t6_begin(0u), OTA_ERR_OK, "t6b_local_starts");
    mc_ota_handle_req(t_ota_sess, REQ_TYPE_OTA_ABORT, t_in, 0, t_out, 64);
    g_ui_ota_prompt_en = 0u;
    t_pass("ota_consent_bound_to_image");
}

extern u8  g_ota_req_src;
extern u32 mc_ota_get_received_cnt(const void *sess);
static u32 t6_from(u8 src, u8 op, const u8 *in, u32 len) {
    g_ota_req_src = src;
    memset(t_out, 0xEE, 8);
    return mc_ota_handle_req(t_ota_sess, op, in, len, t_out, 64);
}

/* A host on the network must not disturb an update that runs over another channel. */
static void test_6c_ota_channel_isolation(void) {
    ALIGN4 u8 beg[40], dat[68];
    memset(t_ota_sess, 0, sizeof(t_ota_sess));
    mc_ota_init(t_ota_sess, &g_ota_vt, t_ota_slot);
    mc_ota_set_policy(t_ota_sess, 0, MCEP_BOARD_HELTEC_V4, MCEP_ROLE_COMPANION, 0u);
    wr_le32(beg + 0, 128u); memcpy(beg + 4, t_ota_sha, 32); wr_le16(beg + 36, 64u);

    CHECK_EQ(t6_from(OTA_SRC_BLE, REQ_TYPE_OTA_BEGIN, beg, 38), 3u, "t6c_begin");
    CHECK_EQ(t_out[0], OTA_ERR_OK, "t6c_begin_ok");
    wr_le16(dat, 0); memcpy(dat + 2, t_ota_img, 64);
    t6_from(OTA_SRC_BLE, REQ_TYPE_OTA_DATA, dat, 66);
    CHECK_EQ(mc_ota_get_received_cnt(t_ota_sess), 1u, "t6c_chunk0");

    CHECK_EQ(t6_from(OTA_SRC_TCP, REQ_TYPE_OTA_ABORT, beg, 0), 1u, "t6c_abort_len");
    CHECK_EQ(t_out[0], OTA_ERR_BUSY, "t6c_abort_refused");
    CHECK_EQ(t6_from(OTA_SRC_TCP, REQ_TYPE_OTA_BEGIN, beg, 38), 3u, "t6c_begin2_len");
    CHECK_EQ(t_out[0], OTA_ERR_BUSY, "t6c_begin2_refused");
    CHECK_EQ(t6_from(OTA_SRC_HTTP, REQ_TYPE_OTA_MANIFEST, t_ota_env, 69), 3u, "t6c_manifest_len");
    CHECK_EQ(t_out[0], OTA_ERR_BUSY, "t6c_manifest_refused");
    CHECK_EQ(t6_from(OTA_SRC_LORA, REQ_TYPE_OTA_COMMIT, beg, 0), 1u, "t6c_commit_len");
    CHECK_EQ(t_out[0], OTA_ERR_BUSY, "t6c_commit_refused");
    wr_le16(dat, 1); memset(dat + 2, 0x5A, 64);
    CHECK_EQ(t6_from(OTA_SRC_TCP, REQ_TYPE_OTA_DATA, dat, 66), 0u, "t6c_data_silent");
    CHECK_EQ(mc_ota_get_received_cnt(t_ota_sess), 1u, "t6c_foreign_chunk_dropped");
    CHECK(t6_from(OTA_SRC_TCP, REQ_TYPE_OTA_STATUS, beg, 0) >= 6u && t_out[0] == OTA_ERR_OK, "t6c_status_open");

    /* The owner's own channel finishes the update */
    memcpy(dat + 2, t_ota_img + 64, 64);
    t6_from(OTA_SRC_BLE, REQ_TYPE_OTA_DATA, dat, 66);
    CHECK_EQ(t6_from(OTA_SRC_BLE, REQ_TYPE_OTA_COMMIT, beg, 0), 1u, "t6c_commit");
    CHECK_EQ(t_out[0], OTA_ERR_OK, "t6c_commit_ok");

    /* Serial always takes over: the owner is at the board */
    memset(t_ota_sess, 0, sizeof(t_ota_sess));
    mc_ota_init(t_ota_sess, &g_ota_vt, t_ota_slot);
    mc_ota_set_policy(t_ota_sess, 0, MCEP_BOARD_HELTEC_V4, MCEP_ROLE_COMPANION, 0u);
    t6_from(OTA_SRC_BLE, REQ_TYPE_OTA_BEGIN, beg, 38);
    t6_from(OTA_SRC_SERIAL, REQ_TYPE_OTA_BEGIN, beg, 38);
    CHECK_EQ(t_out[0], OTA_ERR_OK, "t6c_serial_takes_over");
    t6_from(OTA_SRC_BLE, REQ_TYPE_OTA_ABORT, beg, 0);
    CHECK_EQ(t_out[0], OTA_ERR_BUSY, "t6c_session_now_serial");
    t6_from(OTA_SRC_SERIAL, REQ_TYPE_OTA_ABORT, beg, 0);
    CHECK_EQ(t_out[0], OTA_ERR_OK, "t6c_serial_abort");
    t_pass("ota_channel_isolation");
}

/* ============================================================================
 * TEST 7: QA Adversarial Edge Cases (40ch, Scope, MCRS, Unique TS, Iter)
 * ============================================================================ */
static void test_7_qa_adversarial_parity(void) {
    ALIGN4 u8 cmd[80];
    u8 h1[8], h2[8];

    /* 1. 40th channel (slot 39), idx=40 NOT_FOUND, data_type=0 ILLEGAL_ARG */
    memset(cmd, 0, sizeof(cmd));
    cmd[0] = CMD_SET_CHANNEL; cmd[1] = 39;
    memcpy(cmd + 2, "#dev", 4); memcpy(cmd + 34, CHAN1_SEC, 16);
    send_cmd(t_node_a, cmd, 50); CHECK_EQ(t_out[3], RESP_CODE_OK, "t7_ch39_set");

    cmd[0] = CMD_GET_CHANNEL; cmd[1] = 39; send_cmd(t_node_a, cmd, 2);
    CHECK(t_out[3] == RESP_CODE_CHANNEL_INFO && t_out[4] == 39, "t7_ch39_get");

    cmd[0] = CMD_SEND_CHANNEL_DATA; cmd[1] = 40; cmd[2] = 0xFF;
    cmd[3] = 0x0E; cmd[4] = 0xFF; cmd[5] = 0x42;
    send_cmd(t_node_a, cmd, 6);
    CHECK(t_out[3] == RESP_CODE_ERR && t_out[4] == ERR_CODE_NOT_FOUND, "t7_ch40_err");

    cmd[1] = 39; cmd[3] = 0; cmd[4] = 0;
    send_cmd(t_node_a, cmd, 6);
    CHECK(t_out[3] == RESP_CODE_ERR && t_out[4] == ERR_CODE_ILLEGAL_ARG, "t7_dt0_err");

    /* 2. Scoped flood on ch39 & MCRS SUB_SEND_PEER_DATA */
    cmd[0] = CMD_SET_FLOOD_SCOPE; cmd[1] = 0; memcpy(cmd + 2, SCOPE_KEY, 16);
    send_cmd(t_node_a, cmd, 18); CHECK_EQ(t_out[3], RESP_CODE_OK, "t7_scope");
    cmd[0] = CMD_SET_PATH_HASH_MODE; cmd[1] = 0; cmd[2] = 1; send_cmd(t_node_a, cmd, 3);

    cmd[0] = CMD_SEND_CHANNEL_DATA; cmd[1] = 39; cmd[2] = 0xFF;
    cmd[3] = 0x0E; cmd[4] = 0xFF; cmd[5] = 0x42;
    send_cmd(t_node_a, cmd, 6); CHECK_EQ(t_out[3], RESP_CODE_OK, "t7_ch39_scoped");
    CHECK_EQ(g_comp_tx_pkt[PKT_OFF_HEADER], (MC_PT_GRP_DATA << 2) | MC_ROUTE_TRANSPORT_FLOOD, "t7_sc_hdr");
    CHECK_EQ(g_comp_tx_pkt[PKT_OFF_PATH_LEN], 0x40, "t7_sc_plen");
    CHECK(rd_le16(g_comp_tx_pkt + PKT_OFF_TC0) != 0 && rd_le16(g_comp_tx_pkt + PKT_OFF_TC1) == 0, "t7_sc_tc");

    add_contact_cmd(t_node_a, t_node_b, MC_ADV_TYPE_CHAT, OUT_PATH_UNKNOWN);
    cmd[0] = MCEP_OPCODE; cmd[1] = MCEP_SUB_SEND_PEER_DATA; cmd[2] = 0;
    wr_le32(cmd + 3, 0x13572468u);
    memcpy(cmd + 7, t_node_b + NODE_OFF_PUB_KEY, 6);
    cmd[13] = 0xEF; cmd[14] = 0xBE; cmd[15] = 'O'; cmd[16] = 'K';
    send_cmd(t_node_a, cmd, 17); CHECK_EQ(t_out[3], MCEP_OPCODE, "t7_mcrs_sc");
    CHECK_EQ(g_comp_tx_pkt[PKT_OFF_HEADER], (MC_PT_TXT_MSG << 2) | MC_ROUTE_TRANSPORT_FLOOD, "t7_mcrs_hdr");
    CHECK_EQ(g_comp_tx_pkt[PKT_OFF_PATH_LEN], 0x40, "t7_mcrs_plen");
    CHECK(rd_le16(g_comp_tx_pkt + PKT_OFF_TC0) != 0 && rd_le16(g_comp_tx_pkt + PKT_OFF_TC1) == 0, "t7_mcrs_tc");

    cmd[13] = 0; cmd[14] = 0;
    send_cmd(t_node_a, cmd, 17);
    CHECK(t_out[3] == RESP_CODE_ERR && t_out[4] == ERR_CODE_ILLEGAL_ARG, "t7_mcrs_app0");

    /* Explicit unscoped [54, 1] */
    cmd[0] = CMD_SET_FLOOD_SCOPE; cmd[1] = 1; send_cmd(t_node_a, cmd, 2);
    cmd[0] = CMD_SET_PATH_HASH_MODE; cmd[1] = 0; cmd[2] = 0; send_cmd(t_node_a, cmd, 3);
    cmd[0] = CMD_SEND_CHANNEL_DATA; cmd[1] = 39; cmd[2] = 0xFF;
    cmd[3] = 0x0E; cmd[4] = 0xFF; cmd[5] = 0x42;
    send_cmd(t_node_a, cmd, 6);
    CHECK_EQ(g_comp_tx_pkt[PKT_OFF_HEADER], (MC_PT_GRP_DATA << 2) | MC_ROUTE_FLOOD, "t7_unscoped");
    CHECK_EQ(rd_le16(g_comp_tx_pkt + PKT_OFF_TC0), 0u, "t7_unscoped_tc0");

    /* 3. Two back-to-back DM reactions w/ same ts -> ack_tag == 0 & distinct hashes */
    cmd[0] = CMD_SEND_TXT_MSG; cmd[1] = MC_TXT_TYPE_CLI_DATA; cmd[2] = 0;
    wr_le32(cmd + 3, 1735689610u);
    memcpy(cmd + 7, t_node_a + NODE_OFF_PUB_KEY, 6);
    memcpy(cmd + 13, "r:+", 3);
    send_cmd(t_node_b, cmd, 16);
    CHECK(t_out[3] == RESP_CODE_SENT && rd_le32(t_out + 5) == 0u, "t7_dm_r1");
    mc_packet_hash(g_comp_tx_pkt, h1);
    send_cmd(t_node_b, cmd, 16);
    CHECK(t_out[3] == RESP_CODE_SENT && rd_le32(t_out + 5) == 0u, "t7_dm_r2");
    mc_packet_hash(g_comp_tx_pkt, h2);
    CHECK(memcmp(h1, h2, 8) != 0, "t7_dm_distinct_hash");

    cmd[1] = 2; send_cmd(t_node_b, cmd, 16);
    CHECK(t_out[3] == RESP_CODE_ERR && t_out[4] == ERR_CODE_UNSUPPORTED_CMD, "t7_bad_txt_type");

    /* 4. SIGN_START=9B, REPEAT_FREQ=28B, PATH_DISC, ANON, RAW_PKT, GET_CONTACTS iterator */
    cmd[0] = CMD_SIGN_START;
    CHECK_EQ(send_cmd(t_node_a, cmd, 1), 9u, "t7_sign_start_len");
    CHECK(t_out[3] == RESP_CODE_SIGN_START && t_out[4] == 0, "t7_sign_start_val");

    cmd[0] = CMD_GET_ALLOWED_REPEAT_FREQ;
    CHECK_EQ(send_cmd(t_node_a, cmd, 1), 28u, "t7_rep_freq_len");
    CHECK_EQ(t_out[3], RESP_CODE_ALLOWED_REPEAT_FREQ, "t7_rep_freq_code");

    memset(cmd, 0, 40);
    cmd[0] = CMD_SEND_PATH_DISCOVERY_REQ; cmd[2] = 0xEE; cmd[3] = 0xEE;
    send_cmd(t_node_a, cmd, 34);
    CHECK(t_out[3] == RESP_CODE_ERR && t_out[4] == ERR_CODE_NOT_FOUND, "t7_pdisc_unk");

    memcpy(cmd + 2, t_node_r + NODE_OFF_PUB_KEY, 32);
    send_cmd(t_node_a, cmd, 34);
    CHECK(t_out[3] == RESP_CODE_SENT && t_out[4] == 1, "t7_pdisc_ok");

    cmd[0] = CMD_SEND_ANON_REQ; memcpy(cmd + 1, t_node_r + NODE_OFF_PUB_KEY, 32);
    cmd[33] = 1; cmd[34] = 2;
    send_cmd(t_node_a, cmd, 35); CHECK_EQ(t_out[3], RESP_CODE_SENT, "t7_anon_ok");

    cmd[0] = CMD_SEND_RAW_PACKET; cmd[1] = 0; cmd[2] = 0x39; cmd[3] = 0; cmd[4] = 'Z';
    send_cmd(t_node_a, cmd, 5);
    CHECK(t_out[3] == RESP_CODE_OK && g_comp_tx_pkt[PKT_OFF_HEADER] == 0x39, "t7_raw_pkt");

    cmd[0] = CMD_GET_CONTACTS; send_cmd(t_node_a, cmd, 1);
    CHECK_EQ(t_out[3], RESP_CODE_CONTACTS_START, "t7_get_contacts");
    u32 cnt = 0;
    for (;;) {
        u32 n = mc_companion_poll_iter_frame(t_out);
        CHECK(n > 0, "t7_iter_nz");
        if (t_out[3] == RESP_CODE_END_OF_CONTACTS) break;
        CHECK_EQ(t_out[3], RESP_CODE_CONTACT, "t7_iter_contact");
        cnt++;
        CHECK(cnt < 64, "t7_iter_bound");
    }
    CHECK(cnt >= 2, "t7_iter_min2");
    t_pass("qa_adversarial_v14_scope_unique_ts_40ch_mcrs");
}

/* ============================================================================
 * TEST 8: On-Device Companion OTA Check Engine (FW_QUERY 0x1C + RESPONSE)
 * ============================================================================ */
static void test_8_companion_ota_check_engine(void) {
    ALIGN4 u8 shared[32];
    ALIGN4 u8 plain[64];
    ALIGN4 u8 reply_plain[64];

    /* 1. No OTA root key -> immediate OTA_CHK_CHECKING (1), then OTA_CHK_NO_ROOT (2) at +600 ms */
    memset(g_comp_ota_policy, 0, 24);
    wr_le32(t_node_a + NODE_OFF_UPTIME_MS, 10000u);
    g_comp_screen_dirty = 0;
    g_comp_ts_dirty = 0;
    CHECK_EQ(mc_companion_ota_check_trigger(t_node_a, 0, g_comp_tx_pkt), 0u, "t8_noroot_ret");
    CHECK_EQ(g_ui_ota_chk, OTA_CHK_CHECKING, "t8_noroot_checking");
    CHECK(g_comp_ts_dirty == 1u && g_comp_screen_dirty == 0u, "t8_trigger_redraw_only");
    wr_le32(t_node_a + NODE_OFF_UPTIME_MS, 10500u);
    CHECK_EQ(mc_companion_ota_check_poll(t_node_a), 0u, "t8_noroot_500ms");
    CHECK_EQ(g_ui_ota_chk, OTA_CHK_CHECKING, "t8_noroot_still_chk");
    wr_le32(t_node_a + NODE_OFF_UPTIME_MS, 10600u);
    g_comp_screen_dirty = 0;
    g_comp_ts_dirty = 0;
    CHECK_EQ(mc_companion_ota_check_poll(t_node_a), 1u, "t8_noroot_600ms");
    CHECK_EQ(g_ui_ota_chk, OTA_CHK_NO_ROOT, "t8_noroot_res");
    CHECK(g_comp_ts_dirty == 1u && g_comp_screen_dirty == 0u, "t8_poll_redraw_only");

    /* 2. Pinned root key, no 0-hop repeater neighbor -> OTA_CHK_NO_RPTR (3) at +600 ms */
    memset(g_comp_ota_roots, 0xAA, 32);
    memset(g_comp_ota_owners, 0xBB, 32);
    wr_le32(g_comp_ota_policy + 0, (u32)(uintptr_t)g_comp_ota_roots);
    wr_le32(g_comp_ota_policy + 4, 1u);
    wr_le32(g_comp_ota_policy + 8, (u32)(uintptr_t)g_comp_ota_owners);
    wr_le32(g_comp_ota_policy + 12, 1u);
    wr_le32(t_node_a + NODE_OFF_NEIGHBOR_COUNT, 0u);
    wr_le32(t_node_a + NODE_OFF_UPTIME_MS, 20000u);
    CHECK_EQ(mc_companion_ota_check_trigger(t_node_a, 0, g_comp_tx_pkt), 0u, "t8_norptr_ret");
    CHECK_EQ(g_ui_ota_chk, OTA_CHK_CHECKING, "t8_norptr_checking");
    wr_le32(t_node_a + NODE_OFF_UPTIME_MS, 20600u);
    CHECK_EQ(mc_companion_ota_check_poll(t_node_a), 1u, "t8_norptr_600ms");
    CHECK_EQ(g_ui_ota_chk, OTA_CHK_NO_RPTR, "t8_norptr_res");

    /* 3. Add 0-hop Repeater neighbor (t_node_r) -> builds direct ANON_REQ FW_QUERY (0x1C) */
    u8 *nb = t_node_a + NODE_OFF_NEIGHBORS;
    memset(nb, 0, NEIGHBOR_STRIDE);
    memcpy(nb, t_node_r + NODE_OFF_PUB_KEY, 32);
    nb[36] = (u8)24; /* +6.0 dB SNR */
    nb[38] = 0;      /* 0 hops (direct) */
    nb[39] = MC_ADV_TYPE_REPEATER;
    wr_le32(t_node_a + NODE_OFF_NEIGHBOR_COUNT, 1u);
    t_node_a[NODE_OFF_BOARD_ID] = BOARD_T114;
    t_node_a[NODE_OFF_FLAGS] = 0;
    t_node_a[NODE_OFF_FLAGS + 1] = 0;
    wr_le32(t_node_a + NODE_OFF_UPTIME_MS, 30000u);

    CHECK_EQ(mc_companion_ota_check_trigger(t_node_a, 0, g_comp_tx_pkt), 1u, "t8_query_sent");
    CHECK_EQ(g_ui_ota_chk, OTA_CHK_CHECKING, "t8_query_checking");
    CHECK_MEM(g_ui_ota_src, "Rptr1", 6, "t8_src_contact_name");
    CHECK((rd_le16(t_node_a + NODE_OFF_FLAGS) & NODE_FLAG_TX_PENDING) != 0, "t8_tx_pending");
    CHECK_EQ(g_comp_tx_pkt[PKT_OFF_HEADER], (MC_PT_ANON_REQ << 2) | MC_ROUTE_DIRECT, "t8_pkt_hdr");
    CHECK_EQ(g_comp_tx_pkt[PKT_OFF_PATH_LEN], 0u, "t8_pkt_plen");
    CHECK_EQ(g_comp_tx_pkt[PKT_OFF_PAYLOAD], t_node_r[NODE_OFF_PUB_KEY], "t8_dest_hash");
    CHECK_MEM(g_comp_tx_pkt + PKT_OFF_PAYLOAD + 1, t_node_a + NODE_OFF_PUB_KEY, 32, "t8_eph_pub");

    /* Repeater decrypts FW_QUERY and verifies wire format */
    CHECK_EQ(mc_ed25519_key_exchange(t_node_r + NODE_OFF_PRV_KEY, t_node_a + NODE_OFF_PUB_KEY, shared), 1u, "t8_ecdh");
    u32 pay_len = rd_le16(g_comp_tx_pkt + PKT_OFF_PAYLOAD_LEN);
    i32 dec_len = mc_mac_then_decrypt(shared, plain, g_comp_tx_pkt + PKT_OFF_PAYLOAD + 33, pay_len - 33);
    CHECK(dec_len >= 37, "t8_dec_len");
    u32 tag = rd_le32(plain);
    CHECK(tag != 0u, "t8_tag_nz");
    CHECK_EQ(plain[4], ANON_REQ_TYPE_FW_QUERY, "t8_opcode_1c");
    CHECK_EQ(plain[5], 0u, "t8_reply_plen0");
    CHECK_EQ(plain[6], MCEP_BOARD_HELTEC_T114, "t8_mcrs_board");
    CHECK_EQ(plain[7], MCEP_ROLE_COMPANION, "t8_mcrs_role");
    CHECK_EQ(plain[24], 0x80u, "t8_fresh_stable");
    CHECK_MEM(plain + 25, g_comp_ota_owners, 8, "t8_owner8");
    CHECK_EQ(rd_le32(plain + 33), 163840u, "t8_max_file");

    /* 4. Repeater replies READY (status=0) with version "0.9.0-ota28" -> OTA_CHK_AVAILABLE (9) */
    memset(reply_plain, 0, sizeof(reply_plain));
    wr_le32(reply_plain + 0, tag);
    reply_plain[4] = 0; /* status::READY */
    wr_le32(reply_plain + 5, 28672u);
    wr_le32(reply_plain + 9, 7u);
    wr_le32(reply_plain + 13, 30u);
    reply_plain[17] = 11;
    memcpy(reply_plain + 18, "0.9.0-ota28", 11);

    memset(t_pkt2, 0, sizeof(t_pkt2));
    t_pkt2[PKT_OFF_HEADER] = (MC_PT_RESPONSE << 2) | MC_ROUTE_DIRECT;
    t_pkt2[PKT_OFF_PAYLOAD + 0] = t_node_a[NODE_OFF_PUB_KEY];
    t_pkt2[PKT_OFF_PAYLOAD + 1] = t_node_r[NODE_OFF_PUB_KEY];
    u32 enc_n = mc_encrypt_then_mac(shared, t_pkt2 + PKT_OFF_PAYLOAD + 2, reply_plain, 29);
    wr_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN, (u16)(enc_n + 2));

    g_comp_screen_dirty = 0;
    g_comp_ts_dirty = 0;
    CHECK_EQ(mc_companion_rx_packet(t_node_a, t_pkt2, t_push, t_pkt3), 0u, "t8_rx_consumed");
    CHECK_EQ(g_ui_ota_chk, OTA_CHK_AVAILABLE, "t8_chk_avail");
    CHECK_MEM(g_ui_ota_ver, "0.9.0-ota28", 12, "t8_ver_str");
    CHECK(g_comp_ts_dirty == 1u && g_comp_screen_dirty == 0u, "t8_rx_redraw_only");

    /* 5. Second check -> NONE (status=2) -> OTA_CHK_UP_TO_DATE (4), and 8s timeout -> OTA_CHK_NO_REPLY (5) */
    wr_le32(t_node_a + NODE_OFF_UPTIME_MS, 40000u);
    CHECK_EQ(mc_companion_ota_check_trigger(t_node_a, 0, g_comp_tx_pkt), 1u, "t8_q2_sent");
    pay_len = rd_le16(g_comp_tx_pkt + PKT_OFF_PAYLOAD_LEN);
    mc_mac_then_decrypt(shared, plain, g_comp_tx_pkt + PKT_OFF_PAYLOAD + 33, pay_len - 33);
    wr_le32(reply_plain + 0, rd_le32(plain));
    reply_plain[4] = 2; /* status::NONE */
    enc_n = mc_encrypt_then_mac(shared, t_pkt2 + PKT_OFF_PAYLOAD + 2, reply_plain, 5);
    wr_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN, (u16)(enc_n + 2));
    CHECK_EQ(mc_companion_rx_packet(t_node_a, t_pkt2, t_push, t_pkt3), 0u, "t8_rx2_consumed");
    CHECK_EQ(g_ui_ota_chk, OTA_CHK_UP_TO_DATE, "t8_chk_uptodate");

    wr_le32(t_node_a + NODE_OFF_UPTIME_MS, 50000u);
    CHECK_EQ(mc_companion_ota_check_trigger(t_node_a, 0, g_comp_tx_pkt), 1u, "t8_q3_sent");
    wr_le32(t_node_a + NODE_OFF_UPTIME_MS, 58000u);
    CHECK_EQ(mc_companion_ota_check_poll(t_node_a), 1u, "t8_timeout_poll");
    CHECK_EQ(g_ui_ota_chk, OTA_CHK_NO_REPLY, "t8_chk_noreply");

    /* 6. Advert feedback timer (2500 ms auto-clear) */
    wr_le32(t_node_a + NODE_OFF_UPTIME_MS, 60000u);
    g_comp_screen_dirty = 0;
    g_comp_ts_dirty = 0;
    mc_companion_note_advert(t_node_a);
    CHECK_EQ(g_ui_adv_feedback, 1u, "t8_adv_fb_on");
    CHECK(g_comp_ts_dirty == 1u && g_comp_screen_dirty == 0u, "t8_adv_redraw_only");
    wr_le32(t_node_a + NODE_OFF_UPTIME_MS, 62400u);
    CHECK_EQ(mc_companion_ota_check_poll(t_node_a), 0u, "t8_adv_fb_2400");
    CHECK_EQ(g_ui_adv_feedback, 1u, "t8_adv_fb_still_on");
    wr_le32(t_node_a + NODE_OFF_UPTIME_MS, 62500u);
    CHECK_EQ(mc_companion_ota_check_poll(t_node_a), 1u, "t8_adv_fb_2500");
    CHECK_EQ(g_ui_adv_feedback, 0u, "t8_adv_fb_cleared");

    t_pass("companion_ota_check_fw_query_and_adv_feedback");
}

/* ============================================================================
 * TEST 9: MeshCore v1.19 Packet 1 Bugfixes (#3950, #3688, #3639)
 * ============================================================================ */
static void test_9_v119_packet1_bugfixes(void) {
    /* 1. #3950: ACL full of admins must NOT overwrite slot 0; evict oldest non-admin only */
    memset(g_rptr_admin_acl, 0, 16 * 40);
    g_rptr_admin_cnt = 0;
    u8 k[32];
    for (u32 i = 0; i < 16; i++) {
        memset(k, (int)(0x10 + i), 32);
        CHECK_EQ(mc_repeater_acl_upsert(k, 3, 100u + i), 1u, "t9_acl_fill_admin");
    }
    CHECK_EQ(g_rptr_admin_cnt, 16u, "t9_acl_cnt16");
    memset(k, 0xEE, 32);
    CHECK_EQ(mc_repeater_acl_upsert(k, 3, 200u), 0u, "t9_acl_reject_all_admins");
    CHECK_EQ(g_rptr_admin_acl[0], 0x10u, "t9_acl_slot0_preserved");

    /* Downgrade slot 5 (ts=50) and slot 9 (ts=20) to non-admin -> slot 9 (oldest) evicted */
    g_rptr_admin_acl[5 * 40 + 32] = 1;
    wr_le32(g_rptr_admin_acl + 5 * 40 + 36, 50u);
    g_rptr_admin_acl[9 * 40 + 32] = 1;
    wr_le32(g_rptr_admin_acl + 9 * 40 + 36, 20u);
    CHECK_EQ(mc_repeater_acl_upsert(k, 3, 300u), 1u, "t9_acl_evict_non_admin");
    CHECK_EQ(g_rptr_admin_acl[9 * 40], 0xEEu, "t9_acl_slot9_evicted");
    CHECK_EQ(g_rptr_admin_acl[5 * 40], 0x15u, "t9_acl_slot5_kept");
    CHECK_EQ(g_rptr_admin_acl[0], 0x10u, "t9_acl_slot0_still_kept");

    /* 2. RepeaterStats 60-byte layout + u16 saturation of dup_count in REQ_TYPE_GET_STATUS */
    init_node(t_node_a, SEED_A, "Alice", MC_ADV_TYPE_CHAT);
    init_node(t_node_r, SEED_R, "Rptr", MC_ADV_TYPE_REPEATER);
    mc_stats_reset(t_node_r);
    memset(g_rptr_admin_acl, 0, 16 * 40);
    g_rptr_admin_cnt = 0;
    CHECK_EQ(mc_repeater_acl_upsert(t_node_a + NODE_OFF_PUB_KEY, 3, 0u), 1u, "t9_rptr_add_a");
    mc_stats_set_noise_floor(-118);
    mc_stats_note_rx_radio(-91, -25, 2500u); /* RSSI=-91 dBm, SNR=-6.25 dB (-25 x4), RX air=2.5s */
    mc_stats_note_rx_err(t_node_r);
    mc_stats_note_rx_err(t_node_r);
    mc_stats_note_err_event();
    /* Record 1 direct TX (1.2s) and 2 flood TX (0.9s each -> total 3.0s) */
    memset(t_pkt3, 0, sizeof(t_pkt3));
    t_pkt3[PKT_OFF_HEADER] = (MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT;
    mc_stats_note_tx_packet(t_pkt3, 1200u);
    t_pkt3[PKT_OFF_HEADER] = (MC_PT_ADVERT << 2) | MC_ROUTE_FLOOD;
    mc_stats_note_tx_packet(t_pkt3, 900u);
    mc_stats_note_tx_packet(t_pkt3, 900u);
    wr_le32(t_node_r + NODE_OFF_TX_COUNT, 3u);
    wr_le32(t_node_r + NODE_OFF_RX_COUNT, 17u);
    wr_le32(t_node_r + NODE_OFF_DUP_COUNT, 0x00012345u);
    u8 shared[32], req_plain[8], dec[80];
    CHECK_EQ(mc_ed25519_key_exchange(t_node_a + NODE_OFF_PRV_KEY, t_node_r + NODE_OFF_PUB_KEY, shared), 1u, "t9_ecdh");
    wr_le32(req_plain + 0, 1735690000u);
    req_plain[4] = REQ_TYPE_GET_STATUS;
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_REQ << 2) | MC_ROUTE_DIRECT;
    t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_r[NODE_OFF_PUB_KEY];
    t_pkt1[PKT_OFF_PAYLOAD + 1] = t_node_a[NODE_OFF_PUB_KEY];
    u32 enc_n = mc_encrypt_then_mac(shared, t_pkt1 + PKT_OFF_PAYLOAD + 2, req_plain, 5);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(enc_n + 2));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t9_status_handled");
    CHECK_EQ(t_pkt2[PKT_OFF_HEADER], (u8)((MC_PT_RESPONSE << 2) | MC_ROUTE_FLOOD), "t9_status_flood_fallback_hdr");
    CHECK_EQ(t_pkt2[PKT_OFF_PATH_LEN], 0u, "t9_status_flood_plen");
    u32 rpay = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    CHECK(rpay > 2, "t9_status_reply_nz");
    i32 dlen = mc_mac_then_decrypt(shared, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2, rpay - 2);
    CHECK(dlen >= 60, "t9_status_len60");
    CHECK_EQ((i16)rd_le16(dec + 8),  -118,   "t9_status_noise_floor");
    CHECK_EQ((i16)rd_le16(dec + 10), -91,    "t9_status_last_rssi");
    CHECK_EQ(rd_le32(dec + 12),      17u,    "t9_status_rx_count");
    CHECK_EQ(rd_le32(dec + 16),      3u,     "t9_status_tx_count");
    CHECK_EQ(rd_le32(dec + 20),      3u,     "t9_status_tx_air_secs");
    CHECK_EQ(rd_le32(dec + 28),      2u,     "t9_status_sent_flood");
    CHECK_EQ(rd_le32(dec + 32),      1u,     "t9_status_sent_direct");
    CHECK_EQ(rd_le16(dec + 44),      1u,     "t9_status_err_events");
    CHECK_EQ((i16)rd_le16(dec + 46), -25,    "t9_status_last_snr_x4");
    CHECK_EQ(rd_le16(dec + 48),      0u,     "t9_status_direct_dups");
    CHECK_EQ(rd_le16(dec + 50),      0xFFFFu,"t9_status_flood_dups_saturated");
    CHECK_EQ(rd_le32(dec + 52),      2u,     "t9_status_rx_air_secs");
    CHECK_EQ(rd_le32(dec + 56),      2u,     "t9_status_recv_errors");

    /* 2b. Live UI airtime permille: sub-second accuracy, stale-ts guard, 32-bit wrap & clear-stats reset */
    /* init_node() set uptime_ms=5000 before mc_stats_reset(), so +100000ms lands at 105000ms. */
    wr_le32(t_node_r + NODE_OFF_UPTIME_MS, 105000u);
    mc_stats_update_air_ui(t_node_r); /* tx=3000ms, rx=2500ms over 100000ms -> 30 & 25 permille */
    CHECK_EQ(g_ui_air_tx_permille, 30u, "t9_air_ui_tx_30");
    CHECK_EQ(g_ui_air_rx_permille, 25u, "t9_air_ui_rx_25");
    /* Out-of-order stale timestamp (backwards by 5 ms) must not underflow elapsed ms */
    wr_le32(t_node_r + NODE_OFF_UPTIME_MS, 104995u);
    mc_stats_update_air_ui(t_node_r);
    CHECK_EQ(g_ui_air_tx_permille, 30u, "t9_air_ui_stale_tx");
    CHECK_EQ(g_ui_air_rx_permille, 25u, "t9_air_ui_stale_rx");
    /* Reset re-anchors elapsed ms to current uptime_ms */
    wr_le32(t_node_r + NODE_OFF_UPTIME_MS, 500000u);
    mc_stats_reset(t_node_r);
    CHECK_EQ(g_ui_air_tx_permille, 0u, "t9_air_ui_reset_tx");
    CHECK_EQ(g_ui_air_rx_permille, 0u, "t9_air_ui_reset_rx");
    mc_stats_note_tx_packet(t_pkt3, 210000u);
    mc_stats_note_rx_radio(-104, 23, 875000u);
    wr_le32(t_node_r + NODE_OFF_UPTIME_MS, 500000u + 7122000u);
    mc_stats_update_air_ui(t_node_r); /* 210/7122 = 29.5 -> 29; 875/7122 = 122.9 -> 123 */
    CHECK_EQ(g_ui_air_tx_permille, 29u,  "t9_air_ui_tx_29");
    CHECK_EQ(g_ui_air_rx_permille, 123u, "t9_air_ui_rx_123");
    /* 32-bit uptime_ms wraparound (49.7d) advances elapsed smoothly */
    wr_le32(t_node_r + NODE_OFF_UPTIME_MS, 0xFFFFFC18u);
    mc_stats_reset(t_node_r);
    mc_stats_note_tx_packet(t_pkt3, 500u);
    mc_stats_note_rx_radio(-100, 12, 1500u);
    wr_le32(t_node_r + NODE_OFF_UPTIME_MS, 0x00002328u); /* delta = 10000 ms across 2^32 wrap */
    mc_stats_update_air_ui(t_node_r);
    CHECK_EQ(g_ui_air_tx_permille, 50u,  "t9_air_ui_wrap_tx");
    CHECK_EQ(g_ui_air_rx_permille, 150u, "t9_air_ui_wrap_rx");
    wr_le32(t_node_r + NODE_OFF_UPTIME_MS, 0u);

    /* Also verify flood vs direct RX and dup counting through mc_mesh_route_rx */
    mc_stats_reset(t_node_r);
    memset(t_node_r + NODE_OFF_SEEN, 0, SEEN_STRUCT_SIZE);
    memset(t_pkt3, 0, sizeof(t_pkt3));
    t_pkt3[PKT_OFF_HEADER] = (MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT;
    t_pkt3[PKT_OFF_PAYLOAD + 0] = 0xAA;
    t_pkt3[PKT_OFF_PAYLOAD + 1] = 0xBB;
    wr_le16(t_pkt3 + PKT_OFF_PAYLOAD_LEN, 4u);
    mc_mesh_route_rx(t_node_r, t_pkt3);
    mc_mesh_route_rx(t_node_r, t_pkt3); /* direct dup */
    t_pkt3[PKT_OFF_HEADER] = (MC_PT_TXT_MSG << 2) | MC_ROUTE_FLOOD;
    t_pkt3[PKT_OFF_PAYLOAD + 0] = 0xCC;
    mc_mesh_route_rx(t_node_r, t_pkt3);
    mc_mesh_route_rx(t_node_r, t_pkt3); /* flood dup */
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t9_status_handled2");
    rpay = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    dlen = mc_mac_then_decrypt(shared, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2, rpay - 2);
    CHECK(dlen >= 60, "t9_status_len60_2");
    CHECK_EQ(rd_le32(dec + 36), 2u, "t9_status_recv_flood");
    CHECK_EQ(rd_le32(dec + 40), 2u, "t9_status_recv_direct");
    CHECK_EQ(rd_le16(dec + 48), 1u, "t9_status_direct_dups_1");
    CHECK_EQ(rd_le16(dec + 50), 1u, "t9_status_flood_dups_1");
    mc_stats_reset(t_node_r);

    /* 3. #3639: Empty/all-zero pub_key slot must NOT decrypt forged TXT_MSG under zero shared secret */
    memset(g_comp_contacts, 0, COMP_CONT_STRIDE * 2);
    g_comp_contact_cnt = 1; /* slot 0 has all-zero pub_key */
    u8 zero_sec[32];
    memset(zero_sec, 0, 32);
    u8 forged_plain[16];
    memset(forged_plain, 0, sizeof(forged_plain));
    wr_le32(forged_plain + 0, 1735690100u);
    forged_plain[4] = (MC_TXT_TYPE_PLAIN << 2);
    memcpy(forged_plain + 5, "forged", 6);
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_TXT_MSG << 2) | MC_ROUTE_FLOOD;
    t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_a[NODE_OFF_PUB_KEY]; /* dest_hash = self */
    t_pkt1[PKT_OFF_PAYLOAD + 1] = 0x00;                       /* src_hash = 0x00 */
    enc_n = mc_encrypt_then_mac(zero_sec, t_pkt1 + PKT_OFF_PAYLOAD + 2, forged_plain, 12);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(enc_n + 2));
    CHECK_EQ(mc_companion_rx_packet(t_node_a, t_pkt1, t_push, t_pkt3), 0u, "t9_zero_key_rejected");

    t_pass("v119_packet1_bugfixes_acl_dup_zerokey");
}

/* ============================================================================
 * TEST 10: MeshCore v1.19 Packet 2 (#4014 ro.password + saved ACL, #3682 Scope 0)
 * ============================================================================ */
static void test_10_v119_packet2_ro_pass_and_scope0(void) {
    init_node(t_node_a, SEED_A, "Alice", MC_ADV_TYPE_CHAT);
    init_node(t_node_b, SEED_B, "Bob", MC_ADV_TYPE_CHAT);
    init_node(t_node_r, SEED_R, "Rptr", MC_ADV_TYPE_REPEATER);
    wr_le16(t_node_r + NODE_OFF_FLAGS, 1); /* repeat_enabled */
    strcpy((char *)(t_node_r + NODE_OFF_ADMIN_PASS), "secret");
    t_node_r[NODE_OFF_GUEST_PASS] = 0;
    g_rptr_ro_pass[0] = 0;
    memset(g_rptr_admin_acl, 0, 16 * 40);
    g_rptr_admin_cnt = 0;

    /* 1. CLI ro.password & password conflict checks (#4014) */
    u32 n;
    n = mc_repeater_cli(t_node_r, (const u8 *)"get ro.password", 15, t_out, 160);
    t_out[n] = 0;
    CHECK_MEM(t_out, "> ", 2, "t10_ro_blank");
    CHECK_EQ(n, 2u, "t10_ro_blank_len");

    n = mc_repeater_cli(t_node_r, (const u8 *)"set ro.password secret", 22, t_out, 160);
    t_out[n] = 0;
    CHECK_MEM(t_out, "Error", 5, "t10_ro_dup_admin");

    n = mc_repeater_cli(t_node_r, (const u8 *)"set ro.password readonly1", 25, t_out, 160);
    t_out[n] = 0;
    CHECK_MEM(t_out, "OK", 2, "t10_ro_set_ok");

    n = mc_repeater_cli(t_node_r, (const u8 *)"get ro.password", 15, t_out, 160);
    t_out[n] = 0;
    CHECK_MEM(t_out, "> readonly1", 11, "t10_ro_get");

    n = mc_repeater_cli(t_node_r, (const u8 *)"set guest.password readonly1", 28, t_out, 160);
    CHECK_MEM(t_out, "Error", 5, "t10_guest_dup_ro");

    n = mc_repeater_cli(t_node_r, (const u8 *)"set guest.password guest1", 25, t_out, 160);
    CHECK_MEM(t_out, "OK", 2, "t10_guest_set_ok");

    n = mc_repeater_cli(t_node_r, (const u8 *)"password readonly1", 18, t_out, 160);
    CHECK_MEM(t_out, "Error", 5, "t10_admin_dup_ro");

    /* 2. ANON_REQ login with ro.password -> is_admin=0, perm=PERM_ACL_RO(2), shared_login=1 */
    u8 shared_b[32], plain[32], dec[64];
    CHECK_EQ(mc_ed25519_key_exchange(t_node_b + NODE_OFF_PRV_KEY, t_node_r + NODE_OFF_PUB_KEY, shared_b), 1u, "t10_ecdh_b");
    wr_le32(plain + 0, 1735690200u);
    memcpy(plain + 4, "readonly1", 10); /* incl NUL */
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_ANON_REQ << 2) | MC_ROUTE_DIRECT;
    t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_r[NODE_OFF_PUB_KEY];
    memcpy(t_pkt1 + PKT_OFF_PAYLOAD + 1, t_node_b + NODE_OFF_PUB_KEY, 32);
    u32 enc_n = mc_encrypt_then_mac(shared_b, t_pkt1 + PKT_OFF_PAYLOAD + 33, plain, 14);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(33 + enc_n));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t10_ro_login_ok");
    u32 rpay = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    i32 dlen = mc_mac_then_decrypt(shared_b, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2, rpay - 2);
    CHECK(dlen >= 13, "t10_ro_resp_len");
    CHECK_EQ(dec[6], 0u, "t10_ro_not_admin");
    CHECK_EQ(dec[7], PERM_ACL_RO, "t10_ro_perm2");
    CHECK_EQ(g_rptr_admin_acl[33], 1u, "t10_ro_shared_flag");

    /* RO user CANNOT execute admin CLI over TXT_MSG */
    memset(plain, 0, sizeof(plain));
    wr_le32(plain + 0, 1735690210u);
    plain[4] = (MC_TXT_TYPE_CLI_COMMAND << 2);
    memcpy(plain + 5, "ver", 4);
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT;
    t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_r[NODE_OFF_PUB_KEY];
    t_pkt1[PKT_OFF_PAYLOAD + 1] = t_node_b[NODE_OFF_PUB_KEY];
    enc_n = mc_encrypt_then_mac(shared_b, t_pkt1 + PKT_OFF_PAYLOAD + 2, plain, 9);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2 + enc_n));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 0u, "t10_ro_cli_denied");

    /* 2b. Upstream blank guest login parity:
     *   - non-empty guest.password rejects blank password
     *   - cleared guest.password ("") accepts blank password as PERM_ACL_GUEST (is_admin=0)
     *   - saved PERM_ACL_ADMIN re-logging in with blank password keeps PERM_ACL_ADMIN (is_admin=1) */
    memset(g_rptr_admin_acl, 0, 16 * 40);
    g_rptr_admin_cnt = 0;
    /* guest.password is currently "guest1" -> blank login must be rejected */
    memset(plain, 0, sizeof(plain));
    wr_le32(plain + 0, 1735690300u);
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_ANON_REQ << 2) | MC_ROUTE_DIRECT;
    t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_r[NODE_OFF_PUB_KEY];
    memcpy(t_pkt1 + PKT_OFF_PAYLOAD + 1, t_node_b + NODE_OFF_PUB_KEY, 32);
    enc_n = mc_encrypt_then_mac(shared_b, t_pkt1 + PKT_OFF_PAYLOAD + 33, plain, 5);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(33 + enc_n));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 0u, "t10_blank_rejected_when_guest_set");

    /* Clear guest.password -> blank login accepted as PERM_ACL_GUEST (shared_login=1, is_admin=0) */
    n = mc_repeater_cli(t_node_r, (const u8 *)"set guest.password", 18, t_out, 160);
    CHECK_MEM(t_out, "OK", 2, "t10_guest_clear_ok");
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t10_blank_guest_ok");
    rpay = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    dlen = mc_mac_then_decrypt(shared_b, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2, rpay - 2);
    CHECK(dlen >= 13, "t10_blank_guest_resp_len");
    CHECK_EQ(dec[6], 0u, "t10_blank_guest_not_admin");
    CHECK_EQ(dec[7], PERM_ACL_GUEST, "t10_blank_guest_perm");
    CHECK_EQ(g_rptr_admin_acl[33], 1u, "t10_blank_guest_shared");

    /* Blank guest CANNOT execute admin CLI over TXT_MSG */
    memset(plain, 0, sizeof(plain));
    wr_le32(plain + 0, 1735690310u);
    plain[4] = (MC_TXT_TYPE_CLI_COMMAND << 2);
    memcpy(plain + 5, "ver", 4);
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT;
    t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_r[NODE_OFF_PUB_KEY];
    t_pkt1[PKT_OFF_PAYLOAD + 1] = t_node_b[NODE_OFF_PUB_KEY];
    enc_n = mc_encrypt_then_mac(shared_b, t_pkt1 + PKT_OFF_PAYLOAD + 2, plain, 9);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2 + enc_n));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 0u, "t10_blank_guest_cli_denied");

    /* Saved PERM_ACL_ADMIN re-logging in with blank password keeps PERM_ACL_ADMIN & is_admin=1 */
    memset(g_rptr_admin_acl, 0, 16 * 40);
    g_rptr_admin_cnt = 0;
    CHECK_EQ(mc_repeater_acl_upsert_ex(t_node_b + NODE_OFF_PUB_KEY, PERM_ACL_ADMIN, 1735690300u, 0u), 1u, "t10_seed_saved_admin");
    memset(plain, 0, sizeof(plain));
    wr_le32(plain + 0, 1735690350u);
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_ANON_REQ << 2) | MC_ROUTE_DIRECT;
    t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_r[NODE_OFF_PUB_KEY];
    memcpy(t_pkt1 + PKT_OFF_PAYLOAD + 1, t_node_b + NODE_OFF_PUB_KEY, 32);
    enc_n = mc_encrypt_then_mac(shared_b, t_pkt1 + PKT_OFF_PAYLOAD + 33, plain, 5);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(33 + enc_n));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t10_saved_admin_blank_relogin_ok");
    rpay = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    dlen = mc_mac_then_decrypt(shared_b, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2, rpay - 2);
    CHECK(dlen >= 13, "t10_saved_admin_blank_resp_len");
    CHECK_EQ(dec[6], 1u, "t10_saved_admin_blank_is_admin");
    CHECK_EQ(dec[7], PERM_ACL_ADMIN, "t10_saved_admin_blank_perm");

    /* 3. Saved ACL protection: shared login cannot evict saved entries; cannot downgrade admin */
    memset(g_rptr_admin_acl, 0, 16 * 40);
    g_rptr_admin_cnt = 0;
    u8 k[32];
    for (u32 i = 0; i < 16; i++) {
        memset(k, (int)(0x30 + i), 32);
        CHECK_EQ(mc_repeater_acl_upsert_ex(k, (i == 0) ? PERM_ACL_ADMIN : PERM_ACL_RO, 100u + i, 0u), 1u, "t10_fill_saved");
    }
    memset(k, 0xCC, 32);
    CHECK_EQ(mc_repeater_acl_upsert_ex(k, PERM_ACL_GUEST, 500u, 1u), 0u, "t10_shared_cannot_evict_saved");
    /* Existing admin logging in with shared password keeps PERM_ACL_ADMIN */
    memset(k, 0x30, 32);
    CHECK_EQ(mc_repeater_acl_upsert_ex(k, PERM_ACL_RO, 600u, 1u), 1u, "t10_admin_shared_ok");
    CHECK_EQ(g_rptr_admin_acl[32], PERM_ACL_ADMIN, "t10_admin_not_downgraded");

    /* 4. #3682 Scope 0 rule: flood.max.unscoped applies to FLOOD and scope-0 TRANSPORT_FLOOD, NOT scoped */
    n = mc_repeater_cli(t_node_r, (const u8 *)"set flood.max.unscoped 2", 24, t_out, 160);
    CHECK_MEM(t_out, "OK", 2, "t10_fmu_set");
    n = mc_repeater_cli(t_node_r, (const u8 *)"get flood.max.unscoped", 22, t_out, 160);
    CHECK_MEM(t_out, "> 2", 3, "t10_fmu_get");

    /* Unscoped FLOOD with 2 hops -> blocked from forwarding */
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_GRP_TXT << 2) | MC_ROUTE_FLOOD;
    t_pkt1[PKT_OFF_PATH_LEN] = 2;
    t_pkt1[PKT_OFF_PATH + 0] = 0xAA; t_pkt1[PKT_OFF_PATH + 1] = 0xBB;
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, 4);
    t_pkt1[PKT_OFF_PAYLOAD] = 1;
    CHECK(mc_mesh_route_rx(t_node_r, t_pkt1) != ROUTE_FORWARD_FLOOD, "t10_unscoped_flood_blocked");

    /* Scope-0 TRANSPORT_FLOOD (tc0 == 0) with 2 hops -> treated as unscoped, blocked! */
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_GRP_TXT << 2) | MC_ROUTE_TRANSPORT_FLOOD;
    wr_le16(t_pkt1 + PKT_OFF_TC0, 0);
    t_pkt1[PKT_OFF_PATH_LEN] = 2;
    t_pkt1[PKT_OFF_PATH + 0] = 0xAA; t_pkt1[PKT_OFF_PATH + 1] = 0xBB;
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, 4);
    t_pkt1[PKT_OFF_PAYLOAD] = 2;
    CHECK(mc_mesh_route_rx(t_node_r, t_pkt1) != ROUTE_FORWARD_FLOOD, "t10_scope0_tflood_blocked");

    /* Scoped TRANSPORT_FLOOD (tc0 != 0) with 2 hops -> allowed up to max_hops (8)! */
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_GRP_TXT << 2) | MC_ROUTE_TRANSPORT_FLOOD;
    wr_le16(t_pkt1 + PKT_OFF_TC0, 0x1234);
    t_pkt1[PKT_OFF_PATH_LEN] = 2;
    t_pkt1[PKT_OFF_PATH + 0] = 0xAA; t_pkt1[PKT_OFF_PATH + 1] = 0xBB;
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, 4);
    t_pkt1[PKT_OFF_PAYLOAD] = 3;
    CHECK_EQ(mc_mesh_route_rx(t_node_r, t_pkt1), ROUTE_FORWARD_FLOOD, "t10_scoped_tflood_fwd");

    /* Clean up g_rptr_ro_pass */
    n = mc_repeater_cli(t_node_r, (const u8 *)"set ro.password", 15, t_out, 160);
    CHECK_MEM(t_out, "OK", 2, "t10_ro_clear");
    CHECK_EQ(g_rptr_ro_pass[0], 0u, "t10_ro_cleared");

    t_pass("v119_packet2_ro_password_acl_and_scope0");
}

/* ============================================================================
 * TEST 11: MeshCore v1.19 Packet 3 (advert.loc, adc.multiplier, ble.name, tz.offset)
 * ============================================================================ */
static void test_11_v119_packet3_cli_and_tz(void) {
    init_node(t_node_a, SEED_A, "Alice", MC_ADV_TYPE_CHAT);
    init_node(t_node_r, SEED_R, "Rptr", MC_ADV_TYPE_REPEATER);
    g_comp_ble_name[0] = 0;
    g_comp_tz_sec = 0;

    /* 1. #3815 advert.loc via Repeater CLI */
    u32 n = mc_repeater_cli(t_node_r, (const u8 *)"get advert.loc", 14, t_out, 160);
    CHECK_EQ(n, 6u, "t11_aloc_def_len");
    CHECK_MEM(t_out, "> none", 6, "t11_aloc_def");

    n = mc_repeater_cli(t_node_r, (const u8 *)"set advert.loc share", 20, t_out, 160);
    CHECK_MEM(t_out, "OK", 2, "t11_aloc_share_ok");
    n = mc_repeater_cli(t_node_r, (const u8 *)"get advert.loc", 14, t_out, 160);
    CHECK_MEM(t_out, "> share", 7, "t11_aloc_get_share");

    n = mc_repeater_cli(t_node_r, (const u8 *)"set advert.loc prefs", 20, t_out, 160);
    CHECK_MEM(t_out, "OK", 2, "t11_aloc_prefs_ok");
    n = mc_repeater_cli(t_node_r, (const u8 *)"get advert.loc", 14, t_out, 160);
    CHECK_MEM(t_out, "> prefs", 7, "t11_aloc_get_prefs");

    n = mc_repeater_cli(t_node_r, (const u8 *)"set advert.loc bogus", 20, t_out, 160);
    CHECK_MEM(t_out, "Error", 5, "t11_aloc_bad");

    /* 2. #3785 adc.multiplier via Companion CLI (CMD_RUN_CLI_COMMAND = 66) */
    u8 cmd[64];
    cmd[0] = CMD_RUN_CLI_COMMAND;
    memcpy(cmd + 1, "set adc.multiplier 1.725", 24);
    n = send_cmd(t_node_a, cmd, 25);
    CHECK(n >= 4 && t_out[3] == RESP_CODE_CLI_REPLY, "t11_adc_cli_hdr");
    CHECK_MEM(t_out + 4, "OK - multiplier set to 1.725", 28, "t11_adc_set_1725");
    CHECK_EQ(rd_le16(t_node_a + NODE_OFF_ADC_MULT_X1000), 1725u, "t11_adc_val_1725");

    memcpy(cmd + 1, "get adc.multiplier", 18);
    n = send_cmd(t_node_a, cmd, 19);
    CHECK_MEM(t_out + 4, "> 1.725", 7, "t11_adc_get_1725");

    memcpy(cmd + 1, "set adc.multiplier 12.5", 23);
    n = send_cmd(t_node_a, cmd, 24);
    CHECK_MEM(t_out + 4, "Error", 5, "t11_adc_oob");

    memcpy(cmd + 1, "set adc.multiplier 0", 20);
    n = send_cmd(t_node_a, cmd, 21);
    CHECK_MEM(t_out + 4, "OK - using default", 18, "t11_adc_zero_def");
    CHECK_EQ(rd_le16(t_node_a + NODE_OFF_ADC_MULT_X1000), 0u, "t11_adc_val_0");

    /* 3. #3754 ble.name via Companion CLI */
    memcpy(cmd + 1, "get ble.name", 12);
    n = send_cmd(t_node_a, cmd, 13);
    CHECK_MEM(t_out + 4, "> MeshCore-Alice", 16, "t11_ble_def");

    memcpy(cmd + 1, "set ble.name MyRadio-01", 23);
    n = send_cmd(t_node_a, cmd, 24);
    CHECK_MEM(t_out + 4, "> BLE name is now MyRadio-01", 28, "t11_ble_set");
    CHECK_MEM(g_comp_ble_name, "MyRadio-01", 11, "t11_ble_global");

    memcpy(cmd + 1, "get ble.name", 12);
    n = send_cmd(t_node_a, cmd, 13);
    CHECK_MEM(t_out + 4, "> MyRadio-01", 12, "t11_ble_get_custom");

    memcpy(cmd + 1, "set ble.name", 12);
    n = send_cmd(t_node_a, cmd, 13);
    CHECK_MEM(t_out + 4, "> BLE name reset to MeshCore-Alice", 34, "t11_ble_reset");
    CHECK_EQ(g_comp_ble_name[0], 0u, "t11_ble_cleared");

    /* 4. #3610 + #3617 fractional tz.offset (.5, .25, .75, negative, range check) */
    g_comp_gps_dirty = 0;
    memcpy(cmd + 1, "set tz.offset 5.75", 18);
    n = send_cmd(t_node_a, cmd, 19);
    CHECK_MEM(t_out + 4, "OK", 2, "t11_tz_575_ok");
    CHECK_EQ((u32)g_comp_tz_sec, 20700u, "t11_tz_575_sec"); /* 5.75 * 3600 = 20700 */
    CHECK_EQ((u32)g_comp_gps_dirty, 1u, "t11_tz_575_dirty");
    memcpy(cmd + 1, "get tz.offset", 13);
    n = send_cmd(t_node_a, cmd, 14);
    CHECK_MEM(t_out + 4, "> 5.75", 6, "t11_tz_get_575");

    g_comp_gps_dirty = 0;
    memcpy(cmd + 1, "set tz.offset -3.5", 18);
    n = send_cmd(t_node_a, cmd, 19);
    CHECK_MEM(t_out + 4, "OK", 2, "t11_tz_m35_ok");
    CHECK_EQ(g_comp_tz_sec, -12600, "t11_tz_m35_sec");
    CHECK_EQ((u32)g_comp_gps_dirty, 1u, "t11_tz_m35_dirty");
    memcpy(cmd + 1, "get tz.offset", 13);
    n = send_cmd(t_node_a, cmd, 14);
    CHECK_MEM(t_out + 4, "> -3.5", 6, "t11_tz_get_m35");

    g_comp_gps_dirty = 0;
    memcpy(cmd + 1, "set tz.offset 15", 16);
    n = send_cmd(t_node_a, cmd, 17);
    CHECK_MEM(t_out + 4, "Error", 5, "t11_tz_oob");
    CHECK_EQ((u32)g_comp_gps_dirty, 0u, "t11_tz_oob_clean");

    g_comp_tz_sec = 0;
    t_pass("v119_packet3_advert_loc_adc_ble_name_and_tz");
}

/* ============================================================================
 * TEST 12: MeshCore v1.19 Packet 4 (Telemetry Push #3892/#3936/#4014 + GPS #3753/#3823/#3845)
 * ============================================================================ */
static void put_be24(u8 *dst, i32 v) {
    u32 u = (u32)v;
    dst[0] = (u8)((u >> 16) & 0xFF);
    dst[1] = (u8)((u >> 8) & 0xFF);
    dst[2] = (u8)(u & 0xFF);
}

static void test_12_v119_packet4_telem_push_and_gps(void) {
    init_node(t_node_a, SEED_A, "Alice", MC_ADV_TYPE_CHAT);
    init_node(t_node_b, SEED_B, "Bob", MC_ADV_TYPE_CHAT);
    init_node(t_node_r, SEED_R, "Rptr", MC_ADV_TYPE_REPEATER);
    wr_le32(t_node_r + NODE_OFF_RTC_SEC, 1750000000u);
    wr_le32(t_node_r + NODE_OFF_UPTIME_MS, 5000u);
    memset(g_rptr_admin_acl, 0, 16 * 40);
    g_rptr_admin_cnt = 0;
    mc_telem_sub_reset();

    /* Add Alice as saved ADMIN (shared=0) and Bob as shared RO (shared=1) */
    CHECK_EQ(mc_repeater_acl_upsert_ex(t_node_a + NODE_OFF_PUB_KEY, PERM_ACL_ADMIN, 0u, 0u), 1u, "t12_acl_a");
    CHECK_EQ(mc_repeater_acl_upsert_ex(t_node_b + NODE_OFF_PUB_KEY, PERM_ACL_RO, 0u, 1u), 1u, "t12_acl_b");

    u8 shared_a[32], shared_b[32], plain[64], dec[64], out_pub[32], push_resp[64];
    CHECK_EQ(mc_ed25519_key_exchange(t_node_a + NODE_OFF_PRV_KEY, t_node_r + NODE_OFF_PUB_KEY, shared_a), 1u, "t12_ecdh_a");
    CHECK_EQ(mc_ed25519_key_exchange(t_node_b + NODE_OFF_PRV_KEY, t_node_r + NODE_OFF_PUB_KEY, shared_b), 1u, "t12_ecdh_b");

    /* 1. Alice subscribes (#3892 + #3936): timeout=7200 (clamped->3600), VOLTAGE delta 0.20V + GPS 50m */
    memset(plain, 0, sizeof(plain));
    wr_le32(plain + 0, 1750000010u);
    plain[4] = REQ_TYPE_SUBSCRIBE;
    wr_le32(plain + 5, 0x11223344u);  /* push_tag */
    wr_le16(plain + 9, 7200u);        /* requested timeout > 3600 */
    plain[11] = 0;
    plain[12] = 15;                   /* min_deltas_len = 4 (VOLT) + 11 (GPS) */
    /* Voltage delta: ch=1, LPP_VOLTAGE(0x74), 20 (=0.20V) */
    plain[13] = 1; plain[14] = 0x74; plain[15] = 0x00; plain[16] = 20;
    /* GPS distance delta: ch=1, LPP_GPS(0x88), 50000 mm (0x0000C350) + 5B pad */
    plain[17] = 1; plain[18] = LPP_GPS;
    plain[19] = 0x00; plain[20] = 0x00; plain[21] = 0xC3; plain[22] = 0x50;

    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_REQ << 2) | MC_ROUTE_DIRECT;
    t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_r[NODE_OFF_PUB_KEY];
    t_pkt1[PKT_OFF_PAYLOAD + 1] = t_node_a[NODE_OFF_PUB_KEY];
    u32 enc_n = mc_encrypt_then_mac(shared_a, t_pkt1 + PKT_OFF_PAYLOAD + 2, plain, 28);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2 + enc_n));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t12_sub_a_handled");
    u32 rpay = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    i32 dlen = mc_mac_then_decrypt(shared_a, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2, rpay - 2);
    CHECK(dlen >= 8, "t12_sub_a_reply_len");
    CHECK_EQ(rd_le16(dec + 4), TELEM_SUBSCRIBE_MAX_SECS, "t12_sub_a_clamped_3600");

    /* Build LPP telemetry: ch1 VOLTAGE 4.00V (400) + ch1 GPS (45.0000, 10.0000, 100m) */
    u8 lpp[15];
    lpp[0] = 1; lpp[1] = 0x74; lpp[2] = (u8)(400 >> 8); lpp[3] = (u8)(400 & 0xFF);
    lpp[4] = 1; lpp[5] = LPP_GPS;
    put_be24(lpp + 6, 450000);
    put_be24(lpp + 9, 100000);
    put_be24(lpp + 12, 10000);

    /* Initial push triggers immediately */
    u32 plen = mc_telem_push_check(t_node_r, lpp, 15, out_pub, push_resp, 64);
    CHECK_EQ(plen, 23u, "t12_push1_len");
    CHECK_MEM(out_pub, t_node_a + NODE_OFF_PUB_KEY, 32, "t12_push1_pub");
    CHECK_EQ(rd_le32(push_resp + 0), 0x11223344u, "t12_push1_tag");
    CHECK_EQ(rd_le32(push_resp + 4), 1750000000u, "t12_push1_rtc");

    /* Small voltage change (+0.05V) & tiny GPS drift (~11m < 50m) -> no push */
    lpp[2] = (u8)(405 >> 8); lpp[3] = (u8)(405 & 0xFF);
    put_be24(lpp + 6, 450001);
    CHECK_EQ(mc_telem_push_check(t_node_r, lpp, 15, out_pub, push_resp, 64), 0u, "t12_push_small_noop");

    /* Voltage jump (+0.35V -> 435 vs prev 400) -> triggers push */
    lpp[2] = (u8)(435 >> 8); lpp[3] = (u8)(435 & 0xFF);
    CHECK_EQ(mc_telem_push_check(t_node_r, lpp, 15, out_pub, push_resp, 64), 23u, "t12_push_volt_trig");

    /* #3936 GPS move (+0.0010 deg lat = ~111m > 50m), voltage unchanged -> triggers push */
    put_be24(lpp + 6, 450011);
    CHECK_EQ(mc_telem_push_check(t_node_r, lpp, 15, out_pub, push_resp, 64), 23u, "t12_push_gps_trig");

    /* Unsubscribe Alice (REQ_TYPE_UNSUBSCRIBE = 0x09) -> 14B reply & no further pushes */
    wr_le32(plain + 0, 1750000020u);
    plain[4] = REQ_TYPE_UNSUBSCRIBE;
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_REQ << 2) | MC_ROUTE_DIRECT;
    t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_r[NODE_OFF_PUB_KEY];
    t_pkt1[PKT_OFF_PAYLOAD + 1] = t_node_a[NODE_OFF_PUB_KEY];
    enc_n = mc_encrypt_then_mac(shared_a, t_pkt1 + PKT_OFF_PAYLOAD + 2, plain, 5);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2 + enc_n));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t12_unsub_handled");
    rpay = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    dlen = mc_mac_then_decrypt(shared_a, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2, rpay - 2);
    CHECK(dlen >= 14, "t12_unsub_reply_len");
    lpp[2] = (u8)(500 >> 8); lpp[3] = (u8)(500 & 0xFF);
    CHECK_EQ(mc_telem_push_check(t_node_r, lpp, 15, out_pub, push_resp, 64), 0u, "t12_unsub_stopped");

    /* 2. #4014 Shared RO Bob: GPS delta subscribe rejected; voltage subscribe strips GPS on push */
    memset(plain, 0, sizeof(plain));
    wr_le32(plain + 0, 1750000030u);
    plain[4] = REQ_TYPE_SUBSCRIBE;
    wr_le32(plain + 5, 0xAABBCCDDu);
    wr_le16(plain + 9, 600u);
    plain[12] = 11;
    plain[13] = 1; plain[14] = LPP_GPS;
    plain[15] = 0; plain[16] = 0; plain[17] = 0xC3; plain[18] = 0x50;
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_REQ << 2) | MC_ROUTE_DIRECT;
    t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_r[NODE_OFF_PUB_KEY];
    t_pkt1[PKT_OFF_PAYLOAD + 1] = t_node_b[NODE_OFF_PUB_KEY];
    enc_n = mc_encrypt_then_mac(shared_b, t_pkt1 + PKT_OFF_PAYLOAD + 2, plain, 24);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2 + enc_n));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t12_ro_gps_sub_handled");
    rpay = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    dlen = mc_mac_then_decrypt(shared_b, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2, rpay - 2);
    CHECK(dlen >= 8, "t12_ro_gps_sub_rlen");
    CHECK_EQ(rd_le16(dec + 4), 0u, "t12_ro_gps_sub_denied");

    /* Bob subscribes to VOLTAGE only -> granted 600s, GPS stripped from pushed LPP */
    plain[12] = 4;
    plain[13] = 1; plain[14] = 0x74; plain[15] = 0x00; plain[16] = 10;
    enc_n = mc_encrypt_then_mac(shared_b, t_pkt1 + PKT_OFF_PAYLOAD + 2, plain, 17);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2 + enc_n));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t12_ro_volt_sub_ok");
    rpay = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    mc_mac_then_decrypt(shared_b, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2, rpay - 2);
    CHECK_EQ(rd_le16(dec + 4), 600u, "t12_ro_volt_granted_600");

    /* Insufficient output capacity must not consume baseline, push_count or recipient. */
    u8 out_sentinel[32];
    memset(out_sentinel, 0xA5, sizeof(out_sentinel));
    memcpy(out_pub, out_sentinel, sizeof(out_sentinel));

    /* Header too small (< 8B) */
    CHECK_EQ(mc_telem_push_check(t_node_r, lpp, 15, out_pub, push_resp, 7), 0u, "t12_ro_push_hdr_small");
    CHECK_MEM(out_pub, out_sentinel, 32, "t12_ro_push_hdr_small_pub");

    /* One byte short of full filtered report (8B hdr + 4B VOLTAGE = 12B; GPS stripped) */
    CHECK_EQ(mc_telem_push_check(t_node_r, lpp, 15, out_pub, push_resp, 11), 0u, "t12_ro_push_short1");
    CHECK_MEM(out_pub, out_sentinel, 32, "t12_ro_push_short1_pub");

    /* Same sample retries successfully at exact filtered size; shared filter strips GPS */
    plen = mc_telem_push_check(t_node_r, lpp, 15, out_pub, push_resp, 12);
    CHECK_EQ(plen, 12u, "t12_ro_push_gps_stripped"); /* 8B hdr + 4B VOLTAGE only (11B GPS stripped!) */
    CHECK_MEM(out_pub, t_node_b + NODE_OFF_PUB_KEY, 32, "t12_ro_push_pub");
    CHECK_EQ(rd_le32(push_resp + 0), 0xAABBCCDDu, "t12_ro_push_tag");
    CHECK_MEM(push_resp + 8, lpp, 4, "t12_ro_push_filtered_lpp");
    mc_telem_sub_reset();

    /* 3. Periodic GPS CLI & FSM (#3753, #3823, #3845) */
    memset(g_gps_cli_cfg, 0, 24);
    wr_le32(t_node_r + NODE_OFF_UPTIME_MS, 1000u);

    u32 n = mc_repeater_cli(t_node_r, (const u8 *)"gps", 3, t_out, 160);
    CHECK_EQ(n, 5u, "t12_gps_off_len");
    CHECK_MEM(t_out, "> off", 5, "t12_gps_off");

    n = mc_repeater_cli(t_node_r, (const u8 *)"gps period 10m", 14, t_out, 160);
    CHECK_MEM(t_out, "OK", 2, "t12_gps_per_set");
    n = mc_repeater_cli(t_node_r, (const u8 *)"gps period", 10, t_out, 160);
    CHECK_MEM(t_out, "> 600s", 6, "t12_gps_per_get");

    n = mc_repeater_cli(t_node_r, (const u8 *)"gps firstfix 30m", 16, t_out, 160);
    CHECK_MEM(t_out, "OK", 2, "t12_gps_ff_set");
    n = mc_repeater_cli(t_node_r, (const u8 *)"gps firstfix", 12, t_out, 160);
    CHECK_MEM(t_out, "> 1800s", 7, "t12_gps_ff_get");

    n = mc_repeater_cli(t_node_r, (const u8 *)"gps on", 6, t_out, 160);
    CHECK_MEM(t_out, "OK", 2, "t12_gps_on_ok");
    n = mc_repeater_cli(t_node_r, (const u8 *)"gps", 3, t_out, 160);
    CHECK_MEM(t_out, "> on (active)", 13, "t12_gps_on_active");

    /* #3823: First-fix timeout limit (1800s = 1,800,000 ms) */
    CHECK_EQ(mc_gps_periodic_tick(1000u + 1799000u, 0, 0), 1u, "t12_ff_before_lim");
    CHECK_EQ(mc_gps_periodic_tick(1000u + 1800000u, 0, 0), 0u, "t12_ff_timeout_sleep");
    n = mc_repeater_cli(t_node_r, (const u8 *)"gps", 3, t_out, 160);
    CHECK_MEM(t_out, "> on (waiting)", 14, "t12_gps_waiting");

    /* Sleep 600s period -> wakes at 1801000 + 600000 */
    CHECK_EQ(mc_gps_periodic_tick(1801000u + 599000u, 0, 0), 0u, "t12_per_still_sleep");
    CHECK_EQ(mc_gps_periodic_tick(1801000u + 600000u, 0, 0), 1u, "t12_per_wake");

    /* #3845: Settle time (5000ms) must NOT close window until time_synced==1 */
    CHECK_EQ(mc_gps_periodic_tick(2402000u, 1, 0), 1u, "t12_fix_start_settle");
    CHECK_EQ(mc_gps_periodic_tick(2402000u + 6000u, 1, 0), 1u, "t12_settle_waits_sync");
    CHECK_EQ(mc_gps_periodic_tick(2409000u, 1, 1), 0u, "t12_sync_closes_win");

    /* gps once -s while waiting, and gps off + gps once */
    n = mc_repeater_cli(t_node_r, (const u8 *)"gps once -s", 11, t_out, 160);
    CHECK_MEM(t_out, "OK - waking gps", 15, "t12_gps_once_wake");
    n = mc_repeater_cli(t_node_r, (const u8 *)"gps off", 7, t_out, 160);
    CHECK_MEM(t_out, "OK", 2, "t12_gps_off_ok");
    n = mc_repeater_cli(t_node_r, (const u8 *)"gps once", 8, t_out, 160);
    CHECK_MEM(t_out, "OK - turning on and acquiring", 29, "t12_gps_once_turnon");

    /* A position alone (e.g. GGA without usable UTC) cannot keep a
     * synchronized one-shot powered indefinitely, even across rollover. */
    memset(g_gps_cli_cfg, 0, 24);
    const u32 start = 0xfffe0000u;
    wr_le32(t_node_r + NODE_OFF_UPTIME_MS, start);
    mc_repeater_cli(t_node_r, (const u8 *)"gps once -s", 11, t_out, 160);
    CHECK_EQ(mc_gps_periodic_tick(start, 1, 0), 1u, "t12_once_sync_first");
    CHECK_EQ(mc_gps_periodic_tick(start + 299999u, 1, 0), 1u, "t12_once_sync_hold");
    CHECK_EQ(mc_gps_periodic_tick(start + 300000u, 1, 0), 0u, "t12_once_sync_deadline");
    CHECK_EQ(mc_gps_periodic_tick(start + 301000u, 1, 0), 0u, "t12_once_stays_off");

    /* A subsequent plain request must not inherit the timed-out sync. */
    wr_le32(t_node_r + NODE_OFF_UPTIME_MS, 1000u);
    mc_repeater_cli(t_node_r, (const u8 *)"gps once", 8, t_out, 160);
    CHECK_EQ(mc_gps_periodic_tick(1100u, 1, 0), 1u, "t12_once_plain_start");
    CHECK_EQ(mc_gps_periodic_tick(6100u, 1, 0), 0u, "t12_once_plain_done");

    /* A late first position still gets a settle window. Losing and
     * reacquiring the fix must not keep restarting the sync deadline. */
    memset(g_gps_cli_cfg, 0, 24);
    mc_repeater_cli(t_node_r, (const u8 *)"gps firstfix 0", 14, t_out, 160);
    mc_repeater_cli(t_node_r, (const u8 *)"gps period 10m", 14, t_out, 160);
    mc_repeater_cli(t_node_r, (const u8 *)"gps on", 6, t_out, 160);
    CHECK_EQ(mc_gps_periodic_tick(4000000u, 0, 0), 1u, "t12_ff_unlimited");
    CHECK_EQ(mc_gps_periodic_tick(4001000u, 1, 0), 1u, "t12_late_position");
    CHECK_EQ(mc_gps_periodic_tick(4298000u, 0, 0), 1u, "t12_short_loss");
    CHECK_EQ(mc_gps_periodic_tick(4300000u, 1, 0), 1u, "t12_relocated");
    CHECK_EQ(mc_gps_periodic_tick(4301000u, 1, 0), 0u, "t12_period_sync_deadline");
    CHECK_EQ(mc_gps_periodic_tick(4900999u, 1, 0), 0u, "t12_period_wait");
    CHECK_EQ(mc_gps_periodic_tick(4901000u, 0, 0), 1u, "t12_period_retry");
    CHECK_EQ(mc_gps_periodic_tick(4902000u, 1, 0), 1u, "t12_retry_fix");
    CHECK_EQ(mc_gps_periodic_tick(4908000u, 1, 0), 1u, "t12_retry_needs_time");
    CHECK_EQ(mc_gps_periodic_tick(4909000u, 1, 1), 0u, "t12_retry_synced");
    memset(g_gps_cli_cfg, 0, 24);
    mc_repeater_cli(t_node_r, (const u8 *)"gps on", 6, t_out, 160);
    CHECK_EQ(mc_gps_periodic_tick(4000000u, 1, 0), 1u, "t12_continuous_stays_on");
    mc_repeater_cli(t_node_r, (const u8 *)"gps off", 7, t_out, 160);
    mc_repeater_cli(t_node_r, (const u8 *)"gps once", 8, t_out, 160);
    CHECK_EQ(mc_gps_periodic_tick(1200u, 1, 0), 1u, "t12_off_plain_settle");
    CHECK_EQ(mc_gps_periodic_tick(6200u, 1, 0), 0u, "t12_off_cleared_sync");
    memset(g_gps_cli_cfg, 0, 24);
    t_pass("v119_packet4_telem_push_and_periodic_gps");
}

static u32 run_comp_cli(u8 *node, const char *s, u8 *out_txt, u32 cap) {
    u32 slen = 0;
    while (s[slen]) slen++;
    u8 cmd[160];
    cmd[0] = CMD_RUN_CLI_COMMAND;
    memcpy(cmd + 1, s, slen);
    u32 fl = send_cmd(node, cmd, 1u + slen);
    if (fl < 4u || t_out[0] != '>' || t_out[3] != RESP_CODE_CLI_REPLY) return 0u;
    u32 rlen = fl - 4u;
    if (rlen > cap) rlen = cap;
    memcpy(out_txt, t_out + 4, rlen);
    return rlen;
}

static void hex_encode_upper(const u8 *src, u32 n, char *dst) {
    static const char H[] = "0123456789ABCDEF";
    for (u32 i = 0; i < n; i++) {
        dst[2u * i]      = H[src[i] >> 4];
        dst[2u * i + 1u] = H[src[i] & 0x0Fu];
    }
    dst[2u * n] = '\0';
}

/* ============================================================================
 * TEST 13: Tri-ISA Command Parity (P5), Extended Repeater/Companion CLI (P3/P4)
 *          & Remote Repeater REQ_TYPE / ANON_REQ_TYPE Packets (P2)
 * ============================================================================ */
static void test_13_cmd_parity_and_remote_reqs(void) {
    init_node(t_node_r, SEED_R, "RptrParity", MC_ADV_TYPE_REPEATER);
    init_node(t_node_a, SEED_A, "AdminNode", MC_ADV_TYPE_CHAT);
    init_node(t_node_b, SEED_B, "GuestNode", MC_ADV_TYPE_CHAT);
    wr_le32(t_node_r + NODE_OFF_RTC_SEC, 1760000100u);
    wr_le32(t_node_a + NODE_OFF_RTC_SEC, 1760000100u);
    t_node_r[NODE_OFF_BOARD_ID] = BOARD_PROMICRO;

    /* --- 1. Repeater P5 & P3 CLI commands --- */
    u32 n = mc_repeater_cli(t_node_r, (const u8 *)"board", 5, t_out, 160);
    CHECK_EQ(n, 8u, "t13_board_promicro_len");
    CHECK_MEM(t_out, "promicro", 8, "t13_board_promicro");
    t_node_r[NODE_OFF_BOARD_ID] = BOARD_XIAO_C6;
    n = mc_repeater_cli(t_node_r, (const u8 *)"board", 5, t_out, 160);
    CHECK_MEM(t_out, "xiao-c6", 7, "t13_board_xiaoc6");

    /* af <-> dutycycle parity across all 3 ISAs */
    n = mc_repeater_cli(t_node_r, (const u8 *)"set af 4", 8, t_out, 160);
    CHECK_MEM(t_out, "OK", 2, "t13_set_af");
    n = mc_repeater_cli(t_node_r, (const u8 *)"get af", 6, t_out, 160);
    CHECK_MEM(t_out, "> 4", 3, "t13_get_af");
    n = mc_repeater_cli(t_node_r, (const u8 *)"get dutycycle", 13, t_out, 160);
    CHECK_MEM(t_out, "> 20.0%", 7, "t13_get_dc_from_af");
    n = mc_repeater_cli(t_node_r, (const u8 *)"set dutycycle 50", 16, t_out, 160);
    CHECK_MEM(t_out, "OK", 2, "t13_set_dc");
    n = mc_repeater_cli(t_node_r, (const u8 *)"get af", 6, t_out, 160);
    CHECK_MEM(t_out, "> 1", 3, "t13_get_af_from_dc");

    /* set radio / get radio / set freq / get freq / get tx */
    wr_le16(t_node_r + NODE_OFF_FLAGS, 0u);
    n = mc_repeater_cli(t_node_r, (const u8 *)"set radio 869.618,62.5,8,5", 26, t_out, 160);
    CHECK_MEM(t_out, "OK", 2, "t13_set_radio_ok");
    CHECK((rd_le16(t_node_r + NODE_OFF_FLAGS) & NODE_FLAG_RADIO_DIRTY) != 0u, "t13_radio_dirty");
    CHECK_EQ(rd_le32(t_node_r + NODE_OFF_RADIO + RCFG_OFF_FREQ_HZ), 869618000u, "t13_freq_hz");
    CHECK_EQ(rd_le32(t_node_r + NODE_OFF_RADIO + RCFG_OFF_BW_HZ), 62500u, "t13_bw_hz");
    CHECK_EQ(t_node_r[NODE_OFF_RADIO + RCFG_OFF_SF], 8u, "t13_sf");
    CHECK_EQ(t_node_r[NODE_OFF_RADIO + RCFG_OFF_CR], 5u, "t13_cr");
    n = mc_repeater_cli(t_node_r, (const u8 *)"get radio", 9, t_out, 160);
    CHECK_MEM(t_out, "> 869.618,62.5,8,5", 18, "t13_get_radio");

    n = mc_repeater_cli(t_node_r, (const u8 *)"set freq 915.125", 16, t_out, 160);
    CHECK_MEM(t_out, "OK", 2, "t13_set_freq_ok");
    CHECK_EQ(rd_le32(t_node_r + NODE_OFF_RADIO + RCFG_OFF_FREQ_HZ), 915125000u, "t13_freq_915");
    n = mc_repeater_cli(t_node_r, (const u8 *)"get freq", 8, t_out, 160);
    CHECK_MEM(t_out, "> 915.125", 9, "t13_get_freq");
    n = mc_repeater_cli(t_node_r, (const u8 *)"set tx -5", 9, t_out, 160);
    CHECK_MEM(t_out, "OK", 2, "t13_set_tx_neg");
    n = mc_repeater_cli(t_node_r, (const u8 *)"get tx", 6, t_out, 160);
    CHECK_MEM(t_out, "> -5", 4, "t13_get_tx_neg");

    /* repeat, lat/lon, flood.max, advert.zerohop, clear stats, led, poweroff */
    n = mc_repeater_cli(t_node_r, (const u8 *)"set repeat on", 13, t_out, 160);
    CHECK_MEM(t_out, "OK", 2, "t13_rep_on");
    n = mc_repeater_cli(t_node_r, (const u8 *)"get repeat", 10, t_out, 160);
    CHECK_MEM(t_out, "> on", 4, "t13_get_rep_on");
    n = mc_repeater_cli(t_node_r, (const u8 *)"set repeat off", 14, t_out, 160);
    CHECK_MEM(t_out, "OK", 2, "t13_rep_off");
    n = mc_repeater_cli(t_node_r, (const u8 *)"get repeat", 10, t_out, 160);
    CHECK_MEM(t_out, "> off", 5, "t13_get_rep_off");

    n = mc_repeater_cli(t_node_r, (const u8 *)"set lat 55.7558", 15, t_out, 160);
    CHECK_MEM(t_out, "OK", 2, "t13_set_lat");
    CHECK_EQ((i32)rd_le32(t_node_r + NODE_OFF_LAT), 55755800, "t13_lat_val");
    n = mc_repeater_cli(t_node_r, (const u8 *)"get lat", 7, t_out, 160);
    CHECK_MEM(t_out, "> 55.755800", 11, "t13_get_lat");
    n = mc_repeater_cli(t_node_r, (const u8 *)"set lon -37.6173", 16, t_out, 160);
    CHECK_MEM(t_out, "OK", 2, "t13_set_lon");
    CHECK_EQ((i32)rd_le32(t_node_r + NODE_OFF_LON), -37617300, "t13_lon_val");
    n = mc_repeater_cli(t_node_r, (const u8 *)"get lon", 7, t_out, 160);
    CHECK_MEM(t_out, "> -37.617300", 12, "t13_get_lon");
    n = mc_repeater_cli(t_node_r, (const u8 *)"set lat 95.0", 12, t_out, 160);
    CHECK_MEM(t_out, "Err", 3, "t13_lat_oob");

    n = mc_repeater_cli(t_node_r, (const u8 *)"set flood.max 12", 16, t_out, 160);
    CHECK_MEM(t_out, "OK", 2, "t13_fmax_set");
    CHECK_EQ(t_node_r[NODE_OFF_MAX_HOPS], 12u, "t13_fmax_val");
    n = mc_repeater_cli(t_node_r, (const u8 *)"get flood.max", 13, t_out, 160);
    CHECK_MEM(t_out, "> 12", 4, "t13_fmax_get");

    wr_le16(t_node_r + NODE_OFF_FLAGS, NODE_FLAG_ADVERT_FLOOD);
    n = mc_repeater_cli(t_node_r, (const u8 *)"advert.zerohop", 14, t_out, 160);
    CHECK_MEM(t_out, "OK - zerohop advert sent", 24, "t13_adv_zh_str");
    CHECK((rd_le16(t_node_r + NODE_OFF_FLAGS) & (NODE_FLAG_ADVERT | NODE_FLAG_ADVERT_ZEROHOP)) ==
          (NODE_FLAG_ADVERT | NODE_FLAG_ADVERT_ZEROHOP), "t13_adv_zh_flags");
    CHECK((rd_le16(t_node_r + NODE_OFF_FLAGS) & NODE_FLAG_ADVERT_FLOOD) == 0u, "t13_adv_zh_no_flood");

    wr_le32(t_node_r + NODE_OFF_RX_COUNT, 42u);
    wr_le32(t_node_r + NODE_OFF_TX_COUNT, 17u);
    wr_le32(t_node_r + NODE_OFF_ERR_COUNT, 3u);
    n = mc_repeater_cli(t_node_r, (const u8 *)"clear stats", 11, t_out, 160);
    CHECK_MEM(t_out, "(OK - stats reset)", 18, "t13_clr_stats");
    CHECK_EQ(rd_le32(t_node_r + NODE_OFF_RX_COUNT), 0u, "t13_rx_zero");
    CHECK_EQ(rd_le32(t_node_r + NODE_OFF_TX_COUNT), 0u, "t13_tx_zero");
    CHECK_EQ(rd_le32(t_node_r + NODE_OFF_ERR_COUNT), 0u, "t13_err_zero");

    n = mc_repeater_cli(t_node_r, (const u8 *)"set led off", 11, t_out, 160);
    CHECK_MEM(t_out, "OK", 2, "t13_led_off_set");
    CHECK((rd_le16(t_node_r + NODE_OFF_FLAGS) & NODE_FLAG_LED_OFF) != 0u, "t13_led_off_flag");
    n = mc_repeater_cli(t_node_r, (const u8 *)"get led", 7, t_out, 160);
    CHECK_MEM(t_out, "> off", 5, "t13_led_off_get");
    n = mc_repeater_cli(t_node_r, (const u8 *)"set led on", 10, t_out, 160);
    CHECK_MEM(t_out, "OK", 2, "t13_led_on_set");
    n = mc_repeater_cli(t_node_r, (const u8 *)"get led", 7, t_out, 160);
    CHECK_MEM(t_out, "> on", 4, "t13_led_on_get");

    n = mc_repeater_cli(t_node_r, (const u8 *)"poweroff", 8, t_out, 160);
    CHECK_MEM(t_out, "OK - powering off", 17, "t13_poweroff");
    CHECK((rd_le16(t_node_r + NODE_OFF_FLAGS) & NODE_FLAG_POWEROFF) != 0u, "t13_poweroff_flag");

    /* setperm + get acl */
    g_rptr_admin_cnt = 0;
    memset(g_rptr_admin_acl, 0, 16u * 40u);
    n = mc_repeater_cli(t_node_r, (const u8 *)"get acl", 7, t_out, 160);
    CHECK_MEM(t_out, "ACL: empty", 10, "t13_acl_empty");

    char hex_a[65], sp_cmd[96];
    hex_encode_upper(t_node_a + NODE_OFF_PUB_KEY, 32u, hex_a);
    memcpy(sp_cmd, "setperm ", 8);
    memcpy(sp_cmd + 8, hex_a, 64);
    memcpy(sp_cmd + 72, " 3", 3);
    n = mc_repeater_cli(t_node_r, (const u8 *)sp_cmd, 74u, t_out, 160);
    CHECK_MEM(t_out, "OK", 2, "t13_setperm_full");
    n = mc_repeater_cli(t_node_r, (const u8 *)"get acl", 7, t_out, 160);
    CHECK(n >= 67u, "t13_get_acl_len");
    CHECK_MEM(t_out, "03 ", 3, "t13_get_acl_perm");
    CHECK_MEM(t_out + 3, hex_a, 64, "t13_get_acl_hex");

    /* --- 2. Companion CLI parity (P5 + P4) --- */
    u8 cres[160];
    n = run_comp_cli(t_node_a, "set time.sync listen", cres, sizeof(cres));
    CHECK_MEM(cres, "OK", 2, "t13_comp_sts");
    n = run_comp_cli(t_node_a, "get time.sync", cres, sizeof(cres));
    CHECK_MEM(cres, "> listen", 8, "t13_comp_gts");
    n = run_comp_cli(t_node_a, "get time.status", cres, sizeof(cres));
    CHECK(n >= 10u && memcmp(cres, "> ", 2) == 0, "t13_comp_gtst");
    g_comp_gps_dirty = 0;
    n = run_comp_cli(t_node_a, "set ui.show_clock 1", cres, sizeof(cres));
    CHECK_MEM(cres, "> now 1", 7, "t13_comp_ssclk");
    CHECK_EQ((u32)g_comp_gps_dirty, 1u, "t13_comp_ssclk_dirty");
    n = run_comp_cli(t_node_a, "get ui.show_clock", cres, sizeof(cres));
    CHECK_MEM(cres, "> 1", 3, "t13_comp_gsclk");
    g_comp_gps_dirty = 0;
    n = run_comp_cli(t_node_a, "set screen manual", cres, sizeof(cres));
    CHECK_MEM(cres, "OK", 2, "t13_comp_sscr");
    CHECK_EQ((u32)g_comp_gps_dirty, 1u, "t13_comp_sscr_dirty");
    n = run_comp_cli(t_node_a, "get screen", cres, sizeof(cres));
    CHECK_MEM(cres, "> manual", 8, "t13_comp_gscr");
    n = run_comp_cli(t_node_a, "set name CompCLI", cres, sizeof(cres));
    CHECK_MEM(cres, "OK", 2, "t13_comp_sname");
    n = run_comp_cli(t_node_a, "get name", cres, sizeof(cres));
    CHECK_MEM(cres, "> CompCLI", 9, "t13_comp_gname");
    n = run_comp_cli(t_node_a, "set radio 868.5,125,9,6", cres, sizeof(cres));
    CHECK_MEM(cres, "OK", 2, "t13_comp_sradio");
    n = run_comp_cli(t_node_a, "get radio", cres, sizeof(cres));
    CHECK_MEM(cres, "> 868.500,125.0,9,6", 19, "t13_comp_gradio");
    n = run_comp_cli(t_node_a, "set tx 17", cres, sizeof(cres));
    CHECK_MEM(cres, "OK", 2, "t13_comp_stx");
    n = run_comp_cli(t_node_a, "get tx", cres, sizeof(cres));
    CHECK_MEM(cres, "> 17", 4, "t13_comp_gtx");
    n = run_comp_cli(t_node_a, "mcrs", cres, sizeof(cres));
    CHECK_MEM(cres, "> MCEP v4", 9, "t13_comp_mcep");
    n = run_comp_cli(t_node_a, "fw", cres, sizeof(cres));
    CHECK_MEM(cres, "> ommesh-fw 1", 13, "t13_comp_fw");
    n = run_comp_cli(t_node_a, "reboot", cres, sizeof(cres));
    CHECK_MEM(cres, "OK - rebooting", 14, "t13_comp_reboot");
    CHECK((rd_le16(t_node_a + NODE_OFF_FLAGS) & NODE_FLAG_REBOOT) != 0u, "t13_comp_reboot_flag");

    /* --- 3. Remote Repeater REQ_TYPE_* & ANON_REQ_TYPE_* (P2) --- */
    /* Populate ACL: node A = ADMIN (3), node B = RO (2) */
    g_rptr_admin_cnt = 0;
    memset(g_rptr_admin_acl, 0, 16u * 40u);
    CHECK_EQ(mc_repeater_acl_upsert(t_node_a + NODE_OFF_PUB_KEY, PERM_ACL_ADMIN, 100u), 1u, "t13_acl_a");
    CHECK_EQ(mc_repeater_acl_upsert(t_node_b + NODE_OFF_PUB_KEY, PERM_ACL_RO, 200u), 1u, "t13_acl_b");
    mc_repeater_cli(t_node_r, (const u8 *)"set owner.info ops@mesh", 23, t_out, 160);

    u8 sh_a[32], sh_b[32], req_pl[32], dec[184];
    mc_ed25519_key_exchange(t_node_a + NODE_OFF_PRV_KEY, t_node_r + NODE_OFF_PUB_KEY, sh_a);
    mc_ed25519_key_exchange(t_node_b + NODE_OFF_PRV_KEY, t_node_r + NODE_OFF_PUB_KEY, sh_b);

    /* 3a. REQ_TYPE_GET_ACCESS_LIST (0x05): Admin allowed, RO rejected */
    wr_le32(req_pl, 0x11223344u);
    req_pl[4] = REQ_TYPE_GET_ACCESS_LIST;
    req_pl[5] = 0; req_pl[6] = 0;
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_REQ << 2) | MC_ROUTE_DIRECT;
    t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_r[NODE_OFF_PUB_KEY];
    t_pkt1[PKT_OFF_PAYLOAD + 1] = t_node_a[NODE_OFF_PUB_KEY];
    u32 en = mc_encrypt_then_mac(sh_a, t_pkt1 + PKT_OFF_PAYLOAD + 2, req_pl, 7u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2u + en));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t13_req_acl_admin");
    u32 rp = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    i32 dl = mc_mac_then_decrypt(sh_a, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2, rp - 2u);
    CHECK(dl >= 18, "t13_req_acl_dlen");
    CHECK_EQ(rd_le32(dec), 0x11223344u, "t13_req_acl_ts");
    CHECK_MEM(dec + 4, t_node_a + NODE_OFF_PUB_KEY, 6, "t13_req_acl_row0_pub");
    CHECK_EQ(dec[10], PERM_ACL_ADMIN, "t13_req_acl_row0_perm");
    CHECK_MEM(dec + 11, t_node_b + NODE_OFF_PUB_KEY, 6, "t13_req_acl_row1_pub");
    CHECK_EQ(dec[17], PERM_ACL_RO, "t13_req_acl_row1_perm");

    /* RO client requesting ACL must be rejected */
    t_pkt1[PKT_OFF_PAYLOAD + 1] = t_node_b[NODE_OFF_PUB_KEY];
    en = mc_encrypt_then_mac(sh_b, t_pkt1 + PKT_OFF_PAYLOAD + 2, req_pl, 7u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2u + en));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 0u, "t13_req_acl_ro_denied");

    /* 3b. REQ_TYPE_GET_NEIGHBOURS (0x06): 3 neighbors sorted by newest (0) and highest signed SNR (2) */
    wr_le32(t_node_r + NODE_OFF_NEIGHBOR_COUNT, 3u);
    u8 *nb = t_node_r + NODE_OFF_NEIGHBORS;
    memset(nb, 0, 3u * NEIGHBOR_STRIDE);
    nb[0 * NEIGHBOR_STRIDE + 0] = 0xAA; wr_le32(nb + 0 * NEIGHBOR_STRIDE + 32, 1760000050u); nb[0 * NEIGHBOR_STRIDE + 36] = (u8)(i8)(-12);
    nb[1 * NEIGHBOR_STRIDE + 0] = 0xBB; wr_le32(nb + 1 * NEIGHBOR_STRIDE + 32, 1760000090u); nb[1 * NEIGHBOR_STRIDE + 36] = (u8)(i8)(+4);
    nb[2 * NEIGHBOR_STRIDE + 0] = 0xCC; wr_le32(nb + 2 * NEIGHBOR_STRIDE + 32, 1760000070u); nb[2 * NEIGHBOR_STRIDE + 36] = (u8)(i8)(+20);

    wr_le32(req_pl, 0x22334455u);
    req_pl[4] = REQ_TYPE_GET_NEIGHBOURS;
    req_pl[5] = 0;      /* version 0 */
    req_pl[6] = 2;      /* count = 2 */
    wr_le16(req_pl + 7, 0u); /* offset = 0 */
    req_pl[9] = 0;      /* order_by = 0 (newest first: 0xBB, 0xCC) */
    req_pl[10] = 4;     /* prefix_len = 4 */
    t_pkt1[PKT_OFF_PAYLOAD + 1] = t_node_a[NODE_OFF_PUB_KEY];
    en = mc_encrypt_then_mac(sh_a, t_pkt1 + PKT_OFF_PAYLOAD + 2, req_pl, 11u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2u + en));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t13_req_nbr_newest");
    rp = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    dl = mc_mac_then_decrypt(sh_a, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2, rp - 2u);
    CHECK(dl >= 8 + 2 * 9, "t13_req_nbr_len");
    CHECK_EQ(rd_le16(dec + 4), 3u, "t13_req_nbr_total");
    CHECK_EQ(rd_le16(dec + 6), 2u, "t13_req_nbr_cnt");
    CHECK_EQ(dec[8], 0xBBu, "t13_req_nbr_first_bb");
    CHECK_EQ(rd_le32(dec + 12), 10u, "t13_req_nbr_bb_age");
    CHECK_EQ(dec[17], 0xCCu, "t13_req_nbr_second_cc");

    /* order_by = 2 (highest signed SNR first: +20=0xCC, +4=0xBB, -12=0xAA) */
    req_pl[6] = 3;
    req_pl[9] = 2;
    en = mc_encrypt_then_mac(sh_a, t_pkt1 + PKT_OFF_PAYLOAD + 2, req_pl, 11u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2u + en));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t13_req_nbr_snr");
    rp = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    mc_mac_then_decrypt(sh_a, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2, rp - 2u);
    CHECK_EQ(dec[8], 0xCCu, "t13_req_nbr_snr0");
    CHECK_EQ(dec[17], 0xBBu, "t13_req_nbr_snr1");
    CHECK_EQ(dec[26], 0xAAu, "t13_req_nbr_snr2");

    /* 3b2. Issue #67: 50 neighbors read cleanly across 5 pages of 10 via REQ_TYPE_GET_NEIGHBOURS */
    CHECK_EQ(NEIGHBOR_MAX, 50u, "t13_nbr_max_50");
    wr_le32(t_node_r + NODE_OFF_NEIGHBOR_COUNT, NEIGHBOR_MAX);
    memset(nb, 0, NEIGHBOR_MAX * NEIGHBOR_STRIDE);
    for (u32 i = 0u; i < NEIGHBOR_MAX; i++) {
        u8 *e = nb + i * NEIGHBOR_STRIDE;
        e[0] = (u8)(0x40u + i);
        e[1] = (u8)i;
        wr_le32(e + 32u, 1760000001u + i); /* newest = 49 (age=50), oldest = 0 (age=99) */
        e[36] = (u8)(i8)((i32)i - 20);
    }
    u32 page_seen = 0u;
    for (u32 pg = 0u; pg < 5u; pg++) {
        wr_le32(req_pl, 0x22334460u + pg);
        req_pl[4] = REQ_TYPE_GET_NEIGHBOURS;
        req_pl[5] = 0;
        req_pl[6] = 10;                    /* 10 per page -> 5 pages for 50 */
        wr_le16(req_pl + 7, (u16)(pg * 10u));
        req_pl[9] = 0;                     /* newest first */
        req_pl[10] = 4;                    /* 4-byte pubkey prefix */
        en = mc_encrypt_then_mac(sh_a, t_pkt1 + PKT_OFF_PAYLOAD + 2, req_pl, 11u);
        wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2u + en));
        CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t13_nbr50_page_ok");
        rp = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
        dl = mc_mac_then_decrypt(sh_a, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2, rp - 2u);
        CHECK(dl >= (i32)(8u + 10u * 9u), "t13_nbr50_page_len");
        CHECK_EQ(rd_le16(dec + 4), 50u, "t13_nbr50_total");
        CHECK_EQ(rd_le16(dec + 6), 10u, "t13_nbr50_cnt");
        for (u32 k = 0u; k < 10u; k++) {
            u32 rank = pg * 10u + k;
            u32 orig = 49u - rank;
            const u8 *row = dec + 8u + k * 9u;
            CHECK_EQ(row[0], (u8)(0x40u + orig), "t13_nbr50_pub0");
            CHECK_EQ(row[1], (u8)orig, "t13_nbr50_pub1");
            CHECK_EQ(rd_le32(row + 4u), 1760000100u - (1760000001u + orig), "t13_nbr50_age");
            CHECK_EQ((i32)(i8)row[8], (i32)orig - 20, "t13_nbr50_snr");
            page_seen++;
        }
    }
    CHECK_EQ(page_seen, 50u, "t13_nbr50_all_50_read");
    /* Page past end (offset=50) returns total=50, results=0 */
    wr_le32(req_pl, 0x2233446Fu);
    req_pl[4] = REQ_TYPE_GET_NEIGHBOURS;
    req_pl[5] = 0; req_pl[6] = 10; wr_le16(req_pl + 7, 50u); req_pl[9] = 0; req_pl[10] = 4;
    en = mc_encrypt_then_mac(sh_a, t_pkt1 + PKT_OFF_PAYLOAD + 2, req_pl, 11u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2u + en));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t13_nbr50_eof_ok");
    rp = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    dl = mc_mac_then_decrypt(sh_a, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2, rp - 2u);
    CHECK(dl >= 8, "t13_nbr50_eof_len");
    CHECK_EQ(rd_le16(dec + 4), 50u, "t13_nbr50_eof_total");
    CHECK_EQ(rd_le16(dec + 6), 0u, "t13_nbr50_eof_cnt");

    /* 3c. REQ_TYPE_GET_OWNER_INFO (0x07) */
    wr_le32(req_pl, 0x33445566u);
    req_pl[4] = REQ_TYPE_GET_OWNER_INFO;
    en = mc_encrypt_then_mac(sh_a, t_pkt1 + PKT_OFF_PAYLOAD + 2, req_pl, 5u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2u + en));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t13_req_owner");
    rp = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    dl = mc_mac_then_decrypt(sh_a, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2, rp - 2u);
    CHECK(dl >= 4 + 29, "t13_req_owner_len");
    CHECK_MEM(dec + 4, "ommesh-fw 1\nRptrParity\nops@mesh", 31, "t13_req_owner_str");

    /* 3d. ANON_REQ_TYPE_REGIONS (0x01), OWNER (0x02), BASIC (0x03) — direct only */
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_ANON_REQ << 2) | MC_ROUTE_DIRECT;
    t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_r[NODE_OFF_PUB_KEY];
    memcpy(t_pkt1 + PKT_OFF_PAYLOAD + 1, t_node_a + NODE_OFF_PUB_KEY, 32u);

    /* REGIONS with 2-byte return path [0x51, 0x52] */
    wr_le32(req_pl, 0x44556677u);
    req_pl[4] = ANON_REQ_TYPE_REGIONS;
    req_pl[5] = 2u; req_pl[6] = 0x51u; req_pl[7] = 0x52u;
    en = mc_encrypt_then_mac(sh_a, t_pkt1 + PKT_OFF_PAYLOAD + 33, req_pl, 8u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(33u + en));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t13_anon_regions");
    CHECK_EQ(t_pkt2[PKT_OFF_PATH_LEN], 2u, "t13_anon_rpath_len");
    CHECK_EQ(t_pkt2[PKT_OFF_PATH + 0], 0x51u, "t13_anon_rpath0");
    CHECK_EQ(t_pkt2[PKT_OFF_PATH + 1], 0x52u, "t13_anon_rpath1");
    rp = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    dl = mc_mac_then_decrypt(sh_a, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2, rp - 2u);
    CHECK(dl >= 9, "t13_anon_reg_len");
    CHECK_EQ(rd_le32(dec), 0x44556677u, "t13_anon_reg_ts");
    CHECK_EQ(rd_le32(dec + 4), 1760000100u, "t13_anon_reg_rtc");
    CHECK_EQ(dec[8], '*', "t13_anon_reg_star");

    /* OWNER */
    req_pl[4] = ANON_REQ_TYPE_OWNER;
    req_pl[5] = 0u;
    en = mc_encrypt_then_mac(sh_a, t_pkt1 + PKT_OFF_PAYLOAD + 33, req_pl, 6u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(33u + en));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t13_anon_owner");
    rp = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    dl = mc_mac_then_decrypt(sh_a, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2, rp - 2u);
    CHECK_MEM(dec + 8, "RptrParity\nops@mesh", 19, "t13_anon_owner_str");

    /* BASIC: repeat off -> 0x80, repeat on -> 0x00 */
    wr_le16(t_node_r + NODE_OFF_FLAGS, 0u);
    req_pl[4] = ANON_REQ_TYPE_BASIC;
    en = mc_encrypt_then_mac(sh_a, t_pkt1 + PKT_OFF_PAYLOAD + 33, req_pl, 6u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(33u + en));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t13_anon_basic_off");
    rp = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    mc_mac_then_decrypt(sh_a, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2, rp - 2u);
    CHECK_EQ(dec[8], 0x80u, "t13_anon_basic_disfwd");

    wr_le16(t_node_r + NODE_OFF_FLAGS, 1u);
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t13_anon_basic_on");
    rp = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    mc_mac_then_decrypt(sh_a, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2, rp - 2u);
    CHECK_EQ(dec[8], 0x00u, "t13_anon_basic_enfwd");

    /* FLOOD route ANON_REQ_TYPE_BASIC must be rejected */
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_ANON_REQ << 2) | MC_ROUTE_FLOOD;
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 0u, "t13_anon_flood_rejected");

    t_pass("cmd_parity_and_remote_reqs");
}

/* ============================================================================
 * TEST 14: MCRS v2/v3 Wire Parity + Tri-ISA Power Saving
 * ============================================================================ */
static void test_14_mcrs_v2_v3_and_powersaving(void) {
    /* 1. RESP_DEVICE_INFO firmware_version ends with "-rs" (meshnet MCRS v2 gate) */
    u8 cmd[32];
    cmd[0] = CMD_DEVICE_QUERY;
    cmd[1] = 3;
    u32 dlen = send_cmd(t_node_a, cmd, 2);
    CHECK(dlen >= 83u && t_out[3] == RESP_CODE_DEVICE_INFO, "t14_dev_info");
    const char *fw = (const char *)(t_out + 3 + 60);
    u32 fwlen = 0;
    while (fwlen < 20u && fw[fwlen] != '\0') fwlen++;
    CHECK(fwlen >= 10u && memcmp(fw, "ommesh-fw ", 10u) == 0 &&
          !(fwlen >= 3u && fw[fwlen - 3] == '-' && fw[fwlen - 2] == 'r' && fw[fwlen - 1] == 's'),
          "t14_dev_info_fw_ver");

    /* 2. MCEP v4 SUB_INFO exposes versioned features (powersave:1 & peer_data:1) */
    cmd[0] = MCEP_OPCODE;
    cmd[1] = MCEP_SUB_INFO;
    u32 mlen = send_cmd(t_node_a, cmd, 2);
    CHECK(mlen >= 16u && t_out[3] == MCEP_OPCODE && t_out[4] == MCEP_SUB_INFO, "t14_mcep_info");
    CHECK_EQ(t_out[5], MCEP_VERSION, "t14_mcep_ver");
    {
        u32 vlen = t_out[3u + 9u];
        u32 foff = 3u + 10u + vlen;
        CHECK(foff < mlen, "t14_mcep_feat_hdr");
        u32 fcnt = t_out[foff];
        CHECK(foff + 1u + fcnt * 2u == mlen, "t14_mcep_feat_len");
        u8 ps_v = 0u, pd_v = 0u, tq_v = 0u;
        for (u32 fi = 0u; fi < fcnt; fi++) {
            u8 fid = t_out[foff + 1u + fi * 2u];
            u8 fver = t_out[foff + 2u + fi * 2u];
            if (fid == MCEP_FEAT_POWERSAVE) ps_v = fver;
            if (fid == MCEP_FEAT_PEER_DATA) pd_v = fver;
            if (fid == MCEP_FEAT_TX_QUEUE) tq_v = fver;
        }
        CHECK_EQ(ps_v, 1u, "t14_feat_powersave");
        CHECK_EQ(pd_v, 1u, "t14_feat_peer_data");
        CHECK_EQ(tq_v, 1u, "t14_feat_tx_queue");
    }

    /* 3. Duplicate TXT_TYPE_PEER_DATA suppresses PUSH_MCRS [0xE0,0x03], still sends 6B ACK */
    add_contact_cmd(t_node_a, t_node_b, MC_ADV_TYPE_CHAT, OUT_PATH_UNKNOWN);
    add_contact_cmd(t_node_b, t_node_a, MC_ADV_TYPE_CHAT, OUT_PATH_UNKNOWN);
    cmd[0] = MCEP_OPCODE; cmd[1] = MCEP_SUB_SEND_PEER_DATA; cmd[2] = 1;
    wr_le32(cmd + 3, 1760009999u);
    memcpy(cmd + 7, t_node_b + NODE_OFF_PUB_KEY, 6);
    cmd[13] = 0x34; cmd[14] = 0x12;
    memcpy(cmd + 15, "DUP!", 4);
    CHECK_EQ(send_cmd(t_node_a, cmd, 19), 14u, "t14_pd_send");
    memcpy(t_pkt1, g_comp_tx_pkt, PKT_STRUCT_SIZE);
    memset(t_pkt2, 0, PKT_STRUCT_SIZE);
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 5u, "t14_pd_first_push");
    CHECK_EQ(t_push[3], MCEP_PUSH_OPCODE, "t14_pd_first_op");
    CHECK_EQ(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN), 6u, "t14_pd_ack_6b");
    /* Replay exact same packet -> duplicate: no PUSH_MCRS (returns 0), still emits 6B ACK */
    memset(t_pkt2, 0, PKT_STRUCT_SIZE);
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 0u, "t14_pd_dup_no_push");
    CHECK_EQ(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN), 6u, "t14_pd_dup_still_acks");
    /* Drain the one queued frame */
    cmd[0] = MCEP_OPCODE; cmd[1] = MCEP_SUB_SYNC_PEER_DATA;
    CHECK(send_cmd(t_node_b, cmd, 2) >= 24u, "t14_pd_drain_1");
    CHECK_EQ(send_cmd(t_node_b, cmd, 2), 5u, "t14_pd_drain_empty");

    /* 4. Remote LoRa REQ_TYPE_MCRS SUB_INFO (Companion & Repeater): NO leading 0x70! */
    u8 sh_ab[32], sh_ar[32], sh_br[32], req_pl[16], dec[184];
    mc_ed25519_key_exchange(t_node_a + NODE_OFF_PRV_KEY, t_node_b + NODE_OFF_PUB_KEY, sh_ab);
    mc_ed25519_key_exchange(t_node_a + NODE_OFF_PRV_KEY, t_node_r + NODE_OFF_PUB_KEY, sh_ar);
    mc_ed25519_key_exchange(t_node_b + NODE_OFF_PRV_KEY, t_node_r + NODE_OFF_PUB_KEY, sh_br);

    /* 4a. Companion LoRa REQ_TYPE_MCRS SUB_INFO */
    wr_le32(req_pl, 0x55667788u);
    req_pl[4] = MCEP_OPCODE;
    req_pl[5] = MCEP_SUB_INFO;
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_REQ << 2) | MC_ROUTE_DIRECT;
    t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_b[NODE_OFF_PUB_KEY];
    t_pkt1[PKT_OFF_PAYLOAD + 1] = t_node_a[NODE_OFF_PUB_KEY];
    u32 en = mc_encrypt_then_mac(sh_ab, t_pkt1 + PKT_OFF_PAYLOAD + 2, req_pl, 6u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2u + en));
    memset(t_pkt2, 0, sizeof(t_pkt2));
    mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2);
    u32 rp = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    CHECK(rp > 16u, "t14_comp_lora_mcrs_reply");
    i32 dl = mc_mac_then_decrypt(sh_ab, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2, rp - 2u);
    CHECK(dl >= 17, "t14_comp_lora_mcrs_dlen");
    CHECK_EQ(rd_le32(dec), 0x55667788u, "t14_comp_lora_mcrs_tag");
    CHECK_EQ(dec[4], MCEP_SUB_INFO, "t14_comp_lora_mcrs_no_0x70");
    CHECK_EQ(dec[5], MCEP_VERSION, "t14_comp_lora_mcrs_ver");

    /* 4b. Repeater LoRa REQ_TYPE_MCRS SUB_INFO & SUB_ACL_PAGE (admin only, NO 0x70!) */
    g_rptr_admin_cnt = 0;
    memset(g_rptr_admin_acl, 0, 16u * 40u);
    CHECK_EQ(mc_repeater_acl_upsert(t_node_a + NODE_OFF_PUB_KEY, PERM_ACL_ADMIN, 100u), 1u, "t14_acl_a");
    CHECK_EQ(mc_repeater_acl_upsert(t_node_b + NODE_OFF_PUB_KEY, PERM_ACL_RO, 200u), 1u, "t14_acl_b");

    t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_r[NODE_OFF_PUB_KEY];
    t_pkt1[PKT_OFF_PAYLOAD + 1] = t_node_b[NODE_OFF_PUB_KEY]; /* RO client */
    en = mc_encrypt_then_mac(sh_br, t_pkt1 + PKT_OFF_PAYLOAD + 2, req_pl, 6u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2u + en));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t14_rptr_sub_info_ro");
    rp = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    dl = mc_mac_then_decrypt(sh_br, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2, rp - 2u);
    CHECK(dl >= 17, "t14_rptr_sub_info_dlen");
    CHECK_EQ(dec[4], MCEP_SUB_INFO, "t14_rptr_sub_info_no_0x70");
    CHECK_EQ(dec[5], MCEP_VERSION, "t14_rptr_sub_info_ver");

    /* SUB_ACL_PAGE: RO client silently rejected */
    req_pl[5] = MCEP_SUB_ACL_PAGE;
    req_pl[6] = 0u;
    en = mc_encrypt_then_mac(sh_br, t_pkt1 + PKT_OFF_PAYLOAD + 2, req_pl, 7u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2u + en));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 0u, "t14_rptr_acl_page_ro_denied");

    /* SUB_ACL_PAGE: Admin succeeds with NO leading 0x70 */
    t_pkt1[PKT_OFF_PAYLOAD + 1] = t_node_a[NODE_OFF_PUB_KEY];
    en = mc_encrypt_then_mac(sh_ar, t_pkt1 + PKT_OFF_PAYLOAD + 2, req_pl, 7u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2u + en));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t14_rptr_acl_page_admin");
    rp = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    dl = mc_mac_then_decrypt(sh_ar, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2, rp - 2u);
    CHECK(dl >= 7 + 14, "t14_rptr_acl_page_dlen");
    CHECK_EQ(dec[4], MCEP_SUB_ACL_PAGE, "t14_rptr_acl_page_no_0x70");
    CHECK_EQ(dec[5], 2u, "t14_rptr_acl_total");
    CHECK_EQ(dec[6], 2u, "t14_rptr_acl_returned");
    CHECK_MEM(dec + 7, t_node_a + NODE_OFF_PUB_KEY, 6, "t14_rptr_acl_row0");
    CHECK_EQ(dec[13], PERM_ACL_ADMIN, "t14_rptr_acl_perm0");

    /* Unknown MCRS subcmd -> silent drop */
    req_pl[5] = 0x7Fu;
    en = mc_encrypt_then_mac(sh_ar, t_pkt1 + PKT_OFF_PAYLOAD + 2, req_pl, 6u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2u + en));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 0u, "t14_rptr_mcrs_unk_silent");

    /* 5. Tri-ISA Power Saving CLI, Guards, Stats & Companion CLI (66) */
    mc_powersave_init(0u);
    wr_le16(t_node_r + NODE_OFF_FLAGS, 1u); /* repeat on, powersaving off */
    wr_le32(t_node_r + NODE_OFF_UPTIME_MS, 0u);

    u32 n = mc_repeater_cli(t_node_r, (const u8 *)"powersaving", 11u, t_out, 160u);
    CHECK_EQ(n, 3u, "t14_ps_def_len");
    CHECK_MEM(t_out, "off", 3, "t14_ps_def_off");

    n = mc_repeater_cli(t_node_r, (const u8 *)"powersaving stats", 17u, t_out, 160u);
    CHECK_EQ(n, 14u, "t14_ps_nosleep_len");
    CHECK_MEM(t_out, "> no sleep yet", 14, "t14_ps_nosleep");

    /* Board not supported guard */
    g_ps_state[PS_OFF_SUPPORTED] = 0u;
    n = mc_repeater_cli(t_node_r, (const u8 *)"powersaving on", 14u, t_out, 160u);
    CHECK_MEM(t_out, "Board not supported", 19, "t14_ps_board_unsup");
    CHECK((rd_le16(t_node_r + NODE_OFF_FLAGS) & NODE_FLAG_POWERSAVING) == 0u, "t14_ps_unsup_flag");
    g_ps_state[PS_OFF_SUPPORTED] = 1u;

    /* Bridge active guard */
    g_ps_state[PS_OFF_BRIDGE_ACTIVE] = 1u;
    n = mc_repeater_cli(t_node_r, (const u8 *)"powersaving on", 14u, t_out, 160u);
    CHECK_MEM(t_out, "Bridge not supported", 20, "t14_ps_bridge_unsup");
    g_ps_state[PS_OFF_BRIDGE_ACTIVE] = 0u;

    /* Normal enable + stats accounting + UI sleep_pct sync */
    n = mc_repeater_cli(t_node_r, (const u8 *)"powersaving on", 14u, t_out, 160u);
    CHECK_MEM(t_out, "on - After 2 minutes", 20, "t14_ps_on_msg");
    CHECK((rd_le16(t_node_r + NODE_OFF_FLAGS) & NODE_FLAG_POWERSAVING) != 0u, "t14_ps_on_flag");
    CHECK_EQ(g_ps_state[PS_OFF_PREFS_DIRTY], 1u, "t14_ps_dirty");

    mc_powersave_record(30000u, 60000u);
    CHECK_EQ(g_ui_sleep_pct, 50u, "t14_ps_ui_pct");
    wr_le32(t_node_r + NODE_OFF_UPTIME_MS, 60000u);
    n = mc_repeater_cli(t_node_r, (const u8 *)"powersaving stats", 17u, t_out, 160u);
    CHECK_MEM(t_out, "> asleep 50% of 1 min (1 sleeps)", 32, "t14_ps_stats_fmt");

    n = mc_repeater_cli(t_node_r, (const u8 *)"powersaving off", 15u, t_out, 160u);
    CHECK_MEM(t_out, "off", 3, "t14_ps_off_msg");
    CHECK((rd_le16(t_node_r + NODE_OFF_FLAGS) & NODE_FLAG_POWERSAVING) == 0u, "t14_ps_off_flag");

    /* Companion CMD_RUN_CLI_COMMAND (66) -> powersaving on / query / off */
    u8 cres[128];
    n = run_comp_cli(t_node_a, "powersaving on", cres, sizeof(cres));
    CHECK_MEM(cres, "on - After 2 minutes", 20, "t14_comp_ps_on");
    n = run_comp_cli(t_node_a, "powersaving", cres, sizeof(cres));
    CHECK_MEM(cres, "on", 2, "t14_comp_ps_q");
    n = run_comp_cli(t_node_a, "powersaving off", cres, sizeof(cres));
    CHECK_MEM(cres, "off", 3, "t14_comp_ps_off");

    t_pass("mcrs_v2_v3_and_powersaving");
}

static void test_15_repeater_path_hash_mode(void) {
    ALIGN4 u8 pkt[PKT_STRUCT_SIZE];
    u32 n = mc_repeater_cli(t_node_r, (const u8 *)"get path.hash.mode", 18u, t_out, 160u);
    CHECK_EQ(n, 3u, "t15_phm_def_len");
    CHECK_MEM(t_out, "> 0", 3, "t15_phm_def_0");

    /* Reject invalid values */
    n = mc_repeater_cli(t_node_r, (const u8 *)"set path.hash.mode 3", 20u, t_out, 160u);
    CHECK_MEM(t_out, "Error, must be 0,1, or 2", 24, "t15_phm_err3");

    /* Set 2-byte mode (1) -> advert carries path_len = 0x40 (hash_mode=1, hops=0) */
    n = mc_repeater_cli(t_node_r, (const u8 *)"set path.hash.mode 1", 20u, t_out, 160u);
    CHECK_EQ(n, 2u, "t15_phm_set1_len");
    CHECK_MEM(t_out, "OK", 2, "t15_phm_set1_ok");

    n = mc_repeater_cli(t_node_r, (const u8 *)"get path.hash.mode", 18u, t_out, 160u);
    CHECK_MEM(t_out, "> 1", 3, "t15_phm_get1");

    memset(pkt, 0, sizeof(pkt));
    CHECK_EQ(mc_advert_build_packet(t_node_r, pkt), 1u, "t15_adv_build_m1");
    CHECK_EQ(pkt[PKT_OFF_PATH_LEN], 0x40u, "t15_adv_plen_2byte");

    /* Verify flood remote-admin reply (LOGIN) also uses repeater's 2-byte hash_mode (0x40) */
    {
        ALIGN4 u8 req_pkt[PKT_STRUCT_SIZE];
        ALIGN4 u8 rep_pkt[PKT_STRUCT_SIZE];
        ALIGN4 u8 ack_pkt[PKT_STRUCT_SIZE];
        u8 secret[32], plain[16];
        memset(req_pkt, 0, sizeof(req_pkt));
        memset(rep_pkt, 0, sizeof(rep_pkt));
        memset(ack_pkt, 0, sizeof(ack_pkt));
        mc_ed25519_key_exchange(t_node_a + NODE_OFF_PRV_KEY, t_node_r + NODE_OFF_PUB_KEY, secret);
        wr_le32(plain, rd_le32(t_node_r + NODE_OFF_RTC_SEC) + 100u);
        memcpy(plain + 4, t_node_r + NODE_OFF_ADMIN_PASS, 8u);
        req_pkt[PKT_OFF_HEADER]   = (u8)((MC_PT_ANON_REQ << MC_PH_TYPE_SHIFT) | MC_ROUTE_FLOOD);
        req_pkt[PKT_OFF_PATH_LEN] = 0x41u; /* 1 hop in 2B mode */
        req_pkt[PKT_OFF_PAYLOAD]  = t_node_r[NODE_OFF_PUB_KEY];
        memcpy(req_pkt + PKT_OFF_PAYLOAD + 1u, t_node_a + NODE_OFF_PUB_KEY, 32u);
        u32 elen = mc_encrypt_then_mac(secret, req_pkt + PKT_OFF_PAYLOAD + 33u, plain, 12u);
        wr_le16(req_pkt + PKT_OFF_PAYLOAD_LEN, (u16)(elen + 33u));
        CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, req_pkt, rep_pkt, ack_pkt), 1u, "t15_login_flood_ok");
        CHECK_EQ(rep_pkt[PKT_OFF_HEADER] & MC_PH_ROUTE_MASK, MC_ROUTE_FLOOD, "t15_login_reply_flood");
        CHECK_EQ(rep_pkt[PKT_OFF_PATH_LEN], 0x40u, "t15_login_reply_2byte_hm");
    }

    /* Set 3-byte mode (2) -> advert carries path_len = 0x80 */
    n = mc_repeater_cli(t_node_r, (const u8 *)"set path.hash.mode 2", 20u, t_out, 160u);
    CHECK_MEM(t_out, "OK", 2, "t15_phm_set2_ok");
    CHECK_EQ(mc_advert_build_packet(t_node_r, pkt), 1u, "t15_adv_build_m2");
    CHECK_EQ(pkt[PKT_OFF_PATH_LEN], 0x80u, "t15_adv_plen_3byte");

    /* Restore default 0 */
    mc_repeater_cli(t_node_r, (const u8 *)"set path.hash.mode 0", 20u, t_out, 160u);
    CHECK_EQ(mc_advert_build_packet(t_node_r, pkt), 1u, "t15_adv_build_m0");
    CHECK_EQ(pkt[PKT_OFF_PATH_LEN], 0x00u, "t15_adv_plen_1byte");

    /* Companion CMD_RUN_CLI_COMMAND (66) parity: get/set path.hash.mode 0|1|2 */
    u8 cres[64];
    n = run_comp_cli(t_node_a, "get path.hash.mode", cres, sizeof(cres));
    CHECK_MEM(cres, "> 0", 3, "t15_comp_phm_def0");
    n = run_comp_cli(t_node_a, "set path.hash.mode 3", cres, sizeof(cres));
    CHECK_MEM(cres, "Error, must be 0,1, or 2", 24, "t15_comp_phm_err3");
    n = run_comp_cli(t_node_a, "set path.hash.mode 1", cres, sizeof(cres));
    CHECK_MEM(cres, "OK", 2, "t15_comp_phm_set1");
    n = run_comp_cli(t_node_a, "get path.hash.mode", cres, sizeof(cres));
    CHECK_MEM(cres, "> 1", 3, "t15_comp_phm_get1");
    CHECK_EQ(mc_advert_build_packet(t_node_a, pkt), 1u, "t15_comp_adv_m1");
    CHECK_EQ(pkt[PKT_OFF_PATH_LEN], 0x40u, "t15_comp_adv_plen_2b");
    run_comp_cli(t_node_a, "set path.hash.mode 0", cres, sizeof(cres));

    t_pass("repeater_path_hash_mode_and_advert");
}

/* ============================================================================
 * TEST 16: Autonomous Mesh LoRa Firmware Distribution (fwshare + fwpull)
 *   A. Companion (t_node_a) pulls Ed25519-signed .mcfd delta from Repeater (t_node_r) over LoRa 0x1C/0x1D
 *   B. Repeater (t_node_b) pulls Ed25519-signed .mcfd delta from Repeater (t_node_r) over LoRa 0x1C/0x1D
 *   C. Tampered Ed25519 signature rejected before patch install
 * ============================================================================ */
typedef struct {
    i32  (*read)(void *ctx, u32 addr, u8 *buf, u32 len);
    i32  (*write)(void *ctx, u32 addr, const u8 *buf, u32 len);
    i32  (*erase)(void *ctx, u32 addr, u32 len);
    void *ctx;
} T16FlashOps;

typedef struct {
    const u8 *roots; u32 roots_count;
    const u8 *owners; u32 owners_count;
    u8 board; u8 role; u16 _pad; u32 min_counter;
} T16RelPolicy;

typedef struct {
    u8 board; u8 role; u8 channel; u8 fresh;
    u32 counter; u32 base_len;
    u8 base_sha8[8]; u8 owner8[8]; u32 max_file;
} T16FwQuery;

typedef struct {
    T16FwQuery query;
    u32 slot; u32 flash_addr; u32 slot_cap;
    char server[64];
} T16FwFetchJob;

static ALIGN4 u8 t16_fwcache[8192];
static ALIGN4 u8 t16_running[128];
static u32       t16_activated_sz;

#define T16_FL_OK  0
#define T16_FL_ERR -1
static i32 t16_fl_read(void *ctx, u32 addr, u8 *buf, u32 len) {
    (void)ctx;
    if (addr + len > sizeof(t16_fwcache)) return T16_FL_ERR;
    memcpy(buf, t16_fwcache + addr, len);
    return T16_FL_OK;
}
static i32 t16_fl_write(void *ctx, u32 addr, const u8 *buf, u32 len) {
    (void)ctx;
    if (addr + len > sizeof(t16_fwcache)) return T16_FL_ERR;
    memcpy(t16_fwcache + addr, buf, len);
    return T16_FL_OK;
}
static i32 t16_fl_erase(void *ctx, u32 addr, u32 len) {
    (void)ctx;
    if (addr + len > sizeof(t16_fwcache)) return T16_FL_ERR;
    memset(t16_fwcache + addr, 0xFF, len);
    return T16_FL_OK;
}
static const T16FlashOps t16_fl_ops = { t16_fl_read, t16_fl_write, t16_fl_erase, 0 };

static u32 t16_rcap(void *ctx) { (void)ctx; return sizeof(t16_running); }
static u32 t16_rread(void *ctx, u32 off, u8 *buf, u32 len) {
    (void)ctx;
    if (off + len > sizeof(t16_running)) return 0u;
    memcpy(buf, t16_running + off, len);
    return 1u;
}
static u32 t16_act(void *ctx, u32 sz, u32 allow_no_rb) {
    (void)ctx; (void)allow_no_rb;
    t16_activated_sz = sz;
    return OTA_ERR_OK;
}
static u32 t16_stage_writes, t16_fail_write;
static u32 t16_ota_write(void *ctx, u32 off, const u8 *buf, u32 len) {
    t16_stage_writes++;
    if (t16_fail_write) return 0u;
    return m_ota_write(ctx, off, buf, len);
}
static const OtaVt t16_ota_vt = {
    m_ota_cap, m_ota_erase, t16_ota_write, m_ota_read, t16_act, t16_rcap, t16_rread,
    0u, 0x0009u, 0u, 0
};

static u32 t16_build_mcfd(u8 *out, u8 board, u8 role, u32 ctr,
                          const u8 *old_img, const u8 *new_img, u32 img_len,
                          const u8 *prv64, const u8 *pub32, const char *ver) {
    u8 new_sha[32], old_sha[32], sig[64];
    mc_sha256(new_img, img_len, new_sha);
    mc_sha256(old_img, img_len, old_sha);

    /* 1. Signed MCFW envelope */
    u32 vlen = (u32)strlen(ver);
    u32 pos = 0u;
    memcpy(out + pos, "MCFW", 4); pos += 4u;
    out[pos++] = 1u; /* format_ver */
    out[pos++] = board;
    out[pos++] = role;
    out[pos++] = 0u; /* stable */
    wr_le32(out + pos, ctr); pos += 4u;
    wr_le32(out + pos, img_len); pos += 4u;
    memcpy(out + pos, new_sha, 32u); pos += 32u;
    wr_le32(out + pos, 1735689600u); pos += 4u;
    out[pos++] = (u8)vlen;
    memcpy(out + pos, ver, vlen); pos += vlen;
    u32 mlen = pos;
    out[pos++] = 1u; /* 1 root sig */
    memcpy(out + pos, pub32, 32u); pos += 32u;
    u8 smsg[96];
    memcpy(smsg, "MCFW-SIG", 8u);
    memcpy(smsg + 8u, out, mlen);
    mc_ed25519_sign(prv64, pub32, smsg, 8u + mlen, sig);
    memcpy(out + pos, sig, 64u); pos += 64u;

    /* 2. Delta header: base_len + base_sha256 */
    wr_le32(out + pos, img_len); pos += 4u;
    memcpy(out + pos, old_sha, 32u); pos += 32u;

    /* 3. Stored-zlib MeshCore interleaved delta stream (1 ctrl triple: mix=img_len, copy=0, seek=0) */
    u8 raw_bs[24 + 128];
    memset(raw_bs, 0, sizeof(raw_bs));
    wr_le32(raw_bs + 0u, img_len);   /* mix_len (LE64) */
    for (u32 i = 0; i < img_len; i++) {
        raw_bs[24u + i] = (u8)(new_img[i] - old_img[i]);
    }
    u32 raw_len = 24u + img_len;
    out[pos++] = 0x78u; out[pos++] = 0x01u;
    out[pos++] = 0x01u;
    wr_le16(out + pos, (u16)raw_len); pos += 2u;
    wr_le16(out + pos, (u16)(~raw_len)); pos += 2u;
    memcpy(out + pos, raw_bs, raw_len); pos += raw_len;
    wr_be32(out + pos, mc_adler32(1u, raw_bs, raw_len)); pos += 4u;
    return pos;
}

enum { T16_BAD_SIGNATURE, T16_MANUAL, T16_RESUME, T16_AUTO_OFF, T16_MANUAL_OFF, T16_FLASH_FAIL };

static void t16_run_lora_pull(u8 *client_node, u8 is_rptr, u8 board, u8 role,
                              const u8 *root_fp, const u8 *mcfd, u32 mcfd_len,
                              u32 scenario) {
    memset(t_ota_sess, 0, sizeof(t_ota_sess));
    memset(t_ota_slot, 0xFF, sizeof(t_ota_slot));
    t16_activated_sz = 0u;
    t16_stage_writes = 0u;
    t16_fail_write = scenario == T16_FLASH_FAIL;
    g_ui_ota_prompt_en = is_rptr ? 0u : 1u; /* Companion has display push-OTA prompt enabled */
    g_ui_ota_decision  = 0u;

    u8 root_cmd[76];
    static const char hex[] = "0123456789abcdef";
    memcpy(root_cmd, "set fw.root ", 12u);
    for (u32 k = 0u; k < 32u; k++) {
        root_cmd[12u + k * 2u] = hex[root_fp[k] >> 4];
        root_cmd[13u + k * 2u] = hex[root_fp[k] & 15u];
    }
    mc_repeater_cli(client_node, root_cmd, sizeof(root_cmd), t_out, 64u);
    CHECK(memcmp(t_out, "OK", 2u) == 0, "t16_root_cli");
    mc_ota_init(t_ota_sess, &t16_ota_vt, t_ota_slot);
    static T16RelPolicy pol;
    pol.roots = root_fp; pol.roots_count = 1u;
    pol.owners = 0; pol.owners_count = 0u;
    pol.board = board; pol.role = role; pol._pad = 0u; pol.min_counter = 300u;
    mc_ota_set_policy(t_ota_sess, &pol, board, role, 300u);

    /* Ensure repeater serves firmware over LoRa 0x1C/0x1D */
    mc_repeater_cli(t_node_r, (const u8 *)"set fw.serve on", 15u, t_out, 64u);
    mc_repeater_cli(t_node_r, (const u8 *)"set fw.auto install", 19u, t_out, 64u);
    wr_le16(client_node + NODE_OFF_FLAGS, (u16)(rd_le16(client_node + NODE_OFF_FLAGS) & ~0x0200u));

    /* Init Repeater's FlashFwStore (online) and reset client's fwpull */
    memset(t16_fwcache, 0xFF, sizeof(t16_fwcache));
    mc_fwstore_init(&t16_fl_ops, 0u, 4096u, 2u);

    u32 now_ms = 10000u;
    mc_fwstore_sync(0u, "nw.ommesh.ru", 10u); /* client has no Wi-Fi -> forces LoRa 0x1C/0x1D */
    wr_le32(client_node + NODE_OFF_UPTIME_MS, now_ms);
    mc_fwpull_init(now_ms, is_rptr);
    if (scenario <= T16_MANUAL || scenario == T16_FLASH_FAIL || scenario == T16_MANUAL_OFF) {
        mc_repeater_cli(client_node, (const u8 *)"fw update", 9u, t_out, 64u);
        CHECK(memcmp(t_out, "OK", 2u) == 0, "t16_update_cli");
    } else {
        now_ms += 600000u; /* first scheduled background check */
    }

    /* Simulate LoRa exchange + repeater background HTTP fetch into FlashFwStore */
    u32 fetched = 0u, lora_pkts = 0u, action_sent = 0u, pauses = 0u;
    u32 paused = 0u;
    for (u32 step = 0u; step < 180u; step++) {
        now_ms += (scenario == T16_RESUME && t16_stage_writes && pauses < 2u) ? 30000u : 3000u;
        wr_le32(t_node_r + NODE_OFF_UPTIME_MS, now_ms);
        wr_le32(client_node + NODE_OFF_UPTIME_MS, now_ms);

        /* Repeater's simulated Wi-Fi HTTP fetch completes any pending job */
        mc_fwstore_sync(1u, "nw.ommesh.ru", t_udivmod(now_ms, 1000u, 0));
        T16FwFetchJob job;
        if (!fetched && mc_fwstore_take_pending_fetch(&job)) {
            memcpy(t16_fwcache + job.flash_addr, mcfd, mcfd_len);
            /* A server with a pinned root refuses to offer a badly signed release. One without a
             * root does offer it, and then the client has to notice. */
            extern void *g_ota_active_sess;
            void *sess = g_ota_active_sess;
            if (scenario == T16_BAD_SIGNATURE) {
                CHECK_EQ(mc_fwstore_complete_fetch(&job, mcfd_len, t_udivmod(now_ms, 1000u, 0)), 0u,
                         "t16_bad_signature_not_served");
                g_ota_active_sess = 0;
            }
            CHECK_EQ(mc_fwstore_complete_fetch(&job, mcfd_len, t_udivmod(now_ms, 1000u, 0)), 1u, "t16_cached");
            g_ota_active_sess = sess;
            fetched = 1u;
        }

        /* Client polls offline (no local Wi-Fi store -> emits LoRa ANON_REQ 0x1C/0x1D) */
        mc_fwstore_sync(0u, "nw.ommesh.ru", t_udivmod(now_ms, 1000u, 0));
        if (mc_fwpull_poll(client_node, t_ota_sess, now_ms, t_pkt1)) {
            lora_pkts++;
            if (scenario == T16_RESUME && t16_stage_writes && pauses < 2u) {
                paused = 0u;
                continue;
            }
            /* Serving repeater is online and answers 0x1C/0x1D */
            mc_fwstore_sync(1u, "nw.ommesh.ru", t_udivmod(now_ms, 1000u, 0));
            if (mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0)) {
                mc_fwstore_sync(0u, "nw.ommesh.ru", t_udivmod(now_ms, 1000u, 0));
                mc_fwpull_rx_response(client_node, t_ota_sess, t_pkt2, now_ms + 250u);
            }
        }
        u8 ss[80];
        u32 sl = mc_fwpull_format_status(ss, sizeof(ss));
        if (scenario == T16_RESUME && !paused && sl >= 7u && memcmp(ss, "paused ", 7u) == 0) {
            paused = 1u;
            pauses++;
        }
        if (!action_sent && ((scenario == T16_RESUME && t16_stage_writes) ||
             ((scenario == T16_AUTO_OFF || scenario == T16_MANUAL_OFF) &&
              sl >= 11u && memcmp(ss, "installing ", 11u) == 0))) {
            const char *cmd = scenario == T16_RESUME ? "fw check" : "set fw.auto off";
            u32 n = mc_repeater_cli(client_node, (const u8 *)cmd, (u32)strlen(cmd), t_out, 64u);
            CHECK(n >= 2u && memcmp(t_out, "OK", 2u) == 0, "t16_intervening_cli_ok");
            action_sent = 1u;
        }
        if (t16_activated_sz != 0u || (scenario == T16_FLASH_FAIL && t16_stage_writes)) break;
    }

    CHECK(lora_pkts >= 4u, "t16_lora_pkts_exchanged");
    if (scenario == T16_RESUME || scenario == T16_AUTO_OFF) {
        CHECK_EQ(action_sent, 1u, "t16_manual_intervention");
        CHECK_EQ(mc_fwpull_is_ready(), 1u, "t16_stays_ready");
        CHECK_EQ(t16_activated_sz, 0u, "t16_no_auto_activation");
        CHECK((rd_le16(client_node + NODE_OFF_FLAGS) & 0x0200u) == 0u, "t16_no_auto_reboot");
        if (scenario == T16_RESUME) {
            CHECK_EQ(pauses, 2u, "t16_partial_then_query_timeout");
            CHECK_EQ(t16_stage_writes, 2u, "t16_resume_does_not_rewrite_first_chunk");
        }
    } else if (scenario == T16_FLASH_FAIL) {
        u8 ss[64];
        u32 sl = mc_fwpull_format_status(ss, sizeof(ss));
        CHECK_EQ(t16_stage_writes, 1u, "t16_flash_failure_detected_on_first_chunk");
        CHECK(sl >= 18u && memcmp(ss, "flash write failed", 18u) == 0, "t16_flash_error_reported");
        CHECK_EQ(t16_activated_sz, 0u, "t16_flash_error_no_activation");
    } else if (scenario == T16_MANUAL || scenario == T16_MANUAL_OFF) {
        CHECK_EQ(t16_activated_sz, 128u, "t16_activated_128");
        CHECK((rd_le16(client_node + NODE_OFF_FLAGS) & 0x0200u) != 0u, "t16_reboot_flag");
    } else {
        CHECK_EQ(t16_activated_sz, 0u, "t16_tamper_not_activated");
        u8 stbuf[64];
        u32 sl = mc_fwpull_format_status(stbuf, sizeof(stbuf) - 1u);
        CHECK(sl >= 15u && memcmp(stbuf, "release refused", 15u) == 0, "t16_tamper_refused_status");
    }
}

static void test_16_mesh_lora_fwpull_end_to_end(void) {
    u8 root_prv[64], root_pub[32], root_fp[32];
    mc_ed25519_from_seed(SEED_R, root_prv, root_pub);
    mc_sha256(root_pub, 32u, root_fp);

    /* Valid 128B ESP32-S3 old & new images (24B hdr + 8B seg_hdr + 48B seg = 80 -> padded 96 + 32B sha = 128) */
    ALIGN4 u8 new_img[128];
    memset(t16_running, 0, sizeof(t16_running));
    t16_running[0] = 0xE9u; t16_running[1] = 1u;
    t16_running[12] = 0x09u; t16_running[13] = 0x00u;
    t16_running[23] = 1u;
    wr_le32(t16_running + 28u, 48u); /* seg_len = 48 -> aligned 96 + 32 = 128 */
    for (u32 i = 0; i < 48u; i++) t16_running[32u + i] = (u8)(0x10u + i);
    mc_sha256(t16_running, 96u, t16_running + 96u);

    memcpy(new_img, t16_running, 128u);
    new_img[40] ^= 0x55u;
    new_img[60] ^= 0xAAu;
    mc_sha256(new_img, 96u, new_img + 96u);

    /* Ensure t_node_a (Companion) has t_node_r (Repeater) as 0-hop contact */
    add_contact_cmd(t_node_a, t_node_r, MC_ADV_TYPE_REPEATER, 0u);

    /* Ensure t_node_b (Repeater) has t_node_r (Repeater) as 0-hop neighbor */
    memset(t_node_b + NODE_OFF_NEIGHBORS, 0, NEIGHBOR_STRIDE);
    memcpy(t_node_b + NODE_OFF_NEIGHBORS + 0u, t_node_r + NODE_OFF_PUB_KEY, 32u);
    t_node_b[NODE_OFF_NEIGHBORS + 36u] = 20u; /* snr */
    t_node_b[NODE_OFF_NEIGHBORS + 38u] = 0u;  /* hops = 0 */
    t_node_b[NODE_OFF_NEIGHBORS + 39u] = MC_ADV_TYPE_REPEATER; /* flags */
    t_node_b[NODE_OFF_NEIGHBOR_COUNT]  = 1u;

    /* Subtest A: Companion (board=10, role=2) <- Repeater over LoRa 0x1C/0x1D */
    u8 mcfd[600];
    u32 mcfd_len = t16_build_mcfd(mcfd, 10u, 2u, 301u, t16_running, new_img, 128u,
                                  root_prv, root_pub, "1-rs-301");
    t16_run_lora_pull(t_node_a, 0u, 10u, 2u, root_fp, mcfd, mcfd_len, T16_MANUAL);
    CHECK_MEM(t_ota_slot, new_img, 128u, "t16_comp_flash_matches_new");

    for (u32 scenario = T16_RESUME; scenario <= T16_FLASH_FAIL; scenario++) {
        t16_run_lora_pull(t_node_a, 0u, 10u, 2u, root_fp, mcfd, mcfd_len, scenario);
    }

    /* Subtest B: Repeater (board=10, role=1) <- Repeater over LoRa 0x1C/0x1D */
    mcfd_len = t16_build_mcfd(mcfd, 10u, 1u, 301u, t16_running, new_img, 128u,
                              root_prv, root_pub, "1-rs-301");
    t16_run_lora_pull(t_node_b, 1u, 10u, 1u, root_fp, mcfd, mcfd_len, T16_MANUAL);
    CHECK_MEM(t_ota_slot, new_img, 128u, "t16_rptr_flash_matches_new");

    /* Subtest C: Tampered Ed25519 signature rejected before install */
    mcfd_len = t16_build_mcfd(mcfd, 10u, 2u, 301u, t16_running, new_img, 128u,
                              root_prv, root_pub, "1-rs-301");
    mcfd[120] ^= 0x01u;
    t16_run_lora_pull(t_node_a, 0u, 10u, 2u, root_fp, mcfd, mcfd_len, T16_BAD_SIGNATURE);

    /* Subtest D: Calm UX invariants:
     *   D1. `fw check` under `fw.auto=install` downloads to READY and NEVER auto-reboots
     *   D2. `fw install` replies BEFORE activating/rebooting, then commits after 1.5s grace
     *   D3. `fw cancel` clears active/ready task cleanly
     *   D4. Wi-Fi self-fetch error shows `wifi error: timeout` (not `no repeater heard` or `serve:`)
     *   D5. Boot outcome status (`trial`, `updated`, `ROLLED BACK`) */
    {
        extern void mc_fwpull_set_boot_outcome(u8 outcome, u8 has_rollback);
        extern u32  mc_fwpull_install_now(void *node, void *ota_sess, u8 *resp, u32 cap);
        extern u32  mc_fwpull_cancel(void *ota_sess, u8 *resp, u32 cap);
        extern void mc_fwstore_record_fail(const void *job, u32 now_sec, const char *err);

        /* D5: Boot outcomes */
        mc_fwpull_init(1000u, 1u);
        mc_fwpull_set_boot_outcome(1u, 1u); /* TRIAL */
        u8 stbuf[128];
        u32 sl = mc_fwpull_format_status(stbuf, sizeof(stbuf) - 1u);
        CHECK(sl >= 5u && memcmp(stbuf, "trial", 5u) == 0, "t16d_boot_trial");
        mc_fwpull_set_boot_outcome(2u, 1u); /* UPDATED */
        sl = mc_fwpull_format_status(stbuf, sizeof(stbuf) - 1u);
        CHECK(sl >= 7u && memcmp(stbuf, "updated", 7u) == 0, "t16d_boot_updated");
        mc_fwpull_set_boot_outcome(3u, 1u); /* ROLLED BACK */
        sl = mc_fwpull_format_status(stbuf, sizeof(stbuf) - 1u);
        CHECK(sl >= 11u && memcmp(stbuf, "ROLLED BACK", 11u) == 0, "t16d_boot_rollback");
        mc_fwpull_set_boot_outcome(0u, 1u);

        /* D1 + D2: `fw check` with `fw.auto=install` stops in READY (no reboot!), then deferred `fw install` */
        mcfd_len = t16_build_mcfd(mcfd, 10u, 1u, 301u, t16_running, new_img, 128u,
                                  root_prv, root_pub, "D306");
        memset(t_ota_sess, 0, sizeof(t_ota_sess));
        memset(t_ota_slot, 0xFF, sizeof(t_ota_slot));
        t16_activated_sz = 0u;
        mc_ota_init(t_ota_sess, &t16_ota_vt, t_ota_slot);
        static T16RelPolicy pol_d;
        pol_d.roots = root_fp; pol_d.roots_count = 1u;
        pol_d.owners = 0; pol_d.owners_count = 0u;
        pol_d.board = 10u; pol_d.role = 1u; pol_d._pad = 0u; pol_d.min_counter = 300u;
        mc_ota_set_policy(t_ota_sess, &pol_d, 10u, 1u, 300u);

        mc_repeater_cli(t_node_b, (const u8 *)"set fw.auto install", 19u, t_out, 128u);
        wr_le16(t_node_b + NODE_OFF_FLAGS, (u16)(rd_le16(t_node_b + NODE_OFF_FLAGS) & ~0x0200u));
        memset(t16_fwcache, 0xFF, sizeof(t16_fwcache));
        mc_fwstore_init(&t16_fl_ops, 0u, 4096u, 2u);
        mc_fwstore_sync(1u, "nw.ommesh.ru", 10u);

        u32 now_ms = 10000u;
        wr_le32(t_node_b + NODE_OFF_UPTIME_MS, now_ms);
        mc_fwpull_init(now_ms, 1u);
        /* Trigger CHECK (install_after=0) while fw.auto=install */
        CHECK_EQ(mc_fwpull_trigger(t_node_b, t_ota_sess, now_ms, 0u), 1u, "t16d_check_trigger");
        u32 fetched = 0u;
        for (u32 step = 0u; step < 30u; step++) {
            now_ms += 100u;
            wr_le32(t_node_b + NODE_OFF_UPTIME_MS, now_ms);
            mc_fwpull_poll(t_node_b, t_ota_sess, now_ms, t_pkt1);
            T16FwFetchJob job;
            if (!fetched && mc_fwstore_take_pending_fetch(&job)) {
                memcpy(t16_fwcache + job.flash_addr, mcfd, mcfd_len);
                mc_fwstore_complete_fetch(&job, mcfd_len, t_udivmod(now_ms, 1000u, 0));
                fetched = 1u;
            }
        }
        /* Must NOT have activated or set reboot flag! Must be READY with "ready: D306", 100% progress, and OTA_UI_PROMPT */
        CHECK_EQ(t16_activated_sz, 0u, "t16d_check_no_auto_activate");
        CHECK_EQ((rd_le16(t_node_b + NODE_OFF_FLAGS) & 0x0200u), 0u, "t16d_check_no_auto_reboot");
        CHECK_EQ(mc_fwpull_is_ready(), 1u, "t16d_check_is_ready");
        CHECK_EQ(g_ui_ota_done, mcfd_len, "t16d_check_progress_100");
        CHECK_EQ(g_ui_ota_total, mcfd_len, "t16d_check_total_full");
        CHECK_EQ(g_ui_ota_state, OTA_UI_PROMPT, "t16d_check_ui_prompt");
        CHECK_EQ(g_ui_ota_decision, OTA_DECISION_NONE, "t16d_check_ui_dec_none");
        sl = mc_fwpull_format_status(stbuf, sizeof(stbuf) - 1u);
        CHECK(sl >= 11u && memcmp(stbuf, "ready: D306", 11u) == 0, "t16d_check_ready_status");

        /* D1b: Dismissing UI prompt (click -> REJECT) clears overlay but keeps update staged,
         * and Accepting from UI prompt (hold -> ACCEPT) installs even when fw.auto=off! */
        mc_repeater_cli(t_node_b, (const u8 *)"set fw.auto off", 15u, t_out, 128u);
        g_ui_ota_decision = OTA_DECISION_REJECT;
        g_ui_ota_state    = OTA_UI_IDLE;
        now_ms += 100u;
        wr_le32(t_node_b + NODE_OFF_UPTIME_MS, now_ms);
        mc_fwpull_poll(t_node_b, t_ota_sess, now_ms, t_pkt1);
        CHECK_EQ(mc_fwpull_is_ready(), 1u, "t16d_dismiss_keeps_ready");
        CHECK_EQ(g_ui_ota_state, OTA_UI_IDLE, "t16d_dismiss_ui_idle");
        CHECK_EQ(g_ui_ota_total, 0u, "t16d_dismiss_clears_total");
        CHECK_EQ(t16_activated_sz, 0u, "t16d_dismiss_no_activate");

        /* Re-open prompt via check trigger, then verify 60s prompt timeout auto-dismisses */
        CHECK_EQ(mc_fwpull_trigger(t_node_b, t_ota_sess, now_ms, 0u), 1u, "t16d_reopen_prompt");
        CHECK_EQ(g_ui_ota_state, OTA_UI_PROMPT, "t16d_reopen_prompt_state");
        now_ms += 61000u;
        wr_le32(t_node_b + NODE_OFF_UPTIME_MS, now_ms);
        mc_fwpull_poll(t_node_b, t_ota_sess, now_ms, t_pkt1);
        CHECK_EQ(g_ui_ota_state, OTA_UI_IDLE, "t16d_prompt_timeout_idle");
        CHECK_EQ(mc_fwpull_is_ready(), 1u, "t16d_prompt_timeout_keeps_ready");

        /* Accept from UI prompt (hold -> OTA_DECISION_ACCEPT) with fw.auto=off schedules commit! */
        CHECK_EQ(mc_fwpull_trigger(t_node_b, t_ota_sess, now_ms, 0u), 1u, "t16d_reopen_for_accept");
        g_ui_ota_decision = OTA_DECISION_ACCEPT;
        now_ms += 100u;
        wr_le32(t_node_b + NODE_OFF_UPTIME_MS, now_ms);
        mc_fwpull_poll(t_node_b, t_ota_sess, now_ms, t_pkt1);
        CHECK_EQ(g_ui_ota_state, OTA_UI_VERIFYING, "t16d_ui_accept_verifying");
        CHECK_EQ(t16_activated_sz, 0u, "t16d_ui_accept_deferred");
        now_ms += 1600u;
        wr_le32(t_node_b + NODE_OFF_UPTIME_MS, now_ms);
        mc_fwpull_poll(t_node_b, t_ota_sess, now_ms, t_pkt1);
        CHECK_EQ(t16_activated_sz, 128u, "t16d_ui_accept_committed");
        CHECK((rd_le16(t_node_b + NODE_OFF_FLAGS) & 0x0200u) != 0u, "t16d_ui_accept_reboot_set");

        /* D1c (#88 / A1): Companion UI button "Проверить" -> READY (NO auto-install/reboot),
         * for BOTH fw.auto=off and fw.auto=install; then explicit 2nd press "Установить" -> COMMIT! */
        for (u32 mode_i = 0u; mode_i < 2u; mode_i++) {
            memset(t_ota_sess, 0, sizeof(t_ota_sess));
            memset(t_ota_slot, 0xFF, sizeof(t_ota_slot));
            t16_activated_sz = 0u;
            g_ui_ota_state = OTA_UI_IDLE;
            g_ui_ota_decision = OTA_DECISION_NONE;
            g_ui_ota_done = 0u;
            g_ui_ota_total = 0u;
            mc_ota_init(t_ota_sess, &t16_ota_vt, t_ota_slot);
            mc_ota_set_policy(t_ota_sess, &pol_d, 10u, 1u, 300u);
            if (mode_i == 0u) mc_repeater_cli(t_node_b, (const u8 *)"set fw.auto off", 15u, t_out, 128u);
            else              mc_repeater_cli(t_node_b, (const u8 *)"set fw.auto install", 19u, t_out, 128u);
            wr_le16(t_node_b + NODE_OFF_FLAGS, (u16)(rd_le16(t_node_b + NODE_OFF_FLAGS) & ~0x0200u));
            memset(t16_fwcache, 0xFF, sizeof(t16_fwcache));
            mc_fwstore_init(&t16_fl_ops, 0u, 4096u, 2u);
            mc_fwstore_sync(1u, "nw.ommesh.ru", 10u);

            now_ms = 50000u + mode_i * 20000u;
            wr_le32(t_node_b + NODE_OFF_UPTIME_MS, now_ms);
            mc_fwpull_init(now_ms, 0u);
            /* 1st press ("Проверить"): check-only, must NEVER auto-commit or reboot */
            CHECK_EQ(mc_fwpull_ui_ota_press(t_node_b, t_ota_sess, now_ms), 1u, "t88_check_press");
            u32 f88 = 0u;
            for (u32 step = 0u; step < 30u; step++) {
                now_ms += 100u;
                wr_le32(t_node_b + NODE_OFF_UPTIME_MS, now_ms);
                mc_fwpull_poll(t_node_b, t_ota_sess, now_ms, t_pkt1);
                T16FwFetchJob job;
                if (!f88 && mc_fwstore_take_pending_fetch(&job)) {
                    memcpy(t16_fwcache + job.flash_addr, mcfd, mcfd_len);
                    mc_fwstore_complete_fetch(&job, mcfd_len, t_udivmod(now_ms, 1000u, 0));
                    f88 = 1u;
                }
            }
            CHECK_EQ(mc_fwpull_is_ready(), 1u, "t88_after_check_is_ready");
            CHECK_EQ(t16_activated_sz, 0u, "t88_after_check_no_commit");
            CHECK_EQ((rd_le16(t_node_b + NODE_OFF_FLAGS) & 0x0200u), 0u, "t88_after_check_no_reboot");

            /* Dismiss prompt -> OTA page now shows "Установить"; 2nd press explicitly commits! */
            g_ui_ota_decision = OTA_DECISION_REJECT;
            g_ui_ota_state    = OTA_UI_IDLE;
            now_ms += 100u;
            wr_le32(t_node_b + NODE_OFF_UPTIME_MS, now_ms);
            mc_fwpull_poll(t_node_b, t_ota_sess, now_ms, t_pkt1);
            CHECK_EQ(mc_fwpull_is_ready(), 1u, "t88_ready_after_dismiss");
            CHECK_EQ(mc_fwpull_ui_ota_press(t_node_b, t_ota_sess, now_ms), 1u, "t88_install_press");
            now_ms += 1600u;
            wr_le32(t_node_b + NODE_OFF_UPTIME_MS, now_ms);
            mc_fwpull_poll(t_node_b, t_ota_sess, now_ms, t_pkt1);
            CHECK_EQ(t16_activated_sz, 128u, "t88_install_committed");
            CHECK((rd_le16(t_node_b + NODE_OFF_FLAGS) & 0x0200u) != 0u, "t88_install_reboot_set");
        }
        /* OTA_UI_READY returns 2 (caller triggers ready reboot/apply) */
        g_ui_ota_state = OTA_UI_READY;
        CHECK_EQ(mc_fwpull_ui_ota_press(t_node_b, t_ota_sess, now_ms), 2u, "t88_ui_ready_returns_2");
        g_ui_ota_state = OTA_UI_IDLE;

        /* D2: Re-stage and verify `fw install` replies immediately BEFORE commit, then commits after 1.5s */
        memset(t_ota_sess, 0, sizeof(t_ota_sess));
        memset(t_ota_slot, 0xFF, sizeof(t_ota_slot));
        t16_activated_sz = 0u;
        mc_ota_init(t_ota_sess, &t16_ota_vt, t_ota_slot);
        mc_ota_set_policy(t_ota_sess, &pol_d, 10u, 1u, 300u);
        mc_repeater_cli(t_node_b, (const u8 *)"set fw.auto install", 19u, t_out, 128u);
        wr_le16(t_node_b + NODE_OFF_FLAGS, (u16)(rd_le16(t_node_b + NODE_OFF_FLAGS) & ~0x0200u));
        memset(t16_fwcache, 0xFF, sizeof(t16_fwcache));
        mc_fwstore_init(&t16_fl_ops, 0u, 4096u, 2u);
        mc_fwstore_sync(1u, "nw.ommesh.ru", t_udivmod(now_ms, 1000u, 0));
        mc_fwpull_init(now_ms, 1u);
        CHECK_EQ(mc_fwpull_trigger(t_node_b, t_ota_sess, now_ms, 0u), 1u, "t16d_d2_trigger");
        fetched = 0u;
        for (u32 step = 0u; step < 30u; step++) {
            now_ms += 100u;
            wr_le32(t_node_b + NODE_OFF_UPTIME_MS, now_ms);
            mc_fwpull_poll(t_node_b, t_ota_sess, now_ms, t_pkt1);
            T16FwFetchJob job;
            if (!fetched && mc_fwstore_take_pending_fetch(&job)) {
                memcpy(t16_fwcache + job.flash_addr, mcfd, mcfd_len);
                mc_fwstore_complete_fetch(&job, mcfd_len, t_udivmod(now_ms, 1000u, 0));
                fetched = 1u;
            }
        }
        u32 il = mc_fwpull_install_now(t_node_b, t_ota_sess, t_out, 135u);
        CHECK(il > 10u && il <= 135u && memcmp(t_out, "OK - installing D306", 20u) == 0, "t16d_install_reply");
        CHECK_EQ(t16_activated_sz, 0u, "t16d_install_deferred_before_tx");
        now_ms += 1600u;
        wr_le32(t_node_b + NODE_OFF_UPTIME_MS, now_ms);
        mc_fwpull_poll(t_node_b, t_ota_sess, now_ms, t_pkt1);
        CHECK_EQ(t16_activated_sz, 128u, "t16d_install_committed_after_grace");
        CHECK((rd_le16(t_node_b + NODE_OFF_FLAGS) & 0x0200u) != 0u, "t16d_install_reboot_set");

        /* D3: `fw cancel` clears active task */
        mc_fwpull_init(now_ms, 1u);
        CHECK_EQ(mc_fwpull_trigger(t_node_b, t_ota_sess, now_ms, 0u), 1u, "t16d_cancel_trigger");
        u32 cl = mc_fwpull_cancel(t_ota_sess, t_out, 135u);
        CHECK(cl > 10u && memcmp(t_out, "OK - firmware task cancelled", 28u) == 0, "t16d_cancel_ok");

        /* D4: Wi-Fi self-fetch timeout shows `wifi error: timeout` without `no repeater heard` or `serve:` */
        u8 saved_nb_cnt = t_node_b[NODE_OFF_NEIGHBOR_COUNT];
        t_node_b[NODE_OFF_NEIGHBOR_COUNT] = 0u; /* zero LoRa repeaters, like the screenshot */
        memset(t16_fwcache, 0xFF, sizeof(t16_fwcache));
        mc_fwstore_init(&t16_fl_ops, 0u, 4096u, 2u);
        mc_fwstore_sync(1u, "nw.ommesh.ru", t_udivmod(now_ms, 1000u, 0));
        mc_fwpull_init(now_ms, 1u);
        CHECK_EQ(mc_fwpull_trigger(t_node_b, t_ota_sess, now_ms, 0u), 1u, "t16d_wifi_err_trigger");
        mc_fwpull_poll(t_node_b, t_ota_sess, now_ms, t_pkt1);
        T16FwFetchJob fail_job;
        CHECK_EQ(mc_fwstore_take_pending_fetch(&fail_job), 1u, "t16d_wifi_err_take");
        mc_fwstore_record_fail(&fail_job, t_udivmod(now_ms, 1000u, 0), "timeout");
        now_ms += 2000u;
        wr_le32(t_node_b + NODE_OFF_UPTIME_MS, now_ms);
        mc_fwpull_poll(t_node_b, t_ota_sess, now_ms, t_pkt1);
        sl = mc_fwpull_format_status(stbuf, sizeof(stbuf) - 1u);
        CHECK(sl >= 19u && memcmp(stbuf, "wifi error: timeout", 19u) == 0, "t16d_wifi_err_msg");
        /* Ensure NO "serve:" and NO "no repeater heard" leaked into status */
        for (u32 k = 0u; k + 6u <= sl; k++) {
            CHECK(memcmp(stbuf + k, "serve:", 6u) != 0, "t16d_no_serve_leak");
        }
        t_node_b[NODE_OFF_NEIGHBOR_COUNT] = saved_nb_cnt;

        /* D6: Pressing OTA button during FETCHING wait re-checks immediately after 2s (no 1-min lock) */
        memset(t16_fwcache, 0xFF, sizeof(t16_fwcache));
        mc_fwstore_init(&t16_fl_ops, 0u, 4096u, 2u);
        mc_fwstore_sync(0u, "nw.ommesh.ru", t_udivmod(now_ms, 1000u, 0));
        mc_fwpull_init(now_ms, 0u);
        CHECK_EQ(mc_fwpull_trigger(t_node_a, t_ota_sess, now_ms, 0u), 1u, "t16d_fastbtn_trig1");
        CHECK_EQ(mc_fwpull_poll(t_node_a, t_ota_sess, now_ms, t_pkt1), 1u, "t16d_fastbtn_tx1");
        /* Repeater replies FETCHING (retry 15s) */
        mc_fwstore_sync(1u, "nw.ommesh.ru", t_udivmod(now_ms, 1000u, 0));
        CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t16d_fastbtn_rptr_fetching");
        mc_fwstore_sync(0u, "nw.ommesh.ru", t_udivmod(now_ms, 1000u, 0));
        CHECK_EQ(mc_fwpull_rx_response(t_node_a, t_ota_sess, t_pkt2, now_ms + 200u), 1u, "t16d_fastbtn_rx_fetching");
        /* At +3s (well before 15s auto-retry), without button press poll returns 0 */
        now_ms += 3000u;
        CHECK_EQ(mc_fwpull_poll(t_node_a, t_ota_sess, now_ms, t_pkt1), 0u, "t16d_fastbtn_waiting");
        /* Holding OTA button re-arms immediately -> next poll emits FW_QUERY right away! */
        CHECK_EQ(mc_fwpull_trigger(t_node_a, t_ota_sess, now_ms, 0u), 1u, "t16d_fastbtn_trig2");
        CHECK_EQ(mc_fwpull_poll(t_node_a, t_ota_sess, now_ms, t_pkt1), 1u, "t16d_fastbtn_tx2_now");

        /* Issue #34: Auto-source LoRa OTA failover when 1st repeater answers NONE or TOO_LARGE */
        {
            static ALIGN4 u8 node_r1[NODE_STRUCT_SIZE];
            static const u8 seed_r1[32] = {
                0xA1,0xA2,0xA3,0xA4,0xA5,0xA6,0xA7,0xA8,0xA9,0xAA,0xAB,0xAC,0xAD,0xAE,0xAF,0xB0,
                0xB1,0xB2,0xB3,0xB4,0xB5,0xB6,0xB7,0xB8,0xB9,0xBA,0xBB,0xBC,0xBD,0xBE,0xBF,0xC0
            };
            memset(node_r1, 0, sizeof(node_r1));
            mc_ed25519_from_seed(seed_r1, node_r1 + NODE_OFF_PRV_KEY, node_r1 + NODE_OFF_PUB_KEY);
            node_r1[NODE_OFF_ROLE] = MC_ADV_TYPE_REPEATER;

            /* Put node_r1 (higher SNR=+40) AND t_node_r (lower SNR=+10) as 0-hop neighbors of t_node_a */
            u8 saved_a_nb = t_node_a[NODE_OFF_NEIGHBOR_COUNT];
            u8 saved_a_nb0[NEIGHBOR_STRIDE], saved_a_nb1[NEIGHBOR_STRIDE];
            memcpy(saved_a_nb0, t_node_a + NODE_OFF_NEIGHBORS, NEIGHBOR_STRIDE);
            memcpy(saved_a_nb1, t_node_a + NODE_OFF_NEIGHBORS + NEIGHBOR_STRIDE, NEIGHBOR_STRIDE);

            t_node_a[NODE_OFF_NEIGHBOR_COUNT] = 2u;
            u8 *n0 = t_node_a + NODE_OFF_NEIGHBORS;
            memset(n0, 0, NEIGHBOR_STRIDE);
            memcpy(n0, node_r1 + NODE_OFF_PUB_KEY, 32u);
            n0[36] = 40u; /* higher SNR -> queried FIRST */
            n0[38] = 0u;  /* 0-hop */
            n0[39] = MC_ADV_TYPE_REPEATER;

            u8 *n1 = t_node_a + NODE_OFF_NEIGHBORS + NEIGHBOR_STRIDE;
            memset(n1, 0, NEIGHBOR_STRIDE);
            memcpy(n1, t_node_r + NODE_OFF_PUB_KEY, 32u);
            n1[36] = 10u; /* lower SNR -> queried SECOND */
            n1[38] = 0u;  /* 0-hop */
            n1[39] = MC_ADV_TYPE_REPEATER;

            /* Preload t_node_r's FlashFwStore with the valid signed delta */
            mc_repeater_cli(t_node_r, (const u8 *)"set fw.source auto", 18u, t_out, 64u);
            mc_repeater_cli(t_node_r, (const u8 *)"set fw.serve on", 15u, t_out, 64u);
            mc_repeater_cli(t_node_r, (const u8 *)"set fw.auto download", 20u, t_out, 64u);

            for (u32 mode = 0u; mode < 2u; mode++) {
                u8 r1_status = (mode == 0u) ? 2u /* FWSHARE_ST_NONE */ : 6u /* FWSHARE_ST_TOO_LARGE */;
                memset(t_ota_sess, 0, sizeof(t_ota_sess));
                memset(t_ota_slot, 0xFF, sizeof(t_ota_slot));
                t16_activated_sz = 0u;
                mc_ota_init(t_ota_sess, &t16_ota_vt, t_ota_slot);
                static T16RelPolicy pol34;
                pol34.roots = root_fp; pol34.roots_count = 1u;
                pol34.owners = 0; pol34.owners_count = 0u;
                pol34.board = 10u; pol34.role = 1u; pol34._pad = 0u; pol34.min_counter = 300u;
                mc_ota_set_policy(t_ota_sess, &pol34, 10u, 1u, 300u);

                memset(t16_fwcache, 0xFF, sizeof(t16_fwcache));
                mc_fwstore_init(&t16_fl_ops, 0u, 4096u, 2u);
                mc_fwstore_sync(0u, "nw.ommesh.ru", t_udivmod(now_ms, 1000u, 0));
                mc_fwpull_init(now_ms, 0u);
                CHECK_EQ(mc_fwpull_trigger(t_node_a, t_ota_sess, now_ms, 0u), 1u, "t34_trig");

                /* 1st poll MUST query node_r1 (higher SNR) */
                CHECK_EQ(mc_fwpull_poll(t_node_a, t_ota_sess, now_ms, t_pkt1), 1u, "t34_tx_r1");
                CHECK_EQ(t_pkt1[PKT_OFF_PAYLOAD], node_r1[NODE_OFF_PUB_KEY], "t34_dst_is_r1");

                /* node_r1 decrypts tag and replies FWSHARE_ST_NONE (or TOO_LARGE) */
                u8 sec1[32], rplain[128], ans[8];
                CHECK_EQ(mc_ed25519_key_exchange(node_r1 + NODE_OFF_PRV_KEY, t_node_a + NODE_OFF_PUB_KEY, sec1), 1u, "t34_ecdh_r1");
                u16 qplen = rd_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN);
                i32 rdl = mc_mac_then_decrypt(sec1, rplain, t_pkt1 + PKT_OFF_PAYLOAD + 33u, (u32)(qplen - 33u));
                CHECK(rdl >= 6, "t34_r1_dec_ok");
                memcpy(ans, rplain, 4u); /* tag */
                ans[4] = r1_status;

                memset(t_pkt2, 0, PKT_OFF_PATH);
                t_pkt2[PKT_OFF_HEADER] = (u8)((MC_PT_RESPONSE << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
                t_pkt2[PKT_OFF_PATH_LEN] = 0u;
                t_pkt2[PKT_OFF_PAYLOAD + 0u] = t_node_a[NODE_OFF_PUB_KEY];
                t_pkt2[PKT_OFF_PAYLOAD + 1u] = node_r1[NODE_OFF_PUB_KEY];
                u32 elen = mc_encrypt_then_mac(sec1, t_pkt2 + PKT_OFF_PAYLOAD + 2u, ans, 5u);
                wr_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN, (u16)(2u + elen));
                CHECK_EQ(mc_fwpull_rx_response(t_node_a, t_ota_sess, t_pkt2, now_ms + 150u), 1u, "t34_rx_r1_reply");

                /* Failover: next poll after 500ms MUST query 2nd repeater t_node_r and download delta! */
                now_ms += 700u;
                CHECK_EQ(mc_fwpull_poll(t_node_a, t_ota_sess, now_ms, t_pkt1), 1u, "t34_tx_r2");
                CHECK_EQ(t_pkt1[PKT_OFF_PAYLOAD], t_node_r[NODE_OFF_PUB_KEY], "t34_dst_is_r2");

                u32 fetched34 = 0u;
                for (u32 st = 0u; st < 80u; st++) {
                    mc_fwstore_sync(1u, "nw.ommesh.ru", t_udivmod(now_ms, 1000u, 0));
                    if (mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0)) {
                        mc_fwstore_sync(0u, "nw.ommesh.ru", t_udivmod(now_ms, 1000u, 0));
                        mc_fwpull_rx_response(t_node_a, t_ota_sess, t_pkt2, now_ms + 200u);
                    }
                    T16FwFetchJob job34;
                    mc_fwstore_sync(1u, "nw.ommesh.ru", t_udivmod(now_ms, 1000u, 0));
                    if (!fetched34 && mc_fwstore_take_pending_fetch(&job34)) {
                        memcpy(t16_fwcache + job34.flash_addr, mcfd, mcfd_len);
                        mc_fwstore_complete_fetch(&job34, mcfd_len, t_udivmod(now_ms, 1000u, 0));
                        fetched34 = 1u;
                    }
                    sl = mc_fwpull_format_status(stbuf, sizeof(stbuf) - 1u);
                    if (sl >= 11u && memcmp(stbuf, "ready: D306", 11u) == 0) break;
                    now_ms += 2000u;
                    mc_fwstore_sync(0u, "nw.ommesh.ru", t_udivmod(now_ms, 1000u, 0));
                    if (!mc_fwpull_poll(t_node_a, t_ota_sess, now_ms, t_pkt1)) {
                        memset(t_pkt1, 0, PKT_OFF_PAYLOAD_LEN + 2u);
                    }
                }
                sl = mc_fwpull_format_status(stbuf, sizeof(stbuf) - 1u);
                CHECK(sl >= 11u && memcmp(stbuf, "ready: D306", 11u) == 0,
                      (mode == 0u) ? "t34_none_failover_ready" : "t34_toolarge_failover_ready");
            }

            /* Explicit single source: NONE stops immediately without querying peer 2 */
            {
                static const char hex[] = "0123456789abcdef";
                u8 scmd[24];
                memcpy(scmd, "set fw.source ", 14u);
                for (u32 k = 0u; k < 4u; k++) {
                    scmd[14u + k * 2u]      = (u8)hex[node_r1[NODE_OFF_PUB_KEY + k] >> 4];
                    scmd[14u + k * 2u + 1u] = (u8)hex[node_r1[NODE_OFF_PUB_KEY + k] & 0x0Fu];
                }
                mc_repeater_cli(t_node_r, scmd, 22u, t_out, 64u);

                mc_fwstore_sync(0u, "nw.ommesh.ru", t_udivmod(now_ms, 1000u, 0));
                mc_fwpull_init(now_ms, 0u);
                CHECK_EQ(mc_fwpull_trigger(t_node_a, t_ota_sess, now_ms, 0u), 1u, "t34_explicit_trig");
                CHECK_EQ(mc_fwpull_poll(t_node_a, t_ota_sess, now_ms, t_pkt1), 1u, "t34_explicit_tx_r1");
                CHECK_EQ(t_pkt1[PKT_OFF_PAYLOAD], node_r1[NODE_OFF_PUB_KEY], "t34_explicit_dst_r1");

                u8 sec1[32], rplain[128], ans[8];
                mc_ed25519_key_exchange(node_r1 + NODE_OFF_PRV_KEY, t_node_a + NODE_OFF_PUB_KEY, sec1);
                u16 qplen = rd_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN);
                mc_mac_then_decrypt(sec1, rplain, t_pkt1 + PKT_OFF_PAYLOAD + 33u, (u32)(qplen - 33u));
                memcpy(ans, rplain, 4u);
                ans[4] = 2u; /* FWSHARE_ST_NONE */
                memset(t_pkt2, 0, PKT_OFF_PATH);
                t_pkt2[PKT_OFF_HEADER] = (u8)((MC_PT_RESPONSE << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
                t_pkt2[PKT_OFF_PAYLOAD + 0u] = t_node_a[NODE_OFF_PUB_KEY];
                t_pkt2[PKT_OFF_PAYLOAD + 1u] = node_r1[NODE_OFF_PUB_KEY];
                u32 elen = mc_encrypt_then_mac(sec1, t_pkt2 + PKT_OFF_PAYLOAD + 2u, ans, 5u);
                wr_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN, (u16)(2u + elen));
                CHECK_EQ(mc_fwpull_rx_response(t_node_a, t_ota_sess, t_pkt2, now_ms + 150u), 1u, "t34_explicit_rx_none");
                now_ms += 1000u;
                CHECK_EQ(mc_fwpull_poll(t_node_a, t_ota_sess, now_ms, t_pkt1), 0u, "t34_explicit_no_r2");
                sl = mc_fwpull_format_status(stbuf, sizeof(stbuf) - 1u);
                CHECK(sl >= 10u && memcmp(stbuf, "up to date", 10u) == 0, "t34_explicit_up_to_date");

                mc_repeater_cli(t_node_r, (const u8 *)"set fw.source auto", 18u, t_out, 64u);
            }

            /* Issues #69 & #72 regressions:
             *   69a: Wi-Fi timeout + silent LoRa peer preserves BOTH Wi-Fi error & `lora no reply`.
             *   69b: Wi-Fi timeout + LoRa UNAVAILABLE distinguishes unavailable from up-to-date AND
             *        clears server_down so next automatic poll retries recovered Wi-Fi server!
             *   69c: Distinct final statuses for UNAVAILABLE, BAD_REQUEST, and NONE.
             *   72:  LoRa download status shows `downloading <ver> via lora from <peer> <pct>%`
             *        (and NEVER shows `downloading ... from` during STEP_QUERY), and Wi-Fi staging
             *        shows `staging <ver> via wifi from <host> <pct>%`. */
            {
                /* Leave only 1 neighbor (node_r1) on t_node_a for deterministic fallback tests */
                t_node_a[NODE_OFF_NEIGHBOR_COUNT] = 1u;

                /* 69a: Wi-Fi timeout + silent LoRa neighbor -> status preserves wifi error AND lora no reply */
                memset(t16_fwcache, 0xFF, sizeof(t16_fwcache));
                mc_fwstore_init(&t16_fl_ops, 0u, 4096u, 2u);
                mc_fwstore_sync(1u, "nw.ommesh.ru", t_udivmod(now_ms, 1000u, 0));
                mc_fwpull_init(now_ms, 1u);
                CHECK_EQ(mc_fwpull_trigger(t_node_a, t_ota_sess, now_ms, 0u), 1u, "t69a_trig");
                CHECK_EQ(mc_fwpull_poll(t_node_a, t_ota_sess, now_ms, t_pkt1), 0u, "t69a_wifi_q");
                T16FwFetchJob j69;
                CHECK_EQ(mc_fwstore_take_pending_fetch(&j69), 1u, "t69a_wifi_take");
                mc_fwstore_record_fail(&j69, t_udivmod(now_ms, 1000u, 0), "timeout");
                now_ms += 2000u;
                /* Poll through all LoRa retries with no reply */
                CHECK_EQ(mc_fwpull_poll(t_node_a, t_ota_sess, now_ms, t_pkt1), 1u, "t69a_lora_try1");
                /* #72: during STEP_QUERY, status says `asking lora`, not `downloading ... from` */
                sl = mc_fwpull_format_status(stbuf, sizeof(stbuf) - 1u);
                CHECK(t_strfind((const char *)stbuf, sl, "asking lora ") >= 0, "t72_asking_not_downloading");
                CHECK(t_strfind((const char *)stbuf, sl, "downloading ") < 0, "t72_no_dl_during_query");
                u32 q_exhausted = 0u;
                for (u32 qt = 0u; qt < 12u; qt++) {
                    now_ms += 60000u;
                    if (mc_fwpull_poll(t_node_a, t_ota_sess, now_ms, t_pkt1) == 0u) {
                        q_exhausted = 1u;
                        break;
                    }
                }
                CHECK_EQ(q_exhausted, 1u, "t69a_lora_exhausted");
                sl = mc_fwpull_format_status(stbuf, sizeof(stbuf) - 1u);
                CHECK(t_strfind((const char *)stbuf, sl, "wifi error: timeout") >= 0, "t69a_keeps_wifi_err");
                CHECK(t_strfind((const char *)stbuf, sl, "lora no reply") >= 0, "t69a_keeps_lora_no_reply");

                /* 69b: Wi-Fi timeout -> LoRa UNAVAILABLE -> server recovers -> next AUTO poll queries Wi-Fi! */
                memset(t16_fwcache, 0xFF, sizeof(t16_fwcache));
                mc_fwstore_init(&t16_fl_ops, 0u, 4096u, 2u);
                mc_fwstore_sync(1u, "nw.ommesh.ru", t_udivmod(now_ms, 1000u, 0));
                mc_fwpull_init(now_ms, 1u);
                CHECK_EQ(mc_fwpull_trigger(t_node_a, t_ota_sess, now_ms, 0u), 1u, "t69b_trig");
                CHECK_EQ(mc_fwpull_poll(t_node_a, t_ota_sess, now_ms, t_pkt1), 0u, "t69b_wifi_q");
                CHECK_EQ(mc_fwstore_take_pending_fetch(&j69), 1u, "t69b_wifi_take");
                mc_fwstore_record_fail(&j69, t_udivmod(now_ms, 1000u, 0), "timeout");
                now_ms += 2000u;
                CHECK_EQ(mc_fwpull_poll(t_node_a, t_ota_sess, now_ms, t_pkt1), 1u, "t69b_lora_try1");
                {
                    u8 sec1[32], rplain[128], ans[8];
                    mc_ed25519_key_exchange(node_r1 + NODE_OFF_PRV_KEY, t_node_a + NODE_OFF_PUB_KEY, sec1);
                    u16 qplen = rd_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN);
                    mc_mac_then_decrypt(sec1, rplain, t_pkt1 + PKT_OFF_PAYLOAD + 33u, (u32)(qplen - 33u));
                    memcpy(ans, rplain, 4u);
                    ans[4] = 3u; /* FWSHARE_ST_UNAVAILABLE */
                    memset(t_pkt2, 0, PKT_OFF_PATH);
                    t_pkt2[PKT_OFF_HEADER] = (u8)((MC_PT_RESPONSE << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
                    t_pkt2[PKT_OFF_PAYLOAD + 0u] = t_node_a[NODE_OFF_PUB_KEY];
                    t_pkt2[PKT_OFF_PAYLOAD + 1u] = node_r1[NODE_OFF_PUB_KEY];
                    u32 elen = mc_encrypt_then_mac(sec1, t_pkt2 + PKT_OFF_PAYLOAD + 2u, ans, 5u);
                    wr_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN, (u16)(2u + elen));
                    CHECK_EQ(mc_fwpull_rx_response(t_node_a, t_ota_sess, t_pkt2, now_ms + 150u), 1u, "t69b_rx_unavail");
                }
                sl = mc_fwpull_format_status(stbuf, sizeof(stbuf) - 1u);
                CHECK(t_strfind((const char *)stbuf, sl, "wifi error: timeout") >= 0, "t69b_keeps_wifi_err");
                CHECK(t_strfind((const char *)stbuf, sl, "lora peer unavailable") >= 0, "t69b_shows_unavail");
                CHECK(t_strfind((const char *)stbuf, sl, "has no updates") < 0, "t69b_not_no_updates");

                /* Advance past 1-hour automatic retry interval (NO manual trigger!): must re-query Wi-Fi! */
                now_ms += 3605000u;
                mc_fwstore_sync(1u, "nw.ommesh.ru", t_udivmod(now_ms, 1000u, 0));
                CHECK_EQ(mc_fwpull_poll(t_node_a, t_ota_sess, now_ms, t_pkt1), 0u, "t69b_auto_tries_wifi_not_lora");
                CHECK_EQ(mc_fwstore_take_pending_fetch(&j69), 1u, "t69b_auto_requeued_wifi_fetch");

                /* 69c: Pinned LoRa source (no Wi-Fi): BAD_REQUEST vs UNAVAILABLE produce distinct statuses */
                {
                    static const char hex[] = "0123456789abcdef";
                    u8 scmd[24];
                    memcpy(scmd, "set fw.source ", 14u);
                    for (u32 k = 0u; k < 4u; k++) {
                        scmd[14u + k * 2u]      = (u8)hex[node_r1[NODE_OFF_PUB_KEY + k] >> 4];
                        scmd[14u + k * 2u + 1u] = (u8)hex[node_r1[NODE_OFF_PUB_KEY + k] & 0x0Fu];
                    }
                    mc_repeater_cli(t_node_r, scmd, 22u, t_out, 64u);
                }
                const u8 st_codes[2] = { 3u /* UNAVAILABLE */, 5u /* BAD_REQUEST */ };
                const char *st_exp[2] = { "lora peer unavailable", "lora peer rejected" };
                for (u32 ci = 0u; ci < 2u; ci++) {
                    mc_fwstore_sync(0u, "nw.ommesh.ru", t_udivmod(now_ms, 1000u, 0));
                    mc_fwpull_init(now_ms, 1u);
                    CHECK_EQ(mc_fwpull_trigger(t_node_a, t_ota_sess, now_ms, 0u), 1u, "t69c_trig");
                    CHECK_EQ(mc_fwpull_poll(t_node_a, t_ota_sess, now_ms, t_pkt1), 1u, "t69c_tx");
                    u8 sec1[32], rplain[128], ans[8];
                    mc_ed25519_key_exchange(node_r1 + NODE_OFF_PRV_KEY, t_node_a + NODE_OFF_PUB_KEY, sec1);
                    u16 qplen = rd_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN);
                    mc_mac_then_decrypt(sec1, rplain, t_pkt1 + PKT_OFF_PAYLOAD + 33u, (u32)(qplen - 33u));
                    memcpy(ans, rplain, 4u);
                    ans[4] = st_codes[ci];
                    memset(t_pkt2, 0, PKT_OFF_PATH);
                    t_pkt2[PKT_OFF_HEADER] = (u8)((MC_PT_RESPONSE << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
                    t_pkt2[PKT_OFF_PAYLOAD + 0u] = t_node_a[NODE_OFF_PUB_KEY];
                    t_pkt2[PKT_OFF_PAYLOAD + 1u] = node_r1[NODE_OFF_PUB_KEY];
                    u32 elen = mc_encrypt_then_mac(sec1, t_pkt2 + PKT_OFF_PAYLOAD + 2u, ans, 5u);
                    wr_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN, (u16)(2u + elen));
                    CHECK_EQ(mc_fwpull_rx_response(t_node_a, t_ota_sess, t_pkt2, now_ms + 150u), 1u, "t69c_rx");
                    sl = mc_fwpull_format_status(stbuf, sizeof(stbuf) - 1u);
                    CHECK(t_strfind((const char *)stbuf, sl, st_exp[ci]) >= 0,
                          (ci == 0u) ? "t69c_unavail_distinct" : "t69c_badreq_distinct");
                    now_ms += 2000u;
                }
                mc_repeater_cli(t_node_r, (const u8 *)"set fw.source auto", 18u, t_out, 64u);

                /* 72: LoRa download status includes `downloading D306 via lora from <peer> <pct>%` */
                memcpy(t_node_a + NODE_OFF_NEIGHBORS, saved_a_nb0, NEIGHBOR_STRIDE); /* restore t_node_r as neighbor 0 */
                t_node_a[NODE_OFF_NEIGHBOR_COUNT] = 1u;
                memset(t16_fwcache, 0xFF, sizeof(t16_fwcache));
                mc_fwstore_init(&t16_fl_ops, 0u, 4096u, 2u);
                mc_fwstore_sync(0u, "nw.ommesh.ru", t_udivmod(now_ms, 1000u, 0));
                mc_fwpull_init(now_ms, 0u);
                CHECK_EQ(mc_fwpull_trigger(t_node_a, t_ota_sess, now_ms, 0u), 1u, "t72_lora_trig");
                CHECK_EQ(mc_fwpull_poll(t_node_a, t_ota_sess, now_ms, t_pkt1), 1u, "t72_lora_q1");
                /* Pre-populate t_node_r's cache via one FETCHING cycle -> READY */
                mc_fwstore_sync(1u, "nw.ommesh.ru", t_udivmod(now_ms, 1000u, 0));
                CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t72_rptr_fetching");
                CHECK_EQ(mc_fwstore_take_pending_fetch(&j69), 1u, "t72_rptr_take");
                memcpy(t16_fwcache + j69.flash_addr, mcfd, mcfd_len);
                mc_fwstore_complete_fetch(&j69, mcfd_len, t_udivmod(now_ms, 1000u, 0));
                /* Now t_node_r responds READY immediately to the query -> companion enters STEP_GET */
                CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t72_rptr_ready");
                mc_fwstore_sync(0u, "nw.ommesh.ru", t_udivmod(now_ms, 1000u, 0));
                CHECK_EQ(mc_fwpull_rx_response(t_node_a, t_ota_sess, t_pkt2, now_ms + 200u), 1u, "t72_rx_ready");
                sl = mc_fwpull_format_status(stbuf, sizeof(stbuf) - 1u);
                CHECK(t_strfind((const char *)stbuf, sl, "downloading D306 via lora from ") >= 0,
                      "t72_lora_dl_shows_from_peer");
                CHECK(t_strfind((const char *)stbuf, sl, "%") >= 0, "t72_lora_dl_shows_pct");
            }

            /* Restore t_node_a neighbors */
            t_node_a[NODE_OFF_NEIGHBOR_COUNT] = saved_a_nb;
            memcpy(t_node_a + NODE_OFF_NEIGHBORS, saved_a_nb0, NEIGHBOR_STRIDE);
            memcpy(t_node_a + NODE_OFF_NEIGHBORS + NEIGHBOR_STRIDE, saved_a_nb1, NEIGHBOR_STRIDE);
        }
    }

    t_pass("mesh_lora_fwpull_companion_and_repeater");
}

/* ============================================================================
 * TEST 17: Security Regressions (H3/H4 serial-only BLE, H5 admin replay, H6 ts==0)
 * ============================================================================ */
static void test_17_security_regressions(void) {
    /* H4: Non-serial (BLE) repeater CLI MUST NOT execute get prv.key, set prv.key, erase, get acl */
    g_rptr_cli_non_serial = 1u;
    u32 n = mc_repeater_cli(t_node_r, (const u8 *)"get prv.key", 11u, t_out, 160u);
    CHECK(n >= 2u && memcmp(t_out, "??", 2) == 0, "h4_ble_get_prv_denied");
    n = mc_repeater_cli(t_node_r, (const u8 *)"erase", 5u, t_out, 160u);
    CHECK(n >= 7u && memcmp(t_out, "Unknown", 7) == 0, "h4_ble_erase_denied");
    n = mc_repeater_cli(t_node_r, (const u8 *)"get acl", 7u, t_out, 160u);
    CHECK(n >= 7u && memcmp(t_out, "Unknown", 7) == 0, "h4_ble_get_acl_denied");
    g_rptr_cli_non_serial = 0u;

    /* H3: Non-serial (BLE) companion CLI MUST NOT unpin fw.root or read wifi.pwd */
    {
        u8 cmd[96];
        cmd[0] = CMD_RUN_CLI_COMMAND;
        memcpy(cmd + 1, "set fw.root 1111111111111111111111111111111111111111111111111111111111111111", 76);
        send_cmd(t_node_a, cmd, 77u); /* serial=1 pins root */
        CHECK(t_out[3] == RESP_CODE_CLI_REPLY && memcmp(t_out + 4, "OK", 2) == 0, "h3_pin_root_serial");

        g_comp_cli_non_serial = 1u;
        memcpy(cmd + 1, "set fw.root off", 15);
        send_cmd(t_node_a, cmd, 16u);
        CHECK(t_out[3] == RESP_CODE_CLI_REPLY && memcmp(t_out + 4, "Error", 5) == 0, "h3_ble_unpin_denied");
        memcpy(cmd + 1, "get wifi.pwd", 12);
        send_cmd(t_node_a, cmd, 13u);
        CHECK(t_out[3] == RESP_CODE_CLI_REPLY && memcmp(t_out + 4, "Error", 5) == 0, "h3_ble_wifi_pwd_denied");
        g_comp_cli_non_serial = 0u;

        /* Clean up pinned root via serial */
        memcpy(cmd + 1, "set fw.root off", 15);
        send_cmd(t_node_a, cmd, 16u);
        CHECK(t_out[3] == RESP_CODE_CLI_REPLY && memcmp(t_out + 4, "OK", 2) == 0, "h3_unpin_serial_ok");
    }

    /* H5 + H6: Radio admin replay (same ts / after re-login) & ts==0 escalation MUST be rejected */
    {
        memset(g_rptr_admin_acl, 0, 16 * 40);
        g_rptr_admin_cnt = 0;
        strcpy((char *)(t_node_r + NODE_OFF_ADMIN_PASS), "adminsec");
        u8 shared_a[32], plain[40];
        CHECK_EQ(mc_ed25519_key_exchange(t_node_a + NODE_OFF_PRV_KEY, t_node_r + NODE_OFF_PUB_KEY, shared_a), 1u, "h5_ecdh");

        /* Login #1 at ts=1000 */
        wr_le32(plain, 1000u);
        memcpy(plain + 4, "adminsec", 9);
        memset(t_pkt1, 0, sizeof(t_pkt1));
        t_pkt1[PKT_OFF_HEADER] = (MC_PT_ANON_REQ << 2) | MC_ROUTE_DIRECT;
        t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_r[NODE_OFF_PUB_KEY];
        memcpy(t_pkt1 + PKT_OFF_PAYLOAD + 1, t_node_a + NODE_OFF_PUB_KEY, 32);
        u32 en = mc_encrypt_then_mac(shared_a, t_pkt1 + PKT_OFF_PAYLOAD + 33, plain, 13);
        wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(33 + en));
        CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "h5_login1_ok");

        /* Replay of exact same login packet MUST be rejected */
        CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 0u, "h5_login_replay_rejected");

        /* Radio admin CLI at ts=1005 executes */
        wr_le32(plain, 1005u);
        plain[4] = (MC_TXT_TYPE_CLI_COMMAND << 2);
        memcpy(plain + 5, "ver", 4);
        memset(t_pkt1, 0, sizeof(t_pkt1));
        t_pkt1[PKT_OFF_HEADER] = (MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT;
        t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_r[NODE_OFF_PUB_KEY];
        t_pkt1[PKT_OFF_PAYLOAD + 1] = t_node_a[NODE_OFF_PUB_KEY];
        en = mc_encrypt_then_mac(shared_a, t_pkt1 + PKT_OFF_PAYLOAD + 2, plain, 9);
        wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2 + en));
        memset(t_pkt2, 0, sizeof(t_pkt2));
        CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "h5_cmd1_ok");
        CHECK(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN) > 0u, "h5_cmd1_replied");

        /* Replay of exact same CLI command (ts==1005) MUST NOT produce a reply */
        memset(t_pkt2, 0, sizeof(t_pkt2));
        CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "h5_cmd1_replay_ignored");
        CHECK_EQ(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN), 0u, "h5_cmd1_replay_no_reply");

        /* Fresh re-login at ts=2000 MUST NOT allow replaying old ts=1005 command */
        u8 login2[128];
        memset(login2, 0, sizeof(login2));
        wr_le32(plain, 2000u);
        memcpy(plain + 4, "adminsec", 9);
        login2[PKT_OFF_HEADER] = (MC_PT_ANON_REQ << 2) | MC_ROUTE_DIRECT;
        login2[PKT_OFF_PAYLOAD + 0] = t_node_r[NODE_OFF_PUB_KEY];
        memcpy(login2 + PKT_OFF_PAYLOAD + 1, t_node_a + NODE_OFF_PUB_KEY, 32);
        en = mc_encrypt_then_mac(shared_a, login2 + PKT_OFF_PAYLOAD + 33, plain, 13);
        wr_le16(login2 + PKT_OFF_PAYLOAD_LEN, (u16)(33 + en));
        CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, login2, t_pkt2, 0), 1u, "h5_login2_ok");
        memset(t_pkt2, 0, sizeof(t_pkt2));
        CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "h5_cmd1_after_relogin_ignored");
        CHECK_EQ(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN), 0u, "h5_cmd1_after_relogin_no_reply");

        /* H6: Radio admin sending sender_ts == 0 MUST be ignored (and cannot escalate to serial) */
        wr_le32(plain, 0u);
        plain[4] = (MC_TXT_TYPE_CLI_COMMAND << 2);
        memcpy(plain + 5, "get prv.key", 12);
        en = mc_encrypt_then_mac(shared_a, t_pkt1 + PKT_OFF_PAYLOAD + 2, plain, 17);
        wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2 + en));
        memset(t_pkt2, 0, sizeof(t_pkt2));
        CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "h6_ts0_ignored");
        CHECK_EQ(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN), 0u, "h6_ts0_no_reply");
    }

    t_pass("security_regressions_h3_h4_h5_h6");
}

static void test_companion_path_widths(void) {
    init_node(t_node_a, SEED_A, "Receiver", MC_ADV_TYPE_CHAT);
    init_node(t_node_b, SEED_B, "Sender", MC_ADV_TYPE_CHAT);
    CHECK(mc_advert_build_packet(t_node_b, t_pkt1), "path width advert");
    u8 get[34] = { CMD_GET_ADVERT_PATH, 0u };
    memcpy(get + 2, t_node_b + NODE_OFF_PUB_KEY, 32u);
    for (u32 i = 0; i < MC_MAX_PATH_SIZE; ++i) t_pkt1[PKT_OFF_PATH + i] = (u8)(i + 1u);

    /* A three-byte path can carry 21 relays. Also cover zero hops and
     * the largest one- and two-byte paths. */
    static const struct { u8 descriptor, bytes; } paths[] = {
        { 0x81, 3 }, { 0x82, 6 }, { 0x90, 48 }, { 0x91, 51 }, { 0x95, 63 },
        { 0x80, 0 }, { 0x3f, 63 }, { 0x60, 64 }
    };
    for (u32 i = 0; i < sizeof(paths) / sizeof(paths[0]); ++i) {
        u8 desc = paths[i].descriptor;
        u32 bytes = paths[i].bytes;
        t_pkt1[PKT_OFF_PATH_LEN] = desc;
        mc_companion_rx_packet(t_node_a, t_pkt1, t_push, t_pkt2);
        CHECK_EQ(send_cmd(t_node_a, get, sizeof(get)), 9u + bytes, "advert path frame size");
        CHECK_EQ(t_out[3], RESP_CODE_ADVERT_PATH, "advert path response");
        CHECK_EQ(t_out[8], desc, "advert path descriptor");
        CHECK_MEM(t_out + 9, t_pkt1 + PKT_OFF_PATH, bytes, "exact advert path");

        /* Feed the reported path back into a direct send. */
        u8 raw[2u + MC_MAX_PATH_SIZE + 6u] = { CMD_SEND_RAW_DATA };
        memcpy(raw + 1, t_out + 8, 1u + bytes);
        memcpy(raw + 2u + bytes, "ABCDEF", 6u);
        send_cmd(t_node_a, raw, 2u + bytes + 6u);
        CHECK_EQ(t_out[3], RESP_CODE_OK, "send with reported path");
        CHECK_EQ(g_comp_tx_pkt[PKT_OFF_PATH_LEN], desc, "direct path descriptor");
        CHECK_MEM(g_comp_tx_pkt + PKT_OFF_PATH, t_pkt1 + PKT_OFF_PATH, bytes, "direct path");
        CHECK_EQ(rd_le16(g_comp_tx_pkt + PKT_OFF_PAYLOAD_LEN), 6u, "direct payload length");
        CHECK_MEM(g_comp_tx_pkt + PKT_OFF_PAYLOAD, "ABCDEF", 6u, "direct payload intact");
    }
    t_pass("companion_advert_path_and_direct_payload");

    /* Compare all packed lengths with the wire codec, including reserved
     * mode 3 and paths exceeding the 64-byte buffer. */
    memset(t_pkt3, 0, sizeof(t_pkt3));
    t_pkt3[PKT_OFF_HEADER] = (MC_PT_RAW_CUSTOM << 2) | MC_ROUTE_DIRECT;
    for (u32 d = 0; d < 256u; ++d) {
        t_pkt3[PKT_OFF_PATH_LEN] = (u8)d;
        i32 n = mc_packet_encode(t_pkt3, t_blob);
        u32 valid = 0u;
        u32 bytes = cmp_path_bytes((u8)d, &valid);
        CHECK_EQ(valid, n >= 0, "path validity matches packet codec");
        CHECK_EQ(bytes, n < 0 ? 0u : (u32)n - 2u, "path size matches packet codec");
    }
    t_pass("companion_path_size_matches_wire_codec");
}

/* ============================================================================
 * TEST 18: Companion Inbox Admission, Peer Dedup & TX Queue Backpressure
 *          (meshcore-rs PR #63, #64, #65, #66 parity)
 * ============================================================================ */
static void test_18_companion_admission_and_backpressure(void) {
    ALIGN4 u8 cmd[80];
    u8 shared[32], plain[128];

    init_node(t_node_a, SEED_A, "Alice", MC_ADV_TYPE_CHAT);
    init_node(t_node_b, SEED_B, "Bob",   MC_ADV_TYPE_CHAT);
    g_comp_contact_cnt = 0u;
    g_msgq_head = 0u;
    g_msgq_count = 0u;
    g_ui_msg_count = 0u;
    g_comp_fg_en = 0u;
    memset(g_comp_fg_state, 0, 912u);
    mc_mcep_queue_reset();
    mc_comp_txq_init(g_comp_txq);
    mc_ack_table_init(0);

    /* Add Alice and Bob as contacts */
    CHECK(mc_advert_build_packet(t_node_a, t_pkt1) != 0, "t18_adv_a");
    mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2);
    CHECK(mc_advert_build_packet(t_node_b, t_pkt1) != 0, "t18_adv_b");
    mc_companion_rx_packet(t_node_a, t_pkt1, t_push, t_pkt2);
    CHECK(mc_ed25519_key_exchange(t_node_a + NODE_OFF_PRV_KEY, t_node_b + NODE_OFF_PUB_KEY, shared) != 0, "t18_ecdh");

    /* --- 18a (PR #63): Full direct inbox rejects plain & signed texts with NO ACK & NO UI count --- */
    for (u32 i = 0u; i < COMP_MSGQ_SLOTS; i++) {
        wr_le32(plain, 1770000000u + i);
        plain[4] = (MC_TXT_TYPE_PLAIN << 2);
        plain[5] = (u8)('A' + (i & 15u));
        plain[6] = (u8)('0' + (i >> 4));
        memset(t_pkt1, 0, sizeof(t_pkt1));
        t_pkt1[PKT_OFF_HEADER] = (MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT;
        t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_b[NODE_OFF_PUB_KEY];
        t_pkt1[PKT_OFF_PAYLOAD + 1] = t_node_a[NODE_OFF_PUB_KEY];
        u32 en = mc_encrypt_then_mac(shared, t_pkt1 + PKT_OFF_PAYLOAD + 2, plain, 7u);
        wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2u + en));
        memset(t_pkt2, 0, sizeof(t_pkt2));
        CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 4u, "t18_fill_dm");
        CHECK(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN) >= 4u, "t18_fill_dm_ack");
    }
    CHECK_EQ(g_msgq_count, COMP_MSGQ_SLOTS, "t18_dm_full");
    u32 ui_before = g_ui_msg_count;

    /* (COMP_MSGQ_SLOTS+1)th plain DM -> dropped, NO ACK, NO UI ring increment */
    wr_le32(plain, 1770000400u);
    plain[4] = (MC_TXT_TYPE_PLAIN << 2);
    memcpy(plain + 5, "DROP", 4);
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT;
    t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_b[NODE_OFF_PUB_KEY];
    t_pkt1[PKT_OFF_PAYLOAD + 1] = t_node_a[NODE_OFF_PUB_KEY];
    u32 en = mc_encrypt_then_mac(shared, t_pkt1 + PKT_OFF_PAYLOAD + 2, plain, 9u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2u + en));
    memset(t_pkt2, 0, sizeof(t_pkt2));
    CHECK_EQ(mc_mesh_route_rx(t_node_b, t_pkt1), ROUTE_LOCAL, "t18_drop_plain_no_push_route");
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 0u, "t18_drop_plain_no_push");
    CHECK_EQ(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN), 0u, "t18_drop_plain_no_ack");
    CHECK_EQ(g_ui_msg_count, ui_before, "t18_drop_plain_no_ui");
    CHECK_EQ(g_msgq_count, COMP_MSGQ_SLOTS, "t18_drop_plain_qfull");

    /* (COMP_MSGQ_SLOTS+1)th signed DM -> dropped, NO ACK, NO UI ring increment */
    wr_le32(plain, 1770000401u);
    plain[4] = (MC_TXT_TYPE_SIGNED_PLAIN << 2);
    plain[5] = 0xAB; plain[6] = 0xAB; plain[7] = 0xAB; plain[8] = 0xAB;
    memcpy(plain + 9, "SDROP", 5);
    en = mc_encrypt_then_mac(shared, t_pkt1 + PKT_OFF_PAYLOAD + 2, plain, 14u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2u + en));
    memset(t_pkt2, 0, sizeof(t_pkt2));
    CHECK_EQ(mc_mesh_route_rx(t_node_b, t_pkt1), ROUTE_LOCAL, "t18_drop_signed_no_push_route");
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 0u, "t18_drop_signed_no_push");
    CHECK_EQ(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN), 0u, "t18_drop_signed_no_ack");
    CHECK_EQ(g_ui_msg_count, ui_before, "t18_drop_signed_no_ui");

    /* Free 1 slot -> next signed DM is accepted, counted, and ACKed */
    cmd[0] = CMD_SYNC_NEXT_MESSAGE;
    CHECK(send_cmd(t_node_b, cmd, 1) > 4u, "t18_pop_one");
    CHECK_EQ(g_msgq_count, COMP_MSGQ_SLOTS - 1u, "t18_q_minus1");
    memset(t_pkt2, 0, sizeof(t_pkt2));
    CHECK_EQ(mc_mesh_route_rx(t_node_b, t_pkt1), ROUTE_LOCAL, "t18_accept_after_room_route");
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 4u, "t18_accept_after_room");
    CHECK(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN) >= 4u, "t18_accept_ack");
    CHECK_EQ(g_ui_msg_count, ui_before + 1u, "t18_accept_ui");

    /* An accepted message must stay in the mesh dedup table. */
    CHECK_EQ(mc_mesh_route_rx(t_node_b, t_pkt1), ROUTE_DROP, "t18_retry_delivered_once");
    CHECK_EQ(g_msgq_count, COMP_MSGQ_SLOTS, "t18_retry_qfull");

    /* --- 18b (PR #63/#65): Channel-first eviction preserves DMs; full channel queue still admits peer data --- */
    g_msgq_head = 0u;
    g_msgq_count = 0u;
    /* 1 direct message + (COMP_MSGQ_SLOTS - 1) channel messages = COMP_MSGQ_SLOTS */
    wr_le32(plain, 1770000500u);
    plain[4] = (MC_TXT_TYPE_PLAIN << 2);
    memcpy(plain + 5, "KEEP", 4);
    en = mc_encrypt_then_mac(shared, t_pkt1 + PKT_OFF_PAYLOAD + 2, plain, 9u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2u + en));
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 4u, "t18_keep_dm");

    for (u32 i = 0u; i < (COMP_MSGQ_SLOTS - 1u); i++) {
        cmd[0] = CMD_SEND_CHANNEL_TXT_MSG; cmd[1] = 0; cmd[2] = 0;
        wr_le32(cmd + 3, 1770000600u + i);
        u32 tens = 0u, rem = i;
        while (rem >= 10u) { rem -= 10u; tens++; }
        cmd[7] = (u8)('c'); cmd[8] = (u8)('0' + tens); cmd[9] = (u8)('0' + rem);
        CHECK_EQ(send_cmd(t_node_a, cmd, 10u), 4u, "t18_ch_send");
        CHECK_EQ(mc_companion_rx_packet(t_node_b, g_comp_tx_pkt, t_push, t_pkt2), 4u, "t18_ch_rx");
    }
    CHECK_EQ(g_msgq_count, COMP_MSGQ_SLOTS, "t18_mixed_full");

    /* New DM evicts oldest channel message (c00), preserving KEEP */
    wr_le32(plain, 1770001000u);
    plain[4] = (MC_TXT_TYPE_PLAIN << 2);
    memcpy(plain + 5, "NEWDM", 5);
    en = mc_encrypt_then_mac(shared, t_pkt1 + PKT_OFF_PAYLOAD + 2, plain, 10u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(2u + en));
    memset(t_pkt2, 0, sizeof(t_pkt2));
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 4u, "t18_evict_chan_ok");
    CHECK(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN) >= 4u, "t18_evict_chan_ack");

    /* Peer data is admitted into isolated PDQ even while msgq is 100% full */
    cmd[0] = MCEP_OPCODE; cmd[1] = MCEP_SUB_SEND_PEER_DATA; cmd[2] = 0;
    wr_le32(cmd + 3, 1770000500u);
    memcpy(cmd + 7, t_node_b + NODE_OFF_PUB_KEY, 6);
    cmd[13] = 0x00; cmd[14] = 0x01;
    memcpy(cmd + 15, "ISO", 3);
    CHECK_EQ(send_cmd(t_node_a, cmd, 18u), 14u, "t18_pd_send_full_ch");
    memcpy(t_pkt3, g_comp_tx_pkt, PKT_STRUCT_SIZE);
    memset(t_pkt2, 0, sizeof(t_pkt2));
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt3, t_push, t_pkt2), 5u, "t18_pd_rx_full_ch");
    CHECK(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN) >= 4u, "t18_pd_ack_full_ch");

    /* First popped message from msgq MUST still be KEEP (direct text never evicted) */
    cmd[0] = CMD_SYNC_NEXT_MESSAGE;
    u32 slen = send_cmd(t_node_b, cmd, 1);
    CHECK(slen >= 20u, "t18_first_keep_len");
    CHECK_EQ(t_out[3], RESP_CODE_CONTACT_MSG_V3, "t18_first_is_dm");
    CHECK_MEM(t_out + slen - 4u, "KEEP", 4u, "t18_first_is_keep");
    /* Second popped message MUST be c01 (c00 was evicted) */
    slen = send_cmd(t_node_b, cmd, 1);
    CHECK_EQ(t_out[3], RESP_CODE_CHANNEL_MSG_V3, "t18_second_is_ch");
    CHECK_MEM(t_out + slen - 3u, "c01", 3u, "t18_c00_evicted");

    /* --- 18c (PR #64): Read-only lookup does NOT insert; commit happens only after admission --- */
    mc_mcep_queue_reset();
    memset(g_comp_fg_state, 0, 912u);
    CHECK_EQ(mc_flood_guard_peer_is_seen(g_comp_fg_state, t_node_a + NODE_OFF_PUB_KEY,
                                         1770000500u, 0x0100u, (const u8 *)"ISO", 3u), 0u, "t18_fg_readonly_1");
    CHECK_EQ(mc_flood_guard_peer_is_seen(g_comp_fg_state, t_node_a + NODE_OFF_PUB_KEY,
                                         1770000500u, 0x0100u, (const u8 *)"ISO", 3u), 0u, "t18_fg_readonly_2");
    memset(t_pkt2, 0, sizeof(t_pkt2));
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt3, t_push, t_pkt2), 5u, "t18_fg_first_rx");
    CHECK(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN) >= 4u, "t18_fg_first_ack");
    CHECK_EQ(mc_flood_guard_peer_is_seen(g_comp_fg_state, t_node_a + NODE_OFF_PUB_KEY,
                                         1770000500u, 0x0100u, (const u8 *)"ISO", 3u), 1u, "t18_fg_marked");
    /* Deliver to app, then retry arrives -> ACKed, NOT re-queued */
    cmd[0] = MCEP_OPCODE; cmd[1] = MCEP_SUB_SYNC_PEER_DATA;
    CHECK(send_cmd(t_node_b, cmd, 2) > 5u, "t18_fg_delivered");
    memset(t_pkt2, 0, sizeof(t_pkt2));
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt3, t_push, t_pkt2), 0u, "t18_fg_dup_no_push");
    CHECK(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN) >= 4u, "t18_fg_dup_acked");
    CHECK_EQ(send_cmd(t_node_b, cmd, 2), 5u, "t18_fg_dup_not_requeued");

    /* --- 18d (PR #66): Outbound TX queue full -> MCRS peer send errors without ACK, validation wins, pending login survives --- */
    mc_comp_txq_init(g_comp_txq);
    mc_ack_table_init(0);
    g_comp_pending_login = 0xCAFEBABEu;
    for (u32 i = 0u; i < 7u; i++) {
        memset(t_pkt1, 0, sizeof(t_pkt1));
        t_pkt1[PKT_OFF_HEADER] = (MC_PT_ACK << 2) | MC_ROUTE_DIRECT;
        wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, 4u);
        t_pkt1[PKT_OFF_PAYLOAD] = (u8)i;
        CHECK_EQ(mc_comp_txq_push(g_comp_txq, t_pkt1), 1u, "t18_txq_fill");
    }

    /* Full TX queue rejects MCRS SUB_SEND_PEER_DATA with ERR_CODE_TABLE_FULL */
    cmd[0] = MCEP_OPCODE; cmd[1] = MCEP_SUB_SEND_PEER_DATA; cmd[2] = 0;
    wr_le32(cmd + 3, 1770000900u);
    memcpy(cmd + 7, t_node_b + NODE_OFF_PUB_KEY, 6);
    cmd[13] = 0x00; cmd[14] = 0x01;
    memcpy(cmd + 15, "QFULL", 5);
    CHECK_EQ(send_cmd(t_node_a, cmd, 20u), 5u, "t18_mcrs_qfull_len");
    CHECK_EQ(t_out[3], RESP_CODE_ERR, "t18_mcrs_qfull_err");
    CHECK_EQ(t_out[4], ERR_CODE_TABLE_FULL, "t18_mcrs_qfull_code");

    /* Validation errors win over TABLE_FULL */
    cmd[13] = 0x00; cmd[14] = 0x00; /* app_id == 0 -> ILLEGAL_ARG */
    CHECK_EQ(send_cmd(t_node_a, cmd, 20u), 5u, "t18_mcrs_bad_app_len");
    CHECK_EQ(t_out[4], ERR_CODE_ILLEGAL_ARG, "t18_mcrs_bad_app_wins");

    cmd[13] = 0x00; cmd[14] = 0x01;
    memset(cmd + 7, 0xEE, 6); /* unknown contact -> NOT_FOUND */
    CHECK_EQ(send_cmd(t_node_a, cmd, 20u), 5u, "t18_mcrs_unk_len");
    CHECK_EQ(t_out[4], ERR_CODE_NOT_FOUND, "t18_mcrs_unk_wins");

    /* CMD_SEND_TXT_MSG unknown contact -> NOT_FOUND even when TX queue full */
    cmd[0] = CMD_SEND_TXT_MSG; cmd[1] = 0; cmd[2] = 0;
    wr_le32(cmd + 3, 1770000901u);
    memset(cmd + 7, 0xDD, 6);
    memcpy(cmd + 13, "Hi", 2);
    CHECK_EQ(send_cmd(t_node_a, cmd, 15u), 5u, "t18_txt_unk_len");
    CHECK_EQ(t_out[4], ERR_CODE_NOT_FOUND, "t18_txt_unk_wins");

    /* CMD_SEND_RAW_PACKET invalid frame -> ILLEGAL_ARG even when TX queue full */
    cmd[0] = CMD_SEND_RAW_PACKET; cmd[1] = 0; cmd[2] = 0xFF;
    CHECK_EQ(send_cmd(t_node_a, cmd, 3u), 5u, "t18_raw_bad_len");
    CHECK_EQ(t_out[4], ERR_CODE_ILLEGAL_ARG, "t18_raw_bad_wins");

    /* Rejected CMD_SEND_STATUS_REQ returns TABLE_FULL and preserves pending login */
    cmd[0] = CMD_SEND_STATUS_REQ;
    memcpy(cmd + 1, t_node_b + NODE_OFF_PUB_KEY, 32);
    CHECK_EQ(send_cmd(t_node_a, cmd, 33u), 5u, "t18_sreq_qfull_len");
    CHECK_EQ(t_out[4], ERR_CODE_TABLE_FULL, "t18_sreq_qfull_code");
    CHECK_EQ(g_comp_pending_login, 0xCAFEBABEu, "t18_pending_login_preserved");

    /* --- 18e (PR #57): Truncated CMD_SET_DEFAULT_FLOOD_SCOPE returns ILLEGAL_ARG without clearing --- */
    memset(cmd, 0, 48u);
    cmd[0] = CMD_SET_DEFAULT_FLOOD_SCOPE;
    memcpy(cmd + 1, "#omsk", 5);
    memset(cmd + 32, 0x5Au, 16);
    CHECK_EQ(send_cmd(t_node_a, cmd, 48u), 4u, "t18_scope_set_ok");
    CHECK_EQ(t_out[3], RESP_CODE_OK, "t18_scope_set_code");
    /* Truncated 2..47 byte frame must fail with ILLEGAL_ARG and keep existing scope */
    CHECK_EQ(send_cmd(t_node_a, cmd, 10u), 5u, "t18_scope_trunc_len");
    CHECK_EQ(t_out[3], RESP_CODE_ERR, "t18_scope_trunc_err");
    CHECK_EQ(t_out[4], ERR_CODE_ILLEGAL_ARG, "t18_scope_trunc_code");
    cmd[0] = CMD_GET_DEFAULT_FLOOD_SCOPE;
    CHECK_EQ(send_cmd(t_node_a, cmd, 1u), 51u, "t18_scope_preserved_len");
    CHECK_MEM(t_out + 4, "#omsk", 5, "t18_scope_preserved_name");
    /* Explicit 1-byte command clears scope */
    cmd[0] = CMD_SET_DEFAULT_FLOOD_SCOPE;
    CHECK_EQ(send_cmd(t_node_a, cmd, 1u), 4u, "t18_scope_clear_ok");

    /* Clean up queue */
    mc_comp_txq_init(g_comp_txq);
    g_comp_pending_login = 0u;
    g_msgq_head = 0u;
    g_msgq_count = 0u;
    t_pass("companion_admission_dedup_and_txq_backpressure");
}

/* ============================================================================
 * Test 19: Merged Upstream MeshCore DM/ACK Parity (#3573, #3903, #3946)
 * ============================================================================ */
static u8  t19_tx_log[8][260];
static u32 t19_tx_lens[8];
static u32 t19_tx_times[8];
static u32 t19_tx_cnt;
static u32 t19_cur_ms;

static u32 t19_radio_tx(const u8 *buf, u32 len) {
    if (t19_tx_cnt < 8u && len <= 260u) {
        memcpy(t19_tx_log[t19_tx_cnt], buf, len);
        t19_tx_lens[t19_tx_cnt] = len;
        t19_tx_times[t19_tx_cnt] = t19_cur_ms;
        t19_tx_cnt++;
    }
    return 0u;
}

typedef struct {
    u32  (*duty_allow)(void *duty_st, u32 now_ms, u32 airtime_ms, u32 factor);
    u32  (*radio_cad)(void);
    u32  (*radio_tx)(const u8 *buf, u32 len);
    void (*radio_set_rx)(void);
    void (*led_set)(u32 on);
    void (*log_write)(const u8 *buf, u32 len);
} T19TxOps;

static u8 t19_rptr_txq[2600] __attribute__((aligned(4)));

static void test_19_upstream_dm_ack_parity(void) {
    static const T19TxOps ops = { NULL, NULL, t19_radio_tx, NULL, NULL, NULL };

    init_node(t_node_a, SEED_A, "Alice19", MC_ADV_TYPE_CHAT);
    init_node(t_node_b, SEED_B, "Bob19", MC_ADV_TYPE_CHAT);
    wr_le32(t_node_a + NODE_OFF_RTC_SEC, 1770010000u);
    wr_le32(t_node_b + NODE_OFF_RTC_SEC, 1770010000u);
    wr_le32(t_node_a + NODE_OFF_UPTIME_MS, 5000u);
    wr_le32(t_node_b + NODE_OFF_UPTIME_MS, 5000u);

    g_comp_contact_cnt = 0u;
    g_msgq_head = 0u;
    g_msgq_count = 0u;
    mc_ack_table_init(0);
    mc_comp_txq_init(g_comp_txq);

    /* Add Bob to Alice's contacts with direct path [0x11, 0x22] */
    u8 cmd[160];
    memset(cmd, 0, sizeof(cmd));
    cmd[0] = CMD_ADD_UPDATE_CONTACT;
    memcpy(cmd + 1, t_node_b + NODE_OFF_PUB_KEY, 32);
    cmd[33] = MC_ADV_TYPE_CHAT;
    cmd[35] = 2u; /* 2-hop 1-byte path */
    cmd[36] = 0x11u;
    cmd[37] = 0x22u;
    memcpy(cmd + 100, "Bob19", 5);
    CHECK_EQ(send_cmd(t_node_a, cmd, 132u), 4u, "t19_add_bob");

    /* --- 19a (PR #3903): Flood ACK triggers 3000 ms reciprocal DIRECT MC_PT_PATH --- */
    cmd[0] = CMD_SEND_TXT_MSG; cmd[1] = MC_TXT_TYPE_PLAIN; cmd[2] = 0u;
    wr_le32(cmd + 3, 1770010010u);
    memcpy(cmd + 7, t_node_b + NODE_OFF_PUB_KEY, 6);
    memcpy(cmd + 13, "HelloBob", 8);
    CHECK_EQ(send_cmd(t_node_a, cmd, 21u), 13u, "t19_send_dm1");
    CHECK_EQ(t_out[3], RESP_CODE_SENT, "t19_dm1_sent");
    u32 ack1 = rd_le32(t_out + 5);
    CHECK(ack1 != 0u, "t19_ack1_nz");

    /* Bob replies with FLOOD ACK (path [0x33]) because Bob lost return path */
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_ACK << 2) | MC_ROUTE_FLOOD;
    t_pkt1[PKT_OFF_PATH_LEN] = 1u;
    t_pkt1[PKT_OFF_PATH] = 0x33u;
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, 4u);
    wr_le32(t_pkt1 + PKT_OFF_PAYLOAD, ack1);

    CHECK_EQ(mc_companion_rx_packet(t_node_a, t_pkt1, t_push, t_pkt2), 12u, "t19_flood_ack_rx");
    CHECK_EQ(t_push[3], PUSH_CODE_SEND_CONFIRMED, "t19_flood_ack_push");
    CHECK_EQ(rd_le32(t_push + 4), ack1, "t19_flood_ack_tag");
    CHECK_EQ(g_comp_rx_consumed, 1u, "t19_flood_ack_consumed");
    CHECK_EQ(g_comp_ack_delay_ms, 3000u, "t19_rpath_delay_3s");
    CHECK(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN) > 0u, "t19_rpath_built");
    CHECK_EQ(t_pkt2[PKT_OFF_HEADER], (MC_PT_PATH << 2) | MC_ROUTE_DIRECT, "t19_rpath_direct");
    CHECK_EQ(t_pkt2[PKT_OFF_PATH_LEN], 2u, "t19_rpath_out_plen");
    CHECK_EQ(t_pkt2[PKT_OFF_PATH + 0], 0x11u, "t19_rpath_out_h0");
    CHECK_EQ(t_pkt2[PKT_OFF_PATH + 1], 0x22u, "t19_rpath_out_h1");

    /* Switch contact table to Bob (with Alice as unknown-path contact) and deliver reciprocal PATH */
    g_comp_contact_cnt = 0u;
    memset(cmd, 0, sizeof(cmd));
    cmd[0] = CMD_ADD_UPDATE_CONTACT;
    memcpy(cmd + 1, t_node_a + NODE_OFF_PUB_KEY, 32);
    cmd[33] = MC_ADV_TYPE_CHAT;
    cmd[35] = OUT_PATH_UNKNOWN;
    memcpy(cmd + 100, "Alice19", 7);
    CHECK_EQ(send_cmd(t_node_b, cmd, 132u), 4u, "t19_add_alice");

    t_pkt2[PKT_OFF_PATH_LEN] = 0u; /* arrived at Bob after relays popped hops */
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt2, t_push, t_pkt3), 36u, "t19_bob_rpath_rx");
    CHECK_EQ(t_push[3], PUSH_CODE_PATH_UPDATED, "t19_bob_path_upd_push");
    CHECK_EQ(g_comp_contacts[0 * COMP_CONT_STRIDE + 66], 1u, "t19_bob_learned_plen");
    CHECK_EQ(g_comp_contacts[0 * COMP_CONT_STRIDE + 68], 0x33u, "t19_bob_learned_h0");
    /* Direct PATH must NOT trigger another reciprocal PATH (no ping-pong) */
    CHECK_EQ(rd_le16(t_pkt3 + PKT_OFF_PAYLOAD_LEN), 0u, "t19_bob_no_pingpong");

    /* Direct ACK must NOT trigger reciprocal PATH retry */
    g_comp_contact_cnt = 0u;
    memset(cmd, 0, sizeof(cmd));
    cmd[0] = CMD_ADD_UPDATE_CONTACT;
    memcpy(cmd + 1, t_node_b + NODE_OFF_PUB_KEY, 32);
    cmd[33] = MC_ADV_TYPE_CHAT;
    cmd[35] = 2u; cmd[36] = 0x11u; cmd[37] = 0x22u;
    memcpy(cmd + 100, "Bob19", 5);
    CHECK_EQ(send_cmd(t_node_a, cmd, 132u), 4u, "t19_readd_bob");

    cmd[0] = CMD_SEND_TXT_MSG; cmd[1] = MC_TXT_TYPE_PLAIN; cmd[2] = 0u;
    wr_le32(cmd + 3, 1770010020u);
    memcpy(cmd + 7, t_node_b + NODE_OFF_PUB_KEY, 6);
    memcpy(cmd + 13, "DirectOK", 8);
    CHECK_EQ(send_cmd(t_node_a, cmd, 21u), 13u, "t19_send_dm2");
    u32 ack2 = rd_le32(t_out + 5);

    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_ACK << 2) | MC_ROUTE_DIRECT;
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, 4u);
    wr_le32(t_pkt1 + PKT_OFF_PAYLOAD, ack2);
    CHECK_EQ(mc_companion_rx_packet(t_node_a, t_pkt1, t_push, t_pkt2), 12u, "t19_dir_ack_rx");
    CHECK_EQ(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN), 0u, "t19_dir_ack_no_rpath");

    /* --- 19b (PR #3573): Companion Multipart ACK RX + Inner-ACK Dedup + TX Timing --- */
    cmd[0] = CMD_SEND_TXT_MSG; cmd[1] = MC_TXT_TYPE_PLAIN; cmd[2] = 0u;
    wr_le32(cmd + 3, 1770010030u);
    memcpy(cmd + 7, t_node_b + NODE_OFF_PUB_KEY, 6);
    memcpy(cmd + 13, "MultiAck", 8);
    CHECK_EQ(send_cmd(t_node_a, cmd, 21u), 13u, "t19_send_dm3");
    u32 ack3 = rd_le32(t_out + 5);

    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_MULTIPART << 2) | MC_ROUTE_DIRECT;
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, 5u);
    t_pkt1[PKT_OFF_PAYLOAD + 0] = (u8)((1u << 4) | MC_PT_ACK);
    wr_le32(t_pkt1 + PKT_OFF_PAYLOAD + 1, ack3);

    CHECK_EQ(mc_mesh_route_rx(t_node_a, t_pkt1), ROUTE_LOCAL, "t19_mp_ack_route_local");
    CHECK_EQ(mc_companion_rx_packet(t_node_a, t_pkt1, t_push, t_pkt2), 12u, "t19_mp_ack_rx");
    CHECK_EQ(t_push[3], PUSH_CODE_SEND_CONFIRMED, "t19_mp_ack_push");
    CHECK_EQ(rd_le32(t_push + 4), ack3, "t19_mp_ack_tag");
    CHECK_EQ(g_comp_rx_consumed, 1u, "t19_mp_ack_consumed");

    /* Subsequent plain ACK with same inner ACK bytes is deduplicated by SeenTable */
    memset(t_pkt2, 0, sizeof(t_pkt2));
    t_pkt2[PKT_OFF_HEADER] = (MC_PT_ACK << 2) | MC_ROUTE_DIRECT;
    wr_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN, 4u);
    wr_le32(t_pkt2 + PKT_OFF_PAYLOAD, ack3);
    CHECK_EQ(mc_mesh_route_rx(t_node_a, t_pkt2), ROUTE_DROP, "t19_plain_ack_deduped");

    /* Companion TX queue: multi_acks=1 sends MULTIPART at +200ms and plain ACK at +500ms,
     * while an immediate packet pushed afterward is NOT head-of-line blocked. */
    mc_comp_txq_init(g_comp_txq);
    t19_tx_cnt = 0u;
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_ACK << 2) | MC_ROUTE_DIRECT;
    t_pkt1[PKT_OFF_PATH_LEN] = 1u;
    t_pkt1[PKT_OFF_PATH] = 0x55u;
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, 4u);
    wr_le32(t_pkt1 + PKT_OFF_PAYLOAD, 0xAABBCCDDu);
    CHECK_EQ(mc_comp_txq_push_ack(g_comp_txq, t_pkt1, 1000u, 200u, 1u), 2u, "t19_comp_mp_push");

    /* Immediate packet should fire at t=1050ms without waiting for the 1200ms ACK */
    memset(t_pkt2, 0, sizeof(t_pkt2));
    t_pkt2[PKT_OFF_HEADER] = (MC_PT_RAW_CUSTOM << 2) | MC_ROUTE_DIRECT;
    wr_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN, 2u);
    t_pkt2[PKT_OFF_PAYLOAD] = 0x99u;
    CHECK_EQ(mc_comp_txq_push(g_comp_txq, t_pkt2), 1u, "t19_comp_imm_push");

    t19_cur_ms = 1050u;
    CHECK_EQ(mc_comp_txq_poll(g_comp_txq, t_node_a, t19_cur_ms, NULL, &ops, NULL), 1u, "t19_imm_fires");
    CHECK_EQ(mc_comp_txq_poll(g_comp_txq, t_node_a, 1199u, NULL, &ops, NULL), 0u, "t19_mp_not_early");
    t19_cur_ms = 1200u;
    CHECK_EQ(mc_comp_txq_poll(g_comp_txq, t_node_a, t19_cur_ms, NULL, &ops, NULL), 1u, "t19_mp_fires_200");
    CHECK_EQ(mc_comp_txq_poll(g_comp_txq, t_node_a, 1499u, NULL, &ops, NULL), 0u, "t19_ack_gap_300");
    t19_cur_ms = 1500u;
    CHECK_EQ(mc_comp_txq_poll(g_comp_txq, t_node_a, t19_cur_ms, NULL, &ops, NULL), 1u, "t19_ack_fires_500");
    CHECK_EQ(t19_tx_cnt, 3u, "t19_comp_tx3");
    CHECK_EQ((t19_tx_log[0][0] >> 2) & 0x0Fu, MC_PT_RAW_CUSTOM, "t19_tx0_imm");
    CHECK_EQ((t19_tx_log[1][0] >> 2) & 0x0Fu, MC_PT_MULTIPART, "t19_tx1_mp");
    CHECK_EQ((t19_tx_log[2][0] >> 2) & 0x0Fu, MC_PT_ACK, "t19_tx2_ack");
    CHECK_EQ(t19_tx_times[2] - t19_tx_times[1], 300u, "t19_comp_300ms_gap");

    /* --- 19c (PR #3573): Repeater Direct ACK & Multipart Forwarding Timing --- */
    u8 cli_out[64];
    mc_repeater_cli(t_node_b, (const u8 *)"set direct.txdelay 1.0", 22u, cli_out, sizeof(cli_out));
    mc_repeater_cli(t_node_b, (const u8 *)"set multi.acks 1", 16u, cli_out, sizeof(cli_out));
    mc_txq_init(t19_rptr_txq);
    t19_tx_cnt = 0u;

    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_ACK << 2) | MC_ROUTE_DIRECT;
    t_pkt1[PKT_OFF_PATH_LEN] = 1u;
    t_pkt1[PKT_OFF_PATH] = 0x77u;
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, 4u);
    wr_le32(t_pkt1 + PKT_OFF_PAYLOAD, 0x11223344u);

    u32 d_dir = mc_txq_calc_delay_ms(t_node_b, t_pkt1, ROUTE_FORWARD_DIRECT, 11u);
    CHECK(d_dir > 0u, "t19_rptr_ddir_nz");
    CHECK_EQ(mc_txq_enqueue_direct_ack(t19_rptr_txq, t_node_b, t_pkt1, NULL, 2000u, d_dir, 0x01u, NULL), 2u, "t19_rptr_ack_enq");
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, 2000u + d_dir - 1u, NULL, &ops), 0u, "t19_rptr_ack_not_zero_delay");
    t19_cur_ms = 2000u + d_dir;
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, t19_cur_ms, NULL, &ops), 1u, "t19_rptr_mp_fires");
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, 2000u + d_dir + 299u, NULL, &ops), 0u, "t19_rptr_gap_held");
    t19_cur_ms = 2000u + d_dir + 300u;
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, t19_cur_ms, NULL, &ops), 1u, "t19_rptr_final_fires");
    CHECK_EQ(t19_tx_cnt, 2u, "t19_rptr_tx2");
    CHECK_EQ((t19_tx_log[0][0] >> 2) & 0x0Fu, MC_PT_MULTIPART, "t19_rptr_tx0_mp");
    CHECK_EQ((t19_tx_log[1][0] >> 2) & 0x0Fu, MC_PT_ACK, "t19_rptr_tx1_ack");
    CHECK_EQ(t19_tx_times[1] - t19_tx_times[0], 300u, "t19_rptr_300ms_gap");

    /* Multipart ACK forward adds (remaining + 1) * 300 ms on top of direct.txdelay */
    mc_txq_init(t19_rptr_txq);
    t19_tx_cnt = 0u;
    memset(t_pkt2, 0, sizeof(t_pkt2));
    t_pkt2[PKT_OFF_HEADER] = (MC_PT_MULTIPART << 2) | MC_ROUTE_DIRECT;
    t_pkt2[PKT_OFF_PATH_LEN] = 1u;
    t_pkt2[PKT_OFF_PATH] = 0x77u;
    wr_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN, 5u);
    t_pkt2[PKT_OFF_PAYLOAD + 0] = (u8)((1u << 4) | MC_PT_ACK); /* remaining = 1 -> +600 ms */
    wr_le32(t_pkt2 + PKT_OFF_PAYLOAD + 1, 0x55667788u);

    CHECK_EQ(mc_txq_enqueue_direct_ack(t19_rptr_txq, t_node_b, t_pkt2, NULL, 5000u, d_dir, 0x01u, NULL), 2u, "t19_rptr_mp_enq");
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, 5000u + d_dir + 599u, NULL, &ops), 0u, "t19_rptr_mp_delay_held");
    t19_cur_ms = 5000u + d_dir + 600u;
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, t19_cur_ms, NULL, &ops), 1u, "t19_rptr_mp_fwd1");
    t19_cur_ms = 5000u + d_dir + 900u;
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, t19_cur_ms, NULL, &ops), 1u, "t19_rptr_mp_fwd2");
    CHECK_EQ(t19_tx_times[1] - t19_tx_times[0], 300u, "t19_rptr_mp_300ms_gap");

    /* Restore CLI defaults */
    mc_repeater_cli(t_node_b, (const u8 *)"set multi.acks 0", 16u, cli_out, sizeof(cli_out));
    mc_repeater_cli(t_node_b, (const u8 *)"set direct.txdelay 0.5", 22u, cli_out, sizeof(cli_out));

    /* --- 19d (PR #3946): Ignore adverts with ADV_TYPE_NONE (0) --- */
    u32 cnt_before = g_comp_contact_cnt;
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_ADVERT << 2) | MC_ROUTE_FLOOD;
    memset(t_pkt1 + PKT_OFF_PAYLOAD, 0x42u, 32u); /* fake pubkey */
    wr_le32(t_pkt1 + PKT_OFF_PAYLOAD + 32u, 1770010099u);
    t_pkt1[PKT_OFF_PAYLOAD + 100u] = (u8)(MC_ADV_TYPE_NONE | MC_ADV_NAME_MASK);
    memcpy(t_pkt1 + PKT_OFF_PAYLOAD + 101u, "Ghost", 5u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, 106u);

    CHECK_EQ(mc_companion_rx_packet(t_node_a, t_pkt1, t_push, t_pkt2), 0u, "t19_adv_none_rx_drop");
    CHECK_EQ(g_comp_contact_cnt, cnt_before, "t19_adv_none_no_slot");
    mc_companion_upsert_advert(t_node_a, t_pkt1);
    CHECK_EQ(g_comp_contact_cnt, cnt_before, "t19_adv_none_upsert_drop");

    mc_comp_txq_init(g_comp_txq);
    t_pass("upstream_dm_ack_parity_3573_3903_3946");
}

/* ============================================================================
 * Test 20: PR #2670 Direct Resend w/ Echo-Cancel + PR #3260 + PR #2569 Refined
 * ============================================================================ */
static u32 t20_resend_busy_flag;
static u32 t20_resend_busy_calls;
static u32 t20_cad_busy_flag;
static u32 t20_cad_calls;

static u32 t20_resend_busy_cb(void) {
    t20_resend_busy_calls++;
    return t20_resend_busy_flag;
}

static u32 t20_cad_cb(void) {
    t20_cad_calls++;
    return t20_cad_busy_flag;
}

static void test_20_direct_resend_and_ack_reliability(void) {
    static const T19TxOps ops_nocad = { NULL, NULL, t19_radio_tx, NULL, NULL, NULL };
    static const T19TxOps ops_cad   = { NULL, t20_cad_cb, t19_radio_tx, NULL, NULL, NULL };

    init_node(t_node_a, SEED_A, "Alice20", MC_ADV_TYPE_CHAT);
    init_node(t_node_b, SEED_B, "Bob20",   MC_ADV_TYPE_REPEATER);
    wr_le32(t_node_a + NODE_OFF_RTC_SEC, 1770020000u);
    wr_le32(t_node_b + NODE_OFF_RTC_SEC, 1770020000u);
    wr_le32(t_node_a + NODE_OFF_UPTIME_MS, 5000u);
    wr_le32(t_node_b + NODE_OFF_UPTIME_MS, 5000u);
    mc_stats_reset(t_node_b);

    /* --- 20a: CLI get/set max.resend & CMD_SET_OTHER_PARAMS byte 5 --- */
    u8 cli_out[96];
    u32 clen = mc_repeater_cli(t_node_b, (const u8 *)"get max.resend", 14u, cli_out, sizeof(cli_out));
    cli_out[clen] = 0;
    CHECK(clen >= 10u && memcmp(cli_out, "> 2, resends 0/0 (0%)", 21u) == 0, "t20_max_resend_def");

    clen = mc_repeater_cli(t_node_b, (const u8 *)"set max.resend 4", 16u, cli_out, sizeof(cli_out));
    cli_out[clen] = 0;
    CHECK(clen >= 5u && memcmp(cli_out, "ERROR", 5u) == 0, "t20_max_resend_reject4");

    clen = mc_repeater_cli(t_node_b, (const u8 *)"set max.resend 0", 16u, cli_out, sizeof(cli_out));
    CHECK(clen == 2u && memcmp(cli_out, "OK", 2u) == 0, "t20_max_resend_set0");
    clen = mc_repeater_cli(t_node_b, (const u8 *)"get max.resend", 14u, cli_out, sizeof(cli_out));
    CHECK(clen == 3u && memcmp(cli_out, "> 0", 3u) == 0, "t20_max_resend_get0_plain");

    /* CMD_SET_OTHER_PARAMS optional 5th data byte sets max_resend_attempts */
    u8 cmd[160];
    cmd[0] = CMD_SET_OTHER_PARAMS;
    cmd[1] = 0u; cmd[2] = 0u; cmd[3] = 0u; cmd[4] = 0u; cmd[5] = 3u;
    CHECK_EQ(send_cmd(t_node_a, cmd, 6u), 4u, "t20_other_params_mr3");
    clen = mc_repeater_cli(t_node_b, (const u8 *)"get max.resend", 14u, cli_out, sizeof(cli_out));
    CHECK(clen >= 4u && memcmp(cli_out, "> 3,", 4u) == 0, "t20_max_resend_from_cmd");
    mc_repeater_cli(t_node_b, (const u8 *)"set max.resend 2", 16u, cli_out, sizeof(cli_out));

    /* --- 20b: Cancel window formula --- */
    CHECK_EQ(mc_txq_resend_window_ms(50u, 1u), 1640u, "t20_win_50_a1");
    CHECK_EQ(mc_txq_resend_window_ms(50u, 2u), 1650u, "t20_win_50_a2_cap");
    CHECK_EQ(mc_txq_resend_window_ms(300u, 1u), 2140u, "t20_win_300_a1");
    CHECK_EQ(mc_txq_resend_window_ms(300u, 2u), 2240u, "t20_win_300_a2");
    CHECK_EQ(mc_txq_resend_window_ms(300u, 3u), 2340u, "t20_win_300_a3");

    /* --- 20c: Dedicated 64-entry ACK dedup table (5-byte key, flood table untouched) --- */
    mc_stats_reset(t_node_b);
    memset(t_node_b + NODE_OFF_SEEN, 0, SEEN_STRUCT_SIZE);
    u32 seen_before = rd_le32(t_node_b + NODE_OFF_SEEN + SEEN_OFF_COUNT);
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_ACK << 2) | MC_ROUTE_DIRECT;
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, 6u);
    t_pkt1[PKT_OFF_PAYLOAD + 0] = 0x11u; t_pkt1[PKT_OFF_PAYLOAD + 1] = 0x22u;
    t_pkt1[PKT_OFF_PAYLOAD + 2] = 0x33u; t_pkt1[PKT_OFF_PAYLOAD + 3] = 0x44u;
    t_pkt1[PKT_OFF_PAYLOAD + 4] = 0x00u; /* attempt 0 */
    t_pkt1[PKT_OFF_PAYLOAD + 5] = 0xAAu; /* rand byte 1 */
    CHECK_EQ(mc_mesh_route_rx(t_node_b, t_pkt1), ROUTE_LOCAL, "t20_ack6_first");
    /* Same CRC + attempt, different random 6th byte -> deduplicated */
    t_pkt1[PKT_OFF_PAYLOAD + 5] = 0xBBu;
    CHECK_EQ(mc_mesh_route_rx(t_node_b, t_pkt1), ROUTE_DROP, "t20_ack6_rand_dedup");
    /* Same CRC + attempt 4 (5th byte differs) -> NOT deduplicated */
    t_pkt1[PKT_OFF_PAYLOAD + 4] = 0x04u;
    CHECK_EQ(mc_mesh_route_rx(t_node_b, t_pkt1), ROUTE_LOCAL, "t20_ack6_att4_distinct");
    /* Flood seen table was NOT touched by ACKs */
    CHECK_EQ(rd_le32(t_node_b + NODE_OFF_SEEN + SEEN_OFF_COUNT), seen_before, "t20_ack_no_seen_evict");

    /* --- 20d: DIRECT resend scheduling + strictly-downstream echo cancellation --- */
    mc_stats_reset(t_node_b);
    mc_txq_init(t19_rptr_txq);
    t19_tx_cnt = 0u;
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT;
    t_pkt1[PKT_OFF_PATH_LEN] = 2u;
    t_pkt1[PKT_OFF_PATH + 0] = 0xAAu;
    t_pkt1[PKT_OFF_PATH + 1] = 0xBBu;
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, 12u);
    t_pkt1[PKT_OFF_PAYLOAD + 0] = 0x5Au;

    CHECK_EQ(mc_txq_enqueue(t19_rptr_txq, t_node_b, t_pkt1, NULL, 1000u, 0u, 0x01u, NULL), 1u, "t20_enq_dir");
    t19_cur_ms = 1000u;
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, 1000u, NULL, &ops_nocad), 1u, "t20_dir_tx0");
    CHECK_EQ(g_rptr_txq_len, 1u, "t20_dir_resend_queued");
    CHECK_EQ(rd_le32(t_node_b + NODE_OFF_FWD_COUNT), 1u, "t20_dir_fwd1");

    /* Upstream copy (3 hops, first hop != us) must NOT cancel queued 2-hop resend */
    memcpy(t_pkt2, t_pkt1, sizeof(t_pkt1));
    t_pkt2[PKT_OFF_PATH_LEN] = 3u;
    t_pkt2[PKT_OFF_PATH + 0] = (u8)(t_node_b[NODE_OFF_PUB_KEY] ^ 0xFFu);
    t_pkt2[PKT_OFF_PATH + 1] = 0xAAu;
    t_pkt2[PKT_OFF_PATH + 2] = 0xBBu;
    CHECK_EQ(mc_txq_cancel_on_rx(t19_rptr_txq, t_node_b, t_pkt2, NULL), 0u, "t20_upstream_no_cancel");
    CHECK_EQ(g_rptr_txq_len, 1u, "t20_upstream_kept");

    /* Same-hop copy (2 hops) must NOT cancel */
    CHECK_EQ(mc_txq_cancel_on_rx(t19_rptr_txq, t_node_b, t_pkt1, NULL), 0u, "t20_samehop_no_cancel");
    CHECK_EQ(g_rptr_txq_len, 1u, "t20_samehop_kept");

    /* Downstream copy (1 hop [0xBB]) DOES cancel */
    memcpy(t_pkt2, t_pkt1, sizeof(t_pkt1));
    t_pkt2[PKT_OFF_PATH_LEN] = 1u;
    t_pkt2[PKT_OFF_PATH + 0] = 0xBBu;
    CHECK_EQ(mc_txq_cancel_on_rx(t19_rptr_txq, t_node_b, t_pkt2, NULL), 2u, "t20_downstream_cancels");
    CHECK_EQ(g_rptr_txq_len, 0u, "t20_downstream_cleared");

    /* --- 20e: Uncancelled DIRECT fires 2 resends + updates resend ratio --- */
    mc_stats_reset(t_node_b);
    mc_txq_init(t19_rptr_txq);
    t19_tx_cnt = 0u;
    CHECK_EQ(mc_txq_enqueue(t19_rptr_txq, t_node_b, t_pkt1, NULL, 1000u, 0u, 0x01u, NULL), 1u, "t20_e_enq");
    u32 air1 = mc_radio_airtime_ms(t_node_b + NODE_OFF_RADIO, 16u);
    u32 w1   = mc_txq_resend_window_ms(air1, 1u);
    u32 w2   = mc_txq_resend_window_ms(air1, 2u);
    t19_cur_ms = 1000u;
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, t19_cur_ms, NULL, &ops_nocad), 1u, "t20_e_tx0");
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, 1000u + w1 - 1u, NULL, &ops_nocad), 0u, "t20_e_w1_held");
    t19_cur_ms = 1000u + w1;
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, t19_cur_ms, NULL, &ops_nocad), 1u, "t20_e_tx1");
    CHECK_EQ(g_rptr_txq_len, 1u, "t20_e_q_after_r1");
    t19_cur_ms = 1000u + w1 + w2;
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, t19_cur_ms, NULL, &ops_nocad), 1u, "t20_e_tx2");
    CHECK_EQ(g_rptr_txq_len, 0u, "t20_e_done");
    CHECK_EQ(t19_tx_cnt, 3u, "t20_e_3tx");
    CHECK_EQ(rd_le32(t_node_b + NODE_OFF_FWD_COUNT), 1u, "t20_e_fwd_once");
    clen = mc_repeater_cli(t_node_b, (const u8 *)"get max.resend", 14u, cli_out, sizeof(cli_out));
    cli_out[clen] = 0;
    CHECK(memcmp(cli_out, "> 2, resends 2/3 (66%)", 22u) == 0, "t20_e_ratio");

    /* --- 20f: Non-invasive LBT gate, per-hop {120,240,360}ms recheck, 4s drop (never forced) --- */
    mc_repeater_cli(t_node_b, (const u8 *)"set cad on", 10u, cli_out, sizeof(cli_out));
    mc_txq_init(t19_rptr_txq);
    mc_txq_set_resend_busy_cb(t19_rptr_txq, t20_resend_busy_cb);
    t19_tx_cnt = 0u;
    t20_resend_busy_flag = 1u; t20_resend_busy_calls = 0u;
    t20_cad_busy_flag = 0u;    t20_cad_calls = 0u;
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT;
    t_pkt1[PKT_OFF_PATH_LEN] = 1u; /* 1 % 3 = 1 -> 240ms recheck bucket */
    t_pkt1[PKT_OFF_PATH + 0] = 0xDDu;
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, 12u);
    t_pkt1[PKT_OFF_PAYLOAD + 0] = 0x6Bu;
    u32 air_f = mc_radio_airtime_ms(t_node_b + NODE_OFF_RADIO, 15u);
    u32 wf1   = mc_txq_resend_window_ms(air_f, 1u);

    CHECK_EQ(mc_txq_enqueue(t19_rptr_txq, t_node_b, t_pkt1, NULL, 1000u, 0u, 0x05u, NULL), 1u, "t20_f_enq");
    t19_cur_ms = 1000u;
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, 1000u, NULL, &ops_cad), 1u, "t20_f_tx0");
    CHECK_EQ(t20_cad_calls, 1u, "t20_f_primary_uses_cad");
    CHECK_EQ(t20_resend_busy_calls, 0u, "t20_f_primary_no_lbt");

    /* At t_due, resend uses non-invasive resend_busy (NOT radio_cad) and backs off by 240ms */
    u32 t_due = 1000u + wf1;
    t20_cad_busy_flag = 1u;
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, t_due, NULL, &ops_cad), 0u, "t20_f_busy1");
    CHECK_EQ(t20_resend_busy_calls, 1u, "t20_f_lbt_called");
    CHECK_EQ(t20_cad_calls, 1u, "t20_f_no_cad_during_lbt");
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, t_due + 239u, NULL, &ops_cad), 0u, "t20_f_240_held");
    CHECK_EQ(t20_resend_busy_calls, 1u, "t20_f_not_rechecked_early");
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, t_due + 240u, NULL, &ops_cad), 0u, "t20_f_240_recheck");
    CHECK_EQ(t20_resend_busy_calls, 2u, "t20_f_rechecked_at_240");

    /* Past the busy deadline, drop the resend without leaving RX for CAD. */
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, t_due + 4100u, NULL, &ops_cad), 0u, "t20_f_4s_drop");
    CHECK_EQ(t20_cad_calls, 1u, "t20_f_no_final_cad");
    CHECK_EQ(g_rptr_txq_len, 0u, "t20_f_dropped");
    CHECK_EQ(t19_tx_cnt, 1u, "t20_f_never_forced");
    mc_repeater_cli(t_node_b, (const u8 *)"set cad off", 11u, cli_out, sizeof(cli_out));

    /* Primary send (sending_attempts==0) preempts an already-due resend (sending_attempts>0) */
    mc_txq_init(t19_rptr_txq);
    t19_tx_cnt = 0u;
    CHECK_EQ(mc_txq_enqueue(t19_rptr_txq, t_node_b, t_pkt1, NULL, 1000u, 0u, 0x01u, NULL), 1u, "t20_f_pri_enq1");
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, 1000u, NULL, &ops_nocad), 1u, "t20_f_pri_tx1");
    /* Queue a fresh primary GRP_TXT due at t=5000 while resend of t_pkt1 is already due earlier */
    memset(t_pkt2, 0, sizeof(t_pkt2));
    t_pkt2[PKT_OFF_HEADER] = (MC_PT_GRP_TXT << 2) | MC_ROUTE_FLOOD;
    wr_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN, 8u);
    CHECK_EQ(mc_txq_enqueue(t19_rptr_txq, t_node_b, t_pkt2, NULL, 5000u, 0u, 0u, NULL), 1u, "t20_f_pri_enq2");
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, 5000u, NULL, &ops_nocad), 1u, "t20_f_pri_preempt");
    CHECK_EQ((t19_tx_log[1][0] >> 2) & 0x0Fu, MC_PT_GRP_TXT, "t20_f_pri_primary_first");

    /* --- 20g: Per-next-hop echo feedback (3 misses -> cap to 1 resend; echo restores 2) --- */
    mc_txq_init(t19_rptr_txq);
    t19_tx_cnt = 0u;
    t_pkt1[PKT_OFF_PATH + 0] = 0xCCu;
    u32 tm = 10000u;
    for (u32 k = 0u; k < 3u; k++) {
        t_pkt1[PKT_OFF_PAYLOAD + 1] = (u8)(0x10u + k);
        CHECK_EQ(mc_txq_enqueue(t19_rptr_txq, t_node_b, t_pkt1, NULL, tm, 0u, 0x01u, NULL), 1u, "t20_g_enq");
        CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, tm, NULL, &ops_nocad), 1u, "t20_g_p0");
        tm += 5000u;
        CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, tm, NULL, &ops_nocad), 1u, "t20_g_r1");
        tm += 5000u;
        CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, tm, NULL, &ops_nocad), 1u, "t20_g_r2");
        CHECK_EQ(g_rptr_txq_len, 0u, "t20_g_empty");
        tm += 1000u;
    }
    /* 4th packet to 0xCC must be capped to 1 resend (2 TXs total) */
    t19_tx_cnt = 0u;
    t_pkt1[PKT_OFF_PAYLOAD + 1] = 0x20u;
    CHECK_EQ(mc_txq_enqueue(t19_rptr_txq, t_node_b, t_pkt1, NULL, tm, 0u, 0x01u, NULL), 1u, "t20_g_enq4");
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, tm, NULL, &ops_nocad), 1u, "t20_g_p4");
    tm += 5000u;
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, tm, NULL, &ops_nocad), 1u, "t20_g_r4_1");
    CHECK_EQ(g_rptr_txq_len, 0u, "t20_g_capped_at_1");
    CHECK_EQ(t19_tx_cnt, 2u, "t20_g_2tx_only");

    /* 5th packet: overhear downstream echo -> restores full 2 resends on 6th packet */
    tm += 1000u;
    t_pkt1[PKT_OFF_PAYLOAD + 1] = 0x21u;
    CHECK_EQ(mc_txq_enqueue(t19_rptr_txq, t_node_b, t_pkt1, NULL, tm, 0u, 0x01u, NULL), 1u, "t20_g_enq5");
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, tm, NULL, &ops_nocad), 1u, "t20_g_p5");
    memcpy(t_pkt2, t_pkt1, sizeof(t_pkt1));
    t_pkt2[PKT_OFF_PATH_LEN] = 0u;
    CHECK_EQ(mc_txq_cancel_on_rx(t19_rptr_txq, t_node_b, t_pkt2, NULL), 2u, "t20_g_echo5");

    tm += 1000u;
    t19_tx_cnt = 0u;
    t_pkt1[PKT_OFF_PAYLOAD + 1] = 0x22u;
    CHECK_EQ(mc_txq_enqueue(t19_rptr_txq, t_node_b, t_pkt1, NULL, tm, 0u, 0x01u, NULL), 1u, "t20_g_enq6");
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, tm, NULL, &ops_nocad), 1u, "t20_g_p6");
    tm += 5000u;
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, tm, NULL, &ops_nocad), 1u, "t20_g_r6_1");
    CHECK_EQ(g_rptr_txq_len, 1u, "t20_g_restored_r2_queued");
    tm += 5000u;
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, tm, NULL, &ops_nocad), 1u, "t20_g_r6_2");
    CHECK_EQ(t19_tx_cnt, 3u, "t20_g_restored_3tx");

    /* --- 20h: Pool-shedding skips redundant resend when free slots < MC_TXQ_SHED_FREE --- */
    mc_txq_init(t19_rptr_txq);
    memset(t_pkt2, 0, sizeof(t_pkt2));
    t_pkt2[PKT_OFF_HEADER] = (MC_PT_GRP_TXT << 2) | MC_ROUTE_FLOOD;
    wr_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN, 8u);
    for (u32 k = 0u; k < 7u; k++) {
        CHECK_EQ(mc_txq_enqueue(t19_rptr_txq, t_node_b, t_pkt2, NULL, 1000u, 5000u, 0u, NULL), 1u, "t20_h_fill");
    }
    CHECK_EQ(mc_txq_enqueue(t19_rptr_txq, t_node_b, t_pkt1, NULL, 1000u, 0u, 0x01u, NULL), 1u, "t20_h_enq_dir");
    CHECK_EQ(g_rptr_txq_len, 8u, "t20_h_full8");
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, 1000u, NULL, &ops_nocad), 1u, "t20_h_tx_ok");
    CHECK_EQ(g_rptr_txq_len, 7u, "t20_h_resend_shed");

    /* --- 20i: TRACE echo cancellation & terminal-hop NO_RETRY --- */
    mc_txq_init(t19_rptr_txq);
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_TRACE << 2) | MC_ROUTE_DIRECT;
    t_pkt1[PKT_OFF_PATH_LEN] = 1u; /* 1 SNR recorded, 2 hops total -> non-terminal */
    t_pkt1[PKT_OFF_PATH + 0] = 0x10u;
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, 11u); /* 9 header + 2 1-byte hops */
    t_pkt1[PKT_OFF_PAYLOAD + 8] = 0u; /* sz = 0 (1-byte hop hashes) */
    t_pkt1[PKT_OFF_PAYLOAD + 9] = 0x11u;
    t_pkt1[PKT_OFF_PAYLOAD + 10] = 0x22u;
    CHECK_EQ(mc_txq_enqueue(t19_rptr_txq, t_node_b, t_pkt1, NULL, 1000u, 0u, 0x01u, NULL), 1u, "t20_i_tr_enq");
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, 1000u, NULL, &ops_nocad), 1u, "t20_i_tr_tx0");
    CHECK_EQ(g_rptr_txq_len, 1u, "t20_i_tr_resend_q");
    /* Downstream TRACE forward (path_len=2, same SNR prefix [0x10, 0x20]) cancels */
    memcpy(t_pkt2, t_pkt1, sizeof(t_pkt1));
    t_pkt2[PKT_OFF_PATH_LEN] = 2u;
    t_pkt2[PKT_OFF_PATH + 1] = 0x20u;
    CHECK_EQ(mc_txq_cancel_on_rx(t19_rptr_txq, t_node_b, t_pkt2, NULL), 1u, "t20_i_tr_cancel");
    CHECK_EQ(g_rptr_txq_len, 0u, "t20_i_tr_cleared");
    /* Terminal TRACE with MC_TXQ_FLAG_NO_RETRY (0x10) does NOT queue a resend */
    CHECK_EQ(mc_txq_enqueue(t19_rptr_txq, t_node_b, t_pkt2, NULL, 2000u, 0u, 0x11u, NULL), 1u, "t20_i_term_enq");
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, 2000u, NULL, &ops_nocad), 1u, "t20_i_term_tx0");
    CHECK_EQ(g_rptr_txq_len, 0u, "t20_i_term_no_resend");

    /* --- 20j: Final-hop TXT_MSG ACK-cancellable resend (max 1 resend, FIFO cancel) --- */
    mc_txq_init(t19_rptr_txq);
    t19_tx_cnt = 0u;
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT;
    t_pkt1[PKT_OFF_PATH_LEN] = 0u;
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, 12u);
    t_pkt1[PKT_OFF_PAYLOAD + 0] = 0x7Cu;
    /* MC_TXQ_FLAG_FWD (0x01) | MC_TXQ_FLAG_FINAL_HOP (0x08) */
    CHECK_EQ(mc_txq_enqueue(t19_rptr_txq, t_node_b, t_pkt1, NULL, 1000u, 100u, 0x09u, NULL), 1u, "t20_j_enq");
    /* ACK arriving BEFORE primary TX must NOT cancel the original forward */
    CHECK_EQ(mc_txq_cancel_final_hop_ack(t19_rptr_txq, NULL), 0u, "t20_j_no_cancel_primary");
    CHECK_EQ(g_rptr_txq_len, 1u, "t20_j_primary_kept");
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, 1100u, NULL, &ops_nocad), 1u, "t20_j_primary_tx");
    CHECK_EQ(g_rptr_txq_len, 1u, "t20_j_resend_queued");
    /* ACK arriving AFTER primary TX cancels the pending final-hop resend */
    CHECK_EQ(mc_txq_cancel_final_hop_ack(t19_rptr_txq, NULL), 1u, "t20_j_ack_cancels");
    CHECK_EQ(g_rptr_txq_len, 0u, "t20_j_cleared");

    /* Without ACK, final-hop TXT_MSG gets strictly 1 resend (2 TXs total) even with max.resend=2 */
    t19_tx_cnt = 0u;
    CHECK_EQ(mc_txq_enqueue(t19_rptr_txq, t_node_b, t_pkt1, NULL, 5000u, 0u, 0x09u, NULL), 1u, "t20_j_enq2");
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, 5000u, NULL, &ops_nocad), 1u, "t20_j_p2");
    CHECK_EQ(g_rptr_txq_len, 1u, "t20_j_r2_queued");
    CHECK_EQ(mc_txq_poll(t19_rptr_txq, t_node_b, 10000u, NULL, &ops_nocad), 1u, "t20_j_r2_tx");
    CHECK_EQ(g_rptr_txq_len, 0u, "t20_j_max1_resend");
    CHECK_EQ(t19_tx_cnt, 2u, "t20_j_2tx_total");

    /* --- 20k: PR #3260 Flood ACK on DM retries (Companion & Repeater Admin) --- */
    init_node(t_node_a, SEED_A, "Alice20", MC_ADV_TYPE_CHAT);
    init_node(t_node_b, SEED_B, "Bob20",   MC_ADV_TYPE_CHAT);
    wr_le32(t_node_a + NODE_OFF_RTC_SEC, 1770020100u);
    wr_le32(t_node_b + NODE_OFF_RTC_SEC, 1770020100u);
    g_comp_contact_cnt = 0u;
    g_msgq_head = 0u; g_msgq_count = 0u;
    mc_ack_table_init(0);

    /* Bob has direct out_path [0x11, 0x22] to Alice */
    memset(cmd, 0, sizeof(cmd));
    cmd[0] = CMD_ADD_UPDATE_CONTACT;
    memcpy(cmd + 1, t_node_a + NODE_OFF_PUB_KEY, 32);
    cmd[33] = MC_ADV_TYPE_CHAT;
    cmd[35] = 2u; cmd[36] = 0x11u; cmd[37] = 0x22u;
    memcpy(cmd + 100, "Alice20", 7);
    CHECK_EQ(send_cmd(t_node_b, cmd, 132u), 4u, "t20_k_add_alice");

    /* Build encrypted DIRECT DM from Alice to Bob (attempt=0 vs attempt=1) */
    u8 secret_ab[32], dm_plain[32];
    CHECK_EQ(mc_ed25519_key_exchange(t_node_a + NODE_OFF_PRV_KEY, t_node_b + NODE_OFF_PUB_KEY, secret_ab), 1u, "t20_k_ecdh");
    wr_le32(dm_plain, 1770020110u);
    dm_plain[4] = (u8)((MC_TXT_TYPE_PLAIN << 2) | 0u); /* attempt = 0 */
    memcpy(dm_plain + 5, "Ping0", 6);
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT;
    t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_b[NODE_OFF_PUB_KEY];
    t_pkt1[PKT_OFF_PAYLOAD + 1] = t_node_a[NODE_OFF_PUB_KEY];
    u32 enc_n = mc_encrypt_then_mac(secret_ab, t_pkt1 + PKT_OFF_PAYLOAD + 2, dm_plain, 10u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(enc_n + 2u));

    u32 ui_before = g_ui_msg_count;
    u32 q_before = g_msgq_count;
    CHECK(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2) > 0u, "t20_k_rx_att0");
    CHECK_EQ(t_pkt2[PKT_OFF_HEADER], (MC_PT_ACK << 2) | MC_ROUTE_DIRECT, "t20_k_att0_direct_ack");
    CHECK_EQ(t_pkt2[PKT_OFF_PATH_LEN], 2u, "t20_k_att0_path2");
    CHECK_EQ(g_ui_msg_count, ui_before + 1u, "t20_k_att0_ui");
    CHECK_EQ(g_msgq_count, q_before + 1u, "t20_k_att0_q");

    /* Retry attempt = 1 -> Bob replies with FLOOD ACK, coalescing UI/push/notify */
    dm_plain[4] = (u8)((MC_TXT_TYPE_PLAIN << 2) | 1u);
    enc_n = mc_encrypt_then_mac(secret_ab, t_pkt1 + PKT_OFF_PAYLOAD + 2, dm_plain, 10u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(enc_n + 2u));
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 0u, "t20_k_rx_att1_coalesced");
    CHECK_EQ(t_pkt2[PKT_OFF_HEADER] & MC_PH_ROUTE_MASK, MC_ROUTE_FLOOD, "t20_k_att1_flood_ack");
    CHECK_EQ(t_pkt2[PKT_OFF_PATH_LEN], 0u, "t20_k_att1_flood_plen0");
    CHECK_EQ(g_ui_msg_count, ui_before + 1u, "t20_k_att1_no_dup_ui");
    CHECK_EQ(g_msgq_count, q_before + 1u, "t20_k_att1_no_dup_q");

    /* Repeater admin PR #3260: direct CLI TXT_MSG attempt=0 -> DIRECT ACK (via learned out_path);
     * attempt=1 -> FLOOD ACK (survives broken reverse path). */
    init_node(t_node_b, SEED_B, "Rptr20", MC_ADV_TYPE_REPEATER);
    wr_le32(t_node_b + NODE_OFF_RTC_SEC, 1770020200u);
    g_rptr_admin_cnt = 0u;
    mc_repeater_acl_upsert(t_node_a + NODE_OFF_PUB_KEY, PERM_ACL_ADMIN, 1770020100u);
    /* Deliver MC_PT_PATH setting Alice's 1-hop return path [0x5A] on Rptr20 */
    {
        u8 pbuf[8];
        pbuf[0] = 1u; pbuf[1] = 0x5Au; pbuf[2] = 0xFFu;
        wr_le32(pbuf + 3u, 0x12345678u);
        memset(t_pkt2, 0, sizeof(t_pkt2));
        t_pkt2[PKT_OFF_HEADER]      = (u8)((MC_PT_PATH << 2) | MC_ROUTE_DIRECT);
        t_pkt2[PKT_OFF_PAYLOAD + 0] = t_node_b[NODE_OFF_PUB_KEY];
        t_pkt2[PKT_OFF_PAYLOAD + 1] = t_node_a[NODE_OFF_PUB_KEY];
        u32 pen = mc_encrypt_then_mac(secret_ab, t_pkt2 + PKT_OFF_PAYLOAD + 2u, pbuf, 7u);
        wr_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN, (u16)(pen + 2u));
        CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_b, t_pkt2, t_pkt3, 0), 1u, "t20_k_rptr_path_set");
    }
    wr_le32(dm_plain, 1770020210u);
    dm_plain[4] = (u8)((MC_TXT_TYPE_PLAIN << 2) | 0u);
    memcpy(dm_plain + 5, "ver", 4);
    enc_n = mc_encrypt_then_mac(secret_ab, t_pkt1 + PKT_OFF_PAYLOAD + 2, dm_plain, 8u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(enc_n + 2u));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_b, t_pkt1, t_pkt3, t_pkt2), 1u, "t20_k_rptr_att0");
    CHECK_EQ(t_pkt2[PKT_OFF_HEADER], (MC_PT_ACK << 2) | MC_ROUTE_DIRECT, "t20_k_rptr_att0_dir");
    CHECK_EQ(t_pkt2[PKT_OFF_PATH_LEN], 1u, "t20_k_rptr_att0_plen1");
    CHECK_EQ(t_pkt2[PKT_OFF_PATH], 0x5Au, "t20_k_rptr_att0_hop");

    wr_le32(dm_plain, 1770020211u);
    dm_plain[4] = (u8)((MC_TXT_TYPE_PLAIN << 2) | 1u);
    enc_n = mc_encrypt_then_mac(secret_ab, t_pkt1 + PKT_OFF_PAYLOAD + 2, dm_plain, 8u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(enc_n + 2u));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_b, t_pkt1, t_pkt3, t_pkt2), 1u, "t20_k_rptr_att1");
    CHECK_EQ(t_pkt2[PKT_OFF_HEADER], (MC_PT_ACK << 2) | MC_ROUTE_FLOOD, "t20_k_rptr_att1_flood");

    /* --- 20l: Refined PR #2569 (10s path stickiness + 3x staggered flood ACK) --- */
    init_node(t_node_b, SEED_B, "Bob20", MC_ADV_TYPE_CHAT);
    wr_le32(t_node_b + NODE_OFF_RTC_SEC, 1770021000u);
    g_comp_contact_cnt = 0u;
    mc_ack_table_init(0);
    memset(cmd, 0, sizeof(cmd));
    cmd[0] = CMD_ADD_UPDATE_CONTACT;
    memcpy(cmd + 1, t_node_a + NODE_OFF_PUB_KEY, 32);
    cmd[33] = MC_ADV_TYPE_CHAT;
    cmd[35] = OUT_PATH_UNKNOWN;
    memcpy(cmd + 100, "Alice20", 7);
    CHECK_EQ(send_cmd(t_node_b, cmd, 132u), 4u, "t20_l_add_alice");

    /* Build MC_PT_PATH #1 with path [0x11] at rtc = 1770021000 -> accepted */
    u8 pbuf[32];
    pbuf[0] = 1u; pbuf[1] = 0x11u; pbuf[2] = 0xFFu; wr_le32(pbuf + 3, 1u);
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_PATH << 2) | MC_ROUTE_DIRECT;
    t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_b[NODE_OFF_PUB_KEY];
    t_pkt1[PKT_OFF_PAYLOAD + 1] = t_node_a[NODE_OFF_PUB_KEY];
    enc_n = mc_encrypt_then_mac(secret_ab, t_pkt1 + PKT_OFF_PAYLOAD + 2, pbuf, 7u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(enc_n + 2u));
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 36u, "t20_l_path1_ok");
    CHECK_EQ(g_comp_contacts[66], 1u, "t20_l_p1_len");
    CHECK_EQ(g_comp_contacts[68], 0x11u, "t20_l_p1_hop");

    /* 5s later (<10s), multipath MC_PT_PATH #2 [0x22, 0x33] with embedded ACK:
     * path stays locked to [0x11], embedded ACK is STILL delivered! */
    wr_le32(t_node_b + NODE_OFF_RTC_SEC, 1770021005u);
    mc_ack_table_add(0, 0xCAFEBABEu, 4000u, t_node_a + NODE_OFF_PUB_KEY);
    pbuf[0] = 2u; pbuf[1] = 0x22u; pbuf[2] = 0x33u; pbuf[3] = MC_PT_ACK;
    wr_le32(pbuf + 4, 0xCAFEBABEu);
    enc_n = mc_encrypt_then_mac(secret_ab, t_pkt1 + PKT_OFF_PAYLOAD + 2, pbuf, 8u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(enc_n + 2u));
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 12u, "t20_l_p2_ack_still_ok");
    CHECK_EQ(t_push[3], PUSH_CODE_SEND_CONFIRMED, "t20_l_p2_push_ack");
    CHECK_EQ(g_comp_contacts[66], 1u, "t20_l_p2_locked_len");
    CHECK_EQ(g_comp_contacts[68], 0x11u, "t20_l_p2_locked_hop");

    /* 11s after PATH #1 (>=10s), MC_PT_PATH #3 [0x44] IS accepted */
    wr_le32(t_node_b + NODE_OFF_RTC_SEC, 1770021011u);
    pbuf[0] = 1u; pbuf[1] = 0x44u; pbuf[2] = 0xFFu; wr_le32(pbuf + 3, 2u);
    enc_n = mc_encrypt_then_mac(secret_ab, t_pkt1 + PKT_OFF_PAYLOAD + 2, pbuf, 7u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(enc_n + 2u));
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 36u, "t20_l_path3_ok");
    CHECK_EQ(g_comp_contacts[68], 0x44u, "t20_l_p3_updated");

    /* 3x staggered flood ACK (200 / 800 / 2000 ms) when multi_acks=1; 1x when multi_acks=0 */
    mc_comp_txq_init(g_comp_txq);
    t19_tx_cnt = 0u;
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_ACK << 2) | MC_ROUTE_FLOOD;
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, 4u);
    wr_le32(t_pkt1 + PKT_OFF_PAYLOAD, 0xDEADBEEFu);
    CHECK_EQ(mc_comp_txq_push_ack(g_comp_txq, t_pkt1, 1000u, 200u, 0u), 1u, "t20_l_fack_m0_1x");
    t19_cur_ms = 1200u;
    CHECK_EQ(mc_comp_txq_poll(g_comp_txq, t_node_b, 1200u, NULL, &ops_nocad, NULL), 1u, "t20_l_fack_m0_tx");

    mc_comp_txq_init(g_comp_txq);
    t19_tx_cnt = 0u;
    CHECK_EQ(mc_comp_txq_push_ack(g_comp_txq, t_pkt1, 2000u, 200u, 1u), 3u, "t20_l_fack_m1_3x");
    CHECK_EQ(mc_comp_txq_poll(g_comp_txq, t_node_b, 2199u, NULL, &ops_nocad, NULL), 0u, "t20_l_fack_t0_held");
    t19_cur_ms = 2200u;
    CHECK_EQ(mc_comp_txq_poll(g_comp_txq, t_node_b, 2200u, NULL, &ops_nocad, NULL), 1u, "t20_l_fack_t1_200");
    CHECK_EQ(mc_comp_txq_poll(g_comp_txq, t_node_b, 2799u, NULL, &ops_nocad, NULL), 0u, "t20_l_fack_t2_held");
    t19_cur_ms = 2800u;
    CHECK_EQ(mc_comp_txq_poll(g_comp_txq, t_node_b, 2800u, NULL, &ops_nocad, NULL), 1u, "t20_l_fack_t2_800");
    CHECK_EQ(mc_comp_txq_poll(g_comp_txq, t_node_b, 3999u, NULL, &ops_nocad, NULL), 0u, "t20_l_fack_t3_held");
    t19_cur_ms = 4000u;
    CHECK_EQ(mc_comp_txq_poll(g_comp_txq, t_node_b, 4000u, NULL, &ops_nocad, NULL), 1u, "t20_l_fack_t3_2000");
    CHECK_EQ(t19_tx_cnt, 3u, "t20_l_fack_3tx");
    CHECK_EQ(t19_tx_times[1] - t19_tx_times[0], 600u,  "t20_l_fack_gap1_600");
    CHECK_EQ(t19_tx_times[2] - t19_tx_times[0], 1800u, "t20_l_fack_gap2_1800");

    mc_comp_txq_init(g_comp_txq);
    mc_txq_init(t19_rptr_txq);
    t_pass("direct_resend_2670_retry_ack_3260_stickiness_2569");
}

/* ============================================================================
 * TEST 21: Normal Companion PLAIN Text Retry Coalescing (QEMU regression)
 * ============================================================================ */
static void test_21_plain_retry_coalescing(void) {
    ALIGN4 u8 cmd[180];
    const char *txt_long_a = "RetryMe-long-prefix-0123456789-A";
    const char *txt_long_b = "RetryMe-long-prefix-0123456789-B";

    init_node(t_node_a, SEED_A, "Alice21", MC_ADV_TYPE_CHAT);
    init_node(t_node_b, SEED_B, "Bob21",   MC_ADV_TYPE_CHAT);
    wr_le32(t_node_a + NODE_OFF_RTC_SEC, 1770030000u);
    wr_le32(t_node_b + NODE_OFF_RTC_SEC, 1770030000u);
    g_comp_contact_cnt = 0u;
    g_msgq_head = 0u;
    g_msgq_count = 0u;
    mc_ack_table_init(0);
    mc_comp_txq_init(g_comp_txq);
    add_contact_cmd(t_node_a, t_node_b, MC_ADV_TYPE_CHAT, OUT_PATH_UNKNOWN);
    add_contact_cmd(t_node_b, t_node_a, MC_ADV_TYPE_CHAT, OUT_PATH_UNKNOWN);

    u32 ui_base = g_ui_msg_count;

    /* Fresh attempt 0 via normal CMD_SEND_TXT_MSG traffic -> admitted */
    cmd[0] = CMD_SEND_TXT_MSG; cmd[1] = MC_TXT_TYPE_PLAIN; cmd[2] = 0u;
    wr_le32(cmd + 3, 1770030010u);
    memcpy(cmd + 7, t_node_b + NODE_OFF_PUB_KEY, 6);
    memcpy(cmd + 13, "RetryMe", 7);
    CHECK_EQ(send_cmd(t_node_a, cmd, 20u), 13u, "t21_send_a0");
    CHECK_EQ(t_out[3], RESP_CODE_SENT, "t21_sent_a0");
    u32 ack0 = rd_le32(t_out + 5);
    memcpy(t_pkt1, g_comp_tx_pkt, PKT_STRUCT_SIZE);
    memset(t_pkt2, 0, PKT_STRUCT_SIZE);
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 4u, "t21_rx_a0");
    CHECK_EQ(g_msgq_count, 1u, "t21_q_a0");
    CHECK_EQ(g_ui_msg_count, ui_base + 1u, "t21_ui_a0");
    CHECK_EQ(rd_le32(t_pkt2 + PKT_OFF_PAYLOAD), ack0, "t21_ack_a0");

    /* Attempt 1 retry -> ACK repeated for attempt 1, no duplicate UI/queue/push */
    cmd[2] = 1u;
    CHECK_EQ(send_cmd(t_node_a, cmd, 20u), 13u, "t21_send_a1");
    u32 ack1 = rd_le32(t_out + 5);
    CHECK(ack1 != ack0, "t21_ack1_distinct");
    memcpy(t_pkt1, g_comp_tx_pkt, PKT_STRUCT_SIZE);
    memset(t_pkt2, 0, PKT_STRUCT_SIZE);
    memset(t_push, 0, sizeof(t_push));
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 0u, "t21_rx_a1_coalesced");
    CHECK_EQ(t_push[3], 0u, "t21_a1_no_push");
    CHECK_EQ(g_msgq_count, 1u, "t21_q_a1_unchanged");
    CHECK_EQ(g_ui_msg_count, ui_base + 1u, "t21_ui_a1_unchanged");
    CHECK(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN) >= 4u, "t21_ack_a1_repeated");
    CHECK_EQ(t_pkt2[PKT_OFF_HEADER] & MC_PH_ROUTE_MASK, MC_ROUTE_FLOOD, "t21_ack_a1_flood");
    CHECK_EQ(rd_le32(t_pkt2 + PKT_OFF_PAYLOAD), ack1, "t21_ack_a1_current");

    /* Attempt 2 retry -> also coalesced, repeated ACK matches attempt 2 */
    cmd[2] = 2u;
    CHECK_EQ(send_cmd(t_node_a, cmd, 20u), 13u, "t21_send_a2");
    u32 ack2 = rd_le32(t_out + 5);
    memcpy(t_pkt1, g_comp_tx_pkt, PKT_STRUCT_SIZE);
    memset(t_pkt2, 0, PKT_STRUCT_SIZE);
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 0u, "t21_rx_a2_coalesced");
    CHECK_EQ(g_msgq_count, 1u, "t21_q_a2_unchanged");
    CHECK_EQ(g_ui_msg_count, ui_base + 1u, "t21_ui_a2_unchanged");
    CHECK_EQ(rd_le32(t_pkt2 + PKT_OFF_PAYLOAD), ack2, "t21_ack_a2_current");

    /* Extended attempt (>3) is still an explicit nonzero retry */
    cmd[2] = 4u;
    CHECK_EQ(send_cmd(t_node_a, cmd, 20u), 13u, "t21_send_a4");
    u32 ack4 = rd_le32(t_out + 5);
    memcpy(t_pkt1, g_comp_tx_pkt, PKT_STRUCT_SIZE);
    memset(t_pkt2, 0, PKT_STRUCT_SIZE);
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 0u, "t21_rx_a4_coalesced");
    CHECK_EQ(g_msgq_count, 1u, "t21_q_a4_unchanged");
    CHECK_EQ(g_ui_msg_count, ui_base + 1u, "t21_ui_a4_unchanged");
    CHECK_EQ(t_pkt2[PKT_OFF_HEADER] & MC_PH_ROUTE_MASK, MC_ROUTE_FLOOD, "t21_ack_a4_flood");
    CHECK_EQ(rd_le32(t_pkt2 + PKT_OFF_PAYLOAD), ack4, "t21_ack_a4_current");

    /* Attempt 0 again with the same sender/ts/text is byte for byte the first packet (the
     * encryption is deterministic), so it is a recording: confirmed, but not shown twice */
    cmd[2] = 0u;
    CHECK_EQ(send_cmd(t_node_a, cmd, 20u), 13u, "t21_send_fresh0");
    memcpy(t_pkt1, g_comp_tx_pkt, PKT_STRUCT_SIZE);
    memset(t_pkt2, 0, PKT_STRUCT_SIZE);
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 0u, "t21_rx_replayed0");
    CHECK_EQ(g_msgq_count, 1u, "t21_q_replayed0");
    CHECK_EQ(g_ui_msg_count, ui_base + 1u, "t21_ui_replayed0");
    CHECK_EQ(rd_le32(t_pkt2 + PKT_OFF_PAYLOAD), ack0, "t21_ack_replayed0");

    /* Attempt 1 with same ts but different full text (long shared prefix) -> admitted */
    cmd[2] = 1u;
    memcpy(cmd + 13, txt_long_a, 32u);
    CHECK_EQ(send_cmd(t_node_a, cmd, 45u), 13u, "t21_send_long_a1");
    memcpy(t_pkt1, g_comp_tx_pkt, PKT_STRUCT_SIZE);
    memset(t_pkt2, 0, PKT_STRUCT_SIZE);
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 4u, "t21_rx_long_a1");
    CHECK_EQ(g_msgq_count, 2u, "t21_q_long_a1");

    memcpy(cmd + 13, txt_long_b, 32u);
    CHECK_EQ(send_cmd(t_node_a, cmd, 45u), 13u, "t21_send_long_b1");
    memcpy(t_pkt1, g_comp_tx_pkt, PKT_STRUCT_SIZE);
    memset(t_pkt2, 0, PKT_STRUCT_SIZE);
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 4u, "t21_rx_long_b1");
    CHECK_EQ(g_msgq_count, 3u, "t21_q_long_b1");

    /* Attempt 1 with same text but new timestamp -> admitted */
    wr_le32(cmd + 3, 1770030011u);
    memcpy(cmd + 13, "RetryMe", 7);
    CHECK_EQ(send_cmd(t_node_a, cmd, 20u), 13u, "t21_send_newts_a1");
    memcpy(t_pkt1, g_comp_tx_pkt, PKT_STRUCT_SIZE);
    memset(t_pkt2, 0, PKT_STRUCT_SIZE);
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 4u, "t21_rx_newts_a1");
    CHECK_EQ(g_msgq_count, 4u, "t21_q_newts_a1");

    t_pass("normal_companion_plain_text_retry_coalescing");
}

static void test_companion_advert_cache_order(void) {
    extern u32 g_comp_blob_cnt;
    init_node(t_node_a, SEED_A, "Receiver", MC_ADV_TYPE_CHAT);
    init_node(t_node_b, SEED_B, "Earlier", MC_ADV_TYPE_CHAT);
    g_comp_contact_cnt = g_comp_blob_cnt = 0u;
    u8 cmd[33] = { CMD_GET_CONTACT_BY_KEY };
    memcpy(cmd + 1, t_node_b + NODE_OFF_PUB_KEY, 32u);

    CHECK(mc_advert_build_packet(t_node_b, t_pkt1), "earlier advert");
    u8 self = CMD_EXPORT_CONTACT;
    u32 n = send_cmd(t_node_b, &self, 1u);
    CHECK(n > 4u && t_out[3] == RESP_CODE_EXPORT_CONTACT, "export earlier advert");
    t_blob[0] = CMD_IMPORT_CONTACT;
    memcpy(t_blob + 1, t_out + 4, n - 4u);
    u32 import_len = n - 3u;

    strcpy((char *)(t_node_b + NODE_OFF_NAME), "Current");
    wr_le32(t_node_b + NODE_OFF_RTC_SEC, 1735689700u);
    CHECK(mc_advert_build_packet(t_node_b, t_pkt2), "current advert");
    t_pkt2[PKT_OFF_PATH_LEN] = 0x42u;
    memcpy(t_pkt2 + PKT_OFF_PATH, "path", 4u);
    mc_companion_rx_packet(t_node_a, t_pkt2, t_push, 0);
    mc_companion_rx_packet(t_node_a, t_pkt1, t_push, 0);
    send_cmd(t_node_a, cmd, sizeof(cmd));
    CHECK_EQ(t_out[3], RESP_CODE_CONTACT, "contact found");
    CHECK_MEM(t_out + 103, "Current", 8u, "contact kept latest name");
    CHECK_EQ(rd_le32(t_out + 135), 1735689700u, "contact kept latest timestamp");

    cmd[0] = CMD_EXPORT_CONTACT;
    n = send_cmd(t_node_a, cmd, sizeof(cmd));
    CHECK(n > 4u && t_out[3] == RESP_CODE_EXPORT_CONTACT, "export known contact");
    CHECK(mc_packet_parse(t_out + 4, n - 4u, t_pkt3), "decode cached advert");
    u32 plen = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    CHECK_MEM(t_pkt3 + PKT_OFF_PAYLOAD, t_pkt2 + PKT_OFF_PAYLOAD, plen, "export kept latest advert");
    CHECK_EQ(t_pkt3[PKT_OFF_PATH_LEN], 0x42u, "preserve cached route");
    t_pass("companion_export_after_out_of_order_adverts");

    send_cmd(t_node_a, t_blob, import_len);
    CHECK_EQ(t_out[3], RESP_CODE_OK, "older import remains a no-op");
    cmd[0] = CMD_SHARE_CONTACT;
    send_cmd(t_node_a, cmd, sizeof(cmd));
    CHECK_EQ(t_out[3], RESP_CODE_OK, "share cached contact");
    CHECK_MEM(g_comp_tx_pkt + PKT_OFF_PAYLOAD, t_pkt2 + PKT_OFF_PAYLOAD, plen, "share kept latest advert");
    t_pass("companion_share_after_older_import");

    /* An evicted blob leaves the contact timestamp available. */
    g_comp_blob_cnt = 0u;
    mc_companion_rx_packet(t_node_a, t_pkt1, t_push, 0);
    cmd[0] = CMD_EXPORT_CONTACT;
    send_cmd(t_node_a, cmd, sizeof(cmd));
    CHECK(t_out[3] == RESP_CODE_ERR && t_out[4] == ERR_CODE_NOT_FOUND, "no stale cache refill");
    mc_companion_rx_packet(t_node_a, t_pkt2, t_push, 0);
    send_cmd(t_node_a, cmd, sizeof(cmd));
    CHECK_EQ(t_out[3], RESP_CODE_EXPORT_CONTACT, "matching timestamp refills empty cache");

    strcpy((char *)(t_node_b + NODE_OFF_NAME), "Revised");
    CHECK(mc_advert_build_packet(t_node_b, t_pkt3), "same time, different name");
    mc_companion_rx_packet(t_node_a, t_pkt3, t_push, 0);
    n = send_cmd(t_node_a, cmd, sizeof(cmd));
    CHECK(n > 4u && mc_packet_parse(t_out + 4, n - 4u, t_pkt1), "decode after equal timestamp");
    CHECK_MEM(t_pkt1 + PKT_OFF_PAYLOAD, t_pkt2 + PKT_OFF_PAYLOAD, plen, "equal time keeps original");
    wr_le32(t_node_b + NODE_OFF_RTC_SEC, 1735689701u);
    CHECK(mc_advert_build_packet(t_node_b, t_pkt3), "newer advert");
    mc_companion_rx_packet(t_node_a, t_pkt3, t_push, 0);
    n = send_cmd(t_node_a, cmd, sizeof(cmd));
    CHECK(n > 4u && mc_packet_parse(t_out + 4, n - 4u, t_pkt1), "decode updated advert");
    CHECK_MEM(t_pkt1 + PKT_OFF_PAYLOAD, t_pkt3 + PKT_OFF_PAYLOAD, plen, "newer advert replaces cache");
    t_pass("companion_advert_cache_refill_and_update");

    /* Advance just the contact, as with a phone edit. Keep the older blob. */
    wr_le32(t_node_b + NODE_OFF_RTC_SEC, 1735689703u);
    CHECK(mc_advert_build_packet(t_node_b, t_pkt2), "build newest advert");
    mc_companion_upsert_advert(t_node_a, t_pkt2);
    send_cmd(t_node_a, cmd, sizeof(cmd));
    CHECK(t_out[3] == RESP_CODE_ERR && t_out[4] == ERR_CODE_NOT_FOUND, "hide stale export");
    cmd[0] = CMD_SHARE_CONTACT;
    send_cmd(t_node_a, cmd, sizeof(cmd));
    CHECK(t_out[3] == RESP_CODE_ERR && t_out[4] == ERR_CODE_NOT_FOUND, "do not share stale bytes");
    wr_le32(t_node_b + NODE_OFF_RTC_SEC, 1735689702u);
    CHECK(mc_advert_build_packet(t_node_b, t_pkt1), "build intermediate advert");
    mc_companion_rx_packet(t_node_a, t_pkt1, t_push, 0);
    cmd[0] = CMD_EXPORT_CONTACT;
    send_cmd(t_node_a, cmd, sizeof(cmd));
    CHECK(t_out[3] == RESP_CODE_ERR && t_out[4] == ERR_CODE_NOT_FOUND, "ignore intermediate packet");
    mc_companion_rx_packet(t_node_a, t_pkt2, t_push, 0);
    n = send_cmd(t_node_a, cmd, sizeof(cmd));
    CHECK(n > 4u && mc_packet_parse(t_out + 4, n - 4u, t_pkt1), "refill at contact time");
    CHECK_MEM(t_pkt1 + PKT_OFF_PAYLOAD, t_pkt2 + PKT_OFF_PAYLOAD, plen, "matching packet available");
    t_pass("companion_cache_after_contact_only_update");
    g_comp_contact_cnt = g_comp_blob_cnt = 0u;
}

/* ============================================================================
 * TEST 22: GPS RMC single-consume dedup (B3: 4999/5000ms, GGA without RMC, catch-up)
 * ============================================================================ */
static void test_22_gps_rmc_consume_once(void) {
    extern u32 mc_gps_parse_nmea(void *g, const u8 *line, u32 len, u32 now_ms);
    extern u32 mc_gps_consume_fresh_utc(const void *g, u32 now_ms, u32 *last_rmc_cnt);
    ALIGN4 u8 gps[36];
    memset(gps, 0, sizeof(gps));
    u32 last_cnt = 0u;

    static const u8 rmc1[] = "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230326,003.1,W*63";
    static const u8 gga1[] = "$GPGGA,123520,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*4D";
    static const u8 rmc2[] = "$GPRMC,123521,A,4807.038,N,01131.000,E,022.4,084.4,230326,003.1,W*68";

    CHECK_EQ(mc_gps_parse_nmea(gps, rmc1, sizeof(rmc1) - 1u, 10000u), 1u, "b3_parse_rmc1");
    /* Valid at +4999 ms, consumed exactly ONCE */
    u32 u1 = mc_gps_consume_fresh_utc(gps, 14999u, &last_cnt);
    CHECK(u1 >= 1700000000u, "b3_rmc1_4999_ok");
    /* Immediate catch-up tick & subsequent ticks must NOT re-consume same RMC */
    CHECK_EQ(mc_gps_consume_fresh_utc(gps, 14999u, &last_cnt), 0u, "b3_rmc1_catchup_zero");
    CHECK_EQ(mc_gps_consume_fresh_utc(gps, 15000u, &last_cnt), 0u, "b3_rmc1_5000_zero");
    /* GGA without new RMC must NOT trigger UTC consumption */
    CHECK_EQ(mc_gps_parse_nmea(gps, gga1, sizeof(gga1) - 1u, 16000u), 1u, "b3_parse_gga1");
    CHECK_EQ(mc_gps_consume_fresh_utc(gps, 16000u, &last_cnt), 0u, "b3_gga_no_utc");

    /* Stale RMC at exact +5000 ms boundary must NOT be consumed even on first attempt */
    CHECK_EQ(mc_gps_parse_nmea(gps, rmc2, sizeof(rmc2) - 1u, 20000u), 1u, "b3_parse_rmc2");
    CHECK_EQ(mc_gps_consume_fresh_utc(gps, 25000u, &last_cnt), 0u, "b3_rmc2_stale_5000");
    /* Fresh check before 5000 ms consumes rmc2 once */
    u32 u2 = mc_gps_consume_fresh_utc(gps, 24999u, &last_cnt);
    CHECK_EQ(u2, u1 + 2u, "b3_rmc2_4999_ok");
    CHECK_EQ(mc_gps_consume_fresh_utc(gps, 24999u, &last_cnt), 0u, "b3_rmc2_second_zero");
    t_pass("gps_rmc_consume_once_boundaries");
}

/* ============================================================================
 * TEST 23: #05 Radio Dirty Pause / Init Verification & E1 Telem Push Poll
 * ============================================================================ */
static u32 t23_init_calls, t23_rx_calls, t23_tx_calls;
static u32 t23_init_rc, t23_rx_rc;
static u32 t23_mock_init(const void *rcfg) { (void)rcfg; t23_init_calls++; return t23_init_rc; }
static u32 t23_mock_rx(void) { t23_rx_calls++; return t23_rx_rc; }
static u32 t23_mock_duty(void *d, u32 now, u32 air, u32 fac) { (void)d; (void)now; (void)air; (void)fac; return 0u; }
static u32 t23_mock_cad(void) { return 0u; }
static u32 t23_mock_tx(const u8 *buf, u32 len) { (void)buf; (void)len; t23_tx_calls++; return 0u; }
static void t23_mock_set_rx(void) {}

static void test_23_radio_apply_and_telem_push(void) {
    extern u32 mc_radio_apply_pending(void *node, u32 (*init_fn)(const void *), u32 (*rx_fn)(void));
    extern u32 mc_telem_handle_sub(void *node, const u8 *acl_slot, const u8 *payload, u32 pay_len, u8 *reply_after_ts);
    extern u32 mc_telem_handle_unsub(void *node, const u8 *acl_slot, u8 *reply_after_ts);
    extern u32 mc_telem_push_poll(void *node, const u8 *lpp_buf, u32 lpp_len, u32 can_send, void *out_pkt);

    /* --- Part A (#05): RADIO_DIRTY pauses both Companion & Repeater TXQ until init+rx succeed --- */
    u8 seed_a[32], seed_r[32];
    memset(seed_a, 0xA1, 32u);
    memset(seed_r, 0xB2, 32u);
    init_node(t_node_a, seed_a, "CompA", MC_ADV_TYPE_CHAT);
    init_node(t_node_r, seed_r, "RptrB", MC_ADV_TYPE_REPEATER);
    struct {
        u32  (*duty_allow)(void *duty_st, u32 now_ms, u32 airtime_ms, u32 factor);
        u32  (*radio_cad)(void);
        u32  (*radio_tx)(const u8 *buf, u32 len);
        void (*radio_set_rx)(void);
        void (*led_set)(u32 on);
        void (*log_write)(const u8 *buf, u32 len);
    } tx_ops = { t23_mock_duty, t23_mock_cad, t23_mock_tx, t23_mock_set_rx, 0, 0 };
    u8 duty[16];
    memset(duty, 0, sizeof(duty));
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER] = (MC_PT_ADVERT << 2) | MC_ROUTE_FLOOD;
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, 12u);

    /* Companion TXQ paused while NODE_FLAG_RADIO_DIRTY is set */
    mc_comp_txq_init(g_comp_txq);
    CHECK_EQ(mc_comp_txq_push(g_comp_txq, t_pkt1), 1u, "t23_comp_push");
    wr_le16(t_node_a + NODE_OFF_FLAGS, rd_le16(t_node_a + NODE_OFF_FLAGS) | NODE_FLAG_RADIO_DIRTY);
    t23_tx_calls = 0u;
    CHECK_EQ(mc_comp_txq_poll(g_comp_txq, t_node_a, 1000u, duty, &tx_ops, 0), 0u, "t23_comp_paused_dirty");
    CHECK_EQ(t23_tx_calls, 0u, "t23_comp_0tx_dirty");

    /* Failing radio init keeps RADIO_DIRTY set and skips rx_fn */
    t23_init_calls = 0u; t23_rx_calls = 0u; t23_init_rc = 1u; t23_rx_rc = 0u;
    CHECK_EQ(mc_radio_apply_pending(t_node_a, t23_mock_init, t23_mock_rx), 0u, "t23_init_fail_ret0");
    CHECK((rd_le16(t_node_a + NODE_OFF_FLAGS) & NODE_FLAG_RADIO_DIRTY) != 0u, "t23_init_fail_stays_dirty");
    CHECK_EQ(t23_rx_calls, 0u, "t23_init_fail_no_rx");

    /* Succeeding init + failing set_rx STILL keeps RADIO_DIRTY set */
    t23_init_rc = 0u; t23_rx_rc = 1u;
    CHECK_EQ(mc_radio_apply_pending(t_node_a, t23_mock_init, t23_mock_rx), 0u, "t23_rx_fail_ret0");
    CHECK((rd_le16(t_node_a + NODE_OFF_FLAGS) & NODE_FLAG_RADIO_DIRTY) != 0u, "t23_rx_fail_stays_dirty");
    CHECK_EQ(mc_comp_txq_poll(g_comp_txq, t_node_a, 1100u, duty, &tx_ops, 0), 0u, "t23_still_paused");

    /* Both init and set_rx succeed -> RADIO_DIRTY cleared -> Companion TXQ resumes */
    t23_init_rc = 0u; t23_rx_rc = 0u;
    CHECK_EQ(mc_radio_apply_pending(t_node_a, t23_mock_init, t23_mock_rx), 1u, "t23_apply_ok");
    CHECK((rd_le16(t_node_a + NODE_OFF_FLAGS) & NODE_FLAG_RADIO_DIRTY) == 0u, "t23_dirty_cleared");
    CHECK_EQ(mc_comp_txq_poll(g_comp_txq, t_node_a, 1200u, duty, &tx_ops, 0), 1u, "t23_comp_resumed");
    CHECK_EQ(t23_tx_calls, 1u, "t23_comp_1tx");

    /* Repeater TXQ also paused while RADIO_DIRTY is set, then resumes after apply */
    static ALIGN4 u8 r_txq[16384];
    mc_txq_init(r_txq);
    u8 h8[8] = {1,2,3,4,5,6,7,8};
    CHECK_EQ(mc_txq_enqueue(r_txq, t_node_r, t_pkt1, h8, 1000u, 0u, 0u, 0), 1u, "t23_rptr_enq");
    wr_le16(t_node_r + NODE_OFF_FLAGS, rd_le16(t_node_r + NODE_OFF_FLAGS) | NODE_FLAG_RADIO_DIRTY);
    t23_tx_calls = 0u;
    CHECK_EQ(mc_txq_poll(r_txq, t_node_r, 2000u, duty, &tx_ops), 0u, "t23_rptr_paused_dirty");
    CHECK_EQ(t23_tx_calls, 0u, "t23_rptr_0tx_dirty");
    CHECK_EQ(mc_radio_apply_pending(t_node_r, t23_mock_init, t23_mock_rx), 1u, "t23_rptr_apply_ok");
    CHECK_EQ(mc_txq_poll(r_txq, t_node_r, 2100u, duty, &tx_ops), 1u, "t23_rptr_resumed");
    CHECK_EQ(t23_tx_calls, 1u, "t23_rptr_1tx");

    /* --- Part B (E1): Repeater mc_telem_push_poll preserves state when TXQ busy & emits encrypted push --- */
    mc_telem_sub_reset();
    wr_le32(t_node_r + NODE_OFF_RTC_SEC, 1770010000u);
    u8 acl_slot[34];
    memset(acl_slot, 0, sizeof(acl_slot));
    memcpy(acl_slot, t_node_a + NODE_OFF_PUB_KEY, 32u);
    acl_slot[32] = PERM_ACL_RO;
    acl_slot[33] = 0u;

    /* Subscribe to ch1 temperature delta >= 1.0C (raw 10 = 0x000A) */
    u8 sub_pl[12];
    wr_le32(sub_pl + 0u, 0x11223344u); /* push_tag */
    wr_le16(sub_pl + 4u, 600u);        /* timeout 600s */
    sub_pl[6] = 0u;
    sub_pl[7] = 4u;                    /* min_deltas_len = 4 */
    sub_pl[8] = 1u; sub_pl[9] = 0x67u; sub_pl[10] = 0x00u; sub_pl[11] = 0x0Au;
    u8 sub_rep[12];
    CHECK_EQ(mc_telem_handle_sub(t_node_r, acl_slot, sub_pl, sizeof(sub_pl), sub_rep), 4u, "t23_telem_sub");
    CHECK_EQ(rd_le16(sub_rep), 600u, "t23_telem_sub_timeout");
    /* All slots taken while the clock was a year ahead: after its correction they are free */
    {
        u8 other[34];
        u32 good_rtc = rd_le32(t_node_r + NODE_OFF_RTC_SEC);
        memcpy(other, acl_slot, sizeof(other));
        wr_le32(t_node_r + NODE_OFF_RTC_SEC, good_rtc + 31536000u);
        for (u32 i = 0u; i < 4u; i++) {
            other[0] = (u8)(0xE0u + i);
            CHECK_EQ(mc_telem_handle_sub(t_node_r, other, sub_pl, sizeof(sub_pl), sub_rep), 4u, "t23_sub_ahead");
        }
        wr_le32(t_node_r + NODE_OFF_RTC_SEC, good_rtc);
        CHECK_EQ(mc_telem_handle_sub(t_node_r, acl_slot, sub_pl, sizeof(sub_pl), sub_rep), 4u, "t23_sub_after_fix");
        CHECK_EQ(rd_le16(sub_rep), 600u, "t23_sub_after_clock_correction");
    }

    /* LPP sample: ch1 temp = 22.0C (220 = 0x00DC) */
    const u8 lpp1[4] = { 1u, 0x67u, 0x00u, 0xDCu };
    const u8 lpp2[4] = { 1u, 0x67u, 0x00u, 0xF0u }; /* 24.0C (+2.0C >= 1.0C) */
    const u8 lpp3[4] = { 1u, 0x67u, 0x01u, 0x90u }; /* 40.0C */

    /* TXQ full (can_send=0): MUST return 0 and NOT mutate prev_telem */
    memset(t_pkt2, 0, sizeof(t_pkt2));
    CHECK_EQ(mc_telem_push_poll(t_node_r, lpp1, sizeof(lpp1), 0u, t_pkt2), 0u, "t23_telem_busy_ret0");

    /* TXQ frees (can_send=1) with SAME lpp1: MUST still emit push & decrypt cleanly */
    CHECK_EQ(mc_telem_push_poll(t_node_r, lpp1, sizeof(lpp1), 1u, t_pkt2), 1u, "t23_telem_ready_emits");
    CHECK_EQ(t_pkt2[PKT_OFF_HEADER], (u8)((MC_PT_RESPONSE << 2) | MC_ROUTE_FLOOD), "t23_telem_pkt_hdr");
    u8 sec_ar[32], dec[160];
    mc_ed25519_key_exchange(t_node_a + NODE_OFF_PRV_KEY, t_node_r + NODE_OFF_PUB_KEY, sec_ar);
    u32 plen = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    CHECK(plen > 14u, "t23_telem_plen");
    i32 dlen = mc_mac_then_decrypt(sec_ar, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2u, plen - 2u);
    CHECK(dlen >= 12 && dlen <= 16, "t23_telem_dlen");
    CHECK_EQ(rd_le32(dec), 0x11223344u, "t23_telem_push_tag");
    CHECK_MEM(dec + 8u, lpp1, sizeof(lpp1), "t23_telem_lpp1");

    /* Same LPP again -> below threshold -> no push */
    CHECK_EQ(mc_telem_push_poll(t_node_r, lpp1, sizeof(lpp1), 1u, t_pkt2), 0u, "t23_telem_steady_0");
    /* Delta >= 1.0C -> emits second push */
    CHECK_EQ(mc_telem_push_poll(t_node_r, lpp2, sizeof(lpp2), 1u, t_pkt2), 1u, "t23_telem_delta_emits");
    /* Unsubscribe -> no push even on +16C jump */
    CHECK_EQ(mc_telem_handle_unsub(t_node_r, acl_slot, sub_rep), 10u, "t23_telem_unsub");
    CHECK_EQ(mc_telem_push_poll(t_node_r, lpp3, sizeof(lpp3), 1u, t_pkt2), 0u, "t23_telem_after_unsub_0");

    t_pass("radio_apply_dirty_pause_and_telem_push_poll");
}

/* ============================================================================
 * TEST 24: Repeater Multi-Hop DIRECT CLI/REQ Reply Routing & MC_PT_PATH Cache
 * Regression: routed DIRECT packets arrive at the destination repeater with
 * hash_count == 0 (after intermediate hops pop their hashes). The repeater
 * must NEVER assume hash_count == 0 means 0-hop direct; it must route via the
 * client's cached out_path (learned from MC_PT_PATH) or fall back to FLOOD.
 * ============================================================================ */
static void test_24_repeater_direct_out_path_routing(void) {
    init_node(t_node_a, SEED_A, "Alice24", MC_ADV_TYPE_CHAT);
    init_node(t_node_b, SEED_B, "Relay24", MC_ADV_TYPE_REPEATER);
    init_node(t_node_r, SEED_R, "Rptr24",  MC_ADV_TYPE_REPEATER);
    wr_le16(t_node_b + NODE_OFF_FLAGS, 1u);
    wr_le16(t_node_r + NODE_OFF_FLAGS, 1u);
    wr_le32(t_node_a + NODE_OFF_RTC_SEC, 1770050000u);
    wr_le32(t_node_b + NODE_OFF_RTC_SEC, 1770050000u);
    wr_le32(t_node_r + NODE_OFF_RTC_SEC, 1770050000u);
    strcpy((char *)(t_node_r + NODE_OFF_ADMIN_PASS), "rptrpass");
    memset(g_rptr_admin_acl, 0, 16u * 40u);
    g_rptr_admin_cnt = 0u;
    g_comp_contact_cnt = 0u;

    /* Add Rptr24 as a contact on Alice24 (out_path_len = OUT_PATH_UNKNOWN) */
    ALIGN4 u8 cmd[160];
    memset(cmd, 0, sizeof(cmd));
    cmd[0] = CMD_ADD_UPDATE_CONTACT;
    memcpy(cmd + 1u, t_node_r + NODE_OFF_PUB_KEY, 32u);
    cmd[33] = MC_ADV_TYPE_REPEATER;
    cmd[35] = OUT_PATH_UNKNOWN;
    strcpy((char *)(cmd + 100u), "Rptr24");
    send_cmd(t_node_a, cmd, 132u);
    CHECK_EQ(t_out[3], RESP_CODE_OK, "t24_add_contact");

    u8 sec_ar[32], plain[64], dec[160];
    u8 relay_h0 = t_node_b[NODE_OFF_PUB_KEY];
    CHECK_EQ(mc_ed25519_key_exchange(t_node_a + NODE_OFF_PRV_KEY, t_node_r + NODE_OFF_PUB_KEY, sec_ar), 1u, "t24_ecdh");

    /* 1. Seed ACL without out_path; send 1-hop DIRECT CLI (arrives at Rptr with hash_count=0).
     * Without cached out_path, Rptr MUST fall back to MC_ROUTE_FLOOD (NOT 0-hop DIRECT!). */
    CHECK_EQ(mc_repeater_acl_upsert(t_node_a + NODE_OFF_PUB_KEY, PERM_ACL_ADMIN, 1770049900u), 1u, "t24_acl_seed");
    wr_le32(plain, 1770050010u);
    plain[4] = (u8)(MC_TXT_TYPE_CLI_DATA << 2);
    memcpy(plain + 5u, "ver", 4u);
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER]      = (u8)((MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT);
    t_pkt1[PKT_OFF_PATH_LEN]    = 0u; /* stripped by intermediate Relay24 */
    t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_r[NODE_OFF_PUB_KEY];
    t_pkt1[PKT_OFF_PAYLOAD + 1] = t_node_a[NODE_OFF_PUB_KEY];
    u32 en = mc_encrypt_then_mac(sec_ar, t_pkt1 + PKT_OFF_PAYLOAD + 2u, plain, 8u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(en + 2u));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t24_cli_no_path_ok");
    CHECK_EQ(t_pkt2[PKT_OFF_HEADER], (u8)((MC_PT_TXT_MSG << 2) | MC_ROUTE_FLOOD), "t24_cli_no_path_flood");
    CHECK_EQ(t_pkt2[PKT_OFF_PATH_LEN], 0u, "t24_cli_no_path_plen0");

    /* 2. Full 1-hop FLOOD login -> MC_PT_PATH return -> Alice sends reciprocal DIRECT MC_PT_PATH -> Rptr caches out_path */
    wr_le32(t_node_a + NODE_OFF_RTC_SEC, 1770050015u);
    cmd[0] = CMD_SEND_LOGIN;
    memcpy(cmd + 1u, t_node_r + NODE_OFF_PUB_KEY, 32u);
    memcpy(cmd + 33u, "rptrpass", 8u);
    send_cmd(t_node_a, cmd, 41u);
    CHECK_EQ(t_out[3], RESP_CODE_SENT, "t24_login_sent");
    /* Relay24 forwards Alice's FLOOD login to Rptr24 (appends relay_h0) */
    CHECK_EQ(mc_mesh_route_rx(t_node_b, g_comp_tx_pkt), ROUTE_FORWARD_FLOOD, "t24_relay_fwd_login");
    CHECK_EQ(g_comp_tx_pkt[PKT_OFF_PATH_LEN], 1u, "t24_login_1hop");
    CHECK_EQ(g_comp_tx_pkt[PKT_OFF_PATH], relay_h0, "t24_login_hop_relay");
    /* Rptr24 handles FLOOD login -> replies with FLOOD MC_PT_PATH + embedded RESPONSE */
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, g_comp_tx_pkt, t_pkt2, 0), 1u, "t24_rptr_login_ok");
    CHECK_EQ(t_pkt2[PKT_OFF_HEADER], (u8)((MC_PT_PATH << 2) | MC_ROUTE_FLOOD), "t24_rptr_login_path_ret");
    /* Relay24 forwards Rptr24's FLOOD MC_PT_PATH back to Alice (appends relay_h0) */
    CHECK_EQ(mc_mesh_route_rx(t_node_b, t_pkt2), ROUTE_FORWARD_FLOOD, "t24_relay_fwd_path_ret");
    /* Alice receives MC_PT_PATH -> PUSH_CODE_LOGIN_SUCCESS + reciprocal DIRECT MC_PT_PATH in t_pkt3 */
    memset(t_pkt3, 0, sizeof(t_pkt3));
    CHECK(mc_companion_rx_packet(t_node_a, t_pkt2, t_push, t_pkt3) >= 5u, "t24_alice_rx_login_path");
    CHECK_EQ(t_push[3], PUSH_CODE_LOGIN_SUCCESS, "t24_alice_login_push");
    CHECK_EQ(t_pkt3[PKT_OFF_HEADER], (u8)((MC_PT_PATH << 2) | MC_ROUTE_DIRECT), "t24_recip_path_direct");
    CHECK_EQ(t_pkt3[PKT_OFF_PATH_LEN], 1u, "t24_recip_path_1hop");
    CHECK_EQ(t_pkt3[PKT_OFF_PATH], relay_h0, "t24_recip_path_via_relay");
    /* Relay24 forwards Alice's reciprocal DIRECT MC_PT_PATH to Rptr24 (strips relay_h0 -> path_len=0) */
    CHECK_EQ(mc_mesh_route_rx(t_node_b, t_pkt3), ROUTE_FORWARD_DIRECT, "t24_relay_fwd_recip_path");
    CHECK_EQ(t_pkt3[PKT_OFF_PATH_LEN], 0u, "t24_recip_path_arrives_0");
    /* Rptr24 consumes MC_PT_PATH, caches out_path = [relay_h0], and emits NO reply */
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt3, t_pkt2, 0), 1u, "t24_rptr_rx_path");
    CHECK_EQ(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN), 0u, "t24_rptr_path_no_reply");

    /* 3. Now send 1-hop DIRECT CLI ("ver") via Alice -> Relay24 -> Rptr24 -> Relay24 -> Alice! */
    wr_le32(plain, 1770050020u);
    plain[4] = (u8)(MC_TXT_TYPE_CLI_DATA << 2);
    memcpy(plain + 5u, "ver", 4u);
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER]      = (u8)((MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT);
    t_pkt1[PKT_OFF_PATH_LEN]    = 1u;
    t_pkt1[PKT_OFF_PATH]        = relay_h0;
    t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_r[NODE_OFF_PUB_KEY];
    t_pkt1[PKT_OFF_PAYLOAD + 1] = t_node_a[NODE_OFF_PUB_KEY];
    en = mc_encrypt_then_mac(sec_ar, t_pkt1 + PKT_OFF_PAYLOAD + 2u, plain, 8u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(en + 2u));
    CHECK_EQ(mc_mesh_route_rx(t_node_b, t_pkt1), ROUTE_FORWARD_DIRECT, "t24_relay_fwd_cli_req");
    CHECK_EQ(t_pkt1[PKT_OFF_PATH_LEN], 0u, "t24_cli_req_arrives_0");
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t24_rptr_cli_ok");
    /* Rptr24 MUST reply DIRECT with 1-hop path [relay_h0] so Relay24 forwards it! */
    CHECK_EQ(t_pkt2[PKT_OFF_HEADER], (u8)((MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT), "t24_rptr_cli_direct");
    CHECK_EQ(t_pkt2[PKT_OFF_PATH_LEN], 1u, "t24_rptr_cli_plen1");
    CHECK_EQ(t_pkt2[PKT_OFF_PATH], relay_h0, "t24_rptr_cli_hop_relay");
    CHECK_EQ(mc_mesh_route_rx(t_node_b, t_pkt2), ROUTE_FORWARD_DIRECT, "t24_relay_fwd_cli_rep");
    CHECK_EQ(t_pkt2[PKT_OFF_PATH_LEN], 0u, "t24_cli_rep_arrives_alice");
    u32 rpay = rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN);
    i32 dlen = mc_mac_then_decrypt(sec_ar, dec, t_pkt2 + PKT_OFF_PAYLOAD + 2u, rpay - 2u);
    CHECK(dlen >= 14, "t24_cli_rep_dec_len");
    CHECK_MEM(dec + 5u, "ommesh-fw", 9u, "t24_cli_rep_ver");

    /* 4. DIRECT REQ (GET_STATUS) also uses cached 1-hop out_path [relay_h0] */
    wr_le32(plain, 1770050030u);
    plain[4] = REQ_TYPE_GET_STATUS;
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER]      = (u8)((MC_PT_REQ << 2) | MC_ROUTE_DIRECT);
    t_pkt1[PKT_OFF_PATH_LEN]    = 0u;
    t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_r[NODE_OFF_PUB_KEY];
    t_pkt1[PKT_OFF_PAYLOAD + 1] = t_node_a[NODE_OFF_PUB_KEY];
    en = mc_encrypt_then_mac(sec_ar, t_pkt1 + PKT_OFF_PAYLOAD + 2u, plain, 5u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(en + 2u));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t24_rptr_req_ok");
    CHECK_EQ(t_pkt2[PKT_OFF_HEADER], (u8)((MC_PT_RESPONSE << 2) | MC_ROUTE_DIRECT), "t24_rptr_req_direct");
    CHECK_EQ(t_pkt2[PKT_OFF_PATH_LEN], 1u, "t24_rptr_req_plen1");
    CHECK_EQ(t_pkt2[PKT_OFF_PATH], relay_h0, "t24_rptr_req_hop_relay");

    /* 5. FLOOD CLI when out_path is cached still replies via FLOOD (survives stale route) */
    wr_le32(plain, 1770050040u);
    plain[4] = (u8)(MC_TXT_TYPE_CLI_DATA << 2);
    memcpy(plain + 5u, "ver", 4u);
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER]      = (u8)((MC_PT_TXT_MSG << 2) | MC_ROUTE_FLOOD);
    t_pkt1[PKT_OFF_PATH_LEN]    = 1u;
    t_pkt1[PKT_OFF_PATH]        = 0x99u;
    t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_r[NODE_OFF_PUB_KEY];
    t_pkt1[PKT_OFF_PAYLOAD + 1] = t_node_a[NODE_OFF_PUB_KEY];
    en = mc_encrypt_then_mac(sec_ar, t_pkt1 + PKT_OFF_PAYLOAD + 2u, plain, 8u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(en + 2u));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t24_flood_cli_ok");
    CHECK_EQ(t_pkt2[PKT_OFF_HEADER], (u8)((MC_PT_TXT_MSG << 2) | MC_ROUTE_FLOOD), "t24_flood_cli_reply_flood");

    /* 6. 2-byte hash mode (0x42 = 2 hops x 2B) via MC_PT_PATH preserved verbatim in DIRECT reply */
    {
        u8 pbuf[12];
        pbuf[0] = 0x42u;
        pbuf[1] = 0x11u; pbuf[2] = 0x22u; pbuf[3] = 0x33u; pbuf[4] = 0x44u;
        pbuf[5] = 0xFFu;
        wr_le32(pbuf + 6u, 0xCAFEBABEu);
        memset(t_pkt3, 0, sizeof(t_pkt3));
        t_pkt3[PKT_OFF_HEADER]      = (u8)((MC_PT_PATH << 2) | MC_ROUTE_DIRECT);
        t_pkt3[PKT_OFF_PAYLOAD + 0] = t_node_r[NODE_OFF_PUB_KEY];
        t_pkt3[PKT_OFF_PAYLOAD + 1] = t_node_a[NODE_OFF_PUB_KEY];
        en = mc_encrypt_then_mac(sec_ar, t_pkt3 + PKT_OFF_PAYLOAD + 2u, pbuf, 10u);
        wr_le16(t_pkt3 + PKT_OFF_PAYLOAD_LEN, (u16)(en + 2u));
        CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt3, t_pkt2, 0), 1u, "t24_2b_path_ok");

        wr_le32(plain, 1770050050u);
        plain[4] = (u8)(MC_TXT_TYPE_CLI_DATA << 2);
        memcpy(plain + 5u, "ver", 4u);
        memset(t_pkt1, 0, sizeof(t_pkt1));
        t_pkt1[PKT_OFF_HEADER]      = (u8)((MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT);
        t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_r[NODE_OFF_PUB_KEY];
        t_pkt1[PKT_OFF_PAYLOAD + 1] = t_node_a[NODE_OFF_PUB_KEY];
        en = mc_encrypt_then_mac(sec_ar, t_pkt1 + PKT_OFF_PAYLOAD + 2u, plain, 8u);
        wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(en + 2u));
        CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t24_2b_cli_ok");
        CHECK_EQ(t_pkt2[PKT_OFF_HEADER], (u8)((MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT), "t24_2b_cli_direct");
        CHECK_EQ(t_pkt2[PKT_OFF_PATH_LEN], 0x42u, "t24_2b_cli_plen");
        CHECK_MEM(t_pkt2 + PKT_OFF_PATH, pbuf + 1u, 4u, "t24_2b_cli_hops");
    }

    /* 7. New FLOOD login invalidates cached out_path -> subsequent DIRECT CLI falls back to FLOOD */
    wr_le32(plain, 1770050060u);
    memcpy(plain + 4u, "rptrpass", 9u);
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER]      = (u8)((MC_PT_ANON_REQ << 2) | MC_ROUTE_FLOOD);
    t_pkt1[PKT_OFF_PATH_LEN]    = 1u;
    t_pkt1[PKT_OFF_PATH]        = 0x88u;
    t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_r[NODE_OFF_PUB_KEY];
    memcpy(t_pkt1 + PKT_OFF_PAYLOAD + 1u, t_node_a + NODE_OFF_PUB_KEY, 32u);
    en = mc_encrypt_then_mac(sec_ar, t_pkt1 + PKT_OFF_PAYLOAD + 33u, plain, 13u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(en + 33u));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t24_flood_relogin_ok");

    wr_le32(plain, 1770050070u);
    plain[4] = (u8)(MC_TXT_TYPE_CLI_DATA << 2);
    memcpy(plain + 5u, "ver", 4u);
    memset(t_pkt1, 0, sizeof(t_pkt1));
    t_pkt1[PKT_OFF_HEADER]      = (u8)((MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT);
    t_pkt1[PKT_OFF_PAYLOAD + 0] = t_node_r[NODE_OFF_PUB_KEY];
    t_pkt1[PKT_OFF_PAYLOAD + 1] = t_node_a[NODE_OFF_PUB_KEY];
    en = mc_encrypt_then_mac(sec_ar, t_pkt1 + PKT_OFF_PAYLOAD + 2u, plain, 8u);
    wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(en + 2u));
    CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_r, t_pkt1, t_pkt2, 0), 1u, "t24_cli_after_relogin_ok");
    CHECK_EQ(t_pkt2[PKT_OFF_HEADER], (u8)((MC_PT_TXT_MSG << 2) | MC_ROUTE_FLOOD), "t24_cli_after_relogin_flood");

    t_pass("repeater_direct_out_path_routing");
}

static void test_companion_autoadd_hops(void) {
    init_node(t_node_a, SEED_A, "Receiver", MC_ADV_TYPE_CHAT);
    init_node(t_node_b, SEED_B, "Sender", MC_ADV_TYPE_CHAT);
    CHECK(mc_advert_build_packet(t_node_b, t_pkt1), "build auto-add advert");
    memset(t_pkt1 + PKT_OFF_PATH, 0x37, MC_MAX_PATH_SIZE);

    /* Each row discovers a new peer. Only the low six bits count relays. */
    static const struct { u8 manual, types, limit, path_len, add; } cases[] = {
        { 0, 0, 1, 0x01, 0 }, /* direct only, one relay */
        { 0, 0, 1, 0x80, 1 }, /* direct, three-byte hash mode */
        { 0, 0, 2, 0x41, 1 }, /* one two-byte hash */
        { 0, 0, 2, 0x42, 0 }, /* two relays, at the limit */
        { 0, 0, 2, 0x83, 0 }, /* three relays, beyond the limit */
        { 1, 2, 2, 0x82, 0 }, /* allowed chat type, too far */
        { 1, 2, 2, 0x81, 1 }, /* allowed chat type, in range */
        { 1, 4, 2, 0x00, 0 }, /* excluded chat type, direct */
        { 0, 0, 0, 0x3f, 1 }, /* zero disables the limit */
        { 0, 0, 64, 0x3f, 1 } /* default */
    };
    for (u32 i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        g_comp_contact_cnt = 0u;
        u8 mode[] = { CMD_SET_OTHER_PARAMS, cases[i].manual };
        u8 cfg[] = { CMD_SET_AUTOADD_CONFIG, cases[i].types, cases[i].limit };
        send_cmd(t_node_a, mode, sizeof(mode));
        CHECK_EQ(t_out[3], RESP_CODE_OK, "set add mode");
        send_cmd(t_node_a, cfg, sizeof(cfg));
        CHECK_EQ(t_out[3], RESP_CODE_OK, "set auto-add limit");
        cfg[0] = CMD_GET_AUTOADD_CONFIG;
        send_cmd(t_node_a, cfg, 1u);
        CHECK(t_out[3] == RESP_CODE_AUTOADD_CFG && t_out[4] == cases[i].types &&
              t_out[5] == cases[i].limit, "read back auto-add config");

        t_pkt1[PKT_OFF_PATH_LEN] = cases[i].path_len;
        u32 n = mc_companion_rx_packet(t_node_a, t_pkt1, t_push, t_pkt2);
        CHECK_EQ(g_comp_contact_cnt, cases[i].add, "auto-add contact count");
        CHECK_EQ(n, cases[i].add ? 36u : 151u, "auto-add push length");
        CHECK_EQ(t_push[3], cases[i].add ? PUSH_CODE_ADVERT : PUSH_CODE_NEW_ADVERT,
                 "contact update or discovery");
    }
    t_pass("companion_autoadd_hop_limit");
}

static void test_companion_distant_discovery(void) {
    init_node(t_node_a, SEED_A, "Receiver", MC_ADV_TYPE_CHAT);
    init_node(t_node_b, SEED_B, "Sender", MC_ADV_TYPE_CHAT);
    g_comp_contact_cnt = 0u;
    u8 cfg[] = { CMD_SET_AUTOADD_CONFIG, 0u, 1u };
    send_cmd(t_node_a, cfg, sizeof(cfg));
    CHECK(mc_advert_build_packet(t_node_b, t_pkt1), "build distant advert");
    t_pkt1[PKT_OFF_PATH_LEN] = 1u;
    t_pkt1[PKT_OFF_PATH] = 0x73u;
    CHECK_EQ(mc_companion_rx_packet(t_node_a, t_pkt1, 0, t_pkt2), 0u, "no push buffer");
    CHECK_EQ(g_comp_contact_cnt, 0u, "offline discovery does not insert");

    u8 cmd[34] = { CMD_GET_ADVERT_PATH, 0u };
    memcpy(cmd + 2, t_node_b + NODE_OFF_PUB_KEY, 32u);
    send_cmd(t_node_a, cmd, sizeof(cmd));
    CHECK(t_out[3] == RESP_CODE_ADVERT_PATH && t_out[8] == 1u && t_out[9] == 0x73u,
          "discovery keeps path");
    cmd[1] = CMD_EXPORT_CONTACT;
    u32 n = send_cmd(t_node_a, cmd + 1, 33u);
    CHECK(n > 4u && t_out[3] == RESP_CODE_EXPORT_CONTACT, "discovery keeps advert");
    t_blob[0] = CMD_IMPORT_CONTACT;
    memcpy(t_blob + 1, t_out + 4, n - 4u);
    send_cmd(t_node_a, t_blob, n - 3u);
    CHECK(t_out[3] == RESP_CODE_OK && g_comp_contact_cnt == 1u, "explicit import allowed");

    wr_le32(t_node_b + NODE_OFF_RTC_SEC, 1735689601u);
    strcpy((char *)(t_node_b + NODE_OFF_NAME), "Updated");
    CHECK(mc_advert_build_packet(t_node_b, t_pkt1), "build known advert");
    t_pkt1[PKT_OFF_PATH_LEN] = 1u;
    t_pkt1[PKT_OFF_PATH] = 0x73u;
    n = mc_companion_rx_packet(t_node_a, t_pkt1, t_push, t_pkt2);
    CHECK(n == 36u && t_push[3] == PUSH_CODE_ADVERT, "known peer beyond limit");
    cmd[1] = CMD_GET_CONTACT_BY_KEY;
    send_cmd(t_node_a, cmd + 1, 33u);
    CHECK_EQ(t_out[3], RESP_CODE_CONTACT, "get known contact");
    CHECK_MEM(t_out + 103, "Updated", 8u, "known contact refreshed");
    cfg[2] = 64u;
    send_cmd(t_node_a, cfg, sizeof(cfg));
    t_pass("companion_discovery_import_and_distant_update");
}

/* ============================================================================
 * TEST 25: Multi-hop (2- and 3-hop) CLI Return Path & Flood Cap Boundaries
 * Exercises app-facing SEND_TXT_MSG, stored outbound route, asymmetric return
 * paths, 2B/3B hop hashes, and configured flood.max / flood.max.unscoped caps
 * (from PR #89 by AVA55/Edward, adapted to node_flood_path_len hash mode).
 * ============================================================================ */
static void test_25_multihop_cli_with_caps(void) {
    static ALIGN4 u8 relays[3][NODE_STRUCT_SIZE];
    const u32 caps_case_count = 7u;
    for (u32 hops = 2u; hops <= 3u; ++hops) {
        u32 width = hops; /* Exercise two- and three-byte hashes. */
        const u8 width_bits = (u8)((width - 1u) << 6);
        for (u32 c = 0u; c < caps_case_count; ++c) {
            /* Learned return, flood cap at limit, cap one below path length,
             * unscoped cap at limit, unscoped blocked, 32/16 limits,
             * and an alternate return link that skips one relay. */
            u32 known = (c == 0u || c == 6u);
            u32 back_hops = (c == 6u) ? hops - 1u : hops;
            u32 blocked = (c == 2u || c == 4u);
            u32 serial = 10u * hops + c;
            init_node(t_node_a, SEED_A, "CliSender", MC_ADV_TYPE_CHAT);
            init_node(t_node_b, SEED_B, "CliTarget", MC_ADV_TYPE_REPEATER);
            wr_le16(t_node_b + NODE_OFF_FLAGS,
                    (u16)((rd_le16(t_node_b + NODE_OFF_FLAGS) & (u16)~NODE_FLAG_HASH_MODE_MASK) |
                          ((u16)(width - 1u) << NODE_FLAG_HASH_MODE_SHIFT)));
            wr_le32(t_node_a + NODE_OFF_RTC_SEC, 1770060100u + serial);
            wr_le32(t_node_b + NODE_OFF_RTC_SEC, 1770060200u + serial);
            u8 forward[9], reverse[9], back_idx[3];
            for (u32 i = 0u; i < hops; ++i) {
                u8 seed[32];
                memcpy(seed, SEED_R, sizeof(seed));
                seed[0] ^= (u8)i;
                init_node(relays[i], seed, "CliRelay", MC_ADV_TYPE_REPEATER);
                u16 flags = 1u | NODE_FLAG_FLOOD_MAX_SET;
                relays[i][NODE_OFF_MAX_HOPS] = (u8)((c <= 2u) ? hops - (c == 2u) : (c == 5u ? 32u : 63u));
                if (known || c >= 3u) {
                    flags |= NODE_FLAG_FLOOD_UNSCOPED_SET;
                    relays[i][NODE_OFF_FLOOD_MAX_UNSCOPED] = (u8)((c == 3u) ? hops : (c == 5u ? 16u : 0u));
                }
                wr_le16(relays[i] + NODE_OFF_FLAGS, flags);
                memcpy(forward + i * width, relays[i] + NODE_OFF_PUB_KEY, width);
            }
            for (u32 i = 0u; i < back_hops; ++i) {
                back_idx[i] = (u8)(hops - 1u - i - ((c == 6u && i != 0u) ? 1u : 0u));
                memcpy(reverse + i * width, relays[back_idx[i]] + NODE_OFF_PUB_KEY, width);
            }
            g_comp_contact_cnt = g_msgq_count = g_msgq_head = g_rptr_admin_cnt = 0u;
            mc_mcep_queue_reset();
            CHECK_EQ(mc_repeater_acl_upsert(t_node_a + NODE_OFF_PUB_KEY, PERM_ACL_ADMIN, 1770060000u),
                     1u, "multi_cli_admin");
            u8 cmd[148] = { CMD_DEVICE_QUERY, 14u };
            send_cmd(t_node_a, cmd, 2u);
            memset(cmd, 0, sizeof(cmd));
            cmd[0] = CMD_ADD_UPDATE_CONTACT;
            memcpy(cmd + 1u, t_node_b + NODE_OFF_PUB_KEY, 32u);
            cmd[33] = MC_ADV_TYPE_REPEATER;
            cmd[35] = (u8)(width_bits | hops);
            memcpy(cmd + 36u, forward, hops * width);
            CHECK_EQ(send_cmd(t_node_a, cmd, sizeof(cmd)), 4u, "multi_cli_contact_path_set");

            if (known) {
                u8 secret[32], plain[15] = {0};
                CHECK(mc_ed25519_key_exchange(t_node_a + NODE_OFF_PRV_KEY, t_node_b + NODE_OFF_PUB_KEY, secret),
                      "multi_cli_pair_secret");
                memset(t_pkt1, 0, sizeof(t_pkt1));
                t_pkt1[PKT_OFF_HEADER] = (MC_PT_PATH << 2) | MC_ROUTE_DIRECT;
                t_pkt1[PKT_OFF_PATH_LEN] = (u8)(width_bits | hops);
                memcpy(t_pkt1 + PKT_OFF_PATH, forward, hops * width);
                t_pkt1[PKT_OFF_PAYLOAD] = t_node_b[NODE_OFF_PUB_KEY];
                t_pkt1[PKT_OFF_PAYLOAD + 1u] = t_node_a[NODE_OFF_PUB_KEY];
                plain[0] = (u8)(width_bits | back_hops);
                memcpy(plain + 1u, reverse, back_hops * width);
                plain[1u + back_hops * width] = 0xFFu;
                wr_le32(plain + 2u + back_hops * width, serial);
                u32 n = mc_encrypt_then_mac(secret, t_pkt1 + PKT_OFF_PAYLOAD + 2u, plain, 6u + back_hops * width);
                wr_le16(t_pkt1 + PKT_OFF_PAYLOAD_LEN, (u16)(n + 2u));
                for (u32 i = 0u; i < hops; ++i)
                    CHECK_EQ(mc_mesh_route_rx(relays[i], t_pkt1), ROUTE_FORWARD_DIRECT, "multi_cli_path_forward");
                CHECK_EQ(mc_mesh_route_rx(t_node_b, t_pkt1), ROUTE_LOCAL, "multi_cli_path_target");
                CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_b, t_pkt1, t_pkt3, t_pkt2), 1u, "multi_cli_reverse_learned");
            }

            memset(cmd, 0, sizeof(cmd));
            cmd[0] = CMD_SEND_TXT_MSG;
            cmd[1] = MC_TXT_TYPE_CLI_COMMAND;
            memcpy(cmd + 7u, t_node_b + NODE_OFF_PUB_KEY, 6u);
            memcpy(cmd + 13u, "ver", 3u);
            CHECK_EQ(send_cmd(t_node_a, cmd, 16u), 13u, "multi_cli_companion_sends");
            memcpy(t_pkt1, g_comp_tx_pkt, sizeof(t_pkt1));
            CHECK_EQ(t_pkt1[PKT_OFF_PATH_LEN], width_bits | hops, "multi_cli_forward_unchanged");
            CHECK_MEM(t_pkt1 + PKT_OFF_PATH, forward, hops * width, "multi_cli_uses_saved_route");
            for (u32 i = 0u; i < hops; ++i) {
                CHECK_EQ(mc_mesh_route_rx(relays[i], t_pkt1), ROUTE_FORWARD_DIRECT, "multi_cli_ver_forward");
                CHECK_EQ(t_pkt1[PKT_OFF_PATH_LEN], width_bits | (hops - i - 1u), "multi_cli_pop_one");
            }
            CHECK_EQ(mc_mesh_route_rx(t_node_b, t_pkt1), ROUTE_LOCAL, "multi_cli_ver_local");
            CHECK_EQ(mc_repeater_rx_admin_pkt(t_node_b, t_pkt1, t_pkt3, t_pkt2), 1u, "multi_cli_ver_exec");
            CHECK_EQ(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN), 0u, "multi_cli_no_plain_ack");
            CHECK_EQ(t_pkt3[PKT_OFF_PATH_LEN], width_bits | (known ? back_hops : 0u), "multi_cli_reply_path");
            if (known) CHECK_MEM(t_pkt3 + PKT_OFF_PATH, reverse, back_hops * width, "multi_cli_reverse_order");

            u32 forwarded = 0u;
            for (u32 i = 0u; i < back_hops; ++i) {
                u32 act = mc_mesh_route_rx(relays[back_idx[i]], t_pkt3);
                if ((c == 2u && i == hops - 1u) || c == 4u) {
                    CHECK_EQ(act, ROUTE_LOCAL, "multi_cli_respects_flood_cap");
                    break;
                }
                CHECK_EQ(act, known ? ROUTE_FORWARD_DIRECT : ROUTE_FORWARD_FLOOD, "multi_cli_ver_reply_forward");
                ++forwarded;
            }
            CHECK_EQ(forwarded, c == 2u ? hops - 1u : (c == 4u ? 0u : back_hops), "multi_cli_forward_count");
            cmd[0] = CMD_SYNC_NEXT_MESSAGE;
            if (!blocked) {
                CHECK_EQ(mc_companion_rx_packet(t_node_a, t_pkt3, t_push, t_pkt2), 4u, "multi_cli_reply_received");
                CHECK(send_cmd(t_node_a, cmd, 1u) > 27u, "multi_cli_reply_available_to_app");
                CHECK_EQ(t_out[14], MC_TXT_TYPE_CLI_DATA, "multi_cli_reply_type");
                CHECK_MEM(t_out + 19u, "ommesh-fw", 9u, "multi_cli_reply_ver");
            } else {
                CHECK_EQ(send_cmd(t_node_a, cmd, 1u), 4u, "multi_cli_no_delivery_beyond_cap");
                CHECK_EQ(t_out[3], RESP_CODE_NO_MORE_MSGS, "multi_cli_no_response_when_blocked");
            }

            cmd[0] = CMD_GET_CONTACT_BY_KEY;
            memcpy(cmd + 1u, t_node_b + NODE_OFF_PUB_KEY, 32u);
            CHECK(send_cmd(t_node_a, cmd, 33u) >= 103u, "multi_cli_read_back_route");
            CHECK_EQ(t_out[38], width_bits | hops, "multi_cli_outbound_still_saved");
            CHECK_MEM(t_out + 39u, forward, hops * width, "multi_cli_outbound_not_overwritten");
        }
        t_pass(hops == 2u ? "cli_two_hops_with_configured_flood_caps"
                         : "cli_three_hops_with_configured_flood_caps");
    }
}

void test_rs291_prefs(void);
void test_security_fixes(void);
static u32 make_contact_import(u8 *sender) {
    u8 cmd = CMD_EXPORT_CONTACT;
    u32 n = send_cmd(sender, &cmd, 1u);
    CHECK(n > 4u && t_out[3] == RESP_CODE_EXPORT_CONTACT, "export self advert");
    t_blob[0] = CMD_IMPORT_CONTACT;
    memcpy(t_blob + 1, t_out + 4, n - 4u);
    return n - 3u;
}

static void test_26_contact_capacity(void) {
    init_node(t_node_a, SEED_A, "Receiver", MC_ADV_TYPE_CHAT);
    init_node(t_node_b, SEED_B, "Sender", MC_ADV_TYPE_CHAT);
    g_comp_contact_cnt = g_comp_blob_cnt = 0u;
    g_comp_manual_add = g_comp_autoadd_cfg = 0u;

    u8 add[36] = { CMD_ADD_UPDATE_CONTACT };
    add[33] = MC_ADV_TYPE_CHAT;
    add[35] = OUT_PATH_UNKNOWN;
    for (u32 i = 0; i < COMP_MAX_CONTACTS; i++) {
        wr_le32(add + 1, i + 1u);
        send_cmd(t_node_a, add, sizeof(add));
        CHECK_EQ(t_out[3], RESP_CODE_OK, "fill contacts");
    }
    CHECK_EQ(g_comp_contact_cnt, COMP_MAX_CONTACTS, "full contact table");
    g_comp_contacts_dirty = 0u;
    u32 n = make_contact_import(t_node_b);
    u32 reply = send_cmd(t_node_a, t_blob, n);
    u8 code = t_out[3], reason = t_out[4];
    u8 get[33] = { CMD_GET_CONTACT_BY_KEY };
    memcpy(get + 1, t_node_b + NODE_OFF_PUB_KEY, 32u);
    send_cmd(t_node_a, get, sizeof(get));
    CHECK(t_out[3] == RESP_CODE_ERR && t_out[4] == ERR_CODE_NOT_FOUND, "no slot for sender");
    CHECK_EQ(code, RESP_CODE_ERR, "full table must not acknowledge missing contact");
    CHECK(reply == 5u && reason == ERR_CODE_TABLE_FULL, "import reports table full");
    CHECK_EQ(g_comp_blob_cnt, 0u, "failed import leaves export cache unchanged");

    CHECK(mc_packet_parse(t_blob + 1, n - 1u, t_pkt1), "parse exported advert");
    extern u32 g_comp_adv_path_cnt;
    extern void cmp_adv_path_save(const u8 *, u8, u32, const u8 *);
    g_comp_adv_path_cnt = 0u;
    u8 route[34] = { CMD_GET_ADVERT_PATH, 0u };
    for (u8 k = 0; k < 16u; ++k) {
        u8 hop = 42u + k;
        route[2] = k + 1u;
        cmp_adv_path_save(route + 2, 1u, 1735689600u + k, &hop);
    }
    route[2] = 1u;
    send_cmd(t_node_a, route, sizeof(route));
    CHECK_EQ(t_out[3], RESP_CODE_ADVERT_PATH, "oldest route present before refusal");
    t_pkt1[PKT_OFF_PATH_LEN] = 1u;
    t_pkt1[PKT_OFF_PATH] = 77u;
    u32 push = mc_companion_rx_packet(t_node_a, t_pkt1, t_push, t_pkt2);
    CHECK_EQ(t_push[3], PUSH_CODE_CONTACTS_FULL, "auto-add reports table full");
    CHECK(push == 4u && rd_le16(t_push + 1) == 1u, "contacts full push length");
    CHECK_EQ(mc_companion_rx_packet(t_node_a, t_pkt1, 0, t_pkt2), 0u, "no push buffer");
    CHECK_EQ(g_comp_blob_cnt, 0u, "refused auto-add leaves export cache unchanged");
    CHECK_EQ(g_comp_contacts_dirty, 0u, "refusal leaves contacts clean");
    CHECK_EQ(g_comp_contact_cnt, COMP_MAX_CONTACTS, "no eviction");
    send_cmd(t_node_a, route, sizeof(route));
    CHECK(t_out[3] == RESP_CODE_ADVERT_PATH && t_out[9] == 42u, "refusal preserves oldest route");
    memcpy(route + 2, get + 1, 32u);
    send_cmd(t_node_a, route, sizeof(route));
    CHECK_EQ(t_out[3], RESP_CODE_ERR, "no rejected path");

    /* Manual discovery still offers a preview. Free one slot and retry. */
    g_comp_manual_add = 1u;
    push = mc_companion_rx_packet(t_node_a, t_pkt1, t_push, t_pkt2);
    CHECK(push == 151u && t_push[3] == PUSH_CODE_NEW_ADVERT, "manual preview at capacity");
    CHECK_EQ(g_comp_contacts_dirty, 0u, "preview does not add");
    CHECK_EQ(g_comp_blob_cnt, 1u, "preview remains exportable");
    send_cmd(t_node_a, route, sizeof(route));
    CHECK(t_out[3] == RESP_CODE_ADVERT_PATH && t_out[9] == 77u, "preview route saved");
    g_comp_adv_path_cnt = 0u;
    add[0] = CMD_REMOVE_CONTACT;
    send_cmd(t_node_a, add, 33u);
    CHECK_EQ(t_out[3], RESP_CODE_OK, "free last slot");
    send_cmd(t_node_a, t_blob, n);
    CHECK_EQ(t_out[3], RESP_CODE_OK, "import succeeds after removal");
    CHECK_EQ(g_comp_contact_cnt, COMP_MAX_CONTACTS, "last slot used");
    send_cmd(t_node_a, get, sizeof(get));
    CHECK_EQ(t_out[3], RESP_CODE_CONTACT, "imported sender is present");

    /* A full table still has room for updates to existing contacts. */
    strcpy((char *)(t_node_b + NODE_OFF_NAME), "Renamed");
    wr_le32(t_node_b + NODE_OFF_RTC_SEC, 1735689601u);
    n = make_contact_import(t_node_b);
    send_cmd(t_node_a, t_blob, n);
    CHECK_EQ(t_out[3], RESP_CODE_OK, "update at capacity");
    send_cmd(t_node_a, get, sizeof(get));
    CHECK_EQ(t_out[3], RESP_CODE_CONTACT, "get updated contact");
    CHECK_MEM(t_out + 103, "Renamed", 8u, "name updated");
    CHECK_EQ(g_comp_contact_cnt, COMP_MAX_CONTACTS, "no duplicate");
    g_comp_contacts_dirty = 0u;
    send_cmd(t_node_a, t_blob, n);
    CHECK_EQ(t_out[3], RESP_CODE_OK, "repeat import remains idempotent");
    CHECK_EQ(g_comp_contacts_dirty, 0u, "duplicate stays clean");
    wr_le32(t_node_b + NODE_OFF_RTC_SEC, 1735689602u);
    CHECK(mc_advert_build_packet(t_node_b, t_pkt1), "fresh advert");
    push = mc_companion_rx_packet(t_node_a, t_pkt1, t_push, t_pkt2);
    CHECK(push == 36u && t_push[3] == PUSH_CODE_ADVERT, "known peer at capacity");
    CHECK_EQ(g_comp_contacts_dirty, 1u, "known peer updated");

    t_node_b[NODE_OFF_ROLE] = MC_ADV_TYPE_NONE;
    n = make_contact_import(t_node_b);
    send_cmd(t_node_a, t_blob, n);
    CHECK(t_out[3] == RESP_CODE_ERR && t_out[4] == ERR_CODE_ILLEGAL_ARG, "non-contact advert");
    t_pass("companion_contact_capacity");
}

static void add_comp_contact(u8 *node, const u8 *peer, u8 flags, u8 out_plen, const u8 *out_path) {
    u8 cmd[148];
    memset(cmd, 0, sizeof(cmd));
    cmd[0] = CMD_ADD_UPDATE_CONTACT;
    memcpy(cmd + 1u, peer + NODE_OFF_PUB_KEY, 32u);
    cmd[33] = MC_ADV_TYPE_CHAT;
    cmd[34] = flags;
    cmd[35] = out_plen;
    if (out_path && out_plen != OUT_PATH_UNKNOWN) {
        u32 valid = 0u;
        u32 pbytes = cmp_path_bytes(out_plen, &valid);
        if (valid && pbytes <= 64u) memcpy(cmd + 36u, out_path, pbytes);
    }
    memcpy(cmd + 100u, peer + NODE_OFF_NAME, 31u);
    CHECK_EQ(send_cmd(node, cmd, sizeof(cmd)), 4u, "rcli_add_contact_len");
    CHECK_EQ(t_out[3], RESP_CODE_OK, "rcli_add_contact_ok");
}

static void send_cli_txt(u8 *sender, const u8 *peer_pub, const char *text) {
    u8 cmd[180];
    u32 tlen = (u32)strlen(text);
    memset(cmd, 0, sizeof(cmd));
    cmd[0] = CMD_SEND_TXT_MSG;
    cmd[1] = MC_TXT_TYPE_CLI_COMMAND;
    cmd[2] = 0u;
    memcpy(cmd + 7u, peer_pub, 6u);
    memcpy(cmd + 13u, text, tlen);
    u32 n = send_cmd(sender, cmd, 13u + tlen);
    CHECK_EQ(n, 13u, "rcli_send_len");
    CHECK_EQ(t_out[3], RESP_CODE_SENT, "rcli_send_resp");
    memcpy(t_pkt1, g_comp_tx_pkt, PKT_STRUCT_SIZE);
}

static void test_27_companion_remote_cli(void) {
    init_node(t_node_a, SEED_A, "CompA", MC_ADV_TYPE_CHAT);
    init_node(t_node_b, SEED_B, "CompB", MC_ADV_TYPE_CHAT);
    wr_le32(t_node_a + NODE_OFF_RTC_SEC, 1735700000u);
    wr_le32(t_node_b + NODE_OFF_RTC_SEC, 1735700000u);

    u8 q[2] = { CMD_DEVICE_QUERY, 3u };
    send_cmd(t_node_a, q, 2u);

    /* 1. Unauthorized contact (flags = 0): no radio reply, falls back to app inbox */
    g_comp_contact_cnt = 0u; g_msgq_head = 0u; g_msgq_count = 0u;
    add_comp_contact(t_node_a, t_node_b, 0u, OUT_PATH_UNKNOWN, 0);
    send_cli_txt(t_node_a, t_node_b + NODE_OFF_PUB_KEY, "64|ver");

    g_comp_contact_cnt = 0u; g_msgq_head = 0u; g_msgq_count = 0u;
    add_comp_contact(t_node_b, t_node_a, 0u, OUT_PATH_UNKNOWN, 0);
    u32 push = mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2);
    CHECK_EQ(push, 4u, "rcli_unauth_pushes_msg_waiting");
    CHECK_EQ(t_push[3], PUSH_CODE_MSG_WAITING, "rcli_unauth_push_code");
    CHECK_EQ(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN), 0u, "rcli_unauth_no_radio_reply");
    u8 sync_cmd = CMD_SYNC_NEXT_MESSAGE;
    u32 sn = send_cmd(t_node_b, &sync_cmd, 1u);
    CHECK_EQ(sn, 25u, "rcli_unauth_inbox_len");
    CHECK_EQ(t_out[14], MC_TXT_TYPE_CLI_COMMAND, "rcli_unauth_inbox_type");
    CHECK_MEM(t_out + 19u, "64|ver", 6u, "rcli_unauth_inbox_text");

    /* 2. Authorized contact (flags = MC_CONTACT_FLAG_REMOTE_CLI = 0x10), flood route */
    g_comp_contact_cnt = 0u; g_msgq_head = 0u; g_msgq_count = 0u;
    add_comp_contact(t_node_a, t_node_b, 0u, OUT_PATH_UNKNOWN, 0);
    send_cli_txt(t_node_a, t_node_b + NODE_OFF_PUB_KEY, "64|ver");

    g_comp_contact_cnt = 0u; g_msgq_head = 0u; g_msgq_count = 0u;
    add_comp_contact(t_node_b, t_node_a, MC_CONTACT_FLAG_REMOTE_CLI, OUT_PATH_UNKNOWN, 0);
    push = mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2);
    CHECK_EQ(push, 0u, "rcli_auth_no_inbox_push");
    CHECK_EQ(g_msgq_count, 0u, "rcli_auth_inbox_empty");
    CHECK_EQ(g_comp_rx_consumed, 1u, "rcli_auth_consumed");
    CHECK_EQ(g_comp_ack_delay_ms, MC_CLI_REPLY_DELAY_MS, "rcli_auth_delay_600ms");
    CHECK(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN) >= 20u, "rcli_auth_reply_built");
    CHECK_EQ((t_pkt2[PKT_OFF_HEADER] >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK,
             MC_PT_TXT_MSG, "rcli_auth_reply_pt_txt");
    CHECK_EQ(t_pkt2[PKT_OFF_HEADER] & MC_PH_ROUTE_MASK, MC_ROUTE_FLOOD, "rcli_auth_reply_flood");

    /* Deliver B's reply back to A */
    g_comp_contact_cnt = 0u; g_msgq_head = 0u; g_msgq_count = 0u;
    add_comp_contact(t_node_a, t_node_b, 0u, OUT_PATH_UNKNOWN, 0);
    push = mc_companion_rx_packet(t_node_a, t_pkt2, t_push, t_pkt3);
    CHECK_EQ(push, 4u, "rcli_reply_rx_push");
    CHECK_EQ(t_push[3], PUSH_CODE_MSG_WAITING, "rcli_reply_rx_waiting");
    CHECK_EQ(rd_le16(t_pkt3 + PKT_OFF_PAYLOAD_LEN), 0u, "rcli_reply_no_ack");
    sn = send_cmd(t_node_a, &sync_cmd, 1u);
    CHECK(sn >= 31u, "rcli_reply_sync_len");
    CHECK_EQ(t_out[14], MC_TXT_TYPE_CLI_DATA, "rcli_reply_txt_type_cli_data");
    CHECK_MEM(t_out + 19u, "64|ommesh-fw", 12u, "rcli_reply_ver_prefix");

    /* 3. Direct route + mutating command (set name) + unprefixed command (get name) + unknown */
    const u8 direct_hop[2] = { 0xAAu, 0xBBu };
    g_comp_contact_cnt = 0u; g_msgq_head = 0u; g_msgq_count = 0u;
    add_comp_contact(t_node_a, t_node_b, 0u, OUT_PATH_UNKNOWN, 0);
    send_cli_txt(t_node_a, t_node_b + NODE_OFF_PUB_KEY, "65|set name RemoteOk");

    g_comp_contact_cnt = 0u; g_msgq_head = 0u; g_msgq_count = 0u;
    add_comp_contact(t_node_b, t_node_a, MC_CONTACT_FLAG_REMOTE_CLI, (1u << 6) | 1u, direct_hop);
    push = mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2);
    CHECK_EQ(push, 0u, "rcli_set_name_no_push");
    CHECK_EQ(t_pkt2[PKT_OFF_HEADER] & MC_PH_ROUTE_MASK, MC_ROUTE_DIRECT, "rcli_direct_route");
    CHECK_EQ(t_pkt2[PKT_OFF_PATH_LEN], (1u << 6) | 1u, "rcli_direct_path_len");
    CHECK_MEM(t_pkt2 + PKT_OFF_PATH, direct_hop, 2u, "rcli_direct_path_bytes");
    CHECK_MEM(t_node_b + NODE_OFF_NAME, "RemoteOk", 9u, "rcli_name_applied");

    g_comp_contact_cnt = 0u; g_msgq_head = 0u; g_msgq_count = 0u;
    add_comp_contact(t_node_a, t_node_b, 0u, OUT_PATH_UNKNOWN, 0);
    CHECK_EQ(mc_companion_rx_packet(t_node_a, t_pkt2, t_push, t_pkt3), 4u, "rcli_set_name_reply_rx");
    sn = send_cmd(t_node_a, &sync_cmd, 1u);
    CHECK_EQ(sn, 24u, "rcli_set_name_reply_len");
    CHECK_MEM(t_out + 19u, "65|OK", 5u, "rcli_set_name_reply_ok");

    /* Unprefixed get name */
    send_cli_txt(t_node_a, t_node_b + NODE_OFF_PUB_KEY, "get name");
    g_comp_contact_cnt = 0u; g_msgq_head = 0u; g_msgq_count = 0u;
    add_comp_contact(t_node_b, t_node_a, MC_CONTACT_FLAG_REMOTE_CLI, (1u << 6) | 1u, direct_hop);
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 0u, "rcli_get_name_exec");
    g_comp_contact_cnt = 0u; g_msgq_head = 0u; g_msgq_count = 0u;
    add_comp_contact(t_node_a, t_node_b, 0u, OUT_PATH_UNKNOWN, 0);
    CHECK_EQ(mc_companion_rx_packet(t_node_a, t_pkt2, t_push, t_pkt3), 4u, "rcli_get_name_reply_rx");
    sn = send_cmd(t_node_a, &sync_cmd, 1u);
    CHECK_EQ(sn, 29u, "rcli_get_name_reply_len");
    CHECK_MEM(t_out + 19u, "> RemoteOk", 10u, "rcli_get_name_reply_text");

    /* Unknown command reflects XX| prefix */
    send_cli_txt(t_node_a, t_node_b + NODE_OFF_PUB_KEY, "66|bogus_cmd_xyz");
    g_comp_contact_cnt = 0u; g_msgq_head = 0u; g_msgq_count = 0u;
    add_comp_contact(t_node_b, t_node_a, MC_CONTACT_FLAG_REMOTE_CLI, OUT_PATH_UNKNOWN, 0);
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 0u, "rcli_unknown_exec");
    g_comp_contact_cnt = 0u; g_msgq_head = 0u; g_msgq_count = 0u;
    add_comp_contact(t_node_a, t_node_b, 0u, OUT_PATH_UNKNOWN, 0);
    CHECK_EQ(mc_companion_rx_packet(t_node_a, t_pkt2, t_push, t_pkt3), 4u, "rcli_unknown_reply_rx");
    sn = send_cmd(t_node_a, &sync_cmd, 1u);
    CHECK_EQ(sn, 37u, "rcli_unknown_reply_len");
    CHECK_MEM(t_out + 19u, "66|Unknown command", 18u, "rcli_unknown_reply_text");

    /* 4. Remote reboot sets NODE_FLAG_REBOOT and still produces reply packet */
    send_cli_txt(t_node_a, t_node_b + NODE_OFF_PUB_KEY, "67|reboot");
    g_comp_contact_cnt = 0u; g_msgq_head = 0u; g_msgq_count = 0u;
    add_comp_contact(t_node_b, t_node_a, MC_CONTACT_FLAG_REMOTE_CLI, OUT_PATH_UNKNOWN, 0);
    CHECK_EQ(mc_companion_rx_packet(t_node_b, t_pkt1, t_push, t_pkt2), 0u, "rcli_reboot_exec");
    CHECK((rd_le16(t_node_b + NODE_OFF_FLAGS) & NODE_FLAG_REBOOT) != 0u, "rcli_reboot_flag_set");
    CHECK(rd_le16(t_pkt2 + PKT_OFF_PAYLOAD_LEN) >= 20u, "rcli_reboot_reply_present");
    g_comp_contact_cnt = 0u; g_msgq_head = 0u; g_msgq_count = 0u;
    add_comp_contact(t_node_a, t_node_b, 0u, OUT_PATH_UNKNOWN, 0);
    CHECK_EQ(mc_companion_rx_packet(t_node_a, t_pkt2, t_push, t_pkt3), 4u, "rcli_reboot_reply_rx");
    sn = send_cmd(t_node_a, &sync_cmd, 1u);
    CHECK(sn >= 30u, "rcli_reboot_reply_len");
    CHECK_MEM(t_out + 19u, "67|OK - rebooting", 17u, "rcli_reboot_reply_text");

    t_pass("companion_remote_cli");
}

int test_main(void) {
    t_puts("=== MeshCore Unified Protocol Parity Suite ===\n");
    test_advert_cache_retention();
    test_1_channel_reactions();
    test_2_direct_reactions_and_ui_ring();
    test_3_mcrs_peer_data();
    test_4_companion_v14_cmds();
    test_5_repeater_air_and_pushes();
    test_6_ota_ui_prompt_and_progress();
    test_6b_ota_consent_bound_to_image();
    test_6c_ota_channel_isolation();
    test_7_qa_adversarial_parity();
    test_8_companion_ota_check_engine();
    test_9_v119_packet1_bugfixes();
    test_10_v119_packet2_ro_pass_and_scope0();
    test_11_v119_packet3_cli_and_tz();
    test_12_v119_packet4_telem_push_and_gps();
    test_13_cmd_parity_and_remote_reqs();
    test_14_mcrs_v2_v3_and_powersaving();
    test_15_repeater_path_hash_mode();
    test_16_mesh_lora_fwpull_end_to_end();
    test_17_security_regressions();
    test_companion_path_widths();
    test_18_companion_admission_and_backpressure();
    test_19_upstream_dm_ack_parity();
    test_20_direct_resend_and_ack_reliability();
    test_21_plain_retry_coalescing();
    test_companion_advert_cache_order();
    test_22_gps_rmc_consume_once();
    test_23_radio_apply_and_telem_push();
    test_24_repeater_direct_out_path_routing();
    test_companion_autoadd_hops();
    test_companion_distant_discovery();
    test_25_multihop_cli_with_caps();
    test_rs291_prefs();
    test_26_contact_capacity();
    test_27_companion_remote_cli();
    test_security_fixes();
    t_puts("=== ALL PROTOCOL PARITY TESTS PASSED ===\n");
    return 0;
}
