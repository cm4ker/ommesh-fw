/* ============================================================================
 * Unified Freestanding C Lightweight Wi-Fi Stack Test Suite (ARM/RV32/Xtensa)
 * Verifies:
 *   1. WPA2-PSK Crypto (SHA-1, HMAC-SHA1, PBKDF2-SHA1, PRF-512, AES-KW, CCMP)
 *   2. 802.11 MAC + WPA2-PSK 4-Way Handshake (STA <-> AP) + ESP-NOW
 *   3. IPv4 / ARP / ICMP / UDP / DHCP (Client + AP Server) / DNS / SNTP / TCP
 *   4. All 7 MeshCore Wi-Fi Apps (TCP Companion, MQTT, Wi-Fi OTA, fwstream,
 *      timefetch, ESP-NOW bridge, CLI/Prefs)
 * ============================================================================ */
#include "test_harness.h"
#include "mc_core.h"
#include "mc_board.h"

/* --- Part 1: WPA2 Crypto prototypes --- */
extern void mc_sha1(const u8 *data, u32 len, u8 *out20);
extern void mc_hmac_sha1(const u8 *key, u32 key_len, const u8 *msg, u32 msg_len, u8 *out20);
extern void mc_pbkdf2_sha1(const u8 *pass, u32 pass_len, const u8 *salt, u32 salt_len,
                           u32 iter, u8 *out32);
extern void mc_wpa2_prf512(const u8 *pmk32, const u8 *data, u32 data_len,
                           u8 *out, u32 out_len);
extern u32  mc_aes_key_wrap(const u8 *kek16, const u8 *plain, u32 n_blocks, u8 *out);
extern u32  mc_aes_key_unwrap(const u8 *kek16, const u8 *cipher, u32 n_blocks, u8 *out);
extern u32  mc_ccmp_encrypt(const u8 *tk16, const u8 *hdr24, const u8 *pn6,
                            const u8 *pt, u32 pt_len, u8 *out);
extern i32  mc_ccmp_decrypt(const u8 *tk16, const u8 *hdr24, const u8 *in,
                            u32 in_len, u8 *out_pt);
extern void mc_wpa2_kdf_sha256(const u8 *key, u32 key_len, const char *label,
                               const u8 *data, u32 data_len, u8 *out, u32 out_len);
extern void mc_hkdf_expand_sha256(const u8 *prk32, const char *info, u32 info_len,
                                  u8 *out, u32 out_len);
extern void mc_aes128_cmac(const u8 *key16, const u8 *msg, u32 msg_len, u8 *out16);
extern void mc_tkip_michael(const u8 *key8, const u8 *da6, const u8 *sa6, u8 prio,
                            const u8 *data, u32 len, u8 out8[8]);
extern i32  mc_tkip_decrypt(const u8 *tk16, const u8 *rx_mic8, const u8 *hdr24,
                            const u8 *in, u32 in_len, u8 *out_pt);
extern u32  mc_sae_prepare_commit(void *ctx, const u8 *sta_mac6, const u8 *ap_mac6,
                                  const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len,
                                  u32 use_h2e, const u8 *rand32, const u8 *mask32);
extern u32  mc_sae_build_commit_body(const void *ctx, u8 *out, u32 cap);
extern i32  mc_sae_process_commit(void *ctx, const u8 *body, u32 body_len,
                                  u8 *out_pmk32, u8 *out_pmkid16);
extern u32  mc_sae_build_confirm_body(void *ctx, u8 *out, u32 cap);
extern u32  mc_sae_verify_confirm(const void *ctx, const u8 *body, u32 body_len);
extern u32  mc_wifi_parse_beacon_ies(const u8 *frame, u32 len,
                                     u8 *out_ch, u8 *out_group, u8 *out_akm, u8 *out_caps,
                                     u16 *out_basic_rates, u16 *out_supp_rates);
extern u32  mc_wifi_rt_cli(const u8 *cmd, u32 cmd_len, u32 now_ms, u8 *out, u32 out_cap);

/* --- Part 2: 802.11 MAC + WPA2-PSK + ESP-NOW prototypes --- */
extern void mc_wifi_init(void *st, const u8 *mac6, u32 mode,
                         const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len);
extern void mc_wifi_derive_ptk(void *st);
extern u32  mc_wifi_wrap_espnow(const u8 *dst6, const u8 *src6, const u8 *payload,
                                u32 len, u8 *out80211);
extern i32  mc_wifi_unwrap_espnow(const u8 *frame80211, u32 len, u8 *out_src6,
                                  u8 *out_pay, u32 cap);
extern u32  mc_wifi_wrap_data(void *st, const u8 *eth, u32 eth_len,
                              u8 *out80211, u32 cap);
extern i32  mc_wifi_unwrap_data(void *st, const u8 *frame80211, u32 len,
                                u8 *out_eth, u32 cap);
extern u32  mc_wifi_build_mgmt(void *st, u32 subtype, u8 *out80211);
extern u32  mc_wifi_build_eapol(void *st, u32 msg_num, u8 *out80211);
extern i32  mc_wifi_handle_rx(void *st, const u8 *frame, u32 len,
                              u8 *tx_out, u32 *tx_len_out,
                              u8 *eth_out, u32 *eth_len_out);

/* --- Part 3: IPv4 / ARP / ICMP / UDP / DHCP / DNS / SNTP / TCP prototypes --- */
extern u32  mc_ip_checksum(const u8 *buf, u32 len);
extern u32  mc_ip_l4_checksum(u32 src_ip_nbo, u32 dst_ip_nbo, u32 proto,
                              const u8 *seg, u32 seg_len);
extern void mc_net_init(void *net, const u8 *mac6, u32 is_ap);
extern void mc_net_arp_update(void *net, u32 ip_nbo, const u8 *mac6);
extern const u8 *mc_net_arp_lookup(void *net, u32 ip_nbo);
extern u32  mc_net_build_udp(void *net, const u8 *dst_mac, u32 dst_ip,
                             u32 sport, u32 dport, const u8 *pay, u32 plen, u8 *eth_out);
extern u32  mc_net_build_dhcp(void *net, u32 msg_type, u8 *eth_out);
extern u32  mc_net_build_arp_req(void *net, u32 target_ip_nbo, u8 *eth_out);
extern u32  mc_net_build_dns(void *net, const u8 *host, u32 host_len, u8 *eth_out);
extern u32  mc_net_build_sntp(void *net, u32 server_ip_nbo, u8 *eth_out);
extern i32  mc_net_rx_eth(void *net, const u8 *eth, u32 len, u32 now_ms,
                          u8 *tx_out, u32 *tx_len_out,
                          u8 *app_out, u32 *app_len_out, u32 *app_sock_out);
extern i32  mc_tcp_listen(void *net, u32 local_port, u32 role);
extern i32  mc_tcp_connect(void *net, u32 dst_ip_nbo, u32 dst_port, u32 role,
                           u8 *tx_out, u32 *tx_len_out);
extern u32  mc_tcp_send(void *net, u32 sock_idx, const u8 *data, u32 len, u8 *tx_out);
extern u32  mc_tcp_close(void *net, u32 sock_idx, u8 *tx_out);
extern u32  mc_tcp_resend_syn(void *net, u32 sock_idx, u8 *tx_out);
extern u32  mc_tcp_send_ack(void *net, u32 sock_idx, u8 *tx_out);

/* --- Part 4: All 7 MeshCore Wi-Fi Applications prototypes --- */
extern void mc_sha256(const u8 *data, u32 len, u8 *out32);
extern void mc_ed25519_from_seed(const u8 *seed32, u8 *prv64, u8 *pub32);
extern void mc_ed25519_sign(const u8 *prv64, const u8 *pub32, const u8 *msg, u32 msg_len, u8 *sig64);
extern void mc_ota_init(void *sess, const void *vt, void *ctx);
extern void mc_ota_set_policy(void *sess, const void *pol, u8 board, u8 role, u32 counter);
extern u32  mc_ota_get_state(const void *sess);
extern u32  mc_ota_handle_req(void *s, u8 req_type, const u8 *in, u32 in_len, u8 *out, u32 out_cap);
#define WIFI_OTA_PWD_LEN 10u
extern i32  mc_wifi_rt_start_ap_ota_once(u32 now_ms, char *out_ssid, char *out_pwd, u32 *out_code);
extern i32  mc_wifi_rt_start_ap_ota(const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len,
                                    u32 ota_code, u32 now_ms);
extern void mc_wifi_rt_stop(void);
extern void mc_wapp_init(void *app);
extern void mc_wapp_ota_start(void *app, u32 code, u32 now_ms);
extern u32  mc_wapp_ota_check_code(void *app, const u8 *req, u32 req_len);
extern i32  mc_wapp_ota_handle_http(void *app, const u8 *rx, u32 rx_len, u32 now_ms,
                                    u8 *http_rsp, u32 *rsp_len_out,
                                    u8 *chunk_out, u32 *chunk_len_out);
extern u32  mc_wapp_timefetch_build_req(const u8 *nonce8, const u8 *host, u32 host_len, u8 *out);
extern i32  mc_wapp_timefetch_parse_rsp(const u8 *rsp, u32 rsp_len, u8 *out_tok85);
extern u32  mc_wapp_fwstream_build_req(const u8 *path, u32 path_len, const u8 *host, u32 host_len, u8 *out);
extern i32  mc_wapp_fwstream_feed(void *app, const u8 *rx, u32 rx_len, u8 *chunk_out);
extern u32  mc_wapp_mqtt_backoff_ms(u32 failures);
extern u32  mc_wapp_mqtt_build_pingreq(u8 *out2);
extern u32  mc_wapp_mqtt_check_connack(const u8 *rx, u32 rx_len);
extern u32  mc_wapp_mqtt_build_connect_jwt(const u8 *prv64, const u8 *pub32,
                                           const u8 *cid, u32 cid_len,
                                           const u8 *host, u32 host_len,
                                           u32 now_sec, u8 *out, u32 out_cap);
extern u32  mc_wapp_comp_wrap_tx(const u8 *frame, u32 frame_len, u8 *out);
extern i32  mc_wapp_comp_unwrap_rx(const u8 *rx, u32 rx_len, u8 *out_frame, u32 out_cap);
extern u32  mc_wapp_espnow_tx_bridge(const u8 *src_mac6, const u8 *pkt_wire, u32 pkt_len, u8 *out80211);
extern i32  mc_wapp_espnow_rx_bridge(const u8 *frame80211, u32 len, u8 *out_src6, u8 *out_wire, u32 cap);
extern u8   g_wifi_mac[];
extern u8   g_wifi_net[];
extern u8   g_wifi_app[];
extern i32  mc_wifi_rt_start_sta(const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len);
extern i32  mc_wifi_rt_poll(u32 now_ms);
extern u32  mc_wifi_rt_timefetch_online(void);
extern u32  mc_wifi_rt_timefetch_start(const u8 *nonce8, const char *server);
extern i32  mc_wifi_rt_timefetch_take(u8 *out_nonce8, u8 *out_tok85);
extern void mc_wifi_rt_set_node(void *node);
/* Exercise the device query fallback without starting the MQTT poller. */
NodeState g_node_state;
extern u32 mc_companion_handle_tcp(NodeState *, const u8 *, u32, u8 *);
extern u32 g_comp_ble_pin, g_comp_app_ver;
extern u8 g_comp_active_link;
extern void mc_wifi_rt_comp_bind(u32 (*handler)(const u8 *, u32, u8 *));
extern void mc_wifi_rt_comp_set_en(u32 en);
extern void mc_wifi_rt_comp_push(const u8 *, u32);
static u32 test_comp_dispatch(const u8 *in, u32 len, u8 *out) {
    return mc_companion_handle_tcp(&g_node_state, in, len, out);
}
const McBoardDesc g_board_desc = {
    .board_id = BOARD_HELTEC_V4, .mcep_board_id = MCEP_BOARD_HELTEC_V4,
    .name_ptr = "Heltec V4", .mfr_ptr = "ommesh-fw ESP32-S3",
};
u32 g_fem_kind;
extern i32  mc_wifi_rt_mqtt_push(const u8 *raw, u32 raw_len, u32 rx_meta);
extern void mc_wifi_rt_mqtt_request_status(void);
extern void mc_wifi_rt_set_noise_floor(i32 nf);
extern void mc_wifi_rt_get_mqtt_info(u32 out5[5]);
extern u32  mc_wifi_rt_get_mqtt_broker_state(u32 idx);
extern u32  mc_wifi_rt_get_ip(void);
extern u32  mc_wifi_rt_is_connecting(void);
extern u32  mc_wifi_rt_is_awake(void);
extern void mc_wifi_rt_set_ps(u32 en, u32 now_ms);
extern i32  mc_wifi_rt_get_init_err(void);
extern u32  mc_wifi_rt_is_active(void);
extern u32  mc_wifi_rt_fwfetch_progress(u32 *out_done, u32 *out_total);
extern u32  mc_tcp_tick(void *net, u32 now_ms, u32 comp_idle_ms, u8 *tx_out);
extern u32  mc_tcp_take_rst(void *net, u8 *tx_out);
extern u32  g_wifi_mqtt_pub_cnt;
static void test_mqtt_flags(u32 flags) {
    g_cli_prefs.mqtt_status_cfg = flags & 1u;
    g_cli_prefs.mqtt_packets = (flags >> 1) & 1u;
    g_cli_prefs.mqtt_tx = (flags >> 2) & 1u;
    g_cli_prefs.mqtt_raw = (flags >> 3) & 1u;
}
extern u32  mc_mqtt_format_topic(const u8 *iata, const u8 *pub32, const u8 *leaf, u8 *out, u32 cap);
extern u32  mc_mqtt_format_packet_json(const u8 *node, const u8 *raw, u32 raw_len, u32 rx_meta, u8 *out, u32 cap);
extern u32  mc_mqtt_format_status_json(const u8 *node, const u8 *model, i32 nf, u32 online, u8 *out, u32 cap);

/* Minimal in-memory 802.11 HAL loop for mc_wifi_rt_poll TimeFetch, TCP OTA & AP HTTP OTA loopback */
static u8  g_hal_tx_buf[1600] ALIGN4;
static u32 g_hal_tx_len = 0;
static u8  g_hal_tx_q[4][1600] ALIGN4;
static u32 g_hal_tx_ql[4];
static u32 g_hal_tx_rates[4];
static u32 g_hal_tx_qn = 0;
static u8  g_hal_rx_buf[1600] ALIGN4;
static u32 g_hal_rx_len = 0;

/* Reply to a captured DNS/SNTP query: swap addresses and ports of the request */
static u32 t_udp_reply(void *net, const u8 *query_eth, const u8 *dst_mac, const u8 *pay, u32 plen, u8 *out) {
    u8 *n = (u8 *)net;
    u32 own = rd_le32(n + NET_OFF_IP);
    u32 sport = ((u32)query_eth[34] << 8) | query_eth[35];
    u32 dport = ((u32)query_eth[36] << 8) | query_eth[37];
    wr_le32(n + NET_OFF_IP, rd_le32(query_eth + 30));
    u32 len = mc_net_build_udp(net, dst_mac, rd_le32(query_eth + 26), dport, sport, pay, plen, out);
    wr_le32(n + NET_OFF_IP, own);
    return len;
}

/* Deterministic stand-in for the hardware RNG (never repeats within a run) */
void hal_rng_fill(u8 *dst, u32 len) {
    static u32 s = 0x1D872B41u;
    for (u32 i = 0u; i < len; i++) {
        s ^= s << 13; s ^= s >> 17; s ^= s << 5;
        dst[i] = (u8)s;
    }
}

/* Mock ESP32-S3 OTA target for end-to-end TCP :5000 & AP HTTP /update tests */
typedef struct {
    u32 (*capacity)(void *);
    u32 (*erase)(void *, u32, u32);
    u32 (*write)(void *, u32, const u8 *, u32);
    u32 (*read)(void *, u32, u8 *, u32);
    u32 (*activate_with)(void *, u32, u32);
    u32 (*running_capacity)(void *);
    u32 (*read_running)(void *, u32, u8 *, u32);
    u32 format_type;
    u32 chip_id;
    u32 load_addr;
    const char *fw_ver;
} TestOtaVtable;

typedef struct {
    const u8 *roots;
    u32 roots_count;
    const u8 *owners;
    u32 owners_count;
    u8 board;
    u8 role;
    u16 _pad;
    u32 min_counter;
} TestRelPolicy;

typedef struct {
    u8  board;
    u8  role;
    u8  channel;
    u8  fresh;
    u32 counter;
    u32 base_len;
    u8  base_sha8[8];
    u8  owner8[8];
    u32 max_file;
} TestFwQuery;

typedef struct {
    u8   status;
    u8   ver_len;
    u16  retry_secs;
    u32  len;
    u32  id;
    u32  counter;
    char version[32];
} TestFwOffer;

typedef struct {
    TestFwQuery query;
    u32  slot;
    u32  flash_addr;
    u32  slot_cap;
    char server[64];
} TestFwFetchJob;

extern void mc_fwstore_init(const void *flash_ops, u32 region_base, u32 slot_size, u32 num_slots);
extern void mc_fwstore_sync(u32 online, const char *server, u32 now_sec);
extern u32  mc_fwstore_is_online(void);
extern void mc_fwstore_offer(const TestFwQuery *q, u32 now_sec, TestFwOffer *out);
extern u32  mc_fwstore_take_pending_fetch(TestFwFetchJob *out);

static u8  g_test_fwf_flash[8192] ALIGN4;
static u32 g_test_fwf_erase_cnt = 0;
static u32 g_test_fwf_write_cnt = 0;
static i32 t_fwf_fl_read(void *ctx, u32 addr, u8 *out, u32 len) {
    (void)ctx;
    if (addr + len > sizeof(g_test_fwf_flash)) return MC_FL_ERR;
    memcpy(out, g_test_fwf_flash + addr, len);
    return MC_FL_OK;
}
static i32 t_fwf_fl_write(void *ctx, u32 addr, const u8 *src, u32 len) {
    (void)ctx;
    if (addr + len > sizeof(g_test_fwf_flash)) return MC_FL_ERR;
    memcpy(g_test_fwf_flash + addr, src, len);
    g_test_fwf_write_cnt++;
    return MC_FL_OK;
}
static i32 t_fwf_fl_erase(void *ctx, u32 addr, u32 len) {
    (void)ctx;
    if (addr + len > sizeof(g_test_fwf_flash)) return MC_FL_ERR;
    memset(g_test_fwf_flash + addr, 0xFF, len);
    g_test_fwf_erase_cnt++;
    return MC_FL_OK;
}
const FlashOps g_esp_flash_ops = { t_fwf_fl_read, t_fwf_fl_write, t_fwf_fl_erase, 0 };

static u8  g_test_ota_stage[8192] ALIGN4;
static u8  g_test_ota_sess[4096] ALIGN4;
static u32 g_test_ota_activate_cnt = 0;
static u32 g_test_ota_activated_sz = 0;

static u32 t_ota_cap(void *c) { (void)c; return sizeof(g_test_ota_stage); }
static u32 t_ota_erase(void *c, u32 off, u32 len) {
    (void)c; if (off + len > sizeof(g_test_ota_stage)) return 0u;
    memset(g_test_ota_stage + off, 0xFF, len); return 1u;
}
static u32 t_ota_write(void *c, u32 off, const u8 *d, u32 len) {
    (void)c; if (off + len > sizeof(g_test_ota_stage)) return 0u;
    memcpy(g_test_ota_stage + off, d, len); return 1u;
}
static u32 t_ota_read(void *c, u32 off, u8 *b, u32 len) {
    (void)c; if (off + len > sizeof(g_test_ota_stage)) return 0u;
    memcpy(b, g_test_ota_stage + off, len); return 1u;
}
static u32 t_ota_activate(void *c, u32 sz, u32 allow_no_rb) {
    (void)c; (void)allow_no_rb;
    g_test_ota_activate_cnt++;
    g_test_ota_activated_sz = sz;
    return OTA_ERR_OK;
}
static u32 t_ota_rcap(void *c) { (void)c; return 0u; }
static u32 t_ota_rread(void *c, u32 off, u8 *b, u32 len) {
    (void)c; (void)off; (void)b; (void)len; return 0u;
}

static const TestOtaVtable g_test_ota_vt = {
    t_ota_cap, t_ota_erase, t_ota_write, t_ota_read, t_ota_activate, t_ota_rcap, t_ota_rread,
    0u, 9u, 0u, "D324" /* format_type=0 (ESP32), chip_id=9 (ESP32-S3) */
};
static u32 g_mock_init_cnt     = 0;
static u32 g_mock_deinit_cnt   = 0;
static u32 g_mock_recover_cnt  = 0;
static u32 g_mock_rf_sleep_cnt = 0;
static u32 g_mock_rf_wake_cnt  = 0;
static u32 g_mock_bssid_sets   = 0;
static u32 g_mock_bssid_clrs   = 0;
static i32 g_mock_init_rc      = 0;
static i32 g_mock_tx_ack_rc    = 1;
static u32 g_reject_sleep_null, g_ack_waits;
static u32 g_mock_ch           = 1;
static u32 g_mock_tx_rate      = 0;
static i32 g_mock_rssi         = -50;
static u32 g_mock_ble_conn     = 0;
u32 g_s3_ble_running           = 0;
u32 hal_ble_is_connected(void) { return g_mock_ble_conn; }

void hal_wifi_read_mac(u8 *mac6) {
    mac6[0] = 0x02; mac6[1] = 0x50; mac6[2] = 0x4B; mac6[3] = 0x49; mac6[4] = 0x4F; mac6[5] = 0x01;
}
i32  hal_wifi_init(const u8 *mac6) {
    (void)mac6;
    g_mock_init_cnt++;
    return g_mock_init_rc;
}
void hal_wifi_set_channel(u32 ch) { g_mock_ch = ch; }
void hal_wifi_set_tx_rate(u32 rate_code) { g_mock_tx_rate = rate_code; }
i32  hal_wifi_last_rssi(void) { return g_mock_rssi; }
void hal_wifi_set_bssid(const u8 *b) {
    if (!b || (b[0] | b[1] | b[2] | b[3] | b[4] | b[5]) == 0u) g_mock_bssid_clrs++;
    else g_mock_bssid_sets++;
}
void hal_wifi_recover(void) { g_mock_recover_cnt++; }
void hal_wifi_deinit(void)  { g_mock_deinit_cnt++; }
void hal_wifi_rf_sleep(void) { g_mock_rf_sleep_cnt++; }
void hal_wifi_rf_wake(u32 ch) { (void)ch; g_mock_rf_wake_cnt++; }
i32  hal_wifi_tx_wait_ack(u32 timeout_us) { (void)timeout_us; g_ack_waits++; return g_mock_tx_ack_rc; }
i32  hal_wifi_tx_raw(const u8 *frame, u32 len) {
    if (g_reject_sleep_null && len == 24u && frame[0] == 0x48u && frame[1] == 0x11u) return -1;
    if (len <= sizeof(g_hal_tx_buf)) {
        memcpy(g_hal_tx_buf, frame, len);
        g_hal_tx_len = len;
        if (g_hal_tx_qn < 4u) {
            memcpy(g_hal_tx_q[g_hal_tx_qn], frame, len);
            g_hal_tx_ql[g_hal_tx_qn] = len;
            g_hal_tx_rates[g_hal_tx_qn] = g_mock_tx_rate;
            g_hal_tx_qn++;
        }
    }
    return (i32)len;
}
u32  hal_wifi_poll_rx(u8 *out, u32 cap) {
    u32 n = g_hal_rx_len;
    if (!n || n > cap) return 0;
    memcpy(out, g_hal_rx_buf, n);
    g_hal_rx_len = 0;
    return n;
}

static void test_wpa2_crypto(void) {
    /* 1. FIPS 180-4 SHA-1("abc") */
    {
        const u8 msg[3] = { 'a', 'b', 'c' };
        const u8 exp[20] = {
            0xa9,0x99,0x3e,0x36, 0x47,0x06,0x81,0x6a,
            0xba,0x3e,0x25,0x71, 0x78,0x50,0xc2,0x6c,
            0x9c,0xd0,0xd8,0x9d
        };
        u8 out[20];
        mc_sha1(msg, 3, out);
        CHECK_MEM(out, exp, 20, "SHA-1('abc') FIPS 180-4");
        t_pass("SHA-1('abc') FIPS 180-4");
    }

    /* 2. RFC 2202 HMAC-SHA1 Test Case 2 */
    {
        const u8 key[4] = { 'J','e','f','e' };
        const u8 msg[28] = "what do ya want for nothing?";
        const u8 exp[20] = {
            0xef,0xfc,0xdf,0x6a, 0xe5,0xeb,0x2f,0xa2,
            0xd2,0x74,0x16,0xd5, 0xf1,0x84,0xdf,0x9c,
            0x25,0x9a,0x7c,0x79
        };
        u8 out[20];
        mc_hmac_sha1(key, 4, msg, 28, out);
        CHECK_MEM(out, exp, 20, "HMAC-SHA1 RFC 2202 TC2");
        t_pass("HMAC-SHA1 RFC 2202 TC2");
    }

    /* 3. IEEE 802.11i WPA2-PSK PBKDF2-SHA1("password", "IEEE", 4096) */
    {
        const u8 pass[8] = "password";
        const u8 ssid[4] = "IEEE";
        const u8 exp[32] = {
            0xf4,0x2c,0x6f,0xc5, 0x2d,0xf0,0xeb,0xef,
            0x9e,0xbb,0x4b,0x90, 0xb3,0x8a,0x5f,0x90,
            0x2e,0x83,0xfe,0x1b, 0x13,0x5a,0x70,0xe2,
            0x3a,0xed,0x76,0x2e, 0x97,0x10,0xa1,0x2e
        };
        u8 out[32];
        mc_pbkdf2_sha1(pass, 8, ssid, 4, 4096, out);
        CHECK_MEM(out, exp, 32, "PBKDF2-SHA1 IEEE 802.11i WPA2 PMK");
        t_pass("PBKDF2-SHA1 IEEE 802.11i WPA2 PMK (4096 iter)");
    }

    /* 4. IEEE 802.11i PRF-384 (48-byte PTK derivation) */
    {
        u8 pmk[32], data[76], ptk[48], ptk2[48];
        for (u32 i = 0; i < 32; i++) pmk[i] = (u8)(i + 1);
        for (u32 i = 0; i < 76; i++) data[i] = (u8)(0xA0 + i);
        mc_wpa2_prf512(pmk, data, 76, ptk, 48);
        mc_wpa2_prf512(pmk, data, 76, ptk2, 48);
        CHECK_MEM(ptk, ptk2, 48, "WPA2 PRF-384 deterministic");
        u8 msg[23 + 76 + 1];
        const char lbl[23] = "Pairwise key expansion";
        memcpy(msg, lbl, 23);
        memcpy(msg + 23, data, 76);
        msg[99] = 0;
        u8 ref[20];
        mc_hmac_sha1(pmk, 32, msg, 100, ref);
        CHECK_MEM(ptk, ref, 20, "WPA2 PRF-384 block 0 exact");
        t_pass("WPA2 PRF-384 PTK derivation");
    }

    /* 5. RFC 3394 AES-128 Key Wrap & Unwrap official NIST test vector */
    {
        const u8 kek[16] = {
            0x00,0x01,0x02,0x03, 0x04,0x05,0x06,0x07,
            0x08,0x09,0x0A,0x0B, 0x0C,0x0D,0x0E,0x0F
        };
        const u8 key_data[16] = {
            0x00,0x11,0x22,0x33, 0x44,0x55,0x66,0x77,
            0x88,0x99,0xAA,0xBB, 0xCC,0xDD,0xEE,0xFF
        };
        const u8 exp_wrap[24] = {
            0x1F,0xA6,0x8B,0x0A, 0x81,0x12,0xB4,0x47,
            0xAE,0xF3,0x4B,0xD8, 0xFB,0x5A,0x7B,0x82,
            0x9D,0x3E,0x86,0x23, 0x71,0xD2,0xCF,0xE5
        };
        u8 wrapped[24], unwrapped[16];
        u32 wlen = mc_aes_key_wrap(kek, key_data, 2, wrapped);
        CHECK_EQ(wlen, 24, "RFC 3394 AES-KW len");
        CHECK_MEM(wrapped, exp_wrap, 24, "RFC 3394 AES-KW ciphertext");

        u32 ok = mc_aes_key_unwrap(kek, wrapped, 2, unwrapped);
        CHECK_EQ(ok, 1, "RFC 3394 AES-KW unwrap ok");
        CHECK_MEM(unwrapped, key_data, 16, "RFC 3394 AES-KW plaintext");

        wrapped[0] ^= 0x01;
        u32 bad = mc_aes_key_unwrap(kek, wrapped, 2, unwrapped);
        CHECK_EQ(bad, 0, "RFC 3394 AES-KW tamper rejected");
        t_pass("RFC 3394 AES-128 Key Wrap/Unwrap + tamper");
    }

    /* 6. IEEE 802.11i AES-128-CCMP Encrypt / Decrypt + Tamper Check */
    {
        const u8 tk[16] = {
            0xC9,0x7C,0x1F,0x67, 0xCE,0x37,0x11,0x85,
            0x51,0x4A,0x8A,0x19, 0xF2,0xBD,0xD5,0x2F
        };
        const u8 hdr[24] = {
            0x08, 0x41, 0x00, 0x00,
            0x02, 0x00, 0x00, 0x00, 0x00, 0x01,
            0x02, 0x00, 0x00, 0x00, 0x00, 0x02,
            0x02, 0x00, 0x00, 0x00, 0x00, 0x03,
            0x10, 0x00
        };
        const u8 pn[6] = { 0x01, 0x00, 0x00, 0x00, 0x00, 0x00 };
        const u8 pt[29] = "Hello MeshCore Pure-ASM WiFi!";
        u8 enc[64], dec[64];

        u32 elen = mc_ccmp_encrypt(tk, hdr, pn, pt, 29, enc);
        CHECK_EQ(elen, 29 + 16, "CCMP encrypt len");
        CHECK_EQ(enc[3], 0x20, "CCMP ExtIV byte");
        CHECK(memcmp(enc + 8, pt, 29) != 0, "CCMP ciphertext != plaintext");

        i32 dlen = mc_ccmp_decrypt(tk, hdr, enc, elen, dec);
        CHECK_EQ((u32)dlen, 29, "CCMP decrypt len");
        CHECK_MEM(dec, pt, 29, "CCMP roundtrip plaintext");

        enc[12] ^= 0x80;
        CHECK(mc_ccmp_decrypt(tk, hdr, enc, elen, dec) == -1, "CCMP tamper ct rejected");
        enc[12] ^= 0x80;

        u8 bad_hdr[24];
        memcpy(bad_hdr, hdr, 24);
        bad_hdr[9] ^= 0x01;
        CHECK(mc_ccmp_decrypt(tk, bad_hdr, enc, elen, dec) == -1, "CCMP tamper AAD rejected");

        /* IEEE 802.11i QoS Data (FC0=0x88, TID=3 at hdr[24]) CCMP roundtrip + tamper */
        u8 qhdr[26];
        memcpy(qhdr, hdr, 24);
        qhdr[0] = 0x88; qhdr[24] = 0x03; qhdr[25] = 0x00;
        u32 qelen = mc_ccmp_encrypt(tk, qhdr, pn, pt, 29, enc);
        CHECK_EQ(qelen, 29 + 16, "QoS CCMP encrypt len");
        i32 qdlen = mc_ccmp_decrypt(tk, qhdr, enc, qelen, dec);
        CHECK_EQ((u32)qdlen, 29, "QoS CCMP decrypt len");
        CHECK_MEM(dec, pt, 29, "QoS CCMP roundtrip plaintext");
        qhdr[24] = 0x04; /* tampered QoS TID must fail MIC */
        CHECK(mc_ccmp_decrypt(tk, qhdr, enc, qelen, dec) == -1, "QoS CCMP tamper TID rejected");
        t_pass("IEEE 802.11i AES-128-CCMP Encrypt/Decrypt + QoS + tamper");
    }
}

static void test_wifi_mac(void) {
    static u8 sta[WIFI_STATE_SIZE] ALIGN4;
    static u8 ap[WIFI_STATE_SIZE] ALIGN4;
    static u8 frame_a[512] ALIGN4;
    static u8 frame_b[512] ALIGN4;
    static u8 eth_buf[512] ALIGN4;

    const u8 sta_mac[6] = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
    const u8 ap_mac[6]  = { 0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE };
    const u8 ssid[]     = "MeshCore-OTA";
    const u8 pwd[]      = "supersecret123";

    /* 1. ESP-NOW Action frame wrap / unwrap roundtrip */
    {
        const u8 bcast[6] = { 0xFF,0xFF,0xFF,0xFF,0xFF,0xFF };
        const u8 msg[] = "LVSITANOS-BRIDGE-PKT";
        u32 flen = mc_wifi_wrap_espnow(bcast, sta_mac, msg, 20, frame_a);
        CHECK_EQ(flen, 39 + 20, "ESP-NOW frame len");
        u8 src[6], pay[64];
        i32 plen = mc_wifi_unwrap_espnow(frame_a, flen, src, pay, 64);
        CHECK_EQ((u32)plen, 20, "ESP-NOW unwrap len");
        CHECK_MEM(src, sta_mac, 6, "ESP-NOW src MAC");
        CHECK_MEM(pay, msg, 20, "ESP-NOW payload");
        t_pass("802.11 ESP-NOW Action frame wrap/unwrap");
    }

    /* 2. Full End-to-End STA <-> AP WPA2-PSK 4-Way Handshake + CCMP Data! */
    mc_wifi_init(sta, sta_mac, WIFI_MODE_STA, ssid, 12, pwd, 14);
    mc_wifi_init(ap,  ap_mac,  WIFI_MODE_AP,  ssid, 12, pwd, 14);
    CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_SCAN, "STA starts in SCAN");
    CHECK_EQ(ap[WIFI_OFF_STATE], WIFI_ST_AP_READY, "AP starts in AP_READY");
    CHECK_MEM(sta + WIFI_OFF_PMK, ap + WIFI_OFF_PMK, 32, "STA/AP PMK match");

    /* Evil twin: same SSID, no encryption. A STA with a password must keep scanning. */
    u32 tx_len = 0, eth_len = 0;
    {
        static u8 twin[WIFI_STATE_SIZE] ALIGN4;
        const u8 twin_mac[6] = { 0x02, 0xEE, 0xEE, 0xEE, 0xEE, 0x01 };
        mc_wifi_init(twin, twin_mac, WIFI_MODE_AP, ssid, 12, (const u8 *)"", 0);
        u32 tl = mc_wifi_build_mgmt(twin, WLAN_SUB_BEACON, frame_a);
        i32 tev = mc_wifi_handle_rx(sta, frame_a, tl, frame_b, &tx_len, eth_buf, &eth_len);
        CHECK(tev == 0 && tx_len == 0u, "open evil twin ignored");
        CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_SCAN, "open evil twin: STA keeps scanning");
        t_pass("Wi-Fi password never downgrades to an open network");
    }

    /* Step A: AP sends Beacon -> STA discovers AP and produces Auth Req */
    u32 blen = mc_wifi_build_mgmt(ap, WLAN_SUB_BEACON, frame_a);
    CHECK(blen > 50, "AP Beacon built");
    i32 ev = mc_wifi_handle_rx(sta, frame_a, blen, frame_b, &tx_len, eth_buf, &eth_len);
    CHECK_EQ((u32)ev, 3, "STA scanned AP Beacon");
    CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_AUTH, "STA -> AUTH");
    CHECK(tx_len == 30, "STA built Auth Req");

    /* Step B: AP receives Auth Req -> sends Auth Resp -> STA sends Assoc Req */
    ev = mc_wifi_handle_rx(ap, frame_b, tx_len, frame_a, &tx_len, eth_buf, &eth_len);
    CHECK_EQ((u32)ev, 3, "AP handled Auth Req");
    ev = mc_wifi_handle_rx(sta, frame_a, tx_len, frame_b, &tx_len, eth_buf, &eth_len);
    CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_ASSOC, "STA -> ASSOC");
    CHECK(tx_len > 60, "STA built Assoc Req w/ RSN IE");

    /* Step C: AP receives Assoc Req -> sends Assoc Resp -> STA waits for EAPOL M1 */
    ev = mc_wifi_handle_rx(ap, frame_b, tx_len, frame_a, &tx_len, eth_buf, &eth_len);
    CHECK_EQ((u32)ev, 3, "AP handled Assoc Req");
    ev = mc_wifi_handle_rx(sta, frame_a, tx_len, frame_b, &tx_len, eth_buf, &eth_len);
    CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_EAPOL_M1, "STA -> EAPOL_M1");

    /* Step D: WPA2-PSK 4-Way Handshake: M1 -> M2 -> M3 -> M4 */
    u32 m1_len = mc_wifi_build_eapol(ap, 1, frame_a);
    CHECK(m1_len > 120, "AP built EAPOL M1");

    /* STA receives M1 -> derives PTK -> sends M2 */
    ev = mc_wifi_handle_rx(sta, frame_a, m1_len, frame_b, &tx_len, eth_buf, &eth_len);
    CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_EAPOL_M3, "STA -> EAPOL_M3");
    CHECK(tx_len > 140, "STA built EAPOL M2 w/ MIC + RSN IE");

    /* AP receives M2 -> verifies MIC -> wraps GTK -> sends M3 */
    ev = mc_wifi_handle_rx(ap, frame_b, tx_len, frame_a, &tx_len, eth_buf, &eth_len);
    CHECK_EQ((u32)ev, 3, "AP verified M2 MIC");
    CHECK_MEM(sta + WIFI_OFF_PTK, ap + WIFI_OFF_PTK, 48, "STA/AP derived identical 48B PTK!");
    CHECK(tx_len > 170, "AP built EAPOL M3 w/ AES-KW GTK");

    /* STA receives M3 -> verifies MIC -> unwraps GTK -> sends M4 -> CONNECTED! */
    ev = mc_wifi_handle_rx(sta, frame_a, tx_len, frame_b, &tx_len, eth_buf, &eth_len);
    CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_CONNECTED, "STA -> CONNECTED");
    CHECK((sta[WIFI_OFF_FLAGS] & WIFI_FLG_PTK_VALID) != 0, "STA PTK installed");
    CHECK((sta[WIFI_OFF_FLAGS] & WIFI_FLG_GTK_VALID) != 0, "STA GTK installed");
    CHECK_MEM(sta + WIFI_OFF_GTK, ap + WIFI_OFF_GTK, 16, "STA unwrapped AP GTK exact!");

    /* AP receives M4 -> verifies MIC -> installs PTK! */
    u32 m4_len = tx_len;
    ev = mc_wifi_handle_rx(ap, frame_b, m4_len, frame_a, &tx_len, eth_buf, &eth_len);
    CHECK((ap[WIFI_OFF_FLAGS] & WIFI_FLG_PTK_VALID) != 0, "AP PTK installed");
    {
        static u8 state[WIFI_STATE_SIZE] ALIGN4, eth[64], out[100];
        const u8 last[6] = {255,255,255,255,255,255};
        memcpy(state, sta, sizeof(state));
        memcpy(state + WIFI_OFF_TX_PN, last, 6);
        state[WIFI_OFF_TX_PN]--;
        CHECK_EQ(mc_wifi_wrap_data(state, eth, 64, out, 97), 0, "short CCMP output rejected");
        CHECK_EQ(state[WIFI_OFF_TX_PN], 254, "short output consumes no PN");
        CHECK_EQ(mc_wifi_wrap_data(state, eth, 64, out, 98), 98, "last CCMP packet fits");
        memset(out, 0x5a, sizeof(out));
        CHECK_EQ(mc_wifi_wrap_data(state, eth, 64, out, 98), 0, "CCMP cannot wrap PN");
        CHECK_MEM(state + WIFI_OFF_TX_PN, last, 6, "exhausted PN unchanged");
        CHECK_EQ(out[0], 0x5a, "rejected CCMP writes no header");
        t_pass("Wi-Fi CCMP capacity and packet-number exhaustion");
    }
    {
        /* A repeated M4 must not restart the packet numbers of the installed key */
        const u8 pn_tx[6] = { 0x55u, 1u, 0u, 0u, 0u, 0u }, pn_rx[6] = { 0x77u, 2u, 0u, 0u, 0u, 0u };
        u8 sv_tx[6], sv_rx[6];
        memcpy(sv_tx, ap + WIFI_OFF_TX_PN, 6); memcpy(sv_rx, ap + WIFI_OFF_TX_PN + 8u, 6);
        memcpy(ap + WIFI_OFF_TX_PN, pn_tx, 6); memcpy(ap + WIFI_OFF_TX_PN + 8u, pn_rx, 6);
        (void)mc_wifi_handle_rx(ap, frame_b, m4_len, frame_a, &tx_len, eth_buf, &eth_len);
        CHECK_MEM(ap + WIFI_OFF_TX_PN, pn_tx, 6, "M26: replayed M4 keeps TX PN");
        CHECK_MEM(ap + WIFI_OFF_TX_PN + 8u, pn_rx, 6, "M26: replayed M4 keeps RX PN");
        memcpy(ap + WIFI_OFF_TX_PN, sv_tx, 6); memcpy(ap + WIFI_OFF_TX_PN + 8u, sv_rx, 6);
    }
    CHECK((ap[WIFI_OFF_FLAGS] & WIFI_FLG_AP_CLI_AUTH) != 0, "AP client authenticated");
    t_pass("802.11 STA<->AP WPA2-PSK 4-Way Handshake + GTK unwrap");

    /* Step E: Encrypted CCMP Ethernet frame STA -> AP -> STA! */
    u8 eth_tx[64];
    memcpy(eth_tx, ap_mac, 6);
    memcpy(eth_tx + 6, sta_mac, 6);
    eth_tx[12] = 0x08; eth_tx[13] = 0x00;
    memcpy(eth_tx + 14, "ENCRYPTED-CCMP-PAYLOAD-12345", 28);
    u32 wlen = mc_wifi_wrap_data(sta, eth_tx, 42, frame_a, sizeof(frame_a));
    CHECK_EQ(wlen, 24 + 8 + 28 + 16, "STA CCMP-wrapped 802.11 len");
    CHECK((frame_a[1] & WLAN_FC1_PROTECTED) != 0, "Protected bit set");

    ev = mc_wifi_handle_rx(ap, frame_a, wlen, frame_b, &tx_len, eth_buf, &eth_len);
    CHECK_EQ((u32)ev, 1, "AP decrypted CCMP Data frame");
    CHECK_EQ(eth_len, 42, "AP unwrapped eth len");
    CHECK_MEM(eth_buf, eth_tx, 42, "AP decrypted exact Ethernet payload");
    t_pass("802.11 AES-128-CCMP encrypted STA->AP data frame");

    /* Addr1 is the AP on the uplink, the group on the downlink. */
    memset(eth_tx, 0xff, 6);
    wlen = mc_wifi_wrap_data(sta, eth_tx, 42, frame_a, sizeof(frame_a));
    CHECK_EQ(frame_a[27], 0x20, "uplink uses PTK");
    CHECK_MEM(frame_a + 4, ap_mac, 6, "broadcast to DS expects unicast ACK");
    CHECK_EQ(mc_wifi_unwrap_data(ap, frame_a, wlen, eth_buf, 42), 42, "AP decrypts broadcast uplink");
    CHECK_MEM(eth_buf, eth_tx, 42, "broadcast payload");
    memcpy(eth_tx + 6, ap_mac, 6);
    for (u32 i = 1; i <= 2; ++i) {
        if (i == 2) eth_tx[0] = 1; /* multicast */
        wlen = mc_wifi_wrap_data(ap, eth_tx, 42, frame_b, sizeof(frame_b));
        CHECK_EQ(wlen, 76, "group frame size");
        CHECK_EQ(frame_b[27], 0x60, "downlink uses GTK 1");
        CHECK_EQ(frame_b[24], i, "group PN progression");
        CHECK_EQ(ap[WIFI_OFF_TX_PN], 0, "group PN separate from pairwise");
        CHECK_MEM(frame_b + 4, eth_tx, 6, "group receiver");
        eth_buf[0] = 0x42;
        CHECK(mc_wifi_unwrap_data(sta, frame_b, wlen, eth_buf, 1) < 0, "no space for Ethernet");
        CHECK_EQ(eth_buf[0], 0x42, "short output untouched");
        CHECK_EQ(mc_wifi_unwrap_data(sta, frame_b, wlen, eth_buf, 42), 42, "STA decrypts GTK");
        CHECK_MEM(eth_buf, eth_tx, 42, "group payload");
        CHECK(mc_wifi_unwrap_data(sta, frame_b, wlen, eth_buf, 42) < 0, "group replay rejected");
    }
    t_pass("802.11 CCMP ToDS, broadcast and multicast round-trip");
}

static void test_net_ip_tcp(void) {
    static u8 cli[NET_STATE_SIZE] ALIGN4;
    static u8 srv[NET_STATE_SIZE] ALIGN4;
    static u8 eth_a[512] ALIGN4;
    static u8 eth_b[512] ALIGN4;
    static u8 junk_tx[512] ALIGN4;
    static u8 app_buf[256] ALIGN4;

    const u8 cli_mac[6] = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
    const u8 srv_mac[6] = { 0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE };

    mc_net_init(cli, cli_mac, 0);
    mc_net_init(srv, srv_mac, 1);
    CHECK_EQ(rd_le32(srv + NET_OFF_IP), 0x0104A8C0u, "AP IP = 192.168.4.1");
    CHECK_EQ(cli[NET_OFF_DHCP_STATE], DHCP_ST_DISCOVER, "STA starts DHCP DISCOVER");

    /* 1. Full DHCPv4 4-packet exchange: STA DISCOVER -> AP OFFER -> STA REQUEST -> AP ACK! */
    u32 tx_len = 0, app_len = 0, app_sock = 0;
    u32 dlen = mc_net_build_dhcp(cli, DHCP_MSG_DISCOVER, eth_a);
    CHECK_EQ(dlen, 42 + 300, "DHCP DISCOVER built");

    /* AP receives DISCOVER -> builds OFFER */
    i32 ev = mc_net_rx_eth(srv, eth_a, dlen, 100, eth_b, &tx_len, app_buf, &app_len, &app_sock);
    CHECK_EQ((u32)ev, 3, "AP DHCP handled DISCOVER");
    CHECK_EQ(tx_len, 42 + 276, "AP built DHCP OFFER");

    /* STA receives OFFER -> builds REQUEST */
    ev = mc_net_rx_eth(cli, eth_b, tx_len, 110, eth_a, &tx_len, app_buf, &app_len, &app_sock);
    CHECK_EQ(cli[NET_OFF_DHCP_STATE], DHCP_ST_REQUEST, "STA -> DHCP REQUEST");
    CHECK_EQ(tx_len, 42 + 300, "STA built DHCP REQUEST");

    /* AP receives REQUEST -> builds ACK */
    ev = mc_net_rx_eth(srv, eth_a, tx_len, 120, eth_b, &tx_len, app_buf, &app_len, &app_sock);
    CHECK_EQ((u32)ev, 3, "AP DHCP handled REQUEST");

    /* STA receives ACK -> BOUND to 192.168.4.2! */
    ev = mc_net_rx_eth(cli, eth_b, tx_len, 130, eth_a, &tx_len, app_buf, &app_len, &app_sock);
    CHECK_EQ(cli[NET_OFF_DHCP_STATE], DHCP_ST_BOUND, "STA DHCP BOUND");
    CHECK_EQ(rd_le32(cli + NET_OFF_IP), 0x0204A8C0u, "STA IP = 192.168.4.2");
    CHECK_EQ(rd_le32(cli + NET_OFF_GW), 0x0104A8C0u, "STA GW = 192.168.4.1");
    CHECK_EQ(rd_le32(cli + NET_OFF_DNS), 0x0104A8C0u, "STA DNS = 192.168.4.1");
    t_pass("DHCPv4 Client <-> AP Server (DISCOVER/OFFER/REQUEST/ACK)");

    /* 2. ARP Request -> Reply + ICMP Echo Request -> Reply */
    {
        /* Build ARP Request from cli asking for 192.168.4.1 via mc_net_build_arp_req */
        u32 alen = mc_net_build_arp_req(cli, 0x0104A8C0u, eth_a);
        CHECK_EQ(alen, 42, "ARP Request len");
        mc_net_rx_eth(srv, eth_a, alen, 200, eth_b, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ(tx_len, 42, "ARP Reply len");
        CHECK_EQ(eth_b[21], 2, "ARP op == REPLY");
        CHECK_MEM(eth_b + 22, srv_mac, 6, "ARP reply sender MAC");
        mc_net_rx_eth(cli, eth_b, 42, 205, eth_a, &tx_len, app_buf, &app_len, &app_sock);
        CHECK(mc_net_arp_lookup(cli, 0x0104A8C0u) != NULL, "CLI cached AP MAC");

        /* Ping (ICMP Echo Request) cli -> srv -> cli */
        memset(eth_a, 0, 50);
        memcpy(eth_a, srv_mac, 6); memcpy(eth_a + 6, cli_mac, 6);
        eth_a[12] = 0x08; eth_a[13] = 0x00;
        eth_a[14] = 0x45; eth_a[17] = 36; eth_a[22] = 64; eth_a[23] = IP_PROTO_ICMP;
        wr_le32(eth_a + 26, 0x0204A8C0u); wr_le32(eth_a + 30, 0x0104A8C0u);
        eth_a[34] = ICMP_ECHO_REQUEST; eth_a[42] = 'P'; eth_a[43] = 'I'; eth_a[44] = 'N'; eth_a[45] = 'G';
        mc_net_rx_eth(srv, eth_a, 50, 210, eth_b, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ(tx_len, 50, "ICMP Echo Reply len");
        CHECK_EQ(eth_b[34], ICMP_ECHO_REPLY, "ICMP type == ECHO_REPLY");
        CHECK_EQ(mc_ip_checksum(eth_b + 14, 20), 0, "ICMP reply IPv4 checksum valid");
        CHECK_EQ(mc_ip_checksum(eth_b + 34, 16), 0, "ICMP reply ICMP checksum valid");
        t_pass("ARP Request/Reply + ICMP Echo Reply (valid checksums)");
    }

    /* 3. DNS A-record query + reply & SNTP time sync */
    {
        u32 qlen = mc_net_build_dns(cli, (const u8 *)"mqtt.ommesh.ru", 14, eth_a);
        CHECK(qlen > 60, "DNS query built");
        CHECK_EQ(cli[NET_OFF_DNS_STATUS], 1, "DNS status pending");
        /* Craft synthetic DNS reply for same XID with A record 1.2.3.4 (0x04030201) */
        u8 dns_pay[64];
        memset(dns_pay, 0, sizeof(dns_pay));
        dns_pay[0] = eth_a[42]; dns_pay[1] = eth_a[43]; /* XID */
        dns_pay[2] = 0x81; dns_pay[3] = 0x80;           /* QR=1 */
        dns_pay[5] = 1; dns_pay[7] = 1;                 /* QD=1, AN=1 */
        /* Copy encoded QNAME + QTYPE + QCLASS from query */
        u32 qsec_len = qlen - 42 - 12;
        memcpy(dns_pay + 12, eth_a + 54, qsec_len);
        u32 aoff = 12 + qsec_len;
        dns_pay[aoff+0] = 0xC0; dns_pay[aoff+1] = 0x0C; /* ptr to QNAME */
        dns_pay[aoff+3] = 1; dns_pay[aoff+5] = 1;       /* TYPE=A, CLASS=IN */
        dns_pay[aoff+11] = 4;                           /* RDLEN=4 */
        dns_pay[aoff+12] = 1; dns_pay[aoff+13] = 2; dns_pay[aoff+14] = 3; dns_pay[aoff+15] = 4;
        u8 q_eth[42];
        memcpy(q_eth, eth_a, sizeof(q_eth));
        u32 rlen = t_udp_reply(srv, q_eth, cli_mac, dns_pay, aoff + 16, eth_b);
        /* Forged answers: other port, other server, other name, a query instead of a reply */
        for (u32 k = 0; k < 4u; k++) {
            u8 bad_q[42], bad_pay[64];
            memcpy(bad_q, q_eth, sizeof(bad_q));
            memcpy(bad_pay, dns_pay, sizeof(bad_pay));
            if (k == 0u) bad_q[35] ^= 1u;
            if (k == 1u) bad_q[33] ^= 1u;
            if (k == 2u) bad_pay[13] ^= 1u;
            if (k == 3u) bad_pay[2] = 0x01u;
            u32 bl = t_udp_reply(srv, bad_q, cli_mac, bad_pay, aoff + 16, eth_a);
            mc_net_rx_eth(cli, eth_a, bl, 215, junk_tx, &tx_len, app_buf, &app_len, &app_sock);
            CHECK_EQ(cli[NET_OFF_DNS_STATUS], 1, "forged DNS reply ignored");
        }
        ev = mc_net_rx_eth(cli, eth_b, rlen, 220, eth_a, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ(cli[NET_OFF_DNS_STATUS], 2, "DNS resolved");
        CHECK_EQ(rd_le32(cli + NET_OFF_DNS_RESULT), 0x04030201u, "DNS A record == 1.2.3.4");

        /* The slot is closed now: a second "answer" with the right id must not replace it */
        dns_pay[aoff+15] = 99;
        rlen = t_udp_reply(srv, q_eth, cli_mac, dns_pay, aoff + 16, eth_b);
        mc_net_rx_eth(cli, eth_b, rlen, 221, eth_a, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ(rd_le32(cli + NET_OFF_DNS_RESULT), 0x04030201u, "late DNS answer cannot overwrite");

        /* SNTP query + reply (Unix epoch 1750000000 = 0x684EFC80 -> NTP = +0x83AA7E80) */
        u32 slen = mc_net_build_sntp(cli, 0x0104A8C0u, eth_a);
        CHECK_EQ(slen, 42 + 48, "SNTP request built");
        u8 ntp[48];
        memset(ntp, 0, 48);
        ntp[0] = 0x24; ntp[1] = 2u;
        wr_be32(ntp + 40, 1750000000u + SNTP_EPOCH_OFFSET);
        memcpy(q_eth, eth_a, sizeof(q_eth));
        /* Unsolicited packet from port 123 without our cookie must not set the clock */
        u32 nrlen = t_udp_reply(srv, q_eth, cli_mac, ntp, 48, eth_b);
        mc_net_rx_eth(cli, eth_b, nrlen, 225, junk_tx, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ(cli[NET_OFF_SNTP_STATUS], 0, "SNTP without cookie ignored");
        memcpy(ntp + 24, eth_a + 42 + 40, 8); /* originate = our transmit timestamp */
        nrlen = t_udp_reply(srv, q_eth, cli_mac, ntp, 48, eth_b);
        mc_net_rx_eth(cli, eth_b, nrlen, 230, eth_a, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ(cli[NET_OFF_SNTP_STATUS], 1, "SNTP synced");
        CHECK_EQ(rd_le32(cli + NET_OFF_SNTP_EPOCH), 1750000000u, "SNTP Unix epoch exact");

        /* Issue #22: Uncompressed DNS Answer RR (no 0xC0 pointer) + DNS gw fallback */
        cli[NET_OFF_DNS_STATUS] = 0;
        wr_le32(cli + NET_OFF_DNS_RESULT, 0u);
        u32 saved_dns = rd_le32(cli + NET_OFF_DNS);
        wr_le32(cli + NET_OFF_DNS, 0u); /* missing DHCP opt 6 -> fallback to gw */
        u32 qlen2 = mc_net_build_dns(cli, (const u8 *)"nw.ommesh.ru", 12, eth_a);
        CHECK_EQ(rd_le32(eth_a + 30), rd_le32(cli + NET_OFF_GW), "#22: DNS falls back to gw when opt6=0");
        wr_le32(cli + NET_OFF_DNS, saved_dns);
        u8 dns_uncomp[96];
        memset(dns_uncomp, 0, sizeof(dns_uncomp));
        dns_uncomp[0] = eth_a[42]; dns_uncomp[1] = eth_a[43];
        dns_uncomp[2] = 0x81; dns_uncomp[3] = 0x80;
        dns_uncomp[5] = 1; dns_uncomp[7] = 1;
        u32 qsec2 = qlen2 - 42 - 12;
        memcpy(dns_uncomp + 12, eth_a + 54, qsec2);
        u32 ao2 = 12 + qsec2;
        /* Full uncompressed QNAME in Answer (no 0xC0 pointer) */
        u32 qname_len = qsec2 - 4;
        memcpy(dns_uncomp + ao2, eth_a + 54, qname_len);
        ao2 += qname_len;
        dns_uncomp[ao2 + 1] = 1; dns_uncomp[ao2 + 3] = 1; /* TYPE=A, CLASS=IN */
        dns_uncomp[ao2 + 9] = 4;                          /* RDLEN=4 */
        dns_uncomp[ao2 + 10] = 5; dns_uncomp[ao2 + 11] = 6;
        dns_uncomp[ao2 + 12] = 7; dns_uncomp[ao2 + 13] = 8;
        memcpy(q_eth, eth_a, sizeof(q_eth));
        u32 rlen2 = t_udp_reply(srv, q_eth, cli_mac, dns_uncomp, ao2 + 14, eth_b);
        mc_net_rx_eth(cli, eth_b, rlen2, 240, eth_a, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ(cli[NET_OFF_DNS_STATUS], 2, "#22: uncompressed DNS resolved");
        CHECK_EQ(rd_le32(cli + NET_OFF_DNS_RESULT), 0x08070605u, "#22: uncompressed DNS A == 5.6.7.8");

        /* Issue #22: Zero/invalid SNTP transmit timestamp rejected */
        mc_net_build_sntp(cli, 0x0104A8C0u, eth_a);
        memcpy(ntp + 24, eth_a + 42 + 40, 8);
        wr_be32(ntp + 40, 0u);
        nrlen = t_udp_reply(srv, eth_a, cli_mac, ntp, 48, eth_b);
        mc_net_rx_eth(cli, eth_b, nrlen, 245, eth_a, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ(rd_le32(cli + NET_OFF_SNTP_EPOCH), 1750000000u, "#22: invalid zero SNTP ignored");

        /* DNS error RCODE (NXDOMAIN=3) fast-fails to dns_status=3 */
        cli[NET_OFF_DNS_STATUS] = 0;
        u32 qlen3 = mc_net_build_dns(cli, (const u8 *)"bad.ommesh.ru", 13, eth_a);
        (void)qlen3;
        u8 dns_err[12];
        memset(dns_err, 0, sizeof(dns_err));
        dns_err[0] = eth_a[42]; dns_err[1] = eth_a[43];
        dns_err[2] = 0x81; dns_err[3] = 0x83; /* QR=1, RCODE=3 (NXDOMAIN) */
        u32 rlen3 = t_udp_reply(srv, eth_a, cli_mac, dns_err, 12, eth_b);
        ev = mc_net_rx_eth(cli, eth_b, rlen3, 250, eth_a, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ((u32)ev, 3u, "DNS NXDOMAIN handled");
        CHECK_EQ(cli[NET_OFF_DNS_STATUS], 3u, "DNS RCODE!=0 sets dns_status=3");

        t_pass("DNS A-record resolver + NXDOMAIN fast-fail + SNTP Unix clock sync + #22 regressions");
    }

    /* 4. Full TCP 3-Way Handshake + Bidirectional Data + FIN Close! */
    {
        i32 ls = mc_tcp_listen(srv, TCP_PORT_COMPANION, TCP_ROLE_COMPANION);
        CHECK_EQ((u32)ls, 0, "TCP server listen sock 0");

        i32 cs = mc_tcp_connect(cli, 0x0104A8C0u, TCP_PORT_COMPANION, TCP_ROLE_COMPANION, eth_a, &tx_len);
        CHECK_EQ((u32)cs, 0, "TCP client connect sock 0");
        CHECK_EQ(tx_len, 58, "TCP SYN len");
        CHECK_EQ(mc_ip_l4_checksum(0x0204A8C0u, 0x0104A8C0u, IP_PROTO_TCP, eth_a + 34, 24), 0, "TCP SYN csum");

        /* Server RX SYN -> sends SYN|ACK */
        mc_net_rx_eth(srv, eth_a, tx_len, 300, eth_b, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ(tx_len, 58, "TCP SYN|ACK len");
        CHECK_EQ(eth_b[47], (TCP_FLG_SYN | TCP_FLG_ACK), "TCP SYN|ACK flags");

        /* Client RX SYN|ACK -> ESTABLISHED + sends ACK */
        ev = mc_net_rx_eth(cli, eth_b, tx_len, 310, eth_a, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ((u32)ev, 3, "TCP client ESTABLISHED");
        /* Server RX ACK -> ESTABLISHED */
        ev = mc_net_rx_eth(srv, eth_a, tx_len, 320, eth_b, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ((u32)ev, 3, "TCP server ESTABLISHED");

        /* Client sends data -> Server receives + ACKs */
        const u8 msg1[] = "GET /time/0123456789abcdef HTTP/1.0\r\n\r\n";
        u32 d1 = mc_tcp_send(cli, (u32)cs, msg1, 39, eth_a);
        CHECK_EQ(d1, 54 + 39, "TCP data segment len");
        CHECK_EQ(mc_ip_l4_checksum(0x0204A8C0u, 0x0104A8C0u, IP_PROTO_TCP, eth_a + 34, 20 + 39), 0, "TCP data csum");
        ev = mc_net_rx_eth(srv, eth_a, d1, 330, eth_b, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ((u32)ev, 1, "TCP server RX app data");
        CHECK_EQ(app_len, 39, "TCP server app data len");
        CHECK_MEM(app_buf, msg1, 39, "TCP server app data exact");
        mc_net_rx_eth(cli, eth_b, tx_len, 335, eth_a, &tx_len, app_buf, &app_len, &app_sock);

        /* Server replies -> Client receives */
        const u8 msg2[] = "HTTP/1.0 200 OK\r\n\r\nOK";
        u32 d2 = mc_tcp_send(srv, (u32)ls, msg2, 21, eth_b);
        ev = mc_net_rx_eth(cli, eth_b, d2, 340, eth_a, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ((u32)ev, 1, "TCP client RX reply");
        CHECK_EQ(app_len, 21, "TCP client reply len");
        CHECK_MEM(app_buf, msg2, 21, "TCP client reply exact");

        /* Client closes -> Server FIN|ACK -> Client CLOSED */
        u32 flen = mc_tcp_close(cli, (u32)cs, eth_a);
        ev = mc_net_rx_eth(srv, eth_a, flen, 350, eth_b, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ((u32)ev, 2, "TCP server closed");
        ev = mc_net_rx_eth(cli, eth_b, tx_len, 360, eth_a, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ((u32)ev, 2, "TCP client closed");

        /* 5. TCP Edge Cases: mc_tcp_resend_syn, overlapping retransmit trim, OOO FIN dup-ACK, PSH+ACK+FIN -> CLOSE_WAIT */
        i32 ls2 = mc_tcp_listen(srv, 5001, TCP_ROLE_COMPANION);
        CHECK(ls2 >= 0, "TCP edge server listen :5001");
        i32 cs2 = mc_tcp_connect(cli, 0x0104A8C0u, 5001, TCP_ROLE_COMPANION, eth_a, &tx_len);
        CHECK(cs2 >= 0 && tx_len == 58u, "TCP edge SYN len == 58 (MSS=1200)");
        CHECK(eth_a[54] == 0x02u && eth_a[55] == 0x04u && eth_a[56] == 0x04u && eth_a[57] == 0xB0u,
              "TCP SYN MSS option == 1200");
        u32 orig_syn_seq = ((u32)eth_a[38] << 24) | ((u32)eth_a[39] << 16) | ((u32)eth_a[40] << 8) | eth_a[41];
        u32 rsyn = mc_tcp_resend_syn(cli, (u32)cs2, eth_b);
        CHECK_EQ(rsyn, 58u, "mc_tcp_resend_syn len == 58");
        u32 res_syn_seq = ((u32)eth_b[38] << 24) | ((u32)eth_b[39] << 16) | ((u32)eth_b[40] << 8) | eth_b[41];
        CHECK_EQ(res_syn_seq, orig_syn_seq, "mc_tcp_resend_syn preserves ISN");

        /* Complete 3-way handshake using resent SYN */
        mc_net_rx_eth(srv, eth_b, rsyn, 400, eth_a, &tx_len, app_buf, &app_len, &app_sock);
        mc_net_rx_eth(cli, eth_a, tx_len, 405, eth_b, &tx_len, app_buf, &app_len, &app_sock);
        mc_net_rx_eth(srv, eth_b, tx_len, 410, eth_a, &tx_len, app_buf, &app_len, &app_sock);

        /* Send 4 bytes ("ABCD"), then craft coalesced overlapping retransmit ("ABCD1234" at old seq) */
        u32 seg_base_seq = rd_le32(cli + NET_OFF_SOCKS + (u32)cs2 * TCPSOCK_SIZE + 12u); /* snd_nxt */
        u32 d_ab = mc_tcp_send(cli, (u32)cs2, (const u8 *)"ABCD", 4, eth_a);
        ev = mc_net_rx_eth(srv, eth_a, d_ab, 420, eth_b, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ((u32)ev, 1u, "TCP edge RX first 4B");
        CHECK_EQ(app_len, 4u, "TCP edge first 4B len");
        /* Rewind client snd_nxt to seg_base_seq to simulate coalesced retransmit "ABCD1234" */
        wr_le32(cli + NET_OFF_SOCKS + (u32)cs2 * TCPSOCK_SIZE + 12u, seg_base_seq);
        u32 d_ov = mc_tcp_send(cli, (u32)cs2, (const u8 *)"ABCD1234", 8, eth_a);
        ev = mc_net_rx_eth(srv, eth_a, d_ov, 425, eth_b, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ((u32)ev, 1u, "TCP overlapping retransmit accepted");
        CHECK_EQ(app_len, 4u, "TCP overlapping retransmit trimmed to 4 new bytes");
        CHECK_MEM(app_buf, "1234", 4, "TCP overlapping retransmit suffix exact");

        /* OOO FIN (seq = rcv_nxt + 10) must NOT close server, must send dup-ACK */
        u32 cur_snd = rd_le32(cli + NET_OFF_SOCKS + (u32)cs2 * TCPSOCK_SIZE + 12u);
        wr_le32(cli + NET_OFF_SOCKS + (u32)cs2 * TCPSOCK_SIZE + 12u, cur_snd + 10u);
        u32 ooo_fin = mc_tcp_close(cli, (u32)cs2, eth_a);
        ev = mc_net_rx_eth(srv, eth_a, ooo_fin, 430, eth_b, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ((u32)ev, 0u, "TCP OOO FIN does not close");
        CHECK_EQ(tx_len, 54u, "TCP OOO FIN sends dup-ACK");
        CHECK_EQ(eth_b[47], (u32)TCP_FLG_ACK, "TCP OOO FIN reply is pure ACK");
        CHECK_EQ(srv[NET_OFF_SOCKS + (u32)ls2 * TCPSOCK_SIZE + TCP_OFF_STATE], (u32)TCP_ST_ESTABLISHED,
                 "TCP server stays ESTABLISHED after OOO FIN");

        /* PSH+ACK+FIN with 3 bytes ("END") -> server delivers data & enters CLOSE_WAIT, can still send reply */
        cli[NET_OFF_SOCKS + (u32)cs2 * TCPSOCK_SIZE + TCP_OFF_STATE] = TCP_ST_ESTABLISHED;
        wr_le32(cli + NET_OFF_SOCKS + (u32)cs2 * TCPSOCK_SIZE + 12u, cur_snd);
        u32 d_fin = mc_tcp_send(cli, (u32)cs2, (const u8 *)"END", 3, eth_a);
        eth_a[47] = (u8)(TCP_FLG_PSH | TCP_FLG_ACK | TCP_FLG_FIN);
        eth_a[50] = 0; eth_a[51] = 0;
        u32 fcs = mc_ip_l4_checksum(0x0204A8C0u, 0x0104A8C0u, IP_PROTO_TCP, eth_a + 34, 23);
        eth_a[50] = (u8)(fcs >> 8); eth_a[51] = (u8)(fcs & 0xFFu);
        ev = mc_net_rx_eth(srv, eth_a, d_fin, 440, eth_b, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ((u32)ev, 1u, "TCP PSH+ACK+FIN delivers app data");
        CHECK_EQ(app_len, 3u, "TCP PSH+ACK+FIN data len == 3");
        CHECK_MEM(app_buf, "END", 3, "TCP PSH+ACK+FIN data exact");
        CHECK_EQ(srv[NET_OFF_SOCKS + (u32)ls2 * TCPSOCK_SIZE + TCP_OFF_STATE], (u32)TCP_ST_CLOSE_WAIT,
                 "TCP server enters CLOSE_WAIT");
        u32 cw_rsp = mc_tcp_send(srv, (u32)ls2, (const u8 *)"OK", 2, eth_b);
        CHECK_EQ(cw_rsp, 56u, "TCP server can send final reply in CLOSE_WAIT");
        u32 cw_cls = mc_tcp_close(srv, (u32)ls2, eth_b);
        CHECK_EQ(cw_cls, 54u, "TCP CLOSE_WAIT mc_tcp_close emits FIN|ACK");
        CHECK_EQ(srv[NET_OFF_SOCKS + (u32)ls2 * TCPSOCK_SIZE + TCP_OFF_STATE], (u32)TCP_ST_CLOSED,
                 "TCP CLOSE_WAIT mc_tcp_close transitions to CLOSED");
        t_pass("TCP 3-Way Handshake + MSS=1200 + Overlap Trim + OOO FIN + CLOSE_WAIT");
    }
}

static void test_wifi_apps(void) {
    static u8 app[WAPP_STATE_SIZE] ALIGN4;
    static u8 rsp[512] ALIGN4;
    static u8 chunk[256] ALIGN4;
    u32 rsp_len = 0, chunk_len = 0;

    mc_wapp_init(app);

    /* 1. Wi-Fi OTA HTTP Server (GET /, 3-strike bad code lock, POST /update?code=, idle timeout) */
    {
        mc_wapp_ota_start(app, 654321u, 1000u);
        const char *get_req = "GET / HTTP/1.0\r\nHost: 192.168.4.1\r\n\r\n";
        i32 rc = mc_wapp_ota_handle_http(app, (const u8 *)get_req, (u32)strlen(get_req),
                                         2000u, rsp, &rsp_len, chunk, &chunk_len);
        CHECK_EQ((u32)rc, 1, "OTA GET / returns HTML");
        CHECK(t_strfind((const char *)rsp, rsp_len, "ommesh-fw OTA") >= 0, "OTA HTML body");

        /* 3 wrong codes -> lock! */
        const char *bad_req = "POST /update?code=111111 HTTP/1.0\r\nContent-Length: 4\r\n\r\nABCD";
        rc = mc_wapp_ota_handle_http(app, (const u8 *)bad_req, (u32)strlen(bad_req),
                                     3000u, rsp, &rsp_len, chunk, &chunk_len);
        CHECK_EQ((u32)rc, 2, "OTA bad code #1 -> 403");
        CHECK(t_strfind((const char *)rsp, rsp_len, "403 Forbidden") >= 0, "OTA 403 header");
        mc_wapp_ota_check_code(app, (const u8 *)bad_req, (u32)strlen(bad_req)); /* #2 */
        mc_wapp_ota_check_code(app, (const u8 *)bad_req, (u32)strlen(bad_req)); /* #3 -> locked! */
        CHECK_EQ(rd_le32(app + WAPP_OFF_OTA_CODE), 0u, "OTA locked after 3 bad codes");

        /* Restart with new code, stream 2 chunks (Content-Length: 10) */
        mc_wapp_ota_start(app, 123456u, 5000u);
        const char *post1 = "POST /update?code=123456 HTTP/1.0\r\nContent-Length: 10\r\n\r\nMCFW12";
        rc = mc_wapp_ota_handle_http(app, (const u8 *)post1, (u32)strlen(post1),
                                     6000u, rsp, &rsp_len, chunk, &chunk_len);
        CHECK_EQ((u32)rc, 3, "OTA POST chunk 1 streaming");
        CHECK_EQ(chunk_len, 6, "OTA chunk 1 len == 6");
        CHECK_MEM(chunk, "MCFW12", 6, "OTA chunk 1 data");

        const u8 post2[4] = { '3', '4', '5', '6' };
        rc = mc_wapp_ota_handle_http(app, post2, 4, 7000u, rsp, &rsp_len, chunk, &chunk_len);
        CHECK_EQ((u32)rc, 4, "OTA POST chunk 2 completes upload");
        CHECK_EQ(chunk_len, 4, "OTA chunk 2 len == 4");
        CHECK(t_strfind((const char *)rsp, rsp_len, "200 OK") >= 0, "OTA 200 OK");
        CHECK_EQ(rd_le32(app + WAPP_OFF_OTA_DONE_OK), 1u, "OTA done flag set");

        /* 15-min idle timeout */
        rc = mc_wapp_ota_handle_http(app, (const u8 *)get_req, (u32)strlen(get_req),
                                     5000u + WAPP_OTA_IDLE_MS_LIMIT, rsp, &rsp_len, chunk, &chunk_len);
        CHECK(rc == -2, "OTA 15m idle timeout triggers");

        /* Split HTTP headers across 2 TCP segments + lowercase content-length + multipart/form-data extraction */
        mc_wapp_ota_start(app, 654321u, 10000u);
        const char *mp_body =
            "--BOUND42\r\n"
            "Content-Disposition: form-data; name=\"f\"; filename=\"fw.mcfw\"\r\n"
            "Content-Type: application/octet-stream\r\n\r\n"
            "BINPAYLOAD!"
            "\r\n--BOUND42--\r\n";
        const char *mp_hdr1 = "POST /update?code=654321 HTTP/1.1\r\nHost: 192.168.4.1\r\n";
        const char *mp_hdr2 =
            "content-type: multipart/form-data; boundary=BOUND42\r\n"
            "content-length: 141\r\n\r\n";
        CHECK_EQ((u32)strlen(mp_body), 141u, "multipart test body len == 141");
        chunk_len = 0; rsp_len = 0;
        rc = mc_wapp_ota_handle_http(app, (const u8 *)mp_hdr1, (u32)strlen(mp_hdr1),
                                     10100u, rsp, &rsp_len, chunk, &chunk_len);
        CHECK_EQ((u32)rc, 0u, "OTA split header part 1 waits");
        rc = mc_wapp_ota_handle_http(app, (const u8 *)mp_hdr2, (u32)strlen(mp_hdr2),
                                     10110u, rsp, &rsp_len, chunk, &chunk_len);
        CHECK_EQ((u32)rc, 3u, "OTA split header part 2 parses lowercase content-length & multipart");
        CHECK_EQ(rd_le32(app + WAPP_OFF_OTA_CONTENT_LEN), 141u, "OTA lowercase content-length == 141");
        u8 mp_out[64];
        u32 mp_got = 0;
        /* Feed multipart body in two segments splitting right across the payload & closing boundary */
        chunk_len = 0;
        rc = mc_wapp_ota_handle_http(app, (const u8 *)mp_body, 120u,
                                     10120u, rsp, &rsp_len, chunk, &chunk_len);
        CHECK_EQ((u32)rc, 3u, "OTA multipart chunk 1 streams");
        if (chunk_len > 0u) { memcpy(mp_out + mp_got, chunk, chunk_len); mp_got += chunk_len; }
        chunk_len = 0;
        rc = mc_wapp_ota_handle_http(app, (const u8 *)mp_body + 120u, 141u - 120u,
                                     10130u, rsp, &rsp_len, chunk, &chunk_len);
        CHECK_EQ((u32)rc, 4u, "OTA multipart chunk 2 completes");
        if (chunk_len > 0u) { memcpy(mp_out + mp_got, chunk, chunk_len); mp_got += chunk_len; }
        CHECK_EQ(mp_got, 11u, "OTA multipart extracted exact 11B file payload");
        CHECK_MEM(mp_out, "BINPAYLOAD!", 11, "OTA multipart file bytes exact");
        t_pass("Wi-Fi OTA HTTP Server (HTML, 3-strike lock, split hdrs, multipart, timeout)");
    }

    /* 2. HTTP TimeFetch Client */
    {
        const u8 nonce[8] = { 0x01,0x23,0x45,0x67,0x89,0xab,0xcd,0xef };
        u32 rlen = mc_wapp_timefetch_build_req(nonce, (const u8 *)"time.ommesh.ru", 14, rsp);
        CHECK(t_strfind((const char *)rsp, rlen, "GET /time/0123456789abcdef HTTP/1.0\r\nHost: time.ommesh.ru\r\n\r\n") == 0,
              "TimeFetch HTTP request exact");
        u8 http_tok[128];
        const char *hdr = "HTTP/1.0 200 OK\r\n\r\n";
        memcpy(http_tok, hdr, 19);
        for (u32 i = 0; i < 85; i++) http_tok[19 + i] = (u8)(0x30 + i);
        u8 tok[85];
        i32 tlen = mc_wapp_timefetch_parse_rsp(http_tok, 19 + 85, tok);
        CHECK_EQ((u32)tlen, 85, "TimeFetch parsed 85B token");
        CHECK_MEM(tok, http_tok + 19, 85, "TimeFetch token exact");
        t_pass("HTTP TimeFetch Client (GET /time/<nonce> -> 85B token)");
    }

    /* 3. HTTP FwStream Delta Client */
    {
        mc_wapp_init(app);
        u32 rlen = mc_wapp_fwstream_build_req((const u8 *)"/fw/v1.mcfw", 11,
                                              (const u8 *)"fw.ommesh.ru", 12, rsp);
        CHECK(t_strfind((const char *)rsp, rlen, "GET /fw/v1.mcfw HTTP/1.0\r\nHost: fw.ommesh.ru\r\n\r\n") == 0,
              "FwStream HTTP request exact");
        const char *seg1 = "HTTP/1.0 200 OK\r\nContent-Length: 12\r\n\r\nDELTA1";
        i32 n1 = mc_wapp_fwstream_feed(app, (const u8 *)seg1, (u32)strlen(seg1), chunk);
        CHECK_EQ((u32)n1, 6, "FwStream chunk 1");
        CHECK_EQ(rd_le32(app + WAPP_OFF_FS_CONTENT_LEN), 12u, "FwStream Content-Length == 12");
        i32 n2 = mc_wapp_fwstream_feed(app, (const u8 *)"DELTA2", 6, chunk + 6);
        CHECK_EQ((u32)n2, 6, "FwStream chunk 2");
        CHECK_MEM(chunk, "DELTA1DELTA2", 12, "FwStream reassembled payload");
        CHECK_EQ(rd_le32(app + WAPP_OFF_FS_RX_BYTES), 12u, "FwStream total rx == 12");
        t_pass("HTTP FwStream Client (Content-Length + streaming chunks)");
    }

    /* 4. MQTT Observer Helpers (Backoff + PINGREQ + CONNACK + Ed25519 JWT CONNECT) */
    {
        CHECK_EQ(mc_wapp_mqtt_backoff_ms(1), 10000u, "MQTT backoff 1 = 10s");
        CHECK_EQ(mc_wapp_mqtt_backoff_ms(2), 20000u, "MQTT backoff 2 = 20s");
        CHECK_EQ(mc_wapp_mqtt_backoff_ms(3), 40000u, "MQTT backoff 3 = 40s");
        CHECK_EQ(mc_wapp_mqtt_backoff_ms(6), 300000u, "MQTT backoff 6 capped 300s");
        u8 ping[2];
        CHECK_EQ(mc_wapp_mqtt_build_pingreq(ping), 2u, "MQTT PINGREQ len");
        CHECK(ping[0] == 0xC0 && ping[1] == 0x00, "MQTT PINGREQ bytes");
        const u8 ack_ok[4] = { 0x20, 0x02, 0x00, 0x00 };
        const u8 ack_bad[4] = { 0x20, 0x02, 0x00, 0x05 };
        CHECK_EQ(mc_wapp_mqtt_check_connack(ack_ok, 4), 1u, "MQTT CONNACK accepted");
        CHECK_EQ(mc_wapp_mqtt_check_connack(ack_bad, 4), 0u, "MQTT CONNACK rejected");

        /* D1: Fragmented TCP CONNACK buffering across all split patterns */
        {
            extern i32 mc_wapp_mqtt_feed_connack(u8 buf4[4], u8 *io_len, const u8 *rx, u32 rx_len);
            u8 cb[4], cl = 0u;
            /* 1 + 0 + 3 */
            CHECK_EQ(mc_wapp_mqtt_feed_connack(cb, &cl, ack_ok, 1u), 0, "MQTT feed 1/4 pending");
            CHECK_EQ(mc_wapp_mqtt_feed_connack(cb, &cl, ack_ok, 0u), 0, "MQTT feed 0B pending");
            CHECK_EQ(mc_wapp_mqtt_feed_connack(cb, &cl, ack_ok + 1u, 3u), 1, "MQTT feed +3/4 ok");
            /* 2 + 2 */
            cl = 0u;
            CHECK_EQ(mc_wapp_mqtt_feed_connack(cb, &cl, ack_ok, 2u), 0, "MQTT feed 2/4 pending");
            CHECK_EQ(mc_wapp_mqtt_feed_connack(cb, &cl, ack_ok + 2u, 2u), 1, "MQTT feed +2/4 ok");
            /* 1 + 1 + 1 + 1 */
            cl = 0u;
            CHECK_EQ(mc_wapp_mqtt_feed_connack(cb, &cl, &ack_ok[0], 1u), 0, "MQTT feed 1a");
            CHECK_EQ(mc_wapp_mqtt_feed_connack(cb, &cl, &ack_ok[1], 1u), 0, "MQTT feed 1b");
            CHECK_EQ(mc_wapp_mqtt_feed_connack(cb, &cl, &ack_ok[2], 1u), 0, "MQTT feed 1c");
            CHECK_EQ(mc_wapp_mqtt_feed_connack(cb, &cl, &ack_ok[3], 1u), 1, "MQTT feed 1d ok");
            /* Split refusal (2 + 2) -> -1 on completion */
            cl = 0u;
            CHECK_EQ(mc_wapp_mqtt_feed_connack(cb, &cl, ack_bad, 2u), 0, "MQTT feed bad 2/4");
            CHECK_EQ(mc_wapp_mqtt_feed_connack(cb, &cl, ack_bad + 2u, 2u), -1, "MQTT feed bad +2/4 reject");
            /* Invalid first byte rejects immediately without waiting for 4 bytes */
            cl = 0u;
            const u8 junk[1] = { 0x30u };
            CHECK_EQ(mc_wapp_mqtt_feed_connack(cb, &cl, junk, 1u), -1, "MQTT feed invalid hdr rejects");
        }

        u8 seed[32], pub[32], prv[64];
        memset(seed, 0x42, 32);
        mc_ed25519_from_seed(seed, prv, pub);
        u32 clen = mc_wapp_mqtt_build_connect_jwt(prv, pub,
                                                  (const u8 *)"mc-xiao-c6", 10,
                                                  (const u8 *)"mqtt.ommesh.ru", 14,
                                                  1750000000u, rsp, sizeof(rsp));
        CHECK(clen > 200, "MQTT Ed25519 JWT CONNECT encoded");
        CHECK_EQ(rsp[0], 0x10, "MQTT CONNECT packet type 0x10");
        t_pass("MQTT Observer (Backoff 10->300s, PINGREQ, CONNACK, Ed25519 JWT CONNECT)");
    }

    /* 5. TCP Companion Framing + 6. ESP-NOW Bridge Glue */
    {
        const u8 cmd[5] = { 0x01, 0x03, 'A', 'B', 'C' };
        u8 wire[32], out[32];
        u32 wl = mc_wapp_comp_wrap_tx(cmd, 5, wire);
        CHECK_EQ(wl, 8, "TCP Companion TX wrap len");
        CHECK(wire[0] == '>' && wire[1] == 5 && wire[2] == 0, "TCP Companion '>' header");
        wire[0] = '<';
        i32 ul = mc_wapp_comp_unwrap_rx(wire, wl, out, sizeof(out));
        CHECK_EQ((u32)ul, 5, "TCP Companion RX unwrap len");
        CHECK_MEM(out, cmd, 5, "TCP Companion payload exact");

        const u8 mac[6] = { 0x02, 0xC6, 0x00, 0x00, 0x00, 0x01 };
        const u8 br_pkt[12] = "BRIDGE-DATA!";
        u32 el = mc_wapp_espnow_tx_bridge(mac, br_pkt, 12, rsp);
        CHECK_EQ(el, 39 + 12, "ESP-NOW bridge TX frame len");
        u8 src[6];
        i32 rl = mc_wapp_espnow_rx_bridge(rsp, el, src, out, sizeof(out));
        CHECK_EQ((u32)rl, 12, "ESP-NOW bridge RX len");
        CHECK_MEM(src, mac, 6, "ESP-NOW bridge src MAC");
        CHECK_MEM(out, br_pkt, 12, "ESP-NOW bridge payload");
        t_pass("TCP Companion Framing + ESP-NOW Bridge Glue");
    }

    /* 6. Wi-Fi Runtime TimeFetch Transport (full TCP + 2-segment HTTP/1.0 loopback!) */
    {
        CHECK_EQ(mc_wifi_rt_timefetch_online(), 0u, "TimeFetch offline before STA+DHCP+DNS");
        u8 dummy_n[8] = {1,2,3,4,5,6,7,8}, out_n[8], out_t[85];
        CHECK_EQ(mc_wifi_rt_timefetch_start(dummy_n, "nw.ommesh.ru"), 0u, "TimeFetch start rejected offline");
        CHECK_EQ((u32)mc_wifi_rt_timefetch_take(out_n, out_t), 0u, "TimeFetch take idle == 0");

        /* Bring up STA (open, no WPA2) + mock AP HTTP server on 192.168.4.1:80 */
        static u8 ap_mac_st[WIFI_STATE_SIZE] ALIGN4;
        static u8 ap_net[NET_STATE_SIZE] ALIGN4;
        static u8 eth_tmp[1536] ALIGN4;
        static u8 eth_rep[1536] ALIGN4;
        static u8 app_in[512] ALIGN4;
        const u8 ap_mac[6]  = { 0x02,0xAA,0xBB,0xCC,0xDD,0x01 };
        const u8 sta_mac[6] = { 0x02,0x50,0x4B,0x49,0x4F,0x01 };

        g_hal_tx_len = 0; g_hal_rx_len = 0;
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"TEST", 4, (const u8 *)"", 0), 0u, "RT start STA");
        g_hal_tx_len = 0;

        /* Mark STA connected + DHCP bound + GW ARP + DNS resolved to 192.168.4.1 */
        g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
        g_wifi_mac[WIFI_OFF_FLAGS] = 0; /* open data frames */
        memcpy(g_wifi_mac + WIFI_OFF_BSSID, ap_mac, 6);
        g_wifi_net[NET_OFF_DHCP_STATE] = DHCP_ST_BOUND;
        wr_le32(g_wifi_net + NET_OFF_IP, 0x0204A8C0u);
        wr_le32(g_wifi_net + NET_OFF_MASK, 0x00FFFFFFu);
        wr_le32(g_wifi_net + NET_OFF_GW, 0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_DNS_RESULT, 0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_ARP_TBL + ARP_ENT_IP, 0x0104A8C0u);
        memcpy(g_wifi_net + NET_OFF_ARP_TBL + ARP_ENT_MAC, ap_mac, 6);
        g_wifi_net[NET_OFF_ARP_TBL + ARP_ENT_VALID] = 1;

        mc_wifi_init(ap_mac_st, ap_mac, WIFI_MODE_AP, (const u8 *)"TEST", 4, (const u8 *)"", 0);
        ap_mac_st[WIFI_OFF_FLAGS] = 0;
        memcpy(ap_mac_st + WIFI_OFF_PEER_MAC, sta_mac, 6);
        mc_net_init(ap_net, ap_mac, 1);
        wr_le32(ap_net + NET_OFF_ARP_TBL + ARP_ENT_IP, 0x0204A8C0u);
        memcpy(ap_net + NET_OFF_ARP_TBL + ARP_ENT_MAC, sta_mac, 6);
        ap_net[NET_OFF_ARP_TBL + ARP_ENT_VALID] = 1;
        i32 srv_sk = mc_tcp_listen(ap_net, TCP_PORT_HTTP, TCP_ROLE_HTTP_OTA);
        CHECK(srv_sk >= 0, "Mock HTTP time server listen :80");

        CHECK_EQ(mc_wifi_rt_timefetch_online(), 1u, "TimeFetch online when STA+DHCP+DNS");
        CHECK_EQ(mc_wifi_rt_timefetch_start(dummy_n, "nw.ommesh.ru"), 1u, "TimeFetch start queued");

        /* Poll 1: STA sends TCP SYN -> unwrap -> server replies SYN|ACK -> wrap to STA RX */
        mc_wifi_rt_poll(1000u);
        CHECK(g_hal_tx_len > 0, "TimeFetch sent TCP SYN 802.11");
        i32 el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_buf, g_hal_tx_len, eth_tmp, sizeof(eth_tmp));
        CHECK(el >= 54, "Server unwrapped TCP SYN eth");
        u32 tx_l = 0, app_l = 0, app_sk = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 1005u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK_EQ(tx_l, 58u, "Server built SYN|ACK");
        g_hal_tx_len = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));

        /* Poll 2: STA RX SYN|ACK -> sends ACK; deliver ACK to server */
        mc_wifi_rt_poll(1010u);
        CHECK(g_hal_tx_len > 0, "STA sent TCP ACK");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_buf, g_hal_tx_len, eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 1015u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        g_hal_tx_len = 0;

        /* Poll 3: STA sees ESTABLISHED -> sends GET /time/0102030405060708 HTTP/1.0 */
        mc_wifi_rt_poll(1020u);
        CHECK(g_hal_tx_len > 0, "STA sent HTTP GET /time/<nonce>");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_buf, g_hal_tx_len, eth_tmp, sizeof(eth_tmp));
        i32 sev = mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 1025u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK_EQ((u32)sev, 1u, "Server RX HTTP GET");
        CHECK(t_strfind((const char *)app_in, app_l, "GET /time/0102030405060708 HTTP/1.0") == 0, "GET path exact");

        /* Server replies in TWO separate TCP segments (headers first, then 85B body!) */
        const char *hdr = "HTTP/1.0 200 OK\r\nContent-Length: 85\r\n\r\n";
        u8 tok_exp[85];
        for (u32 i = 0; i < 85; i++) tok_exp[i] = (u8)(0xA0 + i);
        u32 seg1 = mc_tcp_send(ap_net, (u32)srv_sk, (const u8 *)hdr, (u32)strlen(hdr), eth_rep);
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, seg1, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(1030u);
        CHECK_EQ((u32)mc_wifi_rt_timefetch_take(out_n, out_t), 0u, "Partial headers alone not ready yet");

        u32 seg2 = mc_tcp_send(ap_net, (u32)srv_sk, tok_exp, 85, eth_rep);
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, seg2, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(1040u);

        CHECK_EQ((u32)mc_wifi_rt_timefetch_take(out_n, out_t), 1u, "TimeFetch take == 1 after 2nd segment");
        CHECK_MEM(out_n, dummy_n, 8, "TimeFetch returned nonce exact");
        CHECK_MEM(out_t, tok_exp, 85, "TimeFetch returned 85B token exact");
        CHECK_EQ(g_wifi_app[WAPP_OFF_TF_STATE], 0u, "TimeFetch returned to IDLE");
        t_pass("Wi-Fi Runtime TimeFetch Full TCP + 2-Segment HTTP/1.0 Loopback");

        /* 7. Wi-Fi Runtime TCP :5000 Companion / OTA Stream Loopback + FIN auto-relisten */
        mc_ota_init(g_test_ota_sess, &g_test_ota_vt, (void *)0);
        u32 syn_len = 0;
        i32 cli_sk = mc_tcp_connect(ap_net, 0x0204A8C0u, TCP_PORT_COMPANION, TCP_ROLE_COMPANION, eth_rep, &syn_len);
        CHECK(cli_sk >= 0 && syn_len == 58u, "TCP :5000 client SYN built");
        g_hal_tx_qn = 0; g_hal_tx_len = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, syn_len, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(2000u);
        CHECK_EQ(g_hal_tx_qn, 1u, "STA replied SYN|ACK on :5000");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        tx_l = 0; app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2005u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK_EQ(tx_l, 54u, "Client ACK built");
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(2010u);

        /* A full companion client should learn that this is a maintenance endpoint. */
        const u8 start[] = { '<', 12, 0, CMD_APP_START, 0, 0, 0, 0, 0, 0, 0, 'T', 'e', 's', 't' };
        u32 start_seg = mc_tcp_send(ap_net, (u32)cli_sk, start, sizeof(start), eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, start_seg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(2012u);
        CHECK_EQ(g_hal_tx_qn, 1u, "TCP APP_START single response");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2013u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        const u8 unsupported[] = { '>', 2, 0, RESP_CODE_ERR, ERR_CODE_UNSUPPORTED_CMD };
        CHECK_EQ(app_l, sizeof(unsupported), "TCP APP_START gets a framed answer");
        CHECK_MEM(app_in, unsupported, sizeof(unsupported), "TCP APP_START explicitly unsupported");

        /* Send TWO pipelined frames in ONE TCP segment: CMD_DEVICE_QUERY + REQ_TYPE_OTA_INFO */
        g_node_state.role = MC_ADV_TYPE_CHAT;
        g_node_state.board_id = BOARD_HELTEC_V4;
        g_fem_kind = 1u; /* KCT8103L */
        const u8 pipe[9] = { '<', 2, 0, 22, 3, '<', 1, 0, 0xF5 };
        mc_wifi_rt_comp_bind(test_comp_dispatch);
        /* Companion TCP :5000 is opt-in (wifi.tcp = 0 by default): APP_START stays rejected. */
        CHECK_EQ(g_cli_prefs.wifi_tcp, 0u, "TCP companion opt-in default off");
        {
            u32 sseg = mc_tcp_send(ap_net, (u32)cli_sk, start, sizeof(start), eth_rep);
            g_hal_tx_qn = 0u;
            g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, sseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            mc_wifi_rt_poll(2013u);
            CHECK_EQ(g_hal_tx_qn, 1u, "opt-in off replies unsupported");
            el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
            app_l = 0u;
            mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2013u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
            CHECK_EQ(app_l, sizeof(unsupported), "opt-in off APP_START err len");
            CHECK_MEM(app_in, unsupported, sizeof(unsupported), "opt-in off APP_START unsupported");
            g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            mc_wifi_rt_poll(2013u);
            const u8 push_ignored[] = { '>', 1u, 0u, 0x83u };
            g_hal_tx_qn = 0u;
            mc_wifi_rt_comp_push(push_ignored, sizeof(push_ignored));
            mc_wifi_rt_poll(2013u);
            CHECK_EQ(g_hal_tx_qn, 0u, "opt-in off drops companion push");
        }
        g_cli_prefs.wifi_tcp = 1u;
        g_comp_ble_pin = 1u;
        g_comp_active_link = 2u;  /* preserve the other transport's context */
        g_comp_app_ver = 2u;
        /* A complete request is held until the preceding reply is ACKed. */
        for (u32 pass = 0u; pass < 2u; ++pass) {
            if (pass) {
                i32 next = mc_tcp_connect(ap_net, 0x0204A8C0u, TCP_PORT_COMPANION,
                                          TCP_ROLE_COMPANION, eth_rep, &syn_len);
                CHECK(next >= 0, "fresh TCP client");
                g_hal_tx_qn = 0;
                g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, syn_len, g_hal_rx_buf, sizeof(g_hal_rx_buf));
                mc_wifi_rt_poll(2016u);
                u32 last = g_hal_tx_qn ? g_hal_tx_qn - 1u : 0u;
                el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[last], g_hal_tx_ql[last], eth_tmp, sizeof(eth_tmp));
                mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2016u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
                CHECK_EQ(tx_l, 54u, "replacement SYN+ACK");
                g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
                mc_wifi_rt_poll(2017u);
                cli_sk = next;
            }
            u8 hello[5u + sizeof(start)];
            memcpy(hello, pipe, 5u);
            memcpy(hello + 5u, start, sizeof(start));
            u32 seg = mc_tcp_send(ap_net, (u32)cli_sk, hello, sizeof(hello), eth_rep);
            for (u32 part = 0u; part < 3u; ++part) {
                g_hal_tx_qn = 0u;
                g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, seg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
                mc_wifi_rt_poll(2013u + 4u * pass + part);
                CHECK_EQ(g_hal_tx_qn, 1u, "one framed reply per ACK");
                el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
                mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2015u, eth_rep, &seg, app_in, &app_l, &app_sk);
                CHECK(app_l >= 4u && app_in[0] == '>' && app_in[1] + 3u == app_l,
                      "TCP companion framing");
                CHECK_EQ(app_in[3], part == 0 ? RESP_CODE_DEVICE_INFO :
                         part == 1 ? RESP_CODE_SELF_INFO : 0x83u, "query, start, push");
                CHECK_EQ(g_comp_active_link, 2u, "TCP restores BLE owner");
                CHECK_EQ(g_comp_app_ver, 2u, "TCP restores BLE protocol version");
                if (!part) CHECK_EQ(rd_le32(app_in + 7u), 0u, "mask configured PIN");
                if (part == 1u) {
                    const u8 push[] = { '>', 1u, 0u, 0x83u };
                    mc_wifi_rt_comp_push(push, sizeof(push));
                }
            }
        }
        t_pass("TCP :5000 handshake, ACK pacing, push and replacement client");
        /* Exercise Ommesh's tracked channel send in the simulated radio only.
         * The same token cannot enqueue twice after a client-side timeout. */
        const u8 tracked[] = { '<', 14u, 0u, MCEP_OPCODE, MCEP_SUB_TX_QUEUE_SEND,
            1u, 0u, 0u, 0u, CMD_SEND_CHANNEL_TXT_MSG, 0u, 0u, 1u, 0u, 0u, 0u, 'T' };
        const u8 status[] = { '<', 8u, 0u, MCEP_OPCODE, MCEP_SUB_TX_QUEUE,
            1u, 0u, 1u, 0u, 0u, 0u };
        for (u32 j = 0u; j < 4u; j++) {
            u32 seg = mc_tcp_send(ap_net, (u32)cli_sk, j & 1u ? tracked : status,
                                  j & 1u ? sizeof(tracked) : sizeof(status), eth_rep);
            g_hal_tx_qn = 0u;
            g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, seg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            mc_wifi_rt_poll(2019u);
            CHECK_EQ(g_hal_tx_qn, 1u, "queue command has one reply");
            el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
            app_l = 0u;
            mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2019u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
            if (!(j & 1u)) {
                CHECK_EQ(app_l, 12u, "MCEP queue status reached through TCP");
                CHECK_MEM(app_in + 3u, status + 3u, 8u, "MCEP queue token echoed");
                CHECK_EQ(app_in[11], j ? MC_COMP_TX_WAITING : MC_COMP_TX_UNKNOWN, "tracked state");
            } else if (j == 1u) {
                CHECK(app_l == 4u && app_in[3] == RESP_CODE_OK, "tracked channel message queued");
            } else {
                CHECK(app_l == 5u && app_in[3] == RESP_CODE_ERR, "duplicate token refused");
            }
        }
        t_pass("TCP :5000 tracked MCEP queue send, status and deduplication");
        /* Revoking wifi.tcp immediately ends the active Companion TCP session. */
        g_cli_prefs.wifi_tcp = 0u;
        mc_wifi_rt_comp_set_en(0u);
        {
            u32 sseg = mc_tcp_send(ap_net, (u32)cli_sk, start, sizeof(start), eth_rep);
            g_hal_tx_qn = 0u;
            g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, sseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            mc_wifi_rt_poll(2019u);
            CHECK_EQ(g_hal_tx_qn, 1u, "revoked wifi.tcp replies unsupported");
            el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
            app_l = 0u;
            mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2019u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
            CHECK_EQ(app_l, sizeof(unsupported), "revoked wifi.tcp APP_START err");
            CHECK_MEM(app_in, unsupported, sizeof(unsupported), "revoked wifi.tcp APP_START unsupported");
            g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            mc_wifi_rt_poll(2019u);
        }
        /* Consuming a full 512B silent OTA_DATA burst (while OTA closed) must advertise window=512 (never stale 0). */
        {
            u8 silent[512];
            memset(silent, 0, sizeof(silent));
            silent[0] = '<'; silent[1] = 253u; silent[2] = 0u; silent[3] = REQ_TYPE_OTA_DATA;
            silent[256] = '<'; silent[257] = 253u; silent[258] = 0u; silent[259] = REQ_TYPE_OTA_DATA;
            u32 jseg = mc_tcp_send(ap_net, (u32)cli_sk, silent, sizeof(silent), eth_rep);
            g_hal_tx_qn = 0u;
            g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, jseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            mc_wifi_rt_poll(2019u);
            CHECK_EQ(g_hal_tx_qn, 1u, "consumed silent burst sends refreshed ACK");
            el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
            CHECK(el >= 54, "ACK frame valid");
            u16 adv_wnd = (u16)(((u16)eth_tmp[48] << 8) | eth_tmp[49]);
            CHECK_EQ(adv_wnd, 512u, "ACK advertises full reopened window");
            mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2019u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        }
        g_cli_prefs.wifi_tcp = 1u;
        g_comp_ble_pin = 0u;
        g_comp_active_link = 1u;
        g_comp_app_ver = 0u;
        u32 pseg = mc_tcp_send(ap_net, (u32)cli_sk, pipe, sizeof(pipe), eth_rep);
        g_hal_tx_qn = 0; g_hal_tx_len = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, pseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(2020u);
        /* Expect 2 TX frames: RESP_DEVICE_INFO (> 52 00 0D ...) + OTA_INFO (> .. .. F5 01 ...), piggybacking TCP ACK */
        CHECK_EQ(g_hal_tx_qn, 1u, "hold OTA_INFO until DEVICE_INFO ACK");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2025u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK_EQ(app_l, 85u, "TCP DEVICE_INFO frame len == 85");
        CHECK_EQ(app_in[0], (u32)'>', "TCP DEVICE_INFO magic");
        CHECK_EQ(app_in[3], 13u, "TCP RESP_CODE_DEVICE_INFO");
        CHECK_EQ(app_in[4], 14u, "TCP companion protocol");
        CHECK_EQ(app_in[5] * 2u, COMP_MAX_CONTACTS, "TCP companion contact capacity");
        CHECK_EQ(app_in[6], COMP_MAX_CHANNELS, "TCP companion channel capacity");
        CHECK_EQ(rd_le32(app_in + 7u), 0u, "TCP leaves the pairing field empty");
        CHECK_MEM(app_in + 11u, "2026-12-04\0", 12u, "TCP companion build field");
        static const u8 model_v43[40] = "Heltec V4.3 OLED";
        CHECK_MEM(app_in + 23u, model_v43, 40u, "TCP companion V4.3 model with padding");
        u8 version[20] = {0};
        u32 version_len = sizeof(OMMESH_FW_VER_RS) - 1u;
        memcpy(version, OMMESH_FW_VER_RS, version_len < sizeof(version) ? version_len : sizeof(version));
        CHECK_MEM(app_in + 63u, version, 20u, "TCP version field with padding");
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(2025u);
        CHECK_EQ(g_hal_tx_qn, 2u, "ACK releases OTA_INFO");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[1], g_hal_tx_ql[1], eth_tmp, sizeof(eth_tmp));
        app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2026u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK_EQ(app_l, 34u, "TCP OTA_INFO real frame len == 34");
        CHECK_EQ(app_in[0], (u32)'>', "TCP OTA_INFO magic");
        CHECK_EQ(app_in[3], 0xF5u, "TCP OTA_INFO cmd echo");
        CHECK_EQ(app_in[4], 1u, "TCP OTA_INFO has_slot");

        /* Anyone on the LAN reaches this socket: update opcodes stay closed until "fw tcp". */
        {
            u8 beg[3 + 1 + 39];
            memset(beg, 0, sizeof(beg));
            beg[0] = '<'; beg[1] = 40; beg[3] = REQ_TYPE_OTA_BEGIN;
            wr_le32(beg + 4, 1024u);
            wr_le16(beg + 4 + 36, 128u);
            for (u32 pass = 0; pass < 2u; pass++) {
                if (pass == 1u) {
                    u8 cli_out[96];
                    u32 cn = mc_wifi_rt_cli((const u8 *)"fw tcp", 6u, 2026u, cli_out, sizeof(cli_out));
                    CHECK(t_strfind((const char *)cli_out, cn, "OK - TCP OTA open 15m") == 0, "fw tcp opens window");
                }
                u32 at = 2026u;
                pseg = mc_tcp_send(ap_net, (u32)cli_sk, beg, sizeof(beg), eth_rep);
                g_hal_tx_qn = 0; g_hal_tx_len = 0;
                g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, pseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
                mc_wifi_rt_poll(at);
                u32 last = g_hal_tx_qn ? g_hal_tx_qn - 1u : 0u;
                el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[last], g_hal_tx_ql[last], eth_tmp, sizeof(eth_tmp));
                app_l = 0;
                mc_net_rx_eth(ap_net, eth_tmp, (u32)el, at, eth_rep, &tx_l, app_in, &app_l, &app_sk);
                CHECK_EQ(app_l, 7u, "TCP OTA_BEGIN reply length");
                CHECK_EQ(app_in[3], REQ_TYPE_OTA_BEGIN, "TCP OTA_BEGIN cmd echo");
                CHECK_EQ(app_in[4], pass == 1u ? OTA_ERR_OK : OTA_ERR_NO_SESSION, "TCP OTA only inside fw tcp window");
                CHECK_EQ(mc_ota_get_state(g_test_ota_sess), pass == 1u ? 1u : 0u, "TCP OTA session state");
                u8 ab[8];
                mc_ota_handle_req(g_test_ota_sess, REQ_TYPE_OTA_ABORT, 0, 0, ab, sizeof(ab));
            }
            t_pass("Wi-Fi Runtime TCP :5000 OTA closed outside the fw tcp window");
        }

        /* M29: an SNTP answer between two halves of a frame must not touch the TCP stream */
        {
            u8 sv_net[2], sv_ep[4], sv_q[14], ntp[48];
            memcpy(sv_net, g_wifi_net + 42u, 2); memcpy(sv_ep, g_wifi_net + 48u, 4);
            memcpy(sv_q, g_wifi_net + 636u, 14);
            pseg = mc_tcp_send(ap_net, (u32)cli_sk, pipe, 3u, eth_rep);
            g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, pseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            mc_wifi_rt_poll(2026u);
            u32 nl = mc_net_build_sntp(g_wifi_net, 0x0104A8C0u, eth_tmp);   /* our question */
            CHECK(nl > 0u, "M29: SNTP request built");
            u32 sport = ((u32)eth_tmp[34] << 8) | eth_tmp[35];
            memset(ntp, 0, sizeof(ntp));
            ntp[0] = 0x24u; ntp[1] = 1u;                /* server, stratum 1 */
            memcpy(ntp + 24u, eth_tmp + 42u + 40u, 8u); /* originate = our cookie */
            wr_be32(ntp + 40u, 1765000000u + 2208988800u);
            nl = mc_net_build_udp(ap_net, sta_mac, 0x0204A8C0u, UDP_PORT_SNTP, sport, ntp, sizeof(ntp), eth_rep);
            g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, nl, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            mc_wifi_rt_poll(2026u);
            CHECK_EQ(rd_le32(g_wifi_net + 48u), 1765000000u, "M29: SNTP answer accepted");
            memcpy(g_wifi_net + 42u, sv_net, 2); memcpy(g_wifi_net + 48u, sv_ep, 4);
            memcpy(g_wifi_net + 636u, sv_q, 14);
            pseg = mc_tcp_send(ap_net, (u32)cli_sk, pipe + 3u, 2u, eth_rep);
            g_hal_tx_qn = 0; g_hal_tx_len = 0;
            g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, pseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            mc_wifi_rt_poll(2026u);
            u32 last = g_hal_tx_qn ? g_hal_tx_qn - 1u : 0u;
            el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[last], g_hal_tx_ql[last], eth_tmp, sizeof(eth_tmp));
            app_l = 0;
            mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2026u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
            CHECK_EQ(app_l, 85u, "M29: frame completed after the SNTP answer");
            t_pass("Wi-Fi Runtime TCP :5000 stream survives DNS/SNTP answers");
        }

        /* ESP repeaters have their own legacy DEVICE_INFO layout on the serial port. */
        g_node_state.role = MC_ADV_TYPE_REPEATER;
        g_fem_kind = 0u; /* GC1109 */
        pseg = mc_tcp_send(ap_net, (u32)cli_sk, pipe, 5u, eth_rep);
        g_hal_tx_qn = 0; g_hal_tx_len = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, pseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(2027u);
        CHECK_EQ(g_hal_tx_qn, 1u, "STA replied to repeater DEVICE_INFO");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2028u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK_EQ(app_l, 85u, "TCP repeater DEVICE_INFO length");
        CHECK_EQ(app_in[5], 100u, "TCP repeater contact field");
        CHECK_EQ(app_in[6], 8u, "TCP repeater channel field");
        CHECK_MEM(app_in + 11u, "2026-12-06\0", 12u, "TCP repeater build field");
        static const u8 model_v4[40] = "Heltec V4 OLED";
        CHECK_MEM(app_in + 23u, model_v4, 40u, "TCP repeater GC1109 model with padding");
        CHECK_MEM(app_in + 63u, version, 20u, "TCP repeater version");
        g_node_state.role = 0u;
        g_node_state.board_id = 0u;

        /* Verify non-V4 and fallback selection in mc_board_desc_model() (used by wrt_board_model). */
        {
            static const McBoardDesc non_v4 = {
                .board_id = BOARD_HELTEC_V3, .mcep_board_id = MCEP_BOARD_HELTEC_V3,
                .name_ptr = "Heltec V3", .mfr_ptr = "ommesh-fw ESP32-S3",
            };
            static const McBoardDesc no_str = {
                .board_id = BOARD_T3S3, .mcep_board_id = MCEP_BOARD_T3S3,
            };
            g_fem_kind = 1u; /* KCT8103L flag must not affect non-V4 targets */
            const char *m = mc_board_desc_model(&non_v4, false, "ommesh-fw");
            CHECK_MEM(m, "Heltec V3", sizeof("Heltec V3"), "non-V4 repeater/MQTT model uses name_ptr");
            m = mc_board_desc_model(&non_v4, true, "ommesh-fw");
            CHECK_MEM(m, "ommesh-fw ESP32-S3", sizeof("ommesh-fw ESP32-S3"), "non-V4 companion model uses mfr_ptr");
            m = mc_board_desc_model(&no_str, false, "ommesh-fw");
            CHECK_MEM(m, "ommesh-fw", sizeof("ommesh-fw"), "non-V4 NULL name_ptr falls back");
            m = mc_board_desc_model(&no_str, true, "ommesh-fw");
            CHECK_MEM(m, "ommesh-fw", sizeof("ommesh-fw"), "non-V4 NULL mfr_ptr falls back");
            m = mc_board_desc_model(NULL, false, "ommesh-fw");
            CHECK_MEM(m, "ommesh-fw", sizeof("ommesh-fw"), "NULL board desc falls back");
            g_fem_kind = 0u;
        }

        /* Close TCP connection -> STA must auto-reopen :5000 listener in TCP_ST_LISTEN */
        u32 fseg = mc_tcp_close(ap_net, (u32)cli_sk, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, fseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(2030u);
        u8 lsk = g_wifi_app[WAPP_OFF_COMP_LISTEN_SOCK];
        CHECK(lsk < TCPSOCK_MAX, "TCP :5000 listener socket valid after FIN");
        CHECK_EQ(g_wifi_net[NET_OFF_SOCKS + (u32)lsk * TCPSOCK_SIZE + TCP_OFF_STATE],
                 (u32)TCP_ST_LISTEN, "TCP :5000 auto-reopened in LISTEN");
        t_pass("Wi-Fi Runtime TCP :5000 Pipelined DEVICE_INFO + OTA_INFO + Auto-Relisten");

        /* 8. MQTT Uplink Formatters (topic, packet JSON, status JSON) */
        static u8 mq_node[NODE_STRUCT_SIZE] ALIGN4;
        static u8 mq_buf[1152] ALIGN4;
        memset(mq_node, 0, sizeof(mq_node));
        u8 mq_seed[32];
        memset(mq_seed, 0x5A, 32);
        mc_ed25519_from_seed(mq_seed, mq_node + NODE_OFF_PRV_KEY, mq_node + NODE_OFF_PUB_KEY);
        memcpy(mq_node + NODE_OFF_NAME, "PKIO", 5);
        wr_le32(mq_node + NODE_OFF_RTC_SEC, 1750000000u);   /* 2025-06-15 15:06:40 UTC */
        wr_le32(mq_node + NODE_OFF_UPTIME_MS, 123456u);
        wr_le32(mq_node + NODE_OFF_ERR_COUNT, 2u);
        wr_le16(mq_node + NODE_OFF_BATT_MV, 4120u);
        wr_le32(mq_node + NODE_OFF_RADIO + RCFG_OFF_FREQ_HZ, 868731000u);
        wr_le32(mq_node + NODE_OFF_RADIO + RCFG_OFF_BW_HZ, 62500u);
        mq_node[NODE_OFF_RADIO + RCFG_OFF_SF] = 7;
        mq_node[NODE_OFF_RADIO + RCFG_OFF_CR] = 7;

        u32 tl = mc_mqtt_format_topic((const u8 *)"oms", mq_node + NODE_OFF_PUB_KEY, (const u8 *)"packets", mq_buf, 128);
        CHECK_EQ(tl, 85u, "MQTT topic len == 85 (meshcore/OMS/<64HEX>/packets)");
        CHECK_MEM(mq_buf, "meshcore/OMS/", 13, "MQTT topic uppercase IATA prefix");
        CHECK_MEM(mq_buf + tl - 8, "/packets", 8, "MQTT topic /packets suffix");
        tl = mc_mqtt_format_topic((const u8 *)"o m/s!?", mq_node + NODE_OFF_PUB_KEY, (const u8 *)"status", mq_buf, 128);
        CHECK_MEM(mq_buf, "meshcore/O_M_S__/", 17, "MQTT topic sanitized IATA");
        tl = mc_mqtt_format_topic((const u8 *)0, mq_node + NODE_OFF_PUB_KEY, (const u8 *)"status", mq_buf, 128);
        CHECK_MEM(mq_buf, "meshcore/OMS/", 13, "MQTT topic NULL fallback OMS");

        const u8 raw_rx[5] = { 0x11, 0x22, 0x33, 0x44, 0x55 }; /* type=4 (ADVERT), route=1 (FLOOD) */
        u32 rx_meta = (95u << 8) | (u32)(u8)(-6); /* snr=-1.5 dB, rssi=-95 dBm, rx */
        u32 jl = mc_mqtt_format_packet_json(mq_node, raw_rx, 5, rx_meta, mq_buf, sizeof(mq_buf));
        CHECK(jl > 200 && jl < 500, "MQTT packet JSON len plausible");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"origin\":\"PKIO\"") >= 0, "pkt JSON origin");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"timestamp\":\"2025-06-15T15:06:40.000000\"") >= 0, "pkt JSON ISO ts");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"type\":\"PACKET\",\"direction\":\"rx\"") >= 0, "pkt JSON dir rx");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"time\":\"15:06:40\",\"date\":\"15/06/2025\"") >= 0, "pkt JSON time+date");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"len\":\"5\",\"packet_type\":\"4\",\"route\":\"F\"") >= 0, "pkt JSON hdr fields");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"raw\":\"1122334455\"") >= 0, "pkt JSON raw hex");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"SNR\":\"-1.5\",\"RSSI\":\"-95\"}") >= 0, "pkt JSON SNR & RSSI");

        /* Check direct route + tx + fractional SNR (-0.3 dB) + JSON escaping */
        const u8 raw_tx[2] = { 0x0A, 0xFE }; /* type=2, route=2 (DIRECT) */
        u32 tx_meta = (1u << 16) | (0u << 8) | (u32)(u8)(-1);
        jl = mc_mqtt_format_packet_json(mq_node, raw_tx, 2, tx_meta, mq_buf, sizeof(mq_buf));
        CHECK(t_strfind((const char *)mq_buf, jl, "\"direction\":\"tx\"") >= 0, "pkt JSON dir tx");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"packet_type\":\"2\",\"route\":\"D\"") >= 0, "pkt JSON direct");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"SNR\":\"-0.3\",\"RSSI\":\"0\"}") >= 0, "pkt JSON snr -0.3 & rssi 0");

        /* MeshCoreTel observer and RS r291 fields on the same structured packet. */
        const u8 observer_rx[] = {0x0A, 3, 0xAA, 0xBB, 0xCC, 1, 2, 3, 4};
        jl = mc_mqtt_format_packet_json(mq_node, observer_rx, sizeof(observer_rx), rx_meta, mq_buf, sizeof(mq_buf));
        CHECK(t_strfind((const char *)mq_buf, jl, "\"payload_len\":\"4\"") >= 0, "observer payload length in bytes");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"hash\":\"7B3FA4F005EC9FC3\"") >= 0, "observer packet identifier");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"path\":\"path_3x1_3b\"") >= 0, "observer direct path dimensions");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"raw\":\"0A03AABBCC01020304\"") >= 0, "observer raw bytes preserved");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"duration\"") < 0, "no synthetic airtime metadata");
        const u8 observer_flood[] = {0x09, 3, 0xAA, 0xBB, 0xCC, 1, 2, 3, 4};
        jl = mc_mqtt_format_packet_json(mq_node, observer_flood, sizeof(observer_flood), rx_meta, mq_buf, sizeof(mq_buf));
        CHECK(t_strfind((const char *)mq_buf, jl, "\"route\":\"F\"") >= 0, "observer flood route kept");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"hash\":\"7B3FA4F005EC9FC3\"") >= 0, "observer identifier independent of path");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"path\"") < 0, "observer flood has no path dimensions");
        const u8 empty_direct[] = {0x0A, 0, 1, 2, 3, 4};
        jl = mc_mqtt_format_packet_json(mq_node, empty_direct, sizeof(empty_direct), tx_meta, mq_buf, sizeof(mq_buf));
        CHECK(t_strfind((const char *)mq_buf, jl, "\"route\":\"D\"") >= 0, "empty direct route stays direct");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"path\"") < 0, "empty direct has no path dimensions");
        CHECK_EQ(mc_mqtt_format_packet_json(mq_node, observer_rx, sizeof(observer_rx), rx_meta, mq_buf, 12), 0u,
                 "observer does not publish truncated json");

        jl = mc_mqtt_format_status_json(mq_node, model_v43, -115, 1, mq_buf, sizeof(mq_buf));
        CHECK(jl > 250 && jl < 600, "MQTT status online JSON len");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"status\":\"online\",\"timestamp\":\"2025-06-15T15:06:40.000000\"") >= 0, "status online ts");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"model\":\"Heltec V4.3 OLED\",\"firmware_version\":\"ommesh-fw #" MCFW_VERSION_STR "\"") >= 0, "status model+fw");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"client_version\":\"") >= 0, "status client_version commit");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"radio\":\"868.731000,62.5,7,7\"") >= 0, "status radio string");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"stats\":{\"battery_mv\":4120,\"uptime_secs\":123,\"errors\":2,\"queue_len\":0,\"noise_floor\":-115,\"tx_air_secs\":0,\"rx_air_secs\":0,\"recv_errors\":2}}") >= 0, "status stats block");

        /* Simulate radio accounting with distinct totals, including millisecond carry. */
        mc_stats_note_tx_packet(0, 122750u);
        mc_stats_note_tx_packet(0, 500u);
        mc_stats_note_rx_radio(-95, -6, 456500u);
        jl = mc_mqtt_format_status_json(mq_node, model_v4, -115, 1, mq_buf, sizeof(mq_buf));
        CHECK(t_strfind((const char *)mq_buf, jl, "\"tx_air_secs\":123,\"rx_air_secs\":456,") >= 0,
              "status reports accumulated radio airtime in whole seconds");

        jl = mc_mqtt_format_status_json(mq_node, model_v4, -115, 0, mq_buf, sizeof(mq_buf));
        CHECK(t_strfind((const char *)mq_buf, jl, "\"status\":\"offline\"") >= 0, "status offline");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"model\":\"Heltec V4 OLED\"") >= 0, "status offline model");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"stats\"") < 0, "status offline omits stats");
        t_pass("MQTT Uplink Formatters (topic, packet JSON, status JSON, Hinnant UTC)");

        /* 9. End-to-End Wi-Fi Runtime MQTT Publisher Loopback (CONNECT -> CONNACK -> status -> packets -> RST reconnect) */
        static u8 mq_rx_app[1536] ALIGN4;
        mc_net_init(ap_net, ap_mac, 1);
        i32 brk_sk = mc_tcp_listen(ap_net, TCP_PORT_MQTT, TCP_ROLE_MQTT1);
        CHECK(brk_sk >= 0, "Mock MQTT broker listening on :1883");

        mq_node[NODE_OFF_BOARD_ID] = BOARD_HELTEC_V4;
        mc_wifi_rt_set_node(mq_node);
        mc_wifi_rt_set_noise_floor(-115);
        wr_le32(g_wifi_net + NET_OFF_SNTP_EPOCH, 1750000100u);

        /* Poll 1: applies SNTP once and dials TCP SYN to 192.168.4.1:1883 */
        g_hal_tx_qn = 0; g_hal_tx_len = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(3000u);
        CHECK_EQ(rd_le32(mq_node + NODE_OFF_RTC_SEC), 1750000100u, "SNTP applied to NODE_OFF_RTC_SEC");
        /* Simulate 1Hz RTC tick (+5s) and verify next poll does NOT overwrite RTC back to 1750000100! */
        wr_le32(mq_node + NODE_OFF_RTC_SEC, 1750000105u);
        CHECK_EQ(g_hal_tx_qn, 1u, "STA sent MQTT TCP SYN");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        tx_l = 0; app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 3005u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        CHECK_EQ(tx_l, 58u, "Mock broker built SYN|ACK");

        /* Feed SYN|ACK -> STA sends ACK */
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(3010u);
        CHECK_EQ(rd_le32(mq_node + NODE_OFF_RTC_SEC), 1750000105u, "SNTP did not freeze 1Hz RTC tick");
        CHECK_EQ(g_hal_tx_qn, 1u, "STA sent TCP ACK");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 3015u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);

        /* Poll 2: TCP ESTABLISHED -> STA sends MQTT CONNECT with v1_<key> + Ed25519 JWT */
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(3020u);
        CHECK_EQ(g_hal_tx_qn, 1u, "STA sent MQTT CONNECT");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 3025u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        CHECK(app_l > 400u && mq_rx_app[0] == 0x10u, "Mock broker received MQTT CONNECT (0x10)");
        /* First ten bytes of the test key derived from the 0x5A seed. */
        static const char exp_om[] = "\x00\x17" "omm0D7550754E0800A5D237";
        CHECK(t_memfind(mq_rx_app, app_l, exp_om, sizeof(exp_om) - 1u) >= 0,
              "CONNECT carries a 23-byte ommesh client ID");
        CHECK(t_strfind((const char *)mq_rx_app, app_l, "v1_") >= 0, "CONNECT v1_ user");

        /* Broker sends CONNACK (0x20 0x02 0x00 0x00) */
        const u8 connack[4] = { 0x20, 0x02, 0x00, 0x00 };
        u32 cseg = mc_tcp_send(ap_net, (u32)brk_sk, connack, 4, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, cseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        test_mqtt_flags(0x06u); /* automatic status off, packet uplink still enabled */
        CHECK_EQ((u32)mc_wifi_rt_mqtt_push(raw_rx, 5, rx_meta), 1u,
                 "LoRa packet queued before first MQTT CONNACK");
        mc_wifi_rt_poll(3030u);

        /* A connection alone must not publish status when disabled. */
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(3035u);
        CHECK_EQ(g_hal_tx_qn, 0u, "mqtt.status off suppresses initial status");
        CHECK_EQ(g_wifi_mqtt_pub_cnt, 0u, "no automatic publication after CONNACK");
        mc_wifi_rt_mqtt_request_status();
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(3040u);
        CHECK_EQ(g_hal_tx_qn, 1u, "manual status works with mqtt.status off");
        test_mqtt_flags(0x07u);
        /* Simulate 1st status frame lost in Wi-Fi air -> push LoRa pkt -> ARQ must hold pkt & retransmit status at +650ms! */
        CHECK_EQ((u32)mc_wifi_rt_mqtt_push(raw_rx, 5, rx_meta), 1u, "LoRa RX packet queued for MQTT");
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(3200u);
        CHECK_EQ(g_hal_tx_qn, 0u, "ARQ holds next packet until TCP ACK arrives");
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(3700u);
        CHECK_EQ(g_hal_tx_qn, 1u, "ARQ retransmitted unacked status with exact same TCP SEQ");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        tx_l = 0; app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 3705u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        CHECK(app_l > 300u && mq_rx_app[0] == 0x33u, "MQTT PUBLISH status QoS1+Retain (0x33)");
        CHECK(t_strfind((const char *)mq_rx_app, app_l, "/status") >= 0, "Status topic /status");
        CHECK(t_strfind((const char *)mq_rx_app, app_l, "\"status\":\"online\"") >= 0, "Status online payload");
        CHECK(t_strfind((const char *)mq_rx_app, app_l, "\"model\":\"Heltec V4 OLED\"") >= 0,
              "manual Ommesh status identifies GC1109");
        CHECK(t_strfind((const char *)mq_rx_app, app_l, "\"battery_mv\":4120") >= 0, "Status battery_mv");
        CHECK(t_strfind((const char *)mq_rx_app, app_l, "\"tx_air_secs\":123,\"rx_air_secs\":456,") >= 0,
              "manual Ommesh status carries TX/RX airtime");
        CHECK_EQ(tx_l, 54u, "Mock broker built TCP ACK for status");

        /* Feed broker TCP ACK back to STA -> clears ARQ and allows queued LoRa packet to send */
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(3710u);
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(3760u);
        CHECK_EQ(g_hal_tx_qn, 1u, "STA published queued LoRa packet after status TCP ACK");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        tx_l = 0; app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 3765u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        CHECK(app_l > 280u && mq_rx_app[0] == 0x32u, "MQTT PUBLISH packet QoS1 (0x32)");
        CHECK(t_strfind((const char *)mq_rx_app, app_l, "/packets") >= 0, "Packet topic /packets");
        CHECK(t_strfind((const char *)mq_rx_app, app_l, "\"raw\":\"1122334455\"") >= 0, "Packet raw hex");
        CHECK(t_strfind((const char *)mq_rx_app, app_l, "\"SNR\":\"-1.5\",\"RSSI\":\"-95\"") >= 0, "Packet SNR/RSSI");
        CHECK_EQ(g_wifi_mqtt_pub_cnt, 2u, "g_wifi_mqtt_pub_cnt == 2 (status + packet)");

        /* Broker closes TCP connection (FIN) -> STA drops session and reconnects after 10s backoff */
        u32 bfseg = mc_tcp_close(ap_net, (u32)brk_sk, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, bfseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(3800u);
        /* Within backoff (+5s): must NOT reconnect yet */
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(8800u);
        CHECK_EQ(g_hal_tx_qn, 0u, "MQTT honors 10s reconnect backoff");
        /* Queue 33 reports during the outage. Only the newest 32 may
         * survive; the previous socket's in-flight publication must not replay. */
        for (u32 i = 0u; i < 33u; ++i) {
            const u8 pending[4] = { 0x11, 0xEE, 0xCC, (u8)(0xA0u + i) };
            CHECK_EQ((u32)mc_wifi_rt_mqtt_push(pending, sizeof(pending), rx_meta), 1u,
                     "Queued packet while MQTT is down");
        }

        /* Complete the actual TCP/MQTT handshake against a fresh mock broker. */
        mc_net_init(ap_net, ap_mac, 1);
        brk_sk = mc_tcp_listen(ap_net, TCP_PORT_MQTT, TCP_ROLE_MQTT1);
        CHECK(brk_sk >= 0, "Mock broker listens again");
        test_mqtt_flags(0x06u); /* no retained status in this replay check */
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(13810u);
        CHECK_EQ(g_hal_tx_qn, 1u, "MQTT reconnects with fresh TCP SYN after backoff");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 13811u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        CHECK_EQ(tx_l, 58u, "Reconnecting broker built SYN|ACK");

        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(13820u);
        CHECK_EQ(g_hal_tx_qn, 1u, "Reconnect sent TCP ACK");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 13821u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(13830u);
        CHECK_EQ(g_hal_tx_qn, 1u, "Reconnect sent MQTT CONNECT");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        app_l = 0u;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 13831u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        CHECK(app_l > 0u && mq_rx_app[0] == 0x10u, "Mock broker received reconnect CONNECT");
        cseg = mc_tcp_send(ap_net, (u32)brk_sk, connack, sizeof(connack), eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, cseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(13840u);
        CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(1u), 3u, "MQTT reconnected");
        /* If a queued publish is emitted in the CONNACK poll, consume it
         * there; otherwise the next poll drains it. Pure TCP ACKs are ignored. */
        u32 resumed = 0u;
        for (u32 tick = 0u; tick < 68u; ++tick) {
            u32 t = 13840u + 40u * tick;
            if (tick != 0u) {
                g_hal_tx_qn = 0;
                mc_wifi_rt_poll(t);
            }
            for (u32 q = 0u; q < g_hal_tx_qn; ++q) {
                el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[q], g_hal_tx_ql[q], eth_tmp, sizeof(eth_tmp));
                app_l = 0u;
                tx_l = 0u;
                mc_net_rx_eth(ap_net, eth_tmp, (u32)el, t + 1u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
                if (app_l == 0u) continue;
                CHECK(resumed < 32u, "MQTT does not replay the old in-flight report");
                char expected[] = "\"raw\":\"11EECCA1\"";
                const char hex[] = "0123456789ABCDEF";
                u32 marker = 0xA1u + resumed;
                expected[13] = hex[(marker >> 4) & 15u];
                expected[14] = hex[marker & 15u];
                CHECK(mq_rx_app[0] == 0x32u &&
                      t_strfind((const char *)mq_rx_app, app_l, expected) >= 0,
                      "MQTT reconnect drains the newest 32 reports once and in order");
                ++resumed;
                g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            }
        }
        CHECK_EQ(resumed, 32u, "MQTT reconnect delivered 32 queued reports");
        test_mqtt_flags(0x07u);
        t_pass("Wi-Fi Runtime End-to-End MQTT Publisher + TCP ARQ Retransmit Loopback");

        /* 10. Dual-Broker MQTT (meshcoretel.ru DNS + plain meshcore/meshcore auth + concurrent fan-out) */
        g_rptr_mqtt_brokers = 0x00u; /* cleanly close prior ommesh socket */
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(17000u);
        CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(1u), 0u, "Dual-MQTT: ommesh closed when disabled");

        mc_net_init(ap_net, ap_mac, 1);
        i32 brk_om  = mc_tcp_listen(ap_net, TCP_PORT_MQTT, TCP_ROLE_MQTT1);
        i32 brk_mct = mc_tcp_listen(ap_net, TCP_PORT_MQTT, TCP_ROLE_MQTT0);
        CHECK(brk_om >= 0 && brk_mct >= 0, "Dual-MQTT: two mock :1883 listeners ready");

        /* Enable both meshcoretel (0x01) + ommesh (0x08) */
        g_fem_kind = 1u;
        g_rptr_mqtt_brokers = 0x09u;
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(17100u);
        CHECK_EQ(g_hal_tx_qn, 2u, "Dual-MQTT: sent ommesh SYN + meshcoretel.ru DNS query");
        CHECK_EQ(mc_wifi_rt_timefetch_online(), 1u, "Dual-MQTT: nw.ommesh.ru IP preserved during meshcoretel DNS");

        /* Frame 0: ommesh SYN; Frame 1: UDP DNS query for meshcoretel.ru */
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        tx_l = 0; app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 17105u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        CHECK_EQ(tx_l, 58u, "Dual-MQTT: ommesh SYN|ACK built");
        u32 om_srv_sk = app_sk;

        static u8 mct_dns_q[128] ALIGN4;
        i32 dns_el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[1], g_hal_tx_ql[1], mct_dns_q, sizeof(mct_dns_q));
        CHECK(dns_el > 60 && mct_dns_q[23] == 17u, "Dual-MQTT: frame 1 is UDP DNS query");
        CHECK(t_strfind((const char *)mct_dns_q + 54, (u32)dns_el - 54u, "meshcoretel") >= 0,
              "Dual-MQTT: DNS QNAME contains meshcoretel");

        /* Feed ommesh SYN|ACK -> ACK -> CONNECT -> CONNACK -> status */
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(17110u);
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 17115u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(17120u); /* ommesh CONNECT */
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 17125u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        CHECK(app_l > 400u && t_memfind(mq_rx_app, app_l, exp_om, sizeof(exp_om) - 1u) >= 0,
              "Dual-MQTT: ommesh sent JWT CONNECT with new client_id");
        /* D1: Deliver ommesh 4-byte CONNACK fragmented across TWO 2-byte TCP segments */
        u32 om_ca1 = mc_tcp_send(ap_net, om_srv_sk, connack, 2, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, om_ca1, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(17128u);
        CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(1u), 2u, "Dual-MQTT: ommesh waits after 2/4 CONNACK bytes");
        if (g_hal_tx_qn > 0u) {
            el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
            mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 17129u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        }
        u32 om_ca2 = mc_tcp_send(ap_net, om_srv_sk, connack + 2, 2, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, om_ca2, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(17130u);
        CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(1u), 3u, "Dual-MQTT: ommesh state == UP (3) after split CONNACK");
        /* Drain ommesh initial status & ACK it */
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(17140u);
        CHECK_EQ(g_hal_tx_qn, 1u, "Dual-MQTT: ommesh published online status");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        tx_l = 0; app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 17145u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        CHECK(t_strfind((const char *)mq_rx_app, app_l, "\"model\":\"Heltec V4.3 OLED\"") >= 0,
              "automatic Ommesh status identifies KCT8103L");
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(17150u);

        /* Reply to meshcoretel.ru DNS query with A record 192.168.4.1 */
        u8 mct_dns_rsp[64];
        memset(mct_dns_rsp, 0, sizeof(mct_dns_rsp));
        mct_dns_rsp[0] = mct_dns_q[42]; mct_dns_rsp[1] = mct_dns_q[43];
        mct_dns_rsp[2] = 0x81; mct_dns_rsp[3] = 0x80;
        mct_dns_rsp[5] = 1; mct_dns_rsp[7] = 1;
        u32 mqsec = (u32)dns_el - 54u;
        memcpy(mct_dns_rsp + 12u, mct_dns_q + 54u, mqsec);
        u32 maoff = 12u + mqsec;
        mct_dns_rsp[maoff + 0] = 0xC0; mct_dns_rsp[maoff + 1] = 0x0C;
        mct_dns_rsp[maoff + 3] = 1;    mct_dns_rsp[maoff + 5] = 1;
        mct_dns_rsp[maoff + 11] = 4;
        mct_dns_rsp[maoff + 12] = 192; mct_dns_rsp[maoff + 13] = 168;
        mct_dns_rsp[maoff + 14] = 4;   mct_dns_rsp[maoff + 15] = 1;
        u32 mct_dns_eth = t_udp_reply(ap_net, mct_dns_q, sta_mac, mct_dns_rsp, maoff + 16u, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, mct_dns_eth, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(17160u);

        /* Next poll consumes DNS reply, restores nw.ommesh.ru IP, and dials meshcoretel TCP SYN */
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(17170u);
        CHECK_EQ(rd_le32(g_wifi_net + NET_OFF_DNS_RESULT), 0x0104A8C0u, "Dual-MQTT: DNS result restored after meshcoretel lookup");
        CHECK_EQ(g_hal_tx_qn, 1u, "Dual-MQTT: meshcoretel dialed TCP SYN");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        tx_l = 0; app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 17175u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        CHECK_EQ(tx_l, 58u, "Dual-MQTT: meshcoretel SYN|ACK built");
        u32 mct_srv_sk = app_sk;
        CHECK(mct_srv_sk != om_srv_sk, "Dual-MQTT: meshcoretel uses distinct TCP socket from ommesh");

        /* Feed meshcoretel SYN|ACK -> ACK -> plain CONNECT (mct + 20 hex + meshcore/meshcore) */
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(17180u);
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 17185u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        /* Keep the same three-byte prefix but change byte four for this broker. */
        mq_node[NODE_OFF_PUB_KEY + 3u] ^= 0xFFu;
        static const char exp_mct[] = "\x00\x17" "mct0D75508A4E0800A5D237";
        mc_wifi_rt_poll(17190u);
        CHECK_EQ(g_hal_tx_qn, 1u, "Dual-MQTT: meshcoretel sent MQTT CONNECT");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 17195u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        CHECK(app_l > 40u && app_l < 120u && mq_rx_app[0] == 0x10u, "Dual-MQTT: meshcoretel CONNECT is compact plain auth");
        CHECK(t_memfind(mq_rx_app, app_l, exp_mct, sizeof(exp_mct) - 1u) >= 0,
              "Dual-MQTT: meshcoretel client_id = mct + 20 hex from first 10 pubkey bytes");
        CHECK(t_strfind((const char *)mq_rx_app, app_l, "meshcore") >= 0, "Dual-MQTT: meshcoretel user/pass");
        CHECK(t_strfind((const char *)mq_rx_app, app_l, "v1_") < 0, "Dual-MQTT: meshcoretel does NOT use v1_ JWT");
        mq_node[NODE_OFF_PUB_KEY + 3u] ^= 0xFFu;

        /* Feed meshcoretel CONNACK -> both brokers UP! */
        u32 mct_ca = mc_tcp_send(ap_net, mct_srv_sk, connack, 4, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, mct_ca, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(17200u);
        CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(0u), 3u, "Dual-MQTT: meshcoretel state == UP (3)");
        CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(1u), 3u, "Dual-MQTT: ommesh still UP (3)");
        u32 minfo[5];
        mc_wifi_rt_get_mqtt_info(minfo);
        CHECK_EQ(minfo[0], 1u, "Dual-MQTT: info wifi==1");
        CHECK_EQ(minfo[1], 1u, "Dual-MQTT: info ntp==1");
        CHECK_EQ(minfo[2], 3u, "Dual-MQTT: info ommesh==3");
        CHECK_EQ(minfo[4], 1u, "Dual-MQTT: info dns==1 (both resolved)");

        /* Drain meshcoretel auto-status & ACK it */
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(17210u);
        CHECK_EQ(g_hal_tx_qn, 1u, "Dual-MQTT: meshcoretel published online status");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        tx_l = 0; app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 17215u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        CHECK(app_l > 300u && mq_rx_app[0] == 0x33u && t_strfind((const char *)mq_rx_app, app_l, "/status") >= 0,
              "Dual-MQTT: meshcoretel status QoS1+Retain");
        CHECK(t_strfind((const char *)mq_rx_app, app_l, "\"model\":\"Heltec V4.3 OLED\"") >= 0,
              "automatic MeshCoreTel status identifies KCT8103L");
        CHECK(t_strfind((const char *)mq_rx_app, app_l, "\"tx_air_secs\":123,\"rx_air_secs\":456,") >= 0,
              "automatic MeshCoreTel status carries TX/RX airtime");
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(17220u);

        /* FLOOD with two-byte hops, then the same group packet after forwarding.
         * Both brokers need the original path for each copy and one shared hash. */
        const u8 raw_dual[] = {0x15, 0x42, 0xAA, 0xBB, 0xCC, 0xDD,
                               1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
        const u8 raw_fwd[] = {0x15, 0x43, 0xAA, 0xBB, 0xCC, 0xDD, 0x0D, 0x75,
                              1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
        u32 pub_before = g_wifi_mqtt_pub_cnt;
        CHECK_EQ(mc_wifi_rt_mqtt_push(raw_dual, sizeof(raw_dual), rx_meta), 1u, "Dual-MQTT: LoRa RX queued once");
        CHECK_EQ(mc_wifi_rt_mqtt_push(raw_fwd, sizeof(raw_fwd), 1u << 16), 1u, "Dual-MQTT: LoRa TX queued once");
        for (u32 tx = 0u; tx < 2u; ++tx) {
            const u32 now = 17300u + tx * 50u;
            const char *expected_raw = tx ? "\"raw\":\"1543AABBCCDD0D750102030405060708090A0B0C\""
                                          : "\"raw\":\"1542AABBCCDD0102030405060708090A0B0C\"";
            g_hal_tx_qn = 0; g_hal_rx_len = 0;
            mc_wifi_rt_poll(now);
            CHECK_EQ(g_hal_tx_qn, 2u, "Dual-MQTT: fan-out sent packet to BOTH brokers");
            u32 seen_om_pkt = 0u, seen_mct_pkt = 0u;
            for (u32 qi = 0u; qi < 2u; qi++) {
                el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[qi], g_hal_tx_ql[qi], eth_tmp, sizeof(eth_tmp));
                tx_l = 0; app_l = 0;
                mc_net_rx_eth(ap_net, eth_tmp, (u32)el, now + 5u + qi, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
                const char *msg = (const char *)mq_rx_app;
                CHECK(mq_rx_app[0] == 0x32u && t_strfind(msg, app_l, "/packets") >= 0 &&
                      t_strfind(msg, app_l, expected_raw) >= 0, "Dual-MQTT: exact packet and hop bytes");
                CHECK(t_strfind(msg, app_l, tx ? "\"direction\":\"tx\"" : "\"direction\":\"rx\"") >= 0,
                      "Dual-MQTT: copy direction");
                CHECK(t_strfind(msg, app_l, "\"route\":\"F\"") >= 0 &&
                      t_strfind(msg, app_l, "\"payload_len\":\"12\"") >= 0 &&
                      t_strfind(msg, app_l, "\"hash\":\"09F81E7C33A533B8\"") >= 0,
                      "Dual-MQTT: FLOOD identifier survives forwarding");
                if (app_sk == om_srv_sk) seen_om_pkt = 1u;
                if (app_sk == mct_srv_sk) seen_mct_pkt = 1u;
                /* ACK both RX reports before TX. Leave the final MeshCoreTel ACK
                 * for the next poll, which also disconnects Ommesh. */
                if (!tx || app_sk == mct_srv_sk) {
                    g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
                    if (!tx) mc_wifi_rt_poll(now + 10u + qi);
                }
            }
            CHECK(seen_om_pkt && seen_mct_pkt, "Dual-MQTT: BOTH ommesh and meshcoretel sockets received packet");
        }
        CHECK_EQ(g_wifi_mqtt_pub_cnt, pub_before + 4u, "Dual-MQTT: two copies per broker");
        t_pass("Dual-MQTT FLOOD paths and shared packet hash on RX and TX");

        /* Preference gating: mqtt_tx=0 blocks TX (bit 16) while allowing RX; mqtt_packets=0 blocks all */
        test_mqtt_flags(0x03u); /* status=1, packets=1, tx=0 */
        CHECK_EQ(mc_wifi_rt_mqtt_push(raw_fwd, sizeof(raw_fwd), 1u << 16), 0u, "Dual-MQTT: mqtt.tx=off blocks TX push");
        CHECK_EQ(mc_wifi_rt_mqtt_push(raw_dual, sizeof(raw_dual), rx_meta), 1u, "Dual-MQTT: mqtt.tx=off allows RX push");
        test_mqtt_flags(0x01u); /* status=1, packets=0, tx=0 */
        CHECK_EQ(mc_wifi_rt_mqtt_push(raw_dual, sizeof(raw_dual), rx_meta), 0u, "Dual-MQTT: mqtt.packets=off blocks RX push");
        test_mqtt_flags(0x07u);

        /* Disabling ommesh drops ONLY ommesh while meshcoretel stays UP */
        g_rptr_mqtt_brokers = 0x01u;
        g_hal_tx_qn = 0;
        mc_wifi_rt_poll(17400u);
        CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(1u), 0u, "Dual-MQTT: disabling ommesh drops ommesh");
        CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(0u), 3u, "Dual-MQTT: meshcoretel stays UP independently");
        t_pass("Dual-Broker MQTT (meshcoretel.ru DNS + plain auth + dual fan-out + prefs gating)");

#if !defined(ARCH_ARM)
        /* Acknowledge the queued publish so meshcoretel can remain connected. */
        g_hal_tx_qn = 0;
        mc_wifi_rt_poll(17500u);
        CHECK_EQ(g_hal_tx_qn, 1u, "Queued packet sent to meshcoretel");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 17505u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(17600u);
        g_rptr_mqtt_brokers = 0x09u;
        for (u32 round = 0u; round < 2u; round++) {
            /* Simulate three unanswered TCP dials, with normal AP unicast traffic. */
            u32 start = round ? 54000u : 18000u;
            u32 idx = round ? 0u : 1u;
            for (u32 i = 0u; i < 6u; i++) {
                const u8 byte = 0u;
                u32 len = mc_net_build_udp(ap_net, sta_mac, 0x0204A8C0u, 19999u, 19998u, &byte, 1u, eth_rep);
                g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, len, g_hal_rx_buf, sizeof(g_hal_rx_buf));
                g_hal_tx_qn = 0;
                mc_wifi_rt_poll(start + i * 5000u);
                CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(idx), 1u - (i & 1u), "MQTT dial/backoff");
                CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_CONNECTED, "AP association preserved");
                if (!round) CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(0u), 3u, "meshcoretel remains up");
            }
            if (!round) {
                CHECK_EQ(rd_le32(g_wifi_net + NET_OFF_DNS_RESULT), 0u, "Stale ommesh address cleared");
                g_hal_tx_qn = 0;
                mc_wifi_rt_poll(43100u);
                CHECK_EQ(g_hal_tx_qn, 1u, "Refresh ommesh while meshcoretel is up");
                el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
                CHECK(el > 60 && eth_tmp[23] == 17u &&
                      t_strfind((const char *)eth_tmp + 54, (u32)el - 54u, "ommesh") >= 0, "Primary DNS query");
                u32 fin = mc_tcp_close(ap_net, mct_srv_sk, eth_rep);
                g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, fin, g_hal_rx_buf, sizeof(g_hal_rx_buf));
                mc_wifi_rt_poll(43200u);
                CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(0u), 0u, "Secondary FIN received");
            }
        }
        /* With neither address known, both names must get a turn. */
        u32 primary = 0u, secondary = 0u, redial = 0u;
        for (u32 t = 79100u; t < 149100u; t += 1000u) {
            g_hal_tx_qn = 0;
            const u8 byte = 0u;
            u32 len = mc_net_build_udp(ap_net, sta_mac, 0x0204A8C0u, 19999u, 19998u, &byte, 1u, eth_rep);
            g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, len, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            mc_wifi_rt_poll(t);
            if (!g_hal_tx_qn) continue;
            CHECK_EQ(g_hal_tx_qn, 1u, "One DNS slot at a time");
            el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
            if (el <= 60 || eth_tmp[23] != 17u) continue;
            if (t_strfind((const char *)eth_tmp + 54, (u32)el - 54u, "meshcoretel") >= 0) secondary++;
            if (t_strfind((const char *)eth_tmp + 54, (u32)el - 54u, "ommesh") < 0) continue;
            primary++;
            if (!secondary) continue;

            /* Answer the primary query with a new address, using the earlier A-record fixture. */
            u32 qlen = (u32)el - 54u;
            CHECK(qlen <= mqsec, "DNS question fits reply");
            memcpy(mct_dns_rsp, eth_tmp + 42u, 2u);
            memcpy(mct_dns_rsp + 12u, eth_tmp + 54u, qlen);
            memmove(mct_dns_rsp + 12u + qlen, mct_dns_rsp + maoff, 16u);
            mct_dns_rsp[27u + qlen] = 5u;
            len = t_udp_reply(ap_net, eth_tmp, sta_mac, mct_dns_rsp, 28u + qlen, eth_rep);
            g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, len, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            mc_wifi_rt_poll(t + 10u);
            g_hal_tx_qn = 0;
            mc_wifi_rt_poll(t + 20u);
            CHECK(g_hal_tx_qn > 0u, "Broker dialed after DNS reply");
            el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
            redial = el >= 54 && eth_tmp[23] == 6u && rd_le32(eth_tmp + 30u) == 0x0504A8C0u;
            break;
        }
        CHECK(primary && secondary, "Both DNS names retried while offline");
        CHECK(redial, "TCP retry uses the refreshed address");
        t_pass("MQTT per-broker DNS refresh and link continuity");
#endif
        g_rptr_mqtt_brokers = 0x08u;
    }

    /* 7. WPA2 DEAUTH recovery from stuck EAPOL_M3 (st=5) + Group Key Rekey (GM2=0x0302) */
    {
        static u8 sta_st[WIFI_STATE_SIZE] ALIGN4;
        static u8 rx_frm[256] ALIGN4, tx_frm[256] ALIGN4, eth_out[256] ALIGN4;
        const u8 sta_mac[6] = { 0x90, 0x70, 0x69, 0x9C, 0x83, 0xF8 };
        const u8 ap_bssid[6] = { 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x01 };
        u32 tx_l = 0, eth_l = 0;

        mc_wifi_init(sta_st, sta_mac, WIFI_MODE_STA, (const u8 *)"TestAP", 6, (const u8 *)"secret12", 8);
        memcpy(sta_st + WIFI_OFF_BSSID, ap_bssid, 6);
        sta_st[WIFI_OFF_STATE] = WIFI_ST_EAPOL_M3;

        /* AP DEAUTH (0xC0) arriving while STA is in WIFI_ST_EAPOL_M3 must NOT be dropped! */
        memset(rx_frm, 0, 26);
        rx_frm[0] = 0xC0;
        memcpy(rx_frm + 4, sta_mac, 6);
        memcpy(rx_frm + 10, ap_bssid, 6);
        memcpy(rx_frm + 16, ap_bssid, 6);
        i32 ev = mc_wifi_handle_rx(sta_st, rx_frm, 26, tx_frm, &tx_l, eth_out, &eth_l);
        CHECK_EQ((u32)ev, 3u, "DEAUTH in EAPOL_M3 handled");
        CHECK_EQ(sta_st[WIFI_OFF_STATE], WIFI_ST_AUTH, "DEAUTH in EAPOL_M3 recovers to WIFI_ST_AUTH");
        CHECK(tx_l >= 30u && tx_frm[0] == WLAN_SUB_AUTH, "DEAUTH recovery sends fresh AUTH");

        /* WPA2 Group Key M2 builder (msg_num=5) produces KeyInfo=0x0302 (Pairwise=0, MIC=1, Secure=1) */
        sta_st[WIFI_OFF_FLAGS] = WIFI_FLG_WPA2;
        u32 gml = mc_wifi_build_eapol(sta_st, 5, tx_frm);
        CHECK(gml >= 120u, "GM2 frame built");
        /* Unencrypted 802.11 hdr(24) + LLC(8) + EAPOL[5..6] == 0x03 0x02 */
        CHECK(tx_frm[24 + 8 + 5] == 0x03u && tx_frm[24 + 8 + 6] == 0x02u, "GM2 KeyInfo == 0x0302");
        CHECK_EQ(tx_frm[24 + 8 + 8], 0u, "GM2 KeyLength == 0");
        t_pass("WPA2 EAPOL_M3 DEAUTH Recovery + Group Key Rekey GM2 (0x0302)");
    }

    /* 8. Security Regressions: C1 (TCP ip_tot overflow), C2 (Zero-PTK M3/M4), C2a (plaintext on WPA2), H10 (CCMP replay) */
    {
        /* C1: IP total length = 0xFFFF inside a 60B Ethernet TCP segment MUST be rejected without overflow */
        static u8 c1_srv[NET_STATE_SIZE] ALIGN4;
        static u8 c1_cli[NET_STATE_SIZE] ALIGN4;
        static u8 c1_eth_a[128] ALIGN4, c1_eth_b[128] ALIGN4;
        static u8 c1_app[64] ALIGN4;
        const u8 m_srv[6] = { 0x02,0x10,0x20,0x30,0x40,0x50 };
        const u8 m_cli[6] = { 0x02,0x10,0x20,0x30,0x40,0x51 };
        u32 tl = 0, al = 0, ask = 0;
        mc_net_init(c1_srv, m_srv, 1);
        mc_net_init(c1_cli, m_cli, 0);
        wr_le32(c1_cli + NET_OFF_IP, 0x0204A8C0u);
        mc_net_arp_update(c1_srv, 0x0204A8C0u, m_cli);
        mc_net_arp_update(c1_cli, 0x0104A8C0u, m_srv);
        mc_tcp_listen(c1_srv, 5000, TCP_ROLE_COMPANION);
        i32 csk = mc_tcp_connect(c1_cli, 0x0104A8C0u, 5000, TCP_ROLE_COMPANION, c1_eth_a, &tl);
        mc_net_rx_eth(c1_srv, c1_eth_a, tl, 100, c1_eth_b, &tl, c1_app, &al, &ask);
        mc_net_rx_eth(c1_cli, c1_eth_b, tl, 110, c1_eth_a, &tl, c1_app, &al, &ask);
        mc_net_rx_eth(c1_srv, c1_eth_a, tl, 120, c1_eth_b, &tl, c1_app, &al, &ask);
        /* Build valid 6-byte TCP data frame, then tamper IP Total Length to 0xFFFF */
        u32 dlen = mc_tcp_send(c1_cli, (u32)csk, (const u8 *)"ATTACK", 6, c1_eth_a);
        c1_eth_a[16] = 0xFF; c1_eth_a[17] = 0xFF;
        memset(c1_app, 0xA5, sizeof(c1_app));
        i32 cev = mc_net_rx_eth(c1_srv, c1_eth_a, dlen, 130, c1_eth_b, &tl, c1_app, &al, &ask);
        CHECK_EQ((u32)cev, 0u, "C1: ip_tot=0xFFFF dropped");
        CHECK_EQ(al, 0u, "C1: app_len == 0");
        CHECK_EQ(c1_app[0], 0xA5u, "C1: app_buf untouched");

        /* C2: Zero-PTK M3 bypass on STA (in EAPOL_M1) and M4 bypass on AP (before M2) MUST be rejected */
        static u8 z_sta[WIFI_STATE_SIZE] ALIGN4, z_ap[WIFI_STATE_SIZE] ALIGN4;
        static u8 z_frm[256] ALIGN4, z_tx[256] ALIGN4, z_eth[256] ALIGN4;
        const u8 z_smac[6] = { 0x02,0x22,0x33,0x44,0x55,0x66 };
        const u8 z_amac[6] = { 0x02,0x77,0x88,0x99,0xAA,0xBB };
        mc_wifi_init(z_sta, z_smac, WIFI_MODE_STA, (const u8 *)"SecAP", 5, (const u8 *)"password123", 11);
        mc_wifi_init(z_ap,  z_amac, WIFI_MODE_AP,  (const u8 *)"SecAP", 5, (const u8 *)"password123", 11);
        memcpy(z_sta + WIFI_OFF_BSSID, z_amac, 6);
        z_sta[WIFI_OFF_STATE] = WIFI_ST_EAPOL_M1;
        memcpy(z_ap + WIFI_OFF_PEER_MAC, z_smac, 6);
        z_ap[WIFI_OFF_FLAGS] |= WIFI_FLG_AP_CLI_ASSOC;
        /* Forged M3 signed with all-zero PTK sent directly to STA in EAPOL_M1 */
        u32 fm3 = mc_wifi_build_eapol(z_ap, 3, z_frm);
        u32 ztxl = 0, zethl = 0;
        CHECK_EQ((u32)mc_wifi_handle_rx(z_sta, z_frm, fm3, z_tx, &ztxl, z_eth, &zethl), 0u, "C2: STA zero-PTK M3 rejected");
        CHECK_EQ(z_sta[WIFI_OFF_FLAGS] & WIFI_FLG_PTK_VALID, 0u, "C2: STA PTK still invalid");
        /* Forged M4 signed with all-zero PTK sent directly to AP before M2 */
        u32 fm4 = mc_wifi_build_eapol(z_sta, 4, z_frm);
        CHECK_EQ((u32)mc_wifi_handle_rx(z_ap, z_frm, fm4, z_tx, &ztxl, z_eth, &zethl), 0u, "C2: AP zero-PTK M4 rejected");
        CHECK_EQ(z_ap[WIFI_OFF_FLAGS] & WIFI_FLG_AP_CLI_AUTH, 0u, "C2: AP client still unauth");

        /* C2a + H10: After real handshake, plaintext data MUST be rejected, and CCMP replay MUST be rejected */
        u32 rm1 = mc_wifi_build_eapol(z_ap, 1, z_frm);
        mc_wifi_handle_rx(z_sta, z_frm, rm1, z_tx, &ztxl, z_eth, &zethl); /* M1 -> M2 */
        mc_wifi_handle_rx(z_ap,  z_tx,  ztxl, z_frm, &ztxl, z_eth, &zethl); /* M2 -> M3 */
        mc_wifi_handle_rx(z_sta, z_frm, ztxl, z_tx, &ztxl, z_eth, &zethl); /* M3 -> M4 */
        mc_wifi_handle_rx(z_ap,  z_tx,  ztxl, z_frm, &ztxl, z_eth, &zethl); /* M4 -> AUTH */
        CHECK((z_ap[WIFI_OFF_FLAGS] & WIFI_FLG_AP_CLI_AUTH) != 0u, "C2: real handshake succeeds");

        /* Plaintext IPv4 Data frame (no Protected bit) to WPA2 AP MUST be rejected */
        u8 plain802[64];
        memset(plain802, 0, sizeof(plain802));
        plain802[0] = WLAN_FC_TYPE_DATA; plain802[1] = WLAN_FC1_TODS;
        memcpy(plain802 + 4, z_amac, 6); memcpy(plain802 + 10, z_smac, 6); memcpy(plain802 + 16, z_amac, 6);
        const u8 llc_ip[8] = { 0xAA,0xAA,0x03,0x00,0x00,0x00,0x08,0x00 };
        memcpy(plain802 + 24, llc_ip, 8);
        CHECK_EQ((u32)mc_wifi_handle_rx(z_ap, plain802, 48, z_tx, &ztxl, z_eth, &zethl), 0u, "C2a: plaintext IPv4 on WPA2 rejected");

        /* CCMP replay: 1st delivery succeeds, 2nd identical frame (same PN) MUST be rejected */
        u8 eth_d[42];
        memcpy(eth_d, z_amac, 6); memcpy(eth_d + 6, z_smac, 6);
        eth_d[12] = 0x08; eth_d[13] = 0x00;
        memcpy(eth_d + 14, "CCMP-REPLAY-TEST-0123456789!", 28);
        u32 enc_l = mc_wifi_wrap_data(z_sta, eth_d, 42, z_frm, sizeof(z_frm));
        CHECK_EQ((u32)mc_wifi_handle_rx(z_ap, z_frm, enc_l, z_tx, &ztxl, z_eth, &zethl), 1u, "H10: 1st CCMP accepted");
        CHECK_EQ((u32)mc_wifi_handle_rx(z_ap, z_frm, enc_l, z_tx, &ztxl, z_eth, &zethl), 0u, "H10: CCMP replay rejected");
        t_pass("Security Regressions: C1 (TCP OOB) + C2 (Zero-PTK) + C2a (Plaintext) + H10 (CCMP Replay)");

        /* 9. Per-TID QoS CCMP RX PN + CCMP-encrypted Group Key M2 after PTK install */
        {
            u8 qf_t0[128], qf_t6[256], qf_t0_next[128], qf_t6_next[128];
            u8 llc_data[24];
            const u8 llc_ip_hdr[8] = { 0xAA,0xAA,0x03,0x00,0x00,0x00,0x08,0x00 };
            memcpy(llc_data, llc_ip_hdr, 8);
            memcpy(llc_data + 8, "TID-DATA-0123456", 16);

            /* AP -> STA QoS TID-0 data frame with PN = 10 */
            memset(qf_t0, 0, sizeof(qf_t0));
            qf_t0[0] = 0x88u; qf_t0[1] = WLAN_FC1_FROMDS | WLAN_FC1_PROTECTED;
            memcpy(qf_t0 + 4, z_smac, 6); memcpy(qf_t0 + 10, z_amac, 6); memcpy(qf_t0 + 16, z_amac, 6);
            qf_t0[24] = 0x00u; qf_t0[25] = 0x00u; /* QoS TID = 0 */
            u8 pn10[6] = { 10, 0, 0, 0, 0, 0 };
            u32 q0_len = 26u + mc_ccmp_encrypt(z_ap + WIFI_OFF_PTK + 32u, qf_t0, pn10, llc_data, 24u, qf_t0 + 26u);
            CHECK_EQ((u32)mc_wifi_handle_rx(z_sta, qf_t0, q0_len, z_tx, &ztxl, z_eth, &zethl), 1u,
                     "Per-TID: QoS TID-0 PN=10 accepted");

            /* AP -> STA QoS TID-6 CCMP-encrypted Group Key M1 with PN = 1 (< 10!) carrying new GTK */
            u8 new_gtk[16];
            for (u32 i = 0; i < 16u; i++) new_gtk[i] = (u8)(0xC0u + i);
            u8 kde_plain[24];
            memset(kde_plain, 0, sizeof(kde_plain));
            kde_plain[0] = 0xDDu; kde_plain[1] = 22u;
            kde_plain[2] = 0x00u; kde_plain[3] = 0x0Fu; kde_plain[4] = 0xACu; kde_plain[5] = 0x01u;
            kde_plain[6] = 0x02u; /* key_id=2 */
            memcpy(kde_plain + 8u, new_gtk, 16u);
            u8 gm1_llc[8 + 99 + 32];
            memset(gm1_llc, 0, sizeof(gm1_llc));
            const u8 llc_ep[8] = { 0xAA,0xAA,0x03,0x00,0x00,0x00,0x88,0x8E };
            memcpy(gm1_llc, llc_ep, 8);
            u8 *ep = gm1_llc + 8u;
            ep[0] = 0x01u; ep[1] = 0x03u; /* EAPOL-Key */
            u32 body_len = 95u + 32u;
            ep[2] = (u8)(body_len >> 8); ep[3] = (u8)(body_len & 0xFFu);
            ep[4] = 0x02u;                /* RSN Key Descriptor */
            ep[5] = 0x13u; ep[6] = 0x82u; /* Group M1: EncKeyData|Secure|MIC|Ack|v2 (Pairwise=0) */
            ep[7] = 0x00u; ep[8] = 16u;   /* KeyLength=16 */
            ep[16] = 0x05u;               /* Replay Counter = 5 */
            ep[97] = 0x00u; ep[98] = 32u; /* KeyDataLen = 32 (24B + 8B AES-KW) */
            u32 kwl = mc_aes_key_wrap(z_ap + WIFI_OFF_PTK + 16u, kde_plain, 3u, ep + 99u);
            CHECK_EQ(kwl, 32u, "GM1 AES-KW len == 32");
            u8 mic20[20];
            mc_hmac_sha1(z_ap + WIFI_OFF_PTK, 16u, ep, 99u + 32u, mic20);
            memcpy(ep + 81u, mic20, 16u);

            memset(qf_t6, 0, sizeof(qf_t6));
            qf_t6[0] = 0x88u; qf_t6[1] = WLAN_FC1_FROMDS | WLAN_FC1_PROTECTED;
            memcpy(qf_t6 + 4, z_smac, 6); memcpy(qf_t6 + 10, z_amac, 6); memcpy(qf_t6 + 16, z_amac, 6);
            qf_t6[24] = 0x06u; qf_t6[25] = 0x00u; /* QoS TID = 6 (WMM VO) */
            u8 pn1[6] = { 1, 0, 0, 0, 0, 0 };
            u32 q6_len = 26u + mc_ccmp_encrypt(z_ap + WIFI_OFF_PTK + 32u, qf_t6, pn1,
                                               gm1_llc, sizeof(gm1_llc), qf_t6 + 26u);
            ztxl = 0; zethl = 0;
            CHECK_EQ((u32)mc_wifi_handle_rx(z_sta, qf_t6, q6_len, z_tx, &ztxl, z_eth, &zethl), 3u,
                     "Per-TID: QoS TID-6 GTK M1 PN=1 accepted after TID-0 PN=10");
            CHECK_MEM(z_sta + WIFI_OFF_GTK, new_gtk, 16, "GTK M1 installed rotated GTK");
            CHECK(ztxl > 130u, "GTK M2 built");
            CHECK((z_tx[1] & WLAN_FC1_PROTECTED) != 0u, "GTK M2 CCMP-encrypted when PTK valid");

            /* AP unwraps encrypted GTK M2 and verifies EtherType 0x888E, KeyInfo=0x0302 & HMAC MIC */
            i32 ulen = mc_wifi_unwrap_data(z_ap, z_tx, ztxl, z_eth, sizeof(z_eth));
            CHECK(ulen >= 14 + 99, "AP decrypted CCMP GTK M2");
            CHECK(z_eth[12] == 0x88u && z_eth[13] == 0x8Eu, "GTK M2 EtherType == 0x888E");
            CHECK(z_eth[14 + 5] == 0x03u && z_eth[14 + 6] == 0x02u, "GTK M2 KeyInfo == 0x0302");
            u8 gm2_mic[16], gm2_calc[20];
            memcpy(gm2_mic, z_eth + 14 + 81, 16u);
            memset(z_eth + 14 + 81, 0, 16u);
            mc_hmac_sha1(z_ap + WIFI_OFF_PTK, 16u, z_eth + 14, (u32)ulen - 14u, gm2_calc);
            CHECK_MEM(gm2_calc, gm2_mic, 16, "GTK M2 HMAC-SHA1 MIC valid");

            /* Same-TID replay must still be rejected on BOTH TID-0 and TID-6, while next PNs succeed */
            CHECK_EQ((u32)mc_wifi_handle_rx(z_sta, qf_t6, q6_len, z_tx, &ztxl, z_eth, &zethl), 0u,
                     "Per-TID: TID-6 PN=1 replay rejected");
            CHECK_EQ((u32)mc_wifi_handle_rx(z_sta, qf_t0, q0_len, z_tx, &ztxl, z_eth, &zethl), 0u,
                     "Per-TID: TID-0 PN=10 replay rejected");

            memcpy(qf_t6_next, qf_t0, 26); qf_t6_next[24] = 0x06u;
            u8 pn2[6] = { 2, 0, 0, 0, 0, 0 };
            u32 q6n_len = 26u + mc_ccmp_encrypt(z_ap + WIFI_OFF_PTK + 32u, qf_t6_next, pn2,
                                                llc_data, 24u, qf_t6_next + 26u);
            CHECK_EQ((u32)mc_wifi_handle_rx(z_sta, qf_t6_next, q6n_len, z_tx, &ztxl, z_eth, &zethl), 1u,
                     "Per-TID: TID-6 PN=2 accepted (< TID-0 PN=10)");

            memcpy(qf_t0_next, qf_t0, 26); qf_t0_next[24] = 0x00u;
            u8 pn11[6] = { 11, 0, 0, 0, 0, 0 };
            u32 q0n_len = 26u + mc_ccmp_encrypt(z_ap + WIFI_OFF_PTK + 32u, qf_t0_next, pn11,
                                                llc_data, 24u, qf_t0_next + 26u);
            CHECK_EQ((u32)mc_wifi_handle_rx(z_sta, qf_t0_next, q0n_len, z_tx, &ztxl, z_eth, &zethl), 1u,
                     "Per-TID: TID-0 PN=11 accepted");
            t_pass("WPA2 Per-TID QoS CCMP Replay Tracking + CCMP-Encrypted GTK M2");
        }
    }
}

static u32 apota_build_mcfw(u8 *out, u8 board, u8 role, u32 counter,
                            const u8 *img, u32 img_len, const char *ver,
                            const u8 *prv64, const u8 *pub32) {
    u8 img_sha[32];
    mc_sha256(img, img_len, img_sha);
    u32 vlen = (u32)strlen(ver);
    u32 mlen = 53u + vlen;
    u8 man[96];
    memcpy(man, "MCFW", 4);
    man[4] = 1u;
    man[5] = board;
    man[6] = role;
    man[7] = 0u;
    wr_le32(man + 8, counter);
    wr_le32(man + 12, img_len);
    memcpy(man + 16, img_sha, 32);
    wr_le32(man + 48, 1750000000u);
    man[52] = (u8)vlen;
    memcpy(man + 53, ver, vlen);

    u8 smsg[8 + 96];
    memcpy(smsg, "MCFW-SIG", 8);
    memcpy(smsg + 8, man, mlen);

    u32 pos = 0;
    memcpy(out + pos, man, mlen); pos += mlen;
    out[pos++] = 1u;
    memcpy(out + pos, pub32, 32); pos += 32;
    mc_ed25519_sign(prv64, pub32, smsg, 8u + mlen, out + pos); pos += 64;
    memcpy(out + pos, img, img_len); pos += img_len;
    return pos;
}

static void apota_drain_ap(u8 *cli_mac_st, u8 *cli_net, u32 *now_ms,
                           u8 *rsp_out, u32 *rsp_len, u32 rsp_cap) {
    static u8 eth_tmp[1536] ALIGN4;
    static u8 eth_rep[1536] ALIGN4;
    static u8 app_in[1536]  ALIGN4;
    for (u32 qi = 0; qi < g_hal_tx_qn; qi++) {
        i32 el = mc_wifi_unwrap_data(cli_mac_st, g_hal_tx_q[qi], g_hal_tx_ql[qi], eth_tmp, sizeof(eth_tmp));
        if (el <= 0) continue;
        u32 tx_l = 0, app_l = 0, app_sk = 0;
        mc_net_rx_eth(cli_net, eth_tmp, (u32)el, *now_ms, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        if (app_l > 0u && rsp_out && rsp_len) {
            u32 room = (*rsp_len < rsp_cap) ? (rsp_cap - *rsp_len) : 0u;
            u32 take = (app_l < room) ? app_l : room;
            if (take > 0u) {
                memcpy(rsp_out + *rsp_len, app_in, take);
                *rsp_len += take;
            }
        }
        if (tx_l > 0u) {
            g_hal_rx_len = mc_wifi_wrap_data(cli_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            u32 saved_qn = g_hal_tx_qn;
            (void)saved_qn;
            /* Send ACK/FIN reply on next poll only when caller finishes draining */
        }
    }
    g_hal_tx_qn = 0;
    g_hal_tx_len = 0;
}

static u32 apota_http_txrx(u8 *cli_mac_st, u8 *cli_net,
                           const u8 *req, u32 req_len, u32 seg_sz, u32 close_after_send,
                           u8 *rsp_out, u32 rsp_cap, u32 *now_ms) {
    static u8 eth_rep[1536] ALIGN4;
    u32 rsp_len = 0;
    u32 syn_len = 0;
    i32 sk = mc_tcp_connect(cli_net, 0x0104A8C0u, TCP_PORT_HTTP, TCP_ROLE_HTTP_OTA, eth_rep, &syn_len);
    CHECK(sk >= 0 && syn_len == 58u, "AP-OTA client SYN built");

    /* 3-way handshake */
    g_hal_tx_qn = 0; g_hal_tx_len = 0;
    g_hal_rx_len = mc_wifi_wrap_data(cli_mac_st, eth_rep, syn_len, g_hal_rx_buf, sizeof(g_hal_rx_buf));
    mc_wifi_rt_poll(*now_ms); *now_ms += 5u;
    CHECK(g_hal_tx_qn >= 1u, "AP-OTA replied SYN|ACK");
    {
        static u8 eth_tmp[1536] ALIGN4;
        static u8 app_in[64]    ALIGN4;
        u32 ack_tx_l = 0;
        for (u32 qi = 0; qi < g_hal_tx_qn; qi++) {
            i32 el = mc_wifi_unwrap_data(cli_mac_st, g_hal_tx_q[qi], g_hal_tx_ql[qi], eth_tmp, sizeof(eth_tmp));
            if (el <= 0) continue; /* skip AP Beacon mgmt frames */
            u32 tx_l = 0, app_l = 0, app_sk = 0;
            mc_net_rx_eth(cli_net, eth_tmp, (u32)el, *now_ms, eth_rep, &tx_l, app_in, &app_l, &app_sk);
            if (tx_l > 0u) { ack_tx_l = tx_l; break; }
        }
        CHECK_EQ(ack_tx_l, 54u, "AP-OTA client ACK built");
        g_hal_tx_qn = 0; g_hal_tx_len = 0;
        g_hal_rx_len = mc_wifi_wrap_data(cli_mac_st, eth_rep, ack_tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(*now_ms); *now_ms += 5u;
    }

    /* Stream request in seg_sz chunks */
    u32 off = 0;
    while (off < req_len) {
        u32 n = req_len - off;
        if (n > seg_sz) n = seg_sz;
        u32 dlen = mc_tcp_send(cli_net, (u32)sk, req + off, n, eth_rep);
        if (dlen == 0u) break;
        off += n;
        g_hal_tx_qn = 0; g_hal_tx_len = 0;
        g_hal_rx_len = mc_wifi_wrap_data(cli_mac_st, eth_rep, dlen, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(*now_ms); *now_ms += 5u;
        apota_drain_ap(cli_mac_st, cli_net, now_ms, rsp_out, &rsp_len, rsp_cap);
        if (cli_net[NET_OFF_SOCKS + (u32)sk * TCPSOCK_SIZE + TCP_OFF_STATE] == TCP_ST_CLOSED) break;
    }

    /* Optional client-initiated FIN (simulates interrupted browser upload) */
    if (close_after_send && cli_net[NET_OFF_SOCKS + (u32)sk * TCPSOCK_SIZE + TCP_OFF_STATE] != TCP_ST_CLOSED) {
        u32 flen = mc_tcp_close(cli_net, (u32)sk, eth_rep);
        if (flen > 0u) {
            g_hal_tx_qn = 0; g_hal_tx_len = 0;
            g_hal_rx_len = mc_wifi_wrap_data(cli_mac_st, eth_rep, flen, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            mc_wifi_rt_poll(*now_ms); *now_ms += 5u;
            apota_drain_ap(cli_mac_st, cli_net, now_ms, rsp_out, &rsp_len, rsp_cap);
        }
    }

    /* Flush any final client ACK/FIN back to AP so AP closes & re-listens cleanly */
    if (g_hal_rx_len > 0u) {
        g_hal_tx_qn = 0; g_hal_tx_len = 0;
        mc_wifi_rt_poll(*now_ms); *now_ms += 5u;
        apota_drain_ap(cli_mac_st, cli_net, now_ms, rsp_out, &rsp_len, rsp_cap);
    }
    if (cli_net[NET_OFF_SOCKS + (u32)sk * TCPSOCK_SIZE + TCP_OFF_STATE] == TCP_ST_CLOSE_WAIT) {
        u32 flen = mc_tcp_close(cli_net, (u32)sk, eth_rep);
        if (flen > 0u) {
            g_hal_tx_qn = 0; g_hal_tx_len = 0;
            g_hal_rx_len = mc_wifi_wrap_data(cli_mac_st, eth_rep, flen, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            mc_wifi_rt_poll(*now_ms); *now_ms += 5u;
            apota_drain_ap(cli_mac_st, cli_net, now_ms, rsp_out, &rsp_len, rsp_cap);
        }
    }
    return rsp_len;
}

static void test_ap_http_ota_e2e(void) {
    /* Full end-to-end SoftAP HTTP /update OTA verification (issue #68):
     *   GET /update form, bad code 403, tampered .mcfw 400 (no slot switch),
     *   mid-upload FIN abort + recovery, and full browser multipart signed .mcfw install. */
    static u8 cli_mac_st[WIFI_STATE_SIZE] ALIGN4;
    static u8 cli_net[NET_STATE_SIZE]     ALIGN4;
    static u8 img[1024]                   ALIGN4;
    static u8 mcfw[1400]                  ALIGN4;
    static u8 req_buf[3600]               ALIGN4;
    static u8 rsp_buf[768]                ALIGN4;

    const u8 ap_mac[6]  = { 0x02,0x50,0x4B,0x49,0x4F,0x01 };
    const u8 cli_mac[6] = { 0x02,0xC1,0x1E,0x00,0x00,0x02 };

    /* 1. Build a real Ed25519 root keypair + fingerprint + valid ESP32-S3 image */
    u8 root_seed[32], root_prv[64], root_pub[32], root_fp[32];
    memset(root_seed, 0x3C, 32);
    mc_ed25519_from_seed(root_seed, root_prv, root_pub);
    mc_sha256(root_pub, 32, root_fp);

    memset(img, 0, sizeof(img));
    img[0] = (u8)OTA_ESP_IMAGE_MAGIC; /* 0xE9 */
    img[1] = 4u;                      /* segment count <= 16 */
    img[12] = 9u; img[13] = 0u;       /* chip_id = 9 (ESP32-S3) */
    img[23] = 1u;                     /* hash_appended = 1 */
    for (u32 i = 24u; i < sizeof(img) - 32u; i++) img[i] = (u8)((i * 37u + 11u) & 0xFFu);
    mc_sha256(img, sizeof(img) - 32u, img + sizeof(img) - 32u);

    u32 mcfw_len = apota_build_mcfw(mcfw, 1u, 1u, 325u, img, sizeof(img), "D325", root_prv, root_pub);
    CHECK(mcfw_len > sizeof(img) + 100u, "AP-OTA signed .mcfw built");

    /* 2. Init real OtaSession + policy + AP HTTP OTA runtime */
    memset(g_test_ota_stage, 0xAA, sizeof(g_test_ota_stage));
    g_test_ota_activate_cnt = 0;
    g_test_ota_activated_sz = 0;
    mc_ota_init(g_test_ota_sess, &g_test_ota_vt, (void *)0);
    TestRelPolicy pol;
    memset(&pol, 0, sizeof(pol));
    pol.roots       = root_fp;
    pol.roots_count = 1u;
    pol.board       = 1u;
    pol.role        = 1u;
    pol.min_counter = 324u;
    mc_ota_set_policy(g_test_ota_sess, &pol, 1u, 1u, 324u);

    u32 now_ms = 50000u;
    g_hal_tx_qn = 0; g_hal_tx_len = 0; g_hal_rx_len = 0;
    CHECK_EQ((u32)mc_wifi_rt_start_ap_ota((const u8 *)"MeshCore-OTA", 12,
                                          (const u8 *)"", 0, 654321u, now_ms), 0u,
             "AP-OTA start_ap_ota ok");
    g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
    g_wifi_mac[WIFI_OFF_FLAGS] = 0u;
    memcpy(g_wifi_mac + WIFI_OFF_PEER_MAC, cli_mac, 6);
    mc_net_arp_update(g_wifi_net, 0x0204A8C0u, cli_mac);

    mc_wifi_init(cli_mac_st, cli_mac, WIFI_MODE_STA, (const u8 *)"MeshCore-OTA", 12, (const u8 *)"", 0);
    cli_mac_st[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
    cli_mac_st[WIFI_OFF_FLAGS] = 0u;
    memcpy(cli_mac_st + WIFI_OFF_BSSID, ap_mac, 6);
    mc_net_init(cli_net, cli_mac, 0u);
    wr_le32(cli_net + NET_OFF_IP,   0x0204A8C0u);
    wr_le32(cli_net + NET_OFF_MASK, 0x00FFFFFFu);
    wr_le32(cli_net + NET_OFF_GW,   0x0104A8C0u);
    mc_net_arp_update(cli_net, 0x0104A8C0u, ap_mac);

    /* Case A: GET /update serves HTML form with multipart/form-data, code input, file input & onsubmit */
    {
        const char *get_u = "GET /update HTTP/1.1\r\nHost: 192.168.4.1\r\nConnection: close\r\n\r\n";
        u32 rl = apota_http_txrx(cli_mac_st, cli_net, (const u8 *)get_u, (u32)strlen(get_u),
                                 256u, 0u, rsp_buf, sizeof(rsp_buf), &now_ms);
        CHECK(t_strfind((const char *)rsp_buf, rl, "200 OK") >= 0, "AP-OTA GET /update 200 OK");
        CHECK(t_strfind((const char *)rsp_buf, rl, "enctype=\"multipart/form-data\"") >= 0,
              "AP-OTA form has multipart/form-data");
        CHECK(t_strfind((const char *)rsp_buf, rl, "name=code") >= 0, "AP-OTA form has code input");
        CHECK(t_strfind((const char *)rsp_buf, rl, "type=file") >= 0, "AP-OTA form has file input");
        CHECK(t_strfind((const char *)rsp_buf, rl, "onsubmit=") >= 0, "AP-OTA form updates action code");
        CHECK(t_strfind((const char *)rsp_buf, rl, "654321") < 0 &&
              t_strfind((const char *)rsp_buf, rl, "123456") < 0, "AP-OTA form does not reveal the code");
    }

    /* Case B: Wrong code -> 403 Forbidden, no slot activation */
    {
        const char *bad = "POST /update?code=111111 HTTP/1.1\r\nHost: 192.168.4.1\r\nContent-Length: 4\r\n\r\nTEST";
        u32 rl = apota_http_txrx(cli_mac_st, cli_net, (const u8 *)bad, (u32)strlen(bad),
                                 256u, 0u, rsp_buf, sizeof(rsp_buf), &now_ms);
        CHECK(t_strfind((const char *)rsp_buf, rl, "403 Forbidden") >= 0, "AP-OTA wrong code -> 403");
        CHECK_EQ(g_test_ota_activate_cnt, 0u, "AP-OTA wrong code does not activate slot");
    }

    /* Helper macro-like builder for browser-style multipart POST (code field BEFORE file field) */
    const char *bdy = "----OmmeshFormBoundary7MA4YWxkTrZu0gW";
    const char *mp_pre =
        "------OmmeshFormBoundary7MA4YWxkTrZu0gW\r\n"
        "Content-Disposition: form-data; name=\"code\"\r\n\r\n"
        "654321\r\n"
        "------OmmeshFormBoundary7MA4YWxkTrZu0gW\r\n"
        "Content-Disposition: form-data; name=\"f\"; filename=\"heltec-v4-repeater.mcfw\"\r\n"
        "Content-Type: application/octet-stream\r\n\r\n";
    const char *mp_suf = "\r\n------OmmeshFormBoundary7MA4YWxkTrZu0gW--\r\n";
    u32 pre_l = (u32)strlen(mp_pre);
    u32 suf_l = (u32)strlen(mp_suf);
    u32 body_l = pre_l + mcfw_len + suf_l;

    /* Format decimal body_l without hardware division (Xtensa dc232b safe) */
    char cl_str[16];
    u32 cl_n = 0, tmp_v = body_l;
    char rev[16];
    do {
        u32 q = 0;
        while (tmp_v >= 10u) { tmp_v -= 10u; q++; }
        rev[cl_n++] = (char)('0' + tmp_v);
        tmp_v = q;
    } while (tmp_v > 0u);
    for (u32 i = 0; i < cl_n; i++) cl_str[i] = rev[cl_n - 1u - i];
    cl_str[cl_n] = '\0';

    /* Build realistic >1100B browser HTTP headers to verify large-header buffer & split-header parsing */
    static char long_hdr[1400];
    u32 hp = 0;
    const char *h1 = "POST /update?code=654321 HTTP/1.1\r\nHost: 192.168.4.1\r\nConnection: close\r\nContent-Length: ";
    memcpy(long_hdr + hp, h1, strlen(h1)); hp += (u32)strlen(h1);
    memcpy(long_hdr + hp, cl_str, cl_n);   hp += cl_n;
    const char *h2 = "\r\nContent-Type: multipart/form-data; boundary=";
    memcpy(long_hdr + hp, h2, strlen(h2)); hp += (u32)strlen(h2);
    memcpy(long_hdr + hp, bdy, strlen(bdy)); hp += (u32)strlen(bdy);
    const char *h3 =
        "\r\nOrigin: http://192.168.4.1\r\nReferer: http://192.168.4.1/update\r\n"
        "User-Agent: Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/135.0.0.0 Safari/537.36 Edg/135.0.0.0\r\n"
        "Accept: text/html,application/xhtml+xml,application/xml;q=0.9,image/avif,image/webp,*/*;q=0.8\r\n"
        "Accept-Language: ru-RU,ru;q=0.9,en-US;q=0.8,en;q=0.7\r\n";
    memcpy(long_hdr + hp, h3, strlen(h3)); hp += (u32)strlen(h3);
    /* Pad with realistic browser headers past 1100 bytes */
    for (u32 k = 0; k < 10u; k++) {
        const char *padh = "X-Browser-Test-Header: 0123456789abcdef0123456789abcdef0123456789abcdef\r\n";
        memcpy(long_hdr + hp, padh, strlen(padh)); hp += (u32)strlen(padh);
    }
    memcpy(long_hdr + hp, "\r\n", 2); hp += 2u;
    CHECK(hp > 1100u && hp < sizeof(long_hdr), "AP-OTA realistic browser HTTP headers > 1100B");

    /* Case C: Corrupted .mcfw (1 bit flipped inside image -> SHA-256 mismatch) -> 400 OTA failed, no slot switch */
    {
        u32 rp = 0;
        memcpy(req_buf + rp, long_hdr, hp); rp += hp;
        memcpy(req_buf + rp, mp_pre, pre_l); rp += pre_l;
        memcpy(req_buf + rp, mcfw, mcfw_len);
        req_buf[rp + mcfw_len - 100u] ^= 0x01u; /* corrupt 1 bit in image payload */
        rp += mcfw_len;
        memcpy(req_buf + rp, mp_suf, suf_l); rp += suf_l;

        u32 rl = apota_http_txrx(cli_mac_st, cli_net, req_buf, rp, 480u, 0u, rsp_buf, sizeof(rsp_buf), &now_ms);
        CHECK(t_strfind((const char *)rsp_buf, rl, "400 Bad Request") >= 0, "AP-OTA corrupt .mcfw -> 400");
        CHECK(t_strfind((const char *)rsp_buf, rl, "OTA failed") >= 0, "AP-OTA corrupt .mcfw body");
        {
            extern u32 g_ui_ota_err;
            CHECK_EQ(g_ui_ota_err, 0u, "AP-OTA corrupt .mcfw cleaned UI error via OTA_ABORT");
        }
        CHECK_EQ(g_test_ota_activate_cnt, 0u, "AP-OTA corrupt .mcfw does not activate slot");
        CHECK_EQ(mc_ota_get_state(g_test_ota_sess), 0u, "AP-OTA corrupt .mcfw aborts OtaSession");
    }

    /* Case D: Interrupted upload (client sends half of multipart .mcfw then FIN) -> no activation, clean recovery */
    {
        u32 rp = 0;
        memcpy(req_buf + rp, long_hdr, hp); rp += hp;
        memcpy(req_buf + rp, mp_pre, pre_l); rp += pre_l;
        memcpy(req_buf + rp, mcfw, mcfw_len / 2u); rp += mcfw_len / 2u;

        apota_http_txrx(cli_mac_st, cli_net, req_buf, rp, 420u, 1u, rsp_buf, sizeof(rsp_buf), &now_ms);
        CHECK_EQ(g_test_ota_activate_cnt, 0u, "AP-OTA interrupted upload does not activate slot");
        CHECK_EQ(mc_ota_get_state(g_test_ota_sess), 0u, "AP-OTA interrupted upload aborts OtaSession");

        /* Immediately verify GET /update recovers cleanly after aborted multipart stream */
        const char *get_u = "GET /update HTTP/1.1\r\nHost: 192.168.4.1\r\n\r\n";
        u32 rl = apota_http_txrx(cli_mac_st, cli_net, (const u8 *)get_u, (u32)strlen(get_u),
                                 128u, 0u, rsp_buf, sizeof(rsp_buf), &now_ms);
        CHECK(t_strfind((const char *)rsp_buf, rl, "200 OK") >= 0, "AP-OTA GET /update recovers after abort");
        CHECK(t_strfind((const char *)rsp_buf, rl, "ommesh-fw OTA") >= 0, "AP-OTA HTML intact after abort");
    }

    /* Case E: Valid browser multipart upload of signed .mcfw -> verifies, writes, activates slot & returns 200 OK */
    {
        u32 rp = 0;
        memcpy(req_buf + rp, long_hdr, hp); rp += hp;
        memcpy(req_buf + rp, mp_pre, pre_l); rp += pre_l;
        memcpy(req_buf + rp, mcfw, mcfw_len); rp += mcfw_len;
        memcpy(req_buf + rp, mp_suf, suf_l); rp += suf_l;

        u32 rl = apota_http_txrx(cli_mac_st, cli_net, req_buf, rp, 420u, 0u, rsp_buf, sizeof(rsp_buf), &now_ms);
        CHECK(t_strfind((const char *)rsp_buf, rl, "200 OK") >= 0, "AP-OTA valid signed .mcfw -> 200 OK");
        CHECK_EQ(g_test_ota_activate_cnt, 1u, "AP-OTA activated new OTA slot exactly once");
        CHECK_EQ(g_test_ota_activated_sz, sizeof(img), "AP-OTA activated exact image size");
        CHECK_EQ(mc_ota_get_state(g_test_ota_sess), 2u, "AP-OTA OtaSession state == INSTALLED (2)");
        CHECK_MEM(g_test_ota_stage, img, sizeof(img), "AP-OTA flash stage matches signed image byte-for-byte");
    }

    mc_wifi_rt_stop();
    /* "start ota": name, password and code are new on every start and never shown by the web form */
    {
        char pw1[WIFI_OTA_PWD_LEN + 1u], pw2[WIFI_OTA_PWD_LEN + 1u];
        char id1[18], id2[18];
        u32 code1 = 0, code2 = 0;
        CHECK_EQ((u32)mc_wifi_rt_start_ap_ota_once(now_ms, id1, pw1, &code1), 0u, "AP-OTA one-time start 1");
        CHECK((g_wifi_mac[WIFI_OFF_FLAGS] & WIFI_FLG_WPA2) != 0u, "AP-OTA one-time AP uses WPA2");
        CHECK_EQ((u32)mc_wifi_rt_start_ap_ota_once(now_ms, id2, pw2, &code2), 0u, "AP-OTA one-time start 2");
        CHECK(strlen(pw1) == WIFI_OTA_PWD_LEN && strlen(pw2) == WIFI_OTA_PWD_LEN, "AP-OTA password length");
        CHECK(memcmp(id1, "MeshCore-OTA-", 13) == 0 && strlen(id1) == 17u && memcmp(id1, id2, 17) != 0,
              "AP-OTA network name differs per start");
        CHECK(memcmp(pw1, pw2, WIFI_OTA_PWD_LEN) != 0 && code1 != code2, "AP-OTA credentials differ per start");
        CHECK(code1 >= 100000u && code1 <= 999999u && code2 >= 100000u && code2 <= 999999u, "AP-OTA 6-digit code");
        u8 cli_out[96];
        u32 cn = mc_wifi_rt_cli((const u8 *)"start ota", 9u, now_ms, cli_out, sizeof(cli_out));
        CHECK(t_strfind((const char *)cli_out, cn, "OK OTA AP MeshCore-OTA-") == 0 &&
              t_strfind((const char *)cli_out, cn, " pwd=") == 27, "AP-OTA CLI prints name and password");
        CHECK(t_strfind((const char *)cli_out, cn, "123456") < 0, "AP-OTA CLI has no fixed code");
        mc_wifi_rt_stop();
        t_pass("AP HTTP OTA one-time password and code");
    }
    /* The access point closes by itself after 15 minutes, but keeps an earlier "wifi stop" */
    {
        extern u32 mc_wifi_rt_is_active(void);
        extern u32 mc_wifi_rt_was_stopped(void);
        char id1[18], pw1[WIFI_OTA_PWD_LEN + 1u];
        u32 code1 = 0;
        u8 cli_out[128];
        for (u32 stopped = 0u; stopped < 2u; stopped++) {
            if (stopped) (void)mc_wifi_rt_cli((const u8 *)"wifi stop", 9u, now_ms, cli_out, sizeof(cli_out));
            CHECK_EQ((u32)mc_wifi_rt_start_ap_ota_once(now_ms, id1, pw1, &code1), 0u, "AP-OTA start for timeout");
            g_hal_rx_len = 0;
            mc_wifi_rt_poll(now_ms + 899000u);
            CHECK_EQ(mc_wifi_rt_is_active(), 1u, "AP-OTA still open before 15 min");
            mc_wifi_rt_poll(now_ms + 900000u);
            CHECK_EQ(mc_wifi_rt_is_active(), 0u, "AP-OTA closed after 15 min");
            CHECK_EQ(mc_wifi_rt_was_stopped(), stopped, "AP-OTA keeps the earlier wifi stop");
            now_ms += 1000000u;
        }
    }
    t_pass("AP HTTP OTA (/update) End-to-End: Form, 403, Corrupt 400, FIN Abort Recovery & Signed .mcfw Install");
}

static void test_wifi_liveness_regressions(void) {
    const u8 sta_mac[6] = { 0x02,0x50,0x4B,0x49,0x4F,0x01 };
    const u8 ap_mac[6]  = { 0x02,0xAA,0xBB,0xCC,0xDD,0xEE };
    static u8 ap_mac_st[WIFI_STATE_SIZE] ALIGN4;
    static u8 ap_net[NET_STATE_SIZE]     ALIGN4;
    static u8 eth_tmp[1536] ALIGN4, eth_rep[1536] ALIGN4, app_in[1536] ALIGN4;

    /* A. WIFI_ST_SCAN 0-RX Stage 1 (recover) -> Stage 3 (deinit+init) + reinit_pend + espnow hidden beacon */
    {
        g_mock_init_cnt = 0; g_mock_deinit_cnt = 0; g_mock_recover_cnt = 0;
        g_mock_init_rc = 0; g_rptr_wifi_ps = 0;
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"TestSSID", 8, (const u8 *)"password123", 11), 0u,
                 "Liveness: start_sta ok");
        CHECK_EQ(mc_wifi_rt_get_ip(), 0u, "Liveness: get_ip == 0 in SCAN");
        CHECK_EQ(mc_wifi_rt_is_connecting(), 1u, "Liveness: is_connecting == 1 in SCAN");

        u8 saved_pmk[32];
        memcpy(saved_pmk, g_wifi_mac + WIFI_OFF_PMK, 32u);

        u32 t = 1000u;
        g_hal_rx_len = 0;
        /* Poll 1st full 13-ch scan pass with 0 RX -> Stage 1 hal_wifi_recover() */
        mc_wifi_rt_poll(t);
        for (u32 k = 0; k < 13u; k++) { t += 400u; mc_wifi_rt_poll(t); }
        CHECK_EQ(g_mock_recover_cnt, 1u, "SCAN 0-RX pass 1 triggers Stage 1 hal_wifi_recover");
        CHECK_EQ(g_mock_deinit_cnt, 0u, "SCAN 0-RX pass 1 does not cold reinit yet");

        /* Poll 2nd full 13-ch scan pass with 0 RX -> Stage 3 hal_wifi_deinit + hal_wifi_init */
        for (u32 k = 0; k < 13u; k++) { t += 400u; mc_wifi_rt_poll(t); }
        CHECK_EQ(g_mock_deinit_cnt, 1u, "SCAN 0-RX pass 2 triggers Stage 3 hal_wifi_deinit");
        CHECK_EQ(g_mock_init_cnt, 2u, "SCAN 0-RX pass 2 triggers Stage 3 hal_wifi_init");
        CHECK_MEM(g_wifi_mac + WIFI_OFF_PMK, saved_pmk, 32u, "Stage 3 preserves PMK without PBKDF2");
        CHECK_EQ(g_wifi_mac[WIFI_OFF_SSID_LEN], 8u, "Stage 3 preserves SSID len");
        CHECK((g_wifi_mac[WIFI_OFF_FLAGS] & WIFI_FLG_WPA2) != 0u, "Stage 3 preserves WPA2 flag");

        /* Stage 3 init failure enters reinit_pend and retries cleanly after backoff */
        g_mock_init_rc = -2;
        t += 31000u; /* past 30s backoff */
        for (u32 k = 0; k < 26u; k++) { t += 400u; mc_wifi_rt_poll(t); }
        CHECK_EQ(mc_wifi_rt_is_active(), 1u, "Stage 3 init fail keeps wifi active in reinit_pend");
        CHECK_EQ((u32)mc_wifi_rt_get_init_err(), (u32)(-2), "Stage 3 init fail records err");
        u32 inits_before = g_mock_init_cnt;
        g_mock_init_rc = 0;
        t += 31000u;
        mc_wifi_rt_poll(t);
        CHECK_EQ(g_mock_init_cnt, inits_before + 1u, "reinit_pend retries hal_wifi_init after backoff");
        CHECK_EQ((u32)mc_wifi_rt_get_init_err(), 0u, "reinit_pend clears err on success");

        /* ESP-NOW mode (ssid_len == 0) must NOT match hidden-SSID beacons */
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"", 0, (const u8 *)"", 0), 0u, "start espnow ok");
        u8 hidden_bcn[48];
        memset(hidden_bcn, 0, sizeof(hidden_bcn));
        hidden_bcn[0] = (u8)WLAN_SUB_BEACON;
        memcpy(hidden_bcn + 16, ap_mac, 6);
        hidden_bcn[36] = 0u; hidden_bcn[37] = 0u; /* empty SSID IE */
        g_hal_rx_len = sizeof(hidden_bcn);
        memcpy(g_hal_rx_buf, hidden_bcn, sizeof(hidden_bcn));
        mc_wifi_rt_poll(t + 100u);
        CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_SCAN, "espnow ignores hidden-SSID beacon");
        t_pass("WIFI_ST_SCAN 0-RX Stage 1->3 Cold Recovery + reinit_pend + ESP-NOW Hidden-Beacon Guard");
    }

    /* B. Truthful mc_wifi_rt_get_ip() + DEAUTH link-down teardown + snonce rotation */
    {
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"LiveAP", 6, (const u8 *)"secret12", 8), 0u,
                 "LinkDown: start_sta ok");
        g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
        memcpy(g_wifi_mac + WIFI_OFF_BSSID, ap_mac, 6);
        g_wifi_net[NET_OFF_DHCP_STATE] = DHCP_ST_BOUND;
        wr_le32(g_wifi_net + NET_OFF_IP, 0xA8370A0Au); /* 10.10.55.168 */
        CHECK_EQ(mc_wifi_rt_get_ip(), 0xA8370A0Au, "get_ip returns IP when CONNECTED+BOUND");
        CHECK_EQ(mc_wifi_rt_is_connecting(), 0u, "is_connecting == 0 when CONNECTED+BOUND");

        u8 old_snonce[32];
        memcpy(old_snonce, g_wifi_mac + WIFI_OFF_SNONCE, 32u);

        /* Inject AP DEAUTH -> must clear IP, reset DHCP to DISCOVER, rotate snonce */
        u8 deauth[26];
        memset(deauth, 0, sizeof(deauth));
        deauth[0] = (u8)WLAN_SUB_DEAUTH;
        memcpy(deauth + 4, sta_mac, 6);
        memcpy(deauth + 10, ap_mac, 6);
        memcpy(deauth + 16, ap_mac, 6);
        g_hal_rx_len = sizeof(deauth);
        memcpy(g_hal_rx_buf, deauth, sizeof(deauth));
        mc_wifi_rt_poll(2000u);
        CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_AUTH, "DEAUTH transitions to AUTH");
        CHECK_EQ(mc_wifi_rt_get_ip(), 0u, "DEAUTH clears mc_wifi_rt_get_ip() -> 0");
        CHECK_EQ(g_wifi_net[NET_OFF_DHCP_STATE], (u32)DHCP_ST_DISCOVER, "DEAUTH resets DHCP to DISCOVER");
        CHECK_EQ(mc_wifi_rt_is_connecting(), 1u, "is_connecting == 1 after DEAUTH");
        CHECK(memcmp(old_snonce, g_wifi_mac + WIFI_OFF_SNONCE, 32u) != 0, "DEAUTH rotates snonce");
        t_pass("Truthful mc_wifi_rt_get_ip() + DEAUTH Link-Down Teardown + SNonce Rotation");
    }

    /* C. Modem-Sleep: hal_wifi_tx_wait_ack abort + >=110ms listen_only window + ev==3 GTK rekey grace */
    {
        g_rptr_mqtt_brokers = 0x00u; /* disable MQTT so sleep gate is isolated */
        g_mock_rf_sleep_cnt = 0; g_mock_rf_wake_cnt = 0;
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"PsAP", 4, (const u8 *)"password123", 11), 0u,
                 "PS: start_sta ok");
        /* Run real 4-way handshake so we can inject a valid CCMP Group Key M1 later */
        mc_wifi_init(ap_mac_st, ap_mac, WIFI_MODE_AP, (const u8 *)"PsAP", 4, (const u8 *)"password123", 11);
        memcpy(ap_mac_st + WIFI_OFF_PEER_MAC, sta_mac, 6);
        ap_mac_st[WIFI_OFF_FLAGS] |= WIFI_FLG_AP_CLI_ASSOC;
        memcpy(g_wifi_mac + WIFI_OFF_BSSID, ap_mac, 6);
        g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_EAPOL_M1;
        u32 ztxl = 0, zethl = 0;
        u8 z_frm[256], z_tx[256], z_eth[256];
        u32 m1l = mc_wifi_build_eapol(ap_mac_st, 1, z_frm);
        mc_wifi_handle_rx(g_wifi_mac, z_frm, m1l, z_tx, &ztxl, z_eth, &zethl);
        mc_wifi_handle_rx(ap_mac_st, z_tx, ztxl, z_frm, &ztxl, z_eth, &zethl);
        mc_wifi_handle_rx(g_wifi_mac, z_frm, ztxl, z_tx, &ztxl, z_eth, &zethl);
        mc_wifi_handle_rx(ap_mac_st, z_tx, ztxl, z_frm, &ztxl, z_eth, &zethl);
        CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_CONNECTED, "PS: WPA2 handshake complete");

        g_wifi_net[NET_OFF_DHCP_STATE] = DHCP_ST_BOUND;
        wr_le32(g_wifi_net + NET_OFF_IP, 0x0204A8C0u);
        wr_le32(g_wifi_net + NET_OFF_GW, 0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_DNS_RESULT, 0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_SNTP_EPOCH, 1750000100u);
        mc_net_arp_update(g_wifi_net, 0x0104A8C0u, ap_mac);

        u32 t = 10000u;
        mc_wifi_rt_set_ps(1u, t);
        g_hal_rx_len = 0;

        g_reject_sleep_null = 1u;
        g_ack_waits = 0u;
        g_hal_tx_qn = 0u;
        mc_wifi_rt_poll(t + 200u);
        CHECK_EQ(g_ack_waits, 0u, "PS: no wait on unrelated TX when PM=1 refused");
        CHECK_EQ(g_hal_tx_qn, 0u, "PS: no PM=0 for refused sleep requests");
        CHECK_EQ(g_mock_rf_sleep_cnt, 0u, "PS: busy TXQ0 prevents sleep");
        g_reject_sleep_null = 0u;
        t += 250u;
        g_hal_tx_qn = 0u;
        /* Missing ACK must abort sleep, even if the AP accepted PM=1. */
        g_mock_tx_ack_rc = 0;
        mc_wifi_rt_poll(t + 200u);
        CHECK_EQ(g_ack_waits, 2u, "PS: one wait per accepted PM=1 attempt");
        CHECK_EQ(g_hal_tx_qn, 3u, "PS: compensate once after both ACKs lost");
        CHECK_EQ(rd_le16(g_hal_tx_q[0]), 0x1148u, "PS: enter buffering");
        CHECK_EQ(rd_le16(g_hal_tx_q[1]), 0x1148u, "PS: retry sleep at basic rate");
        CHECK_EQ(rd_le16(g_hal_tx_q[2]), 0x0148u, "PS: cancel buffering");
        mc_wifi_rt_poll(t + 350u);
        CHECK_EQ(g_ack_waits, 2u, "PS: hold awake after ambiguous ACK");
        CHECK_EQ(g_mock_rf_sleep_cnt, 0u, "PS: Null(PM=1) NACK aborts rf_sleep");
        CHECK_EQ(mc_wifi_rt_is_awake(), 1u, "PS: stays awake after Null(PM=1) NACK");

        /* ACK on Null(PM=1) enters sleep cleanly after hold expires */
        g_mock_tx_ack_rc = 1;
        t += 450u;
        mc_wifi_rt_poll(t);
        CHECK_EQ(g_mock_rf_sleep_cnt, 1u, "PS: Null(PM=1) ACK enters rf_sleep");
        CHECK_EQ(mc_wifi_rt_is_awake(), 0u, "PS: asleep after rf_sleep");

        /* Wake on listen_only after 300ms -> MUST stay awake >= 110ms (covers 102.4ms beacon!) */
        t += 300u;
        mc_wifi_rt_poll(t);
        CHECK_EQ(g_mock_rf_wake_cnt, 1u, "PS: listen_only woke radio at +300ms");
        CHECK_EQ(mc_wifi_rt_is_awake(), 1u, "PS: awake after listen_only");
        mc_wifi_rt_poll(t + 50u);
        mc_wifi_rt_poll(t + 100u);
        CHECK_EQ(g_mock_rf_sleep_cnt, 1u, "PS: listen_only stays awake >= 100ms");
        t += 120u;
        mc_wifi_rt_poll(t);
        CHECK_EQ(g_mock_rf_sleep_cnt, 2u, "PS: sleeps after >= 115ms listen_only window");

        /* Wake on listen_only and receive WPA2 Group Key M1 (ev==3) -> MUST extend awake grace >= 500ms! */
        t += 300u;
        mc_wifi_rt_poll(t);
        CHECK_EQ(g_mock_rf_wake_cnt, 2u, "PS: 2nd listen_only wake");

        /* Build valid CCMP-encrypted Group Key M1 (TID=0, PN=1) */
        u8 new_gtk[16], kde[24], gm1_llc[8 + 99 + 32], gm1_frm[256];
        for (u32 i = 0; i < 16u; i++) new_gtk[i] = (u8)(0xE0u + i);
        memset(kde, 0, sizeof(kde));
        kde[0] = 0xDDu; kde[1] = 22u; kde[2] = 0x00u; kde[3] = 0x0Fu; kde[4] = 0xACu; kde[5] = 0x01u; kde[6] = 0x02u;
        memcpy(kde + 8u, new_gtk, 16u);
        memset(gm1_llc, 0, sizeof(gm1_llc));
        const u8 llc_ep[8] = { 0xAA,0xAA,0x03,0x00,0x00,0x00,0x88,0x8E };
        memcpy(gm1_llc, llc_ep, 8);
        u8 *ep = gm1_llc + 8u;
        ep[0] = 2u; ep[1] = 3u; ep[2] = 0u; ep[3] = 127u; ep[4] = 2u;
        ep[5] = 0x13u; ep[6] = 0x82u; ep[8] = 16u; ep[16] = 9u; ep[98] = 32u;
        mc_aes_key_wrap(ap_mac_st + WIFI_OFF_PTK + 16u, kde, 3u, ep + 99u);
        u8 mic20[20];
        mc_hmac_sha1(ap_mac_st + WIFI_OFF_PTK, 16u, ep, 99u + 32u, mic20);
        memcpy(ep + 81u, mic20, 16u);
        memset(gm1_frm, 0, sizeof(gm1_frm));
        gm1_frm[0] = (u8)WLAN_FC_TYPE_DATA; gm1_frm[1] = (u8)(WLAN_FC1_FROMDS | WLAN_FC1_PROTECTED);
        memcpy(gm1_frm + 4, sta_mac, 6); memcpy(gm1_frm + 10, ap_mac, 6); memcpy(gm1_frm + 16, ap_mac, 6);
        u8 pn1[6] = { 1, 0, 0, 0, 0, 0 };
        u32 gm1_len = 24u + mc_ccmp_encrypt(ap_mac_st + WIFI_OFF_PTK + 32u, gm1_frm, pn1,
                                            gm1_llc, sizeof(gm1_llc), gm1_frm + 24u);
        g_hal_rx_len = gm1_len;
        memcpy(g_hal_rx_buf, gm1_frm, gm1_len);
        mc_wifi_rt_poll(t + 10u);
        CHECK_MEM(g_wifi_mac + WIFI_OFF_GTK, new_gtk, 16u, "PS: GTK rekey installed during listen_only");
        g_hal_rx_len = 0;
        mc_wifi_rt_poll(t + 300u);
        CHECK_EQ(g_mock_rf_sleep_cnt, 2u, "PS: ev==3 GTK rekey holds awake >= 500ms");
        mc_wifi_rt_poll(t + 550u);
        CHECK_EQ(g_mock_rf_sleep_cnt, 3u, "PS: sleeps cleanly after GTK rekey grace");

        /* Beacon TIM IE with our AID bit set while awake -> re-sends Null(PM=0) and extends hold */
        t += 850u;
        mc_wifi_rt_poll(t); /* wake */
        CHECK_EQ(g_mock_rf_wake_cnt, 3u, "PS: 3rd wake for TIM test");
        u16 aid = rd_le16(g_wifi_mac + 6u);
        if (aid == 0u) { aid = 1u; wr_le16(g_wifi_mac + 6u, aid); }
        u8 tim_bcn[96];
        memset(tim_bcn, 0, sizeof(tim_bcn));
        tim_bcn[0] = (u8)WLAN_SUB_BEACON;
        memset(tim_bcn + 4u, 0xFF, 6u);
        memcpy(tim_bcn + 10u, ap_mac, 6u);
        memcpy(tim_bcn + 16u, ap_mac, 6u);
        u32 bo = 36u;
        tim_bcn[bo++] = 0u; tim_bcn[bo++] = 4u; memcpy(tim_bcn + bo, "PsAP", 4u); bo += 4u;
        tim_bcn[bo++] = 5u; tim_bcn[bo++] = 4u; /* Tag 5 = TIM, len 4 */
        tim_bcn[bo++] = 0u; tim_bcn[bo++] = 1u; /* DTIM count=0, period=1 */
        tim_bcn[bo++] = 0u;                     /* Bitmap Control: offset=0 */
        tim_bcn[bo++] = (u8)(1u << (aid & 7u)); /* AID bit set */
        g_hal_tx_qn = 0u;
        memcpy(g_hal_rx_buf, tim_bcn, bo); g_hal_rx_len = bo;
        mc_wifi_rt_poll(t + 90u);
        CHECK(g_hal_tx_qn >= 1u && g_hal_tx_q[0][0] == 0x48u && g_hal_tx_q[0][1] == 0x01u,
              "PS: Beacon TIM AID bit triggers Null(PM=0)");
        g_hal_rx_len = 0u;
        mc_wifi_rt_poll(t + 220u);
        CHECK_EQ(g_mock_rf_sleep_cnt, 3u, "PS: Beacon TIM holds awake >= 200ms");
        mc_wifi_rt_poll(t + 320u);
        CHECK_EQ(g_mock_rf_sleep_cnt, 4u, "PS: sleeps cleanly after TIM hold expires");

        /* M17: Unconfirmed Null(PM=0) on wrt_ps_wake arms sticky pm0_pend retry,
         * inhibits re-sleep until AP ACKs, then clears cleanly and resumes sleep. */
        g_mock_tx_ack_rc = 0;
        g_hal_tx_qn = 0u;
        t += 650u;
        mc_wifi_rt_poll(t); /* wake after >300ms sleep; 3x Null(PM=0) all unacked -> pm0_pend=1 */
        CHECK_EQ(mc_wifi_rt_is_awake(), 1u, "M17: awake after unacked wake Null(PM=0)");
        CHECK(g_hal_tx_qn >= 1u && rd_le16(g_hal_tx_q[0]) == 0x0148u, "M17: sent wake Null(PM=0)");
        g_hal_tx_qn = 0u;
        mc_wifi_rt_poll(t + 150u); /* < 200ms retry interval, pm0_pend blocks re-sleep */
        CHECK_EQ(g_mock_rf_sleep_cnt, 4u, "M17: pm0_pend inhibits re-sleep");
        mc_wifi_rt_poll(t + 250u); /* >= 200ms -> retries Null(PM=0), still unacked -> stays awake */
        CHECK(g_hal_tx_qn >= 1u && rd_le16(g_hal_tx_q[0]) == 0x0148u, "M17: retried Null(PM=0) at +200ms");
        CHECK_EQ(g_mock_rf_sleep_cnt, 4u, "M17: still inhibits sleep while unacked");
        g_mock_tx_ack_rc = 1;
        g_hal_tx_qn = 0u;
        mc_wifi_rt_poll(t + 500u); /* >= 200ms -> Null(PM=0) ACKed -> clears pm0_pend & enters sleep */
        CHECK_EQ(g_mock_rf_sleep_cnt, 5u, "M17: pm0_pend cleared on ACK & resumes sleep");

        /* M17: Beacon TIM self-heal works even with PS disabled (ps=0), and under
         * active BLE sends a single rate-limited Null(PM=0) without 2-frame flood. */
        mc_wifi_rt_set_ps(0u, t + 600u);
        g_hal_tx_qn = 0u;
        memcpy(g_hal_rx_buf, tim_bcn, bo); g_hal_rx_len = bo;
        mc_wifi_rt_poll(t + 650u);
        CHECK(g_hal_tx_qn >= 1u && rd_le16(g_hal_tx_q[0]) == 0x0148u,
              "M17: Beacon TIM self-heal fires even with PS disabled");
        g_s3_ble_running = 1u;
        g_mock_tx_ack_rc = 0;
        g_hal_tx_qn = 0u;
        memcpy(g_hal_rx_buf, tim_bcn, bo); g_hal_rx_len = bo;
        mc_wifi_rt_poll(t + 900u);
        CHECK_EQ(g_hal_tx_qn, 1u, "M17: BLE TIM sends single Null(PM=0) (no 2-frame flood)");
        CHECK_EQ(rd_le16(g_hal_tx_q[0]), 0x0148u, "M17: BLE TIM frame is Null(PM=0)");
        g_hal_tx_qn = 0u;
        memcpy(g_hal_rx_buf, tim_bcn, bo); g_hal_rx_len = bo;
        mc_wifi_rt_poll(t + 950u); /* +50ms < 150ms rate limit */
        CHECK_EQ(g_hal_tx_qn, 0u, "M17: BLE TIM Null(PM=0) rate-limited within 150ms");
        memcpy(g_hal_rx_buf, tim_bcn, bo); g_hal_rx_len = bo;
        mc_wifi_rt_poll(t + 1060u); /* +160ms >= 150ms */
        CHECK_EQ(g_hal_tx_qn, 1u, "M17: BLE TIM Null(PM=0) allowed after 150ms");
        g_s3_ble_running = 0u;
        g_mock_tx_ack_rc = 1;

        g_rptr_mqtt_brokers = 0x08u;
        t_pass("Modem-Sleep: Null(PM=1) ACK Abort + >=110ms Listen Window + GTK Rekey + TIM Grace + M17");
    }

    /* D. DHCP Option 51 T1/T2 renewal + OFFER ignore in BOUND + DHCP_NAK + On-Subnet ARP filter */
    {
        static u8 d_cli[NET_STATE_SIZE] ALIGN4;
        static u8 d_srv[NET_STATE_SIZE] ALIGN4;
        mc_net_init(d_cli, sta_mac, 0u);
        mc_net_init(d_srv, ap_mac, 1u);
        u32 xid = rd_le32(d_cli + NET_OFF_DHCP_XID);

        /* Build DHCP OFFER + ACK with Option 51 = 120s (0x00000078) */
        u8 dpkt[280];
        memset(dpkt, 0, sizeof(dpkt));
        dpkt[0] = 2u; dpkt[1] = 1u; dpkt[2] = 6u;
        wr_le32(dpkt + 4, xid);
        wr_le32(dpkt + 16, 0xA8370A0Au); /* 10.10.55.168 */
        memcpy(dpkt + 28, sta_mac, 6);
        dpkt[236] = 0x63; dpkt[237] = 0x82; dpkt[238] = 0x53; dpkt[239] = 0x63;
        dpkt[240] = 53; dpkt[241] = 1; dpkt[242] = DHCP_MSG_OFFER;
        dpkt[243] = 54; dpkt[244] = 4; wr_le32(dpkt + 245, 0x01370A0Au); /* srv 10.10.55.1 */
        dpkt[249] = 51; dpkt[250] = 4; dpkt[251] = 0; dpkt[252] = 0; dpkt[253] = 0; dpkt[254] = 120;
        dpkt[255] = 1;  dpkt[256] = 4; wr_le32(dpkt + 257, 0x00FFFFFFu);
        dpkt[261] = 3;  dpkt[262] = 4; wr_le32(dpkt + 263, 0x01370A0Au);
        dpkt[267] = 6;  dpkt[268] = 4; wr_le32(dpkt + 269, 0x01370A0Au);
        dpkt[273] = 255;

        u32 tx_l = 0, app_l = 0, app_sk = 0;
        u32 el = mc_net_build_udp(d_srv, sta_mac, 0xFFFFFFFFu, UDP_PORT_DHCP_SRV, UDP_PORT_DHCP_CLI,
                                  dpkt, sizeof(dpkt), eth_tmp);
        CHECK_EQ((u32)mc_net_rx_eth(d_cli, eth_tmp, el, 1000u, eth_rep, &tx_l, app_in, &app_l, &app_sk), 3u,
                 "DHCP: OFFER accepted in DISCOVER");
        CHECK_EQ(d_cli[NET_OFF_DHCP_STATE], (u32)DHCP_ST_REQUEST, "DHCP: state -> REQUEST");

        dpkt[242] = DHCP_MSG_ACK;
        el = mc_net_build_udp(d_srv, sta_mac, 0xFFFFFFFFu, UDP_PORT_DHCP_SRV, UDP_PORT_DHCP_CLI,
                              dpkt, sizeof(dpkt), eth_tmp);
        CHECK_EQ((u32)mc_net_rx_eth(d_cli, eth_tmp, el, 2000u, eth_rep, &tx_l, app_in, &app_l, &app_sk), 3u,
                 "DHCP: ACK accepted in REQUEST");
        CHECK_EQ(d_cli[NET_OFF_DHCP_STATE], (u32)DHCP_ST_BOUND, "DHCP: state -> BOUND");
        CHECK_EQ(rd_le32(d_cli + NET_OFF_IP), 0xA8370A0Au, "DHCP: IP bound");

        /* Rogue/late OFFER while BOUND MUST be ignored without overwriting gw/mask/state! */
        dpkt[242] = DHCP_MSG_OFFER;
        wr_le32(dpkt + 263, 0x66666666u); /* bogus gw */
        el = mc_net_build_udp(d_srv, sta_mac, 0xFFFFFFFFu, UDP_PORT_DHCP_SRV, UDP_PORT_DHCP_CLI,
                              dpkt, sizeof(dpkt), eth_tmp);
        CHECK_EQ((u32)mc_net_rx_eth(d_cli, eth_tmp, el, 3000u, eth_rep, &tx_l, app_in, &app_l, &app_sk), 0u,
                 "DHCP: OFFER ignored when BOUND");
        CHECK_EQ(d_cli[NET_OFF_DHCP_STATE], (u32)DHCP_ST_BOUND, "DHCP: stays BOUND after late OFFER");
        CHECK_EQ(rd_le32(d_cli + NET_OFF_GW), 0x01370A0Au, "DHCP: GW untouched by late OFFER");

        /* Verify T1 lease renewal in wifi_runtime.c (at 50% of 120s = 60s) sends ciaddr REQUEST */
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"DhcpAP", 6, (const u8 *)"", 0), 0u, "DHCP-RT: start");
        memcpy(g_wifi_net, d_cli, NET_STATE_SIZE);
        g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
        g_wifi_mac[WIFI_OFF_FLAGS] = 0u;
        memcpy(g_wifi_mac + WIFI_OFF_BSSID, ap_mac, 6);
        mc_net_arp_update(g_wifi_net, 0x01370A0Au, ap_mac);
        wr_le32(g_wifi_net + NET_OFF_SNTP_EPOCH, 1750000100u);
        wr_le32(g_wifi_net + NET_OFF_DNS_RESULT, 0x01370A0Au);
        g_rptr_mqtt_brokers = 0x00u;
        mc_wifi_init(ap_mac_st, ap_mac, WIFI_MODE_AP, (const u8 *)"DhcpAP", 6, (const u8 *)"", 0);
        ap_mac_st[WIFI_OFF_FLAGS] = 0u;
        memcpy(ap_mac_st + WIFI_OFF_PEER_MAC, sta_mac, 6);

        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(62500u); /* 62500 - 2000 = 60500 >= T1 (60000ms) */
        CHECK(g_hal_tx_qn >= 1u, "DHCP T1: sent renewal REQUEST at 50% lease");
        i32 rel = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        CHECK(rel >= 42 + 244 && eth_tmp[23] == 17u && eth_tmp[37] == 67u, "DHCP T1: UDP port 67");
        CHECK_EQ(rd_le32(eth_tmp + 42 + 12), 0xA8370A0Au, "DHCP T1: ciaddr == current IP");

        /* Feed DHCP_NAK during renew -> drops IP & returns to DISCOVER */
        dpkt[242] = 6u; /* DHCP_MSG_NAK */
        el = mc_net_build_udp(d_srv, sta_mac, 0xFFFFFFFFu, UDP_PORT_DHCP_SRV, UDP_PORT_DHCP_CLI,
                              dpkt, sizeof(dpkt), eth_tmp);
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_tmp, el, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(62600u);
        CHECK_EQ(g_wifi_net[NET_OFF_DHCP_STATE], (u32)DHCP_ST_DISCOVER, "DHCP NAK resets to DISCOVER");
        CHECK_EQ(mc_wifi_rt_get_ip(), 0u, "DHCP NAK clears IP -> 0");

        /* On-subnet ARP learning filter: remote Internet IP must NOT pollute ARP table */
        const u8 rtr_mac[6] = { 0xDE,0xAD,0xBE,0xEF,0x00,0x01 };
        const u8 lan_mac[6] = { 0xDE,0xAD,0xBE,0xEF,0x00,0x02 };
        u8 dummy = 0x42u;
        wr_le32(d_srv + NET_OFF_IP, 0x1E140AB9u); /* 185.10.20.30 (off-subnet) */
        memcpy(d_srv + NET_OFF_MAC, rtr_mac, 6);
        el = mc_net_build_udp(d_srv, sta_mac, 0xA8370A0Au, 1883u, 50000u, &dummy, 1u, eth_tmp);
        mc_net_rx_eth(d_cli, eth_tmp, el, 4000u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK(mc_net_arp_lookup(d_cli, 0x1E140AB9u) == 0, "ARP: off-subnet remote IP not cached");

        wr_le32(d_srv + NET_OFF_IP, 0x63370A0Au); /* 10.10.55.99 (same subnet) */
        memcpy(d_srv + NET_OFF_MAC, lan_mac, 6);
        el = mc_net_build_udp(d_srv, sta_mac, 0xA8370A0Au, 12345u, 50000u, &dummy, 1u, eth_tmp);
        mc_net_rx_eth(d_cli, eth_tmp, el, 4100u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        const u8 *found_mac = mc_net_arp_lookup(d_cli, 0x63370A0Au);
        CHECK(found_mac != 0 && memcmp(found_mac, lan_mac, 6) == 0, "ARP: same-subnet LAN peer cached");
        /* An announcement to others may not replace the address, only make us ask again */
        u8 ann[42];
        const u8 other_mac[6] = { 0x02,0xEE,0xEE,0xEE,0xEE,0x01 };
        memset(ann, 0, sizeof(ann));
        memset(ann, 0xFF, 6); memcpy(ann + 6, other_mac, 6); ann[12] = 0x08; ann[13] = 0x06;
        ann[21] = 1u; memcpy(ann + 22, other_mac, 6);
        wr_le32(ann + 28, 0x63370A0Au); wr_le32(ann + 38, 0x63370A0Au);
        CHECK(mc_net_arp_lookup(d_cli, 0x63370A0Au) != 0, "ARP: entry known before the announcement");
        mc_net_rx_eth(d_cli, ann, sizeof(ann), 4200u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK(mc_net_arp_lookup(d_cli, 0x63370A0Au) == 0, "ARP: changed host is asked again");
        t_pass("DHCP Option 51 T1 Renew + Late OFFER Guard + NAK + On-Subnet ARP Filter");
    }

    /* E. TCP mc_tcp_tick timeout sweep (SYN_RCVD, FIN_WAIT1, idle :5000) + HTTP_OTA SYN_RCVD recovery */
    {
        static u8 t_srv[NET_STATE_SIZE] ALIGN4;
        static u8 t_cli[NET_STATE_SIZE] ALIGN4;
        mc_net_init(t_srv, ap_mac, 1u);
        mc_net_init(t_cli, sta_mac, 0u);
        wr_le32(t_cli + NET_OFF_IP, 0x0204A8C0u);
        mc_net_arp_update(t_srv, 0x0204A8C0u, sta_mac);
        mc_net_arp_update(t_cli, 0x0104A8C0u, ap_mac);

        i32 l5000 = mc_tcp_listen(t_srv, TCP_PORT_COMPANION, TCP_ROLE_COMPANION);
        i32 l80   = mc_tcp_listen(t_srv, TCP_PORT_HTTP, TCP_ROLE_HTTP_OTA);
        u32 tx_l = 0, app_l = 0, app_sk = 0;

        /* Half-open SYN to :5000 -> SYN_RCVD -> reaped back to LISTEN after 5s */
        i32 c1 = mc_tcp_connect(t_cli, 0x0104A8C0u, TCP_PORT_COMPANION, TCP_ROLE_COMPANION, eth_tmp, &tx_l);
        CHECK(c1 >= 0, "TCP tick: c1 SYN built");
        mc_net_rx_eth(t_srv, eth_tmp, tx_l, 1000u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK_EQ(t_srv[NET_OFF_SOCKS + (u32)l5000 * TCPSOCK_SIZE + TCP_OFF_STATE], (u32)TCP_ST_SYN_RCVD,
                 "TCP tick: :5000 in SYN_RCVD");
        mc_tcp_tick(t_srv, 5000u, 60000u, eth_rep);
        CHECK_EQ(t_srv[NET_OFF_SOCKS + (u32)l5000 * TCPSOCK_SIZE + TCP_OFF_STATE], (u32)TCP_ST_SYN_RCVD,
                 "TCP tick: :5000 still SYN_RCVD at 4s");
        mc_tcp_tick(t_srv, 6500u, 60000u, eth_rep);
        CHECK_EQ(t_srv[NET_OFF_SOCKS + (u32)l5000 * TCPSOCK_SIZE + TCP_OFF_STATE], (u32)TCP_ST_LISTEN,
                 "TCP tick: :5000 reaped to LISTEN after 5s");

        /* Half-open SYN to :80 (HTTP_OTA) recovers immediately on new SYN from another peer port */
        i32 c2 = mc_tcp_connect(t_cli, 0x0104A8C0u, TCP_PORT_HTTP, TCP_ROLE_HTTP_OTA, eth_tmp, &tx_l);
        CHECK(c2 >= 0, "TCP tick: c2 SYN built");
        mc_net_rx_eth(t_srv, eth_tmp, tx_l, 7000u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK_EQ(t_srv[NET_OFF_SOCKS + (u32)l80 * TCPSOCK_SIZE + TCP_OFF_STATE], (u32)TCP_ST_SYN_RCVD,
                 "TCP tick: :80 in SYN_RCVD");
        i32 c3 = mc_tcp_connect(t_cli, 0x0104A8C0u, TCP_PORT_HTTP, TCP_ROLE_HTTP_OTA, eth_tmp, &tx_l);
        CHECK(c3 >= 0, "TCP tick: c3 new SYN built");
        tx_l = 0;
        mc_net_rx_eth(t_srv, eth_tmp, 58u, 7100u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK_EQ(tx_l, 58u, "TCP tick: HTTP_OTA recovered from SYN_RCVD with fresh SYN|ACK");

        /* Stuck FIN_WAIT1 on client socket reaped to CLOSED after 5s */
        t_cli[NET_OFF_SOCKS + (u32)c1 * TCPSOCK_SIZE + TCP_OFF_STATE] = TCP_ST_ESTABLISHED;
        mc_tcp_close(t_cli, (u32)c1, eth_tmp);
        CHECK_EQ(t_cli[NET_OFF_SOCKS + (u32)c1 * TCPSOCK_SIZE + TCP_OFF_STATE], (u32)TCP_ST_FIN_WAIT1,
                 "TCP tick: c1 in FIN_WAIT1");
        mc_tcp_tick(t_cli, 10000u, 60000u, eth_rep); /* stamps timer_ms = 10000 */
        mc_tcp_tick(t_cli, 15500u, 60000u, eth_rep); /* +5.5s -> reaps */
        CHECK_EQ(t_cli[NET_OFF_SOCKS + (u32)c1 * TCPSOCK_SIZE + TCP_OFF_STATE], (u32)TCP_ST_CLOSED,
                 "TCP tick: FIN_WAIT1 reaped to CLOSED after 5s");
        /* M30: an abandoned upload gives port 80 back; a live :5000 session is not cut by others */
        u8 *s80 = t_srv + NET_OFF_SOCKS + (u32)l80 * TCPSOCK_SIZE;
        u8 *s50 = t_srv + NET_OFF_SOCKS + (u32)l5000 * TCPSOCK_SIZE;
        s80[TCP_OFF_STATE] = TCP_ST_ESTABLISHED; wr_le32(s80 + 24u, 20000u);
        mc_tcp_tick(t_srv, 79000u, 60000u, eth_rep);
        CHECK_EQ(s80[TCP_OFF_STATE], (u32)TCP_ST_ESTABLISHED, "M30: active upload kept at 59 s");
        mc_tcp_tick(t_srv, 80000u, 60000u, eth_rep);
        CHECK_EQ(s80[TCP_OFF_STATE], (u32)TCP_ST_LISTEN, "M30: abandoned upload reaped after 60 s");
        s50[TCP_OFF_STATE] = TCP_ST_ESTABLISHED; wr_le32(s50 + 24u, 100000u);
        wr_le32(s50 + 8u, 0x0904A8C0u); s50[4] = 0x34u; s50[5] = 0x12u; /* session of 192.168.4.9 */
        i32 c5 = mc_tcp_connect(t_cli, 0x0104A8C0u, TCP_PORT_COMPANION, TCP_ROLE_COMPANION, eth_tmp, &tx_l);
        CHECK(c5 >= 0, "M30: SYN from another host built");
        tx_l = 0;
        mc_net_rx_eth(t_srv, eth_tmp, 58u, 105000u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK_EQ(s50[TCP_OFF_STATE], (u32)TCP_ST_ESTABLISHED, "M30: live session survives a foreign SYN");
        CHECK_EQ(tx_l, 0u, "M30: foreign SYN not answered");
        mc_net_rx_eth(t_srv, eth_tmp, 58u, 116000u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK_EQ(s50[TCP_OFF_STATE], (u32)TCP_ST_SYN_RCVD, "M30: silent session can be taken over");
        t_pass("TCP mc_tcp_tick Timeout Sweep (SYN_RCVD + FIN_WAIT1) + HTTP_OTA SYN_RCVD Recovery");
    }

    /* F. MQTT st=2 CONNECT TCP ARQ Retransmit + CONNACK Refusal Exponential Backoff (10s -> 20s) */
    {
        static u8 mq_node[NODE_STRUCT_SIZE] ALIGN4;
        memset(mq_node, 0, sizeof(mq_node));
        u8 seed[32];
        memset(seed, 0x77, 32);
        mc_ed25519_from_seed(seed, mq_node + NODE_OFF_PRV_KEY, mq_node + NODE_OFF_PUB_KEY);
        wr_le32(mq_node + NODE_OFF_RTC_SEC, 1750000100u);

        g_rptr_mqtt_brokers = 0x08u; /* ommesh only */
        g_rptr_wifi_ps = 0u;
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"MqAP", 4, (const u8 *)"", 0), 0u, "MQTT-ARQ: start");
        g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
        g_wifi_mac[WIFI_OFF_FLAGS] = 0u;
        memcpy(g_wifi_mac + WIFI_OFF_BSSID, ap_mac, 6);
        g_wifi_net[NET_OFF_DHCP_STATE] = DHCP_ST_BOUND;
        wr_le32(g_wifi_net + NET_OFF_IP, 0x0204A8C0u);
        wr_le32(g_wifi_net + NET_OFF_MASK, 0x00FFFFFFu);
        wr_le32(g_wifi_net + NET_OFF_GW, 0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_DNS_RESULT, 0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_SNTP_EPOCH, 1750000100u);
        mc_net_arp_update(g_wifi_net, 0x0104A8C0u, ap_mac);
        mc_wifi_rt_set_node(mq_node);

        mc_wifi_init(ap_mac_st, ap_mac, WIFI_MODE_AP, (const u8 *)"MqAP", 4, (const u8 *)"", 0);
        ap_mac_st[WIFI_OFF_FLAGS] = 0u;
        memcpy(ap_mac_st + WIFI_OFF_PEER_MAC, sta_mac, 6);
        mc_net_init(ap_net, ap_mac, 1u);
        mc_net_arp_update(ap_net, 0x0204A8C0u, sta_mac);
        i32 bsk = mc_tcp_listen(ap_net, TCP_PORT_MQTT, TCP_ROLE_MQTT1);
        CHECK(bsk >= 0, "MQTT-ARQ: broker listen");

        /* Establish TCP */
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(1000u);
        i32 el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        u32 tx_l = 0, app_l = 0, app_sk = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 1005u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(1010u);
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 1015u, eth_rep, &tx_l, app_in, &app_l, &app_sk);

        /* Poll -> sends 1st MQTT CONNECT (simulate lost in air: do NOT feed to broker) */
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(1020u);
        CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(1u), 2u, "MQTT-ARQ: entered st=2");
        CHECK_EQ(g_hal_tx_qn, 1u, "MQTT-ARQ: sent initial CONNECT");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        u32 seq1 = ((u32)eth_tmp[38] << 24) | ((u32)eth_tmp[39] << 16) | ((u32)eth_tmp[40] << 8) | eth_tmp[41];

        /* +1100ms with no TCP ACK -> st=2 MUST retransmit CONNECT with exact same TCP SEQ! */
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(2120u);
        CHECK_EQ(g_hal_tx_qn, 1u, "MQTT-ARQ: st=2 retransmitted unacked CONNECT");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        u32 seq2 = ((u32)eth_tmp[38] << 24) | ((u32)eth_tmp[39] << 16) | ((u32)eth_tmp[40] << 8) | eth_tmp[41];
        CHECK_EQ(seq2, seq1, "MQTT-ARQ: CONNECT retransmit kept exact TCP SEQ");
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2125u, eth_rep, &tx_l, app_in, &app_l, &app_sk);

        /* Broker refuses CONNACK (0x05 = Not Authorized) -> 1st failure backoff = 10s */
        const u8 ca_refuse[4] = { 0x20, 0x02, 0x00, 0x05 };
        u32 rseg = mc_tcp_send(ap_net, (u32)bsk, ca_refuse, 4, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, rseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(2200u);
        CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(1u), 0u, "MQTT-ARQ: CONNACK refuse drops to st=0");

        /* Re-arm broker listener; verify 1st backoff = 10s, then 2nd refusal -> 20s backoff! */
        mc_net_init(ap_net, ap_mac, 1u);
        mc_net_arp_update(ap_net, 0x0204A8C0u, sta_mac);
        bsk = mc_tcp_listen(ap_net, TCP_PORT_MQTT, TCP_ROLE_MQTT1);
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(12300u); /* +10.1s -> dials 2nd attempt */
        CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(1u), 1u, "MQTT-ARQ: redials after 10s 1st backoff");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 12305u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(12310u);
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 12315u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(12320u); /* sends 2nd CONNECT */
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 12325u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        rseg = mc_tcp_send(ap_net, (u32)bsk, ca_refuse, 4, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, rseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(12400u); /* 2nd refusal -> fails=2 -> backoff=20s! */
        CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(1u), 0u, "MQTT-ARQ: 2nd refuse drops to st=0");

        /* Keep Wi-Fi AP link alive during backoff test; at +15s (27400u) MUST still be backing off (20s); at +21s (33400u) redials! */
        {
            const u8 ka_b = 0u;
            u32 ka_l = mc_net_build_udp(ap_net, sta_mac, 0x0204A8C0u, 19999u, 19998u, &ka_b, 1u, eth_rep);
            g_hal_tx_qn = 0;
            g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, ka_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            mc_wifi_rt_poll(20000u);
            g_hal_tx_qn = 0;
            g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, ka_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            mc_wifi_rt_poll(27400u);
            CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(1u), 0u, "MQTT-ARQ: honors 20s 2nd exponential backoff");
            g_hal_tx_qn = 0; g_hal_rx_len = 0;
            mc_wifi_rt_poll(33400u);
            CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(1u), 1u, "MQTT-ARQ: redials after 20s backoff");
            /* Stale caller timestamp (-5ms, e.g. burst loop after wrt_ps_wake) must NOT underflow 65s timeout */
            g_hal_tx_qn = 0; g_hal_rx_len = 0;
            mc_wifi_rt_poll(33395u);
            CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(1u), 1u, "MQTT-ARQ: stale -5ms now_ms clamped safely");
        }

        mc_wifi_rt_stop();
        t_pass("MQTT st=2 CONNECT TCP ARQ + CONNACK Refusal Exponential Backoff (10s -> 20s)");
    }

    /* 16. Custom time.server (IPv4:port + DNS + cache) & SNTP HTTP fallback take-guard */
    {
        static u8 ap_mac_st[WIFI_STATE_SIZE] ALIGN4;
        static u8 ap_net[NET_STATE_SIZE] ALIGN4;
        static u8 eth_tmp[1536] ALIGN4;
        static u8 eth_rep[1536] ALIGN4;
        static u8 app_in[512] ALIGN4;
        static u8 tf_node[NODE_STRUCT_SIZE] ALIGN4;
        const u8 ap_mac[6]  = { 0x02,0xAA,0xBB,0xCC,0xDD,0x66 };
        const u8 sta_mac[6] = { 0x02,0x50,0x4B,0x49,0x4F,0x01 };
        const u8 nonce_a[8] = { 0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88 };
        u8 out_n[8], out_t[85], tok_exp[85];
        for (u32 i = 0u; i < 85u; i++) tok_exp[i] = (u8)(0x30u + i);

        memset(tf_node, 0, sizeof(tf_node));
        g_hal_tx_qn = 0; g_hal_tx_len = 0; g_hal_rx_len = 0;
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"TfAP", 4, (const u8 *)"", 0), 0u, "TF-Custom: start STA");
        g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
        g_wifi_mac[WIFI_OFF_FLAGS] = 0u;
        memcpy(g_wifi_mac + WIFI_OFF_BSSID, ap_mac, 6);
        g_wifi_net[NET_OFF_DHCP_STATE] = DHCP_ST_BOUND;
        wr_le32(g_wifi_net + NET_OFF_IP, 0x0204A8C0u);
        wr_le32(g_wifi_net + NET_OFF_MASK, 0x00FFFFFFu);
        wr_le32(g_wifi_net + NET_OFF_GW, 0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_DNS, 0x0104A8C0u);
        /* nw.ommesh.ru is at 1.2.3.4 (0x04030201); mock custom server listens on 192.168.4.1:8080 */
        wr_le32(g_wifi_net + NET_OFF_DNS_RESULT, 0x04030201u);
        wr_le32(g_wifi_net + NET_OFF_SNTP_EPOCH, 1750000200u);
        mc_net_arp_update(g_wifi_net, 0x0104A8C0u, ap_mac);
        mc_wifi_rt_set_node(tf_node);

        mc_wifi_init(ap_mac_st, ap_mac, WIFI_MODE_AP, (const u8 *)"TfAP", 4, (const u8 *)"", 0);
        ap_mac_st[WIFI_OFF_FLAGS] = 0u;
        memcpy(ap_mac_st + WIFI_OFF_PEER_MAC, sta_mac, 6);
        mc_net_init(ap_net, ap_mac, 1u);
        mc_net_arp_update(ap_net, 0x0204A8C0u, sta_mac);
        i32 srv_sk = mc_tcp_listen(ap_net, 8080u, TCP_ROLE_HTTP_OTA);
        CHECK(srv_sk >= 0, "TF-Custom: mock HTTP server listen :8080");

        /* A. Reject https:// */
        CHECK_EQ(mc_wifi_rt_timefetch_start(nonce_a, "https://time.custom.local"), 0u, "TF-Custom: rejects https://");

        /* B. Custom IPv4 literal + port (192.168.4.1:8080) connects to 192.168.4.1, NOT 1.2.3.4 */
        CHECK_EQ(mc_wifi_rt_timefetch_start(nonce_a, "192.168.4.1:8080"), 1u, "TF-Custom: IPv4:port start");
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(1000u);
        CHECK_EQ(g_hal_tx_qn, 1u, "TF-Custom: IPv4 sent SYN");
        i32 el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        CHECK_EQ(rd_le32(eth_tmp + 30u), 0x0104A8C0u, "TF-Custom: IPv4 SYN dst == 192.168.4.1");
        u32 tx_l = 0, app_l = 0, app_sk = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 1005u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(1010u);
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 1015u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(1020u);
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 1025u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK(t_strfind((const char *)app_in, app_l, "Host: 192.168.4.1\r\n") > 0, "TF-Custom: IPv4 Host header");
        u8 http_buf[160];
        const char *hdr = "HTTP/1.0 200 OK\r\nContent-Length: 85\r\n\r\n";
        u32 hlen = (u32)strlen(hdr);
        memcpy(http_buf, hdr, hlen);
        memcpy(http_buf + hlen, tok_exp, 85u);
        u32 rseg = mc_tcp_send(ap_net, (u32)srv_sk, http_buf, hlen + 85u, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, rseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(1030u);
        CHECK_EQ((u32)mc_wifi_rt_timefetch_take(out_n, out_t), 1u, "TF-Custom: IPv4 take == 1");
        CHECK_MEM(out_t, tok_exp, 85u, "TF-Custom: IPv4 token exact");
        CHECK_EQ(rd_le32(g_wifi_net + NET_OFF_DNS_RESULT), 0x04030201u, "TF-Custom: nw.ommesh.ru IP untouched");

        /* C. Custom hostname (time.custom.local:8080) -> DNS lookup + restore nw.ommesh.ru + TCP + cache */
        mc_net_init(ap_net, ap_mac, 1u);
        mc_net_arp_update(ap_net, 0x0204A8C0u, sta_mac);
        srv_sk = mc_tcp_listen(ap_net, 8080u, TCP_ROLE_HTTP_OTA);
        CHECK(srv_sk >= 0, "TF-Custom: relisten :8080 for DNS test");

        CHECK_EQ(mc_wifi_rt_timefetch_start(nonce_a, "time.custom.local:8080"), 1u, "TF-Custom: custom host start");
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(2000u);
        CHECK_EQ(g_hal_tx_qn, 1u, "TF-Custom: sent DNS query");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        CHECK(el > 60 && eth_tmp[23] == 17u, "TF-Custom: frame is UDP DNS");
        CHECK(t_strfind((const char *)eth_tmp + 54u, (u32)el - 54u, "custom") >= 0, "TF-Custom: DNS QNAME matches");
        CHECK_EQ(mc_wifi_rt_timefetch_online(), 1u, "TF-Custom: online stays 1 during custom DNS");

        /* Reply DNS A record 192.168.4.1 */
        u8 dns_rsp[80];
        memset(dns_rsp, 0, sizeof(dns_rsp));
        dns_rsp[0] = eth_tmp[42]; dns_rsp[1] = eth_tmp[43];
        dns_rsp[2] = 0x81; dns_rsp[3] = 0x80;
        dns_rsp[5] = 1; dns_rsp[7] = 1;
        u32 qsec = (u32)el - 54u;
        memcpy(dns_rsp + 12u, eth_tmp + 54u, qsec);
        u32 aoff = 12u + qsec;
        dns_rsp[aoff + 0] = 0xC0; dns_rsp[aoff + 1] = 0x0C;
        dns_rsp[aoff + 3] = 1;    dns_rsp[aoff + 5] = 1;
        dns_rsp[aoff + 11] = 4;
        dns_rsp[aoff + 12] = 192; dns_rsp[aoff + 13] = 168;
        dns_rsp[aoff + 14] = 4;   dns_rsp[aoff + 15] = 1;
        u32 deth = t_udp_reply(ap_net, eth_tmp, sta_mac, dns_rsp, aoff + 16u, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, deth, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(2010u);

        /* Next poll consumes DNS, restores nw.ommesh.ru IP (1.2.3.4), and immediately dials TCP SYN to 192.168.4.1:8080 */
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(2020u);
        CHECK_EQ(rd_le32(g_wifi_net + NET_OFF_DNS_RESULT), 0x04030201u, "TF-Custom: DNS result restored to nw.ommesh.ru");
        CHECK_EQ(g_hal_tx_qn, 1u, "TF-Custom: dialed TCP SYN after DNS");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        CHECK_EQ(rd_le32(eth_tmp + 30u), 0x0104A8C0u, "TF-Custom: TCP SYN dst == resolved 192.168.4.1");
        tx_l = 0; app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2025u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(2030u);
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2035u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(2040u);
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2045u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK(t_strfind((const char *)app_in, app_l, "Host: time.custom.local\r\n") > 0, "TF-Custom: custom Host header");
        rseg = mc_tcp_send(ap_net, (u32)srv_sk, http_buf, hlen + 85u, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, rseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(2050u);
        CHECK_EQ((u32)mc_wifi_rt_timefetch_take(out_n, out_t), 1u, "TF-Custom: custom host take == 1");
        CHECK_MEM(out_t, tok_exp, 85u, "TF-Custom: custom host token exact");

        /* D. Second fetch to same custom host uses cached IP (TCP SYN immediately, no DNS) */
        CHECK_EQ(mc_wifi_rt_timefetch_start(nonce_a, "time.custom.local:8080"), 1u, "TF-Custom: 2nd start hits cache");
        CHECK_EQ(g_wifi_app[WAPP_OFF_TF_STATE], 1u, "TF-Custom: cached host enters TF_ST_CONNECT directly");
        mc_wifi_rt_stop();

        /* E. SNTP HTTP fallback race guard: mc_wifi_rt_timefetch_take() must NOT steal SNTP token */
        memset(tf_node, 0, sizeof(tf_node));
        g_hal_tx_qn = 0; g_hal_tx_len = 0; g_hal_rx_len = 0;
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"TfAP", 4, (const u8 *)"", 0), 0u, "TF-SNTP: start STA");
        g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
        g_wifi_mac[WIFI_OFF_FLAGS] = 0u;
        memcpy(g_wifi_mac + WIFI_OFF_BSSID, ap_mac, 6);
        g_wifi_net[NET_OFF_DHCP_STATE] = DHCP_ST_BOUND;
        wr_le32(g_wifi_net + NET_OFF_IP, 0x0204A8C0u);
        wr_le32(g_wifi_net + NET_OFF_MASK, 0x00FFFFFFu);
        wr_le32(g_wifi_net + NET_OFF_GW, 0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_DNS_RESULT, 0x0104A8C0u); /* nw.ommesh.ru -> mock AP :80 */
        wr_le32(g_wifi_net + NET_OFF_SNTP_EPOCH, 0u);          /* force SNTP + HTTP fallback */
        mc_net_arp_update(g_wifi_net, 0x0104A8C0u, ap_mac);
        mc_wifi_rt_set_node(tf_node);

        mc_net_init(ap_net, ap_mac, 1u);
        mc_net_arp_update(ap_net, 0x0204A8C0u, sta_mac);
        srv_sk = mc_tcp_listen(ap_net, TCP_PORT_HTTP, TCP_ROLE_HTTP_OTA);
        CHECK(srv_sk >= 0, "TF-SNTP: mock HTTP :80 listen");

        /* Drive 5 UDP SNTP misses (tries 0..4) -> 6th (try 5) launches HTTP /time/<nonce> fallback */
        for (u32 k = 0u; k < 6u; k++) {
            const u8 ka_b = 0u;
            u32 ka_l = mc_net_build_udp(ap_net, sta_mac, 0x0204A8C0u, 19999u, 19998u, &ka_b, 1u, eth_rep);
            g_hal_tx_qn = 0;
            g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, ka_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            mc_wifi_rt_poll(5000u + k * 2500u);
        }
        CHECK_EQ(g_wifi_app[WAPP_OFF_TF_STATE], 1u, "TF-SNTP: 6th try started HTTP fallback");
        /* Complete TCP handshake + HTTP GET + HTTP 200 85B reply */
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(20000u); /* SYN */
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        tx_l = 0; app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 20005u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(20010u); /* ACK */
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 20015u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(20020u); /* GET /time/... */
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 20025u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        rseg = mc_tcp_send(ap_net, (u32)srv_sk, http_buf, hlen + 85u, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, rseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(20030u); /* RX HTTP 200 -> tf_state == 4 */
        CHECK_EQ(g_wifi_app[WAPP_OFF_TF_STATE], 4u, "TF-SNTP: HTTP reply landed in tf_state=4");
        /* External caller (mc_timeserve_poll) MUST NOT steal the SNTP fallback token! */
        CHECK_EQ((u32)mc_wifi_rt_timefetch_take(out_n, out_t), 0u, "TF-SNTP: timefetch_take blocked during SNTP fallback");
        CHECK_EQ(g_wifi_app[WAPP_OFF_TF_STATE], 4u, "TF-SNTP: tf_state preserved for wifi_runtime");
        /* Next wifi_runtime poll harvests and clears tf_state -> 0 */
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(20040u);
        CHECK_EQ(g_wifi_app[WAPP_OFF_TF_STATE], 0u, "TF-SNTP: wifi_runtime harvested and returned to IDLE");

        mc_wifi_rt_stop();
        t_pass("Custom time.server (IPv4 + DNS + Cache) & SNTP HTTP Fallback Guard");
    }

    /* 17. FWF_RX TCP Sector-Buffer Window Pacing + MQTT st=3 Stepped ARQ */
    {
        static u8 ap_mac_st[WIFI_STATE_SIZE] ALIGN4;
        static u8 ap_net[NET_STATE_SIZE] ALIGN4;
        static u8 eth_tmp[1536] ALIGN4;
        static u8 eth_rep[1536] ALIGN4;
        static u8 app_in[512] ALIGN4;
        static u8 seg_buf[1200] ALIGN4;
        static u8 mq_node[NODE_STRUCT_SIZE] ALIGN4;
        const u8 ap_mac[6]  = { 0x02,0xAA,0xBB,0xCC,0xDD,0x77 };
        const u8 sta_mac[6] = { 0x02,0x50,0x4B,0x49,0x4F,0x01 };

        /* A. FWF_RX exact sector-buffer window backpressure across 4 KB flash flush */
        memset(g_test_fwf_flash, 0xAA, sizeof(g_test_fwf_flash));
        g_test_fwf_erase_cnt = 0u;
        g_test_fwf_write_cnt = 0u;
        mc_fwstore_init(&g_esp_flash_ops, 0u, 8192u, 1u);
        mc_fwstore_sync(1u, "192.168.4.1", 100u);

        TestFwQuery q;
        memset(&q, 0, sizeof(q));
        q.board   = 9u; /* heltec-v4 */
        q.role    = 1u; /* companion */
        q.channel = 0u;
        q.counter = 1u;
        q.base_len = 100000u;
        q.max_file = 8192u;
        TestFwOffer off;
        mc_fwstore_offer(&q, 100u, &off);
        CHECK_EQ(off.status, 1u /* FWSHARE_ST_FETCHING */, "FWF-WND: fwstore queued fetch job");

        g_rptr_mqtt_brokers = 0x00u;
        g_rptr_wifi_ps = 0u;
        g_hal_tx_qn = 0; g_hal_tx_len = 0; g_hal_rx_len = 0;
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"FwfAP", 5, (const u8 *)"", 0), 0u, "FWF-WND: start STA");
        g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
        g_wifi_mac[WIFI_OFF_FLAGS] = 0u;
        memcpy(g_wifi_mac + WIFI_OFF_BSSID, ap_mac, 6);
        g_wifi_net[NET_OFF_DHCP_STATE] = DHCP_ST_BOUND;
        wr_le32(g_wifi_net + NET_OFF_IP, 0x0204A8C0u);
        wr_le32(g_wifi_net + NET_OFF_MASK, 0x00FFFFFFu);
        wr_le32(g_wifi_net + NET_OFF_GW, 0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_DNS_RESULT, 0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_SNTP_EPOCH, 1750000300u);
        mc_net_arp_update(g_wifi_net, 0x0104A8C0u, ap_mac);

        mc_wifi_init(ap_mac_st, ap_mac, WIFI_MODE_AP, (const u8 *)"FwfAP", 5, (const u8 *)"", 0);
        ap_mac_st[WIFI_OFF_FLAGS] = 0u;
        memcpy(ap_mac_st + WIFI_OFF_PEER_MAC, sta_mac, 6);
        mc_net_init(ap_net, ap_mac, 1u);
        mc_net_arp_update(ap_net, 0x0204A8C0u, sta_mac);
        i32 srv_sk = mc_tcp_listen(ap_net, TCP_PORT_HTTP, TCP_ROLE_HTTP_OTA);
        CHECK(srv_sk >= 0, "FWF-WND: mock HTTP :80 listen");

        /* Dial SYN -> SYN+ACK -> ACK -> HTTP GET */
        u32 tx_l = 0, app_l = 0, app_sk = 0;
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(1000u); /* takes job + sends SYN */
        CHECK_EQ(g_hal_tx_qn, 1u, "FWF-WND: sent SYN");
        i32 el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        CHECK_EQ(((u32)eth_tmp[48] << 8) | eth_tmp[49], 4096u, "FWF-WND: SYN advertises default wnd=4096");
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 1005u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(1010u); /* RX SYN+ACK -> TX ACK */
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 1015u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(1020u); /* TX HTTP GET */
        CHECK_EQ(g_hal_tx_qn, 1u, "FWF-WND: sent HTTP GET");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 1025u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK(t_strfind((const char *)app_in, app_l, "GET /fw/next/") == 0, "FWF-WND: valid GET /fw/next/");

        /* Stream 5000B body across 4096B sector boundary:
         * Seg 1: 42B HTTP header + 1000B body -> expect ACK wnd == 3096
         * Seg 2: 1200B body (sec_used=2200)   -> expect ACK wnd == 1896 (same right edge!)
         * Seg 3: 1200B body (sec_used=3400)   -> expect ACK wnd == 696  (same right edge!)
         * Seg 4: 696B body (sec_used=4096 -> flash erase+write -> sec_used=0) -> expect ACK wnd == 4096!
         * Seg 5: 904B body (5000/5000 complete) */
        const char *hdr = "HTTP/1.1 200 OK\r\nContent-Length: 5000\r\n\r\n";
        u32 hlen = (u32)strlen(hdr);
        memcpy(seg_buf, hdr, hlen);
        for (u32 i = 0u; i < 1000u; i++) seg_buf[hlen + i] = (u8)(i & 0xFFu);
        u32 rseg = mc_tcp_send(ap_net, (u32)srv_sk, seg_buf, hlen + 1000u, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, rseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(1030u);
        CHECK_EQ(g_hal_tx_qn, 1u, "FWF-WND: ACK after Seg 1");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        u32 ack1 = ((u32)eth_tmp[42] << 24) | ((u32)eth_tmp[43] << 16) | ((u32)eth_tmp[44] << 8) | eth_tmp[45];
        u32 wnd1 = ((u32)eth_tmp[48] << 8) | eth_tmp[49];
        CHECK_EQ(wnd1, 3096u, "FWF-WND: Seg 1 ACK wnd == 4096 - 1000");
        CHECK_EQ(g_test_fwf_write_cnt, 0u, "FWF-WND: no flash write yet at 1000B");

        memset(seg_buf, 0x22, 1200u);
        rseg = mc_tcp_send(ap_net, (u32)srv_sk, seg_buf, 1200u, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, rseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(1040u);
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        u32 ack2 = ((u32)eth_tmp[42] << 24) | ((u32)eth_tmp[43] << 16) | ((u32)eth_tmp[44] << 8) | eth_tmp[45];
        u32 wnd2 = ((u32)eth_tmp[48] << 8) | eth_tmp[49];
        CHECK_EQ(wnd2, 1896u, "FWF-WND: Seg 2 ACK wnd == 4096 - 2200");
        CHECK_EQ(ack2 + wnd2, ack1 + wnd1, "FWF-WND: Seg 2 keeps exact TCP right edge (zero shrink)");

        memset(seg_buf, 0x33, 1200u);
        rseg = mc_tcp_send(ap_net, (u32)srv_sk, seg_buf, 1200u, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, rseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(1050u);
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        u32 ack3 = ((u32)eth_tmp[42] << 24) | ((u32)eth_tmp[43] << 16) | ((u32)eth_tmp[44] << 8) | eth_tmp[45];
        u32 wnd3 = ((u32)eth_tmp[48] << 8) | eth_tmp[49];
        CHECK_EQ(wnd3, 696u, "FWF-WND: Seg 3 ACK wnd == 4096 - 3400");
        CHECK_EQ(ack3 + wnd3, ack2 + wnd2, "FWF-WND: Seg 3 keeps exact TCP right edge (zero shrink)");

        memset(seg_buf, 0x44, 696u);
        rseg = mc_tcp_send(ap_net, (u32)srv_sk, seg_buf, 696u, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, rseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(1060u);
        CHECK_EQ(g_test_fwf_erase_cnt, 1u, "FWF-WND: sector 0 erased at 4096B");
        CHECK_EQ(g_test_fwf_write_cnt, 1u, "FWF-WND: sector 0 written at 4096B");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        u32 ack4 = ((u32)eth_tmp[42] << 24) | ((u32)eth_tmp[43] << 16) | ((u32)eth_tmp[44] << 8) | eth_tmp[45];
        u32 wnd4 = ((u32)eth_tmp[48] << 8) | eth_tmp[49];
        CHECK_EQ(wnd4, 4096u, "FWF-WND: Seg 4 reopens wnd=4096 AFTER 4KB flash flush");
        CHECK_EQ(ack4 + wnd4, ack3 + wnd3 + 4096u, "FWF-WND: right edge advances +4096 post-flush");
        CHECK_EQ(g_test_fwf_flash[0], 0u, "FWF-WND: sector 0 byte 0 persisted");
        CHECK_EQ(g_test_fwf_flash[4095], 0x44u, "FWF-WND: sector 0 byte 4095 persisted");

        memset(seg_buf, 0x55, 904u);
        rseg = mc_tcp_send(ap_net, (u32)srv_sk, seg_buf, 904u, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, rseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(1070u);
        CHECK_EQ(mc_wifi_rt_fwfetch_progress(0, 0), 0u, "FWF-WND: 5000B download finished cleanly");
        CHECK_EQ(g_test_fwf_write_cnt, 2u, "FWF-WND: final partial sector written");
        CHECK_EQ(g_test_fwf_flash[4999], 0x55u, "FWF-WND: final byte 4999 persisted");
        mc_wifi_rt_stop();

        /* B. MQTT st=3 stepped ARQ rides out 7 missed ACKs (>6s), recovers on ACK, drops at 10 */
        memset(mq_node, 0, sizeof(mq_node));
        u8 seed[32];
        memset(seed, 0x88, 32);
        mc_ed25519_from_seed(seed, mq_node + NODE_OFF_PRV_KEY, mq_node + NODE_OFF_PUB_KEY);
        wr_le32(mq_node + NODE_OFF_RTC_SEC, 1750000400u);

        g_rptr_mqtt_brokers = 0x08u;
        g_hal_tx_qn = 0; g_hal_tx_len = 0; g_hal_rx_len = 0;
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"MqStep", 6, (const u8 *)"", 0), 0u, "MQTT-STEP: start");
        g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
        g_wifi_mac[WIFI_OFF_FLAGS] = 0u;
        memcpy(g_wifi_mac + WIFI_OFF_BSSID, ap_mac, 6);
        g_wifi_net[NET_OFF_DHCP_STATE] = DHCP_ST_BOUND;
        wr_le32(g_wifi_net + NET_OFF_IP, 0x0204A8C0u);
        wr_le32(g_wifi_net + NET_OFF_MASK, 0x00FFFFFFu);
        wr_le32(g_wifi_net + NET_OFF_GW, 0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_DNS_RESULT, 0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_SNTP_EPOCH, 1750000400u);
        mc_net_arp_update(g_wifi_net, 0x0104A8C0u, ap_mac);
        mc_wifi_rt_set_node(mq_node);

        mc_net_init(ap_net, ap_mac, 1u);
        mc_net_arp_update(ap_net, 0x0204A8C0u, sta_mac);
        i32 bsk = mc_tcp_listen(ap_net, TCP_PORT_MQTT, TCP_ROLE_MQTT1);
        CHECK(bsk >= 0, "MQTT-STEP: broker listen");

        /* Establish TCP + MQTT CONNACK -> st=3 */
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(1000u); /* SYN */
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 1005u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(1010u); /* ACK */
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 1015u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(1020u); /* CONNECT */
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 1025u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        const u8 ca_ok[4] = { 0x20, 0x02, 0x00, 0x00 };
        rseg = mc_tcp_send(ap_net, (u32)bsk, ca_ok, 4u, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, rseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(1030u); /* CONNACK -> st=3 */
        CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(1u), 3u, "MQTT-STEP: entered st=3");

        /* Trigger status publish (simulate lost TCP ACKs for 7 stepped retries = 6.3s) */
        mc_wifi_rt_mqtt_request_status();
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(2000u); /* initial PUBLISH */
        CHECK_EQ(g_hal_tx_qn, 1u, "MQTT-STEP: sent initial PUBLISH");
        const u32 step_dts[7] = { 600u, 600u, 600u, 1000u, 1000u, 1000u, 1500u };
        u32 t = 2000u;
        for (u32 i = 0u; i < 7u; i++) {
            t += step_dts[i];
            g_hal_tx_qn = 0; g_hal_rx_len = 0;
            mc_wifi_rt_poll(t);
            CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(1u), 3u, "MQTT-STEP: survives stepped ARQ retry");
            CHECK(g_hal_tx_qn >= 1u, "MQTT-STEP: retransmitted PUBLISH on stepped RTO");
        }
        /* Deliver the 7th retransmit to broker and feed broker's TCP ACK back -> recovers! */
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[g_hal_tx_qn - 1u],
                                 g_hal_tx_ql[g_hal_tx_qn - 1u], eth_tmp, sizeof(eth_tmp));
        tx_l = 0u;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, t + 5u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(t + 10u);
        CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(1u), 3u, "MQTT-STEP: recovered cleanly after 7 retries");

        /* Now verify 10 consecutive unacked retries still drop cleanly to st=0 */
        t += 100u;
        mc_wifi_rt_mqtt_request_status();
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(t); /* initial PUBLISH #2 */
        const u32 drop_dts[10] = { 600u, 600u, 600u, 1000u, 1000u, 1000u, 1500u, 1500u, 1500u, 1500u };
        for (u32 i = 0u; i < 10u; i++) {
            t += drop_dts[i];
            g_hal_tx_qn = 0; g_hal_rx_len = 0;
            mc_wifi_rt_poll(t);
        }
        CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(1u), 0u, "MQTT-STEP: drops cleanly after 10th unacked retry");

        mc_wifi_rt_stop();
        t_pass("FWF_RX TCP Sector-Buffer Window Pacing + MQTT st=3 Stepped ARQ");
    }
}

/* Helper: build a custom 802.11 Beacon frame with arbitrary IEs for real-world router tests */
static u32 t_build_custom_beacon(const u8 bssid[6], const char *ssid, u8 ch, u16 cap_info,
                                 const u8 *rates_ie, u32 rates_len,
                                 const u8 *ext_ie, u32 ext_len,
                                 const u8 *sec_ie, u32 sec_len,
                                 const u8 *extra_ie, u32 extra_len,
                                 u8 *out) {
    u32 slen = (u32)strlen(ssid);
    memset(out, 0, 36u);
    out[0] = WLAN_SUB_BEACON;
    memset(out + 4u, 0xFF, 6u);
    memcpy(out + 10u, bssid, 6u);
    memcpy(out + 16u, bssid, 6u);
    out[32] = 100u; out[33] = 0u;
    out[34] = (u8)(cap_info & 0xFFu);
    out[35] = (u8)(cap_info >> 8);
    u8 *p = out + 36u;
    *p++ = 0u; *p++ = (u8)slen;
    memcpy(p, ssid, slen); p += slen;
    if (rates_ie && rates_len) { memcpy(p, rates_ie, rates_len); p += rates_len; }
    *p++ = 3u; *p++ = 1u; *p++ = ch;
    if (ext_ie && ext_len)     { memcpy(p, ext_ie, ext_len);     p += ext_len; }
    if (sec_ie && sec_len)     { memcpy(p, sec_ie, sec_len);     p += sec_len; }
    if (extra_ie && extra_len) { memcpy(p, extra_ie, extra_len); p += extra_len; }
    return (u32)(p - out);
}

/* Helper: build an 802.11 FromDS EAPOL Data frame from AP -> STA */
static u32 t_build_ap_eapol_frame(const u8 sta_mac[6], const u8 bssid[6], const u8 sa_mac[6],
                                  u8 desc_type, u16 key_info, u16 key_len_fld,
                                  const u8 replay8[8], const u8 nonce32[32],
                                  const u8 *kd, u32 kd_len,
                                  const u8 *kck16_or_null, u32 use_cmac,
                                  u32 trailing_pad, u8 *out) {
    u8 ep[384];
    memset(ep, 0, sizeof(ep));
    ep[0] = EAPOL_VER_2;
    ep[1] = EAPOL_TYPE_KEY;
    mc_wr_be16(ep + 2u, (u16)(95u + kd_len));
    ep[4] = desc_type;
    mc_wr_be16(ep + 5u, key_info);
    mc_wr_be16(ep + 7u, key_len_fld);
    memcpy(ep + 9u, replay8, 8u);
    if (nonce32) memcpy(ep + 17u, nonce32, 32u);
    mc_wr_be16(ep + 97u, (u16)kd_len);
    if (kd && kd_len) memcpy(ep + 99u, kd, kd_len);
    if (kck16_or_null) {
        u8 mic[20];
        if (use_cmac) mc_aes128_cmac(kck16_or_null, ep, 99u + kd_len, mic);
        else          mc_hmac_sha1(kck16_or_null, 16u, ep, 99u + kd_len, mic);
        memcpy(ep + 81u, mic, 16u);
    }
    /* 802.11 FromDS Data + LLC SNAP 0x888E + EAPOL (+ optional trailing pad) */
    memset(out, 0, 24u);
    out[0] = 0x08u; out[1] = WLAN_FC1_FROMDS;
    memcpy(out + 4u,  sta_mac, 6u);
    memcpy(out + 10u, bssid,   6u);
    memcpy(out + 16u, sa_mac,  6u);
    static const u8 k_llc_eapol[8] = { 0xAA,0xAA,0x03,0x00,0x00,0x00,0x88,0x8E };
    memcpy(out + 24u, k_llc_eapol, 8u);
    memcpy(out + 32u, ep, 99u + kd_len);
    if (trailing_pad) memset(out + 32u + 99u + kd_len, 0, trailing_pad);
    return 32u + 99u + kd_len + trailing_pad;
}

/* Helper: find IE by tag id inside an AssocReq (body starts at offset 28) */
static const u8 *t_find_ie(const u8 *frame, u32 len, u32 start_off, u8 tag_id, u32 *out_len) {
    u32 off = start_off;
    while (off + 2u <= len) {
        u8 id = frame[off], il = frame[off + 1u];
        if (off + 2u + il > len) break;
        if (id == tag_id) {
            if (out_len) *out_len = il;
            return frame + off + 2u;
        }
        off += 2u + il;
    }
    return NULL;
}

/* Helper: derive 48B PTK from PMK (either SHA-1 PRF-384 or KDF-SHA256-384) */
static void t_derive_ptk_ref(const u8 pmk[32], const u8 a1[6], const u8 a2[6],
                             const u8 n1[32], const u8 n2[32], u32 use_sha256, u8 out48[48]) {
    u8 data[76];
    if (memcmp(a1, a2, 6) < 0) { memcpy(data, a1, 6); memcpy(data + 6, a2, 6); }
    else                       { memcpy(data, a2, 6); memcpy(data + 6, a1, 6); }
    if (memcmp(n1, n2, 32) < 0) { memcpy(data + 12, n1, 32); memcpy(data + 44, n2, 32); }
    else                        { memcpy(data + 12, n2, 32); memcpy(data + 44, n1, 32); }
    if (use_sha256) mc_wpa2_kdf_sha256(pmk, 32u, "Pairwise key expansion", data, 76u, out48, 48u);
    else            mc_wpa2_prf512(pmk, data, 76u, out48, 48u);
}

static void test_wifi_realworld_compat(void) {
    /* 1. Official RFC 4493 AES-128-CMAC Vectors (0B, 16B, 40B, 64B) */
    {
        const u8 key[16] = {
            0x2b,0x7e,0x15,0x16, 0x28,0xae,0xd2,0xa6,
            0xab,0xf7,0x15,0x88, 0x09,0xcf,0x4f,0x3c
        };
        const u8 msg64[64] = {
            0x6b,0xc1,0xbe,0xe2, 0x2e,0x40,0x9f,0x96, 0xe9,0x3d,0x7e,0x11, 0x73,0x93,0x17,0x2a,
            0xae,0x2d,0x8a,0x57, 0x1e,0x03,0xac,0x9c, 0x9e,0xb7,0x6f,0xac, 0x45,0xaf,0x8e,0x51,
            0x30,0xc8,0x1c,0x46, 0xa3,0x5c,0xe4,0x11, 0xe5,0xfb,0xc1,0x19, 0x1a,0x0a,0x52,0xef,
            0xf6,0x9f,0x24,0x45, 0xdf,0x4f,0x9b,0x17, 0xad,0x2b,0x41,0x7b, 0xe6,0x6c,0x37,0x10
        };
        const u8 exp0[16]  = { 0xbb,0x1d,0x69,0x29, 0xe9,0x59,0x37,0x28, 0x7f,0xa3,0x7d,0x12, 0x9b,0x75,0x67,0x46 };
        const u8 exp16[16] = { 0x07,0x0a,0x16,0xb4, 0x6b,0x4d,0x41,0x44, 0xf7,0x9b,0xdd,0x9d, 0xd0,0x4a,0x28,0x7c };
        const u8 exp40[16] = { 0xdf,0xa6,0x67,0x47, 0xde,0x9a,0xe6,0x30, 0x30,0xca,0x32,0x61, 0x14,0x97,0xc8,0x27 };
        const u8 exp64[16] = { 0x51,0xf0,0xbe,0xbf, 0x7e,0x3b,0x9d,0x92, 0xfc,0x49,0x74,0x17, 0x79,0x36,0x3c,0xfe };
        u8 out[16];
        mc_aes128_cmac(key, msg64, 0u,  out); CHECK_MEM(out, exp0,  16, "RFC 4493 CMAC 0B");
        mc_aes128_cmac(key, msg64, 16u, out); CHECK_MEM(out, exp16, 16, "RFC 4493 CMAC 16B");
        mc_aes128_cmac(key, msg64, 40u, out); CHECK_MEM(out, exp40, 16, "RFC 4493 CMAC 40B");
        mc_aes128_cmac(key, msg64, 64u, out); CHECK_MEM(out, exp64, 16, "RFC 4493 CMAC 64B");

        /* RFC 5869 TC1 HKDF-Expand-SHA256 */
        const u8 prk[32] = {
            0x07,0x77,0x09,0x36,0x2c,0x2e,0x32,0xdf, 0x0d,0xdc,0x3f,0x0d,0xc4,0x7b,0xba,0x63,
            0x90,0xb6,0xc7,0x3b,0xb5,0x0f,0x9c,0x31, 0x22,0xec,0x84,0x4a,0xd7,0xc2,0xb3,0xe5
        };
        const u8 info[10] = { 0xf0,0xf1,0xf2,0xf3,0xf4,0xf5,0xf6,0xf7,0xf8,0xf9 };
        const u8 exp_hkdf[42] = {
            0x3c,0xb2,0x5f,0x25,0xfa,0xac,0xd5,0x7a, 0x90,0x43,0x4f,0x64,0xd0,0x36,0x2f,0x2a,
            0x2d,0x2d,0x0a,0x90,0xcf,0x1a,0x5a,0x4c, 0x5d,0xb0,0x2d,0x56,0xec,0xc4,0xc5,0xbf,
            0x34,0x00,0x72,0x08,0xd5,0xb8,0x87,0x18, 0x58,0x65
        };
        u8 hkdf_out[42];
        mc_hkdf_expand_sha256(prk, (const char *)info, 10u, hkdf_out, 42u);
        CHECK_MEM(hkdf_out, exp_hkdf, 42, "RFC 5869 HKDF-Expand-SHA256 TC1");

        /* IEEE 802.11 KDF-SHA256-384 */
        u8 k32[32], d76[76], kdf_out[48];
        for (u32 i = 0; i < 32u; i++) k32[i] = (u8)(i + 1u);
        for (u32 i = 0; i < 76u; i++) d76[i] = (u8)(0xA0u + i);
        const u8 exp_kdf[48] = {
            0x3c,0xef,0x72,0x4c,0x57,0xbd,0xcf,0x1b, 0xdb,0x10,0xf3,0x4a,0xd8,0x9c,0x38,0x14,
            0x70,0x48,0x92,0x5a,0x77,0x58,0xcb,0x49, 0x3c,0x11,0x69,0xb4,0xcd,0x11,0x6e,0x23,
            0x3c,0x38,0x03,0x18,0x28,0x46,0x66,0xc2, 0x1b,0x19,0xc2,0xf4,0xae,0x09,0xcc,0x3d
        };
        mc_wpa2_kdf_sha256(k32, 32u, "Pairwise key expansion", d76, 76u, kdf_out, 48u);
        CHECK_MEM(kdf_out, exp_kdf, 48, "IEEE 802.11 KDF-SHA256-384");
        t_pass("RFC 4493 AES-128-CMAC + RFC 5869 HKDF-Expand + IEEE 802.11 KDF-SHA256-384");
    }

    /* 2. IEEE 802.11i Michael MIC + Independent TKIP Broadcast Frame Decrypt + Tamper */
    {
        const u8 z8[8] = {0}, z6[6] = {0};
        const u8 exp_empty[8] = { 0x82,0x92,0x5c,0x1c, 0xa1,0xd1,0x30,0xb8 };
        u8 mic[8];
        mc_tkip_michael(z8, z6, z6, 0u, z6, 0u, mic);
        CHECK_MEM(mic, exp_empty, 8, "IEEE 802.11i Annex H Michael MIC (empty)");

        const u8 k_m[8] = { 0,1,2,3,4,5,6,7 };
        const u8 exp_m[8] = { 0x07,0xd8,0xcd,0x33, 0x88,0xc4,0x61,0xa8 };
        mc_tkip_michael(k_m, z6, z6, 0u, (const u8 *)"M", 1u, mic);
        CHECK_MEM(mic, exp_m, 8, "IEEE 802.11i Michael MIC ('M')");

        /* Full independent Python-encrypted IEEE 802.11 TKIP broadcast frame (66B) */
        const u8 tk[16]      = { 0x12,0x34,0x56,0x78,0x90,0xab,0xcd,0xef, 0x12,0x34,0x56,0x78,0x90,0xab,0xcd,0xef };
        const u8 mic_key[8]  = { 0xa1,0xb2,0xc3,0xd4,0xe5,0xf6,0x07,0x18 };
        u8 tkip_frame[66] = {
            0x08,0x42,0x00,0x00, 0xff,0xff,0xff,0xff,0xff,0xff,
            0x02,0x03,0x04,0x05,0x06,0x07, 0x02,0x03,0x04,0x05,0x06,0x07, 0x10,0x00,
            0x55,0x75,0x66,0x60, 0x44,0x33,0x22,0x11,
            0x99,0xe1,0x54,0x61,0x4d,0x08,0x4c,0xe6,0x19,0x0b,0x93,0x27,0xc9,0x0f,0x31,0x0f,
            0x4a,0x22,0x57,0x48,0x7a,0x4c,0xb7,0x69,0x2a,0xf6,0x9a,0xa0,0xfe,0x90,0xa3,0x39,0x04,0x36
        };
        u8 pt[64];
        i32 dlen = mc_tkip_decrypt(tk, mic_key, tkip_frame, tkip_frame + 24u, 42u, pt);
        CHECK_EQ((u32)dlen, 22u, "TKIP decrypt len (8B LLC + 14B payload)");
        CHECK_MEM(pt + 8u, "TKIP-ARP-TEST!", 14, "TKIP decrypted payload exact");
        /* Flip 1 bit in ciphertext -> ICV/Michael rejects */
        tkip_frame[40] ^= 0x01u;
        CHECK(mc_tkip_decrypt(tk, mic_key, tkip_frame, tkip_frame + 24u, 42u, pt) < 0, "TKIP tamper rejected");
        tkip_frame[40] ^= 0x01u;
        /* Wrong Michael key -> rejected */
        u8 bad_mk[8]; memcpy(bad_mk, mic_key, 8); bad_mk[0] ^= 1u;
        CHECK(mc_tkip_decrypt(tk, bad_mk, tkip_frame, tkip_frame + 24u, 42u, pt) < 0, "TKIP bad Michael key rejected");
        t_pass("IEEE 802.11i Michael MIC + TKIP Phase1/2 + RC4 + ICV decrypt & tamper");
    }

    /* 3. WPA/WPA2 Mixed (Group=TKIP, Pairwise=TKIP+CCMP), Large M3 (168B KDE), Bridged SA, Pad & Retransmit M3 */
    {
        static u8 sta[WIFI_STATE_SIZE] ALIGN4;
        static u8 rx[512] ALIGN4;
        static u8 tx[512] ALIGN4;
        static u8 eth[512] ALIGN4;
        const u8 sta_mac[6] = { 0x02,0x11,0x22,0x33,0x44,0x55 };
        const u8 bssid[6]   = { 0x02,0x03,0x04,0x05,0x06,0x07 };
        const u8 bridge_sa[6] = { 0x02,0x99,0x88,0x77,0x66,0x55 }; /* CAPsMAN / bridged SA != BSSID */
        const u8 rates_bg[10] = { 0x01,8, 0x82,0x84,0x8B,0x96, 0x0C,0x12,0x18,0x24 };
        const u8 ext_24b[6]   = { 0x32,4, 0xB0,0x48,0x60,0x6C }; /* 24 Mbps basic in Extended Rates! */
        /* RSN IE: Group=TKIP(02), Pairwise={TKIP(02), CCMP(04)}, AKM=PSK(02) */
        const u8 rsn_mixed[26] = {
            0x30, 24, 0x01,0x00,
            0x00,0x0F,0xAC,0x02,              /* Group = TKIP */
            0x02,0x00,                        /* Pairwise count = 2 */
            0x00,0x0F,0xAC,0x02,              /* TKIP */
            0x00,0x0F,0xAC,0x04,              /* CCMP */
            0x01,0x00, 0x00,0x0F,0xAC,0x02,   /* AKM = PSK */
            0x00,0x00
        };
        mc_wifi_init(sta, sta_mac, WIFI_MODE_STA, (const u8 *)"MixedAP", 7, (const u8 *)"mixedpass123", 12);
        u32 blen = t_build_custom_beacon(bssid, "MixedAP", 6, 0x0411,
                                         rates_bg, sizeof(rates_bg), ext_24b, sizeof(ext_24b),
                                         rsn_mixed, sizeof(rsn_mixed), NULL, 0, rx);
        u32 tx_l = 0, eth_l = 0;
        i32 ev = mc_wifi_handle_rx(sta, rx, blen, tx, &tx_l, eth, &eth_l);
        CHECK_EQ((u32)ev, 3u, "MixedAP: Beacon accepted");
        CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_AUTH, "MixedAP: -> AUTH");

        /* Feed Open Auth Resp -> STA sends AssocReq */
        memset(rx, 0, 30u);
        rx[0] = WLAN_SUB_AUTH; memcpy(rx + 4, sta_mac, 6); memcpy(rx + 10, bssid, 6); memcpy(rx + 16, bssid, 6);
        rx[26] = 2u; /* seq=2, status=0 */
        ev = mc_wifi_handle_rx(sta, rx, 30u, tx, &tx_l, eth, &eth_l);
        CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_ASSOC, "MixedAP: -> ASSOC");
        /* Verify AssocReq echoes Group=TKIP in RSN IE and mirrors 24M basic bit in Tag 50! */
        u32 ie_l = 0;
        const u8 *ie_rsn = t_find_ie(tx, tx_l, 28u, 0x30u, &ie_l);
        CHECK(ie_rsn != NULL && ie_l == 20u, "MixedAP: AssocReq has 20B RSN body");
        CHECK_EQ(ie_rsn[5], WIFI_CIPHER_TKIP, "MixedAP: AssocReq RSN echoes Group=TKIP(02)");
        CHECK_EQ(ie_rsn[11], WIFI_CIPHER_CCMP, "MixedAP: AssocReq RSN selects Pairwise=CCMP(04)");
        const u8 *ie_ext = t_find_ie(tx, tx_l, 28u, 0x32u, &ie_l);
        CHECK(ie_ext != NULL && ie_l == 4u && ie_ext[0] == 0xB0u, "MixedAP: AssocReq mirrors 24M basic in Tag 50");

        /* Feed AssocResp -> EAPOL_M1 */
        memset(rx, 0, 30u);
        rx[0] = WLAN_SUB_ASSOC_RESP; memcpy(rx + 4, sta_mac, 6); memcpy(rx + 10, bssid, 6); memcpy(rx + 16, bssid, 6);
        rx[28] = 1u; rx[29] = 0xC0u;
        mc_wifi_handle_rx(sta, rx, 30u, tx, &tx_l, eth, &eth_l);
        CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_EAPOL_M1, "MixedAP: -> EAPOL_M1");

        /* Send M1 with bridged SA != BSSID + 4B trailing padding -> STA returns M2 */
        u8 anonce[32], replay[8] = {0,0,0,0,0,0,0,1};
        for (u32 i = 0; i < 32u; i++) anonce[i] = (u8)(0x30 + i);
        u32 m1l = t_build_ap_eapol_frame(sta_mac, bssid, bridge_sa, EAPOL_KEY_DESC_RSN,
                                         WPA2_M1_INFO, 16u, replay, anonce, NULL, 0, NULL, 0, 4u, rx);
        ev = mc_wifi_handle_rx(sta, rx, m1l, tx, &tx_l, eth, &eth_l);
        CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_EAPOL_M3, "MixedAP: bridged+padded M1 accepted -> M3");
        /* Extract STA SNonce from M2 (24B hdr + 8B LLC + 17B = offset 49) */
        u8 snonce[32], ptk[48];
        memcpy(snonce, tx + 32u + 17u, 32u);
        t_derive_ptk_ref(sta + WIFI_OFF_PMK, sta_mac, bssid, anonce, snonce, 0u, ptk);
        /* Verify M2 MIC */
        u8 m2_ep[160], m2_mic[20];
        u32 m2_eplen = tx_l - 32u;
        memcpy(m2_ep, tx + 32u, m2_eplen);
        u8 m2_rx_mic[16]; memcpy(m2_rx_mic, m2_ep + 81u, 16u);
        memset(m2_ep + 81u, 0, 16u);
        mc_hmac_sha1(ptk, 16u, m2_ep, m2_eplen, m2_mic);
        CHECK_MEM(m2_mic, m2_rx_mic, 16, "MixedAP: M2 HMAC-SHA1 MIC valid");

        /* Build large M3 (160B plaintext -> 168B wrapped, > old 136B limit!) containing:
         *   26B RSN IE + 94B vendor dummy KDE + 40B 32-byte TKIP GTK KDE (tk + mic_key) */
        u8 kd_plain[160], kd_wrap[168];
        memset(kd_plain, 0, sizeof(kd_plain));
        memcpy(kd_plain, rsn_mixed, 26u);
        kd_plain[26] = 0xDDu; kd_plain[27] = 92u; /* 94B padding KDE */
        u32 go = 120u;
        kd_plain[go + 0] = 0xDDu; kd_plain[go + 1] = 38u; /* 4 + 2 + 32 */
        kd_plain[go + 2] = 0x00u; kd_plain[go + 3] = 0x0Fu; kd_plain[go + 4] = 0xACu; kd_plain[go + 5] = 0x01u;
        kd_plain[go + 6] = 0x01u; kd_plain[go + 7] = 0x00u;
        const u8 tk[16]     = { 0x12,0x34,0x56,0x78,0x90,0xab,0xcd,0xef, 0x12,0x34,0x56,0x78,0x90,0xab,0xcd,0xef };
        const u8 mic_key[8] = { 0xa1,0xb2,0xc3,0xd4,0xe5,0xf6,0x07,0x18 };
        memcpy(kd_plain + go + 8u,  tk, 16u);
        memcpy(kd_plain + go + 24u, mic_key, 8u);
        u32 wl = mc_aes_key_wrap(ptk + 16u, kd_plain, 20u, kd_wrap);
        CHECK_EQ(wl, 168u, "MixedAP: large 168B M3 Key Data wrapped");

        replay[7] = 2u;
        u32 m3l = t_build_ap_eapol_frame(sta_mac, bssid, bridge_sa, EAPOL_KEY_DESC_RSN,
                                         WPA2_M3_INFO, 16u, replay, anonce, kd_wrap, wl, ptk, 0, 6u, rx);
        ev = mc_wifi_handle_rx(sta, rx, m3l, tx, &tx_l, eth, &eth_l);
        CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_CONNECTED, "MixedAP: 168B padded M3 -> CONNECTED");
        CHECK((sta[WIFI_OFF_FLAGS] & WIFI_FLG_GTK_VALID) != 0u, "MixedAP: TKIP GTK installed");

        /* Feed the same Python-encrypted broadcast TKIP frame into mc_wifi_handle_rx -> Ethernet ARP! */
        const u8 tkip_bcast[66] = {
            0x08,0x42,0x00,0x00, 0xff,0xff,0xff,0xff,0xff,0xff,
            0x02,0x03,0x04,0x05,0x06,0x07, 0x02,0x03,0x04,0x05,0x06,0x07, 0x10,0x00,
            0x55,0x75,0x66,0x60, 0x44,0x33,0x22,0x11,
            0x99,0xe1,0x54,0x61,0x4d,0x08,0x4c,0xe6,0x19,0x0b,0x93,0x27,0xc9,0x0f,0x31,0x0f,
            0x4a,0x22,0x57,0x48,0x7a,0x4c,0xb7,0x69,0x2a,0xf6,0x9a,0xa0,0xfe,0x90,0xa3,0x39,0x04,0x36
        };
        ev = mc_wifi_handle_rx(sta, tkip_bcast, sizeof(tkip_bcast), tx, &tx_l, eth, &eth_l);
        CHECK_EQ((u32)ev, 1u, "MixedAP: STA decrypted broadcast TKIP GTK frame");
        CHECK_EQ(eth_l, 28u, "MixedAP: decrypted eth len == 14 + 14");
        CHECK(eth[12] == 0x08u && eth[13] == 0x06u, "MixedAP: decrypted ARP ethertype");
        CHECK_MEM(eth + 14u, "TKIP-ARP-TEST!", 14, "MixedAP: broadcast TKIP payload exact");
        CHECK_EQ((u32)mc_wifi_handle_rx(sta, tkip_bcast, sizeof(tkip_bcast), tx, &tx_l, eth, &eth_l), 0u,
                 "M28: replayed group frame rejected");

        /* Retransmitted M3 in WIFI_ST_CONNECTED -> STA stays CONNECTED and sends plaintext M4 */
        tx_l = 0u;
        ev = mc_wifi_handle_rx(sta, rx, m3l, tx, &tx_l, eth, &eth_l);
        CHECK_EQ((u32)ev, 3u, "MixedAP: retransmitted M3 answered");
        CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_CONNECTED, "MixedAP: stays CONNECTED after re-M3");
        CHECK(tx_l >= 131u && !(tx[1] & WLAN_FC1_PROTECTED), "MixedAP: re-M3 reply M4 is unencrypted");
        CHECK_EQ((u32)mc_wifi_handle_rx(sta, tkip_bcast, sizeof(tkip_bcast), tx, &tx_l, eth, &eth_l), 0u,
                 "M28: re-M3 with the same GTK does not reopen group replay");
        t_pass("WPA/WPA2 Mixed (TKIP GTK RX) + 168B M3 + Bridged SA + Padding + Re-M3");
    }

    /* 4. WPA1-PSK (Vendor IE 00:50:F2:01, CCMP Pairwise, Desc 254) + 802.11g/n-Only AP (OFDM 6M + HT Cap) */
    {
        static u8 sta[WIFI_STATE_SIZE] ALIGN4;
        static u8 rx[512] ALIGN4;
        static u8 tx[512] ALIGN4;
        static u8 eth[512] ALIGN4;
        const u8 sta_mac[6] = { 0x02,0x21,0x22,0x23,0x24,0x25 };
        const u8 bssid[6]   = { 0x02,0xB1,0xB2,0xB3,0xB4,0xB5 };

        /* 4A: 802.11g/n-only AP: Basic 6/12/24M, NO 11b rates, Ext contains 0xFF (BSS_MEMBERSHIP_HT) */
        const u8 rates_ofdm[10] = { 0x01,8, 0x8C,0x12,0x98,0x24, 0xB0,0x48,0x60,0x6C };
        const u8 ext_htreq[3]   = { 0x32,1, 0xFF };
        const u8 rsn_ccmp[22]   = {
            0x30,20, 0x01,0x00, 0x00,0x0F,0xAC,0x04, 0x01,0x00, 0x00,0x0F,0xAC,0x04,
            0x01,0x00, 0x00,0x0F,0xAC,0x02, 0x00,0x00
        };
        u32 blen = t_build_custom_beacon(bssid, "OfdmOnlyN", 11, 0x0411,
                                         rates_ofdm, sizeof(rates_ofdm), ext_htreq, sizeof(ext_htreq),
                                         rsn_ccmp, sizeof(rsn_ccmp), NULL, 0, rx);
        u8 ch = 0, grp = 0, akm = 0, caps = 0; u16 br = 0, sr = 0;
        CHECK_EQ(mc_wifi_parse_beacon_ies(rx, blen, &ch, &grp, &akm, &caps, &br, &sr), 1u, "OFDM-N: Beacon parsed");
        CHECK((caps & WIFI_APCAP_OFDM) != 0u, "OFDM-N: detected OFDM-only AP");
        CHECK((caps & WIFI_APCAP_REQ_HT) != 0u, "OFDM-N: detected require-HT (0xFF)");

        mc_wifi_init(sta, sta_mac, WIFI_MODE_STA, (const u8 *)"OfdmOnlyN", 9, (const u8 *)"ofdmpass123", 11);
        u32 tx_l = 0, eth_l = 0;
        mc_wifi_handle_rx(sta, rx, blen, tx, &tx_l, eth, &eth_l);
        memset(rx, 0, 30u); rx[0] = WLAN_SUB_AUTH;
        memcpy(rx + 4, sta_mac, 6); memcpy(rx + 10, bssid, 6); memcpy(rx + 16, bssid, 6); rx[26] = 2u;
        mc_wifi_handle_rx(sta, rx, 30u, tx, &tx_l, eth, &eth_l);
        u32 ie_l = 0;
        const u8 *ie_r = t_find_ie(tx, tx_l, 28u, 0x01u, &ie_l);
        CHECK(ie_r != NULL && ie_l == 8u && ie_r[0] == 0x8Cu && ie_r[2] == 0x98u && ie_r[4] == 0xB0u,
              "OFDM-N: AssocReq Tag 1 has OFDM rates only + mirrored basic 6/12/24M");
        const u8 *ie_ht = t_find_ie(tx, tx_l, 28u, 45u, &ie_l);
        CHECK(ie_ht != NULL && ie_l == 26u && ie_ht[3] == 0xFFu,
              "OFDM-N: AssocReq includes 26B HT Capabilities IE (MCS0-7)");

        /* 4B: Legacy WPA1-PSK (Vendor IE 00:50:F2:01, Group=TKIP, Pairwise=CCMP, Desc 254) */
        const u8 rates_b[10] = { 0x01,8, 0x82,0x84,0x8B,0x96, 0x0C,0x12,0x18,0x24 };
        const u8 wpa1_ie[24] = {
            0xDD,22, 0x00,0x50,0xF2,0x01, 0x01,0x00,
            0x00,0x50,0xF2,0x02, /* Group = TKIP */
            0x01,0x00, 0x00,0x50,0xF2,0x04, /* Pairwise = CCMP */
            0x01,0x00, 0x00,0x50,0xF2,0x02  /* AKM = PSK */
        };
        blen = t_build_custom_beacon(bssid, "OldWpa1", 1, 0x0411,
                                     rates_b, sizeof(rates_b), NULL, 0,
                                     wpa1_ie, sizeof(wpa1_ie), NULL, 0, rx);
        mc_wifi_init(sta, sta_mac, WIFI_MODE_STA, (const u8 *)"OldWpa1", 7, (const u8 *)"wpa1pass123", 11);
        mc_wifi_handle_rx(sta, rx, blen, tx, &tx_l, eth, &eth_l);
        memset(rx, 0, 30u); rx[0] = WLAN_SUB_AUTH;
        memcpy(rx + 4, sta_mac, 6); memcpy(rx + 10, bssid, 6); memcpy(rx + 16, bssid, 6); rx[26] = 2u;
        mc_wifi_handle_rx(sta, rx, 30u, tx, &tx_l, eth, &eth_l);
        const u8 *ie_w1 = t_find_ie(tx, tx_l, 28u, 0xDDu, &ie_l);
        CHECK(ie_w1 != NULL && ie_l == 22u && ie_w1[3] == 0x01u, "WPA1: AssocReq sends Vendor IE 00:50:F2:01");
        memset(rx, 0, 30u); rx[0] = WLAN_SUB_ASSOC_RESP;
        memcpy(rx + 4, sta_mac, 6); memcpy(rx + 10, bssid, 6); memcpy(rx + 16, bssid, 6); rx[28] = 1u;
        mc_wifi_handle_rx(sta, rx, 30u, tx, &tx_l, eth, &eth_l);

        u8 anonce[32], snonce[32], ptk[48], replay[8] = {0,0,0,0,0,0,0,1};
        for (u32 i = 0; i < 32u; i++) anonce[i] = (u8)(0x50 + i);
        u32 m1l = t_build_ap_eapol_frame(sta_mac, bssid, bssid, EAPOL_KEY_DESC_WPA1,
                                         WPA2_M1_INFO, 16u, replay, anonce, NULL, 0, NULL, 0, 0, rx);
        mc_wifi_handle_rx(sta, rx, m1l, tx, &tx_l, eth, &eth_l);
        CHECK_EQ(tx[32u + 4u], EAPOL_KEY_DESC_WPA1, "WPA1: M2 uses EAPOL desc type 254");
        memcpy(snonce, tx + 32u + 17u, 32u);
        t_derive_ptk_ref(sta + WIFI_OFF_PMK, sta_mac, bssid, anonce, snonce, 0u, ptk);
        /* WPA1 M3: plaintext WPA1 IE, no SECURE/ENCRYPTED bit */
        replay[7] = 2u;
        u16 wpa1_m3_info = (u16)(WPA2_KEY_INFO_MIC | WPA2_KEY_INFO_ACK | WPA2_KEY_INFO_INSTALL |
                                 WPA2_KEY_INFO_PAIRWISE | WPA2_KEY_INFO_VER_AES);
        u32 m3l = t_build_ap_eapol_frame(sta_mac, bssid, bssid, EAPOL_KEY_DESC_WPA1,
                                         wpa1_m3_info, 16u, replay, anonce, wpa1_ie, 24u, ptk, 0, 0, rx);
        mc_wifi_handle_rx(sta, rx, m3l, tx, &tx_l, eth, &eth_l);
        CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_CONNECTED, "WPA1: M3 -> CONNECTED");
        u16 m4_kinfo = (u16)(((u16)tx[32u + 5u] << 8) | tx[32u + 6u]);
        CHECK_EQ((u32)(m4_kinfo & WPA2_KEY_INFO_SECURE), 0u, "WPA1: M4 clears SECURE bit");
        /* WPA1 Group Key M1 (raw 32B TKIP GTK wrapped with AES-KW) -> STA installs GTK */
        u8 gtk32[32], gtk_wrap[40];
        for (u32 i = 0; i < 32u; i++) gtk32[i] = (u8)(0x70 + i);
        mc_aes_key_wrap(ptk + 16u, gtk32, 4u, gtk_wrap);
        replay[7] = 3u;
        u16 g1_info = (u16)(WPA2_KEY_INFO_MIC | WPA2_KEY_INFO_ACK | WPA2_KEY_INFO_SECURE |
                            WPA2_KEY_INFO_VER_AES | (1u << 4));
        u32 g1l = t_build_ap_eapol_frame(sta_mac, bssid, bssid, EAPOL_KEY_DESC_WPA1,
                                         g1_info, 32u, replay, anonce, gtk_wrap, 40u, ptk, 0, 0, rx);
        mc_wifi_handle_rx(sta, rx, g1l, tx, &tx_l, eth, &eth_l);
        CHECK((sta[WIFI_OFF_FLAGS] & WIFI_FLG_GTK_VALID) != 0u, "WPA1: Group Key M1 installed 32B TKIP GTK");
        CHECK_MEM(sta + WIFI_OFF_GTK, gtk32, 16, "WPA1: GTK matches exact");
        t_pass("802.11g/n-Only OFDM+HT Cap & Legacy WPA1-PSK (Desc 254 + Group Key M1)");
    }

    /* 5. WPA2-PSK-SHA256 (AKM 06, Key Desc Ver 3, AES-CMAC) + 802.11w PMF Protected Deauth */
    {
        static u8 sta[WIFI_STATE_SIZE] ALIGN4;
        static u8 rx[512] ALIGN4;
        static u8 tx[512] ALIGN4;
        static u8 eth[512] ALIGN4;
        const u8 sta_mac[6] = { 0x02,0x31,0x32,0x33,0x34,0x35 };
        const u8 bssid[6]   = { 0x02,0xC1,0xC2,0xC3,0xC4,0xC5 };
        const u8 rates_b[10] = { 0x01,8, 0x82,0x84,0x8B,0x96, 0x0C,0x12,0x18,0x24 };
        /* RSN IE: Group=CCMP, Pairwise=CCMP, AKM=PSK-SHA256(06), RSN Caps=0x00C0 (MFPC|MFPR) */
        const u8 rsn_pmf[22] = {
            0x30,20, 0x01,0x00, 0x00,0x0F,0xAC,0x04, 0x01,0x00, 0x00,0x0F,0xAC,0x04,
            0x01,0x00, 0x00,0x0F,0xAC,0x06, 0xC0,0x00
        };
        mc_wifi_init(sta, sta_mac, WIFI_MODE_STA, (const u8 *)"PmfRouter", 9, (const u8 *)"pmfsecret99", 11);
        u32 blen = t_build_custom_beacon(bssid, "PmfRouter", 6, 0x0411,
                                         rates_b, sizeof(rates_b), NULL, 0,
                                         rsn_pmf, sizeof(rsn_pmf), NULL, 0, rx);
        u32 tx_l = 0, eth_l = 0;
        mc_wifi_handle_rx(sta, rx, blen, tx, &tx_l, eth, &eth_l);
        memset(rx, 0, 30u); rx[0] = WLAN_SUB_AUTH;
        memcpy(rx + 4, sta_mac, 6); memcpy(rx + 10, bssid, 6); memcpy(rx + 16, bssid, 6); rx[26] = 2u;
        mc_wifi_handle_rx(sta, rx, 30u, tx, &tx_l, eth, &eth_l);
        u32 ie_l = 0;
        const u8 *ie_r = t_find_ie(tx, tx_l, 28u, 0x30u, &ie_l);
        CHECK(ie_r != NULL && ie_r[17] == 0x06u && (ie_r[18] & 0x80u) != 0u,
              "PMF-SHA256: AssocReq advertises AKM 06 + MFPC");
        memset(rx, 0, 30u); rx[0] = WLAN_SUB_ASSOC_RESP;
        memcpy(rx + 4, sta_mac, 6); memcpy(rx + 10, bssid, 6); memcpy(rx + 16, bssid, 6); rx[28] = 1u;
        mc_wifi_handle_rx(sta, rx, 30u, tx, &tx_l, eth, &eth_l);

        /* 4-Way Handshake with Key Desc Ver 3 (KDF-SHA256-384 + AES-CMAC MIC) + GTK + IGTK KDE */
        u8 anonce[32], snonce[32], ptk[48], replay[8] = {0,0,0,0,0,0,0,1};
        for (u32 i = 0; i < 32u; i++) anonce[i] = (u8)(0x80 + i);
        u16 m1_v3 = (u16)(WPA2_KEY_INFO_ACK | WPA2_KEY_INFO_PAIRWISE | WPA2_KEY_INFO_VER_CMAC);
        u32 m1l = t_build_ap_eapol_frame(sta_mac, bssid, bssid, EAPOL_KEY_DESC_RSN,
                                         m1_v3, 16u, replay, anonce, NULL, 0, NULL, 1, 0, rx);
        mc_wifi_handle_rx(sta, rx, m1l, tx, &tx_l, eth, &eth_l);
        CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_EAPOL_M3, "PMF-SHA256: M1(ver=3) -> M3");
        memcpy(snonce, tx + 32u + 17u, 32u);
        t_derive_ptk_ref(sta + WIFI_OFF_PMK, sta_mac, bssid, anonce, snonce, 1u, ptk);
        /* Verify M2 AES-128-CMAC MIC */
        u8 m2_ep[160], m2_mic[16], m2_rx_mic[16];
        u32 m2_eplen = tx_l - 32u;
        memcpy(m2_ep, tx + 32u, m2_eplen);
        memcpy(m2_rx_mic, m2_ep + 81u, 16u);
        memset(m2_ep + 81u, 0, 16u);
        mc_aes128_cmac(ptk, m2_ep, m2_eplen, m2_mic);
        CHECK_MEM(m2_mic, m2_rx_mic, 16, "PMF-SHA256: M2 AES-128-CMAC MIC valid");

        /* M3 with GTK KDE (24B) + IGTK KDE (30B) + padding -> 80B plaintext */
        u8 kd_p[80], kd_w[88], gtk16[16], igtk16[16];
        memset(kd_p, 0, sizeof(kd_p));
        for (u32 i = 0; i < 16u; i++) { gtk16[i] = (u8)(0x10 + i); igtk16[i] = (u8)(0x90 + i); }
        memcpy(kd_p, rsn_pmf, 22u);
        kd_p[22] = 0xDDu; kd_p[23] = 22u;
        kd_p[24] = 0x00u; kd_p[25] = 0x0Fu; kd_p[26] = 0xACu; kd_p[27] = 0x01u;
        kd_p[28] = 0x01u; kd_p[29] = 0x00u;
        memcpy(kd_p + 30u, gtk16, 16u);
        /* IGTK KDE at +46: DD 28 00 0F AC 09 <KeyID=4,0> <IPN 6B> <IGTK 16B> */
        kd_p[46] = 0xDDu; kd_p[47] = 28u;
        kd_p[48] = 0x00u; kd_p[49] = 0x0Fu; kd_p[50] = 0xACu; kd_p[51] = 0x09u;
        kd_p[52] = 0x04u; kd_p[53] = 0x00u;
        memcpy(kd_p + 60u, igtk16, 16u);
        kd_p[76] = 0xDDu;
        u32 wl = mc_aes_key_wrap(ptk + 16u, kd_p, 10u, kd_w);
        replay[7] = 2u;
        u16 m3_v3 = (u16)(WPA2_KEY_INFO_ENC_DATA | WPA2_KEY_INFO_SECURE | WPA2_KEY_INFO_MIC |
                          WPA2_KEY_INFO_ACK | WPA2_KEY_INFO_INSTALL | WPA2_KEY_INFO_PAIRWISE |
                          WPA2_KEY_INFO_VER_CMAC);
        u32 m3l = t_build_ap_eapol_frame(sta_mac, bssid, bssid, EAPOL_KEY_DESC_RSN,
                                         m3_v3, 16u, replay, anonce, kd_w, wl, ptk, 1, 0, rx);
        mc_wifi_handle_rx(sta, rx, m3l, tx, &tx_l, eth, &eth_l);
        CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_CONNECTED, "PMF-SHA256: M3(ver=3) -> CONNECTED");
        CHECK_MEM(sta + WIFI_OFF_GTK, gtk16, 16, "PMF-SHA256: GTK exact");

        /* Forged plaintext Deauth MUST be ignored when PMF is active */
        u8 deauth[64];
        memset(deauth, 0, sizeof(deauth));
        deauth[0] = WLAN_SUB_DEAUTH; deauth[1] = 0u;
        memcpy(deauth + 4, sta_mac, 6); memcpy(deauth + 10, bssid, 6); memcpy(deauth + 16, bssid, 6);
        deauth[24] = 7u; deauth[25] = 0u;
        mc_wifi_handle_rx(sta, deauth, 26u, tx, &tx_l, eth, &eth_l);
        CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_CONNECTED, "PMF-SHA256: forged plaintext Deauth ignored");

        /* Genuine CCMP-protected Management Deauth (Priority=0x10) MUST be accepted */
        deauth[1] = WLAN_FC1_PROTECTED;
        const u8 pn_m[6] = { 1,0,0,0,0,0 };
        const u8 rsn_body[2] = { 6u, 0u };
        u32 clen = mc_ccmp_encrypt(ptk + 32u, deauth, pn_m, rsn_body, 2u, deauth + 24u);
        i32 ev = mc_wifi_handle_rx(sta, deauth, 24u + clen, tx, &tx_l, eth, &eth_l);
        CHECK_EQ((u32)ev, 3u, "PMF-SHA256: protected Deauth decrypted & accepted");
        CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_AUTH, "PMF-SHA256: STA re-auths after valid protected Deauth");
        t_pass("WPA2-PSK-SHA256 (Ver 3 CMAC/KDF256) + 802.11w PMF (IGTK + Protected Deauth)");
    }

    /* 6. WPA3-Personal SAE Group 19 End-to-End: Hunting-and-Pecking + H2E SSWU + Anti-Clogging Token */
    for (u32 use_h2e = 0u; use_h2e < 2u; use_h2e++) {
        static u8 sta[WIFI_STATE_SIZE] ALIGN4;
        static u8 ap_sae[384] ALIGN4;
        static u8 rx[512] ALIGN4;
        static u8 tx[512] ALIGN4;
        static u8 eth[512] ALIGN4;
        const u8 sta_mac[6] = { 0x02,0x41,0x42,0x43,0x44,0x45 };
        const u8 bssid[6]   = { 0x02,0xD1,0xD2,0xD3,0xD4,0xD5 };
        const u8 rates_b[10] = { 0x01,8, 0x82,0x84,0x8B,0x96, 0x0C,0x12,0x18,0x24 };
        /* RSN IE: AKM=00:0F:AC:08 (SAE), MFPC|MFPR (0x00C0) */
        const u8 rsn_sae[22] = {
            0x30,20, 0x01,0x00, 0x00,0x0F,0xAC,0x04, 0x01,0x00, 0x00,0x0F,0xAC,0x04,
            0x01,0x00, 0x00,0x0F,0xAC,0x08, 0xC0,0x00
        };
        const u8 rsnxe_h2e[3] = { 0xF4u, 0x01u, 0x20u };
        mc_wifi_init(sta, sta_mac, WIFI_MODE_STA, (const u8 *)"Wpa3Net", 7, (const u8 *)"dragonfly2026", 13);
        u32 blen = t_build_custom_beacon(bssid, "Wpa3Net", 6, 0x0411,
                                         rates_b, sizeof(rates_b), NULL, 0,
                                         rsn_sae, sizeof(rsn_sae),
                                         use_h2e ? rsnxe_h2e : NULL, use_h2e ? 3u : 0u, rx);
        u32 tx_l = 0, eth_l = 0;
        i32 ev = mc_wifi_handle_rx(sta, rx, blen, tx, &tx_l, eth, &eth_l);
        CHECK_EQ((u32)ev, 3u, "WPA3-SAE: Beacon -> SAE Commit");
        CHECK_EQ((u32)(tx[24] | ((u32)tx[25] << 8)), 3u, "WPA3-SAE: Auth algo == 3 (SAE)");
        CHECK_EQ((u32)(tx[26] | ((u32)tx[27] << 8)), 1u, "WPA3-SAE: Auth seq == 1 (Commit)");
        CHECK_EQ((u32)(tx[28] | ((u32)tx[29] << 8)), use_h2e ? 126u : 0u, "WPA3-SAE: Commit status (0=HnP / 126=H2E)");
        CHECK_EQ(tx_l, 30u + 98u, "WPA3-SAE: Commit frame len == 128B");

        /* Step A: AP challenges with Anti-Clogging Token (status 76) */
        const u8 tok16[16] = { 0xA1,0xA2,0xA3,0xA4,0xA5,0xA6,0xA7,0xA8, 0xB1,0xB2,0xB3,0xB4,0xB5,0xB6,0xB7,0xB8 };
        memset(rx, 0, 64u);
        rx[0] = WLAN_SUB_AUTH; memcpy(rx + 4, sta_mac, 6); memcpy(rx + 10, bssid, 6); memcpy(rx + 16, bssid, 6);
        rx[24] = 3u; rx[26] = 1u; rx[28] = 76u; rx[30] = 19u;
        u32 act_len;
        if (use_h2e) {
            rx[32] = 255u; rx[33] = 17u; rx[34] = 93u;
            memcpy(rx + 35u, tok16, 16u);
            act_len = 51u;
        } else {
            memcpy(rx + 32u, tok16, 16u);
            act_len = 48u;
        }
        ev = mc_wifi_handle_rx(sta, rx, act_len, tx, &tx_l, eth, &eth_l);
        CHECK_EQ((u32)ev, 3u, "WPA3-SAE: STA retried Commit with Anti-Clogging Token");
        u8 sta_commit_clean[98];
        if (use_h2e) {
            CHECK_EQ(tx_l, 30u + 98u + 19u, "WPA3-H2E: Commit includes 19B ACT container suffix");
            CHECK(tx[30u + 98u] == 255u && tx[30u + 100u] == 93u, "WPA3-H2E: ACT container ext=93");
            CHECK_MEM(tx + 30u + 101u, tok16, 16, "WPA3-H2E: ACT token echoed exact");
            memcpy(sta_commit_clean, tx + 30u, 98u);
        } else {
            CHECK_EQ(tx_l, 30u + 98u + 16u, "WPA3-HnP: Commit includes 16B ACT prefix");
            CHECK_MEM(tx + 32u, tok16, 16, "WPA3-HnP: ACT token echoed exact");
            sta_commit_clean[0] = 19u; sta_commit_clean[1] = 0u;
            memcpy(sta_commit_clean + 2u, tx + 32u + 16u, 96u);
        }

        /* Step B: Mock AP runs peer SAE side and derives AP PMK + PMKID */
        u8 ap_rand[32], ap_mask[32], ap_pmk[32], ap_pmkid[16];
        for (u32 i = 0; i < 32u; i++) { ap_rand[i] = (u8)(0x21 + i * 3u); ap_mask[i] = (u8)(0x43 + i * 5u); }
        memset(ap_sae, 0, sizeof(ap_sae));
        CHECK_EQ(mc_sae_prepare_commit(ap_sae, bssid, sta_mac, (const u8 *)"Wpa3Net", 7,
                                       (const u8 *)"dragonfly2026", 13, use_h2e, ap_rand, ap_mask),
                 1u, "WPA3-SAE: AP prepared Commit");
        CHECK_EQ((u32)mc_sae_process_commit(ap_sae, sta_commit_clean, 98u, ap_pmk, ap_pmkid),
                 0u, "WPA3-SAE: AP processed STA Commit");

        /* Feed AP Commit -> STA derives PMK + returns STA Confirm */
        memset(rx, 0, 140u);
        rx[0] = WLAN_SUB_AUTH; memcpy(rx + 4, sta_mac, 6); memcpy(rx + 10, bssid, 6); memcpy(rx + 16, bssid, 6);
        rx[24] = 3u; rx[26] = 1u; rx[28] = use_h2e ? 126u : 0u;
        u32 ap_cb = mc_sae_build_commit_body(ap_sae, rx + 30u, 110u);
        CHECK_EQ(ap_cb, 98u, "WPA3-SAE: AP Commit body == 98B");
        ev = mc_wifi_handle_rx(sta, rx, 30u + ap_cb, tx, &tx_l, eth, &eth_l);
        CHECK_EQ((u32)ev, 3u, "WPA3-SAE: STA processed AP Commit -> STA Confirm");
        CHECK_EQ((u32)(tx[26] | ((u32)tx[27] << 8)), 2u, "WPA3-SAE: Auth seq == 2 (Confirm)");
        CHECK_MEM(sta + WIFI_OFF_PMK, ap_pmk, 32, "WPA3-SAE: STA and AP derived IDENTICAL 32B PMK!");

        /* AP verifies STA Confirm (and rejects 1-bit tamper) */
        CHECK_EQ(mc_sae_verify_confirm(ap_sae, tx + 30u, tx_l - 30u), 1u, "WPA3-SAE: AP verified STA Confirm");
        tx[35] ^= 0x80u;
        CHECK_EQ(mc_sae_verify_confirm(ap_sae, tx + 30u, tx_l - 30u), 0u, "WPA3-SAE: tampered Confirm rejected");

        /* Feed AP Confirm -> STA enters ASSOC and sends AssocReq (with RSNXE for H2E!) */
        memset(rx, 0, 80u);
        rx[0] = WLAN_SUB_AUTH; memcpy(rx + 4, sta_mac, 6); memcpy(rx + 10, bssid, 6); memcpy(rx + 16, bssid, 6);
        rx[24] = 3u; rx[26] = 2u; rx[28] = 0u;
        u32 ap_cf = mc_sae_build_confirm_body(ap_sae, rx + 30u, 48u);
        CHECK_EQ(ap_cf, 34u, "WPA3-SAE: AP Confirm body == 34B");
        ev = mc_wifi_handle_rx(sta, rx, 30u + ap_cf, tx, &tx_l, eth, &eth_l);
        CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_ASSOC, "WPA3-SAE: AP Confirm verified -> ASSOC");
        u32 ie_l = 0;
        const u8 *ie_r = t_find_ie(tx, tx_l, 28u, 0x30u, &ie_l);
        CHECK(ie_r != NULL && ie_r[17] == 0x08u, "WPA3-SAE: AssocReq advertises AKM 08 (SAE)");
        const u8 *ie_xe = t_find_ie(tx, tx_l, 28u, 0xF4u, &ie_l);
        if (use_h2e) CHECK(ie_xe != NULL && ie_l == 1u && ie_xe[0] == 0x20u, "WPA3-H2E: AssocReq includes RSNXE");
        else         CHECK(ie_xe == NULL, "WPA3-HnP: AssocReq omits RSNXE");

        /* AssocResp + 4-Way Handshake (Key Descriptor Version 0 = AKM-defined -> KDF-SHA256 + AES-CMAC) */
        memset(rx, 0, 30u); rx[0] = WLAN_SUB_ASSOC_RESP;
        memcpy(rx + 4, sta_mac, 6); memcpy(rx + 10, bssid, 6); memcpy(rx + 16, bssid, 6); rx[28] = 1u;
        mc_wifi_handle_rx(sta, rx, 30u, tx, &tx_l, eth, &eth_l);
        u8 anonce[32], snonce[32], ptk[48], replay[8] = {0,0,0,0,0,0,0,1};
        for (u32 i = 0; i < 32u; i++) anonce[i] = (u8)(0x60 + i + use_h2e);
        u16 m1_v0 = (u16)(WPA2_KEY_INFO_ACK | WPA2_KEY_INFO_PAIRWISE | WPA2_KEY_INFO_VER_AKM);
        u32 m1l = t_build_ap_eapol_frame(sta_mac, bssid, bssid, EAPOL_KEY_DESC_RSN,
                                         m1_v0, 16u, replay, anonce, NULL, 0, NULL, 1, 0, rx);
        mc_wifi_handle_rx(sta, rx, m1l, tx, &tx_l, eth, &eth_l);
        CHECK_EQ((u32)(tx[32u + 6u] & 7u), 0u, "WPA3-SAE: M2 uses Key Descriptor Version 0");
        memcpy(snonce, tx + 32u + 17u, 32u);
        t_derive_ptk_ref(ap_pmk, sta_mac, bssid, anonce, snonce, 1u, ptk);
        /* Verify M2 CMAC MIC using AP's independently derived SAE PMK! */
        u8 m2_ep[160], m2_mic[16], m2_rx_mic[16];
        u32 m2_eplen = tx_l - 32u;
        memcpy(m2_ep, tx + 32u, m2_eplen);
        memcpy(m2_rx_mic, m2_ep + 81u, 16u);
        memset(m2_ep + 81u, 0, 16u);
        mc_aes128_cmac(ptk, m2_ep, m2_eplen, m2_mic);
        CHECK_MEM(m2_mic, m2_rx_mic, 16, "WPA3-SAE: M2 CMAC MIC matches AP-derived SAE PTK!");

        u8 kd_p[48], kd_w[56], gtk16[16];
        memset(kd_p, 0, sizeof(kd_p));
        for (u32 i = 0; i < 16u; i++) gtk16[i] = (u8)(0xC0 + i);
        memcpy(kd_p, rsn_sae, 22u);
        kd_p[22] = 0xDDu; kd_p[23] = 22u;
        kd_p[24] = 0x00u; kd_p[25] = 0x0Fu; kd_p[26] = 0xACu; kd_p[27] = 0x01u;
        kd_p[28] = 0x01u; kd_p[29] = 0x00u;
        memcpy(kd_p + 30u, gtk16, 16u);
        kd_p[46] = 0xDDu;
        u32 wl = mc_aes_key_wrap(ptk + 16u, kd_p, 6u, kd_w);
        replay[7] = 2u;
        u16 m3_v0 = (u16)(WPA2_KEY_INFO_ENC_DATA | WPA2_KEY_INFO_SECURE | WPA2_KEY_INFO_MIC |
                          WPA2_KEY_INFO_ACK | WPA2_KEY_INFO_INSTALL | WPA2_KEY_INFO_PAIRWISE |
                          WPA2_KEY_INFO_VER_AKM);
        u32 m3l = t_build_ap_eapol_frame(sta_mac, bssid, bssid, EAPOL_KEY_DESC_RSN,
                                         m3_v0, 16u, replay, anonce, kd_w, wl, ptk, 1, 0, rx);
        mc_wifi_handle_rx(sta, rx, m3l, tx, &tx_l, eth, &eth_l);
        CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_CONNECTED, "WPA3-SAE: full handshake -> CONNECTED!");
        CHECK_MEM(sta + WIFI_OFF_GTK, gtk16, 16, "WPA3-SAE: GTK unwrapped exact!");
        t_pass(use_h2e ? "WPA3-Personal SAE Group 19 H2E (SSWU + ACT Container + Ver0 4-Way)"
                       : "WPA3-Personal SAE Group 19 HnP (ACT Prefix + Ver0 4-Way)");
    }

    /* 7. Unicast DHCP Default + Missing Opt 54 Fallback + Broadcast Fallback + Best-RSSI + BSSID Blacklist + CLI */
    {
        static u8 cli[NET_STATE_SIZE] ALIGN4;
        static u8 eth_a[512] ALIGN4;
        static u8 eth_b[512] ALIGN4;
        static u8 app_b[64] ALIGN4;
        const u8 cli_mac[6] = { 0x02,0x50,0x4B,0x49,0x4F,0x01 };
        const u8 srv_mac[6] = { 0x02,0xEE,0xDD,0xCC,0xBB,0xAA };

        mc_net_init(cli, cli_mac, 0u);
        u32 dlen = mc_net_build_dhcp(cli, DHCP_MSG_DISCOVER, eth_a);
        CHECK_EQ(dlen, 42u + 300u, "DHCP-UC: DISCOVER len");
        CHECK_EQ(eth_a[42u + 10u], 0x00u, "DHCP-UC: default flags == 0x00 (unicast)");

        /* Craft DHCP OFFER WITHOUT Option 54 (Server Identifier) -> must fall back to src_ip */
        u8 offer[276];
        memset(offer, 0, sizeof(offer));
        offer[0] = 2u; offer[1] = 1u; offer[2] = 6u;
        memcpy(offer + 4u, eth_a + 46u, 4u); /* matching XID */
        wr_le32(offer + 16u, 0x0A01A8C0u);   /* yiaddr = 192.168.1.10 */
        memcpy(offer + 28u, cli_mac, 6u);
        offer[236] = 0x63; offer[237] = 0x82; offer[238] = 0x53; offer[239] = 0x63;
        u32 o = 240u;
        offer[o++] = 53; offer[o++] = 1; offer[o++] = DHCP_MSG_OFFER;
        offer[o++] = 1;  offer[o++] = 4; offer[o++] = 255; offer[o++] = 255; offer[o++] = 255; offer[o++] = 0;
        offer[o++] = 3;  offer[o++] = 4; offer[o++] = 192; offer[o++] = 168; offer[o++] = 1; offer[o++] = 1;
        offer[o++] = 255;
        /* Wrap in Ethernet+IPv4+UDP with src_ip = 192.168.1.1 (0x0101A8C0) */
        static u8 fake_srv[NET_STATE_SIZE] ALIGN4;
        mc_net_init(fake_srv, srv_mac, 1u);
        wr_le32(fake_srv + NET_OFF_IP, 0x0101A8C0u);
        u32 ulen = mc_net_build_udp(fake_srv, cli_mac, 0x0A01A8C0u, 67u, 68u, offer, sizeof(offer), eth_b);
        u32 tx_l = 0, app_l = 0, app_sk = 0;
        i32 ev = mc_net_rx_eth(cli, eth_b, ulen, 100u, eth_a, &tx_l, app_b, &app_l, &app_sk);
        CHECK_EQ((u32)ev, 3u, "DHCP-UC: OFFER without Opt 54 accepted");
        CHECK_EQ(cli[NET_OFF_DHCP_STATE], DHCP_ST_REQUEST, "DHCP-UC: transitioned to REQUEST");
        CHECK_EQ(rd_le32(cli + NET_OFF_DHCP_SRV), 0x0101A8C0u, "DHCP-UC: dhcp_srv fell back to src_ip");

#if !defined(ARCH_ARM)
        /* Best-RSSI AP candidate selection across channels + CLI (RV32/Xtensa Wi-Fi HW runtime) */
        const u8 bssid_weak[6]   = { 0x02,0x01,0x01,0x01,0x01,0x01 };
        const u8 bssid_strong[6] = { 0x02,0x02,0x02,0x02,0x02,0x02 };
        const u8 rates_b[10] = { 0x01,8, 0x82,0x84,0x8B,0x96, 0x0C,0x12,0x18,0x24 };
        g_rptr_mqtt_brokers = 0x00u;
        g_rptr_wifi_ps = 0u;
        g_hal_tx_qn = 0; g_hal_tx_len = 0; g_hal_rx_len = 0;
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"MeshMulti", 9, (const u8 *)"", 0), 0u, "RSSI: start STA");
        /* Ch 1: inject weak AP (-82 dBm) -> should defer and keep scanning */
        g_mock_rssi = -82;
        g_hal_rx_len = t_build_custom_beacon(bssid_weak, "MeshMulti", 1, 0x0401,
                                             rates_b, sizeof(rates_b), NULL, 0, NULL, 0, NULL, 0, g_hal_rx_buf);
        mc_wifi_rt_poll(100u);
        CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_SCAN, "RSSI: weak AP (-82) deferred during sweep");
        /* Ch 6: inject stronger AP (-71 dBm) -> still < -68 so waits for sweep end */
        g_mock_rssi = -71;
        g_hal_rx_len = t_build_custom_beacon(bssid_strong, "MeshMulti", 6, 0x0401,
                                             rates_b, sizeof(rates_b), NULL, 0, NULL, 0, NULL, 0, g_hal_rx_buf);
        mc_wifi_rt_poll(200u);
        CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_SCAN, "RSSI: -71 AP recorded as best candidate");
        /* Sweep channels 1..14 (>13*350ms) -> commits best candidate (bssid_strong on ch 6)! */
        for (u32 step = 1u; step <= 16u; step++) {
            mc_wifi_rt_poll(200u + step * 400u);
            if (g_wifi_mac[WIFI_OFF_STATE] == WIFI_ST_AUTH) break;
        }
        CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_AUTH, "RSSI: sweep committed best AP -> AUTH");
        CHECK_MEM(g_wifi_mac + WIFI_OFF_BSSID, bssid_strong, 6, "RSSI: picked stronger BSSID (-71 over -82)");
        CHECK_EQ(g_mock_ch, 6u, "RSSI: tuned to stronger AP channel 6");

        /* Same open APs, but a password is configured: the runtime must not pick any of them */
        mc_wifi_rt_stop();
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"MeshMulti", 9, (const u8 *)"secret-pass", 11), 0u,
                 "RSSI: start STA with password");
        g_mock_rssi = -40;
        g_hal_rx_len = t_build_custom_beacon(bssid_strong, "MeshMulti", 6, 0x0401,
                                             rates_b, sizeof(rates_b), NULL, 0, NULL, 0, NULL, 0, g_hal_rx_buf);
        mc_wifi_rt_poll(300u);
        CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_SCAN, "RSSI: open AP ignored when a password is set");
        mc_wifi_rt_stop();
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"MeshMulti", 9, (const u8 *)"", 0), 0u, "RSSI: restart open STA");
        g_mock_rssi = -71;
        g_hal_rx_len = t_build_custom_beacon(bssid_strong, "MeshMulti", 6, 0x0401,
                                             rates_b, sizeof(rates_b), NULL, 0, NULL, 0, NULL, 0, g_hal_rx_buf);
        mc_wifi_rt_poll(200u);
        for (u32 step = 1u; step <= 16u; step++) {
            mc_wifi_rt_poll(200u + step * 400u);
            if (g_wifi_mac[WIFI_OFF_STATE] == WIFI_ST_AUTH) break;
        }

        /* Test CLI: wifi rate 6 / wifi status */
        u8 cli_out[160];
        u32 cl = mc_wifi_rt_cli((const u8 *)"wifi rate 6", 11u, 10000u, cli_out, sizeof(cli_out));
        CHECK(cl > 0u && g_mock_tx_rate == WIFI_TX_RATE_6M, "CLI: wifi rate 6 applied to HAL");
        cl = mc_wifi_rt_cli((const u8 *)"wifi status", 11u, 10000u, cli_out, sizeof(cli_out));
        CHECK(t_strfind((const char *)cli_out, cl, "rssi=-71") >= 0, "CLI: wifi status prints rssi");
        CHECK(t_strfind((const char *)cli_out, cl, "r=6") >= 0, "CLI: wifi status prints rate r=6");
        mc_wifi_rt_cli((const u8 *)"wifi rate 1", 11u, 10000u, cli_out, sizeof(cli_out));
        CHECK_EQ(g_mock_tx_rate, WIFI_TX_RATE_1M, "CLI: wifi rate 1 restored");

        /* Test DHCP unicast -> broadcast fallback on tries 3..5 */
        g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
        g_wifi_mac[WIFI_OFF_FLAGS] = 0u;
        g_wifi_net[NET_OFF_DHCP_STATE] = DHCP_ST_DISCOVER;
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        u32 t = 15000u;
        u8 seen_uc = 0, seen_bc = 0;
        for (u32 k = 0; k < 4u; k++) {
            g_hal_tx_qn = 0;
            mc_wifi_rt_poll(t);
            if (g_hal_tx_qn > 0u) {
                /* 802.11(24) + LLC(8) + IP(20) + UDP(8) + BOOTP_flags(10) = offset 70 */
                u8 fl = g_hal_tx_q[0][24u + 8u + 20u + 8u + 10u];
                if (k < 2u && fl == 0x00u) seen_uc++;
                if (k >= 2u && fl == 0x80u) seen_bc++;
            }
            t += 2100u;
        }
        CHECK(seen_uc >= 2u, "DHCP-FB: tries 1..2 sent unicast (0x00)");
        CHECK(seen_bc >= 1u, "DHCP-FB: try 3+ fell back to broadcast (0x80)");

        mc_wifi_rt_stop();
        g_mock_rssi = -50;
        g_mock_tx_rate = 0u;
#endif
        t_pass("Unicast DHCP + Opt54 Fallback + Broadcast Fallback + Best-RSSI + CLI");
    }
}

static void test_wifi_fixer_regressions(void) {
    /* 1. Mixed 802.11b/g/n AP picks 6 Mbps OFDM TX while keeping 11b+g AssocReq compat */
    {
        static u8 sta[WIFI_STATE_SIZE] ALIGN4;
        static u8 rx[512] ALIGN4;
        static u8 tx[512] ALIGN4;
        static u8 eth[512] ALIGN4;
        const u8 sta_mac[6] = { 0x02,0x31,0x32,0x33,0x34,0x35 };
        const u8 bssid[6]   = { 0x02,0xA1,0xA2,0xA3,0xA4,0xA5 };
        const u8 rates_mix[10] = { 0x01,8, 0x82,0x84,0x8B,0x96, 0x0C,0x12,0x18,0x24 };
        const u8 rates_b[6]    = { 0x01,4, 0x82,0x84,0x8B,0x96 };
        const u8 rsn_ccmp[22]  = {
            0x30,20, 0x01,0x00, 0x00,0x0F,0xAC,0x04, 0x01,0x00, 0x00,0x0F,0xAC,0x04,
            0x01,0x00, 0x00,0x0F,0xAC,0x02, 0x00,0x00
        };
        u32 blen = t_build_custom_beacon(bssid, "MikroTik", 11, 0x0411,
                                         rates_mix, sizeof(rates_mix), NULL, 0,
                                         rsn_ccmp, sizeof(rsn_ccmp), NULL, 0, rx);
        mc_wifi_init(sta, sta_mac, WIFI_MODE_STA, (const u8 *)"MikroTik", 8, (const u8 *)"pass12345", 9);
        u32 tx_l = 0u, eth_l = 0u;
        mc_wifi_handle_rx(sta, rx, blen, tx, &tx_l, eth, &eth_l);
        CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_AUTH, "MIXED-BG: Beacon matched -> AUTH");
        CHECK_EQ(sta[437u], WIFI_TX_RATE_1M, "MIXED-BG: AUTH/handshake stays on 1M basic rate on mixed 11b/g/n AP");
        CHECK_EQ(sta[382u] & WIFI_APCAP_OFDM, 0u, "MIXED-BG: AssocReq stays dual-rate compatible (not OFDM-only)");
        /* Open ASSOC_RESP upgrades data TX rate to 6M OFDM once connected */
        mc_wifi_init(sta, sta_mac, WIFI_MODE_STA, (const u8 *)"MikroTik", 8, NULL, 0);
        mc_wifi_handle_rx(sta, rx, blen, tx, &tx_l, eth, &eth_l);
        {
            u8 aresp[32];
            memset(aresp, 0, sizeof(aresp));
            aresp[0] = (u8)WLAN_SUB_AUTH;
            memcpy(aresp + 4u, sta_mac, 6u);
            memcpy(aresp + 10u, bssid, 6u);
            memcpy(aresp + 16u, bssid, 6u);
            mc_wifi_handle_rx(sta, aresp, 30u, tx, &tx_l, eth, &eth_l);
            aresp[0] = (u8)WLAN_SUB_ASSOC_RESP;
            aresp[28] = 1u; aresp[29] = 0xC0u;
            mc_wifi_handle_rx(sta, aresp, 30u, tx, &tx_l, eth, &eth_l);
            CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_CONNECTED, "MIXED-BG: reached CONNECTED");
            CHECK_EQ(sta[437u], WIFI_TX_RATE_6M, "MIXED-BG: 6M OFDM TX enabled once CONNECTED");
        }

        blen = t_build_custom_beacon(bssid, "Pure11b", 1, 0x0411,
                                     rates_b, sizeof(rates_b), NULL, 0,
                                     rsn_ccmp, sizeof(rsn_ccmp), NULL, 0, rx);
        mc_wifi_init(sta, sta_mac, WIFI_MODE_STA, (const u8 *)"Pure11b", 7, (const u8 *)"pass12345", 9);
        mc_wifi_handle_rx(sta, rx, blen, tx, &tx_l, eth, &eth_l);
        CHECK_EQ(sta[437u], WIFI_TX_RATE_1M, "PURE-11B: 1M DSSS TX preserved when zero OFDM rates advertised");
        t_pass("Mixed 802.11b/g/n 6M OFDM TX Selection + Pure-11B Preservation");
    }

    /* 2. In-place STA PTK Rekey + GTK M1 Retransmit Retry + Broadcast Deauth */
    {
        static u8 sta[WIFI_STATE_SIZE] ALIGN4;
        static u8 ap[WIFI_STATE_SIZE]  ALIGN4;
        static u8 ap2[WIFI_STATE_SIZE] ALIGN4;
        static u8 frame_a[640] ALIGN4;
        static u8 frame_b[640] ALIGN4;
        static u8 frame_c[640] ALIGN4;
        static u8 eth_a[640]   ALIGN4;
        static u8 eth_b[640]   ALIGN4;
        const u8 sta_mac[6] = { 0x02,0x44,0x55,0x66,0x77,0x88 };
        const u8 ap_mac[6]  = { 0x02,0xAA,0xBB,0xCC,0xDD,0x01 };
        const u8 ssid[8]    = "RekeyNet";
        const u8 pwd[10]    = "Secret2026";
        u32 tx_l = 0u, eth_l = 0u, tx2_l = 0u, eth2_l = 0u;

        mc_wifi_init(sta, sta_mac, WIFI_MODE_STA, ssid, 8, pwd, 10);
        mc_wifi_init(ap,  ap_mac,  WIFI_MODE_AP,  ssid, 8, pwd, 10);
        u32 blen = mc_wifi_build_mgmt(ap, WLAN_SUB_BEACON, frame_a);
        mc_wifi_handle_rx(sta, frame_a, blen, frame_b, &tx_l, eth_a, &eth_l);    /* STA TX AUTH */
        mc_wifi_handle_rx(ap,  frame_b, tx_l, frame_a, &tx2_l, eth_b, &eth2_l); /* AP TX AUTH */
        mc_wifi_handle_rx(sta, frame_a, tx2_l, frame_b, &tx_l, eth_a, &eth_l);  /* STA TX ASSOC_REQ */
        mc_wifi_handle_rx(ap,  frame_b, tx_l, frame_a, &tx2_l, eth_b, &eth2_l); /* AP TX ASSOC_RESP */
        mc_wifi_handle_rx(sta, frame_a, tx2_l, frame_b, &tx_l, eth_a, &eth_l);  /* STA -> EAPOL_M1 */
        tx2_l = mc_wifi_build_eapol(ap, 1, frame_a);
        mc_wifi_handle_rx(sta, frame_a, tx2_l, frame_b, &tx_l, eth_a, &eth_l);  /* STA TX M2 */
        mc_wifi_handle_rx(ap,  frame_b, tx_l, frame_a, &tx2_l, eth_b, &eth2_l); /* AP TX M3 */
        mc_wifi_handle_rx(sta, frame_a, tx2_l, frame_b, &tx_l, eth_a, &eth_l);  /* STA TX M4 + CONNECTED */
        mc_wifi_handle_rx(ap,  frame_b, tx_l, frame_a, &tx2_l, eth_b, &eth2_l); /* AP AUTH */
        CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_CONNECTED, "PTK-REKEY: initial STA CONNECTED");

        u8 old_ptk[48];
        memcpy(old_ptk, sta + WIFI_OFF_PTK, 48u);

        /* Simulate AP initiating PTK rekey via CCMP-encrypted M1 using pre-rekey TK */
        u8 new_anonce[32];
        for (u32 i = 0u; i < 32u; i++) new_anonce[i] = (u8)(0x5Au + i);
        memcpy(ap2, ap, WIFI_STATE_SIZE);
        ap2[WIFI_OFF_STATE] = WIFI_ST_EAPOL_M1;
        memcpy(ap2 + WIFI_OFF_ANONCE, new_anonce, 32u);
        u8 rpl[8] = { 0,0,0,0, 0,0,0,10 };
        u32 pt_m1 = t_build_ap_eapol_frame(sta_mac, ap_mac, ap_mac, 2u, 0x008Au, 16u,
                                           rpl, new_anonce, NULL, 0u, NULL, 0u, 0u, frame_a);
        u8 ap_pn[6] = { 20,0,0,0,0,0 };
        memcpy(frame_c, frame_a, 24u);
        frame_c[1] |= WLAN_FC1_PROTECTED;
        u32 enc_m1 = 24u + mc_ccmp_encrypt(old_ptk + 32u, frame_c, ap_pn,
                                           frame_a + 24u, pt_m1 - 24u, frame_c + 24u);
        tx_l = 0u; eth_l = 0u;
        i32 ev = mc_wifi_handle_rx(sta, frame_c, enc_m1, frame_b, &tx_l, eth_a, &eth_l);
        CHECK_EQ((u32)ev, 3u, "PTK-REKEY: encrypted M1 answered with M2");
        CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_CONNECTED, "PTK-REKEY: stayed CONNECTED on M1 (no link teardown!)");
        CHECK_MEM(sta + WIFI_OFF_PTK, old_ptk, 48u, "PTK-REKEY: old PTK still active until M4");
        CHECK((frame_b[1] & WLAN_FC1_PROTECTED) != 0u, "PTK-REKEY: M2 CCMP-encrypted under old PTK");

        /* Decrypt M2 using old PTK, let ap2 derive new PTK and build M3, encrypt M3 under old PTK */
        i32 m2_eth = mc_wifi_unwrap_data(ap, frame_b, tx_l, eth_b, sizeof(eth_b));
        CHECK(m2_eth >= 14 + 99, "PTK-REKEY: AP decrypted encrypted M2 under old PTK");
        memcpy(ap2 + WIFI_OFF_SNONCE, eth_b + 14u + 17u, 32u);
        mc_wifi_derive_ptk(ap2);
        CHECK(memcmp(ap2 + WIFI_OFF_PTK, old_ptk, 48u) != 0, "PTK-REKEY: new PTK differs from old PTK");
        ap2[WIFI_OFF_FLAGS] &= (u8)~WIFI_FLG_PTK_VALID;
        u32 pt_m3 = mc_wifi_build_eapol(ap2, 3, frame_a);
        ap2[WIFI_OFF_FLAGS] |= (u8)WIFI_FLG_PTK_VALID;
        /* Copy Replay Counter=11 into M3 and re-sign MIC with ap2 KCK */
        frame_a[32u + 16u] = 11u;
        memset(frame_a + 32u + 81u, 0, 16u);
        {
            u8 mic20[20];
            mc_hmac_sha1(ap2 + WIFI_OFF_PTK, 16u, frame_a + 32u, pt_m3 - 32u, mic20);
            memcpy(frame_a + 32u + 81u, mic20, 16u);
        }
        ap_pn[0] = 21u;
        memcpy(frame_c, frame_a, 24u);
        frame_c[1] |= WLAN_FC1_PROTECTED;
        u32 enc_m3 = 24u + mc_ccmp_encrypt(old_ptk + 32u, frame_c, ap_pn,
                                           frame_a + 24u, pt_m3 - 24u, frame_c + 24u);
        tx_l = 0u; eth_l = 0u;
        ev = mc_wifi_handle_rx(sta, frame_c, enc_m3, frame_b, &tx_l, eth_a, &eth_l);
        CHECK_EQ((u32)ev, 3u, "PTK-REKEY: encrypted M3 answered with M4");
        CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_CONNECTED, "PTK-REKEY: still CONNECTED after M3/M4");
        CHECK((frame_b[1] & WLAN_FC1_PROTECTED) != 0u, "PTK-REKEY: M4 CCMP-encrypted under old PTK");
        CHECK_MEM(sta + WIFI_OFF_PTK, ap2 + WIFI_OFF_PTK, 48u, "PTK-REKEY: new PTK installed after M4!");
        CHECK(mc_wifi_unwrap_data(ap, frame_b, tx_l, eth_b, sizeof(eth_b)) >= 14 + 99,
              "PTK-REKEY: AP decrypted M4 under old PTK before switching");

        /* Post-rekey data TX must use NEW PTK (ap decrypts with ap2's new PTK) */
        u8 test_eth[60];
        memset(test_eth, 0, sizeof(test_eth));
        memcpy(test_eth, ap_mac, 6); memcpy(test_eth + 6, sta_mac, 6);
        test_eth[12] = 0x08u; test_eth[13] = 0x00u;
        memcpy(test_eth + 14u, "REKEY_OK", 8u);
        u32 dl = mc_wifi_wrap_data(sta, test_eth, sizeof(test_eth), frame_a, sizeof(frame_a));
        CHECK(mc_wifi_unwrap_data(ap2, frame_a, dl, eth_b, sizeof(eth_b)) == (i32)sizeof(test_eth),
              "PTK-REKEY: post-rekey data decrypts under NEW PTK!");

        /* Duplicate Group M1 with same replay counter retries GTK M2; strictly lower counter rejected */
        u8 new_gtk[16], kde[24], kw[32];
        for (u32 i = 0u; i < 16u; i++) new_gtk[i] = (u8)(0xD0u + i);
        memset(kde, 0, sizeof(kde));
        kde[0] = 0xDDu; kde[1] = 22u; kde[2] = 0x00u; kde[3] = 0x0Fu; kde[4] = 0xACu; kde[5] = 0x01u;
        kde[6] = 0x01u;
        memcpy(kde + 8u, new_gtk, 16u);
        mc_aes_key_wrap(sta + WIFI_OFF_PTK + 16u, kde, 3u, kw);
        u8 grpl12[8] = { 0,0,0,0, 0,0,0,12 };
        u32 gm1_pt = t_build_ap_eapol_frame(sta_mac, ap_mac, ap_mac, 2u, 0x1382u, 16u,
                                            grpl12, NULL, kw, 32u, sta + WIFI_OFF_PTK, 0u, 0u, frame_a);
        ap_pn[0] = 22u;
        memcpy(frame_c, frame_a, 24u); frame_c[1] |= WLAN_FC1_PROTECTED;
        u32 gm1_enc = 24u + mc_ccmp_encrypt(sta + WIFI_OFF_PTK + 32u, frame_c, ap_pn,
                                            frame_a + 24u, gm1_pt - 24u, frame_c + 24u);
        CHECK_EQ((u32)mc_wifi_handle_rx(sta, frame_c, gm1_enc, frame_b, &tx_l, eth_a, &eth_l), 3u,
                 "GTK-RETRY: initial Group M1 cnt=12 accepted");
        ap_pn[0] = 23u;
        u32 gm1_dup = 24u + mc_ccmp_encrypt(sta + WIFI_OFF_PTK + 32u, frame_c, ap_pn,
                                            frame_a + 24u, gm1_pt - 24u, frame_c + 24u);
        tx_l = 0u;
        CHECK_EQ((u32)mc_wifi_handle_rx(sta, frame_c, gm1_dup, frame_b, &tx_l, eth_a, &eth_l), 3u,
                 "GTK-RETRY: AP retransmit Group M1 same cnt=12 resends GTK M2");
        CHECK(tx_l > 120u, "GTK-RETRY: rebuilt GTK M2");
        grpl12[7] = 11u;
        gm1_pt = t_build_ap_eapol_frame(sta_mac, ap_mac, ap_mac, 2u, 0x1382u, 16u,
                                        grpl12, NULL, kw, 32u, sta + WIFI_OFF_PTK, 0u, 0u, frame_a);
        ap_pn[0] = 24u;
        u32 gm1_old = 24u + mc_ccmp_encrypt(sta + WIFI_OFF_PTK + 32u, frame_c, ap_pn,
                                            frame_a + 24u, gm1_pt - 24u, frame_c + 24u);
        CHECK_EQ((u32)mc_wifi_handle_rx(sta, frame_c, gm1_old, frame_b, &tx_l, eth_a, &eth_l), 0u,
                 "GTK-RETRY: strictly older Group M1 cnt=11 rejected");

        /* Broadcast Deauth from BSSID resets STA when PMF off, ignored when PMF on */
        memset(frame_a, 0, 26u);
        frame_a[0] = WLAN_SUB_DEAUTH;
        memset(frame_a + 4u, 0xFF, 6u);
        memcpy(frame_a + 10u, ap_mac, 6u);
        memcpy(frame_a + 16u, ap_mac, 6u);
        frame_a[24u] = 7u; frame_a[25u] = 0u;
        sta[382u] |= WIFI_APCAP_PMF_ON;
        mc_wifi_handle_rx(sta, frame_a, 26u, frame_b, &tx_l, eth_a, &eth_l);
        CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_CONNECTED, "BCAST-DEAUTH: ignored when PMF active");
        sta[382u] &= (u8)~WIFI_APCAP_PMF_ON;
        mc_wifi_handle_rx(sta, frame_a, 26u, frame_b, &tx_l, eth_a, &eth_l);
        CHECK_EQ(sta[WIFI_OFF_STATE], WIFI_ST_AUTH, "BCAST-DEAUTH: non-PMF broadcast deauth recovers -> AUTH");
        t_pass("In-Place PTK Rekey + GTK M1 Retry + Broadcast Deauth");
    }

    /* 3. AP DISASSOC/REASSOC/Idle Unlock + AP DHCP .2..20 + Multipart Overflow Guard */
    {
        static u8 ap[WIFI_STATE_SIZE] ALIGN4;
        static u8 ap_net[NET_STATE_SIZE] ALIGN4;
        static u8 c1[NET_STATE_SIZE] ALIGN4;
        static u8 c2[NET_STATE_SIZE] ALIGN4;
        static u8 rx[512] ALIGN4;
        static u8 tx[512] ALIGN4;
        static u8 eth_a[600] ALIGN4;
        static u8 eth_b[600] ALIGN4;
        static u8 app_b[64]  ALIGN4;
        const u8 ap_mac[6]   = { 0x02,0x50,0x4B,0x49,0x4F,0x01 };
        const u8 cli1_mac[6] = { 0x02,0x11,0x22,0x33,0x44,0x01 };
        const u8 cli2_mac[6] = { 0x02,0x11,0x22,0x33,0x44,0x02 };

        mc_wifi_init(ap, ap_mac, WIFI_MODE_AP, (const u8 *)"APOTA", 5, (const u8 *)"pass123456", 10);
        memcpy(ap + WIFI_OFF_PEER_MAC, cli1_mac, 6u);
        ap[WIFI_OFF_FLAGS] |= WIFI_FLG_AP_CLI_ASSOC | WIFI_FLG_AP_CLI_AUTH | WIFI_FLG_PTK_VALID;
        memset(rx, 0, 26u);
        rx[0] = WLAN_SUB_DISASSOC;
        memcpy(rx + 4u, ap_mac, 6u); memcpy(rx + 10u, cli1_mac, 6u); memcpy(rx + 16u, ap_mac, 6u);
        rx[24u] = 8u;
        u32 tx_l = 0u, eth_l = 0u;
        mc_wifi_handle_rx(ap, rx, 26u, tx, &tx_l, eth_a, &eth_l);
        CHECK_EQ(ap[WIFI_OFF_FLAGS] & (WIFI_FLG_AP_CLI_ASSOC | WIFI_FLG_AP_CLI_AUTH | WIFI_FLG_PTK_VALID), 0u,
                 "AP-DISASSOC: cleared AP client assoc/auth/PTK lock");

        rx[0] = 0x20u; /* WLAN_SUB_REASSOC_REQ */
        tx_l = 0u;
        i32 ev = mc_wifi_handle_rx(ap, rx, 30u, tx, &tx_l, eth_a, &eth_l);
        CHECK_EQ((u32)ev, 3u, "AP-REASSOC: handled cleanly");
        CHECK(tx_l >= 30u && tx[0] == 0x30u, "AP-REASSOC: emitted ReassocResp (0x30)");
        CHECK((ap[WIFI_OFF_FLAGS] & WIFI_FLG_AP_CLI_ASSOC) != 0u, "AP-REASSOC: marked client assoc");

        /* AP DHCP assigns distinct .2 and .3 to two clients, and reuses .2 for client 1 */
        mc_net_init(ap_net, ap_mac, 1u);
        mc_net_init(c1, cli1_mac, 0u);
        mc_net_init(c2, cli2_mac, 0u);
        u32 app_l = 0u, app_sk = 0u;
        u32 dl1 = mc_net_build_dhcp(c1, DHCP_MSG_DISCOVER, eth_a);
        mc_net_rx_eth(ap_net, eth_a, dl1, 100u, eth_b, &tx_l, app_b, &app_l, &app_sk);
        CHECK_EQ(rd_le32(eth_b + 42u + 16u), 0x0204A8C0u, "AP-DHCP: cli1 offered 192.168.4.2");
        mc_net_rx_eth(c1, eth_b, tx_l, 110u, eth_a, &tx_l, app_b, &app_l, &app_sk);
        mc_net_rx_eth(ap_net, eth_a, tx_l, 120u, eth_b, &tx_l, app_b, &app_l, &app_sk);
        mc_net_rx_eth(c1, eth_b, tx_l, 130u, eth_a, &tx_l, app_b, &app_l, &app_sk);
        CHECK_EQ(rd_le32(c1 + NET_OFF_IP), 0x0204A8C0u, "AP-DHCP: cli1 bound 192.168.4.2");

        u32 dl2 = mc_net_build_dhcp(c2, DHCP_MSG_DISCOVER, eth_a);
        mc_net_rx_eth(ap_net, eth_a, dl2, 200u, eth_b, &tx_l, app_b, &app_l, &app_sk);
        CHECK_EQ(rd_le32(eth_b + 42u + 16u), 0x0304A8C0u, "AP-DHCP: cli2 offered distinct 192.168.4.3");
        mc_net_rx_eth(c2, eth_b, tx_l, 210u, eth_a, &tx_l, app_b, &app_l, &app_sk);
        mc_net_rx_eth(ap_net, eth_a, tx_l, 220u, eth_b, &tx_l, app_b, &app_l, &app_sk);
        mc_net_rx_eth(c2, eth_b, tx_l, 230u, eth_a, &tx_l, app_b, &app_l, &app_sk);
        CHECK_EQ(rd_le32(c2 + NET_OFF_IP), 0x0304A8C0u, "AP-DHCP: cli2 bound 192.168.4.3");

        mc_net_init(c1, cli1_mac, 0u);
        dl1 = mc_net_build_dhcp(c1, DHCP_MSG_DISCOVER, eth_a);
        mc_net_rx_eth(ap_net, eth_a, dl1, 300u, eth_b, &tx_l, app_b, &app_l, &app_sk);
        CHECK_EQ(rd_le32(eth_b + 42u + 16u), 0x0204A8C0u, "AP-DHCP: cli1 reconnect reuses 192.168.4.2");

        /* Multipart header/body chunk_out[1536] guard against >1536B rx */
        static u8 app_ov[WAPP_STATE_SIZE] ALIGN4;
        static u8 rsp_ov[512]             ALIGN4;
        static u8 chunk_guard[1600]       ALIGN4;
        static u8 big_mp[1920]            ALIGN4;
        mc_wapp_init(app_ov);
        mc_wapp_ota_start(app_ov, 654321u, 1000u);
        const char *mp_req =
            "POST /update?code=654321 HTTP/1.1\r\n"
            "Host: 192.168.4.1\r\n"
            "Content-Type: multipart/form-data; boundary=BOUND99\r\n"
            "Content-Length: 1920\r\n\r\n";
        u32 rl = 0u, cl = 0u;
        memset(chunk_guard, 0xA5, sizeof(chunk_guard));
        CHECK_EQ((u32)mc_wapp_ota_handle_http(app_ov, (const u8 *)mp_req, (u32)strlen(mp_req),
                                              1010u, rsp_ov, &rl, chunk_guard, &cl),
                 3u, "MP-GUARD: multipart header accepted");
        const char *ph = "--BOUND99\r\nContent-Disposition: form-data; name=\"fw\"; filename=\"a.mcfw\"\r\n\r\n";
        u32 phl = (u32)strlen(ph);
        memcpy(big_mp, ph, phl);
        memset(big_mp + phl, 0x5Au, sizeof(big_mp) - phl);
        cl = 0u; rl = 0u;
        mc_wapp_ota_handle_http(app_ov, big_mp, sizeof(big_mp), 1020u, rsp_ov, &rl, chunk_guard, &cl);
        CHECK(cl <= 1536u, "MP-GUARD: chunk_len clamped <= 1536B");
        for (u32 k = 1536u; k < sizeof(chunk_guard); k++) {
            CHECK_EQ(chunk_guard[k], 0xA5u, "MP-GUARD: zero stack/buffer overwrite beyond 1536B");
        }

        /* AP 30s inactivity timeout clears AP_CLI_AUTH */
        g_rptr_mqtt_brokers = 0x08u;
        g_hal_tx_qn = 0u; g_hal_rx_len = 0u;
        CHECK_EQ((u32)mc_wifi_rt_start_ap_ota((const u8 *)"IdleAP", 6, (const u8 *)"idlepass99", 10, 123456u, 100u),
                 0u, "AP-IDLE: start AP");
        g_wifi_mac[WIFI_OFF_FLAGS] |= WIFI_FLG_AP_CLI_ASSOC | WIFI_FLG_AP_CLI_AUTH;
        mc_wifi_rt_poll(500u);
        CHECK((g_wifi_mac[WIFI_OFF_FLAGS] & WIFI_FLG_AP_CLI_AUTH) != 0u, "AP-IDLE: stays authed < 30s");
        mc_wifi_rt_poll(32000u);
        CHECK((g_wifi_mac[WIFI_OFF_FLAGS] & WIFI_FLG_AP_CLI_AUTH) == 0u, "AP-IDLE: 30s idle clears AP_CLI_AUTH");
        mc_wifi_rt_stop();
        t_pass("AP Disassoc/Reassoc/Idle + AP DHCP .2..20 + Multipart Bounds Guard");
    }

    /* 4. TCP :5000 Takeover RST + SYN_SENT 15s Timeout + BLE Flash-Defer + DNS Unstick */
    {
        static u8 ap_mac_st[WIFI_STATE_SIZE] ALIGN4;
        static u8 ap_net[NET_STATE_SIZE]     ALIGN4;
        static u8 eth_rep[1536] ALIGN4;
        static u8 eth_tmp[1536] ALIGN4;
        static u8 app_in[64]    ALIGN4;
        const u8 sta_mac[6] = { 0x02,0x50,0x4B,0x49,0x4F,0x01 };
        const u8 ap_mac[6]  = { 0x02,0xAA,0xBB,0xCC,0xDD,0x05 };

        /* 4A: SYN_SENT timeout after 15s in mc_tcp_tick */
        mc_net_init(ap_net, ap_mac, 1u);
        mc_net_arp_update(ap_net, 0x0204A8C0u, sta_mac);
        u32 tx_l = 0u;
        i32 dsk = mc_tcp_connect(ap_net, 0x0204A8C0u, 80u, TCP_ROLE_HTTP_OTA, eth_rep, &tx_l);
        CHECK(dsk >= 0, "TCP-SYNSENT: dialed socket");
        CHECK_EQ(ap_net[NET_OFF_SOCKS + (u32)dsk * TCPSOCK_SIZE + TCP_OFF_STATE], TCP_ST_SYN_SENT,
                 "TCP-SYNSENT: initial state SYN_SENT");
        mc_tcp_tick(ap_net, 100u, 0u, eth_rep);
        CHECK_EQ(ap_net[NET_OFF_SOCKS + (u32)dsk * TCPSOCK_SIZE + TCP_OFF_STATE], TCP_ST_SYN_SENT,
                 "TCP-SYNSENT: stays SYN_SENT before 15s timeout");
        mc_tcp_tick(ap_net, 16000u, 0u, eth_rep);
        CHECK_EQ(ap_net[NET_OFF_SOCKS + (u32)dsk * TCPSOCK_SIZE + TCP_OFF_STATE], TCP_ST_CLOSED,
                 "TCP-SYNSENT: closed cleanly after 15s timeout");

        /* 4B: TCP :5000 takeover sends RST|ACK to evicted peer BEFORE SYN|ACK to new peer */
        g_rptr_mqtt_brokers = 0x08u;
        g_rptr_wifi_ps = 0u;
        g_hal_tx_qn = 0u; g_hal_tx_len = 0u; g_hal_rx_len = 0u;
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"TakeAP", 6, (const u8 *)"", 0), 0u, "TCP-RST: start STA");
        g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
        g_wifi_mac[WIFI_OFF_FLAGS] = 0u;
        memcpy(g_wifi_mac + WIFI_OFF_BSSID, ap_mac, 6u);
        g_wifi_net[NET_OFF_DHCP_STATE] = DHCP_ST_BOUND;
        wr_le32(g_wifi_net + NET_OFF_IP,   0x0204A8C0u);
        wr_le32(g_wifi_net + NET_OFF_MASK, 0x00FFFFFFu);
        wr_le32(g_wifi_net + NET_OFF_GW,   0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_DNS_RESULT, 0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_SNTP_EPOCH, 1750000300u);
        mc_net_arp_update(g_wifi_net, 0x0104A8C0u, ap_mac);

        mc_wifi_init(ap_mac_st, ap_mac, WIFI_MODE_AP, (const u8 *)"TakeAP", 6, (const u8 *)"", 0);
        ap_mac_st[WIFI_OFF_FLAGS] = 0u;
        memcpy(ap_mac_st + WIFI_OFF_PEER_MAC, sta_mac, 6u);
        mc_net_init(ap_net, ap_mac, 1u);
        mc_net_arp_update(ap_net, 0x0204A8C0u, sta_mac);
        mc_wifi_rt_poll(100u); /* opens TCP :5000 listener */

        u32 syn_len = 0u, app_l = 0u, app_sk = 0u;
        i32 p1_sk = mc_tcp_connect(ap_net, 0x0204A8C0u, 5000u, TCP_ROLE_COMPANION, eth_rep, &syn_len);
        CHECK(p1_sk >= 0, "TCP-RST: peer1 dialed :5000");
        g_hal_tx_qn = 0u;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, syn_len, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(110u);
        i32 el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 115u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        g_hal_tx_qn = 0u;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(120u); /* peer1 now ESTABLISHED on :5000 */

        /* Now peer2 sends a fresh SYN to :5000 -> must evict peer1 with RST|ACK AND reply SYN|ACK */
        i32 p2_sk = mc_tcp_connect(ap_net, 0x0204A8C0u, 5000u, TCP_ROLE_COMPANION, eth_rep, &syn_len);
        CHECK(p2_sk >= 0 && p2_sk != p1_sk, "TCP-RST: peer2 dialed :5000");
        g_hal_tx_qn = 0u;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, syn_len, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(130u);
        CHECK_EQ(g_hal_tx_qn, 2u, "TCP-RST: transmitted RST|ACK + SYN|ACK on takeover");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        CHECK_EQ(el, 54, "TCP-RST: frame 0 is 54B RST|ACK");
        CHECK_EQ(eth_tmp[47u], (u8)(TCP_FLG_RST | TCP_FLG_ACK), "TCP-RST: flags == RST|ACK");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[1], g_hal_tx_ql[1], eth_tmp, sizeof(eth_tmp));
        CHECK(el >= 54 && eth_tmp[47u] == (u8)(TCP_FLG_SYN | TCP_FLG_ACK), "TCP-RST: frame 1 is SYN|ACK for peer2");
        mc_wifi_rt_stop();

        /* 4C: wrt_fwfetch_feed_raw BLE flash-defer even when len != 0u */
        memset(g_test_fwf_flash, 0xAA, sizeof(g_test_fwf_flash));
        g_test_fwf_erase_cnt = 0u;
        g_test_fwf_write_cnt = 0u;
        g_mock_ble_conn = 0u;
        mc_fwstore_init(&g_esp_flash_ops, 0u, 8192u, 1u);
        mc_fwstore_sync(1u, "192.168.4.1", 100u);
        TestFwQuery q;
        memset(&q, 0, sizeof(q));
        q.board = 9u; q.role = 1u; q.channel = 0u; q.counter = 1u;
        q.base_len = 100000u; q.max_file = 8192u;
        TestFwOffer off;
        mc_fwstore_offer(&q, 100u, &off);
        g_rptr_mqtt_brokers = 0x00u;
        g_hal_tx_qn = 0u; g_hal_rx_len = 0u;
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"BleFwf", 6, (const u8 *)"", 0), 0u, "BLE-FWF: start");
        g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
        g_wifi_mac[WIFI_OFF_FLAGS] = 0u;
        memcpy(g_wifi_mac + WIFI_OFF_BSSID, ap_mac, 6u);
        g_wifi_net[NET_OFF_DHCP_STATE] = DHCP_ST_BOUND;
        wr_le32(g_wifi_net + NET_OFF_IP, 0x0204A8C0u);
        wr_le32(g_wifi_net + NET_OFF_MASK, 0x00FFFFFFu);
        wr_le32(g_wifi_net + NET_OFF_GW, 0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_DNS_RESULT, 0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_SNTP_EPOCH, 1750000300u);
        mc_net_arp_update(g_wifi_net, 0x0104A8C0u, ap_mac);
        mc_wifi_init(ap_mac_st, ap_mac, WIFI_MODE_AP, (const u8 *)"BleFwf", 6, (const u8 *)"", 0);
        ap_mac_st[WIFI_OFF_FLAGS] = 0u;
        memcpy(ap_mac_st + WIFI_OFF_PEER_MAC, sta_mac, 6u);
        mc_net_init(ap_net, ap_mac, 1u);
        mc_net_arp_update(ap_net, 0x0204A8C0u, sta_mac);
        i32 srv_sk = mc_tcp_listen(ap_net, TCP_PORT_HTTP, TCP_ROLE_HTTP_OTA);
        g_hal_tx_qn = 0u; g_hal_tx_len = 0u; g_hal_rx_len = 0u;
        mc_wifi_rt_poll(1000u); /* SYN */
        CHECK_EQ(g_hal_tx_qn, 1u, "BLE-FWF: sent SYN");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 1005u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        g_hal_tx_qn = 0u;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(1010u); /* ACK */
        CHECK_EQ(g_hal_tx_qn, 1u, "BLE-FWF: sent ACK");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 1015u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        g_hal_tx_qn = 0u; g_hal_rx_len = 0u;
        mc_wifi_rt_poll(1020u); /* HTTP GET */
        CHECK_EQ(g_hal_tx_qn, 1u, "BLE-FWF: sent HTTP GET");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 1025u, eth_rep, &tx_l, app_in, &app_l, &app_sk);

        static u8 seg_b[1280] ALIGN4;
        const char *hdr = "HTTP/1.1 200 OK\r\nContent-Length: 4500\r\n\r\n";
        u32 hlen = (u32)strlen(hdr);
        memcpy(seg_b, hdr, hlen);
        memset(seg_b + hlen, 0x11u, 1000u);
        u32 rseg = mc_tcp_send(ap_net, (u32)srv_sk, seg_b, hlen + 1000u, eth_rep);
        g_hal_tx_qn = 0u; g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, rseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(1030u); /* 1000B buffered */
        CHECK_EQ(mc_wifi_rt_fwfetch_progress(0, 0), 2u, "BLE-FWF: entered body RX");
        memset(seg_b, 0x22u, 1200u);
        for (u32 step = 0u; step < 2u; step++) {
            rseg = mc_tcp_send(ap_net, (u32)srv_sk, seg_b, 1200u, eth_rep);
            g_hal_tx_qn = 0u; g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, rseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            mc_wifi_rt_poll(1040u + step * 10u);
        }
        /* Now sec_used == 3400B. Enable BLE connection and send 1100B (crosses 4096B sector boundary + 404B tail)! */
        g_mock_ble_conn = 1u;
        memset(seg_b, 0x33u, 696u);
        memset(seg_b + 696u, 0x44u, 404u);
        rseg = mc_tcp_send(ap_net, (u32)srv_sk, seg_b, 1100u, eth_rep);
        g_hal_tx_qn = 0u; g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, rseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(1060u);
        CHECK_EQ(g_test_fwf_erase_cnt, 0u, "BLE-FWF: sector erase deferred when BLE connected & len != 0!");
        CHECK_EQ(g_test_fwf_write_cnt, 0u, "BLE-FWF: flash write deferred while BLE connected!");

        /* BLE disconnects -> poll flushes sector 0 + stages/writes remaining 404B into sector 1 */
        g_mock_ble_conn = 0u;
        mc_wifi_rt_poll(1070u);
        CHECK_EQ(g_test_fwf_erase_cnt, 2u, "BLE-FWF: sector 0 + sector 1 erased after BLE disc");
        CHECK_EQ(g_test_fwf_write_cnt, 2u, "BLE-FWF: sector 0 + tail written after BLE disc");
        CHECK_EQ(mc_wifi_rt_fwfetch_progress(0, 0), 0u, "BLE-FWF: deferred 4500B download finished after BLE disc");
        CHECK_EQ(g_test_fwf_flash[0], 0x11u, "BLE-FWF: byte 0 exact");
        CHECK_EQ(g_test_fwf_flash[4095], 0x33u, "BLE-FWF: byte 4095 exact");
        CHECK_EQ(g_test_fwf_flash[4499], 0x44u, "BLE-FWF: final tail byte 4499 exact");
        mc_wifi_rt_stop();

        /* 4D: Unreachable DNS for nw.ommesh.ru caps at 4 tries and stops starving TimeFetch/SNTP */
        memset(&g_node_state, 0, sizeof(g_node_state));
        mc_wifi_rt_set_node(&g_node_state);
        g_hal_tx_qn = 0u; g_hal_rx_len = 0u;
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"DnsCap", 6, (const u8 *)"", 0), 0u, "DNS-CAP: start");
        g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
        g_wifi_mac[WIFI_OFF_FLAGS] = 0u;
        memcpy(g_wifi_mac + WIFI_OFF_BSSID, ap_mac, 6u);
        g_wifi_net[NET_OFF_DHCP_STATE] = DHCP_ST_BOUND;
        wr_le32(g_wifi_net + NET_OFF_IP, 0x0204A8C0u);
        wr_le32(g_wifi_net + NET_OFF_MASK, 0x00FFFFFFu);
        wr_le32(g_wifi_net + NET_OFF_GW, 0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_DNS, 0x0104A8C0u);
        mc_net_arp_update(g_wifi_net, 0x0104A8C0u, ap_mac);

        u32 dns_cnt = 0u, sntp_cnt = 0u;
        for (u32 i = 0u; i < 8u; i++) {
            g_hal_tx_qn = 0u; g_hal_rx_len = 0u;
            mc_wifi_rt_poll(5000u + i * 3500u);
            for (u32 qi = 0u; qi < g_hal_tx_qn; qi++) {
                el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[qi], g_hal_tx_ql[qi], eth_tmp, sizeof(eth_tmp));
                if (el >= 42 && eth_tmp[23u] == 17u) {
                    u32 dp = ((u32)eth_tmp[36u] << 8) | eth_tmp[37u];
                    if (dp == 53u) dns_cnt++;
                    if (dp == 123u) sntp_cnt++;
                }
            }
        }
        CHECK(dns_cnt >= 4u && sntp_cnt >= 1u, "DNS-CAP: nw.ommesh.ru stops looping after 4 tries -> SNTP runs");
        mc_wifi_rt_stop();
        t_pass("TCP Takeover RST + SYN_SENT Timeout + BLE Flash-Defer + DNS Unstick");
    }
}

static u32 t_ccmp_hdr_pn32(const u8 *frame802) {
    return (u32)frame802[24u] |
           ((u32)frame802[25u] << 8) |
           ((u32)frame802[28u] << 16) |
           ((u32)frame802[29u] << 24);
}

static void test_wifi_d352_regressions(void) {
    const u8 sta_mac[6]   = { 0x02,0x50,0x4B,0x49,0x4F,0x01 };
    const u8 bssid_mix[6] = { 0x02,0xD3,0x52,0x00,0x00,0x01 };
    const u8 bssid_11b[6] = { 0x02,0xD3,0x52,0x00,0x00,0x02 };
    const u8 bssid_ofdm[6]= { 0x02,0xD3,0x52,0x00,0x00,0x03 };
    const u8 rates_mix[10]= { 0x01,8, 0x82,0x84,0x8B,0x96, 0x0C,0x12,0x18,0x24 };
    const u8 rates_b[6]   = { 0x01,4, 0x82,0x84,0x8B,0x96 };
    const u8 rates_ofdm[6]= { 0x01,4, 0x8C,0x12,0x98,0x24 };
    const u8 rsn_ccmp[22] = {
        0x30,20, 0x01,0x00, 0x00,0x0F,0xAC,0x04, 0x01,0x00,0x00,0x0F,0xAC,0x04,
        0x01,0x00,0x00,0x0F,0xAC,0x02, 0x00,0x00
    };
    static u8 ap_st[WIFI_STATE_SIZE] ALIGN4;
    static u8 ap2_st[WIFI_STATE_SIZE] ALIGN4;
    static u8 sta_st[WIFI_STATE_SIZE] ALIGN4;
    static u8 ap_net[NET_STATE_SIZE] ALIGN4;
    static u8 frame_a[640] ALIGN4;
    static u8 frame_b[640] ALIGN4;
    static u8 frame_c[640] ALIGN4;
    static u8 m3_saved[640] ALIGN4;
    static u8 eth_a[1536] ALIGN4;
    static u8 eth_b[1536] ALIGN4;

    g_rptr_mqtt_brokers = 0x00u;
    g_rptr_wifi_ps      = 0u;
    g_mock_rssi         = -45;
    g_mock_tx_rate      = 0u;
    g_mock_ble_conn     = 0u;

    /* 1. Full WPA2 mixed-AP handshake rate ordering (AUTH/ASSOC/M2/M4 at 1M -> DHCP at 6M),
     *    plaintext M3 retry at 1M + restore 6M, DHCP try-3 6M->1M fallback even with rate_up_pend,
     *    pure-11b stays 1M, and WIFI_APCAP_OFDM uses 6M throughout without falling back */
    {
        u32 tx2_l = 0u, eth2_l = 0u, m3_len = 0u;
        mc_wifi_init(ap_st, bssid_mix, WIFI_MODE_AP, (const u8 *)"MixD352", 7u, (const u8 *)"Secret2026", 10u);
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"MixD352", 7u, (const u8 *)"Secret2026", 10u), 0u,
                 "D352-RATE: start mixed WPA2 STA");

        /* Beacon -> AUTH at 1M */
        g_hal_tx_qn = 0u;
        g_hal_rx_len = t_build_custom_beacon(bssid_mix, "MixD352", 11u, 0x0411u,
                                             rates_mix, sizeof(rates_mix), NULL, 0u,
                                             rsn_ccmp, sizeof(rsn_ccmp), NULL, 0u, g_hal_rx_buf);
        mc_wifi_rt_poll(1000u);
        CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_AUTH, "D352-RATE: -> AUTH");
        CHECK(g_hal_tx_qn == 1u && g_hal_tx_q[0][0] == (u8)WLAN_SUB_AUTH, "D352-RATE: sent AUTH");
        CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_1M, "D352-RATE: AUTH sent at 1M");

        /* AUTH_RESP -> ASSOC_REQ at 1M */
        mc_wifi_handle_rx(ap_st, g_hal_tx_q[0], g_hal_tx_ql[0], frame_a, &tx2_l, eth_b, &eth2_l);
        g_hal_tx_qn = 0u;
        memcpy(g_hal_rx_buf, frame_a, tx2_l); g_hal_rx_len = tx2_l;
        mc_wifi_rt_poll(1010u);
        CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_ASSOC, "D352-RATE: -> ASSOC");
        CHECK(g_hal_tx_qn == 1u && g_hal_tx_q[0][0] == (u8)WLAN_SUB_ASSOC_REQ, "D352-RATE: sent ASSOC_REQ");
        CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_1M, "D352-RATE: ASSOC_REQ sent at 1M");

        /* ASSOC_RESP -> EAPOL_M1 */
        mc_wifi_handle_rx(ap_st, g_hal_tx_q[0], g_hal_tx_ql[0], frame_a, &tx2_l, eth_b, &eth2_l);
        g_hal_tx_qn = 0u;
        memcpy(g_hal_rx_buf, frame_a, tx2_l); g_hal_rx_len = tx2_l;
        mc_wifi_rt_poll(1020u);
        CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_EAPOL_M1, "D352-RATE: -> EAPOL_M1");

        /* EAPOL M1 -> M2 at 1M */
        tx2_l = mc_wifi_build_eapol(ap_st, 1u, frame_a);
        g_hal_tx_qn = 0u;
        memcpy(g_hal_rx_buf, frame_a, tx2_l); g_hal_rx_len = tx2_l;
        mc_wifi_rt_poll(1030u);
        CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_EAPOL_M3, "D352-RATE: -> EAPOL_M3");
        CHECK_EQ(g_hal_tx_qn, 1u, "D352-RATE: sent M2");
        CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_1M, "D352-RATE: EAPOL M2 sent at 1M");

        /* EAPOL M3 -> M4 MUST transmit at 1M (NOT 6M!), then AP accepts M4 */
        mc_wifi_handle_rx(ap_st, g_hal_tx_q[0], g_hal_tx_ql[0], m3_saved, &m3_len, eth_b, &eth2_l);
        CHECK(m3_len > 170u, "D352-RATE: AP built M3");
        g_hal_tx_qn = 0u;
        memcpy(g_hal_rx_buf, m3_saved, m3_len); g_hal_rx_len = m3_len;
        mc_wifi_rt_poll(1040u);
        CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_CONNECTED, "D352-RATE: -> CONNECTED");
        CHECK_EQ(g_hal_tx_qn, 1u, "D352-RATE: sent M4");
        CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_1M, "D352-RATE: EAPOL M4 sent at 1M basic rate!");
        mc_wifi_handle_rx(ap_st, g_hal_tx_q[0], g_hal_tx_ql[0], frame_a, &tx2_l, eth_b, &eth2_l);
        CHECK((ap_st[WIFI_OFF_FLAGS] & WIFI_FLG_AP_CLI_AUTH) != 0u, "D352-RATE: AP accepted M4");

        /* Honest mc_wifi_rt_get_mqtt_info(): st=6 with ip=0 MUST report wifi=0 */
        u32 minfo[5];
        mc_wifi_rt_get_mqtt_info(minfo);
        CHECK_EQ(minfo[0], 0u, "D352-MQTT: get_mqtt_info wifi==0 when st=6 ip=0");

        /* First post-handshake data frame (DHCP DISCOVER try 1) upgrades to 6M */
        g_hal_tx_qn = 0u; g_hal_rx_len = 0u;
        mc_wifi_rt_poll(1440u);
        CHECK_EQ(g_hal_tx_qn, 1u, "D352-RATE: sent DHCP DISCOVER try 1");
        CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_6M, "D352-RATE: first post-M4 DHCP frame sent at 6M");

        /* Plaintext retransmitted M3 in CONNECTED sends retry M4 at 1M, then DHCP try 2 restores 6M */
        g_hal_tx_qn = 0u;
        memcpy(g_hal_rx_buf, m3_saved, m3_len); g_hal_rx_len = m3_len;
        mc_wifi_rt_poll(1500u);
        CHECK_EQ(g_hal_tx_qn, 1u, "D352-RATE: sent plaintext M3 retry M4");
        CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_1M, "D352-RATE: plaintext M3 retry M4 sent at 1M");
        /* Retry M3 reschedules DHCP +300ms later; try 2 (unicast) and try 3 (broadcast) stay at 6M */
        g_hal_tx_qn = 0u; g_hal_rx_len = 0u;
        mc_wifi_rt_poll(1850u);
        CHECK_EQ(g_hal_tx_qn, 1u, "D352-RATE: sent DHCP DISCOVER try 2 (+350ms after retry M3)");
        CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_6M, "D352-RATE: post-retry data frame restored 6M");
        g_hal_tx_qn = 0u; g_hal_rx_len = 0u;
        mc_wifi_rt_poll(3950u);
        CHECK_EQ(g_hal_tx_qn, 1u, "D352-RATE: sent DHCP DISCOVER try 3 (broadcast)");
        CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_6M, "D352-RATE: broadcast DHCP try 3 still attempts 6M first");

        /* Plaintext M3 retry right before DHCP try 4 sets rate_up_pend=1; try 4 MUST still fall back to 1M! */
        g_hal_tx_qn = 0u;
        memcpy(g_hal_rx_buf, m3_saved, m3_len); g_hal_rx_len = m3_len;
        mc_wifi_rt_poll(4800u);
        CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_1M, "D352-FB: pre-try4 M3 retry M4 at 1M");
        g_hal_tx_qn = 0u; g_hal_rx_len = 0u;
        mc_wifi_rt_poll(5150u);
        CHECK_EQ(g_hal_tx_qn, 1u, "D352-FB: sent DHCP DISCOVER try 4");
        CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_1M, "D352-FB: DHCP try 4 fell back 6M->1M despite rate_up_pend");

        /* DHCP 5-try timeout resets rate from 6M back to 1M BEFORE transmitting AUTH and clears ofdm_fallback */
        g_hal_tx_qn = 0u; g_hal_rx_len = 0u;
        mc_wifi_rt_poll(7250u); /* try 5 (1M) */
        CHECK_EQ(g_hal_tx_qn, 1u, "D352-DHCP-TO: sent DHCP DISCOVER try 5");
        CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_1M, "D352-DHCP-TO: try 5 stays 1M");
        {
            u8 cli_out[64];
            mc_wifi_rt_cli((const u8 *)"wifi rate auto", 14u, 7300u, cli_out, sizeof(cli_out));
            CHECK_EQ(g_mock_tx_rate, WIFI_TX_RATE_6M, "D352-DHCP-TO: rate restored to 6M before timeout");
        }
        g_hal_tx_qn = 0u; g_hal_rx_len = 0u;
        mc_wifi_rt_poll(9350u); /* try > 5 -> re-auth */
        CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_AUTH, "D352-DHCP-TO: 5-try timeout -> AUTH");
        CHECK(g_hal_tx_qn == 1u && g_hal_tx_q[0][0] == (u8)WLAN_SUB_AUTH, "D352-DHCP-TO: sent AUTH");
        CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_1M, "D352-DHCP-TO: AUTH sent at 1M basic rate");
        mc_wifi_rt_stop();

        /* Pure-11b AP stays 1M after CONNECTED */
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"Pure11bD", 8u, (const u8 *)"", 0u), 0u, "D352-11B: start");
        g_hal_tx_qn = 0u;
        g_hal_rx_len = t_build_custom_beacon(bssid_11b, "Pure11bD", 1u, 0x0401u,
                                             rates_b, sizeof(rates_b), NULL, 0u, NULL, 0u, NULL, 0u, g_hal_rx_buf);
        mc_wifi_rt_poll(1000u);
        CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_1M, "D352-11B: AUTH at 1M");
        memset(frame_a, 0, 32u);
        frame_a[0] = (u8)WLAN_SUB_AUTH;
        memcpy(frame_a + 4u, sta_mac, 6u); memcpy(frame_a + 10u, bssid_11b, 6u); memcpy(frame_a + 16u, bssid_11b, 6u);
        g_hal_tx_qn = 0u; memcpy(g_hal_rx_buf, frame_a, 30u); g_hal_rx_len = 30u;
        mc_wifi_rt_poll(1010u);
        CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_1M, "D352-11B: ASSOC_REQ at 1M");
        frame_a[0] = (u8)WLAN_SUB_ASSOC_RESP; frame_a[28] = 1u; frame_a[29] = 0xC0u;
        g_hal_tx_qn = 0u; memcpy(g_hal_rx_buf, frame_a, 30u); g_hal_rx_len = 30u;
        mc_wifi_rt_poll(1020u);
        CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_CONNECTED, "D352-11B: -> CONNECTED");
        g_hal_tx_qn = 0u; g_hal_rx_len = 0u;
        mc_wifi_rt_poll(1420u);
        CHECK_EQ(g_hal_tx_qn, 1u, "D352-11B: sent DHCP DISCOVER");
        CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_1M, "D352-11B: data stays 1M");
        mc_wifi_rt_stop();

        /* OFDM-only AP (WIFI_APCAP_OFDM) uses 6M from AUTH through data and NEVER drops to 1M */
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"OfdmD352", 8u, (const u8 *)"", 0u), 0u, "D352-OFDM: start");
        g_hal_tx_qn = 0u;
        g_hal_rx_len = t_build_custom_beacon(bssid_ofdm, "OfdmD352", 6u, 0x0401u,
                                             rates_ofdm, sizeof(rates_ofdm), NULL, 0u, NULL, 0u, NULL, 0u, g_hal_rx_buf);
        mc_wifi_rt_poll(1000u);
        CHECK((g_wifi_mac[382u] & WIFI_APCAP_OFDM) != 0u, "D352-OFDM: WIFI_APCAP_OFDM detected");
        CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_6M, "D352-OFDM: AUTH at 6M");
        memset(frame_a, 0, 32u);
        frame_a[0] = (u8)WLAN_SUB_AUTH;
        memcpy(frame_a + 4u, sta_mac, 6u); memcpy(frame_a + 10u, bssid_ofdm, 6u); memcpy(frame_a + 16u, bssid_ofdm, 6u);
        g_hal_tx_qn = 0u; memcpy(g_hal_rx_buf, frame_a, 30u); g_hal_rx_len = 30u;
        mc_wifi_rt_poll(1010u);
        CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_6M, "D352-OFDM: ASSOC_REQ at 6M");
        frame_a[0] = (u8)WLAN_SUB_ASSOC_RESP; frame_a[28] = 1u; frame_a[29] = 0xC0u;
        g_hal_tx_qn = 0u; memcpy(g_hal_rx_buf, frame_a, 30u); g_hal_rx_len = 30u;
        mc_wifi_rt_poll(1020u);
        CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_CONNECTED, "D352-OFDM: -> CONNECTED");
        for (u32 tries = 0u; tries < 4u; tries++) {
            g_hal_tx_qn = 0u; g_hal_rx_len = 0u;
            mc_wifi_rt_poll(1420u + tries * 2100u);
            CHECK_EQ(g_hal_tx_qn, 1u, "D352-OFDM: DHCP DISCOVER sent");
            CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_6M, "D352-OFDM: never falls back to 1M on DHCP try 3+");
        }
        mc_wifi_rt_stop();
        t_pass("D352 Handshake/M4 1M Ordering + Mixed Fallback + Pure-11B + OFDM-Only");
    }

    /* 2. RX stall x2, ARP KA probe #3 fallback & 4-probe timeout, sticky wifi rate, last_status */
    {
        u8 cli_out[128];
        /* 2A: RX stall x2 -> CONNECTED->AUTH resets rate 6M -> 1M */
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"StallAP", 7u, (const u8 *)"", 0u), 0u, "D352-RXS: start");
        g_hal_rx_len = t_build_custom_beacon(bssid_mix, "StallAP", 11u, 0x0401u,
                                             rates_mix, sizeof(rates_mix), NULL, 0u, NULL, 0u, NULL, 0u, g_hal_rx_buf);
        mc_wifi_rt_poll(1000u);
        memset(frame_a, 0, 32u);
        frame_a[0] = (u8)WLAN_SUB_AUTH;
        memcpy(frame_a + 4u, sta_mac, 6u); memcpy(frame_a + 10u, bssid_mix, 6u); memcpy(frame_a + 16u, bssid_mix, 6u);
        memcpy(g_hal_rx_buf, frame_a, 30u); g_hal_rx_len = 30u; mc_wifi_rt_poll(1010u);
        frame_a[0] = (u8)WLAN_SUB_ASSOC_RESP; frame_a[28] = 1u; frame_a[29] = 0xC0u;
        memcpy(g_hal_rx_buf, frame_a, 30u); g_hal_rx_len = 30u; mc_wifi_rt_poll(1020u);
        CHECK_EQ(g_mock_tx_rate, WIFI_TX_RATE_6M, "D352-RXS: CONNECTED at 6M");
        g_wifi_net[NET_OFF_DHCP_STATE] = DHCP_ST_BOUND;
        wr_le32(g_wifi_net + NET_OFF_IP, 0x0204A8C0u);
        wr_le32(g_wifi_net + NET_OFF_GW, 0u);
        wr_le32(g_wifi_net + NET_OFF_DNS_RESULT, 0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_SNTP_EPOCH, 1750000100u);
        g_hal_rx_len = 0u; g_hal_tx_qn = 0u;
        mc_wifi_rt_poll(16100u); /* RX stall #1 -> recover, stays CONNECTED */
        CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_CONNECTED, "D352-RXS: stall #1 stays CONNECTED");
        g_hal_rx_len = 0u; g_hal_tx_qn = 0u;
        mc_wifi_rt_poll(31200u); /* RX stall #2 -> AUTH at 1M */
        CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_AUTH, "D352-RXS: stall #2 -> AUTH");
        CHECK(g_hal_tx_qn >= 1u && g_hal_tx_q[0][0] == (u8)WLAN_SUB_AUTH, "D352-RXS: sent AUTH");
        CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_1M, "D352-RXS: RX stall x2 AUTH sent at 1M");
        mc_wifi_rt_stop();

        /* 2B: ARP KA probe #3 drops 6M->1M on mixed AP, and 4-probe timeout resets 6M->1M before AUTH */
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"KaAP", 4u, (const u8 *)"", 0u), 0u, "D352-KA: start");
#if defined(ARCH_XTENSA)
        extern u32 mc_wifi_rt_coex_hint(u32 now_ms, u32 lookahead_ms);
        extern u32 mc_wifi_rt_short_rate(const u8 *, u32, u32, u32, u32 *);
        extern u32 mc_wifi_rt_short_defer(u32);
        CHECK_EQ(mc_wifi_rt_coex_hint(999u, 20u), WIFI_PTI_SCAN, "coex scan");
#endif
        u32 bcn_l = t_build_custom_beacon(bssid_mix, "KaAP", 11u, 0x0401u,
                                          rates_mix, sizeof(rates_mix), NULL, 0u, NULL, 0u, NULL, 0u, frame_b);
        memcpy(g_hal_rx_buf, frame_b, bcn_l); g_hal_rx_len = bcn_l; mc_wifi_rt_poll(1000u);
#if defined(ARCH_XTENSA)
        CHECK_EQ(mc_wifi_rt_coex_hint(1000u, 20u), WIFI_PTI_JOIN, "coex authentication");
#endif
        memset(frame_a, 0, 32u);
        frame_a[0] = (u8)WLAN_SUB_AUTH;
        memcpy(frame_a + 4u, sta_mac, 6u); memcpy(frame_a + 10u, bssid_mix, 6u); memcpy(frame_a + 16u, bssid_mix, 6u);
        memcpy(g_hal_rx_buf, frame_a, 30u); g_hal_rx_len = 30u; mc_wifi_rt_poll(1010u);
        frame_a[0] = (u8)WLAN_SUB_ASSOC_RESP; frame_a[28] = 1u; frame_a[29] = 0xC0u;
        memcpy(g_hal_rx_buf, frame_a, 30u); g_hal_rx_len = 30u; mc_wifi_rt_poll(1020u);
        g_wifi_net[NET_OFF_DHCP_STATE] = DHCP_ST_BOUND;
        wr_le32(g_wifi_net + NET_OFF_IP, 0x0204A8C0u);
        wr_le32(g_wifi_net + NET_OFF_MASK, 0x00FFFFFFu);
        wr_le32(g_wifi_net + NET_OFF_GW, 0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_DNS_RESULT, 0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_SNTP_EPOCH, 1750000100u);
        mc_net_arp_update(g_wifi_net, 0x0104A8C0u, bssid_mix);
        /* Keep g_wifi_rx_last_ms fresh with non-unicast beacon so 15s RX stall doesn't interfere */
        memcpy(g_hal_rx_buf, frame_b, bcn_l); g_hal_rx_len = bcn_l; mc_wifi_rt_poll(12000u);
#if defined(ARCH_XTENSA)
        static u8 data[1556] = {0x08, 1};
        memcpy(data+4, bssid_mix, 6u);
        u8 keepalive[24] = {0x48, 1};
        memcpy(keepalive+4, bssid_mix, 6u);
        memcpy(keepalive+10, sta_mac, 6u);
        memcpy(keepalive+16, bssid_mix, 6u);
        CHECK(mc_wifi_rt_short_rate(keepalive, 24, 0, 375, 0), "allow own awake keepalive");
        keepalive[1] = 0x11;
        CHECK(!mc_wifi_rt_short_rate(keepalive, 24, 0, 375, 0), "no PM transition");
        keepalive[1] = 1;
        keepalive[16] ^= 2;
        CHECK(!mc_wifi_rt_short_rate(keepalive, 24, 0, 375, 0), "no foreign keepalive");
        data[1] = 5;
        CHECK(!mc_wifi_rt_short_rate(data, 744, 0, 1000, 0), "refuse raw fragment");
        data[1] = 1;
        data[22] = 1;
        CHECK(!mc_wifi_rt_short_rate(data, 836, 0, 1000, 0), "refuse raw suffix");
        data[1] = 5;
        CHECK(!mc_wifi_rt_short_rate(data, 552, 0, 1000, 0), "no raw middle");
        data[22] = 2;
        data[1] = 1;
        CHECK(!mc_wifi_rt_short_rate(data, 428, 0, 1000, 0), "no raw final");
        data[22] = 0;
        CHECK_EQ(mc_wifi_rt_short_rate(data, 360, 0, 1000, 0), 11, "6M short grant");
        CHECK_EQ(mc_wifi_rt_short_rate(data, 361, 0, 1000, 0), 15, "9M short grant");
        CHECK_EQ(mc_wifi_rt_short_rate(data, 720, 11, 1000, 0), 10, "12M short grant");
        CHECK_EQ(mc_wifi_rt_short_rate(data, 768, 0, 1000, 0), 14, "18M short grant");
        CHECK_EQ(mc_wifi_rt_short_rate(data, 1081, 0, 1000, 0), 0, "no advertised faster rate");
        u8 hi_rates = g_wifi_mac[484]; /* ap_supp_rates_hi */
        CHECK_EQ(mc_wifi_rt_short_rate(data,1548,11,1100,0),0,"AP lacks 24M and above");
        g_wifi_mac[484] = 15;
        CHECK_EQ(mc_wifi_rt_short_rate(data,1548,11,1000,0),13,"tight 36M");
        CHECK_EQ(mc_wifi_rt_short_rate(data,1548,11,1100,0),9,"24M with full backoff");
        CHECK_EQ(mc_wifi_rt_short_rate(data,1548,11,1800,0),10,"12M with full backoff");
        g_wifi_mac[484] = 8;
        CHECK_EQ(mc_wifi_rt_short_rate(data,1556,11,1100,0),12,"skip absent rates");
        g_wifi_mac[484] = hi_rates;
        CHECK_EQ(mc_wifi_rt_short_rate(data, 768, 0, 486, 0), 14, "87 symbols fit");
        CHECK_EQ(mc_wifi_rt_short_rate(data, 768, 0, 485, 0), 0, "one symbol too short");
        CHECK_EQ(mc_wifi_rt_short_rate(data, 128, 11, 448, 0), 14, "maximize backoff");
        CHECK_EQ(mc_wifi_rt_short_rate(data, 128, 11, 353, 0), 0, "invalid short budget");
        CHECK_EQ(mc_wifi_rt_short_rate(data, 128, 11, ~0u, 0), 0, "invalid long budget");
        u32 launch_us = ~0u;
        CHECK_EQ(mc_wifi_rt_short_rate(data, 768, 0, 487, &launch_us), 14, "18M deadline");
        CHECK_EQ(launch_us, 1, "one us remains");
        data[4] ^= 2;
        CHECK_EQ(mc_wifi_rt_short_rate(data, 768, 0, 1000, 0), 0, "different AP");
        data[4] ^= 2;
        CHECK(!mc_wifi_rt_short_defer(12100), "no early deferral");
        CHECK(mc_wifi_rt_short_defer(12101), "protect imminent beacon");
        CHECK(mc_wifi_rt_short_defer(12102), "same opportunity still deferred");
        CHECK(!mc_wifi_rt_short_defer(12205), "no starvation at matching cadence");
        CHECK(mc_wifi_rt_short_defer(12922), "long TX-only lookahead");
        CHECK(!mc_wifi_rt_short_defer(13126), "expire stale timing");
        CHECK_EQ(mc_wifi_rt_coex_hint(12082u, 20u), WIFI_PTI_DATA, "100 TU exceeds 102ms");
        CHECK_EQ(mc_wifi_rt_coex_hint(12083u, 20u), WIFI_PTI_BEACON, "AP beacon expected");
        CHECK_EQ(mc_wifi_rt_coex_hint(12071u, 32u), WIFI_PTI_BEACON, "long BLE gap");
        CHECK_EQ(mc_wifi_rt_coex_hint(12288u, 20u), WIFI_PTI_BEACON, "third prediction");
        CHECK_EQ(mc_wifi_rt_coex_hint(12409u, 20u), WIFI_PTI_DATA, "expired beacon hint");
        for (u32 i = 0; i < 4u; ++i) {
            memcpy(g_hal_rx_buf, frame_b, bcn_l);
            if (i == 0) g_hal_rx_buf[16] ^= 1u;
            if (i == 1) g_hal_rx_buf[10] ^= 1u;
            if (i == 2) g_hal_rx_buf[32] = 0u;
            g_hal_rx_len = i == 3 ? 32u : bcn_l;
            mc_wifi_rt_poll(12500u + i);
        }
        CHECK_EQ(mc_wifi_rt_coex_hint(12590u, 20u), WIFI_PTI_DATA, "ignore foreign or invalid beacons");
        t_pass("S3 Wi-Fi scan, join and beacon prediction for the associated AP");
        g_hal_tx_qn = 0u;
        memcpy(g_hal_rx_buf, frame_b, bcn_l);
        g_hal_rx_buf[10] ^= 2u; g_hal_rx_buf[16] ^= 2u;
        g_hal_rx_len = bcn_l;
        mc_wifi_rt_poll(17999u);
        CHECK_EQ(g_hal_tx_qn, 0, "no early link probe");
        mc_wifi_rt_poll(18000u);
        CHECK_EQ(g_hal_tx_qn, 1u, "foreign BSSID cannot mask own beacon loss");
        t_pass("S3 Wi-Fi lost own BSSID accelerates keepalive before recovery");
#else
        g_hal_tx_qn = 0u; g_hal_rx_len = 0u;
        mc_wifi_rt_poll(21100u); /* KA probe #1 (ka_probes 0->1) at 6M */
#endif
        CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_6M, "D352-KA: probe #1 at 6M");
        g_hal_tx_qn = 0u; memcpy(g_hal_rx_buf, frame_b, bcn_l); g_hal_rx_len = bcn_l;
        mc_wifi_rt_poll(24200u); /* KA probe #2 (ka_probes 1->2) at 6M */
        CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_6M, "D352-KA: probe #2 at 6M");
        g_hal_tx_qn = 0u; g_hal_rx_len = 0u;
        mc_wifi_rt_poll(27300u); /* KA probe #3 (ka_probes==2) -> falls back 6M->1M! */
        CHECK(g_hal_tx_qn >= 2u, "D352-KA: probe #3 sent Null + ARP");
        CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_1M, "D352-KA: probe #3 fell back 6M->1M");
        /* Restore 6M via wifi rate auto before probe #4 & timeout so KA timeout reset is verified */
        mc_wifi_rt_cli((const u8 *)"wifi rate auto", 14u, 27400u, cli_out, sizeof(cli_out));
        CHECK_EQ(g_mock_tx_rate, WIFI_TX_RATE_6M, "D352-KA: wifi rate auto restored 6M");
        g_hal_tx_qn = 0u; memcpy(g_hal_rx_buf, frame_b, bcn_l); g_hal_rx_len = bcn_l;
        mc_wifi_rt_poll(30400u); /* probe #4 (ka_probes 3->4) */
        g_hal_tx_qn = 0u; g_hal_rx_len = 0u;
        mc_wifi_rt_poll(33500u); /* ka_probes>=4 -> re-auth at 1M */
        CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_AUTH, "D352-KA: 4-probe timeout -> AUTH");
        CHECK(g_hal_tx_qn >= 1u && g_hal_tx_q[0][0] == (u8)WLAN_SUB_AUTH, "D352-KA: sent AUTH");
        CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_1M, "D352-KA: 4-probe timeout AUTH sent at 1M");

        /* 2C: Sticky wifi rate 1|6|auto across reconnect/CONNECTED + stale last_status clearing/alternation */
        u32 cl = mc_wifi_rt_cli((const u8 *)"wifi rate 1", 11u, 33600u, cli_out, sizeof(cli_out));
        CHECK(cl > 0u && t_strfind((const char *)cli_out, cl, "OK WIFI RATE 1M") >= 0, "D352-STICKY: cli rate 1 ok");
        frame_a[0] = (u8)WLAN_SUB_AUTH; frame_a[28] = 0u; frame_a[29] = 0u;
        g_hal_tx_qn = 0u; memcpy(g_hal_rx_buf, frame_a, 30u); g_hal_rx_len = 30u; mc_wifi_rt_poll(33610u);
        frame_a[0] = (u8)WLAN_SUB_ASSOC_RESP; frame_a[28] = 1u; frame_a[29] = 0xC0u;
        g_hal_tx_qn = 0u; memcpy(g_hal_rx_buf, frame_a, 30u); g_hal_rx_len = 30u; mc_wifi_rt_poll(33620u);
        CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_CONNECTED, "D352-STICKY: reconnected");
        CHECK_EQ(g_mock_tx_rate, WIFI_TX_RATE_1M, "D352-STICKY: wifi rate 1 survived CONNECTED upgrade");
        g_hal_tx_qn = 0u; g_hal_rx_len = 0u;
        mc_wifi_rt_poll(34020u); /* DHCP DISCOVER */
        CHECK_EQ(g_hal_tx_rates[0], WIFI_TX_RATE_1M, "D352-STICKY: DHCP sent at locked 1M");

        cl = mc_wifi_rt_cli((const u8 *)"wifi rate auto", 14u, 34100u, cli_out, sizeof(cli_out));
        CHECK(cl > 0u && t_strfind((const char *)cli_out, cl, "OK WIFI RATE AUTO") >= 0, "D352-STICKY: rate auto ok");
        CHECK_EQ(g_mock_tx_rate, WIFI_TX_RATE_6M, "D352-STICKY: wifi rate auto restored 6M in CONNECTED");

        /* Inject DEAUTH (reason=2 -> last_status=0x8002) and verify 1M/6M handshake alternation is NOT blocked */
        u8 deauth[26];
        memset(deauth, 0, sizeof(deauth));
        deauth[0] = (u8)WLAN_SUB_DEAUTH;
        memcpy(deauth + 4u, sta_mac, 6u); memcpy(deauth + 10u, bssid_mix, 6u); memcpy(deauth + 16u, bssid_mix, 6u);
        deauth[24u] = 2u; deauth[25u] = 0u;
        g_hal_tx_qn = 0u; memcpy(g_hal_rx_buf, deauth, sizeof(deauth)); g_hal_rx_len = sizeof(deauth);
        mc_wifi_rt_poll(34200u);
        CHECK_EQ(rd_le16(g_wifi_mac + 386u), 0x8002u, "D352-ST: DEAUTH latched last_status=0x8002 (rc=R2)");
        CHECK_EQ(g_mock_tx_rate, WIFI_TX_RATE_1M, "D352-ST: DEAUTH reset rate to 1M");
        u32 saw_6m_alt = 0u;
        for (u32 rt = 1u; rt <= 4u; rt++) {
            g_hal_tx_qn = 0u; g_hal_rx_len = 0u;
            mc_wifi_rt_poll(34200u + rt * 650u);
            if (g_hal_tx_qn >= 1u && g_hal_tx_rates[0] == WIFI_TX_RATE_6M) saw_6m_alt = 1u;
        }
        CHECK_EQ(saw_6m_alt, 1u, "D352-ST: prior rc=R2 (0x8002) does NOT block 1M/6M AUTH alternation");

        /* Reaching DHCP_ST_BOUND clears stale last_status -> 0 */
        g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
        g_wifi_net[NET_OFF_DHCP_STATE] = DHCP_ST_BOUND;
        wr_le32(g_wifi_net + NET_OFF_IP, 0x0204A8C0u);
        g_hal_rx_len = 0u;
        mc_wifi_rt_poll(38000u);
        CHECK_EQ(rd_le16(g_wifi_mac + 386u), 0u, "D352-ST: DHCP_ST_BOUND clears stale last_status");
        mc_wifi_rt_stop();
        t_pass("D352 RX-Stall/KA Basic-Rate Resets + Sticky Rate CLI + last_status Unblock");
    }

    /* 3. PTK rekey encrypted M3-retry CCMP PN monotonicity (no PN=1 nonce reuse under old TK) */
    {
        const u8 r_sta[6] = { 0x02,0x44,0x55,0x66,0x77,0x99 };
        const u8 r_ap[6]  = { 0x02,0xAA,0xBB,0xCC,0xDD,0x99 };
        const u8 ssid[8]  = "RekeyPN!";
        const u8 pwd[10]  = "Secret2026";
        u32 tx_l = 0u, eth_l = 0u, tx2_l = 0u, eth2_l = 0u;

        mc_wifi_init(sta_st, r_sta, WIFI_MODE_STA, ssid, 8u, pwd, 10u);
        mc_wifi_init(ap_st,  r_ap,  WIFI_MODE_AP,  ssid, 8u, pwd, 10u);
        u32 blen = mc_wifi_build_mgmt(ap_st, WLAN_SUB_BEACON, frame_a);
        mc_wifi_handle_rx(sta_st, frame_a, blen, frame_b, &tx_l, eth_a, &eth_l);
        mc_wifi_handle_rx(ap_st,  frame_b, tx_l, frame_a, &tx2_l, eth_b, &eth2_l);
        mc_wifi_handle_rx(sta_st, frame_a, tx2_l, frame_b, &tx_l, eth_a, &eth_l);
        mc_wifi_handle_rx(ap_st,  frame_b, tx_l, frame_a, &tx2_l, eth_b, &eth2_l);
        mc_wifi_handle_rx(sta_st, frame_a, tx2_l, frame_b, &tx_l, eth_a, &eth_l);
        tx2_l = mc_wifi_build_eapol(ap_st, 1u, frame_a);
        mc_wifi_handle_rx(sta_st, frame_a, tx2_l, frame_b, &tx_l, eth_a, &eth_l);
        mc_wifi_handle_rx(ap_st,  frame_b, tx_l, frame_a, &tx2_l, eth_b, &eth2_l);
        mc_wifi_handle_rx(sta_st, frame_a, tx2_l, frame_b, &tx_l, eth_a, &eth_l);
        mc_wifi_handle_rx(ap_st,  frame_b, tx_l, frame_a, &tx2_l, eth_b, &eth2_l);
        CHECK_EQ(sta_st[WIFI_OFF_STATE], WIFI_ST_CONNECTED, "D352-REKEY: initial CONNECTED");

        /* Advance pre-rekey STA tx_pn to 5 by sending 5 encrypted data frames */
        u8 deth[60];
        memset(deth, 0, sizeof(deth));
        memcpy(deth, r_ap, 6u); memcpy(deth + 6u, r_sta, 6u);
        deth[12u] = 0x08u; deth[13u] = 0x00u;
        for (u32 k = 0u; k < 5u; k++) {
            u32 dl = mc_wifi_wrap_data(sta_st, deth, sizeof(deth), frame_a, sizeof(frame_a));
            CHECK(mc_wifi_unwrap_data(ap_st, frame_a, dl, eth_b, sizeof(eth_b)) == (i32)sizeof(deth),
                  "D352-REKEY: pre-rekey data ok");
        }
        u32 pre_pn = rd_le32(sta_st + WIFI_OFF_TX_PN);
        CHECK_EQ(pre_pn, 5u, "D352-REKEY: pre-rekey tx_pn == 5");

        u8 old_ptk[48];
        memcpy(old_ptk, sta_st + WIFI_OFF_PTK, 48u);
        u8 new_anonce[32];
        for (u32 i = 0u; i < 32u; i++) new_anonce[i] = (u8)(0x71u + i);
        memcpy(ap2_st, ap_st, WIFI_STATE_SIZE);
        /* New PTK on AP resets its RX replay counters when installed after M4 */
        memset(ap2_st + WIFI_OFF_RX_PN, 0, 8u);
        memset(ap2_st + 332u, 0, 48u);
        ap2_st[WIFI_OFF_STATE] = WIFI_ST_EAPOL_M1;
        memcpy(ap2_st + WIFI_OFF_ANONCE, new_anonce, 32u);

        u8 rpl[8] = { 0,0,0,0, 0,0,0,20 };
        u32 pt_m1 = t_build_ap_eapol_frame(r_sta, r_ap, r_ap, 2u, 0x008Au, 16u,
                                           rpl, new_anonce, NULL, 0u, NULL, 0u, 0u, frame_a);
        u8 ap_pn[6] = { 30u, 0, 0, 0, 0, 0 };
        memcpy(frame_c, frame_a, 24u); frame_c[1] |= WLAN_FC1_PROTECTED;
        u32 enc_m1 = 24u + mc_ccmp_encrypt(old_ptk + 32u, frame_c, ap_pn,
                                           frame_a + 24u, pt_m1 - 24u, frame_c + 24u);
        tx_l = 0u; eth_l = 0u;
        CHECK_EQ((u32)mc_wifi_handle_rx(sta_st, frame_c, enc_m1, frame_b, &tx_l, eth_a, &eth_l), 3u,
                 "D352-REKEY: enc M1 -> M2");
        CHECK(mc_wifi_unwrap_data(ap_st, frame_b, tx_l, eth_b, sizeof(eth_b)) >= 14 + 99,
              "D352-REKEY: AP decrypted M2");
        memcpy(ap2_st + WIFI_OFF_SNONCE, eth_b + 14u + 17u, 32u);
        mc_wifi_derive_ptk(ap2_st);

        ap2_st[WIFI_OFF_FLAGS] &= (u8)~WIFI_FLG_PTK_VALID;
        u32 pt_m3 = mc_wifi_build_eapol(ap2_st, 3u, frame_a);
        ap2_st[WIFI_OFF_FLAGS] |= (u8)WIFI_FLG_PTK_VALID;
        frame_a[32u + 16u] = 21u;
        memset(frame_a + 32u + 81u, 0, 16u);
        {
            u8 mic20[20];
            mc_hmac_sha1(ap2_st + WIFI_OFF_PTK, 16u, frame_a + 32u, pt_m3 - 32u, mic20);
            memcpy(frame_a + 32u + 81u, mic20, 16u);
        }
        ap_pn[0] = 31u;
        memcpy(frame_c, frame_a, 24u); frame_c[1] |= WLAN_FC1_PROTECTED;
        u32 enc_m3 = 24u + mc_ccmp_encrypt(old_ptk + 32u, frame_c, ap_pn,
                                           frame_a + 24u, pt_m3 - 24u, frame_c + 24u);
        tx_l = 0u; eth_l = 0u;
        CHECK_EQ((u32)mc_wifi_handle_rx(sta_st, frame_c, enc_m3, frame_b, &tx_l, eth_a, &eth_l), 3u,
                 "D352-REKEY: enc M3 -> M4 #1");
        u32 pn_m4_1 = t_ccmp_hdr_pn32(frame_b);
        CHECK(pn_m4_1 > pre_pn, "D352-REKEY: M4 #1 PN > pre-rekey PN");
        CHECK_EQ(rd_le32(sta_st + WIFI_OFF_TX_PN), 0u, "D352-REKEY: new-TK tx_pn reset to 0");
        CHECK(mc_wifi_unwrap_data(ap_st, frame_b, tx_l, eth_b, sizeof(eth_b)) >= 14 + 99,
              "D352-REKEY: AP decrypted M4 #1 under old TK");

        /* Simulate AP missing M4 #1 and retransmitting encrypted M3 (higher AP CCMP PN, same EAPOL replay cnt) */
        ap_pn[0] = 32u;
        u32 enc_m3_rtx = 24u + mc_ccmp_encrypt(old_ptk + 32u, frame_c, ap_pn,
                                               frame_a + 24u, pt_m3 - 24u, frame_c + 24u);
        tx_l = 0u; eth_l = 0u;
        CHECK_EQ((u32)mc_wifi_handle_rx(sta_st, frame_c, enc_m3_rtx, frame_b, &tx_l, eth_a, &eth_l), 3u,
                 "D352-REKEY: enc M3 retry -> M4 #2");
        u32 pn_m4_2 = t_ccmp_hdr_pn32(frame_b);
        CHECK_EQ(pn_m4_2, pn_m4_1 + 1u, "D352-REKEY: retry M4 #2 PN strictly monotonic (NO PN=1 nonce reuse!)");
        CHECK_EQ(rd_le32(sta_st + WIFI_OFF_TX_PN), 0u, "D352-REKEY: new-TK tx_pn still untouched (0)");
        CHECK(mc_wifi_unwrap_data(ap_st, frame_b, tx_l, eth_b, sizeof(eth_b)) >= 14 + 99,
              "D352-REKEY: AP accepted retry M4 #2 without CCMP replay drop");
        /* First new-TK data frame starts cleanly at PN=1 and decrypts on ap2 */
        u32 new_dl = mc_wifi_wrap_data(sta_st, deth, sizeof(deth), frame_a, sizeof(frame_a));
        CHECK_EQ(t_ccmp_hdr_pn32(frame_a), 1u, "D352-REKEY: first new-TK data frame uses PN=1");
        CHECK(mc_wifi_unwrap_data(ap2_st, frame_a, new_dl, eth_b, sizeof(eth_b)) == (i32)sizeof(deth),
              "D352-REKEY: ap2 decrypted first new-TK frame");
        t_pass("D352 PTK Rekey Encrypted M3-Retry CCMP PN Monotonicity");
    }

    /* 4. Honest get_mqtt_info + DHCP expiry / DHCP NAK / mc_wifi_rt_stop fwstore teardown & server preservation */
    {
        TestFwQuery q;
        TestFwOffer off;
        TestFwFetchJob job;
        memset(&q, 0, sizeof(q));
        q.board = 9u; q.role = 1u; q.channel = 0u; q.counter = 1u;
        q.base_len = 100000u; q.max_file = 8192u;

        /* 4A: DHCP lease expiry -> ip=0, mqtt_info[0]=0, fwstore_sync(0), custom fw.server preserved */
        mc_fwstore_init(&g_esp_flash_ops, 0u, 8192u, 1u);
        mc_fwstore_sync(1u, "ota.custom.test", 100u);
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"ExpAP", 5u, (const u8 *)"", 0u), 0u, "D352-EXP: start");
        g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
        g_wifi_mac[WIFI_OFF_FLAGS] = 0u;
        memcpy(g_wifi_mac + WIFI_OFF_BSSID, bssid_mix, 6u);
        g_wifi_net[NET_OFF_DHCP_STATE] = DHCP_ST_BOUND;
        wr_le32(g_wifi_net + NET_OFF_IP, 0x0204A8C0u);
        wr_le32(g_wifi_net + NET_OFF_MASK, 0x00FFFFFFu);
        wr_le32(g_wifi_net + NET_OFF_GW, 0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_DNS_RESULT, 0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_SNTP_EPOCH, 1750000200u);
        wr_le32(g_wifi_net + 616u, 60u);   /* dhcp_lease_sec = 60s */
        wr_le32(g_wifi_net + 620u, 1000u); /* dhcp_bound_ms  = 1000 */
        u32 minfo[5];
        mc_wifi_rt_get_mqtt_info(minfo);
        CHECK_EQ(minfo[0], 1u, "D352-EXP: mqtt_info wifi==1 when st=6 ip!=0");

        g_hal_rx_len = 0u; g_hal_tx_qn = 0u;
        mc_wifi_rt_poll(62000u); /* age 61000ms >= 60000ms -> lease expiry */
        CHECK_EQ(mc_wifi_rt_get_ip(), 0u, "D352-EXP: lease expiry clears ip -> 0");
        mc_wifi_rt_get_mqtt_info(minfo);
        CHECK_EQ(minfo[0], 0u, "D352-EXP: mqtt_info wifi==0 after lease expiry (st=6, ip=0)");
        CHECK_EQ(mc_fwstore_is_online(), 0u, "D352-EXP: lease expiry called mc_fwstore_sync(0)");
        mc_fwstore_sync(1u, NULL, 200u);
        mc_fwstore_offer(&q, 200u, &off);
        CHECK_EQ(off.status, 1u, "D352-EXP: fwstore queues job after re-sync");
        CHECK_EQ(mc_fwstore_take_pending_fetch(&job), 1u, "D352-EXP: took job");
        CHECK(memcmp(job.server, "ota.custom.test", 16u) == 0, "D352-EXP: custom fw.server preserved across ip loss");
        mc_fwstore_init(&g_esp_flash_ops, 0u, 8192u, 1u);

        /* 4B: DHCP NAK during T1 renew -> ip=0, mqtt_info[0]=0, fwstore_sync(0) */
        mc_fwstore_sync(1u, "ota.custom.test", 300u);
        g_wifi_net[NET_OFF_DHCP_STATE] = DHCP_ST_BOUND;
        g_wifi_net[624u] = 1u; /* dhcp_renewing = 1 (T1 renew in flight) */
        wr_le32(g_wifi_net + NET_OFF_IP, 0x0204A8C0u);
        wr_le32(g_wifi_net + 616u, 3600u);
        wr_le32(g_wifi_net + 620u, 62000u);
        u32 xid = rd_le32(g_wifi_net + NET_OFF_DHCP_XID);
        mc_wifi_init(ap_st, bssid_mix, WIFI_MODE_AP, (const u8 *)"ExpAP", 5u, (const u8 *)"", 0u);
        ap_st[WIFI_OFF_FLAGS] = 0u;
        memcpy(ap_st + WIFI_OFF_PEER_MAC, sta_mac, 6u);
        mc_net_init(ap_net, bssid_mix, 1u);
        u8 nak[260];
        memset(nak, 0, sizeof(nak));
        nak[0] = 2u; nak[1] = 1u; nak[2] = 6u;
        wr_le32(nak + 4u, xid);
        memcpy(nak + 28u, sta_mac, 6u);
        nak[236] = 0x63u; nak[237] = 0x82u; nak[238] = 0x53u; nak[239] = 0x63u;
        nak[240] = 53u; nak[241] = 1u; nak[242] = 6u /* DHCP_MSG_NAK */; nak[243] = 255u;
        u32 el = mc_net_build_udp(ap_net, sta_mac, 0xFFFFFFFFu, UDP_PORT_DHCP_SRV, UDP_PORT_DHCP_CLI,
                                  nak, sizeof(nak), eth_a);
        g_hal_rx_len = mc_wifi_wrap_data(ap_st, eth_a, el, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(62100u);
        CHECK_EQ(mc_wifi_rt_get_ip(), 0u, "D352-NAK: DHCP NAK clears ip -> 0");
        mc_wifi_rt_get_mqtt_info(minfo);
        CHECK_EQ(minfo[0], 0u, "D352-NAK: mqtt_info wifi==0 after DHCP NAK");
        CHECK_EQ(mc_fwstore_is_online(), 0u, "D352-NAK: DHCP NAK called mc_fwstore_sync(0)");

        /* 4C: mc_wifi_rt_stop() drains untaken pending_ready job (no fetching deadlock!) & preserves fw.server */
        mc_fwstore_sync(1u, NULL, 400u);
        mc_fwstore_offer(&q, 400u, &off);
        CHECK_EQ(off.status, 1u, "D352-STOPA: queued pending job");
        mc_wifi_rt_stop();
        CHECK_EQ(mc_fwstore_is_online(), 0u, "D352-STOPA: stop called mc_fwstore_sync(0)");
        CHECK_EQ(mc_fwstore_take_pending_fetch(&job), 0u, "D352-STOPA: untaken pending job drained on stop");
        mc_fwstore_sync(1u, NULL, 405u);
        mc_fwstore_offer(&q, 405u, &off);
        CHECK_EQ(off.status, 1u, "D352-STOPA: no fetching deadlock after stop");
        CHECK_EQ(mc_fwstore_take_pending_fetch(&job), 1u, "D352-STOPA: new job taken cleanly");
        CHECK(memcmp(job.server, "ota.custom.test", 16u) == 0, "D352-STOPA: custom fw.server preserved");

        /* 4D: mc_wifi_rt_stop() during active FWF_CONNECT clears fetching AND emits zero TCP FIN TX */
        mc_fwstore_init(&g_esp_flash_ops, 0u, 8192u, 1u);
        mc_fwstore_sync(1u, "192.168.4.1", 500u);
        mc_fwstore_offer(&q, 500u, &off);
        CHECK_EQ((u32)mc_wifi_rt_start_sta((const u8 *)"StopFwf", 7u, (const u8 *)"", 0u), 0u, "D352-STOPB: start");
        g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
        g_wifi_mac[WIFI_OFF_FLAGS] = 0u;
        memcpy(g_wifi_mac + WIFI_OFF_BSSID, bssid_mix, 6u);
        g_wifi_net[NET_OFF_DHCP_STATE] = DHCP_ST_BOUND;
        wr_le32(g_wifi_net + NET_OFF_IP, 0x0204A8C0u);
        wr_le32(g_wifi_net + NET_OFF_MASK, 0x00FFFFFFu);
        wr_le32(g_wifi_net + NET_OFF_GW, 0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_DNS_RESULT, 0x0104A8C0u);
        wr_le32(g_wifi_net + NET_OFF_SNTP_EPOCH, 1750000500u);
        mc_net_arp_update(g_wifi_net, 0x0104A8C0u, bssid_mix);
        g_hal_tx_qn = 0u; g_hal_rx_len = 0u;
        mc_wifi_rt_poll(1000u); /* takes pending fetch -> FWF_CONNECT (sends SYN) */
        CHECK_EQ(mc_wifi_rt_fwfetch_progress(0, 0), 1u, "D352-STOPB: fwfetch active in FWF_CONNECT");
        g_hal_tx_qn = 0u;
        mc_wifi_rt_stop();
        CHECK_EQ(g_hal_tx_qn, 0u, "D352-STOPB: mc_wifi_rt_stop skipped live TCP FIN TX");
        CHECK_EQ(mc_fwstore_is_online(), 0u, "D352-STOPB: fwstore offline after stop");
        mc_fwstore_sync(1u, NULL, 510u);
        mc_fwstore_offer(&q, 510u, &off);
        CHECK_EQ(off.status, 1u, "D352-STOPB: no fetching deadlock after active-fetch stop");
        CHECK_EQ(mc_fwstore_take_pending_fetch(&job), 1u, "D352-STOPB: new fetch job scheduled cleanly");

        g_rptr_mqtt_brokers = 0x08u;
        g_mock_rssi         = -50;
        g_mock_tx_rate      = 0u;
        t_pass("D352 Honest mqtt_info + DHCP Expiry/NAK/Stop fwstore Teardown");
    }
}

int test_main(void) {
    mc_cli_prefs_ensure_init();
    g_rptr_mqtt_brokers = 0x08u;
    memcpy(g_rptr_mqtt_iata, "OMS", 4u);
    g_rptr_wifi_ps = 0u;
    test_mqtt_flags(7u);
    t_puts("=== MeshCore Pure-ASM Lightweight Wi-Fi Stack Tests ===\n");
    test_wpa2_crypto();
    test_wifi_mac();
    test_net_ip_tcp();
    test_wifi_apps();
    test_ap_http_ota_e2e();
    test_wifi_liveness_regressions();
    test_wifi_realworld_compat();
    test_wifi_fixer_regressions();
    test_wifi_d352_regressions();
    t_puts("=== ALL WI-FI TESTS COMPLETE ===\n");
    return 0;
}
