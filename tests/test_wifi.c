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
extern u32  mc_tcp_tick(void *net, u32 now_ms, u32 comp_idle_ms, u8 *tx_out);
extern u32  g_wifi_mqtt_pub_cnt;
u32         g_rptr_mqtt_brokers = 0x08u;
u32         g_rptr_wifi_ps      = 0u;
static u32  g_test_mqtt_flags = 0x07u;
u32         mc_cli_get_mqtt_flags(void) { return g_test_mqtt_flags; }
extern u32  mc_mqtt_format_topic(const u8 *iata, const u8 *pub32, const u8 *leaf, u8 *out, u32 cap);
extern u32  mc_mqtt_format_packet_json(const u8 *node, const u8 *raw, u32 raw_len, u32 rx_meta, u8 *out, u32 cap);
extern u32  mc_mqtt_format_status_json(const u8 *node, const u8 *model, i32 nf, u32 online, u8 *out, u32 cap);

/* Minimal in-memory 802.11 HAL loop for mc_wifi_rt_poll TimeFetch, TCP OTA & AP HTTP OTA loopback */
static u8  g_hal_tx_buf[1600] ALIGN4;
static u32 g_hal_tx_len = 0;
static u8  g_hal_tx_q[4][1600] ALIGN4;
static u32 g_hal_tx_ql[4];
static u32 g_hal_tx_qn = 0;
static u8  g_hal_rx_buf[1600] ALIGN4;
static u32 g_hal_rx_len = 0;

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

void hal_wifi_read_mac(u8 *mac6) {
    mac6[0] = 0x02; mac6[1] = 0x50; mac6[2] = 0x4B; mac6[3] = 0x49; mac6[4] = 0x4F; mac6[5] = 0x01;
}
i32  hal_wifi_init(const u8 *mac6) {
    (void)mac6;
    g_mock_init_cnt++;
    return g_mock_init_rc;
}
void hal_wifi_set_channel(u32 ch) { (void)ch; }
void hal_wifi_set_bssid(const u8 *b) {
    if (!b || (b[0] | b[1] | b[2] | b[3] | b[4] | b[5]) == 0u) g_mock_bssid_clrs++;
    else g_mock_bssid_sets++;
}
void hal_wifi_recover(void) { g_mock_recover_cnt++; }
void hal_wifi_deinit(void)  { g_mock_deinit_cnt++; }
void hal_wifi_rf_sleep(void) { g_mock_rf_sleep_cnt++; }
void hal_wifi_rf_wake(u32 ch) { (void)ch; g_mock_rf_wake_cnt++; }
i32  hal_wifi_tx_wait_ack(u32 timeout_us) { (void)timeout_us; return g_mock_tx_ack_rc; }
i32  hal_wifi_tx_raw(const u8 *frame, u32 len) {
    if (len <= sizeof(g_hal_tx_buf)) {
        memcpy(g_hal_tx_buf, frame, len);
        g_hal_tx_len = len;
        if (g_hal_tx_qn < 4u) {
            memcpy(g_hal_tx_q[g_hal_tx_qn], frame, len);
            g_hal_tx_ql[g_hal_tx_qn] = len;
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

    /* Step A: AP sends Beacon -> STA discovers AP and produces Auth Req */
    u32 blen = mc_wifi_build_mgmt(ap, WLAN_SUB_BEACON, frame_a);
    CHECK(blen > 50, "AP Beacon built");
    u32 tx_len = 0, eth_len = 0;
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
    ev = mc_wifi_handle_rx(ap, frame_b, tx_len, frame_a, &tx_len, eth_buf, &eth_len);
    CHECK((ap[WIFI_OFF_FLAGS] & WIFI_FLG_PTK_VALID) != 0, "AP PTK installed");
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
}

static void test_net_ip_tcp(void) {
    static u8 cli[NET_STATE_SIZE] ALIGN4;
    static u8 srv[NET_STATE_SIZE] ALIGN4;
    static u8 eth_a[512] ALIGN4;
    static u8 eth_b[512] ALIGN4;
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
        u32 rlen = mc_net_build_udp(srv, cli_mac, 0x0204A8C0u, UDP_PORT_DNS, 53001,
                                    dns_pay, aoff + 16, eth_b);
        ev = mc_net_rx_eth(cli, eth_b, rlen, 220, eth_a, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ(cli[NET_OFF_DNS_STATUS], 2, "DNS resolved");
        CHECK_EQ(rd_le32(cli + NET_OFF_DNS_RESULT), 0x04030201u, "DNS A record == 1.2.3.4");

        /* SNTP query + reply (Unix epoch 1750000000 = 0x684EFC80 -> NTP = +0x83AA7E80) */
        u32 slen = mc_net_build_sntp(cli, 0x0104A8C0u, eth_a);
        CHECK_EQ(slen, 42 + 48, "SNTP request built");
        u8 ntp[48];
        memset(ntp, 0, 48);
        ntp[0] = 0x24;
        wr_be32(ntp + 40, 1750000000u + SNTP_EPOCH_OFFSET);
        u32 nrlen = mc_net_build_udp(srv, cli_mac, 0x0204A8C0u, UDP_PORT_SNTP, 12301, ntp, 48, eth_b);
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
        u32 rlen2 = mc_net_build_udp(srv, cli_mac, 0x0204A8C0u, UDP_PORT_DNS, 53001,
                                     dns_uncomp, ao2 + 14, eth_b);
        mc_net_rx_eth(cli, eth_b, rlen2, 240, eth_a, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ(cli[NET_OFF_DNS_STATUS], 2, "#22: uncompressed DNS resolved");
        CHECK_EQ(rd_le32(cli + NET_OFF_DNS_RESULT), 0x08070605u, "#22: uncompressed DNS A == 5.6.7.8");

        /* Issue #22: Zero/invalid SNTP transmit timestamp rejected */
        wr_be32(ntp + 40, 0u);
        nrlen = mc_net_build_udp(srv, cli_mac, 0x0204A8C0u, UDP_PORT_SNTP, 12301, ntp, 48, eth_b);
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
        u32 rlen3 = mc_net_build_udp(srv, cli_mac, 0x0204A8C0u, UDP_PORT_DNS, 53001, dns_err, 12, eth_b);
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

        /* Send TWO pipelined frames in ONE TCP segment: CMD_DEVICE_QUERY + REQ_TYPE_OTA_INFO */
        const u8 pipe[9] = { '<', 2, 0, 22, 3, '<', 1, 0, 0xF5 };
        u32 pseg = mc_tcp_send(ap_net, (u32)cli_sk, pipe, sizeof(pipe), eth_rep);
        g_hal_tx_qn = 0; g_hal_tx_len = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, pseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(2020u);
        /* Expect 2 TX frames: RESP_DEVICE_INFO (> 52 00 0D ...) + OTA_INFO (> .. .. F5 01 ...), piggybacking TCP ACK */
        CHECK_EQ(g_hal_tx_qn, 2u, "STA sent piggybacked DEVICE_INFO + OTA_INFO");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2025u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK_EQ(app_l, 85u, "TCP DEVICE_INFO frame len == 85");
        CHECK_EQ(app_in[0], (u32)'>', "TCP DEVICE_INFO magic");
        CHECK_EQ(app_in[3], 13u, "TCP RESP_CODE_DEVICE_INFO");
        CHECK(t_strfind((const char *)app_in, app_l, "ommesh-fw 1") >= 0, "TCP DEVICE_INFO version");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[1], g_hal_tx_ql[1], eth_tmp, sizeof(eth_tmp));
        app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2026u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK_EQ(app_l, 34u, "TCP OTA_INFO real frame len == 34");
        CHECK_EQ(app_in[0], (u32)'>', "TCP OTA_INFO magic");
        CHECK_EQ(app_in[3], 0xF5u, "TCP OTA_INFO cmd echo");
        CHECK_EQ(app_in[4], 1u, "TCP OTA_INFO has_slot");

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

        jl = mc_mqtt_format_status_json(mq_node, (const u8 *)"Heltec V4", -115, 1, mq_buf, sizeof(mq_buf));
        CHECK(jl > 250 && jl < 600, "MQTT status online JSON len");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"status\":\"online\",\"timestamp\":\"2025-06-15T15:06:40.000000\"") >= 0, "status online ts");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"model\":\"Heltec V4\",\"firmware_version\":\"ommesh-fw #1\"") >= 0, "status model+fw");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"client_version\":\"") >= 0, "status client_version commit");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"radio\":\"868.731000,62.5,7,7\"") >= 0, "status radio string");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"stats\":{\"battery_mv\":4120,\"uptime_secs\":123,\"errors\":2,\"queue_len\":0,\"noise_floor\":-115,\"tx_air_secs\":0,\"rx_air_secs\":0,\"recv_errors\":2}}") >= 0, "status stats block");

        /* Simulate radio accounting with distinct totals, including millisecond carry. */
        mc_stats_note_tx_packet(0, 122750u);
        mc_stats_note_tx_packet(0, 500u);
        mc_stats_note_rx_radio(-95, -6, 456500u);
        jl = mc_mqtt_format_status_json(mq_node, (const u8 *)"Heltec V4", -115, 1, mq_buf, sizeof(mq_buf));
        CHECK(t_strfind((const char *)mq_buf, jl, "\"tx_air_secs\":123,\"rx_air_secs\":456,") >= 0,
              "status reports accumulated radio airtime in whole seconds");

        jl = mc_mqtt_format_status_json(mq_node, (const u8 *)"Heltec V4", -115, 0, mq_buf, sizeof(mq_buf));
        CHECK(t_strfind((const char *)mq_buf, jl, "\"status\":\"offline\"") >= 0, "status offline");
        CHECK(t_strfind((const char *)mq_buf, jl, "\"stats\"") < 0, "status offline omits stats");
        t_pass("MQTT Uplink Formatters (topic, packet JSON, status JSON, Hinnant UTC)");

        /* 9. End-to-End Wi-Fi Runtime MQTT Publisher Loopback (CONNECT -> CONNACK -> status -> packets -> RST reconnect) */
        static u8 mq_rx_app[1536] ALIGN4;
        mc_net_init(ap_net, ap_mac, 1);
        i32 brk_sk = mc_tcp_listen(ap_net, TCP_PORT_MQTT, TCP_ROLE_MQTT1);
        CHECK(brk_sk >= 0, "Mock MQTT broker listening on :1883");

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
        g_test_mqtt_flags = 0x06u; /* automatic status off, packet uplink still enabled */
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
        g_test_mqtt_flags = 0x07u;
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
        /* Queue nine reports during the outage. Only the newest eight may
         * survive; the previous socket's in-flight publication must not replay. */
        for (u32 i = 0u; i < 9u; ++i) {
            const u8 pending[4] = { 0x11, 0xEE, 0xCC, (u8)(0xA0u + i) };
            CHECK_EQ((u32)mc_wifi_rt_mqtt_push(pending, sizeof(pending), rx_meta), 1u,
                     "Queued packet while MQTT is down");
        }

        /* Complete the actual TCP/MQTT handshake against a fresh mock broker. */
        mc_net_init(ap_net, ap_mac, 1);
        brk_sk = mc_tcp_listen(ap_net, TCP_PORT_MQTT, TCP_ROLE_MQTT1);
        CHECK(brk_sk >= 0, "Mock broker listens again");
        g_test_mqtt_flags = 0x06u; /* no retained status in this replay check */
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
        for (u32 tick = 0u; tick < 20u; ++tick) {
            u32 t = 13840u + 50u * tick;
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
                CHECK(resumed < 8u, "MQTT does not replay the old in-flight report");
                char expected[] = "\"raw\":\"11EECCA1\"";
                expected[14] = (char)('1' + resumed);
                CHECK(mq_rx_app[0] == 0x32u &&
                      t_strfind((const char *)mq_rx_app, app_l, expected) >= 0,
                      "MQTT reconnect drains the newest eight reports once and in order");
                ++resumed;
                g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            }
        }
        CHECK_EQ(resumed, 8u, "MQTT reconnect delivered eight queued reports");
        g_test_mqtt_flags = 0x07u;
        t_pass("Wi-Fi Runtime End-to-End MQTT Publisher + TCP ARQ Retransmit Loopback");

        /* 10. Dual-Broker MQTT (meshcoretel.ru DNS + plain meshcore/meshcore auth + concurrent fan-out) */
        g_rptr_mqtt_brokers = 0x00u; /* cleanly close prior ommesh socket */
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(15000u);
        CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(1u), 0u, "Dual-MQTT: ommesh closed when disabled");

        mc_net_init(ap_net, ap_mac, 1);
        i32 brk_om  = mc_tcp_listen(ap_net, TCP_PORT_MQTT, TCP_ROLE_MQTT1);
        i32 brk_mct = mc_tcp_listen(ap_net, TCP_PORT_MQTT, TCP_ROLE_MQTT0);
        CHECK(brk_om >= 0 && brk_mct >= 0, "Dual-MQTT: two mock :1883 listeners ready");

        /* Enable both meshcoretel (0x01) + ommesh (0x08) */
        g_rptr_mqtt_brokers = 0x09u;
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(15100u);
        CHECK_EQ(g_hal_tx_qn, 2u, "Dual-MQTT: sent ommesh SYN + meshcoretel.ru DNS query");
        CHECK_EQ(mc_wifi_rt_timefetch_online(), 1u, "Dual-MQTT: nw.ommesh.ru IP preserved during meshcoretel DNS");

        /* Frame 0: ommesh SYN; Frame 1: UDP DNS query for meshcoretel.ru */
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        tx_l = 0; app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 15105u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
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
        mc_wifi_rt_poll(15110u);
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 15115u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(15120u); /* ommesh CONNECT */
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 15125u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        CHECK(app_l > 400u && t_memfind(mq_rx_app, app_l, exp_om, sizeof(exp_om) - 1u) >= 0,
              "Dual-MQTT: ommesh sent JWT CONNECT with new client_id");
        /* D1: Deliver ommesh 4-byte CONNACK fragmented across TWO 2-byte TCP segments */
        u32 om_ca1 = mc_tcp_send(ap_net, om_srv_sk, connack, 2, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, om_ca1, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(15128u);
        CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(1u), 2u, "Dual-MQTT: ommesh waits after 2/4 CONNACK bytes");
        if (g_hal_tx_qn > 0u) {
            el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
            mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 15129u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        }
        u32 om_ca2 = mc_tcp_send(ap_net, om_srv_sk, connack + 2, 2, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, om_ca2, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(15130u);
        CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(1u), 3u, "Dual-MQTT: ommesh state == UP (3) after split CONNACK");
        /* Drain ommesh initial status & ACK it */
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(15140u);
        CHECK_EQ(g_hal_tx_qn, 1u, "Dual-MQTT: ommesh published online status");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        tx_l = 0; app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 15145u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(15150u);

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
        u32 mct_dns_eth = mc_net_build_udp(ap_net, sta_mac, 0x0204A8C0u, UDP_PORT_DNS, 53001u,
                                           mct_dns_rsp, maoff + 16u, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, mct_dns_eth, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(15160u);

        /* Next poll consumes DNS reply, restores nw.ommesh.ru IP, and dials meshcoretel TCP SYN */
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(15170u);
        CHECK_EQ(rd_le32(g_wifi_net + NET_OFF_DNS_RESULT), 0x0104A8C0u, "Dual-MQTT: DNS result restored after meshcoretel lookup");
        CHECK_EQ(g_hal_tx_qn, 1u, "Dual-MQTT: meshcoretel dialed TCP SYN");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        tx_l = 0; app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 15175u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        CHECK_EQ(tx_l, 58u, "Dual-MQTT: meshcoretel SYN|ACK built");
        u32 mct_srv_sk = app_sk;
        CHECK(mct_srv_sk != om_srv_sk, "Dual-MQTT: meshcoretel uses distinct TCP socket from ommesh");

        /* Feed meshcoretel SYN|ACK -> ACK -> plain CONNECT (mct + 20 hex + meshcore/meshcore) */
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(15180u);
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 15185u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        /* Keep the same three-byte prefix but change byte four for this broker. */
        mq_node[NODE_OFF_PUB_KEY + 3u] ^= 0xFFu;
        static const char exp_mct[] = "\x00\x17" "mct0D75508A4E0800A5D237";
        mc_wifi_rt_poll(15190u);
        CHECK_EQ(g_hal_tx_qn, 1u, "Dual-MQTT: meshcoretel sent MQTT CONNECT");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 15195u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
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
        mc_wifi_rt_poll(15200u);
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
        mc_wifi_rt_poll(15210u);
        CHECK_EQ(g_hal_tx_qn, 1u, "Dual-MQTT: meshcoretel published online status");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        tx_l = 0; app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 15215u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        CHECK(app_l > 300u && mq_rx_app[0] == 0x33u && t_strfind((const char *)mq_rx_app, app_l, "/status") >= 0,
              "Dual-MQTT: meshcoretel status QoS1+Retain");
        CHECK(t_strfind((const char *)mq_rx_app, app_l, "\"tx_air_secs\":123,\"rx_air_secs\":456,") >= 0,
              "automatic MeshCoreTel status carries TX/RX airtime");
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(15220u);

        /* Push 1 LoRa RX packet -> BOTH ommesh AND meshcoretel must publish it! */
        const u8 raw_dual[4] = { 0x11, 0xAA, 0xBB, 0xCC };
        u32 pub_before = g_wifi_mqtt_pub_cnt;
        CHECK_EQ((u32)mc_wifi_rt_mqtt_push(raw_dual, 4, rx_meta), 1u, "Dual-MQTT: LoRa RX queued once");
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(15300u);
        CHECK_EQ(g_hal_tx_qn, 2u, "Dual-MQTT: fan-out sent packet to BOTH brokers");
        CHECK_EQ(g_wifi_mqtt_pub_cnt, pub_before + 2u, "Dual-MQTT: pub_cnt incremented by 2");
        u32 seen_om_pkt = 0u, seen_mct_pkt = 0u;
        for (u32 qi = 0u; qi < 2u; qi++) {
            el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[qi], g_hal_tx_ql[qi], eth_tmp, sizeof(eth_tmp));
            tx_l = 0; app_l = 0;
            mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 15305u + qi, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
            CHECK(mq_rx_app[0] == 0x32u && t_strfind((const char *)mq_rx_app, app_l, "\"raw\":\"11AABBCC\"") >= 0,
                  "Dual-MQTT: broker received exact packet payload");
            if (app_sk == om_srv_sk)  seen_om_pkt  = 1u;
            if (app_sk == mct_srv_sk) {
                seen_mct_pkt = 1u;
                g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            }
        }
        CHECK(seen_om_pkt && seen_mct_pkt, "Dual-MQTT: BOTH ommesh and meshcoretel sockets received packet");

        /* Preference gating: mqtt_tx=0 blocks TX (bit 16) while allowing RX; mqtt_packets=0 blocks all */
        g_test_mqtt_flags = 0x03u; /* status=1, packets=1, tx=0 */
        CHECK_EQ((u32)mc_wifi_rt_mqtt_push(raw_dual, 4, (1u << 16)), 0u, "Dual-MQTT: mqtt.tx=off blocks TX push");
        CHECK_EQ((u32)mc_wifi_rt_mqtt_push(raw_dual, 4, rx_meta), 1u, "Dual-MQTT: mqtt.tx=off allows RX push");
        g_test_mqtt_flags = 0x01u; /* status=1, packets=0, tx=0 */
        CHECK_EQ((u32)mc_wifi_rt_mqtt_push(raw_dual, 4, rx_meta), 0u, "Dual-MQTT: mqtt.packets=off blocks RX push");
        g_test_mqtt_flags = 0x07u;

        /* Disabling ommesh drops ONLY ommesh while meshcoretel stays UP */
        g_rptr_mqtt_brokers = 0x01u;
        g_hal_tx_qn = 0;
        mc_wifi_rt_poll(15400u);
        CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(1u), 0u, "Dual-MQTT: disabling ommesh drops ommesh");
        CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(0u), 3u, "Dual-MQTT: meshcoretel stays UP independently");
        t_pass("Dual-Broker MQTT (meshcoretel.ru DNS + plain auth + dual fan-out + prefs gating)");

#if !defined(ARCH_ARM)
        /* Acknowledge the queued publish so meshcoretel can remain connected. */
        g_hal_tx_qn = 0;
        mc_wifi_rt_poll(15500u);
        CHECK_EQ(g_hal_tx_qn, 1u, "Queued packet sent to meshcoretel");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 15505u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(15600u);
        g_rptr_mqtt_brokers = 0x09u;
        for (u32 round = 0u; round < 2u; round++) {
            /* Simulate three unanswered TCP dials, with normal AP unicast traffic. */
            u32 start = round ? 52000u : 16000u;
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
                mc_wifi_rt_poll(41100u);
                CHECK_EQ(g_hal_tx_qn, 1u, "Refresh ommesh while meshcoretel is up");
                el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
                CHECK(el > 60 && eth_tmp[23] == 17u &&
                      t_strfind((const char *)eth_tmp + 54, (u32)el - 54u, "ommesh") >= 0, "Primary DNS query");
                u32 fin = mc_tcp_close(ap_net, mct_srv_sk, eth_rep);
                g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, fin, g_hal_rx_buf, sizeof(g_hal_rx_buf));
                mc_wifi_rt_poll(41200u);
                CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(0u), 0u, "Secondary FIN received");
            }
        }
        /* With neither address known, both names must get a turn. */
        u32 primary = 0u, secondary = 0u, redial = 0u;
        for (u32 t = 77100u; t < 147100u; t += 1000u) {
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
            len = mc_net_build_udp(ap_net, sta_mac, 0x0204A8C0u, UDP_PORT_DNS, 53001u,
                                   mct_dns_rsp, 28u + qlen, eth_rep);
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

        /* NACK on Null(PM=1) MUST abort sleep! */
        g_mock_tx_ack_rc = 0;
        mc_wifi_rt_poll(t + 200u);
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
        mc_wifi_rt_set_ps(0u, t + 600u);
        g_rptr_mqtt_brokers = 0x08u;
        t_pass("Modem-Sleep: Null(PM=1) ACK Abort + >=110ms Listen Window + GTK Rekey Grace");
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
}

int test_main(void) {
    t_puts("=== MeshCore Pure-ASM Lightweight Wi-Fi Stack Tests ===\n");
    test_wpa2_crypto();
    test_wifi_mac();
    test_net_ip_tcp();
    test_wifi_apps();
    test_ap_http_ota_e2e();
    test_wifi_liveness_regressions();
    t_puts("=== ALL WI-FI TESTS COMPLETE ===\n");
    return 0;
}
