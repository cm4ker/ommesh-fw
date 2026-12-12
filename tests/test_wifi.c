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
#if defined(ARCH_XTENSA)
#include "../src/include/mc_ota.h"
#endif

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

/* --- Part 4: All 7 MeshCore Wi-Fi Applications prototypes --- */
extern void mc_ed25519_from_seed(const u8 *seed32, u8 *prv64, u8 *pub32);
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
extern u32  mc_wifi_rt_grant_companion(const char *peer);
extern void test_set_wifi_app_rs(u32 enabled);
extern u32  mc_wifi_rt_get_ip(void);
static u32 g_tcp_app_calls;
static u32 g_tcp_peer_reads;
#if defined(ARCH_XTENSA)
/* frame_for_stream(send_channel_text_message(0, "hi", 100, Some("Alice"))) */
static const u8 k_channel_text[] = {'<', 9u, 0u, 3u, 0u, 0u, 100u, 0u, 0u, 0u, 'h', 'i'};
static u32 g_tcp_channel_calls;
#endif
u32 g_ui_ble_pin_active;
static u32 g_tcp_screen_calls;
u32 mc_mcep_handle_cmd(void *node, const u8 *body, u32 len, u8 *out, u32 cap) {
    (void)node;
    if (len < 2u || body[0] != MCEP_OPCODE || body[1] != MCEP_SUB_SCREEN || cap < 2u) return 0u;
    g_tcp_screen_calls++;
    out[0] = body[0];
    out[1] = body[1];
    return 2u;
}
u32 app_tcp_companion_peer(void *node, const u8 *body, u32 len, u8 *out, u32 cap) {
    (void)node;
    if (len != 2u || body[0] != MCEP_OPCODE || body[1] != MCEP_SUB_SYNC_PEER_DATA || cap < 2u) return 0u;
    g_tcp_peer_reads++;
    out[0] = body[0];
    out[1] = body[1];
    return 2u;
}
u32 app_tcp_companion(const u8 *frame, u32 len, u8 *out, u32 cap) {
    if (len < 4u || cap < 4u) return 0u;
#if defined(ARCH_XTENSA)
    if (frame[3] == CMD_SEND_CHANNEL_TXT_MSG) {
        ++g_tcp_channel_calls;
        CHECK_EQ(len, sizeof(k_channel_text), "complete channel text frame dispatched");
        CHECK_MEM(frame, k_channel_text, len, "channel command matches app wire format");
        out[0] = COMP_FRAME_OUT; out[1] = 1u; out[2] = 0u; out[3] = RESP_CODE_OK;
        return 4u;
    }
#endif
    if (frame[3] != CMD_APP_START) return 0u;
    g_tcp_app_calls++;
    out[0] = COMP_FRAME_OUT; out[1] = 1u; out[2] = 0u; out[3] = RESP_CODE_SELF_INFO;
    return 4u;
}
extern u32  mc_wifi_rt_timefetch_online(void);
extern u32  mc_wifi_rt_timefetch_start(const u8 *nonce8, const char *server);
extern i32  mc_wifi_rt_timefetch_take(u8 *out_nonce8, u8 *out_tok85);
extern void mc_wifi_rt_set_node(void *node);
extern i32  mc_wifi_rt_mqtt_push(const u8 *raw, u32 raw_len, u32 rx_meta);
extern void mc_wifi_rt_mqtt_request_status(void);
extern void mc_wifi_rt_set_noise_floor(i32 nf);
extern void mc_wifi_rt_get_mqtt_info(u32 out5[5]);
extern u32  mc_wifi_rt_get_mqtt_broker_state(u32 idx);
extern u32  g_wifi_mqtt_pub_cnt;
u32         g_rptr_mqtt_brokers = 0x08u;
static u32  g_test_mqtt_flags = 0x07u;
u32         mc_cli_get_mqtt_flags(void) { return g_test_mqtt_flags; }
extern u32  mc_mqtt_format_topic(const u8 *iata, const u8 *pub32, const u8 *leaf, u8 *out, u32 cap);
extern u32  mc_mqtt_format_packet_json(const u8 *node, const u8 *raw, u32 raw_len, u32 rx_meta, u8 *out, u32 cap);
extern u32  mc_mqtt_format_status_json(const u8 *node, const u8 *model, i32 nf, u32 online, u8 *out, u32 cap);

/* Minimal in-memory 802.11 HAL loop for mc_wifi_rt_poll TimeFetch & TCP OTA loopback */
static u8  g_hal_tx_buf[1600] ALIGN4;
static u32 g_hal_tx_len = 0;
static u8  g_hal_tx_q[4][1600] ALIGN4;
static u32 g_hal_tx_ql[4];
static u32 g_hal_tx_qn = 0;
static u8  g_hal_rx_buf[1600] ALIGN4;
static u32 g_hal_rx_len = 0;
static u32 g_wifi_ota_calls = 0;
#if defined(ARCH_XTENSA)
static u32 g_test_txq_busy, g_test_txq_ticket, g_test_wmac_resets;
u32 g_s3_ble_running, g_s3_coex_phase;
extern u32 mc_wifi_rt_rx_hold(u32 now, u32 phase_age, u32 connected);
extern u32 mc_wifi_rt_idle_for_ble(void);
extern u32 mc_wifi_rt_start_tcp_ota(u32 now_ms);
extern u32 mc_wifi_rt_fwfetch_progress(u32 *done, u32 *total);
static void test_s3_idle_for_ble(void *node);
u32 g_ui_ota_state;
static u32 g_test_fw_pending;
u32 mc_fwstore_take_pending_fetch(FwFetchJob *out) {
    if (!g_test_fw_pending) return 0u;
    g_test_fw_pending = 0u;
    memset(out, 0, sizeof(*out));
    /* A LAN target without an ARP entry holds the fetch before TCP. */
    memcpy(out->server, "192.168.4.99", sizeof("192.168.4.99"));
    return 1u;
}
static u32 g_test_wifi_channel, g_test_init_fail, g_test_init_calls;
static u8 g_test_nonce_seed;
static u32 g_test_noise_before, g_test_revoke_grant;
static u32 g_test_reject_tx, g_test_tx_success_zero;
extern void mc_wifi_rt_companion_push(const u8 *frame, u32 len);
extern void mc_wifi_rt_comp_diag(u32 out[20]);
extern void mc_wifi_rt_rx_diag(u32 out[20]);
extern void mc_wifi_rt_inbox_diag(u32 out[20]);
static u32 g_test_inbox_depth;
u32 app_tcp_inbox_depth(void) { return g_test_inbox_depth; }
static u32 g_test_contact_next;
u32 app_tcp_contacts_next(u8 *out) {
    if (!g_test_contact_next || g_test_contact_next > 3u) return 0u;
    out[0] = COMP_FRAME_OUT;
    wr_le16(out + 1u, 148u);
    out[3] = RESP_CODE_CONTACT;
    memset(out + 4u, (u8)g_test_contact_next++, 147u);
    return 151u;
}
/* Fresh deterministic draws, never used by target builds. */
void hal_rng_fill(u8 *out, u32 len) {
    u8 seed = ++g_test_nonce_seed;
    for (u32 i = 0u; i < len; ++i) out[i] = (u8)(seed + i);
}
u32 hal_s3_wifi_txq_sample(u32 *ticket) {
    *ticket = g_test_txq_ticket;
    return g_test_txq_busy;
}
void hal_s3_wifi_reset_wmac(void) {
    g_test_wmac_resets++;
    g_test_txq_busy = 0u;
}
#endif
u32 mc_ota_dispatch_active(u8 req_type, const u8 *in, u32 in_len, u8 *out, u32 out_cap) {
    (void)in; (void)in_len;
    g_wifi_ota_calls++;
    if (req_type == 0xF5u && out_cap >= 7u) {
        out[0] = 1;
        wr_le32(out + 1, 0x003F0000u);
        out[5] = 'v'; out[6] = '1';
        return 7u;
    }
    return 0u;
}
void hal_wifi_read_mac(u8 *mac6) {
    mac6[0] = 0x02; mac6[1] = 0x50; mac6[2] = 0x4B; mac6[3] = 0x49; mac6[4] = 0x4F; mac6[5] = 0x01;
}
i32  hal_wifi_init(const u8 *mac6) {
    (void)mac6;
#if defined(ARCH_XTENSA)
    g_test_init_calls++;
    if (g_test_init_fail) return -1;
#endif
    return 0;
}
void hal_wifi_set_channel(u32 ch) {
#if defined(ARCH_XTENSA)
    g_test_wifi_channel = ch;
#else
    (void)ch;
#endif
}
void hal_wifi_set_bssid(const u8 *b) { (void)b; }
i32  hal_wifi_tx_raw(const u8 *frame, u32 len) {
#if defined(ARCH_XTENSA)
    if (g_test_reject_tx) {
        --g_test_reject_tx;
        return -1;
    }
#endif
    if (len <= sizeof(g_hal_tx_buf)) {
        memcpy(g_hal_tx_buf, frame, len);
        g_hal_tx_len = len;
        if (g_hal_tx_qn < 4u) {
            memcpy(g_hal_tx_q[g_hal_tx_qn], frame, len);
            g_hal_tx_ql[g_hal_tx_qn] = len;
            g_hal_tx_qn++;
        }
    }
#if defined(ARCH_XTENSA)
    if (g_test_tx_success_zero) return 0; /* S3 HAL returns zero on success */
#endif
    return (i32)len;
}
u32  hal_wifi_poll_rx(u8 *out, u32 cap) {
#if defined(ARCH_XTENSA)
    if (g_test_noise_before && cap >= 40u) {
        memset(out, 0, 40u);
        out[0] = WLAN_SUB_BEACON;
        out[10] = out[16] = 0x42u;
        --g_test_noise_before;
        if (g_test_revoke_grant) g_s3_coex_phase = 1u;
        return 40u;
    }
#endif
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

#if defined(ARCH_XTENSA)
    /* As in a lost over-the-air M4: the original was accepted locally,
     * but the AP receives only the response to a repeated, verified M3. */
    {
        extern void mc_wifi_rt_stop(void);
        static u8 session[WIFI_STATE_SIZE] ALIGN4, saved_m4[180] ALIGN4;
        static u8 peer[WIFI_STATE_SIZE] ALIGN4, rsp[512] ALIGN4;
        u32 n = 0u, rawlen = 0u;
        memcpy(peer, ap, WIFI_STATE_SIZE);
        for (u32 pass = 0u; pass < 2u; ++pass) {
            CHECK_EQ(mc_wifi_rt_start_sta(ssid, 12u, pwd, 14u), 0u, "M4 retry STA startup");
            memcpy(g_wifi_mac, sta, WIFI_STATE_SIZE);
            memcpy(g_hal_rx_buf, frame_a, tx_len);
            g_hal_rx_len = tx_len;
            g_hal_tx_qn = 0u;
            mc_wifi_rt_poll(100u);
            CHECK_EQ(g_hal_tx_qn, 1u, "first M4 delivered to HAL");
            u32 m4len = g_hal_tx_ql[0];
            CHECK(m4len == 131u, "M4 expected wire length");
            memcpy(saved_m4, g_hal_tx_q[0], m4len);
            mc_wifi_rt_poll(150u); /* first DHCP DISCOVER consumes a PN */
            CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_CONNECTED, "M4 pending DHCP");
            CHECK(g_wifi_mac[WIFI_OFF_TX_PN] != 0u, "data PN advanced after first M4");
            g_wifi_mac[WIFI_OFF_RX_PN] = 0x55u;
            memcpy(session, g_wifi_mac, WIFI_STATE_SIZE);
            g_hal_tx_qn = 0u;
            if (pass) {
                g_hal_rx_len = tx_len;
                mc_wifi_rt_poll(5100u);
                CHECK_EQ(g_hal_tx_qn, 0u, "no M4 outside retry window");
                mc_wifi_rt_stop();
                break;
            }
            const u8 offsets[] = {4u, 10u, 16u, 32u+9u, 32u+17u, 32u+81u, 32u+99u};
            for (u32 k=0u; k<sizeof(offsets); ++k) {
                g_hal_rx_buf[offsets[k]] ^= 1u;
                g_hal_rx_len = tx_len;
                mc_wifi_rt_poll(200u + k);
                CHECK_EQ(g_hal_tx_qn, 0u, "no M4 for unauthenticated or mismatched M3");
                g_hal_rx_buf[offsets[k]] ^= 1u;
            }
            g_hal_rx_len = tx_len - 1u;
            mc_wifi_rt_poll(210u);
            CHECK_EQ(g_hal_tx_qn, 0u, "no M4 for truncated M3");
            /* The AP can also send a new, authentic exchange. A byte
             * copy of the old response must not be used for that case. */
            peer[WIFI_OFF_REPLAY_CNT + 7u]++;
            g_hal_rx_len = mc_wifi_build_eapol(peer, 3u, g_hal_rx_buf);
            mc_wifi_rt_poll(211u);
            CHECK_EQ(g_hal_tx_qn, 0u, "new replay counter cannot use old M4");
            peer[WIFI_OFF_REPLAY_CNT + 7u]--;
            peer[WIFI_OFF_GTK] ^= 1u;
            g_hal_rx_len = mc_wifi_build_eapol(peer, 3u, g_hal_rx_buf);
            mc_wifi_rt_poll(212u);
            CHECK_EQ(g_hal_tx_qn, 0u, "new authentic key data cannot use old M4");
            peer[WIFI_OFF_GTK] ^= 1u;
            memcpy(g_hal_rx_buf, frame_a, tx_len);
            g_hal_rx_buf[1] |= 8u; /* retry bit; EAPOL remains identical */
            g_hal_rx_buf[22] += 16u;
            g_s3_ble_running = g_s3_coex_phase = 1u;
            g_hal_rx_len = tx_len;
            mc_wifi_rt_poll(300u);
            CHECK_EQ(g_hal_tx_qn, 0u, "no M4 in BLE grant");
            g_s3_coex_phase = 0u;
            mc_wifi_rt_poll(301u);
            CHECK_EQ(g_hal_tx_qn, 1u, "repeat M3 receives cached M4");
            CHECK_EQ(g_hal_tx_ql[0], m4len, "same length as first M4");
            CHECK(!memcmp(g_hal_tx_q[0], saved_m4, m4len), "byte-identical M4");
            CHECK_EQ((u32)mc_wifi_handle_rx(peer, g_hal_tx_q[0], m4len, rsp, &n,
                                            eth_buf, &rawlen), 3u, "AP accepted retransmitted M4");
            CHECK(peer[WIFI_OFF_FLAGS] & WIFI_FLG_AP_CLI_AUTH, "AP authenticated STA");
            for (u32 i=0u; i<4u; ++i) {
                g_hal_rx_len = tx_len;
                mc_wifi_rt_poll(500u + i*500u);
            }
            CHECK_EQ(g_hal_tx_qn, 3u, "M4 repeat budget bounded");
            CHECK(!memcmp(g_wifi_mac, session, WIFI_OFF_RX_COUNT),
                  "MAC, keys, replay and packet numbers unchanged");
            g_s3_ble_running = 0u;
            mc_wifi_rt_stop();
        }
        t_pass("S3 verified M3 retry: cached M4 only, no session-key or PN reset");
    }
#endif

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

#if defined(ARCH_XTENSA)
static void test_s3_companion_arp(u8 *sta, u8 *frame) {
    extern u32 mc_tcp_companion_probe(void *net, u32 sock_idx, u8 *out);
    const u32 gw = 0x0104A8C0u, phone = 0x0304A8C0u;
    const u8 local[6] = {2, 0, 0, 0, 0, 2}, router[6] = {2, 0, 0, 0, 0, 1};
    const u8 mobile[6] = {2, 0, 0, 0, 0, 3}, moved[6] = {2, 0, 0, 0, 1, 3};
    const u8 neighbor[6] = {2, 0, 0, 0, 0, 4};
    for (u32 order = 0u; order < 3u; ++order) {
        mc_net_init(sta, local, 0u);
        sta[NET_OFF_DHCP_STATE] = DHCP_ST_BOUND;
        wr_le32(sta + NET_OFF_IP, 0x0204A8C0u);
        wr_le32(sta + NET_OFF_MASK, 0x00FFFFFFu);
        wr_le32(sta + NET_OFF_GW, gw);
        CHECK_EQ(mc_tcp_listen(sta, TCP_PORT_COMPANION, TCP_ROLE_COMPANION), 0u, "ARP companion listener");
        u8 *sk = sta + NET_OFF_SOCKS;
        if (order == 0u) {
            mc_net_arp_update(sta, gw, router);
            mc_net_arp_update(sta, 0x0404A8C0u, neighbor);
            mc_net_arp_update(sta, 0x0504A8C0u, neighbor);
        }
        mc_net_arp_update(sta, phone, mobile); /* last slot or not-yet-pinned slot zero */
        sk[TCP_OFF_STATE] = TCP_ST_SYN_RCVD;
        wr_le32(sk + TCP_OFF_RIP, phone);
        wr_le16(sk + TCP_OFF_RPORT, 45000u);
        wr_le16(sk + TCP_OFF_USER_STATE, 4u); /* WIFI_APP_RS_SOCKET */
        if (order == 2u) {
            for (u32 i = 4u; i <= 8u; ++i)
                mc_net_arp_update(sta, (i << 24) | 0x0004A8C0u, neighbor);
        }
        /* When the gateway arrives late, relocate the phone even if full. */
        mc_net_arp_update(sta, gw, router);
        CHECK_EQ(rd_le32(sta + NET_OFF_ARP_TBL + ARP_ENT_IP), gw, "gateway retains slot zero");
        CHECK(mc_net_arp_lookup(sta, phone) != NULL, "gateway ARP preserves pending companion");
        sk[TCP_OFF_STATE] = TCP_ST_ESTABLISHED;
        for (u32 i = 9u; i <= 16u; ++i)
            mc_net_arp_update(sta, (i << 24) | 0x0004A8C0u, neighbor);
        CHECK(mc_net_arp_lookup(sta, 0x1004A8C0u) != NULL, "ARP still learns new neighbors");
        CHECK_EQ(mc_tcp_companion_probe(sta, 0u, frame), 54u, "probe built after ARP churn");
        CHECK_MEM(frame, mobile, 6u, "probe reaches phone MAC after ARP churn");
        mc_net_arp_update(sta, phone, moved);
        mc_net_arp_update(sta, gw, neighbor);
        CHECK_EQ(mc_tcp_companion_probe(sta, 0u, frame), 54u, "probe after MAC update");
        CHECK_MEM(frame, moved, 6u, "same phone IP can learn a different MAC");
        CHECK_MEM(sta + NET_OFF_ARP_TBL + ARP_ENT_MAC, neighbor, 6u, "gateway MAC can change");
        if (order == 0u) {
            sk[TCP_OFF_STATE] = TCP_ST_CLOSED;
            mc_net_arp_update(sta, 0x1104A8C0u, neighbor);
            CHECK(mc_net_arp_lookup(sta, phone) == NULL, "closed socket releases last ARP slot");
            sk[TCP_OFF_STATE] = TCP_ST_ESTABLISHED;
            sta[NET_OFF_IS_AP] = 1u;
            mc_net_arp_update(sta, phone, mobile);
            mc_net_arp_update(sta, 0x1204A8C0u, neighbor);
            CHECK(mc_net_arp_lookup(sta, phone) == NULL, "AP keeps original ARP policy");
        }
    }
    t_pass("S3 active LAN Companion and gateway survive ARP replacement in either order");
}
#endif

static void test_net_ip_tcp(void) {
    static u8 cli[NET_STATE_SIZE] ALIGN4;
    static u8 srv[NET_STATE_SIZE] ALIGN4;
    static u8 eth_a[512] ALIGN4;
    static u8 eth_b[512] ALIGN4;
    static u8 app_buf[256] ALIGN4;

    const u8 cli_mac[6] = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
    const u8 srv_mac[6] = { 0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE };

#if defined(ARCH_XTENSA)
    test_s3_companion_arp(cli, eth_a);
#endif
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

    u8 stale[318];
    memcpy(stale, eth_b, sizeof(stale));
    stale[58] ^= 0x02u; /* different offered address, same transaction */
    stale[305] ^= 0x01u; /* different gateway */
    u32 ignore = 0u;
    mc_net_rx_eth(cli, stale, sizeof(stale), 125u, eth_a, &ignore, app_buf, &app_len, &app_sock);
    CHECK_EQ(cli[NET_OFF_DHCP_STATE], DHCP_ST_REQUEST, "mismatched ACK stays pending");
    CHECK_EQ(rd_le32(cli+NET_OFF_GW), 0x0104A8C0u, "unaccepted ACK cannot change route");
    memcpy(stale, eth_b, sizeof(stale));
    stale[287] ^= 0x40u; /* server identifier */
    mc_net_rx_eth(cli, stale, sizeof(stale), 126u, eth_a, &ignore, app_buf, &app_len, &app_sock);
    CHECK_EQ(cli[NET_OFF_DHCP_STATE], DHCP_ST_REQUEST, "other server cannot complete REQUEST");
    t_pass("DHCP pending offer is isolated from stale or unrelated options");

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

        t_pass("DNS A-record resolver + SNTP Unix clock sync + #22 regressions");
    }

    /* 4. Full TCP 3-Way Handshake + Bidirectional Data + FIN Close! */
    {
        i32 ls = mc_tcp_listen(srv, TCP_PORT_COMPANION, TCP_ROLE_COMPANION);
        CHECK_EQ((u32)ls, 0, "TCP server listen sock 0");

        i32 cs = mc_tcp_connect(cli, 0x0104A8C0u, TCP_PORT_COMPANION, TCP_ROLE_COMPANION, eth_a, &tx_len);
        CHECK_EQ((u32)cs, 0, "TCP client connect sock 0");
        CHECK_EQ(tx_len, 54, "TCP SYN len");
        CHECK_EQ(mc_ip_l4_checksum(0x0204A8C0u, 0x0104A8C0u, IP_PROTO_TCP, eth_a + 34, 20), 0, "TCP SYN csum");

        /* Server RX SYN -> sends SYN|ACK */
        mc_net_rx_eth(srv, eth_a, tx_len, 300, eth_b, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ(tx_len, 54, "TCP SYN|ACK len");
        CHECK_EQ(eth_b[47], (TCP_FLG_SYN | TCP_FLG_ACK), "TCP SYN|ACK flags");

        /* Drop the first reply. A same-connection SYN must resend it, not
         * unblock only when the client happens to pick a different port. */
        u8 first_syn_ack_seq[8];
        memcpy(first_syn_ack_seq, eth_b + 38, sizeof(first_syn_ack_seq));
        mc_net_rx_eth(srv, eth_a, 54u, 305u, eth_b, &tx_len, app_buf, &app_len, &app_sock);
        CHECK_EQ(tx_len, 54u, "TCP retransmitted SYN|ACK len");
        CHECK_EQ(eth_b[47], (TCP_FLG_SYN | TCP_FLG_ACK), "TCP retransmitted SYN|ACK flags");
        CHECK_MEM(eth_b + 38, first_syn_ack_seq, sizeof(first_syn_ack_seq), "TCP SYN|ACK keeps SEQ and ACK");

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
        t_pass("TCP 3-Way Handshake + Bidirectional Data + FIN Close");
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
        t_pass("Wi-Fi OTA HTTP Server (HTML, 3-strike lock, streaming, timeout)");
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
        CHECK_EQ(tx_l, 54u, "Server built SYN|ACK");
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
        g_wifi_ota_calls = 0;
        u32 syn_len = 0;
        i32 cli_sk = mc_tcp_connect(ap_net, 0x0204A8C0u, TCP_PORT_COMPANION, TCP_ROLE_COMPANION, eth_rep, &syn_len);
        CHECK(cli_sk >= 0 && syn_len == 54u, "TCP :5000 client SYN built");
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
        /* Expect 2 TX frames: RESP_DEVICE_INFO (> 52 00 0D ...) + OTA_INFO (> 08 00 F5 01 ...), piggybacking TCP ACK */
        CHECK_EQ(g_hal_tx_qn, 2u, "STA sent piggybacked DEVICE_INFO + OTA_INFO");
        CHECK_EQ(g_wifi_ota_calls, 1u, "TCP :5000 invoked mc_ota_dispatch_active");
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
        CHECK_EQ(app_l, 11u, "TCP OTA_INFO frame len == 11");
        CHECK_EQ(app_in[0], (u32)'>', "TCP OTA_INFO magic");
        CHECK_EQ(app_in[3], 0xF5u, "TCP OTA_INFO cmd echo");
        CHECK_EQ(app_in[4], 1u, "TCP OTA_INFO has_slot");

        /* Standalone screen_grab uses no APP_START. During pairing, neither
         * metadata, pixel reads nor control actions may reach the UI. */
        static u8 test_comp_node[NODE_STRUCT_SIZE] ALIGN4;
        mc_wifi_rt_set_node(test_comp_node);
        for (u32 stage = 0u; stage < 4u; stage++) {
            u8 screen[] = {COMP_FRAME_IN, 9u, 0u, MCEP_OPCODE, MCEP_SUB_SCREEN,
                           1u, 0u, 0u, 64u, 0u, 0u, 32u};
            if (stage == 0u) screen[1] = 2u;  /* metadata */
            if (stage == 2u) { screen[1] = 5u; screen[5] = 3u; }  /* wake */
            g_ui_ble_pin_active = stage != 3u;
            u32 seg = mc_tcp_send(ap_net, (u32)cli_sk, screen, 3u + screen[1], eth_rep);
            g_hal_tx_qn = 0u;
            g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, seg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            mc_wifi_rt_poll(2026u);
            /* A node also runs background services. Count only segments
             * with data from the Companion listener in this poll. */
            u32 replies = 0u;
            app_l = 0u;
            for (u32 j = 0u; j < g_hal_tx_qn; ++j) {
                el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[j], g_hal_tx_ql[j], eth_tmp, sizeof(eth_tmp));
                if (el <= 54 || eth_tmp[23] != IP_PROTO_TCP ||
                    ((u32)eth_tmp[34] << 8 | eth_tmp[35]) != TCP_PORT_COMPANION) continue;
                ++replies;
                mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2026u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
            }
            CHECK_EQ(replies, 1u, "screen request receives a single TCP response");
            CHECK_EQ(app_l, 5u, "screen response framed");
            CHECK_EQ(app_in[3], stage == 3u ? MCEP_OPCODE : RESP_CODE_ERR, "screen blocked during pairing");
            CHECK_EQ(g_tcp_screen_calls, stage == 3u ? 1u : 0u, "UI only called after pairing");
        }
        mc_wifi_rt_set_node(NULL);

        /* The normal app is private by default; grant is from the local CLI,
         * and the same socket actually receives the application response. */
        const u8 start[11] = {COMP_FRAME_IN, 8u, 0u, CMD_APP_START};
        CHECK_EQ(mc_wifi_rt_grant_companion("10.0.0.1"), 0u, "outside subnet denied");
        for (u32 stage = 0u; stage < 6u; stage++) {
            if (stage == 3u) test_set_wifi_app_rs(1u);
            if (stage == 5u) test_set_wifi_app_rs(0u);
            if (stage == 1u)
                CHECK_EQ(mc_wifi_rt_grant_companion("192.168.4.1"), 1u, "local client granted");
            if (stage == 2u)
                CHECK_EQ(mc_wifi_rt_grant_companion("off"), 1u, "grant revoked");
            u32 seg = mc_tcp_send(ap_net, (u32)cli_sk, start, sizeof(start), eth_rep);
            g_hal_tx_qn = 0u;
            g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, seg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            u32 tick = 2027u + stage + (stage > 1u ? 240u : 0u);
            mc_wifi_rt_poll(tick);
            CHECK_EQ(g_hal_tx_qn, 1u, "APP_START response sent over TCP");
            el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
            app_l = 0u;
            mc_net_rx_eth(ap_net, eth_tmp, (u32)el, tick, eth_rep, &tx_l, app_in, &app_l, &app_sk);
            CHECK_EQ(app_in[3], (stage == 1u || stage == 3u || stage == 4u) ? RESP_CODE_SELF_INFO : RESP_CODE_ERR,
                     "APP_START works only under explicitly selected local access");
            if (stage == 1u) {
                u32 calls = g_tcp_app_calls;
                u32 seq = rd_le32(eth_tmp + 38);
                g_hal_tx_qn = 0u;
                mc_wifi_rt_poll(2267u);
                CHECK_EQ(g_hal_tx_qn, 0u, "one-shot no early retries");
                mc_wifi_rt_poll(2268u);
                CHECK_EQ(g_hal_tx_qn, 1u, "one-shot socket retries lost SELF_INFO");
                el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
                CHECK(el > 57 && eth_tmp[57] == RESP_CODE_SELF_INFO, "retried SELF_INFO");
                CHECK_EQ(rd_le32(eth_tmp+38),seq,"one-shot retry uses identical TCP sequence");
                CHECK_EQ(g_tcp_app_calls, calls, "retry does not re-execute APP_START");
                t_pass("USB-granted TCP replays response only, no duplicate command");
            }
        }
        CHECK_EQ(g_tcp_app_calls, 3u, "app never called before authorization or after revoke");

        g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_AUTH;
        CHECK_EQ(mc_wifi_rt_get_ip(), 0u, "stale lease does not look connected");
        g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;

        /* Close TCP connection -> STA must auto-reopen :5000 listener in TCP_ST_LISTEN */
        u32 fseg = mc_tcp_close(ap_net, (u32)cli_sk, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, fseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(2278u);
        u8 lsk = g_wifi_app[WAPP_OFF_COMP_LISTEN_SOCK];
        CHECK(lsk < TCPSOCK_MAX, "TCP :5000 listener socket valid after FIN");
        CHECK_EQ(g_wifi_net[NET_OFF_SOCKS + (u32)lsk * TCPSOCK_SIZE + TCP_OFF_STATE],
                 (u32)TCP_ST_LISTEN, "TCP :5000 auto-reopened in LISTEN");
        /* A fresh TCP connection needs no new local grant in persistent RS mode. */
        test_set_wifi_app_rs(1u);
        cli_sk = mc_tcp_connect(ap_net, 0x0204A8C0u, TCP_PORT_COMPANION, TCP_ROLE_COMPANION, eth_rep, &syn_len);
        CHECK(cli_sk >= 0 && syn_len == 54u, "second client SYN built");
        g_hal_tx_qn = 0u;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, syn_len, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(2280u);
        CHECK_EQ(g_hal_tx_qn, 1u, "listener handles second TCP connection");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2281u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(2282u);
        u32 again = mc_tcp_send(ap_net, (u32)cli_sk, start, sizeof(start), eth_rep);
        g_hal_tx_qn = 0u;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, again, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(2283u);
        CHECK_EQ(g_hal_tx_qn, 1u, "second socket receives APP_START response");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        app_l = 0u;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2284u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK(app_l >= 4u, "second socket response has companion frame");
        CHECK_EQ(app_in[3], RESP_CODE_SELF_INFO, "reconnect succeeds without temporary grant");
        u8 ack_for_second[54];
        CHECK_EQ(tx_l, sizeof(ack_for_second), "client has ACK for second APP_START response");
        memcpy(ack_for_second, eth_rep, sizeof(ack_for_second));
        /* Drop that ACK initially. Byte-identical TCP payload and sequence
         * must be retried without another application-level request. */
        u32 send_calls = g_tcp_app_calls;
        g_hal_tx_qn = 0u;
        mc_wifi_rt_poll(2523u);
        CHECK(g_hal_tx_qn != 0u, "unacknowledged TCP data retransmitted");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        CHECK(el > 57, "retry contains full companion payload");
        CHECK_EQ(eth_tmp[57u], RESP_CODE_SELF_INFO, "retry carries original app reply");
        CHECK_EQ(g_tcp_app_calls, send_calls, "no repeated application operation during TCP retry");
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, ack_for_second, sizeof(ack_for_second), g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(2524u);

        const u8 peer_query[] = {COMP_FRAME_IN, 2u, 0u, MCEP_OPCODE, MCEP_SUB_SYNC_PEER_DATA};
        mc_wifi_rt_set_node(test_comp_node);
        u32 peer_seg = mc_tcp_send(ap_net, (u32)cli_sk, peer_query, sizeof(peer_query), eth_rep);
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, peer_seg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        g_hal_tx_qn = 0u;
        mc_wifi_rt_poll(2530u);
        CHECK_EQ(g_tcp_peer_reads, 1u, "TCP MCEP sync invokes peer inbox");
        el = 0;
        for (u32 j = 0u; j < g_hal_tx_qn; j++) {
            el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[j], g_hal_tx_ql[j], eth_tmp, sizeof(eth_tmp));
            if (el == 59 && eth_tmp[54] == COMP_FRAME_OUT && eth_tmp[57] == MCEP_OPCODE) break;
            el = 0;
        }
        CHECK(el > 0, "TCP MCEP sync responds without timeout");
        app_l = 0u;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2531u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK_EQ(app_l, 5u, "empty TCP MCEP inbox is a complete frame");
        CHECK_EQ(app_in[3], MCEP_OPCODE, "empty TCP MCEP inbox opcode");
        CHECK_EQ(app_in[4], MCEP_SUB_SYNC_PEER_DATA, "empty TCP MCEP inbox subtype");
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(2532u);
        mc_wifi_rt_set_node(NULL);

        u32 last_ack = 2532u;
#if defined(ARCH_XTENSA)
        /* Pushes originate outside the Wi-Fi poll loop. Preserve the frame
         * across a BLE window and one local DMA refusal. */
        mc_wifi_rt_poll(2533u); /* retire the peer reply ACK */
        CHECK_EQ(mc_wifi_rt_rx_hold(2533u, 32u, 1u), 0u, "LE link or GATT boost keeps its grant");
        u32 diag_before[20], diag_after[20];
        mc_wifi_rt_comp_diag(diag_before);
        const u8 push[] = {COMP_FRAME_OUT, 1u, 0u, PUSH_CODE_MSG_WAITING};
        u32 push_seq = rd_be32(eth_rep + 42u); /* next byte expected by the client */
        g_hal_tx_qn = 0u;
        g_s3_ble_running = g_s3_coex_phase = 1u;
        mc_wifi_rt_companion_push(push, sizeof(push));
        CHECK_EQ(g_hal_tx_qn, 0u, "async push honors BLE grant");
        mc_wifi_rt_poll(2534u);
        CHECK_EQ(g_hal_tx_qn, 0u, "push remains queued in BLE window");
        g_s3_coex_phase = 0u;
        g_test_reject_tx = 1u;
        mc_wifi_rt_poll(2535u);
        CHECK_EQ(g_test_reject_tx, 0u, "push submitted at first Wi-Fi grant");
        CHECK_EQ(g_hal_tx_qn, 0u, "refused push does not spin in one poll");
        CHECK_EQ(mc_wifi_rt_rx_hold(2535u, 123u, 0u), 0u, "refused push does not extend RS listening");
        mc_wifi_rt_poll(2536u);
        CHECK_EQ(g_hal_tx_qn, 1u, "refused push retries on next poll");
        CHECK_EQ(mc_wifi_rt_rx_hold(2576u, 132u, 0u), 1u, "allow delayed ACK after successful retry");
        CHECK_EQ(mc_wifi_rt_rx_hold(2576u, 72u, 1u), 0u, "LE connection cancels pending hold");
        CHECK_EQ(mc_wifi_rt_rx_hold(2577u, 133u, 0u), 0u, "old hold does not resume after LE");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        CHECK_EQ(el, 54u + sizeof(push), "exactly one push in TCP segment");
        CHECK_EQ(rd_be32(eth_tmp + 38u), push_seq, "local refusal consumes no TCP sequence space");
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2537u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK_EQ(app_l, sizeof(push), "client receives complete push once");
        CHECK_MEM(app_in, push, sizeof(push), "push unchanged after local refusal");
        CHECK_EQ(tx_l, 54u, "client ACK for push");
        g_hal_tx_qn = 0u;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(2538u);
        mc_wifi_rt_poll(2539u);
        CHECK_EQ(g_hal_tx_qn, 0u, "no duplicate after push ACK");
        CHECK_EQ(g_tcp_app_calls, send_calls, "local retry does not execute APP_START again");
        CHECK_EQ(g_tcp_peer_reads, 1u, "local retry does not pop another inbox item");
        g_s3_ble_running = 0u;
        t_pass("S3 async push respects BLE ownership and recovers from local TX refusal");

        /* Three individually framed contacts share one TCP segment. Lose
         * its ACK, then compare the retry with the full received payload. */
        g_test_contact_next = 1u;
        mc_wifi_rt_poll(2540u);
        CHECK_EQ(g_hal_tx_qn, 1u, "three contacts sent in a single segment");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        CHECK_EQ(el, 54u + 3u * 151u, "contact batch fits in one TCP segment");
        u32 batch_seq = rd_be32(eth_tmp + 38u);
        CHECK_EQ(batch_seq, push_seq + sizeof(push), "contact batch follows push without duplicate");
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 2541u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK_EQ(app_l, 3u * 151u, "client receives all three contacts");
        for (u32 i = 0u; i < 3u; ++i) {
            const u8 *record = app_in + i * 151u;
            CHECK_EQ(record[0], COMP_FRAME_OUT, "contact frame boundary");
            CHECK_EQ(rd_le16(record + 1u), 148u, "contact body length");
            CHECK_EQ(record[3], RESP_CODE_CONTACT, "contact opcode");
            CHECK_EQ(record[4], i + 1u, "contact order");
            CHECK_EQ(record[150], i + 1u, "contact not truncated");
        }
        CHECK_EQ(tx_l, 54u, "client generated one cumulative ACK");
        g_hal_tx_qn = 0u;
        mc_wifi_rt_poll(2779u);
        CHECK_EQ(g_hal_tx_qn, 0u, "no early retry for submitted contact batch");
        mc_wifi_rt_poll(2780u);
        CHECK_EQ(g_hal_tx_qn, 1u, "one retry for withheld contact ACK");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        CHECK_EQ(el, 54u + app_l, "retry contains full contact batch");
        CHECK_EQ(rd_be32(eth_tmp + 38u), batch_seq, "contact batch retry keeps TCP sequence");
        CHECK_MEM(eth_tmp + 54u, app_in, app_l, "byte-identical contact batch retry");
        CHECK_EQ(g_test_contact_next, 4u, "three emitted contacts across retry");
        g_test_contact_next = 0u;
        g_hal_tx_qn = 0u;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        last_ack = 2781u;
        mc_wifi_rt_poll(last_ack);
        mc_wifi_rt_poll(last_ack + 1u);
        mc_wifi_rt_poll(last_ack + 480u);
        CHECK_EQ(g_hal_tx_qn, 0u, "cumulative ACK drains contact batch");
        CHECK_EQ(g_tcp_app_calls, send_calls, "contact retry never replays app command");
        mc_wifi_rt_comp_diag(diag_after);
        CHECK_EQ(diag_after[0], 1u, "USB TCP counters version");
        CHECK_EQ(diag_after[6] - diag_before[6], 3u, "three contacts counted once");
        CHECK_EQ(diag_after[13] - diag_before[13], 1u, "one local refusal");
        CHECK_EQ(diag_after[14] - diag_before[14], 1u, "one local re-submit");
        CHECK_EQ(diag_after[15] - diag_before[15], 2u, "push plus contact batch ACK");
        CHECK_EQ(diag_after[18], 0u, "nothing outstanding");
        t_pass("S3 batched contacts replay exact data until one cumulative TCP ACK");

        /* Idle RS session: let the phone answer one keepalive before it
         * writes command 3. No new APP_START or local grant is needed. */
        mc_wifi_rt_comp_diag(diag_before);
        u32 tick = last_ack + 15000u;
        u32 rx_before[20], rx_after[20];
        mc_wifi_rt_rx_diag(rx_before);
        CHECK_EQ(rx_before[2], 1u, "admitted RS socket");
        CHECK_EQ(mc_wifi_rt_rx_hold(tick, 122u, 0u), 1u, "RS listens between commands");
        CHECK_EQ(mc_wifi_rt_rx_hold(tick, 123u, 0u), 0u, "RS yields for advertising");
        CHECK_EQ(mc_wifi_rt_rx_hold(tick, 32u, 1u), 0u, "active LE overrides RS listening");
        mc_wifi_rt_poll(tick);
        CHECK_EQ(mc_wifi_rt_rx_hold(tick + 1u, 145u, 0u), 1u, "listen for probe ACK");
        CHECK_EQ(g_hal_tx_qn, 1u, "RS sends a probe before the idle client resumes");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        CHECK_EQ(el, 54u, "probe has no application bytes");
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, tick + 1u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK_EQ(tx_l, 54u, "idle phone answers keepalive");
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        g_hal_tx_qn = 0u;
        mc_wifi_rt_poll(tick + 2u);
        CHECK_EQ(g_hal_tx_qn, 0u, "no response loop on keepalive ACK");
        tick += 10u;

        /* Whole frame, separate three-byte prefix, split length and
         * split body. Only a complete command can reach the app mock. */
        const u8 cuts[] = {0u, 3u, 2u, 6u};
        const u8 channel_ok[] = {'>', 1u, 0u, RESP_CODE_OK};
        for (u32 i = 0u; i < sizeof(cuts); ++i) {
            u32 cut = cuts[i];
            if (cut) {
                u32 n = mc_tcp_send(ap_net, (u32)cli_sk, k_channel_text, cut, eth_rep);
                g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, n, g_hal_rx_buf, sizeof(g_hal_rx_buf));
                mc_wifi_rt_poll(tick++);
                CHECK_EQ(g_hal_tx_qn, 1u, "partial command receives a TCP ACK");
                el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
                CHECK_EQ(el, 54u, "no app reply to a partial command");
                mc_net_rx_eth(ap_net, eth_tmp, (u32)el, tick++, eth_rep, &tx_l, app_in, &app_l, &app_sk);
                CHECK_EQ(g_tcp_channel_calls, i, "partial command not executed");
                mc_wifi_rt_comp_diag(diag_after);
                CHECK_EQ(diag_after[10], diag_before[10] + i, "WTCP excludes partial commands");
                mc_wifi_rt_rx_diag(rx_after);
                CHECK_EQ(rx_after[4], cut, "WRXD parser waiting for more bytes");
                CHECK_EQ(rx_after[15] - rx_before[15], i, "partial SEND not counted");
                g_hal_tx_qn = 0u;
            }
            u32 n = mc_tcp_send(ap_net, (u32)cli_sk, k_channel_text + cut, sizeof(k_channel_text) - cut, eth_rep);
            g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, n, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            mc_wifi_rt_poll(tick);
            CHECK_EQ(g_hal_tx_qn, 1u, "one channel response per complete frame");
            el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
            CHECK_EQ(el, 54u + sizeof(channel_ok), "one framed OK on TCP");
            u32 seq = rd_be32(eth_tmp + 38u);
            mc_net_rx_eth(ap_net, eth_tmp, (u32)el, tick + 1u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
            CHECK_EQ(app_l, sizeof(channel_ok), "phone receives complete channel OK");
            CHECK_MEM(app_in, channel_ok, sizeof(channel_ok), "channel response uses OK, not SENT");
            CHECK_EQ(tx_l, 54u, "phone ACK for channel OK");
            CHECK_EQ(g_tcp_channel_calls, i + 1u, "one channel command executed");

            /* Withhold the ACK, not the command. Replay just the response. */
            g_hal_tx_qn = 0u;
            mc_wifi_rt_poll(tick + 240u);
            CHECK_EQ(g_hal_tx_qn, 1u, "one channel response retransmission");
            el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
            CHECK_EQ(el, 54u + sizeof(channel_ok), "complete OK retry");
            CHECK_EQ(rd_be32(eth_tmp + 38u), seq, "channel retry keeps original TCP sequence");
            CHECK_MEM(eth_tmp + 54u, channel_ok, sizeof(channel_ok), "channel OK bytes unchanged");
            CHECK_EQ(g_tcp_channel_calls, i + 1u, "lost ACK does not repeat channel send");
            mc_wifi_rt_comp_diag(diag_after);
            CHECK_EQ(diag_after[10] - diag_before[10], i + 1u, "WTCP channel TX counts commands once");
            CHECK_EQ(diag_after[11] - diag_before[11], i + 1u, "WTCP channel OK counted once");
            CHECK_EQ(diag_after[12], diag_before[12], "WTCP no channel errors");
            CHECK_EQ(diag_after[18], 1u, "one response retained until ACK");
            g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            g_hal_tx_qn = 0u;
            last_ack = tick + 241u;
            mc_wifi_rt_poll(last_ack);
            mc_wifi_rt_poll(last_ack + 1u);
            mc_wifi_rt_comp_diag(diag_after);
            CHECK_EQ(diag_after[15] - diag_before[15], i + 1u, "WTCP one acknowledged reply per send");
            CHECK_EQ(diag_after[18], 0u, "channel ACK empties queue");
            CHECK_EQ(g_hal_tx_qn, 0u, "no duplicate after channel ACK");
            tick = last_ack + 2u;
        }
        CHECK_EQ(diag_after[17], diag_before[17], "resumed RS socket stayed open");
        mc_wifi_rt_rx_diag(rx_after);
        CHECK_EQ(rx_after[4], 0u, "no buffered tail");
        CHECK_EQ(rx_after[6] - rx_before[6], 7u, "four frames across seven segments");
        CHECK_EQ(rx_after[9] - rx_before[9], 7u, "all seven segments in order");
        CHECK_EQ(rx_after[13] - rx_before[13], 4u, "four complete frames");
        CHECK_EQ(rx_after[15] - rx_before[15], 4u, "four SEND frames before dispatch");
        CHECK_EQ(rx_after[16] - rx_before[16], 1u, "one probe submitted");
        CHECK_EQ(rx_after[19], rx_before[19], "no blocked SEND frames");
        CHECK_EQ(g_tcp_app_calls, send_calls, "channel resume needed no new APP_START");
        t_pass("S3 channel text after idle, split TCP frames and lost ACKs");

        /* Six tagged events fill the push budget while BLE owns the radio.
         * Two arrivals in the same inbox need a single deferred wake-up. */
        u32 inbox_before[20], inbox_after[20];
        mc_wifi_rt_inbox_diag(inbox_before);
        mc_wifi_rt_comp_diag(diag_before);
        mc_wifi_rt_rx_diag(rx_before);
        g_s3_ble_running = g_s3_coex_phase = 1u;
        u8 event[11] = {COMP_FRAME_OUT, 8u, 0u, PUSH_CODE_LOGIN_FAIL, 0u};
        for (u32 i = 0u; i < 6u; ++i) {
            event[5] = (u8)(i + 1u);
            mc_wifi_rt_companion_push(event, sizeof(event));
        }
        g_test_inbox_depth = 1u;
        mc_wifi_rt_companion_push(push, sizeof(push));
        g_test_inbox_depth = 2u;
        mc_wifi_rt_companion_push(push, sizeof(push));
        mc_wifi_rt_poll(tick++);
        CHECK_EQ(g_hal_tx_qn, 0u, "push burst respects BLE window");
        mc_wifi_rt_comp_diag(diag_after);
        CHECK_EQ(diag_after[18], 6u, "WTCP reserves two command reply slots");
        mc_wifi_rt_inbox_diag(inbox_after);
        CHECK_EQ(inbox_after[1] - inbox_before[1], 2u, "two message notifications observed");
        CHECK_EQ(inbox_after[2], inbox_before[2], "no room for waiting push yet");
        CHECK_EQ(inbox_after[3] - inbox_before[3], 2u, "both waiting pushes deferred");
        CHECK_EQ(inbox_after[4], inbox_before[4], "no deferred push sent in BLE window");
        CHECK_EQ(inbox_after[5], 1u, "one pending inbox wake-up");

        g_s3_coex_phase = 0u;
        for (u32 i = 0u; i < 7u; ++i) {
            mc_wifi_rt_poll(tick++);
            CHECK_EQ(g_hal_tx_qn, 1u, "one pending push sent per ACK");
            el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
            CHECK_EQ(el, 54u + (i < 6u ? sizeof(event) : sizeof(push)), "complete push segment");
            mc_net_rx_eth(ap_net, eth_tmp, (u32)el, tick++, eth_rep, &tx_l, app_in, &app_l, &app_sk);
            if (i < 6u) {
                event[5] = (u8)(i + 1u);
                CHECK_EQ(app_l, sizeof(event), "ordinary push length");
                CHECK_MEM(app_in, event, sizeof(event), "ordinary pushes retain FIFO order");
            } else {
                CHECK_EQ(app_l, sizeof(push), "deferred waiting push length");
                CHECK_MEM(app_in, push, sizeof(push), "one waiting push follows all six events");
            }
            CHECK_EQ(tx_l, 54u, "phone ACKs each complete push");
            g_hal_tx_qn = 0u;
            g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
            last_ack = tick++;
            mc_wifi_rt_poll(last_ack);
        }
        mc_wifi_rt_poll(last_ack + 1u);
        mc_wifi_rt_poll(last_ack + 241u);
        CHECK_EQ(g_hal_tx_qn, 0u, "no eighth push or duplicate waiting notice");
        mc_wifi_rt_inbox_diag(inbox_after);
        CHECK_EQ(inbox_after[2] - inbox_before[2], 1u, "one waiting notice admitted");
        CHECK_EQ(inbox_after[4] - inbox_before[4], 1u, "one deferred notice sent");
        CHECK_EQ(inbox_after[5], 0u, "deferred flag cleared");
        mc_wifi_rt_comp_diag(diag_after);
        CHECK_EQ(diag_after[15] - diag_before[15], 7u, "WTCP all seven pushes acknowledged");
        CHECK_EQ(diag_after[18], 0u, "WTCP push queue drained");
        mc_wifi_rt_rx_diag(rx_after);
        CHECK_EQ(rx_after[2], 1u, "WRXD RS session remains open");
        CHECK_EQ(rx_after[13], rx_before[13], "WRXD ACKs dispatch no companion commands");
        /* No application read followed the notification. Send one bounded
         * reminder, then remain silent even if the inbox is still nonempty. */
        tick = last_ack + 5000u;
        mc_wifi_rt_poll(tick);
        CHECK_EQ(g_hal_tx_qn, 1u, "one reminder after missed inbox check");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        CHECK_EQ(el, 54u + sizeof(push), "reminder contains no message");
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, tick + 1u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK_MEM(app_in, push, sizeof(push), "remind using standard waiting notification");
        CHECK_EQ(tx_l, 54u, "phone ACKs reminder");
        g_hal_tx_qn = 0u;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        last_ack = tick + 2u;
        mc_wifi_rt_poll(last_ack);
        mc_wifi_rt_poll(last_ack + 5500u);
        CHECK_EQ(g_hal_tx_qn, 0u, "no repeating reminder loop");
        mc_wifi_rt_inbox_diag(inbox_after);
        CHECK_EQ(inbox_after[13] - inbox_before[13], 1u, "one reminder counted");
        CHECK_EQ(inbox_after[14], 2u, "reminder does not retrieve the inbox");
        g_s3_ble_running = g_test_inbox_depth = 0u;
        t_pass("S3 deferred inbox notification coalesces behind six queued pushes");

        /* Lose the first eight probes. The ninth reaches the phone, and
         * its empty ACK is waiting in the ring at the original deadline. */
        for (u32 dt = 10000u; dt <= 55000u; dt += 5000u) {
            g_hal_tx_qn = 0u;
            memset(g_hal_rx_buf, 0, 40);
            g_hal_rx_buf[0] = WLAN_SUB_BEACON;
            g_hal_rx_len = 40u;
            mc_wifi_rt_poll(last_ack + dt);
            CHECK_EQ(g_hal_tx_qn, dt < 15000u ? 0u : 1u, "15 s then bounded 5 s probe spacing");
        }
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        CHECK_EQ(el, 54u, "repeated probe carries no command");
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, last_ack + 55001u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK_EQ(tx_l, 54u, "phone answers late probe");
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        g_hal_tx_qn = 0u;
        last_ack += 60000u;
        mc_wifi_rt_poll(last_ack);
        mc_wifi_rt_rx_diag(rx_after);
        CHECK_EQ(rx_after[2], 1u, "queued ACK at idle deadline saves RS");
        CHECK_EQ(rx_after[3], 0u, "ACK resets idle age without new data");
        CHECK_EQ(g_hal_tx_qn, 0u, "no FIN on fresh ACK");
        mc_wifi_rt_poll(last_ack + 5000u);
        CHECK_EQ(g_hal_tx_qn, 0u, "back to 15 s after fresh ACK");

        extern u32 mc_tcp_companion_probe(void *net, u32 sock_idx, u8 *out);
        CHECK_EQ(mc_tcp_companion_probe(ap_net, (u32)cli_sk, eth_rep), 54u, "phone sends probe");
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, 54u, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        last_ack += 8000u;
        mc_wifi_rt_poll(last_ack);
        mc_wifi_rt_rx_diag(rx_after);
        CHECK_EQ(rx_after[3], 0u, "peer keepalive refreshes RS idle age");
        CHECK_EQ(g_hal_tx_qn, 1u, "only one response to peer keepalive");
        t_pass("S3 RS recovers from missed probes and accepts a queued ACK at expiry");

        /* A missing route must cause an ARP request, not a TCP packet
         * sent to the wrong station. ARP does not acknowledge the probe. */
        g_wifi_net[NET_OFF_ARP_TBL + ARP_ENT_VALID] = 0u;
        g_hal_tx_qn = 0u;
        mc_wifi_rt_poll(last_ack + 15000u);
        CHECK_EQ(g_hal_tx_qn, 1u, "resolve an absent peer before probing");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        CHECK_EQ(el, 42u, "only an ARP request");
        CHECK_EQ(rd_le32(eth_tmp + 38u), 0x0104A8C0u, "ARP target is the peer");
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, last_ack + 15001u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK_EQ(tx_l, 42u, "peer ARP reply");
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        g_hal_tx_qn = 0u;
        mc_wifi_rt_poll(last_ack + 15002u);
        mc_wifi_rt_rx_diag(rx_after);
        CHECK_EQ(rx_after[3], 15002u, "ARP reply is not TCP liveness");
        g_hal_tx_qn = 0u;
        mc_wifi_rt_poll(last_ack + 20000u);
        CHECK_EQ(g_hal_tx_qn, 1u, "probe after resolution");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        CHECK_EQ(el, 54u, "probe after ARP has no payload");
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, last_ack + 20001u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK_EQ(tx_l, 54u, "peer ACKs after ARP");
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        last_ack += 20002u;
        mc_wifi_rt_poll(last_ack);
        mc_wifi_rt_rx_diag(rx_after);
        CHECK_EQ(rx_after[3], 0u, "probe ACK restores liveness");
        t_pass("S3 RS re-resolves missing MAC before probing and waits for TCP ACK");
#endif

        /* No packets arrive from that client again: send a keepalive, then
         * free the single socket instead of wedging the listener. */
        lsk = g_wifi_app[WAPP_OFF_COMP_LISTEN_SOCK];
        g_hal_tx_qn = 0u;
        mc_wifi_rt_poll(last_ack + 15000u);
        CHECK(g_hal_tx_qn != 0u, "RS companion probes an idle client at 15s");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        CHECK_EQ((u32)el, 54u, "keepalive carries no app data");
        CHECK_EQ(eth_tmp[47u], TCP_FLG_ACK, "keepalive is an ACK");
        /* AP is still present although this one TCP client is gone. */
        for (u32 t = last_ack + 22500u; t <= last_ack + 58500u; t += 9000u) {
            memset(g_hal_rx_buf, 0, 40);
            g_hal_rx_buf[0] = WLAN_SUB_BEACON;
            g_hal_rx_len = 40u;
            mc_wifi_rt_poll(t);
        }
        mc_wifi_rt_poll(last_ack + 59999u);
        CHECK_EQ(g_wifi_net[NET_OFF_SOCKS + (u32)lsk * TCPSOCK_SIZE + TCP_OFF_STATE],
                 (u32)TCP_ST_ESTABLISHED, "not closed before the 60s timeout");
        /* The mock has no autonomous AP beacons; retain association to
         * isolate a dead TCP peer from the separate 802.11 recovery. */
        g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
        g_hal_tx_qn = 0u;
        mc_wifi_rt_poll(last_ack + 60000u);
#if defined(ARCH_XTENSA)
        CHECK_EQ(g_hal_tx_qn, 1u, "one FIN before freeing silent peer");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        CHECK_EQ(el, 54u, "no payload on timeout FIN");
        CHECK_EQ(eth_tmp[47u], TCP_FLG_FIN | TCP_FLG_ACK, "wake phone reader via FIN");
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, last_ack + 60001u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        CHECK_EQ(tx_l, 54u, "peer receives FIN and replies");
        CHECK_EQ(mc_wifi_rt_rx_hold(last_ack + 60000u, 32u, 0u), 0u, "idle timeout restores normal BLE schedule");
#endif
        lsk = g_wifi_app[WAPP_OFF_COMP_LISTEN_SOCK];
        CHECK_EQ(g_wifi_net[NET_OFF_SOCKS + (u32)lsk * TCPSOCK_SIZE + TCP_OFF_STATE],
                 (u32)TCP_ST_LISTEN, "unresponsive connection times out and releases listener");
        /* A TCP SYN received while the phone switches network may never
           be followed by the last ACK of the handshake. */
        mc_net_init(ap_net, ap_mac, 1u);
        cli_sk = mc_tcp_connect(ap_net, 0x0204A8C0u, TCP_PORT_COMPANION, TCP_ROLE_COMPANION, eth_rep, &syn_len);
        CHECK(cli_sk >= 0 && syn_len == 54u, "lost ACK SYN built");
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, syn_len, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(last_ack + 60008u);
        mc_wifi_rt_poll(last_ack + 68007u);
        CHECK_EQ(g_wifi_net[NET_OFF_SOCKS + (u32)lsk * TCPSOCK_SIZE + TCP_OFF_STATE],
                 (u32)TCP_ST_SYN_RCVD, "allow SYN retries");
        mc_wifi_rt_poll(last_ack + 68008u);
        lsk = g_wifi_app[WAPP_OFF_COMP_LISTEN_SOCK];
        CHECK_EQ(g_wifi_net[NET_OFF_SOCKS + (u32)lsk * TCPSOCK_SIZE + TCP_OFF_STATE],
                 (u32)TCP_ST_LISTEN, "release half-open socket after eight seconds");
        t_pass("S3 stalled TCP handshake does not block the listener for 60s");
        test_set_wifi_app_rs(0u);
        t_pass("Wi-Fi Runtime TCP :5000 Pipelined DEVICE_INFO + OTA_INFO + RS opt-in and Auto-Relisten");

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
        CHECK_EQ(tx_l, 54u, "Mock broker built SYN|ACK");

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
        CHECK(t_strfind((const char *)mq_rx_app, app_l, "mqtt_ommesh-") >= 0, "CONNECT client_id");
        CHECK(t_strfind((const char *)mq_rx_app, app_l, "v1_") >= 0, "CONNECT v1_ user");

        /* Broker sends CONNACK (0x20 0x02 0x00 0x00) */
        const u8 connack[4] = { 0x20, 0x02, 0x00, 0x00 };
        u32 cseg = mc_tcp_send(ap_net, (u32)brk_sk, connack, 4, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, cseg, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(3030u);

        /* Poll 3: Immediately publishes retained QoS1 status JSON on meshcore/OMS/<KEY>/status */
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(3040u);
        CHECK_EQ(g_hal_tx_qn, 1u, "STA auto-published online status after CONNACK");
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
        /* After backoff (+11s): must dial fresh TCP SYN */
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(14800u);
        CHECK_EQ(g_hal_tx_qn, 1u, "MQTT reconnects with fresh TCP SYN after backoff");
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
        CHECK_EQ(tx_l, 54u, "Dual-MQTT: ommesh SYN|ACK built");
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
        CHECK(app_l > 400u && t_strfind((const char *)mq_rx_app, app_l, "mqtt_ommesh-") >= 0,
              "Dual-MQTT: ommesh sent JWT CONNECT");
        u32 om_ca = mc_tcp_send(ap_net, om_srv_sk, connack, 4, eth_rep);
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, om_ca, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(15130u);
        CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(1u), 3u, "Dual-MQTT: ommesh state == UP (3)");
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
        CHECK_EQ(tx_l, 54u, "Dual-MQTT: meshcoretel SYN|ACK built");
        u32 mct_srv_sk = app_sk;
        CHECK(mct_srv_sk != om_srv_sk, "Dual-MQTT: meshcoretel uses distinct TCP socket from ommesh");

        /* Feed meshcoretel SYN|ACK -> ACK -> plain CONNECT (mqtt_meshcoretel- + meshcore/meshcore) */
        g_hal_tx_qn = 0;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(15180u);
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 15185u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(15190u);
        CHECK_EQ(g_hal_tx_qn, 1u, "Dual-MQTT: meshcoretel sent MQTT CONNECT");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        app_l = 0;
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 15195u, eth_rep, &tx_l, mq_rx_app, &app_l, &app_sk);
        CHECK(app_l > 40u && app_l < 120u && mq_rx_app[0] == 0x10u, "Dual-MQTT: meshcoretel CONNECT is compact plain auth");
        CHECK(t_strfind((const char *)mq_rx_app, app_l, "mqtt_meshcoretel-") >= 0, "Dual-MQTT: meshcoretel client_id");
        CHECK(t_strfind((const char *)mq_rx_app, app_l, "meshcore") >= 0, "Dual-MQTT: meshcoretel user/pass");
        CHECK(t_strfind((const char *)mq_rx_app, app_l, "v1_") < 0, "Dual-MQTT: meshcoretel does NOT use v1_ JWT");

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
            if (app_sk == mct_srv_sk) seen_mct_pkt = 1u;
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
        g_hal_tx_qn = 0; g_hal_rx_len = 0;
        mc_wifi_rt_poll(15400u);
        CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(1u), 0u, "Dual-MQTT: disabling ommesh drops ommesh");
        CHECK_EQ(mc_wifi_rt_get_mqtt_broker_state(0u), 3u, "Dual-MQTT: meshcoretel stays UP independently");
        g_rptr_mqtt_brokers = 0x08u;
        t_pass("Dual-Broker MQTT (meshcoretel.ru DNS + plain auth + dual fan-out + prefs gating)");
#if defined(ARCH_XTENSA)
        /* A station loss invalidates IP and sockets before retrying.
         * Wi-Fi remains powered and BLE is not restarted. */
        g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_AUTH;
        g_hal_rx_len = g_hal_tx_qn = 0u;
        mc_wifi_rt_poll(15900u);
        CHECK_EQ(mc_wifi_rt_get_ip(), 0u, "old IP invalidated across STA loss");
        CHECK_EQ(g_wifi_net[NET_OFF_DHCP_STATE], DHCP_ST_DISCOVER, "fresh DHCP after Wi-Fi loss");
        u8 retry_sock = g_wifi_app[WAPP_OFF_COMP_LISTEN_SOCK];
        CHECK_EQ(g_wifi_net[NET_OFF_SOCKS + (u32)retry_sock * TCPSOCK_SIZE + TCP_OFF_STATE],
                 (u32)TCP_ST_LISTEN, "only new TCP listener retained across STA loss");
        g_test_noise_before = 3u;
        mc_wifi_rt_poll(20899u);
        CHECK_EQ(g_test_noise_before, 0u, "old RX descriptors recycled during STA backoff");
        CHECK_EQ(g_hal_tx_qn, 0u, "no immediate Wi-Fi retry on link loss");
        g_test_noise_before = 2u;
        g_s3_ble_running = g_test_revoke_grant = 1u;
        mc_wifi_rt_poll(20900u);
        CHECK_EQ(g_test_noise_before, 1u, "STA backoff flush returns on grant loss");
        CHECK_EQ(g_hal_tx_qn, 0u, "STA retry does not tune or probe after grant loss");
        g_s3_ble_running = g_test_revoke_grant = g_s3_coex_phase = 0u;
        mc_wifi_rt_poll(20900u);
        CHECK_EQ(g_hal_tx_qn, 1u, "fresh Wi-Fi scan starts after five seconds");
        CHECK_EQ(g_hal_tx_q[0][0], WLAN_SUB_PROBE_REQ, "rejoin starts from scan, not stale AP auth");
        CHECK_EQ(g_test_wifi_channel, 1u, "STA retry retunes to channel one");
        mc_wifi_rt_poll(21149u);
        CHECK_EQ(g_test_wifi_channel, 1u, "STA retry allows full channel-one dwell");
        mc_wifi_rt_poll(21150u);
        CHECK_EQ(g_test_wifi_channel, 2u, "STA scans next channel after full dwell");
        t_pass("RS-style 5s STA recovery with fresh DHCP/TCP state");

        /* Hardware acceptance, missed network responses and BLE grants
         * are independent. Exercise the real DHCP client + server codecs. */
        extern void mc_wifi_rt_link_stats(u32 out[8]);
        u32 prev_link[8], link[8];
        mc_wifi_rt_link_stats(prev_link);
        mc_wifi_rt_set_node(NULL);
        g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
        g_wifi_mac[WIFI_OFF_FLAGS] = 0u;
        memcpy(g_wifi_mac + WIFI_OFF_BSSID, ap_mac, 6u);
        mc_wifi_init(ap_mac_st, ap_mac, WIFI_MODE_AP, (const u8 *)"TEST", 4, (const u8 *)"", 0);
        ap_mac_st[WIFI_OFF_FLAGS] = 0u;
        memcpy(ap_mac_st + WIFI_OFF_PEER_MAC, sta_mac, 6u);
        mc_net_init(ap_net, ap_mac, 1u);
        g_hal_rx_len = g_hal_tx_qn = 0u;
        g_test_reject_tx = 1u;
        u32 xid = rd_le32(g_wifi_net + NET_OFF_DHCP_XID);
        mc_wifi_rt_poll(21200u);
        CHECK_EQ(g_test_reject_tx, 0u, "DMA refused initial DISCOVER");
        CHECK_EQ(mc_wifi_rt_rx_hold(21200u, 32u, 0u), 0u, "no RX extension for refused DISCOVER");
        mc_wifi_rt_poll(21299u);
        CHECK_EQ(g_hal_tx_qn, 0u, "no immediate DISCOVER spin");
        g_s3_ble_running = g_s3_coex_phase = 1u;
        mc_wifi_rt_poll(21300u);
        CHECK_EQ(g_hal_tx_qn, 0u, "defer DISCOVER in BLE window");
        g_s3_coex_phase = 0u;
        mc_wifi_rt_poll(21302u);
        CHECK_EQ(g_hal_tx_qn, 1u, "retry locally refused DISCOVER next Wi-Fi window");
        CHECK_EQ(mc_wifi_rt_rx_hold(21429u, 160u, 0u), 1u, "allow OFFER up to RX deadline");
        CHECK_EQ(mc_wifi_rt_rx_hold(21430u, 161u, 0u), 0u, "release after 128 ms without another TX");
        mc_wifi_rt_poll(21450u);
        CHECK_EQ(g_hal_tx_qn, 1u, "accepted DISCOVER not repeated on short timer");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
        CHECK_EQ((u32)el, 342u, "local retry DISCOVER frame valid");
        CHECK_EQ(rd_le32(eth_tmp + 46u), xid, "local retry keeps DISCOVER XID");
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 21451u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        g_test_reject_tx = 1u;
        mc_wifi_rt_poll(21452u);
        CHECK_EQ(g_wifi_net[NET_OFF_DHCP_STATE], DHCP_ST_REQUEST, "OFFER received");
        CHECK_EQ(g_test_reject_tx, 0u, "DMA refused initial REQUEST");
        CHECK_EQ(mc_wifi_rt_rx_hold(21452u, 32u, 0u), 0u, "no RX extension for refused REQUEST");
        mc_wifi_rt_poll(21551u);
        CHECK_EQ(g_hal_tx_qn, 1u, "no immediate REQUEST spin");
        mc_wifi_rt_poll(21552u);
        CHECK_EQ(g_hal_tx_qn, 2u, "retry locally refused REQUEST");
        CHECK_EQ(mc_wifi_rt_rx_hold(21562u, 179u, 0u), 1u, "allow DHCP ACK late in phase");
        CHECK_EQ(mc_wifi_rt_rx_hold(21563u, 180u, 0u), 0u, "bound phase despite recent successful TX");
        CHECK_EQ(mc_wifi_rt_rx_hold(21642u, 32u, 0u), 0u, "new phase has no stale hold");
        mc_wifi_rt_poll(21752u);
        CHECK_EQ(g_hal_tx_qn, 2u, "accepted REQUEST not repeated on short timer");
        el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[1], g_hal_tx_ql[1], eth_tmp, sizeof(eth_tmp));
        CHECK_EQ((u32)el, 342u, "local retry REQUEST frame valid");
        CHECK_EQ(rd_le32(eth_tmp + 46u), xid, "local retry keeps OFFER XID");
        mc_net_rx_eth(ap_net, eth_tmp, (u32)el, 21753u, eth_rep, &tx_l, app_in, &app_l, &app_sk);
        extern u32 mc_wifi_rt_dhcp_rejected(void);
        u32 rejects = mc_wifi_rt_dhcp_rejected();
        eth_rep[58] ^= 0x02u;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(21754u);
        CHECK_EQ(mc_wifi_rt_dhcp_rejected(), rejects+1u, "count discarded ACK with matching XID");
        CHECK_EQ(mc_wifi_rt_get_ip(), 0u, "discarded ACK does not grant lease");
        eth_rep[58] ^= 0x02u;
        g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
        mc_wifi_rt_poll(21755u);
        CHECK_EQ(mc_wifi_rt_dhcp_rejected(), rejects+1u, "valid ACK not rejected");
        CHECK_EQ(g_wifi_net[NET_OFF_DHCP_STATE], DHCP_ST_BOUND, "DHCP bound after local TX rejection");
        CHECK_EQ(mc_wifi_rt_get_ip(), 0x0204A8C0u, "DHCP assigned expected address");
        mc_wifi_rt_link_stats(link);
        for (u32 k=0u;k<6u;k++) CHECK_EQ(link[k]-prev_link[k],1u,"D/R accepted, refused, OFFER and ACK");
        CHECK_EQ(link[6],prev_link[6],"no DHCP NAKs");
        t_pass("S3 USB diagnostics separate DMA acceptance, OFFER and ACK");
        g_s3_ble_running = 0u;
        /* S3 returns 0 (not a byte count) for accepted frames. Verify
         * the normal timer from the actual submission, not the refusal. */
        CHECK_EQ(mc_wifi_rt_start_sta((const u8 *)"TEST", 4u, (const u8 *)"", 0u),
                 0u, "DMA backoff STA startup");
        g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
        g_hal_tx_qn = 0u;
        g_test_tx_success_zero = g_test_reject_tx = 1u;
        mc_wifi_rt_poll(22000u);
        mc_wifi_rt_poll(22100u);
        CHECK_EQ(g_hal_tx_qn, 1u, "DMA retry accepted on S3");
        mc_wifi_rt_poll(32099u);
        CHECK_EQ(g_hal_tx_qn, 1u, "10 seconds due after actual DISCOVER acceptance");
        g_test_reject_tx = 3u;
        mc_wifi_rt_poll(32100u);
        mc_wifi_rt_poll(32200u);
        mc_wifi_rt_poll(32300u);
        mc_wifi_rt_poll(33000u);
        CHECK_EQ(g_test_reject_tx, 1u, "at most one local retry per submission");
        g_test_tx_success_zero = g_test_reject_tx = 0u;
        t_pass("S3 local DMA refusal distinct from on-air DHCP response timeout");

        /* Keep 802.11 RX alive while the AP ignores DHCP. Only six full
         * OFFER timeouts may trigger a fresh association, not RX silence. */
        {
            const u32 start = 100000u, ip = 0x0204A8C0u;
            g_hal_rx_len = g_hal_tx_qn = 0u;
            CHECK_EQ(mc_wifi_rt_start_sta((const u8 *)"TEST", 4u, (const u8 *)"", 0u),
                     0u, "silent DHCP STA startup");
            mc_wifi_init(ap_mac_st, ap_mac, WIFI_MODE_AP, (const u8 *)"TEST", 4u, (const u8 *)"", 0u);
            ap_mac_st[WIFI_OFF_FLAGS] = 0u;
            memcpy(ap_mac_st + WIFI_OFF_PEER_MAC, sta_mac, 6u);
            mc_net_init(ap_net, ap_mac, 1u);
            g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
            g_wifi_mac[WIFI_OFF_FLAGS] = 0u;
            memcpy(g_wifi_mac + WIFI_OFF_BSSID, ap_mac, 6u);
            g_hal_tx_qn = 0u;
            g_test_tx_success_zero = 1u;
            mc_wifi_rt_link_stats(prev_link);
            for (u32 i = 0u; i < 6u; ++i) {
                u32 now = start + i * 10000u;
                mc_wifi_rt_poll(now);
                CHECK_EQ(g_hal_tx_qn, 1u, "one DISCOVER per interval");
                el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
                CHECK_EQ(el, 342u, "valid DISCOVER on silent AP");
                CHECK_EQ(eth_tmp[284], DHCP_MSG_DISCOVER, "no REQUEST before OFFER");
                CHECK_EQ(rd_le32(eth_tmp + 30u), 0xFFFFFFFFu, "DISCOVER itself remains broadcast");
                CHECK_EQ(rd_le16(eth_tmp + 52u), (i & 1u) ? 0u : 0x80u, "alternate BOOTP reply flag");
                CHECK(!i || rd_le32(eth_tmp + 46u) != xid, "fresh XID after OFFER timeout");
                xid = rd_le32(eth_tmp + 46u);
                g_hal_tx_qn = 0u;
                g_test_noise_before = 1u; /* beacon */
                mc_wifi_rt_poll(now + 9999u);
                CHECK_EQ(g_test_noise_before, 0u, "beacon received during OFFER wait");
                CHECK_EQ(g_hal_tx_qn, 0u, "no early DISCOVER");
                CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_CONNECTED, "allow the entire OFFER interval");
            }
            mc_wifi_rt_poll(start + 60000u);
            CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_SCAN, "six missing OFFERs reset association");
            mc_wifi_rt_poll(start + 64999u);
            CHECK_EQ(g_hal_tx_qn, 0u, "five-second backoff before rejoining");
            mc_wifi_rt_poll(start + 65000u);
            CHECK_EQ(g_hal_tx_qn, 1u, "one fresh scan after DHCP backoff");
            CHECK_EQ(g_hal_tx_q[0][0], WLAN_SUB_PROBE_REQ, "recovery sends probe");
            mc_wifi_rt_link_stats(link);
            CHECK_EQ(link[0] - prev_link[0], 6u, "no seventh DISCOVER on old association");
            CHECK_EQ(link[1], prev_link[1], "all six submissions accepted locally");
            t_pass("S3 alternating DHCP reply flags and bounded silent AP recovery");

            /* Rejoin the same AP. Reject one DISCOVER and REQUEST locally,
             * then complete the exchange with real unicast OFFER and ACK. */
            const u32 joined = start + 65100u;
            g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
            g_wifi_mac[WIFI_OFF_FLAGS] = 0u;
            memcpy(g_wifi_mac + WIFI_OFF_BSSID, ap_mac, 6u);
            g_hal_tx_qn = 0u;
            mc_wifi_rt_link_stats(prev_link);
            mc_wifi_rt_poll(joined);
            CHECK_EQ(g_hal_tx_qn, 1u, "new association starts DHCP immediately");
            el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
            CHECK_EQ(el, 342u, "first new DISCOVER");
            CHECK_EQ(rd_le16(eth_tmp + 52u), 0x80u, "new association starts with broadcast reply");
            xid = rd_le32(eth_tmp + 46u);
            g_hal_tx_qn = 0u;
            g_test_reject_tx = 1u;
            mc_wifi_rt_poll(joined + 10000u);
            CHECK_EQ(g_test_reject_tx, 0u, "second DISCOVER refused locally");
            CHECK(rd_le32(g_wifi_net + NET_OFF_DHCP_XID) != xid, "new XID before local refusal");
            xid = rd_le32(g_wifi_net + NET_OFF_DHCP_XID);
            mc_wifi_rt_poll(joined + 10099u);
            CHECK_EQ(g_hal_tx_qn, 0u, "respect DISCOVER local backoff");
            mc_wifi_rt_poll(joined + 10100u);
            CHECK_EQ(g_hal_tx_qn, 1u, "unicast-reply DISCOVER resubmitted once");

            /* A client remembers this station's previous lease. Replay
             * the same SYN after binding to verify the positive path. */
            u8 old_syn[54] ALIGN4;
            wr_le32(ap_net + NET_OFF_ARP_TBL + ARP_ENT_IP, ip);
            memcpy(ap_net + NET_OFF_ARP_TBL + ARP_ENT_MAC, sta_mac, 6u);
            ap_net[NET_OFF_ARP_TBL + ARP_ENT_VALID] = 1u;
            cli_sk = mc_tcp_connect(ap_net, ip, TCP_PORT_COMPANION, TCP_ROLE_COMPANION, eth_rep, &syn_len);
            CHECK(cli_sk >= 0 && syn_len == sizeof(old_syn), "previous lease SYN built");
            memcpy(old_syn, eth_rep, sizeof(old_syn));
            mc_wifi_rt_comp_diag(diag_before);
            g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, old_syn, sizeof(old_syn), g_hal_rx_buf, sizeof(g_hal_rx_buf));
            mc_wifi_rt_poll(joined + 10101u);
            mc_wifi_rt_comp_diag(diag_after);
            CHECK_EQ(g_hal_rx_len, 0u, "old lease SYN consumed");
            CHECK_EQ(g_hal_tx_qn, 1u, "no SYN-ACK from unbound address");
            CHECK_EQ(diag_after[3], diag_before[3], "WTCP ignores SYN before OFFER");
            lsk = g_wifi_app[WAPP_OFF_COMP_LISTEN_SOCK];
            CHECK_EQ(g_wifi_net[NET_OFF_SOCKS + (u32)lsk * TCPSOCK_SIZE + TCP_OFF_STATE],
                     TCP_ST_LISTEN, "unbound SYN leaves listener free");

            const u32 offer_at = joined + 10102u;
            for (u32 i = 0u; i < 2u; ++i) {
                u32 now = offer_at + i * 101u;
                el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
                CHECK_EQ(el, 342u, "DHCP local retry valid");
                CHECK_EQ(eth_tmp[284], i ? DHCP_MSG_REQUEST : DHCP_MSG_DISCOVER, "DHCP retry type");
                CHECK_EQ(rd_le32(eth_tmp + 46u), xid, "DISCOVER and REQUEST keep XID");
                CHECK_EQ(rd_le16(eth_tmp + 52u), 0u, "local retry preserves unicast reply flag");
                CHECK_EQ(rd_le32(eth_tmp + 30u), 0xFFFFFFFFu, "DHCP client still broadcasts");
                mc_net_rx_eth(ap_net, eth_tmp, (u32)el, now, eth_rep, &tx_l, app_in, &app_l, &app_sk);
                CHECK_EQ(tx_l, 318u, "AP built DHCP reply");
                CHECK_EQ(eth_rep[284], i ? DHCP_MSG_ACK : DHCP_MSG_OFFER, "AP reply type");
                CHECK_MEM(eth_rep, sta_mac, 6u, "DHCP reply addressed to STA MAC");
                CHECK_EQ(rd_le32(eth_rep + 30u), ip, "DHCP reply addressed to offered IP");
                g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, eth_rep, tx_l, g_hal_rx_buf, sizeof(g_hal_rx_buf));
                g_hal_tx_qn = 0u;
                if (!i) g_test_reject_tx = 1u;
                mc_wifi_rt_poll(now);
                if (!i) {
                    CHECK_EQ(g_wifi_net[NET_OFF_DHCP_STATE], DHCP_ST_REQUEST, "unicast OFFER accepted");
                    CHECK_EQ(g_test_reject_tx, 0u, "REQUEST refused locally");
                    mc_wifi_rt_poll(now + 99u);
                    CHECK_EQ(g_hal_tx_qn, 0u, "respect REQUEST local backoff");
                    mc_wifi_rt_poll(now + 100u);
                    CHECK_EQ(g_hal_tx_qn, 1u, "unicast-reply REQUEST resubmitted once");
                }
            }
            const u32 bound = offer_at + 101u;
            CHECK_EQ(g_wifi_net[NET_OFF_DHCP_STATE], DHCP_ST_BOUND, "unicast ACK accepted");
            CHECK_EQ(mc_wifi_rt_get_ip(), ip, "unicast lease installed");
            wr_le32(g_wifi_net + NET_OFF_DNS_RESULT, 0x0104A8C0u);
            for (u32 i = 1u; i <= 7u; ++i) {
                g_test_noise_before = 1u;
                mc_wifi_rt_poll(bound + i * 10000u);
                CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_CONNECTED, "bound STA stays associated");
                CHECK_EQ(mc_wifi_rt_get_ip(), ip, "no recovery while lease is active");
            }
            mc_wifi_rt_link_stats(link);
            CHECK_EQ(link[0] - prev_link[0], 2u, "no new DISCOVER after binding");
            for (u32 i = 1u; i <= 5u; ++i)
                CHECK_EQ(link[i] - prev_link[i], 1u, "one refusal per type, one REQUEST, OFFER and ACK");
            g_hal_tx_qn = 0u;
            g_hal_rx_len = mc_wifi_wrap_data(ap_mac_st, old_syn, sizeof(old_syn), g_hal_rx_buf, sizeof(g_hal_rx_buf));
            mc_wifi_rt_poll(bound + 70001u);
            mc_wifi_rt_comp_diag(diag_after);
            CHECK_EQ(diag_after[3] - diag_before[3], 1u, "WTCP accepts SYN after binding");
            CHECK_EQ(g_hal_tx_qn, 1u, "one reply to SYN after binding");
            el = mc_wifi_unwrap_data(ap_mac_st, g_hal_tx_q[0], g_hal_tx_ql[0], eth_tmp, sizeof(eth_tmp));
            CHECK_EQ(el, 54u, "bound SYN-ACK frame");
            CHECK_EQ(eth_tmp[47], TCP_FLG_SYN | TCP_FLG_ACK, "bound listener answers SYN");
            CHECK_EQ(rd_le32(eth_tmp + 26u), ip, "SYN-ACK sent from leased IP");
            g_test_tx_success_zero = g_test_reject_tx = g_test_noise_before = 0u;
            g_hal_rx_len = g_hal_tx_qn = 0u;
            t_pass("S3 unicast DHCP after DMA retries and TCP only after binding");
        }
        test_s3_idle_for_ble(test_comp_node);
#endif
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
    }
}

#if defined(ARCH_XTENSA)
extern void mc_wifi_rt_stop(void);
extern void mc_wifi_rt_coex_diag(u32 out[16]);
static void test_s3_coex_window(void) {
    u32 diag[16];
    const u8 ssid[] = "TestAP";
    mc_wifi_rt_stop();
    g_s3_ble_running = 1u;
    g_s3_coex_phase = 1u;
    g_test_wifi_channel = 0u;
    g_hal_tx_qn = 0u;
    g_hal_rx_len = 0u;
    CHECK_EQ(mc_wifi_rt_start_sta(ssid, sizeof(ssid)-1u, (const u8 *)"", 0u), 0u,
             "COEX: STA initializes while BLE owns the PHY");
    mc_wifi_rt_poll(1000u);
    mc_wifi_rt_poll(1250u);
    CHECK_EQ(g_hal_tx_qn, 0u, "COEX: no probe in a BLE window");
    mc_wifi_rt_coex_diag(diag);
    CHECK_EQ(diag[0], 1u, "diagnostic ABI version");
    CHECK_EQ(diag[2], WIFI_ST_SCAN, "diagnostic distinguishes association from DHCP");
    CHECK_EQ(diag[10], 1u, "diagnostic detects deferred probe");
    CHECK_EQ(diag[14], 0u, "diagnostic does not report an unbound address");
    CHECK_EQ(g_test_wifi_channel, 0u, "COEX: no tuning in a BLE window");
    g_s3_coex_phase = 0u;
    mc_wifi_rt_poll(1251u);
    CHECK_EQ(g_hal_tx_qn, 1u, "COEX: initial probe sent in Wi-Fi window");
    CHECK_EQ(g_test_wifi_channel, 1u, "COEX: first probe uses channel 1");
    g_s3_coex_phase = 1u;
    mc_wifi_rt_poll(1600u);
    CHECK_EQ(g_hal_tx_qn, 1u, "COEX: expired scan waits for a Wi-Fi window");
    CHECK_EQ(g_test_wifi_channel, 1u, "COEX: scan must not steal BLE's channel");
    g_s3_coex_phase = 0u;
    mc_wifi_rt_poll(1601u);
    CHECK_EQ(g_hal_tx_qn, 2u, "COEX: scanning resumes");
    CHECK_EQ(g_test_wifi_channel, 2u, "COEX: scanning advances exactly once");
    mc_wifi_rt_stop();
    g_s3_ble_running = 0u;
    g_s3_coex_phase = 1u;
    g_hal_tx_qn = 0u;
    CHECK_EQ(mc_wifi_rt_start_sta(ssid, sizeof(ssid)-1u, (const u8 *)"", 0u), 0u,
             "COEX: Wi-Fi-only still starts");
    CHECK_EQ(g_hal_tx_qn, 1u, "COEX: no artificial delay when BLE is off");
    g_s3_coex_phase = 0u;
    mc_wifi_rt_stop();
    t_pass("ESP32-S3 coexistence: deferred first probe & channel scan, Wi-Fi-only unchanged");
}

extern u8 g_rptr_wifi_ssid[], g_rptr_wifi_pwd[];
extern u32 g_rptr_wifi_en;

static void test_s3_idle_for_ble(void *node) {
    const u32 now = 300000u, ip = 0x0204A8C0u, gw = 0x0104A8C0u;
    mc_wifi_rt_stop();
    mc_wifi_rt_set_node(NULL);
    g_hal_rx_len = g_hal_tx_qn = g_s3_coex_phase = 0u;
    g_s3_ble_running = 1u;
    test_set_wifi_app_rs(0u);
    CHECK_EQ(mc_wifi_rt_start_sta(g_rptr_wifi_ssid, 8u, g_rptr_wifi_pwd, 0u), 0u, "idle STA startup");
    CHECK_EQ(mc_wifi_rt_idle_for_ble(), 0u, "scan needs normal window");
    g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
    g_wifi_net[NET_OFF_DHCP_STATE] = DHCP_ST_BOUND;
    wr_le32(g_wifi_net + NET_OFF_IP, ip);
    wr_le32(g_wifi_net + NET_OFF_MASK, 0x00FFFFFFu);
    wr_le32(g_wifi_net + NET_OFF_GW, gw);
    wr_le32(g_wifi_net + NET_OFF_DNS_RESULT, gw);
    CHECK_EQ(mc_wifi_rt_idle_for_ble(), 0u, "gateway ARP outstanding");
    wr_le32(g_wifi_net + NET_OFF_ARP_TBL + ARP_ENT_IP, gw);
    g_wifi_net[NET_OFF_ARP_TBL + ARP_ENT_VALID] = 1u;
    g_test_noise_before = 1u;
    mc_wifi_rt_poll(now);
    CHECK_EQ(g_test_noise_before, 0u, "idle Wi-Fi still processes beacons");
    CHECK_EQ(mc_wifi_rt_idle_for_ble(), 1u, "bound STA with listener can yield to LE");
    g_rptr_wifi_en = 0u;
    CHECK_EQ(mc_wifi_rt_idle_for_ble(), 0u, "disabled Wi-Fi excluded");
    g_rptr_wifi_en = 1u;
    g_wifi_mac[WIFI_OFF_MODE] = WIFI_MODE_AP;
    CHECK_EQ(mc_wifi_rt_idle_for_ble(), 0u, "AP excluded");
    g_wifi_mac[WIFI_OFF_MODE] = WIFI_MODE_STA;
    g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_AUTH;
    CHECK_EQ(mc_wifi_rt_idle_for_ble(), 0u, "reassociation despite old IP");
    g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_CONNECTED;
    g_wifi_net[NET_OFF_DHCP_STATE] = DHCP_ST_REQUEST;
    CHECK_EQ(mc_wifi_rt_idle_for_ble(), 0u, "DHCP awaiting ACK despite old IP");
    g_wifi_net[NET_OFF_DHCP_STATE] = DHCP_ST_BOUND;
    wr_le32(g_wifi_net + NET_OFF_IP, 0u);
    CHECK_EQ(mc_wifi_rt_idle_for_ble(), 0u, "no address");
    wr_le32(g_wifi_net + NET_OFF_IP, ip);
    g_wifi_net[NET_OFF_DNS_STATUS] = 1u;
    CHECK_EQ(mc_wifi_rt_idle_for_ble(), 0u, "outstanding DNS with cached IP");
    g_wifi_net[NET_OFF_DNS_STATUS] = 2u;
    test_set_wifi_app_rs(1u);
    CHECK_EQ(mc_wifi_rt_idle_for_ble(), 0u, "available RS access needs normal Wi-Fi");
    test_set_wifi_app_rs(0u);
    CHECK_EQ(mc_wifi_rt_grant_companion("192.168.4.3"), 1u, "temporary access granted");
    CHECK_EQ(mc_wifi_rt_idle_for_ble(), 0u, "pending temporary access");
    CHECK_EQ(mc_wifi_rt_grant_companion("off"), 1u, "temporary access revoked");
    CHECK_EQ(mc_wifi_rt_idle_for_ble(), 1u, "idle after revocation");
    for (u32 i = 0u; i < TCPSOCK_MAX; ++i) {
        u8 *st = g_wifi_net + NET_OFF_SOCKS + i * TCPSOCK_SIZE + TCP_OFF_STATE;
        u8 old = *st;
        for (u32 s = TCP_ST_SYN_SENT; s <= TCP_ST_CLOSE_WAIT; ++s) {
            *st = (u8)s;
            CHECK_EQ(mc_wifi_rt_idle_for_ble(), 0u, "all live TCP states keep normal Wi-Fi");
        }
        *st = old;
    }
    g_wifi_app[WAPP_OFF_OTA_ACTIVE] = 1u;
    CHECK_EQ(mc_wifi_rt_idle_for_ble(), 0u, "Wi-Fi OTA in progress");
    g_wifi_app[WAPP_OFF_OTA_ACTIVE] = 0u;
    g_ui_ota_state = OTA_UI_RECEIVING;
    CHECK_EQ(mc_wifi_rt_idle_for_ble(), 0u, "OTA session in progress");
    g_ui_ota_state = OTA_UI_IDLE;
    g_test_fw_pending = 1u;
    mc_wifi_rt_poll(now + 1u);
    CHECK_EQ(mc_wifi_rt_fwfetch_progress(NULL, NULL), 1u, "firmware fetch waiting for ARP");
    CHECK_EQ(mc_wifi_rt_idle_for_ble(), 0u, "pending fetch before opening a socket");
    mc_wifi_rt_poll(now + 5001u);
    CHECK_EQ(mc_wifi_rt_idle_for_ble(), 1u, "idle after firmware ARP timeout");
    mc_wifi_rt_set_node(node);
    mc_wifi_rt_poll(now + 5002u);
    CHECK_EQ(mc_wifi_rt_idle_for_ble(), 0u, "initial SNTP reply pending");
    g_s3_coex_phase = 1u;
    mc_wifi_rt_poll(now + 7001u);
    CHECK_EQ(mc_wifi_rt_idle_for_ble(), 0u, "SNTP receives its full retry interval");
    mc_wifi_rt_poll(now + 7002u);
    CHECK_EQ(mc_wifi_rt_idle_for_ble(), 1u, "expired SNTP wait does not pin Wi-Fi");
    g_s3_coex_phase = 0u;
    mc_wifi_rt_set_node(NULL);
    const u8 nonce[8] = {0};
    CHECK_EQ(mc_wifi_rt_timefetch_start(nonce, "nw.ommesh.ru"), 1u, "queue HTTP TimeFetch");
    CHECK_EQ(mc_wifi_rt_idle_for_ble(), 0u, "queued TimeFetch before TCP");
    g_wifi_app[WAPP_OFF_TF_STATE] = 0u;
    CHECK_EQ(mc_wifi_rt_idle_for_ble(), 1u, "idle again after TimeFetch cancellation");
    CHECK_EQ(mc_wifi_rt_start_tcp_ota(now + 7002u), ip, "open TCP OTA window");
    CHECK_EQ(mc_wifi_rt_idle_for_ble(), 0u, "TCP OTA waiting for client");
    mc_wifi_rt_stop();
    CHECK_EQ(mc_wifi_rt_idle_for_ble(), 0u, "stopped Wi-Fi excluded");
    g_hal_rx_len = g_hal_tx_qn = g_s3_ble_running = 0u;
    t_pass("S3 short Wi-Fi window only for an idle bound Companion STA");
}
extern u32 mc_wifi_rt_is_active(void);

static void test_s3_pmk_restart(void) {
    const u8 ssid[] = "test-sta", pwd[] = "testpass";
    const u8 alt_ssid[] = "new-name", alt_pwd[] = "new-pass";
    u8 zero[48] = {0}, nonce[32], pmk[32];
    CHECK_EQ(mc_wifi_rt_start_sta(ssid, 8u, pwd, 8u), 0u, "COEX: WPA2 cold start");
    /* A synthetic sentinel distinguishes cache reuse from an expensive
     * re-derivation that would otherwise return identical bytes. */
    memset(g_wifi_mac + WIFI_OFF_PMK, 0x5C, 32u);
    memcpy(pmk, g_wifi_mac + WIFI_OFF_PMK, sizeof(pmk));
    memcpy(nonce, g_wifi_mac + WIFI_OFF_SNONCE, sizeof(nonce));
    memset(g_wifi_mac + WIFI_OFF_PTK, 0x77, 48u);
    memset(g_wifi_mac + WIFI_OFF_TX_PN, 0x66, 24u);
    g_wifi_mac[WIFI_OFF_FLAGS] |= WIFI_FLG_PTK_VALID | WIFI_FLG_GTK_VALID;
    g_wifi_mac[WIFI_OFF_STATE] = WIFI_ST_AUTH;
    g_hal_rx_len = 0u;
    mc_wifi_rt_poll(80000u);
    mc_wifi_rt_poll(85000u);
    CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_SCAN, "COEX: handshake timeout returns to scan");
    CHECK(memcmp(pmk, g_wifi_mac + WIFI_OFF_PMK, 32u) == 0, "COEX: STA retry retains matching PMK");
    CHECK(memcmp(nonce, g_wifi_mac + WIFI_OFF_SNONCE, 32u) != 0, "COEX: STA retry refreshes SNonce");
    CHECK_EQ(g_wifi_mac[WIFI_OFF_FLAGS], WIFI_FLG_WPA2, "COEX: session keys invalidated");
    CHECK(memcmp(zero, g_wifi_mac + WIFI_OFF_PTK, 48u) == 0, "COEX: PTK cleared");
    CHECK(memcmp(zero, g_wifi_mac + WIFI_OFF_TX_PN, 24u) == 0, "COEX: PN and replay counters reset");
    memcpy(nonce, g_wifi_mac + WIFI_OFF_SNONCE, sizeof(nonce));
    g_test_txq_busy = 1u;
    ++g_test_txq_ticket;
    u32 resets_before = g_test_wmac_resets;
    mc_wifi_rt_poll(100000u);
    mc_wifi_rt_poll(100750u);
    CHECK_EQ(g_test_wmac_resets, resets_before + 1u, "COEX: successful WMAC restart exercised");
    CHECK(memcmp(pmk, g_wifi_mac + WIFI_OFF_PMK, 32u) == 0, "COEX: WMAC retry retains matching PMK");
    CHECK(memcmp(nonce, g_wifi_mac + WIFI_OFF_SNONCE, 32u) != 0, "COEX: WMAC retry refreshes SNonce");
    CHECK_EQ(mc_wifi_rt_start_sta(alt_ssid, 8u, pwd, 8u), 0u, "COEX: SSID change");
    CHECK(memcmp(pmk, g_wifi_mac + WIFI_OFF_PMK, 32u) != 0, "COEX: different SSID invalidates PMK");
    memcpy(pmk, g_wifi_mac + WIFI_OFF_PMK, sizeof(pmk));
    CHECK_EQ(mc_wifi_rt_start_sta(alt_ssid, 8u, alt_pwd, 8u), 0u, "COEX: password change");
    CHECK(memcmp(pmk, g_wifi_mac + WIFI_OFF_PMK, 32u) != 0, "COEX: different password invalidates PMK");
    CHECK_EQ(mc_wifi_rt_start_sta(alt_ssid, 8u, alt_pwd, 0u), 0u, "COEX: open network");
    CHECK(memcmp(zero, g_wifi_mac + WIFI_OFF_PMK, 32u) == 0, "COEX: open network clears PMK");
    mc_wifi_rt_stop();
    t_pass("S3 WPA2 PMK reuse limited to matching STA credentials and fresh sessions");
}

static void test_s3_rx_drain(void) {
    const u8 ssid[] = "test-sta";
    g_s3_ble_running = 1u;
    g_s3_coex_phase = 0u;
    g_hal_rx_len = 0u;
    CHECK_EQ(mc_wifi_rt_start_sta(ssid, 8u, (const u8 *)"", 0u), 0u, "COEX: scan with noisy neighbors");
    mc_wifi_rt_poll(110000u);
    g_hal_tx_qn = 0u;
    memset(g_hal_rx_buf, 0, 46u);
    g_hal_rx_buf[0] = WLAN_SUB_BEACON;
    g_hal_rx_buf[10] = g_hal_rx_buf[16] = 0x22u;
    g_hal_rx_buf[37] = 8u;
    memcpy(g_hal_rx_buf + 38u, ssid, 8u);
    g_hal_rx_len = 46u;
    /* Model a ring refilled by adjacent networks during the same poll. */
    g_test_noise_before = 13u;
    g_s3_coex_phase = 1u;
    mc_wifi_rt_poll(110010u);
    CHECK_EQ(g_test_noise_before, 13u, "COEX: BLE window leaves RX untouched");
    g_s3_coex_phase = 0u;
    mc_wifi_rt_poll(110011u);
    CHECK_EQ(g_test_noise_before, 5u, "COEX: one ring of ignored beacons per poll");
    CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_SCAN, "COEX: no false AP match");
    CHECK_EQ(g_hal_tx_qn, 0u, "COEX: no authentication on foreign AP");
    g_test_revoke_grant = 1u;
    mc_wifi_rt_poll(110012u);
    CHECK_EQ(g_test_noise_before, 4u, "COEX: return promptly on loss of Wi-Fi grant");
    g_s3_coex_phase = g_test_revoke_grant = 0u;
    mc_wifi_rt_poll(110013u);
    CHECK_EQ(g_test_noise_before, 0u, "COEX: next grant drains through target beacon");
    CHECK_EQ(g_wifi_mac[WIFI_OFF_STATE], WIFI_ST_AUTH, "COEX: target beacon consumed");
    CHECK_EQ(g_hal_tx_qn, 1u, "COEX: only one response after RX burst");
    CHECK_EQ(g_hal_tx_q[0][0], WLAN_SUB_AUTH, "COEX: authenticate to matching AP");
    mc_wifi_rt_stop();
    g_s3_ble_running = 0u;
    t_pass("S3 bounded neighbor beacon drain, scan and BLE grants");
}

static void test_s3_pending_restart(void) {
    g_s3_ble_running = 1u;
    g_s3_coex_phase = 0u;
    g_rptr_wifi_en = 1u;
    CHECK_EQ(mc_wifi_rt_start_sta(g_rptr_wifi_ssid, 8u, g_rptr_wifi_pwd, 0u), 0u,
             "COEX: before lost WMAC");
    ++g_test_txq_ticket;
    g_test_txq_busy = 1u;
    mc_wifi_rt_poll(70000u);
    g_test_init_fail = 1u;
    mc_wifi_rt_poll(70750u);
    CHECK_EQ(mc_wifi_rt_is_active(), 0u, "COEX: WMAC restart failure");
    /* Real scheduler holds BLE-only while g_s3_wifi_up is zero. */
    g_s3_coex_phase = 1u;
    g_test_init_fail = 0u;
    u32 calls = g_test_init_calls;
    g_hal_tx_qn = 0u;
    g_test_wifi_channel = 0u;
    mc_wifi_rt_poll(75749u);
    CHECK_EQ(g_test_init_calls, calls, "COEX: five second retry deadline");
    mc_wifi_rt_poll(75750u);
    CHECK_EQ(g_test_init_calls, calls + 1u, "COEX: restart before BLE-only gate");
    CHECK_EQ(mc_wifi_rt_is_active(), 1u, "COEX: restored WMAC can request Wi-Fi");
    CHECK_EQ(g_hal_tx_qn, 0u, "COEX: no probe until Wi-Fi grant");
    CHECK_EQ(g_test_wifi_channel, 0u, "COEX: no retune until Wi-Fi grant");
    g_s3_coex_phase = 0u;
    mc_wifi_rt_poll(75760u);
    CHECK_EQ(g_hal_tx_qn, 1u, "COEX: first probe on grant");
    CHECK_EQ(g_test_wifi_channel, 1u, "COEX: first probe on channel 1");
    mc_wifi_rt_stop();
    g_s3_ble_running = 0u;
    t_pass("S3 WMAC retry when no Wi-Fi grant is possible");
}

static void test_txq_recovery(void) {
    const u8 ssid[] = "TestAP";
    CHECK_EQ(mc_wifi_rt_start_sta(ssid, sizeof(ssid)-1u, (const u8 *)"", 0u), 0u, "TXQ: start STA");
    g_test_txq_busy = 1u;
    g_test_txq_ticket = 5u;
    mc_wifi_rt_poll(10000u);
    mc_wifi_rt_poll(10749u);
    CHECK_EQ(g_test_wmac_resets, 0u, "TXQ: before deadline no reset");
    g_test_txq_ticket++;
    mc_wifi_rt_poll(10750u);
    mc_wifi_rt_poll(11499u);
    CHECK_EQ(g_test_wmac_resets, 0u, "TXQ: progress restarts stall timer");
    mc_wifi_rt_poll(11500u);
    CHECK_EQ(g_test_wmac_resets, 1u, "TXQ: reset precisely on persistent same-frame stall");
    CHECK_EQ(mc_wifi_rt_get_ip(), 0u, "TXQ: fresh IP required after recovery");
    g_test_txq_busy = 1u;
    mc_wifi_rt_poll(12260u);
    mc_wifi_rt_poll(13010u);
    CHECK_EQ(g_test_wmac_resets, 1u, "TXQ: recovery cooldown");
    g_test_txq_busy = 0u;
    mc_wifi_rt_poll(28000u);
    CHECK_EQ(g_test_wmac_resets, 1u, "TXQ: cleared queue is not reset");
    g_test_txq_busy = 1u;
    mc_wifi_rt_poll(28100u);
    mc_wifi_rt_poll(28850u);
    CHECK_EQ(g_test_wmac_resets, 2u, "TXQ: can recover after cooldown");
    t_pass("ESP32-S3 TXQ: no reset on progress, bounded recovery and cooldown");
}
#endif

int test_main(void) {
    t_puts("=== MeshCore Pure-ASM Lightweight Wi-Fi Stack Tests ===\n");
    test_wpa2_crypto();
    test_wifi_mac();
    test_net_ip_tcp();
    test_wifi_apps();
#if defined(ARCH_XTENSA)
    test_s3_coex_window();
    test_txq_recovery();
    test_s3_pending_restart();
    test_s3_pmk_restart();
    test_s3_rx_drain();
#endif
    t_puts("=== ALL WI-FI TESTS COMPLETE ===\n");
    return 0;
}
