/* ============================================================================
 * MeshCore Shared Freestanding C — Wi-Fi / WPA2 / IPv4 / TCP / Apps ABI
 * 100% unified struct layouts across ARM Thumb-2, RISC-V RV32IMAC & Xtensa LX7.
 * ============================================================================ */
#ifndef MC_NET_H
#define MC_NET_H

#include "mc_types.h"
#include "mc_consts.h"

/* External ASM AES-128 primitives (arch/<isa>/crypto/aes128.S) */
extern void mc_aes128_expand_key(const u8 *key16, u8 *rk176);
extern void mc_aes128_encrypt_block(const u8 *rk176, u8 *block16);
extern void mc_aes128_decrypt_block(const u8 *rk176, u8 *block16);

/* --- WifiMacState (384 bytes) --- */
typedef struct {
    u8  mode;           /* +0 */
    u8  state;          /* +1 */
    u8  channel;        /* +2 */
    u8  flags;          /* +3 */
    u16 seq;            /* +4 */
    u16 aid;            /* +6 */
    u8  mac[6];         /* +8 */
    u8  bssid[6];       /* +14 */
    u8  peer_mac[6];    /* +20 */
    u8  ssid_len;       /* +26 */
    u8  pwd_len;        /* +27 */
    u8  ssid[32];       /* +28 */
    u8  pwd[64];        /* +60 */
    u8  pmk[32];        /* +124 */
    u8  anonce[32];     /* +156 */
    u8  snonce[32];     /* +188 */
    u8  ptk[48];        /* +220: KCK[16] || KEK[16] || TK[16] */
    u8  gtk[16];        /* +268 */
    u8  gtk_idx;        /* +284 */
    u8  scan_ch;        /* +285 */
    u8  retry;          /* +286 */
    u8  _pad287;        /* +287 */
    u8  tx_pn[8];       /* +288 (6B LE PN in bytes 0..5) */
    u8  rx_pn[8];       /* +296 */
    u8  replay_cnt[8];  /* +304 */
    u32 state_ms;       /* +312 */
    u32 beacon_ms;      /* +316 */
    u32 rx_count;       /* +320 */
    u32 tx_count;       /* +324 */
    i32 rssi;           /* +328 */
    u8  _pad[52];       /* +332 -> 384 */
} WifiMacState;

_Static_assert(sizeof(WifiMacState) == WIFI_STATE_SIZE, "WIFI_STATE_SIZE");
_Static_assert(offsetof(WifiMacState, pmk)        == WIFI_OFF_PMK,        "WIFI_OFF_PMK");
_Static_assert(offsetof(WifiMacState, ptk)        == WIFI_OFF_PTK,        "WIFI_OFF_PTK");
_Static_assert(offsetof(WifiMacState, gtk)        == WIFI_OFF_GTK,        "WIFI_OFF_GTK");
_Static_assert(offsetof(WifiMacState, tx_pn)      == WIFI_OFF_TX_PN,      "WIFI_OFF_TX_PN");
_Static_assert(offsetof(WifiMacState, replay_cnt) == WIFI_OFF_REPLAY_CNT, "WIFI_OFF_REPLAY_CNT");
_Static_assert(offsetof(WifiMacState, rx_count)   == WIFI_OFF_RX_COUNT,   "WIFI_OFF_RX_COUNT");

/* --- ArpEntry (12 bytes) --- */
typedef struct {
    u32 ip;             /* +0 */
    u8  mac[6];         /* +4 */
    u8  valid;          /* +10 */
    u8  _pad;           /* +11 */
} ArpEntry;

_Static_assert(sizeof(ArpEntry) == ARP_ENT_SIZE, "ARP_ENT_SIZE");

/* --- TcpSock (64 bytes) --- */
typedef struct {
    u8    state;        /* +0 */
    u8    role;         /* +1 */
    u16   lport;        /* +2 */
    u16   rport;        /* +4 */
    u8    retries;      /* +6 */
    u8    flags;        /* +7 */
    u32   rip;          /* +8 */
    u32   snd_nxt;      /* +12 */
    u32   snd_una;      /* +16 */
    u32   rcv_nxt;      /* +20 */
    u32   timer_ms;     /* +24 */
    u16   last_tx_len;  /* +28 */
    u16   user_state;   /* +30 */
    void *rx_cb;        /* +32 */
    void *ctx;          /* +36 */
    u32   app_last_rx_ms; /* +40 */
    u32   app_probe_ms;   /* +44 */
    u8    _pad[16];      /* +48 -> 64 */
} TcpSock;

_Static_assert(sizeof(TcpSock) == TCPSOCK_SIZE, "TCPSOCK_SIZE");

enum { WIFI_APP_TEMP = 1u, WIFI_APP_RS = 2u, WIFI_APP_RS_SOCKET = 4u, WIFI_APP_BITS = 7u };


/* --- NetState (448 bytes) --- */
typedef struct {
    u8       mac[6];              /* +0 */
    u8       is_ap;               /* +6 */
    u8       dhcp_state;          /* +7 */
    u32      ip;                  /* +8 */
    u32      mask;                /* +12 */
    u32      gw;                  /* +16 */
    u32      dns;                 /* +20 */
    u32      dhcp_srv;            /* +24 */
    u32      dhcp_offer;          /* +28 */
    u32      dhcp_xid;            /* +32 */
    u32      dhcp_ms;             /* +36 */
    u16      dns_xid;             /* +40 */
    u8       dns_status;          /* +42 */
    u8       sntp_status;         /* +43 */
    u32      dns_result;          /* +44 */
    u32      sntp_epoch;          /* +48 */
    u16      ip_id;               /* +52 */
    u8       ap_next_host;        /* +54 */
    u8       sock_count;          /* +55 */
    ArpEntry arp[ARP_TBL_MAX];    /* +56 (48B) */
    TcpSock  socks[TCPSOCK_MAX];  /* +104 (256B) */
    u32      dhcp_ack_rejected;   /* +360, matching XID but wrong address/server */
    u8       dhcp_unicast_reply;  /* +364, allow server to reply to chaddr */
    u8       _pad[83];            /* +365 -> 448 */
} NetState;

_Static_assert(sizeof(NetState) == NET_STATE_SIZE, "NET_STATE_SIZE");
_Static_assert(offsetof(NetState, arp)   == NET_OFF_ARP_TBL, "NET_OFF_ARP_TBL");
_Static_assert(offsetof(NetState, socks) == NET_OFF_SOCKS,   "NET_OFF_SOCKS");

/* --- WPA2 Crypto (src/net/wpa2_crypto.c) --- */
void mc_sha1(const u8 *data, u32 len, u8 *out20);
void mc_hmac_sha1(const u8 *key, u32 key_len, const u8 *msg, u32 msg_len, u8 *out20);
void mc_pbkdf2_sha1(const u8 *pass, u32 pass_len, const u8 *salt, u32 salt_len,
                    u32 iter, u8 *out32);
void mc_wpa2_prf512(const u8 *pmk32, const u8 *data, u32 data_len, u8 *out, u32 out_len);
u32  mc_aes_key_wrap(const u8 *kek16, const u8 *plain, u32 n_blocks, u8 *out);
u32  mc_aes_key_unwrap(const u8 *kek16, const u8 *cipher, u32 n_blocks, u8 *out);
u32  mc_ccmp_encrypt(const u8 *tk16, const u8 *hdr24, const u8 *pn6,
                     const u8 *pt, u32 pt_len, u8 *out);
i32  mc_ccmp_decrypt(const u8 *tk16, const u8 *hdr24, const u8 *in, u32 in_len, u8 *out_pt);

/* --- 802.11 MAC + WPA2-PSK + ESP-NOW (src/net/wifi_mac.c) --- */
void mc_wifi_init(WifiMacState *st, const u8 *mac6, u32 mode,
                  const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len);
#if defined(ARCH_XTENSA)
void mc_wifi_rejoin_sta(WifiMacState *st);
#endif
void mc_wifi_derive_ptk(WifiMacState *st);
u32  mc_wifi_wrap_espnow(const u8 *dst6, const u8 *src6, const u8 *payload, u32 len, u8 *out80211);
i32  mc_wifi_unwrap_espnow(const u8 *frame80211, u32 len, u8 *out_src6, u8 *out_pay, u32 cap);
u32  mc_wifi_wrap_data(WifiMacState *st, const u8 *eth, u32 eth_len, u8 *out80211, u32 cap);
i32  mc_wifi_unwrap_data(WifiMacState *st, const u8 *frame80211, u32 len, u8 *out_eth, u32 cap);
u32  mc_wifi_build_mgmt(WifiMacState *st, u32 subtype, u8 *out80211);
u32  mc_wifi_build_eapol(WifiMacState *st, u32 msg_num, u8 *out80211);
i32  mc_wifi_handle_rx(WifiMacState *st, const u8 *frame, u32 len,
                       u8 *tx_out, u32 *tx_len_out, u8 *eth_out, u32 *eth_len_out);

/* --- IPv4 / ARP / ICMP / UDP / DHCP / DNS / SNTP (src/net/net_ip.c) --- */
u32       mc_ip_checksum(const u8 *buf, u32 len);
u32       mc_ip_l4_checksum(u32 src_ip_nbo, u32 dst_ip_nbo, u32 proto, const u8 *seg, u32 seg_len);
void      mc_net_init(NetState *net, const u8 *mac6, u32 is_ap);
void      mc_net_restart_dhcp(NetState *net, u32 entropy);
void      mc_net_arp_update(NetState *net, u32 ip_nbo, const u8 *mac6);
const u8 *mc_net_arp_lookup(NetState *net, u32 ip_nbo);
u32       mc_net_build_arp_req(NetState *net, u32 target_ip_nbo, u8 *eth_out);
void      _nip_fill_eth_ip(NetState *net, const u8 *dst_mac, u32 dst_ip, u32 proto, u32 l4_len, u8 *eth_out);
u32       mc_net_build_udp(NetState *net, const u8 *dst_mac, u32 dst_ip,
                           u32 sport, u32 dport, const u8 *pay, u32 plen, u8 *eth_out);
u32       mc_net_build_dhcp(NetState *net, u32 msg_type, u8 *eth_out);
u32       mc_net_build_dns(NetState *net, const u8 *host, u32 host_len, u8 *eth_out);
u32       mc_net_build_dns_to(NetState *net, u32 dns_ip_nbo, const u8 *host, u32 host_len, u8 *eth_out);
u32       mc_net_build_sntp(NetState *net, u32 server_ip_nbo, u8 *eth_out);
i32       mc_net_rx_eth(NetState *net, const u8 *eth, u32 len, u32 now_ms,
                        u8 *tx_out, u32 *tx_len_out, u8 *app_out, u32 *app_len_out, u32 *app_sock_out);

/* --- WifiBroker (32 bytes) --- */
typedef struct {
    u8  state;          /* +0 */
    u8  fails;          /* +1 */
    u8  sock;           /* +2 */
    u8  enabled;        /* +3 */
    u32 ip;             /* +4 */
    u32 port;           /* +8 */
    u32 timer_ms;       /* +12 */
    u32 ping_ms;        /* +16 */
    u32 tx_count;       /* +20 */
    u8  _pad[8];        /* +24 -> 32 */
} WifiBroker;

_Static_assert(sizeof(WifiBroker) == WAPP_BROKER_SIZE, "WAPP_BROKER_SIZE");

/* --- WifiAppState (512 bytes) --- */
typedef struct {
    u32        ota_code;          /* +0 */
    u8         ota_bad;           /* +4 */
    u8         ota_active;        /* +5 */
    u8         ota_phase;         /* +6 */
    u8         ota_sock;          /* +7 */
    u32        ota_start_ms;      /* +8 */
    u32        ota_content_len;   /* +12 */
    u32        ota_rx_bytes;      /* +16 */
    u32        ota_done_ok;       /* +20 */
    WifiBroker broker0;           /* +24 (32B) */
    WifiBroker broker1;           /* +56 (32B) */
    u8         tf_state;          /* +88 */
    u8         tf_sock;           /* +89 */
    u16        tf_rx_len;         /* +90 */
    u32        tf_ip;             /* +92 */
    u32        tf_port;           /* +96 */
    u32        tf_start_ms;       /* +100 */
    u8         tf_nonce[8];       /* +104 */
    u8         tf_token[85];      /* +112 */
    u8         _pad197[3];        /* +197 -> 200 */
    u8         fs_state;          /* +200 */
    u8         fs_sock;           /* +201 */
    u8         fs_hdr_done;       /* +202 */
    u8         _pad203;           /* +203 */
    u32        fs_ip;             /* +204 */
    u32        fs_port;           /* +208 */
    u32        fs_rx_bytes;       /* +212 */
    u32        fs_content_len;    /* +216 */
    u32        fs_start_ms;       /* +220 */
    u8         _pad224[8];        /* +224 -> 232 */
    u8         comp_listen_sock;  /* +232 */
    u8         comp_cli_sock;     /* +233 */
    u16        comp_rx_need;      /* +234 */
    u32        comp_rx_got;       /* +236 */
    u32        comp_rx_frames;    /* +240 */
    u32        comp_tx_frames;    /* +244 */
    u8         _pad248[8];        /* +248 -> 256 */
    u32        espnow_rx;         /* +256 */
    u32        espnow_tx;         /* +260 */
    u8         _pad264[248];      /* +264 -> 512 */
} WifiAppState;

_Static_assert(sizeof(WifiAppState) == WAPP_STATE_SIZE, "WAPP_STATE_SIZE");
_Static_assert(offsetof(WifiAppState, broker0)          == WAPP_OFF_BROKER0,          "WAPP_OFF_BROKER0");
_Static_assert(offsetof(WifiAppState, tf_state)         == WAPP_OFF_TF_STATE,         "WAPP_OFF_TF_STATE");
_Static_assert(offsetof(WifiAppState, tf_token)         == WAPP_OFF_TF_TOKEN,         "WAPP_OFF_TF_TOKEN");
_Static_assert(offsetof(WifiAppState, fs_state)         == WAPP_OFF_FS_STATE,         "WAPP_OFF_FS_STATE");
_Static_assert(offsetof(WifiAppState, comp_listen_sock) == WAPP_OFF_COMP_LISTEN_SOCK, "WAPP_OFF_COMP_LISTEN_SOCK");
_Static_assert(offsetof(WifiAppState, espnow_rx)        == WAPP_OFF_ESPNOW_RX,        "WAPP_OFF_ESPNOW_RX");

/* --- 4-Socket TCP Engine (src/net/net_tcp.c) --- */
i32 mc_tcp_listen(NetState *net, u32 local_port, u32 role);
i32 mc_tcp_connect(NetState *net, u32 dst_ip_nbo, u32 dst_port, u32 role, u8 *tx_out, u32 *tx_len_out);
u32 mc_tcp_send(NetState *net, u32 sock_idx, const u8 *data, u32 len, u8 *tx_out);
u32 mc_tcp_close(NetState *net, u32 sock_idx, u8 *tx_out);
u32 mc_tcp_companion_probe(NetState *net, u32 sock_idx, u8 *tx_out);
u32 mc_tcp_companion_resend(NetState *net, u32 sock_idx, u32 seq,
                            const u8 *data, u32 len, u8 *tx_out);
i32 mc_tcp_rx_ip(NetState *net, const u8 *eth, u32 eth_len, u32 now_ms,
                 u8 *tx_out, u32 *tx_len_out, u8 *app_out, u32 *app_len_out, u32 *app_sock_out);

/* --- All 7 MeshCore Wi-Fi Applications (src/net/wifi_apps.c) --- */
void mc_wapp_init(WifiAppState *app);
void mc_wapp_ota_start(WifiAppState *app, u32 code, u32 now_ms);
u32  mc_wapp_ota_check_code(WifiAppState *app, const u8 *req, u32 req_len);
i32  mc_wapp_ota_handle_http(WifiAppState *app, const u8 *rx, u32 rx_len, u32 now_ms,
                             u8 *http_rsp, u32 *rsp_len_out, u8 *chunk_out, u32 *chunk_len_out);
u32  mc_wapp_timefetch_build_req(const u8 *nonce8, const u8 *host, u32 host_len, u8 *out);
i32  mc_wapp_timefetch_parse_rsp(const u8 *rsp, u32 rsp_len, u8 *out_tok85);
u32  mc_wapp_fwstream_build_req(const u8 *path, u32 path_len, const u8 *host, u32 host_len, u8 *out);
i32  mc_wapp_fwstream_feed(WifiAppState *app, const u8 *rx, u32 rx_len, u8 *chunk_out);
u32  mc_wapp_mqtt_backoff_ms(u32 failures);
u32  mc_wapp_mqtt_build_pingreq(u8 *out2);
u32  mc_wapp_mqtt_check_connack(const u8 *rx, u32 rx_len);
u32  mc_wapp_mqtt_build_connect_jwt(const u8 *prv64, const u8 *pub32,
                                    const u8 *cid, u32 cid_len,
                                    const u8 *host, u32 host_len,
                                    u32 now_sec, u8 *out, u32 out_cap);
u32  mc_wapp_comp_wrap_tx(const u8 *frame, u32 frame_len, u8 *out);
i32  mc_wapp_comp_unwrap_rx(const u8 *rx, u32 rx_len, u8 *out_frame, u32 out_cap);
u32  mc_wapp_espnow_tx_bridge(const u8 *src_mac6, const u8 *pkt_wire, u32 pkt_len, u8 *out80211);
i32  mc_wapp_espnow_rx_bridge(const u8 *frame80211, u32 len, u8 *out_src6, u8 *out_wire, u32 cap);

/* --- MQTT Uplink Formatters (src/net/mqtt_uplink.c) --- */
u32 mc_mqtt_format_topic(const u8 *iata, const u8 *pub32, const u8 *leaf, u8 *out, u32 cap);
u32 mc_mqtt_format_packet_json(const void *node, const u8 *raw, u32 raw_len, u32 rx_meta, u8 *out, u32 cap);
u32 mc_mqtt_format_status_json(const void *node, const u8 *model_cstr, i32 noise_floor, u32 online, u8 *out, u32 cap);

/* --- Wi-Fi Runtime Coordinator (src/net/wifi_runtime.c) --- */
extern WifiMacState g_wifi_mac;
extern NetState     g_wifi_net;
extern WifiAppState g_wifi_app;
extern u32          g_wifi_rx_cnt;
extern u32          g_wifi_tx_cnt;
extern u32          g_wifi_mqtt_pub_cnt;

i32  mc_wifi_rt_start_sta(const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len);
i32  mc_wifi_rt_start_ap_ota(const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len,
                             u32 ota_code, u32 now_ms);
void mc_wifi_rt_stop(void);
i32  mc_wifi_rt_send_espnow(const u8 *pkt_wire, u32 pkt_len);
i32  mc_wifi_rt_poll(u32 now_ms);
u32  mc_wifi_rt_get_ip(void);
u32  mc_wifi_rt_get_state(void);
i32  mc_wifi_rt_get_init_err(void);
u32  mc_wifi_rt_get_init_fails(void);
u32  mc_wifi_rt_is_active(void);
void mc_wifi_rt_get_mqtt_info(u32 out5[5]);
u32  mc_wifi_rt_get_mqtt_broker_state(u32 idx);
u32  mc_wifi_rt_pick_sntp_ip(u32 attempt);
void mc_wifi_rt_set_node(void *node);
u32  mc_wifi_rt_is_awake(void);
void mc_wifi_rt_wake_now(void);
i32  mc_wifi_rt_mqtt_push(const u8 *raw, u32 raw_len, u32 rx_meta);
void mc_wifi_rt_mqtt_request_status(void);
void mc_wifi_rt_set_noise_floor(i32 nf);
u32  mc_wifi_rt_timefetch_online(void);
u32  mc_wifi_rt_timefetch_start(const u8 *nonce8, const char *server_cstr);
i32  mc_wifi_rt_timefetch_take(u8 *out_nonce8, u8 *out_tok85);
u32  mc_wifi_rt_cli(const u8 *cmd, u32 cmd_len, u32 now_ms, u8 *out, u32 out_cap);

/* --- Per-ISA bridge_net.c adapters (src/proto/bridge_net.c) --- */
#if defined(ARCH_ARM)
extern u32 mc_jwt_build_ed25519(const u8 *prv64, const u8 *pub32,
                                const u8 *aud_cstr, u32 iat_sec, u8 *out, u32 out_cap);
extern u32 mc_mqtt_encode_connect(const u8 *cid_cstr, const u8 *user_cstr, const u8 *pass_cstr,
                                  u32 keepalive, u8 *out, u32 cap);
extern u32 mc_mqtt_encode_publish(const u8 *topic_cstr, const u8 *pay, u32 plen,
                                  u32 flags_id, u8 *out, u32 cap);
#elif defined(ARCH_RV32)
extern u32 mc_jwt_build_ed25519(const u8 *prv64, const u8 *pub32,
                                const u8 *aud, u32 aud_len, u32 iat_sec, u8 *out, u32 out_cap);
extern u32 mc_mqtt_encode_connect(const u8 *cid, u32 clen, const u8 *user, u32 ulen,
                                  const u8 *pass, u32 plen, u32 keepalive, u8 *out, u32 cap);
extern u32 mc_mqtt_encode_publish(const u8 *topic, u32 tlen, const u8 *pay, u32 plen,
                                  u32 flags_id, u8 *out, u32 cap);
#else /* ARCH_XTENSA */
typedef struct {
    const u8 *cid;    u32 cid_len;
    const u8 *user;   u32 user_len;
    const u8 *pass;   u32 pass_len;
    const u8 *wtopic; u32 wtopic_len;
    const u8 *wpay;   u32 wpay_len;
    u16 keepalive;
    u8  wqos;
    u8  wretain;
} McMqttConnectOptsXt;
extern u32 mc_jwt_build_ed25519(const u8 *prv64, const u8 *pub32,
                                const u8 *aud_cstr, u32 iat_sec, u8 *out, u32 out_cap);
extern u32 mc_mqtt_encode_connect(const McMqttConnectOptsXt *o, u8 *out, u32 cap);
extern u32 mc_mqtt_encode_publish(const u8 *topic, u32 tlen, const u8 *pay, u32 plen,
                                  u32 flags_id, u8 *out);
#endif

static inline u32 mc_net_jwt_build(const u8 *prv64, const u8 *pub32,
                                   const u8 *aud_cstr, u32 aud_len,
                                   u32 iat_sec, u8 *out, u32 out_cap) {
#if defined(ARCH_RV32)
    return mc_jwt_build_ed25519(prv64, pub32, aud_cstr, aud_len, iat_sec, out, out_cap);
#else
    (void)aud_len;
    return mc_jwt_build_ed25519(prv64, pub32, aud_cstr, iat_sec, out, out_cap);
#endif
}

static inline u32 mc_net_mqtt_connect(const u8 *cid, u32 clen,
                                      const u8 *user, u32 ulen,
                                      const u8 *pass, u32 plen,
                                      u16 keepalive, u8 *out, u32 cap) {
#if defined(ARCH_ARM)
    (void)clen; (void)ulen; (void)plen;
    return mc_mqtt_encode_connect(cid, user, pass, keepalive, out, cap);
#elif defined(ARCH_RV32)
    return mc_mqtt_encode_connect(cid, clen, user, ulen, pass, plen, keepalive, out, cap);
#else
    McMqttConnectOptsXt o;
    memset(&o, 0, sizeof(o));
    o.cid = cid; o.cid_len = clen;
    o.user = user; o.user_len = ulen;
    o.pass = pass; o.pass_len = plen;
    o.keepalive = keepalive;
    return mc_mqtt_encode_connect(&o, out, cap);
#endif
}

static inline u32 mc_net_mqtt_publish(const u8 *topic, u32 tlen,
                                      const u8 *pay, u32 plen,
                                      u8 qos, u8 retain, u16 pkt_id,
                                      u8 *out, u32 cap) {
#if defined(ARCH_ARM)
    (void)tlen;
    u32 fid = ((u32)pkt_id << 16) | ((u32)(retain & 1u) << 2) | (u32)(qos & 3u);
    return mc_mqtt_encode_publish(topic, pay, plen, fid, out, cap);
#elif defined(ARCH_RV32)
    u32 fid = ((u32)pkt_id << 16) | ((u32)(qos & 3u) << 1) | (u32)(retain & 1u);
    return mc_mqtt_encode_publish(topic, tlen, pay, plen, fid, out, cap);
#else
    (void)cap;
    u32 fid = ((u32)(retain & 1u) << 18) | ((u32)(qos & 3u) << 16) | (u32)pkt_id;
    return mc_mqtt_encode_publish(topic, tlen, pay, plen, fid, out);
#endif
}

#endif /* MC_NET_H */
