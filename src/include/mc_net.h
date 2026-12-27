/* ============================================================================
 * MeshCore Shared Freestanding C — Wi-Fi / WPA2 / IPv4 / TCP / Apps ABI
 * 100% unified struct layouts across ARM Thumb-2, RISC-V RV32IMAC & Xtensa LX7.
 * ============================================================================ */
#ifndef MC_NET_H
#define MC_NET_H

#include "mc_types.h"
#include "mc_consts.h"

/* External ASM AES-128 & HMAC-SHA256 primitives (arch/<isa>/crypto/) */
extern void mc_aes128_expand_key(const u8 *key16, u8 *rk176);
extern void mc_aes128_encrypt_block(const u8 *rk176, u8 *block16);
extern void mc_aes128_decrypt_block(const u8 *rk176, u8 *block16);
extern void mc_hmac_sha256(const u8 *key, u32 key_len, const u8 *msg, u32 msg_len,
                           u8 *out, u32 out_len);

/* --- WPA3-SAE (Group 19, NIST P-256) Handshake Context (384 bytes) --- */
typedef struct {
    u8  pwe[64];        /* +0:   PWE point (x[32] || y[32] BE) */
    u8  rand[32];       /* +64:  ephemeral secret rand (BE) */
    u8  own_scalar[32]; /* +96:  own commit scalar (BE) */
    u8  own_elem[64];   /* +128: own commit element (x || y BE) */
    u8  peer_scalar[32];/* +192: peer commit scalar (BE) */
    u8  peer_elem[64];  /* +224: peer commit element (x || y BE) */
    u8  kck[32];        /* +288: SAE Key Confirmation Key */
    u8  token[60];      /* +320: Anti-Clogging Token */
    u16 send_confirm;   /* +380: SAE send-confirm counter */
    u8  token_len;      /* +382: Anti-Clogging Token length (<= 60) */
    u8  flags;          /* +383: bit0=pwe_ready, bit1=commit_built, bit2=keys_ready, bit3=use_h2e */
} WifiSaeCtx;

_Static_assert(sizeof(WifiSaeCtx) == 384u, "WifiSaeCtx size");

/* --- WifiMacState (896 bytes; offsets 0..379 ABI-frozen) --- */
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
    u8  rx_pn[8];       /* +296 (TID-0 mirror for ABI compatibility) */
    u8  replay_cnt[8];  /* +304 */
    u32 state_ms;       /* +312 */
    u32 beacon_ms;      /* +316 */
    u32 rx_count;       /* +320 */
    u32 tx_count;       /* +324 */
    i32 rssi;           /* +328 */
    u8  rx_pn_tid[8][6];/* +332 (48B: per-TID 0..7 6B LE CCMP RX PN) */
    u8  ap_group_cipher;/* +380: WIFI_CIPHER_* (0/2=TKIP/4=CCMP) */
    u8  ap_akm;         /* +381: WIFI_AKM_* (0/1/2/6/8) */
    u8  ap_caps;        /* +382: WIFI_APCAP_* bitmask */
    u8  sae_state;      /* +383: 0=none, 1=commit, 2=confirm, 3=done */
    u16 ap_basic_rates; /* +384: 12-bit mask of AP basic rates */
    u16 last_status;    /* +386: last 802.11 status/reason (0x8000 bit = reason) */
    u8  gtk_mic[16];    /* +388: TKIP GTK bytes 16..31 (0..7 = AP TX / STA RX MIC) */
    u8  igtk[16];       /* +404: 802.11w BIP-CMAC-128 IGTK */
    u8  pmkid[16];      /* +420: WPA3-SAE PMKID */
    u8  igtk_id;        /* +436: IGTK key ID (4 or 5; 0=none) */
    u8  tx_rate;        /* +437: WIFI_TX_RATE_1M (0) or WIFI_TX_RATE_6M (0x0B) */
    u8  rsn_ie_len;     /* +438: len of negotiated RSN/WPA IE (<= 44) */
    u8  key_desc_ver;   /* +439: negotiated EAPOL key desc ver (0/2/3) */
    u8  rsn_ie[44];     /* +440: exact negotiated RSN or WPA1 IE (AssocReq & M2) */
    u8  ap_supp_rates_hi;/* +484: high byte of 12-bit AP supported rates */
    u8  ap_supp_rates_lo;/* +485: low byte of 12-bit AP supported rates */
    u8  ap_rsnxe_len;   /* +486: 0 or 3 (0xF4, 0x01, 0x20 for H2E) */
    u8  mgmt_rx_pn_set; /* +487: 1 if mgmt_rx_pn initialized */
    u8  mgmt_rx_pn[6];  /* +488: 802.11w unicast protected mgmt RX PN */
    u8  pmk_ready;      /* +494: 1 if PMK already computed for current pwd/ssid */
    u8  gtk_pn_set;     /* +495: 1 if rx_pn_gtk holds the last group packet number */
    u8  rx_pn_gtk[6];   /* +496: group RX PN/TSC (6B LE) of the installed GTK */
    u8  eapol_cnt_set;  /* +502: 1 if eapol_rx_cnt is valid */
    u8  eapol_rx_cnt[8];/* +503: replay counter of the last authentic EAPOL-Key frame */
    u8  _pad_mid[1];    /* +511 */
    WifiSaeCtx sae;     /* +512..895 (384B) */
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
    u16   rcv_wnd;      /* +40: advertised RX window (0 => default 4096) */
    u8    _pad[22];     /* +42 -> 64 */
} TcpSock;

_Static_assert(sizeof(TcpSock) == TCPSOCK_SIZE, "TCPSOCK_SIZE");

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
    TcpSock  socks[TCPSOCK_MAX];  /* +104 (512B) */
    u32      dhcp_lease_sec;      /* +616 (Option 51 lease time, seconds; 0=none) */
    u32      dhcp_bound_ms;       /* +620 (uptime_ms when DHCP ACK received) */
    u8       dhcp_renewing;       /* +624 (0=bound, 1=T1 renew, 2=T2 rebind) */
    u8       dhcp_bcast_flag;     /* +625 (0=unicast DHCP default, 1=broadcast fallback) */
    u16      dns_sport;           /* +626 (source port of the pending DNS query) */
    u32      dns_srv;             /* +628 (server the pending DNS query went to) */
    u32      dns_qhash;           /* +632 (case-folded hash of its question section) */
    u32      sntp_srv;            /* +636 (server of the pending SNTP request; 0=none) */
    u32      sntp_cookie[2];      /* +640 (transmit timestamp the server must echo) */
    u16      sntp_sport;          /* +648 */
    u8       _pad[54];            /* +650 -> 704 */
} NetState;

_Static_assert(sizeof(NetState) == NET_STATE_SIZE, "NET_STATE_SIZE");
_Static_assert(offsetof(NetState, arp)   == NET_OFF_ARP_TBL, "NET_OFF_ARP_TBL");
_Static_assert(offsetof(NetState, socks) == NET_OFF_SOCKS,   "NET_OFF_SOCKS");

/* --- WPA2 / WPA3 Crypto (src/net/wpa2_crypto.c & src/net/wpa3_sae.c) --- */
void mc_sha1(const u8 *data, u32 len, u8 *out20);
void mc_hmac_sha1(const u8 *key, u32 key_len, const u8 *msg, u32 msg_len, u8 *out20);
void mc_pbkdf2_sha1(const u8 *pass, u32 pass_len, const u8 *salt, u32 salt_len,
                    u32 iter, u8 *out32);
void mc_wpa2_prf512(const u8 *pmk32, const u8 *data, u32 data_len, u8 *out, u32 out_len);
void mc_wpa2_kdf_sha256(const u8 *key, u32 key_len, const char *label,
                        const u8 *data, u32 data_len, u8 *out, u32 out_len);
void mc_hkdf_expand_sha256(const u8 *prk32, const char *info, u32 info_len,
                           u8 *out, u32 out_len);
void mc_aes128_cmac(const u8 *key16, const u8 *msg, u32 msg_len, u8 *out16);
u32  mc_aes_key_wrap(const u8 *kek16, const u8 *plain, u32 n_blocks, u8 *out);
u32  mc_aes_key_unwrap(const u8 *kek16, const u8 *cipher, u32 n_blocks, u8 *out);
u32  mc_ccmp_encrypt(const u8 *tk16, const u8 *hdr24, const u8 *pn6,
                     const u8 *pt, u32 pt_len, u8 *out);
i32  mc_ccmp_decrypt(const u8 *tk16, const u8 *hdr24, const u8 *in, u32 in_len, u8 *out_pt);
void mc_tkip_michael(const u8 *key8, const u8 *da6, const u8 *sa6, u8 prio,
                     const u8 *data, u32 len, u8 out8[8]);
i32  mc_tkip_decrypt(const u8 *tk16, const u8 *rx_mic8, const u8 *hdr24,
                     const u8 *in, u32 in_len, u8 *out_pt);

/* --- WPA3-SAE Group 19 (NIST P-256) (src/net/wpa3_sae.c) --- */
u32  mc_sae_prepare_commit(WifiSaeCtx *ctx, const u8 *sta_mac6, const u8 *ap_mac6,
                           const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len,
                           u32 use_h2e, const u8 *rand32, const u8 *mask32);
u32  mc_sae_build_commit_body(const WifiSaeCtx *ctx, u8 *out, u32 cap);
i32  mc_sae_process_commit(WifiSaeCtx *ctx, const u8 *body, u32 body_len,
                           u8 *out_pmk32, u8 *out_pmkid16);
u32  mc_sae_build_confirm_body(WifiSaeCtx *ctx, u8 *out, u32 cap);
u32  mc_sae_verify_confirm(const WifiSaeCtx *ctx, const u8 *body, u32 body_len);

/* --- 802.11 MAC + WPA2/WPA3-PSK + ESP-NOW (src/net/wifi_mac.c) --- */
void mc_wifi_init(WifiMacState *st, const u8 *mac6, u32 mode,
                  const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len);
void mc_wifi_reset_sta_keys(WifiMacState *st);
void mc_wifi_derive_ptk(WifiMacState *st);
u32  mc_wifi_parse_beacon_ies(const u8 *frame, u32 len, u8 *out_ch, u8 *out_group,
                              u8 *out_akm, u8 *out_caps, u16 *out_basic_rates,
                              u16 *out_supp_rates);
u32  mc_wifi_akm_allowed(const WifiMacState *st, u8 akm);
void mc_wifi_select_ap(WifiMacState *st, const u8 *bssid6, u8 ch, u8 group_cipher,
                       u8 akm, u8 caps, u16 basic_rates, u16 supp_rates, i32 rssi);
u32  mc_wifi_wrap_espnow(const u8 *dst6, const u8 *src6, const u8 *payload, u32 len, u8 *out80211);
i32  mc_wifi_unwrap_espnow(const u8 *frame80211, u32 len, u8 *out_src6, u8 *out_pay, u32 cap);
u32  mc_wifi_wrap_data(WifiMacState *st, const u8 *eth, u32 eth_len, u8 *out80211, u32 cap);
/* Private S3 FIFO layout. The gap holds the first FCS and the first
 * length (LE16 at offset-2). The queue replaces it with the suffix length
 * before publication. A short pair must fit in one 832-byte DMA cell. */
#define MC_WIFI_PAIR_BUF 1664u
static inline u32 mc_wifi_pair_offset(u32 total) {
    return total <= 820u ? 416u : 800u;
}
/* Private tags passed to the S3 FIFO. Bits 10:0 hold the length.
 * A reservation occupies the last eight bytes of one or two cells.
 * Only the encoder uses SINGLE, before publication. */
#define MC_WIFI_PLAN 0x0800u
#define MC_WIFI_SINGLE 0x1000u
#define MC_WIFI_BALANCED 0x2000u
#define MC_WIFI_TRIPLE 0x4000u
#include "mc_wifi_layout.h"
static inline const u16 *mc_wifi_triple_lengths(const u8 *buf, u32 parts) {
    return mc_wifi_layout[parts & MC_WIFI_PLAN ? buf[MC_WIFI_PAIR_BUF-1u] >> 4 :
                          !!(parts & MC_WIFI_BALANCED)];
}
static inline u32 mc_wifi_slow_ack48(const WifiMacState *st) {
    return (st->ap_supp_rates_hi & 12u) == 4u && !(st->ap_basic_rates & 256u);
}
static inline u32 mc_wifi_pair_cap(const WifiMacState *st, u32 total) {
    /* At MTU 1500 use at most 33 then 34 symbols on the 48M link.
     * Beyond 1592 bytes leave both MPDUs at or below 34 symbols. */
    return mc_wifi_slow_ack48(st) ? (total <= 1592u ? 784u : 792u) : 744u;
}
/* Connected STA, pairwise CCMP. Supply MC_WIFI_PAIR_BUF bytes.
 * Returns total length without FCS (tagged for three fragments) or
 * zero without consuming sequence/PN. */
u32  mc_wifi_wrap_fragments(WifiMacState *st, const u8 *eth, u32 eth_len, u8 *out, u32 cap, u32 parts);
u32  mc_wifi_wrap_pair(WifiMacState *st, const u8 *eth, u32 eth_len, u8 *out, u32 cap);
i32  mc_wifi_unwrap_data(WifiMacState *st, const u8 *frame80211, u32 len, u8 *out_eth, u32 cap);
u32  mc_wifi_build_mgmt(WifiMacState *st, u32 subtype, u8 *out80211);
u32  mc_wifi_build_eapol(WifiMacState *st, u32 msg_num, u8 *out80211);
i32  mc_wifi_handle_rx(WifiMacState *st, const u8 *frame, u32 len,
                       u8 *tx_out, u32 *tx_len_out, u8 *eth_out, u32 *eth_len_out);

/* --- IPv4 / ARP / ICMP / UDP / DHCP / DNS / SNTP (src/net/net_ip.c) --- */
u32       mc_ip_checksum(const u8 *buf, u32 len);
u32       mc_ip_l4_checksum(u32 src_ip_nbo, u32 dst_ip_nbo, u32 proto, const u8 *seg, u32 seg_len);
void      mc_net_init(NetState *net, const u8 *mac6, u32 is_ap);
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
u32       mc_net_rand32(void);
#define SNTP_MIN_UNIX_SEC 1700000000u /* older than this firmware: not a real time source */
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
u32 mc_tcp_tick(NetState *net, u32 now_ms, u32 comp_idle_ms, u8 *tx_out);
i32 mc_tcp_rx_ip(NetState *net, const u8 *eth, u32 eth_len, u32 now_ms,
                 u8 *tx_out, u32 *tx_len_out, u8 *app_out, u32 *app_len_out, u32 *app_sock_out);

/* --- All 7 MeshCore Wi-Fi Applications (src/net/wifi_apps.c) --- */
void mc_wapp_init(WifiAppState *app);
void mc_wapp_ota_start(WifiAppState *app, u32 code, u32 now_ms);
void mc_wapp_ota_abort_conn(WifiAppState *app);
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
i32  mc_wapp_mqtt_feed_connack(u8 buf4[4], u8 *io_len, const u8 *rx, u32 rx_len);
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
#define WIFI_OTA_PWD_LEN 10u
#define WIFI_OTA_SSID_LEN 17u   /* "MeshCore-OTA-xxxx" */
i32  mc_wifi_rt_start_ap_ota_once(u32 now_ms, char out_ssid[WIFI_OTA_SSID_LEN + 1u],
                                  char out_pwd[WIFI_OTA_PWD_LEN + 1u], u32 *out_code);
void mc_wifi_rt_stop(void);
u32  mc_wifi_rt_was_stopped(void);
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
#if defined(ARCH_XTENSA)
u32  mc_wifi_rt_coex_rx(void);
/* For sub-ms grants only, return the latest age at the final PLCP0 check
 * in launch_us when supplied. Zero PLCP means no launch. */
u32  mc_wifi_rt_short_rate(const u8 *frame, u32 len, u32 saved, u32 budget_us, u32 *launch_us);
u32  mc_wifi_rt_short_defer(u32 now_ms);
u32  mc_wifi_rt_coex_hint(u32 now_ms, u32 lookahead_ms);
#endif
u32  mc_wifi_rt_fwfetch_progress(u32 *out_done, u32 *out_total);
void mc_wifi_rt_wake_now(void);
void mc_wifi_rt_set_ps(u32 en, u32 now_ms);
i32  mc_wifi_rt_mqtt_push(const u8 *raw, u32 raw_len, u32 rx_meta);
void mc_wifi_rt_mqtt_request_status(void);
void mc_wifi_rt_set_noise_floor(i32 nf);
u32  mc_wifi_rt_timefetch_online(void);
u32  mc_wifi_rt_timefetch_start(const u8 *nonce8, const char *server_cstr);
i32  mc_wifi_rt_timefetch_take(u8 *out_nonce8, u8 *out_tok85);
u32  mc_wifi_rt_cli(const u8 *cmd, u32 cmd_len, u32 now_ms, u8 *out, u32 out_cap);

/* --- Canonical bridge_net.c JWT & MQTT 3.1.1 codecs (src/proto/bridge_net.c) --- */
extern u32 mc_jwt_build_ed25519(const u8 *prv64, const u8 *pub32,
                                const u8 *aud, u32 aud_len, u32 iat_sec,
                                u8 *out, u32 out_cap);
extern u32 mc_mqtt_encode_connect(const u8 *cid, u32 clen,
                                  const u8 *user, u32 ulen,
                                  const u8 *pass, u32 plen,
                                  u16 keepalive, u8 *out, u32 cap);
extern u32 mc_mqtt_encode_publish(const u8 *topic, u32 tlen,
                                  const u8 *pay, u32 plen,
                                  u8 qos, u8 retain, u16 pkt_id,
                                  u8 *out, u32 cap);

static inline u32 mc_net_jwt_build(const u8 *prv64, const u8 *pub32,
                                   const u8 *aud, u32 aud_len,
                                   u32 iat_sec, u8 *out, u32 out_cap) {
    return mc_jwt_build_ed25519(prv64, pub32, aud, aud_len, iat_sec, out, out_cap);
}

static inline u32 mc_net_mqtt_connect(const u8 *cid, u32 clen,
                                      const u8 *user, u32 ulen,
                                      const u8 *pass, u32 plen,
                                      u16 keepalive, u8 *out, u32 cap) {
    return mc_mqtt_encode_connect(cid, clen, user, ulen, pass, plen, keepalive, out, cap);
}

static inline u32 mc_net_mqtt_publish(const u8 *topic, u32 tlen,
                                      const u8 *pay, u32 plen,
                                      u8 qos, u8 retain, u16 pkt_id,
                                      u8 *out, u32 cap) {
    return mc_mqtt_encode_publish(topic, tlen, pay, plen, qos, retain, pkt_id, out, cap);
}

#endif /* MC_NET_H */
