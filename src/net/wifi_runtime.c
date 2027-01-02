/* ============================================================================
 * MeshCore Freestanding C — Unified Wi-Fi Runtime Coordinator
 * Replaces arch/{arm,rv32,xtensa}/net/wifi_runtime.S.
 * Connects optional .weak hal_wifi_* <-> wifi_mac <-> net_ip <-> net_tcp <-> wifi_apps.
 * ============================================================================ */
#include "mc_core.h"
#include "mc_net.h"
#include "mc_board.h"
#include "mc_ota.h"

/* Optional weak HAL / app symbols */
extern void hal_wifi_read_mac(u8 *mac6)                __attribute__((weak));
extern i32  hal_wifi_init(const u8 *mac6)              __attribute__((weak));
extern void hal_wifi_set_channel(u32 ch)               __attribute__((weak));
extern void hal_wifi_set_bssid(const u8 *bssid6)       __attribute__((weak));
extern u32  hal_wifi_poll_rx(u8 *out, u32 cap)         __attribute__((weak));
extern i32  hal_wifi_tx_raw(const u8 *frame, u32 len)  __attribute__((weak));
extern i32  hal_wifi_tx_wait_ack(u32 timeout_us)       __attribute__((weak));
extern void hal_wifi_set_tx_rate(u32 rate_code)        __attribute__((weak));
extern u32  hal_wifi_supports_ofdm_tx(void)            __attribute__((weak));
extern i32  hal_wifi_last_rssi(void)                   __attribute__((weak));
extern void hal_wifi_deinit(void)                      __attribute__((weak));
extern void hal_wifi_rf_sleep(void)                    __attribute__((weak));
extern void hal_wifi_rf_wake(u32 ch)                   __attribute__((weak));
extern void hal_wifi_recover(void)                     __attribute__((weak));
extern void hal_wifi_diag(u32 *out6)                   __attribute__((weak));
extern u32  mc_tcp_take_rst(NetState *net, u8 *tx_out) __attribute__((weak));
extern u32  hal_millis(void)                           __attribute__((weak));
extern void hal_delay_ms(u32 ms)                       __attribute__((weak));
extern void hal_rng_fill(u8 *out, u32 len)             __attribute__((weak));
extern u32  mc_ota_dispatch_active(u8 req, const u8 *in, u32 in_len, u8 *out, u32 cap) __attribute__((weak));
extern u8   g_ota_req_src __attribute__((weak));
extern u32  g_wifi_auto __attribute__((weak));
extern u32  mc_mcep_handle_cmd(void *node, const u8 *in, u32 in_len, u8 *out, u32 cap) __attribute__((weak));
extern void mc_timesync_note_set(void *node, u32 trust) __attribute__((weak));
extern u32  mc_timesync_verify_token(const u8 *tok85, const u8 *server_pub32,
                                     const u8 *expected_nonce8_or_null, u64 *out_unix_ms) __attribute__((weak));

extern NodeState g_node_state        __attribute__((weak));
extern u32       g_rptr_wifi_ps      __attribute__((weak));
extern CliPrefs  g_cli_prefs         __attribute__((weak));
#if !defined(ROLE_COMPANION)
extern u8        g_rptr_mqtt_iata[]  __attribute__((weak));
extern u32       g_rptr_mqtt_brokers __attribute__((weak));
extern u32       mc_cli_get_mqtt_flags(void) __attribute__((weak));
#endif
extern PowerSaveState g_ps_state     __attribute__((weak));
extern u32       g_s3_ble_running    __attribute__((weak));
extern u32       g_esp_booted_slot   __attribute__((weak));
extern const char *mc_cli_fw_server_str(void) __attribute__((weak));
extern const FlashOps g_esp_flash_ops __attribute__((weak));
extern void      hal_wdt_feed(void)  __attribute__((weak));
extern u32       hal_ble_is_connected(void) __attribute__((weak));
extern void      hal_ble_poll(u32 now_ms)   __attribute__((weak));
extern u32       g_s3_coex_phase            __attribute__((weak));
extern u32       g_ui_ota_decision   __attribute__((weak));
extern void     *g_ota_active_sess   __attribute__((weak));
extern u32       mc_ota_claim_owner(void *s) __attribute__((weak));
extern u32       mc_ota_has_chunk(const void *s, u32 expected_gen, u32 idx) __attribute__((weak));
extern u32       mc_wapp_ota_file_len(const WifiAppState *app);
extern u32       mc_release_parse_manifest(const u8 *buf, u32 len, ReleaseManifest *out) __attribute__((weak));
extern i32       mc_fwshare_delta_header_size(const u8 *head, u32 len) __attribute__((weak));
extern u32       mc_fwshare_parse_delta_header(const u8 *head, u32 len, FwDeltaHeader *out) __attribute__((weak));
extern u32       mc_tcp_resend_syn(NetState *net, u32 sock_idx, u8 *tx_out);
extern u32       mc_tcp_send_ack(NetState *net, u32 sock_idx, u8 *tx_out);
extern void      mc_fwstore_sync(u32 online, const char *server, u32 now_sec) __attribute__((weak));
extern u32       mc_fwstore_take_pending_fetch(FwFetchJob *out) __attribute__((weak));
extern u32       mc_fwstore_complete_fetch(const FwFetchJob *job, u32 file_len, u32 now_sec) __attribute__((weak));
extern void      mc_fwstore_record_miss(const FwFetchJob *job, u32 now_sec) __attribute__((weak));
extern void      mc_fwstore_record_fail(const FwFetchJob *job, u32 now_sec, const char *err) __attribute__((weak));
extern const char *mc_fwshare_board_name(u8 board) __attribute__((weak));
extern const char *mc_fwshare_role_name(u8 role) __attribute__((weak));
extern const char *mc_fwshare_channel_name(u8 ch) __attribute__((weak));

/* Exported Wi-Fi runtime state */
WifiMacState g_wifi_mac;
NetState     g_wifi_net;
WifiAppState g_wifi_app;
u32          g_wifi_rx_cnt;
u32          g_wifi_tx_cnt;
#if !defined(ROLE_COMPANION)
u32          g_wifi_mqtt_pub_cnt;
#endif

/* Internal packet buffers & FSM state */
/* The MAC consumes the received 802.11 frame before the Ethernet
 * decoder writes application data. g_wifi_eth_rx stays independent.
 * The JWT scratch use is outside the receive loop. */
static union {
    u8 frame[1600];
    u8 app[1536];
} g_wifi_rx_scratch __attribute__((aligned(4)));
#define g_wifi_rx802  g_wifi_rx_scratch.frame
#define g_wifi_app_rx g_wifi_rx_scratch.app
static u8  g_wifi_tx802[1600] __attribute__((aligned(4)));
static u8  g_wifi_eth_rx[1536] __attribute__((aligned(4)));
static u8  g_wifi_eth_tx[1536] __attribute__((aligned(4)));
static u8  g_wifi_app_tx[1280] __attribute__((aligned(4)));

static u32        g_wifi_active;
static u32        g_wifi_cli_stopped;
static u32        g_wifi_ap_was_stopped;  /* Wi-Fi was off on command when the update AP started */
static i32        g_wifi_init_err;
static u32        g_wifi_init_fails;
static u32        g_wifi_eth_cnt;
static u32        g_wifi_scan_ms;
static u32        g_wifi_scan_ch;
static NodeState *g_wifi_node_ptr;
static u32        g_wifi_dns_ms;
static u32        g_wifi_dns_tries;
static u32        g_wifi_sntp_applied;
static u32        g_wifi_sntp_ms;
static u32        g_wifi_sntp_tries;
static u8         g_wifi_sntp_http_inflight;
static u32        g_wifi_hs_tries;
static u32        g_wifi_dhcp_tries;
static u8         g_wifi_rate_up_pend;
static u8         g_wifi_ofdm_fallback;
static u8         g_wifi_rate_lock; /* 0=auto, 1=1M, 2=6M */

static u32           g_wifi_rx_last_ms;
static u32           g_wifi_rx_stalls;
static u32           g_wifi_unicast_rx_ms;
static u32           g_wifi_ka_ms;
static u8            g_wifi_ka_probes;
static u32           g_wifi_om_ip;
static u32           g_wifi_state_ms;
static u32           g_wifi_scan_rx_snap;
static u32           g_wifi_reinit_ms;
static u32           g_wifi_reinit_cnt;
static u8            g_wifi_reinit_pend;
static u32           g_wifi_bound_ms;
static u32           g_wifi_tcp_tick_ms;
static u32           g_wifi_ap_cli_ms;
static u32           g_wifi_om_dns_ms;

typedef struct {
    u8  valid;
    u8  ch;
    u8  group_cipher;
    u8  akm;
    u8  caps;
    u8  bssid[6];
    u16 basic_rates;
    u16 supp_rates;
    i32 rssi;
} WifiScanCand;

typedef struct {
    u8  valid;
    u8  bssid[6];
    u32 until_ms;
} WifiBssidBan;

static WifiScanCand g_wifi_cand;
static WifiBssidBan g_wifi_ban[4];
static u32          g_wifi_scan_pass;

#if !defined(ROLE_COMPANION)
/* Dual-Broker MQTT Observer FSM (0=meshcoretel.ru, 1=nw.ommesh.ru) + per-broker ARQ + bounded LoRa queue */
#define MQTT_IDX_MESHCORETEL  0u
#define MQTT_IDX_OMMESH       1u
#define MQTT_BROKER_MAX       2u

#define MQTT_BIT_MESHCORETEL  0x01u
#define MQTT_BIT_OMMESH       0x08u

#define MQTT_PACKET_QUEUE_CAP   32u
#define MQTT_PACKET_QUEUE_MASK  (MQTT_PACKET_QUEUE_CAP - 1u)
#define MQTT_PACKET_MAX_AGE_MS 30000u

_Static_assert(MQTT_PACKET_QUEUE_CAP > 0u &&
               (MQTT_PACKET_QUEUE_CAP & MQTT_PACKET_QUEUE_MASK) == 0u,
               "MQTT packet queue capacity must be a power of two");
typedef struct {
    u32 ms;
    u32 st;
    u32 sk;
    u32 rx_ms;
    u32 conn_ms;
    u32 st_ms;
    u32 tx_ms;
    u32 backoff;
    u32 pkt_id;
    u32 st_due;
    u32 q_head;
    u32 rtx_len;
    u32 rtx_seq;
    u32 rtx_try;
    u32 syn_fails;
    u32 fails;
    u32 ping_ms;
    u8  ping_inflight;
    u8  last_err;
    u8  connack_rc;
    u8  queue_started;
    u8  connack_buf[4];
    u8  connack_len;
    u8  _pad_ca[3];
    u8  rtx[1280];
} MqttBrokerCtx;

static MqttBrokerCtx g_mqtt_brk[MQTT_BROKER_MAX];
static i32           g_wifi_mqtt_nf;
static u32           g_wifi_mct_ip;
static u32           g_wifi_mct_dns_saved;
static u32           g_wifi_mct_dns_ms;
static u32           g_wifi_mct_dns_tries;
static u8            g_wifi_mct_dns_active;
static u8            g_wifi_mqtt_topic[96];
static u8            g_wifi_mqtt_json[1152];

typedef struct {
    u16 len;
    u16 _pad;
    u32 meta;
    u32 queued_ms;
    u8  raw[256];
} MqttQueueSlot;

static u32           g_mqtt_q_tail;
static MqttQueueSlot g_mqtt_q[MQTT_PACKET_QUEUE_CAP];

static u8  g_wifi_cid_buf[32];
static u8  g_wifi_usr_buf[72];
#endif

/* Modem-sleep state (active only when hal_wifi_rf_sleep is linked) */
static u32 g_wifi_ps_en;
static u32 g_wifi_ps_asleep;
static u32 g_wifi_ps_ms;
static u32 g_wifi_ps_cnt;
static u32 g_wifi_ps_wake_until;
static u8  g_wifi_ps_wake_valid;
static u8  g_wifi_ps_pm0_pend;
static u8  g_wifi_ps_pm0_tries;
static u32 g_wifi_ps_pm0_ms;
static u32 g_wifi_tim_null_ms;
static u32 g_wifi_last_now_ms;

/* TimeFetch & TCP :5000 Companion stream state */
#define TF_ST_IDLE    0u
#define TF_ST_CONNECT 1u
#define TF_ST_SYN     2u
#define TF_ST_HTTP    3u
#define TF_ST_OK      4u
#define TF_ST_ERR     5u
#define TF_ST_DNS     6u
#define TF_ST_ARP     7u

static u8  g_wifi_tf_rx[512];
static u8  g_wifi_tf_host[64];
static u8  g_tf_cache_host[64];
static u32 g_tf_cache_ip;
static u8  g_tf_dns_saved;
static u32 g_tf_saved_dns_ip;
static u32 g_tf_dns_tries;
static u32 g_tf_tx_ms;
static u8  g_wifi_comp_rx[MC_TCP_COMP_WINDOW];
static u32 g_wifi_comp_rx_len;
static u32 g_wifi_tcp_ota_until;

/* 1-slot stop-and-wait TX retransmit buffer for TCP :5000 (OTA/Companion replies) */
static u8  g_comp_rtx[300];
static u16 g_comp_rtx_len;
static u16 g_comp_rtx_iv;
static u8  g_comp_rtx_sk;
static u8  g_comp_rtx_try;
static u32 g_comp_rtx_seq;
static u32 g_comp_rtx_ms;

#if !defined(ROLE_REPEATER)
static McWifiCompHandler g_comp_dispatch;
static u8 g_comp_started;
static u16 g_comp_push_len;
static u8 g_comp_push[260];

static u32 wrt_comp_tcp_enabled(void) {
    const CliPrefs *cp = (const CliPrefs *)mc_weak_ptr(&g_cli_prefs);
    return (cp && cp->wifi_tcp != 0u) ? 1u : 0u;
}

void mc_wifi_rt_comp_bind(McWifiCompHandler handler) {
    g_comp_dispatch = handler;
}
#endif

static void wrt_comp_reset(void) {
    g_wifi_comp_rx_len = 0u;
    g_comp_rtx_len = 0u;
#if !defined(ROLE_REPEATER)
    g_comp_started = 0u;
    g_comp_push_len = 0u;
    if (g_comp_dispatch) g_comp_dispatch(NULL, 0u, NULL);
#endif
}

#if !defined(ROLE_REPEATER)
void mc_wifi_rt_comp_set_en(u32 en) {
    if (!en) wrt_comp_reset();
}
#endif

/* AP HTTP OTA (/update) streaming state */
static u8  g_apota_st;        /* 0=idle, 1=hdr, 2=data, 3=err */
static u8  g_apota_is_delta;
static u16 g_apota_hdr_len;
static u16 g_apota_chunk_idx;
static u16 g_apota_cbuf_len;
static u32 g_apota_total;
static u32 g_apota_patch_off;
static u32 g_apota_owner;
static u8  g_apota_hdr[1088];
static u8  g_apota_cbuf[240];

/* HTTP/1.1 Firmware Fetch Client (TCP_ROLE_FWSTREAM -> FlashFwStore) */
#define FWF_TOTAL_MS 1800000u   /* a whole download, redirects included */
#define FWF_IDLE    0u
#define FWF_DNS     1u
#define FWF_ARP     2u
#define FWF_CONNECT 3u
#define FWF_RX      4u

static u8         g_fwf_st;
static u8         g_fwf_sock;
static u8         g_fwf_hdr_done;
static u8         g_fwf_dns_saved;
static u8         g_fwf_redirects;
static u8         g_fwf_chunked;
static u8         g_fwf_eof_body;
static u8         g_fwf_chk_st;     /* 0=size hex, 1=size LF, 2=data, 3=data CR, 4=data LF, 5=done */
static u8         g_fwf_flush_pend; /* 1=sector flush deferred while BLE connected */
static u8         g_fwf_flush_final;
static u8         g_fwf_ack_pend;   /* 1=TCP ACK deferred until sector flush completes */
static u16        g_fwf_port;
static u16        g_fwf_hdr_len;
static u32        g_fwf_ip;
static u32        g_fwf_saved_dns_ip;
static u32        g_fwf_dns_tries;
static u32        g_fwf_ts_ms;
static u32        g_fwf_begin_ms;   /* start of the job, see FWF_TOTAL_MS */
static u32        g_fwf_tx_ms;
static u32        g_fwf_flush_ts;
static u32        g_fwf_chk_rem;
static u32        g_fwf_content_len;
static u32        g_fwf_body_rx;
static u32        g_fwf_flash_written;
static u32        g_fwf_sec_used;
static u32        g_fwf_sync_ms;
static u8         g_fwf_ovf[1536] __attribute__((aligned(4)));
static u16        g_fwf_ovf_len;
static u8         g_fwf_ovf_chunked;
static char       g_fwf_host[64];
static char       g_fwf_path[224];
static FwFetchJob g_fwf_job;
/* Only the HTTP phase can resend the request. No sector is live
 * until a complete 200 response header has been parsed and all fields
 * copied out. Overflow from the body keeps its own storage. */
static union {
    struct { u8 hdr[2048], req[384]; } http;
    u8 sector[4096];
} g_fwf_scratch __attribute__((aligned(4)));
#define g_fwf_hdr g_fwf_scratch.http.hdr
#define g_fwf_req g_fwf_scratch.http.req
#define g_fwf_sec g_fwf_scratch.sector
static u16        g_fwf_req_len;

static const char k_om_host[]   = "nw.ommesh.ru";
#if !defined(ROLE_COMPANION)
static const char k_mct_host[]  = "meshcoretel.ru";
static const char k_mct_cred[]  = "meshcore";
#endif
static const char k_hex_upper[] = "0123456789ABCDEF";

static void wrt_ota_set_src(u8 src) {
    u8 *p = (u8 *)mc_weak_ptr((void *)&g_ota_req_src);
    if (p) *p = src;
}
static const char k_fw_brand[]  = "ommesh-fw";
static const char k_fw_ver[]    = OMMESH_FW_VER_RS;

/* Rotating SNTP server pool (RU Stratum-1 + global anycast + Google + gateway fallback) */
static const u32 k_sntp_pool[4] = {
    0x01A8BEC2u, /* 194.190.168.1   — ntp.msk-ix.ru */
    0x15FB6D59u, /* 89.109.251.21   — ntp1.vniiftri.ru */
    0x01C89FA2u, /* 162.159.200.1   — time.cloudflare.com */
    0x0023EFD8u, /* 216.239.35.0    — time1.google.com */
};

/* nw.ommesh.ru Ed25519 time server public key (matches src/proto/timesync.c) */
static const u8 k_om_time_pub32[32] = {
    0x98, 0xe9, 0x6c, 0x7e, 0x4b, 0xa3, 0x76, 0xea,
    0xa8, 0x19, 0xd9, 0xac, 0xc4, 0x6a, 0xc4, 0x30,
    0x6a, 0xe0, 0xf9, 0xdb, 0x9e, 0xbd, 0x7d, 0x7c,
    0x01, 0x3d, 0xd7, 0xc2, 0xf1, 0xfe, 0x65, 0x80
};

u32 mc_wifi_rt_pick_sntp_ip(u32 attempt) {
    u32 n = (g_wifi_net.gw != 0u) ? 5u : 4u;
    u32 idx = mc_umod32(attempt, n);
    if (idx < 4u) return k_sntp_pool[idx];
    return g_wifi_net.gw;
}

static u32 wrt_pick_dns_ip(u32 attempt) {
    if (attempt < 2u) {
        if (g_wifi_net.dns != 0u) return g_wifi_net.dns;
        if (g_wifi_net.gw  != 0u) return g_wifi_net.gw;
    }
    static const u32 k_dns_fb[3] = {
        0x0808584Du, /* 77.88.8.8 — Yandex DNS */
        0x01010101u, /* 1.1.1.1   — Cloudflare */
        0x08080808u, /* 8.8.8.8   — Google */
    };
    u32 slot = mc_umod32(attempt, 5u);
    if (slot == 0u && g_wifi_net.dns != 0u) return g_wifi_net.dns;
    if (slot == 1u && g_wifi_net.gw  != 0u) return g_wifi_net.gw;
    return k_dns_fb[mc_umod32(attempt, 3u)];
}

static u32 wrt_ofdm_tx_supported(void) {
    u32 (*fn)(void) = (u32 (*)(void))mc_weak_ptr((void *)hal_wifi_supports_ofdm_tx);
    return fn ? (fn() ? 1u : 0u) : 1u;
}

static u8 wrt_basic_rate(void) {
    return (g_wifi_mac.ap_caps & WIFI_APCAP_OFDM) ? (u8)WIFI_TX_RATE_6M : (u8)WIFI_TX_RATE_1M;
}

static u32 wrt_ap_has_ofdm_rates(void) {
    u32 sr = (u32)g_wifi_mac.ap_supp_rates_lo | ((u32)g_wifi_mac.ap_supp_rates_hi << 8);
    return ((g_wifi_mac.ap_caps & WIFI_APCAP_OFDM) || (sr & 0x0FF0u) != 0u) ? 1u : 0u;
}

static void wrt_apply_tx_rate(u8 rate) {
    if (g_wifi_rate_lock == 1u) {
        rate = (u8)WIFI_TX_RATE_1M;
    } else if (g_wifi_rate_lock == 2u) {
        rate = (u8)WIFI_TX_RATE_6M;
    }
    if (!wrt_ofdm_tx_supported()) {
        rate = (u8)WIFI_TX_RATE_1M;
    }
    g_wifi_mac.tx_rate = rate;
    void (*fn)(u32) = (void (*)(u32))mc_weak_ptr(hal_wifi_set_tx_rate);
    if (fn) fn((u32)rate);
}

static void wrt_try_ofdm_fallback(void) {
    if (!(g_wifi_mac.ap_caps & WIFI_APCAP_OFDM) &&
        g_wifi_rate_lock == 0u &&
        (g_wifi_mac.tx_rate == (u8)WIFI_TX_RATE_6M || g_wifi_rate_up_pend != 0u)) {
        g_wifi_ofdm_fallback = 1u;
        g_wifi_rate_up_pend  = 0u;
        wrt_apply_tx_rate((u8)WIFI_TX_RATE_1M);
    }
}

static void wrt_on_ip_lost(u32 now_ms);

static i32 wrt_tx_raw(const u8 *frame, u32 len) {
    i32 (*fn)(const u8 *, u32) = (i32 (*)(const u8 *, u32))mc_weak_ptr(hal_wifi_tx_raw);
    if (fn && len > 0u) return fn(frame, len);
    return 0;
}

static i32 wrt_wrap_and_tx(const u8 *eth, u32 eth_len) {
    if (eth_len == 0u) return 0;
    if (g_wifi_rate_up_pend != 0u &&
        g_wifi_mac.mode == (u8)WIFI_MODE_STA &&
        g_wifi_mac.state == (u8)WIFI_ST_CONNECTED) {
        g_wifi_rate_up_pend = 0u;
        wrt_apply_tx_rate((g_wifi_ofdm_fallback && !(g_wifi_mac.ap_caps & WIFI_APCAP_OFDM))
                          ? (u8)WIFI_TX_RATE_1M : (u8)WIFI_TX_RATE_6M);
    }
    u32 wlen = mc_wifi_wrap_data(&g_wifi_mac, eth, eth_len, g_wifi_tx802, sizeof(g_wifi_tx802));
    if (wlen > 0u) {
        g_wifi_tx_cnt++;
        return wrt_tx_raw(g_wifi_tx802, wlen);
    }
    return 0;
}

static i32 wrt_tcp_tx(u32 sock, const u8 *buf, u32 len) {
    u32 elen = mc_tcp_send(&g_wifi_net, sock, buf, len, g_wifi_eth_tx);
    if (elen > 0u) return wrt_wrap_and_tx(g_wifi_eth_tx, elen);
    return 0;
}

static u32 wrt_now_ms(u32 fallback) {
    if (fallback != 0u) return fallback;
    u32 (*ms_fn)(void) = (u32 (*)(void))mc_weak_ptr(hal_millis);
    return ms_fn ? ms_fn() : 0u;
}

static void wrt_ps_hold_awake(u32 now_ms, u32 grace_ms) {
    u32 until = now_ms + grace_ms;
    if (!g_wifi_ps_wake_valid || (i32)(until - g_wifi_ps_wake_until) > 0) {
        g_wifi_ps_wake_until = until;
        g_wifi_ps_wake_valid = 1u;
    }
}

static i32 wrt_send_null(u32 pm_bit) {
    u8 *f = g_wifi_tx802;
    f[0] = 0x48u;
    f[1] = pm_bit ? 0x11u : 0x01u;
    f[2] = 0x3Au;
    f[3] = 0x01u;
    memcpy(f + 4u,  g_wifi_mac.bssid, 6u);
    memcpy(f + 10u, g_wifi_mac.mac,   6u);
    memcpy(f + 16u, g_wifi_mac.bssid, 6u);
    u16 seq = g_wifi_mac.seq;
    g_wifi_mac.seq = (u16)((seq + 1u) & 0x0FFFu);
    u16 sc  = (u16)(seq << 4);
    f[22] = (u8)(sc & 0xFFu);
    f[23] = (u8)(sc >> 8);
    return wrt_tx_raw(f, 24u);
}

static i32 wrt_send_null_acked(u32 pm_bit, u32 max_tries, u32 timeout_us) {
    i32 (*wait_ack)(u32)  = (i32 (*)(u32))mc_weak_ptr(hal_wifi_tx_wait_ack);
    void (*dly)(u32)      = (void (*)(u32))mc_weak_ptr(hal_delay_ms);
    void (*set_rate)(u32) = (void (*)(u32))mc_weak_ptr(hal_wifi_set_tx_rate);
    u8 saved_rate = g_wifi_mac.tx_rate;
    u8 basic      = wrt_basic_rate();
    i32 result = -1; /* No frame accepted. Zero means sent without confirmed ACK. */
    for (u32 attempt = 0u; attempt < max_tries; attempt++) {
        /* Try current rate first; drop to AP basic rate (1M on mixed APs) on retries */
        u32 drop = (attempt > 0u && set_rate && saved_rate != basic) ? 1u : 0u;
        if (drop) set_rate((u32)basic);
        i32 rc = wrt_send_null(pm_bit);
        if (drop) set_rate((u32)saved_rate);
        if (rc < 0) {
            if (!wait_ack) return -1;
            continue;
        }
        if (!wait_ack) {
            if (dly) dly(4u);
            return 1;
        }
        if (wait_ack(timeout_us) > 0) return 1;
        result = 0;
    }
    return result;
}

static u32 wrt_beacon_tim_has_aid(const u8 *frame, u32 len, u16 aid) {
    if (aid == 0u || len < 38u || frame[0] != (u8)WLAN_SUB_BEACON) return 0u;
    if (memcmp(frame + 16u, g_wifi_mac.bssid, 6u) != 0) return 0u;
    u32 off = 36u;
    while (off + 2u <= len) {
        u8 id = frame[off], ilen = frame[off + 1u];
        if (off + 2u + (u32)ilen > len) break;
        if (id == 5u && ilen >= 4u) {
            u32 n1     = (u32)(frame[off + 4u] & 0xFEu); /* Bitmap Offset * 2 */
            u32 pv_len = (u32)ilen - 3u;
            u32 bidx   = (u32)aid >> 3;
            if (bidx >= n1 && (bidx - n1) < pv_len) {
                return (frame[off + 5u + (bidx - n1)] & (u8)(1u << (aid & 7u))) ? 1u : 0u;
            }
            return 0u;
        }
        off += 2u + (u32)ilen;
    }
    return 0u;
}

static u32 wrt_ps_wake(u32 now_ms, u32 listen_only) {
    u32 t = wrt_now_ms(now_ms);
    if (g_wifi_ps_asleep) {
        g_wifi_ps_asleep = 0u;
        void (*wake)(u32) = (void (*)(u32))mc_weak_ptr(hal_wifi_rf_wake);
        void (*dly)(u32)  = (void (*)(u32))mc_weak_ptr(hal_delay_ms);
        if (wake) {
            wake(g_wifi_scan_ch ? g_wifi_scan_ch : 1u);
            if (dly) dly(1u);
        }
        if (g_wifi_mac.mode == (u8)WIFI_MODE_STA && g_wifi_mac.state == (u8)WIFI_ST_CONNECTED) {
            /* Confirm AP ACKed Null(PM=0) so it immediately flushes buffered downlink frames.
             * If ACK wasn't confirmed (collision or BLE coex), arm sticky pm0_pend retry so
             * the AP can never stay stuck in PM=1 buffering cold TCP SYNs. */
            i32 pm0_rc = wrt_send_null_acked(0u, 3u, 12000u);
            if (pm0_rc > 0) {
                g_wifi_ps_pm0_pend  = 0u;
                g_wifi_ps_pm0_tries = 0u;
            } else {
                g_wifi_ps_pm0_pend  = 1u;
                g_wifi_ps_pm0_tries = 0u;
                g_wifi_ps_pm0_ms    = t;
            }
        }
        u32 (*ms_fn)(void) = (u32 (*)(void))mc_weak_ptr(hal_millis);
        if (ms_fn && now_ms != 0u) {
            u32 m = ms_fn();
            if ((i32)(m - t) > 0) t = m;
        }
        if (t != 0u && (g_wifi_last_now_ms == 0u || (i32)(t - g_wifi_last_now_ms) > 0)) {
            g_wifi_last_now_ms = t;
        }
        g_wifi_ps_wake_until = t + (listen_only ? 115u : 150u);
        g_wifi_ps_wake_valid = 1u;
    } else if (!listen_only) {
        wrt_ps_hold_awake(t, 150u);
    }
    return t;
}

void mc_wifi_rt_wake_now(void) {
    if (g_wifi_ps_asleep) (void)wrt_ps_wake(wrt_now_ms(0u), 0u);
}

void mc_wifi_rt_set_ps(u32 en, u32 now_ms) {
    g_wifi_ps_en = en ? 1u : 0u;
    u32 t = wrt_now_ms(now_ms);
    if (!g_wifi_ps_en) {
        (void)wrt_ps_wake(t, 0u);
    } else {
        g_wifi_ps_wake_until = t + 150u;
        g_wifi_ps_wake_valid = 1u;
    }
}

u32 mc_wifi_rt_is_awake(void) {
    return (g_wifi_active != 0u && g_wifi_ps_asleep == 0u) ? 1u : 0u;
}

#if defined(ARCH_XTENSA)
/* Estimate the next three AP beacons from RX time. RX may lag the actual
 * TBTT, so this is a priority hint only. Keep the 1024 us TU fractional
 * part and bound the age before converting milliseconds to microseconds. */
static u32 g_wifi_beacon_ms, g_wifi_beacon_period_us;
static u32 g_wifi_short_ms;
static u8 g_wifi_short_wait;

/* A passive coexistence request is useful even after the last timing
 * prediction expired. Never reopen RX for a sleeping or scanning STA. */
u32 mc_wifi_rt_coex_rx(void) {
    return mc_wifi_rt_is_awake() && g_wifi_mac.mode == WIFI_MODE_STA &&
           g_wifi_mac.state == WIFI_ST_CONNECTED;
}

/* One queued STA data MPDU, one try. The masks follow k_std_rates
 * (6..54 Mbps) and the codes are ESP32-S3 legacy OFDM PLCP values.
 * At most 123 OFDM symbols incl. service, tail and FCS for each limit.
 * 20 + 4*123 + 6 us, plus 50 DIFS, 300 initial backoff, 10 SIFS and
 * 50 for an OFDM ACK. A 64us launch limit still fits inside 1ms.
 * A busy channel or a hardware retry may of course take longer. */
u32 mc_wifi_rt_short_rate(const u8 *frame, u32 len, u32 saved, u32 budget_us, u32 *launch_us) {
    static const u16 limit[] = {360, 540, 720, 1080, 1440, 1556, 1556, 1556};
    static const u8 mbps[] = {6, 9, 12, 18, 24, 36, 48, 54};
    static const u8 plcp[] = {11, 15, 10, 14, 9, 13, 8, 12};
    const u8 *ap = g_wifi_mac.bssid;
    if (budget_us < 354u || budget_us > 1800u ||
        !frame || !mc_wifi_rt_coex_rx() || g_wifi_rate_lock || g_wifi_ofdm_fallback ||
        (saved != WIFI_TX_RATE_1M && saved != WIFI_TX_RATE_6M) ||
        len < 24u || len > 1556u || (frame[4] & 1u) ||
        !(frame[4] | frame[5] | frame[6] | frame[7] | frame[8] | frame[9]) ||
        frame[4] != ap[0] || frame[5] != ap[1] || frame[6] != ap[2] ||
        frame[7] != ap[3] || frame[8] != ap[4] || frame[9] != ap[5] ||
        !wrt_ofdm_tx_supported())
        return 0;
    if (len == 24u) {
        /* Locally generated awake keepalive. It can otherwise strand
         * all subsequent data behind it on sub-millisecond grants. */
        if (frame[0] != 0x48 || (frame[1] & ~8u) != 1u || (frame[22] & 15u))
            return 0;
        for (u32 i = 0; i < 6; i++)
            if (frame[10+i] != g_wifi_mac.mac[i] || frame[16+i] != ap[i]) return 0;
    } else if (len < 32u || frame[0] != WLAN_FC_TYPE_DATA ||
               (frame[1] & 7u) != WLAN_FC1_TODS || (frame[22] & 15u) ||
               (!(frame[1] & WLAN_FC1_PROTECTED) && frame[30] == 0x88 && frame[31] == 0x8e)) return 0;
    u32 rates = ((u32)g_wifi_mac.ap_supp_rates_lo >> 4) |
                ((u32)g_wifi_mac.ap_supp_rates_hi << 4);
    /* Long-slot DIFS, SIFS, ACK at 6M, preamble, signal extension,
     * and 2us for the final PLCP0 writes. Only a confirmed basic 24M
     * rate allows a shorter ACK for data at 24M and above. */
    u32 bits = 8u * (len + 4u) + 22u;
    u32 best = 8, overhead = 138;
    /* Below 508us even zero symbols cannot leave all 15 slots.
     * If available, the fastest rate dominates every slower choice. */
    u32 first = 0u;
    if (budget_us < 508u && (rates & 192u))
        first = (rates & 128u) ? 7u : 6u;
    for (u32 i = first; i < 8; ++i) {
        if (!(rates & (1u << i))) continue;
        /* A multi-ms grant reserves 2 ms at the final lock. Use the
         * lowest advertised rate leaving the entire slot/ACK margin.
         * Unlike the late path, do not trade away backoff slots. */
        if (budget_us > 1000u) {
            if (bits <= ((budget_us - 508u) & ~3u) * mbps[i]) return plcp[i];
            continue;
        }
        if (budget_us == 1000u) {
            if (len <= limit[i]) return plcp[i];
            continue;
        }
        u32 fixed = i >= 4 && (g_wifi_mac.ap_basic_rates & (1u << 8)) ? 122u : 138u;
        if (bits > ((budget_us - fixed) & ~3u) * mbps[i]) continue;
        best = i;
        overhead = fixed;
        /* Prefer the lowest rate with margin for 72us setup and
         * 15 long slots. Otherwise maximize contention time. */
        if (budget_us >= 508u && bits <= ((budget_us - 508u) & ~3u) * mbps[i]) break;
    }
    if (best == 8) return 0;
    if (launch_us) {
        /* ceil(bits/N_DBPS), without hardware division. Rounding the
         * reciprocal up is exact here: 12501 * 216 < 2^22, and the
         * largest product (at 6M) fits in an unsigned 32-bit word. */
#define INV(r) ((4194304u + 4u * (r) - 1u) / (4u * (r)))
        static const u32 inv[] = {INV(6), INV(9), INV(12), INV(18),
                                  INV(24), INV(36), INV(48), INV(54)};
#undef INV
        u32 symbols = 1u + (((bits - 1u) * inv[best]) >> 22);
        *launch_us = budget_us - overhead - 4u * symbols;
    }
    return plcp[best];
}

/* Yield one short TX opportunity if a beacon is due. Repeated polls
 * within the same opportunity must agree. Let the next one through
 * even if the BLE and AP periods coincide. A longer projection than
 * the PTI hint is safe here because this can only postpone a TX. */
u32 mc_wifi_rt_short_defer(u32 now_ms) {
    u32 age = now_ms - g_wifi_beacon_ms, period = g_wifi_beacon_period_us;
    if (g_wifi_short_wait) {
        if (now_ms - g_wifi_short_ms <= 4u) return 1;
        g_wifi_short_wait = 0;
        if (now_ms - g_wifi_short_ms <= 4000u) return 0;
    }
    if (!period || age > 1024u || !g_wifi_net.ip || !mc_wifi_rt_coex_rx()) return 0;
    age *= 1000u;
    for (u32 due = period; due <= 10u * period; due += period) {
        if (due > age + 2000u) break;
        if (due + 3000u >= age) {
            g_wifi_short_ms = now_ms;
            g_wifi_short_wait = 1;
            return 1;
        }
    }
    return 0;
}

u32 mc_wifi_rt_coex_hint(u32 now_ms, u32 lookahead_ms) {
    if (!mc_wifi_rt_is_awake() || g_wifi_mac.mode != WIFI_MODE_STA) return WIFI_PTI_DATA;
    u32 state = g_wifi_mac.state;
    if (state == WIFI_ST_SCAN) return WIFI_PTI_SCAN;
    if ((state >= WIFI_ST_AUTH && state < WIFI_ST_CONNECTED) ||
        (state == WIFI_ST_CONNECTED && !g_wifi_net.ip))
        return WIFI_PTI_JOIN;
    u32 age = now_ms - g_wifi_beacon_ms;
    u32 period = g_wifi_beacon_period_us;
    if (state != WIFI_ST_CONNECTED || !period || age > 3100u) return WIFI_PTI_DATA;
    age *= 1000u;
    for (u32 due = period; due <= 3u * period; due += period) {
        if (due + 3000u >= age && due <= age + lookahead_ms * 1000u)
            return WIFI_PTI_BEACON;
    }
    return WIFI_PTI_DATA;
}
#endif

static u32 wrt_bssid_is_banned(const u8 bssid6[6], u32 now_ms) {
    for (u32 i = 0u; i < 4u; i++) {
        if (!g_wifi_ban[i].valid) continue;
        if ((i32)(now_ms - g_wifi_ban[i].until_ms) >= 0) {
            g_wifi_ban[i].valid = 0u;
            continue;
        }
        if (memcmp(g_wifi_ban[i].bssid, bssid6, 6u) == 0) return 1u;
    }
    return 0u;
}

#if MC_HAS_WIFI
static void wrt_bssid_ban(const u8 bssid6[6], u32 now_ms) {
    u32 slot = 0u;
    for (u32 i = 0u; i < 4u; i++) {
        if (!g_wifi_ban[i].valid || memcmp(g_wifi_ban[i].bssid, bssid6, 6u) == 0) {
            slot = i;
            break;
        }
        if ((i32)(g_wifi_ban[i].until_ms - g_wifi_ban[slot].until_ms) < 0) slot = i;
    }
    g_wifi_ban[slot].valid    = 1u;
    g_wifi_ban[slot].until_ms = now_ms + 30000u;
    memcpy(g_wifi_ban[slot].bssid, bssid6, 6u);
}
#endif

static u32 wrt_frame_matches_ssid(const u8 *frame, u32 len) {
    u32 slen = g_wifi_mac.ssid_len;
    if (len < 38u || slen == 0u) return 0u;
    if (frame[36] == 0u) {
        return (frame[37] == slen && 38u + slen <= len &&
                memcmp(frame + 38u, g_wifi_mac.ssid, slen) == 0);
    }
    u32 off = 36u;
    while (off + 2u <= len) {
        u8 id = frame[off], ilen = frame[off + 1u];
        if (off + 2u + (u32)ilen > len) break;
        if (id == 0u) {
            return (ilen == slen && memcmp(frame + off + 2u, g_wifi_mac.ssid, slen) == 0);
        }
        off += 2u + (u32)ilen;
    }
    return 0u;
}

static void wrt_commit_cand(u32 now_ms) {
    WifiScanCand c = g_wifi_cand;
    g_wifi_cand.valid = 0u;
    if (!c.valid) return;

    mc_wifi_select_ap(&g_wifi_mac, c.bssid, c.ch, c.group_cipher, c.akm, c.caps,
                      c.basic_rates, c.supp_rates, c.rssi);
    g_wifi_state_ms = now_ms ? now_ms : 1u;
    g_wifi_scan_ms  = g_wifi_state_ms;
    g_wifi_hs_tries = 0u;

    void (*set_bssid)(const u8 *) = (void (*)(const u8 *))mc_weak_ptr(hal_wifi_set_bssid);
    if (set_bssid) set_bssid(g_wifi_mac.bssid);
    if (g_wifi_mac.channel != 0u && (u32)g_wifi_mac.channel != g_wifi_scan_ch) {
        g_wifi_scan_ch = g_wifi_mac.channel;
        void (*set_ch)(u32) = (void (*)(u32))mc_weak_ptr(hal_wifi_set_channel);
        if (set_ch) set_ch(g_wifi_scan_ch);
    }
    g_wifi_ofdm_fallback = 0u;
    g_wifi_rate_up_pend  = 0u;
    wrt_apply_tx_rate(g_wifi_mac.tx_rate);
    u32 alen = mc_wifi_build_mgmt(&g_wifi_mac, WLAN_SUB_AUTH, g_wifi_tx802);
    if (alen > 0u) {
        g_wifi_tx_cnt++;
        wrt_tx_raw(g_wifi_tx802, alen);
        wrt_ps_hold_awake(now_ms, 500u);
    }
}

static void wrt_reset_session_vars(u32 ps_enable) {
#if defined(ARCH_XTENSA)
    g_wifi_beacon_period_us = 0u;
    g_wifi_short_wait = 0u;
#endif
    memset(&g_wifi_cand, 0, sizeof(g_wifi_cand));
    memset(g_wifi_ban, 0, sizeof(g_wifi_ban));
    g_wifi_scan_pass      = 0u;
    g_wifi_rate_up_pend   = 0u;
    g_wifi_ofdm_fallback  = 0u;
    g_wifi_rate_lock      = 0u;
    wrt_apply_tx_rate((u8)WIFI_TX_RATE_1M);
    g_wifi_scan_ch        = 1u;
    g_wifi_scan_ms        = 0u;
    g_wifi_dns_tries      = 0u;
    g_wifi_dns_ms         = 0u;
    g_wifi_sntp_applied   = 0u;
    g_wifi_sntp_ms        = 0u;
    g_wifi_sntp_tries     = 0u;
    g_wifi_sntp_http_inflight = 0u;
    g_wifi_hs_tries       = 0u;
    g_wifi_dhcp_tries     = 0u;
    g_wifi_om_ip          = 0u;
    g_wifi_state_ms       = 0u;
    g_wifi_scan_rx_snap   = g_wifi_rx_cnt;
    g_wifi_reinit_ms      = 0u;
    g_wifi_reinit_cnt     = 0u;
    g_wifi_reinit_pend    = 0u;
    g_wifi_bound_ms       = 0u;
    g_wifi_tcp_tick_ms    = 0u;
    g_wifi_ap_cli_ms      = 0u;
    g_wifi_om_dns_ms      = 0u;
#if !defined(ROLE_COMPANION)
    memset(g_mqtt_brk, 0, sizeof(g_mqtt_brk));
    g_mqtt_brk[0].sk      = TCPSOCK_MAX;
    g_mqtt_brk[1].sk      = TCPSOCK_MAX;
    g_wifi_mqtt_pub_cnt   = 0u;
    g_wifi_mct_ip         = 0u;
    g_wifi_mct_dns_saved  = 0u;
    g_wifi_mct_dns_ms     = 0u;
    g_wifi_mct_dns_tries  = 0u;
    g_wifi_mct_dns_active = 0u;
    g_mqtt_q_tail         = 0u;
    /* The last measured floor belongs to the radio, not the Wi-Fi session. */
#endif
    g_wifi_rx_last_ms     = 0u;
    g_wifi_rx_stalls      = 0u;
    g_wifi_unicast_rx_ms  = 0u;
    g_wifi_ka_ms          = 0u;
    g_wifi_ka_probes      = 0u;
    g_wifi_ps_en          = ps_enable;
    g_wifi_ps_asleep      = 0u;
    g_wifi_ps_ms          = 0u;
    g_wifi_ps_cnt         = 0u;
    g_wifi_ps_wake_until  = 0u;
    g_wifi_ps_wake_valid  = 0u;
    g_wifi_ps_pm0_pend    = 0u;
    g_wifi_ps_pm0_tries   = 0u;
    g_wifi_ps_pm0_ms      = 0u;
    g_wifi_tim_null_ms    = 0u;
    g_wifi_last_now_ms    = 0u;
    g_wifi_tcp_ota_until  = 0u;
    wrt_comp_reset();
    g_apota_st            = 0u;
    g_fwf_st              = FWF_IDLE;
    g_fwf_sock            = 0xFFu;
    g_fwf_hdr_done        = 0u;
    g_fwf_dns_saved       = 0u;
    g_tf_dns_saved        = 0u;
    g_tf_saved_dns_ip     = 0u;
    g_tf_dns_tries        = 0u;
    g_tf_tx_ms            = 0u;
    g_tf_cache_ip         = 0u;
    g_tf_cache_host[0]    = 0u;
    g_fwf_redirects       = 0u;
    g_fwf_chunked         = 0u;
    g_fwf_eof_body        = 0u;
    g_fwf_flush_pend      = 0u;
    g_fwf_ack_pend        = 0u;
    g_fwf_ovf_len         = 0u;
    g_fwf_ovf_chunked     = 0u;
    g_fwf_sync_ms         = 0u;
    g_fwf_path[0]         = '\0';
}

/* ============================================================================
 * Startup & ESP-NOW
 * ============================================================================ */
i32 mc_wifi_rt_start_sta(const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len) {
    if (g_wifi_active) mc_wifi_rt_stop();
    void (*read_mac)(u8 *)      = (void (*)(u8 *))mc_weak_ptr(hal_wifi_read_mac);
    i32  (*hw_init)(const u8 *) = (i32 (*)(const u8 *))mc_weak_ptr(hal_wifi_init);
    void (*set_bssid)(const u8 *) = (void (*)(const u8 *))mc_weak_ptr(hal_wifi_set_bssid);
    if (!read_mac || !hw_init) {
        g_wifi_init_err = -1;
        g_wifi_init_fails++;
        return -1;
    }

    u8 mac[6];
    read_mac(mac);
    i32 rc = hw_init(mac);
    if (rc != 0) {
        g_wifi_init_err = rc;
        g_wifi_init_fails++;
        return -1;
    }
    if (set_bssid) set_bssid(NULL);

    mc_wifi_init(&g_wifi_mac, mac, WIFI_MODE_STA, ssid, ssid_len, pwd, pwd_len);
    mc_net_init(&g_wifi_net, mac, 0u);
    mc_wapp_init(&g_wifi_app);

    i32 lsk = mc_tcp_listen(&g_wifi_net, TCP_PORT_COMPANION, TCP_ROLE_COMPANION);
    g_wifi_app.comp_listen_sock = (u8)lsk;

    u32 plen = mc_wifi_build_mgmt(&g_wifi_mac, WLAN_SUB_PROBE_REQ, g_wifi_tx802);
    wrt_tx_raw(g_wifi_tx802, plen);

    const u32 *ps_cfg = (const u32 *)mc_weak_ptr(&g_rptr_wifi_ps);
    wrt_reset_session_vars(ps_cfg ? (*ps_cfg ? 1u : 0u) : 1u);
    g_wifi_cli_stopped = 0u;
    g_wifi_init_err = 0;
    g_wifi_active = 1u;
    return 0;
}

i32 mc_wifi_rt_start_ap_ota(const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len,
                            u32 ota_code, u32 now_ms) {
    if (g_wifi_mac.mode != WIFI_MODE_AP || !g_wifi_active) g_wifi_ap_was_stopped = g_wifi_cli_stopped;
    if (g_wifi_active) mc_wifi_rt_stop();
    void (*read_mac)(u8 *)      = (void (*)(u8 *))mc_weak_ptr(hal_wifi_read_mac);
    i32  (*hw_init)(const u8 *) = (i32 (*)(const u8 *))mc_weak_ptr(hal_wifi_init);
    void (*set_ch)(u32)         = (void (*)(u32))mc_weak_ptr(hal_wifi_set_channel);
    void (*set_bssid)(const u8 *) = (void (*)(const u8 *))mc_weak_ptr(hal_wifi_set_bssid);
    if (!read_mac || !hw_init) {
        g_wifi_init_err = -1;
        g_wifi_init_fails++;
        return -1;
    }

    u8 mac[6];
    read_mac(mac);
    i32 rc = hw_init(mac);
    if (rc != 0) {
        g_wifi_init_err = rc;
        g_wifi_init_fails++;
        return -1;
    }
    if (set_bssid) set_bssid(NULL);
    if (set_ch) set_ch(6u);

    mc_wifi_init(&g_wifi_mac, mac, WIFI_MODE_AP, ssid, ssid_len, pwd, pwd_len);
    mc_net_init(&g_wifi_net, mac, 1u);
    mc_wapp_init(&g_wifi_app);

    i32 osk = mc_tcp_listen(&g_wifi_net, TCP_PORT_HTTP, TCP_ROLE_HTTP_OTA);
    g_wifi_app.ota_sock = (u8)osk;
    mc_wapp_ota_start(&g_wifi_app, ota_code, now_ms);

    wrt_reset_session_vars(0u);
    g_wifi_cli_stopped = 0u;
    g_wifi_init_err = 0;
    g_wifi_active = 1u;
    return 0;
}

/* Update access point with a one-time password and code; both exist only in the CLI reply.
 * The name changes as well: a phone would retry a known name with the password it saved. */
i32 mc_wifi_rt_start_ap_ota_once(u32 now_ms, char out_ssid[WIFI_OTA_SSID_LEN + 1u],
                                 char out_pwd[WIFI_OTA_PWD_LEN + 1u], u32 *out_code) {
    static const char k_abc[] = "abcdefghijkmnpqrstuvwxyz23456789"; /* 32 symbols, no l/o/0/1 */
    void (*rng)(u8 *, u32) = (void (*)(u8 *, u32))mc_weak_ptr(hal_rng_fill);
    u8 rnd[WIFI_OTA_PWD_LEN + 4u + 4u];
    if (!rng) return -1;
    rng(rnd, sizeof(rnd));
    for (u32 i = 0u; i < WIFI_OTA_PWD_LEN; i++) out_pwd[i] = k_abc[rnd[i] & 31u];
    out_pwd[WIFI_OTA_PWD_LEN] = '\0';
    *out_code = 100000u + mc_umod32(mc_rd_le32(rnd + WIFI_OTA_PWD_LEN), 900000u);
    memcpy(out_ssid, "MeshCore-OTA-", 13u);
    for (u32 i = 0u; i < 4u; i++) out_ssid[13u + i] = k_abc[rnd[WIFI_OTA_PWD_LEN + 4u + i] & 31u];
    out_ssid[WIFI_OTA_SSID_LEN] = '\0';
    return mc_wifi_rt_start_ap_ota((const u8 *)out_ssid, WIFI_OTA_SSID_LEN,
                                   (const u8 *)out_pwd, WIFI_OTA_PWD_LEN, *out_code, now_ms);
}

i32 mc_wifi_rt_send_espnow(const u8 *pkt_wire, u32 pkt_len) {
    if (!g_wifi_active) return -1;
    (void)wrt_ps_wake(wrt_now_ms(0u), 0u);
    u32 flen = mc_wapp_espnow_tx_bridge(g_wifi_mac.mac, pkt_wire, pkt_len, g_wifi_tx802);
    i32 (*tx_fn)(const u8 *, u32) = (i32 (*)(const u8 *, u32))mc_weak_ptr(hal_wifi_tx_raw);
    i32 rc = tx_fn ? tx_fn(g_wifi_tx802, flen) : 0;
    g_wifi_app.espnow_tx++;
    return rc;
}

void mc_wifi_rt_stop(void) {
    if (g_wifi_active != 0u || g_fwf_st != FWF_IDLE) {
        g_wifi_net.ip = 0u;
        wrt_on_ip_lost(wrt_now_ms(g_wifi_last_now_ms));
    }
    g_wifi_cli_stopped    = 0u;
    g_wifi_ps_asleep      = 0u;
    g_wifi_ps_wake_valid  = 0u;
    g_wifi_ps_wake_until  = 0u;
    g_wifi_ps_pm0_pend    = 0u;
    g_wifi_ps_pm0_tries   = 0u;
    g_wifi_ps_pm0_ms      = 0u;
    g_wifi_tim_null_ms    = 0u;
    g_wifi_last_now_ms    = 0u;
    g_wifi_active         = 0u;
    g_wifi_rate_up_pend   = 0u;
    g_wifi_ofdm_fallback  = 0u;
    g_wifi_rate_lock      = 0u;
    g_wifi_init_err       = 0;
    g_wifi_init_fails     = 0u;
    g_wifi_reinit_pend    = 0u;
    g_wifi_reinit_cnt     = 0u;
    g_wifi_reinit_ms      = 0u;
    g_wifi_om_ip          = 0u;
    g_wifi_bound_ms       = 0u;
    g_wifi_tcp_tick_ms    = 0u;
    g_wifi_tcp_ota_until  = 0u;
    wrt_comp_reset();
    g_apota_st            = 0u;
    g_fwf_st              = FWF_IDLE;
    g_fwf_sock            = 0xFFu;
    g_fwf_dns_saved       = 0u;
    g_fwf_flush_pend      = 0u;
    g_fwf_ack_pend        = 0u;
    g_fwf_sync_ms         = 0u;
    g_tf_dns_saved        = 0u;
    g_tf_saved_dns_ip     = 0u;
    g_tf_dns_tries        = 0u;
    g_tf_tx_ms            = 0u;
    g_tf_cache_ip         = 0u;
    g_tf_cache_host[0]    = 0u;
    g_wifi_scan_ch        = 0u;
    g_wifi_hs_tries       = 0u;
    g_wifi_dhcp_tries     = 0u;
    g_wifi_dns_tries      = 0u;
    g_wifi_dns_ms         = 0u;
    g_wifi_sntp_applied   = 0u;
    g_wifi_sntp_tries     = 0u;
    g_wifi_sntp_http_inflight = 0u;
    g_wifi_mac.state      = 0u;
    g_wifi_net.ip         = 0u;
    g_wifi_net.gw         = 0u;
    g_wifi_net.dns        = 0u;
    g_wifi_net.dns_status = 0u;
    g_wifi_net.dns_result = 0u;
    g_wifi_net.sntp_status = 0u;
    g_wifi_net.sntp_epoch = 0u;
    g_wifi_net.dhcp_state = 0u;
    g_wifi_net.dhcp_ms    = 0u;
    g_wifi_net.dhcp_lease_sec = 0u;
    g_wifi_net.dhcp_bound_ms  = 0u;
    g_wifi_net.dhcp_renewing  = 0u;
#if !defined(ROLE_COMPANION)
    memset(g_mqtt_brk, 0, sizeof(g_mqtt_brk));
    g_mqtt_brk[0].sk      = TCPSOCK_MAX;
    g_mqtt_brk[1].sk      = TCPSOCK_MAX;
    g_wifi_mct_ip         = 0u;
    g_wifi_mct_dns_active = 0u;
    g_wifi_mct_dns_saved  = 0u;
    g_wifi_mct_dns_tries  = 0u;
#endif
    g_wifi_om_dns_ms      = 0u;
    void (*deinit)(void) = (void (*)(void))mc_weak_ptr(hal_wifi_deinit);
    if (deinit) deinit();
}

u32  mc_wifi_rt_was_stopped(void)    { return g_wifi_cli_stopped; }

u32  mc_wifi_rt_get_ip(void) {
    if (!g_wifi_active) return 0u;
    if (g_wifi_mac.mode == (u8)WIFI_MODE_AP) return g_wifi_net.ip;
    if (g_wifi_mac.state != (u8)WIFI_ST_CONNECTED ||
        g_wifi_net.dhcp_state != (u8)DHCP_ST_BOUND) {
        return 0u;
    }
    return g_wifi_net.ip;
}
u32  mc_wifi_rt_get_state(void)      { return g_wifi_mac.state; }
i32  mc_wifi_rt_get_init_err(void)   { return g_wifi_init_err; }
u32  mc_wifi_rt_get_init_fails(void) { return g_wifi_init_fails; }
u32  mc_wifi_rt_is_active(void)      { return g_wifi_active; }
void mc_wifi_rt_set_node(void *node) { g_wifi_node_ptr = (NodeState *)node; }

static const char *wrt_board_model(bool companion) {
    return mc_board_desc_model(mc_board_desc(), companion, k_fw_brand);
}

static u32 wrt_om_ip(void) {
    if (g_wifi_om_ip != 0u) return g_wifi_om_ip;
#if !defined(ROLE_COMPANION)
    if (g_wifi_mct_dns_active) return g_wifi_mct_dns_saved;
#endif
    if (g_fwf_dns_saved) return g_fwf_saved_dns_ip;
    if (g_tf_dns_saved)  return g_tf_saved_dns_ip;
    return g_wifi_net.dns_result;
}

#if !defined(ROLE_COMPANION)
static void wrt_mct_dns_abort(void) {
    if (!g_wifi_mct_dns_active) return;
    g_wifi_net.dns_xid++; /* Ignore late replies after returning the shared slot. */
    u32 restore = (g_wifi_om_ip != 0u) ? g_wifi_om_ip : g_wifi_mct_dns_saved;
    g_wifi_net.dns_result = restore;
    g_wifi_net.dns_status = (restore != 0u) ? 2u : 0u;
    g_wifi_mct_dns_active = 0u;
}

#if MC_HAS_WIFI
static void wrt_mqtt_dns_invalidate(u32 idx, u32 now_ms) {
    if (idx == MQTT_IDX_MESHCORETEL) {
        g_wifi_mct_ip        = 0u;
        g_wifi_mct_dns_tries = 0u;
        return;
    }
    /* The shared resolver may currently hold another host's answer. */
    g_wifi_om_ip = 0u;
    if (g_wifi_mct_dns_active) {
        g_wifi_mct_dns_saved = 0u;
    } else if (g_fwf_dns_saved) {
        g_fwf_saved_dns_ip = 0u;
    } else if (g_tf_dns_saved) {
        g_tf_saved_dns_ip = 0u;
    } else {
        g_wifi_net.dns_result = 0u;
        g_wifi_net.dns_status = 0u;
        g_wifi_net.dns_xid++;
    }
    g_wifi_dns_tries = 0u;
    g_wifi_om_dns_ms = now_ms - 30000u;
}
#endif

static u32 wrt_iata_valid(void) {
    const u8 *iata = (const u8 *)mc_weak_ptr(g_rptr_mqtt_iata);
    if (iata &&
        (iata[0] == 0u ||
         (iata[0] == 'U' && iata[1] == 'N' && iata[2] == 'S' &&
          iata[3] == 'E' && iata[4] == 'T' && iata[5] == 0u))) {
        return 0u;
    }
    return 1u;
}

static u32 wrt_broker_mask(void) {
    const u32 *brk = (const u32 *)mc_weak_ptr(&g_rptr_mqtt_brokers);
    return brk ? *brk : MQTT_BIT_OMMESH;
}

static u32 wrt_broker_enabled(u32 idx) {
    if (!wrt_iata_valid()) return 0u;
    u32 bit = (idx == MQTT_IDX_MESHCORETEL) ? MQTT_BIT_MESHCORETEL : MQTT_BIT_OMMESH;
    return (wrt_broker_mask() & bit) ? 1u : 0u;
}

static u32 wrt_any_mqtt_enabled(void) {
    return (wrt_broker_enabled(MQTT_IDX_MESHCORETEL) ||
            wrt_broker_enabled(MQTT_IDX_OMMESH)) ? 1u : 0u;
}

static u32 wrt_mqtt_flags(void) {
    u32 (*fn)(void) = (u32 (*)(void))mc_weak_ptr(mc_cli_get_mqtt_flags);
    return fn ? fn() : 0x07u; /* default: status=1, packets=1, tx=1 */
}

static u32 wrt_mqtt_status_cfg_en(void) {
    return (wrt_mqtt_flags() & 0x01u) ? 1u : 0u;
}

void mc_wifi_rt_get_mqtt_info(u32 out5[5]) {
    if (!out5) return;
    out5[0] = (g_wifi_active != 0u && g_wifi_mac.mode == (u8)WIFI_MODE_STA &&
               mc_wifi_rt_get_ip() != 0u) ? 1u : 0u;
    out5[1] = (g_wifi_net.sntp_epoch != 0u) ? 1u : 0u;
    out5[2] = g_mqtt_brk[MQTT_IDX_OMMESH].st;
    out5[3] = g_wifi_mqtt_pub_cnt;
    u32 om_ok  = (wrt_om_ip() != 0u) ? 1u : 0u;
    u32 mct_ok = (g_wifi_mct_ip != 0u) ? 1u : 0u;
    u32 mask   = wrt_broker_mask();
    if ((mask & MQTT_BIT_MESHCORETEL) && !(mask & MQTT_BIT_OMMESH)) {
        out5[4] = mct_ok;
    } else if ((mask & MQTT_BIT_MESHCORETEL) && (mask & MQTT_BIT_OMMESH)) {
        out5[4] = (om_ok && mct_ok) ? 1u : 0u;
    } else {
        out5[4] = om_ok;
    }
}

u32 mc_wifi_rt_get_mqtt_broker_state(u32 idx) {
    if (idx >= MQTT_BROKER_MAX) return 0u;
    return g_mqtt_brk[idx].st;
}

/* ============================================================================
 * Dual-Broker MQTT Observer Queue & Session FSM (meshcoretel.ru + nw.ommesh.ru)
 * ============================================================================ */
i32 mc_wifi_rt_mqtt_push(const u8 *raw, u32 raw_len, u32 rx_meta) {
    if (!g_wifi_active || !raw || raw_len == 0u || raw_len > 255u) return 0;
    if (!wrt_any_mqtt_enabled()) return 0;
    u32 mf = wrt_mqtt_flags();
    if ((mf & 0x02u) == 0u) return 0;
    if ((rx_meta & (1u << 16)) != 0u && (mf & 0x04u) == 0u) return 0;
    u32 slot_idx = g_mqtt_q_tail & MQTT_PACKET_QUEUE_MASK;
    g_mqtt_q[slot_idx].len  = (u16)raw_len;
    g_mqtt_q[slot_idx].meta = rx_meta;
    g_mqtt_q[slot_idx].queued_ms = g_wifi_last_now_ms;
    memcpy(g_mqtt_q[slot_idx].raw, raw, raw_len);
    g_mqtt_q_tail++;
    return 1;
}

void mc_wifi_rt_mqtt_request_status(void) {
    g_mqtt_brk[MQTT_IDX_MESHCORETEL].st_due = 1u;
    g_mqtt_brk[MQTT_IDX_OMMESH].st_due      = 1u;
}
void mc_wifi_rt_set_noise_floor(i32 nf)   { g_wifi_mqtt_nf = nf; }

static void wrt_mqtt_drop(u32 idx, u32 now_ms, u32 backoff_ms) {
    MqttBrokerCtx *b = &g_mqtt_brk[idx];
    if (b->sk < TCPSOCK_MAX) {
        g_wifi_net.socks[b->sk].state = TCP_ST_CLOSED;
    }
    b->sk            = TCPSOCK_MAX;
    b->st            = 0u;
    b->rtx_len       = 0u;
    b->connack_len   = 0u;
    b->ping_inflight = 0u;
    b->ms            = now_ms;
    b->backoff       = backoff_ms;
}

static void wrt_mqtt_close_and_drop(u32 idx, u32 now_ms, u32 backoff_ms) {
    MqttBrokerCtx *b = &g_mqtt_brk[idx];
    if (b->sk < TCPSOCK_MAX) {
        u32 elen = mc_tcp_close(&g_wifi_net, b->sk, g_wifi_eth_tx);
        if (elen > 0u) wrt_wrap_and_tx(g_wifi_eth_tx, elen);
    }
    wrt_mqtt_drop(idx, now_ms, backoff_ms);
}

static void wrt_mqtt_disable(u32 idx, u32 now_ms) {
    MqttBrokerCtx *b = &g_mqtt_brk[idx];
    if (b->st != 0u) wrt_mqtt_close_and_drop(idx, now_ms, 0u);
    b->queue_started = 0u;
}

static u32 wrt_mqtt_next_backoff(MqttBrokerCtx *b) {
    b->fails++;
    return mc_wapp_mqtt_backoff_ms(b->fails);
}

static u32 wrt_mqtt_publish(u32 idx, const NodeState *node, const char *leaf,
                            const u8 *json, u32 json_len, u8 retain, u32 now_ms) {
    if (json_len == 0u) return 0u;
    MqttBrokerCtx *b = &g_mqtt_brk[idx];
    const u8 *iata = (const u8 *)mc_weak_ptr(g_rptr_mqtt_iata);
    u32 tlen = mc_mqtt_format_topic(iata, node->pub_key, (const u8 *)leaf,
                                    g_wifi_mqtt_topic, sizeof(g_wifi_mqtt_topic));
    if (tlen == 0u) return 0u;

    u32 pid = (b->pkt_id + 1u) & 0xFFFFu;
    if (pid == 0u) pid = 1u;
    b->pkt_id = pid;

    u32 mlen = mc_net_mqtt_publish(g_wifi_mqtt_topic, tlen, json, json_len,
                                   1u, retain, (u16)pid,
                                   b->rtx, sizeof(b->rtx));
    if (mlen == 0u) return 0u;

    u32 sk = b->sk;
    b->rtx_seq = g_wifi_net.socks[sk].snd_nxt;
    b->rtx_len = mlen;
    b->rtx_try = 0u;
    wrt_tcp_tx(sk, b->rtx, mlen);

    g_wifi_mqtt_pub_cnt++;
    b->ms         = now_ms;
    b->tx_ms      = now_ms;
    wrt_ps_hold_awake(now_ms, 500u);
    return 1u;
}

static void wrt_mct_dns_poll(u32 now_ms) {
    if (g_wifi_mct_ip != 0u || g_fwf_st == FWF_DNS) return;
    if (g_wifi_mct_dns_active) {
        if (g_wifi_net.dns_status == 2u && g_wifi_net.dns_result != 0u) {
            g_wifi_mct_ip = g_wifi_net.dns_result;
            wrt_mct_dns_abort();
            return;
        }
        if (g_wifi_net.dns_status == 3u) {
            /* DNS RCODE error -> release & fast-rotate on next poll */
            wrt_mct_dns_abort();
            return;
        }
        u32 iv = (g_wifi_mct_dns_tries < 5u) ? 2000u : 30000u;
        if ((u32)(now_ms - g_wifi_mct_dns_ms) < iv) return;
        /* Release the shared DNS slot on timeout so the other broker can refresh. */
        wrt_mct_dns_abort();
        return;
    }
    /* Give a pending primary query time to finish before sharing its slot. */
    if (g_wifi_net.dns_status == 1u && (u32)(now_ms - g_wifi_om_dns_ms) < 2000u) return;
    g_wifi_mct_dns_saved  = wrt_om_ip();
    g_wifi_mct_dns_active = 1u;
    g_wifi_net.dns_status = 0u;
    g_wifi_net.dns_result = 0u;
    g_wifi_mct_dns_ms = now_ms;
    u32 dns_ip = wrt_pick_dns_ip(g_wifi_mct_dns_tries);
    if (g_wifi_net.mask != 0u && dns_ip != g_wifi_net.gw &&
        (dns_ip & g_wifi_net.mask) == (g_wifi_net.ip & g_wifi_net.mask) &&
        !mc_net_arp_lookup(&g_wifi_net, dns_ip)) {
        u32 alen = mc_net_build_arp_req(&g_wifi_net, dns_ip, g_wifi_eth_tx);
        wrt_wrap_and_tx(g_wifi_eth_tx, alen);
    } else {
        g_wifi_mct_dns_tries++;
        u32 elen = mc_net_build_dns_to(&g_wifi_net, dns_ip,
                                       (const u8 *)k_mct_host, 14u, g_wifi_eth_tx);
        wrt_wrap_and_tx(g_wifi_eth_tx, elen);
    }
}

/* Three broker letters plus ten key bytes fit a 23-character MQTT client ID. */
static u32 wrt_mqtt_cid_build(u8 *out, const char *pfx, const u8 *pub) {
    u32 pos = 0u;
    mc_buf_puts(out, 23u, &pos, pfx);
    mc_buf_put_hex(out, 23u, &pos, pub, 10u);
    out[pos] = 0u;
    return pos;
}

static void wrt_mqtt_poll_one(u32 idx, const NodeState *node, u32 dst_ip, u32 now_ms) {
    MqttBrokerCtx *b = &g_mqtt_brk[idx];
    if (!wrt_broker_enabled(idx)) {
        wrt_mqtt_disable(idx, now_ms);
        return;
    }
    if (dst_ip == 0u) return;

    if (b->st == 0u) {
        if (b->backoff != 0u && (u32)(now_ms - b->ms) < b->backoff) {
            return;
        }
        u32 role = (idx == MQTT_IDX_MESHCORETEL) ? (u32)TCP_ROLE_MQTT0 : (u32)TCP_ROLE_MQTT1;
        u32 eth_len = 0;
        i32 sk = mc_tcp_connect(&g_wifi_net, dst_ip, TCP_PORT_MQTT, role, g_wifi_eth_tx, &eth_len);
        if (sk < 0) return;
        b->sk    = (u32)sk;
        b->st    = 1u;
        b->ms    = now_ms;
        b->tx_ms = now_ms;
        if (eth_len > 0u) wrt_wrap_and_tx(g_wifi_eth_tx, eth_len);
        return;
    }

    if (b->st == 1u) {
        u32 sk = b->sk;
        u8 tst = (sk < TCPSOCK_MAX) ? g_wifi_net.socks[sk].state : (u8)TCP_ST_CLOSED;
        if (tst == TCP_ST_ESTABLISHED) {
            u32 clen = 0u;
            if (idx == MQTT_IDX_MESHCORETEL) {
                clen = wrt_mqtt_cid_build(g_wifi_cid_buf, "mct", node->pub_key);
                clen = mc_net_mqtt_connect(g_wifi_cid_buf, clen,
                                           (const u8 *)k_mct_cred, 8u,
                                           (const u8 *)k_mct_cred, 8u,
                                           30u, b->rtx, sizeof(b->rtx));
            } else {
                clen = wrt_mqtt_cid_build(g_wifi_cid_buf, "omm", node->pub_key);

                memcpy(g_wifi_usr_buf, "v1_", 3u);
                for (u32 i = 0; i < 32u; i++) {
                    u8 v = node->pub_key[i];
                    g_wifi_usr_buf[3u + i * 2u]     = (u8)k_hex_upper[v >> 4];
                    g_wifi_usr_buf[3u + i * 2u + 1] = (u8)k_hex_upper[v & 0x0Fu];
                }
                g_wifi_usr_buf[67] = 0u;

                u32 jlen = mc_net_jwt_build(node->prv_key, node->pub_key,
                                            (const u8 *)k_om_host, 12u,
                                            node->rtc_sec, g_wifi_app_rx, 444u);
                if (jlen == 0u) return;
                g_wifi_app_rx[jlen] = 0u;

                clen = mc_net_mqtt_connect(g_wifi_cid_buf, clen,
                                           g_wifi_usr_buf, 67u,
                                           g_wifi_app_rx, jlen,
                                           30u, b->rtx, sizeof(b->rtx));
            }
            if (clen == 0u) return;
            b->rtx_seq     = g_wifi_net.socks[sk].snd_nxt;
            b->rtx_len     = clen;
            b->rtx_try     = 0u;
            wrt_tcp_tx(sk, b->rtx, clen);
            b->st          = 2u;
            b->connack_len = 0u;
            b->ms          = now_ms;
            b->tx_ms       = now_ms;
            return;
        }
        if (tst == TCP_ST_CLOSED || (u32)(now_ms - b->ms) >= 5000u) {
            b->last_err = (tst == TCP_ST_CLOSED) ? 2u : 1u;
#if MC_HAS_WIFI
            wrt_mqtt_drop(idx, now_ms, 5000u);
            if (++b->syn_fails >= 3u) {
                b->syn_fails = 0u;
                /* Let the gateway liveness watchdog decide when to rejoin Wi-Fi. */
                wrt_mqtt_dns_invalidate(idx, now_ms);
            }
#else
            wrt_mqtt_drop(idx, now_ms, 10000u);
#endif
        } else if (tst == TCP_ST_SYN_SENT && (u32)(now_ms - b->tx_ms) >= 1500u) {
            b->tx_ms = now_ms;
            u32 slen = mc_tcp_resend_syn(&g_wifi_net, sk, g_wifi_eth_tx);
            if (slen > 0u) wrt_wrap_and_tx(g_wifi_eth_tx, slen);
        }
        return;
    }

    if (b->st == 2u) {
        u32 sk = b->sk;
        u8 tst = (sk < TCPSOCK_MAX) ? g_wifi_net.socks[sk].state : (u8)TCP_ST_CLOSED;
        if (tst != TCP_ST_ESTABLISHED) {
            b->last_err = 5u;
            u32 bo = wrt_mqtt_next_backoff(b);
            wrt_mqtt_close_and_drop(idx, now_ms, bo);
#if MC_HAS_WIFI
            if (++b->syn_fails >= 3u) {
                b->syn_fails = 0u;
                wrt_mqtt_dns_invalidate(idx, now_ms);
            }
#endif
            return;
        }
        TcpSock *s = &g_wifi_net.socks[sk];
        if (b->rtx_len != 0u) {
            if (s->snd_una == s->snd_nxt) {
                b->rtx_len = 0u;
            } else if ((u32)(now_ms - b->tx_ms) >= 1000u && b->rtx_try < 5u) {
                b->rtx_try++;
                if (b->rtx_try >= 2u) (void)wrt_send_null(0u);
                s->snd_nxt = b->rtx_seq;
                wrt_tcp_tx(sk, b->rtx, b->rtx_len);
                b->tx_ms = now_ms;
                wrt_ps_hold_awake(now_ms, 500u);
            }
        }
        if ((u32)(now_ms - b->ms) >= 10000u) {
            b->last_err = 3u;
            u32 bo = wrt_mqtt_next_backoff(b);
            wrt_mqtt_close_and_drop(idx, now_ms, bo);
#if MC_HAS_WIFI
            if (++b->syn_fails >= 3u) {
                b->syn_fails = 0u;
                wrt_mqtt_dns_invalidate(idx, now_ms);
            }
#endif
        }
        return;
    }

    if (b->st != 3u) return;

    /* State 3: ESTABLISHED MQTT session */
    u32 sk = b->sk;
    if (sk >= TCPSOCK_MAX || g_wifi_net.socks[sk].state != TCP_ST_ESTABLISHED) {
        b->last_err = 5u;
        wrt_mqtt_drop(idx, now_ms, wrt_mqtt_next_backoff(b));
        return;
    }
    if (b->fails != 0u && (u32)(now_ms - b->conn_ms) >= 60000u) {
        b->fails = 0u;
    }
    TcpSock *s = &g_wifi_net.socks[sk];

    /* Stop-and-Wait TCP ARQ (TCP ACK clears rtx_len; only MQTT RX payload updates rx_ms).
     * Stepped RTO (3x600ms + 3x1000ms + 4x1500ms = 10.8s across 10 tries) rides out brief
     * 2.4 GHz congestion / LoRa TX / flash flush pauses without dropping the MQTT session. */
    if (b->rtx_len != 0u) {
        if (s->snd_una == s->snd_nxt) {
            b->rtx_len = 0u;
        } else {
            u32 rto = (b->rtx_try < 3u) ? 600u : ((b->rtx_try < 6u) ? 1000u : 1500u);
            if ((u32)(now_ms - b->tx_ms) < rto) return;
            if (++b->rtx_try >= 10u) {
                b->last_err = 6u;
                wrt_mqtt_close_and_drop(idx, now_ms, wrt_mqtt_next_backoff(b));
                return;
            }
            if (b->rtx_try >= 2u) (void)wrt_send_null(0u);
            s->snd_nxt = b->rtx_seq;
            wrt_tcp_tx(sk, b->rtx, b->rtx_len);
            b->tx_ms = now_ms;
            wrt_ps_hold_awake(now_ms, 500u);
            return;
        }
    }

    /* 65s silent timeout (no MQTT RX payload from broker) */
    if ((u32)(now_ms - b->rx_ms) >= 65000u) {
        b->last_err = 7u;
        wrt_mqtt_close_and_drop(idx, now_ms, wrt_mqtt_next_backoff(b));
        return;
    }
    /* 50 min JWT refresh (ommesh only) */
    if (idx == MQTT_IDX_OMMESH && (u32)(now_ms - b->conn_ms) >= 3000000u) {
        b->fails = 0u;
        wrt_mqtt_close_and_drop(idx, now_ms, 0u);
        return;
    }

    /* Explicit requests bypass mqtt.status. Automatic reports include the first poll after CONNECT. */
    u32 st_en = wrt_mqtt_status_cfg_en();
    if (b->st_due != 0u || (st_en != 0u && (u32)(now_ms - b->st_ms) >= 300000u)) {
        b->st_due = 0u;
        b->st_ms  = now_ms;
        u32 jlen = mc_mqtt_format_status_json(node, (const u8 *)wrt_board_model(false),
                                              g_wifi_mqtt_nf, 1u,
                                              g_wifi_mqtt_json, sizeof(g_wifi_mqtt_json));
        wrt_mqtt_publish(idx, node, "status", g_wifi_mqtt_json, jlen, 1u, now_ms);
        return;
    }

    /* Drain at most one fresh report per poll (paced >= 40ms). Packet
     * timestamps are generated at publish, so don't backfill stale reports. */
    if ((u32)(g_mqtt_q_tail - b->q_head) > MQTT_PACKET_QUEUE_CAP) {
        b->q_head = g_mqtt_q_tail - MQTT_PACKET_QUEUE_CAP;
    }
    while (b->q_head != g_mqtt_q_tail) {
        const MqttQueueSlot *slot = &g_mqtt_q[b->q_head & MQTT_PACKET_QUEUE_MASK];
        if ((u32)(now_ms - slot->queued_ms) >= MQTT_PACKET_MAX_AGE_MS) {
            b->q_head++;
            continue;
        }
        if (b->tx_ms != 0u && (u32)(now_ms - b->tx_ms) < 40u) return;
        b->q_head++;
        u32 jlen = mc_mqtt_format_packet_json(node, slot->raw, slot->len, slot->meta,
                                              g_wifi_mqtt_json, sizeof(g_wifi_mqtt_json));
        wrt_mqtt_publish(idx, node, "packets", g_wifi_mqtt_json, jlen, 0u, now_ms);
        return;
    }

    /* Keepalive PINGREQ every 22s */
    if ((u32)(now_ms - b->ms) >= 22000u) {
        b->ms = now_ms;
        u32 plen = mc_wapp_mqtt_build_pingreq(b->rtx);
        b->rtx_seq       = s->snd_nxt;
        b->rtx_len       = plen;
        b->rtx_try       = 0u;
        b->ping_inflight = 1u;
        b->ping_ms       = now_ms;
        wrt_tcp_tx(sk, b->rtx, plen);
        b->tx_ms = now_ms;
        wrt_ps_hold_awake(now_ms, 200u);
    }
}

static void wrt_mqtt_poll(const NodeState *node, u32 now_ms) {
    /* 1. ommesh (nw.ommesh.ru) */
    if (wrt_om_ip() != 0u) {
        wrt_mqtt_poll_one(MQTT_IDX_OMMESH, node, wrt_om_ip(), now_ms);
    } else {
        if (!wrt_broker_enabled(MQTT_IDX_OMMESH)) {
            wrt_mqtt_disable(MQTT_IDX_OMMESH, now_ms);
        }
#if MC_HAS_WIFI
        if (!g_wifi_mct_dns_active && g_fwf_st != FWF_DNS && !g_tf_dns_saved) {
            u32 rcode_err = (g_wifi_net.dns_status == 3u) ? 1u : 0u;
            if (rcode_err) g_wifi_net.dns_status = 0u;
            if (rcode_err || (u32)(now_ms - g_wifi_om_dns_ms) >= 30000u) {
                u32 dns_ip = wrt_pick_dns_ip(g_wifi_dns_tries);
                if (g_wifi_net.mask != 0u && dns_ip != g_wifi_net.gw &&
                    (dns_ip & g_wifi_net.mask) == (g_wifi_net.ip & g_wifi_net.mask) &&
                    !mc_net_arp_lookup(&g_wifi_net, dns_ip)) {
                    u32 alen = mc_net_build_arp_req(&g_wifi_net, dns_ip, g_wifi_eth_tx);
                    wrt_wrap_and_tx(g_wifi_eth_tx, alen);
                } else {
                    g_wifi_dns_tries++;
                    u32 elen = mc_net_build_dns_to(&g_wifi_net, dns_ip, (const u8 *)k_om_host, 12u, g_wifi_eth_tx);
                    wrt_wrap_and_tx(g_wifi_eth_tx, elen);
                    wrt_ps_hold_awake(now_ms, 500u);
                }
                g_wifi_om_dns_ms = now_ms;
            }
        }
#endif
    }

    /* 2. meshcoretel (meshcoretel.ru) — resolve dedicated IPv4 when enabled */
    if (wrt_broker_enabled(MQTT_IDX_MESHCORETEL)) {
        if (g_wifi_mct_ip == 0u) {
            wrt_mct_dns_poll(now_ms);
        }
        if (g_wifi_mct_ip != 0u) {
            wrt_mqtt_poll_one(MQTT_IDX_MESHCORETEL, node, g_wifi_mct_ip, now_ms);
        }
    } else {
        if (g_wifi_mct_dns_active) wrt_mct_dns_abort();
        wrt_mqtt_disable(MQTT_IDX_MESHCORETEL, now_ms);
    }
}

static u32 wrt_mqtt_needs_wake(u32 now_ms) {
    u32 st_en = wrt_mqtt_status_cfg_en();
    for (u32 bi = 0u; bi < MQTT_BROKER_MAX; bi++) {
        if (!wrt_broker_enabled(bi)) continue;
        const MqttBrokerCtx *b = &g_mqtt_brk[bi];
        if (b->st == 3u) {
            if (b->q_head != g_mqtt_q_tail ||
                b->st_due != 0u ||
                (st_en != 0u && (u32)(now_ms - b->st_ms) >= 300000u) ||
                (u32)(now_ms - b->ms) >= 22000u) {
                return 1u;
            }
        } else {
            if (b->backoff == 0u || (u32)(now_ms - b->ms) >= b->backoff) {
                return 1u;
            }
        }
    }
    return 0u;
}

static u32 wrt_mqtt_can_sleep(u32 now_ms) {
    if (g_wifi_mct_dns_active) return 0u;
    u32 any_en = 0u;
    u32 any_up = 0u;
    for (u32 bi = 0u; bi < MQTT_BROKER_MAX; bi++) {
        if (!wrt_broker_enabled(bi)) continue;
        any_en = 1u;
        const MqttBrokerCtx *b = &g_mqtt_brk[bi];
        if (b->st == 1u || b->st == 2u) return 0u;
        if (b->st == 0u) {
            if (b->backoff == 0u || (u32)(now_ms - b->ms) >= b->backoff) return 0u;
            continue;
        }
        any_up = 1u;
        if (b->q_head != g_mqtt_q_tail || b->st_due != 0u || b->rtx_len != 0u) return 0u;
        if (b->ping_inflight && (u32)(now_ms - b->ping_ms) < 2000u) return 0u;
    }
    if (!any_en) return 1u;
    return any_up;
}
#endif /* !ROLE_COMPANION */

/* ============================================================================
 * HTTP TimeFetch Client Transport (used by src/proto/timeserve.c)
 * ============================================================================ */
static u32 fwf_parse_ipv4(const char *s, u32 *out_ip_nbo);
static u32 fwf_streq(const char *a, const char *b);
static u32 fwf_parse_server(const char *srv, char *host_out, u32 host_cap, u16 *port_out);

static u32 wrt_tf_busy(void) {
    u8 st = g_wifi_app.tf_state;
    return (st != TF_ST_IDLE && st != TF_ST_OK && st != TF_ST_ERR) ? 1u : 0u;
}

static void wrt_tf_restore_dns(void) {
    if (g_tf_dns_saved) {
        g_wifi_net.dns_xid++;
        u32 restore = (g_wifi_om_ip != 0u) ? g_wifi_om_ip : g_tf_saved_dns_ip;
        g_wifi_net.dns_result = restore;
        g_wifi_net.dns_status = (restore != 0u) ? 2u : 0u;
        g_tf_dns_saved = 0u;
    }
}

static void wrt_tf_fail(void) {
    wrt_tf_restore_dns();
    if (g_wifi_app.tf_sock < TCPSOCK_MAX) {
        g_wifi_net.socks[g_wifi_app.tf_sock].state = 0u;
        g_wifi_app.tf_sock = 0xFFu;
    }
    if (g_tf_cache_ip != 0u &&
        fwf_streq((const char *)g_wifi_tf_host, (const char *)g_tf_cache_host)) {
        g_tf_cache_ip = 0u;
    }
    g_wifi_app.tf_state = TF_ST_ERR;
}

static u8 wrt_tf_next_state_for_ip(u32 ip) {
    if (g_wifi_net.mask != 0u &&
        (ip & g_wifi_net.mask) == (g_wifi_net.ip & g_wifi_net.mask) &&
        !mc_net_arp_lookup(&g_wifi_net, ip)) {
        return TF_ST_ARP;
    }
    return TF_ST_CONNECT;
}

u32 mc_wifi_rt_timefetch_online(void) {
    if (!g_wifi_active) return 0u;
    if (g_wifi_mac.state != WIFI_ST_CONNECTED) return 0u;
    if (g_wifi_net.dhcp_state != DHCP_ST_BOUND) return 0u;
    if (wrt_om_ip() == 0u) return 0u;
    return 1u;
}

u32 mc_wifi_rt_timefetch_start(const u8 *nonce8, const char *server_cstr) {
    if (!mc_wifi_rt_timefetch_online() || g_wifi_app.tf_state != TF_ST_IDLE) return 0u;

    char host[64];
    u16 port = (u16)TCP_PORT_HTTP;
    if (fwf_parse_server(server_cstr, host, sizeof(host), &port) != 1u) return 0u;

    memcpy(g_wifi_app.tf_nonce, nonce8, 8u);
    u32 hlen = 0u;
    while (hlen < 63u && host[hlen] != 0) {
        g_wifi_tf_host[hlen] = (u8)host[hlen];
        hlen++;
    }
    g_wifi_tf_host[hlen] = 0u;

    g_wifi_app.tf_port     = (u32)port;
    g_wifi_app.tf_sock     = 0xFFu;
    g_wifi_app.tf_rx_len   = 0u;
    g_wifi_app.tf_start_ms = 0u;
    g_tf_dns_tries         = 0u;
    g_tf_tx_ms             = 0u;

    u32 ip = 0u;
    if (fwf_parse_ipv4(host, &ip)) {
        g_wifi_app.tf_ip    = ip;
        g_wifi_app.tf_state = wrt_tf_next_state_for_ip(ip);
        return 1u;
    }
    if (fwf_streq(host, k_om_host)) {
        g_wifi_app.tf_ip    = wrt_om_ip();
        g_wifi_app.tf_state = TF_ST_CONNECT;
        return 1u;
    }
    if (g_tf_cache_ip != 0u && fwf_streq(host, (const char *)g_tf_cache_host)) {
        g_wifi_app.tf_ip    = g_tf_cache_ip;
        g_wifi_app.tf_state = wrt_tf_next_state_for_ip(g_tf_cache_ip);
        return 1u;
    }

    g_wifi_app.tf_ip    = 0u;
    g_wifi_app.tf_state = TF_ST_DNS;
    return 1u;
}

i32 mc_wifi_rt_timefetch_take(u8 *out_nonce8, u8 *out_tok85) {
    if (g_wifi_sntp_http_inflight) return 0;
    if (g_wifi_app.tf_state == TF_ST_OK) {
        memcpy(out_nonce8, g_wifi_app.tf_nonce, 8u);
        memcpy(out_tok85,  g_wifi_app.tf_token, 85u);
        g_wifi_app.tf_state = TF_ST_IDLE;
        return 1;
    }
    if (g_wifi_app.tf_state == TF_ST_ERR) {
        memcpy(out_nonce8, g_wifi_app.tf_nonce, 8u);
        g_wifi_app.tf_state = TF_ST_IDLE;
        return -1;
    }
    return 0;
}

static u32 wrt_tf_poll(u32 now_ms) {
    u8 st = g_wifi_app.tf_state;
    if (st == TF_ST_DNS) {
        if (g_wifi_app.tf_start_ms == 0u) {
            g_wifi_app.tf_start_ms = now_ms ? now_ms : 1u;
            g_tf_tx_ms             = now_ms - 1500u;
        }
        if ((u32)(now_ms - g_wifi_app.tf_start_ms) >= 8000u) {
            wrt_tf_fail();
            return 0u;
        }
        if (!g_tf_dns_saved) {
            if (g_fwf_dns_saved) return 0u;
#if !defined(ROLE_COMPANION)
            if (g_wifi_mct_dns_active) wrt_mct_dns_abort();
#endif
            g_tf_saved_dns_ip     = wrt_om_ip();
            g_tf_dns_saved        = 1u;
            g_wifi_net.dns_status = 0u;
            g_wifi_net.dns_result = 0u;
            g_wifi_net.dns_xid++;
        }
        if (g_wifi_net.dns_status == 2u && g_wifi_net.dns_result != 0u) {
            u32 ip = g_wifi_net.dns_result;
            g_wifi_app.tf_ip = ip;
            g_tf_cache_ip    = ip;
            memcpy(g_tf_cache_host, g_wifi_tf_host, sizeof(g_tf_cache_host));
            wrt_tf_restore_dns();
            g_wifi_app.tf_start_ms = 0u;
            st = wrt_tf_next_state_for_ip(ip);
            g_wifi_app.tf_state = st;
        } else {
            if (g_wifi_net.dns_status == 3u) {
                g_wifi_net.dns_status = 0u;
                if (g_tf_dns_tries >= 4u) {
                    wrt_tf_fail();
                    return 0u;
                }
                g_tf_tx_ms = now_ms - 1500u;
            }
            if ((u32)(now_ms - g_tf_tx_ms) >= 1500u) {
                g_tf_tx_ms = now_ms;
                u32 dns_ip = wrt_pick_dns_ip(g_tf_dns_tries);
                if (g_wifi_net.mask != 0u && dns_ip != g_wifi_net.gw &&
                    (dns_ip & g_wifi_net.mask) == (g_wifi_net.ip & g_wifi_net.mask) &&
                    !mc_net_arp_lookup(&g_wifi_net, dns_ip)) {
                    u32 alen = mc_net_build_arp_req(&g_wifi_net, dns_ip, g_wifi_eth_tx);
                    wrt_wrap_and_tx(g_wifi_eth_tx, alen);
                } else {
                    g_tf_dns_tries++;
                    u32 hlen = 0u;
                    while (g_wifi_tf_host[hlen] != 0u) hlen++;
                    u32 elen = mc_net_build_dns_to(&g_wifi_net, dns_ip, g_wifi_tf_host, hlen, g_wifi_eth_tx);
                    wrt_wrap_and_tx(g_wifi_eth_tx, elen);
                    wrt_ps_hold_awake(now_ms, 500u);
                }
            }
            return 1u;
        }
    }
    if (st == TF_ST_ARP) {
        if (mc_net_arp_lookup(&g_wifi_net, g_wifi_app.tf_ip)) {
            g_wifi_app.tf_start_ms = 0u;
            st = TF_ST_CONNECT;
            g_wifi_app.tf_state = st;
        } else {
            if (g_wifi_app.tf_start_ms == 0u) {
                g_wifi_app.tf_start_ms = now_ms ? now_ms : 1u;
                g_tf_tx_ms             = now_ms - 500u;
            }
            if ((u32)(now_ms - g_wifi_app.tf_start_ms) >= 5000u) {
                wrt_tf_fail();
                return 0u;
            }
            if ((u32)(now_ms - g_tf_tx_ms) >= 500u) {
                g_tf_tx_ms = now_ms;
                u32 alen = mc_net_build_arp_req(&g_wifi_net, g_wifi_app.tf_ip, g_wifi_eth_tx);
                wrt_wrap_and_tx(g_wifi_eth_tx, alen);
                wrt_ps_hold_awake(now_ms, 500u);
            }
            return 1u;
        }
    }
    if (st == TF_ST_CONNECT) {
        u32 eth_len = 0;
        i32 sk = mc_tcp_connect(&g_wifi_net, g_wifi_app.tf_ip, g_wifi_app.tf_port,
                                TCP_ROLE_TIMEFETCH, g_wifi_eth_tx, &eth_len);
        if (sk < 0) { wrt_tf_fail(); return 0u; }
        g_wifi_app.tf_sock     = (u8)sk;
        g_wifi_app.tf_start_ms = now_ms;
        g_wifi_app.tf_rx_len   = 0u;
        g_wifi_app.tf_state    = TF_ST_SYN;
        if (eth_len > 0u) {
            wrt_wrap_and_tx(g_wifi_eth_tx, eth_len);
            return 1u;
        }
        return 0u;
    }
    if (st == TF_ST_SYN) {
        if ((u32)(now_ms - g_wifi_app.tf_start_ms) >= 8000u) {
            wrt_tf_fail();
            return 0u;
        }
        u8 sk  = g_wifi_app.tf_sock;
        u8 tst = g_wifi_net.socks[sk].state;
        if (tst == 0u) { wrt_tf_fail(); return 0u; }
        if (tst != TCP_ST_ESTABLISHED) return 0u;

        u32 hlen = 0;
        while (g_wifi_tf_host[hlen] != 0u) hlen++;
        u32 rlen = mc_wapp_timefetch_build_req(g_wifi_app.tf_nonce, g_wifi_tf_host, hlen, g_wifi_app_tx);
        u32 elen = mc_tcp_send(&g_wifi_net, sk, g_wifi_app_tx, rlen, g_wifi_eth_tx);
        g_wifi_app.tf_state = TF_ST_HTTP;
        if (elen > 0u) {
            wrt_wrap_and_tx(g_wifi_eth_tx, elen);
            return 1u;
        }
        return 0u;
    }
    if (st == TF_ST_HTTP) {
        if ((u32)(now_ms - g_wifi_app.tf_start_ms) >= 8000u) {
            wrt_tf_fail();
            return 0u;
        }
        u8 sk = g_wifi_app.tf_sock;
        if (g_wifi_net.socks[sk].state != 0u) return 0u;
        i32 n = mc_wapp_timefetch_parse_rsp(g_wifi_tf_rx, g_wifi_app.tf_rx_len, g_wifi_app.tf_token);
        if (n == 85) {
            g_wifi_app.tf_state = TF_ST_OK;
        } else {
            wrt_tf_fail();
        }
    }
    return 0u;
}

static void wrt_tf_rx(const u8 *data, u32 len) {
    u32 cur = g_wifi_app.tf_rx_len;
    for (u32 i = 0; i < len && cur < sizeof(g_wifi_tf_rx); i++) {
        g_wifi_tf_rx[cur++] = data[i];
    }
    g_wifi_app.tf_rx_len = (u16)cur;
    if (mc_wapp_timefetch_parse_rsp(g_wifi_tf_rx, cur, g_wifi_app.tf_token) == 85) {
        u8 sk = g_wifi_app.tf_sock;
        if (sk < TCPSOCK_MAX) {
            if (g_wifi_net.socks[sk].state == TCP_ST_ESTABLISHED) {
                u32 elen = mc_tcp_close(&g_wifi_net, sk, g_wifi_eth_tx);
                if (elen > 0u) wrt_wrap_and_tx(g_wifi_eth_tx, elen);
            }
            g_wifi_net.socks[sk].state = 0u;
        }
        g_wifi_app.tf_state = 4u;
    }
}

/* ============================================================================
 * TCP :5000 Companion / OTA Stream Framing (< len ... -> > len ...)
 * ============================================================================ */
static void wrt_ensure_comp_listen(void) {
    if (g_wifi_app.comp_listen_sock >= TCPSOCK_MAX ||
        g_wifi_net.socks[g_wifi_app.comp_listen_sock].state == TCP_ST_CLOSED) {
        wrt_comp_reset();
        i32 lsk = mc_tcp_listen(&g_wifi_net, TCP_PORT_COMPANION, TCP_ROLE_COMPANION);
        if (lsk >= 0) g_wifi_app.comp_listen_sock = (u8)lsk;
    }
}

static void wrt_comp_tx(u32 sock, const u8 *buf, u32 len, u32 now_ms) {
    if (sock >= TCPSOCK_MAX || len == 0u) return;
    u32 seq = g_wifi_net.socks[sock].snd_nxt;
    i32 rc  = wrt_tcp_tx(sock, buf, len);
    if (len <= sizeof(g_comp_rtx)) {
        memcpy(g_comp_rtx, buf, len);
        g_comp_rtx_len = (u16)len;
        g_comp_rtx_sk  = (u8)sock;
        g_comp_rtx_seq = seq;
        g_comp_rtx_ms  = now_ms;
        g_comp_rtx_try = 0u;
        g_comp_rtx_iv  = (rc < 0) ? 80u : 400u;
    }
}

#if !defined(ROLE_REPEATER)
/* Never advance a contact cursor unless the replay slot accepted the frame.
 * Short pushes may be coalesced, but never overtake a request or a retry. */
u32 mc_wifi_rt_comp_send(const u8 *frame, u32 len) {
    u32 sock = g_wifi_app.comp_listen_sock;
    if (!wrt_comp_tcp_enabled() || !g_comp_started || sock >= TCPSOCK_MAX || g_comp_rtx_len ||
        g_wifi_comp_rx_len || len == 0u || len > sizeof(g_comp_rtx) ||
        g_wifi_net.socks[sock].state != TCP_ST_ESTABLISHED) return 0u;
    wrt_comp_tx(sock, frame, len, g_wifi_last_now_ms);
    return 1u;
}

void mc_wifi_rt_comp_push(const u8 *frame, u32 len) {
    if (!wrt_comp_tcp_enabled() || !g_comp_started || len < 4u ||
        len > sizeof(g_comp_push) - g_comp_push_len) return;
    memcpy(g_comp_push + g_comp_push_len, frame, len);
    g_comp_push_len += (u16)len;
}
#endif

static void wrt_comp_rtx_poll(u32 now_ms) {
    if (g_comp_rtx_len == 0u) return;
    if (g_comp_rtx_sk >= TCPSOCK_MAX) { g_comp_rtx_len = 0u; return; }
    TcpSock *sk = &g_wifi_net.socks[g_comp_rtx_sk];
    if (sk->state != TCP_ST_ESTABLISHED && sk->state != TCP_ST_CLOSE_WAIT) {
        g_comp_rtx_len = 0u;
        return;
    }
    if (sk->snd_una == sk->snd_nxt) {
        g_comp_rtx_len = 0u;
        return;
    }
    if ((u32)(now_ms - g_comp_rtx_ms) < (u32)g_comp_rtx_iv) return;
    if (++g_comp_rtx_try >= 8u) {
        /* Do not silently skip an unacknowledged hole in the TCP stream. */
        u32 n = mc_tcp_close(&g_wifi_net, g_comp_rtx_sk, g_wifi_eth_tx);
        if (n) wrt_wrap_and_tx(g_wifi_eth_tx, n);
        sk->state = TCP_ST_CLOSED;
        wrt_ensure_comp_listen();
        return;
    }
    if (g_comp_rtx_try >= 2u) (void)wrt_send_null(0u);
    sk->snd_nxt = g_comp_rtx_seq;
    i32 rc = wrt_tcp_tx(g_comp_rtx_sk, g_comp_rtx, g_comp_rtx_len);
    g_comp_rtx_ms = now_ms;
    g_comp_rtx_iv = (rc < 0) ? 80u : 400u;
    wrt_ps_hold_awake(now_ms, 200u);
}

/* 1 while the 15 min window opened by "fw tcp" lasts. Clears an expired deadline, so a
 * wrapped millisecond counter can never re-open it. */
static u32 wrt_tcp_ota_open(u32 now_ms) {
    if (g_wifi_tcp_ota_until == 0u) return 0u;
    if ((i32)(now_ms - g_wifi_tcp_ota_until) < 0) return 1u;
    g_wifi_tcp_ota_until = 0u;
    return 0u;
}

static u32 wrt_comp_rx(u32 sock, const u8 *data, u32 rem, u32 now_ms) {
    u32 replied = 0u;
    if (sock >= TCPSOCK_MAX) return 0u;
    TcpSock *sk = &g_wifi_net.socks[sock];
    if (sk->snd_una == sk->snd_nxt) g_comp_rtx_len = 0u;
    u32 cur = g_wifi_comp_rx_len;
    if (rem > sizeof(g_wifi_comp_rx) - cur) return 0u;
    if (rem) memcpy(g_wifi_comp_rx + cur, data, rem);
    cur += rem;
    while (!g_comp_rtx_len) {
        if (cur < 3u) break;
        u32 need = 1u;
        if (g_wifi_comp_rx[0] == COMP_FRAME_IN) {
            u32 flen = (u32)g_wifi_comp_rx[1] | ((u32)g_wifi_comp_rx[2] << 8);
            if (flen > 0u && flen <= 300u) {
                need = flen + 3u;
                if (cur < need) break;

                sk->rcv_wnd = (u16)(sizeof(g_wifi_comp_rx) - cur + need);
                u8 cmd = g_wifi_comp_rx[3];
#if !defined(ROLE_REPEATER)
                NodeState *peer = g_wifi_node_ptr ? g_wifi_node_ptr
                                                 : (NodeState *)mc_weak_ptr(&g_node_state);
                /* MCEP INFO advertises tracked text. Route sends and token
                 * lookups through the same Companion context as normal frames.
                 * Keep maintenance/OTA dispatch and its access checks below. */
                u8 sub = flen > 1u ? g_wifi_comp_rx[4] : 0u;
                bool messaging = sub == MCEP_SUB_TX_QUEUE || sub == MCEP_SUB_TX_QUEUE_SEND ||
                                 sub == MCEP_SUB_SEND_PEER_DATA || sub == MCEP_SUB_SYNC_PEER_DATA;
                if (g_comp_dispatch && wrt_comp_tcp_enabled() && peer && peer->role == MC_ADV_TYPE_CHAT &&
                    (cmd != MCEP_OPCODE || messaging) &&
                    (cmd < REQ_TYPE_OTA_BEGIN || cmd > REQ_TYPE_OTA_MANIFEST) &&
                    (cmd == CMD_DEVICE_QUERY || cmd == CMD_APP_START || g_comp_started)) {
                    u32 n = g_comp_dispatch(g_wifi_comp_rx, need, g_wifi_app_tx);
                    if (n >= 4u && n <= sizeof(g_comp_rtx)) {
                        if (cmd == CMD_APP_START && g_wifi_app_tx[3] == RESP_CODE_SELF_INFO)
                            g_comp_started = 1u;
                        wrt_comp_tx(sock, g_wifi_app_tx, n, now_ms);
                        replied = 1u;
                    }
                } else
#endif
                if (cmd == CMD_DEVICE_QUERY) {
                    u8 *body = g_wifi_app_tx + 3u;
                    memset(body, 0, 82u);
                    body[0] = RESP_CODE_DEVICE_INFO;
                    body[1] = 14u;
                    NodeState *nd = g_wifi_node_ptr ? g_wifi_node_ptr
                                                    : (NodeState *)mc_weak_ptr(&g_node_state);
                    bool companion = nd && nd->role == MC_ADV_TYPE_CHAT;
                    body[2] = companion ? COMP_MAX_CONTACTS / 2u : 100u;
                    body[3] = companion ? COMP_MAX_CHANNELS : 8u;
                    /* Match the serial metadata for this role. Leave the pairing field zero. */
                    const char *date = companion ? OMMESH_COMP_BUILD : OMMESH_ESP_RPTR_BUILD;
                    for (u32 k = 0u; k < 12u && date[k]; k++) body[8u + k] = (u8)date[k];
                    const char *mname = wrt_board_model(companion);
                    for (u32 k = 0u; k < 40u && mname[k]; k++) body[20u + k] = (u8)mname[k];
                    for (u32 k = 0u; k < 20u && k_fw_ver[k]; k++) body[60u + k] = (u8)k_fw_ver[k];
                    body[80] = nd ? (u8)(nd->flags & 1u) : 0u;
                    body[81] = nd ? (u8)((nd->flags >> NODE_FLAG_HASH_MODE_SHIFT) & 3u)
                                  : (u8)MC_DEFAULT_PATH_HASH_MODE;
                    g_wifi_app_tx[0] = COMP_FRAME_OUT;
                    g_wifi_app_tx[1] = 82u;
                    g_wifi_app_tx[2] = 0u;
                    wrt_comp_tx(sock, g_wifi_app_tx, 85u, now_ms);
                    replied = 1u;
                } else if (cmd == MCEP_OPCODE) {
                    u32 (*mcep_fn)(void *, const u8 *, u32, u8 *, u32) =
                        (u32 (*)(void *, const u8 *, u32, u8 *, u32))mc_weak_ptr(mc_mcep_handle_cmd);
                    NodeState *nd = g_wifi_node_ptr ? g_wifi_node_ptr
                                                    : (NodeState *)mc_weak_ptr(&g_node_state);
                    if (mcep_fn && nd && flen >= 2u
                        && (g_wifi_comp_rx[4] == MCEP_SUB_INFO || g_wifi_comp_rx[4] == MCEP_SUB_SCREEN)) {
                        u32 rlen = mcep_fn(nd, g_wifi_comp_rx + 3u, flen, g_wifi_app_tx + 3u, 255u);
                        if (rlen > 0u) {
                            g_wifi_app_tx[0] = COMP_FRAME_OUT;
                            g_wifi_app_tx[1] = (u8)(rlen & 0xFFu);
                            g_wifi_app_tx[2] = (u8)(rlen >> 8);
                            wrt_comp_tx(sock, g_wifi_app_tx, rlen + 3u, now_ms);
                            replied = 1u;
                        }
                    }
                } else if (cmd == CMD_APP_START) {
                    /* Repeater is a maintenance endpoint only. */
                    static const u8 unsupported[] = {
                        COMP_FRAME_OUT, 2u, 0u, RESP_CODE_ERR, ERR_CODE_UNSUPPORTED_CMD
                    };
                    wrt_comp_tx(sock, unsupported, sizeof(unsupported), now_ms);
                    replied = 1u;
                } else if (cmd >= REQ_TYPE_OTA_BEGIN && cmd <= REQ_TYPE_OTA_MANIFEST &&
                           cmd != REQ_TYPE_OTA_INFO && !wrt_tcp_ota_open(now_ms)) {
                    /* The socket has no authentication: only the owner's "fw tcp" opens it. */
                    if (cmd != REQ_TYPE_OTA_DATA) {
                        const u8 closed[] = { COMP_FRAME_OUT, 4u, 0u, cmd, OTA_ERR_NO_SESSION, 0u, 0u };
                        wrt_comp_tx(sock, closed, sizeof(closed), now_ms);
                        replied = 1u;
                    }
                } else if (cmd >= REQ_TYPE_OTA_BEGIN && cmd <= REQ_TYPE_OTA_MANIFEST) {
                    u32 (*ota_fn)(u8, const u8 *, u32, u8 *, u32) =
                        (u32 (*)(u8, const u8 *, u32, u8 *, u32))mc_weak_ptr(mc_ota_dispatch_active);
                    if (ota_fn) {
                        wrt_ota_set_src((u8)OTA_SRC_TCP);
                        u32 rlen = ota_fn(cmd, g_wifi_comp_rx + 4u, flen - 1u, g_wifi_app_tx + 4u, 255u);
                        if (rlen > 0u) {
                            u32 tot = rlen + 1u;
                            g_wifi_app_tx[0] = COMP_FRAME_OUT;
                            g_wifi_app_tx[1] = (u8)(tot & 0xFFu);
                            g_wifi_app_tx[2] = (u8)(tot >> 8);
                            g_wifi_app_tx[3] = cmd;
                            wrt_comp_tx(sock, g_wifi_app_tx, rlen + 4u, now_ms);
                            replied = 1u;
                        }
                    }
                }
            }
        }
        u32 left = cur - need;
        if (left > 0u) memmove(g_wifi_comp_rx, g_wifi_comp_rx + need, left);
        cur = left;
    }
    g_wifi_comp_rx_len = cur;
    sk->rcv_wnd = (u16)(sizeof(g_wifi_comp_rx) - cur);
    if (sock < TCPSOCK_MAX && g_wifi_net.socks[sock].state == TCP_ST_CLOSE_WAIT) {
        u32 clen = mc_tcp_close(&g_wifi_net, sock, g_wifi_eth_tx);
        if (clen > 0u) wrt_wrap_and_tx(g_wifi_eth_tx, clen);
    }
    if (sock < TCPSOCK_MAX && g_wifi_net.socks[sock].state == TCP_ST_CLOSED) {
        wrt_comp_reset();
        i32 lsk = mc_tcp_listen(&g_wifi_net, TCP_PORT_COMPANION, TCP_ROLE_COMPANION);
        if (lsk >= 0) g_wifi_app.comp_listen_sock = (u8)lsk;
    }
    return replied;
}

static void wrt_comp_drain(u32 now_ms) {
    u32 sock = g_wifi_app.comp_listen_sock;
#if !defined(ROLE_REPEATER)
    if (!wrt_comp_tcp_enabled() && (g_comp_started || g_comp_push_len)) wrt_comp_reset();
#endif
    if (sock >= TCPSOCK_MAX || g_wifi_net.socks[sock].state != TCP_ST_ESTABLISHED) return;
    if (g_comp_rtx_len && g_wifi_net.socks[sock].snd_una == g_wifi_net.socks[sock].snd_nxt)
        g_comp_rtx_len = 0u;
    if (!g_comp_rtx_len && g_wifi_comp_rx_len >= 3u)
        (void)wrt_comp_rx(sock, NULL, 0u, now_ms);
#if !defined(ROLE_REPEATER)
    if (g_comp_push_len && mc_wifi_rt_comp_send(g_comp_push, g_comp_push_len))
        g_comp_push_len = 0u;
#endif
}

/* ============================================================================
 * AP HTTP OTA (/update) Streaming Bridge -> mc_ota_dispatch_active
 * ============================================================================ */
static u32 wrt_ota_http(u8 req, const u8 *in, u32 in_len, u8 *out, u32 cap) {
    wrt_ota_set_src((u8)OTA_SRC_HTTP);
    return mc_ota_dispatch_active(req, in, in_len, out, cap);
}

static void wrt_ap_ota_reset(void) {
    g_apota_st        = 0u;
    g_apota_is_delta  = 0u;
    g_apota_hdr_len   = 0u;
    g_apota_chunk_idx = 0u;
    g_apota_cbuf_len  = 0u;
    g_apota_total     = 0u;
    g_apota_patch_off = 0u;
    g_apota_owner     = 0u;
}

static void wrt_ap_ota_abort(void) {
    if (g_apota_st != 0u || g_apota_owner != 0u) {
        u32 (*ota_fn)(u8, const u8 *, u32, u8 *, u32) =
            mc_weak_ptr(mc_ota_dispatch_active) ? wrt_ota_http : NULL;
        if (ota_fn) {
            u8 rsp[8];
            ota_fn((u8)REQ_TYPE_OTA_ABORT, NULL, 0u, rsp, sizeof(rsp));
        }
    }
    wrt_ap_ota_reset();
}

static u32 wrt_ap_ota_flush_chunk(u32 (*ota_fn)(u8, const u8 *, u32, u8 *, u32)) {
    if (g_apota_cbuf_len == 0u) return 1u;
    u8 req[2u + sizeof(g_apota_cbuf)];
    u8 rsp[8];
    u16 idx = g_apota_chunk_idx;
    mc_wr_le16(req, idx);
    memcpy(req + 2u, g_apota_cbuf, g_apota_cbuf_len);
    ota_fn((u8)REQ_TYPE_OTA_DATA, req, 2u + (u32)g_apota_cbuf_len, rsp, sizeof(rsp));
    g_apota_chunk_idx++;
    g_apota_cbuf_len = 0u;
    if (g_apota_owner != 0u) {
        void **sess_p = (void **)mc_weak_ptr((void *)&g_ota_active_sess);
        u32 (*has_fn)(const void *, u32, u32) =
            (u32 (*)(const void *, u32, u32))mc_weak_ptr(mc_ota_has_chunk);
        if (sess_p && *sess_p && has_fn && !has_fn(*sess_p, g_apota_owner, (u32)idx)) {
            g_apota_st = 3u;
            return 0u;
        }
    }
    return 1u;
}

static u32 wrt_ap_ota_feed(const u8 *chunk, u32 len, u32 content_len, u32 is_done) {
    u32 (*ota_fn)(u8, const u8 *, u32, u8 *, u32) =
        mc_weak_ptr(mc_ota_dispatch_active) ? wrt_ota_http : NULL;
    if (!ota_fn) return 1u; /* minimal unit tests without OTA linked */

    if (g_apota_st == 3u) return 0u;
    if (g_apota_st == 0u) {
        if (len == 0u && !is_done) return 1u;
        g_apota_st        = 1u;
        g_apota_hdr_len   = 0u;
        g_apota_chunk_idx = 0u;
        g_apota_cbuf_len  = 0u;
        g_apota_total     = content_len;
    } else if (g_apota_st == 1u && content_len != 0u) {
        g_apota_total     = content_len;
    }

    while (len > 0u && g_apota_st != 3u) {
        if (g_apota_st == 1u) {
            u32 room = (u32)sizeof(g_apota_hdr) - (u32)g_apota_hdr_len;
            u32 take = (len < room) ? len : room;
            if (take == 0u) { g_apota_st = 3u; return 0u; }
            memcpy(g_apota_hdr + g_apota_hdr_len, chunk, take);
            g_apota_hdr_len = (u16)(g_apota_hdr_len + take);
            chunk += take;
            len   -= take;

            i32 (*dh_sz)(const u8 *, u32) =
                (i32 (*)(const u8 *, u32))mc_weak_ptr(mc_fwshare_delta_header_size);
            u32 (*parse_m)(const u8 *, u32, ReleaseManifest *) =
                (u32 (*)(const u8 *, u32, ReleaseManifest *))mc_weak_ptr(mc_release_parse_manifest);
            if (!dh_sz || !parse_m) { g_apota_st = 3u; return 0u; }

            i32 need = dh_sz(g_apota_hdr, g_apota_hdr_len);
            if (need < 0) { g_apota_st = 3u; return 0u; }
            if (need == 0 || (u32)g_apota_hdr_len < (u32)need) continue;

            u32 env_len = (u32)need - 36u;
            ReleaseManifest m;
            if (!parse_m(g_apota_hdr, env_len, &m)) { g_apota_st = 3u; return 0u; }

            /* Feed signed MCFW envelope */
            u8 req[140], rsp[16];
            for (u32 off = 0u; off < env_len; off += 128u) {
                u32 plen = env_len - off;
                if (plen > 128u) plen = 128u;
                mc_wr_le16(req + 0u, (u16)off);
                mc_wr_le16(req + 2u, (u16)env_len);
                req[4] = (u8)plen;
                memcpy(req + 5u, g_apota_hdr + off, plen);
                u32 rl = ota_fn((u8)REQ_TYPE_OTA_MANIFEST, req, 5u + plen, rsp, sizeof(rsp));
                if (rl < 1u || rsp[0] != (u8)OTA_ERR_OK) { g_apota_st = 3u; return 0u; }
            }

            /* Distinguish full signed .mcfw vs .mcfd delta */
            u32 is_full = 0u;
            if (m.image_len > 64u && g_apota_total == env_len + m.image_len) {
                is_full = 1u;
            } else if (m.image_len > 64u && g_apota_hdr[env_len] == (u8)OTA_ESP_IMAGE_MAGIC &&
                       g_apota_hdr[env_len + 1u] <= 16u) {
                is_full = 1u;
            }

            u32 *dec_p = (u32 *)mc_weak_ptr(&g_ui_ota_decision);
            if (dec_p) *dec_p = OTA_DECISION_LOCAL;
            u32 rl;
            if (is_full) {
                g_apota_is_delta  = 0u;
                g_apota_patch_off = env_len;
                mc_wr_le32(req + 0u, m.image_len);
                memcpy(req + 4u, m.image_sha256, 32u);
                mc_wr_le16(req + 36u, (u16)sizeof(g_apota_cbuf));
                req[38] = 0x00u;
                rl = ota_fn((u8)REQ_TYPE_OTA_BEGIN, req, 39u, rsp, sizeof(rsp));
            } else {
                g_apota_is_delta  = 1u;
                g_apota_patch_off = env_len + 36u;
                if (g_apota_total <= g_apota_patch_off) {
                    if (dec_p) *dec_p = 0u;
                    g_apota_st = 3u;
                    return 0u;
                }
                u32 plen = g_apota_total - g_apota_patch_off;
                u32 blen = mc_rd_le32(g_apota_hdr + env_len);
                mc_wr_le32(req + 0u, plen);
                memcpy(req + 4u, m.image_sha256, 32u);
                mc_wr_le16(req + 36u, (u16)sizeof(g_apota_cbuf));
                req[38] = 0x03u; /* ZLIB | DELTA */
                mc_wr_le32(req + 39u, m.image_len);
                mc_wr_le32(req + 43u, blen);
                memcpy(req + 47u, g_apota_hdr + env_len + 4u, 32u);
                rl = ota_fn((u8)REQ_TYPE_OTA_BEGIN, req, 79u, rsp, sizeof(rsp));
            }
            if (dec_p) *dec_p = 0u;
            if (rl < 1u || rsp[0] != (u8)OTA_ERR_OK) { g_apota_st = 3u; return 0u; }
            {
                void **sess_p = (void **)mc_weak_ptr((void *)&g_ota_active_sess);
                u32 (*claim_fn)(void *) = (u32 (*)(void *))mc_weak_ptr(mc_ota_claim_owner);
                g_apota_owner = (sess_p && *sess_p && claim_fn) ? claim_fn(*sess_p) : 0u;
            }

            g_apota_st = 2u;
            /* Stream any bytes already buffered past patch_off */
            u32 pos = g_apota_patch_off;
            while (pos < g_apota_hdr_len) {
                u32 room2 = (u32)sizeof(g_apota_cbuf) - (u32)g_apota_cbuf_len;
                u32 t2 = (u32)g_apota_hdr_len - pos;
                if (t2 > room2) t2 = room2;
                memcpy(g_apota_cbuf + g_apota_cbuf_len, g_apota_hdr + pos, t2);
                g_apota_cbuf_len = (u16)(g_apota_cbuf_len + t2);
                pos += t2;
                if (g_apota_cbuf_len == (u16)sizeof(g_apota_cbuf)) {
                    if (!wrt_ap_ota_flush_chunk(ota_fn)) return 0u;
                }
            }
            continue;
        }

        /* g_apota_st == 2: pack into 240B OTA_DATA chunks */
        u32 room = (u32)sizeof(g_apota_cbuf) - (u32)g_apota_cbuf_len;
        u32 take = (len < room) ? len : room;
        memcpy(g_apota_cbuf + g_apota_cbuf_len, chunk, take);
        g_apota_cbuf_len = (u16)(g_apota_cbuf_len + take);
        chunk += take;
        len   -= take;
        if (g_apota_cbuf_len == (u16)sizeof(g_apota_cbuf)) {
            if (!wrt_ap_ota_flush_chunk(ota_fn)) return 0u;
        }
    }

    if (is_done) {
        if (g_apota_st != 2u) { g_apota_st = 3u; return 0u; }
        if (!wrt_ap_ota_flush_chunk(ota_fn)) return 0u;
        u8 allow_nrb = 0u, rsp[8];
        u32 rl = ota_fn((u8)REQ_TYPE_OTA_COMMIT, &allow_nrb, 1u, rsp, sizeof(rsp));
        if (rl >= 1u && rsp[0] == (u8)OTA_ERR_OK) {
            wrt_ap_ota_reset();
            return 1u;
        }
        g_apota_st = 3u;
        return 0u;
    }
    return 1u;
}

/* ============================================================================
 * HTTP/1.1 Firmware Fetch Client (TCP_ROLE_FWSTREAM -> FlashFwStore)
 * ============================================================================ */
static u8 *fwf_put_str(u8 *dst, const char *s) {
    while (*s != 0) *dst++ = (u8)*s++;
    return dst;
}

static u8 *fwf_put_u32(u8 *dst, u32 val) {
    if (val == 0u) { *dst++ = (u8)'0'; return dst; }
    u8 tmp[12];
    u32 n = 0u;
    while (val != 0u) {
        u32 rem = 0u;
        val = mc_udivmod32(val, 10u, &rem);
        tmp[n++] = (u8)('0' + rem);
    }
    while (n > 0u) *dst++ = tmp[--n];
    return dst;
}

static u8 *fwf_put_hex_lower(u8 *dst, const u8 *src, u32 n) {
    static const char hx[] = "0123456789abcdef";
    for (u32 i = 0u; i < n; i++) {
        *dst++ = (u8)hx[src[i] >> 4];
        *dst++ = (u8)hx[src[i] & 0x0Fu];
    }
    return dst;
}

static u32 fwf_parse_ipv4(const char *s, u32 *out_ip_nbo) {
    u32 ip = 0u;
    const char *p = s;
    for (u32 part = 0u; part < 4u; part++) {
        u32 v = 0u, digs = 0u;
        while (*p >= '0' && *p <= '9') {
            v = v * 10u + (u32)(*p - '0');
            if (v > 255u) return 0u;
            p++;
            digs++;
        }
        if (digs == 0u) return 0u;
        ip |= (v << (part * 8u));
        if (part < 3u) {
            if (*p != '.') return 0u;
            p++;
        }
    }
    if (*p != 0) return 0u;
    *out_ip_nbo = ip;
    return 1u;
}

static u32 fwf_streq(const char *a, const char *b) {
    while (*a != 0 && *b != 0) {
        if (*a++ != *b++) return 0u;
    }
    return (*a == 0 && *b == 0) ? 1u : 0u;
}

/* Returns: 1=ok, 2=https:// unsupported, 0=invalid */
static u32 fwf_parse_server(const char *srv, char *host_out, u32 host_cap, u16 *port_out) {
    const char *p = srv;
    if (!p || *p == 0) p = k_om_host;
    if ((p[0] == 'h' || p[0] == 'H') && (p[1] == 't' || p[1] == 'T') &&
        (p[2] == 't' || p[2] == 'T') && (p[3] == 'p' || p[3] == 'P')) {
        if ((p[4] == 's' || p[4] == 'S') && p[5] == ':' && p[6] == '/' && p[7] == '/') {
            return 2u;
        }
        if (p[4] == ':' && p[5] == '/' && p[6] == '/') {
            p += 7u;
        }
    }
    u32 n = 0u;
    while (p[n] != 0 && p[n] != ':' && p[n] != '/') {
        if (n + 1u < host_cap) host_out[n] = p[n];
        n++;
    }
    if (n == 0u || n + 1u >= host_cap) return 0u;
    host_out[n] = 0;

    u32 port = 80u;
    if (p[n] == ':') {
        const char *q = p + n + 1u;
        u32 digs = 0u;
        port = 0u;
        while (*q >= '0' && *q <= '9') {
            port = port * 10u + (u32)(*q - '0');
            if (port > 65535u) return 0u;
            q++;
            digs++;
        }
        if (digs == 0u || port == 0u) return 0u;
    }
    *port_out = (u16)port;
    return 1u;
}

static void wrt_fwfetch_restore_dns(void) {
    if (g_fwf_dns_saved) {
        u32 restore = (g_wifi_om_ip != 0u) ? g_wifi_om_ip : g_fwf_saved_dns_ip;
        g_wifi_net.dns_xid++;
        g_wifi_net.dns_result = restore;
        g_wifi_net.dns_status = (restore != 0u) ? 2u : 0u;
        g_fwf_dns_saved = 0u;
    }
}

static void wrt_fwfetch_close_sock(void) {
    if (g_fwf_sock < TCPSOCK_MAX) {
        u8 st = g_wifi_net.socks[g_fwf_sock].state;
        if (st == TCP_ST_ESTABLISHED || st == TCP_ST_CLOSE_WAIT) {
            u32 elen = mc_tcp_close(&g_wifi_net, g_fwf_sock, g_wifi_eth_tx);
            if (elen > 0u) wrt_wrap_and_tx(g_wifi_eth_tx, elen);
        }
        g_wifi_net.socks[g_fwf_sock].state = TCP_ST_CLOSED;
        g_fwf_sock = 0xFFu;
    }
}

static void wrt_fwfetch_fail(u32 now_ms, const char *err) {
    wrt_fwfetch_restore_dns();
    wrt_fwfetch_close_sock();
    g_fwf_st          = FWF_IDLE;
    g_fwf_flush_pend  = 0u;
    g_fwf_ack_pend    = 0u;
    g_fwf_ovf_len     = 0u;
    g_fwf_ovf_chunked = 0u;
    g_fwf_path[0]     = '\0';
    void (*fn)(const FwFetchJob *, u32, const char *) =
        (void (*)(const FwFetchJob *, u32, const char *))mc_weak_ptr(mc_fwstore_record_fail);
    if (fn) fn(&g_fwf_job, mc_udivmod32(now_ms, 1000u, 0), err);
}

static void wrt_fwfetch_miss(u32 now_ms) {
    wrt_fwfetch_restore_dns();
    wrt_fwfetch_close_sock();
    g_fwf_st          = FWF_IDLE;
    g_fwf_flush_pend  = 0u;
    g_fwf_ack_pend    = 0u;
    g_fwf_ovf_len     = 0u;
    g_fwf_ovf_chunked = 0u;
    g_fwf_path[0]     = '\0';
    void (*fn)(const FwFetchJob *, u32) =
        (void (*)(const FwFetchJob *, u32))mc_weak_ptr(mc_fwstore_record_miss);
    if (fn) fn(&g_fwf_job, mc_udivmod32(now_ms, 1000u, 0));
}

static u32 wrt_fwfetch_ble_busy(void) {
    u32 (*fn)(void) = (u32 (*)(void))mc_weak_ptr(hal_ble_is_connected);
    return (fn && fn() != 0u) ? 1u : 0u;
}

static u32 wrt_fwfetch_sector_is_blank(const FlashOps *fl, u32 addr) {
    if (!fl->read) return 0u;
    u8 chk[128];
    for (u32 off = 0u; off < 4096u; off += sizeof(chk)) {
        if (fl->read(fl->ctx, addr + off, chk, sizeof(chk)) != MC_FL_OK) return 0u;
        for (u32 i = 0u; i < sizeof(chk); i++) {
            if (chk[i] != 0xFFu) return 0u;
        }
    }
    return 1u;
}

static void wrt_fwfetch_ble_yield(void) {
    void (*bp)(u32) = (void (*)(u32))mc_weak_ptr((void *)hal_ble_poll);
    if (bp) bp(wrt_now_ms(0u));
}

static u32 wrt_fwfetch_flush_sector(u32 is_final) {
    g_fwf_flush_pend  = 0u;
    g_fwf_flush_final = 0u;
    g_fwf_ack_pend    = 0u;
    if (g_fwf_sec_used == 0u) return 1u;
    const FlashOps *fl = (const FlashOps *)mc_weak_ptr((void *)&g_esp_flash_ops);
    if (!fl || !fl->erase || !fl->write) return 0u;
    if (g_fwf_flash_written + 4096u > g_fwf_job.slot_cap) return 0u;

    u32 addr = g_fwf_job.flash_addr + g_fwf_flash_written;
    u32 wlen = g_fwf_sec_used;
    if (is_final && wlen < 4096u) {
        u32 pad = (wlen + 3u) & ~3u;
        for (u32 i = wlen; i < pad; i++) g_fwf_sec[i] = 0xFFu;
        wlen = pad;
    }

    void (*wdt)(void) = (void (*)(void))mc_weak_ptr(hal_wdt_feed);
    if (wdt) wdt();
    extern u32 g_c6_ble_up __attribute__((weak));
    const u32 *ble_run = (const u32 *)mc_weak_ptr(&g_s3_ble_running);
    const u32 *c6_run  = (const u32 *)mc_weak_ptr(&g_c6_ble_up);
    u32 ble_yield = (wrt_fwfetch_ble_busy() ||
                     (ble_run && *ble_run != 0u) ||
                     (c6_run  && *c6_run  != 0u)) ? 1u : 0u;
    if (!wrt_fwfetch_sector_is_blank(fl, addr)) {
        if (ble_yield) wrt_fwfetch_ble_yield();
        if (fl->erase(fl->ctx, addr, 4096u) != MC_FL_OK) return 0u;
        if (wdt) wdt();
    }
    if (ble_yield) wrt_fwfetch_ble_yield();
    if (fl->write(fl->ctx, addr, g_fwf_sec, wlen) != MC_FL_OK) return 0u;
    if (wdt) wdt();
    if (ble_yield) wrt_fwfetch_ble_yield();

    g_fwf_flash_written += 4096u;
    g_fwf_sec_used = 0u;
    return 1u;
}

static void wrt_fwfetch_finish_ok(u32 now_ms) {
    if (!wrt_fwfetch_flush_sector(1u)) {
        wrt_fwfetch_fail(now_ms, "flash");
        return;
    }
    u32 total_len = (g_fwf_content_len != 0u) ? g_fwf_content_len : g_fwf_body_rx;
    wrt_fwfetch_restore_dns();
    wrt_fwfetch_close_sock();
    g_fwf_st          = FWF_IDLE;
    g_fwf_flush_pend  = 0u;
    g_fwf_ack_pend    = 0u;
    g_fwf_ovf_len     = 0u;
    g_fwf_ovf_chunked = 0u;
    g_fwf_path[0]     = '\0';
    u32 (*fn)(const FwFetchJob *, u32, u32) =
        (u32 (*)(const FwFetchJob *, u32, u32))mc_weak_ptr(mc_fwstore_complete_fetch);
    if (fn) fn(&g_fwf_job, total_len, mc_udivmod32(now_ms, 1000u, 0));
}

static void wrt_fwfetch_stash_ovf(const u8 *data, u32 len, u8 is_chunked, u32 now_ms) {
    if (len == 0u) return;
    u32 cur  = g_fwf_ovf_len;
    u32 room = (u32)sizeof(g_fwf_ovf) - cur;
    if (len > room) {
        wrt_fwfetch_fail(now_ms, "ovf");
        return;
    }
    memcpy(g_fwf_ovf + cur, data, len);
    g_fwf_ovf_len     = (u16)(cur + len);
    g_fwf_ovf_chunked = is_chunked;
}

static void wrt_fwfetch_feed_raw(const u8 *data, u32 len, u32 now_ms) {
    if (g_fwf_st != FWF_RX) return;
    if (g_fwf_flush_pend) {
        wrt_fwfetch_stash_ovf(data, len, 0u, now_ms);
        return;
    }
    if (!g_fwf_chunked && !g_fwf_eof_body) {
        u32 remain = g_fwf_content_len - g_fwf_body_rx;
        if (len > remain) len = remain;
    }
    if (g_fwf_body_rx + len > g_fwf_job.slot_cap) {
        wrt_fwfetch_fail(now_ms, "len");
        return;
    }
    while (len > 0u) {
        u32 space = 4096u - g_fwf_sec_used;
        u32 take  = (len < space) ? len : space;
        memcpy(g_fwf_sec + g_fwf_sec_used, data, take);
        g_fwf_sec_used += take;
        g_fwf_body_rx  += take;
        data           += take;
        len            -= take;
        if (g_fwf_sec_used == 4096u) {
            if (wrt_fwfetch_ble_busy()) {
                /* Defer flash erase/write across sector boundary even when len != 0u while BLE is up */
                if (len > 0u && !g_fwf_chunked) wrt_fwfetch_stash_ovf(data, len, 0u, now_ms);
                g_fwf_flush_pend  = 1u;
                g_fwf_flush_final = 0u;
                g_fwf_flush_ts    = now_ms;
                g_fwf_ack_pend    = 1u;
                return;
            }
            if (!wrt_fwfetch_flush_sector(0u)) {
                wrt_fwfetch_fail(now_ms, "flash");
                return;
            }
        }
    }
    if (!g_fwf_chunked && !g_fwf_eof_body && g_fwf_body_rx >= g_fwf_content_len) {
        if (wrt_fwfetch_ble_busy() && g_fwf_sec_used > 0u) {
            g_fwf_flush_pend  = 1u;
            g_fwf_flush_final = 1u;
            g_fwf_flush_ts    = now_ms;
            g_fwf_ack_pend    = 1u;
            return;
        }
        wrt_fwfetch_finish_ok(now_ms);
    }
}

static void wrt_fwfetch_feed_chunked(const u8 *data, u32 len, u32 now_ms) {
    if (g_fwf_st != FWF_RX) return;
    if (g_fwf_flush_pend) {
        wrt_fwfetch_stash_ovf(data, len, 1u, now_ms);
        return;
    }
    while (len > 0u && g_fwf_st == FWF_RX && g_fwf_chk_st != 5u) {
        if (g_fwf_chk_st == 0u) {
            u8 c = *data++; len--;
            if (c == (u8)'\r') { g_fwf_chk_st = 1u; continue; }
            if (c == (u8)'\n') {
                if (g_fwf_chk_rem == 0u) { g_fwf_chk_st = 5u; break; }
                g_fwf_chk_st = 2u;
                continue;
            }
            if (c == (u8)';') { g_fwf_chk_st = 1u; continue; }
            u32 d = 16u;
            if (c >= (u8)'0' && c <= (u8)'9') d = (u32)(c - (u8)'0');
            else if (c >= (u8)'a' && c <= (u8)'f') d = (u32)(c - (u8)'a') + 10u;
            else if (c >= (u8)'A' && c <= (u8)'F') d = (u32)(c - (u8)'A') + 10u;
            if (d < 16u) g_fwf_chk_rem = (g_fwf_chk_rem << 4) | d;
        } else if (g_fwf_chk_st == 1u) {
            u8 c = *data++; len--;
            if (c == (u8)'\n') {
                if (g_fwf_chk_rem == 0u) { g_fwf_chk_st = 5u; break; }
                g_fwf_chk_st = 2u;
            }
        } else if (g_fwf_chk_st == 2u) {
            u32 take = (len < g_fwf_chk_rem) ? len : g_fwf_chk_rem;
            u32 sec_rem = 4096u - g_fwf_sec_used;
            if (wrt_fwfetch_ble_busy() && sec_rem > 0u && take > sec_rem) take = sec_rem;
            wrt_fwfetch_feed_raw(data, take, now_ms);
            data          += take;
            len           -= take;
            g_fwf_chk_rem -= take;
            if (g_fwf_chk_rem == 0u) g_fwf_chk_st = 3u;
            if (g_fwf_flush_pend) {
                wrt_fwfetch_stash_ovf(data, len, 1u, now_ms);
                return;
            }
        } else if (g_fwf_chk_st == 3u) {
            u8 c = *data++; len--;
            if (c == (u8)'\n') { g_fwf_chk_rem = 0u; g_fwf_chk_st = 0u; }
            else if (c == (u8)'\r') { g_fwf_chk_st = 4u; }
        } else if (g_fwf_chk_st == 4u) {
            u8 c = *data++; len--;
            if (c == (u8)'\n') { g_fwf_chk_rem = 0u; g_fwf_chk_st = 0u; }
        }
    }
    if (g_fwf_st == FWF_RX && g_fwf_chk_st == 5u) {
        if (g_fwf_body_rx == 0u) {
            wrt_fwfetch_fail(now_ms, "len");
            return;
        }
        wrt_fwfetch_finish_ok(now_ms);
    }
}

static void wrt_fwfetch_feed_body(const u8 *data, u32 len, u32 now_ms) {
    if (g_fwf_chunked) wrt_fwfetch_feed_chunked(data, len, now_ms);
    else               wrt_fwfetch_feed_raw(data, len, now_ms);
}

static u32 fwf_hdr_line_eq_ci(const u8 *hdr, u32 pos, u32 hlen, const char *key_lower, u32 klen) {
    if (pos + klen > hlen) return 0u;
    for (u32 k = 0u; k < klen; k++) {
        u8 c = hdr[pos + k];
        if (c >= (u8)'A' && c <= (u8)'Z') c = (u8)(c + 32u);
        if (c != (u8)key_lower[k]) return 0u;
    }
    return 1u;
}

static u32 fwf_parse_http_hdr(const u8 *hdr, u32 hlen, u32 *status_out, u32 *clen_out,
                              u32 *has_clen_out, u32 *chunked_out,
                              char *loc_out, u32 loc_cap) {
    /* Status line: "HTTP/1.x NNN ..." */
    u32 i = 0u;
    while (i < hlen && hdr[i] != (u8)' ' && hdr[i] != (u8)'\r') i++;
    if (i >= hlen || hdr[i] != (u8)' ') return 0u;
    while (i < hlen && hdr[i] == (u8)' ') i++;
    u32 st = 0u, sd = 0u;
    while (i < hlen && hdr[i] >= (u8)'0' && hdr[i] <= (u8)'9') {
        st = st * 10u + (u32)(hdr[i] - (u8)'0');
        i++; sd++;
    }
    if (sd != 3u) return 0u;
    *status_out   = st;
    *clen_out     = 0u;
    *has_clen_out = 0u;
    *chunked_out  = 0u;
    if (loc_out && loc_cap > 0u) loc_out[0] = '\0';

    while (i < hlen) {
        while (i < hlen && hdr[i] != (u8)'\n') i++;
        if (i < hlen) i++;
        if (fwf_hdr_line_eq_ci(hdr, i, hlen, "content-length:", 15u)) {
            u32 j = i + 15u;
            while (j < hlen && (hdr[j] == (u8)' ' || hdr[j] == (u8)'\t')) j++;
            u32 cl = 0u, cd = 0u;
            while (j < hlen && hdr[j] >= (u8)'0' && hdr[j] <= (u8)'9') {
                cl = cl * 10u + (u32)(hdr[j] - (u8)'0');
                j++; cd++;
            }
            if (cd > 0u) { *clen_out = cl; *has_clen_out = 1u; }
        } else if (fwf_hdr_line_eq_ci(hdr, i, hlen, "transfer-encoding:", 18u)) {
            u32 j = i + 18u;
            while (j < hlen && hdr[j] != (u8)'\r' && hdr[j] != (u8)'\n') {
                if (fwf_hdr_line_eq_ci(hdr, j, hlen, "chunked", 7u)) {
                    *chunked_out = 1u;
                    break;
                }
                j++;
            }
        } else if (loc_out && loc_cap > 1u && fwf_hdr_line_eq_ci(hdr, i, hlen, "location:", 9u)) {
            u32 j = i + 9u;
            while (j < hlen && (hdr[j] == (u8)' ' || hdr[j] == (u8)'\t')) j++;
            u32 lp = 0u;
            while (j < hlen && hdr[j] != (u8)'\r' && hdr[j] != (u8)'\n' && lp + 1u < loc_cap) {
                loc_out[lp++] = (char)hdr[j++];
            }
            loc_out[lp] = '\0';
        }
    }
    return 1u;
}

static void wrt_fwfetch_start_target(u32 now_ms) {
    g_fwf_sock        = 0xFFu;
    g_fwf_hdr_done    = 0u;
    g_fwf_hdr_len     = 0u;
    g_fwf_chunked     = 0u;
    g_fwf_eof_body    = 0u;
    g_fwf_chk_st      = 0u;
    g_fwf_chk_rem     = 0u;
    g_fwf_flush_pend  = 0u;
    g_fwf_ack_pend    = 0u;
    g_fwf_ovf_len     = 0u;
    g_fwf_ovf_chunked = 0u;
    g_fwf_dns_tries   = 0u;
    g_fwf_ts_ms       = now_ms;
    g_fwf_tx_ms       = now_ms - 5000u;

    u32 ip = 0u;
    if (fwf_parse_ipv4(g_fwf_host, &ip)) {
        g_fwf_ip = ip;
        if (g_wifi_net.mask != 0u &&
            (ip & g_wifi_net.mask) == (g_wifi_net.ip & g_wifi_net.mask) &&
            !mc_net_arp_lookup(&g_wifi_net, ip)) {
            g_fwf_st = FWF_ARP;
        } else {
            g_fwf_st = FWF_CONNECT;
        }
        return;
    }

    if (fwf_streq(g_fwf_host, k_om_host)) {
        u32 om = wrt_om_ip();
        if (om != 0u) {
            g_fwf_ip = om;
            g_fwf_st = FWF_CONNECT;
            return;
        }
    }

    if (!g_fwf_dns_saved) {
        g_fwf_saved_dns_ip = wrt_om_ip();
        g_fwf_dns_saved    = 1u;
    }
    g_wifi_net.dns_status = 0u;
    g_wifi_net.dns_result = 0u;
    g_wifi_net.dns_xid++;
    g_fwf_st = FWF_DNS;
}

static void wrt_fwfetch_handle_redirect(const char *loc, u32 now_ms) {
    if (!loc || loc[0] == '\0' || g_fwf_redirects >= 3u) {
        wrt_fwfetch_fail(now_ms, "redir");
        return;
    }
    g_fwf_redirects++;
    wrt_fwfetch_close_sock();

    if (loc[0] == '/') {
        u32 n = 0u;
        while (loc[n] != '\0' && n + 1u < sizeof(g_fwf_path)) {
            g_fwf_path[n] = loc[n];
            n++;
        }
        g_fwf_path[n] = '\0';
        wrt_fwfetch_start_target(now_ms);
        return;
    }

    u32 prc = fwf_parse_server(loc, g_fwf_host, sizeof(g_fwf_host), &g_fwf_port);
    if (prc == 2u) {
        wrt_fwfetch_fail(now_ms, "https");
        return;
    }
    if (prc != 1u) {
        wrt_fwfetch_fail(now_ms, "redir");
        return;
    }
    {
        /* A server on the internet has no business sending us to a device in the home network */
        u32 to = 0u;
        u32 local_to = (fwf_parse_ipv4(g_fwf_host, &to) && g_wifi_net.mask != 0u &&
                        (to & g_wifi_net.mask) == (g_wifi_net.ip & g_wifi_net.mask)) ? 1u : 0u;
        /* g_fwf_ip is still the server that sent this answer, whatever its name was */
        u32 local_from = ((g_fwf_ip & g_wifi_net.mask) == (g_wifi_net.ip & g_wifi_net.mask)) ? 1u : 0u;
        if (local_to && !local_from) {
            wrt_fwfetch_fail(now_ms, "redir");
            return;
        }
    }
    /* Extract path portion after http://host[:port] */
    const char *p = loc;
    if ((p[0] == 'h' || p[0] == 'H') && p[4] == ':' && p[5] == '/' && p[6] == '/') p += 7u;
    while (*p != '\0' && *p != '/') p++;
    if (*p == '/') {
        u32 n = 0u;
        while (p[n] != '\0' && n + 1u < sizeof(g_fwf_path)) {
            g_fwf_path[n] = p[n];
            n++;
        }
        g_fwf_path[n] = '\0';
    } else {
        g_fwf_path[0] = '/';
        g_fwf_path[1] = '\0';
    }
    wrt_fwfetch_start_target(now_ms);
}

/* Pace TCP receive window to remaining space in the 4 KB sector buffer so the peer
 * never sends segments past the sector boundary while SPI NOR flash erase/write stalls CPU. */
static void wrt_fwfetch_sync_wnd(void) {
    if (g_fwf_sock >= TCPSOCK_MAX) return;
    u16 wnd = 4096u;
    if (g_fwf_hdr_done && g_fwf_sec_used < 4096u) {
        wnd = (u16)(4096u - g_fwf_sec_used);
        if (g_fwf_chunked && wnd < 16u) wnd = 16u;
    }
    g_wifi_net.socks[g_fwf_sock].rcv_wnd = wnd;
}

static void wrt_fwfetch_rx(const u8 *data, u32 len, u32 now_ms) {
    if (g_fwf_st != FWF_RX) return;
    g_fwf_ts_ms = now_ms;

    if (g_fwf_hdr_done) {
        wrt_fwfetch_feed_body(data, len, now_ms);
        return;
    }

    for (u32 i = 0u; i < len; i++) {
        if (g_fwf_hdr_len >= (u16)sizeof(g_fwf_hdr)) {
            wrt_fwfetch_fail(now_ms, "hdr");
            return;
        }
        g_fwf_hdr[g_fwf_hdr_len++] = data[i];
        u32 n = g_fwf_hdr_len;
        if (n >= 4u &&
            g_fwf_hdr[n - 4u] == (u8)'\r' && g_fwf_hdr[n - 3u] == (u8)'\n' &&
            g_fwf_hdr[n - 2u] == (u8)'\r' && g_fwf_hdr[n - 1u] == (u8)'\n') {
            u32 status = 0u, clen = 0u, has_clen = 0u, chunked = 0u;
            char loc[224];
            if (!fwf_parse_http_hdr(g_fwf_hdr, n, &status, &clen, &has_clen, &chunked, loc, sizeof(loc))) {
                wrt_fwfetch_fail(now_ms, "hdr");
                return;
            }
            if (status == 404u) {
                wrt_fwfetch_miss(now_ms);
                return;
            }
            if (status == 301u || status == 302u || status == 307u || status == 308u) {
                wrt_fwfetch_handle_redirect(loc, now_ms);
                return;
            }
            if (status != 200u) {
                char hbuf[16];
                hbuf[0] = 'h'; hbuf[1] = 't'; hbuf[2] = 't'; hbuf[3] = 'p'; hbuf[4] = ' ';
                u8 *hp = fwf_put_u32((u8 *)(hbuf + 5), status);
                *hp = '\0';
                wrt_fwfetch_fail(now_ms, hbuf);
                return;
            }
            if (has_clen && (clen == 0u || clen > g_fwf_job.slot_cap)) {
                wrt_fwfetch_fail(now_ms, "len");
                return;
            }
            /* Hand off the scratch buffer to the body, even if its
             * first bytes follow the header in this same TCP segment. */
            g_fwf_req_len       = 0u;
            g_fwf_hdr_done      = 1u;
            g_fwf_chunked       = chunked ? 1u : 0u;
            g_fwf_eof_body      = (!chunked && !has_clen) ? 1u : 0u;
            g_fwf_chk_st        = 0u;
            g_fwf_chk_rem       = 0u;
            g_fwf_content_len   = has_clen ? clen : 0u;
            g_fwf_body_rx       = 0u;
            g_fwf_flash_written = 0u;
            g_fwf_sec_used      = 0u;
            if (i + 1u < len) {
                wrt_fwfetch_feed_body(data + i + 1u, len - (i + 1u), now_ms);
            }
            return;
        }
    }
}

static void wrt_fwfetch_closed(u32 now_ms) {
    if (g_fwf_st != FWF_RX && g_fwf_st != FWF_CONNECT) return;
    if (g_fwf_st == FWF_RX && g_fwf_hdr_done &&
        ((g_fwf_eof_body && g_fwf_body_rx > 0u) ||
         (g_fwf_chunked && g_fwf_chk_st == 5u && g_fwf_body_rx > 0u) ||
         (!g_fwf_eof_body && !g_fwf_chunked && g_fwf_body_rx >= g_fwf_content_len))) {
        wrt_fwfetch_finish_ok(now_ms);
    } else {
        wrt_fwfetch_fail(now_ms, "eof");
    }
}

static u32 wrt_fwfetch_begin_job(u32 now_ms) {
#if !defined(ROLE_COMPANION)
    wrt_mct_dns_abort();
#endif
    if (g_tf_dns_saved) wrt_tf_fail();
    u32 prc = fwf_parse_server(g_fwf_job.server, g_fwf_host, sizeof(g_fwf_host), &g_fwf_port);
    if (prc == 2u) {
        wrt_fwfetch_fail(now_ms, "https");
        return 0u;
    }
    if (prc != 1u) {
        wrt_fwfetch_fail(now_ms, "srv");
        return 0u;
    }
    g_fwf_redirects = 0u;
    g_fwf_dns_saved = 0u;
    g_fwf_path[0]   = '\0';
    g_fwf_begin_ms  = now_ms;
    wrt_fwfetch_start_target(now_ms);
    return 1u;
}

u32 mc_wifi_rt_fwfetch_progress(u32 *out_done, u32 *out_total) {
    if (out_done)  *out_done  = g_fwf_body_rx;
    if (out_total) *out_total = g_fwf_content_len;
    if (g_fwf_st == FWF_IDLE) return 0u;
    if (g_fwf_st == FWF_RX && g_fwf_hdr_done) return 2u;
    return 1u;
}

u32 mc_wifi_rt_is_connecting(void) {
    return (g_wifi_active != 0u && g_wifi_mac.mode == WIFI_MODE_STA && mc_wifi_rt_get_ip() == 0u) ? 1u : 0u;
}

u32 mc_wifi_rt_start_tcp_ota(u32 now_ms) {
    u32 ip = mc_wifi_rt_get_ip();
    if (ip == 0u) return 0u;
    wrt_ensure_comp_listen();
    g_wifi_tcp_ota_until = (now_ms + 900000u) | 1u;
    (void)wrt_ps_wake(now_ms, 0u);
    return ip;
}

static u32 wrt_fwfetch_poll(u32 now_ms) {
    /* Sync store online state once per second (wait for initial DNS on default host) */
    void (*sync_fn)(u32, const char *, u32) =
        (void (*)(u32, const char *, u32))mc_weak_ptr(mc_fwstore_sync);
    if (sync_fn && (g_fwf_sync_ms == 0u || (u32)(now_ms - g_fwf_sync_ms) >= 1000u)) {
        const char *(*srv_fn)(void) = (const char *(*)(void))mc_weak_ptr(mc_cli_fw_server_str);
        const char *s = srv_fn ? srv_fn() : 0;
        const char *srv = (s && s[0] != 0) ? s : k_om_host;
        char thost[64];
        u16 tport = 80u;
        u32 tip = 0u;
        u32 ready = 1u;
        if (fwf_parse_server(srv, thost, sizeof(thost), &tport) == 1u &&
            !fwf_parse_ipv4(thost, &tip) && fwf_streq(thost, k_om_host)) {
            ready = (wrt_om_ip() != 0u || g_wifi_dns_tries >= 4u) ? 1u : 0u;
        }
        if (ready) {
            g_fwf_sync_ms = now_ms ? now_ms : 1u;
            sync_fn(1u, srv, mc_udivmod32(now_ms, 1000u, 0));
        }
    }

    if (g_fwf_st == FWF_IDLE) {
        u32 (*take_fn)(FwFetchJob *) =
            (u32 (*)(FwFetchJob *))mc_weak_ptr(mc_fwstore_take_pending_fetch);
        if (!take_fn || !take_fn(&g_fwf_job)) return 0u;
        if (!wrt_fwfetch_begin_job(now_ms)) return 0u;
    }

    /* Each step has its own timeout, but a server sending one byte at a time passes them all */
    if ((u32)(now_ms - g_fwf_begin_ms) >= FWF_TOTAL_MS) {
        wrt_fwfetch_fail(now_ms, "slow");
        return 0u;
    }

    if (g_fwf_st == FWF_DNS) {
        if ((u32)(now_ms - g_fwf_ts_ms) >= 10000u) {
            wrt_fwfetch_fail(now_ms, "dns");
            return 0u;
        }
        if (g_wifi_net.dns_status == 2u && g_wifi_net.dns_result != 0u) {
            g_fwf_ip = g_wifi_net.dns_result;
            wrt_fwfetch_restore_dns();
            g_fwf_ts_ms = now_ms;
            if (g_wifi_net.mask != 0u &&
                (g_fwf_ip & g_wifi_net.mask) == (g_wifi_net.ip & g_wifi_net.mask) &&
                !mc_net_arp_lookup(&g_wifi_net, g_fwf_ip)) {
                g_fwf_st = FWF_ARP;
                g_fwf_tx_ms = now_ms - 5000u;
            } else {
                g_fwf_st = FWF_CONNECT;
            }
        } else {
            if (g_wifi_net.dns_status == 3u) {
                /* DNS server returned RCODE error -> rotate to next resolver or fast-fail */
                g_wifi_net.dns_status = 0u;
                if (g_fwf_dns_tries >= 4u) {
                    wrt_fwfetch_fail(now_ms, "dns");
                    return 0u;
                }
                g_fwf_tx_ms = now_ms - 1500u;
            }
            if ((u32)(now_ms - g_fwf_tx_ms) >= 1500u) {
                g_fwf_tx_ms = now_ms;
                u32 dns_ip = wrt_pick_dns_ip(g_fwf_dns_tries);
                if (g_wifi_net.mask != 0u && dns_ip != g_wifi_net.gw &&
                    (dns_ip & g_wifi_net.mask) == (g_wifi_net.ip & g_wifi_net.mask) &&
                    !mc_net_arp_lookup(&g_wifi_net, dns_ip)) {
                    u32 alen = mc_net_build_arp_req(&g_wifi_net, dns_ip, g_wifi_eth_tx);
                    wrt_wrap_and_tx(g_wifi_eth_tx, alen);
                } else {
                    g_fwf_dns_tries++;
                    u32 hlen = 0u;
                    while (g_fwf_host[hlen] != 0) hlen++;
                    u32 elen = mc_net_build_dns_to(&g_wifi_net, dns_ip, (const u8 *)g_fwf_host, hlen, g_wifi_eth_tx);
                    wrt_wrap_and_tx(g_wifi_eth_tx, elen);
                }
            }
            return 1u;
        }
    }

    if (g_fwf_st == FWF_ARP) {
        if (mc_net_arp_lookup(&g_wifi_net, g_fwf_ip)) {
            g_fwf_st    = FWF_CONNECT;
            g_fwf_ts_ms = now_ms;
        } else {
            if ((u32)(now_ms - g_fwf_ts_ms) >= 5000u) {
                wrt_fwfetch_fail(now_ms, "arp");
                return 0u;
            }
            if ((u32)(now_ms - g_fwf_tx_ms) >= 500u) {
                g_fwf_tx_ms = now_ms;
                u32 elen = mc_net_build_arp_req(&g_wifi_net, g_fwf_ip, g_wifi_eth_tx);
                wrt_wrap_and_tx(g_wifi_eth_tx, elen);
            }
            return 1u;
        }
    }

    if (g_fwf_st == FWF_CONNECT) {
        if (g_fwf_sock == 0xFFu) {
            u32 elen = 0u;
            i32 sk = mc_tcp_connect(&g_wifi_net, g_fwf_ip, g_fwf_port,
                                    TCP_ROLE_FWSTREAM, g_wifi_eth_tx, &elen);
            if (sk < 0) {
                wrt_fwfetch_fail(now_ms, "sock");
                return 0u;
            }
            g_fwf_sock  = (u8)sk;
            g_fwf_ts_ms = now_ms;
            g_fwf_tx_ms = now_ms;
            if (elen > 0u) wrt_wrap_and_tx(g_wifi_eth_tx, elen);
            return 1u;
        }
        if ((u32)(now_ms - g_fwf_ts_ms) >= 10000u) {
            wrt_fwfetch_fail(now_ms, "conn");
            return 0u;
        }
        u8 tst = g_wifi_net.socks[g_fwf_sock].state;
        if (tst == TCP_ST_CLOSED) {
            wrt_fwfetch_fail(now_ms, "rst");
            return 0u;
        }
        if (tst != TCP_ST_ESTABLISHED) {
            if ((u32)(now_ms - g_fwf_tx_ms) >= 1500u) {
                g_fwf_tx_ms = now_ms;
                u32 elen = mc_tcp_resend_syn(&g_wifi_net, g_fwf_sock, g_wifi_eth_tx);
                if (elen > 0u) {
                    wrt_wrap_and_tx(g_wifi_eth_tx, elen);
                    return 1u;
                }
            }
            return 0u;
        }

        /* Build HTTP/1.1 GET (redirect path or /fw/next/<board>/<role>/<sha8>?...&full=1&max=...) */
        u8 *p = g_wifi_app_tx;
        if (g_fwf_path[0] != '\0') {
            p = fwf_put_str(p, "GET ");
            p = fwf_put_str(p, g_fwf_path);
        } else {
            const char *(*bname_fn)(u8) = (const char *(*)(u8))mc_weak_ptr(mc_fwshare_board_name);
            const char *(*rname_fn)(u8) = (const char *(*)(u8))mc_weak_ptr(mc_fwshare_role_name);
            const char *(*cname_fn)(u8) = (const char *(*)(u8))mc_weak_ptr(mc_fwshare_channel_name);
            if (!bname_fn || !rname_fn || !cname_fn) {
                wrt_fwfetch_fail(now_ms, "sym");
                return 0u;
            }
            p = fwf_put_str(p, "GET /fw/next/");
            p = fwf_put_str(p, bname_fn(g_fwf_job.query.board));
            *p++ = (u8)'/';
            p = fwf_put_str(p, rname_fn(g_fwf_job.query.role));
            *p++ = (u8)'/';
            p = fwf_put_hex_lower(p, g_fwf_job.query.base_sha8, 8u);
            p = fwf_put_str(p, "?counter=");
            p = fwf_put_u32(p, g_fwf_job.query.counter);
            p = fwf_put_str(p, "&channel=");
            p = fwf_put_str(p, cname_fn(g_fwf_job.query.channel));
            u32 has_owner = 0u;
            for (u32 i = 0u; i < 8u; i++) {
                if (g_fwf_job.query.owner8[i] != 0u) { has_owner = 1u; break; }
            }
            if (has_owner) {
                p = fwf_put_str(p, "&owner=");
                p = fwf_put_hex_lower(p, g_fwf_job.query.owner8, 8u);
            }
            u32 max_bytes = g_fwf_job.slot_cap;
            if (g_fwf_job.query.max_file != 0u && g_fwf_job.query.max_file < max_bytes) {
                max_bytes = g_fwf_job.query.max_file;
            }
            p = fwf_put_str(p, "&full=1&max=");
            p = fwf_put_u32(p, max_bytes);
        }
        p = fwf_put_str(p, " HTTP/1.1\r\nHost: ");
        p = fwf_put_str(p, g_fwf_host);
        if (g_fwf_port != 80u) {
            *p++ = (u8)':';
            p = fwf_put_u32(p, g_fwf_port);
        }
        p = fwf_put_str(p, "\r\nUser-Agent: ommesh-fw\r\nConnection: close\r\n\r\n");

        u32 rlen = (u32)(p - g_wifi_app_tx);
        if (rlen > sizeof(g_fwf_req)) {
            wrt_fwfetch_fail(now_ms, "req");
            return 0u;
        }
        memcpy(g_fwf_req, g_wifi_app_tx, rlen);
        g_fwf_req_len = (u16)rlen;
        u32 elen = mc_tcp_send(&g_wifi_net, g_fwf_sock, g_fwf_req, rlen, g_wifi_eth_tx);
        g_fwf_st    = FWF_RX;
        g_fwf_ts_ms = now_ms;
        g_fwf_tx_ms = now_ms;
        if (elen > 0u) {
            wrt_wrap_and_tx(g_wifi_eth_tx, elen);
            return 1u;
        }
        return 0u;
    }

    if (g_fwf_st == FWF_RX) {
        /* Execute deferred sector flash flush once BLE yields Phase 0 (or max 80ms cap), then send held ACK */
        if (g_fwf_flush_pend) {
            const u32 *coex_ph = (const u32 *)mc_weak_ptr((void *)&g_s3_coex_phase);
            u32 in_p0 = (coex_ph && *coex_ph == 0u) ? 1u : 0u;
            if (!wrt_fwfetch_ble_busy() || in_p0 || (u32)(now_ms - g_fwf_flush_ts) >= 80u) {
                u32 is_fin = g_fwf_flush_final;
                g_fwf_flush_pend  = 0u;
                g_fwf_flush_final = 0u;
                g_fwf_ts_ms       = now_ms;
                if (is_fin) {
                    wrt_fwfetch_finish_ok(now_ms);
                    return 1u;
                }
                if (g_fwf_sec_used == 4096u) {
                    if (!wrt_fwfetch_flush_sector(0u)) {
                        wrt_fwfetch_fail(now_ms, "flash");
                        return 0u;
                    }
                }
                if (g_fwf_ovf_len > 0u) {
                    /* Drain in 128B stack slices (saves 1.4 KB stack on heltec-paper-companion).
                     * Sector buffer is freshly empty (0 < 4096) and ovf <= 1536, so normal feeding
                     * will not re-arm flush before EOF. */
                    u16 ovf_n  = g_fwf_ovf_len;
                    u8  is_chk = g_fwf_ovf_chunked;
                    u32 pos    = 0u;
                    g_fwf_ovf_len     = 0u;
                    g_fwf_ovf_chunked = 0u;
                    while (pos < ovf_n && g_fwf_st == FWF_RX) {
                        u8  slice[128];
                        u32 chunk = ovf_n - pos;
                        if (chunk > sizeof(slice)) chunk = sizeof(slice);
                        memcpy(slice, g_fwf_ovf + pos, chunk);
                        pos += chunk;
                        if (is_chk) wrt_fwfetch_feed_chunked(slice, chunk, now_ms);
                        else        wrt_fwfetch_feed_raw(slice, chunk, now_ms);
                    }
                }
                if (g_fwf_st == FWF_RX && !g_fwf_flush_pend && g_fwf_sock < TCPSOCK_MAX) {
                    g_fwf_ack_pend = 0u;
                    wrt_fwfetch_sync_wnd();
                    u32 alen = mc_tcp_send_ack(&g_wifi_net, g_fwf_sock, g_wifi_eth_tx);
                    if (alen > 0u) {
                        wrt_wrap_and_tx(g_wifi_eth_tx, alen);
                        return 1u;
                    }
                }
            }
            return 0u;
        }
        if ((u32)(now_ms - g_fwf_ts_ms) >= 30000u) {
            wrt_fwfetch_fail(now_ms, "timeout");
            return 0u;
        }
        if (g_fwf_sock < TCPSOCK_MAX) {
            TcpSock *sk = &g_wifi_net.socks[g_fwf_sock];
            if (sk->state == TCP_ST_CLOSED || sk->state == TCP_ST_CLOSE_WAIT) {
                wrt_fwfetch_closed(now_ms);
            } else if (sk->state == TCP_ST_ESTABLISHED &&
                       g_fwf_hdr_len == 0u && !g_fwf_hdr_done && g_fwf_req_len > 0u &&
                       sk->snd_una != sk->snd_nxt &&
                       (u32)(now_ms - g_fwf_tx_ms) >= 3000u) {
                g_fwf_tx_ms = now_ms;
                sk->snd_nxt = sk->snd_una;
                u32 elen = mc_tcp_send(&g_wifi_net, g_fwf_sock, g_fwf_req, g_fwf_req_len, g_wifi_eth_tx);
                if (elen > 0u) {
                    wrt_wrap_and_tx(g_wifi_eth_tx, elen);
                    return 1u;
                }
            }
        }
    }
    return 0u;
}

/* ============================================================================
 * IP-Loss & Link-Down Teardown + Stage 3 Cold HAL Re-Init (Preserves SSID/PWD/PMK)
 * ============================================================================ */
static void wrt_on_ip_lost(u32 now_ms) {
#if !defined(ROLE_COMPANION)
    wrt_mct_dns_abort();
    for (u32 bi = 0u; bi < MQTT_BROKER_MAX; bi++) {
        if (g_mqtt_brk[bi].st != 0u) wrt_mqtt_drop(bi, now_ms, 0u);
    }
#endif
    if (g_fwf_st != FWF_IDLE) {
        if (g_wifi_net.ip == 0u && g_fwf_sock < TCPSOCK_MAX) {
            g_wifi_net.socks[g_fwf_sock].state = TCP_ST_CLOSED;
            g_fwf_sock = 0xFFu;
        }
        wrt_fwfetch_fail(now_ms, "wifi");
    } else {
        u32 (*take_fn)(FwFetchJob *) =
            (u32 (*)(FwFetchJob *))mc_weak_ptr(mc_fwstore_take_pending_fetch);
        if (take_fn && take_fn(&g_fwf_job)) {
            void (*fail_fn)(const FwFetchJob *, u32, const char *) =
                (void (*)(const FwFetchJob *, u32, const char *))mc_weak_ptr(mc_fwstore_record_fail);
            if (fail_fn) fail_fn(&g_fwf_job, mc_udivmod32(now_ms, 1000u, 0), "wifi");
        }
    }
    if (wrt_tf_busy()) wrt_tf_fail();
    wrt_comp_reset();
    g_fwf_sync_ms  = 0u;
    void (*sync_fn)(u32, const char *, u32) =
        (void (*)(u32, const char *, u32))mc_weak_ptr(mc_fwstore_sync);
    if (sync_fn) sync_fn(0u, (const char *)0, mc_udivmod32(now_ms, 1000u, 0));
}

static void wrt_on_link_down(u32 now_ms, u32 clear_bssid) {
#if defined(ARCH_XTENSA)
    g_wifi_beacon_period_us = 0u;
    g_wifi_short_wait = 0u;
#endif
    /* Must NOT touch g_wifi_tx802 (may hold pending AUTH reply from mc_wifi_handle_rx). */
    g_wifi_net.ip             = 0u;
    g_wifi_net.dhcp_state     = (u8)DHCP_ST_DISCOVER;
    g_wifi_net.dhcp_ms        = 0u;
    g_wifi_net.dhcp_lease_sec = 0u;
    g_wifi_net.dhcp_bound_ms  = 0u;
    g_wifi_net.dhcp_renewing  = 0u;
    g_wifi_net.dhcp_bcast_flag = 0u;
    g_wifi_dhcp_tries         = 0u;
    g_wifi_bound_ms           = 0u;
    g_wifi_ka_probes          = 0u;
    g_wifi_unicast_rx_ms      = 0u;
    g_wifi_ps_asleep          = 0u;
    g_wifi_ps_wake_valid      = 0u;
    g_wifi_ps_pm0_pend        = 0u;
    g_wifi_ps_pm0_tries       = 0u;
    g_wifi_ps_pm0_ms          = 0u;
    g_wifi_tim_null_ms        = 0u;
    g_wifi_rate_up_pend       = 0u;
    if (clear_bssid) g_wifi_ofdm_fallback = 0u;
    wrt_apply_tx_rate(clear_bssid ? (u8)WIFI_TX_RATE_1M : wrt_basic_rate());
    memset(g_wifi_net.arp, 0, sizeof(g_wifi_net.arp));

    mc_wifi_reset_sta_keys(&g_wifi_mac);
    if (clear_bssid) {
        memset(g_wifi_mac.bssid, 0, 6u);
        void (*set_bssid)(const u8 *) = (void (*)(const u8 *))mc_weak_ptr(hal_wifi_set_bssid);
        if (set_bssid) set_bssid(NULL);
    }

    wrt_on_ip_lost(now_ms);
#if !defined(ROLE_COMPANION)
    for (u32 bi = 0u; bi < MQTT_BROKER_MAX; bi++) {
        g_mqtt_brk[bi].fails = 0u;
    }
#endif
    wrt_ensure_comp_listen();
}

#if MC_HAS_WIFI
static u32 wrt_reinit_backoff_ms(u32 cnt) {
    if (cnt == 0u) return 0u;
    if (cnt == 1u) return 30000u;
    if (cnt == 2u) return 60000u;
    return 120000u;
}
#endif

static void wrt_hard_reinit(u32 now_ms) {
    u8 wpa2 = (u8)(g_wifi_mac.flags & (u8)WIFI_FLG_WPA2);
    wrt_on_link_down(now_ms, 1u);
    g_wifi_reinit_ms = now_ms;
    g_wifi_reinit_cnt++;

    void (*deinit)(void)         = (void (*)(void))mc_weak_ptr(hal_wifi_deinit);
    i32  (*hw_init)(const u8 *)  = (i32 (*)(const u8 *))mc_weak_ptr(hal_wifi_init);
    void (*set_ch)(u32)          = (void (*)(u32))mc_weak_ptr(hal_wifi_set_channel);
    if (deinit) deinit();

    i32 rc = hw_init ? hw_init(g_wifi_mac.mac) : -1;
    if (rc != 0) {
        g_wifi_init_err    = rc;
        g_wifi_init_fails++;
        g_wifi_reinit_pend = 1u;
        return;
    }

    g_wifi_init_err     = 0;
    g_wifi_reinit_pend  = 0u;
    g_wifi_mac.flags    = wpa2;
    g_wifi_mac.state    = (u8)WIFI_ST_SCAN;
    g_wifi_mac.channel  = 1u;
    g_wifi_scan_ch      = 1u;
    g_wifi_scan_pass    = 0u;
    g_wifi_cand.valid    = 0u;
    memset(g_wifi_ban, 0, sizeof(g_wifi_ban));
    g_wifi_ofdm_fallback = 0u;
    g_wifi_rate_up_pend  = 0u;
    wrt_apply_tx_rate((u8)WIFI_TX_RATE_1M);
    g_wifi_scan_ms      = now_ms;
    g_wifi_state_ms     = now_ms;
    g_wifi_scan_rx_snap = g_wifi_rx_cnt;
    g_wifi_hs_tries     = 0u;
    g_wifi_rx_stalls    = 0u;
    g_wifi_rx_last_ms   = now_ms ? now_ms : 1u;
    if (set_ch) set_ch(1u);
    if (g_wifi_mac.ssid_len > 0u) {
        u32 plen = mc_wifi_build_mgmt(&g_wifi_mac, WLAN_SUB_PROBE_REQ, g_wifi_tx802);
        wrt_tx_raw(g_wifi_tx802, plen);
    }
}

static i32 wrt_process_rx_frame(u32 now_ms, u32 rx_len);

/* ============================================================================
 * Main Wi-Fi Runtime Poll Loop
 * ============================================================================ */
i32 mc_wifi_rt_poll(u32 now_ms) {
    if (!g_wifi_active) return 0;

    /* Clamp stale caller-cached timestamps after internal wrt_ps_wake() hal_millis() refresh */
    if (g_wifi_last_now_ms != 0u && (i32)(now_ms - g_wifi_last_now_ms) < 0) {
        now_ms = g_wifi_last_now_ms;
    } else if (now_ms != 0u) {
        g_wifi_last_now_ms = now_ms;
    }

    if (g_wifi_reinit_pend) {
        u32 retry_ms = (g_wifi_reinit_cnt <= 1u) ? 15000u
                     : ((g_wifi_reinit_cnt == 2u) ? 30000u : 60000u);
        if ((u32)(now_ms - g_wifi_reinit_ms) >= retry_ms) {
            wrt_hard_reinit(now_ms);
        }
        return 0;
    }

    /* 0. Modem-Sleep wake gate (Xtensa / targets providing hal_wifi_rf_sleep) */
    if (g_wifi_ps_asleep) {
        if (g_fwf_st != FWF_IDLE) {
            now_ms = wrt_ps_wake(now_ms, 0u);
        } else if (wrt_tf_busy()) {
            now_ms = wrt_ps_wake(now_ms, 0u);
        } else {
            u32 (*take_fn)(FwFetchJob *) =
                (u32 (*)(FwFetchJob *))mc_weak_ptr(mc_fwstore_take_pending_fetch);
            if (take_fn && take_fn(&g_fwf_job)) {
                wrt_fwfetch_begin_job(now_ms);
                now_ms = wrt_ps_wake(now_ms, 0u);
#if !defined(ROLE_COMPANION)
            } else if (wrt_mqtt_needs_wake(now_ms)) {
                now_ms = wrt_ps_wake(now_ms, 0u);
#endif
            } else if (g_wifi_net.dhcp_state == DHCP_ST_BOUND && g_wifi_net.sntp_epoch == 0u &&
                       g_wifi_node_ptr && (u32)(now_ms - g_wifi_dns_ms) >= 60000u) {
                now_ms = wrt_ps_wake(now_ms, 0u);
            } else if (g_wifi_net.dhcp_state == DHCP_ST_BOUND && g_wifi_unicast_rx_ms != 0u &&
                       (u32)(now_ms - g_wifi_unicast_rx_ms) >= 20000u) {
                now_ms = wrt_ps_wake(now_ms, 0u);
            } else {
                if ((u32)(now_ms - g_wifi_ps_ms) < 300u) return 0;
                now_ms = wrt_ps_wake(now_ms, 1u);
                goto rx_poll;
            }
        }
    }

    /* Poll TCP :5000 stop-and-wait TX retransmit & reap stuck TCP sockets whenever IP is up */
    if (mc_wifi_rt_get_ip() != 0u) {
        wrt_comp_rtx_poll(now_ms);
        wrt_comp_drain(now_ms);
        if (g_wifi_tcp_tick_ms == 0u || (u32)(now_ms - g_wifi_tcp_tick_ms) >= 1000u) {
            g_wifi_tcp_tick_ms = now_ms ? now_ms : 1u;
            u32 comp_idle = wrt_tcp_ota_open(now_ms) ? 900000u : 60000u;
            u32 http = g_wifi_app.ota_sock;
            u32 http_up = (http < TCPSOCK_MAX &&
                           g_wifi_net.socks[http].role == TCP_ROLE_HTTP_OTA &&
                           g_wifi_net.socks[http].state == TCP_ST_ESTABLISHED) ? 1u : 0u;
            u32 tlen = mc_tcp_tick(&g_wifi_net, now_ms, comp_idle, g_wifi_eth_tx);
            u32 cs = g_wifi_app.comp_listen_sock;
            if (cs < TCPSOCK_MAX && g_wifi_net.socks[cs].state == TCP_ST_LISTEN &&
                (g_wifi_comp_rx_len || g_comp_rtx_len
#if !defined(ROLE_REPEATER)
                 || g_comp_started
#endif
                )) wrt_comp_reset();
            wrt_ensure_comp_listen();
            if (http_up && g_wifi_net.socks[http].state != TCP_ST_ESTABLISHED) {
                /* The upload was abandoned: the next client starts from a clean state */
                mc_wapp_ota_abort_conn(&g_wifi_app);
                wrt_ap_ota_abort();
            }
            if (tlen > 0u) wrt_wrap_and_tx(g_wifi_eth_tx, tlen);
        }
    }

    u32 http_busy = (g_wifi_app.ota_sock < TCPSOCK_MAX &&
                     g_wifi_net.socks[g_wifi_app.ota_sock].role == TCP_ROLE_HTTP_OTA &&
                     g_wifi_net.socks[g_wifi_app.ota_sock].state == TCP_ST_ESTABLISHED) ? 1u : 0u;

    /* 1. Periodic AP Beacon or STA scan/handshake/DHCP/ARP/DNS/SNTP/TimeFetch/MQTT */
    if (g_wifi_mac.mode == WIFI_MODE_AP) {
        /* "start ota" promises 15 minutes: then leave AP mode and go back to the home network */
        if (g_wifi_app.ota_start_ms != 0u && !http_busy &&
            (u32)(now_ms - g_wifi_app.ota_start_ms) >= (u32)WAPP_OTA_IDLE_MS_LIMIT) {
            mc_wifi_rt_stop();
            g_wifi_cli_stopped = g_wifi_ap_was_stopped;     /* "wifi stop" stays in force */
            u32 *auto_st = (u32 *)mc_weak_ptr((void *)&g_wifi_auto);
            if (auto_st) *auto_st = 0u;     /* let the autostart join again */
            return 0;
        }
        if ((u32)(now_ms - g_wifi_mac.beacon_ms) >= 100u) {
            g_wifi_mac.beacon_ms = now_ms;
            u32 blen = mc_wifi_build_mgmt(&g_wifi_mac, WLAN_SUB_BEACON, g_wifi_tx802);
            wrt_tx_raw(g_wifi_tx802, blen);
        }
        if ((g_wifi_mac.flags & (WIFI_FLG_AP_CLI_ASSOC | WIFI_FLG_AP_CLI_AUTH)) != 0u) {
            if (g_wifi_ap_cli_ms == 0u) g_wifi_ap_cli_ms = now_ms ? now_ms : 1u;
            if (!http_busy && (u32)(now_ms - g_wifi_ap_cli_ms) >= 30000u) {
                /* Release inactive/disconnected phone slot (MAC randomization) so new clients can join */
                g_wifi_mac.flags &= (u8)~(WIFI_FLG_AP_CLI_ASSOC | WIFI_FLG_AP_CLI_AUTH |
                                          WIFI_FLG_PTK_VALID | 0x40u /* WIFI_FLG_AP_M2_OK */);
                memset(g_wifi_mac.peer_mac, 0, sizeof(g_wifi_mac.peer_mac));
                memset(g_wifi_mac.ptk, 0, sizeof(g_wifi_mac.ptk));
                g_wifi_ap_cli_ms = 0u;
            }
        }
        if ((g_wifi_mac.flags & (WIFI_FLG_WPA2 | WIFI_FLG_AP_CLI_ASSOC)) ==
                (WIFI_FLG_WPA2 | WIFI_FLG_AP_CLI_ASSOC) &&
            !(g_wifi_mac.flags & WIFI_FLG_AP_CLI_AUTH) &&
            g_wifi_hs_tries < 15u &&
            (u32)(now_ms - g_wifi_scan_ms) >= 400u) {
            g_wifi_scan_ms = now_ms;
            g_wifi_hs_tries++;
            u32 msg = (g_wifi_mac.flags & 0x40u) ? 3u : 1u;
            u32 elen = mc_wifi_build_eapol(&g_wifi_mac, msg, g_wifi_tx802);
            if (elen > 0u) wrt_tx_raw(g_wifi_tx802, elen);
        }
    } else if (g_wifi_mac.state == WIFI_ST_SCAN) {
#if !defined(ROLE_COMPANION)
        if (g_wifi_mct_dns_active) wrt_mct_dns_abort();
        for (u32 bi = 0u; bi < MQTT_BROKER_MAX; bi++) {
            if (g_mqtt_brk[bi].st != 0u) wrt_mqtt_drop(bi, now_ms, 0u);
        }
#endif
        if (g_fwf_st != FWF_IDLE) wrt_fwfetch_fail(now_ms, "wifi");
        if (wrt_tf_busy()) wrt_tf_fail();
#if MC_HAS_WIFI
        if (g_wifi_scan_ms == 0u) {
            g_wifi_scan_ms      = now_ms ? now_ms : 1u;
            g_wifi_state_ms     = g_wifi_scan_ms;
            g_wifi_scan_rx_snap = g_wifi_rx_cnt;
        }
        u32 scan_iv =
#if defined(ARCH_RV32)
            350u;
#else
            250u;
#endif
        if ((u32)(now_ms - g_wifi_scan_ms) >= scan_iv) {
            g_wifi_scan_ms = now_ms ? now_ms : 1u;
            u32 ch = g_wifi_scan_ch + 1u;
            if (ch >= 14u) {
                /* If we collected a weaker-RSSI AP candidate during this 13-ch sweep, connect now! */
                if (g_wifi_cand.valid) {
                    wrt_commit_cand(now_ms);
                    goto rx_poll;
                }
                ch = 1u;
                g_wifi_scan_pass++;
                /* Alternate 1 Mbps DSSS and 6 Mbps OFDM ProbeReq across scan passes
                 * so 11b-disabled / hidden-SSID routers also receive our ProbeReq! */
                wrt_apply_tx_rate((g_wifi_scan_pass & 1u)
                                  ? (u8)WIFI_TX_RATE_6M : (u8)WIFI_TX_RATE_1M);
                /* Clear temporary BSSID blacklist after a full empty sweep so single-AP recovers */
                if ((g_wifi_scan_pass & 1u) == 0u) {
                    memset(g_wifi_ban, 0, sizeof(g_wifi_ban));
                }
                if (g_wifi_mac.ssid_len > 0u) {
                    if (g_wifi_rx_cnt == g_wifi_scan_rx_snap) {
                        /* Full 13-ch scan pass with 0 RX frames: Stage 1 soft recover -> Stage 3 cold re-init */
                        g_wifi_rx_stalls++;
                        if (g_wifi_rx_stalls == 1u) {
                            void (*rec)(void) = (void (*)(void))mc_weak_ptr(hal_wifi_recover);
                            if (rec) rec();
                        } else {
                            u32 bo = wrt_reinit_backoff_ms(g_wifi_reinit_cnt);
                            if (bo == 0u || (u32)(now_ms - g_wifi_reinit_ms) >= bo) {
                                wrt_hard_reinit(now_ms);
                                return 0;
                            }
                        }
                    } else {
                        g_wifi_rx_stalls    = 0u;
                        g_wifi_scan_rx_snap = g_wifi_rx_cnt;
                        /* RX alive (neighbor beacons) but >60s unable to find/join AP -> rate-limited Stage 3 */
                        if ((u32)(now_ms - g_wifi_state_ms) >= 60000u) {
                            u32 bo = wrt_reinit_backoff_ms(g_wifi_reinit_cnt);
                            if (bo == 0u || (u32)(now_ms - g_wifi_reinit_ms) >= bo) {
                                wrt_hard_reinit(now_ms);
                                return 0;
                            }
                        }
                    }
                }
            }
            g_wifi_scan_ch = ch;
            g_wifi_mac.channel = (u8)ch;
            void (*set_ch)(u32) = (void (*)(u32))mc_weak_ptr(hal_wifi_set_channel);
            if (set_ch) set_ch(ch);
            if (g_wifi_mac.ssid_len > 0u) {
                u32 plen = mc_wifi_build_mgmt(&g_wifi_mac, WLAN_SUB_PROBE_REQ, g_wifi_tx802);
                wrt_tx_raw(g_wifi_tx802, plen);
            }
        }
#endif
    } else if (g_wifi_mac.state != WIFI_ST_CONNECTED) {
#if !defined(ROLE_COMPANION)
        wrt_mct_dns_abort();
        for (u32 bi = 0u; bi < MQTT_BROKER_MAX; bi++) {
            if (g_mqtt_brk[bi].st != 0u) wrt_mqtt_drop(bi, now_ms, 0u);
        }
#endif
        if (g_fwf_st != FWF_IDLE) wrt_fwfetch_fail(now_ms, "wifi");
        if (wrt_tf_busy()) wrt_tf_fail();
        void (*sync_fn)(u32, const char *, u32) =
            (void (*)(u32, const char *, u32))mc_weak_ptr(mc_fwstore_sync);
        if (sync_fn) sync_fn(0u, (const char *)0, mc_udivmod32(now_ms, 1000u, 0));
#if MC_HAS_WIFI
        if (g_wifi_rx_last_ms == 0u) {
            g_wifi_rx_last_ms = now_ms ? now_ms : 1u;
        } else if ((u32)(now_ms - g_wifi_rx_last_ms) >= 15000u) {
            g_wifi_rx_last_ms = now_ms ? now_ms : 1u;
            void (*rec)(void) = (void (*)(void))mc_weak_ptr(hal_wifi_recover);
            if (rec) rec();
        }
        u8 st = g_wifi_mac.state;
        u32 retry_sub = 0xFFu;
        if (st == WIFI_ST_EAPOL_M1 || st == WIFI_ST_EAPOL_M3) {
            if ((u32)(now_ms - g_wifi_scan_ms) >= 4000u) {
                g_wifi_scan_ms = now_ms;
                mc_wifi_reset_sta_keys(&g_wifi_mac);
                g_wifi_mac.state  = WIFI_ST_AUTH;
                g_wifi_state_ms   = now_ms;
                retry_sub = WLAN_SUB_AUTH;
            }
        } else if (st == WIFI_ST_AUTH || st == WIFI_ST_ASSOC) {
            u32 auth_iv = (st == WIFI_ST_AUTH && g_wifi_mac.ap_akm == (u8)WIFI_AKM_WPA3_SAE) ? 1000u : 600u;
            if ((u32)(now_ms - g_wifi_scan_ms) >= auth_iv) {
                g_wifi_scan_ms = now_ms;
                retry_sub = (st == WIFI_ST_AUTH) ? WLAN_SUB_AUTH : WLAN_SUB_ASSOC_REQ;
            }
        }
        if (retry_sub != 0xFFu) {
            if (++g_wifi_hs_tries >= 20u) {
                g_wifi_hs_tries     = 0u;
                wrt_bssid_ban(g_wifi_mac.bssid, now_ms);
                wrt_on_link_down(now_ms, 1u);
                g_wifi_cand.valid   = 0u;
                g_wifi_mac.state    = WIFI_ST_SCAN;
                g_wifi_state_ms     = now_ms ? now_ms : 1u;
                g_wifi_scan_ms      = g_wifi_state_ms;
                g_wifi_scan_rx_snap = g_wifi_rx_cnt;
            } else {
                /* If AP isn't replying at all (status==0 or prior Deauth/Disassoc reason) after 3 tries,
                 * alternate 1M/6M OFDM TX */
                if (g_wifi_hs_tries >= 3u &&
                    (g_wifi_mac.last_status == 0u || (g_wifi_mac.last_status & 0x8000u) != 0u) &&
                    (g_wifi_hs_tries & 1u) != 0u) {
                    wrt_apply_tx_rate((g_wifi_mac.tx_rate == (u8)WIFI_TX_RATE_6M)
                                      ? (u8)WIFI_TX_RATE_1M : (u8)WIFI_TX_RATE_6M);
                }
                u32 mlen = mc_wifi_build_mgmt(&g_wifi_mac, retry_sub, g_wifi_tx802);
                wrt_tx_raw(g_wifi_tx802, mlen);
            }
        }
#endif
    } else {
        /* WIFI_ST_CONNECTED */
        g_wifi_hs_tries = 0u;
#if MC_HAS_WIFI
        if (!g_wifi_ps_asleep) {
            if (g_wifi_rx_last_ms == 0u) {
                g_wifi_rx_last_ms = now_ms ? now_ms : 1u;
            } else if ((u32)(now_ms - g_wifi_rx_last_ms) >= 15000u) {
                /* 15s total 802.11 RX silence (0 beacons): hold awake + recover; re-auth on 2nd consecutive silence */
                g_wifi_rx_last_ms = now_ms ? now_ms : 1u;
                wrt_ps_hold_awake(now_ms, 1500u);
                void (*rec)(void) = (void (*)(void))mc_weak_ptr(hal_wifi_recover);
                if (rec) rec();
                if (++g_wifi_rx_stalls >= 2u) {
                    g_wifi_rx_stalls = 0u;
                    wrt_on_link_down(now_ms, 0u);
                    g_wifi_mac.state = WIFI_ST_AUTH;
                    g_wifi_state_ms  = now_ms;
                    g_wifi_scan_ms   = now_ms;
                    u32 mlen = mc_wifi_build_mgmt(&g_wifi_mac, WLAN_SUB_AUTH, g_wifi_tx802);
                    wrt_tx_raw(g_wifi_tx802, mlen);
                    goto rx_poll;
                }
            }
        }
#endif
        u8 dst = g_wifi_net.dhcp_state;
        if (dst == DHCP_ST_DISCOVER || dst == DHCP_ST_REQUEST) {
            if ((u32)(now_ms - g_wifi_net.dhcp_ms) >= 2000u) {
                g_wifi_net.dhcp_ms = now_ms;
                if (dst == DHCP_ST_REQUEST && g_wifi_dhcp_tries >= 3u) {
                    g_wifi_net.dhcp_state = DHCP_ST_DISCOVER;
                    g_wifi_dhcp_tries = 0u;
                } else if (dst == DHCP_ST_DISCOVER && g_wifi_dhcp_tries >= 5u) {
                    /* No DHCP OFFER after 10s (both 6M tries 1-3 and 1M tries 4-5 failed): re-auth cleanly */
                    wrt_on_link_down(now_ms, 0u);
                    g_wifi_ofdm_fallback = 0u;
                    g_wifi_mac.state  = WIFI_ST_AUTH;
                    g_wifi_state_ms   = now_ms;
                    g_wifi_scan_ms    = now_ms;
                    u32 mlen = mc_wifi_build_mgmt(&g_wifi_mac, WLAN_SUB_AUTH, g_wifi_tx802);
                    wrt_tx_raw(g_wifi_tx802, mlen);
                } else {
                    g_wifi_dhcp_tries++;
                    /* Unicast DHCP on tries 1..2, broadcast fallback on tries 3..5 */
                    if (dst == DHCP_ST_DISCOVER) {
                        g_wifi_net.dhcp_bcast_flag = (g_wifi_dhcp_tries >= 3u) ? 1u : 0u;
                    }
                    /* Try broadcast DISCOVER at 6M on try 3 before falling back to 1M on try 4
                     * (and allow 1 transient RF/BLE drop on REQUEST before falling back on try 3). */
                    if ((dst == DHCP_ST_DISCOVER && g_wifi_dhcp_tries >= 4u) ||
                        (dst == DHCP_ST_REQUEST  && g_wifi_dhcp_tries >= 3u)) {
                        wrt_try_ofdm_fallback();
                    }
                    u32 mtype = (dst == DHCP_ST_DISCOVER) ? DHCP_MSG_DISCOVER : DHCP_MSG_REQUEST;
                    u32 elen = mc_net_build_dhcp(&g_wifi_net, mtype, g_wifi_eth_tx);
                    wrt_wrap_and_tx(g_wifi_eth_tx, elen);
                }
            }
        } else if (dst == DHCP_ST_BOUND) {
            g_wifi_dhcp_tries = 0u;
            g_wifi_reinit_cnt = 0u;
            if (g_wifi_bound_ms == 0u) {
                g_wifi_bound_ms        = now_ms ? now_ms : 1u;
                g_wifi_mac.last_status = 0u;
            }
            if (g_wifi_unicast_rx_ms == 0u) g_wifi_unicast_rx_ms = now_ms ? now_ms : 1u;

            /* RFC 2131 DHCP T1 (50%) / T2 (87.5%) / Expiry (100%) Lease Renewal */
            if (g_wifi_net.dhcp_lease_sec != 0u && g_wifi_net.dhcp_bound_ms != 0u) {
                u32 lsec = g_wifi_net.dhcp_lease_sec;
                if (lsec < 60u) lsec = 60u;
                if (lsec > 86400u) lsec = 86400u;
                u32 age_ms = (u32)(now_ms - g_wifi_net.dhcp_bound_ms);
                u32 t1_ms  = lsec * 500u;
                u32 t2_ms  = lsec * 875u;
                u32 exp_ms = lsec * 1000u;
                if (age_ms >= exp_ms) {
                    g_wifi_net.ip             = 0u;
                    g_wifi_net.dhcp_state     = (u8)DHCP_ST_DISCOVER;
                    g_wifi_net.dhcp_renewing  = 0u;
                    g_wifi_net.dhcp_lease_sec = 0u;
                    g_wifi_net.dhcp_bound_ms  = 0u;
                    g_wifi_net.dhcp_ms        = now_ms - 2000u;
                    g_wifi_net.dhcp_xid++;
                    g_wifi_dhcp_tries = 0u;
                    g_wifi_bound_ms   = 0u;
                    wrt_on_ip_lost(now_ms);
                    goto rx_poll;
                } else if (age_ms >= t1_ms) {
                    g_wifi_net.dhcp_renewing = (age_ms >= t2_ms) ? 2u : 1u;
                    if ((u32)(now_ms - g_wifi_net.dhcp_ms) >= 10000u) {
                        g_wifi_net.dhcp_ms = now_ms;
                        wrt_ps_hold_awake(now_ms, 500u);
                        u32 elen = mc_net_build_dhcp(&g_wifi_net, (u32)DHCP_MSG_REQUEST, g_wifi_eth_tx);
                        wrt_wrap_and_tx(g_wifi_eth_tx, elen);
                    }
                }
            }
#if MC_HAS_WIFI
            /* Shorten the existing gateway probe sequence only when
             * both the associated BSSID and unicast have gone quiet.
             * Foreign traffic can keep RX DMA alive indefinitely. A
             * missed beacon by itself must not tear down the link. */
            u32 probe_ms = 20000u;
#if defined(ARCH_XTENSA)
            if (g_wifi_beacon_period_us && now_ms - g_wifi_beacon_ms >= 6000u) probe_ms = 6000u;
#endif
            if (!g_wifi_ps_asleep && g_wifi_net.gw != 0u &&
                (g_wifi_ka_probes || now_ms - g_wifi_unicast_rx_ms >= probe_ms)) {
                if (g_wifi_ka_probes == 0u || (u32)(now_ms - g_wifi_ka_ms) >= 3000u) {
                    g_wifi_ka_ms = now_ms;
                    if (g_wifi_ka_probes >= 4u) {
                        /* 4 gateway ARP probes unanswered (18s after beacon loss or 32s otherwise) -> link dead, recover & re-auth */
                        wrt_on_link_down(now_ms, 0u);
                        g_wifi_rx_stalls = 0u;
                        wrt_ps_hold_awake(now_ms, 1500u);
                        void (*rec)(void) = (void (*)(void))mc_weak_ptr(hal_wifi_recover);
                        if (rec) rec();
                        g_wifi_mac.state = WIFI_ST_AUTH;
                        g_wifi_state_ms  = now_ms;
                        g_wifi_hs_tries  = 0u;
                        g_wifi_scan_ms   = now_ms;
                        u32 mlen = mc_wifi_build_mgmt(&g_wifi_mac, WLAN_SUB_AUTH, g_wifi_tx802);
                        wrt_tx_raw(g_wifi_tx802, mlen);
                        goto rx_poll;
                    }
                    if (g_wifi_ka_probes == 2u) {
                        wrt_try_ofdm_fallback();
                    }
                    if (g_wifi_ka_probes >= 1u) (void)wrt_send_null(0u);
                    g_wifi_ka_probes++;
                    wrt_ps_hold_awake(now_ms, 500u);
                    u32 alen = mc_net_build_arp_req(&g_wifi_net, g_wifi_net.gw, g_wifi_eth_tx);
                    wrt_wrap_and_tx(g_wifi_eth_tx, alen);
                }
            }
#endif
            NodeState *nd = g_wifi_node_ptr;
            if (nd && g_wifi_net.sntp_epoch != 0u &&
                g_wifi_net.sntp_epoch != g_wifi_sntp_applied) {
                g_wifi_sntp_applied = g_wifi_net.sntp_epoch;
                nd->rtc_sec         = g_wifi_net.sntp_epoch;
                g_wifi_sntp_ms      = now_ms;
                void (*ts_fn)(void *, u32) = (void (*)(void *, u32))mc_weak_ptr(mc_timesync_note_set);
                if (ts_fn) ts_fn(nd, TIME_CLOCK_TRUSTED);
            }

            if (g_wifi_net.gw != 0u && !mc_net_arp_lookup(&g_wifi_net, g_wifi_net.gw)) {
                if ((u32)(now_ms - g_wifi_dns_ms) >= 2000u) {
                    g_wifi_dns_ms = now_ms;
                    u32 elen = mc_net_build_arp_req(&g_wifi_net, g_wifi_net.gw, g_wifi_eth_tx);
                    wrt_wrap_and_tx(g_wifi_eth_tx, elen);
                }
            } else if (wrt_fwfetch_poll(now_ms)) {
                /* Firmware HTTP fetch sent a frame or owns DNS */
            } else if (wrt_om_ip() == 0u
                       && !g_tf_dns_saved
                       && g_wifi_dns_tries < 4u
#if !defined(ROLE_COMPANION)
                       && !g_wifi_mct_dns_active
                       && g_mqtt_brk[MQTT_IDX_MESHCORETEL].st == 0u
                       && !((g_wifi_mct_ip != 0u || g_wifi_dns_tries >= 4u) &&
                            wrt_broker_enabled(MQTT_IDX_MESHCORETEL))
#endif
            ) {
#if MC_HAS_WIFI
                u32 rcode_err = (g_wifi_net.dns_status == 3u) ? 1u : 0u;
                if (rcode_err) g_wifi_net.dns_status = 0u;
                if (rcode_err || (u32)(now_ms - g_wifi_dns_ms) >= 2000u) {
                    g_wifi_dns_ms = now_ms;
                    u32 dns_ip = wrt_pick_dns_ip(g_wifi_dns_tries);
                    if (g_wifi_net.mask != 0u && dns_ip != g_wifi_net.gw &&
                        (dns_ip & g_wifi_net.mask) == (g_wifi_net.ip & g_wifi_net.mask) &&
                        !mc_net_arp_lookup(&g_wifi_net, dns_ip)) {
                        u32 alen = mc_net_build_arp_req(&g_wifi_net, dns_ip, g_wifi_eth_tx);
                        wrt_wrap_and_tx(g_wifi_eth_tx, alen);
                    } else {
                        g_wifi_dns_tries++;
                        u32 elen = mc_net_build_dns_to(&g_wifi_net, dns_ip, (const u8 *)k_om_host, 12u, g_wifi_eth_tx);
                        wrt_wrap_and_tx(g_wifi_eth_tx, elen);
                        wrt_ps_hold_awake(now_ms, 500u);
                    }
                    g_wifi_om_dns_ms = now_ms;
                }
#endif
            } else if (!wrt_tf_poll(now_ms) && nd) {
                /* Harvest HTTP TimeFetch fallback token if our SNTP fallback completed */
                if (g_wifi_sntp_http_inflight) {
                    if (g_wifi_app.tf_state == 4u) {
                        u64 unix_ms = 0u;
                        u32 ok = 0u;
                        u32 (*ver_fn)(const u8 *, const u8 *, const u8 *, u64 *) =
                            (u32 (*)(const u8 *, const u8 *, const u8 *, u64 *))mc_weak_ptr((void *)mc_timesync_verify_token);
                        if (ver_fn) {
                            ok = ver_fn(g_wifi_app.tf_token, k_om_time_pub32, g_wifi_app.tf_nonce, &unix_ms);
                        } else if (g_wifi_app.tf_token[0] == TIME_TOKEN_VERSION) {
                            memcpy(&unix_ms, g_wifi_app.tf_token + 1u, 8u);
                            ok = 1u;
                        }
                        if (ok) {
                            u32 ep = (u32)mc_u64_div(unix_ms, 1000u);
                            if (ep >= 1700000000u) {
                                g_wifi_net.sntp_epoch  = ep;
                                g_wifi_net.sntp_status = 1u;
                            }
                        }
                        g_wifi_app.tf_state       = 0u;
                        g_wifi_sntp_http_inflight = 0u;
                    } else if (g_wifi_app.tf_state == 5u || g_wifi_app.tf_state == 0u) {
                        g_wifi_app.tf_state       = 0u;
                        g_wifi_sntp_http_inflight = 0u;
                    }
                }

                if (g_wifi_net.sntp_epoch == 0u) {
#if MC_HAS_WIFI
                    u32 have_clock = (nd->rtc_sec >= 1700000000u && g_wifi_sntp_tries >= 5u) ? 1u : 0u;
                    u32 sntp_iv = have_clock ? 60000u : 2000u;
                    if ((u32)(now_ms - g_wifi_dns_ms) >= sntp_iv) {
                        g_wifi_dns_ms = now_ms;
                        u32 tries = g_wifi_sntp_tries++;
                        if (tries >= 5u && mc_umod32(tries, 5u) == 0u &&
                            wrt_om_ip() != 0u &&
                            !g_wifi_sntp_http_inflight && g_wifi_app.tf_state == 0u) {
                            /* Fallback to HTTP /time/<nonce> on nw.ommesh.ru when UDP 123 is blocked */
                            u8 nonce8[8];
                            mc_wr_le32(nonce8 + 0u, mc_net_rand32());
                            mc_wr_le32(nonce8 + 4u, mc_net_rand32());
                            if (mc_wifi_rt_timefetch_start(nonce8, k_om_host)) {
                                g_wifi_sntp_http_inflight = 1u;
                                wrt_ps_hold_awake(now_ms, 3000u);
                            }
                        } else {
                            u32 sntp_ip = mc_wifi_rt_pick_sntp_ip(tries);
                            u32 elen = mc_net_build_sntp(&g_wifi_net, sntp_ip, g_wifi_eth_tx);
                            wrt_wrap_and_tx(g_wifi_eth_tx, elen);
                            wrt_ps_hold_awake(now_ms, 800u);
                        }
                    } else if (have_clock) {
#if !defined(ROLE_COMPANION)
                        wrt_mqtt_poll(nd, now_ms);
#endif
                    }
#if defined(ROLE_COMPANION)
                    if (wrt_om_ip() == 0u && !g_tf_dns_saved &&
                        g_wifi_app.tf_state == 0u &&
                        (u32)(now_ms - g_wifi_om_dns_ms) >= 30000u) {
                        g_wifi_om_dns_ms = now_ms;
                        u32 elen = mc_net_build_dns_to(&g_wifi_net, wrt_pick_dns_ip(g_wifi_dns_tries++),
                                                       (const u8 *)k_om_host, 12u, g_wifi_eth_tx);
                        wrt_wrap_and_tx(g_wifi_eth_tx, elen);
                        wrt_ps_hold_awake(now_ms, 500u);
                    }
#endif
#endif
                } else {
#if MC_HAS_WIFI
                    if ((u32)(now_ms - g_wifi_sntp_ms) >= 21600000u) {
                        g_wifi_sntp_ms = now_ms;
                        u32 sntp_ip = mc_wifi_rt_pick_sntp_ip(g_wifi_sntp_tries++);
                        u32 elen = mc_net_build_sntp(&g_wifi_net, sntp_ip, g_wifi_eth_tx);
                        wrt_wrap_and_tx(g_wifi_eth_tx, elen);
                        wrt_ps_hold_awake(now_ms, 800u);
                    } else
#endif
                    {
#if !defined(ROLE_COMPANION)
                        wrt_mqtt_poll(nd, now_ms);
#elif MC_HAS_WIFI
                        if (wrt_om_ip() == 0u && !g_tf_dns_saved &&
                            g_wifi_app.tf_state == 0u &&
                            (u32)(now_ms - g_wifi_om_dns_ms) >= 30000u) {
                            g_wifi_om_dns_ms = now_ms;
                            u32 elen = mc_net_build_dns_to(&g_wifi_net, wrt_pick_dns_ip(g_wifi_dns_tries++),
                                                           (const u8 *)k_om_host, 12u, g_wifi_eth_tx);
                            wrt_wrap_and_tx(g_wifi_eth_tx, elen);
                            wrt_ps_hold_awake(now_ms, 500u);
                        }
#endif
                    }
                }
            }
        }
    }

rx_poll:;
    /* Retry unconfirmed Null(PM=0) wake frames every 200ms (up to 6 tries) until
     * AP ACKs or sends unicast RX, preventing cold TCP SYN stalls while AP holds PM=1. */
    if (g_wifi_ps_pm0_pend && !g_wifi_ps_asleep &&
        g_wifi_mac.mode == (u8)WIFI_MODE_STA &&
        g_wifi_mac.state == (u8)WIFI_ST_CONNECTED &&
        (u32)(now_ms - g_wifi_ps_pm0_ms) >= 200u) {
        g_wifi_ps_pm0_ms = now_ms;
        const u32 *ble_run = (const u32 *)mc_weak_ptr(&g_s3_ble_running);
        i32 pm0_rc = (ble_run && *ble_run != 0u)
                   ? (wrt_send_null(0u) == 0 ? 0 : -1)
                   : wrt_send_null_acked(0u, 2u, 10000u);
        if (pm0_rc > 0 || ++g_wifi_ps_pm0_tries >= 6u) {
            g_wifi_ps_pm0_pend  = 0u;
            g_wifi_ps_pm0_tries = 0u;
        }
    }

    /* 2. Poll raw 802.11 RX frame */
    u32 (*poll_rx)(u8 *, u32) = (u32 (*)(u8 *, u32))mc_weak_ptr(hal_wifi_poll_rx);
    u32 rx_len = poll_rx ? poll_rx(g_wifi_rx802, sizeof(g_wifi_rx802)) : 0u;
    if (rx_len == 0u) {
        /* Idle RX: enter Modem-Sleep when eligible (only if hal_wifi_rf_sleep is linked) */
        void (*rf_sleep)(void) = (void (*)(void))mc_weak_ptr(hal_wifi_rf_sleep);
        if (!rf_sleep || !g_wifi_ps_en || g_wifi_ps_asleep || g_wifi_ps_pm0_pend) return 0;
        if (g_fwf_st != FWF_IDLE) return 0;
        if (wrt_tf_busy()) return 0;
        if (wrt_tcp_ota_open(now_ms)) return 0;
        if (g_wifi_app.comp_listen_sock < TCPSOCK_MAX &&
            g_wifi_net.socks[g_wifi_app.comp_listen_sock].state >= TCP_ST_SYN_SENT) {
            return 0;
        }
        const u32 *ble_run = (const u32 *)mc_weak_ptr(&g_s3_ble_running);
        if (ble_run && *ble_run != 0u) return 0;
        if (g_wifi_ka_probes != 0u) return 0;
        if (g_wifi_mac.mode != WIFI_MODE_STA ||
            g_wifi_mac.state != WIFI_ST_CONNECTED ||
            g_wifi_net.dhcp_state != DHCP_ST_BOUND
#if !defined(ROLE_COMPANION)
            || !wrt_mqtt_can_sleep(now_ms)
#endif
        ) {
            return 0;
        }
        /* Give initial SNTP sync 15s awake even if MQTT is disabled */
        if (g_wifi_net.sntp_epoch == 0u && g_wifi_bound_ms != 0u &&
            (u32)(now_ms - g_wifi_bound_ms) < 15000u) {
            return 0;
        }
        if (!g_wifi_ps_wake_valid) {
            g_wifi_ps_wake_until = now_ms + 150u;
            g_wifi_ps_wake_valid = 1u;
            return 0;
        }
        if ((i32)(now_ms - g_wifi_ps_wake_until) < 0) return 0;

        i32 ps_ack = wrt_send_null_acked(1u, 2u, 15000u);
        if (ps_ack <= 0) {
            /* A lost ACK can leave the AP buffering. Undo PM=1 and arm sticky
             * pm0_pend retry so AP cannot stay stuck in PM=1 buffering cold SYNs. */
            if (ps_ack == 0) {
                (void)wrt_send_null(0u);
                g_wifi_ps_pm0_pend  = 1u;
                g_wifi_ps_pm0_tries = 0u;
                g_wifi_ps_pm0_ms    = now_ms;
            }
            wrt_ps_hold_awake(now_ms, 200u);
            return 0;
        }
        /* Drain any inbound frame that arrived during the Null(PM=1) handshake before sleeping!
         * Process the stale pre-PM=1 RX BEFORE arming g_wifi_ps_pm0_pend so receiving that
         * pre-PM=1 unicast frame does not immediately cancel the needed PM=0 wake retry. */
        rx_len = poll_rx ? poll_rx(g_wifi_rx802, sizeof(g_wifi_rx802)) : 0u;
        if (rx_len > 0u) {
            u8 pm0_fail = (wrt_send_null_acked(0u, 2u, 10000u) <= 0) ? 1u : 0u;
            wrt_ps_hold_awake(now_ms, 150u);
            i32 rc = wrt_process_rx_frame(now_ms, rx_len);
            if (pm0_fail && g_wifi_mac.state == (u8)WIFI_ST_CONNECTED) {
                g_wifi_ps_pm0_pend  = 1u;
                g_wifi_ps_pm0_tries = 0u;
                g_wifi_ps_pm0_ms    = now_ms;
            }
            return rc;
        }
        rf_sleep();
        g_wifi_ps_asleep     = 1u;
        g_wifi_ps_wake_valid = 0u;
        g_wifi_ps_ms         = now_ms;
        g_wifi_ps_cnt++;
        return 0;
    }

    return wrt_process_rx_frame(now_ms, rx_len);
}

static i32 wrt_process_rx_frame(u32 now_ms, u32 rx_len) {
    g_wifi_rx_cnt++;
    g_wifi_rx_last_ms = now_ms ? now_ms : 1u;
    g_wifi_rx_stalls  = 0u;

#if defined(ARCH_XTENSA)
    if (g_wifi_mac.mode == WIFI_MODE_STA && g_wifi_mac.state == WIFI_ST_CONNECTED &&
        rx_len >= 36u && g_wifi_rx802[0] == WLAN_SUB_BEACON &&
        memcmp(g_wifi_rx802 + 10u, g_wifi_mac.bssid, 6u) == 0 &&
        memcmp(g_wifi_rx802 + 16u, g_wifi_mac.bssid, 6u) == 0) {
        u32 tu = g_wifi_rx802[32] | ((u32)g_wifi_rx802[33] << 8);
        if (tu >= 25u && tu <= 1000u) {
            g_wifi_beacon_ms = now_ms;
            g_wifi_beacon_period_us = tu << 10;
        }
    }
#endif
    /* Self-healing PS: if AP Beacon TIM still marks our AID buffered while awake
     * (even if PS was later disabled or BLE coex is active), send Null(PM=0)
     * — single rate-limited frame under BLE so we never flood 2 Nulls per beacon. */
    if (g_wifi_mac.mode == (u8)WIFI_MODE_STA &&
        g_wifi_mac.state == (u8)WIFI_ST_CONNECTED &&
        wrt_beacon_tim_has_aid(g_wifi_rx802, rx_len, g_wifi_mac.aid)) {
        const u32 *ble_run = (const u32 *)mc_weak_ptr(&g_s3_ble_running);
        if (ble_run && *ble_run != 0u) {
            if (g_wifi_tim_null_ms == 0u || (u32)(now_ms - g_wifi_tim_null_ms) >= 150u) {
                g_wifi_tim_null_ms = now_ms ? now_ms : 1u;
                (void)wrt_send_null(0u);
            }
        } else {
            (void)wrt_send_null_acked(0u, 2u, 10000u);
        }
        wrt_ps_hold_awake(now_ms, 200u);
    }

    i32 (*rssi_fn)(void) = (i32 (*)(void))mc_weak_ptr(hal_wifi_last_rssi);
    i32 rx_rssi = rssi_fn ? rssi_fn() : 0;
    if (rssi_fn && g_wifi_mac.mode == (u8)WIFI_MODE_STA && g_wifi_mac.state != (u8)WIFI_ST_SCAN &&
        rx_len >= 16u && memcmp(g_wifi_rx802 + 10u, g_wifi_mac.bssid, 6u) == 0) {
        g_wifi_mac.rssi = rx_rssi;
    }

    /* Best-RSSI scan & temporary BSSID blacklist (active on hardware / when RSSI or ban list used) */
    if (g_wifi_mac.mode == (u8)WIFI_MODE_STA && g_wifi_mac.state == (u8)WIFI_ST_SCAN &&
        rx_len >= 38u &&
        (g_wifi_rx802[0] == (u8)WLAN_SUB_BEACON || g_wifi_rx802[0] == (u8)WLAN_SUB_PROBE_RESP) &&
        wrt_frame_matches_ssid(g_wifi_rx802, rx_len)) {
        if (wrt_bssid_is_banned(g_wifi_rx802 + 16u, now_ms)) {
            return 0;
        }
        if (rssi_fn) {
            u8 c_ch = 0u, c_grp = (u8)WIFI_CIPHER_CCMP, c_akm = (u8)WIFI_AKM_WPA2_PSK, c_caps = 0u;
            u16 c_br = 0u, c_sr = 0u;
            mc_wifi_parse_beacon_ies(g_wifi_rx802, rx_len, &c_ch, &c_grp, &c_akm, &c_caps, &c_br, &c_sr);
            if (!mc_wifi_akm_allowed(&g_wifi_mac, c_akm)) return 0;
            if (!g_wifi_cand.valid || rx_rssi > g_wifi_cand.rssi) {
                g_wifi_cand.valid        = 1u;
                g_wifi_cand.ch           = c_ch ? c_ch : (u8)g_wifi_scan_ch;
                g_wifi_cand.group_cipher = c_grp;
                g_wifi_cand.akm          = c_akm;
                g_wifi_cand.caps         = c_caps;
                g_wifi_cand.basic_rates  = c_br;
                g_wifi_cand.supp_rates   = c_sr;
                g_wifi_cand.rssi         = rx_rssi;
                memcpy(g_wifi_cand.bssid, g_wifi_rx802 + 16u, 6u);
            }
            if (rx_rssi >= -68) {
                wrt_commit_cand(now_ms);
                return 3;
            }
            return 0;
        }
    }

    u32 tx_len = 0, eth_len = 0;
    u8  prev_state = g_wifi_mac.state;
    i32 ev = mc_wifi_handle_rx(&g_wifi_mac, g_wifi_rx802, rx_len,
                               g_wifi_tx802, &tx_len, g_wifi_eth_rx, &eth_len);
    if (g_wifi_mac.mode == (u8)WIFI_MODE_STA && g_wifi_mac.state != prev_state) {
        g_wifi_state_ms = now_ms ? now_ms : 1u;
        if (prev_state == (u8)WIFI_ST_SCAN && g_wifi_mac.state == (u8)WIFI_ST_AUTH) {
            void (*set_bssid)(const u8 *) = (void (*)(const u8 *))mc_weak_ptr(hal_wifi_set_bssid);
            if (set_bssid) set_bssid(g_wifi_mac.bssid);
            g_wifi_ofdm_fallback = 0u;
            g_wifi_rate_up_pend  = 0u;
            wrt_apply_tx_rate(g_wifi_mac.tx_rate);
        } else if (prev_state == (u8)WIFI_ST_CONNECTED && g_wifi_mac.state != (u8)WIFI_ST_CONNECTED) {
            /* AP DEAUTH/DISASSOC: clear stale IP/DHCP/sockets and return handshake to basic rate */
            wrt_on_link_down(now_ms, 0u);
        } else if (prev_state != (u8)WIFI_ST_CONNECTED && g_wifi_mac.state == (u8)WIFI_ST_CONNECTED) {
            u8 data_rate = g_wifi_mac.tx_rate;
            if (g_wifi_ofdm_fallback && !(g_wifi_mac.ap_caps & WIFI_APCAP_OFDM)) {
                data_rate = (u8)WIFI_TX_RATE_1M;
            }
            if (tx_len == 0u) {
                g_wifi_rate_up_pend = 0u;
                wrt_apply_tx_rate(data_rate);
            } else {
                /* Keep 4-way EAPOL M4 at basic rate; defer 6M upgrade to first post-handshake data TX */
                wrt_apply_tx_rate(wrt_basic_rate());
                g_wifi_rate_up_pend = (data_rate == (u8)WIFI_TX_RATE_6M) ? 1u : 0u;
            }
            g_wifi_unicast_rx_ms = now_ms ? now_ms : 1u;
            g_wifi_ka_probes     = 0u;
            g_wifi_ps_pm0_pend   = 0u;
            g_wifi_ps_pm0_tries  = 0u;
            if (g_wifi_net.dhcp_ms == 0u) {
                u32 t = now_ms - 1700u;
                g_wifi_net.dhcp_ms = (t != 0u) ? t : 1u;
            }
        }
    } else if (g_wifi_mac.mode == (u8)WIFI_MODE_STA &&
               prev_state == (u8)WIFI_ST_CONNECTED &&
               g_wifi_mac.state == (u8)WIFI_ST_CONNECTED &&
               ev == 3 && tx_len > 0u &&
               !(g_wifi_rx802[1] & (u8)WLAN_FC1_PROTECTED)) {
        /* Plaintext retransmitted EAPOL M3 in CONNECTED: send retry M4 at basic rate */
        wrt_apply_tx_rate(wrt_basic_rate());
        g_wifi_rate_up_pend = (wrt_ap_has_ofdm_rates() && !g_wifi_ofdm_fallback &&
                               g_wifi_rate_lock != 1u) ? 1u : 0u;
        if (g_wifi_net.ip == 0u && g_wifi_net.dhcp_state == (u8)DHCP_ST_DISCOVER) {
            u32 t = now_ms - 1700u;
            g_wifi_net.dhcp_ms = (t != 0u) ? t : 1u;
        }
    }
    if (ev == 3) {
        g_wifi_scan_ms = now_ms;
        wrt_ps_hold_awake(now_ms, 500u); /* Protects WPA2 GTK Group Key M2 & handshake replies */
        if (g_wifi_mac.state == WIFI_ST_CONNECTED) {
            g_wifi_unicast_rx_ms = now_ms ? now_ms : 1u;
            g_wifi_ka_probes     = 0u;
            g_wifi_ps_pm0_pend   = 0u;
            g_wifi_ps_pm0_tries  = 0u;
        }
    }

    if (g_wifi_mac.state != WIFI_ST_SCAN && g_wifi_mac.channel != 0u &&
        (u32)g_wifi_mac.channel != g_wifi_scan_ch) {
        g_wifi_scan_ch = g_wifi_mac.channel;
        void (*set_ch)(u32) = (void (*)(u32))mc_weak_ptr(hal_wifi_set_channel);
        if (set_ch) set_ch(g_wifi_scan_ch);
    }

    if (tx_len > 0u) {
        if (g_wifi_mac.mode == WIFI_MODE_AP) g_wifi_ap_cli_ms = now_ms ? now_ms : 1u;
        g_wifi_tx_cnt++;
        wrt_tx_raw(g_wifi_tx802, tx_len);
        wrt_ps_hold_awake(now_ms, 200u);
        if (g_wifi_mac.mode == WIFI_MODE_AP &&
            (g_wifi_rx802[0] == (u8)WLAN_SUB_ASSOC_REQ || g_wifi_rx802[0] == 0x20u) &&
            (g_wifi_mac.flags & WIFI_FLG_WPA2) != 0u) {
            g_wifi_hs_tries = 0u;
            g_wifi_scan_ms  = now_ms;
            void (*dly)(u32) = (void (*)(u32))mc_weak_ptr(hal_delay_ms);
            if (dly) dly(5u);
            u32 m1_len = mc_wifi_build_eapol(&g_wifi_mac, 1u, g_wifi_tx802);
            if (m1_len > 0u) {
                g_wifi_tx_cnt++;
                wrt_tx_raw(g_wifi_tx802, m1_len);
            }
        }
        if (g_wifi_mac.state == WIFI_ST_CONNECTED && g_wifi_net.dhcp_ms == 0u) {
            u32 t = now_ms - 1700u;
            g_wifi_net.dhcp_ms = (t != 0u) ? t : 1u;
        }
    }

    if (ev == 1) {
        if (g_wifi_mac.mode == WIFI_MODE_AP) g_wifi_ap_cli_ms = now_ms ? now_ms : 1u;
        g_wifi_eth_cnt++;
        if (eth_len >= 14u && memcmp(g_wifi_eth_rx, g_wifi_mac.mac, 6u) == 0) {
            g_wifi_unicast_rx_ms = now_ms ? now_ms : 1u;
            g_wifi_ka_probes     = 0u;
            g_wifi_ps_pm0_pend   = 0u;
            g_wifi_ps_pm0_tries  = 0u;
        }
        /* No socket until TCP names one: DNS and SNTP answers also give ev 1, and with 0 here they
         * were taken for data of the companion session that usually sits in socket 0. */
        u32 had_ip = (g_wifi_net.ip != 0u) ? 1u : 0u;
        u8  prev_dhcp_st = g_wifi_net.dhcp_state;
        u32 net_tx_len = 0, app_len = 0, app_sock = 0xFFFFFFFFu;
        ev = mc_net_rx_eth(&g_wifi_net, g_wifi_eth_rx, eth_len, now_ms,
                           g_wifi_eth_tx, &net_tx_len, g_wifi_app_rx, &app_len, &app_sock);
        if (g_wifi_net.dhcp_state != prev_dhcp_st) {
            g_wifi_dhcp_tries = 0u;
        }
        if (had_ip && g_wifi_net.ip == 0u) {
            g_wifi_bound_ms = 0u;
            wrt_on_ip_lost(now_ms);
        }
        if (ev != 0 || net_tx_len != 0u) wrt_ps_hold_awake(now_ms, 150u);
        /* Latch dedicated nw.ommesh.ru IP when primary DNS resolves */
        if (g_wifi_net.dns_status == 2u && g_wifi_net.dns_result != 0u &&
            !g_fwf_dns_saved && !g_tf_dns_saved
#if !defined(ROLE_COMPANION)
            && !g_wifi_mct_dns_active
#endif
        ) {
            g_wifi_om_ip = g_wifi_net.dns_result;
        }

        /* Piggyback TCP ACK on TCP :5000 Companion/OTA reply */
        if (ev == 1 && app_sock == (u32)g_wifi_app.comp_listen_sock) {
            if (app_sock < TCPSOCK_MAX && (g_wifi_net.socks[app_sock].flags & 0x01u)) {
                g_wifi_net.socks[app_sock].flags &= (u8)~0x01u;
                wrt_comp_reset();
            }
            if (!wrt_comp_rx(app_sock, g_wifi_app_rx, app_len, now_ms) && net_tx_len > 0u) {
                if (app_sock < TCPSOCK_MAX && g_wifi_net.socks[app_sock].state == TCP_ST_ESTABLISHED) {
                    /* Rebuild ACK after wrt_comp_rx updates sk->rcv_wnd so a consumed burst never advertises wnd=0. */
                    u32 alen = mc_tcp_send_ack(&g_wifi_net, app_sock, g_wifi_eth_tx);
                    if (alen > 0u) wrt_wrap_and_tx(g_wifi_eth_tx, alen);
                }
            }
            return ev;
        }

        /* Defer TCP ACK for FWF_RX until AFTER wrt_fwfetch_rx() / sector flash flush finishes! */
        if (ev == 1 && g_fwf_st == FWF_RX && app_sock == (u32)g_fwf_sock) {
            wrt_fwfetch_rx(g_wifi_app_rx, app_len, now_ms);
            if (g_fwf_st == FWF_RX && !g_fwf_ack_pend && g_fwf_sock < TCPSOCK_MAX) {
                TcpSock *sk = &g_wifi_net.socks[g_fwf_sock];
                if (sk->state == TCP_ST_CLOSE_WAIT) {
                    wrt_fwfetch_closed(now_ms);
                } else {
                    wrt_fwfetch_sync_wnd();
                    u32 alen = mc_tcp_send_ack(&g_wifi_net, g_fwf_sock, g_wifi_eth_tx);
                    if (alen > 0u) wrt_wrap_and_tx(g_wifi_eth_tx, alen);
                }
            }
            return ev;
        }

        if (net_tx_len > 0u) {
            u32 (*take_rst)(NetState *, u8 *) =
                (u32 (*)(NetState *, u8 *))mc_weak_ptr((void *)mc_tcp_take_rst);
            if (take_rst) {
                u8 rst_eth[64];
                u32 rlen = take_rst(&g_wifi_net, rst_eth);
                if (rlen > 0u) wrt_wrap_and_tx(rst_eth, rlen);
            }
            wrt_wrap_and_tx(g_wifi_eth_tx, net_tx_len);
        }

        if (ev == 3 && app_sock == (u32)g_wifi_app.comp_listen_sock) {
            wrt_comp_reset();
        } else if (ev == 0 && app_sock == (u32)g_wifi_app.comp_listen_sock) {
            wrt_comp_drain(now_ms);
        } else if (ev == 2) {
            u32 handled = 0u;
#if !defined(ROLE_COMPANION)
            for (u32 bi = 0u; bi < MQTT_BROKER_MAX; bi++) {
                MqttBrokerCtx *b = &g_mqtt_brk[bi];
                if (b->st != 0u && app_sock == b->sk) {
#if MC_HAS_WIFI
                    u32 was_pre = (b->st <= 2u) ? 1u : 0u;
#endif
                    b->last_err = 5u;
                    wrt_mqtt_drop(bi, now_ms, wrt_mqtt_next_backoff(b));
#if MC_HAS_WIFI
                    if (was_pre && ++b->syn_fails >= 3u) {
                        b->syn_fails = 0u;
                        wrt_mqtt_dns_invalidate(bi, now_ms);
                    }
#endif
                    handled = 1u;
                    break;
                }
            }
#endif
            if (handled) {
                /* handled above */
            } else if (g_fwf_st != FWF_IDLE && app_sock == (u32)g_fwf_sock) {
                wrt_fwfetch_closed(now_ms);
            } else if (app_sock == (u32)g_wifi_app.comp_listen_sock) {
                wrt_comp_reset();
                i32 lsk = mc_tcp_listen(&g_wifi_net, TCP_PORT_COMPANION, TCP_ROLE_COMPANION);
                if (lsk >= 0) g_wifi_app.comp_listen_sock = (u8)lsk;
            } else if (app_sock == (u32)g_wifi_app.ota_sock) {
                mc_wapp_ota_abort_conn(&g_wifi_app);
                wrt_ap_ota_abort();
                if (g_wifi_app.ota_active != 0u) {
                    i32 osk = mc_tcp_listen(&g_wifi_net, TCP_PORT_HTTP, TCP_ROLE_HTTP_OTA);
                    if (osk >= 0) g_wifi_app.ota_sock = (u8)osk;
                }
            }
        } else if (ev == 1) {
            u32 handled = 0u;
#if !defined(ROLE_COMPANION)
            for (u32 bi = 0u; bi < MQTT_BROKER_MAX; bi++) {
                MqttBrokerCtx *b = &g_mqtt_brk[bi];
                if (b->st != 0u && app_sock == b->sk) {
                    handled = 1u;
                    if (b->st == 3u) {
                        b->rx_ms         = now_ms;
                        b->ping_inflight = 0u;
                    } else if (b->st == 2u) {
                        i32 ca = mc_wapp_mqtt_feed_connack(b->connack_buf, &b->connack_len,
                                                           g_wifi_app_rx, app_len);
                        if (ca > 0) {
                            b->st            = 3u;
                            b->rtx_len       = 0u;
                            b->connack_len   = 0u;
                            b->ping_inflight = 0u;
                            b->last_err      = 0u;
                            b->connack_rc    = 0u;
                            b->rx_ms         = now_ms;
                            b->conn_ms       = now_ms;
                            /* Use the periodic gate for the initial report too. Keep
                             * st_due reserved for an explicit send mqtt.status. */
                            b->st_ms         = wrt_mqtt_status_cfg_en() ? now_ms - 300000u : now_ms;
                            b->ms            = now_ms;
                            b->tx_ms         = 0u;
                            b->backoff       = 0u;
                            b->syn_fails     = 0u;
                            b->pkt_id        = 1u;
                            /* No history on the first connection. On reconnect
                             * keep only unsent reports; a PUBLISH submitted to
                             * the old socket may already have reached the broker. */
                            if (!b->queue_started) {
                                b->q_head = g_mqtt_q_tail;
                                b->queue_started = 1u;
                            }
                        } else if (ca < 0) {
                            b->connack_rc = (b->connack_len >= 4u) ? b->connack_buf[3] : 0xFFu;
                            b->last_err   = 4u;
                            /* Broker replied CONNACK -> DNS IP is valid (do not invalidate DNS).
                             * On ommesh JWT refusal before SNTP sync, immediately re-arm SNTP/TimeFetch
                             * and keep radio awake so stale flash clock heals within seconds! */
                            u32 bo = wrt_mqtt_next_backoff(b);
#if MC_HAS_WIFI
                            if (bi == MQTT_IDX_OMMESH && g_wifi_net.sntp_epoch == 0u) {
                                g_wifi_dns_ms     = now_ms - 60000u;
                                g_wifi_sntp_tries = 0u;
                                wrt_ps_hold_awake(now_ms, 3000u);
                                if (bo > 10000u) bo = 10000u;
                            }
#endif
                            wrt_mqtt_close_and_drop(bi, now_ms, bo);
                        }
                    }
                    break;
                }
            }
#endif
            if (handled) {
                /* handled above */
            } else if (g_wifi_app.tf_state == 3u && app_sock == (u32)g_wifi_app.tf_sock) {
                wrt_tf_rx(g_wifi_app_rx, app_len);
                if (app_sock < TCPSOCK_MAX && g_wifi_net.socks[app_sock].state == TCP_ST_CLOSE_WAIT) {
                    u32 clen = mc_tcp_close(&g_wifi_net, app_sock, g_wifi_eth_tx);
                    if (clen > 0u) wrt_wrap_and_tx(g_wifi_eth_tx, clen);
                }
            } else if (app_sock == (u32)g_wifi_app.ota_sock) {
                u32 rsp_len = 0, chunk_len = 0;
                i32 hrc = mc_wapp_ota_handle_http(&g_wifi_app, g_wifi_app_rx, app_len, now_ms,
                                                  g_wifi_app_tx, &rsp_len, g_wifi_eth_rx, &chunk_len);
                if (hrc == 3 || hrc == 4) {
                    u32 ok = wrt_ap_ota_feed(g_wifi_eth_rx, chunk_len,
                                             mc_wapp_ota_file_len(&g_wifi_app), (hrc == 4) ? 1u : 0u);
                    if (!ok) {
                        static const char k_err400[] =
                            "HTTP/1.0 400 Bad Request\r\nConnection: close\r\n\r\nOTA failed\n";
                        rsp_len = (u32)(sizeof(k_err400) - 1u);
                        memcpy(g_wifi_app_tx, k_err400, rsp_len);
                        mc_wapp_ota_abort_conn(&g_wifi_app);
                        wrt_ap_ota_abort();
                        hrc = -1;
                    }
                } else if (hrc == 1 || hrc == 2 || hrc < 0) {
                    wrt_ap_ota_abort();
                }
                u32 peer_fin = (app_sock < TCPSOCK_MAX &&
                                g_wifi_net.socks[app_sock].state == TCP_ST_CLOSE_WAIT) ? 1u : 0u;
                if (peer_fin && (hrc == 0 || hrc == 3)) {
                    /* Client closed connection mid-headers or mid-upload: abort cleanly */
                    mc_wapp_ota_abort_conn(&g_wifi_app);
                    wrt_ap_ota_abort();
                    hrc = -1;
                }
                if (rsp_len > 0u) wrt_tcp_tx(app_sock, g_wifi_app_tx, rsp_len);
                if (hrc == 1 || hrc == 2 || hrc == 4 || hrc < 0 || peer_fin) {
                    u32 clen = mc_tcp_close(&g_wifi_net, app_sock, g_wifi_eth_tx);
                    if (clen > 0u) wrt_wrap_and_tx(g_wifi_eth_tx, clen);
                    if (app_sock < TCPSOCK_MAX &&
                        g_wifi_net.socks[app_sock].state == TCP_ST_CLOSED &&
                        g_wifi_app.ota_active != 0u) {
                        i32 osk = mc_tcp_listen(&g_wifi_net, TCP_PORT_HTTP, TCP_ROLE_HTTP_OTA);
                        if (osk >= 0) g_wifi_app.ota_sock = (u8)osk;
                    }
                }
            }
        }
    } else if (ev == 2) {
        g_wifi_app.espnow_rx++;
    }
    return ev;
}

/* ============================================================================
 * CLI Handler (stub on ARM nRF52840, full CLI on RV32 & Xtensa)
 * ============================================================================ */
#if !MC_HAS_WIFI
u32 mc_wifi_rt_cli(const u8 *cmd, u32 cmd_len, u32 now_ms, u8 *out, u32 out_cap) {
    (void)cmd; (void)cmd_len; (void)now_ms; (void)out; (void)out_cap;
    return 0u;
}
#else
static u32 wcli_pfx(const u8 *buf, u32 len, const char *pfx, u32 plen) {
    if (len < plen) return 0u;
    for (u32 i = 0; i < plen; i++) {
        if (buf[i] != (u8)pfx[i]) return 0u;
    }
    return 1u;
}

static u8 *wcli_cp(u8 *dst, const char *src, u32 len) {
    memcpy(dst, src, len);
    return dst + len;
}

static u8 *wcli_u32(u8 *dst, u32 val) {
    if (val == 0u) { *dst++ = (u8)'0'; return dst; }
    u8 tmp[12];
    u32 n = 0;
    while (val != 0u) {
        u32 rem = 0;
        val = mc_udivmod32(val, 10u, &rem);
        tmp[n++] = (u8)('0' + rem);
    }
    while (n > 0u) *dst++ = tmp[--n];
    return dst;
}

u32 mc_wifi_rt_cli(const u8 *cmd, u32 cmd_len, u32 now_ms, u8 *out, u32 out_cap) {
    u8 *p = out;

#if !defined(ROLE_COMPANION)
    /* 1. "start ota" or "start ota wifi" (exact match so "start ota ble" reaches BLE OTA!) */
    if ((cmd_len == 9u && wcli_pfx(cmd, cmd_len, "start ota", 9u)) ||
        (cmd_len == 14u && wcli_pfx(cmd, cmd_len, "start ota wifi", 14u))) {
        char ap_ssid[WIFI_OTA_SSID_LEN + 1u];
        char ap_pwd[WIFI_OTA_PWD_LEN + 1u];
        u32 ap_code = 0u;
        if (mc_wifi_rt_start_ap_ota_once(now_ms, ap_ssid, ap_pwd, &ap_code) != 0) {
            return (u32)(wcli_cp(p, "ERR wifi", 8u) - out);
        }
        p = wcli_cp(p, "OK OTA AP ", 10u);
        p = wcli_cp(p, ap_ssid, WIFI_OTA_SSID_LEN);
        p = wcli_cp(p, " pwd=", 5u);
        p = wcli_cp(p, ap_pwd, WIFI_OTA_PWD_LEN);
        p = wcli_cp(p, " 192.168.4.1 code=", 18u);
        return (u32)(wcli_u32(p, ap_code) - out);
    }
#endif

    /* 2. "wifi sta <ssid> [pwd]" */
    if (wcli_pfx(cmd, cmd_len, "wifi sta ", 9u)) {
        const u8 *s = cmd + 9u;
        u32 rem = cmd_len - 9u, sp = 0;
        while (sp < rem && s[sp] != (u8)' ') sp++;
        const u8 *pwd = (sp < rem) ? (s + sp + 1u) : s;
        u32 plen      = (sp < rem) ? (rem - sp - 1u) : 0u;
        if (mc_wifi_rt_start_sta(s, sp, pwd, plen) != 0) {
            return (u32)(wcli_cp(p, "ERR wifi", 8u) - out);
        }
        return (u32)(wcli_cp(p, "OK WIFI STA", 11u) - out);
    }

#if !defined(ROLE_COMPANION)
    /* 3. "wifi espnow" */
    if (wcli_pfx(cmd, cmd_len, "wifi espnow", 11u)) {
        if (mc_wifi_rt_start_sta((const u8 *)"", 0u, (const u8 *)"", 0u) != 0) {
            return (u32)(wcli_cp(p, "ERR wifi", 8u) - out);
        }
        u8 *ps = (u8 *)mc_weak_ptr(&g_ps_state);
        if (ps) ps[PS_OFF_BRIDGE_ACTIVE] = 1u;
        if (g_wifi_node_ptr) g_wifi_node_ptr->flags &= (u16)~NODE_FLAG_POWERSAVING;
        return (u32)(wcli_cp(p, "OK WIFI ESPNOW", 14u) - out);
    }
#endif

    /* 4. "wifi stop" */
    if (wcli_pfx(cmd, cmd_len, "wifi stop", 9u)) {
        if (g_fwf_st != FWF_IDLE) wrt_fwfetch_fail(now_ms, "stop");
        void (*sync_fn)(u32, const char *, u32) =
            (void (*)(u32, const char *, u32))mc_weak_ptr(mc_fwstore_sync);
        if (sync_fn) sync_fn(0u, (const char *)0, mc_udivmod32(now_ms, 1000u, 0));
        mc_wifi_rt_stop();
        g_wifi_cli_stopped = 1u;
        return (u32)(wcli_cp(p, "OK WIFI OFF", 11u) - out);
    }

    /* 4a. "wifi ps 0|1" (persists in repeater/companion prefs, #71) */
    if (wcli_pfx(cmd, cmd_len, "wifi ps ", 8u)) {
        if (cmd_len < 9u) return (u32)(wcli_cp(p, "ERR wifi", 8u) - out);
        u32 en = (cmd[8] == (u8)'0') ? 0u : 1u;
        mc_wifi_rt_set_ps(en, now_ms);
        u32 *ps_cfg = (u32 *)mc_weak_ptr(&g_rptr_wifi_ps);
        if (ps_cfg) *ps_cfg = en;
        CliPrefs *cp = (CliPrefs *)mc_weak_ptr(&g_cli_prefs);
        if (cp) cp->prefs_dirty = 1u;
        return en ? (u32)(wcli_cp(p, "OK WIFI PS ON", 13u) - out)
                  : (u32)(wcli_cp(p, "OK WIFI PS OFF", 14u) - out);
    }

    /* 4b. "fw tcp" (open local TCP OTA :5000 for 15 min) */
    if (wcli_pfx(cmd, cmd_len, "fw tcp", 6u)) {
        u32 cur_ip = mc_wifi_rt_get_ip();
        if (cur_ip == 0u) {
            return (u32)(wcli_cp(p, "Error: wifi not connected (check 'get wifi.status')", 51u) - out);
        }
        wrt_ensure_comp_listen();
        g_wifi_tcp_ota_until = (now_ms + 900000u) | 1u;
        (void)wrt_ps_wake(now_ms, 0u);
        p = wcli_cp(p, "OK - TCP OTA open 15m on ", 25u);
        const u8 *ipb = (const u8 *)&cur_ip;
        p = wcli_u32(p, ipb[0]); *p++ = (u8)'.';
        p = wcli_u32(p, ipb[1]); *p++ = (u8)'.';
        p = wcli_u32(p, ipb[2]); *p++ = (u8)'.';
        p = wcli_u32(p, ipb[3]);
        p = wcli_cp(p, ":5000", 5u);
        return (u32)(p - out);
    }

    /* 4c. "wifi diag" */
    if (wcli_pfx(cmd, cmd_len, "wifi diag", 9u)) {
        u32 w[6];
        void (*diag)(u32 *) = (void (*)(u32 *))mc_weak_ptr(hal_wifi_diag);
        if (g_wifi_ps_asleep) {
            memset(w, 0, sizeof(w));
        } else if (diag) {
            diag(w);
        } else {
            const u8 *nb = (const u8 *)&g_wifi_net;
            w[0] = wrt_om_ip();
            w[1] = g_wifi_net.sntp_epoch;
            w[2] = mc_rd_le32(nb + NET_OFF_ARP_TBL + 12u);
            w[3] = mc_rd_le32(nb + NET_OFF_SOCKS + 64u);
            w[4] = mc_rd_le32(nb + NET_OFF_SOCKS + 72u);
            w[5] = mc_rd_le32(nb + NET_OFF_SOCKS + 84u);
        }
        for (u32 i = 0; i < 6u; i++) {
            for (i32 sh = 28; sh >= 0; sh -= 4) {
                *p++ = (u8)k_hex_upper[(w[i] >> (u32)sh) & 0x0Fu];
            }
            *p++ = (u8)' ';
        }
        return (u32)(p - out);
    }

    /* 4d. "wifi rate <1|6|auto>" (manual TX rate lock or auto rate selection) */
    if (wcli_pfx(cmd, cmd_len, "wifi rate ", 10u) && cmd_len >= 11u) {
        if (cmd_len >= 14u && wcli_pfx(cmd + 10u, cmd_len - 10u, "auto", 4u)) {
            g_wifi_rate_lock     = 0u;
            g_wifi_ofdm_fallback = 0u;
            g_wifi_rate_up_pend  = 0u;
            u8 rate = (g_wifi_mac.state == (u8)WIFI_ST_CONNECTED && wrt_ap_has_ofdm_rates())
                      ? (u8)WIFI_TX_RATE_6M : wrt_basic_rate();
            wrt_apply_tx_rate(rate);
            return (u32)(wcli_cp(p, "OK WIFI RATE AUTO", 17u) - out);
        }
        if (cmd[10] == (u8)'6') {
            g_wifi_rate_lock     = 2u;
            g_wifi_ofdm_fallback = 0u;
            g_wifi_rate_up_pend  = 0u;
            wrt_apply_tx_rate((u8)WIFI_TX_RATE_6M);
        } else {
            g_wifi_rate_lock    = 1u;
            g_wifi_rate_up_pend = 0u;
            wrt_apply_tx_rate((u8)WIFI_TX_RATE_1M);
        }
        return (g_wifi_mac.tx_rate == (u8)WIFI_TX_RATE_6M)
               ? (u32)(wcli_cp(p, "OK WIFI RATE 6M", 15u) - out)
               : (u32)(wcli_cp(p, "OK WIFI RATE 1M", 15u) - out);
    }

    /* 5. "wifi status" */
    if (wcli_pfx(cmd, cmd_len, "wifi status", 11u)) {
        /* With all counters at their largest the line outgrows a CLI reply: build it aside */
        u8 line[384];
        p = line;
        u8 mac[6];
        memset(mac, 0, 6u);
        void (*read_mac)(u8 *) = (void (*)(u8 *))mc_weak_ptr(hal_wifi_read_mac);
        if (read_mac) read_mac(mac);
        p = wcli_cp(p, "WIFI MAC=", 9u);
        for (u32 i = 0; i < 6u; i++) {
            *p++ = (u8)k_hex_upper[mac[i] >> 4];
            *p++ = (u8)k_hex_upper[mac[i] & 0x0Fu];
            if (i < 5u) *p++ = (u8)':';
        }
        p = wcli_cp(p, " st=", 4u);  p = wcli_u32(p, g_wifi_mac.state);
        p = wcli_cp(p, " ip=", 4u);
        u32 cur_ip = mc_wifi_rt_get_ip();
        const u8 *ipb = (const u8 *)&cur_ip;
        p = wcli_u32(p, ipb[0]); *p++ = (u8)'.';
        p = wcli_u32(p, ipb[1]); *p++ = (u8)'.';
        p = wcli_u32(p, ipb[2]); *p++ = (u8)'.';
        p = wcli_u32(p, ipb[3]);
        p = wcli_cp(p, " rx=", 4u);  p = wcli_u32(p, g_wifi_rx_cnt);
        p = wcli_cp(p, " ch=", 4u);  p = wcli_u32(p, g_wifi_scan_ch ? g_wifi_scan_ch : g_wifi_mac.channel);
        if (g_wifi_mac.rssi != 0) {
            p = wcli_cp(p, " rssi=", 6u);
            i32 rv = g_wifi_mac.rssi;
            if (rv < 0) { *p++ = (u8)'-'; rv = -rv; }
            p = wcli_u32(p, (u32)rv);
        }
        p = wcli_cp(p, " sec=", 5u);
        if (g_wifi_mac.ap_akm == (u8)WIFI_AKM_WPA3_SAE) {
            p = wcli_cp(p, (g_wifi_mac.ap_caps & WIFI_APCAP_SAE_H2E) ? "wpa3h" : "wpa3",
                        (g_wifi_mac.ap_caps & WIFI_APCAP_SAE_H2E) ? 5u : 4u);
        } else if (g_wifi_mac.ap_akm == (u8)WIFI_AKM_WPA2_SHA256) {
            p = wcli_cp(p, "pmf", 3u);
        } else if (g_wifi_mac.ap_akm == (u8)WIFI_AKM_WPA1_PSK) {
            p = wcli_cp(p, "wpa1", 4u);
        } else if (g_wifi_mac.ap_akm == (u8)WIFI_AKM_WPA2_PSK) {
            if (g_wifi_mac.ap_group_cipher == (u8)WIFI_CIPHER_TKIP) p = wcli_cp(p, "wpa2t", 5u);
            else p = wcli_cp(p, "wpa2", 4u);
        } else {
            p = wcli_cp(p, "open", 4u);
        }
        p = wcli_cp(p, " r=", 3u);
        *p++ = (g_wifi_mac.tx_rate == (u8)WIFI_TX_RATE_6M) ? (u8)'6' : (u8)'1';
        if (g_wifi_mac.last_status != 0u) {
            p = wcli_cp(p, " rc=", 4u);
            if (g_wifi_mac.last_status & 0x8000u) *p++ = (u8)'R';
            p = wcli_u32(p, g_wifi_mac.last_status & 0x7FFFu);
        }
#if !defined(ROLE_COMPANION)
        p = wcli_cp(p, " mq=", 4u);  p = wcli_u32(p, g_mqtt_brk[MQTT_IDX_OMMESH].st);
        p = wcli_cp(p, " mct=", 5u); p = wcli_u32(p, g_mqtt_brk[MQTT_IDX_MESHCORETEL].st);
        p = wcli_cp(p, " pub=", 5u); p = wcli_u32(p, g_wifi_mqtt_pub_cnt);
        if (g_mqtt_brk[MQTT_IDX_OMMESH].last_err != 0u ||
            g_mqtt_brk[MQTT_IDX_MESHCORETEL].last_err != 0u) {
            p = wcli_cp(p, " me=", 4u);
            p = wcli_u32(p, g_mqtt_brk[MQTT_IDX_OMMESH].last_err);
            *p++ = (u8)'/';
            p = wcli_u32(p, g_mqtt_brk[MQTT_IDX_MESHCORETEL].last_err);
        }
#endif
        p = wcli_cp(p, " ps=", 4u);  p = wcli_u32(p, g_wifi_ps_en ? 1u : 0u);
#if defined(ARCH_XTENSA)
        p = wcli_cp(p, " slp=", 5u); p = wcli_u32(p, g_wifi_ps_cnt);
#endif
        if (g_wifi_init_err != 0) {
            p = wcli_cp(p, " err=", 5u);
            if (g_wifi_init_err < 0) {
                *p++ = (u8)'-';
                p = wcli_u32(p, (u32)(0u - (u32)g_wifi_init_err));
            } else {
                p = wcli_u32(p, (u32)g_wifi_init_err);
            }
            p = wcli_cp(p, " fails=", 7u);
            p = wcli_u32(p, g_wifi_init_fails);
        }
        u32 n = (u32)(p - line);
        if (n > out_cap) n = out_cap;
        memcpy(out, line, n);
        return n;
    }

#if !defined(ROLE_COMPANION)
    /* 6. "mqtt.status" */
    if (wcli_pfx(cmd, cmd_len, "mqtt.status", 11u)) {
        mc_wifi_rt_mqtt_request_status();
        return (u32)(wcli_cp(p, "OK mqtt status queued", 21u) - out);
    }
#endif

    /* 7. "get/set mqtt.*" are handled uniformly by mc_cli_wifi_mqtt_cmd (USB + LoRa + BLE) */

    return 0u;
}
#endif
