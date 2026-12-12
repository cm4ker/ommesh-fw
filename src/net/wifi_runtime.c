/* ============================================================================
 * MeshCore Freestanding C — Unified Wi-Fi Runtime Coordinator
 * Replaces arch/{arm,rv32,xtensa}/net/wifi_runtime.S.
 * Connects optional .weak hal_wifi_* <-> wifi_mac <-> net_ip <-> net_tcp <-> wifi_apps.
 * ============================================================================ */
#include "mc_core.h"
#include "mc_net.h"
#include "mc_ota.h"

/* Optional weak HAL / app symbols */
extern void hal_wifi_read_mac(u8 *mac6)                __attribute__((weak));
extern i32  hal_wifi_init(const u8 *mac6)              __attribute__((weak));
extern void hal_wifi_set_channel(u32 ch)               __attribute__((weak));
extern void hal_wifi_set_bssid(const u8 *bssid6)       __attribute__((weak));
extern u32  hal_wifi_poll_rx(u8 *out, u32 cap)         __attribute__((weak));
extern i32  hal_wifi_tx_raw(const u8 *frame, u32 len)  __attribute__((weak));
extern void hal_wifi_deinit(void)                      __attribute__((weak));
extern void hal_wifi_rf_sleep(void)                    __attribute__((weak));
extern void hal_wifi_rf_wake(u32 ch)                   __attribute__((weak));
extern void hal_wifi_recover(void)                     __attribute__((weak));
extern void hal_wifi_diag(u32 *out6)                   __attribute__((weak));
extern void hal_delay_ms(u32 ms)                       __attribute__((weak));
extern void hal_esp_ota_select_slot(u32 slot, u32 st)  __attribute__((weak));
extern u32  mc_ota_dispatch_active(u8 req, const u8 *in, u32 in_len, u8 *out, u32 cap) __attribute__((weak));
extern u32  mc_mcep_handle_cmd(void *node, const u8 *in, u32 in_len, u8 *out, u32 cap) __attribute__((weak));
extern void mc_timesync_note_set(void *node, u32 trust) __attribute__((weak));
extern u32  mc_timesync_verify_token(const u8 *tok85, const u8 *server_pub32,
                                     const u8 *expected_nonce8_or_null, u64 *out_unix_ms) __attribute__((weak));

extern NodeState g_node_state        __attribute__((weak));
#if !defined(ROLE_COMPANION)
extern u8        g_rptr_mqtt_iata[]  __attribute__((weak));
extern u32       g_rptr_mqtt_brokers __attribute__((weak));
extern u32       mc_cli_get_mqtt_flags(void) __attribute__((weak));
#endif
extern u32       g_board_cfg[]       __attribute__((weak));
extern PowerSaveState g_ps_state     __attribute__((weak));
extern u32       g_s3_ble_running    __attribute__((weak));
extern u32       g_esp_booted_slot   __attribute__((weak));
extern const char *mc_cli_fw_server_str(void) __attribute__((weak));
extern const FlashOps g_esp_flash_ops __attribute__((weak));
extern void      hal_wdt_feed(void)  __attribute__((weak));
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
static u8  g_wifi_rx802[1600]  __attribute__((aligned(4)));
static u8  g_wifi_tx802[1600]  __attribute__((aligned(4)));
static u8  g_wifi_eth_rx[1536] __attribute__((aligned(4)));
static u8  g_wifi_eth_tx[1536] __attribute__((aligned(4)));
static u8  g_wifi_app_rx[1536] __attribute__((aligned(4)));
static u8  g_wifi_app_tx[1280] __attribute__((aligned(4)));

static u32        g_wifi_active;
static u32        g_wifi_cli_stopped;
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

static u32           g_wifi_rx_last_ms;
static u32           g_wifi_rx_stalls;

#if !defined(ROLE_COMPANION)
/* Dual-Broker MQTT Observer FSM (0=meshcoretel.ru, 1=nw.ommesh.ru) + per-broker ARQ + 8-slot LoRa queue */
#define MQTT_IDX_MESHCORETEL  0u
#define MQTT_IDX_OMMESH       1u
#define MQTT_BROKER_MAX       2u

#define MQTT_BIT_MESHCORETEL  0x01u
#define MQTT_BIT_OMMESH       0x08u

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
    u8  raw[256];
} MqttQueueSlot;

static u32           g_mqtt_q_tail;
static MqttQueueSlot g_mqtt_q[8];

static u8  g_wifi_cid_buf[32];
static u8  g_wifi_usr_buf[72];
#endif

/* Modem-sleep state (active only when hal_wifi_rf_sleep is linked) */
static u32 g_wifi_ps_en;
static u32 g_wifi_ps_asleep;
static u32 g_wifi_ps_ms;
static u32 g_wifi_ps_cnt;

/* TimeFetch & TCP :5000 Companion stream state */
static u8  g_wifi_tf_rx[512];
static u8  g_wifi_tf_host[64];
static u8  g_wifi_comp_rx[512];
static u32 g_wifi_comp_rx_len;
static u32 g_wifi_tcp_ota_until;

/* HTTP/1.1 Firmware Fetch Client (TCP_ROLE_FWSTREAM -> FlashFwStore) */
#define FWF_IDLE    0u
#define FWF_DNS     1u
#define FWF_ARP     2u
#define FWF_CONNECT 3u
#define FWF_RX      4u

static u8         g_fwf_st;
static u8         g_fwf_sock;
static u8         g_fwf_hdr_done;
static u8         g_fwf_dns_saved;
static u16        g_fwf_port;
static u16        g_fwf_hdr_len;
static u32        g_fwf_ip;
static u32        g_fwf_saved_dns_ip;
static u32        g_fwf_ts_ms;
static u32        g_fwf_tx_ms;
static u32        g_fwf_content_len;
static u32        g_fwf_body_rx;
static u32        g_fwf_flash_written;
static u32        g_fwf_sec_used;
static u32        g_fwf_sync_ms;
static char       g_fwf_host[64];
static FwFetchJob g_fwf_job;
static u8         g_fwf_hdr[1024];
static u8         g_fwf_req[256];
static u16        g_fwf_req_len;
static u8         g_fwf_sec[4096] __attribute__((aligned(4)));

static const char k_om_host[]   = "nw.ommesh.ru";
#if !defined(ROLE_COMPANION)
static const char k_mct_host[]  = "meshcoretel.ru";
static const char k_mct_cred[]  = "meshcore";
#endif
static const char k_hex_upper[] = "0123456789ABCDEF";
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

static void wrt_tx_raw(const u8 *frame, u32 len) {
    i32 (*fn)(const u8 *, u32) = (i32 (*)(const u8 *, u32))mc_weak_ptr(hal_wifi_tx_raw);
    if (fn && len > 0u) fn(frame, len);
}

static void wrt_wrap_and_tx(const u8 *eth, u32 eth_len) {
    if (eth_len == 0u) return;
    u32 wlen = mc_wifi_wrap_data(&g_wifi_mac, eth, eth_len, g_wifi_tx802, sizeof(g_wifi_tx802));
    if (wlen > 0u) {
        g_wifi_tx_cnt++;
        wrt_tx_raw(g_wifi_tx802, wlen);
    }
}

static void wrt_tcp_tx(u32 sock, const u8 *buf, u32 len) {
    u32 elen = mc_tcp_send(&g_wifi_net, sock, buf, len, g_wifi_eth_tx);
    if (elen > 0u) wrt_wrap_and_tx(g_wifi_eth_tx, elen);
}

static void wrt_send_null(u32 pm_bit) {
    u8 *f = g_wifi_tx802;
    f[0] = 0x48u;
    f[1] = pm_bit ? 0x11u : 0x01u;
    f[2] = 0x3Au;
    f[3] = 0x01u;
    memcpy(f + 4u,  g_wifi_mac.bssid, 6u);
    memcpy(f + 10u, g_wifi_mac.mac,   6u);
    memcpy(f + 16u, g_wifi_mac.bssid, 6u);
    u16 seq = g_wifi_mac.seq++;
    u16 sc  = (u16)(seq << 4);
    f[22] = (u8)(sc & 0xFFu);
    f[23] = (u8)(sc >> 8);
    wrt_tx_raw(f, 24u);
}

static void wrt_ps_wake(u32 now_ms, u32 listen_only) {
    if (g_wifi_ps_asleep) {
        g_wifi_ps_asleep = 0u;
        void (*wake)(u32) = (void (*)(u32))mc_weak_ptr(hal_wifi_rf_wake);
        if (wake) wake(g_wifi_scan_ch);
        wrt_send_null(0u);
        void (*dly)(u32) = (void (*)(u32))mc_weak_ptr(hal_delay_ms);
        if (dly) dly(4u);
        g_wifi_ps_ms = listen_only ? (now_ms - 200u) : now_ms;
    } else if (!listen_only) {
        g_wifi_ps_ms = now_ms;
    }
}

void mc_wifi_rt_wake_now(void) {
    if (g_wifi_ps_asleep) wrt_ps_wake(0u, 0u);
}

u32 mc_wifi_rt_is_awake(void) {
    return (g_wifi_active != 0u && g_wifi_ps_asleep == 0u) ? 1u : 0u;
}

static void wrt_reset_session_vars(u32 ps_enable) {
    g_wifi_scan_ch        = 1u;
    g_wifi_scan_ms        = 0u;
    g_wifi_dns_tries      = 0u;
    g_wifi_sntp_applied   = 0u;
    g_wifi_sntp_ms        = 0u;
    g_wifi_sntp_tries     = 0u;
    g_wifi_sntp_http_inflight = 0u;
    g_wifi_hs_tries       = 0u;
    g_wifi_dhcp_tries     = 0u;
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
    g_wifi_mqtt_nf        = -115;
#endif
    g_wifi_rx_last_ms     = 0u;
    g_wifi_rx_stalls      = 0u;
    g_wifi_ps_en          = ps_enable;
    g_wifi_ps_asleep      = 0u;
    g_wifi_ps_ms          = 0u;
    g_wifi_ps_cnt         = 0u;
    g_wifi_comp_rx_len    = 0u;
    g_wifi_tcp_ota_until  = 0u;
    g_fwf_st              = FWF_IDLE;
    g_fwf_sock            = 0xFFu;
    g_fwf_hdr_done        = 0u;
    g_fwf_dns_saved       = 0u;
    g_fwf_sync_ms         = 0u;
}

/* ============================================================================
 * Startup & ESP-NOW
 * ============================================================================ */
i32 mc_wifi_rt_start_sta(const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len) {
    void (*read_mac)(u8 *)   = (void (*)(u8 *))mc_weak_ptr(hal_wifi_read_mac);
    i32  (*hw_init)(const u8 *) = (i32 (*)(const u8 *))mc_weak_ptr(hal_wifi_init);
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

    mc_wifi_init(&g_wifi_mac, mac, WIFI_MODE_STA, ssid, ssid_len, pwd, pwd_len);
    mc_net_init(&g_wifi_net, mac, 0u);
    mc_wapp_init(&g_wifi_app);

    i32 lsk = mc_tcp_listen(&g_wifi_net, TCP_PORT_COMPANION, TCP_ROLE_COMPANION);
    g_wifi_app.comp_listen_sock = (u8)lsk;

    u32 plen = mc_wifi_build_mgmt(&g_wifi_mac, WLAN_SUB_PROBE_REQ, g_wifi_tx802);
    wrt_tx_raw(g_wifi_tx802, plen);

    wrt_reset_session_vars(1u);
    g_wifi_cli_stopped = 0u;
    g_wifi_init_err = 0;
    g_wifi_active = 1u;
    return 0;
}

i32 mc_wifi_rt_start_ap_ota(const u8 *ssid, u32 ssid_len, const u8 *pwd, u32 pwd_len,
                            u32 ota_code, u32 now_ms) {
    void (*read_mac)(u8 *)      = (void (*)(u8 *))mc_weak_ptr(hal_wifi_read_mac);
    i32  (*hw_init)(const u8 *) = (i32 (*)(const u8 *))mc_weak_ptr(hal_wifi_init);
    void (*set_ch)(u32)         = (void (*)(u32))mc_weak_ptr(hal_wifi_set_channel);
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

i32 mc_wifi_rt_send_espnow(const u8 *pkt_wire, u32 pkt_len) {
    if (!g_wifi_active) return -1;
    wrt_ps_wake(0u, 0u);
    u32 flen = mc_wapp_espnow_tx_bridge(g_wifi_mac.mac, pkt_wire, pkt_len, g_wifi_tx802);
    i32 (*tx_fn)(const u8 *, u32) = (i32 (*)(const u8 *, u32))mc_weak_ptr(hal_wifi_tx_raw);
    i32 rc = tx_fn ? tx_fn(g_wifi_tx802, flen) : 0;
    g_wifi_app.espnow_tx++;
    return rc;
}

void mc_wifi_rt_stop(void) {
    g_wifi_cli_stopped   = 0u;
    g_wifi_ps_asleep     = 0u;
    g_wifi_active        = 0u;
    g_wifi_init_err      = 0;
    g_wifi_init_fails    = 0u;
    g_wifi_tcp_ota_until = 0u;
    g_wifi_scan_ch       = 0u;
    g_wifi_hs_tries      = 0u;
    g_wifi_dhcp_tries    = 0u;
    g_wifi_mac.state     = 0u;
    g_wifi_net.ip        = 0u;
    g_wifi_net.gw        = 0u;
    g_wifi_net.dns       = 0u;
    g_wifi_net.dhcp_state = 0u;
    g_wifi_net.dhcp_ms   = 0u;
    void (*deinit)(void) = (void (*)(void))mc_weak_ptr(hal_wifi_deinit);
    if (deinit) deinit();
}

u32  mc_wifi_rt_was_stopped(void)    { return g_wifi_cli_stopped; }

u32  mc_wifi_rt_get_ip(void)         { return g_wifi_net.ip; }
u32  mc_wifi_rt_get_state(void)      { return g_wifi_mac.state; }
i32  mc_wifi_rt_get_init_err(void)   { return g_wifi_init_err; }
u32  mc_wifi_rt_get_init_fails(void) { return g_wifi_init_fails; }
u32  mc_wifi_rt_is_active(void)      { return g_wifi_active; }
void mc_wifi_rt_set_node(void *node) { g_wifi_node_ptr = (NodeState *)node; }

static u32 wrt_om_ip(void) {
#if !defined(ROLE_COMPANION)
    return g_wifi_mct_dns_active ? g_wifi_mct_dns_saved : g_wifi_net.dns_result;
#else
    return g_wifi_net.dns_result;
#endif
}

#if !defined(ROLE_COMPANION)
static void wrt_mct_dns_abort(void) {
    if (!g_wifi_mct_dns_active) return;
    g_wifi_net.dns_result = g_wifi_mct_dns_saved;
    g_wifi_net.dns_status = (g_wifi_mct_dns_saved != 0u) ? 2u : 0u;
    g_wifi_mct_dns_active = 0u;
}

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
    out5[0] = (g_wifi_active != 0u && g_wifi_mac.state == WIFI_ST_CONNECTED) ? 1u : 0u;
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
    u32 slot_idx = g_mqtt_q_tail & 7u;
    g_mqtt_q[slot_idx].len  = (u16)raw_len;
    g_mqtt_q[slot_idx].meta = rx_meta;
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
    b->sk      = TCPSOCK_MAX;
    b->st      = 0u;
    b->rtx_len = 0u;
    b->ms      = now_ms;
    b->backoff = backoff_ms;
}

static void wrt_mqtt_close_and_drop(u32 idx, u32 now_ms, u32 backoff_ms) {
    MqttBrokerCtx *b = &g_mqtt_brk[idx];
    if (b->sk < TCPSOCK_MAX) {
        u32 elen = mc_tcp_close(&g_wifi_net, b->sk, g_wifi_eth_tx);
        if (elen > 0u) wrt_wrap_and_tx(g_wifi_eth_tx, elen);
    }
    wrt_mqtt_drop(idx, now_ms, backoff_ms);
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
    g_wifi_ps_ms  = now_ms;
    return 1u;
}

static const u8 *wrt_board_model_cstr(void) {
#if defined(ARCH_RV32)
    return (const u8 *)"XIAO C6";
#elif defined(ARCH_XTENSA)
    const u32 *bcfg = (const u32 *)mc_weak_ptr(g_board_cfg);
    if (bcfg) return (const u8 *)(uintptr_t)bcfg[7];
    return 0;
#else
    return 0;
#endif
}

static void wrt_mct_dns_poll(u32 now_ms) {
    if (g_wifi_mct_ip != 0u || g_fwf_st == FWF_DNS) return;
    if (g_wifi_mct_dns_active) {
        if (g_wifi_net.dns_status == 2u && g_wifi_net.dns_result != 0u) {
            g_wifi_mct_ip = g_wifi_net.dns_result;
            wrt_mct_dns_abort();
            return;
        }
        u32 iv = (g_wifi_mct_dns_tries < 5u) ? 2000u : 30000u;
        if ((u32)(now_ms - g_wifi_mct_dns_ms) < iv) return;
    } else {
        g_wifi_mct_dns_saved  = g_wifi_net.dns_result;
        g_wifi_mct_dns_active = 1u;
        g_wifi_net.dns_status = 0u;
        g_wifi_net.dns_result = 0u;
    }
    g_wifi_mct_dns_ms = now_ms;
    u32 dns_ip = wrt_pick_dns_ip(g_wifi_mct_dns_tries++);
    if (g_wifi_net.mask != 0u && dns_ip != g_wifi_net.gw &&
        (dns_ip & g_wifi_net.mask) == (g_wifi_net.ip & g_wifi_net.mask) &&
        !mc_net_arp_lookup(&g_wifi_net, dns_ip)) {
        u32 alen = mc_net_build_arp_req(&g_wifi_net, dns_ip, g_wifi_eth_tx);
        wrt_wrap_and_tx(g_wifi_eth_tx, alen);
    } else {
        u32 elen = mc_net_build_dns_to(&g_wifi_net, dns_ip,
                                       (const u8 *)k_mct_host, 14u, g_wifi_eth_tx);
        wrt_wrap_and_tx(g_wifi_eth_tx, elen);
    }
}

static void wrt_mqtt_poll_one(u32 idx, const NodeState *node, u32 dst_ip, u32 now_ms) {
    MqttBrokerCtx *b = &g_mqtt_brk[idx];
    if (!wrt_broker_enabled(idx)) {
        if (b->st != 0u) wrt_mqtt_close_and_drop(idx, now_ms, 0u);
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
        b->sk = (u32)sk;
        b->st = 1u;
        b->ms = now_ms;
        if (eth_len > 0u) wrt_wrap_and_tx(g_wifi_eth_tx, eth_len);
        return;
    }

    if (b->st == 1u) {
        u32 sk = b->sk;
        u8 tst = (sk < TCPSOCK_MAX) ? g_wifi_net.socks[sk].state : (u8)TCP_ST_CLOSED;
        if (tst == TCP_ST_ESTABLISHED) {
            u32 clen = 0u;
            if (idx == MQTT_IDX_MESHCORETEL) {
                memcpy(g_wifi_cid_buf, "mqtt_meshcoretel-", 17u);
                for (u32 i = 0; i < 3u; i++) {
                    u8 v = node->pub_key[i];
                    g_wifi_cid_buf[17u + i * 2u]     = (u8)k_hex_upper[v >> 4];
                    g_wifi_cid_buf[17u + i * 2u + 1] = (u8)k_hex_upper[v & 0x0Fu];
                }
                g_wifi_cid_buf[23] = 0u;
                clen = mc_net_mqtt_connect(g_wifi_cid_buf, 23u,
                                           (const u8 *)k_mct_cred, 8u,
                                           (const u8 *)k_mct_cred, 8u,
                                           30u, g_wifi_app_tx, sizeof(g_wifi_app_tx));
            } else {
                memcpy(g_wifi_cid_buf, "mqtt_ommesh-", 12u);
                for (u32 i = 0; i < 3u; i++) {
                    u8 v = node->pub_key[i];
                    g_wifi_cid_buf[12u + i * 2u]     = (u8)k_hex_upper[v >> 4];
                    g_wifi_cid_buf[12u + i * 2u + 1] = (u8)k_hex_upper[v & 0x0Fu];
                }
                g_wifi_cid_buf[18] = 0u;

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

                clen = mc_net_mqtt_connect(g_wifi_cid_buf, 18u,
                                           g_wifi_usr_buf, 67u,
                                           g_wifi_app_rx, jlen,
                                           30u, g_wifi_app_tx, sizeof(g_wifi_app_tx));
            }
            if (clen == 0u) return;
            wrt_tcp_tx(sk, g_wifi_app_tx, clen);
            b->st = 2u;
            b->ms = now_ms;
            return;
        }
        if (tst == TCP_ST_CLOSED || (u32)(now_ms - b->ms) >= 5000u) {
#if !defined(ARCH_ARM)
            wrt_mqtt_drop(idx, now_ms, 5000u);
            if (++b->syn_fails >= 3u) {
                b->syn_fails = 0u;
                if (idx == MQTT_IDX_MESHCORETEL) {
                    g_wifi_mct_ip        = 0u;
                    g_wifi_mct_dns_tries = 0u;
                }
                /* Only recover Wi-Fi if the other broker is NOT currently healthy */
                if (g_mqtt_brk[idx ^ 1u].st != 3u) {
                    void (*rec)(void) = (void (*)(void))mc_weak_ptr(hal_wifi_recover);
                    if (rec) rec();
                    g_wifi_mac.flags &= (u8)~WIFI_FLG_PTK_VALID;
                    g_wifi_mac.state = WIFI_ST_AUTH;
                }
            }
#else
            wrt_mqtt_drop(idx, now_ms, 10000u);
#endif
        }
        return;
    }

    if (b->st == 2u) {
        if ((u32)(now_ms - b->ms) >= 8000u) wrt_mqtt_drop(idx, now_ms, 10000u);
        return;
    }

    if (b->st != 3u) return;

    /* State 3: ESTABLISHED MQTT session */
    u32 sk = b->sk;
    if (sk >= TCPSOCK_MAX || g_wifi_net.socks[sk].state != TCP_ST_ESTABLISHED) {
        wrt_mqtt_drop(idx, now_ms, 10000u);
        return;
    }
    TcpSock *s = &g_wifi_net.socks[sk];

    /* Stop-and-Wait TCP ARQ */
    if (b->rtx_len != 0u) {
        if (s->snd_una == s->snd_nxt) {
            b->rtx_len = 0u;
            b->rx_ms   = now_ms;
        } else {
            if ((u32)(now_ms - b->tx_ms) < 600u) return;
            if (++b->rtx_try >= 6u) {
                wrt_mqtt_close_and_drop(idx, now_ms, 10000u);
                return;
            }
            s->snd_nxt = b->rtx_seq;
            wrt_tcp_tx(sk, b->rtx, b->rtx_len);
            b->tx_ms     = now_ms;
            g_wifi_ps_ms = now_ms;
            return;
        }
    }

    /* 65s silent timeout */
    if ((u32)(now_ms - b->rx_ms) >= 65000u) {
        wrt_mqtt_close_and_drop(idx, now_ms, 10000u);
        return;
    }
    /* 50 min JWT refresh (ommesh only) */
    if (idx == MQTT_IDX_OMMESH && (u32)(now_ms - b->conn_ms) >= 3000000u) {
        wrt_mqtt_close_and_drop(idx, now_ms, 0u);
        return;
    }

    /* Status publish (on connect / explicit request, or every 300s when mqtt.status is on) */
    u32 st_en = wrt_mqtt_status_cfg_en();
    if (b->st_due != 0u || (st_en != 0u && (u32)(now_ms - b->st_ms) >= 300000u)) {
        b->st_due = 0u;
        b->st_ms  = now_ms;
        u32 jlen = mc_mqtt_format_status_json(node, wrt_board_model_cstr(),
                                              g_wifi_mqtt_nf, 1u,
                                              g_wifi_mqtt_json, sizeof(g_wifi_mqtt_json));
        wrt_mqtt_publish(idx, node, "status", g_wifi_mqtt_json, jlen, 1u, now_ms);
        return;
    }

    /* Drain 1 queued LoRa packet per poll (paced >= 40ms) */
    if (b->q_head != g_mqtt_q_tail) {
        if ((u32)(g_mqtt_q_tail - b->q_head) > 8u) {
            b->q_head = g_mqtt_q_tail - 8u;
        }
        if (b->tx_ms != 0u && (u32)(now_ms - b->tx_ms) < 40u) return;
        const MqttQueueSlot *slot = &g_mqtt_q[b->q_head & 7u];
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
        b->rtx_seq = s->snd_nxt;
        b->rtx_len = plen;
        b->rtx_try = 0u;
        wrt_tcp_tx(sk, b->rtx, plen);
        b->tx_ms     = now_ms;
        g_wifi_ps_ms = now_ms;
    }
}

static void wrt_mqtt_poll(const NodeState *node, u32 now_ms) {
    /* 1. ommesh (nw.ommesh.ru) */
    if (wrt_om_ip() != 0u) {
        wrt_mqtt_poll_one(MQTT_IDX_OMMESH, node, wrt_om_ip(), now_ms);
    } else {
        if (!wrt_broker_enabled(MQTT_IDX_OMMESH) && g_mqtt_brk[MQTT_IDX_OMMESH].st != 0u) {
            wrt_mqtt_close_and_drop(MQTT_IDX_OMMESH, now_ms, 0u);
        }
#if !defined(ARCH_ARM)
        if (!g_wifi_mct_dns_active && g_fwf_st != FWF_DNS && g_wifi_mct_ip != 0u &&
            (u32)(now_ms - g_wifi_dns_ms) >= 30000u) {
            g_wifi_dns_ms = now_ms;
            u32 dns_ip = wrt_pick_dns_ip(g_wifi_dns_tries++);
            u32 elen = mc_net_build_dns_to(&g_wifi_net, dns_ip, (const u8 *)k_om_host, 12u, g_wifi_eth_tx);
            wrt_wrap_and_tx(g_wifi_eth_tx, elen);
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
        if (g_mqtt_brk[MQTT_IDX_MESHCORETEL].st != 0u) {
            wrt_mqtt_close_and_drop(MQTT_IDX_MESHCORETEL, now_ms, 0u);
        }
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
    }
    if (!any_en) return 0u;
    return any_up;
}
#endif /* !ROLE_COMPANION */

/* ============================================================================
 * HTTP TimeFetch Client Transport (used by src/proto/timeserve.c)
 * ============================================================================ */
u32 mc_wifi_rt_timefetch_online(void) {
    if (!g_wifi_active) return 0u;
    if (g_wifi_mac.state != WIFI_ST_CONNECTED) return 0u;
    if (g_wifi_net.dhcp_state != DHCP_ST_BOUND) return 0u;
    if (wrt_om_ip() == 0u) return 0u;
    return 1u;
}

u32 mc_wifi_rt_timefetch_start(const u8 *nonce8, const char *server_cstr) {
    if (!mc_wifi_rt_timefetch_online() || g_wifi_app.tf_state != 0u) return 0u;
    memcpy(g_wifi_app.tf_nonce, nonce8, 8u);

    u32 port = TCP_PORT_HTTP;
    u32 hlen = 0u;
    if (server_cstr) {
        while (hlen < 63u && server_cstr[hlen] != 0 && server_cstr[hlen] != ':') {
            g_wifi_tf_host[hlen] = (u8)server_cstr[hlen];
            hlen++;
        }
        g_wifi_tf_host[hlen] = 0u;
        if (server_cstr[hlen] == ':') {
            const char *p = server_cstr + hlen + 1u;
            u32 v = 0;
            while (*p >= '0' && *p <= '9') { v = v * 10u + (u32)(*p - '0'); p++; }
            if (v > 0u && v <= 65535u) port = v;
        }
    }
    if (hlen == 0u) {
        memcpy(g_wifi_tf_host, k_om_host, sizeof(k_om_host));
    }

    g_wifi_app.tf_ip       = wrt_om_ip();
    g_wifi_app.tf_port     = port;
    g_wifi_app.tf_sock     = 0xFFu;
    g_wifi_app.tf_rx_len   = 0u;
    g_wifi_app.tf_start_ms = 0u;
    g_wifi_app.tf_state    = 1u;
    return 1u;
}

i32 mc_wifi_rt_timefetch_take(u8 *out_nonce8, u8 *out_tok85) {
    if (g_wifi_app.tf_state == 4u) {
        memcpy(out_nonce8, g_wifi_app.tf_nonce, 8u);
        memcpy(out_tok85,  g_wifi_app.tf_token, 85u);
        g_wifi_app.tf_state = 0u;
        return 1;
    }
    if (g_wifi_app.tf_state == 5u) {
        memcpy(out_nonce8, g_wifi_app.tf_nonce, 8u);
        g_wifi_app.tf_state = 0u;
        return -1;
    }
    return 0;
}

static u32 wrt_tf_poll(u32 now_ms) {
    u8 st = g_wifi_app.tf_state;
    if (st == 1u) {
        u32 eth_len = 0;
        i32 sk = mc_tcp_connect(&g_wifi_net, g_wifi_app.tf_ip, g_wifi_app.tf_port,
                                TCP_ROLE_TIMEFETCH, g_wifi_eth_tx, &eth_len);
        if (sk < 0) { g_wifi_app.tf_state = 5u; return 0u; }
        g_wifi_app.tf_sock     = (u8)sk;
        g_wifi_app.tf_start_ms = now_ms;
        g_wifi_app.tf_rx_len   = 0u;
        g_wifi_app.tf_state    = 2u;
        if (eth_len > 0u) {
            wrt_wrap_and_tx(g_wifi_eth_tx, eth_len);
            return 1u;
        }
        return 0u;
    }
    if (st == 2u) {
        if ((u32)(now_ms - g_wifi_app.tf_start_ms) >= 8000u) {
            if (g_wifi_app.tf_sock < TCPSOCK_MAX) g_wifi_net.socks[g_wifi_app.tf_sock].state = 0u;
            g_wifi_app.tf_state = 5u;
            return 0u;
        }
        u8 sk  = g_wifi_app.tf_sock;
        u8 tst = g_wifi_net.socks[sk].state;
        if (tst == 0u) { g_wifi_app.tf_state = 5u; return 0u; }
        if (tst != TCP_ST_ESTABLISHED) return 0u;

        u32 hlen = 0;
        while (g_wifi_tf_host[hlen] != 0u) hlen++;
        u32 rlen = mc_wapp_timefetch_build_req(g_wifi_app.tf_nonce, g_wifi_tf_host, hlen, g_wifi_app_tx);
        u32 elen = mc_tcp_send(&g_wifi_net, sk, g_wifi_app_tx, rlen, g_wifi_eth_tx);
        g_wifi_app.tf_state = 3u;
        if (elen > 0u) {
            wrt_wrap_and_tx(g_wifi_eth_tx, elen);
            return 1u;
        }
        return 0u;
    }
    if (st == 3u) {
        if ((u32)(now_ms - g_wifi_app.tf_start_ms) >= 8000u) {
            if (g_wifi_app.tf_sock < TCPSOCK_MAX) g_wifi_net.socks[g_wifi_app.tf_sock].state = 0u;
            g_wifi_app.tf_state = 5u;
            return 0u;
        }
        u8 sk = g_wifi_app.tf_sock;
        if (g_wifi_net.socks[sk].state != 0u) return 0u;
        i32 n = mc_wapp_timefetch_parse_rsp(g_wifi_tf_rx, g_wifi_app.tf_rx_len, g_wifi_app.tf_token);
        g_wifi_app.tf_state = (n == 85) ? 4u : 5u;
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
static u32 wrt_comp_rx(u32 sock, const u8 *data, u32 rem) {
    u32 replied = 0u;
    while (rem > 0u) {
        u32 cur = g_wifi_comp_rx_len;
        u32 space = (u32)sizeof(g_wifi_comp_rx) - cur;
        if (space == 0u) { cur = 0u; space = (u32)sizeof(g_wifi_comp_rx); }
        u32 take = (rem < space) ? rem : space;
        memcpy(g_wifi_comp_rx + cur, data, take);
        cur  += take;
        data += take;
        rem  -= take;

        for (;;) {
            if (cur < 3u) break;
            u32 need = 1u;
            if (g_wifi_comp_rx[0] == COMP_FRAME_IN) {
                u32 flen = (u32)g_wifi_comp_rx[1] | ((u32)g_wifi_comp_rx[2] << 8);
                if (flen > 0u && flen <= 300u) {
                    need = flen + 3u;
                    if (cur < need) break;

                    u8 cmd = g_wifi_comp_rx[3];
                    if (cmd == CMD_DEVICE_QUERY) {
                        u8 *body = g_wifi_app_tx + 3u;
                        memset(body, 0, 82u);
                        body[0] = RESP_CODE_DEVICE_INFO;
                        body[1] = 14u;
                        body[2] = 100u;
                        body[3] = 8u;
                        memcpy(body + 8u, k_fw_brand, 9u);
                        const char *mname = k_fw_brand;
#if defined(ARCH_XTENSA)
                        const u32 *bcfg = (const u32 *)mc_weak_ptr(g_board_cfg);
                        if (bcfg && bcfg[7] != 0u) mname = (const char *)(uintptr_t)bcfg[7];
#elif defined(ARCH_RV32)
                        mname = "XIAO C6";
#endif
                        for (u32 k = 0; k < 39u && mname[k] != 0; k++) body[20u + k] = (u8)mname[k];
                        memcpy(body + 60u, k_fw_ver, 14u);
                        g_wifi_app_tx[0] = COMP_FRAME_OUT;
                        g_wifi_app_tx[1] = 82u;
                        g_wifi_app_tx[2] = 0u;
                        wrt_tcp_tx(sock, g_wifi_app_tx, 85u);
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
                                wrt_tcp_tx(sock, g_wifi_app_tx, rlen + 3u);
                                replied = 1u;
                            }
                        }
                    } else if (cmd >= REQ_TYPE_OTA_BEGIN && cmd <= REQ_TYPE_OTA_MANIFEST) {
                        u32 (*ota_fn)(u8, const u8 *, u32, u8 *, u32) =
                            (u32 (*)(u8, const u8 *, u32, u8 *, u32))mc_weak_ptr(mc_ota_dispatch_active);
                        if (ota_fn) {
                            u32 rlen = ota_fn(cmd, g_wifi_comp_rx + 4u, flen - 1u, g_wifi_app_tx + 4u, 255u);
                            if (rlen > 0u) {
                                u32 tot = rlen + 1u;
                                g_wifi_app_tx[0] = COMP_FRAME_OUT;
                                g_wifi_app_tx[1] = (u8)(tot & 0xFFu);
                                g_wifi_app_tx[2] = (u8)(tot >> 8);
                                g_wifi_app_tx[3] = cmd;
                                wrt_tcp_tx(sock, g_wifi_app_tx, rlen + 4u);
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
    }

    if (sock < TCPSOCK_MAX && g_wifi_net.socks[sock].state == TCP_ST_CLOSED) {
        g_wifi_comp_rx_len = 0u;
        i32 lsk = mc_tcp_listen(&g_wifi_net, TCP_PORT_COMPANION, TCP_ROLE_COMPANION);
        g_wifi_app.comp_listen_sock = (u8)lsk;
    }
    return replied;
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

static u32 fwf_parse_server(const char *srv, char *host_out, u32 host_cap, u16 *port_out) {
    const char *p = srv;
    if (!p || *p == 0) p = k_om_host;
    if (p[0] == 'h' && p[1] == 't' && p[2] == 't' && p[3] == 'p' &&
        p[4] == ':' && p[5] == '/' && p[6] == '/') {
        p += 7u;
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
        g_wifi_net.dns_result = g_fwf_saved_dns_ip;
        g_wifi_net.dns_status = (g_fwf_saved_dns_ip != 0u) ? 2u : 0u;
        g_fwf_dns_saved = 0u;
    }
}

static void wrt_fwfetch_close_sock(void) {
    if (g_fwf_sock < TCPSOCK_MAX) {
        if (g_wifi_net.socks[g_fwf_sock].state == TCP_ST_ESTABLISHED) {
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
    g_fwf_st = FWF_IDLE;
    void (*fn)(const FwFetchJob *, u32, const char *) =
        (void (*)(const FwFetchJob *, u32, const char *))mc_weak_ptr(mc_fwstore_record_fail);
    if (fn) fn(&g_fwf_job, mc_udivmod32(now_ms, 1000u, 0), err);
}

static void wrt_fwfetch_miss(u32 now_ms) {
    wrt_fwfetch_restore_dns();
    wrt_fwfetch_close_sock();
    g_fwf_st = FWF_IDLE;
    void (*fn)(const FwFetchJob *, u32) =
        (void (*)(const FwFetchJob *, u32))mc_weak_ptr(mc_fwstore_record_miss);
    if (fn) fn(&g_fwf_job, mc_udivmod32(now_ms, 1000u, 0));
}

static u32 wrt_fwfetch_flush_sector(u32 is_final) {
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
    if (fl->erase(fl->ctx, addr, 4096u) != MC_FL_OK) return 0u;
    if (wdt) wdt();
    if (fl->write(fl->ctx, addr, g_fwf_sec, wlen) != MC_FL_OK) return 0u;
    if (wdt) wdt();

    g_fwf_flash_written += 4096u;
    g_fwf_sec_used = 0u;
    return 1u;
}

static void wrt_fwfetch_finish_ok(u32 now_ms) {
    if (!wrt_fwfetch_flush_sector(1u)) {
        wrt_fwfetch_fail(now_ms, "flash");
        return;
    }
    wrt_fwfetch_restore_dns();
    wrt_fwfetch_close_sock();
    g_fwf_st = FWF_IDLE;
    u32 (*fn)(const FwFetchJob *, u32, u32) =
        (u32 (*)(const FwFetchJob *, u32, u32))mc_weak_ptr(mc_fwstore_complete_fetch);
    if (fn) fn(&g_fwf_job, g_fwf_content_len, mc_udivmod32(now_ms, 1000u, 0));
}

static void wrt_fwfetch_feed_body(const u8 *data, u32 len, u32 now_ms) {
    if (g_fwf_st != FWF_RX) return;
    u32 remain = g_fwf_content_len - g_fwf_body_rx;
    if (len > remain) len = remain;
    while (len > 0u) {
        u32 space = 4096u - g_fwf_sec_used;
        u32 take  = (len < space) ? len : space;
        memcpy(g_fwf_sec + g_fwf_sec_used, data, take);
        g_fwf_sec_used += take;
        g_fwf_body_rx  += take;
        data           += take;
        len            -= take;
        if (g_fwf_sec_used == 4096u) {
            if (!wrt_fwfetch_flush_sector(0u)) {
                wrt_fwfetch_fail(now_ms, "flash");
                return;
            }
        }
    }
    if (g_fwf_body_rx >= g_fwf_content_len) {
        wrt_fwfetch_finish_ok(now_ms);
    }
}

static u32 fwf_parse_http_hdr(const u8 *hdr, u32 hlen, u32 *status_out, u32 *clen_out) {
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
    *status_out = st;
    *clen_out   = 0u;

    /* Scan header lines for Content-Length */
    static const char k_cl[] = "content-length:";
    while (i < hlen) {
        while (i < hlen && hdr[i] != (u8)'\n') i++;
        if (i < hlen) i++;
        if (i + 15u <= hlen) {
            u32 m = 1u;
            for (u32 k = 0u; k < 15u; k++) {
                u8 c = hdr[i + k];
                if (c >= (u8)'A' && c <= (u8)'Z') c = (u8)(c + 32u);
                if (c != (u8)k_cl[k]) { m = 0u; break; }
            }
            if (m) {
                u32 j = i + 15u;
                while (j < hlen && (hdr[j] == (u8)' ' || hdr[j] == (u8)'\t')) j++;
                u32 cl = 0u, cd = 0u;
                while (j < hlen && hdr[j] >= (u8)'0' && hdr[j] <= (u8)'9') {
                    cl = cl * 10u + (u32)(hdr[j] - (u8)'0');
                    j++; cd++;
                }
                if (cd > 0u) *clen_out = cl;
            }
        }
    }
    return 1u;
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
            u32 status = 0u, clen = 0u;
            if (!fwf_parse_http_hdr(g_fwf_hdr, n, &status, &clen)) {
                wrt_fwfetch_fail(now_ms, "hdr");
                return;
            }
            if (status == 404u) {
                wrt_fwfetch_miss(now_ms);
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
            if (clen == 0u || clen > g_fwf_job.slot_cap) {
                wrt_fwfetch_fail(now_ms, "len");
                return;
            }
            g_fwf_hdr_done      = 1u;
            g_fwf_content_len   = clen;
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
    if (g_fwf_st == FWF_RX && g_fwf_hdr_done && g_fwf_body_rx >= g_fwf_content_len) {
        wrt_fwfetch_finish_ok(now_ms);
    } else {
        wrt_fwfetch_fail(now_ms, "eof");
    }
}

static u32 wrt_fwfetch_begin_job(u32 now_ms) {
#if !defined(ROLE_COMPANION)
    wrt_mct_dns_abort();
#endif
    if (!fwf_parse_server(g_fwf_job.server, g_fwf_host, sizeof(g_fwf_host), &g_fwf_port)) {
        wrt_fwfetch_fail(now_ms, "srv");
        return 0u;
    }
    g_fwf_sock      = 0xFFu;
    g_fwf_hdr_done  = 0u;
    g_fwf_hdr_len   = 0u;
    g_fwf_dns_saved = 0u;
    g_fwf_ts_ms     = now_ms;
    g_fwf_tx_ms     = now_ms - 5000u;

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
        return 1u;
    }

    if (fwf_streq(g_fwf_host, k_om_host)) {
        if (g_wifi_net.dns_result != 0u) {
            g_fwf_ip = g_wifi_net.dns_result;
            g_fwf_st = FWF_CONNECT;
        } else {
            g_fwf_st = FWF_DNS;
        }
        return 1u;
    }

    /* Custom hostname: save nw.ommesh.ru DNS result and query DNS */
    g_fwf_saved_dns_ip    = g_wifi_net.dns_result;
    g_fwf_dns_saved       = 1u;
    g_wifi_net.dns_status = 0u;
    g_fwf_st              = FWF_DNS;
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
    return (g_wifi_active != 0u && g_wifi_mac.mode == WIFI_MODE_STA && g_wifi_net.ip == 0u) ? 1u : 0u;
}

u32 mc_wifi_rt_start_tcp_ota(u32 now_ms) {
    if (g_wifi_net.ip == 0u) return 0u;
    g_wifi_tcp_ota_until = (now_ms + 900000u) | 1u;
    wrt_ps_wake(now_ms, 0u);
    return g_wifi_net.ip;
}

static u32 wrt_fwfetch_poll(u32 now_ms) {
    /* Sync store online state once per second */
    void (*sync_fn)(u32, const char *, u32) =
        (void (*)(u32, const char *, u32))mc_weak_ptr(mc_fwstore_sync);
    if (sync_fn && (g_fwf_sync_ms == 0u || (u32)(now_ms - g_fwf_sync_ms) >= 1000u)) {
        g_fwf_sync_ms = now_ms ? now_ms : 1u;
        const char *(*srv_fn)(void) = (const char *(*)(void))mc_weak_ptr(mc_cli_fw_server_str);
        const char *s = srv_fn ? srv_fn() : 0;
        const char *srv = (s && s[0] != 0) ? s : k_om_host;
        sync_fn(1u, srv, mc_udivmod32(now_ms, 1000u, 0));
    }

    if (g_fwf_st == FWF_IDLE) {
        u32 (*take_fn)(FwFetchJob *) =
            (u32 (*)(FwFetchJob *))mc_weak_ptr(mc_fwstore_take_pending_fetch);
        if (!take_fn || !take_fn(&g_fwf_job)) return 0u;
        if (!wrt_fwfetch_begin_job(now_ms)) return 0u;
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
            if ((u32)(now_ms - g_fwf_tx_ms) >= 1500u) {
                g_fwf_tx_ms = now_ms;
                u32 hlen = 0u;
                while (g_fwf_host[hlen] != 0) hlen++;
                u32 elen = mc_net_build_dns(&g_wifi_net, (const u8 *)g_fwf_host, hlen, g_wifi_eth_tx);
                wrt_wrap_and_tx(g_wifi_eth_tx, elen);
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
        if (tst != TCP_ST_ESTABLISHED) return 0u;

        /* Build HTTP/1.1 GET /fw/next/<board>/<role>/<sha8>?counter=<c>&channel=<ch>[&owner=<o8>] */
        const char *(*bname_fn)(u8) = (const char *(*)(u8))mc_weak_ptr(mc_fwshare_board_name);
        const char *(*rname_fn)(u8) = (const char *(*)(u8))mc_weak_ptr(mc_fwshare_role_name);
        const char *(*cname_fn)(u8) = (const char *(*)(u8))mc_weak_ptr(mc_fwshare_channel_name);
        if (!bname_fn || !rname_fn || !cname_fn) {
            wrt_fwfetch_fail(now_ms, "sym");
            return 0u;
        }
        u8 *p = g_wifi_app_tx;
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
        p = fwf_put_str(p, " HTTP/1.1\r\nHost: ");
        p = fwf_put_str(p, g_fwf_host);
        if (g_fwf_port != 80u) {
            *p++ = (u8)':';
            p = fwf_put_u32(p, g_fwf_port);
        }
        p = fwf_put_str(p, "\r\nUser-Agent: ommesh-fw\r\nConnection: close\r\n\r\n");

        u32 rlen = (u32)(p - g_wifi_app_tx);
        if (rlen > sizeof(g_fwf_req)) rlen = sizeof(g_fwf_req);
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
        if ((u32)(now_ms - g_fwf_ts_ms) >= 30000u) {
            wrt_fwfetch_fail(now_ms, "timeout");
            return 0u;
        }
        if (g_fwf_sock < TCPSOCK_MAX) {
            TcpSock *sk = &g_wifi_net.socks[g_fwf_sock];
            if (sk->state == TCP_ST_CLOSED) {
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
 * Main Wi-Fi Runtime Poll Loop
 * ============================================================================ */
i32 mc_wifi_rt_poll(u32 now_ms) {
    if (!g_wifi_active) return 0;

    /* 0. Modem-Sleep wake gate (Xtensa / targets providing hal_wifi_rf_sleep) */
    if (g_wifi_ps_asleep) {
        if (g_fwf_st != FWF_IDLE) {
            wrt_ps_wake(now_ms, 0u);
        } else if (g_wifi_app.tf_state != 0u && g_wifi_app.tf_state < 4u) {
            wrt_ps_wake(now_ms, 0u);
        } else {
            u32 (*take_fn)(FwFetchJob *) =
                (u32 (*)(FwFetchJob *))mc_weak_ptr(mc_fwstore_take_pending_fetch);
            if (take_fn && take_fn(&g_fwf_job)) {
                wrt_fwfetch_begin_job(now_ms);
                wrt_ps_wake(now_ms, 0u);
#if !defined(ROLE_COMPANION)
            } else if (wrt_mqtt_needs_wake(now_ms)) {
                wrt_ps_wake(now_ms, 0u);
#endif
            } else {
                if ((u32)(now_ms - g_wifi_ps_ms) < 400u) return 0;
                wrt_ps_wake(now_ms, 1u);
                goto rx_poll;
            }
        }
    }

    /* 1. Periodic AP Beacon or STA scan/handshake/DHCP/ARP/DNS/SNTP/TimeFetch/MQTT */
    if (g_wifi_mac.mode == WIFI_MODE_AP) {
        if ((u32)(now_ms - g_wifi_mac.beacon_ms) >= 100u) {
            g_wifi_mac.beacon_ms = now_ms;
            u32 blen = mc_wifi_build_mgmt(&g_wifi_mac, WLAN_SUB_BEACON, g_wifi_tx802);
            wrt_tx_raw(g_wifi_tx802, blen);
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
#if !defined(ARCH_ARM)
        u32 scan_iv =
#if defined(ARCH_RV32)
            350u;
#else
            250u;
#endif
        if ((u32)(now_ms - g_wifi_scan_ms) >= scan_iv) {
            g_wifi_scan_ms = now_ms;
            u32 ch = g_wifi_scan_ch + 1u;
            if (ch >= 14u) ch = 1u;
            g_wifi_scan_ch = ch;
            g_wifi_mac.channel = (u8)ch;
            void (*set_ch)(u32) = (void (*)(u32))mc_weak_ptr(hal_wifi_set_channel);
            if (set_ch) set_ch(ch);
            u32 plen = mc_wifi_build_mgmt(&g_wifi_mac, WLAN_SUB_PROBE_REQ, g_wifi_tx802);
            wrt_tx_raw(g_wifi_tx802, plen);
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
        void (*sync_fn)(u32, const char *, u32) =
            (void (*)(u32, const char *, u32))mc_weak_ptr(mc_fwstore_sync);
        if (sync_fn) sync_fn(0u, k_om_host, mc_udivmod32(now_ms, 1000u, 0));
#if !defined(ARCH_ARM)
        u8 st = g_wifi_mac.state;
        u32 retry_sub = 0xFFu;
        if (st == WIFI_ST_EAPOL_M1 || st == WIFI_ST_EAPOL_M3) {
            if ((u32)(now_ms - g_wifi_scan_ms) >= 4000u) {
                g_wifi_scan_ms = now_ms;
                g_wifi_mac.flags &= (u8)~WIFI_FLG_PTK_VALID;
                g_wifi_mac.state  = WIFI_ST_AUTH;
                retry_sub = WLAN_SUB_AUTH;
            }
        } else if (st == WIFI_ST_AUTH || st == WIFI_ST_ASSOC) {
            if ((u32)(now_ms - g_wifi_scan_ms) >= 600u) {
                g_wifi_scan_ms = now_ms;
                retry_sub = (st == WIFI_ST_AUTH) ? WLAN_SUB_AUTH : WLAN_SUB_ASSOC_REQ;
            }
        }
        if (retry_sub != 0xFFu) {
            if (++g_wifi_hs_tries >= 20u) {
                g_wifi_hs_tries  = 0u;
                g_wifi_mac.state = WIFI_ST_SCAN;
            } else {
                u32 mlen = mc_wifi_build_mgmt(&g_wifi_mac, retry_sub, g_wifi_tx802);
                wrt_tx_raw(g_wifi_tx802, mlen);
            }
        }
#endif
    } else {
        /* WIFI_ST_CONNECTED */
        g_wifi_hs_tries = 0u;
#if !defined(ARCH_ARM)
        if (!g_wifi_ps_asleep) {
            if (g_wifi_rx_last_ms == 0u) {
                g_wifi_rx_last_ms = now_ms ? now_ms : 1u;
            } else if ((u32)(now_ms - g_wifi_rx_last_ms) >= 15000u) {
                /* 15s total 802.11 RX silence (0 beacons): recover WMAC; re-auth on 2nd consecutive silence */
                g_wifi_rx_last_ms = now_ms ? now_ms : 1u;
                void (*rec)(void) = (void (*)(void))mc_weak_ptr(hal_wifi_recover);
                if (rec) rec();
                if (++g_wifi_rx_stalls >= 2u) {
                    g_wifi_rx_stalls = 0u;
                    g_wifi_mac.flags &= (u8)~WIFI_FLG_PTK_VALID;
                    g_wifi_mac.state = WIFI_ST_AUTH;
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
                    dst = DHCP_ST_DISCOVER;
                    g_wifi_dhcp_tries = 0u;
                } else if (dst == DHCP_ST_DISCOVER && g_wifi_dhcp_tries >= 5u) {
                    /* No DHCP OFFER after 10s in CONNECTED (e.g., AP missed EAPOL M4): re-auth */
                    g_wifi_dhcp_tries = 0u;
                    g_wifi_mac.flags &= (u8)~WIFI_FLG_PTK_VALID;
                    g_wifi_mac.state  = WIFI_ST_AUTH;
                    g_wifi_scan_ms    = now_ms;
                    u32 mlen = mc_wifi_build_mgmt(&g_wifi_mac, WLAN_SUB_AUTH, g_wifi_tx802);
                    wrt_tx_raw(g_wifi_tx802, mlen);
                } else {
                    g_wifi_dhcp_tries++;
                    u32 mtype = (dst == DHCP_ST_DISCOVER) ? DHCP_MSG_DISCOVER : DHCP_MSG_REQUEST;
                    u32 elen = mc_net_build_dhcp(&g_wifi_net, mtype, g_wifi_eth_tx);
                    wrt_wrap_and_tx(g_wifi_eth_tx, elen);
                }
            }
        } else if (dst == DHCP_ST_BOUND) {
            g_wifi_dhcp_tries = 0u;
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
#if !defined(ROLE_COMPANION)
                       && !(g_wifi_dns_tries >= 4u && wrt_broker_enabled(MQTT_IDX_MESHCORETEL))
#endif
            ) {
#if !defined(ARCH_ARM)
                if ((u32)(now_ms - g_wifi_dns_ms) >= 2000u) {
                    g_wifi_dns_ms = now_ms;
                    u32 dns_ip = wrt_pick_dns_ip(g_wifi_dns_tries++);
                    if (g_wifi_net.mask != 0u && dns_ip != g_wifi_net.gw &&
                        (dns_ip & g_wifi_net.mask) == (g_wifi_net.ip & g_wifi_net.mask) &&
                        !mc_net_arp_lookup(&g_wifi_net, dns_ip)) {
                        u32 alen = mc_net_build_arp_req(&g_wifi_net, dns_ip, g_wifi_eth_tx);
                        wrt_wrap_and_tx(g_wifi_eth_tx, alen);
                    } else {
                        u32 elen = mc_net_build_dns_to(&g_wifi_net, dns_ip, (const u8 *)k_om_host, 12u, g_wifi_eth_tx);
                        wrt_wrap_and_tx(g_wifi_eth_tx, elen);
                    }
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
#if !defined(ARCH_ARM)
                    u32 have_clock = (nd->rtc_sec >= 1700000000u && g_wifi_sntp_tries >= 5u) ? 1u : 0u;
                    u32 sntp_iv = have_clock ? 60000u : 2000u;
                    if ((u32)(now_ms - g_wifi_dns_ms) >= sntp_iv) {
                        g_wifi_dns_ms = now_ms;
                        u32 tries = g_wifi_sntp_tries++;
                        if (tries >= 5u && mc_umod32(tries, 5u) == 0u &&
                            !g_wifi_sntp_http_inflight && g_wifi_app.tf_state == 0u) {
                            /* Fallback to HTTP /time/<nonce> on nw.ommesh.ru when UDP 123 is blocked */
                            u8 nonce8[8];
                            mc_wr_le32(nonce8 + 0u, now_ms ^ 0x5A3C9617u);
                            mc_wr_le32(nonce8 + 4u, tries ^ mc_rd_le32(nd->pub_key));
                            if (mc_wifi_rt_timefetch_start(nonce8, k_om_host)) {
                                g_wifi_sntp_http_inflight = 1u;
                            }
                        } else {
                            u32 sntp_ip = mc_wifi_rt_pick_sntp_ip(tries);
                            u32 elen = mc_net_build_sntp(&g_wifi_net, sntp_ip, g_wifi_eth_tx);
                            wrt_wrap_and_tx(g_wifi_eth_tx, elen);
                        }
                    } else if (have_clock) {
#if !defined(ROLE_COMPANION)
                        wrt_mqtt_poll(nd, now_ms);
#endif
                    }
#endif
                } else {
#if !defined(ARCH_ARM)
                    if ((u32)(now_ms - g_wifi_sntp_ms) >= 21600000u) {
                        g_wifi_sntp_ms = now_ms;
                        u32 sntp_ip = mc_wifi_rt_pick_sntp_ip(g_wifi_sntp_tries++);
                        u32 elen = mc_net_build_sntp(&g_wifi_net, sntp_ip, g_wifi_eth_tx);
                        wrt_wrap_and_tx(g_wifi_eth_tx, elen);
                    } else
#endif
                    {
#if !defined(ROLE_COMPANION)
                        wrt_mqtt_poll(nd, now_ms);
#endif
                    }
                }
            }
        }
    }

rx_poll:;
    /* 2. Poll raw 802.11 RX frame */
    u32 (*poll_rx)(u8 *, u32) = (u32 (*)(u8 *, u32))mc_weak_ptr(hal_wifi_poll_rx);
    u32 rx_len = poll_rx ? poll_rx(g_wifi_rx802, sizeof(g_wifi_rx802)) : 0u;
    if (rx_len == 0u) {
        /* Idle RX: enter Modem-Sleep when eligible (only if hal_wifi_rf_sleep is linked) */
        void (*rf_sleep)(void) = (void (*)(void))mc_weak_ptr(hal_wifi_rf_sleep);
        if (!rf_sleep || !g_wifi_ps_en || g_wifi_ps_asleep) return 0;
        if (g_fwf_st != FWF_IDLE) return 0;
        if (g_wifi_app.tf_state != 0u && g_wifi_app.tf_state < 4u) return 0;
        if (g_wifi_tcp_ota_until != 0u) {
            if ((i32)(now_ms - g_wifi_tcp_ota_until) < 0) return 0;
            g_wifi_tcp_ota_until = 0u;
        }
        if (g_wifi_app.comp_listen_sock < TCPSOCK_MAX &&
            g_wifi_net.socks[g_wifi_app.comp_listen_sock].state >= TCP_ST_SYN_SENT) {
            return 0;
        }
        const u32 *ble_run = (const u32 *)mc_weak_ptr(&g_s3_ble_running);
        if (ble_run && *ble_run != 0u) return 0;
        if (g_wifi_mac.mode != WIFI_MODE_STA ||
            g_wifi_mac.state != WIFI_ST_CONNECTED ||
            g_wifi_net.dhcp_state != DHCP_ST_BOUND
#if !defined(ROLE_COMPANION)
            || !wrt_mqtt_can_sleep(now_ms)
#endif
        ) {
            return 0;
        }
#if defined(ROLE_COMPANION)
        return 0;
#else
        if (g_wifi_ps_ms == 0u) { g_wifi_ps_ms = now_ms; return 0; }
        if ((u32)(now_ms - g_wifi_ps_ms) < 250u) return 0;

        wrt_send_null(1u);
        void (*dly)(u32) = (void (*)(u32))mc_weak_ptr(hal_delay_ms);
        if (dly) dly(6u);
        rf_sleep();
        g_wifi_ps_asleep = 1u;
        g_wifi_ps_ms     = now_ms;
        g_wifi_ps_cnt++;
        return 0;
#endif
    }

    g_wifi_rx_cnt++;
    g_wifi_rx_last_ms = now_ms ? now_ms : 1u;
    g_wifi_rx_stalls  = 0u;
    u32 tx_len = 0, eth_len = 0;
    i32 ev = mc_wifi_handle_rx(&g_wifi_mac, g_wifi_rx802, rx_len,
                               g_wifi_tx802, &tx_len, g_wifi_eth_rx, &eth_len);
    if (ev == 3) g_wifi_scan_ms = now_ms;

    if (g_wifi_mac.state != WIFI_ST_SCAN && g_wifi_mac.channel != 0u &&
        (u32)g_wifi_mac.channel != g_wifi_scan_ch) {
        g_wifi_scan_ch = g_wifi_mac.channel;
        void (*set_ch)(u32) = (void (*)(u32))mc_weak_ptr(hal_wifi_set_channel);
        if (set_ch) set_ch(g_wifi_scan_ch);
    }

    if (tx_len > 0u) {
        g_wifi_tx_cnt++;
        wrt_tx_raw(g_wifi_tx802, tx_len);
        if (g_wifi_mac.mode == WIFI_MODE_AP &&
            g_wifi_rx802[0] == (u8)WLAN_SUB_ASSOC_REQ &&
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
        g_wifi_eth_cnt++;
        u32 net_tx_len = 0, app_len = 0, app_sock = 0;
        ev = mc_net_rx_eth(&g_wifi_net, g_wifi_eth_rx, eth_len, now_ms,
                           g_wifi_eth_tx, &net_tx_len, g_wifi_app_rx, &app_len, &app_sock);
        if (ev != 0 || net_tx_len != 0u) g_wifi_ps_ms = now_ms;

        /* Piggyback TCP ACK on TCP :5000 Companion/OTA reply */
        if (ev == 1 && app_sock == (u32)g_wifi_app.comp_listen_sock) {
            if (!wrt_comp_rx(app_sock, g_wifi_app_rx, app_len) && net_tx_len > 0u) {
                wrt_wrap_and_tx(g_wifi_eth_tx, net_tx_len);
            }
            return ev;
        }

        if (net_tx_len > 0u) wrt_wrap_and_tx(g_wifi_eth_tx, net_tx_len);

        if (ev == 3 && app_sock == (u32)g_wifi_app.comp_listen_sock) {
            g_wifi_comp_rx_len = 0u;
        } else if (ev == 2) {
            u32 handled = 0u;
#if !defined(ROLE_COMPANION)
            for (u32 bi = 0u; bi < MQTT_BROKER_MAX; bi++) {
                if (g_mqtt_brk[bi].st != 0u && app_sock == g_mqtt_brk[bi].sk) {
                    wrt_mqtt_drop(bi, now_ms, 10000u);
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
                g_wifi_comp_rx_len = 0u;
                i32 lsk = mc_tcp_listen(&g_wifi_net, TCP_PORT_COMPANION, TCP_ROLE_COMPANION);
                g_wifi_app.comp_listen_sock = (u8)lsk;
            } else if (app_sock == (u32)g_wifi_app.ota_sock) {
                g_wifi_app.ota_phase = 0u;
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
                        b->rx_ms = now_ms;
                    } else if (b->st == 2u) {
                        if (mc_wapp_mqtt_check_connack(g_wifi_app_rx, app_len)) {
                            b->st        = 3u;
                            b->rx_ms     = now_ms;
                            b->conn_ms   = now_ms;
                            b->st_ms     = now_ms;
                            b->ms        = now_ms;
                            b->tx_ms     = 0u;
                            b->backoff   = 0u;
                            b->syn_fails = 0u;
                            b->st_due    = 1u;
                            b->pkt_id    = 1u;
                            b->q_head    = g_mqtt_q_tail;
                        } else {
                            wrt_mqtt_drop(bi, now_ms, 10000u);
                        }
                    }
                    break;
                }
            }
#endif
            if (handled) {
                /* handled above */
            } else if (g_fwf_st == FWF_RX && app_sock == (u32)g_fwf_sock) {
                wrt_fwfetch_rx(g_wifi_app_rx, app_len, now_ms);
            } else if (g_wifi_app.tf_state == 3u && app_sock == (u32)g_wifi_app.tf_sock) {
                wrt_tf_rx(g_wifi_app_rx, app_len);
            } else if (app_sock == (u32)g_wifi_app.comp_listen_sock) {
                wrt_comp_rx(app_sock, g_wifi_app_rx, app_len);
            } else if (app_sock == (u32)g_wifi_app.ota_sock) {
                u32 rsp_len = 0, chunk_len = 0;
                i32 hrc = mc_wapp_ota_handle_http(&g_wifi_app, g_wifi_app_rx, app_len, now_ms,
                                                  g_wifi_app_tx, &rsp_len, g_wifi_eth_rx, &chunk_len);
                if (rsp_len > 0u) wrt_tcp_tx(app_sock, g_wifi_app_tx, rsp_len);
                if (hrc == 1 || hrc == 2 || hrc == 4 || hrc < 0) {
                    u32 clen = mc_tcp_close(&g_wifi_net, app_sock, g_wifi_eth_tx);
                    if (clen > 0u) wrt_wrap_and_tx(g_wifi_eth_tx, clen);
                    if (g_wifi_net.socks[app_sock].state == TCP_ST_CLOSED &&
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
#if defined(ARCH_ARM)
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
    (void)out_cap;
    u8 *p = out;

#if !defined(ROLE_COMPANION)
    /* 1. "start ota" or "start ota wifi" (exact match so "start ota ble" reaches BLE OTA!) */
    if ((cmd_len == 9u && wcli_pfx(cmd, cmd_len, "start ota", 9u)) ||
        (cmd_len == 14u && wcli_pfx(cmd, cmd_len, "start ota wifi", 14u))) {
        if (mc_wifi_rt_start_ap_ota((const u8 *)"MeshCore-OTA", 12u,
                                    (const u8 *)"meshcore1", 9u, 123456u, now_ms) != 0) {
            return (u32)(wcli_cp(p, "ERR wifi", 8u) - out);
        }
        return (u32)(wcli_cp(p, "OK OTA AP MeshCore-OTA 192.168.4.1 code=123456", 46u) - out);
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
        if (sync_fn) sync_fn(0u, k_om_host, mc_udivmod32(now_ms, 1000u, 0));
        mc_wifi_rt_stop();
        g_wifi_cli_stopped = 1u;
        return (u32)(wcli_cp(p, "OK WIFI OFF", 11u) - out);
    }

    /* 4a. "wifi ps 0|1" */
    if (wcli_pfx(cmd, cmd_len, "wifi ps ", 8u)) {
        if (cmd_len < 9u) return (u32)(wcli_cp(p, "ERR wifi", 8u) - out);
        if (cmd[8] == (u8)'0') {
            g_wifi_ps_en = 0u;
            wrt_ps_wake(now_ms, 0u);
            return (u32)(wcli_cp(p, "OK WIFI PS OFF", 14u) - out);
        }
        g_wifi_ps_en = 1u;
        g_wifi_ps_ms = now_ms;
        return (u32)(wcli_cp(p, "OK WIFI PS ON", 13u) - out);
    }

    /* 4b. "fw tcp" (open local TCP OTA :5000 for 15 min) */
    if (wcli_pfx(cmd, cmd_len, "fw tcp", 6u)) {
        if (g_wifi_net.ip == 0u) {
            return (u32)(wcli_cp(p, "Error: wifi not connected (check 'get wifi.status')", 51u) - out);
        }
        g_wifi_tcp_ota_until = (now_ms + 900000u) | 1u;
        wrt_ps_wake(now_ms, 0u);
        p = wcli_cp(p, "OK - TCP OTA open 15m on ", 25u);
        const u8 *ipb = (const u8 *)&g_wifi_net.ip;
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
        if (diag) {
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

    /* 5. "wifi status" */
    if (wcli_pfx(cmd, cmd_len, "wifi status", 11u)) {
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
        const u8 *ipb = (const u8 *)&g_wifi_net.ip;
        p = wcli_u32(p, ipb[0]); *p++ = (u8)'.';
        p = wcli_u32(p, ipb[1]); *p++ = (u8)'.';
        p = wcli_u32(p, ipb[2]); *p++ = (u8)'.';
        p = wcli_u32(p, ipb[3]);
        p = wcli_cp(p, " rx=", 4u);  p = wcli_u32(p, g_wifi_rx_cnt);
        p = wcli_cp(p, " ch=", 4u);  p = wcli_u32(p, g_wifi_scan_ch ? g_wifi_scan_ch : g_wifi_mac.channel);
#if !defined(ROLE_COMPANION)
        p = wcli_cp(p, " mq=", 4u);  p = wcli_u32(p, g_mqtt_brk[MQTT_IDX_OMMESH].st);
        p = wcli_cp(p, " mct=", 5u); p = wcli_u32(p, g_mqtt_brk[MQTT_IDX_MESHCORETEL].st);
        p = wcli_cp(p, " pub=", 5u); p = wcli_u32(p, g_wifi_mqtt_pub_cnt);
#endif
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
        return (u32)(p - out);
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
