/* ============================================================================
 * MeshCore Freestanding C — Core ABI Structs & Prototypes
 * Every struct layout is compile-time verified against mc_consts.h.
 * ============================================================================ */
#ifndef MC_CORE_H
#define MC_CORE_H

#include "mc_noise_floor.h"

#include "mc_consts.h"
#include "mc_types.h"

enum { MC_ID_EMPTY = 0u, MC_ID_OK = 1u, MC_ID_HOLD = 2u };

typedef struct {
    u32 freq_hz;
    u32 bw_hz;
    u8  sf;
    u8  cr;
    i8  tx_power;
    u8  flags;
    u16 preamble_len;
    u8  sync_word_hi;
    u8  sync_word_lo;
} RadioParams;

_Static_assert(offsetof(RadioParams, freq_hz)      == RCFG_OFF_FREQ_HZ,  "RCFG_OFF_FREQ_HZ mismatch");
_Static_assert(offsetof(RadioParams, bw_hz)        == RCFG_OFF_BW_HZ,    "RCFG_OFF_BW_HZ mismatch");
_Static_assert(offsetof(RadioParams, sf)           == RCFG_OFF_SF,       "RCFG_OFF_SF mismatch");
_Static_assert(offsetof(RadioParams, cr)           == RCFG_OFF_CR,       "RCFG_OFF_CR mismatch");
_Static_assert(offsetof(RadioParams, tx_power)     == RCFG_OFF_TX_POWER, "RCFG_OFF_TX_POWER mismatch");
_Static_assert(offsetof(RadioParams, flags)        == RCFG_OFF_FLAGS,    "RCFG_OFF_FLAGS mismatch");
_Static_assert(offsetof(RadioParams, preamble_len) == RCFG_OFF_PREAMBLE, "RCFG_OFF_PREAMBLE mismatch");
_Static_assert(offsetof(RadioParams, sync_word_hi) == RCFG_OFF_SW_HI,    "RCFG_OFF_SW_HI mismatch");
_Static_assert(offsetof(RadioParams, sync_word_lo) == RCFG_OFF_SW_LO,    "RCFG_OFF_SW_LO mismatch");
_Static_assert(sizeof(RadioParams)                 == RCFG_STRUCT_SIZE,  "RCFG_STRUCT_SIZE mismatch");

typedef struct {
    u8  header;
    u8  path_len;
    i8  snr;
    i8  rssi;
    u16 tc0;
    u16 tc1;
    u16 payload_len;
    u8  fw_kind;  /* local TX metadata, never serialized */
    u8  fw_token; /* nonzero for a queued pull request */
    u8  path[MC_MAX_PATH_SIZE];
    u8  payload[MC_MAX_PACKET_PAYLOAD];
} Packet;

_Static_assert(offsetof(Packet, header)      == PKT_OFF_HEADER,      "PKT_OFF_HEADER mismatch");
_Static_assert(offsetof(Packet, path_len)    == PKT_OFF_PATH_LEN,    "PKT_OFF_PATH_LEN mismatch");
_Static_assert(offsetof(Packet, snr)         == PKT_OFF_SNR,         "PKT_OFF_SNR mismatch");
_Static_assert(offsetof(Packet, rssi)        == PKT_OFF_RSSI,        "PKT_OFF_RSSI mismatch");
_Static_assert(offsetof(Packet, tc0)         == PKT_OFF_TC0,         "PKT_OFF_TC0 mismatch");
_Static_assert(offsetof(Packet, tc1)         == PKT_OFF_TC1,         "PKT_OFF_TC1 mismatch");
_Static_assert(offsetof(Packet, payload_len) == PKT_OFF_PAYLOAD_LEN, "PKT_OFF_PAYLOAD_LEN mismatch");
_Static_assert(offsetof(Packet, path)        == PKT_OFF_PATH,        "PKT_OFF_PATH mismatch");
_Static_assert(offsetof(Packet, payload)     == PKT_OFF_PAYLOAD,     "PKT_OFF_PAYLOAD mismatch");
_Static_assert(sizeof(Packet)                == PKT_STRUCT_SIZE,     "PKT_STRUCT_SIZE mismatch");

typedef struct {
    u32 head;
    u32 count;
    u8  entries[SEEN_CAPACITY][MC_MAX_HASH_SIZE];
} SeenTable;

_Static_assert(offsetof(SeenTable, head)    == SEEN_OFF_HEAD,    "SEEN_OFF_HEAD mismatch");
_Static_assert(offsetof(SeenTable, count)   == SEEN_OFF_COUNT,   "SEEN_OFF_COUNT mismatch");
_Static_assert(offsetof(SeenTable, entries) == SEEN_OFF_ENTRIES, "SEEN_OFF_ENTRIES mismatch");
_Static_assert(sizeof(SeenTable)            == SEEN_STRUCT_SIZE, "SEEN_STRUCT_SIZE mismatch");

typedef struct {
    u8  pub_key[MC_PUB_KEY_SIZE];
    u32 last_seen;
    i8  snr;
    i8  rssi;
    u8  hops;
    u8  flags;
    u8  reserved[8];
} Neighbor;

_Static_assert(sizeof(Neighbor) == NEIGHBOR_STRIDE, "NEIGHBOR_STRIDE mismatch");

typedef struct {
    u8          prv_key[64];
    u8          pub_key[MC_PUB_KEY_SIZE];
    u8          node_name[32];
    u8          admin_pass[16];
    u8          guest_pass[16];
    RadioParams radio;
    i32         lat_udeg;
    i32         lon_udeg;
    u32         rtc_sec;
    u32         uptime_ms;
    u32         rx_count;
    u32         tx_count;
    u32         fwd_count;
    u32         dup_drop_count;
    u32         err_count;
    u8          role;
    u8          max_hops;
    u8          tx_delay_factor;
    u8          board_id;
    u16         batt_mv;
    u16         flags;
    u32         last_admin_ts;
    u32         neighbor_count;
    Neighbor    neighbors[NEIGHBOR_MAX];
    u32         pass_win_ms;
    u16         pass_fails;
    u16         seen_size;
    u8          flood_ttl;
    u8          temp_valid;
    u8          flood_max_unscoped;
    u8          flood_max_advert;
    u8          advert_loc_policy;
    i8          tz_quarter_hrs;
    u16         adc_mult_x1000;  /* MC_ADC_SCALE_LSB is a RAM-only tag on ARM. */
    u16         gps_period_s;
    i16         temp_dc;
    SeenTable   seen;
} NodeState;

_Static_assert(offsetof(NodeState, prv_key)            == NODE_OFF_PRV_KEY,            "NODE_OFF_PRV_KEY");
_Static_assert(offsetof(NodeState, pub_key)            == NODE_OFF_PUB_KEY,            "NODE_OFF_PUB_KEY");
_Static_assert(offsetof(NodeState, node_name)          == NODE_OFF_NAME,               "NODE_OFF_NAME");
_Static_assert(offsetof(NodeState, admin_pass)         == NODE_OFF_ADMIN_PASS,         "NODE_OFF_ADMIN_PASS");
_Static_assert(offsetof(NodeState, guest_pass)         == NODE_OFF_GUEST_PASS,         "NODE_OFF_GUEST_PASS");
_Static_assert(offsetof(NodeState, radio)              == NODE_OFF_RADIO,              "NODE_OFF_RADIO");
_Static_assert(offsetof(NodeState, lat_udeg)           == NODE_OFF_LAT,                "NODE_OFF_LAT");
_Static_assert(offsetof(NodeState, lon_udeg)           == NODE_OFF_LON,                "NODE_OFF_LON");
_Static_assert(offsetof(NodeState, rtc_sec)            == NODE_OFF_RTC_SEC,            "NODE_OFF_RTC_SEC");
_Static_assert(offsetof(NodeState, uptime_ms)          == NODE_OFF_UPTIME_MS,          "NODE_OFF_UPTIME_MS");
_Static_assert(offsetof(NodeState, rx_count)           == NODE_OFF_RX_COUNT,           "NODE_OFF_RX_COUNT");
_Static_assert(offsetof(NodeState, tx_count)           == NODE_OFF_TX_COUNT,           "NODE_OFF_TX_COUNT");
_Static_assert(offsetof(NodeState, fwd_count)          == NODE_OFF_FWD_COUNT,          "NODE_OFF_FWD_COUNT");
_Static_assert(offsetof(NodeState, dup_drop_count)     == NODE_OFF_DUP_COUNT,          "NODE_OFF_DUP_COUNT");
_Static_assert(offsetof(NodeState, err_count)          == NODE_OFF_ERR_COUNT,          "NODE_OFF_ERR_COUNT");
_Static_assert(offsetof(NodeState, role)               == NODE_OFF_ROLE,               "NODE_OFF_ROLE");
_Static_assert(offsetof(NodeState, max_hops)           == NODE_OFF_MAX_HOPS,           "NODE_OFF_MAX_HOPS");
_Static_assert(offsetof(NodeState, tx_delay_factor)    == NODE_OFF_TX_DELAY,           "NODE_OFF_TX_DELAY");
_Static_assert(offsetof(NodeState, board_id)           == NODE_OFF_BOARD_ID,           "NODE_OFF_BOARD_ID");
_Static_assert(offsetof(NodeState, batt_mv)            == NODE_OFF_BATT_MV,            "NODE_OFF_BATT_MV");
_Static_assert(offsetof(NodeState, flags)              == NODE_OFF_FLAGS,              "NODE_OFF_FLAGS");
_Static_assert(offsetof(NodeState, last_admin_ts)      == NODE_OFF_LAST_ADMIN_TS,      "NODE_OFF_LAST_ADMIN_TS");
_Static_assert(offsetof(NodeState, neighbor_count)     == NODE_OFF_NEIGHBOR_COUNT,     "NODE_OFF_NEIGHBOR_COUNT");
_Static_assert(offsetof(NodeState, neighbors)          == NODE_OFF_NEIGHBORS,          "NODE_OFF_NEIGHBORS");
_Static_assert(offsetof(NodeState, pass_win_ms)        == NODE_OFF_PASS_WIN_MS,        "NODE_OFF_PASS_WIN_MS");
_Static_assert(offsetof(NodeState, pass_fails)         == NODE_OFF_PASS_FAILS,         "NODE_OFF_PASS_FAILS");
_Static_assert(offsetof(NodeState, seen_size)          == NODE_OFF_SEEN_SIZE,          "NODE_OFF_SEEN_SIZE");
_Static_assert(offsetof(NodeState, flood_ttl)          == NODE_OFF_FLOOD_TTL,          "NODE_OFF_FLOOD_TTL");
_Static_assert(offsetof(NodeState, temp_valid)         == NODE_OFF_TEMP_VALID,         "NODE_OFF_TEMP_VALID");
_Static_assert(offsetof(NodeState, flood_max_unscoped) == NODE_OFF_FLOOD_MAX_UNSCOPED, "NODE_OFF_FLOOD_MAX_UNSCOPED");
_Static_assert(offsetof(NodeState, flood_max_advert)   == NODE_OFF_FLOOD_MAX_ADVERT,   "NODE_OFF_FLOOD_MAX_ADVERT");
_Static_assert(offsetof(NodeState, advert_loc_policy)  == NODE_OFF_ADVERT_LOC_POLICY,  "NODE_OFF_ADVERT_LOC_POLICY");
_Static_assert(offsetof(NodeState, tz_quarter_hrs)     == NODE_OFF_TZ_QUARTER_HRS,     "NODE_OFF_TZ_QUARTER_HRS");
_Static_assert(offsetof(NodeState, adc_mult_x1000)     == NODE_OFF_ADC_MULT_X1000,     "NODE_OFF_ADC_MULT_X1000");
_Static_assert(offsetof(NodeState, gps_period_s)       == NODE_OFF_GPS_PERIOD_S,       "NODE_OFF_GPS_PERIOD_S");
_Static_assert(offsetof(NodeState, temp_dc)            == NODE_OFF_TEMP_DC,            "NODE_OFF_TEMP_DC");
_Static_assert(offsetof(NodeState, seen)               == NODE_OFF_SEEN,               "NODE_OFF_SEEN");
_Static_assert(sizeof(NodeState)                       == NODE_STRUCT_SIZE,            "NODE_STRUCT_SIZE");

/* Apply a fresh MCU temperature HAL sample: MC_TEMP_INVALID clears validity
 * (preserving temp_dc as last-good), any other sample updates value+validity. */
static inline void mc_node_temp_sample(NodeState *node, i32 temp_dc) {
    if (!node) return;
    if (temp_dc == (i32)MC_TEMP_INVALID) {
        node->temp_valid = 0u;
    } else {
        node->temp_dc    = (i16)temp_dc;
        node->temp_valid = 1u;
    }
}

/* Crypto (ASM) */
void mc_sha256(const u8 *data, u32 len, u8 *out32);
void mc_sha256_init(void *ctx);
void mc_sha256_update(void *ctx, const u8 *data, u32 len);
void mc_sha256_final(void *ctx, u8 *out32);
void mc_hmac_sha256(const u8 *key, u32 key_len, const u8 *msg, u32 msg_len, u8 *out, u32 out_len);
u32  mc_encrypt_then_mac(const u8 *secret32, u8 *dest, const u8 *src, u32 src_len);
i32  mc_mac_then_decrypt(const u8 *secret32, u8 *dest, const u8 *src, u32 src_len);
void mc_ed25519_sign(const u8 *prv64, const u8 *pub32, const u8 *msg, u32 msg_len, u8 *sig64);
u32  mc_ed25519_verify(const u8 *pub32, const u8 *msg, u32 msg_len, const u8 *sig64);
u32  mc_ed25519_key_exchange(const u8 *prv64, const u8 *other_pub32, u8 *shared32);
void mc_ed25519_derive_pub(const u8 *prv64, u8 *pub32);
void mc_ed25519_from_seed(const u8 *seed32, u8 *prv64, u8 *pub32);

/* Radio math */
u32 mc_radio_airtime_ms(const RadioParams *cfg, u32 pkt_len);
u8  mc_radio_dynamic_cr(const RadioParams *cfg, i8 snr_x4);
u32 mc_radio_match_bw_hz(u32 bw_hz);
u32 mc_radio_snap_bw_hz(u32 bw_hz);
u32 mc_radio_est_timeout_ms(const RadioParams *cfg, const Packet *pkt);

/* RTC time math: 1024 Hz counter -> monotonic milliseconds (mod 2^32) */
u32 mc_rtc_to_ms(u32 epoch_ms, u32 counter);

/* Packet wire codec, hash & seen filter */
u32  mc_packet_parse(const u8 *raw, u32 raw_len, Packet *pkt);
i32  mc_packet_encode(const Packet *pkt, u8 *raw255);
void mc_packet_hash(const Packet *pkt, u8 *hash8);
u32  mc_seen_check_add(SeenTable *tbl, const u8 *hash8);
u32  mc_seen_check_add_cap(SeenTable *tbl, const u8 *hash8, u32 cap);
void mc_seen_remove(SeenTable *tbl, const u8 *hash8);

/* Advertisements */
u32 mc_advert_encode_data(u8 adv_type, i32 lat_udeg, i32 lon_udeg, u32 has_loc,
                          const u8 *name, u32 name_len, u8 *out32);
u32 mc_advert_build_packet(const NodeState *node, Packet *pkt);
u32 mc_advert_verify_packet(const Packet *pkt);

/* Mesh router & live radio/packet runtime statistics */
typedef struct {
    i16 noise_floor;    /* signed dBm (0 = unset -> default -115) */
    i16 last_rssi;      /* signed dBm of last received packet */
    i16 last_snr_x4;    /* signed SNR * 4 of last received packet */
    u16 err_events;     /* saturating TX/CAD/duty-cycle/RF error events */
    u32 sent_flood;     /* transmitted FLOOD / TRANSPORT_FLOOD packets */
    u32 sent_direct;    /* transmitted DIRECT / TRANSPORT_DIRECT packets */
    u32 recv_flood;     /* received FLOOD / TRANSPORT_FLOOD packets */
    u32 recv_direct;    /* received DIRECT / TRANSPORT_DIRECT packets */
    u32 direct_dups;    /* duplicate DIRECT packets dropped */
    u32 flood_dups;     /* duplicate FLOOD packets dropped */
    u32 tx_air_secs;    /* accumulated TX airtime (whole seconds) */
    u16 tx_air_ms_rem;  /* TX airtime remainder ms (0..999) */
    u16 rx_air_ms_rem;  /* RX airtime remainder ms (0..999) */
    u32 rx_air_secs;    /* accumulated RX airtime (whole seconds) */
    u32 flood_expired;  /* floods not forwarded due to max_hops / path full */
    u32 resent_direct;  /* subset of sent_direct that were PR #2670 resends */
    u32 air_last_ms;    /* last node->uptime_ms folded into air_elapsed_ms */
    u64 air_elapsed_ms; /* monotonic elapsed ms since boot / last mc_stats_reset */
} McNodeStats;

extern McNodeStats g_node_stats;
extern u32 g_ui_air_tx_permille;
extern u32 g_ui_air_rx_permille;

void mc_stats_reset(NodeState *node);
void mc_stats_note_rx_radio(i16 rssi_dbm, i8 snr_x4, u32 air_ms);
void mc_stats_note_tx_packet(const Packet *pkt, u32 air_ms);
void mc_stats_update_air_ui(const NodeState *node);
void mc_stats_note_rx_err(NodeState *node);
void mc_stats_note_fwd_done(NodeState *node);
void mc_stats_note_err_event(void);
void mc_stats_set_noise_floor(i16 nf_dbm);
/* Only channel-access logic substitutes -115 dBm until measured. */
i16  mc_stats_get_noise_floor(void);
static inline i16 mc_stats_measured_noise_floor(void) { return g_node_stats.noise_floor; }

void mc_mesh_upsert_neighbor(NodeState *node, const u8 *pub32, i8 snr, i8 rssi, u8 flags);
void mc_mesh_set_neighbor_name(const u8 *pub32, const u8 *name, u32 name_len);
const char *mc_mesh_get_neighbor_name(const u8 *pub32);
void mc_mesh_dedup_hash(const Packet *pkt, u8 *hash8);
u32  mc_ack_dedup_check_add(const NodeState *node, const Packet *pkt);
void mc_ack_dedup_remove(const NodeState *node, const Packet *pkt);
void mc_ack_dedup_reset(const NodeState *node);
u32  mc_mesh_route_rx(NodeState *node, Packet *pkt);
/* Split reception accounting from routing only for delayed inbound packets. */
void mc_mesh_note_rx(NodeState *node, const Packet *pkt);
u32  mc_mesh_route_counted_rx(NodeState *node, Packet *pkt);

/* Power saving */
typedef struct {
    u32 sleep_ms_lo;
    u32 sleep_ms_hi;
    u32 wake_count;
    u32 started_ms;
    u32 awake_until_ms;
    u32 last_sof_ms;
    u16 last_sof_num;
    u8  bridge_active;
    u8  prefs_dirty;
    u8  supported;
    u8  usb_active;
    u8  sleep_pct;
    u8  flags;
} PowerSaveState;

_Static_assert(offsetof(PowerSaveState, sleep_ms_lo)    == PS_OFF_SLEEP_MS_LO,    "PS_OFF_SLEEP_MS_LO");
_Static_assert(offsetof(PowerSaveState, sleep_ms_hi)    == PS_OFF_SLEEP_MS_HI,    "PS_OFF_SLEEP_MS_HI");
_Static_assert(offsetof(PowerSaveState, wake_count)     == PS_OFF_WAKE_COUNT,     "PS_OFF_WAKE_COUNT");
_Static_assert(offsetof(PowerSaveState, started_ms)     == PS_OFF_STARTED_MS,     "PS_OFF_STARTED_MS");
_Static_assert(offsetof(PowerSaveState, awake_until_ms) == PS_OFF_AWAKE_UNTIL_MS, "PS_OFF_AWAKE_UNTIL_MS");
_Static_assert(offsetof(PowerSaveState, last_sof_ms)    == PS_OFF_LAST_SOF_MS,    "PS_OFF_LAST_SOF_MS");
_Static_assert(offsetof(PowerSaveState, last_sof_num)   == PS_OFF_LAST_SOF_NUM,   "PS_OFF_LAST_SOF_NUM");
_Static_assert(offsetof(PowerSaveState, bridge_active)  == PS_OFF_BRIDGE_ACTIVE,  "PS_OFF_BRIDGE_ACTIVE");
_Static_assert(offsetof(PowerSaveState, prefs_dirty)    == PS_OFF_PREFS_DIRTY,    "PS_OFF_PREFS_DIRTY");
_Static_assert(offsetof(PowerSaveState, supported)      == PS_OFF_SUPPORTED,      "PS_OFF_SUPPORTED");
_Static_assert(offsetof(PowerSaveState, usb_active)     == PS_OFF_USB_ACTIVE,     "PS_OFF_USB_ACTIVE");
_Static_assert(offsetof(PowerSaveState, sleep_pct)      == PS_OFF_SLEEP_PCT,      "PS_OFF_SLEEP_PCT");
_Static_assert(offsetof(PowerSaveState, flags)          == PS_OFF_FLAGS,          "PS_OFF_FLAGS");
_Static_assert(sizeof(PowerSaveState)                   == 32,                    "PowerSaveState size");

extern PowerSaveState g_ps_state;
extern u8 g_ui_sleep_pct;

void mc_powersave_init(u32 now_ms);
void mc_powersave_note_activity(u32 now_ms, u32 grace_ms);
void mc_powersave_record(u32 slept_ms, u32 now_ms);
u32  mc_powersave_format_stats(u32 now_ms, u8 *out, u32 cap);
u32  mc_powersave_cli(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 cap);

/* Periodic GPS FSM & CLI (v1.19) */
typedef struct {
    u8  enabled;
    u8  hw_on;
    u8  flags;       /* bit0=first_fix_done, bit1=once_active, bit2=sync_needed, bit3=firstfix_set */
    u8  _pad;
    u32 period_s;
    u32 firstfix_s;
    u32 win_start_ms;
    u32 fix_at_ms;
    u32 acq_count;
} GpsCliCfg;

_Static_assert(sizeof(GpsCliCfg) == 24, "GpsCliCfg size");

extern GpsCliCfg g_gps_cli_cfg;

typedef struct {
    i32 lat_udeg;
    i32 lon_udeg;
    i32 alt_mm;
    u32 utc_sec;
    u32 rmc_at_ms;
    u32 fix_at_ms;
    u8  valid;
    u8  sats;
    u8  has_utc;
    u8  last_rmc;
    u32 rmc_cnt;
    u32 gga_cnt;
} GpsState;

_Static_assert(offsetof(GpsState, valid) == 24, "GpsState valid offset");
_Static_assert(sizeof(GpsState) == 36, "GpsState size");

u32 mc_gps_parse_nmea(GpsState *g, const u8 *line, u32 len, u32 now_ms);
u32 mc_gps_get_fresh_utc(const GpsState *g, u32 now_ms);
u32 mc_gps_consume_fresh_utc(const GpsState *g, u32 now_ms, u32 *last_rmc_cnt);
u32 mc_gps_utc_guard(u32 utc, u32 rtc_now, u32 clock_state);

u32 mc_gps_periodic_tick(u32 now_ms, u32 has_valid_fix, u32 time_synced);
u32 mc_v119_gps_cli(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap);

/* Telemetry push subscriptions (v1.19) */
typedef struct {
    u8  pub32[MC_PUB_KEY_SIZE];
    u32 push_tag;
    u32 expiry_sec;
    u8  min_deltas_len;
    u8  shared_login;
    u8  _pad[2];
    u8  min_deltas[24];
    u8  prev_telem[24];
    u32 push_count;
} TelemSub;

_Static_assert(sizeof(TelemSub) == TELEM_SUB_STRIDE, "TelemSub size");

extern TelemSub g_telem_subs[TELEM_SUB_MAX];

void mc_telem_sub_reset(void);
u32  mc_telem_handle_sub(NodeState *node, const u8 *acl_slot, const u8 *payload, u32 pay_len, u8 *reply_after_ts);
u32  mc_telem_handle_unsub(NodeState *node, const u8 *acl_slot, u8 *reply_after_ts);
u32  mc_telem_push_check(NodeState *node, const u8 *lpp_buf, u32 lpp_len,
                         u8 *out_pub32, u8 *out_resp, u32 out_cap);
u32  mc_telem_push_poll(NodeState *node, const u8 *lpp_buf, u32 lpp_len,
                        u32 can_send, Packet *out_pkt);

/* Flash HAL vtable (used by storage_fs, ota, repeater_storage, companion) */
typedef struct {
    i32  (*read)(void *ctx, u32 addr, u8 *buf, u32 len);
    i32  (*write)(void *ctx, u32 addr, const u8 *buf, u32 len);
    i32  (*erase)(void *ctx, u32 addr, u32 len);
    void *ctx;
} FlashOps;

_Static_assert(sizeof(FlashOps) == 16, "FlashOps size");

typedef struct {
    const u8 *roots;
    u32       root_cnt;
    const u8 *owners;
    u32       owner_cnt;
    u8        board_id;
    u8        role_id;
    u16       _pad;
    u32       min_build;
} OtaPolicy;

_Static_assert(sizeof(OtaPolicy) == 24, "OtaPolicy size");

/* Entropy pool behind hal_rng_fill (rng_pool.c) */
void mc_rng_pool_stir(const u8 *data, u32 len);
void mc_rng_pool_extract(u8 *dst, u32 len, u32 extra);

/* Shared secret with a known peer, cached (repeater_admin.c; absent on the companion) */
u32 mc_rptr_peer_secret(const NodeState *node, const u8 *peer_pub32, u8 *secret32) __attribute__((weak));

/* Repeater MCRS storage */
extern OtaPolicy g_rptr_ota_policy;
extern u8  g_rptr_ota_roots[128];
extern u8  g_rptr_ota_owners[128];
extern u8  g_rptr_wifi_ssid[36];
extern u8  g_rptr_wifi_pwd[68];
extern u32 g_rptr_wifi_en;
extern u32 g_rptr_wifi_ps;
extern u32 g_rptr_ble_en;
extern u8  g_rptr_mqtt_iata[16];
extern u32 g_rptr_mqtt_brokers;

u32 mc_repeater_load_mcrs_flash(NodeState *node, const FlashOps *fl, u32 data_base, u8 *scratch_4k);
u32 mc_repeater_save_powersaving(NodeState *node, const FlashOps *fl, u32 data_base, u8 *scratch_4k);
u32 mc_repeater_save_prefs(NodeState *node, const FlashOps *fl, u32 data_base, u8 *scratch_4k);
u32 mc_repeater_save_regions(const FlashOps *fl, u32 data_base, u8 *scratch_4k);
u32 mc_repeater_save_identity(const NodeState *node, const FlashOps *fl, u32 data_base);
u32 mc_repeater_erase_storage(const FlashOps *fl, u32 data_base);
u32 mc_storage_erase_verified(const FlashOps *fl, u32 addr);
/* This bit belongs to pending TX on a companion and pending clock storage on a repeater. */
#define MC_RPTR_CLOCK_DIRTY 0x0800u
u32 mc_repeater_save_clock(NodeState *node, const FlashOps *fl, u32 data_base);
u32 mc_companion_save_channels(const FlashOps *fl, u32 comp_base, u8 *scratch_4k);
u32 mc_companion_load_channels(const FlashOps *fl, u32 comp_base, u8 *scratch_4k);
u32 mc_companion_save_prefs(NodeState *node, const FlashOps *fl, u32 comp_base, u8 *scratch_4k);
u32 mc_companion_load_prefs(NodeState *node, const FlashOps *fl, u32 comp_base, u8 *scratch_4k);

/* v1.19 CLI extensions */
extern u8 g_rptr_ro_pass[16];
extern u8 g_comp_ble_name[32];

u32 mc_v119_pw_conflict(const NodeState *node, const u8 *pw, u32 pw_len, u32 kind);
u32 mc_v119_cli_ext(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap);

/* Repeater CLI, extended CLI & admin ACL */
typedef struct {
    u8  pub32[MC_PUB_KEY_SIZE];
    u8  perm;
    u8  shared_login;
    u8  _pad[2];
    u32 last_ts;
} AdminAclEntry;

_Static_assert(sizeof(AdminAclEntry) == 40, "AdminAclEntry size");

extern u8            g_rptr_owner_info[128];
extern u32           g_rptr_seen_size;
extern u32           g_rptr_flood_ttl;
extern u32           g_rptr_cli_sender_ts;
extern u8            g_rptr_cli_non_serial;
extern u8            g_comp_cli_non_serial;
extern Packet        g_rptr_ts_tx_pkt;
extern u32           g_rptr_ts_tx_ready;
extern u32           g_rptr_admin_cnt;
extern AdminAclEntry g_rptr_admin_acl[16];
extern u8            g_rptr_screen_mode;
extern u8            g_rptr_screen_dirty;
extern u8            g_rptr_hash_dirty;

u32 mc_repeater_cli(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap);
u32 mc_cli_ext(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap);
u32 mc_cli_format_mcep(NodeState *node, u8 *resp, u32 cap);
u32 mc_cli_format_mcep_features(NodeState *node, u8 *resp, u32 cap);
u32 mc_repeater_acl_upsert(const u8 *pub32, u8 perm, u32 last_ts);
u32 mc_repeater_acl_upsert_ex(const u8 *pub32, u8 perm, u32 last_ts, u32 shared_login);
u32 mc_repeater_rx_admin_pkt(NodeState *node, const Packet *pkt,
                             Packet *out_reply_pkt, Packet *out_ack_pkt);

/* Full Console API shared state & modular CLI handlers */
typedef struct {
    u8  inited;
    u8  int_thresh;
    u8  cad_enabled;
    u8  rx_boosted_gain;
    u8  fem_rxgain;
    u8  fem_txgain;
    u8  multi_acks;
    u8  max_resend_attempts;   /* PR #2670: 0..3 direct-route resends (default 2) */
    u8  dyncr;
    u8  loop_detect;           /* 0=off, 1=minimal, 2=moderate, 3=strict */
    u8  advert_interval_2m;    /* minutes / 2 */
    u8  flood_advert_interval; /* hours */
    u8  allow_read_only;
    u8  logging;
    u8  buzzer_quiet;
    u8  hosted_room;
    u8  rtpath;
    u8  gps_interval_h;
    u8  bridge_source_rx;
    u8  bridge_channel;
    u8  fw_mode;               /* 0=off, 1=download, 2=install */
    u8  fw_channel;            /* 0=stable, 1=dev */
    u8  fw_serve;
    u8  fw_root_cnt;
    u8  fw_owner_cnt;
    u8  mqtt_status_cfg;
    u8  mqtt_packets;
    u8  mqtt_tx;
    u8  mqtt_raw;
    u8  time_key_custom;
    u8  erase_req;
    u8  discover_req;
    u8  fw_action_req;         /* 1=check, 2=update, 3=install, 4=rollback */
    u8  net_reboot_req;        /* deferred 3s reboot on Wi-Fi/MQTT/bridge change */
    u16 agc_reset_s;
    u16 batt_cutoff_mv;        /* 0=off, or 2700..3400 mV (default 3000) */
    u16 batt_resume_mv;        /* 0=off (permanent poweroff), or 2800..4100 mV (default 3600) */
    u16 batt_sleep_min;        /* timed deep-sleep check interval in minutes (5..120, default 30) */
    u16 rx_delay_x1000;        /* 0..20000 */
    u16 tx_delay_x1000;        /* 0..2000 */
    u16 direct_tx_delay_x1000; /* 0..2000 */
    u16 bridge_delay_ms;       /* 0..10000 */
    u32 af_x1000;              /* 0..99000 (default 1000 = 1.0 -> 50.0%) */
    u32 bridge_baud;           /* default 115200 */
    u32 ble_pin;               /* 0 or 100000..999999 */
    u32 temp_radio_freq_hz;
    u32 temp_radio_bw_hz;
    u8  temp_radio_sf;
    u8  temp_radio_cr;
    u16 temp_radio_mins;
    u8  fw_source_len;
    u8  fw_source[32];
    char bridge_secret[16];
    char fw_server[64];
    char mqtt_owner[65];
    char mqtt_email[97];
    u8  time_key_pub[32];
    char sensor_descs[8][96];
    u8  sensor_desc_cnt;
    u8  prefs_dirty;
    u8  regions_dirty;
    u8  identity_dirty;
    u8  acl_dirty;
    u8  temp_radio_state;      /* 0=idle, 1=pending_apply, 2=active_revert */
    u8  temp_radio_saved;      /* 1=saved_radio holds original permanent profile */
    u32 temp_radio_deadline_ms;
    u32 discover_tag;          /* last sent discover.neighbors tag */
    u32 discover_ms;           /* uptime when it was sent */
    RadioParams saved_radio;
    /* Companion-only opt-ins. Never inherit the shared/repeater defaults. */
    u8 comp_local_2m, comp_flood_h;
    u8 comp_advert_rearm; /* volatile bit mask; not serialized */
    u8 ble_apply_req;     /* volatile: 0=none, 1=start BLE, 2=stop BLE; not serialized */
    u16 screen_timeout_s; /* auto-off screen timeout in seconds (5..300, default 15) */
    u8  screen_home;      /* favorite/home screen page index (0..pages-1, default 0) */
    u8  acl_ts_dirty;     /* volatile: an admin's last_ts moved since the last ACL save */
    u32 acl_ts_since_ms;  /* volatile: uptime of the first such unsaved command */
    u8  fw_root_off;      /* 1 = the owner unpinned the root on purpose ("set fw.root off") */
    u8  wifi_tcp;         /* Companion opt-in: 1 = serve full Companion protocol on TCP :5000 (default 0) */
} CliPrefs;

#define MC_COMP_ADV_LOCAL 1u
#define MC_COMP_ADV_FLOOD 2u

extern CliPrefs g_cli_prefs;

void mc_cli_prefs_ensure_init(void);
void mc_cli_prefs_reset(void);
const char *mc_cli_board_name(u8 board_id, const char *fallback);
bool mc_cli_is_valid_name(const u8 *s, u32 len);
void mc_cli_fmt_utc(u32 epoch_sec, u8 *out, u32 cap, u32 *pos);
bool mc_cli_parse_u32(const u8 *s, u32 len, u32 *out);
bool mc_cli_ts_plausible(const NodeState *node, u32 sender_ts);
bool mc_cli_is_read_only(const u8 *cmd, u32 len);
bool mc_cli_parse_i32(const u8 *s, u32 len, i32 *out);
bool mc_cli_parse_scaled(const u8 *s, u32 len, u32 scale, u32 *out);
void mc_cli_put_fixed(u8 *out, u32 cap, u32 *pos, u32 val, u32 scale, u32 min_dec);
bool mc_cli_parse_screen_home(const u8 *s, u32 len, u32 is_comp, u8 *out_page);
const char *mc_cli_screen_home_name(u8 page, u32 is_comp);
#define UI_SCREEN_TIMEOUT_DEFAULT_S 15u
#define UI_SCREEN_TIMEOUT_MIN_S     5u
#define UI_SCREEN_TIMEOUT_MAX_S     300u
#define BATT_CUTOFF_DEFAULT_MV  3000u
#define BATT_CUTOFF_MIN_MV      2700u
#define BATT_CUTOFF_MAX_MV      3400u
#define BATT_RESUME_DEFAULT_MV  3600u
#define BATT_RESUME_MIN_MV      2800u
#define BATT_RESUME_MAX_MV      4100u
#define BATT_HYST_MIN_MV        100u
#define BATT_SLEEP_DEFAULT_MIN  30u
#define BATT_SLEEP_MIN_MIN      5u
#define BATT_SLEEP_MAX_MIN      120u
#define BATT_CUTOFF_VALID_MV    1000u
#define BATT_CUTOFF_STRIKES     3u

/* Returns: 0 = OK, 1 = permanent poweroff (resume=off), 2 = timed low-batt deep sleep */
u32  mc_batt_cutoff_check(NodeState *node, u32 batt_mv, u32 ext_powered, u8 *low_streak);
/* Returns 1 if node waking from low-batt timer sleep should go back to sleep. */
u32  mc_batt_resume_should_sleep(u32 batt_mv, u32 ext_powered);
u32  mc_cli_tempradio_tick(NodeState *node, u32 now_ms);
u32  mc_cli_agc_reset_tick(u32 now_ms, u32 *last_ms, void (*set_rx_fn)(void));
u32  mc_cli_build_discover_pkt(const NodeState *node, u32 tag, Packet *out_pkt);
u32  mc_cli_radio_prefs(NodeState *node, u32 serial, u32 is_comp,
                        const u8 *cmd, u32 len, u8 *resp, u32 cap);
u32  mc_cli_gps_ext(NodeState *node, u32 is_comp,
                    const u8 *cmd, u32 len, u8 *resp, u32 cap);
u32  mc_cli_sensor_ext(NodeState *node, const u8 *cmd, u32 len, u8 *resp, u32 cap);

/* Repeater TX queue, txdelay/direct.txdelay, CAD retry, PR #2670 direct resend
 * with echo-cancellation, duty/advert helpers & USB radio log */
#define MC_TXQ_CAP               8u
#define MC_TXQ_SHED_FREE         2u
#define MC_TXQ_FB_ENTRIES        8u
#define MC_TXQ_FB_MAX_MISSES     3u
#define MC_TXQ_FLAG_FW           0x40u /* background firmware request/response */
#define MC_TXQ_FLAG_FWD          0x01u
#define MC_TXQ_FLAG_CHECK_DUTY   0x02u
#define MC_TXQ_FLAG_CHECK_CAD    0x04u
#define MC_TXQ_FLAG_FINAL_HOP    0x08u /* final-hop DIRECT TXT_MSG: 1 ACK-cancellable resend */
#define MC_TXQ_FLAG_NO_RETRY     0x10u /* suppress resend (e.g. terminal-hop TRACE) */

typedef struct {
    Packet pkt;
    u8     hash8[MC_MAX_HASH_SIZE];
    u32    send_at_ms;
    u32    deadline_ms;
    u32    cad_busy_start;   /* per-packet busy-gate start ms (0 = not waiting) */
    u8     flags;
    u8     cad_retries;
    u8     active;
    u8     sending_attempts; /* 0 = primary TX, 1..3 = PR #2670 resend attempt */
    u8     cr;               /* queued packet effective CR (0 = configured base CR) */
} McTxItem;

typedef struct {
    u8 key[4];
    u8 key_len; /* 0 = unused */
    u8 misses;  /* consecutive packets whose 2nd resend fired without echo */
    u8 _pad[2];
} McResendFeedback;

typedef struct {
    McTxItem         items[MC_TXQ_CAP];
    McResendFeedback fb[MC_TXQ_FB_ENTRIES];
    u32            (*resend_busy)(void);
    u32              fw_get_at_ms;
    u8               count;
    u8               fw_cooling;
    u8               _pad[2];
} McTxQueue;

_Static_assert(sizeof(McTxQueue) <= 2560u, "McTxQueue must fit 2560-byte test arenas");

typedef struct {
    u32  (*duty_allow)(void *duty_st, u32 now_ms, u32 airtime_ms, u32 af_x1000);
    u32  (*radio_cad)(void);
    u32  (*radio_tx)(const u8 *buf, u32 len);
    void (*radio_set_rx)(void);
    void (*led_set)(u32 on);
    void (*log_write)(const u8 *buf, u32 len);
} McTxOps;

extern u32 g_rptr_txq_len;

u32  mc_rptr_get_af_x1000(void);
u32  mc_rptr_flood_advert_due(u32 now_ms, u32 last_adv_ms, u8 flood_interval_h);
void mc_txq_init(McTxQueue *q);
void mc_txq_set_resend_busy_cb(McTxQueue *q, u32 (*cb)(void));
void mc_txq_set_rx_busy_cb(u32 (*cb)(u32 now_ms));
void mc_txq_set_rssi_cb(i32 (*cb)(void));
/* Transactional CR transmission: callback must restore configured base CR and RX
 * even on failure. Used only for forwarded packets with a queued dynamic CR. */
void mc_txq_set_tx_cr_cb(u32 (*cb)(const u8 *buf, u32 len, u8 cr));
u32  mc_txq_resend_window_ms(u32 airtime_ms, u8 attempt);
u32  mc_txq_calc_delay_ms(const NodeState *node, const Packet *pkt, u32 route_act, u32 enc_len);
u32  mc_txq_enqueue(McTxQueue *q, NodeState *node, const Packet *pkt,
                    const u8 *hash8, u32 now_ms, u32 delay_ms, u8 flags,
                    void (*log_write)(const u8 *buf, u32 len));
u32  mc_txq_enqueue_direct_ack(McTxQueue *q, NodeState *node, const Packet *pkt,
                               const u8 *hash8, u32 now_ms, u32 base_delay_ms,
                               u8 flags, void (*log_write)(const u8 *buf, u32 len));
u32  mc_txq_cancel_on_rx(McTxQueue *q, const NodeState *node, const Packet *rx_pkt,
                         void (*log_write)(const u8 *buf, u32 len));
u32  mc_txq_cancel_final_hop_ack(McTxQueue *q, void (*log_write)(const u8 *buf, u32 len));
u32  mc_txq_poll(McTxQueue *q, NodeState *node, u32 now_ms, void *duty_st,
                 const McTxOps *ops);
/* Companion TX executor: enforces duty cycle (#19), CAD without consuming duty
 * budget on CAD busy (#27), and counts tx_count only on rc==0 (#20).
 * Returns: 0 = TX OK, 1 = deferred (duty cycle or CAD busy; *out_wait_ms set), 2 = radio/encode error. */
u32  mc_comp_tx_exec(NodeState *node, const Packet *pkt, u32 now_ms, void *duty_st,
                     u32 af_x1000, const McTxOps *ops, u32 *out_wait_ms);

/* Companion TX FIFO queue: preserves deferred packets across new commands (#26)
 * and uses active CLI dutycycle/af setting (#29). */
#define MC_COMP_TXQ_CAP             8u
#define MC_COMP_TXQ_TEXT_MS         60000u
#define MC_COMP_TXQ_ACK_TTL_MS      6000u
#define MC_COMP_TXQ_BUSY_BACKOFF_MS 160u
#define MC_COMP_TXQ_HISTORY         32u
#define MC_COMP_TX_KIND_NORMAL      0u
#define MC_COMP_TX_KIND_TEXT        1u
#define MC_COMP_TX_KIND_ACK         2u
#define MC_COMP_TX_KIND_FW          3u
#define MC_COMP_TX_UNKNOWN          0u
#define MC_COMP_TX_WAITING          1u
#define MC_COMP_TX_SENT             2u
#define MC_COMP_TX_EXPIRED          3u
#define MC_COMP_TX_FAILED           4u

typedef struct {
    Packet items[MC_COMP_TXQ_CAP];
    u32    ack_crc[MC_COMP_TXQ_CAP]; /* expected ACK tag per slot (0 = none), touched on actual TX (#33) */
    u32    send_at_ms[MC_COMP_TXQ_CAP]; /* 0 = ready immediately; else earliest TX uptime_ms */
    u32    queued_at_ms[MC_COMP_TXQ_CAP];
    u32    token[MC_COMP_TXQ_CAP];
    u8     kind[MC_COMP_TXQ_CAP];    /* MC_COMP_TX_KIND_* */
    u32    history_token[MC_COMP_TXQ_HISTORY];
    u8     history_state[MC_COMP_TXQ_HISTORY];
    u8     history_next;
    u8     staged_kind;
    u32    staged_ack;
    u32    staged_token;
    u8     head;
    u8     tail;
    u8     count;
    u8     duty_retries : 7;          /* bounded to 25; keep queue size unchanged */
    u8     cad_pending  : 1;          /* first non-clear scan may occur at millis() == 0 */
    u32    retry_at_ms;
    u32    cad_since_ms;             /* first non-clear scan for the current queue head */
    void  *duty_st;                  /* bound DutyState for read-only queue wait estimation (#33) */
    u8     periodic_head; /* kind bit; periodic adverts enter an empty queue only */
} McCompTxQueue;

void mc_comp_txq_cancel_periodic(McCompTxQueue *q, u32 kinds);

void mc_comp_txq_init(McCompTxQueue *q);
u32  mc_comp_txq_non_ack_full(const McCompTxQueue *q);
u8   mc_comp_txq_status(const McCompTxQueue *q, u32 token);
u32  mc_comp_txq_tracked_ack_pending(const McCompTxQueue *q, u32 ack);
void mc_comp_txq_bind_duty(McCompTxQueue *q, void *duty_st);
u32  mc_comp_txq_est_wait_ms(const McCompTxQueue *q, const NodeState *node, u32 now_ms);
u32  mc_comp_txq_est_timeout_ms(const McCompTxQueue *q, const NodeState *node, const Packet *pkt);
u32  mc_comp_txq_push_fw(McCompTxQueue *q, const Packet *pkt, u32 now_ms);
u32  mc_comp_txq_push(McCompTxQueue *q, const Packet *pkt);
u32  mc_comp_txq_push_delayed(McCompTxQueue *q, const Packet *pkt, u32 now_ms, u32 delay_ms);
u32  mc_comp_txq_push_ack(McCompTxQueue *q, const Packet *pkt, u32 now_ms, u32 delay_ms, u8 multi_acks);
u32  mc_comp_txq_capture_pending(McCompTxQueue *q, NodeState *node, const Packet *staged_pkt);
u32  mc_comp_txq_poll(McCompTxQueue *q, NodeState *node, u32 now_ms, void *duty_st,
                      const McTxOps *ops, const Packet *staged_pkt);
u32  mc_radio_apply_pending(NodeState *node,
                            u32 (*init_fn)(const RadioParams *),
                            u32 (*rx_fn)(void));

void mc_rptr_log_rx(void (*log_write)(const u8 *buf, u32 len),
                    const Packet *pkt, u32 raw_len, i16 rssi_dbm);
void mc_rptr_log_rx_err(void (*log_write)(const u8 *buf, u32 len), i32 code);
void mc_rptr_log_tx_ok(void (*log_write)(const u8 *buf, u32 len),
                       const Packet *pkt, u32 raw_len, u32 air_ms, u32 is_fwd);
void mc_rptr_log_tx_fail(void (*log_write)(const u8 *buf, u32 len),
                         const char *reason, u32 detail);
void mc_rptr_log_tx_skip(void (*log_write)(const u8 *buf, u32 len),
                         const char *reason, u32 wait_ms);

/* Reliable flash persistence retry state (Issue #13) */
typedef struct {
    u32 next_retry_ms;
    u8  fail_streak;
    u8  _pad[3];
} McPersistRetry;

#define RPTR_ACL_TS_SAVE_MS 10000u
void mc_repeater_acl_ts_poll(u32 now_ms, u32 force);
u32 mc_repeater_flush_dirty(NodeState *node, PowerSaveState *ps,
                            const FlashOps *fl, u32 data_base, u8 *scratch_4k,
                            u32 now_ms, McPersistRetry *retry,
                            void (*log_write)(const u8 *buf, u32 len));
u32 mc_companion_flush_prefs(NodeState *node, const FlashOps *fl,
                             u32 comp_base, u8 *scratch_4k,
                             u32 now_ms, McPersistRetry *retry,
                             void (*log_write)(const u8 *buf, u32 len));

bool mc_cli_region_is_loading(void);
void mc_cli_region_load_tick(u32 now_ms);
u32  mc_cli_region_load_line(const u8 *line, u32 len, u8 *resp, u32 cap);
u32  mc_cli_region_cmd(NodeState *node, const u8 *cmd, u32 len, u8 *resp, u32 cap);
u32  mc_cli_region_serialize(u8 *out, u32 cap);
u32  mc_cli_region_deserialize(const u8 *in, u32 len);
void mc_cli_region_reset(void);
u32  mc_cli_region_allows_flood(const Packet *pkt);

u32  mc_cli_bridge_cmd(NodeState *node, const u8 *cmd, u32 len, u8 *resp, u32 cap);
u32  mc_cli_wifi_mqtt_cmd(NodeState *node, u32 is_comp,
                          const u8 *cmd, u32 len, u8 *resp, u32 cap);
u32  mc_wifi_autostart_tick(u32 now_ms, u32 *state,
                            i32 (*start_sta_fn)(const u8 *ssid, u32 ssid_len,
                                                const u8 *pwd, u32 pwd_len));
u32  mc_cli_fw_ota_cmd(NodeState *node, u32 serial, u32 is_comp,
                       const u8 *cmd, u32 len, u8 *resp, u32 cap);

/* ============================================================================
 * Canonical P4a Proto / Storage / LPP / Bridge / Room / MCEP ABIs (All 3 ISAs)
 * ============================================================================ */

/* Storage, Log, Crash Record & Noise Floor (src/proto/storage_fs.c) */
typedef struct {
    u32 start_addr;
    u32 end_addr;
    u32 head_addr;
    u32 next_seq;
    u32 latest_start;
    u32 latest_end;
    u32 commit_addr;
    u32 commit_end;
} McLogState;

typedef struct {
    u32 magic;
    u32 code;
    u32 pc;
    u32 lr;
    u32 cfsr;
    u32 extra;
    u32 release;
    u32 _pad;
} McCrashRecord;

extern McCrashRecord g_crash_record;

u32  mc_log_append_safe(const FlashOps *fl, McLogState *st, const u8 *data, u32 len);
i32  mc_log_read_latest(const FlashOps *fl, u32 start_addr, u32 end_addr, u8 *out, u32 out_cap);
i32  mc_log_find_latest_addr(const FlashOps *fl, u32 start_addr, u32 end_addr, u32 *out_data_addr);
/* addr is the first of two 4 KiB Clock sectors, scratch is one sector. */
u32  mc_storage_load_clock(const FlashOps *fl, u32 addr, u8 *scratch);
u32  mc_storage_save_clock(const FlashOps *fl, u32 addr, u8 *scratch, u32 epoch);
u32  mc_storage_save_pair_safe(const FlashOps *fl, u32 sec_a, u32 sec_b, const u8 *data, u32 len);
i32  mc_storage_load_pair_safe(const FlashOps *fl, u32 sec_a, u32 sec_b, u8 *out, u32 out_cap);
u32  mc_storage_log_append_stream(const FlashOps *fl, u32 start_addr, u32 end_addr, u32 len,
                                  void (*read_fn)(void *sctx, u32 offset, u8 *dst, u32 len),
                                  void *sctx);
i32  mc_storage_log_find_latest(const FlashOps *fl, u32 start_addr, u32 end_addr, u32 *out_data_addr);
u32  mc_lfs_read_upstream_key(const u8 *lfs, u32 size, u8 *out_pub32, u8 *out_prv64);
void mc_crash_record(McCrashRecord *rec, u32 code, u32 pc, u32 lr, u32 cfsr, u32 extra, u32 release);
u32  mc_crash_format(const McCrashRecord *rec, u8 *out, u32 out_cap);

/* CayenneLPP & I2C Sensor Decoders (src/proto/lpp_sensors.c) */
typedef struct {
    u8  i2c_addr;
    u8  reg_addr;
    u8  width;
    u8  flags;
    i32 scale_num;
    i32 scale_den;
    i32 offset;
    u8  lpp_kind;
    u8  channel;
    u8  _pad[6];
} SensorDesc;

/* Channel 1 is the board itself. A zero from the battery HAL means no
 * sample (e.g. no ADC on XIAO C6), not a 0 V measurement. External
 * sensors may legitimately report zero and are appended separately. */
static inline u32 mc_node_telem_lpp(const NodeState *node, u8 *dst, u32 cap) {
    u32 pos = 0u;
    if (node->batt_mv != 0u && cap >= 4u) {
        dst[0] = 1u;
        dst[1] = LPP_VOLTAGE;
        mc_wr_be16(dst + 2u, (u16)mc_udiv32((u32)node->batt_mv + 5u, 10u));
        pos = 4u;
    }
    if (node->temp_valid && cap - pos >= 4u) {
        dst[pos] = 1u;
        dst[pos + 1u] = LPP_TEMPERATURE;
        mc_wr_be16(dst + pos + 2u, (u16)node->temp_dc);
        pos += 4u;
    }
    return pos;
}

u32 mc_lpp_add_temp(u8 *b, u32 cap, u32 pos, u8 ch, i32 t10);
u32 mc_lpp_add_hum(u8 *b, u32 cap, u32 pos, u8 ch, u32 h2);
u32 mc_lpp_add_baro(u8 *b, u32 cap, u32 pos, u8 ch, u32 p10);
u32 mc_lpp_add_volt(u8 *b, u32 cap, u32 pos, u8 ch, i32 mv);
u32 mc_lpp_add_curr(u8 *b, u32 cap, u32 pos, u8 ch, i32 ma);
u32 mc_lpp_add_power(u8 *b, u32 cap, u32 pos, u8 ch, i32 w);
u32 mc_lpp_add_gps(u8 *b, u32 cap, u32 pos, u8 ch, i32 lat_udeg, i32 lon_udeg, i32 alt_mm);
u32 mc_sensor_decode_ina219(const u8 *regs6, u16 cfg, i32 *out3);
u32 mc_sensor_decode_ina226(const u8 *regs6, u16 die_id, u16 cfg, i32 *out3);
u32 mc_sensor_decode_bme280(const u8 *cal33, const u8 *d8, i32 *out4);
u32 mc_sensor_decode_sht3x_4x(const u8 *raw6, u32 is_sht4x, i32 *out2);
u32 mc_sensor_decode_ds3231(const u8 *cal7, u8 ctrl, u8 status, u32 *out_epoch);
u32 mc_sensor_eval_descriptor(const SensorDesc *desc, const u8 *raw, u32 raw_len, i32 *out_val);

/* ESP-NOW Bridge, Fletcher-16, WebSocket & Base64url (src/proto/bridge_net.c) */
typedef struct {
    SeenTable seen;
    u32       sec_len;
    u8        secret[32];
} McBridgeState;

u16  mc_fletcher16(const u8 *data, u32 len);
void mc_bridge_init(McBridgeState *b, const u8 *sec, u32 slen);
i32  mc_bridge_wrap(McBridgeState *b, const Packet *pkt, u8 *out, u32 cap);
u32  mc_bridge_unwrap(McBridgeState *b, const u8 *frame, u32 flen, Packet *out_pkt);
u32  mc_ws_frame_encode(u8 opcode, const u8 *pay, u32 plen, const u8 *mask4, u8 *out, u32 cap);
u32  mc_base64url_encode(const u8 *src, u32 len, u8 *dst);

/* Regions & Room Server (src/proto/region_room.c) */
typedef struct {
    u8  wildcard_flags;
    u8  count;
    u16 _pad;
    struct {
        u8  key16[16];
        u16 code;
        u8  flags;
        u8  active;
    } slots[16];
} McRegionTable;

typedef struct {
    u8  pub_key[32];
    u32 sync_since;
    u32 pending_ack;
    u32 push_ts;
    u8  perm;
    u8  failures;
    u8  _pad[2];
} McRoomSub;

typedef struct {
    u32 author_pub4;
    u32 timestamp;
    u32 text_len;
    u8  text[152];
} McRoomPost;

typedef struct {
    u32        next_post;
    u32        post_count;
    u32        sub_count;
    u32        push_count;
    u32        clock_sec;
    McRoomSub  subs[8];
    McRoomPost posts[16];
} McRoomState;

void mc_region_transport_key(const u8 *name, u32 len, u8 *key16);
u16  mc_region_transport_code(const u8 *name, u32 len);
u16  mc_region_pkt_code(const u8 *key16, const Packet *pkt);
u32  mc_region_table_add(McRegionTable *tbl, const u8 *name, u32 len, u8 flags);
u32  mc_region_filter_check(const McRegionTable *tbl, const Packet *pkt);
void mc_room_init(McRoomState *r, const u8 *seed32);
u32  mc_room_add_sub(McRoomState *r, const u8 *pub32, u8 perm);
u32  mc_room_handle_post(McRoomState *r, const u8 *author32, u32 ts, const u8 *text, u32 text_len);
u32  mc_room_push_next(McRoomState *r, u32 sub_idx, u8 *out, u32 out_cap);
u32  mc_room_ack_push(McRoomState *r, u32 ack);
u32  mc_room_cli(McRoomState *r, u32 now_sec, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap);

/* MCEP v4, ACK Table, ACL & Flood Guard (src/proto/mcep_ext.c) */
void mc_ack_table_init(void *tbl);
void mc_mcep_queue_reset(void);
void mc_acl_clear(void);
u32  mc_acl_add(const u8 *pub6, u8 perm);
void mc_flood_guard_init(void *fg);
extern u32 g_mcep_acl_count;
extern u32 g_mcep_last_dgram_len;
extern u8  g_mcep_last_dgram[192];

u32  mc_cli_fmt_cpu_diag(u8 *out, u32 cap);

#endif /* MC_CORE_H */
