/* ============================================================================
 * MeshCore Freestanding C — Companion Protocol v14 Internal Header
 * Shared structs, constants, state externs & helpers for comp_*.c.
 * ============================================================================ */
#ifndef MC_COMP_H
#define MC_COMP_H

#include "mc_core.h"

#define COMP_FW_VER_CODE        14u
#define COMP_CONN_STRIDE        36u

_Static_assert((COMP_MSGQ_SLOTS & (COMP_MSGQ_SLOTS - 1u)) == 0u, "COMP_MSGQ_SLOTS power of two");

typedef struct {
    u8  used;
    u8  hash;
    u8  _pad[2];
    u8  name[32];
    u8  secret[32];
} CompChannel;

_Static_assert(sizeof(CompChannel) == COMP_CHAN_STRIDE, "CompChannel size");

typedef struct {
    u8  pub_key[32];
    u8  name[32];
    u8  type;
    u8  flags;
    u8  out_path_len;
    u8  _pad;
    u8  out_path[64];
    u32 last_advert_ts;
    u32 lastmod;
    i32 out_lat;
    i32 out_lon;
    u32 out_path_ts; /* RTC sec when out_path was last accepted (PR #2569 10s stickiness) */
} CompContact;

_Static_assert(offsetof(CompContact, pub_key)        == 0,   "CompContact pub_key");
_Static_assert(offsetof(CompContact, name)           == 32,  "CompContact name");
_Static_assert(offsetof(CompContact, type)           == 64,  "CompContact type");
_Static_assert(offsetof(CompContact, flags)          == 65,  "CompContact flags");
_Static_assert(offsetof(CompContact, out_path_len)   == 66,  "CompContact out_path_len");
_Static_assert(offsetof(CompContact, out_path)       == 68,  "CompContact out_path");
_Static_assert(offsetof(CompContact, last_advert_ts) == 132, "CompContact last_advert_ts");
_Static_assert(offsetof(CompContact, lastmod)        == 136, "CompContact lastmod");
_Static_assert(offsetof(CompContact, out_lat)        == 140, "CompContact out_lat");
_Static_assert(offsetof(CompContact, out_lon)        == 144, "CompContact out_lon");
_Static_assert(sizeof(CompContact)                   == COMP_CONT_STRIDE, "CompContact size");

typedef struct {
    u16 len;
    u8  data[COMP_MAX_FRAME_SIZE];
    u8  ui_pending;
    u8  _pad;
} CompMsgQSlot;

_Static_assert(sizeof(CompMsgQSlot) == COMP_MSGQ_STRIDE, "CompMsgQSlot size");

typedef struct {
    u32 ts;
    u8  from[32];
    u8  text[192];
} CompUiMsg;

_Static_assert(offsetof(CompUiMsg, ts)   == UI_MSG_OFF_TS,   "CompUiMsg ts");
_Static_assert(offsetof(CompUiMsg, from) == UI_MSG_OFF_FROM, "CompUiMsg from");
_Static_assert(offsetof(CompUiMsg, text) == UI_MSG_OFF_TEXT, "CompUiMsg text");
_Static_assert(sizeof(CompUiMsg)         == UI_MSG_SLOT_STRIDE, "CompUiMsg size");

typedef struct {
    u8  pub_key[32];
    u32 last_act;
} CompConn;

_Static_assert(sizeof(CompConn) == COMP_CONN_STRIDE, "CompConn size");

typedef struct {
    u8  pub7[7];
    u8  path_len;
    u32 recv_ts;
    u8  path[64];
} CompAdvPath;

_Static_assert(sizeof(CompAdvPath) == COMP_ADV_PATH_STRIDE, "CompAdvPath size");

typedef struct {
    u8  pub_key[32];
    u16 len;
    u8  raw[COMP_BLOB_STRIDE - MC_PUB_KEY_SIZE - sizeof(u16) - sizeof(u32)];
    u32 advert_ts;
} CompBlob;

/* Canonical flood header and path, then the complete signed advert. */
_Static_assert(sizeof(((CompBlob *)0)->raw) >=
               2u + MC_MAX_PATH_SIZE + MC_PUB_KEY_SIZE + sizeof(u32) +
               MC_SIGNATURE_SIZE + MC_MAX_ADVERT_DATA_SIZE, "CompBlob advert capacity");

_Static_assert(sizeof(CompBlob) == COMP_BLOB_STRIDE, "CompBlob size");

typedef struct {
    u8  *buf;
    u32  pos;
    u32  cap;
} CompWriter;

/* ---- Public & internal globals (defined in comp_state.c & comp_storage.c) ---- */
extern u8           g_comp_scope_name[32];
extern u8           g_comp_scope_key[16];
extern u8           g_comp_send_scope[16];
extern u8           g_comp_send_unscoped;
extern u8           g_comp_hash_mode;
extern u32          g_comp_app_ver;
extern u32          g_comp_ch_inited;
extern CompChannel  g_comp_channels[COMP_MAX_CHANNELS];
extern u32          g_comp_channels_dirty;

#define COMP_LINK_NONE   0u
#define COMP_LINK_SERIAL 1u
#define COMP_LINK_BLE    2u

extern u32          g_comp_contact_cnt;
extern u32          g_comp_contact_iter;
extern u32          g_comp_contact_since;
extern u32          g_comp_contact_max_ts;
extern u32          g_comp_contact_floor;
extern u8           g_comp_active_link;
extern u8           g_comp_iter_owner;
extern u32          g_comp_iter_session;
extern u8           g_comp_contacts_load_err;
extern CompContact  g_comp_contacts[COMP_MAX_CONTACTS];

extern u32          g_msgq_head;
extern u32          g_msgq_count;
extern CompMsgQSlot g_msgq_slots[COMP_MSGQ_SLOTS];

typedef struct {
    u8  is_archive;
    u8  has_hash;
    u8  _pad[2];
    u32 spool_seq;
    u8  pkt_hash8[8];
} CompMsgQMeta;

extern CompMsgQMeta g_msgq_meta[COMP_MSGQ_SLOTS];
u32  mc_companion_msgq_free_slots(void);
u32  mc_companion_msgq_archive_count(void);
u32  mc_companion_push_msg_ex(const u8 *body, u32 body_len,
                              u32 is_archive, u32 spool_seq, const u8 *pkt_hash8);

extern Packet       g_comp_tx_pkt;
extern McCompTxQueue g_comp_txq;

extern u32          g_ui_msg_count;
extern CompUiMsg    g_ui_msg_ring[UI_MSG_RING_SLOTS];
extern u8           g_last_msg_from[32];
extern u8           g_last_msg_text[192];
extern u32          g_last_msg_ts;

extern u32          g_comp_last_unique_ts;
extern u32          g_comp_rx_delay_ms;
extern u32          g_comp_airtime_milli;
extern u32          g_comp_pending_login;
extern u32          g_comp_pending_status;
extern u32          g_comp_pending_telem;
extern u32          g_comp_pending_disc;
extern u32          g_comp_pending_req;
extern u32          g_comp_conn_cnt;
extern CompConn     g_comp_conns[COMP_MAX_CONNS];
extern u32          g_comp_adv_path_cnt;
extern CompAdvPath  g_comp_adv_paths[COMP_MAX_ADV_PATHS];
extern u32          g_comp_blob_cnt;
extern CompBlob     g_comp_blobs[COMP_MAX_BLOBS];
extern u32          g_comp_sign_len;
extern u8           g_comp_sign_buf[COMP_MAX_SIGN_LEN];
extern u8           g_comp_fg_state[912] __attribute__((aligned(4)));
extern u8           g_comp_sign_active;
extern u8           g_comp_manual_add;
extern u8           g_comp_telem_modes;
extern u8           g_comp_led_en;
extern u8           g_comp_buzzer_en;
extern u8           g_comp_gps_en;
extern u8           g_comp_screen_mode;
extern u8           g_comp_autoadd_hops;
extern u8           g_comp_screen_dirty;
extern u8           g_comp_multi_acks;
extern u8           g_comp_fg_en;
extern u8           g_comp_fw_auto;
extern u8           g_comp_fw_chan;
extern u8           g_ui_ota_chk;
extern u8           g_ui_adv_feedback;
extern u8           g_ota_chk_ctx[64] __attribute__((aligned(4)));

extern u32          g_comp_ble_pin;
extern u32          g_comp_pin;          /* alias for g_comp_ble_pin (Xtensa app_companion.S) */
extern u32          g_comp_pin_dirty;
extern u32          g_comp_name_dirty;
extern u8           g_comp_explicit_save_req;
extern u32          g_comp_contacts_dirty;
extern u8           g_comp_identity_dirty;
extern u32          g_comp_mcrs_base;
extern u32          g_comp_mcrs_size;
extern u32          g_comp_mclg_off;
extern u32          g_comp_mcrs_lent;
extern u32          g_comp_bonds_len;
extern u8           g_comp_bonds_buf[200];
extern u8           g_comp_autoadd_cfg;
extern u8           g_comp_ui_show_clock;
extern u8           g_comp_ts_dirty;
extern u8           g_comp_gps_dirty;
extern u8           g_comp_rx_consumed;
extern u32          g_comp_ack_delay_ms;
extern i32          g_comp_tz_sec;

extern OtaPolicy    g_comp_ota_policy;
extern u8           g_comp_ota_roots[128];
extern u8           g_comp_ota_owners[128];

/* ---- Public Companion API ---- */
void mc_companion_record_ui_msg(u32 ts, const u8 *from_cstr,
                                const u8 *text_ptr, u32 text_len);
void cmp_fmt_short_hex(const u8 *pub2, u8 *dst32);
void mc_companion_set_channel(u32 idx, const u8 *name, const u8 *key, u32 key_len);
void mc_companion_init_channels(void);
u32  mc_companion_push_msg(const u8 *body, u32 body_len);
u32  mc_companion_pop_msg(u8 *out_body);
u32  mc_companion_send_next_msg(u32 (*queue)(const u8 *, u32));
void mc_companion_ble_sync_request(u32 now_ms, u32 (*send)(const u8 *, u32));
u32  mc_companion_ble_sync_poll(u32 now_ms, u32 (*send)(const u8 *, u32));
void mc_companion_ble_sync_cancel(void);
extern u8 g_comp_ble_msg_sync_pending;
#if defined(ARCH_ARM) && defined(ROLE_COMPANION) && defined(TARGET_BOARD_T096)
#define MC_COMP_T096_BADGE 1
u32  mc_companion_ui_pending_messages(void);
void mc_companion_ui_mark_seen(void);
u32  mc_companion_send_legacy_next(u32 (*queue)(const u8 *, u32));
#endif
void mc_companion_apply_flood_scope(Packet *pkt);
u32  cmp_build_self_advert(NodeState *node, Packet *pkt, u32 flood, u32 automatic);
void mc_companion_periodic_advert_poll(NodeState *node, u32 now_ms, Packet *scratch, u32 inhibit);

u32  mc_companion_handle_frame(NodeState *node, const u8 *in_frame, u32 in_len,
                               u8 *out_frame, u32 out_cap);
u32  mc_companion_poll_iter_frame(u8 *out_frame);
u32  mc_companion_poll_iter_for_link(u8 link, u8 *out_frame, u32 (*send_fn)(const u8 *, u32));
void mc_companion_cancel_iter(u8 owner);
u32  mc_companion_rx_packet(NodeState *node, const Packet *rx_pkt,
                            u8 *out_push_frame, Packet *out_ack_pkt);
/* Zero for a stored or already known advert, otherwise a Companion error code. */
u8 mc_companion_upsert_advert(NodeState *node, const Packet *pkt);

void mc_companion_note_advert(const NodeState *node);
u32  mc_companion_ota_check_poll(NodeState *node);
u32  mc_companion_ota_check_trigger(NodeState *node, void *ota_sess, Packet *out_pkt);
u32  mc_companion_ota_check_rx(NodeState *node, const Packet *pkt);

u32  mc_companion_find_pub_by_prefix6(const u8 *prefix6, u8 *out_pub32);
u32  mc_companion_save_identity(const NodeState *node, const FlashOps *fl, u32 comp_base);
u32  mc_companion_save_channels(const FlashOps *fl, u32 comp_base, u8 *scratch_4k);
u32  mc_companion_load_channels(const FlashOps *fl, u32 comp_base, u8 *scratch_4k);
u32  mc_companion_clock_due(const NodeState *node, u32 now_ms);
void mc_companion_checkpoint_clock(const NodeState *node, const FlashOps *fl,
                                   u32 base, u8 *scratch, u32 now_ms);
u32  mc_companion_save_contacts(const FlashOps *fl, u32 comp_base, u32 comp_size);
u32  mc_companion_load_contacts(const FlashOps *fl, u32 comp_base, u32 comp_size, u8 *scratch_4k);
#if defined(ARCH_ARM)
u32 mc_identity_decode(const u8 *record, u32 public_first, u8 *private_out, u8 *public_out);
u32 mc_identity_read_pair(const FlashOps *ops, u32 base, u8 *out, u32 historical);
u32 mc_identity_read_lfs(const u8 *flash, u32 len, u8 *out);
u32 mc_identity_proven_blank(const FlashOps *ops, u32 start, u32 len);
u32 mc_promicro_companion_identity_boot(NodeState *node, const FlashOps *fl, u8 *scratch,
                                       u32 *out_fem_lna, const u8 *lfs, u32 lfs_size,
                                       void (*rng_fill)(u8 *, u32));

u32  mc_companion_load_mcrs_flash(NodeState *node, const FlashOps *fl,
                                  u8 *scratch_4k, u32 *out_fem_lna);
u32  mc_companion_lnt_take_back(NodeState *node, const FlashOps *fl, u8 *scratch_4k);
#else
u32  mc_companion_load_mcrs_flash(NodeState *node, const FlashOps *fl,
                                  u32 comp_base, u32 comp_size, u8 *scratch_4k);
#endif

/* ---- Internal helpers shared across comp_*.c ---- */
void cmp_put8(CompWriter *w, u8 b);
void cmp_put16(CompWriter *w, u16 v);
void cmp_put32(CompWriter *w, u32 v);
void cmp_put_bytes(CompWriter *w, const u8 *src, u32 len);
void cmp_put_padded(CompWriter *w, const u8 *src, u32 total_len);
void cmp_put_str_padded(CompWriter *w, const char *s, u32 total_len);
void cmp_put_dec_u32(CompWriter *w, u32 v);

u32  cmp_path_bytes(u8 path_len, u32 *valid_out);
u32  cmp_unique_ts(const NodeState *node);
void cmp_mark_own_pkt(NodeState *node, const Packet *pkt);
void cmp_touch_contact(CompContact *c, u32 rtc_sec);
i32  cmp_lookup_peer_slot(const NodeState *node, const u8 *pfx, u32 pfx_len,
                          u8 *out_pub32, u8 *out_name32, CompContact **out_slot);
/* Replay guard for remote CLI: newest accepted sender_ts per admin, kept across reboots.
 * An evicted admin's timestamp raises the common floor, so eviction never re-opens a replay. */
#define COMP_RCLI_ADMINS 4u
typedef struct {
    u8  pub6[6];
    u8  _pad[2];
    u32 ts;     /* 0 = free slot */
} CompRcliSeen;
extern CompRcliSeen g_comp_rcli_seen[COMP_RCLI_ADMINS];
extern u32          g_comp_rcli_floor;
u32  cmp_rcli_accept(const u8 *pub32, u32 sender_ts);
void cmp_rcli_forget(const u8 *pub32, u32 rtc_sec);
u32  cmp_route_to_contact(NodeState *node, Packet *pkt, const CompContact *slot);
u32  mc_companion_exec_cli(NodeState *node, const u8 *cmd, u32 cmd_len,
                           u8 *out_reply, u32 out_cap, u32 is_remote);
void cmp_clear_pending_reqs(void);
void cmp_conn_upsert(const u8 *pub32, u32 ts);
void cmp_adv_path_save(const u8 *pub7, u8 path_len, u32 ts, const u8 *path);
void cmp_blob_put(const u8 payload[static MC_PUB_KEY_SIZE + 4u], const u8 *raw, u32 raw_len);
u32  cmp_blob_get(const u8 *pub32, const u8 **out_raw);
u32  mc_comp_wifi_autostart_tick(u32 now_ms, u32 *started_flag,
                                 i32 (*start_sta_fn)(const u8 *ssid, u32 ssid_len,
                                                     const u8 *pwd, u32 pwd_len));

/* ---- Weak cross-module hooks ---- */
extern i32  mc_storage_load_pair_safe(const FlashOps *fl, u32 a, u32 b, u8 *out, u32 cap) __attribute__((weak));
extern i32  mc_log_find_latest_addr(const FlashOps *fl, u32 start_addr, u32 end_addr, u32 *out_data_addr) __attribute__((weak));
extern u32  mc_mcep_handle_cmd(NodeState *node, const u8 *in, u32 in_len, u8 *out, u32 out_cap) __attribute__((weak));
extern u32  mc_mcep_push_peer_data(const u8 *frame, u32 len) __attribute__((weak));
extern u32  mc_mcep_queue_peer_data(const u8 *frame, u32 len) __attribute__((weak));
extern void mc_ack_table_add(void *tbl, u32 ack_crc, u32 now_ms, const u8 *peer_pfx6) __attribute__((weak));
extern u32  mc_ack_table_touch(void *tbl, u32 ack_crc, u32 now_ms) __attribute__((weak));
extern u32  mc_ack_table_match(void *tbl, u32 ack_crc, u32 *out_sent_ms, u8 *out_pfx6) __attribute__((weak));
extern u32  mc_ack_table_match_ex(void *tbl, u32 ack_crc, u32 *out_sent_ms, u8 *out_pfx6) __attribute__((weak));
extern u32  mc_timesync_rx_packet(NodeState *node, const Packet *pkt) __attribute__((weak));
extern u32  mc_timesync_build_req(NodeState *node, Packet *out_pkt) __attribute__((weak));
extern void mc_timesync_note_set(NodeState *node, u32 state) __attribute__((weak));
extern u32  mc_timesync_get_mode(void) __attribute__((weak));
extern void mc_timesync_set_mode(u32 mode) __attribute__((weak));
extern u32  mc_timesync_get_clock_state(void) __attribute__((weak));
extern void mc_timesync_set_key(const u8 *key32) __attribute__((weak));
extern void mc_timesync_learn_pub(const u8 *pub32) __attribute__((weak));
extern u32  mc_ota_handle_req(void *sess, u8 req_type, const u8 *req, u32 req_len, u8 *resp, u32 resp_cap) __attribute__((weak));
extern u32  hal_sensors_poll_lpp(u8 *out, u32 cap, u32 cur_len) __attribute__((weak));
extern u32  mc_v119_cli_ext(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap) __attribute__((weak));
extern u32  mc_flood_guard_peer_data(void *fg, const u8 *pub32, u32 ts, u32 app_id, const u8 *pay, u32 plen) __attribute__((weak));
extern u32  mc_flood_guard_peer_dup(void *fg, const u8 *pub32, u32 ts, u32 app_id, const u8 *pay, u32 plen) __attribute__((weak));
extern u32  mc_flood_guard_peer_is_seen(void *fg, const u8 *pub32, u32 ts, u32 app_id, const u8 *pay, u32 plen) __attribute__((weak));
extern void mc_flood_guard_peer_mark_seen(void *fg, const u8 *pub32, u32 ts, u32 app_id, const u8 *pay, u32 plen) __attribute__((weak));
extern u32  mc_flood_guard_check(void *fg, u32 mode, u32 now_ms, const u8 *arg1, u32 arg2) __attribute__((weak));

extern u8   g_ui_ota_src[24] __attribute__((weak));
extern u8   g_ui_ota_ver[32] __attribute__((weak));
extern u8   g_ui_gps_valid __attribute__((weak));

#endif /* MC_COMP_H */
