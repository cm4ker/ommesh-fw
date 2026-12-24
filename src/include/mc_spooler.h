/* ============================================================================
 * MeshCore Freestanding C — MCSP v2.1 Offline Catch-Up / Spooler Header
 * Zero-heap, Tri-ISA (ARM / RV32 / Xtensa) normative pilot implementation.
 * ============================================================================ */
#ifndef MC_SPOOLER_H
#define MC_SPOOLER_H

#include "mc_core.h"

#define SPOOL_SECTOR_SIZE       4096u
#define SPOOL_ZONE_GRP          0u
#define SPOOL_ZONE_DM           1u
#define SPOOL_IDX_CAP           256u  /* per-instance RAM index slots (12B each = 3 KiB) */
#define SPOOL_SESS_MAX          8u
#define SPOOL_RECENT_TAGS       8u
#define SPOOL_LIVE_PKT_CAP      512u  /* live RX + own TX hashes (4 KiB, never overwritten by archive) */
#define SPOOL_LIVE_DM_CAP       64u   /* live DM content dedup (1 KiB, never overwritten by archive) */
#define SPOOL_DELIV_PKT_CAP     64u   /* archived ingest hashes (with spool_seq for eviction rollback) */
#define SPOOL_DELIV_DM_CAP      32u   /* archived DM content dedup (with spool_seq for eviction rollback) */
#define SPOOL_CURSOR_SLOTS      4u
#define SPOOL_DEFERRED_MAX      4u
#define SPOOL_PENDING_RX_CAP    8u
#define MCSP_PAGE_MAX_ITEMS     6u
#define MCSP_INDEX_MAX_ITEMS    25u
#define MCSP_FETCH_MAX_SEQS     16u
#define MCSP_INDEX_HASH_LEN     5u

/* Unified Flash callbacks (4096 B sectors, 4-byte aligned reads/writes) */
typedef struct {
    u32 (*read)(void *ctx, u32 addr, u8 *out, u32 len);
    u32 (*write)(void *ctx, u32 addr, const u8 *data, u32 len);
    u32 (*erase_sector)(void *ctx, u32 addr);
    void *ctx;
} SpoolFlashOps;

/* Exact 32-byte NOR Flash record header (LE, magic written LAST for commit) */
typedef struct {
    u32 magic;       /* +0  0x5053434D ("MCSP" LE) */
    u32 seq_id;      /* +4  unified monotonic per-epoch seq (>0) */
    u32 rx_ts;       /* +8  Unix sec if clock_qual>=2 else uptime_s */
    u16 boot_gen;    /* +12 monotonic boot counter */
    u8  clock_qual;  /* +14 0=uptime, 1=unverified_rtc, 2=timesync */
    u8  flags;       /* +15 bit0=zone_dm; bits1..7=0 */
    u8  ptype;       /* +16 MC_PT_TXT_MSG(2) | MC_PT_GRP_TXT(5) */
    u8  tag0;        /* +17 dst_hash (DM) | ch_hash (GRP) */
    u8  tag1;        /* +18 src_hash (DM) | 0 */
    u8  payload_len; /* +19 1..184 */
    u8  pkt_hash8[8];/* +20 8-byte packet hash (type + raw_payload) */
    u32 crc32;       /* +28 IEEE CRC-32 over [+4..+27] + raw_payload[0..len-1] */
} SpoolFlashHdr;

_Static_assert(sizeof(SpoolFlashHdr) == MCSP_FLASH_HDR_SIZE, "SpoolFlashHdr must be 32B");

/* Compact 12-byte RAM index entry */
typedef struct {
    u32 seq_id;      /* +0 */
    u32 flash_off;   /* +4 byte address in flash */
    u8  tag0;        /* +8 */
    u8  ptype;       /* +9 */
    u8  payload_len; /* +10 */
    u8  flags;       /* +11 bit0=zone_dm, bits1..2=clock_qual */
} SpoolIdxEntry;

_Static_assert(sizeof(SpoolIdxEntry) == 12u, "SpoolIdxEntry must be 12B");

typedef struct {
    u32 base_addr;
    u32 sector_count;
    u32 wr_sector;
    u32 wr_off;
    u32 max_evicted_seq;
    u32 live_count;
} SpoolZone;

typedef struct {
    u8  pub32[32];
    u8  used;
    u8  _pad[3];
} SpoolAclEntry;

typedef struct {
    u8  used;
    u8  _pad;
    u16 sess_id;
    u8  client_pub32[32];
    u32 snapshot_head_seq;
    u16 last_page_seq;
    u16 _pad2;
    u32 last_after_seq;
    u32 last_scan_end_seq;
    u32 last_frag_seq;
    u32 last_act_ms;
    u8  ret_path_valid;
    u8  ret_path_len;
    u8  ret_was_flood;
    u8  _pad3;
    u8  ret_path[MC_MAX_PATH_SIZE];
} SpoolSession;

typedef struct {
    u8  used;
    u8  ptype;
    u8  payload_len;
    u8  clock_qual;
    u32 rx_ts;
    u8  pkt_hash8[8];
    u8  payload[MC_MAX_PACKET_PAYLOAD];
} SpoolPendingRx;

typedef struct {
    SpoolFlashOps fl;
    u8  partition_valid;
    u8  needs_format;
    u8  enabled;
    u8  allow_grp;
    u8  strict_ttl;
    u8  public_mode; /* 1=open via ANON_REQ (default), 0=acl-only */
    u16 boot_gen;
    u16 max_flash_boot_gen;
    u8  sync_anchored;
    u8  last_reply_was_spool;
    u8  _pad_sync[2];
    u32 sync_utc_s;
    u32 sync_uptime_s;
    u32 last_anon_ms;
    u32 pending_base;
    u32 pending_size;
    u32 pending_dm_pct;
    u32 epoch_id;
    u32 next_seq;
    u32 ttl_secs;
    u32 stat_archived;
    u32 stat_served;
    u32 stat_rejected;
    u32 stat_rx_dropped;
    SpoolZone      zones[2]; /* 0=GRP, 1=DM */
    SpoolAclEntry  acl[MCSP_ACL_MAX];
    SpoolSession   sessions[SPOOL_SESS_MAX];
    u32            public_new_since_ms;  /* window of new public clients */
    u32            public_new_cnt;
    u32            idx_head;
    u32            idx_count;
    u32            idx_floor_seq;
    SpoolIdxEntry  idx[SPOOL_IDX_CAP];
    u32            pend_head;
    u32            pend_count;
    SpoolPendingRx pend_rx[SPOOL_PENDING_RX_CAP];
} SpoolServer;

/* Decoded MCSP v2.1 wire structs */
typedef struct {
    u32 req_tag;
    u8  op;
    u8  ver;
    u8  flags;
    u8  max_items;
    u16 sess_id;
    u16 page_seq;
    u32 epoch_id;
    u32 after_seq;
    u8  sub_ver;
    u8  ch_cnt;
    u16 frag_want;
    u8  ch_hashes[MCSP_MAX_CHANNELS];
    u8  fetch_cnt;
    u8  _pad_fetch[3];
    u32 fetch_seqs[MCSP_FETCH_MAX_SEQS];
} McspReqPage;

typedef struct {
    u32 req_tag;
    u8  op;
    u8  ver;
    u8  flags;
    u8  reason;
    u16 sess_id;
    u16 page_seq;
    u32 acked_seq;
} McspPageAck;

typedef struct {
    u32 req_tag;
    u8  op;
    u8  ver;
    u8  status;       /* bit7 = MCSP_STATUS_HISTORY_GAP, bits0..6 = type */
    u8  item_cnt;
    u16 sess_id;
    u16 page_seq;
    u32 epoch_id;
    u32 scan_end_seq;
    u16 snap_rem;
} McspRespHdr;

/* Client-side delivery dedup + cursor + fragment reassembly */
typedef struct {
    u8  used;
    u8  zone_mask;
    u8  sub_ver;
    u8  _pad;
    u8  spooler_pub32[32];
    u32 epoch_id;
    u32 cursor_ram;
    u32 cursor_flash;
    u32 cursor_saved;
} McspCursorSlot;

typedef struct {
    u8  valid;
    u8  ptype;
    u8  total_len;
    u8  have_len;
    u32 epoch_id;
    u16 sess_id;
    u16 _pad;
    u32 rec_seq;
    u8  buf[MC_MAX_PACKET_PAYLOAD];
} McspFragReasm;

typedef struct {
    u8  used;
    u8  txt_type;
    u8  sender_pub6[6];
    u32 sender_ts;
    u32 text_hash4;
} McspLiveDm;

typedef struct {
    u8  used;
    u8  txt_type;
    u8  _pad[2];
    u8  sender_pub6[6];
    u8  _pad2[2];
    u32 sender_ts;
    u32 text_hash4;
    u32 spool_seq; /* 0 if live */
} McspDelivDm;

typedef struct {
    u8  used;
    u8  _pad[3];
    u8  pkt_hash8[8];
    u32 spool_seq; /* 0 if live */
} McspDelivPkt;

typedef struct {
    u8  used;
    u8  ptype;
    u8  raw_len;
    u8  reason;
    u32 rec_seq;
    u32 epoch_id;
    u32 stored_ms;
    u8  raw[MC_MAX_PACKET_PAYLOAD];
} McspDeferredRec;

#define MCSP_TX_IDLE            0u
#define MCSP_TX_SEND_REQ        1u
#define MCSP_TX_WAIT_RESP       2u
#define MCSP_TX_SEND_FINAL_ACK  3u

typedef struct {
    u8  active;
    u8  paused_queue;
    u8  history_gap_seen;
    u8  last_status;
    u8  tx_state;
    u8  retry_cnt;
    u8  final_ack_flags;
    u8  final_ack_reason;
    u32 tx_deadline_ms;
    u32 tag_seq;
    u32 stat_rx_pages;
    u16 stat_rx_items;
    u16 last_snap_rem;
    u16 snap_total;
    u16 _pad_stat;
    u8  peer_pub32[32];
    u16 sess_id;
    u16 page_seq;
    u32 active_req_tag;
    u32 active_epoch_id;
    u8  zone_mask;
    u8  sub_ver;
    u8  ch_cnt;
    u8  session_established;
    u8  peer_path_valid;
    u8  peer_path_len;
    u8  peer_path[MC_MAX_PATH_SIZE];
    u8  ch_hashes[MCSP_MAX_CHANNELS];
    u8  use_index;
    u8  index_done;
    u8  in_fetch;
    u8  idx_fallback_done;
    u8  idx_pages_seen;
    u8  want_cnt;
    u8  last_req_flags;
    u8  _pad_v22;
    u32 scan_cursor;
    u32 last_req_after_seq;
    u32 want_seqs[MCSP_FETCH_MAX_SEQS];
    u32 recent_tags[SPOOL_RECENT_TAGS];
    u8  recent_peer_pub0[SPOOL_RECENT_TAGS];
    u32 recent_tag_pos;
    McspFragReasm   frag;
    McspCursorSlot  cursors[SPOOL_CURSOR_SLOTS];
    u8              live_pkts[SPOOL_LIVE_PKT_CAP][8];
    u32             live_pkt_pos;
    u16             live_pkt_cnt;
    u16             _pad_live;
    McspLiveDm      live_dms[SPOOL_LIVE_DM_CAP];
    u32             live_dm_pos;
    McspDelivPkt    deliv_pkts[SPOOL_DELIV_PKT_CAP];
    u32             deliv_pkt_pos;
    McspDelivDm     deliv_dms[SPOOL_DELIV_DM_CAP];
    u32             deliv_dm_pos;
    McspDeferredRec deferred[SPOOL_DEFERRED_MAX];
} McspClient;

/* Global default instances (used by repeater/companion integration & tests) */
extern SpoolServer g_spool_server;
extern McspClient  g_mcsp_client;

/* ---- Core CRC & Record Helpers ---- */
u32 mc_spool_crc32(const u8 *buf, u32 len);
u32 mc_spool_record_aligned_size(u8 payload_len);
void mc_spool_pkt_hash8(u8 ptype, const u8 *raw_payload, u32 raw_len, u8 out8[8]);

/* ---- Wire Codec (v2.1, strict validation) ---- */
u32 mc_mcsp_encode_req(const McspReqPage *req, u8 *out_plain, u32 cap);
u32 mc_mcsp_decode_req(const u8 *plain, u32 dec_len, McspReqPage *out);
u32 mc_mcsp_encode_ack(const McspPageAck *ack, u8 *out_plain, u32 cap);
u32 mc_mcsp_decode_ack(const u8 *plain, u32 dec_len, McspPageAck *out);
u32 mc_mcsp_decode_resp_hdr(const u8 *plain, u32 dec_len, McspRespHdr *out);

/* ---- Server Archive & ACL ---- */
void mc_spool_server_init(SpoolServer *srv);
u32  mc_spool_server_mount(SpoolServer *srv, const SpoolFlashOps *fl,
                           u32 base_addr, u32 total_bytes, u32 dm_pct,
                           u32 default_epoch, u16 boot_gen);
u32  mc_spool_esp_mount_safe(SpoolServer *srv, const SpoolFlashOps *fl,
                             u32 comp_base, u32 comp_size,
                             u32 run_base, u32 run_size,
                             u32 tgt_base, u32 tgt_size,
                             u32 mc_base, u32 mc_size,
                             u32 default_epoch, u16 boot_gen);
u32  mc_spool_server_format(SpoolServer *srv);
void mc_spool_server_clear(SpoolServer *srv, u32 new_epoch);
u32  mc_spool_enqueue_rx(SpoolServer *srv, const Packet *pkt, u32 rx_ts, u8 clock_qual);
u32  mc_spool_poll_flush(SpoolServer *srv);
u32  mc_spool_acl_add(SpoolServer *srv, const u8 pub32[32]);
u32  mc_spool_acl_del(SpoolServer *srv, const u8 pub32[32]);
u32  mc_spool_acl_find(const SpoolServer *srv, u8 src_hash, u32 start_idx);
u32  mc_spool_clock_sample(SpoolServer *srv, const NodeState *node,
                           u32 now_ms, u8 *out_clock_qual);
u32  mc_spool_archive_pkt(SpoolServer *srv, const Packet *pkt,
                          u32 rx_ts, u8 clock_qual);
u32  mc_spool_handle_req_plain(SpoolServer *srv, const u8 client_pub32[32],
                               const u8 *plain, u32 dec_len,
                               u32 now_ts, u8 now_clock_qual, u32 now_ms,
                               u8 *out_plain, u32 out_cap);

/* ---- Repeater & CLI Integration Hooks ---- */
u32  mc_spooler_rx_req(NodeState *node, const Packet *pkt, Packet *out_reply_pkt);
u32  mc_spooler_rx_anon_req(NodeState *node, const Packet *pkt, const u8 secret32[32],
                            const u8 *plain, u32 dec_len, Packet *out_reply_pkt);
u32  mc_spooler_cli(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 cap);
void mc_spool_prefs_load_kv(const u8 *line);
void mc_spool_prefs_save_kv(u8 *buf, u32 cap, u32 *pos);

/* ---- Client Engine & Delivery Tracking ---- */
void mc_mcsp_client_init(McspClient *cli);
void mc_mcsp_client_note_delivered_pkt(McspClient *cli, const u8 pkt_hash8[8], u32 spool_seq);
u32  mc_mcsp_client_is_delivered_pkt(const McspClient *cli, const u8 pkt_hash8[8]);
u32  mc_mcsp_client_has_hash5(const McspClient *cli, const u8 hash5[MCSP_INDEX_HASH_LEN]);
void mc_mcsp_client_note_delivered_dm(McspClient *cli, const u8 sender_pub6[6],
                                      u8 txt_type, u32 sender_ts,
                                      const u8 *text, u32 text_len, u32 spool_seq);
u32  mc_mcsp_client_is_delivered_dm(const McspClient *cli, const u8 sender_pub6[6],
                                    u8 txt_type, u32 sender_ts,
                                    const u8 *text, u32 text_len);
void mc_mcsp_client_on_evicted(McspClient *cli, u32 spool_seq, const u8 pkt_hash8[8]);
void mc_mcsp_client_on_drained(McspClient *cli, u32 spool_seq);
McspCursorSlot *mc_mcsp_client_get_cursor(McspClient *cli, const u8 peer_pub32[32],
                                          u32 epoch_id, u8 zone_mask, u8 sub_ver, u32 create);
u32  mc_mcsp_client_start_session(McspClient *cli, const u8 peer_pub32[32],
                                  u8 zone_mask, u8 sub_ver,
                                  const u8 *ch_hashes, u8 ch_cnt,
                                  u16 sess_id);
u32  mc_mcsp_client_build_next_req(McspClient *cli, u32 new_req_tag,
                                   u32 free_msgq_slots, u32 is_retry,
                                   u8 *out_plain, u32 cap);
u32  mc_mcsp_client_is_mcsp_resp(McspClient *cli, const u8 peer_pub32[32],
                                 const u8 *plain, u32 dec_len);
u32  mc_mcsp_client_handle_resp(McspClient *cli, NodeState *node,
                                const u8 peer_pub32[32],
                                const u8 *plain, u32 dec_len, u32 now_ms);
void mc_mcsp_client_note_rx_path(McspClient *cli, u8 rx_hdr, u8 rx_path_len, const u8 *rx_path);
u32  mc_mcsp_client_retry_deferred(McspClient *cli, NodeState *node);
u32  mc_mcsp_client_poll_tx(McspClient *cli, NodeState *node, u32 now_ms, Packet *out_pkt);
u32  mc_mcsp_client_cli(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 cap);
void mc_mcsp_client_prefs_load_kv(const u8 *line);
void mc_mcsp_client_prefs_save_kv(u8 *buf, u32 cap, u32 *pos);
void mc_mcsp_client_prefs_committed(void);
__attribute__((weak)) u32 mc_mcsp_client_has_unsaved_cursor(void);

/* MCEP v4 capability discovery helpers */
u32  mc_spool_mcep_server_active(void);
u32  mc_spool_mcep_client_ready(void);

/* Companion archived ingest (implemented in src/core/comp_rx.c) */
u32 mc_companion_ingest_archived(NodeState *node, u32 spool_seq,
                                 u8 ptype, const u8 *raw, u32 raw_len);

#endif /* MC_SPOOLER_H */
