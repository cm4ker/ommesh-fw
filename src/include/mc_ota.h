/* ============================================================================
 * MeshCore Shared Freestanding C — OTA Engine, Inflate, Release & Inplace ABI
 * ============================================================================ */
#ifndef MC_OTA_H
#define MC_OTA_H

#include "mc_types.h"
#include "mc_consts.h"

/* Streaming RFC 1950 + RFC 1951 Inflate Descriptor (32 bytes) */
typedef struct {
    i32 (*read_fn)(void *ctx, u8 *buf, u32 max_len);
    void *read_ctx;
    i32 (*write_fn)(void *ctx, const u8 *buf, u32 len);
    void *write_ctx;
    u8   *ring;         /* 32 KiB sliding window */
    u8   *in_buf;       /* input staging buffer */
    u32   in_buf_cap;
    u32   max_out;      /* 0 = unlimited (0x7FFFFFFF) */
} McZlibStream;

/* Signed Release Manifest (96 bytes, 4-byte aligned) */
typedef struct {
    u8  board;
    u8  role;
    u8  flags;
    u8  version_len;
    u32 counter;
    u32 image_len;
    u32 issued;
    u8  image_sha256[32];
    u8  version[32];
    u32 manifest_wire_len;
    u8  _reserved[12];
} ReleaseManifest;

_Static_assert(offsetof(ReleaseManifest, board)             == RM_OFF_BOARD,     "RM_OFF_BOARD");
_Static_assert(offsetof(ReleaseManifest, role)              == RM_OFF_ROLE,      "RM_OFF_ROLE");
_Static_assert(offsetof(ReleaseManifest, flags)             == RM_OFF_FLAGS,     "RM_OFF_FLAGS");
_Static_assert(offsetof(ReleaseManifest, version_len)       == RM_OFF_VER_LEN,   "RM_OFF_VER_LEN");
_Static_assert(offsetof(ReleaseManifest, counter)           == RM_OFF_COUNTER,   "RM_OFF_COUNTER");
_Static_assert(offsetof(ReleaseManifest, image_len)         == RM_OFF_IMAGE_LEN, "RM_OFF_IMAGE_LEN");
_Static_assert(offsetof(ReleaseManifest, issued)            == RM_OFF_ISSUED,    "RM_OFF_ISSUED");
_Static_assert(offsetof(ReleaseManifest, image_sha256)      == RM_OFF_SHA256,    "RM_OFF_SHA256");
_Static_assert(offsetof(ReleaseManifest, version)           == RM_OFF_VERSION,   "RM_OFF_VERSION");
_Static_assert(offsetof(ReleaseManifest, manifest_wire_len) == RM_OFF_WIRE_LEN,  "RM_OFF_WIRE_LEN");
_Static_assert(sizeof(ReleaseManifest)                      == 96u,              "ReleaseManifest size");

/* Signed Release Policy (24 bytes, 4-byte aligned) */
typedef struct {
    const u8 *roots;        /* roots_count * 32B SHA-256 fingerprints */
    u32       roots_count;
    const u8 *owners;       /* owners_count * 32B SHA-256 fingerprints */
    u32       owners_count;
    u8        board;
    u8        role;
    u16       _pad;
    u32       min_counter;
} ReleasePolicy;

_Static_assert(offsetof(ReleasePolicy, roots)       == RP_OFF_ROOTS,  "RP_OFF_ROOTS");
_Static_assert(offsetof(ReleasePolicy, owners)      == RP_OFF_OWNERS, "RP_OFF_OWNERS");
_Static_assert(offsetof(ReleasePolicy, board)       == RP_OFF_BOARD,  "RP_OFF_BOARD");
_Static_assert(offsetof(ReleasePolicy, role)        == RP_OFF_ROLE,   "RP_OFF_ROLE");
_Static_assert(sizeof(ReleasePolicy)                == 24u,           "ReleasePolicy size");

/* In-Place Plan Header (52 bytes, 4-byte aligned) */
typedef struct {
    u32 old_len;
    u32 new_len;
    u32 shift;
    u32 pages;
    u32 len;
    u8  new_sha256[32];
} InplaceHeader;

_Static_assert(offsetof(InplaceHeader, old_len)    == IPH_OFF_OLD_LEN, "IPH_OFF_OLD_LEN");
_Static_assert(offsetof(InplaceHeader, new_len)    == IPH_OFF_NEW_LEN, "IPH_OFF_NEW_LEN");
_Static_assert(offsetof(InplaceHeader, shift)      == IPH_OFF_SHIFT,   "IPH_OFF_SHIFT");
_Static_assert(offsetof(InplaceHeader, pages)      == IPH_OFF_PAGES,   "IPH_OFF_PAGES");
_Static_assert(offsetof(InplaceHeader, len)        == IPH_OFF_LEN,     "IPH_OFF_LEN");
_Static_assert(offsetof(InplaceHeader, new_sha256) == IPH_OFF_SHA256,  "IPH_OFF_SHA256");
_Static_assert(sizeof(InplaceHeader)               == 52u,             "InplaceHeader size");

/* Target Storage VTable (per-ISA ABI matching existing app/hal/tests) */
typedef struct {
    u32 (*capacity)(void *ctx);
    u32 (*erase)(void *ctx, u32 offset, u32 len);
    u32 (*write)(void *ctx, u32 offset, const u8 *data, u32 len);
    u32 (*read)(void *ctx, u32 offset, u8 *buf, u32 len);
    u32 (*activate_with)(void *ctx, u32 size, u32 allow_no_rollback);
    u32 (*running_capacity)(void *ctx);
    u32 (*read_running)(void *ctx, u32 offset, u8 *buf, u32 len);
#if defined(ARCH_ARM)
    u32 (*get_format)(void *ctx);       /* 0 = NRF, else ESP chip_id */
    u32 nrf_load_addr;
    u32 nrf_chip_id;
#else
    u32 format_type;                    /* 0 = ESP, 1 = NRF */
    u32 chip_id;
    u32 load_addr;
    const char *fw_ver;
#endif
} OtaTargetVtable;

/* Crypto prototypes (implemented in arch/<isa>/crypto/) */
extern void mc_sha256(const u8 *data, u32 len, u8 *out32);
extern void mc_sha256_init(void *ctx);
extern void mc_sha256_update(void *ctx, const u8 *data, u32 len);
extern void mc_sha256_final(void *ctx, u8 *out32);
extern u32  mc_ed25519_verify(const u8 *pub32, const u8 *msg, u32 msg_len, const u8 *sig64);

/* Inflate / CRC32 / Adler32 / bsdiff (src/ota/inflate.c) */
u32 mc_adler32(u32 state, const u8 *buf, u32 len);
u32 mc_crc32(u32 state, const u8 *buf, u32 len);
i32 mc_inflate_raw(const u8 *in, u32 in_len, u8 *out, u32 out_cap);
i32 mc_zlib_decompress(const u8 *in, u32 in_len, u8 *out, u32 out_cap);
i32 mc_zlib_inflate_stream(const McZlibStream *st);
i32 mc_bsdiff_apply(const u8 *old_img, u32 old_len, const u8 *patch, u32 patch_len,
                    u8 *new_out, u32 new_cap);

/* Signed Release Verification (src/ota/release.c) */
u32 mc_release_parse_manifest(const u8 *buf, u32 len, ReleaseManifest *out);
u32 mc_release_verify_envelope(const u8 *env, u32 env_len,
                               const ReleasePolicy *pol, ReleaseManifest *out_m);

/* In-Place Flash Planner (src/ota/inplace.c) */
typedef u32 (*McInplaceReadCb)(void *ctx, u32 old_off, u8 *dst, u32 len);
u32 mc_inplace_parse_header(const u8 *page, u32 len, InplaceHeader *out);
u32 mc_inplace_lowest(const InplaceHeader *h, u32 p);
u32 mc_inplace_make_page(const InplaceHeader *h, u32 p, const u8 *rec, u32 rec_len,
                         McInplaceReadCb cb, void *ctx, u8 *out4096);
i32 mc_inplace_build_plan(const u8 *old_img, u32 old_len,
                          const u8 *new_img, u32 new_len,
                          u32 shift, u8 *plan_buf, u32 plan_cap);
i32 mc_inplace_reverse_plan(const u8 *old_img, u32 old_len,
                            const u8 *new_img, u32 new_len,
                            u32 shift, u8 *rev_buf, u32 rev_cap);
u32 mc_inplace_install_one_step(u8 *flash_sim, u32 flash_size,
                                u32 app_off, u32 plan_off, u32 req_off);
u32 mc_inplace_install_step(u8 *flash_sim, u32 flash_size,
                            u32 app_off, u32 plan_off, u32 req_off);

/* OTA Session Engine, FwState & Pull Backoff (src/ota/ota.c) */
void mc_ota_init(void *s, const OtaTargetVtable *vt, void *ctx);
void mc_ota_set_policy(void *s, const ReleasePolicy *pol, u8 board, u8 role, u32 counter);
u32  mc_ota_dispatch_active(u8 req_type, const u8 *in, u32 in_len, u8 *out, u32 out_cap);
u32  mc_ota_session_busy(const void *session);
#if defined(ARCH_XTENSA)
void mc_ota_prime_running_info(void *session);
#endif
u32  mc_ota_claim_owner(void *s);
u32  mc_ota_owns_session(const void *s, u32 expected_gen);
u32  mc_ota_has_chunk(const void *s, u32 expected_gen, u32 idx);
u32  mc_ota_handle_req(void *s, u8 req_type, const u8 *in, u32 in_len, u8 *out, u32 out_cap);
u32  mc_fwstate_boot_trial(void *st);
void mc_fwstate_confirm(void *st);
u32  mc_fwpull_next_backoff_ms(u32 retry_idx, u32 rtt_ms);

/* ============================================================================
 * Mesh Firmware Distribution (fwshare 0x1C/0x1D + FlashFwStore + FwPull)
 * 100% wire-compatible with meshcore-rs fwshare.rs / fwpull.rs / autoupdate.rs
 * ============================================================================ */
#define FWSHARE_PIECE_LEN        156u
#define FWSHARE_MAX_LORA_FILE    (160u * 1024u)
#define FWSHARE_STORE_SLOTS      2u
#define FWSHARE_SLOT_SIZE        (256u * 1024u)
#define FWSHARE_STORE_IDLE_SECS  120u

#define FWSHARE_ST_READY         0u
#define FWSHARE_ST_FETCHING      1u
#define FWSHARE_ST_NONE          2u
#define FWSHARE_ST_UNAVAILABLE   3u
#define FWSHARE_ST_CHANGED       4u
#define FWSHARE_ST_BAD_REQUEST   5u
#define FWSHARE_ST_TOO_LARGE     6u

typedef struct {
    u8  board;
    u8  role;
    u8  channel;      /* 0=stable, 1=dev */
    u8  fresh;        /* 1 if bit 7 set (manual check) */
    u32 counter;
    u32 base_len;
    u8  base_sha8[8];
    u8  owner8[8];
    u32 max_file;
} FwQuery;

typedef struct {
    ReleaseManifest manifest;
    u32             envelope_len;
    u32             base_len;
    u8              base_sha256[32];
} FwDeltaHeader;

typedef struct {
    u8   status;      /* FWSHARE_ST_* */
    u8   ver_len;
    u16  retry_secs;
    u32  len;
    u32  id;
    u32  counter;
    char version[32];
} FwOffer;

typedef struct {
    FwQuery query;
    u32     slot;
    u32     flash_addr;
    u32     slot_cap;
    char    server[64];
} FwFetchJob;

/* fwshare.c — Protocol codecs, 2-slot flash cache & 0x1C/0x1D ANON_REQ server */
const char *mc_fwshare_board_name(u8 board);
const char *mc_fwshare_role_name(u8 role);
const char *mc_fwshare_channel_name(u8 ch);
u32  mc_fwshare_parse_query(const u8 *data, u32 len, FwQuery *out);
u32  mc_fwshare_encode_query(const FwQuery *q, u8 *out31);
i32  mc_fwshare_delta_header_size(const u8 *head, u32 len); /* >0=known, 0=need more, -1=not delta */
u32  mc_fwshare_parse_delta_header(const u8 *head, u32 len, FwDeltaHeader *out);
u32  mc_fwshare_envelope_has_owner8(const u8 *env, u32 env_len, const u8 owner8[8]);

void mc_fwstore_init(const void *flash_ops, u32 region_base, u32 slot_size, u32 num_slots);
void mc_fwstore_sync(u32 online, const char *server, u32 now_sec);
u32  mc_fwstore_is_ready(void);
u32  mc_fwstore_is_online(void);
u32  mc_fwstore_in_fail_cooldown(u32 now_sec);
u32  mc_fwstore_cached_count(void);
void mc_fwstore_refresh(const FwQuery *q, u32 now_sec);
void mc_fwstore_offer(const FwQuery *q, u32 now_sec, FwOffer *out);
void mc_fwstore_offer_ex(const FwQuery *q, u32 now_sec, u32 is_self, FwOffer *out);
i32  mc_fwstore_read(u32 id, u32 offset, u8 *buf, u32 want, u32 now_sec);
u32  mc_fwstore_take_pending_fetch(FwFetchJob *out);
u32  mc_fwstore_complete_fetch(const FwFetchJob *job, u32 file_len, u32 now_sec);
void mc_fwstore_record_miss(const FwFetchJob *job, u32 now_sec);
void mc_fwstore_record_fail(const FwFetchJob *job, u32 now_sec, const char *err);
u32  mc_fwstore_any_active_transfer(u32 now_sec);
const char *mc_fwstore_status_str(void);
const char *mc_fwstore_last_error(void);
u32  mc_fwshare_answer(u8 kind, const u8 *data, u32 data_len, u32 now_sec,
                       u8 *reply_out, u32 reply_cap);

/* fwpull.c — Autonomous LoRa + local-store delta puller (Companion & Repeater) */
enum {
    FWP_BOOT_NORMAL      = 0,
    FWP_BOOT_TRIAL       = 1,
    FWP_BOOT_UPDATED     = 2,
    FWP_BOOT_ROLLED_BACK = 3,
};

void mc_fwpull_init(u32 now_ms, u8 is_repeater);
void mc_fwpull_set_boot_outcome(u8 outcome, u8 has_rollback);
u32  mc_fwpull_trigger(void *node, void *ota_sess, u32 now_ms, u32 install_after);
u32  mc_fwpull_cli_start(void *node, void *ota_sess, u32 is_comp, u32 install_after,
                         u8 *resp, u32 cap);
u32  mc_fwpull_install_now(void *node, void *ota_sess, u8 *resp, u32 cap);
u32  mc_fwpull_cancel(void *ota_sess, u8 *resp, u32 cap);
void mc_fwpull_abort_if_off(void *ota_sess);
u32  mc_fwpull_poll(void *node, void *ota_sess, u32 now_ms, void *out_tx_pkt);
u32  mc_fwpull_rx_response(void *node, void *ota_sess, const void *pkt, u32 now_ms);
u32  mc_fwpull_format_status(u8 *out, u32 cap);
u32  mc_fwpull_format_info(void *node, void *ota_sess, u32 serial, u32 is_comp,
                           u8 *out, u32 cap);
u32  mc_fwpull_is_ready(void);
u32  mc_fwpull_transfer_busy(void);

#endif /* MC_OTA_H */
