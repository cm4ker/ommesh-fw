/* ============================================================================
 * Unified Freestanding C OTA Engine Test Suite (ARM, RV32, Xtensa)
 * Links real arch/<isa>/crypto + ota/{inflate,release,inplace,ota}.S
 * ============================================================================ */
#include "test_harness.h"
#include "mc_core.h"

CliPrefs g_cli_prefs;
u8  g_rptr_ota_owners[128];
u8  g_rptr_wifi_ssid[36];
u32 g_rptr_wifi_en;

/* Crypto & OTA assembly prototypes */
extern void mc_sha256(const u8 *data, u32 len, u8 *out32);
extern void mc_ed25519_from_seed(const u8 *seed32, u8 *prv64, u8 *pub32);
extern void mc_ed25519_sign(const u8 *prv64, const u8 *pub32, const u8 *msg, u32 msg_len, u8 *sig64);
extern u32  mc_adler32(u32 state, const u8 *buf, u32 len);
extern u32  mc_crc32(u32 state, const u8 *buf, u32 len);
extern i32  mc_inflate_raw(const u8 *in, u32 in_len, u8 *out, u32 out_cap);
extern i32  mc_zlib_decompress(const u8 *in, u32 in_len, u8 *out, u32 out_cap);
typedef struct {
    i32 (*read_fn)(void *ctx, u8 *buf, u32 max_len);
    void *read_ctx;
    i32 (*write_fn)(void *ctx, const u8 *buf, u32 len);
    void *write_ctx;
    u8  *ring;
    u8  *in_buf;
    u32  in_buf_cap;
    u32  max_out;
} McZlibStream;
extern i32  mc_zlib_inflate_stream(const McZlibStream *st);
extern i32  mc_bsdiff_apply(const u8 *old_img, u32 old_len, const u8 *patch, u32 patch_len,
                            u8 *out_img, u32 out_cap);
extern u32  mc_release_parse_manifest(const u8 *buf, u32 len, void *out_m);
extern u32  mc_release_verify_envelope(const u8 *env, u32 env_len, const void *pol, void *out_m);
extern u32  mc_inplace_parse_header(const u8 *page, u32 len, void *out_h);
extern u32  mc_inplace_lowest(const void *h, u32 p);
extern i32  mc_inplace_build_plan(const u8 *old_img, u32 old_len, const u8 *new_img, u32 new_len,
                                  u32 shift, u8 *plan_buf, u32 plan_cap);
extern i32  mc_inplace_reverse_plan(const u8 *old_img, u32 old_len, const u8 *new_img, u32 new_len,
                                    u32 shift, u8 *rev_buf, u32 rev_cap);
extern u32  mc_inplace_install_step(u8 *flash_sim, u32 flash_size, u32 app_off, u32 plan_off, u32 req_off);
extern void mc_ota_init(void *s, const void *vt, void *ctx);
extern void mc_ota_set_policy(void *s, const void *pol, u8 board, u8 role, u32 counter);
extern u32  mc_ota_handle_req(void *s, u8 req_type, const u8 *in, u32 in_len, u8 *out, u32 out_cap);
extern u32  mc_ota_slot_bootable(void);
extern u32  mc_fwstate_boot_trial(void *st);
extern void mc_fwstate_confirm(void *st);
extern u32  mc_fwpull_next_backoff_ms(u32 retry_idx, u32 rtt_ms);
extern void mc_fwpull_init(u32 now_ms, u8 is_repeater);
extern u32  mc_fwpull_trigger(void *node, void *ota_sess, u32 now_ms, u32 install_after);
extern u32 mc_fwpull_wait_ms(const void *, u32, u32, u32);
extern void mc_fwpull_tx_result(const void *, const void *, u32, u32);
extern void mc_fwpull_skip_release(u32);
extern u32  mc_fwpull_poll(void *node, void *ota_sess, u32 now_ms, void *out_tx_pkt);
extern u32  mc_fwpull_rx_response(void *node, void *ota_sess, const void *pkt, u32 now_ms);
extern u32  mc_fwpull_format_status(u8 *out, u32 cap);

typedef struct {
    i32  (*read)(void *ctx, u32 addr, u8 *buf, u32 len);
    i32  (*write)(void *ctx, u32 addr, const u8 *buf, u32 len);
    i32  (*erase)(void *ctx, u32 addr, u32 len);
    void *ctx;
} TestFlashOps;

typedef struct {
    u8  board; u8 role; u8 channel; u8 fresh : 1; u8 raw : 1;
    u32 counter; u32 base_len;
    u8  base_sha8[8]; u8 owner8[8];
    u32 max_file;
} TestFwQuery;

typedef struct {
    TestFwQuery query;
    u32 slot; u32 flash_addr; u32 slot_cap;
    char server[64];
} TestFwFetchJob;

extern u32  mc_fwshare_parse_query(const u8 *data, u32 len, TestFwQuery *out);
extern u32  mc_fwshare_encode_query(const TestFwQuery *q, u8 *out31);
extern i32  mc_fwshare_delta_header_size(const u8 *head, u32 len);
extern void mc_fwstore_init(const void *flash_ops, u32 region_base, u32 slot_size, u32 num_slots);
extern void mc_fwstore_sync(u32 online, const char *server, u32 now_sec);
extern void mc_fwstore_refresh(const TestFwQuery *q, u32 now_sec);
extern u32  mc_fwstore_take_pending_fetch(TestFwFetchJob *out);
extern u32  mc_fwstore_complete_fetch(const TestFwFetchJob *job, u32 file_len, u32 now_sec);
extern void mc_fwstore_record_miss(const TestFwFetchJob *job, u32 now_sec);
extern void mc_fwstore_record_fail(const TestFwFetchJob *job, u32 now_sec, const char *err);
extern u32  mc_fwstore_in_fail_cooldown(u32 now_sec);
extern const char *mc_fwstore_last_error(void);
extern void mc_fwstore_clear_cache(void);
extern u32  mc_fwshare_answer(u8 kind, const u8 *data, u32 data_len, u32 now_sec,
                              u8 *reply_out, u32 reply_cap);

static u32 g_wdt_feeds = 0u;
void hal_wdt_feed(void) { g_wdt_feeds++; }

static ALIGN4 u8 g_fwcache_ram[8192];
#define TFL_OK  0
#define TFL_ERR -1
static i32 tfl_read(void *ctx, u32 addr, u8 *buf, u32 len) {
    (void)ctx;
    if (addr + len > sizeof(g_fwcache_ram)) return TFL_ERR;
    memcpy(buf, g_fwcache_ram + addr, len);
    return TFL_OK;
}
static i32 tfl_write(void *ctx, u32 addr, const u8 *buf, u32 len) {
    (void)ctx;
    if (addr + len > sizeof(g_fwcache_ram)) return TFL_ERR;
    memcpy(g_fwcache_ram + addr, buf, len);
    return TFL_OK;
}
static i32 tfl_erase(void *ctx, u32 addr, u32 len) {
    (void)ctx;
    if (addr + len > sizeof(g_fwcache_ram)) return TFL_ERR;
    memset(g_fwcache_ram + addr, 0xFF, len);
    return TFL_OK;
}
static const TestFlashOps g_tfl_ops = { tfl_read, tfl_write, tfl_erase, 0 };

/* Golden vectors (from tools/vectors_phase2.json + dev.28 zopfli) */
static const u8 V_ZLIB_STORED[] = {
    0x78,0x01,0x01,0x12,0x00,0xed,0xff,
    'H','e','l','l','o',' ','s','t','o','r','e','d',' ','z','l','i','b','!',
    0x40,0x2b,0x06,0x98
};
static const u8 V_ZLIB_DYN[] = {
    0x78,0xda,0xf3,0x4d,0x2d,0xce,0x70,0xce,0x2f,0x4a,0xd5,0x0d,0x0a,0x56,0x08,0x28,
    0x2d,0x4a,0x55,0x70,0x2c,0x2e,0x4e,0xcd,0x4d,0xca,0xa9,0x54,0xf0,0x0f,0x71,0x54,
    0x08,0x48,0xac,0xcc,0xc9,0x4f,0x4c,0x51,0x54,0xf0,0x1d,0x55,0x86,0xaa,0x8c,0x81,
    0x91,0x89,0x99,0x85,0x95,0x8d,0x9d,0x83,0x93,0x8b,0x9b,0x87,0x97,0x8f,0x5f,0x40,
    0x50,0x48,0x58,0x44,0x54,0x4c,0x5c,0x42,0x52,0x4a,0x5a,0x46,0x56,0x4e,0x5e,0x41,
    0x51,0x49,0x59,0x45,0x55,0x4d,0x5d,0x43,0x53,0x4b,0x5b,0x47,0x57,0x4f,0xdf,0xc0,
    0xd0,0xc8,0xd8,0xc4,0xd4,0xcc,0xdc,0xc2,0xd2,0xca,0xda,0xc6,0xd6,0xce,0xde,0x35,
    0x2f,0x45,0x21,0x3f,0x4d,0xc1,0xc5,0xd5,0xcd,0xc7,0x31,0xc4,0x55,0x21,0xa5,0x32,
    0x2f,0x31,0x37,0x33,0x59,0xc1,0xa3,0x34,0x2d,0x2d,0x37,0x31,0x4f,0xa1,0x24,0xb5,
    0xb8,0x44,0x21,0x29,0x27,0x3f,0x39,0x5b,0x0f,0x00,0xa3,0x90,0x7f,0xbd
};
static const u8 V_ZLIB_DYN_SHA[32] = {
    0x77,0x9f,0x34,0xea,0x8a,0xc3,0x71,0xf9,0x39,0xab,0x81,0xe1,0xe9,0xb0,0x35,0xc2,
    0x83,0x90,0x82,0xf2,0x10,0xf5,0x49,0xd8,0xb9,0x52,0x96,0x0b,0x39,0x88,0x70,0xae
};
static const u8 V_RAW_DEF[] = {
    0x73,0xcb,0xac,0x48,0x4d,0xd1,0x77,0xa9,0xcc,0x4b,0xcc,0xcd,0x4c,0x56,0x28,0x4a,
    0x2c,0x57,0x70,0x71,0x75,0xf3,0x71,0x0c,0x71,0x55,0x28,0x2e,0x29,0x4a,0x4d,0xcc,
    0x55,0x28,0x49,0x2d,0x2e,0x51,0x30,0x34,0x32,0x36,0x31,0x35,0x33,0xb7,0xb0,0x34,
    0x70,0xa3,0xb1,0x7a,0x00
};
static const u8 V_ZOPFLI_1SYM[16] = {
    0x6d,0xc0,0x01,0x09,0x00,0x00,0x00,0x80,0xa0,0x6d,0xfd,0x3f,0xd5,0x01,0x0d,0x06
};
static const u8 V_ZOPFLI_EMPTY[14] = {
    0x05,0xc0,0x01,0x09,0x00,0x00,0x00,0x80,0xa0,0x6d,0xfe,0x3f,0x25,0x08
};
static const u8 V_BS_PATCH[110] = {
    0x0c,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x05,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x0f,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0xff,0xf9,0x13,0x5f,0x76,0x32,0x2e,0x30,0x0a,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x19,0x00,0x00,0x00,0x00,0x00,0x00,
    0x80,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x0a,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x01,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x21
};
static const u8 V_SEED_A[32] = {
    0x01,0x08,0x0f,0x16,0x1d,0x24,0x2b,0x32,0x39,0x40,0x47,0x4e,0x55,0x5c,0x63,0x6a,
    0x71,0x78,0x7f,0x86,0x8d,0x94,0x9b,0xa2,0xa9,0xb0,0xb7,0xbe,0xc5,0xcc,0xd3,0xda
};
static const u8 V_SEED_B[32] = {
    0xff,0xfc,0xf9,0xf6,0xf3,0xf0,0xed,0xea,0xe7,0xe4,0xe1,0xde,0xdb,0xd8,0xd5,0xd2,
    0xcf,0xcc,0xc9,0xc6,0xc3,0xc0,0xbd,0xba,0xb7,0xb4,0xb1,0xae,0xab,0xa8,0xa5,0xa2
};

/* 41,024-byte valid MCRS-NRF image (>32 KiB ring wrap + dist=32768 + non-4K tail) */
static const u8 V_ZLIB_41K_SHA[32] = {
    0xb1,0x29,0x2a,0x2c,0x5c,0x78,0x9f,0x86,0x4b,0x3b,0xdf,0xbe,0xaa,0x7e,0x15,0x55,
    0xd5,0x25,0x3b,0xd8,0x31,0xa4,0x4b,0x7a,0x48,0x1c,0x25,0xeb,0x4c,0xb8,0xef,0xf7
};
static const u8 V_ZLIB_41K[615] = {
    0x78,0xda,0xed,0xd1,0xf7,0x5b,0x0c,0x70,0x00,0x80,0xf1,0xaf,0x73,0x21,0x2b,0x23,
    0x7b,0x9d,0xd9,0x20,0x33,0xa3,0x90,0x3b,0xd5,0x99,0x5d,0xe7,0x42,0xf6,0x5d,0x48,
    0x64,0x27,0x85,0x28,0x2b,0x92,0x4d,0x67,0x8f,0x90,0x59,0x97,0x19,0x32,0xce,0x2c,
    0xa3,0xcc,0xec,0x38,0xa3,0xb2,0xb9,0x32,0x32,0x2b,0x3f,0xf5,0x3c,0xfd,0x0b,0x3d,
    0xde,0xf7,0x3f,0xf8,0x3c,0xaf,0x10,0x52,0x99,0x42,0x27,0x11,0x1a,0x2f,0x75,0xbf,
    0x81,0xde,0xfd,0x07,0x98,0x0c,0x46,0xb3,0xca,0xb3,0xaf,0x47,0x77,0x57,0xb9,0x42,
    0xd9,0xc3,0xcd,0x7d,0x56,0xc8,0x8c,0x99,0xa1,0x61,0xb3,0xe7,0x04,0x4c,0x9b,0x32,
    0x35,0x28,0x38,0x70,0xba,0xff,0xf8,0xb1,0xe3,0x26,0x4d,0x9e,0x30,0x71,0xe4,0x28,
    0x9d,0xcf,0x18,0xbf,0xd1,0xbe,0xb5,0xeb,0xd4,0xac,0x55,0xbf,0x41,0xdd,0x7a,0x55,
    0xaa,0x56,0xaa,0x5c,0xbd,0x86,0x75,0xb5,0xb2,0xe5,0xca,0x58,0x56,0xb4,0x2a,0x5f,
    0x41,0x52,0x52,0x94,0x28,0x55,0x5a,0x6a,0xe1,0xdc,0xb9,0x93,0x93,0x4b,0xb7,0x2e,
    0x5d,0xdb,0xb6,0x6b,0xdd,0xa6,0x43,0x47,0xc7,0xf6,0xf6,0xcd,0x6d,0xed,0x5a,0xb6,
    0x6a,0xe1,0xd0,0xa8,0xb1,0xac,0x61,0x33,0x9b,0x26,0x4d,0x9f,0xa4,0x3f,0x7a,0x6c,
    0x7a,0xfe,0xf4,0xd9,0xdd,0xb4,0xdb,0x77,0x1e,0x3c,0xbc,0x77,0xff,0x7a,0xca,0xd5,
    0x6b,0x37,0x6f,0xa5,0xde,0xb8,0x78,0xe9,0xfc,0x85,0xe4,0x2b,0x97,0x93,0x7e,0xff,
    0xf9,0xf9,0x2b,0xbf,0xe0,0x6f,0xde,0x97,0xaf,0xd9,0x39,0xb9,0x3f,0xbe,0x7d,0x7f,
    0xff,0xe1,0xed,0xbb,0xcf,0xe6,0x8f,0x9f,0x5e,0x65,0xbc,0x78,0xf9,0xfa,0x4d,0x66,
    0xd6,0xa6,0xcd,0x1b,0x36,0x6e,0xdb,0xbe,0x65,0xeb,0x9a,0xb5,0xab,0x56,0xaf,0x5b,
    0x1f,0xa5,0x8f,0x5c,0x1a,0xb1,0x64,0xc5,0xca,0x65,0xcb,0xe7,0x2f,0x98,0x3b,0x6f,
    0xd1,0xe2,0x85,0xe1,0xa7,0x4e,0x9f,0x4c,0x34,0x9e,0x3b,0x73,0xf6,0xc8,0xd1,0x43,
    0x87,0x8f,0x9f,0x38,0x96,0x70,0x20,0x76,0xdf,0xfe,0xf8,0x83,0x71,0x86,0x9d,0xbb,
    0xa2,0x77,0xec,0xd9,0x1b,0xb3,0x7b,0xc8,0xd0,0x41,0x83,0x47,0x68,0x87,0x0d,0x2f,
    0xf4,0xf7,0xee,0xd3,0xb3,0x17,0x7e,0xfc,0xf8,0xf1,0xe3,0xc7,0x8f,0x1f,0x3f,0x7e,
    0xfc,0xf8,0xf1,0xe3,0xc7,0x8f,0x1f,0x3f,0x7e,0xfc,0xf8,0xf1,0xe3,0xc7,0x8f,0x1f,
    0x3f,0x7e,0xfc,0xf8,0xf1,0xe3,0xc7,0x8f,0x1f,0x3f,0x7e,0xfc,0xf8,0xf1,0xe3,0xc7,
    0x8f,0x1f,0x3f,0x7e,0xfc,0xf8,0xf1,0xe3,0xc7,0x8f,0x1f,0x3f,0x7e,0xfc,0xf8,0xf1,
    0xe3,0xc7,0x8f,0x1f,0x3f,0x7e,0xfc,0xf8,0xf1,0xe3,0xc7,0x8f,0x1f,0x3f,0x7e,0xfc,
    0xf8,0xf1,0xe3,0xc7,0x8f,0x1f,0x3f,0x7e,0xfc,0xf8,0xf1,0xe3,0xc7,0x8f,0x1f,0x3f,
    0x7e,0xfc,0xf8,0xf1,0xe3,0xc7,0x8f,0x1f,0x3f,0x7e,0xfc,0xf8,0xf1,0xe3,0xc7,0x8f,
    0x1f,0x3f,0x7e,0xfc,0xf8,0xf1,0xe3,0xc7,0x8f,0x1f,0x3f,0x7e,0xfc,0xf8,0xf1,0xe3,
    0xc7,0x8f,0x1f,0x3f,0x7e,0xfc,0xf8,0xf1,0xe3,0xc7,0x8f,0x1f,0x3f,0x7e,0xfc,0xf8,
    0xf1,0xe3,0xff,0xff,0xfc,0x42,0x48,0x65,0x0a,0x9d,0x44,0x14,0xfa,0x4d,0x06,0xa3,
    0x99,0xff,0xf8,0xf1,0xe3,0xc7,0x8f,0x1f,0x3f,0x7e,0xfc,0xf8,0xf1,0xe3,0xc7,0x8f,
    0x1f,0x3f,0x7e,0xfc,0xf8,0xf1,0xe3,0xc7,0x8f,0x1f,0x3f,0x7e,0xfc,0xf8,0xf1,0xe3,
    0xc7,0x8f,0x1f,0x7f,0x71,0xf0,0xbb,0xab,0xdc,0xb4,0x9e,0x4a,0xad,0x42,0xad,0xf6,
    0x70,0xd5,0x78,0x39,0xa8,0x34,0x4a,0x11,0x2d,0x84,0xd0,0x49,0x84,0xdc,0xd6,0x42,
    0x14,0xcd,0x3b,0xab,0xc0,0x29,0x31,0x2e,0x2a,0x24,0x38,0xd0,0x27,0xc0,0x26,0x57,
    0x9f,0xaf,0xb7,0xf4,0x4b,0x88,0x88,0x8f,0xd1,0xe6,0xa5,0x45,0xa6,0xa4,0xcb,0xad,
    0xc2,0xff,0x01,0x5d,0x49,0xc7,0x06
};

/* Mock in-memory OTA storage backend (48 KB: fits 41,024 B raw + 4 KB compressed tail) */
static ALIGN4 u8 g_stage[49152];
static ALIGN4 u8 g_running[49152];
static ALIGN4 u8 g_stream_ring[32768];
static u32 g_activated_size;

typedef struct {
    const u8 *src;
    u32 src_pos;
    u32 src_len;
    u8 *dst;
    u32 dst_pos;
    u32 dst_cap;
} TestZlibStCtx;

static i32 tz_read(void *ctx, u8 *buf, u32 max_len) {
    TestZlibStCtx *c = (TestZlibStCtx *)ctx;
    u32 rem = c->src_len - c->src_pos;
    if (rem == 0) return 0;
    u32 n = rem < max_len ? rem : max_len;
    memcpy(buf, c->src + c->src_pos, n);
    c->src_pos += n;
    return (i32)n;
}
static i32 tz_write(void *ctx, const u8 *buf, u32 len) {
    TestZlibStCtx *c = (TestZlibStCtx *)ctx;
    if (c->dst_pos + len > c->dst_cap) return -1;
    memcpy(c->dst + c->dst_pos, buf, len);
    c->dst_pos += len;
    return 0;
}

static u32 mt_cap(void *c) { (void)c; return sizeof(g_stage); }
static u32 mt_erase(void *c, u32 off, u32 len) {
    (void)c; if (off + len > sizeof(g_stage)) return 0;
    memset(g_stage + off, 0xFF, len); return 1;
}
static u32 mt_write(void *c, u32 off, const u8 *d, u32 len) {
    (void)c; if (off + len > sizeof(g_stage)) return 0;
    memcpy(g_stage + off, d, len); return 1;
}
static u32 mt_read(void *c, u32 off, u8 *b, u32 len) {
    (void)c; if (off + len > sizeof(g_stage)) return 0;
    memcpy(b, g_stage + off, len); return 1;
}
static u32 mt_activate(void *c, u32 sz, u32 allow_no_rb) {
    (void)c; (void)allow_no_rb; g_activated_size = sz; return OTA_ERR_OK;
}
static u32 mt_rcap(void *c) { (void)c; return sizeof(g_running); }
static u32 mt_rread(void *c, u32 off, u8 *b, u32 len) {
    (void)c; if (off + len > sizeof(g_running)) return 0;
    memcpy(b, g_running + off, len); return 1;
}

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
} OtaVtable;

static ALIGN4 u8 g_fwp_running[128];
static u32 mt_fwp_rcap(void *c) { (void)c; return sizeof(g_fwp_running); }
static u32 mt_fwp_rread(void *c, u32 off, u8 *b, u32 len) {
    (void)c; if (off + len > sizeof(g_fwp_running)) return 0u;
    memcpy(b, g_fwp_running + off, len); return 1u;
}
static const OtaVtable g_fwp_vt = {
    mt_cap, mt_erase, mt_write, mt_read, mt_activate, mt_fwp_rcap, mt_fwp_rread,
    0u, 0x0009u, 0u, 0
};

static const OtaVtable g_vt = {
    mt_cap, mt_erase, mt_write, mt_read, mt_activate, mt_rcap, mt_rread,
    1u, 0x52840u, 0x26000u, 0
};

typedef struct {
    const u8 *roots;
    u32 roots_count;
    const u8 *owners;
    u32 owners_count;
    u8 board;
    u8 role;
    u16 _pad;
    u32 min_counter;
} RelPolicy;

static ALIGN4 u8 g_out[1024];
static ALIGN4 u8 g_tmp[1024];
static ALIGN4 u8 g_plan[24576];
static ALIGN4 u8 g_flash[40960];
static ALIGN4 u8 g_ota_sess[4096];

/* Helper: build MCFW signed envelope with 1 or 2 signers */
static u32 build_mcfw_env(u8 *env, u8 board, u8 role, u32 counter, u32 img_len,
                          const u8 *img_sha, const char *ver,
                          const u8 *prv1, const u8 *pub1,
                          const u8 *prv2, const u8 *pub2) {
    u32 vlen = (u32)strlen(ver);
    u32 mlen = 53 + vlen;
    /* Manifest bytes */
    u8 man[96];
    memcpy(man, "MCFW", 4);
    man[4] = 1; /* format v1 */
    man[5] = board;
    man[6] = role;
    man[7] = 0; /* flags */
    wr_le32(man + 8, counter);
    wr_le32(man + 12, img_len);
    memcpy(man + 16, img_sha, 32);
    wr_le32(man + 48, 1700000000u); /* issued */
    man[52] = (u8)vlen;
    memcpy(man + 53, ver, vlen);

    u8 smsg[104];
    memcpy(smsg, "MCFW-SIG", 8);
    memcpy(smsg + 8, man, mlen);

    u32 pos = 0;
    memcpy(env + pos, man, mlen); pos += mlen;
    u8 nsig = prv2 ? 2 : 1;
    env[pos++] = nsig;
    memcpy(env + pos, pub1, 32); pos += 32;
    mc_ed25519_sign(prv1, pub1, smsg, 8 + mlen, env + pos); pos += 64;
    if (prv2) {
        memcpy(env + pos, pub2, 32); pos += 32;
        mc_ed25519_sign(prv2, pub2, smsg, 8 + mlen, env + pos); pos += 64;
    }
    return pos;
}

int test_main(void) {
    u8 sha[32], prvA[64], pubA[32], prvB[64], pubB[32], fpA[32], fpB[32];

    /* 1. CRC32 & Adler32 golden vectors (oneshot + streaming) */
    CHECK_EQ(mc_crc32(0, (const u8 *)"123456789", 9), 0xcbf43926u, "crc32_oneshot");
    u32 c = mc_crc32(0, (const u8 *)"1234", 4);
    c = mc_crc32(c, (const u8 *)"56789", 5);
    CHECK_EQ(c, 0xcbf43926u, "crc32_stream");

    CHECK_EQ(mc_adler32(1, (const u8 *)"Wikipedia", 9), 0x11e60398u, "adler32_oneshot");
    u32 a = mc_adler32(1, (const u8 *)"Wiki", 4);
    a = mc_adler32(a, (const u8 *)"pedia", 5);
    CHECK_EQ(a, 0x11e60398u, "adler32_stream");
    t_pass("crc32_and_adler32_vectors");

    /* 2. DEFLATE / zlib stored, dynamic, raw, zopfli 1-sym & empty dist, bad adler32 */
    i32 n = mc_zlib_decompress(V_ZLIB_STORED, sizeof(V_ZLIB_STORED), g_out, sizeof(g_out));
    CHECK_EQ(n, 18, "zlib_stored_len");
    CHECK_MEM(g_out, "Hello stored zlib!", 18, "zlib_stored_data");

    n = mc_zlib_decompress(V_ZLIB_DYN, sizeof(V_ZLIB_DYN), g_out, sizeof(g_out));
    CHECK(n > 300, "zlib_dyn_len");
    mc_sha256(g_out, (u32)n, sha);
    CHECK_MEM(sha, V_ZLIB_DYN_SHA, 32, "zlib_dyn_sha");

    n = mc_inflate_raw(V_RAW_DEF, sizeof(V_RAW_DEF), g_out, sizeof(g_out));
    CHECK_EQ(n, 144, "raw_deflate_len");
    CHECK_MEM(g_out, "Fixed/Dynamic raw DEFLATE stream test 1234567890", 48, "raw_deflate_prefix");

    n = mc_inflate_raw(V_ZOPFLI_1SYM, sizeof(V_ZOPFLI_1SYM), g_out, sizeof(g_out));
    CHECK_EQ(n, 20, "zopfli_1sym_len");
    for (u32 i = 0; i < 20; i++) CHECK_EQ(g_out[i], 'A', "zopfli_1sym_val");

    n = mc_inflate_raw(V_ZOPFLI_EMPTY, sizeof(V_ZOPFLI_EMPTY), g_out, sizeof(g_out));
    CHECK_EQ(n, 3, "zopfli_empty_len");
    CHECK_MEM(g_out, "AAA", 3, "zopfli_empty_val");

    memcpy(g_tmp, V_ZLIB_DYN, sizeof(V_ZLIB_DYN));
    g_tmp[sizeof(V_ZLIB_DYN) - 1] ^= 0x01;
    CHECK(mc_zlib_decompress(g_tmp, sizeof(V_ZLIB_DYN), g_out, sizeof(g_out)) < 0, "zlib_bad_adler");
    t_pass("deflate_zlib_zopfli_and_rejects");

    /* 3. bsdiff40 roundtrip (+15 / -25 offtin seeks) + OOB reject */
    const char *bs_old = "MeshCore_OLD_Firmware_v1.0_0123456789!";
    const char *bs_exp = "MeshCore_NEW_v2.00123456789_Firmware_!";
    n = mc_bsdiff_apply((const u8 *)bs_old, 38, V_BS_PATCH, sizeof(V_BS_PATCH), g_out, sizeof(g_out));
    CHECK_EQ(n, 38, "bsdiff_len");
    CHECK_MEM(g_out, bs_exp, 38, "bsdiff_bytes");
    CHECK(mc_bsdiff_apply((const u8 *)bs_old, 38, V_BS_PATCH, sizeof(V_BS_PATCH), g_out, 16) < 0, "bsdiff_oob");
    t_pass("bsdiff_apply_roundtrip_and_oob");

    /* 4. MCFW signed release verification (Ed25519 root, owner co-sign, untrusted, board, downgrade, tamper) */
    mc_ed25519_from_seed(V_SEED_A, prvA, pubA);
    mc_ed25519_from_seed(V_SEED_B, prvB, pubB);
    mc_sha256(pubA, 32, fpA);
    mc_sha256(pubB, 32, fpB);

    u8 img_sha[32];
    memset(img_sha, 0x5A, 32);
    ALIGN4 u8 env[384], man_out[96];
    u32 elen = build_mcfw_env(env, 1, 2, 10, 4096, img_sha, "0.9.0", prvA, pubA, 0, 0);

    RelPolicy pol = { fpA, 1, 0, 0, 1, 2, 0, 5 };
    CHECK_EQ(mc_release_verify_envelope(env, elen, &pol, man_out), OTA_ERR_OK, "rel_valid_root");
    CHECK_EQ(rd_le32(man_out + RM_OFF_COUNTER), 10, "rel_counter");
    CHECK_MEM(man_out + RM_OFF_VERSION, "0.9.0", 5, "rel_version");

    /* Owner co-sign required */
    RelPolicy pol_own = { fpA, 1, fpB, 1, 1, 2, 0, 5 };
    CHECK(mc_release_verify_envelope(env, elen, &pol_own, man_out) != OTA_ERR_OK, "rel_missing_owner");
    u32 elen2 = build_mcfw_env(env, 1, 2, 10, 4096, img_sha, "0.9.0", prvA, pubA, prvB, pubB);
    CHECK_EQ(mc_release_verify_envelope(env, elen2, &pol_own, man_out), OTA_ERR_OK, "rel_owner_cosign_ok");

    /* Reject untrusted root, wrong board, downgrade, tampered manifest */
    RelPolicy pol_badroot = { fpB, 1, 0, 0, 1, 2, 0, 5 };
    CHECK(mc_release_verify_envelope(env, elen, &pol_badroot, man_out) != OTA_ERR_OK, "rel_untrusted_root");
    RelPolicy pol_badbrd = { fpA, 1, 0, 0, 9, 2, 0, 5 };
    CHECK(mc_release_verify_envelope(env, elen, &pol_badbrd, man_out) != OTA_ERR_OK, "rel_wrong_board");
    RelPolicy pol_down = { fpA, 1, 0, 0, 1, 2, 0, 10 };
    CHECK(mc_release_verify_envelope(env, elen, &pol_down, man_out) != OTA_ERR_OK, "rel_downgrade");
    env[10] ^= 0x01;
    CHECK(mc_release_verify_envelope(env, elen, &pol, man_out) != OTA_ERR_OK, "rel_tampered");
    t_pass("release_mcfw_ed25519_policy_and_rejects");

    /* 5. MCIP In-Place Sector Planner (build, parse, lowest, reverse, simulated flash install) */
    static ALIGN4 u8 old_img[8192], new_img[8192];
    for (u32 i = 0; i < 8192; i++) {
        old_img[i] = (u8)((i * 3 + 7) & 0xFF);
        new_img[i] = (u8)((i < 4096) ? old_img[i] : ((i * 5 + 13) & 0xFF));
    }
    i32 plen = mc_inplace_build_plan(old_img, 8192, new_img, 8192, 4096, g_plan, sizeof(g_plan));
    CHECK(plen >= 4096, "inplace_build_plan");
    ALIGN4 u8 iph[64];
    CHECK_EQ(mc_inplace_parse_header(g_plan, (u32)plen, iph), 1, "inplace_parse_hdr");
    CHECK_EQ(rd_le32(iph + IPH_OFF_PAGES), 2, "inplace_pages");
    CHECK_EQ(mc_inplace_lowest(iph, 0), 0xFFFFFFFFu, "inplace_lowest_0");
    CHECK_EQ(mc_inplace_lowest(iph, 1), 4096u, "inplace_lowest_1");

    /* Install plan on simulated 40KB flash (app@0, plan@12288, req@32768) */
    memset(g_flash, 0xFF, sizeof(g_flash));
    memcpy(g_flash, old_img, 8192);
    memcpy(g_flash + 12288, g_plan, (u32)plen);
    u8 *reqp = g_flash + 32768;
    memcpy(reqp, "MCRS-IP1", 8);
    wr_le32(reqp + 8,  0u);        wr_le32(reqp + 12, ~0u);
    wr_le32(reqp + 16, (u32)plen); wr_le32(reqp + 20, ~(u32)plen);
    wr_le32(reqp + 24, 8192u);     wr_le32(reqp + 28, ~8192u);
    CHECK_EQ(mc_inplace_install_step(g_flash, sizeof(g_flash), 0, 12288, 32768), 1, "inplace_install_ok");
    CHECK_MEM(g_flash, new_img, 8192, "inplace_installed_matches_new");

    /* Reverse plan builds cleanly */
    i32 rplen = mc_inplace_reverse_plan(old_img, 8192, new_img, 8192, 4096, g_plan, sizeof(g_plan));
    CHECK(rplen >= 4096, "inplace_reverse_plan");
    t_pass("inplace_plan_install_and_reverse");

    /* 6. OTA 0xF0..0xF6 state machine (INFO, BEGIN, DATA + CRC, STATUS, COMMIT) */
    memset(g_stage, 0xFF, sizeof(g_stage));
    memset(g_running, 0xAA, sizeof(g_running));
    g_activated_size = 0;
    mc_ota_init(g_ota_sess, &g_vt, 0);

    u8 ota_rsp[64];
    u32 orlen = mc_ota_handle_req(g_ota_sess, REQ_TYPE_OTA_INFO, 0, 0, ota_rsp, sizeof(ota_rsp));
    CHECK(orlen >= 6 && ota_rsp[0] == 1 && rd_le32(ota_rsp + 1) == sizeof(g_stage), "ota_info_ok");

    /* Build a minimal 128-byte payload with valid MCRS-NRF trailer (last 64B) */
    u8 raw_fw[128];
    memset(raw_fw, 0x55, 64);
    wr_le32(raw_fw + 0, 0x20040000u); /* valid Cortex-M4 SP */
    wr_le32(raw_fw + 4, 0x00026041u); /* valid Thumb Reset_Handler */
    memset(raw_fw + 64, 0, 64);
    memcpy(raw_fw + 64, "MCRS-NRF", 8);
    wr_le32(raw_fw + 72, 64u);        /* app_len */
    wr_le32(raw_fw + 76, 0x26000u);   /* load_addr */
    wr_le32(raw_fw + 80, 0x52840u);   /* chip */
    mc_sha256(raw_fw, 64, raw_fw + 96);

    u8 fw_sha[32];
    mc_sha256(raw_fw, 128, fw_sha);

    /* OTA_REQ_BEGIN: size(4) sha256(32) chunk_size(2) flags(1) */
    u8 req_begin[40];
    wr_le32(req_begin + 0, 128u);
    memcpy(req_begin + 4, fw_sha, 32);
    wr_le16(req_begin + 36, 64u);
    req_begin[38] = OTA_FLAG_CRC32;
    orlen = mc_ota_handle_req(g_ota_sess, REQ_TYPE_OTA_BEGIN, req_begin, 39, ota_rsp, sizeof(ota_rsp));
    CHECK(orlen >= 3 && ota_rsp[0] == OTA_ERR_OK && rd_le16(ota_rsp + 1) == 2, "ota_begin_ok");

    /* Send chunk 1 first (out-of-order!) then chunk 0 with CRC32 */
    u8 req_data[72];
    for (int ci = 1; ci >= 0; ci--) {
        wr_le16(req_data + 0, (u16)ci);
        memcpy(req_data + 2, raw_fw + ci * 64, 64);
        wr_le32(req_data + 66, mc_crc32(0, req_data, 66));
        orlen = mc_ota_handle_req(g_ota_sess, REQ_TYPE_OTA_DATA, req_data, 70, ota_rsp, sizeof(ota_rsp));
        CHECK_EQ(orlen, 0, "ota_data_chunk_ff");
    }

    orlen = mc_ota_handle_req(g_ota_sess, REQ_TYPE_OTA_STATUS, 0, 0, ota_rsp, sizeof(ota_rsp));
    CHECK(orlen >= 5 && ota_rsp[0] == OTA_ERR_OK, "ota_status_ok");

    /* Received but not verified yet: the slot must not start with a valid image head. */
    CHECK_EQ(rd_le32(g_stage), 0xFFFFFFFFu, "ota_unverified_head_not_in_flash");
    CHECK_MEM(g_stage + 4, raw_fw + 4, 124, "ota_rest_in_flash");
    CHECK_EQ(mc_ota_slot_bootable(), 0u, "ota_unverified_slot_not_bootable");

    u8 req_commit[1] = { 0 };
    orlen = mc_ota_handle_req(g_ota_sess, REQ_TYPE_OTA_COMMIT, req_commit, 1, ota_rsp, sizeof(ota_rsp));
    CHECK(orlen >= 1 && ota_rsp[0] == OTA_ERR_OK, "ota_commit_ok");
    CHECK_EQ(g_activated_size, 128u, "ota_activated_size");
    CHECK_MEM(g_stage, raw_fw, 128, "ota_committed_image_exact");
    CHECK_EQ(mc_ota_slot_bootable(), 1u, "ota_committed_slot_bootable");
    t_pass("ota_0xf0_0xf6_ooo_crc32_commit");

    /* 6a0. The slot holds the good image: a transfer that never sends its first sector must
     *      not leave the old head in front of new, unverified bytes. */
    {
        mc_ota_init(g_ota_sess, &g_vt, 0);
        CHECK_EQ(mc_ota_slot_bootable(), 1u, "ota_old_image_still_there");
        u8 big_begin[40];
        memcpy(big_begin, req_begin, sizeof(big_begin));
        wr_le32(big_begin + 0, 4096u + 128u);
        orlen = mc_ota_handle_req(g_ota_sess, REQ_TYPE_OTA_BEGIN, big_begin, 39, ota_rsp, sizeof(ota_rsp));
        CHECK(orlen >= 3 && ota_rsp[0] == OTA_ERR_OK, "ota_tail_only_begin");
        wr_le16(req_data + 0, 64u);     /* offset 4096 */
        memset(req_data + 2, 0x66, 64);
        wr_le32(req_data + 66, mc_crc32(0, req_data, 66));
        mc_ota_handle_req(g_ota_sess, REQ_TYPE_OTA_DATA, req_data, 70, ota_rsp, sizeof(ota_rsp));
        CHECK_EQ(g_stage[4096], 0x66u, "ota_tail_only_written");
        CHECK_EQ(mc_ota_slot_bootable(), 0u, "ota_tail_only_not_bootable");
        t_pass("ota_tail_only_transfer_not_bootable");
    }

    /* 6a. A signed manifest's size/hash with other bytes: COMMIT fails and the slot that
     *     "fw rollback" would boot stays without a head, for raw and zlib transfers. */
    {
        mc_ota_init(g_ota_sess, &g_vt, 0);
        g_activated_size = 0;
        orlen = mc_ota_handle_req(g_ota_sess, REQ_TYPE_OTA_BEGIN, req_begin, 39, ota_rsp, sizeof(ota_rsp));
        CHECK(orlen >= 3 && ota_rsp[0] == OTA_ERR_OK, "ota_evil_begin");
        for (u32 ci = 0; ci < 2; ci++) {
            wr_le16(req_data + 0, (u16)ci);
            memcpy(req_data + 2, raw_fw + ci * 64, 64);
            if (ci == 0) req_data[2 + 40] ^= 0x01; /* attacker's code */
            wr_le32(req_data + 66, mc_crc32(0, req_data, 66));
            mc_ota_handle_req(g_ota_sess, REQ_TYPE_OTA_DATA, req_data, 70, ota_rsp, sizeof(ota_rsp));
        }
        CHECK_EQ(mc_ota_slot_bootable(), 0u, "ota_evil_not_bootable_before_commit");
        orlen = mc_ota_handle_req(g_ota_sess, REQ_TYPE_OTA_COMMIT, req_commit, 1, ota_rsp, sizeof(ota_rsp));
        CHECK(orlen >= 1 && ota_rsp[0] == OTA_ERR_HASH_MISMATCH, "ota_evil_commit_rejected");
        CHECK_EQ(mc_ota_slot_bootable(), 0u, "ota_evil_not_bootable_after_commit");
        CHECK_EQ(g_activated_size, 0u, "ota_evil_not_activated");
        t_pass("ota_unverified_slot_never_bootable");
    }

    /* 6b. Streaming >32 KiB zlib inflate (ring wrap + 17B read chunks + bad Adler-32)
     *     + Full flash-to-flash streaming ZLIB OTA commit (41,024 B in 32 KiB ring!) */
    {
        u8 in_cache[17];
        TestZlibStCtx zc = { V_ZLIB_41K, 0, sizeof(V_ZLIB_41K), g_stage, 0, sizeof(g_stage) };
        McZlibStream zs = { tz_read, &zc, tz_write, &zc, g_stream_ring, in_cache, sizeof(in_cache), sizeof(g_stage) };
        i32 sn = mc_zlib_inflate_stream(&zs);
        CHECK_EQ(sn, 41024, "stream_zlib_41k_len");
        CHECK_EQ(zc.dst_pos, 41024u, "stream_zlib_41k_written");
        mc_sha256(g_stage, 41024, sha);
        CHECK_MEM(sha, V_ZLIB_41K_SHA, 32, "stream_zlib_41k_sha");

        /* Corrupt trailing Adler-32 byte -> must reject! */
        u8 bad_z[sizeof(V_ZLIB_41K)];
        memcpy(bad_z, V_ZLIB_41K, sizeof(V_ZLIB_41K));
        bad_z[sizeof(V_ZLIB_41K) - 1] ^= 0x55;
        TestZlibStCtx zc_bad = { bad_z, 0, sizeof(bad_z), g_stage, 0, sizeof(g_stage) };
        McZlibStream zs_bad = { tz_read, &zc_bad, tz_write, &zc_bad, g_stream_ring, in_cache, sizeof(in_cache), sizeof(g_stage) };
        CHECK(mc_zlib_inflate_stream(&zs_bad) < 0, "stream_zlib_41k_bad_adler");

        /* End-to-end streaming ZLIB OTA commit (41,024 B raw > 32 KiB RAM!) */
        memset(g_stage, 0xFF, sizeof(g_stage));
        g_activated_size = 0;
        mc_ota_init(g_ota_sess, &g_vt, 0);
        u8 zbeg[48];
        wr_le32(zbeg + 0, (u32)sizeof(V_ZLIB_41K));
        memcpy(zbeg + 4, V_ZLIB_41K_SHA, 32);
        wr_le16(zbeg + 36, 128u);
        zbeg[38] = OTA_FLAG_ZLIB | OTA_FLAG_CRC32;
        wr_le32(zbeg + 39, 41024u);
        orlen = mc_ota_handle_req(g_ota_sess, REQ_TYPE_OTA_BEGIN, zbeg, 43, ota_rsp, sizeof(ota_rsp));
        CHECK(orlen >= 3 && ota_rsp[0] == OTA_ERR_OK, "ota_zlib41k_begin_ok");
        u32 total_ch = rd_le16(ota_rsp + 1);
        u8 zdat[140];
        for (u32 ci = 0; ci < total_ch; ci++) {
            u32 off = ci * 128u;
            u32 clen = sizeof(V_ZLIB_41K) - off;
            if (clen > 128u) clen = 128u;
            wr_le16(zdat + 0, (u16)ci);
            memcpy(zdat + 2, V_ZLIB_41K + off, clen);
            wr_le32(zdat + 2 + clen, mc_crc32(0, zdat, 2 + clen));
            orlen = mc_ota_handle_req(g_ota_sess, REQ_TYPE_OTA_DATA, zdat, 6 + clen, ota_rsp, sizeof(ota_rsp));
            CHECK_EQ(orlen, 0, "ota_zlib41k_data");
        }
        orlen = mc_ota_handle_req(g_ota_sess, REQ_TYPE_OTA_COMMIT, req_commit, 1, ota_rsp, sizeof(ota_rsp));
        CHECK(orlen >= 1 && ota_rsp[0] == OTA_ERR_OK, "ota_zlib41k_commit_ok");
        CHECK_EQ(g_activated_size, 41024u, "ota_zlib41k_activated");
        mc_sha256(g_stage, 41024, sha);
        CHECK_MEM(sha, V_ZLIB_41K_SHA, 32, "ota_zlib41k_flash_sha");
        t_pass("stream_zlib_41k_ring_wrap_and_ota_commit");
    }

    /* 7. FwState 3-boot trial rollback FSM + Adaptive pull backoff (#29/#40) */
    ALIGN4 u8 fwst[16];
    memset(fwst, 0, sizeof(fwst));
    fwst[0] = 1; /* trial_slot = 1 */
    fwst[1] = 0; /* prev_slot = 0 */
    fwst[2] = 0; /* boots = 0 */
    fwst[3] = 1; /* booted_slot = 1 */
    CHECK_EQ(mc_fwstate_boot_trial(fwst), 1, "fwstate_boot1");
    CHECK_EQ(mc_fwstate_boot_trial(fwst), 1, "fwstate_boot2");
    CHECK_EQ(mc_fwstate_boot_trial(fwst), 1, "fwstate_boot3");
    CHECK_EQ(mc_fwstate_boot_trial(fwst), 2, "fwstate_boot4_rollback");

    /* Fresh healthy trial: boot 1 -> confirm -> subsequent boot returns 0 (normal) */
    memset(fwst, 0, sizeof(fwst));
    fwst[0] = 1; fwst[1] = 0; fwst[2] = 0; fwst[3] = 1;
    CHECK_EQ(mc_fwstate_boot_trial(fwst), 1, "fwstate_healthy_boot1");
    mc_fwstate_confirm(fwst);
    CHECK_EQ(mc_fwstate_boot_trial(fwst), 0, "fwstate_confirmed_normal");

    u32 b0 = mc_fwpull_next_backoff_ms(0, 200);
    u32 b1 = mc_fwpull_next_backoff_ms(1, 200);
    u32 b2 = mc_fwpull_next_backoff_ms(2, 200);
    CHECK(b0 > 0 && b1 >= b0 && b2 >= b1, "fwpull_backoff_monotonic");
    t_pass("fwstate_trial_rollback_and_backoff");

    /* 8. fwshare 0x1C/0x1D wire codecs + 2-slot FlashFwStore lifecycle */
    {
        /* Build a real signed .mcfd delta: MCFW env + base_len + base_sha256 + dummy patch */
        u8 mcfd[512];
        u8 base_sha[32];
        memset(base_sha, 0x3C, 32);
        u32 d_env_len = build_mcfw_env(mcfd, 10, 2, 301, 4096, img_sha, "1-rs-301", prvA, pubA, 0, 0);
        wr_le32(mcfd + d_env_len, 4096u);
        memcpy(mcfd + d_env_len + 4u, base_sha, 32u);
        for (u32 i = 0; i < 180u; i++) mcfd[d_env_len + 36u + i] = (u8)(i ^ 0xA5u);
        u32 mcfd_len = d_env_len + 36u + 180u;

        /* Header size check: partial -> 0, full -> d_env_len + 36, non-delta -> -1 */
        CHECK_EQ(mc_fwshare_delta_header_size(mcfd, 8u), 0, "fws_dhdr_partial");
        CHECK_EQ(mc_fwshare_delta_header_size(mcfd, mcfd_len), (i32)(d_env_len + 36u), "fws_dhdr_full");
        u8 bad_hdr[8] = { 'B', 'A', 'D', '!', 0, 0, 0, 0 };
        CHECK_EQ(mc_fwshare_delta_header_size(bad_hdr, 8u), -1, "fws_dhdr_invalid");

        /* Query encode/parse roundtrip */
        TestFwQuery qin, qout;
        memset(&qin, 0, sizeof(qin));
        qin.board = 10; qin.role = 2; qin.channel = 0; qin.fresh = 1;
        qin.counter = 300; qin.base_len = 4096;
        memcpy(qin.base_sha8, base_sha, 8u);
        qin.max_file = 65536;
        u8 qwire[32];
        CHECK_EQ(mc_fwshare_encode_query(&qin, qwire), 31u, "fws_q_enc_len");
        CHECK_EQ(mc_fwshare_parse_query(qwire, 31u, &qout), 1u, "fws_q_parse_ok");
        CHECK_EQ(qout.board, 10u, "fws_q_board");
        CHECK_EQ(qout.role, 2u, "fws_q_role");
        CHECK_EQ(qout.fresh, 1u, "fws_q_fresh");
        CHECK_EQ(qout.counter, 300u, "fws_q_ctr");
        CHECK_EQ(qout.base_len, 4096u, "fws_q_blen");
        CHECK_MEM(qout.base_sha8, base_sha, 8u, "fws_q_sha8");

        /* FlashFwStore: offline -> UNAVAILABLE, online -> FETCHING -> complete -> READY -> GET */
        memset(g_fwcache_ram, 0xFF, sizeof(g_fwcache_ram));
        mc_fwstore_init(&g_tfl_ops, 0u, 4096u, 2u);
        mc_fwstore_sync(0u, "nw.ommesh.ru", 10u);

        u8 rsp[172];
        u32 rl = mc_fwshare_answer(0x1Cu, qwire, 31u, 10u, rsp, sizeof(rsp));
        CHECK(rl >= 1u && rsp[0] == 3u /* UNAVAILABLE */, "fws_offline_unavail");

        mc_fwstore_sync(1u, "nw.ommesh.ru", 11u);
        rl = mc_fwshare_answer(0x1Cu, qwire, 31u, 12u, rsp, sizeof(rsp));
        CHECK(rl >= 3u && rsp[0] == 1u /* FETCHING */, "fws_online_fetching");

        TestFwFetchJob job;
        CHECK_EQ(mc_fwstore_take_pending_fetch(&job), 1u, "fws_take_job");
        CHECK_EQ(job.query.board, 10u, "fws_job_board");
        CHECK_EQ(job.query.role, 2u, "fws_job_role");
        memcpy(g_fwcache_ram + job.flash_addr, mcfd, mcfd_len);
        CHECK_EQ(mc_fwstore_complete_fetch(&job, mcfd_len, 13u), 1u, "fws_complete_ok");

        /* Now 0x1C returns READY with exact len, id, counter=301, version="1-rs-301" */
        rl = mc_fwshare_answer(0x1Cu, qwire, 31u, 14u, rsp, sizeof(rsp));
        CHECK(rl >= 14u && rsp[0] == 0u /* READY */, "fws_ready");
        CHECK_EQ(rd_le32(rsp + 1u), mcfd_len, "fws_ready_len");
        u32 fid = rd_le32(rsp + 5u);
        CHECK_EQ(rd_le32(rsp + 9u), 301u, "fws_ready_ctr");
        CHECK_EQ(rsp[13], 8u, "fws_ready_vlen");
        CHECK_MEM(rsp + 14u, "1-rs-301", 8u, "fws_ready_ver");

        qwire[31] = 1u;
        rl = mc_fwshare_answer(0x1Cu, qwire, 32u, 14u, rsp, sizeof(rsp));
        CHECK(rl >= 14u && rsp[0] == 0u && rd_le32(rsp + 5u) == fid, "fws_raw_can_use_delta");

        /* 0x1D piece reads match mcfd byte-for-byte */
        u32 got_off = 0u;
        while (got_off < mcfd_len) {
            u8 greq[9];
            wr_le32(greq + 0u, fid);
            wr_le32(greq + 4u, got_off);
            greq[8] = 156u;
            rl = mc_fwshare_answer(0x1Du, greq, 9u, 15u, rsp, sizeof(rsp));
            CHECK(rl > 5u && rsp[0] == 0u /* READY */, "fws_get_ok");
            CHECK_EQ(rd_le32(rsp + 1u), got_off, "fws_get_off");
            u32 plen_got = rl - 5u;
            CHECK_MEM(rsp + 5u, mcfd + got_off, plen_got, "fws_get_bytes");
            got_off += plen_got;
        }
        CHECK_EQ(got_off, mcfd_len, "fws_get_complete");

        /* Wrong file_id -> CHANGED (4); counter >= 301 -> NONE (2) */
        u8 bad_greq[9];
        wr_le32(bad_greq + 0u, fid ^ 0x1234u);
        wr_le32(bad_greq + 4u, 0u);
        bad_greq[8] = 156u;
        rl = mc_fwshare_answer(0x1Du, bad_greq, 9u, 16u, rsp, sizeof(rsp));
        CHECK(rl >= 1u && rsp[0] == 4u /* CHANGED */, "fws_get_changed");

        qin.counter = 301u;
        qin.fresh = 0u;
        mc_fwshare_encode_query(&qin, qwire);
        rl = mc_fwshare_answer(0x1Cu, qwire, 31u, 17u, rsp, sizeof(rsp));
        CHECK(rl >= 1u && rsp[0] == 2u /* NONE */, "fws_up_to_date");

        /* Full signed .mcfw fallback acceptance (unknown base_sha8, file_len == env_len + image_len) */
        {
            u8 full_mcfw[1024];
            u8 raw_img[256];
            for (u32 i = 0u; i < sizeof(raw_img); i++) raw_img[i] = (u8)(i ^ 0x5Au);
            u8 raw_sha[32];
            mc_sha256(raw_img, sizeof(raw_img), raw_sha);
            u32 f_env = build_mcfw_env(full_mcfw, 10, 2, 305, sizeof(raw_img), raw_sha, "1-rs-305", prvA, pubA, 0, 0);
            memcpy(full_mcfw + f_env, raw_img, sizeof(raw_img));
            u32 full_len = f_env + (u32)sizeof(raw_img);

            mc_fwstore_clear_cache();
            qin.counter = 300u;
            qin.base_sha8[0] ^= 0xFFu; /* unknown running SHA -> no delta, full .mcfw fallback */
            qin.raw = 1u;
            CHECK_EQ(mc_fwshare_encode_query(&qin, qwire), 32u, "fws_query_raw_len");
            CHECK_EQ(mc_fwshare_parse_query(qwire, 31u, &qout), 1u, "fws_query_legacy");
            CHECK(!qout.raw && qout.base_len, "fws_base_len_is_not_raw");
            rl = mc_fwshare_answer(0x1Cu, qwire, 32u, 100u, rsp, sizeof(rsp));
            CHECK(rl >= 3u && rsp[0] == 1u /* FETCHING */, "fws_full_fetching");
            CHECK_EQ(mc_fwstore_take_pending_fetch(&job), 1u, "fws_full_take_job");
            memcpy(g_fwcache_ram + job.flash_addr, full_mcfw, full_len);
            CHECK_EQ(mc_fwstore_complete_fetch(&job, full_len, 101u), 1u, "fws_full_mcfw_complete_ok");

            rl = mc_fwshare_answer(0x1Cu, qwire, 32u, 102u, rsp, sizeof(rsp));
            CHECK(rl >= 14u && rsp[0] == 0u /* READY */, "fws_full_mcfw_ready");
            CHECK_EQ(rd_le32(rsp + 1u), full_len, "fws_full_mcfw_len");
            CHECK_EQ(rd_le32(rsp + 9u), 305u, "fws_full_mcfw_ctr");
            u8 get[10] = {0};
            wr_le32(get, rd_le32(rsp + 5u));
            get[8] = 156u;
            rl = mc_fwshare_answer(0x1Du, get, sizeof(get), 102u, rsp, sizeof(rsp));
            CHECK(rl == 1u && rsp[0] == 4u, "fws_legacy_get_raw_blocked");
            get[9] = 1u;
            rl = mc_fwshare_answer(0x1Du, get, sizeof(get), 102u, rsp, sizeof(rsp));
            CHECK(rl == 161u && rsp[0] == 0u, "fws_raw_get");
            qwire[31] = 0u;
            rl = mc_fwshare_answer(0x1Cu, qwire, 32u, 103u, rsp, sizeof(rsp));
            CHECK(rl && rsp[0] != 0u, "fws_legacy_no_raw_cache_hit");
            CHECK_EQ(mc_fwstore_take_pending_fetch(&job), 1u, "fws_legacy_fetch_delta");
            memcpy(g_fwcache_ram + job.flash_addr, full_mcfw, full_len);
            CHECK_EQ(mc_fwstore_complete_fetch(&job, full_len, 104u), 0u, "fws_legacy_reject_full");
            qin.raw = 0u;
        }

        /* Transient vs permanent fail cooldowns + mc_fwstore_clear_cache() */
        mc_fwstore_record_fail(&job, 1000u, "conn");
        CHECK_EQ(mc_fwstore_in_fail_cooldown(1030u), 1u, "fws_transient_cooldown_active_30s");
        CHECK_EQ(mc_fwstore_in_fail_cooldown(1050u), 0u, "fws_transient_cooldown_expired_50s");

        mc_fwstore_record_fail(&job, 2000u, "bad size");
        CHECK_EQ(mc_fwstore_in_fail_cooldown(2500u), 1u, "fws_perm_cooldown_active_500s");
        mc_fwstore_clear_cache();
        CHECK_EQ(mc_fwstore_in_fail_cooldown(2500u), 0u, "fws_clear_cache_resets_cooldown");

        /* D352: mc_fwstore_sync(0 -> 1) clears cooldown & last_err; 1 -> 1 keeps cooldown */
        mc_fwstore_sync(1u, "nw.ommesh.ru", 3000u);
        mc_fwstore_record_fail(&job, 3000u, "timeout");
        CHECK_EQ(mc_fwstore_in_fail_cooldown(3010u), 1u, "fws_sync_cd_active");
        CHECK(mc_fwstore_last_error()[0] != '\0', "fws_sync_last_err_set");
        mc_fwstore_sync(1u, NULL, 3011u);
        CHECK_EQ(mc_fwstore_in_fail_cooldown(3011u), 1u, "fws_sync_1to1_keeps_cd");
        mc_fwstore_sync(0u, NULL, 3012u);
        mc_fwstore_sync(1u, NULL, 3013u);
        CHECK_EQ(mc_fwstore_in_fail_cooldown(3013u), 0u, "fws_sync_0to1_clears_cd");
        CHECK_EQ((u32)mc_fwstore_last_error()[0], 0u, "fws_sync_0to1_clears_last_err");

        /* D352: Offline mc_fwstore_refresh() does NOT consume the 300s rate-limit slot */
        mc_fwstore_clear_cache();
        qin.counter = 300u; qin.fresh = 0u;
        job.query = qin;
        mc_fwstore_record_miss(&job, 4000u);
        mc_fwstore_sync(0u, "nw.ommesh.ru", 4010u);
        mc_fwstore_refresh(&qin, 4010u); /* offline: must be a no-op */
        mc_fwstore_sync(1u, "nw.ommesh.ru", 4020u);
        mc_fwshare_encode_query(&qin, qwire);
        rl = mc_fwshare_answer(0x1Cu, qwire, 31u, 4020u, rsp, sizeof(rsp));
        CHECK(rl >= 1u && rsp[0] == 2u /* NONE */, "fws_off_refresh_kept_miss");
        qin.fresh = 1u;
        mc_fwshare_encode_query(&qin, qwire);
        rl = mc_fwshare_answer(0x1Cu, qwire, 31u, 4025u, rsp, sizeof(rsp));
        CHECK(rl >= 3u && rsp[0] == 1u /* FETCHING */, "fws_online_refresh_not_blocked_by_offline_call");
        CHECK_EQ(mc_fwstore_take_pending_fetch(&job), 1u, "fws_online_refresh_queued_job");
        /* Second refresh within 300s IS rate-limited; after 300s succeeds again */
        mc_fwstore_record_miss(&job, 4030u);
        rl = mc_fwshare_answer(0x1Cu, qwire, 31u, 4040u, rsp, sizeof(rsp));
        CHECK(rl >= 1u && rsp[0] == 2u /* NONE */, "fws_refresh_300s_ratelimit_enforced");
        rl = mc_fwshare_answer(0x1Cu, qwire, 31u, 4330u, rsp, sizeof(rsp));
        CHECK(rl >= 3u && rsp[0] == 1u /* FETCHING */, "fws_refresh_works_after_300s");
        CHECK_EQ(mc_fwstore_take_pending_fetch(&job), 1u, "fws_refresh_after_300s_job");

        /* D352: fws_is_transient_err covers "slow", "ovf", and "http 502" (45s, not 600s) */
        {
            static const char *const k_tr[3] = { "slow", "ovf", "http 502" };
            for (u32 ti = 0u; ti < 3u; ti++) {
                u32 t0 = 5000u + ti * 1000u;
                mc_fwstore_record_fail(&job, t0, k_tr[ti]);
                CHECK_EQ(mc_fwstore_in_fail_cooldown(t0 + 30u), 1u, "fws_tr_active_30s");
                CHECK_EQ(mc_fwstore_in_fail_cooldown(t0 + 46u), 0u, "fws_tr_expired_46s");
            }
            mc_fwstore_record_fail(&job, 9000u, "http 400");
            CHECK_EQ(mc_fwstore_in_fail_cooldown(9500u), 1u, "fws_http400_perm_cooldown");
            mc_fwstore_clear_cache();
        }

        /* Verify hal_wdt_feed was exercised during OTA staging/verification above */
        CHECK(g_wdt_feeds > 0u, "ota_fed_wdt");
        t_pass("fwshare_codecs_and_flash_store");
    }

    /* 9. D352: fwpull 0->1 wake from FWP_STEP_SLEEP (including rising edge during FWP_STEP_QUERY)
     *    and pinned fw_source_len > 0 guard against spurious wake */
    {
        static NodeState fwp_node;
        static Packet fwp_tx, fwp_rx;
        static RelPolicy fwp_pol;
        TestFwFetchJob wjob;

        memset(g_fwp_running, 0, sizeof(g_fwp_running));
        g_fwp_running[0] = 0xE9u; g_fwp_running[1] = 1u;
        g_fwp_running[12] = 0x09u; g_fwp_running[13] = 0x00u;
        g_fwp_running[23] = 1u;
        wr_le32(g_fwp_running + 28u, 48u);
        for (u32 i = 0u; i < 48u; i++) g_fwp_running[32u + i] = (u8)(0x20u + i);
        mc_sha256(g_fwp_running, 96u, g_fwp_running + 96u);

        memset(&fwp_node, 0, sizeof(fwp_node));
        memcpy(fwp_node.prv_key, prvA, 64u);
        memcpy(fwp_node.pub_key, pubA, 32u);
        fwp_node.role     = MC_ADV_TYPE_REPEATER;
        fwp_node.board_id = 10u;
        fwp_node.neighbor_count = 1u;
        memcpy(fwp_node.neighbors[0].pub_key, pubB, 32u);
        fwp_node.neighbors[0].hops  = 0u;
        fwp_node.neighbors[0].flags = MC_ADV_TYPE_REPEATER;
        fwp_node.neighbors[0].snr   = 40;

        memset(&g_cli_prefs, 0, sizeof(g_cli_prefs));
        g_cli_prefs.fw_mode     = 2u; /* auto:install */
        g_cli_prefs.fw_root_cnt = 1u;
        g_rptr_wifi_en          = 0u;
        g_rptr_wifi_ssid[0]     = 0u;

        memset(g_ota_sess, 0, sizeof(g_ota_sess));
        mc_ota_init(g_ota_sess, &g_fwp_vt, 0);
        fwp_pol.roots = fpA; fwp_pol.roots_count = 1u;
        fwp_pol.owners = 0;  fwp_pol.owners_count = 0u;
        fwp_pol.board = 10u; fwp_pol.role = 1u; fwp_pol._pad = 0u; fwp_pol.min_counter = 300u;
        mc_ota_set_policy(g_ota_sess, &fwp_pol, 10u, 1u, 300u);

        RadioParams cfg = {0};
        cfg.bw_hz = 62500u;
        for (u32 sf = 7u; sf <= 12u; sf += 5u) {
            cfg.sf = (u8)sf;
            cfg.cr = 5u;
            u32 fast = mc_fwpull_wait_ms(&cfg, 53u, 1u, 1000u);
            cfg.cr = 8u;
            u32 query = mc_fwpull_wait_ms(&cfg, 85u, 0u, 1000u);
            u32 get = mc_fwpull_wait_ms(&cfg, 53u, 1u, 1000u);
            CHECK(query >= mc_radio_airtime_ms(&cfg, 85u) + mc_radio_airtime_ms(&cfg, 70u) + 4000u, "query_air");
            CHECK(get >= mc_radio_airtime_ms(&cfg, 53u) + mc_radio_airtime_ms(&cfg, 182u) + 4000u, "get_air");
            CHECK(get > fast && get > query, "get_cr_and_size");
            CHECK(get < mc_fwpull_wait_ms(&cfg, 53u, 1u, 2000u), "get_duty");
            CHECK(sf == 7u ? query < 8000u : query > 8000u, "query_dynamic_timeout");
        }
        t_pass("fwp_airtime_sf7_sf12_bw62500");

        /* 9A: Wi-Fi comes online DURING FWP_STEP_QUERY -> must still wake upon entering FWP_STEP_SLEEP */
        memset(g_fwcache_ram, 0xFF, sizeof(g_fwcache_ram));
        mc_fwstore_init(&g_tfl_ops, 0u, 4096u, 2u);
        mc_fwstore_sync(0u, "nw.ommesh.ru", 10u);
        mc_fwpull_init(10000u, 1u);
        CHECK_EQ(mc_fwpull_trigger(&fwp_node, g_ota_sess, 10000u, 0u), 1u, "fwp9a_trig");
        CHECK_EQ(mc_fwpull_poll(&fwp_node, g_ota_sess, 10000u, &fwp_tx), 1u, "fwp9a_lora_query_tx");

        mc_fwpull_tx_result(&fwp_node, &fwp_tx, 10500u, 1u);

        /* Wi-Fi comes online while fwpull is still in FWP_STEP_QUERY */
        mc_fwstore_sync(1u, "nw.ommesh.ru", 11u);
        CHECK_EQ(mc_fwpull_poll(&fwp_node, g_ota_sess, 11000u, &fwp_tx), 0u, "fwp9a_poll_during_query");

        /* LoRa peer replies UNAVAILABLE -> fwpull enters 1h FWP_STEP_SLEEP */
        {
            u8 sec[32], qplain[128], ans[8];
            CHECK_EQ(mc_ed25519_key_exchange(prvB, pubA, sec), 1u, "fwp9a_ecdh");
            i32 qdl = mc_mac_then_decrypt(sec, qplain, fwp_tx.payload + 33u, (u32)(fwp_tx.payload_len - 33u));
            CHECK(qdl >= 6, "fwp9a_dec_query");
            memcpy(ans, qplain, 4u);
            ans[4] = 3u; /* FWSHARE_ST_UNAVAILABLE */
            memset(&fwp_rx, 0, sizeof(fwp_rx));
            fwp_rx.header     = (u8)((MC_PT_RESPONSE << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
            fwp_rx.payload[0] = pubA[0];
            fwp_rx.payload[1] = pubB[0];
            u32 elen = mc_encrypt_then_mac(sec, fwp_rx.payload + 2u, ans, 5u);
            fwp_rx.payload_len = (u16)(2u + elen);
            CHECK_EQ(mc_fwpull_rx_response(&fwp_node, g_ota_sess, &fwp_rx, 11500u), 1u, "fwp9a_rx_unavail");
        }
        /* Next poll 1s later MUST wake immediately from FWP_STEP_SLEEP and queue Wi-Fi fetch! */
        CHECK_EQ(mc_fwpull_poll(&fwp_node, g_ota_sess, 12500u, &fwp_tx), 0u, "fwp9a_woke_wifi_not_lora");
        CHECK_EQ(mc_fwstore_take_pending_fetch(&wjob), 1u, "fwp9a_queued_wifi_fetch_on_sleep_wake");

        /* 9B: Direct 0->1 wake while already in FWP_STEP_SLEEP (no LoRa neighbors) */
        fwp_node.neighbor_count = 0u;
        mc_fwstore_init(&g_tfl_ops, 0u, 4096u, 2u);
        mc_fwstore_sync(0u, "nw.ommesh.ru", 20u);
        mc_fwpull_init(20000u, 1u);
        CHECK_EQ(mc_fwpull_trigger(&fwp_node, g_ota_sess, 20000u, 0u), 1u, "fwp9b_trig");
        CHECK_EQ(mc_fwpull_poll(&fwp_node, g_ota_sess, 20000u, &fwp_tx), 0u, "fwp9b_sleep_offline");
        CHECK_EQ(mc_fwpull_poll(&fwp_node, g_ota_sess, 25000u, &fwp_tx), 0u, "fwp9b_still_asleep_offline");
        CHECK_EQ(mc_fwstore_take_pending_fetch(&wjob), 0u, "fwp9b_no_job_offline");
        mc_fwstore_sync(1u, "nw.ommesh.ru", 26u);
        CHECK_EQ(mc_fwpull_poll(&fwp_node, g_ota_sess, 26000u, &fwp_tx), 0u, "fwp9b_woke_on_0to1");
        CHECK_EQ(mc_fwstore_take_pending_fetch(&wjob), 1u, "fwp9b_queued_wifi_fetch");

        /* 9C: Pinned LoRa source (fw_source_len > 0) does NOT spuriously wake on Wi-Fi 0->1 */
        fwp_node.neighbor_count = 1u;
        g_cli_prefs.fw_source_len = 4u;
        memcpy(g_cli_prefs.fw_source, pubB, 4u);
        mc_fwstore_init(&g_tfl_ops, 0u, 4096u, 2u);
        mc_fwstore_sync(0u, "nw.ommesh.ru", 30u);
        mc_fwpull_skip_release(305u);
        mc_fwpull_init(30000u, 1u);
        CHECK_EQ(mc_fwpull_trigger(&fwp_node, g_ota_sess, 30000u, 0u), 1u, "fwp9c_trig");
        CHECK_EQ(mc_fwpull_poll(&fwp_node, g_ota_sess, 30000u, &fwp_tx), 1u, "fwp9c_lora_query_tx");
        mc_fwpull_tx_result(&fwp_node, &fwp_tx, 30050u, 1u);
        {
            u8 sec[32], qplain[128], ans[9];
            CHECK_EQ(mc_ed25519_key_exchange(prvB, pubA, sec), 1u, "fwp9c_ecdh");
            i32 qdl = mc_mac_then_decrypt(sec, qplain, fwp_tx.payload + 33u, (u32)(fwp_tx.payload_len - 33u));
            CHECK(qdl >= 38 && qplain[37] == 1u, "fwp9c_dec_query");
            CHECK_EQ(rd_le32(qplain + 8u), 305u, "fwp_rollback_counter_floor");
            mc_fwpull_skip_release(0u);
            memcpy(ans, qplain, 4u);
            ans[4] = 6u; /* FWSHARE_ST_TOO_LARGE */
            wr_le32(ans + 5u, 200000u);
            memset(&fwp_rx, 0, sizeof(fwp_rx));
            fwp_rx.header     = (u8)((MC_PT_RESPONSE << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
            fwp_rx.payload[0] = pubA[0];
            fwp_rx.payload[1] = pubB[0];
            u32 elen = mc_encrypt_then_mac(sec, fwp_rx.payload + 2u, ans, 9u);
            fwp_rx.payload_len = (u16)(2u + elen);
            CHECK_EQ(mc_fwpull_rx_response(&fwp_node, g_ota_sess, &fwp_rx, 30500u), 1u, "fwp9c_rx_too_large");
        }
        mc_fwstore_sync(1u, "nw.ommesh.ru", 32u);
        CHECK_EQ(mc_fwpull_poll(&fwp_node, g_ota_sess, 32000u, &fwp_tx), 0u, "fwp9c_pinned_no_spurious_lora");
        CHECK_EQ(mc_fwstore_take_pending_fetch(&wjob), 0u, "fwp9c_pinned_no_spurious_wifi");
        t_pass("fwpull_wifi_online_wake_and_pinned_source_guard");

        /* A busy queue must not time out a request, or accept an unsent tag. */
        fwp_node.radio = cfg;
        mc_fwstore_sync(0u, NULL, 40u);
        mc_fwpull_skip_release(305u);
        mc_fwpull_init(40000u, 1u);
        CHECK(mc_fwpull_trigger(&fwp_node, g_ota_sess, 40000u, 0u), "fwp_tx_start");
        CHECK(mc_fwpull_poll(&fwp_node, g_ota_sess, 40000u, &fwp_tx), "fwp_tx_pending");
        CHECK(!mc_fwpull_poll(&fwp_node, g_ota_sess, 100000u, &fwp_tx), "fwp_no_timeout_in_queue");
        mc_fwpull_tx_result(&fwp_node, &fwp_tx, 100000u, 0u);
        CHECK(mc_fwpull_poll(&fwp_node, g_ota_sess, 100500u, &fwp_tx), "fwp_requeue");
        mc_fwpull_tx_result(&fwp_node, &fwp_tx, 120000u, 1u);
        u32 due = 120000u + mc_fwpull_wait_ms(&cfg, fwp_tx.payload_len + 2u, 0u, g_cli_prefs.af_x1000);
        CHECK(!mc_fwpull_poll(&fwp_node, g_ota_sess, due - 1u, &fwp_tx), "fwp_wait_from_tx_done");
        CHECK(mc_fwpull_poll(&fwp_node, g_ota_sess, due, &fwp_tx), "fwp_timeout_retry");
        mc_fwpull_tx_result(&fwp_node, &fwp_tx, due + 100u, 1u);
        t_pass("fwp_deadline_after_tx_done");

        u8 secret[32], decoded[64], offer[18] = {0};
        CHECK(mc_ed25519_key_exchange(prvB, pubA, secret), "skip_ecdh");
        CHECK(mc_mac_then_decrypt(secret, decoded, fwp_tx.payload + 33u, fwp_tx.payload_len - 33u) >= 38, "skip_query");
        memcpy(offer, decoded, 4u);
        wr_le32(offer + 5u, 1024u);
        wr_le32(offer + 9u, 1u);
        wr_le32(offer + 13u, 305u);
        fwp_rx.payload_len = (u16)(2u + mc_encrypt_then_mac(secret, fwp_rx.payload + 2u, offer, sizeof(offer)));
        CHECK(mc_fwpull_rx_response(&fwp_node, g_ota_sess, &fwp_rx, due + 200u), "skip_offer");
        CHECK(!mc_fwpull_poll(&fwp_node, g_ota_sess, due + 5000u, &fwp_tx), "skip_no_get");
        mc_fwpull_skip_release(0u);
        g_cli_prefs.fw_source_len = 0u;
        t_pass("fwp_skip_rolled_back_offer");
    }

    t_puts("=== ALL OTA TESTS PASSED ===\n");
    return 0;
}
