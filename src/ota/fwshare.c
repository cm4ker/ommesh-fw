/* ============================================================================
 * MeshCore Shared Freestanding C — Mesh Firmware Distribution (`fwshare`)
 * 100% wire-compatible with meshcore-rs crates/meshcore/src/fwshare.rs and
 * firmware/common/src/fwstore.rs:
 *   - ANON_REQ_TYPE_FW_QUERY (0x1C) & ANON_REQ_TYPE_FW_GET (0x1D)
 *   - .mcfd delta header parser & owner8 signature check
 *   - 2-slot flash delta cache (tail of running ESP32 OTA slot or RAM sim)
 * ============================================================================ */
#include "mc_core.h"
#include "mc_ota.h"

extern void hal_wdt_feed(void)   __attribute__((weak));
extern void hal_ble_poll(u32 ms) __attribute__((weak));
extern u32  hal_millis(void)     __attribute__((weak));

#define FWS_MISS_SECS            600u
#define FWS_REFRESH_SECS         300u   /* Rust fwstore.rs REFRESH_SECS */
#define FWS_FAIL_SECS            600u
#define FWS_TRANSIENT_FAIL_SECS  45u    /* short retry for transient net/transport errors */
#define FWS_STALE_SECS           3600u
#define FWS_FETCH_RETRY_S 30u    /* Rust fwstore.rs FETCH_RETRY_SECS */
#define FWS_MAX_MISSES    8u
#define FWS_MAX_REFRESH   8u
#define FWS_FRESH_BIT     0x80u

typedef struct {
    u8  board;
    u8  role;
    u8  channel;
    u8  _pad;
    u32 base_len;
    u8  base_sha8[8];
    u8  owner8[8];
} FwKey;

typedef struct {
    u8    used_flag;
    u8    ver_len;
    u16   _pad;
    FwKey key;
    u32   len;
    u32   id;
    u32   counter;
    u32   used_sec;
    u32   serve_sec;
    u32   fresh_until_sec;
    char  version[32];
} FwSlot;

typedef struct {
    u8    active;
    u8    _pad[3];
    FwKey key;
    u32   counter;
    u32   until_sec;
} FwMiss;

typedef struct {
    u8    active;
    u8    _pad[3];
    FwKey key;
    u32   at_sec;
} FwRefreshRec;

typedef struct {
    const FlashOps *fl;
    u32   region_base;
    u32   slot_size;
    u32   num_slots;
    u32   online;
    u32   failed_until_sec;
    char  server[64];
    char  status[96];
    char  last_err[32];

    FwSlot       slots[FWSHARE_STORE_SLOTS];
    FwMiss       misses[FWS_MAX_MISSES];
    FwRefreshRec refreshed[FWS_MAX_REFRESH];

    u8         fetching;
    u8         pending_ready;
    u8         pending_self;
    u8         discard_fetch;
    FwFetchJob pending_job;
} FwStoreState;

static FwStoreState g_fwstore;

/* ============================================================================
 * Board / Role / Channel Name Slugs (exact match with release.rs)
 * ============================================================================ */
const char *mc_fwshare_board_name(u8 board) {
    switch (board) {
        case MCEP_BOARD_HELTEC_V4:          return "heltec-v4";
        case MCEP_BOARD_HELTEC_V3:          return "heltec-v3";
        case MCEP_BOARD_XIAO_C6:            return "xiao-c6";
        case MCEP_BOARD_T_ECHO:             return "t-echo";
        case MCEP_BOARD_PROMICRO:           return "promicro";
        case MCEP_BOARD_HELTEC_PAPER:       return "heltec-paper";
        case MCEP_BOARD_HELTEC_T114:        return "heltec-t114";
        case MCEP_BOARD_T3S3:               return "t3s3";
        case MCEP_BOARD_HELTEC_T096:        return "heltec-t096";
        case MCEP_BOARD_HELTEC_MESH_POCKET: return "heltec-mesh-pocket";
        case MCEP_BOARD_M5STACK_E22:        return "m5stack-e22";
        case MCEP_BOARD_HELTEC_V4_R8:       return "heltec-v4-r8";
        default:                            return "?";
    }
}

const char *mc_fwshare_role_name(u8 role) {
    if (role == MCEP_ROLE_REPEATER)  return "repeater";
    if (role == MCEP_ROLE_COMPANION) return "companion";
    return "?";
}

const char *mc_fwshare_channel_name(u8 ch) {
    return (ch == 1u) ? "dev" : "stable";
}

/* ============================================================================
 * Wire Codecs: FwQuery & .mcfd DeltaHeader
 * ============================================================================ */
u32 mc_fwshare_parse_query(const u8 *data, u32 len, FwQuery *out) {
    if (!data || !out || len < 18u) return 0u;
    memset(out, 0, sizeof(*out));
    out->board    = data[0];
    out->role     = data[1];
    out->counter  = mc_rd_le32(data + 2u);
    out->base_len = mc_rd_le32(data + 6u);
    memcpy(out->base_sha8, data + 10u, 8u);
    if (len >= 19u) {
        u8 ch = data[18];
        out->fresh   = (ch & FWS_FRESH_BIT) ? 1u : 0u;
        out->channel = ((ch & (u8)~FWS_FRESH_BIT) == 1u) ? 1u : 0u;
    }
    if (len >= 27u) {
        memcpy(out->owner8, data + 19u, 8u);
    }
    u32 mf = 0u;
    if (len >= 31u) {
        mf = mc_rd_le32(data + 27u);
    }
    out->max_file = (mf != 0u) ? mf : FWSHARE_MAX_LORA_FILE;
    return 1u;
}

u32 mc_fwshare_encode_query(const FwQuery *q, u8 *out31) {
    if (!q || !out31) return 0u;
    out31[0] = q->board;
    out31[1] = q->role;
    mc_wr_le32(out31 + 2u, q->counter);
    mc_wr_le32(out31 + 6u, q->base_len);
    memcpy(out31 + 10u, q->base_sha8, 8u);
    out31[18] = (u8)((q->channel ? 1u : 0u) | (q->fresh ? FWS_FRESH_BIT : 0u));
    memcpy(out31 + 19u, q->owner8, 8u);
    mc_wr_le32(out31 + 27u, q->max_file ? q->max_file : FWSHARE_MAX_LORA_FILE);
    return 31u;
}

i32 mc_fwshare_delta_header_size(const u8 *head, u32 len) {
    if (!head || len < 4u) return 0;
    if (head[0] != 'M' || head[1] != 'C' || head[2] != 'F' || head[3] != 'W') return -1;
    if (len < 54u) return 0;
    u32 vlen = head[52];
    if (vlen == 0u || vlen > 32u) return -1;
    u32 nsig_off = 53u + vlen;
    if (len <= nsig_off) return 0;
    u32 nsig = head[nsig_off];
    if (nsig > (u32)MCFW_MAX_SIGNATURES) return -1;
    u32 env_len = nsig_off + 1u + nsig * 96u;
    if (env_len > (u32)OTA_MAX_ENVELOPE) return -1;
    return (i32)(env_len + 36u);
}

u32 mc_fwshare_parse_delta_header(const u8 *head, u32 len, FwDeltaHeader *out) {
    if (!head || !out) return 0u;
    i32 need = mc_fwshare_delta_header_size(head, len);
    if (need <= 36 || len < (u32)need) return 0u;
    u32 env_len = (u32)need - 36u;
    if (!mc_release_parse_manifest(head, env_len, &out->manifest)) return 0u;
    out->envelope_len = env_len;
    out->base_len     = mc_rd_le32(head + env_len);
    memcpy(out->base_sha256, head + env_len + 4u, 32u);
    return 1u;
}

u32 mc_fwshare_envelope_has_owner8(const u8 *env, u32 env_len, const u8 owner8[8]) {
    u8 nz = 0u;
    for (u32 i = 0u; i < 8u; i++) nz |= owner8[i];
    if (nz == 0u) return 1u;

    ReleaseManifest m;
    if (!mc_release_parse_manifest(env, env_len, &m)) return 0u;
    u32 mlen = m.manifest_wire_len;
    if (mlen >= env_len) return 0u;
    u32 nsig = env[mlen];
    if (nsig > (u32)MCFW_MAX_SIGNATURES || mlen + 1u + nsig * 96u != env_len) return 0u;

    u8 signed_msg[8u + MCFW_FIXED_LEN + MCFW_VERSION_MAX];
    memcpy(signed_msg, "MCFW-SIG", 8u);
    memcpy(signed_msg + 8u, env, mlen);
    u8 fp[32];
    for (u32 i = 0u; i < nsig; i++) {
        const u8 *pub = env + mlen + 1u + i * 96u;
        mc_sha256(pub, 32u, fp);
        if (memcmp(fp, owner8, 8u) == 0 &&
            mc_ed25519_verify(pub, signed_msg, 8u + mlen, pub + 32u)) return 1u;
    }
    return 0u;
}

/* ============================================================================
 * 2-Slot Delta Cache (`FlashFwStore`)
 * ============================================================================ */
static void key_from_query(const FwQuery *q, FwKey *k) {
    k->board    = q->board;
    k->role     = q->role;
    k->channel  = q->channel;
    k->_pad     = 0u;
    k->base_len = q->base_len;
    memcpy(k->base_sha8, q->base_sha8, 8u);
    memcpy(k->owner8, q->owner8, 8u);
}

static u32 key_eq(const FwKey *a, const FwKey *b) {
    return (a->board == b->board && a->role == b->role &&
            a->channel == b->channel && a->base_len == b->base_len &&
            memcmp(a->base_sha8, b->base_sha8, 8u) == 0 &&
            memcmp(a->owner8, b->owner8, 8u) == 0) ? 1u : 0u;
}

static void fws_set_status_fmt(const char *pfx, u8 board, u8 role,
                               const char *ver, u32 ctr, u32 len_bytes,
                               const char *tail) {
    u32 pos = 0u;
    const u32 cap = sizeof(g_fwstore.status) - 1u;
    if (pfx) mc_buf_puts((u8 *)g_fwstore.status, cap, &pos, pfx);
    if (board != 0u) {
        mc_buf_puts((u8 *)g_fwstore.status, cap, &pos, mc_fwshare_board_name(board));
        mc_buf_putc((u8 *)g_fwstore.status, cap, &pos, '/');
        mc_buf_puts((u8 *)g_fwstore.status, cap, &pos, mc_fwshare_role_name(role));
    }
    if (ver && ver[0]) {
        mc_buf_putc((u8 *)g_fwstore.status, cap, &pos, ' ');
        mc_buf_puts((u8 *)g_fwstore.status, cap, &pos, ver);
        mc_buf_puts((u8 *)g_fwstore.status, cap, &pos, " #");
        mc_buf_put_u32((u8 *)g_fwstore.status, cap, &pos, ctr);
        mc_buf_puts((u8 *)g_fwstore.status, cap, &pos, " (");
        mc_buf_put_u32((u8 *)g_fwstore.status, cap, &pos, (len_bytes + 1023u) >> 10);
        mc_buf_puts((u8 *)g_fwstore.status, cap, &pos, " KB)");
    }
    if (tail && tail[0]) {
        mc_buf_puts((u8 *)g_fwstore.status, cap, &pos, tail);
    }
    g_fwstore.status[pos] = '\0';
}

void mc_fwstore_init(const void *flash_ops, u32 region_base, u32 slot_size, u32 num_slots) {
    memset(&g_fwstore, 0, sizeof(g_fwstore));
    g_fwstore.fl          = (const FlashOps *)flash_ops;
    g_fwstore.region_base = region_base;
    g_fwstore.slot_size   = slot_size;
    if (num_slots > FWSHARE_STORE_SLOTS) num_slots = FWSHARE_STORE_SLOTS;
    g_fwstore.num_slots   = num_slots;
}

void mc_fwstore_sync(u32 online, const char *server, u32 now_sec) {
    (void)now_sec;
    u32 was_online = g_fwstore.online;
    g_fwstore.online = online ? 1u : 0u;
    if (!was_online && g_fwstore.online) {
        g_fwstore.failed_until_sec = 0u;
        g_fwstore.last_err[0]      = '\0';
    }
    if (server) {
        u32 i = 0u;
        while (i < sizeof(g_fwstore.server) - 1u && server[i] != '\0') {
            g_fwstore.server[i] = server[i];
            i++;
        }
        g_fwstore.server[i] = '\0';
    }
}

u32 mc_fwstore_is_ready(void) {
    return (g_fwstore.fl != NULL && g_fwstore.num_slots > 0u && g_fwstore.slot_size >= 4096u) ? 1u : 0u;
}

u32 mc_fwstore_is_online(void) {
    return (g_fwstore.online != 0u && g_fwstore.server[0] != '\0') ? 1u : 0u;
}

u32 mc_fwstore_in_fail_cooldown(u32 now_sec) {
    return (g_fwstore.failed_until_sec != 0u && now_sec < g_fwstore.failed_until_sec) ? 1u : 0u;
}

u32 mc_fwstore_cached_count(void) {
    u32 c = 0u;
    for (u32 i = 0u; i < g_fwstore.num_slots; i++) {
        if (g_fwstore.slots[i].used_flag) c++;
    }
    return c;
}

const char *mc_fwstore_status_str(void) {
    return g_fwstore.status;
}

const char *mc_fwstore_last_error(void) {
    return g_fwstore.last_err;
}

u32 mc_fwstore_any_active_transfer(u32 now_sec) {
    for (u32 i = 0u; i < g_fwstore.num_slots; i++) {
        if (g_fwstore.slots[i].used_flag &&
            g_fwstore.slots[i].serve_sec != 0u &&
            now_sec < g_fwstore.slots[i].serve_sec + FWSHARE_STORE_IDLE_SECS) {
            return 1u;
        }
    }
    return 0u;
}

void mc_fwstore_clear_cache(void) {
    g_fwstore.status[0] = '\0';
    memset(g_fwstore.slots, 0, sizeof(g_fwstore.slots));
    memset(g_fwstore.misses, 0, sizeof(g_fwstore.misses));
    memset(g_fwstore.refreshed, 0, sizeof(g_fwstore.refreshed));
    g_fwstore.failed_until_sec = 0u;
    g_fwstore.last_err[0]      = '\0';
    if (g_fwstore.pending_ready) {
        g_fwstore.pending_ready = 0u;
        g_fwstore.fetching      = 0u;
        g_fwstore.discard_fetch = 0u;
    } else if (g_fwstore.fetching) {
        /* Keep the active writer reserved until its terminal callback. */
        g_fwstore.discard_fetch = 1u;
    }
}

void mc_fwstore_refresh(const FwQuery *q, u32 now_sec) {
    if (!q || !mc_fwstore_is_online()) return;
    FwKey k;
    key_from_query(q, &k);

    for (u32 i = 0u; i < FWS_MAX_REFRESH; i++) {
        if (g_fwstore.refreshed[i].active) {
            if (now_sec >= g_fwstore.refreshed[i].at_sec + FWS_REFRESH_SECS) {
                g_fwstore.refreshed[i].active = 0u;
            } else if (key_eq(&g_fwstore.refreshed[i].key, &k)) {
                return;
            }
        }
    }
    for (u32 i = 0u; i < FWS_MAX_REFRESH; i++) {
        if (!g_fwstore.refreshed[i].active) {
            g_fwstore.refreshed[i].active = 1u;
            g_fwstore.refreshed[i].key    = k;
            g_fwstore.refreshed[i].at_sec = now_sec;
            break;
        }
    }
    for (u32 i = 0u; i < FWS_MAX_MISSES; i++) {
        if (g_fwstore.misses[i].active && key_eq(&g_fwstore.misses[i].key, &k)) {
            g_fwstore.misses[i].active = 0u;
        }
    }
    for (u32 i = 0u; i < g_fwstore.num_slots; i++) {
        if (g_fwstore.slots[i].used_flag && key_eq(&g_fwstore.slots[i].key, &k)) {
            g_fwstore.slots[i].fresh_until_sec = 0u;
        }
    }
    g_fwstore.failed_until_sec = 0u;
    g_fwstore.last_err[0]      = '\0';
}

static i32 pick_cache_slot(u32 now_sec) {
    for (u32 i = 0u; i < g_fwstore.num_slots; i++) {
        if (!g_fwstore.slots[i].used_flag) return (i32)i;
    }
    i32 best = -1;
    u32 best_used = 0xFFFFFFFFu;
    for (u32 i = 0u; i < g_fwstore.num_slots; i++) {
        u32 u = g_fwstore.slots[i].used_sec;
        if (now_sec >= u + FWSHARE_STORE_IDLE_SECS && u < best_used) {
            best_used = u;
            best = (i32)i;
        }
    }
    return best;
}

/* Cache entries have already passed root/owner verification at admission.
 * Check the requested owner again before offering a cached file; a trust
 * change invalidates the slot, including any in-flight fetch. */
static u32 fws_cached_owner_ok(u32 slot, const FwSlot *sl, const FwQuery *q) {
    u8 nz = 0u;
    for (u32 i = 0u; i < 8u; i++) nz |= q->owner8[i];
    if (!nz) return 1u;
    u8 head[OTA_MAX_ENVELOPE];
    u32 len = sl->len < sizeof(head) ? sl->len : (u32)sizeof(head);
    u32 addr = g_fwstore.region_base + slot * g_fwstore.slot_size;
    if (g_fwstore.fl->read(g_fwstore.fl->ctx, addr, head, len) != MC_FL_OK) return 0u;
    ReleaseManifest m;
    if (!mc_release_parse_manifest(head, len, &m) || m.manifest_wire_len >= len) return 0u;
    u32 n = head[m.manifest_wire_len];
    if (n > (u32)MCFW_MAX_SIGNATURES) return 0u;
    u32 env_len = m.manifest_wire_len + 1u + n * 96u;
    return env_len <= len && mc_fwshare_envelope_has_owner8(head, env_len, q->owner8);
}

void mc_fwstore_offer_ex(const FwQuery *q, u32 now_sec, u32 is_self, FwOffer *out) {
    memset(out, 0, sizeof(*out));
    if (!q || !mc_fwstore_is_ready()) {
        out->status = FWSHARE_ST_UNAVAILABLE;
        return;
    }

    FwKey k;
    key_from_query(q, &k);
    u32 online = (g_fwstore.online != 0u && g_fwstore.server[0] != '\0' &&
                  now_sec >= g_fwstore.failed_until_sec) ? 1u : 0u;

    /* 1. Check cached slots */
    for (u32 i = 0u; i < g_fwstore.num_slots; i++) {
        FwSlot *sl = &g_fwstore.slots[i];
        if (!sl->used_flag || !key_eq(&sl->key, &k)) continue;
        u32 stale = (now_sec >= sl->fresh_until_sec &&
                     now_sec >= sl->used_sec + FWSHARE_STORE_IDLE_SECS) ? 1u : 0u;
        if (!(stale && online && !g_fwstore.fetching)) {
            if (!fws_cached_owner_ok(i, sl, q)) { sl->used_flag = 0u; continue; }
            sl->used_sec = now_sec;
            out->status  = FWSHARE_ST_READY;
            out->len     = sl->len;
            out->id      = sl->id;
            out->counter = sl->counter;
            out->ver_len = sl->ver_len;
            memcpy(out->version, sl->version, sizeof(out->version));
            return;
        }
        sl->used_flag = 0u;
    }

    /* 2. Already fetching this key? */
    if (g_fwstore.fetching && g_fwstore.online != 0u) {
        FwKey fk;
        key_from_query(&g_fwstore.pending_job.query, &fk);
        if (key_eq(&fk, &k)) {
            out->status     = FWSHARE_ST_FETCHING;
            out->retry_secs = FWS_FETCH_RETRY_S;
            return;
        }
    }

    /* 3. Negative cache (404 miss) */
    for (u32 i = 0u; i < FWS_MAX_MISSES; i++) {
        if (!g_fwstore.misses[i].active) continue;
        if (now_sec >= g_fwstore.misses[i].until_sec) {
            g_fwstore.misses[i].active = 0u;
            continue;
        }
        if (key_eq(&g_fwstore.misses[i].key, &k) && g_fwstore.misses[i].counter <= q->counter) {
            out->status = FWSHARE_ST_NONE;
            return;
        }
    }

    if (!online) {
        out->status = FWSHARE_ST_UNAVAILABLE;
        return;
    }

    /* 4. Schedule async Wi-Fi HTTP fetch into a free/idle cache slot */
    if (!g_fwstore.fetching) {
        i32 slot = pick_cache_slot(now_sec);
        if (slot >= 0) {
            g_fwstore.slots[slot].used_flag = 0u;
            g_fwstore.fetching              = 1u;
            g_fwstore.pending_ready         = 1u;
            g_fwstore.pending_self          = is_self ? 1u : 0u;
            g_fwstore.last_err[0]           = '\0';
            g_fwstore.pending_job.query     = *q;
            g_fwstore.pending_job.slot      = (u32)slot;
            g_fwstore.pending_job.flash_addr = g_fwstore.region_base + (u32)slot * g_fwstore.slot_size;
            g_fwstore.pending_job.slot_cap   = g_fwstore.slot_size;
            memcpy(g_fwstore.pending_job.server, g_fwstore.server, sizeof(g_fwstore.pending_job.server));
        }
    }
    out->status     = FWSHARE_ST_FETCHING;
    out->retry_secs = 60u;      /* Rust fwstore.rs: FETCH_RETRY_SECS * 2 */
}

void mc_fwstore_offer(const FwQuery *q, u32 now_sec, FwOffer *out) {
    mc_fwstore_offer_ex(q, now_sec, 0u, out);
}

u32 mc_fwstore_take_pending_fetch(FwFetchJob *out) {
    if (!out || !g_fwstore.pending_ready) return 0u;
    *out = g_fwstore.pending_job;
    g_fwstore.pending_ready = 0u;
    return 1u;
}

static u32 fws_image_matches(u32 addr, u32 len, const u8 *sha32) {
    void (*feed)(void) = (void (*)(void))mc_weak_ptr((void *)hal_wdt_feed);
    void (*bp)(u32)    = (void (*)(u32))mc_weak_ptr((void *)hal_ble_poll);
    u32  (*ms)(void)   = (u32 (*)(void))mc_weak_ptr((void *)hal_millis);
    u8 ctx[108] __attribute__((aligned(4)));
    u8 buf[256], sha[32];
    mc_sha256_init(ctx);
    while (len > 0u) {
        u32 n = (len < sizeof(buf)) ? len : (u32)sizeof(buf);
        if (g_fwstore.fl->read(g_fwstore.fl->ctx, addr, buf, n) != MC_FL_OK) return 0u;
        mc_sha256_update(ctx, buf, n);
        addr += n;
        len  -= n;
        if ((len & 0xFFFu) < 256u) {
            if (feed) feed();
            if (bp) bp(ms ? ms() : 0u);
        }
    }
    mc_sha256_final(ctx, sha);
    return (memcmp(sha, sha32, 32u) == 0) ? 1u : 0u;
}

static u32 fws_discard_invalidated_fetch(void) {
    if (!g_fwstore.discard_fetch) return 0u;
    g_fwstore.discard_fetch = 0u;
    g_fwstore.fetching = 0u;
    return 1u;
}

u32 mc_fwstore_complete_fetch(const FwFetchJob *job, u32 file_len, u32 now_sec) {
    if (fws_discard_invalidated_fetch()) return 0u;
    if (!job || !g_fwstore.fl || job->slot >= g_fwstore.num_slots ||
        file_len == 0u || file_len > job->slot_cap) {
        mc_fwstore_record_fail(job, now_sec, "bad size");
        return 0u;
    }

    u8 head[1120];
    u32 hlen = (file_len < sizeof(head)) ? file_len : (u32)sizeof(head);
    if (g_fwstore.fl->read(g_fwstore.fl->ctx, job->flash_addr, head, hlen) != MC_FL_OK) {
        mc_fwstore_record_fail(job, now_sec, "flash read");
        return 0u;
    }

    FwDeltaHeader dh;
    ReleaseManifest full_m;
    const ReleaseManifest *m = NULL;
    u32 env_len = 0u;
    u32 is_delta = 0u;

    if (mc_fwshare_parse_delta_header(head, hlen, &dh) &&
        dh.envelope_len <= file_len && file_len - dh.envelope_len > 36u &&
        dh.base_len == job->query.base_len &&
        memcmp(dh.base_sha256, job->query.base_sha8, 8u) == 0) {
        m       = &dh.manifest;
        env_len = dh.envelope_len;
        is_delta = 1u;
    } else if (mc_release_parse_manifest(head, hlen, &full_m)) {
        u32 mlen = full_m.manifest_wire_len;
        if (mlen < hlen) {
            u32 nsig = head[mlen];
            u32 el = mlen + 1u + nsig * 96u;
            if (nsig <= (u32)MCFW_MAX_SIGNATURES && el <= (u32)OTA_MAX_ENVELOPE &&
                el <= hlen && el <= file_len && full_m.image_len > 64u && full_m.image_len == file_len - el) {
                m       = &full_m;
                env_len = el;
            }
        }
    }

    if (!m) {
        mc_fwstore_record_fail(job, now_sec, "not a delta");
        return 0u;
    }
    if (m->board != job->query.board || m->role != job->query.role) {
        mc_fwstore_record_fail(job, now_sec, "wrong image");
        return 0u;
    }
    /* Dev release not allowed for stable node */
    u8 is_dev = (m->flags & 1u) ? 1u : 0u;
    if (is_dev && job->query.channel == 0u) {
        mc_fwstore_record_fail(job, now_sec, "wrong channel");
        return 0u;
    }
    if (!mc_fwshare_envelope_has_owner8(head, env_len, job->query.owner8)) {
        mc_fwstore_record_fail(job, now_sec, "wrong owner");
        return 0u;
    }

    /* Other nodes check what they install, but serving a bad file wastes hours of airtime */
    if (!mc_ota_release_trusted(head, env_len)) {
        mc_fwstore_record_fail(job, now_sec, "bad signature");
        return 0u;
    }
    if (!is_delta && !fws_image_matches(job->flash_addr + env_len, m->image_len, m->image_sha256)) {
        mc_fwstore_record_fail(job, now_sec, "bad hash");
        return 0u;
    }

    if (fws_discard_invalidated_fetch()) return 0u;
    g_fwstore.fetching = 0u;
    FwSlot *sl = &g_fwstore.slots[job->slot];
    memset(sl, 0, sizeof(*sl));
    sl->used_flag       = 1u;
    key_from_query(&job->query, &sl->key);
    sl->len             = file_len;
    sl->id              = mc_rd_le32(m->image_sha256) ^ file_len;
    if (sl->id == 0u) sl->id = 1u;
    sl->counter         = m->counter;
    sl->used_sec        = now_sec;
    sl->fresh_until_sec = now_sec + FWS_STALE_SECS;
    u8 vl = m->version_len;
    if (vl > 31u) vl = 31u;
    sl->ver_len = vl;
    memcpy(sl->version, m->version, vl);
    sl->version[vl] = '\0';

    g_fwstore.last_err[0] = '\0';
    if (!g_fwstore.pending_self) {
        fws_set_status_fmt("serves ", job->query.board, job->query.role,
                           sl->version, sl->counter, sl->len, NULL);
    }
    return 1u;
}

void mc_fwstore_record_miss(const FwFetchJob *job, u32 now_sec) {
    if (fws_discard_invalidated_fetch()) return;
    u8 was_self = g_fwstore.pending_self;
    g_fwstore.fetching = 0u;
    g_fwstore.last_err[0] = '\0';
    if (!job) return;
    FwKey k;
    key_from_query(&job->query, &k);
    u32 idx = 0u;
    for (u32 i = 0u; i < FWS_MAX_MISSES; i++) {
        if (!g_fwstore.misses[i].active || key_eq(&g_fwstore.misses[i].key, &k)) {
            idx = i;
            break;
        }
    }
    g_fwstore.misses[idx].active    = 1u;
    g_fwstore.misses[idx].key       = k;
    g_fwstore.misses[idx].counter   = job->query.counter;
    g_fwstore.misses[idx].until_sec = now_sec + FWS_MISS_SECS;
    if (!was_self) {
        fws_set_status_fmt("serve: none for ", job->query.board, job->query.role,
                           NULL, 0u, 0u, NULL);
    }
}

static u32 fws_err_eq(const char *a, const char *b) {
    while (*a != '\0' && *b != '\0') {
        if (*a++ != *b++) return 0u;
    }
    return (*a == '\0' && *b == '\0') ? 1u : 0u;
}

static u32 fws_is_transient_err(const char *e) {
    if (e[0] == 'h' && e[1] == 't' && e[2] == 't' &&
        e[3] == 'p' && e[4] == ' ' && e[5] == '5') {
        return 1u;
    }
    return (fws_err_eq(e, "conn") || fws_err_eq(e, "timeout") || fws_err_eq(e, "sock") ||
            fws_err_eq(e, "dns")  || fws_err_eq(e, "arp")     || fws_err_eq(e, "rst")  ||
            fws_err_eq(e, "eof")  || fws_err_eq(e, "wifi")    || fws_err_eq(e, "stop") ||
            fws_err_eq(e, "slow") || fws_err_eq(e, "ovf")) ? 1u : 0u;
}

void mc_fwstore_record_fail(const FwFetchJob *job, u32 now_sec, const char *err) {
    if (fws_discard_invalidated_fetch()) return;
    u8 was_self = g_fwstore.pending_self;
    const char *e = err ? err : "error";
    g_fwstore.fetching = 0u;
    g_fwstore.failed_until_sec = now_sec + (fws_is_transient_err(e) ? FWS_TRANSIENT_FAIL_SECS : FWS_FAIL_SECS);
    u32 i = 0u;
    while (e[i] != '\0' && i < sizeof(g_fwstore.last_err) - 1u) {
        g_fwstore.last_err[i] = e[i];
        i++;
    }
    g_fwstore.last_err[i] = '\0';
    if (!was_self) {
        fws_set_status_fmt("serve: ", 0u, 0u, NULL, 0u, 0u, e);
    }
    (void)job;
}

i32 mc_fwstore_read(u32 id, u32 offset, u8 *buf, u32 want, u32 now_sec) {
    if (!buf || !g_fwstore.fl || id == 0u) return -1;
    for (u32 i = 0u; i < g_fwstore.num_slots; i++) {
        FwSlot *sl = &g_fwstore.slots[i];
        if (!sl->used_flag || sl->id != id) continue;
        sl->used_sec = now_sec;
        if (offset >= sl->len) return 0;
        u32 rem = sl->len - offset;
        if (want > rem) want = rem;
        if (want > FWSHARE_PIECE_LEN) want = FWSHARE_PIECE_LEN;
        u32 phys = g_fwstore.region_base + i * g_fwstore.slot_size + offset;
        if (g_fwstore.fl->read(g_fwstore.fl->ctx, phys, buf, want) != MC_FL_OK) return -1;
        return (i32)want;
    }
    return -1;
}

/* ============================================================================
 * ANON_REQ Server: 0x1C (FW_QUERY) & 0x1D (FW_GET)
 * Exact wire parity with crates/meshcore/src/fwshare.rs::answer()
 * ============================================================================ */
u32 mc_fwshare_answer(u8 kind, const u8 *data, u32 data_len, u32 now_sec,
                      u8 *reply_out, u32 reply_cap) {
    if (!reply_out || reply_cap < 1u) return 0u;

    if (kind == (u8)ANON_REQ_TYPE_FW_QUERY) {
        FwQuery q;
        if (!mc_fwshare_parse_query(data, data_len, &q)) {
            reply_out[0] = FWSHARE_ST_BAD_REQUEST;
            return 1u;
        }
        if (q.fresh) {
            mc_fwstore_refresh(&q, now_sec);
        }
        FwOffer off;
        mc_fwstore_offer(&q, now_sec, &off);
        if (off.status == FWSHARE_ST_READY) {
            if (off.counter <= q.counter) {
                reply_out[0] = FWSHARE_ST_NONE;
                return 1u;
            }
            if (off.len > q.max_file) {
                if (reply_cap < 5u) return 0u;
                reply_out[0] = FWSHARE_ST_TOO_LARGE;
                mc_wr_le32(reply_out + 1u, off.len);
                return 5u;
            }
            u32 vl = off.ver_len;
            if (vl > 32u) vl = 32u;
            if (reply_cap < 14u + vl) return 0u;
            reply_out[0] = FWSHARE_ST_READY;
            mc_wr_le32(reply_out + 1u, off.len);
            mc_wr_le32(reply_out + 5u, off.id);
            mc_wr_le32(reply_out + 9u, off.counter);
            reply_out[13] = (u8)vl;
            memcpy(reply_out + 14u, off.version, vl);
            return 14u + vl;
        }
        if (off.status == FWSHARE_ST_FETCHING) {
            if (reply_cap < 3u) return 0u;
            reply_out[0] = FWSHARE_ST_FETCHING;
            mc_wr_le16(reply_out + 1u, off.retry_secs);
            return 3u;
        }
        reply_out[0] = off.status;
        return 1u;
    }

    if (kind == (u8)ANON_REQ_TYPE_FW_GET) {
        if (data_len < 9u) {
            reply_out[0] = FWSHARE_ST_BAD_REQUEST;
            return 1u;
        }
        u32 id     = mc_rd_le32(data + 0u);
        u32 offset = mc_rd_le32(data + 4u);
        u32 want   = data[8];
        if (want > FWSHARE_PIECE_LEN) want = FWSHARE_PIECE_LEN;
        if (reply_cap < 5u + want) return 0u;
        i32 got = mc_fwstore_read(id, offset, reply_out + 5u, want, now_sec);
        if (got < 0) {
            reply_out[0] = FWSHARE_ST_CHANGED;
            return 1u;
        }
        for (u32 i = 0u; i < g_fwstore.num_slots; i++) {
            if (g_fwstore.slots[i].used_flag && g_fwstore.slots[i].id == id) {
                g_fwstore.slots[i].serve_sec = now_sec ? now_sec : 1u;
                break;
            }
        }
        reply_out[0] = FWSHARE_ST_READY;
        mc_wr_le32(reply_out + 1u, offset);
        return 5u + (u32)got;
    }

    return 0u;
}
