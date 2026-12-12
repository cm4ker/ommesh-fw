/* ============================================================================
 * MeshCore Shared Freestanding C — OTA Session Engine (0xF0..0xF6),
 * Streaming Flash-to-Flash Zlib + bsdiff Delta, MCRS-NRF/ESP32 Verification,
 * 3-Boot Trial Rollback FSM (#29), Adaptive Pull Backoff (#40), and .mcrs ELF.
 * ============================================================================ */
#include "mc_ota.h"

/* ============================================================================
 * Board / Role .mcrs Metadata Section (keeps binary "MCRS" magic for OTA compat)
 * ============================================================================ */
#define OTA_META_CAP_SCREEN      (1u << 0)
#define OTA_META_CAP_LED         (1u << 1)
#define OTA_META_CAP_GPS         (1u << 3)
#define OTA_META_CAP_WIFI        (1u << 4)
#define OTA_META_CAP_FEM_LNA     (1u << 5)
#define OTA_META_CAP_ADC_MULT    (1u << 6)
#define OTA_META_CAP_OTA         (1u << 7)
#define OTA_META_CAP_ROLLBACK    (1u << 8)
#define OTA_META_CAP_TIMESYNC    (1u << 9)
#define OTA_META_CAP_SENSORS     (1u << 10)
#define OTA_META_CAP_BLE_OTA     (1u << 12)
#define OTA_META_CAP_WIFI_OTA    (1u << 13)
#define OTA_META_CAP_POWERSAVING (1u << 14)
#define OTA_META_CAP_MQTT        (1u << 15)
#define OTA_META_CAP_PEER_DATA   (1u << 16)
#define OTA_META_CAP_ACL_PAGES   (1u << 17)

#if defined(ARCH_ARM)
  #if defined(TARGET_BOARD_PROMICRO)
    #define MCRS_META_BOARD   MCEP_BOARD_PROMICRO
    #define MCRS_META_HW_CAPS (OTA_META_CAP_SCREEN | OTA_META_CAP_LED | OTA_META_CAP_ADC_MULT | OTA_META_CAP_SENSORS)
  #elif defined(TARGET_BOARD_T_ECHO)
    #define MCRS_META_BOARD   MCEP_BOARD_T_ECHO
    #define MCRS_META_HW_CAPS (OTA_META_CAP_SCREEN | OTA_META_CAP_LED | OTA_META_CAP_GPS | OTA_META_CAP_ADC_MULT | OTA_META_CAP_SENSORS)
  #elif defined(TARGET_BOARD_T114)
    #define MCRS_META_BOARD   MCEP_BOARD_HELTEC_T114
    #define MCRS_META_HW_CAPS (OTA_META_CAP_SCREEN | OTA_META_CAP_LED | OTA_META_CAP_GPS | OTA_META_CAP_ADC_MULT | OTA_META_CAP_SENSORS)
  #elif defined(TARGET_BOARD_T096)
    #define MCRS_META_BOARD   MCEP_BOARD_HELTEC_T096
    #define MCRS_META_HW_CAPS (OTA_META_CAP_SCREEN | OTA_META_CAP_LED | OTA_META_CAP_FEM_LNA | OTA_META_CAP_ADC_MULT | OTA_META_CAP_SENSORS)
  #elif defined(TARGET_BOARD_MESH_POCKET)
    #define MCRS_META_BOARD   MCEP_BOARD_HELTEC_MESH_POCKET
    #define MCRS_META_HW_CAPS (OTA_META_CAP_SCREEN | OTA_META_CAP_LED | OTA_META_CAP_ADC_MULT | OTA_META_CAP_SENSORS)
  #else
    #define MCRS_META_BOARD   MCEP_BOARD_PROMICRO
    #define MCRS_META_HW_CAPS (OTA_META_CAP_SCREEN | OTA_META_CAP_LED | OTA_META_CAP_ADC_MULT | OTA_META_CAP_SENSORS)
  #endif
  #if defined(ROLE_COMPANION)
    #define MCRS_META_ROLE      MCEP_ROLE_COMPANION
    #define MCRS_META_CAPS      (MCRS_META_HW_CAPS | OTA_META_CAP_TIMESYNC | OTA_META_CAP_PEER_DATA | OTA_META_CAP_OTA | OTA_META_CAP_ROLLBACK | OTA_META_CAP_POWERSAVING)
  #else
    #define MCRS_META_ROLE      MCEP_ROLE_REPEATER
    #define MCRS_META_CAPS      (MCRS_META_HW_CAPS | OTA_META_CAP_TIMESYNC | OTA_META_CAP_ACL_PAGES | OTA_META_CAP_OTA | OTA_META_CAP_ROLLBACK | OTA_META_CAP_POWERSAVING | OTA_META_CAP_BLE_OTA)
  #endif
#elif defined(ARCH_RV32)
  #define MCRS_META_BOARD MCEP_BOARD_XIAO_C6
  #if defined(ROLE_COMPANION)
    #define MCRS_META_ROLE MCEP_ROLE_COMPANION
    #define MCRS_META_CAPS (OTA_META_CAP_LED | OTA_META_CAP_WIFI | OTA_META_CAP_OTA | OTA_META_CAP_ROLLBACK | OTA_META_CAP_TIMESYNC | OTA_META_CAP_SENSORS | OTA_META_CAP_POWERSAVING | OTA_META_CAP_PEER_DATA)
  #else
    #define MCRS_META_ROLE MCEP_ROLE_REPEATER
    #define MCRS_META_CAPS (OTA_META_CAP_LED | OTA_META_CAP_WIFI | OTA_META_CAP_OTA | OTA_META_CAP_ROLLBACK | OTA_META_CAP_TIMESYNC | OTA_META_CAP_SENSORS | OTA_META_CAP_BLE_OTA | OTA_META_CAP_WIFI_OTA | OTA_META_CAP_POWERSAVING | OTA_META_CAP_MQTT | OTA_META_CAP_ACL_PAGES)
  #endif
#else /* ARCH_XTENSA */
  #if defined(TARGET_BOARD_HELTEC_V4)
    #define MCRS_META_BOARD   MCEP_BOARD_HELTEC_V4
    #define MCRS_META_HW_CAPS (OTA_META_CAP_SCREEN | OTA_META_CAP_LED | OTA_META_CAP_WIFI | OTA_META_CAP_SENSORS | OTA_META_CAP_GPS | OTA_META_CAP_FEM_LNA)
  #elif defined(TARGET_BOARD_HELTEC_V3)
    #define MCRS_META_BOARD   MCEP_BOARD_HELTEC_V3
    #define MCRS_META_HW_CAPS (OTA_META_CAP_SCREEN | OTA_META_CAP_LED | OTA_META_CAP_WIFI | OTA_META_CAP_SENSORS)
  #elif defined(TARGET_BOARD_HELTEC_PAPER)
    #define MCRS_META_BOARD   MCEP_BOARD_HELTEC_PAPER
    #define MCRS_META_HW_CAPS (OTA_META_CAP_SCREEN | OTA_META_CAP_LED | OTA_META_CAP_WIFI | OTA_META_CAP_SENSORS)
  #elif defined(TARGET_BOARD_T3S3)
    #define MCRS_META_BOARD   MCEP_BOARD_T3S3
    #define MCRS_META_HW_CAPS (OTA_META_CAP_SCREEN | OTA_META_CAP_LED | OTA_META_CAP_WIFI | OTA_META_CAP_SENSORS)
  #else
    #define MCRS_META_BOARD   MCEP_BOARD_HELTEC_V4
    #define MCRS_META_HW_CAPS (OTA_META_CAP_SCREEN | OTA_META_CAP_LED | OTA_META_CAP_WIFI | OTA_META_CAP_SENSORS)
  #endif
  #if defined(ROLE_COMPANION)
    #define MCRS_META_ROLE MCEP_ROLE_COMPANION
    #define MCRS_META_CAPS (MCRS_META_HW_CAPS | OTA_META_CAP_OTA | OTA_META_CAP_ROLLBACK | OTA_META_CAP_TIMESYNC | OTA_META_CAP_POWERSAVING | OTA_META_CAP_PEER_DATA)
  #else
    #define MCRS_META_ROLE MCEP_ROLE_REPEATER
    #define MCRS_META_CAPS (MCRS_META_HW_CAPS | OTA_META_CAP_OTA | OTA_META_CAP_ROLLBACK | OTA_META_CAP_TIMESYNC | OTA_META_CAP_BLE_OTA | OTA_META_CAP_WIFI_OTA | OTA_META_CAP_POWERSAVING | OTA_META_CAP_MQTT | OTA_META_CAP_ACL_PAGES)
  #endif
#endif

typedef struct __attribute__((packed)) {
    u8  magic[4];
    u8  version;
    u8  board;
    u8  role;
    u8  reserved;
    u32 counter;
    u32 caps;
    u8  ver_len;
    u8  ver[32];
} McrsMetaRecord;

#ifndef MCFW_COUNTER
#define MCFW_COUNTER 0u
#endif

#define MCRS_META_INIT { \
    {'M','C','R','S'}, (u8)MCEP_VERSION, (u8)MCRS_META_BOARD, (u8)MCRS_META_ROLE, 0u, \
    (u32)(MCFW_COUNTER), (u32)(MCRS_META_CAPS), (u8)(sizeof(OMMESH_FW_VER) - 1u), OMMESH_FW_VER \
}

__attribute__((section(".mcrs"), used, aligned(4)))
const McrsMetaRecord mc_mcrs_elf_meta = MCRS_META_INIT;

__attribute__((used, aligned(4)))
const McrsMetaRecord mc_mcrs_meta = MCRS_META_INIT;

static const char k_ota_default_ver[] = OMMESH_FW_VER;

/* Shared 32 KiB sliding ring buffer for streaming zlib / zlib+bsdiff OTA */
static u8 g_ota_work_buf[32768] __attribute__((aligned(4)));

/* Shared UI OTA prompt & live progress contract */
u32   g_ui_ota_state;
u32   g_ui_ota_decision;
u32   g_ui_ota_done;
u32   g_ui_ota_total;
u32   g_ui_ota_err;
u32   g_ui_ota_prompt_en;
u8    g_ui_ota_ver[32];
u8    g_ui_ota_src[24];
void *g_ota_active_sess;

/* ============================================================================
 * Per-ISA OtaSession Layouts (exact ABI parity with existing app_*.S)
 * ============================================================================ */
#if defined(ARCH_ARM)
#define OTA_MAX_CHUNKS_BMP 16384u
typedef struct {
    const OtaTargetVtable *vt;            /* +0 */
    void                  *ctx;           /* +4 */
    const ReleasePolicy   *policy;        /* +8 */
    u32                    state;         /* +12: 0=idle, 1=active, 2=committed */
    u32                    session_gen;   /* +16 */
    u32                    owner_id;      /* +20 */
    u32                    requests;      /* +24 */
    u32                    size;          /* +28 */
    u32                    raw_size;      /* +32 */
    u32                    chunk_size;    /* +36 */
    u32                    total_chunks;  /* +40 */
    u32                    received_cnt;  /* +44 */
    u32                    base_offset;   /* +48 */
    u32                    base_len;      /* +52 */
    u8                     flags;         /* +56 */
    u8                     has_release;   /* +57 */
    u8                     board;         /* +58 */
    u8                     role;          /* +59 */
    u32                    counter;       /* +60 */
    u8                     exp_sha256[32];/* +64 */
    u8                     base_sha256[32];/* +96 */
    ReleaseManifest        manifest;      /* +128 (96B) */
    u16                    env_len;       /* +224 */
    u16                    env_total;     /* +226 */
    u32                    scratch_cap;   /* +228 */
    u8                    *scratch_buf;   /* +232 */
    u32                    _pad236;       /* +236 */
    u8                     env_buf[1024]; /* +240 */
    u8                     rx_bitmap[2048];/* +1264 */
    u8                     erased_bitmap[128];/* +3312 */
    u8                     _tail[656];    /* -> 4096 */
} OtaSession;
_Static_assert(sizeof(OtaSession) == 4096u, "ARM OtaSession size");
_Static_assert(offsetof(OtaSession, state)        == 12u,   "ARM OS_STATE");
_Static_assert(offsetof(OtaSession, received_cnt) == 44u,   "ARM OS_RECEIVED_CNT");
_Static_assert(offsetof(OtaSession, board)        == 58u,   "ARM OS_BOARD");
_Static_assert(offsetof(OtaSession, rx_bitmap)    == 1264u, "ARM OS_RX_BITMAP");
_Static_assert(offsetof(OtaSession, erased_bitmap)== 3312u, "ARM OS_ERASED_BITMAP");

static inline u32 os_get_state(const OtaSession *s) { return s->state; }
static inline void os_set_state(OtaSession *s, u32 st) { s->state = st; }
static inline const ReleasePolicy *os_get_policy(const OtaSession *s) { return s->policy; }
static inline u8 os_get_board(const OtaSession *s) { return s->board; }
static inline u8 os_get_role(const OtaSession *s) { return s->role; }
static inline u32 os_get_counter(const OtaSession *s) { return s->counter; }
static inline u32 os_get_owner(const OtaSession *s) { return s->owner_id; }
static inline void os_set_owner(OtaSession *s, u32 o) { s->owner_id = o; }

#elif defined(ARCH_RV32)
#define OTA_MAX_CHUNKS_BMP 4096u
typedef struct {
    const OtaTargetVtable *vt;            /* +0 */
    void                  *ctx;           /* +4 */
    u32                    active;        /* +8 */
    u32                    committed;     /* +12 */
    u32                    session_gen;   /* +16 */
    u32                    owner_gen;     /* +20 */
    u32                    requests;      /* +24 */
    u32                    size;          /* +28 */
    u32                    raw_size;      /* +32 */
    u32                    chunk_size;    /* +36 */
    u32                    total_chunks;  /* +40 */
    u32                    received_cnt;  /* +44 */
    u32                    base_offset;   /* +48 */
    u32                    base_len;      /* +52 */
    u32                    flags;         /* +56 */
    u32                    has_sha256;    /* +60 */
    u8                     exp_sha256[32];/* +64 */
    u8                     base_sha256[32];/* +96 */
    ReleasePolicy          policy;        /* +128 (24B) */
    u32                    has_release;   /* +152 */
    u8                     manifest_raw[84];/* +156 (84B wire-aligned ReleaseManifest prefix) */
    u32                    env_len;       /* +240 */
    u32                    env_total;     /* +244 */
    u8                     env_buf[1024]; /* +248 */
    u8                     rx_bitmap[512];/* +1272 */
    u8                     erased_bitmap[64];/* +1784 */
    u8                    *scratch_buf;   /* +1848 */
    u32                    scratch_cap;   /* +1852 */
    const char            *fw_version;    /* +1856 */
    u8                     _tail[12];     /* -> 1872 */
} OtaSession;
_Static_assert(sizeof(OtaSession) == 1872u, "RV32 OtaSession size");
_Static_assert(offsetof(OtaSession, policy)       == 128u,  "RV32 OTA_POLICY");
_Static_assert(offsetof(OtaSession, rx_bitmap)    == 1272u, "RV32 OTA_RECV_BMP");
_Static_assert(offsetof(OtaSession, erased_bitmap)== 1784u, "RV32 OTA_ERASED_BMP");

static inline u32 os_get_state(const OtaSession *s) {
    if (s->committed) return 2u;
    return s->active ? 1u : 0u;
}
static inline void os_set_state(OtaSession *s, u32 st) {
    s->active    = (st == 1u) ? 1u : 0u;
    s->committed = (st == 2u) ? 1u : 0u;
}
static inline const ReleasePolicy *os_get_policy(const OtaSession *s) { return &s->policy; }
static inline u8 os_get_board(const OtaSession *s) { return s->policy.board; }
static inline u8 os_get_role(const OtaSession *s) { return s->policy.role; }
static inline u32 os_get_counter(const OtaSession *s) { return s->policy.min_counter; }
static inline u32 os_get_owner(const OtaSession *s) { return s->owner_gen; }
static inline void os_set_owner(OtaSession *s, u32 o) { s->owner_gen = o; }

#else /* ARCH_XTENSA */
#define OTA_MAX_CHUNKS_BMP 4096u
typedef struct {
    const OtaTargetVtable *vt;            /* +0 */
    void                  *ctx;           /* +4 */
    ReleasePolicy          policy;        /* +8 (24B) */
    u8                     active;        /* +32 */
    u8                     committed;     /* +33 */
    u8                     flags;         /* +34 */
    u8                     has_release;   /* +35 */
    u8                     has_sha;       /* +36 */
    u8                     _pad37[3];     /* +37 */
    u32                    session_gen;   /* +40 */
    u32                    requests;      /* +44 */
    u32                    size;          /* +48 */
    u32                    raw_size;      /* +52 */
    u32                    chunk_size;    /* +56 */
    u32                    total_chunks;  /* +60 */
    u32                    received_cnt;  /* +64 */
    u32                    base_offset;   /* +68 */
    u32                    base_len;      /* +72 */
    u8                     exp_sha256[32];/* +76 */
    u32                    env_len;       /* +108 */
    u8                    *scratch_buf;   /* +112 */
    u32                    scratch_cap;   /* +116 */
    ReleaseManifest        manifest;      /* +120 (96B) */
    u8                     erased_bitmap[64];/* +216 */
    u8                     rx_bitmap[512];/* +280 */
    u8                     env_buf[1024]; /* +792 */
    u8                     _tail[8];      /* -> 1824 */
} OtaSession;
_Static_assert(sizeof(OtaSession) == 1824u, "Xtensa OtaSession size");
_Static_assert(offsetof(OtaSession, policy)       == 8u,   "Xtensa OS_OFF_POLICY");
_Static_assert(offsetof(OtaSession, received_cnt) == 64u,  "Xtensa OS_OFF_RECV_COUNT");
_Static_assert(offsetof(OtaSession, erased_bitmap)== 216u, "Xtensa OS_OFF_ERASED_BMP");
_Static_assert(offsetof(OtaSession, rx_bitmap)    == 280u, "Xtensa OS_OFF_RECV_BMP");
_Static_assert(offsetof(OtaSession, env_buf)      == 792u, "Xtensa OS_OFF_ENVELOPE");

static inline u32 os_get_state(const OtaSession *s) {
    if (s->committed) return 2u;
    return s->active ? 1u : 0u;
}
static inline void os_set_state(OtaSession *s, u32 st) {
    s->active    = (st == 1u) ? 1u : 0u;
    s->committed = (st == 2u) ? 1u : 0u;
}
static inline const ReleasePolicy *os_get_policy(const OtaSession *s) { return &s->policy; }
static inline u8 os_get_board(const OtaSession *s) { return s->policy.board; }
static inline u8 os_get_role(const OtaSession *s) { return s->policy.role; }
static inline u32 os_get_counter(const OtaSession *s) { return s->policy.min_counter; }
static inline u32 os_get_owner(const OtaSession *s) { return s->session_gen; }
static inline void os_set_owner(OtaSession *s, u32 o) { (void)s; (void)o; }
#endif

static inline ReleaseManifest *os_manifest_ptr(OtaSession *s) {
#if defined(ARCH_RV32)
    /* Note: manifest_raw is 84B; store full 84B prefix cleanly */
    return (ReleaseManifest *)s->manifest_raw;
#else
    return &s->manifest;
#endif
}

static inline u32 vt_is_nrf(const OtaTargetVtable *vt, void *ctx, u32 *out_chip, u32 *out_load) {
#if defined(ARCH_ARM)
    u32 fmt = vt->get_format ? vt->get_format(ctx) : 0u;
    if (fmt == 0u) {
        *out_chip = vt->nrf_chip_id;
        *out_load = vt->nrf_load_addr;
        return 1u;
    }
    *out_chip = fmt;
    *out_load = 0u;
    return 0u;
#else
    (void)ctx;
    *out_chip = vt->chip_id;
    *out_load = vt->load_addr;
    return (vt->format_type == 1u) ? 1u : 0u;
#endif
}

static u32 ota_memeq(const u8 *a, const u8 *b, u32 n) {
    u32 diff = 0;
    for (u32 i = 0; i < n; i++) diff |= (u32)(a[i] ^ b[i]);
    return (diff == 0u) ? 1u : 0u;
}

static u32 ota_bsdiff_offtin(const u8 *p, u32 *hi_out, u32 *neg_out) {
    u32 lo = mc_rd_le32(p);
    u32 hi = mc_rd_le32(p + 4u);
    *neg_out = (hi >> 31) & 1u;
    *hi_out  = hi & 0x7FFFFFFFu;
    return lo;
}

/* ============================================================================
 * Streaming Flash-to-Flash Zlib & Zlib+bsdiff Staging
 * ============================================================================ */
typedef struct {
    OtaSession            *s;
    const OtaTargetVtable *vt;
    void                  *vctx;
    u32                    src_off;
    u32                    src_rem;
    u32                    dst_off;
    u32                    raw_size;
    u32                    base_len;
    u32                    base_pos;
    u32                    pstate; /* 0=ctrl, 1=mix, 2=copy */
    u32                    ctrl_have;
    u32                    mix_rem;
    u32                    copy_rem;
    u32                    seek_lo;
    u32                    seek_neg;
    u32                    wbuf_fill;
    u32                    err;
    u8                     ctrl_buf[24];
    u8                     old_buf[64];
    u8                     wbuf[256] __attribute__((aligned(4)));
    u8                     in_buf[256] __attribute__((aligned(4)));
} OtaStreamCtx;

static i32 ota_st_read(void *ctx, u8 *buf, u32 max_len) {
    OtaStreamCtx *c = (OtaStreamCtx *)ctx;
    if (c->src_rem == 0u) return 0;
    u32 n = (max_len < c->src_rem) ? max_len : c->src_rem;
    if (!c->vt->read(c->vctx, c->src_off, buf, n)) {
        c->err = OTA_ERR_FLASH_ERROR;
        return -1;
    }
    c->src_off += n;
    c->src_rem -= n;
    return (i32)n;
}

static i32 ota_st_write_raw(void *ctx, const u8 *buf, u32 len) {
    OtaStreamCtx *c = (OtaStreamCtx *)ctx;
    if (len > c->raw_size - c->dst_off) {
        c->err = OTA_ERR_BAD_IMAGE;
        return -1;
    }
    if (!c->vt->erase(c->vctx, c->dst_off, 4096u)) {
        c->err = OTA_ERR_FLASH_ERROR;
        return -1;
    }
    u32 aligned = len & ~3u;
    if (aligned != 0u && !c->vt->write(c->vctx, c->dst_off, buf, aligned)) {
        c->err = OTA_ERR_FLASH_ERROR;
        return -1;
    }
    u32 rem = len - aligned;
    if (rem != 0u) {
        u8 tail[4] = {0xFFu, 0xFFu, 0xFFu, 0xFFu};
        memcpy(tail, buf + aligned, rem);
        if (!c->vt->write(c->vctx, c->dst_off + aligned, tail, 4u)) {
            c->err = OTA_ERR_FLASH_ERROR;
            return -1;
        }
    }
    c->dst_off += len;
    return 0;
}

static i32 ota_st_wbuf_append(OtaStreamCtx *c, const u8 *src, u32 len) {
    while (len != 0u) {
        u32 room = 256u - c->wbuf_fill;
        u32 n = (len < room) ? len : room;
        memcpy(c->wbuf + c->wbuf_fill, src, n);
        src += n;
        len -= n;
        c->wbuf_fill += n;
        if (c->wbuf_fill == 256u) {
            if ((c->dst_off & 4095u) == 0u) {
                if (!c->vt->erase(c->vctx, c->dst_off, 4096u)) {
                    c->err = OTA_ERR_FLASH_ERROR;
                    return -1;
                }
            }
            if (!c->vt->write(c->vctx, c->dst_off, c->wbuf, 256u)) {
                c->err = OTA_ERR_FLASH_ERROR;
                return -1;
            }
            c->dst_off += 256u;
            c->wbuf_fill = 0u;
        }
    }
    return 0;
}

static i32 ota_st_write_delta(void *ctx, const u8 *data, u32 len) {
    OtaStreamCtx *c = (OtaStreamCtx *)ctx;
    while (len != 0u) {
        if (c->pstate == 0u) {
            u32 need = 24u - c->ctrl_have;
            u32 n = (len < need) ? len : need;
            memcpy(c->ctrl_buf + c->ctrl_have, data, n);
            data += n; len -= n; c->ctrl_have += n;
            if (c->ctrl_have < 24u) continue;

            u32 hi, neg, sneg;
            u32 mix  = ota_bsdiff_offtin(c->ctrl_buf + 0u,  &hi, &neg);
            if (hi || neg) { c->err = OTA_ERR_BAD_IMAGE; return -1; }
            u32 copy = ota_bsdiff_offtin(c->ctrl_buf + 8u,  &hi, &neg);
            if (hi || neg) { c->err = OTA_ERR_BAD_IMAGE; return -1; }
            u32 seek = ota_bsdiff_offtin(c->ctrl_buf + 16u, &hi, &sneg);
            if (hi) { c->err = OTA_ERR_BAD_IMAGE; return -1; }

            u32 written = c->dst_off + c->wbuf_fill;
            u32 room = c->raw_size - written;
            if (mix > room || copy > room - mix || mix > c->base_len - c->base_pos) {
                c->err = OTA_ERR_BAD_IMAGE;
                return -1;
            }
            c->mix_rem  = mix;
            c->copy_rem = copy;
            c->seek_lo  = seek;
            c->seek_neg = sneg;
            c->pstate   = 1u;
        } else if (c->pstate == 1u) {
            if (c->mix_rem == 0u) { c->pstate = 2u; continue; }
            u32 n = c->mix_rem;
            if (n > 64u) n = 64u;
            if (n > len) n = len;
            if (!c->vt->read_running(c->vctx, c->base_pos, c->old_buf, n)) {
                c->err = OTA_ERR_FLASH_ERROR;
                return -1;
            }
            for (u32 i = 0; i < n; i++) c->old_buf[i] = (u8)(c->old_buf[i] + data[i]);
            if (ota_st_wbuf_append(c, c->old_buf, n) < 0) return -1;
            data += n; len -= n; c->base_pos += n; c->mix_rem -= n;
            if (c->mix_rem == 0u) c->pstate = 2u;
        } else {
            if (c->copy_rem == 0u) {
                if (c->seek_neg) {
                    if (c->seek_lo > c->base_pos) { c->err = OTA_ERR_BAD_IMAGE; return -1; }
                    c->base_pos -= c->seek_lo;
                } else {
                    if (c->seek_lo > c->base_len - c->base_pos) { c->err = OTA_ERR_BAD_IMAGE; return -1; }
                    c->base_pos += c->seek_lo;
                }
                c->pstate = 0u;
                c->ctrl_have = 0u;
                continue;
            }
            u32 n = (len < c->copy_rem) ? len : c->copy_rem;
            if (ota_st_wbuf_append(c, data, n) < 0) return -1;
            data += n; len -= n; c->copy_rem -= n;
        }
    }
    return 0;
}

static u32 ota_stage_zlib_stream(OtaSession *s, u8 *ring32k) {
    if (!s->vt) return OTA_ERR_FLASH_ERROR;
    OtaStreamCtx c;
    memset(&c, 0, sizeof(c));
    c.s        = s;
    c.vt       = s->vt;
    c.vctx     = s->ctx;
    c.src_off  = s->base_offset;
    c.src_rem  = s->size;
    c.raw_size = s->raw_size;
    c.base_len = s->base_len;

    u32 is_delta = (s->flags & OTA_FLAG_DELTA) ? 1u : 0u;
    if (is_delta && !s->vt->read_running) return OTA_ERR_FLASH_ERROR;

    McZlibStream zs;
    zs.read_fn    = ota_st_read;
    zs.read_ctx   = &c;
    zs.write_fn   = is_delta ? ota_st_write_delta : ota_st_write_raw;
    zs.write_ctx  = &c;
    zs.ring       = ring32k;
    zs.in_buf     = c.in_buf;
    zs.in_buf_cap = sizeof(c.in_buf);
    zs.max_out    = is_delta ? 0u : s->raw_size;

    i32 n = mc_zlib_inflate_stream(&zs);
    if (n < 0) return c.err ? c.err : OTA_ERR_BAD_IMAGE;

    if (!is_delta) {
        if ((u32)n != s->raw_size || c.dst_off != s->raw_size) return OTA_ERR_BAD_IMAGE;
        return OTA_ERR_OK;
    }

    /* Validate clean Patcher EOF state */
    if ((c.pstate == 0u && c.ctrl_have != 0u) ||
        (c.pstate == 1u && (c.mix_rem != 0u || c.copy_rem != 0u)) ||
        (c.pstate == 2u && c.copy_rem != 0u)) {
        return OTA_ERR_BAD_IMAGE;
    }
    if (c.wbuf_fill != 0u) {
        if ((c.dst_off & 4095u) == 0u && !c.vt->erase(c.vctx, c.dst_off, 4096u)) {
            return OTA_ERR_FLASH_ERROR;
        }
        u32 a4 = (c.wbuf_fill + 3u) & ~3u;
        for (u32 i = c.wbuf_fill; i < a4; i++) c.wbuf[i] = 0xFFu;
        if (!c.vt->write(c.vctx, c.dst_off, c.wbuf, a4)) return OTA_ERR_FLASH_ERROR;
        c.dst_off += c.wbuf_fill;
    }
    return (c.dst_off == s->raw_size) ? OTA_ERR_OK : OTA_ERR_BAD_IMAGE;
}

/* ============================================================================
 * Running Firmware Hash / Probe & Staged Image Verification
 * ============================================================================ */
static u32 ota_hash_running(const OtaTargetVtable *vt, void *ctx, u32 len, u8 *out32) {
    if (!vt->read_running) return 0u;
    u32 sha_ctx[28];
    u8 buf[256];
    mc_sha256_init(sha_ctx);
    u32 off = 0;
    while (off < len) {
        u32 chunk = len - off;
        if (chunk > sizeof(buf)) chunk = sizeof(buf);
        if (!vt->read_running(ctx, off, buf, chunk)) return 0u;
        mc_sha256_update(sha_ctx, buf, chunk);
        off += chunk;
    }
    mc_sha256_final(sha_ctx, out32);
    return 1u;
}

static u32 ota_probe_running(const OtaTargetVtable *vt, void *ctx, u32 run_cap, u8 *out32) {
    if (!vt->read_running || run_cap < 64u) return 0u;
    u32 chip_id = 0, load_addr = 0;
    u32 is_nrf = vt_is_nrf(vt, ctx, &chip_id, &load_addr);
    u8 meta[64];
    u32 img_len = 0;

    if (is_nrf) {
        u32 max_off = run_cap - 64u;
        for (u32 off = 0; off <= max_off; off += 4u) {
            if (!vt->read_running(ctx, off, meta, 8u)) return 0u;
            if (memcmp(meta, "MCRS-NRF", 8u) != 0) continue;
            if (!vt->read_running(ctx, off, meta, 64u)) return 0u;
            if (mc_rd_le32(meta + 8u) == off &&
                mc_rd_le32(meta + 12u) == load_addr &&
                mc_rd_le32(meta + 16u) == chip_id) {
                img_len = off + 64u;
                break;
            }
        }
    } else {
        if (!vt->read_running(ctx, 0u, meta, 24u)) return 0u;
        if (meta[0] != (u8)OTA_ESP_IMAGE_MAGIC) return 0u;
        u32 segs = meta[1];
        u32 hash_app = meta[23];
        u32 off = 24u;
        for (u32 i = 0; i < segs; i++) {
            if (off + 8u > run_cap) return 0u;
            if (!vt->read_running(ctx, off, meta, 8u)) return 0u;
            u32 slen = mc_rd_le32(meta + 4u);
            off += 8u;
            if (slen > run_cap - off) return 0u;
            off += slen;
        }
        off = ((off >> 4) + 1u) << 4;
        if (hash_app == 1u) off += 32u;
        if (off <= run_cap) img_len = off;
    }

    if (img_len == 0u) return 0u;
    return ota_hash_running(vt, ctx, img_len, out32) ? img_len : 0u;
}

#if defined(ARCH_XTENSA)
/* Only for OTA_INFO on the S3 Companion boot session. During a firmware
 * check the puller may request these same 12 bytes once per second.
 * The delta base, staging, signature and commit checks always read the
 * actual image. No information is carried over to a new session. */
static struct {
    const OtaSession *session;
    u32 capacity;
    u32 length;
    u8 prefix[8];
} g_running_info;

void mc_ota_prime_running_info(void *session) {
    const OtaSession *s = (const OtaSession *)session;
    g_running_info.session = NULL;
    if (!s || s != g_ota_active_sess || !s->vt || !s->vt->running_capacity ||
        s->vt->format_type == 1u) return;
    u32 cap = s->vt->running_capacity(s->ctx);
    u8 sha[32];
    u32 len = ota_probe_running(s->vt, s->ctx, cap, sha);
    if (!len) return;
    g_running_info.capacity = cap;
    g_running_info.length = len;
    memcpy(g_running_info.prefix, sha, sizeof(g_running_info.prefix));
    g_running_info.session = s;
}
#endif

static u32 ota_verify_image(OtaSession *s, u32 image_len) {
    if (image_len < 64u) return OTA_ERR_BAD_IMAGE;
    const OtaTargetVtable *vt = s->vt;
    void *ctx = s->ctx;
    u32 chip_id = 0, load_addr = 0;
    u32 is_nrf = vt_is_nrf(vt, ctx, &chip_id, &load_addr);

    u8 meta[64];
    u32 inner_len = 0;
    u32 check_inner = 1u;

    if (is_nrf) {
        inner_len = image_len - (u32)OTA_NRF_TRAILER_LEN;
        if (!vt->read(ctx, inner_len, meta, (u32)OTA_NRF_TRAILER_LEN)) return OTA_ERR_FLASH_ERROR;
        if (memcmp(meta, "MCRS-NRF", 8u) != 0) return OTA_ERR_BAD_IMAGE;
        if (mc_rd_le32(meta + 8u)  != inner_len) return OTA_ERR_BAD_IMAGE;
        if (mc_rd_le32(meta + 12u) != load_addr) return OTA_ERR_BAD_IMAGE;
        if (mc_rd_le32(meta + 16u) != chip_id)   return OTA_ERR_BAD_IMAGE;
    } else {
        if (!vt->read(ctx, 0u, meta, 24u)) return OTA_ERR_FLASH_ERROR;
        if (meta[0] != (u8)OTA_ESP_IMAGE_MAGIC) return OTA_ERR_BAD_IMAGE;
        if (mc_rd_le16(meta + 12u) != (u16)chip_id) return OTA_ERR_BAD_IMAGE;
        check_inner = (meta[23] == 1u) ? 1u : 0u;
        inner_len = image_len - 32u;
        if (!vt->read(ctx, inner_len, meta + 32u, 32u)) return OTA_ERR_FLASH_ERROR;
    }

    u32 whole_ctx[28], inner_ctx[28];
    u8 buf[256], hash_a[32], hash_b[32];
    mc_sha256_init(whole_ctx);
    mc_sha256_init(inner_ctx);

    u32 off = 0;
    while (off < image_len) {
        u32 chunk = image_len - off;
        if (chunk > sizeof(buf)) chunk = sizeof(buf);
        if (!vt->read(ctx, off, buf, chunk)) return OTA_ERR_FLASH_ERROR;
        mc_sha256_update(whole_ctx, buf, chunk);
        if (off < inner_len) {
            u32 in_n = inner_len - off;
            if (in_n > chunk) in_n = chunk;
            mc_sha256_update(inner_ctx, buf, in_n);
        }
        off += chunk;
    }
    mc_sha256_final(inner_ctx, hash_a);
    mc_sha256_final(whole_ctx, hash_b);

    if (check_inner && !ota_memeq(hash_a, meta + 32u, 32u)) return OTA_ERR_HASH_MISMATCH;
    if (!ota_memeq(hash_b, s->exp_sha256, 32u)) return OTA_ERR_HASH_MISMATCH;
    return OTA_ERR_OK;
}

/* ============================================================================
 * Public OTA Session API
 * ============================================================================ */
void mc_ota_init(void *sess, const OtaTargetVtable *vt, void *ctx) {
#if defined(ARCH_XTENSA)
    g_running_info.session = NULL;
#endif
    OtaSession *s = (OtaSession *)sess;
    memset(s, 0, sizeof(*s));
    s->vt  = vt;
    s->ctx = ctx;
#if defined(ARCH_ARM)
    s->board   = (u8)MCRS_META_BOARD;
    s->role    = (u8)MCRS_META_ROLE;
    s->counter = (u32)(MCFW_COUNTER);
#elif defined(ARCH_RV32)
    s->policy.board       = (u8)MCRS_META_BOARD;
    s->policy.role        = (u8)MCRS_META_ROLE;
    s->policy.min_counter = (u32)(MCFW_COUNTER);
    s->scratch_buf        = g_ota_work_buf;
    s->scratch_cap        = sizeof(g_ota_work_buf);
    s->fw_version         = k_ota_default_ver;
#else
    s->policy.board       = (u8)MCRS_META_BOARD;
    s->policy.role        = (u8)MCRS_META_ROLE;
    s->policy.min_counter = (u32)(MCFW_COUNTER);
    s->scratch_buf        = g_ota_work_buf;
    s->scratch_cap        = sizeof(g_ota_work_buf);
#endif
    g_ui_ota_state    = 0u;
    g_ui_ota_decision = 0u;
    g_ui_ota_done     = 0u;
    g_ui_ota_total    = 0u;
    g_ui_ota_err      = 0u;
    g_ui_ota_ver[0]   = 0u;
    g_ota_active_sess = s;
}

void mc_ota_set_policy(void *sess, const ReleasePolicy *pol, u8 board, u8 role, u32 counter) {
    OtaSession *s = (OtaSession *)sess;
    if (!s) return;
#if defined(ARCH_ARM)
    s->policy  = pol;
    s->board   = board;
    s->role    = role;
    s->counter = counter;
#else
    if (pol) s->policy = *pol;
    else memset(&s->policy, 0, sizeof(s->policy));
    s->policy.board       = board;
    s->policy.role        = role;
    s->policy.min_counter = counter;
#endif
}

void mc_ota_sync_active_policy(const ReleasePolicy *pol) {
    OtaSession *s = (OtaSession *)g_ota_active_sess;
    if (!s || !pol) return;
#if defined(ARCH_ARM)
    s->policy = pol;
#else
    u8  board = s->policy.board;
    u8  role  = s->policy.role;
    u32 ctr   = s->policy.min_counter;
    s->policy = *pol;
    if (board != 0u) s->policy.board = board;
    if (role  != 0u) s->policy.role  = role;
    if (ctr > s->policy.min_counter) s->policy.min_counter = ctr;
#endif
}

u32 mc_ota_session_busy(const void *session) {
    return session && os_get_state((const OtaSession *)session) != 0u;
}

u32 mc_ota_dispatch_active(u8 req_type, const u8 *in, u32 in_len, u8 *out, u32 out_cap) {
    if (!g_ota_active_sess) return 0u;
    return mc_ota_handle_req(g_ota_active_sess, req_type, in, in_len, out, out_cap);
}

u32 mc_ota_claim_owner(void *sess) {
    OtaSession *s = (OtaSession *)sess;
    if (os_get_state(s) != 1u) return 0u;
    os_set_owner(s, s->session_gen);
    return s->session_gen;
}

u32 mc_ota_owns_session(const void *sess, u32 expected_gen) {
    const OtaSession *s = (const OtaSession *)sess;
    if (expected_gen == 0u || os_get_state(s) != 1u) return 0u;
    return (s->session_gen == expected_gen && os_get_owner(s) == expected_gen) ? 1u : 0u;
}

/* Local puller needs a write receipt; OTA_DATA remains fire-and-forget on the wire. */
u32 mc_ota_has_chunk(const void *sess, u32 expected_gen, u32 idx) {
    const OtaSession *s = (const OtaSession *)sess;
    return mc_ota_owns_session(sess, expected_gen) && idx < s->total_chunks &&
           (s->rx_bitmap[idx >> 3] & (u8)(1u << (idx & 7u)));
}

u32 mc_ota_handle_req(void *sess, u8 req_type, const u8 *in, u32 in_len, u8 *out, u32 out_cap) {
    OtaSession *s = (OtaSession *)sess;
    s->requests++;

    /* ---- REQ_TYPE_OTA_INFO (0xF5) ---- */
    if (req_type == (u8)REQ_TYPE_OTA_INFO) {
        if (out_cap < 37u) return 0u;
        u8 *p = out;
        *p++ = s->vt ? 1u : 0u;
        u32 cap = (s->vt && s->vt->capacity) ? s->vt->capacity(s->ctx) : 0u;
        mc_wr_le32(p, cap); p += 4u;

        const char *ver = k_ota_default_ver;
#if defined(ARCH_XTENSA)
        if (s->vt && s->vt->fw_ver) ver = s->vt->fw_ver;
#elif defined(ARCH_RV32)
        if (s->fw_version) ver = s->fw_version;
#endif
        u32 vlen = 0;
        while (ver[vlen] != '\0' && vlen < 31u) {
            if ((u32)(p - out) + 1u + 20u >= out_cap) break;
            *p++ = (u8)ver[vlen++];
        }
        *p++ = 0u;

        u32 run_len = 0;
        u8 run_sha[32];
        memset(run_sha, 0, sizeof(run_sha));
        if (s->vt && s->vt->running_capacity) {
            u32 rcap = s->vt->running_capacity(s->ctx);
#if defined(ARCH_XTENSA)
            if (s == g_running_info.session && rcap == g_running_info.capacity) {
                run_len = g_running_info.length;
                memcpy(run_sha, g_running_info.prefix, sizeof(g_running_info.prefix));
            } else
#endif
            if (rcap != 0u) run_len = ota_probe_running(s->vt, s->ctx, rcap, run_sha);
            if (run_len == 0u) memset(run_sha, 0, 8u);
        }
        mc_wr_le32(p, run_len); p += 4u;
        memcpy(p, run_sha, 8u); p += 8u;
        *p++ = os_get_board(s);
        *p++ = os_get_role(s);
        mc_wr_le32(p, os_get_counter(s)); p += 4u;
        const ReleasePolicy *pol = os_get_policy(s);
        *p++ = pol ? (u8)pol->roots_count  : 0u;
        *p++ = pol ? (u8)pol->owners_count : 0u;
        return (u32)(p - out);
    }

    /* ---- REQ_TYPE_OTA_MANIFEST (0xF6) ---- */
    if (req_type == (u8)REQ_TYPE_OTA_MANIFEST) {
        if (out_cap < 3u) return 0u;
        if (os_get_state(s) == 2u) {
            out[0] = (u8)OTA_ERR_INSTALLED; out[1] = 0u; out[2] = 0u;
            return 3u;
        }
        u32 status = OTA_ERR_OK;
        if (in_len < 5u) {
            status = OTA_ERR_BAD_PARAMS;
        } else {
            u32 off   = mc_rd_le16(in + 0u);
            u32 total = mc_rd_le16(in + 2u);
            u32 plen  = in[4];
            if (off == 0u) {
                s->env_len = 0u;
#if !defined(ARCH_XTENSA)
                s->env_total = (u16)total;
#endif
                s->has_release = 0u;
            }
            if (total == 0u || total > (u32)OTA_MAX_ENVELOPE) {
                status = OTA_ERR_BAD_PARAMS;
            } else {
                if (off == (u32)s->env_len && off + plen <= total && plen + 5u <= in_len) {
                    memcpy(s->env_buf + off, in + 5u, plen);
                    s->env_len = (u16)(off + plen);
                }
                if ((u32)s->env_len >= total) {
                    ReleaseManifest tmp_m;
                    u32 ok = mc_release_parse_manifest(s->env_buf, total, &tmp_m);
                    if (ok) {
                        u32 mlen = tmp_m.manifest_wire_len;
                        if (mlen >= total) ok = 0u;
                        else {
                            u32 nsig = s->env_buf[mlen];
                            if (nsig > (u32)MCFW_MAX_SIGNATURES || mlen + 1u + nsig * 96u != total) ok = 0u;
                        }
                    }
                    if (!ok) {
                        status = OTA_ERR_BAD_MANIFEST;
                        g_ui_ota_err = status;
                        g_ui_ota_state = OTA_UI_ERROR;
                    } else {
                        const ReleasePolicy *pol = os_get_policy(s);
                        if (pol && pol->roots_count != 0u) {
                            status = mc_release_verify_envelope(s->env_buf, total, pol, &tmp_m);
                            if (status != OTA_ERR_OK) {
                                g_ui_ota_err = status;
                                g_ui_ota_state = OTA_UI_ERROR;
                            }
                        }
                        if (status == OTA_ERR_OK) {
                            memcpy(os_manifest_ptr(s), &tmp_m,
#if defined(ARCH_RV32)
                                   84u
#else
                                   sizeof(ReleaseManifest)
#endif
                            );
                            s->has_release = 1u;
                            memcpy(g_ui_ota_ver, tmp_m.version, 31u);
                            g_ui_ota_ver[31] = 0u;
                            g_ui_ota_total = tmp_m.image_len;
                            g_ui_ota_done  = 0u;
                            g_ui_ota_err   = 0u;
                            if (g_ui_ota_prompt_en != 0u && g_ui_ota_decision == 0u) {
                                g_ui_ota_state = OTA_UI_PROMPT;
                            }
                        }
                    }
                }
            }
        }
        out[0] = (u8)status;
        mc_wr_le16(out + 1u, (u16)s->env_len);
        return 3u;
    }

    /* ---- REQ_TYPE_OTA_BEGIN (0xF0) ---- */
    if (req_type == (u8)REQ_TYPE_OTA_BEGIN) {
        if (out_cap < 3u) return 0u;
        u32 err = OTA_ERR_OK;
        u32 ui_err_update = 1u;

        if (os_get_state(s) == 2u) {
            err = OTA_ERR_INSTALLED;
            goto beg_err;
        }
        /* Validate all preconditions BEFORE tearing down any active session (H1) */
        if (!s->vt) { err = OTA_ERR_NO_TARGET; goto beg_err; }
        if (in_len < 38u) { err = OTA_ERR_BAD_PARAMS; goto beg_err; }

        u32 size = mc_rd_le32(in + 0u);
        if (g_ui_ota_decision == OTA_DECISION_REJECT) {
            g_ui_ota_decision = 0u;
            g_ui_ota_state = 0u;
            err = OTA_ERR_NO_SESSION;
            ui_err_update = 0u;
            goto beg_err;
        }
        if (g_ui_ota_decision != OTA_DECISION_ACCEPT && g_ui_ota_prompt_en != 0u) {
            g_ui_ota_total = size;
            g_ui_ota_done  = 0u;
            g_ui_ota_state = OTA_UI_PROMPT;
            err = OTA_ERR_NO_SESSION;
            ui_err_update = 0u;
            goto beg_err;
        }

        u32 chunk_size = mc_rd_le16(in + 36u);
        if (chunk_size == 0u || (chunk_size & 3u) != 0u) { err = OTA_ERR_BAD_PARAMS; goto beg_err; }

        u8 flags = (in_len >= 39u) ? in[38] : 0u;

        u32 raw_size = size;
        if (flags & OTA_FLAG_ZLIB) {
            if (in_len < 43u) { err = OTA_ERR_BAD_PARAMS; goto beg_err; }
            raw_size = mc_rd_le32(in + 39u);
        }
        if (size > 0xFFFFF000u || raw_size > 0xFFFFF000u) { err = OTA_ERR_TOO_LARGE; goto beg_err; }
        /* The erased-sector marker covers only sizeof(erased_bitmap)*8 sectors of the
         * transferred stream (V-B-009): a larger stream would re-erase written chunks. */
        if (size > (u32)sizeof(s->erased_bitmap) * 8u * 4096u) {
            err = OTA_ERR_TOO_LARGE;
            goto beg_err;
        }

        const ReleasePolicy *pol = os_get_policy(s);
        if (pol && pol->roots_count != 0u) {
            if (!s->has_release) { err = OTA_ERR_UNSIGNED; goto beg_err; }
            const ReleaseManifest *rm = os_manifest_ptr(s);
            if (rm->image_len != raw_size || !ota_memeq(rm->image_sha256, in + 4u, 32u)) {
                err = OTA_ERR_HASH_MISMATCH;
                goto beg_err;
            }
        }

        u32 cap = s->vt->capacity(s->ctx);
        u32 base_offset = 0u;
        u32 base_len    = 0u;
        if (!(flags & OTA_FLAG_ZLIB)) {
            if (size <= 64u) { err = OTA_ERR_BAD_PARAMS; goto beg_err; }
            if (size > cap)  { err = OTA_ERR_TOO_LARGE;  goto beg_err; }
        } else {
            if (size == 0u || raw_size <= 64u) { err = OTA_ERR_BAD_PARAMS; goto beg_err; }
            if (flags & OTA_FLAG_DELTA) {
                if (in_len < 79u) { err = OTA_ERR_BAD_PARAMS; goto beg_err; }
                u32 blen = mc_rd_le32(in + 43u);
                base_len = blen;
                if (blen == 0u || !s->vt->running_capacity || blen > s->vt->running_capacity(s->ctx)) {
                    err = OTA_ERR_BASE_MISMATCH;
                    goto beg_err;
                }
                u8 sha_tmp[32];
                if (!ota_hash_running(s->vt, s->ctx, blen, sha_tmp) ||
                    !ota_memeq(sha_tmp, in + 47u, 32u)) {
                    err = OTA_ERR_BASE_MISMATCH;
                    goto beg_err;
                }
            }
            u32 asize = (size + 4095u) & ~4095u;
            u32 araw  = (raw_size + 4095u) & ~4095u;
            if (asize > cap || araw > cap - asize) { err = OTA_ERR_TOO_LARGE; goto beg_err; }
            base_offset = (cap & ~4095u) - asize;
        }

        u32 total_chunks = mc_udiv32(size + chunk_size - 1u, chunk_size);
        if (total_chunks == 0u || total_chunks > OTA_MAX_CHUNKS_BMP) {
            err = OTA_ERR_BAD_PARAMS;
            goto beg_err;
        }

        /* All checks passed — atomically activate new session */
        s->session_gen++;
        s->flags        = flags;
        s->raw_size     = raw_size;
        s->base_offset  = base_offset;
        s->base_len     = base_len;
#if !defined(ARCH_XTENSA)
        if (flags & OTA_FLAG_DELTA) memcpy(s->base_sha256, in + 47u, 32u);
#endif
        s->size         = size;
        s->chunk_size   = chunk_size;
        s->total_chunks = total_chunks;
        s->received_cnt = 0u;
        memcpy(s->exp_sha256, in + 4u, 32u);
        memset(s->rx_bitmap, 0, sizeof(s->rx_bitmap));
        memset(s->erased_bitmap, 0, sizeof(s->erased_bitmap));

        os_set_state(s, 1u);
        os_set_owner(s, s->session_gen);

        g_ui_ota_total = size;
        g_ui_ota_done  = 0u;
        g_ui_ota_err   = 0u;
        g_ui_ota_state = OTA_UI_RECEIVING;
        if (g_ui_ota_ver[0] == 0u) {
            memcpy(g_ui_ota_ver, "raw", 4u);
        }

        out[0] = (u8)OTA_ERR_OK;
        mc_wr_le16(out + 1u, (u16)total_chunks);
        return 3u;

    beg_err:
        if (ui_err_update) {
            g_ui_ota_err   = err;
            g_ui_ota_state = OTA_UI_ERROR;
        }
        out[0] = (u8)err; out[1] = 0u; out[2] = 0u;
        return 3u;
    }

    /* ---- REQ_TYPE_OTA_DATA (0xF1) — fire-and-forget ---- */
    if (req_type == (u8)REQ_TYPE_OTA_DATA) {
        if (os_get_state(s) != 1u) return 0u;
        if (g_ui_ota_decision == OTA_DECISION_REJECT) {
            g_ui_ota_decision = 0u;
            os_set_state(s, 0u);
            os_set_owner(s, 0u);
            g_ui_ota_state = 0u;
            return 0u;
        }
        if (!s->vt || in_len < 2u) return 0u;
        u32 idx = mc_rd_le16(in);
        if (idx >= s->total_chunks) return 0u;

        u32 off = idx * s->chunk_size;
        u32 exp_len = s->size - off;
        if (exp_len > s->chunk_size) exp_len = s->chunk_size;
        if (in_len < exp_len + 2u) return 0u;

        if (s->flags & OTA_FLAG_CRC32) {
            if (in_len < exp_len + 6u) return 0u;
            if (mc_crc32(0u, in, exp_len + 2u) != mc_rd_le32(in + 2u + exp_len)) return 0u;
        }
        if (s->rx_bitmap[idx >> 3] & (u8)(1u << (idx & 7u))) return 0u;

        u32 first_sec = off >> 12;
        u32 last_sec  = (off + exp_len - 1u) >> 12;
        for (u32 sec = first_sec; sec <= last_sec; sec++) {
            u32 sb = sec >> 3;
            u8  sm = (u8)(1u << (sec & 7u));
            if (sb < sizeof(s->erased_bitmap) && (s->erased_bitmap[sb] & sm)) continue;
            if (!s->vt->erase(s->ctx, s->base_offset + (sec << 12), (u32)OTA_SECTOR_SIZE)) return 0u;
            if (sb < sizeof(s->erased_bitmap)) s->erased_bitmap[sb] |= sm;
        }

        const u8 *wptr = in + 2u;
        u32 wlen = exp_len;
        u8 pad_buf[260] __attribute__((aligned(4)));
        if (((wlen & 3u) != 0u) || (((uintptr_t)wptr & 3u) != 0u)) {
            if (wlen > 256u) return 0u;
            u32 a4 = (wlen + 3u) & ~3u;
            memcpy(pad_buf, wptr, wlen);
            if (a4 > wlen) memset(pad_buf + wlen, 0xFF, a4 - wlen);
            wptr = pad_buf;
            wlen = a4;
        }
        if (!s->vt->write(s->ctx, s->base_offset + off, wptr, wlen)) return 0u;

        s->rx_bitmap[idx >> 3] |= (u8)(1u << (idx & 7u));
        s->received_cnt++;
        u32 done = s->received_cnt * s->chunk_size;
        if (done > s->size) done = s->size;
        g_ui_ota_done  = done;
        g_ui_ota_state = OTA_UI_RECEIVING;
        return 0u;
    }

    /* ---- REQ_TYPE_OTA_STATUS (0xF2) ---- */
    if (req_type == (u8)REQ_TYPE_OTA_STATUS) {
        if (out_cap == 0u) return 0u;
        if (os_get_state(s) != 1u) {
            out[0] = (u8)OTA_ERR_NO_SESSION;
            return 1u;
        }
        if (out_cap < 6u) return 0u;
        u32 from = (in_len >= 2u) ? mc_rd_le16(in) : 0u;
        out[0] = (u8)OTA_ERR_OK;
        mc_wr_le16(out + 1u, (u16)s->received_cnt);
        mc_wr_le16(out + 3u, (u16)s->total_chunks);
        u32 n = 0, pos = 6u;
        for (u32 c = from; c < s->total_chunks && n < (u32)OTA_MAX_MISSING && pos + 2u <= out_cap; c++) {
            if (!(s->rx_bitmap[c >> 3] & (u8)(1u << (c & 7u)))) {
                mc_wr_le16(out + pos, (u16)c);
                pos += 2u;
                n++;
            }
        }
        out[5] = (u8)n;
        return pos;
    }

    /* ---- REQ_TYPE_OTA_COMMIT (0xF3) ---- */
    if (req_type == (u8)REQ_TYPE_OTA_COMMIT) {
        if (out_cap == 0u) return 0u;
        u32 st = os_get_state(s);
        u32 err;
        if (st == 2u)      { err = OTA_ERR_INSTALLED;  goto cm_err; }
        if (st != 1u)      { err = OTA_ERR_NO_SESSION; goto cm_err; }
        if (!s->vt)        { err = OTA_ERR_NO_TARGET;  goto cm_err; }
        if (s->received_cnt != s->total_chunks) { err = OTA_ERR_INCOMPLETE; goto cm_err; }

        g_ui_ota_done  = s->size;
        g_ui_ota_state = OTA_UI_VERIFYING;

        u32 allow_no_rb = (in_len > 0u) ? (u32)(in[0] & OTA_COMMIT_ALLOW_NO_ROLLBACK) : 0u;
        if (s->flags & OTA_FLAG_ZLIB) {
            u8 *ring = s->scratch_buf ? s->scratch_buf : g_ota_work_buf;
            u32 rcap = s->scratch_buf ? s->scratch_cap : (u32)sizeof(g_ota_work_buf);
            if (rcap < 32768u) { err = OTA_ERR_TOO_LARGE; goto cm_err; }
            err = ota_stage_zlib_stream(s, ring);
            if (err != OTA_ERR_OK) goto cm_err;
        }
        err = ota_verify_image(s, s->raw_size);
        if (err != OTA_ERR_OK) goto cm_err;

        err = s->vt->activate_with(s->ctx, s->raw_size, allow_no_rb);
        if (err != OTA_ERR_OK) goto cm_err; /* keep session alive on NoRollbackSpace */

        os_set_state(s, 2u);
        os_set_owner(s, 0u);
        s->has_release = 0u;
        s->session_gen++;
        g_ui_ota_err      = 0u;
        g_ui_ota_decision = 0u;
        g_ui_ota_state    = OTA_UI_READY;
        out[0] = (u8)OTA_ERR_OK;
        return 1u;

    cm_err:
        g_ui_ota_err   = err;
        g_ui_ota_state = OTA_UI_ERROR;
        out[0] = (u8)err;
        return 1u;
    }

    /* ---- REQ_TYPE_OTA_ABORT (0xF4) ---- */
    if (req_type == (u8)REQ_TYPE_OTA_ABORT) {
        if (out_cap == 0u) return 0u;
        if (os_get_state(s) != 2u) {
            os_set_state(s, 0u);
            os_set_owner(s, 0u);
            s->env_len     = 0u;
            s->has_release = 0u;
            g_ui_ota_state    = 0u;
            g_ui_ota_done     = 0u;
            g_ui_ota_total    = 0u;
            g_ui_ota_err      = 0u;
            g_ui_ota_decision = 0u;
            s->session_gen++;
        }
        out[0] = (u8)OTA_ERR_OK;
        return 1u;
    }

    return 0u;
}

/* ============================================================================
 * 3-Boot Trial Rollback FSM (#29) & Adaptive Pull Backoff (#40)
 * ============================================================================ */
#if defined(ARCH_ARM)
typedef struct {
    u8  trial_active;
    u8  slot;
    u8  prev_slot;
    u8  boots;
    u32 skip_counter;
    u32 flags;
    u32 reserved;
} FwState;

u32 mc_fwstate_boot_trial(void *st_ptr) {
    FwState *st = (FwState *)st_ptr;
    if (st->trial_active == 0u) return 0u;
    if (st->trial_active == 2u) return 2u;
    if (st->boots >= (u8)FW_MAX_TRIAL_BOOTS) {
        st->trial_active = 2u;
        st->flags |= 1u;
        return 2u;
    }
    st->boots++;
    return 1u;
}

void mc_fwstate_confirm(void *st_ptr) {
    FwState *st = (FwState *)st_ptr;
    st->trial_active = 0u;
    st->boots = 0u;
    st->flags &= ~1u;
}
#else
#define FWS_NO_TRIAL          0xFFu
#define FWS_ROLLBACK_PENDING  0xFFu
#define FWS_ROLLBACK_SELECTED 0xFEu

typedef struct {
    u8  trial_slot;
    u8  prev_slot;
    u8  boots;
    u8  booted_slot;
    u32 skip_counter;
    u32 write_locked;
    u32 last_outcome;
} FwState;

u32 mc_fwstate_boot_trial(void *st_ptr) {
    FwState *st = (FwState *)st_ptr;
    if (st->trial_slot == FWS_NO_TRIAL) {
        st->last_outcome = 0u;
        return 0u;
    }
    if (st->trial_slot != st->booted_slot) {
        u32 outcome = (st->booted_slot == st->prev_slot && st->boots >= FWS_ROLLBACK_SELECTED) ? 4u : 3u;
        st->trial_slot   = FWS_NO_TRIAL;
        st->boots        = 0u;
        st->write_locked = 0u;
        st->last_outcome = outcome;
        return 0u;
    }
    if (st->boots == FWS_ROLLBACK_SELECTED) {
        st->write_locked = 1u;
        st->last_outcome = 5u;
        return 0u;
    }
    if (st->boots >= (u8)FW_MAX_TRIAL_BOOTS) {
        st->boots        = FWS_ROLLBACK_PENDING;
        st->write_locked = 1u;
        st->last_outcome = 2u;
        return 2u;
    }
    st->boots++;
    st->last_outcome = 1u;
    return 1u;
}

void mc_fwstate_confirm(void *st_ptr) {
    FwState *st = (FwState *)st_ptr;
    if (st->trial_slot == FWS_NO_TRIAL || st->boots >= FWS_ROLLBACK_SELECTED) return;
    st->trial_slot   = FWS_NO_TRIAL;
    st->boots        = 0u;
    st->last_outcome = 0u;
}
#endif

u32 mc_fwpull_next_backoff_ms(u32 retry_idx, u32 rtt_ms) {
    u32 wait = 8000u;
    if (rtt_ms != 0u) {
        wait = (rtt_ms >= 26000u) ? 30000u : (rtt_ms + 4000u);
        if (wait < 8000u) wait = 8000u;
    }
    if (retry_idx > 16u) retry_idx = 16u;
    for (u32 i = 0; i < retry_idx; i++) {
        wait += (wait >> 1);
        if (wait > 60000u) wait = 60000u;
    }
    return wait;
}
