/* ============================================================================
 * MeshCore Shared Freestanding C — OTA Session Engine (0xF0..0xF6),
 * Streaming Flash-to-Flash Zlib + bsdiff Delta, MCRS-NRF/ESP32 Verification,
 * 3-Boot Trial Rollback FSM (#29), Adaptive Pull Backoff (#40), and .mcrs ELF.
 * ============================================================================ */
#include "mc_ota.h"
#include "mc_hal.h"

extern void hal_wdt_feed(void)   __attribute__((weak));
extern void hal_ble_poll(u32 ms) __attribute__((weak));
extern u32  hal_millis(void)     __attribute__((weak));

static inline void ota_feed_wdt(void) {
    void (*fn)(void) = (void (*)(void))mc_weak_ptr((void *)hal_wdt_feed);
    if (fn) fn();
    void (*bp)(u32) = (void (*)(u32))mc_weak_ptr((void *)hal_ble_poll);
    if (bp) {
        u32 (*ms)(void) = (u32 (*)(void))mc_weak_ptr((void *)hal_millis);
        bp(ms ? ms() : 0u);
    }
}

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
  #elif defined(TARGET_BOARD_HELTEC_V4_R8)
    #define MCRS_META_BOARD   MCEP_BOARD_HELTEC_V4_R8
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
  #elif defined(TARGET_BOARD_M5STACK_E22)
    #define MCRS_META_BOARD   MCEP_BOARD_M5STACK_E22
    #define MCRS_META_HW_CAPS (OTA_META_CAP_SCREEN | OTA_META_CAP_SENSORS | OTA_META_CAP_GPS)
  #else
    #define MCRS_META_BOARD   MCEP_BOARD_HELTEC_V4
    #define MCRS_META_HW_CAPS (OTA_META_CAP_SCREEN | OTA_META_CAP_LED | OTA_META_CAP_WIFI | OTA_META_CAP_SENSORS)
  #endif
  #if defined(ROLE_COMPANION)
    #define MCRS_META_ROLE MCEP_ROLE_COMPANION
    #define MCRS_META_CAPS (MCRS_META_HW_CAPS | OTA_META_CAP_OTA | OTA_META_CAP_ROLLBACK | OTA_META_CAP_TIMESYNC | OTA_META_CAP_POWERSAVING | OTA_META_CAP_PEER_DATA)
  #else
    #define MCRS_META_ROLE MCEP_ROLE_REPEATER
    #if defined(TARGET_BOARD_M5STACK_E22)
      #define MCRS_META_CAPS (MCRS_META_HW_CAPS | OTA_META_CAP_OTA | OTA_META_CAP_ROLLBACK | OTA_META_CAP_TIMESYNC | OTA_META_CAP_POWERSAVING | OTA_META_CAP_ACL_PAGES)
    #else
      #define MCRS_META_CAPS (MCRS_META_HW_CAPS | OTA_META_CAP_OTA | OTA_META_CAP_ROLLBACK | OTA_META_CAP_TIMESYNC | OTA_META_CAP_BLE_OTA | OTA_META_CAP_WIFI_OTA | OTA_META_CAP_POWERSAVING | OTA_META_CAP_MQTT | OTA_META_CAP_ACL_PAGES)
    #endif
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

/* Image the on-screen prompt was raised for: consent must not carry over to another one */
static u8  g_ota_prompt_sha[32];
static u32 g_ota_prompt_ms;
static u32 g_ota_prompt_set;

/* Channel isolation: a running session is not touched by requests from other channels */
u8         g_ota_req_src;
static u8  g_ota_sess_src;
static u32 g_ota_sess_ms;

static u32 ota_now_ms(void) {
    u32 (*ms)(void) = (u32 (*)(void))mc_weak_ptr((void *)hal_millis);
    return ms ? ms() : 0u;
}

/* ============================================================================
 * Canonical OtaSession & OtaTargetVtable Helpers
 * ============================================================================ */
static inline u32 vt_is_nrf(const OtaTargetVtable *vt, void *ctx, u32 *out_chip, u32 *out_load) {
    (void)ctx;
    *out_chip = vt->chip_id;
    *out_load = vt->load_addr;
    return (vt->format_type == 1u) ? 1u : 0u;
}

static u32 ota_memeq(const u8 *a, const u8 *b, u32 n) {
    u32 diff = 0;
    for (u32 i = 0; i < n; i++) diff |= (u32)(a[i] ^ b[i]);
    return (diff == 0u) ? 1u : 0u;
}

/* ============================================================================
 * Unverified images stay unbootable: the first word of the slot (ESP image magic /
 * Cortex-M initial SP) is kept in RAM and reaches flash only after the image hash
 * matched. "fw rollback", the bootloader and a power cut then all see an invalid
 * image instead of whatever OTA_DATA has put there.
 * ============================================================================ */
static u8 g_ota_head[4] __attribute__((aligned(4))); /* flash DMA source */
static u8 g_ota_head_held;

static u32 ota_img_write(const OtaTargetVtable *vt, void *ctx, u32 off, const u8 *src, u32 len) {
    if (off == 0u && len >= sizeof(g_ota_head)) {
        memcpy(g_ota_head, src, sizeof(g_ota_head));
        g_ota_head_held = 1u;
        off  = (u32)sizeof(g_ota_head);
        src += sizeof(g_ota_head);
        len -= (u32)sizeof(g_ota_head);
        if (len == 0u) return 1u;
    }
    return vt->write(ctx, off, src, len);
}

static u32 ota_img_read(const OtaTargetVtable *vt, void *ctx, u32 off, u8 *dst, u32 len) {
    if (!vt->read(ctx, off, dst, len)) return 0u;
    if (g_ota_head_held) {
        for (u32 i = off; i < sizeof(g_ota_head) && i - off < len; i++) dst[i - off] = g_ota_head[i];
    }
    return 1u;
}

/* Call only after ota_verify_image() accepted the whole image. */
static u32 ota_img_release_head(const OtaTargetVtable *vt, void *ctx) {
    if (!g_ota_head_held) return 1u;
    if (!vt->write(ctx, 0u, g_ota_head, (u32)sizeof(g_ota_head))) return 0u;
    g_ota_head_held = 0u;
    return 1u;
}

/* 1 = the inactive slot starts with an image that once passed verification. */
u32 mc_ota_slot_bootable(void) {
    const OtaSession *s = (const OtaSession *)g_ota_active_sess;
    u8 w[4];
    if (!s || !s->vt || !s->vt->read || !s->vt->read(s->ctx, 0u, w, 4u)) return 0u;
    if (s->vt->format_type == 1u) return ((mc_rd_le32(w) & 0xFFF00000u) == 0x20000000u) ? 1u : 0u;
    return (w[0] == (u8)OTA_ESP_IMAGE_MAGIC) ? 1u : 0u;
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
    ota_feed_wdt();
    if (!c->vt->erase(c->vctx, c->dst_off, 4096u)) {
        c->err = OTA_ERR_FLASH_ERROR;
        return -1;
    }
    ota_feed_wdt();
    u32 aligned = len & ~3u;
    if (aligned != 0u && !ota_img_write(c->vt, c->vctx, c->dst_off, buf, aligned)) {
        c->err = OTA_ERR_FLASH_ERROR;
        return -1;
    }
    u32 rem = len - aligned;
    if (rem != 0u) {
        u8 tail[4] = {0xFFu, 0xFFu, 0xFFu, 0xFFu};
        memcpy(tail, buf + aligned, rem);
        if (!ota_img_write(c->vt, c->vctx, c->dst_off + aligned, tail, 4u)) {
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
                ota_feed_wdt();
                if (!c->vt->erase(c->vctx, c->dst_off, 4096u)) {
                    c->err = OTA_ERR_FLASH_ERROR;
                    return -1;
                }
                ota_feed_wdt();
            }
            if (!ota_img_write(c->vt, c->vctx, c->dst_off, c->wbuf, 256u)) {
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
        if (!ota_img_write(c.vt, c.vctx, c.dst_off, c.wbuf, a4)) return OTA_ERR_FLASH_ERROR;
        c.dst_off += c.wbuf_fill;
    }
    return (c.dst_off == s->raw_size) ? OTA_ERR_OK : OTA_ERR_BAD_IMAGE;
}

/* ============================================================================
 * Running Firmware Hash / Probe & Staged Image Verification
 * ============================================================================ */
static u32 ota_hash_running(const OtaTargetVtable *vt, void *ctx, u32 len, u8 *out32) {
    if (!vt->read_running) return 0u;
    mc_cpu_boost_enter();
    u32 sha_ctx[28];
    u8 buf[256];
    mc_sha256_init(sha_ctx);
    u32 off = 0;
    u32 ok = 1u;
    while (off < len) {
        if ((off & 0x0FFFu) == 0u) ota_feed_wdt();
        u32 chunk = len - off;
        if (chunk > sizeof(buf)) chunk = sizeof(buf);
        if (!vt->read_running(ctx, off, buf, chunk)) { ok = 0u; break; }
        mc_sha256_update(sha_ctx, buf, chunk);
        off += chunk;
    }
    if (ok) mc_sha256_final(sha_ctx, out32);
    mc_cpu_boost_exit();
    return ok;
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

/* Cache OTA_INFO running-image metadata once at boot before BLE/Wi-Fi start
 * so periodic firmware checks do not re-hash ~250 KiB of SPI flash while
 * BLE is active. Delta base, staging, signature, and commit checks still
 * read the actual flash image. */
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

/* Verify the embedded target in the DROM segment independently of signing policy. */
static u32 ota_verify_heltec_target(const OtaSession *s, u32 image_end) {
    u8 h[24], buf[256 + sizeof(McrsMetaRecord) - 1u];
    if (!ota_img_read(s->vt, s->ctx, 0u, h, sizeof(h))) return OTA_ERR_FLASH_ERROR;
    u32 segs = h[1], off = 24u, found = 0u;
    if (segs == 0u || segs > 16u) return OTA_ERR_BAD_IMAGE;
    for (u32 k = 0u; k < segs; k++) {
        if (off > image_end || image_end - off < 8u) return OTA_ERR_BAD_IMAGE;
        if (!ota_img_read(s->vt, s->ctx, off, h, 8u)) return OTA_ERR_FLASH_ERROR;
        u32 addr = mc_rd_le32(h), n = mc_rd_le32(h + 4u);
        off += 8u;
        if (n > image_end - off) return OTA_ERR_BAD_IMAGE;
        /* Heltec S3 DROM is mapped at 0x3C000000, metadata aligned to 4 bytes. */
        if (addr >= 0x3C000000u && addr < 0x3D000000u) {
            for (u32 pos = 0u; pos < n; pos += 256u) {
                if ((pos & 0xFFFu) == 0u) ota_feed_wdt();
                u32 len = n - pos;
                if (len > sizeof(buf)) len = sizeof(buf);
                if (!ota_img_read(s->vt, s->ctx, off + pos, buf, len)) return OTA_ERR_FLASH_ERROR;
                for (u32 j = 0u; j < 256u && j + sizeof(McrsMetaRecord) <= len; j += 4u) {
                    const u8 *m = buf + j;
                    if (memcmp(m, "MCRS", 4u) != 0 || m[4] != (u8)MCEP_VERSION || m[7] != 0u) continue;
                    u32 vl = m[16];
                    if (vl == 0u || vl >= 32u || m[17u + vl] != 0u) continue;
                    u32 printable = 1u;
                    for (u32 v = 0u; v < vl; v++) {
                        if (m[17u + v] < 32u || m[17u + v] > 126u) printable = 0u;
                    }
                    if (!printable) continue;
                    if (m[5] != s->policy.board || m[6] != s->policy.role) return OTA_ERR_WRONG_TARGET;
                    found = 1u;
                }
            }
        }
        off += n;
    }
    return found ? OTA_ERR_OK : OTA_ERR_WRONG_TARGET;
}

static u32 ota_verify_image_inner(OtaSession *s, u32 image_len) {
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
        if (!ota_img_read(vt, ctx, 0u, meta, 24u)) return OTA_ERR_FLASH_ERROR;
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
        if ((off & 0x0FFFu) == 0u) ota_feed_wdt();
        u32 chunk = image_len - off;
        if (chunk > sizeof(buf)) chunk = sizeof(buf);
        if (!ota_img_read(vt, ctx, off, buf, chunk)) return OTA_ERR_FLASH_ERROR;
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
    if (!is_nrf && (s->policy.board == MCEP_BOARD_HELTEC_V4 ||
                    s->policy.board == MCEP_BOARD_HELTEC_V4_R8)) {
        return ota_verify_heltec_target(s, check_inner ? inner_len : image_len);
    }
    return OTA_ERR_OK;
}

static u32 ota_verify_image(OtaSession *s, u32 image_len) {
    mc_cpu_boost_enter();
    u32 rc = ota_verify_image_inner(s, image_len);
    mc_cpu_boost_exit();
    return rc;
}

/* ============================================================================
 * Public OTA Session API
 * ============================================================================ */
void mc_ota_init(void *sess, const OtaTargetVtable *vt, void *ctx) {
    g_running_info.session = NULL;
    OtaSession *s = (OtaSession *)sess;
    memset(s, 0, sizeof(*s));
    s->vt                 = vt;
    s->ctx                = ctx;
    s->policy.board       = (u8)MCRS_META_BOARD;
    s->policy.role        = (u8)MCRS_META_ROLE;
    s->policy.min_counter = (u32)(MCFW_COUNTER);
    s->scratch_buf        = g_ota_work_buf;
    s->scratch_cap        = sizeof(g_ota_work_buf);
    s->fw_version         = (vt && vt->fw_ver) ? vt->fw_ver : k_ota_default_ver;
    g_ui_ota_state        = 0u;
    g_ui_ota_decision     = 0u;
    g_ui_ota_done         = 0u;
    g_ui_ota_total        = 0u;
    g_ui_ota_err          = 0u;
    g_ui_ota_ver[0]       = 0u;
    g_ota_prompt_set      = 0u;
    g_ota_active_sess     = s;
}

void mc_ota_set_policy(void *sess, const ReleasePolicy *pol, u8 board, u8 role, u32 counter) {
    OtaSession *s = (OtaSession *)sess;
    if (!s) return;
    if (pol) s->policy = *pol;
    else memset(&s->policy, 0, sizeof(s->policy));
    s->policy.board       = board;
    s->policy.role        = role;
    s->policy.min_counter = counter;
}

void mc_ota_sync_active_policy(const ReleasePolicy *pol) {
    OtaSession *s = (OtaSession *)g_ota_active_sess;
    if (!s || !pol) return;
    u8  board = s->policy.board;
    u8  role  = s->policy.role;
    u32 ctr   = s->policy.min_counter;
    s->policy = *pol;
    if (board != 0u) s->policy.board = board;
    if (role  != 0u) s->policy.role  = role;
    if (ctr > s->policy.min_counter) s->policy.min_counter = ctr;
}

void mc_ota_invalidate_active_trust(void) {
    OtaSession *s = (OtaSession *)g_ota_active_sess;
    if (!s || s->state == 2u) return;
    s->state = 0u;
    s->owner_id = 0u;
    s->env_len = 0u;
    s->env_total = 0u;
    s->has_release = 0u;
    s->received_cnt = 0u;
    g_ota_head_held = 0u;
    g_ui_ota_state = 0u;
    g_ui_ota_done = 0u;
    g_ui_ota_total = 0u;
    g_ui_ota_err = 0u;
    g_ui_ota_decision = 0u;
    g_ota_prompt_set = 0u;
    s->session_gen++;
}

void mc_ota_set_role(void *sess, u8 role) {
    OtaSession *s = (OtaSession *)sess;
    if (s) s->policy.role = role;
}

u32 mc_ota_get_state(const void *sess) {
    const OtaSession *s = (const OtaSession *)sess;
    return s ? s->state : 0u;
}

u32 mc_ota_get_received_cnt(const void *sess) {
    const OtaSession *s = (const OtaSession *)sess;
    return s ? s->received_cnt : 0u;
}

u8 mc_ota_get_board(const void *sess) {
    const OtaSession *s = (const OtaSession *)sess;
    return s ? s->policy.board : 0u;
}

u32 mc_ota_dispatch_active(u8 req_type, const u8 *in, u32 in_len, u8 *out, u32 out_cap) {
    if (!g_ota_active_sess) return 0u;
    return mc_ota_handle_req(g_ota_active_sess, req_type, in, in_len, out, out_cap);
}

u32 mc_ota_release_trusted(const u8 *env, u32 env_len) {
    const OtaSession *s = (const OtaSession *)g_ota_active_sess;
    if (!s || s->policy.roots_count == 0u) return 1u;
    ReleaseManifest m;
    if (!mc_release_parse_manifest(env, env_len, &m)) return 0u;
    /* Only the signature: the release may be for another board and older than ours */
    ReleasePolicy pol = s->policy;
    pol.owners_count = 0u;
    pol.board        = m.board;
    pol.role         = m.role;
    pol.min_counter  = 0u;
    return (mc_release_verify_envelope(env, env_len, &pol, &m) == OTA_ERR_OK) ? 1u : 0u;
}

u32 mc_ota_claim_owner(void *sess) {
    OtaSession *s = (OtaSession *)sess;
    if (s->state != 1u) return 0u;
    s->owner_id = s->session_gen;
    return s->session_gen;
}

u32 mc_ota_owns_session(const void *sess, u32 expected_gen) {
    const OtaSession *s = (const OtaSession *)sess;
    if (expected_gen == 0u || s->state != 1u) return 0u;
    return (s->session_gen == expected_gen && s->owner_id == expected_gen) ? 1u : 0u;
}

/* Local puller needs a write receipt; OTA_DATA remains fire-and-forget on the wire. */
u32 mc_ota_has_chunk(const void *sess, u32 expected_gen, u32 idx) {
    const OtaSession *s = (const OtaSession *)sess;
    return mc_ota_owns_session(sess, expected_gen) && idx < s->total_chunks &&
           (s->rx_bitmap[idx >> 3] & (u8)(1u << (idx & 7u)));
}

static void ota_raise_prompt(const u8 *sha32) {
    memcpy(g_ota_prompt_sha, sha32, 32u);
    g_ota_prompt_ms   = ota_now_ms();
    g_ota_prompt_set  = 1u;
    g_ui_ota_decision = OTA_DECISION_NONE;
    g_ui_ota_state    = OTA_UI_PROMPT;
}

/* 1 = no prompt needed, or the owner accepted exactly this image a short while ago */
static u32 ota_consent_ok(const u8 *sha32) {
    if (g_ui_ota_prompt_en == 0u || g_ui_ota_decision == OTA_DECISION_LOCAL) return 1u;
    return (g_ui_ota_decision == OTA_DECISION_ACCEPT && g_ota_prompt_set != 0u &&
            ota_memeq(g_ota_prompt_sha, sha32, 32u) &&
            (ota_now_ms() - g_ota_prompt_ms) < (u32)OTA_CONSENT_MS) ? 1u : 0u;
}

u32 mc_ota_handle_req(void *sess, u8 req_type, const u8 *in, u32 in_len, u8 *out, u32 out_cap) {
    OtaSession *s = (OtaSession *)sess;
    s->requests++;
    u8 src = g_ota_req_src;
    g_ota_req_src = (u8)OTA_SRC_NONE;

    if (s->state == 1u && req_type != (u8)REQ_TYPE_OTA_INFO && req_type != (u8)REQ_TYPE_OTA_STATUS) {
        if (src == g_ota_sess_src) {
            g_ota_sess_ms = ota_now_ms();
        } else if (src != (u8)OTA_SRC_SERIAL &&
                   /* the node's own background download never keeps its owner waiting */
                   !(g_ota_sess_src == (u8)OTA_SRC_PULL && req_type != (u8)REQ_TYPE_OTA_DATA) &&
                   (ota_now_ms() - g_ota_sess_ms) < (u32)OTA_SRC_IDLE_MS) {
            if (req_type == (u8)REQ_TYPE_OTA_DATA || out_cap < 3u) return 0u;
            out[0] = (u8)OTA_ERR_BUSY; out[1] = 0u; out[2] = 0u;
            return (req_type == (u8)REQ_TYPE_OTA_MANIFEST || req_type == (u8)REQ_TYPE_OTA_BEGIN) ? 3u : 1u;
        }
    }

    /* ---- REQ_TYPE_OTA_INFO (0xF5) ---- */
    if (req_type == (u8)REQ_TYPE_OTA_INFO) {
        if (out_cap < 37u) return 0u;
        u8 *p = out;
        *p++ = s->vt ? 1u : 0u;
        u32 cap = (s->vt && s->vt->capacity) ? s->vt->capacity(s->ctx) : 0u;
        mc_wr_le32(p, cap); p += 4u;

        const char *ver = k_ota_default_ver;
        if (s->vt && s->vt->fw_ver) ver = s->vt->fw_ver;
        else if (s->fw_version)     ver = s->fw_version;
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
            if (s == g_running_info.session && rcap == g_running_info.capacity) {
                run_len = g_running_info.length;
                memcpy(run_sha, g_running_info.prefix, sizeof(g_running_info.prefix));
            } else if (rcap != 0u) {
                run_len = ota_probe_running(s->vt, s->ctx, rcap, run_sha);
            }
            if (run_len == 0u) memset(run_sha, 0, 8u);
        }
        mc_wr_le32(p, run_len); p += 4u;
        memcpy(p, run_sha, 8u); p += 8u;
        *p++ = s->policy.board;
        *p++ = s->policy.role;
        mc_wr_le32(p, s->policy.min_counter); p += 4u;
        *p++ = (u8)s->policy.roots_count;
        *p++ = (u8)s->policy.owners_count;
        return (u32)(p - out);
    }

    /* ---- REQ_TYPE_OTA_MANIFEST (0xF6) ---- */
    if (req_type == (u8)REQ_TYPE_OTA_MANIFEST) {
        if (out_cap < 3u) return 0u;
        if (s->state == 2u) {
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
                s->env_len     = 0u;
                s->env_total   = (u16)total;
                s->has_release = 0u;
            }
            if (total == 0u || total > (u32)OTA_MAX_ENVELOPE || total != s->env_total) {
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
                        if (tmp_m.board != s->policy.board || tmp_m.role != s->policy.role) {
                            status = OTA_ERR_WRONG_TARGET;
                        } else if (s->policy.roots_count != 0u) {
                            status = mc_release_verify_envelope(s->env_buf, total, &s->policy, &tmp_m);
                            if (status != OTA_ERR_OK) {
                                g_ui_ota_err = status;
                                g_ui_ota_state = OTA_UI_ERROR;
                            }
                        }
                        if (status == OTA_ERR_OK) {
                            s->manifest    = tmp_m;
                            s->has_release = 1u;
                            memcpy(g_ui_ota_ver, tmp_m.version, 31u);
                            g_ui_ota_ver[31] = 0u;
                            g_ui_ota_total = tmp_m.image_len;
                            g_ui_ota_done  = 0u;
                            g_ui_ota_err   = 0u;
                            if (g_ui_ota_decision != OTA_DECISION_REJECT && !ota_consent_ok(tmp_m.image_sha256)) {
                                ota_raise_prompt(tmp_m.image_sha256);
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

        if (s->state == 2u) {
            err = OTA_ERR_INSTALLED;
            goto beg_err;
        }
        /* Validate all preconditions BEFORE tearing down any active session (H1) */
        if (!s->vt) { err = OTA_ERR_NO_TARGET; goto beg_err; }
        if (in_len < 38u) { err = OTA_ERR_BAD_PARAMS; goto beg_err; }

        u32 size = mc_rd_le32(in + 0u);
        if (g_ui_ota_decision == OTA_DECISION_REJECT) {
            g_ui_ota_decision = 0u;
            g_ota_prompt_set  = 0u;
            g_ui_ota_state = 0u;
            err = OTA_ERR_NO_SESSION;
            ui_err_update = 0u;
            goto beg_err;
        }
        if (!ota_consent_ok(in + 4u)) {
            g_ui_ota_total = size;
            g_ui_ota_done  = 0u;
            /* The version on the screen belongs to the manifest: never show it for another image */
            if (!s->has_release || !ota_memeq(s->manifest.image_sha256, in + 4u, 32u)) {
                memcpy(g_ui_ota_ver, "raw", 4u);
            }
            ota_raise_prompt(in + 4u);
            err = OTA_ERR_NO_SESSION;
            ui_err_update = 0u;
            goto beg_err;
        }

        u32 chunk_size = mc_rd_le16(in + 36u);
        if (chunk_size == 0u || chunk_size > 256u || (chunk_size & 3u) != 0u) {
            err = OTA_ERR_BAD_PARAMS; goto beg_err;
        }

        u8 flags = (in_len >= 39u) ? in[38] : 0u;
        if ((flags & ~(OTA_FLAG_ZLIB | OTA_FLAG_DELTA | OTA_FLAG_CRC32)) ||
            ((flags & OTA_FLAG_DELTA) && !(flags & OTA_FLAG_ZLIB))) {
            err = OTA_ERR_BAD_PARAMS; goto beg_err;
        }
        u32 expected = (flags & OTA_FLAG_DELTA) ? 79u :
                       ((flags & OTA_FLAG_ZLIB) ? 43u : ((in_len == 38u) ? 38u : 39u));
        if (in_len != expected) {
            /* LoRa encrypted admin payload has a 5-byte prefix and AES zero padding. */
            if (src != OTA_SRC_LORA || in_len != (((expected + 20u) & ~15u) - 5u)) {
                err = OTA_ERR_BAD_PARAMS; goto beg_err;
            }
            for (u32 i = expected; i < in_len; i++) {
                if (in[i] != 0u) { err = OTA_ERR_BAD_PARAMS; goto beg_err; }
            }
        }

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

        if (s->policy.roots_count != 0u && !s->has_release) { err = OTA_ERR_UNSIGNED; goto beg_err; }
        if (s->has_release) {
            if (s->manifest.board != s->policy.board || s->manifest.role != s->policy.role) {
                err = OTA_ERR_WRONG_TARGET; goto beg_err;
            }
            if (s->manifest.image_len != raw_size || !ota_memeq(s->manifest.image_sha256, in + 4u, 32u)) {
                err = OTA_ERR_HASH_MISMATCH;
                goto beg_err;
            }
        }

        u32 cap = s->vt->capacity(s->ctx) & ~4095u;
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

        u32 total_chunks = mc_udiv32(size - 1u, chunk_size) + 1u;
        if (total_chunks == 0u || total_chunks > OTA_MAX_CHUNKS_BMP) {
            err = OTA_ERR_BAD_PARAMS;
            goto beg_err;
        }

        /* All checks passed — atomically activate new session */
        g_ota_head_held = 0u;
        s->session_gen++;
        s->flags        = flags;
        s->raw_size     = raw_size;
        s->base_offset  = base_offset;
        s->base_len     = base_len;
        if (flags & OTA_FLAG_DELTA) memcpy(s->base_sha256, in + 47u, 32u);
        s->size         = size;
        s->chunk_size   = chunk_size;
        s->total_chunks = total_chunks;
        s->received_cnt = 0u;
        memcpy(s->exp_sha256, in + 4u, 32u);
        memset(s->rx_bitmap, 0, sizeof(s->rx_bitmap));
        memset(s->erased_bitmap, 0, sizeof(s->erased_bitmap));

        s->state    = 1u;
        s->owner_id = s->session_gen;
        g_ota_sess_src = src;
        g_ota_sess_ms  = ota_now_ms();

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
        if (s->state != 1u) return 0u;
        if (g_ui_ota_decision == OTA_DECISION_REJECT) {
            g_ui_ota_decision = 0u;
            s->state          = 0u;
            s->owner_id       = 0u;
            g_ui_ota_state    = 0u;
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

        /* The slot may still hold an older bootable image. Its first sector goes before any
         * byte of this transfer is written, also when chunk 0 comes late or never. */
        if (s->received_cnt == 0u) {
            if (!s->vt->erase(s->ctx, 0u, (u32)OTA_SECTOR_SIZE)) return 0u;
            if (s->base_offset == 0u) s->erased_bitmap[0] |= 1u;
        }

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
        if (!ota_img_write(s->vt, s->ctx, s->base_offset + off, wptr, wlen)) return 0u;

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
        if (s->state != 1u) {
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
        u32 st = s->state;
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
        if (!ota_img_release_head(s->vt, s->ctx)) { err = OTA_ERR_FLASH_ERROR; goto cm_err; }

        err = s->vt->activate_with(s->ctx, s->raw_size, allow_no_rb);
        if (err != OTA_ERR_OK) goto cm_err; /* keep session alive on NoRollbackSpace */

        s->state       = 2u;
        s->owner_id    = 0u;
        s->has_release = 0u;
        s->session_gen++;
        g_ui_ota_err      = 0u;
        g_ui_ota_decision = 0u;
        g_ota_prompt_set  = 0u;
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
        if (s->state != 2u) {
            s->state       = 0u;
            s->owner_id    = 0u;
            s->env_len     = 0u;
            s->has_release = 0u;
            g_ui_ota_state    = 0u;
            g_ui_ota_done     = 0u;
            g_ui_ota_total    = 0u;
            g_ui_ota_err      = 0u;
            g_ui_ota_decision = 0u;
            g_ota_prompt_set  = 0u;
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
void mc_fwstate_init(FwState *st) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->trial_slot = FWS_NO_TRIAL;
}

void mc_fwstate_start_trial(FwState *st, u8 trial_slot, u8 prev_slot) {
    if (!st) return;
    st->trial_slot   = trial_slot;
    st->prev_slot    = prev_slot;
    st->boots        = 0u;
    st->booted_slot  = trial_slot;
    st->write_locked = 0u;
    st->last_outcome = 0u;
}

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
