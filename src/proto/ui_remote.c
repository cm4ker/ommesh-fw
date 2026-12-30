/* ============================================================================
 * MeshCore Shared Freestanding C — Remote Screen State & Live Framebuffer Dump
 *
 * Exposes live display diagnostics across all 3 ISAs (ARM, RV32, Xtensa) and
 * all transports (USB, BLE, Wi-Fi TCP :5000, LoRa remote admin):
 *   - CLI: `screen` / `ui` / `screen next|prev|page N|wake|clear`
 *   - Binary MCEP v4 `0x70 0x05` (`MCEP_SUB_SCREEN`):
 *       * `[0x70, 0x05]` or `[0x70, 0x05, 0x00]`         -> Screen metadata + state
 *       * `[0x70, 0x05, 0x01, mode, y0, rows, off(2), n]` -> Rendered framebuffer band slice
 *       * `[0x70, 0x05, 0x03, act, arg]`                  -> Remote UI control + updated meta
 * ============================================================================ */

#include "mc_ui.h"
#include "mc_board.h"

typedef struct {
    u8 *out;
    u32 cap;
    u32 pos;
} UiFmtBuf;

static __attribute__((noinline)) void put_s(UiFmtBuf *f, const char *s) {
    if (!s) return;
    while (*s && f->pos < f->cap) f->out[f->pos++] = (u8)*s++;
}

static __attribute__((noinline)) void put_u(UiFmtBuf *f, u32 v) {
    char tmp[12];
    ui_fmt_u32(tmp, v);
    put_s(f, tmp);
}

static const char *ota_err_name(u32 err) {
    static const char * const k_names[20] = {
        [OTA_ERR_OK]                = "ok",
        [OTA_ERR_NO_TARGET]         = "no_target",
        [OTA_ERR_TOO_LARGE]         = "too_large",
        [OTA_ERR_BAD_PARAMS]        = "bad_params",
        [OTA_ERR_NO_SESSION]        = "no_session",
        [OTA_ERR_FLASH_ERROR]       = "flash_err",
        [OTA_ERR_INCOMPLETE]        = "incomplete",
        [OTA_ERR_HASH_MISMATCH]     = "hash_mismatch",
        [OTA_ERR_BAD_IMAGE]         = "bad_image",
        [OTA_ERR_BASE_MISMATCH]     = "base_mismatch",
        [OTA_ERR_UNSIGNED]          = "unsigned",
        [OTA_ERR_UNTRUSTED]         = "untrusted",
        [OTA_ERR_WRONG_TARGET]      = "wrong_target",
        [OTA_ERR_DOWNGRADE]         = "downgrade",
        [OTA_ERR_BAD_MANIFEST]      = "bad_manifest",
        [OTA_ERR_NOT_OWNER]         = "not_owner",
        [OTA_ERR_NO_ROOT]           = "no_root",
        [OTA_ERR_INSTALLED]         = "installed",
        [OTA_ERR_NO_ROLLBACK_SPACE] = "no_rb_space",
        [OTA_ERR_BUSY]              = "busy",
    };
    return (err < 20u && k_names[err]) ? k_names[err] : "err";
}

static const char *ota_state_name(u32 st) {
    static const char * const k_states[6] = {
        [OTA_UI_IDLE]      = "idle",
        [OTA_UI_PROMPT]    = "prompt",
        [OTA_UI_RECEIVING] = "rx",
        [OTA_UI_VERIFYING] = "verify",
        [OTA_UI_READY]     = "ready",
        [OTA_UI_ERROR]     = "ERR",
    };
    return (st < 6u && k_states[st]) ? k_states[st] : "?";
}

static u8 resolve_native_surface(const NodeState *node) {
#if defined(UI_FIXED_MODE)
    (void)node;
    return (u8)UI_FIXED_MODE;
#else
    const McBoardDesc *bd = mc_board_desc();
    u8 bid = node ? node->board_id : 0u;
    if (bd && (bid == 0u || bid == bd->board_id)) {
        switch (bd->disp_type) {
            case DISP_TYPE_ST7735:      return 1u; /* 160x80 RGB565 */
            case DISP_TYPE_ST7789:      return 2u; /* 240x135 RGB565 */
            case DISP_TYPE_SSD1681:     return 3u; /* 200x200 1-bit EPD */
            case DISP_TYPE_SSD1680:
            case DISP_TYPE_SSD1682_FC1: return 4u; /* 250x122 1-bit EPD */
            case DISP_TYPE_ILI9342:     return 5u; /* 320x240 RGB565 */
            default:                    return 0u; /* 128x64 1-bit OLED */
        }
    }
    if (bid == BOARD_T096) return 1u;                              /* 160x80 RGB565 */
    if (bid == BOARD_T114) return 2u;                              /* 240x135 RGB565 */
    if (bid == BOARD_TECHO) return 3u;                             /* 200x200 1-bit EPD */
    if (bid == BOARD_MESHPOCKET || bid == BOARD_HELTEC_PAPER) return 4u; /* 250x122 1-bit EPD */
    if (bid == BOARD_M5STACK_E22) return 5u;                       /* 320x240 RGB565 */
    return 0u;                                                     /* 128x64 1-bit OLED */
#endif
}

static void surface_geom(u8 mode, u16 *w, u16 *h, u16 *stride) {
#if defined(UI_FIXED_MODE)
    (void)mode;
    mode = (u8)UI_FIXED_MODE;
#endif
    switch (mode) {
        case 1u: *w = 160u; *h = 80u;  *stride = 320u; break;
        case 2u: *w = 240u; *h = 135u; *stride = 480u; break;
        case 3u: *w = 200u; *h = 200u; *stride = 25u;  break;
        case 4u: *w = 250u; *h = 122u; *stride = 32u;  break;
        case 5u: *w = 320u; *h = 240u; *stride = 640u; break;
        default: *w = 128u; *h = 64u;  *stride = 128u; break;
    }
}

u32 mc_ui_format_state(const NodeState *node, u8 *out, u32 cap) {
    if (!out || cap < 16u) return 0u;
    UiScreenSnapshot snap;
    mc_ui_get_snapshot(node, &snap);

    UiFmtBuf f = { out, cap, 0u };
    put_s(&f, "> screen=");
    put_s(&f, snap.screen_on ? "ON" : "OFF");

    put_s(&f, " page=");
    if (snap.page < UI_PAGE_OTA_STATUS) {
        put_u(&f, snap.page);
        put_s(&f, "/");
        put_u(&f, snap.page_cnt);
    } else if (snap.page == UI_PAGE_POWEROFF) {
        put_s(&f, "POWEROFF");
    } else if (snap.page == UI_PAGE_CATCHUP) {
        put_s(&f, "CATCHUP");
    } else if (snap.page == UI_PAGE_OTA_PROMPT) {
        put_s(&f, "OTA_PROMPT");
    } else if (snap.page == UI_PAGE_BLE_PIN) {
        put_s(&f, "BLE_PIN");
    } else {
        put_s(&f, "OTA");
    }

    if (node) {
        const char *title = ui_resolve_title(node, snap.is_comp, snap.page);
        if (title && title[0]) {
            put_s(&f, " (");
            put_s(&f, title);
            put_s(&f, ")");
        }
    }

    put_s(&f, " mode=");
    put_s(&f, (snap.ui_mode == UI_MODE_OFF) ? "off"
            : (snap.ui_mode == UI_MODE_MANUAL) ? "man" : "auto");

    put_s(&f, " ota=");
    put_s(&f, ota_state_name(snap.ota_state));
    if (snap.ota_state == OTA_UI_ERROR || snap.ota_err != 0u) {
        put_s(&f, "(");
        put_u(&f, snap.ota_err);
        put_s(&f, ":");
        put_s(&f, ota_err_name(snap.ota_err));
        put_s(&f, ")");
    }
    if (snap.ota_state != OTA_UI_IDLE) {
        const u8 *src = (const u8 *)mc_weak_ptr((void *)g_ui_ota_src);
        if (src && src[0]) {
            put_s(&f, " src=");
            put_s(&f, (const char *)src);
        }
        if (snap.ota_total != 0u) {
            put_s(&f, " ");
            put_u(&f, snap.ota_done);
            put_s(&f, "/");
            put_u(&f, snap.ota_total);
        }
        const u8 *ver = (const u8 *)mc_weak_ptr((void *)g_ui_ota_ver);
        if (ver && ver[0]) {
            put_s(&f, " ver=");
            put_s(&f, (const char *)ver);
        }
    }

    if (snap.pin_act) put_s(&f, " pin=1");
    if (snap.is_comp && snap.unread) {
        put_s(&f, " msg=");
        put_u(&f, snap.unread);
    }
    if (node && node->batt_mv != 0u) {
        char vb[16];
        ui_fmt_volts(vb, node->batt_mv, 0u);
        put_s(&f, " batt=");
        put_s(&f, vb);
    }
    return f.pos;
}

u32 mc_ui_cli_screen(const NodeState *node, const u8 *arg, u32 arg_len, u8 *out, u32 cap) {
    while (arg_len > 0u && (*arg == ' ' || *arg == '\t')) { arg++; arg_len--; }
    if (arg_len > 0u) {
        if (arg_len == 4u && memcmp(arg, "wake", 4u) == 0) {
            mc_ui_remote_ctl_action(node, 0u, 0u);
        } else if (arg_len == 4u && memcmp(arg, "next", 4u) == 0) {
            mc_ui_remote_ctl_action(node, 1u, 0u);
        } else if (arg_len == 4u && memcmp(arg, "prev", 4u) == 0) {
            mc_ui_remote_ctl_action(node, 2u, 0u);
        } else if (arg_len == 5u && memcmp(arg, "clear", 5u) == 0) {
            mc_ui_remote_ctl_action(node, 3u, 0u);
        } else if (arg_len >= 6u && memcmp(arg, "page ", 5u) == 0) {
            u32 p = 0u;
            for (u32 i = 5u; i < arg_len && arg[i] >= '0' && arg[i] <= '9'; i++) {
                p = p * 10u + (u32)(arg[i] - '0');
            }
            mc_ui_remote_ctl_action(node, 4u, p);
        }
    }
    return mc_ui_format_state(node, out, cap);
}

static u32 write_screen_meta(const NodeState *node, u8 *out, u32 out_cap) {
    if (out_cap < 25u) return 0u;
    UiScreenSnapshot snap;
    mc_ui_get_snapshot(node, &snap);

    u8 nmode = resolve_native_surface(node);
    u16 nw = 128u, nh = 64u, nstr = 128u;
    surface_geom(nmode, &nw, &nh, &nstr);

    out[0] = (u8)MCEP_OPCODE;
    out[1] = (u8)MCEP_SUB_SCREEN;
    out[2] = 0x00u; /* META */
    out[3] = snap.screen_on;
    out[4] = snap.ui_mode;
    out[5] = snap.page;
    out[6] = snap.page_cnt;
    out[7] = snap.ota_state;
    out[8] = snap.ota_err;
    out[9] = nmode;
    mc_wr_le16(out + 10u, nw);
    mc_wr_le16(out + 12u, nh);
    out[14] = snap.ota_chk;
    out[15] = (u8)((snap.pin_act ? 1u : 0u) | (snap.is_comp ? 2u : 0u) | (snap.has_st ? 4u : 0u));
    mc_wr_le32(out + 16u, snap.ota_done);
    mc_wr_le32(out + 20u, snap.ota_total);

    const char *title = node ? ui_resolve_title(node, snap.is_comp, snap.page) : "";
    u32 tlen = 0u;
    if (title) {
        while (title[tlen] != 0 && tlen < 32u && (25u + tlen) < out_cap) {
            out[25u + tlen] = (u8)title[tlen];
            tlen++;
        }
    }
    out[24] = (u8)tlen;
    return 25u + tlen;
}

u32 mc_ui_handle_screen_bin(const NodeState *node, const u8 *in, u32 in_len, u8 *out, u32 out_cap) {
    if (!in || !out || in_len < 2u || out_cap < 8u) return 0u;
    u8 kind = (in_len >= 3u) ? in[2] : 0u;

    /* kind=0: Screen metadata + state */
    if (kind == 0u) {
        return write_screen_meta(node, out, out_cap);
    }

    /* kind=3: Remote screen control (0=wake, 1=next, 2=prev, 3=clear, 4=set_page) */
    if (kind == 3u) {
        u32 act = (in_len >= 4u) ? (u32)in[3] : 0u;
        u32 arg = (in_len >= 5u) ? (u32)in[4] : 0u;
        mc_ui_remote_ctl_action(node, act, arg);
        return write_screen_meta(node, out, out_cap);
    }

    /* kind=1: Render surface band & return slice:
     *   in[3]    = surf_mode (0..5, or 0xFF = native)
     *   in[4]    = y0 (start row)
     *   in[5]    = rows (band height; ignored for mode 0 which always renders full 128x64)
     *   in[6..7] = byte_off (u16 LE offset within rendered band)
     *   in[8]    = max_len (<= 200) */
    if (kind == 1u && in_len >= 9u) {
        u8 mode = in[3];
        if (mode == 0xFFu) mode = resolve_native_surface(node);
#if defined(UI_FIXED_MODE)
        if (mode != (u8)UI_FIXED_MODE) return 0u;
#else
        if (mode > 5u) return 0u;
#endif

        u16 sw = 128u, sh = 64u, stride = 128u;
        surface_geom(mode, &sw, &sh, &stride);

        u32 y0       = (u32)in[4];
        u32 rows     = (u32)in[5];
        u32 byte_off = (u32)mc_rd_le16(in + 6u);
        u32 max_len  = (u32)in[8];
        if (out_cap <= 8u) return 0u;
        if (max_len > out_cap - 8u) max_len = out_cap - 8u;
        if (max_len > 200u) max_len = 200u;

        u8 band[1024] __attribute__((aligned(4)));
        u32 total_bytes = 0u;
        if (mode == 0u) {
            y0 = 0u;
            rows = 64u;
            total_bytes = 1024u;
        } else {
            if (y0 >= (u32)sh) return 0u;
            if (rows == 0u) rows = 1u;
            if (y0 + rows > (u32)sh) rows = (u32)sh - y0;
            /* Clamp rows so rows * stride <= 1024 without hardware divide */
            while (rows > 1u && rows * (u32)stride > sizeof(band)) rows--;
            total_bytes = rows * (u32)stride;
        }

        u32 ok = mc_ui_remote_render_band(node, mode, y0, rows, band);
        if (ok == 0u) return 0u;
        u32 chunk = 0u;
        if (byte_off < total_bytes) {
            chunk = total_bytes - byte_off;
            if (chunk > max_len) chunk = max_len;
        }

        out[0] = (u8)MCEP_OPCODE;
        out[1] = (u8)MCEP_SUB_SCREEN;
        out[2] = 0x01u;
        out[3] = mode;
        out[4] = (u8)y0;
        out[5] = (u8)rows;
        out[6] = (u8)chunk;
        out[7] = (u8)(ok ? 1u : 0u);
        if (chunk > 0u) memcpy(out + 8u, band + byte_off, chunk);
        return 8u + chunk;
    }

    return 0u;
}
