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

static void put_s(u8 *out, u32 cap, u32 *pos, const char *s) {
    if (!s) return;
    while (*s && *pos < cap) out[(*pos)++] = (u8)*s++;
}

static void put_u(u8 *out, u32 cap, u32 *pos, u32 v) {
    char tmp[12];
    ui_fmt_u32(tmp, v);
    put_s(out, cap, pos, tmp);
}

static const char *ota_err_name(u32 err) {
    switch (err) {
        case OTA_ERR_OK:                return "ok";
        case OTA_ERR_NO_TARGET:         return "no_target";
        case OTA_ERR_TOO_LARGE:         return "too_large";
        case OTA_ERR_BAD_PARAMS:        return "bad_params";
        case OTA_ERR_NO_SESSION:        return "no_session";
        case OTA_ERR_FLASH_ERROR:       return "flash_err";
        case OTA_ERR_INCOMPLETE:        return "incomplete";
        case OTA_ERR_HASH_MISMATCH:     return "hash_mismatch";
        case OTA_ERR_BAD_IMAGE:         return "bad_image";
        case OTA_ERR_BASE_MISMATCH:     return "base_mismatch";
        case OTA_ERR_UNSIGNED:          return "unsigned";
        case OTA_ERR_UNTRUSTED:         return "untrusted";
        case OTA_ERR_WRONG_TARGET:      return "wrong_target";
        case OTA_ERR_DOWNGRADE:         return "downgrade";
        case OTA_ERR_BAD_MANIFEST:      return "bad_manifest";
        case OTA_ERR_NOT_OWNER:         return "not_owner";
        case OTA_ERR_NO_ROLLBACK_SPACE: return "no_rb_space";
        case OTA_ERR_NO_ROOT:           return "no_root";
        case OTA_ERR_INSTALLED:         return "installed";
        case OTA_ERR_BUSY:              return "busy";
        default:                        return "err";
    }
}

static const char *ota_state_name(u32 st) {
    switch (st) {
        case OTA_UI_IDLE:      return "idle";
        case OTA_UI_RECEIVING: return "rx";
        case OTA_UI_VERIFYING: return "verify";
        case OTA_UI_READY:     return "ready";
        case OTA_UI_ERROR:     return "ERR";
        case OTA_UI_PROMPT:    return "prompt";
        default:               return "?";
    }
}

static u8 resolve_native_surface(const NodeState *node) {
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
}

static void surface_geom(u8 mode, u16 *w, u16 *h, u16 *stride) {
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

    u32 pos = 0u;
    put_s(out, cap, &pos, "> screen=");
    put_s(out, cap, &pos, snap.screen_on ? "ON" : "OFF");

    put_s(out, cap, &pos, " page=");
    if (snap.page < UI_PAGE_OTA_STATUS) {
        put_u(out, cap, &pos, snap.page);
        put_s(out, cap, &pos, "/");
        put_u(out, cap, &pos, snap.page_cnt);
    } else if (snap.page == UI_PAGE_POWEROFF) {
        put_s(out, cap, &pos, "POWEROFF");
    } else if (snap.page == UI_PAGE_CATCHUP) {
        put_s(out, cap, &pos, "CATCHUP");
    } else if (snap.page == UI_PAGE_OTA_PROMPT) {
        put_s(out, cap, &pos, "OTA_PROMPT");
    } else if (snap.page == UI_PAGE_BLE_PIN) {
        put_s(out, cap, &pos, "BLE_PIN");
    } else {
        put_s(out, cap, &pos, "OTA");
    }

    if (node) {
        const char *title = ui_resolve_title(node, snap.is_comp, snap.page);
        if (title && title[0]) {
            put_s(out, cap, &pos, " (");
            put_s(out, cap, &pos, title);
            put_s(out, cap, &pos, ")");
        }
    }

    put_s(out, cap, &pos, " mode=");
    put_s(out, cap, &pos, (snap.ui_mode == UI_MODE_OFF) ? "off"
                        : (snap.ui_mode == UI_MODE_MANUAL) ? "man" : "auto");

    put_s(out, cap, &pos, " ota=");
    put_s(out, cap, &pos, ota_state_name(snap.ota_state));
    if (snap.ota_state == OTA_UI_ERROR || snap.ota_err != 0u) {
        put_s(out, cap, &pos, "(");
        put_u(out, cap, &pos, snap.ota_err);
        put_s(out, cap, &pos, ":");
        put_s(out, cap, &pos, ota_err_name(snap.ota_err));
        put_s(out, cap, &pos, ")");
    }
    if (snap.ota_state != OTA_UI_IDLE) {
        const u8 *src = (const u8 *)mc_weak_ptr((void *)g_ui_ota_src);
        if (src && src[0]) {
            put_s(out, cap, &pos, " src=");
            put_s(out, cap, &pos, (const char *)src);
        }
        if (snap.ota_total != 0u) {
            put_s(out, cap, &pos, " ");
            put_u(out, cap, &pos, snap.ota_done);
            put_s(out, cap, &pos, "/");
            put_u(out, cap, &pos, snap.ota_total);
        }
        const u8 *ver = (const u8 *)mc_weak_ptr((void *)g_ui_ota_ver);
        if (ver && ver[0]) {
            put_s(out, cap, &pos, " ver=");
            put_s(out, cap, &pos, (const char *)ver);
        }
    }

    if (snap.pin_act) put_s(out, cap, &pos, " pin=1");
    if (snap.is_comp && snap.unread) {
        put_s(out, cap, &pos, " msg=");
        put_u(out, cap, &pos, snap.unread);
    }
    if (node && node->batt_mv != 0u) {
        char vb[16];
        ui_fmt_volts(vb, node->batt_mv, 0u);
        put_s(out, cap, &pos, " batt=");
        put_s(out, cap, &pos, vb);
    }
    return pos;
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
        if (mode > 5u) return 0u;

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
