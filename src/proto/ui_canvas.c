/* ============================================================================
 * MeshCore Shared Freestanding C — UI Canvas, Typography, Formatters & Widgets
 * Replaces arch/{arm,rv32,xtensa}/proto/ui/{ui_canvas,ui_format}.inc
 * ============================================================================ */

#include "mc_ui.h"

__attribute__((weak)) extern u32 mc_fwpull_is_ready(void);
__attribute__((weak)) extern const char *mc_mesh_get_neighbor_name(const u8 *pub32);

/* ============================================================================
 * 1. Clipped Pixel, Span & Rounded Geometry Primitives
 * ============================================================================ */

static inline u32 cv_is_rgb565(const CvCtx *ctx) {
    return ((ctx->flags & CV_F_RGB565) != 0u ||
            ctx->mode == 1u || ctx->mode == 2u || ctx->mode == 5u) ? 1u : 0u;
}

static inline u32 cv_is_epd(const CvCtx *ctx) {
    return ((ctx->flags & CV_F_EPD) != 0u ||
            ctx->mode == 3u || ctx->mode == 4u) ? 1u : 0u;
}

void ui_cv_hline(CvCtx *ctx, i32 x0, i32 x1_excl, i32 y, u32 col) {
    if (y < 0 || y < (i32)ctx->by0 || y >= (i32)ctx->by1) return;
    if (x0 < 0) x0 = 0;
    if (x1_excl > (i32)ctx->w) x1_excl = (i32)ctx->w;
    if (x0 >= x1_excl) return;

    u8 mode = ctx->mode;
    u8 *buf = ctx->buf;

    if (mode == 0u) {
        /* SSD1306 128x64 vertical pages: fb[(y>>3)*128 + x], bit (y&7) */
        u8 *row = buf + ((u32)(y >> 3) << 7);
        u8 bit = (u8)(1u << (y & 7));
        if (col) {
            for (i32 x = x0; x < x1_excl; x++) row[x] |= bit;
        } else {
            for (i32 x = x0; x < x1_excl; x++) row[x] &= (u8)~bit;
        }
    } else if (cv_is_rgb565(ctx)) {
        /* Modes 1, 2, 5: RGB565 Big-Endian (2 bytes/px) */
        u8 *p = buf + (u32)(y - (i32)ctx->by0) * ctx->stride + ((u32)x0 << 1);
        u8 hi = (u8)(col >> 8);
        u8 lo = (u8)(col & 0xFFu);
        for (i32 x = x0; x < x1_excl; x++) {
            p[0] = hi;
            p[1] = lo;
            p += 2;
        }
    } else {
        /* Modes 3 & 4: E-Paper row-major MSB-left; col!=0 => INK (0), col==0 => PAPER (1) */
        u8 *row = buf + (u32)(y - (i32)ctx->by0) * ctx->stride;
        for (i32 x = x0; x < x1_excl; x++) {
            u32 byte_idx = (u32)x >> 3;
            u8 mask = (u8)(0x80u >> (x & 7));
            if (col) row[byte_idx] &= (u8)~mask;
            else     row[byte_idx] |= mask;
        }
    }
}

void ui_cv_pset(CvCtx *ctx, i32 x, i32 y, u32 col) {
    ui_cv_hline(ctx, x, x + 1, y, col);
}

void ui_cv_fill_rect(CvCtx *ctx, i32 x, i32 y, i32 w, i32 h, u32 col) {
    if (w <= 0 || h <= 0) return;
    i32 y0 = y;
    i32 y1 = y + h;
    if (y0 < (i32)ctx->by0) y0 = (i32)ctx->by0;
    if (y1 > (i32)ctx->by1) y1 = (i32)ctx->by1;
    for (i32 cy = y0; cy < y1; cy++) {
        ui_cv_hline(ctx, x, x + w, cy, col);
    }
}

void ui_cv_round_fill(CvCtx *ctx, i32 x, i32 y, i32 w, i32 h, u32 col) {
    if (w < 4 || h < 4) {
        ui_cv_fill_rect(ctx, x, y, w, h, col);
        return;
    }
    for (i32 row = 0; row < h; row++) {
        i32 inset = 0;
        if (row == 0 || row == h - 1) {
            inset = (h >= 16) ? 2 : 1;
        } else if (h >= 16 && (row == 1 || row == h - 2)) {
            inset = 1;
        }
        ui_cv_hline(ctx, x + inset, x + w - inset, y + row, col);
    }
}

void ui_cv_stroke_round(CvCtx *ctx, i32 x, i32 y, i32 w, i32 h, u32 col) {
    if (w < 3 || h < 3) return;
    ui_cv_hline(ctx, x + 1, x + w - 1, y, col);
    ui_cv_hline(ctx, x + 1, x + w - 1, y + h - 1, col);
    ui_cv_fill_rect(ctx, x, y + 1, 1, h - 2, col);
    ui_cv_fill_rect(ctx, x + w - 1, y + 1, 1, h - 2, col);
}

/* ============================================================================
 * 2. UTF-8 Typography (5x7 + Scale2x, Proportional 8x11) + Word Wrap
 * ============================================================================ */

static u32 cv_8x11_tight_w(const u8 *g11, u32 is_digit) {
    u8 mask = 0u;
    for (u32 r = 0u; r < 11u; r++) mask |= g11[r];
    if (mask == 0u) return 3u;
    u32 w = 0u;
    for (u32 c = 0u; c < 8u; c++) {
        if (mask & (u8)(0x80u >> c)) w = c + 1u;
    }
    if (is_digit && w < 5u) w = 5u;
    return w;
}

static const char *cv_next_glyph_ex(const char *s, u8 font,
                                    const u8 **out_glyph, u32 *out_gw, u32 *out_adv) {
    u32 is8 = (font == UI_FONT_8X11) ? 1u : 0u;
    while (1) {
        u8 b0 = (u8)*s;
        if (b0 == 0u) {
            *out_glyph = NULL;
            *out_gw = 0u;
            *out_adv = 0u;
            return s;
        }
        s++;

        if (b0 == 0xD0u) {
            u8 b1 = (u8)*s;
            if (b1 == 0u) goto unk;
            s++;
            if (b1 == 0x81u) {
                const u8 *g = is8 ? (k_ui_font_cyr_8x11 + 32u * 11u)
                                  : (k_ui_font_cyr_5x7 + 32u * 5u);
                u32 gw = is8 ? cv_8x11_tight_w(g, 0u) : 5u;
                *out_glyph = g; *out_gw = gw; *out_adv = gw + 1u;
                return s;
            }
            if (b1 >= 0x90u && b1 <= 0xAFu) {
                u32 idx = (u32)(b1 - 0x90u);
                const u8 *g = is8 ? (k_ui_font_cyr_8x11 + idx * 11u)
                                  : (k_ui_font_cyr_5x7 + idx * 5u);
                u32 gw = is8 ? cv_8x11_tight_w(g, 0u) : 5u;
                *out_glyph = g; *out_gw = gw; *out_adv = gw + 1u;
                return s;
            }
            if (b1 >= 0xB0u && b1 <= 0xBFu) {
                u32 idx = (u32)(b1 - 0xB0u);
                const u8 *g = is8 ? (k_ui_font_cyr_lo_8x11 + idx * 11u)
                                  : (k_ui_font_cyr_lo_5x7 + idx * 5u);
                u32 gw = is8 ? cv_8x11_tight_w(g, 0u) : 5u;
                *out_glyph = g; *out_gw = gw; *out_adv = gw + 1u;
                return s;
            }
            goto unk;
        }
        if (b0 == 0xD1u) {
            u8 b1 = (u8)*s;
            if (b1 == 0u) goto unk;
            s++;
            if (b1 == 0x91u) {
                const u8 *g = is8 ? (k_ui_font_cyr_lo_8x11 + 32u * 11u)
                                  : (k_ui_font_cyr_lo_5x7 + 32u * 5u);
                u32 gw = is8 ? cv_8x11_tight_w(g, 0u) : 5u;
                *out_glyph = g; *out_gw = gw; *out_adv = gw + 1u;
                return s;
            }
            if (b1 >= 0x80u && b1 <= 0x8Fu) {
                u32 idx = (u32)(b1 - 0x80u + 16u);
                const u8 *g = is8 ? (k_ui_font_cyr_lo_8x11 + idx * 11u)
                                  : (k_ui_font_cyr_lo_5x7 + idx * 5u);
                u32 gw = is8 ? cv_8x11_tight_w(g, 0u) : 5u;
                *out_glyph = g; *out_gw = gw; *out_adv = gw + 1u;
                return s;
            }
            goto unk;
        }
        if (b0 == 0xC2u) {
            u8 b1 = (u8)*s;
            if (b1 == 0u) goto unk;
            s++;
            if (b1 == 0xB7u) {
                const u8 *g = is8 ? k_ui_glyph_middot_8x11 : k_ui_glyph_middot_5x7;
                u32 gw = is8 ? cv_8x11_tight_w(g, 0u) : 3u;
                *out_glyph = g; *out_gw = gw; *out_adv = gw + 1u;
                return s;
            }
            goto unk;
        }
        if (b0 == 0xE2u) {
            u8 b1 = (u8)s[0];
            u8 b2 = b1 ? (u8)s[1] : 0u;
            for (u32 i = 0u; i < 2u && (((u8)*s) & 0xC0u) == 0x80u; i++) s++;
            /* Skip invisible zero-width joiners/spaces (U+200B..U+200D) */
            if (b1 == 0x80u && b2 >= 0x8Bu && b2 <= 0x8Du) continue;
            /* Horizontal ellipsis U+2026 */
            if (b1 == 0x80u && b2 == 0xA6u) {
                const u8 *g = is8 ? k_ui_glyph_ellipsis_8x11 : k_ui_glyph_ellipsis_5x7;
                u32 gw = is8 ? cv_8x11_tight_w(g, 0u) : 5u;
                *out_glyph = g; *out_gw = gw; *out_adv = gw + 1u;
                return s;
            }
            /* En-dash U+2013 / Em-dash U+2014 */
            if (b1 == 0x80u && (b2 == 0x93u || b2 == 0x94u)) {
                const u8 *g = is8 ? k_ui_glyph_emdash_8x11 : (k_ui_font_ascii_5x7 + (u32)('-' - 0x20u) * 5u);
                u32 gw = is8 ? cv_8x11_tight_w(g, 0u) : 5u;
                *out_glyph = g; *out_gw = gw; *out_adv = gw + 1u;
                return s;
            }
            const u8 *g = is8 ? k_ui_glyph_middot_8x11 : k_ui_glyph_middot_5x7;
            u32 gw = is8 ? cv_8x11_tight_w(g, 0u) : 3u;
            *out_glyph = g; *out_gw = gw; *out_adv = gw + 1u;
            return s;
        }
        if (b0 >= 0xF0u && b0 <= 0xF7u) {
            u8 b1 = (u8)s[0];
            u8 b2 = b1 ? (u8)s[1] : 0u;
            u8 b3 = (b1 && b2) ? (u8)s[2] : 0u;
            for (u32 i = 0u; i < 3u && (((u8)*s) & 0xC0u) == 0x80u; i++) s++;
            /* Skip emoji skin-tone modifiers (U+1F3FB..U+1F3FF) */
            if (b0 == 0xF0u && b1 == 0x9Fu && b2 == 0x8Fu && b3 >= 0xBBu && b3 <= 0xBFu) continue;
            const u8 *g = is8 ? k_ui_glyph_flame_8x11 : k_ui_glyph_flame_5x7;
            u32 gw = is8 ? cv_8x11_tight_w(g, 0u) : 5u;
            *out_glyph = g; *out_gw = gw; *out_adv = gw + 1u;
            return s;
        }
        if (b0 >= 0xE0u && b0 <= 0xEFu) {
            u8 b1 = (u8)s[0];
            u8 b2 = b1 ? (u8)s[1] : 0u;
            for (u32 i = 0u; i < 2u && (((u8)*s) & 0xC0u) == 0x80u; i++) s++;
            /* Skip Unicode variation selectors U+FE0E / U+FE0F */
            if (b0 == 0xEFu && b1 == 0xB8u && (b2 == 0x8Eu || b2 == 0x8Fu)) continue;
            goto unk;
        }
        if (b0 >= 0x20u && b0 <= 0x7Eu) {
            u32 idx = (u32)(b0 - 0x20u);
            if (is8) {
                const u8 *g = k_ui_font_ascii_8x11 + idx * 11u;
                u32 is_dig = (b0 >= '0' && b0 <= '9') ? 1u : 0u;
                u32 gw = (b0 == ' ') ? 3u : cv_8x11_tight_w(g, is_dig);
                *out_glyph = g; *out_gw = gw; *out_adv = gw + 1u;
                return s;
            }
            u32 adv = (b0 == ' ' || b0 == '.' || b0 == ':' || b0 == '!' || b0 == ',') ? 4u : 6u;
            *out_glyph = k_ui_font_ascii_5x7 + idx * 5u;
            *out_gw = adv - 1u;
            *out_adv = adv;
            return s;
        }

    unk:
        if (is8) {
            const u8 *g = k_ui_font_ascii_8x11 + 31u * 11u; /* '?' */
            u32 gw = cv_8x11_tight_w(g, 0u);
            *out_glyph = g; *out_gw = gw; *out_adv = gw + 1u;
        } else {
            *out_glyph = k_ui_font_ascii_5x7 + 31u * 5u; /* '?' */
            *out_gw = 5u; *out_adv = 6u;
        }
        return s;
    }
}

u32 ui_cv_utf8_width_st(const char *s, UiStyle st) {
    if (!s) return 0u;
    u32 sc = st.scale ? (u32)st.scale : 1u;
    u32 total = 0u, count = 0u;
    const u8 *g = NULL;
    u32 gw = 0u, adv = 0u;
    while (1) {
        s = cv_next_glyph_ex(s, st.font, &g, &gw, &adv);
        if (!g) break;
        total += adv;
        count++;
    }
    if (count > 0u) total -= 1u;
    return total * sc;
}

u32 ui_cv_utf8_width(const char *s, u32 scale) {
    UiStyle st = { UI_FONT_5X7, (u8)(scale ? scale : 1u) };
    return ui_cv_utf8_width_st(s, st);
}

static inline u32 gl_bit(const u8 *g, i32 col, i32 row) {
    if (col < 0 || col >= 5 || row < 0 || row >= 7) return 0;
    return (u32)((g[col] >> row) & 1u);
}

void ui_cv_draw_glyph(CvCtx *ctx, i32 x, i32 y, const u8 *glyph5, u32 col) {
    u32 sc = ctx->scale ? ctx->scale : 1u;
    if (y + (i32)(7u * sc) <= (i32)ctx->by0 || y >= (i32)ctx->by1) return;

    if (sc == 1u) {
        for (i32 c = 0; c < 5; c++) {
            u8 bits = glyph5[c];
            if (!bits) continue;
            for (i32 r = 0; r < 7; r++) {
                if ((bits >> r) & 1u) ui_cv_pset(ctx, x + c, y + r, col);
            }
        }
        return;
    }

    i32 isc = (i32)sc;
    for (i32 c = 0; c < 5; c++) {
        for (i32 r = 0; r < 7; r++) {
            i32 px = x + c * isc;
            i32 py = y + r * isc;
            if (gl_bit(glyph5, c, r)) {
                ui_cv_fill_rect(ctx, px, py, isc, isc, col);
            } else {
                /* Scale2x diagonal corner smoothing */
                u32 l = gl_bit(glyph5, c - 1, r);
                u32 ri = gl_bit(glyph5, c + 1, r);
                u32 u = gl_bit(glyph5, c, r - 1);
                u32 d = gl_bit(glyph5, c, r + 1);
                if (l && u && !gl_bit(glyph5, c - 1, r - 1)) ui_cv_pset(ctx, px, py, col);
                if (ri && u && !gl_bit(glyph5, c + 1, r - 1)) ui_cv_pset(ctx, px + isc - 1, py, col);
                if (l && d && !gl_bit(glyph5, c - 1, r + 1)) ui_cv_pset(ctx, px, py + isc - 1, col);
                if (ri && d && !gl_bit(glyph5, c + 1, r + 1)) ui_cv_pset(ctx, px + isc - 1, py + isc - 1, col);
            }
        }
    }
}

static void ui_cv_draw_glyph_8x11(CvCtx *ctx, i32 x, i32 y, const u8 *glyph11, u32 col) {
    u32 sc = ctx->scale ? ctx->scale : 1u;
    if (y + (i32)(11u * sc) <= (i32)ctx->by0 || y >= (i32)ctx->by1) return;

    if (sc == 1u) {
        for (i32 r = 0; r < 11; r++) {
            i32 py = y + r;
            if (py < (i32)ctx->by0 || py >= (i32)ctx->by1) continue;
            u8 bits = glyph11[r];
            for (i32 c = 0; bits != 0u; c++, bits = (u8)(bits << 1)) {
                if (bits & 0x80u) ui_cv_pset(ctx, x + c, py, col);
            }
        }
        return;
    }

    i32 isc = (i32)sc;
    for (i32 r = 0; r < 11; r++) {
        u8 bits = glyph11[r];
        if (!bits) continue;
        i32 py = y + r * isc;
        for (i32 c = 0; bits != 0u; c++, bits = (u8)(bits << 1)) {
            if (bits & 0x80u) ui_cv_fill_rect(ctx, x + c * isc, py, isc, isc, col);
        }
    }
}

i32 ui_cv_text_col(CvCtx *ctx, i32 x, i32 y, const char *s, u32 col) {
    if (!s) return x;
    u32 sc = ctx->scale ? ctx->scale : 1u;
    u8 font = ctx->font;
    i32 xmax = (i32)ctx->xmax;
    const u8 *g = NULL;
    u32 gw = 0u, adv = 0u;
    while (1) {
        s = cv_next_glyph_ex(s, font, &g, &gw, &adv);
        if (!g) break;
        if (x + (i32)(gw * sc) > xmax) break;
        if (font == UI_FONT_8X11) ui_cv_draw_glyph_8x11(ctx, x, y, g, col);
        else                      ui_cv_draw_glyph(ctx, x, y, g, col);
        x += (i32)(adv * sc);
    }
    return x;
}

i32 ui_cv_text_col_trunc(CvCtx *ctx, i32 x, i32 y, const char *s, u32 col) {
    if (!s) return x;
    UiStyle st = ui_cv_get_style(ctx);
    i32 avail = (i32)ctx->xmax - x;
    if (avail <= 0) return x;
    if ((i32)ui_cv_utf8_width_st(s, st) <= avail) {
        return ui_cv_text_col(ctx, x, y, s, col);
    }
    const char *ell = "\xE2\x80\xA6"; /* U+2026 ellipsis */
    i32 ell_w = (i32)ui_cv_utf8_width_st(ell, st);
    if (ell_w > avail) return ui_cv_text_col(ctx, x, y, s, col);

    u32 sc = st.scale;
    i32 lim = x + avail - ell_w;
    const u8 *g = NULL;
    u32 gw = 0u, adv = 0u;
    while (1) {
        s = cv_next_glyph_ex(s, st.font, &g, &gw, &adv);
        if (!g) break;
        if (x + (i32)(adv * sc) > lim) break;
        if (st.font == UI_FONT_8X11) ui_cv_draw_glyph_8x11(ctx, x, y, g, col);
        else                         ui_cv_draw_glyph(ctx, x, y, g, col);
        x += (i32)(adv * sc);
    }
    return ui_cv_text_col(ctx, x, y, ell, col);
}

i32 ui_cv_text_fg(CvCtx *ctx, i32 x, i32 y, const char *s) {
    return ui_cv_text_col(ctx, x, y, s, ctx->fg);
}

void ui_cv_right_col(CvCtx *ctx, i32 x_right, i32 y, const char *s, u32 col) {
    u32 w = ui_cv_utf8_width_st(s, ui_cv_get_style(ctx));
    i32 x = x_right - (i32)w;
    if (x < 0) x = 0;
    u16 saved = ctx->xmax;
    ctx->xmax = (u16)x_right;
    ui_cv_text_col(ctx, x, y, s, col);
    ctx->xmax = saved;
}

void ui_cv_center_col(CvCtx *ctx, i32 cx, i32 y, const char *s, u32 col) {
    u32 w = ui_cv_utf8_width_st(s, ui_cv_get_style(ctx));
    i32 x = cx - (i32)(w >> 1);
    if (x < 0) x = 0;
    ui_cv_text_col(ctx, x, y, s, col);
}

void ui_cv_kv_row(CvCtx *ctx, i32 x0, i32 x1, i32 y, const char *lbl, const char *val) {
    UiStyle st = ui_cv_get_style(ctx);
    ui_cv_right_col(ctx, x1, y, val, ctx->fg);
    u32 vw = ui_cv_utf8_width_st(val, st);
    i32 lim = x1 - (i32)vw - ((ui_style_cap_h(st) >= 12u) ? 6 : 4);
    if (lim < x0) lim = x0;
    u16 saved = ctx->xmax;
    ctx->xmax = (u16)lim;
    ui_cv_text_col_trunc(ctx, x0, y, lbl, ctx->dim);
    ctx->xmax = saved;
}

static u32 cv_wrap_core(CvCtx *ctx, i32 x, i32 y, i32 max_w, UiStyle st,
                        u32 line_step, u32 max_lines, const char *text,
                        u32 add_ellipsis, u32 *out_overflow, const char **out_next) {
    char line_buf[128];
    u32 line_idx = 0;
    u32 sc = st.scale ? (u32)st.scale : 1u;
    if (out_overflow) *out_overflow = 0u;
    if (out_next) *out_next = NULL;
    if (!text) return 0u;

    while (line_idx < max_lines) {
        while (*text == ' ' || *text == '\r') text++;
        if (*text == '\0') break;
        if (*text == '\n') {
            text++;
            y += (i32)line_step;
            line_idx++;
            continue;
        }

        const char *scan = text;
        const char *last_sp = NULL;
        const char *fit = text;
        const char *end_p = text;
        const char *next_start = text;
        i32 cur_w = 0;

        while (1) {
            if (*scan == '\0') {
                end_p = scan;
                next_start = scan;
                break;
            }
            if (*scan == '\n') {
                end_p = scan;
                next_start = scan + 1;
                break;
            }
            if (*scan == ' ') last_sp = scan;

            const u8 *g = NULL;
            u32 gw = 0u, adv = 0u;
            const char *np = cv_next_glyph_ex(scan, st.font, &g, &gw, &adv);
            if (!g) {
                end_p = scan;
                next_start = scan;
                break;
            }
            i32 right_edge = cur_w + (i32)(gw * sc);
            if (right_edge > max_w) {
                if (line_idx + 1u < max_lines && last_sp != NULL) {
                    end_p = last_sp;
                    next_start = last_sp + 1;
                } else {
                    end_p = (fit == text) ? np : fit;
                    next_start = end_p;
                }
                break;
            }
            cur_w += (i32)(adv * sc);
            fit = np;
            scan = np;
        }

        const char *rem = next_start;
        while (*rem == ' ' || *rem == '\r' || *rem == '\n') rem++;
        u32 has_more = (*rem != '\0') ? 1u : 0u;

        if (ctx) {
            u32 len = (u32)(end_p - text);
            if (len > 120u) len = 120u;
            memcpy(line_buf, text, len);
            line_buf[len] = '\0';

            if (add_ellipsis && line_idx + 1u == max_lines && has_more) {
                u32 ell_w = ui_cv_utf8_width_st("...", st);
                while (len > 0u) {
                    u32 w = ui_cv_utf8_width_st(line_buf, st);
                    if (w + ell_w + sc <= (u32)max_w) break;
                    len--;
                    while (len > 0u && (((u8)line_buf[len]) & 0xC0u) == 0x80u) len--;
                    line_buf[len] = '\0';
                }
                while (len > 0u && line_buf[len - 1u] == ' ') line_buf[--len] = '\0';
                line_buf[len++] = '.';
                line_buf[len++] = '.';
                line_buf[len++] = '.';
                line_buf[len] = '\0';
            }

            u16 saved = ctx->xmax;
            i32 lim = x + max_w;
            if (lim > (i32)ctx->w) lim = (i32)ctx->w;
            ctx->xmax = (u16)lim;
            ui_cv_text_fg(ctx, x, y, line_buf);
            ctx->xmax = saved;
        }

        y += (i32)line_step;
        text = next_start;
        line_idx++;
    }

    while (*text == ' ' || *text == '\r' || *text == '\n') text++;
    if (*text != '\0') {
        if (out_overflow) *out_overflow = 1u;
        if (out_next) *out_next = text;
    }
    return line_idx;
}

u32 ui_cv_draw_wrapped_page(CvCtx *ctx, i32 x, i32 y, i32 max_w,
                            u32 line_step, u32 max_lines, const char *text,
                            u32 add_ellipsis, const char **out_next) {
    UiStyle st = ctx ? ui_cv_get_style(ctx) : (UiStyle){ UI_FONT_5X7, 1u };
    return cv_wrap_core(ctx, x, y, max_w, st, line_step, max_lines, text, add_ellipsis, NULL, out_next);
}

u32 ui_cv_draw_wrapped_ex(CvCtx *ctx, i32 x, i32 y, i32 max_w,
                          u32 line_step, u32 max_lines, const char *text,
                          u32 add_ellipsis) {
    return ui_cv_draw_wrapped_page(ctx, x, y, max_w, line_step, max_lines, text, add_ellipsis, NULL);
}

u32 ui_cv_draw_wrapped(CvCtx *ctx, i32 x, i32 y, i32 max_w,
                       u32 line_step, u32 max_lines, const char *text) {
    return ui_cv_draw_wrapped_ex(ctx, x, y, max_w, line_step, max_lines, text, 0u);
}

u32 ui_cv_fits_wrapped_st(const char *text, i32 max_w, UiStyle st, u32 max_lines) {
    u32 ovf = 0u;
    cv_wrap_core(NULL, 0, 0, max_w, st, 0u, max_lines, text, 0u, &ovf, NULL);
    return ovf ? 0u : 1u;
}

u32 ui_cv_fits_wrapped(const char *text, i32 max_w, u32 scale, u32 max_lines) {
    UiStyle st = { UI_FONT_5X7, (u8)(scale ? scale : 1u) };
    return ui_cv_fits_wrapped_st(text, max_w, st, max_lines);
}

/* ============================================================================
 * 3. Formatters & State Resolvers
 * ============================================================================ */

char *ui_fmt_chr(char *p, char c) {
    *p++ = c;
    *p = '\0';
    return p;
}

char *ui_fmt_cstr(char *p, const char *s) {
    while (*s) *p++ = *s++;
    *p = '\0';
    return p;
}

static char *ui_fmt_utf8_trunc(char *dst, const char *src, u32 max_bytes) {
    if (!src) { *dst = '\0'; return dst; }
    while (*src) {
        u8 b = (u8)*src;
        u32 clen = (b < 0xC0u) ? 1u : (b < 0xE0u) ? 2u : (b < 0xF0u) ? 3u : 4u;
        if (clen > max_bytes) break;
        max_bytes -= clen;
        for (u32 i = 0; i < clen; i++) *dst++ = *src++;
    }
    *dst = '\0';
    return dst;
}

char *ui_fmt_u32(char *p, u32 v) {
    char tmp[12];
    u32 n = 0;
    if (v == 0) {
        *p++ = '0';
        *p = '\0';
        return p;
    }
    while (v) {
        u32 rem = 0;
        v = mc_udivmod32(v, 10u, &rem);
        tmp[n++] = (char)('0' + rem);
    }
    while (n > 0) *p++ = tmp[--n];
    *p = '\0';
    return p;
}

char *ui_fmt_i32(char *p, i32 v) {
    if (v < 0) {
        *p++ = '-';
        return ui_fmt_u32(p, (u32)(-v));
    }
    return ui_fmt_u32(p, (u32)v);
}

static char *ui_fmt_2d(char *p, u32 v) {
    u32 rem = 0;
    u32 q = mc_udivmod32(v, 10u, &rem);
    *p++ = (char)('0' + q);
    *p++ = (char)('0' + rem);
    *p = '\0';
    return p;
}

char *ui_fmt_freq_mhz(char *p, u32 freq_hz) {
    u32 khz = mc_udiv32(freq_hz, 1000u);
    u32 frac = 0;
    u32 mhz = mc_udivmod32(khz, 1000u, &frac);
    p = ui_fmt_u32(p, mhz);
    if (frac == 0) return p;
    *p++ = '.';
    u32 r1 = 0, r2 = 0;
    u32 d0 = mc_udivmod32(frac, 100u, &r1);
    u32 d1 = mc_udivmod32(r1, 10u, &r2);
    *p++ = (char)('0' + d0);
    *p++ = (char)('0' + d1);
    *p++ = (char)('0' + r2);
    while (p[-1] == '0') p--;
    *p = '\0';
    return p;
}

char *ui_fmt_bw_khz(char *p, u32 bw_hz) {
    u32 tenth = mc_udiv32(bw_hz, 100u);
    u32 rem = 0;
    u32 khz = mc_udivmod32(tenth, 10u, &rem);
    p = ui_fmt_u32(p, khz);
    if (rem != 0) {
        *p++ = '.';
        *p++ = (char)('0' + rem);
        *p = '\0';
    }
    return p;
}

char *ui_fmt_ble_pin6(char *p) {
    u32 *pin_ptr = (u32 *)mc_weak_ptr((void *)&g_ui_ble_pin);
    u32 pin = pin_ptr ? *pin_ptr : 0u;
    u32 rem = 0;
    mc_udivmod32(pin, 1000000u, &rem);
    pin = rem;
    for (i32 i = 5; i >= 0; i--) {
        u32 d = 0;
        pin = mc_udivmod32(pin, 10u, &d);
        p[i >= 3 ? i + 1 : i] = (char)('0' + d);
    }
    p[3] = ' ';
    p[7] = '\0';
    return p + 7;
}

char *ui_fmt_volts(char *p, u32 mv, u32 space) {
    if (mv == 0) { *p = '\0'; return p; }
    u32 cv = mc_udiv32(mv + 5u, 10u);
    u32 rem = 0;
    u32 v = mc_udivmod32(cv, 100u, &rem);
    p = ui_fmt_u32(p, v);
    *p++ = '.';
    p = ui_fmt_2d(p, rem);
    if (space) *p++ = ' ';
    return ui_fmt_cstr(p, "\xD0\x92"); /* В */
}

char *ui_fmt_udeg(char *p, i32 udeg) {
    u32 u = (u32)udeg;
    if (udeg < 0) {
        *p++ = '-';
        u = (u32)(-udeg);
    }
    u32 frac = 0;
    u32 deg = mc_udivmod32(u, 1000000u, &frac);
    frac = mc_udiv32(frac, 10u); /* 5 decimal digits */
    p = ui_fmt_u32(p, deg);
    *p++ = '.';
    u32 div = 10000u;
    for (u32 i = 0; i < 5; i++) {
        u32 d = mc_udivmod32(frac, div, &frac);
        *p++ = (char)('0' + d);
        div = mc_udiv32(div, 10u);
    }
    *p = '\0';
    return p;
}

char *ui_fmt_uptime(char *p, u32 ms) {
    u32 mins = mc_udiv32(ms, 60000u);
    if (mins < 60u) {
        p = ui_fmt_u32(p, mins);
        return ui_fmt_cstr(p, "\xD0\xBC"); /* м */
    }
    if (mins < 1440u) {
        u32 rm = 0;
        u32 hrs = mc_udivmod32(mins, 60u, &rm);
        p = ui_fmt_u32(p, hrs);
        p = ui_fmt_cstr(p, "\xD1\x87 "); /* ч  */
        p = ui_fmt_u32(p, rm);
        return ui_fmt_cstr(p, "\xD0\xBC"); /* м */
    }
    u32 rem_m = 0;
    u32 days = mc_udivmod32(mins, 1440u, &rem_m);
    u32 hrs = mc_udiv32(rem_m, 60u);
    p = ui_fmt_u32(p, days);
    p = ui_fmt_cstr(p, "\xD0\xB4 "); /* д  */
    p = ui_fmt_u32(p, hrs);
    return ui_fmt_cstr(p, "\xD1\x87"); /* ч */
}

char *ui_fmt_hex(char *p, const u8 *src, u32 n) {
    static const char hex[] = "0123456789ABCDEF";
    for (u32 i = 0; i < n; i++) {
        *p++ = hex[src[i] >> 4];
        *p++ = hex[src[i] & 0x0Fu];
    }
    *p = '\0';
    return p;
}

static char *ui_fmt_snr_q4(char *p, i8 snr_x4) {
    i32 v = (i32)snr_x4;
    if (v > 0) *p++ = '+';
    else if (v < 0) { *p++ = '-'; v = -v; }
    u32 t = ((u32)v * 10u) >> 2;
    u32 rem = 0;
    u32 whole = mc_udivmod32(t, 10u, &rem);
    p = ui_fmt_u32(p, whole);
    *p++ = '.';
    *p++ = (char)('0' + rem);
    *p = '\0';
    return p;
}

static char *ui_fmt_permille_pct(char *p, u32 val) {
    u32 rem = 0;
    u32 whole = mc_udivmod32(val, 10u, &rem);
    p = ui_fmt_u32(p, whole);
    *p++ = '.';
    *p++ = (char)('0' + rem);
    *p++ = '%';
    *p = '\0';
    return p;
}

static char *ui_fmt_day_mon(char *p, u32 unix_day) {
    /* Howard Hinnant civil-from-days using 32-bit unsigned mc_udiv32 only */
    u32 z   = unix_day + 719468u;
    u32 era = mc_udiv32(z, 146097u);
    u32 doe = z - era * 146097u;
    u32 yoe = mc_udiv32(doe - mc_udiv32(doe, 1460u) + mc_udiv32(doe, 36524u)
                        - mc_udiv32(doe, 146096u), 365u);
    u32 doy = doe - (365u * yoe + (yoe >> 2) - mc_udiv32(yoe, 100u));
    u32 mp  = mc_udiv32(5u * doy + 2u, 153u);
    u32 day = doy - mc_udiv32(153u * mp + 2u, 5u) + 1u;
    u32 mon = (mp < 10u) ? (mp + 3u) : (mp - 9u);
    p = ui_fmt_2d(p, day);
    *p++ = '.';
    return ui_fmt_2d(p, mon);
}

char *ui_fmt_msg_ts_ex(char *p, const NodeState *node, u32 msg_ts, u32 compact) {
    if (msg_ts >= 1735689600u) { /* >= 2025-01-01 UTC: real Unix clock -> HH:MM or DD.MM HH:MM */
        const i32 *tzp = (const i32 *)mc_weak_ptr((void *)&g_comp_tz_sec);
        i32 tz = tzp ? *tzp : 0;
        u32 loc_msg = (tz >= 0) ? (msg_ts + (u32)tz) : (msg_ts - (u32)(-tz));
        u32 tod = 0u;
        u32 msg_day = mc_udivmod32(loc_msg, 86400u, &tod);
        u32 same_day = 1u;
        if (node && node->rtc_sec >= 1735689600u) {
            u32 loc_now = (tz >= 0) ? (node->rtc_sec + (u32)tz) : (node->rtc_sec - (u32)(-tz));
            u32 now_day = mc_udiv32(loc_now, 86400u);
            same_day = (msg_day == now_day) ? 1u : 0u;
        }
        if (!same_day) {
            p = ui_fmt_day_mon(p, msg_day);
            if (compact) return p;
            *p++ = ' ';
        }
        u32 rem = 0u;
        u32 hh = mc_udivmod32(tod, 3600u, &rem);
        u32 mm = mc_udiv32(rem, 60u);
        p = ui_fmt_2d(p, hh);
        *p++ = ':';
        return ui_fmt_2d(p, mm);
    }
    if (msg_ts == 0u || !node || node->rtc_sec == 0u || node->rtc_sec < msg_ts) {
        *p = '\0';
        return p;
    }
    /* If clock was synced after an unsynced message arrived, do not subtract
     * mismatched epochs (which would turn a fresh message into a multi-year age). */
    if (node->rtc_sec >= 1735689600u) {
        *p = '\0';
        return p;
    }
    u32 diff = node->rtc_sec - msg_ts;
    if (diff >= 86400u * 365u) {
        *p = '\0';
        return p;
    }
    if (diff < 60u) return ui_fmt_cstr(p, "<1\xD0\xBC"); /* <1м */
    if (compact) *p++ = '-';
    if (diff < 3600u) {
        p = ui_fmt_u32(p, mc_udiv32(diff, 60u));
        return ui_fmt_cstr(p, compact ? "\xD0\xBC" : "\xD0\xBC \xD0\xBD\xD0\xB0\xD0\xB7\xD0\xB0\xD0\xB4");
    }
    if (diff < 86400u) {
        p = ui_fmt_u32(p, mc_udiv32(diff, 3600u));
        return ui_fmt_cstr(p, compact ? "\xD1\x87" : "\xD1\x87 \xD0\xBD\xD0\xB0\xD0\xB7\xD0\xB0\xD0\xB4");
    }
    p = ui_fmt_u32(p, mc_udiv32(diff, 86400u));
    return ui_fmt_cstr(p, compact ? "\xD0\xB4" : "\xD0\xB4 \xD0\xBD\xD0\xB0\xD0\xB7\xD0\xB0\xD0\xB4");
}

char *ui_fmt_msg_ts(char *p, const NodeState *node, u32 msg_ts) {
    return ui_fmt_msg_ts_ex(p, node, msg_ts, 0u);
}

u32 ui_get_msg(u32 age_idx, const char **out_from, const char **out_text, u32 *out_ts) {
#if !defined(ROLE_REPEATER)
    u32 *cnt_p = (u32 *)mc_weak_ptr((void *)&g_ui_msg_count);
    u8  *ring  = (u8 *)mc_weak_ptr((void *)g_ui_msg_ring);
    if (cnt_p && ring) {
        u32 cnt = *cnt_p;
        if (cnt > 0) {
            u32 avail = (cnt > UI_MSG_RING_CAP) ? UI_MSG_RING_CAP : cnt;
            if (age_idx >= avail) return 0;
            u32 idx = (cnt - 1u - age_idx) & (UI_MSG_RING_CAP - 1u);
            const u8 *slot = ring + idx * UI_MSG_STRIDE;
            if (slot[UI_MSG_OFF_TEXT] == 0) return 0;
            *out_ts = mc_rd_le32(slot + UI_MSG_OFF_TS);
            *out_from = (const char *)(slot + UI_MSG_OFF_FROM);
            *out_text = (const char *)(slot + UI_MSG_OFF_TEXT);
            return avail;
        }
    }
    if (age_idx != 0) return 0;
    u8 *ltxt = (u8 *)mc_weak_ptr((void *)g_last_msg_text);
    if (!ltxt || ltxt[0] == 0) return 0;
    u8 *lfrm = (u8 *)mc_weak_ptr((void *)g_last_msg_from);
    u32 *lts = (u32 *)mc_weak_ptr((void *)&g_last_msg_ts);
    *out_text = (const char *)ltxt;
    *out_from = lfrm ? (const char *)lfrm : "";
    *out_ts = lts ? *lts : 0u;
    return 1;
#else
    (void)age_idx; (void)out_from; (void)out_text; (void)out_ts;
    return 0;
#endif
}

u32 ui_collect_neighbors(const NodeState *node, u8 *out_idx, u32 max_out) {
    if (!node) return 0u;
    u32 cnt = node->neighbor_count;
    if (cnt > NEIGHBOR_MAX) cnt = NEIGHBOR_MAX;
    u8 idx[NEIGHBOR_MAX];
    u32 n_valid = 0u;
    for (u32 i = 0u; i < cnt; i++) {
        if (node->neighbors[i].last_seen != 0u) {
            idx[n_valid++] = (u8)i;
        }
    }
    /* Sort descending by last_seen (most recent first), tie-break by highest signed SNR */
    for (u32 i = 1u; i < n_valid; i++) {
        u8 key = idx[i];
        u32 key_ts = node->neighbors[key].last_seen;
        i8  key_snr = node->neighbors[key].snr;
        u32 j = i;
        while (j > 0u) {
            const Neighbor *prev = &node->neighbors[idx[j - 1u]];
            if (prev->last_seen > key_ts) break;
            if (prev->last_seen == key_ts && prev->snr >= key_snr) break;
            idx[j] = idx[j - 1u];
            j--;
        }
        idx[j] = key;
    }
    u32 copy_n = (n_valid < max_out) ? n_valid : max_out;
    if (out_idx) {
        for (u32 i = 0u; i < copy_n; i++) out_idx[i] = idx[i];
    }
    return n_valid;
}

static const char *ui_resolve_nbr_name(const u8 *nbr) {
#if !defined(ROLE_REPEATER)
    u32 *ccnt_p = (u32 *)mc_weak_ptr((void *)&g_comp_contact_cnt);
    u8  *carr   = (u8 *)mc_weak_ptr((void *)g_comp_contacts);
    if (ccnt_p && carr) {
        u32 cnt = *ccnt_p;
        if (cnt > COMP_MAX_CONTACTS) cnt = COMP_MAX_CONTACTS;
        for (u32 i = 0; i < cnt; i++) {
            const u8 *c = carr + i * COMP_CONT_STRIDE_UI;
            if (memcmp(c, nbr, 8) == 0 && c[32] != 0) {
                return (const char *)(c + 32);
            }
        }
    }
#endif
    const char *(*gn)(const u8 *) =
        (const char *(*)(const u8 *))mc_weak_ptr((void *)mc_mesh_get_neighbor_name);
    if (gn) {
        const char *cached = gn(nbr);
        if (cached && cached[0] != '\0') return cached;
    }
    if (nbr[40] != 0) return (const char *)(nbr + 40);
    return NULL;
}

static char *ui_fmt_nbr_age_short(char *p, const NodeState *node, u32 last_seen) {
    if (!node || last_seen == 0u || node->rtc_sec < last_seen) return p;
    if (node->rtc_sec >= 1735689600u && last_seen < 1735689600u) return p;
    u32 diff = node->rtc_sec - last_seen;
    if (diff >= 86400u * 99u) return p;
    *p++ = ' ';
    if (diff < 60u) return ui_fmt_cstr(p, "<1\xD0\xBC"); /* <1м */
    if (diff < 3600u) {
        p = ui_fmt_u32(p, mc_udiv32(diff, 60u));
        return ui_fmt_cstr(p, "\xD0\xBC"); /* м */
    }
    if (diff < 86400u) {
        p = ui_fmt_u32(p, mc_udiv32(diff, 3600u));
        return ui_fmt_cstr(p, "\xD1\x87"); /* ч */
    }
    p = ui_fmt_u32(p, mc_udiv32(diff, 86400u));
    return ui_fmt_cstr(p, "\xD0\xB4"); /* д */
}

void ui_fmt_nbr_entry(const NodeState *node, u32 idx, char *buf_l, char *buf_r, u32 wide) {
    const u8 *nbr = (const u8 *)&node->neighbors[idx];
    const char *name = ui_resolve_nbr_name(nbr);

    if (name) {
        char *end = ui_fmt_utf8_trunc(buf_l, name, wide ? 18u : 14u);
        if (wide && (u32)(end - buf_l) <= 10u) {
            end = ui_fmt_cstr(end, " \xC2\xB7 #");
            ui_fmt_hex(end, nbr, 2);
        }
    } else {
        char *p = ui_fmt_cstr(buf_l, "#");
        ui_fmt_hex(p, nbr, 2);
    }

    char *pr = buf_r;
    if (wide) {
        pr = ui_fmt_u32(pr, nbr[38]);
        pr = ui_fmt_cstr(pr, "\xD1\x85 \xC2\xB7 "); /* х ·  */
    }
    pr = ui_fmt_snr_q4(pr, (i8)nbr[36]);
    ui_fmt_cstr(pr, " \xD0\xB4\xD0\x91"); /*  дБ */
}

void ui_fmt_nbr_entry_ex(const NodeState *node, u32 idx, u32 is_comp, u32 with_age,
                         char *buf_l, char *buf_r) {
    const Neighbor *nb = &node->neighbors[idx];
    const u8 *nbr = (const u8 *)nb;
    const char *name = ui_resolve_nbr_name(nbr);

    if (name) {
        ui_fmt_utf8_trunc(buf_l, name, 24u);
    } else {
        char *p = ui_fmt_cstr(buf_l, "#");
        ui_fmt_hex(p, nbr, 2);
    }

    char *pr = buf_r;
    if (is_comp && nb->hops != 0u) {
        pr = ui_fmt_u32(pr, nb->hops);
        pr = ui_fmt_cstr(pr, "\xD1\x85 ");
    }
    pr = ui_fmt_snr_q4(pr, nb->snr);
    pr = ui_fmt_cstr(pr, " \xD0\xB4\xD0\x91"); /*  дБ */
    if (with_age) ui_fmt_nbr_age_short(pr, node, nb->last_seen);
}

void ui_fmt_nbr_entry_paper(const NodeState *node, u32 idx, u32 is_comp, char *buf_l, char *buf_r) {
    ui_fmt_nbr_entry_ex(node, idx, is_comp, 1u, buf_l, buf_r);
}

char *ui_fmt_nbr_count_ru(char *p, u32 n) {
    p = ui_fmt_u32(p, n);
    u32 m100 = 0u, m10 = 0u;
    mc_udivmod32(n, 100u, &m100);
    mc_udivmod32(n, 10u, &m10);
    if (m100 >= 11u && m100 <= 14u) return ui_fmt_cstr(p, " \xD1\x81\xD0\xBE\xD1\x81\xD0\xB5\xD0\xB4\xD0\xB5\xD0\xB9"); /*  соседей */
    if (m10 == 1u)                  return ui_fmt_cstr(p, " \xD1\x81\xD0\xBE\xD1\x81\xD0\xB5\xD0\xB4"); /*  сосед */
    if (m10 >= 2u && m10 <= 4u)     return ui_fmt_cstr(p, " \xD1\x81\xD0\xBE\xD1\x81\xD0\xB5\xD0\xB4\xD0\xB0"); /*  соседа */
    return ui_fmt_cstr(p, " \xD1\x81\xD0\xBE\xD1\x81\xD0\xB5\xD0\xB4\xD0\xB5\xD0\xB9"); /*  соседей */
}

char *ui_fmt_noise(char *p, u32 with_unit) {
    p = ui_fmt_cstr(p, "\xD0\xA8\xD1\x83\xD0\xBC "); /* Шум  */
    const i16 *np = (const i16 *)mc_weak_ptr((void *)&g_ui_noise_dbm);
    i32 val = np ? (i32)(*np) : 0;
    if (val == 0) p = ui_fmt_cstr(p, "--");
    else          p = ui_fmt_i32(p, val);
    if (with_unit) p = ui_fmt_cstr(p, " \xD0\xB4\xD0\x91\xD0\xBC"); /*  дБм */
    return p;
}

char *ui_fmt_rssi_lbl(char *p, const NodeState *node, u32 wide) {
    const i16 *rp = (const i16 *)mc_weak_ptr((void *)&g_ui_last_rssi);
    i32 rssi = rp ? (i32)(*rp) : 0;
    if (rssi == 0 && node && node->neighbor_count > 0u) {
        u8 top_idx = 0u;
        if (ui_collect_neighbors(node, &top_idx, 1u) > 0u) {
            i32 ra = (i32)node->neighbors[top_idx].rssi;
            if (ra != 0) rssi = ra;
        }
    }
    if (rssi == 0) return ui_fmt_cstr(p, "RX / TX");
    p = ui_fmt_cstr(p, wide ? "RSSI " : "RSSI");
    p = ui_fmt_i32(p, rssi);
    return ui_fmt_cstr(p, wide ? " \xC2\xB7 RX/TX" : " RX/TX");
}

static u32 ui_calc_permille_u64(u64 num, u64 den) {
    if (den == 0u || num == 0u) return 0u;
    if (num >= den) return 1000u;
    while (den > 0xFFFFFFFFull) {
        num >>= 1;
        den >>= 1;
    }
    /* Shift-add *1000 avoids 64-bit mul/muluh on Xtensa dc232b; num < den <= 2^32-1 so no u64 overflow. */
    u64 scaled = ((num << 10) - (num << 4) - (num << 3)) + (den >> 1);
    u32 pm = mc_udiv64_32((u32)(scaled >> 32), (u32)scaled, (u32)den);
    return (pm > 1000u) ? 1000u : pm;
}

char *ui_fmt_rx_err_pct(char *p, const NodeState *node) {
    u32 crc = node ? node->err_count : 0u;
    u32 rx  = node ? node->rx_count  : 0u;
    u64 total = (u64)crc + (u64)rx;
    return ui_fmt_permille_pct(p, ui_calc_permille_u64((u64)crc, total));
}

char *ui_fmt_airtime_val(char *p) {
    const u32 *txp = (const u32 *)mc_weak_ptr((void *)&g_ui_air_tx_permille);
    const u32 *rxp = (const u32 *)mc_weak_ptr((void *)&g_ui_air_rx_permille);
    u32 tx = txp ? *txp : 0u;
    u32 rx = rxp ? *rxp : 0u;
    if (tx > 1000u) tx = 1000u;
    if (rx > 1000u) rx = 1000u;
    p = ui_fmt_permille_pct(p, tx);
    p = ui_fmt_cstr(p, " / ");
    return ui_fmt_permille_pct(p, rx);
}

char *ui_fmt_powersave_val(char *p, const NodeState *node) {
    if (!(node->flags & 2u)) return ui_fmt_cstr(p, "\xD0\xB2\xD1\x8B\xD0\xBA\xD0\xBB"); /* выкл */
    const u8 *sp = (const u8 *)mc_weak_ptr((void *)&g_ui_sleep_pct);
    u32 slp = sp ? (u32)(*sp) : 0u;
    if (slp == 0) return ui_fmt_cstr(p, "\xD0\xB2\xD0\xBA\xD0\xBB"); /* вкл */
    p = ui_fmt_cstr(p, "\xD0\xA1\xD0\xBE\xD0\xBD "); /* Сон  */
    p = ui_fmt_u32(p, slp);
    return ui_fmt_chr(p, '%');
}

char *ui_fmt_duty_val(char *p) {
    const u8 *dp = (const u8 *)mc_weak_ptr((void *)&g_ui_duty_pct);
    u32 d = dp ? (u32)(*dp) : 0u;
    if (d == 0) return ui_fmt_cstr(p, "\xD0\xB2\xD1\x8B\xD0\xBA\xD0\xBB");
    p = ui_fmt_u32(p, d);
    return ui_fmt_chr(p, '%');
}

u32 ui_gps_info(const NodeState *node, char *status_buf) {
    const u8 *vp = (const u8 *)mc_weak_ptr((void *)&g_ui_gps_valid);
    u8 valid = vp ? *vp : 0u;
    if (valid == 0xFFu) {
        ui_fmt_cstr(status_buf, "GPS \xD0\xB2\xD1\x8B\xD0\xBA\xD0\xBB"); /* GPS выкл */
        return 2;
    }
    if (valid == 1u) {
        const u8 *sp = (const u8 *)mc_weak_ptr((void *)&g_ui_gps_sats);
        u32 sats = sp ? (u32)(*sp) : 0u;
        if (sats != 0) {
            char *p = ui_fmt_u32(status_buf, sats);
            ui_fmt_cstr(p, " \xD1\x81\xD0\xBF\xD1\x83\xD1\x82\xD0\xBD. \xC2\xB7 3D"); /*  спутн. · 3D */
        } else {
            ui_fmt_cstr(status_buf, "\xD0\xA4\xD0\xB8\xD0\xBA\xD1\x81 3D"); /* Фикс 3D */
        }
        return 1;
    }
    if ((node->lat_udeg | node->lon_udeg) != 0) {
        ui_fmt_cstr(status_buf, "\xD0\x9F\xD0\xBE\xD0\xB8\xD1\x81\xD0\xBA (\xD0\xBF\xD0\xBE\xD1\x81\xD0\xBB.)"); /* Поиск (посл.) */
        return 3;
    }
    ui_fmt_cstr(status_buf, "\xD0\x9F\xD0\xBE\xD0\xB8\xD1\x81\xD0\xBA..."); /* Поиск... */
    return 0;
}

const char *ui_ota_info(u32 ota_state, u32 *done_out, u32 *total_out, const char **ver_out) {
    const u32 *dp = (const u32 *)mc_weak_ptr((void *)&g_ui_ota_done);
    const u32 *tp = (const u32 *)mc_weak_ptr((void *)&g_ui_ota_total);
    u32 done = dp ? *dp : 0u;
    u32 total = tp ? *tp : 0u;

    if (ota_state == OTA_UI_IDLE && total != 0) ota_state = OTA_UI_RECEIVING;
    if ((ota_state == OTA_UI_VERIFYING || ota_state == OTA_UI_READY) && done == 0) done = total;
    if (total != 0 && done > total) done = total;

    *done_out = done;
    *total_out = total;

    const u8 *vp = (const u8 *)mc_weak_ptr((void *)g_ui_ota_ver);
    *ver_out = (vp && vp[0] != 0) ? (const char *)vp : "ommesh-fw";

    switch (ota_state) {
        case OTA_UI_RECEIVING: return "\xD0\x9F\xD1\x80\xD0\xB8\xD1\x91\xD0\xBC..."; /* Приём... */
        case OTA_UI_VERIFYING: return "\xD0\x9F\xD1\x80\xD0\xBE\xD0\xB2\xD0\xB5\xD1\x80\xD0\xBA\xD0\xB0..."; /* Проверка... */
        case OTA_UI_READY:     return "\xD0\x9F\xD0\xB5\xD1\x80\xD0\xB5\xD0\xB7\xD0\xB0\xD0\xBF\xD1\x83\xD1\x81\xD0\xBA..."; /* Перезапуск... */
        case OTA_UI_ERROR:     return "\xD0\x9E\xD1\x88\xD0\xB8\xD0\xB1\xD0\xBA\xD0\xB0 OTA"; /* Ошибка OTA */
        default:               return "\xD0\x9D\xD0\xB5\xD1\x82 \xD0\xBE\xD0\xB1\xD0\xBD\xD0\xBE\xD0\xB2\xD0\xBB\xD0\xB5\xD0\xBD\xD0\xB8\xD0\xB9"; /* Нет обновлений */
    }
}

u32 mc_ui_ota_page_action(void) {
#if !defined(ROLE_REPEATER)
    const u32 *os_p = (const u32 *)mc_weak_ptr((void *)&g_ui_ota_state);
    u8 os = os_p ? (u8)(*os_p) : (u8)OTA_UI_IDLE;
    if (os == (u8)OTA_UI_READY) return UI_OTA_ACT_INSTALL;
    const u32 *tp = (const u32 *)mc_weak_ptr((void *)&g_ui_ota_total);
    if (os != (u8)OTA_UI_IDLE || (tp && *tp != 0u)) return UI_OTA_ACT_DISABLED;

    u32 (*ready_fn)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_fwpull_is_ready);
    if (ready_fn && ready_fn() != 0u) return UI_OTA_ACT_INSTALL;

    const u8 *cp = (const u8 *)mc_weak_ptr((void *)&g_ui_ota_chk);
    if (cp && *cp == (u8)OTA_CHK_CHECKING) return UI_OTA_ACT_DISABLED;
    return UI_OTA_ACT_CHECK;
#else
    return UI_OTA_ACT_DISABLED;
#endif
}

u32 ui_ota_chk_info(const char **out_top, const char **out_left, const char **out_right) {
#if !defined(ROLE_REPEATER)
    const u8 *cp = (const u8 *)mc_weak_ptr((void *)&g_ui_ota_chk);
    u8 chk = cp ? *cp : 0u;
    const u8 *sp = (const u8 *)mc_weak_ptr((void *)g_ui_ota_src);
    const char *src = (sp && sp[0]) ? (const char *)sp : NULL;
    const u8 *vp = (const u8 *)mc_weak_ptr((void *)g_ui_ota_ver);
    const char *ver = (vp && vp[0]) ? (const char *)vp : NULL;

    u32 act = mc_ui_ota_page_action();
    if (act == UI_OTA_ACT_INSTALL) {
        *out_top = "\xD0\x93\xD0\xBE\xD1\x82\xD0\xBE\xD0\xB2\xD0\xBE OTA"; /* Готово OTA */
        *out_left = "\xD0\x9D\xD0\xBE\xD0\xB2\xD0\xB0\xD1\x8F"; /* Новая */
        *out_right = ver ? ver : "OTA";
        return UI_OTA_ACT_INSTALL;
    }

    switch (chk) {
        case OTA_CHK_CHECKING:
            *out_top = "\xD0\x9F\xD1\x80\xD0\xBE\xD0\xB2\xD0\xB5\xD1\x80\xD0\xBA\xD0\xB0...";
            *out_left = "\xD0\x9A\xD0\xB0\xD0\xBD\xD0\xB0\xD0\xBB";
            *out_right = src ? src : "LoRa";
            return 0;
        case OTA_CHK_NO_ROOT:
            *out_top = "\xD0\x9D\xD0\xB5\xD1\x82 \xD0\xBA\xD0\xBB\xD1\x8E\xD1\x87\xD0\xB0";
            *out_left = "\xD0\x9A\xD0\xBB\xD1\x8E\xD1\x87";
            *out_right = "ota_root";
            return 1;
        case OTA_CHK_NO_RPTR:
            *out_top = "\xD0\x9D\xD0\xB5\xD1\x82 \xD1\x80\xD0\xB5\xD0\xBF\xD0\xB8\xD1\x82\xD0\xB5\xD1\x80\xD0\xBE\xD0\xB2";
            *out_left = "\xD0\xAD\xD1\x84\xD0\xB8\xD1\x80";
            *out_right = "0 \xD1\x85\xD0\xBE\xD0\xBF\xD0\xBE\xD0\xB2";
            return 1;
        case OTA_CHK_UP_TO_DATE:
            *out_top = "\xD0\x90\xD0\xBA\xD1\x82\xD1\x83\xD0\xB0\xD0\xBB\xD1\x8C\xD0\xBD\xD0\xBE";
            *out_left = src ? "\xD0\xA3\xD0\xB7\xD0\xB5\xD0\xBB" : NULL;
            *out_right = src;
            return 1;
        case OTA_CHK_NO_REPLY:
            *out_top = "\xD0\x9D\xD0\xB5\xD1\x82 \xD0\xBE\xD1\x82\xD0\xB2\xD0\xB5\xD1\x82\xD0\xB0";
            *out_left = "\xD0\xA3\xD0\xB7\xD0\xB5\xD0\xBB";
            *out_right = src ? src : "--";
            return 1;
        case OTA_CHK_FETCHING:
            *out_top = "\xD0\xA0\xD0\xB5\xD0\xBF\xD0\xB8\xD1\x82\xD0\xB5\xD1\x80 \xD0\xBA\xD0\xB0\xD1\x87\xD0\xB0\xD0\xB5\xD1\x82";
            *out_left = "\xD0\x9F\xD0\xBE\xD0\xB2\xD1\x82\xD0\xBE\xD1\x80";
            *out_right = "15 \xD1\x81\xD0\xB5\xD0\xBA";
            return 1;
        case OTA_CHK_UNAVAIL:
            *out_top = "\xD0\x9D\xD0\xB5\xD1\x82 \xD0\xB4\xD0\xBE\xD1\x81\xD1\x82\xD1\x83\xD0\xBF\xD0\xB0";
            *out_left = "\xD0\xA3\xD0\xB7\xD0\xB5\xD0\xBB";
            *out_right = src ? src : "\xD0\xBD\xD0\xB5\xD1\x82 OTA";
            return 1;
        case OTA_CHK_TOO_LARGE:
            *out_top = "\xD0\x92\xD0\xB5\xD0\xBB\xD0\xB8\xD0\xBA\xD0\xBE (LoRa)";
            *out_left = "\xD0\x9A\xD0\xB0\xD0\xBD\xD0\xB0\xD0\xBB";
            *out_right = "USB / BLE";
            return 1;
        case OTA_CHK_AVAILABLE:
            *out_top = "\xD0\x94\xD0\xBE\xD1\x81\xD1\x82\xD1\x83\xD0\xBF\xD0\xBD\xD0\xBE OTA";
            *out_left = "\xD0\x9D\xD0\xBE\xD0\xB2\xD0\xB0\xD1\x8F"; /* Новая */
            *out_right = ver ? ver : "USB / BLE";
            return 1;
        default:
            *out_top = "\xD0\x9D\xD0\xB5\xD1\x82 \xD0\xBE\xD0\xB1\xD0\xBD\xD0\xBE\xD0\xB2\xD0\xBB\xD0\xB5\xD0\xBD\xD0\xB8\xD0\xB9";
            *out_left = NULL;
            *out_right = NULL;
            return 1;
    }
#else
    *out_top = "\xD0\x9D\xD0\xB5\xD1\x82 \xD0\xBE\xD0\xB1\xD0\xBD\xD0\xBE\xD0\xB2\xD0\xBB\xD0\xB5\xD0\xBD\xD0\xB8\xD0\xB9";
    *out_left = NULL;
    *out_right = NULL;
    return 1;
#endif
}

const char *ui_adv_comp_sub(void) {
#if !defined(ROLE_REPEATER)
    const u8 *fp = (const u8 *)mc_weak_ptr((void *)&g_ui_adv_feedback);
    if (fp && *fp != 0) return "\xD0\x9E\xD1\x82\xD0\xBF\xD1\x80\xD0\xB0\xD0\xB2\xD0\xBB\xD0\xB5\xD0\xBD\xD0\xBE!"; /* Отправлено! */
#endif
    return "0 \xD1\x85\xD0\xBE\xD0\xBF\xD0\xBE\xD0\xB2"; /* 0 хопов */
}

char *ui_fmt_ota_right(char *p, u32 ota_state, u32 done, u32 total) {
    if (ota_state == OTA_UI_ERROR) {
        const u32 *ep = (const u32 *)mc_weak_ptr((void *)&g_ui_ota_err);
        u32 err = ep ? *ep : 0u;
        if (err == 0) return ui_fmt_cstr(p, "\xD0\xA1\xD0\xB1\xD0\xBE\xD0\xB9"); /* Сбой */
        p = ui_fmt_cstr(p, "\xD0\x9A\xD0\xBE\xD0\xB4 #"); /* Код # */
        return ui_fmt_u32(p, err);
    }
    u32 pct = 0;
    if (total != 0) {
        u64 num = mc_u64_mul((u64)done, 100ULL);
        pct = (u32)mc_u64_div(num, (u64)total);
        if (pct > 100u) pct = 100u;
    }
    p = ui_fmt_u32(p, pct);
    return ui_fmt_chr(p, '%');
}

const char *ui_resolve_title(const NodeState *node, u32 is_comp, u32 page_idx) {
    if (page_idx == UI_PAGE_POWEROFF)   return "\xD0\x9F\xD0\xB8\xD1\x82\xD0\xB0\xD0\xBD\xD0\xB8\xD0\xB5";
    if (page_idx == UI_PAGE_CATCHUP)    return "\xD0\x90\xD1\x80\xD1\x85\xD0\xB8\xD0\xB2";
    if (page_idx == UI_PAGE_OTA_PROMPT) return "\xD0\x97\xD0\xB0\xD0\xBF\xD1\x80\xD0\xBE\xD1\x81 OTA";
    if (page_idx == UI_PAGE_BLE_PIN)    return "Bluetooth \xC2\xB7 PIN";
    if (page_idx == UI_PAGE_OTA_STATUS) return "\xD0\x9E\xD0\xB1\xD0\xBD\xD0\xBE\xD0\xB2\xD0\xBB\xD0\xB5\xD0\xBD\xD0\xB8\xD0\xB5 \xD0\x9F\xD0\x9E";
    if (page_idx == 0 && node->node_name[0] != '\0') return (const char *)node->node_name;
#if !defined(ROLE_REPEATER)
    if (is_comp) {
        return (page_idx < UI_COMP_PAGES) ? k_ui_comp_titles[page_idx]
                                          : "\xD0\x9E\xD0\xB1\xD0\xBD\xD0\xBE\xD0\xB2\xD0\xBB\xD0\xB5\xD0\xBD\xD0\xB8\xD0\xB5 \xD0\x9F\xD0\x9E";
    }
#endif
#if !defined(ROLE_COMPANION)
    return (page_idx < UI_RPTR_MAX_PAGES) ? k_ui_rptr_titles[page_idx]
                                          : "\xD0\x9E\xD0\xB1\xD0\xBD\xD0\xBE\xD0\xB2\xD0\xBB\xD0\xB5\xD0\xBD\xD0\xB8\xD0\xB5 \xD0\x9F\xD0\x9E";
#else
    return "\xD0\x9E\xD0\xB1\xD0\xBD\xD0\xBE\xD0\xB2\xD0\xBB\xD0\xB5\xD0\xBD\xD0\xB8\xD0\xB5 \xD0\x9F\xD0\x9E";
#endif
}

void ui_fmt_home_clock(char *dst, const NodeState *node) {
    const u8 *ts = (const u8 *)mc_weak_ptr((void *)g_ts_ctx);
    if (ts && ts[17] == 0) goto unknown;
    u32 rtc = node->rtc_sec;
    if (rtc < 1735689600u) goto unknown; /* < 2025-01-01 UTC */

    u32 tod = 0;
    mc_udivmod32(rtc, 86400u, &tod);
#if !defined(ROLE_REPEATER)
    const i32 *tzp = (const i32 *)mc_weak_ptr((void *)&g_comp_tz_sec);
    i32 t = (i32)tod + (tzp ? *tzp : 0);
#else
    i32 t = (i32)tod;
#endif
    if (t < 0) t += 86400;
    if (t >= 86400) t -= 86400;

    u32 rem = 0;
    u32 hh = mc_udivmod32((u32)t, 3600u, &rem);
    u32 mm = mc_udiv32(rem, 60u);
    dst = ui_fmt_2d(dst, hh);
    dst = ui_fmt_chr(dst, ':');
    ui_fmt_2d(dst, mm);
    return;

unknown:
    memcpy(dst, "--:--", 6);
}

/* ============================================================================
 * 4. Graphical Icons & Widgets
 * ============================================================================ */

static u32 ui_isqrt(u32 x) {
    u32 res = 0;
    u32 bit = 1u << 14;
    while (bit > x) bit >>= 2;
    while (bit != 0) {
        if (x >= res + bit) {
            x -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return res;
}

void ui_cv_icon_ble(CvCtx *ctx, i32 x, i32 y, u32 big) {
    u32 bg = ctx->fg, fg = ctx->bg;
    if (cv_is_rgb565(ctx)) {
        bg = COL_TFT_BLE;
        fg = COL_TFT_FG;
    }
    if (!big) {
        ui_cv_round_fill(ctx, x, y, 7, 9, bg);
        for (i32 c = 0; c < 5; c++) {
            u8 bits = k_ui_glyph_ble_5x7[c];
            for (i32 r = 0; r < 7; r++) {
                if ((bits >> r) & 1u) ui_cv_pset(ctx, x + 1 + c, y + 1 + r, fg);
            }
        }
    } else {
        ui_cv_round_fill(ctx, x, y, 14, 16, bg);
        UiStyle saved = ui_cv_get_style(ctx);
        ctx->font = UI_FONT_5X7;
        ctx->scale = 2;
        ui_cv_draw_glyph(ctx, x + 2, y + 1, k_ui_glyph_ble_5x7, fg);
        ui_cv_set_style(ctx, saved);
    }
}

void ui_cv_icon_env(CvCtx *ctx, i32 x, i32 y, i32 w, i32 h, u32 filled) {
    u32 flap_col;
    if (filled) {
        ui_cv_round_fill(ctx, x, y, w, h, ctx->acc);
        flap_col = cv_is_rgb565(ctx) ? COL_TFT_DARKTXT : ctx->bg;
    } else {
        flap_col = ctx->fg;
        ui_cv_stroke_round(ctx, x, y, w, h, flap_col);
        if (cv_is_epd(ctx) && w >= 12 && h >= 12) {
            ui_cv_stroke_round(ctx, x + 1, y + 1, w - 2, h - 2, flap_col);
        }
    }

    i32 hh = h >> 1;
    i32 hw = w >> 1;
    i32 span = hw - 2;
    if (span <= 1) return;
    for (i32 i = 0; i <= span; i++) {
        i32 dy = (i32)mc_udiv32((u32)i * (u32)hh, (u32)span);
        ui_cv_pset(ctx, x + 2 + i, y + 2 + dy, flap_col);
        if (hw >= 14) ui_cv_pset(ctx, x + 2 + i, y + 3 + dy, flap_col);
        ui_cv_pset(ctx, x + hw * 2 - 3 - i, y + 2 + dy, flap_col);
        if (hw >= 14) ui_cv_pset(ctx, x + hw * 2 - 3 - i, y + 3 + dy, flap_col);
    }
}

void ui_cv_icon_beacon(CvCtx *ctx, i32 x, i32 y, i32 r, u32 flood) {
    u32 epd = cv_is_epd(ctx);
    i32 t = (r >= 14) ? 2 : 1;
    ui_cv_fill_rect(ctx, x - (t >> 1), y, t, r + 1, ctx->acc);
    i32 dot = (r >= 14) ? 5 : 3;
    ui_cv_fill_rect(ctx, x - (dot >> 1), y - (dot >> 1), dot, dot, ctx->acc);
    i32 bw = (i32)mc_udiv32((u32)r, 3u);
    if (bw < 3) bw = 3;
    ui_cv_fill_rect(ctx, x - bw, y + r, bw * 2 + 1, t, ctx->acc);

    u32 rings = flood ? 3u : 2u;
    for (u32 i = 0; i < rings; i++) {
        i32 rr = (i32)mc_udiv32((u32)r * (50u + i * 32u), 100u);
        if (rr < 3) rr = 3;
        i32 ymax = (i32)mc_udiv32((u32)rr * 58u, 100u);
        for (i32 dy = -ymax; dy <= ymax; dy++) {
            i32 sq = rr * rr - dy * dy;
            i32 dx = (sq > 0) ? (i32)ui_isqrt((u32)sq) : 0;
            ui_cv_pset(ctx, x - dx, y + dy, ctx->fg);
            ui_cv_pset(ctx, x + dx, y + dy, ctx->fg);
            if (epd && dx > 1) {
                ui_cv_pset(ctx, x - dx + 1, y + dy, ctx->fg);
                ui_cv_pset(ctx, x + dx - 1, y + dy, ctx->fg);
            }
        }
    }
}

void ui_cv_sat(CvCtx *ctx, i32 x, i32 y, i32 sz) {
    u32 epd = cv_is_epd(ctx);
    i32 d = (sz >= 14) ? 4 : 3;
    ui_cv_fill_rect(ctx, x + 1, y + sz - d - 1, d, d, ctx->acc);

    i32 r1 = sz >> 1;
    if (r1 < 4) r1 = 4;
    for (i32 i = 0; i <= r1; i++) {
        i32 o = (i32)ui_isqrt((u32)(r1 * r1 - i * i));
        ui_cv_pset(ctx, x + 2 + i, y + sz - 3 - o, ctx->fg);
        ui_cv_pset(ctx, x + 2 + o, y + sz - 3 - i, ctx->fg);
        if (epd) {
            ui_cv_pset(ctx, x + 2 + i, y + sz - 4 - o, ctx->fg);
            ui_cv_pset(ctx, x + 3 + o, y + sz - 3 - i, ctx->fg);
        }
    }
    i32 r2 = sz - 3;
    for (i32 i = 0; i <= r2; i++) {
        i32 o = (i32)ui_isqrt((u32)(r2 * r2 - i * i));
        ui_cv_pset(ctx, x + 2 + i, y + sz - 3 - o, ctx->fg);
        ui_cv_pset(ctx, x + 2 + o, y + sz - 3 - i, ctx->fg);
        if (epd) {
            ui_cv_pset(ctx, x + 2 + i, y + sz - 4 - o, ctx->fg);
            ui_cv_pset(ctx, x + 3 + o, y + sz - 3 - i, ctx->fg);
        }
    }
}

void ui_cv_hold_pill(CvCtx *ctx, i32 x, i32 y, i32 h, const char *label) {
    UiStyle st = ui_cv_get_style(ctx);
    u32 cap_h = ui_style_cap_h(st);
    u32 is_big = (cap_h >= 12u) ? 1u : 0u;
    i32 tw = (i32)ui_cv_utf8_width_st(label, st);
    i32 pad = is_big ? 6 : 4;
    i32 ring = is_big ? (h - 6) : (h - 4);
    if (ring < 5) ring = 5;
    if (!is_big && ring > 10) ring = 10;
    i32 gap = ring + (is_big ? 6 : 4);
    i32 pw = pad + gap + tw + (is_big ? 8 : 5);
    if (pw > (i32)ctx->w - x) pw = (i32)ctx->w - x;

    u32 bg = ctx->fg, fg = ctx->bg;
    if (cv_is_rgb565(ctx)) {
        bg = ctx->acc;
        fg = COL_TFT_DARKTXT;
    }
    ui_cv_round_fill(ctx, x, y, pw, h, bg);

    i32 rx = x + pad;
    i32 ry = y + ((h - ring) >> 1);
    ui_cv_stroke_round(ctx, rx, ry, ring, ring, fg);
    if (is_big && ring >= 10) {
        ui_cv_stroke_round(ctx, rx + 1, ry + 1, ring - 2, ring - 2, fg);
    }

    i32 dot = is_big ? 4 : ((h < 15) ? 1 : 2);
    ui_cv_fill_rect(ctx, rx + ((ring - dot) >> 1), y + ((h - dot) >> 1), dot, dot, fg);

    i32 ty = y + ((h - (i32)cap_h) >> 1);
    u16 saved = ctx->xmax;
    i32 lim = x + pw - 2;
    if (lim > (i32)ctx->w) lim = (i32)ctx->w;
    ctx->xmax = (u16)(lim > x ? lim : x);
    ui_cv_text_col_trunc(ctx, x + pad + gap, ty, label, fg);
    ctx->xmax = saved;
}

void ui_cv_progress(CvCtx *ctx, i32 x, i32 y, i32 w, i32 h, u32 done, u32 total) {
    ui_cv_stroke_round(ctx, x, y, w, h, ctx->fg);
    i32 inset = 3;
    if (cv_is_epd(ctx) && w >= 12 && h >= 10) {
        ui_cv_stroke_round(ctx, x + 1, y + 1, w - 2, h - 2, ctx->fg);
        inset = 4;
    }
    if (total == 0) return;
    if (done > total) done = total;
    i32 inner_w = w - inset * 2;
    if (inner_w <= 1) return;
    u32 fill_w = (u32)mc_u64_div(mc_u64_mul((u64)done, (u64)inner_w), (u64)total);
    if (fill_w == 0) return;
    i32 inner_h = h - inset * 2;
    if (inner_h < 2) inner_h = 2;
    ui_cv_fill_rect(ctx, x + inset, y + inset, (i32)fill_w, inner_h, ctx->acc);
}
