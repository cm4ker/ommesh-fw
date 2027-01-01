/* ============================================================================
 * MeshCore Freestanding C — All 7 MeshCore Wi-Fi Applications
 * Replaces arch/{arm,rv32,xtensa}/net/wifi_apps.S.
 * ============================================================================ */
#include "mc_net.h"

static const char k_wa_hex[] = "0123456789abcdef";
static const char k_wa_ota_html[] =
    "HTTP/1.0 200 OK\r\nContent-Type: text/html\r\nConnection: close\r\n\r\n"
    "<h1>ommesh-fw OTA</h1><form method=POST action=/update enctype=\"multipart/form-data\""
    " onsubmit=\"this.action='/update?code='+this.code.value\">"
    "Code: <input name=code required> <input type=file name=f><button>Flash</button></form>\n";
static const char k_wa_http_403[] = "HTTP/1.0 403 Forbidden\r\nConnection: close\r\n\r\nBad code\n";
static const char k_wa_http_400[] = "HTTP/1.0 400 Bad Request\r\nConnection: close\r\n\r\nBad request\n";
static const char k_wa_http_200[] = "HTTP/1.0 200 OK\r\nConnection: close\r\n\r\nOK\n";
static const u8   k_wa_bcast[6]   = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

static u8  g_wa_ota_hdr[2048];
static u16 g_wa_ota_hdr_len;
static u8  g_wa_ota_mp_mode;     /* 0=raw, 1=seeking file part hdr, 2=streaming file, 3=done */
static u8  g_wa_ota_mp_bdy[72];  /* "\r\n--" + boundary */
static u8  g_wa_ota_mp_blen;
static u8  g_wa_ota_mp_buf[160]; /* overlap tail for boundary detection */
static u16 g_wa_ota_mp_buflen;
static u32 g_wa_ota_mp_skip;     /* leading multipart part-header bytes before file data */
static u32 g_wa_ota_last_flen;   /* computed file len preserved across final reset */

static i32 wa_find(const u8 *hay, u32 hlen, const char *needle, u32 nlen) {
    if (hlen < nlen) return -1;
    u32 max_i = hlen - nlen;
    for (u32 i = 0; i <= max_i; i++) {
        u32 j = 0;
        while (j < nlen && hay[i + j] == (u8)needle[j]) j++;
        if (j == nlen) return (i32)i;
    }
    return -1;
}

static i32 wa_find_ci(const u8 *hay, u32 hlen, const char *needle_lower, u32 nlen) {
    if (hlen < nlen) return -1;
    u32 max_i = hlen - nlen;
    for (u32 i = 0; i <= max_i; i++) {
        u32 j = 0;
        while (j < nlen) {
            u8 c = hay[i + j];
            if (c >= (u8)'A' && c <= (u8)'Z') c = (u8)(c + 32u);
            if (c != (u8)needle_lower[j]) break;
            j++;
        }
        if (j == nlen) return (i32)i;
    }
    return -1;
}

static void wa_ota_reset_parser(void) {
    g_wa_ota_hdr_len   = 0u;
    g_wa_ota_mp_mode   = 0u;
    g_wa_ota_mp_blen   = 0u;
    g_wa_ota_mp_buflen = 0u;
    g_wa_ota_mp_skip   = 0u;
}

u32 mc_wapp_ota_file_len(const WifiAppState *app) {
    if (!app) return 0u;
    if (g_wa_ota_mp_mode == 0u) {
        return (app->ota_done_ok != 0u && g_wa_ota_last_flen != 0u) ? g_wa_ota_last_flen : app->ota_content_len;
    }
    if (g_wa_ota_mp_mode == 1u) return 0u;
    u32 overhead = g_wa_ota_mp_skip + (u32)g_wa_ota_mp_blen + 4u; /* leading hdr + "\r\n--bdy--\r\n" */
    return (app->ota_content_len > overhead) ? (app->ota_content_len - overhead) : 0u;
}

static u32 wa_parse_u32(const u8 *p, u32 len) {
    u32 idx = 0, val = 0;
    while (idx < len && (p[idx] == ' ' || p[idx] == '\t')) idx++;
    while (idx < len) {
        u32 d = (u32)p[idx] - (u32)'0';
        if (d >= 10u) break;
        if (val > 429496729u || (val == 429496729u && d > 5u)) return 0u;
        val = val * 10u + d;
        idx++;
    }
    return val;
}

void mc_wapp_init(WifiAppState *app) {
    memset(app, 0, sizeof(*app));
    wa_ota_reset_parser();
    app->ota_sock         = 0xFFu;
    app->broker0.sock     = 0xFFu;
    app->broker1.sock     = 0xFFu;
    app->tf_sock          = 0xFFu;
    app->fs_sock          = 0xFFu;
    app->comp_listen_sock = 0xFFu;
    app->comp_cli_sock    = 0xFFu;
}

/* --- 1. Wi-Fi OTA HTTP Server --- */
void mc_wapp_ota_start(WifiAppState *app, u32 code, u32 now_ms) {
    wa_ota_reset_parser();
    g_wa_ota_last_flen   = 0u;
    app->ota_code        = code;
    app->ota_bad         = 0u;
    app->ota_active      = 1u;
    app->ota_phase       = 0u;
    app->ota_start_ms    = now_ms;
    app->ota_content_len = 0u;
    app->ota_rx_bytes    = 0u;
    app->ota_done_ok     = 0u;
}

void mc_wapp_ota_abort_conn(WifiAppState *app) {
    wa_ota_reset_parser();
    if (!app) return;
    app->ota_phase       = 0u;
    app->ota_content_len = 0u;
    app->ota_rx_bytes    = 0u;
    app->ota_done_ok     = 0u;
}

u32 mc_wapp_ota_check_code(WifiAppState *app, const u8 *req, u32 req_len) {
    if (app->ota_code == 0u) return 0u;
    i32 pos = wa_find(req, req_len, "code=", 5u);
    if (pos >= 0) {
        u32 off = (u32)pos + 5u;
        if (wa_parse_u32(req + off, req_len - off) == app->ota_code) return 1u;
    }
    app->ota_bad++;
    if (app->ota_bad >= WAPP_OTA_MAX_BAD) app->ota_code = 0u;
    return 0u;
}

static void wa_ota_extract_multipart(const u8 *in, u32 in_len, u8 *chunk_out, u32 *chunk_len_out,
                                     u32 out_cap, u32 is_eof) {
    u32 out_pos = *chunk_len_out;
    while (in_len > 0u && g_wa_ota_mp_mode != 3u) {
        if (g_wa_ota_mp_mode == 1u) {
            /* Buffer multipart part headers in bounded 64B steps until "filename=" ... "\r\n\r\n" */
            u32 room = (u32)sizeof(g_wa_ota_hdr) - (u32)g_wa_ota_hdr_len;
            u32 take = (in_len < 64u) ? in_len : 64u;
            if (take > room) take = room;
            if (take == 0u) { g_wa_ota_mp_mode = 3u; break; }
            memcpy(g_wa_ota_hdr + g_wa_ota_hdr_len, in, take);
            g_wa_ota_hdr_len = (u16)(g_wa_ota_hdr_len + take);
            in     += take;
            in_len -= take;

            i32 fn = wa_find_ci(g_wa_ota_hdr, g_wa_ota_hdr_len, "filename=", 9u);
            if (fn >= 0) {
                i32 ph = wa_find(g_wa_ota_hdr + fn, g_wa_ota_hdr_len - (u32)fn, "\r\n\r\n", 4u);
                if (ph >= 0) {
                    u32 start = (u32)fn + (u32)ph + 4u;
                    u32 rem = g_wa_ota_hdr_len - start;
                    g_wa_ota_mp_skip   = start;
                    g_wa_ota_mp_mode   = 2u;
                    g_wa_ota_mp_buflen = 0u;
                    if (rem > 0u) {
                        /* Feed leftover bytes after part header into mode 2 */
                        u8 tmp[256];
                        u32 pos = start;
                        while (pos < g_wa_ota_hdr_len && g_wa_ota_mp_mode == 2u) {
                            u32 n = g_wa_ota_hdr_len - pos;
                            if (n > sizeof(tmp)) n = sizeof(tmp);
                            memcpy(tmp, g_wa_ota_hdr + pos, n);
                            pos += n;
                            wa_ota_extract_multipart(tmp, n, chunk_out, &out_pos, out_cap, 0u);
                        }
                    }
                    g_wa_ota_hdr_len = 0u;
                }
            }
            continue;
        }

        /* g_wa_ota_mp_mode == 2: stream payload while holding back (blen - 1) bytes for boundary */
        u32 hold = (g_wa_ota_mp_blen > 1u) ? (u32)(g_wa_ota_mp_blen - 1u) : 0u;
        u32 room = (u32)sizeof(g_wa_ota_mp_buf) - (u32)g_wa_ota_mp_buflen;
        u32 take = (in_len < room) ? in_len : room;
        memcpy(g_wa_ota_mp_buf + g_wa_ota_mp_buflen, in, take);
        g_wa_ota_mp_buflen = (u16)(g_wa_ota_mp_buflen + take);
        in     += take;
        in_len -= take;

        i32 bpos = wa_find(g_wa_ota_mp_buf, g_wa_ota_mp_buflen,
                           (const char *)g_wa_ota_mp_bdy, g_wa_ota_mp_blen);
        if (bpos >= 0) {
            u32 emit = (u32)bpos;
            if (out_pos < out_cap) {
                if (emit > out_cap - out_pos) emit = out_cap - out_pos;
                if (emit > 0u) {
                    memcpy(chunk_out + out_pos, g_wa_ota_mp_buf, emit);
                    out_pos += emit;
                }
            }
            g_wa_ota_mp_buflen = 0u;
            g_wa_ota_mp_mode   = 3u;
            break;
        }
        if ((u32)g_wa_ota_mp_buflen > hold) {
            u32 emit = (u32)g_wa_ota_mp_buflen - hold;
            if (out_pos < out_cap) {
                u32 cp = (emit <= out_cap - out_pos) ? emit : (out_cap - out_pos);
                if (cp > 0u) {
                    memcpy(chunk_out + out_pos, g_wa_ota_mp_buf, cp);
                    out_pos += cp;
                }
            }
            if (hold > 0u) memmove(g_wa_ota_mp_buf, g_wa_ota_mp_buf + emit, hold);
            g_wa_ota_mp_buflen = (u16)hold;
        }
    }
    if (is_eof && g_wa_ota_mp_mode == 2u && g_wa_ota_mp_buflen > 0u) {
        i32 bpos = wa_find(g_wa_ota_mp_buf, g_wa_ota_mp_buflen,
                           (const char *)g_wa_ota_mp_bdy, g_wa_ota_mp_blen);
        u32 emit = (bpos >= 0) ? (u32)bpos : (u32)g_wa_ota_mp_buflen;
        if (out_pos < out_cap) {
            if (emit > out_cap - out_pos) emit = out_cap - out_pos;
            if (emit > 0u) {
                memcpy(chunk_out + out_pos, g_wa_ota_mp_buf, emit);
                out_pos += emit;
            }
        }
        g_wa_ota_mp_buflen = 0u;
        g_wa_ota_mp_mode   = 3u;
    }
    *chunk_len_out = out_pos;
}

/* Parse complete header fields (including the terminating empty line).
 * Both the AP upload and the firmware fetcher reject ambiguous framing. */
u32 mc_wapp_ota_http_fields(const u8 *hdr, u32 hlen, u32 *clen_out, u32 *has_clen_out,
                            u32 *chunked_out, char *loc_out, u32 loc_cap) {
    u32 i = 0u;
    *clen_out     = 0u;
    *has_clen_out = 0u;
    *chunked_out  = 0u;
    if (loc_out && loc_cap > 0u) loc_out[0] = '\0';
    while (i < hlen) {
        u32 e = i;
        while (e < hlen && hdr[e] != '\r') {
            if ((hdr[e] < 32u && hdr[e] != '\t') || hdr[e] == 127u) return 0u;
            e++;
        }
        if (e + 1u >= hlen || hdr[e] != (u8)'\r' || hdr[e+1u] != (u8)'\n') return 0u;
        if (e == i) return (e + 2u == hlen && !(*has_clen_out && *chunked_out)) ? 1u : 0u;
        /* Reject folded headers and whitespace/control in the field name. */
        u32 j = i;
        while (j < e && hdr[j] != (u8)':') {
            if (hdr[j] <= 32u || hdr[j] >= 127u) return 0u;
            j++;
        }
        if (j == i || j == e) return 0u;
        j++;
        while (j < e && (hdr[j] == (u8)' ' || hdr[j] == (u8)'\t')) j++;
        u32 tail = e;
        while (tail > j && (hdr[tail-1u] == (u8)' ' || hdr[tail-1u] == (u8)'\t')) tail--;
        if (wa_find_ci(hdr + i, j - i, "content-length:", 15u) == 0) {
            if (j == tail || *has_clen_out) return 0u;
            u32 cl = 0u;
            while (j < tail) {
                u8 c = hdr[j++];
                if (c < (u8)'0' || c > (u8)'9') return 0u;
                u32 d = (u32)(c - (u8)'0');
                if (cl > 429496729u || (cl == 429496729u && d > 5u)) return 0u;
                cl = cl * 10u + d;
            }
            *clen_out = cl; *has_clen_out = 1u;
        } else if (wa_find_ci(hdr + i, j - i, "transfer-encoding:", 18u) == 0) {
            if (*chunked_out || tail - j != 7u || wa_find_ci(hdr + j, 7u, "chunked", 7u) != 0) return 0u;
            *chunked_out = 1u;
        } else if (loc_out && loc_cap > 1u && wa_find_ci(hdr + i, j - i, "location:", 9u) == 0) {
            if (loc_out[0] || tail == j || tail - j >= loc_cap) return 0u;
            for (u32 k = j; k < tail; k++) if (hdr[k] < 32u || hdr[k] == 127u) return 0u;
            memcpy(loc_out, hdr + j, tail - j);
            loc_out[tail - j] = '\0';
        }
        i = e + 2u;
    }
    return 0u;
}

i32 mc_wapp_ota_handle_http(WifiAppState *app, const u8 *rx, u32 rx_len, u32 now_ms,
                            u8 *http_rsp, u32 *rsp_len_out,
                            u8 *chunk_out, u32 *chunk_len_out) {
    *rsp_len_out   = 0u;
    *chunk_len_out = 0u;

    /* The 15 minutes limit the start of an upload, not one that is running */
    if (app->ota_phase == 0u && (u32)(now_ms - app->ota_start_ms) >= WAPP_OTA_IDLE_MS_LIMIT) {
        app->ota_active = 0u;
        wa_ota_reset_parser();
        return -2;
    }

    if (app->ota_phase == 0u) {
        u32 prev_len = g_wa_ota_hdr_len;
        if (rx_len > (u32)sizeof(g_wa_ota_hdr) - prev_len) {
            /* Only header bytes belong in g_wa_ota_hdr; copy up to capacity to locate \r\n\r\n */
            u32 room = (u32)sizeof(g_wa_ota_hdr) - prev_len;
            if (room > 0u) {
                memcpy(g_wa_ota_hdr + prev_len, rx, room);
                g_wa_ota_hdr_len = (u16)sizeof(g_wa_ota_hdr);
            }
        } else {
            memcpy(g_wa_ota_hdr + prev_len, rx, rx_len);
            g_wa_ota_hdr_len = (u16)(prev_len + rx_len);
        }

        i32 hend = wa_find(g_wa_ota_hdr, g_wa_ota_hdr_len, "\r\n\r\n", 4u);
        if (hend < 0) {
            if (g_wa_ota_hdr_len >= (u16)sizeof(g_wa_ota_hdr)) {
                u32 n = (u32)(sizeof(k_wa_http_400) - 1u);
                memcpy(http_rsp, k_wa_http_400, n);
                *rsp_len_out = n;
                wa_ota_reset_parser();
                return -1;
            }
            return 0; /* wait for rest of split HTTP header */
        }

        u32 hlen = (u32)hend + 4u;
        if (wa_find(g_wa_ota_hdr, hlen, "GET ", 4u) == 0) {
            u32 n = (u32)(sizeof(k_wa_ota_html) - 1u);
            memcpy(http_rsp, k_wa_ota_html, n);
            *rsp_len_out = n;
            wa_ota_reset_parser();
            return 1;
        }
        if (!mc_wapp_ota_check_code(app, g_wa_ota_hdr, hlen)) {
            u32 n = (u32)(sizeof(k_wa_http_403) - 1u);
            memcpy(http_rsp, k_wa_http_403, n);
            *rsp_len_out = n;
            wa_ota_reset_parser();
            return 2;
        }
        i32 line = wa_find(g_wa_ota_hdr, hlen, "\r\n", 2u);
        u32 start = (u32)line + 2u;
        u32 has_len, chunked, content_len;
        if (line < 5 || memcmp(g_wa_ota_hdr, "POST ", 5u) != 0 ||
            !mc_wapp_ota_http_fields(g_wa_ota_hdr + start, hlen - start, &content_len,
                                     &has_len, &chunked, NULL, 0u) ||
            !has_len || chunked || !content_len) goto bad_request;
        app->ota_content_len = content_len;

        /* Detect optional multipart/form-data boundary */
        g_wa_ota_mp_mode   = 0u;
        g_wa_ota_mp_blen   = 0u;
        g_wa_ota_mp_buflen = 0u;
        i32 mp = wa_find_ci(g_wa_ota_hdr, hlen, "multipart/form-data", 19u);
        if (mp >= 0) {
            i32 bp = wa_find_ci(g_wa_ota_hdr + mp, hlen - (u32)mp, "boundary=", 9u);
            if (bp >= 0) {
                const u8 *b = g_wa_ota_hdr + (u32)mp + (u32)bp + 9u;
                u32 rem = hlen - ((u32)mp + (u32)bp + 9u);
                if (rem > 0u && *b == (u8)'"') { b++; rem--; }
                u32 bl = 0u;
                while (bl < rem && bl < 64u && b[bl] != '\r' && b[bl] != '\n' && b[bl] != ';' && b[bl] != '"') {
                    bl++;
                }
                if (bl > 0u) {
                    g_wa_ota_mp_bdy[0] = (u8)'\r';
                    g_wa_ota_mp_bdy[1] = (u8)'\n';
                    g_wa_ota_mp_bdy[2] = (u8)'-';
                    g_wa_ota_mp_bdy[3] = (u8)'-';
                    memcpy(g_wa_ota_mp_bdy + 4u, b, bl);
                    g_wa_ota_mp_blen = (u8)(bl + 4u);
                    g_wa_ota_mp_mode = 1u;
                }
            }
        }

        /* Advance rx past the portion of headers that came from this segment */
        u32 skip = (hlen > prev_len) ? (hlen - prev_len) : 0u;
        if (skip > rx_len) skip = rx_len;
        rx     += skip;
        rx_len -= skip;
        g_wa_ota_hdr_len  = 0u;
        app->ota_phase    = 1u;
        app->ota_rx_bytes = 0u;
    }

    if (app->ota_rx_bytes > app->ota_content_len ||
        rx_len > app->ota_content_len - app->ota_rx_bytes) goto bad_request;
    u32 will_done = (rx_len == app->ota_content_len - app->ota_rx_bytes);
    if (rx_len > 0u) {
        u32 use = rx_len;
        app->ota_rx_bytes += use;
        if (g_wa_ota_mp_mode != 0u) {
            wa_ota_extract_multipart(rx, use, chunk_out, chunk_len_out, 1536u, will_done);
        } else {
            if (use > 1536u) use = 1536u;
            memcpy(chunk_out, rx, use);
            *chunk_len_out = use;
        }
    }

    if (will_done) {
        u32 n = (u32)(sizeof(k_wa_http_200) - 1u);
        memcpy(http_rsp, k_wa_http_200, n);
        *rsp_len_out       = n;
        g_wa_ota_last_flen = mc_wapp_ota_file_len(app);
        app->ota_done_ok   = 1u;
        app->ota_phase     = 0u;
        wa_ota_reset_parser();
        return 4;
    }
    return 3;

bad_request:
    *rsp_len_out = (u32)sizeof(k_wa_http_400) - 1u;
    memcpy(http_rsp, k_wa_http_400, *rsp_len_out);
    mc_wapp_ota_abort_conn(app);
    return -1;
}

/* --- 2. HTTP TimeFetch Client --- */
u32 mc_wapp_timefetch_build_req(const u8 *nonce8, const u8 *host, u32 host_len, u8 *out) {
    memcpy(out, "GET /time/", 10u);
    for (u32 i = 0; i < 8u; i++) {
        u8 b = nonce8[i];
        out[10u + i * 2u]     = (u8)k_wa_hex[b >> 4];
        out[10u + i * 2u + 1] = (u8)k_wa_hex[b & 0x0Fu];
    }
    memcpy(out + 26u, " HTTP/1.0\r\nHost: ", 17u);
    memcpy(out + 43u, host, host_len);
    memcpy(out + 43u + host_len, "\r\n\r\n", 4u);
    return host_len + 47u;
}

i32 mc_wapp_timefetch_parse_rsp(const u8 *rsp, u32 rsp_len, u8 *out_tok85) {
    if (wa_find(rsp, rsp_len, " 200 ", 5u) < 0) return -1;
    i32 hend = wa_find(rsp, rsp_len, "\r\n\r\n", 4u);
    if (hend < 0) return -1;
    u32 body = (u32)hend + 4u;
    if (rsp_len - body < 85u) return -1;
    memcpy(out_tok85, rsp + body, 85u);
    return 85;
}

/* --- 3. HTTP FwStream Delta Client --- */
u32 mc_wapp_fwstream_build_req(const u8 *path, u32 path_len,
                               const u8 *host, u32 host_len, u8 *out) {
    memcpy(out, "GET ", 4u);
    memcpy(out + 4u, path, path_len);
    memcpy(out + 4u + path_len, " HTTP/1.0\r\nHost: ", 17u);
    memcpy(out + 21u + path_len, host, host_len);
    memcpy(out + 21u + path_len + host_len, "\r\n\r\n", 4u);
    return path_len + host_len + 25u;
}

i32 mc_wapp_fwstream_feed(WifiAppState *app, const u8 *rx, u32 rx_len, u8 *chunk_out) {
    if (app->fs_hdr_done == 0u) {
        if (wa_find(rx, rx_len, " 200 ", 5u) < 0) return -1;
        i32 cl = wa_find_ci(rx, rx_len, "content-length:", 15u);
        if (cl >= 0) {
            u32 off = (u32)cl + 15u;
            app->fs_content_len = wa_parse_u32(rx + off, rx_len - off);
        }
        i32 hend = wa_find(rx, rx_len, "\r\n\r\n", 4u);
        if (hend < 0) return -1;
        u32 skip = (u32)hend + 4u;
        rx     += skip;
        rx_len -= skip;
        app->fs_hdr_done = 1u;
        app->fs_rx_bytes = 0u;
    }
    if (rx_len > 0u) {
        memcpy(chunk_out, rx, rx_len);
        app->fs_rx_bytes += rx_len;
    }
    return (i32)rx_len;
}

/* --- 4. MQTT Observer Helpers --- */
u32 mc_wapp_mqtt_backoff_ms(u32 failures) {
    u32 ms = WAPP_MQTT_BACKOFF_MIN_MS;
    if (failures > 0u) {
        u32 sh = failures - 1u;
        if (sh > 5u) sh = 5u;
        ms <<= sh;
        if (ms > WAPP_MQTT_BACKOFF_MAX_MS) ms = WAPP_MQTT_BACKOFF_MAX_MS;
    }
    return ms;
}

u32 mc_wapp_mqtt_build_pingreq(u8 *out2) {
    out2[0] = 0xC0u;
    out2[1] = 0x00u;
    return 2u;
}

u32 mc_wapp_mqtt_check_connack(const u8 *rx, u32 rx_len) {
    if (rx_len < 4u) return 0u;
    if (rx[0] != 0x20u || rx[1] != 0x02u || rx[3] != 0x00u) return 0u;
    return 1u;
}

/* Streaming CONNACK accumulator across arbitrary TCP segment boundaries (D1):
 * Returns: 0 = need more bytes (<4), 1 = valid CONNACK accepted, -1 = invalid/refused. */
i32 mc_wapp_mqtt_feed_connack(u8 buf4[4], u8 *io_len, const u8 *rx, u32 rx_len) {
    if (!buf4 || !io_len) return -1;
    u32 have = *io_len;
    if (have > 4u) have = 4u;
    for (u32 i = 0u; i < rx_len && have < 4u; i++) {
        buf4[have++] = rx[i];
    }
    *io_len = (u8)have;
    if (have >= 1u && buf4[0] != 0x20u) return -1;
    if (have >= 2u && buf4[1] != 0x02u) return -1;
    if (have < 4u) return 0;
    return (buf4[3] == 0x00u) ? 1 : -1;
}

u32 mc_wapp_mqtt_build_connect_jwt(const u8 *prv64, const u8 *pub32,
                                   const u8 *cid, u32 cid_len,
                                   const u8 *host, u32 host_len,
                                   u32 now_sec, u8 *out, u32 out_cap) {
    u8 cid_cstr[64];
    u8 host_cstr[64];
    u8 jwt_cstr[448];

    if (cid_len > 63u) cid_len = 63u;
    memcpy(cid_cstr, cid, cid_len);
    cid_cstr[cid_len] = 0u;

    if (host_len > 63u) host_len = 63u;
    memcpy(host_cstr, host, host_len);
    host_cstr[host_len] = 0u;

    u32 jlen = mc_net_jwt_build(prv64, pub32, host_cstr, host_len, now_sec, jwt_cstr, 444u);
    if (jlen == 0u) return 0u;
    jwt_cstr[jlen] = 0u;

    return mc_net_mqtt_connect(cid_cstr, cid_len, cid_cstr, cid_len,
                               jwt_cstr, jlen, 30u, out, out_cap);
}

/* --- 5. TCP Companion Framing --- */
u32 mc_wapp_comp_wrap_tx(const u8 *frame, u32 frame_len, u8 *out) {
    out[0] = (u8)'>';
    out[1] = (u8)(frame_len & 0xFFu);
    out[2] = (u8)((frame_len >> 8) & 0xFFu);
    memcpy(out + 3u, frame, frame_len);
    return frame_len + 3u;
}

i32 mc_wapp_comp_unwrap_rx(const u8 *rx, u32 rx_len, u8 *out_frame, u32 out_cap) {
    if (rx_len < 3u || rx[0] != (u8)'<') return -1;
    u32 flen = (u32)rx[1] | ((u32)rx[2] << 8);
    if (rx_len < flen + 3u || out_cap < flen) return -1;
    memcpy(out_frame, rx + 3u, flen);
    return (i32)flen;
}

/* --- 6. ESP-NOW Bridge Glue --- */
u32 mc_wapp_espnow_tx_bridge(const u8 *src_mac6, const u8 *pkt_wire, u32 pkt_len, u8 *out80211) {
    return mc_wifi_wrap_espnow(k_wa_bcast, src_mac6, pkt_wire, pkt_len, out80211);
}

i32 mc_wapp_espnow_rx_bridge(const u8 *frame80211, u32 len, u8 *out_src6, u8 *out_wire, u32 cap) {
    return mc_wifi_unwrap_espnow(frame80211, len, out_src6, out_wire, cap);
}
