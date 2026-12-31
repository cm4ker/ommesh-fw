/* ============================================================================
 * MeshCore Core — Common Extended CLI Commands (Repeater + Companion)
 * ============================================================================ */
#include "mc_core.h"
#include "mc_board.h"

extern u32 mc_mcep_handle_cmd(NodeState *node, const u8 *in, u32 in_len, u8 *out, u32 cap) __attribute__((weak));
extern u8  g_comp_led_en __attribute__((weak));
extern u32 mc_acl_add(const u8 *pub6, u8 perm) __attribute__((weak));
extern void mc_acl_clear(void) __attribute__((weak));

static const char *const k_board_names[12] = {
    "promicro",
    "t-echo",
    "t114",
    "t096",
    "mesh-pocket",
    "xiao-c6",
    "heltec-v4",
    "heltec-v3",
    "heltec-paper",
    "t3s3",
    "m5stack-e22",
    "heltec-v4-r8",
};

static const char *const k_mcep_board_names[12] = {
    "heltec-v4",
    "heltec-v3",
    "xiao-c6",
    "t-echo",
    "promicro",
    "heltec-paper",
    "t114",
    "t3s3",
    "t096",
    "mesh-pocket",
    "m5stack-e22",
    "heltec-v4-r8",
};

static bool parse_u32_trim(const u8 *s, u32 len, u32 *out) {
    while (len > 0u && *s == ' ') { s++; len--; }
    while (len > 0u && s[len - 1u] == ' ') { len--; }
    if (len == 0u) return false;
    u32 acc = 0u;
    for (u32 i = 0u; i < len; i++) {
        if (s[i] < '0' || s[i] > '9') return false;
        u32 d = (u32)(s[i] - '0');
        if (acc > 429496729u || (acc == 429496729u && d > 5u)) return false;
        acc = acc * 10u + d;
    }
    *out = acc;
    return true;
}

static bool parse_i32_trim(const u8 *s, u32 len, i32 *out) {
    while (len > 0u && *s == ' ') { s++; len--; }
    if (len == 0u) return false;
    bool neg = false;
    if (*s == '-') { neg = true; s++; len--; }
    else if (*s == '+') { s++; len--; }
    u32 mag = 0u;
    if (!parse_u32_trim(s, len, &mag)) return false;
    if (mag > 0x7FFFFFFFu) mag = 0x7FFFFFFFu;
    *out = neg ? -(i32)mag : (i32)mag;
    return true;
}

/* Parses unsigned decimal "int[.frac]" * scale. Saturates to 0xFFFFFFFF on overflow (zero muluh!). */
static bool parse_scaled(const u8 *s, u32 len, u32 scale, u32 *out) {
    while (len > 0u && *s == ' ') { s++; len--; }
    while (len > 0u && s[len - 1u] == ' ') { len--; }
    if (len == 0u) return false;

    u32 whole = 0u;
    u32 i = 0u;
    bool saw_digit = false;
    bool overflow = false;

    while (i < len && s[i] != '.') {
        if (s[i] < '0' || s[i] > '9') return false;
        saw_digit = true;
        u32 d = (u32)(s[i] - '0');
        if (!overflow) {
            if (whole > 429496729u || (whole == 429496729u && d > 5u)) {
                overflow = true;
            } else {
                whole = whole * 10u + d;
            }
        }
        i++;
    }

    if (!overflow) {
        u32 max_whole = (scale == 1000000u) ? 4294u
                      : (scale == 1000u)    ? 4294967u
                                            : mc_udiv32(0xFFFFFFFFu, scale);
        if (whole > max_whole) {
            overflow = true;
        } else {
            whole *= scale;
        }
    }

    if (i < len && s[i] == '.') {
        i++;
        u32 weight = mc_udiv32(scale, 10u);
        while (i < len) {
            if (s[i] < '0' || s[i] > '9') return false;
            saw_digit = true;
            u32 d = (u32)(s[i] - '0');
            if (!overflow && weight > 0u) {
                u32 add = d * weight;
                if (whole > 0xFFFFFFFFu - add) {
                    overflow = true;
                } else {
                    whole += add;
                }
                weight = mc_udiv32(weight, 10u);
            }
            i++;
        }
    }

    if (!saw_digit) return false;
    *out = overflow ? 0xFFFFFFFFu : whole;
    return true;
}

static bool parse_micro(const u8 *s, u32 len, i32 *out, u32 limit) {
    while (len > 0u && *s == ' ') { s++; len--; }
    if (len == 0u) return false;
    bool neg = false;
    if (*s == '-') { neg = true; s++; len--; }
    else if (*s == '+') { s++; len--; }
    if (len == 0u) return false;
    u32 mag = 0u;
    if (!parse_scaled(s, len, 1000000u, &mag) || mag > limit) return false;
    *out = neg ? -(i32)mag : (i32)mag;
    return true;
}

static void put_micro(u8 *out, u32 cap, u32 *pos, i32 v) {
    u32 uv;
    if (v < 0) {
        mc_buf_putc(out, cap, pos, '-');
        uv = (u32)(-(v + 1)) + 1u;
    } else {
        uv = (u32)v;
    }
    u32 frac = 0u;
    u32 whole = mc_udivmod32(uv, 1000000u, &frac);
    mc_buf_put_u32(out, cap, pos, whole);
    mc_buf_putc(out, cap, pos, '.');
    u32 lo3 = 0u;
    u32 hi3 = mc_udivmod32(frac, 1000u, &lo3);
    mc_buf_put_3dig(out, cap, pos, hi3);
    mc_buf_put_3dig(out, cap, pos, lo3);
}

static const char *const k_mcep_feat_names[MCEP_FEAT_MAX] = {
    "screen",         /* 0x01 */
    "led",            /* 0x02 */
    "gps",            /* 0x03 */
    "wifi",           /* 0x04 */
    "fem_lna",        /* 0x05 */
    "adc_mult",       /* 0x06 */
    "ota",            /* 0x07 */
    "rollback",       /* 0x08 */
    "timesync",       /* 0x09 */
    "sensors",        /* 0x0A */
    "room",           /* 0x0B */
    "ble_ota",        /* 0x0C */
    "wifi_ota",       /* 0x0D */
    "powersave",      /* 0x0E */
    "mqtt",           /* 0x0F */
    "peer_data",      /* 0x10 */
    "acl_pages",      /* 0x11 */
    "alerts",         /* 0x12 */
    "alert_piezo",    /* 0x13 */
    "alert_ext_led",  /* 0x14 */
    "alert_focus",    /* 0x15 */
    "alert_reminder", /* 0x16 */
    "tx_queue",       /* 0x17 */
    "spooler",        /* 0x18 */
    "spooler_client", /* 0x19 */
};

u32 mc_cli_format_mcep(NodeState *node, u8 *resp, u32 cap) {
    u32 pos = 0u;
    if (mc_mcep_handle_cmd) {
        u8 req[2] = { MCEP_OPCODE, MCEP_SUB_INFO };
        u8 buf[128];
        u32 n = mc_mcep_handle_cmd(node, req, 2u, buf, sizeof(buf));
        if (n >= 11u && buf[0] == MCEP_OPCODE && buf[1] == MCEP_SUB_INFO) {
            u32 plen = buf[9];
            if (plen > 31u) plen = 31u;
            u32 fcnt = (10u + plen < n) ? (u32)buf[10u + plen] : 0u;
            mc_buf_puts(resp, cap, &pos, "> MCEP v");
            mc_buf_put_u32(resp, cap, &pos, buf[2]);
            mc_buf_puts(resp, cap, &pos, " (");
            for (u32 i = 0u; i < plen && (10u + i) < n; i++) {
                mc_buf_putc(resp, cap, &pos, buf[10u + i]);
            }
            mc_buf_puts(resp, cap, &pos, " local, ");
            u8 bid = buf[3];
            const char *name = (bid >= 1u && bid <= 12u) ? k_mcep_board_names[bid - 1u] : "ommesh-fw";
            if (bid == MCEP_BOARD_HELTEC_V4) name = mc_cli_board_name(BOARD_HELTEC_V4, name);
            mc_buf_puts(resp, cap, &pos, name);
            mc_buf_putc(resp, cap, &pos, '/');
            mc_buf_puts(resp, cap, &pos, (buf[4] == MCEP_ROLE_COMPANION) ? "companion" : "repeater");
            mc_buf_puts(resp, cap, &pos, ", ");
            mc_buf_put_u32(resp, cap, &pos, fcnt);
            mc_buf_puts(resp, cap, &pos, " features)");
            return pos;
        }
    }
    mc_buf_puts(resp, cap, &pos, "> MCEP v4 (" OMMESH_FW_VER ")");
    return pos;
}

u32 mc_cli_format_mcep_features(NodeState *node, u8 *resp, u32 cap) {
    u32 pos = 0u;
    mc_buf_puts(resp, cap, &pos, "> ");
    if (mc_mcep_handle_cmd) {
        u8 req[2] = { MCEP_OPCODE, MCEP_SUB_INFO };
        u8 buf[128];
        u32 n = mc_mcep_handle_cmd(node, req, 2u, buf, sizeof(buf));
        if (n >= 11u && buf[0] == MCEP_OPCODE && buf[1] == MCEP_SUB_INFO) {
            u32 plen = buf[9];
            if (plen > 31u) plen = 31u;
            u32 foff = 10u + plen;
            if (foff < n) {
                u32 fcnt = buf[foff];
                u32 wrote = 0u;
                for (u32 i = 0u; i < fcnt && (foff + 1u + i * 2u + 1u) < n; i++) {
                    u8 fid = buf[foff + 1u + i * 2u];
                    u8 fver = buf[foff + 1u + i * 2u + 1u];
                    if (wrote) mc_buf_putc(resp, cap, &pos, ' ');
                    if (fid >= 1u && fid <= MCEP_FEAT_MAX) {
                        mc_buf_puts(resp, cap, &pos, k_mcep_feat_names[fid - 1u]);
                    } else {
                        mc_buf_putc(resp, cap, &pos, 'f');
                        mc_buf_put_u32(resp, cap, &pos, fid);
                    }
                    mc_buf_putc(resp, cap, &pos, ':');
                    mc_buf_put_u32(resp, cap, &pos, fver);
                    wrote = 1u;
                }
                if (wrote) return pos;
            }
        }
    }
    mc_buf_puts(resp, cap, &pos, "none");
    return pos;
}

static void cmd_set_radio(NodeState *node, const u8 *arg, u32 arg_len, u8 *resp, u32 cap, u32 *pos) {
    const u8 *f[4];
    u32 flen[4];
    u32 cur = 0u;
    for (u32 k = 0u; k < 3u; k++) {
        u32 start = cur;
        while (cur < arg_len && arg[cur] != ',') cur++;
        if (cur >= arg_len) {
            mc_buf_puts(resp, cap, pos, "Err - bad params");
            return;
        }
        f[k]    = arg + start;
        flen[k] = cur - start;
        cur++;
    }
    f[3]    = arg + cur;
    flen[3] = arg_len - cur;

    u32 freq_hz = 0u, bw_hz = 0u, sf = 0u, cr = 0u;
    if (!parse_scaled(f[0], flen[0], 1000000u, &freq_hz) ||
        !parse_scaled(f[1], flen[1], 1000u, &bw_hz) ||
        !parse_u32_trim(f[2], flen[2], &sf) ||
        !parse_u32_trim(f[3], flen[3], &cr)) {
        mc_buf_puts(resp, cap, pos, "Err - bad params");
        return;
    }

    if (freq_hz < 150000000u || freq_hz > 960000000u ||
        bw_hz < 7800u || bw_hz > 500000u ||
        sf < 5u || sf > 12u ||
        cr < 5u || cr > 8u) {
        mc_buf_puts(resp, cap, pos, "Err - out of range");
        return;
    }

    node->radio.freq_hz = freq_hz;
    node->radio.bw_hz   = bw_hz;
    node->radio.sf      = (u8)sf;
    node->radio.cr      = (u8)cr;
    node->flags        |= NODE_FLAG_RADIO_DIRTY;
    mc_buf_puts(resp, cap, pos, "OK");
}

#if !defined(ROLE_COMPANION)
static void cmd_setperm(const u8 *arg, u32 arg_len, u8 *resp, u32 cap, u32 *pos) {
    u32 hex_len = 0u;
    while (hex_len < arg_len && arg[hex_len] != ' ') hex_len++;
    if (hex_len >= arg_len) {
        mc_buf_puts(resp, cap, pos, "Err - bad params");
        return;
    }
    u32 p_off = hex_len + 1u;
    while (p_off < arg_len && arg[p_off] == ' ') p_off++;
    u32 perm = 0u;
    if (p_off >= arg_len || !parse_u32_trim(arg + p_off, arg_len - p_off, &perm) || perm > 255u) {
        mc_buf_puts(resp, cap, pos, "Err - bad params");
        return;
    }

    if (hex_len < 2u || hex_len > 64u || (hex_len & 1u) != 0u) {
        mc_buf_puts(resp, cap, pos, "Err - bad pubkey");
        return;
    }

    u8 pub[32];
    memset(pub, 0, sizeof(pub));
    u32 nbytes = hex_len >> 1;
    for (u32 i = 0u; i < nbytes; i++) {
        i32 hi = mc_hex_nibble(arg[i * 2u]);
        i32 lo = mc_hex_nibble(arg[i * 2u + 1u]);
        if (hi < 0 || lo < 0) {
            mc_buf_puts(resp, cap, pos, "Err - bad pubkey");
            return;
        }
        pub[i] = (u8)((hi << 4) | lo);
    }

    if (nbytes < 32u) {
        u32 cnt = g_rptr_admin_cnt;
        if (cnt > 16u) cnt = 16u;
        bool found = false;
        for (u32 i = 0u; i < cnt; i++) {
            if (memcmp(g_rptr_admin_acl[i].pub32, pub, nbytes) == 0) {
                memcpy(pub, g_rptr_admin_acl[i].pub32, 32u);
                found = true;
                break;
            }
        }
        if (!found) {
            mc_buf_puts(resp, cap, pos, "Err - bad pubkey");
            return;
        }
    }

    if (!mc_repeater_acl_upsert(pub, (u8)perm, 0u)) {
        mc_buf_puts(resp, cap, pos, "Err - invalid params");
        return;
    }
    /* On the serial console this also forgets the last timestamp of that key: the way back in
     * for an admin whose phone once had a clock far in the future. */
    if (g_rptr_cli_non_serial == 0u && g_rptr_cli_sender_ts == 0u) {
        for (u32 i = 0u; i < g_rptr_admin_cnt && i < 16u; i++) {
            if (memcmp(g_rptr_admin_acl[i].pub32, pub, 32u) == 0) g_rptr_admin_acl[i].last_ts = 0u;
        }
    }
    {
        u32 (*acl_add)(const u8 *, u8) = (u32 (*)(const u8 *, u8))mc_weak_ptr((void *)mc_acl_add);
        if (acl_add) {
            void (*acl_clr)(void) = (void (*)(void))mc_weak_ptr((void *)mc_acl_clear);
            if (acl_clr) {
                acl_clr();
                u32 acnt = g_rptr_admin_cnt;
                if (acnt > 16u) acnt = 16u;
                for (u32 i = 0u; i < acnt; i++) {
                    if (g_rptr_admin_acl[i].perm != 0u && g_rptr_admin_acl[i].shared_login == 0u) {
                        acl_add(g_rptr_admin_acl[i].pub32, g_rptr_admin_acl[i].perm);
                    }
                }
            } else if (perm != 0u) {
                acl_add(pub, (u8)perm);
            }
        }
    }
    g_cli_prefs.acl_dirty = 1u;
    mc_buf_puts(resp, cap, pos, "OK");
}

extern u32 mc_spooler_cli(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 cap) __attribute__((weak));
#endif /* !ROLE_COMPANION */

u32 mc_cli_ext(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap) {
    if (!node) return 0u;

    while (cmd_len > 0u && cmd[0] == ' ') { cmd++; cmd_len--; }
    while (cmd_len > 0u) {
        u8 c = cmd[cmd_len - 1u];
        if (c == '\r' || c == '\n' || c == ' ') cmd_len--;
        else break;
    }
    if (cmd_len == 0u) return 0u;

    u32 pos = 0u;
    u32 pfx;

    /* 1. board */
    if (mc_str_eq(cmd, cmd_len, "board")) {
        u8 bid = node->board_id;
        const char *name = (bid >= 1u && bid <= 12u) ? k_board_names[bid - 1u] : "ommesh-fw";
        mc_buf_puts(resp, resp_cap, &pos, mc_cli_board_name(bid, name));
        return pos;
    }

    /* 2-3. get/set name */
    if (mc_str_eq(cmd, cmd_len, "get name")) {
        mc_buf_puts(resp, resp_cap, &pos, "> ");
        mc_buf_puts(resp, resp_cap, &pos, (const char *)node->node_name);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set name ")) != 0u) {
        const u8 *nm = cmd + pfx;
        u32 n = cmd_len - pfx;
        if (!mc_cli_is_valid_name(nm, n)) {
            mc_buf_puts(resp, resp_cap, &pos, "Error, bad chars");
            return pos;
        }
        if (n > 31u) n = 31u;
        memcpy(node->node_name, nm, n);
        node->node_name[n] = 0u;
        mc_buf_puts(resp, resp_cap, &pos, "OK");
        return pos;
    }

    /* 4-5. get/set radio */
    if (mc_str_eq(cmd, cmd_len, "get radio")) {
        mc_buf_puts(resp, resp_cap, &pos, "> ");
        u32 rem_hz = 0u;
        u32 mhz = mc_udivmod32(node->radio.freq_hz, 1000000u, &rem_hz);
        mc_buf_put_u32(resp, resp_cap, &pos, mhz);
        mc_buf_putc(resp, resp_cap, &pos, '.');
        mc_buf_put_3dig(resp, resp_cap, &pos, mc_udiv32(rem_hz, 1000u));
        mc_buf_putc(resp, resp_cap, &pos, ',');
        u32 bw_rem = 0u;
        u32 bw_khz = mc_udivmod32(node->radio.bw_hz, 1000u, &bw_rem);
        mc_buf_put_u32(resp, resp_cap, &pos, bw_khz);
        mc_buf_putc(resp, resp_cap, &pos, '.');
        mc_buf_put_u32(resp, resp_cap, &pos, mc_udiv32(bw_rem, 100u));
        mc_buf_putc(resp, resp_cap, &pos, ',');
        mc_buf_put_u32(resp, resp_cap, &pos, node->radio.sf);
        mc_buf_putc(resp, resp_cap, &pos, ',');
        mc_buf_put_u32(resp, resp_cap, &pos, node->radio.cr);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set radio ")) != 0u) {
        cmd_set_radio(node, cmd + pfx, cmd_len - pfx, resp, resp_cap, &pos);
        return pos;
    }

    /* 6-7. get/set freq */
    if (mc_str_eq(cmd, cmd_len, "get freq")) {
        mc_buf_puts(resp, resp_cap, &pos, "> ");
        u32 rem_hz = 0u;
        u32 mhz = mc_udivmod32(node->radio.freq_hz, 1000000u, &rem_hz);
        mc_buf_put_u32(resp, resp_cap, &pos, mhz);
        mc_buf_putc(resp, resp_cap, &pos, '.');
        mc_buf_put_3dig(resp, resp_cap, &pos, mc_udiv32(rem_hz, 1000u));
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set freq ")) != 0u) {
        u32 f = 0u;
        if (!parse_scaled(cmd + pfx, cmd_len - pfx, 1000000u, &f) ||
            f < 150000000u || f > 960000000u) {
            mc_buf_puts(resp, resp_cap, &pos, "Err - out of range");
            return pos;
        }
        node->radio.freq_hz = f;
        node->flags        |= NODE_FLAG_RADIO_DIRTY;
        mc_buf_puts(resp, resp_cap, &pos, "OK");
        return pos;
    }

    /* 8-9. get/set tx */
    if (mc_str_eq(cmd, cmd_len, "get tx")) {
        mc_buf_puts(resp, resp_cap, &pos, "> ");
        mc_buf_put_i32(resp, resp_cap, &pos, (i32)node->radio.tx_power);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set tx ")) != 0u) {
        i32 tx = 0;
        if (!parse_i32_trim(cmd + pfx, cmd_len - pfx, &tx) || tx < -9 || tx > mc_board_tx_limit(mc_board_desc())) {
            mc_buf_puts(resp, resp_cap, &pos, "Err - out of range");
            return pos;
        }
        node->radio.tx_power = (i8)tx;
        node->flags         |= NODE_FLAG_RADIO_DIRTY;
        mc_buf_puts(resp, resp_cap, &pos, "OK");
        return pos;
    }

    /* 10-13. A single fixed-point preference for every CLI entry point. */
    if (mc_str_eq(cmd, cmd_len, "get af") || mc_str_starts(cmd, cmd_len, "set af ") ||
        mc_str_eq(cmd, cmd_len, "get dutycycle") || mc_str_starts(cmd, cmd_len, "set dutycycle ")) {
        return mc_cli_radio_prefs(node, 0u, 0u, cmd, cmd_len, resp, resp_cap);
    }

    /* 14-15. get/set repeat */
    if (mc_str_eq(cmd, cmd_len, "get repeat")) {
        mc_buf_puts(resp, resp_cap, &pos, (node->flags & 1u) ? "> on" : "> off");
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set repeat ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = cmd_len - pfx;
        if (mc_str_eq(a, alen, "on")) {
            node->flags |= 1u;
            mc_buf_puts(resp, resp_cap, &pos, "OK - repeat is now ON");
        } else if (mc_str_eq(a, alen, "off")) {
            node->flags &= (u16)~1u;
            mc_buf_puts(resp, resp_cap, &pos, "OK - repeat is now OFF");
        } else {
            mc_buf_puts(resp, resp_cap, &pos, "Err - bad params");
        }
        return pos;
    }

    /* 16-17. get/set lat/lon */
    if (mc_str_eq(cmd, cmd_len, "get lat")) {
        mc_buf_puts(resp, resp_cap, &pos, "> ");
        put_micro(resp, resp_cap, &pos, node->lat_udeg);
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "get lon")) {
        mc_buf_puts(resp, resp_cap, &pos, "> ");
        put_micro(resp, resp_cap, &pos, node->lon_udeg);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set lat ")) != 0u) {
        i32 lat = 0;
        if (!parse_micro(cmd + pfx, cmd_len - pfx, &lat, 90000000u)) {
            mc_buf_puts(resp, resp_cap, &pos, "Err - out of range");
            return pos;
        }
        node->lat_udeg = lat;
        mc_buf_puts(resp, resp_cap, &pos, "OK");
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set lon ")) != 0u) {
        i32 lon = 0;
        if (!parse_micro(cmd + pfx, cmd_len - pfx, &lon, 180000000u)) {
            mc_buf_puts(resp, resp_cap, &pos, "Err - out of range");
            return pos;
        }
        node->lon_udeg = lon;
        mc_buf_puts(resp, resp_cap, &pos, "OK");
        return pos;
    }

    /* 18-19. get/set flood.max */
    if (mc_str_eq(cmd, cmd_len, "get flood.max")) {
        mc_buf_puts(resp, resp_cap, &pos, "> ");
        mc_buf_put_u32(resp, resp_cap, &pos, node->max_hops);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set flood.max ")) != 0u) {
        u32 v = 0u;
        if (!parse_u32_trim(cmd + pfx, cmd_len - pfx, &v) || v > 64u) {
            mc_buf_puts(resp, resp_cap, &pos, "Error, max 64");
            return pos;
        }
        node->max_hops = (u8)v;
        node->flags |= NODE_FLAG_FLOOD_MAX_SET;
        mc_buf_puts(resp, resp_cap, &pos, "OK");
        return pos;
    }

    /* 20. advert.zerohop */
    if (mc_str_eq(cmd, cmd_len, "advert.zerohop")) {
        node->flags = (u16)((node->flags | NODE_FLAG_ADVERT | NODE_FLAG_ADVERT_ZEROHOP) & ~NODE_FLAG_ADVERT_FLOOD);
        mc_buf_puts(resp, resp_cap, &pos, "OK - zerohop advert sent");
        return pos;
    }

    /* 21. clear stats */
    if (mc_str_eq(cmd, cmd_len, "clear stats")) {
        mc_stats_reset(node);
        mc_buf_puts(resp, resp_cap, &pos, "(OK - stats reset)");
        return pos;
    }

    /* 22. poweroff / shutdown */
    if (mc_str_eq(cmd, cmd_len, "poweroff") || mc_str_eq(cmd, cmd_len, "shutdown")) {
        node->flags |= NODE_FLAG_POWEROFF;
        mc_buf_puts(resp, resp_cap, &pos, "OK - powering off");
        return pos;
    }

    /* 23. reboot */
    if (mc_str_eq(cmd, cmd_len, "reboot")) {
        node->flags |= NODE_FLAG_REBOOT;
        mc_buf_puts(resp, resp_cap, &pos, "OK - rebooting (~10s offline)");
        return pos;
    }

    /* 24. mcep / mcep features (alias: mcrs) */
    if (mc_str_eq(cmd, cmd_len, "mcep features") || mc_str_eq(cmd, cmd_len, "get features")) {
        return mc_cli_format_mcep_features(node, resp, resp_cap);
    }
    if (mc_str_eq(cmd, cmd_len, "mcep") || mc_str_eq(cmd, cmd_len, "mcrs")) {
        return mc_cli_format_mcep(node, resp, resp_cap);
    }

    /* 25. fw */
    if (mc_str_eq(cmd, cmd_len, "fw")) {
        mc_buf_puts(resp, resp_cap, &pos, "> " OMMESH_FW_VER " (no pending update)");
        return pos;
    }

    /* 26-27. get/set led */
    if (mc_str_eq(cmd, cmd_len, "get led")) {
        mc_buf_puts(resp, resp_cap, &pos, (node->flags & NODE_FLAG_LED_OFF) ? "> off" : "> on");
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set led ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = cmd_len - pfx;
        if (mc_str_eq(a, alen, "on") || mc_str_eq(a, alen, "1")) {
            node->flags &= (u16)~NODE_FLAG_LED_OFF;
            u8 *le = (u8 *)mc_weak_ptr(&g_comp_led_en);
            if (le) *le = 1u;
            mc_buf_puts(resp, resp_cap, &pos, "OK");
        } else if (mc_str_eq(a, alen, "off") || mc_str_eq(a, alen, "0")) {
            node->flags |= NODE_FLAG_LED_OFF;
            u8 *le = (u8 *)mc_weak_ptr(&g_comp_led_en);
            if (le) *le = 0u;
            mc_buf_puts(resp, resp_cap, &pos, "OK");
        } else {
            mc_buf_puts(resp, resp_cap, &pos, "Error: on or off");
        }
        return pos;
    }

#if !defined(ROLE_COMPANION)
    /* 28. setperm */
    if ((pfx = mc_str_starts(cmd, cmd_len, "setperm ")) != 0u) {
        cmd_setperm(cmd + pfx, cmd_len - pfx, resp, resp_cap, &pos);
        return pos;
    }

    /* 29. get acl (serial-only!) */
    if (mc_str_eq(cmd, cmd_len, "get acl")) {
        if (g_rptr_cli_non_serial != 0u || g_rptr_cli_sender_ts != 0u) {
            mc_buf_puts(resp, resp_cap, &pos, "Unknown command");
            return pos;
        }
        u32 cnt = g_rptr_admin_cnt;
        if (cnt > 16u) cnt = 16u;
        u32 emitted = 0u;
        for (u32 i = 0u; i < cnt; i++) {
            if (g_rptr_admin_acl[i].perm == 0u) continue;
            mc_buf_put_hex_byte(resp, resp_cap, &pos, g_rptr_admin_acl[i].perm);
            mc_buf_putc(resp, resp_cap, &pos, ' ');
            mc_buf_put_hex(resp, resp_cap, &pos, g_rptr_admin_acl[i].pub32, 32u);
            mc_buf_putc(resp, resp_cap, &pos, '\n');
            emitted++;
        }
        if (emitted == 0u) {
            mc_buf_puts(resp, resp_cap, &pos, "ACL: empty");
        }
        return pos;
    }

    /* 30. MCSP spooler CLI (set spooler on|off, spooler stats|acl|ttl|clear) */
    if (mc_spooler_cli) {
        u32 sn = mc_spooler_cli(node, cmd, cmd_len, resp, resp_cap);
        if (sn > 0u) return sn;
    }
#endif /* !ROLE_COMPANION */

    /* 31. powersaving / bridge.enabled */
    return mc_powersave_cli(node, cmd, cmd_len, resp, resp_cap);
}
