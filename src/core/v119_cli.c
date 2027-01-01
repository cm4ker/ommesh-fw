/* ============================================================================
 * MeshCore Core — v1.19 Common CLI Extensions & Shared State
 *   - #4014: get/set ro.password, password <pw> conflict checks
 *   - #3682: get/set flood.max.unscoped, get/set flood.max.advert
 *   - #3815: get/set advert.loc
 *   - #3785: get/set adc.multiplier
 *   - #3754: get/set ble.name
 *   - #3610/#3617: get/set fractional tz.offset
 * ============================================================================ */
#include "mc_core.h"
#include "mc_board.h"

#if !defined(ROLE_REPEATER)
extern i32 g_comp_tz_sec    __attribute__((weak));
extern u8  g_comp_ts_dirty  __attribute__((weak));
extern u8  g_comp_gps_dirty __attribute__((weak));
#endif

extern u32 mc_v119_gps_cli(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap) __attribute__((weak));
extern u32 mc_cli_ext(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap) __attribute__((weak));
extern void hal_batt_ema_reset(void) __attribute__((weak));
extern u32  hal_read_batt_mv(void)   __attribute__((weak));

u8        g_rptr_ro_pass[16];
u8        g_comp_ble_name[32];
GpsCliCfg g_gps_cli_cfg;

#if !defined(ROLE_COMPANION)
static bool parse_u32_strict(const u8 *s, u32 len, u32 *out) {
    if (len == 0u) return false;
    u32 acc = 0u;
    for (u32 i = 0u; i < len; i++) {
        if (s[i] < '0' || s[i] > '9') return false;
        acc = acc * 10u + (u32)(s[i] - '0');
    }
    *out = acc;
    return true;
}
#endif

static bool parse_milli(const u8 *s, u32 len, u32 *out) {
    if (len == 0u) return false;
    u32 acc = 0u;
    u32 i = 0u;
    bool saw_digit = false;
    while (i < len && s[i] != '.') {
        if (s[i] < '0' || s[i] > '9') return false;
        saw_digit = true;
        acc = acc * 10u + (u32)(s[i] - '0');
        if (acc > 10u) return false;
        i++;
    }
    acc *= 1000u;
    if (i < len && s[i] == '.') {
        i++;
        u32 weight = 100u;
        while (i < len) {
            if (s[i] < '0' || s[i] > '9') return false;
            saw_digit = true;
            if (weight > 0u) {
                acc += (u32)(s[i] - '0') * weight;
                weight = (weight == 100u) ? 10u : (weight == 10u) ? 1u : 0u;
            }
            i++;
        }
    }
    if (!saw_digit || acc > 10000u) return false;
    *out = acc;
    return true;
}

static void put_milli(u8 *out, u32 cap, u32 *pos, u32 val_x1000) {
    u32 frac = 0u;
    u32 whole = mc_udivmod32(val_x1000, 1000u, &frac);
    mc_buf_put_u32(out, cap, pos, whole);
    mc_buf_putc(out, cap, pos, '.');
    u32 r1 = 0u;
    u32 d0 = mc_udivmod32(frac, 100u, &r1);
    u32 d2 = 0u;
    u32 d1 = mc_udivmod32(r1, 10u, &d2);
    mc_buf_putc(out, cap, pos, (u8)('0' + d0));
    mc_buf_putc(out, cap, pos, (u8)('0' + d1));
    mc_buf_putc(out, cap, pos, (u8)('0' + d2));
}

static u32 default_adc_mult_x1000(void) {
    const McBoardDesc *bd = mc_board_desc();
    if (!bd || (bd->hw_caps & HW_CAP_ADC_MULT) == 0u || bd->batt_scale == 0u) return 0u;
#if defined(ARCH_ARM)
    /* ARM g_board_desc.batt_scale stores mV/LSB * 1000; convert to divider ratio * 1000
     * to match `set adc.multiplier` units (V_fs = (6 - gain) * 600 mV, 12-bit SAADC). */
    u32 gain = (bd->batt_gain <= 5u) ? (u32)bd->batt_gain : 0u;
    u32 vfs  = (6u - gain) * 600u;
    return mc_udiv32((u32)bd->batt_scale * 4096u + (vfs >> 1), vfs);
#else
    return (u32)bd->batt_scale;
#endif
}

static bool parse_tz_q(const u8 *s, u32 len, i32 *out_q) {
    if (len == 0u) return false;
    bool neg = false;
    u32 i = 0u;
    if (s[0] == '-') {
        neg = true;
        i = 1u;
    } else if (s[0] == '+') {
        i = 1u;
    }
    if (i >= len) return false;

    u32 hrs = 0u;
    u32 digits = 0u;
    while (i < len && s[i] != '.') {
        if (s[i] < '0' || s[i] > '9') return false;
        hrs = hrs * 10u + (u32)(s[i] - '0');
        if (hrs > 14u) return false;
        digits++;
        i++;
    }
    if (digits == 0u) return false;

    u32 q = hrs << 2;
    if (i < len && s[i] == '.') {
        i++;
        u32 flen = len - i;
        if (flen < 1u || flen > 2u) return false;
        if (s[i] < '0' || s[i] > '9') return false;
        u32 hund = (u32)(s[i] - '0') * 10u;
        if (flen == 2u) {
            if (s[i + 1u] < '0' || s[i + 1u] > '9') return false;
            hund += (u32)(s[i + 1u] - '0');
        }
        if (hund == 0u)       { /* +0 */ }
        else if (hund == 25u) { q += 1u; }
        else if (hund == 50u) { q += 2u; }
        else if (hund == 75u) { q += 3u; }
        else return false;
    }

    i32 sq = neg ? -(i32)q : (i32)q;
    if (sq < -48 || sq > 56) return false;
    *out_q = sq;
    return true;
}

static void put_tz_q(u8 *out, u32 cap, u32 *pos, i32 q) {
    static const char *const k_frac[4] = { ".0", ".25", ".5", ".75" };
    if (q < 0) {
        mc_buf_putc(out, cap, pos, '-');
        q = -q;
    }
    mc_buf_put_u32(out, cap, pos, (u32)q >> 2);
    mc_buf_puts(out, cap, pos, k_frac[(u32)q & 3u]);
}

u32 mc_v119_pw_conflict(const NodeState *node, const u8 *pw, u32 pw_len, u32 kind) {
    if (pw_len == 0u) return 0u;
    if (pw_len > 15u) pw_len = 15u;

    if (kind != 0u && mc_str_eq(pw, pw_len, (const char *)node->admin_pass)) {
        return 1u;
    }
    if (kind != 1u && node->guest_pass[0] != 0u &&
        mc_str_eq(pw, pw_len, (const char *)node->guest_pass)) {
        return 1u;
    }
    if (kind != 2u && g_rptr_ro_pass[0] != 0u &&
        mc_str_eq(pw, pw_len, (const char *)g_rptr_ro_pass)) {
        return 1u;
    }
    return 0u;
}

u32 mc_v119_cli_ext(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap) {
    u32 pos = 0u;
    u32 pfx;

#if !defined(ROLE_COMPANION)
    /* 1. get ro.password */
    if (mc_str_eq(cmd, cmd_len, "get ro.password")) {
        mc_buf_puts(resp, resp_cap, &pos, "> ");
        mc_buf_puts(resp, resp_cap, &pos, (const char *)g_rptr_ro_pass);
        return pos;
    }

    /* 2. set ro.password (clear) */
    if (mc_str_eq(cmd, cmd_len, "set ro.password")) {
        g_rptr_ro_pass[0] = 0u;
        mc_buf_puts(resp, resp_cap, &pos, "OK");
        return pos;
    }

    /* 3. set ro.password <pw> */
    if ((pfx = mc_str_starts(cmd, cmd_len, "set ro.password ")) != 0u) {
        const u8 *pw = cmd + pfx;
        u32 n = cmd_len - pfx;
        if (n > 15u) n = 15u;
        if (mc_v119_pw_conflict(node, pw, n, 2u)) {
            mc_buf_puts(resp, resp_cap, &pos, "Error, must differ from admin and guest passwords");
            return pos;
        }
        memcpy(g_rptr_ro_pass, pw, n);
        g_rptr_ro_pass[n] = 0u;
        mc_buf_puts(resp, resp_cap, &pos, "OK");
        return pos;
    }

    /* 4. password <pw> */
    if ((pfx = mc_str_starts(cmd, cmd_len, "password ")) != 0u) {
        const u8 *pw = cmd + pfx;
        u32 n = cmd_len - pfx;
        if (n > 15u) n = 15u;
        if (mc_v119_pw_conflict(node, pw, n, 0u)) {
            mc_buf_puts(resp, resp_cap, &pos, "Error, must differ from guest and ro passwords");
            return pos;
        }
        memcpy(node->admin_pass, pw, n);
        node->admin_pass[n] = 0u;
        mc_buf_puts(resp, resp_cap, &pos, "password now: ");
        mc_buf_puts(resp, resp_cap, &pos, (const char *)node->admin_pass);
        return pos;
    }

    /* 5. get/set flood.max.unscoped */
    if (mc_str_eq(cmd, cmd_len, "get flood.max.unscoped")) {
        mc_buf_puts(resp, resp_cap, &pos, "> ");
        mc_buf_put_u32(resp, resp_cap, &pos, node->flood_max_unscoped);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set flood.max.unscoped ")) != 0u) {
        u32 v = 0u;
        if (!parse_u32_strict(cmd + pfx, cmd_len - pfx, &v) || v > 64u) {
            mc_buf_puts(resp, resp_cap, &pos, "Err - out of range");
            return pos;
        }
        node->flood_max_unscoped = (u8)v;
        node->flags |= NODE_FLAG_FLOOD_UNSCOPED_SET;
        mc_buf_puts(resp, resp_cap, &pos, "OK");
        return pos;
    }

    /* 6. get/set flood.max.advert */
    if (mc_str_eq(cmd, cmd_len, "get flood.max.advert")) {
        mc_buf_puts(resp, resp_cap, &pos, "> ");
        mc_buf_put_u32(resp, resp_cap, &pos, node->flood_max_advert);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set flood.max.advert ")) != 0u) {
        u32 v = 0u;
        if (!parse_u32_strict(cmd + pfx, cmd_len - pfx, &v) || v > 64u) {
            mc_buf_puts(resp, resp_cap, &pos, "Err - out of range");
            return pos;
        }
        node->flood_max_advert = (u8)v;
        node->flags |= NODE_FLAG_FLOOD_ADVERT_SET;
        mc_buf_puts(resp, resp_cap, &pos, "OK");
        return pos;
    }
#endif

    /* 7. get/set advert.loc (#3815) */
    if (mc_str_eq(cmd, cmd_len, "get advert.loc")) {
        const char *s = (node->advert_loc_policy == ADVERT_LOC_NONE)  ? "> none"
                      : (node->advert_loc_policy == ADVERT_LOC_SHARE) ? "> share"
                      : (node->advert_loc_policy == ADVERT_LOC_PREFS) ? "> prefs"
                                                                      : "Error, invalid policy";
        mc_buf_puts(resp, resp_cap, &pos, s);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set advert.loc ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = cmd_len - pfx;
        if (mc_str_eq(a, alen, "none"))       node->advert_loc_policy = ADVERT_LOC_NONE;
        else if (mc_str_eq(a, alen, "share")) node->advert_loc_policy = ADVERT_LOC_SHARE;
        else if (mc_str_eq(a, alen, "prefs")) node->advert_loc_policy = ADVERT_LOC_PREFS;
        else {
            mc_buf_puts(resp, resp_cap, &pos, "Error, invalid policy");
            return pos;
        }
        mc_buf_puts(resp, resp_cap, &pos, "OK");
        return pos;
    }

    /* 8. get/set adc.multiplier (#3785) */
    if (mc_str_eq(cmd, cmd_len, "get adc.multiplier")) {
        u32 v = node->adc_mult_x1000 & (u32)~MC_ADC_SCALE_LSB;
        if (v == 0u) v = default_adc_mult_x1000();
        mc_buf_puts(resp, resp_cap, &pos, "> ");
        put_milli(resp, resp_cap, &pos, v);
        return pos;
    }
#if defined(ARCH_ARM)
    if (mc_str_eq(cmd, cmd_len, "get adc.multiplier.unit")) {
        mc_buf_puts(resp, resp_cap, &pos, node->adc_mult_x1000 == 0u ? "> default" :
                    (node->adc_mult_x1000 & MC_ADC_SCALE_LSB) ? "> mV/LSB" : "> divider");
        return pos;
    }
    u32 lsb_pfx = mc_str_starts(cmd, cmd_len, "set adc.multiplier.lsb ");
#else
    const u32 lsb_pfx = 0u;
#endif
    pfx = lsb_pfx ? lsb_pfx : mc_str_starts(cmd, cmd_len, "set adc.multiplier ");
    if (pfx != 0u) {
        u32 m = 0u;
        if (!parse_milli(cmd + pfx, cmd_len - pfx, &m)) {
            mc_buf_puts(resp, resp_cap, &pos, "Error, must be from 0 to 10");
            return pos;
        }
        node->adc_mult_x1000 = (u16)(m | ((m && lsb_pfx) ? MC_ADC_SCALE_LSB : 0u));
        void (*ema_rst)(void) = (void (*)(void))mc_weak_ptr((void *)hal_batt_ema_reset);
        if (ema_rst) ema_rst();
        u32 (*read_batt)(void) = (u32 (*)(void))mc_weak_ptr((void *)hal_read_batt_mv);
        if (read_batt) {
            u32 mv = read_batt();
            if (mv != 0u) node->batt_mv = (u16)mv;
        }
        if (m == 0u) {
            mc_buf_puts(resp, resp_cap, &pos, "OK - using default board multiplier");
        } else {
            mc_buf_puts(resp, resp_cap, &pos, "OK - multiplier set to ");
            put_milli(resp, resp_cap, &pos, m);
#if defined(ARCH_ARM)
            if (lsb_pfx) mc_buf_puts(resp, resp_cap, &pos, " mV/LSB");
#endif
        }
        return pos;
    }

    /* 9. get/set ble.name (#3754) */
    if (mc_str_eq(cmd, cmd_len, "get ble.name")) {
        mc_buf_puts(resp, resp_cap, &pos, "> ");
        if (g_comp_ble_name[0] != 0u) {
            mc_buf_puts(resp, resp_cap, &pos, (const char *)g_comp_ble_name);
        } else {
            mc_buf_puts(resp, resp_cap, &pos, "MeshCore-");
            mc_buf_puts(resp, resp_cap, &pos, (const char *)node->node_name);
        }
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "set ble.name")) {
        g_comp_ble_name[0] = 0u;
        mc_buf_puts(resp, resp_cap, &pos, "> BLE name reset to MeshCore-");
        mc_buf_puts(resp, resp_cap, &pos, (const char *)node->node_name);
        mc_buf_puts(resp, resp_cap, &pos, " (reboot to apply)");
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set ble.name ")) != 0u) {
        const u8 *nm = cmd + pfx;
        u32 n = cmd_len - pfx;
        if (n == 0u) {
            mc_buf_puts(resp, resp_cap, &pos, "Error, bad chars");
            return pos;
        }
        if (n > 31u) n = 31u;
        for (u32 i = 0u; i < n; i++) {
            if (nm[i] < 0x20u || nm[i] == 0x7Fu) {
                mc_buf_puts(resp, resp_cap, &pos, "Error, bad chars");
                return pos;
            }
        }
        memcpy(g_comp_ble_name, nm, n);
        g_comp_ble_name[n] = 0u;
        mc_buf_puts(resp, resp_cap, &pos, "> BLE name is now ");
        mc_buf_puts(resp, resp_cap, &pos, (const char *)g_comp_ble_name);
        mc_buf_puts(resp, resp_cap, &pos, " (reboot to apply)");
        return pos;
    }

    /* 10. get/set tz.offset (#3610, #3617) */
    if (mc_str_eq(cmd, cmd_len, "get tz.offset")) {
        mc_buf_puts(resp, resp_cap, &pos, "> ");
        put_tz_q(resp, resp_cap, &pos, (i32)node->tz_quarter_hrs);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set tz.offset ")) != 0u) {
        i32 q = 0;
        if (!parse_tz_q(cmd + pfx, cmd_len - pfx, &q)) {
            mc_buf_puts(resp, resp_cap, &pos, "Error, must be from -12 to +14");
            return pos;
        }
        node->tz_quarter_hrs = (i8)q;
#if !defined(ROLE_REPEATER)
        if (&g_comp_tz_sec)    g_comp_tz_sec    = q * 900;
        if (&g_comp_ts_dirty)  g_comp_ts_dirty  = 1u;
        if (&g_comp_gps_dirty) g_comp_gps_dirty = 1u;
#endif
        mc_buf_puts(resp, resp_cap, &pos, "OK");
        return pos;
    }

    /* Fallthrough to GPS CLI & cli_ext */
    if (mc_v119_gps_cli) {
        u32 r = mc_v119_gps_cli(node, cmd, cmd_len, resp, resp_cap);
        if (r != 0u) return r;
    }
    if (mc_cli_ext) {
        return mc_cli_ext(node, cmd, cmd_len, resp, resp_cap);
    }
    return 0u;
}
