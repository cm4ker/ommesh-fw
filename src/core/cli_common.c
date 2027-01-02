/* ============================================================================
 * MeshCore Core — Shared Console API Helpers, Radio Prefs, GPS & Sensors CLI
 * Used by both Repeater (mc_repeater_cli) and Companion (CMD_RUN_CLI_COMMAND).
 * Zero libc/libgcc/FPU; Xtensa dc232b safe (uses mc_udiv32/mc_udivmod32 only).
 * ============================================================================ */
#include "mc_core.h"
#include "mc_board.h"
#include "mc_hal.h"

extern u8   g_ui_gps_valid __attribute__((weak));
extern u8   g_ui_gps_sats __attribute__((weak));
extern u32  g_gps_rx_bytes __attribute__((weak));
extern u32  g_gps_nmea_cnt __attribute__((weak));
extern u32  g_fem_lna_en   __attribute__((weak));
extern void hal_radio_fem_mode(u32 mode) __attribute__((weak));

const char *mc_cli_board_name(u8 board_id, const char *fallback) {
    if (board_id == BOARD_HELTEC_V4_R8) return "heltec-v4-r8";
#if MC_HAS_WIFI
    if (board_id == BOARD_HELTEC_V4) {
        /* Report the detected FEM variant without changing the OTA board ID. */
        return mc_heltec_v4_has_kct8103l() ? "heltec-v4.3" : "heltec-v4";
    }
#endif
    return fallback;
}

static u32 radio_max_freq_hz(const NodeState *node) {
    const McBoardDesc *bd = mc_board_desc();
    if (bd && (!node || node->board_id == 0u || node->board_id == bd->board_id)) {
        return (bd->radio_chip == RADIO_CHIP_LR2021) ? 2500000000u : 960000000u;
    }
    if (node && node->board_id != 0u) {
        return (node->board_id == BOARD_XIAO_C6) ? 2500000000u : 960000000u;
    }
#if defined(ARCH_RV32)
    return 2500000000u;
#else
    return 960000000u;
#endif
}

static bool board_has_fem_rxgain(const NodeState *node) {
    if (!node) return false;
    const McBoardDesc *bd = mc_board_desc();
    if (bd && (node->board_id == 0u || node->board_id == bd->board_id)) {
        if ((bd->hw_caps & HW_CAP_FEM_LNA) == 0u) return false;
        if (bd->board_id == BOARD_T096 || bd->board_id == BOARD_HELTEC_V4_R8) return true;
        u32 *fk = (u32 *)mc_weak_ptr((void *)&g_fem_kind);
        /* On Xtensa V4 hardware, g_fem_kind is 0 for GC1109 (V4.0/V4.2, no LNA bypass)
         * and 1 for KCT8103L (V4.3, controllable RX LNA). When absent (non-HAL unit tests),
         * treat FEM_LNA board as supporting FEM RX gain. */
        return fk ? (*fk != 0u) : true;
    }
    if (node->board_id == BOARD_T096 || node->board_id == BOARD_HELTEC_V4_R8) return true;
    if (node->board_id == BOARD_HELTEC_V4) {
        u32 *fk = (u32 *)mc_weak_ptr((void *)&g_fem_kind);
        return fk ? (*fk != 0u) : true;
    }
    return false;
}

extern u32 mc_timesync_get_clock_state(void) __attribute__((weak));

/* A sender's timestamp is remembered against replays. One from a phone that lives in the future
 * would shut its owner out until then, so it is not accepted when our own clock is known good. */
bool mc_cli_ts_plausible(const NodeState *node, u32 sender_ts) {
    u32 (*state_fn)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_timesync_get_clock_state);
    if (!state_fn || state_fn() != TIME_CLOCK_TRUSTED || node->rtc_sec < 1715806200u) return true;
    return sender_ts <= node->rtc_sec || sender_ts - node->rtc_sec <= 86400u;
}

/* Commands that change nothing: running one twice does no harm, so its timestamp is not worth
 * a flash write. Anything not listed counts as a change. */
bool mc_cli_is_read_only(const u8 *cmd, u32 len) {
    static const char *const k_ro[] = { "stats", "stats-core", "stats-radio", "stats-packets",
                                        "clock", "ver", "board", "neighbors", "wifi status",
                                        "cpu diag" };
    while (len > 0u && cmd[0] == ' ') { cmd++; len--; }
    if (len > 3u && cmd[2] == '|') { cmd += 3u; len -= 3u; }    /* "NN|" app prefix */
    while (len > 0u && cmd[0] == ' ') { cmd++; len--; }
    while (len > 0u && (cmd[len - 1u] == ' ' || cmd[len - 1u] == '\r' || cmd[len - 1u] == '\n')) len--;
    if (mc_str_starts(cmd, len, "get ") != 0u) return true;
    for (u32 i = 0u; i < sizeof(k_ro) / sizeof(k_ro[0]); i++) {
        if (mc_str_eq(cmd, len, k_ro[i])) return true;
    }
    return false;
}

CliPrefs g_cli_prefs;

void mc_cli_prefs_reset(void) {
    memset(&g_cli_prefs, 0, sizeof(g_cli_prefs));
}

void mc_cli_prefs_ensure_init(void) {
    if (g_cli_prefs.inited) return;
    g_cli_prefs.inited                = 1u;
    g_cli_prefs.cad_enabled           = 0u;
    g_cli_prefs.rx_boosted_gain       = 1u;
    g_cli_prefs.fem_rxgain            = 1u;
    g_cli_prefs.tx_delay_x1000        = 500u;
    g_cli_prefs.direct_tx_delay_x1000 = 300u;
    g_cli_prefs.max_resend_attempts   = 2u;
    g_cli_prefs.af_x1000              = 1000u; /* 50.0% dutycycle */
    g_cli_prefs.batt_cutoff_mv        = BATT_CUTOFF_DEFAULT_MV;
    g_cli_prefs.batt_resume_mv        = BATT_RESUME_DEFAULT_MV;
    g_cli_prefs.batt_sleep_min        = BATT_SLEEP_DEFAULT_MIN;
    g_cli_prefs.flood_advert_interval = 47u;
    g_cli_prefs.gps_interval_h        = 6u;
    g_cli_prefs.bridge_delay_ms       = 500u;
    g_cli_prefs.bridge_channel        = 1u;
    g_cli_prefs.bridge_baud           = 115200u;
    memcpy(g_cli_prefs.bridge_secret, "LVSITANOS", 10u);
    memcpy(g_cli_prefs.fw_server, "nw.ommesh.ru", 13u);
    g_cli_prefs.mqtt_status_cfg       = 1u;
    g_cli_prefs.mqtt_packets          = 1u;
    g_cli_prefs.mqtt_tx               = 1u;
    g_cli_prefs.screen_timeout_s      = UI_SCREEN_TIMEOUT_DEFAULT_S;
    g_cli_prefs.screen_home           = 0u;
#if !defined(ROLE_COMPANION) && MC_HAS_WIFI
    if (g_rptr_mqtt_iata[0] == 0u) {
        memcpy(g_rptr_mqtt_iata, "UNSET", 6u);
    }
#endif
}

bool mc_cli_is_valid_name(const u8 *s, u32 len) {
    if (len == 0u) return false;
    for (u32 i = 0u; i < len; i++) {
        u8 c = s[i];
        if (c == '[' || c == ']' || c == '\\' || c == ':' ||
            c == ',' || c == '?' || c == '*' || c < 0x20u || c == 0x7Fu) {
            return false;
        }
    }
    return true;
}

const char *mc_cli_screen_home_name(u8 page, u32 is_comp) {
    if (is_comp) {
        switch (page) {
            case 0u: return "home";
            case 1u: return "msgs";
            case 2u: return "nodes";
            case 3u: return "radio";
            case 4u: return "gps";
            case 5u: return "ota";
            case 6u: return "advert";
            default: return "home";
        }
    }
    switch (page) {
        case 0u: return "home";
        case 1u: return "nodes";
        case 2u: return "stats";
        case 3u: return "radio";
        case 4u: return "power";
        case 5u: return "archive";
        default: return "home";
    }
}

bool mc_cli_parse_screen_home(const u8 *s, u32 len, u32 is_comp, u8 *out_page) {
    if (!s || len == 0u || !out_page) return false;
    u32 max_p = is_comp ? 6u : 5u;
    u32 v = 0u;
    if (mc_cli_parse_u32(s, len, &v)) {
        if (v > max_p) return false;
        *out_page = (u8)v;
        return true;
    }
    if (mc_str_eq(s, len, "home")) { *out_page = 0u; return true; }
    if (is_comp) {
        if (mc_str_eq(s, len, "msgs") || mc_str_eq(s, len, "messages")) { *out_page = 1u; return true; }
        if (mc_str_eq(s, len, "nodes"))  { *out_page = 2u; return true; }
        if (mc_str_eq(s, len, "radio"))  { *out_page = 3u; return true; }
        if (mc_str_eq(s, len, "gps"))    { *out_page = 4u; return true; }
        if (mc_str_eq(s, len, "ota"))    { *out_page = 5u; return true; }
        if (mc_str_eq(s, len, "advert")) { *out_page = 6u; return true; }
    } else {
        if (mc_str_eq(s, len, "nodes"))  { *out_page = 1u; return true; }
        if (mc_str_eq(s, len, "stats"))  { *out_page = 2u; return true; }
        if (mc_str_eq(s, len, "radio"))  { *out_page = 3u; return true; }
        if (mc_str_eq(s, len, "power") || mc_str_eq(s, len, "sys")) { *out_page = 4u; return true; }
        if (mc_str_eq(s, len, "archive") || mc_str_eq(s, len, "spooler")) { *out_page = 5u; return true; }
    }
    return false;
}

static void put_2dig(u8 *out, u32 cap, u32 *pos, u32 v) {
    u32 lo = 0u;
    u32 hi = mc_udivmod32(v, 10u, &lo);
    mc_buf_putc(out, cap, pos, (u8)('0' + hi));
    mc_buf_putc(out, cap, pos, (u8)('0' + lo));
}

void mc_cli_fmt_utc(u32 epoch_sec, u8 *out, u32 cap, u32 *pos) {
    u32 rem_day = 0u, rem_hr = 0u;
    u32 days = mc_udivmod32(epoch_sec, 86400u, &rem_day);
    u32 hr   = mc_udivmod32(rem_day, 3600u, &rem_hr);
    u32 min  = mc_udiv32(rem_hr, 60u);

    /* Civil date from days since 1970-01-01 (Howard Hinnant, pure u32) */
    u32 z = days + 719468u;
    u32 doe = 0u;
    u32 era = mc_udivmod32(z, 146097u, &doe);
    u32 yoe = mc_udiv32(doe - mc_udiv32(doe, 1460u) + mc_udiv32(doe, 36524u)
                        - (doe == 146096u ? 1u : 0u), 365u);
    u32 y   = yoe + era * 400u;
    u32 doy = doe - (365u * yoe + (yoe >> 2) - mc_udiv32(yoe, 100u));
    u32 mp  = mc_udiv32(5u * doy + 2u, 153u);
    u32 d   = doy - mc_udiv32(153u * mp + 2u, 5u) + 1u;
    u32 m   = (mp < 10u) ? (mp + 3u) : (mp - 9u);
    if (m <= 2u) y += 1u;

    put_2dig(out, cap, pos, hr);
    mc_buf_putc(out, cap, pos, ':');
    put_2dig(out, cap, pos, min);
    mc_buf_puts(out, cap, pos, " - ");
    mc_buf_put_u32(out, cap, pos, d);
    mc_buf_putc(out, cap, pos, '/');
    mc_buf_put_u32(out, cap, pos, m);
    mc_buf_putc(out, cap, pos, '/');
    mc_buf_put_u32(out, cap, pos, y);
    mc_buf_puts(out, cap, pos, " UTC");
}

bool mc_cli_parse_u32(const u8 *s, u32 len, u32 *out) {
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

bool mc_cli_parse_i32(const u8 *s, u32 len, i32 *out) {
    while (len > 0u && *s == ' ') { s++; len--; }
    if (len == 0u) return false;
    bool neg = false;
    if (*s == '-') { neg = true; s++; len--; }
    else if (*s == '+') { s++; len--; }
    u32 mag = 0u;
    if (!mc_cli_parse_u32(s, len, &mag)) return false;
    if (mag > 0x7FFFFFFFu) mag = 0x7FFFFFFFu;
    *out = neg ? -(i32)mag : (i32)mag;
    return true;
}

static bool parse_scaled(const u8 *s, u32 len, u32 scale, u32 *out, bool round_up) {
    while (len > 0u && *s == ' ') { s++; len--; }
    while (len > 0u && s[len - 1u] == ' ') { len--; }
    if (len == 0u) return false;

    u32 whole = 0u;
    u32 i = 0u;
    bool saw = false;
    bool ovf = false;
    bool tail = false;
    while (i < len && s[i] != '.') {
        if (s[i] < '0' || s[i] > '9') return false;
        saw = true;
        u32 d = (u32)(s[i] - '0');
        if (!ovf) {
            if (whole > 429496729u || (whole == 429496729u && d > 5u)) ovf = true;
            else whole = whole * 10u + d;
        }
        i++;
    }
    if (!ovf) {
        u32 max_w = mc_udiv32(0xFFFFFFFFu, scale);
        if (whole > max_w) ovf = true;
        else whole *= scale;
    }
    if (i < len && s[i] == '.') {
        i++;
        u32 wt = mc_udiv32(scale, 10u);
        while (i < len) {
            if (s[i] < '0' || s[i] > '9') return false;
            saw = true;
            u32 d = (u32)(s[i] - '0');
            if (!ovf && wt > 0u) {
                u32 add = d * wt;
                if (whole > 0xFFFFFFFFu - add) ovf = true;
                else whole += add;
                wt = mc_udiv32(wt, 10u);
            } else if (d != 0u) {
                tail = true;
            }
            i++;
        }
    }
    if (!saw) return false;
    *out = ovf ? 0xFFFFFFFFu : whole;
    if (round_up && tail && *out < 0xFFFFFFFFu) ++*out;
    return true;
}

bool mc_cli_parse_scaled(const u8 *s, u32 len, u32 scale, u32 *out) {
    return parse_scaled(s, len, scale, out, false);
}

void mc_cli_put_fixed(u8 *out, u32 cap, u32 *pos, u32 val, u32 scale, u32 min_dec) {
    u32 frac = 0u;
    u32 whole = mc_udivmod32(val, scale, &frac);
    mc_buf_put_u32(out, cap, pos, whole);
    if (scale == 10u) {
        if (min_dec > 0u || frac != 0u) {
            mc_buf_putc(out, cap, pos, '.');
            mc_buf_putc(out, cap, pos, (u8)('0' + frac));
        }
        return;
    }
    /* scale == 1000u */
    u32 r1 = 0u, d2 = 0u;
    u32 d0 = mc_udivmod32(frac, 100u, &r1);
    u32 d1 = mc_udivmod32(r1, 10u, &d2);
    u32 ndec = 3u;
    if (d2 == 0u) {
        ndec = 2u;
        if (d1 == 0u) {
            ndec = 1u;
            if (d0 == 0u && min_dec == 0u) ndec = 0u;
        }
    }
    if (ndec < min_dec) ndec = min_dec;
    if (ndec > 0u) {
        mc_buf_putc(out, cap, pos, '.');
        mc_buf_putc(out, cap, pos, (u8)('0' + d0));
        if (ndec >= 2u) mc_buf_putc(out, cap, pos, (u8)('0' + d1));
        if (ndec >= 3u) mc_buf_putc(out, cap, pos, (u8)('0' + d2));
    }
}

static void put_freq_mhz(u8 *out, u32 cap, u32 *pos, u32 freq_hz) {
    u32 rem = 0u;
    u32 mhz = mc_udivmod32(freq_hz, 1000000u, &rem);
    mc_buf_put_u32(out, cap, pos, mhz);
    mc_buf_putc(out, cap, pos, '.');
    mc_buf_put_3dig(out, cap, pos, mc_udiv32(rem, 1000u));
}

static void put_dc_pct_x10(u8 *out, u32 cap, u32 *pos, u32 af_x1000) {
    u32 denom = af_x1000 + 1000u;
    u32 dc_x10 = mc_udiv32(1000000u + (denom >> 1), denom);
    if (dc_x10 > 1000u) dc_x10 = 1000u;
    mc_cli_put_fixed(out, cap, pos, dc_x10, 10u, 1u);
    mc_buf_putc(out, cap, pos, '%');
}

static u32 split_csv(const u8 *s, u32 len, const u8 **parts, u32 *plens, u32 max_p) {
    u32 cnt = 0u, cur = 0u;
    while (cnt < max_p) {
        u32 start = cur;
        while (cur < len && s[cur] != ',') cur++;
        parts[cnt] = s + start;
        plens[cnt] = cur - start;
        cnt++;
        if (cur >= len) break;
        cur++;
    }
    return cnt;
}

static bool str_eq_ci(const u8 *a, u32 alen, const char *lit) {
    u32 i = 0u;
    while (lit[i] != '\0') {
        if (i >= alen) return false;
        u8 ca = a[i];
        u8 cb = (u8)lit[i];
        if (ca >= 'A' && ca <= 'Z') ca = (u8)(ca + 32u);
        if (cb >= 'A' && cb <= 'Z') cb = (u8)(cb + 32u);
        if (ca != cb) return false;
        i++;
    }
    return i == alen;
}

static bool parse_batt_mv_range(const u8 *a, u32 alen,
                                u32 min_mv, u32 max_mv, u32 def_mv, u32 *out_mv) {
    while (alen > 0u && *a == ' ') { a++; alen--; }
    while (alen > 0u && a[alen - 1u] == ' ') alen--;
    if (alen == 0u) return false;

    if (str_eq_ci(a, alen, "off") || mc_str_eq(a, alen, "0")) {
        *out_mv = 0u;
        return true;
    }
    if (str_eq_ci(a, alen, "default")) {
        *out_mv = def_mv;
        return true;
    }

    bool unit_mv = false;
    bool unit_v  = false;
    if (alen >= 3u) {
        u8 c1 = a[alen - 2u] | 0x20u;
        u8 c2 = a[alen - 1u] | 0x20u;
        if (c1 == 'm' && c2 == 'v') {
            unit_mv = true;
            alen -= 2u;
        }
    }
    if (!unit_mv && alen >= 2u && (a[alen - 1u] | 0x20u) == 'v') {
        unit_v = true;
        alen -= 1u;
    }
    while (alen > 0u && a[alen - 1u] == ' ') alen--;
    if (alen == 0u) return false;

    u32 mv = 0u;
    if (unit_mv) {
        if (!mc_cli_parse_u32(a, alen, &mv)) return false;
    } else if (unit_v) {
        if (!mc_cli_parse_scaled(a, alen, 1000u, &mv)) return false;
    } else {
        bool has_dot = false;
        for (u32 i = 0u; i < alen; i++) {
            if (a[i] == '.') { has_dot = true; break; }
        }
        if (has_dot) {
            if (!mc_cli_parse_scaled(a, alen, 1000u, &mv)) return false;
        } else {
            u32 raw = 0u;
            if (!mc_cli_parse_u32(a, alen, &raw)) return false;
            mv = (raw <= 10u) ? (raw * 1000u) : raw;
        }
    }

    if (mv < min_mv || mv > max_mv) return false;
    *out_mv = mv;
    return true;
}

static bool parse_batt_sleep_min(const u8 *a, u32 alen, u32 *out_min) {
    while (alen > 0u && *a == ' ') { a++; alen--; }
    while (alen > 0u && a[alen - 1u] == ' ') alen--;
    if (alen == 0u) return false;

    if (str_eq_ci(a, alen, "default")) {
        *out_min = BATT_SLEEP_DEFAULT_MIN;
        return true;
    }
    if (alen >= 4u && (a[alen - 3u] | 0x20u) == 'm' &&
        (a[alen - 2u] | 0x20u) == 'i' && (a[alen - 1u] | 0x20u) == 'n') {
        alen -= 3u;
    } else if (alen >= 2u && (a[alen - 1u] | 0x20u) == 'm') {
        alen -= 1u;
    }
    while (alen > 0u && a[alen - 1u] == ' ') alen--;
    u32 mins = 0u;
    if (!mc_cli_parse_u32(a, alen, &mins) || mins < BATT_SLEEP_MIN_MIN || mins > BATT_SLEEP_MAX_MIN) {
        return false;
    }
    *out_min = mins;
    return true;
}

static bool parse_onoff(const u8 *a, u32 alen, u8 *out) {
    while (alen > 0u && *a == ' ') { a++; alen--; }
    while (alen > 0u && a[alen - 1u] == ' ') { alen--; }
    if (mc_str_eq(a, alen, "on") || mc_str_eq(a, alen, "1")) { *out = 1u; return true; }
    if (mc_str_eq(a, alen, "off") || mc_str_eq(a, alen, "0")) { *out = 0u; return true; }
    return false;
}

/* ============================================================================
 * Common Radio, Routing-Interval & Board FEM CLI (Repeater + Companion)
 * ============================================================================ */
u32 mc_cli_radio_prefs(NodeState *node, u32 serial, u32 is_comp,
                       const u8 *cmd, u32 len, u8 *resp, u32 cap) {
    mc_cli_prefs_ensure_init();
    CliPrefs *cp = &g_cli_prefs;
    u32 pos = 0u;
    u32 pfx;

    /* get/set radio */
    if (mc_str_eq(cmd, len, "get radio")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        put_freq_mhz(resp, cap, &pos, node->radio.freq_hz);
        mc_buf_putc(resp, cap, &pos, ',');
        mc_cli_put_fixed(resp, cap, &pos, node->radio.bw_hz, 1000u, 1u);
        mc_buf_putc(resp, cap, &pos, ',');
        mc_buf_put_u32(resp, cap, &pos, node->radio.sf);
        mc_buf_putc(resp, cap, &pos, ',');
        mc_buf_put_u32(resp, cap, &pos, node->radio.cr);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set radio ")) != 0u) {
        const u8 *f[4];
        u32 fl[4];
        u32 nf = split_csv(cmd + pfx, len - pfx, f, fl, 4u);
        u32 freq_hz = 0u, bw_hz = 0u, sf = 0u, cr = 0u;
        u32 eff_bw = 0u;
        if (nf < 4u ||
            !mc_cli_parse_scaled(f[0], fl[0], 1000000u, &freq_hz) ||
            !mc_cli_parse_scaled(f[1], fl[1], 1000u, &bw_hz) ||
            !mc_cli_parse_u32(f[2], fl[2], &sf) ||
            !mc_cli_parse_u32(f[3], fl[3], &cr) ||
            freq_hz < 150000000u || freq_hz > radio_max_freq_hz(node) ||
            (eff_bw = mc_radio_match_bw_hz(bw_hz)) == 0u ||
            sf < 5u || sf > 12u || cr < 5u || cr > 8u) {
            mc_buf_puts(resp, cap, &pos, "Error, invalid radio params");
            return pos;
        }
        node->radio.freq_hz = freq_hz;
        node->radio.bw_hz   = eff_bw;
        node->radio.sf      = (u8)sf;
        node->radio.preamble_len = (sf <= 8u) ? 32u : 16u;
        node->radio.cr      = (u8)cr;
        node->flags        |= NODE_FLAG_RADIO_DIRTY;
        cp->temp_radio_state = 0u;
        cp->temp_radio_saved = 0u;
        cp->temp_radio_deadline_ms = 0u;
        mc_buf_puts(resp, cap, &pos, "OK - reboot to apply");
        return pos;
    }

#if !defined(ROLE_COMPANION)
    /* tempradio <freq>,<bw>,<sf>,<cr>,<mins> (Repeater only) */
    if (!is_comp && (pfx = mc_str_starts(cmd, len, "tempradio ")) != 0u) {
        const u8 *f[5];
        u32 fl[5];
        u32 nf = split_csv(cmd + pfx, len - pfx, f, fl, 5u);
        u32 freq_hz = 0u, bw_hz = 0u, sf = 0u, cr = 0u, mins = 0u;
        u32 eff_bw = 0u;
        if (nf < 5u ||
            !mc_cli_parse_scaled(f[0], fl[0], 1000000u, &freq_hz) ||
            !mc_cli_parse_scaled(f[1], fl[1], 1000u, &bw_hz) ||
            !mc_cli_parse_u32(f[2], fl[2], &sf) ||
            !mc_cli_parse_u32(f[3], fl[3], &cr) ||
            !mc_cli_parse_u32(f[4], fl[4], &mins) ||
            freq_hz < 150000000u || freq_hz > radio_max_freq_hz(node) ||
            (eff_bw = mc_radio_match_bw_hz(bw_hz)) == 0u ||
            sf < 5u || sf > 12u || cr < 5u || cr > 8u || mins == 0u) {
            mc_buf_puts(resp, cap, &pos, "Error, invalid params");
            return pos;
        }
        cp->temp_radio_freq_hz = freq_hz;
        cp->temp_radio_bw_hz   = eff_bw;
        cp->temp_radio_sf      = (u8)sf;
        cp->temp_radio_cr      = (u8)cr;
        cp->temp_radio_mins    = (mins > 0xFFFFu) ? 0xFFFFu : (u16)mins;
        cp->temp_radio_state   = 1u;
        cp->temp_radio_deadline_ms = 0u;
        mc_buf_puts(resp, cap, &pos, "OK - temp params for ");
        mc_buf_put_u32(resp, cap, &pos, mins);
        mc_buf_puts(resp, cap, &pos, " mins");
        return pos;
    }
#endif

    /* get/set freq (set freq is serial-only on repeater) */
    if (mc_str_eq(cmd, len, "get freq")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        put_freq_mhz(resp, cap, &pos, node->radio.freq_hz);
        return pos;
    }
#if !defined(ROLE_COMPANION)
    if (!is_comp && (pfx = mc_str_starts(cmd, len, "set freq ")) != 0u) {
        if (!serial) {
            mc_buf_puts(resp, cap, &pos, "unknown config: freq");
            return pos;
        }
        u32 f = 0u;
        if (!mc_cli_parse_scaled(cmd + pfx, len - pfx, 1000000u, &f) ||
            f < 150000000u || f > radio_max_freq_hz(node)) {
            mc_buf_puts(resp, cap, &pos, "Err - out of range");
            return pos;
        }
        node->radio.freq_hz = f;
        if (cp->temp_radio_saved != 0u) cp->saved_radio.freq_hz = f;
        node->flags        |= NODE_FLAG_RADIO_DIRTY;
        mc_buf_puts(resp, cap, &pos, "OK - reboot to apply");
        return pos;
    }
#else
    (void)serial;
    (void)is_comp;
#endif

    /* get/set tx */
    if (mc_str_eq(cmd, len, "get tx") || mc_str_starts(cmd, len, "get tx ") != 0u) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_put_i32(resp, cap, &pos, (i32)node->radio.tx_power);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set tx ")) != 0u) {
        i32 tx = 0;
        if (!mc_cli_parse_i32(cmd + pfx, len - pfx, &tx) || tx < -9 || tx > 22) {
            mc_buf_puts(resp, cap, &pos, "Error: out of range");
            return pos;
        }
        node->radio.tx_power = (i8)tx;
        if (cp->temp_radio_saved != 0u) cp->saved_radio.tx_power = (i8)tx;
        node->flags         |= NODE_FLAG_RADIO_DIRTY;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    /* get/set af (0..9, supports decimals like 0.5) */
    if (mc_str_eq(cmd, len, "get af")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_cli_put_fixed(resp, cap, &pos, cp->af_x1000, 1000u, 0u);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set af ")) != 0u) {
        u32 af_x1000 = 0u;
        if (!parse_scaled(cmd + pfx, len - pfx, 1000u, &af_x1000, true) || af_x1000 > 9000u) {
            mc_buf_puts(resp, cap, &pos, "ERROR: af must be 0-9");
            return pos;
        }
        cp->af_x1000  = af_x1000;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    /* get/set dutycycle (1..100%) */
    if (mc_str_eq(cmd, len, "get dutycycle")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        put_dc_pct_x10(resp, cap, &pos, cp->af_x1000);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set dutycycle ")) != 0u) {
        u32 dc_x10 = 0u;
        if (!mc_cli_parse_scaled(cmd + pfx, len - pfx, 10u, &dc_x10) ||
            dc_x10 < 10u || dc_x10 > 1000u) {
            mc_buf_puts(resp, cap, &pos, "ERROR: dutycycle must be 1-100");
            return pos;
        }
        /* Round the divisor up, never granting more than the requested duty. */
        u32 af_x1000 = mc_udiv32(1000000u + dc_x10 - 1u, dc_x10);
        af_x1000 = (af_x1000 > 1000u) ? (af_x1000 - 1000u) : 0u;
        cp->af_x1000  = af_x1000;
        mc_buf_puts(resp, cap, &pos, "OK - ");
        put_dc_pct_x10(resp, cap, &pos, cp->af_x1000);
        return pos;
    }

    /* get/set int.thresh */
    if (mc_str_eq(cmd, len, "get int.thresh")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_put_u32(resp, cap, &pos, cp->int_thresh);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set int.thresh ")) != 0u) {
        u32 v = 0u;
        if (!mc_cli_parse_u32(cmd + pfx, len - pfx, &v)) v = 0u;
        cp->int_thresh = (u8)v;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    /* get/set cad */
    if (mc_str_eq(cmd, len, "get cad")) {
        mc_buf_puts(resp, cap, &pos, cp->cad_enabled ? "> on" : "> off");
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set cad ")) != 0u) {
        u8 on = 0u;
        if (!parse_onoff(cmd + pfx, len - pfx, &on)) {
            mc_buf_puts(resp, cap, &pos, "Error: state must be on or off");
            return pos;
        }
        cp->cad_enabled = on;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    /* get/set radio.rxgain */
    if (mc_str_eq(cmd, len, "get radio.rxgain")) {
        mc_buf_puts(resp, cap, &pos, cp->rx_boosted_gain ? "> on" : "> off");
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set radio.rxgain ")) != 0u) {
        u8 on = 0u;
        if (!parse_onoff(cmd + pfx, len - pfx, &on)) {
            mc_buf_puts(resp, cap, &pos, "Error: state must be on or off");
            return pos;
        }
        cp->rx_boosted_gain = on;
        if (on) node->radio.flags |= 0x01u;
        else    node->radio.flags &= (u8)~0x01u;
        if (cp->temp_radio_saved != 0u) {
            if (on) cp->saved_radio.flags |= 0x01u;
            else    cp->saved_radio.flags &= (u8)~0x01u;
        }
        node->flags |= NODE_FLAG_RADIO_DIRTY;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    /* get/set radio.fem.rxgain (Heltec V4.3 KCT8103L & T096 have controllable FEM LNA) */
    if (mc_str_eq(cmd, len, "get radio.fem.rxgain")) {
        if (!board_has_fem_rxgain(node)) {
            mc_buf_puts(resp, cap, &pos, "Error: unsupported");
        } else {
            mc_buf_puts(resp, cap, &pos, cp->fem_rxgain ? "> on" : "> off");
        }
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set radio.fem.rxgain ")) != 0u) {
        if (!board_has_fem_rxgain(node)) {
            mc_buf_puts(resp, cap, &pos, "Error: unsupported");
            return pos;
        }
        u8 on = 0u;
        if (!parse_onoff(cmd + pfx, len - pfx, &on)) {
            mc_buf_puts(resp, cap, &pos, "Error: state must be on or off");
            return pos;
        }
        cp->fem_rxgain = on;
        cp->prefs_dirty = 1u;
        u32 *lna = (u32 *)mc_weak_ptr((void *)&g_fem_lna_en);
        if (lna) *lna = (u32)on;
        void (*fem_fn)(u32) = (void (*)(u32))mc_weak_ptr((void *)hal_radio_fem_mode);
        if (fem_fn) fem_fn(1u);
        mc_buf_puts(resp, cap, &pos, on ? "OK - LoRa FEM RX gain on" : "OK - LoRa FEM RX gain off");
        return pos;
    }

    /* get/set radio.fem.txgain */
    if (mc_str_eq(cmd, len, "get radio.fem.txgain")) {
        mc_buf_puts(resp, cap, &pos, "Error: unsupported");
        return pos;
    }
    if (mc_str_starts(cmd, len, "set radio.fem.txgain ") != 0u) {
        mc_buf_puts(resp, cap, &pos, "Error: unsupported");
        return pos;
    }

    /* get/set rxdelay (0..20) */
    if (mc_str_eq(cmd, len, "get rxdelay")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_cli_put_fixed(resp, cap, &pos, cp->rx_delay_x1000, 1000u, 1u);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set rxdelay ")) != 0u) {
        u32 v = 0u;
        if (!mc_cli_parse_scaled(cmd + pfx, len - pfx, 1000u, &v) || v > 20000u) {
            mc_buf_puts(resp, cap, &pos, "Error, must be 0-20");
            return pos;
        }
        cp->rx_delay_x1000 = (u16)v;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    /* get/set txdelay (0..2) */
    if (mc_str_eq(cmd, len, "get txdelay")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_cli_put_fixed(resp, cap, &pos, cp->tx_delay_x1000, 1000u, 1u);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set txdelay ")) != 0u) {
        u32 v = 0u;
        if (!mc_cli_parse_scaled(cmd + pfx, len - pfx, 1000u, &v) || v > 2000u) {
            mc_buf_puts(resp, cap, &pos, "Error, must be 0-2");
            return pos;
        }
        cp->tx_delay_x1000 = (u16)v;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    /* get/set direct.txdelay (0..2) */
    if (mc_str_eq(cmd, len, "get direct.txdelay")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_cli_put_fixed(resp, cap, &pos, cp->direct_tx_delay_x1000, 1000u, 1u);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set direct.txdelay ")) != 0u) {
        u32 v = 0u;
        if (!mc_cli_parse_scaled(cmd + pfx, len - pfx, 1000u, &v) || v > 2000u) {
            mc_buf_puts(resp, cap, &pos, "Error, must be 0-2");
            return pos;
        }
        cp->direct_tx_delay_x1000 = (u16)v;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    /* get/set agc.reset.interval (0..1020s, rounded down to multiple of 4) */
    if (mc_str_eq(cmd, len, "get agc.reset.interval")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_put_u32(resp, cap, &pos, cp->agc_reset_s);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set agc.reset.interval ")) != 0u) {
        i32 secs = 0;
        if (!mc_cli_parse_i32(cmd + pfx, len - pfx, &secs) || secs < 0) secs = 0;
        if (secs > 1020) secs = 1020;
        u32 rounded = ((u32)secs) & ~3u;
        cp->agc_reset_s = (u16)rounded;
        mc_buf_puts(resp, cap, &pos, "OK - interval rounded to ");
        mc_buf_put_u32(resp, cap, &pos, rounded);
        return pos;
    }

    /* get/set multi.acks (0|1) */
    if (mc_str_eq(cmd, len, "get multi.acks")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_put_u32(resp, cap, &pos, cp->multi_acks);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set multi.acks ")) != 0u) {
        u32 v = 0u;
        (void)mc_cli_parse_u32(cmd + pfx, len - pfx, &v);
        cp->multi_acks = (v > 0u) ? 1u : 0u;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    /* get/set max.resend (0..3, PR #2670 direct-route repeated sending) */
    if (mc_str_eq(cmd, len, "get max.resend")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_put_u32(resp, cap, &pos, cp->max_resend_attempts);
        if (cp->max_resend_attempts != 0u) {
            u32 sent = g_node_stats.sent_direct;
            u32 res  = g_node_stats.resent_direct;
            u32 pct  = (sent > 0u) ? mc_udiv32(res * 100u, sent) : 0u;
            mc_buf_puts(resp, cap, &pos, ", resends ");
            mc_buf_put_u32(resp, cap, &pos, res);
            mc_buf_putc(resp, cap, &pos, '/');
            mc_buf_put_u32(resp, cap, &pos, sent);
            mc_buf_puts(resp, cap, &pos, " (");
            mc_buf_put_u32(resp, cap, &pos, pct);
            mc_buf_puts(resp, cap, &pos, "%)");
        }
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set max.resend ")) != 0u) {
        u32 v = 0u;
        if (!mc_cli_parse_u32(cmd + pfx, len - pfx, &v) || v > 3u) {
            mc_buf_puts(resp, cap, &pos, "ERROR: max.resend must be 0-3");
            return pos;
        }
        cp->max_resend_attempts = (u8)v;
        cp->prefs_dirty = 1u;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    /* get/set advert.interval (0 or 60..240 minutes, stored as mins/2) */
    if (mc_str_eq(cmd, len, "get advert.interval")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_put_u32(resp, cap, &pos, (u32)(is_comp ? cp->comp_local_2m : cp->advert_interval_2m) * 2u);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set advert.interval ")) != 0u) {
        u32 mins = 0u;
        if (!mc_cli_parse_u32(cmd + pfx, len - pfx, &mins) ||
            (mins > 0u && mins < 60u) || mins > 240u) {
            mc_buf_puts(resp, cap, &pos, "Error: interval range is 60-240 minutes");
            return pos;
        }
        u8 v = (u8)(mins >> 1);
        if (!is_comp) cp->advert_interval_2m = v;
        else if (cp->comp_local_2m != v) {
            cp->comp_local_2m = v;
            cp->comp_advert_rearm |= MC_COMP_ADV_LOCAL;
        }
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    /* get/set flood.advert.interval (0 or 3..168 hours) */
    if (mc_str_eq(cmd, len, "get flood.advert.interval")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_put_u32(resp, cap, &pos, is_comp ? cp->comp_flood_h : cp->flood_advert_interval);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set flood.advert.interval ")) != 0u) {
        u32 hrs = 0u;
        if (!mc_cli_parse_u32(cmd + pfx, len - pfx, &hrs) ||
            (hrs > 0u && hrs < 3u) || hrs > 168u) {
            mc_buf_puts(resp, cap, &pos, "Error: interval range is 3-168 hours");
            return pos;
        }
        if (!is_comp) cp->flood_advert_interval = (u8)hrs;
        else if (cp->comp_flood_h != hrs) {
            cp->comp_flood_h = (u8)hrs;
            cp->comp_advert_rearm |= MC_COMP_ADV_FLOOD;
        }
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

#if !defined(ROLE_COMPANION)
    /* get/set dyncr (Repeater) */
    if (!is_comp && mc_str_eq(cmd, len, "get dyncr")) {
        mc_buf_puts(resp, cap, &pos, cp->dyncr ? "> on" : "> off");
        return pos;
    }
    if (!is_comp && (pfx = mc_str_starts(cmd, len, "set dyncr ")) != 0u) {
        cp->dyncr = (mc_str_starts(cmd + pfx, len - pfx, "on") != 0u) ? 1u : 0u;
        mc_buf_puts(resp, cap, &pos, cp->dyncr ? "OK - dynamic coding rate on" : "OK - dynamic coding rate off");
        return pos;
    }
#endif

    /* get/set batt.cutoff (off / 0, or 2.7-3.4V / 2700-3400mV; cannot exceed current battery) */
    if (mc_str_eq(cmd, len, "get batt.cutoff")) {
        if (cp->batt_cutoff_mv == 0u) {
            mc_buf_puts(resp, cap, &pos, "> off");
        } else {
            mc_buf_puts(resp, cap, &pos, "> ");
            mc_cli_put_fixed(resp, cap, &pos, cp->batt_cutoff_mv, 1000u, 2u);
            mc_buf_putc(resp, cap, &pos, 'V');
        }
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set batt.cutoff ")) != 0u) {
        u32 mv = 0u;
        if (!parse_batt_mv_range(cmd + pfx, len - pfx,
                                 BATT_CUTOFF_MIN_MV, BATT_CUTOFF_MAX_MV,
                                 BATT_CUTOFF_DEFAULT_MV, &mv)) {
            mc_buf_puts(resp, cap, &pos, "Error: range is 2.7-3.4V (2700-3400mV) or off");
            return pos;
        }
        if (mv != 0u && node->batt_mv >= BATT_CUTOFF_VALID_MV && mv > (u32)node->batt_mv) {
            mc_buf_puts(resp, cap, &pos, "Error: cannot exceed current battery (");
            mc_cli_put_fixed(resp, cap, &pos, node->batt_mv, 1000u, 2u);
            mc_buf_puts(resp, cap, &pos, "V)");
            return pos;
        }
        if (mv != 0u && cp->batt_resume_mv != 0u && mv + BATT_HYST_MIN_MV > (u32)cp->batt_resume_mv) {
            mc_buf_puts(resp, cap, &pos, "Error: must be at least 0.10V below batt.resume (");
            mc_cli_put_fixed(resp, cap, &pos, cp->batt_resume_mv, 1000u, 2u);
            mc_buf_puts(resp, cap, &pos, "V)");
            return pos;
        }
        cp->batt_cutoff_mv = (u16)mv;
        if (mv == 0u) {
            mc_buf_puts(resp, cap, &pos, "OK - batt cutoff off");
        } else {
            mc_buf_puts(resp, cap, &pos, "OK - batt cutoff ");
            mc_cli_put_fixed(resp, cap, &pos, mv, 1000u, 2u);
            mc_buf_putc(resp, cap, &pos, 'V');
        }
        return pos;
    }

    /* get/set batt.resume (off / 0 = permanent poweroff, or 2.8-4.1V / 2800-4100mV wake threshold) */
    if (mc_str_eq(cmd, len, "get batt.resume")) {
        if (cp->batt_resume_mv == 0u) {
            mc_buf_puts(resp, cap, &pos, "> off");
        } else {
            mc_buf_puts(resp, cap, &pos, "> ");
            mc_cli_put_fixed(resp, cap, &pos, cp->batt_resume_mv, 1000u, 2u);
            mc_buf_putc(resp, cap, &pos, 'V');
        }
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set batt.resume ")) != 0u) {
        u32 mv = 0u;
        if (!parse_batt_mv_range(cmd + pfx, len - pfx,
                                 BATT_RESUME_MIN_MV, BATT_RESUME_MAX_MV,
                                 BATT_RESUME_DEFAULT_MV, &mv)) {
            mc_buf_puts(resp, cap, &pos, "Error: range is 2.8-4.1V (2800-4100mV) or off");
            return pos;
        }
        if (mv != 0u && cp->batt_cutoff_mv != 0u && mv < (u32)cp->batt_cutoff_mv + BATT_HYST_MIN_MV) {
            mc_buf_puts(resp, cap, &pos, "Error: must be at least 0.10V above batt.cutoff (");
            mc_cli_put_fixed(resp, cap, &pos, cp->batt_cutoff_mv, 1000u, 2u);
            mc_buf_puts(resp, cap, &pos, "V)");
            return pos;
        }
        cp->batt_resume_mv = (u16)mv;
        if (mv == 0u) {
            mc_buf_puts(resp, cap, &pos, "OK - batt resume off");
        } else {
            mc_buf_puts(resp, cap, &pos, "OK - batt resume ");
            mc_cli_put_fixed(resp, cap, &pos, mv, 1000u, 2u);
            mc_buf_putc(resp, cap, &pos, 'V');
        }
        return pos;
    }

    /* get/set batt.sleep (5-120 min, default 30 min — wake interval while in low-batt sleep) */
    if (mc_str_eq(cmd, len, "get batt.sleep")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_put_u32(resp, cap, &pos, cp->batt_sleep_min);
        mc_buf_puts(resp, cap, &pos, " min");
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set batt.sleep ")) != 0u) {
        u32 mins = 0u;
        if (!parse_batt_sleep_min(cmd + pfx, len - pfx, &mins)) {
            mc_buf_puts(resp, cap, &pos, "Error: range is 5-120 minutes");
            return pos;
        }
        cp->batt_sleep_min = (u16)mins;
        mc_buf_puts(resp, cap, &pos, "OK - batt sleep ");
        mc_buf_put_u32(resp, cap, &pos, mins);
        mc_buf_puts(resp, cap, &pos, " min");
        return pos;
    }

#if !defined(ROLE_COMPANION)
    /* get extra.sf */
    if (!is_comp && mc_str_eq(cmd, len, "get extra.sf")) {
        mc_buf_puts(resp, cap, &pos, "No extra SF configured");
        return pos;
    }
#endif

    return 0u;
}

/* ============================================================================
 * Extended GPS CLI (gps advert / setloc / diag / interval)
 * ============================================================================ */
u32 mc_cli_gps_ext(NodeState *node, u32 is_comp,
                   const u8 *cmd, u32 len, u8 *resp, u32 cap) {
    mc_cli_prefs_ensure_init();
    CliPrefs *cp = &g_cli_prefs;
    u32 pos = 0u;
    u32 pfx;

    /* gps advert [none|share|prefs] */
    if (mc_str_eq(cmd, len, "gps advert")) {
        const char *s = (node->advert_loc_policy == ADVERT_LOC_NONE)  ? "> none"
                      : (node->advert_loc_policy == ADVERT_LOC_SHARE) ? "> share"
                                                                      : "> prefs";
        mc_buf_puts(resp, cap, &pos, s);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "gps advert ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = len - pfx;
        if (mc_str_eq(a, alen, "none"))       node->advert_loc_policy = ADVERT_LOC_NONE;
        else if (mc_str_eq(a, alen, "share")) node->advert_loc_policy = ADVERT_LOC_SHARE;
        else if (mc_str_eq(a, alen, "prefs")) node->advert_loc_policy = ADVERT_LOC_PREFS;
        else {
            mc_buf_puts(resp, cap, &pos, "error");
            return pos;
        }
        mc_buf_puts(resp, cap, &pos, "ok");
        return pos;
    }

    /* gps setloc */
    if (mc_str_eq(cmd, len, "gps setloc")) {
        u8 *gv = (u8 *)mc_weak_ptr(&g_ui_gps_valid);
        if (gv && *gv == 1u) {
            mc_buf_puts(resp, cap, &pos, "ok");
        } else {
            mc_buf_puts(resp, cap, &pos, "no fix");
        }
        return pos;
    }

    /* gps diag */
    if (mc_str_eq(cmd, len, "gps diag")) {
        u8 *gv = (u8 *)mc_weak_ptr(&g_ui_gps_valid);
        u8 *gs = (u8 *)mc_weak_ptr(&g_ui_gps_sats);
        u32 *rxp = (u32 *)mc_weak_ptr(&g_gps_rx_bytes);
        u32 *nmp = (u32 *)mc_weak_ptr(&g_gps_nmea_cnt);
        u32 has_fix = (gv && *gv == 1u) ? 1u : 0u;
        u32 sats = (gs && (has_fix || (rxp && *rxp != 0u))) ? (u32)(*gs) : 0u;
        mc_buf_puts(resp, cap, &pos, "req:");
        mc_buf_putc(resp, cap, &pos, g_gps_cli_cfg.enabled ? '1' : '0');
        mc_buf_puts(resp, cap, &pos, " fix:");
        mc_buf_putc(resp, cap, &pos, has_fix ? '1' : '0');
        mc_buf_puts(resp, cap, &pos, " sats:");
        mc_buf_put_u32(resp, cap, &pos, sats);
        if (rxp && *rxp != 0u) {
            mc_buf_puts(resp, cap, &pos, " rx:");
            mc_buf_put_u32(resp, cap, &pos, *rxp);
            mc_buf_puts(resp, cap, &pos, " nmea:");
            mc_buf_put_u32(resp, cap, &pos, nmp ? *nmp : 0u);
        }
        return pos;
    }

#if !defined(ROLE_COMPANION)
    /* gps interval [1..24] (meshcore-rs periodic GPS) */
    if (!is_comp && mc_str_eq(cmd, len, "gps interval")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_put_u32(resp, cap, &pos, cp->gps_interval_h);
        mc_buf_puts(resp, cap, &pos, " h");
        return pos;
    }
    if (!is_comp && (pfx = mc_str_starts(cmd, len, "gps interval ")) != 0u) {
        u32 hrs = 0u;
        if (!mc_cli_parse_u32(cmd + pfx, len - pfx, &hrs) || hrs < 1u || hrs > 24u) {
            mc_buf_puts(resp, cap, &pos, "Error: GPS interval must be 1-24 hours");
            return pos;
        }
        cp->gps_interval_h = (u8)hrs;
        mc_buf_puts(resp, cap, &pos, "OK - ");
        mc_buf_put_u32(resp, cap, &pos, hrs);
        mc_buf_puts(resp, cap, &pos, " h");
        return pos;
    }
#else
    (void)cp;
    (void)is_comp;
#endif

    return 0u;
}

/* ============================================================================
 * Extended Sensor CLI (sensor add / del / get / set)
 * ============================================================================ */
static u32 first_tok_len(const char *s) {
    u32 n = 0u;
    while (s[n] != '\0' && s[n] != ' ') n++;
    return n;
}

u32 mc_cli_sensor_ext(NodeState *node, const u8 *cmd, u32 len, u8 *resp, u32 cap) {
    (void)node;
    mc_cli_prefs_ensure_init();
    CliPrefs *cp = &g_cli_prefs;
    const u32 max_descs = (u32)(sizeof(cp->sensor_descs) / sizeof(cp->sensor_descs[0]));
    u32 scnt = cp->sensor_desc_cnt;
    if (scnt > max_descs) scnt = max_descs;
    u32 pos = 0u;
    u32 pfx;

    if (mc_str_eq(cmd, len, "sensor list")) {
        if (scnt == 0u) {
            mc_buf_puts(resp, cap, &pos, "(none)");
            return pos;
        }
        for (u32 i = 0u; i < scnt; i++) {
            if (i > 0u) mc_buf_putc(resp, cap, &pos, '\n');
            mc_buf_puts(resp, cap, &pos, cp->sensor_descs[i]);
        }
        return pos;
    }

    if ((pfx = mc_str_starts(cmd, len, "sensor add ")) != 0u) {
        const u8 *line = cmd + pfx;
        u32 llen = len - pfx;
        if (llen == 0u || llen >= 96u) {
            mc_buf_puts(resp, cap, &pos, "err: bad descriptor");
            return pos;
        }
        u32 name_len = 0u;
        while (name_len < llen && line[name_len] != ' ') name_len++;
        if (name_len == 0u || name_len >= llen) {
            mc_buf_puts(resp, cap, &pos, "err: bad descriptor");
            return pos;
        }
        /* Replace existing descriptor with same name, or append up to 8 */
        u32 slot = scnt;
        for (u32 i = 0u; i < scnt; i++) {
            u32 el = first_tok_len(cp->sensor_descs[i]);
            if (el == name_len && memcmp(cp->sensor_descs[i], line, name_len) == 0) {
                slot = i;
                break;
            }
        }
        if (slot >= max_descs) {
            mc_buf_puts(resp, cap, &pos, "err: too many sensors");
            return pos;
        }
        memcpy(cp->sensor_descs[slot], line, llen);
        cp->sensor_descs[slot][llen] = '\0';
        if (slot == scnt) cp->sensor_desc_cnt = (u8)(scnt + 1u);
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    if ((pfx = mc_str_starts(cmd, len, "sensor del ")) != 0u) {
        const u8 *nm = cmd + pfx;
        u32 nlen = len - pfx;
        for (u32 i = 0u; i < scnt; i++) {
            u32 el = first_tok_len(cp->sensor_descs[i]);
            if (el == nlen && memcmp(cp->sensor_descs[i], nm, nlen) == 0) {
                if (i + 1u < scnt) {
                    memmove(cp->sensor_descs[i], cp->sensor_descs[i + 1u],
                            (scnt - 1u - i) * sizeof(cp->sensor_descs[0]));
                }
                cp->sensor_desc_cnt = (u8)(scnt - 1u);
                mc_buf_puts(resp, cap, &pos, "OK");
                return pos;
            }
        }
        mc_buf_puts(resp, cap, &pos, "not found");
        return pos;
    }

    if (mc_str_starts(cmd, len, "sensor get ") != 0u) {
        mc_buf_puts(resp, cap, &pos, "null");
        return pos;
    }

    if (mc_str_starts(cmd, len, "sensor set ") != 0u) {
        mc_buf_puts(resp, cap, &pos, "can't find custom var");
        return pos;
    }

    return 0u;
}

/* ============================================================================
 * Runtime Helpers: tempradio FSM & discover.neighbors Packet Builder
 * ============================================================================ */
u32 mc_batt_cutoff_check(NodeState *node, u32 batt_mv, u32 ext_powered, u8 *low_streak) {
    mc_cli_prefs_ensure_init();
    u32 cutoff = (u32)g_cli_prefs.batt_cutoff_mv;
    if (!node || cutoff == 0u || ext_powered != 0u ||
        batt_mv < BATT_CUTOFF_VALID_MV || batt_mv >= cutoff) {
        if (low_streak) *low_streak = 0u;
        return 0u;
    }
    u32 s = low_streak ? ((u32)(*low_streak) + 1u) : BATT_CUTOFF_STRIKES;
    if (low_streak) *low_streak = (s > 255u) ? 255u : (u8)s;
    if (s >= BATT_CUTOFF_STRIKES) {
        if (g_cli_prefs.batt_resume_mv != 0u) {
            return 2u; /* timed low-battery deep sleep with resume threshold */
        }
        node->flags |= NODE_FLAG_POWEROFF;
        return 1u; /* permanent poweroff */
    }
    return 0u;
}

u32 mc_batt_resume_should_sleep(u32 batt_mv, u32 ext_powered) {
    mc_cli_prefs_ensure_init();
    u32 cutoff = (u32)g_cli_prefs.batt_cutoff_mv;
    u32 resume = (u32)g_cli_prefs.batt_resume_mv;
    if (cutoff == 0u || resume == 0u || ext_powered != 0u || batt_mv < BATT_CUTOFF_VALID_MV) {
        return 0u;
    }
    return (batt_mv < resume) ? 1u : 0u;
}

u32 mc_cli_tempradio_tick(NodeState *node, u32 now_ms) {
    CliPrefs *cp = &g_cli_prefs;
    if (!node || cp->temp_radio_state == 0u) return 0u;

    if (cp->temp_radio_state == 1u) {
        if (cp->temp_radio_deadline_ms == 0u) {
            cp->temp_radio_deadline_ms = now_ms + 2000u;
            if (cp->temp_radio_deadline_ms == 0u) cp->temp_radio_deadline_ms = 1u;
            return 0u;
        }
        if ((i32)(now_ms - cp->temp_radio_deadline_ms) < 0) return 0u;

        /* Save original permanent radio params once per tempradio chain (#28) */
        if (cp->temp_radio_saved == 0u) {
            cp->saved_radio      = node->radio;
            cp->temp_radio_saved = 1u;
        }
        node->radio.freq_hz    = cp->temp_radio_freq_hz;
        node->radio.bw_hz      = cp->temp_radio_bw_hz;
        node->radio.sf         = cp->temp_radio_sf;
        node->radio.cr         = cp->temp_radio_cr;
        node->radio.preamble_len = (cp->temp_radio_sf <= 8u) ? 32u : 16u;
        node->flags           |= NODE_FLAG_RADIO_DIRTY;

        /* M18: clamp mins <= 35000 so dur_ms fits in signed i32 (< 2^31 ms) */
        u32 mins = cp->temp_radio_mins;
        if (mins > 35000u) mins = 35000u;
        u32 dur_ms = mins * 60000u;
        cp->temp_radio_deadline_ms = now_ms + dur_ms;
        cp->temp_radio_state       = 2u;
        return 1u; /* applied */
    }

    if (cp->temp_radio_state == 2u) {
        if ((i32)(now_ms - cp->temp_radio_deadline_ms) < 0) return 0u;

        /* Revert to original saved permanent radio params */
        node->radio          = cp->saved_radio;
        node->flags         |= NODE_FLAG_RADIO_DIRTY;
        cp->temp_radio_state = 0u;
        cp->temp_radio_saved = 0u;
        cp->temp_radio_deadline_ms = 0u;
        return 2u; /* reverted */
    }

    return 0u;
}

u32 mc_cli_agc_reset_tick(u32 now_ms, u32 *last_ms, void (*set_rx_fn)(void)) {
    if (!last_ms) return 0u;
    mc_cli_prefs_ensure_init();
    u32 secs = (u32)g_cli_prefs.agc_reset_s;
    if (secs == 0u) {
        *last_ms = now_ms;
        return 0u;
    }
    u32 period_ms = secs * 1000u;
    if ((now_ms - *last_ms) >= period_ms) {
        *last_ms = now_ms;
        if (set_rx_fn) set_rx_fn();
        return 1u;
    }
    return 0u;
}

u32 mc_cli_build_discover_pkt(const NodeState *node, u32 tag, Packet *out_pkt) {
    if (!node || !out_pkt) return 0u;
    g_cli_prefs.discover_tag = (tag != 0u) ? tag : 1u;
    g_cli_prefs.discover_ms  = node->uptime_ms;
    memset(out_pkt, 0, sizeof(*out_pkt));
    out_pkt->header      = (u8)((MC_PT_CONTROL << MC_PH_TYPE_SHIFT) | MC_ROUTE_DIRECT);
    out_pkt->path_len    = 0u;
    out_pkt->payload[0]  = 0x80u; /* CTL_TYPE_NODE_DISCOVER_REQ, prefix_only = 0 */
    out_pkt->payload[1]  = (u8)(1u << MC_ADV_TYPE_REPEATER);
    mc_wr_le32(&out_pkt->payload[2], g_cli_prefs.discover_tag);
    mc_wr_le32(&out_pkt->payload[6], 0u);
    out_pkt->payload_len = 10u;
    return 1u;
}

u32 mc_cli_fmt_cpu_diag(u8 *out, u32 cap) {
    u32 pos = 0u;
    void (*diag_fn)(u32 *) = (void (*)(u32 *))mc_weak_ptr((void *)hal_cpu_diag);
    if (!diag_fn) {
        mc_buf_puts(out, cap, &pos, "> cpu diag unavailable");
        return pos;
    }
    static const char k_hex[] = "0123456789ABCDEF";
    u32 w[4] = { 0u, 0u, 0u, 0u };
    diag_fn(w);
    mc_buf_puts(out, cap, &pos, "> cpu=");
    mc_buf_put_u32(out, cap, &pos, w[0]);
    mc_buf_puts(out, cap, &pos, "MHz base=");
    mc_buf_put_u32(out, cap, &pos, w[1] & 0xFFFFu);
    mc_buf_puts(out, cap, &pos, "MHz depth=");
    mc_buf_put_u32(out, cap, &pos, w[1] >> 16);
    mc_buf_puts(out, cap, &pos, " boosts=");
    mc_buf_put_u32(out, cap, &pos, w[2]);
    mc_buf_puts(out, cap, &pos, " peak=");
    for (u32 j = 0u; j < 8u; j++) {
        mc_buf_putc(out, cap, &pos, (u8)k_hex[(w[3] >> (28u - j * 4u)) & 0xFu]);
    }
    return pos;
}
