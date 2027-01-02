/* ============================================================================
 * MeshCore Core — Periodic GPS FSM & CLI (v1.19 #3753, #3823, #3845)
 * ============================================================================ */
#include "mc_core.h"

extern u8 g_ui_gps_valid __attribute__((weak));
extern u8 g_comp_gps_en __attribute__((weak));
extern u8 g_comp_gps_dirty __attribute__((weak));
extern u8 g_comp_ts_dirty __attribute__((weak));

#define GPS_FLAG_FIRST_FIX_DONE 0x01u
#define GPS_FLAG_ONCE_ACTIVE    0x02u
#define GPS_FLAG_SYNC_NEEDED    0x04u
#define GPS_FLAG_FIRSTFIX_SET   0x08u
#define GPS_FLAG_BOOT_PROBE     0x10u
#define GPS_BOOT_PROBE_MS       5000u

static bool parse_dur_secs(const u8 *s, u32 len, u32 *out_secs) {
    if (len == 0u) {
        return false;
    }
    u32 acc = 0u;
    u32 i = 0u;
    bool has_digit = false;
    while (i < len) {
        u8 c = s[i];
        if (c < '0' || c > '9') {
            break;
        }
        has_digit = true;
        acc = acc * 10u + (u32)(c - '0');
        if (acc > 86400u) {
            return false;
        }
        i++;
    }
    if (!has_digit) {
        return false;
    }
    if (i < len) {
        if (i + 1u != len) {
            return false;
        }
        u8 unit = s[i];
        if (unit == 's') {
            /* mult 1 */
        } else if (unit == 'm') {
            if (acc > 1440u) return false;
            acc *= 60u;
        } else if (unit == 'h') {
            if (acc > 24u) return false;
            acc *= 3600u;
        } else if (unit == 'd') {
            if (acc > 1u) return false;
            acc *= 86400u;
        } else {
            return false;
        }
    }
    if (acc > 86400u) {
        return false;
    }
    *out_secs = acc;
    return true;
}

/* Companion boot auto-detect probe (matches upstream EnvironmentSensorManager <=5s NMEA):
 *   Returns 0 if not probing or still within 5s window,
 *           1 if valid NMEA arrived (probe succeeded, receiver stays ON),
 *           2 if 5s elapsed with zero valid NMEA (GPS auto-disabled so MCU can downclock/sleep). */
u32 mc_gps_boot_probe_check(u32 now_ms, u32 nmea_seen) {
    GpsCliCfg *cfg = &g_gps_cli_cfg;
    if ((cfg->flags & GPS_FLAG_BOOT_PROBE) == 0u) return 0u;
    if (!cfg->enabled || !cfg->hw_on) {
        cfg->flags &= (u8)~GPS_FLAG_BOOT_PROBE;
        return 0u;
    }
    if (nmea_seen != 0u) {
        cfg->flags &= (u8)~GPS_FLAG_BOOT_PROBE;
        return 1u;
    }
    if ((u32)(now_ms - cfg->win_start_ms) < GPS_BOOT_PROBE_MS) {
        return 0u;
    }
    cfg->flags   &= (u8)~(GPS_FLAG_BOOT_PROBE | GPS_FLAG_ONCE_ACTIVE | GPS_FLAG_SYNC_NEEDED);
    cfg->enabled  = 0u;
    cfg->hw_on    = 0u;
    cfg->fix_at_ms = 0u;
    {
        u8 *ce = (u8 *)mc_weak_ptr(&g_comp_gps_en);
        u8 *gv = (u8 *)mc_weak_ptr(&g_ui_gps_valid);
        u8 *td = (u8 *)mc_weak_ptr(&g_comp_ts_dirty);
        if (ce) *ce = 0u;
        if (gv) *gv = 0xFFu;
        if (td) *td = 1u;
    }
    return 2u;
}

u32 mc_gps_periodic_tick(u32 now_ms, u32 has_valid_fix, u32 time_synced) {
    GpsCliCfg *cfg = &g_gps_cli_cfg;
    u8 flags = cfg->flags;

    if (!cfg->enabled && (flags & GPS_FLAG_ONCE_ACTIVE) == 0u) {
        cfg->hw_on = 0u;
        return 0u;
    }

    if (cfg->period_s == 0u && (flags & GPS_FLAG_ONCE_ACTIVE) == 0u) {
        cfg->hw_on = 1u;
        return 1u;
    }

    if (cfg->hw_on) {
        if (has_valid_fix && (flags & GPS_FLAG_FIRST_FIX_DONE) == 0u) {
            /* The initial search can take longer than a normal acquisition.
             * Allow time to settle and obtain UTC even after a late first fix.
             * Subsequent fix losses must not restart this deadline. */
            flags |= GPS_FLAG_FIRST_FIX_DONE;
            cfg->flags = flags;
            cfg->win_start_ms = now_ms;
        }

        u32 limit_ms = GPS_PERIODIC_ACQ_TIMEOUT_MS;
        if ((flags & GPS_FLAG_FIRST_FIX_DONE) == 0u) {
            u32 ff_s = (flags & GPS_FLAG_FIRSTFIX_SET) ? cfg->firstfix_s : GPS_FIRST_FIX_DEFAULT_S;
            if (ff_s == 0u) return 1u; /* explicit 0 = unlimited first search */
            limit_ms = ff_s * 1000u;
        }

        if (!has_valid_fix) {
            cfg->fix_at_ms = 0u;
        } else if (cfg->fix_at_ms == 0u) {
            cfg->fix_at_ms = now_ms;
        } else if ((now_ms - cfg->fix_at_ms) >= GPS_SETTLE_MS &&
                   ((flags & GPS_FLAG_SYNC_NEEDED) == 0u || time_synced)) {
            flags &= (u8)~GPS_FLAG_SYNC_NEEDED;
            limit_ms = 0u; /* settled with all requested data */
        }

        /* A position without usable UTC must not leave the receiver powered
         * indefinitely. Periodic mode can retry sync at the next wake. */
        if ((now_ms - cfg->win_start_ms) < limit_ms) return 1u;
        if (!cfg->enabled) flags &= (u8)~GPS_FLAG_SYNC_NEEDED;
        cfg->flags        = (u8)(flags & ~GPS_FLAG_ONCE_ACTIVE);
        cfg->hw_on        = 0u;
        cfg->fix_at_ms    = 0u;
        cfg->win_start_ms = now_ms;
        return 0u;
    }

    /* Sleeping: wake immediately if once_active, else after period_s * 1000 */
    if ((flags & GPS_FLAG_ONCE_ACTIVE) != 0u ||
        (now_ms - cfg->win_start_ms) >= cfg->period_s * 1000u) {
        cfg->hw_on        = 1u;
        cfg->fix_at_ms    = 0u;
        cfg->win_start_ms = now_ms;
        cfg->acq_count++;
        return 1u;
    }
    return 0u;
}

u32 mc_v119_gps_cli(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap) {
    GpsCliCfg *cfg = &g_gps_cli_cfg;
    if (cmd_len < 3u || cmd[0] != 'g' || cmd[1] != 'p' || cmd[2] != 's') {
        return 0u;
    }

    u32 pos = 0u;
    if (cmd_len == 3u) {
        const char *s = !cfg->enabled ? "> off"
                      : cfg->hw_on    ? "> on (active)"
                                      : "> on (waiting)";
        mc_buf_puts(resp, resp_cap, &pos, s);
        return pos;
    }

    if (mc_str_eq(cmd, cmd_len, "gps on")) {
        cfg->enabled      = 1u;
        cfg->hw_on        = 1u;
        cfg->flags        = (u8)((cfg->flags & (u8)~GPS_FLAG_BOOT_PROBE) | GPS_FLAG_SYNC_NEEDED);
        cfg->win_start_ms = node->uptime_ms;
        cfg->fix_at_ms    = 0u;
        {
            u8 *ce = (u8 *)mc_weak_ptr(&g_comp_gps_en);
            u8 *gv = (u8 *)mc_weak_ptr(&g_ui_gps_valid);
            u8 *gd = (u8 *)mc_weak_ptr(&g_comp_gps_dirty);
            u8 *td = (u8 *)mc_weak_ptr(&g_comp_ts_dirty);
            if (ce) *ce = 1u;
            if (gv && *gv == 0xFFu) *gv = 0u;
            if (gd) *gd = 1u;
            if (td) *td = 1u;
        }
        mc_buf_puts(resp, resp_cap, &pos, "OK");
        return pos;
    }

    if (mc_str_eq(cmd, cmd_len, "gps off")) {
        cfg->enabled = 0u;
        cfg->hw_on   = 0u;
        cfg->flags  &= (u8)~(GPS_FLAG_ONCE_ACTIVE | GPS_FLAG_SYNC_NEEDED | GPS_FLAG_BOOT_PROBE);
        {
            u8 *ce = (u8 *)mc_weak_ptr(&g_comp_gps_en);
            u8 *gv = (u8 *)mc_weak_ptr(&g_ui_gps_valid);
            u8 *gd = (u8 *)mc_weak_ptr(&g_comp_gps_dirty);
            u8 *td = (u8 *)mc_weak_ptr(&g_comp_ts_dirty);
            if (ce) *ce = 0u;
            if (gv) *gv = 0xFFu;
            if (gd) *gd = 1u;
            if (td) *td = 1u;
        }
        mc_buf_puts(resp, resp_cap, &pos, "OK");
        return pos;
    }

    if (mc_str_eq(cmd, cmd_len, "gps period")) {
        mc_buf_puts(resp, resp_cap, &pos, "> ");
        mc_buf_put_u32(resp, resp_cap, &pos, cfg->period_s);
        mc_buf_putc(resp, resp_cap, &pos, 's');
        return pos;
    }

    u32 pfx = mc_str_starts(cmd, cmd_len, "gps period ");
    if (pfx) {
        u32 secs = 0u;
        if (!parse_dur_secs(cmd + pfx, cmd_len - pfx, &secs)) {
            mc_buf_puts(resp, resp_cap, &pos, "Err - out of range");
            return pos;
        }
        cfg->period_s      = secs;
        node->gps_period_s = (secs > 0xFFFFu) ? 0xFFFFu : (u16)secs;
        mc_buf_puts(resp, resp_cap, &pos, "OK");
        return pos;
    }

    if (mc_str_eq(cmd, cmd_len, "gps firstfix")) {
        u32 ff = (cfg->flags & GPS_FLAG_FIRSTFIX_SET) ? cfg->firstfix_s : GPS_FIRST_FIX_DEFAULT_S;
        mc_buf_puts(resp, resp_cap, &pos, "> ");
        mc_buf_put_u32(resp, resp_cap, &pos, ff);
        mc_buf_putc(resp, resp_cap, &pos, 's');
        return pos;
    }

    pfx = mc_str_starts(cmd, cmd_len, "gps firstfix ");
    if (pfx) {
        u32 secs = 0u;
        if (!parse_dur_secs(cmd + pfx, cmd_len - pfx, &secs)) {
            mc_buf_puts(resp, resp_cap, &pos, "Err - out of range");
            return pos;
        }
        cfg->firstfix_s = secs;
        cfg->flags     |= GPS_FLAG_FIRSTFIX_SET;
        mc_buf_puts(resp, resp_cap, &pos, "OK");
        return pos;
    }

    bool is_once   = mc_str_eq(cmd, cmd_len, "gps once");
    bool is_once_s = !is_once && mc_str_eq(cmd, cmd_len, "gps once -s");
    if (is_once || is_once_s) {
        if (is_once_s) {
            cfg->flags |= GPS_FLAG_SYNC_NEEDED;
        }
        cfg->flags = (u8)((cfg->flags & (u8)~GPS_FLAG_BOOT_PROBE) | GPS_FLAG_ONCE_ACTIVE);
        if (!cfg->hw_on) {
            cfg->hw_on        = 1u;
            cfg->win_start_ms = node->uptime_ms;
            cfg->fix_at_ms    = 0u;
            mc_buf_puts(resp, resp_cap, &pos,
                        cfg->enabled ? "OK - waking gps" : "OK - turning on and acquiring");
        } else {
            mc_buf_puts(resp, resp_cap, &pos, "OK - gps already on");
        }
        return pos;
    }

    if (mc_str_eq(cmd, cmd_len, "gps sync")) {
        cfg->flags |= GPS_FLAG_SYNC_NEEDED;
        mc_buf_puts(resp, resp_cap, &pos, "OK");
        return pos;
    }

    return 0u;
}
