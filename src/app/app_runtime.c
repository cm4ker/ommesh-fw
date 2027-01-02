/* ============================================================================
 * MeshCore Shared Freestanding C — Unified Application Runtime (`app_main`)
 *
 * ZERO #if ARCH_* and ZERO #if TARGET_BOARD_*!
 * Owns shared BSS, radio/UI/serial/OTA/telemetry/power-management helpers,
 * and the single unified app_main() loop across all 10 boards and 3 ISAs.
 * ============================================================================ */
#if !defined(ROLE_REPEATER)
#include "mc_comp.h"
#endif
#include "app_runtime.h"
#if defined(MC_ALERT_FEATURE)
#include "mc_alerts.h"
#endif

extern u32 g_ui_ble_pin_active __attribute__((weak));
extern u32 mc_gps_boot_probe_check(u32 now_ms, u32 nmea_seen) __attribute__((weak));
#define APP_GPS_FLAG_BOOT_PROBE 0x10u

/* ============================================================================
 * Shared Application State (BSS)
 * ============================================================================ */
NodeState g_node_state __attribute__((aligned(8)));
u8        g_ui_gps_valid;
u8        g_ui_gps_sats;
u32       g_app_ble_active;

Packet        g_pkt        __attribute__((aligned(4)));
Packet        g_ack_pkt    __attribute__((aligned(4)));
u8            g_radio_buf[264] __attribute__((aligned(4)));
u8            g_frm_in[264]    __attribute__((aligned(4)));
u8            g_frm_out[264]   __attribute__((aligned(4)));
u32           g_frm_state;
u32           g_frm_need;
u32           g_frm_pos;
u32           g_frm_last_ms;
u32           g_line_len;
u32           g_last_sec_ms;
u32           g_last_batt_ms;
u32           g_last_agc_ms;
u64           g_unix_ms;
u8            g_batt_low_streak;
u8            g_low_batt_sleep_req;
u32           g_boot_trial;

GpsState      g_gps_st      __attribute__((aligned(4)));
u32           g_gps_rx_bytes;
u32           g_gps_nmea_cnt;
static u8     s_gps_hw_on;
static u8     s_gps_cfg_sent;
static u8     s_gps_probe_seen;
static u32    s_gps_on_ms;
static u8     s_gps_line_buf[128];
static u32    s_gps_line_len;
static u32    s_gps_applied_rmc_cnt;
u8            g_duty_st[24] __attribute__((aligned(4)));
static McNoiseFloor s_nf;
#if !APP_IS_REPEATER
u8            g_telem_buf[128]    __attribute__((aligned(4)));
u8            g_app_line_buf[128] __attribute__((aligned(4)));
#else
u8            g_telem_buf[512]    __attribute__((aligned(4)));
u8            g_app_line_buf[192] __attribute__((aligned(4)));
#endif

#if APP_IS_REPEATER
u8            g_rptr_telem_lpp[128] __attribute__((aligned(4)));
u32           g_rptr_telem_lpp_len;
#endif

#if MC_HAS_DISPLAY
McUiState     g_ui_st;
u8            g_ui_fb[1024] __attribute__((aligned(4)));
static u32    s_last_ui_ms;
static u8     s_applied_screen_mode;
static u32    s_ble_pin_ui_prev;
static u8     s_ui_dirty_pending;
#endif
#if MC_HAS_SW_BLE
BleHost       g_ble_host __attribute__((aligned(4)));
#endif
#if MC_HAS_WIFI
u32           g_wifi_auto;
#endif

/* ============================================================================
 * Shared String, Serial, Radio & LED Helpers
 * ============================================================================ */
void app_rt_strlcpy(u8 *dst, const char *src, u32 cap) {
    if (cap == 0u) return;
    u32 i = 0u;
    if (src) {
        while (i + 1u < cap && src[i] != '\0') {
            dst[i] = (u8)src[i];
            i++;
        }
    }
    dst[i] = 0u;
}

u32 app_rt_cstrlen(const char *s) {
    u32 n = 0u;
    while (s && s[n] != '\0') n++;
    return n;
}

u32 app_rt_has_pfx(const u8 *s, u32 len, const char *pfx) {
    u32 plen = app_rt_cstrlen(pfx);
    if (len < plen) return 0u;
    for (u32 i = 0u; i < plen; i++) {
        if (s[i] != (u8)pfx[i]) return 0u;
    }
    return 1u;
}

u32 app_rt_eq_str(const u8 *s, u32 len, const char *lit) {
    u32 plen = app_rt_cstrlen(lit);
    return (len == plen) && app_rt_has_pfx(s, len, lit);
}

void app_rt_serial_puts(const char *s) {
    u32 n = app_rt_cstrlen(s);
    if (n > 0u) hal_serial_write((const u8 *)s, n);
}

void app_rt_serial_log_cb(const u8 *buf, u32 len) {
    if (buf && len > 0u) hal_serial_write(buf, len);
}

void app_rt_led_set(u32 on) {
    if (on != 0u && !role_led_allowed()) on = 0u;
    hal_led_set(on);
}

/* ============================================================================
 * Unified UI Refresh, Dirty Hook & Button Polling
 * ============================================================================ */
void app_rt_refresh_ui(u32 now_ms) {
#if !MC_HAS_DISPLAY
    u8 dummy = 0u;
    (void)now_ms;
    (void)role_get_screen_mode(&dummy);
#else
    if (hal_display_poll() != 0u) {
        s_ui_dirty_pending = 1u;
        return;
    }
    s_ui_dirty_pending = 0u;
    u8 dirty = 0u;
    u8 sm = role_get_screen_mode(&dirty);
    if (dirty != 0u) {
        u32 is_epd = mc_board_is_epd();
        mc_ui_apply_screen_prefs(&g_ui_st, g_cli_prefs.screen_timeout_s, g_cli_prefs.screen_home, now_ms);
        mc_ui_apply_screen_mode(&g_ui_st, &s_applied_screen_mode, sm, is_epd, now_ms);
    }
    mc_stats_update_air_ui(&g_node_state);
    role_on_ui_render_pre(now_ms);
    if (mc_ui_render(&g_ui_st, &g_node_state, now_ms, g_ui_fb) != 0u) {
        app_plat_display_blit(g_ui_fb);
    } else {
        app_plat_display_off();
    }
#endif
}

void app_ui_mark_dirty(void) {
    app_rt_refresh_ui(hal_millis());
}

/* ============================================================================
 * Seed of a new node identity
 * On ESP32 the key is created before any 2.4 GHz radio is on, and then the hardware generator
 * runs only on the jitter of its RC clock. One read may carry little entropy, so many reads
 * spread over ~130 ms, the timer and the noisy analog inputs are condensed with SHA-256.
 * ============================================================================ */
void app_rt_identity_seed(u8 seed32[32]) {
    for (u32 i = 0u; i < 64u; i++) {
        u32 s[19];
        hal_rng_fill((u8 *)s, 64u);
        s[16] = hal_millis();
        s[17] = hal_read_batt_mv();
        s[18] = (u32)hal_read_temp_dC();
        mc_rng_pool_stir((const u8 *)s, sizeof(s));
        hal_wdt_feed();
        hal_delay_ms(2u);
    }
    u8 hw[32];
    hal_rng_fill(hw, sizeof(hw));
    mc_rng_pool_extract(seed32, 32u, hal_millis());
    for (u32 i = 0u; i < 32u; i++) seed32[i] ^= hw[i];
}

static void app_rt_poll_button(u32 now_ms) {
#if !MC_HAS_DISPLAY
    (void)now_ms;
#else
    i32 ev = app_poll_button(&g_ui_st, now_ms);
    if (ev != 0) {
        mc_powersave_note_activity(now_ms, 3000u);
        if (ev > 0) {
            u32 role_id = APP_IS_REPEATER ? MC_ADV_TYPE_REPEATER : MC_ADV_TYPE_CHAT;
            u32 act = mc_ui_handle_intent(&g_ui_st, (u32)ev, role_id, now_ms);
            if (act == 1u) {
                g_node_state.flags |= NODE_FLAG_POWEROFF;
            } else if (act != 0u) {
                role_on_ui_action(act, now_ms);
            }
        }
        app_rt_refresh_ui(now_ms);
        return;
    }

    if (app_plat_comp_needs_1hz_ui_poll() != 0u) {
        u32 need_ui = 0u;
        if (!APP_IS_REPEATER) {
            u32 *pin_act = (u32 *)mc_weak_ptr(&g_ui_ble_pin_active);
            if (pin_act && *pin_act != s_ble_pin_ui_prev) {
                s_ble_pin_ui_prev = *pin_act;
                need_ui = 1u;
            }
        }
        if (!need_ui && (now_ms - s_last_ui_ms) >= 1000u) {
            need_ui = 1u;
        }
        if (need_ui) {
            s_last_ui_ms = now_ms;
            app_rt_refresh_ui(now_ms);
        }
    }
#endif
}

/* ============================================================================
 * Unified Telemetry, Battery Cutoff, GPS NMEA & Noise Floor Helpers
 * ============================================================================ */
void app_rt_sample_telemetry(u32 sample_temp, u32 poll_sensors) {
    u32 mv = hal_read_batt_mv();
    g_node_state.batt_mv = (u16)mv;
    if (sample_temp) {
        i32 t = hal_read_temp_dC();
        mc_node_temp_sample(&g_node_state, t);
    }
#if APP_IS_REPEATER
    u32 pos = mc_node_telem_lpp(&g_node_state, g_telem_buf, (u32)sizeof(g_telem_buf));
    if (poll_sensors) {
        u32 (*spoll)(u8 *, u32, u32) = (u32 (*)(u8 *, u32, u32))mc_weak_ptr((void *)hal_sensors_poll_lpp);
        if (spoll) pos = spoll(g_telem_buf, (u32)sizeof(g_telem_buf), pos);
    }
    if (g_node_state.lat_udeg != 0 || g_node_state.lon_udeg != 0) {
        pos = mc_lpp_add_gps(g_telem_buf, (u32)sizeof(g_telem_buf), pos, 1u,
                             g_node_state.lat_udeg, g_node_state.lon_udeg, g_gps_st.alt_mm);
    }
    if (pos > sizeof(g_rptr_telem_lpp)) pos = (u32)sizeof(g_rptr_telem_lpp);
    memcpy(g_rptr_telem_lpp, g_telem_buf, pos);
    g_rptr_telem_lpp_len = pos;
#else
    (void)poll_sensors;
#endif
}

static void app_rt_check_batt_cutoff(void) {
    u32 act = mc_batt_cutoff_check(&g_node_state, g_node_state.batt_mv,
                                   hal_is_ext_powered(), &g_batt_low_streak);
    if (act == 2u) {
        g_low_batt_sleep_req = 1u;
    }
}

static void app_rt_gps_sync_power(u32 on, u32 now_ms) {
    u32 want = on ? 1u : 0u;
    if (want == s_gps_hw_on) return;
    s_gps_hw_on = (u8)want;
    void (*set_pwr)(u32) = (void (*)(u32))mc_weak_ptr((void *)hal_gps_set_power);
    if (set_pwr) set_pwr(want);
    s_gps_line_len = 0u;
    if (want) {
        s_gps_cfg_sent = 0u;
        s_gps_probe_seen = 0u;
        s_gps_on_ms = now_ms;
    } else {
        memset(&g_gps_st, 0, sizeof(g_gps_st));
        /* The next power window starts its RMC sequence at one again. */
        s_gps_applied_rmc_cnt = 0u;
        s_gps_probe_seen = 0u;
        g_gps_rx_bytes = 0u;
        g_gps_nmea_cnt = 0u;
    }
}

static u32 app_rt_nmea_has_valid_csum(const u8 *line, u32 len) {
    if (!line || len < 6u || line[0] != '$' || line[len - 3u] != '*') return 0u;
    u8 xsum = 0u;
    for (u32 i = 1u; i < len - 3u; i++) {
        if (line[i] == '*') return 0u;
        xsum ^= line[i];
    }
    i32 hi = mc_hex_nibble(line[len - 2u]);
    i32 lo = mc_hex_nibble(line[len - 1u]);
    return (hi >= 0 && lo >= 0 && (u8)((hi << 4) | lo) == xsum) ? 1u : 0u;
}

static void app_rt_gps_check_boot_probe(u32 now_ms) {
    u32 (*pfn)(u32, u32) = (u32 (*)(u32, u32))mc_weak_ptr((void *)mc_gps_boot_probe_check);
    if (!pfn) return;
    if (pfn(now_ms, (s_gps_probe_seen != 0u || g_gps_nmea_cnt != 0u) ? 1u : 0u) == 2u) {
        app_rt_gps_sync_power(0u, now_ms);
        g_ui_gps_valid = 0xFFu;
        g_ui_gps_sats  = 0u;
    }
}

static void app_rt_poll_gps(u32 now_ms) {
    u32 want = (g_gps_cli_cfg.hw_on != 0u) ? 1u : 0u;
    app_rt_gps_sync_power(want, now_ms);
    if (!want) return;

    if (!s_gps_cfg_sent && (now_ms - s_gps_on_ms) >= 250u) {
        s_gps_cfg_sent = 1u;
        void (*gwr)(const u8 *, u32) = (void (*)(const u8 *, u32))mc_weak_ptr((void *)hal_gps_write);
        if (gwr) {
            /* Enable GPS + BeiDou + GLONASS on L76K (harmless to receivers that ignore it) */
            static const u8 k_l76k_cfg[] = "$PCAS04,7*1E\r\n";
            gwr(k_l76k_cfg, 14u);
        }
    }

    i32 (*grd)(void) = (i32 (*)(void))mc_weak_ptr((void *)hal_gps_read_byte);
    if (!grd) return;
    for (u32 n = 0u; n < 128u; n++) {
        i32 ch = grd();
        if (ch < 0) break;
        u8 b = (u8)ch;
        g_gps_rx_bytes++;
        if (b == '\r' || b == '\n') {
            if (s_gps_line_len > 0u && s_gps_line_buf[0] == '$') {
                if (mc_gps_parse_nmea(&g_gps_st, s_gps_line_buf, s_gps_line_len, now_ms) != 0u) {
                    g_gps_nmea_cnt++;
                    s_gps_probe_seen = 1u;
                } else if (app_rt_nmea_has_valid_csum(s_gps_line_buf, s_gps_line_len) != 0u) {
                    s_gps_probe_seen = 1u;
                }
            }
            s_gps_line_len = 0u;
        } else if (b == '$') {
            s_gps_line_buf[0] = b;
            s_gps_line_len = 1u;
        } else if (s_gps_line_len > 0u) {
            if (s_gps_line_len < (u32)sizeof(s_gps_line_buf)) {
                s_gps_line_buf[s_gps_line_len++] = b;
            } else {
                s_gps_line_len = 0u;
            }
        }
    }
    app_rt_gps_check_boot_probe(now_ms);
}

void app_rt_gps_1hz_tick(u32 now_ms) {
    app_rt_gps_check_boot_probe(now_ms);
    u32 new_utc = mc_gps_consume_fresh_utc(&g_gps_st, now_ms, &s_gps_applied_rmc_cnt);
    u32 (*clk_fn)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_timesync_get_clock_state);
    u32 trust = clk_fn ? clk_fn() : TIME_CLOCK_UNKNOWN;
    u32 utc_ok = (new_utc != 0u && mc_gps_utc_guard(new_utc, g_node_state.rtc_sec, trust) != 0u) ? 1u : 0u;
    u32 fresh_fix = (g_gps_st.valid != 0u && (now_ms - g_gps_st.fix_at_ms) < GPS_FRESH_MS) ? 1u : 0u;
    u32 has_fix = utc_ok ? 1u : fresh_fix;
    u32 active_before = (g_gps_cli_cfg.hw_on != 0u || g_gps_cli_cfg.enabled != 0u) ? 1u : 0u;
    if (active_before && has_fix) {
        if (utc_ok) {
            g_node_state.rtc_sec = new_utc;
            mc_timesync_note_set(&g_node_state, TIME_CLOCK_TRUSTED);
            trust = TIME_CLOCK_TRUSTED;
        }
        if (g_gps_st.lat_udeg != 0 || g_gps_st.lon_udeg != 0) {
            g_node_state.lat_udeg = g_gps_st.lat_udeg;
            g_node_state.lon_udeg = g_gps_st.lon_udeg;
        }
    }
    u32 gps_on = mc_gps_periodic_tick(now_ms, has_fix, (trust == TIME_CLOCK_TRUSTED) ? 1u : 0u);
    app_rt_gps_sync_power(gps_on, now_ms);
    if (!g_gps_cli_cfg.enabled && !gps_on) {
        g_ui_gps_valid = 0xFFu;
        g_ui_gps_sats  = 0u;
    } else if (gps_on && has_fix) {
        g_ui_gps_valid = 1u;
        g_ui_gps_sats  = g_gps_st.sats;
    } else {
        g_ui_gps_valid = 0u;
        g_ui_gps_sats  = (gps_on && (now_ms - g_gps_st.fix_at_ms) < GPS_FRESH_MS) ? g_gps_st.sats : 0u;
    }
}

static void app_rt_noise_floor_poll(void) {
    u32 now = hal_millis();
    if (g_low_batt_sleep_req ||
        (g_node_state.flags & (NODE_FLAG_RADIO_DIRTY | NODE_FLAG_POWEROFF | NODE_FLAG_REBOOT))) {
        s_nf.remaining = 0u;
        return;
    }
    if (!mc_noise_floor_poll(&s_nf, now, mc_radio_idle_rssi, hal_millis)) return;
#if MC_HAS_WIFI && APP_IS_REPEATER
    void (*set_nf)(i32) = (void (*)(i32))mc_weak_ptr((void *)mc_wifi_rt_set_noise_floor);
    if (set_nf) set_nf((i32)s_nf.floor);
#endif
}

void app_rt_handle_nmea(const u8 *line, u32 len, u32 now_ms, u32 set_clk_flag) {
    if (app_plat_serial_dollar_cmd(line, len) != 0u) return;
    if (mc_fault_marker_local_command(line, len)) return;
    u32 ok = mc_gps_parse_nmea(&g_gps_st, line, len, now_ms);
    if (ok) g_gps_nmea_cnt++;
    if (app_plat_gps_uses_direct_nmea_rtc() != 0u && ok) {
        u32 utc = mc_gps_consume_fresh_utc(&g_gps_st, now_ms, &s_gps_applied_rmc_cnt);
        u32 (*clk_fn)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_timesync_get_clock_state);
        u32 trust = clk_fn ? clk_fn() : TIME_CLOCK_UNKNOWN;
        if (utc != 0u && mc_gps_utc_guard(utc, g_node_state.rtc_sec, trust) != 0u) {
            if (set_clk_flag) {
                u32 rtc = g_node_state.rtc_sec;
                u32 diff = (utc >= rtc) ? (utc - rtc) : (rtc - utc);
                if (diff >= 60u) g_node_state.flags |= MC_RPTR_CLOCK_DIRTY;
            }
            g_node_state.rtc_sec = utc;
            /* The 1 Hz task cannot see this RMC again. Mirror its active receiver
             * check on repeaters, keeping the existing direct companion path. */
            if (!set_clk_flag || g_gps_cli_cfg.hw_on || g_gps_cli_cfg.enabled) {
                mc_timesync_note_set(&g_node_state, TIME_CLOCK_TRUSTED);
            }
        }
    }
}

/* ============================================================================
 * Shared OTA Request Dispatch Helper
 * ============================================================================ */
u32 app_rt_ota_dispatch(u8 op, const u8 *in, u32 in_len, u8 *out, u32 out_cap,
                        const char *src, u32 now_ms) {
    (void)now_ms;
    app_rt_set_ota_src(src);
    g_ota_req_src = (src[0] == 'B') ? (u8)OTA_SRC_BLE : (u8)OTA_SRC_SERIAL;
    out[0] = op;
    u32 n = mc_ota_handle_req(&g_ota_sess, op, in, in_len, out + 1, out_cap > 0u ? out_cap - 1u : 0u);
    return (n > 0u) ? (n + 1u) : 0u;
}

/* ============================================================================
 * Unified Serial Framer ('<' Binary Frame + Text CLI / '$' NMEA)
 * ============================================================================ */
static void app_rt_poll_serial(u32 now_ms) {
    u8 *lbuf = g_app_line_buf;
    const u32 lcap = APP_LINE_BUF_CAP;
    /* Repeater: an over-long line is thrown away up to its newline (or 400 ms of silence). */
    static u8 s_line_drop;

    for (;;) {
        i32 ch = hal_serial_read_byte();
        if (ch < 0) {
            u32 idle = now_ms - g_frm_last_ms;
            /* Partial binary frames, Companion '$'-lines and over-long discarded lines
             * clear after 400 ms; interactive Repeater CLI lines get 15 s so human
             * typing in a serial terminal is not wiped between keystrokes. */
            if (idle >= 400u) {
                g_frm_state = 0u;
                s_line_drop = 0u;
                if (!APP_IS_REPEATER || idle >= 15000u) {
                    g_line_len = 0u;
                }
            }
            return;
        }
        u8 b = (u8)ch;
        mc_powersave_note_activity(now_ms, 2000u);
        if (APP_IS_REPEATER) role_on_serial_byte(now_ms);
        g_frm_last_ms = now_ms;

        if (g_frm_state != 0u) {
            if (g_frm_state == 1u) {
                g_frm_in[1] = b;
                g_frm_need = b;
                g_frm_state = 2u;
            } else if (g_frm_state == 2u) {
                g_frm_in[2] = b;
                g_frm_need |= ((u32)b << 8);
                if (g_frm_need == 0u) {
                    g_frm_state = 0u;
                } else if (g_frm_need > MC_COMP_FRAME_IN_MAX) {
                    g_frm_state = 4u;
                } else {
                    g_frm_pos = 3u;
                    g_frm_state = 3u;
                }
            } else if (g_frm_state == 4u) {
                if (--g_frm_need == 0u) g_frm_state = 0u;
            } else {
                g_frm_in[g_frm_pos++] = b;
                if (g_frm_pos >= g_frm_need + 3u) {
                    u32 need = g_frm_need;
                    g_frm_state = 0u;
                    role_on_bin_frame(g_frm_in + 3, need, APP_LINK_SERIAL, now_ms);
                    return;
                }
            }
            continue;
        }

        if (g_line_len == 0u && s_line_drop == 0u && b == COMP_FRAME_IN) {
            g_frm_in[0] = b;
            g_frm_state = 1u;
            continue;
        }

        if (!APP_IS_REPEATER) {
            if (g_line_len != 0u) {
                if (b == '\r' || b == '\n') {
                    u32 n = g_line_len;
                    g_line_len = 0u;
                    if (n > 0u && lbuf[0] == '$') {
                        app_rt_handle_nmea(lbuf, n, now_ms, 0u);
                    }
                    return;
                } else if (g_line_len < lcap) {
                    lbuf[g_line_len++] = b;
                } else {
                    g_line_len = 0u;
                }
            } else if (b == '$') {
                lbuf[0] = b;
                g_line_len = 1u;
            }
            continue;
        }

        if (b == '\r' || b == '\n') {
            u32 n = g_line_len;
            g_line_len = 0u;
            if (s_line_drop != 0u) {        /* end of a discarded over-long line */
                s_line_drop = 0u;
                continue;
            }
            if (n > 0u) {
                role_on_cli_line(lbuf, n, now_ms);
                return;
            }
            continue;
        }
        if (s_line_drop != 0u) continue;
        if (g_line_len < lcap) {
            lbuf[g_line_len++] = b;
        } else {
            /* Overflow: drop the line, not just the byte, so the parser is never left full. */
            g_line_len = 0u;
            s_line_drop = 1u;
        }
    }
}

static void app_rt_poll_radio_rx(u32 now_ms) {
    if (APP_IS_REPEATER && app_plat_radio_rx_gate(now_ms) == 0u) return;

    i8 snr = 0;
    u8 rssi = 0;
    i32 n = mc_radio_poll_rx(g_radio_buf, 255u, &snr, &rssi);
    if (n == -1 || n == -2) {
        mc_stats_note_rx_err(&g_node_state);
        if (APP_IS_REPEATER) role_on_radio_rx(NULL, (u32)n, 0, 0, now_ms);
        return;
    }
    if (n <= 0) return;
    u32 raw_len = (u32)n;

    mc_powersave_note_activity(now_ms, 1500u);
    i16 rssi_dbm = (rssi != 0u) ? (i16)(-(i32)rssi) : 0;
    u32 rx_air = mc_radio_airtime_ms(&g_node_state.radio, raw_len);
    mc_stats_note_rx_radio(rssi_dbm, snr, rx_air);
    {
        i16 *lr = (i16 *)mc_weak_ptr((void *)&g_ui_last_rssi);
        if (lr && rssi_dbm < 0) *lr = rssi_dbm;
    }

    role_on_radio_rx(g_radio_buf, raw_len, snr, rssi, now_ms);
}

static void app_rt_boot(void) {
    memset(&g_node_state, 0, sizeof(g_node_state));
    g_node_state.board_id           = g_board_desc.board_id;
    g_node_state.radio.freq_hz      = DEFAULT_FREQ_HZ;
    g_node_state.radio.bw_hz        = DEFAULT_BW_HZ;
    g_node_state.radio.sf           = DEFAULT_SF;
    g_node_state.radio.cr           = DEFAULT_CR;
    g_node_state.radio.tx_power     = g_board_desc.default_tx_dbm;
    g_node_state.radio.flags        = g_board_desc.radio_flags;
    g_node_state.radio.preamble_len = 32u;
    g_node_state.radio.sync_word_hi = g_board_desc.sync_word_hi;
    g_node_state.radio.sync_word_lo = g_board_desc.sync_word_lo;
    g_node_state.rtc_sec            = app_plat_default_rtc_sec();
    g_unix_ms                       = app_rt_sec_to_ms64(g_node_state.rtc_sec);

    mc_cli_prefs_ensure_init();
    g_app_ble_active = 0u;
    g_cli_prefs.rx_boosted_gain = (g_node_state.radio.flags & 0x01u) ? 1u : 0u;

    role_init_defaults(&g_node_state);
    app_plat_early_serial_init();
    /* Arm 20s WDT early during boot so flash/radio/display hangs recover cleanly across all 3 ISAs */
    hal_wdt_arm_20s();

    u32 guarded_loaded = 0u;
    u32 guarded = (!APP_IS_REPEATER) ? app_plat_promicro_guarded_boot(&g_node_state, &guarded_loaded) : 0u;
    hal_wdt_feed();

    g_boot_trial = app_plat_trial_boot(g_frm_out, (u32)sizeof(g_frm_out));
    hal_wdt_feed();

    mc_ota_init(&g_ota_sess, app_plat_ota_vt(), app_plat_ota_ctx());
    mc_ota_set_role(&g_ota_sess, APP_IS_REPEATER ? MCEP_ROLE_REPEATER : MCEP_ROLE_COMPANION);

    if (!guarded) {
        (void)role_load_storage(&g_node_state, app_plat_flash_ops(), app_plat_scratch_4k());
    } else {
        (void)role_load_storage(&g_node_state, NULL, NULL);
    }
    hal_wdt_feed();
    g_unix_ms = app_rt_sec_to_ms64(g_node_state.rtc_sec);

    /* Check low-batt wake before initializing heavy peripherals (display/sensors/GPS/radio) */
    g_node_state.batt_mv = (u16)hal_read_batt_mv();
    if (app_plat_boot_low_batt_check(g_node_state.batt_mv) != 0u) {
        hal_reboot();
    }
    app_rt_sample_telemetry(1u, 0u);
    hal_wdt_feed();
    app_plat_display_init();
    hal_wdt_feed();
    {
        void (*sinit)(NodeState *) = (void (*)(NodeState *))mc_weak_ptr((void *)hal_sensors_init);
        if (sinit) sinit(&g_node_state);
    }
    hal_wdt_feed();
    {
        void (*ginit)(void) = (void (*)(void))mc_weak_ptr((void *)hal_gps_init);
        if (ginit) ginit();
        if (app_plat_is_sim() || mc_weak_ptr((void *)hal_gps_read_byte) == NULL) {
            g_gps_cli_cfg.flags &= (u8)~APP_GPS_FLAG_BOOT_PROBE;
        }
        s_gps_hw_on = 0u;
        app_rt_gps_sync_power(g_gps_cli_cfg.hw_on, hal_millis());
    }
    hal_wdt_feed();

    u32 tries = APP_IS_REPEATER ? app_plat_radio_init_tries() : 1u;
    u32 radio_ok = 0u;
    for (u32 t = tries; t > 0u; t--) {
        hal_wdt_feed();
        if (mc_radio_init(&g_node_state.radio) == 0u) { radio_ok = 1u; break; }
        if (t > 1u) hal_delay_ms(50u);
    }
    if (!radio_ok) {
        /* The main loop retries every 500 ms, as after a settings change */
        g_node_state.flags |= NODE_FLAG_RADIO_DIRTY;
        if (APP_IS_REPEATER) {
            g_node_state.err_count++;
            mc_stats_note_err_event();
        }
    }
    hal_wdt_feed();

    app_plat_sw_ble_init(&g_node_state);
#if MC_HAS_DISPLAY
    s_applied_screen_mode = UI_MODE_UNSET;
    mc_ui_init(&g_ui_st, APP_IS_REPEATER ? g_node_state.role : MC_ADV_TYPE_CHAT,
               APP_IS_REPEATER ? UI_RPTR_PAGES : UI_COMP_PAGES);
    mc_ui_apply_screen_prefs(&g_ui_st, g_cli_prefs.screen_timeout_s, g_cli_prefs.screen_home, 0u);
    g_ui_st.page_idx = g_ui_st.home_page;
#endif
    hal_wdt_feed();
    app_plat_fwstore_mount();
    hal_wdt_feed();
#if MC_HAS_WIFI
    mc_wifi_rt_set_node(&g_node_state);
    g_wifi_auto = 0u;
#endif

    u32 now = hal_millis();
    g_node_state.uptime_ms = now;
    if ((g_gps_cli_cfg.flags & APP_GPS_FLAG_BOOT_PROBE) != 0u) {
        g_gps_cli_cfg.win_start_ms = now;
    }
    s_nf.last_start_ms   = now;
    g_last_sec_ms        = now;
    g_last_batt_ms       = now;
    g_last_agc_ms        = now;
    g_batt_low_streak    = 0u;
    g_low_batt_sleep_req = 0u;

    role_on_boot_ready(&g_node_state, now, g_boot_trial, radio_ok);
    hal_wdt_feed();
    mc_txq_set_rx_busy_cb(mc_radio_is_receiving);
    mc_txq_set_rssi_cb(mc_radio_get_rssi_inst);
}

void app_main(void) {
    app_rt_boot();
    hal_wdt_feed();

    for (;;) {
        hal_wdt_feed();
        hal_serial_poll();
        u32 now_ms = hal_millis();
        g_node_state.uptime_ms = now_ms;
        u32 active_net = 0u;
        u32 epd_busy = hal_display_poll();
#if MC_HAS_DISPLAY
        if (epd_busy == 0u && s_ui_dirty_pending != 0u) {
            app_rt_refresh_ui(now_ms);
            epd_busy = hal_display_poll();
        }
#endif
#ifdef MC_ALERT_FEATURE
        if (!APP_IS_REPEATER) mc_alert_tick(now_ms);
#endif

        u32 ble_first = app_plat_ble_poll_before_wifi();
        if (ble_first && role_poll_ble(now_ms) != 0u) active_net = 1u;

#if MC_HAS_WIFI
#if !APP_IS_REPEATER
        mc_comp_wifi_autostart_tick(now_ms, &g_wifi_auto, mc_wifi_rt_start_sta);
#else
        mc_wifi_autostart_tick(now_ms, &g_wifi_auto, mc_wifi_rt_start_sta);
#endif
        u32 wifi_budget = (ble_first && hal_ble_is_connected() != 0u) ? 2u : 32u;
        /* On S3 the BLE controller kernel and the BLE/Wi-Fi TDM only run inside
         * hal_ble_poll(). A long Wi-Fi burst must not hold back a CONNECT_IND
         * (first connection event / 0x3E) or a TDM phase switch: pump BLE
         * between every two Wi-Fi polls. */
        void (*ble_pump)(u32) = ble_first ? (void (*)(u32))mc_weak_ptr((void *)hal_ble_poll) : NULL;
        for (u32 k = 0u; k < wifi_budget; k++) {
            u32 rx_before = g_wifi_rx_cnt;
            i32 w_ev = mc_wifi_rt_poll(now_ms);
            if (w_ev == 0 && g_wifi_rx_cnt == rx_before) break;
            active_net = 1u;
            if (ble_pump && (k & 1u)) ble_pump(hal_millis());
        }
        if (APP_IS_REPEATER) app_plat_ota_deferred_confirm(now_ms, g_boot_trial);
#endif
        if (!ble_first) {
            if (role_poll_ble(now_ms) != 0u) active_net = 1u;
        }
#if MC_HAS_SW_BLE
        else {
            role_ble_watch(now_ms);
        }
#endif

        while ((now_ms - g_last_sec_ms) >= 1000u) {
            g_last_sec_ms += 1000u;
            g_node_state.rtc_sec++;
            g_unix_ms += 1000u;
            mc_stats_update_air_ui(&g_node_state);
            role_tick_1hz(now_ms);
        }

        if ((now_ms - g_last_batt_ms) >= BATT_POLL_INTERVAL_MS) {
            g_last_batt_ms = now_ms;
            app_rt_sample_telemetry(1u, APP_IS_REPEATER);
            app_rt_check_batt_cutoff();
        }

        app_rt_poll_button(now_ms);
        app_rt_poll_radio_rx(now_ms);
        app_rt_poll_gps(now_ms);
        app_rt_poll_serial(now_ms);
        role_apply_ble_req(now_ms);
        role_tick_loop(now_ms, &active_net);

        if (g_node_state.flags & NODE_FLAG_RADIO_DIRTY) {
            static u32 s_radio_retry_ms;
            if (s_radio_retry_ms == 0u || (i32)(now_ms - s_radio_retry_ms) >= 0) {
                if (mc_radio_apply_pending(&g_node_state, mc_radio_init, mc_radio_set_rx)) {
                    s_radio_retry_ms = 0u;
                } else {
                    s_radio_retry_ms = now_ms + 500u;
                }
            }
        }
        mc_cli_agc_reset_tick(now_ms, &g_last_agc_ms, mc_radio_agc_reset);

        if (app_plat_ota_pending() != 0u && !g_cli_prefs.erase_req) {
            app_rt_refresh_ui(now_ms);
#if APP_IS_REPEATER
            role_on_before_reboot();
            (void)app_plat_ota_apply_now();
#else
            /* Obey the same save barrier and retry delay as the final frame. */
            comp_apply_pending_ota();
#endif
        }

        if (g_low_batt_sleep_req != 0u) {
            /* Companion defers clearing this guard until all shutdown saves finish. */
            if (APP_IS_REPEATER) g_low_batt_sleep_req = 0u;
#ifdef MC_ALERT_FEATURE
            if (!APP_IS_REPEATER) mc_alert_silence();
#endif
            g_batt_low_streak = 0u;
            app_rt_refresh_ui(now_ms);
            if (!APP_IS_REPEATER) (void)role_force_save(1u);
            u32 sleep_s = (u32)g_cli_prefs.batt_sleep_min * 60u;
            app_plat_low_batt_sleep(sleep_s);
            if (!APP_IS_REPEATER) g_low_batt_sleep_req = 0u;
        }

        if (g_node_state.flags & NODE_FLAG_POWEROFF) {
#ifdef MC_ALERT_FEATURE
            if (!APP_IS_REPEATER) mc_alert_silence();
#endif
            app_rt_refresh_ui(now_ms);
            g_node_state.flags = (u16)(g_node_state.flags & (u16)~NODE_FLAG_POWEROFF);
            if (!APP_IS_REPEATER && !role_force_save(1u)) continue;
            app_plat_poweroff_hw();
        }

        if ((g_node_state.flags & NODE_FLAG_REBOOT) && !(APP_IS_REPEATER && g_cli_prefs.erase_req)) {
#ifdef MC_ALERT_FEATURE
            if (!APP_IS_REPEATER) mc_alert_silence();
#endif
            g_node_state.flags = (u16)(g_node_state.flags & (u16)~NODE_FLAG_REBOOT);
            if (!role_force_save(1u)) continue;
            if (!role_factory_reset()) continue;
            app_plat_reboot_hw();
        }

        /* TX/RX, radio recovery and power transitions above have priority.
         * Between slices service the full main loop, not a deep idle sleep. */
        app_rt_noise_floor_poll();
        if (s_nf.remaining) continue;

        u32 ps_on = (g_node_state.flags & NODE_FLAG_POWERSAVING) != 0u;
        u32 arm_ms = 1000u;
        u32 arm_alert_hold = 0u;
        u32 busy = (g_frm_state != 0u) || (g_line_len != 0u) || (g_ui_ota_state != 0u)
                 || role_is_busy(now_ms, &arm_ms, &arm_alert_hold);
#if MC_HAS_DISPLAY
        if (s_ui_dirty_pending != 0u) {
            epd_busy = hal_display_poll();
            if (epd_busy == 0u) busy = 1u;
        }
        if (epd_busy != 0u && arm_ms > 25u) arm_ms = 25u;
#else
        (void)epd_busy;
#endif
        PowerSaveState *ps = (PowerSaveState *)mc_weak_ptr(&g_ps_state);
        if (ps && (i32)(now_ms - ps->awake_until_ms) < 0) busy = 1u;
        app_plat_idle_sleep(now_ms, ps_on, busy, active_net, g_app_ble_active,
                            arm_ms, arm_alert_hold);
    }
}
