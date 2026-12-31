/* ============================================================================
 * MeshCore Core — Bridge, Wi-Fi / MQTT Observer, Firmware OTA Policy & TimeKey CLI
 * Shared across all 3 ISAs (ARM, RV32, Xtensa) & both Repeater and Companion.
 * ============================================================================ */
#include "mc_core.h"
#include "mc_board.h"

#if MC_HAS_WIFI
#if !defined(ROLE_COMPANION)
extern void mc_wifi_rt_mqtt_request_status(void) __attribute__((weak));
extern void mc_wifi_rt_get_mqtt_info(u32 out5[5]) __attribute__((weak));
extern u32  mc_wifi_rt_get_mqtt_broker_state(u32 idx) __attribute__((weak));
extern i32  mc_wifi_rt_start_ap_ota_once(u32 now_ms, char out_ssid[18], char out_pwd[11], u32 *out_code) __attribute__((weak));
#endif
extern u32  mc_wifi_rt_get_ip(void)              __attribute__((weak));
extern u32  mc_wifi_rt_get_state(void)           __attribute__((weak));
extern i32  mc_wifi_rt_get_init_err(void)        __attribute__((weak));
extern u32  mc_wifi_rt_is_active(void)           __attribute__((weak));
extern void mc_wifi_rt_stop(void)                __attribute__((weak));
extern void mc_wifi_rt_set_ps(u32 en, u32 now_ms) __attribute__((weak));
extern void mc_wifi_rt_comp_set_en(u32 en)       __attribute__((weak));
extern u32  mc_wifi_rt_was_stopped(void)         __attribute__((weak));
extern u32  mc_wifi_rt_start_tcp_ota(u32 now_ms) __attribute__((weak));
#endif
#if !defined(ROLE_COMPANION)
extern u32  app_start_ble_ota(u32 no_pin, u32 now_ms) __attribute__((weak));
extern void mc_timesync_set_key(const u8 *pub32_or_null) __attribute__((weak));
#endif
#if MC_HAS_DISPLAY
extern u32  mc_ui_cli_screen(const NodeState *node, const u8 *arg, u32 arg_len, u8 *out, u32 cap) __attribute__((weak));
#endif
#if MC_HAS_WIFI
extern void hal_esp_ota_select_slot(u32 slot, u32 st) __attribute__((weak));
extern u32  g_esp_booted_slot __attribute__((weak));
extern u32  mc_ota_slot_bootable(void) __attribute__((weak));
#endif
extern void *g_ota_active_sess __attribute__((weak));
extern void mc_ota_sync_active_policy(const void *pol) __attribute__((weak));
extern u32 role_save_trust_prefs(NodeState *node) __attribute__((weak));
extern void mc_ota_invalidate_active_trust(void) __attribute__((weak));
extern void mc_fwstore_clear_cache(void) __attribute__((weak));
#if !defined(ROLE_REPEATER)
extern u8   g_comp_cli_non_serial __attribute__((weak));
extern OtaPolicy g_comp_ota_policy __attribute__((weak));
extern u8   g_comp_ota_roots[128] __attribute__((weak));
extern u8   g_comp_ota_owners[128] __attribute__((weak));
#endif
extern u32  mc_fwpull_cli_start(void *node, void *ota_sess, u32 is_comp, u32 install_after,
                                u8 *resp, u32 cap) __attribute__((weak));
extern u32  mc_fwpull_install_now(void *node, void *ota_sess, u8 *resp, u32 cap) __attribute__((weak));
extern u32  mc_fwpull_cancel(void *ota_sess, u8 *resp, u32 cap) __attribute__((weak));
extern void mc_fwpull_abort_if_off(void *ota_sess) __attribute__((weak));
extern u32  mc_fwpull_format_status(u8 *out, u32 cap) __attribute__((weak));
extern u32  mc_fwpull_format_info(void *node, void *ota_sess, u32 serial, u32 is_comp,
                                  u8 *out, u32 cap) __attribute__((weak));

static bool parse_hex_bytes(const u8 *s, u32 len, u8 *dst, u32 expected_bytes) {
    if (len != expected_bytes * 2u) return false;
    for (u32 i = 0u; i < expected_bytes; i++) {
        i32 hi = mc_hex_nibble(s[i * 2u]);
        i32 lo = mc_hex_nibble(s[i * 2u + 1u]);
        if (hi < 0 || lo < 0) return false;
        dst[i] = (u8)((hi << 4) | lo);
    }
    return true;
}

static bool parse_fp_list(const u8 *s, u32 len, u8 *dst128, u8 *out_cnt) {
    while (len > 0u && *s == ' ') { s++; len--; }
    while (len > 0u && s[len - 1u] == ' ') { len--; }
    if (mc_str_eq(s, len, "off")) {
        *out_cnt = 0u;
        return true;
    }
    u32 cnt = 0u, i = 0u;
    while (i < len) {
        if (cnt >= 4u) return false;
        u32 st = i;
        while (i < len && s[i] != ',' && s[i] != ' ') i++;
        if (!parse_hex_bytes(s + st, i - st, dst128 + cnt * 32u, 32u)) return false;
        cnt++;
        while (i < len && (s[i] == ',' || s[i] == ' ')) i++;
    }
    if (cnt == 0u) return false;
    *out_cnt = (u8)cnt;
    return true;
}

static void put_fp_list(u8 *out, u32 cap, u32 *pos, const u8 *fps, u32 cnt) {
    for (u32 i = 0u; i < cnt && i < 4u; i++) {
        if (i > 0u) mc_buf_puts(out, cap, pos, ", ");
        mc_buf_put_hex(out, cap, pos, fps + i * 32u, 32u);
    }
}

/* ============================================================================
 * 1. Bridge CLI (`get/set bridge.*`)
 * ============================================================================ */
u32 mc_cli_bridge_cmd(NodeState *node, const u8 *cmd, u32 len, u8 *resp, u32 cap) {
    mc_cli_prefs_ensure_init();
    CliPrefs *cp = &g_cli_prefs;
    u32 pos = 0u;
    u32 pfx;

    if (mc_str_eq(cmd, len, "get bridge.type")) {
#if MC_HAS_WIFI
        mc_buf_puts(resp, cap, &pos, "> espnow");
#else
        mc_buf_puts(resp, cap, &pos, "> none");
#endif
        return pos;
    }
    if (mc_str_eq(cmd, len, "get bridge.enabled")) {
        mc_buf_puts(resp, cap, &pos, g_ps_state.bridge_active ? "> on" : "> off");
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set bridge.enabled ")) != 0u) {
        bool on = (mc_str_starts(cmd + pfx, len - pfx, "on") != 0u);
        g_ps_state.bridge_active = on ? 1u : 0u;
        if (on) node->flags &= (u16)~NODE_FLAG_POWERSAVING;
        cp->prefs_dirty = 1u;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    if (mc_str_eq(cmd, len, "get bridge.delay")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_put_u32(resp, cap, &pos, cp->bridge_delay_ms);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set bridge.delay ")) != 0u) {
        u32 ms = 0u;
        if (!mc_cli_parse_u32(cmd + pfx, len - pfx, &ms) || ms > 10000u) {
            mc_buf_puts(resp, cap, &pos, "Error: delay must be between 0-10000 ms");
            return pos;
        }
        cp->bridge_delay_ms = (u16)ms;
        cp->prefs_dirty = 1u;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    if (mc_str_eq(cmd, len, "get bridge.source")) {
        mc_buf_puts(resp, cap, &pos, cp->bridge_source_rx ? "> logRx" : "> logTx");
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set bridge.source ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = len - pfx;
        cp->bridge_source_rx = (mc_str_eq(a, alen, "rx") || mc_str_eq(a, alen, "logRx") ||
                                mc_str_eq(a, alen, "logrx")) ? 1u : 0u;
        cp->prefs_dirty = 1u;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    if (mc_str_eq(cmd, len, "get bridge.channel")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_put_u32(resp, cap, &pos, cp->bridge_channel);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set bridge.channel ")) != 0u) {
        u32 ch = 0u;
        if (!mc_cli_parse_u32(cmd + pfx, len - pfx, &ch) || ch < 1u || ch > 14u) {
            mc_buf_puts(resp, cap, &pos, "Error: channel must be between 1-14");
            return pos;
        }
        cp->bridge_channel = (u8)ch;
        cp->prefs_dirty = 1u;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    if (mc_str_eq(cmd, len, "get bridge.secret")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_puts(resp, cap, &pos, cp->bridge_secret);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set bridge.secret ")) != 0u) {
        u32 n = len - pfx;
        if (n > 15u) n = 15u;
        memcpy(cp->bridge_secret, cmd + pfx, n);
        cp->bridge_secret[n] = '\0';
        cp->prefs_dirty = 1u;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    if (mc_str_eq(cmd, len, "get bridge.baud")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_put_u32(resp, cap, &pos, cp->bridge_baud);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set bridge.baud ")) != 0u) {
        u32 baud = 0u;
        if (!mc_cli_parse_u32(cmd + pfx, len - pfx, &baud) || baud < 9600u || baud > 115200u) {
            mc_buf_puts(resp, cap, &pos, "Error: baud rate must be between 9600-115200");
            return pos;
        }
        cp->bridge_baud = baud;
        cp->prefs_dirty = 1u;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    return 0u;
}

/* ============================================================================
 * 2. Wi-Fi & MQTT Observer CLI (Repeater & Companion)
 * ============================================================================ */
#if MC_HAS_WIFI
#if !defined(ROLE_COMPANION)
static i32 parse_on_off_strict(const u8 *s, u32 len) {
    while (len > 0u && *s == ' ') { s++; len--; }
    while (len > 0u && s[len - 1u] == ' ') { len--; }
    if (mc_str_eq(s, len, "on"))  return 1;
    if (mc_str_eq(s, len, "off")) return 0;
    return -1;
}

static void sanitize_mqtt_iata(const u8 *s, u32 len, u8 *dst16) {
    while (len > 0u && *s == ' ') { s++; len--; }
    while (len > 0u && s[len - 1u] == ' ') { len--; }
    if (len == 0u) {
        memcpy(dst16, "UNSET", 6u);
        return;
    }
    u32 n = (len > 7u) ? 7u : len;
    for (u32 i = 0u; i < n; i++) {
        u8 c = s[i];
        if (c >= 'a' && c <= 'z') c = (u8)(c - 32u);
        if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-')) {
            c = '_';
        }
        dst16[i] = c;
    }
    dst16[n] = 0u;
}
#endif

static void put_ipv4(u8 *out, u32 cap, u32 *pos, u32 ip) {
    mc_buf_put_u32(out, cap, pos, ip & 0xFFu);        mc_buf_putc(out, cap, pos, '.');
    mc_buf_put_u32(out, cap, pos, (ip >> 8) & 0xFFu); mc_buf_putc(out, cap, pos, '.');
    mc_buf_put_u32(out, cap, pos, (ip >> 16) & 0xFFu);mc_buf_putc(out, cap, pos, '.');
    mc_buf_put_u32(out, cap, pos, (ip >> 24) & 0xFFu);
}
#endif

u32 mc_cli_wifi_mqtt_cmd(NodeState *node, u32 is_comp,
                         const u8 *cmd, u32 len, u8 *resp, u32 cap) {
    (void)node;
    mc_cli_prefs_ensure_init();
    CliPrefs *cp = &g_cli_prefs;
    u32 pos = 0u;
    u32 pfx;

    /* Persisted BLE enable/disable (all ISAs, Companion & Repeater) */
    if (mc_str_eq(cmd, len, "get ble.enabled")) {
        if (is_comp) {
            mc_buf_puts(resp, cap, &pos, g_rptr_ble_en ? "> 1" : "> 0");
        } else {
            mc_buf_puts(resp, cap, &pos, g_rptr_ble_en ? "> on" : "> off");
        }
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set ble.enabled ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = len - pfx;
        while (alen > 0u && *a == ' ') { a++; alen--; }
        while (alen > 0u && a[alen - 1u] == ' ') { alen--; }
        u32 en;
        if (mc_str_eq(a, alen, "1") || mc_str_eq(a, alen, "on")) en = 1u;
        else if (mc_str_eq(a, alen, "0") || mc_str_eq(a, alen, "off")) en = 0u;
        else {
            mc_buf_puts(resp, cap, &pos, is_comp ? "Error, use 0/1/on/off" : "Err - on or off");
            return pos;
        }
        g_rptr_ble_en = en;
        cp->prefs_dirty = 1u;
        cp->ble_apply_req = en ? 1u : 2u;
        if (is_comp) {
            mc_buf_puts(resp, cap, &pos, en ? "> ble.enabled is now 1" : "> ble.enabled is now 0");
        } else {
            mc_buf_puts(resp, cap, &pos, en ? "OK - ble enabled" : "OK - ble disabled");
        }
        return pos;
    }
#if !MC_HAS_WIFI
    return 0u;
#else

    /* Wi-Fi SSID / PWD / Clear / Enabled / Status / IP */
    if (mc_str_eq(cmd, len, "get wifi.ssid")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        if (g_rptr_wifi_ssid[0] != 0u) {
            mc_buf_puts(resp, cap, &pos, (const char *)g_rptr_wifi_ssid);
        } else if (is_comp) {
            mc_buf_puts(resp, cap, &pos, "(not set)");
        }
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set wifi.ssid ")) != 0u) {
        u32 n = len - pfx;
        if (n > 32u) n = 32u;
        memcpy(g_rptr_wifi_ssid, cmd + pfx, n);
        g_rptr_wifi_ssid[n] = 0u;
        cp->prefs_dirty = 1u;
        if (is_comp) {
            mc_buf_puts(resp, cap, &pos, "> wifi.ssid is now ");
            mc_buf_puts(resp, cap, &pos, (const char *)g_rptr_wifi_ssid);
            if (g_rptr_wifi_en == 0u) {
                mc_buf_puts(resp, cap, &pos, " (set wifi.pwd & wifi.enabled 1, then reboot)");
            } else {
                mc_buf_puts(resp, cap, &pos, " (set wifi.pwd too, then reboot)");
            }
        } else {
            cp->net_reboot_req = 1u;
            mc_buf_puts(resp, cap, &pos, "OK - rebooting to apply");
        }
        return pos;
    }
#if !defined(ROLE_REPEATER)
    if (is_comp && mc_str_eq(cmd, len, "get wifi.pwd")) {
        u8 *ns = (u8 *)mc_weak_ptr((void *)&g_comp_cli_non_serial);
        if (ns && *ns != 0u) {
            mc_buf_puts(resp, cap, &pos, "Error: wifi.pwd can only be read on the serial console");
            return pos;
        }
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_puts(resp, cap, &pos, (const char *)g_rptr_wifi_pwd);
        return pos;
    }
#endif
    if ((pfx = mc_str_starts(cmd, len, "set wifi.pwd ")) != 0u || mc_str_eq(cmd, len, "set wifi.pwd")) {
        if (pfx == 0u) pfx = len;       /* no argument = no password (open network) */
        u32 n = len - pfx;
        if (n > 64u) n = 64u;
        if (n != 0u && n < 8u) { /* no such WPA password; use wifi.clear or an empty one for open */
            mc_buf_puts(resp, cap, &pos, "Error: password needs at least 8 characters");
            return pos;
        }
        memcpy(g_rptr_wifi_pwd, cmd + pfx, n);
        g_rptr_wifi_pwd[n] = 0u;
        cp->prefs_dirty = 1u;
        if (!is_comp) cp->net_reboot_req = 1u;
        mc_buf_puts(resp, cap, &pos, is_comp ? "> wifi.pwd updated (reboot to apply)"
                                             : "OK - rebooting to apply");
        return pos;
    }
    if (mc_str_eq(cmd, len, "set wifi.clear")) {
        g_rptr_wifi_ssid[0] = 0u;
        g_rptr_wifi_pwd[0]  = 0u;
        cp->prefs_dirty = 1u;
        if (!is_comp) cp->net_reboot_req = 1u;
        mc_buf_puts(resp, cap, &pos, is_comp ? "> wifi config cleared (reboot to apply)"
                                             : "OK - wifi config cleared, rebooting to apply");
        return pos;
    }
    if (mc_str_eq(cmd, len, "get wifi.enabled")) {
        if (is_comp) {
            mc_buf_puts(resp, cap, &pos, g_rptr_wifi_en ? "> 1" : "> 0");
        } else {
            mc_buf_puts(resp, cap, &pos, g_rptr_wifi_en ? "> on" : "> off");
        }
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set wifi.enabled ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = len - pfx;
        if (is_comp) {
            u32 v = 0u;
            (void)mc_cli_parse_u32(a, alen, &v);
            g_rptr_wifi_en = (v != 0u || mc_str_eq(a, alen, "on")) ? 1u : 0u;
            cp->prefs_dirty = 1u;
            if (g_rptr_wifi_en == 0u) {
                void (*wstop)(void) = (void (*)(void))mc_weak_ptr((void *)mc_wifi_rt_stop);
                if (wstop) wstop();
            }
            mc_buf_puts(resp, cap, &pos, g_rptr_wifi_en
                        ? "> wifi.enabled is now 1 (reboot to apply)"
                        : "> wifi.enabled is now 0 (reboot to apply)");
        } else {
            if (mc_str_eq(a, alen, "on") || mc_str_eq(a, alen, "1")) g_rptr_wifi_en = 1u;
            else if (mc_str_eq(a, alen, "off") || mc_str_eq(a, alen, "0")) g_rptr_wifi_en = 0u;
            else {
                mc_buf_puts(resp, cap, &pos, "Err - on or off");
                return pos;
            }
            cp->prefs_dirty = 1u;
            cp->net_reboot_req = 1u;
            mc_buf_puts(resp, cap, &pos, "OK - rebooting to apply");
        }
        return pos;
    }
    if (mc_str_eq(cmd, len, "get wifi.ps")) {
        if (is_comp) {
            mc_buf_puts(resp, cap, &pos, g_rptr_wifi_ps ? "> 1" : "> 0");
        } else {
            mc_buf_puts(resp, cap, &pos, g_rptr_wifi_ps ? "> on" : "> off");
        }
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set wifi.ps ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = len - pfx;
        if (mc_str_eq(a, alen, "on") || mc_str_eq(a, alen, "1")) g_rptr_wifi_ps = 1u;
        else if (mc_str_eq(a, alen, "off") || mc_str_eq(a, alen, "0")) g_rptr_wifi_ps = 0u;
        else {
            mc_buf_puts(resp, cap, &pos, "Err - on/off or 1/0");
            return pos;
        }
        cp->prefs_dirty = 1u;
        void (*set_ps)(u32, u32) = (void (*)(u32, u32))mc_weak_ptr((void *)mc_wifi_rt_set_ps);
        if (set_ps) set_ps(g_rptr_wifi_ps, node ? node->uptime_ms : 0u);
        mc_buf_puts(resp, cap, &pos, g_rptr_wifi_ps ? "OK - wifi.ps on" : "OK - wifi.ps off");
        return pos;
    }
    if (is_comp && mc_str_eq(cmd, len, "get wifi.tcp")) {
        mc_buf_puts(resp, cap, &pos, cp->wifi_tcp ? "> 1" : "> 0");
        return pos;
    }
    if (is_comp && (pfx = mc_str_starts(cmd, len, "set wifi.tcp ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = len - pfx;
        if (mc_str_eq(a, alen, "on") || mc_str_eq(a, alen, "1")) cp->wifi_tcp = 1u;
        else if (mc_str_eq(a, alen, "off") || mc_str_eq(a, alen, "0")) cp->wifi_tcp = 0u;
        else {
            mc_buf_puts(resp, cap, &pos, "Err - on/off or 1/0");
            return pos;
        }
        cp->prefs_dirty = 1u;
        void (*set_tcp)(u32) = (void (*)(u32))mc_weak_ptr((void *)mc_wifi_rt_comp_set_en);
        if (set_tcp) set_tcp(cp->wifi_tcp);
        mc_buf_puts(resp, cap, &pos, cp->wifi_tcp ? "OK - wifi.tcp on" : "OK - wifi.tcp off");
        return pos;
    }
    if (mc_str_eq(cmd, len, "get wifi.status")) {
        u32 (*get_ip)(void)  = (u32 (*)(void))mc_weak_ptr((void *)mc_wifi_rt_get_ip);
        i32 (*get_err)(void) = (i32 (*)(void))mc_weak_ptr((void *)mc_wifi_rt_get_init_err);
        u32 ip  = get_ip  ? get_ip()  : 0u;
        i32 err = get_err ? get_err() : 0;
        if (is_comp) {
            if (ip != 0u)      mc_buf_puts(resp, cap, &pos, "> connected");
            else if (err != 0) mc_buf_puts(resp, cap, &pos, "> error (init failed)");
            else               mc_buf_puts(resp, cap, &pos, "> disconnected");
        } else {
            mc_buf_puts(resp, cap, &pos, "> ssid:");
            mc_buf_puts(resp, cap, &pos, (const char *)g_rptr_wifi_ssid);
            if (ip != 0u)      mc_buf_puts(resp, cap, &pos, " status:connected ip:");
            else if (err != 0) mc_buf_puts(resp, cap, &pos, " status:init_error ip:");
            else               mc_buf_puts(resp, cap, &pos, " status:disconnected ip:");
            if (ip != 0u) put_ipv4(resp, cap, &pos, ip);
            else          mc_buf_putc(resp, cap, &pos, '-');
        }
        return pos;
    }
    if (is_comp && mc_str_eq(cmd, len, "get wifi.ip")) {
        u32 (*get_ip)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_wifi_rt_get_ip);
        u32 ip = get_ip ? get_ip() : 0u;
        mc_buf_puts(resp, cap, &pos, "> ");
        if (ip != 0u) put_ipv4(resp, cap, &pos, ip);
        else          mc_buf_puts(resp, cap, &pos, "(not connected)");
        return pos;
    }

    if (is_comp) return 0u;

#if !defined(ROLE_COMPANION)
    /* Repeater MQTT Observer CLI */
    if (mc_str_eq(cmd, len, "send mqtt.status")) {
        void (*req)(void) = (void (*)(void))mc_weak_ptr((void *)mc_wifi_rt_mqtt_request_status);
        if (req) req();
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    if (mc_str_eq(cmd, len, "get mqtt.status")) {
        u32 info[5] = { 0u, 0u, 0u, 0u, 0u };
        void (*get_info)(u32 *) = (void (*)(u32 *))mc_weak_ptr((void *)mc_wifi_rt_get_mqtt_info);
        u32  (*get_bst)(u32)    = (u32  (*)(u32))mc_weak_ptr((void *)mc_wifi_rt_get_mqtt_broker_state);
        if (get_info) {
            get_info(info);
        } else {
            u32 (*get_ip)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_wifi_rt_get_ip);
            info[0] = (get_ip && get_ip() != 0u) ? 1u : 0u;
        }
        u32 mct_st = get_bst ? get_bst(0u) : 0u;
        u32 om_st  = get_bst ? get_bst(1u) : info[2];
        bool mct_en    = ((g_rptr_mqtt_brokers & 0x01u) != 0u);
        bool ommesh_en = ((g_rptr_mqtt_brokers & 0x08u) != 0u);
        bool iata_bad  = (g_rptr_mqtt_iata[0] == 0u ||
                          (g_rptr_mqtt_iata[0] == 'U' && g_rptr_mqtt_iata[1] == 'N' &&
                           g_rptr_mqtt_iata[2] == 'S' && g_rptr_mqtt_iata[3] == 'E' &&
                           g_rptr_mqtt_iata[4] == 'T' && g_rptr_mqtt_iata[5] == 0u));
        mc_buf_puts(resp, cap, &pos, "> wifi:");
        mc_buf_puts(resp, cap, &pos, info[0] ? "up" : "down");
        mc_buf_puts(resp, cap, &pos, " ntp:");
        mc_buf_puts(resp, cap, &pos, info[1] ? "ok" : "no");
        if (info[0] && !info[4]) {
            mc_buf_puts(resp, cap, &pos, " dns:no");
        }
        mc_buf_puts(resp, cap, &pos, " iata:");
        mc_buf_puts(resp, cap, &pos, (const char *)g_rptr_mqtt_iata);
        mc_buf_puts(resp, cap, &pos, " meshcoretel:");
        if (!mct_en)           mc_buf_puts(resp, cap, &pos, "off");
        else if (iata_bad)     mc_buf_puts(resp, cap, &pos, "invalid iata");
        else if (mct_st == 3u) mc_buf_puts(resp, cap, &pos, "up");
        else if (mct_st != 0u) mc_buf_puts(resp, cap, &pos, "conn");
        else                   mc_buf_puts(resp, cap, &pos, "wait");
        mc_buf_puts(resp, cap, &pos, " ommesh:");
        if (!ommesh_en)        mc_buf_puts(resp, cap, &pos, "off");
        else if (iata_bad)     mc_buf_puts(resp, cap, &pos, "invalid iata");
        else if (om_st == 3u)  mc_buf_puts(resp, cap, &pos, "up");
        else if (om_st != 0u)  mc_buf_puts(resp, cap, &pos, "conn");
        else                   mc_buf_puts(resp, cap, &pos, "wait");
        mc_buf_puts(resp, cap, &pos, " status:");
        mc_buf_puts(resp, cap, &pos, cp->mqtt_status_cfg ? "on" : "off");
        mc_buf_puts(resp, cap, &pos, " tx:");
        mc_buf_puts(resp, cap, &pos, cp->mqtt_tx ? "on" : "off");
        mc_buf_puts(resp, cap, &pos, " pub=");
        mc_buf_put_u32(resp, cap, &pos, info[3]);
        return pos;
    }
    if (mc_str_eq(cmd, len, "get mqtt.iata")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_puts(resp, cap, &pos, (const char *)g_rptr_mqtt_iata);
        return pos;
    }
    if (mc_str_eq(cmd, len, "set mqtt.iata") || (pfx = mc_str_starts(cmd, len, "set mqtt.iata ")) != 0u) {
        u32 off = mc_str_eq(cmd, len, "set mqtt.iata") ? len : pfx;
        sanitize_mqtt_iata(cmd + off, len - off, g_rptr_mqtt_iata);
        cp->prefs_dirty = 1u;
        cp->net_reboot_req = 1u;
        mc_buf_puts(resp, cap, &pos, "OK - iata ");
        mc_buf_puts(resp, cap, &pos, (const char *)g_rptr_mqtt_iata);
        mc_buf_puts(resp, cap, &pos, ", rebooting to apply");
        return pos;
    }
    if (mc_str_eq(cmd, len, "get mqtt.statuscfg")) {
        mc_buf_puts(resp, cap, &pos, cp->mqtt_status_cfg ? "> on" : "> off");
        return pos;
    }
    if (mc_str_eq(cmd, len, "set mqtt.status") || (pfx = mc_str_starts(cmd, len, "set mqtt.status ")) != 0u) {
        u32 off = mc_str_eq(cmd, len, "set mqtt.status") ? len : pfx;
        i32 v = parse_on_off_strict(cmd + off, len - off);
        if (v < 0) {
            mc_buf_puts(resp, cap, &pos, "Err - on or off");
            return pos;
        }
        cp->mqtt_status_cfg = (u8)v;
        cp->prefs_dirty = 1u;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    if (mc_str_eq(cmd, len, "get mqtt.packets")) {
        mc_buf_puts(resp, cap, &pos, cp->mqtt_packets ? "> on" : "> off");
        return pos;
    }
    if (mc_str_eq(cmd, len, "set mqtt.packets") || (pfx = mc_str_starts(cmd, len, "set mqtt.packets ")) != 0u) {
        u32 off = mc_str_eq(cmd, len, "set mqtt.packets") ? len : pfx;
        i32 v = parse_on_off_strict(cmd + off, len - off);
        if (v < 0) {
            mc_buf_puts(resp, cap, &pos, "Err - on or off");
            return pos;
        }
        cp->mqtt_packets = (u8)v;
        cp->prefs_dirty = 1u;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    if (mc_str_eq(cmd, len, "get mqtt.tx")) {
        mc_buf_puts(resp, cap, &pos, cp->mqtt_tx ? "> on" : "> off");
        return pos;
    }
    if (mc_str_eq(cmd, len, "set mqtt.tx") || (pfx = mc_str_starts(cmd, len, "set mqtt.tx ")) != 0u) {
        u32 off = mc_str_eq(cmd, len, "set mqtt.tx") ? len : pfx;
        i32 v = parse_on_off_strict(cmd + off, len - off);
        if (v < 0) {
            mc_buf_puts(resp, cap, &pos, "Err - on or off");
            return pos;
        }
        cp->mqtt_tx = (u8)v;
        cp->prefs_dirty = 1u;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    if (mc_str_eq(cmd, len, "get mqtt.raw")) {
        mc_buf_puts(resp, cap, &pos, cp->mqtt_raw ? "> on" : "> off");
        return pos;
    }
    if (mc_str_eq(cmd, len, "set mqtt.raw") || (pfx = mc_str_starts(cmd, len, "set mqtt.raw ")) != 0u) {
        u32 off = mc_str_eq(cmd, len, "set mqtt.raw") ? len : pfx;
        i32 v = parse_on_off_strict(cmd + off, len - off);
        if (v < 0) {
            mc_buf_puts(resp, cap, &pos, "Err - on or off");
            return pos;
        }
        cp->mqtt_raw = (u8)v;
        cp->prefs_dirty = 1u;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    if (mc_str_eq(cmd, len, "get mqtt.owner")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_puts(resp, cap, &pos, cp->mqtt_owner);
        return pos;
    }
    if (mc_str_eq(cmd, len, "set mqtt.owner") || (pfx = mc_str_starts(cmd, len, "set mqtt.owner ")) != 0u) {
        u32 off = mc_str_eq(cmd, len, "set mqtt.owner") ? len : pfx;
        const u8 *a = cmd + off;
        u32 alen = len - off;
        while (alen > 0u && *a == ' ') { a++; alen--; }
        while (alen > 0u && a[alen - 1u] == ' ') { alen--; }
        if (alen == 0u) {
            cp->mqtt_owner[0] = '\0';
            cp->prefs_dirty = 1u;
            cp->net_reboot_req = 1u;
            mc_buf_puts(resp, cap, &pos, "OK - rebooting to apply");
            return pos;
        }
        u8 tmp[32];
        if (!parse_hex_bytes(a, alen, tmp, 32u)) {
            mc_buf_puts(resp, cap, &pos, "Err - owner must be 64 hex chars");
            return pos;
        }
        for (u32 i = 0u; i < 64u; i++) {
            u8 c = a[i];
            if (c >= 'a' && c <= 'f') c = (u8)(c - 32u);
            cp->mqtt_owner[i] = (char)c;
        }
        cp->mqtt_owner[64] = '\0';
        cp->prefs_dirty = 1u;
        cp->net_reboot_req = 1u;
        mc_buf_puts(resp, cap, &pos, "OK - rebooting to apply");
        return pos;
    }
    if (mc_str_eq(cmd, len, "get mqtt.email")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_puts(resp, cap, &pos, cp->mqtt_email);
        return pos;
    }
    if (mc_str_eq(cmd, len, "set mqtt.email") || (pfx = mc_str_starts(cmd, len, "set mqtt.email ")) != 0u) {
        u32 off = mc_str_eq(cmd, len, "set mqtt.email") ? len : pfx;
        const u8 *a = cmd + off;
        u32 n = len - off;
        while (n > 0u && *a == ' ') { a++; n--; }
        while (n > 0u && a[n - 1u] == ' ') { n--; }
        if (n > 96u) n = 96u;
        if (n > 0u) memcpy(cp->mqtt_email, a, n);
        cp->mqtt_email[n] = '\0';
        cp->prefs_dirty = 1u;
        cp->net_reboot_req = 1u;
        mc_buf_puts(resp, cap, &pos, "OK - rebooting to apply");
        return pos;
    }
    if (mc_str_eq(cmd, len, "get mqtt.client_version")) {
        mc_buf_puts(resp, cap, &pos, "> " OMMESH_FW_VER_RS);
        return pos;
    }
    if (mc_str_eq(cmd, len, "get mqtt.ommesh")) {
        mc_buf_puts(resp, cap, &pos, (g_rptr_mqtt_brokers & 0x08u) ? "> on" : "> off");
        return pos;
    }
    if (mc_str_eq(cmd, len, "set mqtt.ommesh") || (pfx = mc_str_starts(cmd, len, "set mqtt.ommesh ")) != 0u) {
        u32 off = mc_str_eq(cmd, len, "set mqtt.ommesh") ? len : pfx;
        i32 v = parse_on_off_strict(cmd + off, len - off);
        if (v < 0) {
            mc_buf_puts(resp, cap, &pos, "Err - on or off");
            return pos;
        }
        if (v) g_rptr_mqtt_brokers |= 0x08u;
        else   g_rptr_mqtt_brokers &= ~0x08u;
        cp->prefs_dirty = 1u;
        cp->net_reboot_req = 1u;
        mc_buf_puts(resp, cap, &pos, "OK - rebooting to apply");
        return pos;
    }
    if (mc_str_eq(cmd, len, "get mqtt.meshcoretel")) {
        mc_buf_puts(resp, cap, &pos, (g_rptr_mqtt_brokers & 0x01u) ? "> on" : "> off");
        return pos;
    }
    if (mc_str_eq(cmd, len, "set mqtt.meshcoretel") || (pfx = mc_str_starts(cmd, len, "set mqtt.meshcoretel ")) != 0u) {
        u32 off = mc_str_eq(cmd, len, "set mqtt.meshcoretel") ? len : pfx;
        i32 v = parse_on_off_strict(cmd + off, len - off);
        if (v < 0) {
            mc_buf_puts(resp, cap, &pos, "Err - on or off");
            return pos;
        }
        if (v) g_rptr_mqtt_brokers |= 0x01u;
        else   g_rptr_mqtt_brokers &= ~0x01u;
        cp->prefs_dirty = 1u;
        cp->net_reboot_req = 1u;
        mc_buf_puts(resp, cap, &pos, "OK - rebooting to apply");
        return pos;
    }
#endif /* !ROLE_COMPANION */
    return 0u;
#endif /* MC_HAS_WIFI */
}

/* ============================================================================
 * 3. Firmware Auto-Update, OTA Policy & Time Key CLI
 * ============================================================================ */
/* Persist trust before acknowledging or changing the active OTA session. */
static bool save_trust(NodeState *node, u32 is_comp, u32 is_owner, const u8 *fp, u8 cnt) {
    OtaPolicy *pol[2] = {NULL, NULL};
    u8 *keys[2] = {NULL, NULL};
#if !defined(ROLE_COMPANION)
    pol[0] = &g_rptr_ota_policy;
    keys[0] = is_owner ? g_rptr_ota_owners : g_rptr_ota_roots;
#endif
#if !defined(ROLE_REPEATER)
    pol[1] = (OtaPolicy *)mc_weak_ptr((void *)&g_comp_ota_policy);
    keys[1] = (u8 *)mc_weak_ptr(is_owner ? (void *)g_comp_ota_owners : (void *)g_comp_ota_roots);
#endif
    u32 which = is_comp ? 1u : 0u;
    u32 (*save)(NodeState *) = (u32 (*)(NodeState *))mc_weak_ptr((void *)role_save_trust_prefs);
    if (!save || !pol[which] || !keys[which]) return false;
    OtaPolicy old[2];
    u8 oldkeys[2][128];
    u8 old_root = g_cli_prefs.fw_root_cnt, old_off = g_cli_prefs.fw_root_off;
    u8 old_owner = g_cli_prefs.fw_owner_cnt;
    for (u32 i = 0u; i < 2u; i++) {
        if (!pol[i] || !keys[i]) continue;
        old[i] = *pol[i];
        memcpy(oldkeys[i], keys[i], 128u);
        if (cnt) memcpy(keys[i], fp, (u32)cnt * 32u);
        if (is_owner) { pol[i]->owners = keys[i]; pol[i]->owner_cnt = cnt; }
        else { pol[i]->roots = keys[i]; pol[i]->root_cnt = cnt; }
    }
    if (is_owner) g_cli_prefs.fw_owner_cnt = cnt;
    else { g_cli_prefs.fw_root_cnt = cnt; g_cli_prefs.fw_root_off = (cnt == 0u); }
    if (!save(node)) {
        for (u32 i = 0u; i < 2u; i++) {
            if (!pol[i] || !keys[i]) continue;
            *pol[i] = old[i];
            memcpy(keys[i], oldkeys[i], 128u);
        }
        g_cli_prefs.fw_root_cnt = old_root;
        g_cli_prefs.fw_root_off = old_off;
        g_cli_prefs.fw_owner_cnt = old_owner;
        return false;
    }
    void (*sync_pol)(const void *) = (void (*)(const void *))mc_weak_ptr((void *)mc_ota_sync_active_policy);
    if (sync_pol) sync_pol(pol[which]);
    void (*invalidate)(void) = (void (*)(void))mc_weak_ptr((void *)mc_ota_invalidate_active_trust);
    if (invalidate) invalidate();
    void (*clear)(void) = (void (*)(void))mc_weak_ptr((void *)mc_fwstore_clear_cache);
    if (clear) clear();
    u32 (*cancel)(void *, u8 *, u32) = (u32 (*)(void *, u8 *, u32))mc_weak_ptr((void *)mc_fwpull_cancel);
    void **sess = (void **)mc_weak_ptr((void *)&g_ota_active_sess);
    u8 ignored[1];
    if (cancel) (void)cancel(sess ? *sess : NULL, ignored, sizeof(ignored));
    return true;
}

u32 mc_cli_fw_ota_cmd(NodeState *node, u32 serial, u32 is_comp,
                      const u8 *cmd, u32 len, u8 *resp, u32 cap) {
    mc_cli_prefs_ensure_init();
    CliPrefs *cp = &g_cli_prefs;
    u32 pos = 0u;
    u32 pfx;

    /* screen / ui — inspect live display state or control page/OTA overlay remotely */
    if (mc_str_eq(cmd, len, "screen") || mc_str_eq(cmd, len, "ui")
        || mc_str_starts(cmd, len, "screen ") != 0u) {
#if MC_HAS_DISPLAY
        u32 (*scr_cli)(const NodeState *, const u8 *, u32, u8 *, u32) =
            (u32 (*)(const NodeState *, const u8 *, u32, u8 *, u32))mc_weak_ptr((void *)mc_ui_cli_screen);
        if (scr_cli) {
            u32 off = (mc_str_starts(cmd, len, "screen ") != 0u) ? 7u : len;
            u32 n = scr_cli(node, cmd + off, len - off, resp, cap);
            if (n > 0u) return n;
        }
#endif
        mc_buf_puts(resp, cap, &pos, "Error: no display UI");
        return pos;
    }

#if !defined(ROLE_COMPANION)
    /* start ota ble / fw ble / fw ble open (plus bare "start ota" on non-Wi-Fi boards) */
    if (mc_str_eq(cmd, len, "fw ble") || mc_str_eq(cmd, len, "fw ble open")
        || (!is_comp && mc_str_starts(cmd, len, "start ota ble") != 0u)
#if !MC_HAS_WIFI
        || (!is_comp && mc_str_eq(cmd, len, "start ota"))
#endif
       ) {
        if (is_comp) {
            mc_buf_puts(resp, cap, &pos, "Error: companion accepts BLE/USB OTA directly (use 'fw check' or app)");
            return pos;
        }
        u32 no_pin = mc_str_eq(cmd, len, "fw ble open");
        u32 on_screen = 0u;
        u32 (*start_ble)(u32, u32) = (u32 (*)(u32, u32))mc_weak_ptr((void *)app_start_ble_ota);
        if (start_ble) on_screen = start_ble(no_pin, node->uptime_ms);
        mc_buf_puts(resp, cap, &pos, "OK - BLE OTA open 15m: '");
        mc_buf_puts(resp, cap, &pos, (const char *)node->node_name);
        mc_buf_puts(resp, cap, &pos, no_pin ? "' (no PIN)" :
                                     on_screen ? "' PIN on screen" : "' PIN 123456");
        return pos;
    }
    /* start ota / fw wifi */
    if (mc_str_eq(cmd, len, "fw wifi") || (!is_comp && mc_str_starts(cmd, len, "start ota") != 0u)) {
        if (is_comp) {
            mc_buf_puts(resp, cap, &pos, "Error: companion accepts BLE/USB OTA directly (use 'fw check' or app)");
            return pos;
        }
#if MC_HAS_WIFI
        i32 (*start_ap)(u32, char *, char *, u32 *) =
            (i32 (*)(u32, char *, char *, u32 *))mc_weak_ptr((void *)mc_wifi_rt_start_ap_ota_once);
        char ap_ssid[18];
        char ap_pwd[11];
        u32  ap_code = 0u;
        if (start_ap && start_ap(node->uptime_ms, ap_ssid, ap_pwd, &ap_code) == 0) {
            mc_buf_puts(resp, cap, &pos, "OK - Wi-Fi AP '");
            mc_buf_puts(resp, cap, &pos, ap_ssid);
            mc_buf_puts(resp, cap, &pos, "' (pwd: ");
            mc_buf_puts(resp, cap, &pos, ap_pwd);
            mc_buf_puts(resp, cap, &pos, ") 15m: http://192.168.4.1/update code ");
            mc_buf_put_u32(resp, cap, &pos, ap_code);
        } else
#endif
        {
            mc_buf_puts(resp, cap, &pos, "Error: no Wi-Fi on this board (use 'fw ble' or 'fw check')");
        }
        return pos;
    }
#endif
#if MC_HAS_WIFI
    /* fw tcp (Repeater & Companion on ESP32 Wi-Fi) */
    if (mc_str_eq(cmd, len, "fw tcp")) {
        u32 (*start_tcp)(u32) = (u32 (*)(u32))mc_weak_ptr((void *)mc_wifi_rt_start_tcp_ota);
        if (!start_tcp) {
            mc_buf_puts(resp, cap, &pos, is_comp
                        ? "Error: no Wi-Fi on this board"
                        : "Error: no Wi-Fi on this board (use 'fw ble' or 'fw check')");
            return pos;
        }
        u32 ip = start_tcp(node ? node->uptime_ms : 0u);
        if (ip == 0u) {
            mc_buf_puts(resp, cap, &pos, "Error: wifi not connected (check 'get wifi.status')");
            return pos;
        }
        mc_buf_puts(resp, cap, &pos, "OK - TCP OTA open 15m on ");
        put_ipv4(resp, cap, &pos, ip);
        mc_buf_puts(resp, cap, &pos, ":5000");
        return pos;
    }
#endif

    /* fw help / fw ? */
    if (mc_str_eq(cmd, len, "fw help") || mc_str_eq(cmd, len, "fw ?")) {
#if !MC_HAS_WIFI
        mc_buf_puts(resp, cap, &pos, is_comp
            ? "> fw [check|update|install|cancel|rollback|info] | set fw.{auto,channel,source,root,owner}"
            : "> fw [check|update|install|cancel|rollback|info|ble] | set fw.{auto,channel,source,serve,root,owner}");
#else
        mc_buf_puts(resp, cap, &pos, is_comp
            ? "> fw [check|update|install|cancel|rollback|info|tcp] | set fw.{auto,channel,source,server,root,owner}"
            : "> fw [check|update|install|cancel|rollback|info|ble|wifi|tcp] | set fw.{auto,channel,source,server,serve,root,owner}");
#endif
        return pos;
    }

    /* fw info */
    if (mc_str_eq(cmd, len, "fw info")) {
        u32 (*fmt_info)(void *, void *, u32, u32, u8 *, u32) =
            (u32 (*)(void *, void *, u32, u32, u8 *, u32))mc_weak_ptr((void *)mc_fwpull_format_info);
        void **sess_p = (void **)mc_weak_ptr((void *)&g_ota_active_sess);
        if (fmt_info) {
            return fmt_info(node, sess_p ? *sess_p : NULL, serial, is_comp, resp, cap);
        }
        mc_buf_puts(resp, cap, &pos, "> " OMMESH_FW_VER " [ch:");
        mc_buf_puts(resp, cap, &pos, cp->fw_channel ? "dev" : "stable");
        mc_buf_puts(resp, cap, &pos, " auto:");
        mc_buf_puts(resp, cap, &pos, (cp->fw_mode == 2u) ? "install"
                                   : (cp->fw_mode == 1u) ? "download" : "off");
        mc_buf_puts(resp, cap, &pos, " root:");
        mc_buf_put_u32(resp, cap, &pos, cp->fw_root_cnt);
        mc_buf_putc(resp, cap, &pos, ']');
        return pos;
    }

    /* fw / fw check / fw update / fw install / fw cancel / fw rollback */
    if (mc_str_eq(cmd, len, "fw")) {
        mc_buf_puts(resp, cap, &pos, "> " OMMESH_FW_VER " [");
        mc_buf_puts(resp, cap, &pos, cp->fw_channel ? "dev" : "stable");
        mc_buf_puts(resp, cap, &pos, ", auto:");
        mc_buf_puts(resp, cap, &pos, (cp->fw_mode == 2u) ? "install"
                                   : (cp->fw_mode == 1u) ? "download" : "off");
        mc_buf_puts(resp, cap, &pos, "]");
        u32 (*fmt_st)(u8 *, u32) = (u32 (*)(u8 *, u32))mc_weak_ptr((void *)mc_fwpull_format_status);
        if (fmt_st && pos + 4u < cap) {
            u8 st_buf[96];
            u32 sl = fmt_st(st_buf, sizeof(st_buf) - 1u);
            if (sl > 0u) {
                mc_buf_puts(resp, cap, &pos, " ");
                for (u32 i = 0u; i < sl; i++) mc_buf_putc(resp, cap, &pos, st_buf[i]);
            }
        } else {
            mc_buf_puts(resp, cap, &pos, " idle");
        }
        return pos;
    }
    if (mc_str_eq(cmd, len, "fw check")) {
        u32 (*start_fn)(void *, void *, u32, u32, u8 *, u32) =
            (u32 (*)(void *, void *, u32, u32, u8 *, u32))mc_weak_ptr((void *)mc_fwpull_cli_start);
        void **sess_p = (void **)mc_weak_ptr((void *)&g_ota_active_sess);
        if (start_fn) {
            return start_fn(node, sess_p ? *sess_p : NULL, is_comp, 0u, resp, cap);
        }
        if (cp->fw_root_cnt == 0u) {
            mc_buf_puts(resp, cap, &pos, "Error: no root key pinned (run 'set fw.root <64-hex>' on serial)");
        } else {
            cp->fw_action_req = 1u;
            mc_buf_puts(resp, cap, &pos, "OK - checking ");
            mc_buf_puts(resp, cap, &pos, cp->fw_server);
            mc_buf_puts(resp, cap, &pos, " (no auto-reboot); poll 'fw'");
        }
        return pos;
    }
    if (mc_str_eq(cmd, len, "fw update")) {
        u32 (*start_fn)(void *, void *, u32, u32, u8 *, u32) =
            (u32 (*)(void *, void *, u32, u32, u8 *, u32))mc_weak_ptr((void *)mc_fwpull_cli_start);
        void **sess_p = (void **)mc_weak_ptr((void *)&g_ota_active_sess);
        if (start_fn) {
            return start_fn(node, sess_p ? *sess_p : NULL, is_comp, 1u, resp, cap);
        }
        if (cp->fw_root_cnt == 0u) {
            mc_buf_puts(resp, cap, &pos, "Error: no root key pinned (run 'set fw.root <64-hex>' on serial)");
        } else {
            cp->fw_action_req = 2u;
            mc_buf_puts(resp, cap, &pos, "OK - updating via ");
            mc_buf_puts(resp, cap, &pos, cp->fw_server);
            mc_buf_puts(resp, cap, &pos, "; if newer, will reboot (~25s offline)");
        }
        return pos;
    }
    if (mc_str_eq(cmd, len, "fw install")) {
        u32 (*inst_fn)(void *, void *, u8 *, u32) =
            (u32 (*)(void *, void *, u8 *, u32))mc_weak_ptr((void *)mc_fwpull_install_now);
        void **sess_p = (void **)mc_weak_ptr((void *)&g_ota_active_sess);
        if (inst_fn) {
            return inst_fn(node, sess_p ? *sess_p : NULL, resp, cap);
        }
        mc_buf_puts(resp, cap, &pos, "Error: nothing ready - run 'fw check' or 'fw update' first");
        return pos;
    }
    if (mc_str_eq(cmd, len, "fw cancel")) {
        u32 (*can_fn)(void *, u8 *, u32) =
            (u32 (*)(void *, u8 *, u32))mc_weak_ptr((void *)mc_fwpull_cancel);
        void **sess_p = (void **)mc_weak_ptr((void *)&g_ota_active_sess);
        if (can_fn) {
            return can_fn(sess_p ? *sess_p : NULL, resp, cap);
        }
        cp->fw_action_req = 0u;
        mc_buf_puts(resp, cap, &pos, "OK - nothing to cancel");
        return pos;
    }
    if (mc_str_eq(cmd, len, "fw rollback")) {
#if MC_HAS_WIFI
        const u32 *booted = (const u32 *)mc_weak_ptr((void *)&g_esp_booted_slot);
        void (*sel)(u32, u32) = (void (*)(u32, u32))mc_weak_ptr((void *)hal_esp_ota_select_slot);
        u32 (*slot_ok)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_ota_slot_bootable);
        if (booted && sel && slot_ok && slot_ok() != 0u) {
            sel((*booted) ^ 1u, 2u);
            node->flags |= NODE_FLAG_REBOOT;
            mc_buf_puts(resp, cap, &pos, "OK - switching to previous fw, rebooting in 2s (~15s offline)");
        } else {
            mc_buf_puts(resp, cap, &pos, "Error: no previous firmware stored on this node");
        }
#else
        extern u32 app_techo_rollback(void) __attribute__((weak));
        u32 (*trb)(void) = (u32 (*)(void))mc_weak_ptr((void *)app_techo_rollback);
        if (trb && trb() != 0u) {
            mc_buf_puts(resp, cap, &pos, "OK - switching to previous fw, rebooting in 2s (~15s offline)");
        } else {
            const McBoardDesc *bd = mc_board_desc();
            u32 has_rb = bd ? ((bd->hw_caps & HW_CAP_OTA_ROLLBACK) != 0u)
                            : (node && node->board_id == BOARD_TECHO);
            if (!has_rb) {
                mc_buf_puts(resp, cap, &pos, "Error: rollback not supported on this board (single slot)");
                return pos;
            }
            mc_buf_puts(resp, cap, &pos, "Error: no previous firmware stored on this node");
        }
#endif
        return pos;
    }

    /* get/set fw.root */
    if (mc_str_eq(cmd, len, "get fw.root")) {
#if defined(ROLE_COMPANION)
        const OtaPolicy *cpol = (const OtaPolicy *)mc_weak_ptr((void *)&g_comp_ota_policy);
        const u8 *roots_ptr   = (const u8 *)mc_weak_ptr((void *)g_comp_ota_roots);
        u32 roots_cnt = (cpol && roots_ptr) ? cpol->root_cnt : 0u;
#else
        const u8 *roots_ptr = g_rptr_ota_roots;
        u32 roots_cnt = cp->fw_root_cnt;
#if !defined(ROLE_REPEATER)
        if (is_comp) {
            const OtaPolicy *cpol = (const OtaPolicy *)mc_weak_ptr((void *)&g_comp_ota_policy);
            const u8 *crts = (const u8 *)mc_weak_ptr((void *)g_comp_ota_roots);
            if (cpol && crts && cpol->root_cnt > 0u) {
                roots_ptr = crts;
                roots_cnt = cpol->root_cnt;
            }
        }
#endif
#endif
        mc_buf_puts(resp, cap, &pos, "> ");
        if (roots_cnt == 0u) {
            mc_buf_puts(resp, cap, &pos, "none, unsigned updates accepted over BLE, Wi-Fi and USB, none over LoRa");
        } else {
            put_fp_list(resp, cap, &pos, roots_ptr, roots_cnt);
        }
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set fw.root ")) != 0u) {
        u8 tmp[128];
        u8 cnt = 0u;
        if (!parse_fp_list(cmd + pfx, len - pfx, tmp, &cnt)) {
            mc_buf_puts(resp, cap, &pos, "Error: up to 4 fingerprints of 64 hex digits, or off");
            return pos;
        }
        if (!serial) {
            mc_buf_puts(resp, cap, &pos, "Error: root trust can only be changed on the serial console");
            return pos;
        }
        if (!save_trust(node, is_comp, 0u, tmp, cnt)) {
            mc_buf_puts(resp, cap, &pos, "Error: trust prefs not saved (retry on serial)");
            return pos;
        }
        if (cnt == 0u) {
            mc_buf_puts(resp, cap, &pos, "OK - unsigned updates accepted over BLE, Wi-Fi and USB, none over LoRa");
        } else {
            mc_buf_puts(resp, cap, &pos, "OK - only signed releases are installed");
        }
        return pos;
    }

    /* get/set fw.owner */
    if (mc_str_eq(cmd, len, "get fw.owner")) {
#if defined(ROLE_COMPANION)
        const OtaPolicy *cpol = (const OtaPolicy *)mc_weak_ptr((void *)&g_comp_ota_policy);
        const u8 *own_ptr     = (const u8 *)mc_weak_ptr((void *)g_comp_ota_owners);
        u32 own_cnt = (cpol && own_ptr) ? cpol->owner_cnt : 0u;
#else
        const u8 *own_ptr = g_rptr_ota_owners;
        u32 own_cnt = cp->fw_owner_cnt;
#if !defined(ROLE_REPEATER)
        if (is_comp) {
            const OtaPolicy *cpol = (const OtaPolicy *)mc_weak_ptr((void *)&g_comp_ota_policy);
            const u8 *cown = (const u8 *)mc_weak_ptr((void *)g_comp_ota_owners);
            if (cpol && cown && cpol->owner_cnt > 0u) {
                own_ptr = cown;
                own_cnt = cpol->owner_cnt;
            }
        }
#endif
#endif
        mc_buf_puts(resp, cap, &pos, "> ");
        if (own_cnt == 0u) {
            mc_buf_puts(resp, cap, &pos, "none, the root's signature is enough");
        } else {
            put_fp_list(resp, cap, &pos, own_ptr, own_cnt);
        }
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set fw.owner ")) != 0u) {
        u8 tmp[128];
        u8 cnt = 0u;
        if (!parse_fp_list(cmd + pfx, len - pfx, tmp, &cnt)) {
            mc_buf_puts(resp, cap, &pos, "Error: up to 4 fingerprints of 64 hex digits, or off");
            return pos;
        }
        if (cnt > 0u && cp->fw_root_cnt == 0u) {
            mc_buf_puts(resp, cap, &pos, "Error: pin the root key first (set fw.root)");
            return pos;
        }
        if (!serial) {
            mc_buf_puts(resp, cap, &pos, "Error: owner trust can only be changed on the serial console");
            return pos;
        }
        if (!save_trust(node, is_comp, 1u, tmp, cnt)) {
            mc_buf_puts(resp, cap, &pos, "Error: trust prefs not saved (retry on serial)");
            return pos;
        }
        mc_buf_puts(resp, cap, &pos, cnt ? "OK - owner key pinned" : "OK - the root's signature is enough");
        return pos;
    }

    /* get/set fw.auto */
    if (mc_str_eq(cmd, len, "get fw.auto")) {
        mc_buf_puts(resp, cap, &pos, (cp->fw_mode == 2u) ? "> install"
                                   : (cp->fw_mode == 1u) ? "> download" : "> off");
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set fw.auto ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = len - pfx;
        if (mc_str_eq(a, alen, "off"))           cp->fw_mode = 0u;
        else if (mc_str_eq(a, alen, "download")) cp->fw_mode = 1u;
        else if (mc_str_eq(a, alen, "install"))  cp->fw_mode = 2u;
        else {
            mc_buf_puts(resp, cap, &pos, "Error: off, download or install");
            return pos;
        }
        if (cp->fw_mode == 0u) {
            void (*ab_fn)(void *) = (void (*)(void *))mc_weak_ptr((void *)mc_fwpull_abort_if_off);
            void **sess_p = (void **)mc_weak_ptr((void *)&g_ota_active_sess);
            if (ab_fn && sess_p && *sess_p) ab_fn(*sess_p);
        }
        mc_buf_puts(resp, cap, &pos, (cp->fw_mode == 0u) ? "OK - fw.auto=off (manual only)"
                                   : (cp->fw_mode == 1u) ? "OK - fw.auto=download (downloads in background, asks 'fw install')"
                                                         : "OK - fw.auto=install (auto-downloads and reboots on new release)");
        return pos;
    }

    /* get/set fw.channel */
    if (mc_str_eq(cmd, len, "get fw.channel")) {
        mc_buf_puts(resp, cap, &pos, cp->fw_channel ? "> dev" : "> stable");
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set fw.channel ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = len - pfx;
        if (mc_str_eq(a, alen, "stable"))   cp->fw_channel = 0u;
        else if (mc_str_eq(a, alen, "dev")) cp->fw_channel = 1u;
        else {
            mc_buf_puts(resp, cap, &pos, "Error: stable or dev");
            return pos;
        }
        {
            void (*clr_fn)(void) = (void (*)(void))mc_weak_ptr((void *)mc_fwstore_clear_cache);
            if (clr_fn) clr_fn();
        }
        mc_buf_puts(resp, cap, &pos, cp->fw_channel ? "OK - fw.channel=dev (prerelease builds)"
                                                    : "OK - fw.channel=stable");
        return pos;
    }

    /* get/set fw.source */
    if (mc_str_eq(cmd, len, "get fw.source")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        if (cp->fw_source_len == 0u) {
            mc_buf_puts(resp, cap, &pos, "auto");
        } else {
            u32 show = (cp->fw_source_len > 4u) ? 4u : cp->fw_source_len;
            mc_buf_put_hex(resp, cap, &pos, cp->fw_source, show);
        }
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set fw.source ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = len - pfx;
        if (mc_str_eq(a, alen, "auto")) {
            cp->fw_source_len = 0u;
            mc_buf_puts(resp, cap, &pos, "OK - fw.source=auto (wifi first, then best lora peer)");
            return pos;
        }
        if (alen >= 8u && alen <= 64u && (alen & 1u) == 0u) {
            u32 nb = alen >> 1;
            if (parse_hex_bytes(a, alen, cp->fw_source, nb)) {
                cp->fw_source_len = (u8)nb;
                mc_buf_puts(resp, cap, &pos, "OK - fw.source=");
                mc_buf_put_hex(resp, cap, &pos, cp->fw_source, (nb > 4u) ? 4u : nb);
                mc_buf_puts(resp, cap, &pos, " (lora peer only)");
                return pos;
            }
        }
        mc_buf_puts(resp, cap, &pos, "Error: 8+ hex digits or auto");
        return pos;
    }

#if !defined(ROLE_COMPANION)
    /* get/set fw.serve (Repeater) */
    if (!is_comp && mc_str_eq(cmd, len, "get fw.serve")) {
        mc_buf_puts(resp, cap, &pos, cp->fw_serve ? "> on" : "> off");
        return pos;
    }
    if (!is_comp && (pfx = mc_str_starts(cmd, len, "set fw.serve ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = len - pfx;
        if (mc_str_eq(a, alen, "on"))       cp->fw_serve = 1u;
        else if (mc_str_eq(a, alen, "off")) cp->fw_serve = 0u;
        else {
            mc_buf_puts(resp, cap, &pos, "Error: on or off");
            return pos;
        }
        mc_buf_puts(resp, cap, &pos, cp->fw_serve ? "OK - fw.serve=on (relays updates to lora peers)"
                                                  : "OK - fw.serve=off");
        return pos;
    }
#endif

#if MC_HAS_WIFI
    /* get/set fw.server */
    if (mc_str_eq(cmd, len, "get fw.server")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_puts(resp, cap, &pos, cp->fw_server);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, len, "set fw.server ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = len - pfx;
        if (alen == 0u || alen > 63u) {
            mc_buf_puts(resp, cap, &pos, "Error: a host name, or host:port");
            return pos;
        }
        for (u32 i = 0u; i < alen; i++) {
            if (a[i] <= ' ') {
                mc_buf_puts(resp, cap, &pos, "Error: a host name, or host:port");
                return pos;
            }
        }
        memcpy(cp->fw_server, a, alen);
        cp->fw_server[alen] = '\0';
        {
            void (*clr_fn)(void) = (void (*)(void))mc_weak_ptr((void *)mc_fwstore_clear_cache);
            if (clr_fn) clr_fn();
        }
        mc_buf_puts(resp, cap, &pos, "OK - release server ");
        mc_buf_puts(resp, cap, &pos, cp->fw_server);
        return pos;
    }
#endif

#if !defined(ROLE_COMPANION)
    /* get/set time.key (Repeater; serial-only for set) */
    if (!is_comp && mc_str_eq(cmd, len, "get time.key")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        if (!cp->time_key_custom) {
            mc_buf_puts(resp, cap, &pos, "built in (nw.ommesh.ru)");
        } else {
            u8 hash[32];
            mc_sha256(cp->time_key_pub, 32u, hash);
            mc_buf_put_hex(resp, cap, &pos, hash, 4u);
            mc_buf_puts(resp, cap, &pos, " (set by hand)");
        }
        return pos;
    }
    if (!is_comp && (pfx = mc_str_starts(cmd, len, "set time.key ")) != 0u) {
        if (!serial) {
            mc_buf_puts(resp, cap, &pos, "Error: the time server's key is changed on the serial console only");
            return pos;
        }
        const u8 *a = cmd + pfx;
        u32 alen = len - pfx;
        if (mc_str_eq(a, alen, "default")) {
            cp->time_key_custom = 0u;
            void (*ts_key)(const u8 *) = (void (*)(const u8 *))mc_weak_ptr((void *)mc_timesync_set_key);
            if (ts_key) ts_key(NULL);
            mc_buf_puts(resp, cap, &pos, "OK - the built-in key");
            return pos;
        }
        if (parse_hex_bytes(a, alen, cp->time_key_pub, 32u)) {
            cp->time_key_custom = 1u;
            void (*ts_key)(const u8 *) = (void (*)(const u8 *))mc_weak_ptr((void *)mc_timesync_set_key);
            if (ts_key) ts_key(cp->time_key_pub);
            mc_buf_puts(resp, cap, &pos, "OK - time server key set");
            return pos;
        }
        mc_buf_puts(resp, cap, &pos, "Error: default, or public key (64 hex digits)");
        return pos;
    }
#endif

    return 0u;
}

const char *mc_cli_fw_server_str(void) {
    mc_cli_prefs_ensure_init();
    return g_cli_prefs.fw_server;
}

u32 mc_cli_get_mqtt_flags(void) {
    mc_cli_prefs_ensure_init();
    return ((u32)(g_cli_prefs.mqtt_status_cfg != 0u))
         | ((u32)(g_cli_prefs.mqtt_packets    != 0u) << 1)
         | ((u32)(g_cli_prefs.mqtt_tx         != 0u) << 2)
         | ((u32)(g_cli_prefs.mqtt_raw        != 0u) << 3);
}

#define MC_WIFI_AUTOSTART_RETRY_MS 10000u

/* Deferred Wi-Fi STA auto-start for Repeater & Companion (Issues #25 & #35).
 * state encoding: 0 = boot wait (<2000ms), 1 = started OK, >=2 = next retry timestamp. */
u32 mc_wifi_autostart_tick(u32 now_ms, u32 *state,
                           i32 (*start_sta_fn)(const u8 *ssid, u32 ssid_len,
                                               const u8 *pwd, u32 pwd_len)) {
#if !MC_HAS_WIFI
    (void)now_ms; (void)state; (void)start_sta_fn;
    return 0u;
#else
    if (!state || *state == 1u) return 0u;
    {
        u32 (*was_stop)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_wifi_rt_was_stopped);
        if (was_stop && was_stop() != 0u) {
            *state = 1u;
            return 0u;
        }
    }
    if (*state == 0u) {
        if (now_ms < 2000u) return 0u;
    } else {
        if ((i32)(now_ms - *state) < 0) return 0u;
    }
    if (g_rptr_wifi_en == 0u || g_rptr_wifi_ssid[0] == 0u || !start_sta_fn) {
        *state = 1u;
        return 0u;
    }
    u32 (*is_act)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_wifi_rt_is_active);
    if (is_act && is_act() != 0u) {
        *state = 1u;
        return 0u;
    }
    u32 slen = 0u;
    while (slen < 32u && g_rptr_wifi_ssid[slen] != 0u) slen++;
    u32 plen = 0u;
    while (plen < 64u && g_rptr_wifi_pwd[plen] != 0u) plen++;
    if (start_sta_fn(g_rptr_wifi_ssid, slen, g_rptr_wifi_pwd, plen) == 0) {
        *state = 1u;
        return 1u;
    }
    u32 next_ms = now_ms + MC_WIFI_AUTOSTART_RETRY_MS;
    if (next_ms <= 1u) next_ms = 2u;
    *state = next_ms;
    return 0u;
#endif
}
