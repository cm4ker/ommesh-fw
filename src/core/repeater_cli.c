/* ============================================================================
 * MeshCore Core — Repeater Text CLI Parser & Command Handler
 * Full parity with upstream MeshCore C++ (CommonCLI + MyMesh) & meshcore-rs.
 * ============================================================================ */
#include "mc_core.h"
#include "mc_board.h"
#include "mc_cpu_freq.h"

extern u32  mc_wifi_rt_cli(const u8 *cmd, u32 cmd_len, u32 uptime_ms, u8 *resp, u32 cap) __attribute__((weak));
/* Weak hook to mcep_ext */
extern u32  mc_timeserve_cli(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 cap) __attribute__((weak));
extern void mc_timesync_note_set(NodeState *node, u32 clock_state) __attribute__((weak));
extern u32  mc_timesync_build_req(NodeState *node, Packet *pkt) __attribute__((weak));
extern u32  mc_timesync_get_mode(void) __attribute__((weak));
extern void mc_timesync_set_mode(u32 mode) __attribute__((weak));
extern u32  mc_timesync_get_clock_state(void) __attribute__((weak));
extern u32  hal_sensors_format_scan(u8 *out, u32 cap) __attribute__((weak));
extern u32  hal_sensors_format_readings(NodeState *node, u8 *out, u32 cap) __attribute__((weak));

u8            g_rptr_owner_info[128];
u32           g_rptr_seen_size;
u32           g_rptr_flood_ttl;
u32           g_rptr_cli_sender_ts;
u8            g_rptr_cli_non_serial;

#define CLOCK_SET_MAX_SEC 4102444800u     /* 2100-01-01 */
Packet        g_rptr_ts_tx_pkt;
u32           g_rptr_ts_tx_ready;
u32           g_rptr_admin_cnt;
AdminAclEntry g_rptr_admin_acl[16];
u8            g_rptr_screen_mode;
u8            g_rptr_screen_dirty;
u8            g_rptr_hash_dirty;

static bool parse_i32_prefix(const u8 *s, u32 len, i32 *out) {
    while (len > 0u && *s == ' ') { s++; len--; }
    if (len == 0u) return false;
    bool neg = false;
    if (*s == '-') { neg = true; s++; len--; }
    else if (*s == '+') { s++; len--; }
    u32 acc = 0u, digits = 0u;
    while (len > 0u) {
        u8 c = *s++;
        len--;
        if (c < '0' || c > '9') break;
        acc = acc * 10u + (u32)(c - '0');
        digits++;
    }
    if (digits == 0u) return false;
    *out = neg ? -(i32)acc : (i32)acc;
    return true;
}

static bool validate_ed25519_prv(const u8 *prv64) {
    /* Clamped Ed25519 expanded scalar check: bits 0..2 == 0, bit 254 == 1, bit 255 == 0 */
    if ((prv64[0] & 0x07u) != 0u) return false;
    if ((prv64[31] & 0xC0u) != 0x40u) return false;
    return true;
}

static u32 fmt_neighbors(const NodeState *node, u8 *resp, u32 cap) {
    u32 cnt = node->neighbor_count;
    if (cnt > NEIGHBOR_MAX) cnt = NEIGHBOR_MAX;
    u8 idx[NEIGHBOR_MAX];
    u32 n_valid = 0u;
    for (u32 i = 0u; i < cnt; i++) {
        if (node->neighbors[i].last_seen != 0u) {
            idx[n_valid++] = (u8)i;
        }
    }
    /* Insertion sort descending by last_seen (most recent first) */
    for (u32 i = 1u; i < n_valid; i++) {
        u8 key = idx[i];
        u32 key_ts = node->neighbors[key].last_seen;
        u32 j = i;
        while (j > 0u && node->neighbors[idx[j - 1u]].last_seen < key_ts) {
            idx[j] = idx[j - 1u];
            j--;
        }
        idx[j] = key;
    }
    u32 pos = 0u;
    if (n_valid == 0u) {
        mc_buf_puts(resp, cap, &pos, "-none-");
        return pos;
    }
    u32 now = node->rtc_sec;
    for (u32 i = 0u; i < n_valid; i++) {
        if (pos >= 134u) break;
        if (i > 0u) mc_buf_putc(resp, cap, &pos, '\n');
        const Neighbor *nb = &node->neighbors[idx[i]];
        u32 age = (now >= nb->last_seen) ? (now - nb->last_seen) : 0u;
        mc_buf_put_hex(resp, cap, &pos, nb->pub_key, 4u);
        mc_buf_putc(resp, cap, &pos, ':');
        mc_buf_put_u32(resp, cap, &pos, age);
        mc_buf_putc(resp, cap, &pos, ':');
        mc_buf_put_i32(resp, cap, &pos, (i32)nb->snr);
    }
    return pos;
}

static u32 cmd_neighbor_remove(NodeState *node, const u8 *hex, u32 hlen, u8 *resp, u32 cap) {
    while (hlen > 0u && *hex == ' ') { hex++; hlen--; }
    while (hlen > 0u && hex[hlen - 1u] == ' ') hlen--;
    u32 pos = 0u;
    if (hlen == 0u || (hlen & 1u) != 0u || hlen > MC_PUB_KEY_SIZE * 2u) {
        mc_buf_puts(resp, cap, &pos, "ERR: bad pubkey");
        return pos;
    }
    u32 nbytes = hlen >> 1;
    u8 pfx[MC_PUB_KEY_SIZE];
    for (u32 i = 0u; i < nbytes; i++) {
        i32 hi = mc_hex_nibble(hex[i * 2u]);
        i32 lo = mc_hex_nibble(hex[i * 2u + 1u]);
        if (hi < 0 || lo < 0) {
            mc_buf_puts(resp, cap, &pos, "ERR: bad pubkey");
            return pos;
        }
        pfx[i] = (u8)((hi << 4) | lo);
    }
    u32 cnt = node->neighbor_count;
    if (cnt > NEIGHBOR_MAX) cnt = NEIGHBOR_MAX;
    u32 dst = 0u;
    for (u32 i = 0u; i < cnt; i++) {
        bool match = memcmp(node->neighbors[i].pub_key, pfx, nbytes) == 0;
        if (!match) {
            if (dst != i) node->neighbors[dst] = node->neighbors[i];
            dst++;
        }
    }
    node->neighbor_count = dst;
    mc_buf_puts(resp, cap, &pos, "OK");
    return pos;
}

static u32 repeater_cli_inner(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 cap) {
    while (cmd_len > 0u && cmd[0] == ' ') { cmd++; cmd_len--; }
    while (cmd_len > 0u) {
        u8 c = cmd[cmd_len - 1u];
        if (c == '\r' || c == '\n' || c == ' ') cmd_len--;
        else break;
    }
    if (cmd_len == 0u) return 0u;

    mc_cli_prefs_ensure_init();
    CliPrefs *cp = &g_cli_prefs;
    u32 serial = (g_rptr_cli_non_serial == 0u && g_rptr_cli_sender_ts == 0u) ? 1u : 0u;
    u32 pos = 0u;
    u32 pfx;
    u32 r;

    /* 0. Shared modular handlers (Radio/Routing Prefs, Regions, Bridge, WiFi/MQTT, FW/OTA) */
    if ((r = mc_cli_radio_prefs(node, serial, 0u, cmd, cmd_len, resp, cap)) != 0u) return r;
    if ((r = mc_cli_region_cmd(node, cmd, cmd_len, resp, cap)) != 0u) return r;
    if (mc_cli_region_is_loading()) return 0u; /* `region load` returns empty reply */
    if ((r = mc_cli_bridge_cmd(node, cmd, cmd_len, resp, cap)) != 0u) return r;
    if ((r = mc_cli_wifi_mqtt_cmd(node, 0u, cmd, cmd_len, resp, cap)) != 0u) return r;
    if ((r = mc_cli_fw_ota_cmd(node, serial, 0u, cmd, cmd_len, resp, cap)) != 0u) return r;

    /* 0b. Custom Wi-Fi runtime debug CLI (wifi sta/espnow/stop/ps/diag/status, fw tcp, mqtt.status) */
    if (mc_wifi_rt_cli) {
        if ((r = mc_wifi_rt_cli(cmd, cmd_len, node->uptime_ms, resp, cap)) != 0u) return r;
    }

    /* Only wired maintenance and authenticated LoRa admins. BLE has no ACL sender. */
#if MC_HAS_CPU_FREQ
    if ((serial || g_rptr_cli_sender_ts != 0u) &&
        (mc_str_eq(cmd, cmd_len, "get cpu.freq") || mc_str_eq(cmd, cmd_len, "set cpu.freq") ||
         mc_str_starts(cmd, cmd_len, "set cpu.freq "))) {
        if (cmd[0] == 's') {
            pfx = mc_str_starts(cmd, cmd_len, "set cpu.freq ");
            int mhz = pfx ? mc_cpu_freq_parse(cmd + pfx, cmd_len - pfx) : -1;
            if (mhz < 0) {
                mc_buf_puts(resp, cap, &pos, "Error: use auto|80|160|240");
                return pos;
            }
            if (!mc_cpu_freq_apply((u32)mhz, node->temp_valid ? node->temp_dc : MC_TEMP_INVALID)) {
                mc_buf_puts(resp, cap, &pos, "Error: CPU clock unavailable, mode=auto");
                return pos;
            }
            mc_buf_puts(resp, cap, &pos, "OK");
            return pos;
        }
        u32 current = hal_cpu_freq_get();
        if (!current) {
            mc_buf_puts(resp, cap, &pos, "Error: CPU clock unavailable");
            return pos;
        }
        mc_buf_puts(resp, cap, &pos, "> ");
        if (mc_cpu_freq_mode()) mc_buf_put_u32(resp, cap, &pos, mc_cpu_freq_mode());
        else mc_buf_puts(resp, cap, &pos, "auto");
        mc_buf_puts(resp, cap, &pos, " current=");
        mc_buf_put_u32(resp, cap, &pos, current);
        mc_buf_puts(resp, cap, &pos, " MHz");
        return pos;
    }
#endif

    /* 1. ver / power / get role / erase */
    if (mc_str_eq(cmd, cmd_len, "ver")) {
        mc_buf_puts(resp, cap, &pos, OMMESH_FW_VER_RS);
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "power")) {
        mc_buf_puts(resp, cap, &pos, "batt:");
        mc_buf_put_u32(resp, cap, &pos, node->batt_mv);
        mc_buf_puts(resp, cap, &pos, " mV usb:n/a solar_chg:n/a ext:no charger:no");
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "get role")) {
        mc_buf_puts(resp, cap, &pos, (node->role == MC_ADV_TYPE_ROOM) ? "> room_server" : "> repeater");
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "erase")) {
        if (!serial) {
            mc_buf_puts(resp, cap, &pos, "Unknown command");
            return pos;
        }
#if MC_HAS_CPU_FREQ
        if (mc_cpu_freq_mode()) mc_cpu_freq_apply(0u, MC_TEMP_INVALID);
#endif
        cp->erase_req = 1u;
        mc_buf_puts(resp, cap, &pos, "File system erase: pending");
        return pos;
    }

    /* 2-3. get/set name (with invalid-char validation) */
    if (mc_str_eq(cmd, cmd_len, "get name")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_puts(resp, cap, &pos, (const char *)node->node_name);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set name ")) != 0u) {
        const u8 *nm = cmd + pfx;
        u32 n = cmd_len - pfx;
        if (!mc_cli_is_valid_name(nm, n)) {
            mc_buf_puts(resp, cap, &pos, "Error, bad chars");
            return pos;
        }
        if (n > 31u) n = 31u;
        memcpy(node->node_name, nm, n);
        node->node_name[n] = 0u;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    /* 4. clock sync / clock */
    if (mc_str_starts(cmd, cmd_len, "clock sync") != 0u) {
        if (g_rptr_cli_sender_ts <= node->rtc_sec) {
            mc_buf_puts(resp, cap, &pos, "ERR: clock cannot go backwards");
            return pos;
        }
        /* Forward steps cannot be undone over the air, so a wrong clock of one admin phone must
         * not carry the node away: no impossible dates, and no big jump from a trusted time. */
        if (g_rptr_cli_sender_ts >= CLOCK_SET_MAX_SEC || !mc_cli_ts_plausible(node, g_rptr_cli_sender_ts)) {
            mc_buf_puts(resp, cap, &pos, "ERR: time out of range");
            return pos;
        }
        node->rtc_sec = g_rptr_cli_sender_ts + 1u;
        node->flags  |= MC_RPTR_CLOCK_DIRTY;
        if (mc_timesync_note_set) mc_timesync_note_set(node, TIME_CLOCK_APPROX);
        mc_buf_puts(resp, cap, &pos, "OK - clock set: ");
        mc_cli_fmt_utc(node->rtc_sec, resp, cap, &pos);
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "clock")) {
        mc_cli_fmt_utc(node->rtc_sec, resp, cap, &pos);
        return pos;
    }

    /* 5. stats / stats-core / stats-radio / stats-packets / log */
    if (mc_str_eq(cmd, cmd_len, "stats")) {
        mc_buf_puts(resp, cap, &pos, "rx=");
        mc_buf_put_u32(resp, cap, &pos, node->rx_count);
        mc_buf_puts(resp, cap, &pos, " tx=");
        mc_buf_put_u32(resp, cap, &pos, node->tx_count);
        mc_buf_puts(resp, cap, &pos, " fwd=");
        mc_buf_put_u32(resp, cap, &pos, node->fwd_count);
        mc_buf_puts(resp, cap, &pos, " dup=");
        mc_buf_put_u32(resp, cap, &pos, node->dup_drop_count);
        mc_buf_puts(resp, cap, &pos, " err=");
        mc_buf_put_u32(resp, cap, &pos, node->err_count);
        return pos;
    }
    if (serial && (mc_str_eq(cmd, cmd_len, "stats-core") || mc_str_starts(cmd, cmd_len, "stats-core ") != 0u)) {
        mc_buf_puts(resp, cap, &pos, "{\"battery_mv\":");
        mc_buf_put_u32(resp, cap, &pos, node->batt_mv);
        mc_buf_puts(resp, cap, &pos, ",\"uptime_secs\":");
        mc_buf_put_u32(resp, cap, &pos, mc_udiv32(node->uptime_ms, 1000u));
        mc_buf_puts(resp, cap, &pos, ",\"errors\":");
        mc_buf_put_u32(resp, cap, &pos, g_node_stats.err_events);
        mc_buf_puts(resp, cap, &pos, ",\"queue_len\":");
        {
            u32 *ql = (u32 *)mc_weak_ptr(&g_rptr_txq_len);
            mc_buf_put_u32(resp, cap, &pos, ql ? *ql : 0u);
        }
        mc_buf_putc(resp, cap, &pos, '}');
        return pos;
    }
    if (serial && (mc_str_eq(cmd, cmd_len, "stats-radio") || mc_str_starts(cmd, cmd_len, "stats-radio ") != 0u)) {
        static const char *const k_q2[4] = { ".00", ".25", ".50", ".75" };
        i32 snr_x4 = (i32)g_node_stats.last_snr_x4;
        mc_buf_puts(resp, cap, &pos, "{\"noise_floor\":");
        mc_buf_put_i32(resp, cap, &pos, (i32)mc_stats_measured_noise_floor());
        mc_buf_puts(resp, cap, &pos, ",\"last_rssi\":");
        mc_buf_put_i32(resp, cap, &pos, (i32)g_node_stats.last_rssi);
        mc_buf_puts(resp, cap, &pos, ",\"last_snr\":");
        if (snr_x4 < 0) {
            mc_buf_putc(resp, cap, &pos, '-');
            snr_x4 = -snr_x4;
        }
        mc_buf_put_u32(resp, cap, &pos, (u32)snr_x4 >> 2);
        mc_buf_puts(resp, cap, &pos, k_q2[(u32)snr_x4 & 3u]);
        mc_buf_puts(resp, cap, &pos, ",\"tx_air_secs\":");
        mc_buf_put_u32(resp, cap, &pos, g_node_stats.tx_air_secs);
        mc_buf_puts(resp, cap, &pos, ",\"rx_air_secs\":");
        mc_buf_put_u32(resp, cap, &pos, g_node_stats.rx_air_secs);
        mc_buf_putc(resp, cap, &pos, '}');
        return pos;
    }
    if (serial && (mc_str_eq(cmd, cmd_len, "stats-packets") || mc_str_starts(cmd, cmd_len, "stats-packets ") != 0u)) {
        u32 sent_flood  = g_node_stats.sent_flood;
        u32 sent_direct = g_node_stats.sent_direct;
        if (sent_flood == 0u && sent_direct == 0u && node->tx_count != 0u) {
            sent_flood = node->tx_count;
        }
        u32 recv_flood  = g_node_stats.recv_flood;
        u32 recv_direct = g_node_stats.recv_direct;
        if (recv_flood == 0u && recv_direct == 0u && node->rx_count != 0u) {
            recv_flood = node->rx_count;
        }
        mc_buf_puts(resp, cap, &pos, "{\"recv\":");
        mc_buf_put_u32(resp, cap, &pos, node->rx_count);
        mc_buf_puts(resp, cap, &pos, ",\"sent\":");
        mc_buf_put_u32(resp, cap, &pos, node->tx_count);
        mc_buf_puts(resp, cap, &pos, ",\"flood_tx\":");
        mc_buf_put_u32(resp, cap, &pos, sent_flood);
        mc_buf_puts(resp, cap, &pos, ",\"direct_tx\":");
        mc_buf_put_u32(resp, cap, &pos, sent_direct);
        mc_buf_puts(resp, cap, &pos, ",\"flood_rx\":");
        mc_buf_put_u32(resp, cap, &pos, recv_flood);
        mc_buf_puts(resp, cap, &pos, ",\"direct_rx\":");
        mc_buf_put_u32(resp, cap, &pos, recv_direct);
        mc_buf_puts(resp, cap, &pos, ",\"recv_errors\":");
        mc_buf_put_u32(resp, cap, &pos, node->err_count);
        mc_buf_puts(resp, cap, &pos, ",\"flood_expired\":");
        mc_buf_put_u32(resp, cap, &pos, g_node_stats.flood_expired);
        mc_buf_putc(resp, cap, &pos, '}');
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "log start")) {
        cp->logging = 1u;
        mc_buf_puts(resp, cap, &pos, "   logging on");
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "log stop")) {
        cp->logging = 0u;
        mc_buf_puts(resp, cap, &pos, "   logging off");
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "log erase")) {
        mc_buf_puts(resp, cap, &pos, "   log erased");
        return pos;
    }
    if (serial && mc_str_eq(cmd, cmd_len, "log")) {
        mc_buf_puts(resp, cap, &pos, "   EOF");
        return pos;
    }

    /* 6. neighbors / neighbors.clear / neighbor.remove / discover.neighbors */
    if (mc_str_eq(cmd, cmd_len, "neighbors")) {
        return fmt_neighbors(node, resp, cap);
    }
    /* Ommesh clients send an empty neighbor.remove argument. The CLI
     * trims trailing whitespace, so accept the exact bare command as an alias. */
    if (mc_str_eq(cmd, cmd_len, "neighbors.clear") ||
        mc_str_eq(cmd, cmd_len, "neighbor.remove")) {
        node->neighbor_count = 0u;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "neighbor.remove ")) != 0u) {
        return cmd_neighbor_remove(node, cmd + pfx, cmd_len - pfx, resp, cap);
    }
    if (mc_str_eq(cmd, cmd_len, "discover.neighbors")) {
        cp->discover_req = 1u;
        mc_buf_puts(resp, cap, &pos, "OK - Discover sent");
        return pos;
    }
    if (mc_str_starts(cmd, cmd_len, "discover.neighbors ") != 0u) {
        mc_buf_puts(resp, cap, &pos, "Err - discover.neighbors has no options");
        return pos;
    }

    /* 7. advert */
    if (mc_str_eq(cmd, cmd_len, "advert")) {
        node->flags |= 0x0100u;
        mc_buf_puts(resp, cap, &pos, "OK - Advert sent");
        return pos;
    }

    /* 8. Identity: get prv.key (serial-only!), set prv.key, get public.key */
    if (mc_str_eq(cmd, cmd_len, "get prv.key")) {
        if (!serial) {
            mc_buf_puts(resp, cap, &pos, "??: prv.key");
            return pos;
        }
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_put_hex(resp, cap, &pos, node->prv_key, MC_PRV_KEY_SIZE);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set prv.key ")) != 0u) {
        if (!serial) {
            mc_buf_puts(resp, cap, &pos, "Error: serial only");
            return pos;
        }
        const u8 *hex = cmd + pfx;
        u32 hlen = cmd_len - pfx;
        u8 new_prv[64], new_pub[32];
        bool ok = (hlen == 128u);
        for (u32 i = 0u; ok && i < 64u; i++) {
            i32 hi = mc_hex_nibble(hex[i * 2u]);
            i32 lo = mc_hex_nibble(hex[i * 2u + 1u]);
            if (hi < 0 || lo < 0) ok = false;
            else new_prv[i] = (u8)((hi << 4) | lo);
        }
        if (ok && validate_ed25519_prv(new_prv)) {
            mc_ed25519_derive_pub(new_prv, new_pub);
            memcpy(node->prv_key, new_prv, 64u);
            memcpy(node->pub_key, new_pub, 32u);
            cp->identity_dirty = 1u;
            mc_buf_puts(resp, cap, &pos, "OK, reboot to apply! New pubkey: ");
            mc_buf_put_hex(resp, cap, &pos, new_pub, 32u);
        } else {
            mc_buf_puts(resp, cap, &pos, "Error, bad key");
        }
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "get public.key")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_put_hex(resp, cap, &pos, node->pub_key, MC_PUB_KEY_SIZE);
        return pos;
    }

    /* 9. reboot / clkreboot */
    if (mc_str_eq(cmd, cmd_len, "reboot")) {
        node->flags |= 0x0200u;
        mc_buf_puts(resp, cap, &pos, "OK - rebooting (~10s offline)");
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "clkreboot")) {
        node->rtc_sec = 1715806200u;
        if (mc_timesync_note_set) mc_timesync_note_set(node, TIME_CLOCK_UNKNOWN);
        node->flags |= 0x0A00u;
        mc_buf_puts(resp, cap, &pos, "OK - rebooting (~10s offline)");
        return pos;
    }

    /* 10. mcep / mcep features (alias: mcrs) */
    if (mc_str_eq(cmd, cmd_len, "mcep features") || mc_str_eq(cmd, cmd_len, "get features")) {
        return mc_cli_format_mcep_features(node, resp, cap);
    }
    if (mc_str_eq(cmd, cmd_len, "mcep") || mc_str_eq(cmd, cmd_len, "mcrs")) {
        return mc_cli_format_mcep(node, resp, cap);
    }

    /* 11. allow.read.only, loop.detect, room, bootloader.ver, pwrmgt.*, buzzer */
    if (mc_str_eq(cmd, cmd_len, "get allow.read.only")) {
        mc_buf_puts(resp, cap, &pos, cp->allow_read_only ? "> on" : "> off");
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set allow.read.only ")) != 0u) {
        cp->allow_read_only = (mc_str_starts(cmd + pfx, cmd_len - pfx, "on") != 0u) ? 1u : 0u;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "get loop.detect")) {
        const char *m = (cp->loop_detect == 0u) ? "> off"
                      : (cp->loop_detect == 1u) ? "> minimal"
                      : (cp->loop_detect == 2u) ? "> moderate" : "> strict";
        mc_buf_puts(resp, cap, &pos, m);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set loop.detect ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = cmd_len - pfx;
        if (mc_str_eq(a, alen, "off"))           cp->loop_detect = 0u;
        else if (mc_str_eq(a, alen, "minimal"))  cp->loop_detect = 1u;
        else if (mc_str_eq(a, alen, "moderate")) cp->loop_detect = 2u;
        else if (mc_str_eq(a, alen, "strict"))   cp->loop_detect = 3u;
        else {
            mc_buf_puts(resp, cap, &pos, "Error, must be: off, minimal, moderate, or strict");
            return pos;
        }
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "get room")) {
        mc_buf_puts(resp, cap, &pos, cp->hosted_room ? "> on" : "> off");
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set room ")) != 0u) {
        cp->hosted_room = (mc_str_starts(cmd + pfx, cmd_len - pfx, "on") != 0u) ? 1u : 0u;
        mc_buf_puts(resp, cap, &pos, cp->hosted_room
                    ? "OK - room server on, reboot to apply"
                    : "OK - room server off, reboot to apply");
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "get bootloader.ver")) {
        const McBoardDesc *bd = mc_board_desc();
        mc_buf_puts(resp, cap, &pos,
                    (bd && bd->ota_stage_kind != OTA_STAGE_ESP_PART) ? "> unknown" : "Error: unsupported");
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "get pwrmgt.support")) {
        mc_buf_puts(resp, cap, &pos, "> unsupported");
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "get pwrmgt.source") || mc_str_eq(cmd, cmd_len, "get pwrmgt.bootmv")) {
        mc_buf_puts(resp, cap, &pos, "ERROR: Power management not supported");
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "get pwrmgt.bootreason")) {
        mc_buf_puts(resp, cap, &pos, "> Reset: Not available; Shutdown: Not available");
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "get buzzer")) {
        mc_buf_puts(resp, cap, &pos, "Error: unsupported");
        return pos;
    }
    if (mc_str_starts(cmd, cmd_len, "set buzzer ") != 0u) {
        mc_buf_puts(resp, cap, &pos, "Error: this board has no speaker");
        return pos;
    }

    /* 12-13. get/set guest.password */
    if (mc_str_eq(cmd, cmd_len, "get guest.password")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_puts(resp, cap, &pos, (const char *)node->guest_pass);
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "set guest.password")) {
        node->guest_pass[0] = 0u;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set guest.password ")) != 0u) {
        const u8 *pw = cmd + pfx;
        u32 n = cmd_len - pfx;
        if (n > 15u) n = 15u;
        if (mc_v119_pw_conflict(node, pw, n, 1u)) {
            mc_buf_puts(resp, cap, &pos, "Error, must differ from admin and ro passwords");
            return pos;
        }
        memcpy(node->guest_pass, pw, n);
        node->guest_pass[n] = 0u;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    /* 14-15. get/set owner.info (translates '|' <-> '\n') */
    if (mc_str_eq(cmd, cmd_len, "get owner.info")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        for (u32 i = 0u; i < 127u && g_rptr_owner_info[i] != 0u; i++) {
            u8 c = g_rptr_owner_info[i];
            mc_buf_putc(resp, cap, &pos, (c == '\n') ? '|' : c);
        }
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "set owner.info")) {
        g_rptr_owner_info[0] = 0u;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set owner.info ")) != 0u) {
        u32 n = cmd_len - pfx;
        if (n > 120u) n = 120u;
        for (u32 i = 0u; i < n; i++) {
            u8 c = cmd[pfx + i];
            g_rptr_owner_info[i] = (c == '|') ? '\n' : (c < 0x20u) ? ' ' : c;
        }
        g_rptr_owner_info[n] = 0u;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    /* 16-17. get/set seen.size (supports "default" -> 160) */
    if (mc_str_eq(cmd, cmd_len, "get seen.size")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        u32 ss = g_rptr_seen_size ? g_rptr_seen_size : (node->seen_size ? node->seen_size : RPTR_SEEN_MIN);
        mc_buf_put_u32(resp, cap, &pos, ss);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set seen.size ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = cmd_len - pfx;
        i32 ss = 0;
        if (mc_str_eq(a, alen, "default")) {
            ss = (i32)RPTR_SEEN_MIN;
        } else if (!parse_i32_prefix(a, alen, &ss) || ss < (i32)RPTR_SEEN_MIN || ss > (i32)RPTR_SEEN_MAX) {
            mc_buf_puts(resp, cap, &pos, "Error: range is 160-512");
            return pos;
        }
        g_rptr_seen_size = (u32)ss;
        node->seen_size  = (u16)ss;
        if (node->seen.count > (u32)ss) {
            node->seen.count = (u32)ss;
        }
        if (node->seen.head >= (u32)ss) {
            node->seen.head = mc_umod32(node->seen.head, (u32)ss);
        }
        mc_buf_puts(resp, cap, &pos, "OK - seen table size ");
        mc_buf_put_u32(resp, cap, &pos, (u32)ss);
        return pos;
    }

    /* 18-19. get/set flood.ttl */
    if (mc_str_eq(cmd, cmd_len, "get flood.ttl")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_put_u32(resp, cap, &pos, g_rptr_flood_ttl);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set flood.ttl ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = cmd_len - pfx;
        if (mc_str_eq(a, alen, "off")) {
            g_rptr_flood_ttl = 0u;
            node->flood_ttl  = 0u;
            mc_buf_puts(resp, cap, &pos, "OK - flood ttl off");
            return pos;
        }
        i32 ttl = 0;
        if (!parse_i32_prefix(a, alen, &ttl)) {
            mc_buf_puts(resp, cap, &pos, "Error: 0 (off) or 5-60 seconds");
            return pos;
        }
        if (ttl == 0) {
            g_rptr_flood_ttl = 0u;
            node->flood_ttl  = 0u;
            mc_buf_puts(resp, cap, &pos, "OK - flood ttl off");
            return pos;
        }
        if (ttl < 5 || ttl > 60) {
            mc_buf_puts(resp, cap, &pos, "Error: 0 (off) or 5-60 seconds");
            return pos;
        }
        g_rptr_flood_ttl = (u32)ttl;
        node->flood_ttl  = (u8)ttl;
        mc_buf_puts(resp, cap, &pos, "OK - flood ttl ");
        mc_buf_put_u32(resp, cap, &pos, (u32)ttl);
        mc_buf_putc(resp, cap, &pos, 's');
        return pos;
    }

    /* 20. get/set path.hash.mode */
    if (mc_str_eq(cmd, cmd_len, "get path.hash.mode")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_put_u32(resp, cap, &pos, (node->flags >> NODE_FLAG_HASH_MODE_SHIFT) & 3u);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set path.hash.mode ")) != 0u) {
        i32 hm = 0;
        if (!parse_i32_prefix(cmd + pfx, cmd_len - pfx, &hm) || hm < 0 || hm > 2) {
            mc_buf_puts(resp, cap, &pos, "Error, must be 0,1, or 2");
            return pos;
        }
        node->flags = (u16)((node->flags & ~NODE_FLAG_HASH_MODE_MASK) |
                            ((u32)hm << NODE_FLAG_HASH_MODE_SHIFT));
        g_rptr_hash_dirty = 1u;
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }

    /* 21. TimeSync / TimeServe CLI */
    if (mc_str_eq(cmd, cmd_len, "time sync")) {
        if (mc_timesync_build_req && mc_timesync_build_req(node, &g_rptr_ts_tx_pkt)) {
            g_rptr_ts_tx_ready = 1u;
            mc_buf_puts(resp, cap, &pos, "OK - asking gateway");
        } else {
            mc_buf_puts(resp, cap, &pos, "Error: no gateway heard yet");
        }
        return pos;
    }
    {
        u32 (*ts_cli)(NodeState *, const u8 *, u32, u8 *, u32) =
            (u32 (*)(NodeState *, const u8 *, u32, u8 *, u32))mc_weak_ptr((void *)mc_timeserve_cli);
        if (ts_cli) {
            if ((r = ts_cli(node, cmd, cmd_len, resp, cap)) != 0u) return r;
        }
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "time ")) != 0u) {
        i32 secs_i = 0;
        /* V-B-011/F-REPCLI-008: a negative value must not wrap into a huge u32 RTC. */
        if (!parse_i32_prefix(cmd + pfx, cmd_len - pfx, &secs_i) || secs_i < 0) {
            mc_buf_puts(resp, cap, &pos, "(ERR: clock cannot go backwards)");
            return pos;
        }
        u32 secs = (u32)secs_i;
        if (secs <= node->rtc_sec && !(serial && secs > 1715806200u)) {
            mc_buf_puts(resp, cap, &pos, "(ERR: clock cannot go backwards)");
            return pos;
        }
        if (!serial && !mc_cli_ts_plausible(node, secs)) {  /* same limit as "clock sync" */
            mc_buf_puts(resp, cap, &pos, "ERR: time out of range");
            return pos;
        }
        node->rtc_sec = secs;
        node->flags  |= MC_RPTR_CLOCK_DIRTY;
        if (mc_timesync_note_set) mc_timesync_note_set(node, TIME_CLOCK_APPROX);
        mc_buf_puts(resp, cap, &pos, "OK - clock set: ");
        mc_cli_fmt_utc(secs, resp, cap, &pos);
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "get time.sync")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        u32 m = mc_timesync_get_mode ? mc_timesync_get_mode() : TIME_MODE_LISTEN;
        mc_buf_puts(resp, cap, &pos,
                    (m == TIME_MODE_OFF)  ? "off"
                  : (m == TIME_MODE_AUTO) ? "auto" : "listen");
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set time.sync ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = cmd_len - pfx;
        u32 m;
        if (mc_str_eq(a, alen, "off") || mc_str_eq(a, alen, "0"))         m = TIME_MODE_OFF;
        else if (mc_str_eq(a, alen, "listen") || mc_str_eq(a, alen, "1")) m = TIME_MODE_LISTEN;
        else if (mc_str_eq(a, alen, "auto") || mc_str_eq(a, alen, "2"))   m = TIME_MODE_AUTO;
        else {
            mc_buf_puts(resp, cap, &pos, "Error: off, listen or auto");
            return pos;
        }
        if (mc_timesync_set_mode) mc_timesync_set_mode(m);
        mc_buf_puts(resp, cap, &pos, "OK");
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "get time.status")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        u32 st = mc_timesync_get_clock_state ? mc_timesync_get_clock_state() : TIME_CLOCK_UNKNOWN;
        mc_buf_puts(resp, cap, &pos,
                    (st == TIME_CLOCK_TRUSTED) ? "trusted "
                  : (st == TIME_CLOCK_APPROX)  ? "approximate " : "unknown ");
        mc_buf_put_u32(resp, cap, &pos, node->rtc_sec);
        return pos;
    }

    /* 22. get/set screen, screen.timeout, screen.home */
    if (mc_str_eq(cmd, cmd_len, "get screen.timeout")) {
        mc_cli_prefs_ensure_init();
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_put_u32(resp, cap, &pos,
                       g_cli_prefs.screen_timeout_s ? g_cli_prefs.screen_timeout_s : UI_SCREEN_TIMEOUT_DEFAULT_S);
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set screen.timeout ")) != 0u) {
        mc_cli_prefs_ensure_init();
        u32 sec = 0u;
        if (mc_cli_parse_u32(cmd + pfx, cmd_len - pfx, &sec) &&
            sec >= UI_SCREEN_TIMEOUT_MIN_S && sec <= UI_SCREEN_TIMEOUT_MAX_S) {
            g_cli_prefs.screen_timeout_s = (u16)sec;
            g_cli_prefs.prefs_dirty      = 1u;
            g_rptr_screen_dirty          = 1u;
            mc_buf_puts(resp, cap, &pos, "OK");
        } else {
            mc_buf_puts(resp, cap, &pos, "Err - 5..300");
        }
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "get screen.home")) {
        mc_cli_prefs_ensure_init();
        u8 hp = (g_cli_prefs.screen_home <= 5u) ? g_cli_prefs.screen_home : 0u;
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_put_u32(resp, cap, &pos, hp);
        mc_buf_puts(resp, cap, &pos, " (");
        mc_buf_puts(resp, cap, &pos, mc_cli_screen_home_name(hp, 0u));
        mc_buf_putc(resp, cap, &pos, ')');
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set screen.home ")) != 0u) {
        mc_cli_prefs_ensure_init();
        u8 hp = 0u;
        if (mc_cli_parse_screen_home(cmd + pfx, cmd_len - pfx, 0u, &hp)) {
            g_cli_prefs.screen_home = hp;
            g_cli_prefs.prefs_dirty = 1u;
            g_rptr_screen_dirty     = 1u;
            mc_buf_puts(resp, cap, &pos, "OK");
        } else {
            mc_buf_puts(resp, cap, &pos, "Err - 0..5 or home|nodes|stats|radio|power|archive");
        }
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "get screen")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        mc_buf_puts(resp, cap, &pos,
                    (g_rptr_screen_mode == 1u) ? "manual"
                  : (g_rptr_screen_mode == 2u) ? "off" : "auto");
        return pos;
    }
    if ((pfx = mc_str_starts(cmd, cmd_len, "set screen ")) != 0u) {
        const u8 *a = cmd + pfx;
        u32 alen = cmd_len - pfx;
        if (alen > 0u) {
            i32 mode = -1;
            if (a[0] == 'a' || a[0] == '1') mode = 0;
            else if (a[0] == 'm')           mode = 1;
            else if (a[0] == '0')           mode = 2;
            else if (a[0] == 'o' && alen >= 2u) {
                if (a[1] == 'n')      mode = 0;
                else if (a[1] == 'f') mode = 2;
            }
            if (mode >= 0) {
                g_rptr_screen_mode  = (u8)mode;
                g_rptr_screen_dirty = 1u;
                mc_buf_puts(resp, cap, &pos, "OK");
                return pos;
            }
        }
    }

    /* 23. Sensors & GPS extended CLI */
    if (mc_str_eq(cmd, cmd_len, "sensor scan")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        u32 (*scan_fn)(u8 *, u32) = (u32 (*)(u8 *, u32))mc_weak_ptr((void *)hal_sensors_format_scan);
        if (scan_fn) {
            u32 n = scan_fn(resp + pos, cap - pos);
            if (n != 0u) return pos + n;
            mc_buf_puts(resp, cap, &pos, "no i2c sensors");
        } else {
            mc_buf_puts(resp, cap, &pos, "sensors unavailable");
        }
        return pos;
    }
    if (mc_str_eq(cmd, cmd_len, "sensors") ||
        mc_str_eq(cmd, cmd_len, "telemetry")) {
        mc_buf_puts(resp, cap, &pos, "> ");
        if (hal_sensors_format_readings) {
            u32 n = hal_sensors_format_readings(node, resp + pos, cap - pos);
            if (n != 0u) return pos + n;
        }
        mc_buf_puts(resp, cap, &pos, "batt=");
        mc_buf_put_u32(resp, cap, &pos, node->batt_mv);
        mc_buf_puts(resp, cap, &pos, "mV");
        return pos;
    }
    if ((r = mc_cli_sensor_ext(node, cmd, cmd_len, resp, cap)) != 0u) return r;
    if ((r = mc_cli_gps_ext(node, 0u, cmd, cmd_len, resp, cap)) != 0u) return r;

    /* 24. Fallback to v1.19 + cli_ext + powersave */
    if ((r = mc_v119_cli_ext(node, cmd, cmd_len, resp, cap)) != 0u) return r;

    mc_buf_puts(resp, cap, &pos, "Unknown command");
    return pos;
}

static void mark_cli_dirty_if_mutated(const u8 *cmd, u32 cmd_len, const u8 *resp, u32 rlen) {
    if (rlen == 0u) return;
    /* Ignore errors / unknown commands */
    if (mc_str_starts(resp, rlen, "Err") || mc_str_starts(resp, rlen, "err") ||
        mc_str_starts(resp, rlen, "ERR") || mc_str_starts(resp, rlen, "??") ||
        mc_str_starts(resp, rlen, "Unknown") || mc_str_starts(resp, rlen, "not found")) {
        return;
    }
    if (mc_str_starts(cmd, cmd_len, "set prv.key ")) {
        return; /* handled by identity_dirty */
    }
#if MC_HAS_CPU_FREQ
    if (mc_str_starts(cmd, cmd_len, "set cpu.freq ")) return; /* never write a clock override to flash */
#endif
    if (mc_str_starts(cmd, cmd_len, "set ") ||
        mc_str_starts(cmd, cmd_len, "password ") ||
        mc_str_starts(cmd, cmd_len, "gps ") ||
        mc_str_starts(cmd, cmd_len, "sensor add ") ||
        mc_str_starts(cmd, cmd_len, "sensor del ")) {
        g_cli_prefs.prefs_dirty = 1u;
    }
}

u32 mc_repeater_cli(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap) {
    /* Interactive `region load` preserves leading indentation & accepts blank line */
    if (node) mc_cli_region_load_tick(node->uptime_ms);
    if (mc_cli_region_is_loading()) {
        return mc_cli_region_load_line(cmd, cmd_len, resp, resp_cap);
    }
    while (cmd_len > 0u && cmd[0] == ' ') { cmd++; cmd_len--; }
    if (cmd_len >= 5u && cmd[2] == '|' && resp_cap >= 3u) {
        resp[0] = cmd[0];
        resp[1] = cmd[1];
        resp[2] = '|';
        const u8 *sub = cmd + 3u;
        u32 sub_len = cmd_len - 3u;
        while (sub_len > 0u && sub[0] == ' ') { sub++; sub_len--; }
        u32 n = repeater_cli_inner(node, sub, sub_len, resp + 3u, resp_cap - 3u);
        mark_cli_dirty_if_mutated(sub, sub_len, resp + 3u, n);
        return n ? (n + 3u) : 0u;
    }
    u32 n = repeater_cli_inner(node, cmd, cmd_len, resp, resp_cap);
    mark_cli_dirty_if_mutated(cmd, cmd_len, resp, n);
    return n;
}
