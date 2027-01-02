/* ============================================================================
 * MeshCore Freestanding C — Companion Binary Protocol v14 Command Dispatcher
 * Replaces arch/{arm,rv32,xtensa}/core/companion/comp_frame.inc.
 * ============================================================================ */
#include "mc_comp.h"
#include "mc_board.h"
#include "mc_alerts.h"

u8 g_comp_cli_non_serial;
extern u32  app_companion_begin_reset(void) __attribute__((weak));
extern u32  hal_sensors_format_scan(u8 *out, u32 cap) __attribute__((weak));
extern u32  mc_wifi_rt_cli(const u8 *cmd, u32 cmd_len, u32 now_ms, u8 *out, u32 out_cap) __attribute__((weak));
extern void hal_ble_diag(u32 out4[4]) __attribute__((weak));
extern u32  app_ble_format_status(u8 *out, u32 cap) __attribute__((weak));
extern i32  hal_read_temp_dC(void) __attribute__((weak));
extern u32  g_fem_lna_en __attribute__((weak));
extern void hal_radio_fem_mode(u32 mode) __attribute__((weak));

static u32 comp_radio_max_freq_khz(const NodeState *node) {
    const McBoardDesc *bd = mc_board_desc();
    if (bd && (!node || node->board_id == 0u || node->board_id == bd->board_id)) {
        return (bd->radio_chip == RADIO_CHIP_LR2021) ? 2500000u : 960000u;
    }
    if (node && node->board_id != 0u) {
        return (node->board_id == BOARD_XIAO_C6) ? 2500000u : 960000u;
    }
#if defined(ARCH_RV32)
    return 2500000u;
#else
    return 960000u;
#endif
}

static bool comp_board_has_fem_rxgain(const NodeState *node) {
    if (!node) return false;
    const McBoardDesc *bd = mc_board_desc();
    if (bd && (node->board_id == 0u || node->board_id == bd->board_id)) {
        if ((bd->hw_caps & HW_CAP_FEM_LNA) == 0u) return false;
        if (bd->board_id == BOARD_T096 || bd->board_id == BOARD_HELTEC_V4_R8) return true;
        u32 *fk = (u32 *)mc_weak_ptr((void *)&g_fem_kind);
        return fk ? (*fk != 0u) : true;
    }
    if (node->board_id == BOARD_T096 || node->board_id == BOARD_HELTEC_V4_R8) return true;
    if (node->board_id == BOARD_HELTEC_V4) {
        u32 *fk = (u32 *)mc_weak_ptr((void *)&g_fem_kind);
        return fk ? (*fk != 0u) : true;
    }
    return false;
}

static u32 comp_call_wifi_rt_cli(const u8 *cmd, u32 cmd_len, u32 now_ms, u8 *out, u32 cap) {
    u32 (*wcli)(const u8 *, u32, u32, u8 *, u32) =
        (u32 (*)(const u8 *, u32, u32, u8 *, u32))mc_weak_ptr((void *)mc_wifi_rt_cli);
    return wcli ? wcli(cmd, cmd_len, now_ms, out, cap) : 0u;
}

static const char k_cmp_build[] = OMMESH_COMP_BUILD;
static const char k_cmp_fw[]    = OMMESH_FW_VER_RS;
/* Shared by the single active iterator, just like g_comp_contact_max_ts. */
static u32 s_contact_sync_limit;

static const char *comp_mfr_str(void) {
    const McBoardDesc *bd = mc_board_desc();
    return (bd && bd->mfr_ptr) ? bd->mfr_ptr : "ommesh-fw";
}

static void put_cstr(CompWriter *w, const char *s) {
    while (*s) cmp_put8(w, (u8)*s++);
}

static void put_u32_dec(CompWriter *w, u32 v) {
    mc_buf_put_u32(w->buf, w->cap, &w->pos, v);
}

static u32 wrap_frame(u8 *out_frame, u32 body_len) {
    out_frame[0] = COMP_FRAME_OUT;
    out_frame[1] = (u8)(body_len & 0xFFu);
    out_frame[2] = (u8)((body_len >> 8) & 0xFFu);
    return body_len + 3u;
}

static u32 finish_ok(u8 *out_frame, CompWriter *w) {
    cmp_put8(w, RESP_CODE_OK);
    return wrap_frame(out_frame, w->pos);
}

static u32 finish_err(u8 *out_frame, CompWriter *w, u8 code) {
    cmp_put8(w, RESP_CODE_ERR);
    cmp_put8(w, code);
    return wrap_frame(out_frame, w->pos);
}

static inline u32 cmp_txq_full(void) {
    if (mc_comp_txq_non_ack_full(&g_comp_txq)) {
        mc_stats_note_err_event();
        return 1u;
    }
    return 0u;
}

/* Estimate total ACK timeout including pending TX queue & duty-cycle wait (#33) */
static u32 cmp_est_tx_timeout_ms(const NodeState *node, const Packet *pkt) {
    return mc_comp_txq_est_timeout_ms(&g_comp_txq, node, pkt);
}

static void emit_contact_record(CompWriter *w, const CompContact *c) {
    cmp_put8(w, RESP_CODE_CONTACT);
    cmp_put_bytes(w, c->pub_key, 32u);
    cmp_put8(w, c->type);
    cmp_put8(w, c->flags);
    cmp_put8(w, c->out_path_len);
    cmp_put_bytes(w, c->out_path, 64u);
    cmp_put_bytes(w, c->name, 32u);
    cmp_put32(w, c->last_advert_ts);
    cmp_put32(w, (u32)c->out_lat);
    cmp_put32(w, (u32)c->out_lon);
    cmp_put32(w, c->lastmod);
}

static u32 handle_anon_common(NodeState *node, const u8 *in, u32 plen,
                              u8 *out_frame, CompWriter *w, int is_login) {
    u8 peer_pub[32], secret32[32], plain[168];
    CompContact *slot = 0;
    if (!cmp_lookup_peer_slot(node, in + 1u, 32u, peer_pub, 0, &slot)) {
        if (is_login) return finish_err(out_frame, w, ERR_CODE_NOT_FOUND);
        memcpy(peer_pub, in + 1u, 32u);
        slot = 0;
    }
    if (cmp_txq_full()) return finish_err(out_frame, w, ERR_CODE_TABLE_FULL);
    if (!mc_ed25519_key_exchange(node->prv_key, peer_pub, secret32)) {
        return finish_err(out_frame, w, ERR_CODE_TABLE_FULL);
    }

    u32 ts = cmp_unique_ts(node);
    mc_wr_le32(plain, ts);
    u32 extra_len = plen - 33u;
    u32 n = 0;
    while (n < extra_len) {
        u8 b = in[33u + n];
        if (is_login && b == 0u) break;
        plain[4u + n] = b;
        n++;
    }
    u32 plain_len = 4u + n;

    memset(&g_comp_tx_pkt, 0, 12u);
    g_comp_tx_pkt.header = (u8)(MC_PT_ANON_REQ << 2);
    g_comp_tx_pkt.payload[0] = peer_pub[0];
    memcpy(g_comp_tx_pkt.payload + 1u, node->pub_key, 32u);
    u32 elen = mc_encrypt_then_mac(secret32, g_comp_tx_pkt.payload + 33u, plain, plain_len);
    g_comp_tx_pkt.payload_len = (u16)(elen + 33u);

    u32 sent_flag;
    if (!slot && !is_login) {
        g_comp_tx_pkt.header = (u8)((MC_PT_ANON_REQ << 2) | MC_ROUTE_DIRECT);
        g_comp_tx_pkt.path_len = 0u;
        cmp_mark_own_pkt(node, &g_comp_tx_pkt);
        node->flags |= NODE_FLAG_TX_PENDING;
        sent_flag = 0u;
    } else {
        sent_flag = cmp_route_to_contact(node, &g_comp_tx_pkt, slot);
    }

    cmp_clear_pending_reqs();
    u32 tag;
    if (is_login) {
        tag = mc_rd_le32(peer_pub);
        g_comp_pending_login = tag;
    } else {
        tag = ts;
        g_comp_pending_req = tag;
    }
    cmp_put8(w, RESP_CODE_SENT);
    cmp_put8(w, (u8)sent_flag);
    cmp_put32(w, tag);
    cmp_put32(w, cmp_est_tx_timeout_ms(node, &g_comp_tx_pkt));
    return wrap_frame(out_frame, w->pos);
}

static u32 handle_sreq_common(NodeState *node, const u8 *in, u32 plen,
                              const u8 *pub_in, u32 kind,
                              u8 *out_frame, CompWriter *w) {
    u8 peer_pub[32], secret32[32], plain[172];
    CompContact *slot = 0;
    if (!cmp_lookup_peer_slot(node, pub_in, 32u, peer_pub, 0, &slot)) {
        return finish_err(out_frame, w, ERR_CODE_NOT_FOUND);
    }
    if (cmp_txq_full()) return finish_err(out_frame, w, ERR_CODE_TABLE_FULL);
    if (!mc_ed25519_key_exchange(node->prv_key, peer_pub, secret32)) {
        return finish_err(out_frame, w, ERR_CODE_TABLE_FULL);
    }

    u32 ts = cmp_unique_ts(node);
    mc_wr_le32(plain, ts);
    u32 plain_len;
    if (kind == 1u) {
        plain[4] = REQ_TYPE_GET_STATUS;
        mc_wr_le32(plain + 5u, ts ^ 0xA5u);
        plain_len = 9u;
    } else if (kind == 2u) {
        plain[4] = REQ_TYPE_GET_TELEMETRY;
        memset(plain + 5u, 0, 4u);
        mc_wr_le32(plain + 9u, ts ^ 0x3Cu);
        plain_len = 13u;
    } else if (kind == 3u) {
        u32 dlen = plen - 33u;
        memcpy(plain + 4u, in + 33u, dlen);
        plain_len = 4u + dlen;
    } else {
        plain[4] = REQ_TYPE_GET_TELEMETRY;
        plain[5] = 0xFEu;
        plain[6] = 0u; plain[7] = 0u; plain[8] = 0u;
        mc_wr_le32(plain + 9u, ts ^ 0x5Au);
        plain_len = 13u;
    }

    memset(&g_comp_tx_pkt, 0, 12u);
    g_comp_tx_pkt.header = (u8)(MC_PT_REQ << 2);
    g_comp_tx_pkt.payload[0] = peer_pub[0];
    g_comp_tx_pkt.payload[1] = node->pub_key[0];
    u32 elen = mc_encrypt_then_mac(secret32, g_comp_tx_pkt.payload + 2u, plain, plain_len);
    g_comp_tx_pkt.payload_len = (u16)(elen + 2u);

    u32 sent_flag = cmp_route_to_contact(node, &g_comp_tx_pkt, (kind == 4u) ? 0 : slot);

    cmp_clear_pending_reqs();
    if (kind == 1u)      g_comp_pending_status = mc_rd_le32(peer_pub);
    else if (kind == 2u) g_comp_pending_telem  = ts;
    else if (kind == 3u) g_comp_pending_req    = ts;
    else                 g_comp_pending_disc   = ts;

    cmp_put8(w, RESP_CODE_SENT);
    cmp_put8(w, (u8)sent_flag);
    cmp_put32(w, ts);
    cmp_put32(w, cmp_est_tx_timeout_ms(node, &g_comp_tx_pkt));
    return wrap_frame(out_frame, w->pos);
}

u32 mc_companion_exec_cli(NodeState *node, const u8 *cmd, u32 cmd_len,
                          u8 *out_reply, u32 out_cap, u32 is_remote) {
    if (!out_reply || out_cap == 0u) return 0u;
    CompWriter cw = { out_reply, 0u, out_cap };
    CompWriter *w = &cw;

    const u8 *s = cmd;
    u32 n = cmd_len;
    while (n > 0u && *s == ' ') { s++; n--; }
    while (n > 0u && (s[n - 1u] == 0u || s[n - 1u] == '\r' || s[n - 1u] == '\n' || s[n - 1u] == ' ')) {
        n--;
    }
    if (n == 0u) { put_cstr(w, "OK"); return w->pos; }

    /* Companion CLI prefix protocol: if len > 4 && cmd[2] == '|', echo cmd[0..3] & strip */
    if (n > 4u && s[2] == '|') {
        cmp_put8(w, s[0]);
        cmp_put8(w, s[1]);
        cmp_put8(w, '|');
        s += 3u;
        n -= 3u;
        while (n > 0u && *s == ' ') { s++; n--; }
        if (n == 0u) { put_cstr(w, "OK"); return w->pos; }
    }

    u8 prev_non_serial = g_comp_cli_non_serial;
    if (is_remote != 0u) g_comp_cli_non_serial = 1u;

    u32 pfx;
    u32 r;
    mc_cli_prefs_ensure_init();
    if (mc_str_eq(s, n, "ver")) {
        put_cstr(w, k_cmp_fw);
    } else if (mc_str_eq(s, n, "board")) {
        put_cstr(w, mc_cli_board_name(node->board_id, comp_mfr_str()));
    } else if (mc_str_eq(s, n, "mcep") || mc_str_eq(s, n, "mcrs")) {
        w->pos += mc_cli_format_mcep(node, w->buf + w->pos, w->cap - w->pos);
    } else if (mc_str_eq(s, n, "mcep features") || mc_str_eq(s, n, "get features")) {
        w->pos += mc_cli_format_mcep_features(node, w->buf + w->pos, w->cap - w->pos);
    } else if (mc_str_eq(s, n, "sensor scan")) {
        u32 (*scan_fn)(u8 *, u32) = (u32 (*)(u8 *, u32))mc_weak_ptr((void *)hal_sensors_format_scan);
        if (scan_fn && w->pos + 2u < w->cap) {
            put_cstr(w, "> ");
            u32 sl = scan_fn(w->buf + w->pos, w->cap - w->pos);
            if (sl != 0u) w->pos += sl;
            else put_cstr(w, "no i2c sensors");
        } else {
            put_cstr(w, "> sensors unavailable");
        }
    } else if (mc_str_eq(s, n, "log")) {
        put_cstr(w, "> log unavailable");
    } else if ((pfx = mc_str_starts(s, n, "set name ")) != 0u) {
        const u8 *name = s + pfx;
        u32 len = n - pfx;
        if (!mc_cli_is_valid_name(name, len)) {
            put_cstr(w, "Error, bad chars");
            goto cli_done;
        }
        if (len > 31u) len = 31u;
        if (memcmp(node->node_name, name, len) != 0 || node->node_name[len] != 0u) {
            memcpy(node->node_name, name, len);
            node->node_name[len] = 0u;
            g_comp_name_dirty = 1u;
            g_cli_prefs.prefs_dirty = 1u;
        }
        put_cstr(w, "OK");
        goto cli_done;
    } else if (mc_str_eq(s, n, "prefs save")) {
        PowerSaveState *ps = (PowerSaveState *)mc_weak_ptr(&g_ps_state);
        u32 ps_dirty = (ps && ps->prefs_dirty != 0u) ? 1u : 0u;
#ifdef MC_ALERT_FEATURE
        u32 alert_dirty = mc_alert_store_is_pending();
#else
        u32 alert_dirty = 0u;
#endif
        if (g_cli_prefs.prefs_dirty || g_comp_gps_dirty ||
            g_comp_contacts_dirty || g_comp_channels_dirty || ps_dirty || alert_dirty) {
            g_comp_explicit_save_req = 1u;
            put_cstr(w, "OK - save requested");
        } else {
            put_cstr(w, "> clean");
        }
    } else if (mc_str_eq(s, n, "get prefs.status")) {
        PowerSaveState *ps = (PowerSaveState *)mc_weak_ptr(&g_ps_state);
        u32 ps_dirty = (ps && ps->prefs_dirty != 0u) ? 1u : 0u;
#ifdef MC_ALERT_FEATURE
        u32 alert_dirty = mc_alert_store_is_pending();
#else
        u32 alert_dirty = 0u;
#endif
        put_cstr(w, (g_cli_prefs.prefs_dirty || g_comp_gps_dirty ||
                    g_comp_contacts_dirty || g_comp_channels_dirty || ps_dirty || alert_dirty) ? "> pending" : "> clean");
    } else if (mc_str_eq(s, n, "get rtpath")) {
        put_cstr(w, g_cli_prefs.rtpath ? "> on" : "> off");
    } else if ((pfx = mc_str_starts(s, n, "set rtpath ")) != 0u) {
        g_cli_prefs.rtpath = (mc_str_starts(s + pfx, n - pfx, "on") != 0u) ? 1u : 0u;
        put_cstr(w, "OK");
    } else if ((pfx = mc_str_starts(s, n, "set pin ")) != 0u) {
        u32 pin = 0u;
        if (mc_cli_parse_u32(s + pfx, n - pfx, &pin) &&
            (pin == 0u || (pin >= 100000u && pin <= 999999u))) {
            g_cli_prefs.ble_pin = pin;
            g_comp_ble_pin      = pin;
            g_comp_pin_dirty    = 1u;
            g_cli_prefs.prefs_dirty = 1u;
            put_cstr(w, "> pin is now ");
            u32 hi = 0u, lo = 0u;
            hi = mc_udivmod32(pin, 1000u, &lo);
            u32 p2 = 0u;
            u8 d6[6];
            mc_buf_put_3dig(d6, 6u, &p2, hi);
            mc_buf_put_3dig(d6, 6u, &p2, lo);
            for (u32 k = 0u; k < 6u; k++) cmp_put8(w, d6[k]);
        } else {
            put_cstr(w, "Error, the PIN is 0 or 6 digits");
        }
    } else if (mc_str_eq(s, n, "get flood.guard")) {
        put_cstr(w, g_comp_fg_en ? "> on" : "> off");
    } else if ((pfx = mc_str_starts(s, n, "set flood.guard ")) != 0u) {
        const u8 *v = s + pfx;
        u32 vn = n - pfx;
        u8 en = 0u;
        if (vn >= 1u && v[0] == '1') en = 1u;
        else if (vn >= 2u && v[0] == 'o' && v[1] == 'n') en = 1u;
        g_comp_fg_en = en;
        put_cstr(w, "OK");
    } else if (mc_str_eq(s, n, "time sync")) {
        u32 (*ts_req)(const NodeState *, Packet *) =
            (u32 (*)(const NodeState *, Packet *))mc_weak_ptr((void *)mc_timesync_build_req);
        if (cmp_txq_full()) {
            put_cstr(w, "Error: queue full");
        } else if (ts_req && ts_req(node, &g_comp_tx_pkt)) {
            cmp_mark_own_pkt(node, &g_comp_tx_pkt);
            node->flags |= NODE_FLAG_TX_PENDING;
            put_cstr(w, "OK - asking gateway");
        } else {
            put_cstr(w, "Error: no gateway heard yet");
        }
    } else if (mc_str_eq(s, n, "get time.sync")) {
        u32 (*ts_get)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_timesync_get_mode);
        u32 m = ts_get ? ts_get() : TIME_MODE_LISTEN;
        put_cstr(w, "> ");
        if (m == TIME_MODE_OFF) put_cstr(w, "off");
        else if (m == TIME_MODE_AUTO) put_cstr(w, "auto");
        else put_cstr(w, "listen");
    } else if ((pfx = mc_str_starts(s, n, "set time.sync ")) != 0u) {
        const u8 *v = s + pfx;
        u32 vn = n - pfx;
        u32 m = TIME_MODE_LISTEN;
        if (vn >= 1u && (v[0] == '0' || (vn >= 2u && v[0] == 'o' && v[1] == 'f'))) m = TIME_MODE_OFF;
        else if (vn >= 1u && (v[0] == '2' || v[0] == 'a')) m = TIME_MODE_AUTO;
        void (*ts_set)(u32) = (void (*)(u32))mc_weak_ptr((void *)mc_timesync_set_mode);
        if (ts_set) ts_set(m);
        put_cstr(w, "OK");
    } else if (mc_str_eq(s, n, "get time.status")) {
        u32 (*ts_st)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_timesync_get_clock_state);
        u32 st = ts_st ? ts_st() : TIME_CLOCK_UNKNOWN;
        put_cstr(w, "> ");
        if (st == TIME_CLOCK_TRUSTED) put_cstr(w, "trusted ");
        else if (st == TIME_CLOCK_APPROX) put_cstr(w, "approximate ");
        else put_cstr(w, "unknown ");
        cmp_put_dec_u32(w, node->rtc_sec);
    } else if (mc_str_eq(s, n, "get ui.show_clock")) {
        put_cstr(w, "> ");
        cmp_put8(w, (u8)('0' + (g_comp_ui_show_clock ? 1u : 0u)));
    } else if ((pfx = mc_str_starts(s, n, "set ui.show_clock ")) != 0u) {
        u8 v = (n > pfx && s[pfx] != '0') ? 1u : 0u;
        g_comp_ui_show_clock = v;
        g_comp_ts_dirty  = 1u;
        g_comp_gps_dirty = 1u;
        put_cstr(w, "> now ");
        cmp_put8(w, (u8)('0' + v));
    } else if (mc_str_eq(s, n, "get screen.timeout")) {
        mc_cli_prefs_ensure_init();
        put_cstr(w, "> ");
        put_u32_dec(w, g_cli_prefs.screen_timeout_s ? g_cli_prefs.screen_timeout_s : UI_SCREEN_TIMEOUT_DEFAULT_S);
    } else if ((pfx = mc_str_starts(s, n, "set screen.timeout ")) != 0u) {
        mc_cli_prefs_ensure_init();
        u32 sec = 0u;
        if (mc_cli_parse_u32(s + pfx, n - pfx, &sec) &&
            sec >= UI_SCREEN_TIMEOUT_MIN_S && sec <= UI_SCREEN_TIMEOUT_MAX_S) {
            g_cli_prefs.screen_timeout_s = (u16)sec;
            g_comp_screen_dirty          = 1u;
            g_comp_gps_dirty             = 1u;
            put_cstr(w, "OK");
        } else {
            put_cstr(w, "Error, must be 5..300");
        }
    } else if (mc_str_eq(s, n, "get screen.home")) {
        mc_cli_prefs_ensure_init();
        u8 hp = (g_cli_prefs.screen_home <= 6u) ? g_cli_prefs.screen_home : 0u;
        put_cstr(w, "> ");
        put_u32_dec(w, hp);
        put_cstr(w, " (");
        put_cstr(w, mc_cli_screen_home_name(hp, 1u));
        cmp_put8(w, ')');
    } else if ((pfx = mc_str_starts(s, n, "set screen.home ")) != 0u) {
        mc_cli_prefs_ensure_init();
        u8 hp = 0u;
        if (mc_cli_parse_screen_home(s + pfx, n - pfx, 1u, &hp)) {
            g_cli_prefs.screen_home = hp;
            g_comp_screen_dirty     = 1u;
            g_comp_gps_dirty        = 1u;
            put_cstr(w, "OK");
        } else {
            put_cstr(w, "Error, use 0..6 or home|msgs|nodes|radio|gps|ota|advert");
        }
    } else if (mc_str_eq(s, n, "get screen")) {
        put_cstr(w, "> ");
        if (g_comp_screen_mode == 1u) put_cstr(w, "manual");
        else if (g_comp_screen_mode == 2u) put_cstr(w, "off");
        else put_cstr(w, "auto");
    } else if ((pfx = mc_str_starts(s, n, "set screen ")) != 0u) {
        const u8 *v = s + pfx;
        u32 vn = n - pfx;
        u8 m = 0xFFu;
        if (vn >= 1u) {
            if (v[0] == 'a' || v[0] == '1') m = 0u;
            else if (v[0] == 'm') m = 1u;
            else if (v[0] == '0') m = 2u;
            else if (v[0] == 'o') m = (vn >= 2u && v[1] == 'n') ? 0u : 2u;
        }
        if (m != 0xFFu) {
            g_comp_screen_mode  = m;
            g_comp_screen_dirty = 1u;
            g_comp_gps_dirty    = 1u;
            put_cstr(w, "OK");
        } else {
            put_cstr(w, "Error, must be auto, manual, or off");
        }
    } else if (mc_str_eq(s, n, "get path.hash.mode")) {
        put_cstr(w, "> ");
        cmp_put8(w, (u8)('0' + g_comp_hash_mode));
    } else if ((pfx = mc_str_starts(s, n, "set path.hash.mode ")) != 0u) {
        if (n == 20u && s[pfx] >= '0' && s[pfx] <= '2') {
            u8 hm = (u8)(s[pfx] - '0');
            g_comp_hash_mode = hm;
            node->flags = (u16)((node->flags & ~NODE_FLAG_HASH_MODE_MASK) |
                                ((u16)hm << NODE_FLAG_HASH_MODE_SHIFT));
            put_cstr(w, "OK");
        } else {
            put_cstr(w, "Error, must be 0,1, or 2");
        }
#ifdef MC_ALERT_FEATURE
    } else if (w->pos < w->cap && (r = mc_alert_cli_cmd(node, s, n, w->buf + w->pos, w->cap - w->pos)) != 0u) {
        w->pos += r;
#endif
    } else if (mc_str_eq(s, n, "ble on")) {
        g_cli_prefs.ble_apply_req = 1u;
        put_cstr(w, "OK BLE ON");
    } else if (mc_str_eq(s, n, "ble off")) {
        g_cli_prefs.ble_apply_req = 2u;
        put_cstr(w, "OK BLE OFF");
    } else if (mc_str_eq(s, n, "ble status")) {
        u32 (*st_fn)(u8 *, u32) = (u32 (*)(u8 *, u32))mc_weak_ptr((void *)app_ble_format_status);
        if (st_fn && w->pos < w->cap) {
            w->pos += st_fn(w->buf + w->pos, w->cap - w->pos);
        } else {
            put_cstr(w, g_rptr_ble_en ? "> ble=on" : "> ble=off");
        }
    } else if (mc_str_eq(s, n, "cpu diag")) {
        if (w->pos < w->cap) w->pos += mc_cli_fmt_cpu_diag(w->buf + w->pos, w->cap - w->pos);
    } else if (mc_str_eq(s, n, "ble diag")) {
        void (*diag_fn)(u32 *) = (void (*)(u32 *))mc_weak_ptr((void *)hal_ble_diag);
        if (diag_fn && w->pos + 40u <= w->cap) {
            static const char k_hex[] = "0123456789ABCDEF";
            u32 dw[4] = { 0u, 0u, 0u, 0u };
            diag_fn(dw);
            put_cstr(w, "BLE ");
            for (u32 i = 0u; i < 4u; i++) {
                if (i > 0u) cmp_put8(w, ' ');
                for (u32 j = 0u; j < 8u; j++) {
                    cmp_put8(w, (u8)k_hex[(dw[i] >> (28u - j * 4u)) & 0xFu]);
                }
            }
        } else {
            put_cstr(w, "> ble diag unavailable");
        }
    } else if (w->pos < w->cap && (r = mc_cli_radio_prefs(node, (g_comp_cli_non_serial == 0u) ? 1u : 0u, 1u, s, n, w->buf + w->pos, w->cap - w->pos)) != 0u) {
        w->pos += r;
#if MC_HAS_WIFI
    } else if (w->pos < w->cap && (r = mc_cli_wifi_mqtt_cmd(node, 1u, s, n, w->buf + w->pos, w->cap - w->pos)) != 0u) {
        w->pos += r;
#endif
    } else if (w->pos < w->cap && (r = mc_cli_fw_ota_cmd(node, (g_comp_cli_non_serial == 0u) ? 1u : 0u, 1u, s, n, w->buf + w->pos, w->cap - w->pos)) != 0u) {
        w->pos += r;
    } else if (w->pos < w->cap && mc_str_starts(s, n, "wifi ") != 0u && !mc_str_starts(s, n, "wifi espnow") &&
               (r = comp_call_wifi_rt_cli(s, n, node->uptime_ms, w->buf + w->pos, w->cap - w->pos)) != 0u) {
        w->pos += r;
    } else if (w->pos < w->cap && (r = mc_cli_gps_ext(node, 1u, s, n, w->buf + w->pos, w->cap - w->pos)) != 0u) {
        w->pos += r;
    } else if (mc_v119_cli_ext && w->pos < w->cap) {
        r = mc_v119_cli_ext(node, s, n, w->buf + w->pos, w->cap - w->pos);
        if (r > 0u) w->pos += r;
        else put_cstr(w, "Unknown command");
    } else {
        put_cstr(w, "Unknown command");
    }
    {
        u32 is_mut_set = mc_str_starts(s, n, "set ") &&
                         !mc_str_starts(s, n, "set alert.") &&
                         !mc_str_starts(s, n, "set alert ");
        u32 is_mut_gps = mc_str_eq(s, n, "gps on") ||
                         mc_str_eq(s, n, "gps off") ||
                         mc_str_starts(s, n, "gps advert ") != 0u ||
                         mc_str_starts(s, n, "gps period ") != 0u ||
                         mc_str_starts(s, n, "gps firstfix ") != 0u ||
                         mc_str_starts(s, n, "gps interval ") != 0u ||
                         mc_str_eq(s, n, "gps setloc");
        if (is_mut_set || is_mut_gps) {
            const u8 *rb = w->buf;
            u32 rl = w->pos;
            if (rl >= 3u && rb[2] == '|') { rb += 3u; rl -= 3u; }
            u32 ok_reply = (rl > 0u &&
                !mc_str_starts(rb, rl, "Err") && !mc_str_starts(rb, rl, "err") &&
                !mc_str_starts(rb, rl, "ERR") && !mc_str_starts(rb, rl, "Unknown") &&
                !mc_str_starts(rb, rl, "unknown") && !mc_str_starts(rb, rl, "??") &&
                !mc_str_eq(rb, rl, "no fix"));
            if (ok_reply) {
                g_cli_prefs.prefs_dirty = 1u;
                if (mc_str_starts(s, n, "set name ")) {
                    g_comp_name_dirty = 1u;
                } else if (mc_str_starts(s, n, "set multi.acks ")) {
                    g_comp_multi_acks = g_cli_prefs.multi_acks;
                }
            }
        }
    }
cli_done:
    g_comp_cli_non_serial = prev_non_serial;
    return w->pos;
}

static u32 handle_cli_cmd(NodeState *node, const u8 *in, u32 plen,
                          u8 *out_frame, CompWriter *w) {
    cmp_put8(w, RESP_CODE_CLI_REPLY);
    if (plen < 2u) { put_cstr(w, "OK"); return wrap_frame(out_frame, w->pos); }
    u32 rlen = mc_companion_exec_cli(node, in + 1u, plen - 1u,
                                     w->buf + w->pos, w->cap - w->pos, 0u);
    w->pos += rlen;
    return wrap_frame(out_frame, w->pos);
}

static u8 contact_request_link(void) {
    /* Untagged callers use Serial. COMP_LINK_NONE would cancel every link. */
    return g_comp_active_link ? g_comp_active_link : COMP_LINK_SERIAL;
}

u32 mc_companion_handle_frame(NodeState *node, const u8 *in_frame, u32 in_len,
                              u8 *out_frame, u32 out_cap) {
    if (in_len < 4u || out_cap < 4u) return 0u;
    if (in_frame[0] != COMP_FRAME_IN) return 0u;
    u32 plen = mc_rd_le16(in_frame + 1u);
    if (plen == 0u || plen > MC_COMP_FRAME_IN_MAX || plen + 3u > in_len) return 0u;

    const u8 *in = in_frame + 3u;
    if (plen > COMP_MAX_FRAME_SIZE &&
        (in[0] != MCEP_OPCODE || in[1] != MCEP_SUB_TX_QUEUE_SEND)) return 0u;
    mc_companion_init_channels();
    g_comp_txq.staged_ack   = 0u;
    g_comp_txq.staged_kind  = MC_COMP_TX_KIND_NORMAL;
    g_comp_txq.staged_token = 0u;

    CompWriter w = { out_frame + 3u, 0u, out_cap - 3u };
    u8 cmd = in[0];

    switch (cmd) {
    case CMD_DEVICE_QUERY: {
        if (plen >= 2u) g_comp_app_ver = in[1];
        cmp_put8(&w, RESP_CODE_DEVICE_INFO);
        cmp_put8(&w, COMP_FW_VER_CODE);
        cmp_put8(&w, (u8)(COMP_MAX_CONTACTS / 2u));
        cmp_put8(&w, COMP_MAX_CHANNELS);
        const McBoardDesc *bd = mc_board_desc();
        u32 pin = g_comp_ble_pin;
        u32 on_screen = (MC_HAS_WIFI && bd && (bd->hw_caps & HW_CAP_SCREEN)) ? 1u : 0u; /* 0 = random */
        if (pin == 0u && !on_screen && ((bd && (bd->hw_caps & HW_CAP_DEFAULT_PIN_123456)) ||
                          (!bd && node->board_id == BOARD_PROMICRO))) pin = 123456u;
        cmp_put32(&w, pin);
        cmp_put_str_padded(&w, k_cmp_build, 12u);
        cmp_put_str_padded(&w, mc_board_model(node->board_id, comp_mfr_str()), 40u);
        cmp_put_str_padded(&w, k_cmp_fw,    20u);
        cmp_put8(&w, (u8)(node->flags & 1u));
        cmp_put8(&w, g_comp_hash_mode);
        return wrap_frame(out_frame, w.pos);
    }

    case CMD_APP_START: {
        mc_companion_cancel_iter(contact_request_link());
        cmp_put8(&w, RESP_CODE_SELF_INFO);
        cmp_put8(&w, node->role ? node->role : MC_ADV_TYPE_CHAT);
        cmp_put8(&w, (u8)node->radio.tx_power);
        cmp_put8(&w, 22u);
        cmp_put_bytes(&w, node->pub_key, MC_PUB_KEY_SIZE);
        cmp_put32(&w, (u32)node->lat_udeg);
        cmp_put32(&w, (u32)node->lon_udeg);
        cmp_put8(&w, g_comp_multi_acks);
        cmp_put8(&w, node->advert_loc_policy);
        cmp_put8(&w, g_comp_telem_modes);
        cmp_put8(&w, g_comp_manual_add);
        cmp_put32(&w, mc_udiv32(node->radio.freq_hz, 1000u));
        cmp_put32(&w, node->radio.bw_hz);
        cmp_put8(&w, node->radio.sf);
        cmp_put8(&w, node->radio.cr);
        for (u32 i = 0; i < 31u && node->node_name[i] != 0u; i++) {
            cmp_put8(&w, node->node_name[i]);
        }
        return wrap_frame(out_frame, w.pos);
    }

    case CMD_GET_CHANNEL: {
        if (plen < 2u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        u8 idx = in[1];
        if (idx >= COMP_MAX_CHANNELS) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        const CompChannel *ch = &g_comp_channels[idx];
        cmp_put8(&w, RESP_CODE_CHANNEL_INFO);
        cmp_put8(&w, idx);
        cmp_put_padded(&w, ch->name, 32u);
        cmp_put_bytes(&w, ch->secret, 16u);
        return wrap_frame(out_frame, w.pos);
    }

    case CMD_SET_CHANNEL: {
        if (plen >= 66u) return finish_err(out_frame, &w, ERR_CODE_UNSUPPORTED_CMD);
        if (plen < 50u)  return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        if (in[1] >= COMP_MAX_CHANNELS) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        CompChannel previous = g_comp_channels[in[1]];
        mc_companion_set_channel(in[1], in + 2u, in + 34u, 16u);
        if (memcmp(&previous, &g_comp_channels[in[1]], sizeof(previous)) != 0) {
            g_comp_channels_dirty = 1u;
        }
        return finish_ok(out_frame, &w);
    }

    case CMD_SEND_CHANNEL_TXT_MSG: {
        if (plen < 7u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        if (in[1] != 0u) return finish_err(out_frame, &w, ERR_CODE_UNSUPPORTED_CMD);
        u8 idx = in[2];
        if (idx >= COMP_MAX_CHANNELS || !g_comp_channels[idx].used) {
            return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        }
        if (cmp_txq_full()) return finish_err(out_frame, &w, ERR_CODE_TABLE_FULL);
        const CompChannel *ch = &g_comp_channels[idx];
        u8 plain[184];
        u32 ts = mc_rd_le32(in + 3u);
        if (ts == 0u) ts = node->rtc_sec;
        mc_wr_le32(plain, ts);
        plain[4] = 0u;
        u32 pos = 5u;
        for (u32 i = 0; i < 31u && node->node_name[i] != 0u; i++) plain[pos++] = node->node_name[i];
        plain[pos++] = ':';
        plain[pos++] = ' ';
        for (u32 i = 7u; i < plen && pos < 165u && in[i] != 0u; i++) plain[pos++] = in[i];

        memset(&g_comp_tx_pkt, 0, 12u);
        g_comp_tx_pkt.header = (u8)((MC_PT_GRP_TXT << 2) | MC_ROUTE_FLOOD);
        g_comp_tx_pkt.path_len = 0u;
        g_comp_tx_pkt.payload[0] = ch->hash;
        u32 elen = mc_encrypt_then_mac(ch->secret, g_comp_tx_pkt.payload + 1u, plain, pos);
        g_comp_tx_pkt.payload_len = (u16)(elen + 1u);
        mc_companion_apply_flood_scope(&g_comp_tx_pkt);
        cmp_mark_own_pkt(node, &g_comp_tx_pkt);
        g_comp_txq.staged_kind = MC_COMP_TX_KIND_TEXT;
        node->flags |= NODE_FLAG_TX_PENDING;
        return finish_ok(out_frame, &w);
    }

    case CMD_SEND_CHANNEL_DATA: {
        if (plen < 5u) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        u8 idx = in[1];
        u8 path_len = in[2];
        u32 pbytes = 0u;
        if (path_len != OUT_PATH_UNKNOWN) {
            u32 valid = 0u;
            pbytes = cmp_path_bytes(path_len, &valid);
            if (!valid) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        }
        if (plen < pbytes + 5u) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        u16 dt = mc_rd_le16(in + 3u + pbytes);
        if (dt == 0u) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        u32 dlen = plen - (pbytes + 5u);
        if (dlen > MAX_GROUP_DATA_LENGTH) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        if (idx >= COMP_MAX_CHANNELS || !g_comp_channels[idx].used) {
            return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        }
        if (cmp_txq_full()) return finish_err(out_frame, &w, ERR_CODE_TABLE_FULL);
        const CompChannel *ch = &g_comp_channels[idx];
        u8 plain[184];
        mc_wr_le16(plain, dt);
        plain[2] = (u8)dlen;
        if (dlen > 0u) memcpy(plain + 3u, in + 5u + pbytes, dlen);

        memset(&g_comp_tx_pkt, 0, 12u);
        g_comp_tx_pkt.payload[0] = ch->hash;
        u32 elen = mc_encrypt_then_mac(ch->secret, g_comp_tx_pkt.payload + 1u, plain, dlen + 3u);
        g_comp_tx_pkt.payload_len = (u16)(elen + 1u);
        if (path_len == OUT_PATH_UNKNOWN) {
            g_comp_tx_pkt.header = (u8)((MC_PT_GRP_DATA << 2) | MC_ROUTE_FLOOD);
            g_comp_tx_pkt.path_len = 0u;
            mc_companion_apply_flood_scope(&g_comp_tx_pkt);
        } else {
            g_comp_tx_pkt.header = (u8)((MC_PT_GRP_DATA << 2) | MC_ROUTE_DIRECT);
            g_comp_tx_pkt.path_len = path_len;
            if (pbytes > 0u) memcpy(g_comp_tx_pkt.path, in + 3u, pbytes);
        }
        cmp_mark_own_pkt(node, &g_comp_tx_pkt);
        node->flags |= NODE_FLAG_TX_PENDING;
        return finish_ok(out_frame, &w);
    }

    case CMD_SEND_TXT_MSG: {
        if (plen < 14u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        u8 txt_type = in[1];
        if (txt_type != 0u && txt_type != 1u && txt_type != 3u) {
            return finish_err(out_frame, &w, ERR_CODE_UNSUPPORTED_CMD);
        }
        u8 attempt = in[2];
        u8 peer_pub[32], secret32[32], temp[184];
        CompContact *slot = 0;
        if (!cmp_lookup_peer_slot(node, in + 7u, 6u, peer_pub, 0, &slot)) {
            return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        }
        u32 tlen = 0;
        while (13u + tlen < plen && in[13u + tlen] != 0u) tlen++;
        if (tlen > 160u || (txt_type == 0u && attempt > 3u && tlen > 158u)) {
            return finish_err(out_frame, &w, ERR_CODE_TABLE_FULL);
        }
        if (cmp_txq_full()) return finish_err(out_frame, &w, ERR_CODE_TABLE_FULL);
        if (!mc_ed25519_key_exchange(node->prv_key, peer_pub, secret32)) {
            return finish_err(out_frame, &w, ERR_CODE_TABLE_FULL);
        }
        u32 ts;
        if (txt_type == 0u) {
            ts = mc_rd_le32(in + 3u);
            if (ts == 0u) ts = node->rtc_sec;
        } else {
            ts = cmp_unique_ts(node);
        }
        mc_wr_le32(temp, ts);
        temp[4] = (u8)((txt_type << 2) | (attempt & 3u));
        if (tlen > 0u) memcpy(temp + 5u, in + 13u, tlen);
        u32 temp_len = 5u + tlen;

        u32 expected_ack = 0u;
        if (txt_type == 0u) {
            u8 sha_ctx[108], hash[32];
            mc_sha256_init(sha_ctx);
            mc_sha256_update(sha_ctx, temp, temp_len);
            mc_sha256_update(sha_ctx, node->pub_key, 32u);
            mc_sha256_final(sha_ctx, hash);
            if (attempt > 3u) {
                temp[temp_len++] = 0u;
                temp[temp_len++] = attempt;
            }
            expected_ack = mc_rd_le32(hash);
            if (mc_ack_table_add) mc_ack_table_add(0, expected_ack, node->uptime_ms, peer_pub);
            g_comp_txq.staged_ack = expected_ack;
        }

        memset(&g_comp_tx_pkt, 0, 12u);
        g_comp_tx_pkt.header = (u8)(MC_PT_TXT_MSG << 2);
        g_comp_tx_pkt.payload[0] = peer_pub[0];
        g_comp_tx_pkt.payload[1] = node->pub_key[0];
        u32 elen = mc_encrypt_then_mac(secret32, g_comp_tx_pkt.payload + 2u, temp, temp_len);
        g_comp_tx_pkt.payload_len = (u16)(elen + 2u);
        u32 sent_flag = cmp_route_to_contact(node, &g_comp_tx_pkt, slot);

        cmp_put8(&w, RESP_CODE_SENT);
        cmp_put8(&w, (u8)sent_flag);
        cmp_put32(&w, expected_ack);
        cmp_put32(&w, cmp_est_tx_timeout_ms(node, &g_comp_tx_pkt));
        return wrap_frame(out_frame, w.pos);
    }

    case CMD_GET_DEVICE_TIME:
        cmp_put8(&w, RESP_CODE_CURR_TIME);
        cmp_put32(&w, node->rtc_sec);
        return wrap_frame(out_frame, w.pos);

    case CMD_SET_DEVICE_TIME:
        if (plen < 5u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        u32 new_ts = mc_rd_le32(in + 1u);
        if (new_ts >= 4102444800u) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG); /* 2100 */
        if (new_ts < node->rtc_sec) {
            /* Normally the clock only moves forward. But a wrong phone may have set it far
             * ahead; then the next correct phone must be able to bring it back. */
            u32 (*trust_fn)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_timesync_get_clock_state);
            u32 trusted = (trust_fn && trust_fn() == TIME_CLOCK_TRUSTED) ? 1u : 0u;
            if (trusted || new_ts < 1767225600u || node->rtc_sec - new_ts < 86400u) {
                return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
            }
        }
        node->rtc_sec = new_ts;
        if (mc_timesync_note_set) mc_timesync_note_set(node, TIME_CLOCK_APPROX);
        g_comp_ts_dirty = 1u;
        return finish_ok(out_frame, &w);

    case CMD_SET_ADVERT_LATLON: {
        if (plen < 9u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        i32 lat = (i32)mc_rd_le32(in + 1u);
        i32 lon = (i32)mc_rd_le32(in + 5u);
        if (lat < -90000000 || lat > 90000000 || lon < -180000000 || lon > 180000000) {
            return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        }
        mc_cli_prefs_ensure_init();
        if (node->lat_udeg != lat || node->lon_udeg != lon) g_cli_prefs.prefs_dirty = 1u;
        node->lat_udeg = lat;
        node->lon_udeg = lon;
        return finish_ok(out_frame, &w);
    }

    case CMD_SET_ADVERT_NAME: {
        if (plen < 2u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        u32 nlen = plen - 1u;
        if (nlen > 31u) nlen = 31u;
        u32 i = 0;
        while (i < nlen && in[1u + i] != 0u) i++;
        if (i == 0u) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        for (u32 j = 0u; j < i; ++j) {
            if (in[1u + j] == '\n' || in[1u + j] == '\r')
                return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        }
        if (memcmp(node->node_name, in + 1u, i) != 0 || node->node_name[i] != 0u) {
            mc_cli_prefs_ensure_init();
            memcpy(node->node_name, in + 1u, i);
            node->node_name[i] = 0u;
            g_comp_name_dirty = 1u;
            g_cli_prefs.prefs_dirty = 1u;
        }
        return finish_ok(out_frame, &w);
    }

    case CMD_SET_RADIO_PARAMS: {
        if (plen < 11u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        u32 fkhz = mc_rd_le32(in + 1u);
        u32 bw   = mc_rd_le32(in + 5u);
        u8  sf   = in[9];
        u8  cr   = in[10];
        u32 eff_bw = 0u;
        if (fkhz < 150000u || fkhz > comp_radio_max_freq_khz(node) ||
            (eff_bw = mc_radio_match_bw_hz(bw)) == 0u ||
            sf < 5u || sf > 12u || cr < 5u || cr > 8u) {
            return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        }
        u32 freq_hz = fkhz * 1000u;
        if (node->radio.freq_hz != freq_hz || node->radio.bw_hz != eff_bw ||
            node->radio.sf != sf || node->radio.cr != cr) {
            /* Apply now; let the app's flash poll save when the transport permits. */
            mc_cli_prefs_ensure_init();
            g_cli_prefs.prefs_dirty = 1u;
        }
        node->radio.freq_hz      = freq_hz;
        node->radio.bw_hz        = eff_bw;
        node->radio.sf           = sf;
        node->radio.cr           = cr;
        node->radio.preamble_len = (sf <= 8u) ? 32u : 16u;
        node->flags |= NODE_FLAG_RADIO_DIRTY;
        return finish_ok(out_frame, &w);
    }

    case CMD_SET_RADIO_TX_POWER: {
        if (plen < 2u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        i8 tx = (i8)in[1];
        if (tx < -9 || tx > 22) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        if (node->radio.tx_power != tx) {
            mc_cli_prefs_ensure_init();
            g_cli_prefs.prefs_dirty = 1u;
        }
        node->radio.tx_power = tx;
        node->flags |= NODE_FLAG_RADIO_DIRTY;
        return finish_ok(out_frame, &w);
    }

    case CMD_SEND_SELF_ADVERT: {
        if (cmp_txq_full()) return finish_err(out_frame, &w, ERR_CODE_TABLE_FULL);
        u32 is_flood = (plen >= 2u && in[1] == 1u) ? 1u : 0u;
        (void)cmp_build_self_advert(node, &g_comp_tx_pkt, is_flood, 0u);
        cmp_mark_own_pkt(node, &g_comp_tx_pkt);
        node->flags |= NODE_FLAG_TX_PENDING;
        return finish_ok(out_frame, &w);
    }

    case CMD_GET_CONTACTS: {
        u8 req_owner = contact_request_link();
        if (g_comp_contact_iter != 0u && g_comp_iter_owner != COMP_LINK_NONE &&
            g_comp_iter_owner != req_owner) {
            return finish_err(out_frame, &w, ERR_CODE_BAD_STATE);
        }
        g_comp_iter_owner     = req_owner;
        g_comp_iter_session++;
        g_comp_contact_since  = (plen >= 5u) ? mc_rd_le32(in + 1u) : 0u;
        /* Freeze the cursor before the first frame. If an already-sent A
         * changes before B is sent, B must not move END past the new A.
         * Still stream the live B, allowing one repeat on the next sync. */
        for (u32 i = 0u; i < g_comp_contact_cnt && i < COMP_MAX_CONTACTS; ++i) {
            if (g_comp_contacts[i].lastmod > g_comp_contact_floor)
                g_comp_contact_floor = g_comp_contacts[i].lastmod;
        }
        s_contact_sync_limit = g_comp_contact_floor;
        g_comp_contact_max_ts = 0u;
        g_comp_contact_iter   = 1u;
        cmp_put8(&w, RESP_CODE_CONTACTS_START);
        cmp_put32(&w, g_comp_contact_cnt);
        return wrap_frame(out_frame, w.pos);
    }

    case CMD_ADD_UPDATE_CONTACT: {
        if (plen < 36u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        u32 cnt = g_comp_contact_cnt;
        if (cnt > COMP_MAX_CONTACTS) cnt = COMP_MAX_CONTACTS;
        CompContact *slot = 0;
        for (u32 i = 0; i < cnt; i++) {
            if (memcmp(g_comp_contacts[i].pub_key, in + 1u, 32u) == 0) {
                slot = &g_comp_contacts[i];
                break;
            }
        }
        if (!slot) {
            if (cnt < COMP_MAX_CONTACTS) {
                slot = &g_comp_contacts[cnt];
                g_comp_contact_cnt = cnt + 1u;
            } else {
                return finish_err(out_frame, &w, ERR_CODE_TABLE_FULL);
            }
            memset(slot, 0, sizeof(*slot));
        }
        memcpy(slot->pub_key, in + 1u, 32u);
        slot->type         = in[33];
        if ((in[34] & MC_CONTACT_FLAG_REMOTE_CLI) != 0u &&
            (slot->flags & MC_CONTACT_FLAG_REMOTE_CLI) == 0u) cmp_rcli_forget(slot->pub_key, node->rtc_sec);
        slot->flags        = in[34];
        slot->out_path_len = in[35];
        slot->out_path_ts  = 0u;
        if (plen >= 100u) memcpy(slot->out_path, in + 36u, 64u);
        /* Commit the advert time and position together. Advancing only the
         * time would suppress a complete advert at the same timestamp. */
        if (plen >= 144u) {
            u32 adv_ts = mc_rd_le32(in + 132u);
            if (adv_ts >= slot->last_advert_ts) {
                slot->last_advert_ts = adv_ts;
                slot->out_lat = (i32)mc_rd_le32(in + 136u);
                slot->out_lon = (i32)mc_rd_le32(in + 140u);
            }
        }
        if (plen >= 132u) {
            memcpy(slot->name, in + 100u, 31u);
            slot->name[31] = 0u;
        }
        cmp_touch_contact(slot, node->rtc_sec);
        g_comp_contacts_dirty = 1u;
        return finish_ok(out_frame, &w);
    }

    case CMD_REMOVE_CONTACT: {
        if (plen < 33u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        u32 cnt = g_comp_contact_cnt;
        if (cnt > COMP_MAX_CONTACTS) cnt = COMP_MAX_CONTACTS;
        for (u32 i = 0; i < cnt; i++) {
            if (memcmp(g_comp_contacts[i].pub_key, in + 1u, 32u) == 0) {
                cnt--;
                g_comp_contact_cnt = cnt;
                if (i < cnt) {
                    memmove(&g_comp_contacts[i], &g_comp_contacts[i + 1u],
                            (cnt - i) * sizeof(CompContact));
                }
                /* The cursor is one-based. Only deletion before the next
                 * unsent record shifts that record to a lower index. */
                if (g_comp_contact_iter > i + 1u) g_comp_contact_iter--;
                g_comp_contacts_dirty = 1u;
                return finish_ok(out_frame, &w);
            }
        }
        return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
    }

    case CMD_GET_CONTACT_BY_KEY: {
        if (plen < 33u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        u32 cnt = g_comp_contact_cnt;
        if (cnt > COMP_MAX_CONTACTS) cnt = COMP_MAX_CONTACTS;
        for (u32 i = 0; i < cnt; i++) {
            if (memcmp(g_comp_contacts[i].pub_key, in + 1u, 32u) == 0) {
                emit_contact_record(&w, &g_comp_contacts[i]);
                return wrap_frame(out_frame, w.pos);
            }
        }
        return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
    }

    case CMD_SYNC_NEXT_MESSAGE: {
        u32 mlen = mc_companion_pop_msg(w.buf);
        if (mlen > 0u) return wrap_frame(out_frame, mlen);
        cmp_put8(&w, RESP_CODE_NO_MORE_MSGS);
        return wrap_frame(out_frame, w.pos);
    }

    case CMD_GET_BATT_AND_STORAGE:
        cmp_put8(&w, RESP_CODE_BATT_STORAGE);
        cmp_put16(&w, node->batt_mv);
        cmp_put32(&w, 4u);
        cmp_put32(&w, 64u);
        return wrap_frame(out_frame, w.pos);

    case CMD_EXPORT_PRIVATE_KEY:
        cmp_put8(&w, RESP_CODE_PRIVATE_KEY);
        cmp_put_bytes(&w, node->prv_key, MC_PRV_KEY_SIZE);
        return wrap_frame(out_frame, w.pos);

    case CMD_REBOOT:
        node->flags |= NODE_FLAG_REBOOT;
        return finish_ok(out_frame, &w);

    case CMD_SET_DEFAULT_FLOOD_SCOPE: {
        if (plen == 1u) {
            u32 had_scope = (g_comp_scope_name[0] != 0u) ? 1u : 0u;
            for (u32 j = 0u; j < 16u; ++j) {
                if (g_comp_scope_key[j] != 0u) had_scope = 1u;
            }
            if (had_scope) {
                mc_cli_prefs_ensure_init();
                mc_comp_txq_cancel_periodic(&g_comp_txq, MC_COMP_ADV_FLOOD);
                g_comp_scope_name[0] = 0u;
                memset(g_comp_scope_key, 0, 16u);
                g_cli_prefs.prefs_dirty = 1u;
            }
            return finish_ok(out_frame, &w);
        }
        if (plen < 48u) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        u32 nlen = 0;
        while (nlen < 31u && in[1u + nlen] != 0u) nlen++;
        if (nlen == 0u || nlen > 31u) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        for (u32 j = 0u; j < nlen; ++j) {
            if (in[1u + j] == '\n' || in[1u + j] == '\r')
                return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        }
        if (memcmp(g_comp_scope_name, in + 1u, nlen) != 0 ||
            g_comp_scope_name[nlen] != 0u ||
            memcmp(g_comp_scope_key, in + 32u, 16u) != 0) {
            mc_cli_prefs_ensure_init();
            mc_comp_txq_cancel_periodic(&g_comp_txq, MC_COMP_ADV_FLOOD);
            memcpy(g_comp_scope_name, in + 1u, nlen);
            g_comp_scope_name[nlen] = 0u;
            memcpy(g_comp_scope_key, in + 32u, 16u);
            g_cli_prefs.prefs_dirty = 1u;
        }
        return finish_ok(out_frame, &w);
    }

    case CMD_GET_DEFAULT_FLOOD_SCOPE:
        cmp_put8(&w, RESP_CODE_DEFAULT_FLOOD_SCOPE);
        if (g_comp_scope_name[0] != 0u) {
            cmp_put_padded(&w, g_comp_scope_name, 31u);
            cmp_put_bytes(&w, g_comp_scope_key, 16u);
        }
        return wrap_frame(out_frame, w.pos);

    case CMD_RESET_PATH: {
        if (plen < 33u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        u32 cnt = g_comp_contact_cnt;
        if (cnt > COMP_MAX_CONTACTS) cnt = COMP_MAX_CONTACTS;
        for (u32 i = 0; i < cnt; i++) {
            if (memcmp(g_comp_contacts[i].pub_key, in + 1u, 32u) == 0) {
                if (g_comp_contacts[i].out_path_len != OUT_PATH_UNKNOWN)
                    cmp_touch_contact(&g_comp_contacts[i], node->rtc_sec);
                g_comp_contacts[i].out_path_len = OUT_PATH_UNKNOWN;
                g_comp_contacts[i].out_path_ts  = 0u;
                g_comp_contacts_dirty = 1u;
                break;
            }
        }
        return finish_ok(out_frame, &w);
    }

    case CMD_SET_DEVICE_PIN: {
        if (plen < 5u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        u32 pin = mc_rd_le32(in + 1u);
        if (pin != 0u && (pin < 100000u || pin > 999999u)) {
            return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        }
        if (g_comp_ble_pin != pin || g_cli_prefs.ble_pin != pin) {
            mc_cli_prefs_ensure_init();
            g_comp_ble_pin          = pin;
            g_comp_pin_dirty        = 1u;
            g_cli_prefs.ble_pin     = pin;
            g_cli_prefs.prefs_dirty = 1u;
        }
        return finish_ok(out_frame, &w);
    }

    case CMD_GET_CUSTOM_VARS: {
        cmp_put8(&w, RESP_CODE_CUSTOM_VARS);
        put_cstr(&w, "gps:");
        cmp_put8(&w, (u8)('0' + g_comp_gps_en));
        put_cstr(&w, ",screen:");
        if (g_comp_screen_mode == 0u) put_cstr(&w, "auto");
        else if (g_comp_screen_mode == 2u) put_cstr(&w, "off");
        else put_cstr(&w, "manual");
        put_cstr(&w, ",led:");
        cmp_put8(&w, (u8)('0' + g_comp_led_en));
        put_cstr(&w, ",flood_guard:");
        cmp_put8(&w, (u8)('0' + g_comp_fg_en));
        put_cstr(&w, ",time_sync:");
        u32 (*ts_get)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_timesync_get_mode);
        u32 tm = ts_get ? ts_get() : TIME_MODE_LISTEN;
        if (tm == TIME_MODE_OFF) put_cstr(&w, "off");
        else if (tm == TIME_MODE_AUTO) put_cstr(&w, "auto");
        else put_cstr(&w, "listen");
        if (comp_board_has_fem_rxgain(node)) {
            mc_cli_prefs_ensure_init();
            put_cstr(&w, ",fem_rxgain:");
            cmp_put8(&w, (u8)('0' + (g_cli_prefs.fem_rxgain ? 1u : 0u)));
        }
        return wrap_frame(out_frame, w.pos);
    }

    case CMD_SET_CUSTOM_VAR: {
        if (plen < 4u) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        const u8 *k = in + 1u;
        u32 total = plen - 1u;
        u32 colon = 0;
        while (colon < total && k[colon] != ':') colon++;
        if (colon >= total) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        const u8 *v = k + colon + 1u;
        u32 vn = total - colon - 1u;
        while (vn > 0u && (v[vn - 1u] == 0u || v[vn - 1u] == ' ')) vn--;

        if (colon == 3u && k[0] == 'g' && k[1] == 'p' && k[2] == 's') {
            u8 en = 0u;
            if (vn >= 1u && v[0] == '1') en = 1u;
            else if (vn >= 2u && v[0] == 'o' && v[1] == 'n') en = 1u;
            u8 *gps_v = (u8 *)mc_weak_ptr(&g_ui_gps_valid);
            if (gps_v) {
                if (!en) *gps_v = 0xFFu;
                else if (*gps_v == 0xFFu) *gps_v = 0u;
            }
            g_gps_cli_cfg.enabled = en;
            g_gps_cli_cfg.hw_on   = en;
            g_gps_cli_cfg.flags  &= (u8)~0x10u; /* explicit user choice clears GPS_FLAG_BOOT_PROBE */
            if (en) {
                g_gps_cli_cfg.win_start_ms = node->uptime_ms;
                g_gps_cli_cfg.fix_at_ms    = 0u;
            } else {
                g_gps_cli_cfg.flags &= (u8)~0x02u; /* clear ONCE_ACTIVE */
            }
            if (en != g_comp_gps_en) {
                g_comp_gps_en    = en;
                g_comp_ts_dirty  = 1u;
                g_comp_gps_dirty = 1u;
                g_cli_prefs.prefs_dirty = 1u;
            }
            return finish_ok(out_frame, &w);
        }
        if (colon == 3u && k[0] == 'l' && k[1] == 'e' && k[2] == 'd') {
            if (vn == 0u) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
            u8 en;
            if (v[0] == '1' || (vn >= 2u && v[0] == 'o' && v[1] == 'n')) en = 1u;
            else if (v[0] == '0' || (vn >= 2u && v[0] == 'o' && v[1] == 'f')) en = 0u;
            else return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
            u32 flag_off = (node->flags & NODE_FLAG_LED_OFF) ? 1u : 0u;
            if (en != g_comp_led_en || flag_off != (en == 0u)) {
                mc_cli_prefs_ensure_init();
                g_comp_led_en = en;
                if (en) node->flags &= (u16)~NODE_FLAG_LED_OFF;
                else    node->flags |= NODE_FLAG_LED_OFF;
                g_cli_prefs.prefs_dirty = 1u;
            }
            return finish_ok(out_frame, &w);
        }
        if (mc_str_eq(k, colon, "screen")) {
            if (vn == 0u) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
            u8 m;
            if (v[0] == 'a' || v[0] == '1' || (vn >= 2u && v[0] == 'o' && v[1] == 'n')) m = 0u;
            else if (v[0] == 'm') m = 1u;
            else if (v[0] == '0' || (vn >= 2u && v[0] == 'o' && v[1] == 'f')) m = 2u;
            else return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
            if (m != g_comp_screen_mode) {
                mc_cli_prefs_ensure_init();
                g_comp_screen_mode      = m;
                g_comp_screen_dirty     = 1u;
                g_comp_gps_dirty        = 1u;
                g_cli_prefs.prefs_dirty = 1u;
            }
            return finish_ok(out_frame, &w);
        }
        if (mc_str_eq(k, colon, "flood_guard")) {
            u8 enabled;
            if (mc_str_eq(v, vn, "1") || mc_str_eq(v, vn, "on")) enabled = 1u;
            else if (mc_str_eq(v, vn, "0") || mc_str_eq(v, vn, "off")) enabled = 0u;
            else return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
            if (enabled != g_comp_fg_en) {
                mc_cli_prefs_ensure_init();
                g_comp_fg_en = enabled;
                g_cli_prefs.prefs_dirty = 1u;
            }
            return finish_ok(out_frame, &w);
        }
        if (mc_str_eq(k, colon, "time_sync")) {
            if (vn == 3u && v[0] == 'n' && v[1] == 'o' && v[2] == 'w') {
                u32 (*ts_req)(const NodeState *, Packet *) =
                    (u32 (*)(const NodeState *, Packet *))mc_weak_ptr((void *)mc_timesync_build_req);
                if (cmp_txq_full()) return finish_err(out_frame, &w, ERR_CODE_TABLE_FULL);
                if (ts_req && ts_req(node, &g_comp_tx_pkt)) {
                    cmp_mark_own_pkt(node, &g_comp_tx_pkt);
                    node->flags |= NODE_FLAG_TX_PENDING;
                }
                return finish_ok(out_frame, &w);
            }
            u32 tm;
            if (mc_str_eq(v, vn, "0") || mc_str_eq(v, vn, "off")) tm = TIME_MODE_OFF;
            else if (mc_str_eq(v, vn, "2") || mc_str_eq(v, vn, "auto")) tm = TIME_MODE_AUTO;
            else if (mc_str_eq(v, vn, "1") || mc_str_eq(v, vn, "listen")) tm = TIME_MODE_LISTEN;
            else return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
            void (*ts_set)(u32) = (void (*)(u32))mc_weak_ptr((void *)mc_timesync_set_mode);
            u32  (*ts_get)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_timesync_get_mode);
            if (!ts_set) return finish_err(out_frame, &w, ERR_CODE_UNSUPPORTED_CMD);
            if (!ts_get || ts_get() != tm) {
                mc_cli_prefs_ensure_init();
                ts_set(tm);
                g_cli_prefs.prefs_dirty = 1u;
            }
            return finish_ok(out_frame, &w);
        }
        if (mc_str_eq(k, colon, "fem_rxgain")) {
            if (!comp_board_has_fem_rxgain(node)) {
                return finish_err(out_frame, &w, ERR_CODE_UNSUPPORTED_CMD);
            }
            u8 en;
            if (mc_str_eq(v, vn, "1") || mc_str_eq(v, vn, "on")) en = 1u;
            else if (mc_str_eq(v, vn, "0") || mc_str_eq(v, vn, "off")) en = 0u;
            else return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
            mc_cli_prefs_ensure_init();
            u32 *lna = (u32 *)mc_weak_ptr((void *)&g_fem_lna_en);
            u32 cur_lna = lna ? (*lna ? 1u : 0u) : (u32)g_cli_prefs.fem_rxgain;
            if (g_cli_prefs.fem_rxgain != en || cur_lna != en) {
                g_cli_prefs.fem_rxgain  = en;
                g_cli_prefs.prefs_dirty = 1u;
                if (lna) *lna = (u32)en;
                void (*fem_fn)(u32) = (void (*)(u32))mc_weak_ptr((void *)hal_radio_fem_mode);
                if (fem_fn) fem_fn(1u);
            }
            return finish_ok(out_frame, &w);
        }
        return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
    }

    case CMD_SET_TUNING_PARAMS: {
        if (plen < 9u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        u32 rx_d = mc_rd_le32(in + 1u);
        u32 air  = mc_rd_le32(in + 5u);
        if (g_comp_rx_delay_ms != rx_d || g_comp_airtime_milli != air) {
            g_comp_rx_delay_ms   = rx_d;
            g_comp_airtime_milli = air;
            g_cli_prefs.prefs_dirty = 1u;
        }
        return finish_ok(out_frame, &w);
    }

    case CMD_GET_TUNING_PARAMS:
        cmp_put8(&w, RESP_CODE_TUNING_PARAMS);
        cmp_put32(&w, g_comp_rx_delay_ms);
        cmp_put32(&w, g_comp_airtime_milli);
        return wrap_frame(out_frame, w.pos);

    case CMD_SET_OTHER_PARAMS: {
        if (plen < 2u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        if (plen >= 4u && in[3] > ADVERT_LOC_PREFS)
            return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        mc_cli_prefs_ensure_init();
        u8 man = in[1] & 1u;
        u8 tel = (plen >= 3u) ? in[2] : g_comp_telem_modes;
        u8 loc = (plen >= 4u) ? in[3] : node->advert_loc_policy;
        u8 ma  = (plen >= 5u) ? (in[4] & 1u) : g_comp_multi_acks;
        u8 mr  = (plen >= 6u) ? ((in[5] <= 3u) ? in[5] : 3u) : g_cli_prefs.max_resend_attempts;
        if (g_comp_manual_add != man || g_comp_telem_modes != tel ||
            node->advert_loc_policy != loc ||
            g_comp_multi_acks != ma || g_cli_prefs.multi_acks != ma ||
            g_cli_prefs.max_resend_attempts != mr) {
            g_comp_manual_add               = man;
            g_comp_telem_modes              = tel;
            node->advert_loc_policy         = loc;
            g_comp_multi_acks               = ma;
            g_cli_prefs.multi_acks          = ma;
            g_cli_prefs.max_resend_attempts = mr;
            g_cli_prefs.prefs_dirty         = 1u;
        }
        return finish_ok(out_frame, &w);
    }

    case CMD_GET_STATS: {
        if (plen < 2u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        u8 st = in[1];
        if (st > 2u) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        cmp_put8(&w, RESP_CODE_STATS_V14);
        cmp_put8(&w, st);
        if (st == 0u) {
            cmp_put16(&w, node->batt_mv);
            cmp_put32(&w, mc_udiv32(node->uptime_ms, 1000u));
            cmp_put16(&w, g_node_stats.err_events);
            cmp_put8(&w, 0u);
        } else if (st == 1u) {
            i32 rssi = (i32)g_node_stats.last_rssi;
            if (rssi < -128) rssi = -128;
            if (rssi > 127)  rssi = 127;
            i32 snr = (i32)g_node_stats.last_snr_x4;
            if (snr < -128) snr = -128;
            if (snr > 127)  snr = 127;
            cmp_put16(&w, (u16)mc_stats_measured_noise_floor());
            cmp_put8(&w, (u8)(i8)rssi);
            cmp_put8(&w, (u8)(i8)snr);
            cmp_put32(&w, g_node_stats.tx_air_secs);
            cmp_put32(&w, g_node_stats.rx_air_secs);
        } else {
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
            cmp_put32(&w, node->rx_count);
            cmp_put32(&w, node->tx_count);
            cmp_put32(&w, sent_flood);
            cmp_put32(&w, sent_direct);
            cmp_put32(&w, recv_flood);
            cmp_put32(&w, recv_direct);
            cmp_put32(&w, node->err_count);
        }
        return wrap_frame(out_frame, w.pos);
    }

    case CMD_SET_AUTOADD_CONFIG: {
        if (plen < 2u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        u8 cfg  = in[1];
        u8 hops = (plen >= 3u) ? ((in[2] > 64u) ? 64u : in[2]) : g_comp_autoadd_hops;
        if (g_comp_autoadd_cfg != cfg || g_comp_autoadd_hops != hops) {
            mc_cli_prefs_ensure_init();
            g_comp_autoadd_cfg  = cfg;
            g_comp_autoadd_hops = hops;
            g_cli_prefs.prefs_dirty = 1u;
        }
        return finish_ok(out_frame, &w);
    }

    case CMD_GET_AUTOADD_CONFIG:
        cmp_put8(&w, RESP_CODE_AUTOADD_CFG);
        cmp_put8(&w, g_comp_autoadd_cfg);
        cmp_put8(&w, g_comp_autoadd_hops);
        return wrap_frame(out_frame, w.pos);

    case CMD_GET_ALLOWED_REPEAT_FREQ:
        cmp_put8(&w, RESP_CODE_REPEAT_FREQ);
        cmp_put32(&w, 433000u); cmp_put32(&w, 435000u);
        cmp_put32(&w, 868000u); cmp_put32(&w, 870000u);
        cmp_put32(&w, 902000u); cmp_put32(&w, 928000u);
        return wrap_frame(out_frame, w.pos);

    case CMD_SET_FLOOD_SCOPE_KEY:
        if (plen < 2u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        if (in[1] == 1u) {
            g_comp_send_unscoped = 1u;
            return finish_ok(out_frame, &w);
        }
        if (in[1] != 0u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        g_comp_send_unscoped = 0u;
        if (plen >= 18u) memcpy(g_comp_send_scope, in + 2u, 16u);
        else             memset(g_comp_send_scope, 0, 16u);
        return finish_ok(out_frame, &w);

    case CMD_SET_PATH_HASH_MODE:
        if (plen < 3u || in[1] != 0u || in[2] >= 3u) {
            return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        }
        if (g_comp_hash_mode != in[2]) {
            mc_cli_prefs_ensure_init();
            g_comp_hash_mode = in[2];
            g_cli_prefs.prefs_dirty = 1u;
        }
        node->flags = (u16)((node->flags & ~NODE_FLAG_HASH_MODE_MASK) |
                            ((u16)in[2] << NODE_FLAG_HASH_MODE_SHIFT));
        return finish_ok(out_frame, &w);

    case CMD_SHARE_CONTACT: {
        if (plen < 33u) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        const u8 *raw = 0;
        u32 rlen = cmp_blob_get(in + 1u, &raw);
        Packet tmp_pkt;
        if (rlen == 0u || !mc_packet_parse(raw, rlen, &tmp_pkt)) {
            return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        }
        if (cmp_txq_full()) return finish_err(out_frame, &w, ERR_CODE_TABLE_FULL);
        g_comp_tx_pkt          = tmp_pkt;
        g_comp_tx_pkt.header   = (u8)((MC_PT_ADVERT << 2) | MC_ROUTE_FLOOD);
        g_comp_tx_pkt.path_len = 0u;
        g_comp_tx_pkt.tc0      = 0u;
        g_comp_tx_pkt.tc1      = 0u;
        mc_companion_apply_flood_scope(&g_comp_tx_pkt);
        cmp_mark_own_pkt(node, &g_comp_tx_pkt);
        node->flags |= NODE_FLAG_TX_PENDING;
        return finish_ok(out_frame, &w);
    }

    case CMD_EXPORT_CONTACT: {
        if (plen >= 33u) {
            const u8 *raw = 0;
            u32 rlen = cmp_blob_get(in + 1u, &raw);
            if (rlen == 0u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
            cmp_put8(&w, RESP_CODE_EXPORT_CONTACT);
            cmp_put_bytes(&w, raw, rlen);
            return wrap_frame(out_frame, w.pos);
        }
        Packet self_pkt;
        u8 raw_buf[256];
        mc_advert_build_packet(node, &self_pkt);
        i32 rlen = mc_packet_encode(&self_pkt, raw_buf);
        if (rlen <= 0) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        cmp_put8(&w, RESP_CODE_EXPORT_CONTACT);
        cmp_put_bytes(&w, raw_buf, (u32)rlen);
        return wrap_frame(out_frame, w.pos);
    }

    case CMD_IMPORT_CONTACT: {
        if (plen < 2u) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        Packet pkt;
        if (!mc_packet_parse(in + 1u, plen - 1u, &pkt)) {
            return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        }
        if (((pkt.header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK) != MC_PT_ADVERT ||
            mc_advert_verify_packet(&pkt) != 1u) {
            return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        }
        pkt.header   = (u8)((MC_PT_ADVERT << 2) | MC_ROUTE_FLOOD);
        pkt.path_len = 0u;
        pkt.tc0      = 0u;
        pkt.tc1      = 0u;
        u8 err = mc_companion_upsert_advert(node, &pkt);
        if (err) return finish_err(out_frame, &w, err);
        u8 canon[256];
        i32 clen = mc_packet_encode(&pkt, canon);
        if (clen > 0) cmp_blob_put(pkt.payload, canon, (u32)clen);
        return finish_ok(out_frame, &w);
    }

    case CMD_IMPORT_PRIVATE_KEY:
        if (plen < 65u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        if ((in[1] & 7u) != 0u || (in[32] & 0xC0u) != 0x40u) {
            return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        }
        memcpy(node->prv_key, in + 1u, 64u);
        mc_ed25519_derive_pub(node->prv_key, node->pub_key);
        g_comp_identity_dirty = 1u;   /* persist imported identity to flash */
        return finish_ok(out_frame, &w);

    case CMD_SEND_RAW_DATA: {
        if (plen < 6u) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        u8 path_len = in[1];
        u32 valid = 0u;
        u32 pbytes = cmp_path_bytes(path_len, &valid);
        if (!valid) return finish_err(out_frame, &w, ERR_CODE_UNSUPPORTED_CMD);
        u32 pay_off = pbytes + 2u;
        if (plen < pay_off + 4u) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        u32 dlen = plen - pay_off;
        if (dlen > MC_MAX_PACKET_PAYLOAD) return finish_err(out_frame, &w, ERR_CODE_TABLE_FULL);
        if (cmp_txq_full()) return finish_err(out_frame, &w, ERR_CODE_TABLE_FULL);
        memset(&g_comp_tx_pkt, 0, 12u);
        g_comp_tx_pkt.header      = (u8)((MC_PT_RAW_CUSTOM << 2) | MC_ROUTE_DIRECT);
        g_comp_tx_pkt.path_len    = path_len;
        g_comp_tx_pkt.payload_len = (u16)dlen;
        if (pbytes > 0u) memcpy(g_comp_tx_pkt.path, in + 2u, pbytes);
        memcpy(g_comp_tx_pkt.payload, in + pay_off, dlen);
        cmp_mark_own_pkt(node, &g_comp_tx_pkt);
        node->flags |= NODE_FLAG_TX_PENDING;
        return finish_ok(out_frame, &w);
    }

    case CMD_HAS_CONNECTION: {
        if (plen < 33u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        u32 cnt = g_comp_conn_cnt;
        if (cnt > COMP_MAX_CONNS) cnt = COMP_MAX_CONNS;
        for (u32 i = 0; i < cnt; i++) {
            if (memcmp(g_comp_conns[i].pub_key, in + 1u, 32u) == 0) {
                return finish_ok(out_frame, &w);
            }
        }
        return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
    }

    case CMD_LOGOUT: {
        if (plen < 33u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        u32 cnt = g_comp_conn_cnt;
        if (cnt > COMP_MAX_CONNS) cnt = COMP_MAX_CONNS;
        for (u32 i = 0; i < cnt; i++) {
            if (memcmp(g_comp_conns[i].pub_key, in + 1u, 32u) == 0) {
                cnt--;
                g_comp_conn_cnt = cnt;
                if (i < cnt) {
                    memmove(&g_comp_conns[i], &g_comp_conns[i + 1u],
                            (cnt - i) * sizeof(CompConn));
                }
                break;
            }
        }
        return finish_ok(out_frame, &w);
    }

    case CMD_SEND_LOGIN:
        if (plen < 33u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        if (plen - 33u > 15u) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        return handle_anon_common(node, in, plen, out_frame, &w, 1);

    case CMD_SEND_ANON_REQ:
        if (plen < 34u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        if (plen - 33u > 130u) return finish_err(out_frame, &w, ERR_CODE_TABLE_FULL);
        return handle_anon_common(node, in, plen, out_frame, &w, 0);

    case CMD_SEND_STATUS_REQ:
        if (plen < 33u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        return handle_sreq_common(node, in, plen, in + 1u, 1u, out_frame, &w);

    case CMD_SEND_TELEMETRY_REQ:
        if (plen == 4u) {
            i32 (*temp_fn)(void) = (i32 (*)(void))mc_weak_ptr((void *)hal_read_temp_dC);
            if (temp_fn) {
                i32 td = temp_fn();
                mc_node_temp_sample(node, td);
            }
            cmp_put8(&w, PUSH_CODE_TELEM_RESP);
            cmp_put8(&w, 0u);
            cmp_put_bytes(&w, node->pub_key, 6u);
            if (w.cap >= 8u) {
                w.pos = 8u + mc_node_telem_lpp(node, w.buf + 8u, w.cap - 8u);
            }
            if (hal_sensors_poll_lpp && w.cap >= 12u) {
                w.pos = hal_sensors_poll_lpp(w.buf + 8u, w.cap - 8u, w.pos - 8u) + 8u;
            }
            return wrap_frame(out_frame, w.pos);
        }
        if (plen < 36u) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        return handle_sreq_common(node, in, plen, in + 4u, 2u, out_frame, &w);

    case CMD_SEND_BINARY_REQ:
        if (plen < 34u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        if (plen - 33u > 160u) return finish_err(out_frame, &w, ERR_CODE_TABLE_FULL);
        return handle_sreq_common(node, in, plen, in + 1u, 3u, out_frame, &w);

    case CMD_SEND_PATH_DISCOVERY_REQ:
        if (plen < 34u || in[1] != 0u) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        return handle_sreq_common(node, in, plen, in + 2u, 4u, out_frame, &w);

    case CMD_SIGN_START:
        g_comp_sign_len    = 0u;
        g_comp_sign_active = 1u;
        cmp_put8(&w, RESP_CODE_SIGN_START);
        cmp_put8(&w, 0u);
        cmp_put32(&w, COMP_MAX_SIGN_LEN);
        return wrap_frame(out_frame, w.pos);

    case CMD_SIGN_DATA: {
        if (plen < 2u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        if (!g_comp_sign_active) return finish_err(out_frame, &w, ERR_CODE_BAD_STATE);
        u32 dlen = plen - 1u;
        if (g_comp_sign_len + dlen > COMP_MAX_SIGN_LEN) {
            return finish_err(out_frame, &w, ERR_CODE_TABLE_FULL);
        }
        memcpy(g_comp_sign_buf + g_comp_sign_len, in + 1u, dlen);
        g_comp_sign_len += dlen;
        return finish_ok(out_frame, &w);
    }

    case CMD_SIGN_FINISH: {
        if (!g_comp_sign_active) return finish_err(out_frame, &w, ERR_CODE_BAD_STATE);
        g_comp_sign_active = 0u;
        u8 sig64[64];
        mc_ed25519_sign(node->prv_key, node->pub_key, g_comp_sign_buf, g_comp_sign_len, sig64);
        cmp_put8(&w, RESP_CODE_SIGNATURE);
        cmp_put_bytes(&w, sig64, 64u);
        return wrap_frame(out_frame, w.pos);
    }

    case CMD_SEND_TRACE_PATH: {
        if (plen < 11u) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        u32 pbytes = plen - 10u;
        if (pbytes > MC_MAX_PACKET_PAYLOAD - 9u) {
            return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        }
        u32 psz = in[9] & 3u;
        u32 hsz = 1u << psz;
        if ((pbytes & (hsz - 1u)) != 0u || (pbytes >> psz) > 63u) {
            return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        }
        if (cmp_txq_full()) return finish_err(out_frame, &w, ERR_CODE_TABLE_FULL);
        u32 tag4 = mc_rd_le32(in + 1u);
        memset(&g_comp_tx_pkt, 0, 12u);
        g_comp_tx_pkt.header      = (u8)((MC_PT_TRACE << 2) | MC_ROUTE_DIRECT);
        g_comp_tx_pkt.path_len    = 0u;
        g_comp_tx_pkt.payload_len = (u16)(plen - 1u);
        memcpy(g_comp_tx_pkt.payload, in + 1u, plen - 1u);
        cmp_mark_own_pkt(node, &g_comp_tx_pkt);
        node->flags |= NODE_FLAG_TX_PENDING;
        cmp_put8(&w, RESP_CODE_SENT);
        cmp_put8(&w, 0u);
        cmp_put32(&w, tag4);
        cmp_put32(&w, cmp_est_tx_timeout_ms(node, &g_comp_tx_pkt));
        return wrap_frame(out_frame, w.pos);
    }

    case CMD_GET_ADVERT_PATH: {
        if (plen < 34u) return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
        u32 cnt = g_comp_adv_path_cnt;
        if (cnt > COMP_MAX_ADV_PATHS) cnt = COMP_MAX_ADV_PATHS;
        for (u32 i = 0; i < cnt; i++) {
            const CompAdvPath *ap = &g_comp_adv_paths[i];
            if (memcmp(ap->pub7, in + 2u, 7u) == 0) {
                cmp_put8(&w, RESP_CODE_ADVERT_PATH);
                cmp_put32(&w, ap->recv_ts);
                cmp_put8(&w, ap->path_len);
                u32 pb = cmp_path_bytes(ap->path_len, 0);
                cmp_put_bytes(&w, ap->path, pb);
                return wrap_frame(out_frame, w.pos);
            }
        }
        return finish_err(out_frame, &w, ERR_CODE_NOT_FOUND);
    }

    case CMD_FACTORY_RESET:
        if (plen < 6u || memcmp(in + 1u, "reset", 5u) != 0) {
            return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        }
        /* Do not discard live contacts, pending settings or messages on an
         * unsuccessful erase. Reboot clears them after a verified reset. */
        if (!app_companion_begin_reset || g_cli_prefs.erase_req)
            return finish_err(out_frame, &w, ERR_CODE_BAD_STATE);
        {
            u32 error = app_companion_begin_reset();
            if (error) return finish_err(out_frame, &w, (u8)error);
        }
        g_cli_prefs.erase_req = 1u;
        node->flags |= NODE_FLAG_REBOOT;
        return finish_ok(out_frame, &w);

    case CMD_SEND_CONTROL_DATA: {
        if (plen < 2u) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        if ((in[1] & 0x80u) == 0u) return finish_err(out_frame, &w, ERR_CODE_UNSUPPORTED_CMD);
        u32 dlen = plen - 1u;
        if (dlen > MC_MAX_PACKET_PAYLOAD) return finish_err(out_frame, &w, ERR_CODE_TABLE_FULL);
        if (cmp_txq_full()) return finish_err(out_frame, &w, ERR_CODE_TABLE_FULL);
        memset(&g_comp_tx_pkt, 0, 12u);
        g_comp_tx_pkt.header      = (u8)((MC_PT_CONTROL << 2) | MC_ROUTE_DIRECT);
        g_comp_tx_pkt.path_len    = 0u;
        g_comp_tx_pkt.payload_len = (u16)dlen;
        memcpy(g_comp_tx_pkt.payload, in + 1u, dlen);
        cmp_mark_own_pkt(node, &g_comp_tx_pkt);
        node->flags |= NODE_FLAG_TX_PENDING;
        return finish_ok(out_frame, &w);
    }

    case CMD_SEND_RAW_PACKET: {
        Packet tmp_pkt;
        if (plen < 4u || !mc_packet_parse(in + 2u, plen - 2u, &tmp_pkt)) {
            return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        }
        if (cmp_txq_full()) return finish_err(out_frame, &w, ERR_CODE_TABLE_FULL);
        g_comp_tx_pkt = tmp_pkt;
        cmp_mark_own_pkt(node, &g_comp_tx_pkt);
        node->flags |= NODE_FLAG_TX_PENDING;
        return finish_ok(out_frame, &w);
    }

    case CMD_RUN_CLI_COMMAND:
        return handle_cli_cmd(node, in, plen, out_frame, &w);

    case MCEP_OPCODE: {
        if (plen < 2u) return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
        if (in[1] == MCEP_SUB_SEND_PEER_DATA) {
            if (plen < 15u || plen > 15u + MCEP_MAX_PEER_DATA_LEN ||
                (in[13] | in[14]) == 0u) {
                return finish_err(out_frame, &w, ERR_CODE_ILLEGAL_ARG);
            }
        }
        u32 mlen = mc_mcep_handle_cmd ? mc_mcep_handle_cmd(node, in, plen, w.buf, w.cap) : 0u;
        if (mlen == 0u) return finish_err(out_frame, &w, ERR_CODE_UNSUPPORTED_CMD);
        return wrap_frame(out_frame, mlen);
    }

    default:
        return finish_err(out_frame, &w, ERR_CODE_UNSUPPORTED_CMD);
    }
}

/* The LAN transport has no pairing step. Never export the pairing PIN or
 * expose the identity, signing service or privileged console over this link.
 * A null request ends only the TCP client's contact walk. */
u32 mc_companion_handle_tcp(NodeState *node, const u8 *frame, u32 len, u8 *out) {
    static u32 version;
    if (!frame) {
        mc_companion_cancel_iter(COMP_LINK_TCP);
        version = 0u;
        return 0u;
    }
    if (len < 4u || !out || !node) return 0u;
    switch (frame[3]) {
    case CMD_EXPORT_PRIVATE_KEY: case CMD_IMPORT_PRIVATE_KEY:
    case CMD_SET_DEVICE_PIN: case CMD_FACTORY_RESET: case CMD_REBOOT:
    case CMD_SIGN_START: case CMD_SIGN_DATA: case CMD_SIGN_FINISH:
    case CMD_RUN_CLI_COMMAND:
        out[3] = RESP_CODE_ERR;
        out[4] = ERR_CODE_UNSUPPORTED_CMD;
        return wrap_frame(out, 2u);
    default:
        break;
    }
    u8 link = g_comp_active_link, remote = g_comp_cli_non_serial;
    u32 saved = g_comp_app_ver;
    g_comp_active_link = COMP_LINK_TCP;
    g_comp_cli_non_serial = 1u;
    g_comp_app_ver = version;
    u32 n = mc_companion_handle_frame(node, frame, len, out, 260u);
    if (n >= 11u && out[3] == RESP_CODE_DEVICE_INFO) memset(out + 7, 0, 4u);
    version = g_comp_app_ver;
    g_comp_app_ver = saved;
    g_comp_cli_non_serial = remote;
    g_comp_active_link = link;
    return n;
}

void mc_companion_cancel_iter(u8 owner) {
    if (owner == COMP_LINK_NONE || g_comp_iter_owner == owner) {
        g_comp_contact_iter = 0u;
        g_comp_iter_owner   = COMP_LINK_NONE;
        g_comp_iter_session++;
    }
}

u32 mc_companion_poll_iter_for_link(u8 link, u8 *out_frame, u32 (*send_fn)(const u8 *, u32)) {
    u32 it = g_comp_contact_iter;
    if (it == 0u || !out_frame || !send_fn) return 0u;
    if (g_comp_iter_owner != COMP_LINK_NONE && link != COMP_LINK_NONE && g_comp_iter_owner != link) {
        return 0u;
    }

    CompWriter w = { out_frame + 3u, 0u, 200u };
    u32 idx = it - 1u;
    u32 cnt = g_comp_contact_cnt;
    if (cnt > COMP_MAX_CONTACTS) cnt = COMP_MAX_CONTACTS;

    while (idx < cnt) {
        const CompContact *c = &g_comp_contacts[idx];
        if (c->lastmod > g_comp_contact_since || (c->lastmod == 0u && g_comp_contact_since == 0u)) {
            emit_contact_record(&w, c);
            u32 total = wrap_frame(out_frame, w.pos);
            if (!send_fn(out_frame, total)) return 0u;
            g_comp_contact_iter = idx + 2u;
            if (c->lastmod > g_comp_contact_max_ts) g_comp_contact_max_ts = c->lastmod;
            if (c->lastmod > g_comp_contact_floor) g_comp_contact_floor = c->lastmod;
            return total;
        }
        idx++;
    }

    cmp_put8(&w, RESP_CODE_END_OF_CONTACTS);
    cmp_put32(&w, g_comp_contact_max_ts < s_contact_sync_limit
                  ? g_comp_contact_max_ts : s_contact_sync_limit);
    u32 total = wrap_frame(out_frame, w.pos);
    if (!send_fn(out_frame, total)) return 0u;
    g_comp_contact_iter = 0u;
    g_comp_iter_owner   = COMP_LINK_NONE;
    return total;
}

static u32 iter_accept_always(const u8 *frame, u32 len) {
    (void)frame; (void)len;
    return 1u;
}

u32 mc_companion_poll_iter_frame(u8 *out_frame) {
    return mc_companion_poll_iter_for_link(COMP_LINK_NONE, out_frame, iter_accept_always);
}
