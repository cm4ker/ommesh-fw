/* ============================================================================
 * MeshCore Shared Freestanding C — Companion Role Module (`role_*`)
 *
 * ZERO #if ARCH_* and ZERO #if TARGET_BOARD_*!
 * Implements direct link-time role_* callbacks invoked by app_runtime.c.
 * ============================================================================ */
#include "mc_comp.h"
#include "mc_rs_prefs.h"
#include "app_runtime.h"
#include "mc_alerts.h"
#include "mc_spooler.h"
#if MC_HAS_WIFI
#include "mc_net.h"
#endif

#define UI_PREFS_MAGIC 0x4955434Du /* "MCUI" LE */
#define COMP_GPS_FLAG_BOOT_PROBE 0x10u

static void comp_note_explicit_gps_cmd(const u8 *body, u32 plen) {
    if (plen >= 5u && body[0] == CMD_SET_CUSTOM_VAR &&
        body[1] == 'g' && body[2] == 'p' && body[3] == 's' && body[4] == ':') {
        g_gps_cli_cfg.flags &= (u8)~COMP_GPS_FLAG_BOOT_PROBE;
    }
}

extern u8 g_comp_ble_name[32];

/* ============================================================================
 * Companion-Only State (BSS)
 * ============================================================================ */
static u8      g_ble_bonds_pend_buf[200];
static u32     g_ble_bonds_pend_len;
static u32     g_ble_bonds_retry_ms;
static u32     g_last_tx_ms;
static u32     g_last_rx_ms;
static u8      g_tx_seen;
static u8      g_rx_seen;
static u32     g_comp_reply_link;
#if MC_HAS_DISPLAY
static u32     g_ui_msg_lit;
#endif
static u32     s_contacts_dirty_ms;
static McPersistRetry g_comp_persist_retry;
static McPersistRetry g_comp_ui_retry;
static McPersistRetry g_comp_channel_retry;
static McPersistRetry g_comp_id_retry;

#if MC_HAS_SW_BLE
static u8      g_ble_rx_frame[264]  __attribute__((aligned(4)));
static u8      g_ble_tx_frame[264]  __attribute__((aligned(4)));
static u8      g_ble_bonds_buf[204] __attribute__((aligned(4)));
static u32     g_ble_last_pin;
static u8      g_ble_last_name[32];
#endif
#if MC_HAS_WIFI
static u8      g_flood_guard[912] __attribute__((aligned(4)));
#endif

/* ============================================================================
 * Flash guard: flash erase/write mask every interrupt for tens to hundreds of ms.
 * On the S3 a CONNECT_IND taken meanwhile can never be served (no ISR, no ROM
 * kernel) and fails with 0x3E, so advertising is held off around every write
 * (hal_s3_ble_flash_quiet; weak, absent on boards without the S3 HAL).
 * ============================================================================ */
extern void hal_s3_ble_flash_quiet(void) __attribute__((weak));

static void comp_fl_quiet(void) {
    void (*q)(void) = (void (*)(void))mc_weak_ptr((void *)hal_s3_ble_flash_quiet);
    if (q) q();
}
static i32 comp_fl_read(void *ctx, u32 addr, u8 *buf, u32 len) {
    (void)ctx;
    const FlashOps *f = app_plat_flash_ops();
    return f->read(f->ctx, addr, buf, len);
}
static i32 comp_fl_write(void *ctx, u32 addr, const u8 *buf, u32 len) {
    (void)ctx;
    const FlashOps *f = app_plat_flash_ops();
    comp_fl_quiet();
    return f->write(f->ctx, addr, buf, len);
}
static i32 comp_fl_erase(void *ctx, u32 addr, u32 len) {
    (void)ctx;
    const FlashOps *f = app_plat_flash_ops();
    comp_fl_quiet();
    return f->erase(f->ctx, addr, len);
}
static const FlashOps g_comp_fl_guard = { comp_fl_read, comp_fl_write, comp_fl_erase, NULL };

static const FlashOps *comp_flash_ops(void) {
    const FlashOps *f = app_plat_flash_ops();
    if (!f || !f->read || !f->write || !f->erase) return f;
    return &g_comp_fl_guard;
}

/* ============================================================================
 * LED / Alert Hooks & Radio TX Queue
 * ============================================================================ */
void role_on_serial_byte(u32 now_ms) { (void)now_ms; }

u32 role_led_allowed(void) {
    return ((g_node_state.flags & NODE_FLAG_LED_OFF) == 0u && g_comp_led_en != 0u) ? 1u : 0u;
}

#ifdef MC_ALERT_FEATURE
void mc_alert_board_led(u32 on) { app_rt_led_set(on); }
u32  mc_alert_board_now(void)   { return hal_millis(); }
u32  mc_alert_board_light_allowed(void) { return role_led_allowed(); }
#endif

static void comp_tx_led_cb(u32 on) {
#ifdef MC_ALERT_FEATURE
    mc_alert_set_tx_led(on);
#else
    app_rt_led_set(on);
#endif
}

static void comp_tx_rx_cb(void) { app_rt_radio_set_rx(); }

static const McTxOps g_comp_tx_ops = {
    mc_dutycycle_allow_x1000,
    mc_radio_cad,
    mc_radio_tx,
    comp_tx_rx_cb,
    comp_tx_led_cb,
    NULL,
};

static u32 comp_periodic_inhibited(void) {
    return g_batt_low_streak || g_low_batt_sleep_req || app_plat_ota_pending() ||
           (g_node_state.flags & (NODE_FLAG_POWEROFF | NODE_FLAG_REBOOT));
}

static void comp_flush_pending_tx(void) {
    if (g_comp_txq.periodic_head && comp_periodic_inhibited())
        mc_comp_txq_cancel_periodic(&g_comp_txq, MC_COMP_ADV_LOCAL | MC_COMP_ADV_FLOOD);
    if (mc_comp_txq_poll(&g_comp_txq, &g_node_state, hal_millis(), g_duty_st,
                         &g_comp_tx_ops, &g_comp_tx_pkt) != 0u) {
        g_last_tx_ms = hal_millis();
        g_tx_seen = 1u;
    }
}

static void comp_tx_packet(const Packet *pkt) {
    if (mc_comp_txq_push(&g_comp_txq, pkt) != 0u) {
        comp_flush_pending_tx();
    }
}

static void comp_send_advert(void) {
    u16 fl = g_node_state.flags;
    if ((fl & NODE_FLAG_ADVERT) == 0u) return;
    g_node_state.flags = (u16)(fl & (u16)~(NODE_FLAG_ADVERT | NODE_FLAG_ADVERT_FLOOD));

    if (!mc_advert_build_packet(&g_node_state, &g_pkt)) return;

#if !MC_HAS_WIFI
    u8 h[8];
    mc_packet_hash(&g_pkt, h);
    mc_seen_check_add(&g_node_state.seen, h);
#else
    if ((fl & NODE_FLAG_ADVERT_FLOOD) == 0u) {
        g_pkt.header = (u8)((g_pkt.header & (u8)~MC_PH_ROUTE_MASK) | MC_ROUTE_DIRECT);
    }
#endif
    comp_tx_packet(&g_pkt);
}

/* ============================================================================
 * Host / BLE Framing Helpers
 * ============================================================================ */
static void comp_send_reply(const u8 *frame, u32 total_len) {
    if (g_comp_reply_link != 0u) {
        if (total_len > 3u) hal_ble_send_frame(frame + 3, total_len - 3u);
    } else {
        hal_serial_write(frame, total_len);
    }
}

static void comp_send_push(const u8 *frame, u32 total_len) {
    hal_serial_write(frame, total_len);
#if MC_HAS_WIFI
    mc_wifi_rt_comp_push(frame, total_len);
#endif
    if (total_len > 3u && app_plat_ble_link_ready() != 0u) {
        hal_ble_send_frame(frame + 3, total_len - 3u);
    }
}

static u32 comp_serial_send_body(const u8 *body, u32 len) {
    if (len == 0u || len > 257u) return 0u;
    g_frm_out[0] = COMP_FRAME_OUT;
    g_frm_out[1] = (u8)(len & 0xFFu);
    g_frm_out[2] = (u8)(len >> 8);
    memcpy(g_frm_out + 3, body, len);
    return hal_serial_try_write(g_frm_out, len + 3u);
}

static u32 comp_iter_send_ble(const u8 *frame, u32 total_len) {
    if (total_len <= 3u) return 1u;
    return hal_ble_send_frame(frame + 3, total_len - 3u);
}

static void comp_wrap_and_reply(u32 body_len) {
    if (body_len == 0u) return;
    g_frm_out[0] = COMP_FRAME_OUT;
    g_frm_out[1] = (u8)(body_len & 0xFFu);
    g_frm_out[2] = (u8)(body_len >> 8);
    comp_send_reply(g_frm_out, body_len + 3u);
}

/* ============================================================================
 * Persisted Preferences, Contacts, Channels, Identity & BLE Bonds
 * ============================================================================ */
static void comp_mcui_load(void) {
    u32 a = 0u, b = 0u;
    if (!app_plat_ui_prefs_addrs(&a, &b)) return;
    u8 buf[8];
    i32 n = mc_storage_load_pair_safe(app_plat_flash_ops(), a, b, buf, 8u);
    if (n < 6) return;
    if (mc_rd_le32(buf) != UI_PREFS_MAGIC) return;
    u8 ver = buf[4];
    if (ver < 1u || ver > 2u) return;

    u8 flags = buf[5];
    u8 gps_en = (u8)(flags & 1u);
    g_comp_gps_en = gps_en;
    g_ui_gps_valid = gps_en ? 0u : 0xFFu;
    g_ui_gps_sats  = 0u;
    g_gps_cli_cfg.enabled = gps_en;
    g_gps_cli_cfg.hw_on   = gps_en;
    if (!gps_en) g_gps_cli_cfg.flags &= (u8)~COMP_GPS_FLAG_BOOT_PROBE;

    if (ver < 2u || n < 7) return;
    g_comp_ui_show_clock = (u8)((flags >> 1) & 1u);
    u8 sm = (u8)((flags >> 2) & 3u);
    if (sm <= 2u) {
        g_comp_screen_mode = sm;
        g_comp_screen_dirty = 1u;
    }
    if (flags & 0x10u) {
        g_node_state.flags |= NODE_FLAG_POWERSAVING;
    } else {
        g_node_state.flags = (u16)(g_node_state.flags & (u16)~NODE_FLAG_POWERSAVING);
    }
    i8 tz_q = (i8)buf[6];
    if (tz_q >= -48 && tz_q <= 56) {
        g_node_state.tz_quarter_hrs = tz_q;
        g_comp_tz_sec = (i32)tz_q * 900;
    }
}

static u32 comp_active_store_base(void) {
#if MC_HAS_WIFI
    return app_plat_comp_store_base();
#else
    return g_comp_mcrs_base;
#endif
}

static u32 comp_active_store_size(void) {
#if MC_HAS_WIFI
    return app_plat_comp_store_size();
#else
    return g_comp_mcrs_size;
#endif
}

static u32 comp_active_store_lent(void) {
#if MC_HAS_WIFI
    return 0u;
#else
    return g_comp_mcrs_lent;
#endif
}

static u32 comp_store_writable(u32 min_size, u32 *out_base, u32 *out_size) {
    if (app_plat_is_sim()) return 0u;
    if (comp_active_store_lent() != 0u) return 0u;
    u32 base = comp_active_store_base();
    u32 size = comp_active_store_size();
    if (base == 0u || size < min_size) return 0u;
    if (out_base) *out_base = base;
    if (out_size) *out_size = size;
    return 1u;
}

static void comp_contacts_poll_save(u32 force) {
    if (g_comp_contacts_dirty == 0u) {
        s_contacts_dirty_ms = 0u;
        return;
    }
    u32 now_ms = hal_millis();
    if (!force) {
        if (s_contacts_dirty_ms == 0u) {
            s_contacts_dirty_ms = now_ms ? now_ms : 1u;
            return;
        }
        if ((u32)(now_ms - s_contacts_dirty_ms) < 30000u) return;
        if (g_comp_txq.count != 0u || (g_node_state.flags & NODE_FLAG_TX_PENDING) != 0u) return;
        if (g_tx_seen != 0u && (u32)(now_ms - g_last_tx_ms) < 8000u) return;
        if (g_rx_seen != 0u && (u32)(now_ms - g_last_rx_ms) < 2000u) return;
        if (app_rt_radio_is_rx(now_ms) != 0u) return;
        if (!app_plat_can_bg_flash()) return;
    }
    if (app_plat_is_sim()) {
        g_comp_contacts_dirty = 0u;
        s_contacts_dirty_ms = 0u;
        return;
    }
    u32 ok = 0u;
    hal_wdt_feed();
    u32 base = 0u, size = 0u;
    if (comp_store_writable(1u, &base, &size)) {
        ok = mc_companion_save_contacts(comp_flash_ops(), base, size);
    }
    hal_wdt_feed();
    if (ok != 0u) {
        g_comp_contacts_dirty = 0u;
        s_contacts_dirty_ms = 0u;
    } else {
        s_contacts_dirty_ms = hal_millis();
    }
}

static void comp_retry_backoff(McPersistRetry *r, u32 now_ms, const char *what) {
    u32 shift = (u32)r->fail_streak;
    if (shift > 4u) shift = 4u;
    u32 wait_ms = 2000u << shift;
    if (wait_ms > 30000u) wait_ms = 30000u;
    if (r->fail_streak < 255u) r->fail_streak++;
    r->next_retry_ms = now_ms + wait_ms;
    void (*err_fn)(void) = (void (*)(void))mc_weak_ptr((void *)mc_stats_note_err_event);
    if (err_fn) err_fn();
    u8 line[96];
    u32 lpos = 0u;
    mc_buf_puts(line, sizeof(line), &lpos, "ERR: flash save failed (");
    mc_buf_puts(line, sizeof(line), &lpos, what);
    mc_buf_puts(line, sizeof(line), &lpos, "), retry in ");
    mc_buf_put_u32(line, sizeof(line), &lpos, mc_udiv32(wait_ms + 999u, 1000u));
    mc_buf_puts(line, sizeof(line), &lpos, "s\r\n");
    app_rt_serial_log_cb(line, lpos);
}

static void comp_channels_poll_save(u32 force) {
    if (g_comp_channels_dirty == 0u) return;
    u32 now = hal_millis();
    if (!force && g_comp_channel_retry.fail_streak != 0u &&
        (i32)(now - g_comp_channel_retry.next_retry_ms) < 0) return;
    if (app_plat_is_sim()) {
        g_comp_channels_dirty = 0u;
        memset(&g_comp_channel_retry, 0, sizeof(g_comp_channel_retry));
        return;
    }
    u32 ok = 0u;
    hal_wdt_feed();
    u32 base = 0u;
    if (comp_store_writable(0x6000u, &base, NULL)) {
        ok = mc_companion_save_channels(comp_flash_ops(), base, app_plat_scratch_4k());
    }
    hal_wdt_feed();
    if (ok != 0u) {
        g_comp_channels_dirty = 0u;
        memset(&g_comp_channel_retry, 0, sizeof(g_comp_channel_retry));
    } else {
        comp_retry_backoff(&g_comp_channel_retry, now, "channels");
    }
}

/* Kept with exact symbol names for tests/test_comp_identity_reboot.c */
static void comp_identity_poll_save(u32 force) {
    if (g_comp_identity_dirty == 0u) return;
    u32 now = hal_millis();
    if (force == 0u) {
        if (!app_plat_can_bg_flash()) return;
        if (g_comp_id_retry.fail_streak != 0u &&
            (i32)(now - g_comp_id_retry.next_retry_ms) < 0) return;
    }
    if (app_plat_is_sim()) {
        g_comp_identity_dirty = 0u;
        memset(&g_comp_id_retry, 0, sizeof(g_comp_id_retry));
        return;
    }
    u8 idb[96], rb[96];
    memcpy(idb, g_node_state.prv_key, 64u);
    memcpy(idb + 64u, g_node_state.pub_key, 32u);
    u32 ok = 0u;
    u32 base = 0u;
    if (comp_store_writable(MC_HAS_WIFI ? 0x14001u : 1u, &base, NULL)) {
        const FlashOps *fl = comp_flash_ops();
        hal_wdt_feed();
        if (mc_storage_save_pair_safe(fl, base, base + 0x1000u, idb, 96u) != 0u &&
            mc_storage_load_pair_safe(fl, base, base + 0x1000u, rb, 96u) == 96 &&
            memcmp(rb, idb, 96u) == 0) {
            ok = 1u;
        }
        hal_wdt_feed();
    }
    if (ok != 0u) {
        g_comp_identity_dirty = 0u;
        memset(&g_comp_id_retry, 0, sizeof(g_comp_id_retry));
    } else {
        comp_retry_backoff(&g_comp_id_retry, now, "identity");
    }
}

static void comp_reboot(void) {
    app_plat_ble_stop_if_connected_for_id(g_comp_identity_dirty);
    comp_identity_poll_save(1u);
    hal_reboot();
}

/* Verified, non-atomic factory erase. Stop on the first failed page and
 * leave the identity pair (base, base+0x1000) for last. */
static u32 comp_factory_erase_flash(void) {
    if (app_plat_is_sim()) return 0u;
    const FlashOps *fl = comp_flash_ops();
#if defined(TARGET_BOARD_PROMICRO)
    if (!app_promicro_wipe_verified(fl)) return 0u;
#else
    if (comp_active_store_lent() != 0u) return 0u;
    u32 base = comp_active_store_base(), size = comp_active_store_size();
    if (!base) (void)app_plat_comp_default_store_geom(&base, &size);
    if (!fl || !fl->erase || !fl->read || !base || size < 0x2000u ||
        (size & (OTA_SECTOR_SIZE - 1u)) || base + size < base) return 0u;
#if !MC_HAS_WIFI
    u32 ba = 0u, bb = 0u, ua = 0u, ub = 0u;
    if (!app_plat_ble_bonds_addrs(&ba, &bb) || !app_plat_ui_prefs_addrs(&ua, &ub))
        return 0u;
    if (!mc_storage_erase_verified(fl, ba) || !mc_storage_erase_verified(fl, bb) ||
        !mc_storage_erase_verified(fl, ua) || !mc_storage_erase_verified(fl, ub))
        return 0u;
#endif
    if (!app_plat_comp_factory_wipe_extra(fl)) return 0u;
    for (u32 off = size; off; off -= OTA_SECTOR_SIZE)
        if (!mc_storage_erase_verified(fl, base + off - OTA_SECTOR_SIZE)) return 0u;
#endif
    g_comp_identity_dirty = 0u;
    g_ble_bonds_pend_len = 0u;
    return 1u;
}

#if defined(ARCH_XTENSA)
static void comp_start_ble(void);
static u32 s_erase_after_ble;
#endif

/* Called only after validating CMD_FACTORY_RESET. A serial/ARM/C6 reply
 * reflects the erase result. S3 must first ACK over the live BLE transport:
 * that ACK is acceptance; the serial log reports completion or failure. */
u32 app_companion_begin_reset(void) {
#if defined(ARCH_XTENSA)
    u32 connected = hal_ble_is_connected();
    if (connected) {
        void (*bstop)(void) = (void (*)(void))mc_weak_ptr((void *)hal_ble_stop);
        if (!bstop) return ERR_CODE_BAD_STATE;
        if (g_comp_cli_non_serial) {
            static const u8 msg[] = "Factory reset: pending BLE disconnect\r\n";
            app_rt_serial_log_cb(msg, sizeof(msg) - 1u);
            s_erase_after_ble = 1u;
            return 0u;
        }
        bstop();
        if (hal_ble_is_connected()) return ERR_CODE_BAD_STATE;
    }
#endif
    if (comp_factory_erase_flash()) return 0u;
#if defined(ARCH_XTENSA)
    if (connected) comp_start_ble();
#endif
    return ERR_CODE_FILE_IO_ERROR;
}

#if defined(ARCH_XTENSA)
static u32 comp_finish_ble_reset(void) {
    if (!s_erase_after_ble) return 1u;
    s_erase_after_ble = 0u;
    if (!hal_ble_is_connected() && comp_factory_erase_flash()) {
        static const u8 done[] = "Factory reset: OK\r\n";
        app_rt_serial_log_cb(done, sizeof(done) - 1u);
        return 1u;
    }
    static const u8 err[] = "ERR: factory reset incomplete; reboot cancelled\r\n";
    app_rt_serial_log_cb(err, sizeof(err) - 1u);
    g_cli_prefs.erase_req = 0u;
    if (!hal_ble_is_connected()) comp_start_ble();
    return 0u;
}
#endif

static void comp_mcui_poll_save(u32 force) {
    if (g_cli_prefs.erase_req) return;
    comp_identity_poll_save(force);
    comp_contacts_poll_save(force);
    PowerSaveState *ps = (PowerSaveState *)mc_weak_ptr(&g_ps_state);
    if (ps && ps->prefs_dirty != 0u) {
        ps->prefs_dirty = 0u;
        g_comp_gps_dirty = 1u;
    }
    if (force == 0u && !app_plat_can_bg_flash()) return;
    comp_channels_poll_save(force);
    const FlashOps *fl = comp_flash_ops();
    u8 *scr = app_plat_scratch_4k();
    u32 base = 0u;
    u32 can4k = comp_store_writable(0x4000u, &base, NULL);
#ifdef MC_ALERT_FEATURE
    if (g_cli_prefs.prefs_dirty == 0u && can4k) {
        mc_alert_store_poll(&g_node_state, fl, base, scr);
    }
#endif
    if (g_comp_gps_dirty == 0u && g_cli_prefs.prefs_dirty == 0u) return;
    u32 now_ms = hal_millis();
    if (force != 0u) {
        g_comp_persist_retry.fail_streak   = 0u;
        g_comp_persist_retry.next_retry_ms = now_ms;
        g_comp_ui_retry.fail_streak        = 0u;
        g_comp_ui_retry.next_retry_ms      = now_ms;
    }
    if (g_cli_prefs.prefs_dirty != 0u) {
        hal_wdt_feed();
        if (app_plat_is_sim()) {
            g_cli_prefs.prefs_dirty = 0u;
        } else if (can4k) {
            mc_companion_flush_prefs(&g_node_state, fl, base, scr, now_ms,
                                     &g_comp_persist_retry, app_rt_serial_log_cb);
        }
    }
    if (g_comp_gps_dirty == 0u) return;
    if (app_plat_is_sim()) {
        g_comp_gps_dirty = 0u;
        return;
    }
    if (force == 0u && g_comp_ui_retry.fail_streak != 0u &&
        (i32)(now_ms - g_comp_ui_retry.next_retry_ms) < 0) {
        return;
    }

    u8 buf[8];
    mc_wr_le32(buf, UI_PREFS_MAGIC);
    buf[4] = 2u;
    u8 f = (u8)((g_comp_gps_en & 1u)
              | ((g_comp_ui_show_clock & 1u) << 1)
              | ((g_comp_screen_mode & 3u) << 2)
              | ((g_node_state.flags & NODE_FLAG_POWERSAVING) ? 0x10u : 0u));
    buf[5] = f;
    buf[6] = (u8)g_node_state.tz_quarter_hrs;
    buf[7] = 0u;

    u32 ui_ok = 0u;
    u32 a = 0u, b = 0u;
    if (comp_active_store_lent() == 0u && app_plat_ui_prefs_addrs(&a, &b)) {
        ui_ok = mc_storage_save_pair_safe(comp_flash_ops(), a, b, buf, 8u);
    }
    if (ui_ok != 0u) {
        g_comp_gps_dirty = 0u;
        g_comp_ui_retry.fail_streak   = 0u;
        g_comp_ui_retry.next_retry_ms = 0u;
    } else {
        comp_retry_backoff(&g_comp_ui_retry, now_ms, "ui");
    }
}

static u32 comp_flush_ble_bonds(u32 force) {
    if (g_cli_prefs.erase_req) return 0u;
    const u8 *bptr = NULL;
    u32 blen = hal_ble_take_bonds_dirty(&bptr);
    if (blen > 0u && bptr != NULL) {
        if (blen > sizeof(g_ble_bonds_pend_buf)) blen = (u32)sizeof(g_ble_bonds_pend_buf);
        memcpy(g_ble_bonds_pend_buf, bptr, blen);
        g_ble_bonds_pend_len = blen;
        g_ble_bonds_retry_ms = 0u;
    }
    if (g_ble_bonds_pend_len == 0u) return 1u;
    u32 ba = 0u, bb = 0u;
    if (!app_plat_ble_bonds_addrs(&ba, &bb)) {
        g_ble_bonds_retry_ms = hal_millis() + 5000u;
        return 0u;
    }
    if (force == 0u && g_ble_bonds_retry_ms != 0u &&
        (i32)(hal_millis() - g_ble_bonds_retry_ms) < 0) {
        return 0u;
    }
    hal_wdt_feed();
    const FlashOps *fl = comp_flash_ops();
    u32 ok = mc_storage_save_pair_safe(fl, ba, bb, g_ble_bonds_pend_buf, g_ble_bonds_pend_len);
#if !MC_HAS_WIFI
    if (g_comp_mcrs_lent == 0u && g_comp_mcrs_base != 0u) {
        ok &= mc_storage_save_pair_safe(fl, g_comp_mcrs_base + 0x8000u, g_comp_mcrs_base + 0x9000u,
                                        g_ble_bonds_pend_buf, g_ble_bonds_pend_len);
    }
#endif
    hal_wdt_feed();
    if (ok != 0u) {
        g_ble_bonds_pend_len = 0u;
        g_ble_bonds_retry_ms = 0u;
    } else {
        g_ble_bonds_retry_ms = hal_millis() + 5000u;
        mc_stats_note_err_event();
        static const u8 msg[] = "ERR: flash save failed (ble bonds), retry in 5s\r\n";
        app_rt_serial_log_cb(msg, sizeof(msg) - 1u);
    }
    return ok;
}

/* ============================================================================
 * BLE Start / Stop / Config Sync / Status
 * ============================================================================ */
static void comp_start_ble(void) {
    if (app_plat_is_sim()) return;
    app_plat_ble_pre_start();
    u32 pin = app_plat_ble_pin_default(g_comp_ble_pin);
    u32 ba = 0u, bb = 0u;
#if MC_HAS_SW_BLE
    const u8 *nm = (g_comp_ble_name[0] != 0u) ? g_comp_ble_name : g_node_state.node_name;
    u32 blen = 0u;
    if (app_plat_ble_bonds_addrs(&ba, &bb)) {
        i32 n = mc_storage_load_pair_safe(app_plat_flash_ops(), ba, bb, g_ble_bonds_buf, 200u);
        /* Never decode RS's 41-byte records as FW's 50-byte records.
         * Leave the flash record alone; fresh pairing can replace it. */
        if (n > 0) blen = mc_rs_s3_bond_len((u32)n);
    }
    g_ble_last_pin = pin;
    app_rt_strlcpy(g_ble_last_name, (const char *)nm, sizeof(g_ble_last_name));
    hal_ble_start(nm, pin, blen ? g_ble_bonds_buf : NULL, blen, 0u);
#else
    if (app_plat_ble_bonds_addrs(&ba, &bb)) {
        i32 bl = mc_storage_load_pair_safe(app_plat_flash_ops(), ba, bb, app_plat_scratch_4k(), 256u);
        if (bl >= 50) {
            if (bl > 200) bl = 200;
            g_comp_bonds_len = (u32)bl;
            memcpy(g_comp_bonds_buf, app_plat_scratch_4k(), (u32)bl);
        }
    }
    hal_ble_start(g_node_state.node_name, pin, g_comp_bonds_buf, g_comp_bonds_len, 0u);
#endif
    g_app_ble_active = 1u;
}

void role_stop_ble(void) {
    if (g_app_ble_active == 0u) return;
    if (!app_plat_is_sim()) {
        app_plat_ble_stop_quiesce(8u, 5u);
        hal_ble_stop();
    }
    g_app_ble_active = 0u;
}

static void comp_sync_ble_cfg(void) {
    if (g_app_ble_active == 0u) return;
#if !MC_HAS_SW_BLE
    if (g_comp_pin_dirty != 0u) {
        g_comp_pin_dirty = 0u;
        hal_ble_set_pin(app_plat_ble_pin_default(g_comp_ble_pin));
    }
    if (g_comp_name_dirty != 0u) {
        g_comp_name_dirty = 0u;
        hal_ble_update_name(g_node_state.node_name, 0u);
    }
#else
    u32 pin = app_plat_ble_pin_default(g_comp_ble_pin);
    if (pin != g_ble_last_pin) {
        g_ble_last_pin = pin;
        hal_ble_set_pin(pin);
    }
    const u8 *nm = (g_comp_ble_name[0] != 0u) ? g_comp_ble_name : g_node_state.node_name;
    u32 diff = 0u;
    for (u32 i = 0u; i < 31u; i++) {
        if (nm[i] != g_ble_last_name[i]) { diff = 1u; break; }
        if (nm[i] == 0u) break;
    }
    if (diff) {
        app_rt_strlcpy(g_ble_last_name, (const char *)nm, sizeof(g_ble_last_name));
        hal_ble_update_name(nm, 0u);
    }
#endif
}

u32 app_ble_format_status(u8 *out, u32 cap) {
    u32 pos = 0u;
    if (g_app_ble_active == 0u) {
        mc_buf_puts(out, cap, &pos, "> ble=off");
        return pos;
    }
    u32 conn = hal_ble_is_connected();
    u32 pin  = app_plat_ble_pin_default(g_comp_ble_pin);
    mc_buf_puts(out, cap, &pos, conn ? "> ble=on (connected) pin=" : "> ble=on (advertising) pin=");
    if (pin == 0u || pin == BLE_PIN_RANDOM) {
        mc_buf_puts(out, cap, &pos, "random (on screen)");
    } else {
        u32 lo = 0u;
        u32 hi = mc_udivmod32(pin, 1000u, &lo);
        mc_buf_put_3dig(out, cap, &pos, hi);
        mc_buf_put_3dig(out, cap, &pos, lo);
    }
    return pos;
}

/* ============================================================================
 * Role Callbacks: UI, Binary Frames, BLE Poll, Radio RX, Ticks & Shutdown
 * ============================================================================ */
u8 role_get_screen_mode(u8 *out_dirty) {
    *out_dirty = g_comp_screen_dirty;
    g_comp_screen_dirty = 0u;
    return g_comp_screen_mode;
}

void role_on_ui_render_pre(u32 now_ms) {
#if MC_HAS_DISPLAY
    if (g_ui_msg_count != g_ui_msg_lit) {
        g_ui_msg_lit = g_ui_msg_count;
        if (g_comp_screen_mode == UI_MODE_AUTO && g_ui_st.mode == UI_MODE_AUTO) {
            mc_ui_wake(&g_ui_st, now_ms);
        }
    }
#else
    (void)now_ms;
#endif
}

#if MC_HAS_DISPLAY
static void comp_toggle_gps(void) {
    g_gps_cli_cfg.flags &= (u8)~COMP_GPS_FLAG_BOOT_PROBE;
    if (g_ui_gps_valid == 0xFFu) {
        g_ui_gps_valid = 0u;
        g_comp_gps_en = 1u;
        g_gps_cli_cfg.enabled = 1u;
        g_gps_cli_cfg.hw_on   = 1u;
        g_gps_cli_cfg.win_start_ms = hal_millis();
        g_gps_cli_cfg.fix_at_ms    = 0u;
    } else {
        g_ui_gps_valid = 0xFFu;
        g_ui_gps_sats  = 0u;
        g_comp_gps_en = 0u;
        g_gps_cli_cfg.enabled = 0u;
        g_gps_cli_cfg.hw_on   = 0u;
        g_gps_cli_cfg.flags  &= (u8)~0x02u;
    }
    g_comp_gps_dirty = 1u;
    g_cli_prefs.prefs_dirty = 1u;
}
#endif

void role_on_ui_action(u32 act, u32 now_ms) {
#if MC_HAS_DISPLAY
    if (act == 2u) {
        mc_ui_msg_next();
    } else if (act == 5u) {
        comp_toggle_gps();
    } else if (act == 6u) {
        u32 res = mc_fwpull_ui_ota_press(&g_node_state, &g_ota_sess, now_ms);
        if (res == 2u) {
#if MC_HAS_WIFI
            app_plat_ota_request_ready_reboot();
#else
            comp_apply_pending_ota();
#endif
        }
    } else if (act == 7u) {
        g_node_state.flags |= (u16)app_plat_comp_adv_flags_on_ui();
        mc_companion_note_advert(&g_node_state);
    }
#else
    (void)act; (void)now_ms;
#endif
}

static void comp_post_cmd_sync(void) {
    comp_sync_ble_cfg();
    if (g_node_state.flags & NODE_FLAG_RADIO_DIRTY) {
        (void)mc_radio_apply_pending(&g_node_state, mc_radio_init, mc_radio_set_rx);
    }
    comp_flush_pending_tx();
}

#if MC_HAS_WIFI
/* The runtime reserves its replay slot before dispatch, so a destructive
 * SYNC_NEXT_MESSAGE read always has space for its complete response. */
static u32 comp_tcp_dispatch(const u8 *in, u32 len, u8 *out) {
    if (!in) return mc_companion_handle_tcp(&g_node_state, NULL, 0u, NULL);
    comp_flush_pending_tx();
    if (len >= 8u && in[0] == COMP_FRAME_IN) comp_note_explicit_gps_cmd(in + 3u, len - 3u);
    else comp_note_explicit_gps_cmd(in, len);
    u32 n = mc_companion_handle_tcp(&g_node_state, in, len, out);
    (void)mc_comp_txq_capture_pending(&g_comp_txq, &g_node_state, &g_comp_tx_pkt);
    comp_post_cmd_sync();
    if (g_node_state.flags & NODE_FLAG_ADVERT) comp_send_advert();
    return n;
}
#endif

static u32 comp_force_save(u32 for_reboot) {
    return role_force_save(for_reboot);
}

void comp_apply_pending_ota(void) {
    static u32 retry_at;
    if (app_plat_ota_pending() == 0u) return;
    if (g_cli_prefs.erase_req != 0u ||
        (retry_at != 0u && (i32)(hal_millis() - retry_at) < 0)) return;
#if MC_HAS_WIFI
    hal_delay_ms(100u);
#endif
    if (!comp_force_save(1u)) {
        retry_at = hal_millis() + 3000u;
        if (!retry_at) retry_at = 1u;
        return;
    }
    retry_at = 0u;
    (void)app_plat_ota_apply_now();
}

void role_on_ota_post(u8 op, u32 now_ms) {
    if (op != REQ_TYPE_OTA_DATA || (mc_ota_get_received_cnt(&g_ota_sess) & 15u) == 0u) {
        app_rt_refresh_ui(now_ms);
    }
    comp_apply_pending_ota();
}

void role_on_bin_frame(const u8 *body, u32 plen, u32 link, u32 now_ms) {
    if (plen == 0u) return;
    g_comp_reply_link = link;
    comp_flush_pending_tx();

    u8 op = body[0];
#if defined(MC_ALERT_FEATURE) && !MC_HAS_SW_BLE
    if (link == APP_LINK_BLE && op == CMD_SYNC_NEXT_MESSAGE &&
        mc_alert_repeat_minutes && mc_alert_queue_waiting()) {
        mc_alert_ble_sync_request(hal_millis(), hal_ble_try_notify);
        return;
    }
#endif
    if (link == APP_LINK_BLE && op == CMD_SYNC_NEXT_MESSAGE && plen <= COMP_MAX_FRAME_SIZE) {
        mc_companion_ble_sync_request(now_ms, hal_ble_send_frame);
        return;
    }
    if (link == APP_LINK_SERIAL && op == CMD_SYNC_NEXT_MESSAGE && plen <= COMP_MAX_FRAME_SIZE) {
        (void)mc_companion_send_next_msg(comp_serial_send_body);
        if (g_comp_ui_badge_dirty != 0u) {
            g_comp_ui_badge_dirty = 0u;
            app_rt_refresh_ui(hal_millis());
        }
        return;
    }

    /* 1. Binary OTA (0xF0..0xF6) */
    if (op >= REQ_TYPE_OTA_BEGIN && op <= REQ_TYPE_OTA_MANIFEST) {
        u32 n = app_rt_ota_dispatch(op, body + 1, plen - 1u, g_frm_out + 3, 256u,
                                    (link == APP_LINK_BLE) ? "BLE" : "USB", now_ms);
        if (n > 0u) comp_wrap_and_reply(n);
        role_on_ota_post(op, now_ms);
        return;
    }

    /* 2. Alert Focus (BLE only) */
#if defined(MC_ALERT_FEATURE) && MC_ALERT_HAS_PIEZO
    if (link == APP_LINK_BLE && op == MCEP_OPCODE && plen >= 2u &&
        body[1] == MCEP_SUB_ALERT_FOCUS) {
        u32 n = mc_alert_focus_command(&g_node_state, body, plen, g_frm_out + 3, 244u);
        if (n) comp_wrap_and_reply(n);
        return;
    }
#endif

    /* 3. Platform BLE ATT/SMP tunnel */
    {
        u32 tn = 0u;
        if (app_plat_ble_tunnel_dispatch(op, body, plen, now_ms, g_frm_out + 3, &tn, 1u) != 0u) {
            comp_wrap_and_reply(tn);
            comp_flush_pending_tx();
            return;
        }
    }

    /* 4. MCRS v3 (0x70) on Wi-Fi/SW-BLE boards */
#if MC_HAS_WIFI
    if (op == MCEP_OPCODE) {
        u32 n = mc_mcep_handle_cmd(&g_node_state, body, plen, g_frm_out + 3, 256u);
        comp_wrap_and_reply(n);
        comp_flush_pending_tx();
        return;
    }
#endif

    /* 5. Standard Companion v14 (+ MCRS v3 on SoftDevice boards) */
    comp_note_explicit_gps_cmd(body, plen);
    g_comp_cli_non_serial = (link == APP_LINK_BLE) ? 1u : 0u;
    g_comp_active_link    = (link == APP_LINK_BLE) ? COMP_LINK_BLE : COMP_LINK_SERIAL;
    u32 out_len = mc_companion_handle_frame(&g_node_state, g_frm_in, plen + 3u, g_frm_out, 260u);
    g_comp_cli_non_serial = 0u;
    g_comp_active_link    = COMP_LINK_SERIAL;
    (void)mc_comp_txq_capture_pending(&g_comp_txq, &g_node_state, &g_comp_tx_pkt);
    if (out_len > 0u) {
        comp_send_reply(g_frm_out, out_len);
        comp_post_cmd_sync();
        if (g_comp_screen_dirty != 0u || g_comp_ui_badge_dirty != 0u) {
            g_comp_ui_badge_dirty = 0u;
            app_rt_refresh_ui(hal_millis());
        }
    }
}

void role_on_cli_line(const u8 *line, u32 len, u32 now_ms) {
    (void)line; (void)len; (void)now_ms;
}

void role_on_ble_disconnect(void) {
#ifdef MC_ALERT_FEATURE
    mc_alert_clear_focus();
#if !MC_HAS_SW_BLE
    g_comp_ble_sync_pending = 0u;
#endif
#endif
    mc_companion_ble_sync_cancel();
    mc_companion_cancel_iter(COMP_LINK_BLE);
}

/* The phone just left (S3: nothing was written to flash while it was connected).
 * Flush everything that was deferred now, in one burst behind the flash guard
 * (advertising held off until 300 ms after the last write), instead of letting an
 * auto-reconnecting phone land in the middle of a later save and fail with 0x3E. */
static void comp_flush_after_disconnect(void) {
    if (!g_app_plat.ble_blocks_flash || g_cli_prefs.erase_req || g_ota_sess.state != 0u ||
        app_plat_ota_pending() || !app_plat_can_bg_flash()) return;
    (void)comp_flush_ble_bonds(1u);
    comp_mcui_poll_save(1u);
}

u32 role_poll_ble(u32 now_ms) {
    if (g_app_ble_active == 0u) return 0u;
    u32 did_work = 0u;
    hal_ble_poll(now_ms);
    if (app_plat_ble_epoch_changed() != 0u) {
        mc_companion_ble_sync_cancel();
        mc_companion_cancel_iter(COMP_LINK_BLE);
    }
    {
        static u8 s_ble_was_conn;
        u32 conn_now = hal_ble_is_connected() ? 1u : 0u;
        if (s_ble_was_conn && !conn_now) comp_flush_after_disconnect();
        s_ble_was_conn = (u8)conn_now;
    }
    if (!hal_ble_is_connected()) {
        role_on_ble_disconnect();
    }
#ifdef MC_ALERT_FEATURE
#if !MC_HAS_SW_BLE
    mc_alert_repeat_tick(&g_node_state, hal_ble_alert_has_link());
    if (mc_alert_ble_sync_poll(now_ms, hal_ble_try_notify)) return 1u;
#elif MC_ALERT_HAS_PIEZO
    mc_alert_repeat_tick(&g_node_state, hal_ble_is_connected());
#endif
#endif
    if (mc_companion_ble_sync_poll(now_ms, hal_ble_send_frame)) return 1u;
    if (app_plat_ble_ui_redraw() != 0u) {
        app_rt_refresh_ui(now_ms);
    }

    if (app_plat_can_bg_flash() != 0u) {
        (void)comp_flush_ble_bonds(0u);
    }

    for (;;) {
        /* F-COMP-002/B6: defer BLE RX while the USB frame assembler owns g_frm_in. */
        if (g_frm_state != 0u) break;
        if (app_plat_ble_tx_ready() == 0u) break;
#if !MC_HAS_SW_BLE
        u32 n = hal_ble_recv_frame(g_frm_in + 3, 244u);
        if (n == 0u) break;
        did_work = 1u;
        g_frm_in[0] = COMP_FRAME_IN;
        g_frm_in[1] = (u8)(n & 0xFFu);
        g_frm_in[2] = (u8)(n >> 8);
        role_on_bin_frame(g_frm_in + 3, n, APP_LINK_BLE, now_ms);
        mc_powersave_note_activity(now_ms, 1500u);
#ifdef MC_ALERT_FEATURE
        if (g_comp_ble_sync_pending) break;
#endif
        if (g_comp_ble_msg_sync_pending) break;
#else
        u32 plen = hal_ble_recv_frame(g_ble_rx_frame, 256u);
        if (plen == 0u) break;
        did_work = 1u;
        mc_powersave_note_activity(now_ms, 3000u);
        u8 op = g_ble_rx_frame[0];

#if defined(MC_ALERT_FEATURE) && MC_ALERT_HAS_PIEZO
        if (op == MCEP_OPCODE && plen >= 2u && g_ble_rx_frame[1] == MCEP_SUB_ALERT_FOCUS) {
            u32 n = mc_alert_focus_command(&g_node_state, g_ble_rx_frame, plen, g_ble_tx_frame, 244u);
            if (n > 0u) hal_ble_send_frame(g_ble_tx_frame, n);
            continue;
        }
#endif
        if (op >= REQ_TYPE_OTA_BEGIN && op <= REQ_TYPE_OTA_MANIFEST) {
            u32 n = app_rt_ota_dispatch(op, g_ble_rx_frame + 1, plen - 1u, g_ble_tx_frame, 256u, "BLE", now_ms);
            if (n > 0u) hal_ble_send_frame(g_ble_tx_frame, n);
            if (app_plat_comp_needs_1hz_ui_poll() != 0u &&
                (op != REQ_TYPE_OTA_DATA || (mc_ota_get_received_cnt(&g_ota_sess) & 15u) == 0u)) {
                app_rt_refresh_ui(now_ms);
            }
            hal_ble_poll(hal_millis());
        } else if (op == MCEP_OPCODE) {
            comp_flush_pending_tx();
            u32 n = mc_mcep_handle_cmd(&g_node_state, g_ble_rx_frame, plen, g_ble_tx_frame, 256u);
            if (n > 0u) hal_ble_send_frame(g_ble_tx_frame, n);
            comp_flush_pending_tx();
        } else if (plen <= COMP_MAX_FRAME_SIZE) {
            comp_flush_pending_tx();
            if (op == CMD_SYNC_NEXT_MESSAGE) {
                mc_companion_ble_sync_request(now_ms, hal_ble_send_frame);
                if (g_comp_ble_msg_sync_pending) break;
                continue;
            }
            g_frm_in[0] = COMP_FRAME_IN;
            g_frm_in[1] = (u8)(plen & 0xFFu);
            g_frm_in[2] = (u8)(plen >> 8);
            memcpy(g_frm_in + 3, g_ble_rx_frame, plen);
            comp_note_explicit_gps_cmd(g_ble_rx_frame, plen);
            g_comp_cli_non_serial = 1u;
            g_comp_active_link    = COMP_LINK_BLE;
            u32 n = mc_companion_handle_frame(&g_node_state, g_frm_in, plen + 3u, g_frm_out, 260u);
            g_comp_cli_non_serial = 0u;
            g_comp_active_link    = COMP_LINK_SERIAL;
            (void)mc_comp_txq_capture_pending(&g_comp_txq, &g_node_state, &g_comp_tx_pkt);
            if (n >= 4u) hal_ble_send_frame(g_frm_out + 3, n - 3u);
            comp_post_cmd_sync();
            if (g_node_state.flags & NODE_FLAG_ADVERT) comp_send_advert();
        }
#endif
    }
    if (g_comp_ui_badge_dirty != 0u) {
        g_comp_ui_badge_dirty = 0u;
        app_rt_refresh_ui(hal_millis());
    }
    return did_work;
}

void role_apply_ble_req(u32 now_ms) {
    u8 req = g_cli_prefs.ble_apply_req;
    if (req == 0u) return;
    g_cli_prefs.ble_apply_req = 0u;
    if (req == 1u) {
        if (g_app_ble_active == 0u) comp_start_ble();
        else hal_ble_set_pin(app_plat_ble_pin_default(g_comp_ble_pin)); /* lifts a pairing lockout */
        g_comp_screen_dirty = 1u;
        app_rt_refresh_ui(now_ms);
    } else if (req == 2u) {
        role_stop_ble();
        g_comp_screen_dirty = 1u;
        app_rt_refresh_ui(now_ms);
    }
}

void role_ble_watch(u32 now_ms) {
#if MC_HAS_SW_BLE
    u32 enabled = g_app_ble_active && g_rptr_ble_en &&
                  !g_cli_prefs.erase_req && !g_low_batt_sleep_req &&
                  !g_comp_explicit_save_req &&
                  !(g_node_state.flags & (NODE_FLAG_REBOOT | NODE_FLAG_POWEROFF)) &&
                  g_ui_ota_state != OTA_UI_RECEIVING &&
                  g_ui_ota_state != OTA_UI_VERIFYING;
    u32 defer = (g_frm_state != 0u || g_line_len != 0u) ? 1u : 0u;
    const u8 *name = (g_comp_ble_name[0] != 0u) ? g_comp_ble_name : g_node_state.node_name;
    u32 pin = app_plat_ble_pin_default(g_comp_ble_pin);
    app_plat_ble_watch(now_ms, enabled, defer, name, pin, 0u,
                       g_ble_bonds_buf, (u32)sizeof(g_ble_bonds_buf),
                       g_ble_last_name, (u32)sizeof(g_ble_last_name), &g_ble_last_pin);
#else
    (void)now_ms;
#endif
}

void role_on_radio_rx(const u8 *raw, u32 raw_len, i8 snr, u8 rssi, u32 now_ms) {
    if (!raw) return;
    g_last_rx_ms = now_ms;
    g_rx_seen = 1u;

    /* Emit PUSH_CODE_LOG_RX_DATA (0x88) BEFORE SeenTable dedup so repeater echoes reach app */
    if (raw_len <= 173u) {
        g_frm_out[0] = COMP_FRAME_OUT;
        g_frm_out[1] = (u8)(raw_len + 3u);
        g_frm_out[2] = 0u;
        g_frm_out[3] = PUSH_CODE_LOG_RX_DATA;
        g_frm_out[4] = (u8)snr;
        g_frm_out[5] = (u8)(-(i32)rssi);
        memcpy(g_frm_out + 6, raw, raw_len);
        comp_send_push(g_frm_out, raw_len + 6u);
    }

    if (!mc_packet_parse(raw, raw_len, &g_pkt)) {
        mc_stats_note_rx_err(&g_node_state);
        return;
    }
    g_pkt.snr = snr;
    g_pkt.rssi = rssi;

    u8 orig_plen = g_pkt.path_len;
    u32 route_act = mc_mesh_route_rx(&g_node_state, &g_pkt);
    if (route_act == ROUTE_DROP) return;
    u8 fwd_plen = g_pkt.path_len;
    g_pkt.path_len = orig_plen;

    u32 ui_dirty = 0u;
    u32 consumed = 0u;

    if (mc_fwpull_rx_response(&g_node_state, &g_ota_sess, &g_pkt, now_ms) != 0u) {
        ui_dirty = 1u;
        consumed = 1u;
    }

#if MC_HAS_WIFI
    u8 ptype = (u8)((g_pkt.header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    u32 ts_res = consumed ? 0u : mc_timesync_rx_packet(&g_node_state, &g_pkt);
    if (ts_res != 0u) {
        if (ts_res == 2u) ui_dirty = 1u;
        if (ptype == MC_PT_GRP_DATA || ptype == MC_PT_RESPONSE || ptype == MC_PT_PATH) {
            consumed = 1u;
        }
    }
    if (!consumed && ptype == MC_PT_TXT_MSG && g_pkt.payload_len >= 6u) {
        mc_flood_guard_check(g_flood_guard, 1u, now_ms, g_pkt.payload, 0u);
    }
#endif

    if (!consumed) {
        u32 push_len = mc_companion_rx_packet(&g_node_state, &g_pkt, g_frm_out, &g_ack_pkt);
        if (push_len > 0u) {
            comp_send_push(g_frm_out, push_len);
            ui_dirty = 1u;
        } else if (g_comp_ts_dirty != 0u) {
            g_comp_ts_dirty = 0u;
            ui_dirty = 1u;
        }

        if (g_ack_pkt.payload_len != 0u) {
            if ((g_node_state.flags & (NODE_FLAG_REBOOT | NODE_FLAG_POWEROFF)) != 0u) {
                /* Flush remote CLI reply before the main loop executes reboot/poweroff. */
                if (!app_plat_is_sim() && g_comp_ack_delay_ms != 0u) {
                    u32 d = g_comp_ack_delay_ms;
                    if (d > MC_CLI_REPLY_DELAY_MS) d = MC_CLI_REPLY_DELAY_MS;
                    hal_delay_ms(d);
                }
                comp_tx_packet(&g_ack_pkt);
                g_ack_pkt.payload_len = 0u;
            } else if (mc_comp_txq_push_ack(&g_comp_txq, &g_ack_pkt, now_ms,
                                            g_comp_ack_delay_ms, g_comp_multi_acks) != 0u &&
                       g_comp_ack_delay_ms == 0u) {
                comp_flush_pending_tx();
            }
        }
    }

    if (!consumed && route_act >= ROUTE_FORWARD_FLOOD && g_comp_rx_consumed == 0u) {
        g_pkt.path_len = fwd_plen;
#if !MC_HAS_WIFI
        hal_delay_ms(50u);
#endif
        comp_tx_packet(&g_pkt);
    }

    if (ui_dirty) {
        app_rt_refresh_ui(hal_millis());
    }
}

/* Share the existing tick. Do not wake the device, stop BLE or hold up
 * shutdown just to persist an approximate clock. */
static void comp_clock_poll(u32 now_ms, u32 shutting_down) {
    u32 base;
    if (!mc_companion_clock_due(&g_node_state, now_ms) || g_cli_prefs.erase_req ||
        g_batt_low_streak || g_low_batt_sleep_req || app_plat_ota_pending() ||
        g_ota_sess.state != 0u || !app_plat_can_bg_flash() ||
        !comp_store_writable(0x8000u, &base, NULL)) return;
    if (!shutting_down && (g_comp_txq.count || (g_node_state.flags & NODE_FLAG_TX_PENDING) ||
        app_rt_radio_is_rx(now_ms))) return;
    hal_wdt_feed();
    mc_companion_checkpoint_clock(&g_node_state, comp_flash_ops(), base,
                                  app_plat_scratch_4k(), now_ms);
    hal_wdt_feed();
}

void role_tick_1hz(u32 now_ms) {
    comp_clock_poll(now_ms, 0u);
    app_rt_gps_1hz_tick(now_ms);
    if (app_plat_comp_needs_1hz_ui_poll() == 0u) {
        app_rt_refresh_ui(now_ms);
    }
}

void role_tick_loop(u32 now_ms, u32 *active_net) {
    (void)active_net;
    comp_mcui_poll_save(0u);

    /* Stream next CMD_GET_CONTACTS iterator frame strictly to its owning link */
    if (g_comp_contact_iter != 0u) {
        if (g_comp_iter_owner == COMP_LINK_BLE) {
            if (hal_ble_is_connected() == 0u) {
                mc_companion_cancel_iter(COMP_LINK_BLE);
            } else if (hal_ble_tx_has_room() != 0u) {
                (void)mc_companion_poll_iter_for_link(COMP_LINK_BLE, g_frm_out, comp_iter_send_ble);
            }
#if MC_HAS_WIFI
        } else if (g_comp_iter_owner == COMP_LINK_TCP) {
            (void)mc_companion_poll_iter_for_link(COMP_LINK_TCP, g_frm_out, mc_wifi_rt_comp_send);
#endif
        } else {
            (void)mc_companion_poll_iter_for_link(COMP_LINK_SERIAL, g_frm_out, hal_serial_try_write);
        }
    }

    mc_companion_ota_check_poll(&g_node_state);
    /* Both producers advance their retry state when they emit. Do not
     * poll them unless capture can admit another non-ACK packet. */
    if ((g_node_state.flags & NODE_FLAG_TX_PENDING) == 0u &&
        !mc_comp_txq_non_ack_full(&g_comp_txq)) {
        if (mc_fwpull_poll(&g_node_state, &g_ota_sess, now_ms, &g_comp_tx_pkt) != 0u) {
            g_node_state.flags |= NODE_FLAG_TX_PENDING;
        } else if (mc_timesync_poll(&g_node_state, &g_comp_tx_pkt) != 0u) {
            g_node_state.flags |= NODE_FLAG_TX_PENDING;
        }
    }

    if (g_comp_ts_dirty != 0u || g_comp_screen_dirty != 0u) {
        g_comp_ts_dirty = 0u;
        app_rt_refresh_ui(now_ms);
    }

    mc_companion_periodic_advert_poll(&g_node_state, now_ms, &g_pkt, comp_periodic_inhibited());
    comp_flush_pending_tx();
    comp_send_advert();

    if (g_comp_explicit_save_req != 0u) {
        g_comp_explicit_save_req = 0u;
        if ((g_node_state.flags & NODE_FLAG_REBOOT) == 0u) (void)role_force_save(0u);
    }
}

void role_poll_save(u32 now_ms, u32 force) {
    (void)now_ms;
    comp_mcui_poll_save(force);
}

u32 role_force_save(u32 for_reboot) {
    if (for_reboot && g_cli_prefs.erase_req != 0u) {
        u32 stopped = 0u;
        (void)app_plat_ble_quiesce_for_save(1u, 1u, &stopped);
        return 1u;
    }
    PowerSaveState *ps = (PowerSaveState *)mc_weak_ptr(&g_ps_state);
    u32 ps_dirty = (ps && ps->prefs_dirty != 0u) ? 1u : 0u;
#ifdef MC_ALERT_FEATURE
    u32 alert_dirty = mc_alert_store_is_pending();
#else
    u32 alert_dirty = 0u;
#endif
    u32 any_dirty = (g_comp_identity_dirty != 0u) || (g_comp_contacts_dirty != 0u) ||
                    (g_comp_channels_dirty != 0u) || (g_cli_prefs.prefs_dirty != 0u) ||
                    (g_comp_gps_dirty != 0u) || (ps_dirty != 0u) || (alert_dirty != 0u) ||
                    (g_ble_bonds_pend_len != 0u);
    u32 ble_stopped = 0u;
    if (!app_plat_ble_quiesce_for_save(for_reboot, any_dirty, &ble_stopped)) return 0u;

    if (for_reboot) comp_clock_poll(hal_millis(), 1u);
    u32 bonds_ok = 1u;
    if (!any_dirty && !for_reboot) return 1u;
    bonds_ok = comp_flush_ble_bonds(1u);
    if (!any_dirty) {
        if (!bonds_ok) {
            static const u8 msg[] = "ERR: companion settings not saved\r\n";
            app_rt_serial_log_cb(msg, sizeof(msg) - 1u);
            if (ble_stopped && g_rptr_ble_en != 0u) comp_start_ble();
        }
        return bonds_ok;
    }
    comp_mcui_poll_save(1u);

    ps_dirty = (ps && ps->prefs_dirty != 0u) ? 1u : 0u;
#ifdef MC_ALERT_FEATURE
    alert_dirty = mc_alert_store_is_pending();
#else
    alert_dirty = 0u;
#endif
    u32 clean = (bonds_ok != 0u) && (g_comp_identity_dirty == 0u) &&
                (g_comp_contacts_dirty == 0u) && (g_comp_channels_dirty == 0u) &&
                (g_cli_prefs.prefs_dirty == 0u) && (g_comp_gps_dirty == 0u) &&
                (ps_dirty == 0u) && (alert_dirty == 0u) && (g_ble_bonds_pend_len == 0u);
    if (!clean) {
        static const u8 msg[] = "ERR: companion settings not saved\r\n";
        app_rt_serial_log_cb(msg, sizeof(msg) - 1u);
    }
    if (ble_stopped && (!clean || !for_reboot) && g_rptr_ble_en != 0u) comp_start_ble();
    return clean;
}

u32 role_factory_reset(void) {
#if defined(ARCH_XTENSA)
    return comp_finish_ble_reset();
#else
    return 1u;
#endif
}

void role_on_before_poweroff(u32 now_ms) {
    (void)now_ms;
    (void)comp_flush_ble_bonds(1u);
    comp_mcui_poll_save(1u);
}

void role_on_before_reboot(void) { comp_reboot(); }

u32 role_is_busy(u32 now_ms, u32 *out_arm_ms, u32 *out_arm_alert_hold) {
    (void)now_ms;
    u32 busy = (g_comp_txq.count != 0u) || (g_comp_contact_iter != 0u) ||
               ((g_node_state.flags & (NODE_FLAG_TX_PENDING | NODE_FLAG_ADVERT | NODE_FLAG_RADIO_DIRTY)) != 0u);
    u32 ms = 1000u;
#ifdef MC_ALERT_FEATURE
    u32 alert_wait = mc_alert_wait(hal_millis());
    if (alert_wait && alert_wait < ms) ms = alert_wait;
#if !MC_HAS_SW_BLE
    if (g_comp_ble_sync_pending && g_frm_state == 0u) *out_arm_alert_hold = 1u;
#endif
#else
    (void)out_arm_alert_hold;
#endif
    *out_arm_ms = ms;
    return busy;
}

/* ============================================================================
 * Role Boot Callbacks
 * ============================================================================ */
void role_init_defaults(NodeState *n) {
#if MC_HAS_WIFI
    mc_wifi_rt_comp_bind(comp_tcp_dispatch);
#endif
    n->advert_loc_policy = ADVERT_LOC_NONE; /* Companion location is opt-in */
    n->role              = MC_ADV_TYPE_CHAT;
    n->max_hops          = 64u;
    n->tx_delay_factor   = 10u;
    n->flags             = (u16)((u16)MC_DEFAULT_PATH_HASH_MODE << NODE_FLAG_HASH_MODE_SHIFT);
    g_comp_hash_mode     = MC_DEFAULT_PATH_HASH_MODE;
    g_rptr_wifi_en       = 1u;
    g_rptr_ble_en        = 1u;

    /* Keep Companion GPS custom var, UI status, and periodic-GPS hardware config
     * synchronized on a fresh boot before MCRS/MCUI storage is loaded.
     * Arm the <=5s NMEA auto-detect probe so boards without an external GNSS module
     * automatically shut GPS off and enter deep idle downclocking cleanly. */
    u8 gps_def = (g_board_desc.hw_caps & HW_CAP_GPS) ? 1u : 0u;
    g_comp_gps_en         = gps_def;
    g_ui_gps_valid        = gps_def ? 0u : 0xFFu;
    g_ui_gps_sats         = 0u;
    g_gps_cli_cfg.enabled = gps_def;
    g_gps_cli_cfg.hw_on   = gps_def;
    if (gps_def) g_gps_cli_cfg.flags |= COMP_GPS_FLAG_BOOT_PROBE;
    else         g_gps_cli_cfg.flags &= (u8)~COMP_GPS_FLAG_BOOT_PROBE;

    const char *def_name = (n->board_id == BOARD_T096) ? "ommesh-T096"
                         : (MC_HAS_WIFI && g_board_desc.name_ptr) ? g_board_desc.name_ptr
                         : "MeshCore-Comp";
    app_rt_strlcpy(n->node_name, def_name, sizeof(n->node_name));
}

static u32 comp_sanitize_dirty_headers(const FlashOps *fl, u32 base, u8 *scratch_4k) {
    if (!fl || !fl->read || !fl->erase || !scratch_4k) return 0u;
    /* Clean dirty sectors across the 6 small pair slots [0x0000..0xC000):
     * Identity, Prefs, Channels, Clock, Bonds, Layout. Blank sectors are skipped. */
    for (u32 off = 0u; off < 0xC000u; off += OTA_SECTOR_SIZE) {
        hal_wdt_feed();
        if (fl->read(fl->ctx, base + off, scratch_4k, OTA_SECTOR_SIZE) != MC_FL_OK) return 0u;
        u32 dirty = 0u;
        for (u32 i = 0u; i < OTA_SECTOR_SIZE; ++i) {
            if (scratch_4k[i] != 0xFFu) { dirty = 1u; break; }
        }
        if (dirty && !mc_storage_erase_verified(fl, base + off)) return 0u;
    }
    return 1u;
}

u32 role_load_storage(NodeState *n, const FlashOps *fl, u8 *scratch_4k) {
    mc_ack_table_init(NULL);
#if MC_HAS_WIFI
    mc_flood_guard_init(g_flood_guard);
#endif
    u32 loaded = 1u;
    if (fl != NULL) {
        loaded = app_plat_comp_load_mcrs(n);
    }
    g_comp_ota_policy.board_id = mc_ota_get_board(&g_ota_sess);
    mc_ota_sync_active_policy((const ReleasePolicy *)&g_comp_ota_policy);

    if (loaded != 1u) {
        app_plat_comp_legacy_id_fallback(n);
        u32 nb = 0u, ns = 0u;
        if (g_comp_mcrs_base == 0u && app_plat_comp_init_native_id_addr(&nb, &ns)) {
            const FlashOps *cfl = comp_flash_ops();
            u8 *scr = scratch_4k ? scratch_4k : app_plat_scratch_4k();
            u8 mcrs_id[96], rb[96];
            memcpy(mcrs_id, n->prv_key, 64u);
            memcpy(mcrs_id + 64u, n->pub_key, 32u);
            if (comp_sanitize_dirty_headers(cfl, nb, scr) &&
                mc_storage_save_pair_safe(cfl, nb, nb + 0x1000u, mcrs_id, 96u) &&
                mc_storage_load_pair_safe(cfl, nb, nb + 0x1000u, rb, 96u) == 96 &&
                memcmp(rb, mcrs_id, 96u) == 0) {
                g_comp_mcrs_base = nb;
                g_comp_mcrs_size = ns;
                g_comp_mclg_off  = 0u;
#ifdef MC_ALERT_FEATURE
                mc_alert_store_native(1u);
#endif
            }
        }
    }

    comp_mcui_load();
    if (!g_gps_cli_cfg.enabled) {
        g_gps_cli_cfg.flags &= (u8)~COMP_GPS_FLAG_BOOT_PROBE;
    }
    return loaded;
}

void role_on_boot_ready(NodeState *n, u32 now_ms, u32 trial_boot, u32 radio_ok) {
    if (!app_plat_is_sim() && g_board_desc.disp_type != DISP_TYPE_NONE &&
        g_board_desc.btn_pin != BDESC_PIN_NONE) {
        g_ui_ota_prompt_en = 1u;
    }
    g_comp_screen_dirty = 1u;
    app_rt_refresh_ui(now_ms);

    app_plat_ota_confirm(trial_boot, radio_ok);
    if (radio_ok && trial_boot != 2u) {
        app_plat_comp_lnt_take_back(n);
    }
    app_rt_radio_set_rx();

    app_plat_ota_prime_running_info();
    if (g_rptr_ble_en != 0u) {
        comp_start_ble();
        g_comp_screen_dirty = 1u;
        app_rt_refresh_ui(hal_millis());
    }

    memset(&g_comp_persist_retry, 0, sizeof(g_comp_persist_retry));
    memset(&g_comp_ui_retry, 0, sizeof(g_comp_ui_retry));
    memset(&g_comp_channel_retry, 0, sizeof(g_comp_channel_retry));
    memset(&g_comp_id_retry, 0, sizeof(g_comp_id_retry));
    mc_comp_txq_init(&g_comp_txq);
    mc_comp_txq_bind_duty(&g_comp_txq, g_duty_st);

    mc_fwpull_init(now_ms, 0u);
    {
        u8 has_rb = (g_board_desc.hw_caps & HW_CAP_OTA_ROLLBACK) ? 1u : 0u;
        u8 outc   = (u8)app_plat_boot_outcome(trial_boot);
        mc_fwpull_set_boot_outcome(outc, has_rb);
    }
    mc_powersave_init(now_ms);
}
