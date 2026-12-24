/* ============================================================================
 * MeshCore Shared Freestanding C — Repeater Role Module (`role_*`)
 *
 * ZERO #if ARCH_* and ZERO #if TARGET_BOARD_*!
 * Implements direct link-time role_* callbacks invoked by app_runtime.c.
 * ============================================================================ */
#include "app_runtime.h"
#include "mc_rx_delay.h"
#include "mc_net.h"
#if MC_HAS_WIFI
#include "mc_spooler.h"
#endif

extern Packet g_rptr_ts_tx_pkt __attribute__((weak));
extern u32  g_rptr_ts_tx_ready __attribute__((weak));
extern u8   g_rptr_screen_mode;
extern u8   g_rptr_screen_dirty;
extern u8   g_rptr_hash_dirty;

extern u32  mc_repeater_cli(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap);
extern u32  mc_repeater_rx_admin_pkt(NodeState *node, const Packet *pkt, Packet *out_reply, Packet *out_ack);
extern u32  mc_mcep_handle_cmd(NodeState *node, const u8 *in, u32 in_len, u8 *out, u32 out_cap);
extern void mc_mcep_queue_reset(void);
extern u32  mc_pass_throttle_check(const NodeState *node, u32 now_ms, u32 is_fail);
extern u32  mc_timesync_rx_packet(NodeState *node, const Packet *pkt);
extern u32  mc_timeserve_poll(const NodeState *node, Packet *out_pkt) __attribute__((weak));
extern u32  mc_repeater_flush_dirty_force(NodeState *node, PowerSaveState *ps,
                                          const FlashOps *fl, u32 data_base, u8 *scratch_4k,
                                          u32 now_ms, McPersistRetry *retry,
                                          void (*log_write)(const u8 *buf, u32 len));

/* ============================================================================
 * Repeater-Only State (BSS)
 * ============================================================================ */
static Packet         g_reply_pkt    __attribute__((aligned(4)));
static u8             g_cli_resp[1280] __attribute__((aligned(4)));
static McRoomState    g_room_state;
static McBridgeState  g_bridge;
static McTxQueue      g_txq;
static McRxDelayQueue g_rx_delay;
static McPersistRetry g_persist_retry;
static u32            g_ble_ota_until;
static u32            g_net_reboot_at_ms;
static u32            g_rptr_reply_link;
static u32            g_last_adv_ms;
static u32            g_adv_last_rtc;
static u32            g_adv_sent_boot;
static u32            g_adv_defer_until_ms;
static u32            g_ble_cur_pin;
static u32            g_ble_cur_is_ota;
static u8             g_rep_bonds[RPTR_BONDS_MAX_LEN] __attribute__((aligned(4)));
static u32            g_rep_bonds_len;
static u32            g_rep_bonds_retry_ms;
static u8             g_rep_bonds_loaded;
static u8             g_rep_bonds_save;
static u32            g_bridge_en;
static u8             g_boot_seed[MC_SEED_SIZE];

#if MC_HAS_SW_BLE
static u8             g_ble_rx_frame[264] __attribute__((aligned(4)));
static u8             g_ble_tx_frame[264] __attribute__((aligned(4)));
#endif

/* ============================================================================
 * Role Identity & Radio TX Helpers
 * ============================================================================ */
u32 role_led_allowed(void) {
    return ((g_node_state.flags & NODE_FLAG_LED_OFF) == 0u) ? 1u : 0u;
}

void role_on_serial_byte(u32 now_ms) {
    if (g_net_reboot_at_ms != 0u) {
        u32 dl = now_ms + 3000u;
        g_net_reboot_at_ms = (dl != 0u) ? dl : 1u;
    }
}

static u32 rep_tx_resend_busy_cb(void) {
    return mc_radio_channel_active(mc_stats_get_noise_floor());
}

static u32 rep_tx_send_cr_cb(const u8 *buf, u32 len, u8 cr) {
    u32 rc = cr ? app_rt_radio_tx_cr(buf, len, cr) : app_rt_radio_tx(buf, len);
#if MC_HAS_WIFI
    if (rc == 0u) {
        i32 (*mp)(const u8 *, u32, u32) = (i32 (*)(const u8 *, u32, u32))mc_weak_ptr((void *)mc_wifi_rt_mqtt_push);
        if (mp) (void)mp(buf, len, (1u << 16));
    }
#endif
    return rc;
}

static u32 rep_tx_send_cb(const u8 *buf, u32 len) {
    return rep_tx_send_cr_cb(buf, len, 0u);
}

static void rep_tx_rx_cb(void) { app_rt_radio_set_rx(); }

static const McTxOps g_rep_tx_ops = {
    mc_dutycycle_allow_x1000,
    mc_radio_cad,
    rep_tx_send_cb,
    rep_tx_rx_cb,
    app_rt_led_set,
    app_rt_serial_log_cb,
};

static void rep_send_v14(const u8 *frame, u32 body_len) {
    if (body_len == 0u) return;
    if (g_rptr_reply_link != 0u) {
        hal_ble_send_frame(frame + 3, body_len);
        return;
    }
    u8 *f = (u8 *)frame;
    f[0] = COMP_FRAME_OUT;
    f[1] = (u8)(body_len & 0xFFu);
    f[2] = (u8)(body_len >> 8);
    hal_serial_write(f, body_len + 3u);
}

static void rep_tx_packet_raw(const Packet *pkt, u32 check_duty, u32 check_cad) {
    i32 n = mc_packet_encode(pkt, g_radio_buf);
    if (n <= 0) return;
    u32 len = (u32)n;
    u32 air = mc_radio_airtime_ms(&g_node_state.radio, len);
    u32 now_ms = hal_millis();

    {
        u8 hash8[MC_MAX_HASH_SIZE];
        mc_packet_hash(pkt, hash8);
        u32 seen_cap = g_node_state.seen_size;
        if (seen_cap == 0u) seen_cap = g_rptr_seen_size;
        if (seen_cap < RPTR_SEEN_MIN || seen_cap > RPTR_SEEN_MAX) seen_cap = RPTR_SEEN_MIN;
        mc_seen_check_add_cap(&g_node_state.seen, hash8, seen_cap);
    }

    mc_cli_prefs_ensure_init();
    u32 do_cad = (check_cad != 0u && g_cli_prefs.cad_enabled != 0u) ? 1u : 0u;
    u32 do_lbt = (check_cad != 0u) ? 1u : 0u;
    u32 af_x1000 = 0u;
    if (check_duty) {
        af_x1000 = mc_rptr_get_af_x1000();
        if (do_lbt) {
            u32 wait_ms = mc_dutycycle_allow_x1000(g_duty_st, now_ms, 0u, af_x1000);
            if (wait_ms != 0u) {
                if (wait_ms <= 4000u) {
                    u8 qf = (u8)(MC_TXQ_FLAG_CHECK_DUTY | (check_cad ? MC_TXQ_FLAG_CHECK_CAD : 0u));
                    mc_rptr_log_tx_skip(app_rt_serial_log_cb, "duty_q", wait_ms);
                    mc_txq_enqueue(&g_txq, &g_node_state, pkt, NULL, now_ms, wait_ms, qf, app_rt_serial_log_cb);
                    return;
                }
                mc_stats_note_err_event();
                mc_rptr_log_tx_skip(app_rt_serial_log_cb, "duty", wait_ms);
                return;
            }
        }
    }

    if (do_lbt) {
        u32 busy = app_rt_radio_is_rx(now_ms);
        if (!busy && g_cli_prefs.int_thresh != 0u) {
            i16 nf = mc_stats_get_noise_floor();
            if (nf < 0) {
                i32 rssi = app_rt_radio_rssi();
                if (rssi < 0 && rssi > (i32)nf + (i32)g_cli_prefs.int_thresh) busy = 1u;
            }
        }
        if (!busy && do_cad) busy = app_rt_radio_cad();
        if (busy != 0u) {
            u32 backoff = (1u + mc_umod32(now_ms ^ (u32)pkt->payload[0] ^ g_node_state.tx_count, 3u)) * 120u;
            u8 qf = (u8)(MC_TXQ_FLAG_CHECK_CAD | (check_duty ? MC_TXQ_FLAG_CHECK_DUTY : 0u));
            mc_rptr_log_tx_skip(app_rt_serial_log_cb, "cad_busy", backoff);
            mc_txq_enqueue(&g_txq, &g_node_state, pkt, NULL, now_ms, backoff, qf, app_rt_serial_log_cb);
            return;
        }
    }

    if (check_duty) {
        u32 wait_ms = mc_dutycycle_allow_x1000(g_duty_st, now_ms, air, af_x1000);
        if (wait_ms != 0u) {
            if (wait_ms <= 4000u) {
                u8 qf = (u8)(MC_TXQ_FLAG_CHECK_DUTY | (check_cad ? MC_TXQ_FLAG_CHECK_CAD : 0u));
                mc_rptr_log_tx_skip(app_rt_serial_log_cb, "duty_q", wait_ms);
                mc_txq_enqueue(&g_txq, &g_node_state, pkt, NULL, now_ms, wait_ms, qf, app_rt_serial_log_cb);
                return;
            }
            mc_stats_note_err_event();
            mc_rptr_log_tx_skip(app_rt_serial_log_cb, "duty", wait_ms);
            return;
        }
    }

    app_rt_led_set(1u);
    u32 rc = app_rt_radio_tx(g_radio_buf, len);
    app_rt_radio_set_rx();
    app_rt_led_set(0u);
    if (rc == 0u) {
        g_node_state.tx_count++;
        mc_stats_note_tx_packet(pkt, air);
        mc_rptr_log_tx_ok(app_rt_serial_log_cb, pkt, len, air, 0u);
#if MC_HAS_WIFI
        i32 (*mp)(const u8 *, u32, u32) = (i32 (*)(const u8 *, u32, u32))mc_weak_ptr((void *)mc_wifi_rt_mqtt_push);
        if (mp) (void)mp(g_radio_buf, len, (1u << 16));
#endif
    } else {
        mc_stats_note_err_event();
        mc_rptr_log_tx_fail(app_rt_serial_log_cb, "radio", rc);
    }
}

static void rep_send_advert(u32 force_direct) {
    if (!mc_advert_build_packet(&g_node_state, &g_pkt)) return;
    if (force_direct) {
        g_pkt.header = (u8)((g_pkt.header & (u8)~MC_PH_ROUTE_MASK) | MC_ROUTE_DIRECT);
    }
    rep_tx_packet_raw(&g_pkt, 1u, 1u);
}

/* ============================================================================
 * BLE Control & CLI Helpers
 * ============================================================================ */
/* Bonds must outlive a reboot: new pairings need the PIN on the screen or, without a screen,
 * the first 15 minutes, and a phone that is already paired must not depend on either. */
static void rep_bonds_take(void) {
    const u8 *p = NULL;
    u32 n = hal_ble_take_bonds_dirty(&p);
    /* Pairings of an open window ("fw ble open", PIN 0) end with that window */
    if (n == 0u || n > sizeof(g_rep_bonds) || !p || g_ble_cur_pin == 0u) return;
    memcpy(g_rep_bonds, p, n);
    g_rep_bonds_len      = n;
    g_rep_bonds_loaded   = 1u;
    g_rep_bonds_save     = 1u;
    g_rep_bonds_retry_ms = 0u;
}

static void rep_bonds_flush(u32 force) {
    rep_bonds_take();
    u32 base = app_plat_rptr_store_base();
    if (g_rep_bonds_save == 0u || g_cli_prefs.erase_req != 0u || app_plat_is_sim() || base == 0u) return;
    if (force == 0u && g_rep_bonds_retry_ms != 0u && (i32)(hal_millis() - g_rep_bonds_retry_ms) < 0) return;
    if (app_plat_can_bg_flash() == 0u) {
        if (force == 0u) return;    /* the flash is blocked until the phone disconnects */
        role_stop_ble();
    }
    hal_wdt_feed();
    if (mc_repeater_save_bonds(app_plat_flash_ops(), base, g_rep_bonds, g_rep_bonds_len) != 0u) {
        g_rep_bonds_save = 0u;
    } else {
        g_rep_bonds_retry_ms = (hal_millis() + 5000u) | 1u;
        mc_stats_note_err_event();
    }
    hal_wdt_feed();
}

/* The store was erased: nothing kept in RAM may bring the old phones back. */
static void rep_bonds_drop(void) {
    g_rep_bonds_len    = 0u;
    g_rep_bonds_save   = 0u;
    g_rep_bonds_loaded = 1u;
    g_ble_cur_pin      = 0u;
}

static void rep_start_ble(u32 pin, u32 is_ota, u32 until_ms) {
    rep_bonds_take();
    if (g_rep_bonds_loaded == 0u && !app_plat_is_sim() && app_plat_rptr_store_base() != 0u) {
        g_rep_bonds_len    = mc_repeater_load_bonds(app_plat_flash_ops(), app_plat_rptr_store_base(), g_rep_bonds);
        g_rep_bonds_loaded = 1u;
    }
    app_plat_ble_pre_start();
    app_rt_ble_pair_window_open(hal_millis());
    g_ble_cur_pin    = pin;
    g_ble_cur_is_ota = is_ota;
    u32 ok = hal_ble_start(g_node_state.node_name, pin, g_rep_bonds_len ? g_rep_bonds : NULL,
                           g_rep_bonds_len, is_ota);
    if (ok != 0u || MC_HAS_SW_BLE) {
        g_app_ble_active = 1u;
        g_ble_ota_until  = until_ms;
    }
}

void role_stop_ble(void) {
    if (g_app_ble_active == 0u && g_ble_ota_until == 0u) return;
    app_plat_ble_stop_quiesce(8u, 5u);
    rep_bonds_take();
    hal_ble_stop();
    g_app_ble_active = 0u;
    g_ble_ota_until  = 0u;
}

static u32 rep_ble_deadline(u32 now_ms, u32 dur_ms) {
    u32 dl = now_ms + dur_ms;
    return (dl == 0u || dl == 0xFFFFFFFFu) ? 1u : dl;
}

/* 0 or BLE_PIN_RANDOM: a new PIN per pairing on the screen; otherwise the board default. */
static u32 rep_ble_pin(void) {
    return app_plat_ble_pin_default(0u);
}

static void rep_put_ble_pin(u8 *resp, u32 cap, u32 *pos) {
    u32 pin = rep_ble_pin();
    if (pin == 0u || pin == BLE_PIN_RANDOM) mc_buf_puts(resp, cap, pos, "on screen");
    else                                    mc_buf_put_u32(resp, cap, pos, pin);
    if (pin == (u32)BLE_PIN_DEFAULT && g_ble_default_pin_closed != 0u) {
        mc_buf_puts(resp, cap, pos, " (new pairing closed, use 'ble on')");
    }
}

/* Returns 1 when the PIN is shown on the screen instead of being the board default. */
u32 app_start_ble_ota(u32 no_pin, u32 now_ms) {
    u32 pin = no_pin ? 0u : rep_ble_pin();
    rep_start_ble(pin, 1u, rep_ble_deadline(now_ms, 900000u));
    return (!no_pin && (pin == 0u || pin == BLE_PIN_RANDOM)) ? 1u : 0u;
}

void role_apply_ble_req(u32 now_ms) {
    (void)now_ms;
    u8 req = g_cli_prefs.ble_apply_req;
    if (req == 0u) return;
    g_cli_prefs.ble_apply_req = 0u;
    if (req == 1u) {
        rep_start_ble(rep_ble_pin(), 0u, 0xFFFFFFFFu);
    } else if (req == 2u) {
        role_stop_ble();
    } else if (req == 3u) {     /* "ble forget" */
        u32 was_on = g_app_ble_active;
        role_stop_ble();
        rep_bonds_drop();
        if (!app_plat_is_sim() && app_plat_rptr_store_base() != 0u &&
            mc_repeater_erase_bonds(app_plat_flash_ops(), app_plat_rptr_store_base()) == 0u) {
            app_rt_serial_puts("ERR: BLE bonds not erased, repeat 'ble forget'\r\n");
        }
        if (was_on) rep_start_ble(rep_ble_pin(), 0u, 0xFFFFFFFFu);
    }
}

void role_on_ble_disconnect(void) {}

void role_ble_watch(u32 now_ms) {
    u32 enabled = g_app_ble_active && !g_cli_prefs.erase_req && !g_low_batt_sleep_req &&
                  !(g_node_state.flags & (NODE_FLAG_REBOOT | NODE_FLAG_POWEROFF)) &&
                  g_ui_ota_state == 0u;
    u32 defer = (g_frm_state != 0u || g_line_len != 0u) ? 1u : 0u;
    app_plat_ble_watch(now_ms, enabled, defer, g_node_state.node_name,
                       g_ble_cur_pin, g_ble_cur_is_ota,
                       g_ble_cur_pin ? g_rep_bonds : NULL, (u32)sizeof(g_rep_bonds), NULL, 0u, NULL);
}

static u32 rep_handle_ble_cli(const u8 *cmd, u32 len, u32 now_ms, u8 *resp, u32 cap) {
    u32 pos = 0u;
    if (app_rt_eq_str(cmd, len, "ble on")) {
        rep_start_ble(rep_ble_pin(), 0u, 0xFFFFFFFFu);
        mc_buf_puts(resp, cap, &pos, "OK BLE ON  PIN: ");
        rep_put_ble_pin(resp, cap, &pos);
        return pos;
    }
    if (app_rt_eq_str(cmd, len, "ble off")) {
        g_cli_prefs.ble_apply_req = 2u;
        mc_buf_puts(resp, cap, &pos, "OK BLE OFF");
        return pos;
    }
    if (app_rt_eq_str(cmd, len, "ble forget")) {
        g_cli_prefs.ble_apply_req = 3u;
        mc_buf_puts(resp, cap, &pos, "OK all paired phones removed");
        return pos;
    }
    if (app_rt_eq_str(cmd, len, "ble status")) {
        if (g_app_ble_active == 0u) {
            mc_buf_puts(resp, cap, &pos, "> ble=off");
            return pos;
        }
        mc_buf_puts(resp, cap, &pos, hal_ble_is_connected() ? "> ble=on (connected) pin="
                                                            : "> ble=on (advertising) pin=");
        rep_put_ble_pin(resp, cap, &pos);
        return pos;
    }
#if !MC_HAS_SW_BLE
    if (app_rt_eq_str(cmd, len, "fw ble") || app_rt_eq_str(cmd, len, "ble")) {
        rep_start_ble(rep_ble_pin(), 1u, rep_ble_deadline(now_ms, 300000u));
        mc_buf_puts(resp, cap, &pos, "OK BLE 300s PIN: ");
        rep_put_ble_pin(resp, cap, &pos);
        return pos;
    }
#else
    if (app_rt_has_pfx(cmd, len, "ble diag")) {
        static const char k_hex[] = "0123456789ABCDEF";
        u32 w[4] = {0u, 0u, 0u, 0u};
        hal_ble_diag(w);
        mc_buf_puts(resp, cap, &pos, "BLE ");
        for (u32 i = 0u; i < 4u; i++) {
            if (i > 0u) mc_buf_putc(resp, cap, &pos, ' ');
            for (u32 j = 0u; j < 8u; j++) {
                mc_buf_putc(resp, cap, &pos, (u8)k_hex[(w[i] >> (28u - j * 4u)) & 0xFu]);
            }
        }
        return pos;
    }
    if (app_rt_has_pfx(cmd, len, "fw ble open")) {
        rep_start_ble(0u, 1u, rep_ble_deadline(now_ms, 300000u));
        mc_buf_puts(resp, cap, &pos, "OK - BLE OTA window active");
        return pos;
    }
    if (app_rt_has_pfx(cmd, len, "fw ble stop")) {
        g_cli_prefs.ble_apply_req = 2u;
        mc_buf_puts(resp, cap, &pos, "OK - BLE stopped");
        return pos;
    }
    if (app_rt_has_pfx(cmd, len, "fw ble")) {
        rep_start_ble(rep_ble_pin(), 1u, rep_ble_deadline(now_ms, 300000u));
        mc_buf_puts(resp, cap, &pos, "OK - BLE OTA window active");
        return pos;
    }
#endif
    return 0u;
}

/* ============================================================================
 * Shutdown / Storage Flush
 * ============================================================================ */
static void rep_flush_all_before_shutdown(void) {
    rep_bonds_flush(1u);
    mc_repeater_acl_ts_poll(0u, 1u);
    PowerSaveState *ps = (PowerSaveState *)mc_weak_ptr(&g_ps_state);
    u8 pd = ps ? ps->prefs_dirty : 0u;
    u8 any_dirty = pd | g_rptr_hash_dirty | g_cli_prefs.prefs_dirty |
                   g_cli_prefs.regions_dirty | g_cli_prefs.identity_dirty |
                   g_cli_prefs.acl_dirty | g_cli_prefs.erase_req;
    if (any_dirty == 0u && !(g_node_state.flags & MC_RPTR_CLOCK_DIRTY)) return;

    u32 mcrs_base = app_plat_rptr_store_base();
    if (app_plat_is_sim() || mcrs_base == 0u) return;

    /* Stop BLE first on platforms where connected BLE blocks SPI flash erase */
    if (!app_plat_can_bg_flash()) role_stop_ble();

    const FlashOps *fl = app_plat_flash_ops();
    if ((pd | g_rptr_hash_dirty | g_cli_prefs.prefs_dirty) != 0u) {
        mc_ota_sync_active_policy((const ReleasePolicy *)&g_rptr_ota_policy);
    }
    u32 erased = g_cli_prefs.erase_req;
    (void)mc_repeater_flush_dirty_force(&g_node_state, ps, fl, mcrs_base, app_plat_scratch_4k(),
                                        hal_millis(), &g_persist_retry, app_rt_serial_log_cb);
    if (erased != 0u && g_cli_prefs.erase_req == 0u) rep_bonds_drop();
}

void role_poll_save(u32 now_ms, u32 force) {
    if (force) { rep_flush_all_before_shutdown(); return; }
    rep_bonds_flush(0u);
    mc_repeater_acl_ts_poll(now_ms, 0u);
    PowerSaveState *ps = (PowerSaveState *)mc_weak_ptr(&g_ps_state);
    u8 pd = ps ? ps->prefs_dirty : 0u;
    u8 any_dirty = pd | g_rptr_hash_dirty | g_cli_prefs.prefs_dirty |
                   g_cli_prefs.regions_dirty | g_cli_prefs.identity_dirty |
                   g_cli_prefs.acl_dirty | g_cli_prefs.erase_req;
    if (any_dirty == 0u && !(g_node_state.flags & MC_RPTR_CLOCK_DIRTY)) return;
    u32 mcrs_base = app_plat_rptr_store_base();
    if (!app_plat_can_bg_flash() || mcrs_base == 0u) return;

    if ((pd | g_rptr_hash_dirty | g_cli_prefs.prefs_dirty) != 0u) {
        mc_ota_sync_active_policy((const ReleasePolicy *)&g_rptr_ota_policy);
    }
    u32 erased = g_cli_prefs.erase_req;
    (void)mc_repeater_flush_dirty(&g_node_state, ps, app_plat_flash_ops(), mcrs_base,
                                  app_plat_scratch_4k(), now_ms, &g_persist_retry, app_rt_serial_log_cb);
    if (erased != 0u && g_cli_prefs.erase_req == 0u) rep_bonds_drop();
}

u32  role_force_save(u32 for_reboot)       { (void)for_reboot; return 1u; }
#if defined(ARCH_ARM)
u32 app_repeater_erase_legacy(const FlashOps *fl, u32 mcrs_base) {
    u32 flash_base = g_board_desc.flash_data_addr;
    if (flash_base != 0u && flash_base != mcrs_base) {
        for (u32 off = 0u; off < 16384u; off += 4096u)
            if (!mc_storage_erase_verified(fl, flash_base + off)) return 0u;
    }
    return 1u;
}
#endif

u32  role_factory_reset(void)              { return 1u; }
void role_on_before_poweroff(u32 now_ms)   { (void)now_ms; rep_flush_all_before_shutdown(); }
void role_on_before_reboot(void)           { rep_flush_all_before_shutdown(); }

/* ============================================================================
 * UI, Binary Frames, Text CLI, BLE Poll & Radio RX Callbacks
 * ============================================================================ */
u8 role_get_screen_mode(u8 *out_dirty) {
    *out_dirty = g_rptr_screen_dirty;
    g_rptr_screen_dirty = 0u;
    return g_rptr_screen_mode;
}

void role_on_ui_render_pre(u32 now_ms) { (void)now_ms; }

void role_on_ui_action(u32 act, u32 now_ms) {
    if (act == 5u) {
        rep_start_ble(rep_ble_pin(), 1u, rep_ble_deadline(now_ms, 300000u));
    }
#if MC_HAS_WIFI
    else if (act == 6u && g_spool_server.needs_format != 0u) {
        rep_start_ble(rep_ble_pin(), 1u, rep_ble_deadline(now_ms, 300000u));
    }
#endif
}

void role_on_ota_post(u8 op, u32 now_ms) {
    if (op != REQ_TYPE_OTA_DATA || (mc_ota_get_received_cnt(&g_ota_sess) & 15u) == 0u) {
        app_rt_refresh_ui(now_ms);
    }
    if (app_plat_ota_pending() != 0u) {
        rep_flush_all_before_shutdown();
        (void)app_plat_ota_apply_now();
    }
}

static u32 rep_build_device_info(u8 *dst82) {
    memset(dst82, 0, 82u);
    dst82[0] = RESP_CODE_DEVICE_INFO;
    dst82[1] = 14u;
    app_plat_rptr_device_info(dst82);
    dst82[80] = (u8)(g_node_state.flags & 1u);
    dst82[81] = (u8)((g_node_state.flags >> NODE_FLAG_HASH_MODE_SHIFT) & 3u);
    return 82u;
}

void role_on_bin_frame(const u8 *body, u32 plen, u32 link, u32 now_ms) {
    if (plen == 0u) return;
    g_rptr_reply_link = link;
    u8 op = body[0];

    /* 1. Binary OTA (0xF0..0xF6) */
    if (op >= REQ_TYPE_OTA_BEGIN && op <= REQ_TYPE_OTA_MANIFEST) {
        u32 n = app_rt_ota_dispatch(op, body + 1, plen - 1u, g_frm_out + 3, 256u,
                                    (link == APP_LINK_BLE) ? "BLE" : "USB", now_ms);
        if (n > 0u) rep_send_v14(g_frm_out, n);
        role_on_ota_post(op, now_ms);
        return;
    }

    /* 2. CMD_DEVICE_QUERY (22) */
    if (op == CMD_DEVICE_QUERY) {
        u32 n = rep_build_device_info(g_frm_out + 3);
        rep_send_v14(g_frm_out, n);
        return;
    }

    /* 3. MCRS v3 (0x70) */
    if (op == MCEP_OPCODE) {
        u32 n = mc_mcep_handle_cmd(&g_node_state, body, plen, g_frm_out + 3, 256u);
        rep_send_v14(g_frm_out, n);
        return;
    }

    /* 4. Platform BLE ATT/SMP tunnel */
    {
        u32 ble_ok = (g_app_ble_active != 0u) &&
                     (g_ble_ota_until == 0xFFFFFFFFu || (i32)(g_ble_ota_until - now_ms) > 0);
        u32 tn = 0u;
        if (app_plat_ble_tunnel_dispatch(op, body, plen, now_ms, g_frm_out + 3, &tn, ble_ok) != 0u) {
            rep_send_v14(g_frm_out, tn);
            return;
        }
    }

    /* 5. Bridge unwrap ('B') */
    if (op == 'B' && link == APP_LINK_SERIAL) {
        if (mc_bridge_unwrap(&g_bridge, body + 1, plen - 1u, &g_pkt) != 0u) {
            mc_mesh_route_rx(&g_node_state, &g_pkt);
        }
        return;
    }

    /* 6. Text CLI over BLE NUS */
    if (link == APP_LINK_BLE && op >= 0x20u && op <= 0x7Eu) {
        g_rptr_cli_non_serial = 1u;
        u32 n = mc_repeater_cli(&g_node_state, body, plen, g_frm_out + 3, 238u);
        g_rptr_cli_non_serial = 0u;
        if (n > 0u) {
            g_frm_out[3 + n] = '\r';
            g_frm_out[4 + n] = '\n';
            rep_send_v14(g_frm_out, n + 2u);
        }
    }
}

static void rep_serial_reply(const u8 *buf, u32 len) {
    app_rt_serial_puts("  -> ");
    hal_serial_write(buf, len);
    app_rt_serial_puts("\r\n");
}

void role_on_cli_line(const u8 *line, u32 len, u32 now_ms) {
    if (len == 0u) return;

    /* 1. GPS NMEA sentence ($...) */
    if (line[0] == '$') {
        app_rt_handle_nmea(line, len, now_ms, 1u);
        return;
    }

#if MC_HAS_SW_BLE
    /* Raw binary OTA/MCRS/BLE PDUs sent on serial line */
    if (line[0] >= REQ_TYPE_OTA_BEGIN && line[0] <= REQ_TYPE_OTA_MANIFEST) {
        g_ota_req_src = (u8)OTA_SRC_SERIAL;
        u32 n = mc_ota_handle_req(&g_ota_sess, line[0], line + 1, len - 1u, g_cli_resp, 256u);
        if (n > 0u) hal_serial_write(g_cli_resp, n);
        return;
    }
    if (line[0] == MCEP_OPCODE && len >= 2u && line[1] < 0x05u) {
        u32 n = mc_mcep_handle_cmd(&g_node_state, line, len, g_cli_resp, 256u);
        if (n > 0u) hal_serial_write(g_cli_resp, n);
        return;
    }
    if (g_app_ble_active != 0u && line[0] == 0x04u) {
        app_rt_set_ota_src("BLE");
        u32 n = mc_ble_handle_att(&g_ble_host, line + 1, len - 1u, g_cli_resp, 256u);
        if (n > 0u) hal_serial_write(g_cli_resp, n);
        return;
    }
    if (g_app_ble_active != 0u && line[0] == 0x06u) {
        u32 n = mc_ble_handle_smp_no_ll(&g_ble_host, now_ms, line + 1, len - 1u, g_cli_resp, 256u);
        if (n > 0u) hal_serial_write(g_cli_resp, n);
        return;
    }
#endif

    {
        u32 bn = rep_handle_ble_cli(line, len, now_ms, g_cli_resp, (u32)(sizeof(g_cli_resp) - 4u));
        if (bn > 0u) {
            rep_serial_reply(g_cli_resp, bn);
            return;
        }
    }
    if (len == 10u && app_rt_has_pfx(line, len, "fw c")) {
        mc_fwstate_confirm(&g_fw_st);
        static const u8 ok_fw[] = "OK FW CONFIRM";
        rep_serial_reply(ok_fw, sizeof(ok_fw) - 1u);
        return;
    }

    u32 n = 0u;
    if (g_node_state.role == MC_ADV_TYPE_ROOM ||
        app_rt_has_pfx(line, len, "room.") || app_rt_has_pfx(line, len, "room ")) {
        const u8 *arg = app_rt_has_pfx(line, len, "room ") ? (line + 5) : line;
        u32 alen = app_rt_has_pfx(line, len, "room ") ? (len - 5u) : len;
        n = mc_room_cli(&g_room_state, g_node_state.rtc_sec, arg, alen, g_cli_resp, (u32)(sizeof(g_cli_resp) - 4u));
    }
#if MC_HAS_WIFI
    if (n == 0u) {
        u32 (*wcli)(const u8 *, u32, u32, u8 *, u32) =
            (u32 (*)(const u8 *, u32, u32, u8 *, u32))mc_weak_ptr((void *)mc_wifi_rt_cli);
        if (wcli) n = wcli(line, len, now_ms, g_cli_resp, (u32)(sizeof(g_cli_resp) - 4u));
    }
#endif
    if (n == 0u) n = mc_repeater_cli(&g_node_state, line, len, g_cli_resp, (u32)(sizeof(g_cli_resp) - 4u));
    if (n > 0u) {
        rep_serial_reply(g_cli_resp, n);
        if (app_plat_comp_needs_1hz_ui_poll() != 0u &&
            n >= 10u && g_cli_resp[0] == 'O' && g_cli_resp[5] == 'A') {
            g_adv_sent_boot = 1u;
            g_last_adv_ms   = now_ms;
            rep_send_advert(0u);
        }
    }
}

u32 role_poll_ble(u32 now_ms) {
    if (g_app_ble_active == 0u) return 0u;
    if (g_ble_ota_until != 0u && g_ble_ota_until != 0xFFFFFFFFu &&
        (i32)(now_ms - g_ble_ota_until) >= 0 &&
        (!MC_HAS_SW_BLE || hal_ble_is_connected() == 0u)) {
        role_stop_ble();
        return 0u;
    }
    hal_ble_poll(now_ms);
    if (app_plat_ble_ui_redraw() != 0u) app_rt_refresh_ui(now_ms);   /* PIN screen */
    u32 did_work = 0u;
    for (;;) {
        if (app_plat_ble_tx_ready() == 0u) break;
#if !MC_HAS_SW_BLE
        u32 n = hal_ble_recv_frame(g_frm_in + 3, 244u);
        if (n == 0u) break;
        did_work = 1u;
        g_frm_in[0] = COMP_FRAME_IN;
        g_frm_in[1] = (u8)(n & 0xFFu);
        g_frm_in[2] = (u8)(n >> 8);
        role_on_bin_frame(g_frm_in + 3, n, APP_LINK_BLE, now_ms);
        mc_powersave_note_activity(now_ms, 2000u);
#else
        u32 n = hal_ble_recv_frame(g_ble_rx_frame, 256u);
        if (n == 0u) break;
        did_work = 1u;
        u8 op = g_ble_rx_frame[0];
        if (op >= REQ_TYPE_OTA_BEGIN && op <= REQ_TYPE_OTA_MANIFEST) {
            u32 rn = app_rt_ota_dispatch(op, g_ble_rx_frame + 1, n - 1u, g_ble_tx_frame, 256u, "BLE", now_ms);
            if (rn > 0u) hal_ble_send_frame(g_ble_tx_frame, rn);
            if (app_plat_comp_needs_1hz_ui_poll() != 0u) app_rt_refresh_ui(now_ms);
        } else if (op == MCEP_OPCODE) {
            u32 rn = mc_mcep_handle_cmd(&g_node_state, g_ble_rx_frame, n, g_ble_tx_frame, 256u);
            if (rn > 0u) hal_ble_send_frame(g_ble_tx_frame, rn);
        } else {
            while (n > 0u && (g_ble_rx_frame[n - 1u] == '\r' || g_ble_rx_frame[n - 1u] == '\n')) n--;
            if (n == 0u) continue;
            u32 rn = rep_handle_ble_cli(g_ble_rx_frame, n, now_ms, g_ble_tx_frame, 256u);
#if MC_HAS_WIFI
            if (rn == 0u) {
                u32 (*wcli)(const u8 *, u32, u32, u8 *, u32) =
                    (u32 (*)(const u8 *, u32, u32, u8 *, u32))mc_weak_ptr((void *)mc_wifi_rt_cli);
                if (wcli) rn = wcli(g_ble_rx_frame, n, now_ms, g_ble_tx_frame, 256u);
            }
#endif
            if (rn == 0u) {
                g_rptr_cli_non_serial = 1u;
                rn = mc_repeater_cli(&g_node_state, g_ble_rx_frame, n, g_ble_tx_frame, 256u);
                g_rptr_cli_non_serial = 0u;
            }
            if (rn > 0u) hal_ble_send_frame(g_ble_tx_frame, rn);
        }
#endif
    }
    return (!MC_HAS_SW_BLE) ? 1u : did_work;
}

static void rep_process_rx(u32 raw_len, u32 now_ms, bool counted);

void role_on_radio_rx(const u8 *raw, u32 raw_len, i8 snr, u8 rssi, u32 now_ms) {
    if (!raw) {
        mc_rptr_log_rx_err(app_rt_serial_log_cb, (i32)raw_len);
        return;
    }
    i16 rssi_dbm = (rssi != 0u) ? (i16)(-(i32)rssi) : 0;

    u32 parsed = 0u;
    bool bridged = raw_len >= 2u && raw[0] == 0xC0u && raw[1] == 0x3Eu;
    if (bridged) {
        parsed = mc_bridge_unwrap(&g_bridge, raw, raw_len, &g_pkt);
    } else {
        parsed = mc_packet_parse(raw, raw_len, &g_pkt);
#if MC_HAS_WIFI
        if (parsed) {
            i32 (*mp)(const u8 *, u32, u32) = (i32 (*)(const u8 *, u32, u32))mc_weak_ptr((void *)mc_wifi_rt_mqtt_push);
            if (mp) (void)mp(raw, raw_len, ((u32)rssi << 8) | (u8)snr);
        }
#endif
    }
    if (!parsed) {
        mc_stats_note_rx_err(&g_node_state);
        mc_rptr_log_rx_err(app_rt_serial_log_cb, -3);
        return;
    }

    g_pkt.snr  = snr;
    g_pkt.rssi = rssi;
    mc_rptr_log_rx(app_rt_serial_log_cb, &g_pkt, raw_len, rssi_dbm);

    if (!bridged && g_cli_prefs.rx_delay_x1000 &&
        mc_rx_delay_offer(&g_rx_delay, &g_node_state, &g_pkt, raw_len, now_ms,
                          g_cli_prefs.rx_delay_x1000)) return;
    rep_process_rx(raw_len, now_ms, false);
}

static void rep_process_rx(u32 raw_len, u32 now_ms, bool counted) {
    if (mc_txq_cancel_on_rx(&g_txq, &g_node_state, &g_pkt, app_rt_serial_log_cb) == 2u) {
        return;
    }
    u8 rx_hash8[MC_MAX_HASH_SIZE];
    mc_mesh_dedup_hash(&g_pkt, rx_hash8);
    u8 orig_plen = g_pkt.path_len;
    u32 route_act = counted ? mc_mesh_route_counted_rx(&g_node_state, &g_pkt) :
                              mc_mesh_route_rx(&g_node_state, &g_pkt);
    if (route_act == ROUTE_DROP) {
#if MC_HAS_WIFI
        /* Still archive overheard DIRECT DMs whose next-hop is another repeater
         * (never duplicate flood echoes or local admin CLI traffic). */
        if (g_spool_server.enabled != 0u &&
            (g_pkt.header & MC_PH_ROUTE_MASK) >= MC_ROUTE_DIRECT &&
            (orig_plen & MC_PATH_HASH_COUNT_MASK) != 0u) {
            u8 cq = 0u;
            u32 ts = mc_spool_clock_sample(&g_spool_server, &g_node_state, now_ms, &cq);
            mc_spool_enqueue_rx(&g_spool_server, &g_pkt, ts, cq);
        }
#endif
        return;
    }
    u8 fwd_plen = g_pkt.path_len;
    g_pkt.path_len = orig_plen;

    u8 rx_pt = (u8)((g_pkt.header >> MC_PH_TYPE_SHIFT) & MC_PH_TYPE_MASK);
    if (rx_pt == MC_PT_ACK && g_pkt.payload_len >= 4u) {
        if ((orig_plen & MC_PATH_HASH_COUNT_MASK) == 0u || route_act == ROUTE_FORWARD_DIRECT) {
            mc_txq_cancel_final_hop_ack(&g_txq, app_rt_serial_log_cb);
        }
    }

    /* 1. Signed Network Time Sync */
    {
        u32 prev_rtc = g_node_state.rtc_sec;
        mc_timesync_rx_packet(&g_node_state, &g_pkt);
        if (g_node_state.rtc_sec != prev_rtc) g_node_state.flags |= MC_RPTR_CLOCK_DIRTY;
    }

    /* 2. Autonomous Mesh Firmware Puller */
    if (mc_fwpull_rx_response(&g_node_state, &g_ota_sess, &g_pkt, now_ms) != 0u) {
        return;
    }

    /* 3. Over-the-Air Admin Login, CLI, Status/Telemetry/MCRS REQ & Node Discover */
    g_reply_pkt.payload_len = 0u;
    g_ack_pkt.payload_len   = 0u;
    u32 admin_handled = mc_repeater_rx_admin_pkt(&g_node_state, &g_pkt, &g_reply_pkt, &g_ack_pkt);
    if (admin_handled != 0u) {
        if (g_ack_pkt.payload_len != 0u) {
            u8 aq_flags = (u8)(MC_TXQ_FLAG_CHECK_DUTY | MC_TXQ_FLAG_CHECK_CAD);
            u8 ar = g_ack_pkt.header & MC_PH_ROUTE_MASK;
            if (ar == MC_ROUTE_DIRECT || ar == MC_ROUTE_TRANSPORT_DIRECT) {
                mc_txq_enqueue_direct_ack(&g_txq, &g_node_state, &g_ack_pkt, NULL,
                                          now_ms, 200u, aq_flags, app_rt_serial_log_cb);
            } else {
                mc_txq_enqueue(&g_txq, &g_node_state, &g_ack_pkt, NULL,
                               now_ms, 200u, aq_flags, app_rt_serial_log_cb);
            }
            g_ack_pkt.payload_len = 0u;
        }
        if (g_reply_pkt.payload_len != 0u) {
#if MC_HAS_WIFI
            u32 is_spool_rep = g_spool_server.last_reply_was_spool;
            g_spool_server.last_reply_was_spool = 0u;
#else
            u32 is_spool_rep = 0u;
#endif
            if (is_spool_rep != 0u && !app_plat_is_sim()) {
                u8 rh8[8];
                mc_packet_hash(&g_reply_pkt, rh8);
                u32 seen_cap = g_node_state.seen_size;
                if (seen_cap == 0u) seen_cap = g_rptr_seen_size;
                if (seen_cap < RPTR_SEEN_MIN || seen_cap > RPTR_SEEN_MAX) seen_cap = RPTR_SEEN_MIN;
                mc_seen_check_add_cap(&g_node_state.seen, rh8, seen_cap);
                mc_txq_enqueue(&g_txq, &g_node_state, &g_reply_pkt, NULL,
                               now_ms, 60u, (u8)(MC_TXQ_FLAG_CHECK_DUTY | MC_TXQ_FLAG_CHECK_CAD),
                               app_rt_serial_log_cb);
            } else if (rx_pt == MC_PT_CONTROL) {
                /* Discovery answers wait in the queue: a stranger must not stall the main loop */
                mc_txq_enqueue(&g_txq, &g_node_state, &g_reply_pkt, NULL,
                               now_ms, 300u, (u8)(MC_TXQ_FLAG_CHECK_DUTY | MC_TXQ_FLAG_CHECK_CAD),
                               app_rt_serial_log_cb);
            } else {
                if (!app_plat_is_sim()) hal_delay_ms(300u);
                rep_tx_packet_raw(&g_reply_pkt, 1u, 1u);
                /* Space remote-CLI-triggered advert after the CLI reply so the admin
                 * companion finishes RX/push before the 108B advert hits the air. */
                if (!app_plat_is_sim() && (g_node_state.flags & NODE_FLAG_ADVERT) != 0u) {
                    u32 cur_ms = hal_millis();
                    u32 dl = cur_ms + 500u;
                    g_adv_defer_until_ms = (dl != 0u) ? dl : 1u;
                    mc_powersave_note_activity(cur_ms, 800u);
                }
            }
            g_reply_pkt.payload_len = 0u;
            if (app_plat_comp_needs_1hz_ui_poll() != 0u) app_rt_refresh_ui(now_ms);
            if (MC_HAS_WIFI) return;
        }
    }
#if MC_HAS_WIFI
    /* Archive chat DMs and channel messages only after admin_handled check
     * so remote admin CLI commands addressed to this repeater never pollute the spooler. */
    if (g_spool_server.enabled != 0u && admin_handled == 0u) {
        u8 cq = 0u;
        u32 ts = mc_spool_clock_sample(&g_spool_server, &g_node_state, now_ms, &cq);
        mc_spool_enqueue_rx(&g_spool_server, &g_pkt, ts, cq);
    }
#endif

    /* 4. Local Room / ACK / Bridge handling */
    if (route_act == ROUTE_LOCAL) {
        if (rx_pt == MC_PT_TXT_MSG && g_pkt.payload_len >= 2u) {
            if (mc_pass_throttle_check(&g_node_state, now_ms, 0u) != 0u) {
                mc_room_handle_post(&g_room_state, g_node_state.pub_key, g_node_state.rtc_sec,
                                    g_pkt.payload, g_pkt.payload_len);
            }
        } else if (rx_pt == MC_PT_ACK && g_pkt.payload_len >= 4u) {
            mc_room_ack_push(&g_room_state, mc_rd_le32(g_pkt.payload));
        } else if (rx_pt == MC_PT_RAW_CUSTOM && g_pkt.payload_len >= 3u) {
            if (g_pkt.payload[0] == 'R' && g_pkt.payload[1] == 'M') {
                if (mc_room_handle_post(&g_room_state, g_node_state.pub_key, g_node_state.rtc_sec,
                                        g_pkt.payload + 2, (u32)g_pkt.payload_len - 2u) != 0u) {
                    mc_room_push_next(&g_room_state, 0u, g_frm_out, 256u);
                }
            } else if (mc_bridge_unwrap(&g_bridge, g_pkt.payload, g_pkt.payload_len, &g_reply_pkt) == 1u) {
                mc_bridge_wrap(&g_bridge, &g_reply_pkt, g_telem_buf, 250u);
            }
        }
        return;
    }

    /* 5. Flood / Direct Forwarding */
    g_pkt.path_len = fwd_plen;
    if (route_act >= ROUTE_FORWARD_FLOOD) {
        if (g_bridge_en != 0u) mc_bridge_wrap(&g_bridge, &g_pkt, g_frm_out, 250u);
        u32 delay_ms = mc_txq_calc_delay_ms(&g_node_state, &g_pkt, route_act, raw_len + 4u);
        u8 qflags = (u8)(MC_TXQ_FLAG_FWD | MC_TXQ_FLAG_CHECK_DUTY | MC_TXQ_FLAG_CHECK_CAD);
        if (route_act == ROUTE_FORWARD_DIRECT) {
            if (rx_pt == MC_PT_TXT_MSG &&
                (orig_plen & MC_PATH_HASH_COUNT_MASK) == 1u &&
                (fwd_plen & MC_PATH_HASH_COUNT_MASK) == 0u) {
                qflags |= MC_TXQ_FLAG_FINAL_HOP;
            }
        } else if (route_act == ROUTE_FORWARD_TRACE) {
            if (g_pkt.payload_len >= 9u) {
                u32 sz = (u32)(g_pkt.payload[8] & 3u);
                u32 avail = (u32)g_pkt.payload_len - 9u;
                if (((u32)fwd_plen << sz) >= avail) qflags |= MC_TXQ_FLAG_NO_RETRY;
            }
        }
        if (route_act == ROUTE_FORWARD_DIRECT &&
            (rx_pt == MC_PT_ACK || rx_pt == MC_PT_MULTIPART)) {
            mc_txq_enqueue_direct_ack(&g_txq, &g_node_state, &g_pkt, rx_hash8,
                                      now_ms, delay_ms, qflags, app_rt_serial_log_cb);
        } else {
            mc_txq_enqueue(&g_txq, &g_node_state, &g_pkt, rx_hash8,
                           now_ms, delay_ms, qflags, app_rt_serial_log_cb);
        }
        if (delay_ms == 0u) {
            mc_txq_poll(&g_txq, &g_node_state, now_ms, g_duty_st, &g_rep_tx_ops);
        }
    }

    if (app_plat_comp_needs_1hz_ui_poll() != 0u) app_rt_refresh_ui(now_ms);
}

/* (Re)starts the bridge when the configured secret differs from the one in use */
static void rep_bridge_apply_secret(void) {
    const char *sec = g_cli_prefs.bridge_secret;
    u32 n = 0u;
    while (n < sizeof(g_cli_prefs.bridge_secret) && sec[n] != '\0') n++;
    if (n == 0u) { sec = NULL; n = 9u; }    /* NULL = built-in default */
    if (g_bridge.sec_len == n && (!sec || memcmp(g_bridge.secret, sec, n) == 0)) return;
    mc_bridge_init(&g_bridge, (const u8 *)sec, n);
}

void role_tick_1hz(u32 now_ms) {
    rep_bridge_apply_secret();
    static u16 s_up_s;
    if (g_rptr_default_pass_open != 0u && ++s_up_s >= RPTR_DEFAULT_PASS_WINDOW_S) {
        g_rptr_default_pass_open = 0u;
    }
    g_adv_last_rtc++;
    app_rt_gps_1hz_tick(now_ms);
    if (app_plat_comp_needs_1hz_ui_poll() == 0u) {
        app_rt_refresh_ui(now_ms);
    }
}

void role_tick_loop(u32 now_ms, u32 *active_net) {
    /* At most one deferred dispatch per main loop, so radio/TX/USB still poll
     * even if all sixteen become ready together. Never log RX twice. */
    if (g_rx_delay.count) {
        u32 len = mc_rx_delay_take(&g_rx_delay, now_ms, &g_pkt);
        if (len) rep_process_rx(len, now_ms, true);
    }
    if (g_txq.count != 0u) {
        *active_net = 1u;
        mc_txq_poll(&g_txq, &g_node_state, now_ms, g_duty_st, &g_rep_tx_ops);
    }
#if MC_HAS_WIFI
    if (g_spool_server.pend_count != 0u &&
        ((g_txq.count == 0u && !app_rt_radio_is_rx(now_ms)) || g_spool_server.pend_count >= SPOOL_PENDING_RX_CAP - 2u)) {
        mc_spool_poll_flush(&g_spool_server);
    }
#endif

    if (mc_fwpull_poll(&g_node_state, &g_ota_sess, now_ms, &g_reply_pkt) != 0u) {
        rep_tx_packet_raw(&g_reply_pkt, 1u, 1u);
    }

    /* Threshold telemetry push subscriber poll (E1): reserve TXQ slot before advancing prev_telem */
    if (g_rptr_telem_lpp_len != 0u && g_txq.count < MC_TXQ_CAP &&
        (g_node_state.flags & NODE_FLAG_RADIO_DIRTY) == 0u) {
        if (mc_telem_push_poll(&g_node_state, g_rptr_telem_lpp, g_rptr_telem_lpp_len,
                               1u, &g_reply_pkt) != 0u) {
            u8 rh8[8];
            mc_packet_hash(&g_reply_pkt, rh8);
            mc_txq_enqueue(&g_txq, &g_node_state, &g_reply_pkt, rh8,
                           now_ms, 0u, MC_TXQ_FLAG_CHECK_DUTY | MC_TXQ_FLAG_CHECK_CAD,
                           app_rt_serial_log_cb);
        }
    }

    /* Pending TimeSync / TimeServe outbound TX */
    {
        u32 *ts_ready = (u32 *)mc_weak_ptr(&g_rptr_ts_tx_ready);
        Packet *ts_pkt = (Packet *)mc_weak_ptr(&g_rptr_ts_tx_pkt);
        u32 send_ts = 0u;
        if (ts_ready && *ts_ready != 0u) {
            *ts_ready = 0u;
            send_ts = 1u;
        } else if (ts_pkt) {
            if (mc_timesync_poll(&g_node_state, ts_pkt) != 0u) {
                send_ts = 1u;
            } else {
                u32 (*tsrv)(const NodeState *, Packet *) =
                    (u32 (*)(const NodeState *, Packet *))mc_weak_ptr((void *)mc_timeserve_poll);
                if (tsrv && tsrv(&g_node_state, ts_pkt) != 0u) send_ts = 1u;
            }
        }
        if (send_ts && ts_pkt) rep_tx_packet_raw(ts_pkt, 1u, 1u);
    }

    mc_cli_tempradio_tick(&g_node_state, now_ms);

    if (g_cli_prefs.discover_req != 0u) {
        g_cli_prefs.discover_req = 0u;
        Packet disc_pkt;
        u32 tag = now_ms ^ (g_node_state.rtc_sec * 2654435761u);
        if (tag == 0u) tag = 1u;
        if (mc_cli_build_discover_pkt(&g_node_state, tag, &disc_pkt)) {
            rep_tx_packet_raw(&disc_pkt, 1u, 1u);
        }
    }

    if (g_rptr_screen_dirty != 0u) app_rt_refresh_ui(now_ms);

    /* Periodic / Requested Self-Advert + Clock Save */
    {
        u32 do_adv = 0u, save_clk = 0u, is_zh = 0u;
        if (g_node_state.flags & NODE_FLAG_ADVERT) {
            if (g_adv_defer_until_ms == 0u || (i32)(now_ms - g_adv_defer_until_ms) >= 0) {
                g_adv_defer_until_ms = 0u;
                is_zh = (g_node_state.flags & NODE_FLAG_ADVERT_ZEROHOP) != 0u;
                g_node_state.flags = (u16)(g_node_state.flags & (u16)~(NODE_FLAG_ADVERT | NODE_FLAG_ADVERT_FLOOD | NODE_FLAG_ADVERT_ZEROHOP));
                do_adv = 1u;
            }
        } else if (g_adv_sent_boot == 0u) {
            u32 (*clk_fn)(void) = (u32 (*)(void))mc_weak_ptr((void *)mc_timesync_get_clock_state);
            if (clk_fn && clk_fn() == TIME_CLOCK_TRUSTED) {
                do_adv = 1u; save_clk = 1u;
            } else if ((now_ms - g_last_adv_ms) >= 15000u) {
                do_adv = 1u;
            }
        } else {
            i32 rtc_diff = (i32)(g_node_state.rtc_sec - g_adv_last_rtc);
            if (rtc_diff < 0) rtc_diff = -rtc_diff;
            if ((u32)rtc_diff >= 60u) {
                save_clk = 1u;
                g_adv_last_rtc = g_node_state.rtc_sec;
                if (g_cli_prefs.flood_advert_interval != 0u) do_adv = 1u;
            } else if (mc_rptr_flood_advert_due(now_ms, g_last_adv_ms, g_cli_prefs.flood_advert_interval) != 0u) {
                do_adv = 1u; save_clk = 1u;
            }
        }
        /* Keep the request across BLE flash exclusion or a failed write. role_poll_save retries. */
        if (save_clk) g_node_state.flags |= MC_RPTR_CLOCK_DIRTY;
        if (do_adv) {
            g_adv_sent_boot = 1u;
            g_last_adv_ms   = now_ms;
            g_adv_last_rtc  = g_node_state.rtc_sec;
#if !MC_HAS_WIFI
            app_rt_sample_telemetry(1u, 1u);
#endif
            rep_send_advert(is_zh);
        }
    }

    /* Periodic zero-hop local advert when set advert.interval > 0 */
    if (g_cli_prefs.advert_interval_2m != 0u) {
        static u32 s_last_local_adv_ms = 0u;
        u32 local_period_ms = (u32)g_cli_prefs.advert_interval_2m * 120000u;
        if ((now_ms - s_last_local_adv_ms) >= local_period_ms) {
            s_last_local_adv_ms = now_ms;
            rep_send_advert(1u);
        }
    }

    role_poll_save(now_ms, 0u);

    /* Deferred 3s network-config reboot */
    if (g_cli_prefs.net_reboot_req != 0u) {
        g_cli_prefs.net_reboot_req = 0u;
        u32 dl = now_ms + 3000u;
        g_net_reboot_at_ms = (dl != 0u) ? dl : 1u;
        mc_powersave_note_activity(now_ms, 3500u);
    }
    if (g_net_reboot_at_ms != 0u && (i32)(now_ms - g_net_reboot_at_ms) >= 0) {
        g_net_reboot_at_ms = 0u;
        g_node_state.flags |= NODE_FLAG_REBOOT;
    }
}

u32 role_limit_idle_ms(u32 duration) {
    if (!g_rx_delay.count) return duration;
    return mc_rx_delay_limit_idle(&g_rx_delay, hal_millis(), duration);
}

u32 role_is_busy(u32 now_ms, u32 *out_arm_ms, u32 *out_arm_alert_hold) {
    *out_arm_alert_hold = 0u;
    u32 ms = 1000u;
#if MC_HAS_DISPLAY
    if (hal_is_ext_powered() == 0u && hal_ble_is_connected() == 0u) {
        if (g_board_desc.disp_type >= DISP_TYPE_SSD1681 || !mc_ui_is_screen_lit(&g_ui_st, now_ms)) {
            ms = 2000u;
        }
    }
#else
    (void)now_ms;
#endif
    *out_arm_ms = ms;
    return (g_txq.count != 0u) || (g_net_reboot_at_ms != 0u) || (g_adv_defer_until_ms != 0u);
}

/* ============================================================================
 * Role Boot Callbacks
 * ============================================================================ */
void role_init_defaults(NodeState *n) {
    n->advert_loc_policy = ADVERT_LOC_PREFS;
    n->role              = MC_ADV_TYPE_REPEATER;
    n->max_hops          = RPTR_MAX_FLOOD_HOPS;
    n->tx_delay_factor   = 10u;
    n->flags             = (u16)(1u | ((u16)MC_DEFAULT_PATH_HASH_MODE << NODE_FLAG_HASH_MODE_SHIFT));
    app_rt_strlcpy(n->admin_pass, RPTR_DEFAULT_ADMIN_PASS, sizeof(n->admin_pass));
    app_rt_strlcpy(n->node_name,
                   g_board_desc.name_ptr ? g_board_desc.name_ptr : "MeshCore-Rptr",
                   sizeof(n->node_name));
    mc_txq_init(&g_txq);
    mc_txq_set_resend_busy_cb(&g_txq, rep_tx_resend_busy_cb);
    mc_txq_set_tx_cr_cb(rep_tx_send_cr_cb);
    memset(&g_persist_retry, 0, sizeof(g_persist_retry));
#if MC_HAS_WIFI
    mc_spool_server_init(&g_spool_server);
#endif
}

u32 role_load_storage(NodeState *n, const FlashOps *fl, u8 *scratch_4k) {
    mc_fwpull_next_backoff_ms(0u, 0u);
    u32 mcrs_base = app_plat_rptr_store_base();
    u32 loaded = (fl && mcrs_base) ? mc_repeater_load_mcrs_flash(n, fl, mcrs_base, scratch_4k) : 0u;
    if (g_cli_prefs.hosted_room != 0u) {
        n->role   = MC_ADV_TYPE_ROOM;
        n->flags |= 0x0004u;
    }
    g_rptr_ota_policy.board_id = mc_ota_get_board(&g_ota_sess);
    mc_ota_sync_active_policy((const ReleasePolicy *)&g_rptr_ota_policy);

    memset(g_boot_seed, 0, sizeof(g_boot_seed));
    if (loaded != 1u) {
        if (!app_plat_rptr_legacy_id_read(n)) {
            if (app_plat_migrate_upstream_key(n->pub_key, n->prv_key) != 1u) {
                app_rt_identity_seed(g_boot_seed);
                mc_ed25519_from_seed(g_boot_seed, n->prv_key, n->pub_key);
            }
        }
        if (!app_plat_is_sim() && mcrs_base != 0u) {
            mc_repeater_save_identity(n, fl, mcrs_base);
        }
    }
    return loaded;
}

void role_on_boot_ready(NodeState *n, u32 now_ms, u32 trial_boot, u32 radio_ok) {
    mc_room_init(&g_room_state, n->pub_key);
    mc_room_add_sub(&g_room_state, n->pub_key, 1u);
    rep_bridge_apply_secret();
    mc_mcep_queue_reset();

    g_ui_ota_prompt_en = 0u;
    g_rptr_screen_dirty = 1u;
    app_rt_refresh_ui(now_ms);
    app_rt_serial_puts("\r\n" OMMESH_FW_VER " Repeater\r\n");
    if (mc_str_eq(n->admin_pass, sizeof(RPTR_DEFAULT_ADMIN_PASS) - 1u, RPTR_DEFAULT_ADMIN_PASS) &&
        n->admin_pass[sizeof(RPTR_DEFAULT_ADMIN_PASS) - 1u] == 0u) {
        app_rt_serial_puts("WARNING: default admin password. Radio login closes in 15 min, "
                           "set your own with: password <new>\r\n");
    }

    app_plat_ota_confirm(trial_boot, radio_ok);
    app_rt_radio_set_rx();
    app_plat_ota_prime_running_info();

    if (g_rptr_ble_en != 0u) {
        rep_start_ble(rep_ble_pin(), 0u, 0xFFFFFFFFu);
    }

    g_last_adv_ms  = now_ms;
    g_adv_last_rtc = n->rtc_sec;
    g_adv_sent_boot = 0u;
#if !MC_HAS_WIFI
    rep_send_advert(0u);
    g_adv_sent_boot = 1u;
#else
    if (g_rptr_wifi_en == 0u || g_rptr_wifi_ssid[0] == 0u) {
        rep_send_advert(0u);
        g_adv_sent_boot = 1u;
    }
#endif

    mc_fwpull_init(now_ms, 1u);
    {
        u8 has_rb = (g_board_desc.hw_caps & HW_CAP_OTA_ROLLBACK) ? 1u : 0u;
        mc_fwpull_set_boot_outcome((u8)app_plat_boot_outcome(trial_boot), has_rb);
    }
    {
        u8 br_act = g_ps_state.bridge_active;
        mc_powersave_init(now_ms);
        g_ps_state.bridge_active = br_act;
    }
}
