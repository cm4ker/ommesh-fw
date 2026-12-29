/* ESP32-S3 BLE/Wi-Fi coexistence with deterministic time and simulated MMIO. */
#include "test_harness.h"

#ifdef COEX_ROM_ELF
__attribute__((section(".coex_mmio")))
#endif
volatile u32 regs[0x36000 / 4];
extern void s3_ble_ctrl_poll(void);
extern void s3_ble_ctrl_stop(void);
extern void s3_coex_force_bt(void);
extern void s3_coex_prepare_flash(void);
extern u32 s3_coex_wifi_allowed(u32 duration_ms);
extern u32 g_s3_coex_grants[4], g_s3_tdm_p0_grace;
extern u32 g_s3_short_us;
extern i32 hal_wifi_tx_raw(const u8 *frame, u32 len);
extern void hal_wifi_set_tx_rate(u32 rate);
extern void hal_wifi_set_channel(u32 channel);
extern u32 g_s3_wifi_ch_pend;
extern void s3_wifi_flush_pending_tx(void);
extern u32 app_plat_serial_dollar_cmd(const u8 *line, u32 len);
extern u32 g_s3_ble_running, g_s3_wifi_up, g_s3_coex_phase, g_s3_coex_last_us;
extern u32 g_s3_coex_bt_boost_ms, g_s3_coex_et_forced, g_s3_tdm_p0_len;
extern u32 g_s3_tx_pend_cnt;
extern u32 g_s3_coex_tx_aborts, g_s3_wifi_queue_stats[3];
extern u8 g_s3_tx_buf[], g_s3_tx_pend_buf[];
extern u32 g_s3_tx_desc[], g_s3_tx_pend_tail;

extern u32 g_s3_hci_conn_valid, g_s3_conn_intv_ms, g_s3_coex_llcp_hold_ms;
extern u32 g_s3_tdm_cadence;
extern u32 g_s3_ble_adv_active;
u32 g_esp_sim_flash_ptr = 1u;
u32 g_xt_irq_rwble_us, g_xt_irq_rwble, g_s3_em_et[16 * 4];
static u32 now, depth, inject_hold, irq_on_mask;
static u32 busy_on_pulse, step_on_mask, step_on_hint, flash_step, flash_done;
static u32 tunes, tuned_idx, lock_failures;
static u32 hint = WIFI_PTI_DATA;
static u32 predict_break, beacon_at;
static u8 frame[1556] = { 0x08, 0x01 };
static u8 serial[128];

#define REG(addr) regs[((addr) - 0x60000000u) / 4u]
#define TXQ0 REG(0x60033D08u)
#define PLCP1 REG(0x600342F8u)
#define TX_BUSY 0xC0000000u
#define TIMER0 REG(0x600350A8u)
#define START0 REG(0x600350ACu)
#define CLOCK REG(0x60035000u)

u32 mc_wifi_rt_coex_hint(u32 time, u32 lookahead) {
    CHECK_EQ(depth, 0, "no network callback inside IRQ mask");
    if (lookahead == 8) {
        CHECK(g_s3_hci_conn_valid,"RX retention only on connected BLE");
        return predict_break && time == beacon_at ? WIFI_PTI_BEACON : WIFI_PTI_DATA;
    }
    if (lookahead == 5) {
        CHECK_EQ(time, now + 36, "check predicted handback time");
        CHECK(g_s3_hci_conn_valid, "break prediction only on links");
        return predict_break && time == beacon_at ? WIFI_PTI_BEACON : WIFI_PTI_DATA;
    }
    CHECK_EQ(time, now, "current clock for beacon prediction");
    CHECK_EQ(lookahead, g_s3_hci_conn_valid ? 32u : 20u, "beacon horizon");
    now += step_on_hint;
    step_on_hint = 0;
    return hint;
}

#ifndef COEX_ROM_ELF
static u32 fault;
void test_timer_disable(u32 slot) {
    CHECK_EQ(slot, 0, "release only timer 0");
    CHECK_EQ(depth, 1, "release under IRQ mask");
    TIMER0 &= 0x7fffffffu;
}
void test_timer_set(u32 slot, u32 owner, u32 pti, u32 offset, u32 duration) {
    CHECK_EQ(depth, 1, "request under IRQ mask");
    CHECK_EQ(slot, 0, "use only timer 0");
    CHECK_EQ(owner, 1, "Wi-Fi owner");
    CHECK_EQ(TIMER0 & 0x90000000u, 0, "unforced and disabled before programming");
    CHECK_EQ(duration, g_s3_tdm_p0_len == 1 ? g_s3_short_us : 1000u * g_s3_tdm_p0_len,
             "timer matches grant");
    CHECK_EQ(offset, 0, "immediate request");
    TIMER0 = (TIMER0 & 0x30000000u) | pti << 24 | duration;
    START0 = CLOCK + offset;
    if (fault == 1) TIMER0 ^= 1u;
}
void test_timer_enable(u32 slot) {
    CHECK_EQ(slot, 0, "arm only timer 0");
    CHECK_EQ(depth, 1, "arm under IRQ mask");
    if (fault != 2) TIMER0 |= 0x80000000u;
}
#endif

void ROM_RWIP_SCHEDULE(void) {}
void coex_rom_noop(void) {}
void s3_intc_disable(void) {}
void s3_rwble_hw_disable(void) {}
void test_tune_pulse(u32 delay_us) {
    u32 idx = (REG(0x6000E150u) >> 20) & 255u;
    CHECK_EQ(delay_us, 1, "lock settling delay");
    CHECK_EQ(REG(0x6000E0C4u) & 511u, idx << 1, "LUT index and pulse cleared");
    ++tunes;
    if (busy_on_pulse) REG(0x6000E168u) = 0x80000000u;
    if (lock_failures) --lock_failures;
    else tuned_idx = idx;
    REG(0x6000E170u) = tuned_idx << 17;
}
u32 hal_millis(void) {
    if (flash_step && ++now == flash_done) TXQ0 = 0;
    return now;
}
void s3_osi_int_disable(void) {
    ++depth;
    now += step_on_mask;
    step_on_mask = 0;
    if (irq_on_mask && --irq_on_mask == 0) ++g_xt_irq_rwble;
}
void s3_osi_int_restore(void) {
    --depth;
    if (inject_hold) {
        g_s3_coex_llcp_hold_ms = now + 650u;
        inject_hold = 0u;
    }
}
u32 mc_wifi_rt_is_awake(void) { return 1u; }
__attribute__((weak)) u32 mc_wifi_rt_coex_rx(void) {
    CHECK_EQ(depth, 0, "RX query outside IRQ mask");
    return hint == WIFI_PTI_DATA || hint == WIFI_PTI_BEACON;
}
void hal_serial_write(const u8 *buf, u32 len) {
    CHECK(len <= sizeof(serial), "diagnostic fits");
    memcpy(serial, buf, len);
}

/* An IRQ carries its own clock sample. Synthetic tick-only tests
 * use the same sub-tick phase for the IRQ and the foreground. */
extern u32 g_s3_tdm_irq_ms,g_s3_tdm_irq_seen;
static u32 manual_irq_time;
static void controller_poll(void) {
    if (!manual_irq_time)
        g_xt_irq_rwble_us = 1000u*(g_xt_irq_rwble==g_s3_tdm_irq_seen ? g_s3_tdm_irq_ms : now);
    s3_ble_ctrl_poll();
}
#define s3_ble_ctrl_poll controller_poll

static void poll(u32 ms, u32 phase) {
    now = ms;
    CLOCK = now * 1000u;
    s3_ble_ctrl_poll();
    CHECK_EQ(depth, 0, "balanced IRQ mask");
    if (g_s3_coex_phase != phase) { t_puts("tick "); t_put_u32(now); t_puts("\n"); }
    CHECK_EQ(g_s3_coex_phase, phase, "radio owner");
    if (!phase && !g_s3_coex_grants[3]) {
        CHECK_EQ(TIMER0 & 0xD0000000u, 0x80000000u, "bounded Wi-Fi timer");
        CHECK_EQ(TIMER0 & 0x00ffffffu, g_s3_tdm_p0_len * 1000u, "latched deadline");
        CHECK_EQ(START0, g_s3_coex_last_us * 1000u, "programmed start time");
    } else {
        CHECK_EQ(TIMER0 >> 31, 0, "no armed Wi-Fi timer");
    }
}

static void test_handover(void) {
    g_s3_ble_running = g_s3_wifi_up = g_s3_coex_phase = 1u;
    REG(0x6003100Cu) = 1u << 11; /* FINETGTINT enabled, ET idle */
    poll(38, 1);
    poll(39, 0);
    CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "start Wi-Fi TX");
    CHECK_EQ(TXQ0 & TX_BUSY, TX_BUSY, "TXQ0 started");
    t_pass("S3 Wi-Fi window and hardware TX");

    poll(67, 0); /* TXQ0 busy at the end of the Wi-Fi window */
    TXQ0 = 0;    /* completion between the BLE and Wi-Fi polls */
    CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "accept during TX grace");
    CHECK_EQ(TXQ0, 0, "no new frame during TX grace");
    CHECK_EQ(g_s3_tx_pend_cnt, 1, "FIFO holds frame");
    s3_wifi_flush_pending_tx();
    CHECK_EQ(TXQ0, 0, "FIFO cannot rearm during TX grace");
    poll(68, 1);
    poll(107, 0);
    CHECK_EQ(TXQ0 & TX_BUSY, TX_BUSY, "send on next Wi-Fi window");
    CHECK_EQ(g_s3_tx_pend_cnt, 0, "FIFO drained");
    t_pass("S3 no TX rearm during grace");
    TXQ0 = 0;
    poll(135, 1);
    g_s3_hci_conn_valid = 1;
    g_s3_conn_intv_ms = 30;
    poll(140, 1);
    ++g_xt_irq_rwble; /* event occurred somewhere in the next 20 ms */
    poll(160, 1);
    poll(169, 1);
    ++g_xt_irq_rwble;
    poll(170, 0);
    CHECK_EQ(g_s3_tdm_p0_len, 15, "fresh IRQ establishes 15 ms Wi-Fi slot");
    t_pass("S3 stale IRQ cannot open a new Wi-Fi window");

    poll(185, 1);
    poll(199, 1);
    ++g_xt_irq_rwble;
    inject_hold = 1; /* IRQ just after the initial LLCP snapshot */
    poll(200, 1);
    CHECK_EQ(g_s3_coex_llcp_hold_ms, 850, "late LLCP hold protected");
    poll(201, 1);
    t_pass("S3 LLCP hold wins the handover race");

    g_s3_hci_conn_valid = 0;
    g_s3_ble_adv_active = 1;
    g_s3_em_et[4] = 1u << 3; /* STARTED */
    poll(850, 1);
    poll(1100, 1);
    g_s3_em_et[4] = 2u << 3; /* UNDER_PROCESS */
    poll(1101, 1);
    CHECK_EQ(g_s3_coex_et_forced, 0, "live ET not preempted");
    g_s3_em_et[4] = 1u; /* stale, non-virgin READY */
    REG(0x6003100Cu) = 0;
    poll(1102, 1); /* A pending hardware event overrides stale READY. */
    REG(0x6003100Cu) = 1u << 11;
    irq_on_mask = 2;  /* new IRQ just before masking for Phase 0 */
    poll(1102, 1);
    CHECK_EQ(g_s3_coex_et_forced, 0, "late IRQ cancels forced switch");
    poll(1102, 0);
    CHECK_EQ(g_s3_coex_et_forced, 1, "stale READY alone cannot starve Wi-Fi");
    REG(0x6003100Cu) = 0;
    CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "queue behind new hardware event");
    CHECK_EQ(TXQ0 & TX_BUSY, 0, "forced READY cannot override FINETGT");
    REG(0x6003100Cu) = 1u << 11;
    g_s3_em_et[60] = 2u << 3;
    s3_wifi_flush_pending_tx();
    CHECK_EQ(TXQ0 & TX_BUSY, 0, "last ET slot still live");
    g_s3_em_et[60] = 0;
    s3_wifi_flush_pending_tx();
    CHECK_EQ(TXQ0 & TX_BUSY, TX_BUSY, "stale READY alone permits TX");
    TXQ0 = 0;
    g_s3_em_et[4] = 3u << 3;
    t_pass("S3 active event, late IRQ and stale READY at forced switch");
}

static void test_tx_budget(void) {
    poll(1130, 1);
    g_s3_ble_adv_active = 0;
    g_s3_hci_conn_valid = 1;
    g_s3_conn_intv_ms = 25;
    poll(1169, 0); /* no IRQ since entering BLE */
    CHECK_EQ(g_s3_tdm_p0_len, 10u, "bounded fallback on a 25ms link");
    poll(1174, 0);
    hal_wifi_set_tx_rate(11);
    CHECK_EQ(hal_wifi_tx_raw(frame, 1100), 0, "OFDM fits in 5ms");
    CHECK_EQ(TXQ0 & TX_BUSY, TX_BUSY, "fast frame sent");
    TXQ0 = 0;
    hal_wifi_set_tx_rate(0);
    frame[5] = 0xA1;
    CHECK_EQ(hal_wifi_tx_raw(frame, 1100), 0, "DSSS deferred");
    hal_wifi_set_tx_rate(11);
    frame[5] = 0xA2;
    CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "queue short frame behind slow frame");
    CHECK_EQ(TXQ0, 0, "slow frame cannot fit or be overtaken");
    CHECK_EQ(g_s3_tx_pend_cnt, 2, "both retained");
    poll(1179, 1);
    poll(1185, 1);
    ++g_xt_irq_rwble;
    poll(1186, 0);
    CHECK_EQ(PLCP1, 1104, "queued slow rate preserved");
    CHECK_EQ(g_s3_tx_buf[5], 0xA1, "oldest frame first");
    TXQ0 = 0;
    poll(1187, 0);
    CHECK_EQ(PLCP1, (11u << 12) | 68u, "queued OFDM rate preserved");
    CHECK_EQ(g_s3_tx_buf[5], 0xA2, "second frame");
    CHECK_EQ(g_s3_tx_pend_cnt, 0, "empty after 2 sends");
    t_pass("S3 25ms fallback, TX airtime, FIFO ordering and rates");

    g_s3_coex_llcp_hold_ms = 1300;
    poll(1188, 0);
    poll(1189, 0);
    CHECK_EQ(TXQ0 & TX_BUSY, TX_BUSY, "2ms LLCP drain");
    poll(1190, 1);
    CHECK_EQ(TXQ0 & TX_BUSY, 0, "abort stalled TX on deadline");
    CHECK_EQ(g_s3_coex_tx_aborts, 1, "one preemption");
    TXQ0 = 0;
    for (u32 i = 0; i < 12; ++i) {
        frame[5] = (u8)i;
        CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "queue under LLCP");
    }
    CHECK_EQ(hal_wifi_tx_raw(frame, 64), -1, "full queue signals backpressure");
    CHECK_EQ(g_s3_wifi_queue_stats[2], 1, "one overflow");
    CHECK_EQ(TXQ0, 0, "no TX during LLCP");
    static const u8 cmd[] = "$OMMESH,COEX";
    static const char reply[] = "[COEX] 000004A6 00000019 0000000C 00000010 00000001 00000001 00000000"
                                " 00000006 00000001 00000000 00000000\r\n";
    CHECK_EQ(app_plat_serial_dollar_cmd(cmd, sizeof(cmd) - 1), 1, "coex telemetry");
    CHECK_MEM(serial, reply, sizeof(reply) - 1, "queue snapshot on USB");
    poll(1300, 0);
    for (u32 i = 0; i < 12; ++i) {
        CHECK_EQ(g_s3_tx_buf[5], i, "FIFO ring wrap");
        TXQ0 = 0;
        s3_wifi_flush_pending_tx();
    }
    CHECK_EQ(g_s3_tx_pend_cnt, 0, "drained full ring");
    t_pass("S3 bounded TX abort, full FIFO and serial counters");
}

static void test_repeated_handover(void) {
    /* Simulate a busy last TX completing 0..2ms past the Wi-Fi deadline.
     * Alternate the order of the controller poll and the next arrival. */
    static const u32 periods[] = {25, 30, 45, 60};
    u32 anchor = 1400, aborts = g_s3_coex_tx_aborts;
    u32 full = g_s3_wifi_queue_stats[2];
    poll(1310, 1);
    g_s3_coex_last_us = anchor - 10;
    for (u32 i = 0; i < 5000; ++i) {
        u32 interval = i < 4000 ? periods[i & 3u] : 40u;
        u32 window = interval > 43u ? 28u : interval - 15u;
        g_s3_conn_intv_ms = interval;
        poll(anchor - 1, 1);
        ++g_xt_irq_rwble;
        poll(anchor, 0);
        CHECK_EQ(g_s3_tdm_p0_len, window, "window follows interval");
        if (i) {
            CHECK_EQ(TXQ0 & TX_BUSY, TX_BUSY, "deferred TX started");
            CHECK_EQ(g_s3_tx_buf[5], (u8)(i - 1), "sequence preserved");
            TXQ0 = 0;
        }
        now = anchor + window - 2;
        CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "last short TX");
        CHECK_EQ(TXQ0 & TX_BUSY, TX_BUSY, "in flight before deadline");
        now += 2;
        if (i & 1u) poll(now, 0);
        now += (i >> 1) & 1u;
        now += (i >> 2) & 1u;
        TXQ0 = 0;
        frame[5] = (u8)i;
        CHECK_EQ(hal_wifi_tx_raw(frame, i < 4000 ? 64 : 1556), 0, "late arrival queued");
        CHECK_EQ(TXQ0, 0, "no late TX even if controller poll delayed");
        poll(now, 1);
        CHECK_EQ(g_s3_tx_pend_cnt, 1, "one deferred frame per cycle");
        anchor += interval;
    }
    poll(anchor - 1, 1);
    ++g_xt_irq_rwble;
    poll(anchor, 0);
    CHECK_EQ(g_s3_tx_pend_cnt, 0, "last deferred frame drained");
    CHECK_EQ(g_s3_coex_tx_aborts, aborts, "no forced aborts across 5000 intervals");
    CHECK_EQ(g_s3_wifi_queue_stats[2], full, "no queue refusals at 40ms");
    TXQ0 = 0;
    s3_coex_force_bt();
    t_pass("S3 4000 repeated handovers at 25/30/45/60ms and 1000 at 40ms");
}

static void test_wrap(void) {
    g_s3_hci_conn_valid = 0;
    g_s3_coex_phase = 1;
    g_s3_coex_last_us = 0xFFFFFF50u;
    g_s3_coex_bt_boost_ms = 200;
    poll(0xFFFFFFEFu, 1);
    poll(0xFFFFFFF0u, 0);
    poll(8, 0); /* 24ms elapsed, one tick left in boosted Wi-Fi slot */
    CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "accept at wrap");
    CHECK_EQ(TXQ0, 0, "no late TX at wrap");
    poll(9, 1);
    poll(169, 0);
    CHECK_EQ(TXQ0 & TX_BUSY, TX_BUSY, "boosted FIFO drains");
    TXQ0 = 0;
    s3_coex_force_bt();
    g_s3_ble_running = 0;
    now = 800;
    CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "Wi-Fi only bypass");
    CHECK_EQ(TXQ0 & TX_BUSY, TX_BUSY, "BLE off has no TX deadline");
    t_pass("S3 GATT boost, millisecond wrap and Wi-Fi only");
}

static void test_retune_grant(void) {
    TXQ0 = 0;
    g_s3_ble_running = g_s3_ble_adv_active = g_s3_coex_phase = 1;
    g_s3_hci_conn_valid = 0;
    g_s3_coex_last_us = 900;
    poll(939, 0);
    hal_wifi_set_channel(1);
    CHECK_EQ(tuned_idx, 12, "first channel applied");
    CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "TX before channel change");
    hal_wifi_set_channel(6);
    CHECK_EQ(tunes, 1, "no RFPLL retune under active TXQ0");
    CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "accept frame for channel 6");
    poll(941, 0);
    CHECK_EQ(g_s3_wifi_ch_pend, 1, "pending until TX completes");
    TXQ0 = 0;
    poll(943, 0);
    CHECK_EQ(tuned_idx, 37, "retune after TX");
    CHECK_EQ(TXQ0 & TX_BUSY, TX_BUSY, "queue resumes after retune");
    t_pass("S3 channel change waits for in-flight Wi-Fi TX");

    TXQ0 = 0;
    now = 962; /* 5ms left: a short TX would fit but not the RFPLL retry budget */
    hal_wifi_set_channel(11);
    CHECK_EQ(tunes, 2, "too late to retune");
    CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "accept frame for channel 11");
    s3_wifi_flush_pending_tx();
    CHECK_EQ(g_s3_tx_pend_cnt, 1, "retain until channel applied");
    CHECK_EQ(TXQ0, 0, "no TX on previous channel");
    poll(967, 1);
    poll(1006, 0);
    CHECK_EQ(tuned_idx, 62, "retuned in new Wi-Fi window");
    CHECK_EQ(TXQ0 & TX_BUSY, TX_BUSY, "frame sent after channel change");
    TXQ0 = 0;
    g_s3_coex_llcp_hold_ms = 1050;
    hal_wifi_set_channel(3);
    CHECK_EQ(tunes, 3, "new LLCP hold blocks channel change before poll");
    poll(1008, 1);
    poll(1050, 0);
    CHECK_EQ(tuned_idx, 22, "retuned after LLCP");
    now = 1078;
    hal_wifi_set_channel(13);
    CHECK_EQ(tunes, 4, "expired grant blocks retune before poll");
    t_pass("S3 RFPLL budget, pending channel and LLCP take precedence over TX");
}

static void test_priorities(void) {
    poll(1078, 1);
    hint = WIFI_PTI_SCAN;
    poll(1102, 1);
    poll(1103, 0);
    CHECK_EQ((TIMER0 >> 24) & 15, WIFI_PTI_SCAN, "scan PTI");
    s3_coex_force_bt();
    CHECK_EQ(TIMER0 >> 31, 0, "immediate BLE preemption cancels timer");
    u32 beacons = g_s3_coex_grants[2];
    hint = WIFI_PTI_BEACON;
    poll(1117, 1);
    poll(1118, 0);
    CHECK_EQ(g_s3_coex_grants[2], beacons + 1, "beacon grant");
    g_s3_wifi_up = 0;
    poll(1119, 1);
    CHECK_EQ(REG(0x600350B0u) & 0xDF000000u, 0xDF000000u, "BLE slot restored");
    CHECK_EQ(REG(0x60035100u) & 0xDF000000u, 0xDF000000u, "second BLE slot restored");
    g_s3_wifi_up = g_s3_hci_conn_valid = 1;
    g_s3_ble_adv_active = 0;
    hint = WIFI_PTI_JOIN;
    g_s3_conn_intv_ms = 60;
    poll(1129, 1);
    ++g_xt_irq_rwble;
    poll(1130, 0);
    CHECK_EQ(g_s3_tdm_p0_len, 36, "long interval supplies extra room");
    CHECK_EQ((TIMER0 >> 24) & 15, WIFI_PTI_JOIN, "join PTI");
    poll(1166, 1);
    g_s3_coex_bt_boost_ms = 1340;
    poll(1325, 1);
    poll(1326, 0);
    CHECK_EQ((TIMER0 >> 24) & 15, WIFI_PTI_DATA, "GATT overrides join");
    poll(1340, 0);
    CHECK_EQ(s3_coex_wifi_allowed(12), 0, "GATT expiry never extends a grant");
    poll(1351, 1);
    t_pass("S3 priority, cancellation, Wi-Fi shutdown and GATT expiry");
}

static void test_fallback_guards(void) {
    g_s3_conn_intv_ms = 25;
    poll(1384, 1);
    ++g_xt_irq_rwble;
    g_s3_em_et[4] = 8; /* STARTED */
    poll(1385, 1);
    g_s3_em_et[4] = 0;
    poll(1391, 0); /* old BLE phase but only 6ms left before the guard */
    CHECK_EQ(g_s3_tdm_p0_len, 6, "no full fallback over the next anchor");
    CHECK_EQ(s3_coex_wifi_allowed(8), 0, "no full retune in 6ms");
    poll(1397, 1);
    poll(1409, 1);
    ++g_xt_irq_rwble;
    poll(1410, 0);
    CHECK_EQ(g_s3_tdm_p0_len, 10, "new anchor supplies a safe window");
    poll(1420, 1);
    t_pass("S3 missed-event fallback cannot steal the next BLE anchor");
    g_s3_hci_conn_valid = 0;
    g_s3_ble_adv_active = 1;
    REG(0x6000E168u) = 0x80000000u;
    poll(1445, 1);
    poll(1695, 1);
    REG(0x6000E168u) = 0;
    poll(1696, 0);
    s3_coex_force_bt();
    t_pass("S3 even a long ET timeout cannot preempt RFPLL hopping");
}

static void test_late_event_end(void) {
    g_s3_hci_conn_valid = 1;
    g_s3_ble_adv_active = 0;
    g_s3_conn_intv_ms = 25;
    for (u32 i = 0; i < 2000; ++i) {
        u32 anchor = 1720 + 25 * i;
        u32 lag = 1 + (i & 1);
        poll(anchor - 1, 1);
        ++g_xt_irq_rwble;
        g_s3_em_et[4] = 8;
        poll(anchor, 1);
        g_s3_em_et[4] = 0;
        poll(anchor + lag, 0);
        CHECK_EQ(g_s3_tdm_p0_len, 12 - lag, "deduct event tail from grant");
        CHECK_EQ(s3_coex_wifi_allowed(8), 1, "retune fits at start");
        CHECK_EQ(s3_coex_wifi_allowed(12), 0, "no long frame in narrow grant");
        now = anchor + 5;
        CHECK_EQ(s3_coex_wifi_allowed(8), 0, "retune cannot overrun");
        poll(anchor + 12, 1);
    }
    g_s3_hci_conn_valid = 0;
    g_s3_ble_adv_active = 1;
    t_pass("S3 2000 delayed event ends at 25ms without starvation");
}

/* A regularly recurring IRQ must not suppress all Wi-Fi service. */
static void test_link_deadlines(void) {
    u32 t = 60000;
    g_s3_coex_last_us = t;
    g_s3_hci_conn_valid = 1;
    g_s3_ble_adv_active = 0;
    hint = WIFI_PTI_DATA;
    for (u32 period = 25; period <= 60; ++period) {
        g_s3_conn_intv_ms = period;
        for (u32 tail = 1; tail < period; ++tail) {
            for (u32 repeat = 0; repeat < 3; ++repeat) {
                t += period + 1;
                poll(t - 1, 1);
                ++g_xt_irq_rwble;
                g_s3_em_et[4] = 8; /* STARTED */
                poll(t, 1);
                g_s3_em_et[4] = 0;
                u32 room = period - tail;
                poll(t + tail, room < 15);
                if (room < 15) continue;
                u32 drain = room < 25 ? 1 : 3;
                u32 n = room > 43 ? 28 : room - 12 - drain;
                CHECK_EQ(g_s3_tdm_p0_len, n, "deduct event tail even after 7ms");
                CHECK_EQ(s3_coex_wifi_allowed(2), 1, "short frame fits");
                CHECK_EQ(s3_coex_wifi_allowed(8), n >= 8, "full tune needs 8ms");
                CHECK_EQ(s3_coex_wifi_allowed(10), n >= 10, "no overrun in small grants");
                CHECK_EQ(g_s3_tdm_p0_grace, drain, "window and drain budget");
                CHECK(n + tail + drain + 12 <= period, "BLE guard");
                now = t + tail + n - 1;
                CHECK_EQ(s3_coex_wifi_allowed(2), 0, "no late frame");
                poll(now + 1, 1);
            }
        }
    }
    t_pass("S3 linked grants for every 25..60ms interval and event tail");

    /* At 25ms, a missing IRQ used to trigger the fixed fallback just one
     * tick before the next anchor. Let the following event resync us. */
    g_s3_conn_intv_ms = 25;
    t += 25;
    poll(t - 1, 1);
    ++g_xt_irq_rwble;
    poll(t, 0);
    poll(t + 10, 1);
    poll(t + 49, 1);
    ++g_xt_irq_rwble;
    g_s3_em_et[4] = 8;
    poll(t + 50, 1);
    g_s3_em_et[4] = 0;
    poll(t + 53, 0);
    CHECK_EQ(g_s3_tdm_p0_len, 9, "resync after missed IRQ");
    CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "short TX in 9ms");
    CHECK_EQ(TXQ0 & TX_BUSY, TX_BUSY, "short TX really started");
    TXQ0 = 0;
    poll(t + 62, 1);
    poll(t + 110, 0);
    CHECK_EQ(g_s3_tdm_p0_len, 10, "eventual service if IRQs stop");
    poll(t + 120, 1);
    t_pass("S3 missed IRQ and real TX in a short window");
    g_s3_hci_conn_valid = 0;
    g_s3_ble_adv_active = 1;
}

static void test_short_retune(void) {
    u32 t = now + 10, before = tunes;
    g_s3_hci_conn_valid = 1;
    g_s3_ble_adv_active = 0;
    g_s3_conn_intv_ms = 25;
    hal_wifi_set_channel(6);
    CHECK_EQ(g_s3_wifi_ch_pend, 1, "deferred during BLE");
    CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "queued for new channel");
    lock_failures = 1;
    for (u32 k = 0; k < 2; ++k, t += 25) {
        poll(t - 1, 1);
        ++g_xt_irq_rwble;
        g_s3_em_et[4] = 8;
        poll(t, 1);
        g_s3_em_et[4] = 0;
        poll(t + 8, 0);
        CHECK_EQ(g_s3_tdm_p0_len, 4, "one bounded lock attempt");
        CHECK_EQ(g_s3_tdm_p0_grace, 1, "two ticks taken out of drain");
        CHECK_EQ(tunes, before + k + 1, "one pulse per call on a short grant");
        CHECK_EQ(g_s3_wifi_ch_pend, k ? 0 : 2, "retry only until lock confirmed");
        CHECK_EQ(g_s3_tx_pend_cnt, !k, "retain FIFO head across failed retune");
        CHECK_EQ(TXQ0 & TX_BUSY, k ? TX_BUSY : 0, "no TX on stale channel");
        if (!k) {
            CHECK_EQ(REG(0x6001C080u) & 1, 0, "restore AGC on failed lock");
            s3_wifi_flush_pending_tx();
            CHECK_EQ(tunes, before + 1, "failed lock must not spin in the same tick");
            now = t + 9;
            s3_wifi_flush_pending_tx();
            CHECK_EQ(tunes, before + 1, "no late second attempt");
        } else {
            CHECK_EQ(tuned_idx, 37, "requested channel locked before TX");
        }
        TXQ0 = 0;
        poll(t + 12, 1);
    }
    poll(t - 1, 1);
    ++g_xt_irq_rwble;
    poll(t, 0);
    lock_failures = 3;
    hal_wifi_set_channel(9);
    CHECK_EQ(tunes, before + 5, "normal grant allows three attempts");
    CHECK_EQ(g_s3_wifi_ch_pend, 2, "three failures still leave channel pending");
    poll(t + 1, 0);
    CHECK_EQ(tunes, before + 5, "no repeat after exhausted attempts");
    now = t + 3;
    CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "queue on pending normal retune");
    CHECK_EQ(TXQ0, 0, "direct TX cannot bypass pending lock");
    CHECK_EQ(tunes, before + 5, "no short retry at end of normal grant");
    poll(t + 10, 1);
    poll(t + 24, 1);
    ++g_xt_irq_rwble;
    lock_failures = 2;
    poll(t + 25, 0);
    CHECK_EQ(tunes, before + 8, "success on final attempt");
    CHECK_EQ(tuned_idx, 52, "channel 9 confirmed");
    CHECK_EQ(g_s3_tx_pend_cnt, 0, "queued frame sent after lock");
    CHECK_EQ(TXQ0 & TX_BUSY, TX_BUSY, "confirmed channel enables TX");
    TXQ0 = 0;
    poll(t + 35, 1);
    t_pass("S3 RFPLL attempts, readback failure, AGC and FIFO recovery");
    g_s3_hci_conn_valid = 0;
    g_s3_ble_adv_active = 1;
    hint = WIFI_PTI_SCAN;
}

static void test_queued_airtime(void) {
    static const struct {
        u32 period, tail, rate, size, window, grace, blocked;
    } cases[] = {
        {25, 3,  0,  768,  9, 1, 0},
        {25, 8, 11,  768,  4, 1, 0},
        {25, 9, 11,  768,  3, 1, 0},
        {25,10,  0,   64,  2, 1, 0},
        {30, 7,  0, 1100, 10, 1, 0}, /* 8 + 2 */
        {25, 8,  0,  768,  4, 1, 1}, /* too long, retain it */
        {45, 1,  0,  768, 28, 3, 0}, /* new interval drains the queue */
    };
    g_s3_hci_conn_valid = 1;
    g_s3_ble_adv_active = 0;
    hint = WIFI_PTI_DATA;
    u32 t = now + 10;
    for (u32 i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        g_s3_conn_intv_ms = cases[i].period;
        if (!g_s3_tx_pend_cnt) {
            hal_wifi_set_tx_rate(cases[i].rate);
            CHECK_EQ(hal_wifi_tx_raw(frame, cases[i].size), 0, "queue before grant");
            hal_wifi_set_tx_rate(cases[i].rate ? 0 : 11);
        }
        poll(t - 1, 1);
        ++g_xt_irq_rwble;
        g_s3_em_et[4] = 8;
        poll(t, 1);
        g_s3_em_et[4] = 0;
        poll(t + cases[i].tail, 0);
        CHECK_EQ(g_s3_tdm_p0_len, cases[i].window, "committed duration");
        CHECK_EQ(g_s3_tdm_p0_grace, cases[i].grace, "bounded drain");
        CHECK(cases[i].tail + g_s3_tdm_p0_len + g_s3_tdm_p0_grace + 12 <=
              cases[i].period, "preserve BLE deadline");
        CHECK_EQ(g_s3_tx_pend_cnt, cases[i].blocked, "retain only oversized head");
        CHECK_EQ(TXQ0 & TX_BUSY, cases[i].blocked ? 0 : TX_BUSY, "actual launch");
        if (!cases[i].blocked)
            CHECK_EQ(PLCP1, (cases[i].rate << 12) | (cases[i].size + 4), "saved PLCP");
        if (cases[i].grace < 3)
            CHECK_EQ(s3_coex_wifi_allowed(cases[i].window + 1), 0, "no double use of drain");
        TXQ0 = 0;
        poll(t + cases[i].tail + cases[i].window, 1);
        t += cases[i].period;
    }
    t_pass("S3 queued frames respect short grants and recover on longer intervals");

    g_s3_conn_intv_ms = 25;
    poll(t - 1, 1);
    ++g_xt_irq_rwble;
    poll(t, 0);
    CHECK_EQ(g_s3_tdm_p0_len, 10, "minimum long grant");
    CHECK_EQ(s3_coex_wifi_allowed(14), 0, "cannot exceed grant plus drain");
    CHECK_EQ(s3_coex_wifi_allowed(13), 1, "fits including drain");
    now = t + 1;
    CHECK_EQ(s3_coex_wifi_allowed(13), 0, "second tick has one less ms");
    CHECK_EQ(s3_coex_wifi_allowed(12), 1, "remaining drain");
    now = t + 2;
    CHECK_EQ(s3_coex_wifi_allowed(9), 0, "regular budget from third tick");
    poll(t + 10, 1);
    t_pass("S3 long frames respect absolute TX abort time");
    g_s3_hci_conn_valid = 0;
    g_s3_ble_adv_active = 1;
    hint = WIFI_PTI_SCAN;
}

/* One poll per millisecond, including the otherwise idle part of the link. */
static void event_ticks(u32 t, u32 interval, u32 tail, u32 expected) {
    g_s3_conn_intv_ms = interval;
    ++g_xt_irq_rwble;
    for (u32 j = 0; j < interval; ++j) {
        g_s3_em_et[4] = j < tail ? 8 : 0;
        poll(t + j, j < tail || j >= tail + expected);
        if (j == tail && expected)
            CHECK_EQ(g_s3_tdm_p0_len, expected, "event budget");
    }
}

static void test_cadence(void) {
    u32 t = now + 5;
    g_s3_hci_conn_valid = 1;
    g_s3_ble_adv_active = 0;
    hint = WIFI_PTI_DATA;
    g_xt_irq_rwble = 0xfffffffeu;
    poll(t - 1, 1);
    event_ticks(t, 25, 11, 0);              /* collect first anchor */
    event_ticks(t + 25, 25, 11, 7);         /* IRQ counter wraps */
    CHECK_EQ(g_s3_tdm_p0_grace, 1, "short drain under stable cadence");
    hal_wifi_set_tx_rate(0);
    CHECK_EQ(hal_wifi_tx_raw(frame, 768), 0, "queue slow frame");
    CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "queue short frame");
    t += 50;
    ++g_xt_irq_rwble;
    for (u32 j = 0; j < 25; ++j) {
        g_s3_em_et[4] = j < 8 ? 8 : 0;
        poll(t + j, j < 8 || j >= 18);
        if (j == 8) {
            CHECK_EQ(PLCP1, 772, "768B head fits without interval negotiation");
            CHECK_EQ(g_s3_tx_pend_cnt, 1, "FIFO not reordered");
        }
        if (j == 16) CHECK_EQ(PLCP1, 68, "second frame started");
        if (j == 15 || j == 17) TXQ0 = 0;
    }
    CHECK_EQ(g_s3_tx_pend_cnt, 0, "same interval drains queue");
    poll(t + 28, 1);                         /* foreground pause invalidates cadence */
    for (u32 j = 29; j < 50; ++j) poll(t + j, 1);
    event_ticks(t + 50, 25, 11, 0);
    event_ticks(t + 75, 25, 11, 7);
    g_s3_coex_grants[3] = 1;
    event_ticks(t + 100, 25, 11, 0);         /* no faster path after bad readback */
    g_s3_coex_grants[3] = 0;
    g_s3_coex_last_us = t + 120;
    event_ticks(t + 125, 15, 1, 0);          /* change in interval */
    event_ticks(t + 140, 15, 1, 7);
    ++g_xt_irq_rwble;                         /* coalesced pair, discard sync */
    event_ticks(t + 155, 15, 1, 0);
    /* Lost anchors must never yield period-15 for short connections. */
    g_s3_tdm_cadence = 0;
    g_s3_coex_last_us = now - 3;
    event_ticks(now + 1, 15, 1, 0);
    event_ticks(now + 1, 15, 1, 7);
    for (u32 j = 0; j < 32; ++j) poll(now + 1, 1);
    poll(now + 1, 0);
    CHECK_EQ(g_s3_tdm_p0_len, 28, "bounded fallback after lost events");
    s3_coex_force_bt();
    /* The second event of a 23.75ms link may be later than 39ms. */
    g_s3_tdm_cadence = 0;
    g_s3_coex_last_us = now - 21;
    event_ticks(now + 1, 23, 1, 0);
    event_ticks(now + 1, 23, 1, 14);
    g_s3_conn_intv_ms = 25;
    t_pass("S3 cadence, FIFO, wrapping IRQ, short link and fallback");
}

extern void test_rwble_stamp(u32 us, u32 status);
extern u32 g_xt_irq_event;
static void rwble(u32 us, u32 status) {
    test_rwble_stamp(us, status);  /* same assembly as IRQ13, before ROM ACK */
    ++g_xt_irq_rwble;
}

static void test_rwble_events(void) {
    /* V4.3 rev 0.2: 15ms connection, normally every other event attended.
     * 100 events in 3s, with 3 longer multi-PDU events = 309 IRQs.
     * First polling tick is 720us after FINETGT. RX and END often
     * coalesce. No grant may depend on the peer skipping the next slot. */
    u32 t = now + 5;
    g_s3_tdm_cadence = 0;
    g_s3_conn_intv_ms = 15;
    manual_irq_time = 1;
    poll(t - 1, 1);
    hal_wifi_set_tx_rate(0);
    u32 count = g_xt_irq_rwble, grants = g_s3_coex_grants[0];
    for (u32 n = 0; n < 100; ++n, t += 30) {
        u32 anchor = t * 1000u - 720u;
        u32 multi = n == 7 || n == 49 || n == 86;
        u32 tail = multi ? 3 : 1;
        CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "queue before IRQ burst");
        rwble(anchor, 0x800);
        poll(t, 1);
        rwble(anchor + 1053, 0x04);
        if (multi) {
            g_s3_em_et[4] = 16;
            poll(t + 1, 1);
            rwble(anchor + 1761, 6);
            rwble(anchor + 2469, 6);
            poll(t + 2, 1);
            rwble(anchor + 3177, 6);
            g_s3_em_et[4] = 0;
        }
        rwble(anchor + (multi ? 3408 : 1284), multi ? 0x24 : 0x20);
        CHECK_EQ(g_xt_irq_rwble_us, anchor, "END does not move deadline");
        for (u32 j = tail; j < 30; ++j) {
            poll(t+j, j>=9 && (j<17 || j>=24));
            if (j==17) {
                CHECK_EQ(g_xt_irq_rwble_us, anchor, "skip keeps real FINETGT");
                CHECK(START0-anchor+(TIMER0&0xffffffu) <= 25000u, "second 15ms guard");
                CHECK_EQ(TXQ0&TX_BUSY,0,"no duplicate TX on skipped event");
            }
            if (j == tail) {
                CHECK_EQ(g_s3_tdm_p0_grace, 0, "no BLE mute on tagged event");
                CHECK_EQ(g_s3_tdm_p0_len, 9u - tail, "use original anchor");
                CHECK(START0 - anchor + (TIMER0 & 0xffffffu) <= 10000u, "5ms guard");
                CHECK_EQ(g_s3_tx_pend_cnt, 0, "FIFO drains every event");
                CHECK_EQ(PLCP1, 68, "actual TX");
            }
            if (j == tail + 2) TXQ0 = 0;
        }
    }
    CHECK_EQ(g_xt_irq_rwble - count, 309, "103 IRQ per second");
    CHECK_EQ(g_s3_coex_grants[0] - grants, 200, "one grant per candidate");
    t_pass("S3 measured 15ms link: 103 IRQ/s, 100 launches and 100 skip windows with 5ms guard");

    /* A cleared TXQ0 with PMD=5 is not an ACK. Keep the same DMA head,
     * lower the rate on the next grant and retire only on completion. */
    CHECK_EQ(hal_wifi_tx_raw(frame,1548),0,"queue MTU echo");
    for (u32 pass=0; pass<2; ++pass,t+=15) {
        u32 anchor=t*1000u-720u;
        rwble(anchor,0x800);
        poll(t,1);
        rwble(anchor+1053,4);
        rwble(anchor+1284,0x20);
        poll(t+1,0);
        CHECK_EQ(g_s3_tx_pend_cnt,1,"MTU pinned");
        CHECK_EQ(PLCP1,pass?0xa610:0x9610,"MTU 24M then 12M");
        CHECK_EQ(REG(0x600342fcu),0x144440,"data PTI 4");
        CHECK_EQ(REG(0x60034310u),pass?0x20400610:0x10400610,"matching HTSIG");
        CHECK_EQ(REG(0x60034314u)&0x00403fffu,0x004002e0,"legacy CTRL2");
        TXQ0=0;
        REG(0x60033ca8u)=0; REG(0x60033cb0u)=1;
        REG(0x60034320u)=pass?0xd20000:0xd45300;
        for(u32 j=2;j<15;++j)poll(t+j,j>=9);
        CHECK_EQ(g_s3_tx_pend_cnt,1-pass,"retain missing ACK only");
    }
    t_pass("S3 measured 1548 B PMD retry and positive completion");

    rwble(t * 1000u, 0x20);                /* orphan END */
    for (u32 i = 0; i < 45; ++i) poll(t + i, 1);
    t += 45;
    rwble(t * 1000u, 0x800);
    rwble(t * 1000u + 800, 0x40);          /* skip */
    rwble(t * 1000u + 900, 0x20);
    poll(t + 1, 1);
    t += 3;
    rwble(t * 1000u, 0x800);
    rwble(t * 1000u + 1284, 0x20);
    g_s3_em_et[4] = 8;
    poll(t + 2, 1);                         /* valid END, ET not idle */
    g_s3_em_et[4] = 0;
    REG(0x6000e168u) = 0x80000000u;
    poll(t + 3, 1);
    REG(0x6000e168u) = 0;
    poll(t + 4, 0);
    rwble(t * 1000u + 4500, 0x04);
    poll(t + 5, 1);                         /* late RX revokes grant */
    t += 7;
    rwble(t * 1000u, 0x800);
    rwble(t * 1000u + 1284, 0x20);
    g_s3_coex_llcp_hold_ms = t + 5;
    for (u32 j = 2; j < 10; ++j) poll(t + j, 1);
    t += 10;
    rwble(t * 1000u, 0x800);
    rwble(t * 1000u + 800, 0x800);
    rwble(t * 1000u + 1700, 0x20);
    poll(t + 2, 1);
    t += 10;
    /* All legal short HCI periods, including sub-ms tails. A 7.5ms
     * event has room for a single short frame, not arbitrary traffic. */
    hal_wifi_set_tx_rate(11);               /* 6M grant, 1ms minimum */
    for (u32 h = 6; h < 20; ++h, t += 30) {
        u32 period = h * 1250u;
        g_s3_conn_intv_ms = (h * 5u) >> 2;
        g_s3_tdm_cadence = 0;
        poll(t - 1, 1);
        CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "queue short OFDM");
        if (h == 6) {
            u32 late = t * 1000u - 1300u;
            rwble(late, 0x800);
            rwble(late + 1053, 0x04);
            rwble(late + 1284, 0x20);
            poll(t, 1);
            CHECK_EQ(g_s3_tx_pend_cnt, 1, "7.5ms: no room for full 1ms at 1300us");
            t += 15;
            poll(t - 1, 1);
        }
        u32 start = t * 1000u - (h == 6 ? 1250u : 1300u);
        rwble(start, 0x800);
        rwble(start + (h == 6 ? 1000u : 1053u), 0x04);
        rwble(start + (h == 6 ? 1231u : 1284u), 0x20);
        now = t;
        CLOCK = now * 1000u;
        s3_ble_ctrl_poll();
        CHECK_EQ(depth, 0, "mask after coalesced burst");
        if (g_s3_coex_phase) { t_puts("HCI units "); t_put_u32(h); t_puts("\n"); }
        CHECK_EQ(g_s3_coex_phase, 0, "all legal short intervals");
        CHECK_EQ(TIMER0 >> 31, 1, "bounded timer");
        CHECK(START0 - start + (TIMER0 & 0xffffffu) + 5000u <= period, "hard 5ms reserve");
        CHECK_EQ(g_s3_tx_pend_cnt, g_s3_tdm_p0_len==1, "single tick DMA remains pinned");
        REG(0x60033ca8u)=0; REG(0x60033cb0u)=1; REG(0x60034320u)=0;
        TXQ0 = 0;
        s3_coex_force_bt();
        CHECK_EQ(g_s3_tx_pend_cnt,0,"release short DMA after ACK");
    }
    hal_wifi_set_tx_rate(0);
    t_pass("S3 7.5..23.75ms tagged events and 5ms guard, no double start");
    g_xt_irq_event = 0;
    manual_irq_time = 0;
    g_s3_tdm_cadence = 0;
    g_s3_conn_intv_ms = 25;
    g_s3_tdm_irq_ms = now - 22;
    g_s3_coex_last_us = now - 7;
    t_pass("S3 orphan END, skipped event, coalescing, late IRQ, ET, PLL and LLCP");
}

static void test_final_gate(void) {
    u32 t = now + 5;
    poll(t - 1, 1);
    ++g_xt_irq_rwble;
    poll(t, 0);
    irq_on_mask = 1;                          /* between copy and final commit */
    CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "late IRQ defers TX");
    CHECK_EQ(TXQ0 & TX_BUSY, 0, "no TX after IRQ");
    CHECK_EQ(g_s3_tx_pend_cnt, 1, "preserve head after late IRQ");
    poll(t + 1, 1);
    poll(t + 24, 1);
    ++g_xt_irq_rwble;
    poll(t + 25, 0);
    CHECK_EQ(TXQ0 & TX_BUSY, TX_BUSY, "transmit after next anchor");
    TXQ0 = 0;
    g_s3_em_et[4] = 16;
    CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "late ET defers TX");
    CHECK_EQ(TXQ0 & TX_BUSY, 0, "no TX during active ET");
    g_s3_em_et[4] = 0;
    step_on_mask = 10;
    s3_wifi_flush_pending_tx();
    CHECK_EQ(TXQ0 & TX_BUSY, 0, "late tick prevents TX after copy");
    poll(t + 35, 1);
    poll(t + 49, 1);
    ++g_xt_irq_rwble;
    step_on_hint = 5;
    poll(t + 50, 1);
    poll(t + 55, 0);
    CHECK_EQ(g_s3_tdm_p0_len, 7, "recompute after network delay");
    CHECK_EQ(g_s3_tx_pend_cnt, 0, "retained FIFO head recovered");
    TXQ0 = 0;
    poll(t + 62, 1);
    t_pass("S3 final IRQ, ET and deadline checks after copy and network callback");
}

static void test_pll_clock_and_flash(void) {
    u32 t = now + 5, before = tunes;
    poll(t - 1, 1);
    ++g_xt_irq_rwble;
    poll(t, 0);
    REG(0x6000E168u) = 0x80000000u;
    hal_wifi_set_channel(1);
    CHECK_EQ(tunes, before, "no PLL programming while auto-hop is busy");
    REG(0x6000E168u) = 0;
    busy_on_pulse = 1;
    hal_wifi_set_channel(6);
    CHECK_EQ(tunes, before + 1, "frozen clock bounded without retries");
    CHECK_EQ(g_s3_wifi_ch_pend, 2, "frozen clock did not confirm frequency");
    CHECK_EQ(depth, 0, "unmask on clock fault");
    busy_on_pulse = 0;
    REG(0x6000E168u) = 0;
    poll(t + 10, 1);
    poll(t + 24, 1);
    ++g_xt_irq_rwble;
    poll(t + 25, 0);
    CHECK_EQ(g_s3_wifi_ch_pend, 0, "recover after stalled PLL");
    u32 aborts = g_s3_coex_tx_aborts;
    CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "in-flight frame before erase");
    flash_step = 1;
    flash_done = now + 2;
    s3_coex_prepare_flash();
    flash_step = 0;
    CHECK_EQ(g_s3_coex_tx_aborts, aborts, "completed TX preserved");
    CHECK_EQ(TIMER0 >> 31, 0, "timer disabled before cache off");
    CHECK_EQ(g_s3_coex_phase, 1, "BLE owns radio before erase");
    poll(t + 49, 1);
    ++g_xt_irq_rwble;
    poll(t + 50, 0);
    CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "stuck TX before flash");
    flash_step = 1;
    flash_done = 0;
    s3_coex_prepare_flash();
    flash_step = 0;
    CHECK_EQ(g_s3_coex_tx_aborts, aborts + 1, "abort only at deadline");
    CHECK_EQ(TIMER0 >> 31, 0, "release stalled window");
    CHECK_EQ(depth, 0, "balanced flash guard");
    TXQ0 = 0;
    g_s3_hci_conn_valid = 0;
    g_s3_ble_adv_active = 1;
    hint = WIFI_PTI_SCAN;
    t_pass("S3 PLL clock stall and flash preemption after TX completion or timeout");
}

static void test_et_without_irq(void) {
    u32 t = now + 5;
    g_s3_hci_conn_valid = 1;
    g_s3_ble_adv_active = 0;
    g_s3_conn_intv_ms = 25;
    hint = WIFI_PTI_DATA;
    g_s3_coex_last_us = t - 8;
    poll(t - 1, 1);
    ++g_xt_irq_rwble;
    poll(t, 0);
    g_s3_em_et[60] = 8; /* STARTED before the ISR updates the counter */
    poll(t + 1, 1);
    g_s3_em_et[60] = 0;
    poll(t + 24, 1);
    ++g_xt_irq_rwble;
    poll(t + 25, 0);
    REG(0x6003100Cu) = 0;
    poll(t + 26, 1);
    REG(0x6003100Cu) = 1u << 11;
    poll(t + 49, 1);
    ++g_xt_irq_rwble;
    poll(t + 50, 0);
    g_s3_em_et[4] = 1; /* fresh READY cannot delay return beyond deadline */
    poll(t + 60, 1);
    g_s3_em_et[4] = 0;
    t_pass("S3 immediate return on live BLE without IRQ, no READY overrun");
}

static u32 shared_pti(void) {
    return (REG(0x60035084u)&3)==3 &&
           (REG(0x60031150u)&0xf3)==0xf1 &&
           REG(0x6003115cu)==0xffffffffu && REG(0x60031160u)==0xffffffffu &&
           !(REG(0x600350b0u)&0xdf000000u) && !(REG(0x60035100u)&0xdf000000u) &&
           (REG(0x60035094u)&0xf000u)==(WIFI_PTI_BEACON<<12) &&
           (REG(0x60035090u)&15)==WIFI_PTI_BEACON &&
           (REG(0x600332acu)&15)==WIFI_PTI_DATA;
}
static u32 rx_paused(void) {
    return shared_pti() && !(REG(0x6002600Cu)&2);
}
static u32 listening(void) {
    return shared_pti() && (REG(0x6002600Cu)&2);
}

static void test_adv_rx(void) {
    u32 t = now+100;
    s3_coex_force_bt();
    g_s3_coex_last_us = t;
    g_s3_hci_conn_valid = 0;
    g_s3_ble_adv_active = 1;
    hint = WIFI_PTI_BEACON;
    poll(t,1);
    CHECK(listening(),"idle advertiser accepts beacon priority");
    CHECK_EQ(s3_coex_wifi_allowed(1),0,"advertising RX has no TX");
    CHECK_EQ(TIMER0>>31,0,"advertising RX has no reservation");
    ++g_xt_irq_rwble;
    g_s3_em_et[60] = 8;
    poll(t+1,1);
    CHECK(rx_paused() && !s3_coex_wifi_allowed(1),"idle PTI unchanged on live advertising slot");
    g_s3_em_et[60] = 0;
    poll(t+2,1);
    CHECK(listening(),"resume after advertising");
    hint = WIFI_PTI_SCAN;
    poll(t+3,1);
    CHECK(listening() && !s3_coex_wifi_allowed(1),"scan keeps PTI with TX excluded");
    s3_coex_force_bt();
    poll(t+3,1);
    CHECK(!shared_pti() && !(REG(0x6002600Cu)&2),"scan cannot arm PTI from scratch");
    hint = WIFI_PTI_DATA;
    g_s3_ble_adv_active = 0;
    poll(t+4,1);
    CHECK(!shared_pti() && !(REG(0x6002600Cu)&2),"shared path requires active BLE client");
    t_pass("S3 advertising RX, event and scan isolation");
}

static void test_stalled_anchor(void) {
    u32 t=now+200;
    s3_coex_force_bt();
    g_s3_hci_conn_valid=1; g_s3_ble_adv_active=0;
    g_s3_conn_intv_ms=7;
    g_s3_coex_last_us=t-100;
    ++g_xt_irq_rwble;
    g_s3_em_et[4]=8;
    poll(t,1);
    g_s3_em_et[4]=0;
    poll(t+2,1);
    poll(t+21,1);
    poll(t+22,0);
    CHECK_EQ(g_s3_tdm_p0_len,28,"fallback only after two periods plus 8ms");
    s3_coex_force_bt();
    t_pass("S3 stalled poll does not backdate fallback across fresh IRQ");
}

static void test_beacon_hold(void) {
    u32 t = now+100;
    s3_coex_force_bt();
    g_s3_hci_conn_valid=1;
    g_s3_conn_intv_ms=25;
    g_s3_tdm_cadence=0;
    g_s3_coex_last_us=t;
    hint=WIFI_PTI_DATA;
    poll(t,1);
    CHECK(listening(),"prearm RX");
    predict_break=1;
    beacon_at=t+1;
    ++g_xt_irq_rwble;
    g_s3_em_et[4]=8;
    poll(t+1,1);
    CHECK(rx_paused(),"retain PTI through beacon prediction");
    CHECK(!s3_coex_wifi_allowed(1) && !(TIMER0>>31),"no TX or timer at BLE anchor");
    poll(t+2,1);
    CHECK(rx_paused() && !s3_coex_wifi_allowed(1),"live event retains BLE PTI 15 and TX exclusion");
    s3_coex_force_bt();
    ++g_xt_irq_rwble;
    beacon_at=t+3;
    poll(t+3,1);
    CHECK(!shared_pti() && !(REG(0x6002600Cu)&2),"no new RX on live BLE");
    predict_break=0;
    g_s3_em_et[4]=0;
    t_pass("S3 predicted beacon does not override active ET at linked anchor");
}

static void test_guard_rx(void) {
    u32 t = now+100;
    g_s3_hci_conn_valid=1; g_s3_ble_adv_active=0;
    g_s3_conn_intv_ms=40;
    hint=WIFI_PTI_DATA;
    g_s3_tdm_cadence=0;
    g_s3_coex_last_us=t-3;
    s3_coex_force_bt();
    REG(0x60035094u)=0x43f152c7;
    REG(0x60035090u)=0x871232a3;
    REG(0x600332acu)=0xaaabbc47;
    poll(t-1,1);
    for(u32 n=0;n<3;n++) event_ticks(t+40*n,40,1,24);
    t+=120;
    ++g_xt_irq_rwble;
    g_s3_em_et[4]=8;
    poll(t,1);
    g_s3_em_et[4]=0;
    poll(t+1,0);
    CHECK(START0+(TIMER0&0xffffffu)<=1000u*(t+35),"timer clear at BLE -5ms");
    CHECK(listening(),"linked grant leaves BLE unmuted");
    for(u32 j=2;j<=34;++j)poll(t+j,j==34);
    CHECK(listening(),"passive RX allowed in TX reserve");
    CHECK_EQ(s3_coex_wifi_allowed(2),0,"receive cannot start TX");
    CHECK_EQ(TIMER0>>31,0,"no active Wi-Fi timer");
    CHECK_EQ(hal_wifi_tx_raw(frame,64),0,"queue while listening");
    CHECK_EQ(g_s3_tx_pend_cnt,1,"receive cannot drain TX");
    g_s3_em_et[4]=16;
    poll(t+35,1);
    CHECK(rx_paused() && !s3_coex_wifi_allowed(1),"no FORCE transition on early event");
    CHECK_EQ(TXQ0&TX_BUSY,0,"early event blocks TX");
    g_s3_em_et[4]=0;
    poll(t+36,1);
    CHECK(listening(),"restore passive RX only after ET");
    s3_coex_prepare_flash();
    CHECK(!shared_pti() && !(REG(0x6002600Cu)&2),"flash excludes shared RX");
    CHECK_EQ(REG(0x60035094u),0x43f152c7,"restore high RX nibble");
    CHECK_EQ(REG(0x60035090u),0x871232a3,"restore beacon nibble");
    CHECK_EQ(REG(0x600332acu),0xaaabbc47,"restore active RX and preserve ACK");
    poll(t+37,1);
    CHECK(listening(),"restart after flash");
    g_s3_coex_llcp_hold_ms=t+39;
    poll(t+38,1);
    CHECK(listening() && !s3_coex_wifi_allowed(1) && !(TIMER0>>31),"LLCP excludes TX without rerouting RX");
    poll(t+39,1);
    CHECK(listening(),"restart after LLCP");
    ++g_xt_irq_rwble;
    poll(t+40,0);
    CHECK_EQ(g_s3_tx_pend_cnt,0,"dequeue only in transmit phase");
    TXQ0=0;
    s3_coex_force_bt();
    CHECK(!shared_pti() && !(REG(0x6002600Cu)&2),"explicit BT ownership");
    g_s3_conn_intv_ms=25;
    t_pass("S3 reserve for early BLE, shared beacon RX, TX isolation and release");
}

static void test_dense_links(void) {
    u32 t = now + 5;
    g_s3_tdm_cadence = 0;
    poll(t - 1, 1);
    for (u32 n = 0; n < 3; ++n) event_ticks(t + 25*n, 25, 18, 0);
    event_ticks(t + 75, 25, 18, 0);
    CHECK(listening(), "late tail retains RX only");
    t += 100;
    hal_wifi_set_tx_rate(0);
    CHECK_EQ(hal_wifi_tx_raw(frame, 768), 0, "queue slow head");
    ++g_xt_irq_rwble;
    for (u32 j = 0; j < 25; ++j) {
        g_s3_em_et[4] = j < 11 ? 8 : 0;
        poll(t + j, j < 11 || j >= 19);
        if (j == 11) {
            CHECK_EQ(g_s3_tdm_p0_grace, 0, "drain inside the grant");
            CHECK_EQ(PLCP1, 772, "8ms slow head launched in 8ms window");
            CHECK_EQ(g_s3_tx_pend_cnt, 0, "slow head unblocks");
            CHECK_EQ(s3_coex_wifi_allowed(9), 0, "before the reserve");
        }
        if (j == 18) TXQ0 = 0;
        if (j == 19) CHECK_EQ(s3_coex_wifi_allowed(2), 0, "no rearm in RX tail");
    }
    t += 25;
    for (u32 n = 0; n < 3; ++n) event_ticks(t + 7*n, 7, 1, 0);
    event_ticks(t + 21, 7, 1, 0);
    CHECK(listening(),"passive RX in a short link without a grant");
    t += 28;
    for (u32 n = 0; n < 3; ++n) event_ticks(t + 10*n, 10, 2, 0);
    t += 30;
    ++g_xt_irq_rwble;
    g_s3_em_et[4] = 8;
    poll(t, 1);
    poll(t + 1, 1);
    g_s3_em_et[4] = 0;
    poll(t + 2, 0);
    CHECK_EQ(s3_coex_wifi_allowed(2), 1, "one short launch");
    CHECK_EQ(s3_coex_wifi_allowed(3), 0, "no long launch");
    CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "start shortest frame");
    CHECK_EQ(TXQ0 & TX_BUSY, TX_BUSY, "short frame armed");
    TXQ0 = 0; /* Radio can finish before the coarse clock advances. */
    CHECK_EQ(s3_coex_wifi_allowed(2), 0, "same tick does not replenish airtime");
    poll(t + 3, 0);
    CHECK_EQ(s3_coex_wifi_allowed(2), 0, "no second launch");
    TXQ0 = 0;
    poll(t + 4, 1);
    poll(t + 6, 1); /* slow poll */
    event_ticks(t + 10, 10, 2, 0);
    g_s3_conn_intv_ms = 25;
    g_s3_tdm_cadence = 0;
    t_pass("S3 four anchors, 25ms busy tails, RX at 7.5ms, one short TX at 10ms");
}

static void test_skew(void) {
    u32 t = now+100;
    extern u32 g_s3_tdm_sample_ms;
    g_s3_conn_intv_ms=40;
    manual_irq_time=1;
    s3_coex_force_bt();
    for(u32 n=0;n<3;n++,t+=80) {
        g_s3_tdm_irq_ms=t;
        g_s3_tdm_irq_seen=++g_xt_irq_rwble;
        g_xt_irq_rwble_us=1000u*t-750;
        g_s3_coex_last_us=t-2;
        g_s3_tdm_cadence=0u-(8192+40);
        now=t+(n==2?32:1);
        g_s3_tdm_sample_ms=now-1;
        CLOCK=1000u*now+250u+!!n;
        s3_ble_ctrl_poll();
        CHECK_EQ(depth,0,"balanced after skew");
        if(n==2) {
            CHECK_EQ(g_s3_coex_phase,1,"no shortened two-tick TX");
            CHECK_EQ(TIMER0>>31,0,"late timer never enabled");
        } else {
            CHECK_EQ(g_s3_tdm_p0_len,33-n,"shorten before enabling");
            CHECK_EQ(TIMER0&0xffffff,1000u*(33-n),"ROM length follows budget");
            CHECK(START0-g_xt_irq_rwble_us+(TIMER0&0xffffff)<=35000,"combined offsets");
            CHECK(s3_coex_wifi_allowed(33-n),"fits at START0");
            ++CLOCK;
            CHECK_EQ(s3_coex_wifi_allowed(33-n),n,"check again at commit");
        }
        s3_coex_force_bt();
    }
    manual_irq_time=g_s3_tdm_cadence=0;
    g_s3_conn_intv_ms=25;
    t_pass("S3 independent IRQ, grant and TX clock offsets");
}

/* The standalone arbiter harness has no network stack. Enable just
 * this one rate for late-window tests. The Wi-Fi suite tests AP policy. */
static u32 late_ofdm, late_launch_lag;
__attribute__((weak)) u32 mc_wifi_rt_short_rate(const u8 *p, u32 len, u32 saved, u32 us, u32 *launch_us) {
    if (p && len==1548 && !saved && !launch_us) {
        CHECK_EQ(us,(p[1]&8)?1800:1100,"budget follows Retry flag");
        return (p[1]&8)?10:9;
    }
    if (!late_ofdm || !p || len != 1556 || saved || us < 370 || us >= 1000) return 0;
    if (launch_us) {
        *launch_us = us - 370;
        CLOCK += late_launch_lag;
    }
    return 12;
}

static void test_systimer_millis(void) {
    extern u32 xt_systimer_millis(u32 hi,u32 lo);
    extern u32 xt_udiv64_32(u32 hi,u32 lo,u32 divisor);
    const u32 lo[]={0,1,127,128,15999,16000,16001,0xfffffffe,0xffffffff};
    for (u32 j=0; j<9; ++j) {
        for (u32 i=0; i<2048; ++i) {
            u32 hi=(i*0x9e3779b9u)&0xfffff;
            if (i==1) hi=0xfffff;
            if (i==2) hi=15999;
            if (i==3) hi=16000;
            CHECK_EQ(xt_systimer_millis(hi,lo[j]),xt_udiv64_32(hi,lo[j],16000),"SYSTIMER quotient");
        }
    }
    t_pass("S3 52-bit SYSTIMER boundaries and millisecond wrap");
}

static void test_late_ofdm(void) {
    extern u32 g_s3_tdm_sample_ms;
    manual_irq_time = late_ofdm = 1;
    g_s3_conn_intv_ms = 7;
    hal_wifi_set_tx_rate(0);
    CHECK_EQ(hal_wifi_tx_raw(frame,1556),0,"late head");
    CHECK_EQ(hal_wifi_tx_raw(frame,1556),0,"second late head");
    CHECK_EQ(hal_wifi_tx_raw(frame,1556),0,"wide late head");
    u32 aborts = g_s3_coex_tx_aborts;
    /* A proposed 875 us during a live BLE event must not replace
     * the previous, committed budget used by the TX encoder. */
    now += 10;
    g_s3_short_us = 367;
    g_s3_tdm_irq_ms = now-2;
    g_s3_tdm_sample_ms = now-1;
    g_s3_tdm_irq_seen = ++g_xt_irq_rwble;
    g_s3_coex_last_us = now-4;
    g_s3_tdm_cadence = 0u-(8192+7);
    CLOCK = now*1000u;
    g_xt_irq_rwble_us = CLOCK-1625;
    g_s3_em_et[4] = 8;
    s3_ble_ctrl_poll();
    CHECK_EQ(g_s3_short_us,367,"ET rejects tentative budget");
    CHECK(g_s3_coex_phase && !(TXQ0&TX_BUSY) && !depth,"no launch on live ET");
    g_s3_em_et[4] = 0;
    for (u32 step=0; step<56; ++step) {
        /* Try the first launch twice, one us late and exactly on time. */
        u32 n=step>1 ? step-1 : step;
        late_launch_lag=step==1 ? 6 : step==2 ? 5 : 0;
        now += 10;
        g_s3_tdm_irq_ms = now-(n<=2?3:2);
        g_s3_tdm_sample_ms = now-1;
        g_s3_tdm_irq_seen = ++g_xt_irq_rwble;
        g_s3_coex_last_us = now-4;
        g_s3_tdm_cadence = 0u-(8192+7);
        CLOCK = n==2 ? 0xffffff80u : now*1000u;
        /* At 599us the twelfth cancellation must keep the head.
         * At 600us the next head retires on its twelfth cancellation. */
        u32 elapsed = n<=2 ? 2125 : n<=42 ? 1901 : 1900;
        g_xt_irq_rwble_us = CLOCK-(n==0 ? 2147 : elapsed);
        REG(0x6003507Cu) = 0xfff0fff0u | (n & 15u);
        s3_ble_ctrl_poll();
        if (!n) {
            CHECK(g_s3_coex_phase && !(TXQ0&TX_BUSY),"refuse outside late guard");
            continue;
        }
        CHECK_EQ(START0,CLOCK-late_launch_lag,"exact late start");
        if (step==1) {
            CHECK(!(TXQ0&TX_BUSY) && !depth,"one us late, unlock without TX");
            CHECK_EQ(g_s3_tx_pend_cnt,3,"no dequeue when late");
            CHECK(!s3_coex_wifi_allowed(1),"missed opportunity spent");
            CLOCK=START0+375;
            s3_ble_ctrl_poll();
            CHECK(g_s3_coex_phase && !(TIMER0>>31),"release missed grant");
            continue;
        }
        u32 budget=n<=2?375:n<=42?599:600;
        CHECK_EQ(TIMER0&0xffffff,budget,"measured setup, exact remainder");
        CHECK_EQ(REG(0x60033D04u),0x420000ffu|((n&15u)<<12),"all 16 EDCA draws with data PTI, AIFS and timeout");
        CHECK_EQ(PLCP1,0xc618,"1556+4 at 54 Mbps");
        CHECK_EQ(TXQ0&TX_BUSY,TX_BUSY,"late armed");
        CHECK_EQ(g_s3_tx_pend_cnt,n<=2?3:n<=42?2:1,"head reserved until release");
        u8 *dma=(u8*)g_s3_tx_desc[1];
        CHECK(dma==g_s3_tx_pend_buf+1600*g_s3_tx_pend_tail,"pinned DMA source");
        CHECK_EQ(!!(dma[1]&8),n!=1 && n!=3 && n!=43,"Retry only for cancelled head");
        CHECK(!s3_coex_wifi_allowed(1),"no reuse");
        CLOCK = START0+budget-1;
        s3_ble_ctrl_poll();
        CHECK(!g_s3_coex_phase && (TXQ0&TX_BUSY),"drain through last us");
        if (n==2) TXQ0=0;
        if (n==4) ++g_xt_irq_rwble;
        if (n==5) g_s3_em_et[4]=8;
        if (n==6) TIMER0^=1;
        if (n==7) g_s3_coex_llcp_hold_ms=now+10;
        if (n<4 || n>6) ++CLOCK;
        s3_ble_ctrl_poll();
        g_s3_em_et[4]=g_s3_coex_llcp_hold_ms=0;
        CHECK(g_s3_coex_phase && !(TXQ0&TX_BUSY) && !(TIMER0>>31) && !depth,"late release");
        CHECK_EQ(g_s3_tx_pend_cnt,n==1?3:n<42?2:n<54?1:0,"retire on clear or retry bound");
    }
    CHECK_EQ(g_s3_coex_tx_aborts,aborts+53,"one completion and 53 cancellations");
    /* A controller stop bypasses the poll-loop handback. In both
     * cases Wi-Fi must be able to drain its queue with BLE off. */
    for (u32 busy=0; busy<=1; ++busy) {
        CHECK_EQ(hal_wifi_tx_raw(frame,1556),0,"stop head");
        now+=10;
        g_s3_tdm_irq_ms=now-2;
        g_s3_tdm_sample_ms=now-1;
        g_s3_tdm_irq_seen=++g_xt_irq_rwble;
        g_s3_coex_last_us=now-4;
        g_s3_tdm_cadence=0u-(8192+7);
        CLOCK=now*1000u;
        g_xt_irq_rwble_us=CLOCK-2000;
        s3_ble_ctrl_poll();
        CHECK((TXQ0&TX_BUSY) && g_s3_tx_pend_cnt==1,"stop with pinned DMA");
        if (!busy) TXQ0=0;
        s3_ble_ctrl_stop();
        CHECK(!depth && !g_s3_ble_running && !(TIMER0>>31) && !(TXQ0&TX_BUSY),"stop releases radio");
        CHECK_EQ(g_s3_tx_pend_cnt,busy,"retire completed DMA only");
        s3_wifi_flush_pending_tx();
        CHECK(!g_s3_tx_pend_cnt,"no stranded head after stop");
        CHECK_EQ(!!(TXQ0&TX_BUSY),busy,"ordinary retry after stop");
        if (busy) CHECK(g_s3_tx_buf[1]&8,"cancelled head retried");
        TXQ0=0;
        g_s3_ble_running=g_s3_coex_phase=1;
    }
    g_s3_conn_intv_ms=25;
    g_s3_tdm_cadence=manual_irq_time=late_ofdm=0;
    t_pass("S3 sub-ms deadline, exact 7.5ms, cancellation, FIFO retry and retirement");
}

static void test_short_ofdm(void) {
    u32 t=now+5;
    g_s3_conn_intv_ms=7;
    g_s3_coex_last_us=t-4;
    g_s3_tdm_cadence=0;
    poll(t-1,1);
    for(u32 j=0;j<3;j++) event_ticks(t+7*j,7,1,0);
    t+=21;
    hal_wifi_set_tx_rate(11);
    CHECK_EQ(hal_wifi_tx_raw(frame,128),0,"queue one fast frame");
    hal_wifi_set_tx_rate(0);
    /* At 1251us the head must remain queued. Use a fresh IRQ for retry. */
    manual_irq_time=1;
    g_xt_irq_rwble_us=1000u*(t+1)-1251;
    event_ticks(t,7,1,0);
    CHECK_EQ(g_s3_tx_pend_cnt,1,"too late for a 1ms launch");
    t+=7;
    ++g_xt_irq_rwble;
    now=t;
    g_xt_irq_rwble_us=CLOCK=1000u*t+500;
    g_s3_em_et[4]=8;
    s3_ble_ctrl_poll();
    CHECK(g_s3_coex_phase,"keep BLE during active ET");
    g_s3_em_et[4]=0;
    now=t+1;
    CLOCK+=1250;
    s3_ble_ctrl_poll();
    CHECK(!g_s3_coex_phase && START0==CLOCK,"sub-tick start");
    CHECK_EQ(TIMER0&0xffffff,1000,"single tick");
    CHECK_EQ(g_s3_tx_pend_cnt,1,"hold 1ms DMA to completion");
    CHECK_EQ(TXQ0&TX_BUSY,TX_BUSY,"short OFDM armed");
    CHECK_EQ(PLCP1,0xb084,"128B saved OFDM rate");
    CHECK(!s3_coex_wifi_allowed(1),"no same-tick reuse");
    u32 aborts=g_s3_coex_tx_aborts;
    now=t+2;
    CLOCK+=250;
    s3_ble_ctrl_poll();
    CHECK_EQ(g_s3_coex_tx_aborts,aborts,"do not abort short TX at tick rollover");
    CHECK(!g_s3_coex_phase && (TXQ0&TX_BUSY),"in-flight at 250us");
    CHECK(!s3_coex_wifi_allowed(1),"no second grant at tick rollover");
    CLOCK+=749;
    s3_ble_ctrl_poll();
    CHECK_EQ(g_s3_coex_tx_aborts,aborts,"in-flight at 999us");
    ++CLOCK;
    s3_ble_ctrl_poll();
    CHECK_EQ(g_s3_coex_tx_aborts,aborts+1,"abort exactly at 1000us");
    CHECK(!(TXQ0&TX_BUSY),"abort writes TXQ0");
    CHECK(g_s3_coex_phase && !(TIMER0>>31) && !depth,"return at timer end");
    CHECK_EQ(g_s3_tx_pend_cnt,1,"cancelled 1ms frame retained");
    now=t+8;
    CLOCK=1000u*now;
    rwble(CLOCK-1200,0x800);
    rwble(CLOCK-50,0x20);
    s3_ble_ctrl_poll();
    CHECK((TXQ0&TX_BUSY) && g_s3_tx_pend_cnt==1,"retry in next free tick");
    TXQ0=0; REG(0x60033ca8u)=0; REG(0x60033cb0u)=1; REG(0x60034320u)=0;
    CLOCK+=1000;
    ++now;
    s3_ble_ctrl_poll();
    CHECK_EQ(g_s3_tx_pend_cnt,0,"short ACK releases head");
    g_xt_irq_event=0;
    g_s3_conn_intv_ms=25;
    g_s3_tdm_cadence=0;
    manual_irq_time=0;
    t_pass("S3 7.5ms OFDM deadline, saved rate and delayed retry");
}

static void test_revalidate(void) {
    u32 t = now + 5;
    g_s3_conn_intv_ms = 25;
    g_s3_coex_last_us = t - 3;
    poll(t - 1, 1);
    for (u32 n = 0; n < 3; ++n) {
        ++g_xt_irq_rwble;
        g_s3_em_et[4] = 8;
        for (u32 j = 0; j < 25; ++j) poll(t + 25*n + j, 1);
    }
    t += 75;
    ++g_xt_irq_rwble;
    g_s3_em_et[4] = 0;
    poll(t, 0);
    CHECK_EQ(g_s3_tdm_p0_grace, 0, "internal drain active");
    now = t + 2;
    CHECK_EQ(s3_coex_wifi_allowed(2), 0, "late foreground cannot use stale grant");
    poll(t + 2, 1);
    CHECK_EQ(g_s3_tdm_cadence, 0, "slow poll revokes accelerated grant");
    t_pass("S3 accelerated TX stops across foreground stalls");
}

static void test_long_link(void) {
    u32 t = now + 5;
    g_s3_conn_intv_ms = 100;
    g_s3_coex_last_us = t - 3;
    poll(t - 1, 1);
    for (u32 n = 0; n < 4; ++n) {
        ++g_xt_irq_rwble;
        for (u32 j = 0; j < 100; ++j) {
            g_s3_em_et[4] = j == 0 ? 8 : 0;
            u32 wifi = n < 3 ? (j >= 1 && j < 29) :
                (j >= 1 && j < 37) || (j >= 39 && j < 75) || (j >= 77 && j < 94);
            poll(t + 100*n + j, !wifi);
        }
    }
    t_pass("S3 long interval reused after BLE checks, bounded by one anchor");

    /* Let a predicted beacon straddle the original release time.
     * Only the first break should move. The end stays anchored. */
    t += 400;
    predict_break = 1;
    beacon_at = t + 37;
    ++g_xt_irq_rwble;
    for (u32 j = 0; j < 100; ++j) {
        g_s3_em_et[4] = j == 0 ? 8 : 0;
        u32 wifi = (j >= 1 && j < 29) || (j >= 31 && j < 67) || (j >= 69 && j < 94);
        poll(t + j, !wifi);
    }
    predict_break = 0;
    t_pass("S3 beacon at handback moves the break without shifting BLE");
    g_s3_hci_conn_valid = 0;
    g_s3_ble_adv_active = 1;
    hint = WIFI_PTI_SCAN;
    g_s3_tdm_cadence = 0;
}

#ifndef COEX_ROM_ELF
static void test_timer_rejection(void) {
    for (fault = 1; fault <= 2; ++fault) {
        u32 count = g_s3_coex_grants[0];
        u32 t = now;
        g_s3_coex_grants[3] = 0; /* simulate a reboot for each fault */
        poll(t + 25, 0);
        CHECK_EQ(g_s3_coex_grants[3], 1, "sticky fallback on bad readback");
        poll(t + 53, 1);
        poll(t + 78, 1);
        poll(t + 92, 0);
        CHECK_EQ(g_s3_coex_grants[0], count, "software-only after error");
        poll(t + 120, 1);
    }
    t_pass("S3 timer programming and enable failures fall back to software");
    g_s3_hci_conn_valid = 1;
    g_s3_ble_adv_active = 0;
    g_s3_conn_intv_ms = 25;
    extern u32 g_s3_tdm_irq_ms;
    for (fault = 1; fault <= 2; ++fault) {
        g_s3_coex_grants[3] = 0;
        g_s3_coex_last_us = now - 4;
        g_s3_tdm_irq_ms = now;
        g_s3_tdm_cadence = 0u - (8192u + 25u);
        poll(now + 1, 1);
        CHECK_EQ(g_s3_coex_grants[3], 1, "failed dense grant detected");
        CHECK_EQ(g_s3_tdm_cadence, 0, "failed dense grant revoked");
    }
    t_pass("S3 no accelerated service after either timer readback fault");
}
#endif

#ifdef COEX_SWEEP
#include "coex_matrix.inc"
#else
static u32 rf_writes, rf_digest;
static void check_rf(u32 block, u32 host, u32 reg, u32 data) {
    u32 row[] = {block, host, reg, data};
    ++rf_writes;
    for (u32 i = 0; i < 4; ++i) rf_digest = (rf_digest ^ row[i]) * 16777619u;
}
static void check_rf_mask(u32 b, u32 h, u32 r, u32 hi, u32 lo, u32 value) {
    CHECK_EQ(rf_writes, 35, "RF mask operation in order");
    check_rf(b, h, r, hi);
    rf_digest = (rf_digest ^ lo) * 16777619u;
    rf_digest = (rf_digest ^ value) * 16777619u;
}

static void test_radio_init(void) {
    extern u32 s3_ble_dyn_prio_get(u8 *, u8 *);
    u8 p[5] = {23, 23, 23, 23, 23};
    CHECK_EQ(s3_ble_dyn_prio_get(p+1, p+3), 0, "OSI +176 succeeds");
    CHECK_EQ(p[1] | p[3], 0, "both dynamic priority flags disabled");
    CHECK_EQ(p[0]+p[2]+p[4], 69, "ROM outputs are bytes");
    p[1] = p[3] = 9;
    CHECK_EQ(s3_ble_dyn_prio_get(p+1, 0), 0x102, "missing second output");
    CHECK_EQ(s3_ble_dyn_prio_get(0, p+3), 0x102, "missing first output");
    CHECK_EQ(p[1] | p[3], 0, "initialize valid output on error");
    t_pass("S3 BLE OSI +176 output width, flags and invalid pointers");

    extern u32 *g_s3_phy_funs;
    extern void _s3_wifi_i2c_rf_cfg(void);
    static u32 phy[0x19c/4];
    u32 *old = g_s3_phy_funs;
    phy[0x190/4] = (u32)check_rf;
    phy[0x198/4] = (u32)check_rf_mask;
    g_s3_phy_funs = phy;
    for (u32 i=0; i<2; ++i) {
        rf_writes = 0;
        rf_digest = 2166136261u;
        _s3_wifi_i2c_rf_cfg();
        CHECK_EQ(rf_writes, 39, "all RF writes");
        CHECK_EQ(rf_digest, 0xca5a9ef6u, "ordered arguments of CX15 ROM calls");
    }
    g_s3_phy_funs = old;
    t_pass("S3 RF init and wake ROM writes match CX15");
}

#define EDCA REG(0x60033D04u)
#define PLCP2 REG(0x600342FCu)
#define DONE REG(0x60033CB0u)
#define ERROR_IRQ REG(0x60033CA8u)
#define PMD REG(0x60034320u)

static u32 complete_in_us, completion_pmd;
void test_tx_delay(u32 us) {
    if (!complete_in_us) return;
    if (us < complete_in_us) {
        complete_in_us -= us;
        return;
    }
    complete_in_us = 0;
    PMD = completion_pmd;
    DONE = 1;
}

static void test_solo(void) {
    extern u32 hal_wifi_poll_rx(u8 *, u32);
    extern i32 hal_wifi_tx_wait_ack(u32);
    extern u32 s3_wifi_tx_result(void), g_s3_rx_desc[];
    extern u32 g_s3_tx_pend_head;
    extern u8 g_s3_tx_cw[];
    u8 pkt[34] = {8, 9, 0, 0, 2}; /* final attempt for the CW table */
    g_s3_wifi_up = 1;
    g_esp_sim_flash_ptr = g_s3_ble_running = g_s3_coex_phase = g_s3_wifi_ch_pend = 0;
    g_s3_tx_pend_cnt = g_s3_tx_pend_head = g_s3_tx_pend_tail = 0;
    g_s3_tx_cw[0] = g_s3_tx_cw[1] = 0;
    REG(0x6003507Cu) = ~0u;
    hal_wifi_set_tx_rate(11);
    static const u8 cw[] = {15, 31, 63, 63, 63, 127, 255, 255, 15};
    static const u8 result[] = {4, 1, 2, 3, 3, 1, 2, 2, 0};
    static const u32 status[] = {0, 0, 0x5000, 0, 0x40c0, 0x4003, 0x4002, 0x5000, 0};
    for (u32 i=0; i<sizeof(cw); ++i) {
        TXQ0 = 0;
        DONE = i != 0;
        ERROR_IRQ = i==1 ? 1 : (i==3 ? 65536 : 0);
        PMD = status[i];
        CHECK_EQ(s3_wifi_tx_result(), result[i], "TX cause");
        CHECK_EQ(hal_wifi_tx_wait_ack(0), i==8, "confirmed ACK only");
        CHECK_EQ(hal_wifi_tx_raw(pkt, 32), 0, "solo TX");
        CHECK_EQ(EDCA, 0x420000ffu | ((u32)cw[i]<<12), "solo CW progression");
        CHECK_EQ(PLCP2, 0x144440, "solo data PTI");
        CHECK_EQ(REG(0x60034314u) & 0x00403fffu, 0x004002e0, "legacy OFDM CTRL2");
        CHECK_EQ(REG(0x60034310u), 0x30400024, "legacy OFDM HTSIG");
        CHECK_EQ(g_s3_tx_pend_cnt, 0, "no duplicate software retry");
    }
    t_pass("S3 TX status, CW escalation, saturation, error hold and ACK reset");
    static const u8 pti[] = {2,1,1,2,3,3,4,4,10,1,14,4};
    for (u32 i=0; i<sizeof(pti); ++i) {
        TXQ0 = 0;
        pkt[0] = i<8 ? 0x88 : (i==8 ? 0x48 : (i==9 ? 0xb0 : (i==10 ? 0x80 : 8)));
        pkt[1] = i<4 ? 3 : 1;
        pkt[4] = i>=10 ? 255 : 2;
        pkt[16] = 255; /* ToDS destination multicast, receiver unicast */
        pkt[i<4 ? 30 : 24] = i;
        CHECK_EQ(hal_wifi_tx_raw(pkt, 32), 0, "PTI launch");
        CHECK_EQ(EDCA, ((u32)(pti[i]>10 ? 10 : pti[i])<<28) | 0x0200f0ffu, "EDCA PTI");
        CHECK_EQ(PLCP2, 0x100000u | pti[i]*0x11110u, "PLCP2 PTI");
        CHECK_EQ((TXQ0>>24)&1, i<10, "ACK by receiver address");
        TXQ0 = 0;
        CHECK_EQ(hal_wifi_tx_wait_ack(0), i<10, "no group ACK");
    }
    t_pass("S3 frame PTI, QoS WDS offset, group and ToDS ACK policy");

    u8 pm[24] = {0x48, 0x11, 0, 0, 2};
    TXQ0 = 0xc0000000u;
    CHECK_EQ(hal_wifi_tx_raw(pm, sizeof(pm)), -1, "busy PM=1 never queued");
    CHECK_EQ(g_s3_tx_pend_cnt, 0, "no deferred sleep announcement");
    TXQ0 = 0;
    g_s3_tx_cw[0] = 127;
    CHECK_EQ(hal_wifi_tx_raw(pm, sizeof(pm)), 0, "launch PM=1");
    TXQ0 = DONE = ERROR_IRQ = 0;
    PMD = 0x00d40000u;
    complete_in_us = 127;
    completion_pmd = 0x00ce0000u;
    CHECK_EQ(s3_wifi_tx_result(), 4, "old successful PMD is stale until CB0");
    CHECK_EQ(hal_wifi_tx_wait_ack(100), 0, "no sleep on early PLCP release");
    CHECK_EQ(complete_in_us, 27, "bounded completion wait");
    CHECK_EQ(hal_wifi_tx_raw(pm, sizeof(pm)), -1, "pending completion still owns DMA");
    CHECK_EQ(hal_wifi_tx_wait_ack(27), 1, "delayed PM=1 ACK");
    CHECK_EQ(g_s3_tx_cw[0], 15, "ACK resets CW before next launch");
    CHECK_EQ(hal_wifi_tx_wait_ack(0), 0, "consume ACK only once");
    CHECK_EQ(hal_wifi_tx_raw(pm, sizeof(pm)), 0, "launch second PM=1");
    TXQ0 = DONE = 0;
    complete_in_us = 116;
    completion_pmd = 0x00d05300u;
    CHECK_EQ(hal_wifi_tx_wait_ack(8000), 0, "latched ACK timeout forbids sleep");
    CHECK_EQ(s3_wifi_tx_result(), 2, "CB0 validates PMD, does not imply ACK");
    CHECK_EQ(g_s3_tx_cw[0], 31, "single backoff for missing ACK");
    CHECK_EQ(TXQ0, 0, "never retry PM=1");
    CHECK_EQ(hal_wifi_tx_raw(pm, sizeof(pm)), 0, "launch stuck PM=1");
    CHECK_EQ(hal_wifi_tx_wait_ack(20), 0, "pending PM=1 expires");
    CHECK_EQ(TXQ0 >> 30, 0, "expired PM=1 disarmed before PM=0");
    CHECK_EQ(g_s3_tx_cw[1], 0, "expired PM=1 releases its ACK");
    t_pass("S3 PS=1 admission, delayed ACK, stale PMD and ACK timeout");

    pkt[0] = 8; pkt[1] = 0x41; pkt[4] = 2; pkt[22] = 0x70;
    CHECK_EQ(hal_wifi_tx_raw(pkt, 32), 0, "direct solo unicast");
    CHECK_EQ(hal_wifi_tx_wait_ack(0), 0, "nonblocking poll of busy data");
    CHECK_EQ(TXQ0 >> 30, 3, "poll leaves unrelated data armed");
    TXQ0 = DONE = 0;
    complete_in_us = 2158;
    completion_pmd = 0x00cd0000u;
    CHECK_EQ(hal_wifi_tx_wait_ack(2158), 1, "data ACK delayed over 2ms");
    CHECK_EQ(hal_wifi_tx_raw(pkt, 32), 0, "solo data before timeout");
    TXQ0 = 0; DONE = 1; PMD = 0x00bb5300u;
    CHECK_EQ(hal_wifi_tx_wait_ack(0), 0, "one data retry in flight");
    CHECK_EQ(TXQ0 >> 30, 3, "rearmed on ACK timeout");
    CHECK_EQ(g_s3_tx_buf[1], 0x49, "retry bit on DMA copy");
    CHECK_EQ(g_s3_tx_buf[22], 0x70, "retry preserves sequence");
    CHECK_EQ(pkt[1], 0x41, "caller bytes unchanged");
    TXQ0 = 0;
    CHECK_EQ(hal_wifi_tx_wait_ack(0), 0, "final data timeout");
    CHECK_EQ(TXQ0, 0, "no retry loop");
    CHECK_EQ(hal_wifi_tx_raw(pkt, 32), 0, "subsequent data launch");
    TXQ0 = PMD = 0;
    CHECK_EQ(hal_wifi_tx_wait_ack(0), 1, "subsequent ACK");
    t_pass("S3 solo late data completion and single bounded retry");

    /* Poll across WDEV wrap, preserve an active RX ring, then restart an
     * exhausted one. TX abort must leave the next FIFO frame intact. */
    CLOCK = ~50000u;
    pkt[4] = 2;
    pkt[5] = 43;
    CHECK_EQ(hal_wifi_tx_raw(pkt, 32), 0, "launch before wrap");
    pkt[5] = 87;
    CHECK_EQ(hal_wifi_tx_raw(pkt, 32), 0, "queue behind busy TX");
    CHECK_EQ(g_s3_tx_pend_cnt, 1, "defer without spinning");
    REG(0x60033084u) = 1u<<31;
    REG(0x6003308Cu) = 1;
    REG(0x60033088u) = 99;
    ERROR_IRQ = 1;
    CLOCK += 99999;
    hal_wifi_poll_rx(frame, sizeof(frame));
    CHECK_EQ(g_s3_tx_buf[5], 43, "live DMA untouched");
    CHECK_EQ(REG(0x60033088u), 99, "active RX not reset");
    REG(0x6003308Cu) = 0;
    CLOCK++;
    hal_wifi_poll_rx(frame, sizeof(frame));
    CHECK_EQ(REG(0x60033088u), (u32)g_s3_rx_desc, "RX ring restored");
    CHECK_EQ(g_s3_tx_buf[5], 87, "send next frame after a stuck TX");
    CHECK_EQ(g_s3_tx_pend_cnt, 0, "FIFO drained");
    CHECK_EQ(g_s3_tx_cw[0], 15, "abort discards stale collision");
    t_pass("S3 nonblocking solo RX and stalled TX recovery across WDEV wrap");
}

/* ROM boundary for the Repeater's on-demand BLE transport. The host,
 * NUS queues, ACL packetizer, TDM, Wi-Fi driver and stop path are real. */
u32 test_boot_scratch[24], g_xt_irq_btbb;
void hal_delay_ms(u32 delay) { now += delay; }
void hal_rng_fill(u8 *out, u32 len) { while (len--) *out++ = 0; }
static u32 ota_notifications;
u32 test_start_adv(const u8 *ad, u32 len, const u8 *rsp, u32 n) {
    const char name[] = "MeshCore-OTA-R";
    CHECK(ad && len && n == sizeof(name) + 1, "OTA scan response");
    for (u32 i=0; i<sizeof(name)-1; i++) CHECK_EQ(rsp[i+2], name[i], "OTA prefix");
    g_s3_ble_adv_active = 1;
    return 0;
}
void test_send_hci(const u8 *p, u32 len) {
    if (p[0] == 1) {
        CHECK(len == 7 && p[1] == 6 && p[2] == 4, "HCI disconnect on stop");
        g_s3_hci_conn_valid = 0;
        return;
    }
    CHECK(len == 13 && p[0] == 2 && p[7] == 4 && p[9] == ATT_OP_HANDLE_VALUE_NTF &&
          p[10] == 11u && p[11] == 0 && p[12] == OTA_ERR_NO_SESSION, "OTA status via NUS TX handle");
    ota_notifications++;
}

static void test_repeater_ota(void) {
    extern u32 hal_ble_start(const char *, u32, const u8 *, u32, u32);
    extern void hal_ble_stop(void), _s3_rxq_push(const u8 *, u32);
    extern u32 hal_ble_recv_frame(u8 *, u32), hal_ble_send_frame(const u8 *, u32);
    extern i32 hal_wifi_tx_wait_ack(u32);
    extern u32 g_s3_coex_shared, g_s3_ble_is_ota, g_s3_hci_conn_handle, g_s3_hci_encrypted;
    extern u8 g_s3_tx_cw[], g_s3_ble_host[];
    u8 pm[24] = {0x48, 0x11, 0, 0, 2}, msg[8] = {REQ_TYPE_OTA_STATUS, 0, 0};
    u32 aborts = g_s3_coex_tx_aborts;
    TXQ0 = ERROR_IRQ = PMD = TIMER0 = 0;
    DONE = 1;
    now = 90000;
    CLOCK = now * 1000;
    hint = WIFI_PTI_DATA;
    CHECK_EQ(hal_wifi_tx_raw(pm, sizeof(pm)), 0, "solo PM=1");
    TXQ0 = 0;
    CHECK_EQ(hal_wifi_tx_wait_ack(100), 1, "solo PS ACK before BLE");
    CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "solo TX at BLE start");
    DONE = 0;
    CHECK((TXQ0 & TX_BUSY) && g_s3_tx_cw[1], "unicast owned before BLE");
    CHECK_EQ(hal_ble_start("R", 0, NULL, 0, 1), 1, "start OTA transport");
    CHECK(g_s3_ble_running && g_s3_ble_is_ota && g_s3_coex_phase, "controller owns radio");
    CHECK_EQ(hal_wifi_tx_wait_ack(100), 0, "no solo PS during OTA");
    poll(90039, 0);
    CHECK(TXQ0 & TX_BUSY, "do not replace busy solo DMA");
    poll(90039 + g_s3_tdm_p0_len + g_s3_tdm_p0_grace, 1);
    CHECK_EQ(g_s3_coex_tx_aborts, aborts + 1, "retire stalled TX at handback");
    CHECK(!(TXQ0 & TX_BUSY) && !g_s3_tx_cw[1], "preempted frame no longer owns ACK");
    poll(now + 39, 0);
    CHECK(g_s3_coex_shared && !(g_s3_wifi_ch_pend), "shared RX and restored Wi-Fi channel");

    /* Simulate an authenticated peer and an idle OTA dispatcher. No
     * image transfer or flash operation is required for STATUS. */
    g_s3_hci_conn_valid = g_s3_hci_encrypted = g_s3_hci_conn_handle = 1;
    g_s3_ble_host[BLE_OFF_AUTH] = g_s3_ble_host[BLE_OFF_CCCD] = 1;
    _s3_rxq_push(msg, 3);
    msg[0] = 0;
    CHECK_EQ(hal_ble_recv_frame(msg, sizeof(msg)), 3, "OTA status RX");
    CHECK_EQ(msg[0], REQ_TYPE_OTA_STATUS, "OTA status opcode");
    msg[0] = OTA_ERR_NO_SESSION;
    CHECK_EQ(hal_ble_send_frame(msg, 1), 1, "OTA status reply");
    CHECK_EQ(ota_notifications, 1, "one notification on HCI");
    hal_ble_stop();
    CHECK(!g_s3_ble_running && !g_s3_coex_phase && !g_s3_coex_shared &&
          !g_s3_hci_conn_valid && !(TIMER0 >> 31), "stop returns radio to solo");
    CHECK_EQ(hal_wifi_tx_raw(pm, sizeof(pm)), 0, "solo PM=1 after OTA");
    TXQ0 = DONE = 0;
    complete_in_us = 125;
    completion_pmd = 0x00ce0000u;
    CHECK_EQ(hal_wifi_tx_wait_ack(8000), 1, "solo PS ACK after OTA");
    CHECK_EQ(g_s3_tx_cw[0], 15, "clean CW after OTA");
    CHECK_EQ(g_s3_tx_pend_cnt, 0, "no leaked TX");
    t_pass("S3 Repeater solo PS, OTA BLE lifecycle, TX preemption and return to PS");
}

u32 test_rfpll_busy;
static void test_track_timeout(void) {
    extern void s3_bt_track_rfpll(void);
    extern u32 *g_s3_phy_funs, g_s3_rf_track_timeouts;
    u32 *old=g_s3_phy_funs, dummy=0, timeouts=g_s3_rf_track_timeouts;
    u32 ctrl=REG(0x6000e0c4u);
    g_s3_phy_funs=&dummy;
    test_rfpll_busy=0x80000000u;
    REG(0x6000e0c4u)=0x41000005u;
    s3_bt_track_rfpll();
    CHECK_EQ(g_s3_rf_track_timeouts,timeouts+1,"one timeout after 2000 busy reads");
    CHECK_EQ(REG(0x6000e0c4u),0x41000005u,"busy hop restores original RFPLL control");
    CHECK_EQ(depth,0,"track timeout restores interrupts");
    g_s3_phy_funs=old;
    REG(0x6000e0c4u)=ctrl;
    test_rfpll_busy=0;
    t_pass("S3 RFPLL busy after ET check exits before VCO or I2C");
}

static void test_all_intervals(void) {
    extern u32 g_s3_tdm_sample_ms;
    s3_coex_force_bt();
    g_s3_hci_conn_valid=1; g_s3_ble_adv_active=0;
    manual_irq_time=1;
    hint=WIFI_PTI_DATA;
    hal_wifi_set_tx_rate(0);
    u32 t=now+100;
    for(u32 h=20;h<=3200;++h) {
        u32 period=h*1250u, start=t*1000u, ms=(h*5u)>>2;
        g_s3_conn_intv_ms=ms;
        g_s3_tdm_sample_ms=t-1;
        rwble(start,0x800);
        poll(t,1);
        rwble(start+810,4);
        poll(t+1,1);
        rwble(start+1310,0x24);
        poll(t+2,0);
        CHECK_EQ(g_xt_irq_rwble_us,start,"FINETGT retained");
        CHECK_EQ(g_xt_irq_event,0u-ms,"END validates exact period");
        CHECK_EQ(g_s3_tdm_p0_grace,0,"every interval drains inside grant");
        CHECK(START0-start+(TIMER0&0xffffffu)+5000u<=period,"reserve on long links");
        CHECK(listening(),"PTI enabled on all links");
        if(h==28 || h==42 || h==3200) {
            CHECK_EQ(hal_wifi_tx_raw(frame,1548),0,"direct reply under grant");
            CHECK_EQ(g_s3_tx_pend_cnt,1,"direct head pinned");
            CHECK_EQ(PLCP1,0x9610,"24M on long grant");
            REG(0x60033ca8u)=0; REG(0x60033cb0u)=0;
            REG(0x60034320u)=0xd45300; TXQ0=0;
            poll(t+3,0);
            CHECK_EQ(g_s3_tx_pend_cnt,1,"no decision from stale PMD with CB0 clear");
            REG(0x60033cb0u)=1; REG(0x60034320u)=0xd40000;
            poll(t+4,0);
            CHECK_EQ(g_s3_tx_pend_cnt,0,"delayed ACK retires once before W1C");
        }
        /* Stamp an IRQ inside the grant. It may cancel TIMER0 only. */
        rwble(start+4900,h==42 ? 0x800 : 4);
        if (h==42) CHECK(rx_paused(),"FINETGT closes RX before foreground or ROM");
        poll(t+5,1);
        CHECK((h==42 ? rx_paused() : listening()) && !s3_coex_wifi_allowed(1),"yield retains PTI, no TX");
        t+=ms+3;
    }
    t_pass("S3 all 25..4000ms FINETGT/END intervals, direct TX and delayed ACK");
    s3_coex_force_bt();
    g_s3_tdm_cadence=g_xt_irq_event=manual_irq_time=0;
    g_s3_hci_conn_valid=0;g_s3_ble_adv_active=1;hint=WIFI_PTI_SCAN;
    g_s3_conn_intv_ms=100;
}

/* A late foreground sample does not make the hardware FINETGT disappear.
 * Poll at a different point in the millisecond to replay the RO361 trace. */
static void test_tagged_poll_gap(void) {
    u32 t = now + 100;
    s3_coex_force_bt();
    g_s3_hci_conn_valid = 1;
    g_s3_ble_adv_active = 0;
    manual_irq_time = 1;
    hint = WIFI_PTI_DATA;
    g_s3_conn_intv_ms = 15;
    rwble(t*1000u, 0x800);
    poll(t, 1);
    rwble(t*1000u+1310, 0x24);
    now = t+2;
    CLOCK = now*1000u+230;
    s3_ble_ctrl_poll();
    CHECK_EQ(g_s3_coex_phase, 0, "valid END despite poll gap");
    CHECK_EQ(g_s3_tdm_p0_len, 7, "seven ms timer before gap");
    u32 start = START0;
    now += 2;
    CLOCK = start + 1855;
    s3_ble_ctrl_poll();
    CHECK_EQ(g_s3_coex_phase, 0, "1855us is not a lost anchor");
    CHECK_EQ(START0, start, "no rearm across poll gap");
    CHECK_EQ(g_s3_tdm_cadence, 0u-8192-15, "tagged END survives 2ms");
    now += 5;
    CLOCK = start + 7100;
    s3_ble_ctrl_poll();
    CHECK_EQ(g_s3_coex_phase, 1, "late poll still closes expired grant");
    s3_coex_force_bt();
    g_s3_tdm_cadence = g_xt_irq_event = manual_irq_time = 0;
    g_s3_hci_conn_valid = 0;
    g_s3_ble_adv_active = 1;
    hint = WIFI_PTI_SCAN;
    g_s3_conn_intv_ms = 100;
    t_pass("S3 1855us in a 7ms timer: preserve tagged END, expire on time");
}

/* Run several genuine ENDs k intervals apart.  The unoccupied candidate
 * slots get a queued frame each.  No simulated END is injected in a skip. */
static void test_peripheral_latency(void) {
    u32 t = now+100, count = 0;
    s3_coex_force_bt();
    g_s3_hci_conn_valid = 1;
    g_s3_ble_adv_active = 0;
    g_s3_conn_intv_ms = 35;
    manual_irq_time = 1;
    hint = WIFI_PTI_DATA;
    hal_wifi_set_tx_rate(0);
    for (u32 k=1; k<=8; ++k) {
        u32 anchor = t*1000u;
        rwble(anchor, 0x800);
        poll(t, 1);
        rwble(anchor+900, 4);
        rwble(anchor+1320, 0x20);
        for (u32 slot=0; slot<k; ++slot, t+=35) {
            u32 before = g_s3_coex_grants[0];
            u32 gap = 2+((k+slot)&3u);
            CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "35ms FIFO space");
            CHECK_EQ(g_s3_tx_pend_cnt, 1, "one pending reply");
            if (slot) {
                g_s3_em_et[4]=8;
                poll(t+2, 1);
                g_s3_em_et[4]=0;
                REG(0x6000e168u)=0x80000000u;
                poll(t+3, 1);
                REG(0x6000e168u)=0;
            }
            poll(t+(slot ? 3 : 0)+gap, 0);
            CHECK_EQ(g_s3_coex_grants[0], before+1, "k*35ms grants");
            CHECK_EQ(g_xt_irq_rwble_us, anchor, "skip keeps real anchor");
            CHECK_EQ(g_s3_tx_pend_cnt, 0, "queue drained on every skip");
            CHECK_EQ(g_s3_tdm_p0_grace, 0, "latency never enters fallback");
            CHECK(START0 - t*1000u + (TIMER0 & 0xFFFFFFu) <= 30000u,
                  "5ms before nearest candidate, not expected next END");
            TXQ0=0;
            poll(t+14, 0);
            poll(t+30, 1);
            poll(t+34, 1);
            ++count;
        }
    }
    CHECK_EQ(count, 36, "35ms queue service k=1..8");
    poll(t+5, 1);
    poll(t+40, 1);
    CHECK(!s3_coex_wifi_allowed(1), "old tag expires after 8 periods");
    /* 42 * 1250 us, including a COEX_CLK wrap. Rounding to 52 ms would
     * enter the last skipped slot before its actual boundary. */
    g_s3_conn_intv_ms = 52;
    t += 100;
    u32 start = 0xfffc0000u;
    now = t; CLOCK = start;
    rwble(start, 0x800);
    s3_ble_ctrl_poll();
    rwble(start+1300, 0x20);
    now = t+2; CLOCK = start+2000;
    s3_ble_ctrl_poll();
    CHECK_EQ(g_s3_coex_phase, 0, "52.5 first window");
    now = t+40; CLOCK = start+40000;
    s3_ble_ctrl_poll();
    for (u32 k=1; k<=7; ++k) {
        u32 slot = k*52500u;
        now = t+52*k+(k>>1)-1;
        CLOCK = start + slot-500;
        s3_ble_ctrl_poll();
        CHECK_EQ(g_s3_coex_phase, 1, "do not round through a BLE boundary");
        now += 4; CLOCK = start+slot+3000;
        s3_ble_ctrl_poll();
        CHECK_EQ(g_s3_coex_phase, 0, "52.5 skip service");
        CHECK(START0 - (start+slot) + (TIMER0&0xffffffu) <= 47500u,
              "fractional reserve across wrap");
        now += 40; CLOCK = start+slot+43000;
        s3_ble_ctrl_poll();
    }
    s3_coex_force_bt();
    g_s3_tdm_cadence = g_xt_irq_event = manual_irq_time = 0;
    g_s3_hci_conn_valid = 0;
    g_s3_ble_adv_active = 1;
    hint = WIFI_PTI_SCAN;
    g_s3_conn_intv_ms = 100;
    t_pass("S3 35ms peripheral latency k=1..8, poll gaps 2..5ms, idle ET/PLL and FIFO");
}

void test_main(void) {
    test_handover();
    test_tx_budget();
    test_repeated_handover();
    test_wrap();
    test_retune_grant();
    test_priorities();
    test_fallback_guards();
    test_late_event_end();
    test_link_deadlines();
    test_short_retune();
    test_queued_airtime();
    test_cadence();
    test_rwble_events();
    test_final_gate();
    test_pll_clock_and_flash();
    test_et_without_irq();
    test_adv_rx();
    test_stalled_anchor();
    test_beacon_hold();
    test_guard_rx();
    test_dense_links();
    test_skew();
    test_short_ofdm();
    test_systimer_millis();
    test_late_ofdm();
    test_revalidate();
    test_long_link();
    test_track_timeout();
    test_all_intervals();
    test_tagged_poll_gap();
    test_peripheral_latency();
#ifndef COEX_ROM_ELF
    test_timer_rejection();
#endif
    test_radio_init();
    test_solo();
    test_repeater_ota();
    sys_exit(0);
}
#endif
