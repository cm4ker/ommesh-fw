/* ESP32-S3 BLE/Wi-Fi coexistence with deterministic time and simulated MMIO. */
#include "test_harness.h"

volatile u32 regs[0x36000 / 4];
extern void s3_ble_ctrl_poll(void);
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
extern u8 g_s3_tx_buf[];

extern u32 g_s3_hci_conn_valid, g_s3_conn_intv_ms, g_s3_coex_llcp_hold_ms;
extern u32 g_s3_ble_adv_active;
u32 g_esp_sim_flash_ptr = 1u;
u32 g_xt_irq_rwble, g_s3_em_et[16 * 4];
static u32 now, depth, inject_hold, irq_on_mask;
static u32 tunes, tuned_idx;
static u8 frame[1556] = { 0x08, 0x01 };
static u8 serial[128];

#define REG(addr) regs[((addr) - 0x60000000u) / 4u]
#define TXQ0 REG(0x60033D08u)
#define PLCP1 REG(0x600342F8u)
#define TX_BUSY 0xC0000000u

void ROM_RWIP_SCHEDULE(void) {}
void coex_rom_noop(void) {}
void s3_set_chan_freq_sw_start(u32 idx) {
    tuned_idx = idx;
    ++tunes;
}
u32 hal_millis(void) { return now; }
void s3_osi_int_disable(void) {
    ++depth;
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
void hal_serial_write(const u8 *buf, u32 len) {
    CHECK(len <= sizeof(serial), "diagnostic fits");
    memcpy(serial, buf, len);
}

static void poll(u32 ms, u32 phase) {
    now = ms;
    s3_ble_ctrl_poll();
    CHECK_EQ(depth, 0, "balanced IRQ mask");
    CHECK_EQ(g_s3_coex_phase, phase, "radio owner");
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
    irq_on_mask = 2;  /* new IRQ just before masking for Phase 0 */
    poll(1102, 1);
    CHECK_EQ(g_s3_coex_et_forced, 0, "late IRQ cancels forced switch");
    poll(1102, 0);
    CHECK_EQ(g_s3_coex_et_forced, 1, "stale READY alone cannot starve Wi-Fi");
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
    static const char reply[] = "[COEX] 000004A6 00000019 0000000C 0000000F 00000001 00000001 00000000\r\n";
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
    poll(1310, 1);
    g_s3_coex_last_us = anchor - 10;
    for (u32 i = 0; i < 4000; ++i) {
        u32 interval = periods[i & 3u];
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
        CHECK_EQ(hal_wifi_tx_raw(frame, 64), 0, "late arrival queued");
        CHECK_EQ(TXQ0, 0, "no late TX even if controller poll delayed");
        poll(now, 1);
        CHECK_EQ(g_s3_tx_pend_cnt, 1, "one deferred frame per cycle");
        anchor += interval;
    }
    poll(anchor - 1, 1);
    ++g_xt_irq_rwble;
    poll(anchor, 0);
    CHECK_EQ(g_s3_tx_pend_cnt, 0, "last deferred frame drained");
    CHECK_EQ(g_s3_coex_tx_aborts, aborts, "no forced aborts across 4000 intervals");
    TXQ0 = 0;
    t_pass("S3 4000 repeated handovers at 25/30/45/60ms intervals");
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

void test_main(void) {
    test_handover();
    test_tx_budget();
    test_repeated_handover();
    test_wrap();
    test_retune_grant();
    sys_exit(0);
}
