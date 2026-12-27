/* Extended deterministic test, built by tools/verify_s3_coex.py --billion.
 * The four workers cover disjoint Wi-Fi hints. Seed the controller history,
 * run the production poll once per handover, and probe its read-only admission
 * function for 100 distinct (arrival time, airtime) pairs per result. */
extern const u8 coex_worker[];
extern u32 g_s3_tdm_cadence;
extern u32 g_s3_tdm_observed_ms, g_s3_tdm_irq_ms, g_s3_tdm_irq_seen, g_s3_tdm_sample_ms;
extern u32 g_s3_coex_et_wait_ms, g_s3_tdm_p0_grace, g_s3_tx_pend_len[12];

enum { ORDINARY, HOLD, HOLD_END, BOOST, BOOST_END, LATE_HOLD, LATE_IRQ, EVENT, HOP, WIFI_OFF };
static const u32 profiles[] = {WIFI_PTI_DATA, WIFI_PTI_SCAN, WIFI_PTI_BEACON, WIFI_PTI_JOIN};
/* Zero is the controller's sentinel for an inactive deadline. Keep distinct
 * expired vs absent deadlines. Some probe arrivals still wrap to tick zero. */
static const u32 clocks[] = {1, 2, 123, 4294967, 0x7ffffff0, 0x80000000,
                             0xffffffdc, 0xfffffff0, 0xfffffffb, 0xffffffff};
/* First two entries mean advertising and connected with an unknown interval. */
static const u32 intervals[] = {0, 0, 7, 10, 15, 20, 23, 24, 25, 26, 27, 28, 29,
                                30, 31, 32, 35, 39, 42, 43, 44, 45, 51, 60, 4000};
static const u32 queue[] = {0, 1, 2, 11, 12};
static const u32 dwells[] = {0, 1, 2, 8, 14, 15, 24, 25, 26, 38, 39, 40, 50, 67, 68,
                             159, 160, 161, 500, 4010};
static const u32 requests[] = {2, 3, 4, 5, 6, 8, 9, 10, 11, 14};
#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

/* Reference in terms of prerequisites and absolute room until a BLE anchor.
 * Independent of the assembler's phase, register values and branch order. */
static u32 budget(u32 link, u32 age, u32 dwell, u32 mode, u32 pti, u32 synced, u32 *drain) {
    *drain = intervals[link] >= 25 && mode != BOOST ? 3 : 8;
    if (mode == HOLD || mode >= LATE_HOLD) return 0;
    u32 period = intervals[link];
    u32 since_irq = age == 9 ? 5000 : age == 8 ? 20 : age;
    u32 recent = period >= 7 && since_irq < 2 * period + 8;
    if (mode == BOOST) {
        if (dwell < 160) return 0;
        if (!recent) return 25;
        if (period < since_irq + 9) return 0;
        *drain = 1;
        return period - since_irq > 32 ? 25 : period - since_irq - 7;
    }
    if (synced == 2) {
        if (dwell < 2 || dwell <= age || period < age + 8) return 0;
        *drain = 0;
        return period - age > 42 ? 36 : period - age - 6;
    }
    if (synced && (period - age < 29 || pti != WIFI_PTI_DATA)) {
        if (dwell < 2 || dwell <= age || period < age + 9) return 0;
        *drain = 1;
        u32 limit = pti == WIFI_PTI_DATA ? 14 : 36;
        return period - age > limit + 7 ? limit : period - age - 7;
    }
    if (period < 25) {
        if (recent) return 0;
        u32 minimum = link || pti == WIFI_PTI_DATA ? 39 : pti == WIFI_PTI_BEACON ? 15 : 25;
        return dwell >= minimum ? 28 : 0;
    }
    if (age == 9) {
        if (dwell < 39 || dwell < period + 8) return 0;
        return period >= 43 ? 28 : period - 15;
    }
    u32 elapsed = age == 8 ? 20 : age;
    if (dwell < 2 || dwell <= elapsed || period < elapsed + 15) return 0;
    u32 cap = pti == WIFI_PTI_DATA ? 28 : 36;
    u32 available = period - elapsed - 12;
    if (available < 13) *drain = 1;
    return available - *drain > cap ? cap : available - *drain;
}

static u32 cases, admitted, handovers, grants;
static void run_case(u32 t, u32 link, u32 queued, u32 age, u32 dwell, u32 mode) {
    g_s3_wifi_up = mode != WIFI_OFF;
    g_s3_ble_adv_active = !link;
    g_s3_hci_conn_valid = !!link;
    g_s3_conn_intv_ms = intervals[link];
    /* At a fresh anchor, five clock samples have no prior cadence,
     * two have a matching pair and three have four regular events. */
    u32 dense = t == 1 || t == 0xfffffffbu || t == 0xffffffffu;
    u32 synced = (t & 1u) && age < 8 && intervals[link] >= (dense ? 7u : 10u) ?
                 (dense ? 2u : 1u) : 0u;
    g_s3_tdm_cadence = synced ? 0u - intervals[link] - (dense ? 8192u : 0u) : 0;
    g_s3_coex_phase = 1;
    g_s3_coex_last_us = t - dwell;
    g_s3_tdm_irq_seen = age == 9 ? 0 : 42;
    g_xt_irq_rwble = g_s3_tdm_irq_seen + (age == 8);
    g_s3_tdm_observed_ms = g_s3_tdm_irq_ms = t - (age >= 8 ? 5000 : age);
    g_s3_tdm_sample_ms = t - (age == 8 ? 20 : 1);
    g_s3_coex_et_wait_ms = 0;
    g_s3_coex_bt_boost_ms = mode == BOOST ? t + 500 : mode == BOOST_END ? t : 0;
    g_s3_coex_llcp_hold_ms = mode == HOLD ? t + 700 : mode == HOLD_END ? t : 0;
    inject_hold = mode == LATE_HOLD;
    irq_on_mask = mode == LATE_IRQ ? 2 : 0;
    g_s3_em_et[4] = mode == EVENT ? 8 : 0;
    REG(0x6000E168u) = mode == HOP ? 0x80000000u : 0;
    g_s3_tx_pend_cnt = queued;
    TXQ0 = 0;
    TIMER0 = 0x30000000u; /* reserved bit must survive, stale FORCE must clear */

    u32 pti = mode == BOOST ? WIFI_PTI_DATA :
              queued >= 2 && hint < WIFI_PTI_QUEUE ? WIFI_PTI_QUEUE : hint;
    u32 drain, len = budget(link, age, dwell, mode, pti, synced, &drain);
    poll(t, !len);
    ++handovers;
    CHECK_EQ(g_s3_coex_grants[3], 0, "timer fault");
    CHECK_EQ(g_s3_tx_pend_cnt, queued - (len && queued), "only send inside approved window");
    if (len) {
        ++grants;
        CHECK_EQ(g_s3_tdm_p0_len, len, "reference budget");
        if (mode != BOOST && (synced || intervals[link] >= 25) && age != 9)
            CHECK((age == 8 ? 20 : age) + g_s3_tdm_p0_len + drain + (synced ? 6 : 12) <= intervals[link], "BLE anchor guard");
        CHECK_EQ(g_s3_tdm_p0_grace, drain, "drain");
        CHECK_EQ(TIMER0, 0xa0000000u | (pti << 24) | (1000u * len), "timer PTI/owner/force/duration");
        CHECK_EQ(START0, t * 1000u, "clock rollover");
    }
    /* Ten distinct ticks even when the grant is shorter than 8ms. */
    u32 end = !len ? 28 : len < 8 ? 8 : len;
    u32 arrivals[] = {0, 1, 2, 3, end-4, end-3, end-2, end-1, end, end+1};
    for (u32 a = 0; a < COUNT(arrivals); ++a) {
        u32 dt = arrivals[a];
        now = t + dt;
        CLOCK = now * 1000u;
        g_s3_tdm_sample_ms = now; /* fresh polls, stale polls tested separately */
        u32 deadline = len;
        if (!drain && len) {
            deadline = len == 2 && queued ? 0 : len;
            if (deadline > 2)
                CHECK(deadline + age + 6 <= intervals[link], "ordinary TX guard");
        } else if (len && drain >= 3 && dt < 2) {
            deadline += drain;
        }
        for (u32 r = 0; r < COUNT(requests); ++r) {
            u32 ok = dt + requests[r] <= deadline;
            u32 got = s3_coex_wifi_allowed(requests[r]);
            CHECK_EQ(got, ok, "admission vs reference");
            admitted += got;
            ++cases;
        }
    }
}

void test_main(void) {
    u32 worker = (u32)coex_worker - 1;
    CHECK(worker < COUNT(profiles), "worker");
    hint = profiles[worker];
    g_s3_ble_running = 1;
    REG(0x6003100Cu) = 1u << 11;
    for (u32 i = 0; i < COUNT(g_s3_tx_pend_len); ++i) g_s3_tx_pend_len[i] = 64;
    for (u32 t = 0; t < COUNT(clocks); ++t)
    for (u32 l = 0; l < COUNT(intervals); ++l)
    for (u32 q = 0; q < COUNT(queue); ++q)
    for (u32 age = 0; age < 10; ++age)
    for (u32 d = 0; d < COUNT(dwells); ++d)
    for (u32 m = 0; m <= WIFI_OFF; ++m)
        run_case(clocks[t], l, queue[q], age, dwells[d], m);
    CHECK_EQ(cases, 250000000, "complete shard");
    CHECK_EQ(handovers, 2500000, "handover count");
    CHECK_EQ(grants, g_s3_coex_grants[0], "successful grants");
    t_puts("PTI "); t_put_u32(hint);
    t_puts(" handovers "); t_put_u32(handovers);
    t_puts(" grants "); t_put_u32(grants);
    t_puts(" cases "); t_put_u32(cases);
    t_puts(" admitted "); t_put_u32(admitted);
    t_puts("\n");
    sys_exit(0);
}
