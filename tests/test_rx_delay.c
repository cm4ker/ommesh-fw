/* Repeater set rxdelay -> real parser/airtime/scheduler -> real mesh dedup.
 * No RF hardware or queue-specific fake clock: all deadlines are explicit. */
#include "../src/include/mc_rx_delay.h"
#include "test_harness.h"

static NodeState node;
static McRxDelayQueue q;
static Packet packet, out;

void test_rx_delay(void) {
    CHECK(mc_rx_delay_ms(0,7,-80,64,100) == 0, "rxdelay off");
    CHECK(mc_rx_delay_ms(1000,7,-80,64,100) == 0, "rxdelay neutral base");
    CHECK(mc_rx_delay_ms(10000,7,-80,64,100) == 607, "rxdelay weak reference");
    CHECK(mc_rx_delay_ms(10000,7,0,64,100) == 93, "rxdelay medium reference");
    CHECK(mc_rx_delay_ms(10000,7,20,64,100) == 0, "rxdelay strong reference");
    CHECK(mc_rx_delay_ms(2000,8,0,128,1000) == 274, "rxdelay length penalty");
    CHECK(mc_rx_delay_ms(1,12,100,2,1000) == 1818, "rxdelay base below one");
    CHECK(mc_rx_delay_ms(1602,7,-80,64,100) == 0, "rxdelay below 50");
    CHECK(mc_rx_delay_ms(1616,7,-80,64,100) == 50, "rxdelay at 50");
    CHECK(mc_rx_delay_ms(20000,6,40,64,10000) == 32000, "rxdelay sf6 zero score and cap");
    t_pass("rxdelay RS timing vectors");

    u8 cmd[] = "set rxdelay 10";
    u8 resp[64];
    CHECK(mc_repeater_cli(&node,cmd,sizeof(cmd)-1,resp,sizeof(resp)) == 2 &&
          memcmp(resp,"OK",2) == 0 && g_cli_prefs.rx_delay_x1000 == 10000, "rxdelay CLI");
    node.radio.sf = 7; node.radio.cr = 5; node.radio.bw_hz = 62500;
    u8 raw[64] = { (MC_PT_GRP_TXT << MC_PH_TYPE_SHIFT) | MC_ROUTE_FLOOD, 0, 0xab };
    CHECK(mc_packet_parse(raw,sizeof(raw),&packet), "rxdelay parse");
    packet.snr = -80; packet.rssi = 100;
    CHECK(!mc_rx_delay_offer(&q,&node,&packet,64,0,0), "rxdelay disabled dispatch");
    packet.header = (packet.header & ~3u) | MC_ROUTE_DIRECT;
    CHECK(!mc_rx_delay_offer(&q,&node,&packet,64,0,10000), "rxdelay direct bypass");
    packet.header = (packet.header & ~3u) | MC_ROUTE_TRANSPORT_DIRECT;
    CHECK(!mc_rx_delay_offer(&q,&node,&packet,64,0,10000), "rxdelay transport direct bypass");
    packet.header = raw[0];
    CHECK(node.rx_count == 0 && q.count == 0, "rxdelay bypass not pre-counted");

    u32 start = 0xffffffc0u;
    u32 air = mc_radio_airtime_ms(&node.radio,64);
    u32 delay = mc_rx_delay_ms(g_cli_prefs.rx_delay_x1000,7,-80,64,air);
    CHECK(delay >= 64 && mc_rx_delay_offer(&q,&node,&packet,64,start,10000), "rxdelay enqueued");
    CHECK(node.rx_count == 1 && g_node_stats.recv_flood == 1, "rxdelay count on arrival");
    CHECK(mc_rx_delay_limit_idle(&q,start,10) == 10 &&
          mc_rx_delay_limit_idle(&q,start+delay-7,2000) == 7 &&
          mc_rx_delay_limit_idle(&q,start+delay,2000) == 1, "rxdelay sleep capped across wrap");
    CHECK(mc_rx_delay_take(&q,start+delay-1,&out) == 0, "rxdelay not due over wrap");
    /* A better duplicate arrives before the weak copy matures. It should
     * route immediately, not be suppressed by enqueue-side seen insertion. */
    packet.snr = 60;
    CHECK(!mc_rx_delay_offer(&q,&node,&packet,64,start+10,10000), "rxdelay stronger copy immediate");
    CHECK(mc_mesh_route_rx(&node,&packet) == ROUTE_LOCAL, "rxdelay stronger copy wins");
    CHECK(mc_rx_delay_take(&q,start+delay,&out) == 64 && out.snr == -80 &&
          (u8)out.rssi == 100 && out.payload[0] == 0xab, "rxdelay preserve packet/metrics");
    CHECK(mc_mesh_route_counted_rx(&node,&out) == ROUTE_DROP && node.dup_drop_count == 1,
          "rxdelay pending copy deduped on dequeue");
    CHECK(node.rx_count == 2 && g_node_stats.recv_flood == 2 && q.count == 0,
          "rxdelay no double counting");
    t_pass("rxdelay route/dedup over millis wrap");

    /* First remains ineligible; later ready entry can pass it. */
    packet.header = (raw[0] & ~3u) | MC_ROUTE_TRANSPORT_FLOOD;
    packet.snr = -80; packet.payload[0] = 77;
    CHECK(mc_rx_delay_offer(&q,&node,&packet,64,100,10000), "rxdelay scoped flood");
    packet.snr = 0; packet.payload[0] = 88;
    u32 fast = mc_rx_delay_ms(10000,7,0,64,air);
    CHECK(fast >= 50 && fast < delay-1 && mc_rx_delay_offer(&q,&node,&packet,64,101,10000),
          "rxdelay variable deadlines");
    CHECK(mc_rx_delay_take(&q,101+fast,&out) == 64 && out.payload[0] == 88,
          "rxdelay no head-of-line blocking");
    CHECK(mc_rx_delay_take(&q,100+delay,&out) == 64 && out.payload[0] == 77,
          "rxdelay later deadline still fires");
    packet.snr = -80;
    u16 old_err = g_node_stats.err_events;
    for (u32 i = 0; i <= MC_RX_DELAY_CAP; ++i) {
        packet.payload[0] = (u8)i;
        CHECK(mc_rx_delay_offer(&q,&node,&packet,64,0,10000), "rxdelay full never dispatches early");
    }
    CHECK(q.count == MC_RX_DELAY_CAP && g_node_stats.err_events == old_err+1 &&
          node.rx_count == 4 + MC_RX_DELAY_CAP + 1, "rxdelay bounded overflow accounted");
    for (u32 i = 0; i < MC_RX_DELAY_CAP; ++i)
        CHECK(mc_rx_delay_take(&q,delay,&out) == 64 && out.payload[0] == i,
              "rxdelay insertion order on ties");
    CHECK(!mc_rx_delay_take(&q,delay+1,&out) && mc_rx_delay_limit_idle(&q,delay+1,2000) == 2000,
          "rxdelay exactly once and empty restores native sleep");
    /* A stronger echo replaces the weak copy that waits, a weaker one does not */
    packet.payload[0] = 99; packet.snr = -80;
    CHECK(mc_rx_delay_offer(&q,&node,&packet,64,0,10000), "rxdelay weak first");
    packet.snr = 0;
    CHECK(mc_rx_delay_offer(&q,&node,&packet,64,10,10000) && q.count == 1, "rxdelay one copy only");
    packet.snr = -80;
    CHECK(mc_rx_delay_offer(&q,&node,&packet,64,11,10000) && q.count == 1, "rxdelay weak echo ignored");
    CHECK(mc_rx_delay_take(&q,10+fast,&out) == 64 && out.snr == 0 && q.count == 0,
          "rxdelay stronger echo goes first");
    mc_cli_prefs_reset();
    mc_stats_reset(&node);
    t_pass("rxdelay bounded queue, scoped flood and ordering");
}
