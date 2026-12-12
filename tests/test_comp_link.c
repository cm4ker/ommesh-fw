/* Exercise real S3 Companion dispatch with a bounded notification sink.
 * No flash, phone, network or radio I/O. */
#include "test_harness.h"
#include "../src/app/app_companion.c"

volatile u32 g_s3_link_epoch, g_s3_supervision_ms;
volatile u32 g_s3_phase_stats[8], g_s3_rf_track_ms, g_s3_rf_track_timeouts;
volatile u32 g_s3_att_diag[3] = { 1u, 0x00f70205u, 0x00000116u };
const u8 g_board_cfg[128] = { [BCFG_OFF_BOARD_ID] = BOARD_HELTEC_V4 };
static u32 link, room, sent, size, serial_n;
static u8 msg[260], serial[260];

u32 hal_s3_ble_link_info(void) { return link; }
u32 hal_ble_tx_has_room(void) { return room; }
u32 hal_ble_send_frame(const u8 *p, u32 n) {
    if (!room || !n || n + 3u > (link & 65535u) || n > sizeof(msg)) return 0u;
    memcpy(msg, p, n);
    ++sent;
    size = n;
    return 1u;
}
void hal_serial_write(const u8 *p, u32 n) {
    CHECK(n <= sizeof(serial), "bounded serial report");
    memcpy(serial, p, n);
    serial_n = n;
}
void mc_wifi_rt_link_stats(u32 out[8]) {
    for (u32 i = 0u; i < 8u; ++i) out[i] = 10u + i;
}
void mc_wifi_rt_coex_diag(u32 out[16]) { memset(out, 0, 64u); }
void mc_wifi_rt_comp_diag(u32 out[20]) {
    for (u32 i = 0u; i < 20u; ++i) out[i] = i + 1u;
}
void mc_wifi_rt_rx_diag(u32 out[20]) {
    mc_wifi_rt_comp_diag(out);
    out[19] = 0x55u;
}
void mc_wifi_rt_inbox_diag(u32 out[20]) {
    mc_wifi_rt_comp_diag(out);
    out[14] = app_tcp_inbox_depth();
}
u32 mc_wifi_rt_dhcp_rejected(void) { return 7u; }

int test_main(void) {
    const u8 start[22] = { CMD_APP_START, 3 };
    const u8 query[] = { CMD_DEVICE_QUERY, 3 };
    const u8 pull[] = { CMD_SYNC_NEXT_MESSAGE };
    const u8 contacts[] = { CMD_GET_CONTACTS, 4, 0, 0, 0 };
    const u8 inbox[90] = { RESP_CODE_CONTACT_MSG_V3, 0x37, 0xd1 };
    const u8 push[] = { '>', 1, 0, 0x88 };
    u8 out[260];
    link = 0x200f7u;
    room = 1u;
    CHECK(!comp_ble_can_reply(), "wait for subscription");
    link = 0x100f7u;
    CHECK(!comp_ble_can_reply(), "wait for auth");
    link = 0x300f7u;
    room = 0u;
    CHECK(!comp_ble_can_reply(), "do not consume while full");
    room = 1u;
    link |= 6u << 24;
    comp_send_push(push, sizeof(push));
    CHECK(sent == 0u && serial_n == 4u, "leave two slots for replies");
    CHECK(comp_ble_can_reply(), "can still handle commands");
    link = 0x300f7u;
    comp_ble_handle_legacy(start, sizeof(start));
    CHECK_EQ(msg[0], RESP_CODE_SELF_INFO, "HELLO 1");
    comp_ble_handle_legacy(query, sizeof(query));
    CHECK(msg[0] == RESP_CODE_DEVICE_INFO && size == 82u, "HELLO 2");
    link = 0x30017u;
    comp_ble_handle_legacy(query, sizeof(query));
    CHECK(msg[0] == RESP_CODE_ERR && size == 2u, "short MTU explicit error");
    CHECK(g_ble_hello[0] == 1u && g_ble_hello[1] == 1u &&
          g_ble_hello[2] == 2u && g_ble_hello[3] == 1u, "count admission separately");
    t_pass("S3 HELLO, admission, push reservation and short MTU");

    CHECK(mc_companion_push_msg(inbox, sizeof(inbox)), "insert synthetic record");
    comp_ble_handle_legacy(pull, 1u);
    CHECK_EQ(msg[0], RESP_CODE_ERR, "reject oversized record");
    link = 0x300f7u;
    comp_ble_handle_legacy(pull, 1u);
    CHECK_EQ(size, sizeof(inbox), "record retained");
    CHECK_MEM(msg, inbox, sizeof(inbox), "record delivered intact");
    comp_ble_handle_legacy(pull, 1u);
    CHECK_EQ(msg[0], RESP_CODE_NO_MORE_MSGS, "no duplicate after admission");
    t_pass("S3 legacy inbox survives local notification refusal");

    g_comp_contact_cnt = 1u;
    g_comp_contacts[0].lastmod = 8u;
    g_comp_contact_iter = 1u;
    g_comp_iter_owner = COMP_LINK_SERIAL;
    g_comp_contact_since = 9u;
    g_comp_contact_max_ts = 7u;
    g_tcp_iter = 1u; g_tcp_since = 2u;
    comp_ble_handle_legacy(contacts, sizeof(contacts));
    CHECK_EQ(msg[0], RESP_CODE_CONTACTS_START, "BLE list started");
    room = 0u;
    comp_ble_contact_tick();
    CHECK_EQ(g_ble_contacts.iter, 1u, "backpressure pauses list");
    room = 1u;
    comp_ble_contact_tick();
    CHECK_EQ(msg[0], RESP_CODE_CONTACT, "BLE record");
    CHECK(g_comp_contact_iter == 1u && g_comp_contact_since == 9u &&
          g_comp_contact_max_ts == 7u && g_comp_iter_owner == COMP_LINK_SERIAL && g_tcp_iter == 1u, "independent cursors");
    CHECK(app_tcp_contacts_next(out) > 3u && out[3] == RESP_CODE_CONTACT, "TCP record");
    CHECK(mc_companion_poll_iter_frame(out) == 8u && out[3] == RESP_CODE_END_OF_CONTACTS,
          "USB list filtered independently");
    comp_ble_contact_tick();
    CHECK(msg[0] == RESP_CODE_END_OF_CONTACTS && rd_le32(msg+1) == 8u, "BLE end");
    comp_ble_handle_legacy(contacts, sizeof(contacts));
    ++g_s3_link_epoch;
    comp_ble_contact_tick();
    CHECK_EQ(msg[0], RESP_CODE_CONTACTS_START, "no carry-over after rapid reconnect");
    t_pass("S3 independent USB, BLE and TCP contact streams");

    /* A queued message must wait for a matching channel snapshot. Exercise
     * the same TCP cursor used after the final contact with a synthetic key. */
    CHECK_EQ(app_tcp_contacts_next(out), 8u, "TCP contact end");
    CHECK_EQ(out[3], RESP_CODE_END_OF_CONTACTS, "TCP stream terminator");
    const u8 channel[] = {COMP_FRAME_IN, 2u, 0u, CMD_GET_CHANNEL, 2u};
    u8 key[16] = {0x46,0x52,0x4d};
    mc_companion_set_channel(2u, (const u8 *)"Test", key, sizeof(key));
    CHECK_EQ(app_tcp_companion(channel,sizeof(channel),out,sizeof(out)),53u,"complete channel snapshot");
    CHECK_EQ(out[3],RESP_CODE_CHANNEL_INFO,"reply opcode");
    CHECK_EQ(out[4],2u,"matching channel slot");
    CHECK_MEM(out+37u,key,sizeof(key),"channel key preserved after contact list");
    t_pass("S3 TCP channel confirmation after contacts");

    comp_report_wifi_serial(1u);
    CHECK_EQ(serial_n, 188u, "20 words + prefix + CRLF");
    CHECK_MEM(serial, "[LINK] 00000001 ", 16u, "versioned diagnostic");
    CHECK_MEM(serial+7u+8u*9u, "0000000a", 8u, "first network counter");
    CHECK_MEM(serial+7u+15u*9u, "00000011", 8u, "last network counter");
    CHECK_MEM(serial+7u+16u*9u, "00000007", 8u, "rejected ACK counter");
    CHECK_MEM(serial+7u+18u*9u, "00f70205 00000116", 17u, "persist MTU and error after disconnect");
    comp_report_wifi_serial(0u);
    CHECK_EQ(serial_n, 152u, "preserve WIFI diagnostic length");
    CHECK_MEM(serial, "[WIFI] ", 7u, "preserve WIFI diagnostic");
    comp_report_wifi_serial(2u);
    CHECK_EQ(serial_n, 188u, "WTCP diagnostic length");
    CHECK_MEM(serial, "[WTCP] 00000001 ", 16u, "versioned TCP counters");
    CHECK_MEM(serial+7u+19u*9u, "00000014", 8u, "last counter present");
    comp_report_wifi_serial(3u);
    CHECK_EQ(serial_n, 188u, "WRXD diagnostic length");
    CHECK_MEM(serial, "[WRXD] 00000001 ", 16u, "versioned receive counters");
    CHECK_MEM(serial+7u+19u*9u, "00000055", 8u, "WRXD has its own counter set");
    CHECK(mc_companion_push_msg(inbox, sizeof(inbox)), "queue for inbox diagnostic");
    comp_report_wifi_serial(4u);
    CHECK_EQ(serial_n, 188u, "WMSG diagnostic length");
    CHECK_MEM(serial, "[WMSG] 00000001 ", 16u, "versioned inbox counters");
    CHECK_MEM(serial+7u+14u*9u, "00000001", 8u, "WMSG reports pending message count");
    CHECK_EQ(app_tcp_inbox_depth(), 1u, "WMSG does not consume any messages");
    CHECK_MEM(serial+7u+18u*9u, "00000003", 8u, "WMSG counts all three BLE sync attempts");
    CHECK_MEM(serial+7u+19u*9u, "00000000", 8u, "BLE pulls are not USB sync requests");
    g_s3_phase_stats[0] = 24u;
    g_s3_phase_stats[7] = 125u;
    comp_report_wifi_serial(5u);
    CHECK_EQ(serial_n, 188u, "20 COEX words");
    CHECK_MEM(serial, "[COEX] 00000001 00000018 ", 25u, "COEX interval in units of 1.25ms");
    CHECK_MEM(serial+7u+8u*9u, "0000007d", 8u, "COEX preferred grant count");
    t_pass("S3 USB LINK diagnostic layout");
    return 0;
}
