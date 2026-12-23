/* ============================================================================
 * ESP32-C6 BLE Link Layer Test Suite (RV32): runs the REAL ble_c6_ll.inc ISR,
 * RX ring and LLCP handler against RAM mapped over the BLE MAC register page.
 * ============================================================================ */
#include "test_harness.h"

#define MAC_BASE   0x600A1000u
#define MAC_REG(o) (*(volatile u32 *)(uintptr_t)(MAC_BASE + (o)))
#define RX_STRIDE  96u
#define TX_STRIDE  64u

#define LL_ENC_REQ       0x03u
#define LL_ENC_RSP       0x04u
#define LL_START_ENC_REQ 0x05u
#define LL_START_ENC_RSP 0x06u

extern void c6_ll_init(const u8 *bdaddr6);
extern void c6_ll_start_adv(const u8 *adv, u32 alen, const u8 *srsp, u32 slen);
extern void c6_ll_poll(u32 now_ms);
extern u32  c6_ll_is_connected(void);
extern u32  c6_ll_is_encrypted(void);
extern void c6_ll_set_ltk(const u8 *ltk16, u32 valid);
extern void c6_ble_mac_isr(void);

extern u8  g_c6_adv_rx_buf[];
extern u8  g_c6_conn_rx_buf[];
extern u8  g_c6_conn_tx_buf[];
extern u32 g_c6_conn_tx_tail;
extern u32 g_c6_conn_enc_rx;
extern u32 g_c6_conn_enc_state;
extern u32 g_c6_ll_disc_pend;
extern u32 g_c6_ll_enc_pend_evt;

static u32 s_now_ms = 1000u;
static u32 s_l2cap_frags;

/* Dependencies of ble_c6_ll.inc */
u32  hal_millis(void) { return s_now_ms; }
u32  c6_ble_hw_now_us(void) { return s_now_ms * 1000u; }
void hal_rng_fill(u8 *dst, u32 len) { for (u32 i = 0; i < len; i++) dst[i] = (u8)(0x5Au + i); }
void _c6_host_on_l2cap_frag(u32 llid, const u8 *data, u32 len) {
    (void)llid; (void)data; (void)len;
    s_l2cap_frags++;
}

static u32 map_mac_page(void) {
    register u32 a0 __asm__("a0") = MAC_BASE;
    register u32 a1 __asm__("a1") = 0x1000u;
    register u32 a2 __asm__("a2") = 3u;     /* PROT_READ | PROT_WRITE */
    register u32 a3 __asm__("a3") = 0x32u;  /* MAP_PRIVATE | MAP_FIXED | MAP_ANONYMOUS */
    register u32 a4 __asm__("a4") = 0xFFFFFFFFu;
    register u32 a5 __asm__("a5") = 0u;
    register u32 a7 __asm__("a7") = 222u;   /* __NR_mmap2 */
    __asm__ volatile("ecall" : "+r"(a0) : "r"(a1), "r"(a2), "r"(a3), "r"(a4), "r"(a5), "r"(a7) : "memory");
    return a0;
}

/* Hardware model: a received PDU lands in an RX slot with a clean status word. */
static void hw_rx(u8 *slot, u8 hdr0, const u8 *pdu, u32 len) {
    wr_le32(slot + 12, 0u);
    wr_le32(slot + 16, s_now_ms * 1000u);
    slot[28] = hdr0;
    slot[29] = (u8)len;
    memcpy(slot + 30, pdu, len);
}

static void hw_event_end(void) {
    MAC_REG(0x30Cu) = 0x00208000u;  /* event-end IRQ status */
    MAC_REG(0x900u) = 0u;           /* scheduler idle */
    c6_ble_mac_isr();
}

static u8 s_ci_win = 2u, s_ci_chm = 0xFFu;
static u16 s_ci_lat;

static void connect_ex(u16 itvl, u16 timeout, u8 hop) {
    static const u8 bd[6] = { 1, 2, 3, 4, 5, 6 };
    static const u8 adv[3] = { 2, 1, 6 };
    u8 ci[34];
    c6_ll_init(bd);
    c6_ll_start_adv(adv, sizeof(adv), adv, sizeof(adv));
    memset(ci, 0, sizeof(ci));
    for (u32 i = 0; i < 6u; i++) ci[i] = (u8)(0xC0u + i);
    memcpy(ci + 6, bd, 6);
    wr_le32(ci + 12, 0x8E89BED7u);
    ci[19] = s_ci_win;
    wr_le16(ci + 22, itvl);
    wr_le16(ci + 24, s_ci_lat);
    wr_le16(ci + 26, timeout);
    memset(ci + 28, s_ci_chm, 4);
    ci[32] = (u8)(s_ci_chm & 0x1Fu);
    ci[33] = hop;
    hw_rx(g_c6_adv_rx_buf + RX_STRIDE, 5u, ci, sizeof(ci));
    hw_event_end();
    c6_ll_set_ltk(0, 0u);
    s_l2cap_frags = 0u;
}

static void connect(void) {
    connect_ex(24u, 400u, 7u);
    CHECK_EQ(c6_ll_is_connected(), 1u, "c6_ll_connected");
}

/* One connection event carrying one LLCP PDU, then the main-loop poll. */
static void rx_llcp(const u8 *pdu, u32 len) {
    hw_rx(g_c6_conn_rx_buf + RX_STRIDE, 3u, pdu, len);
    hw_event_end();
    c6_ll_poll(s_now_ms);
}

static u8 last_tx_opcode(void) {
    return g_c6_conn_tx_buf[((g_c6_conn_tx_tail + 7u) & 7u) * TX_STRIDE + 18u];
}

/* M6: out-of-spec connection parameters must not occupy the only BLE link. */
static u32 try_connect(u16 itvl, u16 timeout, u8 hop) {
    connect_ex(itvl, timeout, hop);
    return c6_ll_is_connected();
}

static u32 upd(u8 win, u16 off, u16 itvl, u16 lat, u16 tmo) {
    u8 p[12];
    p[0] = 0x00u; p[1] = win;
    wr_le16(p + 2, off); wr_le16(p + 4, itvl); wr_le16(p + 6, lat);
    wr_le16(p + 8, tmo); wr_le16(p + 10, 100u);
    connect();
    rx_llcp(p, sizeof(p));
    return c6_ll_is_connected();
}

static void test_conn_params_checked(void) {
    CHECK_EQ(try_connect(6u, 10u, 5u), 1u, "c6_ll_min_params_ok");
    CHECK_EQ(try_connect(3200u, 3200u, 16u), 1u, "c6_ll_max_params_ok");
    CHECK_EQ(try_connect(24u, 0xFFFFu, 7u), 0u, "c6_ll_timeout_655s_ignored");
    CHECK_EQ(try_connect(24u, 9u, 7u), 0u, "c6_ll_timeout_short_ignored");
    CHECK_EQ(try_connect(0u, 400u, 7u), 0u, "c6_ll_interval_0_ignored");
    CHECK_EQ(try_connect(3201u, 3200u, 7u), 0u, "c6_ll_interval_long_ignored");
    CHECK_EQ(try_connect(24u, 400u, 4u), 0u, "c6_ll_hop_low_ignored");
    CHECK_EQ(try_connect(24u, 400u, 17u), 0u, "c6_ll_hop_high_ignored");
    s_ci_lat = 499u;
    CHECK_EQ(try_connect(24u, 3000u, 7u), 0u, "c6_ll_timeout_vs_latency_ignored");
    CHECK_EQ(try_connect(24u, 3001u, 7u), 1u, "c6_ll_timeout_vs_latency_ok");
    s_ci_lat = 0u;
    s_ci_win = 0u;
    CHECK_EQ(try_connect(24u, 400u, 7u), 0u, "c6_ll_window_0_ignored");
    s_ci_win = 2u; s_ci_chm = 0u;
    CHECK_EQ(try_connect(24u, 400u, 7u), 0u, "c6_ll_empty_chm_ignored");
    s_ci_chm = 0xFFu;
    /* Advertising goes on after a rejected request */
    CHECK_EQ(try_connect(24u, 400u, 7u), 1u, "c6_ll_connects_after_reject");

    CHECK_EQ(upd(2u, 0u, 40u, 4u, 500u), 1u, "c6_ll_update_ok");
    CHECK_EQ(upd(2u, 0u, 40u, 4u, 0xFFFFu), 0u, "c6_ll_update_timeout_drops");
    CHECK_EQ(g_c6_ll_disc_pend, 1u, "c6_ll_update_drop_reported");
    CHECK_EQ(upd(2u, 0u, 0u, 0u, 500u), 0u, "c6_ll_update_interval_0_drops");
    CHECK_EQ(upd(2u, 41u, 40u, 0u, 500u), 0u, "c6_ll_update_offset_drops");
    {
        u8 chm[8] = { 0x01u, 0x10u, 0u, 0u, 0u, 0u, 100u, 0u };
        connect(); rx_llcp(chm, sizeof(chm));
        CHECK_EQ(c6_ll_is_connected(), 0u, "c6_ll_chm_one_channel_drops");
        chm[5] = 0x01u;
        connect(); rx_llcp(chm, sizeof(chm));
        CHECK_EQ(c6_ll_is_connected(), 1u, "c6_ll_chm_two_channels_ok");
    }
    t_pass("c6_ll_connection_params_validated");
}

static void test_enc_bypass_rejected(void) {
    const u8 start_rsp[1] = { LL_START_ENC_RSP };
    u8 enc_req[23];
    u8 ltk[16];
    memset(enc_req, 0x11, sizeof(enc_req));
    enc_req[0] = LL_ENC_REQ;
    memset(ltk, 0xA5, sizeof(ltk));

    /* 1. Bare plaintext START_ENC_RSP with no key and no ENC_REQ must unlock nothing. */
    connect();
    rx_llcp(start_rsp, 1u);
    CHECK_EQ(g_c6_ll_enc_pend_evt, 0u, "c6_ll_unsolicited_no_auth");
    CHECK_EQ(c6_ll_is_encrypted(), 0u, "c6_ll_unsolicited_not_enc");

    /* 2. ENC_REQ without an LTK is rejected and START_ENC_RSP after it stays inert. */
    rx_llcp(enc_req, sizeof(enc_req));
    CHECK_EQ(last_tx_opcode(), 0x0Du, "c6_ll_no_ltk_reject_ind");
    rx_llcp(start_rsp, 1u);
    CHECK_EQ(g_c6_ll_enc_pend_evt, 0u, "c6_ll_no_ltk_no_auth");
    t_pass("c6_ll_unsolicited_start_enc_rsp_ignored");

    /* 3. Known peer address (LTK loaded), both PDUs plaintext in ONE event: drop the link. */
    connect();
    c6_ll_set_ltk(ltk, 1u);
    hw_rx(g_c6_conn_rx_buf + RX_STRIDE, 3u, enc_req, sizeof(enc_req));
    hw_rx(g_c6_conn_rx_buf + 2u * RX_STRIDE, 3u, start_rsp, 1u);
    hw_event_end();
    c6_ll_poll(s_now_ms);
    CHECK_EQ(g_c6_ll_enc_pend_evt, 0u, "c6_ll_plain_start_no_auth");
    CHECK_EQ(g_c6_ll_disc_pend, 1u, "c6_ll_plain_start_drops_link");
    CHECK_EQ(c6_ll_is_connected(), 0u, "c6_ll_plain_start_disconnected");
    t_pass("c6_ll_plaintext_start_enc_rsp_drops_link");
}

static void test_enc_procedure_ok(void) {
    const u8 start_rsp[1] = { LL_START_ENC_RSP };
    u8 enc_req[23];
    u8 ltk[16];
    memset(enc_req, 0x22, sizeof(enc_req));
    enc_req[0] = LL_ENC_REQ;
    memset(ltk, 0x3C, sizeof(ltk));

    connect();
    c6_ll_set_ltk(ltk, 1u);
    rx_llcp(enc_req, sizeof(enc_req));
    CHECK_EQ(last_tx_opcode(), LL_START_ENC_REQ, "c6_ll_start_enc_req_sent");
    CHECK_EQ(g_c6_conn_enc_state, 1u, "c6_ll_wait_start_rsp");
    /* The event armed before ENC_REQ was handled still runs in plaintext. */
    hw_event_end();
    c6_ll_poll(s_now_ms);
    /* From here the HW decrypts: this START_ENC_RSP passed the MIC check. */
    rx_llcp(start_rsp, 1u);
    CHECK_EQ(g_c6_ll_enc_pend_evt, 1u, "c6_ll_auth_after_real_enc");
    CHECK_EQ(c6_ll_is_encrypted(), 1u, "c6_ll_encrypted");
    CHECK_EQ(last_tx_opcode(), LL_START_ENC_RSP, "c6_ll_start_enc_rsp_reply");
    CHECK_EQ(g_c6_conn_enc_state, 2u, "c6_ll_enc_state_2");
    CHECK_EQ(c6_ll_is_connected(), 1u, "c6_ll_still_connected");
    t_pass("c6_ll_encryption_start_procedure");
}

void test_main(void) {
    t_puts("=== ESP32-C6 BLE Link Layer Suite ===\n");
    CHECK_EQ(map_mac_page(), MAC_BASE, "map_ble_mac_page");
    test_enc_bypass_rejected();
    test_enc_procedure_ok();
    test_conn_params_checked();
    t_puts("=== ALL C6 LINK LAYER TESTS PASSED ===\n");
    sys_exit(0);
}
