/* ============================================================================
 * Unified Freestanding C BLE LESC Host Stack Test Suite (ARM/RV32/Xtensa)
 * Links real arch/<isa>/{crypto/aes128.S, ble/{p256,ble_crypto,att_smp}.S}
 * ============================================================================ */
#include "test_harness.h"

/* P-256 & BLE Crypto prototypes */
extern u32  mc_p256_pubkey(const u8 *priv32_be, u8 *pub64_be);
extern u32  mc_p256_ecdh(const u8 *priv32_be, const u8 *peer_pub64_be, u8 *dhkey32_be);
extern void mc_ble_cmac(const u8 *key16, const u8 *msg, u32 msg_len, u8 *mac16);
extern void mc_ble_f4(const u8 *u32_p, const u8 *v32_p, const u8 *x16, u8 z, u8 *out16);
extern void mc_ble_f5(const u8 *w32, const u8 *n1_16, const u8 *n2_16,
                      const u8 *a1_7, const u8 *a2_7, u8 *mackey16, u8 *ltk16);
extern void mc_ble_f6(const u8 *w16, const u8 *n1_16, const u8 *n2_16,
                      const u8 *r16, const u8 *iocap3, const u8 *a1_7,
                      const u8 *a2_7, u8 *out16);
extern u32  mc_ble_g2(const u8 *u32_p, const u8 *v32_p, const u8 *x16, const u8 *y16);
extern void mc_ble_ah(const u8 *irk16, const u8 *prand3, u8 *hash3);
extern u32  mc_ble_rpa_resolves(const u8 *irk16_air, const u8 *addr6_air);

/* BLE ATT/SMP Host prototypes */
extern void mc_ble_init(void *h, const u8 *addr6, u32 passkey);
extern u32  mc_ble_handle_att(void *h, const u8 *req, u32 req_len, u8 *rsp, u32 rsp_cap);
extern u32  mc_ble_handle_smp(void *h, u32 now_ms, const u8 *req, u32 req_len, u8 *rsp, u32 rsp_cap);
extern u32  mc_ble_build_notify(const void *h, const u8 *data, u32 len, u8 *out, u32 out_cap);
extern i32  mc_ble_match_rpa(const void *h, const u8 *addr6_air);
static i32  ble_match_rpa(const void *h, const u8 *addr6_air) { return mc_ble_match_rpa(h, addr6_air); }

/* Canonical BleHost internal fields (identical across ARM, RV32, Xtensa!) */
static u32 ble_rx_len(const u8 *h)        { return rd_le32(h + BLE_HOST_OFF_RX_LEN); }
static const u8 *ble_rx_buf(const u8 *h)  { return h + BLE_HOST_OFF_RX_BUF; }
static u32 ble_bond_cnt(const u8 *h)      { return h[BLE_HOST_OFF_BOND_COUNT]; }
static u32 ble_fail_cnt(const u8 *h)      { return rd_le32(h + BLE_HOST_OFF_FAIL_COUNT); }
static u32 ble_lockout(const u8 *h)       { return rd_le32(h + BLE_HOST_OFF_LOCKOUT); }
static const u8 *ble_ltk(const u8 *h)     { return h + BLE_HOST_OFF_LTK; }

/* Bluetooth Core Spec v5.3 Vol 2 Part G 7.1.2 Set 1 & Set 2 + Appendix D vectors */
static const u8 P256_S1_SKA[32] = {
    0x3f,0x49,0xf6,0xd4,0xa3,0xc5,0x5f,0x38,0x74,0xc9,0xb3,0xe3,0xd2,0x10,0x3f,0x50,
    0x4a,0xff,0x60,0x7b,0xeb,0x40,0xb7,0x99,0x58,0x99,0xb8,0xa6,0xcd,0x3c,0x1a,0xbd
};
static const u8 P256_S1_PKA[64] = {
    0x20,0xb0,0x03,0xd2,0xf2,0x97,0xbe,0x2c,0x5e,0x2c,0x83,0xa7,0xe9,0xf9,0xa5,0xb9,
    0xef,0xf4,0x91,0x11,0xac,0xf4,0xfd,0xdb,0xcc,0x03,0x01,0x48,0x0e,0x35,0x9d,0xe6,
    0xdc,0x80,0x9c,0x49,0x65,0x2a,0xeb,0x6d,0x63,0x32,0x9a,0xbf,0x5a,0x52,0x15,0x5c,
    0x76,0x63,0x45,0xc2,0x8f,0xed,0x30,0x24,0x74,0x1c,0x8e,0xd0,0x15,0x89,0xd2,0x8b
};
static const u8 P256_S1_SKB[32] = {
    0x55,0x18,0x8b,0x3d,0x32,0xf6,0xbb,0x9a,0x90,0x0a,0xfc,0xfb,0xee,0xd4,0xe7,0x2a,
    0x59,0xcb,0x9a,0xc2,0xf1,0x9d,0x7c,0xfb,0x6b,0x4f,0xdd,0x49,0xf4,0x7f,0xc5,0xfd
};
static const u8 P256_S1_PKB[64] = {
    0x1e,0xa1,0xf0,0xf0,0x1f,0xaf,0x1d,0x96,0x09,0x59,0x22,0x84,0xf1,0x9e,0x4c,0x00,
    0x47,0xb5,0x8a,0xfd,0x86,0x15,0xa6,0x9f,0x55,0x90,0x77,0xb2,0x2f,0xaa,0xa1,0x90,
    0x4c,0x55,0xf3,0x3e,0x42,0x9d,0xad,0x37,0x73,0x56,0x70,0x3a,0x9a,0xb8,0x51,0x60,
    0x47,0x2d,0x11,0x30,0xe2,0x8e,0x36,0x76,0x5f,0x89,0xaf,0xf9,0x15,0xb1,0x21,0x4a
};
static const u8 P256_S1_DH[32] = {
    0xec,0x02,0x34,0xa3,0x57,0xc8,0xad,0x05,0x34,0x10,0x10,0xa6,0x0a,0x39,0x7d,0x9b,
    0x99,0x79,0x6b,0x13,0xb4,0xf8,0x66,0xf1,0x86,0x8d,0x34,0xf3,0x73,0xbf,0xa6,0x98
};
static const u8 P256_S2_SKA[32] = {
    0x06,0xa5,0x16,0x69,0x3c,0x9a,0xa3,0x1a,0x60,0x84,0x54,0x5d,0x0c,0x5d,0xb6,0x41,
    0xb4,0x85,0x72,0xb9,0x72,0x03,0xdd,0xff,0xb7,0xac,0x73,0xf7,0xd0,0x45,0x76,0x63
};
static const u8 P256_S2_PKA[64] = {
    0x2c,0x31,0xa4,0x7b,0x57,0x79,0x80,0x9e,0xf4,0x4c,0xb5,0xea,0xaf,0x5c,0x3e,0x43,
    0xd5,0xf8,0xfa,0xad,0x4a,0x87,0x94,0xcb,0x98,0x7e,0x9b,0x03,0x74,0x5c,0x78,0xdd,
    0x91,0x95,0x12,0x18,0x38,0x98,0xdf,0xbe,0xcd,0x52,0xe2,0x40,0x8e,0x43,0x87,0x1f,
    0xd0,0x21,0x10,0x91,0x17,0xbd,0x3e,0xd4,0xea,0xf8,0x43,0x77,0x43,0x71,0x5d,0x4f
};
static const u8 P256_S2_SKB[32] = {
    0x52,0x9a,0xa0,0x67,0x0d,0x72,0xcd,0x64,0x97,0x50,0x2e,0xd4,0x73,0x50,0x2b,0x03,
    0x7e,0x88,0x03,0xb5,0xc6,0x08,0x29,0xa5,0xa3,0xca,0xa2,0x19,0x50,0x55,0x30,0xba
};
static const u8 P256_S2_PKB[64] = {
    0xf4,0x65,0xe4,0x3f,0xf2,0x3d,0x3f,0x1b,0x9d,0xc7,0xdf,0xc0,0x4d,0xa8,0x75,0x81,
    0x84,0xdb,0xc9,0x66,0x20,0x47,0x96,0xec,0xcf,0x0d,0x6c,0xf5,0xe1,0x65,0x00,0xcc,
    0x02,0x01,0xd0,0x48,0xbc,0xbb,0xd8,0x99,0xee,0xef,0xc4,0x24,0x16,0x4e,0x33,0xc2,
    0x01,0xc2,0xb0,0x10,0xca,0x6b,0x4d,0x43,0xa8,0xa1,0x55,0xca,0xd8,0xec,0xb2,0x79
};
static const u8 P256_S2_DH[32] = {
    0xab,0x85,0x84,0x3a,0x2f,0x6d,0x88,0x3f,0x62,0xe5,0x68,0x4b,0x38,0xe3,0x07,0x33,
    0x5f,0xe6,0xe1,0x94,0x5e,0xcd,0x19,0x60,0x41,0x05,0xc6,0xf2,0x32,0x21,0xeb,0x69
};

static const u8 CMAC_K[16] = {
    0x2b,0x7e,0x15,0x16,0x28,0xae,0xd2,0xa6,0xab,0xf7,0x15,0x88,0x09,0xcf,0x4f,0x3c
};
static const u8 CMAC_M40[40] = {
    0x6b,0xc1,0xbe,0xe2,0x2e,0x40,0x9f,0x96,0xe9,0x3d,0x7e,0x11,0x73,0x93,0x17,0x2a,
    0xae,0x2d,0x8a,0x57,0x1e,0x03,0xac,0x9c,0x9e,0xb7,0x6f,0xac,0x45,0xaf,0x8e,0x51,
    0x30,0xc8,0x1c,0x46,0xa3,0x5c,0xe4,0x11
};
static const u8 CMAC_OUT0[16]  = { 0xbb,0x1d,0x69,0x29,0xe9,0x59,0x37,0x28,0x7f,0xa3,0x7d,0x12,0x9b,0x75,0x67,0x46 };
static const u8 CMAC_OUT16[16] = { 0x07,0x0a,0x16,0xb4,0x6b,0x4d,0x41,0x44,0xf7,0x9b,0xdd,0x9d,0xd0,0x4a,0x28,0x7c };
static const u8 CMAC_OUT40[16] = { 0xdf,0xa6,0x67,0x47,0xde,0x9a,0xe6,0x30,0x30,0xca,0x32,0x61,0x14,0x97,0xc8,0x27 };

static const u8 F4_X[16]   = { 0xd5,0xcb,0x84,0x54,0xd1,0x77,0x73,0x3e,0xff,0xff,0xb2,0xec,0x71,0x2b,0xae,0xab };
static const u8 F4_OUT[16] = { 0xf2,0xc9,0x16,0xf1,0x07,0xa9,0xbd,0x1c,0xf1,0xed,0xa1,0xbe,0xa9,0x74,0x87,0x2d };
static const u8 F5_N2[16]  = { 0xa6,0xe8,0xe7,0xcc,0x25,0xa7,0x5f,0x6e,0x21,0x65,0x83,0xf7,0xff,0x3d,0xc4,0xcf };
static const u8 F5_A1[7]   = { 0x00,0x56,0x12,0x37,0x37,0xbf,0xce };
static const u8 F5_A2[7]   = { 0x00,0xa7,0x13,0x70,0x2d,0xcf,0xc1 };
static const u8 F5_MK[16]  = { 0x29,0x65,0xf1,0x76,0xa1,0x08,0x4a,0x02,0xfd,0x3f,0x6a,0x20,0xce,0x63,0x6e,0x20 };
static const u8 F5_LTK[16] = { 0x69,0x86,0x79,0x11,0x69,0xd7,0xcd,0x23,0x98,0x05,0x22,0xb5,0x94,0x75,0x0a,0x38 };
static const u8 F6_R[16]   = { 0x12,0xa3,0x34,0x3b,0xb4,0x53,0xbb,0x54,0x08,0xda,0x42,0xd2,0x0c,0x2d,0x0f,0xc8 };
static const u8 F6_IOC[3]  = { 0x01,0x01,0x02 };
static const u8 F6_OUT[16] = { 0xe3,0xc4,0x73,0x98,0x9c,0xd0,0xe8,0xc5,0xd2,0x6c,0x0b,0x09,0xda,0x95,0x8f,0x61 };
static const u8 AH_R[3]    = { 0x70,0x81,0x94 };
static const u8 AH_OUT[3]  = { 0x0d,0xfb,0xaa };

static ALIGN4 u8 g_ble[800];

static void rev_copy(u8 *dst, const u8 *src, u32 n) {
    for (u32 i = 0; i < n; i++) dst[i] = src[n - 1 - i];
}

static void check_prepare(const u8 *pdu, u32 len) {
    u8 rsp[23];
    CHECK_EQ(mc_ble_handle_att(g_ble, pdu, len, rsp, sizeof(rsp)), len, "att_prepare_length");
    CHECK_EQ(rsp[0], 0x17, "att_prepare_response");
    CHECK_MEM(rsp + 1, pdu + 1, len - 1, "att_prepare_echo");
    CHECK_EQ(ble_rx_len(g_ble), 0, "att_prepare_no_partial_frame");
}

static void test_queued_write(const u8 *addr) {
    /* Peer GATT server indication (0x1D) must get Confirmation (0x1E); 0x1B/0x23 ignored. */
    u8 rsp[23];
    const u8 ind[] = { 0x1D, 0x05, 0x00, 0x01, 0x00, 0xFF, 0xFF };
    const u8 ntf[] = { 0x1B, 0x05, 0x00, 0xAA };
    mc_ble_init(g_ble, addr, 123456u);
    CHECK(mc_ble_handle_att(g_ble, ind, sizeof(ind), rsp, sizeof(rsp)) == 1u && rsp[0] == 0x1Eu,
          "att_indication_confirm");
    CHECK_EQ(mc_ble_handle_att(g_ble, ntf, sizeof(ntf), rsp, sizeof(rsp)), 0u,
             "att_notification_ignore");

    /* A 22-byte APP_START fits in two Prepare Writes at the default MTU. */
    u8 first[23] = { 0x16, 9, 0, 0, 0, CMD_APP_START, 3, 0, 0, 0, 0,
                     'a','b','c','d','e','f','g','h','i','j','k','l' };
    const u8 last[] = { 0x16, 9, 0, 18, 0, 'm','n','o','p' };
    const u8 execute[] = { 0x18, 1 }, cancel[] = { 0x18, 0 }, bad[] = { 0x18, 2 };
    CHECK_EQ(rd_le16(g_ble + BLE_OFF_MTU), 23, "att_prepare_default_mtu");
    u32 n = mc_ble_handle_att(g_ble, first, sizeof(first), rsp, sizeof(rsp));
    CHECK(n == 5 && rsp[0] == 1 && rsp[1] == 0x16 && rsp[4] == ATT_ERR_INSUFF_AUTH, "att_prepare_auth");
    g_ble[BLE_OFF_AUTH] = 1;
    first[1] = 12; /* CCCD is writable, but not a queued NUS RX target. */
    n = mc_ble_handle_att(g_ble, first, sizeof(first), rsp, sizeof(rsp));
    CHECK(n == 5 && rsp[0] == 1 && rsp[1] == 0x16 && rd_le16(rsp + 2) == 12, "att_prepare_wrong_handle");
    first[1] = 9;
    check_prepare(first, sizeof(first));
    g_ble[BLE_OFF_AUTH] = 0;
    n = mc_ble_handle_att(g_ble, execute, sizeof(execute), rsp, sizeof(rsp));
    CHECK(n == 5 && rsp[0] == 1 && rsp[1] == 0x18 && rsp[4] == ATT_ERR_INSUFF_AUTH, "att_execute_auth");
    CHECK_EQ(ble_rx_len(g_ble), 0, "att_auth_lost_no_frame");
    g_ble[BLE_OFF_AUTH] = 1;
    n = mc_ble_handle_att(g_ble, last, sizeof(last), rsp, sizeof(rsp));
    CHECK(n == 5 && rsp[0] == 1 && rsp[4] == ATT_ERR_INVALID_OFFSET, "att_prepare_gap");
    CHECK_EQ(ble_rx_len(g_ble), 0, "att_rejected_prepare_no_frame");

    check_prepare(first, sizeof(first));
    check_prepare(last, sizeof(last));
    n = mc_ble_handle_att(g_ble, execute, sizeof(execute), rsp, sizeof(rsp));
    CHECK(n == 1 && rsp[0] == 0x19, "att_execute_response");
    CHECK_EQ(ble_rx_len(g_ble), 22, "att_execute_frame_length");
    CHECK_MEM(ble_rx_buf(g_ble), first + 5, 18, "att_execute_first");
    CHECK_MEM(ble_rx_buf(g_ble) + 18, last + 5, 4, "att_execute_last");
    wr_le32(g_ble + 252, 0); /* Simulate the consumer draining RX. */
    mc_ble_handle_att(g_ble, execute, sizeof(execute), rsp, sizeof(rsp));
    CHECK_EQ(ble_rx_len(g_ble), 0, "att_execute_no_replay");

    check_prepare(first, sizeof(first));
    n = mc_ble_handle_att(g_ble, cancel, sizeof(cancel), rsp, sizeof(rsp));
    CHECK(n == 1 && rsp[0] == 0x19, "att_cancel_response");
    CHECK_EQ(ble_rx_len(g_ble), 0, "att_cancel_no_frame");
    mc_ble_handle_att(g_ble, execute, sizeof(execute), rsp, sizeof(rsp));
    CHECK_EQ(ble_rx_len(g_ble), 0, "att_cancel_clears_queue");

    check_prepare(first, sizeof(first));
    n = mc_ble_handle_att(g_ble, bad, sizeof(bad), rsp, sizeof(rsp));
    CHECK(n == 5 && rsp[0] == 1 && rsp[1] == 0x18 && rsp[4] == ATT_ERR_INVALID_PDU, "att_execute_bad_flag");
    CHECK_EQ(ble_rx_len(g_ble), 0, "att_bad_flag_no_frame");
    mc_ble_handle_att(g_ble, execute, sizeof(execute), rsp, sizeof(rsp));
    CHECK_EQ(ble_rx_len(g_ble), 0, "att_bad_flag_clears_queue");

    /* Keep every fragment within MTU, exceeding only the assembled frame limit. */
    u32 off = 0;
    for (; off + 18 <= COMP_MAX_FRAME_SIZE; off += 18) {
        wr_le16(first + 3, (u16)off);
        check_prepare(first, sizeof(first));
    }
    wr_le16(first + 3, (u16)off);
    n = mc_ble_handle_att(g_ble, first, sizeof(first), rsp, sizeof(rsp));
    CHECK(n == 5 && rsp[0] == 1 && rsp[4] == ATT_ERR_INVALID_LEN, "att_prepare_oversize");
    CHECK_EQ(ble_rx_len(g_ble), 0, "att_oversize_no_frame");
    mc_ble_handle_att(g_ble, execute, sizeof(execute), rsp, sizeof(rsp));
    CHECK_EQ(ble_rx_len(g_ble), 0, "att_oversize_clears_queue");
    t_pass("att_authenticated_queued_nus_rx_mtu23");
}

/* Defined by the display HAL on real boards. */
u32 g_ui_ble_pin;
u32 g_ble_default_pin_closed;

/* Runs one pairing up to the 20 confirm/random rounds, typing `pin` on the phone.
 * Returns the number of rounds the node accepted. */
static u32 pair_rounds(const u8 *peer_addr, u32 now, u32 pin, u32 use_shown_pin) {
    static const u8 preq[7] = { 0x01, 0x02, 0x00, 0x0D, 0x10, 0x03, 0x03 };
    u8 rsp[256], req[65], node_pub[64], na[16], c_be[16];
    g_ble[BLE_OFF_PEER_TYPE] = 1;
    memcpy(g_ble + BLE_OFF_PEER_ADDR, peer_addr, 6);
    CHECK_EQ(mc_ble_handle_smp(g_ble, now, preq, 7, rsp, sizeof(rsp)), 7u, "rnd_pin_preq");
    if (use_shown_pin) pin = g_ui_ble_pin;
    req[0] = 0x0C;
    rev_copy(req + 1, P256_S2_PKA, 32);
    rev_copy(req + 33, P256_S2_PKA + 32, 32);
    CHECK_EQ(mc_ble_handle_smp(g_ble, now + 1u, req, 65, rsp, sizeof(rsp)), 65u, "rnd_pin_pubkey");
    rev_copy(node_pub, rsp + 1, 32);
    rev_copy(node_pub + 32, rsp + 33, 32);
    for (u32 bit = 0; bit < 20u; bit++) {
        memset(na, (u8)(0x40u + bit), 16);
        mc_ble_f4(P256_S2_PKA, node_pub, na, (u8)(0x80u | ((pin >> bit) & 1u)), c_be);
        req[0] = 0x03; rev_copy(req + 1, c_be, 16);
        if (mc_ble_handle_smp(g_ble, now + 2u, req, 17, rsp, sizeof(rsp)) != 17u) return bit;
        req[0] = 0x04; rev_copy(req + 1, na, 16);
        if (mc_ble_handle_smp(g_ble, now + 3u, req, 17, rsp, sizeof(rsp)) != 17u) return bit;
    }
    return 20u;
}

/* M2: the public default PIN stops pairing new devices once its window is closed. */
static void test_default_pin_window(const u8 *loc_addr, const u8 *peer_addr) {
    static const u8 preq[7] = { 0x01, 0x02, 0x00, 0x0D, 0x10, 0x03, 0x03 };
    u8 rsp[32];
    mc_ble_init(g_ble, loc_addr, BLE_PIN_DEFAULT);
    CHECK_EQ(pair_rounds(peer_addr, 1000u, BLE_PIN_DEFAULT, 0u), 20u, "def_pin_open_pairs");
    mc_ble_init(g_ble, loc_addr, BLE_PIN_DEFAULT);
    g_ble_default_pin_closed = 1u;
    CHECK_EQ(mc_ble_handle_smp(g_ble, 2000u, preq, 7, rsp, sizeof(rsp)), 2u, "def_pin_closed_len");
    CHECK(rsp[0] == 0x05 && rsp[1] == 0x05, "def_pin_closed_not_supported");
    CHECK_EQ(ble_fail_cnt(g_ble), 0u, "def_pin_closed_no_lockout");
    mc_ble_init(g_ble, loc_addr, 482910u);
    CHECK_EQ(pair_rounds(peer_addr, 3000u, 482910u, 0u), 20u, "own_pin_not_affected");
    g_ble_default_pin_closed = 0u;
    t_pass("smp_default_pin_window");
}

/* M1: with BLE_PIN_RANDOM a PIN recovered from one recorded pairing is useless for the next. */
static void test_random_pin(const u8 *loc_addr, const u8 *peer_addr) {
    mc_ble_init(g_ble, loc_addr, BLE_PIN_RANDOM);
    g_ui_ble_pin = 0xFFFFFFFFu;
    CHECK_EQ(pair_rounds(peer_addr, 1000u, 0u, 1u), 20u, "rnd_pin_shown_works");
    u32 first = g_ui_ble_pin;
    CHECK(first <= 999999u, "rnd_pin_range");
    g_ble[32] = 0u; /* smp_stage: new connection */
    CHECK(pair_rounds(peer_addr, 2000u, first, 0u) < 20u, "rnd_pin_replay_rejected");
    CHECK(g_ui_ble_pin != first && g_ui_ble_pin <= 999999u, "rnd_pin_changes");
    /* A PIN set by the owner is used as is and the screen value is left to the HAL. */
    mc_ble_init(g_ble, loc_addr, 482910u);
    g_ui_ble_pin = 7u;
    CHECK_EQ(pair_rounds(peer_addr, 3000u, 482910u, 0u), 20u, "fixed_pin_still_works");
    CHECK_EQ(g_ui_ble_pin, 7u, "fixed_pin_screen_untouched");
    t_pass("smp_random_pin_per_pairing");
}

int test_main(void) {
    u8 pubA[64], pubB[64], dh1[32], dh2[32], mac[16], mk[16], ltk[16], h3[3];
    u8 rsp[256], req[128];

    /* 1. P-256 BT Core Spec Set 1 & Set 2 + DEBUG_PUBLIC_KEY reject */
    CHECK_EQ(mc_p256_pubkey(P256_S1_SKA, pubA), 1, "p256_s1_pka");
    CHECK_MEM(pubA, P256_S1_PKA, 64, "p256_s1_pka_bytes");
    CHECK_EQ(mc_p256_pubkey(P256_S1_SKB, pubB), 1, "p256_s1_pkb");
    CHECK_MEM(pubB, P256_S1_PKB, 64, "p256_s1_pkb_bytes");
    /* P256_S1_PKA IS the Bluetooth DEBUG_PUBLIC_KEY -> peer ECDH with it MUST be rejected! */
    CHECK_EQ(mc_p256_ecdh(P256_S1_SKB, P256_S1_PKA, dh1), 0, "p256_reject_debug_key");
    /* A * PKB succeeds and equals spec DHKey */
    CHECK_EQ(mc_p256_ecdh(P256_S1_SKA, P256_S1_PKB, dh1), 1, "p256_s1_ecdh");
    CHECK_MEM(dh1, P256_S1_DH, 32, "p256_s1_dh_bytes");

    CHECK_EQ(mc_p256_pubkey(P256_S2_SKA, pubA), 1, "p256_s2_pka");
    CHECK_MEM(pubA, P256_S2_PKA, 64, "p256_s2_pka_bytes");
    CHECK_EQ(mc_p256_pubkey(P256_S2_SKB, pubB), 1, "p256_s2_pkb");
    CHECK_MEM(pubB, P256_S2_PKB, 64, "p256_s2_pkb_bytes");
    CHECK_EQ(mc_p256_ecdh(P256_S2_SKA, P256_S2_PKB, dh1), 1, "p256_s2_ecdh_ab");
    CHECK_EQ(mc_p256_ecdh(P256_S2_SKB, P256_S2_PKA, dh2), 1, "p256_s2_ecdh_ba");
    CHECK_MEM(dh1, P256_S2_DH, 32, "p256_s2_dh_bytes");
    CHECK_MEM(dh1, dh2, 32, "p256_s2_dh_sym");
    t_pass("p256_bt_spec_set1_set2_and_debug_reject");

    /* 2. P-256 security rejects: d==0, d>=N, infinity, off-curve, own pubkey */
    u8 zero32[32], ff32[32], bad64[64];
    memset(zero32, 0, 32);
    memset(ff32, 0xFF, 32);
    memset(bad64, 0, 64);
    CHECK_EQ(mc_p256_pubkey(zero32, pubA), 0, "p256_reject_d0");
    CHECK_EQ(mc_p256_pubkey(ff32, pubA), 0, "p256_reject_d_ge_n");
    CHECK_EQ(mc_p256_ecdh(P256_S2_SKA, bad64, dh1), 0, "p256_reject_inf");
    memcpy(bad64, P256_S2_PKB, 64);
    bad64[63] ^= 0x01; /* off-curve */
    CHECK_EQ(mc_p256_ecdh(P256_S2_SKA, bad64, dh1), 0, "p256_reject_offcurve");
    CHECK_EQ(mc_p256_ecdh(P256_S2_SKA, P256_S2_PKA, dh1), 0, "p256_reject_own_pub");
    t_pass("p256_security_rejects");

    /* 3. RFC 4493 AES-CMAC (0B, 16B, 40B) */
    mc_ble_cmac(CMAC_K, CMAC_M40, 0, mac);
    CHECK_MEM(mac, CMAC_OUT0, 16, "cmac_0B");
    mc_ble_cmac(CMAC_K, CMAC_M40, 16, mac);
    CHECK_MEM(mac, CMAC_OUT16, 16, "cmac_16B");
    mc_ble_cmac(CMAC_K, CMAC_M40, 40, mac);
    CHECK_MEM(mac, CMAC_OUT40, 16, "cmac_40B");
    t_pass("ble_cmac_rfc4493");

    /* 4. BLE Appendix D toolbox: f4, f5, f6, g2, ah, rpa_resolves */
    mc_ble_f4(P256_S1_PKA, P256_S1_SKB, F4_X, 0, mac);
    CHECK_MEM(mac, F4_OUT, 16, "ble_f4");

    mc_ble_f5(P256_S1_DH, F4_X, F5_N2, F5_A1, F5_A2, mk, ltk);
    CHECK_MEM(mk, F5_MK, 16, "ble_f5_mk");
    CHECK_MEM(ltk, F5_LTK, 16, "ble_f5_ltk");

    mc_ble_f6(F5_MK, F4_X, F5_N2, F6_R, F6_IOC, F5_A1, F5_A2, mac);
    CHECK_MEM(mac, F6_OUT, 16, "ble_f6");

    u32 g2v = mc_ble_g2(P256_S1_PKA, P256_S1_SKB, F4_X, F5_N2);
    CHECK_EQ(g2v, 938554u, "ble_g2_d5");

    mc_ble_ah(P256_S1_DH, AH_R, h3);
    CHECK_MEM(h3, AH_OUT, 3, "ble_ah_d7");

    /* rpa_resolves: on-air IRK (LE reversed from spec MSB-first) + RPA = [hash_le(3) || prand_le(3)] */
    u8 irk_air[16], rpa_air[6];
    rev_copy(irk_air, P256_S1_DH, 16);
    rpa_air[0] = AH_OUT[2]; rpa_air[1] = AH_OUT[1]; rpa_air[2] = AH_OUT[0];
    rpa_air[3] = AH_R[2];   rpa_air[4] = AH_R[1];   rpa_air[5] = AH_R[0];
    CHECK_EQ(mc_ble_rpa_resolves(irk_air, rpa_air), 1, "ble_rpa_ok");
    rpa_air[0] ^= 0x01;
    CHECK_EQ(mc_ble_rpa_resolves(irk_air, rpa_air), 0, "ble_rpa_fail");
    t_pass("ble_toolbox_f4_f5_f6_g2_ah_rpa");

    /* 5. ATT/GATT Nordic UART discovery, MTU exchange, auth gating */
    const u8 loc_addr[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0xC6 };
    const u8 peer_addr[6] = { 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xD1 };
    mc_ble_init(g_ble, loc_addr, 123456u);
    CHECK_EQ(rd_le16(g_ble + BLE_OFF_MTU), 23, "ble_init_mtu");
    CHECK_EQ(g_ble[BLE_OFF_AUTH], 0, "ble_init_unauth");

    /* Exchange MTU -> clamps to 251 */
    const u8 att_mtu[] = { 0x02, 0x00, 0x02 }; /* 512 -> clamped to 251 */
    u32 rlen = mc_ble_handle_att(g_ble, att_mtu, 3, rsp, sizeof(rsp));
    CHECK_EQ(rlen, 3, "att_mtu_len");
    CHECK_EQ(rsp[0], 0x03, "att_mtu_op");
    CHECK_EQ(rd_le16(g_ble + BLE_OFF_MTU), 251, "att_mtu_clamped");

    /* Write NUS RX (handle 9) while unauthenticated -> ATT_ERR_INSUFF_AUTH (0x05) */
    const u8 att_wr_unauth[] = { 0x12, 0x09, 0x00, 'H', 'i' };
    rlen = mc_ble_handle_att(g_ble, att_wr_unauth, sizeof(att_wr_unauth), rsp, sizeof(rsp));
    CHECK(rlen == 5 && rsp[0] == 0x01 && rsp[4] == ATT_ERR_INSUFF_AUTH, "att_auth_gate");

    /* Read By Group Type (Primary Services 0x2800) */
    const u8 att_svc[] = { 0x10, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0x28 };
    rlen = mc_ble_handle_att(g_ble, att_svc, sizeof(att_svc), rsp, sizeof(rsp));
    CHECK(rlen >= 8 && rsp[0] == 0x11, "att_primary_svc_disc");
    t_pass("att_nus_discovery_mtu_and_auth_gate");

    test_queued_write(loc_addr);

    /* 6. Full 20-round SMP LESC Passkey handshake + authenticated NUS RX/TX/Notify */
    mc_ble_init(g_ble, loc_addr, 654321u);
    g_ble[BLE_OFF_PEER_TYPE] = 1;
    memcpy(g_ble + BLE_OFF_PEER_ADDR, peer_addr, 6);

    /* Step A: PAIRING_REQ (op=0x01, io=KeyboardOnly(2), oob=0, auth=0x0D(bond|mitm|sc), maxk=16, ikd=3, rkd=3) */
    const u8 smp_preq[7] = { 0x01, 0x02, 0x00, 0x0D, 0x10, 0x03, 0x03 };
    /* Verify Public BD_ADDR (local_addr_type == 0) suppresses responder IRK/ID_ADDR distribution */
    g_ble[BLE_OFF_LOCAL_TYPE] = 0;
    rlen = mc_ble_handle_smp(g_ble, 1000, smp_preq, 7, rsp, sizeof(rsp));
    CHECK(rlen == 7 && rsp[0] == 0x02 && rsp[6] == 0x00u, "smp_rsp_resp_kdist_public_zero");
    /* Re-init with static random local address (local_addr_type == 1) for full pairing handshake */
    mc_ble_init(g_ble, loc_addr, 654321u);
    g_ble[BLE_OFF_PEER_TYPE] = 1;
    memcpy(g_ble + BLE_OFF_PEER_ADDR, peer_addr, 6);
    rlen = mc_ble_handle_smp(g_ble, 1000, smp_preq, 7, rsp, sizeof(rsp));
    CHECK(rlen == 7 && rsp[0] == 0x02, "smp_pairing_rsp");
    CHECK_EQ(rsp[5], 0x02u, "smp_rsp_init_kdist");
    CHECK_EQ(rsp[6], 0x02u, "smp_rsp_resp_kdist");
    u8 rsp_iocap[3] = { rsp[1], rsp[2], rsp[3] }; /* io, oob, auth */
    (void)rsp_iocap;

    /* Step B: PUBLIC_KEY (op=0x0C, peer X_le || Y_le using Set 2 A) */
    req[0] = 0x0C;
    rev_copy(req + 1, P256_S2_PKA, 32);
    rev_copy(req + 33, P256_S2_PKA + 32, 32);
    rlen = mc_ble_handle_smp(g_ble, 1010, req, 65, rsp, sizeof(rsp));
    CHECK(rlen == 65 && rsp[0] == 0x0C, "smp_pubkey_rsp");

    /* Recover responder pubkey (BE) & compute DHKey */
    u8 resp_pub_be[64], dh_be[32];
    rev_copy(resp_pub_be, rsp + 1, 32);
    rev_copy(resp_pub_be + 32, rsp + 33, 32);
    CHECK_EQ(mc_p256_ecdh(P256_S2_SKA, resp_pub_be, dh_be), 1, "smp_init_ecdh");

    /* Step C: 20 rounds of PAIRING_CONFIRM (0x03) + PAIRING_RANDOM (0x04) */
    u8 peer_nb_be[16], init_na_be[16], c_be[16];
    for (u32 bit = 0; bit < 20; bit++) {
        memset(init_na_be, (u8)(0x30 + bit), 16);
        u8 ri = (u8)(0x80u | ((654321u >> bit) & 1u));
        mc_ble_f4(P256_S2_PKA, resp_pub_be, init_na_be, ri, c_be);

        req[0] = 0x03;
        rev_copy(req + 1, c_be, 16);
        rlen = mc_ble_handle_smp(g_ble, 1020 + bit * 10, req, 17, rsp, sizeof(rsp));
        CHECK(rlen == 17 && rsp[0] == 0x03, "smp_confirm_rsp");

        req[0] = 0x04;
        rev_copy(req + 1, init_na_be, 16);
        rlen = mc_ble_handle_smp(g_ble, 1025 + bit * 10, req, 17, rsp, sizeof(rsp));
        CHECK(rlen == 17 && rsp[0] == 0x04, "smp_random_rsp");
        rev_copy(peer_nb_be, rsp + 1, 16);
    }

    /* Step D: DHKEY_CHECK (0x0D) using f5 + f6 */
    u8 a1[7], a2[7], r16[16], ioc_a[3], ea_be[16];
    a1[0] = 1; rev_copy(a1 + 1, peer_addr, 6);
    a2[0] = 1; rev_copy(a2 + 1, loc_addr, 6);
    mc_ble_f5(dh_be, init_na_be, peer_nb_be, a1, a2, mk, ltk);
    memset(r16, 0, 16);
    wr_be32(r16 + 12, 654321u);
    ioc_a[0] = smp_preq[3]; ioc_a[1] = smp_preq[2]; ioc_a[2] = smp_preq[1]; /* auth, oob, io */
    mc_ble_f6(mk, init_na_be, peer_nb_be, r16, ioc_a, a1, a2, ea_be);

    req[0] = 0x0D;
    rev_copy(req + 1, ea_be, 16);
    rlen = mc_ble_handle_smp(g_ble, 2000, req, 17, rsp, sizeof(rsp));
    CHECK(rlen == 17 && rsp[0] == 0x0D, "smp_dhkey_check_rsp");
    /* The key is agreed, but the link is still in the clear: no access before encryption */
    CHECK_EQ(g_ble[BLE_OFF_LTK_FRESH], 1, "smp_key_agreed");
    CHECK_EQ(g_ble[BLE_OFF_AUTH], 0, "smp_no_access_before_encryption");
    {
        const u8 early[] = { 0x12, 0x09, 0x00, 'e', 'v', 'i', 'l' };
        u8 er[8];
        CHECK(mc_ble_handle_att(g_ble, early, sizeof(early), er, sizeof(er)) == 5u && er[0] == 0x01u &&
              er[4] == ATT_ERR_INSUFF_ENC, "smp_plaintext_write_refused");
        CHECK_EQ(ble_rx_len(g_ble), 0u, "smp_plaintext_write_dropped");
    }
    g_ble[BLE_OFF_AUTH] = 1; /* the link layer reports encryption */

    /* Compare derived LTK (on-air LE) */
    u8 ltk_air[16];
    rev_copy(ltk_air, ltk, 16);
    CHECK_MEM(ble_ltk(g_ble), ltk_air, 16, "smp_ltk_match");

    /* Step E: IDENTITY_INFO (0x08) + IDENTITY_ADDR_INFO (0x09) -> bond saved + RPA matches */
    u8 peer_irk_air[16];
    for (u32 i = 0; i < 16; i++) peer_irk_air[i] = (u8)(0xA0 + i);
    req[0] = 0x08; memcpy(req + 1, peer_irk_air, 16);
    mc_ble_handle_smp(g_ble, 2010, req, 17, rsp, sizeof(rsp));
    req[0] = 0x09; req[1] = 1; memcpy(req + 2, peer_addr, 6);
    mc_ble_handle_smp(g_ble, 2020, req, 8, rsp, sizeof(rsp));
    CHECK_EQ(ble_bond_cnt(g_ble), 1, "smp_bond_saved");

    /* Construct valid RPA for peer_irk_air and verify mc_ble_match_rpa returns bond slot 0 */
    u8 irk_be[16], prand_be[3] = { 0x5A, 0x12, 0x34 }, hash_be[3], test_rpa[6];
    rev_copy(irk_be, peer_irk_air, 16);
    mc_ble_ah(irk_be, prand_be, hash_be);
    test_rpa[0] = hash_be[2]; test_rpa[1] = hash_be[1]; test_rpa[2] = hash_be[0];
    test_rpa[3] = prand_be[2]; test_rpa[4] = prand_be[1]; test_rpa[5] = prand_be[0];
    CHECK_EQ(ble_match_rpa(g_ble, test_rpa), 0, "smp_rpa_matches_bond0");
    test_rpa[0] ^= 0xFF;
    CHECK_EQ(ble_match_rpa(g_ble, test_rpa), -1, "smp_rpa_mismatch");

    /* Authenticated NUS RX write + CCCD enable + Notify build */
    const u8 att_wr_ok[] = { 0x12, 0x09, 0x00, 'O', 'K', '!' };
    rlen = mc_ble_handle_att(g_ble, att_wr_ok, sizeof(att_wr_ok), rsp, sizeof(rsp));
    CHECK(rlen == 1 && rsp[0] == 0x13, "att_wr_auth_ok");
    CHECK_EQ(ble_rx_len(g_ble), 3, "att_rx_len");
    CHECK_MEM(ble_rx_buf(g_ble), "OK!", 3, "att_rx_data");

    /* Only negotiated queue SEND can use the fixed 180-byte RX buffer's
     * final four bytes. A maximum length 160-byte DM takes 179 bytes. */
    u8 tracked[184] = {0x12, 0x09, 0x00, MCEP_OPCODE, MCEP_SUB_TX_QUEUE_SEND};
    rlen = mc_ble_handle_att(g_ble, tracked, 182u, rsp, sizeof(rsp));
    CHECK(rlen == 1 && rsp[0] == 0x13 && ble_rx_len(g_ble) == 179u, "att_queue_send_179");
    tracked[4] = MCEP_SUB_TX_QUEUE;
    rlen = mc_ble_handle_att(g_ble, tracked, 182u, rsp, sizeof(rsp));
    CHECK(rlen == 5 && rsp[4] == 0x0Du, "att_legacy_limit_176");
    tracked[4] = MCEP_SUB_TX_QUEUE_SEND;
    rlen = mc_ble_handle_att(g_ble, tracked, 184u, rsp, sizeof(rsp));
    CHECK(rlen == 5 && rsp[4] == 0x0Du, "att_queue_limit_180");

    const u8 att_cccd[] = { 0x12, 0x0C, 0x00, 0x01, 0x00 };
    rlen = mc_ble_handle_att(g_ble, att_cccd, sizeof(att_cccd), rsp, sizeof(rsp));
    CHECK(rlen == 1 && rsp[0] == 0x13, "att_cccd_ok");
    CHECK_EQ(rd_le16(g_ble + BLE_OFF_CCCD), 1, "att_cccd_set");

    rlen = mc_ble_build_notify(g_ble, (const u8 *)"PING", 4, rsp, sizeof(rsp));
    CHECK(rlen == 7 && rsp[0] == 0x1B && rsp[1] == 0x0B && rsp[2] == 0x00, "att_notify_hdr");
    CHECK_MEM(rsp + 3, "PING", 4, "att_notify_body");
    t_pass("smp_lesc_20round_passkey_bond_rpa_and_nus_io");

    /* 7. SMP 3-failure exponential lockout backoff (60s -> 120s) */
    mc_ble_init(g_ble, loc_addr, 111111u);
    g_ble[BLE_OFF_PEER_TYPE] = 1;
    memcpy(g_ble + BLE_OFF_PEER_ADDR, peer_addr, 6);
    const u32 fail_times[4] = { 1000u, 2000u, 3000u, 63100u };
    for (u32 i = 0; i < 4; i++) {
        u32 t = fail_times[i];
        if (i == 3) {
            /* At t=62,999 ms (before 63,000 ms), MUST still be locked with REPEATED_ATTEMPTS (0x09) */
            rlen = mc_ble_handle_smp(g_ble, 62999u, smp_preq, 7, rsp, sizeof(rsp));
            CHECK(rlen == 2 && rsp[0] == 0x05 && rsp[1] == SMP_ERR_REPEATED_ATTEMPTS, "smp_lockout_60s_enforced");
        }
        rlen = mc_ble_handle_smp(g_ble, t, smp_preq, 7, rsp, sizeof(rsp));
        CHECK(rlen == 7 && rsp[0] == 0x02, "smp_fail_preq");
        req[0] = 0x0C;
        rev_copy(req + 1, P256_S2_PKA, 32);
        rev_copy(req + 33, P256_S2_PKA + 32, 32);
        rlen = mc_ble_handle_smp(g_ble, t + 1, req, 65, rsp, sizeof(rsp));
        CHECK(rlen == 65 && rsp[0] == 0x0C, "smp_fail_pk");
        /* Send bogus confirm + random -> CONFIRM_VALUE_FAILED (0x04) */
        req[0] = 0x03; memset(req + 1, 0xAA, 16);
        rlen = mc_ble_handle_smp(g_ble, t + 2, req, 17, rsp, sizeof(rsp));
        CHECK(rlen == 17 && rsp[0] == 0x03, "smp_fail_conf");
        req[0] = 0x04; memset(req + 1, 0xBB, 16);
        rlen = mc_ble_handle_smp(g_ble, t + 3, req, 17, rsp, sizeof(rsp));
        CHECK(rlen == 2 && rsp[0] == 0x05 && rsp[1] == SMP_ERR_CONFIRM_FAIL, "smp_fail_confirm_err");
    }
    CHECK(ble_fail_cnt(g_ble) >= 4, "smp_fail_cnt_4");
    CHECK(ble_lockout(g_ble) >= 180000u, "smp_lockout_120s");
    rlen = mc_ble_handle_smp(g_ble, 182999u, smp_preq, 7, rsp, sizeof(rsp));
    CHECK(rlen == 2 && rsp[0] == 0x05 && rsp[1] == SMP_ERR_REPEATED_ATTEMPTS, "smp_lockout_120s_enforced");
    /* Long after it expired the lockout must not come back when the ms clock wraps around */
    rlen = mc_ble_handle_smp(g_ble, 183100u + 0x80000000u, smp_preq, 7, rsp, sizeof(rsp));
    CHECK(rlen == 7 && rsp[0] == 0x02, "smp_lockout_not_back_after_24_days");
    t_pass("smp_lockout_backoff_60s_to_120s");

    /* A random PIN per pairing: a stranger's failures cost the owner 30 s, never minutes */
    mc_ble_init(g_ble, loc_addr, BLE_PIN_RANDOM);
    u32 rt = 1000u;
    for (u32 i = 0; i < 6u; i++) {
        CHECK(pair_rounds(peer_addr, rt, 0u, 0u) < 20u, "smp_random_pin_fails");
        if (i >= 2u) {
            rlen = mc_ble_handle_smp(g_ble, rt + 29000u, smp_preq, 7, rsp, sizeof(rsp));
            CHECK(rlen == 2 && rsp[1] == SMP_ERR_REPEATED_ATTEMPTS, "smp_random_pin_throttled");
        }
        rt += (i >= 2u) ? 30010u : 100u;
    }
    CHECK_EQ(pair_rounds(peer_addr, rt, 0u, 1u), 20u, "smp_random_pin_owner_pairs");
    t_pass("smp_random_pin_not_locked_by_strangers");

    test_random_pin(loc_addr, peer_addr);
    test_default_pin_window(loc_addr, peer_addr);

    t_puts("=== ALL BLE HOST TESTS PASSED ===\n");
    return 0;
}
