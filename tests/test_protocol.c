/* ============================================================================
 * Unified Freestanding C Protocol + Radio Driver Test Suite (ARM/RV32/Xtensa)
 * Links real crypto + core/{packet,advert,radio_math,mesh,repeater,companion}
 * + proto/mcrs_ext + radio/{sx1262|lr2021} + tests/mock_hal.c
 * ============================================================================ */
#include "test_harness.h"

/* Core protocol & crypto prototypes */
extern void mc_ed25519_from_seed(const u8 *seed32, u8 *prv64, u8 *pub32);
extern u32  mc_packet_parse(const u8 *raw, u32 raw_len, void *pkt);
extern i32  mc_packet_encode(const void *pkt, u8 *raw255);
extern void mc_packet_hash(const void *pkt, u8 *hash8);
extern u32  mc_seen_check_add(void *tbl, const u8 *hash8);
extern u32  mc_advert_encode_data(u8 adv_type, i32 lat_udeg, i32 lon_udeg, u32 has_loc,
                                  const u8 *name, u32 name_len, u8 *out32);
extern u32  mc_advert_build_packet(const void *node, void *pkt);
extern u32  mc_advert_verify_packet(const void *pkt);
extern u32  mc_radio_airtime_ms(const void *cfg, u32 pkt_len);
extern u32  mc_mesh_route_rx(void *node, void *pkt);
extern u32  mc_repeater_cli(void *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap);
extern u32  mc_companion_handle_frame(void *node, const u8 *in_frame, u32 in_len, u8 *out_frame, u32 out_cap);

/* Queue flags mirror mc_core.h for this raw-buffer ABI suite. */
#define MC_TXQ_FLAG_FWD        0x01u
#define MC_TXQ_FLAG_CHECK_DUTY 0x02u
#define MC_TXQ_FLAG_CHECK_CAD  0x04u
extern void mc_cli_prefs_reset(void);
extern void mc_txq_init(void *q);
extern void mc_txq_set_tx_cr_cb(u32 (*cb)(const u8 *buf, u32 len, u8 cr));
extern void mc_txq_set_rx_busy_cb(u32 (*cb)(u32 now_ms));
extern u32  mc_txq_enqueue(void *q, void *node, const void *pkt, const u8 *hash8,
                           u32 now_ms, u32 delay_ms, u8 flags,
                           void (*log_write)(const u8 *buf, u32 len));
extern u32  mc_txq_poll(void *q, void *node, u32 now_ms, void *duty_st, const void *ops);
extern u32  mc_txq_resend_window_ms(u32 airtime_ms, u8 attempt);
extern u32  g_rptr_txq_len;

/* Mock HAL + Radio driver prototypes */
extern void mock_hal_reset_state(void);
extern void hal_delay_ms(u32 ms);
extern u32 mock_inst_raw, mock_inst_reads;
#if defined(ARCH_RV32)
extern void mock_hal_reset(void);
extern void mock_hal_inject_rx(const u8 *data, u32 len, i8 snr, u8 rssi, u32 irq);
extern void mock_hal_set_cad_irq(u32 irq_val);
extern u32  mock_cmd_count, mock_reset_count, mock_cal_seen, mock_tx_len, mock_last_sync, mock_rx_has_crc;
extern u8   mock_tx_fifo[260], mock_xosc_trim[4];
extern u32  mock_millis, mock_tx_irq, mock_irq_read_ms;
extern u8   mock_last_mod[4], mock_tx_mod[4];
extern u32  mock_mod_writes, mock_tx_count, mock_set_rx_count, mock_fem_mode;
extern u32  mock_pa_writes, mock_txp_writes;
extern u8   mock_rx_fifo_stat1, mock_stat1_fail_op;
extern u32  mock_stat1_fail_left, mock_err_left;
extern u16  mock_err_word;
extern u32  mock_busy_post_polls, mock_busy_waited_total;
extern u32  lr2021_init(const void *cfg);
extern u32  lr2021_set_rx(void);
extern u32  lr2021_tx(const u8 *buf, u32 len);
extern u32  lr2021_tx_cr(const u8 *buf, u32 len, u8 cr);
extern i32  lr2021_poll_rx(u8 *buf, u32 max_len, i8 *out_snr, u8 *out_rssi);
extern i32  lr2021_idle_rssi(u32 now_ms);
extern u32  lr2021_sleep(void);
extern u32 mock_irq_flags;
extern u32  lr2021_cad(void);
static u32  s_lr_spin_mode;
static u32  s_lr_spin_polls;
static u32  s_lr_spin_sub;
u32 hal_radio_irq(void) {
    if (!s_lr_spin_mode) return 1u;
    s_lr_spin_polls++;
    if (++s_lr_spin_sub >= 1000u) {
        s_lr_spin_sub = 0u;
        mock_millis++;
    }
    if (s_lr_spin_polls >= 350000u) {
        mock_irq_flags = (1u << 19); /* LR_IRQ_TX_DONE */
        return 1u;
    }
    return 0u;
}
#else
extern u32  mock_cmd_count, mock_reset_count, mock_last_fem, mock_next_irq;
extern u32  mock_rf_freq, mock_reg_rxgain, mock_reg_ocp, mock_tx_len, mock_rx_len;
extern u32  mock_pkt_rssi, mock_pkt_snr, mock_reg_rx_crc;
extern u8   mock_tx_buf[256], mock_rx_buf[256], mock_reg_sw[4], mock_reg_tx_mod;
extern u8   mock_img_cal[4], mock_cmd_status_op, mock_cmd_status_val;
extern u8   mock_img_cal_seen, mock_tcxo_seen, mock_por_cmd_err;
extern u16  mock_dev_err_cal, mock_dev_err_post;
extern u32  mock_dev_err_clears, mock_busy_stuck, mock_busy_on_sleep;
extern u8   mock_last_mod[4], mock_tx_mod[4], mock_last_pa[4], mock_last_txp[2];
extern u8   mock_status_byte, mock_status_force_zero, mock_chip_mode, mock_pkt_type;
extern u32  mock_mod_writes, mock_pa_writes, mock_txp_writes, mock_status_left;
extern u32  mock_tx_count, mock_set_rx_count, mock_fem_rx_while_tx;
extern u32  sx1262_init(const void *cfg);
extern u32  sx1262_set_rx(void);
extern u32  sx1262_tx(const u8 *buf, u32 len);
extern u32  sx1262_tx_cr(const u8 *buf, u32 len, u8 cr);
extern i32  sx1262_poll_rx(u8 *buf, u32 max_len, i8 *out_snr, u8 *out_rssi);
extern i32  sx1262_idle_rssi(u32 now_ms);
extern u32  sx1262_is_receiving(u32 now_ms);
extern u32  sx1262_cad(void);
extern u32  sx1262_cad_timeout_ms(const void *cfg);
extern void sx1262_agc_reset(void);
#endif

static ALIGN4 u8 g_node[NODE_STRUCT_SIZE];
static ALIGN4 u8 g_pkt[PKT_STRUCT_SIZE];
static ALIGN4 u8 g_pkt2[PKT_STRUCT_SIZE];
static ALIGN4 u8 g_seen[SEEN_STRUCT_SIZE];

static const u8 V_TXT_HASH8[8]   = { 0x00,0xf0,0xb1,0x4a,0x29,0x47,0xcc,0x38 };
static const u8 V_TRACE_HASH8[8] = { 0x16,0xad,0xbe,0x49,0x5c,0x1c,0x46,0x7c };
static const u8 V_SEED_A[32] = {
    0x01,0x08,0x0f,0x16,0x1d,0x24,0x2b,0x32,0x39,0x40,0x47,0x4e,0x55,0x5c,0x63,0x6a,
    0x71,0x78,0x7f,0x86,0x8d,0x94,0x9b,0xa2,0xa9,0xb0,0xb7,0xbe,0xc5,0xcc,0xd3,0xda
};

static void init_test_node(u8 role) {
    memset(g_node, 0, sizeof(g_node));
    mc_ed25519_from_seed(V_SEED_A, g_node + NODE_OFF_PRV_KEY, g_node + NODE_OFF_PUB_KEY);
    g_node[NODE_OFF_ROLE] = role;
    wr_le16(g_node + NODE_OFF_FLAGS, (role == MC_ADV_TYPE_REPEATER) ? 1 : 0);
    g_node[NODE_OFF_MAX_HOPS] = 16;
    wr_le32(g_node + NODE_OFF_RTC_SEC, 1700000100u);
    strcpy((char *)(g_node + NODE_OFF_NAME), "AsmTestNode");
    /* RadioParams @ NODE_OFF_RADIO */
    u8 *rc = g_node + NODE_OFF_RADIO;
    wr_le32(rc + RCFG_OFF_FREQ_HZ, 869618000u);
    wr_le32(rc + RCFG_OFF_BW_HZ, 62500u);
    rc[RCFG_OFF_SF] = 8;
    rc[RCFG_OFF_CR] = 5;
    rc[RCFG_OFF_TX_POWER] = 22;
    rc[RCFG_OFF_FLAGS] = 0x0B; /* rx_boost | use_tcxo | has_fem */
    wr_le16(rc + RCFG_OFF_PREAMBLE, 32);
    rc[RCFG_OFF_SW_HI] = 0x14;
    rc[RCFG_OFF_SW_LO] = 0x24;
}

/* ============================================================================
 * Repeater dyncr: per-queued-packet CR, skip safety, failure restoration
 * Exercises SX1262 (ARM/Xtensa) and LR2021 (RV32) through mock HAL.
 * ============================================================================ */
typedef struct {
    u32  (*duty_allow)(void *duty_st, u32 now_ms, u32 airtime_ms, u32 factor);
    u32  (*radio_cad)(void);
    u32  (*radio_tx)(const u8 *buf, u32 len);
    void (*radio_set_rx)(void);
    void (*led_set)(u32 on);
    void (*log_write)(const u8 *buf, u32 len);
} TDynOps;

static ALIGN4 u8 t_dyn_txq[2560];
static u32 t_dyn_last_air;
static u32 t_dyn_duty_wait;
static u32 t_dyn_duty_calls;
static u32 t_dyn_cad_busy;
static u32 t_dyn_cad_calls;
static u32 t_dyn_base_tx_calls;
static u32 t_dyn_rx_cb_calls;
static u32 t_dyn_tx_fail;

static u32 t_dyn_duty_cb(void *d, u32 now_ms, u32 air, u32 factor) {
    (void)d; (void)now_ms; (void)factor;
    t_dyn_last_air = air;
    t_dyn_duty_calls++;
    return t_dyn_duty_wait;
}

static u32 t_dyn_cad_cb(void) {
    t_dyn_cad_calls++;
    return t_dyn_cad_busy;
}

static u32 t_dyn_tx_cr_cb(const u8 *buf, u32 len, u8 cr) {
#if defined(ARCH_RV32)
    mock_tx_irq = t_dyn_tx_fail ? (1u << 21) : (1u << 19);
    return lr2021_tx_cr(buf, len, cr);
#else
    mock_next_irq = t_dyn_tx_fail ? SX1262_IRQ_TIMEOUT : SX1262_IRQ_TX_DONE;
    return sx1262_tx_cr(buf, len, cr);
#endif
}

static u32 t_dyn_base_tx_cb(const u8 *buf, u32 len) {
    t_dyn_base_tx_calls++;
#if defined(ARCH_RV32)
    mock_tx_irq = t_dyn_tx_fail ? (1u << 21) : (1u << 19);
    return lr2021_tx(buf, len);
#else
    mock_next_irq = t_dyn_tx_fail ? SX1262_IRQ_TIMEOUT : SX1262_IRQ_TX_DONE;
    return sx1262_tx(buf, len);
#endif
}

static void t_dyn_set_rx_cb(void) {
    t_dyn_rx_cb_calls++;
#if defined(ARCH_RV32)
    (void)lr2021_set_rx();
#else
    (void)sx1262_set_rx();
#endif
}

static u32 t_dyn_cr_from_mod(const u8 *mod) {
#if defined(ARCH_RV32)
    return (u32)(mod[1] >> 4);
#else
    return (u32)mod[2];
#endif
}

static u32 t_dyn_in_rx(void) {
#if defined(ARCH_RV32)
    return (mock_fem_mode == 1u) ? 1u : 0u;
#else
    return (mock_last_fem == 1u) ? 1u : 0u;
#endif
}

static u32 t_dyn_init_radio(const void *cfg) {
    mock_hal_reset_state();
    u32 rc;
#if defined(ARCH_RV32)
    rc = lr2021_init(cfg);
#else
    rc = sx1262_init(cfg);
#endif
    mock_mod_writes = 0u;
    mock_tx_count = 0u;
    mock_set_rx_count = 0u;
    return rc;
}

static const TDynOps t_dyn_ops = {
    t_dyn_duty_cb, t_dyn_cad_cb, t_dyn_base_tx_cb,
    t_dyn_set_rx_cb, 0, 0
};

static void t_dyn_cli(const char *cmd) {
    u8 out[64];
    (void)mc_repeater_cli(g_node, (const u8 *)cmd, (u32)strlen(cmd), out, sizeof(out));
}

static void t_dyn_build_pkt(u8 *pkt, u8 header, u8 path_len, i8 snr, u8 marker) {
    memset(pkt, 0, PKT_STRUCT_SIZE);
    pkt[PKT_OFF_HEADER] = header;
    pkt[PKT_OFF_PATH_LEN] = path_len;
    pkt[PKT_OFF_SNR] = (u8)snr;
    if (path_len > 0u) pkt[PKT_OFF_PATH] = marker;
    wr_le16(pkt + PKT_OFF_PAYLOAD_LEN, 8u);
    for (u32 i = 0u; i < 8u; i++) pkt[PKT_OFF_PAYLOAD + i] = (u8)(marker + i);
}

static u32 t_dyn_encoded_len(const u8 *pkt, u8 *raw) {
    i32 n = mc_packet_encode(pkt, raw);
    return (n > 0) ? (u32)n : 0u;
}

static u32 t_dyn_air(u8 cr, u32 len) {
    u8 cfg[RCFG_STRUCT_SIZE];
    memcpy(cfg, g_node + NODE_OFF_RADIO, RCFG_STRUCT_SIZE);
    cfg[RCFG_OFF_CR] = cr;
    return mc_radio_airtime_ms(cfg, len);
}

static void test_repeater_dyncr_tx_queue(void) {
    ALIGN4 u8 pkt1[PKT_STRUCT_SIZE];
    ALIGN4 u8 pkt2[PKT_STRUCT_SIZE];
    u8 raw[MC_MAX_TRANS_UNIT];
    u8 dummy_duty[16];
    const u8 f_hdr = (u8)((MC_PT_TXT_MSG << 2) | MC_ROUTE_FLOOD);
    const u8 d_hdr = (u8)((MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT);
    memset(dummy_duty, 0, sizeof(dummy_duty));

    init_test_node(MC_ADV_TYPE_REPEATER);
    g_node[NODE_OFF_RADIO + RCFG_OFF_SF] = 8u;
    wr_le32(g_node + NODE_OFF_RADIO + RCFG_OFF_BW_HZ, 62500u);
    g_node[NODE_OFF_RADIO + RCFG_OFF_CR] = 6u;
    g_node[NODE_OFF_RADIO + RCFG_OFF_FLAGS] = 0x01u;
    wr_le16(g_node + NODE_OFF_RADIO + RCFG_OFF_PREAMBLE, 32u);
    CHECK_EQ(t_dyn_init_radio(g_node + NODE_OFF_RADIO), 0u, "dyncr_radio_init");
    CHECK_EQ(t_dyn_cr_from_mod(mock_last_mod), 2u, "dyncr_base_cr_6");

    mc_cli_prefs_reset();
    mc_txq_set_rx_busy_cb(0);
    mc_txq_set_tx_cr_cb(t_dyn_tx_cr_cb);

    /* Direct facade transaction restores base CR + RX on success and error. */
    const u8 msg[] = { 0x09, 0x00, 'd', 'y', 'n', 'c', 'r' };
    t_dyn_tx_fail = 0u;
    mock_mod_writes = 0u; mock_tx_count = 0u; mock_set_rx_count = 0u;
    CHECK_EQ(t_dyn_tx_cr_cb(msg, sizeof(msg), 8u), 0u, "dyncr_direct_tx_ok");
    CHECK_EQ(t_dyn_cr_from_mod(mock_tx_mod), 4u, "dyncr_direct_tx_cr8");
    CHECK_EQ(t_dyn_cr_from_mod(mock_last_mod), 2u, "dyncr_direct_restore_ok");
    CHECK_EQ(t_dyn_in_rx(), 1u, "dyncr_direct_rx_ok");
    CHECK(mock_set_rx_count >= 1u, "dyncr_direct_set_rx_ok");
    t_dyn_tx_fail = 1u;
    mock_mod_writes = 0u; mock_tx_count = 0u; mock_set_rx_count = 0u;
    CHECK(t_dyn_tx_cr_cb(msg, sizeof(msg), 8u) != 0u, "dyncr_direct_tx_fail");
    CHECK_EQ(t_dyn_cr_from_mod(mock_last_mod), 2u, "dyncr_direct_restore_fail");
    CHECK_EQ(t_dyn_in_rx(), 1u, "dyncr_direct_rx_fail");
    CHECK(mock_set_rx_count >= 1u, "dyncr_direct_set_rx_fail");
    t_dyn_tx_fail = 0u;
    t_pass("dyncr_tx_cr_driver_restore_both_radios");

    /* Default dyncr off: forwarded packet stays on configured CR6. */
    mc_txq_init(t_dyn_txq);
    mock_mod_writes = 0u; mock_tx_count = 0u; t_dyn_base_tx_calls = 0u;
    t_dyn_build_pkt(pkt1, f_hdr, 0u, -20, 0x10u);
    CHECK_EQ(mc_txq_enqueue(t_dyn_txq, g_node, pkt1, NULL, 1000u, 0u,
                            MC_TXQ_FLAG_FWD | MC_TXQ_FLAG_CHECK_DUTY, NULL), 1u, "dyncr_off_enq");
    t_dyn_duty_wait = 0u;
    CHECK_EQ(mc_txq_poll(t_dyn_txq, g_node, 1000u, dummy_duty, &t_dyn_ops), 1u, "dyncr_off_poll");
    CHECK_EQ(t_dyn_base_tx_calls, 1u, "dyncr_off_base_tx");
    CHECK_EQ(mock_tx_count, 1u, "dyncr_off_tx_count");
    CHECK_EQ(t_dyn_cr_from_mod(mock_tx_mod), 2u, "dyncr_off_base_cr_tx");
    CHECK_EQ(mock_mod_writes, 0u, "dyncr_off_no_mod_change");
    CHECK_EQ(g_node[NODE_OFF_RADIO + RCFG_OFF_CR], 6u, "dyncr_off_cfg_unchanged");

    /* dyncr on, locally generated packet stays on configured CR6. */
    t_dyn_cli("set dyncr on");
    mc_txq_init(t_dyn_txq);
    mock_mod_writes = 0u; mock_tx_count = 0u; t_dyn_base_tx_calls = 0u;
    t_dyn_build_pkt(pkt1, f_hdr, 0u, -20, 0x20u);
    CHECK_EQ(mc_txq_enqueue(t_dyn_txq, g_node, pkt1, NULL, 1000u, 0u,
                            MC_TXQ_FLAG_CHECK_DUTY, NULL), 1u, "dyncr_local_enq");
    CHECK_EQ(mc_txq_poll(t_dyn_txq, g_node, 1000u, dummy_duty, &t_dyn_ops), 1u, "dyncr_local_poll");
    CHECK_EQ(t_dyn_base_tx_calls, 1u, "dyncr_local_base_tx");
    CHECK_EQ(t_dyn_cr_from_mod(mock_tx_mod), 2u, "dyncr_local_base_cr");
    CHECK_EQ(mock_mod_writes, 0u, "dyncr_local_no_mod_change");
    CHECK_EQ(g_node[NODE_OFF_RADIO + RCFG_OFF_CR], 6u, "dyncr_local_cfg_unchanged");

    /* Two independently queued forwarded packets keep their own CR. */
    mc_txq_init(t_dyn_txq);
    t_dyn_build_pkt(pkt1, f_hdr, 0u, 24, 0x30u);   /* margin 64 >= 60 -> CR5 */
    t_dyn_build_pkt(pkt2, f_hdr, 0u, -20, 0x40u);  /* margin 20 < 28 -> CR8 */
    u32 len1 = t_dyn_encoded_len(pkt1, raw);
    u32 len2 = t_dyn_encoded_len(pkt2, raw);
    CHECK_EQ(mc_txq_enqueue(t_dyn_txq, g_node, pkt1, NULL, 2000u, 0u,
                            MC_TXQ_FLAG_FWD | MC_TXQ_FLAG_CHECK_DUTY, NULL), 1u, "dyncr_two_enq1");
    CHECK_EQ(mc_txq_enqueue(t_dyn_txq, g_node, pkt2, NULL, 2000u, 0u,
                            MC_TXQ_FLAG_FWD | MC_TXQ_FLAG_CHECK_DUTY, NULL), 1u, "dyncr_two_enq2");
    CHECK_EQ(g_rptr_txq_len, 2u, "dyncr_two_qlen");
    t_dyn_duty_wait = 0u;
    t_dyn_last_air = 0u; mock_mod_writes = 0u; mock_tx_count = 0u; mock_set_rx_count = 0u;
    CHECK_EQ(mc_txq_poll(t_dyn_txq, g_node, 2000u, dummy_duty, &t_dyn_ops), 1u, "dyncr_two_poll1");
    CHECK_EQ(mock_tx_count, 1u, "dyncr_two_tx1");
    CHECK_EQ(t_dyn_cr_from_mod(mock_tx_mod), 1u, "dyncr_two_cr5_tx");
    CHECK_EQ(t_dyn_cr_from_mod(mock_last_mod), 2u, "dyncr_two_restore1");
    CHECK_EQ(t_dyn_in_rx(), 1u, "dyncr_two_rx1");
    CHECK_EQ(mock_mod_writes, 2u, "dyncr_two_modwrites1");
    CHECK_EQ(mock_set_rx_count, 1u, "dyncr_rx_once");
    CHECK_EQ(t_dyn_last_air, t_dyn_air(5u, len1), "dyncr_two_air1");
    CHECK_EQ(g_rptr_txq_len, 1u, "dyncr_two_qlen1");
    CHECK_EQ(g_node[NODE_OFF_RADIO + RCFG_OFF_CR], 6u, "dyncr_two_cfg_unchanged1");

    t_dyn_last_air = 0u; mock_mod_writes = 0u; mock_tx_count = 0u; mock_set_rx_count = 0u;
    CHECK_EQ(mc_txq_poll(t_dyn_txq, g_node, 2000u, dummy_duty, &t_dyn_ops), 1u, "dyncr_two_poll2");
    CHECK_EQ(mock_tx_count, 1u, "dyncr_two_tx2");
    CHECK_EQ(t_dyn_cr_from_mod(mock_tx_mod), 4u, "dyncr_two_cr8_tx");
    CHECK_EQ(t_dyn_cr_from_mod(mock_last_mod), 2u, "dyncr_two_restore2");
    CHECK_EQ(t_dyn_in_rx(), 1u, "dyncr_two_rx2");
    CHECK_EQ(mock_mod_writes, 2u, "dyncr_two_modwrites2");
    CHECK_EQ(t_dyn_last_air, t_dyn_air(8u, len2), "dyncr_two_air2");
    CHECK_EQ(g_rptr_txq_len, 0u, "dyncr_two_qlen2");
    CHECK_EQ(g_node[NODE_OFF_RADIO + RCFG_OFF_CR], 6u, "dyncr_two_cfg_unchanged2");
    t_pass("dyncr_two_queued_packets_and_local_cr");

    /* Resend uses the queued packet CR/airtime. */
    t_dyn_cli("set max.resend 1");
    mc_txq_init(t_dyn_txq);
    t_dyn_build_pkt(pkt2, d_hdr, 1u, -20, 0x50u);
    u32 dlen = t_dyn_encoded_len(pkt2, raw);
    CHECK_EQ(mc_txq_enqueue(t_dyn_txq, g_node, pkt2, NULL, 5000u, 0u,
                            MC_TXQ_FLAG_FWD | MC_TXQ_FLAG_CHECK_DUTY, NULL), 1u, "dyncr_rs_enq");
    CHECK_EQ(mc_txq_poll(t_dyn_txq, g_node, 5000u, dummy_duty, &t_dyn_ops), 1u, "dyncr_rs_tx0");
    CHECK_EQ(t_dyn_cr_from_mod(mock_tx_mod), 4u, "dyncr_rs_cr0");
    u32 win = mc_txq_resend_window_ms(t_dyn_air(8u, dlen), 1u);
    CHECK_EQ(mc_txq_poll(t_dyn_txq, g_node, 5000u + win - 1u, dummy_duty, &t_dyn_ops), 0u, "dyncr_rs_held");
    CHECK_EQ(mc_txq_poll(t_dyn_txq, g_node, 5000u + win, dummy_duty, &t_dyn_ops), 1u, "dyncr_rs_tx1");
    CHECK_EQ(t_dyn_cr_from_mod(mock_tx_mod), 4u, "dyncr_rs_cr1");
    CHECK_EQ(t_dyn_cr_from_mod(mock_last_mod), 2u, "dyncr_rs_restore");
    CHECK_EQ(g_rptr_txq_len, 0u, "dyncr_rs_done");

    /* CAD busy and duty skips never touch modulation or TX. */
    t_dyn_cli("set cad on");
    mc_txq_init(t_dyn_txq);
    t_dyn_build_pkt(pkt1, f_hdr, 0u, -20, 0x60u);
    CHECK_EQ(mc_txq_enqueue(t_dyn_txq, g_node, pkt1, NULL, 3000u, 0u,
                            MC_TXQ_FLAG_FWD | MC_TXQ_FLAG_CHECK_CAD, NULL), 1u, "dyncr_cad_enq");
    t_dyn_cad_busy = 1u; t_dyn_cad_calls = 0u;
    mock_mod_writes = 0u; mock_tx_count = 0u;
    CHECK_EQ(mc_txq_poll(t_dyn_txq, g_node, 3000u, NULL, &t_dyn_ops), 0u, "dyncr_cad_skip");
    CHECK_EQ(t_dyn_cad_calls, 1u, "dyncr_cad_called");
    CHECK_EQ(mock_mod_writes, 0u, "dyncr_cad_no_mod");
    CHECK_EQ(mock_tx_count, 0u, "dyncr_cad_no_tx");
    CHECK_EQ(t_dyn_cr_from_mod(mock_last_mod), 2u, "dyncr_cad_base_kept");
    CHECK_EQ(g_rptr_txq_len, 1u, "dyncr_cad_queued");

    t_dyn_cli("set cad off");
    mc_txq_init(t_dyn_txq);
    t_dyn_build_pkt(pkt1, f_hdr, 0u, -20, 0x70u);
    CHECK_EQ(mc_txq_enqueue(t_dyn_txq, g_node, pkt1, NULL, 3000u, 0u,
                            MC_TXQ_FLAG_FWD | MC_TXQ_FLAG_CHECK_DUTY, NULL), 1u, "dyncr_duty_enq");
    t_dyn_duty_wait = 500u;
    mock_mod_writes = 0u; mock_tx_count = 0u;
    CHECK_EQ(mc_txq_poll(t_dyn_txq, g_node, 3000u, dummy_duty, &t_dyn_ops), 0u, "dyncr_duty_skip");
    CHECK_EQ(mock_mod_writes, 0u, "dyncr_duty_no_mod");
    CHECK_EQ(mock_tx_count, 0u, "dyncr_duty_no_tx");
    CHECK_EQ(t_dyn_cr_from_mod(mock_last_mod), 2u, "dyncr_duty_base_kept");
    t_dyn_duty_wait = 0u;
    t_pass("dyncr_skip_busy_duty_no_mod_change");

    /* Queued TX error restores base profile/RX and drops the item. */
    mc_txq_init(t_dyn_txq);
    t_dyn_build_pkt(pkt1, f_hdr, 0u, -20, 0x80u);
    CHECK_EQ(mc_txq_enqueue(t_dyn_txq, g_node, pkt1, NULL, 7000u, 0u,
                            MC_TXQ_FLAG_FWD | MC_TXQ_FLAG_CHECK_DUTY, NULL), 1u, "dyncr_err_enq");
    t_dyn_tx_fail = 1u;
    mock_mod_writes = 0u; mock_tx_count = 0u; mock_set_rx_count = 0u;
    CHECK_EQ(mc_txq_poll(t_dyn_txq, g_node, 7000u, dummy_duty, &t_dyn_ops), 0u, "dyncr_err_poll");
    CHECK_EQ(mock_tx_count, 1u, "dyncr_err_tx_attempted");
    CHECK_EQ(mock_mod_writes, 2u, "dyncr_err_mod_apply_restore");
    CHECK_EQ(t_dyn_cr_from_mod(mock_last_mod), 2u, "dyncr_err_base_restored");
    CHECK_EQ(t_dyn_in_rx(), 1u, "dyncr_err_rx_restored");
    CHECK(mock_set_rx_count >= 1u, "dyncr_err_set_rx");
    CHECK_EQ(g_rptr_txq_len, 0u, "dyncr_err_dropped");
    CHECK_EQ(g_node[NODE_OFF_RADIO + RCFG_OFF_CR], 6u, "dyncr_err_cfg_unchanged");
    t_dyn_tx_fail = 0u;
    t_pass("dyncr_error_restores_base_profile_and_rx");

    mc_txq_set_tx_cr_cb(0);
    mc_txq_set_rx_busy_cb(0);
    mc_cli_prefs_reset();
}

void test_rx_delay(void);

int test_main(void) {
    test_rx_delay();
    u8 raw[256], raw2[256], hash8[8], out[256];

    /* 1. Packet parse & encode FLOOD */
    const u8 wire_flood[] = {
        (MC_PT_TXT_MSG << 2) | MC_ROUTE_FLOOD, /* header = 0x09 */
        0x02,                                   /* 2 hops x 1B */
        0xAA, 0xBB,
        'H','e','l','l','o'
    };
    CHECK_EQ(mc_packet_parse(wire_flood, sizeof(wire_flood), g_pkt), 1, "pkt_parse_flood");
    CHECK_EQ(g_pkt[PKT_OFF_HEADER], 0x09, "pkt_hdr");
    CHECK_EQ(g_pkt[PKT_OFF_PATH_LEN], 0x02, "pkt_pathlen");
    CHECK_EQ(rd_le16(g_pkt + PKT_OFF_PAYLOAD_LEN), 5, "pkt_paylen");
    CHECK_MEM(g_pkt + PKT_OFF_PAYLOAD, "Hello", 5, "pkt_payload");
    i32 enc_len = mc_packet_encode(g_pkt, raw);
    CHECK_EQ(enc_len, (i32)sizeof(wire_flood), "pkt_encode_flood_len");
    CHECK_MEM(raw, wire_flood, sizeof(wire_flood), "pkt_encode_flood_bytes");
    t_pass("packet_parse_encode_flood");

    /* 2. Packet transport codes + 2B hop mode */
    const u8 wire_tc[] = {
        (MC_PT_GRP_TXT << 2) | MC_ROUTE_TRANSPORT_FLOOD, /* 0x14 */
        0x34, 0x12, 0x78, 0x56,                           /* tc0=0x1234, tc1=0x5678 */
        0x41,                                             /* hash_size=2 (bit6), count=1 => 2B path */
        0xDE, 0xAD,
        0x11, 0x22, 0x33
    };
    CHECK_EQ(mc_packet_parse(wire_tc, sizeof(wire_tc), g_pkt), 1, "pkt_parse_tc");
    CHECK_EQ(rd_le16(g_pkt + PKT_OFF_TC0), 0x1234, "pkt_tc0");
    CHECK_EQ(rd_le16(g_pkt + PKT_OFF_TC1), 0x5678, "pkt_tc1");
    CHECK_EQ(rd_le16(g_pkt + PKT_OFF_PAYLOAD_LEN), 3, "pkt_tc_paylen");
    CHECK_EQ(mc_packet_encode(g_pkt, raw), (i32)sizeof(wire_tc), "pkt_encode_tc");
    CHECK_MEM(raw, wire_tc, sizeof(wire_tc), "pkt_encode_tc_bytes");
    t_pass("packet_transport_codes_2b_hop");

    /* 3. Packet reject invalid version & hash_size==4 (0xC0) & truncated */
    const u8 bad_ver[]  = { 0x41, 0x00, 0xAA }; /* ver=1 */
    const u8 bad_hs4[]  = { 0x09, 0xC1, 1,2,3,4, 0xAA }; /* hash_size=4 */
    const u8 bad_trunc[]= { 0x09, 0x05, 1, 2 }; /* path claims 5B, only 2B left */
    CHECK_EQ(mc_packet_parse(bad_ver, sizeof(bad_ver), g_pkt), 0, "pkt_reject_ver");
    CHECK_EQ(mc_packet_parse(bad_hs4, sizeof(bad_hs4), g_pkt), 0, "pkt_reject_hs4");
    CHECK_EQ(mc_packet_parse(bad_trunc, sizeof(bad_trunc), g_pkt), 0, "pkt_reject_trunc");
    t_pass("packet_reject_invalid");

    /* 4. Packet hash (normal TXT_MSG + TRACE golden vectors from tools/vectors.json) */
    const u8 w_txt[] = { (MC_PT_TXT_MSG << 2) | MC_ROUTE_FLOOD, 0x00, 'h','e','l','l','o',' ','w','o','r','l','d' };
    CHECK_EQ(mc_packet_parse(w_txt, sizeof(w_txt), g_pkt), 1, "hash_txt_parse");
    mc_packet_hash(g_pkt, hash8);
    CHECK_MEM(hash8, V_TXT_HASH8, 8, "hash_txt_golden");

    const u8 w_trc[] = { (MC_PT_TRACE << 2) | MC_ROUTE_DIRECT, 0x03, 0x01, 0x02, 0x03, 'h','e','l','l','o',' ','w','o','r','l','d' };
    CHECK_EQ(mc_packet_parse(w_trc, sizeof(w_trc), g_pkt), 1, "hash_trace_parse");
    mc_packet_hash(g_pkt, hash8);
    CHECK_MEM(hash8, V_TRACE_HASH8, 8, "hash_trace_golden");
    t_pass("packet_hash_normal_and_trace");

    /* 5. SeenTable ring dedup & wrap */
    memset(g_seen, 0, sizeof(g_seen));
    u8 h0[8] = { 1,2,3,4,5,6,7,8 };
    CHECK_EQ(mc_seen_check_add(g_seen, h0), 0, "seen_first_new");
    CHECK_EQ(mc_seen_check_add(g_seen, h0), 1, "seen_second_dup");
    for (u32 i = 1; i <= SEEN_CAPACITY; i++) {
        u8 hx[8] = { (u8)i, (u8)(i >> 8), 0x55, 0xAA, 0, 0, 0, 1 };
        CHECK_EQ(mc_seen_check_add(g_seen, hx), 0, "seen_fill_ring");
    }
    /* After SEEN_CAPACITY new entries, h0 was evicted */
    CHECK_EQ(mc_seen_check_add(g_seen, h0), 0, "seen_evicted_after_wrap");
    t_pass("seen_table_dedup_and_wrap");

    /* 6. Advert encode UTF-8 safe truncation + signed build & verify + tamper reject */
    u32 alen = mc_advert_encode_data(MC_ADV_TYPE_CHAT, 54987650, 73368800, 1,
                                     (const u8 *)"ПриветМир1234567890ПриветМир", 36, out);
    CHECK(alen > 9 && alen <= 32, "adv_utf8_len_le_32");
    CHECK_EQ(out[0], MC_ADV_TYPE_CHAT | MC_ADV_LATLON_MASK | MC_ADV_NAME_MASK, "adv_flags");

    init_test_node(MC_ADV_TYPE_REPEATER);
    CHECK_EQ(mc_advert_build_packet(g_node, g_pkt), 1, "adv_build");
    CHECK_EQ(mc_advert_verify_packet(g_pkt), 1, "adv_verify_ok");
    g_pkt[PKT_OFF_PAYLOAD + 40] ^= 0x01;
    CHECK_EQ(mc_advert_verify_packet(g_pkt), 0, "adv_verify_tamper_reject");
    t_pass("advert_encode_build_verify");

    /* 7. Radio airtime math (869.618 MHz, BW 62.5kHz, SF8, CR5, preamble 32, 32B pkt) */
    u32 at = mc_radio_airtime_ms(g_node + NODE_OFF_RADIO, 32);
    CHECK(at >= 200 && at <= 450, "airtime_sf8_bw62k5_range");
    t_pass("radio_airtime_math");

    /* 8. Mesh routing: FLOOD forward, duplicate drop, loop reject, DIRECT match/strip, TRACE */
    init_test_node(MC_ADV_TYPE_REPEATER);
    u8 own_h = g_node[NODE_OFF_PUB_KEY];
    u8 other_h = (u8)(own_h ^ 0x55);

    const u8 wf[] = { (MC_PT_TXT_MSG << 2) | MC_ROUTE_FLOOD, 0x01, other_h, 0x11, 0x22, 0x33 };
    CHECK_EQ(mc_packet_parse(wf, sizeof(wf), g_pkt), 1, "rt_flood_parse");
    CHECK_EQ(mc_mesh_route_rx(g_node, g_pkt), ROUTE_FORWARD_FLOOD, "rt_flood_fwd");
    CHECK_EQ(g_pkt[PKT_OFF_PATH_LEN], 0x02, "rt_flood_appended_hop");
    CHECK_EQ(g_pkt[PKT_OFF_PATH + 1], own_h, "rt_flood_own_hash");

    /* Same packet again -> duplicate drop */
    CHECK_EQ(mc_packet_parse(wf, sizeof(wf), g_pkt2), 1, "rt_dup_parse");
    CHECK_EQ(mc_mesh_route_rx(g_node, g_pkt2), ROUTE_DROP, "rt_dup_drop");

    /* DIRECT with own hash as first hop -> strip hop & forward */
    const u8 wd[] = { (MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT, 0x02, own_h, other_h, 0x44, 0x55, 0x66 };
    CHECK_EQ(mc_packet_parse(wd, sizeof(wd), g_pkt), 1, "rt_direct_parse");
    CHECK_EQ(mc_mesh_route_rx(g_node, g_pkt), ROUTE_FORWARD_DIRECT, "rt_direct_fwd");
    CHECK_EQ(g_pkt[PKT_OFF_PATH_LEN], 0x01, "rt_direct_stripped");
    CHECK_EQ(g_pkt[PKT_OFF_PATH], other_h, "rt_direct_next_hop");

    /* DIRECT with 0 hops remaining -> deliver locally */
    const u8 wl[] = { (MC_PT_TXT_MSG << 2) | MC_ROUTE_DIRECT, 0x00, 0x77, 0x88, 0x99 };
    CHECK_EQ(mc_packet_parse(wl, sizeof(wl), g_pkt), 1, "rt_local_parse");
    CHECK_EQ(mc_mesh_route_rx(g_node, g_pkt), ROUTE_LOCAL, "rt_local_deliver");
    t_pass("mesh_routing_flood_direct_dedup");

    /* 9. Repeater CLI commands */
    init_test_node(MC_ADV_TYPE_REPEATER);
    u32 rlen = mc_repeater_cli(g_node, (const u8 *)"ver", 3, out, sizeof(out));
    CHECK(rlen > 0 && t_strfind((const char *)out, rlen, "ommesh-fw 1") >= 0, "cli_ver");

    rlen = mc_repeater_cli(g_node, (const u8 *)"set name NewRepeater", 20, out, sizeof(out));
    CHECK(rlen > 0, "cli_set_name");
    rlen = mc_repeater_cli(g_node, (const u8 *)"get name", 8, out, sizeof(out));
    CHECK(t_strfind((const char *)out, rlen, "NewRepeater") >= 0, "cli_get_name");

    rlen = mc_repeater_cli(g_node, (const u8 *)"set tx 14", 9, out, sizeof(out));
    CHECK(rlen > 0, "cli_set_tx");
    CHECK_EQ((u8)g_node[NODE_OFF_RADIO + RCFG_OFF_TX_POWER], 14, "cli_tx_updated");
    t_pass("repeater_cli_commands");

    /* 10. Companion v14 binary frames */
    init_test_node(MC_ADV_TYPE_CHAT);
    /* Frame: '<' len_lo len_hi CMD_DEVICE_QUERY (0x16) */
    const u8 f_dq[] = { '<', 0x02, 0x00, CMD_DEVICE_QUERY, 0x03 };
    rlen = mc_companion_handle_frame(g_node, f_dq, sizeof(f_dq), out, sizeof(out));
    CHECK(rlen >= 5 && out[0] == '>' && out[3] == RESP_CODE_DEVICE_INFO, "comp_device_query");

    /* CMD_APP_START -> RESP_CODE_SELF_INFO */
    const u8 f_as[] = { '<', 0x08, 0x00, CMD_APP_START, 0x01, 0,0,0,0,0,0 };
    rlen = mc_companion_handle_frame(g_node, f_as, sizeof(f_as), out, sizeof(out));
    CHECK(rlen >= 38 && out[0] == '>' && out[3] == RESP_CODE_SELF_INFO, "comp_app_start");
    CHECK_MEM(out + 7, g_node + NODE_OFF_PUB_KEY, 32, "comp_self_info_pub");

    /* The phone and the signed advert must use the same per-node setting. */
    u8 other[] = { '<', 4u, 0u, CMD_SET_OTHER_PARAMS, 0u, 0u, ADVERT_LOC_SHARE };
    wr_le32(g_node + NODE_OFF_LAT, 12345678u);
    wr_le32(g_node + NODE_OFF_LON, 23456789u);
    CHECK_EQ(mc_advert_build_packet(g_node, g_pkt), 1u, "comp_default_advert_valid");
    CHECK_EQ(g_pkt[PKT_OFF_PAYLOAD + 100u] & MC_ADV_LATLON_MASK, 0u, "comp_default_no_loc");
    mc_companion_handle_frame(g_node, other, sizeof(other), out, sizeof(out));
    CHECK_EQ(out[3], RESP_CODE_OK, "comp_set_loc_share");
    mc_companion_handle_frame(g_node, f_as, sizeof(f_as), out, sizeof(out));
    CHECK_EQ(out[48], ADVERT_LOC_SHARE, "comp_self_info_loc_share");
    CHECK_EQ(mc_advert_build_packet(g_node, g_pkt), 1u, "comp_share_advert_valid");
    CHECK(g_pkt[PKT_OFF_PAYLOAD + 100u] & MC_ADV_LATLON_MASK, "comp_share_loc_present");
    other[6] = ADVERT_LOC_NONE;
    mc_companion_handle_frame(g_node, other, sizeof(other), out, sizeof(out));
    CHECK_EQ(out[3], RESP_CODE_OK, "comp_set_loc_none");
    mc_companion_handle_frame(g_node, f_as, sizeof(f_as), out, sizeof(out));
    CHECK_EQ(out[48], ADVERT_LOC_NONE, "comp_self_info_loc_none");
    CHECK_EQ(mc_advert_build_packet(g_node, g_pkt), 1u, "comp_opt_out_advert_valid");
    CHECK_EQ(g_pkt[PKT_OFF_PAYLOAD + 100u] & MC_ADV_LATLON_MASK, 0u, "comp_opt_out_no_loc");
    CHECK_EQ(mc_advert_verify_packet(g_pkt), 1u, "comp_opt_out_signature_valid");
    other[6] = 3u;
    mc_companion_handle_frame(g_node, other, sizeof(other), out, sizeof(out));
    CHECK_EQ(out[3], RESP_CODE_ERR, "comp_bad_loc_rejected");
    CHECK_EQ(g_node[NODE_OFF_ADVERT_LOC_POLICY], ADVERT_LOC_NONE, "comp_bad_loc_keeps_opt_out");

    /* CMD_SET_DEVICE_TIME + CMD_GET_DEVICE_TIME */
    u8 f_st[] = { '<', 0x05, 0x00, CMD_SET_DEVICE_TIME, 0,0,0,0 };
    wr_le32(f_st + 4, 1735000000u);
    rlen = mc_companion_handle_frame(g_node, f_st, sizeof(f_st), out, sizeof(out));
    CHECK(rlen >= 4 && out[3] == RESP_CODE_OK, "comp_set_time");

    const u8 f_gt[] = { '<', 0x01, 0x00, CMD_GET_DEVICE_TIME };
    rlen = mc_companion_handle_frame(g_node, f_gt, sizeof(f_gt), out, sizeof(out));
    CHECK(rlen >= 8 && out[3] == RESP_CODE_CURR_TIME, "comp_get_time");
    CHECK_EQ(rd_le32(out + 4), 1735000000u, "comp_time_val");
    t_pass("companion_v14_binary_frames");

    /* 11. Radio Driver (SX1262 on ARM/Xtensa, LR2021 on RV32) via Mock HAL */
#if defined(ARCH_RV32)
    mock_hal_reset();
    mock_inst_raw = 111u; mock_inst_reads = 0u;
    CHECK_EQ(lr2021_idle_rssi(0u), 0, "lr2021_nf_before_init");
    CHECK_EQ(mock_cmd_count, 0u, "lr2021_nf_before_init_no_spi");
    g_node[NODE_OFF_RADIO + RCFG_OFF_FLAGS] = 0x01u; /* XTAL mode (no TCXO) */
    CHECK_EQ(lr2021_init(g_node + NODE_OFF_RADIO), 0, "lr2021_init");
    CHECK(mock_reset_count >= 1, "lr2021_reset_called");
    CHECK_EQ(mock_cal_seen, 3, "lr2021_cal_and_fe");
    CHECK_EQ(mock_xosc_trim[3], 1, "lr2021_xosc_trim_sent");
    CHECK_EQ(mock_xosc_trim[0], 0x02, "lr2021_xosc_trim_xta");
    CHECK_EQ(mock_xosc_trim[1], 0x02, "lr2021_xosc_trim_xtb");
    CHECK_EQ(mock_last_sync, 0x12, "lr2021_syncword");
    mock_irq_flags = (1u << 5); mock_inst_raw = 111u; mock_inst_reads = 0u;
    CHECK_EQ(lr2021_idle_rssi(1u), 0, "lr2021_nf_preamble");
    mock_irq_flags = (1u << 18);
    CHECK_EQ(lr2021_idle_rssi(2u), 0, "lr2021_nf_rx_done");
    CHECK_EQ(mock_inst_reads, 0u, "lr2021_nf_busy_no_rssi_read");
    mock_irq_flags = 0u;
    CHECK_EQ(lr2021_idle_rssi(3u), -111, "lr2021_nf_units");
    mock_inst_raw = 0xffu;
    CHECK_EQ(lr2021_idle_rssi(4u), 0, "lr2021_nf_invalid_ff");
    mock_inst_raw = 0u;
    CHECK_EQ(lr2021_idle_rssi(5u), 0, "lr2021_nf_invalid_zero");


    const u8 tx_msg[] = { 0x09, 0x00, 'L', 'R', '2', '0', '2', '1' };
    CHECK_EQ(lr2021_tx(tx_msg, sizeof(tx_msg)), 0, "lr2021_tx");
    CHECK_EQ(mock_tx_len, sizeof(tx_msg), "lr2021_tx_len");
    CHECK_MEM(mock_tx_fifo, tx_msg, sizeof(tx_msg), "lr2021_tx_bytes");

    /* The deadline uses elapsed time, including slow IRQ reads and timer wrap. */
    u32 tx_air = mc_radio_airtime_ms(g_node + NODE_OFF_RADIO, sizeof(tx_msg));
    u32 tx_budget = tx_air + (tx_air >> 1) + 200u;
    mock_millis = 0xfffffff0u;
    u32 tx_start = mock_millis;
    mock_tx_irq = 0u;         /* no completion IRQ */
    mock_irq_read_ms = 9u;   /* time spent reading status, besides delay_ms(1) */
    CHECK_EQ(lr2021_tx(tx_msg, sizeof(tx_msg)), 4u, "lr2021_tx_no_done");
    u32 elapsed = mock_millis - tx_start;
    CHECK(elapsed >= tx_budget && elapsed < tx_budget + 11u, "lr2021_tx_elapsed_deadline");
    mock_tx_irq = 1u << 19;
    mock_irq_read_ms = 0u;

    /* Regression: fast 160 MHz DIO11 tight-spin (>300k polls in <guard_ms) must NOT abort long TX! */
    {
        u8 long_msg[182];
        memset(long_msg, 0x5Au, sizeof(long_msg));
        mock_millis = 1000u;
        mock_tx_irq = 0u;
        mock_irq_flags = 0u;
        s_lr_spin_mode = 1u;
        s_lr_spin_polls = 0u;
        s_lr_spin_sub = 0u;
        CHECK_EQ(lr2021_tx(long_msg, sizeof(long_msg)), 0u, "lr2021_tx_long_spin_ok");
        CHECK(s_lr_spin_polls >= 350000u, "lr2021_tx_exceeded_300k_polls");
        s_lr_spin_mode = 0u;
        mock_tx_irq = 1u << 19;
    }

    mock_hal_inject_rx(tx_msg, sizeof(tx_msg), 24, 90, (1u << 18) | (1u << 6)); /* RX_DONE | HEADER_VALID */
    i8 rx_snr = 0; u8 rx_rssi = 0;
    CHECK_EQ(lr2021_poll_rx(raw2, sizeof(raw2), &rx_snr, &rx_rssi), (i32)sizeof(tx_msg), "lr2021_rx");
    CHECK_MEM(raw2, tx_msg, sizeof(tx_msg), "lr2021_rx_bytes");
    CHECK_EQ(rx_snr, 24, "lr2021_rx_snr");
    CHECK_EQ(rx_rssi, 90, "lr2021_rx_rssi");

    /* CRC error & RX_DONE+HDR_CRC_ERR return -1; spurious HDR_CRC_ERR alone does not abort RX */
    mock_hal_inject_rx(tx_msg, sizeof(tx_msg), 0, 100, (1u << 18) | (1u << 6) | (1u << 22));
    CHECK_EQ(lr2021_poll_rx(raw2, sizeof(raw2), 0, 0), -1, "lr2021_rx_crc_err");
    mock_hal_inject_rx(tx_msg, sizeof(tx_msg), 0, 100, (1u << 18) | (1u << 9));
    CHECK_EQ(lr2021_poll_rx(raw2, sizeof(raw2), 0, 0), -1, "lr2021_rx_hdr_err");
    mock_hal_inject_rx(tx_msg, sizeof(tx_msg), 0, 100, (1u << 9));
    CHECK_EQ(lr2021_poll_rx(raw2, sizeof(raw2), 0, 0), 0, "lr2021_rx_spurious_hdr_err_ignored");

    /* v1.19 (#3739): LoRa explicit header without CRC (has_crc=0) returns -1 */
    mock_rx_has_crc = 0;
    mock_hal_inject_rx(tx_msg, sizeof(tx_msg), 24, 90, (1u << 18) | (1u << 6));
    CHECK_EQ(lr2021_poll_rx(raw2, sizeof(raw2), 0, 0), -1, "lr2021_rx_no_crc_drop");
    mock_rx_has_crc = 1;

    mock_hal_set_cad_irq(1u << 20); /* LR_IRQ_CAD_DONE */
    CHECK_EQ(lr2021_cad(), 0, "lr2021_cad_clear");
    mock_hal_set_cad_irq((1u << 20) | (1u << 7)); /* CAD_DONE | CAD_DETECTED */
    CHECK_EQ(lr2021_cad(), 1, "lr2021_cad_busy");

    /* Regressions: LR2021 SPI BUSY post-wait, PA/TX_PARAMS verify+retry, READ_RX_FIFO stat1 & sleep */
    /* 1. READ_RX_FIFO bad stat1 (CMD_FAIL=0x01) must reject corrupted frame */
    mock_rx_fifo_stat1 = 0x01u;
    mock_hal_inject_rx(tx_msg, sizeof(tx_msg), 24, 90, (1u << 18) | (1u << 6));
    CHECK_EQ(lr2021_poll_rx(raw2, sizeof(raw2), 0, 0), -1, "lr2021_rx_fifo_bad_stat1_drop");
    mock_rx_fifo_stat1 = 0x04u;

    /* 2. SET_TX_PARAMS CMD_FAIL on attempt 1 triggers PA+TX retry and succeeds on attempt 2 */
    mock_hal_reset();
    mock_busy_post_polls = 3u;
    mock_stat1_fail_op = 1u;
    mock_stat1_fail_left = 1u;
    u32 ms_before = mock_millis;
    CHECK_EQ(lr2021_init(g_node + NODE_OFF_RADIO), 0u, "lr2021_init_txp_stat1_retry_ok");
    CHECK_EQ(mock_pa_writes, 2u, "lr2021_init_txp_retry_pa_cnt");
    CHECK_EQ(mock_txp_writes, 2u, "lr2021_init_txp_retry_txp_cnt");
    CHECK(mock_busy_waited_total >= 30u, "lr2021_post_xfer_busy_polled");
    /* 315 ms = 10ms reset + 300ms boot + 5ms cal; 3-poll BUSY pulses must not burn hal_delay_ms(1) */
    CHECK_EQ(mock_millis - ms_before, 315u, "lr2021_fast_busy_no_ms_sleep");

    /* 3. CHIP_BUSY_ERR (0x0100) reported by GET_ERRORS after SET_TX_PARAMS triggers retry */
    mock_hal_reset();
    mock_err_word = 0x0100u; /* CHIP_BUSY_ERR (ignored by calib check mask 0xFCF8, caught by PA check) */
    mock_err_left = 3u;      /* 2 earlier init GET_ERRORS + 1st PA verify -> 2nd PA verify clean */
    CHECK_EQ(lr2021_init(g_node + NODE_OFF_RADIO), 0u, "lr2021_init_chip_busy_err_retry_ok");
    CHECK_EQ(mock_txp_writes, 2u, "lr2021_init_chip_busy_err_txp_cnt");

    /* 4. Persistent GET_ERRORS across all 3 PA attempts fails init (never boots silently at -17.5 dB) */
    mock_hal_reset();
    mock_err_word = 0x0100u;
    mock_err_left = 10u;
    CHECK_EQ(lr2021_init(g_node + NODE_OFF_RADIO), 6u, "lr2021_init_pa_persistent_err_fails");
    CHECK_EQ(mock_txp_writes, 3u, "lr2021_init_pa_3_attempts");

    /* 5. lr2021_sleep() does not wait on BUSY after SET_SLEEP (BUSY stays high in cold sleep) */
    mock_hal_reset();
    CHECK_EQ(lr2021_init(g_node + NODE_OFF_RADIO), 0u, "lr2021_reinit_before_sleep");
    u32 sleep_ms0 = mock_millis;
    CHECK_EQ(lr2021_sleep(), 0u, "lr2021_sleep_busy_high_ok");
    CHECK_EQ(mock_millis - sleep_ms0, 0u, "lr2021_sleep_no_busy_timeout");

    t_pass("radio_lr2021_mock_init_tx_rx_cad");
#else
    mock_hal_reset_state();
    mock_inst_raw = 223u; mock_inst_reads = 0u;
    CHECK_EQ(sx1262_idle_rssi(0u), 0, "sx1262_nf_before_init");
    CHECK_EQ(mock_cmd_count, 0u, "sx1262_nf_before_init_no_spi");
    CHECK_EQ(sx1262_init(g_node + NODE_OFF_RADIO), 0, "sx1262_init");
    CHECK(mock_reset_count >= 1, "sx1262_reset_called");
    CHECK_EQ(mock_reg_rxgain, 0x96, "sx1262_rx_boost");
    CHECK_EQ(mock_reg_ocp, 0x38, "sx1262_ocp");
    CHECK_EQ(mock_reg_sw[0], 0x14, "sx1262_sw_hi");
    CHECK_EQ(mock_reg_sw[1], 0x24, "sx1262_sw_lo");
    mock_next_irq = SX1262_IRQ_PREAMBLE_DETECTED; mock_inst_raw = 223u; mock_inst_reads = 0u;
    CHECK_EQ(sx1262_idle_rssi(1u), 0, "sx1262_nf_preamble");
    mock_next_irq = SX1262_IRQ_RX_DONE;
    CHECK_EQ(sx1262_idle_rssi(2u), 0, "sx1262_nf_rx_done");
    CHECK_EQ(mock_inst_reads, 0u, "sx1262_nf_busy_no_rssi_read");
    mock_next_irq = 0u;
    CHECK_EQ(sx1262_idle_rssi(3u), -111, "sx1262_nf_units");
    mock_inst_raw = 0xffu;
    CHECK_EQ(sx1262_idle_rssi(4u), 0, "sx1262_nf_invalid_ff");
    mock_inst_raw = 0u;
    CHECK_EQ(sx1262_idle_rssi(5u), 0, "sx1262_nf_invalid_zero");


    const u8 tx_msg[] = { 0x09, 0x00, 'S', 'X', '1', '2', '6', '2' };
    mock_next_irq = SX1262_IRQ_TX_DONE;
    CHECK_EQ(sx1262_tx(tx_msg, sizeof(tx_msg)), 0, "sx1262_tx");
    CHECK_EQ(mock_tx_len, sizeof(tx_msg), "sx1262_tx_len");
    CHECK_MEM(mock_tx_buf, tx_msg, sizeof(tx_msg), "sx1262_tx_bytes");

    CHECK_EQ(sx1262_set_rx(), 0, "sx1262_set_rx");
    memcpy(mock_rx_buf, tx_msg, sizeof(tx_msg));
    mock_rx_len = sizeof(tx_msg);
    mock_pkt_rssi = 180; /* -90 dBm */
    mock_pkt_snr = 40;   /* +10 dB */
    mock_next_irq = SX1262_IRQ_RX_DONE;
    i8 rx_snr = 0; u8 rx_rssi = 0;
    CHECK_EQ(sx1262_poll_rx(raw2, sizeof(raw2), &rx_snr, &rx_rssi), (i32)sizeof(tx_msg), "sx1262_rx");
    CHECK_MEM(raw2, tx_msg, sizeof(tx_msg), "sx1262_rx_bytes");

    /* Stray HEADER_ERR alone clears silently (returns 0); HEADER_ERR with RX_DONE
     * rejects only when HEADER_VALID is absent; stale HEADER_ERR with HEADER_VALID|RX_DONE
     * still delivers the valid packet (RadioLib SX126x.cpp:552). */
    mock_next_irq = SX1262_IRQ_HEADER_ERR;
    CHECK_EQ(sx1262_poll_rx(raw2, sizeof(raw2), 0, 0), 0, "sx1262_rx_hdr_err_stray");
    mock_next_irq = SX1262_IRQ_RX_DONE | SX1262_IRQ_HEADER_ERR;
    CHECK_EQ(sx1262_poll_rx(raw2, sizeof(raw2), 0, 0), -1, "sx1262_rx_hdr_err_no_valid");
    mock_next_irq = SX1262_IRQ_RX_DONE | SX1262_IRQ_HEADER_ERR | SX1262_IRQ_HEADER_VALID;
    CHECK_EQ(sx1262_poll_rx(raw2, sizeof(raw2), 0, 0), (i32)sizeof(tx_msg), "sx1262_rx_stale_hdr_err_ok");
    mock_next_irq = SX1262_IRQ_RX_DONE | SX1262_IRQ_CRC_ERR;
    CHECK_EQ(sx1262_poll_rx(raw2, sizeof(raw2), 0, 0), -1, "sx1262_rx_crc_err");

    /* v1.19 (#3739): LoRa explicit header without CRC (reg 0x076B bit 4 == 0) returns -1 */
    mock_reg_rx_crc = 0x00;
    mock_next_irq = SX1262_IRQ_RX_DONE;
    CHECK_EQ(sx1262_poll_rx(raw2, sizeof(raw2), 0, 0), -1, "sx1262_rx_no_crc_drop");
    mock_reg_rx_crc = 0x10;

    mock_next_irq = SX1262_IRQ_CAD_DONE;
    CHECK_EQ(sx1262_cad(), 0, "sx1262_cad_clear");
    mock_next_irq = SX1262_IRQ_CAD_DONE | SX1262_IRQ_CAD_DETECTED;
    CHECK_EQ(sx1262_cad(), 1, "sx1262_cad_busy");

    /* 1. TX-power-only re-init updates PA/TX params (RadioLib 7.7.1 paOptimizedTable) without reset */
    {
        u8 rp_tx[RCFG_STRUCT_SIZE];
        memcpy(rp_tx, g_node + NODE_OFF_RADIO, RCFG_STRUCT_SIZE);
        u32 rst0 = mock_reset_count;
        u32 txp0 = mock_txp_writes;
        u32 rx0  = mock_set_rx_count;
        rp_tx[RCFG_OFF_TX_POWER] = (u8)18;
        CHECK_EQ(sx1262_init(rp_tx), 0u, "sx1262_txp_fast_ok");
        CHECK_EQ(mock_reset_count, rst0, "sx1262_txp_fast_no_reset");
        CHECK_EQ(mock_txp_writes, txp0 + 1u, "sx1262_txp_fast_wrote_txp");
        /* paOptimizedTable[18+9=27] = {paDuty=2, hpMax=5, paVal=22} */
        CHECK_EQ(mock_last_pa[0], 2u, "sx1262_pa18_duty");
        CHECK_EQ(mock_last_pa[1], 5u, "sx1262_pa18_hpmax");
        CHECK_EQ(mock_last_pa[2], 0u, "sx1262_pa18_devsel");
        CHECK_EQ(mock_last_pa[3], 1u, "sx1262_pa18_lut");
        CHECK_EQ(mock_last_txp[0], 22u, "sx1262_txp_fast_val_18");
        CHECK_EQ(mock_set_rx_count, rx0 + 1u, "sx1262_txp_fast_rearmed_rx");

        /* Heltec V4 default 10 dBm -> paOptimizedTable[19] = {1, 2, 0, 1} + SetTxParams(22, 0x04) */
        rp_tx[RCFG_OFF_TX_POWER] = (u8)10;
        CHECK_EQ(sx1262_init(rp_tx), 0u, "sx1262_txp10_fast_ok");
        CHECK_EQ(mock_last_pa[0], 1u, "sx1262_pa10_duty");
        CHECK_EQ(mock_last_pa[1], 2u, "sx1262_pa10_hpmax");
        CHECK_EQ(mock_last_txp[0], 22u, "sx1262_txp10_val");
        CHECK_EQ(mock_last_txp[1], 0x04u, "sx1262_txp10_ramp");
        CHECK_EQ(mock_reg_ocp, 0x38u, "sx1262_txp10_ocp");

        /* Boundary entries: -9 dBm -> {2, 2, -5}, +22 dBm -> {4, 7, 22} */
        rp_tx[RCFG_OFF_TX_POWER] = (u8)(i8)-9;
        CHECK_EQ(sx1262_init(rp_tx), 0u, "sx1262_txp_neg9_ok");
        CHECK_EQ(mock_last_pa[0], 2u, "sx1262_pa_neg9_duty");
        CHECK_EQ(mock_last_pa[1], 2u, "sx1262_pa_neg9_hpmax");
        CHECK_EQ(mock_last_txp[0], (u8)(i8)-5, "sx1262_txp_neg9_val");

        rp_tx[RCFG_OFF_TX_POWER] = (u8)22;
        CHECK_EQ(sx1262_init(rp_tx), 0u, "sx1262_txp22_ok");
        CHECK_EQ(mock_last_pa[0], 4u, "sx1262_pa22_duty");
        CHECK_EQ(mock_last_pa[1], 7u, "sx1262_pa22_hpmax");
        CHECK_EQ(mock_last_txp[0], 22u, "sx1262_txp22_val");

        /* 2. If fast path observes STDBY_RC after SetRx, falls back to full reset + init */
        mock_status_byte = 0x20u; /* ChipMode=STDBY_RC */
        mock_status_left = 1u;
        rp_tx[RCFG_OFF_TX_POWER] = (u8)14;
        CHECK_EQ(sx1262_init(rp_tx), 0u, "sx1262_txp_fallback_ok");
        CHECK(mock_reset_count > rst0, "sx1262_txp_fallback_reset");
        /* paOptimizedTable[14+9=23] = {paDuty=1, hpMax=4, paVal=20} */
        CHECK_EQ(mock_last_pa[0], 1u, "sx1262_pa14_duty");
        CHECK_EQ(mock_last_pa[1], 4u, "sx1262_pa14_hpmax");
        CHECK_EQ(mock_last_txp[0], 20u, "sx1262_txp_fallback_val_14");

        /* 3. Persistent CMD_EXEC_FAIL, dead SPI (0x00/0xFF), and non-RX modes fail sx1262_init */
        mock_status_byte = 0x5Au; /* ChipMode=RX(5), CmdStatus=EXEC_FAIL(5) */
        mock_status_left = 0u;
        CHECK_EQ(sx1262_init(g_node + NODE_OFF_RADIO), 2u, "sx1262_init_cmd_err_fails");
        mock_status_byte = 0xFFu; /* Dead SPI (MISO stuck HIGH) */
        CHECK_EQ(sx1262_init(g_node + NODE_OFF_RADIO), 2u, "sx1262_init_spi_ff_fails");
        mock_status_byte = 0x42u; /* ChipMode=FS(4), not RX(5) */
        CHECK_EQ(sx1262_init(g_node + NODE_OFF_RADIO), 2u, "sx1262_init_fs_mode_fails");
        mock_status_byte = 0u;
        mock_status_force_zero = 1u; /* Dead SPI (MISO stuck LOW -> 0x00) */
        CHECK_EQ(sx1262_init(g_node + NODE_OFF_RADIO), 2u, "sx1262_init_spi_00_fails");
        mock_status_force_zero = 0u;
        CHECK_EQ(sx1262_init(g_node + NODE_OFF_RADIO), 0u, "sx1262_reinit_after_err");

        /* 4. sx1262_poll_rx self-heals dropped SetRx (LoRa intact) vs brownout/POR (GFSK) vs dead SPI */
        u32 rx1 = mock_set_rx_count;
        u32 rst1 = mock_reset_count;
        mock_next_irq = 0u;
        mock_pkt_type = 1u;       /* Still LoRa */
        mock_status_byte = 0x22u; /* ChipMode=STDBY_RC */
        mock_status_left = 1u;
        CHECK_EQ(sx1262_poll_rx(raw2, sizeof(raw2), 0, 0), 0, "sx1262_poll_stdby_ret0");
        CHECK_EQ(mock_set_rx_count, rx1 + 1u, "sx1262_poll_stdby_rearms_rx");
        CHECK_EQ(mock_reset_count, rst1, "sx1262_poll_stdby_no_reset");

        /* Brownout/POR reset: STDBY_RC + PacketType reset to 0x00 (GFSK) -> full re-init */
        mock_pkt_type = 0u;
        mock_status_byte = 0x22u;
        mock_status_left = 1u;
        CHECK_EQ(sx1262_poll_rx(raw2, sizeof(raw2), 0, 0), 0, "sx1262_poll_por_ret0");
        CHECK(mock_reset_count > rst1, "sx1262_poll_por_reinit");
        CHECK_EQ(mock_pkt_type, 1u, "sx1262_poll_por_restored_lora");

        /* Dead SPI (0xFF / 0xFFFF): returns -3 (NOT -1 CRC_ERR) and does not reset-spam */
        u32 rst2 = mock_reset_count;
        mock_status_byte = 0xFFu;
        mock_status_left = 0u;
        mock_next_irq = 0xFFFFu;
        CHECK_EQ(sx1262_poll_rx(raw2, sizeof(raw2), 0, 0), -3, "sx1262_poll_dead_spi_ff");
        CHECK(mock_reset_count > rst2, "sx1262_poll_dead_spi_tried_reinit");
        u32 rst3 = mock_reset_count;
        CHECK_EQ(sx1262_poll_rx(raw2, sizeof(raw2), 0, 0), -3, "sx1262_poll_dead_spi_no_spam_ret");
        CHECK_EQ(mock_reset_count, rst3, "sx1262_poll_dead_spi_no_reset_spam");
        mock_status_byte = 0u;
        mock_next_irq = 0u;
        CHECK_EQ(sx1262_init(g_node + NODE_OFF_RADIO), 0u, "sx1262_reinit_after_dead_spi");

        /* 5. [C2] 4-symbol CAD timeout covers >= 5*T_sym + 30ms across SF8..SF12 & narrow BW */
        u8 rp_cad[RCFG_STRUCT_SIZE];
        memcpy(rp_cad, g_node + NODE_OFF_RADIO, RCFG_STRUCT_SIZE);
        wr_le32(rp_cad + RCFG_OFF_BW_HZ, 62500u);  rp_cad[RCFG_OFF_SF] = 8u;
        CHECK_EQ(sx1262_cad_timeout_ms(rp_cad), 50u, "sx1262_cad_to_sf8_62k5");
        wr_le32(rp_cad + RCFG_OFF_BW_HZ, 125000u); rp_cad[RCFG_OFF_SF] = 11u;
        CHECK_EQ(sx1262_cad_timeout_ms(rp_cad), 111u, "sx1262_cad_to_sf11_125k");
        wr_le32(rp_cad + RCFG_OFF_BW_HZ, 125000u); rp_cad[RCFG_OFF_SF] = 12u;
        CHECK_EQ(sx1262_cad_timeout_ms(rp_cad), 193u, "sx1262_cad_to_sf12_125k");
        wr_le32(rp_cad + RCFG_OFF_BW_HZ, 62500u);  rp_cad[RCFG_OFF_SF] = 12u;
        CHECK_EQ(sx1262_cad_timeout_ms(rp_cad), 357u, "sx1262_cad_to_sf12_62k5");
        wr_le32(rp_cad + RCFG_OFF_BW_HZ, 7812u);   rp_cad[RCFG_OFF_SF] = 12u;
        CHECK_EQ(sx1262_cad_timeout_ms(rp_cad), 2651u, "sx1262_cad_to_sf12_7k8");

        /* 6. [B5] Errata 15.1 TxModulation (0x0889 bit 2): clear for BW=500kHz, set otherwise */
        u8 rp_bw[RCFG_STRUCT_SIZE];
        memcpy(rp_bw, g_node + NODE_OFF_RADIO, RCFG_STRUCT_SIZE);
        wr_le32(rp_bw + RCFG_OFF_BW_HZ, 500000u);
        CHECK_EQ(sx1262_init(rp_bw), 0u, "sx1262_init_bw500");
        CHECK_EQ(mock_reg_tx_mod, 0x09u, "sx1262_errata15_1_bw500_clr");
        mock_reg_tx_mod = 0x0Du; /* Force stale bit 2 before TX -> sx_tx_common clears it */
        mock_next_irq = SX1262_IRQ_TX_DONE;
        CHECK_EQ(sx1262_tx(tx_msg, sizeof(tx_msg)), 0u, "sx1262_tx_bw500_ok");
        CHECK_EQ(mock_reg_tx_mod, 0x09u, "sx1262_errata15_1_tx_bw500_clr");

        wr_le32(rp_bw + RCFG_OFF_BW_HZ, 62500u);
        CHECK_EQ(sx1262_init(rp_bw), 0u, "sx1262_init_bw62k5");
        CHECK_EQ(mock_reg_tx_mod, 0x0Du, "sx1262_errata15_1_bw62k5_set");
        mock_reg_tx_mod = 0x09u; /* Force cleared bit 2 before TX -> sx_tx_common sets it */
        mock_next_irq = SX1262_IRQ_TX_DONE;
        CHECK_EQ(sx1262_tx(tx_msg, sizeof(tx_msg)), 0u, "sx1262_tx_bw62k5_ok");
        CHECK_EQ(mock_reg_tx_mod, 0x0Du, "sx1262_errata15_1_tx_bw62k5_set");

        /* 7. [B6] Safe FEM TX->RX switch strictly AFTER SetStandby on TX timeout & set_rx */
        mock_fem_rx_while_tx = 0u;
        mock_next_irq = SX1262_IRQ_TIMEOUT; /* TX timeout without TX_DONE */
        CHECK_EQ(sx1262_tx(tx_msg, sizeof(tx_msg)), 2u, "sx1262_tx_timeout_ret2");
        CHECK_EQ(mock_fem_rx_while_tx, 0u, "sx1262_tx_timeout_standby_before_fem_rx");
        CHECK_EQ(mock_last_fem, 1u, "sx1262_tx_timeout_fem_rx");
        mock_chip_mode = 6u; /* Simulate active TX before sx1262_set_rx() */
        CHECK_EQ(sx1262_set_rx(), 0u, "sx1262_set_rx_from_tx");
        CHECK_EQ(mock_fem_rx_while_tx, 0u, "sx1262_set_rx_standby_before_fem_rx");

        /* 8. Dynamic CR 4/8 payload timeout: SF8/BW62.5/CR5 must NOT expire at 2150 ms */
        mock_next_irq = SX1262_IRQ_HEADER_VALID;
        CHECK_EQ(sx1262_is_receiving(1000u), 1u, "sx1262_rx_hdr_start");
        CHECK_EQ(sx1262_is_receiving(3150u), 1u, "sx1262_rx_hdr_dyncr8_alive_2150ms");
        CHECK_EQ(sx1262_is_receiving(3700u), 0u, "sx1262_rx_hdr_dyncr8_expires");
        mock_next_irq = 0u;
        CHECK_EQ(sx1262_init(g_node + NODE_OFF_RADIO), 0u, "sx1262_restore_default_cfg");

        /* 9. [M1] SX1262 150..960 MHz frequency guard rejects invalid freq without resetting RF */
        {
            ALIGN4 u8 rp_f[RCFG_STRUCT_SIZE];
            memcpy(rp_f, g_node + NODE_OFF_RADIO, RCFG_STRUCT_SIZE);
            u32 rst_m1 = mock_reset_count;
            u32 cmd_m1 = mock_cmd_count;
            wr_le32(rp_f + RCFG_OFF_FREQ_HZ, 960000001u);
            CHECK_EQ(sx1262_init(rp_f), 1u, "sx1262_m1_reject_960_plus_1");
            wr_le32(rp_f + RCFG_OFF_FREQ_HZ, 2400000000u);
            CHECK_EQ(sx1262_init(rp_f), 1u, "sx1262_m1_reject_2400mhz");
            wr_le32(rp_f + RCFG_OFF_FREQ_HZ, 149999999u);
            CHECK_EQ(sx1262_init(rp_f), 1u, "sx1262_m1_reject_below_150mhz");
            CHECK_EQ(sx1262_init(0), 1u, "sx1262_m1_reject_null");
            CHECK_EQ(mock_reset_count, rst_m1, "sx1262_m1_no_reset_on_reject");
            CHECK_EQ(mock_cmd_count, cmd_m1, "sx1262_m1_no_spi_on_reject");
            wr_le32(rp_f + RCFG_OFF_FREQ_HZ, 960000000u);
            CHECK_EQ(sx1262_init(rp_f), 0u, "sx1262_m1_accept_960mhz");
            wr_le32(rp_f + RCFG_OFF_FREQ_HZ, 150000000u);
            CHECK_EQ(sx1262_init(rp_f), 0u, "sx1262_m1_accept_150mhz");
        }

        /* 10. [L2] CalibrateImage: exact Semtech ISM pairs + RadioLib (f-4, f+4) non-ISM formula */
        {
            static const struct { u32 freq_hz; u8 c0; u8 c1; } k_img[] = {
                { 433775000u, 0x6Bu, 0x6Fu }, /* 430-440 ISM */
                { 480000000u, 0x75u, 0x81u }, /* 470-510 ISM */
                { 780000000u, 0xC1u, 0xC5u }, /* 779-787 ISM */
                { 869618000u, 0xD7u, 0xDBu }, /* 863-870 ISM */
                { 915000000u, 0xE1u, 0xE9u }, /* 902-928 ISM */
                { 169000000u, 0x29u, 0x2Du }, /* non-ISM 169 MHz */
                { 450000000u, 0x6Fu, 0x73u }, /* non-ISM 450 MHz */
                { 880000000u, 0xD9u, 0xDFu }, /* non-ISM 880 MHz */
                { 950000000u, 0xEBu, 0xEFu }, /* non-ISM 950 MHz */
                { 960000000u, 0xEDu, 0xF3u }, /* non-ISM 960 MHz */
            };
            ALIGN4 u8 rp_img[RCFG_STRUCT_SIZE];
            memcpy(rp_img, g_node + NODE_OFF_RADIO, RCFG_STRUCT_SIZE);
            for (u32 i = 0u; i < sizeof(k_img) / sizeof(k_img[0]); i++) {
                wr_le32(rp_img + RCFG_OFF_FREQ_HZ, k_img[i].freq_hz);
                CHECK_EQ(sx1262_init(rp_img), 0u, "sx1262_l2_init_ok");
                CHECK_EQ(mock_img_cal[0], k_img[i].c0, "sx1262_l2_c0");
                CHECK_EQ(mock_img_cal[1], k_img[i].c1, "sx1262_l2_c1");
            }
        }

        /* 11. [L3] Fast path for rx_boosted_gain (flags bit 0) & identical params (same tx_power) */
        {
            ALIGN4 u8 rp_fp[RCFG_STRUCT_SIZE];
            memcpy(rp_fp, g_node + NODE_OFF_RADIO, RCFG_STRUCT_SIZE);
            rp_fp[RCFG_OFF_FLAGS] = 0x03u; /* rx_boost=1, tcxo=1 */
            CHECK_EQ(sx1262_init(rp_fp), 0u, "sx1262_l3_base_init");
            CHECK_EQ(mock_reg_rxgain, 0x96u, "sx1262_l3_base_rxg96");

            u32 rst_fp = mock_reset_count;
            u32 txp_fp = mock_txp_writes;
            u32 rx_fp  = mock_set_rx_count;
            /* Identical params while in RX: pure no-op (no reset, no PA write, no SetRx) */
            CHECK_EQ(sx1262_init(rp_fp), 0u, "sx1262_l3_same_noop");
            CHECK_EQ(mock_reset_count, rst_fp, "sx1262_l3_same_no_reset");
            CHECK_EQ(mock_txp_writes, txp_fp, "sx1262_l3_same_no_txp");
            CHECK_EQ(mock_set_rx_count, rx_fp, "sx1262_l3_same_no_setrx");

            /* Identical params while in STDBY: re-arms RX without hard reset */
            mock_chip_mode = 2u;
            CHECK_EQ(sx1262_init(rp_fp), 0u, "sx1262_l3_stdby_rearm");
            CHECK_EQ(mock_reset_count, rst_fp, "sx1262_l3_stdby_no_reset");
            CHECK_EQ(mock_set_rx_count, rx_fp + 1u, "sx1262_l3_stdby_setrx");

            /* Toggle rx_boosted_gain (flags bit 0) 1 -> 0 -> 1 in-place without reset or PA write */
            rp_fp[RCFG_OFF_FLAGS] = 0x02u;
            CHECK_EQ(sx1262_init(rp_fp), 0u, "sx1262_l3_rxg_off_ok");
            CHECK_EQ(mock_reset_count, rst_fp, "sx1262_l3_rxg_off_no_reset");
            CHECK_EQ(mock_txp_writes, txp_fp, "sx1262_l3_rxg_off_no_txp");
            CHECK_EQ(mock_reg_rxgain, 0x94u, "sx1262_l3_rxg_off_0x94");
            rp_fp[RCFG_OFF_FLAGS] = 0x03u;
            CHECK_EQ(sx1262_init(rp_fp), 0u, "sx1262_l3_rxg_on_ok");
            CHECK_EQ(mock_reset_count, rst_fp, "sx1262_l3_rxg_on_no_reset");
            CHECK_EQ(mock_reg_rxgain, 0x96u, "sx1262_l3_rxg_on_0x96");

            /* Non-bit0 flag change (e.g. DIO2 bit 4) must still run full reset */
            rp_fp[RCFG_OFF_FLAGS] = 0x13u;
            CHECK_EQ(sx1262_init(rp_fp), 0u, "sx1262_l3_dio2_full_init");
            CHECK(mock_reset_count > rst_fp, "sx1262_l3_dio2_did_reset");
        }

        /* 12. [M4] SPI cmd status checks, post-cal GetDeviceErrors, TCXO fallback & AGC self-heal */
        {
            ALIGN4 u8 rp_m4[RCFG_STRUCT_SIZE];
            memcpy(rp_m4, g_node + NODE_OFF_RADIO, RCFG_STRUCT_SIZE);
            rp_m4[RCFG_OFF_FLAGS] = 0x03u; /* rx_boost=1, tcxo=1 */

            /* 12a. sx_cmd / sx_cmd_read / sx_write_reg catch CMD_TIMEOUT(3)/INVALID(4)/FAILED(5) */
            mock_hal_reset_state();
            mock_cmd_status_op  = SX1262_CMD_SET_RF_FREQUENCY;
            mock_cmd_status_val = 0x26u; /* STDBY_RC | CMD_TIMEOUT(3) */
            CHECK_EQ(sx1262_init(rp_m4), 2u, "sx1262_m4_cmd_timeout_fails");
            mock_cmd_status_val = 0x28u; /* STDBY_RC | CMD_INVALID(4) */
            CHECK_EQ(sx1262_init(rp_m4), 2u, "sx1262_m4_cmd_invalid_fails");
            mock_cmd_status_val = 0x2Au; /* STDBY_RC | CMD_FAILED(5) */
            CHECK_EQ(sx1262_init(rp_m4), 2u, "sx1262_m4_cmd_failed_fails");
            /* Valid status codes (CMD_DATA_AVAIL=2 -> 0x24, CMD_TX_DONE=6 -> 0x2C) succeed */
            mock_cmd_status_val = 0x24u;
            CHECK_EQ(sx1262_init(rp_m4), 0u, "sx1262_m4_cmd_data_avail_ok");
            mock_hal_reset_state();
            mock_cmd_status_op  = SX1262_CMD_SET_RF_FREQUENCY;
            mock_cmd_status_val = 0x2Cu;
            CHECK_EQ(sx1262_init(rp_m4), 0u, "sx1262_m4_cmd_tx_done_ok");
            /* sx_cmd_read & sx_write_reg propagate cmd_err */
            mock_hal_reset_state();
            mock_cmd_status_op  = SX1262_CMD_READ_REGISTER;
            mock_cmd_status_val = 0x2Au;
            CHECK_EQ(sx1262_init(rp_m4), 2u, "sx1262_m4_read_reg_err_fails");
            mock_cmd_status_op  = SX1262_CMD_WRITE_REGISTER;
            CHECK_EQ(sx1262_init(rp_m4), 2u, "sx1262_m4_write_reg_err_fails");

            /* 12b. Real-silicon POR CMD_FAILED (Heltec V4 TCXO) before ClearDeviceErrors succeeds */
            mock_hal_reset_state();
            mock_por_cmd_err = 1u;
            CHECK_EQ(sx1262_init(rp_m4), 0u, "sx1262_m4_por_cmd_failed_recovers");
            CHECK(mock_dev_err_clears >= 2u, "sx1262_m4_por_cleared_errs");

            /* 12b2. Stale IMG_CALIB_ERR|PLL_LOCK_ERR from Calibrate(0x7F) is cleared before CalibrateImage */
            mock_hal_reset_state();
            mock_dev_err_cal  = (1u << 4) | (1u << 6); /* sticky until ClearDeviceErrors */
            mock_dev_err_post = 0u;
            CHECK_EQ(sx1262_init(rp_m4), 0u, "sx1262_m4_stale_cal_err_cleared_ok");

            /* 12b3. Transient FS (cm==4) during DIO3 TCXO/PLL ramp settles to RX (cm==5) */
            mock_hal_reset_state();
            mock_status_byte = 0x42u; /* FS (4) for 3 polls, then settles to RX (5) */
            mock_status_left = 3u;
            CHECK_EQ(sx1262_init(rp_m4), 0u, "sx1262_m4_fs_ramp_to_rx_ok");

            /* 12b4. TCXO XOSC_START_ERR -> XTAL fallback intact even with CMD_FAILED on GetDeviceErrors */
            mock_hal_reset_state();
            mock_dev_err_cal    = (1u << 5); /* XOSC_START_ERR */
            mock_cmd_status_op  = SX1262_CMD_GET_DEVICE_ERRORS;
            mock_cmd_status_val = 0x2Au; /* CMD_FAILED from failed Calibrate must not abort fallback */
            CHECK_EQ(sx1262_init(rp_m4), 0u, "sx1262_m4_tcxo_fallback_ok");
            CHECK(mock_reset_count >= 4u, "sx1262_m4_tcxo_retried_reset");
            CHECK_EQ(mock_tcxo_seen, 0u, "sx1262_m4_tcxo_disabled_on_retry");

            /* 12c. Post-calibration IMG_CALIB_ERR & PLL_LOCK_ERR clear errors & fail init */
            mock_hal_reset_state();
            mock_dev_err_post = (1u << 4); /* IMG_CALIB_ERR */
            CHECK_EQ(sx1262_init(rp_m4), 2u, "sx1262_m4_img_calib_err_fails");
            CHECK(mock_dev_err_clears >= 3u, "sx1262_m4_img_calib_cleared");
            mock_hal_reset_state();
            mock_dev_err_post = (1u << 6); /* PLL_LOCK_ERR */
            CHECK_EQ(sx1262_init(rp_m4), 2u, "sx1262_m4_pll_lock_err_fails");
            CHECK(mock_dev_err_clears >= 3u, "sx1262_m4_pll_lock_cleared");
            /* Non-fatal error (e.g. RC64K bit 0) is cleared and init succeeds */
            mock_hal_reset_state();
            mock_dev_err_post = (1u << 0);
            CHECK_EQ(sx1262_init(rp_m4), 0u, "sx1262_m4_benign_err_cleared_ok");
            CHECK(mock_dev_err_clears >= 3u, "sx1262_m4_benign_err_cleared");

            /* 12d. sx1262_agc_reset() BUSY failure clears sx_initialized & poll_rx self-heals */
            mock_hal_reset_state();
            CHECK_EQ(sx1262_init(rp_m4), 0u, "sx1262_m4_agc_init");
            u32 rst_agc = mock_reset_count;
            mock_busy_on_sleep = 1u;
            sx1262_agc_reset();
            mock_busy_on_sleep = 0u;
            /* sx_initialized == 0 -> is_receiving returns 0 without touching SPI */
            u32 cmd_agc = mock_cmd_count;
            CHECK_EQ(sx1262_is_receiving(100u), 0u, "sx1262_m4_agc_cleared_inited");
            CHECK_EQ(mock_cmd_count, cmd_agc, "sx1262_m4_agc_no_spi_while_uninited");
            /* Next sx1262_poll_rx() performs full hardware reset (clearing BUSY) & self-heals */
            CHECK_EQ(sx1262_poll_rx(raw2, sizeof(raw2), 0, 0), 0, "sx1262_m4_agc_poll_heals");
            CHECK(mock_reset_count > rst_agc, "sx1262_m4_agc_poll_did_reset");
            CHECK_EQ(mock_chip_mode, 5u, "sx1262_m4_agc_poll_back_in_rx");

            /* 12e. Transient self-heal failure keeps retry armed with 500 ms backoff (no permanent brick!) */
            mock_hal_reset_state();
            CHECK_EQ(sx1262_init(rp_m4), 0u, "sx1262_r2h3_init");
            mock_busy_on_sleep = 1u;
            sx1262_agc_reset();
            mock_busy_on_sleep = 0u;
            /* Fail first recovery attempt via dead-SPI status 0xFF */
            mock_status_byte = 0xFFu;
            CHECK_EQ(sx1262_poll_rx(raw2, sizeof(raw2), 0, 0), -3, "sx1262_r2h3_first_retry_fails");
            u32 rst_r2 = mock_reset_count;
            /* Immediate poll within 500 ms must NOT spam resets */
            CHECK_EQ(sx1262_poll_rx(raw2, sizeof(raw2), 0, 0), -3, "sx1262_r2h3_backoff_skips_reset");
            CHECK_EQ(mock_reset_count, rst_r2, "sx1262_r2h3_no_reset_spam");
            /* After 500 ms and transient fault cleared, poll_rx automatically self-heals! */
            mock_status_byte = 0u;
            hal_delay_ms(500u);
            CHECK_EQ(sx1262_poll_rx(raw2, sizeof(raw2), 0, 0), 0, "sx1262_r2h3_heals_after_500ms");
            CHECK(mock_reset_count > rst_r2, "sx1262_r2h3_did_recovery_reset");
            CHECK_EQ(mock_chip_mode, 5u, "sx1262_r2h3_back_in_rx");
        }

        mock_hal_reset_state();
        CHECK_EQ(sx1262_init(g_node + NODE_OFF_RADIO), 0u, "sx1262_restore_default_cfg_end");
    }
    t_pass("radio_sx1262_mock_init_tx_rx_cad");
#endif

    test_repeater_dyncr_tx_queue();

    t_puts("=== ALL PROTOCOL & RADIO TESTS PASSED ===\n");
    return 0;
}
