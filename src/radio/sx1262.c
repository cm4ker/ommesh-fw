/* ============================================================================
 * MeshCore Freestanding C — Semtech SX1262 LoRa Radio Driver
 * Replaces arch/{arm,xtensa}/radio/sx1262.S.
 * ============================================================================ */
#include "mc_radio.h"

extern void hal_ble_poll(u32 now_ms) __attribute__((weak));
extern u32  hal_millis(void)         __attribute__((weak));
extern void hal_wdt_feed(void)       __attribute__((weak));
extern u32  hal_radio_irq(void)      __attribute__((weak));

#define SX1262_CMD_GET_PACKET_TYPE 0x11u
#define SX1262_REG_TX_MODULATION   0x0889u
#define SX1262_DEV_ERR_IMG_CALIB   (1u << 4)
#define SX1262_DEV_ERR_XOSC_START  (1u << 5)
#define SX1262_DEV_ERR_PLL_LOCK    (1u << 6)

#define SX1262_IRQ_DETECT_BITS (SX1262_IRQ_PREAMBLE_DETECTED | 0x0008u | \
                                SX1262_IRQ_HEADER_VALID | SX1262_IRQ_HEADER_ERR)

/* Semtech AN1200.48 Table 42 detPeak for 4-symbol CAD (SF5..SF12, detMin=10) */
static const u8 k_sx_cad_det_peak[8] = { 20u, 21u, 22u, 22u, 23u, 24u, 25u, 28u };

/* RadioLib 7.7.1 SX1262::paOptimizedTable (-9..+22 dBm, index = tx_power + 9) */
typedef struct {
    u8 pa_duty;
    u8 hp_max;
    i8 tx_pwr;
} SxPaEntry;

static const SxPaEntry k_sx_pa_table[32] = {
    { 2u, 2u, -5 }, /* -9 dBm */
    { 2u, 1u,  0 }, /* -8 dBm */
    { 1u, 1u,  3 }, /* -7 dBm */
    { 1u, 2u,  0 }, /* -6 dBm */
    { 1u, 1u,  6 }, /* -5 dBm */
    { 1u, 2u,  3 }, /* -4 dBm */
    { 2u, 2u,  2 }, /* -3 dBm */
    { 4u, 1u,  6 }, /* -2 dBm */
    { 1u, 1u, 11 }, /* -1 dBm */
    { 2u, 1u, 11 }, /*  0 dBm */
    { 1u, 1u, 14 }, /* +1 dBm */
    { 2u, 1u, 14 }, /* +2 dBm */
    { 1u, 1u, 20 }, /* +3 dBm */
    { 1u, 1u, 22 }, /* +4 dBm */
    { 2u, 2u, 11 }, /* +5 dBm */
    { 3u, 1u, 21 }, /* +6 dBm */
    { 1u, 2u, 17 }, /* +7 dBm */
    { 4u, 2u, 13 }, /* +8 dBm */
    { 1u, 2u, 20 }, /* +9 dBm */
    { 1u, 2u, 22 }, /* +10 dBm */
    { 2u, 2u, 21 }, /* +11 dBm */
    { 3u, 2u, 21 }, /* +12 dBm */
    { 1u, 4u, 19 }, /* +13 dBm */
    { 1u, 4u, 20 }, /* +14 dBm */
    { 3u, 3u, 20 }, /* +15 dBm */
    { 2u, 5u, 19 }, /* +16 dBm */
    { 1u, 6u, 22 }, /* +17 dBm */
    { 2u, 5u, 22 }, /* +18 dBm */
    { 3u, 5u, 22 }, /* +19 dBm */
    { 3u, 6u, 22 }, /* +20 dBm */
    { 4u, 6u, 22 }, /* +21 dBm */
    { 4u, 7u, 22 }, /* +22 dBm */
};

static RadioParams sx_cfg;
static u32         sx_preamble_ms    = 66u;
static u32         sx_max_payload_ms = 3934u;
static u32         sx_activity_at_ms = 0u;
static u8          sx_activity_valid = 0u;
static u8          sx_header_seen    = 0u;
static u8          sx_initialized    = 0u;
static u8          sx_needs_reinit   = 0u;
static u32         sx_reinit_ms      = 0u;
static u8          sx_tx_buf[272] __attribute__((aligned(4)));
static u8          sx_rx_buf[272] __attribute__((aligned(4)));

static inline void sx_reset_rx_activity(void) {
    sx_activity_at_ms = 0u;
    sx_activity_valid = 0u;
    sx_header_seen    = 0u;
}

static void sx_update_rx_timeouts(u32 eff_bw) {
    u32 sf = sx_cfg.sf;
    if (sf < 5u)  sf = 5u;
    if (sf > 12u) sf = 12u;
    u32 pre = sx_cfg.preamble_len;
    if (pre == 0u) pre = (sf <= 8u) ? 32u : 16u;
    if (pre > 256u) pre = 256u;
    u32 tsym_us = mc_udiv32(1000000u * (1u << sf), eff_bw);
    u32 sf_c1_x4 = (sf <= 6u) ? 25u : 17u;
    u32 pre_ms = mc_udiv32((((pre + 8u) * 4u) + sf_c1_x4) * tsym_us, 4000u);
    if (pre_ms < 20u) pre_ms = 20u;
    sx_preamble_ms = pre_ms;

    /* Scale max payload window for worst-case dynamic CR 4/8 (matches RadioLibWrappers.cpp:255)
     * so CR 4/8 frames received on a CR 4/5..4/7 node do not expire is_receiving() early. */
    RadioParams max_cfg = sx_cfg;
    max_cfg.cr = 8u;
    u32 max_air = mc_radio_airtime_ms(&max_cfg, MC_MAX_TRANS_UNIT);
    u32 max_pay = (max_air > pre_ms) ? (max_air - pre_ms) : max_air;
    max_pay += (max_pay >> 3) + 200u;
    if (max_pay < 500u) max_pay = 500u;
    sx_max_payload_ms = max_pay;
}

static inline void sx_mem_barrier(void) {
#if defined(ARCH_ARM)
    __asm__ volatile("dsb" ::: "memory");
#elif defined(ARCH_XTENSA)
    __asm__ volatile("memw" ::: "memory");
#else
    __asm__ volatile("" ::: "memory");
#endif
}

static u32 sx_wait_busy(void) {
    for (u32 i = 0; i < 256u; i++) {
        if (hal_radio_busy() == 0u) return 0u;
    }
    for (u32 i = 0; i < 100u; i++) {
        hal_delay_ms(1u);
        if (hal_radio_busy() == 0u) return 0u;
    }
    return 1u;
}

static inline u8 sx_status_chip_mode(u8 st) {
    return (u8)((st >> 4) & 0x07u);
}

static inline u8 sx_status_cmd_err(u8 st) {
    u8 cs = (u8)((st >> 1) & 0x07u);
    return (cs >= 3u && cs <= 5u) ? 1u : 0u; /* 3=TIMEOUT, 4=INVALID, 5=FAILED */
}

static u32 sx_cmd_raw(u8 op, const u8 *args, u32 n) {
    if (sx_wait_busy() != 0u) return 2u;
    sx_tx_buf[0] = op;
    if (n > 0u && args) memcpy(sx_tx_buf + 1u, args, n);
    hal_spi_xfer(sx_tx_buf, sx_rx_buf, n + 1u);
    sx_mem_barrier();
    return 0u;
}

static u32 sx_cmd(u8 op, const u8 *args, u32 n) {
    if (sx_cmd_raw(op, args, n) != 0u) return 2u;
    if (n > 0u && op != SX1262_CMD_CLEAR_DEVICE_ERRORS &&
        sx_status_cmd_err(sx_rx_buf[1])) {
        return 2u;
    }
    return 0u;
}

static u32 sx_cmd_read_raw(u8 op, const u8 *args, u32 n_args, u8 *out, u32 n_out) {
    if (sx_wait_busy() != 0u) return 2u;
    sx_tx_buf[0] = op;
    if (n_args > 0u && args) memcpy(sx_tx_buf + 1u, args, n_args);
    u32 total = 2u + n_args + n_out;
    memset(sx_tx_buf + 1u + n_args, 0, 1u + n_out);
    hal_spi_xfer(sx_tx_buf, sx_rx_buf, total);
    sx_mem_barrier();
    if (n_out > 0u && out) memcpy(out, sx_rx_buf + 2u + n_args, n_out);
    return 0u;
}

static u32 sx_cmd_read(u8 op, const u8 *args, u32 n_args, u8 *out, u32 n_out) {
    if (sx_cmd_read_raw(op, args, n_args, out, n_out) != 0u) return 2u;
    if (op != SX1262_CMD_GET_DEVICE_ERRORS && sx_status_cmd_err(sx_rx_buf[1])) {
        return 2u;
    }
    return 0u;
}

static u32 sx_write_reg(u16 addr, const u8 *data, u32 len) {
    if (sx_wait_busy() != 0u) return 2u;
    sx_tx_buf[0] = SX1262_CMD_WRITE_REGISTER;
    sx_tx_buf[1] = (u8)(addr >> 8);
    sx_tx_buf[2] = (u8)(addr & 0xFFu);
    if (len > 0u && data) memcpy(sx_tx_buf + 3u, data, len);
    hal_spi_xfer(sx_tx_buf, sx_rx_buf, len + 3u);
    sx_mem_barrier();
    if (sx_status_cmd_err(sx_rx_buf[1])) return 2u;
    return 0u;
}

static u32 sx_read_reg_raw(u16 addr, u8 *out, u32 len) {
    u8 a[2] = { (u8)(addr >> 8), (u8)(addr & 0xFFu) };
    return sx_cmd_read_raw(SX1262_CMD_READ_REGISTER, a, 2u, out, len);
}

static u32 sx_read_reg(u16 addr, u8 *out, u32 len) {
    u8 a[2] = { (u8)(addr >> 8), (u8)(addr & 0xFFu) };
    return sx_cmd_read(SX1262_CMD_READ_REGISTER, a, 2u, out, len);
}

static u32 sx_modify_reg(u16 addr, u8 set_bits, u8 clr_bits) {
    u8 val = 0u;
    u32 err = sx_read_reg(addr, &val, 1u);
    if (err != 0u) return err;
    val = (u8)((val & (u8)~clr_bits) | set_bits);
    return sx_write_reg(addr, &val, 1u);
}

static u32 sx_set_standby(void) {
    u8 mode = 0x00u; /* STDBY_RC */
    return sx_cmd(SX1262_CMD_SET_STANDBY, &mode, 1u);
}

static u32 sx_set_pkt_params(u8 payload_len) {
    u16 pre = sx_cfg.preamble_len;
    if (pre == 0u) pre = (sx_cfg.sf <= 8u) ? 32u : 16u;
    u8 p[6] = {
        (u8)(pre >> 8),
        (u8)(pre & 0xFFu),
        0x00u,          /* explicit header */
        payload_len,
        0x01u,          /* CRC on */
        0x00u           /* standard IQ */
    };
    return sx_cmd(SX1262_CMD_SET_PACKET_PARAMS, p, 6u);
}

static u32 sx_set_irq(u16 irq_mask, u16 dio1_mask) {
    u8 p[8] = {
        (u8)(irq_mask >> 8),  (u8)(irq_mask & 0xFFu),
        (u8)(dio1_mask >> 8), (u8)(dio1_mask & 0xFFu),
        0u, 0u, 0u, 0u
    };
    return sx_cmd(SX1262_CMD_SET_DIO_IRQ_PARAMS, p, 8u);
}

static u32 sx_clear_irq(u16 mask) {
    u8 p[2] = { (u8)(mask >> 8), (u8)(mask & 0xFFu) };
    return sx_cmd(SX1262_CMD_CLEAR_IRQ_STATUS, p, 2u);
}

static u32 sx_get_status(u8 *out_st) {
    if (sx_wait_busy() != 0u) return 2u;
    sx_tx_buf[0] = 0xC0u; /* GetStatus */
    sx_tx_buf[1] = 0x00u;
    hal_spi_xfer(sx_tx_buf, sx_rx_buf, 2u);
    sx_mem_barrier();
    if (out_st) *out_st = sx_rx_buf[1];
    return 0u;
}

static u32 sx_get_irq_ex(u16 *out_irq, u8 *out_st) {
    u8 b[2] = { 0u, 0u };
    u32 err = sx_cmd_read(SX1262_CMD_GET_IRQ_STATUS, 0, 0u, b, 2u);
    *out_irq = (err == 0u) ? (u16)(((u16)b[0] << 8) | b[1]) : 0u;
    if (out_st) *out_st = (err == 0u) ? sx_rx_buf[1] : 0u;
    return err;
}

static u32 sx_get_irq(u16 *out_irq) {
    return sx_get_irq_ex(out_irq, 0);
}

static u32 sx_select_bw(u32 bw_hz, u8 *out_code) {
    u32 eff;
    u8  code;
    if      (bw_hz <= 9000u)   { eff = 7812u;   code = 0x00u; }
    else if (bw_hz <= 13000u)  { eff = 10417u;  code = 0x08u; }
    else if (bw_hz <= 18000u)  { eff = 15625u;  code = 0x01u; }
    else if (bw_hz <= 26000u)  { eff = 20833u;  code = 0x09u; }
    else if (bw_hz <= 36000u)  { eff = 31250u;  code = 0x02u; }
    else if (bw_hz <= 52000u)  { eff = 41667u;  code = 0x0Au; }
    else if (bw_hz <= 93750u)  { eff = 62500u;  code = 0x03u; }
    else if (bw_hz <= 187500u) { eff = 125000u; code = 0x04u; }
    else if (bw_hz <= 375000u) { eff = 250000u; code = 0x05u; }
    else                       { eff = 500000u; code = 0x06u; }
    if (out_code) *out_code = code;
    return eff;
}

static u32 sx_apply_mod_params(u8 cr) {
    u8 sf = sx_cfg.sf;
    if (sf < 5u)  sf = 5u;
    if (sf > 12u) sf = 12u;
    if (cr < 5u)  cr = 5u;
    if (cr > 8u)  cr = 8u;
    u8 bw_code = 0u;
    u32 eff_bw = sx_select_bw(sx_cfg.bw_hz, &bw_code);
    u8 ldro = ((1000u << sf) >= (eff_bw << 4)) ? 1u : 0u;
    u8 mod[4] = { sf, bw_code, (u8)(cr - 4u), ldro };
    return sx_cmd(SX1262_CMD_SET_MODULATION_PARAMS, mod, 4u);
}

/* Semtech SX1262 Errata 15.1: clear TxModulation (0x0889) bit 2 for LoRa BW=500 kHz,
 * set bit 2 for all other bandwidths (matches RadioLib SX126x::fixSensitivity()). */
static u32 sx_fix_sensitivity(void) {
    u8 bw_code = 0u;
    (void)sx_select_bw(sx_cfg.bw_hz, &bw_code);
    if (bw_code == 0x06u) {
        return sx_modify_reg(SX1262_REG_TX_MODULATION, 0x00u, 0x04u);
    }
    return sx_modify_reg(SX1262_REG_TX_MODULATION, 0x04u, 0x00u);
}

static u32 sx_calibrate_image(u32 f) {
    u8 img[2];
    if      (f >= 902000000u && f <= 928000000u) { img[0] = 0xE1u; img[1] = 0xE9u; }
    else if (f >= 863000000u && f <= 870000000u) { img[0] = 0xD7u; img[1] = 0xDBu; }
    else if (f >= 779000000u && f <= 787000000u) { img[0] = 0xC1u; img[1] = 0xC5u; }
    else if (f >= 470000000u && f <= 510000000u) { img[0] = 0x75u; img[1] = 0x81u; }
    else if (f >= 430000000u && f <= 440000000u) { img[0] = 0x6Bu; img[1] = 0x6Fu; }
    else {
        /* RadioLib SX126x::calibrateImageRejection(f - 4 MHz, f + 4 MHz):
         * floor(((f - 4 MHz) - 1 MHz) / 4 MHz) aligned down to odd,
         * ceil(((f + 4 MHz) + 1 MHz) / 4 MHz) aligned up to odd. */
        u32 f_min = (f > 5000000u) ? (f - 5000000u) : 0u;
        u32 f_max = f + 5000000u;
        u32 c0 = mc_udiv32(f_min, 4000000u);
        u32 c1 = mc_udiv32(f_max + 3999999u, 4000000u);
        if ((c0 & 1u) == 0u && c0 > 1u) c0 -= 1u;
        if ((c1 & 1u) == 0u) c1 += 1u;
        if (c0 < 1u) c0 = 1u;
        if (c1 > 0xFFu) c1 = 0xFFu;
        if (c1 < c0) c1 = c0;
        img[0] = (u8)c0;
        img[1] = (u8)c1;
    }
    if (sx_cmd(SX1262_CMD_CALIBRATE_IMAGE, img, 2u) != 0u) return 2u;
    return sx_wait_busy() ? 2u : 0u;
}

u32 sx1262_cad_timeout_ms(const RadioParams *cfg) {
    if (!cfg) return 100u;
    u32 eff_bw = sx_select_bw(cfg->bw_hz, 0);
    u32 sf = cfg->sf;
    if (sf < 5u)  sf = 5u;
    if (sf > 12u) sf = 12u;
    /* 4-symbol CAD (CAD_ON_4_SYMB = 0x02) needs ~4.5 * T_sym + ~5 ms TCXO startup.
     * Use 5 * T_sym + 30 ms; max 5000 << 12 = 20,480,000 fits safely in u32. */
    u32 num = 5000u << sf;
    return mc_udiv32(num, eff_bw) + 30u;
}

static __attribute__((noinline)) u32 sx_apply_tx_power(i8 tx_power) {
    i8 pwr = tx_power;
    if (pwr < -9) pwr = -9;
    if (pwr > 22) pwr = 22;
    const SxPaEntry *e = &k_sx_pa_table[(u32)(pwr + 9)];

    /* PA config (RadioLib 7.7.1 paOptimizedTable) & TX params */
    u8 pa[4] = { e->pa_duty, e->hp_max, 0x00u, 0x01u };
    if (sx_cmd(SX1262_CMD_SET_PA_CONFIG, pa, 4u) != 0u) return 2u;

    u8 txp[2] = { (u8)e->tx_pwr, 0x04u }; /* PA_RAMP_200U */
    if (sx_cmd(SX1262_CMD_SET_TX_PARAMS, txp, 2u) != 0u) return 2u;

    /* OCP 140mA (0x38, MUST follow SetPaConfig) & Errata 15.2 TX clamp */
    u8 ocp = 56u;
    if (sx_write_reg(SX1262_REG_OCP, &ocp, 1u) != 0u) return 2u;
    if (sx_modify_reg(SX1262_REG_TX_CLAMP, 0x1Eu, 0x00u) != 0u) return 2u;
    return 0u;
}

static __attribute__((noinline)) u32 sx_set_rx_verified(void) {
    u32 rc = sx1262_set_rx();
    if (rc != 0u) return rc;
    /* Allow DIO3 TCXO + PLL ramp through FS (cm == 4) to RX (cm == 5) on real silicon. */
    for (u32 i = 0u; i < 10u; i++) {
        u8 st = 0u;
        if (sx_get_status(&st) != 0u || st == 0x00u || st == 0xFFu ||
            sx_status_cmd_err(st)) {
            return 2u;
        }
        u8 cm = sx_status_chip_mode(st);
        if (cm == 5u) return 0u;
        if (cm != 4u) return 2u;
        hal_delay_ms(1u);
    }
    return 2u;
}

u32 sx1262_init(const RadioParams *cfg) {
    if (!cfg) return 1u;

    RadioParams want;
    memcpy(&want, cfg, sizeof(want));
    /* SX1262 RF PLL supports 150..960 MHz only (M1 guard). */
    if (want.freq_hz < 150000000u || want.freq_hz > 960000000u) {
        return 1u;
    }
    if (want.sync_word_hi == 0u && want.sync_word_lo == 0u) {
        want.sync_word_hi = 0x14u;
        want.sync_word_lo = 0x24u;
    }
    if (want.preamble_len == 0u) {
        want.preamble_len = (want.sf <= 8u) ? 32u : 16u;
    }
    want.bw_hz = sx_select_bw(want.bw_hz, 0);

    /* Fast path (L3): when already initialized and only tx_power and/or
     * rx_boosted_gain (flags bit 0) changed — or all params are identical —
     * update in-place without 22 ms hard reset + recalibration.
     * Any SPI/packet-type/sync-word/status anomaly falls through to full init. */
    RadioParams prev = sx_cfg;
    prev.tx_power = want.tx_power;
    prev.flags    = (u8)((prev.flags & (u8)~0x01u) | (want.flags & 0x01u));
    if (sx_initialized != 0u && sx_needs_reinit == 0u &&
        memcmp(&want, &prev, sizeof(want)) == 0) {
        u8 ptype = 0u;
        u8 tx_chg  = (want.tx_power != sx_cfg.tx_power) ? 1u : 0u;
        u8 rxg_chg = ((want.flags ^ sx_cfg.flags) & 0x01u) ? 1u : 0u;
        if (!tx_chg && !rxg_chg) {
            u8 st = 0u;
            if (sx_get_status(&st) == 0u && st != 0x00u && st != 0xFFu &&
                !sx_status_cmd_err(st) && sx_status_chip_mode(st) == 5u &&
                sx_cmd_read(SX1262_CMD_GET_PACKET_TYPE, 0, 0u, &ptype, 1u) == 0u &&
                ptype == 0x01u) {
                return 0u;
            }
        }
        u8 sw_chk[2] = { 0u, 0u };
        u8 saved_flags = sx_cfg.flags;
        sx_cfg.flags = want.flags;
        if (sx_set_standby() == 0u &&
            sx_cmd_read(SX1262_CMD_GET_PACKET_TYPE, 0, 0u, &ptype, 1u) == 0u &&
            ptype == 0x01u &&
            sx_read_reg(SX1262_REG_SYNC_WORD, sw_chk, 2u) == 0u &&
            sw_chk[0] == want.sync_word_hi && sw_chk[1] == want.sync_word_lo &&
            (!tx_chg || sx_apply_tx_power(want.tx_power) == 0u) &&
            sx_set_rx_verified() == 0u) {
            sx_cfg.tx_power = want.tx_power;
            return 0u;
        }
        sx_cfg.flags = saved_flags;
    }

    sx_initialized  = 0u;
    sx_needs_reinit = 0u;
    memcpy(&sx_cfg, &want, sizeof(sx_cfg));

    u32 use_tcxo = (sx_cfg.flags >> 1) & 1u;
    hal_radio_fem_mode(0u);

    for (;;) {
        hal_radio_reset(0u);
        hal_delay_ms(2u);
        hal_radio_reset(1u);
        hal_delay_ms(10u);
        if (sx_wait_busy() != 0u) return 2u;

        /* On TCXO boards (Heltec V4), POR XOSC startup fails before SetDio3AsTcxoCtrl
         * runs, latching XOSC_START_ERR and CMD_FAILED in MISO[1]. Use raw commands
         * to enter STDBY_RC, clear POR errors, probe sync word, and run Calibrate(0x7F). */
        u8 stdby_rc = 0x00u;
        if (sx_cmd_raw(SX1262_CMD_SET_STANDBY, &stdby_rc, 1u) != 0u) return 2u;
        u8 z2[2] = { 0u, 0u };
        if (sx_cmd_raw(SX1262_CMD_CLEAR_DEVICE_ERRORS, z2, 2u) != 0u) return 2u;

        /* Probe sync word at 0x0740..0x0741 (expect 0x1424 or 0x3444) */
        u8 sw[2] = { 0u, 0u };
        if (sx_read_reg_raw(SX1262_REG_SYNC_WORD, sw, 2u) != 0u) return 2u;
        u16 sw16 = (u16)(((u16)sw[0] << 8) | sw[1]);
        if (sw16 != 0x1424u && sw16 != 0x3444u) return 1u;

        if (use_tcxo) {
            u8 tcxo[4] = { 0x02u, 0x00u, 0x01u, 0x40u }; /* 1.8V, 5ms */
            if (sx_cmd_raw(SX1262_CMD_SET_DIO3_TCXO, tcxo, 4u) != 0u) return 2u;
        }

        u8 cal = 0x7Fu;
        if (sx_cmd_raw(SX1262_CMD_CALIBRATE, &cal, 1u) != 0u) return 2u;
        hal_delay_ms(10u);
        if (sx_wait_busy() != 0u) return 2u;

        u8 derr[2] = { 0u, 0u };
        if (sx_cmd_read(SX1262_CMD_GET_DEVICE_ERRORS, 0, 0u, derr, 2u) != 0u) return 2u;
        u16 errs = (u16)(((u16)derr[0] << 8) | derr[1]);
        if ((errs & SX1262_DEV_ERR_XOSC_START) && use_tcxo) {
            use_tcxo = 0u; /* Retry without TCXO on XOSC_START_ERR */
            continue;
        }
        /* Clear any sticky POR / pre-frequency Calibrate(0x7F) device errors and
         * issue a clean STDBY_RC so CmdStatus & DeviceErrors start clean before
         * CalibrateImage + SetRfFrequency. */
        if (sx_cmd_raw(SX1262_CMD_CLEAR_DEVICE_ERRORS, z2, 2u) != 0u) return 2u;
        if (sx_cmd_raw(SX1262_CMD_SET_STANDBY, &stdby_rc, 1u) != 0u) return 2u;
        break;
    }

    u8 one = 0x01u;
    u8 dio2_sw = (sx_cfg.flags & 0x10u) ? 0x00u : 0x01u;
    if (sx_cmd(SX1262_CMD_SET_REGULATOR_MODE, &one, 1u) != 0u) return 2u;
    if (sx_cmd(SX1262_CMD_SET_DIO2_RF_SWITCH, &dio2_sw, 1u) != 0u) return 2u;
    if (sx_cmd(SX1262_CMD_SET_PACKET_TYPE,    &one, 1u) != 0u) return 2u;
    u8 z2[2] = { 0u, 0u };
    if (sx_cmd(SX1262_CMD_SET_BUFFER_BASE, z2, 2u) != 0u) return 2u;

    /* CALIBRATE_IMAGE by frequency band */
    u32 f = sx_cfg.freq_hz;
    if (sx_calibrate_image(f) != 0u) return 2u;

    /* SET_RF_FREQUENCY: frf = ((u64)freq_hz << 14) / 15625 */
    u32 frf = (u32)mc_u64_div(((u64)f) << 14, 15625u);
    u8 frf_b[4];
    mc_wr_be32(frf_b, frf);
    if (sx_cmd(SX1262_CMD_SET_RF_FREQUENCY, frf_b, 4u) != 0u) return 2u;
    if (sx_wait_busy() != 0u) return 2u;

    /* Verify post-calibration device errors after CalibrateImage + SetRfFrequency (M4):
     * DeviceErrors was cleared after the Calibrate(0x7F) TCXO loop above, so only
     * genuine CalibrateImage / SetRfFrequency failures appear here. */
    u8 post_derr[2] = { 0u, 0u };
    if (sx_cmd_read(SX1262_CMD_GET_DEVICE_ERRORS, 0, 0u, post_derr, 2u) != 0u) return 2u;
    u16 post_errs = (u16)(((u16)post_derr[0] << 8) | post_derr[1]);
    if (post_errs != 0u) {
        (void)sx_cmd_raw(SX1262_CMD_CLEAR_DEVICE_ERRORS, z2, 2u);
        if (post_errs & (SX1262_DEV_ERR_IMG_CALIB | SX1262_DEV_ERR_PLL_LOCK)) {
            return 2u;
        }
    }

    /* SET_MODULATION_PARAMS using effective Semtech BW (#27) + Errata 15.1 (0x0889) */
    sx_update_rx_timeouts(sx_cfg.bw_hz);
    sx_reset_rx_activity();
    if (sx_apply_mod_params(sx_cfg.cr) != 0u) return 2u;
    if (sx_fix_sensitivity() != 0u) return 2u;

    if (sx_set_pkt_params(255u) != 0u) return 2u;

    /* Errata 15.4: IQ polarity reg 0x0736 |= 0x04 */
    if (sx_modify_reg(SX1262_REG_IQ_POLARITY, 0x04u, 0x00u) != 0u) return 2u;

    /* Sync Word */
    u8 sw[2] = { sx_cfg.sync_word_hi, sx_cfg.sync_word_lo };
    if (sx_write_reg(SX1262_REG_SYNC_WORD, sw, 2u) != 0u) return 2u;

    /* PA config (+22dBm SX1262), TX params, OCP 140mA & Errata 15.2 TX clamp */
    if (sx_apply_tx_power(sx_cfg.tx_power) != 0u) return 2u;

    /* RX gain & optional Heltec RX patch */
    u8 rxg = (sx_cfg.flags & 0x01u) ? 0x96u : 0x94u;
    if (sx_write_reg(SX1262_REG_RX_GAIN, &rxg, 1u) != 0u) return 2u;
    if (sx_cfg.flags & 0x04u) {
        if (sx_modify_reg(SX1262_REG_HELTEC_V4_PATCH, 0x01u, 0x00u) != 0u) return 2u;
    }

    u32 rc = sx_set_rx_verified();
    if (rc == 0u) sx_initialized = 1u;
    return rc;
}

u32 sx1262_set_rx(void) {
    if (sx_set_standby() != 0u) return 2u;
    hal_radio_fem_mode(1u);
    u8 rxg = (sx_cfg.flags & 0x01u) ? 0x96u : 0x94u;
    if (sx_write_reg(SX1262_REG_RX_GAIN, &rxg, 1u) != 0u) return 2u;
    /* Enable PREAMBLE/HEADER/CRC/RX_DONE/TIMEOUT in IRQ mask (0x027E) for non-invasive
     * is_receiving(), but route ONLY RX_DONE | TIMEOUT (0x0202) to DIO1 (matches meshcore_rust). */
    if (sx_set_irq(0x027Eu, 0x0202u) != 0u) return 2u;
    if (sx_clear_irq(SX1262_IRQ_ALL) != 0u) return 2u;
    if (sx_set_pkt_params(255u) != 0u) return 2u;
    sx_reset_rx_activity();
    u8 cont[3] = { 0xFFu, 0xFFu, 0xFFu };
    return sx_cmd(SX1262_CMD_SET_RX, cont, 3u);
}

static u32 sx_tx_common(const u8 *buf, u32 len, u8 cr) {
    if (!buf || len == 0u || len > MC_MAX_TRANS_UNIT) return 1u;
    if (cr < 5u) cr = 5u;
    if (cr > 8u) cr = 8u;
    RadioParams eff_cfg = sx_cfg;
    eff_cfg.cr = cr;

    if (sx_set_standby() != 0u) return 2u;
    if (sx_set_pkt_params((u8)len) != 0u) return 2u;
    if (sx_fix_sensitivity() != 0u) return 2u;

    if (sx_wait_busy() != 0u) return 2u;
    sx_tx_buf[0] = SX1262_CMD_WRITE_BUFFER;
    sx_tx_buf[1] = 0x00u;
    memcpy(sx_tx_buf + 2u, buf, len);
    hal_spi_xfer(sx_tx_buf, sx_rx_buf, len + 2u);
    sx_mem_barrier();
    if (sx_status_cmd_err(sx_rx_buf[1])) return 2u;

    if (sx_set_irq(SX1262_IRQ_TX_DONE | SX1262_IRQ_TIMEOUT,
                   SX1262_IRQ_TX_DONE | SX1262_IRQ_TIMEOUT) != 0u ||
        sx_clear_irq(SX1262_IRQ_ALL) != 0u) {
        (void)sx1262_set_rx();
        return 2u;
    }

    hal_radio_fem_mode(2u); /* FEM TX */

    /* Hardware deadline from the actual airtime (Rust ref: airtime*3/2 + 100 ms).
     * A hard 5000 ms deadline silently aborted any packet with airtime > 5 s
     * (SF12/BW62.5: even a short frame; narrow BW + SF11/12; long SF12/BW125 texts). */
    u32 tx_to_ms = mc_radio_airtime_ms(&eff_cfg, len);
    if (tx_to_ms == 0u) tx_to_ms = 1000u;   /* cfg not ready: conservative fallback */
    tx_to_ms += (tx_to_ms >> 1) + 100u;
    if (tx_to_ms > 240000u) tx_to_ms = 240000u;
    u32 tx_ticks = tx_to_ms * 64u;          /* SX1262: 1 tick = 15.625 us */
    if (tx_ticks > 0xFFFFFFu) tx_ticks = 0xFFFFFFu;
    u8 tx_to[3] = { (u8)(tx_ticks >> 16), (u8)(tx_ticks >> 8), (u8)tx_ticks };
    if (sx_cmd(SX1262_CMD_SET_TX, tx_to, 3u) != 0u) {
        (void)sx_set_standby();
        (void)sx_clear_irq(SX1262_IRQ_ALL);
        if (sx1262_set_rx() != 0u) hal_radio_fem_mode(0u);
        return 2u;
    }

    void (*wdt)(void)     = (void (*)(void))mc_weak_ptr(hal_wdt_feed);
    void (*ble)(u32)      = (void (*)(u32))mc_weak_ptr(hal_ble_poll);
    u32  (*ms_fn)(void)   = (u32 (*)(void))mc_weak_ptr(hal_millis);
    u32  (*irq_fn)(void)  = (u32 (*)(void))mc_weak_ptr(hal_radio_irq);

    u16 irq = 0u;
    /* Wait by wall clock, polling DIO1 tightly when available so FEM TX->RX
     * turnaround happens in microseconds instead of overshooting by 1-2 ms.
     * Wall-clock (now - t_start) >= guard bounds real SF5..SF12 frames (up to 240 s);
     * stale_iters only guards against a completely frozen clock. */
    u32 t_start     = ms_fn ? ms_fn() : 0u;
    u32 t_tick      = t_start;
    u32 t_spi       = t_start;
    u32 guard       = tx_to_ms + 500u;
    u32 stale_iters = 0u;
    for (u32 i = 0u; ; i++) {
        u32 now = ms_fn ? ms_fn() : i;
        u32 do_spi = (!irq_fn || irq_fn() != 0u || (ms_fn && (u32)(now - t_spi) >= 8u));
        if (do_spi) {
            t_spi = now;
            if (sx_get_irq(&irq) != 0u) break;
            if (irq & (SX1262_IRQ_TX_DONE | SX1262_IRQ_TIMEOUT)) break;
        }
        if (ms_fn) {
            if ((u32)(now - t_start) >= guard) break;
            if (now != t_tick) {
                t_tick      = now;
                stale_iters = 0u;
                if (wdt) wdt();
                if (ble) ble(now);
            } else if (++stale_iters >= 2000000u) {
                break;
            }
            if (!irq_fn) hal_delay_ms(1u);
        } else {
            if (wdt) wdt();
            if (ble) ble(0u);
            hal_delay_ms(1u);
            if (i >= guard) break;
        }
    }

    u32 tx_ok = (irq & SX1262_IRQ_TX_DONE) ? 1u : 0u;
    if (!tx_ok) {
        /* Timeout or SPI error: force STDBY_RC (raw, ignoring any stale cmd_err)
         * so SX1262 PA is guaranteed OFF before switching FEM back to RX/LNA. */
        u8 stdby_rc = 0x00u;
        if (sx_cmd_raw(SX1262_CMD_SET_STANDBY, &stdby_rc, 1u) != 0u) {
            sx_reset_rx_activity();
            hal_radio_fem_mode(0u);
            return 2u;
        }
    }
    (void)sx_clear_irq(SX1262_IRQ_ALL);
    sx_reset_rx_activity();
    hal_radio_fem_mode(1u);
    /* SX1262 auto-returns to STDBY_RC after TX_DONE (and STDBY_RC was forced above
     * on any non-TX_DONE exit); callers invoke radio_set_rx() immediately afterwards. */
    return tx_ok ? 0u : 2u;
}

u32 sx1262_tx(const u8 *buf, u32 len) {
    return sx_tx_common(buf, len, sx_cfg.cr);
}

u32 sx1262_tx_cr(const u8 *buf, u32 len, u8 cr) {
    if (!buf || len == 0u || len > MC_MAX_TRANS_UNIT) return 1u;
    if (cr < 5u) cr = 5u;
    if (cr > 8u) cr = 8u;
    u8 base_cr = sx_cfg.cr;
    if (base_cr < 5u) base_cr = 5u;
    if (base_cr > 8u) base_cr = 8u;

    u32 rc = 0u;
    if (cr == base_cr) {
        rc = sx_tx_common(buf, len, cr);
    } else {
        rc = sx_set_standby();
        if (rc == 0u) rc = sx_apply_mod_params(cr);
        if (rc == 0u) rc = sx_tx_common(buf, len, cr);
    }

    /* Restore the configured base modulation profile and continuous RX
     * after either success or failure. Do not overwrite a completed TX
     * (rc == 0) with a post-TX restore/RX error, otherwise callers treat
     * an already-transmitted frame as unsent. */
    if (sx_set_standby() == 0u && cr != base_cr) {
        (void)sx_apply_mod_params(base_cr);
    }
    (void)sx1262_set_rx();
    return rc;
}

i32 sx1262_poll_rx(u8 *buf, u32 max_len, i8 *out_snr, u8 *out_rssi) {
    if (sx_needs_reinit != 0u) {
        u32 (*ms_fn)(void) = (u32 (*)(void))mc_weak_ptr((void *)hal_millis);
        u32 now = ms_fn ? ms_fn() : 0u;
        if (sx_needs_reinit == 2u && ms_fn && (u32)(now - sx_reinit_ms) < 500u) {
            return -3;
        }
        sx_needs_reinit = 0u;
        sx_initialized  = 0u;
        RadioParams saved = sx_cfg;
        (void)sx1262_init(&saved);
        if (sx_initialized == 0u) {
            /* Keep self-heal armed with 500 ms backoff so a transient SPI/power
             * dip never permanently bricks RX until reboot. */
            sx_needs_reinit = 2u;
            sx_reinit_ms    = ms_fn ? ms_fn() : 0u;
            return -3;
        }
    }

    u16 irq = 0u;
    u8  st  = 0u;
    if (sx_get_irq_ex(&irq, &st) != 0u) return -3;

    /* Dead SPI bus / chip powered down or asleep (MISO stuck 0x00 or 0xFF):
     * check BEFORE RX_DONE so MISO stuck HIGH (0xFF/0xFFFF) is not misread as
     * RX_DONE | CRC_ERR. Attempt full re-init if currently initialized; if that
     * fails transiently, arm throttled 500 ms self-heal retries. */
    if (st == 0x00u || st == 0xFFu) {
        if (sx_initialized != 0u) {
            sx_initialized = 0u;
            RadioParams saved = sx_cfg;
            (void)sx1262_init(&saved);
            if (sx_initialized == 0u) {
                u32 (*ms_fn)(void) = (u32 (*)(void))mc_weak_ptr((void *)hal_millis);
                sx_needs_reinit = 2u;
                sx_reinit_ms    = ms_fn ? ms_fn() : 0u;
            }
        }
        return -3;
    }

    if ((irq & SX1262_IRQ_RX_DONE) == 0u) {
        if (irq & SX1262_IRQ_CRC_ERR) {
            sx_clear_irq(SX1262_IRQ_ALL);
            sx_reset_rx_activity();
            return -1;
        }
        if (irq & SX1262_IRQ_TIMEOUT) {
            sx_clear_irq(SX1262_IRQ_ALL);
            sx1262_set_rx();
            return 0;
        }
        if (irq & SX1262_IRQ_HEADER_ERR) {
            /* Clear stray noise header error without counting rx_err or aborting RX. */
            sx_clear_irq(SX1262_IRQ_DETECT_BITS);
            sx_reset_rx_activity();
        }
        /* Self-heal if SX1262 unexpectedly fell back to STDBY_RC(2)/STDBY_XOSC(3)
         * while continuous RX should be active:
         * - If PacketType is still LoRa (0x01), simply re-arm continuous RX.
         * - If PacketType reset out of LoRa (e.g. 0x00 GFSK after brownout/POR),
         *   perform a full sx1262_init() to restore TCXO, freq, LoRa mode & patches. */
        u8 cm = sx_status_chip_mode(st);
        if (sx_initialized != 0u && (cm == 2u || cm == 3u)) {
            u8 ptype = 0xFFu;
            if (sx_cmd_read(SX1262_CMD_GET_PACKET_TYPE, 0, 0u, &ptype, 1u) != 0u ||
                ptype != 0x01u) {
                sx_initialized = 0u;
                RadioParams saved = sx_cfg;
                (void)sx1262_init(&saved);
                if (sx_initialized == 0u) {
                    u32 (*ms_fn)(void) = (u32 (*)(void))mc_weak_ptr((void *)hal_millis);
                    sx_needs_reinit = 2u;
                    sx_reinit_ms    = ms_fn ? ms_fn() : 0u;
                }
            } else {
                (void)sx1262_set_rx();
            }
        }
        return 0;
    }

    sx_clear_irq(SX1262_IRQ_ALL);
    sx_reset_rx_activity();

    /* RadioLib SX126x.cpp:552: a stale HEADER_ERR must not discard a subsequent valid RX_DONE. */
    if ((irq & SX1262_IRQ_CRC_ERR) ||
        ((irq & SX1262_IRQ_HEADER_ERR) && !(irq & SX1262_IRQ_HEADER_VALID))) {
        return -1;
    }

    /* v1.19 (#3739): reject LoRa packets whose explicit header says CRC=0 */
    u8 hcrc = 0u;
    if (sx_read_reg(SX1262_REG_RX_HEADER_CRC, &hcrc, 1u) != 0u) return -1;
    if ((hcrc & 0x10u) == 0u) return -1;

    u8 bst[2] = { 0u, 0u };
    if (sx_cmd_read(SX1262_CMD_GET_RX_BUFFER_STATUS, 0, 0u, bst, 2u) != 0u) return 0;
    u32 pkt_len = bst[0];
    u8  rx_ptr  = bst[1];
    if (pkt_len == 0u) return 0;
    if (pkt_len > max_len) return -2;

    if (sx_cmd_read(SX1262_CMD_READ_BUFFER, &rx_ptr, 1u, buf, pkt_len) != 0u) return -1;

    u8 pst[3] = { 0u, 0u, 0u };
    if (sx_cmd_read(SX1262_CMD_GET_PACKET_STATUS, 0, 0u, pst, 3u) != 0u) return -1;
    if (out_rssi) *out_rssi = (u8)(pst[0] >> 1);
    if (out_snr)  *out_snr  = (i8)pst[1];
    return (i32)pkt_len;
}

u32 sx1262_cad(void) {
    if (sx_set_standby() != 0u) return 1u;

    u32 sf = sx_cfg.sf;
    if (sf < 5u)  sf = 5u;
    if (sf > 12u) sf = 12u;
    u8 det_peak = k_sx_cad_det_peak[sf - 5u];
    /* 4 symbols (0x02) + Semtech AN1200.48 detPeak + detMin=10, exit to STDBY_RC */
    u8 cp[7] = { 0x02u, det_peak, 10u, 0u, 0u, 0u, 0u };
    if (sx_cmd(SX1262_CMD_SET_CAD_PARAMS, cp, 7u) != 0u) return 1u;
    if (sx_set_irq(SX1262_IRQ_CAD_DONE | SX1262_IRQ_CAD_DETECTED,
                   SX1262_IRQ_CAD_DONE) != 0u) return 1u;
    if (sx_clear_irq(SX1262_IRQ_ALL) != 0u) return 1u;

    hal_radio_fem_mode(1u);
    if (sx_cmd(SX1262_CMD_SET_CAD, 0, 0u) != 0u) return 1u;

    void (*wdt)(void)   = (void (*)(void))mc_weak_ptr(hal_wdt_feed);
    void (*ble)(u32)    = (void (*)(u32))mc_weak_ptr(hal_ble_poll);
    u32  (*ms_fn)(void) = (u32 (*)(void))mc_weak_ptr(hal_millis);
    u32  (*irq_fn)(void)= (u32 (*)(void))mc_weak_ptr(hal_radio_irq);
    u32 to_ms = sx1262_cad_timeout_ms(&sx_cfg);
    u32 t_start     = ms_fn ? ms_fn() : 0u;
    u32 t_tick      = t_start;
    u32 t_spi       = t_start;
    u32 stale_iters = 0u;
    u16 irq         = 0u;
    for (u32 i = 0u; ; i++) {
        u32 now = ms_fn ? ms_fn() : i;
        if (!irq_fn || irq_fn() != 0u || (ms_fn && (u32)(now - t_spi) >= 4u)) {
            t_spi = now;
            if (sx_get_irq(&irq) != 0u) { irq = 0u; break; }
            if (irq & SX1262_IRQ_CAD_DONE) break;
        }
        if (ms_fn) {
            if ((u32)(now - t_start) >= to_ms) break;
            if (now != t_tick) {
                t_tick      = now;
                stale_iters = 0u;
                if (wdt) wdt();
                /* Keep the cooperative BLE controller and the Wi-Fi/BLE TDM moving
                 * during the CAD wait (same as the TX wait). */
                if (ble) ble(now);
            } else if (++stale_iters >= 2000000u) {
                break;
            }
            if (!irq_fn) hal_delay_ms(1u);
        } else {
            if (ble) ble(0u);
            hal_delay_ms(1u);
            if (i >= to_ms) break;
        }
    }

    sx1262_set_rx();
    return ((irq & SX1262_IRQ_CAD_DONE) && !(irq & SX1262_IRQ_CAD_DETECTED)) ? 0u : 1u;
}

i32 sx1262_get_rssi_inst(void) {
    if (!sx_initialized) return 0;
    u8 raw = 0u;
    if (sx_cmd_read(SX1262_CMD_GET_RSSI_INST, 0, 0u, &raw, 1u) != 0u) return 0;
    if (raw == 0u || raw == 0xFFu) return 0;
    return -(i32)(raw >> 1);
}

/* Non-invasive packet-in-flight detector (matches CustomSX1262.h:108-149 & sx1262.rs:516-558).
 * Never leaves continuous RX; auto-expires stale PREAMBLE_DETECTED / HEADER_VALID IRQs. */
static u32 sx_rx_activity(u16 irq, u32 now_ms) {
    u32 preamble = (irq & SX1262_IRQ_PREAMBLE_DETECTED) ? 1u : 0u;
    u32 header   = (irq & SX1262_IRQ_HEADER_VALID)      ? 1u : 0u;

    if (irq & SX1262_IRQ_HEADER_ERR) {
        (void)sx_clear_irq(SX1262_IRQ_DETECT_BITS);
        sx_reset_rx_activity();
        return 0u;
    }
    if (!header && sx_header_seen) {
        sx_reset_rx_activity();
        return 0u;
    }
    if (header) {
        if (!sx_header_seen) {
            sx_header_seen    = 1u;
            sx_activity_at_ms = now_ms;
            sx_activity_valid = 1u;
        }
        if (sx_activity_valid && (u32)(now_ms - sx_activity_at_ms) > sx_max_payload_ms) {
            (void)sx_clear_irq(SX1262_IRQ_DETECT_BITS);
            sx_reset_rx_activity();
            return 0u;
        }
        return 1u;
    }
    if (preamble) {
        if (!sx_activity_valid) {
            sx_activity_at_ms = now_ms;
            sx_activity_valid = 1u;
        }
        if ((u32)(now_ms - sx_activity_at_ms) > sx_preamble_ms) {
            (void)sx_clear_irq(SX1262_IRQ_PREAMBLE_DETECTED);
            sx_activity_valid = 0u;
            return 0u;
        }
        return 1u;
    }
    sx_reset_rx_activity();
    return 0u;
}

u32 sx1262_is_receiving(u32 now_ms) {
    if (!sx_initialized) return 0u;
    u16 irq;
    return sx_get_irq(&irq) == 0u ? sx_rx_activity(irq, now_ms) : 0u;
}

/* Unlike an LBT check, an unreadable IRQ or unconsumed packet must not
 * count as a quiet sample. Leave completion/error IRQs for the RX poll. */
i32 sx1262_idle_rssi(u32 now_ms) {
    u16 irq;
    if (!sx_initialized || sx_get_irq(&irq) != 0u ||
        (irq & (SX1262_IRQ_RX_DONE | SX1262_IRQ_CRC_ERR | SX1262_IRQ_TIMEOUT)) ||
        sx_rx_activity(irq, now_ms)) return 0;
    return sx1262_get_rssi_inst();
}

/* Non-invasive LBT check for DIRECT resends (PR #2670): stays in continuous RX
 * so downstream forwarding echoes are never missed. Uses auto-expiring
 * sx1262_is_receiving() plus live RSSI >= noise_floor + 12 dB. */
u32 sx1262_channel_active(i16 noise_floor_dbm) {
    if (!sx_initialized) return 0u;
    u32 (*ms_fn)(void) = (u32 (*)(void))mc_weak_ptr(hal_millis);
    if (sx1262_is_receiving(ms_fn ? ms_fn() : 0u) != 0u) {
        return 1u;
    }
    i32 rssi = sx1262_get_rssi_inst();
    if (rssi < 0 && rssi >= (i32)noise_floor_dbm + 12) {
        return 1u;
    }
    return 0u;
}

/* True SX1262 AGC reset (matches meshcore-dev SX126xReset.h & meshcore_rust sx1262.rs:616-640):
 * warm sleep powers down the analog front end, NSS wake + full calibrate + image cal + RX settings. */
void sx1262_agc_reset(void) {
    if (!sx_initialized) return;
    u32 (*ms_fn)(void) = (u32 (*)(void))mc_weak_ptr(hal_millis);
    if (sx1262_is_receiving(ms_fn ? ms_fn() : 0u) != 0u) return;

    if (sx_set_standby() != 0u) goto agc_fail;
    u8 warm = 0x04u; /* warm-start sleep: configuration retained, analog front end powered down */
    if (sx_cmd(SX1262_CMD_SET_SLEEP, &warm, 1u) != 0u) goto agc_fail;
    hal_delay_ms(2u);

    /* NSS low pulse via GetStatus (0xC0) wakes SX1262 from warm sleep */
    sx_tx_buf[0] = 0xC0u;
    sx_tx_buf[1] = 0x00u;
    hal_spi_xfer(sx_tx_buf, sx_rx_buf, 2u);
    sx_mem_barrier();
    if (sx_wait_busy() != 0u) goto agc_fail;

    u8 stdby_rc = 0x00u;
    u8 z2[2] = { 0u, 0u };
    if (sx_cmd_raw(SX1262_CMD_SET_STANDBY, &stdby_rc, 1u) != 0u) goto agc_fail;
    u8 cal = 0x7Fu;
    if (sx_cmd_raw(SX1262_CMD_CALIBRATE, &cal, 1u) != 0u) goto agc_fail;
    hal_delay_ms(5u);
    if (sx_wait_busy() != 0u) goto agc_fail;
    if (sx_cmd_raw(SX1262_CMD_CLEAR_DEVICE_ERRORS, z2, 2u) != 0u) goto agc_fail;
    if (sx_cmd_raw(SX1262_CMD_SET_STANDBY, &stdby_rc, 1u) != 0u) goto agc_fail;
    if (sx_calibrate_image(sx_cfg.freq_hz) != 0u) goto agc_fail;
    u8 dio2_sw = (sx_cfg.flags & 0x10u) ? 0x00u : 0x01u;
    if (sx_cmd(SX1262_CMD_SET_DIO2_RF_SWITCH, &dio2_sw, 1u) != 0u) goto agc_fail;
    u8 rxg = (sx_cfg.flags & 0x01u) ? 0x96u : 0x94u;
    if (sx_write_reg(SX1262_REG_RX_GAIN, &rxg, 1u) != 0u) goto agc_fail;
    if (sx_cfg.flags & 0x04u) {
        if (sx_modify_reg(SX1262_REG_HELTEC_V4_PATCH, 0x01u, 0x00u) != 0u) goto agc_fail;
    }
    if (sx_fix_sensitivity() != 0u) goto agc_fail;
    if (sx_set_rx_verified() != 0u) goto agc_fail;
    return;

agc_fail:
    /* Clear sx_initialized and arm one-shot self-heal in sx1262_poll_rx() (M4). */
    sx_initialized  = 0u;
    sx_needs_reinit = 1u;
}

u32 sx1262_sleep(void) {
    sx_initialized  = 0u;
    sx_needs_reinit = 0u;
    (void)sx_set_standby();
    hal_radio_fem_mode(0u);
    (void)sx_clear_irq(SX1262_IRQ_ALL);
    u8 cfg = 0x00u; /* cold-start sleep, RTC wakeup disabled (~160 nA) */
    return sx_cmd(SX1262_CMD_SET_SLEEP, &cfg, 1u);
}
