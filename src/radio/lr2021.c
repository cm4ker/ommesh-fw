/* ============================================================================
 * MeshCore Freestanding C — Semtech LR2021 LoRa Radio Driver
 * Replaces arch/rv32/radio/lr2021.S.
 * ============================================================================ */
#include "mc_radio.h"

extern u32 hal_millis(void) __attribute__((weak));

#define LR_IRQ_PREAMBLE_DET    (1u << 5)
#define LR_IRQ_HEADER_VALID    (1u << 6)
#define LR_IRQ_CAD_DETECTED    (1u << 7)
#define LR_IRQ_HDR_CRC_ERR     (1u << 9)
#define LR_IRQ_RX_DONE         (1u << 18)
#define LR_IRQ_TX_DONE         (1u << 19)
#define LR_IRQ_CAD_DONE        (1u << 20)
#define LR_IRQ_TIMEOUT         (1u << 21)
#define LR_IRQ_CRC_ERROR       (1u << 22)

#define LR_IRQ_DIO_PIN         11u
#define LR_DIO_FUNC_IRQ_PD     0x11u
#define LR_STANDBY_RC          0x00u
#define LR_FALLBACK_STBY_RC    0x01u
#define LR_PACKET_TYPE_LORA    0x00u
#define LR_CALIBRATE_ALL       0x6Fu
#define LR_SYNC_WORD_PRIVATE   0x12u
#define LR_PA_RAMP_48U         0x05u
#define LR_PA_HF_DC_UNUSED     0x10u
#define LR_RX_BOOST_LEVEL      7u
#define LR_ERR_CALIBRATION     0xFCF8u
#define LR_ERR_SRC_SATURATION  (1u << 14)

static const u8 k_pa_table_lf[32][3] = {
    {1,1,8},  {2,2,1},  {2,2,3},  {2,2,5},  {1,2,13}, {2,1,13}, {2,2,11}, {2,2,13},
    {3,1,12}, {1,1,18}, {1,1,20}, {1,1,23}, {1,1,27}, {1,1,33}, {1,2,26}, {1,2,31},
    {1,3,27}, {1,1,37}, {1,2,40}, {2,1,38}, {2,2,39}, {2,4,40}, {2,7,41}, {3,2,39},
    {3,3,39}, {3,6,38}, {4,3,37}, {4,5,37}, {4,7,38}, {5,3,37}, {5,6,37}, {6,7,35}
};

static const u8 k_cad_det_peak[8] = { 56, 56, 56, 58, 58, 60, 64, 68 };

static const struct { u32 hz; u8 code; } k_bw_table[12] = {
    {   31250u, 0x02u }, {   41670u, 0x0Au }, {   62500u, 0x03u }, {   83340u, 0x0Bu },
    {  101563u, 0x0Cu }, {  125000u, 0x04u }, {  203125u, 0x0Du }, {  250000u, 0x05u },
    {  406250u, 0x0Eu }, {  500000u, 0x06u }, {  812500u, 0x0Fu }, { 1000000u, 0x07u }
};

static const u8 k_sf6_legacy_off[11] = {
    0xF3u, 0x0Au, 0x14u,
    0x00u, 0x0Cu, 0x00u, 0x00u,
    0x00u, 0x00u, 0x00u, 0x00u
};

static RadioParams lr_cfg;
static u32         lr_lbt_act_ms;
static u16         lr_lbt_pre_ms = 64u;
static u16         lr_lbt_pkt_ms = 3000u;
static u8          lr_lbt_hdr;
static u32         lr_cal_freq_hz;
static u8          lr_initialized;
static u8          lr_tx_buf[264] __attribute__((aligned(4)));
static u8          lr_rx_buf[264] __attribute__((aligned(4)));

static u32 lr_wait_busy(u32 timeout_ms) {
    for (;;) {
        if (hal_radio_busy() == 0u) return 0u;
        if (timeout_ms == 0u) return 1u;
        hal_delay_ms(1u);
        timeout_ms--;
    }
}

static u32 lr_write(u16 cmd, const u8 *args, u32 len) {
    if (lr_wait_busy(50u) != 0u) return 1u;
    lr_tx_buf[0] = (u8)(cmd >> 8);
    lr_tx_buf[1] = (u8)(cmd & 0xFFu);
    if (len > 0u && args) memcpy(lr_tx_buf + 2u, args, len);
    hal_spi_xfer(lr_tx_buf, 0, len + 2u);
    return 0u;
}

static u32 lr_read(u16 cmd, const u8 *args, u32 arg_len, u8 *out, u32 out_len) {
    u32 err = lr_write(cmd, args, arg_len);
    if (err != 0u) return err;
    if (lr_wait_busy(50u) != 0u) return 1u;

    memset(lr_tx_buf, 0, out_len + 2u);
    hal_spi_xfer(lr_tx_buf, lr_rx_buf, out_len + 2u);
    if (lr_rx_buf[0] == 0x00u || lr_rx_buf[0] == 0xFFu) return 2u;
    if (out_len > 0u && out) memcpy(out, lr_rx_buf + 2u, out_len);
    return 0u;
}

static u32 lr_read_irq_status(u32 *out) {
    if (lr_wait_busy(50u) != 0u) return 1u;
    memset(lr_tx_buf, 0, 6u);
    hal_spi_xfer(lr_tx_buf, lr_rx_buf, 6u);
    *out = mc_rd_be32(lr_rx_buf + 2u);
    return 0u;
}

static u32 lr_irq_status(void) {
    u32 irq = 0u;
    (void)lr_read_irq_status(&irq);
    return irq;
}

static u32 lr_clear_irq(u32 mask) {
    u8 p[4];
    mc_wr_be32(p, mask);
    return lr_write(LR2021_CMD_CLEAR_IRQ, p, 4u);
}

static u32 lr_set_irq(u32 mask) {
    u8 p[5];
    p[0] = LR_IRQ_DIO_PIN;
    mc_wr_be32(p + 1u, mask);
    return lr_write(LR2021_CMD_SET_DIO_IRQ_CONFIG, p, 5u);
}

static u32 lr_standby(void) {
    u8 nop[2] = { 0u, 0u };
    hal_spi_xfer(nop, 0, 2u);
    u8 mode = LR_STANDBY_RC;
    return lr_write(LR2021_CMD_SET_STANDBY, &mode, 1u);
}

static u32 lr_set_pkt_params(u8 payload_len) {
    u16 pre = lr_cfg.preamble_len;
    if (pre == 0u) pre = (lr_cfg.sf <= 8u) ? 32u : 16u;
    u8 p[4] = { (u8)(pre >> 8), (u8)(pre & 0xFFu), payload_len, 0x02u };
    return lr_write(LR2021_CMD_SET_LORA_PKT_PARAMS, p, 4u);
}

static u32 lr_select_bw(u32 bw_hz, u8 *out_code) {
    u32 best_diff = 0xFFFFFFFFu;
    u32 best_hz   = 62500u;
    u8  best_code = 0x03u;
    for (u32 i = 0; i < 12u; i++) {
        u32 hz   = k_bw_table[i].hz;
        u32 diff = (hz >= bw_hz) ? (hz - bw_hz) : (bw_hz - hz);
        if (diff < best_diff) {
            best_diff = diff;
            best_hz   = hz;
            best_code = k_bw_table[i].code;
        }
    }
    if (out_code) *out_code = best_code;
    return best_hz;
}

u32 lr2021_cad_timeout_ms(const RadioParams *cfg) {
    u32 sf = 8u, bw = 62500u;
    if (cfg) {
        sf = cfg->sf;
        if (sf < 5u)  sf = 5u;
        if (sf > 12u) sf = 12u;
        if (cfg->bw_hz != 0u) bw = lr_select_bw(cfg->bw_hz, 0);
    }
    return mc_udiv32(3000u << sf, bw) + 20u;
}

u32 lr2021_init(const RadioParams *cfg) {
    if (!cfg) return 3u;
    memcpy(&lr_cfg, cfg, sizeof(lr_cfg));
    lr_cal_freq_hz = 0u;

    hal_radio_reset(0u);
    hal_delay_ms(10u);
    hal_radio_reset(1u);
    hal_delay_ms(300u);
    u32 err = lr_wait_busy(3000u);
    if (err != 0u) return err;

    u8 ver[2] = { 0u, 0u };
    err = lr_read(LR2021_CMD_GET_VERSION, 0, 0u, ver, 2u);
    if (err != 0u) return err;
    if (ver[0] != 0x01u) return 2u;

    if ((err = lr_standby()) != 0u) return err;

    if (lr_cfg.flags & 0x02u) {
        u8 tcxo[5] = { 0x02u, 0u, 0u, 0u, 164u };
        if ((err = lr_write(LR2021_CMD_SET_TCXO_MODE, tcxo, 5u)) != 0u) return err;
    } else {
        /* Passive 32 MHz crystal (Core2021-HF: 10 pF XTAL + external 12 pF caps C1/C2):
         * trim internal XTA/XTB foot capacitance to 0x02 (~12.2 pF vs ~21 pF reset default)
         * so total CL lands dead-center (~0 ppm vs -18.4 ppm untrimmed), and enable relative
         * intra-packet temperature compensation for long +22 dBm TX frames. */
        u8 xosc[3] = { 0x02u, 0x02u, 0x00u };
        if ((err = lr_write(LR2021_CMD_SET_XOSC_CP_TRIM, xosc, 3u)) != 0u) return err;
        u8 tcomp = 0x01u; /* TEMP_COMP_RELATIVE */
        if ((err = lr_write(LR2021_CMD_SET_TEMP_COMP_CFG, &tcomp, 1u)) != 0u) return err;
    }

    u8 fb = LR_FALLBACK_STBY_RC;
    if ((err = lr_write(LR2021_CMD_SET_FALLBACK_MODE, &fb, 1u)) != 0u) return err;
    if ((err = lr_clear_irq(0xFFFFFFFFu)) != 0u) return err;

    u8 dio[2] = { LR_IRQ_DIO_PIN, LR_DIO_FUNC_IRQ_PD };
    if ((err = lr_write(LR2021_CMD_SET_DIO_FUNCTION, dio, 2u)) != 0u) return err;

    u8 cal = LR_CALIBRATE_ALL;
    if ((err = lr_write(LR2021_CMD_CALIBRATE, &cal, 1u)) != 0u) return err;
    hal_delay_ms(5u);
    if ((err = lr_wait_busy(200u)) != 0u) return err;

    u8 ebuf[2] = { 0u, 0u };
    if ((err = lr_read(LR2021_CMD_GET_ERRORS, 0, 0u, ebuf, 2u)) != 0u) return err;
    if ((ebuf[0] | ebuf[1]) != 0u) {
        if ((err = lr_write(LR2021_CMD_CLEAR_ERRORS, 0, 0u)) != 0u) return err;
    }

    u8 pt = LR_PACKET_TYPE_LORA;
    if ((err = lr_write(LR2021_CMD_SET_PACKET_TYPE, &pt, 1u)) != 0u) return err;
    if ((err = lr_write(LR2021_CMD_WRITE_REG_MEM_MASK32, k_sf6_legacy_off, 11u)) != 0u) return err;

    /* Front-end image calibration (up to 10 retries on SRC_SATURATION) */
    u32 fe_val = mc_udiv32(lr_cfg.freq_hz + 2000000u, 4000000u);
    if (lr_cfg.freq_hz > 1500000000u) fe_val |= 0x8000u;
    u32 fe_ok = 0u;
    for (u32 tries = 0; tries < 10u; tries++) {
        u8 fep[6] = { (u8)(fe_val >> 8), (u8)(fe_val & 0xFFu), 0u, 0u, 0u, 0u };
        if ((err = lr_write(LR2021_CMD_CALIB_FRONT_END, fep, 6u)) != 0u) return err;
        if ((err = lr_wait_busy(200u)) != 0u) return err;
        if ((err = lr_read(LR2021_CMD_GET_ERRORS, 0, 0u, ebuf, 2u)) != 0u) return err;
        u16 errs = (u16)(((u16)ebuf[0] << 8) | ebuf[1]);
        if ((errs & LR_ERR_CALIBRATION) == 0u) { fe_ok = 1u; break; }
        lr_write(LR2021_CMD_CLEAR_ERRORS, 0, 0u);
        if ((errs & LR_ERR_SRC_SATURATION) == 0u) break;
    }
    if (!fe_ok) return 5u;
    lr_cal_freq_hz = lr_cfg.freq_hz;

    u8 fb4[4];
    mc_wr_be32(fb4, lr_cfg.freq_hz);
    if ((err = lr_write(LR2021_CMD_SET_RF_FREQUENCY, fb4, 4u)) != 0u) return err;

    u8 bwc  = 0u;
    u32 eff_bw = lr_select_bw(lr_cfg.bw_hz, &bwc);
    lr_cfg.bw_hz = eff_bw;
    u8 sf   = lr_cfg.sf;
    u8 ldro = (((1u << sf) * 125u) >= (eff_bw << 1)) ? 1u : 0u;
    u8 cr   = lr_cfg.cr;
    if (cr < 5u) cr = 5u;
    if (cr > 8u) cr = 8u;
    u8 mod[2] = { (u8)((sf << 4) | bwc), (u8)(((cr - 4u) << 4) | ldro) };
    if ((err = lr_write(LR2021_CMD_SET_LORA_MOD_PARAMS, mod, 2u)) != 0u) return err;

    u8 sw = LR_SYNC_WORD_PRIVATE;
    if ((err = lr_write(LR2021_CMD_SET_LORA_SYNCWORD, &sw, 1u)) != 0u) return err;
    if ((err = lr_set_pkt_params(255u)) != 0u) return err;

    i8 pwr = lr_cfg.tx_power;
    if (pwr < -9) pwr = -9;
    if (pwr > 22) pwr = 22;
    const u8 *pe = k_pa_table_lf[pwr + 9];
    u8 pac[3] = { 0x00u, (u8)((pe[0] << 4) | (pe[1] & 0x0Fu)), LR_PA_HF_DC_UNUSED };
    if ((err = lr_write(LR2021_CMD_SET_PA_CONFIG, pac, 3u)) != 0u) return err;
    u8 txp[2] = { pe[2], LR_PA_RAMP_48U };
    if ((err = lr_write(LR2021_CMD_SET_TX_PARAMS, txp, 2u)) != 0u) return err;

    lr_initialized = 1u;

    /* Software-LBT stale timeouts derived from the configured modulation. */
    {
        u32 bw = lr_cfg.bw_hz ? lr_cfg.bw_hz : 62500u;
        u32 sf = lr_cfg.sf;
        if (sf < 5u) sf = 5u;
        if (sf > 12u) sf = 12u;
        u32 tsym_ms = mc_udiv32((1u << sf) * 1000u, bw);
        if (tsym_ms == 0u) tsym_ms = 1u;
        u32 pre = (u32)lr_cfg.preamble_len + 8u;
        u32 pre_ms = pre * tsym_ms;
        if (pre_ms > 4000u) pre_ms = 4000u;
        u32 pkt_ms = mc_radio_airtime_ms(&lr_cfg, 255u);
        if (pkt_ms > 60000u) pkt_ms = 60000u;
        if (pkt_ms < pre_ms) pkt_ms = pre_ms + 1000u;
        if (pkt_ms > 60000u) pkt_ms = 60000u;
        lr_lbt_pre_ms = (u16)pre_ms;
        lr_lbt_pkt_ms = (u16)pkt_ms;
    }
    return lr2021_set_rx();
}

u32 lr2021_set_rx(void) {
    lr_lbt_act_ms = 0u;
    lr_lbt_hdr = 0u;
    hal_radio_fem_mode(1u);
    u32 err = lr_standby();
    if (err != 0u) return err;
    /* Clear RX FIFO in STDBY so stale bytes from prior/partial frames never desync READ_RX_FIFO */
    if ((err = lr_write(LR2021_CMD_CLEAR_RX_FIFO, 0, 0u)) != 0u) return err;

    u8 rxp[2] = { 0x00u, (lr_cfg.flags & 0x01u) ? LR_RX_BOOST_LEVEL : 0u };
    if ((err = lr_write(LR2021_CMD_SET_RX_PATH, rxp, 2u)) != 0u) return err;
    /* Enable only RX_DONE | CRC_ERROR | TIMEOUT on DIO11 (do NOT enable HDR_CRC_ERR:
     * spurious noise preambles fire HDR_CRC_ERR continuously in continuous-RX mode). */
    if ((err = lr_set_irq(LR_IRQ_RX_DONE | LR_IRQ_CRC_ERROR | LR_IRQ_TIMEOUT)) != 0u) return err;
    if ((err = lr_clear_irq(0xFFFFFFFFu)) != 0u) return err;
    if ((err = lr_set_pkt_params(255u)) != 0u) return err;

    u8 cont[3] = { 0xFFu, 0xFFu, 0xFFu };
    return lr_write(LR2021_CMD_SET_RX, cont, 3u);
}

u32 lr2021_tx(const u8 *buf, u32 len) {
    if (!buf || len == 0u || len > 255u) return 3u;
    u32 err = lr_standby();
    if (err != 0u) return err;
    if ((err = lr_write(LR2021_CMD_CLEAR_TX_FIFO, 0, 0u)) != 0u) return err;

    hal_radio_fem_mode(2u);
    if ((err = lr_set_pkt_params((u8)len)) != 0u) return err;
    if ((err = lr_set_irq(LR_IRQ_TX_DONE | LR_IRQ_TIMEOUT)) != 0u) return err;
    if ((err = lr_wait_busy(50u)) != 0u) return err;

    lr_tx_buf[0] = 0x00u;
    lr_tx_buf[1] = 0x02u; /* WRITE_TX_FIFO */
    memcpy(lr_tx_buf + 2u, buf, len);
    hal_spi_xfer(lr_tx_buf, 0, len + 2u);

    if ((err = lr_clear_irq(0xFFFFFFFFu)) != 0u) return err;
    /* Software deadline from the actual airtime (Rust ref: airtime*3/2 + 100 ms);
     * the old fixed 5000 ms aborted any frame with airtime > 5 s. */
    u32 tx_to_ms = mc_radio_airtime_ms(&lr_cfg, len);
    if (tx_to_ms == 0u) tx_to_ms = 1000u;
    tx_to_ms += (tx_to_ms >> 1) + 100u;
    if (tx_to_ms > 240000u) tx_to_ms = 240000u;
    u8 z3[3] = { 0u, 0u, 0u };
    if ((err = lr_write(LR2021_CMD_SET_TX, z3, 3u)) != 0u) return err;
    u32 (*millis)(void) = (u32 (*)(void))mc_weak_ptr(hal_millis);
    u32 start_ms = millis ? millis() : 0u;
    if ((err = lr_wait_busy(50u)) != 0u) return err;

    u32 irq = 0u;
    u32 guard_ms = tx_to_ms + 100u;
    /* IRQ polling can itself wait on BUSY. Use elapsed time on boards;
     * keep a bounded fallback when the clock is missing or stalled. */
    for (u32 i = 0u; i < 300000u; i++) {
        irq = lr_irq_status();
        if (irq & (LR_IRQ_TX_DONE | LR_IRQ_TIMEOUT)) break;
        if ((millis ? (u32)(millis() - start_ms) : i) >= guard_ms) break;
        hal_delay_ms(1u);
    }

    lr_clear_irq(0xFFFFFFFFu);
    lr_standby();
    hal_radio_fem_mode(1u);
    return (irq & LR_IRQ_TX_DONE) ? 0u : 4u;
}

i32 lr2021_poll_rx(u8 *buf, u32 max_len, i8 *out_snr, u8 *out_rssi) {
    u32 irq = lr_irq_status();
    if ((irq & LR_IRQ_RX_DONE) == 0u) {
        if (irq & LR_IRQ_CRC_ERROR) {
            lr_clear_irq(0xFFFFFFFFu);
            lr2021_set_rx();
            return -1;
        }
        /* Spurious HDR_CRC_ERR without RX_DONE: clear silently without aborting continuous RX! */
        if (irq & LR_IRQ_HDR_CRC_ERR) {
            lr_clear_irq(LR_IRQ_HDR_CRC_ERR);
        }
        if (irq & LR_IRQ_TIMEOUT) {
            lr_clear_irq(LR_IRQ_TIMEOUT);
            lr2021_set_rx();
        }
        return 0;
    }

    if ((irq & (LR_IRQ_CRC_ERROR | LR_IRQ_HDR_CRC_ERR)) || !(irq & LR_IRQ_HEADER_VALID)) {
        lr_clear_irq(0xFFFFFFFFu);
        lr2021_set_rx();
        return -1;
    }

    u8 len2[2] = { 0u, 0u };
    if (lr_read(LR2021_CMD_GET_RX_PKT_LENGTH, 0, 0u, len2, 2u) != 0u) {
        lr2021_set_rx();
        return -1;
    }
    u32 pkt_len = ((u32)len2[0] << 8) | len2[1];
    if (pkt_len > 255u) pkt_len = 255u;
    if (pkt_len > max_len) pkt_len = max_len;

    if (lr_wait_busy(50u) != 0u) {
        lr2021_set_rx();
        return -1;
    }
    memset(lr_tx_buf, 0, pkt_len + 2u);
    lr_tx_buf[1] = 0x01u; /* READ_RX_FIFO */
    hal_spi_xfer(lr_tx_buf, lr_rx_buf, pkt_len + 2u);
    if (pkt_len > 0u && buf) memcpy(buf, lr_rx_buf + 2u, pkt_len);

    u8 st[6] = { 0 };
    if (lr_read(LR2021_CMD_GET_LORA_PKT_STATUS, 0, 0u, st, 6u) == 0u) {
        if ((st[0] & 0x10u) == 0u) {
            lr2021_set_rx();
            return -1;
        }
        if (out_snr)  *out_snr  = (i8)st[2];
        /* Clamp > 0 dBm close-range wraparound (e.g. 254 -> -1 dBm instead of -254 dBm) */
        if (out_rssi) *out_rssi = (st[3] > 160u) ? 1u : st[3];
    }

    lr2021_set_rx();
    return (i32)pkt_len;
}

u32 lr2021_cad(void) {
    if (lr_standby() != 0u) return 1u;

    u32 sf = lr_cfg.sf;
    if (sf < 5u)  sf = 5u;
    if (sf > 12u) sf = 12u;
    u8 peak = (u8)(k_cad_det_peak[sf - 5u] & 0x7Fu);

    u8 cp[7] = { 2u, 0u, 0u, 0u, 0u, 0u, peak };
    if (lr_write(LR2021_CMD_SET_LORA_CAD_PARAMS, cp, 7u) != 0u) return 1u;
    if (lr_set_irq(LR_IRQ_CAD_DETECTED | LR_IRQ_CAD_DONE) != 0u) return 1u;
    if (lr_clear_irq(0xFFFFFFFFu) != 0u) { lr2021_set_rx(); return 1u; }
    if (lr_write(LR2021_CMD_SET_LORA_CAD, 0, 0u) != 0u) { lr2021_set_rx(); return 1u; }

    u32 rem = lr2021_cad_timeout_ms(&lr_cfg);
    u32 irq = 0u;
    for (;; rem--) {
        irq = lr_irq_status();
        if (irq & LR_IRQ_CAD_DONE) break;
        if (rem == 0u) break;
        hal_delay_ms(1u);
    }

    lr2021_set_rx();
    return ((irq & LR_IRQ_CAD_DONE) && !(irq & LR_IRQ_CAD_DETECTED)) ? 0u : 1u;
}

i32 lr2021_get_rssi_inst(void) {
    if (!lr_initialized) return 0;
    u8 raw[2] = { 0u, 0u };
    if (lr_read(LR2021_CMD_GET_RSSI_INST, 0, 0u, raw, 2u) != 0u) return 0;
    if (raw[0] == 0u || raw[0] == 0xFFu) return 0;
    return -(i32)raw[0];
}

/* Non-invasive LBT check for DIRECT resends (PR #2670): stays in continuous RX. */
u32 lr2021_channel_active(i16 noise_floor_dbm) {
    if (!lr_initialized) return 0u;
    u32 irq = lr_irq_status();
    if ((irq & LR_IRQ_HEADER_VALID) != 0u) {
        return 1u;
    }
    if ((irq & LR_IRQ_PREAMBLE_DET) != 0u) {
        (void)lr_clear_irq(LR_IRQ_PREAMBLE_DET);
        return 1u;
    }
    i32 rssi = lr2021_get_rssi_inst();
    if (rssi < 0 && rssi >= (i32)noise_floor_dbm + 12) {
        return 1u;
    }
    return 0u;
}

u32 lr2021_sleep(void) {
    (void)lr_standby();
    (void)lr_clear_irq(0xFFFFFFFFu);
    u8 cfg = 0x00u; /* cold sleep, no retention, no RTC wake */
    return lr_write(LR2021_CMD_SET_SLEEP, &cfg, 1u);
}

/* ============================================================================
 * Software LBT (upstream MeshCore parity): packet-in-flight detection from the
 * LR2021 IRQ status with modulation-derived stale timeouts.
 * ============================================================================ */
u32 mc_radio_is_receiving(void) {
    u32 irq;
    if (!lr_initialized || lr_read_irq_status(&irq) != 0u) return 1u;
    /* The RX poller owns completed packets and their terminal IRQs. */
    if ((irq & LR_IRQ_RX_DONE) != 0u) return 1u;
    u32 (*ms)(void) = (u32 (*)(void))mc_weak_ptr(hal_millis);
    u32 now = ms ? ms() : 0u;
    if ((irq & LR_IRQ_HDR_CRC_ERR) != 0u) {
        if (lr_clear_irq((LR_IRQ_PREAMBLE_DET | LR_IRQ_HEADER_VALID) | LR_IRQ_HDR_CRC_ERR) != 0u) return 1u;
    } else if ((irq & LR_IRQ_HEADER_VALID) != 0u) {
        if (lr_lbt_hdr != 2u) { lr_lbt_hdr = 2u; lr_lbt_act_ms = now; }
        if ((u32)(now - lr_lbt_act_ms) <= lr_lbt_pkt_ms) return 1u;
        if (lr_clear_irq((LR_IRQ_PREAMBLE_DET | LR_IRQ_HEADER_VALID)) != 0u) return 1u;
    } else if ((irq & LR_IRQ_PREAMBLE_DET) != 0u) {
        if (lr_lbt_hdr != 1u) { lr_lbt_hdr = 1u; lr_lbt_act_ms = now; }
        if ((u32)(now - lr_lbt_act_ms) <= lr_lbt_pre_ms) return 1u;
        if (lr_clear_irq(LR_IRQ_PREAMBLE_DET) != 0u) return 1u;
    }
    lr_lbt_hdr = 0u;
    return 0u;
}

i32 mc_radio_rssi_inst(void) {
    return lr2021_get_rssi_inst();
}
