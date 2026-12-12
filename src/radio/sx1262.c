/* ============================================================================
 * MeshCore Freestanding C — Semtech SX1262 LoRa Radio Driver
 * Replaces arch/{arm,xtensa}/radio/sx1262.S.
 * ============================================================================ */
#include "mc_radio.h"

extern void hal_ble_poll(u32 now_ms) __attribute__((weak));
extern u32  hal_millis(void)         __attribute__((weak));
extern void hal_wdt_feed(void)       __attribute__((weak));

static RadioParams sx_cfg;
static u32         sx_lbt_act_ms;      /* first preamble/header seen (software LBT) */
static u16         sx_lbt_pre_ms = 64u;/* stale timeout while only preamble is seen */
static u16         sx_lbt_pkt_ms = 3000u; /* stale timeout for a full frame */
static u8          sx_lbt_hdr;
static u8          sx_tx_buf[272] __attribute__((aligned(4)));
static u8          sx_rx_buf[272] __attribute__((aligned(4)));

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

static u32 sx_cmd(u8 op, const u8 *args, u32 n) {
    if (sx_wait_busy() != 0u) return 2u;
    sx_tx_buf[0] = op;
    if (n > 0u && args) memcpy(sx_tx_buf + 1u, args, n);
    hal_spi_xfer(sx_tx_buf, sx_rx_buf, n + 1u);
    sx_mem_barrier();
    return 0u;
}

static u32 sx_cmd_read(u8 op, const u8 *args, u32 n_args, u8 *out, u32 n_out) {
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

static u32 sx_write_reg(u16 addr, const u8 *data, u32 len) {
    if (sx_wait_busy() != 0u) return 2u;
    sx_tx_buf[0] = SX1262_CMD_WRITE_REGISTER;
    sx_tx_buf[1] = (u8)(addr >> 8);
    sx_tx_buf[2] = (u8)(addr & 0xFFu);
    if (len > 0u && data) memcpy(sx_tx_buf + 3u, data, len);
    hal_spi_xfer(sx_tx_buf, sx_rx_buf, len + 3u);
    sx_mem_barrier();
    return 0u;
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

static u32 sx_get_irq(u16 *out_irq) {
    u8 b[2] = { 0u, 0u };
    u32 err = sx_cmd_read(SX1262_CMD_GET_IRQ_STATUS, 0, 0u, b, 2u);
    *out_irq = (err == 0u) ? (u16)(((u16)b[0] << 8) | b[1]) : 0u;
    return err;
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

u32 sx1262_cad_timeout_ms(const RadioParams *cfg) {
    u32 eff_bw = sx_select_bw(cfg->bw_hz, 0);
    u32 sf = cfg->sf;
    if (sf < 5u)  sf = 5u;
    if (sf > 12u) sf = 12u;
    u32 num = 3000u << sf; /* max 12,288,000, fits u32 */
    return mc_udiv32(num, eff_bw) + 20u;
}

u32 sx1262_init(const RadioParams *cfg) {
    memcpy(&sx_cfg, cfg, sizeof(sx_cfg));
    if (sx_cfg.sync_word_hi == 0u && sx_cfg.sync_word_lo == 0u) {
        sx_cfg.sync_word_hi = 0x14u;
        sx_cfg.sync_word_lo = 0x24u;
    }
    if (sx_cfg.preamble_len == 0u) {
        sx_cfg.preamble_len = (sx_cfg.sf <= 8u) ? 32u : 16u;
    }

    u32 use_tcxo = (sx_cfg.flags >> 1) & 1u;
    hal_radio_fem_mode(0u);

    for (;;) {
        hal_radio_reset(0u);
        hal_delay_ms(2u);
        hal_radio_reset(1u);
        hal_delay_ms(10u);
        if (sx_wait_busy() != 0u) return 2u;
        if (sx_set_standby() != 0u) return 2u;

        /* Probe sync word at 0x0740..0x0741 (expect 0x1424 or 0x3444) */
        u8 sw[2] = { 0u, 0u };
        if (sx_read_reg(SX1262_REG_SYNC_WORD, sw, 2u) != 0u) return 2u;
        u16 sw16 = (u16)(((u16)sw[0] << 8) | sw[1]);
        if (sw16 != 0x1424u && sw16 != 0x3444u) return 1u;

        u8 z2[2] = { 0u, 0u };
        sx_cmd(SX1262_CMD_CLEAR_DEVICE_ERRORS, z2, 2u);

        if (use_tcxo) {
            u8 tcxo[4] = { 0x02u, 0x00u, 0x01u, 0x40u }; /* 1.8V, 5ms */
            sx_cmd(SX1262_CMD_SET_DIO3_TCXO, tcxo, 4u);
        }

        u8 cal = 0x7Fu;
        if (sx_cmd(SX1262_CMD_CALIBRATE, &cal, 1u) != 0u) return 2u;
        hal_delay_ms(10u);
        if (sx_wait_busy() != 0u) return 2u;

        u8 derr[2] = { 0u, 0u };
        if (sx_cmd_read(SX1262_CMD_GET_DEVICE_ERRORS, 0, 0u, derr, 2u) != 0u) return 2u;
        u16 errs = (u16)(((u16)derr[0] << 8) | derr[1]);
        if ((errs & (1u << 5)) && use_tcxo) {
            use_tcxo = 0u; /* Retry without TCXO on XOSC_START_ERR */
            continue;
        }
        break;
    }

    u8 one = 0x01u;
    if (sx_cmd(SX1262_CMD_SET_REGULATOR_MODE, &one, 1u) != 0u) return 2u;
    if (sx_cmd(SX1262_CMD_SET_DIO2_RF_SWITCH, &one, 1u) != 0u) return 2u;
    if (sx_cmd(SX1262_CMD_SET_PACKET_TYPE,    &one, 1u) != 0u) return 2u;
    u8 z2[2] = { 0u, 0u };
    if (sx_cmd(SX1262_CMD_SET_BUFFER_BASE, z2, 2u) != 0u) return 2u;

    /* CALIBRATE_IMAGE by frequency band */
    u32 f = sx_cfg.freq_hz;
    u8 img[2];
    if      (f > 900000000u) { img[0] = 0xE1u; img[1] = 0xE9u; }
    else if (f > 850000000u) { img[0] = 0xD7u; img[1] = 0xDBu; }
    else if (f > 770000000u) { img[0] = 0xC1u; img[1] = 0xC5u; }
    else if (f > 460000000u) { img[0] = 0x75u; img[1] = 0x81u; }
    else                     { img[0] = 0x6Bu; img[1] = 0x6Fu; }
    if (sx_cmd(SX1262_CMD_CALIBRATE_IMAGE, img, 2u) != 0u) return 2u;
    if (sx_wait_busy() != 0u) return 2u;

    /* SET_RF_FREQUENCY: frf = ((u64)freq_hz << 14) / 15625 */
    u32 frf = (u32)mc_u64_div(((u64)f) << 14, 15625u);
    u8 frf_b[4];
    mc_wr_be32(frf_b, frf);
    if (sx_cmd(SX1262_CMD_SET_RF_FREQUENCY, frf_b, 4u) != 0u) return 2u;

    /* SET_MODULATION_PARAMS using effective Semtech BW (#27) */
    u8 bw_code = 0u;
    u32 eff_bw = sx_select_bw(sx_cfg.bw_hz, &bw_code);
    sx_cfg.bw_hz = eff_bw;
    u8 sf = sx_cfg.sf;
    u8 cr = (u8)(sx_cfg.cr - 4u);
    u8 ldro = ((1000u << sf) >= (eff_bw << 4)) ? 1u : 0u;
    u8 mod[4] = { sf, bw_code, cr, ldro };
    if (sx_cmd(SX1262_CMD_SET_MODULATION_PARAMS, mod, 4u) != 0u) return 2u;

    if (sx_set_pkt_params(255u) != 0u) return 2u;

    /* Errata 15.4: IQ polarity reg 0x0736 |= 0x04 */
    sx_modify_reg(SX1262_REG_IQ_POLARITY, 0x04u, 0x00u);

    /* Sync Word */
    u8 sw[2] = { sx_cfg.sync_word_hi, sx_cfg.sync_word_lo };
    sx_write_reg(SX1262_REG_SYNC_WORD, sw, 2u);

    /* PA config (+22dBm SX1262) & TX params */
    u8 pa[4] = { 0x04u, 0x07u, 0x00u, 0x01u };
    sx_cmd(SX1262_CMD_SET_PA_CONFIG, pa, 4u);

    i8 pwr = sx_cfg.tx_power;
    if (pwr < -9) pwr = -9;
    if (pwr > 22) pwr = 22;
    u8 txp[2] = { (u8)pwr, 0x04u }; /* PA_RAMP_200U */
    sx_cmd(SX1262_CMD_SET_TX_PARAMS, txp, 2u);

    /* OCP 140mA (0x38) & Errata 15.2 TX clamp */
    u8 ocp = 56u;
    sx_write_reg(SX1262_REG_OCP, &ocp, 1u);
    sx_modify_reg(SX1262_REG_TX_CLAMP, 0x1Eu, 0x00u);

    /* RX gain & optional Heltec RX patch */
    u8 rxg = (sx_cfg.flags & 0x01u) ? 0x96u : 0x94u;
    sx_write_reg(SX1262_REG_RX_GAIN, &rxg, 1u);
    if (sx_cfg.flags & 0x04u) {
        sx_modify_reg(SX1262_REG_HELTEC_V4_PATCH, 0x01u, 0x00u);
    }

    /* Software-LBT stale timeouts derived from the configured modulation. */
    {
        u32 bw = sx_cfg.bw_hz ? sx_cfg.bw_hz : 62500u;
        u32 sf = sx_cfg.sf;
        if (sf < 5u) sf = 5u;
        if (sf > 12u) sf = 12u;
        u32 tsym_ms = mc_udiv32((1u << sf) * 1000u, bw);
        if (tsym_ms == 0u) tsym_ms = 1u;
        u32 pre = (u32)sx_cfg.preamble_len + 8u;
        u32 pre_ms = pre * tsym_ms;
        if (pre_ms > 4000u) pre_ms = 4000u;
        u32 pkt_ms = mc_radio_airtime_ms(&sx_cfg, 255u);
        if (pkt_ms > 60000u) pkt_ms = 60000u;
        if (pkt_ms < pre_ms) pkt_ms = pre_ms + 1000u;
        if (pkt_ms > 60000u) pkt_ms = 60000u;
        sx_lbt_pre_ms = (u16)pre_ms;
        sx_lbt_pkt_ms = (u16)pkt_ms;
    }

    return sx1262_set_rx();
}

u32 sx1262_set_rx(void) {
    sx_lbt_act_ms = 0u;
    sx_lbt_hdr = 0u;
    hal_radio_fem_mode(1u);
    if (sx_set_standby() != 0u) return 2u;
    u8 rxg = (sx_cfg.flags & 0x01u) ? 0x96u : 0x94u;
    sx_write_reg(SX1262_REG_RX_GAIN, &rxg, 1u);
    if (sx_set_irq(0x027Eu, 0x0262u) != 0u) return 2u;
    if (sx_clear_irq(SX1262_IRQ_ALL) != 0u) return 2u;
    if (sx_set_pkt_params(255u) != 0u) return 2u;
    u8 cont[3] = { 0xFFu, 0xFFu, 0xFFu };
    return sx_cmd(SX1262_CMD_SET_RX, cont, 3u);
}

u32 sx1262_tx(const u8 *buf, u32 len) {
    if (!buf || len == 0u || len > MC_MAX_TRANS_UNIT) return 1u;

    if (sx_set_standby() != 0u) return 2u;
    if (sx_set_pkt_params((u8)len) != 0u) return 2u;

    if (sx_wait_busy() != 0u) return 2u;
    sx_tx_buf[0] = SX1262_CMD_WRITE_BUFFER;
    sx_tx_buf[1] = 0x00u;
    memcpy(sx_tx_buf + 2u, buf, len);
    hal_spi_xfer(sx_tx_buf, sx_rx_buf, len + 2u);
    sx_mem_barrier();

    sx_set_irq(SX1262_IRQ_TX_DONE | SX1262_IRQ_TIMEOUT,
               SX1262_IRQ_TX_DONE | SX1262_IRQ_TIMEOUT);
    sx_clear_irq(SX1262_IRQ_ALL);

    hal_radio_fem_mode(2u); /* FEM TX */

    /* Hardware deadline from the actual airtime (Rust ref: airtime*3/2 + 100 ms).
     * A hard 5000 ms deadline silently aborted any packet with airtime > 5 s
     * (SF12/BW62.5: even a short frame; narrow BW + SF11/12; long SF12/BW125 texts). */
    u32 tx_to_ms = mc_radio_airtime_ms(&sx_cfg, len);
    if (tx_to_ms == 0u) tx_to_ms = 1000u;   /* cfg not ready: conservative fallback */
    tx_to_ms += (tx_to_ms >> 1) + 100u;
    if (tx_to_ms > 240000u) tx_to_ms = 240000u;
    u32 tx_ticks = tx_to_ms * 64u;          /* SX1262: 1 tick = 15.625 us */
    if (tx_ticks > 0xFFFFFFu) tx_ticks = 0xFFFFFFu;
    u8 tx_to[3] = { (u8)(tx_ticks >> 16), (u8)(tx_ticks >> 8), (u8)tx_ticks };
    if (sx_cmd(SX1262_CMD_SET_TX, tx_to, 3u) != 0u) {
        sx_clear_irq(SX1262_IRQ_ALL);
        sx1262_set_rx();
        return 2u;
    }

    void (*wdt)(void)     = (void (*)(void))mc_weak_ptr(hal_wdt_feed);
    void (*ble)(u32)      = (void (*)(u32))mc_weak_ptr(hal_ble_poll);
    u32  (*ms_fn)(void)   = (u32 (*)(void))mc_weak_ptr(hal_millis);

    u16 irq = 0u;
    /* Wait by wall clock: one iteration is not guaranteed to take 1 ms
     * (SPI + WFE rounding), which used to cut long SF11/12 frames short. */
    u32 t_start = ms_fn ? ms_fn() : 0u;
    u32 guard   = tx_to_ms + 500u;
    for (u32 i = 0; i < 300000u; i++) {
        if (sx_get_irq(&irq) != 0u) break;
        if (irq & (SX1262_IRQ_TX_DONE | SX1262_IRQ_TIMEOUT)) break;
        if (wdt) wdt();
        if (ble) ble(ms_fn ? ms_fn() : 0u);
        hal_delay_ms(1u);
        if (ms_fn) {
            if ((u32)(ms_fn() - t_start) >= guard) break;
        } else if (i >= guard) {
            break;
        }
    }

    sx_clear_irq(SX1262_IRQ_ALL);
    sx1262_set_rx();
    return (irq & SX1262_IRQ_TX_DONE) ? 0u : 2u;
}

i32 sx1262_poll_rx(u8 *buf, u32 max_len, i8 *out_snr, u8 *out_rssi) {
    u16 irq = 0u;
    if (sx_get_irq(&irq) != 0u) return -3;

    if ((irq & (SX1262_IRQ_RX_DONE | SX1262_IRQ_CRC_ERR |
                SX1262_IRQ_HEADER_ERR | SX1262_IRQ_TIMEOUT)) == 0u) {
        return 0;
    }

    sx_clear_irq(SX1262_IRQ_ALL);

    if (irq & (SX1262_IRQ_CRC_ERR | SX1262_IRQ_HEADER_ERR)) return -1;

    if ((irq & SX1262_IRQ_RX_DONE) == 0u) {
        if (irq & SX1262_IRQ_TIMEOUT) sx1262_set_rx();
        return 0;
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

    u8 cp[7] = { 0x01u, (u8)(sx_cfg.sf + 13u), 10u, 0u, 0u, 0u, 0u };
    if (sx_cmd(SX1262_CMD_SET_CAD_PARAMS, cp, 7u) != 0u) return 1u;
    if (sx_set_irq(SX1262_IRQ_CAD_DONE | SX1262_IRQ_CAD_DETECTED,
                   SX1262_IRQ_CAD_DONE) != 0u) return 1u;
    if (sx_clear_irq(SX1262_IRQ_ALL) != 0u) return 1u;

    hal_radio_fem_mode(1u);
    if (sx_cmd(SX1262_CMD_SET_CAD, 0, 0u) != 0u) return 1u;

    u32 to_ms = sx1262_cad_timeout_ms(&sx_cfg);
    u16 irq = 0u;
    for (u32 i = 0; i < to_ms; i++) {
        if (sx_get_irq(&irq) != 0u) { irq = 0u; break; }
        if (irq & SX1262_IRQ_CAD_DONE) break;
        hal_delay_ms(1u);
    }

    sx1262_set_rx();
    return ((irq & SX1262_IRQ_CAD_DONE) && !(irq & SX1262_IRQ_CAD_DETECTED)) ? 0u : 1u;
}

i32 sx1262_get_rssi_inst(void) {
    u8 raw = 0u;
    if (sx_cmd_read(SX1262_CMD_GET_RSSI_INST, 0, 0u, &raw, 1u) != 0u) return 0;
    if (raw == 0u || raw == 0xFFu) return 0;
    return -(i32)(raw >> 1);
}

/* Non-invasive LBT check for DIRECT resends (PR #2670): stays in continuous RX
 * so downstream forwarding echoes are never missed. Checks active preamble/header
 * IRQ or live RSSI >= noise_floor + 12 dB. Clears latched PREAMBLE_DETECTED when
 * no HEADER_VALID is present so a spurious noise preamble cannot stick busy. */
u32 sx1262_channel_active(i16 noise_floor_dbm) {
    u16 irq = 0u;
    if (sx_get_irq(&irq) == 0u) {
        if ((irq & (SX1262_IRQ_HEADER_VALID | 0x0008u)) != 0u) {
            return 1u;
        }
        if ((irq & SX1262_IRQ_PREAMBLE_DETECTED) != 0u) {
            (void)sx_clear_irq(SX1262_IRQ_PREAMBLE_DETECTED);
            return 1u;
        }
    }
    i32 rssi = sx1262_get_rssi_inst();
    if (rssi < 0 && rssi >= (i32)noise_floor_dbm + 12) {
        return 1u;
    }
    return 0u;
}

u32 sx1262_sleep(void) {
    hal_radio_fem_mode(0u);
    (void)sx_set_standby();
    (void)sx_clear_irq(SX1262_IRQ_ALL);
    u8 cfg = 0x00u; /* cold-start sleep, RTC wakeup disabled (~160 nA) */
    return sx_cmd(SX1262_CMD_SET_SLEEP, &cfg, 1u);
}

/* ============================================================================
 * Software LBT (upstream MeshCore parity): detect a packet that is actually
 * being received from the SX1262 IRQ flags, not just channel energy.
 * PREAMBLE_DETECTED / SYNC_WORD_VALID / HEADER_VALID are latched by the chip;
 * stale latches are cleared after a modulation-derived timeout so a noise
 * preamble can never block TX forever.
 * ============================================================================ */
#define SX1262_IRQ_SYNC_WORD_VALID (0x0008u)

u32 mc_radio_is_receiving(void) {
    u16 irq = 0u;
    if (sx_get_irq(&irq) != 0u) return 1u;
    /* The RX poller owns completed packets and their terminal IRQs. */
    if ((irq & SX1262_IRQ_RX_DONE) != 0u) return 1u;
    u32 (*ms)(void) = (u32 (*)(void))mc_weak_ptr(hal_millis);
    u32 now = ms ? ms() : 0u;
    u16 act = (u16)(SX1262_IRQ_PREAMBLE_DETECTED | SX1262_IRQ_HEADER_VALID |
                    SX1262_IRQ_SYNC_WORD_VALID);
    if ((irq & SX1262_IRQ_HEADER_ERR) != 0u) {
        if (sx_clear_irq(act | SX1262_IRQ_HEADER_ERR) != 0u) return 1u;
    } else if ((irq & SX1262_IRQ_HEADER_VALID) != 0u) {
        if (sx_lbt_hdr != 2u) { sx_lbt_hdr = 2u; sx_lbt_act_ms = now; }
        if ((u32)(now - sx_lbt_act_ms) <= sx_lbt_pkt_ms) return 1u;
        if (sx_clear_irq(act) != 0u) return 1u;
    } else if ((irq & (u16)(SX1262_IRQ_PREAMBLE_DETECTED | SX1262_IRQ_SYNC_WORD_VALID)) != 0u) {
        if (sx_lbt_hdr != 1u) { sx_lbt_hdr = 1u; sx_lbt_act_ms = now; }
        if ((u32)(now - sx_lbt_act_ms) <= sx_lbt_pre_ms) return 1u;
        if (sx_clear_irq((u16)(SX1262_IRQ_PREAMBLE_DETECTED | SX1262_IRQ_SYNC_WORD_VALID)) != 0u) return 1u;
    }
    sx_lbt_hdr = 0u;
    return 0u;
}

i32 mc_radio_rssi_inst(void) {
    return sx1262_get_rssi_inst();
}
