/* ============================================================================
 * Unified Freestanding C Mock HAL for QEMU Radio Driver Verification
 * Replaces tests/{arm,rv32,xtensa}/mock_hal.S:
 *   - ARCH_ARM / ARCH_XTENSA: Semtech SX1262 SPI simulator
 *   - ARCH_RV32:              Semtech LR2021 16-bit SPI simulator
 * Also linked by tools/test_ota_migration.py (exports mock_hal_reset_state).
 * ============================================================================ */
#include "test_harness.h"

u32 mock_inst_raw, mock_inst_reads;

#if defined(ARCH_RV32)
/* ===================== LR2021 Mock HAL (RV32 / ESP32-C6) ===================== */
u32 mock_cmd_count;
u16 mock_cmd_log[64];
u32 mock_pending_cmd;
u32 mock_irq_flags;
u32 mock_cad_irq;
u32 mock_tx_irq;
u32 mock_irq_read_ms;
u32 mock_reset_count;
u32 mock_fem_mode;
u32 mock_fem_calls;
u32 mock_millis;

u8  mock_last_freq[4];
u8  mock_last_mod[4];
u8  mock_tx_mod[4];
u32 mock_mod_writes;
u32 mock_tx_count;
u32 mock_set_rx_count;
u8  mock_last_pa[4];
u8  mock_last_txp[4];
u32 mock_pa_writes;
u32 mock_txp_writes;
u8  mock_last_cad[8];
u32 mock_last_sync;
u32 mock_cal_seen;
u8  mock_xosc_trim[4];

u32 mock_tx_len;
u8  mock_tx_fifo[260];
u32 mock_rx_len;
u32 mock_rx_snr;
u32 mock_rx_rssi;
u32 mock_rx_has_crc = 1;
u8  mock_rx_fifo[260];
u8  mock_rx_fifo_stat1 = 0x04;
u8  mock_stat1_fail_op; /* 1=fail next stat1 after SET_TX_PARAMS */
u32 mock_stat1_fail_left;
u16 mock_err_word;
u32 mock_err_left;
u32 mock_busy_post_polls;
u32 mock_busy_cur;
u32 mock_busy_stuck;
u32 mock_busy_waited_total;
u16 mock_last_op;

void mock_hal_reset(void) {
    mock_cmd_count = 0;
    memset(mock_cmd_log, 0, sizeof(mock_cmd_log));
    mock_pending_cmd = 0;
    mock_irq_flags = 0;
    mock_cad_irq = 0;
    mock_tx_irq = (1u << 19);
    mock_irq_read_ms = 0;
    mock_reset_count = 0;
    mock_fem_mode = 0;
    mock_fem_calls = 0;
    mock_millis = 0;
    memset(mock_last_freq, 0, sizeof(mock_last_freq));
    memset(mock_last_mod, 0, sizeof(mock_last_mod));
    memset(mock_tx_mod, 0, sizeof(mock_tx_mod));
    mock_mod_writes = 0u;
    mock_tx_count = 0u;
    mock_set_rx_count = 0u;
    memset(mock_last_pa, 0, sizeof(mock_last_pa));
    memset(mock_last_txp, 0, sizeof(mock_last_txp));
    mock_pa_writes = 0u;
    mock_txp_writes = 0u;
    memset(mock_last_cad, 0, sizeof(mock_last_cad));
    mock_last_sync = 0;
    mock_cal_seen = 0;
    memset(mock_xosc_trim, 0xFF, sizeof(mock_xosc_trim));
    mock_tx_len = 0;
    memset(mock_tx_fifo, 0, sizeof(mock_tx_fifo));
    mock_rx_len = 0;
    mock_rx_snr = 0;
    mock_rx_rssi = 0;
    mock_rx_has_crc = 1;
    memset(mock_rx_fifo, 0, sizeof(mock_rx_fifo));
    mock_rx_fifo_stat1 = 0x04;
    mock_stat1_fail_op = 0u;
    mock_stat1_fail_left = 0u;
    mock_err_word = 0u;
    mock_err_left = 0u;
    mock_busy_post_polls = 0u;
    mock_busy_cur = 0u;
    mock_busy_stuck = 0u;
    mock_busy_waited_total = 0u;
    mock_last_op = 0u;
}

void mock_hal_reset_state(void) { mock_hal_reset(); }

void mock_hal_inject_rx(const u8 *data, u32 len, i8 snr, u8 rssi, u32 irq) {
    mock_rx_len = len;
    mock_rx_snr = (u32)(u8)snr;
    mock_rx_rssi = (u32)rssi;
    mock_irq_flags = irq;
    if (len > sizeof(mock_rx_fifo)) len = sizeof(mock_rx_fifo);
    memcpy(mock_rx_fifo, data, len);
}

void mock_hal_set_cad_irq(u32 irq_val) {
    mock_cad_irq = irq_val;
}

void hal_spi_xfer(const u8 *tx, u8 *rx, u32 len) {
    if (len < 2) return;
    u16 op = tx ? (u16)(((u16)tx[0] << 8) | tx[1]) : 0;

    if (mock_busy_post_polls != 0u) {
        mock_busy_cur = mock_busy_post_polls;
    }

    if (op == 0) {
        if (!rx) return;
        rx[0] = 0x04;
        rx[1] = 0x00;
        if (mock_stat1_fail_left != 0u &&
            (mock_stat1_fail_op == 0u || mock_last_op == LR2021_CMD_SET_TX_PARAMS)) {
            mock_stat1_fail_left--;
            rx[0] = 0x01; /* CMD_FAIL (bits [3:1] == 0) */
            mock_pending_cmd = 0;
            return;
        }
        u32 pend = mock_pending_cmd;
        mock_pending_cmd = 0;

        if (pend == LR2021_CMD_GET_VERSION) {
            if (len >= 4) { rx[2] = 0x01; rx[3] = 0x19; }
            return;
        }
        if (pend == LR2021_CMD_GET_RSSI_INST) {
            if (len >= 4u) { rx[2] = (u8)mock_inst_raw; rx[3] = 0x80u; }
            mock_inst_reads++;
            return;
        }
        if (pend == LR2021_CMD_GET_ERRORS) {
            u16 ew = 0u;
            if (mock_err_left != 0u) {
                ew = mock_err_word;
                mock_err_left--;
            }
            if (len >= 4) { rx[2] = (u8)(ew >> 8); rx[3] = (u8)ew; }
            return;
        }
        if (pend == LR2021_CMD_GET_RX_PKT_LENGTH) {
            if (len >= 4) { rx[2] = (u8)(mock_rx_len >> 8); rx[3] = (u8)mock_rx_len; }
            return;
        }
        if (pend == LR2021_CMD_GET_LORA_PKT_STATUS) {
            if (len >= 8) {
                rx[2] = mock_rx_has_crc ? 0x10 : 0x00;
                rx[3] = 0;
                rx[4] = (u8)mock_rx_snr;
                rx[5] = (u8)mock_rx_rssi;
                rx[6] = 0; rx[7] = 0;
            }
            return;
        }
        if (len >= 6) {
            mock_millis += mock_irq_read_ms;
            wr_be32(rx + 2, mock_irq_flags);
        }
        return;
    }

    if (mock_cmd_count < 64) {
        mock_cmd_log[mock_cmd_count++] = op;
    }
    mock_last_op = op;

    switch (op) {
    case LR2021_CMD_GET_RSSI_INST:
    case LR2021_CMD_GET_VERSION:
    case LR2021_CMD_GET_ERRORS:
    case LR2021_CMD_GET_RX_PKT_LENGTH:
    case LR2021_CMD_GET_LORA_PKT_STATUS:
        mock_pending_cmd = op;
        break;
    case LR2021_CMD_WRITE_TX_FIFO: {
        u32 n = len - 2;
        if (n > sizeof(mock_tx_fifo)) n = sizeof(mock_tx_fifo);
        mock_tx_len = n;
        memcpy(mock_tx_fifo, tx + 2, n);
        break;
    }
    case LR2021_CMD_READ_RX_FIFO:
        if (rx && len >= 2) {
            rx[0] = mock_rx_fifo_stat1;
            rx[1] = 0x00;
            u32 n = len - 2;
            if (n > sizeof(mock_rx_fifo)) n = sizeof(mock_rx_fifo);
            memcpy(rx + 2, mock_rx_fifo, n);
        }
        break;
    case LR2021_CMD_CLEAR_IRQ:
        if (len >= 6) {
            mock_irq_flags &= ~rd_be32(tx + 2);
        }
        break;
    case LR2021_CMD_CALIBRATE:
        mock_cal_seen |= 1u;
        break;
    case LR2021_CMD_CALIB_FRONT_END:
        mock_cal_seen |= 2u;
        break;
    case LR2021_CMD_SET_XOSC_CP_TRIM:
        if (len >= 5) {
            mock_xosc_trim[0] = tx[2];
            mock_xosc_trim[1] = tx[3];
            mock_xosc_trim[2] = tx[4];
            mock_xosc_trim[3] = 1u;
        }
        break;
    case LR2021_CMD_SET_RF_FREQUENCY:
        if (len >= 6) memcpy(mock_last_freq, tx + 2, 4);
        break;
    case LR2021_CMD_SET_LORA_MOD_PARAMS:
        if (len >= 4) {
            memset(mock_last_mod, 0, sizeof(mock_last_mod));
            memcpy(mock_last_mod, tx + 2, 2);
            mock_mod_writes++;
        }
        break;
    case LR2021_CMD_SET_LORA_SYNCWORD:
        if (len >= 3) mock_last_sync = tx[2];
        break;
    case LR2021_CMD_SET_PA_CONFIG:
        if (len >= 5) {
            memcpy(mock_last_pa, tx + 2, 3);
            mock_pa_writes++;
        }
        break;
    case LR2021_CMD_SET_TX_PARAMS:
        if (len >= 4) {
            memcpy(mock_last_txp, tx + 2, 2);
            mock_txp_writes++;
        }
        break;
    case LR2021_CMD_SET_LORA_CAD_PARAMS:
        if (len >= 9) memcpy(mock_last_cad, tx + 2, 7);
        break;
    case LR2021_CMD_SET_TX:
        memcpy(mock_tx_mod, mock_last_mod, 2);
        mock_tx_count++;
        mock_irq_flags = mock_tx_irq;
        break;
    case LR2021_CMD_SET_LORA_CAD:
        mock_irq_flags = mock_cad_irq;
        break;
    case LR2021_CMD_SET_RX:
        mock_set_rx_count++;
        break;
    case LR2021_CMD_SET_SLEEP:
        mock_busy_stuck = 1u;
        break;
    default:
        break;
    }
}

void hal_radio_reset(u32 level) { (void)level; mock_busy_stuck = 0u; mock_reset_count++; }
u32  hal_radio_busy(void) {
    if (mock_busy_stuck != 0u) return 1u;
    if (mock_busy_cur != 0u) {
        mock_busy_cur--;
        mock_busy_waited_total++;
        return 1u;
    }
    return 0u;
}
void hal_radio_fem_mode(u32 mode) { mock_fem_mode = mode; mock_fem_calls++; }
__attribute__((weak)) void hal_delay_ms(u32 ms) { mock_millis += ms; }
__attribute__((weak)) u32  hal_millis(void) { return mock_millis; }
__attribute__((weak)) u32  hal_read_batt_mv(void) { return 0; }

#else
/* ===================== SX1262 Mock HAL (ARM & Xtensa) ===================== */
u32 mock_cmd_count;
u8  mock_cmd_log[128];
u32 mock_reset_count;
u32 mock_last_fem;
u32 mock_fem_calls;
u32 mock_next_irq;
u32 mock_rf_freq;
u8  mock_img_cal[4];
u8  mock_reg_sw[4];
u32 mock_reg_rxgain;
u32 mock_reg_ocp;
u32 mock_reg_patch;
u32 mock_reg_rx_crc = 0x10;
u8  mock_reg_tx_mod = 0x0Du;
u8  mock_last_mod[4];
u8  mock_tx_mod[4];
u8  mock_last_pa[4];
u32 mock_mod_writes;
u32 mock_pa_writes;
u32 mock_txp_writes;
u8  mock_last_txp[2];
u8  mock_status_byte;
u8  mock_status_force_zero;
u32 mock_status_left;
u8  mock_chip_mode = 2u;
u8  mock_pkt_type;
u32 mock_fem_rx_while_tx;
u32 mock_tx_count;
u32 mock_set_rx_count;
u32 mock_tx_len;
u8  mock_tx_buf[256];
u32 mock_rx_len;
u8  mock_rx_buf[256];
u32 mock_pkt_rssi;
u32 mock_pkt_snr;
u32 mock_millis;
u8  mock_cmd_status_op;
u8  mock_cmd_status_val;
u16 mock_dev_err_cal;
u16 mock_dev_err_post;
u16 mock_dev_err_active;
u32 mock_dev_err_clears;
u8  mock_img_cal_seen;
u8  mock_tcxo_seen;
u8  mock_por_cmd_err;
u8  mock_por_err_active;
u32 mock_busy_stuck;
u32 mock_busy_on_sleep;

void mock_hal_reset_state(void) {
    mock_cmd_count = 0;
    memset(mock_cmd_log, 0, sizeof(mock_cmd_log));
    mock_reset_count = 0;
    mock_last_fem = 0;
    mock_fem_calls = 0;
    mock_next_irq = 0;
    mock_rf_freq = 0;
    memset(mock_img_cal, 0, sizeof(mock_img_cal));
    mock_reg_sw[0] = 0x14;
    mock_reg_sw[1] = 0x24;
    mock_reg_sw[2] = 0;
    mock_reg_sw[3] = 0;
    mock_reg_rxgain = 0;
    mock_reg_ocp = 0;
    mock_reg_patch = 0;
    mock_reg_rx_crc = 0x10;
    mock_reg_tx_mod = 0x0Du;
    memset(mock_last_mod, 0, sizeof(mock_last_mod));
    memset(mock_tx_mod, 0, sizeof(mock_tx_mod));
    memset(mock_last_pa, 0, sizeof(mock_last_pa));
    mock_mod_writes = 0u;
    mock_pa_writes = 0u;
    mock_txp_writes = 0u;
    mock_last_txp[0] = 0u;
    mock_last_txp[1] = 0u;
    mock_status_byte = 0u;
    mock_status_force_zero = 0u;
    mock_status_left = 0u;
    mock_chip_mode = 2u;
    mock_pkt_type = 0u;
    mock_fem_rx_while_tx = 0u;
    mock_tx_count = 0u;
    mock_set_rx_count = 0u;
    mock_tx_len = 0;
    mock_rx_len = 0;
    mock_pkt_rssi = 0;
    mock_pkt_snr = 0;
    mock_millis = 0;
    mock_cmd_status_op = 0u;
    mock_cmd_status_val = 0u;
    mock_dev_err_cal = 0u;
    mock_dev_err_post = 0u;
    mock_dev_err_active = 0u;
    mock_dev_err_clears = 0u;
    mock_img_cal_seen = 0u;
    mock_tcxo_seen = 0u;
    mock_por_cmd_err = 0u;
    mock_por_err_active = 0u;
    mock_busy_stuck = 0u;
    mock_busy_on_sleep = 0u;
}

void hal_radio_reset(u32 level) {
    if (level == 0u) {
        mock_chip_mode = 2u;
        mock_pkt_type = 0u;
        mock_reg_tx_mod = 0x0Du;
        mock_busy_stuck = 0u;
        mock_img_cal_seen = 0u;
        mock_tcxo_seen = 0u;
        mock_dev_err_active = 0u;
        mock_por_err_active = mock_por_cmd_err ? 1u : 0u;
    }
    mock_reset_count++;
}
u32  hal_radio_busy(void) { return mock_busy_stuck ? 1u : 0u; }
void hal_radio_fem_mode(u32 mode) {
    if (mode == 1u && mock_chip_mode == 6u) mock_fem_rx_while_tx++;
    mock_last_fem = mode;
    mock_fem_calls++;
}
__attribute__((weak)) void hal_delay_ms(u32 ms) { mock_millis += ms; }
__attribute__((weak)) u32  hal_millis(void) { return mock_millis; }
__attribute__((weak)) u32  hal_read_batt_mv(void) { return 0; }

static u8 sx_mock_next_status(void) {
    if (mock_status_force_zero != 0u) {
        if (mock_status_left > 0u) {
            mock_status_left--;
            if (mock_status_left == 0u) mock_status_force_zero = 0u;
        }
        return 0x00u;
    }
    if (mock_status_byte != 0u) {
        u8 st = mock_status_byte;
        if (mock_status_left > 0u) {
            mock_status_left--;
            if (mock_status_left == 0u) mock_status_byte = 0u;
        }
        return st;
    }
    return (u8)((mock_chip_mode << 4) | 0x02u);
}

void hal_spi_xfer(const u8 *tx, u8 *rx, u32 len) {
    if (len == 0) return;
    if (rx) memset(rx, 0, len);
    if (!tx) return;

    u8 op = tx[0];
    if (mock_cmd_count < sizeof(mock_cmd_log)) {
        mock_cmd_log[mock_cmd_count++] = op;
    }
    if (rx && len >= 2u) {
        if (mock_por_err_active != 0u) {
            rx[1] = 0x2Au; /* POR XOSC_START_ERR -> STDBY_RC | CMD_FAILED */
        } else if (mock_cmd_status_val != 0u &&
                   (mock_cmd_status_op == 0u || mock_cmd_status_op == op)) {
            rx[1] = mock_cmd_status_val;
        }
    }

    switch (op) {
    case SX1262_CMD_READ_REGISTER:
        if (rx && len >= 5) {
            u16 reg = (u16)(((u16)tx[1] << 8) | tx[2]);
            if (reg == SX1262_REG_SYNC_WORD && len >= 6) {
                rx[4] = mock_reg_sw[0];
                rx[5] = mock_reg_sw[1];
            } else if (reg == SX1262_REG_HELTEC_V4_PATCH) {
                rx[4] = (u8)mock_reg_patch;
            } else if (reg == SX1262_REG_RX_HEADER_CRC) {
                rx[4] = (u8)mock_reg_rx_crc;
            } else if (reg == 0x0889u) {
                rx[4] = mock_reg_tx_mod;
            }
        }
        break;
    case SX1262_CMD_WRITE_REGISTER:
        if (len >= 4) {
            u16 reg = (u16)(((u16)tx[1] << 8) | tx[2]);
            if (reg == SX1262_REG_SYNC_WORD && len >= 5) {
                mock_reg_sw[0] = tx[3];
                mock_reg_sw[1] = tx[4];
            } else if (reg == SX1262_REG_RX_GAIN) {
                mock_reg_rxgain = tx[3];
            } else if (reg == SX1262_REG_OCP) {
                mock_reg_ocp = tx[3];
            } else if (reg == SX1262_REG_HELTEC_V4_PATCH) {
                mock_reg_patch = tx[3];
            } else if (reg == 0x0889u) {
                mock_reg_tx_mod = tx[3];
            }
        }
        break;
    case SX1262_CMD_SET_STANDBY:
        mock_chip_mode = (len >= 2 && tx[1] == 0x01u) ? 3u : 2u;
        break;
    case SX1262_CMD_SET_SLEEP:
        mock_chip_mode = 0u;
        if (mock_busy_on_sleep != 0u) mock_busy_stuck = 1u;
        break;
    case SX1262_CMD_SET_DIO3_TCXO:
        mock_tcxo_seen = 1u;
        break;
    case SX1262_CMD_CALIBRATE:
        if (mock_dev_err_cal != 0u &&
            ((mock_dev_err_cal & (1u << 5)) == 0u || mock_tcxo_seen != 0u)) {
            mock_dev_err_active |= mock_dev_err_cal;
        }
        break;
    case SX1262_CMD_CLEAR_DEVICE_ERRORS:
        mock_dev_err_clears++;
        mock_dev_err_active = 0u;
        mock_por_err_active = 0u;
        break;
    case SX1262_CMD_GET_DEVICE_ERRORS:
        if (rx && len >= 4u) {
            rx[2] = (u8)(mock_dev_err_active >> 8);
            rx[3] = (u8)mock_dev_err_active;
        }
        break;
    case SX1262_CMD_SET_PACKET_TYPE:
        if (len >= 2) mock_pkt_type = tx[1];
        break;
    case 0x11: /* GetPacketType */
        if (rx && len >= 3) {
            if (rx[1] == 0u) rx[1] = (u8)((mock_chip_mode << 4) | 0x02u);
            rx[2] = mock_pkt_type;
        }
        break;
    case SX1262_CMD_SET_RF_FREQUENCY:
        if (len >= 5) mock_rf_freq = rd_be32(tx + 1);
        break;
    case SX1262_CMD_SET_MODULATION_PARAMS:
        if (len >= 5) {
            memcpy(mock_last_mod, tx + 1, 4);
            mock_mod_writes++;
        }
        break;
    case SX1262_CMD_SET_PA_CONFIG:
        if (len >= 5) memcpy(mock_last_pa, tx + 1, 4);
        mock_pa_writes++;
        break;
    case SX1262_CMD_SET_TX_PARAMS:
        if (len >= 3) {
            mock_last_txp[0] = tx[1];
            mock_last_txp[1] = tx[2];
            mock_txp_writes++;
        }
        break;
    case 0xC0: /* GetStatus */
        if (rx && len >= 2) {
            rx[1] = sx_mock_next_status();
        }
        break;
    case SX1262_CMD_SET_TX:
        mock_chip_mode = 6u;
        memcpy(mock_tx_mod, mock_last_mod, 4);
        mock_tx_count++;
        break;
    case SX1262_CMD_SET_RX:
        mock_chip_mode = 5u;
        mock_set_rx_count++;
        break;
    case SX1262_CMD_SET_CAD:
        mock_chip_mode = 5u;
        break;
    case SX1262_CMD_CALIBRATE_IMAGE:
        if (len >= 3) { mock_img_cal[0] = tx[1]; mock_img_cal[1] = tx[2]; }
        mock_img_cal_seen = 1u;
        mock_dev_err_active |= mock_dev_err_post;
        break;
    case SX1262_CMD_WRITE_BUFFER:
        if (len > 2) {
            u32 n = len - 2;
            if (n > sizeof(mock_tx_buf)) n = sizeof(mock_tx_buf);
            mock_tx_len = n;
            memcpy(mock_tx_buf, tx + 2, n);
        }
        break;
    case SX1262_CMD_GET_RSSI_INST:
        if (rx && len >= 3u) rx[2] = (u8)mock_inst_raw;
        mock_inst_reads++;
        break;
    case SX1262_CMD_GET_IRQ_STATUS:
        if (rx && len >= 4) {
            if (mock_chip_mode == 6u && (mock_next_irq & SX1262_IRQ_TX_DONE)) {
                mock_chip_mode = 2u; /* SX1262 auto-returns to STDBY_RC after TX_DONE */
            }
            rx[1] = sx_mock_next_status();
            rx[2] = (u8)(mock_next_irq >> 8);
            rx[3] = (u8)mock_next_irq;
        }
        break;
    case SX1262_CMD_GET_RX_BUFFER_STATUS:
        if (rx && len >= 4) {
            rx[2] = (u8)mock_rx_len;
            rx[3] = 0;
        }
        break;
    case SX1262_CMD_READ_BUFFER:
        if (rx && len > 3) {
            u32 n = len - 3;
            if (n > sizeof(mock_rx_buf)) n = sizeof(mock_rx_buf);
            memcpy(rx + 3, mock_rx_buf, n);
        }
        break;
    case SX1262_CMD_GET_PACKET_STATUS:
        if (rx && len >= 5) {
            rx[2] = (u8)mock_pkt_rssi;
            rx[3] = (u8)mock_pkt_snr;
            rx[4] = 0;
        }
        break;
    default:
        break;
    }
}
#endif
