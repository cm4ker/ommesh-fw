/* ============================================================================
 * Unified Freestanding C Mock-I2C Sensor Driver & Calibration Suite (3 ISAs)
 *
 * Links REAL arch/<isa>/hal/i2c_sensors.S + proto/lpp_sensors.S + core/repeater_*.S
 * + proto/storage_fs.S + crypto/ against a virtual I2C slave bus simulator.
 *
 * Covers:
 *   1. Empty I2C bus (all NACKs) -> no hang/crash, empty LPP, valid scan/readings
 *   2. Full 8-sensor I2C discovery & live CayenneLPP polling + physical decoding:
 *      AHTX0, BME280, BMP280, SHTC3, SHT4X, INA219, INA226, DS3231
 *      - Verifies SHTC3 sleep (0xB098) after probe & read
 *      - Verifies INA219 power-down (0x3998) & INA226 power-down (0x4520)
 *      - Verifies INA226 DIE_ID priority over SHT4X/SHT3X on shared addr 0x44
 *      - Verifies DS3231 RTC sync to node->rtc_sec and OSF bit rejection
 *      - Verifies BME280/INA219/INA226 busy->ready polling loops
 *   3. SHT3X & BMP280 alternate probe configurations + unknown device scan (0x55)
 *   4. Fault injection: AHTX0 busy flag (0x80), mid-read NACK on INA219/BME280
 *      (verifies INA219 still powers down!), and LPP buffer capacity guard
 *   5. Repeater CLI integration (`sensor scan`, `sensors`, `sensor list`, `telemetry`)
 *   6. MCRS flash Prefs calibration persistence (`lat=`, `lon=`, `adc_mult=`,
 *      `advert_loc_policy=`) across all 3 ISAs
 * ============================================================================ */
#include "test_harness.h"

/* ---------- Assembly driver & core prototypes ---------- */
extern void hal_sensors_init(void *node);
extern u32  hal_sensors_poll_lpp(u8 *lpp_buf, u32 cap, u32 pos);
extern u32  hal_sensors_format_scan(u8 *out, u32 cap);
extern u32  hal_sensors_format_readings(void *node, u8 *out, u32 cap);
extern u32  mc_repeater_cli(void *node, const u8 *cmd, u32 len, u8 *out, u32 cap);
extern u32  mc_repeater_rx_admin_pkt(void *node, const void *pkt, void *out_reply, void *out_ack);
extern u32  mc_repeater_acl_upsert(const u8 *pub32, u8 perm, u32 now_sec);
extern u32  mc_repeater_load_mcrs_flash(void *node, const void *fl, u32 data_base, u8 *scratch_4k);
extern u32  mc_storage_save_pair_safe(const void *fl, u32 sec_a, u32 sec_b, const u8 *data, u32 len);
extern void mc_ed25519_from_seed(const u8 *seed32, u8 *prv64, u8 *pub32);
extern u32  mc_ed25519_key_exchange(const u8 *prv64, const u8 *peer_pub32, u8 *shared32);
extern u32  mc_encrypt_then_mac(const u8 *secret32, u8 *out_buf, const u8 *plain, u32 plain_len);
extern i32  mc_mac_then_decrypt(const u8 *secret32, u8 *out_plain, const u8 *in_buf, u32 in_len);
extern u32  mc_gps_boot_probe_check(u32 now_ms, u32 nmea_seen);
extern u32  mc_v119_gps_cli(void *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap);
extern u8   g_gps_cli_cfg[24];
extern u8   g_comp_gps_en;
extern u8   g_comp_ts_dirty;
extern u8   g_comp_gps_dirty;
u8          g_ui_gps_valid;
u8          mc_alert_config[7];

/* ---------- Architecture board/HAL glue symbols ---------- */
ALIGN4 u8 g_board_desc[BDESC_SIZE] = {
    [BDESC_BOARD_ID]  = 1u,
    [BDESC_DISP_TYPE] = DISP_TYPE_SSD1306,
    [BDESC_I2C_SDA]   = 14u,
    [BDESC_I2C_SCL]   = 15u,
};
static u32 g_sim_delay_ms = 0;
static u32 g_sim_ble_polls = 0;
void hal_delay_ms(u32 ms) { g_sim_delay_ms += ms; }
u32  hal_millis(void) { return g_sim_delay_ms; }
void hal_ble_poll(u32 now_ms) { (void)now_ms; g_sim_ble_polls++; }
u32  hal_is_sim(void) { return 0u; }
u32  hal_read_batt_mv(void) { return 4120; }
static i32 g_sim_temp_dc = 265; /* 26.5 C */
i32  hal_read_temp_dC(void) { return g_sim_temp_dc; }

/* ---------- Sensirion CRC-8 (poly=0x31, init=0xFF) ---------- */
static u8 sens_crc8(u8 b0, u8 b1) {
    u8 crc = 0xFF;
    u8 bytes[2] = { b0, b1 };
    for (int i = 0; i < 2; i++) {
        crc ^= bytes[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x80) ? (u8)((crc << 1) ^ 0x31) : (u8)(crc << 1);
        }
    }
    return crc;
}

/* Official Bosch BME280 datasheet calibration reference (~25.08C, ~1006.5 hPa) */
static const u8 k_bme_cal_88[26] = {
    0x70, 0x6B,             /* dig_T1 = 27504 */
    0x43, 0x67,             /* dig_T2 = 26435 */
    0x18, 0xFC,             /* dig_T3 = -1000 */
    0x7D, 0x8E,             /* dig_P1 = 36477 */
    0x43, 0xD6,             /* dig_P2 = -10685 */
    0xD0, 0x0B,             /* dig_P3 = 3024 */
    0x27, 0x0B,             /* dig_P4 = 2855 */
    0x8C, 0x00,             /* dig_P5 = 140 */
    0xF9, 0xFF,             /* dig_P6 = -7 */
    0x8C, 0x3C,             /* dig_P7 = 15500 */
    0xF8, 0xC6,             /* dig_P8 = -14600 */
    0x70, 0x17,             /* dig_P9 = 6000 */
    0x00,                   /* pad */
    0x4B                    /* dig_H1 = 75 */
};
static const u8 k_bme_cal_e1[7] = {
    0x6A, 0x01,             /* dig_H2 = 362 */
    0x00,                   /* dig_H3 = 0 */
    0x14, 0x25, 0x03,       /* dig_H4, dig_H5 */
    0x1E                    /* dig_H6 = 30 */
};
static const u8 k_bme_raw8[8] = {
    0x65, 0x5A, 0xC0,       /* press */
    0x7E, 0xED, 0x00,       /* temp */
    0x80, 0x00              /* hum */
};

/* ---------- Virtual I2C Bus Simulator State ---------- */
typedef struct {
    u8  en_aht;             /* 0x38 */
    u8  en_bme_76;          /* 0x76 chip_id=0x60 */
    u8  en_bmp_76;          /* 0x76 chip_id=0x58 (mutually exclusive with en_bme_76) */
    u8  en_bmp_77;          /* 0x77 chip_id=0x58 */
    u8  en_shtc3;           /* 0x70 */
    u8  en_ina219;          /* 0x40 */
    u8  ina226_addr;        /* 0 = off */
    u16 ina226_die;
    u8  sht4x_addr;         /* 0 = off; 0x44 or 0x45 */
    u8  sht3x_addr;         /* 0 = off; 0x44 or 0x45 */
    u8  en_ds3231;          /* 0x68 */
    u8  en_unk_55;          /* 0x55 unknown device */

    /* Fault injection flags */
    u8  aht_busy_fault;     /* set bit 7 on AHTX0 read */
    u8  bme_nack_data;      /* NACK on BME280 0xF7 data read */
    u8  ina219_nack_cur;    /* NACK on INA219 0x04 current read */
    u8  ds3231_osf_fault;   /* set OSF bit 0x80 in DS3231 status reg */
    u8  twim_stuck_fault;   /* hal_i2c_probe returns 2 (bus stuck) */

    /* Stateful slave tracking & assertions */
    u8  aht_last_cmd;
    u8  bmx_busy_polls;
    u8  shtc3_awake;
    u8  shtc3_last_cmd;
    u32 shtc3_wake_cnt;
    u32 shtc3_sleep_cnt;
    u8  sht4x_last_cmd;
    u8  sht3x_last_cmd;
    u16 ina219_cfg;
    u16 ina219_cal;
    u8  ina219_cnvr_polls;
    u32 ina219_pd_cnt;
    u16 ina226_cfg;
    u16 ina226_cal;
    u8  ina226_cvrf_polls;
    u32 ina226_pd_cnt;
} SimI2cBus;

static SimI2cBus g_buses[2];
static u32 g_sim_bus_idx = 0;
static u32 g_bus1_select_cnt = 0;
#define g_bus (g_buses[g_sim_bus_idx])

static void sim_bus_reset(void) {
    memset(g_buses, 0, sizeof(g_buses));
    g_sim_bus_idx = 0;
    g_bus1_select_cnt = 0;
    g_buses[0].ina226_die = 0x2261u;
    g_buses[1].ina226_die = 0x2261u;
    g_sim_delay_ms = 0;
    g_sim_ble_polls = 0;
}

static int sim_addr_present(u32 addr) {
    if (addr == 0x38 && g_bus.en_aht) return 1;
    if (addr == 0x76 && (g_bus.en_bme_76 || g_bus.en_bmp_76)) return 1;
    if (addr == 0x77 && g_bus.en_bmp_77) return 1;
    if (addr == 0x70 && g_bus.en_shtc3) return 1;
    if (addr == 0x40 && g_bus.en_ina219) return 1;
    if (g_bus.ina226_addr && addr == g_bus.ina226_addr) return 1;
    if (g_bus.sht4x_addr && addr == g_bus.sht4x_addr) return 1;
    if (g_bus.sht3x_addr && addr == g_bus.sht3x_addr) return 1;
    if (addr == 0x68 && g_bus.en_ds3231) return 1;
    if (addr == 0x55 && g_bus.en_unk_55) return 1;
    return 0;
}

/* Unified I2C WRITE: returns 0=ACK/OK, 1=NACK/ERR */
static u32 sim_i2c_write(u32 addr, const u8 *tx, u32 len) {
    if (!sim_addr_present(addr)) return 1;
    if (len == 0) return 0;

    if (addr == 0x38 && g_bus.en_aht) {
        g_bus.aht_last_cmd = tx[0];
        return 0;
    }
    if ((addr == 0x76 && (g_bus.en_bme_76 || g_bus.en_bmp_76)) ||
        (addr == 0x77 && g_bus.en_bmp_77)) {
        if (len >= 2 && tx[0] == 0xF4 && (tx[1] & 0x03) != 0) {
            /* Forced/normal measurement triggered -> simulate 2 busy polls */
            g_bus.bmx_busy_polls = 2;
        }
        return 0;
    }
    if (addr == 0x70 && g_bus.en_shtc3) {
        if (len == 2 && tx[0] == 0x35 && tx[1] == 0x17) {
            g_bus.shtc3_awake = 1;
            g_bus.shtc3_wake_cnt++;
            return 0;
        }
        if (len == 2 && tx[0] == 0xB0 && tx[1] == 0x98) {
            g_bus.shtc3_awake = 0;
            g_bus.shtc3_sleep_cnt++;
            return 0;
        }
        if (!g_bus.shtc3_awake) return 1;
        g_bus.shtc3_last_cmd = tx[0];
        return 0;
    }
    if (addr == 0x40 && g_bus.en_ina219) {
        if (len == 3) {
            u16 v = (u16)(((u16)tx[1] << 8) | tx[2]);
            if (tx[0] == 0x00) {
                g_bus.ina219_cfg = v;
                if ((v & 0x0007u) == 0u) g_bus.ina219_pd_cnt++;
                else g_bus.ina219_cnvr_polls = 1;
            } else if (tx[0] == 0x05) {
                g_bus.ina219_cal = v;
            }
        }
        return 0;
    }
    if (g_bus.ina226_addr && addr == g_bus.ina226_addr) {
        if (len == 3) {
            u16 v = (u16)(((u16)tx[1] << 8) | tx[2]);
            if (tx[0] == 0x00) {
                g_bus.ina226_cfg = v;
                if ((v & 0x0007u) == 0u) g_bus.ina226_pd_cnt++;
                else g_bus.ina226_cvrf_polls = 1;
            } else if (tx[0] == 0x05) {
                g_bus.ina226_cal = v;
            }
        }
        return 0;
    }
    if (g_bus.sht4x_addr && addr == g_bus.sht4x_addr) {
        if (len == 1 && (tx[0] == 0x89 || tx[0] == 0xFD || tx[0] == 0xF6)) {
            g_bus.sht4x_last_cmd = tx[0];
            return 0;
        }
        /* Reject 1-byte unknown probe if scanning; allow 0x00 scan byte */
        if (len == 1 && tx[0] == 0x00) return 0;
        return 1;
    }
    if (g_bus.sht3x_addr && addr == g_bus.sht3x_addr) {
        if (len == 2 && tx[0] == 0x24 && tx[1] == 0x00) {
            g_bus.sht3x_last_cmd = 0x24;
            return 0;
        }
        if (len == 1 && tx[0] == 0x00) return 0;
        return 1;
    }
    if (addr == 0x55 && g_bus.en_unk_55) return 0;
    if (addr == 0x68 && g_bus.en_ds3231) return 0;
    return 1;
}

/* Helper: fill Sensirion 6B measurement (T_raw, crc, H_raw, crc) */
static void fill_sens6(u8 *rx, u16 tr, u16 hr) {
    rx[0] = (u8)(tr >> 8); rx[1] = (u8)tr; rx[2] = sens_crc8(rx[0], rx[1]);
    rx[3] = (u8)(hr >> 8); rx[4] = (u8)hr; rx[5] = sens_crc8(rx[3], rx[4]);
}

/* Unified I2C READ: returns 0=ACK/OK, 1=NACK/ERR */
static u32 sim_i2c_read(u32 addr, u8 *rx, u32 len) {
    if (!sim_addr_present(addr) || len == 0) return 1;
    memset(rx, 0, len);

    if (addr == 0x38 && g_bus.en_aht) {
        if (len == 1) {
            rx[0] = 0x18;
            return 0;
        }
        if (len >= 6) {
            /* 50.00% RH (0x80000), 25.00C (0x60000) */
            rx[0] = g_bus.aht_busy_fault ? 0x98 : 0x18;
            rx[1] = 0x80; rx[2] = 0x00; rx[3] = 0x06; rx[4] = 0x00; rx[5] = 0x00;
            return 0;
        }
        return 1;
    }
    if (addr == 0x70 && g_bus.en_shtc3) {
        if (!g_bus.shtc3_awake || len < 6) return 1;
        /* SHTC3/3x formula: T=-45+175*raw/65535 -> 22.5C => raw~25278 (0x62BE); H=55% => 0x8CCD */
        fill_sens6(rx, 0x62BEu, 0x8CCDu);
        return 0;
    }
    if (g_bus.sht4x_addr && addr == g_bus.sht4x_addr) {
        if (len < 6) return 1;
        if (g_bus.sht4x_last_cmd == 0x89) {
            /* Serial with valid Sensirion CRCs */
            fill_sens6(rx, 0x1234u, 0x5678u);
            return 0;
        }
        if (g_bus.sht4x_last_cmd == 0xFD || g_bus.sht4x_last_cmd == 0xF6) {
            /* SHT4x formula: T=-45+175*raw/65535 -> 24.0C => 0x64F5; H=-6+125*raw/65535 -> 48% => 0x6E97 */
            fill_sens6(rx, 0x64F5u, 0x6E97u);
            return 0;
        }
        return 1;
    }
    if (g_bus.sht3x_addr && addr == g_bus.sht3x_addr) {
        if (len < 6 || g_bus.sht3x_last_cmd != 0x24) return 1;
        /* SHT3x: T=21.0C => 0x6087; H=60.0% => 0x9999 */
        fill_sens6(rx, 0x6087u, 0x9999u);
        return 0;
    }
    return 1;
}

/* Unified I2C WRITE+READ: returns 0=ACK/OK, 1=NACK/ERR */
static u32 sim_i2c_wr_rd(u32 addr, const u8 *tx, u32 tx_len, u8 *rx, u32 rx_len) {
    if (!sim_addr_present(addr) || tx_len == 0 || rx_len == 0) return 1;
    memset(rx, 0, rx_len);

    /* BME280 / BMP280 */
    if ((addr == 0x76 && (g_bus.en_bme_76 || g_bus.en_bmp_76)) ||
        (addr == 0x77 && g_bus.en_bmp_77)) {
        u8 reg = tx[0];
        u8 is_bme = (addr == 0x76 && g_bus.en_bme_76) ? 1 : 0;
        if (reg == 0xD0) { rx[0] = is_bme ? 0x60 : 0x58; return 0; }
        if (reg == 0x88) {
            u32 n = rx_len < 26 ? rx_len : 26;
            memcpy(rx, k_bme_cal_88, n);
            return 0;
        }
        if (reg == 0xE1 && is_bme) {
            u32 n = rx_len < 7 ? rx_len : 7;
            memcpy(rx, k_bme_cal_e1, n);
            return 0;
        }
        if (reg == 0xF3) {
            if (g_bus.bmx_busy_polls > 0) {
                g_bus.bmx_busy_polls--;
                rx[0] = 0x08; /* measuring */
            } else {
                rx[0] = 0x00; /* ready */
            }
            return 0;
        }
        if (reg == 0xF7) {
            if (is_bme && g_bus.bme_nack_data) return 1;
            u32 n = rx_len < 8 ? rx_len : 8;
            memcpy(rx, k_bme_raw8, n);
            return 0;
        }
        return 1;
    }

    /* SHTC3 Read ID (0xEFC8) */
    if (addr == 0x70 && g_bus.en_shtc3) {
        if (!g_bus.shtc3_awake) return 1;
        if (tx_len == 2 && tx[0] == 0xEF && tx[1] == 0xC8 && rx_len >= 3) {
            rx[0] = 0x08; rx[1] = 0x07; rx[2] = sens_crc8(0x08, 0x07);
            return 0;
        }
        return 1;
    }

    /* INA219 @ 0x40 */
    if (addr == 0x40 && g_bus.en_ina219) {
        u8 reg = tx[0];
        if (rx_len < 2) return 1;
        if (reg == 0xFF) { rx[0] = 0x00; rx[1] = 0x00; return 0; } /* not INA226 */
        if (reg == 0x00) { rx[0] = (u8)(g_bus.ina219_cfg >> 8); rx[1] = (u8)g_bus.ina219_cfg; return 0; }
        if (reg == 0x02) {
            u16 bv = 0x2000u; /* (0x2000>>3)*4mV = 4096mV */
            if (g_bus.ina219_cnvr_polls > 0) g_bus.ina219_cnvr_polls--;
            else bv |= 0x0002u; /* CNVR ready */
            rx[0] = (u8)(bv >> 8); rx[1] = (u8)bv;
            return 0;
        }
        if (reg == 0x04) {
            if (g_bus.ina219_nack_cur) return 1;
            rx[0] = 0x03; rx[1] = 0xE8; /* 1000 * 100uA = 100mA */
            return 0;
        }
        if (reg == 0x03) { rx[0] = 0x00; rx[1] = 0xCD; return 0; } /* 205 * 2mW = 410mW */
        return 1;
    }

    /* INA226 */
    if (g_bus.ina226_addr && addr == g_bus.ina226_addr) {
        u8 reg = tx[0];
        if (rx_len < 2) return 1;
        if (reg == 0xFF) { rx[0] = (u8)(g_bus.ina226_die >> 8); rx[1] = (u8)g_bus.ina226_die; return 0; }
        if (reg == 0x00) { rx[0] = (u8)(g_bus.ina226_cfg >> 8); rx[1] = (u8)g_bus.ina226_cfg; return 0; }
        if (reg == 0x06) {
            u16 m = 0x0000u;
            if (g_bus.ina226_cvrf_polls > 0) g_bus.ina226_cvrf_polls--;
            else m = 0x0008u; /* CVRF ready */
            rx[0] = (u8)(m >> 8); rx[1] = (u8)m;
            return 0;
        }
        if (reg == 0x02) { rx[0] = 0x0C; rx[1] = 0x80; return 0; } /* 3200 * 1.25mV = 4000mV */
        if (reg == 0x04) { rx[0] = 0x10; rx[1] = 0x00; return 0; }
        if (reg == 0x03) { rx[0] = 0x80; rx[1] = 0x00; return 0; }
        return 1;
    }

    /* SHT3X status read (0xF32D) */
    if (g_bus.sht3x_addr && addr == g_bus.sht3x_addr) {
        if (tx_len == 2 && tx[0] == 0xF3 && tx[1] == 0x2D && rx_len >= 3) {
            rx[0] = 0x80; rx[1] = 0x10; rx[2] = sens_crc8(0x80, 0x10);
            return 0;
        }
        return 1;
    }

    /* DS3231 RTC @ 0x68: 2026-06-15 12:30:45 UTC = 1781526645 */
    if (addr == 0x68 && g_bus.en_ds3231) {
        static const u8 k_ds[16] = {
            0x45, 0x30, 0x12, 0x01, 0x15, 0x06, 0x26, /* 0x00..0x06 */
            0,0,0,0,0,0,0,                            /* 0x07..0x0D */
            0x1C, 0x00                                /* 0x0E ctrl, 0x0F status */
        };
        u8 reg = tx[0];
        if (reg + rx_len > 16) return 1;
        memcpy(rx, k_ds + reg, rx_len);
        if (g_bus.ds3231_osf_fault && reg <= 0x0F && reg + rx_len > 0x0F) {
            rx[0x0F - reg] = 0x80; /* OSF set */
        }
        return 0;
    }

    return 1;
}

/* ---------- Unified I2C HAL Transport Mock (all 3 ISAs) ---------- */
u32 hal_i2c_set_bus(u32 bus) {
    if (bus == 0u) {
        g_sim_bus_idx = 0u;
        return 1u;
    }
    if (bus == 1u && g_board_desc[BDESC_BOARD_ID] == BOARD_HELTEC_V4) {
        g_sim_bus_idx = 1u;
        g_bus1_select_cnt++;
        return 1u;
    }
    g_sim_bus_idx = 0u;
    return 0u;
}
void hal_i2c_init(void) {}
static u32 scan_probes;
u32  hal_i2c_probe(u32 addr) {
    scan_probes++;
    if (g_bus.twim_stuck_fault) return 2u;
    return sim_addr_present(addr) ? 0u : 1u;
}
u32  hal_i2c_write(u32 addr, const u8 *tx, u32 len) {
    return sim_i2c_write(addr, tx, len);
}
u32  hal_i2c_read(u32 addr, u8 *rx, u32 len) {
    return sim_i2c_read(addr, rx, len);
}
u32  hal_i2c_write_read(u32 addr, const u8 *tx, u32 tx_len, u8 *rx, u32 rx_len) {
    return sim_i2c_wr_rd(addr, tx, tx_len, rx, rx_len);
}

/* ---------- CayenneLPP Wire Parser Helper ---------- */
typedef struct {
    u32 count;
    u32 temp_cnt;
    u32 hum_cnt;
    u32 baro_cnt;
    u32 volt_cnt;
    u32 curr_cnt;
    u32 pow_cnt;
    i32 first_temp_dc;
    u32 first_baro_dhpa;
    u32 first_volt_cv;
} LppSummary;

static void parse_lpp_strict(const u8 *buf, u32 len, LppSummary *s, int allow_zero_pad) {
    memset(s, 0, sizeof(*s));
    u32 p = 0;
    while (p < len) {
        if (allow_zero_pad && buf[p] == 0) {
            CHECK(len - p < 16, "lpp_aes_pad_len");
            for (u32 k = p; k < len; k++) CHECK_EQ(buf[k], 0u, "lpp_aes_pad_zero");
            p = len;
            break;
        }
        CHECK(p + 2 <= len, "lpp_hdr_bounds");
        u8 ch = buf[p];
        u8 ty = buf[p + 1];
        CHECK(ch >= 2 && ch <= 15, "lpp_ch_range");
        p += 2;
        s->count++;
        if (ty == LPP_TEMPERATURE) {
            CHECK(p + 2 <= len, "lpp_temp_len");
            i16 v = (i16)(((u16)buf[p] << 8) | buf[p + 1]);
            if (s->temp_cnt == 0) s->first_temp_dc = v;
            CHECK(v >= 150 && v <= 300, "lpp_temp_sane"); /* 15.0..30.0 C */
            s->temp_cnt++;
            p += 2;
        } else if (ty == LPP_HUMIDITY) {
            CHECK(p + 1 <= len, "lpp_hum_len");
            u8 h = buf[p]; /* 0.5% units */
            CHECK(h >= 60 && h <= 140, "lpp_hum_sane"); /* 30..70 % */
            s->hum_cnt++;
            p += 1;
        } else if (ty == LPP_BAROMETER) {
            CHECK(p + 2 <= len, "lpp_baro_len");
            u16 b = (u16)(((u16)buf[p] << 8) | buf[p + 1]); /* 0.1 hPa */
            if (s->baro_cnt == 0) s->first_baro_dhpa = b;
            CHECK(b >= 10050 && b <= 10080, "lpp_baro_sane"); /* ~1006.5 hPa */
            s->baro_cnt++;
            p += 2;
        } else if (ty == LPP_VOLTAGE) {
            CHECK(p + 2 <= len, "lpp_volt_len");
            u16 v = (u16)(((u16)buf[p] << 8) | buf[p + 1]); /* 0.01 V */
            if (s->volt_cnt == 0) s->first_volt_cv = v;
            CHECK(v >= 390 && v <= 420, "lpp_volt_sane"); /* 3.90..4.20 V */
            s->volt_cnt++;
            p += 2;
        } else if (ty == LPP_CURRENT) {
            CHECK(p + 2 <= len, "lpp_curr_len");
            s->curr_cnt++;
            p += 2;
        } else if (ty == LPP_POWER) {
            CHECK(p + 2 <= len, "lpp_pow_len");
            s->pow_cnt++;
            p += 2;
        } else {
            t_fail("lpp_unknown_type", "unexpected LPP type", ty, 0);
        }
    }
    CHECK_EQ(p, len, "lpp_exact_end");
}

/* ---------- Mock FlashOps for MCRS Repeater Calibration Test ---------- */
#define SIM_FLASH_SECTORS 16
#define SIM_FLASH_SIZE    (SIM_FLASH_SECTORS * 4096)
static ALIGN4 u8 g_sim_flash[SIM_FLASH_SIZE];

#define SFL_OK  0u
#define SFL_ERR 1u

static u32 sim_fl_read(void *ctx, u32 addr, u8 *dst, u32 len) {
    (void)ctx;
    if (addr + len > SIM_FLASH_SIZE) return SFL_ERR;
    memcpy(dst, g_sim_flash + addr, len);
    return SFL_OK;
}
static u32 sim_fl_write(void *ctx, u32 addr, const u8 *src, u32 len) {
    (void)ctx;
    if (addr + len > SIM_FLASH_SIZE) return SFL_ERR;
    for (u32 i = 0; i < len; i++) g_sim_flash[addr + i] &= src[i];
    return SFL_OK;
}
static u32 sim_fl_erase(void *ctx, u32 addr, u32 len) {
    (void)ctx;
    if ((addr & 4095u) || addr + len > SIM_FLASH_SIZE) return SFL_ERR;
    memset(g_sim_flash + addr, 0xFF, len);
    return SFL_OK;
}
typedef struct {
    u32 (*read)(void *, u32, u8 *, u32);
    u32 (*write)(void *, u32, const u8 *, u32);
    u32 (*erase)(void *, u32, u32);
    void *ctx;
} SimFlashOps;
static const SimFlashOps k_sim_fl = { sim_fl_read, sim_fl_write, sim_fl_erase, 0 };

static ALIGN4 u8 g_node[NODE_STRUCT_SIZE];
static ALIGN4 u8 g_scratch_4k[4096];

/* ============================================================================
 * Test 1: Empty I2C Bus (all NACKs) — must never hang or corrupt buffers
 * ============================================================================ */
static void test_1_empty_bus(void) {
    sim_bus_reset();
    memset(g_node, 0, sizeof(g_node));
    wr_le16(g_node + NODE_OFF_BATT_MV, 4120);

    scan_probes = 0u;
    hal_sensors_init(g_node);
    u32 startup_probes = scan_probes;

    u8 lpp[128];
    memset(lpp, 0xAA, sizeof(lpp));
    u32 pos = hal_sensors_poll_lpp(lpp, sizeof(lpp), 4);
    CHECK_EQ(pos, 4u, "empty_lpp_unchanged");
    CHECK_EQ(lpp[4], 0xAAu, "empty_lpp_untouched");

    u8 scan[160];
    memset(scan, 0, sizeof(scan));
    u32 slen = hal_sensors_format_scan(scan, sizeof(scan) - 1);
    CHECK_EQ(scan_probes - startup_probes, 0x77u - 0x08u + 1u, "one_explicit_scan");
    CHECK_EQ(startup_probes, 0u, "no_unused_startup_scan");
    CHECK(slen > 0, "empty_scan_nonempty");
    CHECK(t_strfind((const char *)scan, slen, "none") >= 0 ||
          t_strfind((const char *)scan, slen, "nothing") >= 0, "empty_scan_says_none");

    u8 rdg[256];
    memset(rdg, 0, sizeof(rdg));
    u32 rlen = hal_sensors_format_readings(g_node, rdg, sizeof(rdg) - 1);
    CHECK(rlen > 0, "empty_readings_nonempty");
    CHECK(t_strfind((const char *)rdg, rlen, "4120") >= 0, "empty_readings_has_batt");

    t_pass("sensors_empty_i2c_bus");
}

/* ============================================================================
 * Test 2: Full Multi-Sensor Discovery, Polling, Power-Down & DS3231 RTC Sync
 * ============================================================================ */
static void test_2_full_sensor_suite(void) {
    sim_bus_reset();
    memset(g_node, 0, sizeof(g_node));
    wr_le16(g_node + NODE_OFF_BATT_MV, 4120);

    /* Populate virtual bus with all simultaneously-addressable sensors */
    g_bus.en_aht      = 1;     /* 0x38 */
    g_bus.en_bme_76   = 1;     /* 0x76 (BME280) */
    g_bus.en_bmp_77   = 1;     /* 0x77 (BMP280 — ARM/Xtensa also detect) */
    g_bus.en_shtc3    = 1;     /* 0x70 */
    g_bus.en_ina219   = 1;     /* 0x40 */
#if defined(ARCH_RV32)
    g_bus.ina226_addr = 0x41;  /* RV32 probes INA226 on 0x40..0x43 */
    g_bus.sht4x_addr  = 0x44;
    g_bus.sht3x_addr  = 0x45;
#else
    /* ARM & Xtensa: INA226 @ 0x44 MUST take priority over SHT4X/SHT3X! */
    g_bus.ina226_addr = 0x44;
    g_bus.sht4x_addr  = 0x45;
#endif
    g_bus.en_ds3231   = 1;     /* 0x68 */
    g_bus.en_unk_55   = 1;     /* 0x55 unknown device */

    hal_sensors_init(g_node);

    /* DS3231 must have synced node->rtc_sec to 2026-06-15 12:30:45 UTC (1781526645) */
    u32 rtc = rd_le32(g_node + NODE_OFF_RTC_SEC);
    CHECK(rtc >= 1781526600u && rtc <= 1781526700u, "ds3231_rtc_synced");

    /* Verify low-power sleep/power-down commands were sent during init */
    CHECK(g_bus.shtc3_sleep_cnt >= 1, "shtc3_slept_after_init");
    CHECK_EQ(g_bus.shtc3_awake, 0u, "shtc3_asleep_idle");
    CHECK(g_bus.ina219_pd_cnt >= 1, "ina219_powerdown_init");
    CHECK(g_bus.ina226_pd_cnt >= 1, "ina226_powerdown_init");

    /* Poll CayenneLPP for all sensors */
    u8 lpp[200];
    memset(lpp, 0, sizeof(lpp));
    u32 lpp_len = hal_sensors_poll_lpp(lpp, sizeof(lpp), 0);
    CHECK(lpp_len >= 40, "full_lpp_len");

    LppSummary sum;
    parse_lpp_strict(lpp, lpp_len, &sum, 0);
    CHECK(sum.temp_cnt >= 4, "full_lpp_temps");
    CHECK(sum.hum_cnt  >= 4, "full_lpp_hums");
    CHECK(sum.baro_cnt >= 1, "full_lpp_baros");
    CHECK(sum.volt_cnt >= 2, "full_lpp_volts");
    CHECK(sum.curr_cnt >= 2, "full_lpp_currs");
    CHECK(sum.pow_cnt  >= 2, "full_lpp_pows");

    /* Verify sleep/power-down sent AGAIN after polling */
    CHECK(g_bus.shtc3_sleep_cnt >= 2, "shtc3_slept_after_poll");
    CHECK_EQ(g_bus.shtc3_awake, 0u, "shtc3_asleep_after_poll");
    CHECK(g_bus.ina219_pd_cnt >= 2, "ina219_powerdown_after_poll");
    CHECK(g_bus.ina226_pd_cnt >= 2, "ina226_powerdown_after_poll");
    CHECK_EQ(g_bus.ina219_cfg & 7u, 0u, "ina219_left_powered_down");
    CHECK_EQ(g_bus.ina226_cfg & 7u, 0u, "ina226_left_powered_down");

    /* Verify scan string contains all detected sensors + unknown 0x55 */
    u8 scan[256];
    memset(scan, 0, sizeof(scan));
    u32 slen = hal_sensors_format_scan(scan, sizeof(scan) - 1);
    CHECK(t_strfind((const char *)scan, slen, "AHTX0")  >= 0, "scan_aht");
    CHECK(t_strfind((const char *)scan, slen, "BME280") >= 0, "scan_bme");
    CHECK(t_strfind((const char *)scan, slen, "SHTC3")  >= 0, "scan_shtc3");
    CHECK(t_strfind((const char *)scan, slen, "SHT4X")  >= 0, "scan_sht4x");
    CHECK(t_strfind((const char *)scan, slen, "INA219") >= 0, "scan_ina219");
    CHECK(t_strfind((const char *)scan, slen, "INA226") >= 0, "scan_ina226");
    CHECK(t_strfind((const char *)scan, slen, "DS3231") >= 0, "scan_ds3231");
    CHECK(t_strfind((const char *)scan, slen, "0x55")   >= 0, "scan_unk_0x55");

    /* Verify formatted readings string includes battery + temp + baro + voltage */
    u8 rdg[512];
    memset(rdg, 0, sizeof(rdg));
    u32 rlen = hal_sensors_format_readings(g_node, rdg, sizeof(rdg) - 1);
    CHECK(rlen > 40, "full_readings_len");
    CHECK(t_strfind((const char *)rdg, rlen, "4120") >= 0, "rdg_batt");
    CHECK(t_strfind((const char *)rdg, rlen, "hPa")  >= 0, "rdg_baro");
    CHECK(t_strfind((const char *)rdg, rlen, "mW")   >= 0, "rdg_power");

    t_pass("sensors_full_8chip_probe_lpp_powerdown_rtc");
}

/* Both INA226 revisions also ACK INA219 configuration writes at 0x40. */
static void test_ina226_at_40(void) {
    for (u16 die = 0x2260u; die <= 0x2261u; die++) {
        sim_bus_reset();
        g_bus.ina226_addr = 0x40;
        g_bus.ina226_die = die;
        u8 scan[64];
        u32 n = hal_sensors_format_scan(scan, sizeof(scan));
        CHECK(t_strfind((const char *)scan, n, "INA226 0x40") >= 0, "scan_ina226_at_40");
        CHECK(t_strfind((const char *)scan, n, "INA219") < 0, "no_false_ina219");
        CHECK_EQ(g_bus.ina226_cal, 2097u, "ina226_cal_at_40");

        u8 lpp[32];
        u32 len = hal_sensors_poll_lpp(lpp, sizeof(lpp), 0);
        LppSummary sum;
        parse_lpp_strict(lpp, len, &sum, 0);
        CHECK_EQ(sum.volt_cnt, 1u, "ina226_voltage_at_40");
        CHECK_EQ(sum.curr_cnt, 1u, "ina226_current_at_40");
        CHECK_EQ(sum.pow_cnt, 1u, "ina226_power_at_40");
        CHECK_EQ(g_bus.ina226_cfg, 0x4520u, "ina226_power_down_at_40");
    }
    t_pass("ina226_discovery_and_telemetry_at_40");
}

/* ============================================================================
 * Test 3: Alternate Chips (BMP280-only @ 0x76, SHT3X @ 0x44) & DS3231 OSF Reject
 * ============================================================================ */
static void test_3_bmp280_sht3x_and_osf_reject(void) {
    sim_bus_reset();
    memset(g_node, 0, sizeof(g_node));
    g_bus.en_bmp_76        = 1; /* BMP280 chip_id 0x58 @ 0x76 */
    g_bus.sht3x_addr       = 0x44;
    g_bus.en_ds3231        = 1;
    g_bus.ds3231_osf_fault = 1; /* Oscillator Stop Flag set -> MUST NOT sync RTC */

    hal_sensors_init(g_node);

    /* OSF set -> node->rtc_sec must remain 0 */
    CHECK_EQ(rd_le32(g_node + NODE_OFF_RTC_SEC), 0u, "ds3231_osf_rejected");

    u8 scan[160];
    memset(scan, 0, sizeof(scan));
    u32 slen = hal_sensors_format_scan(scan, sizeof(scan) - 1);
    CHECK(t_strfind((const char *)scan, slen, "BMP280") >= 0, "scan_bmp280_only");
    CHECK(t_strfind((const char *)scan, slen, "SHT3X")  >= 0, "scan_sht3x");
    CHECK(t_strfind((const char *)scan, slen, "SHT4X")  <  0, "scan_no_false_sht4x");

    u8 lpp[128];
    u32 lpp_len = hal_sensors_poll_lpp(lpp, sizeof(lpp), 0);
    LppSummary sum;
    parse_lpp_strict(lpp, lpp_len, &sum, 0);
    /* BMP280 = temp + baro (NO hum), SHT3X = temp + hum */
    CHECK_EQ(sum.temp_cnt, 2u, "alt_temp_cnt");
    CHECK_EQ(sum.baro_cnt, 1u, "alt_baro_cnt");
    CHECK_EQ(sum.hum_cnt,  1u, "alt_hum_cnt");

    t_pass("sensors_bmp280_sht3x_and_ds3231_osf_reject");
}

/* ============================================================================
 * Test 4: Fault Injection — Busy Flags, Mid-Read NACKs & LPP Capacity Guard
 * ============================================================================ */
static void test_4_fault_injection_and_bounds(void) {
    sim_bus_reset();
    memset(g_node, 0, sizeof(g_node));
    g_bus.en_aht    = 1;
    g_bus.en_bme_76 = 1;
    g_bus.en_ina219 = 1;
    g_bus.en_shtc3  = 1;
    hal_sensors_init(g_node);

    u32 pd_before = g_bus.ina219_pd_cnt;

    /* Inject faults on AHTX0 (busy bit), BME280 (data NACK), INA219 (cur NACK) */
    g_bus.aht_busy_fault  = 1;
    g_bus.bme_nack_data   = 1;
    g_bus.ina219_nack_cur = 1;

    u8 lpp[128];
    u32 lpp_len = hal_sensors_poll_lpp(lpp, sizeof(lpp), 0);

    /* INA219 MUST STILL be powered down even when current read NACKs! */
    CHECK(g_bus.ina219_pd_cnt > pd_before, "ina219_powerdown_on_error");
    CHECK_EQ(g_bus.ina219_cfg & 7u, 0u, "ina219_cfg_pd_on_error");

    /* Only SHTC3 succeeded -> exactly 1 temp + 1 hum */
    LppSummary sum;
    parse_lpp_strict(lpp, lpp_len, &sum, 0);
    CHECK_EQ(sum.temp_cnt, 1u, "fault_only_shtc3_temp");
    CHECK_EQ(sum.hum_cnt,  1u, "fault_only_shtc3_hum");
    CHECK_EQ(sum.baro_cnt, 0u, "fault_bme_skipped");
    CHECK_EQ(sum.volt_cnt, 0u, "fault_ina_skipped");

    /* Buffer capacity guard: tiny buffer with sentinel canary bytes */
    g_bus.aht_busy_fault  = 0;
    g_bus.bme_nack_data   = 0;
    g_bus.ina219_nack_cur = 0;
    u8 tight[24];
    memset(tight, 0x5A, sizeof(tight));
    u32 capped = hal_sensors_poll_lpp(tight, 10, 0);
    CHECK(capped <= 10, "lpp_cap_respected");
    for (u32 i = 10; i < sizeof(tight); i++) {
        CHECK_EQ(tight[i], 0x5Au, "lpp_canary_intact");
    }

    /* Unified I2C bus-stuck detection (hal_i2c_probe returns 2) */
    g_bus.twim_stuck_fault = 1;
    scan_probes = 0u;
    u8 scan[160];
    memset(scan, 0, sizeof(scan));
    u32 slen = hal_sensors_format_scan(scan, sizeof(scan) - 1);
    CHECK(t_strfind((const char *)scan, slen, "stuck") >= 0, "i2c_stuck_reported");
    CHECK_EQ(scan_probes, 1u, "stop_after_first_stuck_probe");
    g_bus.twim_stuck_fault = 0;

    t_pass("sensors_fault_nack_busy_powerdown_and_bounds");
}

/* ============================================================================
 * Test 5: Repeater CLI Integration (`sensor scan`, `sensors`, `telemetry`)
 * ============================================================================ */
static void test_5_repeater_cli_sensors(void) {
    sim_bus_reset();
    memset(g_node, 0, sizeof(g_node));
    wr_le16(g_node + NODE_OFF_BATT_MV, 3985);
    g_bus.en_bme_76 = 1;
    g_bus.en_ina219 = 1;
    hal_sensors_init(g_node);

    u8 out[320];
    u32 n;

    memset(out, 0, sizeof(out));
    n = mc_repeater_cli(g_node, (const u8 *)"sensor scan", 11, out, sizeof(out) - 1);
    CHECK(n > 4, "cli_sensor_scan_len");
    CHECK(t_strfind((const char *)out, n, "BME280") >= 0, "cli_sensor_scan_bme");
    CHECK(t_strfind((const char *)out, n, "INA219") >= 0, "cli_sensor_scan_ina");

    memset(out, 0, sizeof(out));
    n = mc_repeater_cli(g_node, (const u8 *)"sensors", 7, out, sizeof(out) - 1);
    CHECK(n > 10, "cli_sensors_len");
    CHECK(t_strfind((const char *)out, n, "hPa") >= 0, "cli_sensors_baro");
    CHECK(t_strfind((const char *)out, n, "mW")  >= 0, "cli_sensors_power");

    memset(out, 0, sizeof(out));
    n = mc_repeater_cli(g_node, (const u8 *)"telemetry", 9, out, sizeof(out) - 1);
    CHECK(n > 10, "cli_telemetry_len");
    CHECK(t_strfind((const char *)out, n, "hPa") >= 0, "cli_telemetry_baro");

    t_pass("repeater_cli_sensor_scan_and_telemetry");
}

/* ============================================================================
 * Test 5b: Repeater CLI/Telemetry MCU Temperature Validity (good->invalid->good)
 * ============================================================================ */
static void test_5_mcu_temp_validity(void) {
    sim_bus_reset();
    memset(g_node, 0, sizeof(g_node));
    wr_le16(g_node + NODE_OFF_BATT_MV, 4000);
    g_bus.en_bme_76 = 1;
    hal_sensors_init(g_node);

    u8 out[320];
    u32 n;

    g_sim_temp_dc = 265; /* 26.5 C */
    memset(out, 0, sizeof(out));
    n = mc_repeater_cli(g_node, (const u8 *)"telemetry", 9, out, sizeof(out) - 1);
    CHECK(n > 10, "cli_temp_good_len");
    CHECK(t_strfind((const char *)out, n, "mcu=26.5C") >= 0, "cli_temp_good_shows");
    CHECK_EQ(g_node[NODE_OFF_TEMP_VALID], 1u, "cli_temp_good_valid");
    CHECK_EQ(rd_le16(g_node + NODE_OFF_TEMP_DC), 265u, "cli_temp_good_value");

    g_sim_temp_dc = MC_TEMP_INVALID;
    memset(out, 0, sizeof(out));
    n = mc_repeater_cli(g_node, (const u8 *)"sensors", 7, out, sizeof(out) - 1);
    CHECK(n > 10, "cli_temp_invalid_len");
    CHECK(t_strfind((const char *)out, n, "mcu=") < 0, "cli_temp_invalid_hidden");
    CHECK_EQ(g_node[NODE_OFF_TEMP_VALID], 0u, "cli_temp_invalid_cleared");
    CHECK_EQ(rd_le16(g_node + NODE_OFF_TEMP_DC), 265u, "cli_temp_invalid_keeps_last_good");

    g_sim_temp_dc = 281; /* 28.1 C */
    memset(out, 0, sizeof(out));
    n = mc_repeater_cli(g_node, (const u8 *)"telemetry", 9, out, sizeof(out) - 1);
    CHECK(n > 10, "cli_temp_recovered_len");
    CHECK(t_strfind((const char *)out, n, "mcu=28.1C") >= 0, "cli_temp_recovered_shows");
    CHECK_EQ(g_node[NODE_OFF_TEMP_VALID], 1u, "cli_temp_recovered_valid");
    CHECK_EQ(rd_le16(g_node + NODE_OFF_TEMP_DC), 281u, "cli_temp_recovered_value");

    g_sim_temp_dc = 265;
    t_pass("repeater_cli_mcu_temp_good_invalid_good");
}

/* ============================================================================
 * Test 6: MCRS Flash Repeater Prefs Calibration Persistence (lat/lon/adc_mult/loc)
 * ============================================================================ */
static void test_6_mcrs_calibration_persistence(void) {
    memset(g_sim_flash, 0xFF, sizeof(g_sim_flash));
    memset(g_node, 0, sizeof(g_node));

    /* Blob 1 = Prefs at data_base + 2*4096 (sectors 2 & 3) */
    const char *prefs =
        "name=SensNode\n"
        "lat=55.123456\n"
        "lon=-73.654321\n"
        "adc_mult=1.250\n"
        "advert_loc_policy=2\n";
    u32 ok = mc_storage_save_pair_safe(&k_sim_fl, 2 * 4096, 3 * 4096,
                                       (const u8 *)prefs, (u32)strlen(prefs));
    CHECK_EQ(ok, 1u, "mcrs_save_prefs");

    mc_repeater_load_mcrs_flash(g_node, &k_sim_fl, 0, g_scratch_4k);

    CHECK_EQ((u32)rd_le32(g_node + NODE_OFF_LAT), (u32)55123456, "mcrs_lat_loaded");
    CHECK_EQ((u32)rd_le32(g_node + NODE_OFF_LON), (u32)(-73654321), "mcrs_lon_neg_loaded");
    CHECK_EQ(rd_le16(g_node + NODE_OFF_ADC_MULT_X1000), 1250u, "mcrs_adc_mult_loaded");
    CHECK_EQ(g_node[NODE_OFF_ADVERT_LOC_POLICY], 2u, "mcrs_advert_loc_loaded");

    t_pass("mcrs_repeater_calibration_lat_lon_adc_mult");
}

#if defined(ARCH_ARM)
extern u32 mc_companion_handle_frame(void *, const u8 *, u32, u8 *, u32);
extern u32 mc_companion_load_prefs(void *, const void *, u32, u8 *);
extern u32 mc_companion_save_prefs(void *, const void *, u32, u8 *);

static void check_t096_adc_record(const char *prefs, u16 expect) {
    memset(g_sim_flash, 0xFF, sizeof(g_sim_flash));
    memset(g_node, 0, sizeof(g_node));
    CHECK_EQ(mc_storage_save_pair_safe(&k_sim_fl, 0x2000, 0x3000,
             (const u8 *)prefs, (u32)strlen(prefs)), 1u, "t096_adc_seed");
    CHECK_EQ(mc_companion_load_prefs(g_node, &k_sim_fl, 0, g_scratch_4k), 1u, "t096_adc_load");
    CHECK_EQ(rd_le16(g_node + NODE_OFF_ADC_MULT_X1000), expect, "t096_adc_value");
}

static void test_t096_adc_prefs(void) {
    /* Actual T096 nominal scale, encoded in its ARM g_board_desc. */
    wr_le16(g_board_desc + BDESC_BATT_SCALE, 4307u);

    memset(g_sim_flash, 0xFF, sizeof(g_sim_flash));
    memset(g_node, 0, sizeof(g_node));
    /* Set it via the companion console command, then save and reload. */
    static const char cmd[] = "set adc.multiplier 4.900";
    u8 frame[4u + sizeof(cmd) - 1u], response[64];
    frame[0] = COMP_FRAME_IN;
    wr_le16(frame + 1u, sizeof(cmd)); /* command byte + text, without terminator */
    frame[3] = CMD_RUN_CLI_COMMAND;
    memcpy(frame + 4u, cmd, sizeof(cmd) - 1u);
    CHECK(mc_companion_handle_frame(g_node, frame, sizeof(frame), response, sizeof(response)) >= 4u, "t096_adc_cli");
    CHECK_EQ(response[3], RESP_CODE_CLI_REPLY, "t096_adc_cli_reply");
    CHECK_EQ(rd_le16(g_node + NODE_OFF_ADC_MULT_X1000), 4900u, "t096_adc_cli_set");
    CHECK_EQ(mc_companion_save_prefs(g_node, &k_sim_fl, 0, g_scratch_4k), 1u, "t096_adc_native_save");
    memset(g_node, 0, sizeof(g_node));
    CHECK_EQ(mc_companion_load_prefs(g_node, &k_sim_fl, 0, g_scratch_4k), 1u, "t096_adc_native_reload");
    CHECK_EQ(rd_le16(g_node + NODE_OFF_ADC_MULT_X1000), 4900u, "t096_adc_native_retained");

    static const char lsb_cmd[] = "set adc.multiplier.lsb 4.307";
    u8 lsb_frame[4u + sizeof(lsb_cmd) - 1u];
    lsb_frame[0] = COMP_FRAME_IN;
    wr_le16(lsb_frame + 1u, sizeof(lsb_cmd));
    lsb_frame[3] = CMD_RUN_CLI_COMMAND;
    memcpy(lsb_frame + 4u, lsb_cmd, sizeof(lsb_cmd) - 1u);
    CHECK(mc_companion_handle_frame(g_node, lsb_frame, sizeof(lsb_frame), response, sizeof(response)) >= 4u, "t096_adc_lsb_cli");
    CHECK_EQ(response[3], RESP_CODE_CLI_REPLY, "t096_adc_lsb_cli_reply");
    CHECK_EQ(rd_le16(g_node + NODE_OFF_ADC_MULT_X1000), 0x8000u | 4307u, "t096_adc_lsb_cli_set");
    CHECK_EQ(mc_companion_save_prefs(g_node, &k_sim_fl, 0, g_scratch_4k), 1u, "t096_adc_lsb_save");
    memset(g_node, 0, sizeof(g_node));
    CHECK_EQ(mc_companion_load_prefs(g_node, &k_sim_fl, 0, g_scratch_4k), 1u, "t096_adc_lsb_reload");
    CHECK_EQ(rd_le16(g_node + NODE_OFF_ADC_MULT_X1000), 0x8000u | 4307u, "t096_adc_lsb_retained");

    /* With no writer signature, calibration must not be discarded. */
    check_t096_adc_record("adc_mult=4.900\n", 4900u);
    check_t096_adc_record("rtpath=0\nmulti_acks=0\nadc_mult=4.900\n", 4900u);
    check_t096_adc_record("multi_ack=0\nadc_mult=4.900\nrt_path=0\n", 0u);
    check_t096_adc_record("rt_path=0\nmulti_ack=0\nadc_mult=4.800\n", 4800u);
    check_t096_adc_record("multi_ack=0\nadc_mult=4.900\nrt_path=0\nrtpath=0\n", 4900u);

    wr_le16(g_board_desc + BDESC_BATT_SCALE, 0u);
    t_pass("t096_companion_adc_prefs");
}
#endif

/* ============================================================================
 * Test 7: Remote Air Telemetry Request (mc_repeater_rx_admin_pkt + live I2C LPP)
 * ============================================================================ */
static void test_7_remote_telem_ota_lpp(void) {
    static const u8 seed_r[32] = { 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x28 };
    static const u8 seed_a[32] = { 0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8 };
    ALIGN4 u8 prv_a[64], pub_a[32], shared[32];
    ALIGN4 u8 req_pkt[300], rep_pkt[300];
    ALIGN4 u8 plain[32], dec[200];

    sim_bus_reset();
    g_bus.en_bme_76 = 1;
    g_bus.en_ina219 = 1;

    memset(g_node, 0, sizeof(g_node));
    mc_ed25519_from_seed(seed_r, g_node + NODE_OFF_PRV_KEY, g_node + NODE_OFF_PUB_KEY);
    mc_ed25519_from_seed(seed_a, prv_a, pub_a);
    g_node[NODE_OFF_ROLE] = MC_ADV_TYPE_REPEATER;
    wr_le16(g_node + NODE_OFF_BATT_MV, 4050);
    g_node[NODE_OFF_TEMP_VALID] = 1;
    wr_le16(g_node + NODE_OFF_TEMP_DC, 245); /* 24.5 C */

    hal_sensors_init(g_node);

    /* Grant Alice admin ACL on repeater */
    CHECK_EQ(mc_repeater_acl_upsert(pub_a, 3, 1750000000u), 1u, "telem_acl_upsert");

    /* Build encrypted REQ_TYPE_GET_TELEMETRY_DATA (0x03) packet */
    CHECK_EQ(mc_ed25519_key_exchange(prv_a, g_node + NODE_OFF_PUB_KEY, shared), 1u, "telem_ecdh");
    wr_le32(plain + 0, 1750000010u);
    plain[4] = 0x03; /* REQ_TYPE_GET_TELEMETRY_DATA */
    plain[5] = 0xFF; plain[6] = 0xFF; plain[7] = 0xFF;

    memset(req_pkt, 0, sizeof(req_pkt));
    req_pkt[PKT_OFF_HEADER] = (u8)((MC_PT_REQ << 2) | MC_ROUTE_DIRECT);
    req_pkt[PKT_OFF_PAYLOAD + 0] = g_node[NODE_OFF_PUB_KEY];
    req_pkt[PKT_OFF_PAYLOAD + 1] = pub_a[0];
    u32 enc_len = mc_encrypt_then_mac(shared, req_pkt + PKT_OFF_PAYLOAD + 2, plain, 8);
    wr_le16(req_pkt + PKT_OFF_PAYLOAD_LEN, (u16)(2 + enc_len));

    memset(rep_pkt, 0, sizeof(rep_pkt));
    CHECK_EQ(mc_repeater_rx_admin_pkt(g_node, req_pkt, rep_pkt, 0), 1u, "telem_admin_replied");

    u32 rpay = rd_le16(rep_pkt + PKT_OFF_PAYLOAD_LEN);
    CHECK(rpay > 20, "telem_reply_pay_len");
    i32 dlen = mc_mac_then_decrypt(shared, dec, rep_pkt + PKT_OFF_PAYLOAD + 2, rpay - 2);
    /* 4B tag + 4B ch1 batt + 4B ch1 mcu temp + ch2 BME280 (11B) + ch3 INA219 (12B) = 35B */
    CHECK(dlen >= 35, "telem_dec_has_i2c_lpp");
    CHECK_EQ(dec[4], 1u, "telem_ch1_batt");
    CHECK_EQ(dec[5], LPP_VOLTAGE, "telem_ch1_volt_type");
    CHECK_EQ(dec[8], 1u, "telem_ch1_temp");
    CHECK_EQ(dec[9], LPP_TEMPERATURE, "telem_ch1_temp_type");

    /* Strictly parse the appended ch2+ I2C LPP records starting at dec+12 (allowing AES-128 zero pad) */
    LppSummary sum;
    parse_lpp_strict(dec + 12, (u32)(dlen - 12), &sum, 1);
    CHECK_EQ(sum.temp_cnt, 1u, "telem_air_bme_temp");
    CHECK_EQ(sum.baro_cnt, 1u, "telem_air_bme_baro");
    CHECK_EQ(sum.hum_cnt,  1u, "telem_air_bme_hum");
    CHECK_EQ(sum.volt_cnt, 1u, "telem_air_ina_volt");
    CHECK_EQ(sum.curr_cnt, 1u, "telem_air_ina_curr");
    CHECK_EQ(sum.pow_cnt,  1u, "telem_air_ina_pow");

    /* Board voltage is absent, external voltage and current still belong to ch3. */
    u16 saved_mv = rd_le16(g_node + NODE_OFF_BATT_MV);
    wr_le16(g_node + NODE_OFF_BATT_MV, 0u);
    wr_le32(plain, 1750000011u);
    enc_len = mc_encrypt_then_mac(shared, req_pkt + PKT_OFF_PAYLOAD + 2, plain, 8);
    wr_le16(req_pkt + PKT_OFF_PAYLOAD_LEN, (u16)(2u + enc_len));
    CHECK_EQ(mc_repeater_rx_admin_pkt(g_node, req_pkt, rep_pkt, 0), 1u, "telem_no_adc_reply");
    rpay = rd_le16(rep_pkt + PKT_OFF_PAYLOAD_LEN);
    CHECK(rpay > 20u, "telem_no_adc_pay_len");
    dlen = mc_mac_then_decrypt(shared, dec, rep_pkt + PKT_OFF_PAYLOAD + 2, rpay - 2);
    CHECK(dlen >= 31, "telem_no_adc_has_i2c");
    CHECK_EQ(dec[5], LPP_TEMPERATURE, "telem_no_adc_temp_first");
    parse_lpp_strict(dec + 8, (u32)(dlen - 8), &sum, 1);
    CHECK_EQ(sum.volt_cnt, 1u, "telem_no_adc_ina_volt");
    CHECK_EQ(sum.curr_cnt, 1u, "telem_no_adc_ina_curr");
    CHECK_EQ(sum.temp_cnt, 1u, "telem_no_adc_air_temp");
    wr_le16(g_node + NODE_OFF_BATT_MV, saved_mv);

    t_pass("repeater_air_telemetry_appends_live_i2c_lpp");
}

/* ============================================================================
 * Test 8: Heltec V4 Secondary I2C1 (GPIO3/4), Piezo Guard & Non-Blocking BLE Pump
 * ============================================================================ */
static void test_8_heltec_v4_i2c1_piezo_and_ble_pump(void) {
    u8 saved_bid = g_board_desc[BDESC_BOARD_ID];
    memset(mc_alert_config, 0, sizeof(mc_alert_config));

    /* 8a. Non-blocking BLE poll yields during AHTX0 (80ms) & INA226 (40ms) reads */
    sim_bus_reset();
    g_board_desc[BDESC_BOARD_ID] = 1u;
    g_buses[0].en_aht = 1;
    g_buses[0].ina226_addr = 0x41;
    hal_sensors_init(g_node);
    g_sim_ble_polls = 0u;
    u8 lpp[64];
    u32 n = hal_sensors_poll_lpp(lpp, sizeof(lpp), 0);
    CHECK(n >= 16u, "ble_pump_lpp_nonempty");
    CHECK(g_sim_ble_polls >= 120u, "ble_pumped_during_aht_and_ina226_waits");

    /* 8b. Heltec V4 (V4.2/V4.3): I2C0 has unknown 0x55, I2C1 (GPIO3/4) has BME280 + SHT4X */
    sim_bus_reset();
    g_board_desc[BDESC_BOARD_ID] = BOARD_HELTEC_V4;
    g_buses[0].en_unk_55 = 1;
    g_buses[1].en_bme_76 = 1;
    g_buses[1].sht4x_addr = 0x44;
    hal_sensors_init(g_node);
    CHECK(g_bus1_select_cnt > 0u, "v4_selected_i2c1");
    CHECK_EQ(g_sim_bus_idx, 0u, "v4_restored_i2c0_after_init");

    u8 scan[256];
    memset(scan, 0, sizeof(scan));
    u32 slen = hal_sensors_format_scan(scan, sizeof(scan) - 1);
    CHECK(t_strfind((const char *)scan, slen, "BME280 0x76") >= 0, "v4_i2c1_scan_bme280");
    CHECK(t_strfind((const char *)scan, slen, "SHT4X 0x44") >= 0, "v4_i2c1_scan_sht4x");
    CHECK(t_strfind((const char *)scan, slen, "0x55") >= 0, "v4_i2c0_scan_unk_preserved");
    CHECK_EQ(g_sim_bus_idx, 0u, "v4_restored_i2c0_after_scan");

    u8 rdg[256];
    memset(rdg, 0, sizeof(rdg));
    u32 rlen = hal_sensors_format_readings(g_node, rdg, sizeof(rdg) - 1);
    CHECK(t_strfind((const char *)rdg, rlen, "BME280:") >= 0, "v4_i2c1_rdg_bme280");
    CHECK(t_strfind((const char *)rdg, rlen, "SHT4X:") >= 0, "v4_i2c1_rdg_sht4x");
    CHECK_EQ(g_sim_bus_idx, 0u, "v4_restored_i2c0_after_rdg");

    /* 8c. Piezo alert active on GPIO4 (mc_alert_config[1] != 0) MUST block I2C1! */
    sim_bus_reset();
    mc_alert_config[1] = 1u; /* single-ended piezo on GPIO4 */
    g_buses[1].en_bme_76 = 1;
    hal_sensors_init(g_node);
    CHECK_EQ(g_bus1_select_cnt, 0u, "v4_piezo_blocks_i2c1_init");
    memset(scan, 0, sizeof(scan));
    slen = hal_sensors_format_scan(scan, sizeof(scan) - 1);
    CHECK_EQ(g_bus1_select_cnt, 0u, "v4_piezo_blocks_i2c1_scan");
    CHECK(t_strfind((const char *)scan, slen, "BME280") < 0, "v4_piezo_hides_i2c1_sensor");
    mc_alert_config[1] = 0u;

    /* 8d. Heltec V4 R8 (GPIO4 = TFT buzzer) MUST NEVER probe or use I2C1! */
    sim_bus_reset();
    g_board_desc[BDESC_BOARD_ID] = BOARD_HELTEC_V4_R8;
    g_buses[1].en_bme_76 = 1;
    hal_sensors_init(g_node);
    CHECK_EQ(g_bus1_select_cnt, 0u, "v4_r8_never_uses_i2c1");

    g_board_desc[BDESC_BOARD_ID] = saved_bid;
    t_pass("heltec_v4_i2c1_piezo_guard_and_ble_pump");
}

/* ============================================================================
 * Test 9: Companion GPS <=5s Boot Auto-Detect Probe (H7)
 * ============================================================================ */
static void test_9_gps_boot_probe(void) {
    /* 9a. Silent GNSS module -> auto-disabled at 5000ms without dirtying flash */
    memset(g_gps_cli_cfg, 0, 24u);
    g_gps_cli_cfg[0] = 1u;    /* enabled */
    g_gps_cli_cfg[1] = 1u;    /* hw_on */
    g_gps_cli_cfg[2] = 0x10u; /* GPS_FLAG_BOOT_PROBE */
    wr_le32(g_gps_cli_cfg + 12u, 1000u); /* win_start_ms = 1000 */
    g_comp_gps_en    = 1u;
    g_ui_gps_valid   = 0u;
    g_comp_ts_dirty  = 0u;
    g_comp_gps_dirty = 0u;

    CHECK_EQ(mc_gps_boot_probe_check(5999u, 0u), 0u, "gps_probe_active_before_5s");
    CHECK_EQ(g_gps_cli_cfg[0], 1u, "gps_still_on_at_4999ms");
    CHECK_EQ(mc_gps_boot_probe_check(6000u, 0u), 2u, "gps_probe_timeout_at_5s");
    CHECK_EQ(g_gps_cli_cfg[0], 0u, "gps_enabled_cleared_on_timeout");
    CHECK_EQ(g_gps_cli_cfg[1], 0u, "gps_hw_on_cleared_on_timeout");
    CHECK_EQ(g_gps_cli_cfg[2] & 0x10u, 0u, "gps_probe_flag_cleared");
    CHECK_EQ(g_comp_gps_en, 0u, "gps_comp_en_cleared");
    CHECK_EQ(g_ui_gps_valid, 0xFFu, "gps_ui_icon_hidden");
    CHECK_EQ(g_comp_ts_dirty, 1u, "gps_ui_redraw_requested");
    CHECK_EQ(g_comp_gps_dirty, 0u, "gps_probe_no_spurious_flash_write");

    /* 9b. Valid NMEA arrives within 5s -> probe succeeds and GPS stays ON */
    memset(g_gps_cli_cfg, 0, 24u);
    g_gps_cli_cfg[0] = 1u;
    g_gps_cli_cfg[1] = 1u;
    g_gps_cli_cfg[2] = 0x10u;
    wr_le32(g_gps_cli_cfg + 12u, 1000u);
    g_comp_gps_en = 1u;
    g_ui_gps_valid = 0u;
    CHECK_EQ(mc_gps_boot_probe_check(2500u, 1u), 1u, "gps_probe_detected_nmea");
    CHECK_EQ(g_gps_cli_cfg[2] & 0x10u, 0u, "gps_probe_flag_cleared_on_detect");
    CHECK_EQ(mc_gps_boot_probe_check(9000u, 0u), 0u, "gps_stays_on_past_5s_after_detect");
    CHECK_EQ(g_gps_cli_cfg[0], 1u, "gps_enabled_kept");
    CHECK_EQ(g_gps_cli_cfg[1], 1u, "gps_hw_on_kept");

    /* 9c. Explicit CLI `gps on` clears boot probe flag and stays ON */
    memset(g_gps_cli_cfg, 0, 24u);
    g_gps_cli_cfg[0] = 1u;
    g_gps_cli_cfg[1] = 1u;
    g_gps_cli_cfg[2] = 0x10u;
    wr_le32(g_gps_cli_cfg + 12u, 1000u);
    u8 resp[32];
    CHECK(mc_v119_gps_cli(g_node, (const u8 *)"gps on", 6u, resp, sizeof(resp)) > 0u, "cli_gps_on_ok");
    CHECK_EQ(g_gps_cli_cfg[2] & 0x10u, 0u, "cli_gps_on_clears_boot_probe");
    CHECK_EQ(mc_gps_boot_probe_check(99000u, 0u), 0u, "cli_gps_on_never_auto_disabled");
    CHECK_EQ(g_gps_cli_cfg[0], 1u, "cli_gps_on_stays_enabled");

    t_pass("companion_gps_5s_boot_auto_probe");
}

void test_main(void) {
    t_puts("=== I2C Sensor Drivers & Calibration Suite ===\n");
    test_1_empty_bus();
    test_2_full_sensor_suite();
    test_ina226_at_40();
    test_3_bmp280_sht3x_and_osf_reject();
    test_4_fault_injection_and_bounds();
    test_5_repeater_cli_sensors();
    test_5_mcu_temp_validity();
    test_6_mcrs_calibration_persistence();
#if defined(ARCH_ARM)
    test_t096_adc_prefs();
#endif
    test_7_remote_telem_ota_lpp();
    test_8_heltec_v4_i2c1_piezo_and_ble_pump();
    test_9_gps_boot_probe();
    t_puts("=== ALL SENSOR DRIVER TESTS PASSED ===\n");
    sys_exit(0);
}
