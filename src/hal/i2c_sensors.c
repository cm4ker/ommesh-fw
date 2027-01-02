/* ============================================================================
 * MeshCore Freestanding C — Unified I2C Environmental & Power Sensor Suite
 * Replaces arch/{arm,rv32,xtensa}/hal/i2c_sensors.S.
 *
 * Probes & reads all 9 standard MeshCore I2C sensors (ch2+ SENSOR_TABLE order):
 *   1. AHTX0  (0x38)           -> temp, hum
 *   2. BME280 (0x76 / 0x77)    -> temp, baro, hum  (chip_id 0x60)
 *   3. BMP280 (0x76 / 0x77)    -> temp, baro       (chip_id 0x58)
 *   4. SHTC3  (0x70)           -> temp, hum        (wake / measure / sleep)
 *   5. SHT4X  (0x44 / 0x45)    -> temp, hum
 *   6. INA219 (0x40)           -> volt, curr, power (power-down after sample)
 *   7. INA226 (0x40..0x44)     -> volt, curr, power (DIE_ID verified, power-down)
 *   8. SHT3X  (0x44 / 0x45)    -> temp, hum
 *   9. DS3231 (0x68)           -> external UTC RTC sync on boot
 * ============================================================================ */
#include "mc_core.h"
#include "mc_board.h"
#include "mc_hal.h"

/* ============================================================================
 * Unified Low-Level I2C Transport (implemented in arch/<isa>/hal/ ASM)
 * Optional weak hooks:
 *   - hal_i2c_set_bus(bus): secondary I2C1 (GPIO3/4) on Heltec V4 (V4.2 / V4.3)
 *   - mc_alert_config[7]:   guard GPIO4 when opt-in Companion piezo is enabled
 *   - hal_ble_poll/hal_millis/hal_wdt_feed: non-blocking yields during waits
 * ============================================================================ */
extern u32  hal_i2c_set_bus(u32 bus) __attribute__((weak));
extern u8   mc_alert_config[7]       __attribute__((weak));
extern void hal_ble_poll(u32 now_ms) __attribute__((weak));
extern u32  hal_millis(void)         __attribute__((weak));
extern void hal_wdt_feed(void)       __attribute__((weak));

static u32 i2c_has_bus(void) {
    if (hal_is_sim() != 0u) return 0u;
    const McBoardDesc *bd = mc_board_desc();
    return (bd && bd->i2c_sda != BDESC_PIN_NONE) ? 1u : 0u;
}
static void i2c_bus_init(void) { hal_i2c_init(); }
static u32  i2c_probe(u32 addr) { return hal_i2c_probe(addr); } /* 0=ACK, 1=NACK, 2=stuck */
static u32  i2c_write(u32 addr, const u8 *tx, u32 len) { return hal_i2c_write(addr, tx, len); }
static u32  i2c_read(u32 addr, u8 *rx, u32 len) { return hal_i2c_read(addr, rx, len); }
static u32  i2c_wr_rd(u32 addr, const u8 *tx, u32 tl, u8 *rx, u32 rl) {
    return hal_i2c_write_read(addr, tx, tl, rx, rl);
}

static void sensor_pump_ble(void) {
    void (*bpoll)(u32)  = (void (*)(u32))mc_weak_ptr((void *)hal_ble_poll);
    u32  (*ms_fn)(void) = (u32 (*)(void))mc_weak_ptr((void *)hal_millis);
    if (bpoll && ms_fn) bpoll(ms_fn());
}

static void sensor_delay_ms(u32 ms) {
    void (*wdt)(void) = (void (*)(void))mc_weak_ptr((void *)hal_wdt_feed);
    while (ms > 0u) {
        hal_delay_ms(1u);
        ms--;
        sensor_pump_ble();
        if (wdt && (ms & 15u) == 0u) wdt();
    }
}

/* ============================================================================
 * Sensor State & Register Helpers
 * ============================================================================ */
static u32 g_s_inited;
static u8  g_s_addr[9]; /* 0:AHT, 1:BME, 2:BMP, 3:SHTC3, 4:SHT4X, 5:INA219, 6:INA226, 7:SHT3X, 8:DS3231 */
static u8  g_s_bus[9];  /* 0=I2C0 primary, 1=I2C1 secondary (Heltec V4 GPIO3/4) */
static u8  g_s_cur_bus;
static u16 g_s_ina226_die;
static u8  g_s_bme_calib[36];
static u8  g_s_bmp_calib[36];

static u32 i2c_can_use_bus1(void) {
    u32 (*set_bus)(u32) = (u32 (*)(u32))mc_weak_ptr((void *)hal_i2c_set_bus);
    if (!set_bus) return 0u;
    const McBoardDesc *bd = mc_board_desc();
    if (!bd || bd->board_id != BOARD_HELTEC_V4) return 0u;
    /* CRITICAL GUARD: never touch GPIO4 when opt-in Companion piezo alert is enabled */
    const u8 *ac = (const u8 *)mc_weak_ptr((void *)mc_alert_config);
    if (ac && ac[1] != 0u) return 0u;
    return 1u;
}

static u32 i2c_select_bus(u32 bus) {
    u32 (*set_bus)(u32) = (u32 (*)(u32))mc_weak_ptr((void *)hal_i2c_set_bus);
    if (bus == 0u) {
        if (set_bus) (void)set_bus(0u);
        g_s_cur_bus = 0u;
        return 1u;
    }
    if (!i2c_can_use_bus1()) return 0u;
    if (!set_bus(1u)) {
        g_s_cur_bus = 0u;
        return 0u;
    }
    g_s_cur_bus = 1u;
    /* Re-verify GPIO3/4 I2C1 routing (fast 2-reg check when already routed; cleanly
     * re-claims GPIO4 if an alert test / piezo run routed it to GPIO_OUT LOW). */
    i2c_bus_init();
    return 1u;
}

enum {
    IDX_AHT = 0, IDX_BME, IDX_BMP, IDX_SHTC3, IDX_SHT4X,
    IDX_INA219, IDX_INA226, IDX_SHT3X, IDX_DS3231
};

static const char *const k_sensor_names[8] = {
    "AHTX0", "BME280", "BMP280", "SHTC3", "SHT4X", "INA219", "INA226", "SHT3X"
};
static const char k_hex_u[] = "0123456789ABCDEF";

static u32 i2c_wr1(u32 addr, u8 reg, u8 val) {
    u8 b[2] = { reg, val };
    return i2c_write(addr, b, 2u);
}

static u32 i2c_wr_be16(u32 addr, u8 reg, u16 val) {
    u8 b[3] = { reg, (u8)(val >> 8), (u8)(val & 0xFFu) };
    return i2c_write(addr, b, 3u);
}

static u32 i2c_rd_reg(u32 addr, u8 reg, u8 *rx, u32 rx_len) {
    return i2c_wr_rd(addr, &reg, 1u, rx, rx_len);
}

static u32 i2c_rd_be16(u32 addr, u8 reg, u16 *out) {
    u8 b[2];
    if (i2c_rd_reg(addr, reg, b, 2u) != 0u) return 1u;
    *out = (u16)(((u16)b[0] << 8) | b[1]);
    return 0u;
}

/* ---- Canonical LPP & Decoder Helpers ---- */
static u32 lpp_temp(u8 *b, u32 cap, u32 pos, u8 ch, i32 t10) {
    u32 r = mc_lpp_add_temp(b, cap, pos, ch, t10);
    return r ? r : pos;
}

static u32 lpp_hum(u8 *b, u32 cap, u32 pos, u8 ch, u32 h2) {
    u32 r = mc_lpp_add_hum(b, cap, pos, ch, h2);
    return r ? r : pos;
}

static u32 lpp_baro(u8 *b, u32 cap, u32 pos, u8 ch, u32 p10) {
    u32 r = mc_lpp_add_baro(b, cap, pos, ch, p10);
    return r ? r : pos;
}

static u32 lpp_volt_mv(u8 *b, u32 cap, u32 pos, u8 ch, i32 mv) {
    u32 r = mc_lpp_add_volt(b, cap, pos, ch, mv);
    return r ? r : pos;
}

static u32 lpp_curr_ma(u8 *b, u32 cap, u32 pos, u8 ch, i32 ma) {
    u32 r = mc_lpp_add_curr(b, cap, pos, ch, ma);
    return r ? r : pos;
}

static u32 lpp_power_w(u8 *b, u32 cap, u32 pos, u8 ch, i32 w) {
    u32 r = mc_lpp_add_power(b, cap, pos, ch, w);
    return r ? r : pos;
}

static u32 decode_bme_unified(const u8 *cal33, const u8 *d8, i32 out3[3]) {
    i32 tmp[4] = { 0, 0, 0, 0 };
    if (!mc_sensor_decode_bme280(cal33, d8, tmp)) return 0u;
    out3[0] = tmp[0]; out3[1] = tmp[1]; out3[2] = tmp[2];
    return 1u;
}

static u32 decode_ina219_unified(const u8 *regs6, i32 out3[3]) {
    return mc_sensor_decode_ina219(regs6, 0x399Bu, out3);
}

static u32 decode_ina226_unified(const u8 *regs6, u16 die_id, i32 out3[3]) {
    return mc_sensor_decode_ina226(regs6, die_id, 0x4523u, out3);
}

/* ============================================================================
 * Individual Sensor Probe & Read Drivers
 * ============================================================================ */
static void probe_ahtx0(void) {
    if (g_s_addr[IDX_AHT] != 0u) return;
    u8 st = 0u;
    if (i2c_read(0x38u, &st, 1u) != 0u) return;
    const u8 cmd[3] = { 0xBEu, 0x08u, 0x00u };
    i2c_write(0x38u, cmd, 3u);
    sensor_delay_ms(10u);
    g_s_addr[IDX_AHT] = 0x38u;
    g_s_bus[IDX_AHT]  = g_s_cur_bus;
}

static u32 read_ahtx0(i32 out2[2]) {
    u8 addr = g_s_addr[IDX_AHT];
    if (!addr || !i2c_select_bus(g_s_bus[IDX_AHT])) return 0u;
    const u8 cmd[3] = { 0xACu, 0x33u, 0x00u };
    if (i2c_write(addr, cmd, 3u) != 0u) return 0u;
    sensor_delay_ms(80u);
    u8 d[6];
    if (i2c_read(addr, d, 6u) != 0u) return 0u;
    if (d[0] & 0x80u) return 0u;
    u32 raw_h = ((u32)d[1] << 12) | ((u32)d[2] << 4) | ((u32)d[3] >> 4);
    u32 raw_t = (((u32)d[3] & 0x0Fu) << 16) | ((u32)d[4] << 8) | (u32)d[5];
    out2[1] = (i32)(mc_u64_mul(raw_h, 10000u) >> 20);
    out2[0] = (i32)(mc_u64_mul(raw_t, 20000u) >> 20) - 5000;
    return 1u;
}

static void probe_bmx280(void) {
    for (u32 addr = 0x76u; addr <= 0x77u; addr++) {
        u8 id = 0u;
        if (i2c_rd_reg(addr, 0xD0u, &id, 1u) != 0u) continue;
        if (id == 0x60u && g_s_addr[IDX_BME] == 0u) {
            if (i2c_rd_reg(addr, 0x88u, g_s_bme_calib, 26u) != 0u) continue;
            if (i2c_rd_reg(addr, 0xE1u, g_s_bme_calib + 26u, 7u) != 0u) continue;
            if (i2c_wr1(addr, 0xF2u, 0x01u) != 0u) continue;
            g_s_addr[IDX_BME] = (u8)addr;
            g_s_bus[IDX_BME]  = g_s_cur_bus;
        } else if (id == 0x58u && g_s_addr[IDX_BMP] == 0u) {
            memset(g_s_bmp_calib, 0, sizeof(g_s_bmp_calib));
            if (i2c_rd_reg(addr, 0x88u, g_s_bmp_calib, 24u) != 0u) continue;
            g_s_addr[IDX_BMP] = (u8)addr;
            g_s_bus[IDX_BMP]  = g_s_cur_bus;
        }
    }
}

static u32 read_bmx280(u8 addr, u8 bus, const u8 *calib, u32 is_bme, i32 out3[3]) {
    if (!addr || !i2c_select_bus(bus)) return 0u;
    if (i2c_wr1(addr, 0xF4u, 0x25u) != 0u) return 0u;
    for (u32 i = 0; i < 10u; i++) {
        u8 st = 0u;
        if (i2c_rd_reg(addr, 0xF3u, &st, 1u) != 0u) return 0u;
        if ((st & 0x08u) == 0u) break;
        sensor_delay_ms(2u);
    }
    u8 d[8];
    d[6] = 0x80u; d[7] = 0x00u;
    if (i2c_rd_reg(addr, 0xF7u, d, is_bme ? 8u : 6u) != 0u) return 0u;
    return decode_bme_unified(calib, d, out3);
}

static void probe_shtc3(void) {
    if (g_s_addr[IDX_SHTC3] != 0u) return;
    const u8 wake[2]  = { 0x35u, 0x17u };
    const u8 idcmd[2] = { 0xEFu, 0xC8u };
    const u8 slp[2]   = { 0xB0u, 0x98u };
    if (i2c_write(0x70u, wake, 2u) != 0u) return;
    sensor_delay_ms(1u);
    u8 rx[3];
    if (i2c_wr_rd(0x70u, idcmd, 2u, rx, 3u) != 0u) return;
    u16 id = (u16)(((u16)rx[0] << 8) | rx[1]);
    if ((id & 0x083Fu) != 0x0807u) return;
    i2c_write(0x70u, slp, 2u);
    g_s_addr[IDX_SHTC3] = 0x70u;
    g_s_bus[IDX_SHTC3]  = g_s_cur_bus;
}

static u32 read_shtc3(i32 out2[2]) {
    if (!g_s_addr[IDX_SHTC3] || !i2c_select_bus(g_s_bus[IDX_SHTC3])) return 0u;
    const u8 wake[2] = { 0x35u, 0x17u };
    const u8 meas[2] = { 0x78u, 0x66u };
    const u8 slp[2]  = { 0xB0u, 0x98u };
    if (i2c_write(0x70u, wake, 2u) != 0u) return 0u;
    sensor_delay_ms(1u);
    if (i2c_write(0x70u, meas, 2u) != 0u) { i2c_write(0x70u, slp, 2u); return 0u; }
    sensor_delay_ms(15u);
    u8 rx[6];
    u32 rc = i2c_read(0x70u, rx, 6u);
    i2c_write(0x70u, slp, 2u);
    if (rc != 0u) return 0u;
    return mc_sensor_decode_sht3x_4x(rx, 0u, out2);
}

static void probe_ina219(void) {
    if (g_s_addr[IDX_INA219] != 0u) return;
    if (i2c_wr_be16(0x40u, 0x00u, 0x3998u) != 0u) return;
    if (i2c_wr_be16(0x40u, 0x05u, 4096u) != 0u) return;
    g_s_addr[IDX_INA219] = 0x40u;
    g_s_bus[IDX_INA219]  = g_s_cur_bus;
}

static u32 read_ina219(i32 out3[3]) {
    u8 addr = g_s_addr[IDX_INA219];
    if (!addr || !i2c_select_bus(g_s_bus[IDX_INA219])) return 0u;
    u32 ok = 0u;
    u8 regs[6];
    if (i2c_wr_be16(addr, 0x05u, 4096u) == 0u &&
        i2c_wr_be16(addr, 0x00u, 0x399Bu) == 0u) {
        sensor_delay_ms(2u);
        u32 ready = 0u;
        for (u32 i = 0; i < 4u; i++) {
            if (i2c_rd_reg(addr, 0x02u, regs, 2u) != 0u) break;
            if (regs[1] & 0x02u) { ready = 1u; break; }
            sensor_delay_ms(1u);
        }
        if (ready &&
            i2c_rd_reg(addr, 0x04u, regs + 2u, 2u) == 0u &&
            i2c_rd_reg(addr, 0x03u, regs + 4u, 2u) == 0u) {
            ok = decode_ina219_unified(regs, out3);
        }
    }
    i2c_wr_be16(addr, 0x00u, 0x3998u); /* Always power-down */
    return ok;
}

static u16 ina226_die_at(u8 addr) {
    u16 die;
    if (i2c_rd_be16(addr, 0xFFu, &die) != 0u) return 0u;
    return (die == 0x2260u || die == 0x2261u) ? die : 0u;
}

static void probe_ina(void) {
    /* At 0x40 both chips accept the INA219 config/cal writes. Check the
     * INA226 DIE_ID first and keep the existing INA226 address preference. */
    u16 die40 = (g_s_addr[IDX_INA219] == 0u || g_s_addr[IDX_INA226] == 0u)
                    ? ina226_die_at(0x40u) : 0u;
    if (!die40) probe_ina219();
    if (g_s_addr[IDX_INA226] != 0u) return;
    static const u8 k_addrs[5] = { 0x44u, 0x41u, 0x42u, 0x43u, 0x40u };
    for (u32 i = 0; i < 5u; i++) {
        u8 addr = k_addrs[i];
        u16 die = (addr == 0x40u) ? die40 : ina226_die_at(addr);
        if (!die) continue;
        if (i2c_wr_be16(addr, 0x00u, 0x4520u) != 0u) continue;
        if (i2c_wr_be16(addr, 0x05u, 2097u) != 0u) continue;
        g_s_addr[IDX_INA226] = addr;
        g_s_bus[IDX_INA226]  = g_s_cur_bus;
        g_s_ina226_die       = die;
        return;
    }
}

static u32 read_ina226(i32 out3[3]) {
    u8 addr = g_s_addr[IDX_INA226];
    if (!addr || !i2c_select_bus(g_s_bus[IDX_INA226])) return 0u;
    u32 ok = 0u;
    u8 regs[6];
    if (i2c_wr_be16(addr, 0x05u, 2097u) == 0u &&
        i2c_wr_be16(addr, 0x00u, 0x4523u) == 0u) {
        sensor_delay_ms(40u);
        u32 ready = 0u;
        for (u32 i = 0; i < 4u; i++) {
            u16 mask = 0u;
            if (i2c_rd_be16(addr, 0x06u, &mask) != 0u) break;
            if (mask & 0x0008u) { ready = 1u; break; }
            sensor_delay_ms(2u);
        }
        if (ready &&
            i2c_rd_reg(addr, 0x02u, regs, 2u) == 0u &&
            i2c_rd_reg(addr, 0x04u, regs + 2u, 2u) == 0u &&
            i2c_rd_reg(addr, 0x03u, regs + 4u, 2u) == 0u) {
            ok = decode_ina226_unified(regs, g_s_ina226_die, out3);
        }
    }
    i2c_wr_be16(addr, 0x00u, 0x4520u); /* Always power-down */
    return ok;
}

static void probe_sht4x(void) {
    if (g_s_addr[IDX_SHT4X] != 0u) return;
    u8 cmd = 0x89u;
    for (u8 addr = 0x44u; addr <= 0x45u; addr++) {
        if (g_s_addr[IDX_INA226] == addr && g_s_bus[IDX_INA226] == g_s_cur_bus) continue;
        if (i2c_write(addr, &cmd, 1u) != 0u) continue;
        sensor_delay_ms(2u);
        u8 rx[6];
        if (i2c_read(addr, rx, 6u) != 0u) continue;
        i32 dummy[2];
        if (!mc_sensor_decode_sht3x_4x(rx, 1u, dummy)) continue;
        g_s_addr[IDX_SHT4X] = addr;
        g_s_bus[IDX_SHT4X]  = g_s_cur_bus;
        return;
    }
}

static u32 read_sht4x(i32 out2[2]) {
    u8 addr = g_s_addr[IDX_SHT4X];
    if (!addr || !i2c_select_bus(g_s_bus[IDX_SHT4X])) return 0u;
    u8 cmd = 0xFDu;
    if (i2c_write(addr, &cmd, 1u) != 0u) return 0u;
    sensor_delay_ms(10u);
    u8 rx[6];
    if (i2c_read(addr, rx, 6u) != 0u) return 0u;
    return mc_sensor_decode_sht3x_4x(rx, 1u, out2);
}

static void probe_sht3x(void) {
    if (g_s_addr[IDX_SHT3X] != 0u) return;
    const u8 cmd[2] = { 0xF3u, 0x2Du };
    for (u8 addr = 0x44u; addr <= 0x45u; addr++) {
        if ((g_s_addr[IDX_INA226] == addr && g_s_bus[IDX_INA226] == g_s_cur_bus) ||
            (g_s_addr[IDX_SHT4X]  == addr && g_s_bus[IDX_SHT4X]  == g_s_cur_bus)) continue;
        u8 rx[3];
        if (i2c_wr_rd(addr, cmd, 2u, rx, 3u) != 0u) continue;
        g_s_addr[IDX_SHT3X] = addr;
        g_s_bus[IDX_SHT3X]  = g_s_cur_bus;
        return;
    }
}

static u32 read_sht3x(i32 out2[2]) {
    u8 addr = g_s_addr[IDX_SHT3X];
    if (!addr || !i2c_select_bus(g_s_bus[IDX_SHT3X])) return 0u;
    const u8 cmd[2] = { 0x24u, 0x00u };
    if (i2c_write(addr, cmd, 2u) != 0u) return 0u;
    sensor_delay_ms(16u);
    u8 rx[6];
    if (i2c_read(addr, rx, 6u) != 0u) return 0u;
    return mc_sensor_decode_sht3x_4x(rx, 0u, out2);
}

static void probe_ds3231(NodeState *node) {
    if (g_s_addr[IDX_DS3231] != 0u) return;
    u8 cal[7], cs[2];
    if (i2c_rd_reg(0x68u, 0x00u, cal, 7u) != 0u) return;
    if (i2c_rd_reg(0x68u, 0x0Eu, cs, 2u) != 0u) return;
    g_s_addr[IDX_DS3231] = 0x68u;
    g_s_bus[IDX_DS3231]  = g_s_cur_bus;
    u32 epoch = 0u;
    if (mc_sensor_decode_ds3231(cal, cs[0], cs[1], &epoch) && node) {
        if (epoch > node->rtc_sec) node->rtc_sec = epoch;
    }
}

/* ============================================================================
 * Bounded Text Formatters
 * ============================================================================ */
typedef struct {
    u8 *buf;
    u32 pos;
    u32 cap;
} SfBuf;

static void sf_putc(SfBuf *s, u8 c) {
    if (s->pos < s->cap) s->buf[s->pos++] = c;
}
static void sf_puts(SfBuf *s, const char *str) {
    while (*str) sf_putc(s, (u8)*str++);
}
static void sf_u32(SfBuf *s, u32 v) {
    if (v == 0u) { sf_putc(s, (u8)'0'); return; }
    u8 d[12];
    u32 n = 0;
    while (v != 0u) {
        u32 r = 0;
        v = mc_udivmod32(v, 10u, &r);
        d[n++] = (u8)('0' + r);
    }
    while (n > 0u) sf_putc(s, d[--n]);
}
static void sf_hex2(SfBuf *s, u8 v) {
    sf_putc(s, (u8)'0'); sf_putc(s, (u8)'x');
    sf_putc(s, (u8)k_hex_u[v >> 4]);
    sf_putc(s, (u8)k_hex_u[v & 0x0Fu]);
}
static void sf_tenths(SfBuf *s, i32 v) {
    if (v < 0) { sf_putc(s, (u8)'-'); v = -v; }
    u32 r = 0;
    u32 q = mc_udivmod32((u32)v, 10u, &r);
    sf_u32(s, q);
    sf_putc(s, (u8)'.');
    sf_putc(s, (u8)('0' + r));
}
static void sf_hund(SfBuf *s, i32 v) {
    if (v < 0) { sf_putc(s, (u8)'-'); v = -v; }
    u32 r = 0;
    u32 q = mc_udivmod32((u32)v, 100u, &r);
    sf_u32(s, q);
    sf_putc(s, (u8)'.');
    u32 r2 = 0;
    u32 d1 = mc_udivmod32(r, 10u, &r2);
    sf_putc(s, (u8)('0' + d1));
    sf_putc(s, (u8)('0' + r2));
}

static u32 is_addr_taken_on_bus(u8 addr, u8 bus) {
    for (u32 i = 0; i < 9u; i++) {
        if (g_s_addr[i] == addr && g_s_bus[i] == bus) return 1u;
    }
    return 0u;
}

static u32 sensors_build_scan_str(u8 *out, u32 cap) {
    SfBuf sb = { out, 0u, cap };
    u32 ch = 2u, emitted = 0u;

    for (u32 i = 0; i < 8u; i++) {
        if (!g_s_addr[i]) continue;
        if (emitted) sf_puts(&sb, ", ");
        sf_puts(&sb, "ch"); sf_u32(&sb, ch);
        sf_putc(&sb, (u8)' '); sf_puts(&sb, k_sensor_names[i]);
        sf_putc(&sb, (u8)' '); sf_hex2(&sb, g_s_addr[i]);
        ch++; emitted++;
    }
    if (g_s_addr[IDX_DS3231]) {
        if (emitted) sf_puts(&sb, ", ");
        sf_puts(&sb, "DS3231 "); sf_hex2(&sb, g_s_addr[IDX_DS3231]);
        emitted++;
    }

    u32 unk_cnt = 0u, stuck = 0u;
    u8 seen_unk[16];
    memset(seen_unk, 0, sizeof(seen_unk));
    void (*wdt)(void) = (void (*)(void))mc_weak_ptr((void *)hal_wdt_feed);

    (void)i2c_select_bus(0u);
    for (u32 addr = 0x08u; addr <= 0x77u; addr++) {
        if ((addr & 7u) == 0u) {
            sensor_pump_ble();
            if (wdt) wdt();
        }
        u32 pr = i2c_probe(addr);
        if (pr == 2u) { stuck = 1u; break; }
        if (pr != 0u || is_addr_taken_on_bus((u8)addr, 0u)) continue;
        seen_unk[addr >> 3] |= (u8)(1u << (addr & 7u));
        if (unk_cnt == 0u) {
            if (emitted) sf_puts(&sb, ", ");
            sf_puts(&sb, "not known: ");
        } else {
            sf_putc(&sb, (u8)' ');
        }
        sf_hex2(&sb, (u8)addr);
        unk_cnt++; emitted++;
    }

    /* Optional secondary I2C1 sweep (Heltec V4 expansion GPIO3/4, guarded by piezo) */
    if (i2c_select_bus(1u)) {
        for (u32 addr = 0x08u; addr <= 0x77u; addr++) {
            if ((addr & 7u) == 0u) {
                sensor_pump_ble();
                if (wdt) wdt();
            }
            u32 pr = i2c_probe(addr);
            if (pr == 2u) break;
            if (pr != 0u || is_addr_taken_on_bus((u8)addr, 1u)) continue;
            if (seen_unk[addr >> 3] & (u8)(1u << (addr & 7u))) continue;
            if (unk_cnt == 0u) {
                if (emitted) sf_puts(&sb, ", ");
                sf_puts(&sb, "not known: ");
            } else {
                sf_putc(&sb, (u8)' ');
            }
            sf_hex2(&sb, (u8)addr);
            unk_cnt++; emitted++;
        }
        (void)i2c_select_bus(0u);
    }

    if (emitted == 0u) sf_puts(&sb, "nothing answers on the I2C");
    if (stuck)         sf_puts(&sb, "; the bus is stuck");
    return sb.pos;
}

static void sensors_probe_active_bus(NodeState *node) {
    /* Probe INA226 before SHT4X/SHT3X so 0x44 is identified by DIE_ID first */
    probe_ahtx0();
    probe_bmx280();
    probe_shtc3();
    probe_ina();
    probe_sht4x();
    probe_sht3x();
    probe_ds3231(node);
}

/* ============================================================================
 * Public API
 * ============================================================================ */
void hal_sensors_init(void *node_ptr) {
    if (!i2c_has_bus()) return;
    memset(g_s_addr, 0, sizeof(g_s_addr));
    memset(g_s_bus, 0, sizeof(g_s_bus));

    /* Primary bus I2C0 first */
    (void)i2c_select_bus(0u);
    i2c_bus_init();
    sensors_probe_active_bus((NodeState *)node_ptr);

    /* Secondary bus I2C1 (Heltec V4 GPIO3/4 expansion header when piezo alert inactive) */
    if (i2c_select_bus(1u)) {
        i2c_bus_init();
        sensors_probe_active_bus((NodeState *)node_ptr);
        (void)i2c_select_bus(0u);
    }

    g_s_inited = 1u;
}

u32 hal_sensors_format_scan(u8 *out, u32 cap) {
    if (!i2c_has_bus()) return 0u;
    /* Refresh supported sensors first. Only the explicit scan needs the
     * sweep for unknown addresses, and it writes directly to the caller. */
    hal_sensors_init(0);
    return sensors_build_scan_str(out, cap);
}

u32 hal_sensors_poll_lpp(u8 *lpp_buf, u32 cap, u32 pos) {
    if (!g_s_inited) return pos;
    u8 ch = 2u;
    i32 r[3];

    if (g_s_addr[IDX_AHT]) {
        if (read_ahtx0(r)) {
            pos = lpp_temp(lpp_buf, cap, pos, ch, mc_sdiv32(r[0], 10));
            pos = lpp_hum(lpp_buf, cap, pos, ch, mc_udiv32((u32)r[1] + 25u, 50u));
        }
        ch++;
    }
    if (g_s_addr[IDX_BME]) {
        if (read_bmx280(g_s_addr[IDX_BME], g_s_bus[IDX_BME], g_s_bme_calib, 1u, r)) {
            pos = lpp_temp(lpp_buf, cap, pos, ch, mc_sdiv32(r[0], 10));
            pos = lpp_baro(lpp_buf, cap, pos, ch, mc_udiv32((u32)r[1], 10u));
            pos = lpp_hum(lpp_buf, cap, pos, ch, mc_udiv32((u32)r[2] + 25u, 50u));
        }
        ch++;
    }
    if (g_s_addr[IDX_BMP]) {
        if (read_bmx280(g_s_addr[IDX_BMP], g_s_bus[IDX_BMP], g_s_bmp_calib, 0u, r)) {
            pos = lpp_temp(lpp_buf, cap, pos, ch, mc_sdiv32(r[0], 10));
            pos = lpp_baro(lpp_buf, cap, pos, ch, mc_udiv32((u32)r[1], 10u));
        }
        ch++;
    }
    if (g_s_addr[IDX_SHTC3]) {
        if (read_shtc3(r)) {
            pos = lpp_temp(lpp_buf, cap, pos, ch, mc_sdiv32(r[0], 10));
            pos = lpp_hum(lpp_buf, cap, pos, ch, mc_udiv32((u32)r[1] + 25u, 50u));
        }
        ch++;
    }
    if (g_s_addr[IDX_SHT4X]) {
        if (read_sht4x(r)) {
            pos = lpp_temp(lpp_buf, cap, pos, ch, mc_sdiv32(r[0], 10));
            pos = lpp_hum(lpp_buf, cap, pos, ch, mc_udiv32((u32)r[1] + 25u, 50u));
        }
        ch++;
    }
    if (g_s_addr[IDX_INA219]) {
        if (read_ina219(r)) {
            pos = lpp_volt_mv(lpp_buf, cap, pos, ch, r[0]);
            pos = lpp_curr_ma(lpp_buf, cap, pos, ch, mc_sdiv32(r[1], 1000));
            pos = lpp_power_w(lpp_buf, cap, pos, ch, mc_sdiv32(r[2], 1000));
        }
        ch++;
    }
    if (g_s_addr[IDX_INA226]) {
        if (read_ina226(r)) {
            pos = lpp_volt_mv(lpp_buf, cap, pos, ch, r[0]);
            pos = lpp_curr_ma(lpp_buf, cap, pos, ch, mc_sdiv32(r[1], 1000));
            pos = lpp_power_w(lpp_buf, cap, pos, ch, mc_sdiv32(r[2], 1000));
        }
        ch++;
    }
    if (g_s_addr[IDX_SHT3X]) {
        if (read_sht3x(r)) {
            pos = lpp_temp(lpp_buf, cap, pos, ch, mc_sdiv32(r[0], 10));
            pos = lpp_hum(lpp_buf, cap, pos, ch, mc_udiv32((u32)r[1] + 25u, 50u));
        }
    }
    (void)i2c_select_bus(0u);
    return pos;
}

static void fmt_sht_entry(SfBuf *sb, u32 ch, const char *name, const i32 r[2]) {
    sf_puts(sb, " | ch"); sf_u32(sb, ch); sf_putc(sb, (u8)' ');
    sf_puts(sb, name); sf_puts(sb, ": ");
    sf_tenths(sb, mc_sdiv32(r[0], 10)); sf_puts(sb, "C ");
    sf_tenths(sb, (i32)mc_udiv32((u32)r[1], 10u)); sf_putc(sb, (u8)'%');
}

static void fmt_ina_entry(SfBuf *sb, u32 ch, const char *name, const i32 r[3]) {
    sf_puts(sb, " | ch"); sf_u32(sb, ch); sf_putc(sb, (u8)' ');
    sf_puts(sb, name); sf_puts(sb, ": ");
    sf_hund(sb, mc_sdiv32(r[0], 10)); sf_puts(sb, "V ");
    sf_tenths(sb, mc_sdiv32(r[1], 100)); sf_puts(sb, "mA ");
    i32 pw = r[2]; if (pw < 0) pw = -pw;
    sf_u32(sb, (u32)pw); sf_puts(sb, "mW");
}

u32 hal_sensors_format_readings(void *node_ptr, u8 *out, u32 cap) {
    NodeState *node = (NodeState *)node_ptr;
    SfBuf sb = { out, 0u, cap };

    u32 (*batt_fn)(void) = (u32 (*)(void))mc_weak_ptr(hal_read_batt_mv);
    i32 (*temp_fn)(void) = (i32 (*)(void))mc_weak_ptr(hal_read_temp_dC);

    sf_puts(&sb, "ch1 batt=");
    u32 mv = batt_fn ? batt_fn() : (node ? (u32)node->batt_mv : 0u);
    if (node && batt_fn) node->batt_mv = (u16)mv;
    if (mv) {
        sf_u32(&sb, mv);
        sf_puts(&sb, "mV");
    } else {
        sf_puts(&sb, "n/a");
    }

    if (temp_fn) {
        i32 td = temp_fn();
        mc_node_temp_sample(node, td);
        if (td != (i32)MC_TEMP_INVALID) {
            sf_puts(&sb, " mcu=");
            sf_tenths(&sb, td);
            sf_putc(&sb, (u8)'C');
        }
    }

    if (!g_s_inited) return sb.pos;

    u32 ch = 2u;
    i32 r[3];

    if (g_s_addr[IDX_AHT]) {
        if (read_ahtx0(r)) fmt_sht_entry(&sb, ch, "AHTX0", r);
        ch++;
    }
    if (g_s_addr[IDX_BME]) {
        if (read_bmx280(g_s_addr[IDX_BME], g_s_bus[IDX_BME], g_s_bme_calib, 1u, r)) {
            sf_puts(&sb, " | ch"); sf_u32(&sb, ch); sf_puts(&sb, " BME280: ");
            sf_tenths(&sb, mc_sdiv32(r[0], 10)); sf_puts(&sb, "C ");
            sf_tenths(&sb, (i32)mc_udiv32((u32)r[1], 10u)); sf_puts(&sb, "hPa ");
            sf_tenths(&sb, (i32)mc_udiv32((u32)r[2], 10u)); sf_putc(&sb, (u8)'%');
        }
        ch++;
    }
    if (g_s_addr[IDX_BMP]) {
        if (read_bmx280(g_s_addr[IDX_BMP], g_s_bus[IDX_BMP], g_s_bmp_calib, 0u, r)) {
            sf_puts(&sb, " | ch"); sf_u32(&sb, ch); sf_puts(&sb, " BMP280: ");
            sf_tenths(&sb, mc_sdiv32(r[0], 10)); sf_puts(&sb, "C ");
            sf_tenths(&sb, (i32)mc_udiv32((u32)r[1], 10u)); sf_puts(&sb, "hPa");
        }
        ch++;
    }
    if (g_s_addr[IDX_SHTC3]) {
        if (read_shtc3(r)) fmt_sht_entry(&sb, ch, "SHTC3", r);
        ch++;
    }
    if (g_s_addr[IDX_SHT4X]) {
        if (read_sht4x(r)) fmt_sht_entry(&sb, ch, "SHT4X", r);
        ch++;
    }
    if (g_s_addr[IDX_INA219]) {
        if (read_ina219(r)) fmt_ina_entry(&sb, ch, "INA219", r);
        ch++;
    }
    if (g_s_addr[IDX_INA226]) {
        if (read_ina226(r)) fmt_ina_entry(&sb, ch, "INA226", r);
        ch++;
    }
    if (g_s_addr[IDX_SHT3X]) {
        if (read_sht3x(r)) fmt_sht_entry(&sb, ch, "SHT3X", r);
    }
    (void)i2c_select_bus(0u);
    return sb.pos;
}
