/* ============================================================================
 * MeshCore Shared Freestanding C — Unified Link-Time Device HAL Contract (P1)
 *
 * All functions below are direct link-time symbols implemented per MCU in
 * arch/<isa>/hal/ (zero runtime vtables, zero heap, --gc-sections friendly).
 * ============================================================================ */
#ifndef MC_HAL_H
#define MC_HAL_H

#include "mc_types.h"

/* ---- Core Timing, RNG, Reboot & Simulation Detection ---- */
extern u32  hal_millis(void);
extern void hal_delay_ms(u32 ms);
extern void hal_rng_fill(u8 *dst, u32 len);
extern void hal_reboot(void);
extern u32  hal_is_sim(void);               /* 1 under QEMU / simulated flash, 0 on HW */

/* ---- Watchdog Timer ---- */
extern void hal_wdt_disable(void);
extern void hal_wdt_arm_20s(void);
extern void hal_wdt_feed(void);

/* ---- GPIO, User LED & Button ---- */
extern void hal_gpio_cfg_out(u32 pin, u32 initial_level);
extern void hal_gpio_cfg_in(u32 pin, u32 pull);   /* 0=none, 1=pull-down, 3=pull-up */
extern void hal_gpio_write(u32 pin, u32 level);
extern u32  hal_gpio_read(u32 pin);
extern void hal_led_set(u32 on);
extern u32  hal_btn_read(void);             /* 1=pressed (active-LOW normalized), 0=released */

/* ---- Serial (USB-CDC / USB-Serial-JTAG / UART0) & External Power ---- */
extern void hal_serial_init(void);
extern void hal_serial_write(const u8 *buf, u32 len);
u32  hal_serial_try_write(const u8 *buf, u32 len);
extern i32  hal_serial_read_byte(void);     /* 0..255 or -1 if empty */
extern void hal_serial_poll(void);          /* USB hot-plug / 1200-baud UF2 poll (no-op on ESP) */
extern u32  hal_usb_host_active(void);      /* 1 if USB host active/configured, else 0 */
extern u32  hal_is_ext_powered(void);       /* 1 if VBUS / external USB power present, else 0 */

/* ---- Display (no-op stubs on headless boards) ---- */
extern void hal_display_init(void);
extern void hal_display_blit_1bit(const u8 *fb); /* NULL triggers hal_display_off() */
extern u32  hal_display_poll(void);         /* 1 if async EPD busy, 0 if idle */
extern void hal_display_off(void);

/* ---- Sleep & Power Management ---- */
extern u32  hal_idle_sleep_ms(u32 max_ms);
extern void hal_idle_yield_ms(u32 max_ms);
extern void hal_power_off(void);
extern u32  hal_deep_sleep_sec(u32 secs);
extern u32  hal_woke_from_low_batt(void);

/* Optional on-demand CPU boost hooks (weak; ESP32-S3 boosts 40/80 -> 160 MHz) */
extern void hal_cpu_boost_enter(void)                 __attribute__((weak));
extern void hal_cpu_boost_exit(void)                  __attribute__((weak));
extern u32  hal_cpu_freq_mhz(void)                    __attribute__((weak));
extern void hal_cpu_diag(u32 out4[4])                 __attribute__((weak));

static inline void mc_cpu_boost_enter(void) {
    void (*fn)(void) = (void (*)(void))mc_weak_ptr((void *)hal_cpu_boost_enter);
    if (fn) fn();
}

static inline void mc_cpu_boost_exit(void) {
    void (*fn)(void) = (void (*)(void))mc_weak_ptr((void *)hal_cpu_boost_exit);
    if (fn) fn();
}

/* ---- Battery ADC & Internal Die Temperature ---- */
extern u32  hal_read_batt_mv(void);
extern void hal_batt_ema_reset(void);
extern i32  hal_read_temp_dC(void);         /* signed 0.1 degC, or MC_TEMP_INVALID (-32768) */

/* ---- BLE Transport (10 core functions uniform across ARM/RV32/Xtensa) ---- */
extern u32  hal_ble_start(const u8 *node_name, u32 pin,
                          const u8 *bonds, u32 bonds_len, u32 is_ota);
extern void hal_ble_stop(void);
extern void hal_ble_poll(u32 now_ms);
extern u32  hal_ble_recv_frame(u8 *out_buf, u32 max_len);
extern u32  hal_ble_send_frame(const u8 *buf, u32 len);
extern u32  hal_ble_tx_has_room(void);
extern u32  hal_ble_is_connected(void);
extern void hal_ble_set_pin(u32 pin);
extern void hal_ble_update_name(const u8 *node_name, u32 is_ota);
extern u32  hal_ble_take_bonds_dirty(const u8 **out_ptr);

/* Optional BLE platform hooks (weak) */
extern void hal_ble_diag(u32 out4[4])                   __attribute__((weak));
extern u32  hal_ble_try_notify(const u8 *buf, u32 len)  __attribute__((weak));
extern u32  hal_ble_alert_has_link(void)                __attribute__((weak));

/* ---- Raw Flash HAL (0=ok, non-zero=err across all 3 ISAs) ---- */
extern u32  hal_flash_read(u32 addr, u8 *dst, u32 len);
extern u32  hal_flash_write(u32 addr, const u8 *src, u32 len);
extern u32  hal_flash_erase_sector(u32 addr);

/* ---- I2C Bus HAL (0=ok/ACK, 1=NACK/err, 2=bus stuck/timeout across all 3 ISAs) ---- */
extern void hal_i2c_init(void);
extern u32  hal_i2c_probe(u32 addr);
extern u32  hal_i2c_write(u32 addr, const u8 *tx, u32 len);
extern u32  hal_i2c_read(u32 addr, u8 *rx, u32 len);
extern u32  hal_i2c_write_read(u32 addr, const u8 *tx, u32 tl, u8 *rx, u32 rl);

/* ---- Wi-Fi HAL (weak; present on ESP32-C6 / ESP32-S3, absent on nRF52840) ---- */
extern void hal_wifi_read_mac(u8 *mac6)               __attribute__((weak));
extern i32  hal_wifi_init(const u8 *mac6)             __attribute__((weak));
extern void hal_wifi_set_channel(u32 ch)              __attribute__((weak));
extern void hal_wifi_set_bssid(const u8 *bssid6)      __attribute__((weak));
extern u32  hal_wifi_poll_rx(u8 *out, u32 cap)        __attribute__((weak));
extern i32  hal_wifi_tx_raw(const u8 *frame, u32 len) __attribute__((weak));
extern i32  hal_wifi_tx_wait_ack(u32 timeout_us)      __attribute__((weak));
extern void hal_wifi_recover(void)                    __attribute__((weak));
extern void hal_wifi_rf_sleep(void)                   __attribute__((weak));
extern void hal_wifi_rf_wake(u32 ch)                  __attribute__((weak));
extern void hal_wifi_deinit(void)                     __attribute__((weak));
extern void hal_wifi_diag(u32 *out6)                  __attribute__((weak));

/* ---- Hardware GNSS UART HAL (weak; implemented per MCU where GNSS header exists) ---- */
extern void hal_gps_init(void)                        __attribute__((weak));
extern void hal_gps_set_power(u32 on)                 __attribute__((weak));
extern i32  hal_gps_read_byte(void)                   __attribute__((weak));
extern void hal_gps_write(const u8 *buf, u32 len)     __attribute__((weak));

#endif /* MC_HAL_H */
