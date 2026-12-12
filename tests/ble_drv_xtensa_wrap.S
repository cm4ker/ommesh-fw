/* ============================================================================
 * QEMU Test Wrapper for Xtensa ESP32-S3 BLE 5.0 HCI Bridge (ble_s3_hci.inc)
 * ============================================================================ */
#undef BOARD_HELTEC_V4
#undef BOARD_HELTEC_V3
#undef BOARD_HELTEC_PAPER
#undef BOARD_T3S3
#include "ble_consts.inc"

/* Execute the real RFPLL polling, drift and cleanup paths against a
 * synthetic register bank and simulated ROM I2C callbacks. */
#define S3_RFPLL_CTRL   mock_rf_ctrl
#define S3_RFPLL_READ   mock_rf_read
#define S3_RFPLL_WRITE  mock_rf_write
#define S3_RFPLL_DELAY  mock_rf_delay
#define S3_RFPLL_I2CRD  mock_rf_i2crd
#include "../arch/xtensa/hal/ble/ble_s3_rf_freq.inc"
#include "../arch/xtensa/hal/ble/ble_s3_hci.inc"
    .globl s3_ble_phase_budget
