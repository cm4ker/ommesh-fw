/* ============================================================================
 * QEMU Test Wrapper for RV32 ESP32-C6 BLE 5.3 Host Bridge (ble_c6_host.inc)
 * ============================================================================ */
#include "ble_consts.inc"

.equ C6_BLE_MAC_BASE,           0x600A1000
.equ C6_BM_TIME_CUR,            0x924
.equ C6_LL_ST_ADV,              1

    .globl _c6_host_on_l2cap_frag

#include "../arch/rv32/hal/ble/ble_c6_host.inc"

/* Test-only view of the host state */
    .globl g_c6_ble_host
