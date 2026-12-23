/* ============================================================================
 * MeshCore Pure ARM Thumb-2 — Nordic SoftDevice S140 6.1.1 Driver (Top-Level)
 * Includes modular sub-files from arch/arm/hal/sd/.
 * ============================================================================ */

#include "sd/sd_soc.inc"
#include "sd/sd_ble_init.inc"
#include "sd/sd_ble_poll.inc"
    .weak g_comp_ble_name
    .weak g_ble_default_pin_closed
