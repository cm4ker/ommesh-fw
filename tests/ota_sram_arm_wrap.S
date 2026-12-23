/* Runs the real nRF52840 updater in QEMU user mode: flash, RAM, NVMC and WDT are plain
 * memory mapped by tests/test_ota_sram.c, and the final reset returns to the caller. */
#define OTA_SRAM_TEST
#define OTA_APP_BASE 0x30026000

#include "../arch/arm/hal/ota_sram.S"

    .text
/* void ota_test_apply(u32 len, u32 stage) / void ota_test_call(u32 entry) */
    .global ota_test_apply
    .type ota_test_apply, %function
    .thumb_func
ota_test_apply:
    push    {r4-r8, lr}
    ldr     r2, =_sram_nvmc_apply_app
    blx     r2
    pop     {r4-r8, pc}

    .global ota_test_call
    .type ota_test_call, %function
    .thumb_func
ota_test_call:
    push    {r4-r8, lr}
    blx     r0
    pop     {r4-r8, pc}
