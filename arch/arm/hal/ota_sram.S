/* ============================================================================
 * MeshCore Pure ARM Thumb-2 — SRAM-Resident nRF52840 NVMC OTA Apply Routines
 *
 * Placed in .data.sram_ota_apply ("awx") so Reset_Handler copies both routines
 * into executable SRAM before any flash page at 0x26000.. is erased/written.
 * Extracted from src/app/app_common.c so src/app/ stays 100% pure C.
 * ============================================================================ */
    .syntax unified
    .cpu cortex-m4
    .thumb

    .section .data.sram_ota_apply, "awx", %progbits
    .balign 4

/* ----------------------------------------------------------------------------
 * void _sram_switch_to_installer(u32 app_start=r0, u32 inst_sp=r1, u32 inst_reset=r2)
 * Erases page 0 (0x26000), writes installer vector (reset, then SP last), resets.
 * ---------------------------------------------------------------------------- */
    .global _sram_switch_to_installer
    .type _sram_switch_to_installer, %function
    .thumb_func
_sram_switch_to_installer:
    cpsid   i
    movw    r3, #0x0600
    movt    r3, #0x4001             /* NRF_WDT->RR[0] */
    movw    r4, #0x4635
    movt    r4, #0x6E52             /* WDT_RR_RELOAD = 0x6E524635 */
    str     r4, [r3, #0]
    movw    r3, #0xE000
    movt    r3, #0x4001             /* NRF_NVMC */
1:  ldr     r4, [r3, #0x400]; tst r4, #1; beq 1b
    movs    r4, #2; str r4, [r3, #0x504]    /* EEN */
2:  ldr     r4, [r3, #0x400]; tst r4, #1; beq 2b
    str     r0, [r3, #0x508]                /* ERASEPAGE */
3:  ldr     r4, [r3, #0x400]; tst r4, #1; beq 3b
    movs    r4, #1; str r4, [r3, #0x504]    /* WEN */
4:  ldr     r4, [r3, #0x400]; tst r4, #1; beq 4b
    str     r2, [r0, #4]                    /* Reset_Handler first */
5:  ldr     r4, [r3, #0x400]; tst r4, #1; beq 5b
    str     r1, [r0, #0]                    /* Initial SP last (atomic commit) */
6:  ldr     r4, [r3, #0x400]; tst r4, #1; beq 6b
    movs    r4, #0; str r4, [r3, #0x504]    /* REN */
    movw    r3, #0x051C
    movt    r3, #0x4000             /* NRF_POWER->GPREGRET = 0 */
    str     r4, [r3, #0]
    dsb
    movw    r3, #0xED0C
    movt    r3, #0xE000             /* SCB->AIRCR */
    movw    r4, #0x0004
    movt    r4, #0x05FA             /* VECTKEY | SYSRESETREQ */
    str     r4, [r3, #0]
    dsb
7:  b       7b
    .size _sram_switch_to_installer, . - _sram_switch_to_installer

/* tests/ota_sram_arm_wrap.S overrides these and returns instead of resetting */
#ifndef OTA_APP_BASE
#define OTA_APP_BASE        0x00026000
#endif
#define OTA_STUB_RAM        0x20030000  /* free RAM before anything is started */
#define OTA_STUB_SP         0x20040000  /* end of the 256 KB RAM */
#define OTA_STUB_SIZE       512         /* fixed size of the stub code, padded */

    .macro NVMC_WAIT_READY          /* r3 = NVMC base; clobbers r12 */
88: ldr     r12, [r3, #0x400]
    tst     r12, #1
    beq     88b
    .endm

/* ----------------------------------------------------------------------------
 * void _sram_nvmc_apply_app(u32 len_aligned=r0, u32 stage_base=r1)
 * 1. Replaces app page 0 with a small resume stub, so a half-copied image is never
 *    started: after a power loss the bootloader starts the stub, which repeats the copy.
 * 2. Copies pages 1..N-1 from stage_base -> 0x26000.., then page 0 LAST with word 0
 *    (SP) written last, then triggers SYSRESETREQ.
 * Only while page 0 itself is rewritten (a fraction of a second, twice) does a power loss
 * leave no application; the bootloader then stays in DFU mode.
 * Precondition: len_aligned <= stage_base - 0x26000 (src and dst disjoint).
 * Stub page: +0 SP, +4 Reset, +8 len_aligned, +12 stage_base, +16 code.
 * ---------------------------------------------------------------------------- */
    .balign 4
    .global _sram_nvmc_apply_app
    .type _sram_nvmc_apply_app, %function
    .thumb_func
_sram_nvmc_apply_app:
    cpsid   i
    cmp     r0, #0
    beq     _ota_apply_pages        /* nothing to copy: just reset */
    movw    r3, #0x0600
    movt    r3, #0x4001             /* NRF_WDT->RR[0] */
    movw    r4, #0x4635
    movt    r4, #0x6E52             /* WDT_RR_RELOAD */
    str     r4, [r3, #0]
    movw    r3, #0xE000
    movt    r3, #0x4001             /* NRF_NVMC */
    movw    r4, #(OTA_APP_BASE & 0xFFFF)
    movt    r4, #(OTA_APP_BASE >> 16)
    NVMC_WAIT_READY
    movs    r7, #2; str r7, [r3, #0x504]    /* EEN */
    NVMC_WAIT_READY
    str     r4, [r3, #0x508]                /* ERASEPAGE */
    NVMC_WAIT_READY
    movs    r7, #1; str r7, [r3, #0x504]    /* WEN */
    NVMC_WAIT_READY
    adr     r5, _ota_stub_begin
    add     r6, r4, #16
    mov     r7, #OTA_STUB_SIZE
1:  subs    r7, r7, #4
    ldr     r2, [r5, r7]
    str     r2, [r6, r7]
    NVMC_WAIT_READY
    cmp     r7, #0
    bne     1b
    str     r1, [r4, #12]
    NVMC_WAIT_READY
    str     r0, [r4, #8]
    NVMC_WAIT_READY
    add     r2, r4, #17                     /* Reset = stub code, Thumb bit set */
    str     r2, [r4, #4]
    NVMC_WAIT_READY
    movw    r2, #(OTA_STUB_SP & 0xFFFF)
    movt    r2, #(OTA_STUB_SP >> 16)
    str     r2, [r4, #0]                    /* SP last: the page becomes bootable */
    NVMC_WAIT_READY
    movs    r7, #0; str r7, [r3, #0x504]    /* REN */
#ifdef OTA_SRAM_TEST
    ldr     r7, =ota_test_stop
    ldr     r7, [r7]
    cbz     r7, 2f
    bx      lr
2:
#endif
    b       _ota_apply_pages
    .size _sram_nvmc_apply_app, . - _sram_nvmc_apply_app

    .balign 4
_ota_stub_begin:
    /* Reset entry in flash page 0: run from RAM, because page 0 gets erased in the end */
    cpsid   i
    movw    r4, #(OTA_APP_BASE & 0xFFFF)
    movt    r4, #(OTA_APP_BASE >> 16)
    add     r5, r4, #16
    movw    r6, #(OTA_STUB_RAM & 0xFFFF)
    movt    r6, #(OTA_STUB_RAM >> 16)
    mov     r7, #OTA_STUB_SIZE
1:  subs    r7, r7, #4
    ldr     r0, [r5, r7]
    str     r0, [r6, r7]
    cmp     r7, #0
    bne     1b
    ldr     r0, [r4, #8]
    ldr     r1, [r4, #12]
    dsb
    isb
    adr     r2, _ota_stub_begin
    adr     r7, _ota_apply_pages
    subs    r7, r7, r2
    add     r6, r6, r7
    orr     r6, r6, #1
    bx      r6

    .balign 4
    .type _ota_apply_pages, %function
    .thumb_func
_ota_apply_pages:                   /* r0 = len_aligned, r1 = stage_base */
    mov     r8, r1                  /* stage_base */
    movw    r1, #0x0600
    movt    r1, #0x4001             /* NRF_WDT->RR[0] */
    movw    r2, #0x4635
    movt    r2, #0x6E52             /* WDT_RR_RELOAD */
    str     r2, [r1, #0]
    movw    r7, #4095
    adds    r0, r0, r7
    bic     r0, r0, r7
    cmp     r0, #4096
    blo     30f
    movw    r3, #0xE000
    movt    r3, #0x4001             /* NRF_NVMC */
    movw    r4, #((OTA_APP_BASE + 0x1000) & 0xFFFF)
    movt    r4, #((OTA_APP_BASE + 0x1000) >> 16)    /* dst = page 1 */
    add.w   r5, r8, #4096           /* src = stage_base + 4096 */
    movw    r6, #(OTA_APP_BASE & 0xFFFF)
    movt    r6, #(OTA_APP_BASE >> 16)
    adds    r6, r6, r0              /* end = 0x26000 + len_aligned */
10:
    cmp     r4, r6
    bhs     20f
    str     r2, [r1, #0]            /* WDT feed per page */
11: ldr     r7, [r3, #0x400]; tst r7, #1; beq 11b
    movs    r7, #2; str r7, [r3, #0x504]    /* EEN */
12: ldr     r7, [r3, #0x400]; tst r7, #1; beq 12b
    str     r4, [r3, #0x508]                /* ERASEPAGE */
13: ldr     r7, [r3, #0x400]; tst r7, #1; beq 13b
    movs    r7, #1; str r7, [r3, #0x504]    /* WEN */
14: ldr     r7, [r3, #0x400]; tst r7, #1; beq 14b
    movw    r12, #1024
15:
    ldr     r7, [r5], #4
    str     r7, [r4], #4
16: ldr     r7, [r3, #0x400]; tst r7, #1; beq 16b
    subs    r12, r12, #1
    bne     15b
    movs    r7, #0; str r7, [r3, #0x504]    /* REN */
    b       10b
20:
    /* Page 0 (0x26000) LAST, words descending so word 0 (SP) commits last */
    movw    r4, #(OTA_APP_BASE & 0xFFFF)
    movt    r4, #(OTA_APP_BASE >> 16)
    mov     r5, r8
    str     r2, [r1, #0]
21: ldr     r7, [r3, #0x400]; tst r7, #1; beq 21b
    movs    r7, #2; str r7, [r3, #0x504]
22: ldr     r7, [r3, #0x400]; tst r7, #1; beq 22b
    str     r4, [r3, #0x508]
23: ldr     r7, [r3, #0x400]; tst r7, #1; beq 23b
    movs    r7, #1; str r7, [r3, #0x504]
24: ldr     r7, [r3, #0x400]; tst r7, #1; beq 24b
    movw    r12, #4096
25:
    subs    r12, r12, #4
    ldr     r7, [r5, r12]
    str     r7, [r4, r12]
26: ldr     r7, [r3, #0x400]; tst r7, #1; beq 26b
    cmp     r12, #0
    bne     25b
    movs    r7, #0; str r7, [r3, #0x504]
30:
#ifdef OTA_SRAM_TEST
    bx      lr
#endif
    dsb
    movw    r1, #0xED0C
    movt    r1, #0xE000             /* SCB->AIRCR */
    movw    r2, #0x0004
    movt    r2, #0x05FA             /* VECTKEY | SYSRESETREQ */
    str     r2, [r1, #0]
    dsb
31: b       31b
    .size _ota_apply_pages, . - _ota_apply_pages
    .org    _ota_stub_begin + OTA_STUB_SIZE     /* fails to assemble if the stub outgrows it */
