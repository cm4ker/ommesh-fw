/* ============================================================================
 * MeshCore Pure Xtensa LX6 Assembly — Classic ESP32 Bare-Metal Startup (IRAM)
 * Entry `_start`: initializes Windowed ABI (PS.WOE=1), stack at 0x3FFDC000,
 * zeroes .bss (preserving .noinit fault marker), disables watchdogs, starts
 * TIMG0 1 MHz monotonic clock, calls board_init() then app_main().
 * ============================================================================ */

    .section .rodata_desc, "a", @progbits
    .align 4
    .global g_esp_app_desc
g_esp_app_desc:
    /* ESP-IDF esp_app_desc_t (256 bytes) required at DROM[0] (0x3F400020) */
    .word 0xABCD5432                /* magic_word */
    .word 0                         /* secure_version */
    .word 0, 0                      /* reserv1[2] */
#ifndef MCFW_VERSION_STR
#define MCFW_VERSION_STR "1"
#endif
.Lapp_desc_ver:
    .ascii "ommesh-fw "
    .ascii MCFW_VERSION_STR         /* version[32] */
    .space 32 - (. - .Lapp_desc_ver)
    .ascii "ommesh-fw"              /* project_name[32] */
    .space 23
    .ascii "00:00:00"               /* time[16] */
    .space 8
    .ascii "2026-12-26"             /* date[16] */
    .space 6
    .ascii "v5.0-asm"               /* idf_ver[32] */
    .space 24
    .space 32                       /* app_elf_sha256[32] */
    .space 80                       /* min/max efuse + reserv2 */

    .section .iram0.vectors, "ax", @progbits
    .balign 1024
    .global _xt_vecbase
_xt_vecbase:
    .org    0x000
    s32e    a0, a5, -16
    s32e    a1, a5, -12
    s32e    a2, a5,  -8
    s32e    a3, a5,  -4
    rfwo

    .org    0x040
    l32e    a0, a5, -16
    l32e    a1, a5, -12
    l32e    a2, a5,  -8
    l32e    a3, a5,  -4
    rfwu

    .org    0x080
    s32e    a0, a9, -16
    l32e    a0, a1, -12
    s32e    a1, a9, -12
    s32e    a2, a9,  -8
    s32e    a3, a9,  -4
    s32e    a4, a0, -32
    s32e    a5, a0, -28
    s32e    a6, a0, -24
    s32e    a7, a0, -20
    rfwo

    .org    0x0C0
    l32e    a0, a9, -16
    l32e    a1, a9, -12
    l32e    a2, a9,  -8
    l32e    a7, a1, -12
    l32e    a3, a9,  -4
    l32e    a4, a7, -32
    l32e    a5, a7, -28
    l32e    a6, a7, -24
    l32e    a7, a7, -20
    rfwu

    .org    0x100
    s32e    a0,  a13, -16
    l32e    a0,  a1,  -12
    s32e    a1,  a13, -12
    s32e    a2,  a13,  -8
    s32e    a3,  a13,  -4
    s32e    a4,  a0,  -48
    s32e    a5,  a0,  -44
    s32e    a6,  a0,  -40
    s32e    a7,  a0,  -36
    s32e    a8,  a0,  -32
    s32e    a9,  a0,  -28
    s32e    a10, a0,  -24
    s32e    a11, a0,  -20
    rfwo

    .org    0x140
    l32e    a0,  a13, -16
    l32e    a1,  a13, -12
    l32e    a2,  a13,  -8
    l32e    a11, a1,  -12
    l32e    a3,  a13,  -4
    l32e    a4,  a11, -48
    l32e    a5,  a11, -44
    l32e    a6,  a11, -40
    l32e    a7,  a11, -36
    l32e    a8,  a11, -32
    l32e    a9,  a11, -28
    l32e    a10, a11, -24
    l32e    a11, a11, -20
    rfwu

    /* Level-1 interrupt/exception vectors (Kernel 0x300 + User 0x340) */
    .org    0x300
    j       _xt_level1_handler

    .org    0x340
    j       _xt_level1_handler

    /* Double exception vector (0x3C0) */
    .org    0x3C0
    j       _xt_double_exc_handler

    .section .iram0.text, "ax"
    .align 4
    .literal_position
    .global _xt_level1_handler
    .type _xt_level1_handler, @function
_xt_level1_handler:
    wsr     a2, excsave1
    wsr     a3, misc0
    rsr     a2, exccause
    beqi    a2, 4, .Lxt_level1_irq
    j       .Lxt_fault

.Lxt_level1_irq:
    /* TIMER0 (IRQ 6) wakeup fast-path for waiti 0 */
    rsr     a2, intenable
    movi    a3, ~(1 << 6)
    and     a2, a2, a3
    wsr     a2, intenable
    movi    a2, 0
    wsr     a2, ccompare0
    rsync
    rsr     a3, misc0
    rsr     a2, excsave1
    rfe

.Lxt_fault:
    /* Record fault marker in .noinit and trigger classic ESP32 SW_SYS_RST */
    movi    a4, g_fault_marker
    movi    a5, 0
    s32i    a5, a4, 0
    rsr     a5, epc1
    s32i    a5, a4, 4
    rsr     a5, exccause
    s32i    a5, a4, 8
    rsr     a5, excvaddr
    s32i    a5, a4, 12
    memw
    movi    a5, 0x46554C54
    s32i    a5, a4, 0
    memw
    movi    a4, 0x3FF48000          /* RTC_CNTL_OPTIONS0_REG */
    l32i    a5, a4, 0
    movi    a6, 0x80000000          /* RTC_CNTL_SW_SYS_RST */
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw
.Lxt_fault_spin:
    j       .Lxt_fault_spin
    .size _xt_level1_handler, .-_xt_level1_handler

    .align 4
_xt_double_exc_handler:
    j       _xt_double_exc_handler

    .align 4
    .literal_position
    .global _start
    .type _start, @function
_start:
    /* ESP-IDF 2nd-stage bootloader invokes entry via callx4 (PS.WOE=1, CALLINC=1) */
    entry   sp, 16
    movi    a0, 0
    wsr     a0, intenable
    movi    a8, _xt_vecbase
    wsr     a8, vecbase
    rsync

    /* Set initial stack pointer in DRAM (_stack_top - 32B save area) */
    movi    a1, _stack_top
    addi    a1, a1, -32

    /* Zero .dram0.bss (_bss_start .. _bss_end, preserving .noinit) */
    movi    a8, _bss_start
    movi    a9, _bss_end
    movi    a10, 0
.Lbss_zero:
    bgeu    a8, a9, .Lbss_done
    s32i    a10, a8, 0
    addi    a8, a8, 4
    j       .Lbss_zero
.Lbss_done:

    /* Zero .dram1.bss (_bss1_start .. _bss1_end in upper SRAM1) */
    movi    a8, _bss1_start
    movi    a9, _bss1_end
.Lbss1_zero:
    bgeu    a8, a9, .Lbss1_done
    s32i    a10, a8, 0
    addi    a8, a8, 4
    j       .Lbss1_zero
.Lbss1_done:

    /* Disable boot watchdogs, start TIMG0 1 MHz monotonic timer, arm 20s safety WDT */
    movi    a8, hal_wdt_disable
    callx8  a8
    movi    a8, hal_wdt_arm_20s
    callx8  a8

    /* Initialize board hardware (IP5306, GPIO, VSPI, E22 FEM, UART0, ILI9342C) */
    movi    a8, board_init
    callx8  a8

    /* Enter MeshCore role application */
    movi    a8, app_main
    callx8  a8

.Lhalt:
    waiti   0
    j       .Lhalt
    .size _start, .-_start
