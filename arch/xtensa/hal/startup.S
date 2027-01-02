/* ============================================================================
 * MeshCore Pure Xtensa LX7 Assembly — ESP32-S3 Bare-Metal Startup (IRAM)
 * Entry `_start`: initializes Windowed ABI (PS.WOE=1), stack at 0x3FCE0000,
 * zeroes .bss, disables watchdogs, calls board_init() then app_main().
 * ============================================================================ */

    .section .rodata_desc, "a", @progbits
    .align 4
    .global g_esp_app_desc
g_esp_app_desc:
    /* ESP-IDF esp_app_desc_t (256 bytes) required at DROM[0] (0x3C000020) */
    .word 0xABCD5432                /* magic_word */
    .word 0                         /* secure_version */
    .word 0, 0                      /* reserv1[2] */
#ifndef MCFW_VERSION_STR
#define MCFW_VERSION_STR "1"
#endif
#include "s3_irq_consts.inc"
    .weak   g_s3_conn_intv_ms
.Lapp_desc_ver:
    .ascii "ommesh-fw "
    .ascii MCFW_VERSION_STR         /* version[32] */
    .space 32 - (. - .Lapp_desc_ver)
    .ascii "ommesh-fw"              /* project_name[32] */
    .space 23
    .ascii "00:00:00"               /* time[16] */
    .space 8
    .ascii "2026-12-05"             /* date[16] */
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

/* ============================================================================
 * Dedicated BSS save area & 4 KB ISR stack for Xtensa Level-1 BLE/Timer IRQs
 * ============================================================================ */
    .section .bss.xt_isr, "aw", @nobits
    .align 16
g_xt_isr_regs:
    .space 256                      /* 64 physical registers (16 panes x 4) */
g_xt_isr_ctx:
    .space 32                       /* epc1, eps1, sar, lbeg, lend, lcount, wb, ws */
    .globl g_xt_irq_event
    /* Four words following the save area, outside register restore.
     * Keep the 4 KiB stack and both handler pairs at 16-byte boundaries. */
g_xt_irq_event: .space 4
    .globl g_xt_irq_rwble
g_xt_irq_rwble: .space 4
    .globl g_xt_irq_rwble_us
g_xt_irq_rwble_us: .space 4
    .globl g_xt_irq_btbb
g_xt_irq_btbb:  .space 4
    .align 16
g_xt_isr_stack:
    .space 4096
g_xt_isr_stack_top:
    .globl g_xt_irq12_fn
    .globl g_xt_irq12_arg
    .globl g_xt_irq13_fn
    .globl g_xt_irq13_arg
g_xt_irq12_fn:  .space 4            /* CPU IRQ 12 handler (BT_BB source 5) */
g_xt_irq12_arg: .space 4
g_xt_irq13_fn:  .space 4            /* CPU IRQ 13 handler (RWBLE source 8) */
g_xt_irq13_arg: .space 4

    .section .iram0.text, "ax"
    .align 4
    .literal_position
_xt_level1_handler:
    /* Fast path: save a2 to excsave1, a3 to misc0; check if ONLY TIMER0 (IRQ 6)
     * and/or GPIO/Serial wakeup (S3_WAKE_CPU_IRQ) fired (preserving BLE IRQs 12/13!). */
    wsr     a2, excsave1
    wsr     a3, misc0
    rsr     a2, exccause
    beqi    a2, 4, .Lxt_level1_irq
    j       .Lxt_fault              /* do not use the interrupted stack/IRQ path */
.Lxt_level1_irq:
    rsr     a2, interrupt
    rsr     a3, intenable
    and     a2, a2, a3
    beqz    a2, .Lxt_irq_full
    movi    a3, ~S3_WAKE_INTENABLE_MASK
    and     a3, a2, a3
    bnez    a3, .Lxt_irq_full
    /* SYSTIMER TARGET0 / TIMER0 / GPIO / Serial wakeup fast-path for waiti 0 */
    rsr     a2, intenable
    movi    a3, ~S3_WAKE_INTENABLE_MASK
    and     a2, a2, a3
    wsr     a2, intenable
    movi    a2, 0
    wsr     a2, ccompare0
    movi    a2, 0x60023000          /* SYSTIMER_BASE */
    movi    a3, 0
    s32i    a3, a2, 0x64            /* SYSTIMER_INT_ENA = 0 */
    movi    a3, 1
    s32i    a3, a2, 0x6C            /* SYSTIMER_INT_CLR = 1 */
    movi    a2, 0x60004000          /* GPIO_BASE */
    movi    a3, -1                  /* 0xFFFFFFFF */
    s32i    a3, a2, 0x4C            /* GPIO_STATUS_W1TC */
    s32i    a3, a2, 0x58            /* GPIO_STATUS1_W1TC */
    memw
    rsync
    rsr     a3, misc0
    rsr     a2, excsave1
    rfe

.Lxt_fault:
    movi    a4, g_fault_marker
    movi    a5, 0                   /* invalidate any older record */
    s32i    a5, a4, 0
    rsr     a5, epc1
    s32i    a5, a4, 4
    rsr     a5, exccause
    s32i    a5, a4, 8
    rsr     a5, excvaddr
    s32i    a5, a4, 12
    memw
    movi    a5, 0x46554C54          /* publish the completed record */
    s32i    a5, a4, 0
    memw
    movi    a4, 0x60008000          /* RTC_CNTL_BASE */
    l32i    a5, a4, 0
    movi    a6, 0x80000000          /* SW_SYS_RST */
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw
1:  j       1b

.Lxt_irq_full:
    /* Full 64-register-file save (Windowed-ABI safe, PS.EXCM=1 throughout save) */
    movi    a2, g_xt_isr_regs
    s32i    a0, a2, 0
    s32i    a1, a2, 4
    rsr     a0, excsave1
    s32i    a0, a2, 8               /* original a2 */
    rsr     a0, misc0
    s32i    a0, a2, 12              /* original a3 */

    /* Save special registers & window state */
    movi    a0, g_xt_isr_ctx
    rsr     a1, epc1;        s32i a1, a0, 0
    rsr     a1, ps;          s32i a1, a0, 4
    rsr     a1, sar;         s32i a1, a0, 8
    rsr     a1, lbeg;        s32i a1, a0, 12
    rsr     a1, lend;        s32i a1, a0, 16
    rsr     a1, lcount;      s32i a1, a0, 20
    rsr     a1, windowbase;  s32i a1, a0, 24
    rsr     a1, windowstart; s32i a1, a0, 28

    /* Save remaining 15 register panes (W0+1 .. W0+15) */
    addi    a0, a2, 16
    movi    a1, 15
.Lxt_save_lp:
    s32i    a4, a0, 0
    s32i    a5, a0, 4
    s32i    a6, a0, 8
    s32i    a7, a0, 12
    addi    a4, a0, 16
    addi    a5, a1, -1
    rotw    1
    bnez    a1, .Lxt_save_lp
    rotw    1

    /* Switch to clean Windowed-ABI ISR stack (WB=0, WS=1, PS=WOE|UM|INTLEVEL=3).
     * Seed valid caller-SP chain at [a1-12] so WindowOverflow8/12 never dereferences NULL! */
    movi    a0, 0
    wsr     a0, windowbase
    rsync
    movi    a0, 1
    wsr     a0, windowstart
    rsync
    movi    a1, g_xt_isr_stack_top - 64
    movi    a2, g_xt_isr_stack_top - 16
    movi    a3, g_xt_isr_stack_top - 76
    s32i    a2, a3, 0               /* caller SP at [a1-12] for WindowOverflow8/12 */
    movi    a0, 0x00040023          /* WOE=1 (bit 18), UM=1 (bit 5), EXCM=0, INTLEVEL=3 */
    wsr     a0, ps
    rsync

    /* Call Windowed-ABI IRQ dispatcher */
    call8   _xt_irq_dispatch_c

    /* Re-enter EXCM=1 critical state before restoring interrupted register file */
    movi    a0, 0x00040013          /* WOE=1, EXCM=1 (bit 4), INTLEVEL=3 */
    wsr     a0, ps
    rsync

    movi    a0, g_xt_isr_ctx
    l32i    a2, a0, 28              /* load windowstart BEFORE rotating windowbase! */
    l32i    a1, a0, 24              /* load windowbase */
    wsr     a2, windowstart
    wsr     a1, windowbase
    rsync

    /* Restore panes W0+1 .. W0+15 forward (rotw +1):
     * At wb = W0+k (k=1..15): a0..a3 = pane W0+k, a4 = ptr, a5 = cnt.
     * Next ptr/cnt are staged in a8, a9 (pane W0+k+2, not yet restored)
     * so W0+1..W0+k are never touched after being loaded. */
    rotw    1                       /* wb = W0 + 1 */
    movi    a4, g_xt_isr_regs + 16
    movi    a5, 15
.Lxt_rest_lp:
    l32i    a0, a4, 0
    l32i    a1, a4, 4
    l32i    a2, a4, 8
    l32i    a3, a4, 12
    addi    a5, a5, -1
    beqz    a5, .Lxt_rest_done
    addi    a8, a4, 16
    mov     a9, a5
    rotw    1
    j       .Lxt_rest_lp
.Lxt_rest_done:
    rotw    1                       /* wb = W0 + 16 == W0 (original) */
    /* Restore special registers, then pane W0 (a0..a3) */
    movi    a0, g_xt_isr_ctx
    l32i    a1, a0, 0;  wsr a1, epc1
    l32i    a1, a0, 4;  wsr a1, ps
    l32i    a1, a0, 8;  wsr a1, sar
    l32i    a1, a0, 12; wsr a1, lbeg
    l32i    a1, a0, 16; wsr a1, lend
    l32i    a1, a0, 20; wsr a1, lcount
    rsync
    movi    a0, g_xt_isr_regs
    l32i    a1, a0, 4
    l32i    a2, a0, 8
    l32i    a3, a0, 12
    l32i    a0, a0, 0
    rfe

    .align 4
    .literal_position
    .type _xt_irq_dispatch_c, @function
_xt_irq_dispatch_c:
    entry   sp, 48
    rsr     a2, interrupt
    rsr     a3, intenable
    and     a4, a2, a3              /* a4 = active enabled IRQs */

    /* TIMER0 (S3_TIMER0_CPU_IRQ) if also pending */
    bbci    a4, S3_TIMER0_CPU_IRQ, 1f
    movi    a5, ~(1 << S3_TIMER0_CPU_IRQ)
    and     a3, a3, a5
    wsr     a3, intenable
    movi    a5, 0
    wsr     a5, ccompare0
    rsync
1:
    /* GPIO/Serial/SYSTIMER wakeup (S3_WAKE_CPU_IRQ) if also pending alongside BLE IRQ */
    bbci    a4, S3_WAKE_CPU_IRQ, 15f
    movi    a5, ~(1 << S3_WAKE_CPU_IRQ)
    and     a3, a3, a5
    wsr     a3, intenable
    movi    a5, 0x60023000          /* SYSTIMER_BASE */
    movi    a6, 0
    s32i    a6, a5, 0x64            /* SYSTIMER_INT_ENA = 0 */
    movi    a6, 1
    s32i    a6, a5, 0x6C            /* SYSTIMER_INT_CLR = 1 */
    movi    a5, 0x60004000
    movi    a6, -1
    s32i    a6, a5, 0x4C            /* GPIO_STATUS_W1TC */
    s32i    a6, a5, 0x58            /* GPIO_STATUS1_W1TC */
    memw
    rsync
15:
    /* CPU IRQ 13: RWBLE (peripheral source 8) */
    bbci    a4, 13, 2f
    /* Timestamp before publishing the count. The clock is also used
     * by the S3 reservation timer and wraps independently of millis. */
    movi    a5, 0x60035000
    memw
    l32i    a6, a5, 0
    movi    a7, 0x60031010
    l32i    a7, a7, 0
    S3_RWBLE_STAMP
    movi    a5, g_xt_irq_rwble
    l32i    a6, a5, 0
    addi    a6, a6, 1
    s32i    a6, a5, 0
    movi    a5, g_xt_irq13_fn
    l32i    a8, a5, 0
    beqz    a8, 2f
    movi    a5, g_xt_irq13_arg
    l32i    a10, a5, 0
    callx8  a8
2:
    /* CPU IRQ 12: BT_BB (peripheral source 5) */
    bbci    a4, 12, 3f
    movi    a5, g_xt_irq_btbb
    l32i    a6, a5, 0
    addi    a6, a6, 1
    s32i    a6, a5, 0
    movi    a5, g_xt_irq12_fn
    l32i    a8, a5, 0
    beqz    a8, 3f
    movi    a5, g_xt_irq12_arg
    l32i    a10, a5, 0
    callx8  a8
3:
    retw.n
    .size _xt_irq_dispatch_c, .-_xt_irq_dispatch_c

    .align 4
_xt_double_exc_handler:
    j       _xt_double_exc_handler

    .section .iram0.text, "ax"
    .align 4
    .global _start
    .type _start, @function
_start:
    /* ESP-IDF 2nd-stage bootloader invokes entry via callx4 (PS.WOE=1, CALLINC=1).
     * Consume CALLINC cleanly, disable IRQs & install our vector table, then detach
     * completely from bootloader register windows (WINDOWBASE=0, WINDOWSTART=1) and
     * seed our DRAM stack with a valid caller-SP sentinel at [sp-12] so WindowOverflow8/12
     * spills safely inside DRAM and NEVER touches [bootloader_sp - 32..-17] or NULL. */
    entry   sp, 16
    movi    a0, 0
    wsr     a0, intenable
    movi    a8, _xt_vecbase
    wsr     a8, vecbase
    rsync

    /* Reset Windowed ABI state cleanly (Xtensa ISA 4.7.4) */
    movi    a0, 0x00000020          /* WOE=0, UM=1, EXCM=0, INTLEVEL=0 */
    wsr     a0, ps
    rsync
    movi    a0, 0
    wsr     a0, windowbase
    rsync
    movi    a0, 1
    wsr     a0, windowstart
    rsync
    movi    a0, 0x00040020          /* WOE=1 (bit 18), UM=1 (bit 5), EXCM=0, INTLEVEL=0 */
    wsr     a0, ps
    rsync

    /* Terminate backtrace and set initial DRAM stack (_stack_top - 64) with
     * sentinel caller SP (_stack_top - 16) at [sp - 12] for WindowOverflow8/12 */
    movi    a0, 0
    movi    a1, _stack_top - 64
    movi    a2, _stack_top - 16
    movi    a3, _stack_top - 76
    s32i    a2, a3, 0
    memw

    /* Zero .bss section (_bss_start .. _bss_end, 4-byte aligned) */
    movi    a8, _bss_start
    movi    a9, _bss_end
    movi    a10, 0
.Lbss_zero:
    bgeu    a8, a9, .Lbss_done
    s32i    a10, a8, 0
    addi    a8, a8, 4
    j       .Lbss_zero
.Lbss_done:

    /* Configure ESP32-S3 ICache (16KB, 4-way, 32B) & DCache (32KB, 4-way, 32B)
     * in IRAM before executing any code from IROM (0x42000000)! */
    movi    a8, 0x4000189C          /* rom_Cache_Suspend_ICache */
    callx8  a8
    movi    a10, 0x4000
    movi    a11, 4
    movi    a12, 32
    movi    a8, 0x40001A1C          /* rom_config_instruction_cache_mode */
    callx8  a8
    movi    a10, 0
    movi    a8, 0x400018A8          /* Cache_Resume_ICache */
    callx8  a8
    movi    a8, 0x400018B4          /* rom_Cache_Suspend_DCache */
    callx8  a8
    movi    a10, 0x8000
    movi    a11, 4
    movi    a12, 32
    movi    a8, 0x40001A28          /* rom_config_data_cache_mode */
    callx8  a8
    movi    a10, 0
    movi    a8, 0x400018C0          /* Cache_Resume_DCache */
    callx8  a8

    /* Disable boot watchdogs, start SYSTIMER, lower CPU clock to 80 MHz + enable waiti gating,
     * then arm 20s TIMG0 safety WDT */
    movi    a8, hal_wdt_disable
    callx8  a8
    movi    a8, hal_cpu_power_init
    callx8  a8
    movi    a8, hal_wdt_arm_20s
    callx8  a8

    /* Initialize board hardware (VEXT, GPIO, SPI2, FEM, serial, display) */
    movi    a8, board_init
    callx8  a8

    /* Enter MeshCore role application (app_repeater.S or app_companion.S) */
    movi    a8, app_main
    callx8  a8

.Lhalt:
    waiti   0
    j       .Lhalt
    .size _start, .-_start
