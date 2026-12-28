/* ============================================================================
 * MeshCore Pure ARM Thumb-2 — nRF52840 Bare-Metal Cortex-M4F Startup & Vectors
 * Vector table placed at 0x00026000 (above MBR + SoftDevice S140 6.1.1).
 * ============================================================================ */
    .syntax unified
    .thumb
    .include "meshcore_consts.inc"

    .equ SCB_VTOR,      0xE000ED08
    .equ SCB_CPACR,     0xE000ED88
    .equ SYST_CSR,      0xE000E010
    .equ NVIC_ICER0,    0xE000E180
    .equ NVIC_ICPR0,    0xE000E280

/* ============================================================================
 * Cortex-M4F Vector Table (16 core + 48 nRF52840 external IRQs = 64 words)
 * ============================================================================ */
    .section .isr_vector, "a", %progbits
    .align 2
    .global _isr_vector
_isr_vector:
    .word _estack                   /* 0:  Initial SP */
    .word Reset_Handler             /* 1:  Reset */
    .word NMI_Handler               /* 2:  NMI */
    .word HardFault_Handler         /* 3:  HardFault */
    .word MemManage_Handler         /* 4:  MemManage */
    .word BusFault_Handler          /* 5:  BusFault */
    .word UsageFault_Handler        /* 6:  UsageFault */
    .word 0                         /* 7:  Reserved */
    .word 0                         /* 8:  Reserved */
    .word 0                         /* 9:  Reserved */
    .word 0                         /* 10: Reserved */
    .word SVC_Handler               /* 11: SVCall */
    .word DebugMon_Handler          /* 12: DebugMon */
    .word 0                         /* 13: Reserved */
    .word PendSV_Handler            /* 14: PendSV */
    .word SysTick_Handler           /* 15: SysTick */

    /* nRF52840 External Interrupts (IRQ 0..47) */
    .word Default_Handler           /* IRQ 0:  POWER_CLOCK */
    .word Default_Handler           /* IRQ 1:  RADIO */
    .word UARTE0_UART0_IRQHandler   /* IRQ 2:  UARTE0_UART0 (GPS NMEA RX) */
    .word Default_Handler           /* IRQ 3:  SPIM0_SPIS0_TWIM0_TWIS0 */
    .word Default_Handler           /* IRQ 4:  SPIM1_SPIS1_TWIM1_TWIS1 */
    .word Default_Handler           /* IRQ 5:  NFCT */
    .word GPIOTE_IRQHandler         /* IRQ 6:  GPIOTE (SX1262 DIO1 instant wake) */
    .word Default_Handler           /* IRQ 7:  SAADC */
    .word Default_Handler           /* IRQ 8:  TIMER0 */
    .word Default_Handler           /* IRQ 9:  TIMER1 */
    .word Default_Handler           /* IRQ 10: TIMER2 */
    .word Default_Handler           /* IRQ 11: RTC0 */
    .word Default_Handler           /* IRQ 12: TEMP */
    .word Default_Handler           /* IRQ 13: RNG */
    .word Default_Handler           /* IRQ 14: ECB */
    .word Default_Handler           /* IRQ 15: CCM_AAR */
    .word Default_Handler           /* IRQ 16: WDT */
    .word RTC1_IRQHandler           /* IRQ 17: RTC1 */
    .word Default_Handler           /* IRQ 18: QDEC */
    .word Default_Handler           /* IRQ 19: COMP_LPCOMP */
    .word Default_Handler           /* IRQ 20: SWI0_EGU0 */
    .word Default_Handler           /* IRQ 21: SWI1_EGU1 */
    .word SWI2_EGU2_IRQHandler      /* IRQ 22: SWI2_EGU2 (SoftDevice events) */
    .word Default_Handler           /* IRQ 23: SWI3_EGU3 */
    .word Default_Handler           /* IRQ 24: SWI4_EGU4 */
    .word Default_Handler           /* IRQ 25: SWI5_EGU5 */
    .word Default_Handler           /* IRQ 26: TIMER3 */
    .word Default_Handler           /* IRQ 27: TIMER4 */
    .word Default_Handler           /* IRQ 28: PWM0 */
    .word Default_Handler           /* IRQ 29: PDM */
    .word 0                         /* IRQ 30: Reserved */
    .word 0                         /* IRQ 31: Reserved */
    .word Default_Handler           /* IRQ 32: MWU */
    .word Default_Handler           /* IRQ 33: PWM1 */
    .word Default_Handler           /* IRQ 34: PWM2 */
    .word Default_Handler           /* IRQ 35: SPIM2_SPIS2_SPI2 */
    .word Default_Handler           /* IRQ 36: RTC2 */
    .word Default_Handler           /* IRQ 37: I2S */
    .word Default_Handler           /* IRQ 38: FPU */
    .word USBD_IRQHandler           /* IRQ 39: USBD */
    .word Default_Handler           /* IRQ 40: UARTE1 */
    .word Default_Handler           /* IRQ 41: QSPI */
    .word Default_Handler           /* IRQ 42: CRYPTOCELL */
    .word 0                         /* IRQ 43: Reserved */
    .word 0                         /* IRQ 44: Reserved */
    .word Default_Handler           /* IRQ 45: PWM3 */
    .word 0                         /* IRQ 46: Reserved */
    .word Default_Handler           /* IRQ 47: SPIM3 */

    .text

/* ============================================================================
 * Reset_Handler: Set VTOR, enable FPU, init .data/.bss, boot HAL + board + app
 * ============================================================================ */
    .global Reset_Handler
    .type Reset_Handler, %function
    .thumb_func
Reset_Handler:
    /* Mask interrupts FIRST while disabling any stale bootloader SysTick/NVIC IRQs */
    cpsid   i
    movs    r0, #0
    ldr     r1, =SYST_CSR
    str     r0, [r1]
    mvn     r2, #0
    ldr     r1, =NVIC_ICER0
    str     r2, [r1, #0]
    str     r2, [r1, #4]
    ldr     r1, =NVIC_ICPR0
    str     r2, [r1, #0]
    str     r2, [r1, #4]

    /* Set VTOR = &_isr_vector (0x00026000) */
    ldr     r0, =SCB_VTOR
    ldr     r1, =_isr_vector
    str     r1, [r0]
    dsb
    isb

    /* Enable Cortex-M4F FPU (CP10 & CP11 full access) */
    ldr     r0, =SCB_CPACR
    ldr     r1, [r0]
    orr     r1, r1, #(0x0F << 20)
    str     r1, [r0]
    dsb
    isb

    /* Copy .data from Flash (_sidata) to RAM (_sdata .. _edata) */
    ldr     r0, =_sdata
    ldr     r1, =_edata
    ldr     r2, =_sidata
.Lcopy_data:
    cmp     r0, r1
    bhs     .Lzero_bss_init
    ldr     r3, [r2], #4
    str     r3, [r0], #4
    b       .Lcopy_data

    /* Zero .bss (_sbss .. _ebss) */
.Lzero_bss_init:
    ldr     r0, =_sbss
    ldr     r1, =_ebss
    movs    r2, #0
.Lzero_bss:
    cmp     r0, r1
    bhs     .Lboot_hal
    str     r2, [r0], #4
    b       .Lzero_bss

.Lboot_hal:
    /* Now that VTOR, FPU, .data, and .bss are clean, unmask interrupts */
    movs    r0, #0
    msr     basepri, r0
    cpsie   i
    bl      hal_clock_init
    bl      board_init
    bl      app_main

.Lhalt:
    wfe
    b       .Lhalt
    .size Reset_Handler, . - Reset_Handler


/* Weak default exception & IRQ handlers */
    .global Default_Handler
    .type Default_Handler, %function
    .thumb_func
Default_Handler:
    b       Default_Handler

    .weak   UARTE0_UART0_IRQHandler
    .thumb_set UARTE0_UART0_IRQHandler, Default_Handler

/* ----------------------------------------------------------------------------
 * Fault_Handler (F-STAB-003): save the stacked PC/LR/EXC_RETURN in the .noinit
 * marker, then request a system reset. A silent `b .` hang on HardFault/bus/
 * usage faults was previously unrecoverable without a physical power cycle.
 * ------------------------------------------------------------------------- */
    .global Fault_Handler
    .type Fault_Handler, %function
    .thumb_func
Fault_Handler:
    mov     r0, lr
    tst     r0, #4
    ite     eq
    mrseq   r1, msp
    mrsne   r1, psp
    movs    r2, #0                  /* stacked context may be unavailable */
    movs    r3, #0
    ldr     r4, =0xE000ED28         /* CFSR: MSTKERR / STKERR */
    ldr     r4, [r4]
    ldr     r5, =0x1010
    tst     r4, r5
    bne     .Lfault_store
    tst     r1, #3
    bne     .Lfault_store
    ldr     r4, =_sdata             /* lower bound of this app's RAM */
    cmp     r1, r4
    blo     .Lfault_store
    ldr     r4, =_estack - 32
    cmp     r1, r4
    bhi     .Lfault_store
    ldr     r2, [r1, #24]           /* stacked PC */
    ldr     r3, [r1, #20]           /* stacked LR */
.Lfault_store:
    ldr     r4, =g_fault_marker
    movs    r5, #0
    str     r5, [r4]
    str     r2, [r4, #4]
    str     r3, [r4, #8]
    str     r0, [r4, #12]           /* EXC_RETURN */
    dmb
    ldr     r5, =0x46554C54
    str     r5, [r4]                 /* publish last */
    dsb
    ldr     r4, =0xE000ED0C         /* SCB->AIRCR */
    ldr     r5, =0x05FA0004         /* VECTKEY | SYSRESETREQ */
    str     r5, [r4]
    dsb
1:  b       1b
    .size Fault_Handler, . - Fault_Handler

    .weak NMI_Handler
    .thumb_set NMI_Handler, Default_Handler
    .weak HardFault_Handler
    .thumb_set HardFault_Handler, Fault_Handler
    .weak MemManage_Handler
    .thumb_set MemManage_Handler, Fault_Handler
    .weak BusFault_Handler
    .thumb_set BusFault_Handler, Fault_Handler
    .weak UsageFault_Handler
    .thumb_set UsageFault_Handler, Fault_Handler
    .weak SVC_Handler
    .thumb_set SVC_Handler, Default_Handler
    .weak DebugMon_Handler
    .thumb_set DebugMon_Handler, Default_Handler
    .weak PendSV_Handler
    .thumb_set PendSV_Handler, Default_Handler
    .weak SysTick_Handler
    .thumb_set SysTick_Handler, Default_Handler
    .weak GPIOTE_IRQHandler
    .thumb_set GPIOTE_IRQHandler, Default_Handler
    .weak RTC1_IRQHandler
    .thumb_set RTC1_IRQHandler, Default_Handler
    .weak SWI2_EGU2_IRQHandler
    .thumb_set SWI2_EGU2_IRQHandler, Default_Handler
    .weak USBD_IRQHandler
    .thumb_set USBD_IRQHandler, Default_Handler
