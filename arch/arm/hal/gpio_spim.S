/* ============================================================================
 * MeshCore Pure ARM Thumb-2 — nRF52840 P0/P1 GPIO & SPIM2 EasyDMA Radio Driver
 * Pin encoding: byte = (port << 5) | pin_num (0..31 P0, 32..63 P1, 0xFF unused)
 * ============================================================================ */
    .syntax unified
    .thumb
    .include "meshcore_consts.inc"

    .equ NRF_P0_BASE,           0x50000000
    .equ NRF_P1_BASE,           0x50000300
    .equ GPIO_OUTSET,           0x508
    .equ GPIO_OUTCLR,           0x50C
    .equ GPIO_IN,               0x510
    .equ GPIO_LATCH,            0x520
    .equ GPIO_PIN_CNF,          0x700

    .equ NRF_POWER_BASE,        0x40000000
    .equ POWER_SYSTEMOFF,       0x500
    .equ NRF_RTC1_BASE_GP,      0x40011000
    .equ NRF_USBD_BASE_GP,      0x40027000
    .equ USBD_ENABLE_OFF,       0x500
    .equ USBD_USBPULLUP_OFF,    0x504

    .equ NRF_SPIM2_BASE,        0x40023000
    .equ SPIM_TASKS_START,      0x010
    .equ SPIM_TASKS_STOP,       0x014
    .equ SPIM_EVENTS_STOPPED,   0x104
    .equ SPIM_EVENTS_END,       0x118
    .equ SPIM_ENABLE,           0x500
    .equ SPIM_PSEL_SCK,         0x508
    .equ SPIM_PSEL_MOSI,        0x50C
    .equ SPIM_PSEL_MISO,        0x510
    .equ SPIM_FREQUENCY,        0x524
    .equ SPIM_RXD_PTR,          0x534
    .equ SPIM_RXD_MAXCNT,       0x538
    .equ SPIM_TXD_PTR,          0x544
    .equ SPIM_TXD_MAXCNT,       0x548
    .equ SPIM_CONFIG,           0x554
    .equ SPIM_ORC,              0x5C0
    .equ SPIM_FREQ_2M,          0x20000000

    .equ NRF_GPIOTE_BASE,       0x40006000
    .equ GPIOTE_EVENTS_PORT,    0x17C
    .equ GPIOTE_INTENSET,       0x304
    .equ NVIC_ISER0,            0xE000E100
    .equ NVIC_ICPR0,            0xE000E280
    .equ NVIC_IPR_GPIOTE,       0xE000E406  /* IRQ 6 priority byte (P6 = 0xC0, SoftDevice-safe) */
    .equ GPIOTE_IRQ_BIT,        (1 << 6)

    .include "board_desc_consts.inc"

    .weak g_nrf_sim_flash_ptr
    .weak board_power_quiesce

    .bss
    .align 2
spim_tx_bounce:
    .space 264
    .align 2
spim_rx_dummy:
    .space 264

    .data
    .align 2
    .global g_fem_lna_en
g_fem_lna_en:
    .word 1                         /* default 1 = LNA ON (matches cli_common.c & meshcore-dev) */

    .text

/* ----------------------------------------------------------------------------
 * Internal helper: resolve pin (r0) -> r1=port_base, r2=pin_idx (0..31)
 * Returns r1=0 if pin == 0xFF (unused).
 * ---------------------------------------------------------------------------- */
    .type _gpio_resolve, %function
    .thumb_func
_gpio_resolve:
    cmp     r0, #0xFF
    beq     1f
    cmp     r0, #32
    bhs     2f
    ldr     r1, =NRF_P0_BASE
    mov     r2, r0
    bx      lr
2:
    ldr     r1, =NRF_P1_BASE
    subs    r2, r0, #32
    bx      lr
1:
    movs    r1, #0
    movs    r2, #0
    bx      lr

/* void hal_gpio_write(u32 pin, u32 level) */
    .global hal_gpio_write
    .type hal_gpio_write, %function
    .thumb_func
hal_gpio_write:
    push    {r4, lr}
    mov     r4, r1
    bl      _gpio_resolve
    cmp     r1, #0
    beq     1f
    movs    r3, #1
    lsl     r3, r3, r2
    cmp     r4, #0
    ite     ne
    strne   r3, [r1, #GPIO_OUTSET]
    streq   r3, [r1, #GPIO_OUTCLR]
1:
    pop     {r4, pc}

/* void hal_gpio_cfg_out(u32 pin, u32 initial_level) */
    .global hal_gpio_cfg_out
    .type hal_gpio_cfg_out, %function
    .thumb_func
hal_gpio_cfg_out:
    push    {r4-r5, lr}
    mov     r4, r0
    mov     r5, r1
    bl      hal_gpio_write
    mov     r0, r4
    bl      _gpio_resolve
    cmp     r1, #0
    beq     1f
    /* PIN_CNF: DIR=Output(1), INPUT=Disconnect(1<<1) -> 0x03 */
    add     r1, r1, #GPIO_PIN_CNF
    movs    r3, #0x03
    str     r3, [r1, r2, lsl #2]
1:
    pop     {r4-r5, pc}

/* void hal_gpio_cfg_in(u32 pin, u32 pull)  (pull: 0=none, 1=down, 3=up) */
    .global hal_gpio_cfg_in
    .type hal_gpio_cfg_in, %function
    .thumb_func
hal_gpio_cfg_in:
    push    {r4, lr}
    mov     r4, r1
    bl      _gpio_resolve
    cmp     r1, #0
    beq     1f
    /* PIN_CNF: DIR=Input(0), INPUT=Connect(0), PULL=pull<<2 */
    add     r1, r1, #GPIO_PIN_CNF
    lsls    r3, r4, #2
    str     r3, [r1, r2, lsl #2]
1:
    pop     {r4, pc}

/* u32 hal_gpio_read(u32 pin) -> 0 or 1 */
    .global hal_gpio_read
    .type hal_gpio_read, %function
    .thumb_func
hal_gpio_read:
    push    {lr}
    bl      _gpio_resolve
    cmp     r1, #0
    beq     1f
    ldr     r0, [r1, #GPIO_IN]
    lsr     r0, r0, r2
    ands    r0, r0, #1
    pop     {pc}
1:
    movs    r0, #0
    pop     {pc}

/* void hal_led_set(u32 on) */
    .global hal_led_set
    .type hal_led_set, %function
    .thumb_func
hal_led_set:
    push    {r4, lr}
    ldr     r4, =g_board_desc
    ldr     r2, [r4, #BDESC_HW_CAPS]
    ubfx    r2, r2, #11, #1         /* bit 11 = HW_CAP_LED_ACT_LOW */
    eor     r1, r0, r2
    ands    r1, r1, #1
    ldrb    r0, [r4, #BDESC_LED_PIN]
    bl      hal_gpio_write
    pop     {r4, pc}

/* u32 hal_btn_read(void) -> 1 if active-LOW button pressed, 0 otherwise */
    .section .text.hal_btn_read, "ax", %progbits
    .global hal_btn_read
    .type hal_btn_read, %function
    .thumb_func
hal_btn_read:
    push    {lr}
    ldr     r0, =g_board_desc
    ldrb    r0, [r0, #BDESC_BTN_PIN]
    cmp     r0, #0xFF
    beq     1f
    bl      hal_gpio_read
    eor     r0, r0, #1
    ands    r0, r0, #1
    pop     {pc}
1:  movs    r0, #0
    pop     {pc}
    .size hal_btn_read, . - hal_btn_read
    .text


/* ----------------------------------------------------------------------------
 * void hal_radio_gpio_spi_init()
 * Initializes SX1262 GPIO control pins + SPIM2 EasyDMA master (2 MHz Mode 0).
 * ---------------------------------------------------------------------------- */
    .global hal_radio_gpio_spi_init
    .type hal_radio_gpio_spi_init, %function
    .thumb_func
hal_radio_gpio_spi_init:
    push    {r4-r5, lr}
    ldr     r4, =g_board_desc

    /* NSS high, RST high, BUSY input nopull, DIO1 input pulldown */
    ldrb    r0, [r4, #BDESC_RADIO_NSS];  movs r1, #1; bl hal_gpio_cfg_out
    ldrb    r0, [r4, #BDESC_RADIO_RST];  movs r1, #1; bl hal_gpio_cfg_out
    ldrb    r0, [r4, #BDESC_RADIO_BUSY]; movs r1, #0; bl hal_gpio_cfg_in
    ldrb    r0, [r4, #BDESC_RADIO_DIO_IRQ]; movs r1, #1; bl hal_gpio_cfg_in
    ldrb    r0, [r4, #BDESC_RADIO_SCK];  movs r1, #0; bl hal_gpio_cfg_out
    ldrb    r0, [r4, #BDESC_RADIO_MOSI]; movs r1, #0; bl hal_gpio_cfg_out
    ldrb    r0, [r4, #BDESC_RADIO_MISO]; movs r1, #0; bl hal_gpio_cfg_in

    /* Configure SPIM2 */
    ldr     r5, =NRF_SPIM2_BASE
    movs    r0, #0
    str     r0, [r5, #SPIM_ENABLE]

    ldrb    r0, [r4, #BDESC_RADIO_SCK];  str r0, [r5, #SPIM_PSEL_SCK]
    ldrb    r0, [r4, #BDESC_RADIO_MOSI]; str r0, [r5, #SPIM_PSEL_MOSI]
    ldrb    r0, [r4, #BDESC_RADIO_MISO]; str r0, [r5, #SPIM_PSEL_MISO]

    ldr     r0, =SPIM_FREQ_2M
    str     r0, [r5, #SPIM_FREQUENCY]
    movs    r0, #0                  /* SPI Mode 0, MSB first */
    str     r0, [r5, #SPIM_CONFIG]
    str     r0, [r5, #SPIM_ORC]

    /* Leave SPIM2 disabled between transfers so EasyDMA / HFINT draws 0 uA in sleep */
    movs    r0, #0
    str     r0, [r5, #SPIM_ENABLE]

    /* Enable zero-power GPIOTE PORT wake on SX1262 DIO1 rising edge (instant WFE wake on RX_DONE) */
    ldrb    r0, [r4, #BDESC_RADIO_DIO_IRQ]
    bl      _gpio_resolve
    cmp     r1, #0
    beq     1f
    add     r1, r1, #GPIO_PIN_CNF
    ldr     r3, [r1, r2, lsl #2]
    orr     r3, r3, #(2 << 16)      /* SENSE = High (2) */
    str     r3, [r1, r2, lsl #2]
    ldr     r5, =NRF_GPIOTE_BASE
    movs    r0, #0
    str     r0, [r5, #GPIOTE_EVENTS_PORT]
    mov     r0, #(1 << 31)          /* PORT interrupt */
    str     r0, [r5, #GPIOTE_INTENSET]
    ldr     r1, =NVIC_IPR_GPIOTE
    movs    r0, #0xC0               /* Priority 6 (SoftDevice S140 safe) */
    strb    r0, [r1]
    movs    r0, #GPIOTE_IRQ_BIT
    ldr     r1, =NVIC_ICPR0
    str     r0, [r1]
    ldr     r1, =NVIC_ISER0
    str     r0, [r1]
1:
    pop     {r4-r5, pc}
    .size hal_radio_gpio_spi_init, . - hal_radio_gpio_spi_init

/* ----------------------------------------------------------------------------
 * void hal_btn_wake_arm(u32 enable)
 * Arms/disarms GPIOTE PORT SENSE=Low (3 << 16) on g_board_desc[BDESC_BTN_PIN]
 * ONLY while the button currently reads HIGH (prevents PORT IRQ storm if held).
 * ---------------------------------------------------------------------------- */
    .global hal_btn_wake_arm
    .type hal_btn_wake_arm, %function
    .thumb_func
hal_btn_wake_arm:
    push    {r4, lr}
    mov     r4, r0                  /* enable */
    ldr     r0, =g_board_desc
    ldrb    r0, [r0, #BDESC_BTN_PIN]
    bl      _gpio_resolve
    cmp     r1, #0
    beq     2f
    add     r0, r1, #GPIO_PIN_CNF
    ldr     r3, [r0, r2, lsl #2]
    bic     r3, r3, #(3 << 16)      /* clear SENSE bits */
    cmp     r4, #0
    beq     1f
    ldr     r12, [r1, #GPIO_IN]
    lsr     r12, r12, r2
    tst     r12, #1                 /* only arm SENSE=Low while pin reads HIGH */
    it      ne
    orrne   r3, r3, #(3 << 16)
1:  str     r3, [r0, r2, lsl #2]
    ldr     r1, =NRF_GPIOTE_BASE
    movs    r0, #0
    str     r0, [r1, #GPIOTE_EVENTS_PORT]
    dsb
2:  pop     {r4, pc}
    .size hal_btn_wake_arm, . - hal_btn_wake_arm

/* ----------------------------------------------------------------------------
 * void hal_power_off(void)
 * Cuts all board peripheral rails, disarms DIO1 SENSE, waits for BTN release,
 * arms BTN SENSE=Low wake, and enters nRF52840 System OFF (~0.5 uA).
 * No-op under QEMU simulation (g_nrf_sim_flash_ptr != 0).
 * Register map: r4=g_board_desc, r5=btn_pin, r6=loop_cnt
 * ---------------------------------------------------------------------------- */
    .section .text.hal_power_off, "ax", %progbits
    .global hal_power_off
    .type hal_power_off, %function
    .thumb_func
hal_power_off:
    push    {r4-r6, lr}
    ldr     r0, =g_nrf_sim_flash_ptr
    cmp     r0, #0
    beq     1f
    ldr     r0, [r0]
    cmp     r0, #0
    bne     .Lpwr_ret
1:
    ldr     r4, =g_board_desc

    /* 1. Disable SPIM2 and clear DIO1 SENSE so radio cannot wake System OFF */
    ldr     r0, =NRF_SPIM2_BASE
    movs    r1, #0
    str     r1, [r0, #SPIM_ENABLE]
    ldrb    r0, [r4, #BDESC_RADIO_DIO_IRQ]
    bl      _gpio_resolve
    cmp     r1, #0
    beq     2f
    add     r0, r1, #GPIO_PIN_CNF
    movs    r3, #2                  /* INPUT=Disconnect, SENSE=Disabled */
    str     r3, [r0, r2, lsl #2]
2:
    /* 2. Turn off LEDs and all board peripheral power rails */
    movs    r0, #0
    bl      hal_led_set
    ldrb    r0, [r4, #BDESC_RADIO_RXEN]; movs r1, #0; bl hal_gpio_write
    ldrb    r0, [r4, #BDESC_FEM_CSD];    movs r1, #0; bl hal_gpio_write
    ldrb    r0, [r4, #BDESC_FEM_CTX];    movs r1, #0; bl hal_gpio_write
    ldrb    r0, [r4, #BDESC_FEM_PWR];    movs r1, #0; bl hal_gpio_write
    ldrb    r0, [r4, #BDESC_TCXO_PWR];   movs r1, #0; bl hal_gpio_write
    ldrb    r0, [r4, #BDESC_RADIO_PWR];  movs r1, #0; bl hal_gpio_write
    ldrb    r0, [r4, #BDESC_VEXT_PIN];   movs r1, #0; bl hal_gpio_write
    ldrb    r0, [r4, #BDESC_BATT_EN_PIN];    movs r1, #0; bl hal_gpio_write

    /* Optional board-specific extra pin quiesce hook (e.g. T-Echo RGB/GPS/frontlight) */
    ldr     r0, =board_power_quiesce
    cmp     r0, #0
    beq     3f
    blx     r0
3:
    /* 3. Wait until user releases BTN (HIGH), bounded to 5s, + 80ms debounce */
    ldrb    r5, [r4, #BDESC_BTN_PIN]
    cmp     r5, #0xFF
    beq     5f
    movw    r6, #500
4:  bl      hal_wdt_feed
    mov     r0, r5
    bl      hal_gpio_read
    cmp     r0, #0
    bne     41f
    movs    r0, #10
    bl      hal_delay_ms
    subs    r6, r6, #1
    bne     4b
41: movs    r0, #80
    bl      hal_delay_ms
    bl      hal_wdt_feed
5:
    /* 4. Stop RTC1 and drop USB pull-up before System OFF */
    ldr     r0, =NRF_RTC1_BASE_GP
    movs    r1, #1
    str     r1, [r0, #0x004]        /* TASKS_STOP */
    ldr     r0, =NRF_USBD_BASE_GP
    movs    r1, #0
    str     r1, [r0, #USBD_USBPULLUP_OFF]
    str     r1, [r0, #USBD_ENABLE_OFF]

    /* 5. Clear GPIO LATCH & GPIOTE EVENTS_PORT, then arm BTN SENSE=Low */
    ldr     r0, =NRF_P0_BASE
    mvn     r1, #0
    str     r1, [r0, #GPIO_LATCH]
    ldr     r0, =NRF_P1_BASE
    str     r1, [r0, #GPIO_LATCH]

    mov     r0, r5
    bl      _gpio_resolve
    cmp     r1, #0
    beq     6f
    add     r0, r1, #GPIO_PIN_CNF
    ldr     r3, =0x0003000C         /* DIR=In, INPUT=Connect, PULL=Pullup, SENSE=Low */
    str     r3, [r0, r2, lsl #2]
6:  ldr     r0, =NRF_GPIOTE_BASE
    movs    r1, #0
    str     r1, [r0, #GPIOTE_EVENTS_PORT]
    dsb

    /* 6. Enter nRF52840 System OFF (wakes via hardware reset on BTN press) */
    ldr     r0, =NRF_POWER_BASE
    movs    r1, #1
    str     r1, [r0, #POWER_SYSTEMOFF]
    dsb

    /* Fallback loop for SWD Emulated System OFF: reboot on next BTN press */
7:  wfe
    cmp     r5, #0xFF
    beq     7b
    mov     r0, r5
    bl      hal_gpio_read
    cmp     r0, #0
    bne     7b
    bl      hal_reboot
    b       7b

.Lpwr_ret:
    pop     {r4-r6, pc}
    .ltorg
    .size hal_power_off, . - hal_power_off

/* ----------------------------------------------------------------------------
 * u32 hal_deep_sleep_sec(u32 secs)
 * Cuts all board peripheral rails, drops USBD, resets SAADC EMA, and sleeps
 * in ultra-low-power System ON WFE (~2 uA, RTC1 running + WDT fed every 2s)
 * for up to `secs` seconds. Wakes immediately on BTN press or USB VBUS.
 * Returns: 0 = timer expired, 1 = BTN pressed, 2 = USB VBUS detected (or QEMU).
 * Register map: r4=g_board_desc, r5=btn_pin, r6=start_ms, r7=target_ms
 * ---------------------------------------------------------------------------- */
    .section .text.hal_deep_sleep_sec, "ax", %progbits
    .global hal_deep_sleep_sec
    .type hal_deep_sleep_sec, %function
    .thumb_func
hal_deep_sleep_sec:
    push    {r4-r8, lr}
    mov     r7, r0                  /* secs */
    ldr     r0, =g_nrf_sim_flash_ptr
    cmp     r0, #0
    beq     1f
    ldr     r0, [r0]
    cmp     r0, #0
    bne     .Lds_wake_usb
1:
    cmp     r7, #0
    it      eq
    moveq   r7, #1
    movw    r1, #21600
    cmp     r7, r1
    it      hi
    movhi   r7, r1
    movw    r1, #1000
    mul     r7, r7, r1              /* target_ms */

    ldr     r4, =g_board_desc

    /* 1. Disable SPIM2 and clear DIO1 SENSE */
    ldr     r0, =NRF_SPIM2_BASE
    movs    r1, #0
    str     r1, [r0, #SPIM_ENABLE]
    ldrb    r0, [r4, #BDESC_RADIO_DIO_IRQ]
    bl      _gpio_resolve
    cmp     r1, #0
    beq     2f
    add     r0, r1, #GPIO_PIN_CNF
    movs    r3, #2                  /* INPUT=Disconnect, SENSE=Disabled */
    str     r3, [r0, r2, lsl #2]
2:
    /* 2. Cut LEDs and all peripheral power rails */
    movs    r0, #0
    bl      hal_led_set
    ldrb    r0, [r4, #BDESC_RADIO_RXEN]; movs r1, #0; bl hal_gpio_write
    ldrb    r0, [r4, #BDESC_FEM_CSD];    movs r1, #0; bl hal_gpio_write
    ldrb    r0, [r4, #BDESC_FEM_CTX];    movs r1, #0; bl hal_gpio_write
    ldrb    r0, [r4, #BDESC_FEM_PWR];    movs r1, #0; bl hal_gpio_write
    ldrb    r0, [r4, #BDESC_TCXO_PWR];   movs r1, #0; bl hal_gpio_write
    ldrb    r0, [r4, #BDESC_RADIO_PWR];  movs r1, #0; bl hal_gpio_write
    ldrb    r0, [r4, #BDESC_VEXT_PIN];   movs r1, #0; bl hal_gpio_write
    ldrb    r0, [r4, #BDESC_BATT_EN_PIN];    movs r1, #0; bl hal_gpio_write

    ldr     r0, =board_power_quiesce
    cmp     r0, #0
    beq     3f
    blx     r0
3:
    /* 3. Drop USBD pull-up & disable USBD */
    ldr     r0, =NRF_USBD_BASE_GP
    movs    r1, #0
    str     r1, [r0, #USBD_USBPULLUP_OFF]
    str     r1, [r0, #USBD_ENABLE_OFF]

    /* 4. Reset battery EMA so wake check measures fresh voltage */
    bl      hal_batt_ema_reset

    /* 5. Wait for BTN release (bounded 5s + 80ms) and arm SENSE=Low */
    ldrb    r5, [r4, #BDESC_BTN_PIN]
    cmp     r5, #0xFF
    beq     5f
    movw    r8, #500
4:  bl      hal_wdt_feed
    mov     r0, r5
    bl      hal_gpio_read
    cmp     r0, #0
    bne     41f
    movs    r0, #10
    bl      hal_delay_ms
    subs    r8, r8, #1
    bne     4b
41: movs    r0, #80
    bl      hal_delay_ms
    bl      hal_wdt_feed

    mov     r0, r5
    bl      _gpio_resolve
    cmp     r1, #0
    beq     5f
    add     r0, r1, #GPIO_PIN_CNF
    ldr     r3, =0x0003000C         /* DIR=In, INPUT=Connect, PULL=Pullup, SENSE=Low */
    str     r3, [r0, r2, lsl #2]
5:
    bl      hal_millis
    mov     r6, r0                  /* start_ms */

    /* 6. System ON WFE timed sleep loop (~2 uA, feeds WDT every <=2s) */
.Lds_loop:
    bl      sd_usbregstatus_get
    tst     r0, #1
    bne     .Lds_wake_usb

    cmp     r5, #0xFF
    beq     6f
    mov     r0, r5
    bl      hal_gpio_read
    cmp     r0, #0
    beq     .Lds_wake_btn
6:
    bl      hal_millis
    subs    r0, r0, r6              /* elapsed_ms */
    cmp     r0, r7
    bhs     .Lds_wake_timer
    subs    r0, r7, r0              /* remaining_ms */
    movw    r1, #2000
    cmp     r0, r1
    it      hi
    movhi   r0, r1
    bl      hal_sleep_wfe_ms
    b       .Lds_loop

.Lds_wake_timer:
    movs    r0, #0
    pop     {r4-r8, pc}

.Lds_wake_btn:
    /* Wait for BTN release before rebooting */
    movw    r8, #500
7:  bl      hal_wdt_feed
    mov     r0, r5
    bl      hal_gpio_read
    cmp     r0, #0
    bne     71f
    movs    r0, #10
    bl      hal_delay_ms
    subs    r8, r8, #1
    bne     7b
71: movs    r0, #50
    bl      hal_delay_ms
    movs    r0, #1
    pop     {r4-r8, pc}

.Lds_wake_usb:
    movs    r0, #2
    pop     {r4-r8, pc}
    .ltorg
    .size hal_deep_sleep_sec, . - hal_deep_sleep_sec

    .text


/* ----------------------------------------------------------------------------
 * GPIOTE_IRQHandler: clears EVENTS_PORT latch so DIO1 rising edge wakes WFE
 * immediately without waiting for the 10ms RTC1 tick.
 * ---------------------------------------------------------------------------- */
    .global GPIOTE_IRQHandler
    .type GPIOTE_IRQHandler, %function
    .thumb_func
GPIOTE_IRQHandler:
    ldr     r0, =NRF_GPIOTE_BASE
    movs    r1, #0
    str     r1, [r0, #GPIOTE_EVENTS_PORT]
    ldr     r1, [r0, #GPIOTE_EVENTS_PORT]
    dsb
    bx      lr
    .size GPIOTE_IRQHandler, . - GPIOTE_IRQHandler


/* ----------------------------------------------------------------------------
 * u32 hal_spi_xfer(const u8 *tx, u8 *rx, u32 len) -> 0=ok, 1=timeout/SPI error
 * Blocking NSS-framed EasyDMA SPI transaction on SPIM2.
 * Phase 2 #46/#53: flush/stop SPI bus and DSB BEFORE deasserting NSS high even on error.
 * ---------------------------------------------------------------------------- */
    .global hal_spi_xfer
    .type hal_spi_xfer, %function
    .thumb_func
hal_spi_xfer:
    push    {r4-r9, lr}
    mov     r4, r0                  /* tx */
    mov     r5, r1                  /* rx */
    mov     r6, r2                  /* len */
    movs    r9, #0                  /* status = 0 (ok) */
    cmp     r6, #0
    beq     .Lspi_done

    /* Ensure TX buffer is in RAM (EasyDMA requires >= 0x20000000) */
    cmp     r4, #0
    beq     .Lspi_tx_ok
    ldr     r0, =0x20000000
    cmp     r4, r0
    bhs     .Lspi_tx_ok
    /* Bounce from Flash to RAM */
    ldr     r7, =spim_tx_bounce
    movs    r0, #0
1:
    ldrb    r1, [r4, r0]
    strb    r1, [r7, r0]
    adds    r0, r0, #1
    cmp     r0, r6
    blo     1b
    mov     r4, r7
.Lspi_tx_ok:
    cmp     r5, #0
    it      eq
    ldreq   r5, =spim_rx_dummy

    /* Assert NSS low */
    ldr     r8, =g_board_desc
    ldrb    r0, [r8, #BDESC_RADIO_NSS]
    movs    r1, #0
    bl      hal_gpio_write

    /* Trigger SPIM2 EasyDMA (enable only for transaction, stop+disable after to avoid ~500 uA sleep leak) */
    ldr     r7, =NRF_SPIM2_BASE
    movs    r0, #7
    str     r0, [r7, #SPIM_ENABLE]
    str     r4, [r7, #SPIM_TXD_PTR]
    cmp     r4, #0
    ite     ne
    strne   r6, [r7, #SPIM_TXD_MAXCNT]
    streq   r4, [r7, #SPIM_TXD_MAXCNT]

    str     r5, [r7, #SPIM_RXD_PTR]
    str     r6, [r7, #SPIM_RXD_MAXCNT]

    movs    r0, #0
    str     r0, [r7, #SPIM_EVENTS_END]
    str     r0, [r7, #SPIM_EVENTS_STOPPED]
    movs    r0, #1
    str     r0, [r7, #SPIM_TASKS_START]

    ldr     r1, =200000
2:
    ldr     r0, [r7, #SPIM_EVENTS_END]
    cmp     r0, #0
    bne     21f
    subs    r1, r1, #1
    bne     2b
    movs    r9, #1
21:
    /* Always stop & disable SPIM2 after every transfer (nRF52840 EasyDMA sleep power fix) */
    movs    r0, #1
    str     r0, [r7, #SPIM_TASKS_STOP]
    ldr     r1, =10000
22:
    ldr     r0, [r7, #SPIM_EVENTS_STOPPED]
    cmp     r0, #0
    bne     3f
    subs    r1, r1, #1
    bne     22b
3:
    movs    r0, #0
    str     r0, [r7, #SPIM_ENABLE]
    /* Flush bus writes before NSS deassert (#46/#53) */
    dsb
    ldrb    r0, [r8, #BDESC_RADIO_NSS]
    movs    r1, #1
    bl      hal_gpio_write
    /* Guarantee SX1262 t_NSS_BUSY (<= 600 ns) before next hal_radio_busy() poll */
    dsb
    movs    r1, #48                 /* 48 * 3 cycles = 144 cycles ~= 2.25 us @ 64 MHz */
4:
    subs    r1, r1, #1
    bne     4b

.Lspi_done:
    mov     r0, r9
    pop     {r4-r9, pc}
    .size hal_spi_xfer, . - hal_spi_xfer


/* ----------------------------------------------------------------------------
 * Radio pin callbacks required by sx1262.S
 * ---------------------------------------------------------------------------- */
    .global hal_radio_reset
    .type hal_radio_reset, %function
    .thumb_func
hal_radio_reset:
    mov     r1, r0
    ldr     r2, =g_board_desc
    ldrb    r0, [r2, #BDESC_RADIO_RST]
    b       hal_gpio_write

    .global hal_radio_busy
    .type hal_radio_busy, %function
    .thumb_func
hal_radio_busy:
    ldr     r1, =g_board_desc
    ldrb    r0, [r1, #BDESC_RADIO_BUSY]
    b       hal_gpio_read

    .global hal_radio_irq
    .type hal_radio_irq, %function
    .thumb_func
hal_radio_irq:
    ldr     r1, =g_board_desc
    ldrb    r0, [r1, #BDESC_RADIO_DIO_IRQ]
    b       hal_gpio_read

/* void hal_radio_fem_mode(u32 mode): 0=off, 1=rx, 2=tx */
    .global hal_radio_fem_mode
    .type hal_radio_fem_mode, %function
    .thumb_func
hal_radio_fem_mode:
    push    {r4-r5, lr}
    mov     r4, r0                  /* mode */
    ldr     r5, =g_board_desc

    cmp     r4, #2
    beq     .Lfem_tx
    cmp     r4, #1
    beq     .Lfem_rx

    /* Mode 0: off -> rxen=0, fem_csd=0, fem_ctx=0 */
    ldrb    r0, [r5, #BDESC_RADIO_RXEN]; movs r1, #0; bl hal_gpio_write
    ldrb    r0, [r5, #BDESC_FEM_CSD];    movs r1, #0; bl hal_gpio_write
    ldrb    r0, [r5, #BDESC_FEM_CTX];    movs r1, #0; bl hal_gpio_write
    pop     {r4-r5, pc}

.Lfem_rx:
    /* Mode 1: RX -> rxen=1 (ProMicro), fem_csd=1, fem_ctx=(g_fem_lna_en ? 0 : 1) on KCT8103L */
    ldrb    r0, [r5, #BDESC_RADIO_RXEN]; movs r1, #1; bl hal_gpio_write
    ldrb    r0, [r5, #BDESC_FEM_CSD];    movs r1, #1; bl hal_gpio_write
    ldr     r1, =g_fem_lna_en
    ldr     r1, [r1]
    eor     r1, r1, #1
    ands    r1, r1, #1
    ldrb    r0, [r5, #BDESC_FEM_CTX];    bl hal_gpio_write
    pop     {r4-r5, pc}

.Lfem_tx:
    /* Mode 2: TX -> rxen=0 (ProMicro), fem_csd=1, fem_ctx=1 (T096 KCT8103L TX PA) */
    ldrb    r0, [r5, #BDESC_RADIO_RXEN]; movs r1, #0; bl hal_gpio_write
    ldrb    r0, [r5, #BDESC_FEM_CSD];    movs r1, #1; bl hal_gpio_write
    ldrb    r0, [r5, #BDESC_FEM_CTX];    movs r1, #1; bl hal_gpio_write
    pop     {r4-r5, pc}
    .size hal_radio_fem_mode, . - hal_radio_fem_mode
