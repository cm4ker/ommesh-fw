/* ============================================================================
 * MeshCore Pure ARM Thumb-2 — nRF52840 Hardware GNSS UART0 HAL
 *
 * Drives onboard/external NMEA GNSS receiver on UART0 (0x40002000) @ 9600 8N1
 * in legacy 6-byte FIFO mode (zero EasyDMA idle current; clean STOP+RXTO off):
 *   - Heltec T114:   RX=P1.05 (37), TX=P1.07 (39), EN=P0.21 (21, act HIGH),
 *                    RST=P1.06 (38, act LOW)
 *   - LilyGO T-Echo: RX=P1.09 (41), TX=P1.08 (40), EN=P1.02 (34, act HIGH),
 *                    RST=P1.05 (37, act LOW)
 *   - Other nRF52840 boards / QEMU: safe no-op / -1
 *
 * Exports (weakly declared in src/include/mc_hal.h & clock_rtc.S):
 *   void hal_gps_init(void)
 *   void hal_gps_set_power(u32 on)
 *   i32  hal_gps_read_byte(void)
 *   void hal_gps_write(const u8 *buf, u32 len)
 *   UARTE0_UART0_IRQHandler (IRQ 2 @ P6 = 0xC0, SoftDevice-safe)
 *   gps_rx_head / gps_rx_tail (256B RX ring for race-free WFE wake)
 * ============================================================================ */
    .syntax unified
    .thumb
    .include "meshcore_consts.inc"
    .include "board_desc_consts.inc"

    .equ NRF_UART0_BASE,        0x40002000
    .equ UART_TASKS_STARTRX,    0x000
    .equ UART_TASKS_STOPRX,     0x004
    .equ UART_TASKS_STARTTX,    0x008
    .equ UART_TASKS_STOPTX,     0x00C
    .equ UART_EVENTS_RXDRDY,    0x108
    .equ UART_EVENTS_TXDRDY,    0x11C
    .equ UART_EVENTS_ERROR,     0x124
    .equ UART_EVENTS_RXTO,      0x144
    .equ UART_INTENSET,         0x304
    .equ UART_INTENCLR,         0x308
    .equ UART_ERRORSRC,         0x480
    .equ UART_ENABLE,           0x500
    .equ UART_PSEL_RTS,         0x508
    .equ UART_PSEL_TXD,         0x50C
    .equ UART_PSEL_CTS,         0x510
    .equ UART_PSEL_RXD,         0x514
    .equ UART_RXD,              0x518
    .equ UART_TXD,              0x51C
    .equ UART_BAUDRATE,         0x524
    .equ UART_CONFIG,           0x56C

    .equ UART_ENABLE_OFF,       0
    .equ UART_ENABLE_UART,      4
    .equ UART_BAUD_9600,        0x00275000
    .equ UART_INTEN_RXDRDY,     (1 << 2)

    .equ NRF_P0_BASE,           0x50000000
    .equ NRF_P1_BASE,           0x50000300
    .equ GPIO_PIN_CNF,          0x700

    .equ NVIC_ISER0,            0xE000E100
    .equ NVIC_ICER0,            0xE000E180
    .equ NVIC_ICPR0,            0xE000E280
    .equ NVIC_IPR_UART0,        0xE000E402  /* IRQ 2 priority byte (P6 = 0xC0) */
    .equ UART0_IRQ_BIT,         (1 << 2)

    .equ GPS_RING_SIZE,         256
    .equ GPS_RING_MASK,         255

    .weak g_board_desc
    .weak g_nrf_sim_flash_ptr

/* State (8 bytes):
 *   +0 rx_pin   (0xFF = unsupported)
 *   +1 tx_pin
 *   +2 en_pin   (0xFF = none)
 *   +3 rst_pin  (0xFF = none)
 *   +4 powered  (0/1)
 *   +5 wake_pin (0xFF = none; T114 L76K STANDBY/WAKEUP = P1.02)
 *   +6..7 pad */
    .section .bss.gps_uarte, "aw", %nobits
    .balign 4
    .global gps_rx_head
    .global gps_rx_tail
g_nrf_gps_cfg:
    .space 8
gps_rx_head:
    .word 0
gps_rx_tail:
    .word 0
gps_rx_ring:
    .space GPS_RING_SIZE

/* Internal helper: _gps_pin_disconnect(u32 pin=r0) -> DIR=In, INPUT=Disconnect, PULL=None */
    .section .text._gps_pin_disconnect, "ax", %progbits
    .balign 4
    .type _gps_pin_disconnect, %function
    .thumb_func
_gps_pin_disconnect:
    cmp     r0, #0xFF
    beq     2f
    cmp     r0, #32
    bhs     1f
    ldr     r1, =NRF_P0_BASE
    mov     r2, r0
    b       3f
1:
    ldr     r1, =NRF_P1_BASE
    subs    r2, r0, #32
3:
    add     r1, r1, #GPIO_PIN_CNF
    movs    r3, #2                  /* INPUT=Disconnect (0 uA, no back-power) */
    str     r3, [r1, r2, lsl #2]
2:
    bx      lr
    .size _gps_pin_disconnect, . - _gps_pin_disconnect
    .ltorg

/* Internal helper: _gps_uart_stop() — cleanly stops UART0 PHY (avoids ~900 uA leak) */
    .section .text._gps_uart_stop, "ax", %progbits
    .balign 4
    .type _gps_uart_stop, %function
    .thumb_func
_gps_uart_stop:
    push    {r4-r5, lr}
    ldr     r0, =NVIC_ICER0
    movs    r1, #UART0_IRQ_BIT
    str     r1, [r0]
    ldr     r0, =NVIC_ICPR0
    str     r1, [r0]

    ldr     r4, =NRF_UART0_BASE
    mvn     r0, #0
    str     r0, [r4, #UART_INTENCLR]
    ldr     r1, [r4, #UART_ENABLE]
    cmp     r1, #0
    beq     2f
    movs    r1, #0
    str     r1, [r4, #UART_EVENTS_RXTO]
    movs    r1, #1
    str     r1, [r4, #UART_TASKS_STOPRX]
    str     r1, [r4, #UART_TASKS_STOPTX]
    /* Bounded wait for EVENTS_RXTO so the UART0 RX transceiver powers down fully */
    ldr     r2, =20000
1:
    ldr     r1, [r4, #UART_EVENTS_RXTO]
    cmp     r1, #0
    bne     2f
    subs    r2, r2, #1
    bne     1b
2:
    movs    r1, #UART_ENABLE_OFF
    str     r1, [r4, #UART_ENABLE]
    str     r0, [r4, #UART_PSEL_TXD]
    str     r0, [r4, #UART_PSEL_RXD]
    str     r0, [r4, #UART_PSEL_CTS]
    str     r0, [r4, #UART_PSEL_RTS]
    dsb

    ldr     r5, =g_nrf_gps_cfg
    ldrb    r0, [r5, #0]
    bl      _gps_pin_disconnect
    ldrb    r0, [r5, #1]
    bl      _gps_pin_disconnect

    movs    r0, #0
    ldr     r1, =gps_rx_head; str r0, [r1]
    ldr     r1, =gps_rx_tail; str r0, [r1]
    pop     {r4-r5, pc}
    .size _gps_uart_stop, . - _gps_uart_stop
    .ltorg

/* ----------------------------------------------------------------------------
 * UARTE0_UART0_IRQHandler (IRQ 2) — drains UART0 RX FIFO into 256B ring buffer
 * ---------------------------------------------------------------------------- */
    .section .text.UARTE0_UART0_IRQHandler, "ax", %progbits
    .balign 4
    .global UARTE0_UART0_IRQHandler
    .type UARTE0_UART0_IRQHandler, %function
    .thumb_func
UARTE0_UART0_IRQHandler:
    push    {r4-r6, lr}
    ldr     r0, =NRF_UART0_BASE
    /* Clear any framing/overrun errors during GNSS power-up */
    ldr     r1, [r0, #UART_EVENTS_ERROR]
    cmp     r1, #0
    beq     1f
    movs    r2, #0
    str     r2, [r0, #UART_EVENTS_ERROR]
    ldr     r2, [r0, #UART_ERRORSRC]
    str     r2, [r0, #UART_ERRORSRC]
1:
    ldr     r4, =gps_rx_head
    ldr     r5, =gps_rx_tail
    ldr     r6, =gps_rx_ring
2:
    ldr     r1, [r0, #UART_EVENTS_RXDRDY]
    cmp     r1, #0
    beq     3f
    movs    r1, #0
    str     r1, [r0, #UART_EVENTS_RXDRDY]
    ldr     r1, [r0, #UART_RXD]
    ldr     r2, [r4]                /* head */
    adds    r3, r2, #1
    and     r3, r3, #GPS_RING_MASK
    ldr     r12, [r5]               /* tail */
    cmp     r3, r12
    beq     2b                      /* ring full: drop byte */
    strb    r1, [r6, r2]
    str     r3, [r4]
    b       2b
3:
    dsb
    pop     {r4-r6, pc}
    .size UARTE0_UART0_IRQHandler, . - UARTE0_UART0_IRQHandler
    .ltorg

/* ----------------------------------------------------------------------------
 * void hal_gps_init(void)
 * Detects board GNSS wiring and ensures GNSS + UART0 start completely OFF.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_gps_init, "ax", %progbits
    .balign 4
    .global hal_gps_init
    .type hal_gps_init, %function
    .thumb_func
hal_gps_init:
    push    {r4-r5, lr}
    ldr     r4, =g_nrf_gps_cfg
    movs    r0, #0xFF
    strb    r0, [r4, #0]            /* rx_pin = none */
    strb    r0, [r4, #1]            /* tx_pin = none */
    strb    r0, [r4, #2]            /* en_pin = none */
    strb    r0, [r4, #3]            /* rst_pin = none */
    strb    r0, [r4, #5]            /* wake_pin = none */
    movs    r0, #0
    strb    r0, [r4, #4]            /* powered = 0 */

    /* Skip hardware registers under QEMU simulation */
    ldr     r0, =g_nrf_sim_flash_ptr
    cmp     r0, #0
    beq     1f
    ldr     r0, [r0]
    cmp     r0, #0
    bne     .Lgi_done
1:
    ldr     r5, =g_board_desc
    cmp     r5, #0
    beq     .Lgi_done
    ldrb    r0, [r5, #BDESC_BOARD_ID]
    cmp     r0, #BOARD_T114
    beq     .Lgi_t114
    cmp     r0, #BOARD_TECHO
    beq     .Lgi_techo
    b       .Lgi_done

.Lgi_t114:
    /* Heltec T114: RX=P1.05(37), TX=P1.07(39), EN=P0.21(21), RST=P1.06(38), WAKE=P1.02(34) */
    movs    r0, #(32 + 5); strb r0, [r4, #0]
    movs    r0, #(32 + 7); strb r0, [r4, #1]
    movs    r0, #21;       strb r0, [r4, #2]
    movs    r0, #(32 + 6); strb r0, [r4, #3]
    movs    r0, #(32 + 2); strb r0, [r4, #5]
    b       .Lgi_quiesce

.Lgi_techo:
    /* LilyGO T-Echo: RX=P1.09(41), TX=P1.08(40), EN=P1.02(34), RST=P1.05(37) */
    movs    r0, #(32 + 9); strb r0, [r4, #0]
    movs    r0, #(32 + 8); strb r0, [r4, #1]
    movs    r0, #(32 + 2); strb r0, [r4, #2]
    movs    r0, #(32 + 5); strb r0, [r4, #3]

.Lgi_quiesce:
    bl      _gps_uart_stop
    ldrb    r0, [r4, #5]; movs r1, #0; bl hal_gpio_cfg_out /* WAKE/STANDBY low */
    ldrb    r0, [r4, #3]; movs r1, #0; bl hal_gpio_cfg_out /* RST low */
    ldrb    r0, [r4, #2]; movs r1, #0; bl hal_gpio_cfg_out /* EN off (low) */

.Lgi_done:
    pop     {r4-r5, pc}
    .size hal_gps_init, . - hal_gps_init
    .ltorg

/* ----------------------------------------------------------------------------
 * void hal_gps_set_power(u32 on)
 * Powers GNSS rail + reset + UART0 ON (on != 0) or completely OFF (on == 0).
 * ---------------------------------------------------------------------------- */
    .section .text.hal_gps_set_power, "ax", %progbits
    .balign 4
    .global hal_gps_set_power
    .type hal_gps_set_power, %function
    .thumb_func
hal_gps_set_power:
    push    {r4-r5, lr}
    mov     r5, r0
    ldr     r4, =g_nrf_gps_cfg
    ldrb    r0, [r4, #0]
    cmp     r0, #0xFF
    beq     .Lgsp_done

    cmp     r5, #0
    beq     .Lgsp_off

    /* Power ON */
    ldrb    r0, [r4, #4]
    cmp     r0, #0
    bne     .Lgsp_done

    /* Drive EN high, WAKE/STANDBY high, hold RST low >100 ms (L76K spec), then release RST high */
    ldrb    r0, [r4, #3]; movs r1, #0; bl hal_gpio_cfg_out
    ldrb    r0, [r4, #2]; movs r1, #1; bl hal_gpio_cfg_out
    ldrb    r0, [r4, #5]; movs r1, #1; bl hal_gpio_cfg_out
    movs    r0, #120
    bl      hal_delay_ms
    ldrb    r0, [r4, #3]; movs r1, #1; bl hal_gpio_write

    /* Configure UART0 pins & 9600 8N1 RX */
    ldrb    r0, [r4, #1]; movs r1, #1; bl hal_gpio_cfg_out /* TX idle HIGH */
    ldrb    r0, [r4, #0]; movs r1, #3; bl hal_gpio_cfg_in  /* RX input pull-up */

    movs    r0, #0
    ldr     r1, =gps_rx_head; str r0, [r1]
    ldr     r1, =gps_rx_tail; str r0, [r1]

    ldr     r5, =NRF_UART0_BASE
    str     r0, [r5, #UART_ENABLE]
    ldrb    r1, [r4, #1]; str r1, [r5, #UART_PSEL_TXD]
    ldrb    r1, [r4, #0]; str r1, [r5, #UART_PSEL_RXD]
    mvn     r1, #0
    str     r1, [r5, #UART_PSEL_CTS]
    str     r1, [r5, #UART_PSEL_RTS]
    ldr     r1, =UART_BAUD_9600
    str     r1, [r5, #UART_BAUDRATE]
    str     r0, [r5, #UART_CONFIG]
    str     r0, [r5, #UART_EVENTS_RXDRDY]
    str     r0, [r5, #UART_EVENTS_TXDRDY]
    str     r0, [r5, #UART_EVENTS_ERROR]
    str     r0, [r5, #UART_EVENTS_RXTO]
    movs    r1, #0x0F
    str     r1, [r5, #UART_ERRORSRC]
    movs    r1, #UART_ENABLE_UART
    str     r1, [r5, #UART_ENABLE]
    movs    r1, #UART_INTEN_RXDRDY
    str     r1, [r5, #UART_INTENSET]

    /* Enable UART0 IRQ 2 @ priority P6 (0xC0, SoftDevice-safe) */
    ldr     r1, =NVIC_IPR_UART0
    movs    r2, #0xC0
    strb    r2, [r1]
    movs    r1, #UART0_IRQ_BIT
    ldr     r2, =NVIC_ICPR0; str r1, [r2]
    ldr     r2, =NVIC_ISER0; str r1, [r2]
    dsb

    movs    r1, #1
    str     r1, [r5, #UART_TASKS_STARTRX]
    strb    r1, [r4, #4]            /* powered = 1 */
    b       .Lgsp_done

.Lgsp_off:
    movs    r0, #0
    strb    r0, [r4, #4]            /* powered = 0 */
    bl      _gps_uart_stop
    ldrb    r0, [r4, #5]; movs r1, #0; bl hal_gpio_cfg_out /* WAKE/STANDBY low */
    ldrb    r0, [r4, #3]; movs r1, #0; bl hal_gpio_cfg_out /* RST low */
    ldrb    r0, [r4, #2]; movs r1, #0; bl hal_gpio_cfg_out /* EN off (low) */

.Lgsp_done:
    pop     {r4-r5, pc}
    .size hal_gps_set_power, . - hal_gps_set_power
    .ltorg

/* ----------------------------------------------------------------------------
 * i32 hal_gps_read_byte(void) -> 0..255 or -1 if empty
 * ---------------------------------------------------------------------------- */
    .section .text.hal_gps_read_byte, "ax", %progbits
    .balign 4
    .global hal_gps_read_byte
    .type hal_gps_read_byte, %function
    .thumb_func
hal_gps_read_byte:
    ldr     r1, =gps_rx_head
    ldr     r2, =gps_rx_tail
    ldr     r0, [r1]
    ldr     r3, [r2]
    cmp     r0, r3
    beq     1f
    ldr     r1, =gps_rx_ring
    ldrb    r0, [r1, r3]
    adds    r3, r3, #1
    and     r3, r3, #GPS_RING_MASK
    str     r3, [r2]
    bx      lr
1:
    mov     r0, #-1
    bx      lr
    .size hal_gps_read_byte, . - hal_gps_read_byte
    .ltorg

/* ----------------------------------------------------------------------------
 * void hal_gps_write(const u8 *buf, u32 len)
 * Blocking byte-wise TX on UART0 while GNSS is powered; stops TX immediately.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_gps_write, "ax", %progbits
    .balign 4
    .global hal_gps_write
    .type hal_gps_write, %function
    .thumb_func
hal_gps_write:
    push    {r4-r6, lr}
    cmp     r0, #0
    beq     .Lgw_done
    cmp     r1, #0
    beq     .Lgw_done
    ldr     r2, =g_nrf_gps_cfg
    ldrb    r2, [r2, #4]            /* powered? */
    cmp     r2, #0
    beq     .Lgw_done

    mov     r4, r0                  /* buf */
    mov     r5, r1                  /* rem */
    ldr     r6, =NRF_UART0_BASE
    movs    r0, #1
    str     r0, [r6, #UART_TASKS_STARTTX]
.Lgw_lp:
    movs    r0, #0
    str     r0, [r6, #UART_EVENTS_TXDRDY]
    ldrb    r0, [r4], #1
    str     r0, [r6, #UART_TXD]
    ldr     r2, =200000
1:
    ldr     r0, [r6, #UART_EVENTS_TXDRDY]
    cmp     r0, #0
    bne     2f
    subs    r2, r2, #1
    bne     1b
2:
    subs    r5, r5, #1
    bne     .Lgw_lp

    movs    r0, #1
    str     r0, [r6, #UART_TASKS_STOPTX]
.Lgw_done:
    pop     {r4-r6, pc}
    .size hal_gps_write, . - hal_gps_write
    .ltorg
