/* ============================================================================
 * MeshCore Pure Xtensa LX6 Assembly — Classic ESP32 Serial (UART0) & GNSS (UART2)
 *
 * UART0 (0x3FF40000, AHB FIFO 0x60000000): USB-UART bridge (CP2104 / CH9102)
 *   115200 8N1 from 80 MHz APB: 80,000,000 / 115200 = 694.444 -> int=694, frag=7
 * UART2 (0x3FF6E000, AHB FIFO 0x6002E000): Optional GNSS on BDESC_UART_RX/TX
 *   9600 8N1 from 80 MHz APB:   80,000,000 / 9600   = 8333.33 -> int=8333, frag=5
 *
 * Windowed ABI, dc232b + ESP32 LX6 compatible (ZERO muluh/mulsh/quou/remu/salt).
 * ============================================================================ */

#include "board_desc_consts.inc"

.equ DPORT_PERIP_CLK_EN_REG,    0x3FF000C0
.equ DPORT_PERIP_RST_EN_REG,    0x3FF000C4
.equ DPORT_UART2_BIT,           (1 << 23)

.equ UART0_BASE,                0x3FF40000
.equ UART0_FIFO_AHB,            0x60000000
.equ UART2_BASE,                0x3FF6E000
.equ UART2_FIFO_AHB,            0x6002E000

.equ UART_CLKDIV_OFF,           0x14
.equ UART_STATUS_OFF,           0x1C
.equ UART_CONF0_OFF,            0x20
.equ UART_CONF1_OFF,            0x24

/* 80 MHz APB -> 115200 baud: int=694, frag=7 */
.equ UART0_CLKDIV_115200,       ((7 << 20) | 694)
/* 80 MHz APB -> 9600 baud: int=8333, frag=5 */
.equ UART2_CLKDIV_9600,         ((5 << 20) | 8333)
/* CONF0: TICK_REF_ALWAYS_ON(27)=1 (APB) | STOP_BIT_NUM=1(5:4) | BIT_NUM=3(3:2) */
.equ UART_CONF0_8N1,            0x0800001C
.equ UART_CONF0_FIFO_RST,       0x0806001C

.equ GPIO_BASE,                 0x3FF44000
.equ GPIO_FUNC_IN_SEL_OFF,      0x0130
.equ GPIO_FUNC_OUT_SEL_OFF,     0x0530
.equ SIG_U2RXD_IN,              198
.equ SIG_U2TXD_OUT,             198

    .weak g_esp_sim_flash_ptr
    .weak esp32_ip5306_is_charging

    .bss
    .align 4
g_esp32_gps_ready:  .space 4

    .text

/* ----------------------------------------------------------------------------
 * void hal_serial_init(void)
 *   Drains ROM/bootloader UART0 TX FIFO and locks 115200 8N1 on 80 MHz APB.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_serial_init, "ax", @progbits
    .align 4
    .literal_position
    .global hal_serial_init
    .type hal_serial_init, @function
hal_serial_init:
    entry   sp, 16
    movi    a5, UART0_BASE
    movi    a9, 50000
.Ls0_drain:
    l32i    a8, a5, UART_STATUS_OFF
    extui   a8, a8, 16, 8           /* TXFIFO_CNT */
    beqz    a8, .Ls0_cfg
    addi    a9, a9, -1
    bnez    a9, .Ls0_drain
.Ls0_cfg:
    movi    a8, UART_CONF0_8N1
    s32i    a8, a5, UART_CONF0_OFF
    movi    a8, UART0_CLKDIV_115200
    s32i    a8, a5, UART_CLKDIV_OFF
    memw
    retw.n
    .size hal_serial_init, .-hal_serial_init


/* ----------------------------------------------------------------------------
 * void hal_serial_write(const u8 *buf, u32 len)
 * u32  hal_serial_try_write(const u8 *buf, u32 len) -> 0 (all queued)
 * ---------------------------------------------------------------------------- */
    .section .text.hal_serial_write, "ax", @progbits
    .align 4
    .literal_position
    .global hal_serial_try_write
    .type hal_serial_try_write, @function
hal_serial_try_write:
    entry   sp, 32
    mov     a10, a2
    mov     a11, a3
    call8   hal_serial_write
    movi    a2, 0
    retw.n
    .size hal_serial_try_write, .-hal_serial_try_write

    .align 4
    .literal_position
    .global hal_serial_write
    .type hal_serial_write, @function
hal_serial_write:
    entry   sp, 16
    beqz    a3, .Lsw_done
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Lsw_done
1:
    movi    a5, UART0_BASE
    movi    a6, UART0_FIFO_AHB
.Lsw_loop:
    movi    a9, 100000
.Lsw_wait:
    l32i    a8, a5, UART_STATUS_OFF
    extui   a8, a8, 16, 8           /* TXFIFO_CNT */
    movi    a10, 120
    bltu    a8, a10, .Lsw_put
    addi    a9, a9, -1
    bnez    a9, .Lsw_wait
    j       .Lsw_done
.Lsw_put:
    l8ui    a8, a2, 0
    s32i    a8, a6, 0
    addi    a2, a2, 1
    addi    a3, a3, -1
    bnez    a3, .Lsw_loop
.Lsw_done:
    retw.n
    .size hal_serial_write, .-hal_serial_write


/* ----------------------------------------------------------------------------
 * i32 hal_serial_read_byte(void) -> 0..255 or -1 if RX FIFO empty
 * ---------------------------------------------------------------------------- */
    .section .text.hal_serial_read_byte, "ax", @progbits
    .align 4
    .literal_position
    .global hal_serial_read_byte
    .type hal_serial_read_byte, @function
hal_serial_read_byte:
    entry   sp, 16
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Lsr_empty
1:
    movi    a5, UART0_BASE
    l32i    a8, a5, UART_STATUS_OFF
    extui   a8, a8, 0, 8            /* RXFIFO_CNT */
    beqz    a8, .Lsr_empty
    movi    a6, UART0_FIFO_AHB
    l32i    a2, a6, 0
    extui   a2, a2, 0, 8
    retw.n
.Lsr_empty:
    movi    a2, -1
    retw.n
    .size hal_serial_read_byte, .-hal_serial_read_byte


/* ----------------------------------------------------------------------------
 * void hal_serial_poll(void) / u32 hal_usb_host_active(void) / hal_is_ext_powered
 * ---------------------------------------------------------------------------- */
    .section .text.hal_serial_poll, "ax", @progbits
    .align 4
    .global hal_serial_poll
    .type hal_serial_poll, @function
hal_serial_poll:
    entry   sp, 16
    retw.n
    .size hal_serial_poll, .-hal_serial_poll

    .section .text.hal_usb_host_active, "ax", @progbits
    .align 4
    .global hal_usb_host_active
    .type hal_usb_host_active, @function
hal_usb_host_active:
    entry   sp, 16
    movi    a2, 0                   /* UART0 bridge has no native USB SOF detection */
    retw.n
    .size hal_usb_host_active, .-hal_usb_host_active

    .section .text.hal_is_ext_powered, "ax", @progbits
    .align 4
    .literal_position
    .global hal_is_ext_powered
    .type hal_is_ext_powered, @function
hal_is_ext_powered:
    entry   sp, 32
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Lext_zero
1:
    movi    a8, esp32_ip5306_is_charging
    beqz    a8, .Lext_zero
    callx8  a8
    mov     a2, a10
    retw.n
.Lext_zero:
    movi    a2, 0
    retw.n
    .size hal_is_ext_powered, .-hal_is_ext_powered


/* ============================================================================
 * Optional Hardware GNSS UART2 HAL (RX=BDESC_UART_RX, TX=BDESC_UART_TX @ 9600)
 * ============================================================================ */
    .section .text.hal_gps_init, "ax", @progbits
    .align 4
    .literal_position
    .global hal_gps_init
    .type hal_gps_init, @function
hal_gps_init:
    entry   sp, 32
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Lgps_init_ret
1:
    movi    a4, g_board_desc
    l8ui    a5, a4, BDESC_UART_RX
    l8ui    a6, a4, BDESC_UART_TX
    movi    a8, BDESC_PIN_NONE
    beq     a5, a8, .Lgps_init_ret
    beq     a6, a8, .Lgps_init_ret

    /* Enable UART2 clock & reset */
    movi    a7, DPORT_PERIP_CLK_EN_REG
    l32i    a8, a7, 0
    movi    a9, DPORT_UART2_BIT
    or      a8, a8, a9
    s32i    a8, a7, 0
    movi    a7, DPORT_PERIP_RST_EN_REG
    l32i    a8, a7, 0
    or      a8, a8, a9
    s32i    a8, a7, 0
    memw
    movi    a10, -1
    xor     a9, a9, a10
    and     a8, a8, a9
    s32i    a8, a7, 0
    memw

    /* Configure RX input (pullup) & TX output, route via GPIO Matrix */
    mov     a10, a5
    movi    a11, 1
    call8   hal_gpio_set_input
    movi    a8, GPIO_BASE + GPIO_FUNC_IN_SEL_OFF + (SIG_U2RXD_IN * 4)
    movi    a9, 0x80
    or      a9, a9, a5
    s32i    a9, a8, 0

    mov     a10, a6
    call8   hal_gpio_set_output
    movi    a8, GPIO_BASE + GPIO_FUNC_OUT_SEL_OFF
    addx4   a8, a6, a8
    movi    a9, SIG_U2TXD_OUT
    s32i    a9, a8, 0

    /* UART2: 9600 8N1, reset FIFOs */
    movi    a7, UART2_BASE
    movi    a8, UART_CONF0_FIFO_RST
    s32i    a8, a7, UART_CONF0_OFF
    memw
    movi    a8, UART_CONF0_8N1
    s32i    a8, a7, UART_CONF0_OFF
    movi    a8, UART2_CLKDIV_9600
    s32i    a8, a7, UART_CLKDIV_OFF
    memw

    movi    a7, g_esp32_gps_ready
    movi    a8, 1
    s32i    a8, a7, 0
.Lgps_init_ret:
    retw.n
    .size hal_gps_init, .-hal_gps_init

    .section .text.hal_gps_set_power, "ax", @progbits
    .align 4
    .global hal_gps_set_power
    .type hal_gps_set_power, @function
hal_gps_set_power:
    entry   sp, 16
    retw.n
    .size hal_gps_set_power, .-hal_gps_set_power

    .section .text.hal_gps_read_byte, "ax", @progbits
    .align 4
    .literal_position
    .global hal_gps_read_byte
    .type hal_gps_read_byte, @function
hal_gps_read_byte:
    entry   sp, 16
    movi    a4, g_esp32_gps_ready
    l32i    a4, a4, 0
    beqz    a4, .Lgps_empty
    movi    a5, UART2_BASE
    l32i    a8, a5, UART_STATUS_OFF
    extui   a8, a8, 0, 8
    beqz    a8, .Lgps_empty
    movi    a6, UART2_FIFO_AHB
    l32i    a2, a6, 0
    extui   a2, a2, 0, 8
    retw.n
.Lgps_empty:
    movi    a2, -1
    retw.n
    .size hal_gps_read_byte, .-hal_gps_read_byte

    .section .text.hal_gps_write, "ax", @progbits
    .align 4
    .literal_position
    .global hal_gps_write
    .type hal_gps_write, @function
hal_gps_write:
    entry   sp, 16
    beqz    a3, .Lgpsw_done
    movi    a4, g_esp32_gps_ready
    l32i    a4, a4, 0
    beqz    a4, .Lgpsw_done
    movi    a5, UART2_BASE
    movi    a6, UART2_FIFO_AHB
.Lgpsw_loop:
    movi    a9, 100000
.Lgpsw_wait:
    l32i    a8, a5, UART_STATUS_OFF
    extui   a8, a8, 16, 8
    movi    a10, 120
    bltu    a8, a10, .Lgpsw_put
    addi    a9, a9, -1
    bnez    a9, .Lgpsw_wait
    j       .Lgpsw_done
.Lgpsw_put:
    l8ui    a8, a2, 0
    s32i    a8, a6, 0
    addi    a2, a2, 1
    addi    a3, a3, -1
    bnez    a3, .Lgpsw_loop
.Lgpsw_done:
    retw.n
    .size hal_gps_write, .-hal_gps_write
