/* ============================================================================
 * MeshCore Pure Xtensa LX7 Assembly — ESP32-S3 Hardware GNSS UART1 HAL
 *
 * Drives external/onboard NMEA GNSS receiver on UART1 (0x60010000) @ 9600 8N1
 * locked to 40 MHz XTAL (immune to CPU/APB clock scaling):
 *   - Heltec V4 (V4.2 / V4.3): RX=GPIO39, TX=GPIO38, EN=GPIO34 (active LOW),
 *                              RST=GPIO42 (active LOW)
 *   - Heltec V3:               RX=GPIO48, TX=GPIO47, EN=GPIO26 (active HIGH),
 *                              RST=none
 *   - Other S3 boards / QEMU:  safe no-op / -1
 *
 * Exports (weakly declared in src/include/mc_hal.h):
 *   void hal_gps_init(void)
 *   void hal_gps_set_power(u32 on)
 *   i32  hal_gps_read_byte(void)
 *   void hal_gps_write(const u8 *buf, u32 len)
 *
 * Windowed ABI, dc232b + ESP32-S3 safe (ZERO muluh/mulsh/quou/remu/salt).
 * ============================================================================ */

#include "meshcore_consts.inc"
#include "board_desc_consts.inc"

.equ UART1_BASE,                0x60010000
.equ UART_FIFO_OFF,             0x00
.equ UART_CLKDIV_OFF,           0x14
.equ UART_STATUS_OFF,           0x1C
.equ UART_CONF0_OFF,            0x20
.equ UART_CONF1_OFF,            0x24
.equ UART_CLK_CONF_OFF,         0x78
.equ UART_ID_OFF,               0x80

.equ GPIO_BASE,                 0x60004000
.equ GPIO_FUNC_IN_SEL_OFF,      0x0154
.equ GPIO_FUNC_OUT_SEL_OFF,     0x0554
.equ SYSTEM_BASE,               0x600C0000
.equ SYSTEM_PERIP_CLK_EN0_OFF,  0x18
.equ SYSTEM_PERIP_RST_EN0_OFF,  0x20

/* ESP32-S3 GPIO Matrix UART1 signal numbers */
.equ SIG_U1RXD_IN,              15
.equ SIG_U1TXD_OUT,             15

/* UART1 9600 8N1 from 40 MHz XTAL:
 *   SCLK_SEL=3 (XTAL), SCLK_DIV_NUM=1 (/2 -> 20 MHz), SCLK_EN|TX|RX = 0x03701000
 *   20_000_000 / 9600 = 2083.3333 -> int=2083 (0x823), frag=5 (5/16=0.3125) */
.equ UART1_CLK_CONF_VAL,        0x03701000
.equ UART1_CLKDIV_9600,         ((5 << 20) | 2083)
/* CONF0: BIT_NUM=3 (8b) | STOP_BIT_NUM=1 (1b) | ERR_WR_MASK(26) | MEM_CLK_EN(28) */
.equ UART1_CONF0_8N1,           0x1400001C
.equ UART1_CONF0_FIFO_RST,      0x1406001C

    .weak g_board_desc
    .weak g_esp_sim_flash_ptr

/* State layout (8 bytes, zero-initialized in BSS):
 *   +0 rx_pin   (0xFF = unsupported)
 *   +1 tx_pin
 *   +2 en_pin
 *   +3 en_act   (0 = active LOW, 1 = active HIGH)
 *   +4 rst_pin  (0xFF = none)
 *   +5 inited   (0/1)
 *   +6 powered  (0/1)
 *   +7 _pad */
    .bss
    .align 4
g_s3_gps_cfg:
    .space 8

/* ----------------------------------------------------------------------------
 * void hal_gps_init(void)
 *   Detects board GNSS wiring, configures UART1 @ 9600 8N1 (XTAL), keeps
 *   receiver powered OFF until hal_gps_set_power(1) is called.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_gps_init, "ax", @progbits
    .align 4
    .literal_position
    .global hal_gps_init
    .type hal_gps_init, @function
hal_gps_init:
    entry   sp, 32

    movi    a4, g_s3_gps_cfg
    movi    a8, 0xFF
    s8i     a8, a4, 0               /* rx_pin = none */
    movi    a8, 0
    s8i     a8, a4, 5               /* inited = 0 */
    s8i     a8, a4, 6               /* powered = 0 */

    /* Skip hardware register access under QEMU simulation */
    movi    a5, g_esp_sim_flash_ptr
    beqz    a5, 1f
    l32i    a5, a5, 0
    bnez    a5, .Lginit_done
1:
    movi    a5, g_board_desc
    beqz    a5, .Lginit_done
    l8ui    a6, a5, BDESC_BOARD_ID

    movi    a8, BOARD_HELTEC_V4
    beq     a6, a8, .Lginit_v4
    movi    a8, BOARD_HELTEC_V4_R8
    beq     a6, a8, .Lginit_v4_r8
    movi    a8, BOARD_HELTEC_V3
    beq     a6, a8, .Lginit_v3
    j       .Lginit_done

.Lginit_v4:
    /* Heltec V4 (V4.2 / V4.3): RX=39, TX=38, EN=34 (act LOW), RST=42 (act LOW) */
    movi    a8, 39;   s8i a8, a4, 0
    movi    a8, 38;   s8i a8, a4, 1
    movi    a8, 34;   s8i a8, a4, 2
    movi    a8, 0;    s8i a8, a4, 3
    movi    a8, 42;   s8i a8, a4, 4
    j       .Lginit_hw

.Lginit_v4_r8:
    /* Heltec V4 R8 (ESP32-S3R8): RX=39, TX=38, EN=42 (act LOW), RST=none (GPIO34 is Octal PSRAM) */
    movi    a8, 39;   s8i a8, a4, 0
    movi    a8, 38;   s8i a8, a4, 1
    movi    a8, 42;   s8i a8, a4, 2
    movi    a8, 0;    s8i a8, a4, 3
    movi    a8, 0xFF; s8i a8, a4, 4
    j       .Lginit_hw

.Lginit_v3:
    /* Heltec V3: RX=48, TX=47, EN=26 (act HIGH), RST=none */
    movi    a8, 48;   s8i a8, a4, 0
    movi    a8, 47;   s8i a8, a4, 1
    movi    a8, 26;   s8i a8, a4, 2
    movi    a8, 1;    s8i a8, a4, 3
    movi    a8, 0xFF; s8i a8, a4, 4

.Lginit_hw:
    /* Hold GPS powered OFF and in reset before enabling UART */
    l8ui    a10, a4, 2              /* en_pin */
    l8ui    a11, a4, 3              /* en_act */
    movi    a8, 1
    xor     a11, a11, a8            /* inactive level = en_act ^ 1 */
    call8   hal_gpio_write
    l8ui    a10, a4, 2
    call8   hal_gpio_set_output

    l8ui    a5, a4, 4               /* rst_pin */
    movi    a8, 0xFF
    beq     a5, a8, .Lginit_uart
    mov     a10, a5
    movi    a11, 0                  /* RST LOW (active-LOW reset held while off) */
    call8   hal_gpio_write
    mov     a10, a5
    call8   hal_gpio_set_output

.Lginit_uart:
    /* Enable UART1 + UART_MEM clocks; pulse UART_CLK_CONF.RST_CORE (bit 23) around
     * SYSTEM_PERIP_RST_EN0[5] (ESP-IDF SOC_UART_REQUIRE_CORE_RESET workaround). */
    movi    a5, SYSTEM_BASE
    l32i    a8, a5, SYSTEM_PERIP_CLK_EN0_OFF
    movi    a9, ((1 << 5) | (1 << 24))
    or      a8, a8, a9
    s32i    a8, a5, SYSTEM_PERIP_CLK_EN0_OFF
    memw

    movi    a6, UART1_BASE
    l32i    a8, a6, UART_CLK_CONF_OFF
    movi    a9, (1 << 23)           /* UART_RST_CORE = 1 */
    or      a8, a8, a9
    s32i    a8, a6, UART_CLK_CONF_OFF
    memw

    l32i    a8, a5, SYSTEM_PERIP_RST_EN0_OFF
    movi    a9, (1 << 5)
    or      a8, a8, a9
    s32i    a8, a5, SYSTEM_PERIP_RST_EN0_OFF
    memw
    movi    a10, -1
    xor     a9, a9, a10
    and     a8, a8, a9
    s32i    a8, a5, SYSTEM_PERIP_RST_EN0_OFF
    memw

    l32i    a8, a6, UART_CLK_CONF_OFF
    movi    a9, ~(1 << 23)          /* UART_RST_CORE = 0 */
    and     a8, a8, a9
    s32i    a8, a6, UART_CLK_CONF_OFF
    memw

    /* Configure UART1 @ 9600 8N1 from 40 MHz XTAL / 2 = 20 MHz */
    mov     a5, a6
    movi    a8, UART1_CLK_CONF_VAL
    s32i    a8, a5, UART_CLK_CONF_OFF
    movi    a8, UART1_CLKDIV_9600
    s32i    a8, a5, UART_CLKDIV_OFF
    movi    a8, UART1_CONF0_FIFO_RST
    s32i    a8, a5, UART_CONF0_OFF
    movi    a8, 0x80000500          /* HIGH_SPEED=0, REG_UPDATE=1 (latch FIFO_RST) */
    s32i    a8, a5, UART_ID_OFF
    memw
    movi    a9, 50000
.Lginit_sync0:
    l32i    a8, a5, UART_ID_OFF
    bbci    a8, 31, .Lginit_cfg_norm
    addi    a9, a9, -1
    bnez    a9, .Lginit_sync0
.Lginit_cfg_norm:
    movi    a8, UART1_CONF0_8N1
    s32i    a8, a5, UART_CONF0_OFF
    movi    a8, 0
    s32i    a8, a5, UART_CONF1_OFF
    movi    a8, 0x80000500          /* HIGH_SPEED=0, REG_UPDATE=1 */
    s32i    a8, a5, UART_ID_OFF
    memw
    movi    a9, 50000
.Lginit_sync:
    l32i    a8, a5, UART_ID_OFF
    bbci    a8, 31, .Lginit_pins
    addi    a9, a9, -1
    bnez    a9, .Lginit_sync

.Lginit_pins:
    /* Route RX pin to SIG_U1RXD_IN (15) via GPIO Matrix, but keep WPU OFF (pull=0)
     * while GPS is powered OFF to prevent ~73 uA leakage into unpowered GNSS TXD. */
    l8ui    a6, a4, 0               /* rx_pin */
    mov     a10, a6
    movi    a11, 0
    call8   hal_gpio_set_input
    movi    a8, GPIO_BASE + GPIO_FUNC_IN_SEL_OFF + (SIG_U1RXD_IN * 4)
    movi    a9, (1 << 7)            /* SIG_IN_SEL = 1 (GPIO Matrix) */
    or      a9, a9, a6
    s32i    a9, a8, 0
    memw

    /* Keep TX pin hi-Z (input, no pull) while GPS is powered off to avoid back-powering */
    l8ui    a10, a4, 1              /* tx_pin */
    movi    a11, 0
    call8   hal_gpio_set_input

    movi    a8, 1
    s8i     a8, a4, 5               /* inited = 1 */

.Lginit_done:
    retw.n
    .size hal_gps_init, .-hal_gps_init


/* ----------------------------------------------------------------------------
 * void hal_gps_set_power(u32 on)
 *   a2 = 0 (off) or non-zero (on). Idempotent.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_gps_set_power, "ax", @progbits
    .align 4
    .literal_position
    .global hal_gps_set_power
    .type hal_gps_set_power, @function
hal_gps_set_power:
    entry   sp, 32

    movi    a4, g_s3_gps_cfg
    l8ui    a8, a4, 5               /* inited? */
    beqz    a8, .Lgpow_done

    /* Normalize a2 to 0/1 and skip if unchanged */
    movi    a5, 0
    beqz    a2, 1f
    movi    a5, 1
1:
    l8ui    a8, a4, 6               /* powered */
    beq     a8, a5, .Lgpow_done
    s8i     a5, a4, 6

    beqz    a5, .Lgpow_off

    /* --- Power ON --- */
    /* 1. Re-enable WPU on RX pin and route TX idle HIGH to UART1 TX output */
    l8ui    a10, a4, 0              /* rx_pin */
    movi    a11, 1                  /* internal pull-up enabled while GNSS active */
    call8   hal_gpio_set_input
    l8ui    a6, a4, 1               /* tx_pin */
    mov     a10, a6
    movi    a11, 1
    call8   hal_gpio_write
    mov     a10, a6
    call8   hal_gpio_set_output
    movi    a8, GPIO_BASE + GPIO_FUNC_OUT_SEL_OFF
    addx4   a8, a6, a8
    movi    a9, SIG_U1TXD_OUT
    s32i    a9, a8, 0
    memw

    /* 2. Assert GPS_EN active */
    l8ui    a10, a4, 2              /* en_pin */
    l8ui    a11, a4, 3              /* en_act */
    call8   hal_gpio_write
    l8ui    a10, a4, 2
    call8   hal_gpio_set_output

    /* 3. Pulse GPS_RST LOW -> 10ms -> HIGH if present */
    l8ui    a6, a4, 4               /* rst_pin */
    movi    a8, 0xFF
    beq     a6, a8, .Lgpow_flush
    mov     a10, a6
    movi    a11, 0
    call8   hal_gpio_write
    mov     a10, a6
    call8   hal_gpio_set_output
    movi    a10, 10
    call8   hal_delay_ms
    mov     a10, a6
    movi    a11, 1
    call8   hal_gpio_write

.Lgpow_flush:
    /* 4. Flush UART1 RX FIFO to drop power-up glitch bytes */
    movi    a5, UART1_BASE
    movi    a8, UART1_CONF0_FIFO_RST
    s32i    a8, a5, UART_CONF0_OFF
    movi    a8, 0x80000500
    s32i    a8, a5, UART_ID_OFF
    memw
    movi    a9, 10000
.Lgpow_f1:
    l32i    a8, a5, UART_ID_OFF
    bbci    a8, 31, .Lgpow_f2
    addi    a9, a9, -1
    bnez    a9, .Lgpow_f1
.Lgpow_f2:
    movi    a8, UART1_CONF0_8N1
    s32i    a8, a5, UART_CONF0_OFF
    movi    a8, 0x80000500
    s32i    a8, a5, UART_ID_OFF
    memw
    movi    a9, 10000
.Lgpow_f3:
    l32i    a8, a5, UART_ID_OFF
    bbci    a8, 31, .Lgpow_drain
    addi    a9, a9, -1
    bnez    a9, .Lgpow_f3
.Lgpow_drain:
    movi    a9, 128
.Lgpow_dloop:
    l32i    a8, a5, UART_STATUS_OFF
    extui   a8, a8, 0, 8
    beqz    a8, .Lgpow_done
    l32i    a8, a5, UART_FIFO_OFF
    addi    a9, a9, -1
    bnez    a9, .Lgpow_dloop
    j       .Lgpow_done

.Lgpow_off:
    /* --- Power OFF --- */
    /* 1. Hold GPS_RST LOW if present */
    l8ui    a6, a4, 4               /* rst_pin */
    movi    a8, 0xFF
    beq     a6, a8, 2f
    mov     a10, a6
    movi    a11, 0
    call8   hal_gpio_write
2:
    /* 2. De-assert GPS_EN */
    l8ui    a10, a4, 2              /* en_pin */
    l8ui    a11, a4, 3              /* en_act */
    movi    a8, 1
    xor     a11, a11, a8            /* inactive level */
    call8   hal_gpio_write

    /* 3. Float TX and RX pins (input, no pull) to eliminate parasitic leakage */
    l8ui    a10, a4, 1              /* tx_pin */
    movi    a11, 0
    call8   hal_gpio_set_input
    l8ui    a10, a4, 0              /* rx_pin: disable WPU (~73 uA leakage guard) */
    movi    a11, 0
    call8   hal_gpio_set_input

.Lgpow_done:
    retw.n
    .size hal_gps_set_power, .-hal_gps_set_power


/* ----------------------------------------------------------------------------
 * i32 hal_gps_read_byte(void)
 *   Non-blocking read from UART1 RX FIFO: returns 0..255 or -1 if empty/off.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_gps_read_byte, "ax", @progbits
    .align 4
    .literal_position
    .global hal_gps_read_byte
    .type hal_gps_read_byte, @function
hal_gps_read_byte:
    entry   sp, 16

    movi    a4, g_s3_gps_cfg
    l8ui    a8, a4, 6               /* powered? */
    beqz    a8, .Lgrd_empty

    movi    a5, UART1_BASE
    l32i    a8, a5, UART_STATUS_OFF
    extui   a8, a8, 0, 8            /* RXFIFO_CNT */
    beqz    a8, .Lgrd_empty
    l32i    a2, a5, UART_FIFO_OFF
    extui   a2, a2, 0, 8
    retw.n

.Lgrd_empty:
    movi    a2, -1
    retw.n
    .size hal_gps_read_byte, .-hal_gps_read_byte


/* ----------------------------------------------------------------------------
 * void hal_gps_write(const u8 *buf, u32 len)
 *   a2 = buf, a3 = len. Sends bytes to UART1 TX FIFO with bounded wait.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_gps_write, "ax", @progbits
    .align 4
    .literal_position
    .global hal_gps_write
    .type hal_gps_write, @function
hal_gps_write:
    entry   sp, 16
    beqz    a3, .Lgwr_done

    movi    a4, g_s3_gps_cfg
    l8ui    a8, a4, 6               /* powered? */
    beqz    a8, .Lgwr_done

    movi    a5, UART1_BASE
.Lgwr_next:
    movi    a6, 50000
.Lgwr_wait:
    l32i    a8, a5, UART_STATUS_OFF
    extui   a8, a8, 16, 8           /* TXFIFO_CNT */
    movi    a9, 120
    bltu    a8, a9, .Lgwr_put
    addi    a6, a6, -1
    beqz    a6, .Lgwr_done
    j       .Lgwr_wait
.Lgwr_put:
    l8ui    a8, a2, 0
    s32i    a8, a5, UART_FIFO_OFF
    memw
    addi    a2, a2, 1
    addi    a3, a3, -1
    bnez    a3, .Lgwr_next

.Lgwr_done:
    retw.n
    .size hal_gps_write, .-hal_gps_write
