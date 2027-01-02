/* ============================================================================
 * MeshCore Pure Xtensa LX7 Assembly — ESP32-S3 GPIO, IO_MUX, GPSPI2 & FEM HAL
 * Peripherals (ESP32-S3 TRM):
 *   GPIO    = 0x60004000
 *   IO_MUX  = 0x60009000
 *   GPSPI2  = 0x60024000
 *   SYSTEM  = 0x600C0000
 * Uses board pin table `g_board_desc` defined in boards/<board>/board.S.
 * Windowed ABI, dc232b + ESP32-S3 compatible.
 * ============================================================================ */

.equ GPIO_BASE,                 0x60004000
.equ RTC_CNTL_PAD_HOLD_REG,     0x600080D8
.equ RTC_IO_PAD_BASE,           0x60008484
.equ SENS_BASE,                 0x60008800
.equ SENS_SAR_PERI_CLK_GATE_OFF, 0x0104
.equ RTC_IO_DEINIT_MASK,        0x18080000  /* RDE(28) | RUE(27) | MUX_SEL(19) */
.equ IO_MUX_BASE,               0x60009000
.equ GPSPI2_BASE,               0x60024000
.equ SYSTEM_BASE,               0x600C0000

.equ GPIO_OUT_W1TS_OFF,         0x0008
.equ GPIO_OUT_W1TC_OFF,         0x000C
.equ GPIO_OUT1_W1TS_OFF,        0x0014
.equ GPIO_OUT1_W1TC_OFF,        0x0018
.equ GPIO_ENABLE_W1TS_OFF,      0x0024
.equ GPIO_ENABLE_W1TC_OFF,      0x0028
.equ GPIO_ENABLE1_W1TS_OFF,     0x0030
.equ GPIO_ENABLE1_W1TC_OFF,     0x0034
.equ GPIO_IN_OFF,               0x003C
.equ GPIO_IN1_OFF,              0x0040
.equ GPIO_FUNC_IN_SEL_OFF,      0x0154
.equ GPIO_FUNC_OUT_SEL_OFF,     0x0554

/* ESP32-S3 GPIO Matrix SPI2 signal numbers */
.equ SIG_FSPICLK_OUT,           101
.equ SIG_FSPIQ_IN,              102
.equ SIG_FSPID_OUT,             103
.equ SIG_GPIO_OUT_SIMPLE,       256

/* GPSPI2 register offsets */
.equ SPI_CMD_OFF,               0x00
.equ SPI_CTRL_OFF,              0x08
.equ SPI_CLOCK_OFF,             0x0C
.equ SPI_USER_OFF,              0x10
.equ SPI_USER1_OFF,             0x14
.equ SPI_USER2_OFF,             0x18
.equ SPI_MS_DLEN_OFF,           0x1C
.equ SPI_MISC_OFF,              0x20
.equ SPI_W0_OFF,                0x98
.equ SPI_SLAVE_OFF,             0xE0
.equ SPI_CLK_GATE_OFF,          0xE8

#include "board_desc_consts.inc"

    .bss
    .align 4
    .global g_fem_kind
g_fem_kind:     .space 4        /* 0 = GC1109 (V4.2), 1 = KCT8103L (V4.3) */

    .data
    .align 4
    .global g_fem_lna_en
g_fem_lna_en:   .word 1         /* KCT8103L RX LNA default ON (matches upstream meshcore-dev; ignored on V4.2 GC1109) */

    .text

/* ----------------------------------------------------------------------------
 * Internal helpers for ESP32-S3 RTC-capable pins (GPIO0..GPIO21):
 *   _s3_rtcio_deinit_pin(pin): clears stale RTC_IO MUX_SEL(19)/RUE(27)/RDE(28)
 *                              (all 22 regs strictly linear 0x60008484 + pin*4)
 *   _s3_rtcio_unhold_pin(pin): clears deep-sleep pad hold in RTC_CNTL_PAD_HOLD_REG
 *                              (0x600080D8, bits 0..21)
 * ---------------------------------------------------------------------------- */
    .section .text._s3_rtcio_helpers, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_rtcio_deinit_pin, @function
_s3_rtcio_deinit_pin:
    entry   sp, 16
    movi    a8, 22
    bgeu    a2, a8, .Lrd_done
    movi    a9, SENS_BASE
    l32i    a10, a9, SENS_SAR_PERI_CLK_GATE_OFF
    movi    a11, 0x80000000         /* SENS_IOMUX_CLK_EN */
    or      a11, a10, a11
    s32i    a11, a9, SENS_SAR_PERI_CLK_GATE_OFF
    memw
    movi    a8, RTC_IO_PAD_BASE
    addx4   a8, a2, a8
    l32i    a11, a8, 0
    movi    a12, ~RTC_IO_DEINIT_MASK
    and     a11, a11, a12           /* clear MUX_SEL(19) | RUE(27) | RDE(28) */
    s32i    a11, a8, 0
    memw
    s32i    a10, a9, SENS_SAR_PERI_CLK_GATE_OFF
    memw
.Lrd_done:
    retw.n
    .size _s3_rtcio_deinit_pin, .-_s3_rtcio_deinit_pin

    .align 4
    .literal_position
    .type _s3_rtcio_unhold_pin, @function
_s3_rtcio_unhold_pin:
    entry   sp, 16
    movi    a8, 22
    bgeu    a2, a8, .Lru_done
    movi    a9, RTC_CNTL_PAD_HOLD_REG
    l32i    a10, a9, 0
    movi    a11, 1
    ssl     a2
    sll     a11, a11
    movi    a8, -1
    xor     a11, a11, a8
    and     a10, a10, a11
    s32i    a10, a9, 0
    memw
.Lru_done:
    retw.n
    .size _s3_rtcio_unhold_pin, .-_s3_rtcio_unhold_pin

    .text

/* ----------------------------------------------------------------------------
 * void hal_gpio_set_output(u32 pin)
 *   De-inits RTC_IO (if pin <= 21), enables digital output, then releases any
 *   deep-sleep pad hold (glitchless when preceded by hal_gpio_write).
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_gpio_set_output
    .type hal_gpio_set_output, @function
hal_gpio_set_output:
    entry   sp, 32
    movi    a8, 49
    bgeu    a2, a8, .Lgo_done

    mov     a10, a2
    call8   _s3_rtcio_deinit_pin

    /* IO_MUX[pin]: MCU_SEL=1 (GPIO, bit 12) | FUN_DRV=2 (bits 11:10) = 0x1800 */
    movi    a8, IO_MUX_BASE + 4
    addx4   a8, a2, a8
    movi    a9, 0x00001800
    s32i    a9, a8, 0

    /* Clear GPIO_PINn.PAD_DRIVER (bit 2, open-drain -> push-pull), preserving IRQ bits */
    movi    a8, GPIO_BASE + 0x74
    addx4   a8, a2, a8
    l32i    a9, a8, 0
    movi    a10, ~4
    and     a9, a9, a10
    s32i    a9, a8, 0

    /* GPIO_FUNCn_OUT_SEL_CFG = 256 (simple GPIO output) */
    movi    a8, GPIO_BASE + GPIO_FUNC_OUT_SEL_OFF
    addx4   a8, a2, a8
    movi    a9, SIG_GPIO_OUT_SIMPLE
    s32i    a9, a8, 0

    /* Enable output driver */
    movi    a8, GPIO_BASE
    movi    a9, 32
    bgeu    a2, a9, .Lgo_hi
    movi    a9, 1
    ssl     a2
    sll     a9, a9
    s32i    a9, a8, GPIO_ENABLE_W1TS_OFF
    memw
    j       .Lgo_unhold
.Lgo_hi:
    addi    a10, a2, -32
    movi    a9, 1
    ssl     a10
    sll     a9, a9
    s32i    a9, a8, GPIO_ENABLE1_W1TS_OFF
    memw
.Lgo_unhold:
    mov     a10, a2
    call8   _s3_rtcio_unhold_pin
.Lgo_done:
    retw.n
    .size hal_gpio_set_output, .-hal_gpio_set_output


/* ----------------------------------------------------------------------------
 * void hal_gpio_set_input(u32 pin, u32 pullup)
 *   De-inits RTC_IO (if pin <= 21), disconnects peripheral output routing
 *   (FUNCn_OUT_SEL_CFG = 256, matching gpio_ll_output_disable), disables output
 *   driver, and releases any deep-sleep pad hold.
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_gpio_set_input
    .type hal_gpio_set_input, @function
hal_gpio_set_input:
    entry   sp, 32
    movi    a8, 49
    bgeu    a2, a8, .Lgi_done

    mov     a10, a2
    call8   _s3_rtcio_deinit_pin

    /* IO_MUX[pin]: MCU_SEL=1 (1<<12) | FUN_IE=1 (1<<9) | optional FUN_WPU (1<<8) */
    movi    a9, 0x00001200
    beqz    a3, .Lgi_mux
    movi    a9, 0x00001300
.Lgi_mux:
    movi    a8, IO_MUX_BASE + 4
    addx4   a8, a2, a8
    s32i    a9, a8, 0

    /* Reset GPIO_FUNCn_OUT_SEL_CFG = 256 so peripherals with OEN_SEL=0 (e.g. UART1 TX)
     * cannot continue driving the pin after GPIO_ENABLE_W1TC. */
    movi    a8, GPIO_BASE + GPIO_FUNC_OUT_SEL_OFF
    addx4   a8, a2, a8
    movi    a9, SIG_GPIO_OUT_SIMPLE
    s32i    a9, a8, 0

    /* Disable output driver */
    movi    a8, GPIO_BASE
    movi    a9, 32
    bgeu    a2, a9, .Lgi_hi
    movi    a9, 1
    ssl     a2
    sll     a9, a9
    s32i    a9, a8, GPIO_ENABLE_W1TC_OFF
    memw
    j       .Lgi_unhold
.Lgi_hi:
    addi    a10, a2, -32
    movi    a9, 1
    ssl     a10
    sll     a9, a9
    s32i    a9, a8, GPIO_ENABLE1_W1TC_OFF
    memw
.Lgi_unhold:
    mov     a10, a2
    call8   _s3_rtcio_unhold_pin
.Lgi_done:
    retw.n
    .size hal_gpio_set_input, .-hal_gpio_set_input


/* ----------------------------------------------------------------------------
 * void hal_gpio_write(u32 pin, u32 level)
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_gpio_write
    .type hal_gpio_write, @function
hal_gpio_write:
    entry   sp, 16
    movi    a8, 49
    bgeu    a2, a8, .Lgw_done

    movi    a8, GPIO_BASE
    movi    a9, 32
    bgeu    a2, a9, .Lgw_hi
    movi    a9, 1
    ssl     a2
    sll     a9, a9
    beqz    a3, .Lgw_lo_clr
    s32i    a9, a8, GPIO_OUT_W1TS_OFF
    memw
    retw.n
.Lgw_lo_clr:
    s32i    a9, a8, GPIO_OUT_W1TC_OFF
    memw
    retw.n

.Lgw_hi:
    addi    a10, a2, -32
    movi    a9, 1
    ssl     a10
    sll     a9, a9
    beqz    a3, .Lgw_hi_clr
    s32i    a9, a8, GPIO_OUT1_W1TS_OFF
    memw
    retw.n
.Lgw_hi_clr:
    s32i    a9, a8, GPIO_OUT1_W1TC_OFF
    memw
.Lgw_done:
    retw.n
    .size hal_gpio_write, .-hal_gpio_write


/* ----------------------------------------------------------------------------
 * u32 hal_gpio_read(u32 pin)
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_gpio_read
    .type hal_gpio_read, @function
hal_gpio_read:
    entry   sp, 16
    movi    a8, 49
    bgeu    a2, a8, .Lgr_zero

    movi    a8, GPIO_BASE
    movi    a9, 32
    bgeu    a2, a9, .Lgr_hi
    l32i    a10, a8, GPIO_IN_OFF
    ssr     a2
    srl     a10, a10
    extui   a2, a10, 0, 1
    retw.n
.Lgr_hi:
    addi    a11, a2, -32
    l32i    a10, a8, GPIO_IN1_OFF
    ssr     a11
    srl     a10, a10
    extui   a2, a10, 0, 1
    retw.n
.Lgr_zero:
    movi    a2, 0
    retw.n
    .size hal_gpio_read, .-hal_gpio_read

/* ----------------------------------------------------------------------------
 * void hal_gpio_cfg_out(u32 pin=a2, u32 initial_level=a3)
 * ---------------------------------------------------------------------------- */
    .section .text.hal_gpio_cfg_out, "ax", @progbits
    .align 4
    .literal_position
    .global hal_gpio_cfg_out
    .type hal_gpio_cfg_out, @function
hal_gpio_cfg_out:
    entry   sp, 32
    mov     a10, a2
    mov     a11, a3
    call8   hal_gpio_write
    mov     a10, a2
    call8   hal_gpio_set_output
    retw.n
    .size hal_gpio_cfg_out, .-hal_gpio_cfg_out

/* ----------------------------------------------------------------------------
 * void hal_gpio_cfg_in(u32 pin=a2, u32 pull=a3)  (pull: 0=none, 1=down, 3=up)
 * ---------------------------------------------------------------------------- */
    .section .text.hal_gpio_cfg_in, "ax", @progbits
    .align 4
    .literal_position
    .global hal_gpio_cfg_in
    .type hal_gpio_cfg_in, @function
hal_gpio_cfg_in:
    entry   sp, 32
    movi    a8, 49
    bgeu    a2, a8, .Lgci_done

    mov     a10, a2
    call8   _s3_rtcio_deinit_pin

    /* IO_MUX[pin]: MCU_SEL=1 (1<<12) | FUN_IE=1 (1<<9) | pull-down(1<<7) / pull-up(1<<8) */
    movi    a9, 0x00001200
    beqi    a3, 1, .Lgci_pd
    beqi    a3, 3, .Lgci_pu
    j       .Lgci_mux
.Lgci_pd:
    movi    a9, 0x00001280
    j       .Lgci_mux
.Lgci_pu:
    movi    a9, 0x00001300
.Lgci_mux:
    movi    a8, IO_MUX_BASE + 4
    addx4   a8, a2, a8
    s32i    a9, a8, 0

    /* Disconnect any peripheral output routing before disabling output driver */
    movi    a8, GPIO_BASE + GPIO_FUNC_OUT_SEL_OFF
    addx4   a8, a2, a8
    movi    a9, SIG_GPIO_OUT_SIMPLE
    s32i    a9, a8, 0

    /* Disable output driver */
    movi    a8, GPIO_BASE
    movi    a9, 32
    bgeu    a2, a9, .Lgci_hi
    movi    a9, 1
    ssl     a2
    sll     a9, a9
    s32i    a9, a8, GPIO_ENABLE_W1TC_OFF
    memw
    j       .Lgci_unhold
.Lgci_hi:
    addi    a10, a2, -32
    movi    a9, 1
    ssl     a10
    sll     a9, a9
    s32i    a9, a8, GPIO_ENABLE1_W1TC_OFF
    memw
.Lgci_unhold:
    mov     a10, a2
    call8   _s3_rtcio_unhold_pin
.Lgci_done:
    retw.n
    .size hal_gpio_cfg_in, .-hal_gpio_cfg_in

/* ----------------------------------------------------------------------------
 * void hal_led_set(u32 on=a2) — drives board LED pin (g_board_desc[17], active HIGH)
 * ---------------------------------------------------------------------------- */
    .section .text.hal_led_set, "ax", @progbits
    .align 4
    .literal_position
    .global hal_led_set
    .type hal_led_set, @function
hal_led_set:
    entry   sp, 32
    movi    a4, g_board_desc
    l8ui    a10, a4, BDESC_LED_PIN
    movi    a8, 0xFF
    beq     a10, a8, .Lls_done
    movi    a11, 0
    beqz    a2, 1f
    movi    a11, 1
1:  l32i    a8, a4, BDESC_HW_CAPS
    extui   a8, a8, 11, 1           /* bit 11 = HW_CAP_LED_ACT_LOW */
    xor     a11, a11, a8
    call8   hal_gpio_write
.Lls_done:
    retw.n
    .size hal_led_set, .-hal_led_set

/* ----------------------------------------------------------------------------
 * u32 hal_btn_read(void) -> 1 if active-LOW button pressed (BDESC_BTN_PIN), else 0
 * ---------------------------------------------------------------------------- */
    .section .text.hal_btn_read, "ax", @progbits
    .align 4
    .literal_position
    .global hal_btn_read
    .type hal_btn_read, @function
hal_btn_read:
    entry   sp, 32
    movi    a4, g_board_desc
    l8ui    a10, a4, BDESC_BTN_PIN
    movi    a8, 0xFF
    beq     a10, a8, .Lbr_zero
    call8   hal_gpio_read
    movi    a8, 1
    xor     a2, a10, a8
    extui   a2, a2, 0, 1
    retw.n
.Lbr_zero:
    movi    a2, 0
    retw.n
    .size hal_btn_read, .-hal_btn_read

    .text


/* ----------------------------------------------------------------------------
 * void hal_spi_init(void)
 *   Configures ESP32-S3 GPSPI2 (0x60024000) and SX1262 control pins.
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_spi_init
    .type hal_spi_init, @function
hal_spi_init:
    entry   sp, 32

    /* Enable SPI2 clock & pulse reset in SYSTEM_PERIP_CLK_EN0 / RST_EN0 */
    movi    a4, SYSTEM_BASE
    l32i    a8, a4, 0x18            /* SYSTEM_PERIP_CLK_EN0_REG */
    movi    a9, (1 << 6)            /* SPI2_CLK_EN */
    or      a8, a8, a9
    s32i    a8, a4, 0x18
    l32i    a8, a4, 0x20            /* SYSTEM_PERIP_RST_EN0_REG */
    or      a8, a8, a9
    s32i    a8, a4, 0x20
    memw
    movi    a10, -1
    xor     a9, a9, a10
    and     a8, a8, a9
    s32i    a8, a4, 0x20
    memw

    movi    a4, g_board_desc

    /* Radio NSS (output HIGH), RESET (output HIGH), BUSY (input), DIO1 (input) */
    l8ui    a10, a4, BDESC_RADIO_NSS
    movi    a11, 1
    call8   hal_gpio_write
    l8ui    a10, a4, BDESC_RADIO_NSS
    call8   hal_gpio_set_output

    l8ui    a10, a4, BDESC_RADIO_RST
    movi    a11, 1
    call8   hal_gpio_write
    l8ui    a10, a4, BDESC_RADIO_RST
    call8   hal_gpio_set_output

    l8ui    a10, a4, BDESC_RADIO_BUSY
    movi    a11, 0
    call8   hal_gpio_set_input

    l8ui    a10, a4, BDESC_RADIO_DIO_IRQ
    movi    a11, 0
    call8   hal_gpio_set_input

    /* SCK output routed to SIG_FSPICLK_OUT (101) */
    l8ui    a5, a4, BDESC_RADIO_SCK
    mov     a10, a5
    call8   hal_gpio_set_output
    movi    a8, GPIO_BASE + GPIO_FUNC_OUT_SEL_OFF
    addx4   a8, a5, a8
    movi    a9, SIG_FSPICLK_OUT
    s32i    a9, a8, 0

    /* MOSI output routed to SIG_FSPID_OUT (103) */
    l8ui    a5, a4, BDESC_RADIO_MOSI
    mov     a10, a5
    call8   hal_gpio_set_output
    movi    a8, GPIO_BASE + GPIO_FUNC_OUT_SEL_OFF
    addx4   a8, a5, a8
    movi    a9, SIG_FSPID_OUT
    s32i    a9, a8, 0

    /* MISO input routed to SIG_FSPIQ_IN (102) */
    l8ui    a5, a4, BDESC_RADIO_MISO
    mov     a10, a5
    movi    a11, 0
    call8   hal_gpio_set_input
    movi    a8, GPIO_BASE + GPIO_FUNC_IN_SEL_OFF + (SIG_FSPIQ_IN * 4)
    movi    a9, (1 << 7)            /* ESP32-S3 SEL (bit 7) = 1 (GPIO Matrix) */
    or      a9, a9, a5
    s32i    a9, a8, 0

    /* Configure GPSPI2 (0x60024000) Master Mode 0, 2-4 MHz */
    movi    a5, GPSPI2_BASE
    movi    a8, 0x03                /* CLK_EN | MST_CLK_ACTIVE */
    s32i    a8, a5, SPI_CLK_GATE_OFF
    movi    a8, 0
    s32i    a8, a5, SPI_SLAVE_OFF   /* explicit master mode */
    movi    a8, 0x00241001          /* pre=9, cnt_n=1, cnt_h=0, cnt_l=1 */
    s32i    a8, a5, SPI_CLOCK_OFF
    movi    a8, 0x18000001          /* DOUTDIN | USR_MOSI | USR_MISO */
    s32i    a8, a5, SPI_USER_OFF
    movi    a8, 0
    s32i    a8, a5, SPI_CTRL_OFF
    s32i    a8, a5, SPI_USER1_OFF
    s32i    a8, a5, SPI_USER2_OFF
    movi    a8, 0x3F                /* disable HW CS lines (SW NSS) */
    s32i    a8, a5, SPI_MISC_OFF
    memw

    /* Apply config via SPI_UPDATE (bit 23) */
    movi    a8, (1 << 23)
    s32i    a8, a5, SPI_CMD_OFF
    memw
.Lspi_init_upd:
    l32i    a8, a5, SPI_CMD_OFF
    bbsi    a8, 23, .Lspi_init_upd

    retw.n
    .size hal_spi_init, .-hal_spi_init


/* ----------------------------------------------------------------------------
 * void hal_spi_xfer(const u8 *tx, u8 *rx, u32 len)
 *   a2 = tx (may be NULL -> sends 0s), a3 = rx (may be NULL), a4 = len
 *   Asserts NSS low, executes 64-byte chunked GPSPI2 transfers, releases NSS.
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_spi_xfer
    .type hal_spi_xfer, @function
hal_spi_xfer:
    entry   sp, 32

    beqz    a4, .Lxfer_ret

    /* Assert NSS LOW */
    movi    a5, g_board_desc
    l8ui    a10, a5, BDESC_RADIO_NSS
    movi    a11, 0
    call8   hal_gpio_write

    movi    a5, GPSPI2_BASE

.Lxfer_chunk:
    beqz    a4, .Lxfer_done
    mov     a6, a4
    movi    a8, 64
    bgeu    a8, a6, .Lxfer_clen_ok
    mov     a6, a8                  /* chunk = min(rem, 64) */
.Lxfer_clen_ok:

    /* Load TX FIFO words SPI_W0..W15 */
    movi    a7, 0                   /* byte offset within chunk */
    addi    a8, a5, SPI_W0_OFF      /* FIFO word ptr */
.Lxfer_pack:
    bgeu    a7, a6, .Lxfer_go
    movi    a9, 0                   /* word = 0 */
    movi    a10, 0                  /* byte_in_word = 0..3 */
.Lxfer_pbyte:
    add     a11, a7, a10
    bgeu    a11, a6, .Lxfer_pstore
    beqz    a2, .Lxfer_pnext
    add     a12, a2, a11
    l8ui    a13, a12, 0
    slli    a14, a10, 3
    ssl     a14
    sll     a13, a13
    or      a9, a9, a13
.Lxfer_pnext:
    addi    a10, a10, 1
    movi    a11, 4
    bltu    a10, a11, .Lxfer_pbyte
.Lxfer_pstore:
    s32i    a9, a8, 0
    addi    a8, a8, 4
    addi    a7, a7, 4
    j       .Lxfer_pack

.Lxfer_go:
    /* Set bit length = (chunk * 8) - 1 */
    slli    a8, a6, 3
    addi    a8, a8, -1
    s32i    a8, a5, SPI_MS_DLEN_OFF
    memw

    /* Trigger UPDATE then USR */
    movi    a8, (1 << 23)
    s32i    a8, a5, SPI_CMD_OFF
    memw
.Lxfer_wupd:
    l32i    a8, a5, SPI_CMD_OFF
    bbsi    a8, 23, .Lxfer_wupd

    movi    a8, (1 << 24)
    s32i    a8, a5, SPI_CMD_OFF
    memw
.Lxfer_wusr:
    l32i    a8, a5, SPI_CMD_OFF
    bbsi    a8, 24, .Lxfer_wusr

    /* Unpack RX FIFO if rx != NULL */
    beqz    a3, .Lxfer_adv
    movi    a7, 0
    addi    a8, a5, SPI_W0_OFF
.Lxfer_unpack:
    bgeu    a7, a6, .Lxfer_adv
    l32i    a9, a8, 0
    movi    a10, 0
.Lxfer_ubyte:
    add     a11, a7, a10
    bgeu    a11, a6, .Lxfer_unext_w
    slli    a14, a10, 3
    ssr     a14
    srl     a12, a9
    add     a13, a3, a11
    s8i     a12, a13, 0
    addi    a10, a10, 1
    movi    a11, 4
    bltu    a10, a11, .Lxfer_ubyte
.Lxfer_unext_w:
    addi    a8, a8, 4
    addi    a7, a7, 4
    j       .Lxfer_unpack

.Lxfer_adv:
    beqz    a2, .Lxfer_adv_rx
    add     a2, a2, a6
.Lxfer_adv_rx:
    beqz    a3, .Lxfer_adv_cnt
    add     a3, a3, a6
.Lxfer_adv_cnt:
    sub     a4, a4, a6
    j       .Lxfer_chunk

.Lxfer_done:
    /* FIX #46: Explicit SPI bus flush (wait SPI_USR == 0 + memw) before NSS deassert */
.Lxfer_flush:
    l32i    a8, a5, SPI_CMD_OFF
    bbsi    a8, 24, .Lxfer_flush
    memw

    /* Deassert NSS HIGH */
    movi    a5, g_board_desc
    l8ui    a10, a5, BDESC_RADIO_NSS
    movi    a11, 1
    call8   hal_gpio_write

    /* Flush APB GPIO write and hold NSS HIGH >= 3 us (SX1262 t_NSS_BUSY <= 600 ns)
     * so back-to-back SPI commands at 160/240 MHz cannot observe stale BUSY=0. */
    movi    a4, GPIO_BASE
    l32i    a8, a4, GPIO_IN_OFF
    memw
    movi    a8, 360                 /* 360 * >=2 cycles >= 3.0 us @ 240 MHz / 4.5 us @ 160 MHz */
.Lxfer_cs_hold:
    addi    a8, a8, -1
    bnez    a8, .Lxfer_cs_hold

.Lxfer_ret:
    retw.n
    .size hal_spi_xfer, .-hal_spi_xfer


/* ----------------------------------------------------------------------------
 * Radio Control & Heltec V4 FEM (GC1109 / KCT8103L) Callbacks
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_radio_reset
    .type hal_radio_reset, @function
hal_radio_reset:
    entry   sp, 32
    movi    a4, g_board_desc
    l8ui    a10, a4, BDESC_RADIO_RST
    mov     a11, a2
    call8   hal_gpio_write
    retw.n
    .size hal_radio_reset, .-hal_radio_reset

    .align 4
    .global hal_radio_busy
    .type hal_radio_busy, @function
hal_radio_busy:
    entry   sp, 32
    movi    a4, g_board_desc
    l8ui    a10, a4, BDESC_RADIO_BUSY
    call8   hal_gpio_read
    mov     a2, a10
    retw.n
    .size hal_radio_busy, .-hal_radio_busy

    .align 4
    .global hal_radio_irq
    .type hal_radio_irq, @function
hal_radio_irq:
    entry   sp, 32
    movi    a4, g_board_desc
    l8ui    a10, a4, BDESC_RADIO_DIO_IRQ
    movi    a8, 0xFF
    beq     a10, a8, .Lri_always
    call8   hal_gpio_read
    mov     a2, a10
    retw.n
.Lri_always:
    movi    a2, 1
    retw.n
    .size hal_radio_irq, .-hal_radio_irq

/* void hal_radio_fem_init(void): powers LDO, detects GC1109 vs KCT8103L, sets RX */
    .align 4
    .global hal_radio_fem_init
    .type hal_radio_fem_init, @function
hal_radio_fem_init:
    entry   sp, 32
    movi    a4, g_board_desc
    l8ui    a5, a4, BDESC_FEM_PWR
    movi    a8, 0xFF
    beq     a5, a8, .Lfemi_none

    /* Enable FEM LDO (GPIO7 HIGH) BEFORE releasing its deep-sleep pad hold in
     * RTC_CNTL_PAD_HOLD_REG (0x600080D8) via hal_gpio_set_output (glitchless wake,
     * matching LoRaFEMControl.cpp:10-12), then wait 2 ms to settle. */
    mov     a10, a5
    movi    a11, 1
    call8   hal_gpio_write
    mov     a10, a5
    call8   hal_gpio_set_output
    movi    a10, 2
    call8   hal_delay_ms

    /* Probe FEM CSD (GPIO2) idle pull: LOW=GC1109(0), HIGH=KCT8103L(1).
     * hal_gpio_set_input() de-inits RTC_IO and clears GPIO2 pad hold in 0x600080D8
     * before reading! When BDESC_FEM_CPS == 0xFF (Heltec V4 R8, GPIO46 is TX LED),
     * skip probing and force g_fem_kind=1 (KCT8103L). */
    l8ui    a6, a4, BDESC_FEM_CSD
    l8ui    a8, a4, BDESC_FEM_CPS
    movi    a9, 0xFF
    beq     a8, a9, .Lfemi_kct_only
    mov     a10, a6
    movi    a11, 0
    call8   hal_gpio_set_input
    movi    a10, 2
    call8   hal_delay_ms
    mov     a10, a6
    call8   hal_gpio_read
    mov     a7, a10                 /* a7 = fem_kind */
    j       .Lfemi_store_kind
.Lfemi_kct_only:
    movi    a7, 1
.Lfemi_store_kind:
    movi    a8, g_fem_kind
    s32i    a7, a8, 0

    /* Drive CSD HIGH (FEM enabled); hal_gpio_set_output releases any R8 hold glitchlessly */
    mov     a10, a6
    movi    a11, 1
    call8   hal_gpio_write
    mov     a10, a6
    call8   hal_gpio_set_output

    /* Configure control pin: GC1109 CPS=46 LOW for RX, or KCT8103L CTX=5 (!g_fem_lna_en).
     * Pre-write safe RX level before hal_gpio_set_output releases any CTX pad hold. */
    l8ui    a5, a4, BDESC_FEM_CPS
    movi    a11, 0
    beqz    a7, .Lfemi_ctl
    l8ui    a5, a4, BDESC_FEM_CTX
    movi    a8, g_fem_lna_en
    l32i    a8, a8, 0
    bnez    a8, .Lfemi_ctl
    movi    a11, 1
.Lfemi_ctl:
    mov     a10, a5
    call8   hal_gpio_write
    mov     a10, a5
    call8   hal_gpio_set_output

    /* On V4.2 (GC1109), also release any stale deep-sleep pad hold on unused FEM_CTX */
    bnez    a7, .Lfemi_none
    l8ui    a10, a4, BDESC_FEM_CTX
    call8   _s3_rtcio_unhold_pin

.Lfemi_none:
    retw.n
    .size hal_radio_fem_init, .-hal_radio_fem_init

/* void hal_radio_fem_mode(u32 mode): 0=off, 1=rx, 2=tx */
    .align 4
    .global hal_radio_fem_mode
    .type hal_radio_fem_mode, @function
hal_radio_fem_mode:
    entry   sp, 32
    movi    a4, g_board_desc
    l8ui    a5, a4, BDESC_FEM_CSD
    movi    a8, 0xFF
    beq     a5, a8, .Lfemm_done

    movi    a8, g_fem_kind
    l32i    a7, a8, 0
    l8ui    a6, a4, BDESC_FEM_CPS
    movi    a8, 0xFF
    beq     a6, a8, .Lfemm_kct
    beqz    a7, .Lfemm_switch
.Lfemm_kct:
    l8ui    a6, a4, BDESC_FEM_CTX
    movi    a7, 1

.Lfemm_switch:
    beqz    a2, .Lfemm_off
    movi    a8, 2
    beq     a2, a8, .Lfemm_tx

    /* RX mode (1): CSD=1; GC1109 CPS=0; KCT8103L CTX=(g_fem_lna_en ? 0 : 1) */
    mov     a10, a5
    movi    a11, 1
    call8   hal_gpio_write
    movi    a11, 0
    beqz    a7, .Lfemm_rx_ctl
    movi    a8, g_fem_lna_en
    l32i    a8, a8, 0
    bnez    a8, .Lfemm_rx_ctl
    movi    a11, 1
.Lfemm_rx_ctl:
    mov     a10, a6
    call8   hal_gpio_write
    retw.n

.Lfemm_tx:
    /* TX mode (2): CSD=1, CTL=1 */
    mov     a10, a5
    movi    a11, 1
    call8   hal_gpio_write
    mov     a10, a6
    movi    a11, 1
    call8   hal_gpio_write
    retw.n

.Lfemm_off:
    mov     a10, a5
    movi    a11, 0
    call8   hal_gpio_write
    mov     a10, a6
    movi    a11, 0
    call8   hal_gpio_write

.Lfemm_done:
    retw.n
    .size hal_radio_fem_mode, .-hal_radio_fem_mode
