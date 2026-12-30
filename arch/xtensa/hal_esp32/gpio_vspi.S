/* ============================================================================
 * MeshCore Pure Xtensa LX6 Assembly — Classic ESP32 GPIO, IO_MUX, Shared VSPI
 * (SPI3) & EByte E22 TXEN/RXEN FEM HAL
 *
 * Registers verified against ESP-IDF components/soc/esp32/register/soc/:
 *   DPORT   = 0x3FF00000 (PERIP_CLK_EN +0x0C0, PERIP_RST_EN +0x0C4, SPI3=BIT(16))
 *   GPIO    = 0x3FF44000 (FUNC_IN_SEL +0x130, FUNC_OUT_SEL +0x530)
 *   RTC_IO  = 0x3FF48400 (SENSOR_PADS +0x7C, PAD_DAC1 +0x84, PAD_DAC2 +0x88,
 *                         XTAL_32K_PAD +0x8C, TOUCH_PAD0..7 +0x94..+0xB0)
 *   IO_MUX  = 0x3FF49000 (non-linear 40-pin offset LUT; PIN_FUNC_GPIO = 2)
 *   VSPI    = 0x3FF65000 (SPI3: CMD +0x00 BIT(18)=USR, CTRL +0x08, CLOCK +0x18,
 *                         USER +0x1C, MOSI_DLEN +0x28, MISO_DLEN +0x2C,
 *                         PIN +0x34, SLAVE +0x38, W0 +0x80)
 *
 * Shared SPI bus arbitration (M5Stack Core Basic + E22):
 *   SCK=18, MISO=19, MOSI=23 are shared by SX1262 (NSS=26) and ILI9342C (CS=14).
 *   hal_spi_xfer() deasserts TFT CS HIGH before asserting SX1262 NSS LOW (8 MHz).
 *   esp32_vspi_tx_buf() deasserts SX1262 NSS HIGH before TFT bursts (20 MHz).
 *
 * Windowed ABI, dc232b + ESP32 LX6 compatible (ZERO muluh/mulsh/quou/remu/salt).
 * ============================================================================ */

#include "board_desc_consts.inc"

.equ DPORT_PERIP_CLK_EN_REG,    0x3FF000C0
.equ DPORT_PERIP_RST_EN_REG,    0x3FF000C4
.equ DPORT_SPI3_BIT,            (1 << 16)

.equ GPIO_BASE,                 0x3FF44000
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
.equ GPIO_FUNC_IN_SEL_OFF,      0x0130
.equ GPIO_FUNC_OUT_SEL_OFF,     0x0530

.equ RTCIO_BASE,                0x3FF48400
.equ RTCIO_SENSOR_PADS_OFF,     0x7C
.equ RTCIO_PAD_DAC1_OFF,        0x84
.equ RTCIO_PAD_DAC2_OFF,        0x88
.equ RTCIO_XTAL_32K_PAD_OFF,    0x8C
.equ RTCIO_TOUCH_PAD0_OFF,      0x94

.equ IO_MUX_BASE,               0x3FF49000
/* Classic ESP32 IO_MUX bits: MCU_SEL=2 (GPIO, bits 14:12 -> 0x2000) | FUN_DRV=2 (0x0800) */
.equ IOMUX_GPIO_OUT_VAL,        0x00002800
/* MCU_SEL=2 (0x2000) | FUN_IE=1 (0x0200) */
.equ IOMUX_GPIO_IN_VAL,         0x00002200
.equ IOMUX_FUN_PU_BIT,          0x00000100
.equ IOMUX_FUN_PD_BIT,          0x00000080

/* Classic ESP32 GPIO Matrix signal numbers */
.equ SIG_VSPICLK_OUT,           63
.equ SIG_VSPIQ_IN,              64
.equ SIG_VSPID_OUT,             65
.equ SIG_GPIO_OUT_SIMPLE,       256

/* Classic ESP32 VSPI (SPI3) register offsets */
.equ VSPI_BASE,                 0x3FF65000
.equ SPI_CMD_OFF,               0x00
.equ SPI_CTRL_OFF,              0x08
.equ SPI_CLOCK_OFF,             0x18
.equ SPI_USER_OFF,              0x1C
.equ SPI_USER1_OFF,             0x20
.equ SPI_USER2_OFF,             0x24
.equ SPI_MOSI_DLEN_OFF,         0x28
.equ SPI_MISO_DLEN_OFF,         0x2C
.equ SPI_PIN_OFF,               0x34
.equ SPI_SLAVE_OFF,             0x38
.equ SPI_W0_OFF,                0x80

/* 80 MHz APB / 10 = 8 MHz (SX1262): clkcnt_N=9, H=4, L=9 */
.equ VSPI_CLK_8MHZ,             ((9 << 12) | (4 << 6) | 9)
/* 80 MHz APB / 4 = 20 MHz (ILI9342C TFT): clkcnt_N=3, H=1, L=3 */
.equ VSPI_CLK_20MHZ,            ((3 << 12) | (1 << 6) | 3)

    .section .rodata
    .align 4
/* Exact Classic ESP32 IO_MUX register offsets for GPIO 0..39 (0 = invalid pin) */
.Lesp32_iomux_off:
    .byte 0x44, 0x88, 0x40, 0x84, 0x48, 0x6C, 0x60, 0x64   /* GPIO  0.. 7 */
    .byte 0x68, 0x54, 0x58, 0x5C, 0x34, 0x38, 0x30, 0x3C   /* GPIO  8..15 */
    .byte 0x4C, 0x50, 0x70, 0x74, 0x78, 0x7C, 0x80, 0x8C   /* GPIO 16..23 */
    .byte 0x90, 0x24, 0x28, 0x2C, 0x00, 0x00, 0x00, 0x00   /* GPIO 24..31 */
    .byte 0x1C, 0x20, 0x14, 0x18, 0x04, 0x08, 0x0C, 0x10   /* GPIO 32..39 */

    .bss
    .align 4
    .global g_fem_kind
g_fem_kind:     .space 4
    .data
    .align 4
    .global g_fem_lna_en
g_fem_lna_en:   .word 0

    .text

/* ----------------------------------------------------------------------------
 * Internal helper: u32 _esp32_iomux_addr(u32 pin) -> IO_MUX reg addr or 0
 * ---------------------------------------------------------------------------- */
    .section .text._esp32_iomux_addr, "ax", @progbits
    .align 4
    .literal_position
    .type _esp32_iomux_addr, @function
_esp32_iomux_addr:
    entry   sp, 16
    movi    a8, 40
    bgeu    a2, a8, .Liomux_bad
    movi    a8, .Lesp32_iomux_off
    add     a8, a8, a2
    l8ui    a9, a8, 0
    beqz    a9, .Liomux_bad
    movi    a8, IO_MUX_BASE
    add     a2, a8, a9
    retw.n
.Liomux_bad:
    movi    a2, 0
    retw.n
    .size _esp32_iomux_addr, .-_esp32_iomux_addr


/* ----------------------------------------------------------------------------
 * Internal helper: void _esp32_rtcio_digital_all(void)
 *   Disconnects DAC1/2 (GPIO25/26), XTAL_32K (GPIO32/33), SENSOR_PADS (GPIO34..39),
 *   and TOUCH_PAD0..7 (GPIO4/0/2/15/13/12/14/27) from RTC analog mux so all
 *   board GPIOs work cleanly in digital mode.
 * ---------------------------------------------------------------------------- */
    .section .text._esp32_rtcio_digital_all, "ax", @progbits
    .align 4
    .literal_position
    .global _esp32_rtcio_digital_all
    .type _esp32_rtcio_digital_all, @function
_esp32_rtcio_digital_all:
    entry   sp, 16
    movi    a4, RTCIO_BASE

    /* Clear SENSOR_PADS MUX_SEL bits 29..24 (GPIO34..39) */
    l32i    a5, a4, RTCIO_SENSOR_PADS_OFF
    movi    a6, ~(0x3F << 24)
    and     a5, a5, a6
    s32i    a5, a4, RTCIO_SENSOR_PADS_OFF

    /* Clear DAC1 (GPIO25) & DAC2 (GPIO26) XPD_DAC(18) + MUX_SEL(17) */
    movi    a6, ~((1 << 18) | (1 << 17))
    l32i    a5, a4, RTCIO_PAD_DAC1_OFF
    and     a5, a5, a6
    s32i    a5, a4, RTCIO_PAD_DAC1_OFF
    l32i    a5, a4, RTCIO_PAD_DAC2_OFF
    and     a5, a5, a6
    s32i    a5, a4, RTCIO_PAD_DAC2_OFF

    /* Clear XTAL_32K (GPIO32/33) X32N_MUX_SEL(18) + X32P_MUX_SEL(17) */
    l32i    a5, a4, RTCIO_XTAL_32K_PAD_OFF
    and     a5, a5, a6
    s32i    a5, a4, RTCIO_XTAL_32K_PAD_OFF

    /* Clear TOUCH_PAD0..7 MUX_SEL(19) */
    movi    a6, ~(1 << 19)
    addi    a7, a4, RTCIO_TOUCH_PAD0_OFF
    movi    a8, 8
1:
    l32i    a5, a7, 0
    and     a5, a5, a6
    s32i    a5, a7, 0
    addi    a7, a7, 4
    addi    a8, a8, -1
    bnez    a8, 1b

    memw
    retw.n
    .size _esp32_rtcio_digital_all, .-_esp32_rtcio_digital_all


/* ----------------------------------------------------------------------------
 * void hal_gpio_set_output(u32 pin)
 *   GPIO 34..39 are input-only on classic ESP32; silently ignored.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_gpio_set_output, "ax", @progbits
    .align 4
    .literal_position
    .global hal_gpio_set_output
    .type hal_gpio_set_output, @function
hal_gpio_set_output:
    entry   sp, 32
    movi    a8, 34
    bgeu    a2, a8, .Lgo_done
    mov     a10, a2
    call8   _esp32_iomux_addr
    beqz    a10, .Lgo_done
    movi    a9, IOMUX_GPIO_OUT_VAL
    s32i    a9, a10, 0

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
    retw.n
.Lgo_hi:
    addi    a10, a2, -32
    movi    a9, 1
    ssl     a10
    sll     a9, a9
    s32i    a9, a8, GPIO_ENABLE1_W1TS_OFF
    memw
.Lgo_done:
    retw.n
    .size hal_gpio_set_output, .-hal_gpio_set_output


/* ----------------------------------------------------------------------------
 * void hal_gpio_set_input(u32 pin, u32 pullup)
 *   pullup: 0=none, 1=pullup (for GPIO0..33; GPIO34..39 have no internal pulls)
 * ---------------------------------------------------------------------------- */
    .section .text.hal_gpio_set_input, "ax", @progbits
    .align 4
    .literal_position
    .global hal_gpio_set_input
    .type hal_gpio_set_input, @function
hal_gpio_set_input:
    entry   sp, 32
    mov     a10, a2
    call8   _esp32_iomux_addr
    beqz    a10, .Lgi_done
    movi    a9, IOMUX_GPIO_IN_VAL
    beqz    a3, .Lgi_nopu
    movi    a8, 34
    bgeu    a2, a8, .Lgi_nopu
    movi    a8, IOMUX_FUN_PU_BIT
    or      a9, a9, a8
.Lgi_nopu:
    s32i    a9, a10, 0

    /* Disable output driver */
    movi    a8, GPIO_BASE
    movi    a9, 32
    bgeu    a2, a9, .Lgi_hi
    movi    a9, 1
    ssl     a2
    sll     a9, a9
    s32i    a9, a8, GPIO_ENABLE_W1TC_OFF
    memw
    retw.n
.Lgi_hi:
    addi    a10, a2, -32
    movi    a9, 1
    ssl     a10
    sll     a9, a9
    s32i    a9, a8, GPIO_ENABLE1_W1TC_OFF
    memw
.Lgi_done:
    retw.n
    .size hal_gpio_set_input, .-hal_gpio_set_input


/* ----------------------------------------------------------------------------
 * Unified mc_hal.h wrappers: hal_gpio_cfg_out / hal_gpio_cfg_in / write / read
 * ---------------------------------------------------------------------------- */
    .section .text.hal_gpio_cfg_out, "ax", @progbits
    .align 4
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

    .section .text.hal_gpio_cfg_in, "ax", @progbits
    .align 4
    .literal_position
    .global hal_gpio_cfg_in
    .type hal_gpio_cfg_in, @function
hal_gpio_cfg_in:
    /* a2 = pin, a3 = pull (0=none, 1=pulldown, 3=pullup) */
    entry   sp, 32
    mov     a10, a2
    call8   _esp32_iomux_addr
    beqz    a10, .Lgci_done
    movi    a9, IOMUX_GPIO_IN_VAL
    movi    a8, 34
    bgeu    a2, a8, .Lgci_wr
    movi    a8, 3
    beq     a3, a8, .Lgci_pu
    movi    a8, 1
    bne     a3, a8, .Lgci_wr
    movi    a8, IOMUX_FUN_PD_BIT
    or      a9, a9, a8
    j       .Lgci_wr
.Lgci_pu:
    movi    a8, IOMUX_FUN_PU_BIT
    or      a9, a9, a8
.Lgci_wr:
    s32i    a9, a10, 0
    movi    a8, GPIO_BASE
    movi    a9, 32
    bgeu    a2, a9, .Lgci_hi
    movi    a9, 1
    ssl     a2
    sll     a9, a9
    s32i    a9, a8, GPIO_ENABLE_W1TC_OFF
    memw
    retw.n
.Lgci_hi:
    addi    a10, a2, -32
    movi    a9, 1
    ssl     a10
    sll     a9, a9
    s32i    a9, a8, GPIO_ENABLE1_W1TC_OFF
    memw
.Lgci_done:
    retw.n
    .size hal_gpio_cfg_in, .-hal_gpio_cfg_in

    .section .text.hal_gpio_write, "ax", @progbits
    .align 4
    .literal_position
    .global hal_gpio_write
    .type hal_gpio_write, @function
hal_gpio_write:
    entry   sp, 16
    movi    a8, 34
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

    .section .text.hal_gpio_read, "ax", @progbits
    .align 4
    .literal_position
    .global hal_gpio_read
    .type hal_gpio_read, @function
hal_gpio_read:
    entry   sp, 16
    movi    a8, 40
    bgeu    a2, a8, .Lgr_zero
    movi    a8, GPIO_BASE
    movi    a9, 32
    bgeu    a2, a9, .Lgr_hi
    l32i    a9, a8, GPIO_IN_OFF
    ssr     a2
    srl     a9, a9
    extui   a2, a9, 0, 1
    retw.n
.Lgr_hi:
    addi    a10, a2, -32
    l32i    a9, a8, GPIO_IN1_OFF
    ssr     a10
    srl     a9, a9
    extui   a2, a9, 0, 1
    retw.n
.Lgr_zero:
    movi    a2, 0
    retw.n
    .size hal_gpio_read, .-hal_gpio_read

    .section .text.hal_led_set, "ax", @progbits
    .align 4
    .literal_position
    .global hal_led_set
    .type hal_led_set, @function
hal_led_set:
    entry   sp, 32
    movi    a4, g_board_desc
    l8ui    a10, a4, BDESC_LED_PIN
    movi    a8, BDESC_PIN_NONE
    beq     a10, a8, .Lled_done
    mov     a11, a2
    l32i    a8, a4, BDESC_HW_CAPS
    bbci    a8, 11, 1f              /* HW_CAP_LED_ACT_LOW */
    movi    a9, 1
    xor     a11, a11, a9
1:
    call8   hal_gpio_write
.Lled_done:
    retw.n
    .size hal_led_set, .-hal_led_set

    .section .text.hal_btn_read, "ax", @progbits
    .align 4
    .literal_position
    .global hal_btn_read
    .type hal_btn_read, @function
hal_btn_read:
    entry   sp, 32
    movi    a4, g_board_desc
    l8ui    a10, a4, BDESC_BTN_PIN
    movi    a8, BDESC_PIN_NONE
    beq     a10, a8, .Lbtn_zero
    call8   hal_gpio_read
    movi    a8, 1
    xor     a2, a10, a8             /* active-LOW -> 1=pressed */
    retw.n
.Lbtn_zero:
    movi    a2, 0
    retw.n
    .size hal_btn_read, .-hal_btn_read


/* ----------------------------------------------------------------------------
 * void hal_spi_init(void)
 *   Initializes Classic ESP32 VSPI (SPI3 @ 0x3FF65000) and radio control pins.
 *   Also ensures shared-bus TFT CS is deselected HIGH before radio init.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_spi_init, "ax", @progbits
    .align 4
    .literal_position
    .global hal_spi_init
    .type hal_spi_init, @function
hal_spi_init:
    entry   sp, 32
    movi    a4, g_board_desc

    /* Deselect shared-bus TFT CS HIGH first (if present) */
    l8ui    a10, a4, BDESC_DISP_CS
    movi    a8, BDESC_PIN_NONE
    beq     a10, a8, 1f
    movi    a11, 1
    call8   hal_gpio_cfg_out
1:
    /* Configure radio NSS (HIGH), RST (HIGH), BUSY (in), DIO1 (in) */
    l8ui    a10, a4, BDESC_RADIO_NSS
    movi    a11, 1
    call8   hal_gpio_cfg_out

    l8ui    a10, a4, BDESC_RADIO_RST
    movi    a11, 1
    call8   hal_gpio_cfg_out

    l8ui    a10, a4, BDESC_RADIO_BUSY
    movi    a11, 0
    call8   hal_gpio_set_input

    l8ui    a10, a4, BDESC_RADIO_DIO_IRQ
    movi    a8, BDESC_PIN_NONE
    beq     a10, a8, 2f
    movi    a11, 0
    call8   hal_gpio_set_input
2:
    /* Enable SPI3 (VSPI) clock & pulse reset in DPORT */
    movi    a5, DPORT_PERIP_CLK_EN_REG
    l32i    a8, a5, 0
    movi    a9, DPORT_SPI3_BIT
    or      a8, a8, a9
    s32i    a8, a5, 0
    movi    a5, DPORT_PERIP_RST_EN_REG
    l32i    a8, a5, 0
    or      a8, a8, a9
    s32i    a8, a5, 0
    memw
    movi    a10, -1
    xor     a9, a9, a10
    and     a8, a8, a9
    s32i    a8, a5, 0
    memw

    /* Configure SCK, MOSI outputs and MISO input, then route via GPIO Matrix */
    l8ui    a10, a4, BDESC_RADIO_SCK
    call8   hal_gpio_set_output
    l8ui    a5, a4, BDESC_RADIO_SCK
    movi    a8, GPIO_BASE + GPIO_FUNC_OUT_SEL_OFF
    addx4   a8, a5, a8
    movi    a9, SIG_VSPICLK_OUT
    s32i    a9, a8, 0

    l8ui    a10, a4, BDESC_RADIO_MOSI
    call8   hal_gpio_set_output
    l8ui    a5, a4, BDESC_RADIO_MOSI
    movi    a8, GPIO_BASE + GPIO_FUNC_OUT_SEL_OFF
    addx4   a8, a5, a8
    movi    a9, SIG_VSPID_OUT
    s32i    a9, a8, 0

    l8ui    a10, a4, BDESC_RADIO_MISO
    movi    a11, 0
    call8   hal_gpio_set_input
    l8ui    a5, a4, BDESC_RADIO_MISO
    movi    a8, GPIO_BASE + GPIO_FUNC_IN_SEL_OFF + (SIG_VSPIQ_IN * 4)
    movi    a9, 0x80                /* SIG_IN_SEL=1 (GPIO matrix) | pin */
    or      a9, a9, a5
    s32i    a9, a8, 0

    /* Configure VSPI (SPI3): Mode 0, MSB first, software CS, full-duplex, 8 MHz */
    movi    a5, VSPI_BASE
    movi    a8, 0
    s32i    a8, a5, SPI_CTRL_OFF
    s32i    a8, a5, SPI_SLAVE_OFF
    s32i    a8, a5, SPI_USER1_OFF
    s32i    a8, a5, SPI_USER2_OFF
    movi    a8, 0x0000001F          /* CS0/1/2_DIS=1, CK_IDLE_EDGE=0 */
    s32i    a8, a5, SPI_PIN_OFF
    movi    a8, VSPI_CLK_8MHZ
    s32i    a8, a5, SPI_CLOCK_OFF
    movi    a8, 0x18000001          /* USR_MISO(28) | USR_MOSI(27) | DOUTDIN(0) */
    s32i    a8, a5, SPI_USER_OFF
    memw

    retw.n
    .size hal_spi_init, .-hal_spi_init


/* ----------------------------------------------------------------------------
 * void hal_spi_xfer(const u8 *tx, u8 *rx, u32 len)
 *   Full-duplex VSPI transfer for SX1262 (8 MHz, NSS active-LOW, TFT CS HIGH).
 *   Register map: a2=tx, a3=rx, a4=rem, a5=VSPI_BASE, a6=chunk_len.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_spi_xfer, "ax", @progbits
    .align 4
    .literal_position
    .global hal_spi_xfer
    .type hal_spi_xfer, @function
hal_spi_xfer:
    entry   sp, 32
    beqz    a4, .Lxfer_ret

    /* Ensure shared-bus TFT CS is HIGH before asserting radio NSS LOW */
    movi    a7, g_board_desc
    l8ui    a10, a7, BDESC_DISP_CS
    movi    a8, BDESC_PIN_NONE
    beq     a10, a8, 1f
    movi    a11, 1
    call8   hal_gpio_write
1:
    /* Set 8 MHz clock & full-duplex mode */
    movi    a5, VSPI_BASE
    movi    a8, VSPI_CLK_8MHZ
    s32i    a8, a5, SPI_CLOCK_OFF
    movi    a8, 0x18000001          /* USR_MISO | USR_MOSI | DOUTDIN */
    s32i    a8, a5, SPI_USER_OFF
    memw

    /* Assert radio NSS LOW */
    l8ui    a10, a7, BDESC_RADIO_NSS
    movi    a11, 0
    call8   hal_gpio_write

.Lxfer_chunk:
    beqz    a4, .Lxfer_done
    mov     a6, a4
    movi    a8, 64
    bltu    a6, a8, 2f
    mov     a6, a8
2:
    /* Pack up to 64 TX bytes into SPI_W0..SPI_W15 (+0x80) */
    addi    a9, a5, SPI_W0_OFF
    movi    a10, 0
.Lxfer_pack:
    bgeu    a10, a6, .Lxfer_go
    movi    a11, 0
    beqz    a2, .Lxfer_wstore
    movi    a12, 0
.Lxfer_bpack:
    add     a13, a10, a12
    bgeu    a13, a6, .Lxfer_wstore
    add     a14, a2, a13
    l8ui    a14, a14, 0
    slli    a15, a12, 3
    ssl     a15
    sll     a14, a14
    or      a11, a11, a14
    addi    a12, a12, 1
    movi    a15, 4
    bltu    a12, a15, .Lxfer_bpack
.Lxfer_wstore:
    s32i    a11, a9, 0
    addi    a9, a9, 4
    addi    a10, a10, 4
    j       .Lxfer_pack

.Lxfer_go:
    slli    a8, a6, 3
    addi    a8, a8, -1              /* bit_len - 1 */
    s32i    a8, a5, SPI_MOSI_DLEN_OFF
    s32i    a8, a5, SPI_MISO_DLEN_OFF
    memw
    movi    a8, (1 << 18)           /* SPI_USR */
    s32i    a8, a5, SPI_CMD_OFF
    memw
.Lxfer_wait:
    l32i    a8, a5, SPI_CMD_OFF
    bbsi    a8, 18, .Lxfer_wait

    /* Unpack RX bytes if rx != NULL */
    beqz    a3, .Lxfer_adv
    addi    a9, a5, SPI_W0_OFF
    movi    a10, 0
.Lxfer_unpack:
    bgeu    a10, a6, .Lxfer_adv
    l32i    a11, a9, 0
    addi    a9, a9, 4
    movi    a12, 0
.Lxfer_bunpack:
    add     a13, a10, a12
    bgeu    a13, a6, .Lxfer_unext
    add     a14, a3, a13
    s8i     a11, a14, 0
    srli    a11, a11, 8
    addi    a12, a12, 1
    movi    a15, 4
    bltu    a12, a15, .Lxfer_bunpack
.Lxfer_unext:
    addi    a10, a10, 4
    j       .Lxfer_unpack

.Lxfer_adv:
    beqz    a2, 3f
    add     a2, a2, a6
3:
    beqz    a3, 4f
    add     a3, a3, a6
4:
    sub     a4, a4, a6
    j       .Lxfer_chunk

.Lxfer_done:
    /* Wait SPI_USR idle + memw before deasserting NSS */
.Lxfer_flush:
    l32i    a8, a5, SPI_CMD_OFF
    bbsi    a8, 18, .Lxfer_flush
    memw
    l8ui    a10, a7, BDESC_RADIO_NSS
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
 * void esp32_vspi_tx_buf(const u8 *buf, u32 len)
 *   Fast TX-only VSPI burst (20 MHz) for shared-bus TFT (caller controls TFT CS/DC).
 *   Guarantees radio NSS is HIGH before driving the shared clock/MOSI lines.
 * ---------------------------------------------------------------------------- */
    .section .text.esp32_vspi_tx_buf, "ax", @progbits
    .align 4
    .literal_position
    .global esp32_vspi_tx_buf
    .type esp32_vspi_tx_buf, @function
esp32_vspi_tx_buf:
    entry   sp, 32
    beqz    a3, .Lvtx_done

    /* Ensure SX1262 NSS is HIGH */
    movi    a7, g_board_desc
    l8ui    a10, a7, BDESC_RADIO_NSS
    movi    a11, 1
    call8   hal_gpio_write

    movi    a5, VSPI_BASE
    movi    a8, VSPI_CLK_20MHZ
    s32i    a8, a5, SPI_CLOCK_OFF
    movi    a8, (1 << 27)           /* SPI_USR_MOSI only */
    s32i    a8, a5, SPI_USER_OFF
    memw

.Lvtx_chunk:
    beqz    a3, .Lvtx_done
    mov     a6, a3
    movi    a8, 64
    bltu    a6, a8, 1f
    mov     a6, a8
1:
    addi    a9, a5, SPI_W0_OFF
    movi    a10, 0
.Lvtx_pack:
    bgeu    a10, a6, .Lvtx_go
    movi    a11, 0
    movi    a12, 0
.Lvtx_bpack:
    add     a13, a10, a12
    bgeu    a13, a6, .Lvtx_wstore
    add     a14, a2, a13
    l8ui    a14, a14, 0
    slli    a15, a12, 3
    ssl     a15
    sll     a14, a14
    or      a11, a11, a14
    addi    a12, a12, 1
    movi    a15, 4
    bltu    a12, a15, .Lvtx_bpack
.Lvtx_wstore:
    s32i    a11, a9, 0
    addi    a9, a9, 4
    addi    a10, a10, 4
    j       .Lvtx_pack

.Lvtx_go:
    slli    a8, a6, 3
    addi    a8, a8, -1
    s32i    a8, a5, SPI_MOSI_DLEN_OFF
    memw
    movi    a8, (1 << 18)           /* SPI_USR */
    s32i    a8, a5, SPI_CMD_OFF
    memw
.Lvtx_wait:
    l32i    a8, a5, SPI_CMD_OFF
    bbsi    a8, 18, .Lvtx_wait

    add     a2, a2, a6
    sub     a3, a3, a6
    j       .Lvtx_chunk

.Lvtx_done:
    retw.n
    .size esp32_vspi_tx_buf, .-esp32_vspi_tx_buf


/* ----------------------------------------------------------------------------
 * Radio Control & EByte E22 Separate TXEN/RXEN FEM Callbacks
 *   BDESC_RADIO_RXEN -> E22 RXEN (GPIO2 on M5Stack E22)
 *   BDESC_FEM_CTX    -> E22 TXEN (GPIO5 on M5Stack E22)
 * ---------------------------------------------------------------------------- */
    .section .text.hal_radio_reset, "ax", @progbits
    .align 4
    .literal_position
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

    .section .text.hal_radio_busy, "ax", @progbits
    .align 4
    .literal_position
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

    .section .text.hal_radio_irq, "ax", @progbits
    .align 4
    .literal_position
    .global hal_radio_irq
    .type hal_radio_irq, @function
hal_radio_irq:
    entry   sp, 32
    movi    a4, g_board_desc
    l8ui    a10, a4, BDESC_RADIO_DIO_IRQ
    movi    a8, BDESC_PIN_NONE
    beq     a10, a8, .Lri_always
    call8   hal_gpio_read
    mov     a2, a10
    retw.n
.Lri_always:
    movi    a2, 1
    retw.n
    .size hal_radio_irq, .-hal_radio_irq

    .section .text.hal_radio_fem_init, "ax", @progbits
    .align 4
    .literal_position
    .global hal_radio_fem_init
    .type hal_radio_fem_init, @function
hal_radio_fem_init:
    entry   sp, 32
    movi    a4, g_board_desc
    movi    a8, BDESC_PIN_NONE

    l8ui    a10, a4, BDESC_FEM_CTX          /* E22 TXEN */
    beq     a10, a8, 1f
    movi    a11, 0
    call8   hal_gpio_cfg_out
1:
    l8ui    a10, a4, BDESC_RADIO_RXEN       /* E22 RXEN */
    beq     a10, a8, 2f
    movi    a11, 0
    call8   hal_gpio_cfg_out
2:
    movi    a10, 1                          /* default to RX mode */
    call8   hal_radio_fem_mode
    retw.n
    .size hal_radio_fem_init, .-hal_radio_fem_init

    .section .text.hal_radio_fem_mode, "ax", @progbits
    .align 4
    .literal_position
    .global hal_radio_fem_mode
    .type hal_radio_fem_mode, @function
hal_radio_fem_mode:
    /* a2: 0=off (TXEN=0, RXEN=0), 1=RX (TXEN=0, RXEN=1), 2=TX (RXEN=0, TXEN=1) */
    entry   sp, 32
    movi    a4, g_board_desc
    l8ui    a5, a4, BDESC_FEM_CTX           /* TXEN */
    l8ui    a6, a4, BDESC_RADIO_RXEN        /* RXEN */
    movi    a7, BDESC_PIN_NONE

    beqz    a2, .Lfem_off
    movi    a8, 2
    beq     a2, a8, .Lfem_tx

    /* Mode 1 (RX): break-before-make TXEN=0, then RXEN=1 */
    beq     a5, a7, 1f
    mov     a10, a5
    movi    a11, 0
    call8   hal_gpio_write
1:
    beq     a6, a7, .Lfem_done
    mov     a10, a6
    movi    a11, 1
    call8   hal_gpio_write
    retw.n

.Lfem_tx:
    /* Mode 2 (TX): break-before-make RXEN=0, then TXEN=1 */
    beq     a6, a7, 2f
    mov     a10, a6
    movi    a11, 0
    call8   hal_gpio_write
2:
    beq     a5, a7, .Lfem_done
    mov     a10, a5
    movi    a11, 1
    call8   hal_gpio_write
    retw.n

.Lfem_off:
    beq     a5, a7, 3f
    mov     a10, a5
    movi    a11, 0
    call8   hal_gpio_write
3:
    beq     a6, a7, .Lfem_done
    mov     a10, a6
    movi    a11, 0
    call8   hal_gpio_write
.Lfem_done:
    retw.n
    .size hal_radio_fem_mode, .-hal_radio_fem_mode
