/* ============================================================================
 * MeshCore Pure Xtensa LX7 Assembly — ESP32-S3 Display HAL
 * Supports BOTH:
 *   - I2C0 (0x60013000) SSD1306 128x64 OLED (Heltec V4, Heltec V3, T3-S3)
 *   - SPI 250x122 E-Paper (Heltec Wireless Paper): auto-detects both
 *     Fitipower LCMEN2R13EFC1 (V1.1, BUSY=LOW) and Solomon SSD1682 (V1.1.1+,
 *     BUSY=HIGH), rendering native 250x122 landscape UI (mode=4) rotated 270 deg.
 * Windowed ABI, dc232b + ESP32-S3 compatible.
 * ============================================================================ */

#include "meshcore_consts.inc"
#include "board_desc_consts.inc"

#if defined(TARGET_BOARD_HELTEC_PAPER)
#  define XTS_DISP_HAS_OLED 0
#  define XTS_DISP_HAS_EPD  1
#elif defined(TARGET_BOARD_HELTEC_V3) || defined(TARGET_BOARD_HELTEC_V4) || defined(TARGET_BOARD_HELTEC_V4_R8) || defined(TARGET_BOARD_T3S3)
#  define XTS_DISP_HAS_OLED 1
#  define XTS_DISP_HAS_EPD  0
#else
#  define XTS_DISP_HAS_OLED 1
#  define XTS_DISP_HAS_EPD  1
#endif

    .weak mc_ui_render_last_band
    .weak hal_wdt_feed
    .weak hal_ble_poll
    .weak g_s3_ble_running
    .weak g_esp_sim_flash_ptr

.equ I2C0_BASE,                 0x60013000
.equ I2C_SCL_LOW_OFF,           0x00
.equ I2C_CTR_OFF,               0x04
.equ I2C_SR_OFF,                0x08
.equ I2C_TO_OFF,                0x0C
.equ I2C_FIFO_CONF_OFF,         0x18
.equ I2C_DATA_OFF,              0x1C
.equ I2C_INT_RAW_OFF,           0x20
.equ I2C_INT_CLR_OFF,           0x24
.equ I2C_SDA_HOLD_OFF,          0x30
.equ I2C_SDA_SAMPLE_OFF,        0x34
.equ I2C_SCL_HIGH_OFF,          0x38
.equ I2C_SCL_START_OFF,         0x40
.equ I2C_SCL_RSTART_OFF,        0x44
.equ I2C_SCL_STOP_HOLD_OFF,     0x48
.equ I2C_SCL_STOP_SETUP_OFF,    0x4C
.equ I2C_FILTER_CFG_OFF,        0x50
.equ I2C_CLK_CONF_OFF,          0x54
.equ I2C_COMD0_OFF,             0x58
.equ I2C_COMD1_OFF,             0x5C
.equ I2C_COMD2_OFF,             0x60
.equ I2C_COMD3_OFF,             0x64
.equ I2C_SCL_ST_TO_OFF,         0x78
.equ I2C_SCL_MAIN_ST_TO_OFF,    0x7C

/* ESP32-S3 I2C_CTR_REG: ARBITRATION_EN(9) | CLK_EN(8) | MS_MODE(4) | RX_FULL_ACK_LEVEL(3) |
 * SCL_FORCE_OUT(1)=1 (open-drain) | SDA_FORCE_OUT(0)=1 (open-drain). */
.equ I2C_CTR_MASTER_VAL,        0x031B
/* ESP32-S3 I2C_COMD opcodes (bits 13:11): WRITE=1, STOP=2, READ=3, END=4, RSTART=6 */
.equ I2C_CMD_RSTART,            (6 << 11)
.equ I2C_CMD_WRITE_ACK,         ((1 << 11) | (1 << 8))
.equ I2C_CMD_STOP,              (2 << 11)
/* ESP32-S3 I2C_INT_RAW completion & error masks */
.equ I2C_INT_DONE_MASK,         0x65A0  /* TRANS_COMPLETE(7)|NACK(10)|TO(8)|ARB(5)|SCL_ST_TO(13)|SCL_MAIN_ST_TO(14) */
.equ I2C_INT_FAULT_MASK,        0x6120  /* TO(8)|ARB(5)|SCL_ST_TO(13)|SCL_MAIN_ST_TO(14) (excludes ordinary NACK) */

/* g_xt_disp_state values:
 *   0 = cold / uninitialized / faulted / EPD deep-slept (needs hal_display_init)
 *   1 = awake & Display ON (0xAF sent; hash dedup active)
 *   2 = initialized & sleeping via 0xAE (VEXT still ON, GDDRAM intact -> fast 0xAF wake) */
.equ DISP_ST_COLD,              0
.equ DISP_ST_AWAKE,             1
.equ DISP_ST_SLEEP,             2

.equ GPIO_BASE,                 0x60004000
.equ IO_MUX_BASE,               0x60009000
.equ SYSTEM_BASE,               0x600C0000
.equ SIG_I2C0_SCL,              89
.equ SIG_I2C0_SDA,              90

.equ SSD1306_I2C_ADDR_W_DEF,    0x78    /* fallback 0x3C << 1 if BDESC_DISP_I2C_ADDR == 0 */


    .section .rodata
    .align 4
#if XTS_DISP_HAS_OLED
/* FIX #20: Keep Display OFF (0xAE) during init; clear GDDRAM BEFORE Display ON (0xAF)! */
.Lssd1306_init_seq:
    .byte 0xAE                      /* Display OFF */
    .byte 0xD5, 0x80                /* Clock divide */
    .byte 0xA8, 0x3F                /* Multiplex 1/64 */
    .byte 0xD3, 0x00                /* Display offset 0 */
    .byte 0x40                      /* Start line 0 */
    .byte 0x8D, 0x14                /* Internal charge pump ON */
    .byte 0x20, 0x00                /* Horizontal addressing mode */
    .byte 0xA1                      /* Segment remap */
    .byte 0xC8                      /* COM scan dec */
    .byte 0xDA, 0x12                /* COM pins 128x64 */
    .byte 0x81, 0xCF                /* Contrast 0xCF */
    .byte 0xD9, 0xF1                /* Pre-charge 0xF1 */
    .byte 0xDB, 0x40                /* VCOMH deselect */
    .byte 0xA4                      /* Resume RAM display */
    .byte 0xA6                      /* Normal display */
.equ SSD1306_INIT_LEN, 24

.Lssd1306_full_win:
    .byte 0x21, 0x00, 0x7F          /* Column addr 0..127 */
    .byte 0x22, 0x00, 0x07          /* Page addr 0..7 */
.Lssd1306_disp_on:
    .byte 0xAF                      /* Display ON (sent AFTER GDDRAM clear!) */
.Lssd1306_zero16:
    .byte 0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0
#endif /* XTS_DISP_HAS_OLED */

#if XTS_DISP_HAS_EPD
/* E-Paper static command payload tables (Fitipower FC1 & Solomon SSD1682) */
.Lepd_fc1_00:   .byte 0xDF
.Lepd_fc1_50:   .byte 0xB7
.Lepd_fc1_00f:  .byte 0xFF
.Lepd_fc1_50f:  .byte 0xD7
.Lepd_fc1_slp:  .byte 0xA5
.Lepd_s82_01:   .byte 249, 0x00
.Lepd_s82_18:   .byte 0x80
.Lepd_s82_37:   .byte 0x00, 0x80, 0x03, 0x0E
.Lepd_s82_3c:   .byte 0x01
.Lepd_s82_3cf:  .byte 0x80
.Lepd_s82_11:   .byte 0x03
.Lepd_s82_44:   .byte 0x00, 0x0F
.Lepd_s82_45:   .byte 0x00, 249
.Lepd_s82_00:   .byte 0x00
.Lepd_s82_b1:   .byte 0xB1
.Lepd_s82_b9:   .byte 0xB9
.Lepd_s82_c7:   .byte 0xC7
.Lepd_s82_cf:   .byte 0xCF
.Lepd_s82_22:   .byte 0xF7
.Lepd_s82_22f:  .byte 0xFF
.Lepd_s82_slp:  .byte 0x01

/* Fitipower FC1 partial-refresh LUTs (0x20..0x24, 5 x 56 bytes, from heltec/paper/epaper.rs) */
.Lepd_fc1_lut:
    .byte 0x01,0x06,0x03,0x02,0x01,0x01,0x01, 0x01,0x06,0x02,0x01,0x01,0x01,0x01
    .space 42, 0
    .byte 0x01,0x06,0x03,0x02,0x81,0x01,0x01, 0x01,0x06,0x02,0x01,0x01,0x01,0x01
    .space 42, 0
    .byte 0x01,0x86,0x83,0x82,0x81,0x01,0x01, 0x01,0x86,0x82,0x01,0x01,0x01,0x01
    .space 42, 0
    .byte 0x01,0x46,0x43,0x02,0x01,0x01,0x01, 0x01,0x46,0x42,0x01,0x01,0x01,0x01
    .space 42, 0
    .byte 0x01,0x06,0x03,0x42,0x41,0x01,0x01, 0x01,0x06,0x02,0x01,0x01,0x01,0x01
    .space 42, 0
#endif /* XTS_DISP_HAS_EPD */

#if XTS_DISP_HAS_OLED
/* hal_i2c0_hw_reset() is provided by arch/xtensa/hal/i2c_s3.S */

/* ----------------------------------------------------------------------------
 * Internal helper: I2C0 master send buffer (a2 = i2c_addr_w, a3 = ctrl_byte,
 *                  a4 = data_ptr, a5 = len <= 28)
 * ---------------------------------------------------------------------------- */
    .section .text.i2c0_send_block, "ax", @progbits
    .align 4
    .type i2c0_send_block, @function
i2c0_send_block:
    entry   sp, 32
    movi    a6, I2C0_BASE

    /* Clear pending interrupts and reset TX/RX FIFOs */
    movi    a8, -1
    s32i    a8, a6, I2C_INT_CLR_OFF
    movi    a8, 0x7101              /* FIFO_PRT_EN | TX_FIFO_RST | RX_FIFO_RST | TX_WM=8 | RX_WM=1 */
    s32i    a8, a6, I2C_FIFO_CONF_OFF
    memw
    movi    a8, 0x4101              /* Release TX/RX FIFO resets, keep FIFO_PRT_EN=1, NONFIFO_EN=0 */
    s32i    a8, a6, I2C_FIFO_CONF_OFF
    movi    a8, I2C_CTR_MASTER_VAL | (1 << 11)
    s32i    a8, a6, I2C_CTR_OFF     /* CONF_UPGATE */
    memw

    /* Clear command registers and push addr_w, ctrl_byte, and len data bytes */
    movi    a8, 0
    s32i    a8, a6, I2C_COMD0_OFF
    s32i    a8, a6, I2C_COMD1_OFF
    s32i    a8, a6, I2C_COMD2_OFF
    s32i    a8, a6, I2C_COMD3_OFF

    s32i    a2, a6, I2C_DATA_OFF
    s32i    a3, a6, I2C_DATA_OFF
    mov     a8, a4
    mov     a9, a5
.Li2c_push:
    beqz    a9, .Li2c_cmd
    l8ui    a10, a8, 0
    s32i    a10, a6, I2C_DATA_OFF
    addi    a8, a8, 1
    addi    a9, a9, -1
    j       .Li2c_push

.Li2c_cmd:
    /* ESP32-S3 command list: COMD0=RSTART(6), COMD1=WRITE(1)|ACK_CHECK_EN|(len+2), COMD2=STOP(2) */
    movi    a8, I2C_CMD_RSTART
    s32i    a8, a6, I2C_COMD0_OFF
    addi    a8, a5, 2               /* byte_num */
    movi    a9, I2C_CMD_WRITE_ACK
    or      a8, a8, a9
    s32i    a8, a6, I2C_COMD1_OFF
    movi    a8, I2C_CMD_STOP
    s32i    a8, a6, I2C_COMD2_OFF

    movi    a8, -1
    s32i    a8, a6, I2C_INT_CLR_OFF
    movi    a8, I2C_CTR_MASTER_VAL | (1 << 11)
    s32i    a8, a6, I2C_CTR_OFF     /* CONF_UPGATE */
    memw
    movi    a8, I2C_CTR_MASTER_VAL | (1 << 5)
    s32i    a8, a6, I2C_CTR_OFF     /* TRANS_START */
    memw

    /* Bounded poll for TRANS_COMPLETE (bit 7) or error interrupts */
    movi    a9, 200000
    movi    a10, I2C_INT_DONE_MASK
.Li2c_wait:
    l32i    a8, a6, I2C_INT_RAW_OFF
    and     a11, a8, a10
    bnez    a11, .Li2c_check
    addi    a9, a9, -1
    bnez    a9, .Li2c_wait
    j       .Li2c_err

.Li2c_check:
    movi    a10, I2C_INT_FAULT_MASK
    and     a11, a8, a10
    bnez    a11, .Li2c_err
    bbci    a8, 10, .Li2c_ok

    /* Ordinary NACK: wait bounded for STOP (BUS_BUSY bit 4 == 0), clear ints & FIFOs only */
    movi    a9, 5000
.Li2c_nack_w:
    l32i    a10, a6, I2C_SR_OFF
    bbci    a10, 4, .Li2c_nack_clr
    addi    a9, a9, -1
    bnez    a9, .Li2c_nack_w
    j       .Li2c_err
.Li2c_nack_clr:
    movi    a8, -1
    s32i    a8, a6, I2C_INT_CLR_OFF
    movi    a8, 0x7101
    s32i    a8, a6, I2C_FIFO_CONF_OFF
    memw
    movi    a8, 0x4101
    s32i    a8, a6, I2C_FIFO_CONF_OFF
    movi    a8, I2C_CTR_MASTER_VAL | (1 << 11)
    s32i    a8, a6, I2C_CTR_OFF
    memw
    movi    a2, 0
    retw.n

.Li2c_ok:
    movi    a2, 1
    retw.n

.Li2c_err:
    /* Real bus fault (timeout/arb/stuck): reset I2C0 + 9-clock & STOP recovery */
    call8   hal_i2c0_hw_reset
    movi    a2, 0
    retw.n
    .size i2c0_send_block, .-i2c0_send_block

/* Internal helper: _s3_oled_delay_poll(u32 ms)
 * Delays ms milliseconds in 1 ms steps, pumping hal_ble_poll() when BLE runs
 * so cold OLED hardware reset waits never starve BLE/Wi-Fi TDM. */
    .section .text._s3_oled_delay_poll, "ax", @progbits
    .align 4
    .type _s3_oled_delay_poll, @function
_s3_oled_delay_poll:
    entry   sp, 32
    mov     a4, a2
.Lodp_lp:
    beqz    a4, .Lodp_done
    movi    a10, 1
    call8   hal_delay_ms
    movi    a8, g_s3_ble_running
    beqz    a8, .Lodp_next
    l32i    a8, a8, 0
    beqz    a8, .Lodp_next
    movi    a8, hal_ble_poll
    beqz    a8, .Lodp_next
    call8   hal_millis
    movi    a8, hal_ble_poll
    callx8  a8
.Lodp_next:
    addi    a4, a4, -1
    j       .Lodp_lp
.Lodp_done:
    retw.n
    .size _s3_oled_delay_poll, .-_s3_oled_delay_poll
#endif /* XTS_DISP_HAS_OLED */

#if XTS_DISP_HAS_EPD
/* ----------------------------------------------------------------------------
 * Internal helpers: E-Paper bit-banged SPI (mode 0) with proper CS framing
 * and BUSY polling for both Fitipower FC1 (panel=0, BUSY active LOW) and
 * Solomon SSD1682 (panel=1, BUSY active HIGH).
 * ---------------------------------------------------------------------------- */
    .section .text.epd_spi_tx, "ax", @progbits
    .align 4
    .type epd_spi_tx, @function
epd_spi_tx:
    /* a2 = buf_ptr, a3 = len (fast GPIO_OUT_W1TS/W1TC for pins < 32) */
    entry   sp, 16
    beqz    a3, .Lepd_tx_done
    movi    a4, g_board_desc
    l8ui    a5, a4, BDESC_DISP_SCK   /* SCK = GPIO3 */
    l8ui    a6, a4, BDESC_DISP_MOSI   /* MOSI = GPIO2 */
    movi    a8, 1
    ssl     a5
    sll     a5, a8                      /* a5 = 1 << SCK */
    ssl     a6
    sll     a6, a8                      /* a6 = 1 << MOSI */
    movi    a4, GPIO_BASE
.Lepd_tx_byte:
    l8ui    a7, a2, 0
    movi    a9, 8
.Lepd_tx_bit:
    s32i    a5, a4, 0x0C                /* SCK = 0 */
    bbci    a7, 7, 1f
    s32i    a6, a4, 0x08                /* MOSI = 1 */
    j       2f
1:  s32i    a6, a4, 0x0C                /* MOSI = 0 */
2:  memw
    slli    a7, a7, 1
    s32i    a5, a4, 0x08                /* SCK = 1 (rising edge latch) */
    memw
    addi    a9, a9, -1
    bnez    a9, .Lepd_tx_bit
    s32i    a5, a4, 0x0C                /* SCK = 0 */
    addi    a2, a2, 1
    addi    a3, a3, -1
    bnez    a3, .Lepd_tx_byte
    memw
.Lepd_tx_done:
    retw.n
    .size epd_spi_tx, .-epd_spi_tx

/* Helper: epd_spi_rx(a2 = buf_ptr, a3 = len)
 * Reads `len` bytes MSB-first over 3-wire SPI (SDA already switched to input). */
    .section .text.epd_spi_rx, "ax", @progbits
    .align 4
    .type epd_spi_rx, @function
epd_spi_rx:
    entry   sp, 16
    beqz    a3, .Lepd_rx_done
    movi    a4, g_board_desc
    l8ui    a5, a4, BDESC_DISP_SCK   /* SCK = GPIO3 */
    l8ui    a6, a4, BDESC_DISP_MOSI   /* SDA = GPIO2 */
    movi    a8, 1
    ssl     a5
    sll     a5, a8                      /* a5 = 1 << SCK */
    ssl     a6
    sll     a6, a8                      /* a6 = 1 << SDA */
    movi    a4, GPIO_BASE
.Lepd_rx_byte:
    movi    a7, 0
    movi    a9, 8
.Lepd_rx_bit:
    s32i    a5, a4, 0x0C                /* SCK = 0 */
    memw
    slli    a7, a7, 1
    s32i    a5, a4, 0x08                /* SCK = 1 (sample on rising edge) */
    memw
    l32i    a8, a4, 0x3C                /* GPIO_IN */
    and     a8, a8, a6
    beqz    a8, 1f
    addi    a7, a7, 1
1:  addi    a9, a9, -1
    bnez    a9, .Lepd_rx_bit
    s32i    a5, a4, 0x0C                /* SCK = 0 */
    s8i     a7, a2, 0
    addi    a2, a2, 1
    addi    a3, a3, -1
    bnez    a3, .Lepd_rx_byte
    memw
.Lepd_rx_done:
    retw.n
    .size epd_spi_rx, .-epd_spi_rx

/* Helper: epd_read(a2 = cmd, a3 = out_ptr, a4 = out_len)
 * 3-wire half-duplex SPI read: sends cmd (DC=0), switches SDA to input,
 * reads `out_len` bytes (DC=1), restores SDA to output. */
    .section .text.epd_read, "ax", @progbits
    .align 4
    .type epd_read, @function
epd_read:
    entry   sp, 48
    s8i     a2, sp, 0
    movi    a5, g_board_desc
    l8ui    a10, a5, BDESC_DISP_CS
    movi    a11, 0
    call8   hal_gpio_write
    l8ui    a10, a5, BDESC_DISP_DC
    movi    a11, 0
    call8   hal_gpio_write
    mov     a10, sp
    movi    a11, 1
    call8   epd_spi_tx
    l8ui    a10, a5, BDESC_DISP_MOSI
    movi    a11, 0
    call8   hal_gpio_set_input
    l8ui    a10, a5, BDESC_DISP_DC
    movi    a11, 1
    call8   hal_gpio_write
    mov     a10, a3
    mov     a11, a4
    call8   epd_spi_rx
    l8ui    a10, a5, BDESC_DISP_CS
    movi    a11, 1
    call8   hal_gpio_write
    l8ui    a10, a5, BDESC_DISP_MOSI
    call8   hal_gpio_set_output
    retw.n
    .size epd_read, .-epd_read

/* Helper: epd_s82_load_waveform(a2 = is_fast) -> a2 (1=HOLD LUT loaded, 0=fallback)
 * Mirrors meshcore_rust epaper.rs::load_waveform + with_hold:
 *   1. Loads panel's temp-compensated OTP LUT (0xB1 full / 0xB9 fast) via 0x22/0x20.
 *   2. Reads 153B LUT via 3-wire 0x33 into g_epd_lut.
 *   3. Appends HOLD group (VSH1 for black, VSL for white, >=2 frames) to kill
 *      ghosting & white-grey drift, then writes 153B back via 0x32. */
    .section .text.epd_s82_load_waveform, "ax", @progbits
    .align 4
    .type epd_s82_load_waveform, @function
epd_s82_load_waveform:
    entry   sp, 32
    movi    a11, .Lepd_s82_b1
    beqz    a2, 1f
    movi    a11, .Lepd_s82_b9
1:  movi    a10, 0x22
    movi    a12, 1
    call8   epd_send
    movi    a10, 0x20
    movi    a11, 0
    movi    a12, 0
    call8   epd_send
    call8   epd_wait_idle

    movi    a10, 0x33
    movi    a11, g_epd_lut
    movi    a12, 153
    call8   epd_read

    /* Scan 12 waveform groups (timing at +60 + g*7) for first empty slot */
    movi    a4, g_epd_lut
    movi    a5, 0                   /* frames = 0 */
    movi    a6, 0                   /* g = 0..11 */
    addi    a7, a4, 60              /* t = &w[60 + g*7] */
.Lwf_grp:
    movi    a8, 12
    bgeu    a6, a8, .Lwf_fail
    l8ui    a8, a7, 0
    l8ui    a9, a7, 1
    or      a10, a8, a9
    l8ui    a11, a7, 2
    or      a10, a10, a11
    l8ui    a11, a7, 3
    or      a10, a10, a11
    l8ui    a12, a7, 4
    or      a10, a10, a12
    l8ui    a13, a7, 5
    or      a10, a10, a13
    l8ui    a13, a7, 6
    or      a10, a10, a13
    beqz    a10, .Lwf_empty
    /* frames += (t[0] + t[1] + t[3] + t[4]) * (t[6] + 1) */
    add     a8, a8, a9
    add     a8, a8, a11
    add     a8, a8, a12
    addi    a13, a13, 1
    mull    a8, a8, a13
    add     a5, a5, a8
    addi    a7, a7, 7
    addi    a6, a6, 1
    j       .Lwf_grp

.Lwf_empty:
    beqz    a5, .Lwf_fail           /* read failed (empty LUT) -> fallback */
    /* Append HOLD group: [0x40, 0x80, 0x40, 0x80, 0x00] at w[i*12 + g] */
    add     a8, a4, a6
    movi    a9, 0x40                /* VSH1 -> black */
    movi    a10, 0x80               /* VSL  -> white */
    movi    a11, 0x00               /* VCOM */
    s8i     a9,  a8, 0
    s8i     a10, a8, 12
    s8i     a9,  a8, 24
    s8i     a10, a8, 36
    s8i     a11, a8, 48
    /* hold_frames = clamp((frames + 14) / 15, 2, 6) -> crisp anti-ghosting pulse */
    addi    a10, a5, 14
    movi    a11, 15
    call8   xt_udiv32
    movi    a8, 2
    bgeu    a10, a8, 2f
    movi    a10, 2
2:  movi    a8, 6
    bltu    a10, a8, 3f
    movi    a10, 6
3:  s8i     a10, a7, 0              /* w[60 + g*7] = hold_frames */
    movi    a10, 0x32
    movi    a11, g_epd_lut
    movi    a12, 153
    call8   epd_send
    movi    a2, 1
    retw.n

.Lwf_fail:
    movi    a2, 0
    retw.n
    .size epd_s82_load_waveform, .-epd_s82_load_waveform

/* Helper: epd_send(a2 = cmd_byte, a3 = data_ptr, a4 = data_len)
 * Holds CS LOW across command (DC=0) and entire data payload (DC=1). */
    .section .text.epd_send, "ax", @progbits
    .align 4
    .type epd_send, @function
epd_send:
    entry   sp, 48
    s8i     a2, sp, 0
    movi    a5, g_board_desc
    l8ui    a10, a5, BDESC_DISP_CS
    movi    a11, 0
    call8   hal_gpio_write
    l8ui    a10, a5, BDESC_DISP_DC
    movi    a11, 0
    call8   hal_gpio_write
    mov     a10, sp
    movi    a11, 1
    call8   epd_spi_tx
    beqz    a4, .Lepd_snd_hi
    l8ui    a10, a5, BDESC_DISP_DC
    movi    a11, 1
    call8   hal_gpio_write
    mov     a10, a3
    mov     a11, a4
    call8   epd_spi_tx
.Lepd_snd_hi:
    l8ui    a10, a5, BDESC_DISP_CS
    movi    a11, 1
    call8   hal_gpio_write
    retw.n
    .size epd_send, .-epd_send

/* Helper: epd_wait_idle(void)
 * Waits up to 5000ms for panel BUSY pin to become idle while feeding WDT.
 * FC1 (panel=0): busy while LOW (idle == 1).
 * SSD1682 (panel=1): busy while HIGH (idle == 0). */
    .section .text.epd_wait_idle, "ax", @progbits
    .align 4
    .type epd_wait_idle, @function
epd_wait_idle:
    entry   sp, 32
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Lepd_wi_done
1:
    movi    a4, g_board_desc
    l8ui    a5, a4, BDESC_DISP_BUSY
    movi    a4, g_epd_panel
    l32i    a6, a4, 0                   /* 0=FC1 (idle=1), 1=SSD1682 (idle=0) */
    call8   hal_millis
    mov     a7, a10                     /* start_ms */
.Lepd_wi_lp:
    mov     a10, a5
    call8   hal_gpio_read
    beqz    a6, .Lepd_wi_fc1
    beqz    a10, .Lepd_wi_done          /* SSD1682 idle when BUSY == 0 */
    j       .Lepd_wi_chk
.Lepd_wi_fc1:
    bnez    a10, .Lepd_wi_done          /* FC1 idle when BUSY == 1 */
.Lepd_wi_chk:
    movi    a8, hal_wdt_feed
    beqz    a8, 2f
    callx8  a8
2:  call8   hal_millis
    mov     a9, a10                     /* preserve now_ms for hal_ble_poll */
    sub     a8, a10, a7
    movi    a11, 5000
    bgeu    a8, a11, .Lepd_wi_done
    movi    a8, hal_ble_poll
    beqz    a8, 3f
    mov     a10, a9
    callx8  a8
3:  movi    a10, 2
    call8   hal_delay_ms
    j       .Lepd_wi_lp
.Lepd_wi_done:
    retw.n
    .size epd_wait_idle, .-epd_wait_idle

/* Helper: epd_set_s82_window(void) — SSD1682 16x250 RAM window & cursor (0,0) */
    .section .text.epd_set_s82_window, "ax", @progbits
    .align 4
    .type epd_set_s82_window, @function
epd_set_s82_window:
    entry   sp, 32
    movi    a10, 0x11
    movi    a11, .Lepd_s82_11
    movi    a12, 1
    call8   epd_send
    movi    a10, 0x44
    movi    a11, .Lepd_s82_44
    movi    a12, 2
    call8   epd_send
    movi    a10, 0x45
    movi    a11, .Lepd_s82_45
    movi    a12, 2
    call8   epd_send
    movi    a10, 0x4E
    movi    a11, .Lepd_s82_00
    movi    a12, 1
    call8   epd_send
    movi    a10, 0x4F
    movi    a11, .Lepd_s82_00
    movi    a12, 1
    call8   epd_send
    retw.n
    .size epd_set_s82_window, .-epd_set_s82_window
#endif /* XTS_DISP_HAS_EPD */


/* ----------------------------------------------------------------------------
 * void hal_display_init(void)
 *   Initializes SSD1306 OLED (display_type=1) or SSD1682 e-paper (display_type=2).
 * ---------------------------------------------------------------------------- */
    .section .text.hal_display_init, "ax", @progbits
    .align 4
    .global hal_display_init
    .type hal_display_init, @function
hal_display_init:
    entry   sp, 32
    movi    a4, g_xt_disp_hash
    movi    a5, 0
    s32i    a5, a4, 0
    movi    a4, g_board_desc
    l8ui    a5, a4, BDESC_DISP_TYPE
    beqz    a5, .Ldisp_done
#if XTS_DISP_HAS_EPD
    movi    a8, DISP_TYPE_SSD1682_FC1
    beq     a5, a8, .Ldisp_epd_init
#endif
#if XTS_DISP_HAS_OLED
    movi    a6, g_xt_disp_state
    movi    a7, 0
    s32i    a7, a6, 0

    /* === SSD1306 OLED over I2C0 (0x60013000) === */
    /* Hardware reset pulse on pin_disp_rst (10 ms LOW -> 10 ms HIGH, yielding to BLE) */
    l8ui    a6, a4, BDESC_DISP_RST
    mov     a10, a6
    movi    a11, 0
    call8   hal_gpio_write
    mov     a10, a6
    call8   hal_gpio_set_output
    movi    a10, 10
    call8   _s3_oled_delay_poll
    mov     a10, a6
    movi    a11, 1
    call8   hal_gpio_write
    movi    a10, 10
    call8   _s3_oled_delay_poll

    /* Route I2C0 SCL & SDA via GPIO Matrix (open-drain + internal pullup + OE enabled) */
    movi    a4, g_board_desc
    l8ui    a6, a4, BDESC_I2C_SCL
    l8ui    a7, a4, BDESC_I2C_SDA

    /* Pre-drive HIGH and enable GPIO output driver before switching to open-drain I2C */
    mov     a10, a6
    movi    a11, 1
    call8   hal_gpio_write
    mov     a10, a6
    call8   hal_gpio_set_output
    mov     a10, a7
    movi    a11, 1
    call8   hal_gpio_write
    mov     a10, a7
    call8   hal_gpio_set_output

    /* Configure IO_MUX for SCL and SDA: MCU_SEL=1 | FUN_DRV=2 | FUN_IE=1 | FUN_WPU=1 (0x1B00) */
    movi    a8, IO_MUX_BASE + 4
    addx4   a9, a6, a8
    movi    a10, 0x1B00
    s32i    a10, a9, 0
    addx4   a9, a7, a8
    s32i    a10, a9, 0

    /* Open-drain bit (PAD_DRIVER = bit 2) in GPIO_PINn_REG (GPIO_BASE + 0x74 + 4*pin) */
    movi    a8, GPIO_BASE + 0x74
    addx4   a9, a6, a8
    movi    a10, 4
    s32i    a10, a9, 0
    addx4   a9, a7, a8
    s32i    a10, a9, 0

    /* GPIO_FUNC_IN_SEL_CFG (ESP32-S3: bit 7 = SEL, bits 5:0 = pin) for SCL (89) and SDA (90) */
    movi    a8, GPIO_BASE + 0x0154 + (SIG_I2C0_SCL * 4)
    movi    a10, (1 << 7)
    or      a10, a10, a6
    s32i    a10, a8, 0
    movi    a8, GPIO_BASE + 0x0154 + (SIG_I2C0_SDA * 4)
    movi    a10, (1 << 7)
    or      a10, a10, a7
    s32i    a10, a8, 0

    /* GPIO_FUNC_OUT_SEL_CFG (OEN_SEL=0 so I2C0 controls OEN) for SCL (89) and SDA (90) */
    movi    a8, GPIO_BASE + 0x0554
    addx4   a9, a6, a8
    movi    a10, SIG_I2C0_SCL
    s32i    a10, a9, 0
    addx4   a9, a7, a8
    movi    a10, SIG_I2C0_SDA
    s32i    a10, a9, 0
    memw

    /* Reset & configure I2C0 master @ 400 kHz from 40 MHz XTAL */
    call8   hal_i2c0_hw_reset

    /* Resolve SSD1306 8-bit write address from g_board_desc[BDESC_DISP_I2C_ADDR] << 1 */
    movi    a4, g_board_desc
    l8ui    a6, a4, BDESC_DISP_I2C_ADDR
    slli    a6, a6, 1
    bnez    a6, 1f
    movi    a6, SSD1306_I2C_ADDR_W_DEF
1:
    /* Send SSD1306 init sequence with display OFF (24 bytes, ctrl=0x00), retry once if settling */
    mov     a10, a6
    movi    a11, 0x00               /* Co=0, D/C#=0 (command stream) */
    movi    a12, .Lssd1306_init_seq
    movi    a13, SSD1306_INIT_LEN
    call8   i2c0_send_block
    bnez    a10, .Lssd_init_ok
    movi    a10, 15
    call8   _s3_oled_delay_poll
    mov     a10, a6
    movi    a11, 0x00
    movi    a12, .Lssd1306_init_seq
    movi    a13, SSD1306_INIT_LEN
    call8   i2c0_send_block
    beqz    a10, .Loled_init_failed

.Lssd_init_ok:
    /* FIX #20: Set full 128x64 GDDRAM window & zero all 1024 bytes while display is OFF */
    mov     a10, a6
    movi    a11, 0x00
    movi    a12, .Lssd1306_full_win
    movi    a13, 6
    call8   i2c0_send_block
    beqz    a10, .Loled_init_failed

    movi    a5, 64                  /* 64 * 16 = 1024 bytes */
.Lssd_clr_ram:
    mov     a10, a6
    movi    a11, 0x40               /* Co=0, D/C#=1 (GDDRAM data) */
    movi    a12, .Lssd1306_zero16
    movi    a13, 16
    call8   i2c0_send_block
    beqz    a10, .Loled_init_failed
    addi    a5, a5, -1
    beqz    a5, .Lssd_clr_done
    /* Yield to BLE/TDM every 8 blocks (~3.5 ms) so cold init never starves BLE */
    extui   a8, a5, 0, 3
    bnez    a8, .Lssd_clr_ram
    movi    a8, g_s3_ble_running
    beqz    a8, .Lssd_clr_ram
    l32i    a8, a8, 0
    beqz    a8, .Lssd_clr_ram
    movi    a8, hal_ble_poll
    beqz    a8, .Lssd_clr_ram
    call8   hal_millis
    movi    a8, hal_ble_poll
    callx8  a8
    j       .Lssd_clr_ram
.Lssd_clr_done:

    /* Leave Display OFF (0xAE, DISP_ST_SLEEP = 2) until first hal_display_blit_1bit */
    movi    a4, g_xt_disp_state
    movi    a5, DISP_ST_SLEEP
    s32i    a5, a4, 0
    movi    a4, g_oled_fault_pend
    movi    a5, 0
    s32i    a5, a4, 0
    retw.n

.Loled_init_failed:
    call8   oled_record_fault
    retw.n
#else
    j       .Ldisp_done
#endif /* XTS_DISP_HAS_OLED */
#if XTS_DISP_HAS_EPD
    /* === 2.13" 250x122 E-Paper (Heltec Wireless Paper V1.1 FC1 / V1.1.1+ SSD1682) === */
.Ldisp_epd_init:
    l8ui    a10, a4, BDESC_DISP_CS
    movi    a11, 1
    call8   hal_gpio_write
    l8ui    a10, a4, BDESC_DISP_CS
    call8   hal_gpio_set_output

    l8ui    a10, a4, BDESC_DISP_DC
    movi    a11, 1
    call8   hal_gpio_write
    l8ui    a10, a4, BDESC_DISP_DC
    call8   hal_gpio_set_output

    l8ui    a10, a4, BDESC_DISP_SCK
    movi    a11, 0
    call8   hal_gpio_write
    l8ui    a10, a4, BDESC_DISP_SCK
    call8   hal_gpio_set_output

    l8ui    a10, a4, BDESC_DISP_MOSI
    movi    a11, 0
    call8   hal_gpio_write
    l8ui    a10, a4, BDESC_DISP_MOSI
    call8   hal_gpio_set_output

    l8ui    a10, a4, BDESC_DISP_BUSY
    movi    a11, 0
    call8   hal_gpio_set_input

    /* Hardware reset pulse + panel auto-detect (BUSY=0 -> FC1, BUSY=1 -> SSD1682) */
    l8ui    a6, a4, BDESC_DISP_RST
    mov     a10, a6
    movi    a11, 0
    call8   hal_gpio_write
    mov     a10, a6
    call8   hal_gpio_set_output
    movi    a10, 10
    call8   hal_delay_ms

    l8ui    a10, a4, BDESC_DISP_BUSY
    call8   hal_gpio_read
    movi    a7, 0
    beqz    a10, 1f
    movi    a7, 1                   /* BUSY=1 while RST=LOW -> Solomon SSD1682 */
1:  movi    a8, g_epd_panel
    s32i    a7, a8, 0

    mov     a10, a6
    movi    a11, 1
    call8   hal_gpio_write
    movi    a10, 10
    call8   hal_delay_ms
    call8   epd_wait_idle

    bnez    a7, .Ldisp_epd_s82

    /* Fitipower LCMEN2R13EFC1 (V1.1) full-refresh panel setup */
    movi    a10, 0x00
    movi    a11, .Lepd_fc1_00
    movi    a12, 1
    call8   epd_send
    movi    a10, 0x50
    movi    a11, .Lepd_fc1_50
    movi    a12, 1
    call8   epd_send
    j       .Ldisp_epd_ready

.Ldisp_epd_s82:
    /* Solomon SSD1682 (V1.1.1+) software reset + 250-gate setup (heltec/paper/epaper.rs) */
    movi    a10, 0x12
    movi    a11, 0
    movi    a12, 0
    call8   epd_send
    call8   epd_wait_idle
    movi    a10, 0x01
    movi    a11, .Lepd_s82_01
    movi    a12, 2
    call8   epd_send
    movi    a10, 0x18
    movi    a11, .Lepd_s82_18
    movi    a12, 1
    call8   epd_send
    movi    a10, 0x37
    movi    a11, .Lepd_s82_37
    movi    a12, 4
    call8   epd_send
    movi    a10, 0x3C
    movi    a11, .Lepd_s82_3c
    movi    a12, 1
    call8   epd_send
    call8   epd_wait_idle

.Ldisp_epd_ready:
    movi    a4, g_epd_fast_cnt
    movi    a5, 0
    s32i    a5, a4, 0
    movi    a4, g_xt_disp_state
    movi    a5, DISP_ST_SLEEP
    s32i    a5, a4, 0
#endif /* XTS_DISP_HAS_EPD */

.Ldisp_done:
    retw.n
    .size hal_display_init, .-hal_display_init


/* ----------------------------------------------------------------------------
 * void hal_display_blit_1bit(const u8 *fb1024)
 *   Streams full 128x64 1-bit framebuffer to SSD1306 I2C0 GDDRAM (64 x 16B)
 *   or renders native 250x122 landscape UI (mode=4), rotates 270 deg into
 *   16x250 controller RAM, and refreshes FC1 / SSD1682 e-paper.
 * ---------------------------------------------------------------------------- */
    .bss
    .align 4
g_xt_disp_state:   .space 4
g_xt_disp_hash:    .space 4
#if XTS_DISP_HAS_OLED
g_oled_fault_pend: .space 4
g_oled_failed_ms:  .space 4
#endif
#if XTS_DISP_HAS_EPD
    .global g_epd_panel
g_epd_panel:     .space 4           /* 0 = Fitipower FC1, 1 = Solomon SSD1682 */
g_epd_fast_cnt:  .space 4           /* 0 = next refresh full; 1..9 = fast partial */
g_epd_phase:     .space 4           /* 0=idle, 1=S82 fast sync, 2=S82 full, 3/4=FC1 fast, 5/6=FC1 full */
g_epd_lut:       .space 156         /* 153B SSD1682 OTP waveform + HOLD buffer */
g_epd_fb:        .space 3904        /* 122 rows * 32 bytes (250x122 landscape) */
g_epd_ctrl:      .space 4000        /* 250 rows * 16 bytes (rotated controller RAM) */
#endif

#if XTS_DISP_HAS_OLED
/* A failed OLED I2C transfer invalidates software caches and arms a 250 ms
 * recovery cooldown so visible frames retry cleanly without bus thrashing. */
    .section .text.oled_record_fault, "ax", @progbits
    .align 4
    .type oled_record_fault, @function
oled_record_fault:
    entry   sp, 32
    movi    a2, g_xt_disp_state
    movi    a3, 0
    s32i    a3, a2, 0
    movi    a2, g_xt_disp_hash
    s32i    a3, a2, 0
    movi    a2, g_oled_fault_pend
    movi    a3, 1
    s32i    a3, a2, 0
    call8   hal_millis
    movi    a2, g_oled_failed_ms
    s32i    a10, a2, 0
    retw.n
    .size oled_record_fault, .-oled_record_fault
#endif /* XTS_DISP_HAS_OLED */

    .section .text.hal_display_blit_1bit, "ax", @progbits
    .align 4
    .global hal_display_blit_1bit
    .type hal_display_blit_1bit, @function
hal_display_blit_1bit:
    entry   sp, 48
    bnez    a2, 1f
    call8   hal_display_off
    retw.n
1:  movi    a4, g_board_desc
    l8ui    a5, a4, BDESC_DISP_TYPE
    beqz    a5, .Ldb_done

    /* Wake & re-init display controller if previously turned off (g_xt_disp_state == 0) */
    movi    a6, g_xt_disp_state
    l32i    a7, a6, 0
    bnez    a7, 2f
#if XTS_DISP_HAS_OLED
    movi    a6, g_oled_fault_pend
    l32i    a7, a6, 0
    beqz    a7, .Loled_retry
    call8   hal_millis
    movi    a6, g_oled_failed_ms
    l32i    a7, a6, 0
    sub     a7, a10, a7
    movi    a6, 250
    bgeu    a7, a6, .Loled_retry
    retw.n
.Loled_retry:
#endif
    call8   hal_display_init
    movi    a6, g_xt_disp_state
    l32i    a7, a6, 0
    bnez    a7, .Loled_ready
    retw.n
.Loled_ready:
    movi    a4, g_board_desc
    l8ui    a5, a4, BDESC_DISP_TYPE
2:
#if XTS_DISP_HAS_EPD
    movi    a8, DISP_TYPE_SSD1682_FC1
    beq     a5, a8, .Ldb_epd
#endif
#if XTS_DISP_HAS_OLED

    /* === SSD1306 128x64 OLED: DJB2 hash dedup over 1024B fb === */
    movi    a8, 5381
    mov     a6, a2
    movi    a7, 1024
3:  l8ui    a9, a6, 0
    slli    a10, a8, 5
    add     a8, a10, a8
    xor     a8, a8, a9
    addi    a6, a6, 1
    addi    a7, a7, -1
    bnez    a7, 3b
    movi    a9, 1
    or      a8, a8, a9

    /* Resolve SSD1306 8-bit write address from g_board_desc[BDESC_DISP_I2C_ADDR] << 1 */
    movi    a4, g_board_desc
    l8ui    a5, a4, BDESC_DISP_I2C_ADDR
    slli    a5, a5, 1
    bnez    a5, 5f
    movi    a5, SSD1306_I2C_ADDR_W_DEF
5:
    mov     a3, a8                  /* save new DJB2 hash (always odd, != 0) */
    movi    a6, g_xt_disp_state
    l32i    a7, a6, 0
    movi    a9, g_xt_disp_hash
    l32i    a9, a9, 0
    bne     a9, a3, 4f
    /* Frame matches GDDRAM: if awake -> no-op; if sleeping (0xAE) -> fast 0xAF wake (<0.1ms)! */
    movi    a10, DISP_ST_AWAKE
    beq     a7, a10, .Ldb_done
    movi    a10, DISP_ST_SLEEP
    beq     a7, a10, .Loled_fast_wake
4:
    /* Set full window & stream 64 x 16B (skips 20ms HW reset when waking from DISP_ST_SLEEP!) */
    mov     a10, a5
    movi    a11, 0x00
    movi    a12, .Lssd1306_full_win
    movi    a13, 6
    call8   i2c0_send_block
    beqz    a10, .Loled_blit_failed

    mov     a6, a2                  /* cur ptr */
    movi    a7, 64                  /* 64 blocks of 16 bytes = 1024 bytes */
.Ldb_oled_lp:
    mov     a10, a5
    movi    a11, 0x40
    mov     a12, a6
    movi    a13, 16
    call8   i2c0_send_block
    beqz    a10, .Loled_blit_failed
    addi    a6, a6, 16
    addi    a7, a7, -1
    beqz    a7, .Ldb_oled_done
    /* Yield to BLE/TDM between OLED pages (every 8 x 16B = ~3.5ms at 400 kHz) */
    extui   a8, a7, 0, 3
    bnez    a8, .Ldb_oled_lp
    movi    a8, g_s3_ble_running
    beqz    a8, .Ldb_oled_lp
    l32i    a8, a8, 0
    beqz    a8, .Ldb_oled_lp
    movi    a8, hal_ble_poll
    beqz    a8, .Ldb_oled_lp
    call8   hal_millis
    movi    a8, hal_ble_poll
    callx8  a8
    j       .Ldb_oled_lp
.Ldb_oled_done:

    movi    a6, g_xt_disp_state
    l32i    a7, a6, 0
    movi    a8, DISP_ST_AWAKE
    beq     a7, a8, .Loled_commit
.Loled_fast_wake:
    mov     a10, a5
    movi    a11, 0x00
    movi    a12, .Lssd1306_disp_on
    movi    a13, 1
    call8   i2c0_send_block
    beqz    a10, .Loled_blit_failed
    movi    a6, g_xt_disp_state
    movi    a8, DISP_ST_AWAKE
    s32i    a8, a6, 0
.Loled_commit:
    movi    a9, g_xt_disp_hash
    s32i    a3, a9, 0
    retw.n
.Loled_blit_failed:
    call8   oled_record_fault
    retw.n
#else
    j       .Ldb_done
#endif /* XTS_DISP_HAS_OLED */


#if XTS_DISP_HAS_EPD
.Ldb_epd:
    /* Non-blocking: advance any in-flight EPD phase and skip new render while busy */
    call8   hal_display_poll
    bnez    a10, .Ldb_done

    /* === 250x122 E-Paper: render native wide UI (mode=4) -> hash -> rotate -> refresh === */
    movi    a8, mc_ui_render_last_band
    beqz    a8, .Ldb_done
    movi    a10, 4                  /* mode 4 = 250x122 E-Paper landscape */
    movi    a11, 0                  /* band_y0 = 0 */
    movi    a12, 122                /* band_h = 122 */
    movi    a13, g_epd_fb
    callx8  a8
    beqz    a10, .Ldb_done

    /* DJB2 hash over 3904B g_epd_fb: skip slow E-Paper refresh if unchanged */
    movi    a8, 5381
    movi    a6, g_epd_fb
    movi    a7, 3904
.Ldb_ehash:
    l8ui    a9, a6, 0
    slli    a10, a8, 5
    add     a8, a10, a8
    xor     a8, a8, a9
    addi    a6, a6, 1
    addi    a7, a7, -1
    bnez    a7, .Ldb_ehash
    movi    a9, 1
    or      a8, a8, a9

    movi    a6, g_xt_disp_state
    l32i    a7, a6, 0
    movi    a9, g_xt_disp_hash
    movi    a10, DISP_ST_AWAKE
    bne     a7, a10, .Ldb_esave_h
    l32i    a7, a9, 0
    beq     a7, a8, .Ldb_done
.Ldb_esave_h:
    s32i    a8, a9, 0

    /* Transpose 250x122 landscape (g_epd_fb, 32 B/row) -> 16x250 controller RAM
     * (g_epd_ctrl, rotation 3: cx = py, cy = 249 - px; bit7=left, 1=white, 0=ink).
     * Register map: a2=g_epd_fb, a3=dst_ptr, a4=row(0..249), a5=col_byte(0..15),
     *               a6=src_x_byte, a7=src_x_bit_mask. */
    movi    a2, g_epd_fb
    movi    a3, g_epd_ctrl
    movi    a4, 0
.Ldb_rot_row:
    movi    a8, 250
    bgeu    a4, a8, .Ldb_epd_tx
    movi    a8, 249
    sub     a8, a8, a4              /* px = 249 - row */
    srli    a6, a8, 3               /* src_x_byte = px >> 3 */
    extui   a9, a8, 0, 3            /* px & 7 */
    movi    a7, 0x80
    ssr     a9
    srl     a7, a7                  /* src_x_mask = 0x80 >> (px & 7) */
    movi    a5, 0                   /* col_byte = 0..15 */
.Ldb_rot_col:
    movi    a8, 16
    bgeu    a5, a8, .Ldb_rot_nrow
    movi    a10, 0xFF               /* out_byte = all white */
    slli    a11, a5, 3              /* py = col_byte * 8 */
    movi    a12, 0x80               /* out_bit_mask = 0x80 >> b */
.Ldb_rot_bit:
    movi    a8, 122
    bgeu    a11, a8, .Ldb_rot_store
    slli    a9, a11, 5              /* py * 32 */
    add     a9, a9, a6              /* + src_x_byte */
    add     a9, a2, a9
    l8ui    a9, a9, 0
    and     a9, a9, a7
    bnez    a9, .Ldb_rot_nbit       /* 1 = white -> leave bit set */
    xor     a10, a10, a12           /* 0 = ink -> clear bit */
.Ldb_rot_nbit:
    addi    a11, a11, 1
    srli    a12, a12, 1
    bnez    a12, .Ldb_rot_bit
.Ldb_rot_store:
    s8i     a10, a3, 0
    addi    a3, a3, 1
    addi    a5, a5, 1
    j       .Ldb_rot_col
.Ldb_rot_nrow:
    addi    a4, a4, 1
    j       .Ldb_rot_row

.Ldb_epd_tx:
    /* Decide Full (first frame or every 10th update) vs Fast partial refresh */
    movi    a4, g_epd_fast_cnt
    l32i    a6, a4, 0
    movi    a7, 0                   /* a7 = is_fast (0=full, 1=fast) */
    beqz    a6, .Ldb_epd_go
    movi    a8, 10
    bgeu    a6, a8, .Ldb_epd_go
    movi    a7, 1
.Ldb_epd_go:
    movi    a4, g_epd_panel
    l32i    a5, a4, 0
    bnez    a5, .Ldb_s82_tx

    /* === Fitipower FC1: Full (is_fast=0) or Fast partial with LUT_FC1 (is_fast=1) === */
    beqz    a7, .Ldb_fc1_full
    movi    a10, 0x00
    movi    a11, .Lepd_fc1_00f
    movi    a12, 1
    call8   epd_send
    movi    a10, 0x50
    movi    a11, .Lepd_fc1_50f
    movi    a12, 1
    call8   epd_send
    movi    a4, 0
    movi    a5, .Lepd_fc1_lut
.Ldb_fc1_lut_lp:
    addi    a10, a4, 0x20
    mov     a11, a5
    movi    a12, 56
    call8   epd_send
    addi    a5, a5, 56
    addi    a4, a4, 1
    movi    a8, 5
    bltu    a4, a8, .Ldb_fc1_lut_lp
    movi    a10, 0x13               /* new image */
    movi    a11, g_epd_ctrl
    movi    a12, 4000
    call8   epd_send
    movi    a10, 0x04               /* power on; async FSM sends 0x12 -> 0x02 + 0x10 */
    movi    a11, 0
    movi    a12, 0
    call8   epd_send
    movi    a4, g_epd_phase
    movi    a8, 3                   /* FC1 fast: wait power-on */
    s32i    a8, a4, 0
    j       .Ldb_epd_inc

.Ldb_fc1_full:
    movi    a10, 0x00
    movi    a11, .Lepd_fc1_00
    movi    a12, 1
    call8   epd_send
    movi    a10, 0x50
    movi    a11, .Lepd_fc1_50
    movi    a12, 1
    call8   epd_send
    movi    a10, 0x13
    movi    a11, g_epd_ctrl
    movi    a12, 4000
    call8   epd_send
    movi    a10, 0x10
    movi    a11, g_epd_ctrl
    movi    a12, 4000
    call8   epd_send
    movi    a10, 0x04               /* power on; async FSM sends 0x12 -> 0x02 */
    movi    a11, 0
    movi    a12, 0
    call8   epd_send
    movi    a4, g_epd_phase
    movi    a8, 5                   /* FC1 full: wait power-on */
    s32i    a8, a4, 0
    j       .Ldb_epd_rst_cnt

.Ldb_s82_tx:
    /* === Solomon SSD1682: Full (0xC7/0xF7) or Fast partial with HOLD pulse (0xCF/0xFF) === */
    beqz    a7, .Ldb_s82_full
    movi    a10, 0x3C               /* Border waveform: Hi-Z (0x80) for fast partial */
    movi    a11, .Lepd_s82_3cf
    movi    a12, 1
    call8   epd_send
    movi    a10, 1                  /* is_fast = 1 -> load fast OTP LUT + HOLD pulse */
    call8   epd_s82_load_waveform
    mov     a6, a10                 /* a6 = own (1 -> 0xCF, 0 -> 0xFF fallback) */
    call8   epd_set_s82_window
    movi    a10, 0x24               /* Write new image RAM */
    movi    a11, g_epd_ctrl
    movi    a12, 4000
    call8   epd_send
    movi    a11, .Lepd_s82_22f      /* 0xFF fallback */
    beqz    a6, 1f
    movi    a11, .Lepd_s82_cf       /* 0xCF: use HOLD-enhanced LUT in register */
1:  movi    a10, 0x22
    movi    a12, 1
    call8   epd_send
    movi    a10, 0x20               /* Trigger async refresh; hal_display_poll() syncs 0x26 */
    movi    a11, 0
    movi    a12, 0
    call8   epd_send
    movi    a4, g_epd_phase
    movi    a8, 1                   /* SSD1682 fast: sync 0x26 when BUSY drops LOW */
    s32i    a8, a4, 0
    j       .Ldb_epd_inc

.Ldb_s82_full:
    movi    a10, 0x3C               /* Border waveform: VBD full (0x01) */
    movi    a11, .Lepd_s82_3c
    movi    a12, 1
    call8   epd_send
    movi    a10, 0                  /* is_fast = 0 -> load full OTP LUT + HOLD pulse */
    call8   epd_s82_load_waveform
    mov     a6, a10                 /* a6 = own (1 -> 0xC7, 0 -> 0xF7 fallback) */
    call8   epd_set_s82_window
    movi    a10, 0x24
    movi    a11, g_epd_ctrl
    movi    a12, 4000
    call8   epd_send
    call8   epd_set_s82_window
    movi    a10, 0x26
    movi    a11, g_epd_ctrl
    movi    a12, 4000
    call8   epd_send
    movi    a11, .Lepd_s82_22       /* 0xF7 fallback */
    beqz    a6, 2f
    movi    a11, .Lepd_s82_c7       /* 0xC7: use HOLD-enhanced LUT in register */
2:  movi    a10, 0x22
    movi    a12, 1
    call8   epd_send
    movi    a10, 0x20               /* Trigger async full refresh */
    movi    a11, 0
    movi    a12, 0
    call8   epd_send
    movi    a4, g_epd_phase
    movi    a8, 2                   /* SSD1682 full: busy until BUSY drops LOW */
    s32i    a8, a4, 0

.Ldb_epd_rst_cnt:
    movi    a4, g_epd_fast_cnt
    movi    a8, 1
    s32i    a8, a4, 0
    j       .Ldb_epd_done

.Ldb_epd_inc:
    movi    a4, g_epd_fast_cnt
    l32i    a8, a4, 0
    addi    a8, a8, 1
    s32i    a8, a4, 0

.Ldb_epd_done:
    movi    a6, g_xt_disp_state
    movi    a8, DISP_ST_AWAKE
    s32i    a8, a6, 0
#endif /* XTS_DISP_HAS_EPD */
.Ldb_done:
    retw.n
    .size hal_display_blit_1bit, .-hal_display_blit_1bit


/* ----------------------------------------------------------------------------
 * u32 hal_display_poll(void) -> 1 if E-Paper refresh is active, 0 if idle
 *   Non-blocking EPD FSM poller for Heltec Wireless Paper (FC1 / SSD1682).
 * ---------------------------------------------------------------------------- */
    .section .text.hal_display_poll, "ax", @progbits
    .align 4
    .global hal_display_poll
    .type hal_display_poll, @function
hal_display_poll:
    entry   sp, 32
#if XTS_DISP_HAS_EPD
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Ldp_xt_idle
1:  movi    a4, g_board_desc
    l8ui    a5, a4, BDESC_DISP_TYPE
    movi    a8, DISP_TYPE_SSD1682_FC1
    bne     a5, a8, .Ldp_xt_idle

    movi    a6, g_epd_phase
    l32i    a7, a6, 0
    beqz    a7, .Ldp_xt_idle

    l8ui    a10, a4, BDESC_DISP_BUSY
    call8   hal_gpio_read
    movi    a4, g_epd_panel
    l32i    a5, a4, 0               /* 0=FC1 (idle=1), 1=SSD1682 (idle=0) */
    beqz    a5, .Ldp_xt_fc1

    /* SSD1682: busy while BUSY == 1 */
    bnez    a10, .Ldp_xt_busy
    movi    a8, 1
    bne     a7, a8, .Ldp_xt_clr
    /* Phase 1: fast refresh done -> sync base RAM 0x26 from g_epd_ctrl */
    call8   epd_set_s82_window
    movi    a10, 0x26
    movi    a11, g_epd_ctrl
    movi    a12, 4000
    call8   epd_send
    movi    a10, 0x7F
    movi    a11, 0
    movi    a12, 0
    call8   epd_send
    j       .Ldp_xt_clr

.Ldp_xt_fc1:
    /* FC1: busy while BUSY == 0 */
    beqz    a10, .Ldp_xt_busy
    movi    a8, 3
    beq     a7, a8, .Ldp_fc1_go_f
    movi    a8, 5
    beq     a7, a8, .Ldp_fc1_go_full
    /* Phase 4 (fast done) or 6 (full done): send 0x02 power off */
    movi    a10, 0x02
    movi    a11, 0
    movi    a12, 0
    call8   epd_send
    movi    a8, 4
    bne     a7, a8, .Ldp_xt_clr
    movi    a10, 0x10               /* sync base RAM for next fast refresh */
    movi    a11, g_epd_ctrl
    movi    a12, 4000
    call8   epd_send
    j       .Ldp_xt_clr

.Ldp_fc1_go_f:
    movi    a10, 0x12
    movi    a11, 0
    movi    a12, 0
    call8   epd_send
    movi    a8, 4
    s32i    a8, a6, 0
    j       .Ldp_xt_busy

.Ldp_fc1_go_full:
    movi    a10, 0x12
    movi    a11, 0
    movi    a12, 0
    call8   epd_send
    movi    a8, 6
    s32i    a8, a6, 0
    j       .Ldp_xt_busy

.Ldp_xt_clr:
    movi    a8, 0
    s32i    a8, a6, 0
.Ldp_xt_idle:
    movi    a2, 0
    retw.n
.Ldp_xt_busy:
    movi    a2, 1
    retw.n
#else
    movi    a2, 0
    retw.n
#endif
    .size hal_display_poll, .-hal_display_poll

/* ----------------------------------------------------------------------------
 * void hal_display_off(void)
 *   Turns SSD1306 OLED OFF (0xAE) or puts SSD1682 E-Paper controller in deep sleep.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_display_off, "ax", @progbits
    .align 4
    .global hal_display_off
    .type hal_display_off, @function
hal_display_off:
    entry   sp, 32
#if XTS_DISP_HAS_OLED
    movi    a4, g_oled_fault_pend
    movi    a5, 0
    s32i    a5, a4, 0
#endif
    movi    a4, g_xt_disp_state
    l32i    a6, a4, 0
    beqz    a6, .Ldoff_done

    movi    a4, g_board_desc
    l8ui    a5, a4, BDESC_DISP_TYPE
    beqz    a5, .Ldoff_done
#if XTS_DISP_HAS_EPD
    movi    a8, DISP_TYPE_SSD1682_FC1
    beq     a5, a8, .Ldoff_epd
#endif
#if XTS_DISP_HAS_OLED
    /* Already sleeping via 0xAE (VEXT still ON, GDDRAM intact): idempotent no-op */
    movi    a8, DISP_ST_SLEEP
    beq     a6, a8, .Ldoff_done

    /* SSD1306 Display OFF (0xAE = first byte of .Lssd1306_init_seq); keep state=2
     * and g_xt_disp_hash intact so next hal_display_blit_1bit wakes via 0xAF (<0.1ms). */
    l8ui    a10, a4, BDESC_DISP_I2C_ADDR
    slli    a10, a10, 1
    bnez    a10, 2f
    movi    a10, SSD1306_I2C_ADDR_W_DEF
2:  movi    a11, 0x00
    movi    a12, .Lssd1306_init_seq
    movi    a13, 1
    call8   i2c0_send_block
    beqz    a10, .Ldoff_oled_fault
    movi    a4, g_xt_disp_state
    movi    a5, DISP_ST_SLEEP
    s32i    a5, a4, 0
    retw.n
.Ldoff_oled_fault:
    call8   oled_record_fault
    retw.n
#else
    j       .Ldoff_done
#endif

#if XTS_DISP_HAS_EPD
.Ldoff_epd:
    movi    a4, g_xt_disp_state
    movi    a5, DISP_ST_COLD
    s32i    a5, a4, 0
    movi    a4, g_xt_disp_hash
    s32i    a5, a4, 0
    /* Drain any in-flight async EPD refresh cleanly before entering deep sleep */
    movi    a4, g_epd_phase
    l32i    a6, a4, 0
    beqz    a6, .Ldoff_epd_slp
    call8   epd_wait_idle
    movi    a4, g_epd_panel
    l32i    a5, a4, 0
    bnez    a5, .Ldoff_epd_clr
    movi    a10, 0x02               /* FC1 power off before deep sleep */
    movi    a11, 0
    movi    a12, 0
    call8   epd_send
    call8   epd_wait_idle
.Ldoff_epd_clr:
    movi    a4, g_epd_phase
    movi    a8, 0
    s32i    a8, a4, 0
.Ldoff_epd_slp:
    movi    a4, g_epd_panel
    l32i    a5, a4, 0
    bnez    a5, 1f
    movi    a10, 0x07
    movi    a11, .Lepd_fc1_slp
    movi    a12, 1
    call8   epd_send
    j       .Ldoff_done
1:  movi    a10, 0x10
    movi    a11, .Lepd_s82_slp
    movi    a12, 1
    call8   epd_send
#endif
.Ldoff_done:
    retw.n
    .size hal_display_off, .-hal_display_off
