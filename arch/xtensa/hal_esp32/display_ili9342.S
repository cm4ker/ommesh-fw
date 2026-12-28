/* ============================================================================
 * MeshCore Pure Xtensa LX6 Assembly — M5Stack Core Basic ILI9342C (320x240)
 * Shared-VSPI Color TFT Display HAL
 *
 * Wiring (M5Stack Core Basic, shared VSPI SCK=18 / MOSI=23 / MISO=19):
 *   CS  = BDESC_DISP_CS  (GPIO14)
 *   DC  = BDESC_DISP_DC  (GPIO27)
 *   RST = BDESC_DISP_RST (GPIO33)
 *   BL  = BDESC_DISP_BL  (GPIO32, active HIGH)
 *
 * Uses official M5Stack ILI9342C landscape initialization (0xC8 unlock,
 * MADCTL=0x08 BGR native 320x240) and streams our Russian Color TFT UI
 * surface (mode=2, 240x135 RGB565) centered at (X=40..279, Y=52..186) using
 * a 480-byte scanline buffer (zero 150 KB framebuffer RAM!).
 *
 * Shared-bus safety: esp32_vspi_tx_buf() guarantees SX1262 NSS (GPIO26) is HIGH
 * before driving VSPI, and TFT CS is deasserted HIGH after every command/frame.
 *
 * Windowed ABI, dc232b + ESP32 LX6 safe (ZERO muluh/mulsh/quou/remu/salt).
 * ============================================================================ */

#include "board_desc_consts.inc"

    .weak mc_ui_render_last_band
    .weak g_esp_sim_flash_ptr

    .section .rodata
    .align 4
/* Compact init command table: [cmd, nargs, arg0..argN], terminated by 0x00, 0xFF */
.Lili9342_init_tbl:
    .byte 0xC8, 3,  0xFF, 0x93, 0x42
    .byte 0xC0, 2,  0x12, 0x12              /* PWCTR1 */
    .byte 0xC1, 1,  0x03                    /* PWCTR2 */
    .byte 0xB0, 1,  0xE0                    /* RGB interface */
    .byte 0xF6, 3,  0x00, 0x01, 0x01        /* Interface control */
    .byte 0x3A, 1,  0x55                    /* PIXFMT: 16-bit RGB565 */
    .byte 0xB6, 3,  0x08, 0x82, 0x27        /* Display function control */
    .byte 0xE0, 15, 0x00, 0x0C, 0x11, 0x04, 0x11, 0x08, 0x37, 0x89, 0x4C, 0x06, 0x0C, 0x0A, 0x2E, 0x34, 0x0F
    .byte 0xE1, 15, 0x00, 0x0B, 0x11, 0x05, 0x13, 0x09, 0x33, 0x67, 0x48, 0x07, 0x0E, 0x0B, 0x2E, 0x33, 0x0F
    .byte 0x36, 1,  0x08                    /* MADCTL: M5Stack native landscape BGR */
    .byte 0x00, 0xFF                        /* sentinel */

/* Full 320x240 address window (X=0..319, Y=0..239) */
.Lili_full_caset:
    .byte 0x00, 0x00, 0x01, 0x3F
.Lili_full_raset:
    .byte 0x00, 0x00, 0x00, 0xEF

/* Centered 240x135 UI window (X=40..279, Y=52..186) */
.Lili_ui_caset:
    .byte 0x00, 0x28, 0x01, 0x17
.Lili_ui_raset:
    .byte 0x00, 0x34, 0x00, 0xBA

    .bss
    .align 4
g_ili_inited:   .space 4
g_ili_awake:    .space 4
g_ili_bl_on:    .space 4
    .align 4
g_ili_line_buf: .space 640                  /* 320 px * 2 B (reused for 240 px UI & clear) */

    .text

/* ----------------------------------------------------------------------------
 * Internal helper: void _ili_cmd(u8 cmd=a2, const u8 *args=a3, u32 nargs=a4)
 * ---------------------------------------------------------------------------- */
    .section .text._ili_cmd, "ax", @progbits
    .align 4
    .literal_position
    .type _ili_cmd, @function
_ili_cmd:
    entry   sp, 32
    s8i     a2, sp, 0
    movi    a5, g_board_desc
    l8ui    a6, a5, BDESC_DISP_CS
    l8ui    a7, a5, BDESC_DISP_DC

    /* DC=0 (command), CS=0 */
    mov     a10, a7
    movi    a11, 0
    call8   hal_gpio_write
    mov     a10, a6
    movi    a11, 0
    call8   hal_gpio_write

    mov     a10, sp
    movi    a11, 1
    call8   esp32_vspi_tx_buf

    beqz    a4, .Lic_end
    /* DC=1 (data) */
    mov     a10, a7
    movi    a11, 1
    call8   hal_gpio_write
    mov     a10, a3
    mov     a11, a4
    call8   esp32_vspi_tx_buf
.Lic_end:
    mov     a10, a6
    movi    a11, 1
    call8   hal_gpio_write
    retw.n
    .size _ili_cmd, .-_ili_cmd


/* ----------------------------------------------------------------------------
 * Internal helper: void _ili_clear_black(void)
 *   Fills all 320x240 pixels with black (0x0000).
 * ---------------------------------------------------------------------------- */
    .section .text._ili_clear_black, "ax", @progbits
    .align 4
    .literal_position
    .type _ili_clear_black, @function
_ili_clear_black:
    entry   sp, 32
    /* Zero 640-byte scanline buffer */
    movi    a4, g_ili_line_buf
    movi    a5, 160
    movi    a6, 0
1:  s32i    a6, a4, 0
    addi    a4, a4, 4
    addi    a5, a5, -1
    bnez    a5, 1b

    movi    a10, 0x2A
    movi    a11, .Lili_full_caset
    movi    a12, 4
    call8   _ili_cmd
    movi    a10, 0x2B
    movi    a11, .Lili_full_raset
    movi    a12, 4
    call8   _ili_cmd

    /* Start RAMWR (0x2C) and stream 240 rows x 640 B */
    movi    a5, g_board_desc
    l8ui    a6, a5, BDESC_DISP_CS
    l8ui    a7, a5, BDESC_DISP_DC
    movi    a8, 0x2C
    s8i     a8, sp, 0

    mov     a10, a7
    movi    a11, 0
    call8   hal_gpio_write
    mov     a10, a6
    movi    a11, 0
    call8   hal_gpio_write
    mov     a10, sp
    movi    a11, 1
    call8   esp32_vspi_tx_buf

    mov     a10, a7
    movi    a11, 1
    call8   hal_gpio_write

    movi    a4, 240
2:
    movi    a10, g_ili_line_buf
    movi    a11, 640
    call8   esp32_vspi_tx_buf
    addi    a4, a4, -1
    bnez    a4, 2b

    mov     a10, a6
    movi    a11, 1
    call8   hal_gpio_write
    retw.n
    .size _ili_clear_black, .-_ili_clear_black


/* ----------------------------------------------------------------------------
 * void hal_display_init(void)
 *   Initializes ILI9342C over shared VSPI, clears screen black, keeps BL OFF
 *   until first UI frame is blitted.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_display_init, "ax", @progbits
    .align 4
    .literal_position
    .global hal_display_init
    .type hal_display_init, @function
hal_display_init:
    entry   sp, 32
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Ldi_done
1:
    movi    a4, g_board_desc
    l8ui    a8, a4, BDESC_DISP_TYPE
    beqz    a8, .Ldi_done

    /* Configure CS (HIGH), DC (HIGH), RST (HIGH), BL (LOW = dark until 1st frame) */
    l8ui    a10, a4, BDESC_DISP_CS
    movi    a11, 1
    call8   hal_gpio_cfg_out
    l8ui    a10, a4, BDESC_DISP_DC
    movi    a11, 1
    call8   hal_gpio_cfg_out
    l8ui    a10, a4, BDESC_DISP_BL
    movi    a8, BDESC_PIN_NONE
    beq     a10, a8, 2f
    movi    a11, 0
    call8   hal_gpio_cfg_out
2:
    l8ui    a10, a4, BDESC_DISP_RST
    movi    a8, BDESC_PIN_NONE
    beq     a10, a8, 3f
    movi    a11, 1
    call8   hal_gpio_cfg_out
    movi    a10, 5
    call8   hal_delay_ms
    l8ui    a10, a4, BDESC_DISP_RST
    movi    a11, 0
    call8   hal_gpio_write
    movi    a10, 15
    call8   hal_delay_ms
    l8ui    a10, a4, BDESC_DISP_RST
    movi    a11, 1
    call8   hal_gpio_write
    movi    a10, 120
    call8   hal_delay_ms
3:
    /* Run ILI9342C init command table */
    movi    a5, .Lili9342_init_tbl
.Ldi_cmd_loop:
    l8ui    a10, a5, 0              /* cmd */
    l8ui    a12, a5, 1              /* nargs */
    movi    a8, 0xFF
    beq     a12, a8, .Ldi_slpout
    addi    a11, a5, 2              /* args ptr */
    addi    a5, a11, 0
    add     a5, a5, a12
    call8   _ili_cmd
    j       .Ldi_cmd_loop

.Ldi_slpout:
    movi    a10, 0x11               /* SLPOUT */
    movi    a11, 0
    movi    a12, 0
    call8   _ili_cmd
    movi    a10, 120
    call8   hal_delay_ms

    /* Clear screen before DISPON so no uninitialized GRAM flickers */
    call8   _ili_clear_black

    movi    a10, 0x29               /* DISPON */
    movi    a11, 0
    movi    a12, 0
    call8   _ili_cmd

    movi    a8, g_ili_inited; movi a9, 1; s32i a9, a8, 0
    movi    a8, g_ili_awake;  s32i a9, a8, 0
    movi    a8, g_ili_bl_on;  movi a9, 0; s32i a9, a8, 0
.Ldi_done:
    retw.n
    .size hal_display_init, .-hal_display_init


/* ----------------------------------------------------------------------------
 * void hal_display_blit_1bit(const u8 *fb)
 *   NULL -> hal_display_off(). Non-NULL -> renders 135 RGB565 scanlines via
 *   mc_ui_render_last_band(mode=2, y, 1, g_ili_line_buf) into centered window.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_display_blit_1bit, "ax", @progbits
    .align 4
    .literal_position
    .global hal_display_blit_1bit
    .type hal_display_blit_1bit, @function
hal_display_blit_1bit:
    entry   sp, 32
    beqz    a2, .Ldb_off
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Ldb_done
1:
    movi    a4, g_ili_inited
    l32i    a4, a4, 0
    beqz    a4, .Ldb_done

    /* Wake panel if sleeping */
    movi    a4, g_ili_awake
    l32i    a5, a4, 0
    bnez    a5, 2f
    movi    a10, 0x11               /* SLPOUT */
    movi    a11, 0
    movi    a12, 0
    call8   _ili_cmd
    movi    a10, 120
    call8   hal_delay_ms
    movi    a10, 0x29               /* DISPON */
    movi    a11, 0
    movi    a12, 0
    call8   _ili_cmd
    movi    a5, 1
    s32i    a5, a4, 0
2:
    movi    a8, mc_ui_render_last_band
    beqz    a8, .Ldb_done

    /* Set centered 240x135 window (X=40..279, Y=52..186) */
    movi    a10, 0x2A
    movi    a11, .Lili_ui_caset
    movi    a12, 4
    call8   _ili_cmd
    movi    a10, 0x2B
    movi    a11, .Lili_ui_raset
    movi    a12, 4
    call8   _ili_cmd

    /* Start RAMWR (0x2C), then stream 135 scanlines x 480 B */
    movi    a5, g_board_desc
    l8ui    a6, a5, BDESC_DISP_CS
    l8ui    a7, a5, BDESC_DISP_DC
    movi    a8, 0x2C
    s8i     a8, sp, 0

    mov     a10, a7
    movi    a11, 0
    call8   hal_gpio_write
    mov     a10, a6
    movi    a11, 0
    call8   hal_gpio_write
    mov     a10, sp
    movi    a11, 1
    call8   esp32_vspi_tx_buf

    mov     a10, a7
    movi    a11, 1
    call8   hal_gpio_write

    movi    a4, 0                   /* y = 0..134 */
.Ldb_row:
    movi    a8, 135
    bgeu    a4, a8, .Ldb_end_frame
    movi    a10, 2                  /* mode = 2 (240x135 RGB565) */
    mov     a11, a4                 /* band_y0 */
    movi    a12, 1                  /* band_h = 1 scanline */
    movi    a13, g_ili_line_buf
    movi    a8, mc_ui_render_last_band
    callx8  a8

    movi    a10, g_ili_line_buf
    movi    a11, 480                /* 240 * 2 bytes */
    call8   esp32_vspi_tx_buf
    addi    a4, a4, 1
    j       .Ldb_row

.Ldb_end_frame:
    mov     a10, a6
    movi    a11, 1
    call8   hal_gpio_write

    /* Enable backlight once frame is in GRAM */
    movi    a4, g_ili_bl_on
    l32i    a5, a4, 0
    bnez    a5, .Ldb_done
    movi    a5, g_board_desc
    l8ui    a10, a5, BDESC_DISP_BL
    movi    a8, BDESC_PIN_NONE
    beq     a10, a8, .Ldb_done
    movi    a11, 1
    call8   hal_gpio_write
    movi    a5, 1
    s32i    a5, a4, 0
    retw.n

.Ldb_off:
    call8   hal_display_off
.Ldb_done:
    retw.n
    .size hal_display_blit_1bit, .-hal_display_blit_1bit


/* ----------------------------------------------------------------------------
 * u32 hal_display_poll(void) -> 0 (synchronous SPI TFT)
 * ---------------------------------------------------------------------------- */
    .section .text.hal_display_poll, "ax", @progbits
    .align 4
    .global hal_display_poll
    .type hal_display_poll, @function
hal_display_poll:
    entry   sp, 16
    movi    a2, 0
    retw.n
    .size hal_display_poll, .-hal_display_poll


/* ----------------------------------------------------------------------------
 * void hal_display_off(void)
 *   Backlight OFF + ILI9342C DISPOFF (0x28) + SLPIN (0x10).
 * ---------------------------------------------------------------------------- */
    .section .text.hal_display_off, "ax", @progbits
    .align 4
    .literal_position
    .global hal_display_off
    .type hal_display_off, @function
hal_display_off:
    entry   sp, 32
    movi    a4, g_ili_inited
    l32i    a4, a4, 0
    beqz    a4, .Ldo_done

    movi    a5, g_board_desc
    l8ui    a10, a5, BDESC_DISP_BL
    movi    a8, BDESC_PIN_NONE
    beq     a10, a8, 1f
    movi    a11, 0
    call8   hal_gpio_write
1:
    movi    a4, g_ili_bl_on
    movi    a5, 0
    s32i    a5, a4, 0

    movi    a4, g_ili_awake
    l32i    a5, a4, 0
    beqz    a5, .Ldo_done
    movi    a10, 0x28               /* DISPOFF */
    movi    a11, 0
    movi    a12, 0
    call8   _ili_cmd
    movi    a10, 0x10               /* SLPIN */
    movi    a11, 0
    movi    a12, 0
    call8   _ili_cmd
    movi    a5, 0
    s32i    a5, a4, 0
.Ldo_done:
    retw.n
    .size hal_display_off, .-hal_display_off
