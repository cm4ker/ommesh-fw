/* ============================================================================
 * MeshCore Pure ARM Thumb-2 — nRF52840 TWIM0 I2C & Display Drivers
 * Supports all 5 nRF52840 board displays:
 *   1 = SSD1306 128x64 I2C OLED (promicro)
 *   2 = ST7789  240x135 SPI TFT (t114)
 *   3 = ST7735  160x80  SPI TFT (t096)
 *   4 = SSD1681 200x200 SPI E-Paper (t-echo)
 *   5 = SSD1680 250x122 SPI E-Paper (mesh-pocket)
 * ============================================================================ */
    .syntax unified
    .thumb
    .include "meshcore_consts.inc"
    .include "board_desc_consts.inc"

#if defined(TARGET_BOARD_PROMICRO)
#  define ARM_DISP_SSD1306  1
#  define ARM_DISP_ST7789   0
#  define ARM_DISP_ST7735   0
#  define ARM_DISP_SSD1681  0
#  define ARM_DISP_SSD1680  0
#  define DISP_DMA_BUF_SIZE 148
#elif defined(TARGET_BOARD_T114)
#  define ARM_DISP_SSD1306  0
#  define ARM_DISP_ST7789   1
#  define ARM_DISP_ST7735   0
#  define ARM_DISP_SSD1681  0
#  define ARM_DISP_SSD1680  0
#  define DISP_DMA_BUF_SIZE 488
#elif defined(TARGET_BOARD_T096)
#  define ARM_DISP_SSD1306  0
#  define ARM_DISP_ST7789   0
#  define ARM_DISP_ST7735   1
#  define ARM_DISP_SSD1681  0
#  define ARM_DISP_SSD1680  0
#  define DISP_DMA_BUF_SIZE 324
#elif defined(TARGET_BOARD_T_ECHO)
#  define ARM_DISP_SSD1306  0
#  define ARM_DISP_ST7789   0
#  define ARM_DISP_ST7735   0
#  define ARM_DISP_SSD1681  1
#  define ARM_DISP_SSD1680  0
#  define DISP_DMA_BUF_SIZE 404
#elif defined(TARGET_BOARD_MESH_POCKET)
#  define ARM_DISP_SSD1306  0
#  define ARM_DISP_ST7789   0
#  define ARM_DISP_ST7735   0
#  define ARM_DISP_SSD1681  0
#  define ARM_DISP_SSD1680  1
#  define DISP_DMA_BUF_SIZE 260
#else
#  define ARM_DISP_SSD1306  1
#  define ARM_DISP_ST7789   1
#  define ARM_DISP_ST7735   1
#  define ARM_DISP_SSD1681  1
#  define ARM_DISP_SSD1680  1
#  define DISP_DMA_BUF_SIZE 488
#endif
#define ARM_DISP_HAS_SPI (ARM_DISP_ST7789 || ARM_DISP_ST7735 || ARM_DISP_SSD1681 || ARM_DISP_SSD1680)
#define ARM_DISP_HAS_TFT (ARM_DISP_ST7789 || ARM_DISP_ST7735)
#define ARM_DISP_HAS_EPD (ARM_DISP_SSD1681 || ARM_DISP_SSD1680)

    .equ NRF_TWIM0_BASE,        0x40003000
    .equ TWIM_TASKS_STARTRX,    0x000
    .equ TWIM_TASKS_STARTTX,    0x008
    .equ TWIM_TASKS_STOP,       0x014
    .equ TWIM_EVENTS_STOPPED,   0x104
    .equ TWIM_EVENTS_ERROR,     0x124
    .equ TWIM_SHORTS,           0x200
    .equ TWIM_ERRORSRC,         0x4C4
    .equ TWIM_ENABLE,           0x500
    .equ TWIM_PSEL_SCL,         0x508
    .equ TWIM_PSEL_SDA,         0x50C
    .equ TWIM_FREQUENCY,        0x524
    .equ TWIM_RXD_PTR,          0x534
    .equ TWIM_RXD_MAXCNT,       0x538
    .equ TWIM_RXD_AMOUNT,       0x53C
    .equ TWIM_TXD_PTR,          0x544
    .equ TWIM_TXD_MAXCNT,       0x548
    .equ TWIM_ADDRESS,          0x588
    .equ TWIM_FREQ_100K,        0x01980000
    .equ TWIM_FREQ_400K,        0x06400000

    .equ NRF_P0_BASE,           0x50000000
    .equ NRF_P1_BASE,           0x50000300
    .equ GPIO_OUTSET,           0x508
    .equ GPIO_OUTCLR,           0x50C
    .equ GPIO_IN,               0x510
    .equ GPIO_PIN_CNF,          0x700
    .equ PIN_CNF_I2C_S0D1,      0x0000060C  /* Input, Connect, PullUp, S0D1 */
    .equ PIN_CNF_I2C_OUT_S0D1,  0x0000060D  /* Output, Connect, PullUp, S0D1 (bus clear) */

    .equ NRF_SPIM1_BASE,        0x40004000
    .equ SPIM_TASKS_START,      0x010
    .equ SPIM_TASKS_STOP,       0x014
    .equ SPIM_EVENTS_STOPPED,   0x104
    .equ SPIM_EVENTS_END,       0x118
    .equ SPIM_ENABLE,           0x500
    .equ SPIM_PSEL_SCK,         0x508
    .equ SPIM_PSEL_MOSI,        0x50C
    .equ SPIM_PSEL_MISO,        0x510
    .equ SPIM_FREQUENCY,        0x524
    .equ SPIM_TXD_PTR,          0x544
    .equ SPIM_TXD_MAXCNT,       0x548
    .equ SPIM_RXD_MAXCNT,       0x538
    .equ SPIM_CONFIG,           0x554
    .equ SPIM_FREQ_8M,          0x80000000
    .equ SPIM_FREQ_4M,          0x40000000


    .section .bss.disp_dma_buf, "aw", %nobits
    .balign 4
disp_dma_buf:
    .space DISP_DMA_BUF_SIZE

#if ARM_DISP_SSD1681
    .section .bss.epd200_fb, "aw", %nobits
    .balign 4
epd200_fb:
    .space 5000                     /* 25 cols x 200B rotated 270 deg SSD1681 RAM snapshot */
#endif

    .section .bss.twim, "aw", %nobits
    .balign 4
twim_rx_bounce:
    .space 64
twim0_inited:
    .word 0

    .section .bss.disp, "aw", %nobits
    .balign 4
disp_on_flag:
    .word 0
disp_last_hash:
    .word 0
#if ARM_DISP_SSD1681
epd_sync_pending:
    .word 0                         /* 0=idle, 1=sync frozen epd200_fb -> base RAM 0x26 */
#endif

/* Internal helper: _twim_cfg_pin(u32 pin=r0, u32 cnf=r1) */
    .section .text._twim_cfg_pin, "ax", %progbits
    .balign 4
    .type _twim_cfg_pin, %function
    .thumb_func
_twim_cfg_pin:
    cmp     r0, #0xFF
    beq     2f
    cmp     r0, #32
    bhs     1f
    ldr     r2, =NRF_P0_BASE
    mov     r3, r0
    b       3f
1:
    ldr     r2, =NRF_P1_BASE
    subs    r3, r0, #32
3:
    add     r2, r2, #GPIO_PIN_CNF
    str     r1, [r2, r3, lsl #2]
2:
    bx      lr
    .size _twim_cfg_pin, . - _twim_cfg_pin
    .ltorg

/* Internal helper: _twim_wait_done(r3=NRF_TWIM0_BASE) -> r0: 0=ok, err=errorsrc|0x100, timeout=0x200 */
    .section .text._twim_wait_done, "ax", %progbits
    .balign 4
    .type _twim_wait_done, %function
    .thumb_func
_twim_wait_done:
    ldr     r2, =200000
1:
    ldr     r0, [r3, #TWIM_EVENTS_STOPPED]
    cmp     r0, #0
    bne     .Ltwd_ok
    ldr     r0, [r3, #TWIM_EVENTS_ERROR]
    cmp     r0, #0
    bne     .Ltwd_err
    subs    r2, r2, #1
    bne     1b
    /* Timeout: force STOP and wait briefly */
    movs    r0, #0
    str     r0, [r3, #TWIM_EVENTS_STOPPED]
    movs    r0, #1
    str     r0, [r3, #TWIM_TASKS_STOP]
    ldr     r2, =40000
2:
    ldr     r0, [r3, #TWIM_EVENTS_STOPPED]
    cmp     r0, #0
    bne     3f
    subs    r2, r2, #1
    bne     2b
3:
    mov     r0, #0x200
    bx      lr
.Ltwd_err:
    ldr     r1, [r3, #TWIM_ERRORSRC]
    str     r1, [r3, #TWIM_ERRORSRC]        /* W1C */
    movs    r0, #0
    str     r0, [r3, #TWIM_EVENTS_ERROR]
    str     r0, [r3, #TWIM_EVENTS_STOPPED]
    movs    r0, #1
    str     r0, [r3, #TWIM_TASKS_STOP]
    ldr     r2, =40000
4:
    ldr     r0, [r3, #TWIM_EVENTS_STOPPED]
    cmp     r0, #0
    bne     5f
    subs    r2, r2, #1
    bne     4b
5:
    orr     r0, r1, #0x100
    bx      lr
.Ltwd_ok:
    movs    r0, #0
    bx      lr
    .size _twim_wait_done, . - _twim_wait_done
    .ltorg

/* ----------------------------------------------------------------------------
 * void hal_twim_init()
 * Initializes TWIM0 I2C master at 100 kHz with S0D1 pull-up open-drain pins
 * and 9-clock bus recovery if SDA is held low by a slave. Idempotent.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_twim_init, "ax", %progbits
    .balign 4
    .global hal_i2c_init
    .type hal_i2c_init, %function
    .thumb_func
hal_i2c_init:
    .global hal_twim_init
    .type hal_twim_init, %function
    .thumb_func
hal_twim_init:
    push    {r4-r6, lr}
    ldr     r0, =twim0_inited
    ldr     r1, [r0]
    cmp     r1, #0
    bne     .Lti_done

    ldr     r4, =g_board_desc
    ldrb    r5, [r4, #BDESC_I2C_SDA]
    cmp     r5, #0xFF
    beq     .Lti_done
    ldrb    r6, [r4, #BDESC_I2C_SCL]
    cmp     r6, #0xFF
    beq     .Lti_done

    ldr     r3, =NRF_TWIM0_BASE
    movs    r0, #0
    str     r0, [r3, #TWIM_ENABLE]

    /* Configure SDA & SCL as S0D1 input + pull-up */
    mov     r0, r5
    ldr     r1, =PIN_CNF_I2C_S0D1
    bl      _twim_cfg_pin
    mov     r0, r6
    ldr     r1, =PIN_CNF_I2C_S0D1
    bl      _twim_cfg_pin

    /* If SDA is stuck low, clock SCL 9 times in open-drain S0D1 to release bus */
    mov     r0, r5
    bl      hal_gpio_read
    cmp     r0, #0
    bne     .Lti_enable
    mov     r0, r6
    movs    r1, #1
    bl      hal_gpio_write
    mov     r0, r6
    ldr     r1, =PIN_CNF_I2C_OUT_S0D1
    bl      _twim_cfg_pin
    movs    r4, #9
.Lti_rec_lp:
    mov     r0, r6; movs r1, #0; bl hal_gpio_write
    movs    r2, #200
1:  subs    r2, r2, #1; bne 1b
    mov     r0, r6; movs r1, #1; bl hal_gpio_write
    movs    r2, #200
2:  subs    r2, r2, #1; bne 2b
    subs    r4, r4, #1
    bne     .Lti_rec_lp
    mov     r0, r6
    ldr     r1, =PIN_CNF_I2C_S0D1
    bl      _twim_cfg_pin

.Lti_enable:
    ldr     r3, =NRF_TWIM0_BASE
    str     r6, [r3, #TWIM_PSEL_SCL]
    str     r5, [r3, #TWIM_PSEL_SDA]
    ldr     r0, =TWIM_FREQ_100K
    str     r0, [r3, #TWIM_FREQUENCY]
    /* Leave TWIM0 disabled between transfers (0 uA in sleep; enabled per-op) */
    movs    r0, #0
    str     r0, [r3, #TWIM_ENABLE]
    ldr     r0, =twim0_inited
    movs    r1, #1
    str     r1, [r0]
.Lti_done:
    pop     {r4-r6, pc}
    .size hal_twim_init, . - hal_twim_init
    .ltorg

/* u32 hal_twim_write(u32 addr7, const u8 *buf, u32 len) -> 0=ok, 1=err */
    .section .text.hal_twim_write, "ax", %progbits
    .balign 4
    .global hal_i2c_write
    .type hal_i2c_write, %function
    .thumb_func
hal_i2c_write:
    .global hal_twim_write
    .type hal_twim_write, %function
    .thumb_func
hal_twim_write:
    push    {r4-r6, lr}
    mov     r4, r0                  /* addr7 */
    mov     r5, r2                  /* len */
    cmp     r5, #0
    beq     .Ltw_ok
    cmp     r5, #144
    it      hi
    movhi   r5, #144

    /* Copy to RAM bounce buffer for EasyDMA */
    ldr     r6, =disp_dma_buf
    movs    r0, #0
1:
    ldrb    r3, [r1, r0]
    strb    r3, [r6, r0]
    adds    r0, r0, #1
    cmp     r0, r5
    blo     1b

    ldr     r3, =NRF_TWIM0_BASE
    movs    r0, #6
    str     r0, [r3, #TWIM_ENABLE]
    str     r4, [r3, #TWIM_ADDRESS]
    str     r6, [r3, #TWIM_TXD_PTR]
    str     r5, [r3, #TWIM_TXD_MAXCNT]
    mov     r0, #(1 << 9)           /* SHORTS: LASTTX_STOP */
    str     r0, [r3, #TWIM_SHORTS]
    movs    r0, #0
    str     r0, [r3, #TWIM_EVENTS_STOPPED]
    str     r0, [r3, #TWIM_EVENTS_ERROR]
    movs    r0, #7
    str     r0, [r3, #TWIM_ERRORSRC]
    movs    r0, #1
    str     r0, [r3, #TWIM_TASKS_STARTTX]

    bl      _twim_wait_done
    movs    r1, #0
    str     r1, [r3, #TWIM_ENABLE]
    cmp     r0, #0
    bne     .Ltw_err
.Ltw_ok:
    movs    r0, #0
    pop     {r4-r6, pc}
.Ltw_err:
    movs    r0, #1
    pop     {r4-r6, pc}
    .size hal_twim_write, . - hal_twim_write
    .ltorg

/* u32 hal_twim_read(u32 addr7, u8 *rx_buf, u32 rx_len) -> 0=ok, 1=err */
    .section .text.hal_twim_read, "ax", %progbits
    .balign 4
    .global hal_i2c_read
    .type hal_i2c_read, %function
    .thumb_func
hal_i2c_read:
    .global hal_twim_read
    .type hal_twim_read, %function
    .thumb_func
hal_twim_read:
    push    {r4-r7, lr}
    mov     r4, r0                  /* addr7 */
    mov     r5, r1                  /* rx_buf */
    mov     r6, r2                  /* rx_len */
    cmp     r6, #0
    beq     .Ltr_ok
    cmp     r6, #64
    it      hi
    movhi   r6, #64

    ldr     r7, =twim_rx_bounce
    ldr     r3, =NRF_TWIM0_BASE
    movs    r0, #6
    str     r0, [r3, #TWIM_ENABLE]
    str     r4, [r3, #TWIM_ADDRESS]
    str     r7, [r3, #TWIM_RXD_PTR]
    str     r6, [r3, #TWIM_RXD_MAXCNT]
    mov     r0, #(1 << 12)          /* SHORTS: LASTRX_STOP */
    str     r0, [r3, #TWIM_SHORTS]
    movs    r0, #0
    str     r0, [r3, #TWIM_EVENTS_STOPPED]
    str     r0, [r3, #TWIM_EVENTS_ERROR]
    movs    r0, #7
    str     r0, [r3, #TWIM_ERRORSRC]
    movs    r0, #1
    str     r0, [r3, #TWIM_TASKS_STARTRX]

    bl      _twim_wait_done
    movs    r1, #0
    str     r1, [r3, #TWIM_ENABLE]
    cmp     r0, #0
    bne     .Ltr_err

    movs    r0, #0
1:
    ldrb    r1, [r7, r0]
    strb    r1, [r5, r0]
    adds    r0, r0, #1
    cmp     r0, r6
    blo     1b
.Ltr_ok:
    movs    r0, #0
    pop     {r4-r7, pc}
.Ltr_err:
    movs    r0, #1
    pop     {r4-r7, pc}
    .size hal_twim_read, . - hal_twim_read
    .ltorg

/* u32 hal_twim_write_read(u32 addr7=r0, const u8 *tx=r1, u32 tx_len=r2,
 *                         u8 *rx=r3, [sp+0]=rx_len) -> 0=ok, 1=err */
    .section .text.hal_twim_write_read, "ax", %progbits
    .balign 4
    .global hal_i2c_write_read
    .type hal_i2c_write_read, %function
    .thumb_func
hal_i2c_write_read:
    .global hal_twim_write_read
    .type hal_twim_write_read, %function
    .thumb_func
hal_twim_write_read:
    push    {r4-r8, lr}             /* 24 bytes; rx_len at [sp, #24] */
    mov     r4, r0                  /* addr7 */
    mov     r5, r2                  /* tx_len */
    mov     r6, r3                  /* rx_buf */
    ldr     r7, [sp, #24]           /* rx_len */
    cmp     r5, #0
    beq     .Ltwr_err
    cmp     r7, #0
    beq     .Ltwr_err
    cmp     r5, #144
    it      hi
    movhi   r5, #144
    cmp     r7, #64
    it      hi
    movhi   r7, #64

    /* Copy TX to EasyDMA RAM bounce */
    ldr     r8, =disp_dma_buf
    movs    r0, #0
1:
    ldrb    r2, [r1, r0]
    strb    r2, [r8, r0]
    adds    r0, r0, #1
    cmp     r0, r5
    blo     1b

    ldr     r1, =twim_rx_bounce
    ldr     r3, =NRF_TWIM0_BASE
    movs    r0, #6
    str     r0, [r3, #TWIM_ENABLE]
    str     r4, [r3, #TWIM_ADDRESS]
    str     r8, [r3, #TWIM_TXD_PTR]
    str     r5, [r3, #TWIM_TXD_MAXCNT]
    str     r1, [r3, #TWIM_RXD_PTR]
    str     r7, [r3, #TWIM_RXD_MAXCNT]
    movw    r0, #((1 << 7) | (1 << 12)) /* SHORTS: LASTTX_STARTRX | LASTRX_STOP */
    str     r0, [r3, #TWIM_SHORTS]
    movs    r0, #0
    str     r0, [r3, #TWIM_EVENTS_STOPPED]
    str     r0, [r3, #TWIM_EVENTS_ERROR]
    movs    r0, #7
    str     r0, [r3, #TWIM_ERRORSRC]
    movs    r0, #1
    str     r0, [r3, #TWIM_TASKS_STARTTX]

    bl      _twim_wait_done
    movs    r1, #0
    str     r1, [r3, #TWIM_ENABLE]
    cmp     r0, #0
    bne     .Ltwr_err

    ldr     r1, =twim_rx_bounce
    movs    r0, #0
2:
    ldrb    r2, [r1, r0]
    strb    r2, [r6, r0]
    adds    r0, r0, #1
    cmp     r0, r7
    blo     2b
    movs    r0, #0
    pop     {r4-r8, pc}
.Ltwr_err:
    movs    r0, #1
    pop     {r4-r8, pc}
    .size hal_twim_write_read, . - hal_twim_write_read
    .ltorg

/* u32 hal_twim_probe(u32 addr7=r0) -> 0=ACK, 1=ANACK (absent), 2=stuck/timeout */
    .section .text.hal_twim_probe, "ax", %progbits
    .balign 4
    .global hal_i2c_probe
    .type hal_i2c_probe, %function
    .thumb_func
hal_i2c_probe:
    .global hal_twim_probe
    .type hal_twim_probe, %function
    .thumb_func
hal_twim_probe:
    push    {r4, lr}
    mov     r4, r0
    ldr     r1, =disp_dma_buf
    movs    r0, #0
    strb    r0, [r1, #0]
    ldr     r3, =NRF_TWIM0_BASE
    movs    r0, #6
    str     r0, [r3, #TWIM_ENABLE]
    str     r4, [r3, #TWIM_ADDRESS]
    str     r1, [r3, #TWIM_TXD_PTR]
    movs    r0, #1
    str     r0, [r3, #TWIM_TXD_MAXCNT]
    mov     r0, #(1 << 9)           /* LASTTX_STOP */
    str     r0, [r3, #TWIM_SHORTS]
    movs    r0, #0
    str     r0, [r3, #TWIM_EVENTS_STOPPED]
    str     r0, [r3, #TWIM_EVENTS_ERROR]
    movs    r0, #7
    str     r0, [r3, #TWIM_ERRORSRC]
    movs    r0, #1
    str     r0, [r3, #TWIM_TASKS_STARTTX]

    bl      _twim_wait_done
    movs    r1, #0
    str     r1, [r3, #TWIM_ENABLE]
    cmp     r0, #0
    beq     .Ltp_ack
    tst     r0, #0x200
    bne     .Ltp_stuck
    tst     r0, #0x02               /* ERRORSRC.ANACK = bit 1 */
    bne     .Ltp_nack
.Ltp_ack:
    movs    r0, #0
    pop     {r4, pc}
.Ltp_nack:
    movs    r0, #1
    pop     {r4, pc}
.Ltp_stuck:
    movs    r0, #2
    pop     {r4, pc}
    .size hal_twim_probe, . - hal_twim_probe
    .ltorg

#if ARM_DISP_HAS_SPI
/* Internal: SPIM1 display SPI init & command helper */
    .section .text._disp_spim1_init, "ax", %progbits
    .balign 4
    .type _disp_spim1_init, %function
    .thumb_func
_disp_spim1_init:
    push    {r4-r5, lr}
    ldr     r4, =g_board_desc
    ldrb    r0, [r4, #BDESC_DISP_SCK];  movs r1, #0; bl hal_gpio_cfg_out
    ldrb    r0, [r4, #BDESC_DISP_MOSI]; movs r1, #0; bl hal_gpio_cfg_out
    ldrb    r0, [r4, #BDESC_DISP_CS];   movs r1, #1; bl hal_gpio_cfg_out
    ldrb    r0, [r4, #BDESC_DISP_DC];   movs r1, #0; bl hal_gpio_cfg_out
    ldrb    r0, [r4, #BDESC_DISP_RST];  movs r1, #1; bl hal_gpio_cfg_out

    ldr     r5, =NRF_SPIM1_BASE
    movs    r0, #0
    str     r0, [r5, #SPIM_ENABLE]
    ldrb    r0, [r4, #BDESC_DISP_SCK];  str r0, [r5, #SPIM_PSEL_SCK]
    ldrb    r0, [r4, #BDESC_DISP_MOSI]; str r0, [r5, #SPIM_PSEL_MOSI]
    mov     r0, #0x80000000         /* MISO disconnected */
    str     r0, [r5, #SPIM_PSEL_MISO]
    ldrb    r1, [r4, #BDESC_DISP_TYPE]
    cmp     r1, #2
    beq     1f
    cmp     r1, #3
    beq     1f
    ldr     r0, =SPIM_FREQ_4M
    b       2f
1:
    ldr     r0, =SPIM_FREQ_8M
2:
    str     r0, [r5, #SPIM_FREQUENCY]
    movs    r0, #0
    str     r0, [r5, #SPIM_CONFIG]
    /* Leave SPIM1 disabled between display transfers (0 uA in sleep) */
    str     r0, [r5, #SPIM_ENABLE]
    pop     {r4-r5, pc}
    .size _disp_spim1_init, . - _disp_spim1_init
    .ltorg

/* Internal: _disp_spi_tx(const u8 *buf, u32 len) via SPIM1 RAM bounce */
    .section .text._disp_spi_tx, "ax", %progbits
    .balign 4
    .type _disp_spi_tx, %function
    .thumb_func
_disp_spi_tx:
    push    {r4-r5, lr}
    cmp     r1, #0
    beq     3f
    movw    r2, #(DISP_DMA_BUF_SIZE - 4)
    cmp     r1, r2
    it      hi
    movhi   r1, r2
    ldr     r4, =disp_dma_buf
    cmp     r0, r4
    beq     .Ldst_ready
    movs    r2, #0
1:
    ldrb    r3, [r0, r2]
    strb    r3, [r4, r2]
    adds    r2, r2, #1
    cmp     r2, r1
    blo     1b
.Ldst_ready:

    ldr     r5, =NRF_SPIM1_BASE
    movs    r0, #7
    str     r0, [r5, #SPIM_ENABLE]
    str     r4, [r5, #SPIM_TXD_PTR]
    str     r1, [r5, #SPIM_TXD_MAXCNT]
    movs    r0, #0
    str     r0, [r5, #SPIM_RXD_MAXCNT]
    str     r0, [r5, #SPIM_EVENTS_END]
    str     r0, [r5, #SPIM_EVENTS_STOPPED]
    movs    r0, #1
    str     r0, [r5, #SPIM_TASKS_START]
    ldr     r2, =200000
2:
    ldr     r0, [r5, #SPIM_EVENTS_END]
    cmp     r0, #0
    bne     21f
    subs    r2, r2, #1
    bne     2b
21:
    movs    r0, #1
    str     r0, [r5, #SPIM_TASKS_STOP]
    ldr     r2, =10000
22:
    ldr     r0, [r5, #SPIM_EVENTS_STOPPED]
    cmp     r0, #0
    bne     3f
    subs    r2, r2, #1
    bne     22b
3:
    movs    r0, #0
    str     r0, [r5, #SPIM_ENABLE]
    dsb
    pop     {r4-r5, pc}
    .size _disp_spi_tx, . - _disp_spi_tx
    .ltorg

/* Internal: _disp_spi_cmd(u8 cmd, const u8 *data, u32 len) */
    .section .text._disp_spi_cmd, "ax", %progbits
    .balign 4
    .type _disp_spi_cmd, %function
    .thumb_func
_disp_spi_cmd:
    push    {r4-r7, lr}
    sub     sp, sp, #4
    mov     r4, r0                  /* cmd */
    mov     r5, r1                  /* data */
    mov     r6, r2                  /* len */
    ldr     r7, =g_board_desc

    ldrb    r0, [r7, #BDESC_DISP_CS]; movs r1, #0; bl hal_gpio_write
    ldrb    r0, [r7, #BDESC_DISP_DC]; movs r1, #0; bl hal_gpio_write
    strb    r4, [sp, #0]
    mov     r0, sp
    movs    r1, #1
    bl      _disp_spi_tx

    cmp     r6, #0
    beq     1f
    ldrb    r0, [r7, #BDESC_DISP_DC]; movs r1, #1; bl hal_gpio_write
    mov     r0, r5
    mov     r1, r6
    bl      _disp_spi_tx
1:
    ldrb    r0, [r7, #BDESC_DISP_CS]; movs r1, #1; bl hal_gpio_write
    add     sp, sp, #4
    pop     {r4-r7, pc}
    .size _disp_spi_cmd, . - _disp_spi_cmd
    .ltorg
#endif /* ARM_DISP_HAS_SPI */

#if ARM_DISP_HAS_EPD
/* Internal: _epd_wait_busy() — wait up to 2.5s for EPD BUSY pin to go LOW */
    .section .text._epd_wait_busy, "ax", %progbits
    .balign 4
    .type _epd_wait_busy, %function
    .thumb_func
_epd_wait_busy:
    push    {r4-r5, lr}
    ldr     r4, =g_board_desc
    ldrb    r4, [r4, #BDESC_DISP_BUSY]
    cmp     r4, #0xFF
    beq     2f
    movw    r5, #500                /* 500 * 5ms = 2.5s max */
1:
    mov     r0, r4
    bl      hal_gpio_read
    cmp     r0, #0
    beq     2f
    bl      hal_wdt_feed
    movs    r0, #5
    bl      hal_delay_ms
    subs    r5, r5, #1
    bne     1b
2:
    pop     {r4-r5, pc}
    .size _epd_wait_busy, . - _epd_wait_busy
    .ltorg
#endif /* ARM_DISP_HAS_EPD */

#if ARM_DISP_SSD1681
/* Internal: u32 _epd200_render_fb(void)
 * Renders all 25 bands of 200x200 mode-3 UI rotated 270 deg (GxEPD2 rot 3)
 * into epd200_fb[5000] and returns FNV-1a hash (| 1) in r0.
 * Register map: r4=fnv_hash, r5=epd200_fb dst, r6=band k (0..24),
 *               r7=disp_dma_buf, r8=fnv_prime, r9=phys_y, r10=px, r11=px>>3. */
    .section .text._epd200_render_fb, "ax", %progbits
    .balign 4
    .type _epd200_render_fb, %function
    .thumb_func
_epd200_render_fb:
    push    {r4-r11, lr}
    sub     sp, sp, #4              /* 8-byte SP alignment for C call */
    ldr     r4, =0x811C9DC5
    ldr     r5, =epd200_fb
    movs    r6, #0
    ldr     r7, =disp_dma_buf
    ldr     r8, =0x01000193
.Le2r_band:
    /* Render 8 visual rows (py = 8*k .. 8*k+7) into disp_dma_buf (200B) */
    movs    r0, #3                  /* mode = 3 (200x200 EPD) */
    lsls    r1, r6, #3              /* band_y0 = 8 * k */
    movs    r2, #8                  /* band_h = 8 */
    mov     r3, r7
    bl      mc_ui_render_last_band

    /* Transpose 8x200 -> 200 vertical bytes (phys_y = 0..199, px = 199 - phys_y) */
    movs    r9, #0                  /* phys_y */
    movs    r10, #199               /* px */
.Le2r_col:
    lsrs    r11, r10, #3            /* px >> 3 */
    and     r12, r10, #7            /* px & 7 */
    movs    r3, #0x80
    lsr     r3, r3, r12             /* src_bit */
    add     r2, r7, r11             /* src_ptr */
    movs    r0, #0                  /* out_byte */
    movs    r1, #8
1:
    ldrb    r12, [r2]
    adds    r2, r2, #25
    lsls    r0, r0, #1
    tst     r12, r3
    it      ne
    orrne   r0, r0, #1
    subs    r1, r1, #1
    bne     1b
    strb    r0, [r5, r9]
    eor     r4, r4, r0
    mul     r4, r4, r8
    adds    r9, r9, #1
    subs    r10, r10, #1
    cmp     r9, #200
    blo     .Le2r_col

    adds    r5, r5, #200
    adds    r6, r6, #1
    cmp     r6, #25
    blo     .Le2r_band

    orr     r0, r4, #1
    add     sp, sp, #4
    pop     {r4-r11, pc}
    .size _epd200_render_fb, . - _epd200_render_fb
    .ltorg

/* Internal: _epd200_tx_fb(u8 ram_cmd=r0, u32 invert_mask=r1)
 * Streams the frozen epd200_fb[5000] snapshot into SSD1681 RAM (0x24 or 0x26).
 * When invert_mask != 0, streams bitwise-inverted bytes (used once on boot/wake). */
    .section .text._epd200_tx_fb, "ax", %progbits
    .balign 4
    .type _epd200_tx_fb, %function
    .thumb_func
_epd200_tx_fb:
    push    {r4-r8, lr}
    sub     sp, sp, #8              /* 6 regs (24B) + 8B = 32B (8-byte aligned) */
    ldr     r4, =g_board_desc
    mov     r5, r0                  /* ram_cmd (0x24 or 0x26) */
    mov     r8, r1                  /* 0x00 normal or 0xFF inverted */
    ldr     r6, =epd200_fb          /* src column ptr */
    movs    r7, #0                  /* band k = 0..24 (phys_x byte col) */
.Le2t_band:
    strb    r7, [sp, #0]
    movs    r0, #0x4E
    mov     r1, sp
    movs    r2, #1
    bl      _disp_spi_cmd
    movs    r0, #0x4F
    ldr     r1, =.Lepd_zero2
    movs    r2, #2
    bl      _disp_spi_cmd

    ldrb    r0, [r4, #BDESC_DISP_CS]
    movs    r1, #0
    bl      hal_gpio_write
    ldrb    r0, [r4, #BDESC_DISP_DC]
    movs    r1, #0
    bl      hal_gpio_write
    strb    r5, [sp, #4]
    add     r0, sp, #4
    movs    r1, #1
    bl      _disp_spi_tx
    ldrb    r0, [r4, #BDESC_DISP_DC]
    movs    r1, #1
    bl      hal_gpio_write

    cmp     r8, #0
    beq     2f
    ldr     r0, =disp_dma_buf
    movs    r1, #0
1:  ldr     r2, [r6, r1]
    mvn     r2, r2
    str     r2, [r0, r1]
    adds    r1, r1, #4
    cmp     r1, #200
    blo     1b
    b       3f
2:  mov     r0, r6
3:  movs    r1, #200
    bl      _disp_spi_tx
    ldrb    r0, [r4, #BDESC_DISP_CS]
    movs    r1, #1
    bl      hal_gpio_write

    adds    r6, r6, #200
    adds    r7, r7, #1
    cmp     r7, #25
    blo     .Le2t_band

    add     sp, sp, #8
    pop     {r4-r8, pc}
    .size _epd200_tx_fb, . - _epd200_tx_fb
    .ltorg
#endif /* ARM_DISP_SSD1681 */


/* ----------------------------------------------------------------------------
 * void hal_display_init()
 * Dispatches board-specific display init sequence.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_display_init, "ax", %progbits
    .balign 4
    .global hal_display_init
    .type hal_display_init, %function
    .thumb_func
hal_display_init:
    push    {r4-r5, lr}
    sub     sp, sp, #4
    ldr     r4, =g_board_desc
    ldr     r0, =disp_last_hash
    movs    r1, #0
    str     r1, [r0]

    ldrb    r5, [r4, #BDESC_DISP_TYPE]
#if ARM_DISP_SSD1306
    cmp     r5, #1
    beq     .Ldisp_ssd1306
#endif
#if ARM_DISP_ST7789
    cmp     r5, #2
    beq     .Ldisp_st7789
#endif
#if ARM_DISP_ST7735
    cmp     r5, #3
    beq     .Ldisp_st7735
#endif
#if ARM_DISP_SSD1681
    cmp     r5, #4
    beq     .Ldisp_epaper
#endif
#if ARM_DISP_SSD1680
    cmp     r5, #5
    beq     .Ldisp_epaper
#endif
    b       .Ldisp_done

#if ARM_DISP_SSD1306
/* Type 1: SSD1306 I2C OLED (promicro)
 * Phase 2 #20: initialize with display OFF (0xAE), clear all 8 pages of GDDRAM
 * (1024 bytes) while panel is dark, THEN issue display ON (0xAF)! */
.Ldisp_ssd1306:
    push    {r6-r7}
    bl      hal_twim_init
    ldrb    r6, [r4, #BDESC_DISP_I2C_ADDR]
    mov     r0, r6
    ldr     r1, =.Lssd1306_init_seq
    movs    r2, #25                 /* 0x00 + 24 init cmds ending with 0xA6 (display still OFF 0xAE) */
    bl      hal_twim_write

    /* Clear all 8 pages (128 columns each) while display is OFF (0xAE) */
    movs    r7, #0
.Lssd_clr_page:
    sub     sp, sp, #8
    movs    r0, #0x00; strb r0, [sp, #0]
    movs    r0, #0x22; strb r0, [sp, #1]
    strb    r7, [sp, #2]            /* page start */
    strb    r7, [sp, #3]            /* page end */
    movs    r0, #0x21; strb r0, [sp, #4]
    movs    r0, #0x00; strb r0, [sp, #5]
    movs    r0, #0x7F; strb r0, [sp, #6]
    mov     r0, r6
    mov     r1, sp
    movs    r2, #7
    bl      hal_twim_write
    add     sp, sp, #8

    /* Write 129-byte zeroed data row ([0x40, 0x00 * 128]) */
    mov     r0, r6
    ldr     r1, =.Lssd1306_zero_row
    movs    r2, #129
    bl      hal_twim_write

    adds    r7, r7, #1
    cmp     r7, #8
    blo     .Lssd_clr_page

    /* Leave panel OFF (0xAE, disp_on_flag=1 INITED_DARK) until first hal_display_blit_1bit */
    ldr     r0, =disp_on_flag
    movs    r1, #1
    str     r1, [r0]
    pop     {r6-r7}
    b       .Ldisp_done
#endif /* ARM_DISP_SSD1306 */

#if ARM_DISP_ST7789
/* Type 2: ST7789 SPI TFT (t114) — uses dedicated P0.03 TFT_VDD_CTL (NOT P0.21 VEXT/GPS_EN!)
 * and keeps backlight OFF (P0.15 HIGH) until first frame! */
.Ldisp_st7789:
    ldrb    r0, [r4, #BDESC_DISP_BL];   movs r1, #1; bl hal_gpio_cfg_out /* backlight OFF (active low) */
    ldrb    r0, [r4, #BDESC_DISP_BUSY]; movs r1, #0; bl hal_gpio_cfg_out /* TFT power ON (active low) */
    bl      _disp_spim1_init
    movs    r0, #10; bl hal_delay_ms
    ldrb    r0, [r4, #BDESC_DISP_RST];  movs r1, #0; bl hal_gpio_write
    movs    r0, #10; bl hal_delay_ms
    ldrb    r0, [r4, #BDESC_DISP_RST];  movs r1, #1; bl hal_gpio_write
    movs    r0, #50; bl hal_delay_ms
    movs    r0, #0x01; movs r1, #0; movs r2, #0; bl _disp_spi_cmd /* SWRESET */
    movs    r0, #50; bl hal_delay_ms
    movs    r0, #0x11; movs r1, #0; movs r2, #0; bl _disp_spi_cmd /* SLPOUT */
    movs    r0, #20; bl hal_delay_ms
    movs    r0, #0x3A; ldr r1, =.Lb_55; movs r2, #1; bl _disp_spi_cmd /* 16-bit */
    movs    r0, #0x36; ldr r1, =.Lb_60; movs r2, #1; bl _disp_spi_cmd /* landscape */
    movs    r0, #0x21; movs r1, #0; movs r2, #0; bl _disp_spi_cmd /* INVON */
    movs    r0, #0x13; movs r1, #0; movs r2, #0; bl _disp_spi_cmd /* NORON */
    ldr     r0, =disp_on_flag
    movs    r1, #1
    str     r1, [r0]
    b       .Ldisp_done
#endif /* ARM_DISP_ST7789 */

#if ARM_DISP_ST7735
/* Type 3: ST7735R 160x80 SPI TFT (Heltec T096 — exact port of t096/src/tft.rs!)
 * Keeps backlight OFF (P1.12 HIGH) and panel OFF until first hal_display_blit_1bit! */
.Ldisp_st7735:
    ldrb    r0, [r4, #BDESC_DISP_BL];  movs r1, #1; bl hal_gpio_cfg_out /* BL off (active low) */
    ldrb    r0, [r4, #BDESC_VEXT_PIN]; movs r1, #1; bl hal_gpio_cfg_out /* VEXT on (P0.26 high) */
    movs    r0, #100; bl hal_delay_ms
    bl      _disp_spim1_init
    ldrb    r0, [r4, #BDESC_DISP_CS];  movs r1, #1; bl hal_gpio_write
    ldrb    r0, [r4, #BDESC_DISP_RST]; movs r1, #1; bl hal_gpio_write
    movs    r0, #2;  bl hal_delay_ms
    ldrb    r0, [r4, #BDESC_DISP_RST]; movs r1, #0; bl hal_gpio_write
    movs    r0, #10; bl hal_delay_ms
    ldrb    r0, [r4, #BDESC_DISP_RST]; movs r1, #1; bl hal_gpio_write
    movs    r0, #2;  bl hal_delay_ms

    movs    r0, #0x11; movs r1, #0; movs r2, #0; bl _disp_spi_cmd /* SLPOUT */
    movs    r0, #120; bl hal_delay_ms

    /* Exact ST7735R timing, power & gamma setup table from t096/src/tft.rs */
    movs    r0, #0xB1; ldr r1, =.Lst7735_b1; movs r2, #3;  bl _disp_spi_cmd
    movs    r0, #0xB2; ldr r1, =.Lst7735_b1; movs r2, #3;  bl _disp_spi_cmd
    movs    r0, #0xB3; ldr r1, =.Lst7735_b3; movs r2, #6;  bl _disp_spi_cmd
    movs    r0, #0xB4; ldr r1, =.Lst7735_b4; movs r2, #1;  bl _disp_spi_cmd
    movs    r0, #0xC0; ldr r1, =.Lst7735_c0; movs r2, #3;  bl _disp_spi_cmd
    movs    r0, #0xC1; ldr r1, =.Lst7735_c1; movs r2, #1;  bl _disp_spi_cmd
    movs    r0, #0xC2; ldr r1, =.Lst7735_c2; movs r2, #2;  bl _disp_spi_cmd
    movs    r0, #0xC3; ldr r1, =.Lst7735_c3; movs r2, #2;  bl _disp_spi_cmd
    movs    r0, #0xC4; ldr r1, =.Lst7735_c4; movs r2, #2;  bl _disp_spi_cmd
    movs    r0, #0xC5; ldr r1, =.Lst7735_c5; movs r2, #1;  bl _disp_spi_cmd
    movs    r0, #0xE0; ldr r1, =.Lst7735_e0; movs r2, #16; bl _disp_spi_cmd
    movs    r0, #0xE1; ldr r1, =.Lst7735_e1; movs r2, #16; bl _disp_spi_cmd
    movs    r0, #0x20; movs r1, #0; movs r2, #0; bl _disp_spi_cmd /* INVOFF */
    movs    r0, #0x3A; ldr r1, =.Lb_05; movs r2, #1; bl _disp_spi_cmd /* 16-bit RGB565 */
    movs    r0, #0x36; ldr r1, =.Lb_a8; movs r2, #1; bl _disp_spi_cmd /* MY|MV|BGR landscape */
    movs    r0, #0x13; movs r1, #0; movs r2, #0; bl _disp_spi_cmd /* NORON */
    ldr     r0, =disp_on_flag
    movs    r1, #1
    str     r1, [r0]
    b       .Ldisp_done
#endif /* ARM_DISP_ST7735 */

#if ARM_DISP_HAS_EPD
/* Type 4/5: E-Paper SSD1681 (t-echo) / SSD1680 (mesh-pocket) */
.Ldisp_epaper:
    ldrb    r0, [r4, #BDESC_DISP_BUSY]; movs r1, #0; bl hal_gpio_cfg_in
    bl      _disp_spim1_init
    ldrb    r0, [r4, #BDESC_DISP_RST];  movs r1, #0; bl hal_gpio_write
    movs    r0, #10; bl hal_delay_ms
    ldrb    r0, [r4, #BDESC_DISP_RST];  movs r1, #1; bl hal_gpio_write
    movs    r0, #10; bl hal_delay_ms
    bl      _epd_wait_busy
    movs    r0, #0x12; movs r1, #0; movs r2, #0; bl _disp_spi_cmd /* SWRESET */
    bl      _epd_wait_busy
#if ARM_DISP_SSD1681 && ARM_DISP_SSD1680
    cmp     r5, #4
    beq     .Ldisp_ssd1681
#endif
#if ARM_DISP_SSD1680
    /* Type 5: SSD1680 250x122 (Mesh Pocket) */
    movs    r0, #0x11; ldr r1, =.Lb_03; movs r2, #1; bl _disp_spi_cmd /* data entry */
    movs    r0, #0x3C; ldr r1, =.Lb_05; movs r2, #1; bl _disp_spi_cmd /* border white */
    movs    r0, #0x18; ldr r1, =.Lb_80; movs r2, #1; bl _disp_spi_cmd /* temp sensor */
    b       .Ldisp_epd_mark
#endif
#if ARM_DISP_SSD1681
.Ldisp_ssd1681:
    /* Type 4: DEPG0150BN SSD1681 200x200 (LilyGO T-Echo, port of t-echo/src/epaper.rs) */
    movs    r0, #0x01; ldr r1, =.Lssd1681_gate;  movs r2, #3;   bl _disp_spi_cmd
    movs    r0, #0x11; ldr r1, =.Lb_07;          movs r2, #1;   bl _disp_spi_cmd /* AM=1 Y-major, Y+ X+ */
    movs    r0, #0x44; ldr r1, =.Lssd1681_xwin;  movs r2, #2;   bl _disp_spi_cmd
    movs    r0, #0x45; ldr r1, =.Lssd1681_ywin;  movs r2, #4;   bl _disp_spi_cmd
    movs    r0, #0x3C; ldr r1, =.Lb_05;          movs r2, #1;   bl _disp_spi_cmd /* border white */
    movs    r0, #0x18; ldr r1, =.Lb_80;          movs r2, #1;   bl _disp_spi_cmd /* internal temp */
    movs    r0, #0x22; ldr r1, =.Lb_b1;          movs r2, #1;   bl _disp_spi_cmd /* load OTP voltages */
    movs    r0, #0x20; movs r1, #0; movs r2, #0;                bl _disp_spi_cmd
    bl      _epd_wait_busy
    movs    r0, #0x32; ldr r1, =.Lssd1681_lut;   movs r2, #153; bl _disp_spi_cmd /* GxEPD2 partial LUT */
    ldr     r0, =epd_sync_pending
    movs    r1, #0
    str     r1, [r0]
#endif
.Ldisp_epd_mark:
    ldr     r0, =disp_on_flag
    movs    r1, #1
    str     r1, [r0]
#endif /* ARM_DISP_HAS_EPD */

.Ldisp_done:
    add     sp, sp, #4
    pop     {r4-r5, pc}
    .size hal_display_init, . - hal_display_init
    .ltorg


/* ----------------------------------------------------------------------------
 * void hal_display_blit_1bit(const u8 *fb1024)
 * Blits rendered UI to all 5 nRF52840 board display classes:
 *   - Type 1 (SSD1306 128x64 OLED, promicro): 8 pages x 128B over TWIM0
 *   - Type 2 (ST7789  240x135 TFT, t114):     135 native RGB565 scanlines (480B)
 *   - Type 3 (ST7735  160x80  TFT, t096):     80  native RGB565 scanlines (320B)
 *   - Type 4 (SSD1681 200x200 EPD, t-echo):   25  8-row E-Paper bands (200B)
 *   - Type 5 (SSD1680 250x122 EPD, pocket):   16  8-row E-Paper bands (256B)
 * ---------------------------------------------------------------------------- */
    .section .text.hal_display_blit_1bit, "ax", %progbits
    .balign 4
    .global hal_display_blit_1bit
    .type hal_display_blit_1bit, %function
    .thumb_func
hal_display_blit_1bit:
    cbnz    r0, 1f
    b       hal_display_off
1:
    push    {r4-r11, lr}
    sub     sp, sp, #12
    mov     r4, r0                  /* fb1024 */
    ldr     r5, =g_board_desc
    ldrb    r0, [r5, #BDESC_DISP_TYPE]
    cmp     r0, #0; beq .Lblit_done
    cmp     r0, #5; bhi .Lblit_done

    /* Wake & re-initialize display hardware cleanly if previously powered off (disp_on_flag == 0) */
    ldr     r6, =disp_on_flag
    ldr     r1, [r6]
    cmp     r1, #0
    bne     1f
    bl      hal_display_init
1:
    ldrb    r0, [r5, #BDESC_DISP_TYPE]
#if ARM_DISP_ST7789
    cmp     r0, #2; beq .Lblit_st7789
#endif
#if ARM_DISP_ST7735
    cmp     r0, #3; beq .Lblit_st7735
#endif
#if ARM_DISP_SSD1681
    cmp     r0, #4; beq .Lblit_epd200
#endif
#if ARM_DISP_SSD1680
    cmp     r0, #5; beq .Lblit_epd250
#endif
#if ARM_DISP_SSD1306
    cmp     r0, #1; bne .Lblit_done

    /* Type 1: SSD1306 128x64 I2C OLED — skip I2C transfer if already lit & frame unchanged */
    ldr     r1, =0x811C9DC5
    ldr     r2, =0x01000193
    mov     r3, #1024
2:  subs    r3, r3, #1
    ldrb    r12, [r4, r3]
    eor     r1, r1, r12
    mul     r1, r1, r2
    cmp     r3, #0
    bne     2b
    orr     r1, r1, #1
    ldr     r6, =disp_on_flag
    ldr     r0, [r6]
    ldr     r7, =disp_last_hash
    cmp     r0, #2
    bne     3f
    ldr     r0, [r7]
    cmp     r0, r1
    beq     .Lblit_done
3:  str     r1, [r7]

    ldrb    r6, [r5, #BDESC_DISP_I2C_ADDR]
    movs    r7, #0
.Lblit_ssd_pg:
    movs    r0, #0x00; strb r0, [sp, #0]
    movs    r0, #0x22; strb r0, [sp, #1]
    strb    r7, [sp, #2]
    strb    r7, [sp, #3]
    movs    r0, #0x21; strb r0, [sp, #4]
    movs    r0, #0x00; strb r0, [sp, #5]
    movs    r0, #0x7F; strb r0, [sp, #6]
    mov     r0, r6
    mov     r1, sp
    movs    r2, #7
    bl      hal_twim_write

    ldr     r8, =disp_dma_buf
    movs    r0, #0x40
    strb    r0, [r8, #0]
    add     r9, r4, r7, lsl #7
    movs    r1, #0
1:  ldrb    r2, [r9, r1]
    adds    r3, r1, #1
    strb    r2, [r8, r3]
    mov     r1, r3
    cmp     r1, #128
    blo     1b
    mov     r0, r6; mov r1, r8; movs r2, #129
    bl      hal_twim_write

    adds    r7, r7, #1
    cmp     r7, #8
    blo     .Lblit_ssd_pg

    ldr     r7, =disp_on_flag
    ldr     r0, [r7]
    cmp     r0, #2
    beq     .Lblit_done
    mov     r0, r6
    ldr     r1, =.Lssd1306_disp_on
    movs    r2, #2
    bl      hal_twim_write
    movs    r0, #2
    str     r0, [r7]
    b       .Lblit_done
#else
    b       .Lblit_done
#endif /* ARM_DISP_SSD1306 */

#if ARM_DISP_ST7789
    /* Type 2: ST7789 240x135 RGB565 TFT (Heltec T114: X_OFF=40, Y_OFF=53) */
.Lblit_st7789:
    movs    r8, #2                  /* mode = 2 (240x135 RGB565) */
    movs    r9, #135                /* rows = 135 */
    movw    r10, #480               /* bytes/row = 480 */
    b       .Lblit_tft_hash
#endif

#if ARM_DISP_ST7735
    /* Type 3: ST7735 160x80 RGB565 TFT (Heltec T096: X_OFF=0, Y_OFF=24) */
.Lblit_st7735:
    movs    r8, #1                  /* mode = 1 (160x80 RGB565) */
    movs    r9, #80                 /* rows = 80 */
    movw    r10, #320               /* bytes/row = 320 */
#endif

#if ARM_DISP_HAS_TFT
.Lblit_tft_hash:
    /* Skip full RGB565 scanline render + SPI stream when already lit & fb unchanged */
    ldr     r1, =0x811C9DC5
    ldr     r2, =0x01000193
    mov     r3, #1024
1:  subs    r3, r3, #1
    ldrb    r12, [r4, r3]
    eor     r1, r1, r12
    mul     r1, r1, r2
    cmp     r3, #0
    bne     1b
    orr     r1, r1, #1
    ldr     r6, =disp_on_flag
    ldr     r0, [r6]
    ldr     r7, =disp_last_hash
    cmp     r0, #2
    bne     2f
    ldr     r0, [r7]
    cmp     r0, r1
    beq     .Lblit_done
2:  str     r1, [r7]

#if ARM_DISP_ST7789 && ARM_DISP_ST7735
    cmp     r8, #2
    beq     3f
#endif
#if ARM_DISP_ST7735
    movs    r0, #0x2A; ldr r1, =.Lst7735_caset; movs r2, #4; bl _disp_spi_cmd
    movs    r0, #0x2B; ldr r1, =.Lst7735_raset; movs r2, #4; bl _disp_spi_cmd
#if ARM_DISP_ST7789
    b       .Lblit_tft_stream
#endif
#endif
#if ARM_DISP_ST7789
3:  movs    r0, #0x2A; ldr r1, =.Lst7789_caset; movs r2, #4; bl _disp_spi_cmd
    movs    r0, #0x2B; ldr r1, =.Lst7789_raset; movs r2, #4; bl _disp_spi_cmd
#endif

.Lblit_tft_stream:
    ldrb    r0, [r5, #BDESC_DISP_CS]; movs r1, #0; bl hal_gpio_write
    ldrb    r0, [r5, #BDESC_DISP_DC]; movs r1, #0; bl hal_gpio_write
    movs    r0, #0x2C; strb r0, [sp, #0]
    mov     r0, sp; movs r1, #1; bl _disp_spi_tx
    ldrb    r0, [r5, #BDESC_DISP_DC]; movs r1, #1; bl hal_gpio_write

    movs    r6, #0                  /* y = 0 .. rows-1 */
    ldr     r7, =disp_dma_buf
.Lblit_tft_row:
    mov     r0, r8                  /* mode */
    mov     r1, r6                  /* band_y0 = y */
    movs    r2, #1                  /* band_h = 1 scanline */
    mov     r3, r7                  /* disp_dma_buf */
    bl      mc_ui_render_last_band

    mov     r0, r7
    mov     r1, r10
    bl      _disp_spi_tx

    adds    r6, r6, #1
    cmp     r6, r9
    blo     .Lblit_tft_row

    ldrb    r0, [r5, #BDESC_DISP_CS]; movs r1, #1; bl hal_gpio_write

    /* On first frame after init/wake, turn panel ON (0x29) and backlight ON (active low)! */
    ldr     r6, =disp_on_flag
    ldr     r0, [r6]
    cmp     r0, #2; beq .Lblit_done
    movs    r0, #2; str r0, [r6]
    movs    r0, #0x29; movs r1, #0; movs r2, #0; bl _disp_spi_cmd
    ldrb    r0, [r5, #BDESC_DISP_BL]; movs r1, #0; bl hal_gpio_write
    b       .Lblit_done
#endif /* ARM_DISP_HAS_TFT */

#if ARM_DISP_SSD1681
    /* Type 4: SSD1681 200x200 (T-Echo) with async flicker-free partial drive.
     * Frame is rendered once into epd200_fb[5000] so deferred 0x26 sync in hal_display_poll()
     * always mirrors the exact bytes drawn to glass (immune to UI mutations during BUSY). */
.Lblit_epd200:
    bl      hal_display_poll
    cmp     r0, #0
    bne     .Lblit_done

    bl      _epd200_render_fb       /* r0 = FNV-1a hash|1 of epd200_fb[5000] */
    mov     r4, r0
    ldr     r6, =disp_on_flag
    ldr     r0, [r6]                /* prev state: 1=first/wake, 2=active/partial */
    ldr     r7, =disp_last_hash
    cmp     r0, #2
    bne     2f
    ldr     r1, [r7]
    cmp     r1, r4
    beq     .Lblit_done
2:  mov     r11, r0                 /* save prev disp_on_flag */
    str     r4, [r7]
    movs    r0, #2
    str     r0, [r6]

    cmp     r11, #2
    beq     3f
    /* First draw after init/wake: white border + inverse base RAM 0x26 (drives every pixel
     * cleanly in a single 0xCF partial cycle without multi-flash 0xF7 flicker). */
    movs    r0, #0x3C; ldr r1, =.Lb_05; movs r2, #1; bl _disp_spi_cmd
    movs    r0, #0x26
    movs    r1, #0xFF
    bl      _epd200_tx_fb
    b       4f
3:  /* Normal partial update: Hi-Z border (zero border flicker) */
    movs    r0, #0x3C; ldr r1, =.Lb_80; movs r2, #1; bl _disp_spi_cmd
4:  movs    r0, #0x24
    movs    r1, #0x00
    bl      _epd200_tx_fb
    movs    r0, #0x22; ldr r1, =.Lb_cf; movs r2, #1; bl _disp_spi_cmd
    movs    r0, #0x20; movs r1, #0; movs r2, #0;     bl _disp_spi_cmd
    ldr     r6, =epd_sync_pending
    movs    r0, #1
    str     r0, [r6]
    b       .Lblit_done
#endif /* ARM_DISP_SSD1681 */

#if ARM_DISP_SSD1680
    /* Type 5: SSD1680 250x122 (MeshPocket) E-Paper */
.Lblit_epd250:
    bl      hal_display_poll
    cmp     r0, #0
    bne     .Lblit_done
    movs    r8, #4                  /* mode = 4 (250x122 EPD) */
    movs    r9, #122
    movs    r10, #32                /* 32 B/row */

.Lblit_epd_stream:
    /* Pre-hash E-Paper bands in RAM so unchanged 1 Hz ticks never flash E-Paper */
    ldr     r4, =0x811C9DC5
    movs    r6, #0
    ldr     r7, =disp_dma_buf
.Lblit_epd_hash:
    subs    r11, r9, r6
    cmp     r11, #8; it hi; movhi r11, #8
    mov     r0, r8; mov r1, r6; mov r2, r11; mov r3, r7
    bl      mc_ui_render_last_band
    mul     r1, r11, r10
    ldr     r2, =0x01000193
1:  subs    r1, r1, #1
    ldrb    r3, [r7, r1]
    eor     r4, r4, r3
    mul     r4, r4, r2
    cmp     r1, #0
    bne     1b
    adds    r6, r6, r11
    cmp     r6, r9
    blo     .Lblit_epd_hash

    orr     r4, r4, #1
    ldr     r6, =disp_on_flag
    ldr     r0, [r6]
    ldr     r7, =disp_last_hash
    cmp     r0, #2
    bne     2f
    ldr     r0, [r7]
    cmp     r0, r4
    beq     .Lblit_done
2:  str     r4, [r7]
    movs    r0, #2
    str     r0, [r6]

    movs    r0, #0x4E; ldr r1, =.Lepd_zero2; movs r2, #1; bl _disp_spi_cmd
    movs    r0, #0x4F; ldr r1, =.Lepd_zero2; movs r2, #2; bl _disp_spi_cmd

    ldrb    r0, [r5, #BDESC_DISP_CS]; movs r1, #0; bl hal_gpio_write
    ldrb    r0, [r5, #BDESC_DISP_DC]; movs r1, #0; bl hal_gpio_write
    movs    r0, #0x24; strb r0, [sp, #0]
    mov     r0, sp; movs r1, #1; bl _disp_spi_tx
    ldrb    r0, [r5, #BDESC_DISP_DC]; movs r1, #1; bl hal_gpio_write

    movs    r6, #0
    ldr     r7, =disp_dma_buf
.Lblit_epd_band:
    subs    r11, r9, r6
    cmp     r11, #8; it hi; movhi r11, #8
    mov     r0, r8; mov r1, r6; mov r2, r11; mov r3, r7
    bl      mc_ui_render_last_band
    mul     r1, r11, r10
    mov     r0, r7
    bl      _disp_spi_tx
    adds    r6, r6, r11
    cmp     r6, r9
    blo     .Lblit_epd_band

    ldrb    r0, [r5, #BDESC_DISP_CS]; movs r1, #1; bl hal_gpio_write
    movs    r0, #0x22; ldr r1, =.Lb_f7; movs r2, #1; bl _disp_spi_cmd
    movs    r0, #0x20; movs r1, #0; movs r2, #0; bl _disp_spi_cmd
#endif /* ARM_DISP_SSD1680 */

.Lblit_done:
    add     sp, sp, #12
    pop     {r4-r11, pc}
    .size hal_display_blit_1bit, . - hal_display_blit_1bit
    .ltorg


/* ----------------------------------------------------------------------------
 * u32 hal_display_poll() -> 1 if E-Paper refresh is active (BUSY), 0 if idle
 *   Non-blocking: when SSD1681 BUSY drops LOW after an async 0x20 activation,
 *   completes the deferred 0x26 base-RAM sync from the still-valid UI snapshot.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_display_poll, "ax", %progbits
    .balign 4
    .global hal_display_poll
    .type hal_display_poll, %function
    .thumb_func
hal_display_poll:
#if ARM_DISP_HAS_EPD
    push    {r4-r6, lr}
    ldr     r4, =disp_on_flag
    ldr     r0, [r4]
    cmp     r0, #0
    beq     .Ldp_idle
    ldr     r4, =g_board_desc
    ldrb    r5, [r4, #BDESC_DISP_TYPE]
    cmp     r5, #4
    beq     1f
    cmp     r5, #5
    bne     .Ldp_idle
1:  ldrb    r0, [r4, #BDESC_DISP_BUSY]
    cmp     r0, #0xFF
    beq     2f
    bl      hal_gpio_read
    cmp     r0, #0
    bne     .Ldp_busy
2:
#if ARM_DISP_SSD1681
    cmp     r5, #4
    bne     .Ldp_idle
    ldr     r4, =epd_sync_pending
    ldr     r0, [r4]
    cmp     r0, #0
    beq     .Ldp_idle
    movs    r1, #0
    str     r1, [r4]
    movs    r0, #0x26
    movs    r1, #0x00
    bl      _epd200_tx_fb           /* sync frozen epd200_fb -> base RAM 0x26 */
#endif
.Ldp_idle:
    movs    r0, #0
    pop     {r4-r6, pc}
.Ldp_busy:
    movs    r0, #1
    pop     {r4-r6, pc}
    .ltorg
#else
    movs    r0, #0
    bx      lr
#endif
    .size hal_display_poll, . - hal_display_poll

/* ----------------------------------------------------------------------------
 * void hal_display_off()
 * Powers down / blanks panel & backlight when screen timeout expires or mode=off:
 *   - Type 1 (SSD1306 OLED):  0xAE Display OFF over TWIM0
 *   - Type 2 (ST7789 T114):   BL off (HIGH), 0x28 DISPOFF, 0x10 SLPIN, power off (HIGH)
 *   - Type 3 (ST7735 T096):   BL off (HIGH), 0x28 DISPOFF, 0x10 SLPIN
 *   - Type 4/5 (SSD168x EPD): frontlight off (LOW if present), 0x10 0x01 deep sleep
 * ---------------------------------------------------------------------------- */
    .section .text.hal_display_off, "ax", %progbits
    .balign 4
    .global hal_display_off
    .type hal_display_off, %function
    .thumb_func
hal_display_off:
    ldr     r0, =disp_on_flag
    ldr     r1, [r0]
    cmp     r1, #0
    beq     .Ldoff_ret
    push    {r4-r5, lr}
    movs    r1, #0
    str     r1, [r0]
    ldr     r0, =disp_last_hash
    str     r1, [r0]

    ldr     r4, =g_board_desc
    ldrb    r5, [r4, #BDESC_DISP_TYPE]
#if ARM_DISP_SSD1306
    cmp     r5, #1; beq .Ldoff_ssd1306
#endif
#if ARM_DISP_ST7789
    cmp     r5, #2; beq .Ldoff_st7789
#endif
#if ARM_DISP_ST7735
    cmp     r5, #3; beq .Ldoff_st7735
#endif
#if ARM_DISP_SSD1681
    cmp     r5, #4; beq .Ldoff_epd
#endif
#if ARM_DISP_SSD1680
    cmp     r5, #5; beq .Ldoff_epd
#endif
    pop     {r4-r5, pc}

#if ARM_DISP_SSD1306
.Ldoff_ssd1306:
    ldrb    r0, [r4, #BDESC_DISP_I2C_ADDR]
    ldr     r1, =.Lssd1306_disp_off
    movs    r2, #2
    bl      hal_twim_write
    pop     {r4-r5, pc}
#endif

#if ARM_DISP_ST7789
.Ldoff_st7789:
    ldrb    r0, [r4, #BDESC_DISP_BL];   movs r1, #1; bl hal_gpio_write
    movs    r0, #0x28; movs r1, #0; movs r2, #0; bl _disp_spi_cmd
    movs    r0, #0x10; movs r1, #0; movs r2, #0; bl _disp_spi_cmd
    ldrb    r0, [r4, #BDESC_DISP_BUSY]; movs r1, #1; bl hal_gpio_write
    ldrb    r0, [r4, #BDESC_DISP_CS];   movs r1, #0; bl hal_gpio_write
    ldrb    r0, [r4, #BDESC_DISP_DC];   movs r1, #0; bl hal_gpio_write
    ldrb    r0, [r4, #BDESC_DISP_RST];  movs r1, #0; bl hal_gpio_write
    pop     {r4-r5, pc}
#endif

#if ARM_DISP_ST7735
.Ldoff_st7735:
    ldrb    r0, [r4, #BDESC_DISP_BL];   movs r1, #1; bl hal_gpio_write
    movs    r0, #0x28; movs r1, #0; movs r2, #0; bl _disp_spi_cmd
    movs    r0, #0x10; movs r1, #0; movs r2, #0; bl _disp_spi_cmd
    ldrb    r0, [r4, #BDESC_DISP_CS];   movs r1, #0; bl hal_gpio_write
    ldrb    r0, [r4, #BDESC_DISP_RST];  movs r1, #0; bl hal_gpio_write
    pop     {r4-r5, pc}
#endif

#if ARM_DISP_HAS_EPD
.Ldoff_epd:
    /* Drain any in-flight async EPD waveform before entering deep sleep (0x10 0x01) */
    bl      _epd_wait_busy
#if ARM_DISP_SSD1681
    ldr     r0, =epd_sync_pending
    movs    r1, #0
    str     r1, [r0]
#endif
    ldrb    r0, [r4, #BDESC_DISP_BL]
    cmp     r0, #0xFF
    beq     1f
    movs    r1, #0
    bl      hal_gpio_cfg_out
1:  movs    r0, #0x10; ldr r1, =.Lb_01; movs r2, #1; bl _disp_spi_cmd
    pop     {r4-r5, pc}
#endif

.Ldoff_ret:
    bx      lr
    .size hal_display_off, . - hal_display_off
    .ltorg

    .section .rodata.disp, "a", %progbits
#if ARM_DISP_SSD1306
.Lssd1306_init_seq:
    .byte 0x00                      /* control byte: commands (leaves display OFF 0xAE, #20) */
    .byte 0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40
    .byte 0x8D, 0x14, 0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x12
    .byte 0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6
.Lssd1306_disp_on:
    .byte 0x00, 0xAF                /* Display ON (issued only after GDDRAM clear, #20) */
.Lssd1306_disp_off:
    .byte 0x00, 0xAE                /* Display OFF */
.Lssd1306_zero_row:
    .byte 0x40                      /* control byte: GDDRAM data */
    .fill 128, 1, 0x00
#endif
#if ARM_DISP_ST7735
.Lst7735_b1: .byte 0x01, 0x2C, 0x2D
.Lst7735_b3: .byte 0x01, 0x2C, 0x2D, 0x01, 0x2C, 0x2D
.Lst7735_b4: .byte 0x07
.Lst7735_c0: .byte 0xA2, 0x02, 0x84
.Lst7735_c1: .byte 0xC5
.Lst7735_c2: .byte 0x0A, 0x00
.Lst7735_c3: .byte 0x8A, 0x2A
.Lst7735_c4: .byte 0x8A, 0xEE
.Lst7735_c5: .byte 0x0E
.Lst7735_e0: .byte 0x02, 0x1C, 0x07, 0x12, 0x37, 0x32, 0x29, 0x2D, 0x29, 0x25, 0x2B, 0x39, 0x00, 0x01, 0x03, 0x10
.Lst7735_e1: .byte 0x03, 0x1D, 0x07, 0x06, 0x2E, 0x2C, 0x29, 0x2D, 0x2E, 0x2E, 0x37, 0x3F, 0x00, 0x00, 0x02, 0x10
.Lst7735_caset: .byte 0x00, 0x00, 0x00, 0x9F   /* 0..159 */
.Lst7735_raset: .byte 0x00, 0x18, 0x00, 0x67   /* 24..103 */
.Lb_a8: .byte 0xA8
#endif
#if ARM_DISP_ST7789
.Lst7789_caset: .byte 0x00, 0x28, 0x01, 0x17   /* 40..279 (240w, T114) */
.Lst7789_raset: .byte 0x00, 0x35, 0x00, 0xBB   /* 53..187 (135h, T114) */
.Lb_55: .byte 0x55
.Lb_60: .byte 0x60
#endif
#if ARM_DISP_HAS_EPD
.Lepd_zero2:    .byte 0x00, 0x00
.Lb_01: .byte 0x01
.Lb_80: .byte 0x80
#endif
#if ARM_DISP_ST7735 || ARM_DISP_HAS_EPD
.Lb_05: .byte 0x05
#endif
#if ARM_DISP_SSD1681
.Lssd1681_gate: .byte 0xC7, 0x00, 0x00
.Lssd1681_xwin: .byte 0x00, 0x18
.Lssd1681_ywin: .byte 0x00, 0x00, 0xC7, 0x00
.Lssd1681_lut:
    .byte 0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    .byte 0x80, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    .byte 0x40, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    .byte 0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    .byte 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    .byte 0x0F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01
    .byte 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00
    .byte 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    .byte 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    .byte 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    .byte 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    .byte 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    .byte 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    .byte 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    .byte 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    .byte 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    .byte 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    .byte 0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x00, 0x00, 0x00
.Lb_b1: .byte 0xB1
.Lb_cf: .byte 0xCF
.Lb_07: .byte 0x07
#endif
#if ARM_DISP_SSD1680
.Lb_f7: .byte 0xF7
.Lb_03: .byte 0x03
#endif
