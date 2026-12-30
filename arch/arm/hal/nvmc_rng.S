/* ============================================================================
 * MeshCore Pure ARM Thumb-2 — nRF52840 TRNG, NVMC Flash, SAADC Battery & Reset
 * ============================================================================ */
    .syntax unified
    .thumb
    .include "meshcore_consts.inc"

    .equ NRF_RNG_BASE,          0x4000D000
    .equ RNG_TASKS_START,       0x000
    .equ RNG_TASKS_STOP,        0x004
    .equ RNG_EVENTS_VALRDY,     0x100
    .equ RNG_CONFIG,            0x504
    .equ RNG_VALUE,             0x508

    .equ NRF_TEMP_BASE,         0x4000C000
    .equ TEMP_TASKS_START,      0x000
    .equ TEMP_TASKS_STOP,       0x004
    .equ TEMP_EVENTS_DATARDY,   0x100
    .equ TEMP_VALUE,            0x508

    .equ NRF_NVMC_BASE,         0x4001E000
    .equ NVMC_READY,            0x400
    .equ NVMC_CONFIG,           0x504
    .equ NVMC_ERASEPAGE,        0x508

    .equ NRF_SAADC_BASE,        0x40007000
    .equ SAADC_TASKS_START,     0x000
    .equ SAADC_TASKS_SAMPLE,    0x004
    .equ SAADC_TASKS_STOP,      0x008
    .equ SAADC_TASKS_CALIBRATE, 0x00C
    .equ SAADC_EVENTS_STARTED,  0x100
    .equ SAADC_EVENTS_END,      0x104
    .equ SAADC_EVENTS_CALDONE,  0x110
    .equ SAADC_EVENTS_STOPPED,  0x114
    .equ SAADC_ENABLE,          0x500
    .equ SAADC_CH0_PSELP,       0x510
    .equ SAADC_CH0_PSELN,       0x514
    .equ SAADC_CH0_CONFIG,      0x518
    .equ SAADC_RESOLUTION,      0x5F0
    .equ SAADC_OVERSAMPLE,      0x5F4
    .equ SAADC_RESULT_PTR,      0x62C
    .equ SAADC_RESULT_MAXCNT,   0x630

    .equ BATT_DEADBAND_MV,      25

    .equ SCB_AIRCR,             0xE000ED0C
    .equ AIRCR_SYSRESET,        0x05FA0004

    .include "board_desc_consts.inc"

    .bss
    .align 2
saadc_sample_buf:
    .hword 0
    .hword 0
saadc_cal_done:
    .word 0
saadc_ema_q4:
    .word 0
saadc_rep_mv:
    .word 0

    .text

/* ----------------------------------------------------------------------------
 * void hal_rng_fill(u8 *buf, u32 len)
 * Fills buf with hardware TRNG bytes from nRF52840 RNG (0x4000D000),
 * or via SoftDevice SVC if SoftDevice is active.
 * ---------------------------------------------------------------------------- */
    .global hal_rng_fill
    .type hal_rng_fill, %function
    .thumb_func
hal_rng_fill:
    push    {r4-r8, lr}
    mov     r4, r0                  /* buf */
    mov     r5, r1                  /* len */
    mov     r8, r0
    mov     r7, r1
    cmp     r5, #0
    beq     .Lrng_done

    /* If SoftDevice is enabled, route through sd_rand_application_vector_get in <=16B chunks,
     * retrying while NRF_ERROR_SOC_RAND_NOT_ENOUGH_VALUES (0x2007) up to 500 ms! */
    bl      sd_is_enabled
    cmp     r0, #0
    beq     .Lrng_bare

.Lrng_sd_chunk:
    cmp     r5, #0
    beq     .Lrng_done
    mov     r6, r5
    cmp     r6, #16
    it      hi
    movhi   r6, #16
    bl      hal_millis
    mov     r7, r0
1:
    mov     r0, r4
    mov     r1, r6
    bl      sd_rand_application_vector_get
    cmp     r0, #0
    beq     2f
    movw    r1, #0x2007             /* NRF_ERROR_SOC_RAND_NOT_ENOUGH_VALUES */
    cmp     r0, r1
    bne     3f
    bl      hal_wdt_feed
    bl      hal_millis
    subs    r0, r0, r7
    cmp     r0, #500
    blo     1b
3:
    /* SoftDevice cannot deliver: take the chunk from our own pool, which is fed by every
     * earlier hardware output. It must never be guessable from the uptime alone. */
    bl      hal_millis
    mov     r2, r0
    mov     r0, r4
    mov     r1, r6
    bl      mc_rng_pool_extract
    b       5f
2:
    mov     r0, r4
    mov     r1, r6
    bl      mc_rng_pool_stir
5:
    add     r4, r4, r6
    subs    r5, r5, r6
    b       .Lrng_sd_chunk

.Lrng_bare:
    ldr     r6, =NRF_RNG_BASE
    movs    r0, #1                  /* Digital error correction (DERCEN) */
    str     r0, [r6, #RNG_CONFIG]
    movs    r0, #0
    str     r0, [r6, #RNG_EVENTS_VALRDY]
    movs    r0, #1
    str     r0, [r6, #RNG_TASKS_START]

.Lrng_loop:
    ldr     r1, =200000
1:
    ldr     r0, [r6, #RNG_EVENTS_VALRDY]
    cmp     r0, #0
    bne     2f
    subs    r1, r1, #1
    bne     1b
2:
    movs    r0, #0
    str     r0, [r6, #RNG_EVENTS_VALRDY]
    ldrb    r0, [r6, #RNG_VALUE]
    strb    r0, [r4], #1
    subs    r5, r5, #1
    bne     .Lrng_loop

    movs    r0, #1
    str     r0, [r6, #RNG_TASKS_STOP]
    mov     r0, r8
    mov     r1, r7
    bl      mc_rng_pool_stir

.Lrng_done:
    pop     {r4-r8, pc}
    .size hal_rng_fill, . - hal_rng_fill


/* ----------------------------------------------------------------------------
 * NVMC Flash Read / Erase Page / Write helpers
 * ---------------------------------------------------------------------------- */
    .type _nvmc_wait_ready, %function
    .thumb_func
_nvmc_wait_ready:
    ldr     r12, =NRF_NVMC_BASE
1:
    ldr     r0, [r12, #NVMC_READY]
    tst     r0, #1
    beq     1b
    bx      lr

#if defined(TARGET_BOARD_T_ECHO) || \
    (!defined(TARGET_BOARD_PROMICRO) && !defined(TARGET_BOARD_T114) && \
     !defined(TARGET_BOARD_T096) && !defined(TARGET_BOARD_MESH_POCKET))
#  define ARM_HAL_HAS_QSPI 1
#else
#  define ARM_HAL_HAS_QSPI 0
#endif

/* u32 hal_flash_read(u32 addr, u8 *dst, u32 len) -> 0=ok, non-zero=err */
    .global hal_flash_read
    .type hal_flash_read, %function
    .thumb_func
hal_flash_read:
#if ARM_HAL_HAS_QSPI
    cmp     r0, #0x01000000
    blo     .Lfr_internal
    sub     r0, r0, #0x01000000
    b       hal_qspi_read
#endif
.Lfr_internal:
    cmp     r2, #0
    beq     2f
    ldr     r3, =0x00100000
    cmp     r0, r3
    bhs     .Lfr_oob
    subs    r3, r3, r0
    cmp     r2, r3
    bhi     .Lfr_oob
1:
    ldrb    r3, [r0], #1
    strb    r3, [r1], #1
    subs    r2, r2, #1
    bne     1b
2:
    movs    r0, #0
    bx      lr
.Lfr_oob:
    movs    r3, #0xFF
3:
    strb    r3, [r1], #1
    subs    r2, r2, #1
    bne     3b
    movs    r0, #1
    bx      lr

    .equ FLASH_APP_START,   0x00026000      /* first page after SoftDevice S140 */
    .equ FLASH_APP_END,     0x000F4000      /* Adafruit bootloader */

/* u32 hal_flash_erase_page / hal_flash_erase_sector(u32 page_addr) -> 0=ok */
    .global hal_flash_erase_sector
    .type hal_flash_erase_sector, %function
    .thumb_func
hal_flash_erase_sector:
    .global hal_flash_erase_page
    .type hal_flash_erase_page, %function
    .thumb_func
hal_flash_erase_page:
#if ARM_HAL_HAS_QSPI
    cmp     r0, #0x01000000
    blo     .Lfe_internal
    sub     r0, r0, #0x01000000
    b       hal_qspi_erase_sector
#endif
.Lfe_internal:
    /* Only the application area: never the MBR and SoftDevice below or the bootloader above */
    cmp     r0, #FLASH_APP_START
    blo     .Lfe_oob
    cmp     r0, #FLASH_APP_END
    bhs     .Lfe_oob
    push    {r4-r6, lr}
    mov     r4, r0
    bl      sd_is_enabled
    cmp     r0, #0
    beq     1f
    mov     r0, r4
    bl      sd_flash_erase_sync
    eor     r0, r0, #1              /* SD 1=OK/0=error to HAL 0=OK/1=error */
    pop     {r4-r6, pc}
1:
    ldr     r5, =NRF_NVMC_BASE
    bl      _nvmc_wait_ready
    movs    r0, #2                  /* EEN = Erase Enable */
    str     r0, [r5, #NVMC_CONFIG]
    bl      _nvmc_wait_ready
    str     r4, [r5, #NVMC_ERASEPAGE]
    bl      _nvmc_wait_ready
    movs    r0, #0                  /* REN = Read-Only */
    str     r0, [r5, #NVMC_CONFIG]
    bl      _nvmc_wait_ready
    movs    r0, #0
    pop     {r4-r6, pc}
.Lfe_oob:
    movs    r0, #1
    bx      lr

/* u32 hal_flash_write(u32 addr, const u8 *src, u32 len) -> 0=ok, non-zero=err
 * addr must be word aligned; a tail of 1..3 bytes is padded with 0xFF */
    .global hal_flash_write
    .type hal_flash_write, %function
    .thumb_func
hal_flash_write:
#if ARM_HAL_HAS_QSPI
    cmp     r0, #0x01000000
    blo     .Lfw_internal
    sub     r0, r0, #0x01000000
    b       hal_qspi_write
#endif
.Lfw_internal:
    tst     r2, #3
    beq     .Lfw_words
    push    {r4-r6, lr}
    sub     sp, sp, #8
    mov     r4, r0
    mov     r5, r1
    mov     r6, r2
    /* Validate full padded length BEFORE writing whole-word prefix */
    tst     r4, #3
    bne     8f
    cmp     r4, #FLASH_APP_START
    blo     8f
    ldr     r3, =FLASH_APP_END
    cmp     r4, r3
    bhs     8f
    subs    r3, r3, r4
    cmp     r6, r3
    bhi     8f
    adds    r0, r6, #3
    bic     r0, r0, #3
    cmp     r0, r3
    bhi     8f
    mov     r0, r4
    bic     r2, r2, #3
    bl      .Lfw_words              /* whole words */
    cbnz    r0, 9f
    mvn     r3, #0
    str     r3, [sp]
    bic     r1, r6, #3
    adds    r0, r4, r1
    adds    r1, r5, r1
    and     r2, r6, #3
    mov     r3, sp
1:  subs    r2, r2, #1
    ldrb    r12, [r1, r2]
    strb    r12, [r3, r2]
    bne     1b
    mov     r1, sp
    movs    r2, #4
    bl      .Lfw_words
    b       9f
8:  movs    r0, #1
9:  add     sp, sp, #8
    pop     {r4-r6, pc}

    .thumb_func
.Lfw_words:
    push    {r4-r8, lr}
    mov     r4, r0                  /* dst flash addr */
    mov     r5, r1                  /* src */
    tst     r4, #3
    bne     .Lfw_oob
    cmp     r4, #FLASH_APP_START
    blo     .Lfw_oob
    ldr     r3, =FLASH_APP_END
    cmp     r4, r3
    bhs     .Lfw_oob
    subs    r3, r3, r4
    cmp     r2, r3
    bhi     .Lfw_oob
    lsrs    r6, r2, #2              /* word count */
    cmp     r6, #0
    beq     2f
    bl      sd_is_enabled
    cmp     r0, #0
    beq     3f
    mov     r0, r4
    mov     r1, r5
    mov     r2, r6
    bl      sd_flash_write_sync
    eor     r0, r0, #1              /* SD 1=OK/0=error to HAL 0=OK/1=error */
    pop     {r4-r8, pc}
3:
    ldr     r7, =NRF_NVMC_BASE
    bl      _nvmc_wait_ready
    movs    r0, #1                  /* WEN = Write Enable */
    str     r0, [r7, #NVMC_CONFIG]
    bl      _nvmc_wait_ready
1:
    ldr     r0, [r5], #4
    str     r0, [r4], #4
    bl      _nvmc_wait_ready
    subs    r6, r6, #1
    bne     1b
    movs    r0, #0                  /* REN */
    str     r0, [r7, #NVMC_CONFIG]
    bl      _nvmc_wait_ready
2:
    movs    r0, #0
    pop     {r4-r8, pc}
.Lfw_oob:
    movs    r0, #1
    pop     {r4-r8, pc}

/* u32 hal_is_sim(void) -> 1 if g_nrf_sim_flash_ptr != 0, else 0 */
    .weak g_nrf_sim_flash_ptr
    .section .text.hal_is_sim, "ax", %progbits
    .global hal_is_sim
    .type hal_is_sim, %function
    .thumb_func
hal_is_sim:
    ldr     r0, =g_nrf_sim_flash_ptr
    cmp     r0, #0
    beq     1f
    ldr     r0, [r0]
    cmp     r0, #0
    it      ne
    movne   r0, #1
1:  bx      lr
    .size hal_is_sim, . - hal_is_sim
    .text


/* ----------------------------------------------------------------------------
 * u32 hal_read_batt_mv()
 * Reads 12-bit SAADC sample from g_board_desc battery pin and scales to mV.
 * ---------------------------------------------------------------------------- */
    .global hal_read_batt_mv
    .type hal_read_batt_mv, %function
    .thumb_func
hal_read_batt_mv:
    push    {r4-r6, lr}
    ldr     r4, =g_board_desc
    ldrb    r5, [r4, #BDESC_BATT_AIN]
    cmp     r5, #0
    beq     .Lbatt_zero

    /* Enable battery voltage divider if board has batt_en_pin */
    ldrb    r0, [r4, #BDESC_BATT_EN_PIN]
    cmp     r0, #0xFF
    beq     1f
    movs    r1, #1
    bl      hal_gpio_cfg_out
    movs    r0, #10
    bl      hal_delay_ms
1:
    ldr     r6, =NRF_SAADC_BASE
    movs    r0, #1
    str     r0, [r6, #SAADC_ENABLE]
    movs    r0, #2                  /* 12-bit resolution */
    str     r0, [r6, #SAADC_RESOLUTION]
    movs    r0, #5                  /* 32x hardware oversampling */
    str     r0, [r6, #SAADC_OVERSAMPLE]
    str     r5, [r6, #SAADC_CH0_PSELP]
    movs    r0, #0
    str     r0, [r6, #SAADC_CH0_PSELN]

    /* CH0.CONFIG: GAIN=(batt_gain << 8), REFSEL=Internal(0), TACQ=40us(5<<16), BURST=1(1<<24) */
    ldrb    r0, [r4, #BDESC_BATT_GAIN]
    lsls    r0, r0, #8
    orr     r0, r0, #(5 << 16)
    orr     r0, r0, #(1 << 24)
    str     r0, [r6, #SAADC_CH0_CONFIG]

    /* One-time SAADC offset calibration */
    ldr     r2, =saadc_cal_done
    ldr     r0, [r2]
    cmp     r0, #0
    bne     .Lbatt_cal_ok
    movs    r0, #1
    str     r0, [r2]
    movs    r0, #0
    str     r0, [r6, #SAADC_EVENTS_CALDONE]
    movs    r0, #1
    str     r0, [r6, #SAADC_TASKS_CALIBRATE]
    ldr     r1, =100000
2:
    ldr     r0, [r6, #SAADC_EVENTS_CALDONE]
    cmp     r0, #0
    bne     .Lbatt_cal_ok
    subs    r1, r1, #1
    bne     2b
.Lbatt_cal_ok:
    ldr     r0, =saadc_sample_buf
    str     r0, [r6, #SAADC_RESULT_PTR]
    movs    r0, #1
    str     r0, [r6, #SAADC_RESULT_MAXCNT]
    movs    r0, #0
    str     r0, [r6, #SAADC_EVENTS_CALDONE]
    str     r0, [r6, #SAADC_EVENTS_STARTED]
    str     r0, [r6, #SAADC_EVENTS_END]
    str     r0, [r6, #SAADC_EVENTS_STOPPED]

    movs    r0, #1
    str     r0, [r6, #SAADC_TASKS_START]
    ldr     r1, =50000
3:
    ldr     r0, [r6, #SAADC_EVENTS_STARTED]
    cmp     r0, #0
    bne     4f
    subs    r1, r1, #1
    bne     3b
4:
    movs    r0, #1
    str     r0, [r6, #SAADC_TASKS_SAMPLE]
    ldr     r1, =100000
5:
    ldr     r0, [r6, #SAADC_EVENTS_END]
    cmp     r0, #0
    bne     6f
    subs    r1, r1, #1
    bne     5b
6:
    movs    r0, #1
    str     r0, [r6, #SAADC_TASKS_STOP]
    ldr     r1, =50000
7:
    ldr     r0, [r6, #SAADC_EVENTS_STOPPED]
    cmp     r0, #0
    bne     8f
    subs    r1, r1, #1
    bne     7b
8:
    movs    r0, #0
    str     r0, [r6, #SAADC_OVERSAMPLE]
    str     r0, [r6, #SAADC_ENABLE]

    /* Disable divider pin */
    ldrb    r0, [r4, #BDESC_BATT_EN_PIN]
    cmp     r0, #0xFF
    beq     9f
    movs    r1, #0
    bl      hal_gpio_write
9:
    .weak   g_node_state
    ldr     r0, =saadc_sample_buf
    ldrsh   r0, [r0]
    cmp     r0, #0
    it      lt
    movlt   r0, #0
    ldr     r2, =g_node_state
    cmp     r2, #0
    beq     .Lbatt_def_scale
    ldrh    r3, [r2, #NODE_OFF_ADC_MULT_X1000]
    cmp     r3, #0
    beq     .Lbatt_def_scale
    tst     r3, #MC_ADC_SCALE_LSB
    beq     .Lbatt_ratio
    bic     r1, r3, #MC_ADC_SCALE_LSB
    b       .Lbatt_scale

.Lbatt_ratio:
    /* Custom adc.multiplier (divider ratio x1000): compute pin_mv from 12-bit
     * SAADC sample and BDESC_BATT_GAIN (600 mV internal ref: gain 0..5 -> V_fs = (6-gain)*600 mV),
     * then batt_mv = (pin_mv * adc_mult_x1000 + 500) / 1000. */
    ldrb    r1, [r4, #BDESC_BATT_GAIN]
    cmp     r1, #5
    it      hi
    movhi   r1, #0                  /* guard invalid gain -> GAIN1_6 (3600 mV) */
    rsb     r1, r1, #6              /* 6 - gain (1..6) */
    movw    r2, #600
    mul     r1, r1, r2              /* V_fs in mV (600..3600) */
    mul     r0, r0, r1              /* raw * V_fs (max 4095*3600 = 14,742,000) */
    add     r0, r0, #2048
    lsrs    r0, r0, #12             /* pin_mv = (raw * V_fs + 2048) >> 12 */
    mul     r0, r0, r3              /* pin_mv * adc_mult_x1000 (max 3600*10000 = 36,000,000) */
    addw    r0, r0, #500
    movw    r1, #1000
    udiv    r0, r0, r1
    b       .Lbatt_ema_chk

.Lbatt_def_scale:
    ldrh    r1, [r4, #BDESC_BATT_SCALE]
.Lbatt_scale:
    mul     r0, r0, r1
    movw    r1, #1000
    udiv    r0, r0, r1

.Lbatt_ema_chk:

    /* EMA (alpha=1/4, Q4 fixed-point) + 25 mV hysteresis deadband to prevent status-bar/EPD flicker */
    ldr     r4, =saadc_ema_q4
    ldr     r5, =saadc_rep_mv
    ldr     r1, [r4]
    cmp     r1, #0
    bne     .Lbatt_ema_upd
    cmp     r0, #0
    beq     .Lbatt_ret
    lsls    r1, r0, #4
    str     r1, [r4]
    str     r0, [r5]
.Lbatt_ret:
    pop     {r4-r6, pc}

.Lbatt_ema_upd:
    lsrs    r2, r1, #2
    subs    r1, r1, r2
    add     r1, r1, r0, lsl #2
    str     r1, [r4]
    adds    r2, r1, #8
    lsrs    r2, r2, #4              /* ema_mv */
    ldr     r3, [r5]                /* rep_mv */
    subs    r0, r2, r3
    it      lt
    rsblt   r0, r0, #0
    cmp     r0, #BATT_DEADBAND_MV
    blo     .Lbatt_keep_rep
    str     r2, [r5]
    mov     r0, r2
    pop     {r4-r6, pc}
.Lbatt_keep_rep:
    mov     r0, r3
    pop     {r4-r6, pc}

.Lbatt_zero:
    movw    r0, #3700               /* fallback nominal 3.7 V */
    pop     {r4-r6, pc}
    .size hal_read_batt_mv, . - hal_read_batt_mv

/* ----------------------------------------------------------------------------
 * void hal_batt_ema_reset(void)
 * Clears SAADC battery EMA state so the next hal_read_batt_mv() returns the
 * live voltage immediately (used after waking from timed low-battery sleep).
 * ---------------------------------------------------------------------------- */
    .section .text.hal_batt_ema_reset, "ax", %progbits
    .global hal_batt_ema_reset
    .type hal_batt_ema_reset, %function
    .thumb_func
hal_batt_ema_reset:
    movs    r0, #0
    ldr     r1, =saadc_ema_q4
    str     r0, [r1]
    ldr     r1, =saadc_rep_mv
    str     r0, [r1]
    bx      lr
    .ltorg
    .size hal_batt_ema_reset, . - hal_batt_ema_reset

    .text


/* ----------------------------------------------------------------------------
 * i32 hal_read_temp_dC()
 * Reads nRF52840 internal die temperature sensor (0.25 degC raw -> 0.1 degC
 * signed). Uses SoftDevice sd_temp_get() when S140 is active, or NRF_TEMP
 * (0x4000C000) directly when bare-metal. Returns MC_TEMP_INVALID (-32768) in
 * QEMU simulation or on timeout/error.
 * ---------------------------------------------------------------------------- */
    .weak   g_nrf_sim_flash_ptr
    .section .text.hal_read_temp_dC, "ax", %progbits
    .global hal_read_temp_dC
    .type hal_read_temp_dC, %function
    .thumb_func
hal_read_temp_dC:
    push    {r4, lr}
    ldr     r0, =g_nrf_sim_flash_ptr
    cmp     r0, #0
    beq     1f
    ldr     r0, [r0]
    cmp     r0, #0
    bne     .Ltemp_inv
1:
    bl      sd_is_enabled
    cmp     r0, #0
    beq     .Ltemp_bare

    /* SoftDevice S140 active: NRF_TEMP is restricted -> use SVC sd_temp_get */
    sub     sp, sp, #8
    mov     r0, sp
    bl      sd_temp_get
    cmp     r0, #0
    bne     .Ltemp_sd_err
    ldr     r0, [sp, #0]            /* signed i32 in 0.25 degC units */
    add     sp, sp, #8
    b       .Ltemp_conv
.Ltemp_sd_err:
    add     sp, sp, #8
    b       .Ltemp_inv

.Ltemp_bare:
    ldr     r4, =NRF_TEMP_BASE
    movs    r0, #0
    str     r0, [r4, #TEMP_EVENTS_DATARDY]
    movs    r0, #1
    str     r0, [r4, #TEMP_TASKS_START]
    ldr     r1, =200000
2:
    ldr     r0, [r4, #TEMP_EVENTS_DATARDY]
    cmp     r0, #0
    bne     3f
    subs    r1, r1, #1
    bne     2b
    movs    r0, #1
    str     r0, [r4, #TEMP_TASKS_STOP]
    b       .Ltemp_inv
3:
    ldr     r0, [r4, #TEMP_VALUE]   /* signed i32 in 0.25 degC units */
    movs    r1, #0
    str     r1, [r4, #TEMP_EVENTS_DATARDY]
    movs    r1, #1
    str     r1, [r4, #TEMP_TASKS_STOP]

.Ltemp_conv:
    /* Convert 0.25 degC -> 0.1 degC with symmetric rounding: round(x * 5 / 2) */
    add     r0, r0, r0, lsl #2
    cmp     r0, #0
    blt     4f
    adds    r0, r0, #1
    asrs    r0, r0, #1
    b       5f
4:
    rsbs    r0, r0, #0
    adds    r0, r0, #1
    asrs    r0, r0, #1
    rsbs    r0, r0, #0
5:
    ldr     r1, =-550
    cmp     r0, r1
    blt     .Ltemp_inv
    ldr     r1, =1500
    cmp     r0, r1
    bgt     .Ltemp_inv
    pop     {r4, pc}

.Ltemp_inv:
    ldr     r0, =MC_TEMP_INVALID
    pop     {r4, pc}
    .size hal_read_temp_dC, . - hal_read_temp_dC

    .text


/* ----------------------------------------------------------------------------
 * void hal_reboot()
 * Triggers Cortex-M4 SYSRESETREQ via SCB->AIRCR.
 * ---------------------------------------------------------------------------- */
    .global hal_reboot
    .type hal_reboot, %function
    .thumb_func
hal_reboot:
    dsb
    ldr     r0, =SCB_AIRCR
    ldr     r1, =AIRCR_SYSRESET
    str     r1, [r0]
    dsb
1:
    wfe
    b       1b
    .size hal_reboot, . - hal_reboot
