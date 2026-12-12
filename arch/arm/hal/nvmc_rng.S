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

    .equ BCFG_BATT_AIN,         21
    .equ BCFG_BATT_EN,          22
    .equ BCFG_BATT_GAIN,        23
    .equ BCFG_BATT_MV_X1000,    24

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
    /* Fallback deterministic mix if pool starved (never leave buffer zeroed!) */
    bl      hal_millis
    eor     r8, r0, #0xA5
4:  eor     r8, r8, r8, lsl #13
    eor     r8, r8, r8, lsr #17
    eor     r8, r8, r8, lsl #5
    strb    r8, [r4], #1
    subs    r5, r5, #1
    subs    r6, r6, #1
    bne     4b
    b       .Lrng_sd_chunk
2:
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

/* void hal_flash_read(u32 addr, u8 *dst, u32 len) */
    .global hal_flash_read
    .type hal_flash_read, %function
    .thumb_func
hal_flash_read:
    cmp     r0, #0x01000000
    blo     .Lfr_internal
    sub     r0, r0, #0x01000000
    b       hal_qspi_read
.Lfr_internal:
    cmp     r2, #0
    beq     2f
    cmp     r0, #0x00100000
    bhs     .Lfr_oob
1:
    ldrb    r3, [r0], #1
    strb    r3, [r1], #1
    subs    r2, r2, #1
    bne     1b
2:
    bx      lr
.Lfr_oob:
    movs    r3, #0xFF
3:
    strb    r3, [r1], #1
    subs    r2, r2, #1
    bne     3b
    bx      lr

/* void hal_flash_erase_page(u32 page_addr) */
    .global hal_flash_erase_page
    .type hal_flash_erase_page, %function
    .thumb_func
hal_flash_erase_page:
    cmp     r0, #0x01000000
    blo     .Lfe_internal
    sub     r0, r0, #0x01000000
    b       hal_qspi_erase_sector
.Lfe_internal:
    push    {r4-r5, lr}
    mov     r4, r0
    bl      sd_is_enabled
    cmp     r0, #0
    beq     1f
    mov     r0, r4
    bl      sd_flash_erase_sync
    pop     {r4-r5, pc}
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
    pop     {r4-r5, pc}

/* void hal_flash_write(u32 addr, const u8 *src, u32 len) (4-byte aligned words) */
    .global hal_flash_write
    .type hal_flash_write, %function
    .thumb_func
hal_flash_write:
    cmp     r0, #0x01000000
    blo     .Lfw_internal
    sub     r0, r0, #0x01000000
    b       hal_qspi_write
.Lfw_internal:
    push    {r4-r7, lr}
    mov     r4, r0                  /* dst flash addr */
    mov     r5, r1                  /* src */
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
    pop     {r4-r7, pc}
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
    pop     {r4-r7, pc}


/* ----------------------------------------------------------------------------
 * u32 hal_read_batt_mv()
 * Reads 12-bit SAADC sample from board_config battery pin and scales to mV.
 * ---------------------------------------------------------------------------- */
    .global hal_read_batt_mv
    .type hal_read_batt_mv, %function
    .thumb_func
hal_read_batt_mv:
    push    {r4-r6, lr}
    ldr     r4, =board_config
    ldrb    r5, [r4, #BCFG_BATT_AIN]
    cmp     r5, #0
    beq     .Lbatt_zero

    /* Enable battery voltage divider if board has batt_en_pin */
    ldrb    r0, [r4, #BCFG_BATT_EN]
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
    ldrb    r0, [r4, #BCFG_BATT_GAIN]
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
    ldrb    r0, [r4, #BCFG_BATT_EN]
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
     * SAADC sample and BCFG_BATT_GAIN (600 mV internal ref: gain 0..5 -> V_fs = (6-gain)*600 mV),
     * then batt_mv = (pin_mv * adc_mult_x1000 + 500) / 1000. */
    ldrb    r1, [r4, #BCFG_BATT_GAIN]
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
    ldrh    r1, [r4, #BCFG_BATT_MV_X1000]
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
