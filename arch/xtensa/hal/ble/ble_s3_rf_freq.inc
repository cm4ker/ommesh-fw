/* ============================================================================
 * MeshCore Pure Xtensa LX7 — ESP32-S3 Hardware RFPLL Auto-Hopping & BT RF Init
 *
 * Ports ESP32-S3 hardware frequency-hopping RFPLL setup (set_chan_freq_hw_init,
 * get_rf_freq_init, wr_rf_freq_mem, freq_i2c_data_write) + rom_bt_filter_reg
 * in 100% pure assembly (ZERO Espressif .a blobs, ZERO quou/quos/muluh).
 *
 * Populates the 85-channel hardware RFPLL LUT (2400..2484 MHz, 1 MHz steps)
 * and programs the 10-step I2C auto-sequencer (0x6000E0C4..0x6000E164) so the
 * RW-BLE 5.0 Link Layer autonomously hops across all 40 BLE RF channels.
 * ============================================================================ */

/* Keep MMIO and ROM terminals replaceable by the Xtensa test harness. */
#ifndef S3_RFPLL_CTRL
#define S3_RFPLL_CTRL   0x6000E0C4
#define S3_RFPLL_READ   0x6000E0C0
#define S3_RFPLL_WRITE  0x6000E148
#define S3_RFPLL_BUSY   0x6000E168
#define S3_RFPLL_DELAY  0x40000600
#define S3_RFPLL_I2CRD  0x40005D48
#endif

    .weak _s3_et_is_active
    .section .bss.s3_rf_track, "aw", @nobits
    .align 4
g_s3_rf_ref_cap:        .space 4        /* Last calibrated 9-bit VCO cap at 2437 MHz */
    .globl g_s3_rf_track_timeouts
g_s3_rf_track_timeouts: .space 4        /* Lifetime periodic lock failures */
g_s3_rf_cal_cnt:        .space 4        /* Count of thermal RFPLL LUT adjustments */

    .section .rodata.s3_rf_freq_tbl, "a", @progbits
    .align 4

/* Static 10-step hardware RFPLL I2C auto-sequencer registers (from freq_i2c_data_write):
 * triplets (addr, and_mask, or_val) */
g_s3_freq_i2c_rmw_tbl:
    .word 0x6000E164, 0x00000000, 0x00000001    /* step 0 read/trigger bit */
    .word 0x6000E100, 0x00000000, 0x11111111    /* I2C hostid steps 0..7 = 1 */
    .word 0x6000E104, 0xFFFFFF00, 0x00000001    /* I2C hostid step 8=1, step 9=0 */
    .word 0x6000E0D8, 0x00000000, 0x01620063    /* step 0: 99[0],  step 1: 98[1] */
    .word 0x6000E0DC, 0x00000000, 0x00630262    /* step 2: 98[2],  step 3: 99[0] */
    .word 0x6000E0E0, 0x00000000, 0x05630363    /* step 4: 99[3],  step 5: 99[5] */
    .word 0x6000E0E4, 0x00000000, 0x00630463    /* step 6: 99[4],  step 7: 99[0] */
    .word 0x6000E0E8, 0x00000000, 0x03670B62    /* step 8: 98[11], step 9: 103[3] */
    .word 0x6000E128, 0xFFFFFC00, 0x00000076    /* LUT-source bit4 mask (steps 1,2,4,5,6) */
    .word 0x6000E12C, 0xFFFFFC00, 0x00000076    /* LUT-source bit4 mask (TX/RX) */
    .word 0x6000E0D0, 0x00000000, 0x1546010F    /* data source nibbles steps 0..7 */
    .word 0x6000E0D4, 0xFFFFFF00, 0x00000042    /* data source nibbles steps 8..9 (RX) */
    .word 0x6000E11C, 0x00000000, 0x1546010F    /* data source nibbles steps 0..7 (TX) */
    .word 0x6000E120, 0xFFFFFF00, 0x00000032    /* data source nibbles steps 8..9 (TX) */
    .word 0x6000E0CC, 0xFFFFFF00, 0x000000F4    /* const slot 4 = 0xF4 (FE 103[3] RX) */
    .word 0x6000E118, 0x00FFFFFF, 0x00000000    /* const slot 15 = 0x00 */
    .word 0

/* ============================================================================
 * u32 s3_rf_calc_sdm24(u32 freq_mhz)
 *   Computes packed 24-bit RFPLL SDM word (sdm0<<16 | sdm1<<8 | sdm2) for
 *   freq_mhz in 2400..2484 MHz (40 MHz XTAL). Uses xt_udiv32 (zero quou/quos).
 * ============================================================================ */
    .section .text.s3_rf_calc_sdm24, "ax", @progbits
    .align 4
    .literal_position
    .type s3_rf_calc_sdm24, @function
s3_rf_calc_sdm24:
    entry   sp, 32
    movi    a3, 4000
    mull    a4, a2, a3
    movi    a3, 3840000
    sub     a4, a4, a3                  /* num = freq_mhz * 4000 - 3840000 */
    movi    a6, 120000

    /* sdm0 = num / 120000 */
    mov     a10, a4
    mov     a11, a6
    call8   xt_udiv32
    mov     a5, a10                     /* a5 = sdm0 */
    mull    a7, a5, a6
    sub     a4, a4, a7
    slli    a4, a4, 8

    /* sdm1 = (rem0 << 8) / 120000 */
    mov     a10, a4
    mov     a11, a6
    call8   xt_udiv32
    mov     a7, a10                     /* a7 = sdm1 */
    mull    a8, a7, a6
    sub     a4, a4, a8
    slli    a4, a4, 8

    /* sdm2 = (rem1 << 8) / 120000 */
    mov     a10, a4
    mov     a11, a6
    call8   xt_udiv32

    extui   a5, a5, 0, 8
    extui   a7, a7, 0, 8
    extui   a10, a10, 0, 8
    slli    a5, a5, 16
    slli    a7, a7, 8
    or      a2, a5, a7
    or      a2, a2, a10
    retw.n
    .size s3_rf_calc_sdm24, .-s3_rf_calc_sdm24

/* ============================================================================
 * u32 s3_rf_tune_read_cap(u32 freq_mhz)
 *   Tunes RFPLL in software auto-cal mode to freq_mhz, waits for lock, and
 *   returns the 9-bit VCO capacitor code (0..511).
 * ============================================================================ */
    .section .text.s3_rf_tune_read_cap, "ax", @progbits
    .align 4
    .literal_position
    .type s3_rf_tune_read_cap, @function
s3_rf_tune_read_cap:
    entry   sp, 32
    /* Register map: a3=g_s3_phy_funs, a4=sdm24, a5=loop_cnt/cap_lo, a6=fn_ptr */
    mov     a10, a2
    call8   s3_rf_calc_sdm24
    mov     a4, a10

    movi    a3, g_s3_phy_funs
    l32i    a3, a3, 0

    /* Clear 98[11] bit 6 (enable RFPLL auto-cal) */
    l32i    a6, a3, 0x198               /* writeReg_Mask */
    movi    a10, 98
    movi    a11, 1
    movi    a12, 11
    movi    a13, 6
    movi    a14, 6
    movi    a15, 0
    callx8  a6

    /* Write RFPLL SDM registers: 99[0]=7, 99[3]=sdm0, 99[4]=sdm1, 99[5]=sdm2, 99[0]=23 */
    l32i    a6, a3, 0x190               /* writeReg */
    movi    a10, 99
    movi    a11, 1
    movi    a12, 0
    movi    a13, 7
    callx8  a6
    movi    a10, 99
    movi    a11, 1
    movi    a12, 3
    extui   a13, a4, 16, 8
    callx8  a6
    movi    a10, 99
    movi    a11, 1
    movi    a12, 4
    extui   a13, a4, 8, 8
    callx8  a6
    movi    a10, 99
    movi    a11, 1
    movi    a12, 5
    extui   a13, a4, 0, 8
    callx8  a6
    movi    a10, 99
    movi    a11, 1
    movi    a12, 0
    movi    a13, 23
    callx8  a6

    /* restart_cal(): pulse 98[0] bits 6 and 5 */
    l32i    a6, a3, 0x198               /* writeReg_Mask */
    movi    a10, 98; movi a11, 1; movi a12, 0; movi a13, 6; movi a14, 6; movi a15, 1; callx8 a6
    movi    a10, 98; movi a11, 1; movi a12, 0; movi a13, 5; movi a14, 5; movi a15, 0; callx8 a6
    movi    a10, 98; movi a11, 1; movi a12, 0; movi a13, 5; movi a14, 5; movi a15, 1; callx8 a6
    movi    a10, 98; movi a11, 1; movi a12, 0; movi a13, 6; movi a14, 6; movi a15, 0; callx8 a6

    /* wait_rfpll_cal_end(): poll 98[7] bit 1 up to 50 x 20us */
    l32i    a6, a3, 0x194               /* readReg_Mask */
    movi    a5, 50
.Lrftr_poll:
    movi    a10, 20
    movi    a8, S3_RFPLL_DELAY          /* ets_delay_us */
    callx8  a8
    movi    a10, 98
    movi    a11, 1
    movi    a12, 7
    movi    a13, 1
    movi    a14, 1
    callx8  a6
    bnez    a10, .Lrftr_lock
    addi    a5, a5, -1
    bnez    a5, .Lrftr_poll
.Lrftr_lock:
    mov     a3, a5                      /* second return: 1..50 locked, 0 timeout */
    /* read_pll_cap(): (readReg_Mask(98,1,7,2,2) << 8) | readReg(98,1,5) */
    movi    a10, 98
    movi    a11, 1
    movi    a12, 5
    movi    a8, S3_RFPLL_I2CRD          /* rom_i2c_readReg */
    callx8  a8
    extui   a5, a10, 0, 8               /* cap_lo */
    movi    a10, 98
    movi    a11, 1
    movi    a12, 7
    movi    a13, 2
    movi    a14, 2
    callx8  a6                          /* cap_hi */
    extui   a10, a10, 0, 1
    slli    a10, a10, 8
    or      a2, a5, a10
    retw.n
    .size s3_rf_tune_read_cap, .-s3_rf_tune_read_cap

/* ============================================================================
 * void s3_wr_rf_freq_mem(u32 ch, u32 w0, u32 w1, u32 w2)
 *   Writes 3 LUT words for channel index ch (0..84) into 0x6000E148 via
 *   0x6000E0C4 address + bit 9 strobe.
 * ============================================================================ */
    .section .text.s3_wr_rf_freq_mem, "ax", @progbits
    .align 4
    .literal_position
    .type s3_wr_rf_freq_mem, @function
s3_wr_rf_freq_mem:
    entry   sp, 48
    s32i    a3, sp, 0
    s32i    a4, sp, 4
    s32i    a5, sp, 8
    extui   a2, a2, 0, 8
    addx2   a2, a2, a2                  /* a2 = ch * 3 */
    movi    a6, S3_RFPLL_CTRL
    movi    a7, S3_RFPLL_WRITE
    movi    a8, 0                       /* j = 0..2 */
    movi    a9, 0xFFFFFF00
    movi    a10, 0x200
    movi    a11, 0xFFFFFDFF
    mov     a12, sp
.Lwrf_lp:
    memw
    l32i    a13, a6, 0
    and     a13, a13, a9
    add     a14, a2, a8
    extui   a14, a14, 0, 8
    or      a13, a13, a14
    memw
    s32i    a13, a6, 0
    l32i    a14, a12, 0
    memw
    s32i    a14, a7, 0
    memw
    l32i    a13, a6, 0
    or      a13, a13, a10
    memw
    s32i    a13, a6, 0
    memw
    l32i    a13, a6, 0
    and     a13, a13, a11
    memw
    s32i    a13, a6, 0
    addi    a12, a12, 4
    addi    a8, a8, 1
    bnei    a8, 3, .Lwrf_lp
    retw.n
    .size s3_wr_rf_freq_mem, .-s3_wr_rf_freq_mem

/* ============================================================================
 * void s3_bt_rf_hw_freq_init(void)
 *   Enables BT analog/digital filter path (rom_bt_filter_reg + BT TX dig gain),
 *   calibrates and loads all 85 RFPLL LUT channels (2400..2484 MHz), programs
 *   the 10-step HW I2C auto-sequencer, and enables HW auto-frequency hopping.
 * ============================================================================ */
    .section .text.s3_bt_rf_hw_freq_init, "ax", @progbits
    .align 4
    .literal_position
    .globl s3_bt_rf_hw_freq_init
    .type s3_bt_rf_hw_freq_init, @function
s3_bt_rf_hw_freq_init:
    entry   sp, 48
    /* Register map:
     *   a2 = g_s3_phy_funs
     *   a3 = reg6_hi (reg6_lo | 0x80)
     *   a4 = cap0 (at 2400 MHz)
     *   a5 = dcap (cap1 - cap0, over 64 MHz)
     *   a6 = ch (0..84)
     *   a7 = acc (ch * dcap) */

    /* 1. Enable BT RX/TX filter path (rom_bt_filter_reg = 0x40006300) */
    movi    a8, 0x40006300
    callx8  a8

    /* 2. Zero BT TX digital gain offsets (0 dB unity across all 16 slots) */
    movi    a4, 0x60006014
    movi    a5, 0
    s32i    a5, a4, 0
    s32i    a5, a4, 4
    s32i    a5, a4, 8
    s32i    a5, a4, 12
    memw

    /* 3. Temporarily disable HW freq hopping while calibrating & loading LUT */
    movi    a4, S3_RFPLL_CTRL
    l32i    a5, a4, 0
    movi    a6, 0x02000000
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw
    movi    a10, 2
    movi    a8, S3_RFPLL_DELAY          /* ets_delay_us */
    callx8  a8

    movi    a2, g_s3_phy_funs
    l32i    a2, a2, 0

    /* 4. Calibrate VCO band word reg6[3:0] at 2437 MHz (0x985) */
    l32i    a8, a2, 0x198               /* writeReg_Mask(98,1,2,7,7,0) */
    movi    a10, 98; movi a11, 1; movi a12, 2; movi a13, 7; movi a14, 7; movi a15, 0
    callx8  a8
    movi    a10, 2437
    call8   s3_rf_tune_read_cap
    l32i    a8, a2, 0x194               /* reg6_lo = readReg_Mask(98,1,6,3,0) */
    movi    a10, 98; movi a11, 1; movi a12, 6; movi a13, 3; movi a14, 0
    callx8  a8
    extui   a3, a10, 0, 4               /* a3 = reg6_lo */
    l32i    a8, a2, 0x198               /* writeReg_Mask(98,1,2,3,0,reg6_lo) */
    movi    a10, 98; movi a11, 1; movi a12, 2; movi a13, 3; movi a14, 0; mov a15, a3
    callx8  a8
    l32i    a8, a2, 0x198               /* writeReg_Mask(98,1,2,7,7,1) */
    movi    a10, 98; movi a11, 1; movi a12, 2; movi a13, 7; movi a14, 7; movi a15, 1
    callx8  a8
    movi    a8, 0x80
    or      a3, a3, a8                  /* a3 = reg6_lo | 0x80 */

    /* 5-6. Measure exact 9-bit VCO cap & populate 85-channel hardware RFPLL LUT (2400..2484 MHz).
     * Per-channel hardware calibration (~8 ms total) eliminates band-edge VCO drift
     * across BLE adv channels 37 (2402 MHz), 38 (2426 MHz), and 39 (2480 MHz). */
    movi    a6, 0                       /* ch = 0..84 */
.Llut_lp:
    movi    a10, 2400
    add     a10, a10, a6
    call8   s3_rf_tune_read_cap
    mov     a4, a10                     /* exact 9-bit VCO cap (0..511), preserved across call8 */
    movi    a8, 37
    bne     a6, a8, 1f
    movi    a8, g_s3_rf_ref_cap
    s32i    a4, a8, 0                   /* save baseline 2437 MHz cap for thermal tracking */
1:

    movi    a10, 2400
    add     a10, a10, a6
    call8   s3_rf_calc_sdm24
    mov     a12, a10                    /* w1 = (sdm0<<16)|(sdm1<<8)|sdm2 */

    /* w0 = (((((cap >> 8) << 4) | reg6_hi) & 0xFF) << 8) | (cap & 0xFF) */
    srai    a9, a4, 8
    slli    a9, a9, 4
    or      a9, a9, a3
    extui   a9, a9, 0, 8
    slli    a9, a9, 8
    extui   a8, a4, 0, 8
    or      a11, a9, a8                 /* w0 */
    mov     a10, a6                     /* ch */
    movi    a13, 0                      /* w2 = 0 */
    call8   s3_wr_rf_freq_mem

    addi    a6, a6, 1
    movi    a8, 85
    bltu    a6, a8, .Llut_lp

    /* 7. Read live RFPLL control bytes (98[11] with bit6=1, and 99[0] lo/hi) */
    l32i    a8, a2, 0x198               /* writeReg_Mask(98,1,11,6,6,1) */
    movi    a10, 98; movi a11, 1; movi a12, 11; movi a13, 6; movi a14, 6; movi a15, 1
    callx8  a8
    movi    a10, 98; movi a11, 1; movi a12, 11
    movi    a8, S3_RFPLL_I2CRD          /* rom_i2c_readReg(98,1,11) */
    callx8  a8
    extui   a4, a10, 0, 8               /* a4 = val_98_11 */
    movi    a10, 99; movi a11, 1; movi a12, 0
    movi    a8, S3_RFPLL_I2CRD          /* rom_i2c_readReg(99,1,0) */
    callx8  a8
    extui   a5, a10, 0, 8               /* a5 = val_99_0 */

    /* 8. Program 10-step HW I2C auto-sequencer registers */
    movi    a10, g_s3_freq_i2c_rmw_tbl
    call8   _s3_mmio_rmw_tbl

    /* 0x6000E0C8 = (0xF0 << 24) | (val_98_11 << 16) | ((val_99_0|0x10) << 8) | (val_99_0&0xEF) */
    movi    a6, 0xEF
    and     a6, a5, a6                  /* byte 0: val_99_0_lo */
    movi    a7, 0x10
    or      a7, a5, a7                  /* byte 1: val_99_0_hi */
    slli    a7, a7, 8
    or      a6, a6, a7
    slli    a4, a4, 16
    or      a6, a6, a4
    movi    a7, 0xF0000000
    or      a6, a6, a7
    movi    a8, 0x6000E0C8
    s32i    a6, a8, 0
    memw

    /* 9. Enable HW auto-frequency hopping (set_chan_freq_hw_init(2, 4) + en_hw_set_freq) */
    movi    a4, 0x6003509C
    l32i    a5, a4, 0
    extui   a5, a5, 0, 16               /* preserve low 16 bits (0x0064 from coex_pti_v2) */
    movi    a6, 0x0C800000
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw

    movi    a4, S3_RFPLL_CTRL
    l32i    a5, a4, 0
    /* Clear cnt[14:10], field[23:16], bit 25 (disable), bit 29 */
    movi    a6, 0xDD0083FF
    and     a5, a5, a6
    /* Set cnt=10 (<<10), a2=2 (<<16), a3=4 (<<20), bit 24, bit 30 */
    movi    a6, 0x41422800
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw

    /* 10. Seed Wi-Fi HW auto-hop target 0x6000E150[27:20] = 5*wifi_ch + 7 (no SW pulse!) */
    movi    a10, 1
    movi    a4, g_s3_wifi_ch
    beqz    a4, 1f
    l32i    a5, a4, 0
    beqz    a5, 1f
    mov     a10, a5
1:  slli    a5, a10, 2
    add     a10, a5, a10
    addi    a10, a10, 7                 /* lut_idx = 5*ch + 7 (2412..2472 MHz) */
    slli    a10, a10, 20
    movi    a4, 0x6000E150
    l32i    a5, a4, 0
    movi    a6, 0xF00FFFFF
    and     a5, a5, a6
    or      a5, a5, a10
    s32i    a5, a4, 0
    memw
    movi    a4, g_s3_rf_cal_cnt
    movi    a5, 0
    s32i    a5, a4, 0
    retw.n
    .size s3_bt_rf_hw_freq_init, .-s3_bt_rf_hw_freq_init

/* ============================================================================
 * void s3_bt_track_rfpll(void)
 *   Periodic (~15s) thermal VCO capacitor tracking (mirrors ESP-IDF
 *   pll_cap_mem_update + rfpll_cap_track, ~150 us total):
 *     1. Briefly masks BLE IRQs & pauses HW auto-hop (bit 25 of 0x6000E0C4).
 *     2. Re-measures 9-bit VCO cap at 2437 MHz via s3_rf_tune_read_cap.
 *     3. Restores fixed-cap LUT mode (98[11] bit 6 = 1).
 *     4. If cap drifted from g_s3_rf_ref_cap, shifts all 85 RFPLL LUT entries
 *        (0x6000E0C0 read -> clamp(cap + delta, 0..511) -> 0x6000E148 strobe).
 *     5. Re-enables HW auto-hop and restores IRQs.
 * ============================================================================ */
    .section .text.s3_bt_track_rfpll, "ax", @progbits
    .align 4
    .literal_position
    .globl s3_bt_track_rfpll
    .type s3_bt_track_rfpll, @function
s3_bt_track_rfpll:
    entry   sp, 32
    movi    a2, g_s3_phy_funs
    l32i    a2, a2, 0
    beqz    a2, .Lrft_ret

    call8   s3_osi_int_disable

    /* Atomic re-check under IRQ mask: bail out cleanly if an RWBLE ET slot or
     * HW RFPLL auto-hop became active between caller check and int_disable. */
    movi    a8, _s3_et_is_active
    beqz    a8, .Lrft_go
    callx8  a8
    beqz    a10, .Lrft_go
    call8   s3_osi_int_restore
    j       .Lrft_ret
.Lrft_go:

    /* 1. Pause HW auto-frequency hopping & wait until any in-flight HW hop completes */
    movi    a4, S3_RFPLL_CTRL
    l32i    a5, a4, 0
    mov     a3, a5                          /* restore exact CTRL on busy timeout */
    movi    a6, 0x02000000
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw
#ifdef S3_RFPLL_BUSY
    movi    a4, S3_RFPLL_BUSY
    movi    a6, 2000
.Lrft_busy:
    memw
    l32i    a5, a4, 0
    bgez    a5, .Lrft_idle
    addi    a6, a6, -1
    bnez    a6, .Lrft_busy
    /* Still hopping. Do not start a tune, delay, I2C or a LUT update. */
    movi    a4, S3_RFPLL_CTRL
    s32i    a3, a4, 0
    memw
    movi    a6, g_s3_rf_track_timeouts
    l32i    a5, a6, 0
    addi    a5, a5, 1
    s32i    a5, a6, 0
    call8   s3_osi_int_restore
    retw.n
.Lrft_idle:
#endif
    movi    a10, 4
    movi    a8, S3_RFPLL_DELAY          /* ets_delay_us(4) */
    callx8  a8

    /* 2. Re-measure exact 9-bit VCO cap at 2437 MHz */
    movi    a10, 2437
    call8   s3_rf_tune_read_cap
    mov     a4, a10                     /* a4 = cap_now (0..511) */
    mov     a5, a11                     /* preserve lock result across fixed-cap restore */

    /* 3. Restore fixed-cap LUT mode: writeReg_Mask(98, 1, 11, 6, 6, 1) */
    l32i    a8, a2, 0x198
    movi    a10, 98; movi a11, 1; movi a12, 11; movi a13, 6; movi a14, 6; movi a15, 1
    callx8  a8

    /* Do not shift the entire shared channel table from an unlocked
     * measurement. Resume hopping and unmask IRQs as on normal exit. */
    bnez    a5, .Lrft_locked
    movi    a6, g_s3_rf_track_timeouts
    l32i    a5, a6, 0
    addi    a5, a5, 1
    s32i    a5, a6, 0
    j       .Lrft_resume
.Lrft_locked:
    /* 4. Check delta = cap_now - g_s3_rf_ref_cap */
    movi    a6, g_s3_rf_ref_cap
    l32i    a5, a6, 0
    sub     a5, a4, a5                  /* a5 = signed delta */
    beqz    a5, .Lrft_resume
    s32i    a4, a6, 0                   /* update reference cap */

    /* Shift all 85 RFPLL LUT entries (addr = 0, 3, ..., 252) in-place */
    movi    a6, S3_RFPLL_CTRL
    movi    a7, S3_RFPLL_READ           /* LUT read port */
    movi    a3, S3_RFPLL_WRITE          /* LUT write port */
    movi    a4, 0                       /* addr = 0..252 step 3 */
.Lrft_lut_lp:
    memw
    l32i    a8, a6, 0
    movi    a9, 0xFFFFFF00
    and     a8, a8, a9
    or      a8, a8, a4
    memw
    s32i    a8, a6, 0
    memw
    l32i    a10, a7, 0                  /* w0 from LUT read port */

    extui   a11, a10, 12, 1
    slli    a11, a11, 8
    extui   a12, a10, 0, 8
    or      a11, a11, a12               /* old 9-bit cap */
    add     a11, a11, a5                /* new cap = old + delta */
    bgez    a11, 1f
    movi    a11, 0
1:  movi    a12, 511
    bgeu    a12, a11, 2f
    movi    a11, 511
2:  movi    a12, 0xEF00
    and     a10, a10, a12
    extui   a12, a11, 0, 8
    or      a10, a10, a12
    srli    a11, a11, 8
    slli    a11, a11, 12
    or      a10, a10, a11               /* updated w0 */
    memw
    s32i    a10, a3, 0                  /* write w0 to 0x6000E148 */

    /* Strobe bit 9 (0x200) on 0x6000E0C4 */
    memw
    l32i    a8, a6, 0
    movi    a9, 0x200
    or      a8, a8, a9
    memw
    s32i    a8, a6, 0
    memw
    l32i    a8, a6, 0
    movi    a9, 0xFFFFFDFF
    and     a8, a8, a9
    memw
    s32i    a8, a6, 0

    addi    a4, a4, 3
    movi    a9, 255                     /* 85 * 3 = 255 */
    bltu    a4, a9, .Lrft_lut_lp

    movi    a6, g_s3_rf_cal_cnt
    l32i    a8, a6, 0
    addi    a8, a8, 1
    s32i    a8, a6, 0

.Lrft_resume:
    /* 5. Resume HW auto-frequency hopping (clear bit 25, ensure bit 24 & 30 set) */
    movi    a4, S3_RFPLL_CTRL
    l32i    a5, a4, 0
    movi    a6, 0xFDFFFFFF
    and     a5, a5, a6
    movi    a6, 0x41000000
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw
    call8   s3_osi_int_restore
.Lrft_ret:
    retw.n
    .size s3_bt_track_rfpll, .-s3_bt_track_rfpll
