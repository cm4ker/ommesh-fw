/* ============================================================================
 * ommesh-fw Pure Xtensa LX7 — ESP32-S3 BLE Baseband, RF v9, EM MMU & IRQ HAL
 * Zero Espressif .a blobs! Drives ESP32-S3 BT digital power domain, BT_BB v2,
 * Coex PTI v2, RW-BLE v9 RF timing, Exchange Memory MMU, and Interrupt Matrix.
 *
 * Compatible with BOTH qemu-xtensa-static (-cpu dc232b) AND ESP32-S3 silicon.
 * ============================================================================ */

/* --- ESP32-S3 Hardware Register Bases --- */
.equ S3_RWBLE_BASE,             0x60031000
.equ S3_INTR_CORE0_BASE,        0x600C2000
.equ S3_INTR_SRC_BT_BB,         5
.equ S3_INTR_SRC_RWBLE,         8
.equ S3_CPU_IRQ_BT_BB,          12          /* Level-1 external IRQ 12 */
.equ S3_CPU_IRQ_RWBLE,          13          /* Level-1 external IRQ 13 */
.equ S3_SYS_BT_LPCK_INT,        0x600C0028
.equ S3_SYS_BT_LPCK_FRAC,       0x600C002C

/* --- ESP32-S3 Mask ROM BLE Addresses --- */
.equ ROM_BT_DATA_INIT,          0x40002AA8  /* btdm_controller_rom_data_init */
.equ ROM_BT_BB_ISR,             0x400032B8  /* r_bt_bb_isr */
.equ ROM_RWBTDM_ISR_WRAP,       0x40004D34  /* r_rwbtdm_isr_wrapper */
.equ ROM_RWIP_SCHEDULE,         0x40004DD0  /* r_rwip_schedule */
.equ ROM_EM_BASE_REG_LUT,       0x3FF1F526  /* em_base_reg_lut (in Mask ROM) */

/* --- Static Exchange Memory Arena (20 KB in DRAM .bss, 4-byte aligned) --- */
    .section .bss.s3_ble_em, "aw", @nobits
    .align 16
g_s3_em_et:         .space 0x148    /* EM 0x0000: Exchange Table */
    .align 4
g_s3_em_cs:         .space 0x438    /* EM 0x0400: Control Structures */
    .align 4
g_s3_em_wl:         .space 0x268    /* EM 0x0C00: White List / RAL */
    .align 4
g_s3_em_rxdesc:     .space 0x0C8    /* EM 0x1000: 10 RX Descriptors */
    .align 4
g_s3_em_txdesc:     .space 0x4EC    /* EM 0x1400: TX Descriptors */
    .align 4
g_s3_em_llcptx:     .space 0x21C    /* EM 0x1C00: LLCP TX Buffers */
    .align 4
g_s3_em_advtx:      .space 0x2EE    /* EM 0x2000: ADV TX Data Buffers */
    .align 4
g_s3_em_misc:       .space 0x068    /* EM 0x7400: Misc / RF radio table */
    .align 4
g_s3_em_rxbufs:     .space (9 * 0x110)  /* EM 0x7800..0x9800: 9 x 272B RX */
    .align 4
g_s3_em_txbufs:     .space (12 * 0x100) /* EM 0x9C00..: 12 x 256B ACL TX */
    .align 4

/* --- Compact Read-Modify-Write MMIO Tables --- */
    .section .rodata.s3_ble_bb_tbl, "a", @progbits
    .align 4

/* Default RF TX power table descriptor (matches cs_rf_pwr_tbl_chip + .dram1.2):
 *   +0 min_idx=0, +1 max_idx=15, +2 dft_idx=9, +3 max2=15, +4 count=16, +8 ptr->dBm[16] */
g_s3_rf_pwr_dbm_tbl:
    .byte 0xE8, 0xEB, 0xEE, 0xF1, 0xF4, 0xF7, 0xFA, 0xFD
    .byte 0x00, 0x03, 0x06, 0x09, 0x0C, 0x0F, 0x12, 0x15
    .align 4
g_s3_rf_pwr_desc:
    .byte 0, 15, 9, 15
    .word 16
    .word g_s3_rf_pwr_dbm_tbl

/* BT_BB v2 + Coex PTI v2 initialization table: triplets (addr, and_mask, or_val) */
g_s3_bt_bb_rmw_tbl:
    /* bt_bb_v2_init_cmplx prefix: enable BT BB clock & I2C rail */
    .word 0x6000E0C4, 0xFFFFFFFF, 0x02000000
    /* bt_bb_v2_tx_set(0) */
    .word 0x60011018, 0x00FF0000, 0x20002801
    .word 0x60011008, 0xFF81FFFF, 0x00000000
    .word 0x6001100C, 0xFFFFF0FF, 0x00000100
    /* bt_bb_v2_rx_set(4) prefix */
    .word 0x60026010, 0xFFFFFFFF, 0x000F000B
    .word 0x60011008, 0xE07FFFFF, 0x02000000
    /* bt_bb_corr_set */
    .word 0x60011064, 0xFC000003, 0x00208704
    .word 0x60011068, 0x0000001F, 0x10D0A160
    .word 0x60011068, 0xFFFFFFFF, 0x00000800
    /* bt_bb_dpo_set */
    .word 0x60011038, 0xFFFFF87F, 0x00000280
    .word 0x60011024, 0x87FFFFFD, 0x28000000
    .word 0x60011020, 0xFFFC03C0, 0x00015406
    .word 0x60011028, 0xFFFFFFCF, 0x00000020
    /* bt_bb_restart_set */
    .word 0x6001C084, 0xFFE001FF, 0x00189E00
    .word 0x600118AC, 0xFFFC0000, 0x00031DB1
    .word 0x600118A4, 0xF8007FC0, 0x0145000F
    .word 0x6001C058, 0xFFDFFFFF, 0x00000000
    .word 0x60011888, 0xEFFFFFFF, 0x00000000
    .word 0x6001C090, 0x000FFFFF, 0xD8A00000
    .word 0x6001C1A0, 0xFFFFF000, 0x00000C4C
    /* bt_bb_target_set */
    .word 0x6001C080, 0xFF8000FF, 0x0019D400
    .word 0x60011898, 0xFFFF8000, 0x000019D4
    .word 0x6001C144, 0xFF000000, 0x0033A9D4
    .word 0x6001189C, 0xFF000000, 0x0033A9D4
    .word 0x6001C0D0, 0xFFFFFE00, 0x000001D4
    .word 0x60011840, 0xFFC01FFF, 0x003A8000
    .word 0x6001C1A4, 0xFFFC0000, 0x0003A9D4
    .word 0x60011894, 0x00003FFF, 0xEA750000
    /* bt_bb_detect_set */
    .word 0x6001C1A0, 0xFFE1FFFF, 0x001A0000
    .word 0x600118AC, 0xFF87FFFF, 0x00680000
    .word 0x6001C07C, 0xF0FFFFFF, 0x03000000
    .word 0x600118A0, 0xF0FFFFFF, 0x03000000
    .word 0x600118A8, 0xFF83FFFF, 0x00100000
    .word 0x6001C080, 0xFFFFFFC1, 0x00000008
    /* bt_bb_gain_set (static part; dynamic 0x60011844/50/58/5C programmed in s3_bt_power_clocks_init) */
    .word 0x6001C094, 0xFFFFFFFF, 0x00000001
    .word 0x60011854, 0xFFFFFE03, 0x000000C9
    .word 0x6001104C, 0xFFFFFFFF, 0x00000004
    .word 0x60011848, 0xFF00FFFF, 0x00530000
    .word 0x6001184C, 0xFFF80000, 0x04002710
    /* bt_bb_v2_rx_rssi_thresh(-100, -110) */
    .word 0x6001C07C, 0xFF00FFFF, 0x009C0000
    .word 0x600118A0, 0xFF00FFFF, 0x009C0000
    .word 0x6001C1A0, 0xE01FFFFF, 0x12400000
    .word 0x600118AC, 0x807FFFFF, 0x49000000
    /* bt_bb_v2_recorrect */
    .word 0x6001C080, 0x1FFFFFFF, 0x40000000
    .word 0x60011840, 0xFFFFE3FF, 0x00000800
    .word 0x6001C084, 0xBFFFFFFF, 0x00000000
    .word 0x60011868, 0xFFFFFFE0, 0x0000302A
    .word 0x600118B0, 0xFFFFC00F, 0x000014A0
    /* bt_bb_v2_rx_set tail + bt_bb_filter_sel + init_cmplx tail */
    .word 0x60033C18, 0x7FFFFFFF, 0x00000000
    .word 0x60011888, 0xDFFBFFFF, 0x00000000
    .word 0x6001104C, 0xFFFFFFFF, 0x00000010
    .word 0x600060FC, 0xFFFF00FF, 0x0000C800
    .word 0x6000E0C4, 0xFDFFFFFF, 0x00000000
    .word 0

/* coex_pti_v2: enable dynamic HW RF arbiter PTI coexistence (Wi-Fi + BLE simultaneous!) */
g_s3_coex_rmw_tbl:
    .word 0x6001C080, 0xFFFFFF3F, 0x00000000
    .word 0x60031530, 0xFFFFFFFF, 0x000000F0    /* coex_pti_v2: PTI=15 (bits 7:4), keep bit0=0! */
    .word 0x60031150, 0xFFFFFFFF, 0x000000F0    /* coex_pti_v2: PTI=15 (bits 7:4), keep bit0=0! */
    .word 0x60035084, 0xF0F000FD, 0x0C003C01    /* Phase 1 BLE: BT coex bit0=1, Wi-Fi bit1=0! */
    .word 0x6003509C, 0x00000000, 0x0C800064    /* preserve set_chan_freq_hw_init 0x0C80 | coex low16=100! */
    .word 0x60035098, 0x0000FFFF, 0x06400000
    .word 0x600350A8, 0x20FFFFFF, 0x00000000    /* unforce timer0 */
    .word 0x600350B0, 0xF0FFFFFF, 0xDF000000    /* start in Phase 1 (pristine BLE) */
    .word 0x60035100, 0xF0FFFFFF, 0xDF000000    /* start in Phase 1 (pristine BLE) */
    .word 0x6002600C, 0xFFFFFFFD, 0x00000000    /* phy_wifi_enable_set(0) during Phase 1 BLE */
    .word 0x60031048, 0xFFFFFFFF, 0x000001F0
    .word 0

/* RW-BLE v9 LE RF timing register table (r_rf_rw_v9_le_init) */
g_s3_rf_v9_rmw_tbl:
    .word 0x60031074, 0xFFFFDFFF, 0x00000000
    .word 0x60031080, 0xFF00FF00, 0x00640064
    .word 0x60031084, 0xFF00FF00, 0x00640064
    .word 0x60031088, 0xFF00FF00, 0x00640064
    .word 0x6003108C, 0xFF00FF00, 0x00640064
    .word 0x60031090, 0xFFFFFF80, 0x0000000D
    .word 0x60031094, 0xFFFFFF80, 0x0000000D
    .word 0x60031098, 0xFFFFFF80, 0x0000000D
    .word 0x6003109C, 0xFFFFFF80, 0x0000000D
    .word 0x60031000, 0xFFFFFFFF, 0x0000000F
    .word 0x600310E0, 0xFC00FE00, 0x01BE00FA
    .word 0x60031070, 0x00000000, 0x00000000
    .word 0x60031074, 0xFFFFFFFF, 0x00001020
    .word 0x60031078, 0x00000000, 0x0CC10100
    .word 0x60031094, 0x00000000, 0x00020202
    .word 0x60031098, 0x00000000, 0x0F020202
    .word 0x6003109C, 0x00000000, 0x0F020202
    .word 0x60011050, 0xFFFFF800, 0x00000320
    .word 0x60011868, 0xFFFFC7DF, 0x00000000
    .word 0

/* Static EM MMU descriptor table: (dram_ptr, em_off, reg_addr, en_bit) */
g_s3_em_cfg_tbl:
    .word g_s3_em_et,     0x0000, 0x60031204, 0
    .word g_s3_em_cs,     0x0400, 0x60031208, 1
    .word g_s3_em_wl,     0x0C00, 0x6003120C, 2
    .word g_s3_em_rxdesc, 0x1000, 0x60031210, 3
    .word g_s3_em_txdesc, 0x1400, 0x60031214, 4
    .word g_s3_em_llcptx, 0x1C00, 0x60031218, 5
    .word g_s3_em_advtx,  0x2000, 0x6003121C, 6
    .word g_s3_em_misc,   0x7400, 0x60031248, 17
    .word 0, 0, 0, 0

/* ============================================================================
 * void _s3_mmio_rmw_tbl(const u32 *tbl)
 *   Applies (addr, and_mask, or_val) triplets until addr == 0.
 * ============================================================================ */
    .section .text._s3_mmio_rmw_tbl, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_mmio_rmw_tbl, @function
_s3_mmio_rmw_tbl:
    entry   sp, 16
1:  l32i    a3, a2, 0
    beqz    a3, 2f
    l32i    a4, a2, 4               /* and_mask */
    l32i    a5, a2, 8               /* or_val */
    memw
    l32i    a6, a3, 0
    and     a6, a6, a4
    or      a6, a6, a5
    memw
    s32i    a6, a3, 0
    addi    a2, a2, 12
    j       1b
2:  memw
    retw.n
    .size _s3_mmio_rmw_tbl, .-_s3_mmio_rmw_tbl

/* ============================================================================
 * void s3_bt_power_clocks_init(void)
 *   Powers up BT digital domain, configures XTAL BT LPCLK, brings up shared
 *   ESP32-S3 2.4 GHz RF/PHY, and programs BT_BB v2 + Coex PTI v2 registers.
 * ============================================================================ */
    .section .text.s3_bt_power_clocks_init, "ax", @progbits
    .align 4
    .literal_position
    .type s3_bt_power_clocks_init, @function
s3_bt_power_clocks_init:
    entry   sp, 32

    /* 1. Power up Bluetooth digital domain (RTC_CNTL_DIG_PWC + DIG_ISO) */
    movi    a4, 0x60008090          /* RTC_CNTL_DIG_PWC */
    l32i    a5, a4, 0
    movi    a6, ~(1 << 11)          /* clear BT_FORCE_PD */
    and     a5, a5, a6
    movi    a6, (1 << 12)           /* set BT_FORCE_PU */
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw
    movi    a10, 20
    movi    a8, 0x40000600          /* ets_delay_us */
    callx8  a8
    movi    a4, 0x60008094          /* RTC_CNTL_DIG_ISO */
    l32i    a5, a4, 0
    movi    a6, ~(1 << 22)          /* clear BT_FORCE_ISO */
    and     a5, a5, a6
    movi    a6, (1 << 23)           /* set BT_FORCE_NOISO */
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw

    /* 2. Configure BT LPCLK from 40 MHz XTAL (div=200 -> 200 kHz / 125 kHz) */
    movi    a4, S3_SYS_BT_LPCK_INT
    l32i    a5, a4, 0
    movi    a6, ~0x0FFF
    and     a5, a5, a6
    movi    a6, 199
    or      a5, a5, a6
    s32i    a5, a4, 0
    movi    a4, S3_SYS_BT_LPCK_FRAC
    l32i    a5, a4, 0
    movi    a6, 0x00FFF000
    and     a5, a5, a6
    movi    a6, (1 << 25)           /* LPCLK_SEL_XTAL */
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw

    /* 3. Wake Wi-Fi out of Modem-Sleep (+ send PM=0) if asleep, then bring up shared 2.4 GHz PHY */
    movi    a8, mc_wifi_rt_wake_now
    beqz    a8, 1f
    callx8  a8
    j       2f
1:  movi    a4, g_s3_wifi_up
    beqz    a4, 2f
    l32i    a4, a4, 0
    beqz    a4, 2f
    movi    a8, hal_wifi_rf_wake
    beqz    a8, 2f
    movi    a4, g_s3_wifi_ch
    movi    a10, 1
    beqz    a4, 3f
    l32i    a5, a4, 0
    beqz    a5, 3f
    mov     a10, a5
3:  callx8  a8
2:  /* RF-1: Record whether shared PHY was already up (Wi-Fi -> BLE order) */
    movi    a4, g_s3_phy_up
    l32i    a7, a4, 0
    call8   hal_s3_phy_bringup

    /* 4. Ensure Wi-Fi + BT/BLE modem clocks are enabled in APB_CTRL_WIFI_CLK_EN */
    movi    a4, 0x60026014
    l32i    a5, a4, 0
    movi    a6, 0x00FFDFCF
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw

    /* RF-1: If PHY was already up before BT digital domain powered ON, hal_s3_phy_bringup
     * was skipped and BTBB/BTMAC/RW_BTLP never saw reset while powered & clocked.
     * Pulse ONLY BT reset bits (0x2A18) in APB_CTRL_WIFI_RST_EN — leave Wi-Fi/FE bits (0x0007) intact! */
    beqz    a7, 5f
    movi    a4, 0x60026018          /* APB_CTRL_WIFI_RST_EN */
    l32i    a5, a4, 0
    movi    a6, 0x00002A18          /* BTBB|BTMAC|RW_BTMAC|RW_BTLP|BTBB_REG */
    or      a6, a5, a6
    s32i    a6, a4, 0
    memw
    movi    a10, 10
    movi    a8, 0x40000600          /* ets_delay_us */
    callx8  a8
    movi    a6, ~0x00002A18
    and     a5, a5, a6
    s32i    a5, a4, 0
    memw
5:

    /* 5. Enable BT filter path + 85-ch RFPLL LUT + HW auto-hopping sequencer */
    call8   s3_bt_rf_hw_freq_init

    /* 6. Program BT_BB v2 + Coex PTI v2 baseband registers (runs AFTER rf_init!) */
    movi    a10, g_s3_bt_bb_rmw_tbl
    call8   _s3_mmio_rmw_tbl
    movi    a10, g_s3_coex_rmw_tbl
    call8   _s3_mmio_rmw_tbl

    /* Dynamic bt_bb_gain_set + bt_agc_gain_max (mirrors Wi-Fi AGC max/floor into BT AGC!):
     *   1) 0x60011844[13:7] & [6:0] = 0x6001C0D0[15:9], [23:19] = 0x1A (0x00D00000)
     *   2) 0x60011850[20:14], [13:7], [6:0] = 0x6001C0A4[21:15] (max gain = 76 dB!),
     *      0x60011850[27:21] = 0x6001C0A4[28:22]
     *   3) 0x60011858/5C = phy_param[0x2DC] only if non-zero (never zero out HW defaults!) */
    movi    a4, 0x6001C0D0
    l32i    a5, a4, 0
    extui   a5, a5, 9, 7                    /* a5 = 0x6001C0D0[15:9] */
    slli    a6, a5, 7
    or      a5, a5, a6                      /* (v << 7) | v */
    movi    a6, 0x00D00000
    or      a5, a5, a6
    movi    a4, 0x60011844
    l32i    a6, a4, 0
    movi    a7, 0xFF07C000
    and     a6, a6, a7
    or      a6, a6, a5
    s32i    a6, a4, 0

    movi    a4, 0x6001C0A4
    l32i    a5, a4, 0
    extui   a6, a5, 15, 7                   /* a6 = max_gain (76 = 0x4C) */
    extui   a7, a5, 22, 7                   /* a7 = hi field [28:22] */
    slli    a8, a6, 7
    or      a8, a8, a6
    slli    a9, a6, 14
    or      a8, a8, a9
    slli    a7, a7, 21
    or      a8, a8, a7                      /* [27:21]=a7, [20:14]=a6, [13:7]=a6, [6:0]=a6 */
    movi    a4, 0x60011850
    l32i    a6, a4, 0
    movi    a7, 0xF0000000
    and     a6, a6, a7
    or      a6, a6, a8
    s32i    a6, a4, 0

    movi    a4, g_s3_phy_param
    movi    a5, 0x2DC
    add     a4, a4, a5
    l32i    a5, a4, 0
    beqz    a5, 4f
    movi    a4, 0x60011858
    s32i    a5, a4, 0
    s32i    a5, a4, 4
4:  memw

    retw.n
    .size s3_bt_power_clocks_init, .-s3_bt_power_clocks_init

/* ============================================================================
 * const u8 *s3_rf_pwr_tbl_get(void)
 * void s3_rf_rw_v9_le_init(void)
 * void s3_rw_rf_init(rwip_rf *rf)
 * ============================================================================ */
    .section .text.s3_rf_pwr_tbl_get, "ax", @progbits
    .align 4
    .literal_position
    .type s3_rf_pwr_tbl_get, @function
s3_rf_pwr_tbl_get:
    entry   sp, 16
    movi    a2, g_s3_rf_pwr_desc
    retw.n
    .size s3_rf_pwr_tbl_get, .-s3_rf_pwr_tbl_get

    .section .text.s3_rf_rw_v9_le_init, "ax", @progbits
    .align 4
    .literal_position
    .type s3_rf_rw_v9_le_init, @function
s3_rf_rw_v9_le_init:
    entry   sp, 32
    movi    a10, g_s3_rf_v9_rmw_tbl
    call8   _s3_mmio_rmw_tbl
    retw.n
    .size s3_rf_rw_v9_le_init, .-s3_rf_rw_v9_le_init

    .section .text.s3_rw_rf_init, "ax", @progbits
    .align 4
    .literal_position
    .type s3_rw_rf_init, @function
s3_rw_rf_init:
    /* a2 = rwip_rf* (0x3FCEFBB4): populate function pointers from r_modules_funcs_p */
    entry   sp, 32
    movi    a3, 0x3FCEFF64          /* &r_modules_funcs_p */
    l32i    a4, a3, 0
    l32i    a5, a4, 0x210; s32i a5, a2, 36  /* r_rf_reg_rd */
    l32i    a5, a4, 0x214; s32i a5, a2, 40  /* r_rf_reg_wr */
    l32i    a5, a4, 0x228; s32i a5, a2, 20  /* r_rf_txpwr_dbm_get */
    movi    a5, 0;         s8i  a5, a2, 48  /* txpwr_min = 0 */
    movi    a5, 15;        s8i  a5, a2, 49  /* txpwr_max = 15 */
    l32i    a5, a4, 0x220; s32i a5, a2, 44  /* r_rf_sleep */
    l32i    a5, a4, 0x218; s32i a5, a2, 0   /* r_rf_reset */
    l32i    a5, a4, 0x21C; s32i a5, a2, 32  /* r_rf_rssi_convert */
    l32i    a5, a4, 0x224; s32i a5, a2, 24  /* r_rf_txpwr_cs_get */
    l32i    a5, a4, 0x208; s32i a5, a2, 28  /* r_rf_force_agc_enable */
    l32i    a5, a4, 0x1E8; s32i a5, a2, 4   /* r_rf_rw_v9_le_disable */
    l32i    a8, a4, 0x1E4           /* r_rf_em_init / r_rw_v9_init_em_radio_table */
    beqz    a8, 1f
    callx8  a8
1:  movi    a4, 0x60031078
    l32i    a5, a4, 0
    movi    a6, 0xFFFF0000
    and     a5, a5, a6
    movi    a6, 0x0100
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw
    call8   s3_rf_rw_v9_le_init
    retw.n
    .size s3_rw_rf_init, .-s3_rw_rf_init

/* ============================================================================
 * u32 s3_emi_em_base_init(void) / u32 s3_emi_init(void)
 *   Programs ESP32-S3 Exchange Memory MMU (0x60031204..0x600312C8) with our
 *   zeroed static DRAM buffers and enables EM translation (0x600312A0).
 * ============================================================================ */
    .section .text.s3_emi_em_base_init, "ax", @progbits
    .align 4
    .literal_position
    .type s3_emi_em_base_init, @function
s3_emi_em_base_init:
    entry   sp, 32

    /* Zero entire EM arena (g_s3_em_et .. end of g_s3_em_txbufs) */
    movi    a4, g_s3_em_et
    movi    a5, g_s3_em_txbufs + (12 * 0x100)
    movi    a6, 0
.Lemi_z:
    bgeu    a4, a5, .Lemi_zdone
    s32i    a6, a4, 0
    addi    a4, a4, 4
    j       .Lemi_z
.Lemi_zdone:

    /* Clear EM enable masks 0x600312C4 & 0x600312C8 first */
    movi    a4, 0x600312C4
    s32i    a6, a4, 0
    s32i    a6, a4, 4
    memw

    /* 1. Program fixed EM regions 0..6 and 17 from g_s3_em_cfg_tbl */
    movi    a4, g_s3_em_cfg_tbl
    movi    a7, 0x600312C4
.Lemi_fix:
    l32i    a5, a4, 0               /* dram_ptr */
    beqz    a5, .Lemi_adv_slots
    l32i    a6, a4, 4               /* em_off */
    l32i    a8, a4, 8               /* reg_addr */
    l32i    a9, a4, 12              /* en_bit */
    slli    a5, a5, 12
    srli    a5, a5, 14              /* (dram_ptr & 0xFFFFF) >> 2 */
    slli    a6, a6, 16              /* em_off << 16 */
    or      a5, a5, a6
    s32i    a5, a8, 0
    l32i    a10, a7, 0
    movi    a11, 1
    ssl     a9
    sll     a11, a11
    or      a10, a10, a11
    s32i    a10, a7, 0
    memw
    addi    a4, a4, 16
    j       .Lemi_fix

.Lemi_adv_slots:
    /* 2. Disable unused extended-ADV EM slots 7..16 (0x60031220..0x60031244) */
    movi    a4, 0
.Lemi_ext:
    slli    a5, a4, 11
    movi    a6, 0x2400
    add     a5, a5, a6
    slli    a5, a5, 16
    movi    a6, 0x60031220
    addx4   a6, a4, a6
    s32i    a5, a6, 0
    addi    a4, a4, 1
    bltui   a4, 10, .Lemi_ext

    /* 3. Program 9 RX buffers at EM 0x7800 + i*0x400 -> regs 0x6003124C + i*4, bits 18..26 */
    movi    a4, 0
    movi    a5, g_s3_em_rxbufs
    movi    a7, 0x600312C4
.Lemi_rx:
    mov     a6, a5
    slli    a6, a6, 12
    srli    a6, a6, 14
    slli    a8, a4, 10
    movi    a9, 0x7800
    add     a8, a8, a9
    slli    a8, a8, 16
    or      a6, a6, a8
    movi    a8, 0x6003124C
    addx4   a8, a4, a8
    s32i    a6, a8, 0
    addi    a9, a4, 18
    movi    a10, 1
    ssl     a9
    sll     a10, a10
    l32i    a11, a7, 0
    or      a11, a11, a10
    s32i    a11, a7, 0
    movi    a9, 0x110
    add     a5, a5, a9
    addi    a4, a4, 1
    movi    a9, 9
    bltu    a4, a9, .Lemi_rx

    /* 4. Program 12 ACL TX buffers at EM 0x9C00 + i*0x400 (slots 27..38) */
    movi    a4, 0
    movi    a5, g_s3_em_txbufs
.Lemi_tx:
    addi    a8, a4, 27              /* slot idx 27..38 */
    mov     a6, a5
    slli    a6, a6, 12
    srli    a6, a6, 14
    slli    a9, a8, 10
    movi    a10, 0x3000             /* 27<<10 + 0x3000 = 0x9C00 */
    add     a9, a9, a10
    slli    a9, a9, 16
    or      a6, a6, a9
    movi    a9, 0x60031204
    addx4   a9, a8, a9
    s32i    a6, a9, 0
    movi    a9, 32
    bltu    a8, a9, .Lemi_tx_lo
    addi    a10, a8, -32
    movi    a7, 0x600312C8
    j       .Lemi_tx_en
.Lemi_tx_lo:
    mov     a10, a8
    movi    a7, 0x600312C4
.Lemi_tx_en:
    movi    a11, 1
    ssl     a10
    sll     a11, a11
    l32i    a12, a7, 0
    or      a12, a12, a11
    s32i    a12, a7, 0
    movi    a9, 0x100
    add     a5, a5, a9
    addi    a4, a4, 1
    bltui   a4, 12, .Lemi_tx

    /* 5. Enable EM MMU translation (0x600312A0 = 0xCC000000, clear 0x600312C8 bit 7) */
    movi    a4, 0x600312A0
    movi    a5, 0xCC000000
    s32i    a5, a4, 0
    movi    a4, 0x600312C8
    l32i    a5, a4, 0
    movi    a6, ~0x80
    and     a5, a5, a6
    s32i    a5, a4, 0
    memw

    movi    a2, 0                   /* 0 = success */
    retw.n
    .size s3_emi_em_base_init, .-s3_emi_em_base_init

    .section .text.s3_emi_init, "ax", @progbits
    .align 4
    .literal_position
    .type s3_emi_init, @function
s3_emi_init:
    entry   sp, 32
    call8   s3_emi_em_base_init
    movi    a2, 1                   /* r_emi_init returns 1 on success */
    retw.n
    .size s3_emi_init, .-s3_emi_init

/* ============================================================================
 * void s3_intc_init(void) / s3_intc_enable(void) / s3_intc_disable(void)
 *   Routes ESP32-S3 BT_BB (source 5) -> CPU IRQ 12 & RWBLE (source 8) -> IRQ 13.
 * ============================================================================ */
    .section .text.s3_intc_init, "ax", @progbits
    .align 4
    .literal_position
    .type s3_intc_init, @function
s3_intc_init:
    entry   sp, 16
    movi    a4, g_xt_irq12_fn
    movi    a5, ROM_BT_BB_ISR
    s32i    a5, a4, 0
    movi    a4, g_xt_irq12_arg
    movi    a5, 0
    s32i    a5, a4, 0

    movi    a4, g_xt_irq13_fn
    movi    a5, ROM_RWBTDM_ISR_WRAP
    s32i    a5, a4, 0
    movi    a4, g_xt_irq13_arg
    movi    a5, 0
    s32i    a5, a4, 0

    movi    a4, S3_INTR_CORE0_BASE
    movi    a5, S3_CPU_IRQ_BT_BB
    s32i    a5, a4, (S3_INTR_SRC_BT_BB * 4)
    movi    a5, S3_CPU_IRQ_RWBLE
    s32i    a5, a4, (S3_INTR_SRC_RWBLE * 4)
    memw
    retw.n
    .size s3_intc_init, .-s3_intc_init

    .section .text.s3_intc_enable, "ax", @progbits
    .align 4
    .literal_position
    .type s3_intc_enable, @function
s3_intc_enable:
    entry   sp, 16
    rsr     a4, intenable
    movi    a5, ((1 << S3_CPU_IRQ_BT_BB) | (1 << S3_CPU_IRQ_RWBLE))
    or      a4, a4, a5
    wsr     a4, intenable
    rsync
    rsil    a4, 0                   /* enable Level-1 interrupts globally (PS.INTLEVEL=0) */
    retw.n
    .size s3_intc_enable, .-s3_intc_enable

    .section .text.s3_intc_disable, "ax", @progbits
    .align 4
    .literal_position
    .type s3_intc_disable, @function
s3_intc_disable:
    entry   sp, 16
    rsr     a4, intenable
    movi    a5, ~((1 << S3_CPU_IRQ_BT_BB) | (1 << S3_CPU_IRQ_RWBLE))
    and     a4, a4, a5
    wsr     a4, intenable
    rsync
    retw.n
    .size s3_intc_disable, .-s3_intc_disable
