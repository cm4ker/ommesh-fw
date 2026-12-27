/* ============================================================================
 * MeshCore Pure Assembly — Xtensa LX7 (ESP32-S3 Bare-Metal Wi-Fi HAL)
 * ZERO Espressif .a blobs! Calls ESP32-S3 Mask ROM PHY (0x40005xxx-6xxx)
 * directly and drives ESP32-S3 WMAC DMA (0x60033000) in pure assembly (~1.0 KB)!
 *
 * Compatible with BOTH qemu-xtensa-static (-cpu dc232b) AND ESP32-S3 silicon.
 * ============================================================================ */

/* --- ESP32-S3 Hardware Peripheral Bases --- */
.equ S3_WMAC_BASE,              0x60033000
.equ S3_WMAC_BSSID0_LO,         0x000
.equ S3_WMAC_BSSID0_HI,         0x004
.equ S3_WMAC_MAC0_LO,           0x040
.equ S3_WMAC_MAC0_HI,           0x044
.equ S3_WMAC_RX_CTRL,           0x084
.equ S3_WMAC_RX_BASE,           0x088
.equ S3_WMAC_RX_NEXT,           0x08C
.equ S3_WMAC_RX_LAST,           0x090
.equ S3_WMAC_RX_POLICY0,        0x0D8
.equ S3_WMAC_GLOBAL_EN,         0xC00
.equ S3_WMAC_INT_EN,            0xC34
.equ S3_WMAC_INT_ST,            0xC3C
.equ S3_WMAC_INT_CLR,           0xC40
.equ S3_WMAC_TXQ0_PLCP0,        0xD08
.equ S3_WMAC_TXQ0_PLCP1,        0x12F8
.equ S3_WMAC_TXQ0_PLCP2,        0x12FC
.equ S3_WMAC_TXQ0_CTRL2,        0x1314
.equ S3_WMAC_TXQ0_DUR,          0x1318

.equ S3_APB_CTRL,               0x60026000
.equ S3_APB_WIFI_CLK_EN,        0x14
.equ S3_APB_WIFI_RST_EN,        0x18

.equ S3_EFUSE_BASE,             0x60007000
.equ S3_EFUSE_MAC0,             0x44
.equ S3_EFUSE_MAC1,             0x48

/* --- ESP32-S3 Mask ROM PHY Entry Points (esp32s3.rom.ld, 0B Flash!) --- */
.equ ROM_S3_PHY_GET_ROMFUNCS,   0x40005C58
.equ ROM_S3_I2C_WRITE_REG,      0x40005CDC  /* rom_chip_i2c_writeReg (RF/PLL I2C!) */
.equ ROM_S3_I2C_READ_MASK,      0x40005D54  /* rom_i2c_readReg_Mask */
.equ ROM_S3_I2C_WRITE_MASK,     0x40005D6C  /* rom_i2c_writeReg_Mask */
.equ ROM_S3_PBUS_WORKMODE,      0x40005E2C
.equ ROM_S3_ENABLE_CCA,         0x40005E80
.equ ROM_S3_SET_RXCLK_EN,       0x40005F10
.equ ROM_S3_SET_TXCLK_EN,       0x40005F34
.equ ROM_S3_WRITE_GAIN_MEM,     0x40005F88
.equ ROM_S3_DISABLE_WIFI_AGC,   0x40005FA0
.equ ROM_S3_ENABLE_WIFI_AGC,    0x40005FAC
.equ ROM_S3_I2CMST_INIT,        0x40006000
.equ ROM_S3_FE_REG_INIT,        0x40006018
.equ ROM_S3_AGC_REG_INIT,       0x40006024
.equ ROM_S3_BB_REG_INIT,        0x40006030
.equ ROM_S3_MAC_ENABLE_BB,      0x4000603C
.equ ROM_S3_FE_TXRX_RESET,      0x40006060
.equ ROM_S3_PHY_XPD_RF,         0x40006090
.equ ROM_S3_OPEN_I2C_XPD,       0x400061E0
.equ ROM_S3_PHY_BBPLL_CAL,      0x4000630C
.equ ROM_S3_PHY_PARAM_ADDR,     0x40006324
.equ ROM_S3_PHY_REG_INIT,       0x40006330
.equ ROM_S3_SET_CHAN_REG,       0x4000633C
.equ ROM_S3_PHY_I2C_INIT1,      0x40006354
.equ ROM_S3_PHY_CLOSE_RF,       0x400063C0
.equ ROM_S3_PHY_ANT_INIT,       0x400063E4
.equ ROM_S3_ETS_DELAY_US,       0x40000600

.equ S3_RX_DESC_CNT,            24
.equ S3_RX_BUF_SIZE,            1728
.equ S3_TX_PEND_CNT,            28
.equ S3_TX_PEND_STRIDE,         832   /* aligned cell, including FCS */
.equ S3_TX_PART_OFFSET,          800
.equ S3_TX_SMALL_OFFSET,         416
    .weak g_s3_conn_intv_ms
    .weak g_s3_hci_conn_valid
    .weak mc_wifi_rt_open_pair

    .weak hal_cpu_set_xtal40
    .weak hal_cpu_set_pll80
    .weak g_s3_ble_running
    .weak g_s3_coex_phase
    .weak s3_coex_wifi_allowed
    .weak s3_coex_wifi_lock
    .weak g_s3_tdm_p0_len
    .weak g_s3_short_us
    .weak g_s3_short_hint
    .weak s3_coex_route_bt
    .weak g_esp_sim_flash_ptr

/* --- Static DMA Descriptor Ring & Buffers in DRAM (.bss) --- */
    .section .bss.wifi_s3_dma, "aw", @nobits
    .align 16
g_s3_rx_desc:
    .space (S3_RX_DESC_CNT * 12)
    .align 16
g_s3_tx_desc:
    .space 16
    .align 16
g_s3_rx_bufs:
    .space (S3_RX_DESC_CNT * S3_RX_BUF_SIZE)
    .align 16
g_s3_tx_buf:
    .space 1600
g_s3_rx_idx:
    .space 4
    .globl g_s3_wifi_up
    .globl g_s3_wifi_ch
g_s3_wifi_up:
    .space 4
g_s3_wifi_ch:
    .space 4
    .globl g_s3_phy_funs
    .globl g_s3_phy_param
    .globl g_s3_phy_up
g_s3_phy_funs:
    .space 4
g_s3_phy_up:
    .space 4
g_s3_trace:
    .space 24
    .align 16
g_s3_phy_param:
    .space 768
    .align 16
g_s3_tx_pend_buf:
    /* The extra cell lets a double allocation at index 27 stay
     * contiguous for DMA. Cell zero remains reserved until release. */
    .space ((S3_TX_PEND_CNT + 1) * S3_TX_PEND_STRIDE)
g_s3_tx_pend_len:
    .space (S3_TX_PEND_CNT * 4)     /* 31 in flight, 30 ordinary grant, 29:24 retries,
                                     * 23 aging, 22 continuation, 21 more, 20:16 rate,
                                     * 15 two cells, 14 triple, 13 balanced, 12 short-slot probe,
                                     * 11 reserved draws, 10:0 length */
g_s3_tx_wait_us:
    .space 4                        /* first offer to the current unpinned head */
g_s3_tx_pend_head:
    .space 4
g_s3_tx_pend_tail:
    .space 4
    .globl g_s3_wifi_queue_stats
g_s3_wifi_queue_stats:              /* $OMMESH,COEX: depth, enqueues and full drops */
g_s3_tx_pend_cnt:
    .space 4
    .space 8                        /* cumulative since boot, including Wi-Fi restarts */
    .globl g_s3_wifi_ch_pend
g_s3_wifi_ch_pend:
    .space 4                        /* 1 = pending, 2 = lock attempts spent in this grant */
    .globl g_s3_rf_asleep
g_s3_rf_asleep:
    .space 4                        /* 1 = RF/WMAC clocks gated by hal_wifi_rf_sleep */
    .globl g_s3_wifi_rx_quiesced
g_s3_wifi_rx_quiesced:
    .space 4                        /* 1 = WMAC RX paused by s3_wifi_quiesce_rf */
g_s3_wifi_rec_pend:
    .space 4                        /* 1 = deferred hal_wifi_recover awaiting Phase 0 */
g_s3_tx_stall:
    .space 4                        /* consecutive Wi-Fi-only TXQ0 stall counter */
g_s3_tx_fail_cnt:
    .space 4                        /* observed TXQ0 timeout/collision count */
g_s3_bssid_set:
    .space 4                        /* 1 = g_s3_bssid holds active AP BSSID */
g_s3_mac:
    .space 8                        /* cached STA/AP MAC0 for hal_wifi_recover */
g_s3_bssid:
    .space 8                        /* cached BSSID0 for hal_wifi_recover */
g_s3_tx_rate:
    .space 4                        /* active TX PHY rate code (0x00=1M_L, 0x0B=6M) */
g_s3_last_rssi:
    .space 4                        /* signed dBm RSSI of last RX frame */

/* ============================================================================
 * u32 s3_get_i2c_hostid(u32 block) & void s3_chip_i2c_writeReg(block, host, reg, val)
 * Patched into g_phyFuns[0x15c] & g_phyFuns[0x18c] (mirrors ESP32-S3 silicon fix).
 * ============================================================================ */
    .section .text.s3_noop, "ax", @progbits
    .align 4
    .type s3_noop, @function
s3_noop:
    entry   sp, 16
    retw.n
    .size s3_noop, .-s3_noop

    .section .text.s3_get_i2c_hostid, "ax", @progbits
    .align 4
    .literal_position
    .type s3_get_i2c_hostid, @function
s3_get_i2c_hostid:
    entry   sp, 16
    addi    a3, a2, -98
    extui   a3, a3, 0, 8
    movi    a2, 0
    movi    a4, 9
    bltu    a4, a3, .Ls3h_en
    movi    a5, 1
    ssl     a3
    sll     a5, a5
    movi    a4, 0x227
    and     a5, a5, a4
    beqz    a5, .Ls3h_en
    movi    a2, 1
.Ls3h_en:
    movi    a4, 0x6000E048
    l32i    a5, a4, 0
    movi    a6, 0xFFFE000F
    and     a5, a5, a6
    movi    a6, 0x0001FE00
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw
    retw.n
    .size s3_get_i2c_hostid, .-s3_get_i2c_hostid

    .section .text.s3_chip_i2c_writeReg, "ax", @progbits
    .align 4
    .literal_position
    .type s3_chip_i2c_writeReg, @function
s3_chip_i2c_writeReg:
    /* a2=block, a3=host(ignored; recomputed), a4=reg, a5=val */
    entry   sp, 32
    extui   a2, a2, 0, 8
    extui   a4, a4, 0, 8
    extui   a5, a5, 0, 8
    mov     a10, a2
    call8   s3_get_i2c_hostid
    movi    a6, 0x6000E000
    slli    a10, a10, 2
    add     a6, a6, a10                     /* 0x6000E000 + host*4 */
    slli    a4, a4, 8
    slli    a5, a5, 16
    movi    a7, 0x05000000
    or      a2, a2, a4
    or      a2, a2, a5
    or      a2, a2, a7
    s32i    a2, a6, 0
    memw
    movi    a7, 0x02000000
.Ls3w_busy:
    l32i    a8, a6, 0
    bany    a8, a7, .Ls3w_busy
    retw.n
    .size s3_chip_i2c_writeReg, .-s3_chip_i2c_writeReg

    .section .text.s3_chip_i2c_readReg, "ax", @progbits
    .align 4
    .literal_position
    .type s3_chip_i2c_readReg, @function
s3_chip_i2c_readReg:
    /* a2=block, a3=host(ignored), a4=reg -> exact ram_chip_i2c_readReg via Mask ROM! */
    entry   sp, 32
    extui   a2, a2, 0, 8
    extui   a4, a4, 0, 8
    mov     a10, a2
    movi    a8, 0x40006144                  /* rom_get_i2c_mst0_mask(block) */
    callx8  a8
    mov     a5, a10                         /* a5 = mask */
    mov     a10, a2
    call8   s3_get_i2c_hostid               /* sets 0x6000E048 & returns host */
    mov     a12, a10                        /* host */
    mov     a10, a2                         /* block */
    mov     a11, a5                         /* mask */
    mov     a13, a4                         /* reg */
    movi    a8, 0x40006174                  /* rom_chip_i2c_readReg_org */
    callx8  a8
    mov     a2, a10
    retw.n
    .size s3_chip_i2c_readReg, .-s3_chip_i2c_readReg

/* ============================================================================
 * void s3_set_pbus_mem(void)
 *   Programs ESP32-S3 PBUS RX/TX hardware power state machine (46 words into
 *   0x600060CC/C8 + state pointers 0x600060E0..F4) so LNA/Mixer/RX-ADC/PA
 *   power up automatically on WMAC RX/TX!
 * ============================================================================ */
    .section .rodata.s3_pbus_tbl, "a", @progbits
    .align 4
g_s3_pbus_tbl:
    /* 0..3 (0x600060E0 lo): TX/idle on */
    .word 0x000709FF, 0x001713FF, 0x00F50000, 0x00F60000
    /* 4..6 (0x600060E0 hi): off */
    .word 0x000401FF, 0x001801FF, 0x001401FF
    /* 7..14 (0x600060E4 lo): Wi-Fi RX ON (LNA + Mixer + BB RX + ADC!) */
    .word 0x000403FF, 0x0014F9FF, 0x001801FF, 0x004801FF
    .word 0x00F00000, 0x00F10000, 0x00F20000, 0x00F40000
    /* 15..17 (0x600060E4 hi): Wi-Fi RX OFF */
    .word 0x000401FF, 0x001801FF, 0x001401FF
    /* 18..20 (0x600060E8 lo): Wi-Fi TX ON */
    .word 0x0014F9FF, 0x0044FFFF, 0x00F30000
    /* 21..22 (0x600060E8 hi): Wi-Fi TX OFF */
    .word 0x004401FF, 0x005401FF
    /* 23..26 (0x600060EC lo) */
    .word 0x000709FF, 0x001717FF, 0x00F50000, 0x00F60000
    /* 27..29 (0x600060EC hi) */
    .word 0x000401FF, 0x001801FF, 0x001401FF
    /* 30..37 (0x600060F0 lo) */
    .word 0x000403FF, 0x0014F9FF, 0x001801FF, 0x004831FF
    .word 0x00F00000, 0x00F10000, 0x00F20000, 0x00F40000
    /* 38..40 (0x600060F0 hi) */
    .word 0x000401FF, 0x001801FF, 0x001401FF
    /* 41..43 (0x600060F4 lo) */
    .word 0x0014FDFF, 0x0044FFFF, 0x00F30000
    /* 44..45 (0x600060F4 hi) */
    .word 0x004401FF, 0x005401FF

g_s3_rx_rf_tbl:
    .byte 0xA0, 0x84, 0x86, 0xE2, 0xE8, 0xD0, 0xF4, 0xF8, 0xFE
g_s3_rx_step_tbl:
    .byte 7, 9, 8, 5, 8, 12, 11, 7, 16
g_s3_rx_bbmin_tbl:
    .byte 0, 0, 0, 0, 0, 0, 4, 8, 10
g_s3_rx_bb_tbl:
    .byte 0, 1, 5, 13, 29
/* Graduated TX gain memory tables:
 *   0..15:  Wi-Fi descending (idx 0 = ~14.5 dBm default avoiding 3.3V droop -> idx 15 = min)
 *   16..31: BT/BLE ascending (matches g_s3_rf_pwr_dbm_tbl: idx 0 = min, idx 9 = dft, idx 15 = max)
 *   dig bytes store 7-bit signed 0.25 dB offset (e.g. -8=0x78, -12=0x74, -16=0x70, -24=0x68). */
g_s3_tx_pa_tbl:
    .byte 0x5F, 0x5F, 0x5F, 0x4F, 0x4F, 0x4F, 0x3F, 0x3F
    .byte 0x3F, 0x2F, 0x2F, 0x2F, 0x1F, 0x1F, 0x1F, 0x0F
    .byte 0x0F, 0x0F, 0x0F, 0x1F, 0x1F, 0x1F, 0x2F, 0x2F
    .byte 0x2F, 0x4F, 0x4F, 0x5F, 0x5F, 0x5F, 0x6F, 0x6F
g_s3_tx_dig_tbl:
    .byte 0x78, 0x74, 0x70, 0x78, 0x74, 0x70, 0x78, 0x74
    .byte 0x70, 0x78, 0x74, 0x70, 0x78, 0x74, 0x70, 0x70
    .byte 0x68, 0x70, 0x78, 0x70, 0x74, 0x78, 0x70, 0x74
    .byte 0x78, 0x78, 0x7C, 0x74, 0x78, 0x7C, 0x74, 0x78
    .align 4

    .section .text.s3_set_pbus_mem, "ax", @progbits
    .align 4
    .literal_position
    .type s3_set_pbus_mem, @function
s3_set_pbus_mem:
    entry   sp, 16
    movi    a2, 0x600060E0
    movi    a3, 0x06040300; s32i a3, a2, 0
    movi    a3, 0x110F0E07; s32i a3, a2, 4
    movi    a3, 0x16151412; s32i a3, a2, 8
    movi    a3, 0x1D1B1A17; s32i a3, a2, 12
    movi    a3, 0x2826251E; s32i a3, a2, 16
    movi    a3, 0x2D2C2B29; s32i a3, a2, 20
    memw

    movi    a2, g_s3_pbus_tbl
    movi    a3, 0x600060C8                  /* PBUS_MEM_CTRL */
    movi    a4, 0x600060CC                  /* PBUS_MEM_DATA */
    movi    a5, 0xFFFC00FF
    movi    a6, 0xFFFCFFFF
    movi    a7, 0x200                       /* idx + 0x200 (bit 9 -> bit 17 strobe) */
    movi    a8, 0x22E                       /* 0x200 + 46 */
.Ls3p_lp:
    l32i    a9, a2, 0
    s32i    a9, a4, 0
    memw
    l32i    a9, a3, 0
    and     a9, a9, a5
    slli    a10, a7, 8
    or      a9, a9, a10
    s32i    a9, a3, 0
    memw
    l32i    a9, a3, 0
    and     a9, a9, a6
    s32i    a9, a3, 0
    memw
    addi    a2, a2, 4
    addi    a7, a7, 1
    bltu    a7, a8, .Ls3p_lp
    retw.n
    .size s3_set_pbus_mem, .-s3_set_pbus_mem

/* ============================================================================
 * void hal_wifi_read_mac(u8 *mac6)
 * ============================================================================ */
    .section .text.hal_wifi_read_mac, "ax", @progbits
    .align 4
    .literal_position
    .globl hal_wifi_read_mac
    .type hal_wifi_read_mac, @function
hal_wifi_read_mac:
    entry   sp, 16
    movi    a3, S3_EFUSE_BASE
    l32i    a4, a3, S3_EFUSE_MAC0
    l32i    a5, a3, S3_EFUSE_MAC1
    srli    a6, a5, 8;  s8i a6, a2, 0
    s8i     a5, a2, 1
    srli    a6, a4, 24; s8i a6, a2, 2
    srli    a6, a4, 16; s8i a6, a2, 3
    srli    a6, a4, 8;  s8i a6, a2, 4
    s8i     a4, a2, 5
    retw.n
    .size hal_wifi_read_mac, .-hal_wifi_read_mac

/* ============================================================================
 * Low-level WMAC / FE / I2C quiesce & reset helpers (matching Espressif
 * hal_mac.o hal_mac_deinit/init, lmac.o lmacDisableTransmit, phy_reg.o
 * force_txrx_off / ram_fe_i2c_reg_renew, phy_basic.o ram_i2c_master_reset)
 * ============================================================================ */
    .section .text._s3_mac_quiesce, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_mac_quiesce, @function
_s3_mac_quiesce:
    /* Bounded hal_mac_deinit: block all TXQs+RX on 0x60033CA0, wait TX/RX FSM idle */
    entry   sp, 32
    movi    a4, 0x60033CA0
    movi    a5, 0x00FF1000
    memw
    l32i    a6, a4, 0
    or      a6, a6, a5
    memw
    s32i    a6, a4, 0
    memw
    movi    a10, 20
    movi    a8, ROM_S3_ETS_DELAY_US
    callx8  a8
    movi    a5, 200                         /* up to 2 ms (200 x 10 us) */
    movi    a6, 0x6000                      /* TXing/RXing active bits */
1:  memw
    l32i    a7, a4, 0
    bnone   a7, a6, 2f
    movi    a10, 10
    movi    a8, ROM_S3_ETS_DELAY_US
    callx8  a8
    addi    a5, a5, -1
    bnez    a5, 1b
2:  movi    a10, 5
    movi    a8, ROM_S3_ETS_DELAY_US
    callx8  a8
    retw.n
    .size _s3_mac_quiesce, .-_s3_mac_quiesce

    .section .text._s3_mac_resume, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_mac_resume, @function
_s3_mac_resume:
    /* hal_mac_init: unblock TXQs+RX on 0x60033CA0 */
    entry   sp, 16
    movi    a4, 0x60033CA0
    movi    a5, 0xFF00EFFF                  /* ~0x00FF1000 */
    memw
    l32i    a6, a4, 0
    and     a6, a6, a5
    memw
    s32i    a6, a4, 0
    memw
    retw.n
    .size _s3_mac_resume, .-_s3_mac_resume

    .section .text._s3_txq0_abort, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_txq0_abort, @function
_s3_txq0_abort:
    /* lmacDisableTransmit(0): force CCA busy, wait 16us, disarm TXQ0, restore CCA, clr state */
    entry   sp, 32
    movi    a4, 0x60033C50
    movi    a5, 0xC0000000
    memw
    l32i    a6, a4, 0
    or      a6, a6, a5
    memw
    s32i    a6, a4, 0
    memw
    movi    a10, 16
    movi    a8, ROM_S3_ETS_DELAY_US
    callx8  a8
    movi    a5, (S3_WMAC_BASE + S3_WMAC_TXQ0_PLCP0)
    movi    a7, 0x3FFFFFFF
    memw
    l32i    a6, a5, 0
    and     a6, a6, a7
    memw
    s32i    a6, a5, 0
    memw
    l32i    a6, a4, 0
    and     a6, a6, a7
    memw
    s32i    a6, a4, 0
    movi    a5, 0x60033CA4
    movi    a6, 0x00FF07FF
    s32i    a6, a5, 0
    movi    a5, 0x60033CAC
    movi    a6, 0xF
    s32i    a6, a5, 0
    memw
    retw.n
    .size _s3_txq0_abort, .-_s3_txq0_abort

    .section .text._s3_force_txrx_off, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_force_txrx_off, @function
_s3_force_txrx_off:
    /* a2 = 1: force FE TX/RX off (0x800->1us->0xA00->1us); a2 = 0: release (0x200->1us->0->1us) */
    entry   sp, 32
    movi    a4, 0x60006110
    movi    a5, 0xFFFFF0FF
    beqz    a2, .Ls3ft_on
    memw
    l32i    a6, a4, 0
    and     a6, a6, a5
    movi    a7, 0x0800
    or      a6, a6, a7
    memw
    s32i    a6, a4, 0
    memw
    movi    a10, 1
    movi    a8, ROM_S3_ETS_DELAY_US
    callx8  a8
    memw
    l32i    a6, a4, 0
    and     a6, a6, a5
    movi    a7, 0x0A00
    or      a6, a6, a7
    j       .Ls3ft_wr
.Ls3ft_on:
    memw
    l32i    a6, a4, 0
    and     a6, a6, a5
    movi    a7, 0x0200
    or      a6, a6, a7
    memw
    s32i    a6, a4, 0
    memw
    movi    a10, 1
    movi    a8, ROM_S3_ETS_DELAY_US
    callx8  a8
    memw
    l32i    a6, a4, 0
    and     a6, a6, a5
.Ls3ft_wr:
    memw
    s32i    a6, a4, 0
    memw
    movi    a10, 1
    movi    a8, ROM_S3_ETS_DELAY_US
    callx8  a8
    retw.n
    .size _s3_force_txrx_off, .-_s3_force_txrx_off

    .section .text._s3_i2c_master_reset, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_i2c_master_reset, @function
_s3_i2c_master_reset:
    /* Bounded ram_i2c_master_reset: reset host 0 (0x6000E000) & host 1 (0x6000E004) if bit 25 stuck */
    entry   sp, 16
    movi    a4, 0x6000E000
    movi    a5, 0x02000000                  /* busy bit 25 */
    movi    a6, 0x04000000                  /* reset bit 26 */
    memw
    l32i    a7, a4, 0
    bnone   a7, a5, 2f
    memw
    s32i    a6, a4, 0
    memw
    movi    a8, 5000
1:  memw
    l32i    a7, a4, 0
    bnone   a7, a5, 2f
    addi    a8, a8, -1
    bnez    a8, 1b
2:  addi    a4, a4, 4                       /* 0x6000E004 */
    memw
    l32i    a7, a4, 0
    bnone   a7, a5, 4f
    memw
    s32i    a6, a4, 0
    memw
    movi    a8, 5000
3:  memw
    l32i    a7, a4, 0
    bnone   a7, a5, 4f
    addi    a8, a8, -1
    bnez    a8, 3b
4:  retw.n
    .size _s3_i2c_master_reset, .-_s3_i2c_master_reset

    .section .text._s3_fe_i2c_reg_renew, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_fe_i2c_reg_renew, @function
_s3_fe_i2c_reg_renew:
    /* ram_fe_i2c_reg_renew (phy_reg.o): restore FE/I2C timing & btbb_wifi_bb_cfg2 */
    entry   sp, 16
    movi    a4, 0x6000E058
    l32i    a5, a4, 0; movi a6, 0xFFFFFF00; and a5, a5, a6; movi a6, 100;    or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6000E060
    l32i    a5, a4, 0; movi a6, 0xFFFF00FF; and a5, a5, a6; movi a6, 0x5000; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60006000
    l32i    a5, a4, 0; movi a6, 0x0C000000; or  a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6000E048
    l32i    a5, a4, 0; movi a6, 0xFFFE000F; and a5, a5, a6; movi a6, 0x0001FE00; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x600060FC
    l32i    a5, a4, 0; movi a6, 0xFFFF00FF; and a5, a5, a6; movi a6, 0xC800; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60026010
    l32i    a5, a4, 0; movi a6, 0x000F000B; or  a5, a5, a6; s32i a5, a4, 0
    memw
    retw.n
    .size _s3_fe_i2c_reg_renew, .-_s3_fe_i2c_reg_renew

/* ============================================================================
 * void hal_wifi_set_bssid(const u8 *bssid6)
 *   NULL or all-zero MAC clears BSSID0_HI/LO and g_s3_bssid_set.
 * ============================================================================ */
    .section .text.hal_wifi_set_bssid, "ax", @progbits
    .align 4
    .literal_position
    .globl hal_wifi_set_bssid
    .type hal_wifi_set_bssid, @function
hal_wifi_set_bssid:
    entry   sp, 16
    beqz    a2, .Ls3b_clr
    l8ui    a4, a2, 0
    l8ui    a5, a2, 1; or a10, a4, a5
    l8ui    a6, a2, 2; or a10, a10, a6
    l8ui    a7, a2, 3; or a10, a10, a7
    l8ui    a8, a2, 4; or a10, a10, a8
    l8ui    a9, a2, 5; or a10, a10, a9
    beqz    a10, .Ls3b_clr
    /* Cache BSSID for hal_wifi_recover() */
    movi    a3, g_s3_bssid
    s8i     a4, a3, 0; s8i a5, a3, 1; s8i a6, a3, 2
    s8i     a7, a3, 3; s8i a8, a3, 4; s8i a9, a3, 5
    movi    a3, g_s3_bssid_set; movi a10, 1; s32i a10, a3, 0
    movi    a3, g_s3_wifi_up;   l32i a10, a3, 0; beqz a10, .Ls3b_done
    movi    a3, g_s3_rf_asleep; l32i a10, a3, 0; bnez a10, .Ls3b_done
    movi    a3, S3_WMAC_BASE
    slli    a5, a5, 8;  or a4, a4, a5
    slli    a6, a6, 16; or a4, a4, a6
    slli    a7, a7, 24; or a4, a4, a7
    s32i    a4, a3, S3_WMAC_BSSID0_LO
    slli    a9, a9, 8;  or a8, a8, a9
    movi    a10, 0x80000000
    or      a8, a8, a10
    s32i    a8, a3, S3_WMAC_BSSID0_HI
    memw
    retw.n
.Ls3b_clr:
    movi    a4, 0
    movi    a3, g_s3_bssid;     s32i a4, a3, 0; s32i a4, a3, 4
    movi    a3, g_s3_bssid_set; s32i a4, a3, 0
    movi    a3, g_s3_wifi_up;   l32i a5, a3, 0; beqz a5, .Ls3b_done
    movi    a3, g_s3_rf_asleep; l32i a5, a3, 0; bnez a5, .Ls3b_done
    movi    a3, S3_WMAC_BASE
    s32i    a4, a3, S3_WMAC_BSSID0_LO
    s32i    a4, a3, S3_WMAC_BSSID0_HI
    memw
.Ls3b_done:
    retw.n
    .size hal_wifi_set_bssid, .-hal_wifi_set_bssid

/* ============================================================================
 * u32 s3_set_chan_freq_sw_start(u32 lut_idx, u32 attempts) -> locked
 *   HW-coex-safe RFPLL channel switch using the 85-channel hardware LUT
 *   (lut_idx = freq_mhz - 2400 = 5*ch + 7 for Wi-Fi ch 1..13).
 *   Updates 0x6000E150[27:20] (Wi-Fi HW auto-hop target) and pulses
 *   0x6000E0C4[8] while masking Level-1 BLE IRQs to avoid sequencer races.
 * ============================================================================ */
    .section .text.s3_set_chan_freq_sw_start, "ax", @progbits
    .align 4
    .literal_position
    .globl s3_set_chan_freq_sw_start
    .type s3_set_chan_freq_sw_start, @function
s3_set_chan_freq_sw_start:
    /* a2 = lut_idx (0..84) */
    entry   sp, 32
    extui   a2, a2, 0, 8
    mov     a4, a3                          /* one or three bounded attempts */
    rsil    a3, 3                           /* save PS.INTLEVEL & mask BLE ISR */
    movi    a5, 0x6000E0C4
    movi    a6, 0x6000E168                  /* bit 31 = HW freq-set busy */
    movi    a7, 0x60035000                  /* coex us clock */

    /* Clear bit 8 (SW trigger) on 0x6000E0C4 */
    memw
    l32i    a8, a5, 0
    movi    a9, 0xFFFFFEFF
    and     a8, a8, a9
    memw
    s32i    a8, a5, 0

    /* Write Wi-Fi HW auto-hop channel LUT index into 0x6000E150[27:20] */
    movi    a9, 0x6000E150
    memw
    l32i    a8, a9, 0
    movi    a10, 0xF00FFFFF
    and     a8, a8, a10
    slli    a10, a2, 20
    or      a8, a8, a10
    memw
    s32i    a8, a9, 0

    /* Write (lut_idx << 1) into 0x6000E0C4[7:0] */
    memw
    l32i    a8, a5, 0
    movi    a9, 0xFFFFFF00
    and     a8, a8, a9
    slli    a9, a2, 1
    extui   a9, a9, 0, 8
    or      a8, a8, a9
    memw
    s32i    a8, a5, 0

.Ls3sw_try:
    /* wait_freq_set_busy (timeout 1000us) */
    memw
    l32i    a11, a7, 0
    movi    a12, 1000
    movi    a13, 65536                     /* independent bound if COEX clock stalls */
1:  memw
    l32i    a9, a6, 0
    bgez    a9, 2f
    memw
    l32i    a9, a7, 0
    sub     a9, a9, a11
    addi    a13, a13, -1
    beqz    a13, .Ls3sw_fail
    bgeu    a12, a9, 1b
    /* Timeout: pulse phy_freq_module_resetn (0x6000E130 bit 17) */
    movi    a9, 0x6000E130
    l32i    a10, a9, 0; movi a11, 0xFFFDFFFF; and a10, a10, a11; s32i a10, a9, 0; memw
    l32i    a10, a9, 0; movi a11, 0x00020000; or  a10, a10, a11; s32i a10, a9, 0; memw
2:
    /* Pulse 0x6000E0C4 bit 8 (0 -> 1 -> 0) to start HW RFPLL tune */
    memw
    l32i    a8, a5, 0
    movi    a9, 0x100
    or      a8, a8, a9
    memw
    s32i    a8, a5, 0
    memw
    l32i    a8, a5, 0
    movi    a9, 0xFFFFFEFF
    and     a8, a8, a9
    memw
    s32i    a8, a5, 0

    movi    a10, 1
    movi    a8, ROM_S3_ETS_DELAY_US
    callx8  a8

    /* wait_freq_set_busy after pulse */
    memw
    l32i    a11, a7, 0
    movi    a12, 1000
    movi    a13, 65536                     /* independent bound if COEX clock stalls */
3:  memw
    l32i    a9, a6, 0
    bgez    a9, 4f
    memw
    l32i    a9, a7, 0
    sub     a9, a9, a11
    addi    a13, a13, -1
    beqz    a13, .Ls3sw_fail
    bgeu    a12, a9, 3b
    j       .Ls3sw_retry                    /* still busy, ignore any stale index */
4:
    /* Verify locked channel index in 0x6000E170[23:17] */
    movi    a9, 0x6000E170
    memw
    l32i    a8, a9, 0
    extui   a8, a8, 17, 7
    beq     a2, a8, .Ls3sw_locked
.Ls3sw_retry:
    addi    a4, a4, -1
    bnez    a4, .Ls3sw_try
.Ls3sw_fail:
    movi    a2, 0
    j       .Ls3sw_done
.Ls3sw_locked:
    movi    a2, 1
.Ls3sw_done:
    /* Restore ONLY PS.INTLEVEL (bits 3:0) */
    extui   a3, a3, 0, 4
    rsr     a4, ps
    movi    a5, ~0xF
    and     a4, a4, a5
    or      a4, a4, a3
    wsr     a4, ps
    rsync
    retw.n
    .size s3_set_chan_freq_sw_start, .-s3_set_chan_freq_sw_start

/* ============================================================================
 * void hal_wifi_set_channel(u32 ch)
 * ============================================================================ */
    .weak g_s3_ble_running

    .section .text.hal_wifi_set_channel, "ax", @progbits
    .align 4
    .literal_position
    .globl hal_wifi_set_channel
    .type hal_wifi_set_channel, @function
hal_wifi_set_channel:
    /* a2 = ch (1..13). When BLE HW auto-hopping is active, uses hardware LUT
     * via s3_set_chan_freq_sw_start(5*ch+7) so Wi-Fi & BLE coexist seamlessly!
     * Otherwise tunes RFPLL via I2C SDM + rom_set_chan_reg(0). */
    entry   sp, 48
    bnez    a2, .Ls3c_hi
    movi    a2, 1
.Ls3c_hi:
    movi    a3, 13
    bgeu    a3, a2, .Ls3c_ok
    mov     a2, a3
.Ls3c_ok:
    mov     a3, a2                          /* a3 = ch */
    movi    a4, g_s3_wifi_ch
    s32i    a3, a4, 0
    movi    a4, g_s3_rf_asleep
    l32i    a4, a4, 0
    beqz    a4, .Ls3c_awake
    retw.n
.Ls3c_awake:

    /* If native BLE HW auto-frequency hopping is active, switch via HW LUT
     * ONLY during TDM Phase 0 (when BLE is muted & Wi-Fi owns RF)!
     * RF-2: During Phase 1 (BLE), defer channel switch until Phase 0 start. */
    movi    a4, g_s3_ble_running
    beqz    a4, .Ls3c_sw_i2c
    l32i    a4, a4, 0
    beqz    a4, .Ls3c_sw_i2c

    movi    a7, 0                           /* optional unlock callback */
    movi    a2, 3                           /* normal lock attempt count */
    movi    a4, g_s3_coex_phase
    beqz    a4, .Ls3c_hw_lut
    l32i    a4, a4, 0
    bnez    a4, .Ls3c_defer
    /* FIFO drain and direct TX may both retry the requested channel in
     * the same tick. Only a new Wi-Fi grant resets an exhausted budget. */
    movi    a4, g_s3_wifi_ch_pend
    l32i    a4, a4, 0
    bnei    a4, 2, 1f
    retw.n
1:  /* A scan or recovery can request a new frequency while the previous
     * frame is still on air. Keep the requested channel pending until an
     * idle TXQ0 and enough time for the RFPLL waits plus margin. */
    movi    a4, (S3_WMAC_BASE + S3_WMAC_TXQ0_PLCP0)
    memw
    l32i    a5, a4, 0
    movi    a6, 0xC0000000
    bany    a5, a6, .Ls3c_defer
    movi    a8, s3_coex_wifi_lock
    beqz    a8, .Ls3c_hw_lut
    /* A deliberately short grant can fit one attempt (two 1ms polls
     * plus 2ms margin). Never start a full retry loop in that grant,
     * or convert the tail of a normal grant into a short one. */
    movi    a10, 8
    movi    a4, g_s3_tdm_p0_len
    beqz    a4, 1f
    l32i    a4, a4, 0
    bgeui   a4, 8, 1f
    movi    a2, 1
    movi    a10, 4
1:  callx8  a8
    mov     a7, a10
    bnez    a10, .Ls3c_hw_lut
.Ls3c_defer:
    movi    a4, g_s3_wifi_ch_pend
    movi    a5, 1
    s32i    a5, a4, 0
    retw.n

.Ls3c_hw_lut:
    /* Keep FIFO and direct TX blocked until the LUT lock is confirmed. */
    movi    a4, g_s3_wifi_ch_pend
    movi    a5, 2
    s32i    a5, a4, 0

    /* ram_disable_wifi_agc while switching Wi-Fi channel */
    movi    a4, 0x6001C01C; l32i a8, a4, 0; movi a9, 0xFF00FFFF; and a8, a8, a9
    movi    a9, 0x007F0000; or a8, a8, a9; s32i a8, a4, 0
    movi    a4, 0x6001C034; l32i a8, a4, 0; movi a9, 0x80; or a8, a8, a9; s32i a8, a4, 0
    movi    a4, 0x6001C080; l32i a8, a4, 0; movi a9, 1; or a8, a8, a9; s32i a8, a4, 0
    memw

    /* lut_idx = (2407 + 5*ch) - 2400 = 5*ch + 7 */
    slli    a10, a3, 2
    add     a10, a10, a3
    addi    a10, a10, 7
    mov     a11, a2
    call8   s3_set_chan_freq_sw_start
    mov     a2, a10
    beqz    a7, 1f
    callx8  a7
1:  beqz    a2, .Ls3c_agc_restore
    movi    a4, g_s3_wifi_ch_pend
    movi    a5, 0
    s32i    a5, a4, 0
    j       .Ls3c_set_bb

.Ls3c_sw_i2c:
    movi    a4, g_s3_wifi_ch_pend
    movi    a5, 0
    s32i    a5, a4, 0
    /* Quiesce WMAC TX/RX, force FE TX/RX off & disable Wi-Fi AGC BEFORE tuning RFPLL */
    call8   _s3_mac_quiesce
    movi    a10, 1
    call8   _s3_force_txrx_off
    /* ram_disable_wifi_agc (s3/phy_reg.o): 6001C01C[23:16]=0x7F, 6001C034|=0x80, 6001C080|=1 */
    movi    a4, 0x6001C01C; l32i a8, a4, 0; movi a9, 0xFF00FFFF; and a8, a8, a9
    movi    a9, 0x007F0000; or a8, a8, a9; s32i a8, a4, 0
    movi    a4, 0x6001C034; l32i a8, a4, 0; movi a9, 0x80; or a8, a8, a9; s32i a8, a4, 0
    movi    a4, 0x6001C080; l32i a8, a4, 0; movi a9, 1; or a8, a8, a9; s32i a8, a4, 0
    memw

    /* freq_mhz = 2407 + 5*ch; num = freq_mhz * 4000 - 3840000 (40MHz XTAL) */
    slli    a4, a3, 2
    add     a4, a4, a3                      /* 5*ch */
    movi    a5, 2407
    add     a4, a4, a5                      /* freq_mhz */
    movi    a5, 4000
    mull    a4, a4, a5
    movi    a5, 3840000
    sub     a4, a4, a5                      /* num (always > 0 for 2.4GHz) */

    /* sdm0 = num / 120000; rem = num - sdm0*120000 */
    mov     a10, a4
    movi    a11, 120000
    call8   xt_udiv32
    mov     a5, a10                         /* a5 = sdm0 */
    movi    a6, 120000
    mull    a7, a5, a6
    sub     a4, a4, a7
    slli    a4, a4, 8                       /* rem << 8 */

    /* sdm1 = (rem << 8) / 120000 */
    mov     a10, a4
    mov     a11, a6
    call8   xt_udiv32
    mov     a7, a10                         /* a7 = sdm1 */
    mull    a8, a7, a6
    sub     a4, a4, a8
    slli    a4, a4, 8                       /* rem2 << 8 */

    /* sdm2 = (rem2 << 8) / 120000 */
    mov     a10, a4
    mov     a11, a6
    call8   xt_udiv32
    mov     a4, a10                         /* a4 = sdm2 (preserved across callx8!) */

    /* Load g_s3_phy_funs pointer into a2 (preserved across callx8) */
    movi    a2, g_s3_phy_funs
    l32i    a2, a2, 0
    beqz    a2, .Ls3c_set_bb

    /* Clear bit 6 of RFPLL block 98 reg 11 before writing SDM */
    l32i    a6, a2, 0x198                   /* rom_chip_i2c_writeReg_Mask */
    movi    a10, 98; movi a11, 1; movi a12, 11; movi a13, 6; movi a14, 6; movi a15, 0
    callx8  a6

    /* Write RFPLL SDM registers via g_phyFuns[0x190] (rom_chip_i2c_writeReg) */
    l32i    a6, a2, 0x190
    movi    a10, 99; movi a11, 1; movi a12, 0; movi a13, 7;  callx8 a6
    movi    a10, 99; movi a11, 1; movi a12, 3; mov  a13, a5; callx8 a6
    movi    a10, 99; movi a11, 1; movi a12, 4; mov  a13, a7; callx8 a6
    movi    a10, 99; movi a11, 1; movi a12, 5; mov  a13, a4; callx8 a6
    movi    a10, 99; movi a11, 1; movi a12, 0; movi a13, 23; callx8 a6

    /* restart_cal(): pulse block 98 reg 0 bits 6/5 while 98[11] bit 6 == 0 (auto-cal!) */
    l32i    a6, a2, 0x198                   /* writeReg_Mask */
    movi    a10, 98; movi a11, 1; movi a12, 0; movi a13, 6; movi a14, 6; movi a15, 1; callx8 a6
    movi    a10, 98; movi a11, 1; movi a12, 0; movi a13, 5; movi a14, 5; movi a15, 0; callx8 a6
    movi    a10, 98; movi a11, 1; movi a12, 0; movi a13, 5; movi a14, 5; movi a15, 1; callx8 a6
    movi    a10, 98; movi a11, 1; movi a12, 0; movi a13, 6; movi a14, 6; movi a15, 0; callx8 a6

    /* wait_rfpll_cal_end(): poll block 98 reg 7 bit 1 up to 50 x 20us */
    l32i    a6, a2, 0x194                   /* readReg_Mask */
    movi    a5, 50
.Ls3c_pll:
    movi    a10, 20
    movi    a8, ROM_S3_ETS_DELAY_US
    callx8  a8
    movi    a10, 98; movi a11, 1; movi a12, 7; movi a13, 1; movi a14, 1
    callx8  a6
    bnez    a10, .Ls3c_locked
    addi    a5, a5, -1
    bnez    a5, .Ls3c_pll
.Ls3c_locked:
    /* Latch auto-calibrated VCO cap from 98[5] (+ 98[7] bit2) into 98[1] (+ 98[2] bit4),
     * matching read_pll_cap() + ram_write_pll_cap(), then set 98[11] bit 6 = 1! */
    movi    a10, 98; movi a11, 1; movi a12, 5
    movi    a8, 0x40005D48                  /* rom_i2c_readReg(98, 1, 5) */
    callx8  a8
    mov     a13, a10
    l32i    a6, a2, 0x190                   /* rom_chip_i2c_writeReg(98, 1, 1, cap) */
    movi    a10, 98; movi a11, 1; movi a12, 1; callx8 a6
    l32i    a6, a2, 0x194                   /* readReg_Mask(98, 1, 7, 2, 2) */
    movi    a10, 98; movi a11, 1; movi a12, 7; movi a13, 2; movi a14, 2; callx8 a6
    mov     a15, a10
    l32i    a6, a2, 0x198                   /* writeReg_Mask(98, 1, 2, 4, 4, bit2) */
    movi    a10, 98; movi a11, 1; movi a12, 2; movi a13, 4; movi a14, 4; callx8 a6
    movi    a10, 98; movi a11, 1; movi a12, 11; movi a13, 6; movi a14, 6; movi a15, 1; callx8 a6

.Ls3c_set_bb:
    /* Populate g_s3_phy_param channel fields expected by rom_set_chan_reg(cbw=0):
     *   +0x1F2 (498) = ch, +0x1F3 = 0 (CBW20), +0x1F4 = 0, +0x2A8 (680) = 1 */
    movi    a6, g_s3_phy_param
    movi    a7, 0x1F2
    add     a7, a6, a7
    s8i     a3, a7, 0
    movi    a8, 0
    s8i     a8, a7, 1
    s8i     a8, a7, 2
    movi    a7, 0x2A8
    add     a7, a6, a7
    movi    a8, 1
    s8i     a8, a7, 0

    /* rom_set_chan_reg takes cbw (0 = 20 MHz), NOT ch! */
    movi    a10, 0
    movi    a8, ROM_S3_SET_CHAN_REG
    callx8  a8
    /* Ensure AGC noise-floor registers stay at -19 (0xED) after ROM_S3_SET_CHAN_REG! */
    movi    a4, 0x6001C02C; movi a5, 0x364052ED; s32i a5, a4, 0
    movi    a4, 0x6001C0A0; movi a5, 0xEDF8C9B2; s32i a5, a4, 0
    memw

    /* force_txrx_off(0): clear TX/RX force-off bits in 0x60006110 with trailing 1us delay */
    movi    a10, 0
    call8   _s3_force_txrx_off

.Ls3c_agc_restore:
    /* ram_enable_wifi_agc (s3/phy_reg.o): 6001C080&=~1, 6001C01C[23:16]=0x20, 6001C034|=0x80 */
    movi    a4, 0x6001C080; l32i a8, a4, 0; movi a9, -2; and a8, a8, a9; s32i a8, a4, 0
    movi    a4, 0x6001C01C; l32i a8, a4, 0; movi a9, 0xFF00FFFF; and a8, a8, a9
    movi    a9, 0x00200000; or a8, a8, a9; s32i a8, a4, 0
    movi    a4, 0x6001C034; l32i a8, a4, 0; movi a9, 0x80; or a8, a8, a9; s32i a8, a4, 0
    memw
    /* Resume WMAC TX/RX if BLE is off (matching _s3_mac_quiesce on .Ls3c_sw_i2c) */
    movi    a4, g_s3_ble_running
    beqz    a4, .Ls3c_res
    l32i    a4, a4, 0
    bnez    a4, .Ls3c_chkq
.Ls3c_res:
    call8   _s3_mac_resume
.Ls3c_chkq:
    movi    a4, g_s3_wifi_ch_pend
    l32i    a8, a4, 0
    bnez    a8, 1f
    /* If WMAC RX was quiesced for BLE RFPLL calibration, re-enable it on Phase 0 restore */
    movi    a4, g_s3_wifi_rx_quiesced
    l32i    a8, a4, 0
    beqz    a8, 1f
    movi    a8, 0
    s32i    a8, a4, 0
    movi    a4, S3_WMAC_BASE
    l32i    a8, a4, S3_WMAC_RX_CTRL
    movi    a9, 0x80000001
    or      a8, a8, a9
    s32i    a8, a4, S3_WMAC_RX_CTRL
1:  memw
    retw.n
    .size hal_wifi_set_channel, .-hal_wifi_set_channel

/* ============================================================================
 * void hal_s3_phy_bringup(void)
 *   Shared ESP32-S3 2.4 GHz RF/PHY/BBPLL/PBUS/AGC bring-up (idempotent via
 *   g_s3_phy_up so Wi-Fi and BLE can share the 2.4 GHz front-end cleanly).
 * ============================================================================ */
    .section .text.hal_s3_phy_bringup, "ax", @progbits
    .align 4
    .literal_position
    .globl hal_s3_phy_bringup
    .type hal_s3_phy_bringup, @function
hal_s3_phy_bringup:
    entry   sp, 32
    movi    a4, g_s3_phy_up
    l32i    a5, a4, 0
    bnez    a5, .Ls3phy_ret
    /* Ensure CPU/APB is at 80 MHz PLL before initializing 2.4 GHz PHY */
    movi    a8, hal_cpu_set_pll80
    beqz    a8, 1f
    callx8  a8
1:
    /* Zero full g_s3_phy_param[768] for clean re-entrancy on cold recovery/re-init */
    movi    a4, g_s3_phy_param
    movi    a5, 192
    movi    a6, 0
.Ls3p_z:
    s32i    a6, a4, 0
    addi    a4, a4, 4
    addi    a5, a5, -1
    bnez    a5, .Ls3p_z

    /* Checkpoint [0]: read BBPLL reg 3 right at entry (before touching ANY register!) */
    movi    a8, ROM_S3_PHY_GET_ROMFUNCS; callx8 a8
    mov     a7, a10
    movi    a4, g_s3_phy_funs; s32i a7, a4, 0
    /* Patch Mask ROM silicon errata hooks (mirrors phy_get_romfunc_addr):
     *   +0x15C: s3_get_i2c_hostid (dual-master I2C routing)
     *   +0x080: s3_noop (prevent rom_set_chan_reg from wiping 0x6001C02C/A0 noise floor!) */
    movi    a4, s3_get_i2c_hostid; s32i a4, a7, 0x15C
    movi    a4, s3_noop;           s32i a4, a7, 128
    movi    a10, g_s3_phy_param
    movi    a8, ROM_S3_PHY_PARAM_ADDR; callx8 a8
    movi    a10, 102; movi a11, 1; movi a12, 3
    movi    a8, 0x40005D48; callx8 a8       /* rom_i2c_readReg(102,1,3) */
    movi    a4, g_s3_trace; s32i a10, a4, 0

    /* 1. Enable APB_CTRL Wi-Fi + PHY + internal I2C clocks (keep BIT(5) I2C_CLK_EN intact!) */
    movi    a3, S3_APB_CTRL
    l32i    a4, a3, S3_APB_WIFI_CLK_EN
    movi    a5, ~0x00003000                 /* clear unused bit 12 / SDIO_HOST bit 13 only */
    and     a4, a4, a5
    movi    a5, 0x00FB9FCF                  /* SYSTEM_WIFI_CLK_EN */
    or      a4, a4, a5
    s32i    a4, a3, S3_APB_WIFI_CLK_EN
    /* btbb_wifi_bb_cfg2: 0x60026010 |= 0x000F000B */
    l32i    a4, a3, 0x10
    movi    a5, 0x000F000B
    or      a4, a4, a5
    s32i    a4, a3, 0x10
    memw

    /* 1a. Power up Wi-Fi digital domain (RTC_CNTL_DIG_PWC 0x60008090 + DIG_ISO 0x60008094) */
    movi    a4, 0x60008090                  /* RTC_CNTL_DIG_PWC */
    l32i    a5, a4, 0
    movi    a6, 0xFFFDFFFF                  /* clear bit 17 (WIFI_FORCE_PD) */
    and     a5, a5, a6
    movi    a6, 0x00040000                  /* set bit 18 (WIFI_FORCE_PU) */
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw
    movi    a10, 20
    movi    a8, ROM_S3_ETS_DELAY_US
    callx8  a8

    /* Pulse modem reset while isolated:
     *   - BT digital domain powered OFF -> 0x0007 (WIFIBB|FE|WIFIMAC only)
     *   - BT digital domain powered ON  -> 0x2A1F (MODEM_RESET_FIELD_WHEN_PU) */
    movi    a4, 0x60008090
    l32i    a6, a4, 0
    movi    a5, 0x00000007
    bbci    a6, 12, .Ls3p_rst               /* BT_FORCE_PU == 0 -> Wi-Fi+FE only */
    bbsi    a6, 11, .Ls3p_rst               /* BT_FORCE_PD == 1 -> Wi-Fi+FE only */
    movi    a5, 0x00002A1F
.Ls3p_rst:
    movi    a3, S3_APB_CTRL
    l32i    a4, a3, S3_APB_WIFI_RST_EN
    or      a6, a4, a5
    s32i    a6, a3, S3_APB_WIFI_RST_EN
    memw
    movi    a6, -1
    xor     a5, a5, a6
    and     a4, a4, a5
    s32i    a4, a3, S3_APB_WIFI_RST_EN
    memw

    movi    a4, 0x60008094                  /* RTC_CNTL_DIG_ISO */
    l32i    a5, a4, 0
    movi    a6, 0xEFFFFFFF                  /* clear bit 28 (WIFI_FORCE_ISO) */
    and     a5, a5, a6
    movi    a6, 0x20000000                  /* set bit 29 (WIFI_FORCE_NOISO) */
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw

    /* Checkpoint [1]: after clocks + DIG_PWC/DIG_ISO + 0x2A1F reset */
    movi    a10, 102; movi a11, 1; movi a12, 3
    movi    a8, 0x40005D48; callx8 a8
    movi    a4, g_s3_trace; s32i a10, a4, 4

    /* 1b. Power up Wi-Fi/RF analog domain (clear FE/RF power-down bits in 0x6002600C & 0x600061C0!) */
    movi    a3, 0x6002600C                  /* APB_CTRL_FRONT_END_MEM_PD */
    l32i    a4, a3, 0
    movi    a5, -3                          /* clear bits 0..1 */
    and     a4, a4, a5
    s32i    a4, a3, 0
    movi    a3, 0x600061C0                  /* FE/RF XPD power-down ctrl: 0x0000 = ON (0x5555 = PD!) */
    l32i    a4, a3, 0
    movi    a5, 0xFFFF0000
    and     a4, a4, a5
    s32i    a4, a3, 0
    memw

    /* 2. Use UNPATCHED Mask ROM PHY I2C (already verified returning BBPLL OC_DIV=0x08!) */
    movi    a4, 0x6000E058
    l32i    a5, a4, 0; movi a6, 0xFFFFFF00; and a5, a5, a6; movi a6, 100; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6000E060
    l32i    a5, a4, 0; movi a6, 0xFFFF00FF; and a5, a5, a6; movi a6, 0x5000; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60006000
    l32i    a5, a4, 0; movi a6, 0x0C000000; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x600060FC
    l32i    a5, a4, 0; movi a6, 0xFFFF00FF; and a5, a5, a6; movi a6, 0xC800; or a5, a5, a6; s32i a5, a4, 0
    memw

    /* Pre-populate required phy_param fields BEFORE rom_phy_i2c_init1 / rom_phy_reg_init:
     *   +189..208: analog RF/RFPLL/FE I2C init defaults (verified from s3 phy_get_i2c_data)
     *   +0x1F2: ch=1, +0x1F5: agc_target=76, +0x1F6: agc_max_gain=82
     *   +0x2A6: phy_bbpll_en_usb=1 (keep USB 48MHz!), +0x2A8: init flag=1 */
    movi    a4, g_s3_phy_param
    movi    a6, 27;   s8i a6, a4, 189
    movi    a6, 119;  s8i a6, a4, 190
    movi    a6, 8;    s8i a6, a4, 191
    movi    a6, 164;  s8i a6, a4, 192
    movi    a6, 10;   s8i a6, a4, 193
    movi    a6, 8;    s8i a6, a4, 194
    movi    a6, 95;   s8i a6, a4, 195
    movi    a6, 10;   s8i a6, a4, 196
    movi    a6, 116;  s8i a6, a4, 197
    movi    a6, 5;    s8i a6, a4, 198
    movi    a6, 127;  s8i a6, a4, 199
    movi    a6, 0;    s8i a6, a4, 200
    movi    a6, 0xF0; s8i a6, a4, 201
    movi    a6, 2;    s8i a6, a4, 202
    movi    a6, 63;   s8i a6, a4, 203
    movi    a6, 0xA8; s8i a6, a4, 204
    movi    a6, 0xF3; s8i a6, a4, 205
    movi    a6, 0x94; s8i a6, a4, 206
    movi    a6, 68;   s8i a6, a4, 207
    movi    a6, 38;   s8i a6, a4, 208
    movi    a5, 0x164
    add     a5, a4, a5
    movi    a6, -19
    s16i    a6, a5, 0                       /* +0x164: noise_floor = -19 (0xED) */
    movi    a5, 0x1F2
    add     a5, a4, a5
    movi    a6, 1;  s8i a6, a5, 0           /* +0x1F2: ch = 1 */
    movi    a6, 76; s8i a6, a5, 3           /* +0x1F5: agc_target = 76 */
    movi    a6, 82; s8i a6, a5, 4           /* +0x1F6: agc_max_gain = 82 */
    movi    a5, 0x2A6
    add     a5, a4, a5
    movi    a6, 1;  s8i a6, a5, 0           /* +0x2A6: phy_bbpll_en_usb = 1 (keep USB 48MHz!) */
    s8i     a6, a5, 2                       /* +0x2A8: init flag */
    movi    a5, 0x2DC
    add     a5, a4, a5
    movi    a6, 0x47474747                  /* +0x2DC: bt_bb_gain_set 0x60011858/5C (76-5=0x47 x4) */
    s32i    a6, a5, 0
    mov     a10, a4
    movi    a8, ROM_S3_PHY_PARAM_ADDR
    callx8  a8

    call8   _s3_i2c_master_reset
    movi    a8, ROM_S3_I2CMST_INIT;      callx8 a8
    /* NOTE: DO NOT call ROM_S3_PHY_XPD_RF here — it is RF POWER-DOWN (writes 0x600061C0=0x5555)! */
    /* Power up PLL/CKGEN/RFRX/TXRF I2C slaves via RTC_CNTL_ANA_CONF + rom_open_i2c_xpd(1) */
    movi    a4, 0x60008034                  /* RTC_CNTL_ANA_CONF: power up all I2C + I2C_RESET_POR */
    l32i    a5, a4, 0
    movi    a6, 0xFFFBFFFF                  /* clear bit 18 (I2C_RESET_POR_FORCE_PD) */
    and     a5, a5, a6
    movi    a6, 0xF8080000                  /* set bits 31..27 + bit 19 (I2C_RESET_POR_FORCE_PU) */
    or      a5, a5, a6
    s32i    a5, a4, 0
    movi    a4, 0x60008000                  /* RTC_CNTL_OPTIONS0 |= 0x80 (BB_I2C_FORCE_PU) */
    l32i    a5, a4, 0
    movi    a6, 0x80
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw
    movi    a10, 1
    movi    a8, ROM_S3_OPEN_I2C_XPD;     callx8 a8
    /* Checkpoint [2]: after I2C patch + i2cmst_init + xpd_rf + open_i2c_xpd */
    movi    a10, 102; movi a11, 1; movi a12, 3
    movi    a8, 0x40005D48; callx8 a8
    movi    a4, g_s3_trace; s32i a10, a4, 8
    movi    a10, 1
    movi    a8, ROM_S3_PHY_BBPLL_CAL;    callx8 a8
    movi    a8, ROM_S3_PHY_I2C_INIT1;    callx8 a8

    /* phy_freq_module_resetn: pulse bit 17 of 0x6000E130 (from s3/phy_hw_freq.o) */
    movi    a4, 0x6000E130
    l32i    a5, a4, 0; movi a6, 0xFFFDFFFF; and a5, a5, a6; s32i a5, a4, 0; memw
    l32i    a5, a4, 0; movi a6, 0x00020000; or  a5, a5, a6; s32i a5, a4, 0; memw

    /* Restore analog RF/RFPLL/SDM/ULP/BBTOP I2C registers + bias_reg_set(1) + init2 */
    call8   _s3_wifi_i2c_rf_cfg

    /* i2c_bbpll_set: configure BBPLL dividers via block 102 (hostid=0, preserve USB bit!) */
    l32i    a5, a7, 0x198                   /* rom_chip_i2c_writeReg_Mask */
    movi    a10, 102; movi a11, 0; movi a12, 9;  movi a13, 3; movi a14, 2; movi a15, 3; callx8 a5
    movi    a10, 102; movi a11, 0; movi a12, 9;  movi a13, 5; movi a14, 4; movi a15, 2; callx8 a5
    movi    a10, 102; movi a11, 0; movi a12, 10; movi a13, 1; movi a14, 0; movi a15, 1; callx8 a5
    /* Checkpoint [3]: after phy_i2c_init1 + bias + i2c_bbpll_set + phy_i2c_init2 */
    movi    a10, 102; movi a11, 1; movi a12, 3
    movi    a8, 0x40005D48; callx8 a8
    movi    a4, g_s3_trace; s32i a10, a4, 12

    movi    a8, ROM_S3_FE_REG_INIT;      callx8 a8
    movi    a8, ROM_S3_BB_REG_INIT;      callx8 a8
    /* ram_bb_reg_init (s3/phy_reg.o): 0x6001CC48 = 0x170433AF, 0x6001C400 |= 0x6000 */
    movi    a4, 0x6001CC48; movi a5, 0x170433AF; s32i a5, a4, 0
    movi    a4, 0x6001C400; l32i a5, a4, 0; movi a6, 0x6000; or a5, a5, a6; s32i a5, a4, 0
    memw
    movi    a10, 82; movi a11, 76
    movi    a8, ROM_S3_AGC_REG_INIT;     callx8 a8
    movi    a8, ROM_S3_PHY_REG_INIT;     callx8 a8
    /* rx_agc_reg_opt (s3/phy_reg.o) */
    movi    a4, 0x6001C1B0; l32i a5, a4, 0; movi a6, 0xF01FFFFF; and a5, a5, a6
    movi    a6, 0x04000000; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6001C068; movi a5, 0x0404; s32i a5, a4, 0
    movi    a4, 0x6001C05C; l32i a5, a4, 0; movi a6, 0xFFF80000; and a5, a5, a6
    movi    a6, 0x4E20; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6001C134; l32i a5, a4, 0; movi a6, 0xFFFFF000; and a5, a5, a6
    movi    a6, 0x0A60; or a5, a5, a6; s32i a5, a4, 0
    memw
    /* Checkpoint [4]: after FE/BB/AGC/PHY reg init */
    movi    a10, 102; movi a11, 1; movi a12, 3
    movi    a8, 0x40005D48; callx8 a8
    movi    a4, g_s3_trace; s32i a10, a4, 16
    movi    a8, ROM_S3_PHY_ANT_INIT;     callx8 a8
    movi    a8, ROM_S3_MAC_ENABLE_BB;    callx8 a8
    movi    a8, ROM_S3_FE_TXRX_RESET;    callx8 a8
    /* rf_init PBUS analog RX DCO mid-scale (0x100 x 4) & RX/TX PBUS power-up (Mask ROM!) */
    movi    a4, 0x60006110
    l32i    a5, a4, 0; movi a6, 0xFFFFFCFF; and a5, a5, a6; s32i a5, a4, 0; memw
    l32i    a8, a7, 0x1B0;               callx8 a8
    movi    a4, 0x01000100
    s32i    a4, sp, 0
    s32i    a4, sp, 4
    mov     a10, sp
    l32i    a8, a7, 0x1CC;               callx8 a8
    l32i    a8, a7, 0x1C4;               callx8 a8
    l32i    a8, a7, 0x1BC;               callx8 a8
    l32i    a8, a7, 0x1B4;               callx8 a8
    call8   s3_set_pbus_mem
    movi    a8, ROM_S3_PBUS_WORKMODE;    callx8 a8
    /* Release forced RX/TX clocks in 0x60006110 bits 17:14 so PBUS auto-controls LNA/Mixer/ADC! */
    movi    a4, 0x60006110
    l32i    a5, a4, 0; movi a6, 0xFFFC3FFF; and a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x600060C4; movi a5, 0x00002040; s32i a5, a4, 0
    movi    a4, 0x60006140; movi a5, 0x04000000; s32i a5, a4, 0
    movi    a4, 0x60006144; movi a5, 0x00103FFC; s32i a5, a4, 0
    /* rom_write_txrate_power_offset (s3/phy_reg.o): TX PA/BB/DIG rate power table */
    movi    a4, 0x60006180
    movi    a5, 0;          s32i a5, a4, 0x00; s32i a5, a4, 0x08
    movi    a5, 0x11111111; s32i a5, a4, 0x04; s32i a5, a4, 0x0C
    movi    a5, 0x44445555; s32i a5, a4, 0x10; s32i a5, a4, 0x18
    movi    a5, 0x22223333; s32i a5, a4, 0x14; s32i a5, a4, 0x1C
    movi    a5, 0xA666A666; s32i a5, a4, 0x20
    movi    a5, 0xB777B777; s32i a5, a4, 0x24
    movi    a5, 0xC888C888; s32i a5, a4, 0x28
    movi    a5, 0xD999D999; s32i a5, a4, 0x2C
    memw

    /* Call phy_rx_table_init hooks (g_phyFuns[0x248], g_phyFuns[4]) BEFORE writing gain table! */
    l32i    a8, a7, 0x248
    beqz    a8, .Ls3i_n248
    callx8  a8
.Ls3i_n248:
    l32i    a8, a7, 4
    beqz    a8, .Ls3i_n4
    callx8  a8
.Ls3i_n4:

    /* Populate calibrated RX AGC gain memory via rom_write_gain_mem:
     *   - Wi-Fi RX gain table: indices  0..82 (83 entries)
     *   - BT/BLE RX gain table: indices 83..159 (77 entries; 0x60011848[23:16] = 83 = 0x53!)
     *   bb_db   = bb_min[stage] + sub_idx (9 stages: rf=0xA0..0xFE, max bb_coarse=29=0x1D)
     *   entry16 = (rf_tbl[stage] << 8) | (bb_coarse[bb_db/6] << 3) | (bb_db%6)
     *   a10 = (entry16 << 17) | 0x00010080, a11 = 0x40200000, a12 = slot */
    movi    a4, 0                           /* i = 0..82 */
    movi    a3, 0                           /* stage = 0..8 */
    movi    a5, 0                           /* sub_idx within stage */
    l32i    a6, a7, 44                      /* rom_write_gain_mem */
.Ls3i_gain:
    movi    a8, g_s3_rx_step_tbl
    add     a8, a8, a3
    l8ui    a8, a8, 0
    bltu    a5, a8, .Ls3i_gstok
    movi    a8, 8
    bgeu    a3, a8, .Ls3i_gstok
    addi    a3, a3, 1
    movi    a5, 0
.Ls3i_gstok:
    movi    a8, g_s3_rx_bbmin_tbl
    add     a8, a8, a3
    l8ui    a8, a8, 0
    add     a8, a8, a5                      /* bb_db = bb_min[stage] + sub_idx */
    /* q = bb_db / 6 (clamped 0..4), r = bb_db % 6 */
    movi    a9, 0                           /* q */
.Ls3i_gdiv:
    bltui   a8, 6, .Ls3i_gdone
    bgeui   a9, 4, .Ls3i_gdone
    addi    a8, a8, -6
    addi    a9, a9, 1
    j       .Ls3i_gdiv
.Ls3i_gdone:
    bltui   a8, 6, .Ls3i_grmok
    movi    a8, 5
.Ls3i_grmok:
    movi    a10, g_s3_rx_bb_tbl
    add     a10, a10, a9
    l8ui    a9, a10, 0
    slli    a9, a9, 3
    or      a9, a9, a8                      /* bb_bits[7:0] */
    movi    a10, g_s3_rx_rf_tbl
    add     a10, a10, a3
    l8ui    a10, a10, 0
    slli    a10, a10, 8
    or      a10, a10, a9                    /* entry16 = (rf_byte << 8) | bb_bits */
    slli    a10, a10, 17
    movi    a8, 0x00010080
    or      a10, a10, a8
    mov     a2, a10                         /* preserve encoded gain word for BT slot */
    movi    a11, 0x40200000
    mov     a12, a4                         /* Wi-Fi RX slot 0..82 */
    callx8  a6
    movi    a8, 77
    bgeu    a4, a8, .Ls3i_gnext
    mov     a10, a2
    movi    a11, 0x40200000
    addi    a12, a4, 83                     /* BT/BLE RX slot 83..159 (right before TX base 160) */
    callx8  a6
.Ls3i_gnext:
    addi    a5, a5, 1
    addi    a4, a4, 1
    movi    a8, 83
    bltu    a4, a8, .Ls3i_gain

    /* rom_set_tx_gain_mem: populate graduated 16 Wi-Fi (base+0..15) + 16 BT/BLE (base+16..31)
     * TX gain entries via g_phyFuns[44] (rom_write_gain_mem), preserving dc0..3=0x100 & bb=0xA0. */
    movi    a4, 0x60006000; l32i a4, a4, 0
    extui   a4, a4, 18, 8                   /* base index (160) */
    movi    a3, 0                           /* table index 0..31 */
    movi    a5, 32
    l32i    a6, a7, 44                      /* rom_write_gain_mem */
.Ls3i_txg:
    movi    a8, g_s3_tx_pa_tbl
    add     a8, a8, a3
    l8ui    a10, a8, 0
    slli    a10, a10, 21
    movi    a8, 0x00100804                  /* dc0=0x100<<12 | dc1=0x100<<3 | dc2>>6 */
    or      a10, a10, a8
    movi    a8, g_s3_tx_dig_tbl
    add     a8, a8, a3
    l8ui    a11, a8, 0
    slli    a11, a11, 10
    movi    a8, 0x02000102                  /* dc3=0x100<<17 | bb=0xA0 encoding */
    or      a11, a11, a8
    add     a12, a4, a3
    callx8  a6
    addi    a3, a3, 1
    bltu    a3, a5, .Ls3i_txg

    /* set_rx_gain_table tail register updates (s3/phy_rx_gain.o): AGC max/target + IQ/DC corr */
    movi    a4, 0x6001C02C; l32i a5, a4, 0; movi a6, 0xFFFF80FF; and a5, a5, a6
    movi    a6, (82 << 8);  or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6001C13C; l32i a5, a4, 0; movi a6, 0xFE03FFFF; and a5, a5, a6
    movi    a6, (76 << 18); or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6001CD0C; movi a5, 23; s32i a5, a4, 0
    movi    a4, 0x6001C0D0; l32i a5, a4, 0; movi a6, 0xFE01FFFF; and a5, a5, a6
    movi    a6, 0x00A60000; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60011848; l32i a5, a4, 0; movi a6, 0xFF00FFFF; and a5, a5, a6
    movi    a6, 0x00530000; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6001C0A4; l32i a5, a4, 0; movi a6, 0xFFC07FFF; and a5, a5, a6
    movi    a6, (76 << 15); or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6000607C; l32i a5, a4, 0; movi a6, 0x18001800; or a5, a5, a6; s32i a5, a4, 0

    /* rfrx_sat_rst(1) + rx_agc_reg_opt + rx_11b_opt(1) from s3 bb_init */
    movi    a4, 0x6001C068; movi a5, 0x0404; s32i a5, a4, 0
    movi    a4, 0x6001C05C; l32i a5, a4, 0; movi a6, 0xD1080000; or a5, a5, a6
    movi    a6, 0xFFF80000; and a5, a5, a6; movi a6, 0x4E20; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6001C0D0; l32i a5, a4, 0; movi a6, 0x00002400; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6001C018; l32i a5, a4, 0; movi a6, 0xFFFFFBEF; and a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6001C134; l32i a5, a4, 0; movi a6, 0xFDFFFFFF; and a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6001C138; l32i a5, a4, 0; movi a6, 0xFFFFCFFF; and a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6001C044; l32i a5, a4, 0; movi a6, 0xFFFFC0FF; and a5, a5, a6
    movi    a6, 0x003F2100; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6001C124; l32i a5, a4, 0; movi a6, 0xFFFF03F0; and a5, a5, a6
    movi    a6, 0x00008403; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6001C804; l32i a5, a4, 0; movi a6, 0xFFFF0FFF; and a5, a5, a6
    movi    a6, 0x00009000; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6001C104; l32i a5, a4, 0; movi a6, 0xFFFFFE00; and a5, a5, a6
    movi    a6, 0x000001E2; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60026010; l32i a5, a4, 0; movi a6, 0x00020000; or a5, a5, a6; s32i a5, a4, 0
    memw

    movi    a8, ROM_S3_ENABLE_WIFI_AGC;  callx8 a8
    movi    a8, ROM_S3_ENABLE_CCA;       callx8 a8
    /* phy_wifi_enable_set(1): set bit 1 of 0x6002600C to route PHY to Wi-Fi! */
    movi    a4, 0x6002600C
    l32i    a5, a4, 0
    movi    a6, 2
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw
    /* rom_wifi_agc_sat_gain + noise floor + phy_chan_filt_set (required for zero-blob RX demod!) */
    movi    a4, 0x6001C064; movi a5, 0x001C2E3B; s32i a5, a4, 0
    movi    a4, 0x6001C114; s32i a5, a4, 0
    movi    a4, 0x6001C0A0; movi a5, 0xEDF8C9B2; s32i a5, a4, 0
    movi    a4, 0x6001CC5C; movi a5, 0x00007100; s32i a5, a4, 0
    movi    a4, 0x6001CC88; movi a5, 0x00200458; s32i a5, a4, 0
    movi    a4, 0x6001CCA8; movi a5, 0x9C40DBA0; s32i a5, a4, 0
    movi    a4, 0x6001CCAC; movi a5, 0x000009F6; s32i a5, a4, 0
    movi    a4, 0x6001CCB8; movi a5, 0x22612C26; s32i a5, a4, 0
    movi    a4, 0x6001CCBC; movi a5, 0x07FF7510; s32i a5, a4, 0
    movi    a4, 0x6001CCC0; movi a5, 0x002083CD; s32i a5, a4, 0
    movi    a4, 0x6001CCC4; movi a5, 0x0001C8F7; s32i a5, a4, 0

    /* ram_pbus_force_mode(0): enable PBUS workmode (0x60006104 &= ~1, 0x6000610C |= 1<<27)
     * and pulse 0x6001C02C bit 23 with gain=0x36, max_gain=0x52, nf=0xED (-19) to latch RX gain! */
    movi    a4, 0x60006104; l32i a5, a4, 0; movi a6, -2; and a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6000610C; l32i a5, a4, 0; movi a6, 0x08000000; or a5, a5, a6; s32i a5, a4, 0
    memw
    movi    a10, 1; movi a8, ROM_S3_ETS_DELAY_US; callx8 a8
    movi    a4, 0x6001C02C
    movi    a5, 0x36C052ED; s32i a5, a4, 0; memw
    movi    a10, 5; movi a8, ROM_S3_ETS_DELAY_US; callx8 a8
    movi    a5, 0x364052ED; s32i a5, a4, 0; memw
    /* Undo hal_wifi_rf_sleep()/deinit() HW-freq disable (0x6000E0C4[25] & g_phyFuns[0x240](0)) */
    movi    a4, 0x6000E0C4
    l32i    a5, a4, 0
    movi    a6, 0xFDFFFFFF
    and     a5, a5, a6
    s32i    a5, a4, 0
    memw
    movi    a4, g_s3_phy_funs
    l32i    a7, a4, 0
    beqz    a7, .Ls3phy_n240
    l32i    a8, a7, 0x240
    beqz    a8, .Ls3phy_n240
    movi    a10, 0
    callx8  a8
.Ls3phy_n240:
    movi    a4, g_s3_phy_up
    movi    a5, 1
    s32i    a5, a4, 0
    movi    a4, g_s3_rf_asleep
    movi    a5, 0
    s32i    a5, a4, 0
.Ls3phy_ret:
    retw.n
    .size hal_s3_phy_bringup, .-hal_s3_phy_bringup

/* ============================================================================
 * void _s3_wifi_wmac_init(const u8 *mac6)
 *   Shared WMAC clock wake, MAC0, 16-desc RX ring, TXQ0 EDCA & RX enable.
 *   Called by hal_wifi_init() and hal_wifi_recover() without touching PHY/BLE.
 * ============================================================================ */
    .section .text._s3_wifi_wmac_init, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_wifi_wmac_init, @function
_s3_wifi_wmac_init:
    entry   sp, 32
    /* The BLE scheduler owns all three slots in both phases. Recovering
     * the WMAC during a grant must not silently cancel the timer. */
    movi    a4, g_s3_ble_running
    beqz    a4, .Ls3i_arb
    l32i    a5, a4, 0
    bnez    a5, .Ls3i_arb_skip
.Ls3i_arb:
    /* Release any forced coex timers & keep Wi-Fi PHY enabled for simultaneous coex */
    movi    a4, 0x600350A8
    l32i    a5, a4, 0; movi a6, 0x20FFFFFF; and a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x600350B0
    l32i    a5, a4, 0; and a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60035100
    l32i    a5, a4, 0; and a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6002600C
    l32i    a5, a4, 0; movi a6, 2; or a5, a5, a6; s32i a5, a4, 0
    memw
.Ls3i_arb_skip:

    /* 2b. Wake WMAC hardware clock/power domain (hal_init: 0x60033D14 |= 2, wait bit 0) */
    movi    a4, 0x60033D14
    l32i    a5, a4, 0
    movi    a6, 2
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw
    movi    a6, 100000
.Ls3i_wake:
    l32i    a5, a4, 0
    bbsi    a5, 0, .Ls3i_awake
    addi    a6, a6, -1
    bnez    a6, .Ls3i_wake
.Ls3i_awake:
    movi    a4, 0x60033C34                  /* INT_EN = 0 */
    movi    a5, 0
    s32i    a5, a4, 0
    movi    a4, 0x60033C40                  /* INT_CLR = all */
    movi    a5, -1
    s32i    a5, a4, 0
    memw

    /* 3. Program WMAC MAC0 address + mask/enable (hal_mac_set_addr: enables HW 802.11 auto-ACK!) */
    movi    a3, S3_WMAC_BASE
    l8ui    a4, a2, 0
    l8ui    a5, a2, 1; slli a5, a5, 8;  or a4, a4, a5
    l8ui    a5, a2, 2; slli a5, a5, 16; or a4, a4, a5
    l8ui    a5, a2, 3; slli a5, a5, 24; or a4, a4, a5
    s32i    a4, a3, S3_WMAC_MAC0_LO
    l8ui    a4, a2, 4
    l8ui    a5, a2, 5; slli a5, a5, 8;  or a4, a4, a5
    s32i    a4, a3, S3_WMAC_MAC0_HI
    movi    a4, -1
    s32i    a4, a3, 0x60                    /* MAC0 mask LO = 0xFFFFFFFF */
    movi    a4, 0x0001FFFF
    s32i    a4, a3, 0x64                    /* MAC0 mask HI = 0xFFFF | bit16 EN */

    /* Configure TXQ0 EDCA (AIFS=2, CW=15, timeout=255) at 0x60033D04 */
    movi    a4, 0x60033D04
    movi    a5, 0x0200F0FF
    s32i    a5, a4, 0

    /* 4. Initialize circular RX DMA descriptor ring (word0 = owner|len|size = 0x80640640!) */
    movi    a4, g_s3_rx_desc
    movi    a5, g_s3_rx_bufs
    movi    a6, 0
    movi    a7, (0x80000000 | (S3_RX_BUF_SIZE << 12) | S3_RX_BUF_SIZE)
    movi    a9, S3_RX_BUF_SIZE
.Ls3i_ring:
    s32i    a7, a4, 0
    s32i    a5, a4, 4
    addi    a8, a6, 1
    movi    a10, S3_RX_DESC_CNT
    bltu    a8, a10, .Ls3i_nx
    movi    a8, g_s3_rx_desc
    j       .Ls3i_st
.Ls3i_nx:
    addi    a8, a4, 12
.Ls3i_st:
    s32i    a8, a4, 8
    addi    a4, a4, 12
    add     a5, a5, a9
    addi    a6, a6, 1
    movi    a10, S3_RX_DESC_CNT
    bltu    a6, a10, .Ls3i_ring

    movi    a4, g_s3_rx_idx; movi a5, 0; s32i a5, a4, 0

    /* WMAC mac_txrx_init + mac_rxbuf_init + hal_init (exact proven sequence from hal_mac.o) */
    movi    a4, 0x60033C6C
    l32i    a5, a4, 0; movi a6, 0x8080A300; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x600330D8
    movi    a6, 4
.Ls3i_p1:
    l32i    a5, a4, 0; movi a7, 64; or a5, a5, a7; movi a7, -33; and a5, a5, a7; s32i a5, a4, 0
    addi    a4, a4, 4; addi a6, a6, -1; bnez a6, .Ls3i_p1
    movi    a4, 0x60033C74; l32i a5, a4, 0; movi a6, 8; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60033100; l32i a5, a4, 0; extui a5, a5, 0, 16; movi a6, 0x05000000; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60033104; l32i a5, a4, 0; extui a5, a5, 0, 16; movi a6, 0x05000000; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60033108; l32i a5, a4, 0; extui a5, a5, 0, 16; s32i a5, a4, 0
    movi    a4, 0x6003310C; l32i a5, a4, 0; extui a5, a5, 0, 16; s32i a5, a4, 0
    movi    a4, 0x60033114; l32i a5, a4, 0; movi a6, -241; and a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60033118; l32i a5, a4, 0; movi a6, 0xF00FFFFF; and a5, a5, a6
    movi    a6, 0x81B00000; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60033C78; l32i a5, a4, 0; movi a6, 3; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60033C10; l32i a5, a4, 0; movi a6, 0xFFFFF000; and a5, a5, a6
    movi    a6, 0xC00000F0; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60033C14; l32i a5, a4, 0; movi a6, 0xFFFFF000; and a5, a5, a6
    movi    a6, 240; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60033C18; l32i a5, a4, 0; movi a6, 0xFFFFF000; and a5, a5, a6
    movi    a6, 240; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60033C94; l32i a5, a4, 0; movi a6, -241; and a5, a5, a6
    movi    a6, 64; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60033C54; l32i a5, a4, 0; movi a6, 0xFFFF0000; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60033C88; l32i a5, a4, 0; movi a6, 0xF0FFFFFF; and a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x600332B8; l32i a5, a4, 0; movi a6, 2; or a5, a5, a6; s32i a5, a4, 0
    l32i    a5, a3, S3_WMAC_RX_CTRL; movi a6, 0x7FFFFFFF; and a5, a5, a6; s32i a5, a3, S3_WMAC_RX_CTRL

    /* Configure all 4 RX policies (0x600330D8..E4) and clear BSSID filter bit16 (0x60033024..3C) */
    movi    a4, 0x600330D8
    movi    a8, 0x60033024
    movi    a6, 4
.Ls3i_p2:
    l32i    a5, a4, 0; movi a7, 5; or a5, a5, a7; movi a7, 0xFFFFF6FF; and a5, a5, a7; s32i a5, a4, 0
    l32i    a5, a8, 0; movi a7, 0xFFFEFFFF; and a5, a5, a7; s32i a5, a8, 0
    addi    a4, a4, 4; addi a8, a8, 8; addi a6, a6, -1; bnez a6, .Ls3i_p2

    /* mac_rxbuf_init: DMA upper SRAM prefix (0x3FC00000) + RX_BASE (0x60033088) */
    movi    a4, 0x60033C5C; l32i a5, a4, 0; movi a6, 0xFFF00000; and a5, a5, a6
    movi    a6, (31 << 15); or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60033C60; l32i a5, a4, 0; movi a6, 0xFFF00000; and a5, a5, a6
    movi    a6, (33 << 14); or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60033C64; l32i a5, a4, 0; movi a6, 0x000FFFFF; and a5, a5, a6
    movi    a6, (255 << 22); or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60033080; l32i a5, a4, 0; movi a6, 0xFFFFFF00; and a5, a5, a6; s32i a5, a4, 0
    movi    a4, g_s3_rx_desc
    s32i    a4, a3, S3_WMAC_RX_BASE

    /* hal_init tail + hal_mac_init + hal_crypto_init + autoack + antenna + coex PTI + rx_enable */
    movi    a4, 0x60033C00; l32i a5, a4, 0; movi a6, -241; and a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60033CA0; l32i a5, a4, 0; movi a6, 0xFF00EFFF; and a5, a5, a6; s32i a5, a4, 0
    /* Disable WMAC hardware crypto so pure-ASM software WPA2-CCMP decrypts unicast PTK & GTK */
    movi    a4, 0x60033800; movi a5, 0
    s32i    a5, a4, 0
    s32i    a5, a4, 4
    s32i    a5, a4, 8
    s32i    a5, a4, 12
    s32i    a5, a4, 16
    movi    a4, 0x60033840; s32i a5, a4, 0
    movi    a4, 0x60033404; movi a5, 0x00090A0B; s32i a5, a4, 0
    movi    a4, 0x60033408; movi a5, 0x00050100; s32i a5, a4, 0
    movi    a4, 0x6003340C; movi a5, 0x19191919; s32i a5, a4, 0
    movi    a4, 0x60033410; movi a5, 0x00090A0B; s32i a5, a4, 0
    movi    a4, 0x60033414; movi a5, 0x00050100; s32i a5, a4, 0
    movi    a4, 0x60033418; movi a5, 0; s32i a5, a4, 0
    /* hal_attenna_init: TXQ0..7 CTRL2 bit 5 = 1, bits 4:0 = 0 + 0x600332A8 */
    movi    a4, 0x60034314
    movi    a6, 8
.Ls3i_ant:
    l32i    a5, a4, 0; movi a7, -32; and a5, a5, a7; movi a7, 0x20; or a5, a5, a7; s32i a5, a4, 0
    addi    a4, a4, -76
    addi    a6, a6, -1
    bnez    a6, .Ls3i_ant
    movi    a4, 0x600332A8; l32i a5, a4, 0; movi a6, -8; and a5, a5, a6; movi a6, 0x20; or a5, a5, a6; s32i a5, a4, 0
    /* RF-2: Only set Wi-Fi coex enable (0x60035084 bit 1) if BLE is NOT in Phase 1 */
    movi    a4, g_s3_ble_running
    beqz    a4, .Ls3i_c84
    l32i    a5, a4, 0
    beqz    a5, .Ls3i_c84
    movi    a4, g_s3_coex_phase
    beqz    a4, .Ls3i_c84
    l32i    a5, a4, 0
    bnez    a5, .Ls3i_c84_skip
.Ls3i_c84:
    movi    a4, 0x60035084; l32i a5, a4, 0; movi a6, 2; or a5, a5, a6; s32i a5, a4, 0
.Ls3i_c84_skip:
    movi    a4, 0x600332AC; l32i a5, a4, 0; movi a6, 0xFFFFFF00; and a5, a5, a6; movi a6, 0x40; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60035094; l32i a5, a4, 0; movi a6, 0xFFFFF0FF; and a5, a5, a6; movi a6, 0x0400; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60033C50; l32i a5, a4, 0; movi a6, 0x3FFFFFFF; and a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60033C34; movi a5, 0x19A879E0; s32i a5, a4, 0
    movi    a4, 0x60033C6C; l32i a5, a4, 0; movi a6, 0x10000000; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6003309C; l32i a5, a4, 0; movi a6, 0xFFFF0000; and a5, a5, a6; movi a6, 0x00100201; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x600330E4; l32i a5, a4, 0; movi a6, -16; and a5, a5, a6; movi a6, 0x80E0; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x60033C40; movi a5, -1; s32i a5, a4, 0
    l32i    a4, a3, S3_WMAC_RX_CTRL
    movi    a5, 0x80000001
    or      a4, a4, a5
    s32i    a4, a3, S3_WMAC_RX_CTRL
    memw
    retw.n
    .size _s3_wifi_wmac_init, .-_s3_wifi_wmac_init

/* ============================================================================
 * i32 hal_wifi_init(const u8 *mac6)
 * ============================================================================ */
    .section .text.hal_wifi_init, "ax", @progbits
    .align 4
    .literal_position
    .globl hal_wifi_init
    .type hal_wifi_init, @function
hal_wifi_init:
    entry   sp, 32
    call8   hal_s3_phy_bringup

    /* Clear deferred coex TX queue, sleep/recovery state & cache MAC0 */
    movi    a5, 0
    movi    a4, g_s3_short_hint
    beqz    a4, 9f
    s16i    a5, a4, 0
9:  movi    a4, g_s3_wifi_ch_pend;      s32i a5, a4, 0
    movi    a4, g_s3_tx_pend_head;      s32i a5, a4, 0
    movi    a4, g_s3_tx_pend_tail;      s32i a5, a4, 0
    movi    a4, g_s3_tx_pend_cnt;       s32i a5, a4, 0
    movi    a4, g_s3_rf_asleep;         s32i a5, a4, 0
    movi    a4, g_s3_wifi_rx_quiesced;  s32i a5, a4, 0
    movi    a4, g_s3_wifi_rec_pend;     s32i a5, a4, 0
    movi    a4, g_s3_tx_stall;          s32i a5, a4, 0
    movi    a4, g_s3_tx_fail_cnt;       s32i a5, a4, 0
    movi    a4, g_s3_bssid_set;         s32i a5, a4, 0
    movi    a4, g_s3_tx_rate;           s32i a5, a4, 0
    movi    a4, g_s3_last_rssi;         s32i a5, a4, 0
    movi    a4, g_s3_mac
    l8ui    a5, a2, 0; s8i a5, a4, 0
    l8ui    a5, a2, 1; s8i a5, a4, 1
    l8ui    a5, a2, 2; s8i a5, a4, 2
    l8ui    a5, a2, 3; s8i a5, a4, 3
    l8ui    a5, a2, 4; s8i a5, a4, 4
    l8ui    a5, a2, 5; s8i a5, a4, 5

    /* Reset WMAC cleanly (safe even when BLE is active and hal_s3_phy_bringup was skipped) */
    call8   hal_s3_wifi_reset_wmac
    mov     a10, a2
    call8   _s3_wifi_wmac_init

    movi    a10, 1
    call8   hal_wifi_set_channel
    /* Checkpoint [5]: skip raw I2C diag read when BLE HW auto-hopping owns I2C master */
    movi    a4, g_s3_ble_running
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, 2f
1:  movi    a10, 98;  movi a11, 1; movi a12, 7; movi a8, 0x40005D48; callx8 a8
    slli    a5, a10, 16
    movi    a10, 99;  movi a11, 1; movi a12, 3; movi a8, 0x40005D48; callx8 a8
    slli    a10, a10, 8; or a5, a5, a10
    movi    a10, 102; movi a11, 1; movi a12, 3; movi a8, 0x40005D48; callx8 a8
    or      a10, a10, a5
    movi    a4, g_s3_trace; s32i a10, a4, 20
2:
    movi    a4, g_s3_wifi_up; movi a5, 1; s32i a5, a4, 0
    movi    a2, 0
    retw.n
    .size hal_wifi_init, .-hal_wifi_init

/* ============================================================================
 * u32 hal_wifi_poll_rx(u8 *frame_out, u32 cap)
 * ============================================================================ */
    .section .text.hal_wifi_poll_rx, "ax", @progbits
    .align 4
    .literal_position
    .globl hal_wifi_poll_rx
    .type hal_wifi_poll_rx, @function
hal_wifi_poll_rx:
    entry   sp, 32
    movi    a4, g_s3_wifi_up; l32i a4, a4, 0
    beqz    a4, .Ls3r_ret0
    movi    a4, g_s3_rf_asleep; l32i a4, a4, 0
    bnez    a4, .Ls3r_ret0
    /* If WMAC RX was quiesced for BLE RFPLL cal and RF is now available for Wi-Fi, restore it */
    movi    a4, g_s3_wifi_rx_quiesced; l32i a4, a4, 0
    beqz    a4, .Ls3r_chk_rec
    movi    a4, g_s3_ble_running
    beqz    a4, .Ls3r_qrest
    l32i    a4, a4, 0
    beqz    a4, .Ls3r_qrest
    movi    a4, g_s3_coex_phase
    beqz    a4, .Ls3r_qrest
    l32i    a4, a4, 0
    bnez    a4, .Ls3r_qok
.Ls3r_qrest:
    movi    a4, g_s3_wifi_ch; l32i a10, a4, 0
    call8   hal_wifi_set_channel
.Ls3r_chk_rec:
    /* Run deferred hal_wifi_recover cleanly once TDM enters Phase 0 (or BLE stops) */
    movi    a4, g_s3_wifi_rec_pend; l32i a5, a4, 0
    beqz    a5, .Ls3r_qok
    movi    a6, g_s3_ble_running
    beqz    a6, .Ls3r_do_rec
    l32i    a6, a6, 0
    beqz    a6, .Ls3r_do_rec
    movi    a6, g_s3_coex_phase
    beqz    a6, .Ls3r_do_rec
    l32i    a6, a6, 0
    bnez    a6, .Ls3r_qok
.Ls3r_do_rec:
    movi    a5, 0
    s32i    a5, a4, 0
    call8   hal_wifi_recover
.Ls3r_qok:
    /* RF-3: opportunistically drain deferred TX frame if in Wi-Fi window */
    movi    a4, g_s3_tx_pend_cnt; l32i a4, a4, 0
    beqz    a4, 1f
    call8   s3_wifi_flush_pending_tx
1:

    movi    a4, g_s3_rx_idx; l32i a5, a4, 0 /* start idx 0..S3_RX_DESC_CNT-1 */
    movi    a12, S3_RX_DESC_CNT             /* scan up to all ring descriptors */
.Ls3r_scan:
    addx2   a6, a5, a5; slli a6, a6, 2      /* idx * 12 */
    movi    a7, g_s3_rx_desc; add a7, a7, a6
    memw
    l32i    a6, a7, 0
    /* IMPORTANT: ESP32-S3 WMAC RX DMA sets bit 30 (EOF) while keeping bit 31 set;
     * MUST test EOF (bit 30) BEFORE bit 31! */
    bbsi    a6, 30, .Ls3r_hit               /* bit 30 (EOF) == 1 -> frame ready! */
    bbsi    a6, 31, .Ls3r_hw                /* bit 31 (owner) == 1 -> still owned by HW */
    /* owner==0 && EOF==0: multi-descriptor fragment / error -> recycle ONLY this descriptor! */
    movi    a8, (0x80000000 | (S3_RX_BUF_SIZE << 12) | S3_RX_BUF_SIZE)
    s32i    a8, a7, 0
    memw
.Ls3r_hw:
    addi    a5, a5, 1
    movi    a9, S3_RX_DESC_CNT
    bltu    a5, a9, 2f
    movi    a5, 0
2:  addi    a12, a12, -1
    bnez    a12, .Ls3r_scan

    /* Recover circular RX DMA ring ONLY if HW RX_NEXT == 0 (never wipe queued frames!) */
    movi    a6, S3_WMAC_BASE
    l32i    a7, a6, S3_WMAC_RX_NEXT
    bnez    a7, .Ls3r_none
.Ls3r_rec_ring:
    /* Only reload WMAC RX DMA if RX is currently enabled (bit 31 == 1, not quiesced) */
    l32i    a7, a6, S3_WMAC_RX_CTRL
    bgez    a7, .Ls3r_none
    movi    a8, g_s3_rx_desc
    movi    a9, S3_RX_DESC_CNT
    movi    a10, (0x80000000 | (S3_RX_BUF_SIZE << 12) | S3_RX_BUF_SIZE)
.Ls3r_rec_all:
    s32i    a10, a8, 0
    addi    a8, a8, 12
    addi    a9, a9, -1
    bnez    a9, .Ls3r_rec_all
    memw
    movi    a8, 0
    s32i    a8, a4, 0                       /* g_s3_rx_idx = 0 */
    movi    a8, g_s3_rx_desc
    s32i    a8, a6, S3_WMAC_RX_BASE
    movi    a8, 0x80000001
    or      a7, a7, a8
    s32i    a7, a6, S3_WMAC_RX_CTRL
    memw
    j       .Ls3r_none

.Ls3r_hit:
    l32i    a8, a7, 4                       /* a8 = rx_buf base (48B HW metadata + 802.11 MPDU) */
    l8ui    a9, a8, 44                      /* MPDU len lo (includes 4B FCS) */
    l8ui    a10, a8, 45
    extui   a10, a10, 0, 4
    slli    a10, a10, 8
    or      a6, a9, a10                     /* a6 = MPDU len with FCS */
    bltui   a6, 16, .Ls3r_rec
    addi    a6, a6, -4                      /* strip 4-byte FCS */
    /* When STA has a locked BSSID0, drop foreign non-Action management frames immediately
     * so neighbor beacons/probes on the same channel never burn main-loop wifi_budget! */
    movi    a9, g_s3_bssid_set; l32i a9, a9, 0
    beqz    a9, .Ls3r_keep
    movi    a10, 24
    bltu    a6, a10, .Ls3r_keep
    l8ui    a9, a8, 48                      /* frame[0] */
    extui   a10, a9, 2, 2                   /* type: 0 = MGMT */
    bnez    a10, .Ls3r_keep
    movi    a10, 0xD0
    beq     a9, a10, .Ls3r_keep             /* keep Action frames (ESP-NOW) */
    movi    a9, g_s3_bssid
    l8ui    a10, a8, 48+16; l8ui a11, a9, 0; bne a10, a11, .Ls3r_rec
    l8ui    a10, a8, 48+17; l8ui a11, a9, 1; bne a10, a11, .Ls3r_rec
    l8ui    a10, a8, 48+18; l8ui a11, a9, 2; bne a10, a11, .Ls3r_rec
    l8ui    a10, a8, 48+19; l8ui a11, a9, 3; bne a10, a11, .Ls3r_rec
    l8ui    a10, a8, 48+20; l8ui a11, a9, 4; bne a10, a11, .Ls3r_rec
    l8ui    a10, a8, 48+21; l8ui a11, a9, 5; bne a10, a11, .Ls3r_rec
.Ls3r_keep:
    l8ui    a9, a8, 0                       /* rx_buf[0] = signed i8 RSSI (dBm) */
    slli    a9, a9, 24
    srai    a9, a9, 24
    movi    a10, g_s3_last_rssi
    s32i    a9, a10, 0
    bgeu    a3, a6, .Ls3r_cl
    mov     a6, a3
.Ls3r_cl:
    addi    a8, a8, 48                      /* skip 48-byte ESP32-S3 RX HW metadata */
    movi    a9, 0
.Ls3r_cp:
    bgeu    a9, a6, .Ls3r_done
    add     a10, a8, a9; l8ui a11, a10, 0
    add     a10, a2, a9; s8i  a11, a10, 0
    addi    a9, a9, 1; j .Ls3r_cp
.Ls3r_done:
    /* Recycle descriptor back to circular HW ring (do NOT trigger RX_DSCR_RELOAD!) */
    movi    a8, (0x80000000 | (S3_RX_BUF_SIZE << 12) | S3_RX_BUF_SIZE); s32i a8, a7, 0
    memw
    addi    a5, a5, 1
    movi    a9, S3_RX_DESC_CNT
    bltu    a5, a9, 3f
    movi    a5, 0
3:  s32i    a5, a4, 0
    mov     a2, a6
    retw.n

.Ls3r_rec:
    movi    a8, (0x80000000 | (S3_RX_BUF_SIZE << 12) | S3_RX_BUF_SIZE); s32i a8, a7, 0
    memw
    addi    a5, a5, 1
    movi    a9, S3_RX_DESC_CNT
    bltu    a5, a9, 4f
    movi    a5, 0
4:  s32i    a5, a4, 0
    addi    a12, a12, -1
    bnez    a12, .Ls3r_scan
.Ls3r_none:
    /* Clear WMAC watchdog bit (0x800) if latched while RX ring is idle */
    movi    a6, (S3_WMAC_BASE + S3_WMAC_INT_CLR)
    movi    a7, 0x00000800
    s32i    a7, a6, 0
.Ls3r_ret0:
    movi    a2, 0
    retw.n
    .size hal_wifi_poll_rx, .-hal_wifi_poll_rx

/* ============================================================================
 * Internal TXQ0 hardware transmit, TDM deferred TX queue & hal_wifi_tx_raw
 * ============================================================================ */
    /* Return a nonzero PLCP code for the head of a one-tick FIFO grant.
     * The saved rate is never overwritten. Only a connected STA in
     * automatic mode can choose a faster supported data rate. */
    /* Consume one or two cells according to the original allocation.
     * The pair tag and current part length can change independently. */
    .macro S3_QUEUE_ADVANCE index, meta, tmp
    extui   \tmp, \meta, 15, 1
    addi    \index, \index, 1
    add     \index, \index, \tmp
    addi    \tmp, \index, -S3_TX_PEND_CNT
    movgez  \index, \tmp, \tmp
    .endm
#include "../../../src/include/mc_wifi_layout.h"
    .equ S3_WDEV_NEXT, 0x6003507C
    /* Same WDEV source as lmacTxFrame. Read two words outside the
     * handover lock, separated by the usual RNG sampling delay. */
    .section .text.s3_wifi_draws, "ax", @progbits
    .align 4
    .literal_position
    .globl s3_wifi_draws
    .type s3_wifi_draws, @function
s3_wifi_draws:
    entry   sp, 16
    movi    a3, 0x6003507C
    memw
    l32i    a4, a3, 0
    movi    a5, 16
1:  nop
    nop
    addi    a5, a5, -1
    bnez    a5, 1b
    movi    a3, S3_WDEV_NEXT
    memw
    l32i    a5, a3, 0
    s32i    a4, a2, 0
    s32i    a5, a2, 4
    retw.n
    .size s3_wifi_draws, .-s3_wifi_draws

    /* The layout id survives exhaustion of the reserved CW prefix. */
    .macro S3_LAYOUT_INDEX dst, meta, base
    extui   \dst, \meta, 13, 1
    bbci    \meta, 11, 94f
    movi    \dst, 1656
    add     \dst, \dst, \base
    l8ui    \dst, \dst, 7
    srli    \dst, \dst, 4
94: slli    \dst, \dst, 2
    .endm
    .macro S3_PART_OFFSET dst, meta, base, tmp
    bbci    \meta, 14, 97f
    S3_LAYOUT_INDEX \dst, \meta, \base
    movi    \tmp, s3_wifi_layout
    add     \tmp, \dst, \tmp
    l16ui   \dst, \tmp, 0
    addi    \dst, \dst, 8
    bbsi    \meta, 21, 98f
    l16ui   \tmp, \tmp, 2
    add     \dst, \dst, \tmp
    addi    \dst, \dst, 8
    j       98f
97: movi    \dst, S3_TX_SMALL_OFFSET
    bbci    \meta, 15, 98f
    movi    \dst, S3_TX_PART_OFFSET
98:
    .endm
    /* Owners of a newly built pair pass its total length. The LE16
     * in the gap after the first FCS is not part of either MPDU. */
    .macro S3_PAIR_LAYOUT offset, total, tmp
    movi    \offset, S3_TX_SMALL_OFFSET
    movi    \tmp, 820
    bgeu    \tmp, \total, 98f
    movi    \offset, S3_TX_PART_OFFSET
98:
    .endm
    .weak mc_wifi_rt_short_rate

    .section .text.s3_wifi_pair_needed, "ax", @progbits
    .align 4
    .literal_position
    .globl s3_wifi_pair_needed
    .type s3_wifi_pair_needed, @function
s3_wifi_pair_needed:
    entry   sp, 16
    movi    a2, 0
    .irp flag, g_s3_ble_running, g_s3_hci_conn_valid, g_s3_conn_intv_ms
    movi    a4, \flag
    beqz    a4, 1f
    l32i    a4, a4, 0
    beqz    a4, 1f
    .endr
    bnei    a4, 7, 1f
    movi    a2, 1
    /* Report sustained pressure separately. Do not count a single
     * stalled MPDU at the ordinary 12-attempt limit as new traffic.
     * Budget is a hint only. The launch still checks TIMER0 and IRQ. */
    movi    a4, g_s3_tx_pend_cnt
    l32i    a4, a4, 0
    bltui   a4, 4, 1f
    movi    a5, g_s3_short_hint
    beqz    a5, 1f
    l16ui   a5, a5, 0
    extui   a7, a5, 10, 6
    extui   a5, a5, 0, 10
    beqz    a5, 1f
    movi    a6, 448
    bgeu    a5, a6, 1f
    movi    a5, g_s3_tx_pend_tail
    l32i    a5, a5, 0
    movi    a6, S3_TX_PEND_CNT
    bgeu    a5, a6, 1f
    movi    a6, g_s3_tx_pend_len
    addx4   a6, a5, a6
    l32i    a5, a6, 0
    bgeui   a4, 6, 2f
    extui   a6, a5, 24, 6
    bgeui   a6, 12, 1f
    beqi    a4, 5, 2f
    /* Four queued packets are an earlier signal for medium frames.
     * Discount a head already halfway to the ordinary retry limit. */
    bgeui   a6, 6, 1f
    movi    a2, 3                           /* split medium only */
    retw.n
2:  movi    a2, 2                           /* also allow triples */
    /* Do not follow a long first half with another long first MPDU.
     * With 48M, ACK6 and 42 us of setup, 690+ bytes leave at most
     * three long backoff slots. A 568-byte part allows five. */
    bbsi    a5, 14, 1f
    extui   a6, a5, 21, 2
    bnei    a6, 1, 1f
    extui   a5, a5, 0, 11
    movi    a6, 690
    bltu    a5, a6, 1f
    bltui   a7, 4, 1f
    movi    a2, 4                           /* 568 + 568 + suffix */
1:  retw.n
    .size s3_wifi_pair_needed, .-s3_wifi_pair_needed

/* TXQ0 non-AMPDU completion. Error bits in the first status register
 * are collision and timeout. The second register holds completion.
 * A clear PLCP0 alone is insufficient to advance a fragment chain. */
    .section .text.s3_wifi_tx_ok, "ax", @progbits
    .align 4
    .literal_position
    .type s3_wifi_tx_ok, @function
s3_wifi_tx_ok:
    entry   sp, 16
    movi    a2, 0
    movi    a4, 0x60033CB0
    memw
    l32i    a5, a4, 0
    bbci    a5, 0, 1f
    movi    a4, 0x60033CA8
    l32i    a5, a4, 0
    bbsi    a5, 0, 1f
    bbsi    a5, 16, 1f
    movi    a4, 0x60034320
    l32i    a5, a4, 0
    extui   a5, a5, 12, 4
    bnez    a5, 1f
    movi    a2, 1
1:  retw.n
    .size s3_wifi_tx_ok, .-s3_wifi_tx_ok

    .section .text.s3_wifi_short_pending, "ax", @progbits
    .align 4
    .literal_position
    .globl s3_wifi_short_pending
    .type s3_wifi_short_pending, @function
s3_wifi_short_pending:
    entry   sp, 32
    mov     a14, a3                         /* optional latest launch age */
    mov     a13, a2                         /* exact TIMER0 budget in us */
    movi    a2, 0
    .irp flag, g_s3_wifi_ch_pend, g_s3_wifi_rec_pend, g_s3_rf_asleep, g_s3_wifi_rx_quiesced
    movi    a4, \flag
    l32i    a4, a4, 0
    bnez    a4, 1f
    .endr
    movi    a4, g_s3_tx_pend_cnt
    l32i    a4, a4, 0
    addi    a4, a4, -1
    movi    a6, S3_TX_PEND_CNT
    bgeu    a4, a6, 1f
    movi    a4, g_s3_tx_pend_tail
    l32i    a4, a4, 0
    movi    a6, S3_TX_PEND_CNT
    bgeu    a4, a6, 1f
    movi    a5, g_s3_tx_pend_len
    addx4   a9, a4, a5
    l32i    a5, a9, 0
    extui   a11, a5, 0, 11
    bltui   a11, 5, 1f
    bltz    a5, 1f
    /* Do not let a pre-existing, unsplittable head block every
     * later MPDU indefinitely after a link interval change. Only
     * the planner may expire an unpinned head. Charge no retries
     * for missed grants. A fresh entry always starts with bit 23 clear. */
    bnez    a14, .Ls3sp_ready
    movi    a6, 1000
    bgeu    a13, a6, .Ls3sp_ready
    movi    a7, g_s3_tx_wait_us
    movi    a6, 0x60035000
    memw
    l32i    a6, a6, 0
    bbsi    a5, 23, .Ls3sp_elapsed
    s32i    a6, a7, 0
    movi    a6, 0x00800000
    or      a5, a5, a6
    s32i    a5, a9, 0
    j       .Ls3sp_ready
.Ls3sp_elapsed:
    l32i    a7, a7, 0
    sub     a6, a6, a7
    movi    a7, 500000
    bltu    a6, a7, .Ls3sp_ready
    movi    a6, g_s3_tx_pend_tail
    S3_QUEUE_ADVANCE a4, a5, a7
    s32i    a4, a6, 0
    movi    a6, g_s3_tx_pend_cnt
    l32i    a7, a6, 0
    addi    a7, a7, -1
    s32i    a7, a6, 0
    movi    a6, g_s3_tx_fail_cnt
    l32i    a7, a6, 0
    addi    a7, a7, 1
    s32i    a7, a6, 0
    retw.n
.Ls3sp_ready:
    extui   a12, a5, 16, 7                /* include trusted fragment tags */
    bbci    a5, 14, 9f
    movi    a6, 128
    or      a12, a12, a6
9:  movi    a6, 1000
    bne     a13, a6, 2f
    movi    a6, 11
    bne     a12, a6, 2f
    movi    a6, 128
    bltu    a6, a11, 2f
    mov     a2, a12                         /* original short 6M grant */
    retw.n
2:  movi    a8, mc_wifi_rt_short_rate
    beqz    a8, 1f
    movi    a6, S3_TX_PEND_STRIDE
    mull    a6, a4, a6
    movi    a10, g_s3_tx_pend_buf
    add     a10, a10, a6
    bbci    a5, 22, 3f
    S3_PART_OFFSET a6, a5, a10, a7
    add     a10, a10, a6
3:  callx8  a8
    mov     a2, a10
1:  retw.n
    .size s3_wifi_short_pending, .-s3_wifi_short_pending

    .section .text._s3_wifi_tx_hw_now, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_wifi_tx_hw_now, @function
_s3_wifi_tx_hw_now:
    /* a2=frame, a3=len, a4=saved rate, a5=1 only for aligned FIFO head. */
    entry   sp, 48
    movi    a8, 0
    s32i    a5, sp, 12                       /* queued, including ordinary grants */
    s32i    a8, sp, 4                        /* late FIFO metadata, if pinned */
    movi    a8, s3_coex_wifi_allowed
    beqz    a8, .Ls3t_start
    beqz    a5, 2f
    movi    a7, g_s3_tdm_p0_len
    beqz    a7, 2f
    l32i    a7, a7, 0
    bnei    a7, 1, 2f
    movi    a7, g_s3_ble_running
    beqz    a7, 2f
    l32i    a7, a7, 0
    beqz    a7, 2f
    /* Re-evaluate the exact head after the handover, outside the
     * interrupt mask. No direct send can borrow this reservation. */
    movi    a7, g_s3_short_us
    beqz    a7, .Ls3t_refuse
    l16ui   a10, a7, 0
    movi    a7, 1000
    beq     a10, a7, 4f
    movi    a7, g_s3_tx_pend_tail
    l32i    a7, a7, 0
    movi    a8, S3_TX_PEND_CNT
    bgeu    a7, a8, .Ls3t_refuse
    movi    a8, g_s3_tx_pend_len
    addx4   a7, a7, a8
    s32i    a7, sp, 4
4:  movi    a11, 0
    s32i    a11, sp, 8
    addi    a11, sp, 8
    call8   s3_wifi_short_pending
    beqz    a10, .Ls3t_refuse
    mov     a4, a10
    movi    a10, 1
    /* No copy on a late launch. Let s3_coex_wifi_lock perform the
     * only admission check, after preparing the FIFO's FCS space. */
    l32i    a7, sp, 4
    beqz    a7, 5f
    s32i    a10, sp, 0
    j       .Ls3t_start
5:  movi    a8, s3_coex_wifi_allowed
    j       3f
2:  srli    a10, a3, 7                      /* normal DSSS airtime */
    movi    a7, 0x0B
    bne     a4, a7, 1f
    srli    a10, a3, 9                      /* normal 6M OFDM airtime */
1:  addi    a10, a10, 2
3:
    s32i    a10, sp, 0                      /* preserve airtime across copy */
    callx8  a8
    bnez    a10, .Ls3t_start
.Ls3t_refuse:
    movi    a2, -1                          /* caller retains the frame */
    retw.n
.Ls3t_start:
    /* Only the pinned head survives until handback. It is aligned,
     * in DMA-capable internal RAM and has room for the four FCS bytes. */
    l32i    a8, sp, 4
    mov     a10, a2
    bnez    a8, .Ls3t_fcs
    movi    a10, g_s3_tx_buf
    mov     a8, a5
    movi    a5, 0
    beqz    a8, .Ls3t_cp
    /* Both FIFO and DMA buffer have 16-byte alignment. No reads
     * beyond the MPDU. Direct callers may supply unaligned pointers. */
    addi    a8, a3, -3
.Ls3t_words:
    bgeu    a5, a8, .Ls3t_cp
    add     a6, a2, a5
    l32i    a7, a6, 0
    add     a6, a10, a5
    s32i    a7, a6, 0
    addi    a5, a5, 4
    j       .Ls3t_words
.Ls3t_cp:
    bgeu    a5, a3, .Ls3t_fcs
    add     a6, a2, a5; l8ui a7, a6, 0
    add     a6, a10, a5; s8i a7, a6, 0
    addi    a5, a5, 1; j .Ls3t_cp

.Ls3t_fcs:
    /* Zero 4-byte FCS space appended by WMAC hardware */
    movi    a7, 0
    add     a6, a10, a3
    s8i     a7, a6, 0
    s8i     a7, a6, 1
    s8i     a7, a6, 2
    s8i     a7, a6, 3

    /* Keep the copy interruptible. The deadline or the radio owner can
     * change while copying, so commit only after an atomic final check. */
    movi    a8, s3_coex_wifi_lock
    beqz    a8, 1f
    l32i    a10, sp, 0
    callx8  a8
    beqz    a10, .Ls3t_refuse
    mov     a8, a10
1:  s32i    a8, sp, 0
    l32i    a7, sp, 4
    movi    a10, g_s3_tx_buf
    movnez  a10, a2, a7
    /* DMA descriptor MUST carry len+4 in BOTH len[23:12] and size[11:0] matching PLCP1! */
    addi    a6, a3, 4                       /* a6 = total MPDU len including 4-byte FCS */
    movi    a5, g_s3_tx_desc
    slli    a7, a6, 12; or a7, a7, a6
    movi    a8, 0xC0000000; or a7, a7, a8
    s32i    a7, a5, 0
    s32i    a10, a5, 4
    movi    a8, 0; s32i a8, a5, 8
    memw

    /* Record any hardware TXQ0 timeout/collision before clearing status registers */
    movi    a8, 0x60033CA8; memw; l32i a7, a8, 0
    bbsi    a7, 16, .Ls3t_rec_fail
    bbsi    a7, 0, .Ls3t_rec_fail
    movi    a8, 0x60033CB0; memw; l32i a7, a8, 0
    bbci    a7, 0, .Ls3t_clr_st
    movi    a8, 0x60034320; l32i a7, a8, 0
    extui   a7, a7, 12, 4
    beqz    a7, .Ls3t_clr_st
.Ls3t_rec_fail:
    movi    a8, g_s3_tx_fail_cnt; l32i a7, a8, 0; addi a7, a7, 1; s32i a7, a8, 0
.Ls3t_clr_st:
    /* Clear previous TXQ0 state & program EDCA/PTI/CTRL2/HTSIG/PLCP1/PLCP2/DUR */
    movi    a8, 0x60033CA4; movi a7, 0x00FF07FF; s32i a7, a8, 0
    movi    a8, 0x60033CAC; movi a7, 0xF; s32i a7, a8, 0
    /* CWmin=15, PTI=8, AIFS=2. A queued reservation is consumed
     * even if BLE stopped since publication. Direct Wi-Fi unicast
     * and late pinned unicast draw live when no reservation remains. */
    movi    a7, 0x8200F0FF
    movi    a9, 0
    l32i    a10, sp, 12                     /* reuse local before publishing the CW cursor */
    s32i    a9, sp, 12
    movi    a14, 0
    l8ui    a9, a2, 4
    bbsi    a9, 0, 7f
    beqz    a10, .Ls3t_live
    movi    a8, g_s3_tx_pend_tail
    l32i    a9, a8, 0
    movi    a10, g_s3_tx_pend_len
    addx4   a10, a9, a10
    l32i    a10, a10, 0
    bbci    a10, 11, .Ls3t_live
    movi    a8, S3_TX_PEND_STRIDE
    mull    a9, a9, a8
    movi    a8, (g_s3_tx_pend_buf + 824)
    add     a8, a8, a9
    bbci    a10, 15, 5f
    movi    a9, S3_TX_PEND_STRIDE
    add     a8, a8, a9
5:  l8ui    a9, a8, 7
    extui   a9, a9, 0, 4
    beqz    a9, .Ls3t_draw
    s32i    a8, sp, 12
    l8ui    a9, a8, 0
    j       .Ls3t_cw
.Ls3t_live:
    l32i    a9, sp, 4
    bnez    a9, .Ls3t_draw
    movi    a9, g_s3_ble_running
    beqz    a9, .Ls3t_draw
    l32i    a9, a9, 0
    bnez    a9, 7f
.Ls3t_draw:
    movi    a8, 0x6003507C
    memw
    l32i    a9, a8, 0
.Ls3t_cw:
    extui   a9, a9, 0, 4
    mov     a14, a9
    slli    a9, a9, 12
    movi    a7, 0x820000FF
    or      a7, a7, a9
7:  movi    a8, 0x60033D04
    s32i    a7, a8, 0
    movi    a8, (S3_WMAC_BASE + S3_WMAC_TXQ0_CTRL2)
    l32i    a7, a8, 0
    movi    a9, 0xC03FC000; and a7, a7, a9
    movi    a9, 0x00400020; or a7, a7, a9   /* antenna bit 5 | non-AMPDU bit 22 | rate=0 (1Mbps) */
    s32i    a7, a8, 0
    movi    a8, 0x60034310                  /* TXQ0 HTSIG (non-AMPDU): bit 22 | (len+4) */
    movi    a9, 0x00400000; or a7, a6, a9
    s32i    a7, a8, 0
    movi    a8, (S3_WMAC_BASE + S3_WMAC_TXQ0_PLCP1)
    extui   a7, a6, 0, 12                   /* len = frame_len + 4 */
    extui   a9, a4, 0, 5
    slli    a9, a9, 12
    or      a7, a7, a9                      /* bits[16:12] = PHY rate (0x00=1M, 0x0B=6M) */
    s32i    a7, a8, 0
    movi    a8, (S3_WMAC_BASE + S3_WMAC_TXQ0_PLCP2)
    movi    a7, 0x00888880                  /* TX PTI fields */
    s32i    a7, a8, 0
    /* DUR from frame[2..3] (default 0x013A if 0) */
    l8ui    a7, a2, 2
    l8ui    a9, a2, 3; slli a9, a9, 8; or a7, a7, a9
    bnez    a7, .Ls3t_dur
    movi    a7, 0x013A
.Ls3t_dur:
    slli    a9, a7, 16; or a7, a7, a9
    movi    a8, (S3_WMAC_BASE + S3_WMAC_TXQ0_DUR)
    s32i    a7, a8, 0

    /* PLCP0: desc[19:0] | bit 21 | (bit 24 if addr1 unicast -> expect ACK) | enable(31:30) */
    movi    a6, 0x000FFFFF
    and     a6, a5, a6
    movi    a7, 0x00200000                  /* bit 21 always set */
    l8ui    a9, a2, 4                       /* addr1[0]: bit 0 == 0 -> unicast */
    bbsi    a9, 0, .Ls3t_mcast
    movi    a7, 0x01200000                  /* bit 21 | bit 24 (normal ACK policy) */
.Ls3t_mcast:
    or      a6, a6, a7
    movi    a8, (S3_WMAC_BASE + S3_WMAC_TXQ0_PLCP0)
    movi    a7, 0xC0000000
    or      a7, a6, a7
    /* Charge real elapsed time through all descriptor and register
     * preparation. Both writes below are still under the lock. */
    l32i    a9, sp, 4
    beqz    a9, 3f
    movi    a9, 0x600350AC
    memw
    l32i    a10, a9, 0
    l32i    a11, sp, 8
    movi    a9, 0x60035000
    memw
    l32i    a9, a9, 0
    sub     a9, a9, a10
    bltu    a11, a9, .Ls3t_missed
3:  s32i    a6, a8, 0
    memw
    s32i    a7, a8, 0
    memw
    /* Commit exactly one CW only after enable, even on an abort or
     * retry. Two words hold 14 nibbles, count and immutable layout.
     * A missed deadline must not consume any of them. */
    l32i    a8, sp, 12
    beqz    a8, .Ls3t_pin
    l32i    a6, a8, 0
    l32i    a7, a8, 4
    srli    a6, a6, 4
    slli    a10, a7, 28
    or      a6, a6, a10
    srli    a10, a7, 4
    movi    a11, 0x000fffff
    and     a10, a10, a11
    movi    a11, 0xff000000
    and     a7, a7, a11
    movi    a11, 0x01000000
    sub     a7, a7, a11
    or      a7, a7, a10
    s32i    a6, a8, 0
    s32i    a7, a8, 4
.Ls3t_pin:
    l32i    a2, sp, 4
    beqz    a2, 2f
    l32i    a6, a2, 0
    movi    a7, 0xffffefff
    and     a6, a6, a7
    bltui   a14, 5, .Ls3t_hint
    movi    a7, 762
    bltu    a3, a7, .Ls3t_hint
    movi    a7, g_s3_short_us
    l16ui   a7, a7, 0
    movi    a8, 370
    bgeu    a7, a8, .Ls3t_hint
    movi    a7, 0x1000
    or      a6, a6, a7
.Ls3t_hint:
    movi    a8, g_s3_short_hint
    beqz    a8, .Ls3t_mark
    l16ui   a10, a8, 0
    extui   a11, a10, 0, 10
    beqz    a11, .Ls3t_mark
    movi    a7, 448
    bgeu    a11, a7, .Ls3t_mark
    /* Require sustained pressure. At 354 us even 804 bytes
     * have room for four long slots. Keep the normal policy. */
    sub     a9, a11, a9
    movi    a7, 354
    movi    a12, 63
    bltu    a9, a7, 5f
    movi    a12, 55
5:  srli    a10, a10, 10
    addi    a10, a10, 1
    min     a10, a10, a12
    slli    a10, a10, 10
    or      a10, a10, a11
    s16i    a10, a8, 0
.Ls3t_mark:
    movi    a7, 0x80000000
    or      a6, a6, a7
    s32i    a6, a2, 0
2:  l32i    a8, sp, 0
    beqz    a8, 1f
    callx8  a8
1:  retw.n
.Ls3t_missed:
    /* The opportunity is spent. No enable, dequeue, or Retry bit. */
    l32i    a8, sp, 0
    beqz    a8, .Ls3t_refuse
    callx8  a8
    j       .Ls3t_refuse
    .size _s3_wifi_tx_hw_now, .-_s3_wifi_tx_hw_now

/* Called with interrupts masked at handback or after an ordinary
 * paired TX finishes. A pair also retries missing or failed completion
 * status. Keep the sequence number, PN and saved rate,
 * set the 802.11 Retry bit. A 600us grant leaves at least eight long
 * slots even with a 440us attempt at 54M. Bound head-of-line blocking
 * there to 12 attempts. Tighter grants can need more chances. The
 * hardware retry limit is unchanged.
 * A clear TXQ0 is not proof of ACK. Normal WMAC failure handling stays. */
    .section .text.s3_wifi_short_done, "ax", @progbits
    .align 4
    .literal_position
    .globl s3_wifi_short_done
    .type s3_wifi_short_done, @function
s3_wifi_short_done:
    entry   sp, 32
    movi    a4, g_s3_tx_pend_cnt
    l32i    a5, a4, 0
    addi    a5, a5, -1
    movi    a6, S3_TX_PEND_CNT
    bgeu    a5, a6, 3f
    movi    a6, g_s3_tx_pend_tail
    l32i    a7, a6, 0
    movi    a8, S3_TX_PEND_CNT
    bgeu    a7, a8, 3f
    movi    a8, g_s3_tx_pend_len
    addx4   a8, a7, a8
    l32i    a9, a8, 0
    bgez    a9, 3f
    bnez    a2, .Ls3sd_retry
    extui   a10, a9, 21, 2
    bnez    a10, .Ls3sd_frag
    /* Ordinary single MPDUs keep their existing completion policy.
     * Only a confirmed ACK may affect the next layout estimate. */
    bbci    a9, 12, 1f
    call8   s3_wifi_tx_ok
    movi    a8, g_s3_tx_pend_len
    addx4   a8, a7, a8
    l32i    a9, a8, 0
    beqz    a10, 1f
    j       .Ls3sd_hint
.Ls3sd_frag:
    movi    a10, 0x60033D08
    memw
    l32i    a10, a10, 0
    srli    a10, a10, 30
    bnez    a10, 3f
    call8   s3_wifi_tx_ok
    /* a8 and a9 are clobbered across call8. */
    movi    a8, g_s3_tx_pend_len
    addx4   a8, a7, a8
    l32i    a9, a8, 0
    beqz    a10, .Ls3sd_retry
.Ls3sd_hint:
    /* ACK of >=762 bytes with CW>=5 in <370 us contradicts the
     * conservative long-slot estimate. Suppress further predictions
     * without changing any active grant, retry limit or reservation. */
    bbci    a9, 12, 6f
    bbsi    a9, 30, 6f
    movi    a10, g_s3_short_hint
    beqz    a10, 6f
    l16ui   a11, a10, 0
    extui   a12, a11, 10, 6
    bltui   a12, 5, 6f
    extui   a11, a11, 0, 10
    movi    a12, 4096
    or      a11, a11, a12
    s16i    a11, a10, 0
6:  bbci    a9, 21, 1f
    /* Keep the FIFO pinned across fragment boundaries. */
    movi    a10, S3_TX_PEND_STRIDE
    mull    a10, a7, a10
    movi    a11, g_s3_tx_pend_buf
    add     a10, a10, a11
    bbci    a9, 14, .Ls3sd_pair
    S3_LAYOUT_INDEX a11, a9, a10
    movi    a12, s3_wifi_layout
    add     a12, a11, a12
    l16ui   a11, a12, 2
    bbsi    a9, 22, .Ls3sd_last
    movi    a10, 0x00200000
    or      a10, a10, a11
    j       .Ls3sd_continue
.Ls3sd_last:
    l16ui   a12, a12, 0
    add     a12, a12, a11
    add     a10, a10, a12
    l16ui   a10, a10, 14
    movi    a11, 1636
    sub     a11, a11, a12
    j       5f
.Ls3sd_pair:
    movi    a11, 412
    movi    a12, S3_TX_SMALL_OFFSET-2
    bbci    a9, 15, 9f
    movi    a11, 852
    movi    a12, S3_TX_PART_OFFSET-2
9:  add     a10, a10, a12
    l16ui   a10, a10, 0
5:  bltu    a11, a10, 1f
    bltui   a10, 32, 1f
.Ls3sd_continue:
    extui   a12, a9, 22, 1
    movi    a11, 0x001fe800
    and     a9, a9, a11
    or      a9, a9, a10
    /* Only the first acknowledgement starts the suffix clock. */
    bnez    a12, .Ls3sd_keep_age
    movi    a10, 0x60035000
    memw
    l32i    a10, a10, 0
    movi    a11, g_s3_tx_wait_us
    s32i    a10, a11, 0
.Ls3sd_keep_age:
    movi    a10, 0x00c00000
    or      a9, a9, a10
    s32i    a9, a8, 0
    retw.n
.Ls3sd_retry:
    extui   a10, a9, 24, 6
    movi    a11, 11
    bbsi    a9, 30, 4f
    movi    a11, 39
    movi    a12, g_s3_short_us
    beqz    a12, 4f
    l16ui   a12, a12, 0
    movi    a13, 600
    bgeu    a12, a13, 6f
    movi    a13, 448
    bgeu    a12, a13, 4f
    bbsi    a9, 22, 8f
    /* A first MPDU at 48M with a slow ACK can have the same
     * contention budget as its suffix. Only extend a busy handback,
     * never a reported WMAC failure, single MPDU or ordinary grant.
     * Abort clears PLCP0 enable bits but leaves the PLCP1 rate intact. */
    beqz    a2, 4f
    bbci    a9, 21, 4f
    bltu    a10, a11, 4f
    movi    a13, (S3_WMAC_BASE + S3_WMAC_TXQ0_PLCP1)
    memw
    l32i    a13, a13, 0
    extui   a13, a13, 12, 5
    bnei    a13, 8, 4f
8:  /* 56 periods take 420ms. After the first ACK an independent
     * 500ms age budget also bounds deferred suffix retries. */
    movi    a11, 55
    j       4f
6:  movi    a11, 11
4:  bgeu    a10, a11, 1f
    movi    a11, 0x3fffffff
    bbsi    a9, 22, 7f
    movi    a11, 0x3f7fffff                 /* reset wait age on a real attempt */
7:  and     a9, a9, a11
    movi    a10, 0x01000000                /* increment attempts */
    add     a9, a9, a10
    s32i    a9, a8, 0
    movi    a8, S3_TX_PEND_STRIDE
    mull    a7, a7, a8
    movi    a8, g_s3_tx_pend_buf
    add     a7, a7, a8
    bbci    a9, 22, 5f
    S3_PART_OFFSET a8, a9, a7, a11
    add     a7, a7, a8
5:  l8ui    a8, a7, 1
    movi    a9, 8
    or      a8, a8, a9
    s8i     a8, a7, 1
    retw.n
1:  S3_QUEUE_ADVANCE a7, a9, a10
    s32i    a7, a6, 0
    s32i    a5, a4, 0
3:  retw.n
    .size s3_wifi_short_done, .-s3_wifi_short_done

    .section .text.s3_wifi_tx_pair, "ax", @progbits
    .align 4
    .literal_position
    .globl s3_wifi_tx_pair
    .type s3_wifi_tx_pair, @function
s3_wifi_tx_pair:
    /* Private entry for a locally encrypted STA packet. Validate
     * all private flags and gaps before publishing either cell. */
    entry   sp, 32
    srli    a4, a3, 15
    bnez    a4, 1f
    extui   a13, a3, 0, 11
    bbsi    a3, 12, .Ls3pair_single
    bbci    a3, 14, .Ls3pair_validate
    movi    a4, 1561
    sub     a4, a13, a4
    movi    a5, 76
    bgeu    a4, a5, 1f
    S3_LAYOUT_INDEX a6, a3, a2
    extui   a5, a3, 13, 1
    beqi    a6, 4, 5f
    bnez    a5, 1f
    j       6f
5:  beqz    a5, 1f
6:  movi    a5, s3_wifi_layout
    add     a5, a5, a6
    l16ui   a6, a5, 0
    l16ui   a7, a5, 2
    add     a6, a6, a7
    sub     a5, a13, a6
    add     a7, a6, a2
    l16ui   a7, a7, 14
    bne     a7, a5, 1f
    addi    a6, a6, 16
    j       .Ls3pair_radio
.Ls3pair_single:
    bbsi    a3, 14, 1f
    bbsi    a3, 13, 1f
    bbci    a3, 11, 1f
    movi    a4, 690
    bltu    a13, a4, 1f
    movi    a4, 768
    bltu    a4, a13, 1f
    j       .Ls3pair_radio
.Ls3pair_validate:
    bbsi    a3, 13, 1f
    movi    a4, 730
    bltu    a13, a4, 1f
    movi    a4, 1596
    bltu    a4, a13, 1f
    bbci    a3, 11, .Ls3pair_radio
    movi    a4, 808
    bgeu    a4, a13, .Ls3pair_radio
    movi    a4, 1521
    bltu    a13, a4, 1f
.Ls3pair_radio:
    movi    a4, g_s3_wifi_up
    l32i    a4, a4, 0
    beqz    a4, 1f
    movi    a4, g_s3_rf_asleep
    l32i    a4, a4, 0
    bnez    a4, 1f
    bbsi    a3, 14, 2f
    bbsi    a3, 12, 2f
    /* Check permitted pair layouts before copying any part. */
    S3_PAIR_LAYOUT a6, a13, a5
    addi    a7, a6, -2
    add     a7, a2, a7
    l16ui   a7, a7, 0
    addi    a5, a13, 1
    srli    a5, a5, 1
    movi    a4, 744
    min     a4, a5, a4
    beq     a7, a4, 2f
    movi    a4, 1592
    bltu    a4, a13, 3f
    movi    a4, 784
    j       4f
3:  movi    a4, 792
4:  min     a4, a5, a4
    bne     a7, a4, 1f
2:  mov     a10, a2
    mov     a11, a3
    bbci    a3, 11, 6f
    movi    a12, S3_TX_PEND_STRIDE
    movi    a4, 820
    bgeu    a4, a13, 7f
    movi    a12, 2*S3_TX_PEND_STRIDE
7:  add     a4, a2, a12
    addi    a4, a4, -1
    l8ui    a4, a4, 0
    extui   a4, a4, 0, 4
    movi    a5, 14
    bne     a4, a5, 1f
    j       .Ls3pair_push
6:  sub     a12, a13, a7
    bbci    a3, 14, 3f
    mov     a12, a7
3:  add     a12, a12, a6                    /* exact occupied source span */
.Ls3pair_push:
    call8   _s3_wifi_tx_pend_push
    mov     a2, a10
    retw.n
1:  movi    a2, -1
    retw.n
    .size s3_wifi_tx_pair, .-s3_wifi_tx_pair

    .section .text._s3_wifi_tx_pend_push, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_wifi_tx_pend_push, @function
_s3_wifi_tx_pend_push:
    /* a2 frame, a3 length or sum of both lengths, a4 encrypted span or zero.
     * Only publish after both halves are complete. */
    entry   sp, 48
    s32i    a4, sp, 0
    movi    a4, g_s3_tx_pend_cnt
    l32i    a5, a4, 0
    /* Preserve the twelve-frame limit on ordinary links. On a
     * 7.5ms link use spare cells from short packets for a burst. */
    bltui   a5, 12, 1f
    call8   s3_wifi_pair_needed
    beqz    a10, .Ls3tp_full
1:  movi    a6, g_s3_tx_pend_head
    l32i    a7, a6, 0
    movi    a9, S3_TX_PEND_CNT
    bgeu    a7, a9, .Ls3tp_full
    beqz    a5, 2f
    bgeu    a5, a9, .Ls3tp_full
    movi    a8, g_s3_tx_pend_tail
    l32i    a8, a8, 0
    bgeu    a8, a9, .Ls3tp_full
    sub     a8, a8, a7
    beqz    a8, .Ls3tp_full
    bgez    a8, 3f
    add     a8, a8, a9
3:  bnei    a8, 1, 2f
    l32i    a9, sp, 0
    movi    a8, 820
    bnez    a9, 4f
    movi    a8, S3_TX_PEND_STRIDE - 4
4:  extui   a9, a3, 0, 11
    bltu    a8, a9, .Ls3tp_full
2:  movi    a9, S3_TX_PEND_STRIDE
    mull    a9, a7, a9
    movi    a8, g_s3_tx_pend_buf
    add     a8, a8, a9
    l32i    a9, sp, 0
    bnez    a9, .Ls3tp_secure
    movi    a9, 690
    bltu    a3, a9, .Ls3tp_copy
    movi    a9, mc_wifi_rt_open_pair
    beqz    a9, .Ls3tp_copy
    s32i    a8, sp, 4
    mov     a10, a2
    mov     a11, a3
    mov     a12, a8
    callx8  a9
    l32i    a8, sp, 4
    beqz    a10, .Ls3tp_copy
    mov     a3, a10
    j       .Ls3tp_pair
.Ls3tp_secure:
    s32i    a3, sp, 0
    mov     a3, a9
.Ls3tp_copy:
    movi    a9, 0
2:  bgeu    a9, a3, 3f
    add     a10, a2, a9; l8ui a11, a10, 0
    add     a10, a8, a9; s8i  a11, a10, 0
    addi    a9, a9, 1
    j       2b
3:  l32i    a9, sp, 0
    beqz    a9, .Ls3tp_publish
    mov     a3, a9
.Ls3tp_pair:
    movi    a12, 0x800
    and     a12, a12, a3
    bbci    a3, 12, 5f
    extui   a3, a3, 0, 11
    s32i    a12, sp, 0
    j       .Ls3tp_publish
5:  bbci    a3, 14, .Ls3tp_two
    S3_LAYOUT_INDEX a9, a3, a8
    movi    a10, s3_wifi_layout
    add     a10, a10, a9
    l16ui   a10, a10, 0
    movi    a11, 0x0020c000                 /* more, two cells, triple */
    bbci    a3, 13, 4f
    movi    a11, 0x0020e000
    j       4f
.Ls3tp_two:
    extui   a3, a3, 0, 11
    S3_PAIR_LAYOUT a9, a3, a10
    addi    a9, a9, -2
    add     a9, a8, a9
    l16ui   a10, a9, 0                      /* first length from encoder */
    sub     a11, a3, a10
    s16i    a11, a9, 0                      /* now hold the suffix length */
    movi    a9, 820
    movi    a11, 0x00200000
    bgeu    a9, a3, 4f
    movi    a11, 0x00208000
4:  mov     a3, a10
    or      a11, a11, a12
    s32i    a11, sp, 0
.Ls3tp_publish:
    movi    a8, g_s3_tx_pend_len
    slli    a9, a7, 2
    add     a8, a8, a9
    movi    a10, g_s3_tx_rate
    l32i    a10, a10, 0
    extui   a10, a10, 0, 5
    slli    a10, a10, 16
    extui   a11, a3, 0, 16
    or      a10, a10, a11
    l32i    a9, sp, 0
    or      a10, a10, a9                    /* pair tags, saved PHY, length */
    movi    a9, S3_TX_PEND_STRIDE - 4
    bgeu    a9, a3, 4f
    movi    a9, 0x8000
    or      a10, a10, a9
4:  s32i    a10, a8, 0
    S3_QUEUE_ADVANCE a7, a10, a9
    s32i    a7, a6, 0
    addi    a5, a5, 1
    s32i    a5, a4, 0
    l32i    a5, a4, 4
    addi    a5, a5, 1
    s32i    a5, a4, 4
    movi    a2, 0
    retw.n
.Ls3tp_full:
    l32i    a5, a4, 8
    addi    a5, a5, 1
    s32i    a5, a4, 8
    movi    a2, -1
    retw.n
    .size _s3_wifi_tx_pend_push, .-_s3_wifi_tx_pend_push

    .section .text.s3_wifi_flush_pending_tx, "ax", @progbits
    .align 4
    .literal_position
    .globl s3_wifi_flush_pending_tx
    .type s3_wifi_flush_pending_tx, @function
s3_wifi_flush_pending_tx:
    /* Flush 1 queued deferred Wi-Fi TX frame if in Wi-Fi window and TXQ0 is idle. */
    entry   sp, 48
    movi    a4, g_s3_tx_pend_cnt
    l32i    a5, a4, 0
    beqz    a5, .Ls3tf_done
    movi    a6, g_s3_wifi_up
    l32i    a6, a6, 0
    beqz    a6, .Ls3tf_done
    movi    a6, g_s3_rf_asleep
    l32i    a6, a6, 0
    bnez    a6, .Ls3tf_done
    movi    a6, g_s3_wifi_rec_pend
    l32i    a6, a6, 0
    bnez    a6, .Ls3tf_done

    /* Never touch WMAC TXQ0 during BLE Phase 1 */
    movi    a6, g_s3_ble_running
    beqz    a6, .Ls3tf_chk_hw
    l32i    a6, a6, 0
    beqz    a6, .Ls3tf_chk_hw
    movi    a6, g_s3_coex_phase
    beqz    a6, .Ls3tf_chk_ch
    l32i    a6, a6, 0
    bnez    a6, .Ls3tf_done
.Ls3tf_chk_ch:
    movi    a6, g_s3_wifi_ch_pend
    l32i    a7, a6, 0
    beqz    a7, .Ls3tf_chk_hw
    movi    a7, g_s3_wifi_ch
    l32i    a10, a7, 0
    call8   hal_wifi_set_channel
    l32i    a7, a6, 0
    bnez    a7, .Ls3tf_done                 /* don't send on the previous channel */

.Ls3tf_chk_hw:
    movi    a8, (S3_WMAC_BASE + S3_WMAC_TXQ0_PLCP0)
    memw
    l32i    a6, a8, 0
    movi    a9, 0xC0000000
    bany    a6, a9, .Ls3tf_done

    /* Peek first. Commit the dequeue only after TXQ0 has actually been armed. */
    movi    a6, g_s3_tx_pend_tail
    l32i    a7, a6, 0
    movi    a8, S3_TX_PEND_CNT
    bgeu    a7, a8, .Ls3tf_done
    movi    a8, S3_TX_PEND_STRIDE
    mull    a8, a7, a8
    movi    a10, g_s3_tx_pend_buf
    add     a10, a10, a8
    movi    a8, g_s3_tx_pend_len
    slli    a9, a7, 2
    add     a8, a8, a9
    l32i    a8, a8, 0
    bbsi    a8, 30, .Ls3tf_finish          /* ordinary pair, TXQ0 idle */
    bltz    a8, .Ls3tf_done                 /* awaiting short handback */
    bbci    a8, 22, 3f
    S3_PART_OFFSET a9, a8, a10, a11
    add     a10, a10, a9
3:  s32i    a8, sp, 0
    extui   a11, a8, 0, 11                  /* a11 = len */
    bltui   a11, 5, .Ls3tf_done
    movi    a9, 1556
    bltu    a9, a11, .Ls3tf_done
    extui   a12, a8, 16, 5                  /* a12 = per-frame saved tx_rate */
    movi    a13, 1
    call8   _s3_wifi_tx_hw_now
    bnez    a10, .Ls3tf_done
    l32i    a8, sp, 0
    extui   a9, a8, 21, 2
    beqz    a9, .Ls3tf_pop
    /* Longer grant or BLE disconnected. Keep the pair ordered
     * until a later idle poll has checked this part's completion. */
    movi    a9, 0xC0000000
    or      a8, a8, a9
    movi    a9, g_s3_tx_pend_len
    addx4   a9, a7, a9
    s32i    a8, a9, 0
    retw.n
.Ls3tf_finish:
    movi    a10, 0
    call8   s3_wifi_short_done
    retw.n
.Ls3tf_pop:
    S3_QUEUE_ADVANCE a7, a8, a9
    s32i    a7, a6, 0
    addi    a5, a5, -1
    s32i    a5, a4, 0
.Ls3tf_done:
    retw.n
    .size s3_wifi_flush_pending_tx, .-s3_wifi_flush_pending_tx

/* ============================================================================
 * i32 hal_wifi_tx_raw(const u8 *frame, u32 len)
 * ============================================================================ */
    .section .text.hal_wifi_tx_raw, "ax", @progbits
    .align 4
    .literal_position
    .globl hal_wifi_tx_raw
    .type hal_wifi_tx_raw, @function
hal_wifi_tx_raw:
    entry   sp, 32
    movi    a4, g_s3_wifi_up; l32i a4, a4, 0
    beqz    a4, .Ls3t_err
    movi    a4, g_s3_rf_asleep; l32i a4, a4, 0
    bnez    a4, .Ls3t_err
    bltui   a3, 5, .Ls3t_err                /* DUR and addr1 are read in _s3_wifi_tx_hw_now */
    movi    a4, 1556; bltu a4, a3, .Ls3t_err

    /* RF-3: When BLE is running, NEVER arm TXQ0 during Phase 1 or stall!
     * Defer non-blockingly into the S3_TX_PEND_CNT-slot queue flushed at Phase 0 start. */
    movi    a4, g_s3_ble_running
    beqz    a4, .Ls3t_wifi_only
    l32i    a4, a4, 0
    beqz    a4, .Ls3t_wifi_only

    movi    a4, g_s3_coex_phase
    beqz    a4, .Ls3t_p0
    l32i    a4, a4, 0
    bnez    a4, .Ls3t_defer

.Ls3t_p0:
    /* Run deferred recovery before transmitting in Phase 0 */
    movi    a4, g_s3_wifi_rec_pend
    l32i    a5, a4, 0
    beqz    a5, 0f
    movi    a5, 0
    s32i    a5, a4, 0
    call8   hal_wifi_recover
0:  /* In Phase 0: apply any pending channel switch & drain FIFO before direct TX */
    movi    a4, g_s3_wifi_ch_pend
    l32i    a5, a4, 0
    beqz    a5, 1f
    movi    a5, g_s3_wifi_ch
    l32i    a10, a5, 0
    call8   hal_wifi_set_channel
    l32i    a5, a4, 0
    bnez    a5, .Ls3t_defer
1:  movi    a4, g_s3_tx_pend_cnt
    l32i    a5, a4, 0
    beqz    a5, 2f
    call8   s3_wifi_flush_pending_tx
    movi    a4, g_s3_tx_pend_cnt
    l32i    a5, a4, 0
    bnez    a5, .Ls3t_defer                 /* preserve strict FIFO order */
2:  movi    a8, (S3_WMAC_BASE + S3_WMAC_TXQ0_PLCP0)
    memw
    l32i    a6, a8, 0
    movi    a9, 0xC0000000
    bany    a6, a9, .Ls3t_defer             /* TXQ0 busy -> non-blocking defer */
    mov     a10, a2
    mov     a11, a3
    movi    a12, g_s3_tx_rate
    l32i    a12, a12, 0
    movi    a13, 0
    call8   _s3_wifi_tx_hw_now
    bnez    a10, .Ls3t_defer
    movi    a2, 0
    retw.n

.Ls3t_defer:
    mov     a10, a2
    mov     a11, a3
    movi    a12, 0
    call8   _s3_wifi_tx_pend_push
    mov     a2, a10
    retw.n

.Ls3t_wifi_only:
    /* A disconnect may leave a partially transmitted pair. Do not
     * transmit a later sequence or PN ahead of the deferred FIFO. */
    movi    a4, g_s3_tx_pend_cnt
    l32i    a4, a4, 0
    bnez    a4, .Ls3t_defer
    /* Wait briefly for any previous TXQ0 frame to finish before touching g_s3_tx_buf
     * (1M DSSS with HW retries takes ~15-20ms; 600k spins prevents spurious recover mid-TX) */
    movi    a8, (S3_WMAC_BASE + S3_WMAC_TXQ0_PLCP0)
    movi    a9, 0xC0000000
    movi    a5, 600000
.Ls3t_wait:
    l32i    a6, a8, 0
    bnone   a6, a9, .Ls3t_idle_ok
    addi    a5, a5, -1
    bnez    a5, .Ls3t_wait
    /* Persistent TXQ0 stall -> recover WMAC after 2 consecutive busy timeouts */
    movi    a4, g_s3_tx_stall
    l32i    a5, a4, 0
    addi    a5, a5, 1
    s32i    a5, a4, 0
    bltui   a5, 2, .Ls3t_err
    movi    a5, 0
    s32i    a5, a4, 0
    call8   hal_wifi_recover
    j       .Ls3t_send_now
.Ls3t_idle_ok:
    movi    a4, g_s3_tx_stall
    movi    a5, 0
    s32i    a5, a4, 0

.Ls3t_send_now:
    mov     a10, a2
    mov     a11, a3
    movi    a12, g_s3_tx_rate
    l32i    a12, a12, 0
    movi    a13, 0
    call8   _s3_wifi_tx_hw_now
    movi    a2, 0
    retw.n
.Ls3t_err:
    movi    a2, -1
    retw.n
    .size hal_wifi_tx_raw, .-hal_wifi_tx_raw

/* ============================================================================
 * i32 hal_wifi_tx_wait_ack(u32 timeout_us)
 *   Polls TXQ0 (0x60033D08[31:30]) until idle (in 10 us steps up to timeout_us)
 *   and checks completion, collision, timeout and the PMD result.
 *   Returns 1 on confirmed ACK (or QEMU sim / wifi down), 0 on NACK/timeout/busy/BLE.
 * ============================================================================ */
    .section .text.hal_wifi_tx_wait_ack, "ax", @progbits
    .align 4
    .literal_position
    .globl hal_wifi_tx_wait_ack
    .type hal_wifi_tx_wait_ack, @function
hal_wifi_tx_wait_ack:
    /* a2 = timeout_us */
    entry   sp, 32
    /* Return 1 under QEMU sim so tests/emulator never hang */
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Ls3ta_ok
1:  movi    a4, g_s3_wifi_up; l32i a4, a4, 0
    beqz    a4, .Ls3ta_ok
    movi    a4, g_s3_rf_asleep; l32i a4, a4, 0
    bnez    a4, .Ls3ta_fail
    /* When BLE is active or TXQ0 has deferred frames, return 0 so PS won't sleep */
    movi    a4, g_s3_ble_running
    beqz    a4, 2f
    l32i    a4, a4, 0
    bnez    a4, .Ls3ta_fail
2:  movi    a4, g_s3_tx_pend_cnt; l32i a4, a4, 0
    bnez    a4, .Ls3ta_fail

    movi    a4, (S3_WMAC_BASE + S3_WMAC_TXQ0_PLCP0)
    movi    a6, 0xC0000000
.Ls3ta_lp:
    memw
    l32i    a5, a4, 0
    bnone   a5, a6, .Ls3ta_chk
    beqz    a2, .Ls3ta_fail
    movi    a7, 10
    bgeu    a2, a7, 3f
    mov     a7, a2
3:  sub     a2, a2, a7
    mov     a10, a7
    movi    a8, ROM_S3_ETS_DELAY_US
    callx8  a8
    j       .Ls3ta_lp

.Ls3ta_chk:
    call8   s3_wifi_tx_ok
    mov     a2, a10
    retw.n
.Ls3ta_ok:
    movi    a2, 1
    retw.n
.Ls3ta_fail:
    movi    a2, 0
    retw.n
    .size hal_wifi_tx_wait_ack, .-hal_wifi_tx_wait_ack

/* Pulse only SYSTEM_WIFIMAC_RST (ESP32-S3 SYSCON bit 2); leave BTBB,
 * BTMAC, shared RF/PHY and LoRa alone. The regular Wi-Fi init follows. */
    .section .text.hal_s3_wifi_reset_wmac, "ax", @progbits
    .align 4
    .literal_position
    .globl hal_s3_wifi_reset_wmac
    .type hal_s3_wifi_reset_wmac, @function
hal_s3_wifi_reset_wmac:
    entry   sp, 32
    movi    a4, S3_APB_CTRL
    l32i    a5, a4, S3_APB_WIFI_RST_EN
    movi    a6, 4
    or      a7, a5, a6
    s32i    a7, a4, S3_APB_WIFI_RST_EN
    memw
    movi    a10, 2
    movi    a8, ROM_S3_ETS_DELAY_US
    callx8  a8
    movi    a4, S3_APB_CTRL
    l32i    a5, a4, S3_APB_WIFI_RST_EN
    movi    a6, -5
    and     a5, a5, a6
    s32i    a5, a4, S3_APB_WIFI_RST_EN
    memw
    retw.n
    .size hal_s3_wifi_reset_wmac, .-hal_s3_wifi_reset_wmac

/* ============================================================================
 * void s3_wifi_quiesce_rf(void)
 *   Cleanly quiesces active Wi-Fi WMAC TXQ0, RX, and AGC before BLE RFPLL
 *   calibration sweeps the shared 2.4 GHz synthesizer. Safe no-op when Wi-Fi
 *   is down or in Modem-Sleep. Sets g_s3_wifi_ch_pend = 1 so the first TDM
 *   Phase 0 window automatically retunes and restores WMAC RX & AGC.
 * ============================================================================ */
    .section .text.s3_wifi_quiesce_rf, "ax", @progbits
    .align 4
    .literal_position
    .globl s3_wifi_quiesce_rf
    .type s3_wifi_quiesce_rf, @function
s3_wifi_quiesce_rf:
    entry   sp, 16
    movi    a4, g_s3_wifi_up; l32i a4, a4, 0
    beqz    a4, .Ls3q_done
    movi    a4, g_s3_rf_asleep; l32i a4, a4, 0
    bnez    a4, .Ls3q_done
    /* Wait briefly (~1-2 ms) for any in-flight TXQ0 frame, then disarm if still busy */
    movi    a4, (S3_WMAC_BASE + S3_WMAC_TXQ0_PLCP0)
    movi    a5, 0xC0000000
    movi    a6, 80000
1:  l32i    a7, a4, 0
    bnone   a7, a5, 2f
    addi    a6, a6, -1
    bnez    a6, 1b
    movi    a5, 0x3FFFFFFF
    and     a7, a7, a5
    s32i    a7, a4, 0
2:  /* Disable WMAC RX and Wi-Fi AGC so RFPLL sweep sees zero Wi-Fi contention */
    movi    a3, S3_WMAC_BASE
    l32i    a4, a3, S3_WMAC_RX_CTRL
    movi    a5, 0x7FFFFFFF
    and     a4, a4, a5
    s32i    a4, a3, S3_WMAC_RX_CTRL
    movi    a4, 0x6001C080
    l32i    a5, a4, 0
    movi    a6, 1
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw
    /* Mark RX quiesced & channel pending so Phase 0 restores Wi-Fi cleanly */
    movi    a5, 1
    movi    a4, g_s3_wifi_rx_quiesced; s32i a5, a4, 0
    movi    a4, g_s3_wifi_ch_pend;     s32i a5, a4, 0
.Ls3q_done:
    retw.n
    .size s3_wifi_quiesce_rf, .-s3_wifi_quiesce_rf

/* ============================================================================
 * void hal_wifi_recover(void)
 *   - BLE OFF: aborts TXQ0, quiesces WMAC, resets WIFIBB|FE|WIFIMAC (0x0007)
 *     via full hal_s3_phy_bringup(), re-inits WMAC + BSSID + channel (~2-3ms).
 *     Guaranteed to unstick frozen 0x6001C050 / wedged PBUS/FE/BB!
 *   - BLE ON: WMAC-only reset (BIT(2)) + WMAC re-init + Phase-0 FE_TXRX_RESET
 *     / PBUS workmode / 0x6001C02C[23] gain latch + channel (leaves BLE intact).
 * ============================================================================ */
    .section .text.hal_wifi_recover, "ax", @progbits
    .align 4
    .literal_position
    .globl hal_wifi_recover
    .type hal_wifi_recover, @function
hal_wifi_recover:
    entry   sp, 32
    movi    a4, g_s3_wifi_up; l32i a4, a4, 0
    beqz    a4, .Ls3rec_done
    movi    a4, g_s3_rf_asleep; l32i a4, a4, 0
    bnez    a4, .Ls3rec_done
    /* P0-COEX-2: Never touch WMAC/FE/coex/RX_CTRL mid-Phase 1 while BLE owns RF!
     * Defer recovery cleanly until TDM returns to Phase 0. */
    movi    a4, g_s3_ble_running
    beqz    a4, .Ls3rec_go
    l32i    a4, a4, 0
    beqz    a4, .Ls3rec_go
    movi    a4, g_s3_coex_phase
    beqz    a4, .Ls3rec_go
    l32i    a4, a4, 0
    beqz    a4, .Ls3rec_go
    movi    a4, g_s3_wifi_rec_pend
    movi    a5, 1
    s32i    a5, a4, 0
    retw.n
.Ls3rec_go:
    /* Drop stale pending TX queue & stall counter before resetting */
    movi    a5, 0
    movi    a4, g_s3_tx_pend_head;     s32i a5, a4, 0
    movi    a4, g_s3_tx_pend_tail;     s32i a5, a4, 0
    movi    a4, g_s3_tx_pend_cnt;      s32i a5, a4, 0
    movi    a4, g_s3_wifi_rx_quiesced; s32i a5, a4, 0
    movi    a4, g_s3_wifi_rec_pend;    s32i a5, a4, 0
    movi    a4, g_s3_tx_stall;         s32i a5, a4, 0

    call8   _s3_txq0_abort

    movi    a4, g_s3_ble_running
    beqz    a4, .Ls3rec_full
    l32i    a4, a4, 0
    bnez    a4, .Ls3rec_ble

.Ls3rec_full:
    /* BLE OFF -> full BB+FE+PBUS+WMAC cold recovery */
    call8   _s3_mac_quiesce
    movi    a4, g_s3_phy_up; movi a5, 0; s32i a5, a4, 0
    call8   hal_s3_phy_bringup
    movi    a10, g_s3_mac
    call8   _s3_wifi_wmac_init
    j       .Ls3rec_tail

.Ls3rec_ble:
    /* BLE ON -> WMAC-only reset + Phase-0 FE/PBUS safe recovery */
    call8   hal_s3_wifi_reset_wmac
    movi    a10, g_s3_mac
    call8   _s3_wifi_wmac_init
    movi    a4, g_s3_coex_phase
    beqz    a4, .Ls3rec_p0
    l32i    a4, a4, 0
    bnez    a4, .Ls3rec_tail
.Ls3rec_p0:
    movi    a8, ROM_S3_FE_TXRX_RESET; callx8 a8
    movi    a4, 0x60006104; l32i a5, a4, 0; movi a6, -2; and a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6000610C; l32i a5, a4, 0; movi a6, 0x08000000; or a5, a5, a6; s32i a5, a4, 0
    memw
    movi    a10, 1; movi a8, ROM_S3_ETS_DELAY_US; callx8 a8
    movi    a4, 0x6001C02C
    movi    a5, 0x36C052ED; s32i a5, a4, 0; memw
    movi    a10, 5; movi a8, ROM_S3_ETS_DELAY_US; callx8 a8
    movi    a5, 0x364052ED; s32i a5, a4, 0; memw

.Ls3rec_tail:
    movi    a4, g_s3_bssid_set; l32i a4, a4, 0
    beqz    a4, 1f
    movi    a10, g_s3_bssid
    call8   hal_wifi_set_bssid
1:  movi    a4, g_s3_wifi_ch; l32i a10, a4, 0
    bnez    a10, 2f
    movi    a10, 1
2:  call8   hal_wifi_set_channel
.Ls3rec_done:
    retw.n
    .size hal_wifi_recover, .-hal_wifi_recover

/* ============================================================================
 * _s3_wifi_i2c_rf_cfg(void)
 *   Shared helper called by hal_wifi_init and hal_wifi_rf_wake to configure
 *   I2C_MST0_MASK and all analog RF/RFPLL/SDM/ULP/BBTOP + bias_reg_set(1)
 *   registers after powering up RTC_CNTL_ANA_CONF RF rails.
 * ============================================================================ */
    .section .text._s3_wifi_i2c_rf_cfg, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_wifi_i2c_rf_cfg, @function
_s3_wifi_i2c_rf_cfg:
    entry   sp, 32
    /* Set I2C_MST0_MASK (0x6000E048 bits 16:4 = 0x1FE00, from ram_get_i2c_hostid) */
    movi    a4, 0x6000E048
    l32i    a5, a4, 0; movi a6, 0xFFFE000F; and a5, a5, a6
    movi    a6, 0x0001FE00; or a5, a5, a6; s32i a5, a4, 0; memw

    movi    a4, g_s3_phy_funs
    l32i    a7, a4, 0
    l32i    a6, a7, 0x190                   /* rom_chip_i2c_writeReg */
    /* Block 107 (I2C_RFRX: LNA + Mixer + PA bias, hostid=1) */
    movi    a10, 107; movi a11, 1; movi a12, 1;  movi a13, 27;   callx8 a6
    movi    a10, 107; movi a11, 1; movi a12, 2;  movi a13, 95;   callx8 a6
    movi    a10, 107; movi a11, 1; movi a12, 3;  movi a13, 8;    callx8 a6
    movi    a10, 107; movi a11, 1; movi a12, 4;  movi a13, 164;  callx8 a6
    movi    a10, 107; movi a11, 1; movi a12, 5;  movi a13, 10;   callx8 a6
    movi    a10, 107; movi a11, 1; movi a12, 6;  movi a13, 8;    callx8 a6
    movi    a10, 107; movi a11, 1; movi a12, 7;  movi a13, 95;   callx8 a6
    movi    a10, 107; movi a11, 1; movi a12, 8;  movi a13, 10;   callx8 a6
    movi    a10, 107; movi a11, 1; movi a12, 10; movi a13, 116;  callx8 a6
    movi    a10, 107; movi a11, 1; movi a12, 11; movi a13, 5;    callx8 a6
    /* RFPLL (98), SDM (99), ULP (100), BBTOP (103) */
    movi    a10, 98;  movi a11, 1; movi a12, 3;  movi a13, 127;  callx8 a6
    movi    a10, 98;  movi a11, 1; movi a12, 8;  movi a13, 0;    callx8 a6
    movi    a10, 98;  movi a11, 1; movi a12, 10; movi a13, 0xF0; callx8 a6
    movi    a10, 98;  movi a11, 1; movi a12, 9;  movi a13, 2;    callx8 a6
    movi    a10, 98;  movi a11, 1; movi a12, 4;  movi a13, 63;   callx8 a6
    movi    a10, 98;  movi a11, 1; movi a12, 0;  movi a13, 0xA8; callx8 a6
    movi    a10, 99;  movi a11, 1; movi a12, 1;  movi a13, 0xF3; callx8 a6
    movi    a10, 100; movi a11, 1; movi a12, 8;  movi a13, 0x94; callx8 a6
    movi    a10, 100; movi a11, 1; movi a12, 4;  movi a13, 68;   callx8 a6
    movi    a10, 103; movi a11, 1; movi a12, 2;  movi a13, 38;   callx8 a6
    /* bias_reg_set(1): power up analog RF bias via block 106 (hostid=0) */
    movi    a10, 106; movi a11, 0; movi a12, 0;  movi a13, 252;  callx8 a6
    movi    a10, 106; movi a11, 0; movi a12, 1;  movi a13, 124;  callx8 a6
    /* phy_i2c_init2: analog RX/TX filter & LNA bias via block 103 + RFPLL VCO */
    movi    a10, 103; movi a11, 1; movi a12, 36; movi a13, 72;   callx8 a6
    movi    a10, 103; movi a11, 1; movi a12, 40; movi a13, 72;   callx8 a6
    movi    a10, 103; movi a11, 1; movi a12, 37; movi a13, 8;    callx8 a6
    movi    a10, 103; movi a11, 1; movi a12, 41; movi a13, 8;    callx8 a6
    movi    a10, 103; movi a11, 1; movi a12, 44; movi a13, 136;  callx8 a6
    movi    a10, 103; movi a11, 1; movi a12, 48; movi a13, 136;  callx8 a6
    movi    a10, 103; movi a11, 1; movi a12, 45; movi a13, 136;  callx8 a6
    movi    a10, 103; movi a11, 1; movi a12, 49; movi a13, 136;  callx8 a6
    movi    a10, 103; movi a11, 1; movi a12, 52; movi a13, 17;   callx8 a6
    movi    a10, 103; movi a11, 1; movi a12, 53; movi a13, 17;   callx8 a6
    movi    a10, 103; movi a11, 1; movi a12, 54; movi a13, 0;    callx8 a6
    movi    a10, 103; movi a11, 1; movi a12, 55; movi a13, 0;    callx8 a6
    movi    a10, 103; movi a11, 1; movi a12, 56; movi a13, 255;  callx8 a6
    l32i    a5, a7, 0x198                   /* rom_chip_i2c_writeReg_Mask */
    movi    a10, 103; movi a11, 1; movi a12, 2;  movi a13, 3; movi a14, 2; movi a15, 1; callx8 a5
    movi    a10, 98;  movi a11, 1; movi a12, 0;  movi a13, 168;  callx8 a6
    movi    a10, 98;  movi a11, 1; movi a12, 11; movi a13, 72;   callx8 a6
    movi    a10, 98;  movi a11, 1; movi a12, 2;  movi a13, 136;  callx8 a6
    retw.n
    .size _s3_wifi_i2c_rf_cfg, .-_s3_wifi_i2c_rf_cfg

/* ============================================================================
 * void hal_wifi_rf_sleep(void) / void hal_wifi_rf_wake(u32 ch)
 *   ESP32-S3 Modem-Sleep matching Espressif wifi_rf_phy_disable/enable +
 *   ram_phy_close_rf/ram_phy_wakeup_init + rom_phy_xpd_rf + hal_mac_deinit/init.
 *   Preserves WMAC DMA, SAR_I2C_PU (TSENS/ADC), and USB 48 MHz BBPLL.
 * ============================================================================ */
    .section .text.hal_wifi_rf_sleep, "ax", @progbits
    .align 4
    .literal_position
    .globl hal_wifi_rf_sleep
    .type hal_wifi_rf_sleep, @function
hal_wifi_rf_sleep:
    /* Register map: a7 = g_s3_phy_funs (preserved across call8/callx8) */
    entry   sp, 32
    movi    a4, g_s3_wifi_up; l32i a4, a4, 0
    beqz    a4, .Ls3slp_done
    movi    a4, g_s3_rf_asleep; l32i a4, a4, 0
    bnez    a4, .Ls3slp_done
    movi    a4, g_s3_ble_running
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Ls3slp_done
1:
    /* 1. Wait briefly for any in-flight TXQ0 frame; if still busy, disarm via _s3_txq0_abort! */
    movi    a4, (S3_WMAC_BASE + S3_WMAC_TXQ0_PLCP0)
    movi    a6, 0xC0000000
    movi    a5, 200000
.Ls3slp_txw:
    memw
    l32i    a8, a4, 0
    bnone   a8, a6, .Ls3slp_txok
    addi    a5, a5, -1
    bnez    a5, .Ls3slp_txw
    call8   _s3_txq0_abort
.Ls3slp_txok:
    /* 2. Quiesce WMAC (hal_mac_deinit: 0x60033CA0 |= 0x00FF1000, wait TX/RX FSM idle) & RX off */
    call8   _s3_mac_quiesce
    movi    a4, S3_WMAC_BASE
    l32i    a5, a4, S3_WMAC_RX_CTRL
    movi    a6, 0x7FFFFFFF
    and     a5, a5, a6
    s32i    a5, a4, S3_WMAC_RX_CTRL
    memw

    /* 3. Disable Wi-Fi AGC & force FE TX/RX off (0x800->1us->0xA00->1us) */
    movi    a4, 0x6001C01C; l32i a5, a4, 0; movi a6, 0xFF00FFFF; and a5, a5, a6
    movi    a6, 0x007F0000; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6001C034; l32i a5, a4, 0; movi a6, 0x80; or a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6001C080; l32i a5, a4, 0; movi a6, 1; or a5, a5, a6; s32i a5, a4, 0
    memw
    movi    a10, 1
    call8   _s3_force_txrx_off

    /* 4. rom_phy_xpd_rf: disconnect PHY route, force PBUS OFF cleanly, power down RF & XPD */
    movi    a4, 0x6002600C
    l32i    a5, a4, 0; movi a6, -4; and a5, a5, a6; s32i a5, a4, 0; memw
    movi    a4, g_s3_phy_funs
    l32i    a7, a4, 0
    beqz    a7, .Ls3slp_nopb
    l32i    a8, a7, 0x1B0; beqz a8, 2f; callx8 a8           /* rom_pbus_debugmode */
2:  l32i    a8, a7, 0x1A8; beqz a8, 3f                      /* rom_pbus_force_test(1,1,0) */
    movi    a10, 1; movi a11, 1; movi a12, 0; callx8 a8
3:  l32i    a8, a7, 0x1B4; beqz a8, .Ls3slp_nopb; callx8 a8 /* rom_pbus_workmode */
.Ls3slp_nopb:
    movi    a4, 0x60008034                  /* RTC_CNTL_ANA_CONF: keep SAR_I2C_PU(22) & POR(19) */
    l32i    a5, a4, 0; movi a6, 0x27FFFFFF; and a5, a5, a6; s32i a5, a4, 0; memw
    movi    a4, 0x600061C0                  /* FE/RF XPD power-down = 0x5555 */
    l32i    a5, a4, 0; movi a6, 0xFFFF0000; and a5, a5, a6
    movi    a6, 0x5555; or a5, a5, a6; s32i a5, a4, 0; memw

    /* 5. ram_phy_close_rf tail: bias_reg_set(0), BBTOP clk off (103[2]=6), g_phyFuns[0x240](1),
     *    ram_phy_dis_hw_set_freq (0x6000E0C4 |= 1<<25, delay 2us) */
    movi    a6, ROM_S3_I2C_WRITE_REG
    beqz    a7, .Ls3slp_i2c
    l32i    a8, a7, 0x190
    beqz    a8, .Ls3slp_i2c
    mov     a6, a8
.Ls3slp_i2c:
    movi    a10, 106; movi a11, 0; movi a12, 0; movi a13, 119; callx8 a6
    movi    a10, 106; movi a11, 0; movi a12, 1; movi a13, 119; callx8 a6
    movi    a10, 103; movi a11, 1; movi a12, 2; movi a13, 6;   callx8 a6
    beqz    a7, .Ls3slp_n240
    l32i    a8, a7, 0x240
    beqz    a8, .Ls3slp_n240
    movi    a10, 1
    callx8  a8
.Ls3slp_n240:
    movi    a4, 0x6000E0C4
    l32i    a5, a4, 0; movi a6, 0x02000000; or a5, a5, a6; s32i a5, a4, 0; memw
    movi    a10, 2; movi a8, ROM_S3_ETS_DELAY_US; callx8 a8

    /* 6. Gate common Wi-Fi/PHY clocks (0x0078078F); DO NOT clear 0x60033D14 bit 1! */
    movi    a4, S3_APB_CTRL
    l32i    a5, a4, S3_APB_WIFI_CLK_EN
    movi    a6, ~0x0078078F
    and     a5, a5, a6
    s32i    a5, a4, S3_APB_WIFI_CLK_EN
    memw
    movi    a4, g_s3_rf_asleep; movi a5, 1; s32i a5, a4, 0
    /* Drop CPU/APB to 40 MHz XTAL while Wi-Fi sleeps (keeps USB BBPLL alive) */
    movi    a8, hal_cpu_set_xtal40
    beqz    a8, .Ls3slp_done
    callx8  a8
.Ls3slp_done:
    retw.n
    .size hal_wifi_rf_sleep, .-hal_wifi_rf_sleep

    .section .text.hal_wifi_rf_wake, "ax", @progbits
    .align 4
    .literal_position
    .globl hal_wifi_rf_wake
    .type hal_wifi_rf_wake, @function
hal_wifi_rf_wake:
    /* Register map: a2 = channel (1..13), a7 = g_s3_phy_funs (preserved across calls) */
    entry   sp, 32
    movi    a4, g_s3_wifi_up; l32i a4, a4, 0
    beqz    a4, .Ls3wk_done
    /* While BLE HW auto-hopping is active, RF rails stay awake; never re-bang I2C! */
    movi    a4, g_s3_ble_running
    beqz    a4, .Ls3wk_full
    l32i    a4, a4, 0
    beqz    a4, .Ls3wk_full
    movi    a4, g_s3_rf_asleep; l32i a4, a4, 0
    bnez    a4, .Ls3wk_full
    movi    a3, S3_WMAC_BASE
    l32i    a4, a3, S3_WMAC_RX_CTRL
    movi    a5, 0x80000001
    or      a4, a4, a5
    s32i    a4, a3, S3_WMAC_RX_CTRL
    memw
    retw.n
.Ls3wk_full:
    /* 1. Raise CPU/APB back to 80 MHz PLL & re-enable Wi-Fi/PHY clocks */
    movi    a8, hal_cpu_set_pll80
    beqz    a8, 1f
    callx8  a8
1:  movi    a4, S3_APB_CTRL
    l32i    a5, a4, S3_APB_WIFI_CLK_EN
    movi    a6, 0x00FB9FCF
    or      a5, a5, a6
    s32i    a5, a4, S3_APB_WIFI_CLK_EN
    memw

    /* 2. Power up RTC_CNTL_ANA_CONF RF rails + BB_I2C_FORCE_PU + 20us settle */
    movi    a4, 0x60008034
    l32i    a5, a4, 0
    movi    a6, 0xFFFBFFFF                  /* clear I2C_RESET_POR_FORCE_PD(18) */
    and     a5, a5, a6
    movi    a6, 0xF8080000                  /* set PLL/CKGEN/RFRX/TXRF + POR_PU */
    or      a5, a5, a6
    s32i    a5, a4, 0
    movi    a4, 0x60008000                  /* RTC_CNTL_OPTIONS0 |= BB_I2C_FORCE_PU */
    l32i    a5, a4, 0; movi a6, 0x80; or a5, a5, a6; s32i a5, a4, 0
    memw
    movi    a10, 20; movi a8, ROM_S3_ETS_DELAY_US; callx8 a8

    /* 3. Reset any stuck I2C master, open I2C XPD, pulse phy_freq_module_resetn (0x6000E130[17]) */
    call8   _s3_i2c_master_reset
    movi    a10, 1; movi a8, ROM_S3_OPEN_I2C_XPD; callx8 a8
    movi    a4, 0x6000E130
    l32i    a5, a4, 0; movi a6, 0xFFFDFFFF; and a5, a5, a6; s32i a5, a4, 0; memw
    l32i    a5, a4, 0; movi a6, 0x00020000; or  a5, a5, a6; s32i a5, a4, 0; memw

    /* 4. Hold 0x60006110[9:8] = 0x200 during wakeup (ram_phy_wakeup_init), restore BBPLL 102[9..10] */
    movi    a4, 0x60006110
    l32i    a5, a4, 0; movi a6, 0xFFFFFCFF; and a5, a5, a6
    movi    a6, 0x0200; or a5, a5, a6; s32i a5, a4, 0; memw
    movi    a4, g_s3_phy_funs
    l32i    a7, a4, 0
    beqz    a7, .Ls3wk_nbbpll
    l32i    a6, a7, 0x198                   /* rom_chip_i2c_writeReg_Mask */
    beqz    a6, .Ls3wk_nbbpll
    movi    a10, 102; movi a11, 0; movi a12, 9;  movi a13, 3; movi a14, 2; movi a15, 3; callx8 a6
    movi    a10, 102; movi a11, 0; movi a12, 9;  movi a13, 5; movi a14, 4; movi a15, 2; callx8 a6
    movi    a10, 102; movi a11, 0; movi a12, 10; movi a13, 1; movi a14, 0; movi a15, 1; callx8 a6
.Ls3wk_nbbpll:
    /* 5. Restore analog I2C blocks, RF/RFPLL/BBTOP + bias_reg_set(1), FE/I2C timing & XPD ON */
    movi    a8, ROM_S3_PHY_I2C_INIT1; callx8 a8
    call8   _s3_wifi_i2c_rf_cfg
    call8   _s3_fe_i2c_reg_renew
    movi    a4, 0x600061C0
    l32i    a5, a4, 0; movi a6, 0xFFFF0000; and a5, a5, a6; s32i a5, a4, 0; memw
    movi    a10, 50; movi a8, ROM_S3_ETS_DELAY_US; callx8 a8

    /* 6. Restore PBUS state machine, FE/BB TXRX reset, PBUS workmode, RX gain latch & PHY route */
    call8   s3_set_pbus_mem
    movi    a8, ROM_S3_MAC_ENABLE_BB; callx8 a8
    movi    a8, ROM_S3_FE_TXRX_RESET; callx8 a8
    movi    a8, ROM_S3_PBUS_WORKMODE; callx8 a8
    /* Release 0x60006110[9:8] before RX-gain-latch pulse (matches ram_phy_wakeup_init) */
    movi    a4, 0x60006110
    l32i    a5, a4, 0; movi a6, 0xFFFFFCFF; and a5, a5, a6; s32i a5, a4, 0
    /* ram_pbus_force_mode(0) + 0x6001C02C bit 23 RX-gain-latch pulse */
    movi    a4, 0x60006104; l32i a5, a4, 0; movi a6, -2; and a5, a5, a6; s32i a5, a4, 0
    movi    a4, 0x6000610C; l32i a5, a4, 0; movi a6, 0x08000000; or a5, a5, a6; s32i a5, a4, 0
    memw
    movi    a10, 1; movi a8, ROM_S3_ETS_DELAY_US; callx8 a8
    movi    a4, 0x6001C02C
    movi    a5, 0x36C052ED; s32i a5, a4, 0; memw
    movi    a10, 5; movi a8, ROM_S3_ETS_DELAY_US; callx8 a8
    movi    a5, 0x364052ED; s32i a5, a4, 0; memw
    beqz    a7, .Ls3wk_n240
    l32i    a8, a7, 0x240
    beqz    a8, .Ls3wk_n240
    movi    a10, 0
    callx8  a8
.Ls3wk_n240:
    /* Route PHY to Wi-Fi when BLE is not active (phy_wifi_enable_set(1)) */
    movi    a4, g_s3_ble_running
    beqz    a4, 2f
    l32i    a4, a4, 0
    bnez    a4, 3f
2:  movi    a4, 0x6002600C
    l32i    a5, a4, 0; movi a6, 2; or a5, a5, a6; s32i a5, a4, 0; memw
3:
    /* Ensure WMAC clock domain awake (0x60033D14 |= 2, bounded wait bit 0) */
    movi    a4, 0x60033D14
    l32i    a5, a4, 0; movi a6, 2; or a5, a5, a6; s32i a5, a4, 0; memw
    movi    a6, 50000
.Ls3wk_w:
    l32i    a5, a4, 0
    bbsi    a5, 0, .Ls3wk_ch
    addi    a6, a6, -1
    bnez    a6, .Ls3wk_w
.Ls3wk_ch:
    movi    a4, g_s3_rf_asleep; movi a5, 0; s32i a5, a4, 0
    /* Re-lock RFPLL, clear 0x60006110 force_off, re-enable AGC & resume WMAC */
    mov     a10, a2
    call8   hal_wifi_set_channel
    call8   _s3_mac_resume
    /* Re-enable WMAC RX */
    movi    a4, S3_WMAC_BASE
    l32i    a5, a4, S3_WMAC_RX_CTRL
    movi    a6, 0x80000001
    or      a5, a5, a6
    s32i    a5, a4, S3_WMAC_RX_CTRL
    memw
.Ls3wk_done:
    retw.n
    .size hal_wifi_rf_wake, .-hal_wifi_rf_wake

/* ============================================================================
 * void hal_wifi_deinit(void)
 * ============================================================================ */
    .section .text.hal_wifi_deinit, "ax", @progbits
    .align 4
    .literal_position
    .globl hal_wifi_deinit
    .type hal_wifi_deinit, @function
hal_wifi_deinit:
    entry   sp, 32
    movi    a5, 0
    movi    a4, g_s3_short_hint
    beqz    a4, 9f
    s16i    a5, a4, 0
9:  movi    a4, g_s3_wifi_ch_pend;     s32i a5, a4, 0
    movi    a4, g_s3_tx_pend_head;     s32i a5, a4, 0
    movi    a4, g_s3_tx_pend_tail;     s32i a5, a4, 0
    movi    a4, g_s3_tx_pend_cnt;      s32i a5, a4, 0
    movi    a4, g_s3_wifi_rx_quiesced; s32i a5, a4, 0
    movi    a4, g_s3_wifi_rec_pend;    s32i a5, a4, 0
    movi    a4, g_s3_tx_stall;         s32i a5, a4, 0
    movi    a4, g_s3_bssid_set;        s32i a5, a4, 0
    movi    a4, g_s3_bssid;            s32i a5, a4, 0; s32i a5, a4, 4
    movi    a4, g_s3_wifi_up; l32i a4, a4, 0
    beqz    a4, .Ls3de_done
    /* Only power down shared RF front-end if native BLE is NOT running! */
    movi    a4, g_s3_ble_running
    beqz    a4, .Ls3de_nobt
    l32i    a4, a4, 0
    bnez    a4, .Ls3de_bt
.Ls3de_nobt:
    /* If already in Modem-Sleep, WMAC/PHY clocks & RF rails are already off; skip MMIO! */
    movi    a4, g_s3_rf_asleep; l32i a4, a4, 0
    bnez    a4, .Ls3de_clr
    /* Ensure APB Wi-Fi/PHY clocks are enabled before touching WMAC registers */
    movi    a3, S3_APB_CTRL
    l32i    a4, a3, S3_APB_WIFI_CLK_EN
    movi    a5, 0x00FB9FCF
    or      a4, a4, a5
    s32i    a4, a3, S3_APB_WIFI_CLK_EN
    memw
    /* Clear BSSID0, mask/clear WMAC INT, zero WMAC coex PTI, then run clean hal_wifi_rf_sleep ONCE */
    movi    a3, S3_WMAC_BASE
    movi    a5, 0
    s32i    a5, a3, S3_WMAC_BSSID0_LO
    s32i    a5, a3, S3_WMAC_BSSID0_HI
    movi    a4, 0x60033C34; s32i a5, a4, 0
    movi    a4, 0x60033C40; movi a6, -1; s32i a6, a4, 0
    movi    a4, 0x600332AC; l32i a6, a4, 0; movi a7, 0xFFFFFF00; and a6, a6, a7; s32i a6, a4, 0
    movi    a4, 0x60035094; l32i a6, a4, 0; movi a7, 0xFFFFF0FF; and a6, a6, a7; s32i a6, a4, 0
    memw
    call8   hal_wifi_rf_sleep
.Ls3de_clr:
    movi    a4, 0
    movi    a3, g_s3_rf_asleep; s32i a4, a3, 0
    movi    a3, g_s3_phy_up;    s32i a4, a3, 0
    movi    a3, g_s3_wifi_up;   s32i a4, a3, 0
    retw.n
.Ls3de_bt:
    /* BLE is running -> WMAC clocks are active; disarm TXQ0, quiesce WMAC, clear BSSID/INT/PTI,
     * and immediately restore pristine Phase 1 (BLE-only) hardware + g_s3_coex_phase = 1!
     * Leaving g_s3_coex_phase = 0 while BLE is unmuted causes an immediate hal_wifi_init()
     * (e.g. wifi sta / wrt_hard_reinit) to smash coex/RFPLL on top of an active BLE link! */
    call8   _s3_txq0_abort
    call8   _s3_mac_quiesce
    movi    a3, S3_WMAC_BASE
    l32i    a4, a3, S3_WMAC_RX_CTRL
    movi    a5, 0x7FFFFFFF
    and     a4, a4, a5
    s32i    a4, a3, S3_WMAC_RX_CTRL
    movi    a5, 0
    s32i    a5, a3, S3_WMAC_BSSID0_LO
    s32i    a5, a3, S3_WMAC_BSSID0_HI
    movi    a4, 0x60033C34; s32i a5, a4, 0
    movi    a4, 0x60033C40; movi a6, -1; s32i a6, a4, 0
    movi    a4, 0x600332AC; l32i a6, a4, 0; movi a7, 0xFFFFFF00; and a6, a6, a7; s32i a6, a4, 0
    /* Atomically switch coex/PHY back to Phase 1 (BLE-only) under BLE IRQ mask */
    rsil    a2, 3                           /* a2 survives the call */
    movi    a8, s3_coex_route_bt
    beqz    a8, .Ls3de_clear
    callx8  a8
.Ls3de_clear:
    movi    a4, 0
    movi    a3, g_s3_rf_asleep; s32i a4, a3, 0
    movi    a3, g_s3_wifi_up;   s32i a4, a3, 0
    movi    a3, g_s3_coex_phase
    beqz    a3, 1f
    movi    a4, 1
    s32i    a4, a3, 0
1:  extui   a8, a2, 0, 4
    rsr     a6, ps
    movi    a7, ~0xF
    and     a6, a6, a7
    or      a6, a6, a8
    wsr     a6, ps
    rsync
.Ls3de_done:
    retw.n
    .size hal_wifi_deinit, .-hal_wifi_deinit

    .section .text.hal_wifi_diag, "ax", @progbits
    .align 4
    .literal_position
    .globl hal_wifi_diag
    .type hal_wifi_diag, @function
hal_wifi_diag:
    /* a2 = u32 out[6]: [0]=0x60033CA8(RX_END_ST), [1]=0x60033C3C(INT_ST),
     * [2]=0x60033090(RX_LAST), [3]=reg98[7] (0 if BLE running), [4]=0x6001C08C, [5]=0x6001C050 */
    entry   sp, 32
    /* RF-5: Never touch unclocked WMAC/BB MMIO or I2C when PHY is down or in Modem-Sleep */
    movi    a3, g_s3_phy_up
    l32i    a4, a3, 0
    beqz    a4, .Ls3dg_zero
    movi    a3, g_s3_rf_asleep
    l32i    a4, a3, 0
    beqz    a4, 1f
.Ls3dg_zero:
    movi    a4, 0
    s32i    a4, a2, 0
    s32i    a4, a2, 4
    s32i    a4, a2, 8
    s32i    a4, a2, 12
    s32i    a4, a2, 16
    s32i    a4, a2, 20
    retw.n
1:  movi    a3, 0x60033CA8; l32i a4, a3, 0; s32i a4, a2, 0
    movi    a3, 0x60033C3C; l32i a4, a3, 0; s32i a4, a2, 4
    movi    a3, 0x60033C40; movi a4, -1;    s32i a4, a3, 0
    movi    a3, 0x60033090; l32i a4, a3, 0; s32i a4, a2, 8
    /* RF-5: Skip raw I2C host-1 read while BLE HW auto-hop owns I2C host 1 */
    movi    a10, 0
    movi    a3, g_s3_ble_running
    beqz    a3, 2f
    l32i    a4, a3, 0
    bnez    a4, 3f
2:  movi    a10, 98; movi a11, 1; movi a12, 7; movi a8, 0x40005D48; callx8 a8
3:  s32i    a10, a2, 12
    movi    a3, 0x6001C08C; l32i a4, a3, 0; s32i a4, a2, 16
    movi    a3, 0x6001C050; l32i a4, a3, 0; s32i a4, a2, 20
    retw.n
    .size hal_wifi_diag, .-hal_wifi_diag

    .section .text.hal_wifi_set_tx_rate, "ax", @progbits
    .align 4
    .literal_position
    .globl hal_wifi_set_tx_rate
    .type hal_wifi_set_tx_rate, @function
hal_wifi_set_tx_rate:
    /* a2 = wifi_phy_rate_t (0x00=1M_L, 0x0B=6M OFDM) */
    entry   sp, 16
    extui   a2, a2, 0, 5
    movi    a3, g_s3_tx_rate
    s32i    a2, a3, 0
    retw.n
    .size hal_wifi_set_tx_rate, .-hal_wifi_set_tx_rate

    .section .text.hal_wifi_last_rssi, "ax", @progbits
    .align 4
    .literal_position
    .globl hal_wifi_last_rssi
    .type hal_wifi_last_rssi, @function
hal_wifi_last_rssi:
    /* Returns signed dBm RSSI of last received 802.11 frame */
    entry   sp, 16
    movi    a3, g_s3_last_rssi
    l32i    a2, a3, 0
    retw.n
    .size hal_wifi_last_rssi, .-hal_wifi_last_rssi
