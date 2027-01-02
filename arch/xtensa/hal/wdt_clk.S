/* ============================================================================
 * MeshCore Pure Xtensa LX7 Assembly — ESP32-S3 Watchdogs, SYSTIMER & Reboot
 * Registers (ESP32-S3 TRM):
 *   RTC_CNTL  = 0x60008000 (OPTIONS0 +0x00, WDTCONFIG0 +0x98, WDTFEED +0xAC,
 *                           WDTWPROTECT +0xB0, SWD_CONF +0xB4, SWD_WPROT +0xB8,
 *                           PAD_HOLD +0xD8, BROWN_OUT +0xE8)
 *   RTC_IO    = 0x60008400 (PAD0..21 +0x84..+0xD8, EXT_WAKEUP0 +0xDC)
 *   TIMG0 WDT = 0x6001F048 (WDTWPROTECT 0x6001F064)
 *   TIMG1 WDT = 0x60020048 (WDTWPROTECT 0x60020064)
 *   SYSTIMER  = 0x60023000 (CONF +0x00, UNIT0_OP +0x04, VAL_HI +0x40, VAL_LO +0x44)
 * Windowed ABI, dc232b + ESP32-S3 compatible (no quou/remu).
 * ============================================================================ */

.equ RTC_CNTL_BASE,             0x60008000
.equ RTC_WDT_UNLOCK,            0x50D83AA1
.equ RTC_SWD_UNLOCK,            0x8F1D312A

.equ TIMG0_BASE,                0x6001F000
.equ TIMG1_BASE,                0x60020000
.equ TIMG_WDTCONFIG0_OFF,       0x48
.equ TIMG_WDTCONFIG1_OFF,       0x4C
.equ TIMG_WDTCONFIG2_OFF,       0x50
.equ TIMG_WDTFEED_OFF,          0x60
.equ TIMG_WDTWPROTECT_OFF,      0x64

.equ SYSTIMER_BASE,             0x60023000
.equ SYSTIMER_CONF_OFF,         0x00
.equ SYSTIMER_UNIT0_OP_OFF,     0x04
.equ SYSTIMER_TARGET0_HI_OFF,   0x1C
.equ SYSTIMER_TARGET0_LO_OFF,   0x20
.equ SYSTIMER_TARGET0_CONF_OFF, 0x34
.equ SYSTIMER_UNIT0_HI_OFF,     0x40
.equ SYSTIMER_UNIT0_LO_OFF,     0x44
.equ SYSTIMER_COMP0_LOAD_OFF,   0x50
.equ SYSTIMER_INT_ENA_OFF,      0x64
.equ SYSTIMER_INT_CLR_OFF,      0x6C

.equ SYSTEM_BASE_CLK,           0x600C0000
.equ SYSTEM_CPU_PER_CONF_OFF,   0x10
.equ SYSTEM_PERIP_CLK_EN0_OFF,  0x18
.equ SYSTEM_PERIP_CLK_EN1_OFF,  0x1C
.equ SYSTEM_SYSCLK_CONF_OFF,    0x60
.equ RTC_CNTL_SLP_TIMER0_OFF,   0x04
.equ RTC_CNTL_SLP_TIMER1_OFF,   0x08
.equ RTC_CNTL_TIME_UPDATE_OFF,  0x0C
.equ RTC_CNTL_TIME_LOW0_OFF,    0x10
.equ RTC_CNTL_TIME_HIGH0_OFF,   0x14
.equ RTC_CNTL_ANA_CONF_OFF,     0x34
.equ RTC_CNTL_STORE0_OFF,       0x50
.equ RTC_CNTL_CLK_CONF_OFF,     0x74
.equ RTC_CNTL_SDIO_CONF_OFF,    0x7C
.equ RTC_CNTL_BIAS_CONF_OFF,    0x80
.equ RTC_CNTL_REG_OFF,          0x84
.equ RTC_CNTL_PWC_OFF,          0x88
.equ RTC_CNTL_DIG_PWC_OFF,      0x90
.equ RTC_CNTL_DIG_ISO_OFF,      0x94
.equ RTC_CNTL_PAD_HOLD_OFF,     0xD8
.equ RTC_CNTL_BROWN_OUT_OFF,    0xE8
.equ RTC_CNTL_WAKEUP_CAUSE_OFF, 0x130
.equ RTC_CNTL_DATE_OFF,         0x1FC
.equ SENS_SAR_BASE_CLK,         0x60008800
.equ RTC_IO_PAD_BASE_CLK,       0x60008484
.equ RTC_IO_EXT_WAKEUP0_REG,    0x600084DC
.equ LOW_BATT_RTC_MAGIC,        0x4C424154
.equ ROM_I2C_WRITE_MASK_CLK,    0x40005D6C
.equ I2C_BOD_BLOCK,             0x61
.equ I2C_BOD_HOSTID,            1
.equ I2C_BOD_THRESH_REG,        5
.equ I2C_BOD_THRESH_LVL7,       7           /* ~2.44 V (ESP-IDF LVL7 default) */
.equ I2C_DIG_REG_BLOCK,         0x6D
.equ I2C_DIG_REG_HOSTID,        1
.equ I2C_DIG_REG_RTC_SLP_REG,   5           /* EXT_RTC_DREG_SLEEP [4:0] */
.equ I2C_DIG_REG_DIG_SLP_REG,   7           /* EXT_DIG_DREG_SLEEP [4:0] */
.equ RTC_CNTL_DBIAS_1V10_VAL,   23          /* ESP-IDF RTC_CNTL_DBIAS_1V10 */
/* RTC_CNTL_BROWN_OUT_REG: RST_SEL(27)=1(chip) | RST_ENA(26)=1 | RST_WAIT[25:16]=0x3FF |
 * PD_RF_ENA(15)=1 | CLOSE_FLASH_ENA(14)=1 | INT_WAIT[13:4]=2, ANA_RST_EN(28)=0. */
.equ RTC_BOD_CFG_BASE,          0x0FFFC020
.equ RTC_BOD_CNT_CLR_BIT,       0x20000000  /* bit 29 */
.equ RTC_BOD_ENA_BIT,           0x40000000  /* bit 30 */
.equ EXTMEM_BASE_CLK,           0x600C4000
.equ SYSCON_CLKGATE_FORCE_ON,   0x600260A8
.equ SPI0_CLK_GATE_REG,         0x600030E8
.equ SPI1_CLK_GATE_REG,         0x600020E8
.equ ROM_ETS_GET_CPU_FREQ,      0x40001A40
.equ ROM_ETS_UPDATE_CPU_FREQ,   0x40001A4C
.equ GPIO_BASE_CLK,             0x60004000
.equ GPIO_IN_OFF_CLK,           0x3C
.equ GPIO_IN1_OFF_CLK,          0x40
.equ GPIO_STATUS_W1TC_OFF,      0x4C
.equ GPIO_STATUS1_W1TC_OFF,     0x58
.equ GPIO_PIN0_OFF_CLK,         0x74
.equ INTR_CORE0_GPIO_PRO_MAP,   0x600C2040
.equ INTR_CORE0_UART0_MAP,      0x600C206C  /* source 27 = UART0_INTR */
.equ INTR_CORE0_SYSTIMER_T0_MAP,0x600C20E4  /* source 57 = SYSTIMER_TARGET0_INT */
.equ INTR_CORE0_USB_DEVICE_MAP, 0x600C2180  /* source 96 = USB_DEVICE_INTR */

.equ UART0_BASE_CLK,            0x60000000
.equ UART0_INT_ENA_OFF,         0x0C
.equ UART0_INT_CLR_OFF,         0x10
.equ UART0_STATUS_OFF,          0x1C
.equ UART0_CONF1_OFF,           0x20

.equ USB_JTAG_BASE_CLK,         0x60038000
.equ USB_JTAG_EP1_CONF_CLK,     0x04
.equ USB_JTAG_INT_RAW_OFF,      0x08
.equ USB_JTAG_INT_ENA_OFF,      0x10
.equ USB_JTAG_INT_CLR_OFF,      0x14
.equ USB_JTAG_WAKE_CONN_MASK,   ((1 << 9) | (1 << 2))
.equ USB_JTAG_WAKE_PLUG_MASK,   ((1 << 9) | (1 << 2) | (1 << 1))
.equ USB_JTAG_PLUG_EV_MASK,     ((1 << 9) | (1 << 1))

#include "meshcore_consts.inc"
#include "board_desc_consts.inc"
#include "s3_irq_consts.inc"

    .weak g_esp_sim_flash_ptr
    .weak g_s3_ble_running
    .weak mc_wifi_rt_is_awake
    .weak g_board_desc
    .weak g_ps_state
    .weak g_fem_kind
    .weak g_batt_v3_pol_flip
    .weak hal_usb_on_bus_reset
    .weak hal_gpio_set_output
    .weak hal_gpio_set_input

    .bss
    .align 4
g_s3_pre_idle_mhz: .space 4
    .global g_s3_base_mhz
g_s3_base_mhz:     .space 4
    .global g_s3_boost_depth
g_s3_boost_depth:  .space 4
    .global g_s3_boost_count
g_s3_boost_count:  .space 4
g_s3_boost_hw_snap:.space 4
g_s3_wdt_armed:    .space 4

    .text

/* ----------------------------------------------------------------------------
 * void hal_wdt_disable(void)
 *   Disables RTC WDT, Super WDT, TIMG0 WDT, TIMG1 WDT and starts SYSTIMER0.
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_wdt_disable
    .type hal_wdt_disable, @function
hal_wdt_disable:
    entry   sp, 16

    /* 1. Disable RTC WDT (0x60008098 / 0x600080AC, protect 0x600080B0) */
    movi    a4, RTC_CNTL_BASE
    movi    a5, RTC_WDT_UNLOCK
    movi    a6, 0
    s32i    a5, a4, 0xB0            /* unlock RTC WDT */
    memw
    s32i    a6, a4, 0x98            /* WDTCONFIG0 = 0 */
    s32i    a6, a4, 0xAC            /* WDTFEED = 0 */
    memw
    s32i    a6, a4, 0xB0            /* relock RTC WDT */

    /* Disable Super WDT (SWD_CONF +0xB4, SWD_WPROTECT +0xB8) */
    movi    a5, RTC_SWD_UNLOCK
    s32i    a5, a4, 0xB8
    memw
    movi    a5, 0xC0000000          /* SWD_DISABLE | SWD_AUTO_FEED_EN */
    s32i    a5, a4, 0xB4
    memw
    s32i    a6, a4, 0xB8

    /* Clear armed flag before disabling TIMG0 WDT */
    movi    a4, g_s3_wdt_armed
    s32i    a6, a4, 0

    /* 2. Disable TIMG0 WDT (0x6001F048) */
    movi    a4, TIMG0_BASE
    movi    a5, RTC_WDT_UNLOCK
    s32i    a5, a4, TIMG_WDTWPROTECT_OFF
    memw
    s32i    a6, a4, TIMG_WDTCONFIG0_OFF
    memw
    s32i    a6, a4, TIMG_WDTWPROTECT_OFF

    /* 3. Disable TIMG1 WDT (0x60020048) */
    movi    a4, TIMG1_BASE
    s32i    a5, a4, TIMG_WDTWPROTECT_OFF
    memw
    s32i    a6, a4, TIMG_WDTCONFIG0_OFF
    memw
    s32i    a6, a4, TIMG_WDTWPROTECT_OFF

    /* 4. Enable SYSTIMER UNIT0 (16 MHz monotonic counter), clear UNIT0_CORE0_STALL_EN */
    movi    a4, SYSTIMER_BASE
    l32i    a5, a4, SYSTIMER_CONF_OFF
    movi    a7, ~(1 << 28)          /* never stall UNIT0 when Core0 halts */
    and     a5, a5, a7
    movi    a7, 0xC0000000          /* CLK_EN | TIMER_UNIT0_WORK_EN */
    or      a5, a5, a7
    s32i    a5, a4, SYSTIMER_CONF_OFF
    memw

    retw.n
    .size hal_wdt_disable, .-hal_wdt_disable

/* ----------------------------------------------------------------------------
 * void _s3_wdt_sync_apb(u32 apb_mhz = a2)
 *   Recomputes TIMG0 MWDT prescaler = apb_mhz * 500 (5000@10M, 20000@40M,
 *   40000@80M) whenever g_s3_wdt_armed != 0 so 1 MWDT tick is ALWAYS 0.5 ms
 *   (2 kHz) and stage0 = 40000 ticks is ALWAYS 20.0 s at every CPU/APB freq.
 * ---------------------------------------------------------------------------- */
    .align 4
    .type _s3_wdt_sync_apb, @function
_s3_wdt_sync_apb:
    entry   sp, 16
    movi    a4, g_s3_wdt_armed
    l32i    a4, a4, 0
    beqz    a4, .Lwsa_done
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Lwsa_done
1:  bnez    a2, 2f
    movi    a2, 80
2:  movi    a6, 80
    bgeu    a6, a2, 3f
    mov     a2, a6
3:  movi    a6, 500
    mull    a6, a2, a6              /* prescaler = apb_mhz * 500 -> 2 kHz */
    slli    a6, a6, 16              /* TIMG_WDT_CLK_PRESCALE[31:16] */
    movi    a4, TIMG0_BASE
    movi    a5, RTC_WDT_UNLOCK
    s32i    a5, a4, TIMG_WDTWPROTECT_OFF
    memw
    s32i    a6, a4, TIMG_WDTCONFIG1_OFF
    movi    a6, 1
    s32i    a6, a4, TIMG_WDTFEED_OFF
    memw
    movi    a6, 0
    s32i    a6, a4, TIMG_WDTWPROTECT_OFF
    memw
.Lwsa_done:
    retw.n
    .size _s3_wdt_sync_apb, .-_s3_wdt_sync_apb

/* ----------------------------------------------------------------------------
 * void hal_wdt_arm_20s(void) / void hal_wdt_feed(void)
 *   Arms TIMG0 WDT for an APB-independent 20.0s system-reset safety net
 *   (prescaler = apb_mhz * 500 -> 2 kHz, stage0 = 40000 ticks = 20.0 s) so any
 *   boot/HAL hang resets and triggers OTA rollback at every CPU frequency!
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_wdt_arm_20s
    .type hal_wdt_arm_20s, @function
hal_wdt_arm_20s:
    entry   sp, 32
    movi    a4, g_s3_wdt_armed
    movi    a5, 1
    s32i    a5, a4, 0
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Lwa_done
1:  call8   hal_cpu_freq_mhz        /* a10 = current CPU MHz (10/40/80/160/240) */
    bnez    a10, 2f
    movi    a10, 80
2:  movi    a6, 80
    bgeu    a6, a10, 3f             /* PLL 80/160/240 MHz all have APB = 80 MHz */
    mov     a10, a6
3:  movi    a6, 500
    mull    a6, a10, a6             /* prescaler = apb_mhz * 500 -> 2 kHz */
    slli    a6, a6, 16
    movi    a4, TIMG0_BASE
    movi    a5, RTC_WDT_UNLOCK
    s32i    a5, a4, TIMG_WDTWPROTECT_OFF
    memw
    s32i    a6, a4, TIMG_WDTCONFIG1_OFF
    movi    a6, 40000               /* 20.0 seconds at 2 kHz */
    s32i    a6, a4, TIMG_WDTCONFIG2_OFF
    movi    a6, 0xE003B000          /* EN | STG0=sys_reset | PRO/APP reset */
    s32i    a6, a4, TIMG_WDTCONFIG0_OFF
    movi    a6, 1
    s32i    a6, a4, TIMG_WDTFEED_OFF
    memw
    movi    a6, 0
    s32i    a6, a4, TIMG_WDTWPROTECT_OFF
.Lwa_done:
    retw.n
    .size hal_wdt_arm_20s, .-hal_wdt_arm_20s

    .align 4
    .global hal_wdt_feed
    .type hal_wdt_feed, @function
hal_wdt_feed:
    entry   sp, 16
    movi    a4, TIMG0_BASE
    movi    a5, RTC_WDT_UNLOCK
    s32i    a5, a4, TIMG_WDTWPROTECT_OFF
    movi    a6, 1
    s32i    a6, a4, TIMG_WDTFEED_OFF
    movi    a6, 0
    s32i    a6, a4, TIMG_WDTWPROTECT_OFF
    memw
    retw.n
    .size hal_wdt_feed, .-hal_wdt_feed


/* ----------------------------------------------------------------------------
 * u32 hal_millis(void)
 *   Reads ESP32-S3 SYSTIMER UNIT0 (16 MHz -> divide by 16000) -> ms in a2.
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_millis
    .type hal_millis, @function
hal_millis:
    entry   sp, 32

    movi    a4, SYSTIMER_BASE
    movi    a8, 0x40000000          /* TIMER_UNIT0_UPDATE (bit 30) */
    s32i    a8, a4, SYSTIMER_UNIT0_OP_OFF
    memw

    /* Wait for TIMER_UNIT0_VALUE_VALID (bit 29) */
    movi    a9, 1000
.Lms_wait:
    l32i    a8, a4, SYSTIMER_UNIT0_OP_OFF
    bbsi    a8, 29, .Lms_read
    addi    a9, a9, -1
    bnez    a9, .Lms_wait

.Lms_read:
    l32i    a10, a4, SYSTIMER_UNIT0_HI_OFF   /* hi (20 bits) */
    l32i    a11, a4, SYSTIMER_UNIT0_LO_OFF   /* lo (32 bits) */
    call8   xt_systimer_millis               /* exact 16 MHz to 1 kHz */
    mov     a2, a10
    retw.n
    .size hal_millis, .-hal_millis


/* ----------------------------------------------------------------------------
 * void hal_delay_ms(u32 ms)
 *   a2 = milliseconds to busy-wait via hal_millis().
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_delay_ms
    .type hal_delay_ms, @function
hal_delay_ms:
    entry   sp, 32
    beqz    a2, .Ldly_done
    call8   hal_millis
    mov     a4, a10                 /* start_ms */
.Ldly_loop:
    call8   hal_millis
    sub     a8, a10, a4
    bgeu    a2, a8, .Ldly_loop      /* wait strictly > ms so ms=1 is at least 1.0 ms */
.Ldly_done:
    retw.n
    .size hal_delay_ms, .-hal_delay_ms


/* ----------------------------------------------------------------------------
 * void hal_reboot(void)
 *   Triggers ESP32-S3 full software system reset via RTC_CNTL_OPTIONS0_REG.
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_reboot
    .type hal_reboot, @function
hal_reboot:
    entry   sp, 16
    movi    a4, RTC_CNTL_BASE
    l32i    a5, a4, 0
    movi    a6, 0x80000000          /* SW_SYS_RST (bit 31) */
    or      a5, a5, a6
    s32i    a5, a4, 0
    memw
.Lreb_spin:
    j       .Lreb_spin
    .size hal_reboot, .-hal_reboot


/* ----------------------------------------------------------------------------
 * Internal ESP32-S3 hardware clock-switch helpers (caller holds PS.INTLEVEL>=3
 * and has already bypassed QEMU simulation).
 *   - LDO slaves (RTC_CNTL_DATE_REG[18:13]): 7=3 slaves (40M), 3=4 slaves (80M),
 *     1=5 slaves (160M). Raise slaves BEFORE raising clock; lower AFTER.
 *   - SYSTEM_CPU_PER_CONF_REG (0x600C0010): modify CPUPERIOD_SEL[1:0] ONLY;
 *     preserve PLL_FREQ_SEL[2] (480 MHz BBPLL -> USB 48 MHz) and
 *     CPU_WAIT_MODE_FORCE_ON[3] (=0 so `waiti 0` gates CPU clock; wake via SYSTIMER COMP0).
 *   - Syncs TIMG0 MWDT prescaler via _s3_wdt_sync_apb() on every APB change.
 *   - No I2C_DIG_REG bias change is required up to 160 MHz (ESP-IDF rtc_clk.c).
 * ---------------------------------------------------------------------------- */
    .align 4
    .type _s3_hw_set_xtal40, @function
_s3_hw_set_xtal40:
    entry   sp, 32
    /* 1. Switch SOC_CLK_SEL[11:10] = 0 (XTAL) & PRE_DIV_CNT[9:0] = 0 (40 MHz) */
    movi    a4, SYSTEM_BASE_CLK
    l32i    a5, a4, SYSTEM_SYSCLK_CONF_OFF
    movi    a6, ~0x0FFF
    and     a5, a5, a6
    s32i    a5, a4, SYSTEM_SYSCLK_CONF_OFF
    memw

    /* 2. Reset CPUPERIOD_SEL[1:0] = 0, preserving PLL_FREQ_SEL[2] & WAIT_MODE_FORCE_ON[3] */
    l32i    a5, a4, SYSTEM_CPU_PER_CONF_OFF
    movi    a6, ~0x03
    and     a5, a5, a6
    s32i    a5, a4, SYSTEM_CPU_PER_CONF_OFF
    memw

    /* 3. Reduce LDO slaves to 3 (SLAVE_PD[18:13] = 7) AFTER lowering clock */
    movi    a4, RTC_CNTL_BASE
    l32i    a5, a4, RTC_CNTL_DATE_OFF
    movi    a6, ~0x0007E000
    and     a5, a5, a6
    movi    a6, (7 << 13)
    or      a5, a5, a6
    s32i    a5, a4, RTC_CNTL_DATE_OFF
    memw

    movi    a10, 40
    movi    a8, ROM_ETS_UPDATE_CPU_FREQ
    callx8  a8
    movi    a10, 40
    call8   _s3_wdt_sync_apb
    retw.n
    .size _s3_hw_set_xtal40, .-_s3_hw_set_xtal40

    .align 4
    .type _s3_hw_set_pll80, @function
_s3_hw_set_pll80:
    entry   sp, 32
    /* 1. If < 4 LDO slaves active (SLAVE_PD > 3, e.g. from 40 MHz), raise to 4 BEFORE clock bump */
    movi    a4, RTC_CNTL_BASE
    l32i    a5, a4, RTC_CNTL_DATE_OFF
    extui   a7, a5, 13, 6
    bltui   a7, 4, 1f
    movi    a6, ~0x0007E000
    and     a5, a5, a6
    movi    a6, (3 << 13)
    or      a5, a5, a6
    s32i    a5, a4, RTC_CNTL_DATE_OFF
    memw
1:
    /* 2. Set CPUPERIOD_SEL[1:0] = 0 (80 MHz), preserve PLL_FREQ_SEL[2] & WAIT_MODE_FORCE_ON[3] */
    movi    a4, SYSTEM_BASE_CLK
    l32i    a5, a4, SYSTEM_CPU_PER_CONF_OFF
    movi    a6, ~0x03
    and     a5, a5, a6
    s32i    a5, a4, SYSTEM_CPU_PER_CONF_OFF

    /* 3. Switch SOC_CLK_SEL[11:10] = 1 (PLL) & PRE_DIV_CNT[9:0] = 0 -> 80 MHz */
    l32i    a5, a4, SYSTEM_SYSCLK_CONF_OFF
    movi    a6, ~0x0FFF
    and     a5, a5, a6
    movi    a6, 0x0400
    or      a5, a5, a6
    s32i    a5, a4, SYSTEM_SYSCLK_CONF_OFF
    memw

    /* 4. If > 4 LDO slaves active (SLAVE_PD < 3, coming down from 160 MHz), drop to 4 AFTER clock drop */
    bgeui   a7, 3, 2f
    movi    a4, RTC_CNTL_BASE
    l32i    a5, a4, RTC_CNTL_DATE_OFF
    movi    a6, ~0x0007E000
    and     a5, a5, a6
    movi    a6, (3 << 13)
    or      a5, a5, a6
    s32i    a5, a4, RTC_CNTL_DATE_OFF
    memw
2:
    movi    a10, 80
    movi    a8, ROM_ETS_UPDATE_CPU_FREQ
    callx8  a8
    movi    a10, 80
    call8   _s3_wdt_sync_apb
    retw.n
    .size _s3_hw_set_pll80, .-_s3_hw_set_pll80

    .align 4
    .type _s3_hw_set_pll160, @function
_s3_hw_set_pll160:
    entry   sp, 32
    /* 1. Raise LDO slaves to 5 (SLAVE_PD[18:13] = 1) BEFORE raising clock to 160 MHz */
    movi    a4, RTC_CNTL_BASE
    l32i    a5, a4, RTC_CNTL_DATE_OFF
    movi    a6, ~0x0007E000
    and     a5, a5, a6
    movi    a6, (1 << 13)
    or      a5, a5, a6
    s32i    a5, a4, RTC_CNTL_DATE_OFF
    memw

    /* 2. Set CPUPERIOD_SEL[1:0] = 1 (160 MHz), preserve PLL_FREQ_SEL[2] & WAIT_MODE_FORCE_ON[3] */
    movi    a4, SYSTEM_BASE_CLK
    l32i    a5, a4, SYSTEM_CPU_PER_CONF_OFF
    movi    a6, ~0x03
    and     a5, a5, a6
    movi    a6, 1
    or      a5, a5, a6
    s32i    a5, a4, SYSTEM_CPU_PER_CONF_OFF

    /* 3. Switch SOC_CLK_SEL[11:10] = 1 (PLL) & PRE_DIV_CNT[9:0] = 0 -> 160 MHz */
    l32i    a5, a4, SYSTEM_SYSCLK_CONF_OFF
    movi    a6, ~0x0FFF
    and     a5, a5, a6
    movi    a6, 0x0400
    or      a5, a5, a6
    s32i    a5, a4, SYSTEM_SYSCLK_CONF_OFF
    memw

    /* 4. Update ROM ticks/us for ets_delay_us() and sync APB=80 MHz WDT prescaler */
    movi    a10, 160
    movi    a8, ROM_ETS_UPDATE_CPU_FREQ
    callx8  a8
    movi    a10, 80
    call8   _s3_wdt_sync_apb

    /* 5. Capture live silicon clock register snapshot for hal_cpu_diag() */
    movi    a4, SYSTEM_BASE_CLK
    l32i    a5, a4, SYSTEM_CPU_PER_CONF_OFF
    extui   a5, a5, 0, 8
    l32i    a6, a4, SYSTEM_SYSCLK_CONF_OFF
    extui   a6, a6, 0, 12
    slli    a6, a6, 8
    or      a5, a5, a6
    movi    a4, RTC_CNTL_BASE
    l32i    a6, a4, RTC_CNTL_DATE_OFF
    extui   a6, a6, 13, 6
    slli    a6, a6, 20
    or      a5, a5, a6
    movi    a4, g_s3_boost_hw_snap
    s32i    a5, a4, 0
    retw.n
    .size _s3_hw_set_pll160, .-_s3_hw_set_pll160

/* ----------------------------------------------------------------------------
 * void hal_cpu_set_xtal40(void) / hal_cpu_set_pll80(void) / hal_cpu_set_pll160(void)
 *   Sets the desired base clock (40 MHz XTAL, 80 MHz PLL, or 160 MHz PLL).
 *   If an on-demand 160 MHz boost is currently active (g_s3_boost_depth > 0),
 *   updates g_s3_base_mhz only and defers any drop until hal_cpu_boost_exit().
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_cpu_set_xtal40
    .type hal_cpu_set_xtal40, @function
hal_cpu_set_xtal40:
    entry   sp, 32
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, .Lxt40_hw
    l32i    a4, a4, 0
    beqz    a4, .Lxt40_hw
    movi    a4, g_s3_base_mhz
    movi    a5, 40
    s32i    a5, a4, 0
    retw.n
.Lxt40_hw:
    rsil    a5, 3
    movi    a4, g_s3_base_mhz
    movi    a6, 40
    s32i    a6, a4, 0
    movi    a4, g_s3_boost_depth
    l32i    a6, a4, 0
    bnez    a6, .Lxt40_unmask
    call8   _s3_hw_set_xtal40
.Lxt40_unmask:
    extui   a5, a5, 0, 4
    rsr     a8, ps
    movi    a9, ~0xF
    and     a8, a8, a9
    or      a8, a8, a5
    wsr     a8, ps
    rsync
    retw.n
    .size hal_cpu_set_xtal40, .-hal_cpu_set_xtal40

    .align 4
    .global hal_cpu_set_pll80
    .type hal_cpu_set_pll80, @function
hal_cpu_set_pll80:
    entry   sp, 32
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, .Lpl80_hw
    l32i    a4, a4, 0
    beqz    a4, .Lpl80_hw
    movi    a4, g_s3_base_mhz
    movi    a5, 80
    s32i    a5, a4, 0
    retw.n
.Lpl80_hw:
    rsil    a5, 3
    movi    a4, g_s3_base_mhz
    movi    a6, 80
    s32i    a6, a4, 0
    movi    a4, g_s3_boost_depth
    l32i    a6, a4, 0
    bnez    a6, .Lpl80_unmask
    call8   _s3_hw_set_pll80
.Lpl80_unmask:
    extui   a5, a5, 0, 4
    rsr     a8, ps
    movi    a9, ~0xF
    and     a8, a8, a9
    or      a8, a8, a5
    wsr     a8, ps
    rsync
    retw.n
    .size hal_cpu_set_pll80, .-hal_cpu_set_pll80

    .align 4
    .global hal_cpu_set_pll160
    .type hal_cpu_set_pll160, @function
hal_cpu_set_pll160:
    entry   sp, 32
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, .Lpl160_hw
    l32i    a4, a4, 0
    beqz    a4, .Lpl160_hw
    movi    a4, g_s3_base_mhz
    movi    a5, 160
    s32i    a5, a4, 0
    retw.n
.Lpl160_hw:
    rsil    a5, 3
    movi    a4, g_s3_base_mhz
    movi    a6, 160
    s32i    a6, a4, 0
    movi    a4, g_s3_boost_depth
    l32i    a6, a4, 0
    bnez    a6, .Lpl160_unmask
    call8   _s3_hw_set_pll160
.Lpl160_unmask:
    extui   a5, a5, 0, 4
    rsr     a8, ps
    movi    a9, ~0xF
    and     a8, a8, a9
    or      a8, a8, a5
    wsr     a8, ps
    rsync
    retw.n
    .size hal_cpu_set_pll160, .-hal_cpu_set_pll160

/* ----------------------------------------------------------------------------
 * void hal_cpu_boost_enter(void) / void hal_cpu_boost_exit(void)
 *   Refcounted on-demand ESP32-S3 CPU boost to 160 MHz PLL (APB stays 80 MHz,
 *   BBPLL stays 480 MHz, zero I2C_DIG_REG writes). Restores g_s3_base_mhz
 *   (40 or 80 MHz) when nesting depth returns to 0.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_cpu_boost_enter, "ax", @progbits
    .align 4
    .literal_position
    .global hal_cpu_boost_enter
    .type hal_cpu_boost_enter, @function
hal_cpu_boost_enter:
    entry   sp, 32
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, .Lbe_hw
    l32i    a4, a4, 0
    beqz    a4, .Lbe_hw
    /* QEMU simulation: track refcount & stats without privileged rsil/MMIO */
    movi    a4, g_s3_boost_depth
    l32i    a6, a4, 0
    addi    a7, a6, 1
    s32i    a7, a4, 0
    bnez    a6, .Lbe_done
    movi    a4, g_s3_boost_count
    l32i    a6, a4, 0
    addi    a6, a6, 1
    s32i    a6, a4, 0
    movi    a4, g_s3_base_mhz
    l32i    a6, a4, 0
    bnez    a6, .Lbe_done
    movi    a6, 40
    s32i    a6, a4, 0
    retw.n
.Lbe_hw:
    rsil    a5, 3
    movi    a4, g_s3_boost_depth
    l32i    a6, a4, 0
    addi    a7, a6, 1
    s32i    a7, a4, 0
    bnez    a6, .Lbe_unmask
    movi    a4, g_s3_boost_count
    l32i    a6, a4, 0
    addi    a6, a6, 1
    s32i    a6, a4, 0
    movi    a4, g_s3_base_mhz
    l32i    a6, a4, 0
    bnez    a6, 1f
    movi    a6, 40
    s32i    a6, a4, 0
1:  movi    a7, 160
    beq     a6, a7, .Lbe_unmask     /* already steady at 160 MHz: zero MMIO/LDO switch */
    call8   _s3_hw_set_pll160
.Lbe_unmask:
    extui   a5, a5, 0, 4
    rsr     a8, ps
    movi    a9, ~0xF
    and     a8, a8, a9
    or      a8, a8, a5
    wsr     a8, ps
    rsync
.Lbe_done:
    retw.n
    .size hal_cpu_boost_enter, .-hal_cpu_boost_enter

    .section .text.hal_cpu_boost_exit, "ax", @progbits
    .align 4
    .literal_position
    .global hal_cpu_boost_exit
    .type hal_cpu_boost_exit, @function
hal_cpu_boost_exit:
    entry   sp, 32
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, .Lbx_hw
    l32i    a4, a4, 0
    beqz    a4, .Lbx_hw
    /* QEMU simulation */
    movi    a4, g_s3_boost_depth
    l32i    a6, a4, 0
    beqz    a6, .Lbx_done
    addi    a6, a6, -1
    s32i    a6, a4, 0
    retw.n
.Lbx_hw:
    rsil    a5, 3
    movi    a4, g_s3_boost_depth
    l32i    a6, a4, 0
    beqz    a6, .Lbx_unmask
    addi    a6, a6, -1
    s32i    a6, a4, 0
    bnez    a6, .Lbx_unmask
    movi    a4, g_s3_base_mhz
    l32i    a6, a4, 0
    movi    a7, 160
    beq     a6, a7, .Lbx_unmask     /* base is 160 MHz: stay at 160 MHz with zero MMIO */
    movi    a7, 80
    beq     a6, a7, 1f
    call8   _s3_hw_set_xtal40
    j       .Lbx_unmask
1:  call8   _s3_hw_set_pll80
.Lbx_unmask:
    extui   a5, a5, 0, 4
    rsr     a8, ps
    movi    a9, ~0xF
    and     a8, a8, a9
    or      a8, a8, a5
    wsr     a8, ps
    rsync
.Lbx_done:
    retw.n
    .size hal_cpu_boost_exit, .-hal_cpu_boost_exit

/* ----------------------------------------------------------------------------
 * u32 hal_cpu_freq_mhz(void) / void hal_cpu_diag(u32 out4[4])
 *   Reads actual silicon clock registers on hardware (QEMU returns model state).
 *   hal_cpu_diag: [0]=cur_mhz, [1]=base_mhz|(boost_depth<<16), [2]=boost_cnt,
 *                 [3]=peak_hw_snap ([7:0]=cpu_per, [19:8]=sysclk, [25:20]=slave_pd).
 * ---------------------------------------------------------------------------- */
    .section .text.hal_cpu_freq_mhz, "ax", @progbits
    .align 4
    .literal_position
    .global hal_cpu_freq_mhz
    .type hal_cpu_freq_mhz, @function
hal_cpu_freq_mhz:
    entry   sp, 32
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, .Lfm_hw
    l32i    a4, a4, 0
    beqz    a4, .Lfm_hw
    movi    a4, g_s3_boost_depth
    l32i    a5, a4, 0
    bnez    a5, .Lfm_160
    movi    a4, g_s3_base_mhz
    l32i    a2, a4, 0
    bnez    a2, .Lfm_ret
    movi    a2, 40
.Lfm_ret:
    retw.n
.Lfm_hw:
    movi    a4, SYSTEM_BASE_CLK
    l32i    a5, a4, SYSTEM_SYSCLK_CONF_OFF
    extui   a6, a5, 10, 2           /* SOC_CLK_SEL: 0=XTAL, 1=PLL */
    movi    a7, 1
    bne     a6, a7, .Lfm_xtal
    l32i    a5, a4, SYSTEM_CPU_PER_CONF_OFF
    extui   a6, a5, 0, 2            /* CPUPERIOD_SEL: 0=80, 1=160, 2=240 */
    beqz    a6, .Lfm_80
    beq     a6, a7, .Lfm_160
    movi    a2, 240
    retw.n
.Lfm_160:
    movi    a2, 160
    retw.n
.Lfm_80:
    movi    a2, 80
    retw.n
.Lfm_xtal:
    extui   a6, a5, 0, 10           /* PRE_DIV_CNT */
    beqz    a6, .Lfm_40
    movi    a7, 3
    beq     a6, a7, .Lfm_10
    movi    a10, 0
    movi    a11, 40
    addi    a12, a6, 1
    call8   xt_udiv64_32
    mov     a2, a10
    retw.n
.Lfm_40:
    movi    a2, 40
    retw.n
.Lfm_10:
    movi    a2, 10
    retw.n
    .size hal_cpu_freq_mhz, .-hal_cpu_freq_mhz

    .section .text.hal_cpu_diag, "ax", @progbits
    .align 4
    .literal_position
    .global hal_cpu_diag
    .type hal_cpu_diag, @function
hal_cpu_diag:
    entry   sp, 32
    beqz    a2, .Lcd_ret
    call8   hal_cpu_freq_mhz
    s32i    a10, a2, 0
    movi    a4, g_s3_base_mhz
    l32i    a5, a4, 0
    bnez    a5, 1f
    movi    a5, 40
1:  movi    a4, g_s3_boost_depth
    l32i    a6, a4, 0
    slli    a6, a6, 16
    or      a5, a5, a6
    s32i    a5, a2, 4
    movi    a4, g_s3_boost_count
    l32i    a5, a4, 0
    s32i    a5, a2, 8
    movi    a4, g_s3_boost_hw_snap
    l32i    a5, a4, 0
    s32i    a5, a2, 12
.Lcd_ret:
    retw.n
    .size hal_cpu_diag, .-hal_cpu_diag

    .text


/* ----------------------------------------------------------------------------
 * void hal_cpu_power_init(void)
 *   Configures ESP32-S3 low-power defaults at boot:
 *     1. Clears CPU_WAIT_MODE_FORCE_ON so `waiti 0` gates the Xtensa core clock.
 *     2. Gates unused peripheral clocks in PERIP_CLK_EN0/EN1.
 *     3. Clears bootloader FORCE_ON clock gates (EXTMEM/SPI0/SPI1/SYSCON).
 *     4. Powers down unused Bluetooth digital domain (BT_FORCE_ISO | BT_FORCE_PD).
 *     5. Switches CPU/APB from 160/240 MHz PLL -> 40 MHz XTAL (BBPLL kept on
 *        for USB-Serial/JTAG; Wi-Fi bumps to 80 MHz PLL only while awake).
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_cpu_power_init
    .type hal_cpu_power_init, @function
hal_cpu_power_init:
    entry   sp, 32
    movi    a5, 0
    movi    a4, g_s3_boost_depth;   s32i a5, a4, 0
    movi    a4, g_s3_boost_count;   s32i a5, a4, 0
    movi    a4, g_s3_boost_hw_snap; s32i a5, a4, 0
    movi    a4, g_s3_base_mhz; movi a5, 40; s32i a5, a4, 0
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Lcpup_done
1:
    /* Configure ESP32-S3 digital Brownout Detector (matches ESP-IDF brownout_hal_config):
     * assert BB_I2C_FORCE_PU explicitly before REGI2C write, disable raw ANA_RST_EN(28),
     * set INT_WAIT=2, CLOSE_FLASH_ENA(14), PD_RF_ENA(15), RST_WAIT=0x3FF, RST_ENA(26),
     * RST_SEL(27)=1, pulse CNT_CLR(29), program I2C_BOD LVL7 (~2.44V), then ENA(30)=1. */
    movi    a4, RTC_CNTL_BASE
    l32i    a5, a4, 0
    movi    a6, (1 << 7)            /* RTC_CNTL_BB_I2C_FORCE_PU */
    or      a5, a5, a6
    s32i    a5, a4, 0
    movi    a5, (RTC_BOD_CFG_BASE | RTC_BOD_CNT_CLR_BIT)
    s32i    a5, a4, RTC_CNTL_BROWN_OUT_OFF
    memw
    movi    a5, RTC_BOD_CFG_BASE
    s32i    a5, a4, RTC_CNTL_BROWN_OUT_OFF
    memw
    movi    a10, I2C_BOD_BLOCK
    movi    a11, I2C_BOD_HOSTID
    movi    a12, I2C_BOD_THRESH_REG
    movi    a13, 2                  /* MSB */
    movi    a14, 0                  /* LSB */
    movi    a15, I2C_BOD_THRESH_LVL7
    movi    a8, ROM_I2C_WRITE_MASK_CLK
    callx8  a8
    movi    a4, RTC_CNTL_BASE
    movi    a5, (1 << 9)            /* clear any stale BROWN_OUT_INT_RAW */
    s32i    a5, a4, 0x4C
    movi    a5, (RTC_BOD_CFG_BASE | RTC_BOD_ENA_BIT)
    s32i    a5, a4, RTC_CNTL_BROWN_OUT_OFF
    memw

    movi    a4, SYSTEM_BASE_CLK
    l32i    a5, a4, SYSTEM_CPU_PER_CONF_OFF
    /* Clear CPUPERIOD_SEL[1:0]=0, CPU_WAIT_MODE_FORCE_ON[3]=0 (enables TRUE hardware
     * Xtensa core clock gating on `waiti 0`, waking via 16 MHz SYSTIMER COMP0 IRQ!),
     * and CPU_WAITI_DELAY_NUM[7:4]=0; preserve PLL_FREQ_SEL[2] (480 MHz BBPLL). */
    movi    a6, ~0xFB
    and     a5, a5, a6
    s32i    a5, a4, SYSTEM_CPU_PER_CONF_OFF

    /* Gate unused peripheral clocks in PERIP_CLK_EN0/EN1:
     * EN0 keep: TIMERS(0)|SPI01(1)|UART0(2)|WDG(3)|UART1(5)|SPI2(6)|I2C0(7)|
     *           TIMG0(13)|EFUSE(14)|UART_MEM(24)|SARADC(28)|SYSTIMER(29) = 0x310060EF
     *           (USB_OTG bit 23 cleared — S3 console uses USB_DEVICE on EN1[10]).
     * EN1 keep: USB_DEVICE(10) = 0x00000400 */
    l32i    a5, a4, SYSTEM_PERIP_CLK_EN0_OFF
    movi    a6, 0x310060EF
    and     a5, a5, a6
    s32i    a5, a4, SYSTEM_PERIP_CLK_EN0_OFF
    l32i    a5, a4, SYSTEM_PERIP_CLK_EN1_OFF
    movi    a6, 0x00000400
    and     a5, a5, a6
    s32i    a5, a4, SYSTEM_PERIP_CLK_EN1_OFF

    /* Clear bootloader FORCE_ON clock gates (mirrors ESP-IDF rtc_init) */
    movi    a4, EXTMEM_BASE_CLK
    movi    a6, -2
    l32i    a5, a4, 0x08            /* EXTMEM_DCACHE_TAG_POWER_CTRL_REG */
    and     a5, a5, a6
    s32i    a5, a4, 0x08
    l32i    a5, a4, 0x68            /* EXTMEM_ICACHE_TAG_POWER_CTRL_REG */
    and     a5, a5, a6
    s32i    a5, a4, 0x68
    l32i    a5, a4, 0x12C           /* EXTMEM_CACHE_MMU_POWER_CTRL_REG */
    and     a5, a5, a6
    s32i    a5, a4, 0x12C
    movi    a4, SYSCON_CLKGATE_FORCE_ON
    movi    a5, 0
    s32i    a5, a4, 0
    movi    a4, SPI0_CLK_GATE_REG
    l32i    a5, a4, 0
    and     a5, a5, a6
    s32i    a5, a4, 0
    movi    a4, SPI1_CLK_GATE_REG
    l32i    a5, a4, 0
    and     a5, a5, a6
    s32i    a5, a4, 0

    /* Power down unused Bluetooth digital domain (BT_FORCE_ISO | BT_FORCE_PD) */
    movi    a4, RTC_CNTL_BASE
    l32i    a5, a4, RTC_CNTL_DIG_ISO_OFF
    movi    a6, ~(1 << 23)          /* clear BT_FORCE_NOISO */
    and     a5, a5, a6
    movi    a6, (1 << 22)           /* set BT_FORCE_ISO */
    or      a5, a5, a6
    s32i    a5, a4, RTC_CNTL_DIG_ISO_OFF
    l32i    a5, a4, RTC_CNTL_DIG_PWC_OFF
    movi    a6, ~(1 << 12)          /* clear BT_FORCE_PU */
    and     a5, a5, a6
    movi    a6, (1 << 11)           /* set BT_FORCE_PD */
    or      a5, a5, a6
    s32i    a5, a4, RTC_CNTL_DIG_PWC_OFF
    memw

    /* Drop CPU/APB to 40 MHz XTAL until Wi-Fi activates */
    call8   hal_cpu_set_xtal40

    /* Route GPIO (source 16) and SYSTIMER TARGET0 (source 57) -> PRO CPU level-1
     * S3_WAKE_CPU_IRQ (IRQ 9, EXTERN_LEVEL) for clock-gated waiti 0 wakeup, and ensure
     * SYSTIMER TARGET0 starts disarmed/cleared. */
    movi    a4, SYSTIMER_BASE
    l32i    a5, a4, SYSTIMER_CONF_OFF
    movi    a6, ~(1 << 24)
    and     a5, a5, a6
    s32i    a5, a4, SYSTIMER_CONF_OFF
    movi    a5, 0
    s32i    a5, a4, SYSTIMER_INT_ENA_OFF
    movi    a5, 1
    s32i    a5, a4, SYSTIMER_INT_CLR_OFF
    movi    a4, INTR_CORE0_GPIO_PRO_MAP
    movi    a5, S3_WAKE_CPU_IRQ
    s32i    a5, a4, 0
    movi    a4, INTR_CORE0_SYSTIMER_T0_MAP
    s32i    a5, a4, 0
    memw
.Lcpup_done:
    retw.n
    .size hal_cpu_power_init, .-hal_cpu_power_init


/* ----------------------------------------------------------------------------
 * void _s3_iram_arm_waiti(u32 ticks_16mhz=a2, u32 wake_mask=a3)  [.iram0.text]
 *   Arms 16 MHz XTAL SYSTIMER TARGET0/COMP0 (oneshot on UNIT0, never stops when
 *   CPU core clock gates with CPU_WAIT_MODE_FORCE_ON=0!) and executes `waiti 0`
 *   from IRAM (zero flash ICache dependency). Preserves BLE IRQs 12/13 and
 *   monotonic hal_millis() (UNIT0 untouched).
 *   Caller MUST hold PS.INTLEVEL >= 3; returns with PS.INTLEVEL == 3,
 *   wake_mask cleared in INTENABLE, and SYSTIMER TARGET0 disarmed & cleared.
 * ---------------------------------------------------------------------------- */
    .section .iram0.text, "ax"
    .align 4
    .literal_position
    .type _s3_iram_arm_waiti, @function
_s3_iram_arm_waiti:
    entry   sp, 16
    beqz    a2, .Liaw_ret

    movi    a4, SYSTIMER_BASE
    /* 1. Disarm TARGET0 & clear stale interrupt */
    l32i    a8, a4, SYSTIMER_CONF_OFF
    movi    a9, ~(1 << 24)          /* clear TARGET0_WORK_EN */
    and     a8, a8, a9
    s32i    a8, a4, SYSTIMER_CONF_OFF
    movi    a8, 0
    s32i    a8, a4, SYSTIMER_INT_ENA_OFF
    movi    a8, 1
    s32i    a8, a4, SYSTIMER_INT_CLR_OFF

    /* 2. Snapshot 52-bit SYSTIMER UNIT0 counter */
    movi    a8, 0x40000000          /* TIMER_UNIT0_UPDATE (bit 30) */
    s32i    a8, a4, SYSTIMER_UNIT0_OP_OFF
    memw
    movi    a9, 1000
1:  l32i    a8, a4, SYSTIMER_UNIT0_OP_OFF
    bbsi    a8, 29, 2f              /* TIMER_UNIT0_VALUE_VALID (bit 29) */
    addi    a9, a9, -1
    bnez    a9, 1b
2:  l32i    a6, a4, SYSTIMER_UNIT0_HI_OFF
    l32i    a7, a4, SYSTIMER_UNIT0_LO_OFF

    /* 3. target = (hi:lo) + ticks_16mhz (52-bit modulo) */
    add     a8, a7, a2
    bgeu    a8, a7, 3f
    addi    a6, a6, 1
3:  slli    a6, a6, 12
    srli    a6, a6, 12              /* mask low 20 bits (zero literal load in IRAM) */

    /* 4. Load oneshot TARGET0 comparator on UNIT0 and enable alarm + IRQ */
    movi    a9, 0
    s32i    a9, a4, SYSTIMER_TARGET0_CONF_OFF
    s32i    a6, a4, SYSTIMER_TARGET0_HI_OFF
    s32i    a8, a4, SYSTIMER_TARGET0_LO_OFF
    movi    a9, 1
    s32i    a9, a4, SYSTIMER_COMP0_LOAD_OFF
    memw
    s32i    a9, a4, SYSTIMER_INT_CLR_OFF
    l32i    a8, a4, SYSTIMER_CONF_OFF
    movi    a9, (1 << 24)           /* TARGET0_WORK_EN */
    or      a8, a8, a9
    s32i    a8, a4, SYSTIMER_CONF_OFF
    movi    a9, 1
    s32i    a9, a4, SYSTIMER_INT_ENA_OFF
    memw

    /* 5. Arm wake IRQ(s) in INTENABLE (preserving BLE IRQs 12/13) and gate CPU clock */
    rsr     a8, intenable
    or      a8, a8, a3
    wsr     a8, intenable
    esync
    waiti   0

    /* 6. Woke up: re-mask Level-1 IRQs, disarm wake_mask & SYSTIMER TARGET0 */
    rsil    a8, 3
    rsr     a8, intenable
    movi    a9, -1
    xor     a9, a9, a3
    and     a8, a8, a9
    wsr     a8, intenable
    l32i    a8, a4, SYSTIMER_CONF_OFF
    movi    a9, ~(1 << 24)          /* clear TARGET0_WORK_EN */
    and     a8, a8, a9
    s32i    a8, a4, SYSTIMER_CONF_OFF
    movi    a8, 0
    s32i    a8, a4, SYSTIMER_INT_ENA_OFF
    movi    a8, 1
    s32i    a8, a4, SYSTIMER_INT_CLR_OFF
    memw
    esync
.Liaw_ret:
    retw.n
    .size _s3_iram_arm_waiti, .-_s3_iram_arm_waiti

/* ----------------------------------------------------------------------------
 * void hal_idle_ms(u32 ms)
 *   Gates ESP32-S3 CPU core clock via `waiti 0` (CPU_WAIT_MODE_FORCE_ON=0) for
 *   `ms` milliseconds using 16 MHz XTAL SYSTIMER TARGET0/COMP0 on Level-1 IRQ 9
 *   (S3_WAKE_CPU_IRQ). Independent of CPU frequency (10/40/80/160 MHz), preserves
 *   BLE IRQs 12/13 & hal_millis() UNIT0, and disarms immediately on early wake.
 *   No-op under QEMU simulation.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_idle_ms, "ax", @progbits
    .align 4
    .literal_position
    .global hal_idle_ms
    .type hal_idle_ms, @function
hal_idle_ms:
    entry   sp, 32
    beqz    a2, .Lidle_done
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Lidle_done
1:
    movi    a8, 200000              /* clamp <= 200s so ms * 16000 never overflows u32 */
    bgeu    a8, a2, 2f
    mov     a2, a8
2:
    movi    a8, INTR_CORE0_SYSTIMER_T0_MAP
    movi    a9, S3_WAKE_CPU_IRQ
    s32i    a9, a8, 0
    memw
    movi    a9, 16000
    mull    a10, a2, a9             /* 16 MHz SYSTIMER ticks = ms * 16000 */
    rsil    a5, 3                   /* mask Level-1 IRQs across arm -> waiti 0 */
    movi    a11, (1 << S3_WAKE_CPU_IRQ) /* SYSTIMER TARGET0 on IRQ 9; preserves BLE 12/13 */
    movi    a8, _s3_iram_arm_waiti
    callx8  a8                      /* executes waiti 0 in IRAM & disarms COMP0 on wake */
    /* Restore ONLY original PS.INTLEVEL[3:0] (preserve current OWB/CALLINC/WOE/UM) */
    extui   a5, a5, 0, 4
    rsr     a8, ps
    movi    a9, ~0xF
    and     a8, a8, a9
    or      a8, a8, a5
    wsr     a8, ps
    rsync
.Lidle_done:
    retw.n
    .size hal_idle_ms, .-hal_idle_ms

/* ----------------------------------------------------------------------------
 * void hal_cpu_set_xtal10(void)
 *   Drops CPU/APB to 10 MHz XTAL (40 MHz / 4) for deep idle power saving.
 *   Safety-guarded: ONLY runs when !g_esp_sim_flash_ptr && !g_s3_ble_running
 *   && !mc_wifi_rt_is_awake(). Restore with hal_cpu_set_xtal40() on wake!
 * ---------------------------------------------------------------------------- */
    .section .text.hal_cpu_set_xtal10, "ax", @progbits
    .align 4
    .global hal_cpu_set_xtal10
    .type hal_cpu_set_xtal10, @function
hal_cpu_set_xtal10:
    entry   sp, 32
    movi    a4, g_s3_pre_idle_mhz
    movi    a5, 0
    s32i    a5, a4, 0
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Lxt10_done
1:
    movi    a4, g_s3_boost_depth
    l32i    a4, a4, 0
    bnez    a4, .Lxt10_done
    movi    a4, g_s3_ble_running
    beqz    a4, 2f
    l32i    a4, a4, 0
    bnez    a4, .Lxt10_done
2:
    movi    a8, mc_wifi_rt_is_awake
    beqz    a8, 3f
    callx8  a8
    bnez    a10, .Lxt10_done
3:
    /* ESP32-S3 USB-Serial/JTAG requires APB >= 40 MHz when a USB host is connected */
    movi    a8, hal_usb_host_active
    beqz    a8, 35f
    callx8  a8
    bnez    a10, .Lxt10_done
35:
    /* Remember pre-idle CPU MHz (40 or 80) so hal_cpu_restore_clock() restores accurately */
    rsil    a5, 3
    movi    a8, ROM_ETS_GET_CPU_FREQ
    callx8  a8
    bnez    a10, 4f
    movi    a10, 40
4:  movi    a4, g_s3_pre_idle_mhz
    s32i    a10, a4, 0

    /* ESP-IDF rtc_clk_cpu_freq_to_xtal() two-step PRE_DIV_CNT switch:
     * 1) PRE_DIV_CNT[9:0] = 0 (divider 1), 2) PRE_DIV_CNT = 3 & SOC_CLK_SEL = 0 (XTAL/4 = 10 MHz),
     * 3) clear CPUPERIOD_SEL[1:0] & reduce LDO slaves to 3 (SLAVE_PD=7). */
    movi    a4, SYSTEM_BASE_CLK
    l32i    a6, a4, SYSTEM_SYSCLK_CONF_OFF
    movi    a7, ~0x03FF
    and     a6, a6, a7
    s32i    a6, a4, SYSTEM_SYSCLK_CONF_OFF
    memw
    movi    a7, ~0x0FFF
    and     a6, a6, a7
    movi    a7, 3
    or      a6, a6, a7
    s32i    a6, a4, SYSTEM_SYSCLK_CONF_OFF
    memw
    l32i    a6, a4, SYSTEM_CPU_PER_CONF_OFF
    movi    a7, ~0x03
    and     a6, a6, a7
    s32i    a6, a4, SYSTEM_CPU_PER_CONF_OFF
    movi    a4, RTC_CNTL_BASE
    l32i    a6, a4, RTC_CNTL_DATE_OFF
    movi    a7, ~0x0007E000
    and     a6, a6, a7
    movi    a7, (7 << 13)
    or      a6, a6, a7
    s32i    a6, a4, RTC_CNTL_DATE_OFF
    memw

    movi    a10, 10
    movi    a8, ROM_ETS_UPDATE_CPU_FREQ
    callx8  a8
    movi    a10, 10
    call8   _s3_wdt_sync_apb
    extui   a5, a5, 0, 4
    rsr     a8, ps
    movi    a9, ~0xF
    and     a8, a8, a9
    or      a8, a8, a5
    wsr     a8, ps
    rsync
.Lxt10_done:
    retw.n
    .size hal_cpu_set_xtal10, .-hal_cpu_set_xtal10

/* ----------------------------------------------------------------------------
 * void hal_cpu_restore_clock(void)
 *   Restores the ESP32-S3 CPU clock saved by hal_cpu_set_xtal10() (80 MHz PLL
 *   or 40 MHz XTAL). No-op if hal_cpu_set_xtal10() did not lower the clock.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_cpu_restore_clock, "ax", @progbits
    .align 4
    .global hal_cpu_restore_clock
    .type hal_cpu_restore_clock, @function
hal_cpu_restore_clock:
    entry   sp, 32
    movi    a4, g_s3_pre_idle_mhz
    l32i    a5, a4, 0
    beqz    a5, .Lrc_done
    movi    a6, 0
    s32i    a6, a4, 0
    movi    a8, 160
    beq     a5, a8, .Lrc_pll160
    movi    a8, 80
    beq     a5, a8, .Lrc_pll80
    call8   hal_cpu_set_xtal40
    retw.n
.Lrc_pll80:
    call8   hal_cpu_set_pll80
    retw.n
.Lrc_pll160:
    call8   hal_cpu_set_pll160
.Lrc_done:
    retw.n
    .size hal_cpu_restore_clock, .-hal_cpu_restore_clock

/* ----------------------------------------------------------------------------
 * u32 hal_idle_sleep_ms(u32 ms) -> actual slept ms
 *   a2 = max sleep duration in ms (clamped to 2000 ms).
 *   Arms TIMER0 (IRQ 6) + instant level-triggered GPIO wakeup (IRQ 14) on
 *   SX1262 DIO1 (HIGH, supports bank 1 pin >= 32 such as T3-S3 GPIO33!) and
 *   board PRG/BOOT button (LOW), preserves BLE IRQs 12/13, executes waiti 0,
 *   cleans up GPIO interrupt enables, and returns actual elapsed ms.
 *   No-op returning 0 under QEMU (g_esp_sim_flash_ptr != 0).
 * ---------------------------------------------------------------------------- */
    .section .text.hal_idle_sleep_ms, "ax", @progbits
    .align 4
    .global hal_idle_yield_ms
    .type hal_idle_yield_ms, @function
hal_idle_yield_ms:
    .global hal_idle_sleep_ms
    .type hal_idle_sleep_ms, @function
hal_idle_sleep_ms:
    entry   sp, 48
    beqz    a2, .Lism_zero
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Lism_zero
1:
    movi    a8, 2000
    bgeu    a8, a2, 2f
    mov     a2, a8
2:
    call8   hal_wdt_feed

    /* Ensure GPIO (source 16) & SYSTIMER TARGET0 (source 57) -> PRO CPU level-1 S3_WAKE_CPU_IRQ.
     * Note: We intentionally use true CPU core clock gating (CPU_WAIT_MODE_FORCE_ON=0 + waiti 0
     * @ 10/40 MHz XTAL) rather than XTAL-off Light Sleep: on ESP32-S3, USB-Serial/JTAG does not
     * support Light Sleep hot-plug wake (SOC_USB_SERIAL_JTAG_SUPPORT_LIGHT_SLEEP==0), XTAL PD
     * stalls SYSTIMER UNIT0 (breaking quartz-monotonic hal_millis), and requires MSPI timing +
     * REGI2C analog cali backup/restore. Clock-gated waiti 0 wakes cleanly on SYSTIMER COMP0,
     * DIO1 (GPIO14/33), PRG BTN (GPIO0), USB-JTAG RX/BUS_RESET/SOF, UART0 RX, and BLE IRQs 12/13. */
    movi    a8, INTR_CORE0_GPIO_PRO_MAP
    movi    a9, S3_WAKE_CPU_IRQ
    s32i    a9, a8, 0
    movi    a8, INTR_CORE0_SYSTIMER_T0_MAP
    s32i    a9, a8, 0

    /* Load board serial_type, radio_dio_irq, and btn_pin from g_board_desc */
    movi    a3, 0xFF                /* serial_type: 0=USB-JTAG, 1=UART0, 0xFF=none */
    movi    a4, 0xFF                /* dio1_pin */
    movi    a5, 0xFF                /* btn_pin */
    movi    a8, g_board_desc
    beqz    a8, .Lism_arm
    l8ui    a3, a8, BDESC_SERIAL_TYPE
    l8ui    a4, a8, BDESC_RADIO_DIO_IRQ
    l8ui    a5, a8, BDESC_BTN_PIN

    /* If serial RX already has a byte waiting -> return 0 immediately */
    beqz    a3, .Lism_chk_usb
    movi    a9, 1
    bne     a3, a9, .Lism_chk_dio
    movi    a8, UART0_BASE_CLK
    l32i    a8, a8, UART0_STATUS_OFF
    extui   a8, a8, 0, 8
    bnez    a8, .Lism_zero
    j       .Lism_chk_dio
.Lism_chk_usb:
    movi    a8, USB_JTAG_BASE_CLK
    l32i    a9, a8, USB_JTAG_EP1_CONF_CLK
    bbsi    a9, 2, .Lism_zero
    /* If USB host was not yet active, bail immediately if BUS_RESET already latched */
    movi    a9, g_ps_state
    beqz    a9, .Lism_chk_dio
    l8ui    a10, a9, PS_OFF_USB_ACTIVE
    bnez    a10, .Lism_chk_dio
    l32i    a10, a8, USB_JTAG_INT_RAW_OFF
    bbci    a10, 9, .Lism_chk_dio
    movi    a10, (1 << 9)
    s32i    a10, a8, USB_JTAG_INT_CLR_OFF
    memw
    movi    a8, hal_usb_on_bus_reset
    beqz    a8, 10f
    callx8  a8
10: call8   hal_millis
    bnez    a10, 11f
    movi    a10, 1
11: movi    a9, g_ps_state
    s32i    a10, a9, PS_OFF_LAST_SOF_MS
    movi    a10, 1
    s8i     a10, a9, PS_OFF_USB_ACTIVE
    j       .Lism_zero

.Lism_chk_dio:
    movi    a7, GPIO_BASE_CLK
    /* If DIO1 is already HIGH -> return 0 immediately (handle pin >= 32 bank 1!) */
    movi    a9, 49
    bgeu    a4, a9, .Lism_chk_btn
    movi    a9, 32
    bgeu    a4, a9, .Lism_dio1_hi
    l32i    a8, a7, GPIO_IN_OFF_CLK
    ssr     a4
    srl     a8, a8
    bbsi    a8, 0, .Lism_zero
    j       .Lism_chk_btn
.Lism_dio1_hi:
    l32i    a8, a7, GPIO_IN1_OFF_CLK
    addi    a9, a4, -32
    ssr     a9
    srl     a8, a8
    bbsi    a8, 0, .Lism_zero

.Lism_chk_btn:
    /* If BTN is already LOW (pressed) -> return 0 immediately */
    movi    a9, 49
    bgeu    a5, a9, .Lism_arm
    movi    a9, 32
    bgeu    a5, a9, .Lism_btn_hi
    l32i    a8, a7, GPIO_IN_OFF_CLK
    ssr     a5
    srl     a8, a8
    bbci    a8, 0, .Lism_zero
    j       .Lism_arm
.Lism_btn_hi:
    l32i    a8, a7, GPIO_IN1_OFF_CLK
    addi    a9, a5, -32
    ssr     a9
    srl     a8, a8
    bbci    a8, 0, .Lism_zero

.Lism_arm:
    movi    a7, GPIO_BASE_CLK
    movi    a9, 49
    /* Arm DIO1: INT_TYPE=5 (high level, bits 9:7) | INT_ENA=bit13 (PRO CPU) */
    bgeu    a4, a9, 3f
    slli    a8, a4, 2
    movi    a10, (GPIO_BASE_CLK + GPIO_PIN0_OFF_CLK)
    add     a10, a10, a8
    l32i    a11, a10, 0
    movi    a12, ~0x0003FF80
    and     a11, a11, a12
    movi    a12, ((5 << 7) | (1 << 13))
    or      a11, a11, a12
    s32i    a11, a10, 0
3:
    /* Arm BTN: INT_TYPE=4 (low level, bits 9:7) | INT_ENA=bit13 (PRO CPU) */
    bgeu    a5, a9, 4f
    slli    a8, a5, 2
    movi    a10, (GPIO_BASE_CLK + GPIO_PIN0_OFF_CLK)
    add     a10, a10, a8
    l32i    a11, a10, 0
    movi    a12, ~0x0003FF80
    and     a11, a11, a12
    movi    a12, ((4 << 7) | (1 << 13))
    or      a11, a11, a12
    s32i    a11, a10, 0
4:
    movi    a8, -1
    s32i    a8, a7, GPIO_STATUS_W1TC_OFF
    s32i    a8, a7, GPIO_STATUS1_W1TC_OFF
    memw

    /* Arm serial RX wakeup (USB-JTAG or UART0) -> PRO CPU level-1 S3_WAKE_CPU_IRQ */
    movi    a8, 0
    s32i    a8, sp, 0               /* saved UART0_CONF1 (0 if unused) */
    beqz    a3, .Lism_arm_usb
    movi    a9, 1
    bne     a3, a9, .Lism_arm_ser_done
    movi    a8, INTR_CORE0_UART0_MAP
    movi    a9, S3_WAKE_CPU_IRQ
    s32i    a9, a8, 0
    movi    a8, UART0_BASE_CLK
    l32i    a9, a8, UART0_CONF1_OFF
    s32i    a9, sp, 0
    movi    a10, ~0x3FF
    and     a9, a9, a10
    movi    a10, 1                  /* RXFIFO_FULL_THRHD = 1 -> wake on first byte */
    or      a9, a9, a10
    s32i    a9, a8, UART0_CONF1_OFF
    movi    a9, -1
    s32i    a9, a8, UART0_INT_CLR_OFF
    movi    a9, ((1 << 0) | (1 << 8)) /* RXFIFO_FULL | RXFIFO_TOUT */
    s32i    a9, a8, UART0_INT_ENA_OFF
    memw
    j       .Lism_arm_ser_done
.Lism_arm_usb:
    movi    a8, INTR_CORE0_USB_DEVICE_MAP
    movi    a9, S3_WAKE_CPU_IRQ
    s32i    a9, a8, 0
    /* When unplugged (usb_active == 0), also arm BUS_RESET_INT(9) | SOF_INT(1) so
     * hot-plugging USB wakes immediately from 10 MHz idle sleep. When connected,
     * omit SOF_INT to avoid 1 kHz wakeups during 250 ms idle sleep. */
    movi    a9, USB_JTAG_WAKE_PLUG_MASK
    movi    a8, g_ps_state
    beqz    a8, 45f
    l8ui    a8, a8, PS_OFF_USB_ACTIVE
    beqz    a8, 45f
    movi    a9, USB_JTAG_WAKE_CONN_MASK
45: s32i    a9, sp, 8               /* remember armed USB wake mask */
    movi    a8, USB_JTAG_BASE_CLK
    l32i    a10, a8, USB_JTAG_INT_RAW_OFF
    bbci    a10, 9, 46f
    movi    a10, hal_usb_on_bus_reset
    beqz    a10, 46f
    callx8  a10
    movi    a8, USB_JTAG_BASE_CLK
    l32i    a9, sp, 8
46: s32i    a9, a8, USB_JTAG_INT_CLR_OFF
    memw
    s32i    a9, a8, USB_JTAG_INT_ENA_OFF
    memw
.Lism_arm_ser_done:

    /* Record t0 = hal_millis() in a6 and compute 16 MHz SYSTIMER ticks = ms * 16000 */
    call8   hal_millis
    mov     a6, a10
    movi    a8, 16000
    mull    a7, a2, a8

    /* Mask Level-1 IRQs atomically across final race check + IRAM waiti 0 */
    rsil    a8, 3
    s32i    a8, sp, 4               /* saved old PS (INTLEVEL[3:0]) */

    /* Final race check: bail to cleanup before waiti if serial RX arrived during arm */
    beqz    a3, .Lism_race_usb
    movi    a9, 1
    bne     a3, a9, .Lism_do_waiti
    movi    a8, UART0_BASE_CLK
    l32i    a8, a8, UART0_STATUS_OFF
    extui   a8, a8, 0, 8
    bnez    a8, .Lism_cleanup
    j       .Lism_do_waiti
.Lism_race_usb:
    movi    a8, USB_JTAG_BASE_CLK
    l32i    a9, a8, USB_JTAG_EP1_CONF_CLK
    bbsi    a9, 2, .Lism_cleanup
    l32i    a9, a8, USB_JTAG_INT_RAW_OFF
    l32i    a10, sp, 8
    and     a9, a9, a10
    bnez    a9, .Lism_cleanup

.Lism_do_waiti:
    mov     a10, a7
    movi    a11, (1 << S3_WAKE_CPU_IRQ)
    movi    a8, _s3_iram_arm_waiti
    callx8  a8

.Lism_cleanup:
    /* Restore ONLY original PS.INTLEVEL[3:0] (wake mask & CCOMPARE0 already disarmed) */
    l32i    a9, sp, 4
    extui   a9, a9, 0, 4
    rsr     a8, ps
    movi    a10, ~0xF
    and     a8, a8, a10
    or      a8, a8, a9
    wsr     a8, ps
    rsync

    /* Disable serial RX wakeup IRQ and restore UART0_CONF1 */
    beqz    a3, .Lism_clr_usb
    movi    a9, 1
    bne     a3, a9, .Lism_clr_gpio
    movi    a8, UART0_BASE_CLK
    movi    a9, 0
    s32i    a9, a8, UART0_INT_ENA_OFF
    movi    a9, -1
    s32i    a9, a8, UART0_INT_CLR_OFF
    l32i    a9, sp, 0
    beqz    a9, .Lism_clr_gpio
    s32i    a9, a8, UART0_CONF1_OFF
    j       .Lism_clr_gpio
.Lism_clr_usb:
    movi    a8, USB_JTAG_BASE_CLK
    l32i    a7, a8, USB_JTAG_INT_RAW_OFF
    movi    a9, 0
    s32i    a9, a8, USB_JTAG_INT_ENA_OFF
    movi    a9, USB_JTAG_WAKE_PLUG_MASK
    s32i    a9, a8, USB_JTAG_INT_CLR_OFF
    memw
    bbci    a7, 9, 54f
    movi    a8, hal_usb_on_bus_reset
    beqz    a8, 54f
    callx8  a8
54: /* If BUS_RESET(9) or armed SOF(1) fired, mark USB active so caller stays at >= 40 MHz APB */
    l32i    a9, sp, 8
    and     a10, a7, a9
    movi    a9, USB_JTAG_PLUG_EV_MASK
    and     a10, a10, a9
    beqz    a10, .Lism_clr_gpio
    call8   hal_millis
    bnez    a10, 55f
    movi    a10, 1
55: movi    a8, g_ps_state
    beqz    a8, .Lism_clr_gpio
    s32i    a10, a8, PS_OFF_LAST_SOF_MS
    movi    a9, 1
    s8i     a9, a8, PS_OFF_USB_ACTIVE

.Lism_clr_gpio:
    movi    a7, GPIO_BASE_CLK
    movi    a9, 49
    movi    a12, ~0x0003FF80
    bgeu    a4, a9, 6f
    slli    a8, a4, 2
    movi    a10, (GPIO_BASE_CLK + GPIO_PIN0_OFF_CLK)
    add     a10, a10, a8
    l32i    a11, a10, 0
    and     a11, a11, a12
    s32i    a11, a10, 0
6:
    bgeu    a5, a9, 7f
    slli    a8, a5, 2
    movi    a10, (GPIO_BASE_CLK + GPIO_PIN0_OFF_CLK)
    add     a10, a10, a8
    l32i    a11, a10, 0
    and     a11, a11, a12
    s32i    a11, a10, 0
7:
    movi    a8, -1
    s32i    a8, a7, GPIO_STATUS_W1TC_OFF
    s32i    a8, a7, GPIO_STATUS1_W1TC_OFF
    memw

    call8   hal_millis
    sub     a2, a10, a6
    retw.n

.Lism_zero:
    movi    a2, 0
    retw.n
    .size hal_idle_sleep_ms, .-hal_idle_sleep_ms

/* ----------------------------------------------------------------------------
 * Internal helper: _s3_sleep_latch_holds(void)
 *   Drives SX1262 NSS HIGH (except Heltec Paper where VEXT cuts radio power)
 *   and FEM PWR/CSD/CTX LOW, ensures digital output drivers are enabled, then
 *   latches their RTC pad holds (pins 0..21) in RTC_CNTL_PAD_HOLD_REG (0x600080D8)
 *   so DG_WRAP power-down cannot float/glitch SX1262 or FEM LDO.
 * ---------------------------------------------------------------------------- */
    .section .text._s3_sleep_latch_holds, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_sleep_latch_holds, @function
_s3_sleep_latch_holds:
    entry   sp, 32
    movi    a4, g_board_desc
    beqz    a4, .Lslh_done
    movi    a5, 0                   /* RTC_CNTL_PAD_HOLD_REG mask (bits 0..21) */
    movi    a6, hal_gpio_set_output /* weak symbol (NULL in minimal QEMU tests) */

    /* 1. SX1262 NSS -> output HIGH + latch hold (skip Heltec Paper: VEXT cuts radio) */
    l8ui    a8, a4, BDESC_BOARD_ID
    movi    a9, BOARD_HELTEC_PAPER
    beq     a8, a9, .Lslh_fem
    l8ui    a7, a4, BDESC_RADIO_NSS
    movi    a8, 22
    bgeu    a7, a8, .Lslh_fem
    mov     a10, a7
    movi    a11, 1
    call8   hal_gpio_write
    beqz    a6, 1f
    mov     a10, a7
    callx8  a6
1:  movi    a8, 1
    ssl     a7
    sll     a8, a8
    or      a5, a5, a8

.Lslh_fem:
    /* 2. FEM PWR -> output LOW + latch hold (if pin <= 21) */
    l8ui    a7, a4, BDESC_FEM_PWR
    movi    a8, 22
    bgeu    a7, a8, 2f
    mov     a10, a7
    movi    a11, 0
    call8   hal_gpio_write
    beqz    a6, 12f
    mov     a10, a7
    callx8  a6
12: movi    a8, 1
    ssl     a7
    sll     a8, a8
    or      a5, a5, a8
2:
    /* 3. FEM CSD -> output LOW + latch hold (if pin <= 21) */
    l8ui    a7, a4, BDESC_FEM_CSD
    movi    a8, 22
    bgeu    a7, a8, 3f
    mov     a10, a7
    movi    a11, 0
    call8   hal_gpio_write
    beqz    a6, 13f
    mov     a10, a7
    callx8  a6
13: movi    a8, 1
    ssl     a7
    sll     a8, a8
    or      a5, a5, a8
3:
    /* 4. FEM CTX -> output LOW + latch hold ONLY on KCT8103L (g_fem_kind == 1: V4.3 & V4 R8);
     *    NEVER touch GPIO5 on V4.2 (GC1109)! */
    movi    a8, g_fem_kind
    beqz    a8, 4f
    l32i    a8, a8, 0
    bnei    a8, 1, 4f
    l8ui    a7, a4, BDESC_FEM_CTX
    movi    a8, 22
    bgeu    a7, a8, 4f
    mov     a10, a7
    movi    a11, 0
    call8   hal_gpio_write
    beqz    a6, 14f
    mov     a10, a7
    callx8  a6
14: movi    a8, 1
    ssl     a7
    sll     a8, a8
    or      a5, a5, a8
4:
    beqz    a5, .Lslh_done
    movi    a4, RTC_CNTL_BASE
    l32i    a8, a4, RTC_CNTL_PAD_HOLD_OFF
    or      a8, a8, a5
    s32i    a8, a4, RTC_CNTL_PAD_HOLD_OFF
    memw
.Lslh_done:
    retw.n
    .size _s3_sleep_latch_holds, .-_s3_sleep_latch_holds

/* ----------------------------------------------------------------------------
 * Internal helper: u32 _s3_sleep_power_down_board(void) -> btn_pin (0..48 or 0xFF)
 *   Shared board peripheral shutdown before deep sleep:
 *     - LED OFF, FEM CSD/PWR LOW, CPS LOW (GC1109 only), CTX LOW (KCT8103L only)
 *     - Prevent OLED back-powering BEFORE VEXT cut: drive BDESC_DISP_RST LOW and
 *       disable WPU / disconnect drivers on BDESC_I2C_SDA & BDESC_I2C_SCL
 *     - De-assert VEXT & BATT_EN (never touches GPIO33..37 on V4 R8!)
 *     - Wait for PRG/BOOT button release (bounded 5s) + 80ms debounce
 * ---------------------------------------------------------------------------- */
    .section .text._s3_sleep_power_down_board, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_sleep_power_down_board, @function
_s3_sleep_power_down_board:
    entry   sp, 48
    movi    a4, g_board_desc
    movi    a5, 0xFF
    beqz    a4, .Lspdb_ret

    /* LED -> off */
    movi    a10, 0
    call8   hal_led_set

    /* FEM CSD -> 0 */
    l8ui    a10, a4, BDESC_FEM_CSD
    movi    a8, 0xFF
    beq     a10, a8, 3f
    movi    a11, 0
    call8   hal_gpio_write
3:
    /* FEM CPS -> 0 ONLY on GC1109 (g_fem_kind == 0) */
    movi    a8, g_fem_kind
    beqz    a8, 31f
    l32i    a8, a8, 0
    bnez    a8, 4f
31: l8ui    a10, a4, BDESC_FEM_CPS
    movi    a8, 0xFF
    beq     a10, a8, 4f
    movi    a11, 0
    call8   hal_gpio_write
4:
    /* FEM CTX -> 0 ONLY on KCT8103L (g_fem_kind == 1; NEVER touch GPIO5 on V4.2!) */
    movi    a8, g_fem_kind
    beqz    a8, 5f
    l32i    a8, a8, 0
    bnei    a8, 1, 5f
    l8ui    a10, a4, BDESC_FEM_CTX
    movi    a8, 0xFF
    beq     a10, a8, 5f
    movi    a11, 0
    call8   hal_gpio_write
5:
    /* FEM PWR -> 0 */
    l8ui    a10, a4, BDESC_FEM_PWR
    movi    a8, 0xFF
    beq     a10, a8, 55f
    movi    a11, 0
    call8   hal_gpio_write
55:
    /* Prevent OLED back-powering BEFORE VEXT cut:
     * drive BDESC_DISP_RST (GPIO21) OUTPUT LOW and disable WPU on I2C0 SDA/SCL (GPIO17/18). */
    movi    a6, hal_gpio_set_output
    l8ui    a7, a4, BDESC_DISP_RST
    movi    a8, 49
    bgeu    a7, a8, 56f
    mov     a10, a7
    movi    a11, 0
    call8   hal_gpio_write
    beqz    a6, 56f
    mov     a10, a7
    callx8  a6
56:
    movi    a6, hal_gpio_set_input
    beqz    a6, 6f
    l8ui    a7, a4, BDESC_I2C_SDA
    movi    a8, 49
    bgeu    a7, a8, 57f
    mov     a10, a7
    movi    a11, 0                  /* floating input, WPU=0, disconnects I2C0 output */
    callx8  a6
57:
    l8ui    a7, a4, BDESC_I2C_SCL
    movi    a8, 49
    bgeu    a7, a8, 58f
    mov     a10, a7
    movi    a11, 0
    callx8  a6
58:
    /* Heltec Wireless Paper: VEXT (GPIO45) powers BOTH EPD & SX1262; float SPI
     * outputs (EPD SCK/MOSI/CS/DC & Radio SCK/MOSI/NSS/RST) before cutting VEXT
     * so unpowered chips are not back-powered through ESD clamp diodes. */
    l8ui    a7, a4, BDESC_BOARD_ID
    movi    a8, BOARD_HELTEC_PAPER
    bne     a7, a8, 6f
    l8ui    a10, a4, BDESC_DISP_SCK;   movi a11, 0; callx8 a6
    l8ui    a10, a4, BDESC_DISP_MOSI;  movi a11, 0; callx8 a6
    l8ui    a10, a4, BDESC_DISP_CS;    movi a11, 0; callx8 a6
    l8ui    a10, a4, BDESC_DISP_DC;    movi a11, 0; callx8 a6
    l8ui    a10, a4, BDESC_RADIO_SCK;  movi a11, 0; callx8 a6
    l8ui    a10, a4, BDESC_RADIO_MOSI; movi a11, 0; callx8 a6
    l8ui    a10, a4, BDESC_RADIO_NSS;  movi a11, 0; callx8 a6
    l8ui    a10, a4, BDESC_RADIO_RST;  movi a11, 0; callx8 a6
6:
    /* VEXT: drive inactive level (HW_CAP_VEXT_ACT_LOW ? 1 : 0) */
    l8ui    a10, a4, BDESC_VEXT_PIN
    movi    a8, 0xFF
    beq     a10, a8, 7f
    l32i    a11, a4, BDESC_HW_CAPS
    extui   a11, a11, 10, 1         /* bit 10 = HW_CAP_VEXT_ACT_LOW */
    call8   hal_gpio_write
7:
    /* BATT_EN: drive inactive level (HW_CAP_BATT_EN_ACT_HIGH ^ 1 ^ v3_pol_flip) */
    l8ui    a10, a4, BDESC_BATT_EN_PIN
    movi    a8, 0xFF
    beq     a10, a8, 8f
    l32i    a9, a4, BDESC_HW_CAPS
    extui   a11, a9, 12, 1          /* bit 12 = HW_CAP_BATT_EN_ACT_HIGH */
    movi    a8, 1
    xor     a11, a11, a8
    bbci    a9, 13, 75f             /* bit 13 = HW_CAP_BATT_POL_FLIP (V3.2/Paper) */
    movi    a8, g_batt_v3_pol_flip
    beqz    a8, 75f
    l32i    a8, a8, 0
    beqz    a8, 75f
    movi    a8, 1
    xor     a11, a11, a8
75: call8   hal_gpio_write
8:
    /* Wait until BTN is released (reads 1), bounded to 5s, + 80ms debounce */
    l8ui    a5, a4, BDESC_BTN_PIN
    movi    a8, 0xFF
    beq     a5, a8, .Lspdb_ret
    movi    a6, 500
.Lspdb_wrel:
    mov     a10, a5
    call8   hal_gpio_read
    bnez    a10, .Lspdb_deb
    movi    a10, 10
    call8   hal_delay_ms
    addi    a6, a6, -1
    bnez    a6, .Lspdb_wrel
.Lspdb_deb:
    movi    a10, 80
    call8   hal_delay_ms
.Lspdb_ret:
    mov     a2, a5
    retw.n
    .size _s3_sleep_power_down_board, .-_s3_sleep_power_down_board

/* ----------------------------------------------------------------------------
 * Internal helper: void _s3_deep_sleep_prepare_domains(u32 ext0_en = a2)
 *   Full ESP32-S3 deep sleep power-domain & analog rail shutdown matching
 *   ESP-IDF rtc_sleep.c + rtc_init.c (verified against soc/rtc_cntl_reg.h):
 *     - Programs I2C_DIG_REG sleep dbias (RTC=1.10V, DIG=0) while BB_I2C is up
 *     - Powers down SAR ADC / SAR Amp / TSENS (preserving IOMUX_CLK_EN for EXT0)
 *     - Clears POR & runtime force-PU/NOISO bits across OPTIONS0, ANA_CONF,
 *       CLK_CONF, SDIO_CONF, BIAS_CONF, RTC_CNTL_REG, PWC, DIG_ISO, DIG_PWC
 *     - Keeps RTC_PERIPH + RTC regulator (DBG_ATTEN_DEEP_SLP=14) when ext0_en!=0
 *       for reliable EXT0 GPIO0 wakeup, and preserves RTC_CNTL_PAD_HOLD (+0xD8)!
 * ---------------------------------------------------------------------------- */
    .section .text._s3_deep_sleep_prepare_domains, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_deep_sleep_prepare_domains, @function
_s3_deep_sleep_prepare_domains:
    entry   sp, 32
    mov     a5, a2                  /* a5 = ext0_en (0 or 1) */

    /* 1. Ensure BB_I2C is powered for REGI2C sleep dbias writes (rtc_sleep.c:216-217) */
    movi    a4, RTC_CNTL_BASE
    l32i    a7, a4, 0
    movi    a8, (1 << 7)            /* BB_I2C_FORCE_PU */
    or      a7, a7, a8
    s32i    a7, a4, 0
    memw
    movi    a10, I2C_DIG_REG_BLOCK
    movi    a11, I2C_DIG_REG_HOSTID
    movi    a12, I2C_DIG_REG_RTC_SLP_REG
    movi    a13, 4
    movi    a14, 0
    movi    a15, RTC_CNTL_DBIAS_1V10_VAL
    movi    a8, ROM_I2C_WRITE_MASK_CLK
    callx8  a8
    movi    a10, I2C_DIG_REG_BLOCK
    movi    a11, I2C_DIG_REG_HOSTID
    movi    a12, I2C_DIG_REG_DIG_SLP_REG
    movi    a13, 4
    movi    a14, 0
    movi    a15, 0
    movi    a8, ROM_I2C_WRITE_MASK_CLK
    callx8  a8

    /* 2. Power down SAR ADC, SAR Amp & TSENS (matches sar_periph_ctrl_power_disable,
     *    preserving SENS_IOMUX_CLK_EN bit 31 so EXT0 RTC_IO stays operational) */
    movi    a4, SENS_SAR_BASE_CLK
    l32i    a7, a4, 0x104           /* SAR_PERI_CLK_GATE_CONF */
    movi    a8, ~((1 << 30) | (1 << 29)) /* clear SARADC_CLK_EN | TSENS_CLK_EN */
    and     a7, a7, a8
    s32i    a7, a4, 0x104
    l32i    a7, a4, 0x3C            /* SAR_POWER_XPD_SAR: FORCE_XPD_SAR[30:29] = 2 (OFF) */
    movi    a8, ~(3 << 29)
    and     a7, a7, a8
    movi    a8, (2 << 29)
    or      a7, a7, a8
    s32i    a7, a4, 0x3C
    l32i    a7, a4, 0x08            /* SAR_MEAS1_CTRL1: FORCE_XPD_AMP[25:24] = 2 (PD) */
    movi    a8, ~(3 << 24)
    and     a7, a7, a8
    movi    a8, (2 << 24)
    or      a7, a7, a8
    s32i    a7, a4, 0x08

    /* 3. RTC_CNTL_OPTIONS0 (+0x00): clear XTL/BBPLL/BBPLL_I2C/BB_I2C FORCE_PU */
    movi    a4, RTC_CNTL_BASE
    l32i    a7, a4, 0
    movi    a8, ~((1 << 13) | (1 << 11) | (1 << 9) | (1 << 7))
    and     a7, a7, a8
    s32i    a7, a4, 0

    /* 4. RTC_CNTL_ANA_CONF (+0x34): clear PLL/CKGEN/RFRX/TXRF/PVTMON/SAR/I2C_RESET_POR */
    l32i    a7, a4, RTC_CNTL_ANA_CONF_OFF
    movi    a8, ~((1 << 31) | (1 << 30) | (1 << 28) | (1 << 27) | \
                  (1 << 26) | (1 << 22) | (1 << 19) | (1 << 18))
    and     a7, a7, a8
    s32i    a7, a4, RTC_CNTL_ANA_CONF_OFF

    /* 5. RTC_CNTL_CLK_CONF (+0x74): clear XTAL_GLOBAL_FORCE_NOGATING(28) & DIG_CLK8M_EN(10);
     *    also clear CK8M_FORCE_PU(26) unless slow clock is 8MD256 (ANA_CLK_RTC_SEL == 2). */
    l32i    a7, a4, RTC_CNTL_CLK_CONF_OFF
    srli    a6, a7, 30              /* a6 = ANA_CLK_RTC_SEL[31:30] */
    movi    a8, ~((1 << 28) | (1 << 10))
    and     a7, a7, a8
    movi    a9, 2
    beq     a6, a9, 1f
    movi    a8, ~(1 << 26)          /* clear CK8M_FORCE_PU */
    and     a7, a7, a8
    j       2f
1:  movi    a8, (1 << 26)           /* 8MD256 slow clock needs CK8M_FORCE_PU */
    or      a7, a7, a8
2:  s32i    a7, a4, RTC_CNTL_CLK_CONF_OFF

    /* 6. RTC_CNTL_SDIO_CONF (+0x7C): clear SDIO_FORCE(22), set SDIO_PD_EN(21) */
    l32i    a7, a4, RTC_CNTL_SDIO_CONF_OFF
    movi    a8, ~(1 << 22)
    and     a7, a7, a8
    movi    a8, (1 << 21)
    or      a7, a7, a8
    s32i    a7, a4, RTC_CNTL_SDIO_CONF_OFF

    /* 7. RTC_CNTL_BIAS_CONF (+0x80): set monitor/sleep bias attenuation & current PD:
     *    DBG_ATTEN_MONITOR[25:22]=0, BIAS_SLEEP_{MONITOR,DEEP_SLP}(17:16)=1,
     *    PD_CUR_{MONITOR,DEEP_SLP}(15:14)=1; DBG_ATTEN_DEEP_SLP[21:18] =
     *      0 (8MD256), 14 (DEEPSLEEP_DEFAULT for EXT0 >=0.7V), 15 (ULTRA_LOW if !EXT0). */
    l32i    a7, a4, RTC_CNTL_BIAS_CONF_OFF
    movi    a8, ~0x03FFC000         /* clear bits [25:14] */
    and     a7, a7, a8
    movi    a8, 0x0003C000          /* BIAS_SLEEP_MON|BIAS_SLEEP_SLP|PD_CUR_MON|PD_CUR_SLP */
    movi    a9, 2
    beq     a6, a9, 3f              /* 8MD256 -> DBG_ATTEN_DEEP_SLP = 0 */
    beqz    a5, 25f
    movi    a9, (14 << 18)          /* RTC_CNTL_DBG_ATTEN_DEEPSLEEP_DEFAULT */
    or      a8, a8, a9
    j       3f
25: movi    a9, (15 << 18)          /* RTC_CNTL_DBG_ATTEN_DEEPSLEEP_ULTRA_LOW */
    or      a8, a8, a9
3:  or      a7, a7, a8
    s32i    a7, a4, RTC_CNTL_BIAS_CONF_OFF

    /* 8. RTC_CNTL_REG (+0x84): clear DBOOST_FORCE_PU(29), set DBOOST_FORCE_PD(28);
     *    keep REGULATOR_FORCE_PU(31)=1 iff ext0_en!=0 or 8MD256 (ESP-IDF rtc_sleep.c:104,
     *    required for EXT0 RTC_IO input >=0.7V), else clear REGULATOR_FORCE_PU(31)=0. */
    l32i    a7, a4, RTC_CNTL_REG_OFF
    movi    a8, ~((1 << 31) | (1 << 29))
    and     a7, a7, a8
    movi    a8, (1 << 28)           /* DBOOST_FORCE_PD = 1 */
    or      a7, a7, a8
    bnez    a5, 35f
    movi    a9, 2
    bne     a6, a9, 4f
35: movi    a8, (1 << 31)           /* REGULATOR_FORCE_PU = 1 (EXT0 / 8MD256 safe) */
    or      a7, a7, a8
4:  s32i    a7, a4, RTC_CNTL_REG_OFF

    /* 9. RTC_CNTL_PWC (+0x88): clear SLOWMEM/FASTMEM FORCE_LPU(11,8) & FORCE_NOISO(2,0)
     *    (ESP-IDF rtc_sleep_pu(0): RTC SRAM not retained, wake marker is RTC_CNTL_STORE0);
     *    keep RTC_PERIPH powered if ext0_en!=0, else power down RTC_PERIPH. */
    l32i    a7, a4, RTC_CNTL_PWC_OFF
    movi    a8, ~((1 << 11) | (1 << 8) | (1 << 2) | (1 << 0))
    and     a7, a7, a8
    beqz    a5, 45f
    movi    a8, ~((1 << 20) | (1 << 18) | (1 << 4))
    and     a7, a7, a8
    movi    a8, (1 << 19)           /* FORCE_PU = 1 for EXT0 GPIO0 */
    or      a7, a7, a8
    j       5f
45: movi    a8, ~((1 << 19) | (1 << 5) | (1 << 4))
    and     a7, a7, a8
    movi    a8, (1 << 20)           /* PD_EN = 1 when no EXT0 */
    or      a7, a7, a8
5:  s32i    a7, a4, RTC_CNTL_PWC_OFF

    /* 10. RTC_CNTL_DIG_ISO (+0x94): clear all POR/runtime FORCE_NOISO & DG_PAD_FORCE_UNHOLD,
     *     set WIFI/BT FORCE_ISO (RTC_CNTL_PAD_HOLD_REG +0xD8 is untouched!). */
    l32i    a7, a4, RTC_CNTL_DIG_ISO_OFF
    movi    a8, ~((1 << 31) | (1 << 30) | (1 << 29) | (1 << 27) | (1 << 26) | \
                  (1 << 25) | (1 << 24) | (1 << 23) | (1 << 14) | (1 << 12))
    and     a7, a7, a8
    movi    a8, ((1 << 28) | (1 << 22)) /* WIFI_FORCE_ISO | BT_FORCE_ISO */
    or      a7, a7, a8
    s32i    a7, a4, RTC_CNTL_DIG_ISO_OFF

    /* 11. RTC_CNTL_DIG_PWC (+0x90): clear CPU_TOP/DG_WRAP/WIFI/DG_PERI/BT/LSLP_MEM FORCE_PU,
     *     set DG_WRAP/WIFI/CPU_TOP/DG_PERI/BT PD_EN + WIFI/BT FORCE_PD. */
    l32i    a7, a4, RTC_CNTL_DIG_PWC_OFF
    movi    a8, ~((1 << 22) | (1 << 20) | (1 << 18) | (1 << 14) | (1 << 12) | (1 << 4))
    and     a7, a7, a8
    movi    a8, ((1 << 31) | (1 << 30) | (1 << 29) | (1 << 28) | (1 << 27) | (1 << 17) | (1 << 11))
    or      a7, a7, a8
    s32i    a7, a4, RTC_CNTL_DIG_PWC_OFF
    memw
    retw.n
    .size _s3_deep_sleep_prepare_domains, .-_s3_deep_sleep_prepare_domains

/* ----------------------------------------------------------------------------
 * void hal_power_off(void)
 *   Cuts ESP32-S3 board peripherals (LED, FEM, OLED RST/I2C, VEXT, BATT_CTRL),
 *   waits for PRG/BOOT button release, arms EXT0 wakeup on BTN (GPIO0 LOW),
 *   shuts down all digital & analog sleep domains, and enters true Deep Sleep.
 *   No-op under QEMU simulation (g_esp_sim_flash_ptr != 0).
 *   Register map: a4=MMIO, a5=btn_pin, a6=ext0_en
 * ---------------------------------------------------------------------------- */
    .section .text.hal_power_off, "ax", @progbits
    .align 4
    .global hal_power_off
    .type hal_power_off, @function
hal_power_off:
    entry   sp, 48
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Lxpo_ret
1:
    call8   hal_wdt_disable

    /* 1. Power off board peripherals & wait for BTN release */
    call8   _s3_sleep_power_down_board
    mov     a5, a10                 /* btn_pin (0..48 or 0xFF) */

    /* 2. Switch CPU to 40 MHz XTAL and latch RTC pad holds (NSS HIGH, FEM LOW) */
    movi    a4, g_s3_boost_depth
    movi    a6, 0
    s32i    a6, a4, 0
    call8   hal_cpu_set_xtal40
    call8   _s3_sleep_latch_holds

    /* 3. Configure EXT0 wake on BTN (RTC_GPIO0..21) LOW level */
    movi    a6, 0                   /* ext0_en = 0 */
    movi    a8, 22
    bgeu    a5, a8, .Lxpo_no_ext0

    /* Enable RTC_IO clock (SENS_SAR_PERI_CLK_GATE_CONF bit 31 = IOMUX_CLK_EN) */
    movi    a4, SENS_SAR_BASE_CLK
    l32i    a7, a4, 0x104
    movi    a8, 0x80000000
    or      a7, a7, a8
    s32i    a7, a4, 0x104
    memw

    /* RTC_IO_TOUCH_PAD[btn_pin] (0x60008484 + 4*pin): MUX_SEL(19)|FUN_IE(13)|RUE(27), RDE(28)=0 */
    movi    a4, RTC_IO_PAD_BASE_CLK
    addx4   a4, a5, a4
    l32i    a7, a4, 0
    movi    a8, ~(1 << 28)
    and     a7, a7, a8
    movi    a8, ((1 << 27) | (1 << 19) | (1 << 13))
    or      a7, a7, a8
    s32i    a7, a4, 0

    /* RTC_IO_EXT_WAKEUP0_REG (0x600084DC): EXT_WAKEUP0_SEL[31:27] = btn_pin */
    movi    a4, RTC_IO_EXT_WAKEUP0_REG
    slli    a7, a5, 27
    s32i    a7, a4, 0

    /* RTC_CNTL_EXT_WAKEUP_CONF_REG (+0x64): EXT_WAKEUP0_LV (bit 30) = 0 (LOW) */
    movi    a4, RTC_CNTL_BASE
    l32i    a7, a4, 0x64
    movi    a8, ~(1 << 30)
    and     a7, a7, a8
    s32i    a7, a4, 0x64

    /* Enable ONLY EXT0 wakeup in WAKEUP_STATE (+0x3C): bit 15 = RTC_EXT0_TRIG_EN */
    movi    a7, (1 << 15)
    s32i    a7, a4, 0x3C
    movi    a6, 1                   /* ext0_en = 1 */
    j       .Lxpo_enter

.Lxpo_no_ext0:
    movi    a4, RTC_CNTL_BASE
    movi    a7, 0
    s32i    a7, a4, 0x3C

.Lxpo_enter:
    /* 4. Shut down all digital & analog sleep domains (keeping RTC_PERIPH if ext0_en) */
    mov     a10, a6
    call8   _s3_deep_sleep_prepare_domains

    /* Disable sleep rejection (+0x68 = 0), clear low-batt marker (+0x50), clear pending RTC IRQs */
    movi    a4, RTC_CNTL_BASE
    movi    a7, 0
    s32i    a7, a4, RTC_CNTL_STORE0_OFF
    s32i    a7, a4, 0x68
    movi    a7, -1
    s32i    a7, a4, 0x4C
    memw

    /* 5. Trigger ESP32-S3 Deep Sleep via RTC_CNTL_STATE0_REG (+0x18) bit 31 (SLEEP_EN) */
    l32i    a7, a4, 0x18
    movi    a8, ~(1 << 31)
    and     a7, a7, a8
    s32i    a7, a4, 0x18
    memw
    movi    a8, (1 << 31)
    or      a7, a7, a8
    s32i    a7, a4, 0x18
    memw

    /* Fallback if sleep was rejected: wait for next BTN press then reboot */
.Lxpo_fb:
    movi    a10, 50
    call8   hal_delay_ms
    movi    a8, 0xFF
    beq     a5, a8, .Lxpo_fb
    mov     a10, a5
    call8   hal_gpio_read
    bnez    a10, .Lxpo_fb
    call8   hal_reboot
    j       .Lxpo_fb

.Lxpo_ret:
    retw.n
    .size hal_power_off, .-hal_power_off

/* ----------------------------------------------------------------------------
 * u32 hal_woke_from_low_batt(void)
 *   Returns 1 iff this ESP32-S3 boot came from our timed low-battery deep sleep
 *   timer wakeup (RTC_CNTL_STORE0 == "LBAT" AND WAKEUP_CAUSE bit 3 = TIMER).
 *   Always clears RTC_CNTL_STORE0 so a button press or reset boots normally.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_woke_from_low_batt, "ax", @progbits
    .align 4
    .global hal_woke_from_low_batt
    .type hal_woke_from_low_batt, @function
hal_woke_from_low_batt:
    entry   sp, 16
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Lwlb_no
1:
    movi    a4, RTC_CNTL_BASE
    l32i    a5, a4, RTC_CNTL_STORE0_OFF
    movi    a6, 0
    s32i    a6, a4, RTC_CNTL_STORE0_OFF
    memw
    movi    a6, LOW_BATT_RTC_MAGIC
    bne     a5, a6, .Lwlb_no
    l32i    a5, a4, RTC_CNTL_WAKEUP_CAUSE_OFF
    extui   a2, a5, 3, 1            /* bit 3 = RTC_TIMER_TRIG_EN */
    retw.n
.Lwlb_no:
    movi    a2, 0
    retw.n
    .size hal_woke_from_low_batt, .-hal_woke_from_low_batt

/* ----------------------------------------------------------------------------
 * u32 hal_deep_sleep_sec(u32 secs)
 *   Cuts ESP32-S3 board peripherals, arms BOTH EXT0 (BTN LOW) and RTC main
 *   timer wakeup for `secs` seconds (clamped 1..21600, ZERO muluh/quou/remu!),
 *   marks RTC_CNTL_STORE0="LBAT", shuts down all digital & analog domains, and
 *   enters true ESP32-S3 Deep Sleep (~10 uA).
 *   No-op (returns 1) under QEMU simulation (g_esp_sim_flash_ptr != 0).
 *   Register map: a4=MMIO, a5=btn_pin, a6=wakeup_ena, a7=secs, sp+0=ext0_en
 * ---------------------------------------------------------------------------- */
    .section .text.hal_deep_sleep_sec, "ax", @progbits
    .align 4
    .global hal_deep_sleep_sec
    .type hal_deep_sleep_sec, @function
hal_deep_sleep_sec:
    entry   sp, 48
    mov     a7, a2                  /* secs */
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Lxds_qemu
1:
    bnez    a7, 11f
    movi    a7, 1
11: movi    a8, 21600
    bltu    a7, a8, 12f
    mov     a7, a8
12:
    call8   hal_wdt_disable

    /* 1. Power off board peripherals & wait for BTN release */
    call8   _s3_sleep_power_down_board
    mov     a5, a10                 /* btn_pin (0..48 or 0xFF) */

    /* 2. Switch CPU to 40 MHz XTAL and latch RTC pad holds (NSS HIGH, FEM LOW) */
    movi    a4, g_s3_boost_depth
    movi    a6, 0
    s32i    a6, a4, 0
    call8   hal_cpu_set_xtal40
    call8   _s3_sleep_latch_holds

    /* 3. Configure EXT0 wake on BTN (RTC_GPIO0..21) LOW + TIMER wake (bit 18) */
    movi    a6, (1 << 18)           /* RTC_TIMER_TRIG_EN */
    movi    a8, 0
    s32i    a8, sp, 0               /* sp+0 = ext0_en = 0 */
    movi    a8, 22
    bgeu    a5, a8, .Lxds_timer

    movi    a4, SENS_SAR_BASE_CLK
    l32i    a9, a4, 0x104
    movi    a8, 0x80000000
    or      a9, a9, a8
    s32i    a9, a4, 0x104
    memw

    movi    a4, RTC_IO_PAD_BASE_CLK
    addx4   a4, a5, a4
    l32i    a9, a4, 0
    movi    a8, ~(1 << 28)
    and     a9, a9, a8
    movi    a8, ((1 << 27) | (1 << 19) | (1 << 13))
    or      a9, a9, a8
    s32i    a9, a4, 0

    movi    a4, RTC_IO_EXT_WAKEUP0_REG
    slli    a9, a5, 27
    s32i    a9, a4, 0

    movi    a4, RTC_CNTL_BASE
    l32i    a9, a4, 0x64
    movi    a8, ~(1 << 30)
    and     a9, a9, a8
    s32i    a9, a4, 0x64

    movi    a8, (1 << 15)           /* RTC_EXT0_TRIG_EN */
    or      a6, a6, a8
    movi    a8, 1
    s32i    a8, sp, 0               /* sp+0 = ext0_en = 1 */

.Lxds_timer:
    /* 4. Mark low-battery sleep in RTC_CNTL_STORE0 and latch 48-bit RTC counter */
    movi    a4, RTC_CNTL_BASE
    movi    a8, LOW_BATT_RTC_MAGIC
    s32i    a8, a4, RTC_CNTL_STORE0_OFF
    movi    a8, 0x80000000
    s32i    a8, a4, RTC_CNTL_TIME_UPDATE_OFF
    memw
    movi    a10, 1
    call8   hal_delay_ms

    /* Determine RTC_SLOW_CLK frequency from RTC_CNTL_CLK_CONF[31:30] */
    movi    a4, RTC_CNTL_BASE
    l32i    a8, a4, RTC_CNTL_CLK_CONF_OFF
    srli    a8, a8, 30
    bnez    a8, 21f
    movi    a9, 136000              /* RC_SLOW_CLK ~136 kHz */
    j       23f
21: movi    a9, 1
    bne     a8, a9, 22f
    movi    a9, 32768               /* XTAL32K */
    j       23f
22: movi    a9, 68359               /* 8MD256 */
23:
    mull    a9, a7, a9              /* delta_lo = secs * slow_hz (< 2^32) */

    l32i    a10, a4, RTC_CNTL_TIME_LOW0_OFF
    l32i    a11, a4, RTC_CNTL_TIME_HIGH0_OFF
    add     a12, a10, a9            /* target_lo */
    bgeu    a12, a10, 24f
    addi    a11, a11, 1             /* carry into high 16 bits */
24: movi    a8, 0xFFFF
    and     a11, a11, a8
    movi    a8, (1 << 16)           /* RTC_CNTL_MAIN_TIMER_ALARM_EN */
    or      a11, a11, a8
    s32i    a12, a4, RTC_CNTL_SLP_TIMER0_OFF
    s32i    a11, a4, RTC_CNTL_SLP_TIMER1_OFF
    s32i    a6, a4, 0x3C            /* RTC_CNTL_WAKEUP_STATE_REG */
    memw

    /* 5. Shut down all digital & analog sleep domains & trigger Deep Sleep */
    l32i    a10, sp, 0              /* ext0_en */
    call8   _s3_deep_sleep_prepare_domains

    movi    a4, RTC_CNTL_BASE
    movi    a8, 0
    s32i    a8, a4, 0x68
    movi    a8, -1
    s32i    a8, a4, 0x4C
    memw

    l32i    a9, a4, 0x18
    movi    a8, ~(1 << 31)
    and     a9, a9, a8
    s32i    a9, a4, 0x18
    memw
    movi    a8, (1 << 31)
    or      a9, a9, a8
    s32i    a9, a4, 0x18
    memw

    /* Fallback if sleep rejected: wait `secs` (or BTN) then return 0 */
    movi    a8, 1000
    mull    a7, a7, a8              /* target_ms */
    call8   hal_millis
    mov     a6, a10                 /* start_ms */
.Lxds_fb:
    movi    a10, 50
    call8   hal_delay_ms
    movi    a8, 0xFF
    beq     a5, a8, 25f
    mov     a10, a5
    call8   hal_gpio_read
    beqz    a10, .Lxds_qemu
25: call8   hal_millis
    sub     a10, a10, a6
    bltu    a10, a7, .Lxds_fb
    movi    a2, 0
    retw.n

.Lxds_qemu:
    movi    a2, 1
    retw.n
    .size hal_deep_sleep_sec, .-hal_deep_sleep_sec
