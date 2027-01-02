/* ============================================================================
 * MeshCore Pure Xtensa LX7 Assembly — ESP32-S3 Hardware I2C0 / I2C1 Master HAL
 * Uses I2C0 (0x60013000) @ 400 kHz XTAL on g_board_desc (BDESC_I2C_SDA / SCL)
 * and optional secondary I2C1 (0x60027000) @ 400 kHz XTAL on GPIO3 (SDA) /
 * GPIO4 (SCL) strictly on BOARD_HELTEC_V4 (V4.2 / V4.3 Expansion Kit / Qwiic;
 * NEVER on BOARD_HELTEC_V4_R8 or when piezo alert claims GPIO4).
 * Windowed ABI, dc232b + ESP32-S3 safe (ZERO muluh/mulsh/quou/remu/salt/saltu).
 *
 * Exports (unified mc_hal.h contract, 0=ok/ACK, non-zero=err/NACK):
 *   void hal_i2c0_hw_reset(void)
 *   u32  hal_i2c_set_bus(u32 bus)      (optional weak hook: 0=I2C0, 1=I2C1)
 *   void hal_i2c_init(void)
 *   u32  hal_i2c_probe(u32 addr)
 *   u32  hal_i2c_write(u32 addr, const u8 *tx, u32 len)
 *   u32  hal_i2c_read(u32 addr, u8 *rx, u32 len)
 *   u32  hal_i2c_write_read(u32 addr, const u8 *tx, u32 tl, u8 *rx, u32 rl)
 * ============================================================================ */

#include "meshcore_consts.inc"
#include "board_desc_consts.inc"

    .weak g_board_desc
    .weak g_esp_sim_flash_ptr

.equ I2C0_BASE,                 0x60013000
.equ I2C1_BASE,                 0x60027000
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
.equ I2C_COMD4_OFF,             0x68
.equ I2C_COMD5_OFF,             0x6C
.equ I2C_COMD6_OFF,             0x70
.equ I2C_COMD7_OFF,             0x74
.equ I2C_SCL_ST_TO_OFF,         0x78
.equ I2C_SCL_MAIN_ST_TO_OFF,    0x7C
.equ I2C_SCL_SP_CONF_OFF,       0x80

/* ESP32-S3 I2C_CTR_REG: ARBITRATION_EN(9)|CLK_EN(8)|MS_MODE(4)|RX_FULL_ACK_LEVEL(3)|
 * SCL_FORCE_OUT(1)=1 (open-drain)|SDA_FORCE_OUT(0)=1 (open-drain). */
.equ I2C_CTR_MASTER_VAL,        0x031B
/* ESP32-S3 I2C_COMD opcodes (bits 13:11): WRITE=1, STOP=2, READ=3, RSTART=6 */
.equ I2C_CMD_RSTART,            0x3000  /* (6 << 11) */
.equ I2C_CMD_WRITE_ACK,         0x0900  /* (1 << 11) | (1 << 8) */
.equ I2C_CMD_STOP,              0x1000  /* (2 << 11) */
.equ I2C_CMD_RD_ACK,            0x1800  /* (3 << 11) */
.equ I2C_CMD_RD_NACK,           0x1C01  /* (3 << 11) | (1 << 10) | 1 */
/* ESP32-S3 I2C_INT_RAW masks:
 *   DONE  = TRANS_COMPLETE(7)|NACK(10)|TO(8)|ARB(5)|SCL_ST_TO(13)|SCL_MAIN_ST_TO(14)
 *   FAULT = TO(8)|ARB(5)|SCL_ST_TO(13)|SCL_MAIN_ST_TO(14) (excludes normal NACK bit 10) */
.equ I2C_INT_DONE_MASK,         0x65A0
.equ I2C_INT_FAULT_MASK,        0x6120

.equ GPIO_BASE,                 0x60004000
.equ IO_MUX_BASE,               0x60009000
.equ SYSTEM_BASE,               0x600C0000
.equ SIG_I2C0_SCL,              89
.equ SIG_I2C0_SDA,              90
.equ SIG_I2C1_SCL,              91
.equ SIG_I2C1_SDA,              92
.equ SIG_GPIO_OUT_SIMPLE,       256
.equ I2C1_SDA_PIN,              3
.equ I2C1_SCL_PIN,              4

    .bss
    .align 4
g_s3_i2c_bus:
    .space 4                        /* 0 = I2C0 (default), 1 = I2C1 (Heltec V4 GPIO3/4) */

/* ----------------------------------------------------------------------------
 * Internal helper: _s3_i2c_half_delay(void)
 *   ~10..25 us bounded spin for 100 kHz-safe I2C bus-clear & STOP timing.
 * ---------------------------------------------------------------------------- */
    .section .text._s3_i2c_half_delay, "ax", @progbits
    .align 4
    .type _s3_i2c_half_delay, @function
_s3_i2c_half_delay:
    entry   sp, 16
    movi    a8, 800
1:  addi    a8, a8, -1
    bnez    a8, 1b
    retw.n
    .size _s3_i2c_half_delay, .-_s3_i2c_half_delay

/* ----------------------------------------------------------------------------
 * Internal helper: void _s3_i2c_hw_reset(u32 bus_idx)
 *   ESP32-S3 silicon lacks reliable I2C_CTR.FSM_RST and SCL_RST_SLV_EN
 *   completion status (esp-hal has_hw_bus_clear=false). Reset the I2C
 *   peripheral via SYSTEM_PERIP_RST_EN0 (bit 7 = I2C0, bit 18 = I2C1),
 *   run open-drain 9-clock SCL recovery followed by a clean I2C STOP
 *   (SDA LOW->HIGH while SCL HIGH), reconnect GPIO Matrix outputs, and
 *   restore 400 kHz XTAL master timings.
 *   Register map: a2=bus_idx, a4=I2C_BASE, a5=scl_pin, a6=sda_pin, a7=loop_cnt
 * ---------------------------------------------------------------------------- */
    .section .text._s3_i2c_hw_reset, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_i2c_hw_reset, @function
_s3_i2c_hw_reset:
    entry   sp, 32

    /* Select controller base & SYSTEM_PERIP_CLK/RST bit */
    movi    a4, I2C0_BASE
    movi    a9, (1 << 7)            /* SYSTEM_I2C_EXT0_CLK_EN / RST */
    beqz    a2, .Lrst_sys
    movi    a4, I2C1_BASE
    movi    a9, (1 << 18)           /* SYSTEM_I2C_EXT1_CLK_EN / RST */
.Lrst_sys:
    movi    a8, SYSTEM_BASE
    l32i    a10, a8, 0x18
    or      a10, a10, a9
    s32i    a10, a8, 0x18
    l32i    a10, a8, 0x20
    or      a10, a10, a9
    s32i    a10, a8, 0x20
    memw
    movi    a11, -1
    xor     a9, a9, a11
    and     a10, a10, a9
    s32i    a10, a8, 0x20
    memw

    /* Skip pin bit-bang under QEMU simulation */
    movi    a8, g_esp_sim_flash_ptr
    beqz    a8, 1f
    l32i    a8, a8, 0
    bnez    a8, .Lrst_cfg
1:
    /* Resolve SCL/SDA pin numbers for bus_idx */
    bnez    a2, .Lrst_pins1
    movi    a8, g_board_desc
    beqz    a8, .Lrst_cfg
    l8ui    a5, a8, BDESC_I2C_SCL
    l8ui    a6, a8, BDESC_I2C_SDA
    j       .Lrst_chk_pins
.Lrst_pins1:
    movi    a5, I2C1_SCL_PIN
    movi    a6, I2C1_SDA_PIN
.Lrst_chk_pins:
    movi    a8, 49
    bgeu    a5, a8, .Lrst_cfg
    bgeu    a6, a8, .Lrst_cfg

    /* Disconnect I2C peripheral outputs (open-drain PAD_DRIVER + WPU stay active),
     * clock 9 SCL pulses to release any wedged slave, then emit a clean STOP. */
    mov     a10, a6
    movi    a11, 1
    call8   hal_gpio_write          /* SDA = released HIGH */
    mov     a10, a5
    movi    a11, 1
    call8   hal_gpio_write          /* SCL = released HIGH */

    movi    a8, GPIO_BASE + 0x0554
    movi    a10, SIG_GPIO_OUT_SIMPLE
    addx4   a9, a5, a8
    s32i    a10, a9, 0
    addx4   a9, a6, a8
    s32i    a10, a9, 0
    memw
    call8   _s3_i2c_half_delay

    movi    a7, 9
.Lrst_clk_lp:
    mov     a10, a5
    movi    a11, 0
    call8   hal_gpio_write          /* SCL LOW */
    call8   _s3_i2c_half_delay
    mov     a10, a5
    movi    a11, 1
    call8   hal_gpio_write          /* SCL HIGH */
    call8   _s3_i2c_half_delay
    addi    a7, a7, -1
    bnez    a7, .Lrst_clk_lp

    /* Trailing I2C STOP: SCL LOW -> SDA LOW -> SCL HIGH -> SDA HIGH */
    mov     a10, a5
    movi    a11, 0
    call8   hal_gpio_write
    call8   _s3_i2c_half_delay
    mov     a10, a6
    movi    a11, 0
    call8   hal_gpio_write
    call8   _s3_i2c_half_delay
    mov     a10, a5
    movi    a11, 1
    call8   hal_gpio_write
    call8   _s3_i2c_half_delay
    mov     a10, a6
    movi    a11, 1
    call8   hal_gpio_write
    call8   _s3_i2c_half_delay

    /* Reconnect peripheral outputs to SCL / SDA */
    movi    a10, SIG_I2C0_SCL
    movi    a11, SIG_I2C0_SDA
    beqz    a2, 2f
    movi    a10, SIG_I2C1_SCL
    movi    a11, SIG_I2C1_SDA
2:  movi    a8, GPIO_BASE + 0x0554
    addx4   a9, a5, a8
    s32i    a10, a9, 0
    addx4   a9, a6, a8
    s32i    a11, a9, 0
    memw

.Lrst_cfg:
    /* Configure I2C master @ 400 kHz (40 MHz XTAL -> half_cycle = 50, esp-hal v3 timings) */
    movi    a8, I2C_CTR_MASTER_VAL
    s32i    a8, a4, I2C_CTR_OFF
    movi    a8, 0x0377              /* SCL_FILTER_EN | SDA_FILTER_EN | thres=7 */
    s32i    a8, a4, I2C_FILTER_CFG_OFF
    movi    a8, 0x00200000          /* SCLK_ACTIVE=1, SCLK_SEL=0 (40MHz XTAL), div=1 */
    s32i    a8, a4, I2C_CLK_CONF_OFF
    movi    a8, 49                  /* scl_low_period = half_cycle - 1 */
    s32i    a8, a4, I2C_SCL_LOW_OFF
    movi    a8, (23 << 9) | 27      /* scl_wait_high=23, scl_high=27 */
    s32i    a8, a4, I2C_SCL_HIGH_OFF
    movi    a8, 11                  /* sda_hold = 50/4 - 1 */
    s32i    a8, a4, I2C_SDA_HOLD_OFF
    movi    a8, 24                  /* sda_sample = 50/2 - 1 */
    s32i    a8, a4, I2C_SDA_SAMPLE_OFF
    movi    a8, 49                  /* start/rstart/stop setup & hold = half_cycle - 1 */
    s32i    a8, a4, I2C_SCL_START_OFF
    s32i    a8, a4, I2C_SCL_RSTART_OFF
    s32i    a8, a4, I2C_SCL_STOP_HOLD_OFF
    s32i    a8, a4, I2C_SCL_STOP_SETUP_OFF
    movi    a8, 0x32                /* TIME_OUT_EN(5)=1, TIME_OUT_VALUE=18 -> 2^18/40MHz = 6.55 ms */
    s32i    a8, a4, I2C_TO_OFF
    movi    a8, 23                  /* SCL_ST_TO <= 23, SCL_MAIN_ST_TO <= 23 */
    s32i    a8, a4, I2C_SCL_ST_TO_OFF
    s32i    a8, a4, I2C_SCL_MAIN_ST_TO_OFF
    movi    a8, 0x4101              /* FIFO_PRT_EN=1, NONFIFO_EN=0 */
    s32i    a8, a4, I2C_FIFO_CONF_OFF
    movi    a8, -1
    s32i    a8, a4, I2C_INT_CLR_OFF
    movi    a8, I2C_CTR_MASTER_VAL | (1 << 11)
    s32i    a8, a4, I2C_CTR_OFF     /* CONF_UPGATE */
    memw
    retw.n
    .size _s3_i2c_hw_reset, .-_s3_i2c_hw_reset

/* ----------------------------------------------------------------------------
 * void hal_i2c0_hw_reset(void)
 *   Public I2C0 reset entry point (used by i2c_display.S for OLED I2C0).
 * ---------------------------------------------------------------------------- */
    .section .text.hal_i2c0_hw_reset, "ax", @progbits
    .align 4
    .global hal_i2c0_hw_reset
    .type hal_i2c0_hw_reset, @function
hal_i2c0_hw_reset:
    entry   sp, 32
    movi    a10, 0
    call8   _s3_i2c_hw_reset
    retw.n
    .size hal_i2c0_hw_reset, .-hal_i2c0_hw_reset

/* ----------------------------------------------------------------------------
 * Internal helpers: _s3_i2c_has_bus, _s3_i2c_prep, _s3_i2c_run
 * ---------------------------------------------------------------------------- */
    .section .text._s3_i2c_has_bus, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_i2c_has_bus, @function
_s3_i2c_has_bus:
    entry   sp, 16
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, .Lhb_bd
    l32i    a5, a4, 0
    bnez    a5, .Lhb_no
.Lhb_bd:
    movi    a4, g_board_desc
    beqz    a4, .Lhb_no
    movi    a5, g_s3_i2c_bus
    l32i    a5, a5, 0
    bnez    a5, .Lhb_bus1
    l8ui    a5, a4, BDESC_I2C_SDA
    l8ui    a6, a4, BDESC_I2C_SCL
    movi    a7, 49
    bgeu    a5, a7, .Lhb_no
    bgeu    a6, a7, .Lhb_no
    movi    a2, 1
    retw.n
.Lhb_bus1:
    /* Secondary I2C1 (GPIO3/4) is ONLY available on Heltec V4 (V4.2 / V4.3).
     * NEVER enabled on Heltec V4 R8 (GPIO4 = TFT buzzer) or any other board. */
    movi    a6, 1
    bne     a5, a6, .Lhb_no
    l8ui    a5, a4, BDESC_BOARD_ID
    movi    a6, BOARD_HELTEC_V4
    bne     a5, a6, .Lhb_no
    movi    a2, 1
    retw.n
.Lhb_no:
    movi    a2, 0
    retw.n
    .size _s3_i2c_has_bus, .-_s3_i2c_has_bus

/* ----------------------------------------------------------------------------
 * u32 hal_i2c_set_bus(u32 bus) -> 1 if bus is valid & selected, 0 otherwise
 *   Selects active I2C master bus (0=I2C0 primary, 1=I2C1 Heltec V4 GPIO3/4).
 *   On failure, safely reverts active bus to 0 (I2C0).
 * ---------------------------------------------------------------------------- */
    .section .text.hal_i2c_set_bus, "ax", @progbits
    .align 4
    .literal_position
    .global hal_i2c_set_bus
    .type hal_i2c_set_bus, @function
hal_i2c_set_bus:
    entry   sp, 32
    movi    a4, g_s3_i2c_bus
    movi    a5, 2
    bgeu    a2, a5, .Lsb_fail
    s32i    a2, a4, 0
    call8   _s3_i2c_has_bus
    bnez    a10, .Lsb_ok
.Lsb_fail:
    movi    a5, 0
    s32i    a5, a4, 0
    movi    a2, 0
    retw.n
.Lsb_ok:
    movi    a2, 1
    retw.n
    .size hal_i2c_set_bus, .-hal_i2c_set_bus

    .section .text._s3_i2c_prep, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_i2c_prep, @function
_s3_i2c_prep:
    entry   sp, 16
    movi    a4, I2C0_BASE
    movi    a5, g_s3_i2c_bus
    l32i    a5, a5, 0
    beqz    a5, 1f
    movi    a4, I2C1_BASE
1:  movi    a5, -1
    s32i    a5, a4, I2C_INT_CLR_OFF
    movi    a5, 0x7101
    s32i    a5, a4, I2C_FIFO_CONF_OFF
    memw
    movi    a5, 0x4101
    s32i    a5, a4, I2C_FIFO_CONF_OFF
    movi    a5, I2C_CTR_MASTER_VAL | (1 << 11)
    s32i    a5, a4, I2C_CTR_OFF
    memw
    movi    a5, 0
    s32i    a5, a4, I2C_COMD0_OFF
    s32i    a5, a4, I2C_COMD1_OFF
    s32i    a5, a4, I2C_COMD2_OFF
    s32i    a5, a4, I2C_COMD3_OFF
    s32i    a5, a4, I2C_COMD4_OFF
    s32i    a5, a4, I2C_COMD5_OFF
    s32i    a5, a4, I2C_COMD6_OFF
    s32i    a5, a4, I2C_COMD7_OFF
    retw.n
    .size _s3_i2c_prep, .-_s3_i2c_prep

    .section .text._s3_i2c_run, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_i2c_run, @function
_s3_i2c_run:
    entry   sp, 32
    movi    a6, g_s3_i2c_bus
    l32i    a6, a6, 0               /* a6 = bus_idx (preserved across call8) */
    movi    a4, I2C0_BASE
    beqz    a6, 1f
    movi    a4, I2C1_BASE
1:  movi    a5, -1
    s32i    a5, a4, I2C_INT_CLR_OFF
    movi    a5, I2C_CTR_MASTER_VAL | (1 << 11)
    s32i    a5, a4, I2C_CTR_OFF     /* CONF_UPGATE */
    memw
    movi    a5, I2C_CTR_MASTER_VAL | (1 << 5)
    s32i    a5, a4, I2C_CTR_OFF     /* TRANS_START */
    memw
    movi    a5, 200000
    movi    a9, I2C_INT_DONE_MASK
.Lrun_wait:
    l32i    a7, a4, I2C_INT_RAW_OFF
    and     a8, a7, a9
    bnez    a8, .Lrun_chk
    addi    a5, a5, -1
    bnez    a5, .Lrun_wait
    j       .Lrun_fault

.Lrun_chk:
    /* Distinguish real bus faults (timeout/arb/SCL-stuck) from ordinary NACK (bit 10) */
    movi    a9, I2C_INT_FAULT_MASK
    and     a8, a7, a9
    bnez    a8, .Lrun_fault
    bbci    a7, 10, .Lrun_ok

    /* Ordinary NACK only: wait briefly for HW STOP (BUS_BUSY bit 4 == 0), then
     * ONLY clear interrupts and reset TX/RX FIFOs (NO hal_i2c0_hw_reset()!). */
    movi    a5, 5000
.Lrun_nack_idle:
    l32i    a8, a4, I2C_SR_OFF
    bbci    a8, 4, .Lrun_nack_clr
    addi    a5, a5, -1
    bnez    a5, .Lrun_nack_idle
    j       .Lrun_fault             /* bus stayed busy after NACK -> real fault */

.Lrun_nack_clr:
    movi    a8, -1
    s32i    a8, a4, I2C_INT_CLR_OFF
    movi    a8, 0x7101
    s32i    a8, a4, I2C_FIFO_CONF_OFF
    memw
    movi    a8, 0x4101
    s32i    a8, a4, I2C_FIFO_CONF_OFF
    movi    a8, I2C_CTR_MASTER_VAL | (1 << 11)
    s32i    a8, a4, I2C_CTR_OFF     /* CONF_UPGATE */
    memw
    movi    a2, 1
    retw.n

.Lrun_ok:
    movi    a2, 0
    retw.n

.Lrun_fault:
    mov     a10, a6
    call8   _s3_i2c_hw_reset
    movi    a2, 1
    retw.n
    .size _s3_i2c_run, .-_s3_i2c_run

/* ----------------------------------------------------------------------------
 * void hal_i2c_init(void)
 *   Routes active bus (I2C0 from g_board_desc, or I2C1 GPIO3/4 on Heltec V4)
 *   if not already routed and initializes master @ 400 kHz XTAL.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_i2c_init, "ax", @progbits
    .align 4
    .literal_position
    .global hal_i2c_init
    .type hal_i2c_init, @function
hal_i2c_init:
    entry   sp, 32
    call8   _s3_i2c_has_bus
    beqz    a10, .Ls3_init_done

    movi    a5, g_s3_i2c_bus
    l32i    a5, a5, 0               /* a5 = bus_idx (0 or 1) */
    bnez    a5, .Ls3_init_bus1
    movi    a4, g_board_desc
    l8ui    a6, a4, BDESC_I2C_SCL
    l8ui    a7, a4, BDESC_I2C_SDA
    movi    a10, SIG_I2C0_SCL
    movi    a11, SIG_I2C0_SDA
    j       .Ls3_init_chk
.Ls3_init_bus1:
    movi    a6, I2C1_SCL_PIN
    movi    a7, I2C1_SDA_PIN
    movi    a10, SIG_I2C1_SCL
    movi    a11, SIG_I2C1_SDA

.Ls3_init_chk:
    /* If SCL & SDA are already routed to this I2C peripheral, skip re-init */
    movi    a8, GPIO_BASE + 0x0554
    addx4   a9, a6, a8
    l32i    a9, a9, 0
    extui   a9, a9, 0, 9
    bne     a9, a10, .Ls3_do_init
    addx4   a9, a7, a8
    l32i    a9, a9, 0
    extui   a9, a9, 0, 9
    beq     a9, a11, .Ls3_init_done

.Ls3_do_init:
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

    /* IO_MUX: MCU_SEL=1 | FUN_DRV=2 | FUN_IE=1 | FUN_WPU=1 (0x1B00) */
    movi    a8, IO_MUX_BASE + 4
    movi    a10, 0x1B00
    addx4   a9, a6, a8
    s32i    a10, a9, 0
    addx4   a9, a7, a8
    s32i    a10, a9, 0

    /* Open-drain PAD_DRIVER = bit 2 in GPIO_PINn */
    movi    a8, GPIO_BASE + 0x74
    movi    a10, 4
    addx4   a9, a6, a8
    s32i    a10, a9, 0
    addx4   a9, a7, a8
    s32i    a10, a9, 0

    /* GPIO_FUNC_IN_SEL_CFG (SEL=bit 7 | pin) & GPIO_FUNC_OUT_SEL_CFG */
    bnez    a5, .Ls3_route1
    movi    a8, GPIO_BASE + 0x0154 + (SIG_I2C0_SCL * 4)
    movi    a10, (1 << 7)
    or      a10, a10, a6
    s32i    a10, a8, 0
    movi    a8, GPIO_BASE + 0x0154 + (SIG_I2C0_SDA * 4)
    movi    a10, (1 << 7)
    or      a10, a10, a7
    s32i    a10, a8, 0
    movi    a8, GPIO_BASE + 0x0554
    addx4   a9, a6, a8
    movi    a10, SIG_I2C0_SCL
    s32i    a10, a9, 0
    addx4   a9, a7, a8
    movi    a10, SIG_I2C0_SDA
    s32i    a10, a9, 0
    j       .Ls3_init_rst

.Ls3_route1:
    movi    a8, GPIO_BASE + 0x0154 + (SIG_I2C1_SCL * 4)
    movi    a10, (1 << 7)
    or      a10, a10, a6
    s32i    a10, a8, 0
    movi    a8, GPIO_BASE + 0x0154 + (SIG_I2C1_SDA * 4)
    movi    a10, (1 << 7)
    or      a10, a10, a7
    s32i    a10, a8, 0
    movi    a8, GPIO_BASE + 0x0554
    addx4   a9, a6, a8
    movi    a10, SIG_I2C1_SCL
    s32i    a10, a9, 0
    addx4   a9, a7, a8
    movi    a10, SIG_I2C1_SDA
    s32i    a10, a9, 0

.Ls3_init_rst:
    memw
    mov     a10, a5
    call8   _s3_i2c_hw_reset
.Ls3_init_done:
    retw.n
    .size hal_i2c_init, .-hal_i2c_init

/* ----------------------------------------------------------------------------
 * u32 hal_i2c_write(u32 addr, const u8 *tx, u32 len) -> 0=ok, 1=err
 * ---------------------------------------------------------------------------- */
    .section .text.hal_i2c_write, "ax", @progbits
    .align 4
    .literal_position
    .global hal_i2c_write
    .type hal_i2c_write, @function
hal_i2c_write:
    entry   sp, 32
    movi    a5, 31
    bgeu    a4, a5, .Ls3_w_err
    call8   _s3_i2c_has_bus
    beqz    a10, .Ls3_w_err
    call8   _s3_i2c_prep

    movi    a5, I2C0_BASE
    movi    a6, g_s3_i2c_bus
    l32i    a6, a6, 0
    beqz    a6, 1f
    movi    a5, I2C1_BASE
1:  slli    a6, a2, 1
    s32i    a6, a5, I2C_DATA_OFF
    mov     a6, a3
    mov     a7, a4
.Ls3_w_push:
    beqz    a7, .Ls3_w_cmd
    l8ui    a8, a6, 0
    s32i    a8, a5, I2C_DATA_OFF
    addi    a6, a6, 1
    addi    a7, a7, -1
    j       .Ls3_w_push

.Ls3_w_cmd:
    movi    a6, I2C_CMD_RSTART
    s32i    a6, a5, I2C_COMD0_OFF
    addi    a6, a4, 1
    movi    a7, I2C_CMD_WRITE_ACK
    or      a6, a6, a7
    s32i    a6, a5, I2C_COMD1_OFF
    movi    a6, I2C_CMD_STOP
    s32i    a6, a5, I2C_COMD2_OFF

    call8   _s3_i2c_run
    mov     a2, a10
    retw.n
.Ls3_w_err:
    movi    a2, 1
    retw.n
    .size hal_i2c_write, .-hal_i2c_write

/* ----------------------------------------------------------------------------
 * u32 hal_i2c_probe(u32 addr) -> 0=ACK, 1=NACK, 2=stuck bus (SDA or SCL LOW)
 *   Performs a 0-byte address-only probe (START + addr<<1 WRITE + STOP) so
 *   scanning does not send bogus payload bytes (e.g. 0x00) to OLED 0x3C.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_i2c_probe, "ax", @progbits
    .align 4
    .literal_position
    .global hal_i2c_probe
    .type hal_i2c_probe, @function
hal_i2c_probe:
    entry   sp, 32
    call8   _s3_i2c_has_bus
    beqz    a10, .Ls3_pr_nack

    movi    a7, g_s3_i2c_bus
    l32i    a7, a7, 0               /* a7 = bus_idx */
    bnez    a7, .Ls3_pr_p1
    movi    a6, g_board_desc
    l8ui    a4, a6, BDESC_I2C_SDA
    l8ui    a5, a6, BDESC_I2C_SCL
    j       .Ls3_pr_idle
.Ls3_pr_p1:
    movi    a4, I2C1_SDA_PIN
    movi    a5, I2C1_SCL_PIN

.Ls3_pr_idle:
    /* Check bus idle HIGH; if SDA or SCL is LOW, try one 9-clock+STOP recovery */
    mov     a10, a4
    call8   hal_gpio_read
    beqz    a10, .Ls3_pr_rec
    mov     a10, a5
    call8   hal_gpio_read
    bnez    a10, .Ls3_pr_go
.Ls3_pr_rec:
    mov     a10, a7
    call8   _s3_i2c_hw_reset
    mov     a10, a4
    call8   hal_gpio_read
    beqz    a10, .Ls3_pr_stuck
    mov     a10, a5
    call8   hal_gpio_read
    beqz    a10, .Ls3_pr_stuck

.Ls3_pr_go:
    /* 0-byte address-only probe (START + (addr<<1) WRITE + STOP) */
    mov     a10, a2
    movi    a11, 0
    movi    a12, 0
    call8   hal_i2c_write
    beqz    a10, .Ls3_pr_ack

    /* Distinguish NACK from a bus pulled low during transfer */
    mov     a10, a4
    call8   hal_gpio_read
    beqz    a10, .Ls3_pr_stuck
    mov     a10, a5
    call8   hal_gpio_read
    beqz    a10, .Ls3_pr_stuck
.Ls3_pr_nack:
    movi    a2, 1
    retw.n
.Ls3_pr_ack:
    movi    a2, 0
    retw.n
.Ls3_pr_stuck:
    movi    a2, 2
    retw.n
    .size hal_i2c_probe, .-hal_i2c_probe

/* ----------------------------------------------------------------------------
 * u32 hal_i2c_read(u32 addr, u8 *rx, u32 len) -> 0=ok, 1=err
 * ---------------------------------------------------------------------------- */
    .section .text.hal_i2c_read, "ax", @progbits
    .align 4
    .literal_position
    .global hal_i2c_read
    .type hal_i2c_read, @function
hal_i2c_read:
    entry   sp, 32
    beqz    a4, .Ls3_r_err
    movi    a5, 31
    bgeu    a4, a5, .Ls3_r_err
    call8   _s3_i2c_has_bus
    beqz    a10, .Ls3_r_err
    call8   _s3_i2c_prep

    movi    a5, I2C0_BASE
    movi    a6, g_s3_i2c_bus
    l32i    a6, a6, 0
    beqz    a6, 1f
    movi    a5, I2C1_BASE
1:  slli    a6, a2, 1
    addi    a6, a6, 1
    s32i    a6, a5, I2C_DATA_OFF

    movi    a6, I2C_CMD_RSTART
    s32i    a6, a5, I2C_COMD0_OFF
    movi    a6, I2C_CMD_WRITE_ACK | 1
    s32i    a6, a5, I2C_COMD1_OFF
    movi    a6, 1
    beq     a4, a6, .Ls3_r_one
    addi    a6, a4, -1
    movi    a7, I2C_CMD_RD_ACK
    or      a6, a6, a7
    s32i    a6, a5, I2C_COMD2_OFF
    movi    a6, I2C_CMD_RD_NACK
    s32i    a6, a5, I2C_COMD3_OFF
    movi    a6, I2C_CMD_STOP
    s32i    a6, a5, I2C_COMD4_OFF
    j       .Ls3_r_go
.Ls3_r_one:
    movi    a6, I2C_CMD_RD_NACK
    s32i    a6, a5, I2C_COMD2_OFF
    movi    a6, I2C_CMD_STOP
    s32i    a6, a5, I2C_COMD3_OFF

.Ls3_r_go:
    call8   _s3_i2c_run
    bnez    a10, .Ls3_r_err
    mov     a6, a3
    mov     a7, a4
.Ls3_r_pop:
    l32i    a8, a5, I2C_DATA_OFF
    s8i     a8, a6, 0
    addi    a6, a6, 1
    addi    a7, a7, -1
    bnez    a7, .Ls3_r_pop
    movi    a2, 0
    retw.n
.Ls3_r_err:
    movi    a2, 1
    retw.n
    .size hal_i2c_read, .-hal_i2c_read

/* ----------------------------------------------------------------------------
 * u32 hal_i2c_write_read(u32 addr, const u8 *tx, u32 tl, u8 *rx, u32 rl) -> 0=ok, 1=err
 * ---------------------------------------------------------------------------- */
    .section .text.hal_i2c_write_read, "ax", @progbits
    .align 4
    .literal_position
    .global hal_i2c_write_read
    .type hal_i2c_write_read, @function
hal_i2c_write_read:
    entry   sp, 32
    beqz    a4, .Ls3_wr_err
    beqz    a6, .Ls3_wr_err
    movi    a7, 29
    bgeu    a4, a7, .Ls3_wr_err
    bgeu    a6, a7, .Ls3_wr_err
    call8   _s3_i2c_has_bus
    beqz    a10, .Ls3_wr_err
    call8   _s3_i2c_prep

    movi    a7, I2C0_BASE
    movi    a8, g_s3_i2c_bus
    l32i    a8, a8, 0
    beqz    a8, 1f
    movi    a7, I2C1_BASE
1:  slli    a8, a2, 1
    s32i    a8, a7, I2C_DATA_OFF
    mov     a8, a3
    mov     a9, a4
.Ls3_wr_tx:
    l8ui    a10, a8, 0
    s32i    a10, a7, I2C_DATA_OFF
    addi    a8, a8, 1
    addi    a9, a9, -1
    bnez    a9, .Ls3_wr_tx
    slli    a8, a2, 1
    addi    a8, a8, 1
    s32i    a8, a7, I2C_DATA_OFF

    movi    a8, I2C_CMD_RSTART
    s32i    a8, a7, I2C_COMD0_OFF
    addi    a8, a4, 1
    movi    a9, I2C_CMD_WRITE_ACK
    or      a8, a8, a9
    s32i    a8, a7, I2C_COMD1_OFF
    movi    a8, I2C_CMD_RSTART
    s32i    a8, a7, I2C_COMD2_OFF
    movi    a8, I2C_CMD_WRITE_ACK | 1
    s32i    a8, a7, I2C_COMD3_OFF

    movi    a8, 1
    beq     a6, a8, .Ls3_wr_one
    addi    a8, a6, -1
    movi    a9, I2C_CMD_RD_ACK
    or      a8, a8, a9
    s32i    a8, a7, I2C_COMD4_OFF
    movi    a8, I2C_CMD_RD_NACK
    s32i    a8, a7, I2C_COMD5_OFF
    movi    a8, I2C_CMD_STOP
    s32i    a8, a7, I2C_COMD6_OFF
    j       .Ls3_wr_go
.Ls3_wr_one:
    movi    a8, I2C_CMD_RD_NACK
    s32i    a8, a7, I2C_COMD4_OFF
    movi    a8, I2C_CMD_STOP
    s32i    a8, a7, I2C_COMD5_OFF

.Ls3_wr_go:
    call8   _s3_i2c_run
    bnez    a10, .Ls3_wr_err
    mov     a8, a5
    mov     a9, a6
.Ls3_wr_rx:
    l32i    a10, a7, I2C_DATA_OFF
    s8i     a10, a8, 0
    addi    a8, a8, 1
    addi    a9, a9, -1
    bnez    a9, .Ls3_wr_rx
    movi    a2, 0
    retw.n
.Ls3_wr_err:
    movi    a2, 1
    retw.n
    .size hal_i2c_write_read, .-hal_i2c_write_read
