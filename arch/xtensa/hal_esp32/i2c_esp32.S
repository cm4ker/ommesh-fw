/* ============================================================================
 * MeshCore Pure Xtensa LX6 Assembly — Classic ESP32 I2C0 Master & IP5306 HAL
 *
 * Registers verified against ESP-IDF components/soc/esp32/register/soc/i2c_reg.h:
 *   DPORT          = 0x3FF00000 (PERIP_CLK_EN +0x0C0, PERIP_RST_EN +0x0C4, I2C0=BIT(7))
 *   I2C0_BASE      = 0x3FF53000
 *   I2C0_DATA_APB  = 0x6001301C  (MANDATORY APB alias for classic ESP32 I2C FIFO!)
 *   GPIO_BASE      = 0x3FF44000  (PIN0 +0x88, FUNC_IN_SEL +0x130, FUNC_OUT_SEL +0x530)
 *   SIG_I2C0_SCL   = 29, SIG_I2C0_SDA = 30
 *
 * Classic ESP32 I2C_COMD opcodes (bits 13:11):
 *   0=RSTART (0x0000), 1=WRITE (0x0800), 2=READ (0x1000), 3=STOP (0x1800)
 *
 * Exports (unified mc_hal.h contract, 0=ok/ACK, 1=NACK/err, 2=timeout):
 *   void hal_i2c_init(void)
 *   u32  hal_i2c_probe(u32 addr)
 *   u32  hal_i2c_write(u32 addr, const u8 *tx, u32 len)
 *   u32  hal_i2c_read(u32 addr, u8 *rx, u32 len)
 *   u32  hal_i2c_write_read(u32 addr, const u8 *tx, u32 tl, u8 *rx, u32 rl)
 *
 * Plus M5Stack Core Basic IP5306 (0x75) PMIC helpers:
 *   void esp32_ip5306_init(void)
 *   u32  esp32_ip5306_read_batt_mv(void)
 *   u32  esp32_ip5306_is_charging(void)
 *
 * Windowed ABI, dc232b + ESP32 LX6 safe (ZERO muluh/mulsh/quou/remu/salt).
 * ============================================================================ */

#include "board_desc_consts.inc"

    .weak g_board_desc
    .weak g_esp_sim_flash_ptr

.equ DPORT_PERIP_CLK_EN_REG,    0x3FF000C0
.equ DPORT_PERIP_RST_EN_REG,    0x3FF000C4
.equ DPORT_I2C0_BIT,            (1 << 7)

.equ I2C0_BASE,                 0x3FF53000
.equ I2C0_DATA_APB,             0x6001301C
.equ I2C_SCL_LOW_OFF,           0x00
.equ I2C_CTR_OFF,               0x04
.equ I2C_SR_OFF,                0x08
.equ I2C_TO_OFF,                0x0C
.equ I2C_FIFO_CONF_OFF,         0x18
.equ I2C_INT_RAW_OFF,           0x20
.equ I2C_INT_CLR_OFF,           0x24
.equ I2C_SDA_HOLD_OFF,          0x30
.equ I2C_SDA_SAMPLE_OFF,        0x34
.equ I2C_SCL_HIGH_OFF,          0x38
.equ I2C_SCL_START_OFF,         0x40
.equ I2C_SCL_RSTART_OFF,        0x44
.equ I2C_SCL_STOP_HOLD_OFF,     0x48
.equ I2C_SCL_STOP_SETUP_OFF,    0x4C
.equ I2C_SCL_FILTER_OFF,        0x50
.equ I2C_SDA_FILTER_OFF,        0x54
.equ I2C_COMD0_OFF,             0x58
.equ I2C_COMD1_OFF,             0x5C
.equ I2C_COMD2_OFF,             0x60
.equ I2C_COMD3_OFF,             0x64
.equ I2C_COMD4_OFF,             0x68
.equ I2C_COMD5_OFF,             0x6C
.equ I2C_COMD6_OFF,             0x70

/* Classic ESP32 I2C_CTR: CLK_EN(8) | MS_MODE(4) | SCL_FORCE_OUT(1) | SDA_FORCE_OUT(0) */
.equ I2C_CTR_MASTER,            0x0113
.equ I2C_CTR_START,             0x0133  /* | TRANS_START(5) */

/* Classic ESP32 I2C_COMD opcodes (bits 13:11) */
.equ I2C_CMD_RSTART,            0x0000  /* op 0 */
.equ I2C_CMD_WRITE_ACK,         0x0900  /* op 1 | ack_check_en(8) */
.equ I2C_CMD_READ_ACK,          0x1000  /* op 2 | ack_val=0 */
.equ I2C_CMD_READ_NACK,         0x1401  /* op 2 | ack_val=1(10) | len=1 */
.equ I2C_CMD_STOP,              0x1800  /* op 3 */

/* Classic ESP32 I2C_INT_RAW masks: TRANS_COMPLETE(7)|TIME_OUT(8)|ACK_ERR(10)|ARB_LOST(5) */
.equ I2C_INT_DONE_MASK,         0x05A0
.equ I2C_INT_ERR_MASK,          0x0520

.equ GPIO_BASE,                 0x3FF44000
.equ GPIO_OUT_W1TS_OFF,         0x0008
.equ GPIO_ENABLE_W1TS_OFF,      0x0024
.equ GPIO_PIN0_OFF,             0x0088
.equ GPIO_FUNC_IN_SEL_OFF,      0x0130
.equ GPIO_FUNC_OUT_SEL_OFF,     0x0530
.equ SIG_I2C0_SCL,              29
.equ SIG_I2C0_SDA,              30

.equ IP5306_I2C_ADDR,           0x75

    .bss
    .align 4
g_esp32_i2c_inited: .space 4

    .text

/* ----------------------------------------------------------------------------
 * Internal helper: void _esp32_i2c0_hw_reset(void)
 *   Resets I2C0 via DPORT and configures 100 kHz master from 80 MHz APB.
 * ---------------------------------------------------------------------------- */
    .section .text._esp32_i2c0_hw_reset, "ax", @progbits
    .align 4
    .literal_position
    .type _esp32_i2c0_hw_reset, @function
_esp32_i2c0_hw_reset:
    entry   sp, 16
    movi    a5, DPORT_PERIP_CLK_EN_REG
    l32i    a8, a5, 0
    movi    a9, DPORT_I2C0_BIT
    or      a8, a8, a9
    s32i    a8, a5, 0
    movi    a5, DPORT_PERIP_RST_EN_REG
    l32i    a8, a5, 0
    or      a8, a8, a9
    s32i    a8, a5, 0
    memw
    movi    a10, -1
    xor     a9, a9, a10
    and     a8, a8, a9
    s32i    a8, a5, 0
    memw

    /* Configure I2C0 master @ 100 kHz (80 MHz APB -> half_cycle = 400) */
    movi    a5, I2C0_BASE
    movi    a8, I2C_CTR_MASTER
    s32i    a8, a5, I2C_CTR_OFF
    movi    a8, 0x0F                /* FILTER_EN(3) | thres=7 */
    s32i    a8, a5, I2C_SCL_FILTER_OFF
    s32i    a8, a5, I2C_SDA_FILTER_OFF
    movi    a8, 400
    s32i    a8, a5, I2C_SCL_LOW_OFF
    s32i    a8, a5, I2C_SCL_HIGH_OFF
    movi    a8, 100
    s32i    a8, a5, I2C_SDA_HOLD_OFF
    movi    a8, 200
    s32i    a8, a5, I2C_SDA_SAMPLE_OFF
    s32i    a8, a5, I2C_SCL_START_OFF
    s32i    a8, a5, I2C_SCL_RSTART_OFF
    s32i    a8, a5, I2C_SCL_STOP_HOLD_OFF
    s32i    a8, a5, I2C_SCL_STOP_SETUP_OFF
    movi    a8, 0x000FFFFF          /* ~13 ms bus timeout at 80 MHz */
    s32i    a8, a5, I2C_TO_OFF
    movi    a8, 0x00003000          /* reset TX & RX FIFOs, FIFO mode (NONFIFO_EN=0) */
    s32i    a8, a5, I2C_FIFO_CONF_OFF
    memw
    movi    a8, 0
    s32i    a8, a5, I2C_FIFO_CONF_OFF
    movi    a8, -1
    s32i    a8, a5, I2C_INT_CLR_OFF
    memw
    retw.n
    .size _esp32_i2c0_hw_reset, .-_esp32_i2c0_hw_reset


/* ----------------------------------------------------------------------------
 * Internal helper: u32 _esp32_i2c_run_and_wait(void) -> 0=ok, 1=NACK/err, 2=timeout
 * ---------------------------------------------------------------------------- */
    .section .text._esp32_i2c_run_and_wait, "ax", @progbits
    .align 4
    .literal_position
    .type _esp32_i2c_run_and_wait, @function
_esp32_i2c_run_and_wait:
    entry   sp, 32
    movi    a5, I2C0_BASE
    movi    a8, -1
    s32i    a8, a5, I2C_INT_CLR_OFF
    memw
    movi    a8, I2C_CTR_START
    s32i    a8, a5, I2C_CTR_OFF
    memw

    movi    a9, 300000
    movi    a10, I2C_INT_DONE_MASK
.Li2w_poll:
    l32i    a8, a5, I2C_INT_RAW_OFF
    and     a11, a8, a10
    bnez    a11, .Li2w_done
    addi    a9, a9, -1
    bnez    a9, .Li2w_poll
    call8   _esp32_i2c0_hw_reset
    movi    a2, 2
    retw.n
.Li2w_done:
    movi    a11, I2C_INT_ERR_MASK
    and     a11, a8, a11
    beqz    a11, .Li2w_ok
    call8   _esp32_i2c0_hw_reset
    /* Bit 10 = ACK_ERR -> 1, timeout/arb -> 2 */
    bbsi    a8, 10, .Li2w_nack
    movi    a2, 2
    retw.n
.Li2w_nack:
    movi    a2, 1
    retw.n
.Li2w_ok:
    movi    a2, 0
    retw.n
    .size _esp32_i2c_run_and_wait, .-_esp32_i2c_run_and_wait


/* ----------------------------------------------------------------------------
 * void hal_i2c_init(void)
 *   Routes BDESC_I2C_SDA (GPIO21) and BDESC_I2C_SCL (GPIO22) open-drain with
 *   pull-ups to I2C0 and initializes the 100 kHz master peripheral.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_i2c_init, "ax", @progbits
    .align 4
    .literal_position
    .global hal_i2c_init
    .type hal_i2c_init, @function
hal_i2c_init:
    entry   sp, 32
    movi    a4, g_esp_sim_flash_ptr
    beqz    a4, 1f
    l32i    a4, a4, 0
    bnez    a4, .Li2i_done
1:
    movi    a4, g_board_desc
    beqz    a4, .Li2i_done
    l8ui    a5, a4, BDESC_I2C_SDA
    l8ui    a6, a4, BDESC_I2C_SCL
    movi    a8, BDESC_PIN_NONE
    beq     a5, a8, .Li2i_done
    beq     a6, a8, .Li2i_done

    /* Configure SDA & SCL as open-drain inputs+outputs with internal pull-up */
    mov     a10, a5
    movi    a11, 1
    call8   hal_gpio_write
    mov     a10, a5
    movi    a11, 1
    call8   hal_gpio_set_input      /* sets MCU_SEL=2 | FUN_IE=1 | FUN_PU=1 */
    movi    a7, GPIO_BASE
    movi    a8, GPIO_PIN0_OFF
    add     a8, a7, a8
    addx4   a8, a5, a8
    movi    a9, (1 << 2)            /* GPIO_PIN_PAD_DRIVER = open-drain */
    s32i    a9, a8, 0
    movi    a9, 1
    ssl     a5
    sll     a9, a9
    s32i    a9, a7, GPIO_ENABLE_W1TS_OFF

    mov     a10, a6
    movi    a11, 1
    call8   hal_gpio_write
    mov     a10, a6
    movi    a11, 1
    call8   hal_gpio_set_input
    movi    a8, GPIO_PIN0_OFF
    add     a8, a7, a8
    addx4   a8, a6, a8
    movi    a9, (1 << 2)
    s32i    a9, a8, 0
    movi    a9, 1
    ssl     a6
    sll     a9, a9
    s32i    a9, a7, GPIO_ENABLE_W1TS_OFF

    /* Connect GPIO Matrix bidirectional I2C0 SDA(30) and SCL(29) */
    movi    a8, GPIO_BASE + GPIO_FUNC_OUT_SEL_OFF
    addx4   a9, a5, a8
    movi    a10, SIG_I2C0_SDA
    s32i    a10, a9, 0
    addx4   a9, a6, a8
    movi    a10, SIG_I2C0_SCL
    s32i    a10, a9, 0

    movi    a8, GPIO_BASE + GPIO_FUNC_IN_SEL_OFF + (SIG_I2C0_SDA * 4)
    movi    a9, 0x80
    or      a9, a9, a5
    s32i    a9, a8, 0
    movi    a8, GPIO_BASE + GPIO_FUNC_IN_SEL_OFF + (SIG_I2C0_SCL * 4)
    movi    a9, 0x80
    or      a9, a9, a6
    s32i    a9, a8, 0
    memw

    call8   _esp32_i2c0_hw_reset
    movi    a8, g_esp32_i2c_inited
    movi    a9, 1
    s32i    a9, a8, 0
.Li2i_done:
    retw.n
    .size hal_i2c_init, .-hal_i2c_init


/* ----------------------------------------------------------------------------
 * u32 hal_i2c_probe(u32 addr) -> 0=ACK, 1=NACK, 2=timeout/uninit
 * ---------------------------------------------------------------------------- */
    .section .text.hal_i2c_probe, "ax", @progbits
    .align 4
    .literal_position
    .global hal_i2c_probe
    .type hal_i2c_probe, @function
hal_i2c_probe:
    entry   sp, 32
    movi    a8, g_esp32_i2c_inited
    l32i    a8, a8, 0
    beqz    a8, .Li2p_err
    movi    a5, I2C0_BASE
    movi    a8, 0x3000
    s32i    a8, a5, I2C_FIFO_CONF_OFF
    memw
    movi    a8, 0
    s32i    a8, a5, I2C_FIFO_CONF_OFF

    slli    a8, a2, 1               /* (addr << 1) | 0 (write) */
    movi    a6, I2C0_DATA_APB
    s32i    a8, a6, 0

    movi    a8, I2C_CMD_RSTART
    s32i    a8, a5, I2C_COMD0_OFF
    movi    a8, (I2C_CMD_WRITE_ACK | 1)
    s32i    a8, a5, I2C_COMD1_OFF
    movi    a8, I2C_CMD_STOP
    s32i    a8, a5, I2C_COMD2_OFF
    call8   _esp32_i2c_run_and_wait
    mov     a2, a10
    retw.n
.Li2p_err:
    movi    a2, 2
    retw.n
    .size hal_i2c_probe, .-hal_i2c_probe


/* ----------------------------------------------------------------------------
 * u32 hal_i2c_write(u32 addr, const u8 *tx, u32 len) -> 0=ok, 1=NACK, 2=err
 * ---------------------------------------------------------------------------- */
    .section .text.hal_i2c_write, "ax", @progbits
    .align 4
    .literal_position
    .global hal_i2c_write
    .type hal_i2c_write, @function
hal_i2c_write:
    entry   sp, 32
    movi    a8, g_esp32_i2c_inited
    l32i    a8, a8, 0
    beqz    a8, .Li2wr_err
    movi    a8, 31
    bltu    a8, a4, .Li2wr_err      /* FIFO capacity is 32 bytes (1 addr + <=31 data) */

    movi    a5, I2C0_BASE
    movi    a8, 0x3000
    s32i    a8, a5, I2C_FIFO_CONF_OFF
    memw
    movi    a8, 0
    s32i    a8, a5, I2C_FIFO_CONF_OFF

    movi    a6, I2C0_DATA_APB
    slli    a8, a2, 1
    s32i    a8, a6, 0               /* addr_w */
    mov     a7, a4
1:
    beqz    a7, 2f
    l8ui    a8, a3, 0
    s32i    a8, a6, 0
    addi    a3, a3, 1
    addi    a7, a7, -1
    j       1b
2:
    movi    a8, I2C_CMD_RSTART
    s32i    a8, a5, I2C_COMD0_OFF
    addi    a8, a4, 1
    movi    a9, I2C_CMD_WRITE_ACK
    or      a8, a8, a9
    s32i    a8, a5, I2C_COMD1_OFF
    movi    a8, I2C_CMD_STOP
    s32i    a8, a5, I2C_COMD2_OFF
    call8   _esp32_i2c_run_and_wait
    mov     a2, a10
    retw.n
.Li2wr_err:
    movi    a2, 2
    retw.n
    .size hal_i2c_write, .-hal_i2c_write


/* ----------------------------------------------------------------------------
 * u32 hal_i2c_read(u32 addr, u8 *rx, u32 len) -> 0=ok, 1=NACK, 2=err
 * ---------------------------------------------------------------------------- */
    .section .text.hal_i2c_read, "ax", @progbits
    .align 4
    .literal_position
    .global hal_i2c_read
    .type hal_i2c_read, @function
hal_i2c_read:
    entry   sp, 32
    movi    a8, g_esp32_i2c_inited
    l32i    a8, a8, 0
    beqz    a8, .Li2rd_err
    beqz    a4, .Li2rd_ok
    movi    a8, 32
    bltu    a8, a4, .Li2rd_err

    movi    a5, I2C0_BASE
    movi    a8, 0x3000
    s32i    a8, a5, I2C_FIFO_CONF_OFF
    memw
    movi    a8, 0
    s32i    a8, a5, I2C_FIFO_CONF_OFF

    movi    a6, I2C0_DATA_APB
    slli    a8, a2, 1
    addi    a8, a8, 1               /* (addr << 1) | 1 (read) */
    s32i    a8, a6, 0

    movi    a8, I2C_CMD_RSTART
    s32i    a8, a5, I2C_COMD0_OFF
    movi    a8, (I2C_CMD_WRITE_ACK | 1)
    s32i    a8, a5, I2C_COMD1_OFF
    movi    a8, 1
    beq     a4, a8, .Li2rd_one
    addi    a8, a4, -1
    movi    a9, I2C_CMD_READ_ACK
    or      a8, a8, a9
    s32i    a8, a5, I2C_COMD2_OFF
    movi    a8, I2C_CMD_READ_NACK
    s32i    a8, a5, I2C_COMD3_OFF
    movi    a8, I2C_CMD_STOP
    s32i    a8, a5, I2C_COMD4_OFF
    j       .Li2rd_go
.Li2rd_one:
    movi    a8, I2C_CMD_READ_NACK
    s32i    a8, a5, I2C_COMD2_OFF
    movi    a8, I2C_CMD_STOP
    s32i    a8, a5, I2C_COMD3_OFF
.Li2rd_go:
    call8   _esp32_i2c_run_and_wait
    bnez    a10, .Li2rd_ret
    movi    a6, I2C0_DATA_APB
    mov     a7, a4
1:
    l32i    a8, a6, 0
    s8i     a8, a3, 0
    addi    a3, a3, 1
    addi    a7, a7, -1
    bnez    a7, 1b
.Li2rd_ok:
    movi    a2, 0
    retw.n
.Li2rd_ret:
    mov     a2, a10
    retw.n
.Li2rd_err:
    movi    a2, 2
    retw.n
    .size hal_i2c_read, .-hal_i2c_read


/* ----------------------------------------------------------------------------
 * u32 hal_i2c_write_read(u32 addr=a2, const u8 *tx=a3, u32 tl=a4, u8 *rx=a5, u32 rl=a6)
 *   Repeated-START write + read transaction (<=30 TX bytes, <=32 RX bytes).
 * ---------------------------------------------------------------------------- */
    .section .text.hal_i2c_write_read, "ax", @progbits
    .align 4
    .literal_position
    .global hal_i2c_write_read
    .type hal_i2c_write_read, @function
hal_i2c_write_read:
    entry   sp, 32
    movi    a8, g_esp32_i2c_inited
    l32i    a8, a8, 0
    beqz    a8, .Li2wrr_err
    beqz    a6, .Li2wrr_wonly
    beqz    a4, .Li2wrr_ronly
    movi    a8, 30
    bltu    a8, a4, .Li2wrr_err
    movi    a8, 32
    bltu    a8, a6, .Li2wrr_err

    movi    a7, I2C0_BASE
    movi    a8, 0x3000
    s32i    a8, a7, I2C_FIFO_CONF_OFF
    memw
    movi    a8, 0
    s32i    a8, a7, I2C_FIFO_CONF_OFF

    /* TX FIFO: [addr_w, tx[0..tl-1], addr_r] */
    movi    a9, I2C0_DATA_APB
    slli    a8, a2, 1
    s32i    a8, a9, 0
    mov     a10, a4
1:
    l8ui    a8, a3, 0
    s32i    a8, a9, 0
    addi    a3, a3, 1
    addi    a10, a10, -1
    bnez    a10, 1b
    slli    a8, a2, 1
    addi    a8, a8, 1
    s32i    a8, a9, 0

    /* COMD0=RSTART, COMD1=WRITE(tl+1), COMD2=RSTART, COMD3=WRITE(1 addr_r) */
    movi    a8, I2C_CMD_RSTART
    s32i    a8, a7, I2C_COMD0_OFF
    addi    a8, a4, 1
    movi    a9, I2C_CMD_WRITE_ACK
    or      a8, a8, a9
    s32i    a8, a7, I2C_COMD1_OFF
    movi    a8, I2C_CMD_RSTART
    s32i    a8, a7, I2C_COMD2_OFF
    movi    a8, (I2C_CMD_WRITE_ACK | 1)
    s32i    a8, a7, I2C_COMD3_OFF

    movi    a8, 1
    beq     a6, a8, .Li2wrr_one
    addi    a8, a6, -1
    movi    a9, I2C_CMD_READ_ACK
    or      a8, a8, a9
    s32i    a8, a7, I2C_COMD4_OFF
    movi    a8, I2C_CMD_READ_NACK
    s32i    a8, a7, I2C_COMD5_OFF
    movi    a8, I2C_CMD_STOP
    s32i    a8, a7, I2C_COMD6_OFF
    j       .Li2wrr_go
.Li2wrr_one:
    movi    a8, I2C_CMD_READ_NACK
    s32i    a8, a7, I2C_COMD4_OFF
    movi    a8, I2C_CMD_STOP
    s32i    a8, a7, I2C_COMD5_OFF
.Li2wrr_go:
    call8   _esp32_i2c_run_and_wait
    bnez    a10, .Li2wrr_ret
    movi    a9, I2C0_DATA_APB
    mov     a10, a6
2:
    l32i    a8, a9, 0
    s8i     a8, a5, 0
    addi    a5, a5, 1
    addi    a10, a10, -1
    bnez    a10, 2b
    movi    a2, 0
    retw.n
.Li2wrr_wonly:
    mov     a10, a2
    mov     a11, a3
    mov     a12, a4
    call8   hal_i2c_write
    mov     a2, a10
    retw.n
.Li2wrr_ronly:
    mov     a10, a2
    mov     a11, a5
    mov     a12, a6
    call8   hal_i2c_read
    mov     a2, a10
    retw.n
.Li2wrr_ret:
    mov     a2, a10
    retw.n
.Li2wrr_err:
    movi    a2, 2
    retw.n
    .size hal_i2c_write_read, .-hal_i2c_write_read


/* ============================================================================
 * M5Stack Core Basic IP5306 (0x75) PMIC Helpers
 *   - Reg 0x00 (SYS_CTL0): set bit 2 (0x04) so boost converter stays on with battery
 *   - Reg 0x70 (READ0):    bit 3 (0x08) = charging / VBUS present
 *   - Reg 0x78 (READ3):    coarse 4-level gauge in bits 7:4 (0x00=100%, 0x80=75%,
 *                          0xC0=50%, 0xE0=25%, else 0%)
 * ============================================================================ */
    .section .text.esp32_ip5306_init, "ax", @progbits
    .align 4
    .literal_position
    .global esp32_ip5306_init
    .type esp32_ip5306_init, @function
esp32_ip5306_init:
    entry   sp, 32
    /* sp+0 = reg 0x00, sp+1 = val */
    movi    a8, 0x00
    s8i     a8, sp, 0
    movi    a10, IP5306_I2C_ADDR
    mov     a11, sp
    movi    a12, 1
    addi    a13, sp, 1
    movi    a14, 1
    call8   hal_i2c_write_read
    bnez    a10, .Lipi_done

    l8ui    a8, sp, 1
    movi    a9, 0x04
    or      a8, a8, a9              /* BOOST_OUTPUT_ENABLE / keep-alive */
    s8i     a8, sp, 1
    movi    a10, IP5306_I2C_ADDR
    mov     a11, sp
    movi    a12, 2
    call8   hal_i2c_write
.Lipi_done:
    retw.n
    .size esp32_ip5306_init, .-esp32_ip5306_init

    .section .text.esp32_ip5306_read_batt_mv, "ax", @progbits
    .align 4
    .literal_position
    .global esp32_ip5306_read_batt_mv
    .type esp32_ip5306_read_batt_mv, @function
esp32_ip5306_read_batt_mv:
    entry   sp, 32
    movi    a8, 0x78                /* IP5306 READ3 */
    s8i     a8, sp, 0
    movi    a10, IP5306_I2C_ADDR
    mov     a11, sp
    movi    a12, 1
    addi    a13, sp, 1
    movi    a14, 1
    call8   hal_i2c_write_read
    bnez    a10, .Lipb_none

    l8ui    a8, sp, 1
    movi    a9, 0xF0
    and     a8, a8, a9
    beqz    a8, .Lipb_100
    movi    a9, 0x80
    beq     a8, a9, .Lipb_75
    movi    a9, 0xC0
    beq     a8, a9, .Lipb_50
    movi    a9, 0xE0
    beq     a8, a9, .Lipb_25
    movi    a2, 3200
    retw.n
.Lipb_100:
    movi    a2, 4135
    retw.n
.Lipb_75:
    movi    a2, 3940
    retw.n
.Lipb_50:
    movi    a2, 3680
    retw.n
.Lipb_25:
    movi    a2, 3440
    retw.n
.Lipb_none:
    movi    a2, 0
    retw.n
    .size esp32_ip5306_read_batt_mv, .-esp32_ip5306_read_batt_mv

    .section .text.esp32_ip5306_is_charging, "ax", @progbits
    .align 4
    .literal_position
    .global esp32_ip5306_is_charging
    .type esp32_ip5306_is_charging, @function
esp32_ip5306_is_charging:
    entry   sp, 32
    movi    a8, 0x70                /* IP5306 READ0 */
    s8i     a8, sp, 0
    movi    a10, IP5306_I2C_ADDR
    mov     a11, sp
    movi    a12, 1
    addi    a13, sp, 1
    movi    a14, 1
    call8   hal_i2c_write_read
    bnez    a10, .Lipc_no
    l8ui    a8, sp, 1
    extui   a2, a8, 3, 1            /* bit 3 = charging */
    retw.n
.Lipc_no:
    movi    a2, 0
    retw.n
    .size esp32_ip5306_is_charging, .-esp32_ip5306_is_charging
