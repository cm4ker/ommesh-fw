/* ============================================================================
 * MeshCore Pure Xtensa LX7 Assembly — ESP32-S3 Hardware RNG, Battery ADC,
 * SPI NOR Flash HAL (IRAM ROM Trampoline + QEMU Sim), Partition Discovery &
 * Dual-Slot otadata / OtaTrial Confirmation
 *
 * Windowed ABI (entry/call8/retw.n), dc232b + ESP32-S3 compatible.
 * ZERO muluh / mulsh / quou / remu instructions!
 *
 * ESP32-S3 ROM API (verified against esp-rom-sys-0.1.5):
 *   esp_rom_spiflash_erase_sector = 0x400009FC (u32 sector_num) -> i32 (0=ok)
 *   esp_rom_spiflash_write        = 0x40000A14 (u32 dst, const u32 *src, u32 len) -> i32
 *   esp_rom_spiflash_read         = 0x40000A20 (u32 src, u32 *dst, u32 len) -> i32
 *   esp_rom_spiflash_unlock       = 0x40000A2C (void) -> i32
 * ============================================================================ */

#include "meshcore_consts.inc"
#include "board_desc_consts.inc"

.equ WDEV_RND_REG,              0x6003507C
.equ RTC_CNTL_BASE_RF,          0x60008000
.equ RTC_CNTL_CLK_CONF_OFF,     0x74        /* RTC_CNTL_DIG_CLK8M_EN = BIT(10) */
.equ SYSCON_WIFI_CLK_EN_RF,     0x60026014  /* SYSTEM_WIFI_CLK_RNG_EN = BIT(15) */
.equ SPI1_BASE_RF,              0x60002000  /* SPIMEM1 register base */
.equ SENS_SAR_BASE,             0x60008800
.equ RTC_IO_BASE,               0x60008400
.equ GPIO_BASE_RF,              0x60004000
.equ IO_MUX_BASE_RF,            0x60009000
.equ SYSTEM_BASE_RF,            0x600C0000
.equ EFUSE_BLK1_W5,             0x60007058
.equ EFUSE_BLK2_BASE,           0x6000705C
.equ APB_SARADC_BASE,           0x60040000
.equ USB_DEVICE_CONF0_RF,       0x60038018
.equ ROM_I2C_WRITE_MASK,        0x40005D6C
.equ ROM_ETS_DELAY_US_RF,       0x40000600
.equ ROM_ETS_GET_CPU_FREQ_RF,   0x40001A40
.equ ROM_SPIFLASH_LEGACY_DATA,  0x3FCEFFE4  /* esp_rom_spiflash_legacy_data_t ** */
.equ RNG_APB_CYCLE_WAIT_NUM,    1778        /* ESP-IDF hw_random.c S3: max 45 kHz */
    .weak g_s3_ble_running
    .weak g_s3_phy_up
    .weak g_s3_rf_asleep
    .weak _s3_et_is_active
    .weak hal_ble_poll
    .weak hal_wdt_feed
    .weak hal_cpu_set_xtal40
    .weak s3_coex_prepare_flash
    .weak s3_coex_release_flash

.equ BATT_DEADBAND_MV,          25

.equ ROM_SPIFLASH_WAIT_IDLE,    0x40000960
.equ ROM_SPIFLASH_ERASE_SECTOR, 0x400009FC
.equ ROM_SPIFLASH_WRITE,        0x40000A14
.equ ROM_SPIFLASH_READ,         0x40000A20
.equ ROM_SPIFLASH_UNLOCK,       0x40000A2C
.equ ROM_CACHE_INV_ICACHE_ALL,  0x400016D4
.equ ROM_CACHE_INV_DCACHE_ALL,  0x400016E0
.equ ROM_CACHE_SUSPEND_ICACHE,  0x4000189C
.equ ROM_CACHE_RESUME_ICACHE,   0x400018A8
.equ ROM_CACHE_SUSPEND_DCACHE,  0x400018B4
.equ ROM_CACHE_RESUME_DCACHE,   0x400018C0

.equ DEF_OTADATA_BASE,          0x00E000
.equ DEF_MC_SIZE,               0x010000
.equ FB_COMP_MAX_SIZE,          0x100000
/* Runtime flash-size fallback layouts selected via g_board_desc[BDESC_FLASH_MB] */
.equ DEF16_OTA0_BASE,           0x010000
.equ DEF16_OTA0_SIZE,           0x3F0000
.equ DEF16_OTA1_BASE,           0x410000
.equ DEF16_OTA1_SIZE,           0x3F0000
.equ DEF16_MC_BASE,             0x400000
.equ DEF16_COMP_BASE,           0x800000
.equ DEF16_COMP_SIZE,           0x100000

.equ DEF8_OTA0_BASE,            0x010000
.equ DEF8_OTA0_SIZE,            0x370000
.equ DEF8_OTA1_BASE,            0x390000
.equ DEF8_OTA1_SIZE,            0x370000
.equ DEF8_MC_BASE,              0x380000
.equ DEF8_COMP_BASE,            0x700000
.equ DEF8_COMP_SIZE,            0x100000

.equ DEF4_OTA0_BASE,            0x010000
.equ DEF4_OTA0_SIZE,            0x1C0000
.equ DEF4_OTA1_BASE,            0x1D0000
.equ DEF4_OTA1_SIZE,            0x1C0000
.equ DEF4_MC_BASE,              0x390000
.equ DEF4_COMP_BASE,            0x3A0000
.equ DEF4_COMP_SIZE,            0x060000

.equ ESP_OTA_STATE_NEW,         0
.equ ESP_OTA_STATE_PENDING,     1
.equ ESP_OTA_STATE_VALID,       2

/* ============================================================================
 * .bss & .rodata State
 * ============================================================================ */
    .section .bss
    .align 4
    .global g_esp_sim_flash_ptr
g_esp_sim_flash_ptr:        .word 0
    .global g_esp_sim_flash_size
g_esp_sim_flash_size:       .word 0
g_esp_flash_unlocked:       .word 0
g_s3_rng_last_ccount:       .word 0
g_batt_ema_q4:              .word 0
g_batt_rep_mv:              .word 0
g_batt_cal_code:            .word 0
g_batt_init_code:           .word 0
    .global g_batt_v3_pol_flip
g_batt_v3_pol_flip:         .word 0
g_tsens_inited:             .word 0
g_tsens_delta_dC:           .word 0
g_tsens_range:              .word 0

    .global g_esp_otadata_base
g_esp_otadata_base:         .word 0
    .global g_esp_run_base
g_esp_run_base:             .word 0
    .global g_esp_run_size
g_esp_run_size:             .word 0
    .global g_esp_tgt_base
g_esp_tgt_base:             .word 0
    .global g_esp_tgt_size
g_esp_tgt_size:             .word 0
    .global g_esp_mc_base
g_esp_mc_base:              .word 0
    .global g_esp_mc_size
g_esp_mc_size:              .word 0
    .global g_esp_comp_base
g_esp_comp_base:            .word 0
    .global g_esp_comp_size
g_esp_comp_size:            .word 0
    .global g_esp_booted_slot
g_esp_booted_slot:          .word 0
g_esp_active_seq:           .word 0
g_esp_active_dslot:         .word 0
g_esp_active_state:         .word 0
g_esp_ota_write_locked:     .word 0
    .global g_esp_ota_reboot_req
g_esp_ota_reboot_req:       .word 0

    .section .rodata
    .align 4
#ifndef MCFW_VERSION_STR
#define MCFW_VERSION_STR "1"
#endif
.Lesp_fw_ver_str:
    .ascii "ommesh-fw "
    .ascii MCFW_VERSION_STR
.Lesp_fw_ver_end:
    .byte 0
.equ ESP_LBL_VER_LEN, (.Lesp_fw_ver_end - .Lesp_fw_ver_str)

    .align 4
    .global g_esp_flash_ops
g_esp_flash_ops:
    .word esp_fops_read
    .word esp_fops_write
    .word esp_fops_erase
    .word 0

    .align 4
    .global g_esp_ota_vt
g_esp_ota_vt:
    .word esp_vt_capacity
    .word esp_vt_erase
    .word esp_vt_write
    .word esp_vt_read
    .word esp_vt_activate
    .word esp_vt_run_cap
    .word esp_vt_read_run
    .word 0                         /* format_type = 0 (ESP32) */
    .word OTA_ESP_CHIP_ESP32S3      /* chip_id = 0x0009 */
    .word 0                         /* load_addr = 0 */
    .word .Lesp_fw_ver_str          /* fw_ver */

/* ============================================================================
 * IRAM Trampolines to ESP32-S3 ROM spiflash Functions (.iram0.text)
 * Placed in IRAM with interrupts masked (PS.INTLEVEL=15 in a4 across callx8)
 * so SPI1 flash commands never race XIP instruction/literal fetches!
 * Note: ZERO rsmi/rsil if dc232b lacks INTLEVEL=15 -> check g_esp_sim_flash_ptr
 * BEFORE calling these trampolines so dc232b QEMU never enters ROM trampolines!
 * ============================================================================ */
    .section .iram0.text, "ax"
    .align 4
    .type _iram_rom_read, @function
_iram_rom_read:
    entry   sp, 48
    rsil    a5, 15
    movi    a8, ROM_CACHE_SUSPEND_ICACHE
    callx8  a8
    mov     a6, a10                         /* icache_autoload */
    movi    a8, ROM_CACHE_SUSPEND_DCACHE
    callx8  a8
    mov     a7, a10                         /* dcache_autoload */
    mov     a10, a2
    mov     a11, a3
    mov     a12, a4
    movi    a8, ROM_SPIFLASH_READ
    callx8  a8
    mov     a2, a10
    mov     a10, a7
    movi    a8, ROM_CACHE_RESUME_DCACHE
    callx8  a8
    mov     a10, a6
    movi    a8, ROM_CACHE_RESUME_ICACHE
    callx8  a8
    wsr     a5, ps
    rsync
    retw.n
    .size _iram_rom_read, .-_iram_rom_read

    .align 4
    .type _iram_spi1_cmd, @function
_iram_spi1_cmd:
    /* Execute raw SPIMEM1 user command while caches are suspended (matches ESP-IDF
     * bootloader_flash.c bootloader_execute_flash_command).
     * a2=cmd, a3=mosi_data, a4=mosi_bits (0/8/16), a5=miso_bits (0/8) -> a2=miso_data */
    entry   sp, 32
    movi    a6, SPI1_BASE_RF
    l32i    a8, a6, 0x08                    /* save SPI_MEM_CTRL_REG */
    s32i    a8, sp, 0
    l32i    a7, a6, 0x18                    /* save SPI_MEM_USER_REG */
    s32i    a7, sp, 4
    l32i    a8, a6, 0x1C                    /* save SPI_MEM_USER1_REG */
    s32i    a8, sp, 8
    l32i    a8, a6, 0x20                    /* save SPI_MEM_USER2_REG */
    s32i    a8, sp, 12

    movi    a8, (1 << 21)                   /* SPI_MEM_WP_REG=1, single-line cmd */
    s32i    a8, a6, 0x08
    movi    a8, 0
    s32i    a8, a6, 0x04                    /* ADDR = 0 */
    extui   a8, a2, 0, 8
    movi    a9, 0x70000000                  /* USR_COMMAND_BITLEN = 7 (8 bits) */
    or      a8, a8, a9
    s32i    a8, a6, 0x20                    /* USER2 */

    movi    a8, 0x07FFFFFF                  /* clear USR_COMMAND/ADDR/DUMMY/MISO/MOSI */
    and     a7, a7, a8
    movi    a8, 0x80000000                  /* USR_COMMAND = 1 */
    or      a7, a7, a8

    beqz    a4, 1f
    movi    a8, (1 << 27)                   /* USR_MOSI = 1 */
    or      a7, a7, a8
    addi    a8, a4, -1
    s32i    a8, a6, 0x24                    /* MOSI_DLEN */
    s32i    a3, a6, 0x58                    /* W0 = mosi_data */
    j       2f
1:  movi    a8, 0
    s32i    a8, a6, 0x24
2:
    beqz    a5, 3f
    movi    a8, (1 << 28)                   /* USR_MISO = 1 */
    or      a7, a7, a8
    addi    a8, a5, -1
    s32i    a8, a6, 0x28                    /* MISO_DLEN */
    movi    a8, ROM_SPIFLASH_LEGACY_DATA
    l32i    a8, a8, 0
    beqz    a8, 4f
    l8ui    a9, a8, 25                      /* g_rom_spiflash_dummy_len_plus[1] */
    beqz    a9, 4f
    movi    a10, (1 << 29)                  /* USR_DUMMY = 1 */
    or      a7, a7, a10
    addi    a9, a9, -1
    extui   a9, a9, 0, 6
    l32i    a10, sp, 8
    movi    a11, ~0x3F
    and     a10, a10, a11
    or      a10, a10, a9
    s32i    a10, a6, 0x1C                   /* USER1 dummy_cyclelen */
    j       4f
3:  movi    a8, 0
    s32i    a8, a6, 0x28
4:
    s32i    a7, a6, 0x18                    /* USER */
    memw
    movi    a8, (1 << 18)                   /* SPI_MEM_USR */
    s32i    a8, a6, 0x00                    /* CMD */
    memw
5:  l32i    a8, a6, 0x00
    bbsi    a8, 18, 5b

    l32i    a2, a6, 0x58                    /* W0 = miso result */
    l32i    a8, sp, 0
    s32i    a8, a6, 0x08
    l32i    a8, sp, 4
    s32i    a8, a6, 0x18
    l32i    a8, sp, 8
    s32i    a8, a6, 0x1C
    l32i    a8, sp, 12
    s32i    a8, a6, 0x20
    memw
    bnei    a5, 8, 6f
    extui   a2, a2, 0, 8
6:  retw.n
    .size _iram_spi1_cmd, .-_iram_spi1_cmd

    .align 4
    .type _iram_flash_unlock_safe, @function
_iram_flash_unlock_safe:
    /* QE-preserving SPI flash unlock matching ESP-IDF bootloader_flash_unlock():
     * inspects status registers first and skips SR writes if BP/protect bits are
     * already 0; otherwise clears BP/protect bits while strictly preserving QE
     * (SR1 bit 6 on ISSI/MXIC, SR2 bit 1 on GD25Q/Winbond/XMC/generic QIO chips). */
    entry   sp, 32
    movi    a4, ROM_SPIFLASH_LEGACY_DATA
    l32i    a4, a4, 0                       /* a4 = &g_rom_flashchip */
    beqz    a4, .Lifu_done
    mov     a10, a4
    movi    a8, ROM_SPIFLASH_WAIT_IDLE
    callx8  a8

    /* Read SR1 via CMD 0x05 (RDSR) */
    movi    a10, 0x05
    movi    a11, 0
    movi    a12, 0
    movi    a13, 8
    call8   _iram_spi1_cmd
    mov     a5, a10                         /* a5 = sr1 */

    l32i    a6, a4, 0                       /* chip.device_id */
    extui   a7, a6, 16, 8                   /* mfg_id */
    movi    a8, 0x9D                        /* ISSI */
    beq     a7, a8, .Lifu_issi_mxic
    movi    a8, 0xC2                        /* MXIC */
    bne     a7, a8, .Lifu_non_issi

.Lifu_issi_mxic:
    /* ISSI/MXIC: QE is SR1[6]; BP mask is 0xBC (SRWD|BP3..BP0) */
    movi    a8, 0xBC
    bnone   a5, a8, .Lifu_done              /* already unlocked: zero SR writes */
    movi    a8, ~0xBC
    and     a5, a5, a8                      /* preserve QE bit 6 */
    mov     a10, a4
    movi    a8, ROM_SPIFLASH_WAIT_IDLE
    callx8  a8
    movi    a10, 0x06; movi a11, 0; movi a12, 0; movi a13, 0
    call8   _iram_spi1_cmd                  /* WREN */
    movi    a10, 0x01; mov a11, a5; movi a12, 8; movi a13, 0
    call8   _iram_spi1_cmd                  /* WRSR 8-bit */
    j       .Lifu_wrdi

.Lifu_non_issi:
    /* Read SR2 via CMD 0x35 (RDSR2) */
    movi    a10, 0x35
    movi    a11, 0
    movi    a12, 0
    movi    a13, 8
    call8   _iram_spi1_cmd
    mov     a3, a10                         /* a3 = sr2 */

    /* Check GD25Q (mfg=0xC8, mid=0x40, low>=0x16): separate 0x01(8b) & 0x31(8b) */
    movi    a8, 0xC8
    bne     a7, a8, .Lifu_gen
    extui   a8, a6, 8, 8
    movi    a9, 0x40
    bne     a8, a9, .Lifu_gen
    extui   a8, a6, 0, 8
    movi    a9, 0x16
    bltu    a8, a9, .Lifu_gen

    movi    a7, 0                           /* wrote = 0 */
    movi    a8, 0xFC                        /* SR1 BP/SRP0 bits [7:2] */
    bnone   a5, a8, .Lifu_gd_sr2
    mov     a10, a4
    movi    a8, ROM_SPIFLASH_WAIT_IDLE
    callx8  a8
    movi    a10, 0x06; movi a11, 0; movi a12, 0; movi a13, 0
    call8   _iram_spi1_cmd                  /* WREN */
    movi    a10, 0x01; movi a11, 0; movi a12, 8; movi a13, 0
    call8   _iram_spi1_cmd                  /* WRSR 8-bit = 0 */
    movi    a7, 1
.Lifu_gd_sr2:
    movi    a8, 0x41                        /* SR2 CMP(6) | SRP1(0) */
    bnone   a3, a8, .Lifu_gd_end
    mov     a10, a4
    movi    a8, ROM_SPIFLASH_WAIT_IDLE
    callx8  a8
    movi    a10, 0x06; movi a11, 0; movi a12, 0; movi a13, 0
    call8   _iram_spi1_cmd                  /* WREN */
    movi    a8, 0x02                        /* preserve QE bit 1 */
    and     a11, a3, a8
    movi    a10, 0x31; movi a12, 8; movi a13, 0
    call8   _iram_spi1_cmd                  /* WRSR2 8-bit */
    movi    a7, 1
.Lifu_gd_end:
    beqz    a7, .Lifu_done
    j       .Lifu_wrdi

.Lifu_gen:
    /* Generic (Winbond/XMC/Boya/Puya/GD25LQ): 16-bit WRSR preserving QE (SR2[1] = bit 9) */
    movi    a8, 0xFC
    bany    a5, a8, .Lifu_gen_wr
    movi    a8, 0x41
    bnone   a3, a8, .Lifu_done              /* already unlocked: zero SR writes */
.Lifu_gen_wr:
    movi    a8, 0x02
    and     a3, a3, a8
    slli    a3, a3, 8                       /* (sr2 & QE) << 8 */
    mov     a10, a4
    movi    a8, ROM_SPIFLASH_WAIT_IDLE
    callx8  a8
    movi    a10, 0x06; movi a11, 0; movi a12, 0; movi a13, 0
    call8   _iram_spi1_cmd                  /* WREN */
    movi    a10, 0x01; mov a11, a3; movi a12, 16; movi a13, 0
    call8   _iram_spi1_cmd                  /* WRSR 16-bit */

.Lifu_wrdi:
    mov     a10, a4
    movi    a8, ROM_SPIFLASH_WAIT_IDLE
    callx8  a8
    movi    a10, 0x04; movi a11, 0; movi a12, 0; movi a13, 0
    call8   _iram_spi1_cmd                  /* WRDI */
.Lifu_done:
    retw.n
    .size _iram_flash_unlock_safe, .-_iram_flash_unlock_safe

    .align 4
    .type _iram_rom_unlock_and_erase, @function
_iram_rom_unlock_and_erase:
    /* a2 = sector_num, a3 = &g_esp_flash_unlocked -> a2 = rc */
    entry   sp, 48
    rsil    a5, 15
    movi    a8, ROM_CACHE_SUSPEND_ICACHE
    callx8  a8
    s32i    a10, sp, 0                      /* icache_autoload */
    movi    a8, ROM_CACHE_SUSPEND_DCACHE
    callx8  a8
    s32i    a10, sp, 4                      /* dcache_autoload */
    l32i    a6, a3, 0
    bnez    a6, 1f
    call8   _iram_flash_unlock_safe
    movi    a6, 1
    s32i    a6, a3, 0
1:
    mov     a10, a2
    movi    a8, ROM_SPIFLASH_ERASE_SECTOR
    callx8  a8
    mov     a2, a10
    movi    a8, ROM_CACHE_INV_DCACHE_ALL
    callx8  a8
    movi    a8, ROM_CACHE_INV_ICACHE_ALL
    callx8  a8
    l32i    a10, sp, 4
    movi    a8, ROM_CACHE_RESUME_DCACHE
    callx8  a8
    l32i    a10, sp, 0
    movi    a8, ROM_CACHE_RESUME_ICACHE
    callx8  a8
    wsr     a5, ps
    rsync
    retw.n
    .size _iram_rom_unlock_and_erase, .-_iram_rom_unlock_and_erase

    .align 4
    .type _iram_rom_unlock_and_write, @function
_iram_rom_unlock_and_write:
    /* a2 = aligned_addr, a3 = ram_src, a4 = aligned_len, a5 = &g_esp_flash_unlocked -> a2 = rc */
    entry   sp, 48
    rsil    a6, 15
    movi    a8, ROM_CACHE_SUSPEND_ICACHE
    callx8  a8
    s32i    a10, sp, 0
    movi    a8, ROM_CACHE_SUSPEND_DCACHE
    callx8  a8
    s32i    a10, sp, 4
    l32i    a7, a5, 0
    bnez    a7, 1f
    call8   _iram_flash_unlock_safe
    movi    a7, 1
    s32i    a7, a5, 0
1:
    mov     a10, a2
    mov     a11, a3
    mov     a12, a4
    movi    a8, ROM_SPIFLASH_WRITE
    callx8  a8
    mov     a2, a10
    movi    a8, ROM_CACHE_INV_DCACHE_ALL
    callx8  a8
    movi    a8, ROM_CACHE_INV_ICACHE_ALL
    callx8  a8
    l32i    a10, sp, 4
    movi    a8, ROM_CACHE_RESUME_DCACHE
    callx8  a8
    l32i    a10, sp, 0
    movi    a8, ROM_CACHE_RESUME_ICACHE
    callx8  a8
    wsr     a6, ps
    rsync
    retw.n
    .size _iram_rom_unlock_and_write, .-_iram_rom_unlock_and_write

/* ============================================================================
 * Main .text Section — RNG, Battery ADC, Flash Primitives & Dual-Slot OTA
 * ============================================================================ */
    .text

/* ----------------------------------------------------------------------------
 * Internal SAR ADC RNG entropy helpers (ESP-IDF bootloader_random_esp32s3.c).
 * Used ONLY when 2.4 GHz RF is off (g_s3_phy_up == 0 or g_s3_rf_asleep != 0)
 * so hal_rng_fill() always has secondary physical entropy in addition to the
 * 8M RC clock, and restores SAR ADC cleanly so batt/temp reads are unaffected.
 * ---------------------------------------------------------------------------- */
    .align 4
    .type _s3_rng_sar_enable, @function
_s3_rng_sar_enable:
    entry   sp, 32
    /* Enable APB_SARADC peripheral clock (bit 28) & clear reset */
    movi    a4, SYSTEM_BASE_RF
    movi    a9, (1 << 28)
    l32i    a8, a4, 0x18
    or      a8, a8, a9
    s32i    a8, a4, 0x18
    l32i    a8, a4, 0x20
    movi    a10, -1
    xor     a9, a9, a10
    and     a8, a8, a9
    s32i    a8, a4, 0x20
    memw

    /* Enable SARADC gate in SENS and power up SAR I2C analog bus */
    movi    a4, SENS_SAR_BASE
    l32i    a8, a4, 0x104
    movi    a9, (1 << 30)                   /* SENS_SARADC_CLK_EN */
    or      a8, a8, a9
    s32i    a8, a4, 0x104

    movi    a5, 0x60008034                  /* RTC_CNTL_ANA_CONF */
    l32i    a8, a5, 0
    movi    a9, 0xFFFBFFFF                  /* clear I2C_RESET_POR_FORCE_PD(18) */
    and     a8, a8, a9
    movi    a9, 0x00480000                  /* set I2C_RESET_POR_FORCE_PU(19) | SAR_I2C_PU(22) */
    or      a8, a8, a9
    s32i    a8, a5, 0
    movi    a5, 0x60008000                  /* RTC_CNTL_OPTIONS0 |= BB_I2C_FORCE_PU(7) */
    l32i    a8, a5, 0
    movi    a9, 0x80
    or      a8, a8, a9
    s32i    a8, a5, 0
    movi    a5, 0x6000E044                  /* ANA_CONFIG_REG[18]=0, ANA_CONFIG2_REG[16]=1 */
    l32i    a8, a5, 0
    movi    a9, ~(1 << 18)
    and     a8, a8, a9
    s32i    a8, a5, 0
    l32i    a8, a5, 4
    movi    a9, (1 << 16)
    or      a8, a8, a9
    s32i    a8, a5, 4
    memw

    /* Configure APB_SARADC digital controller for internal disconnected noise */
    movi    a5, APB_SARADC_BASE
    /* CLKM_CONF (+0x70): CLK_SEL[22:21]=2 (APB), CLK_EN[20]=1, CLKM_DIV_NUM[7:0]=3 */
    l32i    a8, a5, 0x70
    movi    a9, ~0x007000FF
    and     a8, a8, a9
    movi    a9, 0x00500003
    or      a8, a8, a9
    s32i    a8, a5, 0x70

    /* CTRL (+0x00): START_FORCE=0, WORK_MODE=1, SAR_CLK_GATED=1, SAR_CLK_DIV=3, PATT_LEN=0 */
    l32i    a8, a5, 0x00
    movi    a9, ~0x007FFFDD
    and     a8, a8, a9
    movi    a9, 0x000001C8
    or      a8, a8, a9
    s32i    a8, a5, 0x00

    /* SENS_SAR_POWER_XPD_SAR (+0x3C): FORCE_XPD_SAR[30:29] = 3 */
    l32i    a8, a4, 0x3C
    movi    a9, 0x60000000
    or      a8, a8, a9
    s32i    a8, a4, 0x3C

    /* CTRL2 (+0x04): MEAS_NUM_LIMIT=0, TIMER_TARGET[23:12]=70, TIMER_SEL[11]=1, TIMER_EN=0 */
    l32i    a8, a5, 0x04
    movi    a9, ~0x01FFF801
    and     a8, a8, a9
    movi    a9, 0x00046800
    or      a8, a8, a9
    s32i    a8, a5, 0x04

    /* Pattern tables: channel 0xA (internal test voltage) */
    movi    a8, 0x00AFFFFF
    s32i    a8, a5, 0x18                    /* SAR1_PATT_TAB1 */
    s32i    a8, a5, 0x28                    /* SAR2_PATT_TAB1 */

    /* Route ADC1 to DIG controller, ADC2 arbiter to DIG */
    l32i    a8, a4, 0x10                    /* SENS_SAR_MEAS1_MUX |= SAR1_DIG_FORCE(31) */
    movi    a9, 0x80000000
    or      a8, a8, a9
    s32i    a8, a4, 0x10
    l32i    a8, a4, 0x34                    /* SENS_SAR_MEAS2_MUX &= ~SAR2_RTC_FORCE(31) */
    movi    a9, 0x7FFFFFFF
    and     a8, a8, a9
    s32i    a8, a4, 0x34
    l32i    a8, a5, 0x38                    /* APB_ADC_ARB_CTRL &= ~(FIX_PRI(12)|GRANT_FORCE(5)) */
    movi    a9, ~((1 << 12) | (1 << 5))
    and     a8, a8, a9
    s32i    a8, a5, 0x38

    /* Disable ADC filter: FILTER_CHANNEL0[23:19]=0xD, FILTER_CHANNEL1[18:14]=0xD */
    l32i    a8, a5, 0x3C
    movi    a9, ~0x00FFC000
    and     a8, a8, a9
    movi    a9, 0x006B4000
    or      a8, a8, a9
    s32i    a8, a5, 0x3C

    /* Start APB_SARADC sampling timer (TIMER_EN bit 24) */
    l32i    a8, a5, 0x04
    movi    a9, (1 << 24)
    or      a8, a8, a9
    s32i    a8, a5, 0x04
    memw

    /* Select internal test voltage via REGI2C 0x69 reg 7 bits [4:0]:
     * ENCAL_REF(4)=1, ENT_RTC(3)=0, ENT_TSENS(2)=1, DTEST_RTC(1:0)=0 -> 0x14 */
    movi    a10, 0x69
    movi    a11, 1
    movi    a12, 7
    movi    a13, 4
    movi    a14, 0
    movi    a15, 0x14
    call8   _s3_i2c_write_mask_safe
    retw.n
    .size _s3_rng_sar_enable, .-_s3_rng_sar_enable

    .align 4
    .type _s3_rng_sar_disable, @function
_s3_rng_sar_disable:
    entry   sp, 32
    /* Clear internal REGI2C test switches (reg 7 bits [4:0] = 0) */
    movi    a10, 0x69
    movi    a11, 1
    movi    a12, 7
    movi    a13, 4
    movi    a14, 0
    movi    a15, 0
    call8   _s3_i2c_write_mask_safe

    /* Stop APB_SARADC timer & gate digital ADC clock */
    movi    a5, APB_SARADC_BASE
    l32i    a8, a5, 0x04
    movi    a9, ~(1 << 24)                  /* clear TIMER_EN */
    and     a8, a8, a9
    s32i    a8, a5, 0x04
    l32i    a8, a5, 0x70
    movi    a9, ~(1 << 20)                  /* clear APB_SARADC_CLK_EN */
    and     a8, a8, a9
    s32i    a8, a5, 0x70

    /* Return ADC1 to RTC controller & power down SAR FORCE_XPD_SAR */
    movi    a4, SENS_SAR_BASE
    l32i    a8, a4, 0x10
    movi    a9, 0x7FFFFFFF                  /* clear SENS_SAR1_DIG_FORCE */
    and     a8, a8, a9
    s32i    a8, a4, 0x10
    l32i    a8, a4, 0x3C
    movi    a9, ~(3 << 29)                  /* FORCE_XPD_SAR = 0 */
    and     a8, a8, a9
    s32i    a8, a4, 0x3C
    memw
    retw.n
    .size _s3_rng_sar_disable, .-_s3_rng_sar_disable

/* ----------------------------------------------------------------------------
 * void hal_rng_fill(u8 *buf, u32 len)
 *   ESP-IDF hw_random.c parity:
 *     - Ensures SYSTEM_WIFI_CLK_RNG_EN (0x60026014[15]) & RTC_CNTL_DIG_CLK8M_EN
 *       (0x60008074[10]) are enabled.
 *     - When 2.4 GHz RF is off (g_s3_phy_up == 0 or g_s3_rf_asleep != 0),
 *       enables SAR ADC disconnected-channel entropy for the duration of the
 *       fill and restores SAR ADC cleanly on exit.
 *     - Waits >= APB_CYCLE_WAIT_NUM (1778) APB cycles between 32-bit samples
 *       using CCOUNT scaled by ets_get_cpu_frequency(), XOR-accumulating
 *       intermediate WDEV_RND_REG reads across the wait window.
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_rng_fill
    .type hal_rng_fill, @function
hal_rng_fill:
    entry   sp, 48
    beqz    a2, .Lrng_done
    beqz    a3, .Lrng_done

    movi    a4, g_esp_sim_flash_ptr
    l32i    a4, a4, 0
    beqz    a4, .Lrng_hw
    movi    a5, 0x9E3779B9
.Lrng_sim:
    beqz    a3, .Lrng_done
    slli    a6, a5, 13
    xor     a5, a5, a6
    srli    a6, a5, 17
    xor     a5, a5, a6
    slli    a6, a5, 5
    xor     a5, a5, a6
    s8i     a5, a2, 0
    addi    a2, a2, 1
    addi    a3, a3, -1
    j       .Lrng_sim

.Lrng_hw:
    /* 1. Ensure RNG clock & 8M RC digital clock entropy source are enabled */
    movi    a4, SYSCON_WIFI_CLK_EN_RF
    l32i    a8, a4, 0
    movi    a9, (1 << 15)                   /* SYSTEM_WIFI_CLK_RNG_EN */
    or      a8, a8, a9
    s32i    a8, a4, 0
    movi    a4, RTC_CNTL_BASE_RF
    l32i    a8, a4, RTC_CNTL_CLK_CONF_OFF   /* 0x60008074 */
    movi    a9, (1 << 10)                   /* RTC_CNTL_DIG_CLK8M_EN */
    or      a8, a8, a9
    s32i    a8, a4, RTC_CNTL_CLK_CONF_OFF
    memw

    /* 2. If 2.4 GHz RF is not actively awake, enable SAR ADC entropy source */
    movi    a7, 0                           /* sar_enabled = 0 */
    movi    a8, g_s3_phy_up
    beqz    a8, .Lrng_en_sar
    l32i    a8, a8, 0
    beqz    a8, .Lrng_en_sar
    movi    a8, g_s3_rf_asleep
    beqz    a8, .Lrng_calc_wait
    l32i    a8, a8, 0
    beqz    a8, .Lrng_calc_wait
.Lrng_en_sar:
    call8   _s3_rng_sar_enable
    movi    a7, 1
    /* Anchor last_ccount to now so even the first word waits a full 1778 APB cycles */
    rsr     a8, ccount
    movi    a9, g_s3_rng_last_ccount
    s32i    a8, a9, 0

.Lrng_calc_wait:
    s32i    a7, sp, 0                       /* sp+0 = sar_enabled */
    /* Compute cpu_to_apb_freq_ratio * 1778:
     *   10/40/80 MHz CPU (ratio=1) -> 1778 cycles
     *   160 MHz CPU / 80 MHz APB (ratio=2) -> 3556 cycles
     *   240 MHz CPU / 80 MHz APB (ratio=3) -> 5334 cycles */
    movi    a8, ROM_ETS_GET_CPU_FREQ_RF
    callx8  a8                              /* a10 = cpu_mhz */
    movi    a6, (RNG_APB_CYCLE_WAIT_NUM * 2)
    beqz    a10, .Lrng_go                   /* fallback: 3556 cycles */
    movi    a9, 80
    bltu    a9, a10, 1f                     /* cpu_mhz > 80? */
    movi    a6, RNG_APB_CYCLE_WAIT_NUM      /* <= 80 MHz: 1778 cycles */
    j       .Lrng_go
1:  movi    a9, 160
    bgeu    a9, a10, .Lrng_go               /* 81..160 MHz: 3556 cycles */
    movi    a6, (RNG_APB_CYCLE_WAIT_NUM * 3)/* > 160 MHz: 5334 cycles */

.Lrng_go:
    movi    a4, WDEV_RND_REG
    movi    a7, g_s3_rng_last_ccount
.Lrng_loop:
    beqz    a3, .Lrng_hw_done
    l32i    a8, a7, 0                       /* last_ccount */
    movi    a5, 0                           /* result = 0 */
.Lrng_wait:
    rsr     a9, ccount
    memw
    l32i    a10, a4, 0
    xor     a5, a5, a10
    sub     a11, a9, a8
    bltu    a11, a6, .Lrng_wait
    s32i    a9, a7, 0                       /* last_ccount = ccount */
    memw
    l32i    a10, a4, 0
    xor     a5, a5, a10                     /* result ^ WDEV_RND_REG */

    movi    a10, 4
.Lrng_byte:
    beqz    a3, .Lrng_hw_done
    s8i     a5, a2, 0
    srli    a5, a5, 8
    addi    a2, a2, 1
    addi    a3, a3, -1
    addi    a10, a10, -1
    bnez    a10, .Lrng_byte
    j       .Lrng_loop

.Lrng_hw_done:
    l32i    a7, sp, 0
    beqz    a7, .Lrng_done
    call8   _s3_rng_sar_disable

.Lrng_done:
    retw.n
    .size hal_rng_fill, .-hal_rng_fill

/* ----------------------------------------------------------------------------
 * u32 hal_read_batt_mv(void)
 *   Real ESP32-S3 RTC SAR ADC1/ADC2 (0x60008800) oneshot measurement with
 *   factory eFuse 11 dB calibration (850 mV ref, REGI2C_SAR_I2C block 0x69),
 *   16x oversampling, board divider scaling (4.9x Heltec V3/V4, 2.0x T3-S3 &
 *   Heltec Wireless Paper), and EMA + 25 mV hysteresis deadband.
 *   Supports ADC1 (GPIO1..10, ch 0..9) and ADC2 (GPIO11..20, ch 0..9).
 *   Locals: sp+0=pin, sp+4=ch, sp+8=cal_code, sp+12=ctrl_pin, sp+16=ctrl_pol,
 *           sp+20=is_adc2.
 * ---------------------------------------------------------------------------- */
    .weak g_node_state
    .align 4
    .global hal_read_batt_mv
    .type hal_read_batt_mv, @function
hal_read_batt_mv:
    entry   sp, 64

    movi    a4, g_esp_sim_flash_ptr
    l32i    a4, a4, 0
    bnez    a4, .Lbatt_nom

    movi    a4, g_board_desc
    l8ui    a5, a4, BDESC_BATT_AIN
    beqz    a5, .Lbatt_err
    movi    a8, 20
    bltu    a8, a5, .Lbatt_err      /* ADC1=GPIO1..10, ADC2=GPIO11..20 */
    s32i    a5, sp, 0               /* sp+0 = pin_batt_adc */
    movi    a8, 10
    bltu    a8, a5, .Lbatt_is_adc2
    addi    a6, a5, -1
    s32i    a6, sp, 4               /* sp+4 = ADC1 channel (0..9) */
    movi    a6, 0
    s32i    a6, sp, 20              /* sp+20 = is_adc2 (0) */
    j       .Lbatt_load_ctrl
.Lbatt_is_adc2:
    addi    a6, a5, -11
    s32i    a6, sp, 4               /* sp+4 = ADC2 channel (0..9) */
    movi    a6, 1
    s32i    a6, sp, 20              /* sp+20 = is_adc2 (1) */

.Lbatt_load_ctrl:
    l8ui    a5, a4, BDESC_BATT_EN_PIN
    l32i    a6, a4, BDESC_HW_CAPS
    extui   a6, a6, 12, 1           /* bit 12 = HW_CAP_BATT_EN_ACT_HIGH */
    l32i    a8, a4, BDESC_HW_CAPS
    bbci    a8, 13, .Lbatt_store_ctrl   /* bit 13 = HW_CAP_BATT_POL_FLIP */
.Lbatt_apply_flip:
    movi    a8, g_batt_v3_pol_flip
    l32i    a8, a8, 0
    xor     a6, a6, a8
.Lbatt_store_ctrl:
    s32i    a5, sp, 12
    s32i    a6, sp, 16
    movi    a8, 0
    s32i    a8, sp, 24              /* sp+24 = tried_pol_flip (0) */

    /* On UART0 boards using GPIO19/20 (Heltec Paper), detach USB_SERIAL_JTAG PHY pads
     * and override USB D+ pull-up (PAD_PULL_OVERRIDE=1, DP_PULLUP=0) BEFORE toggling
     * GPIO19 divider switch or sampling GPIO20 ADC2_CH9! */
    l8ui    a8, a4, BDESC_SERIAL_TYPE
    beqz    a8, .Lbatt_en_ctrl
    l32i    a8, sp, 0
    movi    a9, 19
    bltu    a8, a9, .Lbatt_en_ctrl
    /* Ensure USB_DEVICE APB clock (SYSTEM_PERIP_CLK_EN1 bit 10) is enabled */
    movi    a8, SYSTEM_BASE_RF
    l32i    a9, a8, 0x1C
    movi    a10, (1 << 10)          /* USB_DEVICE_CLK_EN */
    or      a9, a9, a10
    s32i    a9, a8, 0x1C
    memw
    /* Clear USB_PAD_ENABLE(14) + DM/DP pulls(12:9) AND set PAD_PULL_OVERRIDE(8)
     * (matches ESP-IDF gpio_ll_pullup_dis / rtcio_ll_pullup_disable for GPIO20 USB_DP) */
    movi    a8, USB_DEVICE_CONF0_RF
    l32i    a9, a8, 0
    movi    a10, ~0x7E00
    and     a9, a9, a10
    movi    a10, (1 << 8)           /* USB_SERIAL_JTAG_PAD_PULL_OVERRIDE */
    or      a9, a9, a10
    s32i    a9, a8, 0
    memw
    /* Enable RTC_IO clock (IOMUX_CLK_EN bit 31) BEFORE writing RTC_IO_RTC_PAD19_REG */
    movi    a8, SENS_SAR_BASE
    l32i    a9, a8, 0x104
    movi    a10, (1 << 31)          /* SENS_IOMUX_CLK_EN */
    or      a9, a9, a10
    s32i    a9, a8, 0x104
    memw
    /* Ensure GPIO19 RTC_PAD19 is digital (MUX_SEL=0, RUE=0, RDE=0) */
    movi    a8, RTC_IO_BASE + 0xD0
    l32i    a9, a8, 0
    movi    a10, ~((1 << 19) | (1 << 27) | (1 << 28))
    and     a9, a9, a10
    s32i    a9, a8, 0
    memw

.Lbatt_en_ctrl:
    /* Enable battery voltage divider switch + 10ms RC settle (matches meshcore_rust).
     * While BLE is active, pump hal_ble_poll() during the 10ms settle instead of
     * blind busy-waiting so Heltec V3/V4 never starve BLE/Wi-Fi TDM! */
    movi    a8, 0xFF
    beq     a5, a8, .Lbatt_adc_cfg
    mov     a10, a5
    mov     a11, a6
    call8   hal_gpio_write
    mov     a10, a5
    call8   hal_gpio_set_output
    movi    a8, g_s3_ble_running
    beqz    a8, .Lbatt_delay_plain
    l32i    a8, a8, 0
    beqz    a8, .Lbatt_delay_plain
    movi    a8, hal_ble_poll
    beqz    a8, .Lbatt_delay_plain
    call8   hal_millis
    mov     a7, a10                 /* a7 = start_ms */
.Lbatt_settle_lp:
    call8   hal_millis
    mov     a6, a10                 /* a6 = now_ms */
    mov     a10, a6
    movi    a8, hal_ble_poll
    callx8  a8
    sub     a8, a6, a7
    bltui   a8, 10, .Lbatt_settle_lp
    j       .Lbatt_adc_cfg
.Lbatt_delay_plain:
    movi    a10, 10
    call8   hal_delay_ms

.Lbatt_adc_cfg:
    /* Cache immutable eFuse cal_code/init_code & GPIO analog routing once,
     * but ALWAYS re-assert analog I2C (0x6000E044/48, REGI2C 0x69) and SENS_SAR
     * on every call so Wi-Fi/BLE PHY bringup or SAR RNG can never drift VBAT! */
    movi    a4, g_batt_cal_code
    l32i    a6, a4, 0
    beqz    a6, .Lbatt_init_once
    s32i    a6, sp, 8
    movi    a4, g_batt_init_code
    l32i    a5, a4, 0
    j       .Lbatt_reassert_hw

.Lbatt_init_once:
    /* 1. Enable APB_SARADC clock (bit 28) & clear reset in SYSTEM_PERIP_CLK_EN0/RST_EN0 */
    movi    a4, SYSTEM_BASE_RF
    movi    a9, (1 << 28)
    l32i    a8, a4, 0x18
    or      a8, a8, a9
    s32i    a8, a4, 0x18
    l32i    a8, a4, 0x20
    movi    a10, -1
    xor     a9, a9, a10
    and     a8, a8, a9
    s32i    a8, a4, 0x20
    memw

    /* 2. Enable RTC_IO (IOMUX_CLK_EN bit 31) & SARADC (bit 30) clocks, then route GPIO to RTC analog */
    movi    a4, SENS_SAR_BASE
    l32i    a8, a4, 0x104           /* SAR_PERI_CLK_GATE_CONF */
    movi    a9, 0xC0000000          /* IOMUX_CLK_EN(31) | SARADC_CLK_EN(30) */
    or      a8, a8, a9
    s32i    a8, a4, 0x104
    memw
    /* One-time SAR_SARADC_RESET(30) pulse to clear any stuck boot RTC FSM */
    l32i    a8, a4, 0x108
    movi    a9, (1 << 30)
    or      a8, a8, a9
    s32i    a8, a4, 0x108
    memw
    movi    a9, ~(1 << 30)
    and     a8, a8, a9
    s32i    a8, a4, 0x108
    memw

    l32i    a5, sp, 0               /* pin (1..20) */
    movi    a4, GPIO_BASE_RF
    movi    a8, 1
    ssl     a5
    sll     a8, a8
    s32i    a8, a4, 0x28            /* GPIO_ENABLE_W1TC */
    movi    a4, RTC_IO_BASE
    slli    a9, a8, 10              /* RTC_GPIO_ENABLE_W1TC[31:10] = 1 << (pin + 10) */
    s32i    a9, a4, 0x14
    movi    a4, IO_MUX_BASE_RF + 4
    addx4   a4, a5, a4
    movi    a8, 0x00001000          /* MCU_SEL=1, IE=0, WPU=0, WPD=0 */
    s32i    a8, a4, 0
    movi    a4, RTC_IO_BASE + 0x84
    addx4   a4, a5, a4              /* RTC_IO_TOUCH_PAD/RTC_PAD[pin] */
    l32i    a8, a4, 0
    movi    a9, (1 << 19)           /* MUX_SEL = 1 (RTC analog) */
    or      a8, a8, a9
    movi    a9, ~((1 << 13) | (3 << 17) | (1 << 27) | (1 << 28)) /* FUN_IE=0, FUN_SEL=0, RUE=0, RDE=0 */
    and     a8, a8, a9
    s32i    a8, a4, 0
    memw

    /* 3. Read ESP32-S3 factory ADC1/ADC2 11dB calibration from eFuse BLOCK2 (+BLK1 for ADC2) */
    movi    a4, EFUSE_BLK2_BASE
    l32i    a5, a4, 0x10            /* word 4: ver[1:0], adc1 d0[28:21], d1_lo[31:29] */
    extui   a8, a5, 0, 2
    movi    a9, 1
    bne     a8, a9, .Lbatt_ef_def
    l32i    a8, sp, 20              /* is_adc2 */
    bnez    a8, .Lbatt_ef_adc2

    /* ADC1 eFuse calibration (ver=1) */
    l32i    a6, a4, 0x14            /* word 5: d1_hi[2:0], d2[8:3], d3[14:9] */
    l32i    a7, a4, 0x1C            /* word 7: adc1_v3[8:1] */
    extui   a8, a5, 21, 8           /* d0 */
    extui   a9, a5, 29, 3           /* d1_lo */
    extui   a10, a6, 0, 3           /* d1_hi */
    slli    a10, a10, 3
    or      a9, a9, a10             /* d1 */
    extui   a10, a6, 3, 6           /* d2 */
    extui   a11, a6, 9, 6           /* d3 */
    movi    a5, 2010
    add     a5, a5, a8
    add     a5, a5, a9
    add     a5, a5, a10
    add     a5, a5, a11             /* a5 = adc1 init_code(atten3) */
    extui   a6, a7, 1, 8            /* v1_3 */
    movi    a7, 900
    add     a6, a6, a7              /* a6 = adc1 cal_code(atten3) at 850 mV */
    j       .Lbatt_ef_ok

.Lbatt_ef_adc2:
    /* ADC2 eFuse calibration (ver=1, verified against esp-hal efuse/esp32s3) */
    l32i    a6, a4, 0x14            /* BLK2 word 5: d0[22:15], d1[28:23], d2_lo[31:29] */
    l32i    a7, a4, 0x18            /* BLK2 word 6: d2_hi[2:0], d3[8:3] */
    extui   a8, a6, 15, 8           /* d0 */
    extui   a9, a6, 23, 6           /* d1 */
    extui   a10, a6, 29, 3          /* d2_lo */
    extui   a11, a7, 0, 3           /* d2_hi */
    slli    a11, a11, 3
    or      a10, a10, a11           /* d2 */
    extui   a11, a7, 3, 6           /* d3 */
    movi    a5, 2020
    add     a5, a5, a8
    add     a5, a5, a9
    add     a5, a5, a10
    add     a5, a5, a11             /* a5 = adc2 init_code(atten3) */
    l32i    a7, a4, 0x1C            /* BLK2 word 7: adc1_v3[8:1] */
    extui   a6, a7, 1, 8
    movi    a8, 915                 /* 900 + 15 */
    add     a6, a6, a8
    movi    a7, EFUSE_BLK1_W5       /* BLK1 word 5: adc2_v3[31:26] */
    l32i    a7, a7, 0
    extui   a7, a7, 26, 6
    sub     a6, a6, a7              /* a6 = adc1_vol3 - adc2_v3 + 15 */
    j       .Lbatt_ef_ok

.Lbatt_ef_def:
    movi    a5, 2150
    movi    a6, 1100
.Lbatt_ef_ok:
    s32i    a6, sp, 8               /* sp+8 = cal_code */
    movi    a8, g_batt_init_code
    s32i    a5, a8, 0
    movi    a8, g_batt_cal_code
    s32i    a6, a8, 0

.Lbatt_reassert_hw:
    /* 4. Re-assert APB_SARADC clock + analog I2C + REGI2C 0x69 DREF/init_code on every call */
    movi    a4, SYSTEM_BASE_RF
    movi    a9, (1 << 28)
    l32i    a8, a4, 0x18
    or      a8, a8, a9
    s32i    a8, a4, 0x18
    l32i    a8, a4, 0x20
    movi    a10, -1
    xor     a9, a9, a10
    and     a8, a8, a9
    s32i    a8, a4, 0x20
    movi    a4, 0x60008034          /* RTC_CNTL_ANA_CONF: power up I2C_RESET_POR & SAR_I2C_PU */
    l32i    a8, a4, 0
    movi    a9, 0xFFFBFFFF          /* clear bit 18 (I2C_RESET_POR_FORCE_PD) */
    and     a8, a8, a9
    movi    a9, 0x00480000          /* set bit 19 (I2C_RESET_POR_FORCE_PU) | bit 22 (SAR_I2C_PU) */
    or      a8, a8, a9
    s32i    a8, a4, 0
    movi    a4, 0x60008000          /* RTC_CNTL_OPTIONS0 |= 0x80 (BB_I2C_FORCE_PU) */
    l32i    a8, a4, 0
    movi    a9, 0x80
    or      a8, a8, a9
    s32i    a8, a4, 0
    /* Enable I2C_SAR_ADC analog bus (matches ESP-IDF regi2c_ctrl_ll_i2c_saradc_enable
     * and hal_read_temp_dC): ANA_CONFIG_REG[18]=0, ANA_CONFIG2_REG[16]=1 */
    movi    a4, 0x6000E044
    l32i    a8, a4, 0
    movi    a9, ~(1 << 18)
    and     a8, a8, a9
    s32i    a8, a4, 0
    l32i    a8, a4, 4               /* ANA_CONFIG2_REG = 0x6000E048 */
    movi    a9, (1 << 16)
    or      a8, a8, a9
    s32i    a8, a4, 4
    memw
    /* reg_base: 0 for SAR1 (regs 0,1,2), 3 for SAR2 (regs 3,4,5) */
    l32i    a6, sp, 20
    movi    a7, 0
    beqz    a6, 1f
    movi    a7, 3
1:  movi    a10, 0x69
    movi    a11, 1
    addi    a12, a7, 2              /* reg 2 (SAR1_DREF) or reg 5 (SAR2_DREF) */
    movi    a13, 6
    movi    a14, 4
    movi    a15, 4
    call8   _s3_i2c_write_mask_safe
    bnez    a10, .Lbatt_i2c_busy
    extui   a15, a5, 8, 4
    movi    a10, 0x69
    movi    a11, 1
    addi    a12, a7, 1              /* reg 1 (SAR1_HIGH) or reg 4 (SAR2_HIGH) */
    movi    a13, 3
    movi    a14, 0
    call8   _s3_i2c_write_mask_safe
    bnez    a10, .Lbatt_i2c_busy
    extui   a15, a5, 0, 8
    movi    a10, 0x69
    movi    a11, 1
    mov     a12, a7                 /* reg 0 (SAR1_LOW) or reg 3 (SAR2_LOW) */
    movi    a13, 7
    movi    a14, 0
    call8   _s3_i2c_write_mask_safe
    bnez    a10, .Lbatt_i2c_busy
    /* Ensure internal GND calibration switch is off (reg 7, bit 5 for SAR1 / bit 7 for SAR2) */
    movi    a10, 0x69
    movi    a11, 1
    movi    a12, 7
    movi    a13, 5
    beqz    a6, 2f
    movi    a13, 7
2:  mov     a14, a13
    movi    a15, 0
    call8   _s3_i2c_write_mask_safe
    bnez    a10, .Lbatt_i2c_busy

    /* 5. Re-assert SENS (0x60008800) for RTC SW ADC1/ADC2 oneshot @ 11dB attenuation */
    movi    a4, SENS_SAR_BASE
    l32i    a8, a4, 0x104           /* SAR_PERI_CLK_GATE_CONF |= SARADC_CLK_EN(30) */
    movi    a9, (1 << 30)
    or      a8, a8, a9
    s32i    a8, a4, 0x104
    l32i    a8, a4, 0x3C            /* SAR_POWER_XPD_SAR |= SARCLK_EN(31)|FORCE_XPD_SAR=3(30:29) */
    movi    a9, 0xE0000000
    or      a8, a8, a9
    s32i    a8, a4, 0x3C
    l32i    a8, a4, 0xFC            /* SAR_HALL_CTRL |= XPD_HALL_FORCE(29)|HALL_PHASE_FORCE(31) */
    movi    a9, 0xA0000000
    or      a8, a8, a9
    s32i    a8, a4, 0xFC
    l32i    a8, a4, 0x08            /* SAR_MEAS1_CTRL1: FORCE_XPD_AMP=3 (bits 25:24!) */
    movi    a9, 0x00FFFFFF
    and     a8, a8, a9
    movi    a9, 0x03000000
    or      a8, a8, a9
    s32i    a8, a4, 0x08
    movi    a8, 0x00010001
    s32i    a8, a4, 0x18            /* SAR_AMP_CTRL1: wait1=1, wait2=1 */
    movi    a8, 0x00010000
    s32i    a8, a4, 0x1C            /* SAR_AMP_CTRL2: wait3=1, FSM_IDLE=0 */
    movi    a8, 0x007000F3
    s32i    a8, a4, 0x20            /* SAR_AMP_CTRL3: XPD_SAR_FSM=7, AMP_FSM=0 */

    l32i    a5, sp, 4               /* ch (0..9) */
    slli    a9, a5, 1               /* ch * 2 */
    movi    a10, 3
    ssl     a9
    sll     a10, a10                /* atten mask = 3 << (ch * 2) */
    l32i    a6, sp, 20              /* is_adc2 */
    bnez    a6, .Lbatt_sens_adc2

    /* ADC1 SENS setup */
    l32i    a8, a4, 0x00            /* SAR_READER1_CTRL |= SAR1_CLK_GATED(18) */
    movi    a9, (1 << 18)
    or      a8, a8, a9
    s32i    a8, a4, 0x00
    l32i    a8, a4, 0x10            /* SAR_MEAS1_MUX &= ~SAR1_DIG_FORCE(31) */
    movi    a9, 0x7FFFFFFF
    and     a8, a8, a9
    s32i    a8, a4, 0x10
    l32i    a8, a4, 0x14            /* SAR_ATTEN1 */
    or      a8, a8, a10
    s32i    a8, a4, 0x14
    j       .Lbatt_save_cal

.Lbatt_sens_adc2:
    /* ADC2 SENS + APB_SARADC arbiter setup */
    l32i    a8, a4, 0x24            /* SAR_READER2_CTRL: SAR2_CLK_GATED(18)=1, SAR2_DATA_INV(29)=0 */
    movi    a9, ~(1 << 29)
    and     a8, a8, a9
    movi    a9, (1 << 18)
    or      a8, a8, a9
    s32i    a8, a4, 0x24
    l32i    a8, a4, 0x34            /* SAR_MEAS2_MUX: SAR2_RTC_FORCE(31)=1 | PWDET_CCT(30:28)=4 */
    movi    a9, 0x0FFFFFFF
    and     a8, a8, a9
    movi    a9, 0xC0000000
    or      a8, a8, a9
    s32i    a8, a4, 0x34
    l32i    a8, a4, 0x38            /* SAR_ATTEN2 */
    or      a8, a8, a10
    s32i    a8, a4, 0x38
    movi    a11, APB_SARADC_BASE
    /* Shield arbiter to RTC: FIX_PRI(12)|RTC_PRI=2(9:8)|APB_PRI=1(7:6)|GRANT_FORCE(5)|RTC_FORCE(3) */
    movi    a8, 0x00001268
    s32i    a8, a11, 0x38

.Lbatt_save_cal:
    memw

.Lbatt_sample:
    /* 6. Take 16 oneshot samples and average (sum >> 4) */
    movi    a8, 1
    ssl     a5
    sll     a8, a8                  /* 1 << ch */
    slli    a8, a8, 19              /* SARx_EN_PAD bitmap in bits 30:19 */
    movi    a9, 0x80040000          /* SARx_EN_PAD_FORCE(31) | MEASx_START_FORCE(18) */
    or      a5, a8, a9              /* a5 = CTRL2 base (START=0) */
    movi    a9, (1 << 17)           /* MEASx_START_SAR */
    or      a6, a5, a9              /* a6 = CTRL2 trigger (START=1) */

    /* a13 = &SAR_MEASx_CTRL2 (SENS+0x0C for ADC1, SENS+0x30 for ADC2) */
    l32i    a8, sp, 20
    bnez    a8, .Lbatt_ptr_adc2
    addi    a13, a4, 0x0C
    j       .Lbatt_samp_go
.Lbatt_ptr_adc2:
    /* Re-assert ADC2 RTC mux + shielded arbiter on every read (survives Wi-Fi/BLE init) */
    l32i    a8, a4, 0x34
    movi    a9, 0x0FFFFFFF
    and     a8, a8, a9
    movi    a9, 0xC0000000
    or      a8, a8, a9
    s32i    a8, a4, 0x34
    movi    a11, APB_SARADC_BASE
    movi    a8, 0x00001268
    s32i    a8, a11, 0x38
    memw
    addi    a13, a4, 0x30

.Lbatt_samp_go:
    movi    a7, 0                   /* sum = 0 */
    movi    a12, 16                 /* 16 samples */
.Lbatt_samp_lp:
    s32i    a5, a13, 0              /* START=0 */
    memw
    l32i    a8, sp, 20
    bnez    a8, .Lbatt_trig         /* ADC1 waits for SAR_SLAVE_ADDR1 idle */
    movi    a11, 50000
.Lbatt_wait_idle:
    l32i    a8, a4, 0x40
    extui   a8, a8, 22, 8
    beqz    a8, .Lbatt_trig
    addi    a11, a11, -1
    bnez    a11, .Lbatt_wait_idle
.Lbatt_trig:
    s32i    a6, a13, 0              /* START=1 */
    memw
    movi    a11, 50000
.Lbatt_wait_done:
    l32i    a8, a13, 0
    bbsi    a8, 16, .Lbatt_got_s    /* bit 16 = MEASx_DONE_SAR */
    addi    a11, a11, -1
    bnez    a11, .Lbatt_wait_done
    j       .Lbatt_samp_err
.Lbatt_got_s:
    l32i    a9, sp, 20
    beqz    a9, .Lbatt_acc_s
    extui   a9, a8, 14, 2           /* ADC2 arbiter flag[15:14]: 0=valid */
    bnez    a9, .Lbatt_samp_err
.Lbatt_acc_s:
    extui   a8, a8, 0, 12
    add     a7, a7, a8
    s32i    a5, a13, 0              /* clear START */
    memw
    addi    a12, a12, -1
    bnez    a12, .Lbatt_samp_lp
    addi    a7, a7, 8
    srli    a7, a7, 4               /* a7 = avg_raw (0..4095) */
    j       .Lbatt_ctrl_off

.Lbatt_samp_err:
    movi    a7, 0

.Lbatt_ctrl_off:
    /* Clear SARx_EN_PAD to prevent ESP32-S3 pad retention leakage */
    movi    a8, 0
    s32i    a8, a13, 0
    /* Restore SAR ADC to FSM mode (FORCE_XPD_SAR[30:29]=0) & power down SAR Amp
     * (FORCE_XPD_AMP[25:24]=2) so neither stays forced ON in active/idle/deep sleep. */
    movi    a4, SENS_SAR_BASE
    l32i    a8, a4, 0x3C
    movi    a9, ~(3 << 29)          /* FORCE_XPD_SAR = 0 (FSM) */
    and     a8, a8, a9
    s32i    a8, a4, 0x3C
    l32i    a8, a4, 0x08
    movi    a9, ~(3 << 24)
    and     a8, a8, a9
    movi    a9, (2 << 24)           /* FORCE_XPD_AMP = 2 (FORCE_PD) */
    or      a8, a8, a9
    s32i    a8, a4, 0x08
    memw
    /* Turn off battery divider switch to save power */
    l32i    a5, sp, 12
    l32i    a6, sp, 16
    movi    a8, 0xFF
    beq     a5, a8, .Lbatt_calc
    mov     a10, a5
    movi    a8, 1
    xor     a11, a6, a8
    call8   hal_gpio_write

.Lbatt_calc:
    beqz    a7, .Lbatt_try_flip
    movi    a8, 4095
    beq     a7, a8, .Lbatt_try_flip

    /* Step-1 linear calibration in Q4 fixed-point (1/16 mV):
     *   pin_q4 = (avg_raw * 850 * 16 + cal_code/2) / cal_code
     * Max numerator = 4094 * 13600 = 55,678,400 << 2^32. */
    l32i    a11, sp, 8              /* cal_code */
    movi    a8, 13600               /* 850 * 16 */
    mull    a10, a7, a8
    srli    a9, a11, 1
    add     a10, a10, a9
    call8   xt_udiv32               /* a10 = pin_q4 */
    mov     a7, a10                 /* save pin_q4 in a7 */

    /* Step-2 ESP-IDF ESP32-S3 atten3 curve-fitting 4th-order error polynomial
     * (verified against esp_adc/esp32s3/curve_fitting_coefficients.c, <=0.95 mV max pin err,
     * <=0.6 mV LiPo err on 3.0-4.3V; signed 32-bit Horner Q4, ZERO muluh/quou/remu):
     *   v = clamp((pin_q4 + 8) >> 4, 0..4000)
     *   err_q4 = (((((a4*v)>>12 + a3)*v)>>12 + a2)*v)>>12 + a1)*v)>>12 + a0
     *   cal_q4 = max(0, pin_q4 - err_q4) */
    addi    a5, a7, 8
    srli    a5, a5, 4               /* v in integer mV */
    movi    a8, 4000
    bgeu    a8, a5, 1f
    mov     a5, a8
1:  l32i    a8, sp, 20              /* is_adc2 */
    bnez    a8, .Lbatt_poly_adc2

    /* ADC1 atten3 Q4 Horner coeffs: (60866, -77812, 34840, -4223, -10) */
    movi    a6, 60866
    mull    a6, a6, a5
    srai    a6, a6, 12
    movi    a8, -77812
    add     a6, a6, a8
    mull    a6, a6, a5
    srai    a6, a6, 12
    movi    a8, 34840
    add     a6, a6, a8
    mull    a6, a6, a5
    srai    a6, a6, 12
    movi    a8, -4223
    add     a6, a6, a8
    mull    a6, a6, a5
    srai    a6, a6, 12
    addi    a6, a6, -10
    j       .Lbatt_sub_err

.Lbatt_poly_adc2:
    /* ADC2 atten3 Q4 Horner coeffs: (67725, -87601, 39696, -4953, +20) */
    movi    a6, 67725
    mull    a6, a6, a5
    srai    a6, a6, 12
    movi    a8, -87601
    add     a6, a6, a8
    mull    a6, a6, a5
    srai    a6, a6, 12
    movi    a8, 39696
    add     a6, a6, a8
    mull    a6, a6, a5
    srai    a6, a6, 12
    movi    a8, -4953
    add     a6, a6, a8
    mull    a6, a6, a5
    srai    a6, a6, 12
    addi    a6, a6, 20

.Lbatt_sub_err:
    sub     a10, a7, a6             /* cal_q4 = pin_q4 - err_q4 */
    bgez    a10, 2f
    movi    a10, 0
2:
    /* Apply custom adc.multiplier (g_node_state.adc_mult_x1000) if non-zero,
     * else board default divider: T3-S3 & Heltec Paper = 2.0x, Heltec V3/V4 = 4.9x, V4 R8 = 5.072x */
    movi    a4, g_node_state
    beqz    a4, .Lbatt_def_div
    movi    a8, NODE_OFF_ADC_MULT_X1000
    add     a4, a4, a8
    l16ui   a8, a4, 0               /* a8 = adc_mult_x1000 (0 = board default) */
    beqz    a8, .Lbatt_def_div
    movi    a9, 1600                /* 100 mV in Q4: divider switch off (e.g. V3.2 wrong polarity) */
    bltu    a10, a9, .Lbatt_try_flip
    mull    a10, a10, a8            /* cal_q4 * adc_mult_x1000 (max ~550M << 2^32) */
    movi    a8, 8000
    add     a10, a10, a8
    movi    a11, 16000
    call8   xt_udiv32               /* a10 = (cal_q4 * adc_mult_x1000 + 8000) / 16000 */
    mov     a7, a10
    movi    a8, 500
    bltu    a7, a8, .Lbatt_err
    movi    a8, 15000
    bltu    a8, a7, .Lbatt_err
    j       .Lbatt_ema

.Lbatt_def_div:
    movi    a4, g_board_desc
    l16ui   a8, a4, BDESC_BATT_SCALE /* divider * 1000 (4900 V4/V3, 5072 R8, 2000 T3S3/Paper) */
    mull    a10, a10, a8
    movi    a8, 8000
    add     a10, a10, a8
    movi    a11, 16000
    call8   xt_udiv32
    mov     a7, a10

.Lbatt_chk_rng:
    /* Preserve real low voltages down to 500 mV so low-battery cutoff (< 1500 mV) triggers! */
    movi    a8, 500
    bltu    a7, a8, .Lbatt_try_flip
    movi    a8, 5500
    bltu    a8, a7, .Lbatt_try_flip

.Lbatt_ema:
    /* EMA (alpha=1/4, Q4 fixed-point) + 25 mV hysteresis deadband to prevent status-bar/EPD flicker */
    movi    a4, g_batt_ema_q4
    l32i    a5, a4, 0
    movi    a6, g_batt_rep_mv
    bnez    a5, .Lbatt_ema_upd
    slli    a5, a7, 4
    s32i    a5, a4, 0
    s32i    a7, a6, 0
    mov     a2, a7
    retw.n

.Lbatt_ema_upd:
    srli    a8, a5, 2
    sub     a5, a5, a8
    slli    a8, a7, 2
    add     a5, a5, a8
    s32i    a5, a4, 0
    addi    a5, a5, 8
    srli    a5, a5, 4               /* ema_mv */
    l32i    a8, a6, 0               /* rep_mv */
    sub     a9, a5, a8
    bgez    a9, 1f
    neg     a9, a9
1:  movi    a10, BATT_DEADBAND_MV
    bltu    a9, a10, .Lbatt_keep_rep
    s32i    a5, a6, 0
    mov     a2, a5
    retw.n

.Lbatt_keep_rep:
    mov     a2, a8
    retw.n

.Lbatt_try_flip:
    /* Allow one-shot divider polarity auto-flip on boards with HW_CAP_BATT_POL_FLIP (V3/Paper). */
    movi    a4, g_board_desc
    l32i    a8, a4, BDESC_HW_CAPS
    bbci    a8, 13, .Lbatt_err
.Lbatt_do_flip:
    l32i    a8, sp, 24
    bnez    a8, .Lbatt_err
    movi    a8, 1
    s32i    a8, sp, 24
    movi    a4, g_batt_v3_pol_flip
    l32i    a9, a4, 0
    xor     a9, a9, a8
    s32i    a9, a4, 0
    l32i    a5, sp, 12
    l32i    a6, sp, 16
    xor     a6, a6, a8
    s32i    a6, sp, 16
    j       .Lbatt_en_ctrl

.Lbatt_i2c_busy:
    /* BLE RFPLL I2C host-1 remained busy: turn off divider switch & return cached voltage (0 if none) */
    l32i    a5, sp, 12
    l32i    a6, sp, 16
    movi    a8, 0xFF
    beq     a5, a8, 1f
    mov     a10, a5
    movi    a8, 1
    xor     a11, a6, a8
    call8   hal_gpio_write
1:  movi    a4, g_batt_rep_mv
    l32i    a2, a4, 0
    retw.n

.Lbatt_nom:
    /* QEMU simulation returns nominal 3850 mV; real hardware faults use .Lbatt_err (0 mV)! */
    movi    a2, 3850
    retw.n

.Lbatt_err:
    movi    a2, 0
    retw.n
    .size hal_read_batt_mv, .-hal_read_batt_mv

/* ----------------------------------------------------------------------------
 * void hal_batt_ema_reset(void)
 * Clears battery ADC EMA state so the next hal_read_batt_mv() returns the
 * live voltage immediately (used on adc.multiplier change or sleep wake).
 * ---------------------------------------------------------------------------- */
    .section .text.hal_batt_ema_reset, "ax", @progbits
    .align 4
    .global hal_batt_ema_reset
    .type hal_batt_ema_reset, @function
hal_batt_ema_reset:
    entry   sp, 16
    movi    a8, 0
    movi    a9, g_batt_ema_q4
    s32i    a8, a9, 0
    movi    a9, g_batt_rep_mv
    s32i    a8, a9, 0
    retw.n
    .size hal_batt_ema_reset, .-hal_batt_ema_reset

    .section .text.hal_is_sim, "ax", @progbits
    .align 4
    .literal_position
    .global hal_is_sim
    .type hal_is_sim, @function
hal_is_sim:
    entry   sp, 16
    movi    a4, g_esp_sim_flash_ptr
    l32i    a4, a4, 0
    movi    a2, 0
    beqz    a4, 1f
    movi    a2, 1
1:  retw.n
    .size hal_is_sim, .-hal_is_sim

/* ----------------------------------------------------------------------------
 * void hal_s3_cpu_drop_xtal40(void)
 *   Indirection for s3_ble_ctrl_stop() -> hal_cpu_set_xtal40() so coex unit
 *   tests (which link app_common.o without wdt_clk.o) keep weak resolution.
 * ---------------------------------------------------------------------------- */
    .section .text.hal_s3_cpu_drop_xtal40, "ax", @progbits
    .align 4
    .literal_position
    .global hal_s3_cpu_drop_xtal40
    .type hal_s3_cpu_drop_xtal40, @function
hal_s3_cpu_drop_xtal40:
    entry   sp, 32
    movi    a8, hal_cpu_set_xtal40
    beqz    a8, 1f
    callx8  a8
1:  retw.n
    .size hal_s3_cpu_drop_xtal40, .-hal_s3_cpu_drop_xtal40

    .text

/* ----------------------------------------------------------------------------
 * RF-5 / B21: u32 _s3_i2c_write_mask_safe(block, host, reg, msb, lsb, val)
 *   Returns 0 on success, 1 if BLE HW RFPLL auto-hop / ET slot stayed busy
 *   (bails cleanly WITHOUT touching I2C host-1 or corrupting BLE hopping).
 *   When BLE is active (g_s3_ble_running != 0):
 *     1. Waits briefly (up to ~2 ms, unmasking IRQs between retries) for
 *        _s3_et_is_active() == 0 under rsil 3.
 *     2. Pauses HW auto-hop (0x6000E0C4 bit 25), waits for 0x6000E168[31]==0;
 *        on timeout, restores exact 0x6000E0C4 & PS.INTLEVEL and returns 1!
 *     3. Performs ROM_I2C_WRITE_MASK, restores 0x6000E0C4 & PS.INTLEVEL -> 0.
 * ---------------------------------------------------------------------------- */
    .section .text._s3_i2c_write_mask_safe, "ax", @progbits
    .align 4
    .literal_position
    .type _s3_i2c_write_mask_safe, @function
_s3_i2c_write_mask_safe:
    entry   sp, 48
    movi    a8, g_s3_ble_running
    beqz    a8, .Li2cs_direct
    l32i    a8, a8, 0
    beqz    a8, .Li2cs_direct

    /* Wait for an idle RWBLE Exchange Table window (matching s3_bt_track_rfpll) */
    movi    a9, 40
    s32i    a9, sp, 8               /* retries = 40 (~2 ms max) */
.Li2cs_try:
    rsil    a8, 3                   /* mask Level-1 BLE IRQs 12/13 */
    s32i    a8, sp, 0               /* saved PS */
    movi    a8, _s3_et_is_active
    beqz    a8, .Li2cs_pause
    callx8  a8
    beqz    a10, .Li2cs_pause       /* ET & RFPLL idle under IRQ mask! */
    /* Active BLE slot: restore PS.INTLEVEL so RWBLE ISR can finish cleanly */
    l32i    a8, sp, 0
    extui   a8, a8, 0, 4
    rsr     a9, ps
    movi    a10, ~0xF
    and     a9, a9, a10
    or      a9, a9, a8
    wsr     a9, ps
    rsync
    l32i    a9, sp, 8
    addi    a9, a9, -1
    beqz    a9, .Li2cs_busy_out
    s32i    a9, sp, 8
    movi    a10, 50
    movi    a8, ROM_ETS_DELAY_US_RF
    callx8  a8
    j       .Li2cs_try

.Li2cs_pause:
    movi    a8, 0x6000E0C4
    l32i    a9, a8, 0
    s32i    a9, sp, 4               /* save exact old 0x6000E0C4 */
    bbsi    a9, 25, .Li2cs_wait_hw
    movi    a10, 0x02000000         /* set bit 25 (disable HW auto-hop) */
    or      a9, a9, a10
    s32i    a9, a8, 0
    memw
.Li2cs_wait_hw:
    movi    a8, 0x6000E168          /* wait until HW freq-set busy (bit 31) clears */
    movi    a10, 2000
1:  memw
    l32i    a9, a8, 0
    bgez    a9, .Li2cs_call
    addi    a10, a10, -1
    bnez    a10, 1b
    /* Timed out while HW sequencer busy -> restore exact 0x6000E0C4 & bail cleanly! */
    movi    a8, 0x6000E0C4
    l32i    a9, sp, 4
    s32i    a9, a8, 0
    memw
    l32i    a8, sp, 0
    extui   a8, a8, 0, 4
    rsr     a9, ps
    movi    a10, ~0xF
    and     a9, a9, a10
    or      a9, a9, a8
    wsr     a9, ps
    rsync
.Li2cs_busy_out:
    movi    a2, 1
    retw.n

.Li2cs_call:
    mov     a10, a2
    mov     a11, a3
    mov     a12, a4
    mov     a13, a5
    mov     a14, a6
    mov     a15, a7
    movi    a8, ROM_I2C_WRITE_MASK
    callx8  a8

    movi    a8, 0x6000E0C4
    l32i    a9, sp, 4               /* restore exact 0x6000E0C4 */
    s32i    a9, a8, 0
    memw
    l32i    a8, sp, 0
    extui   a8, a8, 0, 4            /* restore ONLY PS.INTLEVEL[3:0] */
    rsr     a9, ps
    movi    a10, ~0xF
    and     a9, a9, a10
    or      a9, a9, a8
    wsr     a9, ps
    rsync
    movi    a2, 0
    retw.n

.Li2cs_direct:
    mov     a10, a2
    mov     a11, a3
    mov     a12, a4
    mov     a13, a5
    mov     a14, a6
    mov     a15, a7
    movi    a8, ROM_I2C_WRITE_MASK
    callx8  a8
    movi    a2, 0
    retw.n
    .size _s3_i2c_write_mask_safe, .-_s3_i2c_write_mask_safe

    .text

/* ESP32-S3 5-range TSENS table (verified against ESP-IDF soc/esp32s3/temperature_sensor_periph.c
 * & meshcore_rust/firmware/common/src/mcu_temp.rs):
 *   Formula: T_dC = ((4386 * raw + bias) / 1000) - 1000 - g_tsens_delta_dC
 *   where bias = 1000000 - 205200 - 278800 * offset + 500 (always > 0 for raw 0..255).
 *   Each entry is 16 bytes: .word dac, bias, min_dC, max_dC. */
    .section .rodata
    .align 4
.Lts_ranges:
    .word 5,  1352900,  500, 1250   /* idx 0: offset=-2, DAC=0x5,  +50..+125 degC */
    .word 7,  1074100,  200, 1000   /* idx 1: offset=-1, DAC=0x7,  +20..+100 degC */
    .word 15,  795300, -100,  800   /* idx 2: offset= 0, DAC=0xF,  -10..+80  degC (default) */
    .word 11,  516500, -300,  500   /* idx 3: offset=+1, DAC=0xB,  -30..+50  degC */
    .word 10,  237700, -400,  200   /* idx 4: offset=+2, DAC=0xA,  -40..+20  degC */

    .text

/* ----------------------------------------------------------------------------
 * i32 hal_read_temp_dC(void)
 * Reads ESP32-S3 internal die temperature sensor (SENS SAR_TSENS_CTRL + eFuse
 * BLOCK2 TEMP_CALIB) with ESP-IDF / meshcore_rust 5-range auto-switching
 * (DAC 0x5/0x7/0xF/0xB/0xA covering -40..+125 degC), clearing SENS_TSENS_CLK_EN
 * (0x60008904 bit 29) after every read!
 * Returns signed 0.1 degC, or MC_TEMP_INVALID (-32768) in QEMU sim or timeout.
 * Locals: sp+0=range_idx (0..4), sp+4=retried (0/1).
 * ZERO muluh / mulsh / quou / remu instructions!
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_read_temp_dC
    .type hal_read_temp_dC, @function
hal_read_temp_dC:
    entry   sp, 48

    movi    a4, g_esp_sim_flash_ptr
    l32i    a4, a4, 0
    bnez    a4, .Lts_inv

    /* One-time eFuse TEMP_CALIB cache (BLOCK2 word 4: BLK_VERSION_MAJOR[1:0], TEMP_CALIB[12:4]) */
    movi    a4, g_tsens_inited
    l32i    a5, a4, 0
    bnez    a5, .Lts_cfg_i2c

    /* Enable APB_SARADC clock (bit 28) & clear reset in SYSTEM_PERIP_CLK_EN0/RST_EN0 */
    movi    a5, SYSTEM_BASE_RF
    movi    a9, (1 << 28)
    l32i    a8, a5, 0x18
    or      a8, a8, a9
    s32i    a8, a5, 0x18
    l32i    a8, a5, 0x20
    movi    a10, -1
    xor     a9, a9, a10
    and     a8, a8, a9
    s32i    a8, a5, 0x20
    memw

    /* Read factory eFuse BLOCK2 word 4: BLK_VERSION_MAJOR[1:0], TEMP_CALIB[12:4] */
    movi    a5, EFUSE_BLK2_BASE
    l32i    a6, a5, 0x10
    extui   a8, a6, 0, 2            /* BLK_VERSION_MAJOR */
    movi    a7, 0                   /* default delta_dC = 0 */
    beqz    a8, 1f
    extui   a7, a6, 4, 8            /* magnitude (0.1 degC) */
    bbci    a6, 12, 1f              /* bit 12 = sign (1 = negative) */
    neg     a7, a7
1:
    movi    a5, g_tsens_delta_dC
    s32i    a7, a5, 0
    movi    a5, g_tsens_range
    movi    a8, 2                   /* default range 2: DAC=0xF (-10..+80 degC) */
    s32i    a8, a5, 0
    movi    a8, 1
    s32i    a8, a4, 0               /* g_tsens_inited = 1 */

.Lts_cfg_i2c:
    /* Load current persistent range index (0..4, default 2) */
    movi    a4, g_tsens_range
    l32i    a5, a4, 0
    movi    a8, 5
    bltu    a5, a8, 2f
    movi    a5, 2
    s32i    a5, a4, 0
2:  s32i    a5, sp, 0               /* sp+0 = range_idx */
    movi    a8, 0
    s32i    a8, sp, 4               /* sp+4 = retried = 0 */

    /* Always ensure analog I2C master + SARADC bus are enabled before REGI2C TSENS_DAC write */
    movi    a5, 0x60008034          /* RTC_CNTL_ANA_CONF */
    l32i    a8, a5, 0
    movi    a9, 0xFFFBFFFF          /* clear I2C_RESET_POR_FORCE_PD(18) */
    and     a8, a8, a9
    movi    a9, 0x00480000          /* set I2C_RESET_POR_FORCE_PU(19) | SAR_I2C_PU(22) */
    or      a8, a8, a9
    s32i    a8, a5, 0
    movi    a5, 0x60008000          /* RTC_CNTL_OPTIONS0 |= BB_I2C_FORCE_PU(7) */
    l32i    a8, a5, 0
    movi    a9, 0x80
    or      a8, a8, a9
    s32i    a8, a5, 0
    movi    a5, 0x6000E044          /* ANA_CONFIG_REG[18]=0, ANA_CONFIG2_REG[16]=1 */
    l32i    a8, a5, 0
    movi    a9, ~(1 << 18)
    and     a8, a8, a9
    s32i    a8, a5, 0
    l32i    a8, a5, 4
    movi    a9, (1 << 16)
    or      a8, a8, a9
    s32i    a8, a5, 4
    memw

    /* Program I2C_SARADC_TSENS_DAC (block 0x69, host 1, reg 6, bits 3..0) for current range */
    l32i    a5, sp, 0
    slli    a5, a5, 4
    movi    a8, .Lts_ranges
    add     a8, a8, a5
    l32i    a15, a8, 0              /* range.dac */
    movi    a10, 0x69
    movi    a11, 1
    movi    a12, 6
    movi    a13, 3
    movi    a14, 0
    call8   _s3_i2c_write_mask_safe
    bnez    a10, .Lts_inv           /* bail cleanly if BLE RFPLL stayed busy */

.Lts_measure:
    movi    a4, SENS_SAR_BASE
    /* Enable TSENS clock gate (bit 29 of SAR_PERI_CLK_GATE_CONF at +0x104) */
    l32i    a8, a4, 0x104
    movi    a9, (1 << 29)
    or      a8, a8, a9
    s32i    a8, a4, 0x104
    /* Power up TSENS (matches ESP-IDF temperature_sensor_ll_enable(true)):
     * SAR_TSENS_CTRL2 (+0x54) = CLK_INV(14) | XPD_FORCE=1(12) | XPD_WAIT=2 = 0x5002
     * SAR_TSENS_CTRL  (+0x50) = CLK_DIV=6(21:14) | POWER_UP(22) | POWER_UP_FORCE(23) */
    movi    a8, 0x5002
    s32i    a8, a4, 0x54
    movi    a8, 0x00C18000
    s32i    a8, a4, 0x50
    memw

.Lts_sample_once:
    /* Wait >= 1 ms (>300 us recommended by ESP-IDF) for analog bias / DAC range to settle.
     * While BLE is active, pump hal_ble_poll() instead of blind busy-waiting. */
    movi    a8, g_s3_ble_running
    beqz    a8, .Lts_delay_plain
    l32i    a8, a8, 0
    beqz    a8, .Lts_delay_plain
    movi    a8, hal_ble_poll
    beqz    a8, .Lts_delay_plain
    call8   hal_millis
    mov     a7, a10                 /* a7 = start_ms */
.Lts_settle_lp:
    call8   hal_millis
    mov     a6, a10
    mov     a10, a6
    movi    a8, hal_ble_poll
    callx8  a8
    sub     a8, a6, a7
    bltui   a8, 2, .Lts_settle_lp
    j       .Lts_trig_dump
.Lts_delay_plain:
    movi    a10, 1
    call8   hal_delay_ms
.Lts_trig_dump:

    /* Trigger DUMP_OUT (bit 24) and poll READY (bit 8) */
    movi    a4, SENS_SAR_BASE
    movi    a8, 0x01C18000
    s32i    a8, a4, 0x50
    memw

    movi    a6, 50000
.Lts_wait:
    l32i    a8, a4, 0x50
    bbsi    a8, 8, .Lts_got
    addi    a6, a6, -1
    bnez    a6, .Lts_wait
    j       .Lts_off_inv

.Lts_got:
    /* Clear DUMP_OUT and read 8-bit raw OUT */
    movi    a8, 0x00C18000
    s32i    a8, a4, 0x50
    memw
    l32i    a8, a4, 0x50
    extui   a5, a8, 0, 8            /* a5 = raw (0..255) */

    /* Convert using current range table entry:
     *   c_dC = ((4386 * raw + entry.bias) / 1000) - 1000 */
    l32i    a6, sp, 0               /* range_idx (0..4) */
    slli    a7, a6, 4
    movi    a8, .Lts_ranges
    add     a7, a8, a7              /* a7 = &ranges[range_idx] */
    movi    a8, 4386
    mull    a10, a5, a8
    l32i    a8, a7, 4               /* entry.bias */
    add     a10, a10, a8
    movi    a11, 1000
    call8   xt_udiv32
    movi    a8, 1000
    sub     a5, a10, a8             /* a5 = uncalibrated c_dC */

    /* If already retried in switched range, finish immediately */
    l32i    a8, sp, 4
    bnez    a8, .Lts_finish

    /* Check if c_dC is within [entry.min_dC, entry.max_dC]; if so, range is optimal */
    l32i    a8, a7, 8               /* min_dC (signed) */
    blt     a5, a8, .Lts_reselect
    l32i    a8, a7, 12              /* max_dC (signed) */
    bge     a8, a5, .Lts_finish

.Lts_reselect:
    /* ESP-IDF / meshcore_rust range_for(c_dC):
     *   >= 1000 -> 0 (+50..125C, DAC 0x5)
     *   >=  800 -> 1 (+20..100C, DAC 0x7)
     *   <= -300 -> 4 (-40..+20C, DAC 0xA)
     *   <= -100 -> 3 (-30..+50C, DAC 0xB)
     *   else    -> 2 (-10..+80C, DAC 0xF) */
    movi    a8, 1000
    blt     a5, a8, 31f
    movi    a9, 0
    j       35f
31: movi    a8, 800
    blt     a5, a8, 32f
    movi    a9, 1
    j       35f
32: movi    a8, -300
    blt     a8, a5, 33f
    movi    a9, 4
    j       35f
33: movi    a8, -100
    blt     a8, a5, 34f
    movi    a9, 3
    j       35f
34: movi    a9, 2
35: beq     a9, a6, .Lts_finish     /* already in optimal range */

    /* Switch range, persist in g_tsens_range, reprogram REGI2C TSENS_DAC & re-sample once */
    movi    a8, g_tsens_range
    s32i    a9, a8, 0
    s32i    a9, sp, 0
    movi    a8, 1
    s32i    a8, sp, 4               /* retried = 1 */
    slli    a9, a9, 4
    movi    a8, .Lts_ranges
    add     a8, a8, a9
    l32i    a15, a8, 0              /* new range.dac */
    movi    a10, 0x69
    movi    a11, 1
    movi    a12, 6
    movi    a13, 3
    movi    a14, 0
    call8   _s3_i2c_write_mask_safe
    bnez    a10, .Lts_off_inv       /* BLE RFPLL busy: power down & clear TSENS_CLK_EN */
    j       .Lts_sample_once

.Lts_finish:
    /* Power down TSENS AND clear SENS_TSENS_CLK_EN (bit 29 of 0x60008904) */
    movi    a4, SENS_SAR_BASE
    movi    a8, 0x00018000
    s32i    a8, a4, 0x50
    movi    a8, 0x4002
    s32i    a8, a4, 0x54
    l32i    a8, a4, 0x104
    movi    a9, ~(1 << 29)          /* clear SENS_TSENS_CLK_EN */
    and     a8, a8, a9
    s32i    a8, a4, 0x104
    memw

    /* Apply eFuse TEMP_CALIB offset (delta_dC) and validate range */
    movi    a8, g_tsens_delta_dC
    l32i    a8, a8, 0
    sub     a2, a5, a8

    movi    a8, -550
    blt     a2, a8, .Lts_inv
    movi    a8, 1500
    blt     a8, a2, .Lts_inv
    retw.n

.Lts_off_inv:
    /* Error/timeout path: power down TSENS AND clear SENS_TSENS_CLK_EN (bit 29) */
    movi    a4, SENS_SAR_BASE
    movi    a8, 0x00018000
    s32i    a8, a4, 0x50
    movi    a8, 0x4002
    s32i    a8, a4, 0x54
    l32i    a8, a4, 0x104
    movi    a9, ~(1 << 29)
    and     a8, a8, a9
    s32i    a8, a4, 0x104
    memw

.Lts_inv:
    movi    a2, MC_TEMP_INVALID
    retw.n
    .size hal_read_temp_dC, .-hal_read_temp_dC

/* ----------------------------------------------------------------------------
 * u32 hal_flash_read(u32 addr=a2, u8 *dst=a3, u32 len=a4) -> 0=ok
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_flash_read
    .type hal_flash_read, @function
hal_flash_read:
    entry   sp, 96
    beqz    a4, .Lxfr_ok0

    movi    a5, g_esp_sim_flash_ptr
    l32i    a5, a5, 0
    beqz    a5, .Lxfr_rom

    movi    a6, g_esp_sim_flash_size
    l32i    a6, a6, 0
    add     a7, a2, a4
    bltu    a7, a2, .Lxfr_err0
    bltu    a6, a7, .Lxfr_err0
    add     a5, a5, a2
.Lxfr_sim_cp:
    l8ui    a8, a5, 0
    s8i     a8, a3, 0
    addi    a5, a5, 1
    addi    a3, a3, 1
    addi    a4, a4, -1
    bnez    a4, .Lxfr_sim_cp
.Lxfr_ok0:
    movi    a2, 0
    retw.n
.Lxfr_err0:
    movi    a2, 1
    retw.n

.Lxfr_rom:
    /* sp+0..63 = 64B word-aligned RAM bounce buffer; a2=addr, a3=dst, a4=rem */
.Lxfr_chunk:
    beqz    a4, .Lxfr_ok0
    extui   a5, a2, 0, 2            /* head_off = addr & 3 */
    movi    a8, -4
    and     a6, a2, a8              /* aligned_addr */
    movi    a7, 56
    bltu    a4, a7, 1f
    j       2f
1:  mov     a7, a4                  /* take = min(rem, 56) */
2:
    add     a9, a5, a7
    addi    a9, a9, 3
    and     a12, a9, a8             /* aligned_len */
    mov     a10, a6
    mov     a11, sp
    movi    a8, _iram_rom_read
    callx8  a8
    bnez    a10, .Lxfr_err0

    add     a8, sp, a5
    mov     a9, a7
.Lxfr_bcp:
    l8ui    a10, a8, 0
    s8i     a10, a3, 0
    addi    a8, a8, 1
    addi    a3, a3, 1
    addi    a9, a9, -1
    bnez    a9, .Lxfr_bcp

    add     a2, a2, a7
    sub     a4, a4, a7
    j       .Lxfr_chunk
    .size hal_flash_read, .-hal_flash_read

/* ----------------------------------------------------------------------------
 * u32 hal_flash_write(u32 addr=a2, const u8 *src=a3, u32 len=a4) -> 0=ok
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_flash_write
    .type hal_flash_write, @function
hal_flash_write:
    entry   sp, 96
    beqz    a4, .Lxfw_ok0

    movi    a5, g_esp_sim_flash_ptr
    l32i    a5, a5, 0
    beqz    a5, .Lxfw_rom

    movi    a6, g_esp_sim_flash_size
    l32i    a6, a6, 0
    add     a7, a2, a4
    bltu    a7, a2, .Lxfw_err0
    bltu    a6, a7, .Lxfw_err0
    add     a5, a5, a2
.Lxfw_sim_cp:
    l8ui    a8, a5, 0
    l8ui    a9, a3, 0
    and     a8, a8, a9
    s8i     a8, a5, 0
    addi    a5, a5, 1
    addi    a3, a3, 1
    addi    a4, a4, -1
    bnez    a4, .Lxfw_sim_cp
.Lxfw_ok0:
    movi    a2, 0
    retw.n
.Lxfw_err0:
    movi    a2, 1
    retw.n

.Lxfw_rom:
    movi    a8, s3_coex_prepare_flash
    beqz    a8, 1f
    callx8  a8
1:
.Lxfw_chunk:
    beqz    a4, .Lxfw_rom_ok
    mov     a8, sp
    movi    a9, 16
    movi    a10, -1
.Lxfw_ff:
    s32i    a10, a8, 0
    addi    a8, a8, 4
    addi    a9, a9, -1
    bnez    a9, .Lxfw_ff

    extui   a5, a2, 0, 2            /* head_off */
    movi    a7, 56
    bltu    a4, a7, 1f
    j       2f
1:  mov     a7, a4                  /* take = min(rem, 56) */
2:
    add     a8, sp, a5
    mov     a9, a7
.Lxfw_bcp:
    l8ui    a10, a3, 0
    s8i     a10, a8, 0
    addi    a3, a3, 1
    addi    a8, a8, 1
    addi    a9, a9, -1
    bnez    a9, .Lxfw_bcp

    movi    a8, -4
    and     a10, a2, a8             /* aligned_addr */
    mov     a11, sp                 /* ram_src */
    add     a9, a5, a7
    addi    a9, a9, 3
    and     a12, a9, a8             /* aligned_len */
    movi    a13, g_esp_flash_unlocked
    movi    a8, _iram_rom_unlock_and_write
    callx8  a8
    bnez    a10, .Lxfw_rom_err

    add     a2, a2, a7
    sub     a4, a4, a7
    j       .Lxfw_chunk

.Lxfw_rom_ok:
    movi    a5, 0
    j       .Lxfw_rom_done
.Lxfw_rom_err:
    movi    a5, 1
.Lxfw_rom_done:
    movi    a8, s3_coex_release_flash
    beqz    a8, 3f
    callx8  a8
3:  mov     a2, a5
    retw.n
    .size hal_flash_write, .-hal_flash_write

/* ----------------------------------------------------------------------------
 * u32 hal_flash_erase_sector(u32 addr=a2) -> 0=ok
 * ---------------------------------------------------------------------------- */
    .align 4
    .global hal_flash_erase_sector
    .type hal_flash_erase_sector, @function
hal_flash_erase_sector:
    entry   sp, 32
    srli    a3, a2, 12
    slli    a2, a3, 12

    movi    a5, g_esp_sim_flash_ptr
    l32i    a5, a5, 0
    beqz    a5, .Lxfe_rom

    movi    a6, g_esp_sim_flash_size
    l32i    a6, a6, 0
    movi    a7, 4096
    add     a8, a2, a7
    bltu    a8, a2, .Lxfe_err
    bltu    a6, a8, .Lxfe_err
    add     a5, a5, a2
    movi    a9, -1
.Lxfe_sim:
    s32i    a9, a5, 0
    addi    a5, a5, 4
    addi    a7, a7, -4
    bnez    a7, .Lxfe_sim
    movi    a2, 0
    retw.n
.Lxfe_err:
    movi    a2, 1
    retw.n

.Lxfe_rom:
    movi    a8, s3_coex_prepare_flash
    beqz    a8, 1f
    callx8  a8
1:
    mov     a10, a3                 /* sector_num = addr >> 12 */
    movi    a11, g_esp_flash_unlocked
    movi    a8, _iram_rom_unlock_and_erase
    callx8  a8
    mov     a5, a10                 /* preserve return value across release hook */
    movi    a8, s3_coex_release_flash
    beqz    a8, 2f
    callx8  a8
2:  mov     a2, a5
    retw.n
    .size hal_flash_erase_sector, .-hal_flash_erase_sector

/* Internal real-flash FlashOps safety guard:
 * u32 _esp_fops_range_ok(u32 addr=a2, u32 len=a3) -> 1=allowed, 0=deny
 * Rejects overflow, bootloader/partition table (< 0x9000), >= flash_mb * 1MB,
 * and otadata (0xE000..0xFFFF and g_esp_otadata_base..+0x2000).
 * Note: hal_esp_ota_select_slot() calls hal_flash_{erase_sector,write} directly,
 * NOT esp_fops_*, so OTA slot updates remain unaffected. */
    .align 4
    .type _esp_fops_range_ok, @function
_esp_fops_range_ok:
    entry   sp, 32
    beqz    a3, .Lfrok_yes
    add     a4, a2, a3              /* end */
    bltu    a4, a2, .Lfrok_no       /* overflow */
    movi    a8, 0x9000
    bltu    a2, a8, .Lfrok_no       /* bootloader / partition table */
    movi    a8, g_board_desc
    l8ui    a8, a8, BDESC_FLASH_MB
    bnez    a8, 1f
    movi    a8, 16
1:  slli    a8, a8, 20              /* flash_mb * 1MB */
    bltu    a8, a4, .Lfrok_no       /* end > flash_size */
    /* Refuse fixed default otadata (0xE000..0xFFFF) */
    mov     a10, a2
    mov     a11, a3
    movi    a12, DEF_OTADATA_BASE
    movi    a13, 0x2000
    call8   _esp_ranges_overlap
    bnez    a10, .Lfrok_no
    /* Refuse dynamic g_esp_otadata_base..+0x2000 if non-zero */
    movi    a8, g_esp_otadata_base
    l32i    a12, a8, 0
    beqz    a12, .Lfrok_yes
    mov     a10, a2
    mov     a11, a3
    movi    a13, 0x2000
    call8   _esp_ranges_overlap
    bnez    a10, .Lfrok_no
.Lfrok_yes:
    movi    a2, 1
    retw.n
.Lfrok_no:
    movi    a2, 0
    retw.n
    .size _esp_fops_range_ok, .-_esp_fops_range_ok

/* FlashOps wrappers (ctx=a2 ignored; canonical 0=ok, non-zero=err) */
    .align 4
    .type esp_fops_read, @function
esp_fops_read:
    entry   sp, 32
    mov     a10, a3
    mov     a11, a4
    mov     a12, a5
    call8   hal_flash_read
    mov     a2, a10
    retw.n
    .size esp_fops_read, .-esp_fops_read

    .align 4
    .type esp_fops_write, @function
esp_fops_write:
    entry   sp, 32
    beqz    a5, .Lxfow_ok
    /* Guard real-flash writes against < 0x9000, >= flash_mb*1MB, and otadata */
    movi    a8, g_esp_sim_flash_ptr
    l32i    a8, a8, 0
    bnez    a8, 1f
    mov     a10, a3
    mov     a11, a5
    call8   _esp_fops_range_ok
    beqz    a10, .Lxfow_err
1:  mov     a10, a3
    mov     a11, a4
    mov     a12, a5
    call8   hal_flash_write
    mov     a2, a10
    retw.n
.Lxfow_ok:
    movi    a2, 0
    retw.n
.Lxfow_err:
    movi    a2, 1
    retw.n
    .size esp_fops_write, .-esp_fops_write

    .align 4
    .type esp_fops_erase, @function
esp_fops_erase:
    /* a2=ctx, a3=addr, a4=len -> 0=ok, non-zero=err */
    entry   sp, 32
    beqz    a4, .Lxfoe_ok
    add     a5, a3, a4              /* end */
    bltu    a5, a3, .Lxfoe_deny
    /* Guard real-flash erases (full touched 4KB sector span) against < 0x9000,
     * >= flash_mb*1MB, and otadata BEFORE erasing any sector! */
    movi    a8, g_esp_sim_flash_ptr
    l32i    a8, a8, 0
    bnez    a8, .Lxfoe_loop
    movi    a8, -4096
    and     a10, a3, a8             /* sec_start = addr & ~0xFFF */
    addi    a9, a5, -1
    and     a9, a9, a8
    movi    a8, 4096
    add     a9, a9, a8              /* sec_end = ((end - 1) & ~0xFFF) + 4096 */
    bltu    a9, a10, .Lxfoe_deny    /* wrap check */
    sub     a11, a9, a10            /* sec_span */
    call8   _esp_fops_range_ok
    beqz    a10, .Lxfoe_deny
.Lxfoe_loop:
    bgeu    a3, a5, .Lxfoe_ok
    mov     a10, a3
    call8   hal_flash_erase_sector
    bnez    a10, .Lxfoe_err
    movi    a8, g_esp_sim_flash_ptr
    l32i    a8, a8, 0
    bnez    a8, 2f
    movi    a8, hal_wdt_feed
    beqz    a8, 2f
    callx8  a8
2:  movi    a8, 4096
    add     a3, a3, a8
    j       .Lxfoe_loop
.Lxfoe_ok:
    movi    a2, 0
    retw.n
.Lxfoe_deny:
    movi    a2, 1
    retw.n
.Lxfoe_err:
    mov     a2, a10
    retw.n
    .size esp_fops_erase, .-esp_fops_erase

/* ============================================================================
 * u32 hal_esp_ota_crc32(u32 seq=a2) -> u32 crc
 *   ESP-IDF otadata CRC-32: init=0x00000000, poly=0xEDB88320, xorout=0xFFFFFFFF
 * ============================================================================ */
    .align 4
    .global hal_esp_ota_crc32
    .type hal_esp_ota_crc32, @function
hal_esp_ota_crc32:
    entry   sp, 16
    movi    a3, 0                   /* crc = 0x00000000 */
    movi    a4, 0xEDB88320
    movi    a5, 4
.Lxec_byte:
    extui   a6, a2, 0, 8
    xor     a3, a3, a6
    srli    a2, a2, 8
    movi    a7, 8
.Lxec_bit:
    extui   a8, a3, 0, 1
    srli    a3, a3, 1
    beqz    a8, 1f
    xor     a3, a3, a4
1:  addi    a7, a7, -1
    bnez    a7, .Lxec_bit
    addi    a5, a5, -1
    bnez    a5, .Lxec_byte
    movi    a8, -1
    xor     a2, a3, a8
    retw.n
    .size hal_esp_ota_crc32, .-hal_esp_ota_crc32

/* Internal: u32 _esp_parse_entry(const u8 *buf32=a2) -> seq (>0) or 0 */
    .align 4
    .type _esp_parse_entry, @function
_esp_parse_entry:
    entry   sp, 32
    l32i    a3, a2, 0               /* ota_seq */
    beqz    a3, .Lxepe_bad
    movi    a4, -1
    beq     a3, a4, .Lxepe_bad
    l32i    a5, a2, 24              /* ota_state */
    beq     a5, a4, .Lxepe_crc
    movi    a6, 2
    bltu    a6, a5, .Lxepe_bad
.Lxepe_crc:
    l32i    a6, a2, 28              /* expected crc */
    mov     a10, a3
    call8   hal_esp_ota_crc32
    bne     a10, a6, .Lxepe_bad
    mov     a2, a3
    retw.n
.Lxepe_bad:
    movi    a2, 0
    retw.n
    .size _esp_parse_entry, .-_esp_parse_entry

/* Internal: u32 _esp_ranges_overlap(b1=a2, s1=a3, b2=a4, s2=a5) -> 1=overlap, 0=disjoint */
    .align 4
    .type _esp_ranges_overlap, @function
_esp_ranges_overlap:
    entry   sp, 16
    beqz    a3, .Lxro_no
    beqz    a5, .Lxro_no
    add     a6, a2, a3              /* e1 */
    bltu    a6, a2, .Lxro_yes       /* overflow -> conservative overlap */
    add     a7, a4, a5              /* e2 */
    bltu    a7, a4, .Lxro_yes
    bgeu    a4, a6, .Lxro_no        /* b2 >= e1 -> disjoint */
    bgeu    a2, a7, .Lxro_no        /* b1 >= e2 -> disjoint */
.Lxro_yes:
    movi    a2, 1
    retw.n
.Lxro_no:
    movi    a2, 0
    retw.n
    .size _esp_ranges_overlap, .-_esp_ranges_overlap

/* Internal: u32 _esp_overlaps_ota(base=a2, size=a3, ota0_b=a4, ota0_s=a5, ota1_b=a6, ota1_s=a7)
 * Returns 1 if [base, base+size) overlaps <0x10000, otadata, ota_0, or ota_1; else 0. */
    .align 4
    .type _esp_overlaps_ota, @function
_esp_overlaps_ota:
    entry   sp, 32
    beqz    a3, .Lxoo_yes
    movi    a8, 0x10000
    bltu    a2, a8, .Lxoo_yes       /* never touch bootloader / pt / otadata region */
    mov     a10, a2
    mov     a11, a3
    mov     a12, a4
    mov     a13, a5
    call8   _esp_ranges_overlap
    bnez    a10, .Lxoo_yes
    mov     a10, a2
    mov     a11, a3
    mov     a12, a6
    mov     a13, a7
    call8   _esp_ranges_overlap
    bnez    a10, .Lxoo_yes
    movi    a8, g_esp_otadata_base
    l32i    a12, a8, 0
    movi    a13, 0x2000
    mov     a10, a2
    mov     a11, a3
    call8   _esp_ranges_overlap
    bnez    a10, .Lxoo_yes
    movi    a2, 0
    retw.n
.Lxoo_yes:
    movi    a2, 1
    retw.n
    .size _esp_overlaps_ota, .-_esp_overlaps_ota

/* ============================================================================
 * u32 hal_esp_ota_init(void) -> booted_slot (0 or 1)
 * ============================================================================ */
    .align 4
    .global hal_esp_ota_init
    .type hal_esp_ota_init, @function
hal_esp_ota_init:
    entry   sp, 128
    /* sp+0..31: e0 / pt entry, sp+32..63: e1, sp+64: fb_base, sp+68: fb_size */
    movi    a8, 0
    s32i    a8, sp, 64              /* fb_base = 0 */
    s32i    a8, sp, 68              /* fb_size = 0 */

    movi    a8, DEF_OTADATA_BASE
    movi    a9, g_esp_otadata_base
    s32i    a8, a9, 0

    /* Select default fallback partition map from g_board_desc[BDESC_FLASH_MB] (4/8/16 MB) */
    movi    a8, g_board_desc
    l8ui    a8, a8, BDESC_FLASH_MB
    beqi    a8, 16, .Lxeoi_def16
    beqi    a8, 4, .Lxeoi_def4
    /* Default: 8 MB (Heltec V3 / Paper) */
    movi    a2, DEF8_OTA0_BASE
    movi    a3, DEF8_OTA0_SIZE
    movi    a4, DEF8_OTA1_BASE
    movi    a5, DEF8_OTA1_SIZE
    movi    a8, DEF8_MC_BASE
    movi    a9, g_esp_mc_base;   s32i a8, a9, 0
    movi    a8, DEF_MC_SIZE
    movi    a9, g_esp_mc_size;   s32i a8, a9, 0
    movi    a8, DEF8_COMP_BASE
    movi    a9, g_esp_comp_base; s32i a8, a9, 0
    movi    a8, DEF8_COMP_SIZE
    movi    a9, g_esp_comp_size; s32i a8, a9, 0
    j       .Lxeoi_scan_pt
.Lxeoi_def16:
    movi    a2, DEF16_OTA0_BASE
    movi    a3, DEF16_OTA0_SIZE
    movi    a4, DEF16_OTA1_BASE
    movi    a5, DEF16_OTA1_SIZE
    movi    a8, DEF16_MC_BASE
    movi    a9, g_esp_mc_base;   s32i a8, a9, 0
    movi    a8, DEF_MC_SIZE
    movi    a9, g_esp_mc_size;   s32i a8, a9, 0
    movi    a8, DEF16_COMP_BASE
    movi    a9, g_esp_comp_base; s32i a8, a9, 0
    movi    a8, DEF16_COMP_SIZE
    movi    a9, g_esp_comp_size; s32i a8, a9, 0
    j       .Lxeoi_scan_pt
.Lxeoi_def4:
    movi    a2, DEF4_OTA0_BASE
    movi    a3, DEF4_OTA0_SIZE
    movi    a4, DEF4_OTA1_BASE
    movi    a5, DEF4_OTA1_SIZE
    movi    a8, DEF4_MC_BASE
    movi    a9, g_esp_mc_base;   s32i a8, a9, 0
    movi    a8, DEF_MC_SIZE
    movi    a9, g_esp_mc_size;   s32i a8, a9, 0
    movi    a8, DEF4_COMP_BASE
    movi    a9, g_esp_comp_base; s32i a8, a9, 0
    movi    a8, DEF4_COMP_SIZE
    movi    a9, g_esp_comp_size; s32i a8, a9, 0
.Lxeoi_scan_pt:

    movi    a6, 0x8000              /* pt_addr */
    movi    a7, 16                  /* max entries */
.Lxeoi_pt:
    beqz    a7, .Lxeoi_pt_done
    mov     a10, a6
    mov     a11, sp
    movi    a12, 32
    call8   hal_flash_read
    bnez    a10, .Lxeoi_pt_done

    l8ui    a8, sp, 0
    movi    a9, 0xAA
    bne     a8, a9, .Lxeoi_pt_done
    l8ui    a8, sp, 1
    movi    a9, 0x50
    bne     a8, a9, .Lxeoi_pt_done

    l8ui    a8, sp, 2               /* type */
    l8ui    a9, sp, 3               /* subtype */
    l32i    a10, sp, 4              /* offset */
    l32i    a11, sp, 8              /* size */
    bnez    a8, .Lxeoi_data

    movi    a12, 0x10
    bne     a9, a12, 1f
    mov     a2, a10
    mov     a3, a11
    j       .Lxeoi_next
1:  movi    a12, 0x11
    bne     a9, a12, .Lxeoi_next
    mov     a4, a10
    mov     a5, a11
    j       .Lxeoi_next

.Lxeoi_data:
    bnei    a8, 1, .Lxeoi_next
    bnez    a9, 2f
    movi    a12, g_esp_otadata_base
    s32i    a10, a12, 0
    j       .Lxeoi_next
2:
    l32i    a12, sp, 12
    l32i    a13, sp, 16
    movi    a14, 0x6873656D         /* "mesh" */
    bne     a12, a14, 3f
    movi    a14, 0x65726F63         /* "core" */
    bne     a13, a14, 3f
    l8ui    a14, sp, 20
    bnez    a14, 3f
    movi    a14, g_esp_mc_base
    s32i    a10, a14, 0
    movi    a14, g_esp_mc_size
    s32i    a11, a14, 0
    j       .Lxeoi_next
3:
    movi    a14, 0x706D6F63         /* "comp" */
    bne     a12, a14, 4f
    movi    a14, 0x6F696E61         /* "anio" */
    bne     a13, a14, 4f
    l8ui    a14, sp, 20
    movi    a15, 0x6E               /* 'n' */
    bne     a14, a15, 4f
    l8ui    a14, sp, 21
    bnez    a14, 4f
    movi    a14, g_esp_comp_base
    s32i    a10, a14, 0
    movi    a14, g_esp_comp_size
    s32i    a11, a14, 0
    j       .Lxeoi_next
4:
    /* Record largest FAT(0x81)/SPIFFS(0x82)/LittleFS(0x83) data partition as safe
     * fallback if default meshcore/companion offsets collide with ota_0/ota_1. */
    movi    a14, 0x81
    bltu    a9, a14, .Lxeoi_next
    movi    a14, 0x83
    bltu    a14, a9, .Lxeoi_next
    movi    a14, DEF_MC_SIZE
    bltu    a11, a14, .Lxeoi_next
    l32i    a14, sp, 68
    bgeu    a14, a11, .Lxeoi_next
    s32i    a10, sp, 64             /* fb_base */
    s32i    a11, sp, 68             /* fb_size */

.Lxeoi_next:
    addi    a6, a6, 32
    addi    a7, a7, -1
    j       .Lxeoi_pt

.Lxeoi_pt_done:
    /* Validate fallback data partition doesn't overlap ota_0 / ota_1 / otadata */
    l32i    a10, sp, 64
    l32i    a11, sp, 68
    beqz    a11, .Lxeoi_chk_mc
    mov     a12, a2
    mov     a13, a3
    mov     a14, a4
    mov     a15, a5
    call8   _esp_overlaps_ota
    beqz    a10, .Lxeoi_chk_mc
    movi    a8, 0
    s32i    a8, sp, 64
    s32i    a8, sp, 68

.Lxeoi_chk_mc:
    /* Guard g_esp_mc_base/size against overlapping ota_0 / ota_1 (C5) */
    movi    a8, g_esp_mc_base
    l32i    a10, a8, 0
    movi    a9, g_esp_mc_size
    l32i    a11, a9, 0
    mov     a12, a2
    mov     a13, a3
    mov     a14, a4
    mov     a15, a5
    call8   _esp_overlaps_ota
    beqz    a10, .Lxeoi_chk_comp

    /* Collision! Relocate meshcore (64 KiB) into safe spiffs/littlefs fallback if available,
     * otherwise zero both base & size so firmware NEVER overwrites ota_0/ota_1. */
    l32i    a6, sp, 64              /* fb_base */
    l32i    a7, sp, 68              /* fb_size */
    movi    a8, DEF_MC_SIZE
    bltu    a7, a8, .Lxeoi_zero_mc
    movi    a9, g_esp_mc_base;  s32i a6, a9, 0
    movi    a9, g_esp_mc_size;  s32i a8, a9, 0
    add     a6, a6, a8
    sub     a7, a7, a8
    s32i    a6, sp, 64
    s32i    a7, sp, 68
    j       .Lxeoi_chk_comp
.Lxeoi_zero_mc:
    movi    a8, 0
    movi    a9, g_esp_mc_base;  s32i a8, a9, 0
    movi    a9, g_esp_mc_size;  s32i a8, a9, 0

.Lxeoi_chk_comp:
    /* Guard g_esp_comp_base/size against overlapping ota_0 / ota_1 / meshcore (C5) */
    movi    a8, g_esp_comp_base
    l32i    a10, a8, 0
    movi    a9, g_esp_comp_size
    l32i    a11, a9, 0
    mov     a12, a2
    mov     a13, a3
    mov     a14, a4
    mov     a15, a5
    call8   _esp_overlaps_ota
    bnez    a10, .Lxeoi_reloc_comp
    movi    a8, g_esp_comp_base
    l32i    a10, a8, 0
    movi    a9, g_esp_comp_size
    l32i    a11, a9, 0
    movi    a8, g_esp_mc_base
    l32i    a12, a8, 0
    movi    a9, g_esp_mc_size
    l32i    a13, a9, 0
    call8   _esp_ranges_overlap
    beqz    a10, .Lxeoi_rd_ota

.Lxeoi_reloc_comp:
    l32i    a6, sp, 64              /* remaining fb_base */
    l32i    a7, sp, 68              /* remaining fb_size */
    movi    a8, DEF_MC_SIZE
    bltu    a7, a8, .Lxeoi_zero_comp
    movi    a8, FB_COMP_MAX_SIZE
    bgeu    a8, a7, 1f
    mov     a7, a8
1:  mov     a10, a6
    mov     a11, a7
    movi    a8, g_esp_mc_base
    l32i    a12, a8, 0
    movi    a9, g_esp_mc_size
    l32i    a13, a9, 0
    call8   _esp_ranges_overlap
    bnez    a10, .Lxeoi_zero_comp
    movi    a9, g_esp_comp_base; s32i a6, a9, 0
    movi    a9, g_esp_comp_size; s32i a7, a9, 0
    j       .Lxeoi_rd_ota
.Lxeoi_zero_comp:
    movi    a8, 0
    movi    a9, g_esp_comp_base; s32i a8, a9, 0
    movi    a9, g_esp_comp_size; s32i a8, a9, 0

.Lxeoi_rd_ota:
    movi    a8, g_esp_otadata_base
    l32i    a6, a8, 0
    mov     a10, a6
    mov     a11, sp
    movi    a12, 32
    call8   hal_flash_read

    movi    a8, 0x1000
    add     a10, a6, a8
    addi    a11, sp, 32
    movi    a12, 32
    call8   hal_flash_read

    mov     a10, sp
    call8   _esp_parse_entry
    mov     a6, a10                 /* seq0 */

    addi    a10, sp, 32
    call8   _esp_parse_entry
    mov     a7, a10                 /* seq1 */

    bnez    a6, .Lxeoi_has_seq
    bnez    a7, .Lxeoi_has_seq
    movi    a8, 0                   /* active_seq = 0 */
    movi    a9, 0xFF                /* active_dslot = 0xFF */
    movi    a10, -1                 /* active_state */
    movi    a11, 0                  /* booted_slot = 0 */
    j       .Lxeoi_set

.Lxeoi_has_seq:
    bltu    a6, a7, .Lxeoi_pick1
    mov     a8, a6
    movi    a9, 0
    l32i    a10, sp, 24
    addi    a11, a6, -1
    extui   a11, a11, 0, 1
    j       .Lxeoi_set

.Lxeoi_pick1:
    mov     a8, a7
    movi    a9, 1
    l32i    a10, sp, 56
    addi    a11, a7, -1
    extui   a11, a11, 0, 1

.Lxeoi_set:
    movi    a12, g_esp_active_seq
    s32i    a8, a12, 0
    movi    a12, g_esp_active_dslot
    s32i    a9, a12, 0
    movi    a12, g_esp_active_state
    s32i    a10, a12, 0
    movi    a12, g_esp_booted_slot
    s32i    a11, a12, 0
    movi    a8, 0
    movi    a12, g_esp_ota_write_locked
    s32i    a8, a12, 0
    movi    a12, g_esp_ota_reboot_req
    s32i    a8, a12, 0

    bnez    a11, .Lxeoi_b1
    movi    a12, g_esp_run_base
    s32i    a2, a12, 0
    movi    a12, g_esp_run_size
    s32i    a3, a12, 0
    movi    a12, g_esp_tgt_base
    s32i    a4, a12, 0
    movi    a12, g_esp_tgt_size
    s32i    a5, a12, 0
    mov     a2, a11
    retw.n
.Lxeoi_b1:
    movi    a12, g_esp_run_base
    s32i    a4, a12, 0
    movi    a12, g_esp_run_size
    s32i    a5, a12, 0
    movi    a12, g_esp_tgt_base
    s32i    a2, a12, 0
    movi    a12, g_esp_tgt_size
    s32i    a3, a12, 0
    mov     a2, a11
    retw.n
    .size hal_esp_ota_init, .-hal_esp_ota_init

/* ============================================================================
 * u32 hal_esp_ota_select_slot(u32 slot=a2, u32 state=a3) -> 1=ok, 0=err
 * ============================================================================ */
    .align 4
    .global hal_esp_ota_select_slot
    .type hal_esp_ota_select_slot, @function
hal_esp_ota_select_slot:
    entry   sp, 64
    extui   a2, a2, 0, 1            /* slot (0/1) */

    movi    a8, g_esp_active_dslot
    l32i    a8, a8, 0
    movi    a9, 0xFF
    bne     a8, a9, .Lxess_has

    movi    a4, 0                   /* write_dslot = 0 */
    addi    a5, a2, 1               /* new_seq = slot + 1 */
    j       .Lxess_wr

.Lxess_has:
    movi    a9, g_esp_active_seq
    l32i    a9, a9, 0
    addi    a10, a9, -1
    extui   a10, a10, 0, 1          /* cur_slot */
    movi    a11, 1
    xor     a4, a8, a11             /* ALWAYS ping-pong to alternate sector (power-loss safe!) */
    bne     a2, a10, .Lxess_sw
    addi    a5, a9, 2               /* confirm active slot: seq+2 keeps (seq-1)&1 == cur_slot */
    j       .Lxess_wr

.Lxess_sw:
    addi    a5, a9, 1               /* switch slot: active_seq + 1 flips (seq-1)&1 */

.Lxess_wr:
    s32i    a5, sp, 0
    movi    a8, -1
    s32i    a8, sp, 4
    s32i    a8, sp, 8
    s32i    a8, sp, 12
    s32i    a8, sp, 16
    s32i    a8, sp, 20
    s32i    a3, sp, 24
    mov     a10, a5
    call8   hal_esp_ota_crc32
    s32i    a10, sp, 28

    movi    a8, g_esp_otadata_base
    l32i    a8, a8, 0
    slli    a9, a4, 12
    add     a6, a8, a9              /* sector_addr */

    mov     a10, a6
    call8   hal_flash_erase_sector
    bnez    a10, .Lxess_err

    mov     a10, a6
    mov     a11, sp
    movi    a12, 32
    call8   hal_flash_write
    bnez    a10, .Lxess_err

    movi    a8, g_esp_active_seq
    s32i    a5, a8, 0
    movi    a8, g_esp_active_dslot
    s32i    a4, a8, 0
    movi    a8, g_esp_active_state
    s32i    a3, a8, 0
    movi    a2, 1
    retw.n
.Lxess_err:
    movi    a2, 0
    retw.n
    .size hal_esp_ota_select_slot, .-hal_esp_ota_select_slot

/* ============================================================================
 * u32 hal_esp_ota_boot_trial(void) -> 0=normal, 1=trial_ok, 2=rolled_back
 * ============================================================================ */
    .align 4
    .global hal_esp_ota_boot_trial
    .type hal_esp_ota_boot_trial, @function
hal_esp_ota_boot_trial:
    entry   sp, 96
    movi    a8, g_esp_mc_base
    l32i    a2, a8, 0
    beqz    a2, .Lxebt_norm
    movi    a8, g_esp_mc_size
    l32i    a8, a8, 0
    movi    a9, 0xA000
    bltu    a8, a9, .Lxebt_norm
    movi    a8, 0x8000
    add     a2, a2, a8              /* addr0 */
    movi    a8, 0x1000
    add     a3, a2, a8              /* addr1 */

    movi    a10, g_esp_flash_ops
    mov     a11, a2
    mov     a12, a3
    mov     a13, sp
    movi    a14, 64
    call8   mc_storage_load_pair_safe
    movi    a8, 3
    blt     a10, a8, .Lxebt_norm

    mov     a4, a10                 /* save_len */
    movi    a8, 7
    bge     a4, a8, 1f
    movi    a9, 0
    s8i     a9, sp, 3
    s8i     a9, sp, 4
    s8i     a9, sp, 5
    s8i     a9, sp, 6
    movi    a4, 7
1:
    l8ui    a6, sp, 0               /* trial_slot */
    movi    a8, 0xFF
    beq     a6, a8, .Lxebt_norm

    movi    a8, g_esp_booted_slot
    l32i    a5, a8, 0               /* booted_slot */
    l8ui    a7, sp, 2               /* boots */

    bne     a6, a5, .Lxebt_other

    movi    a8, 0xFE
    beq     a7, a8, .Lxebt_norm
    bgeui   a7, 3, .Lxebt_rb

    addi    a7, a7, 1
    s8i     a7, sp, 2
    movi    a10, g_esp_flash_ops
    mov     a11, a2
    mov     a12, a3
    mov     a13, sp
    mov     a14, a4
    call8   mc_storage_save_pair_safe
    movi    a2, 1
    retw.n

.Lxebt_other:
    movi    a8, 0xFF
    s8i     a8, sp, 0
    movi    a8, 0
    s8i     a8, sp, 1
    s8i     a8, sp, 2
    movi    a10, g_esp_flash_ops
    mov     a11, a2
    mov     a12, a3
    mov     a13, sp
    mov     a14, a4
    call8   mc_storage_save_pair_safe
    movi    a2, 0
    retw.n

.Lxebt_rb:
    movi    a8, 1
    xor     a6, a5, a8              /* prev_slot = 1 - booted */
    s8i     a5, sp, 0
    s8i     a6, sp, 1
    movi    a8, 0xFF
    s8i     a8, sp, 2
    movi    a10, g_esp_flash_ops
    mov     a11, a2
    mov     a12, a3
    mov     a13, sp
    mov     a14, a4
    call8   mc_storage_save_pair_safe

    mov     a10, a6
    movi    a11, ESP_OTA_STATE_VALID
    call8   hal_esp_ota_select_slot
    beqz    a10, .Lxebt_rb_out

    movi    a8, 0xFE
    s8i     a8, sp, 2
    movi    a10, g_esp_flash_ops
    mov     a11, a2
    mov     a12, a3
    mov     a13, sp
    mov     a14, a4
    call8   mc_storage_save_pair_safe

.Lxebt_rb_out:
    movi    a8, 1
    movi    a9, g_esp_ota_write_locked
    s32i    a8, a9, 0
    movi    a8, 2
    movi    a9, g_esp_ota_reboot_req
    s32i    a8, a9, 0
    movi    a2, 2
    retw.n

.Lxebt_norm:
    movi    a2, 0
    retw.n
    .size hal_esp_ota_boot_trial, .-hal_esp_ota_boot_trial

/* ============================================================================
 * u32 hal_esp_ota_confirm(void) -> 1=ok, 0=err
 * ============================================================================ */
    .align 4
    .global hal_esp_ota_confirm
    .type hal_esp_ota_confirm, @function
hal_esp_ota_confirm:
    entry   sp, 96
    movi    a8, g_esp_mc_base
    l32i    a2, a8, 0
    beqz    a2, .Lxec_ota
    movi    a8, g_esp_mc_size
    l32i    a8, a8, 0
    movi    a9, 0xA000
    bltu    a8, a9, .Lxec_ota
    movi    a8, 0x8000
    add     a2, a2, a8
    movi    a8, 0x1000
    add     a3, a2, a8

    movi    a10, g_esp_flash_ops
    mov     a11, a2
    mov     a12, a3
    mov     a13, sp
    movi    a14, 64
    call8   mc_storage_load_pair_safe
    movi    a8, 3
    blt     a10, a8, .Lxec_ota

    mov     a4, a10
    l8ui    a6, sp, 0
    movi    a8, 0xFF
    beq     a6, a8, .Lxec_ota
    l8ui    a7, sp, 2
    beq     a7, a8, .Lxec_fail
    movi    a8, 0xFE
    beq     a7, a8, .Lxec_fail

    movi    a8, 7
    bge     a4, a8, 1f
    movi    a9, 0
    s8i     a9, sp, 3
    s8i     a9, sp, 4
    s8i     a9, sp, 5
    s8i     a9, sp, 6
    movi    a4, 7
1:
    movi    a8, 0xFF
    s8i     a8, sp, 0
    movi    a8, 0
    s8i     a8, sp, 1
    s8i     a8, sp, 2
    movi    a10, g_esp_flash_ops
    mov     a11, a2
    mov     a12, a3
    mov     a13, sp
    mov     a14, a4
    call8   mc_storage_save_pair_safe
    beqz    a10, .Lxec_fail

.Lxec_ota:
    movi    a8, g_esp_active_dslot
    l32i    a8, a8, 0
    movi    a9, 0xFF
    beq     a8, a9, .Lxec_ok
    movi    a8, g_esp_active_state
    l32i    a8, a8, 0
    bnei    a8, ESP_OTA_STATE_VALID, .Lxec_wr_val
.Lxec_ok:
    movi    a2, 1
    retw.n
.Lxec_wr_val:
    movi    a8, g_esp_booted_slot
    l32i    a10, a8, 0
    movi    a11, ESP_OTA_STATE_VALID
    call8   hal_esp_ota_select_slot
    mov     a2, a10
    retw.n
.Lxec_fail:
    movi    a2, 0
    retw.n
    .size hal_esp_ota_confirm, .-hal_esp_ota_confirm

/* ============================================================================
 * OtaTargetVtable Callbacks for Dual-Slot ESP32-S3 OTA
 * ============================================================================ */
    .align 4
    .type esp_vt_capacity, @function
esp_vt_capacity:
    entry   sp, 16
    movi    a8, g_esp_tgt_size
    l32i    a2, a8, 0
    retw.n
    .size esp_vt_capacity, .-esp_vt_capacity

    .align 4
    .type esp_vt_run_cap, @function
esp_vt_run_cap:
    entry   sp, 16
    movi    a8, g_esp_run_size
    l32i    a2, a8, 0
    retw.n
    .size esp_vt_run_cap, .-esp_vt_run_cap

    .align 4
    .type esp_vt_erase, @function
esp_vt_erase:
    /* a2=ctx, a3=off, a4=len -> 1=ok, 0=err */
    entry   sp, 32
    movi    a8, g_esp_ota_write_locked
    l32i    a8, a8, 0
    bnez    a8, .Lxvte_err
    beqz    a4, .Lxvte_ok
    movi    a8, g_esp_tgt_size
    l32i    a8, a8, 0
    add     a9, a3, a4
    bltu    a9, a3, .Lxvte_err
    bltu    a8, a9, .Lxvte_err

    movi    a8, g_esp_tgt_base
    l32i    a8, a8, 0
    add     a5, a8, a3
    add     a6, a5, a4
.Lxvte_loop:
    bgeu    a5, a6, .Lxvte_ok
    mov     a10, a5
    call8   hal_flash_erase_sector
    bnez    a10, .Lxvte_err
    movi    a8, g_esp_sim_flash_ptr
    l32i    a8, a8, 0
    bnez    a8, 1f
    movi    a8, hal_wdt_feed
    beqz    a8, 1f
    callx8  a8
1:  movi    a8, 4096
    add     a5, a5, a8
    j       .Lxvte_loop
.Lxvte_ok:
    movi    a2, 1
    retw.n
.Lxvte_err:
    movi    a2, 0
    retw.n
    .size esp_vt_erase, .-esp_vt_erase

    .align 4
    .type esp_vt_write, @function
esp_vt_write:
    /* a2=ctx, a3=off, a4=src, a5=len -> 1=ok, 0=err */
    entry   sp, 32
    movi    a8, g_esp_ota_write_locked
    l32i    a8, a8, 0
    bnez    a8, .Lxvtw_err
    movi    a8, g_esp_tgt_size
    l32i    a8, a8, 0
    add     a9, a3, a5
    bltu    a9, a3, .Lxvtw_err
    bltu    a8, a9, .Lxvtw_err
    movi    a8, g_esp_tgt_base
    l32i    a8, a8, 0
    add     a10, a8, a3
    mov     a11, a4
    mov     a12, a5
    call8   hal_flash_write
    movi    a2, 0
    bnez    a10, 1f
    movi    a2, 1
1:  retw.n
.Lxvtw_err:
    movi    a2, 0
    retw.n
    .size esp_vt_write, .-esp_vt_write

    .align 4
    .type esp_vt_read, @function
esp_vt_read:
    entry   sp, 32
    movi    a8, g_esp_tgt_size
    l32i    a8, a8, 0
    add     a9, a3, a5
    bltu    a9, a3, .Lxvtr_err
    bltu    a8, a9, .Lxvtr_err
    movi    a8, g_esp_tgt_base
    l32i    a8, a8, 0
    add     a10, a8, a3
    mov     a11, a4
    mov     a12, a5
    call8   hal_flash_read
    movi    a2, 0
    bnez    a10, 1f
    movi    a2, 1
1:  retw.n
.Lxvtr_err:
    movi    a2, 0
    retw.n
    .size esp_vt_read, .-esp_vt_read

    .align 4
    .type esp_vt_read_run, @function
esp_vt_read_run:
    entry   sp, 32
    movi    a8, g_esp_run_size
    l32i    a8, a8, 0
    add     a9, a3, a5
    bltu    a9, a3, .Lxvtr_err
    bltu    a8, a9, .Lxvtr_err
    movi    a8, g_esp_run_base
    l32i    a8, a8, 0
    add     a10, a8, a3
    mov     a11, a4
    mov     a12, a5
    call8   hal_flash_read
    movi    a2, 0
    bnez    a10, 1f
    movi    a2, 1
1:  retw.n
    .size esp_vt_read_run, .-esp_vt_read_run

    .align 4
    .type esp_vt_activate, @function
esp_vt_activate:
    /* a2=ctx, a3=size, a4=allow_no_rb -> OTA_ERR_OK(0) / OTA_ERR_FLASH_ERROR(5) */
    entry   sp, 96
    movi    a8, g_esp_ota_write_locked
    l32i    a8, a8, 0
    bnez    a8, .Lxvta_err

    movi    a8, g_esp_mc_base
    l32i    a5, a8, 0
    beqz    a5, .Lxvta_err
    movi    a8, g_esp_mc_size
    l32i    a8, a8, 0
    movi    a9, 0xA000
    bltu    a8, a9, .Lxvta_err
    movi    a8, 0x8000
    add     a5, a5, a8              /* addr0 */
    movi    a8, 0x1000
    add     a6, a5, a8              /* addr1 */

    movi    a7, 0                   /* skip = 0 */
    movi    a10, g_esp_flash_ops
    mov     a11, a5
    mov     a12, a6
    mov     a13, sp
    movi    a14, 64
    call8   mc_storage_load_pair_safe
    movi    a8, 7
    blt     a10, a8, 1f
    l8ui    a7, sp, 3
    l8ui    a8, sp, 4
    l8ui    a9, sp, 5
    l8ui    a10, sp, 6
    slli    a8, a8, 8
    slli    a9, a9, 16
    slli    a10, a10, 24
    or      a7, a7, a8
    or      a7, a7, a9
    or      a7, a7, a10
1:
    movi    a8, g_esp_booted_slot
    l32i    a4, a8, 0               /* booted */
    movi    a8, 1
    xor     a8, a4, a8              /* tgt_slot */
    s8i     a8, sp, 0
    s8i     a4, sp, 1
    movi    a8, 0
    s8i     a8, sp, 2
    s8i     a7, sp, 3
    srli    a8, a7, 8
    s8i     a8, sp, 4
    extui   a8, a7, 16, 8
    s8i     a8, sp, 5
    extui   a8, a7, 24, 8
    s8i     a8, sp, 6

    movi    a8, .Lesp_fw_ver_str
    addi    a9, sp, 7
    movi    a10, ESP_LBL_VER_LEN
2:  l8ui    a11, a8, 0
    s8i     a11, a9, 0
    addi    a8, a8, 1
    addi    a9, a9, 1
    addi    a10, a10, -1
    bnez    a10, 2b

    movi    a10, g_esp_flash_ops
    mov     a11, a5
    mov     a12, a6
    mov     a13, sp
    movi    a14, (7 + ESP_LBL_VER_LEN)
    call8   mc_storage_save_pair_safe
    beqz    a10, .Lxvta_err

    movi    a8, 1
    xor     a10, a4, a8             /* tgt_slot */
    movi    a11, ESP_OTA_STATE_NEW
    call8   hal_esp_ota_select_slot
    beqz    a10, .Lxvta_err

    movi    a8, 1
    movi    a9, g_esp_ota_write_locked
    s32i    a8, a9, 0
    movi    a9, g_esp_ota_reboot_req
    s32i    a8, a9, 0
    movi    a2, OTA_ERR_OK
    retw.n
.Lxvta_err:
    movi    a2, OTA_ERR_FLASH_ERROR
    retw.n
    .size esp_vt_activate, .-esp_vt_activate
