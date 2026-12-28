/* ============================================================================
 * MeshCore Pure Xtensa LX6 Assembly — Classic ESP32 Hardware RNG, IP5306
 * Battery Readout, SPI NOR Flash HAL (IRAM ROM Trampolines + QEMU Sim),
 * Partition Discovery & Dual-Slot otadata / OtaTrial Confirmation
 *
 * Verified Classic ESP32 Mask ROM addresses (ESP-IDF esp32.rom.ld &
 * esp32.rom.spiflash.ld):
 *   Cache_Read_Disable_rom        = 0x40009AB8  void(u32 cpu=0)
 *   Cache_Flush_rom               = 0x40009A14  void(u32 cpu=0)
 *   Cache_Read_Enable_rom         = 0x40009A84  void(u32 cpu=0)
 *   esp_rom_spiflash_erase_sector = 0x40062CCC  i32(u32 sector_num)
 *   esp_rom_spiflash_write        = 0x40062D50  i32(u32 dst, const u32 *src, u32 len)
 *   esp_rom_spiflash_read         = 0x40062ED8  i32(u32 src, u32 *dst, u32 len)
 *   WDEV_RND_REG                  = 0x3FF75144
 *
 * Windowed ABI, dc232b + ESP32 LX6 compatible (ZERO muluh/mulsh/quou/remu/salt).
 * ============================================================================ */

#include "meshcore_consts.inc"
#include "board_desc_consts.inc"

.equ WDEV_RND_REG,              0x3FF75144

.equ ROM_CACHE_READ_DISABLE,    0x40009AB8
.equ ROM_CACHE_FLUSH,           0x40009A14
.equ ROM_CACHE_READ_ENABLE,     0x40009A84
.equ ROM_SPIFLASH_ERASE_SECTOR, 0x40062CCC
.equ ROM_SPIFLASH_WRITE,        0x40062D50
.equ ROM_SPIFLASH_READ,         0x40062ED8

.equ DEF_OTADATA_BASE,          0x00E000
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

    .weak esp32_ip5306_read_batt_mv
    .weak g_board_desc

/* ============================================================================
 * .bss & .rodata State
 * ============================================================================ */
    .section .bss
    .align 4
    .global g_esp_sim_flash_ptr
g_esp_sim_flash_ptr:        .word 0
    .global g_esp_sim_flash_size
g_esp_sim_flash_size:       .word 0
g_esp32_sim_rng_state:      .word 0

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
    .word OTA_ESP_CHIP_ESP32        /* chip_id = 0x0000 (classic ESP32) */
    .word 0                         /* load_addr = 0 */
    .word .Lesp_fw_ver_str          /* fw_ver */

/* ============================================================================
 * IRAM Trampolines to Classic ESP32 ROM spiflash Functions (.iram0.text)
 * Mask interrupts (PS.INTLEVEL=15), disable PRO_CPU flash cache (cpu=0),
 * perform SPI1 flash op, flush + re-enable cache, restore PS.
 * ============================================================================ */
    .section .iram0.text, "ax"
    .align 4
    .literal_position
    .type _iram_rom_read, @function
_iram_rom_read:
    /* a2 = flash_addr (4B aligned), a3 = ram_dst (4B aligned), a4 = len (4B aligned) */
    entry   sp, 32
    rsil    a5, 15
    movi    a10, 0                  /* PRO_CPU */
    movi    a8, ROM_CACHE_READ_DISABLE
    callx8  a8
    mov     a10, a2
    mov     a11, a3
    mov     a12, a4
    movi    a8, ROM_SPIFLASH_READ
    callx8  a8
    mov     a2, a10
    movi    a10, 0
    movi    a8, ROM_CACHE_READ_ENABLE
    callx8  a8
    wsr     a5, ps
    rsync
    retw.n
    .size _iram_rom_read, .-_iram_rom_read

    .align 4
    .literal_position
    .type _iram_rom_erase, @function
_iram_rom_erase:
    /* a2 = sector_num -> a2 = rc (0=ok) */
    entry   sp, 32
    rsil    a5, 15
    movi    a10, 0
    movi    a8, ROM_CACHE_READ_DISABLE
    callx8  a8
    mov     a10, a2
    movi    a8, ROM_SPIFLASH_ERASE_SECTOR
    callx8  a8
    mov     a2, a10
    movi    a10, 0
    movi    a8, ROM_CACHE_FLUSH
    callx8  a8
    movi    a10, 0
    movi    a8, ROM_CACHE_READ_ENABLE
    callx8  a8
    wsr     a5, ps
    rsync
    retw.n
    .size _iram_rom_erase, .-_iram_rom_erase

    .align 4
    .literal_position
    .type _iram_rom_write, @function
_iram_rom_write:
    /* a2 = dst_addr (4B aligned), a3 = ram_src (4B aligned), a4 = len (4B aligned) */
    entry   sp, 32
    rsil    a5, 15
    movi    a10, 0
    movi    a8, ROM_CACHE_READ_DISABLE
    callx8  a8
    mov     a10, a2
    mov     a11, a3
    mov     a12, a4
    movi    a8, ROM_SPIFLASH_WRITE
    callx8  a8
    mov     a2, a10
    movi    a10, 0
    movi    a8, ROM_CACHE_FLUSH
    callx8  a8
    movi    a10, 0
    movi    a8, ROM_CACHE_READ_ENABLE
    callx8  a8
    wsr     a5, ps
    rsync
    retw.n
    .size _iram_rom_write, .-_iram_rom_write


/* ============================================================================
 * Hardware RNG, Battery (IP5306), Temperature
 * ============================================================================ */
    .section .text.hal_rng_fill, "ax", @progbits
    .align 4
    .literal_position
    .global hal_rng_fill
    .type hal_rng_fill, @function
hal_rng_fill:
    entry   sp, 16
    beqz    a3, .Lrng_done
    movi    a4, g_esp_sim_flash_ptr
    l32i    a4, a4, 0
    bnez    a4, .Lrng_sim

    movi    a4, WDEV_RND_REG
.Lrng_hw_loop:
    /* Mix WDEV_RND_REG with CCOUNT across short spin to avoid correlated back-to-back reads */
    movi    a6, 32
1:  addi    a6, a6, -1
    bnez    a6, 1b
    l32i    a5, a4, 0
    rsr     a6, ccount
    xor     a5, a5, a6
    movi    a7, 4
.Lrng_hw_b:
    beqz    a3, .Lrng_done
    s8i     a5, a2, 0
    srli    a5, a5, 8
    addi    a2, a2, 1
    addi    a3, a3, -1
    addi    a7, a7, -1
    bnez    a7, .Lrng_hw_b
    j       .Lrng_hw_loop

.Lrng_sim:
    movi    a4, g_esp32_sim_rng_state
    l32i    a5, a4, 0
    bnez    a5, 2f
    movi    a5, 0x6D2B79F5
2:
    mov     a6, a5
    slli    a7, a6, 13
    xor     a6, a6, a7
    srli    a7, a6, 17
    xor     a6, a6, a7
    slli    a7, a6, 5
    xor     a5, a6, a7
    s8i     a5, a2, 0
    addi    a2, a2, 1
    addi    a3, a3, -1
    bnez    a3, 2b
    s32i    a5, a4, 0
.Lrng_done:
    retw.n
    .size hal_rng_fill, .-hal_rng_fill

    .section .text.hal_read_batt_mv, "ax", @progbits
    .align 4
    .literal_position
    .global hal_read_batt_mv
    .type hal_read_batt_mv, @function
hal_read_batt_mv:
    entry   sp, 32
    movi    a4, g_esp_sim_flash_ptr
    l32i    a4, a4, 0
    bnez    a4, .Lbatt_zero
    movi    a8, esp32_ip5306_read_batt_mv
    beqz    a8, .Lbatt_zero
    callx8  a8
    mov     a2, a10
    retw.n
.Lbatt_zero:
    movi    a2, 0
    retw.n
    .size hal_read_batt_mv, .-hal_read_batt_mv

    .section .text.hal_batt_ema_reset, "ax", @progbits
    .align 4
    .global hal_batt_ema_reset
    .type hal_batt_ema_reset, @function
hal_batt_ema_reset:
    entry   sp, 16
    retw.n
    .size hal_batt_ema_reset, .-hal_batt_ema_reset

    .section .text.hal_read_temp_dC, "ax", @progbits
    .align 4
    .literal_position
    .global hal_read_temp_dC
    .type hal_read_temp_dC, @function
hal_read_temp_dC:
    entry   sp, 16
    movi    a2, -32768              /* MC_TEMP_INVALID */
    retw.n
    .size hal_read_temp_dC, .-hal_read_temp_dC


/* ============================================================================
 * Flash Read / Write / Erase (ROM + QEMU Sim)
 * ============================================================================ */
    .section .text.hal_flash_read, "ax", @progbits
    .align 4
    .literal_position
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
.Lxfr_chunk:
    beqz    a4, .Lxfr_ok0
    extui   a5, a2, 0, 2
    movi    a8, -4
    and     a6, a2, a8
    movi    a7, 56
    bltu    a4, a7, 1f
    j       2f
1:  mov     a7, a4
2:
    add     a9, a5, a7
    addi    a9, a9, 3
    and     a12, a9, a8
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

    .section .text.hal_flash_write, "ax", @progbits
    .align 4
    .literal_position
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
.Lxfw_chunk:
    beqz    a4, .Lxfw_ok0
    mov     a8, sp
    movi    a9, 16
    movi    a10, -1
.Lxfw_ff:
    s32i    a10, a8, 0
    addi    a8, a8, 4
    addi    a9, a9, -1
    bnez    a9, .Lxfw_ff

    extui   a5, a2, 0, 2
    movi    a7, 56
    bltu    a4, a7, 1f
    j       2f
1:  mov     a7, a4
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
    and     a10, a2, a8
    mov     a11, sp
    add     a9, a5, a7
    addi    a9, a9, 3
    and     a12, a9, a8
    movi    a8, _iram_rom_write
    callx8  a8
    bnez    a10, .Lxfw_err0

    add     a2, a2, a7
    sub     a4, a4, a7
    j       .Lxfw_chunk
    .size hal_flash_write, .-hal_flash_write

    .section .text.hal_flash_erase_sector, "ax", @progbits
    .align 4
    .literal_position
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
    mov     a10, a3
    movi    a8, _iram_rom_erase
    callx8  a8
    mov     a2, a10
    retw.n
    .size hal_flash_erase_sector, .-hal_flash_erase_sector

/* FlashOps wrappers */
    .section .text.esp_fops, "ax", @progbits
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
    mov     a10, a3
    mov     a11, a4
    mov     a12, a5
    call8   hal_flash_write
    mov     a2, a10
    retw.n
    .size esp_fops_write, .-esp_fops_write

    .align 4
    .literal_position
    .type esp_fops_erase, @function
esp_fops_erase:
    entry   sp, 32
    beqz    a4, .Lxfoe_ok
    add     a5, a3, a4
.Lxfoe_loop:
    bgeu    a3, a5, .Lxfoe_ok
    mov     a10, a3
    call8   hal_flash_erase_sector
    bnez    a10, .Lxfoe_err
    movi    a8, 4096
    add     a3, a3, a8
    j       .Lxfoe_loop
.Lxfoe_ok:
    movi    a2, 0
    retw.n
.Lxfoe_err:
    mov     a2, a10
    retw.n
    .size esp_fops_erase, .-esp_fops_erase


/* ============================================================================
 * Partition Table Discovery & Dual-Slot ESP32 otadata / OtaTrial Confirmation
 * ============================================================================ */
    .section .text.hal_esp_ota_crc32, "ax", @progbits
    .align 4
    .literal_position
    .global hal_esp_ota_crc32
    .type hal_esp_ota_crc32, @function
hal_esp_ota_crc32:
    entry   sp, 16
    movi    a3, 0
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

    .section .text._esp_parse_entry, "ax", @progbits
    .align 4
    .literal_position
    .type _esp_parse_entry, @function
_esp_parse_entry:
    entry   sp, 32
    l32i    a3, a2, 0
    beqz    a3, .Lxepe_bad
    movi    a4, -1
    beq     a3, a4, .Lxepe_bad
    l32i    a5, a2, 24
    beq     a5, a4, .Lxepe_crc
    movi    a6, 2
    bltu    a6, a5, .Lxepe_bad
.Lxepe_crc:
    l32i    a6, a2, 28
    mov     a10, a3
    call8   hal_esp_ota_crc32
    bne     a10, a6, .Lxepe_bad
    mov     a2, a3
    retw.n
.Lxepe_bad:
    movi    a2, 0
    retw.n
    .size _esp_parse_entry, .-_esp_parse_entry

    .section .text.hal_esp_ota_init, "ax", @progbits
    .align 4
    .literal_position
    .global hal_esp_ota_init
    .type hal_esp_ota_init, @function
hal_esp_ota_init:
    entry   sp, 96
    movi    a8, DEF_OTADATA_BASE
    movi    a9, g_esp_otadata_base
    s32i    a8, a9, 0

    movi    a8, g_board_desc
    l8ui    a8, a8, BDESC_FLASH_MB
    beqi    a8, 16, .Lxeoi_def16
    beqi    a8, 8, .Lxeoi_def8
    /* Default 4 MB fallback (safe on both 4 MB and 16 MB M5Stack Core Basic) */
    movi    a2, DEF4_OTA0_BASE
    movi    a3, DEF4_OTA0_SIZE
    movi    a4, DEF4_OTA1_BASE
    movi    a5, DEF4_OTA1_SIZE
    movi    a8, DEF4_MC_BASE
    movi    a9, g_esp_mc_base;   s32i a8, a9, 0
    movi    a8, DEF4_COMP_BASE
    movi    a9, g_esp_comp_base; s32i a8, a9, 0
    movi    a8, DEF4_COMP_SIZE
    movi    a9, g_esp_comp_size; s32i a8, a9, 0
    j       .Lxeoi_scan_pt
.Lxeoi_def8:
    movi    a2, DEF8_OTA0_BASE
    movi    a3, DEF8_OTA0_SIZE
    movi    a4, DEF8_OTA1_BASE
    movi    a5, DEF8_OTA1_SIZE
    movi    a8, DEF8_MC_BASE
    movi    a9, g_esp_mc_base;   s32i a8, a9, 0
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
    movi    a8, DEF16_COMP_BASE
    movi    a9, g_esp_comp_base; s32i a8, a9, 0
    movi    a8, DEF16_COMP_SIZE
    movi    a9, g_esp_comp_size; s32i a8, a9, 0

.Lxeoi_scan_pt:
    movi    a6, 0x8000
    movi    a7, 16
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

    l8ui    a8, sp, 2
    l8ui    a9, sp, 3
    l32i    a10, sp, 4
    l32i    a11, sp, 8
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
    j       .Lxeoi_next
3:
    movi    a14, 0x706D6F63         /* "comp" */
    bne     a12, a14, .Lxeoi_next
    movi    a14, 0x6F696E61         /* "anio" */
    bne     a13, a14, .Lxeoi_next
    l8ui    a14, sp, 20
    movi    a15, 0x6E               /* 'n' */
    bne     a14, a15, .Lxeoi_next
    l8ui    a14, sp, 21
    bnez    a14, .Lxeoi_next
    movi    a14, g_esp_comp_base
    s32i    a10, a14, 0
    movi    a14, g_esp_comp_size
    s32i    a11, a14, 0

.Lxeoi_next:
    addi    a6, a6, 32
    addi    a7, a7, -1
    j       .Lxeoi_pt

.Lxeoi_pt_done:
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
    mov     a6, a10

    addi    a10, sp, 32
    call8   _esp_parse_entry
    mov     a7, a10

    bnez    a6, .Lxeoi_has_seq
    bnez    a7, .Lxeoi_has_seq
    movi    a8, 0
    movi    a9, 0xFF
    movi    a10, -1
    movi    a11, 0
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
    movi    a12, g_esp_run_base; s32i a2, a12, 0
    movi    a12, g_esp_run_size; s32i a3, a12, 0
    movi    a12, g_esp_tgt_base; s32i a4, a12, 0
    movi    a12, g_esp_tgt_size; s32i a5, a12, 0
    mov     a2, a11
    retw.n
.Lxeoi_b1:
    movi    a12, g_esp_run_base; s32i a4, a12, 0
    movi    a12, g_esp_run_size; s32i a5, a12, 0
    movi    a12, g_esp_tgt_base; s32i a2, a12, 0
    movi    a12, g_esp_tgt_size; s32i a3, a12, 0
    mov     a2, a11
    retw.n
    .size hal_esp_ota_init, .-hal_esp_ota_init

    .section .text.hal_esp_ota_select_slot, "ax", @progbits
    .align 4
    .literal_position
    .global hal_esp_ota_select_slot
    .type hal_esp_ota_select_slot, @function
hal_esp_ota_select_slot:
    entry   sp, 64
    extui   a2, a2, 0, 1

    movi    a8, g_esp_active_dslot
    l32i    a8, a8, 0
    movi    a9, 0xFF
    bne     a8, a9, .Lxess_has

    movi    a4, 0
    addi    a5, a2, 1
    j       .Lxess_wr

.Lxess_has:
    movi    a9, g_esp_active_seq
    l32i    a9, a9, 0
    addi    a10, a9, -1
    extui   a10, a10, 0, 1
    bne     a2, a10, .Lxess_sw
    mov     a4, a8
    mov     a5, a9
    j       .Lxess_wr

.Lxess_sw:
    movi    a10, 1
    xor     a4, a8, a10
    addi    a5, a9, 1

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
    add     a6, a8, a9

    mov     a10, a6
    call8   hal_flash_erase_sector
    bnez    a10, .Lxess_err

    mov     a10, a6
    mov     a11, sp
    movi    a12, 32
    call8   hal_flash_write
    bnez    a10, .Lxess_err

    movi    a8, g_esp_active_seq;   s32i a5, a8, 0
    movi    a8, g_esp_active_dslot; s32i a4, a8, 0
    movi    a8, g_esp_active_state; s32i a3, a8, 0
    movi    a2, 1
    retw.n
.Lxess_err:
    movi    a2, 0
    retw.n
    .size hal_esp_ota_select_slot, .-hal_esp_ota_select_slot

    .section .text.hal_esp_ota_boot_trial, "ax", @progbits
    .align 4
    .literal_position
    .global hal_esp_ota_boot_trial
    .type hal_esp_ota_boot_trial, @function
hal_esp_ota_boot_trial:
    entry   sp, 96
    movi    a8, g_esp_mc_base
    l32i    a2, a8, 0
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
    blt     a10, a8, .Lxebt_norm

    mov     a4, a10
    movi    a8, 7
    bge     a4, a8, 1f
    movi    a9, 0
    s8i     a9, sp, 3
    s8i     a9, sp, 4
    s8i     a9, sp, 5
    s8i     a9, sp, 6
    movi    a4, 7
1:
    l8ui    a6, sp, 0
    movi    a8, 0xFF
    beq     a6, a8, .Lxebt_norm

    movi    a8, g_esp_booted_slot
    l32i    a5, a8, 0
    l8ui    a7, sp, 2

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
    xor     a6, a5, a8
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
    movi    a9, g_esp_ota_write_locked; s32i a8, a9, 0
    movi    a8, 2
    movi    a9, g_esp_ota_reboot_req;   s32i a8, a9, 0
    movi    a2, 2
    retw.n

.Lxebt_norm:
    movi    a2, 0
    retw.n
    .size hal_esp_ota_boot_trial, .-hal_esp_ota_boot_trial

    .section .text.hal_esp_ota_confirm, "ax", @progbits
    .align 4
    .literal_position
    .global hal_esp_ota_confirm
    .type hal_esp_ota_confirm, @function
hal_esp_ota_confirm:
    entry   sp, 96
    movi    a8, g_esp_mc_base
    l32i    a2, a8, 0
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
 * OtaTargetVtable Callbacks (Classic ESP32 Dual-Slot OTA)
 * ============================================================================ */
    .section .text.esp_ota_vt, "ax", @progbits
    .align 4
    .literal_position
    .type esp_vt_capacity, @function
esp_vt_capacity:
    entry   sp, 16
    movi    a8, g_esp_tgt_size
    l32i    a2, a8, 0
    retw.n
    .size esp_vt_capacity, .-esp_vt_capacity

    .align 4
    .literal_position
    .type esp_vt_run_cap, @function
esp_vt_run_cap:
    entry   sp, 16
    movi    a8, g_esp_run_size
    l32i    a2, a8, 0
    retw.n
    .size esp_vt_run_cap, .-esp_vt_run_cap

    .align 4
    .literal_position
    .type esp_vt_erase, @function
esp_vt_erase:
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
    movi    a8, 4096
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
    .literal_position
    .type esp_vt_write, @function
esp_vt_write:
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
    .literal_position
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
    .literal_position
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
    .literal_position
    .type esp_vt_activate, @function
esp_vt_activate:
    entry   sp, 96
    movi    a8, g_esp_ota_write_locked
    l32i    a8, a8, 0
    bnez    a8, .Lxvta_err

    movi    a8, g_esp_mc_base
    l32i    a5, a8, 0
    movi    a8, 0x8000
    add     a5, a5, a8
    movi    a8, 0x1000
    add     a6, a5, a8

    movi    a7, 0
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
    l32i    a4, a8, 0
    movi    a8, 1
    xor     a8, a4, a8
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
    xor     a10, a4, a8
    movi    a11, ESP_OTA_STATE_NEW
    call8   hal_esp_ota_select_slot
    beqz    a10, .Lxvta_err

    movi    a8, 1
    movi    a9, g_esp_ota_write_locked; s32i a8, a9, 0
    movi    a9, g_esp_ota_reboot_req;   s32i a8, a9, 0
    movi    a2, OTA_ERR_OK
    retw.n
.Lxvta_err:
    movi    a2, OTA_ERR_FLASH_ERROR
    retw.n
    .size esp_vt_activate, .-esp_vt_activate
