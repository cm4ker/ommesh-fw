/* ============================================================================
 * Shared Linker Sections: Espressif Classic ESP32 (Xtensa LX6)
 * Included by all classic ESP32 board linker.ld files after defining MEMORY.
 * Always places *(.literal*) BEFORE *(.text*) so Xtensa l32r offsets are valid.
 *
 * Classic ESP32 physical SRAM banks (separate IRAM/DRAM buses):
 *   IRAM (SRAM0): 0x40080000..0x4009FFFF (128 KiB below APP/PRO cache)
 *   DRAM (SRAM2): 0x3FFB0000..0x3FFDC1FF (176.5 KiB below 2nd-stage loader)
 *   DROM (Flash): 0x3F400020..           (+0x20 image/segment header)
 *   IROM (Flash): 0x400D0020..           (+0x20 image/segment header)
 * ============================================================================ */

ENTRY(_start)

_stack_top = 0x3FFDC000;

SECTIONS
{
    .iram0.text :
    {
        _iram_start = .;
        KEEP(*(.iram0.vectors))
        . = ALIGN(16);
        *(.iram0.literal .iram0.literal.*)
        KEEP(*(.iram0.text .iram0.text.*))
        . = ALIGN(16);
        _iram_end = .;
    } > iram_seg

    .dram0.data :
    {
        _data_start = .;
        *(.data .data.*)
        . = ALIGN(4);
        _data_end = .;
    } > dram_seg

    /* Upper SRAM1 DRAM (0x3FFE4400..0x3FFFFFFF, 111 KiB above ROM/bootloader data):
     * NOLOAD large companion tables zeroed by _start after bootloader handoff. */
    .dram1.bss (NOLOAD) :
    {
        . = ALIGN(4);
        _bss1_start = .;
        *(.bss.g_comp_contacts .bss.g_msgq_slots)
        . = ALIGN(4);
        _bss1_end = .;
    } > dram1_seg

    .dram0.bss (NOLOAD) :
    {
        . = ALIGN(4);
        _bss_start = .;
        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(4);
        _bss_end = .;
    } > dram_seg

    /* Survives a soft reset: fault marker written by the exception handler. */
    .noinit (NOLOAD) : ALIGN(4)
    {
        KEEP(*(.noinit .noinit.*))
        . = ALIGN(4);
    } > dram_seg

    .flash.rodata :
    {
        _rodata_start = .;
        KEEP(*(.rodata_desc))
        *(.rodata .rodata.*)
        . = ALIGN(4);
        KEEP(*(.mcrs .mcrs.*))
        . = ALIGN(16);
        _rodata_end = .;
    } > drom_seg

    .flash.text :
    {
        _text_start = .;
        *(.literal .literal.*)
        *(.text .text.*)
        . = ALIGN(16);
        _text_end = .;
    } > irom_seg

    /DISCARD/ :
    {
        *(.comment)
        *(.note*)
        *(.eh_frame*)
        *(.xtensa.info)
        *(.xt.prop*)
        *(.xt.lit*)
    }
}
