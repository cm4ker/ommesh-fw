/* Classic ESP32 Linker Script — M5Stack Core Basic + E22-900M30S (4 MB / 16 MB Flash) */
MEMORY
{
    iram_seg  (RX) : ORIGIN = 0x40080000, LENGTH = 0x20000
    dram_seg  (RW) : ORIGIN = 0x3FFB0000, LENGTH = 0x2C200
    dram1_seg (RW) : ORIGIN = 0x3FFE4400, LENGTH = 0x1BC00
    drom_seg  (R)  : ORIGIN = 0x3F400020, LENGTH = 4M - 0x20
    irom_seg  (RX) : ORIGIN = 0x400D0020, LENGTH = 0x330000 - 0x20
}
INCLUDE esp32_sections.ld
