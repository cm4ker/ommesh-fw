/* ESP32-S3 Linker Script — Heltec WiFi LoRa 32 V4 R8 (16 MB Flash, ESP32-S3R8) */
MEMORY
{
    iram_seg (RX) : ORIGIN = 0x40378000, LENGTH = 0x40000
    dram_seg (RW) : ORIGIN = 0x3FC88000, LENGTH = 0x58000
    drom_seg (R)  : ORIGIN = 0x3C000020, LENGTH = 16M - 0x20
    irom_seg (RX) : ORIGIN = 0x42000020, LENGTH = 16M - 0x20
}
INCLUDE esp32s3_sections.ld
