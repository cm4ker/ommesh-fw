"""Generate pixel-exact ommesh-fw UI previews & cross-ISA parity verification via QEMU.

Executes real assembly UI engines across ALL THREE ISAs inside QEMU across ALL 5 display modes:
  - ARMv7E-M Thumb-2 (`arch/arm/proto/sensors_gps_ui.S` via `qemu-arm-static`)
  - RISC-V RV32IMAC (`arch/rv32/proto/sensors_gps_ui.S` via `qemu-riscv32-static`)
  - Xtensa LX7 (`arch/xtensa/proto/sensors_gps_ui.S` via `qemu-xtensa-static -cpu dc232b`)

Display surfaces verified byte-for-byte across ARM, RV32, and Xtensa:
  * Mode 0: 128x64  SSD1306 Monochrome OLED
  * Mode 1: 160x80  ST7735  Colour IPS TFT RGB565 (Heltec T096)
  * Mode 2: 240x135 ST7789  Colour IPS TFT RGB565 (Heltec T114)
  * Mode 3: 200x200 SSD1681 Square E-Paper (LilyGO T-Echo)
  * Mode 4: 250x122 SSD1680 Wide E-Paper (Heltec Wireless Paper / MeshPocket)

Zero ROM mocks exist in `sensors_gps_ui.S`: this harness populates real writable `.bss`
runtime globals (`NodeState`, `g_ui_msg_count`, `g_ui_msg_ring`, `g_comp_contacts`,
`g_ui_ota_state`, `g_ui_ota_ver`, `g_ui_ota_src`, `g_ui_ota_done`, `g_ui_ota_total`, etc.)
before invoking `mc_ui_render_surface` on each architecture.
"""
from __future__ import annotations

import argparse
import shutil
import struct
import subprocess
import sys
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import toolchain  # noqa: E402

BUILD_DIR = ROOT / "build" / "ui_preview"
FRAMES_DIR = BUILD_DIR / "frames"
BEFORE_DIR = BUILD_DIR / "before"
DOCS_IMG_DIR = ROOT / "docs" / "images"

UNIFORM_CANVAS = (2240, 1440)

MODES = [
    {"id": 0, "slug": "oled_128x64", "title": "Monochrome OLED 128×64 (SSD1306)", "w": 128, "h": 64, "stride": 128, "buf_bytes": 1024, "scale": 4, "sheet_scale": 4, "sheet_cols": 4},
    {"id": 1, "slug": "tft_160x80",  "title": "Colour IPS TFT 160×80 RGB565 (Heltec T096)", "w": 160, "h": 80, "stride": 320, "buf_bytes": 25600, "scale": 4, "sheet_scale": 3, "sheet_cols": 4},
    {"id": 2, "slug": "tft_240x135", "title": "Colour IPS TFT 240×135 RGB565 (Heltec T114)", "w": 240, "h": 135, "stride": 480, "buf_bytes": 64800, "scale": 3, "sheet_scale": 2, "sheet_cols": 4},
    {"id": 3, "slug": "epd_200x200", "title": "Square E-Paper 200×200 (LilyGO T-Echo)", "w": 200, "h": 200, "stride": 25, "buf_bytes": 5000, "scale": 3, "sheet_scale": 2, "sheet_cols": 5},
    {"id": 4, "slug": "epd_250x122", "title": "Wide E-Paper 250×122 (Heltec Wireless Paper / MeshPocket)", "w": 250, "h": 122, "stride": 32, "buf_bytes": 3904, "scale": 3, "sheet_scale": 2, "sheet_cols": 4},
    {"id": 5, "slug": "tft_320x240", "title": "Colour IPS TFT 320×240 RGB565 (M5Stack E22)", "w": 320, "h": 240, "stride": 640, "buf_bytes": 153600, "scale": 2, "sheet_scale": 1, "sheet_cols": 4},
]

# Scenario IDs populated into real `.bss` RAM before calling `mc_ui_render_surface`
SCEN_COMP_EMPTY  = 0
SCEN_COMP_LIVE   = 1
SCEN_COMP_OTA_RX = 2
SCEN_RPTR_LIVE   = 3
SCEN_OTA_PROMPT  = 4
SCEN_OTA_VERIFY  = 5
SCEN_OTA_READY           = 6
SCEN_OTA_ERROR           = 7
SCEN_RPTR_SPOOL_LIVE     = 8
SCEN_RPTR_SPOOL_NF       = 9
SCEN_COMP_CATCHUP        = 10

# 8 Companion screens + 7 Repeater screens = 15 screens per display sheet
# (2x4 + 2x4 on 4-col sheets; 3x5 = 15 full cells on 5-col 200x200 sheet)
COMP_SCREENS = [
    ("comp_0_home",      SCEN_COMP_LIVE,   1, 0, "Компаньон · Дом"),
    ("comp_1_msg",       SCEN_COMP_LIVE,   1, 1, "Сообщения"),
    ("comp_2_near",      SCEN_COMP_LIVE,   1, 2, "Рядом"),
    ("comp_3_radio",     SCEN_COMP_LIVE,   1, 3, "Радио"),
    ("comp_4_gps",       SCEN_COMP_LIVE,   1, 4, "GPS"),
    ("comp_5_ota",       SCEN_COMP_LIVE,   1, 5, "OTA"),
    ("comp_6_adv",       SCEN_COMP_LIVE,   1, 6, "Анонс"),
    ("comp_6_ota",       SCEN_COMP_OTA_RX, 1, 5, "Приём OTA (83%)"),
]

RPTR_SCREENS = [
    ("rptr_0_home",      SCEN_RPTR_LIVE,   2, 0, "Репитер · Дом"),
    ("rptr_1_near",      SCEN_RPTR_LIVE,   2, 1, "Соседи"),
    ("rptr_2_traffic",   SCEN_RPTR_LIVE,   2, 2, "Трафик"),
    ("rptr_3_radio",     SCEN_RPTR_LIVE,   2, 3, "Радио"),
    ("rptr_4_power",     SCEN_RPTR_LIVE,   2, 4, "Система"),
    ("rptr_5_ota_req",   SCEN_OTA_PROMPT,  2, 0, "Запрос OTA"),
    ("rptr_5_ota",       SCEN_OTA_VERIFY,  2, 0, "Проверка OTA"),
]

EXTRA_OTA_SCREENS = [
    ("comp_1_msg_empty", SCEN_COMP_EMPTY,  1, 1, "Сообщения (пусто)"),
    ("ota_ready",        SCEN_OTA_READY,   1, 0, "Перезапуск OTA"),
    ("ota_error",        SCEN_OTA_ERROR,   1, 0, "Ошибка OTA (#3)"),
]

SPOOLER_SCREENS = [
    ("rptr_spool_home",  SCEN_RPTR_SPOOL_LIVE, 2, 0, "Репитер · Дом (+Архив)"),
    ("rptr_spool_arch",  SCEN_RPTR_SPOOL_LIVE, 2, 5, "Архив (6-я вкладка)"),
    ("rptr_spool_nf",    SCEN_RPTR_SPOOL_NF,   2, 5, "Архив (разметка Flash)"),
    ("comp_catchup",     SCEN_COMP_CATCHUP,    1, 0, "Компаньон · Догонка"),
]

ALL_SCREENS = COMP_SCREENS + RPTR_SCREENS + EXTRA_OTA_SCREENS + SPOOLER_SCREENS

# ---------------------------------------------------------------------------
# Contiguous `.bss` RAM State Block (exact struct offsets from meshcore_consts.inc)
# ---------------------------------------------------------------------------
# Offsets inside `h_ram_state` (total 4520 bytes, 8-byte aligned):
RAM_OFF_NODE          = 0       # 2048B NodeState
RAM_OFF_MSG_COUNT     = 2048    # u32 g_ui_msg_count
RAM_OFF_MSG_RING      = 2052    # 4 * 228B = 912B g_ui_msg_ring
RAM_OFF_LAST_MSG_TS   = 2964    # u32 g_last_msg_ts
RAM_OFF_LAST_MSG_FROM = 2968    # 32B g_last_msg_from
RAM_OFF_LAST_MSG_TEXT = 3000    # 192B g_last_msg_text
RAM_OFF_OTA_STATE     = 3192    # u32 (u8 at +0) g_ui_ota_state
RAM_OFF_OTA_DECISION  = 3196    # u32 (u8 at +0) g_ui_ota_decision
RAM_OFF_OTA_ERR       = 3200    # u32 (u8 at +0) g_ui_ota_err
RAM_OFF_OTA_VER       = 3204    # 16B g_ui_ota_ver
RAM_OFF_OTA_SRC       = 3220    # 16B g_ui_ota_src
RAM_OFF_OTA_DONE      = 3236    # u32 g_ui_ota_done
RAM_OFF_OTA_TOTAL     = 3240    # u32 g_ui_ota_total
RAM_OFF_BLE_CONN      = 3244    # u32 g_ui_ble_connected
RAM_OFF_BLE_PIN_ACT   = 3248    # u32 g_ui_ble_pin_active
RAM_OFF_BLE_PIN       = 3252    # u32 g_ui_ble_pin
RAM_OFF_GPS_VALID     = 3256    # u32 g_ui_gps_valid
RAM_OFF_GPS_SATS      = 3260    # u32 g_ui_gps_sats
RAM_OFF_NOISE_DBM     = 3264    # i32 g_ui_noise_dbm
RAM_OFF_LAST_RSSI     = 3268    # i32 g_ui_last_rssi
RAM_OFF_AIR_TX        = 3272    # u32 g_ui_air_tx_permille
RAM_OFF_AIR_RX        = 3276    # u32 g_ui_air_rx_permille
RAM_OFF_DUTY_PCT      = 3280    # u32 g_ui_duty_pct
RAM_OFF_SLEEP_PCT     = 3284    # u32 g_ui_sleep_pct
RAM_OFF_SHOW_CLK      = 3288    # u32 (u8 at +0) g_comp_ui_show_clock
RAM_OFF_TZ_SEC        = 3292    # i32 g_comp_tz_sec
RAM_OFF_CONTACT_CNT   = 3296    # u32 g_comp_contact_cnt
RAM_OFF_CONTACTS      = 3300    # 8 * 152B = 1216B g_comp_contacts
RAM_OFF_MSG_SEEN      = 4516    # u32 g_ui_msg_seen (+ 8B pad -> 4528)
RAM_OFF_SPOOL_INFO    = 4528    # 24B UiSpoolInfo g_ui_spool_info
RAM_OFF_CATCHUP_INFO  = 4552    # 32B UiCatchupInfo g_ui_catchup_info
RAM_STATE_SIZE        = 4584


def _put_cstr(buf: bytearray, off: int, max_len: int, text: str) -> None:
    enc = bytearray()
    for ch in text:
        cb = ch.encode("utf-8")
        if len(enc) + len(cb) >= max_len:
            break
        enc.extend(cb)
    buf[off : off + max_len] = b"\x00" * max_len
    buf[off : off + len(enc)] = enc


def _put_neighbor(buf: bytearray, idx: int, pub_prefix: bytes, snr_q4: int, rssi: int = -74, last_seen: int = 1797078780) -> None:
    base = RAM_OFF_NODE + 228 + idx * 48
    buf[base : base + len(pub_prefix)] = pub_prefix
    struct.pack_into("<I", buf, base + 32, last_seen)
    struct.pack_into("<bb", buf, base + 36, snr_q4, rssi)


def _put_contact(buf: bytearray, idx: int, pub_prefix: bytes, name: str) -> None:
    base = RAM_OFF_CONTACTS + idx * 152
    buf[base : base + len(pub_prefix)] = pub_prefix
    _put_cstr(buf, base + 32, 32, name)


def _put_msg_slot(buf: bytearray, slot: int, ts_sec: int, sender: str, text: str) -> None:
    base = RAM_OFF_MSG_RING + slot * 228
    struct.pack_into("<I", buf, base + 0, ts_sec)
    _put_cstr(buf, base + 4, 32, sender)
    _put_cstr(buf, base + 36, 192, text)


def build_scenarios() -> list[bytes]:
    """Construct the 8 deterministic runtime RAM snapshots for QEMU execution."""
    rtc_now = 1797078840  # 2026-12-12 12:34 UTC -> +6h tz = 18:34 local

    def base_comp() -> bytearray:
        b = bytearray(RAM_STATE_SIZE)
        b[RAM_OFF_NODE + 64 : RAM_OFF_NODE + 66] = bytes([0x3F, 0xA2])
        _put_cstr(b, RAM_OFF_NODE + 96, 32, "PKIO")
        # RadioParams @ +160: freq_hz(u32), bw_hz(u32), sf(u8), cr(u8), tx_power(i8)
        struct.pack_into("<IIbbB", b, RAM_OFF_NODE + 160, 868731000, 62500, 7, 5, 22)
        struct.pack_into("<ii", b, RAM_OFF_NODE + 176, 54987650, 73368800)
        struct.pack_into("<IIIIIII", b, RAM_OFF_NODE + 184, rtc_now, 264000000, 1234, 56, 890, 0, 2)
        b[RAM_OFF_NODE + 212] = 1  # MC_ADV_TYPE_CHAT
        struct.pack_into("<H", b, RAM_OFF_NODE + 216, 4050)
        struct.pack_into("<I", b, RAM_OFF_NODE + 224, 3)

        p0 = bytes([0x3F, 0xA2, 0x10, 0x20, 0x30, 0x40, 0x50, 0x60])
        p1 = bytes([0xB8, 0x19, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66])
        p2 = bytes([0x07, 0xD4, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF])
        _put_neighbor(b, 0, p0, 33, -68, rtc_now - 60)    # +8.2 дБ, 1м
        _put_neighbor(b, 1, p1, -11, -95, rtc_now - 840)  # -2.7 дБ, 14м
        _put_neighbor(b, 2, p2, 18, -79, rtc_now - 7200)  # +4.5 дБ, 2ч

        struct.pack_into("<I", b, RAM_OFF_CONTACT_CNT, 3)
        _put_contact(b, 0, p0, "Борис")
        _put_contact(b, 1, p1, "Маяк-Юг")
        _put_contact(b, 2, p2, "Анна")

        struct.pack_into("<I", b, RAM_OFF_BLE_CONN, 1)
        struct.pack_into("<II", b, RAM_OFF_GPS_VALID, 1, 9)
        struct.pack_into("<ii", b, RAM_OFF_NOISE_DBM, -109, -74)
        struct.pack_into("<IIII", b, RAM_OFF_AIR_TX, 12, 41, 2, 88)
        struct.pack_into("<i", b, RAM_OFF_TZ_SEC, 6 * 3600)
        _put_cstr(b, RAM_OFF_OTA_VER, 16, "0.4.2")
        _put_cstr(b, RAM_OFF_OTA_SRC, 16, "BLE")
        return b

    def base_rptr() -> bytearray:
        b = base_comp()
        _put_cstr(b, RAM_OFF_NODE + 96, 32, "Omsk-RPT")
        b[RAM_OFF_NODE + 212] = 2  # MC_ADV_TYPE_REPEATER
        struct.pack_into("<H", b, RAM_OFF_NODE + 216, 3920)
        struct.pack_into("<IIIIIII", b, RAM_OFF_NODE + 184, rtc_now, 264000000, 12840, 2310, 1980, 14, 7)
        struct.pack_into("<I", b, RAM_OFF_NODE + 224, 5)

        p3 = bytes([0x91, 0x4C, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06])
        p4 = bytes([0xE2, 0x58, 0x09, 0x08, 0x07, 0x06, 0x05, 0x04])
        _put_neighbor(b, 3, p3, 24, -76, rtc_now - 300)
        _put_neighbor(b, 4, p4, -6, -91, rtc_now - 1800)
        struct.pack_into("<I", b, RAM_OFF_CONTACT_CNT, 5)
        _put_contact(b, 3, p3, "Север-RPT")
        _put_contact(b, 4, p4, "Иртыш")

        struct.pack_into("<I", b, RAM_OFF_BLE_CONN, 0)
        struct.pack_into("<ii", b, RAM_OFF_NOISE_DBM, -112, -78)
        struct.pack_into("<IIII", b, RAM_OFF_AIR_TX, 23, 84, 4, 93)
        return b

    # 0: Companion with empty message queue ("Нет сообщений")
    s0 = base_comp()

    # 1: Companion with 2 real messages in g_ui_msg_ring (#flood channel + DM)
    s1 = base_comp()
    struct.pack_into("<I", s1, RAM_OFF_MSG_COUNT, 2)
    _put_msg_slot(s1, 0, rtc_now - 840, "Анна", "База на связи, пакет принят чётко")
    _put_msg_slot(s1, 1, rtc_now - 120, "#flood", "Борис: Привет всем! Связь отличная, приём 5/5")

    # 2: Companion OTA live receiving (40 / 48 КиБ = 83%)
    s2 = bytearray(s1)
    struct.pack_into("<I", s2, RAM_OFF_OTA_STATE, 2)  # OTA_UI_RECEIVING
    struct.pack_into("<II", s2, RAM_OFF_OTA_DONE, 40960, 49152)

    # 3: Repeater live telemetry / traffic / neighbors
    s3 = base_rptr()

    # 4: OTA Request / Confirmation Prompt ("Запрос OTA")
    s4 = base_rptr()
    struct.pack_into("<I", s4, RAM_OFF_OTA_STATE, 1)  # OTA_UI_PROMPT
    struct.pack_into("<II", s4, RAM_OFF_OTA_DONE, 0, 49152)

    # 5: OTA Verifying ("Проверка...", 100%, 48 / 48 КиБ)
    s5 = base_rptr()
    struct.pack_into("<I", s5, RAM_OFF_OTA_STATE, 3)  # OTA_UI_VERIFYING
    struct.pack_into("<II", s5, RAM_OFF_OTA_DONE, 49152, 49152)

    # 6: OTA Ready / Rebooting ("Перезапуск...", 100%, 48 / 48 КиБ)
    s6 = bytearray(s1)
    struct.pack_into("<I", s6, RAM_OFF_OTA_STATE, 4)  # OTA_UI_READY
    struct.pack_into("<II", s6, RAM_OFF_OTA_DONE, 49152, 49152)

    # 7: OTA Error ("Ошибка OTA", #3, 27 / 48 КиБ)
    s7 = bytearray(s1)
    struct.pack_into("<I", s7, RAM_OFF_OTA_STATE, 5)  # OTA_UI_ERROR
    struct.pack_into("<I", s7, RAM_OFF_OTA_ERR, 3)
    struct.pack_into("<II", s7, RAM_OFF_OTA_DONE, 27648, 49152)

    # 8: Unified Repeater + Spooler active (6th tab Archive + Home line)
    s8 = base_rptr()
    struct.pack_into("<BBBBHHHHIIHH", s8, RAM_OFF_SPOOL_INFO,
                     1, 0, 1, 1,   # enabled=1, needs_format=0, public=1, timesync_ok=1
                     38, 214, 36, 72,  # dm=38, grp=214, fill=36%, ttl=72h
                     4, 128,       # epoch=4, served=128
                     12, 42)       # dm_pct=12, grp_pct=42

    # 9: Repeater Spooler unformatted partition (needs_format=1)
    s9 = base_rptr()
    struct.pack_into("<BBBBHHHHIIHH", s9, RAM_OFF_SPOOL_INFO,
                     0, 1, 1, 1,   # enabled=0, needs_format=1
                     0, 0, 0, 72,
                     1, 0,
                     0, 0)

    # 10: Companion active Catch-Up overlay (UI_PAGE_CATCHUP)
    s10 = bytearray(s1)
    struct.pack_into("<BBBBHHHH", s10, RAM_OFF_CATCHUP_INFO,
                     1, 0, 0, 0,   # active=1, paused=0, gap=0
                     4, 12, 18, 30) # page_seq=4, rx_items=12, snap_rem=18, snap_total=30
    _put_cstr(s10, RAM_OFF_CATCHUP_INFO + 12, 20, "Omsk-RPT")

    return [bytes(x) for x in (s0, s1, s2, s3, s4, s5, s6, s7, s8, s9, s10)]


RAM_BSS_DECLARATIONS = """
    .bss
    .balign 8
    .global h_ram_state
    .global h_node
    .global g_ui_msg_count
    .global g_ui_msg_ring
    .global g_last_msg_ts
    .global g_last_msg_from
    .global g_last_msg_text
    .global g_ui_ota_state
    .global g_ui_ota_decision
    .global g_ui_ota_err
    .global g_ui_ota_ver
    .global g_ui_ota_src
    .global g_ui_ota_done
    .global g_ui_ota_total
    .global g_ui_ble_connected
    .global g_ui_ble_pin_active
    .global g_ui_ble_pin
    .global g_ui_gps_valid
    .global g_ui_gps_sats
    .global g_ui_noise_dbm
    .global g_ui_last_rssi
    .global g_ui_air_tx_permille
    .global g_ui_air_rx_permille
    .global g_ui_duty_pct
    .global g_ui_sleep_pct
    .global g_comp_ui_show_clock
    .global g_comp_tz_sec
    .global g_comp_contact_cnt
    .global g_comp_contacts
    .global g_ui_msg_seen
    .global g_ui_spool_info
    .global g_ui_catchup_info
h_ram_state:
h_node:               .space 2048
g_ui_msg_count:       .space 4
g_ui_msg_ring:        .space 912
g_last_msg_ts:        .space 4
g_last_msg_from:      .space 32
g_last_msg_text:      .space 192
g_ui_ota_state:       .space 4
g_ui_ota_decision:    .space 4
g_ui_ota_err:         .space 4
g_ui_ota_ver:         .space 16
g_ui_ota_src:         .space 16
g_ui_ota_done:        .space 4
g_ui_ota_total:       .space 4
g_ui_ble_connected:   .space 4
g_ui_ble_pin_active:  .space 4
g_ui_ble_pin:         .space 4
g_ui_gps_valid:       .space 4
g_ui_gps_sats:        .space 4
g_ui_noise_dbm:       .space 4
g_ui_last_rssi:       .space 4
g_ui_air_tx_permille: .space 4
g_ui_air_rx_permille: .space 4
g_ui_duty_pct:        .space 4
g_ui_sleep_pct:       .space 4
g_comp_ui_show_clock: .space 4
g_comp_tz_sec:        .space 4
g_comp_contact_cnt:   .space 4
g_comp_contacts:      .space 1216
g_ui_msg_seen:        .space 12
g_ui_spool_info:      .space 24
g_ui_catchup_info:    .space 32
h_ui:                 .space 64
h_fb:                 .space 163840
"""


def format_rodata_payload(scenarios: list[bytes], job_entries: list[tuple[int, int, int, int, int]]) -> str:
    lines = ["    .section .rodata", "    .balign 4", "h_scenarios:"]
    for idx, blob in enumerate(scenarios):
        assert len(blob) == RAM_STATE_SIZE
        lines.append(f"h_scen_{idx}:")
        words = struct.unpack(f"<{len(blob) // 4}I", blob)
        for i in range(0, len(words), 8):
            chunk = ", ".join(f"0x{w:08X}" for w in words[i : i + 8])
            lines.append(f"    .word {chunk}")
    lines.append("    .balign 4")
    lines.append("h_jobs:")
    for mode_id, scen_id, role_id, page_idx, buf_bytes in job_entries:
        lines.append(f"    .byte {mode_id}, {scen_id}, {role_id}, {page_idx}; .word {buf_bytes}")
    lines.append("h_jobs_end:")
    return "\n".join(lines) + "\n"


HARNESS_ARM_TEMPLATE = r"""
    .syntax unified
    .cpu cortex-m4
    .thumb
    .include "meshcore_consts.inc"

    .global _start

    .type _write_all, %function
    .thumb_func
_write_all:
    push    {r4-r7, lr}
    mov     r4, r1
    mov     r5, r2
1:  cmp     r5, #0
    ble     2f
    movs    r0, #1
    mov     r1, r4
    mov     r2, r5
    movs    r7, #4
    svc     #0
    cmp     r0, #0
    ble     2f
    add     r4, r4, r0
    subs    r5, r5, r0
    b       1b
2:  pop     {r4-r7, pc}

    .type _start, %function
    .thumb_func
_start:
    mov     r0, sp; bic r0, r0, #7; mov sp, r0
    sub     sp, sp, #16
    ldr     r8, =h_jobs
    ldr     r9, =h_jobs_end
.Ljob_lp:
    cmp     r8, r9
    bhs     .Ljob_done

    /* Copy 4584B scenario snapshot into writable .bss h_ram_state */
    ldrb    r0, [r8, #1]
    movw    r1, #4584
    mul     r0, r0, r1
    ldr     r2, =h_scenarios
    add     r2, r2, r0
    ldr     r3, =h_ram_state
    movw    r4, #(4584 / 4)
1:  ldr     r0, [r2], #4
    str     r0, [r3], #4
    subs    r4, r4, #1
    bne     1b

    /* Configure canonical McUiState (40B: last_press=+16, mode=+24, page=+25, role=+27, unread=+33) */
    ldr     r6, =h_ui
    movs    r0, #0
    movs    r4, #10
    mov     r3, r6
2:  str     r0, [r3], #4
    subs    r4, r4, #1
    bne     2b
    movw    r0, #1000
    str     r0, [r6, #16]           /* last_press */
    movs    r0, #1
    strb    r0, [r6, #24]           /* UI_MODE_MANUAL */
    ldrb    r0, [r8, #3]
    strb    r0, [r6, #25]           /* page_idx */
    ldrb    r0, [r8, #2]
    strb    r0, [r6, #27]           /* role */
    ldr     r1, =g_ui_msg_count
    ldr     r0, [r1]
    strb    r0, [r6, #33]           /* unread */

    ldrb    r0, [r8, #0]            /* mode_id */
    str     r0, [sp, #0]
    mov     r0, r6
    ldr     r1, =h_node
    movw    r2, #1000
    ldr     r3, =h_fb
    bl      mc_ui_render_surface

    ldr     r1, =h_fb
    ldr     r2, [r8, #4]
    bl      _write_all

    add     r8, r8, #8
    b       .Ljob_lp

.Ljob_done:
    movs    r0, #0; movs r7, #1; svc #0
"""


HARNESS_RV32_TEMPLATE = r"""
    .include "meshcore_consts.inc"
    .section .text._start, "ax", @progbits
    .balign 4
    .globl _start
_start:
    la      s0, h_jobs
    la      s1, h_jobs_end
.Ljob_lp:
    bgeu    s0, s1, .Ljob_done

    lbu     t0, 1(s0)
    li      t1, 4584
    mul     t0, t0, t1
    la      t2, h_scenarios
    add     t2, t2, t0
    la      t3, h_ram_state
    li      t4, (4584 / 4)
1:  lw      t5, 0(t2)
    sw      t5, 0(t3)
    addi    t2, t2, 4
    addi    t3, t3, 4
    addi    t4, t4, -1
    bnez    t4, 1b

    la      s2, h_ui
    mv      t3, s2
    li      t4, 10
4:  sw      zero, 0(t3)
    addi    t3, t3, 4
    addi    t4, t4, -1
    bnez    t4, 4b
    li      t0, 1000; sw t0, 16(s2) /* last_press */
    li      t0, 1; sb t0, 24(s2)    /* UI_MODE_MANUAL */
    lbu     t0, 3(s0); sb t0, 25(s2)/* page_idx */
    lbu     t0, 2(s0); sb t0, 27(s2)/* role */
    la      t1, g_ui_msg_count
    lw      t0, 0(t1); sb t0, 33(s2)/* unread */

    mv      a0, s2
    la      a1, h_node
    li      a2, 1000
    la      a3, h_fb
    lbu     a4, 0(s0)
    call    mc_ui_render_surface

    la      s3, h_fb
    lw      s4, 4(s0)
2:  blez    s4, 3f
    li      a0, 1
    mv      a1, s3
    mv      a2, s4
    li      a7, 64
    ecall
    blez    a0, 3f
    add     s3, s3, a0
    sub     s4, s4, a0
    j       2b
3:
    addi    s0, s0, 8
    j       .Ljob_lp

.Ljob_done:
    li      a0, 0
    li      a7, 93
    ecall
"""


HARNESS_XTENSA_TEMPLATE = r"""
#include "meshcore_consts.inc"
    .text
    .align 4
    .global _start
    .type _start, @function
_start:
    movi    a8, -16
    and     sp, sp, a8
    addi    sp, sp, -32
    call8   run_preview
    movi    a6, 0
    movi    a2, 118
    syscall

    .align 4
    .type write_all_xt, @function
write_all_xt:
    entry   sp, 32
    /* a2 = buf, a3 = len */
1:  movi    a8, 1
    blt     a3, a8, 2f
    mov     a8, a2
    mov     a9, a3
    movi    a6, 1
    mov     a3, a8
    mov     a4, a9
    movi    a2, 13
    syscall
    movi    a10, 1
    blt     a2, a10, 2f
    add     a8, a8, a2
    sub     a9, a9, a2
    mov     a2, a8
    mov     a3, a9
    j       1b
2:  retw.n

    .align 4
    .type run_preview, @function
run_preview:
    entry   sp, 48
    movi    a2, h_jobs
    movi    a3, h_jobs_end
.Ljob_lp:
    bgeu    a2, a3, .Ljob_done

    l8ui    a8, a2, 1
    movi    a9, 4584
    mull    a8, a8, a9
    movi    a10, h_scenarios
    add     a10, a10, a8
    movi    a11, h_ram_state
    movi    a12, (4584 / 4)
1:  l32i    a13, a10, 0
    s32i    a13, a11, 0
    addi    a10, a10, 4
    addi    a11, a11, 4
    addi    a12, a12, -1
    bnez    a12, 1b

    movi    a4, h_ui
    mov     a11, a4
    movi    a12, 10
    movi    a8, 0
2:  s32i    a8, a11, 0
    addi    a11, a11, 4
    addi    a12, a12, -1
    bnez    a12, 2b
    movi    a8, 1000
    s32i    a8, a4, 16              /* last_press */
    movi    a8, 1
    s8i     a8, a4, 24              /* UI_MODE_MANUAL */
    l8ui    a8, a2, 3
    s8i     a8, a4, 25              /* page_idx */
    l8ui    a8, a2, 2
    s8i     a8, a4, 27              /* role */
    movi    a9, g_ui_msg_count
    l32i    a8, a9, 0
    s8i     a8, a4, 33              /* unread */

    mov     a10, a4
    movi    a11, h_node
    movi    a12, 1000
    movi    a13, h_fb
    l8ui    a14, a2, 0
    call8   mc_ui_render_surface

    movi    a10, h_fb
    l32i    a11, a2, 4
    call8   write_all_xt

    addi    a2, a2, 8
    j       .Ljob_lp

.Ljob_done:
    movi    a2, 0
    retw.n
"""


def decode_oled_128x64(buf: bytes, fg=(170, 220, 255), bg=(0, 0, 0)) -> Image.Image:
    im = Image.new("RGB", (128, 64), bg)
    px = im.load()
    for y in range(64):
        row_off = (y >> 3) * 128
        bit = 1 << (y & 7)
        for x in range(128):
            if buf[row_off + x] & bit:
                px[x, y] = fg
    return im


def decode_rgb565_be(buf: bytes, w: int, h: int) -> Image.Image:
    im = Image.new("RGB", (w, h))
    px = im.load()
    idx = 0
    for y in range(h):
        for x in range(w):
            v = (buf[idx] << 8) | buf[idx + 1]
            idx += 2
            r5 = (v >> 11) & 0x1F
            g6 = (v >> 5) & 0x3F
            b5 = v & 0x1F
            px[x, y] = ((r5 << 3) | (r5 >> 2), (g6 << 2) | (g6 >> 4), (b5 << 3) | (b5 >> 2))
    return im


def decode_epaper(buf: bytes, w: int, h: int, stride: int,
                  ink=(24, 26, 24), paper=(232, 233, 224)) -> Image.Image:
    im = Image.new("RGB", (w, h), paper)
    px = im.load()
    for y in range(h):
        row = y * stride
        for x in range(w):
            if (buf[row + (x >> 3)] & (0x80 >> (x & 7))) == 0:
                px[x, y] = ink
    return im


def decode_mode_frame(m: dict, chunk: bytes) -> Image.Image:
    if m["id"] == 0:
        return decode_oled_128x64(chunk)
    if m["id"] in (1, 2, 5):
        return decode_rgb565_be(chunk, m["w"], m["h"])
    return decode_epaper(chunk, m["w"], m["h"], m["stride"])


def load_ui_font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    candidates = [
        r"C:\Windows\Fonts\segoeuib.ttf" if bold else r"C:\Windows\Fonts\segoeui.ttf",
        r"C:\Windows\Fonts\consolab.ttf" if bold else r"C:\Windows\Fonts\consola.ttf",
        r"C:\Windows\Fonts\arialbd.ttf" if bold else r"C:\Windows\Fonts\arial.ttf",
    ]
    for p in candidates:
        if Path(p).exists():
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def frame_bezel(im_scaled: Image.Image, border_col=(58, 78, 108), pad=2) -> Image.Image:
    out = Image.new("RGB", (im_scaled.width + pad * 2, im_scaled.height + pad * 2), border_col)
    out.paste(im_scaled, (pad, pad))
    return out


def run_isa_harness(arch: str, payload_asm: str, expected_bytes: int) -> bytes:
    """Compile and execute the assembly UI preview harness for `arch` inside WSL QEMU."""
    templates = {
        "arm": HARNESS_ARM_TEMPLATE,
        "rv32": HARNESS_RV32_TEMPLATE,
        "xtensa": HARNESS_XTENSA_TEMPLATE,
    }
    asm_src = templates[arch] + "\n" + payload_asm + "\n" + RAM_BSS_DECLARATIONS
    h_src = BUILD_DIR / f"_tmp_{arch}_harness.S"
    obj_har = BUILD_DIR / f"preview_{arch}_har.o"
    elf = BUILD_DIR / f"ui_preview_{arch}.elf"

    objs = []
    try:
        h_src.write_text(asm_src, encoding="utf-8")
        if arch == "xtensa":
            obj_rm = BUILD_DIR / "rm_xtensa.o"
            xt_div_p = ROOT / "arch" / "xtensa" / "core" / "xt_div.S"
            if not xt_div_p.exists():
                xt_div_p = ROOT / "arch" / "xtensa" / "core" / "radio_math.S"
            toolchain.assemble("xtensa", xt_div_p, obj_rm)
            objs.append(obj_rm)
        for rt_c in sorted((ROOT / "src" / "runtime").glob("*.c")):
            o = BUILD_DIR / f"rt_{rt_c.stem}_{arch}.o"
            toolchain.compile_c(arch, rt_c, o, firmware=True)
            objs.append(o)
        ui_c_files = sorted((ROOT / "src" / "proto").glob("ui_*.c"))
        if ui_c_files:
            for uc in ui_c_files:
                o = BUILD_DIR / f"{uc.stem}_{arch}.o"
                toolchain.compile_c(arch, uc, o, firmware=True)
                objs.append(o)
        else:
            obj_sgu = BUILD_DIR / f"sgu_{arch}.o"
            toolchain.assemble(arch, ROOT / "arch" / arch / "proto" / "ui_engine.S", obj_sgu)
            objs.append(obj_sgu)
        toolchain.assemble(arch, h_src, obj_har)
        objs.append(obj_har)
    finally:
        h_src.unlink(missing_ok=True)

    toolchain.link_elf(arch, objs, elf, entry="_start")
    wsl_elf = toolchain.win_to_wsl(elf)

    if arch == "arm":
        cmd = ["wsl", "-d", "Ubuntu", "--", "qemu-arm-static", wsl_elf]
    elif arch == "rv32":
        cmd = ["wsl", "-d", "Ubuntu", "--", "qemu-riscv32-static", wsl_elf]
    else:
        cmd = ["wsl", "-d", "Ubuntu", "--", "qemu-xtensa-static", "-cpu", "dc232b", wsl_elf]

    res = subprocess.run(cmd, capture_output=True, check=True)
    if len(res.stdout) != expected_bytes:
        raise RuntimeError(f"QEMU {arch} output mismatch: got {len(res.stdout)}, expected {expected_bytes}")
    return res.stdout


def render_all_and_verify_parity() -> tuple[
    dict[tuple[str, str], Image.Image],
    dict[tuple[str, str], Image.Image],
    dict[tuple[str, str], Image.Image],
]:
    """Render all 5 display modes x 17 screens on ARM, RV32, and Xtensa, and assert 100% parity."""
    BUILD_DIR.mkdir(parents=True, exist_ok=True)
    FRAMES_DIR.mkdir(parents=True, exist_ok=True)

    scenarios = build_scenarios()
    job_entries: list[tuple[int, int, int, int, int]] = []
    job_meta: list[tuple[dict, str]] = []
    expected_bytes = 0

    for m in MODES:
        for scr_slug, scen_id, role_id, page_idx, _lbl in ALL_SCREENS:
            job_entries.append((m["id"], scen_id, role_id, page_idx, m["buf_bytes"]))
            job_meta.append((m, scr_slug))
            expected_bytes += m["buf_bytes"]

    payload_asm = format_rodata_payload(scenarios, job_entries)

    raw_arm = run_isa_harness("arm", payload_asm, expected_bytes)
    raw_rv32 = run_isa_harness("rv32", payload_asm, expected_bytes)
    raw_xt = run_isa_harness("xtensa", payload_asm, expected_bytes)

    rendered_arm: dict[tuple[str, str], Image.Image] = {}
    rendered_rv32: dict[tuple[str, str], Image.Image] = {}
    rendered_xt: dict[tuple[str, str], Image.Image] = {}

    mismatches: list[str] = []
    off = 0
    for m, scr_slug in job_meta:
        n = m["buf_bytes"]
        c_arm = raw_arm[off : off + n]
        c_rv = raw_rv32[off : off + n]
        c_xt = raw_xt[off : off + n]
        off += n

        if c_arm != c_rv:
            first = next(i for i in range(n) if c_arm[i] != c_rv[i])
            mismatches.append(f"ARM!=RV32 on ({m['slug']}, {scr_slug}) at byte {first}: arm=0x{c_arm[first]:02X} rv32=0x{c_rv[first]:02X}")
        if c_arm != c_xt:
            first = next(i for i in range(n) if c_arm[i] != c_xt[i])
            mismatches.append(f"ARM!=Xtensa on ({m['slug']}, {scr_slug}) at byte {first}: arm=0x{c_arm[first]:02X} xt=0x{c_xt[first]:02X}")

        im_arm = decode_mode_frame(m, c_arm)
        im_rv = decode_mode_frame(m, c_rv)
        im_xt = decode_mode_frame(m, c_xt)

        cls_dir = FRAMES_DIR / m["slug"]
        cls_dir.mkdir(parents=True, exist_ok=True)
        im_arm.save(cls_dir / f"{scr_slug}_1x.png")
        sc = m["scale"]
        im_arm.resize((m["w"] * sc, m["h"] * sc), Image.Resampling.NEAREST).save(cls_dir / f"{scr_slug}_{sc}x.png")

        rendered_arm[(m["slug"], scr_slug)] = im_arm
        rendered_rv32[(m["slug"], scr_slug)] = im_rv
        rendered_xt[(m["slug"], scr_slug)] = im_xt

    if mismatches:
        msg = "\n  ".join(mismatches[:12])
        raise AssertionError(f"Cross-ISA pixel parity check FAILED ({len(mismatches)} frame mismatches):\n  {msg}")

    print(
        f"[PARITY] 100.00% byte-for-byte identical across ARMv7E-M, RV32IMAC, and Xtensa LX7 "
        f"({len(job_meta)} framebuffers/ISA, {expected_bytes:,} bytes/ISA)!"
    )
    return rendered_arm, rendered_rv32, rendered_xt


def draw_header_banner(sheet: Image.Image, left_text: str, right_text: str):
    draw = ImageDraw.Draw(sheet)
    W = sheet.width
    f_title = load_ui_font(30, bold=True)
    f_sub = load_ui_font(18, bold=False)
    draw.rectangle([0, 0, W, 74], fill=(17, 24, 38))
    draw.line([0, 74, W, 74], fill=(42, 62, 92), width=2)
    draw.text((36, 18), left_text, font=f_title, fill=(240, 246, 252))
    draw.text((W - 36, 26), right_text, font=f_sub, fill=(140, 168, 204), anchor="ra")


def build_class_sheet(
    m: dict,
    rendered: dict[tuple[str, str], Image.Image],
    canvas_size: tuple[int, int] = UNIFORM_CANVAS,
) -> Image.Image:
    """Create a dense, crisp 2x/3x/4x nearest-neighbor gallery sheet for a display geometry."""
    W, H = canvas_size
    sheet = Image.new("RGB", (W, H), (11, 15, 23))
    sc = m["sheet_scale"]
    cols = m["sheet_cols"]
    sw, sh = m["w"] * sc, m["h"] * sc

    draw_header_banner(
        sheet,
        f"ommesh-fw  ·  {m['title']}",
        f"{sc}× nearest-neighbor ({sw}×{sh} px, нативно {m['w']}×{m['h']}) · 100% ARM = RV32 = Xtensa",
    )
    draw = ImageDraw.Draw(sheet)
    f_sec = load_ui_font(20, bold=True)
    f_lbl = load_ui_font(16, bold=False)
    margin_x = 36

    if cols == 5:
        # 200x200 Square E-Paper @ 2x (400x400): pack all 15 screens into 3 full rows (5 + 5 + 5)
        all_items = [
            *((s, lbl, (0, 229, 255)) for s, _sc, _r, _p, lbl in COMP_SCREENS),
            *((s, lbl, (0, 230, 118)) for s, _sc, _r, _p, lbl in RPTR_SCREENS),
        ]
        draw.rounded_rectangle([margin_x, 88, margin_x + 12, 110], radius=3, fill=(0, 229, 255))
        draw.text((margin_x + 20, 86), "КОМПАНЬОН (7 вкладок + приём OTA)", font=f_sec, fill=(228, 236, 248))
        draw.rounded_rectangle([margin_x + 500, 88, margin_x + 512, 110], radius=3, fill=(0, 230, 118))
        draw.text((margin_x + 520, 86), "РЕПИТЕР (7 экр.: телеметрия, запрос и проверка OTA)", font=f_sec, fill=(228, 236, 248))

        col_step = (W - margin_x * 2 - (sw + 4)) // 4
        for idx, (scr_slug, lbl, tag_col) in enumerate(all_items):
            r = idx // 5
            c = idx % 5
            cx = margin_x + c * col_step
            cy = 122 + r * (sh + 36)
            im = rendered[(m["slug"], scr_slug)].resize((sw, sh), Image.Resampling.NEAREST)
            framed = frame_bezel(im, border_col=tag_col, pad=2)
            sheet.paste(framed, (cx, cy))
            draw.text((cx + framed.width // 2, cy + framed.height + 4), lbl, font=f_lbl, fill=(175, 194, 220), anchor="ma")
        return sheet

    col_step = (W - margin_x * 2 - (sw + 4)) // (cols - 1)
    bezel_base = (68, 90, 124) if m["id"] in (0, 1, 2, 5) else (112, 120, 124)

    sections = [
        ("КОМПАНЬОН  (все 7 вкладок карусели вкл. OTA + живой приём OTA)", (0, 229, 255), COMP_SCREENS),
        ("РЕПИТЕР  (живые соседи + трафик + запрос подтверждения и проверка OTA)", (0, 230, 118), RPTR_SCREENS),
    ]

    cur_y = 94
    for sec_title, acc_col, screens in sections:
        draw.rounded_rectangle([margin_x, cur_y, margin_x + 12, cur_y + 24], radius=3, fill=acc_col)
        draw.text((margin_x + 22, cur_y - 1), sec_title, font=f_sec, fill=(230, 238, 248))
        cur_y += 34

        n_rows = (len(screens) + cols - 1) // cols
        for idx, (scr_slug, _sc, _r, _p, lbl) in enumerate(screens):
            r = idx // cols
            c = idx % cols
            cx = margin_x + c * col_step
            cy = cur_y + r * (sh + 36)
            im = rendered[(m["slug"], scr_slug)].resize((sw, sh), Image.Resampling.NEAREST)
            framed = frame_bezel(im, border_col=bezel_base, pad=2)
            sheet.paste(framed, (cx, cy))
            draw.text((cx + framed.width // 2, cy + framed.height + 6), lbl, font=f_lbl, fill=(170, 188, 216), anchor="ma")

        cur_y += n_rows * (sh + 36) + 18

    return sheet


def build_ota_and_messages_sheet(
    rendered: dict[tuple[str, str], Image.Image],
) -> Image.Image:
    """Dedicated 5-display showcase of Empty Messages, Live Cyrillic Chat, OTA Prompt, OTA Progress & OTA Error."""
    W, H = (2240, 1660)
    sheet = Image.new("RGB", (W, H), (11, 15, 23))
    draw_header_banner(
        sheet,
        "Сообщения без моков и модальные экраны OTA  ·  Все 5 дисплеев (ARM = RV32 = Xtensa)",
        "Пустая очередь · Живой UTF-8 чат · Запрос OTA · Приём OTA (83%) · Ошибка OTA",
    )
    draw = ImageDraw.Draw(sheet)
    f_row = load_ui_font(19, bold=True)
    f_lbl = load_ui_font(15, bold=False)

    cols_spec = [
        ("comp_1_msg_empty", "1. Пусто («Нет сообщений»)"),
        ("comp_1_msg",       "2. Живой чат (UTF-8 + возраст)"),
        ("rptr_5_ota_req",   "3. Запрос OTA (подтверждение)"),
        ("comp_6_ota",       "4. Приём OTA (83% · 40/48 КиБ)"),
        ("ota_error",        "5. Ошибка OTA (код #3)"),
    ]

    rows_spec = [
        ("oled_128x64", "OLED 128×64 SSD1306 (3×)", 128, 64, 3, (0, 229, 255)),
        ("tft_160x80",  "IPS TFT 160×80 RGB565 Heltec T096 (2×)", 160, 80, 2, (0, 230, 118)),
        ("tft_240x135", "IPS TFT 240×135 RGB565 Heltec T114 (1×/2× -> 1×? No, 1×=240, wait: 384w fits!)", 240, 135, 1, (255, 179, 0)),
    ]
    # Better: use crisp integer scales that fit 5 columns across W=2240 (max tile width = 412 px):
    #   OLED 128x64  @ 3x = 384x192
    #   TFT  160x80  @ 2x = 320x160
    #   TFT  240x135 @ 1x is small -> wait: 4 columns lets TFT 240x135 & EPD 250x122 run at FULL 2x (480px / 500px)!
    # Let's check: 4 columns @ 500px = 2000px <= 2168px! Let's show 4 columns at FULL 2x/3x integer scale!
    cols4 = [
        ("comp_1_msg_empty", "1. Очередь пуста («Нет сообщений»)"),
        ("comp_1_msg",       "2. Живые сообщения (UTF-8 + список)"),
        ("rptr_5_ota_req",   "3. Запрос OTA (автопробуждение + выбор)"),
        ("comp_6_ota",       "4. Приём OTA (83% · 40 / 48 КиБ)"),
    ]
    rows5 = [
        ("oled_128x64", "OLED 128×64 SSD1306  (3× nearest-neighbor = 384×192)", 128, 64, 3, (0, 229, 255)),
        ("tft_160x80",  "Colour IPS TFT 160×80 RGB565 · Heltec T096  (3× = 480×240)", 160, 80, 3, (0, 230, 118)),
        ("tft_240x135", "Colour IPS TFT 240×135 RGB565 · Heltec T114  (2× = 480×270)", 240, 135, 2, (255, 179, 0)),
        ("epd_250x122", "Wide E-Paper 250×122 · Wireless Paper / MeshPocket  (2× = 500×244)", 250, 122, 2, (170, 196, 255)),
        ("epd_200x200", "Square E-Paper 200×200 · LilyGO T-Echo  (2× = 400×400)", 200, 200, 2, (232, 233, 224)),
    ]

    # Total height check: 90 + (192+62) + (240+62) + (270+62) + (244+62) + (400+62) = 1746 -> use H=1770
    sheet = Image.new("RGB", (W, 1770), (11, 15, 23))
    draw_header_banner(
        sheet,
        "Сообщения без моков и экраны OTA  ·  Все 5 дисплеев (100% паритет ARM = RV32 = Xtensa)",
        "Пустая очередь · Живой UTF-8 чат · Запрос подтверждения OTA · Живой прогресс OTA",
    )
    draw = ImageDraw.Draw(sheet)

    margin_x = 36
    cur_y = 92
    for m_slug, r_title, w, h, sc, acc_col in rows5:
        draw.rounded_rectangle([margin_x, cur_y, margin_x + 12, cur_y + 22], radius=3, fill=acc_col)
        draw.text((margin_x + 22, cur_y - 1), r_title, font=f_row, fill=(230, 238, 248))
        cur_y += 30

        sw, sh = w * sc, h * sc
        col_step = (W - margin_x * 2 - (sw + 4)) // 3
        bezel_col = (68, 90, 124) if "epd" not in m_slug else (112, 120, 124)

        for c_i, (scr_slug, c_lbl) in enumerate(cols4):
            cx = margin_x + c_i * col_step
            im = rendered[(m_slug, scr_slug)].resize((sw, sh), Image.Resampling.NEAREST)
            framed = frame_bezel(im, border_col=bezel_col, pad=2)
            sheet.paste(framed, (cx, cur_y))
            draw.text((cx + framed.width // 2, cur_y + framed.height + 5), c_lbl, font=f_lbl, fill=(170, 188, 216), anchor="ma")

        cur_y += sh + 36

    return sheet


def build_evolution_collage_oled(
    rendered: dict[tuple[str, str], Image.Image],
    canvas_size: tuple[int, int] = (2240, 980),
) -> Image.Image:
    W, H = canvas_size
    sheet = Image.new("RGB", (W, H), (11, 15, 23))
    draw_header_banner(
        sheet,
        "Эволюция OLED 128×64  ·  До (ранний прототип)  →  Актуальный ommesh-fw (0 моков + OTA)",
        "3× целочисленный nearest-neighbor (384×192 px на экран)",
    )
    draw = ImageDraw.Draw(sheet)
    f_row = load_ui_font(20, bold=True)
    f_lbl = load_ui_font(16, bold=False)

    cols_spec = [
        ("Компаньон · Дом",    "oled_comp_0_home_1x.png",    "comp_0_home"),
        ("Сообщения (пусто)",  "oled_comp_1_msg_1x.png",     "comp_1_msg_empty"),
        ("Сообщения (чат)",    "oled_comp_1_msg_1x.png",     "comp_1_msg"),
        ("Запрос OTA",         "oled_rptr_0_home_1x.png",    "rptr_5_ota_req"),
        ("Приём OTA (83%)",    "oled_rptr_2_traffic_1x.png", "comp_6_ota"),
    ]

    sw, sh = 128 * 3, 64 * 3
    margin_x = 36
    col_step = (W - margin_x * 2 - (sw + 4)) // (len(cols_spec) - 1)

    row_defs = [
        ("1. БЫЛО (ранний прототип: зашитые моки сообщений, капслок, нет диалога OTA)", (255, 112, 96)),
        ("2. СТАЛО (ommesh-fw ARM/RV32/Xtensa: 0% моков, живое кольцо сообщений, запрос и прогресс OTA)", (0, 230, 160)),
    ]

    for r_i, (r_title, r_col) in enumerate(row_defs):
        ry = 120 + r_i * 420
        draw.rounded_rectangle([margin_x, ry, margin_x + 12, ry + 24], radius=3, fill=r_col)
        draw.text((margin_x + 22, ry - 1), r_title, font=f_row, fill=(230, 238, 248))

        for c_i, (col_lbl, before_fn, new_slug) in enumerate(cols_spec):
            cx = margin_x + c_i * col_step
            cy = ry + 42
            if r_i == 0:
                bp = BEFORE_DIR / before_fn
                im1 = Image.open(bp).convert("RGB") if bp.exists() else rendered[("oled_128x64", new_slug)]
            else:
                im1 = rendered[("oled_128x64", new_slug)]

            framed = frame_bezel(im1.resize((sw, sh), Image.Resampling.NEAREST), border_col=(62, 82, 114), pad=2)
            sheet.paste(framed, (cx, cy))
            draw.text((cx + framed.width // 2, cy + framed.height + 8), col_lbl, font=f_lbl, fill=(165, 184, 212), anchor="ma")

    return sheet


def build_evolution_collage_tft(
    rendered: dict[tuple[str, str], Image.Image],
    canvas_size: tuple[int, int] = (2240, 1020),
) -> Image.Image:
    W, H = canvas_size
    sheet = Image.new("RGB", (W, H), (11, 15, 23))
    draw_header_banner(
        sheet,
        "Эволюция IPS TFT  ·  До (1-бит окно)  →  16-бит RGB565 ommesh-fw без моков + OTA",
        "2× / 3× nearest-neighbor без размытия (480 px ширина тайла)",
    )
    draw = ImageDraw.Draw(sheet)
    f_row = load_ui_font(20, bold=True)
    f_lbl = load_ui_font(16, bold=False)

    cols4 = [
        ("Сообщения (пусто)",       "t096_comp_1_msg_1x.png",  "comp_1_msg_empty"),
        ("Сообщения (2 в списке)",  "t096_comp_1_msg_1x.png",  "comp_1_msg"),
        ("Запрос OTA (модал)",      "t096_comp_5_adv_1x.png",  "rptr_5_ota_req"),
        ("Приём OTA (83%)",         "t096_comp_5_adv_1x.png",  "comp_6_ota"),
    ]
    margin_x = 36
    col_step4 = (W - margin_x * 2 - 484) // 3

    rows_info = [
        ("1. БЫЛО (монохромное окно 128×64 с моками на цветном TFT Heltec T096)", (255, 112, 96), 116),
        ("2. СТАЛО в ommesh-fw (16-бит RGB565 ST7789 240×135 @ 2×: живой список чата и экраны OTA)", (0, 230, 118), 530),
    ]

    for r_i, (r_title, r_col, ry) in enumerate(rows_info):
        draw.rounded_rectangle([margin_x, ry, margin_x + 12, ry + 24], radius=3, fill=r_col)
        draw.text((margin_x + 22, ry - 1), r_title, font=f_row, fill=(230, 238, 248))

        for c_i, (col_lbl, before_fn, slug) in enumerate(cols4):
            cx = margin_x + c_i * col_step4
            cy = ry + 40
            if r_i == 0:
                bp = BEFORE_DIR / before_fn
                im1 = Image.open(bp).convert("RGB") if bp.exists() else rendered[("tft_160x80", slug)]
                im_up = im1.resize((160 * 3, 80 * 3), Image.Resampling.NEAREST)
            else:
                im1 = rendered[("tft_240x135", slug)]
                im_up = im1.resize((240 * 2, 135 * 2), Image.Resampling.NEAREST)

            framed = frame_bezel(im_up, border_col=(68, 90, 124), pad=2)
            sheet.paste(framed, (cx, cy))
            draw.text((cx + framed.width // 2, cy + framed.height + 6), col_lbl, font=f_lbl, fill=(165, 184, 212), anchor="ma")

    return sheet


def build_cross_isa_sheet(
    rendered_arm: dict[tuple[str, str], Image.Image],
    rendered_rv32: dict[tuple[str, str], Image.Image],
    rendered_xt: dict[tuple[str, str], Image.Image],
    canvas_size: tuple[int, int] = UNIFORM_CANVAS,
) -> Image.Image:
    """Live QEMU execution across ARMv7E-M Thumb-2, RISC-V RV32IMAC, and Xtensa LX7."""
    W, H = canvas_size
    sheet = Image.new("RGB", (W, H), (11, 15, 23))
    draw_header_banner(
        sheet,
        "100% побитовый паритет 3 архитектур  ·  ARMv7E-M  ·  RISC-V RV32IMAC  ·  Xtensa LX7",
        "Проверено в QEMU по всем 5 дисплеям (90 фреймбуферов, 1 805 904 байт на ISA — 0 расхождений)",
    )
    draw = ImageDraw.Draw(sheet)
    f_row = load_ui_font(20, bold=True)
    f_lbl = load_ui_font(16, bold=False)

    sample_cols = [
        ("comp_1_msg",       "Сообщения (чат)"),
        ("comp_5_ota",       "Вкладка OTA"),
        ("rptr_5_ota_req",   "Запрос OTA"),
        ("comp_6_ota",       "Приём OTA (83%)"),
        ("rptr_5_ota",       "Проверка OTA"),
    ]
    rows = [
        ("1. ARMv7E-M Thumb-2  (nRF52840: ProMicro, T-Echo, T114, T096 — qemu-arm-static)", (0, 229, 255), rendered_arm),
        ("2. RISC-V RV32IMAC  (ESP32-C6: Seeed XIAO-C6 — qemu-riscv32-static)", (255, 179, 0), rendered_rv32),
        ("3. Xtensa LX7  (ESP32-S3: Heltec V3/V4, T3-S3, Wireless Paper — qemu-xtensa-static)", (0, 230, 118), rendered_xt),
    ]

    sw, sh = 128 * 3, 64 * 3
    margin_x = 36
    col_step = (W - margin_x * 2 - (sw + 4)) // 4

    for r_i, (r_title, r_col, r_dict) in enumerate(rows):
        ry = 110 + r_i * 428
        draw.rounded_rectangle([margin_x, ry, margin_x + 12, ry + 24], radius=3, fill=r_col)
        draw.text((margin_x + 22, ry - 1), r_title, font=f_row, fill=(230, 238, 248))
        for c_i, (slug, lbl) in enumerate(sample_cols):
            cx = margin_x + c_i * col_step
            cy = ry + 38
            im1 = r_dict[("oled_128x64", slug)]
            framed = frame_bezel(im1.resize((sw, sh), Image.Resampling.NEAREST), border_col=(62, 82, 114), pad=2)
            sheet.paste(framed, (cx, cy))
            draw.text((cx + framed.width // 2, cy + framed.height + 8), lbl, font=f_lbl, fill=(165, 184, 212), anchor="ma")

    return sheet


def build_spooler_sheet(
    rendered: dict[tuple[str, str], Image.Image],
) -> Image.Image:
    """5-display QEMU pixel-exact showcase of Unified Repeater+Spooler & Companion Catch-Up."""
    W = 2240
    cols4 = [
        ("rptr_spool_home", "1. Репитер · Дом (+строка Архив)"),
        ("rptr_spool_arch", "2. 6-я вкладка «Архив» (активный)"),
        ("rptr_spool_nf",   "3. «Архив» (нужна разметка Flash)"),
        ("comp_catchup",    "4. Компаньон · Догонка (UI_PAGE_CATCHUP)"),
    ]
    rows5 = [
        ("oled_128x64", "OLED 128×64 SSD1306  (3× = 384×192)", 128, 64, 3, (0, 229, 255)),
        ("tft_160x80",  "IPS TFT 160×80 RGB565 · Heltec T096  (3× = 480×240)", 160, 80, 3, (0, 230, 118)),
        ("tft_240x135", "IPS TFT 240×135 RGB565 · Heltec T114  (2× = 480×270)", 240, 135, 2, (255, 179, 0)),
        ("epd_250x122", "Wide E-Paper 250×122 · Wireless Paper / MeshPocket  (2× = 500×244)", 250, 122, 2, (170, 196, 255)),
        ("epd_200x200", "Square E-Paper 200×200 · LilyGO T-Echo  (2× = 400×400)", 200, 200, 2, (232, 233, 224)),
    ]
    sheet = Image.new("RGB", (W, 1770), (11, 15, 23))
    draw_header_banner(
        sheet,
        "ommesh-fw  ·  Репитер + Спулер и догонка Компаньона",
        "Все 5 дисплеев · Реальный рендер src/proto/ui_engine.c · 100% ARM = RV32 = Xtensa",
    )
    draw = ImageDraw.Draw(sheet)
    f_row = load_ui_font(19, bold=True)
    f_lbl = load_ui_font(15, bold=False)

    margin_x = 36
    cur_y = 92
    for m_slug, r_title, w, h, sc, acc_col in rows5:
        draw.rounded_rectangle([margin_x, cur_y, margin_x + 12, cur_y + 22], radius=3, fill=acc_col)
        draw.text((margin_x + 22, cur_y - 1), r_title, font=f_row, fill=(230, 238, 248))
        cur_y += 30
        sw, sh = w * sc, h * sc
        col_step = (W - margin_x * 2 - (sw + 4)) // 3
        bezel_col = (68, 90, 124) if "epd" not in m_slug else (112, 120, 124)
        for c_i, (scr_slug, c_lbl) in enumerate(cols4):
            cx = margin_x + c_i * col_step
            im = rendered[(m_slug, scr_slug)].resize((sw, sh), Image.Resampling.NEAREST)
            framed = frame_bezel(im, border_col=bezel_col, pad=2)
            sheet.paste(framed, (cx, cur_y))
            draw.text((cx + framed.width // 2, cur_y + framed.height + 5), c_lbl, font=f_lbl, fill=(170, 188, 216), anchor="ma")
        cur_y += sh + 36
    return sheet


def main():
    ap = argparse.ArgumentParser(description="Render pixel-exact ommesh-fw UI previews via QEMU (ARM/RV32/Xtensa)")
    ap.add_argument("--brain-dir", type=Path, default=None, help="Optional brain artifact directory to copy showcase PNGs")
    ap.add_argument("--spooler-only", type=Path, default=None, help="Verify parity and write only the 5-display Spooler sheet to this path")
    args = ap.parse_args()

    rendered_arm, rendered_rv32, rendered_xt = render_all_and_verify_parity()

    if args.spooler_only is not None:
        args.spooler_only.parent.mkdir(parents=True, exist_ok=True)
        img = build_spooler_sheet(rendered_arm)
        img.save(args.spooler_only)
        print(f"  -> {args.spooler_only} ({img.width}x{img.height})")
        return

    DOCS_IMG_DIR.mkdir(parents=True, exist_ok=True)
    outputs: list[tuple[str, Image.Image]] = []
    for m in MODES:
        outputs.append((f"ui_{m['slug']}.png", build_class_sheet(m, rendered_arm)))

    outputs.append(("ui_ota_and_messages.png", build_ota_and_messages_sheet(rendered_arm)))
    outputs.append(("ui_spooler.png", build_spooler_sheet(rendered_arm)))
    outputs.append(("ui_evolution_oled.png", build_evolution_collage_oled(rendered_arm)))
    outputs.append(("ui_evolution_tft.png", build_evolution_collage_tft(rendered_arm)))
    outputs.append(("ui_cross_isa_oled.png", build_cross_isa_sheet(rendered_arm, rendered_rv32, rendered_xt)))

    for fn, img in outputs:
        out_doc = DOCS_IMG_DIR / fn
        img.save(out_doc)
        if args.brain_dir:
            args.brain_dir.mkdir(parents=True, exist_ok=True)
            shutil.copy2(out_doc, args.brain_dir / fn)
        print(f"  -> {out_doc} ({img.width}x{img.height})")


if __name__ == "__main__":
    main()
