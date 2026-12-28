# ommesh-fw — End-to-End Subsystem Flows & Hardware Map

> **Agent Fast-Path**: Read this file (~200 lines) *before* opening any firmware source file.
> Use `python tools/symbol_index.py` (`--board`, `--refs`, `--outline`, `--const`) to jump straight to the exact 50–100 lines you need.
>
> **Historical note (2026-12):** the diagram paths below (`arch/<isa>/{core,proto,ota,net}/*.S`, `*.inc` UI files) are from the Phase-1 pure-asm tree. Current shared logic is `src/**.c` (`src/core`, `src/proto`, `src/ota`, `src/app`, …); asm remains only in `arch/*/{crypto,ble,hal}`. Function names are unchanged — use `symbol_index.py` to find the real `file:Lstart-Lend`.

---

## 1. 12-Board Hardware Matrix

| Board | ISA / MCU | Radio | Display (`disp_type`) | BTN Pin (Active-LOW) | Roles | Config Symbol / File |
|---|---|---|---|---|---|---|
| `promicro` | `arm` / nRF52840 | SX1262 | `1` SSD1306 I2C OLED | `P1.00` (`32+0`) | repeater, companion | `board_config` (`boards/promicro/board.S`) |
| `t-echo` | `arm` / nRF52840 | SX1262 | `4` SSD1681 200x200 E-Paper | `P1.10` (`32+10`) | repeater, companion | `board_config` (`boards/t-echo/board.S`) |
| `t114` | `arm` / nRF52840 | SX1262 | `2` ST7789 240x135 SPI TFT | `P1.10` (`32+10`) | repeater, companion | `board_config` (`boards/t114/board.S`) |
| `t096` | `arm` / nRF52840 | SX1262 + FEM | `3` ST7735 160x80 SPI TFT | `P1.10` (`32+10`) | companion | `board_config` (`boards/t096/board.S`) |
| `mesh-pocket` | `arm` / nRF52840 | SX1262 | `5` SSD1680 250x122 E-Paper | `P1.10` (`32+10`) | companion | `board_config` (`boards/mesh-pocket/board.S`) |
| `xiao-c6` | `rv32` / ESP32-C6 | LR2021 | headless (no display) | `GPIO9` (BOOT) | repeater, companion | `board_pinout_info` (`boards/xiao-c6/board.S`) |
| `heltec-v4` | `xtensa` / ESP32-S3 | SX1262 + FEM | `1` SSD1306 I2C OLED | `GPIO0` (PRG) | repeater, companion | `g_board_desc` (`boards/heltec-v4/board.S`) |
| `heltec-v4-r8` | `xtensa` / ESP32-S3R8 | SX1262 + KCT8103L FEM | `1` SSD1306 I2C OLED | `GPIO0` (PRG) | repeater, companion | `g_board_desc` (`boards/heltec-v4-r8/board.S`) |
| `heltec-v3` | `xtensa` / ESP32-S3 | SX1262 | `1` SSD1306 I2C OLED | `GPIO0` (PRG) | repeater, companion | `g_board_cfg` (`boards/heltec-v3/board.S`) |
| `heltec-paper` | `xtensa` / ESP32-S3 | SX1262 | `2` SSD1682 250x122 E-Paper | `GPIO0` (PRG) | repeater, companion | `g_board_cfg` (`boards/heltec-paper/board.S`) |
| `t3s3` | `xtensa` / ESP32-S3 | SX1262 | `1` SSD1306 I2C OLED | `GPIO0` (BOOT) | repeater, companion | `g_board_desc` (`boards/t3s3/board.S`) |
| `m5stack-e22` | `xtensa` / ESP32 | SX1262 + E22 FEM | `7` ILI9342C 320x240 SPI TFT | `GPIO38` (BtnB) | repeater, companion | `g_board_desc` (`boards/m5stack-e22/board.S`) |

> Inspect any board's complete struct & `board_init`: `python tools/symbol_index.py --board <name>`.

### Board Config Struct Offset Differences (Common Pitfall!)

| Field | ARM `board_config` | Xtensa `g_board_cfg` | RV32 `xiao-c6` |
|---|---|---|---|
| `board_id` | `+0` | `+0` | `+0` (`.word`) |
| `display_type` | `+3` (`disp_type`) | `+2` (`display_type`) | none |
| `vext_pin` | `+17` (`BCFG_VEXT_PIN`) | `+16` (`BCFG_OFF_VEXT`) | none |
| `led_pin` | `+18` (`BCFG_LED_PIN`) | `+17` (`BCFG_OFF_LED`) | `+11` in `board_pinout_info` |
| `btn_pin` | `+20` (`BCFG_BTN_PIN`) | `+18` (`BCFG_OFF_BTN`) | hardcoded `GPIO9` |
| `flash_data_addr` | `+48` (`.word`) | fixed linker/partition | fixed linker/partition |

---

## 2. End-to-End Subsystem Pipelines

### Flow 1: Button → UI Navigation → Display Render & Auto-Sleep/Wake

```
boards/<board>/board.S (board_init: configure BTN pull-up; board_config/g_board_cfg pin)
  └─▶ HAL GPIO read:
        ARM:    hal_gpio_cfg_in / hal_gpio_read       (arch/arm/hal/gpio_spim.S)
        Xtensa: hal_gpio_set_input / hal_gpio_read    (arch/xtensa/hal/gpio_spi2.S)
        RV32:   GPIO_IN_REG bit 9                     (arch/rv32/app/app_{companion,repeater}.S)
  └─▶ Shared Button Poll & Dark-Screen Wake (single source of truth per ISA):
        app_poll_button                               (arch/<isa>/app/app_common.S)
          called from app_main (ARM/RV32) or comp_poll_ui_gps / rep_poll_telemetry_ui (Xtensa)
          returns 0=idle, -1=dark screen woke (redraw), >0=UI intent/event
  └─▶ Debounce / Click / Double-Click / Long-Press FSM (UiBtnState):
        mc_ui_btn_event(btn, down, now_ms) -> 0=NONE, 1=NEXT, 2=BACK, 3=ACT
        (arch/<isa>/proto/ui/ui_state.inc)
  └─▶ UI State Transition (pages, OTA modal accept/reject, screen mode, auto-off timer):
        mc_ui_handle_intent(ui, intent, role, now_ms) -> action code
        (arch/<isa>/proto/ui/ui_state.inc)
  └─▶ Framebuffer Render & Hardware Blit / Sleep:
        mc_ui_render_surface                          (arch/<isa>/proto/ui/ui_render.inc)
        ├─ per-screen layouts (OLED 128x64, TFT 160x80, Large 240x135 / EPD):
        │    arch/<isa>/proto/ui/screens/
        │      scr_home.inc, scr_messages.inc, scr_nodes.inc, scr_radio.inc,
        │      scr_gps.inc, scr_ota.inc, scr_advert.inc, scr_repeater.inc, scr_ble_pin.inc
        ├─ helper formatting / glyphs                 (arch/<isa>/proto/ui/ui_{format,canvas}.inc)
        └─ hardware blit / display off:
             ARM:    _comp_refresh_ui / _rptr_refresh_ui -> hal_display_blit_1bit / hal_display_off
                     (arch/arm/hal/twim_display.S)
             Xtensa: app_blit_ui / app_off_ui (app_common.S) -> hal_display_blit_1bit / hal_display_off
                     (arch/xtensa/hal/i2c_display.S)
```

**Fast checks for button/display bugs**:
- Active-LOW inversion (`down = gpio ^ 1`) and pull-up enabled in `board_init` (`hal_gpio_cfg_in` mode `3` on nRF52840, `hal_gpio_set_input(pin, 1)` on ESP32-S3).
- Check `UI_OFF_MODE`, `UI_OFF_LIT_UNTIL`, `UI_OFF_WAKING`, `UI_OFF_MANUAL_OFF` (`python tools/symbol_index.py --const UI_OFF_`).
- Check exact callers: `python tools/symbol_index.py --refs app_poll_button` (and `--refs mc_ui_btn_event`).

---

### Flow 2: Radio RX / TX → Mesh Router → Companion / Repeater

```
Radio Driver Init & Poll:
  ARM & Xtensa: sx1262_init / sx1262_set_rx / sx1262_poll_rx / sx1262_tx / sx1262_cad
                (arch/{arm,xtensa}/radio/sx1262.S)
  RV32:         lr2021_init / lr2021_set_rx / lr2021_poll_rx / lr2021_tx / lr2021_cad
                (arch/rv32/radio/lr2021.S)
  └─▶ SPI + FEM / VEXT HAL:
        ARM:    hal_spi_xfer / hal_radio_fem_mode     (arch/arm/hal/gpio_spim.S)
        RV32:   hal_spi_xfer / hal_radio_irq          (arch/rv32/hal/gpio_spi2.S)
        Xtensa: hal_spi_xfer / hal_radio_fem_mode     (arch/xtensa/hal/gpio_spi2.S)
  └─▶ Packet Decode, Dedup, Routing & Airtime Math:
        mc_pkt_* (core/packet.S), mc_mesh_* (core/mesh.S), mc_radio_* (core/radio_math.S)
        mc_advert_* (core/advert.S), mc_region_* / mc_room_* (proto/region_room.S)
        mc_ack_table_* / mc_flood_guard_* / mc_duty_* (src/proto/mcep_ext.c)
  └─▶ Role Consumers:
        Companion: mc_companion_rx_packet             (arch/<isa>/core/companion/comp_rx.inc)
        Repeater:  mc_repeater_rx_admin_pkt           (arch/<isa>/core/repeater_admin.S)
                   + flood/direct forward in app_repeater.S
```

---

### Flow 3: Host Serial (USB / UART) & BLE → Frame Dispatch

```
Serial Transport:
  ARM:    hal_serial_init / hal_serial_read_byte / hal_serial_write (arch/arm/hal/uart_usb.S)
  RV32:   hal_serial_init / hal_serial_read_byte / hal_serial_write (arch/rv32/hal/usb_jtag.S)
  Xtensa: hal_serial_init / hal_serial_read_byte / hal_serial_write (arch/xtensa/hal/uart_usb_jtag.S)

Native BLE Transport (nRF52840 ARM SoftDevice S140):
  sd_ble_start (arch/arm/hal/sd/sd_ble_init.inc)
  sd_ble_poll / sd_ble_recv_frame / sd_ble_send_frame (arch/arm/hal/sd/sd_ble_poll.inc)
  SVC wrappers & SoC flash hooks (arch/arm/hal/sd/sd_soc.inc)

BLE Protocol Stack (all 3 ISAs, QEMU-tested + tunnel):
  mc_ble_handle_att (ble/att.S) <-> mc_ble_handle_smp (ble/smp.S)
  <-> ble_crypto.S + p256.S

Frame Dispatch (in app_companion.S / app_repeater.S):
  ARM:    _comp_dispatch_frame / _rptr_dispatch_frame
  RV32 & Xtensa: inline frame router in app_main
    ├─ OTA frames  -> mc_ota_handle_req            (ota/ota/ota_req.inc)
    ├─ BLE tunnel  -> mc_ble_handle_att            (ble/att.S)
    ├─ Companion   -> mc_companion_handle_frame    (core/companion/comp_frame.inc)
    └─ Repeater    -> mc_repeater_cli              (core/repeater_cli.S)
```

---

### Flow 4: Companion Protocol State & Persistence

```
core/companion.S  (thin wrapper including 5 .inc files)
  ├─ companion/comp_state.inc     globals, contacts/channels/msgq tables, init
  ├─ companion/comp_frame.inc     binary host command switch (CMD_* -> RESP_*)
  ├─ companion/comp_rx.inc        radio RX -> decrypt/verify -> push to msg queue / UI
  ├─ companion/comp_storage.inc   MCRS flash loader & dirty-flag save helpers
  └─ companion/comp_ota_check.inc Companion OTA check (FW_QUERY 0x1C) & UI prompt glue
```

---

### Flow 5: Repeater CLI, Storage & Remote Admin

```
Local Serial / Remote Encrypted Admin:
  mc_repeater_rx_admin_pkt (core/repeater_admin.S) -> decrypt & auth -> mc_repeater_cli
  app_repeater.S serial line buffer                ------------------> mc_repeater_cli
  mc_repeater_cli (core/repeater_cli.S)            <-> core/repeater_storage.S
```

---

### Flow 6: OTA Check, Prompt, Transfer, Inflate & In-Place Swap

```
Trigger:
  Companion UI / host -> mc_companion_ota_check_trigger (core/companion/comp_ota_check.inc)
  Remote / Host req   -> mc_ota_handle_req              (ota/ota/ota_req.inc)
Core OTA Engine:
  ota/ota.S -> ota/{ota_state,ota_helpers,ota_req,ota_fwstate}.inc
  Manifest & Ed25519 signature policy: ota/release.S
  DEFLATE decompression:               ota/inflate.S
  In-place flash page relocation plan: ota/inplace.S
Hardware Flash VTable & Activation:
  arch/<isa>/app/app_common.S (g_app_ota_vt, g_app_flash_ops, _app_ota_activate, _sram_nvmc_apply_app)
  nRF52840 standalone installers: boards/{promicro,t-echo}/installer.S
```

---

### Flow 7: Flash Storage, Identity & Crash Logs

```
Safe Dual-Slot / Log / LittleFS / Crash Records:
  proto/storage_fs.S:
    mc_storage_load_pair_safe / mc_storage_save_pair_safe
    mc_log_read_latest / mc_log_append_safe
    mc_lfs_read_upstream_key
    mc_crash_record / mc_crash_format
Hardware Flash + TRNG HAL:
  ARM:           arch/arm/hal/nvmc_rng.S (+ SoftDevice flash proxy in sd/sd_soc.inc)
  RV32 & Xtensa: arch/{rv32,xtensa}/hal/rng_flash.S
```

---

### Flow 8: TimeSync, GPS NMEA & Telemetry Sensors

```
Signed Network TimeSync: proto/timesync.S (mc_timesync_*)
GPS NMEA Parser:         proto/gps_nmea.S (mc_nmea_*)
CayenneLPP Telemetry:    proto/lpp_sensors.S (mc_lpp_*)
Serial/Net Bridge:       proto/bridge_net.S (mc_bridge_*)
```

---

## 3. Fast Triage Recipes (Run Before Reading `.S` Files)

| Symptom | Run These Commands First |
|---|---|
| Button / display / sleep issue on `<board>` | `python tools/symbol_index.py --board <board>` then `--refs app_poll_button` |
| Edit a specific UI screen (Home/Msg/GPS/OTA/…) | Open `src/proto/ui_canvas.c` / `src/proto/ui_engine.c` (per-screen layouts) directly |
| Trace where inside `app_main` a feature runs | `python tools/symbol_index.py --outline app_main --arch <isa> --file companion` |
| Find all callers of any `mc_*` / `hal_*` function | `python tools/symbol_index.py --refs <symbol>` |
| Check struct offsets or magic constants | `python tools/symbol_index.py --const <pattern>` |
| Inspect a specific companion command (`0x..`) | `python tools/symbol_index.py --outline mc_companion_handle_frame --arch <isa>` |
| Verify fix quickly before full matrix | `python tools/verify_all.py --only-qemu --suite <suite>` or `--only-build --board <board>` |

### Last CPU fault (wired serial only)
After a supported CPU fault the app attempts a soft reset and prints the **last retained**
record at startup. If USB was not listening, send `$OMMESH,FAULT` plus a newline on the
physical serial port to read it; `$OMMESH,CLEARFAULT` explicitly clears it. These are not
remote radio commands. A new fault replaces the old record. Retention is best effort in
ordinary RAM, not persistent logging; power loss or a bootloader can invalidate it. ARM
PC/LR are zero if a stacked frame is unavailable. Xtensa double exceptions are not covered.

Maintainer checks: `sh tools/test_fault_marker.sh` exercises valid synthetic records; after a
normal release build, run `python3 tools/check_fault_images.py dist/*-companion.elf dist/*-repeater.elf`
to check the actual vectors, boot reporter and memory placement (without simulating faults).
