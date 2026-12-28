# AGENTS.md — ommesh-fw Bare-Metal C + Assembly Guide

This repository (`meshcore_asm` / `ommesh-fw`) is a **bare-metal hybrid Freestanding C + Hand-Written Assembly** implementation of MeshCore (v1.19+ & MCEP v4 wire & CLI parity) across **3 CPU ISAs** (`arm`, `rv32`, `xtensa`) and **10 hardware boards**, with **zero SDKs, zero libc/heap, and zero Espressif binary blobs**.

---

## 1. Fast Navigation (Start Here!)

**Rule: Never scan multi-thousand-line `.S`/`.inc`/`.c` files from line 1.** Always narrow to the exact 80–150 line window in 1–2 tool calls first:

1. **End-to-end subsystem flows & 10-board pinout matrix**: read `docs/FLOWS.md` (~200 lines) to locate the exact pipeline (button/UI/display, radio, BLE/serial, companion, repeater, OTA, flash, GPS/TimeSync).
2. **Instant cross-ISA lookup (`tools/symbol_index.py`)**:
   ```powershell
   python tools/symbol_index.py <symbol_or_regex>                 # exact file:Lstart-Lend across src/ and arch/
   python tools/symbol_index.py --refs <symbol_or_regex>          # all callers/address refs + enclosing function
   python tools/symbol_index.py --outline <func> --arch arm       # section notes, .L labels & calls inside huge functions
   python tools/symbol_index.py --board all                       # 10-board summary (ISA, MCU, BTN, display, board.S)
   python tools/symbol_index.py --board t114                      # full board_config/g_board_cfg + board_init calls
   python tools/symbol_index.py --const <pattern>                 # search .equ/.set/#define across include/ and src/
   python tools/symbol_index.py --file repeater_cli               # list all globals in matching file(s)
   python tools/symbol_index.py --largest 20                      # largest functions to watch/decompose
   python tools/symbol_index.py --write-doc                       # regenerate docs/SYMBOL_MAP.md after moving/adding symbols
   ```
3. **Static references**: `docs/CLI_COMMANDS.md` (authoritative CLI catalog), `docs/SYMBOL_MAP.md` (cross-ISA symbol map), `docs/OTA_MIGRATION_PLAN.md`, `docs/ABI_SPEC.md`, and `docs/PHASE2_MESHCORE_RS_SPEC.md`.

---

## 2. Repository Layout & Modular Structure

Shared portable subsystems live in freestanding C under `src/` (compiled with `-ffreestanding -nostdlib -fno-builtin -Oz/-Os`), while cryptography, MCU startup, bare-metal peripheral HAL, and zero-blob 2.4 GHz radio controllers remain pure hand-written assembly under `arch/{arm,rv32,xtensa}/` (auto-discovered by `tools/toolchain.py` and `tools/verify_all.py`):

| Directory | Language | Contents |
|---|---|---|
| `src/runtime/` | Freestanding C | `mem.c`, `str.c`, `math64.c` (replaces libc/libgcc helpers) |
| `src/core/` | Freestanding C | `packet.c`, `advert.c`, `radio_math.c`, `mesh.c`, `powersave.c`, `repeater_{cli,admin,storage}.c`, `cli_{common,ext,net_ota,regions}.c`, `v119_cli.c`, `companion.c`, `comp_{state,rx,storage,ota_check}.c`, `gps_periodic.c`, `telem_push.c` |
| `src/ble/` | Freestanding C | `ble_crypto.c`, `att.c`, `smp.c` (sits atop pure-ASM `p256.S` & `aes128.S`) |
| `src/net/` | Freestanding C | `wifi_mac.c`, `wpa2_crypto.c`, `net_ip.c`, `net_tcp.c`, `wifi_apps.c`, `wifi_runtime.c`, `mqtt_uplink.c` |
| `src/ota/` | Freestanding C | `inflate.c`, `release.c`, `inplace.c`, `ota.c`, `fwshare.c` |
| `src/proto/` | Freestanding C | `mcep_ext.c`, `region_room.c`, `timesync.c`, `timeserve.c`, `bridge_net.c`, `storage_fs.c`, `lpp_sensors.c`, `gps_nmea.c`, `ui_{engine,canvas,resources}.c` |
| `src/radio/`, `src/hal/` | Freestanding C | `sx1262.c` (ARM/Xtensa), `lr2021.c` (RV32), `i2c_sensors.c` (9-chip I2C sensor driver) |
| `src/app/` | Freestanding C | `app_common.c` (shared FlashOps/OTA/display runtime + inline SRAM NVMC updater), `app_companion.c`, `app_repeater.c` |
| `src/include/` | Freestanding C | Shared C headers (`mc_types.h`, `mc_consts.h`, `mc_core.h`, `mc_comp.h`, `mc_ble.h`, `mc_net.h`, `mc_ota.h`, `mc_radio.h`, `mc_ui.h`) |
| `arch/*/crypto/` | Pure ASM | `sha256.S`, `sha512.S`, `aes128.S`, `ed25519.S` |
| `arch/*/ble/` | Pure ASM | `p256.S` (constant-time NIST P-256) |
| `arch/*/hal/` | Pure ASM | MCU startup, clocks/RTC/WDT, GPIO/SPI/I2C/displays, USB/UART, flash/QSPI/RNG, `softdevice_svc.S` (ARM), `wifi_c6.S` & `ble_c6.S` (RV32), `wifi_s3.S` & `ble_s3.S` (Xtensa) |
| `arch/xtensa/core/` | Pure ASM | `xt_div.S` (software division without unsupported Xtensa opcodes) |
| `include/` | Pure ASM | Shared constants (`meshcore_consts.inc`, `ble_consts.inc`, `ota_consts.inc`, `proto_consts.inc`, `ui_consts.inc`) & `rodata/*.inc` |
| `boards/` | Pure ASM + LD | Per-board linker scripts, pinouts (`board.S`), and standalone Pure-ASM nRF52840 installers (`promicro`, `t-echo`) |
| `tests/` | Freestanding C + ASM | Unified QEMU test suites (`test_crypto.c`, `test_protocol.c`, `test_ota.c`, `test_ble.c`, `test_rs_ext.c`, `test_proto_parity.c`, `test_console_api.c`, `test_ui_ota.c`, `test_wifi.c`, `test_sensors.c`, `test_ble_drv.c`) + `crt0_<isa>.S` |

---

## 3. Fast Verification Workflow

Use targeted QEMU runs during iteration, then run the full matrix before committing:

```powershell
# Fast inner loop — single subsystem across all 3 ISAs (~13-20s in parallel):
python tools/verify_all.py --only-qemu --suite ble
python tools/verify_all.py --only-qemu --suite rs-ext,proto-parity,console-api
python tools/verify_all.py --only-qemu --arch arm --suite protocol

# Build & validate specific board(s) only:
python tools/verify_all.py --only-build --board promicro,xiao-c6,heltec-v4

# Full end-to-end verification (hygiene + 33 QEMU suites + 18 firmware images + 2 installers, cached in build/.objcache/):
python tools/verify_all.py

# Static analysis & stack-usage gate across multi-ISA/board profiles (Clang SA + GCC -fanalyzer + Clang-Tidy, cached in build/.objcache/sa/):
python tools/static_analyze.py --tools auto --max-stack 5120

# Interactive QEMU emulator (Companion TCP bridge / Repeater CLI / Tri-ISA virtual LoRa mesh):
python tools/emu.py --arch arm --role companion --tcp 5555
python tools/emu.py --arch xtensa --role repeater
python tools/emu.py --mesh-demo

# End-to-end meshnet/MCEP v4 & powersaving protocol conformance (emulator OR live USB boards):
python tools/proto_conformance.py --emu all
python tools/proto_conformance.py --emu-mesh
python tools/proto_conformance.py --port auto
```

Key flags on `tools/verify_all.py`:
- `--arch arm,rv32,xtensa` — restrict architectures
- `--suite crypto|protocol|ota|ble|rs-ext|proto-parity|console-api|ui-ota|wifi|sensors|ble-drv|ble-ll` (or `<arch>-<suite>`)
- `--board <name>` — restrict board firmware builds
- `--only-qemu` / `--only-build` / `--skip-purity` / `--no-cache`
- `-j N` — parallel worker count (default `min(6, cpu_count)`; use `-j 1` for sequential logs)

---

## 4. Non-Negotiable Rules & Invariants

1. **Firmware Hygiene (Zero SDKs / Zero Blobs / Zero Heap)**:
   - `arch/`, `boards/`, and `include/` must contain **ZERO** `.c`, `.cc`, `.cpp`, `.h`, `.rs`, `.a`, or `.lib` files.
   - `src/` must contain **only** freestanding `.c`/`.h` (zero `.cpp`, `.rs`, `.a`, `.lib`, zero `libc` calls, zero dynamic heap allocation). Enforced by `verify_all.py`.
2. **Tri-ISA Parity**:
   - All shared `src/` code must compile cleanly and pass identically across `arm`, `rv32`, and `xtensa`. Any changes in `arch/*/crypto`, `arch/*/ble/p256.S`, or HAL contracts must remain ABI-identical across all 3 ISAs.
3. **Xtensa `dc232b` + ESP32-S3 Compatibility**:
   - **NEVER** emit `muluh`, `mulsh`, `quou`, or `remu` in any Xtensa `.o` file (verified automatically by `verify_xtensa_disasm` in `verify_all.py`). Use `mull` on 16-bit limbs or shift-add helpers.
4. **Shared Constants Sync**:
   - Constants live in `include/*_consts.inc`. After modifying them, regenerate `src/include/mc_consts.h` and `tests/mc_consts.h`:
     ```powershell
     python tools/gen_c_consts.py
     ```
5. **Calling Conventions & Linker Hygiene**:
   - **ARM Thumb-2**: AAPCS (`r0-r3` args, `r4-r11,lr` callee-saved, 8-byte aligned `sp`); mark every ASM function `.thumb_func` and `.type <name>, %function`.
   - **RV32IMAC**: ILP32 (`a0-a7` args, `s0-s11,ra` callee-saved, 16-byte aligned `sp`); use `.globl` and `.type <name>, @function`.
   - **Xtensa LX7**: Windowed ABI (`entry sp, <frame>=16*k`, incoming args `a2..a7`, outgoing `a10..a15` before `call8`, return `a2` via `retw.n`).
   - Put ASM functions in individual `.section .text.<name>, "ax", ...` sections (and C uses `-ffunction-sections -fdata-sections`) so `--gc-sections` works cleanly.
6. **Keep Modules Small & Readable**:
   - Prefer splitting files before they exceed ~1,000–1,200 lines.
   - Add a short `/* Register map: r5=..., r6=... */` comment at the top of long (>150L) ASM functions/loops.
   - After adding, renaming, or splitting source files, run `python tools/symbol_index.py --write-doc`.
