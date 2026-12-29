# MeshCore Freestanding C + Assembly — Architecture & ABI Specification

> **Historical note (2026-12):** this document describes the original Phase-1 pure-assembly plan.
> The current tree is a hybrid **freestanding C + hand-written asm** firmware: shared logic lives in
> `src/**.c`, and asm remains only in `arch/*/{crypto,ble,hal}` (+ `include/*.inc`, `boards/*.S`).
> Paths such as `arch/<isa>/{core,proto,ota,net}/*.S` no longer exist — see `AGENTS.md` / `README.md`.

This repository (`ommesh-fw`) is a freestanding C + hand-written assembly firmware, wire-compatible
with the MeshCore LoRa mesh protocol, covering **all 12 hardware boards**
across **3 CPU architectures**:

| Architecture | Toolchain | QEMU User Runner (WSL2) | Boards |
|---|---|---|---|
| **ARM Cortex-M4F (Thumb-2)** | `clang --target=thumbv7em-none-eabihf -mcpu=cortex-m4 -mthumb` + `ld.lld` | `wsl -d Ubuntu -- qemu-arm-static` | `promicro`, `t-echo`, `t114`, `t096`, `mesh-pocket` (nRF52840 + SX1262) |
| **RISC-V RV32IMAC** | `clang --target=riscv32-unknown-none-elf -march=rv32imac -mabi=ilp32` + `ld.lld` | `wsl -d Ubuntu -- qemu-riscv32-static` | `xiao-c6` (ESP32-C6 + Semtech LR2021) |
| **Xtensa LX7 / LX6** | `xtensa-esp32s3-elf-gcc` / `xtensa-esp32-elf-gcc` + GNU `ld` | `wsl -d Ubuntu -- qemu-xtensa-static -cpu dc232b` | `heltec-v4`, `heltec-v4-r8`, `heltec-v3`, `heltec-paper`, `t3s3` (ESP32-S3), `m5stack-e22` (ESP32) |

> **IMPORTANT Xtensa Compatibility Rule:**
> `qemu-xtensa-static -cpu dc232b` supports full Windowed ABI (`entry`, `call8`, `retw.n`) and
> `mull` (32x32->32 low), but does **NOT** implement `muluh` / `mulsh` / `quou` / `remu`.
> All Xtensa assembly **MUST** avoid `muluh`/`mulsh`/`quou`/`remu` (use `mull` on 16-bit limbs or
> shift-add multiply/divide helpers) so that the **exact same `.o` files** run live in QEMU **and**
> natively on ESP32-S3 silicon.

---

## 1. Calling Conventions

All assembly functions across every architecture use the standard platform ABI:

- **ARM Thumb-2 (AAPCS):**
  - Args: `r0, r1, r2, r3` (5th+ on stack at `[sp, #0]`, `[sp, #4]`, ...)
  - Return: `r0` (or `r0:r1` for 64-bit)
  - Callee-saved: `r4-r11, lr` (keep `sp` 8-byte aligned at public calls)
  - Mark every function with `.thumb_func` and `.type <name>, %function`
- **RISC-V RV32IMAC (ILP32):**
  - Args: `a0..a7`
  - Return: `a0` (or `a0:a1`)
  - Callee-saved: `s0-s11, ra, sp` (keep `sp` 16-byte aligned)
- **Xtensa LX7 (Windowed ABI):**
  - Entry: `entry sp, <frame_bytes>` (frame >= 16, multiple of 16)
  - Incoming args in `a2..a7` (caller puts args in `a10..a15` before `call8`)
  - Return value in `a2`, return via `retw.n` (or `retw`)
  - Place literal pools before `.text` or use `.literal_position` / assembler auto-literals (`--text-section-literals` via `xtensa-esp32s3-elf-gcc -c`)

---

## 2. Canonical Public Function Signatures (Identical Names Across All 3 ISAs)

### 2.1 Cryptography (`arch/<isa>/crypto/`)

1. **`mc_sha256(const u8 *data, u32 len, u8 *out32)`**
   - Standard FIPS 180-4 SHA-256.
2. **`mc_sha256_init(u8 *ctx108)`**, **`mc_sha256_update(u8 *ctx108, const u8 *data, u32 len)`**, **`mc_sha256_final(u8 *ctx108, u8 *out32)`**
   - Streaming SHA-256 context (108 bytes: 8x u32 state + u64 bit_len + 64B block + u32 buf_len).
3. **`mc_hmac_sha256(const u8 *key, u32 key_len, const u8 *data, u32 data_len, u8 *out, u32 out_len)`**
   - RFC 2104 HMAC-SHA256 truncated to `out_len` (<= 32).
4. **`mc_aes128_expand_key(const u8 *key16, u8 *rk176)`**
   - FIPS-197 AES-128 key schedule (11 round keys = 176 bytes).
5. **`mc_aes128_encrypt_block(const u8 *rk176, u8 *block16)`**
   - In-place AES-128 single block encryption.
6. **`mc_aes128_decrypt_block(const u8 *rk176, u8 *block16)`**
   - In-place AES-128 single block decryption.
7. **`mc_encrypt_then_mac(const u8 *secret32, u8 *dest, const u8 *src, u32 src_len) -> u32 total_len`**
   - Exact match to `meshcore::crypto::encrypt_then_mac`: AES-128-ECB with `secret32[0..16]`, zero-padded to 16-byte blocks (0 bytes -> 0 bytes, 1..16 -> 16, etc.), written to `dest+2`, followed by 2-byte `HMAC-SHA256(secret32[0..32], ciphertext)` at `dest[0..2]`. Returns `2 + enc_len`.
8. **`mc_mac_then_decrypt(const u8 *secret32, u8 *dest, const u8 *src, u32 src_len) -> i32 dec_len`**
   - Exact match to `meshcore::crypto::mac_then_decrypt`: verifies `src_len > 2`, `(src_len - 2) % 16 == 0`, checks 2-byte HMAC-SHA256 in constant time; returns `-1` on failure, else decrypts into `dest` and returns `src_len - 2`.
9. **`mc_sha512(const u8 *data, u32 len, u8 *out64)`**
   - Standard FIPS 180-4 SHA-512 (plus streaming `mc_sha512_init/update/final`, 216-byte context: 8x u64 state + u64 len_lo/hi + 128B block + u32 buf_len + u32 pad).
10. **`mc_ed25519_from_seed(const u8 *seed32, u8 *prv64, u8 *pub32)`**
    - Exact match to `meshcore::identity::LocalIdentity::from_seed`: `SHA-512(seed32) -> prv64`, clamp `prv64[0] &= 248; prv64[31] &= 63; prv64[31] |= 64`, `pub32 = [prv64[0..32]] * B`.
11. **`mc_ed25519_derive_pub(const u8 *prv64, u8 *pub32)`**
    - Re-derives `pub32` from expanded `prv64` (`[clamp(prv64[0..32])] * B`). Clamping the scalar copy matches both pre-clamped and raw expanded keys.
12. **`mc_ed25519_sign(const u8 *prv64, const u8 *pub32, const u8 *msg, u32 msg_len, u8 *sig64)`**
    - Exact RFC 8032 / `orlp/ed25519` signing using expanded `prv64 = (scalar_a || prefix)`:
      - `r = SHA-512(prv64[32..64] || msg) mod L`
      - `R = [r] * B` (encoded to `sig64[0..32]`)
      - `k = SHA-512(R || pub32 || msg) mod L`
      - `S = (r + k * clamp(prv64[0..32])) mod L` (encoded to `sig64[32..64]`)
13. **`mc_ed25519_verify(const u8 *pub32, const u8 *msg, u32 msg_len, const u8 *sig64) -> u32 (1=ok, 0=fail)`**
    - Decompresses `pub32` as `A`, checks `S < L`, computes `k = SHA-512(R || pub32 || msg) mod L`, verifies `[S]B - [k]A == R` (compressed bytes equal `sig64[0..32]`).
14. **`mc_ed25519_key_exchange(const u8 *prv64, const u8 *other_pub32, u8 *shared32) -> u32 (1=ok, 0=fail)`**
    - Exact match to `meshcore::identity::key_exchange`: validates `other_pub32` is a valid Edwards point (decompresses on curve), converts `y -> u = (1 + y) / (1 - y) mod p`, runs X25519 Montgomery ladder with `clamp(prv64[0..32])`, rejects all-zero output (returns `0`), else writes `shared32` and returns `1`.

### 2.2 MeshCore Protocol Core (`arch/<isa>/core/`)

All struct offsets are defined in `include/meshcore_consts.inc`.

1. **`mc_packet_parse(const u8 *raw, u32 raw_len, Packet *pkt) -> u32 (1=ok, 0=err)`**
   - Validates `ver <= 0`, optional 4-byte LE transport codes for `ROUTE_TRANSPORT_FLOOD`/`DIRECT`, `path_len` hash size (1..3, rejects 4) and `path_byte_len <= 64`, remaining `payload_len <= 184`.
2. **`mc_packet_encode(const Packet *pkt, u8 *raw255) -> i32 len_or_neg1`**
   - Serializes `Packet` to wire format; returns total byte length or `-1` if > 255 bytes.
3. **`mc_packet_hash(const Packet *pkt, u8 *hash8)`**
   - `SHA-256([payload_type] || (if TRACE: [path_len, 0]) || payload)[0..8]`.
4. **`mc_seen_check_add(SeenTable *tbl, const u8 *hash8) -> u32 (1=already_seen, 0=new_added)`**
   - Ring buffer duplicate filter (128 entries x 8 bytes).
5. **`mc_advert_encode_data(u8 adv_type, i32 lat_udeg, i32 lon_udeg, u32 has_loc, const u8 *name, u32 name_len, u8 *out32) -> u32 len`**
   - Encodes `flags(1) [lat(4) lon(4)] [name]` (UTF-8 safe truncation to 32 bytes).
6. **`mc_advert_build_packet(const NodeState *node, Packet *pkt) -> u32 (1=ok, 0=err)`**
   - Builds signed `MC_PT_ADVERT` (`ROUTE_FLOOD`): payload = `pub_key(32) || rtc_sec(4 LE) || sig(64) || app_data(N)`, where `sig = Ed25519_sign(pub_key || rtc_sec || app_data)`.
7. **`mc_advert_verify_packet(const Packet *pkt) -> u32 (1=valid, 0=invalid)`**
   - Checks payload length >= 100 and verifies Ed25519 signature over `pub_key || timestamp || app_data`.
8. **`mc_radio_airtime_ms(const RadioParams *cfg, u32 pkt_len) -> u32 ms`**
   - Pure integer implementation matching `meshcore::radio::RadioParams::est_airtime_ms` (within +-1 ms).
9. **`mc_mesh_route_rx(NodeState *node, Packet *pkt) -> u32 action`**
   - Checks dedup (`mc_seen_check_add`), handles `ADVERT` neighbor update, `TRACE` (append SNR & forward), `DIRECT` (match first hop hash, strip hop, forward or deliver locally), `FLOOD` (if repeater enabled & hops < max_hops & not loop, append own hop hash & return `ROUTE_FORWARD_FLOOD`).
10. **`mc_repeater_cli(NodeState *node, const u8 *cmd, u32 cmd_len, u8 *resp, u32 resp_cap) -> u32 resp_len`**
    - Handles text CLI commands: `ver` (`ommesh-fw 1`), `get name`, `set name <name>`, `get radio`, `set tx <dbm>`, `get freq`, `clock`, `stats`, `neighbors`, `advert`, `get prv.key`, `reboot`.
11. **`mc_companion_handle_frame(NodeState *node, const u8 *in_frame, u32 in_len, u8 *out_frame, u32 out_cap) -> u32 out_len`**
    - Handles MeshCore v14 binary frames (`<` len_lo len_hi cmd... -> `>` len_lo len_hi resp...):
      `CMD_APP_START`, `CMD_DEVICE_QUERY`, `CMD_GET_DEVICE_TIME`, `CMD_SET_DEVICE_TIME`,
      `CMD_SET_ADVERT_NAME`, `CMD_SET_RADIO_PARAMS`, `CMD_SET_RADIO_TX_POWER`,
      `CMD_SEND_SELF_ADVERT`, `CMD_GET_CONTACTS`, `CMD_SYNC_NEXT_MESSAGE`,
      `CMD_GET_BATT_AND_STORAGE`, `CMD_EXPORT_PRIVATE_KEY`, `CMD_REBOOT`.

### 2.3 Radio Drivers (`arch/<isa>/radio/`)

Drivers call HAL callbacks so they run **both** on real hardware SPI **and** against an in-memory mock SPI bus in QEMU tests:
- `hal_spi_xfer(const u8 *tx, u8 *rx, u32 len)` (asserts CS low, clocks `len` bytes, deasserts CS high)
- `hal_radio_reset(u32 level)`
- `hal_radio_busy() -> u32` (0=ready, 1=busy)
- `hal_radio_fem_mode(u32 mode)` (0=off, 1=rx, 2=tx — no-op on non-FEM boards)
- `hal_delay_ms(u32 ms)`

Exported radio functions:
- **SX1262** (`sx1262.S`, ARM & Xtensa):
  - `sx1262_init(const RadioParams *cfg) -> u32 (0=ok, err)`
  - `sx1262_set_rx() -> u32`
  - `sx1262_tx(const u8 *buf, u32 len) -> u32`
  - `sx1262_poll_rx(u8 *buf, u32 max_len, i8 *out_snr, u8 *out_rssi) -> i32 len_or_0_or_neg`
  - `sx1262_cad() -> u32 (1=busy, 0=clear)`
- **LR2021** (`lr2021.S`, RV32):
  - `lr2021_init(const RadioParams *cfg) -> u32 (0=ok, err)`
  - `lr2021_set_rx() -> u32`
  - `lr2021_tx(const u8 *buf, u32 len) -> u32`
  - `lr2021_poll_rx(u8 *buf, u32 max_len, i8 *out_snr, u8 *out_rssi) -> i32`
  - `lr2021_cad() -> u32`

---

## 3. Target Boards Matrix (All 12 Supported Devices)

| # | Board | Arch / MCU | Radio | Console / Display | Roles | Flash Layout |
|---|---|---|---|---|---|---|
| 1 | `promicro` | ARM / nRF52840 | SX1262 | USB/UART + SSD1306 I2C OLED | `repeater`, `companion` | `0x26000` (UF2) |
| 2 | `t-echo` | ARM / nRF52840 | SX1262 | USB/UART + e-paper 200x200 | `repeater`, `companion` | `0x26000` (UF2) |
| 3 | `t114` | ARM / nRF52840 | SX1262 | USB/UART + ST7789 240x135 TFT | `repeater`, `companion` | `0x26000` (UF2) |
| 4 | `t096` | ARM / nRF52840 | SX1262 + KCT8103L FEM | USB/UART + ST7735 160x80 TFT | `companion` | `0x26000` (UF2) |
| 5 | `mesh-pocket` | ARM / nRF52840 | SX1262 | USB/UART + e-paper | `companion` | `0x26000` (UF2) |
| 6 | `xiao-c6` | RV32 / ESP32-C6 | Semtech LR2021 | USB-Serial/JTAG | `repeater`, `companion` | ESP32-C6 app |
| 7 | `heltec-v4` | Xtensa / ESP32-S3 | SX1262 + GC1109/KCT8103L FEM | USB-Serial/JTAG + SSD1306 OLED | `repeater`, `companion` | ESP32-S3 app |
| 8 | `heltec-v4-r8` | Xtensa / ESP32-S3R8 | SX1262 + KCT8103L FEM | USB-Serial/JTAG + SSD1306 OLED | `repeater`, `companion` | ESP32-S3 app |
| 9 | `heltec-v3` | Xtensa / ESP32-S3 | SX1262 | UART0 (CP2102) + SSD1306 OLED | `repeater`, `companion` | ESP32-S3 app |
| 10 | `heltec-paper` | Xtensa / ESP32-S3 | SX1262 | UART0 (CP2102) + SSD1682 e-paper | `repeater`, `companion` | ESP32-S3 app |
| 11 | `t3s3` | Xtensa / ESP32-S3 | SX1262 | USB-Serial/JTAG + SSD1306 OLED | `repeater`, `companion` | ESP32-S3 app |
| 12 | `m5stack-e22` | Xtensa / ESP32 | SX1262 + E22 FEM | UART0 + ILI9342C 320x240 TFT | `repeater`, `companion` | ESP32 app |

Board pinouts are defined in `boards/<board>/board.S`.
