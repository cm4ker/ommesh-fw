# MeshCore Freestanding C + Assembly — Phase 2 Subsystem Specification

> **Historical note (2026-12):** this document describes the original Phase-2 pure-assembly plan.
> The current tree is a hybrid **freestanding C + hand-written asm** firmware: shared logic lives in
> `src/**.c`, and asm remains only in `arch/*/{crypto,ble,hal}` (+ `include/*.inc`, `boards/*.S`).
> Paths such as `arch/<isa>/{core,proto,ota,net}/*.S` no longer exist — see `AGENTS.md` / `README.md`.

This document specifies all Phase 2 subsystems implemented in freestanding C under `src/`
(with hand-written asm crypto/HAL/radio) across **ARM Cortex-M4F (Thumb-2)**,
**RISC-V RV32IMAC**, and **Xtensa LX7 / LX6**
(strictly obeying the Xtensa `dc232b` + ESP32-S3 compatibility rule: ZERO `muluh`/`mulsh`/`quou`/`remu`).

---

## 1. OTA, Streaming DEFLATE/zlib, Signed Releases & In-Place Installers (`src/ota/`)

### 1.1 `inflate` (DEFLATE/zlib & bsdiff40)
- **`mc_adler32(u32 state, const u8 *buf, u32 len) -> u32`**
  - RFC 1950 Adler-32 (`mod 65521`), initial state `1`.
- **`mc_crc32(u32 state, const u8 *buf, u32 len) -> u32`**
  - IEEE 802.3 CRC-32 (polynomial `0xEDB88320`, used by `OTA_FLAG_CRC32` chunk verification).
- **`mc_inflate_raw(const u8 *in, u32 in_len, u8 *out, u32 out_cap) -> i32 out_len_or_neg`**
  - Full RFC 1951 DEFLATE: BTYPE=00 stored, BTYPE=01 fixed Huffman, BTYPE=10 dynamic Huffman
    (handles empty and 1-symbol distance trees emitted by `zopfli`).
- **`mc_zlib_decompress(const u8 *in, u32 in_len, u8 *out, u32 out_cap) -> i32 out_len_or_neg`**
  - RFC 1950 header check (`CMF`/`FLG`, `(CMF*256+FLG)%31 == 0`, CM=8, FDICT=0), `mc_inflate_raw`,
    and trailing big-endian Adler-32 verification.
- **`mc_bsdiff_apply(const u8 *old, u32 old_len, const u8 *patch, u32 patch_len, u8 *new_out, u32 new_cap) -> i32 new_len_or_neg`**
  - Applies `bsdiff` patch (`BSDIFF40` or raw control/diff/extra triples with signed `offtin` 64-bit sign-magnitude offset).

### 1.2 `release` (Signed MCFW Manifests)
- **`mc_release_parse_manifest(const u8 *buf, u32 len, ReleaseManifest *out) -> u32 (1=ok, 0=err)`**
  - Parses `"MCFW"[format=1][board][role][flags][counter u32][image_len u32][image_sha256 32][issued u32][ver_len u8][ver]`.
- **`mc_release_verify_envelope(const u8 *env, u32 env_len, const ReleasePolicy *pol, ReleaseManifest *out_m) -> u32 ota_err`**
  - Verifies `n` `(pub32, sig64)` entries via `mc_ed25519_verify` over `"MCFW-SIG" || manifest_bytes`, checks SHA-256 fingerprint against pinned `roots` (and optional `owners`), verifies board/role match (`OTA_ERR_WRONG_TARGET`) and `counter >= min_counter` (`OTA_ERR_DOWNGRADE`).

### 1.3 `inplace` (MCIP Page-by-Page Flash Planner)
- **`mc_inplace_parse_header(const u8 *page, u32 len, InplaceHeader *out) -> u32 (1=ok, 0=err)`**
  - Validates `"MCIP"`, version=1, `shift` multiple of 4096 (>=4096), `pages == ceil(new_len/4096)`, `1..=MAX_PAGES`.
- **`mc_inplace_lowest(const InplaceHeader *h, u32 p) -> u32`**
  - `if p == 0 -> 0xFFFFFFFF else saturating_sub((p+1)*4096, shift)`.
- **`mc_inplace_make_page(const InplaceHeader *h, u32 p, const u8 *rec, u32 rec_len, old_read_cb cb, void *ctx, u8 *out4096) -> u32 (1=ok, 0=err)`**
  - Executes `COPY` (checks `from >= lowest(p)` & bounds, reads old, adds varint sparse diff bytes) and `LITERAL` ops.
- **`mc_inplace_build_plan(const u8 *old, u32 old_len, const u8 *new_img, u32 new_len, u32 shift, u8 *plan_buf, u32 plan_cap) -> i32 plan_len_or_neg`**
  - Produces valid `MCIP` v1 page-by-page plan (respecting `lowest(p)` so page 0 is pure literals and every page only references safe old offsets) with SHA-256 of `new_img`.
- **`mc_inplace_reverse_plan(const u8 *old, u32 old_len, const u8 *new_img, u32 new_len, u32 shift, u8 *rev_buf, u32 rev_cap) -> i32 rev_len_or_neg`**
  - Builds the reverse rollback plan (`new_img -> old`).
- **`mc_inplace_install_step(u8 *flash_sim, u32 flash_size, u32 app_off, u32 plan_off, u32 req_off) -> u32 (1=ok, 0=err)`**
  - Power-fail-resumable installer algorithm: verifies `MCRS-IP1` request page (value + bitwise complement), shifts old pages up by `shift`, writes new pages `1..N-1`, writes page `0` last, logs each completed step in `req_off + 32`.

### 1.4 `ota` (OTA Session, Trial Boot FSM, Pull & Installers)
- **`mc_ota_init(OtaSession *s, const OtaTargetVtable *vt, void *ctx)`**
- **`mc_ota_handle_req(OtaSession *s, u8 req_type, const u8 *in, u32 in_len, u8 *out, u32 out_cap) -> u32 out_len`**
  - Handles `REQ_TYPE_OTA_MANIFEST (0xF6)`, `BEGIN (0xF0)` (raw, zlib, delta, CRC-32), `DATA (0xF1)` (out-of-order chunk bitmap + optional CRC-32), `STATUS (0xF2)` (missing list up to 60), `COMMIT (0xF3)` (verifies completeness, decompresses/applies delta, verifies SHA-256 + ESP `0xE9`/chip_id OR `MCRS-NRF` trailer, checks `allow_no_rollback`, keeps session ownership until COMMIT completes), `ABORT (0xF4)`, `INFO (0xF5)`.
- **`mc_fwstate_boot_trial(FwState *st) -> u32 action`** (0=normal, 1=trial_ok, 2=rollback_triggered after 3 unconfirmed boots)
- **`mc_fwstate_confirm(FwState *st)`**
- **`mc_fwpull_next_backoff_ms(u32 retry_idx, u32 rtt_ms) -> u32 ms`** (adaptive RTT + backoff `8s->12s->18s->27s->40s->60s`, pause/resume support)
- **`.mcrs` ELF metadata section** exported in every firmware image.
- **ARM Standalone Pure-ASM Installers**:
  - `boards/promicro/installer.S` + `boards/promicro/installer.ld` (origin `0xEA000`, length `12K`, NVMC flash erase/write + `MCRS-IP1` resume + legacy swap rollback)
  - `boards/t-echo/installer.S` + `boards/t-echo/installer.ld` (origin `0xED000`, length `12K`, QSPI-to-internal flash swap + rollback)

---

## 2. BLE LESC Host Stack (`arch/<isa>/ble/p256.S` + `src/ble/`)

### 2.1 `p256.S` (Pure ASM NIST P-256)
- **`mc_p256_pubkey(const u8 *priv32_be, u8 *pub64_be) -> u32 (1=ok, 0=err)`**
  - Constant-time scalar multiplication `[d]G` on NIST P-256 (secp256r1), returns `(X||Y)` big-endian.
- **`mc_p256_ecdh(const u8 *priv32_be, const u8 *peer_pub64_be, u8 *dhkey32_be) -> u32 (1=ok, 0=err)`**
  - Validates `peer_pub64` is on curve `y^2 = x^3 - 3x + b (mod p)` and not infinity, computes shared `X` coordinate.

### 2.2 `ble_crypto` (`src/ble/ble_crypto.c`)
Reuses `mc_aes128_expand_key` + `mc_aes128_encrypt_block` (single shared AES S-box across LoRa, BLE, and Wi-Fi):
- **`mc_ble_cmac(const u8 *key16, const u8 *msg, u32 msg_len, u8 *mac16)`** (RFC 4493 AES-CMAC)
- **`mc_ble_f4(const u8 *u32, const u8 *v32, const u8 *x16, u8 z, u8 *out16)`**
- **`mc_ble_f5(const u8 *w32, const u8 *n1_16, const u8 *n2_16, const u8 *a1_7, const u8 *a2_7, u8 *mackey16, u8 *ltk16)`**
- **`mc_ble_f6(const u8 *w16, const u8 *n1_16, const u8 *n2_16, const u8 *r16, const u8 *iocap3, const u8 *a1_7, const u8 *a2_7, u8 *out16)`**
- **`mc_ble_g2(const u8 *u32, const u8 *v32, const u8 *x16, const u8 *y16) -> u32`** (mod 1,000,000)
- **`mc_ble_ah(const u8 *irk16, const u8 *prand3, u8 *hash3)`** (RPA resolution)

### 2.3 `att` / `smp` (`src/ble/att.c`, `src/ble/smp.c`)
- **`mc_ble_init(BleHost *h, const u8 *addr6, u32 passkey)`**
- **`mc_ble_handle_att(BleHost *h, const u8 *req, u32 req_len, u8 *rsp, u32 rsp_cap) -> u32 rsp_len`**
  - Nordic UART Service (`6E400001-B5A3-F393-E0A9-E50E24DCCA9E`, RX `...0002`, TX `...0003` + CCCD): handles `EXCHANGE_MTU`, `READ_BY_GROUP_TYPE`, `READ_BY_TYPE`, `FIND_INFO`, `READ`, `WRITE_REQ`/`WRITE_CMD` (dispatches RX bytes & CCCD notify enable).
- **`mc_ble_handle_smp(BleHost *h, u32 now_ms, const u8 *req, u32 req_len, u8 *rsp, u32 rsp_cap) -> u32 rsp_len`**
  - LESC Passkey Pairing state machine (`PAIRING_REQ -> PAIRING_RSP`, `PUBLIC_KEY` P-256 exchange, 20-round `CONFIRM`/`RANDOM` via `f4`, `DHKEY_CHECK` via `f5`/`f6`), 4-slot bond table + IRK RPA lookup (`mc_ble_match_rpa`), exponential lockout after 3 failed pairings (`60s -> 120s -> ... -> 3600s`).

---

## 3. Extended Protocol (MCEP v4), Storage, Sensors, GPS & UI (`src/proto/`)

### 3.1 `mcep_ext` (MCEP v4 Protocol Extensions)
- **`mc_mcrs_handle_cmd(NodeState *n, const u8 *in, u32 in_len, u8 *out, u32 out_cap) -> u32 out_len`**
  - Handles `0x70 0x00` (`SUB_INFO` — returns MCEP version, board ID, role, release counter, versioned feature list, firmware version string),
  - `0x70 0x01` (`SUB_SEND_PEER_DATA` — validates <= 150 B, builds `TXT_TYPE_PEER_DATA = 0x38` encrypted datagram),
  - `0x70 0x02` (`SUB_SYNC_PEER_DATA` — pops only tagged peer-data frames from offline queue, keeping `CMD_SYNC_NEXT_MESSAGE` compatible),
  - `0x70 0x04` (`SUB_ACL_PAGE` — paginated `[total, returned, (6B pub prefix + 1B perm) x returned]`).
- **`mc_ack_table_add/match`** — 32-slot expected ACK table (8 primary + 24 overflow).
- **`mc_flood_guard_check`** — 32-entry `PEER_DATA` dedup + 20s `PATH+ACK` rate limit + ≤2-hop / 180s short-route protection.
- **`mc_pass_throttle_check(NodeState *n, u32 now_ms, u32 failed) -> u32 allowed`** — blocks brute force after 10 bad passwords within 10 minutes (monotonic clock).
- **`mc_dutycycle_allow_x1000(DutyState *d, u32 now_ms, u32 airtime_ms, u32 af_x1000) -> u32 wait_ms`** — shared Repeater + Room Server airtime budget supporting fixed-point `airtime_factor` `0..99000` (units of 0.001) (1% dutycycle preserved across reboot).

### 3.2 `region_room` (Regions, Room Server, Signed Time Sync, Bridge, Uplink)
- **`mc_region_transport_code(const u8 *name, u32 len) -> u16`** — `SHA-256(name)[0..2]` LE, plus `mc_region_filter_check`.
- **`mc_room_handle_post / mc_room_cli`** — built-in Room Server virtual node (separate key/ACL, ring buffer of posts, subscriber push+ACK, `room.post`).
- **`mc_timesync_verify_token(const u8 *tok85, const u8 *server_pub32, const u8 *expected_nonce8_or_null, u64 *out_unix_ms) -> u32 (1=ok, 0=err)`** — verifies Ed25519 signature over `"meshcore-time/1" || ver(1) || unix_ms(8 LE) || nonce(8)`, checks `key_id == SHA-256(pub)[0..4]`, enforces monotonic forward-only for beacons and `RTT <= 30000 ms` for nonce requests.
- **`mc_bridge_wrap / mc_bridge_unwrap`** — ESP-NOW bridge frame codec with `LVSITANOS` secret + anti-loop dedup.
- **`mc_mqtt_encode_connect / mc_mqtt_encode_publish / mc_ws_frame_encode / mc_jwt_build_ed25519`** — MQTT 3.1.1, WebSocket RFC 6455 masked frames, base64url + Ed25519 JWT.

### 3.3 `storage_fs` (Power-Fail-Safe Storage, Upstream LittleFS, Crash Log, Noise Floor)
- **`mc_log_append_safe`** — writes header+body FIRST, commits `LOG_MAGIC` LAST, respects `nWRITE <= 2`, refuses to wipe on read error.
- **`mc_storage_save_pair_safe`** — never erases active slot on peer-sector read error; `lend`/`take_back` zeroes rescue magic instead of erasing live sector.
- **`mc_lfs_read_upstream_key`** — read-only LittleFS v1 block/CTZ scanner for migrating `_main.id` from `0xED000..0xF4000`.
- **`mc_crash_record / mc_crash_format`** — persists and formats `last reset: E01..E08`.
- **`mc_noise_floor_poll`** — bounded 64-sample/128-attempt idle-RSSI noise floor tracker.

### 3.4 `lpp_sensors`, `gps_nmea`, `ui_engine` (CayenneLPP, I2C Sensors, Coherent GPS NMEA, Role-Split Russian UI)
- **`mc_lpp_add_temp / hum / baro / volt / curr / power / gps`** — exact CayenneLPP big-endian wire encoding.
- **`mc_sensor_decode_ina219`** (`0x399F` 12-bit config, read current first), **`mc_sensor_decode_ina226`** (unsigned `u16` power >= 20W + `DIE_ID=0x2261`, triggered mode), **`mc_sensor_decode_bme280`**, **`mc_sensor_decode_sht3x_4x`**, **`mc_sensor_decode_ds3231`** (BCD UTC), **`mc_sensor_eval_descriptor`** (`sensor add` linear `ax+b`).
- **`mc_gps_parse_nmea(GpsState *g, const u8 *line, u32 len, u32 now_ms) -> u32 updated`** — verifies `*XX` NMEA XOR checksum; parses `$GNRMC`/`$GPRMC` and `$GNGGA`/`$GPGGA`; UTC epoch updated ONLY from valid complete `RMC` with independent freshness timestamp (never stitches `GGA` time with yesterday's date).
- **`mc_ui_btn_event`** (short=next, double=prev, hold=action) + **`mc_ui_render_surface`** (screen mode `auto|manual|off`, 1-bit & RGB565 framebuffers + ASCII/Cyrillic glyphs + role-split repeater/companion pages).

### 3.5 Protocol & Hardware Robustness Rules
1. **`advert`**: Reject `ADVERT` packets whose `app_data` length exceeds `MC_MAX_ADVERT_DATA_SIZE` (32 bytes) to prevent flood-dedup bypass.
2. **`mesh`**: Validate `TRACE` `path_len < 63` (prevent 6-bit counter overflow) and stop forwarding `FLOOD` at 63 hops.
3. **`companion`**: Reject truncated `CMD_SET_DEFAULT_FLOOD_SCOPE` (2..47 bytes) with `RESP_CODE_ERR`; drop frames > `COMP_MAX_FRAME_SIZE` (176).
4. **`repeater_cli`**: Allow empty `set guest.password` and `set owner.info` without trailing space; support `seen.size` 160..512 and `flood.ttl`.
5. **`radio_math` (`dyncr`)**: `mc_radio_dynamic_cr(const RadioParams *cfg, i8 snr_x4) -> u8` (`DYN_CR_STRONG_MARGIN_DB=15`, `DYN_CR_WEAK_MARGIN_DB=7`).
6. **`sx1262` / `lr2021`**: Explicit SPI completion before NSS deassert; LR2021 CAD timeout from `3 * symbol_ms + 20` and clear ONLY when `IRQ_CAD_DONE && !IRQ_CAD_DETECTED`.
7. **HAL hardware fixes**:
   - **ARM (`arch/arm/hal/`)**: nRF52840 Errata 87 FPU sleep fix (`FPSCR` + NVIC FPU IRQ pending clear before `WFE`); SSD1306 clear GDDRAM while display OFF (`0xAE`) before `0xAF`.
   - **Xtensa (`arch/xtensa/hal/i2c_display.S`)**: SSD1306 clear GDDRAM while display OFF (`0xAE`) before `0xAF`.
