"""Full End-to-End Verification Suite for the ommesh-fw freestanding C + assembly firmware
(meshcore-rs 0.9.0-dev.28 protocol parity).

Verifies:
1. Firmware purity: arch/, boards/, include/ hold only hand-written asm/ld/inc (0 .c/.cpp/.rs);
   shared logic lives in freestanding C under src/ (compiled -ffreestanding -nostdlib).
2. Live QEMU execution suites on ARM, RV32 and Xtensa:
   - Crypto engine (SHA-256, HMAC-SHA256, SHA-512, AES-128, Ed25519 orlp, X25519 ECDH)
   - Integrated protocol + REAL crypto + radio driver (SX1262 / LR2021)
   - OTA engine (DEFLATE/zlib + zopfli, bsdiff40, Ed25519 MCFW, MCIP in-place + resume + rollback,
     OTA 0xF0..0xF6, #25/#29/#40/#47)
   - BLE LESC host stack (constant-time P-256, CMAC/f4/f5/f6/g2/ah, ATT NUS, SMP 20-round passkey + lockout)
   - Extended meshcore-rs & bug-fix parity (MCRS v3, 32-ACK, flood.guard, regions, Room, signed TimeSync,
     Bridge, MQTT/WS/JWT, safe storage/LittleFS/crash, LPP/sensors, coherent GPS #48, Russian UI,
     plus #20/#22/#23/#27/#28/#31/#32/#34/#37/#42/#43/#46/#49/#50/#52/#53/#54/#55/#57/#58/#59/#61/#62)
   - Wi-Fi / TCP / HTTP / MQTT / ESP-NOW networking stack
   - Mock-I2C sensor driver suite (all 9 sensors, power-down, fault injection, CLI, MCRS calibration, air LPP)
   - Hardware BLE driver / transport suite (ARM S140 SoftDevice, RV32 C6 host bridge, Xtensa S3 HCI bridge)
   - ESP32-S3 BLE/Wi-Fi coexistence with simulated registers and IRQ timing
3. Full build & validation of all 18 firmware images across all 10 boards + 2 standalone nRF52840 installers:
   - 8 nRF52840 .uf2 images: UF2 headers, family 0xADA52840, base 0x26000, Cortex-M4 vector table,
     MCRS-NRF SHA-256 trailer, AND zero-CRC Nordic CRC-16 == 0x0000 (dev.23)!
   - 2 standalone pure-ASM nRF52840 installers: promicro @ 0xEA000 (< 12 KB), t-echo @ 0xED000 (< 12 KB)!
   - 10 ESP32-C6 / ESP32-S3 .bin images: `esptool image_info` valid checksum & SHA-256!
   - All Xtensa .o `.text`/`.iram0.text`: ZERO unsupported `muluh`/`mulsh`/`quou`/`remu` opcodes!
"""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import hashlib
import json
import os
import re
import struct
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import elf2uf2  # noqa: E402
import gen_c_consts  # noqa: E402
import toolchain  # noqa: E402


def _load_baseline():
    p = ROOT / "tools" / "baseline_asm_sizes.json"
    if not p.is_file():
        return None
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        return None


def check_source_purity():
    bad = []
    asm_files = []
    inc_files = []
    ld_files = []
    c_files = []
    h_files = []
    fw_lines = 0
    inc_lines = 0
    c_lines = 0
    h_lines = 0
    for base in (ROOT / "arch", ROOT / "boards", ROOT / "include"):
        for p in base.rglob("*"):
            if not p.is_file():
                continue
            if p.suffix.lower() in (".c", ".cc", ".cpp", ".h", ".rs", ".a", ".lib"):
                bad.append(p)
            elif p.suffix == ".S":
                asm_files.append(p)
                fw_lines += sum(1 for _ in p.open("r", encoding="utf-8", errors="ignore"))
            elif p.suffix == ".inc":
                inc_files.append(p)
                inc_lines += sum(1 for _ in p.open("r", encoding="utf-8", errors="ignore"))
            elif p.suffix == ".ld":
                ld_files.append(p)
    src_root = ROOT / "src"
    if src_root.exists():
        for p in src_root.rglob("*"):
            if not p.is_file():
                continue
            if p.suffix.lower() in (".cc", ".cpp", ".rs", ".a", ".lib", ".o"):
                bad.append(p)
            elif p.suffix == ".c":
                c_files.append(p)
                c_lines += sum(1 for _ in p.open("r", encoding="utf-8", errors="ignore"))
            elif p.suffix == ".h":
                h_files.append(p)
                h_lines += sum(1 for _ in p.open("r", encoding="utf-8", errors="ignore"))
    if bad:
        raise RuntimeError(f"Disallowed files found in firmware trees: {bad}")
    test_files = [p for p in (ROOT / "tests").rglob("*") if p.is_file() and p.suffix.lower() in (".c", ".h", ".S")]
    test_lines = sum(sum(1 for _ in p.open("r", encoding="utf-8", errors="ignore")) for p in test_files)
    total_fw = fw_lines + inc_lines + c_lines
    base = _load_baseline()
    delta_str = ""
    if base and base.get("purity"):
        b_tot = base["purity"]["asm_lines"] + base["purity"]["inc_lines"]
        diff = total_fw - b_tot
        delta_str = f" ({diff:+,} lines vs pure-ASM baseline)"
    print(
        f"[PASS] Firmware hygiene: {len(asm_files)} .S ({fw_lines:,}L) + {len(inc_files)} .inc ({inc_lines:,}L) "
        f"+ {len(c_files)} shared .c ({c_lines:,}L) + {len(h_files)} .h ({h_lines:,}L) + {len(ld_files)} .ld"
        f"{delta_str} | Zero SDK/blobs | Tests: {len(test_files)} files ({test_lines:,}L)"
    )
    return {
        "asm_files": len(asm_files),
        "asm_lines": fw_lines,
        "inc_files": len(inc_files),
        "inc_lines": inc_lines,
        "c_files": len(c_files),
        "c_lines": c_lines,
        "h_files": len(h_files),
        "h_lines": h_lines,
        "ld_files": len(ld_files),
        "test_files": len(test_files),
        "test_lines": test_lines,
    }


def _rel_arch_srcs(arch: str, sub: str):
    return [str(p.relative_to(ROOT).as_posix()) for p in toolchain.list_arch_sources(arch, sub)]


def _rel_mod(arch: str, sub: str, name: str) -> str:
    return str(toolchain.resolve_module_source(arch, sub, name).relative_to(ROOT).as_posix())


VALID_ARCHES = ("arm", "rv32", "xtensa")
BOARD_ALIASES = {
    "heltec-t114": "t114",
    "heltec-t096": "t096",
    "heltec-mesh-pocket": "mesh-pocket",
}


def _parse_filter_list(values):
    if not values:
        return None
    out = []
    for v in values:
        for item in v.split(","):
            item = item.strip()
            if item:
                out.append(item)
    return set(out) if out else None


def _resolve_arch_filter(arches):
    if not arches:
        return None
    unknown = sorted(a for a in arches if a not in VALID_ARCHES)
    if unknown:
        print(
            f"[ERROR] unknown --arch value(s): {', '.join(unknown)} "
            f"(valid: {', '.join(VALID_ARCHES)})",
            file=sys.stderr,
        )
        raise SystemExit(2)
    return arches


def _resolve_board_filter(board_filter):
    if not board_filter:
        return None
    resolved = set()
    unknown = []
    for b in sorted(board_filter):
        canon = BOARD_ALIASES.get(b, b)
        if canon not in toolchain.BOARDS:
            unknown.append(b)
        else:
            resolved.add(canon)
    if unknown:
        valid = ", ".join(sorted(toolchain.BOARDS.keys()))
        print(
            f"[ERROR] unknown --board value(s): {', '.join(unknown)} "
            f"(valid: {valid}; public aliases: {', '.join(sorted(BOARD_ALIASES.keys()))})",
            file=sys.stderr,
        )
        raise SystemExit(2)
    return resolved


def _count_qemu_pass_checks(stdout: str) -> int:
    """Count individual passing test cases, excluding suite/report summary lines."""
    count = 0
    for line in stdout.splitlines():
        s = line.strip()
        if not s or "PASS" not in s:
            continue
        if "===" in s or "ALL " in s or "SUMMARY" in s or "checks PASS" in s:
            continue
        if re.match(r"^(?:\[PASS\]|PASS\b|.*\bPASS$)", s):
            count += 1
    return count


def _run_one_qemu_suite(name: str, arch: str, srcs):
    t0 = time.monotonic()
    out_elf = ROOT / "build" / "verify_all" / name / f"{name}.elf"
    try:
        defines = ["MC_HAS_WIFI=0", "MC_HAS_SW_BLE=0"] if name in ("arm-flashops-error", "arm-comp-clock") else None
        toolchain.build_qemu_elf(arch, srcs, out_elf, defines=defines)
    except SystemExit as exc:
        dt = time.monotonic() - t0
        raise RuntimeError(f"=== FAILED BUILD {name} (rc={exc.code}, {dt:.1f}s) ===") from exc
    res = toolchain.run_qemu_capture(arch, out_elf)
    dt = time.monotonic() - t0
    if res.returncode != 0:
        msg = f"=== FAILED {name} (rc={res.returncode}, {dt:.1f}s) ===\n{res.stdout}\n{res.stderr}"
        raise RuntimeError(msg)
    n_pass = _count_qemu_pass_checks(res.stdout)
    if n_pass <= 0:
        raise RuntimeError(
            f"=== FAILED {name} (0 PASS checks parsed, {dt:.1f}s) ===\n{res.stdout}\n{res.stderr}"
        )
    return name, n_pass, dt


def run_qemu_suites(arches=None, suite_filter=None, jobs: int = 1):
    suites = []
    target_arches = [a for a in ("arm", "rv32", "xtensa") if not arches or a in arches]
    for arch in target_arches:
        radio = _rel_mod(arch, "radio", "lr2021" if arch == "rv32" else "sx1262")
        rt_c = [str(p.relative_to(ROOT).as_posix()) for p in sorted((ROOT / "src" / "runtime").glob("*.c"))] if (ROOT / "src" / "runtime").exists() else []
        crt = [f"tests/crt0_{arch}.S", "tests/test_runtime.c", *rt_c]
        xt_div = ["arch/xtensa/core/xt_div.S"] if (arch == "xtensa" and (ROOT / "arch" / "xtensa" / "core" / "xt_div.S").exists()) else []
        crypto = _rel_arch_srcs(arch, "crypto")
        core = _rel_arch_srcs(arch, "core")
        ota = _rel_arch_srcs(arch, "ota")
        ble = _rel_arch_srcs(arch, "ble")
        net = _rel_arch_srcs(arch, "net")
        proto_all = _rel_arch_srcs(arch, "proto")
        proto_ui = [p for p in proto_all if Path(p).name.startswith(("sensors_gps_ui", "ui_"))]
        proto_no_ui = [p for p in proto_all if p not in proto_ui]
        ble_crypto = [_rel_mod(arch, "crypto", "aes128")]
        if arch == "xtensa":
            ble_crypto.insert(0, _rel_mod(arch, "crypto", "sha256"))
        arch_suites = [
            ("crypto", f"{arch}-crypto", arch, [*crypto, *crt, "tests/test_crypto.c"]),
            ("protocol", f"{arch}-protocol", arch, [
                *crypto, *core, _rel_mod(arch, "proto", "mcep_ext"), radio,
                *crt, "tests/mock_hal.c", "tests/test_protocol.c", "tests/test_rx_delay.c",
            ]),
            ("ota", f"{arch}-ota", arch, [*crypto, *xt_div, *ota, *crt, "tests/test_ota.c"]),
            ("ble", f"{arch}-ble", arch, [*ble_crypto, *xt_div, *ble, *crt, "tests/test_ble.c"]),
            ("rs-ext", f"{arch}-rs-ext", arch, [*crypto, *core, *proto_all, *crt, "tests/test_rs_ext.c"]),
            ("proto-parity", f"{arch}-proto-parity", arch, [
                *crypto, *core, *proto_no_ui, *ota, radio,
                *crt, "tests/mock_hal.c", "tests/test_proto_parity.c", "tests/test_rs291_prefs.c",
                "tests/test_security_fixes.c",
            ]),
            ("gps-runtime", f"{arch}-gps-runtime", arch, [
                *crypto, *core, *proto_no_ui, *ota, *net,
                *crt, "tests/mock_hal.c", "src/app/app_runtime.c", "tests/test_gps_runtime.c",
            ]),
            ("serial-framer", f"{arch}-serial-framer", arch, [
                *crypto, *core, *proto_no_ui, *ota, *net,
                *crt, "tests/mock_hal.c", "tests/test_serial_framer.c",
            ]),
            ("comp-clock", f"{arch}-comp-clock", arch, [
                *crypto, *core, *proto_no_ui, *ota, *net,
                *crt, "tests/mock_hal.c", "src/app/app_companion.c", "tests/test_comp_clock.c",
            ]),
            ("console-api", f"{arch}-console-api", arch, [
                *crypto, *core, *proto_no_ui, *ota, *net, radio,
                *crt, "tests/mock_hal.c", "tests/test_console_api.c",
            ]),
            ("ui-ota", f"{arch}-ui-ota", arch, [*xt_div, *proto_ui, *crt, "tests/test_ui_ota.c"]),
            ("wifi", f"{arch}-wifi", arch, [
                *crypto,
                *core, _rel_mod(arch, "proto", "mcep_ext"),
                _rel_mod(arch, "proto", "bridge_net"),
                _rel_mod(arch, "proto", "timesync"),
                _rel_mod(arch, "proto", "timeserve"),
                *ota, *net, *crt, "tests/test_wifi.c",
            ]),
            ("sensors", f"{arch}-sensors", arch, [
                *crypto, *core,
                _rel_mod(arch, "proto", "mcep_ext"),
                _rel_mod(arch, "proto", "lpp_sensors"),
                _rel_mod(arch, "proto", "storage_fs"),
                _rel_mod(arch, "hal", "i2c_sensors"),
                *crt, "tests/test_sensors.c",
            ]),
            ("ble-drv", f"{arch}-ble-drv", arch, [
                *ble_crypto, *xt_div, *ble,
                f"tests/ble_drv_{arch}_wrap.S",
                *crt, "tests/test_ble_drv.c",
            ]),
            ("spooler", f"{arch}-spooler", arch, [
                *crypto, *core,
                _rel_mod(arch, "proto", "mcep_ext"),
                _rel_mod(arch, "proto", "timesync"),
                _rel_mod(arch, "proto", "spooler"),
                _rel_mod(arch, "proto", "mcsp_proxy"),
                *crt, "tests/test_spooler.c",
            ]),
        ]
        if arch == "xtensa":
            arch_suites.append(("coex", "xtensa-coex", arch, [
                *xt_div, *crt, "src/app/app_common.c", "src/ble/att.c",
                "tests/coex_xtensa_wrap.S", "tests/test_coex_xtensa.c",
            ]))
        if arch == "arm":
            arch_suites.append(("promicro-identity", "arm-promicro-identity", arch, [
                *crypto, *core, *proto_no_ui, *ota, *net, radio,
                *crt, "tests/mock_hal.c", "tests/test_promicro_identity.c",
            ]))
            arch_suites.append(("flashops-error", "arm-flashops-error", arch, [
                *crt, "src/proto/storage_fs.c", "src/app/app_common.c",
                "arch/arm/hal/nvmc_rng.S", "src/core/rng_pool.c", _rel_mod(arch, "crypto", "sha256"),
                "tests/test_arm_flashops.c",
            ]))
        if arch == "rv32":
            arch_suites.append(("ble-ll", "rv32-ble-ll", arch, [
                *ble_crypto, "tests/ble_ll_rv32_wrap.S", *crt, "tests/test_ble_c6_ll.c",
            ]))
        if arch in ("rv32", "xtensa"):
            arch_suites.append(("comp-identity", f"{arch}-comp-identity", arch, [
                *crt, *xt_div, "src/proto/storage_fs.c",
                "src/app/app_common.c", "src/app/app_runtime.c",
                "tests/test_comp_identity_reboot.c",
            ]))
        if arch in ("rv32", "xtensa"):
            arch_suites.append(("esp-ota", f"{arch}-esp-ota", arch, [
                *crt, "tests/test_esp_ota_health.c",
            ]))
        if arch == "xtensa":
            arch_suites.append(("s3-cpu-boost", "xtensa-s3-cpu-boost", arch, [
                *crypto, *xt_div,
                _rel_mod(arch, "ble", "p256"),
                "src/net/wpa2_crypto.c",
                "src/ota/inflate.c",
                "arch/xtensa/hal/wdt_clk.S",
                *crt, "tests/test_s3_boost.c",
            ]))
            arch_suites.append(("m5stack-e22", "xtensa-m5stack-e22", arch, [
                *crypto, *core, *proto_all, *ota, radio,
                "boards/m5stack-e22/board.S",
                "arch/xtensa/hal_esp32/rng_flash.S",
                *crt, "tests/test_esp32_m5stack.c",
            ]))
        for short_name, full_name, a, srcs in arch_suites:
            if suite_filter and short_name not in suite_filter and full_name not in suite_filter:
                continue
            suites.append((full_name, a, srcs))

    if "arm" in target_arches and (
        not suite_filter or "rtc1-hal" in suite_filter or "arm-rtc1-hal" in suite_filter
    ):
        suites.append(("arm-rtc1-hal", "arm", [
            "tests/crt0_arm.S", "tests/test_runtime.c",
            "src/runtime/rtcmillis.c",
            "tests/rtc1_hal_arm_wrap.S", "tests/test_rtc1_hal.c",
        ]))

    if not suites:
        arch_str = ",".join(sorted(arches)) if arches else "all"
        suite_str = ",".join(sorted(suite_filter)) if suite_filter else "all"
        print(
            f"[ERROR] no QEMU suites matched the filters (--arch {arch_str} --suite {suite_str}); "
            "check the spelling - refusing to report a green run with zero suites",
            file=sys.stderr,
        )
        raise SystemExit(2)

    results = {}
    if jobs <= 1 or len(suites) == 1:
        for name, arch, srcs in suites:
            _, n_pass, dt = _run_one_qemu_suite(name, arch, srcs)
            results[name] = (n_pass, dt)
            print(f"[PASS] QEMU {name:<16} ({n_pass:>2} checks PASS, {dt:4.1f}s, rc=0)")
    else:
        with ThreadPoolExecutor(max_workers=min(jobs, len(suites))) as ex:
            futs = {ex.submit(_run_one_qemu_suite, name, arch, srcs): name for name, arch, srcs in suites}
            for fut in as_completed(futs):
                name, n_pass, dt = fut.result()
                results[name] = (n_pass, dt)
        for name, _, _ in suites:
            n_pass, dt = results[name]
            print(f"[PASS] QEMU {name:<16} ({n_pass:>2} checks PASS, {dt:4.1f}s, rc=0)")

    total_pass = sum(v[0] for v in results.values())
    print(f"[PASS] ALL {len(suites)} LIVE QEMU SUITES PASSED ({total_pass} individual checks)")
    return {
        "suites": len(suites),
        "total_checks": total_pass,
        "details": [
            {"name": name, "checks": results[name][0], "seconds": round(results[name][1], 2)}
            for name, _, _ in suites
        ],
    }


def verify_uf2(uf2_path: Path, bin_path: Path):
    data = uf2_path.read_bytes()
    assert len(data) > 0 and len(data) % 512 == 0, f"{uf2_path}: invalid UF2 size"
    nblocks = len(data) // 512
    payload = bytearray()
    base_addr = None
    expected_addr = None
    for idx in range(nblocks):
        blk = data[idx * 512 : (idx + 1) * 512]
        m0, m1, flags, addr, psz, bno, tot, fam = struct.unpack_from("<IIIIIIII", blk, 0)
        (mend,) = struct.unpack_from("<I", blk, 508)
        assert m0 == 0x0A324655 and m1 == 0x9E5D5157 and mend == 0x0AB16F30
        assert fam == 0xADA52840, f"{uf2_path}: wrong UF2 family 0x{fam:X}"
        assert bno == idx and tot == nblocks
        assert 0 < psz <= 256, f"{uf2_path}: invalid block payload size {psz} at block {idx}"
        assert addr + psz <= 0xEA000, f"{uf2_path}: block exceeds Adafruit UF2 limit 0xEA000"
        if base_addr is None:
            base_addr = addr
            expected_addr = addr
        else:
            assert addr == expected_addr, (
                f"{uf2_path}: non-contiguous UF2 block {idx}: expected 0x{expected_addr:X}, got 0x{addr:X}"
            )
        expected_addr += psz
        payload.extend(blk[32 : 32 + psz])
    assert base_addr == 0x26000, f"{uf2_path}: expected base 0x26000, got 0x{base_addr:X}"
    bin_bytes = bin_path.read_bytes()
    pad_len = len(payload) - len(bin_bytes)
    assert 0 <= pad_len < 256, (
        f"{uf2_path}: reconstructed payload ({len(payload)} B) does not match {bin_path.name} ({len(bin_bytes)} B)"
    )
    assert bytes(payload[: len(bin_bytes)]) == bin_bytes, (
        f"{uf2_path}: reconstructed UF2 payload bytes differ from {bin_path.name}"
    )
    assert all(b in (0x00, 0xFF) for b in payload[len(bin_bytes) :]), (
        f"{uf2_path}: unexpected non-pad trailing bytes after {bin_path.name} payload"
    )
    init_sp, reset_vec = struct.unpack_from("<II", payload, 0)
    assert 0x20004000 <= init_sp <= 0x20040000 and (init_sp & 7) == 0, f"{uf2_path}: bad SP 0x{init_sp:X}"
    assert (reset_vec & 1) == 1 and 0x26000 <= reset_vec < 0x8F000, f"{uf2_path}: bad Reset_Handler 0x{reset_vec:X}"
    assert elf2uf2.crc16(bin_bytes) == 0, f"{bin_path}: zero-CRC Nordic CRC-16 check failed"
    idx_magic = bin_bytes.rfind(b"MCRS-NRF")
    assert idx_magic > 0, f"{bin_path}: missing MCRS-NRF trailer"
    app_len, load_addr, chip = struct.unpack_from("<III", bin_bytes, idx_magic + 8)
    expected_sha = bin_bytes[idx_magic + 32 : idx_magic + 64]
    actual_sha = hashlib.sha256(bin_bytes[:app_len]).digest()
    assert load_addr == 0x26000 and chip == 0x52840 and actual_sha == expected_sha, f"{bin_path}: trailer SHA mismatch"
    return nblocks, app_len, len(payload)


def verify_esp_image(chip: str, bin_path: Path):
    res = subprocess.run(
        [toolchain.ESPTOOL, "--chip", chip, "image_info", str(bin_path)],
        capture_output=True, text=True, check=True,
    )
    out = res.stdout
    assert "(valid)" in out, f"{bin_path}: esptool did not confirm valid checksum/hash:\n{out}"
    m_entry = re.search(r"Entry point:\s*(0x[0-9a-fA-F]+)", out, re.IGNORECASE)
    return m_entry.group(1) if m_entry else "valid"


_XTENSA_DISASM_VERIFIED: set[tuple[int, int, int]] = set()


def verify_xtensa_disasm(board: str, role: str):
    cfg = toolchain.BOARDS.get(board, {})
    objdump = toolchain.XTENSA_ESP32_OBJDUMP if cfg.get("mcu") == "esp32" else toolchain.XTENSA_OBJDUMP
    build_dir = ROOT / "build" / f"{board}-{role}"
    obj_root = build_dir / "obj"
    ltrans_dir = build_dir / "ltrans"
    use_cache = toolchain.is_cache_enabled()

    objs = sorted(obj_root.rglob("*.o"))
    if ltrans_dir.is_dir():
        ltrans_objs = sorted(ltrans_dir.glob("*.ltrans*.o"))
        assert ltrans_objs, f"{ltrans_dir}: expected Xtensa LTO .ltrans*.o artifacts for opcode verification"
        objs.extend(ltrans_objs)

    for obj in objs:
        is_ltrans = obj.parent == ltrans_dir
        st = obj.stat()
        sig = (st.st_ino, st.st_size, st.st_mtime_ns)
        if use_cache and not is_ltrans and sig in _XTENSA_DISASM_VERIFIED:
            continue
        res = subprocess.run(
            [str(objdump), "-d", str(obj)],
            capture_output=True, text=True,
        )
        assert res.returncode == 0, (
            f"{obj}: objdump failed (rc={res.returncode}): {res.stderr.strip()}"
        )
        bad = re.findall(r"\t(muluh|mulsh|quou|remu|salt|saltu)\b", res.stdout)
        assert not bad, f"{obj}: forbidden Xtensa opcodes found: {set(bad)}"
        if obj.name == "mem.o":
            calls = re.findall(r"\t(call(?:0|4|8|12|x0|x4|x8|x12))\b", res.stdout)
            assert not calls, f"{obj}: unexpected call instruction in freestanding runtime primitive: {set(calls)}"
        if use_cache and not is_ltrans:
            _XTENSA_DISASM_VERIFIED.add(sig)


def verify_installer(board: str, expected_base: int, quiet: bool = False):
    bin_path = toolchain.build_installer(board, quiet=quiet)
    assert bin_path and bin_path.exists(), f"{board}-installer failed to build"
    data = bin_path.read_bytes()
    assert 100 < len(data) <= 12288, f"{board}-installer size {len(data)} out of 12 KiB budget"
    init_sp, reset_vec = struct.unpack_from("<II", data, 0)
    assert 0x20000000 < init_sp <= 0x20040000 and (init_sp & 7) == 0
    assert (reset_vec & 1) == 1 and expected_base <= reset_vec < expected_base + 12288
    elf = ROOT / "dist" / f"{board}-installer.elf"
    t, d, b = parse_size("arm", elf)
    return t, d, b, len(data), f"ARM @0x{expected_base:X} ({len(data)}B / 12KB OK)"


# Core symbols guaranteed to survive full LTO on every board+role:
# pure-ASM crypto primitives + multi-caller Phase 2 dispatch entry points.
# Single-caller C helpers (mc_zlib_inflate_stream, mc_release_verify_envelope,
# mc_inplace_build_plan, mc_gps_parse_nmea, mc_ui_render) are legally internalized
# and inlined by LTO (and verified directly by all 33 QEMU suites).
REQUIRED_LIVE_SYMBOLS = (
    "mc_sha256",
    "mc_aes128_encrypt_block",
    "mc_ed25519_sign",
    "mc_ed25519_verify",
    "mc_ed25519_key_exchange",
    "mc_ota_handle_req",
    "mc_mcep_handle_cmd",
    "mc_timesync_verify_token",
)

# ESP32-C6 / ESP32-S3 use our freestanding ATT/SMP stack called from ASM BLE HAL;
# ARM nRF52840 firmware uses Nordic SoftDevice S140 for ATT/SMP instead.
REQUIRED_ESP_BLE_SYMBOLS = (
    "mc_ble_handle_att",
    "mc_ble_handle_smp",
)


def verify_live_symbols(arch: str, elf_path: Path, board: str = "", role: str = ""):
    nm_tool = toolchain.XTENSA_NM if arch == "xtensa" else toolchain.LLVM_NM
    res = subprocess.run([str(nm_tool), "--defined-only", str(elf_path)], capture_output=True, text=True, check=True)
    defined = set()
    for line in res.stdout.splitlines():
        parts = line.split()
        if len(parts) >= 3:
            defined.add(parts[2])
    expected = list(REQUIRED_LIVE_SYMBOLS)
    cfg = toolchain.BOARDS.get(board)
    has_sw_ble = cfg["has_sw_ble"] if cfg else (arch in ("rv32", "xtensa"))
    has_wifi = cfg["has_wifi"] if cfg else (arch in ("rv32", "xtensa"))
    if arch == "arm" or has_sw_ble or has_wifi:
        expected.append("mc_p256_ecdh")
    if has_sw_ble:
        expected.extend(REQUIRED_ESP_BLE_SYMBOLS)
    if role == "companion":
        expected.extend(("mc_alert_tick", "mc_alert_silence", "mc_alert_wait"))
    missing = [s for s in expected if s not in defined]
    assert not missing, f"{elf_path}: missing live Phase 2 symbols (GC'd?): {missing}"


def verify_companion_alert_wiring(arch: str, board: str, role: str):
    """Guard against #if defined(MC_ALERT_FEATURE) before #include "mc_alerts.h"
    silently stripping mc_alert_tick()/mc_alert_silence() from app_main() (#90)."""
    if role != "companion":
        return
    nm_tool = toolchain.XTENSA_NM if arch == "xtensa" else toolchain.LLVM_NM
    obj_root = ROOT / "build" / f"{board}-{role}" / "obj"

    def undef_syms(obj_path: Path) -> set[str] | None:
        if not obj_path.exists():
            return None
        all_res = subprocess.run([str(nm_tool), str(obj_path)], capture_output=True, text=True, check=True)
        if "__gnu_lto_slim" in all_res.stdout:
            return None
        res = subprocess.run([str(nm_tool), "-u", str(obj_path)], capture_output=True, text=True, check=True)
        syms = set()
        for line in res.stdout.splitlines():
            parts = line.split()
            if parts:
                syms.add(parts[-1])
        return syms

    rt_undef = undef_syms(obj_root / "src" / "app" / "app_runtime.o")
    if rt_undef is not None:
        missing = [s for s in ("mc_alert_tick", "mc_alert_silence") if s not in rt_undef]
        assert not missing, (
            f"{board}-{role}: app_runtime.o does not reference {missing} "
            f"(is mc_alerts.h included unconditionally?)"
        )

    if arch in ("rv32", "xtensa"):
        cm_undef = undef_syms(obj_root / "src" / "app" / "app_common.o")
        if cm_undef is not None:
            assert "mc_alert_wait" in cm_undef, (
                f"{board}-{role}: app_common.o does not reference mc_alert_wait "
                f"(is mc_alerts.h included unconditionally?)"
            )


def parse_size(arch: str, elf_path: Path):
    txt = toolchain.size_elf(arch, elf_path)
    lines = [l.strip() for l in txt.splitlines() if l.strip()]
    parts = lines[-1].split()
    return int(parts[0]), int(parts[1]), int(parts[2])


def _build_and_verify_board(board: str, role: str, cfg, quiet: bool = False):
    arch = cfg["arch"]
    toolchain.build_board(board, role, quiet=quiet)
    elf = ROOT / "dist" / f"{board}-{role}.elf"
    verify_live_symbols(arch, elf, board=board, role=role)
    verify_companion_alert_wiring(arch, board, role)
    text_b, data_b, bss_b = parse_size(arch, elf)
    if cfg["pkg"] == "uf2":
        uf2 = ROOT / "dist" / f"{board}-{role}.uf2"
        binf = ROOT / "dist" / f"{board}-{role}.bin"
        nblk, app_len, uf2_payload_len = verify_uf2(uf2, binf)
        pkg_sz = binf.stat().st_size
        # Guard: internal-flash nRF52840 images must stay strictly below OTA_NRF_STAGE_BASE
        # (after 256-byte UF2 block alignment) so OTA staging never erases running code and
        # _sram_nvmc_apply_app src/dst stay disjoint.
        headroom_str = ""
        if board != "t-echo":
            stage_base = 0x60000 if role == "repeater" else 0x57000
            max_app = stage_base - 0x26000
            assert pkg_sz <= max_app and uf2_payload_len <= max_app, (
                f"{board}-{role}.bin ({pkg_sz} B, UF2 aligned {uf2_payload_len} B) exceeds nRF52840 "
                f"OTA_NRF_STAGE_BASE 0x{stage_base:X} budget ({max_app} B)"
            )
            free_b = max_app - uf2_payload_len
            headroom_str = f", +{free_b}B free"
            if free_b < 4096:
                print(
                    f"[WARN] {board}-{role}: tight internal-flash UF2 headroom ({free_b} B left of {max_app} B)",
                    file=sys.stderr,
                )
        detail = f"UF2 {nblk} blks{headroom_str}, CRC16=0, MCRS-NRF OK"
    else:
        binf = ROOT / "dist" / f"{board}-{role}.bin"
        entry = verify_esp_image(cfg["pkg"], binf)
        if arch == "xtensa":
            verify_xtensa_disasm(board, role)
        detail = f"ESP {cfg['pkg']} entry={entry} valid"
        pkg_sz = binf.stat().st_size
    return (f"{board}-{role}", arch, cfg["radio"], text_b, data_b, bss_b, pkg_sz, detail)


def main():
    # The report tables are plain ASCII, but be robust on Windows consoles with legacy
    # code pages (e.g. cp1251) instead of crashing after a successful verification run.
    try:
        sys.stdout.reconfigure(errors="replace")
    except (AttributeError, ValueError):
        pass

    ap = argparse.ArgumentParser(description="ommesh-fw end-to-end verification suite")
    ap.add_argument("--arch", action="append", help="Filter architectures (arm, rv32, xtensa; comma-separated or repeatable)")
    ap.add_argument("--suite", action="append", help="Filter QEMU suites (crypto, protocol, ota, ble, rs-ext, proto-parity, gps-runtime, ui-ota, wifi, sensors, ble-drv, coex, comp-identity, or <arch>-<suite>)")
    ap.add_argument("--board", action="append", help="Filter board builds (comma-separated or repeatable)")
    ap.add_argument("--only-qemu", action="store_true", help="Run purity + QEMU suites only (skip firmware builds)")
    ap.add_argument("--only-build", action="store_true", help="Run purity + firmware builds only (skip QEMU suites)")
    ap.add_argument("--skip-purity", action="store_true", help="Skip firmware purity scan")
    ap.add_argument("--no-cache", action="store_true", help="Disable incremental .o object cache")
    ap.add_argument("--json-out", type=Path, help="Write structured JSON verification report to path")
    ap.add_argument("-j", "--jobs", type=int, default=min(6, os.cpu_count() or 4), help="Parallel workers (default: min(6, cpu_count); use 1 for sequential)")
    args = ap.parse_args()

    if args.no_cache:
        toolchain.set_cache_enabled(False)
    toolchain.reset_cache_stats()

    arches = _resolve_arch_filter(_parse_filter_list(args.arch))
    suite_filter = _parse_filter_list(args.suite)
    board_filter = _resolve_board_filter(_parse_filter_list(args.board))
    t_start = time.monotonic()
    report = {"purity": None, "qemu": None, "binaries": [], "cache": None}

    if not args.skip_purity:
        report["purity"] = check_source_purity()
        if gen_c_consts.check_consts() != 0:
            raise SystemExit(1)
    if not args.only_build:
        report["qemu"] = run_qemu_suites(arches=arches, suite_filter=suite_filter, jobs=args.jobs)
    if args.only_qemu:
        cstats = toolchain.get_cache_stats()
        report["cache"] = cstats
        report["elapsed_seconds"] = round(time.monotonic() - t_start, 2)
        if args.json_out:
            args.json_out.parent.mkdir(parents=True, exist_ok=True)
            args.json_out.write_text(json.dumps(report, indent=2), encoding="utf-8")
        if toolchain.is_cache_enabled():
            tot_c = cstats["hits"] + cstats["misses"]
            pct = (100 * cstats["hits"] // tot_c) if tot_c else 0
            print(f"[CACHE] {cstats['hits']} hits, {cstats['misses']} misses ({pct}% hit rate)")
        print(f"\n[DONE] QEMU verification finished in {time.monotonic() - t_start:.1f}s")
        return

    targets = []
    for board, cfg in toolchain.BOARDS.items():
        if arches and cfg["arch"] not in arches:
            continue
        if board_filter and board not in board_filter:
            continue
        for role in cfg["roles"]:
            targets.append((board, role, cfg))

    installers = [
        (inst_board, base)
        for inst_board, base in (("promicro", 0xEA000), ("t-echo", 0xED000))
        if (not arches or "arm" in arches) and (not board_filter or inst_board in board_filter)
    ]

    if not targets and not installers:
        arch_str = ",".join(sorted(arches)) if arches else "all"
        board_str = ",".join(sorted(board_filter)) if board_filter else "all"
        print(
            f"[ERROR] no firmware targets matched the filters (--arch {arch_str} --board {board_str}); "
            "refusing to report a green build with zero targets",
            file=sys.stderr,
        )
        raise SystemExit(2)

    print(f"\n=== Building & validating {len(targets)} firmware images + {len(installers)} installers (jobs={args.jobs}) ===")
    rows = []
    if args.jobs <= 1 or len(targets) <= 1:
        for board, role, cfg in targets:
            rows.append(_build_and_verify_board(board, role, cfg, quiet=False))
    else:
        row_map = {}
        with ThreadPoolExecutor(max_workers=min(args.jobs, len(targets))) as ex:
            futs = {
                ex.submit(_build_and_verify_board, board, role, cfg, True): (board, role)
                for board, role, cfg in targets
            }
            for fut in as_completed(futs):
                key = futs[fut]
                row_map[key] = fut.result()
        for board, role, _ in targets:
            rows.append(row_map[(board, role)])

    for inst_board, base in installers:
        t, d, b, sz, det = verify_installer(inst_board, base, quiet=(args.jobs > 1))
        rows.append((f"{inst_board}-installer", "arm", "nvmc", t, d, b, sz, det))

    base = _load_baseline()
    base_bins = {b["image"]: b for b in (base.get("binaries", []) if base else [])}

    print(f"\n=== VERIFIED MESHCORE-RS MATRIX ({len(rows)} binaries, {time.monotonic() - t_start:.1f}s) ===")
    print(f"{'Image':<24} {'Arch':<7} {'Radio':<7} {'text':>7} {'d_text':>7} {'data':>6} {'bss':>6} {'bin':>7} {'d_bin':>7}  Status")
    print("-" * 116)
    for img, arch, radio, t, d, b, sz, det in rows:
        bb = base_bins.get(img)
        dt_s = f"{t - bb['text']:+d}" if bb else "—"
        db_s = f"{sz - bb['bin_size']:+d}" if bb else "—"
        print(f"{img:<24} {arch:<7} {radio:<7} {t:>7} {dt_s:>7} {d:>6} {b:>6} {sz:>7} {db_s:>7}  {det}")
        report["binaries"].append({
            "image": img,
            "arch": arch,
            "radio": radio,
            "text": t,
            "data": d,
            "bss": b,
            "bin_size": sz,
            "status": det,
        })
    cstats = toolchain.get_cache_stats()
    report["cache"] = cstats
    report["elapsed_seconds"] = round(time.monotonic() - t_start, 2)
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(report, indent=2), encoding="utf-8")
    if toolchain.is_cache_enabled():
        tot_c = cstats["hits"] + cstats["misses"]
        pct = (100 * cstats["hits"] // tot_c) if tot_c else 0
        print(f"[CACHE] {cstats['hits']} hits, {cstats['misses']} misses ({pct}% hit rate)")
    print(f"\nALL {len(rows)} BINARIES BUILT, PACKAGED, AND VERIFIED!")


if __name__ == "__main__":
    main()
