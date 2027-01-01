#!/usr/bin/env python3
"""Cross-platform CLI installer & OTA uploader for ommesh-fw.

Downloads verified releases from GitHub (cm4ker/ommesh-fw), checks SHA-256,
and flashes ESP32-S3/C6 (via esptool), nRF52840 (1200-baud touch + UF2 copy),
or uploads signed .mcfw/.mcfd over Wi-Fi HTTP OTA.

Examples:
  python tools/ommesh_flash.py list
  python tools/ommesh_flash.py releases
  python tools/ommesh_flash.py install --board heltec-v4 --role repeater --port COM12
  python tools/ommesh_flash.py install --board heltec-t096 --role companion --port COM7
  python tools/ommesh_flash.py ota --wifi 192.168.4.1 --code 123456 path/to/file.mcfw
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

DEFAULT_REPO = "cm4ker/ommesh-fw"
# SHA-256 of the public key that signs official releases (same as toolchain.DEFAULT_RELEASE_ROOT)
RELEASE_ROOT = "7da3cdc4aca52140a5e650646d58df737625536027bd16e78fa50f1b88a012ea"
UF2_VOLUME_HINTS = ("TECHOBOOT", "PROMICRO", "NICENANO", "HT-N5262", "HT-N5262G", "NRF52BOOT", "FTHR840BOOT")

BOARDS: dict[str, dict] = {
    "heltec-v4":          {"kind": "esp", "chip": "esp32s3", "roles": ("repeater", "companion")},
    "heltec-v4-r8":       {"kind": "esp", "chip": "esp32s3", "roles": ("repeater", "companion")},
    "heltec-v3":          {"kind": "esp", "chip": "esp32s3", "roles": ("repeater", "companion")},
    "heltec-paper":       {"kind": "esp", "chip": "esp32s3", "roles": ("repeater", "companion")},
    "t3s3":               {"kind": "esp", "chip": "esp32s3", "roles": ("repeater", "companion")},
    "m5stack-e22":        {"kind": "esp", "chip": "esp32",   "roles": ("repeater", "companion")},
    "xiao-c6":            {"kind": "esp", "chip": "esp32c6", "roles": ("repeater", "companion")},
    "t-echo":             {"kind": "uf2", "chip": "nrf52840", "roles": ("repeater", "companion"),
                           "uf2_tokens": ("t-echo", "techo", "lilygo")},
    "promicro":           {"kind": "uf2", "chip": "nrf52840", "roles": ("repeater", "companion"),
                           "uf2_tokens": ("nice!nano", "nicenano", "promicro", "pro micro", "supermini")},
    "heltec-t114":        {"kind": "uf2", "chip": "nrf52840", "roles": ("repeater", "companion"),
                           "uf2_tokens": ("t114", "ht-n5262", "heltec")},
    "heltec-t096":        {"kind": "uf2", "chip": "nrf52840", "roles": ("companion",),
                           "uf2_tokens": ("t096", "ht-n5262", "heltec")},
    "heltec-mesh-pocket": {"kind": "uf2", "chip": "nrf52840", "roles": ("companion",),
                           "uf2_tokens": ("mesh", "pocket", "ht-n5262", "heltec")},
}

BOARD_ALIASES = {
    "heltec-v4.3": "heltec-v4",
    "heltec-v4r8": "heltec-v4-r8",
    "v4r8": "heltec-v4-r8",
    "t114": "heltec-t114",
    "t096": "heltec-t096",
    "mesh-pocket": "heltec-mesh-pocket",
}

ESP_PART_TABLE_OFF = 0x8000
ESP_PART_TABLE_LEN = 0x1000
ESP_OTADATA_LEN = 0x2000
ESP_OTA_STATE_NEW = 0x0
ESP_OTA_STATE_PENDING_VERIFY = 0x1
ESP_OTA_STATE_VALID = 0x2
ESP_OTA_STATE_UNDEFINED = 0xFFFFFFFF


def _http_json(url: str) -> object:
    req = urllib.request.Request(
        url,
        headers={
            "User-Agent": "ommesh-flash",
            "Accept": "application/vnd.github+json",
        },
    )
    with urllib.request.urlopen(req, timeout=30) as resp:
        return json.loads(resp.read().decode("utf-8"))


def _download_file(url: str, dst: Path) -> Path:
    req = urllib.request.Request(url, headers={"User-Agent": "ommesh-flash"})
    dst.parent.mkdir(parents=True, exist_ok=True)
    with urllib.request.urlopen(req, timeout=120) as resp, dst.open("wb") as f:
        shutil.copyfileobj(resp, f)
    return dst


def _sha256(p: Path) -> str:
    h = hashlib.sha256()
    with p.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def _find_uf2_drives() -> list[Path]:
    found: list[Path] = []
    if os.name == "nt":
        for letter in "DEFGHIJKLMNOPQRSTUVWXYZ":
            root = Path(f"{letter}:\\")
            if (root / "INFO_UF2.TXT").is_file():
                found.append(root)
    else:
        search_roots = [Path("/Volumes"), Path("/media"), Path("/run/media"), Path("/mnt")]
        for sr in search_roots:
            if not sr.is_dir():
                continue
            for p in sr.glob("*/INFO_UF2.TXT"):
                found.append(p.parent)
            for p in sr.glob("*/*/INFO_UF2.TXT"):
                found.append(p.parent)
    return found


def _list_serial_ports() -> list[tuple[str, str]]:
    try:
        from serial.tools import list_ports  # type: ignore

        return [(p.device, p.description or "") for p in sorted(list_ports.comports(), key=lambda x: x.device)]
    except Exception:
        return []


def _touch_1200_baud(port: str) -> None:
    try:
        import serial  # type: ignore
    except ImportError:
        raise RuntimeError("pyserial is required for 1200-baud touch (pip install pyserial)")
    print(f"[INFO] Triggering 1200-baud UF2 reset on {port}...")
    with serial.Serial(port, baudrate=1200) as s:
        s.dtr = True
        time.sleep(0.05)
        s.dtr = False
        time.sleep(0.05)


def _find_esptool() -> list[str]:
    for cand in ("esptool", "esptool.py"):
        p = shutil.which(cand)
        if p:
            return [p]
    try:
        subprocess.run([sys.executable, "-m", "esptool", "version"], check=True, capture_output=True)
        return [sys.executable, "-m", "esptool"]
    except Exception:
        raise RuntimeError("esptool not found (install with: pip install esptool)")


def _fetch_releases(repo: str) -> list[dict]:
    rels = _http_json(f"https://api.github.com/repos/{repo}/releases?per_page=30")
    return [r for r in rels if not r.get("draft")]


def _fetch_release_by_tag(repo: str, tag: str) -> dict:
    qtag = urllib.parse.quote(tag, safe="")
    try:
        rel = _http_json(f"https://api.github.com/repos/{repo}/releases/tags/{qtag}")
    except urllib.error.HTTPError as exc:
        if exc.code == 404:
            raise RuntimeError(f"Release tag '{tag}' not found in {repo}") from exc
        raise
    if not isinstance(rel, dict) or rel.get("draft"):
        raise RuntimeError(f"Release tag '{tag}' is draft or unavailable in {repo}")
    return rel


def _pick_release(repo: str, channel: str | None, tag: str | None) -> dict:
    if tag:
        return _fetch_release_by_tag(repo, tag)
    rels = _fetch_releases(repo)
    if not rels:
        raise RuntimeError(f"No published releases found in {repo}")
    if channel in (None, "auto"):
        for r in rels:
            if not r.get("prerelease"):
                return r
        for r in rels:
            if r.get("prerelease"):
                print(
                    f"[WARN] No stable release found in {repo}; falling back to dev prerelease "
                    f"{r['tag_name']} (run 'set fw.channel dev' on the node for dev OTA updates)",
                    file=sys.stderr,
                )
                return r
        raise RuntimeError(f"No published releases found in {repo}")
    if channel == "stable":
        for r in rels:
            if not r.get("prerelease"):
                return r
        raise RuntimeError(f"No stable release found in {repo} (use --channel dev or --channel auto)")
    if channel == "dev":
        for r in rels:
            if r.get("prerelease"):
                return r
        raise RuntimeError(f"No dev prerelease found in {repo} (use --channel stable or --tag)")
    raise RuntimeError(f"Unknown release channel '{channel}'")


def _esp_ota_crc32(seq: int) -> int:
    """Exact ESP-IDF esp_ota_select_entry_t CRC-32 (init=0, poly=0xEDB88320, xor=~0)."""
    crc = 0
    for b in struct.pack("<I", seq & 0xFFFFFFFF):
        crc ^= b
        for _ in range(8):
            crc = ((crc >> 1) ^ 0xEDB88320) if (crc & 1) else (crc >> 1)
    return (~crc) & 0xFFFFFFFF


def _parse_esp_partitions(table_bytes: bytes) -> dict[str, dict]:
    """Parse an ESP-IDF 4 KiB partition table and validate its MD5 block if present."""
    if len(table_bytes) < 64:
        raise RuntimeError("ESP partition table read is truncated")
    parts: dict[str, dict] = {}
    md5_hasher = hashlib.md5()
    seen_entries = 0
    for off in range(0, len(table_bytes), 32):
        entry = table_bytes[off : off + 32]
        if len(entry) < 32:
            break
        magic = entry[:2]
        if magic == b"\xFF\xFF":
            break
        if magic == b"\xEB\xEB":
            expected_md5 = entry[16:32]
            if md5_hasher.digest() != expected_md5:
                raise RuntimeError(
                    "ESP partition table MD5 mismatch — refusing --mode app on unrecognized flash layout"
                )
            break
        if magic != b"\xAA\x50":
            raise RuntimeError(
                f"Invalid ESP partition table entry magic 0x{magic.hex()} at +0x{off:x} — "
                "use --mode merged for a clean install"
            )
        md5_hasher.update(entry)
        seen_entries += 1
        ptype, subtype, poff, psize = struct.unpack_from("<BBII", entry, 2)
        name = entry[12:28].split(b"\x00", 1)[0].decode("ascii", errors="replace")
        rec = {"name": name, "type": ptype, "subtype": subtype, "offset": poff, "size": psize}
        parts[name] = rec
        if ptype == 1 and subtype == 0:
            parts.setdefault("__otadata__", rec)
        elif ptype == 0 and subtype == 0x10:
            parts.setdefault("__ota_0__", rec)
        elif ptype == 0 and subtype == 0x11:
            parts.setdefault("__ota_1__", rec)
    if seen_entries == 0 or "__ota_0__" not in parts:
        raise RuntimeError(
            "ESP partition table at 0x8000 does not contain an ota_0 partition — "
            "use --mode merged to install bootloader and partition table"
        )
    _validate_esp_ommesh_partitions(parts)
    return parts


def _esp_ranges_overlap(off_a: int, size_a: int, off_b: int, size_b: int) -> bool:
    if size_a <= 0 or size_b <= 0:
        return False
    return off_a < (off_b + size_b) and off_b < (off_a + size_a)


def _validate_esp_ommesh_partitions(parts: dict[str, dict]) -> None:
    """Verify the device has ommesh-fw's meshcore/companion layout with no OTA overlap.

    Refuses --mode app on stock Arduino/ESP-IDF tables (e.g. default_16MB.csv with
    ota_0/ota_1/spiffs) where fallback storage addresses would collide with ota_0/ota_1.
    """
    mc = parts.get("meshcore")
    comp = parts.get("companion")
    missing = []
    if mc is None or mc.get("type") != 1 or mc.get("size", 0) < 0x10000:
        missing.append("meshcore")
    if comp is None or comp.get("type") != 1 or comp.get("size", 0) < 0x10000:
        missing.append("companion")
    if missing:
        found_names = ", ".join(k for k in parts if not k.startswith("__")) or "(none)"
        stock_hint = ""
        if any(k in parts for k in ("spiffs", "littlefs", "ffat", "coredump")):
            stock_hint = " (looks like a stock non-ommesh layout such as default_16MB.csv)"
        raise RuntimeError(
            f"ESP partition table at 0x8000 is missing ommesh-fw data partition(s) {', '.join(missing)}"
            f" [found: {found_names}]{stock_hint} — refusing --mode app to avoid storage/OTA collision; "
            "re-run with --mode merged for a clean install"
        )

    protected = [
        ("boot/pt", {"offset": 0, "size": 0x10000}),
        ("ota_0", parts["__ota_0__"]),
    ]
    if "__ota_1__" in parts:
        protected.append(("ota_1", parts["__ota_1__"]))
    if "__otadata__" in parts:
        protected.append(("otadata", parts["__otadata__"]))

    for st_name, st_rec in (("meshcore", mc), ("companion", comp)):
        for p_name, p_rec in protected:
            if _esp_ranges_overlap(st_rec["offset"], st_rec["size"], p_rec["offset"], p_rec["size"]):
                raise RuntimeError(
                    f"ESP partition '{st_name}' (0x{st_rec['offset']:x}+0x{st_rec['size']:x}) overlaps "
                    f"'{p_name}' (0x{p_rec['offset']:x}+0x{p_rec['size']:x}) — refusing --mode app; "
                    "re-run with --mode merged for a clean install"
                )
    if _esp_ranges_overlap(mc["offset"], mc["size"], comp["offset"], comp["size"]):
        raise RuntimeError(
            f"ESP partitions 'meshcore' (0x{mc['offset']:x}+0x{mc['size']:x}) and "
            f"'companion' (0x{comp['offset']:x}+0x{comp['size']:x}) overlap — refusing --mode app; "
            "re-run with --mode merged for a clean install"
        )


def _select_esp_active_slot(parts: dict[str, dict], otadata_bytes: bytes | None) -> tuple[str, int, int]:
    """Determine which OTA app slot (ota_0 or ota_1) the ESP-IDF bootloader will boot."""
    ota_slots: list[tuple[str, dict]] = [("ota_0", parts["__ota_0__"])]
    if "__ota_1__" in parts:
        ota_slots.append(("ota_1", parts["__ota_1__"]))

    if otadata_bytes is None:
        slot_name, slot = ota_slots[0]
        return slot_name, slot["offset"], slot["size"]

    if len(otadata_bytes) < ESP_OTADATA_LEN:
        raise RuntimeError(f"ESP otadata read too short ({len(otadata_bytes)} B < {ESP_OTADATA_LEN} B)")

    valid_entries: list[tuple[int, int]] = []
    all_erased = True
    for sector_idx in (0, 1):
        sec = otadata_bytes[sector_idx * 0x1000 : (sector_idx + 1) * 0x1000]
        hdr = sec[:32]
        if any(b != 0xFF for b in hdr):
            all_erased = False
        seq, _label, state, crc = struct.unpack_from("<I20sII", hdr, 0)
        if seq in (0, 0xFFFFFFFF):
            continue
        if crc != _esp_ota_crc32(seq):
            continue
        if state in (
            ESP_OTA_STATE_NEW,
            ESP_OTA_STATE_PENDING_VERIFY,
            ESP_OTA_STATE_VALID,
            ESP_OTA_STATE_UNDEFINED,
        ):
            valid_entries.append((seq, sector_idx))

    if valid_entries:
        best_seq, _ = max(valid_entries, key=lambda x: x[0])
        slot_idx = (best_seq - 1) % len(ota_slots)
        slot_name, slot = ota_slots[slot_idx]
        return slot_name, slot["offset"], slot["size"]

    if all_erased:
        slot_name, slot = ota_slots[0]
        return slot_name, slot["offset"], slot["size"]

    raise RuntimeError(
        "ESP otadata partition contains unrecognized/invalid entries — refusing --mode app; "
        "use --mode merged to reset bootloader/partition table cleanly"
    )


def _resolve_esp_app_target(
    base_cmd: list[str], baud: int, app_size: int, tmp_dir: Path
) -> tuple[str, int]:
    """Read the connected ESP32 partition table + otadata to pick the active boot slot."""
    pt_path = tmp_dir / "esp_part_table.bin"
    subprocess.run(
        [*base_cmd, "--baud", str(baud), "read_flash", hex(ESP_PART_TABLE_OFF), hex(ESP_PART_TABLE_LEN), str(pt_path)],
        check=True,
    )
    parts = _parse_esp_partitions(pt_path.read_bytes())

    otadata_bytes: bytes | None = None
    otadata = parts.get("__otadata__")
    if otadata is not None:
        if otadata["size"] < ESP_OTADATA_LEN:
            raise RuntimeError(f"ESP otadata partition size 0x{otadata['size']:x} is smaller than 0x2000")
        od_path = tmp_dir / "esp_otadata.bin"
        subprocess.run(
            [*base_cmd, "--baud", str(baud), "read_flash", hex(otadata["offset"]), hex(ESP_OTADATA_LEN), str(od_path)],
            check=True,
        )
        otadata_bytes = od_path.read_bytes()

    slot_name, slot_off, slot_size = _select_esp_active_slot(parts, otadata_bytes)
    if app_size > slot_size:
        raise RuntimeError(
            f"App image ({app_size:,} B) exceeds target {slot_name} partition size ({slot_size:,} B)"
        )
    return slot_name, slot_off


def _read_uf2_info(drive: Path) -> str:
    info_path = drive / "INFO_UF2.TXT"
    if not info_path.is_file():
        raise RuntimeError(f"UF2 path '{drive}' does not contain INFO_UF2.TXT")
    return info_path.read_text(encoding="utf-8", errors="ignore")


def _uf2_drive_summary(drive: Path) -> str:
    try:
        lines = _read_uf2_info(drive).splitlines()
        model = next((ln.strip() for ln in lines if "Model:" in ln or "Board-ID:" in ln), "")
        return f"{drive} ({model})" if model else str(drive)
    except Exception:
        return str(drive)


_HELTEC_HT_N5262_TOKENS = {
    "heltec-t114": ("t114",),
    "heltec-t096": ("t096",),
    "heltec-mesh-pocket": ("mesh", "pocket"),
}


def _heltec_module_info(low: str) -> bool:
    # Some Heltec UF2 volumes name only the module (HT-n5262 / HT-n5262G). Neither field
    # identifies the board variant, so this is not a T114/T096/Mesh Pocket model match.
    fields = {}
    for line in low.splitlines():
        key, sep, value = line.partition(":")
        if sep:
            fields[key.strip()] = value.strip()
    mod = fields.get("model", "")
    bid = fields.get("board-id", "")
    return mod in ("ht-n5262", "ht-n5262g") and bid in ("ht-n5262", "ht-n5262g")


def _check_uf2_drive_board(drive: Path, board: str, force: bool = False) -> tuple[bool, str]:
    """Validate INFO_UF2.TXT against target nRF52840 board.

    Returns (specific_match, info_text). Raises RuntimeError on incompatible MCU or conflicting board.
    """
    info_text = _read_uf2_info(drive)
    low = info_text.lower()
    heltec = board in _HELTEC_HT_N5262_TOKENS
    known_module = heltec and _heltec_module_info(low)
    if not force:
        for foreign_mcu in ("rp2040", "rp2350", "esp32", "samd21", "samd51", "stm32"):
            if foreign_mcu in low:
                raise RuntimeError(
                    f"UF2 drive {drive} reports non-nRF52840 target ({foreign_mcu}) in INFO_UF2.TXT"
                )
        if "nrf52840" not in low and "nrf52" not in low and not known_module:
            raise RuntimeError(
                f"UF2 drive {drive} does not identify as nRF52840 in INFO_UF2.TXT "
                "(pass --force to override)"
            )

    target_tokens = BOARDS[board].get("uf2_tokens", ())
    specific_match = any(tok in low for tok in target_tokens)
    if heltec:
        specific_match = any(tok in low for tok in _HELTEC_HT_N5262_TOKENS[board])

    if not force and (not specific_match or heltec):
        for other_board, ocfg in BOARDS.items():
            if other_board == board or ocfg.get("kind") != "uf2":
                continue
            other_exclusive = [
                tok for tok in ocfg.get("uf2_tokens", ()) if tok not in target_tokens
            ]
            if any(tok in low for tok in other_exclusive):
                raise RuntimeError(
                    f"UF2 drive {drive} looks like '{other_board}' rather than '{board}' "
                    f"(INFO_UF2.TXT mismatch; pass --force to override)"
                )
    return specific_match, info_text


def _select_uf2_drive(
    board: str,
    explicit_drive: str | None,
    port: str | None,
    force: bool = False,
    timeout_s: float = 15.0,
) -> Path:
    """Unambiguously select and verify a UF2 bootloader target drive."""
    if explicit_drive:
        drive = Path(explicit_drive)
        _check_uf2_drive_board(drive, board, force=force)
        return drive

    if port:
        before = {d.resolve() for d in _find_uf2_drives()}
        _touch_1200_baud(port)
        deadline = time.time() + timeout_s
        new_drives: list[Path] = []
        while time.time() < deadline:
            cur = _find_uf2_drives()
            new_drives = [d for d in cur if d.resolve() not in before]
            if new_drives:
                break
            time.sleep(0.5)
        if not new_drives:
            existing_msg = (
                f" (ignored {len(before)} pre-existing UF2 drive(s); use --drive to select one explicitly)"
                if before
                else ""
            )
            raise RuntimeError(
                f"No new UF2 bootloader drive appeared after 1200-baud touch on {port}{existing_msg}."
            )
        candidates = new_drives
    else:
        candidates = _find_uf2_drives()
        if not candidates:
            raise RuntimeError(
                "No UF2 bootloader drive detected. Double-tap RST on the board (or pass --port for 1200-baud touch) and retry."
            )

    if len(candidates) == 1:
        matched, text = _check_uf2_drive_board(candidates[0], board, force=force)
        if not force and not port and not matched and _heltec_module_info(text.lower()):
            raise RuntimeError(
                "HT-n5262 does not distinguish Heltec nRF52840 variants (T114 / T096 / Mesh Pocket). "
                "Confirm the model with --board and select its --drive or --port."
            )
        return candidates[0]

    # Multiple UF2 drives mounted: allow auto-selection ONLY if exactly one specifically matches `board`
    # and does not conflict with other drives matching the same board.
    specific_matches: list[Path] = []
    for d in candidates:
        try:
            is_match, _ = _check_uf2_drive_board(d, board, force=force)
            if is_match:
                specific_matches.append(d)
        except RuntimeError:
            continue

    if len(specific_matches) == 1:
        return specific_matches[0]

    listing = ", ".join(_uf2_drive_summary(d) for d in candidates)
    raise RuntimeError(
        f"Multiple UF2 drives detected ({listing}); cannot unambiguously select target for '{board}'. "
        "Pass --drive <path> or --port <serial> to specify the exact board."
    )


def cmd_list(_args: argparse.Namespace) -> int:
    ports = _list_serial_ports()
    drives = _find_uf2_drives()
    print("Serial ports:")
    if ports:
        for dev, desc in ports:
            print(f"  {dev:16s}  {desc}")
    else:
        print("  (none detected; install pyserial for USB port discovery)")
    print("\nUF2 bootloader drives:")
    if drives:
        for d in drives:
            info = (d / "INFO_UF2.TXT").read_text(encoding="utf-8", errors="ignore").splitlines()
            model = next((ln for ln in info if "Model:" in ln or "Board-ID:" in ln), "")
            print(f"  {str(d):16s}  {model}")
    else:
        print("  (none mounted)")
    return 0


def cmd_releases(args: argparse.Namespace) -> int:
    rels = _fetch_releases(args.repo)
    if args.channel == "stable":
        rels = [r for r in rels if not r.get("prerelease")]
    elif args.channel == "dev":
        rels = [r for r in rels if r.get("prerelease")]
    for r in rels[:15]:
        ch = "dev" if r.get("prerelease") else "stable"
        pub = (r.get("published_at") or "")[:10]
        print(f"{r['tag_name']:24s}  {ch:6s}  {pub}  {r.get('name') or ''}")
    return 0


def cmd_install(args: argparse.Namespace) -> int:
    board = BOARD_ALIASES.get(args.board, args.board)
    if board not in BOARDS:
        raise SystemExit(f"Unknown board '{args.board}'. Supported: {', '.join(BOARDS)}")
    cfg = BOARDS[board]
    if args.role not in cfg["roles"]:
        raise SystemExit(f"Board '{board}' supports roles: {', '.join(cfg['roles'])}")

    if cfg["kind"] == "esp" and args.erase and args.mode == "app":
        raise SystemExit(
            "Error: --erase cannot be combined with --mode app "
            "(erasing flash removes bootloader and partition table; use --mode merged for a clean install)."
        )
    if cfg["kind"] == "uf2" and args.erase:
        raise SystemExit("Error: --erase is only supported for ESP32 boards, not nRF52840 UF2 targets.")

    rel = _pick_release(args.repo, args.channel, args.tag)
    tag = rel["tag_name"]
    assets = {a["name"]: a["browser_download_url"] for a in rel.get("assets", [])}
    print(f"[INFO] Selected release: {tag} ({rel.get('name') or ''})")

    if cfg["kind"] == "esp":
        fname = f"{board}-{args.role}-merged.bin" if args.mode == "merged" else f"{board}-{args.role}.bin"
    else:
        fname = f"{board}-{args.role}.uf2"

    if fname not in assets:
        raise RuntimeError(f"Asset '{fname}' not found in release {tag}")

    with tempfile.TemporaryDirectory() as td:
        td_p = Path(td)
        fw_path = td_p / fname
        print(f"[INFO] Downloading {fname}...")
        _download_file(assets[fname], fw_path)

        if "SHA256SUMS.txt" in assets:
            sums_path = td_p / "SHA256SUMS.txt"
            _download_file(assets["SHA256SUMS.txt"], sums_path)
            expected = None
            for ln in sums_path.read_text(encoding="utf-8").splitlines():
                parts = ln.strip().split()
                if len(parts) >= 2 and parts[-1] == fname:
                    expected = parts[0].lower()
                    break
            if expected is None:
                raise RuntimeError(
                    f"Asset '{fname}' is not listed in SHA256SUMS.txt of release {tag} - "
                    "refusing to flash an unverified image"
                )
            actual = _sha256(fw_path)
            if actual != expected:
                raise RuntimeError(f"SHA-256 mismatch for {fname}: got {actual}, expected {expected}")
            print(f"[OK] SHA-256 verified: {actual[:16]}...")
        else:
            raise RuntimeError(
                f"Release {tag} has no SHA256SUMS.txt asset - refusing to flash an unverified image "
                f"('{fname}' cannot be integrity-checked)"
            )

        if args.no_signature:
            print("[WARN] Signature check skipped (--no-signature)", file=sys.stderr)
        else:
            _verify_release_signature(fw_path, board, args.role, assets, td_p, args.root)

        if args.download_only:
            dst = Path(args.download_only)
            if dst.is_dir():
                dst = dst / fname
            shutil.copy2(fw_path, dst)
            print(f"[OK] Saved -> {dst}")
            return 0

        if cfg["kind"] == "esp":
            esptool = _find_esptool()
            base_cmd = [*esptool, "--chip", cfg["chip"]]
            if args.port:
                base_cmd += ["--port", args.port]
            if args.mode == "merged":
                offset = "0x0"
                if args.erase:
                    print("[INFO] Erasing entire ESP32 flash...")
                    subprocess.run([*base_cmd, "erase_flash"], check=True)
            else:
                slot_name, slot_off = _resolve_esp_app_target(
                    base_cmd, args.baud, fw_path.stat().st_size, td_p
                )
                offset = hex(slot_off)
                print(f"[INFO] Active ESP OTA boot slot: {slot_name} @ {offset}")
            print(f"[INFO] Flashing {fname} to {offset}...")
            subprocess.run([*base_cmd, "--baud", str(args.baud), "write_flash", offset, str(fw_path)], check=True)
            print(f"[OK] ESP32 flash complete! (target {offset}; verify booted version via serial CLI `ver`)")
            return 0

        # nRF52840 UF2 flow
        drive = _select_uf2_drive(
            board=board,
            explicit_drive=args.drive,
            port=args.port,
            force=getattr(args, "force", False),
        )
        dst_uf2 = drive / fname
        print(f"[INFO] Copying {fname} -> {dst_uf2} ...")
        shutil.copyfile(fw_path, dst_uf2)
        print("[OK] UF2 copied! The board will reboot automatically.")
        return 0


def _check_against_signed(fw_path: Path, board: str, role: str, img: bytes) -> None:
    """Compare a factory file with the image from the signed .mcfw, byte for byte."""
    data = fw_path.read_bytes()
    if fw_path.suffix == ".uf2":
        import elf2uf2
        if len(img) < 64 or img[-64:-56] != elf2uf2.TRAILER_MAGIC:
            raise RuntimeError("The signed image has no MCRS-NRF trailer")
        (start,) = struct.unpack_from("<I", img, len(img) - 64 + 12)
        want = elf2uf2.to_uf2([(start, img)], elf2uf2.NRF52840_FAMILY)
    elif fw_path.name.endswith("-merged.bin"):
        import esp_factory
        prefix = esp_factory.load_factory_prefix(board)
        want = prefix + b"\xFF" * (esp_factory.APP_OFFSET - len(prefix)) + img
    else:
        want = img
    if data != want:
        raise RuntimeError(f"{fw_path.name} does not match the signed image {board}-{role} - refusing to flash it")


def _verify_release_signature(fw_path: Path, board: str, role: str, assets: dict, tmp: Path, root: str) -> None:
    """SHA256SUMS.txt comes from the same place as the file, so it only finds transfer errors.
    The Ed25519 signature on the .mcfw proves who made the image."""
    import ota_sign
    names = [n for n in assets if n.startswith(f"{board}-{role}-") and n.endswith(".mcfw")]
    if len(names) != 1:
        raise RuntimeError(f"Expected one signed {board}-{role} .mcfw in the release, found {len(names)}")
    mcfw = _download_file(assets[names[0]], tmp / names[0])
    env, img = ota_sign._open_mcfw(mcfw)
    if bytes.fromhex(root) not in env.valid_signers():
        raise RuntimeError(f"{names[0]} is not signed by {root[:16]}...")
    if (ota_sign.BOARD_ID_TO_NAME[env.manifest.board], ota_sign.ROLE_ID_TO_NAME[env.manifest.role]) != (board, role):
        raise RuntimeError(f"{names[0]} is signed for another board or role")
    if hashlib.sha256(img).digest() != env.manifest.image_sha256:
        raise RuntimeError(f"{names[0]}: image does not match its signed manifest")
    _check_against_signed(fw_path, board, role, img)
    print(f"[OK] Signature verified: {names[0]}")


def cmd_ota(args: argparse.Namespace) -> int:
    fw_path: Path = args.file
    if not fw_path.is_file():
        raise SystemExit(f"File not found: {fw_path}")
    data = fw_path.read_bytes()
    host = args.wifi.strip()
    if not host.startswith("http://") and not host.startswith("https://"):
        host = f"http://{host}"
    url = f"{host.rstrip('/')}/update"
    if args.code:
        url += f"?code={args.code.strip()}"
    print(f"[INFO] Uploading {fw_path.name} ({len(data):,} B) -> {url} ...")
    req = urllib.request.Request(
        url,
        data=data,
        method="POST",
        headers={"Content-Type": "application/octet-stream", "Content-Length": str(len(data))},
    )
    try:
        with urllib.request.urlopen(req, timeout=180) as resp:
            body = resp.read().decode("utf-8", errors="replace").strip()
            print(f"[OK] HTTP {resp.status}: {body}")
            return 0
    except urllib.error.HTTPError as e:
        body = e.read().decode("utf-8", errors="replace").strip()
        print(f"[ERR] HTTP {e.code}: {body}", file=sys.stderr)
        return 1


def main() -> int:
    ap = argparse.ArgumentParser(description="ommesh-fw cross-platform CLI installer & OTA uploader")
    ap.add_argument("--repo", default=DEFAULT_REPO, help=f"GitHub repo (default: {DEFAULT_REPO})")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("list", help="List connected USB serial ports and UF2 drives")

    p = sub.add_parser("releases", help="List published GitHub releases")
    p.add_argument("--channel", choices=("all", "stable", "dev"), default="all")

    p = sub.add_parser("install", help="Download and flash firmware to a connected board")
    p.add_argument("--board", required=True, help="Board slug (e.g. heltec-v4, xiao-c6, t-echo, promicro, heltec-t096)")
    p.add_argument("--role", choices=("repeater", "companion"), required=True)
    p.add_argument(
        "--channel",
        choices=("auto", "stable", "dev"),
        default="auto",
        help="Release channel: 'auto' prefers stable and falls back to dev if none exists (default: auto)",
    )
    p.add_argument("--tag", default=None, help="Explicit GitHub release tag")
    p.add_argument("--port", default=None, help="Serial port (ESP32 esptool or nRF52 1200-baud touch)")
    p.add_argument("--drive", default=None, help="Explicit UF2 mount path (nRF52840)")
    p.add_argument("--force", action="store_true", help="Override UF2 INFO_UF2.TXT board-model validation")
    p.add_argument("--mode", choices=("merged", "app"), default="merged",
                   help="ESP32 mode: 'merged' (0x0 fresh install) or 'app' (active OTA slot, keeps keys/settings)")
    p.add_argument("--erase", action="store_true", help="Erase entire ESP32 flash before writing")
    p.add_argument("--baud", type=int, default=921600, help="ESP32 flash baud rate (default 921600)")
    p.add_argument("--download-only", default=None, help="Save verified firmware to path without flashing")
    p.add_argument("--root", default=RELEASE_ROOT, help="Fingerprint of the release signing key (64 hex)")
    p.add_argument("--no-signature", action="store_true", help="Flash without checking the release signature")

    p = sub.add_parser("ota", help="Upload signed .mcfw/.mcfd to a node over Wi-Fi HTTP OTA")
    p.add_argument("--wifi", required=True, help="Node IP or URL (e.g. 192.168.4.1)")
    p.add_argument("--code", default="", help="6-digit OTA code printed by `start ota`")
    p.add_argument("file", type=Path, help="Path to .mcfw or .mcfd file")

    args = ap.parse_args()
    return {"list": cmd_list, "releases": cmd_releases, "install": cmd_install, "ota": cmd_ota}[args.cmd](args)


if __name__ == "__main__":
    raise SystemExit(main())
