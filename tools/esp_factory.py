#!/usr/bin/env python3
"""Merge ESP32-S3 / ESP32-C6 factory boot+partition prefix (0x0..0x9000) with app image (0x10000).

Produces a single flashable `<board>-<role>-merged.bin` for fresh ESP32 boards:
  0x00000..0x07FFF  ESP-IDF 2nd-stage bootloader (Apache-2.0, espflash v4.6.0)
  0x08000..0x08FFF  MeshCore/Ommesh dual-slot partition table
  0x09000..0x0FFFF  0xFF (clean NVS & erased otadata -> boots ota_0)
  0x10000..         ommesh-fw app image (.bin)
"""
from __future__ import annotations

import argparse
import hashlib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
FACTORY_DIR = ROOT / "tools" / "esp-factory"
BOOT_PREFIX_LEN = 0x9000
APP_OFFSET = 0x10000
ESP_IMAGE_MAGIC = 0xE9
ESP_PART_MAGIC = b"\xAA\x50"
# Classic ESP32 loads its 2nd-stage bootloader from 0x1000 (ESP32-S3/C6 use 0x0).
BOOT_OFFSET = {
    "m5stack-e22": 0x1000,
}
# SHA-256 of tools/esp-factory/<board>.bin: a boot loader is code, its magic number proves nothing
PREFIX_SHA256 = {
    "heltec-paper": "a8a10acf106a80a137881539744fcb38a451fc27ff52353bfe494ebd88205c6f",
    "heltec-v3": "a8a10acf106a80a137881539744fcb38a451fc27ff52353bfe494ebd88205c6f",
    "heltec-v4": "24e54e3ab81db6766047056d48938f54ed243c4e23708e19e7e5e8f4eaa1b0be",
    "heltec-v4-r8": "24e54e3ab81db6766047056d48938f54ed243c4e23708e19e7e5e8f4eaa1b0be",
    "m5stack-e22": "616f3bea2cfe4128345865df1fdec1206a39c0a48d9cb2027374b567754aab7b",
    "t3s3": "df3d349fcedc7fe08a433f7111d6ebaf22b1cd0a425c6fe26a6d470b32b820d3",
    "xiao-c6": "09716f4ce2ac4bdd2614f778824d4143fcfb4bf0d3f5413eabba198f48554803",
}


def load_factory_prefix(board_slug: str) -> bytes:
    prefix_path = FACTORY_DIR / f"{board_slug}.bin"
    if not prefix_path.is_file():
        raise FileNotFoundError(f"ESP factory prefix not found: {prefix_path}")

    prefix = prefix_path.read_bytes()
    if len(prefix) != BOOT_PREFIX_LEN:
        raise ValueError(f"{prefix_path}: expected {BOOT_PREFIX_LEN} bytes, got {len(prefix)}")
    boot_off = BOOT_OFFSET.get(board_slug, 0)
    if prefix[boot_off] != ESP_IMAGE_MAGIC:
        raise ValueError(f"{prefix_path}: invalid bootloader magic 0x{prefix[boot_off]:02X} at 0x{boot_off:X}")
    if prefix[0x8000:0x8002] != ESP_PART_MAGIC:
        raise ValueError(f"{prefix_path}: invalid partition table magic at 0x8000")
    digest = hashlib.sha256(prefix).hexdigest()
    if digest != PREFIX_SHA256.get(board_slug):
        raise ValueError(f"{prefix_path}: SHA-256 {digest} is not the pinned one")
    return prefix


def merge_esp_factory(board_slug: str, app_bin: Path, out_bin: Path) -> Path:
    prefix = load_factory_prefix(board_slug)

    app = app_bin.read_bytes()
    if not app or app[0] != ESP_IMAGE_MAGIC:
        raise ValueError(f"{app_bin}: invalid ESP app magic")

    merged = prefix + (b"\xFF" * (APP_OFFSET - BOOT_PREFIX_LEN)) + app
    out_bin.parent.mkdir(parents=True, exist_ok=True)
    out_bin.write_bytes(merged)
    return out_bin


def main() -> int:
    ap = argparse.ArgumentParser(description="Build merged ESP32 factory image (0x0 bootloader + partitions + 0x10000 app)")
    ap.add_argument("board", help="Canonical board slug (heltec-v4, heltec-v3, heltec-paper, t3s3, xiao-c6)")
    ap.add_argument("app_bin", type=Path, help="Path to app .bin image")
    ap.add_argument("-o", "--out", type=Path, required=True, help="Output merged .bin path")
    args = ap.parse_args()
    out = merge_esp_factory(args.board, args.app_bin, args.out)
    print(f"[OK] Merged {args.board}: {out} ({out.stat().st_size:,} B)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
