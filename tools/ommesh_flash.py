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
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request
from pathlib import Path

DEFAULT_REPO = "cm4ker/ommesh-fw"
UF2_VOLUME_HINTS = ("TECHOBOOT", "PROMICRO", "NICENANO", "HT-N5262", "HT-N5262G", "NRF52BOOT", "FTHR840BOOT")

BOARDS: dict[str, dict] = {
    "heltec-v4":          {"kind": "esp", "chip": "esp32s3", "roles": ("repeater", "companion")},
    "heltec-v3":          {"kind": "esp", "chip": "esp32s3", "roles": ("repeater", "companion")},
    "heltec-paper":       {"kind": "esp", "chip": "esp32s3", "roles": ("repeater", "companion")},
    "t3s3":               {"kind": "esp", "chip": "esp32s3", "roles": ("repeater", "companion")},
    "xiao-c6":            {"kind": "esp", "chip": "esp32c6", "roles": ("repeater", "companion")},
    "t-echo":             {"kind": "uf2", "chip": "nrf52840", "roles": ("repeater", "companion")},
    "promicro":           {"kind": "uf2", "chip": "nrf52840", "roles": ("repeater", "companion")},
    "heltec-t114":        {"kind": "uf2", "chip": "nrf52840", "roles": ("repeater", "companion")},
    "heltec-t096":        {"kind": "uf2", "chip": "nrf52840", "roles": ("companion",)},
    "heltec-mesh-pocket": {"kind": "uf2", "chip": "nrf52840", "roles": ("companion",)},
}

BOARD_ALIASES = {
    "t114": "heltec-t114",
    "t096": "heltec-t096",
    "mesh-pocket": "heltec-mesh-pocket",
}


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
    rels = _http_json(f"https://api.github.com/repos/{repo}/releases?per_page=20")
    return [r for r in rels if not r.get("draft")]


def _pick_release(repo: str, channel: str, tag: str | None) -> dict:
    rels = _fetch_releases(repo)
    if not rels:
        raise RuntimeError(f"No published releases found in {repo}")
    if tag:
        for r in rels:
            if r["tag_name"] == tag:
                return r
        raise RuntimeError(f"Release tag '{tag}' not found in {repo}")
    if channel == "stable":
        for r in rels:
            if not r.get("prerelease"):
                return r
        raise RuntimeError(f"No stable release found in {repo} (use --channel dev)")
    return rels[0]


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

    rel = _pick_release(args.repo, args.channel, args.tag)
    tag = rel["tag_name"]
    assets = {a["name"]: a["browser_download_url"] for a in rel.get("assets", [])}
    print(f"[INFO] Selected release: {tag} ({rel.get('name') or ''})")

    if cfg["kind"] == "esp":
        fname = f"{board}-{args.role}-merged.bin" if args.mode == "merged" else f"{board}-{args.role}.bin"
        offset = "0x0" if args.mode == "merged" else "0x10000"
    else:
        fname = f"{board}-{args.role}.uf2"
        offset = None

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
            if args.erase:
                print("[INFO] Erasing entire ESP32 flash...")
                subprocess.run([*base_cmd, "erase_flash"], check=True)
            print(f"[INFO] Flashing {fname} to {offset}...")
            subprocess.run([*base_cmd, "--baud", str(args.baud), "write_flash", offset, str(fw_path)], check=True)
            print("[OK] ESP32 flash complete!")
            return 0

        # nRF52840 UF2 flow
        drive = Path(args.drive) if args.drive else None
        if drive is None:
            drives = _find_uf2_drives()
            if not drives and args.port:
                _touch_1200_baud(args.port)
                deadline = time.time() + 15.0
                while time.time() < deadline:
                    drives = _find_uf2_drives()
                    if drives:
                        break
                    time.sleep(0.5)
            if not drives:
                raise RuntimeError(
                    "No UF2 bootloader drive detected. Double-tap RST on the board (or pass --port for 1200-baud touch) and retry."
                )
            drive = drives[0]
        dst_uf2 = drive / fname
        print(f"[INFO] Copying {fname} -> {dst_uf2} ...")
        shutil.copyfile(fw_path, dst_uf2)
        print("[OK] UF2 copied! The board will reboot automatically.")
        return 0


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
    p.add_argument("--channel", choices=("stable", "dev"), default="stable")
    p.add_argument("--tag", default=None, help="Explicit GitHub release tag")
    p.add_argument("--port", default=None, help="Serial port (ESP32 esptool or nRF52 1200-baud touch)")
    p.add_argument("--drive", default=None, help="Explicit UF2 mount path (nRF52840)")
    p.add_argument("--mode", choices=("merged", "app"), default="merged",
                   help="ESP32 mode: 'merged' (0x0 fresh install) or 'app' (0x10000 keep keys/settings)")
    p.add_argument("--erase", action="store_true", help="Erase entire ESP32 flash before writing")
    p.add_argument("--baud", type=int, default=921600, help="ESP32 flash baud rate (default 921600)")
    p.add_argument("--download-only", default=None, help="Save verified firmware to path without flashing")

    p = sub.add_parser("ota", help="Upload signed .mcfw/.mcfd to a node over Wi-Fi HTTP OTA")
    p.add_argument("--wifi", required=True, help="Node IP or URL (e.g. 192.168.4.1)")
    p.add_argument("--code", default="", help="6-digit OTA code printed by `start ota`")
    p.add_argument("file", type=Path, help="Path to .mcfw or .mcfd file")

    args = ap.parse_args()
    return {"list": cmd_list, "releases": cmd_releases, "install": cmd_install, "ota": cmd_ota}[args.cmd](args)


if __name__ == "__main__":
    raise SystemExit(main())
