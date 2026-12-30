#!/usr/bin/env python3
"""Stage verified ommesh-fw firmware artifacts, signed .mcfw/.mcfd OTA bundles,
ESP32 merged factory images, Nordic DFU zip, manifest.json, SHA256SUMS.txt, and release notes.

All staged release asset names follow the exact canonical contract expected by
fw.ommesh.ru / nw.ommesh.ru (meshmap/src/core/releases.ts & web/flash.js) and ota-app.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import datetime as dt
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import esp_factory  # noqa: E402
import toolchain  # noqa: E402

INSTALLERS = ("promicro", "t-echo")

BOARD_LABELS = {
    "promicro": "ProMicro / Faketec (nRF52840)",
    "t-echo": "LilyGO T-Echo (nRF52840)",
    "t114": "Heltec T114 (nRF52840)",
    "t096": "Heltec Mesh Node T096 (nRF52840)",
    "mesh-pocket": "Heltec Mesh Pocket (nRF52840)",
    "xiao-c6": "Seeed XIAO ESP32-C6 + LR2021",
    "heltec-v4": "Heltec WiFi LoRa 32 V4 (ESP32-S3)",
    "heltec-v4-r8": "Heltec WiFi LoRa 32 V4 R8 (ESP32-S3R8)",
    "heltec-v3": "Heltec WiFi LoRa 32 V3 (ESP32-S3)",
    "heltec-paper": "Heltec Wireless Paper (ESP32-S3)",
    "t3s3": "LilyGO T3-S3 (ESP32-S3)",
    "m5stack-e22": "M5Stack Core Basic + E22 (ESP32)",
}

# Exact canonical board slugs expected by fw.ommesh.ru, nw.ommesh.ru, ota-app & ota-sign.
OTA_SIGN_BOARDS = {
    "heltec-v4": "heltec-v4",
    "heltec-v4-r8": "heltec-v4-r8",
    "heltec-v3": "heltec-v3",
    "xiao-c6": "xiao-c6",
    "t-echo": "t-echo",
    "promicro": "promicro",
    "heltec-paper": "heltec-paper",
    "t114": "heltec-t114",
    "t3s3": "t3s3",
    "t096": "heltec-t096",
    "mesh-pocket": "heltec-mesh-pocket",
    "m5stack-e22": "m5stack-e22",
}

INPLACE_NRF_BOARDS = {"promicro", "t114", "t096", "mesh-pocket"}
LORA_LIMIT_DEFAULT = 163840
LORA_LIMIT_T096 = (200704 // 3) * 2  # 133,802 B (2/3 of 196 KiB staging)


def _ota_sign_cmd(explicit: Path | None) -> list[str]:
    if explicit is not None:
        if not explicit.exists():
            raise FileNotFoundError(f"ota-sign binary not found: {explicit}")
        if explicit.suffix.lower() == ".py":
            return [sys.executable, str(explicit)]
        return [str(explicit)]
    return [sys.executable, str(ROOT / "tools" / "ota_sign.py")]


def _key_args(key_path: Path | None, env_var: str) -> list[str]:
    if key_path is not None:
        return ["--key", str(key_path)]
    if os.environ.get(env_var, "").strip():
        return ["--key-env", env_var]
    raise RuntimeError(f"Signing key missing: pass --root-key/--owner-key or set {env_var}")


def _fingerprint(sign_cmd: list[str], key_path: Path | None, env_var: str) -> tuple[str, str]:
    res = subprocess.run(
        [*sign_cmd, "fingerprint", *_key_args(key_path, env_var)],
        capture_output=True, text=True, check=True,
    )
    fps = [line.split()[-1] for line in res.stdout.splitlines() if "fingerprint" in line]
    if not fps or len(fps[0]) != 64:
        raise RuntimeError(f"Unexpected ota-sign fingerprint output: {res.stdout!r}")
    return fps[0].lower(), res.stdout


def _extract_base_label(path: Path, ota_stem: str) -> str:
    m = re.search(r"-(r\d+)\.(?:mcfw|bin)$", path.name)
    if m:
        return m.group(1)
    s = path.stem
    if s.startswith(ota_stem + "-"):
        s = s[len(ota_stem) + 1 :]
    return re.sub(r"[^A-Za-z0-9._-]+", "_", s) or "base"


def _find_base_files(base_dirs: list[Path], ota_board: str, role: str) -> list[tuple[str, Path]]:
    ota_stem = f"{ota_board}-{role}"
    found: list[tuple[str, Path]] = []
    seen_labels: set[str] = set()
    for bdir in base_dirs:
        if not bdir.exists():
            continue
        matches = sorted(
            [p for p in bdir.rglob(f"{ota_stem}-*.mcfw")]
            + [
                p for p in bdir.rglob(f"{ota_stem}-*.bin")
                if not p.name.endswith("-merged.bin") and not p.name.endswith("-installer.bin")
            ],
            key=lambda p: (0 if p.suffix == ".mcfw" else 1, p.name),
        )
        for p in matches:
            lbl = _extract_base_label(p, ota_stem)
            if lbl not in seen_labels:
                seen_labels.add(lbl)
                found.append((lbl, p))
    return found


def _mcfd_patch_info(mcfd_path: Path, base_path: Path) -> tuple[int, int, int | None]:
    """Return (new_img_len, zpatch_len, base_counter_or_None) from signed .mcfd / base files."""
    import ota_sign
    raw = mcfd_path.read_bytes()
    env, env_len = ota_sign.Envelope.parse(raw)
    zpatch_len = max(0, len(raw) - (env_len + 36))
    base_counter = None
    if base_path.suffix.lower() == ".mcfw":
        try:
            benv, _ = ota_sign._open_mcfw(base_path)
            base_counter = benv.manifest.counter
        except Exception:
            base_counter = None
    return env.manifest.image_len, zpatch_len, base_counter


def _build_one_delta(
    sign_cmd: list[str],
    base_lbl: str,
    base_path: Path,
    mcfw_path: Path,
    mcfd_path: Path,
    root_fp: str,
    owner_fp: str,
    lora_limit: int,
    board: str = "",
    role: str = "",
) -> dict:
    subprocess.run(
        [*sign_cmd, "delta", str(base_path), str(mcfw_path), "-o", str(mcfd_path)],
        capture_output=True, text=True, check=True,
    )
    dvcmd = [*sign_cmd, "verify", str(mcfd_path), "--root", root_fp, "--base", str(base_path)]
    if owner_fp:
        dvcmd += ["--owner", owner_fp]
    subprocess.run(dvcmd, capture_output=True, text=True, check=True)
    dsize = mcfd_path.stat().st_size
    fits_staging = True
    stage_need = 0
    stage_cap = 0
    if board in INPLACE_NRF_BOARDS:
        new_img_len, zpatch_len, base_ctr = _mcfd_patch_info(mcfd_path, base_path)
        cap_override = (
            toolchain.NRF_T096_LEGACY_STAGE_CAP
            if (board == "t096" and role == "companion" and base_ctr is not None and base_ctr <= 363)
            else None
        )
        fits_staging, stage_need, stage_cap = toolchain.check_nrf_delta_fits(
            board, role, new_img_len, zpatch_len, stage_cap=cap_override
        )
    return {
        "base": base_lbl,
        "base_file": base_path.name,
        "file": mcfd_path.name,
        "size": dsize,
        "fits_staging": fits_staging,
        "stage_need": stage_need,
        "stage_cap": stage_cap,
        "fits_lora_auto": (dsize <= lora_limit) and fits_staging,
    }


def _stage_signed_ota(
    dist_dir: Path,
    out_dir: Path,
    sign_cmd: list[str],
    version: str,
    counter: int,
    channel: str,
    root_key: Path | None,
    owner_key: Path | None,
    expected_root: str,
    allow_any_root: bool,
    base_dirs: list[Path],
    jobs: int,
) -> tuple[list[Path], list[dict], str, str]:
    if counter <= 0:
        raise ValueError("--counter must be > 0 when signing .mcfw releases")

    root_fp, root_txt = _fingerprint(sign_cmd, root_key, "MCFW_ROOT_KEY")
    if not allow_any_root and expected_root and root_fp != expected_root.lower():
        raise RuntimeError(
            f"Root key fingerprint mismatch: got {root_fp}, expected {expected_root.lower()} "
            "(pass --allow-any-root only for non-production tests)"
        )

    has_owner = owner_key is not None or bool(os.environ.get("MCFW_OWNER_KEY", "").strip())
    owner_fp = ""
    if has_owner:
        owner_fp, _ = _fingerprint(sign_cmd, owner_key, "MCFW_OWNER_KEY")

    staged_ota: list[Path] = []
    root_txt_path = out_dir / "root.txt"
    root_txt_path.write_text(root_txt, encoding="utf-8", newline="\n")
    staged_ota.append(root_txt_path)

    rows: list[dict] = []
    delta_jobs: list[tuple[int, str, Path, Path, Path, int, str, str]] = []

    for board, cfg in toolchain.BOARDS.items():
        ota_board = OTA_SIGN_BOARDS[board]
        lora_limit = LORA_LIMIT_T096 if board in ("t096", "mesh-pocket") else LORA_LIMIT_DEFAULT
        if board in INPLACE_NRF_BOARDS:
            ota_mode = "in-place delta (.mcfd) + SRAM updater"
        elif board == "t-echo":
            ota_mode = "QSPI swap + 3-boot auto-rollback"
        else:
            ota_mode = "dual-slot + 3-boot auto-rollback"

        for role in cfg["roles"]:
            src_bin = dist_dir / f"{board}-{role}.bin"
            mcfw_name = f"{ota_board}-{role}-{version}-r{counter}.mcfw"
            mcfw_path = out_dir / mcfw_name

            bcmd = [
                *sign_cmd, "bundle", str(src_bin),
                "--board", ota_board, "--role", role,
                "--counter", str(counter), "--version", version,
                "--channel", channel, "-o", str(mcfw_path),
            ]
            subprocess.run(bcmd, capture_output=True, text=True, check=True)
            subprocess.run(
                [*sign_cmd, "sign", str(mcfw_path), *_key_args(root_key, "MCFW_ROOT_KEY")],
                capture_output=True, text=True, check=True,
            )
            if has_owner:
                subprocess.run(
                    [*sign_cmd, "sign", str(mcfw_path), *_key_args(owner_key, "MCFW_OWNER_KEY")],
                    capture_output=True, text=True, check=True,
                )

            vcmd = [*sign_cmd, "verify", str(mcfw_path), "--root", root_fp]
            if has_owner:
                vcmd += ["--owner", owner_fp]
            subprocess.run(vcmd, capture_output=True, text=True, check=True)
            staged_ota.append(mcfw_path)

            row_idx = len(rows)
            rows.append({
                "board": board,
                "ota_board": ota_board,
                "role": role,
                "mcfw": mcfw_name,
                "mcfw_size": mcfw_path.stat().st_size,
                "lora_limit": lora_limit,
                "ota_mode": ota_mode,
                "deltas": [],
            })

            for base_lbl, base_path in _find_base_files(base_dirs, ota_board, role):
                mcfd_name = f"{ota_board}-{role}-{version}-r{counter}.from-{base_lbl}.mcfd"
                mcfd_path = out_dir / mcfd_name
                delta_jobs.append((row_idx, base_lbl, base_path, mcfw_path, mcfd_path, lora_limit, board, role))

    if delta_jobs:
        with ThreadPoolExecutor(max_workers=max(1, jobs)) as pool:
            futs = {
                pool.submit(
                    _build_one_delta, sign_cmd, base_lbl, base_path, mcfw_path, mcfd_path,
                    root_fp, owner_fp, lora_limit, board, role,
                ): (row_idx, mcfd_path)
                for (row_idx, base_lbl, base_path, mcfw_path, mcfd_path, lora_limit, board, role) in delta_jobs
            }
            for fut in as_completed(futs):
                row_idx, mcfd_path = futs[fut]
                dinfo = fut.result()
                rows[row_idx]["deltas"].append(dinfo)
                staged_ota.append(mcfd_path)
        for r in rows:
            r["deltas"].sort(key=lambda d: d["base"])

    delta_lines = [
        f"### Подписанные OTA-пакеты и дельты (`{version}` `r{counter}`, канал `{channel}`)",
        "",
        f"- **Корневой ключ (`fw.root`):** `{root_fp}`",
        f"- **Ключ владельца (`ota.owner`):** `{owner_fp}`" if owner_fp else "- **Ключ владельца:** не задан (подпись только корневым ключом)",
        "",
        "| Цель | `.mcfw` | Дельты `.mcfd` | Режим OTA |",
        "|---|---:|---|---|",
    ]
    staging_failures: list[str] = []
    for r in rows:
        target = f"`{r['ota_board']}-{r['role']}`"
        mcfw_s = f"{r['mcfw_size'] / 1024:.1f} KiB"
        if r["deltas"]:
            dparts = []
            for d in r["deltas"]:
                if not d.get("fits_staging", True):
                    flag = f"OVER staging ({d['stage_need'] // 1024}K/{d['stage_cap'] // 1024}K)"
                elif d["fits_lora_auto"]:
                    flag = "OK LoRa"
                else:
                    flag = "OVER LoRa limit"
                dparts.append(f"`{d['base']}`: {d['size'] / 1024:.1f} KiB ({flag})")
            delta_s = "<br>".join(dparts)
            if r["board"] in INPLACE_NRF_BOARDS and not any(d.get("fits_staging", True) for d in r["deltas"]):
                staging_failures.append(f"{r['ota_board']}-{r['role']}: {delta_s}")
        else:
            delta_s = "—"
        delta_lines.append(f"| {target} | {mcfw_s} | {delta_s} | {r['ota_mode']} |")
    delta_lines.append("")
    deltas_md = out_dir / "DELTAS.md"
    deltas_md.write_text("\n".join(delta_lines), encoding="utf-8", newline="\n")
    staged_ota.append(deltas_md)
    if staging_failures:
        raise RuntimeError(
            "In-place nRF52840 OTA staging overflow — no published delta fits:\n  "
            + "\n  ".join(staging_failures)
        )

    return staged_ota, rows, root_fp, owner_fp


def _git(*args: str) -> str:
    try:
        res = subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True, check=True)
        return res.stdout.strip()
    except Exception:
        return ""


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def _collect_expected_files(dist_dir: Path):
    """Return list of (src_path, canonical_dst_name) for release files, plus debug .elf paths."""
    release_items: list[tuple[Path, str]] = []
    elf_files: list[Path] = []
    missing: list[str] = []

    for board, cfg in toolchain.BOARDS.items():
        ota_board = OTA_SIGN_BOARDS[board]
        for role in cfg["roles"]:
            stem = f"{board}-{role}"
            canon_stem = f"{ota_board}-{role}"
            elf = dist_dir / f"{stem}.elf"
            if elf.exists():
                elf_files.append(elf)
            else:
                missing.append(elf.name)

            exts = (".uf2", ".bin") if cfg["pkg"] == "uf2" else (".bin",)
            for ext in exts:
                p = dist_dir / f"{stem}{ext}"
                if p.exists():
                    release_items.append((p, f"{canon_stem}{ext}"))
                else:
                    missing.append(p.name)

            if board == "promicro" and role == "companion":
                zp = dist_dir / f"{stem}.zip"
                if zp.exists():
                    release_items.append((zp, f"{canon_stem}.zip"))

    for inst in INSTALLERS:
        stem = f"{inst}-installer"
        bin_p = dist_dir / f"{stem}.bin"
        elf_p = dist_dir / f"{stem}.elf"
        if bin_p.exists():
            release_items.append((bin_p, bin_p.name))
        else:
            missing.append(bin_p.name)
        if elf_p.exists():
            elf_files.append(elf_p)
        else:
            missing.append(elf_p.name)

    if missing:
        raise FileNotFoundError(f"Missing expected build outputs in {dist_dir}: {', '.join(missing)}")
    return release_items, elf_files


def _build_notes(
    tag: str,
    version: str,
    counter: int,
    channel: str,
    commit: str,
    ref_name: str,
    custom_notes: str,
    out_dir: Path,
    report: dict | None,
    root_fp: str,
    unchanged: list[str],
) -> str:
    now_utc = dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%d %H:%M UTC")
    lines: list[str] = []
    lines.append(f"## ommesh-fw `{version}` (`{tag}`)")
    lines.append("")
    meta_parts = [f"**Commit:** `{commit or 'unknown'}`"]
    if counter > 0:
        meta_parts.append(f"**Сборка:** `#{counter}` (`{channel}`)")
    if ref_name:
        meta_parts.append(f"**Ref:** `{ref_name}`")
    meta_parts.append(f"**Собрано:** {now_utc}")
    lines.append(" • ".join(meta_parts))

    if report:
        badges = []
        purity = report.get("purity")
        if purity:
            badges.append(
                f"Freestanding C + ASM: `{purity.get('asm_files', 0)}` `.S` + `{purity.get('c_files', 0)}` `.c`, `0` SDK/blobs"
            )
        qemu = report.get("qemu")
        if qemu:
            badges.append(
                f"QEMU: `{qemu['suites']}/{qemu['suites']}` PASS (`{qemu['total_checks']}` проверок)"
            )
        if badges:
            lines.append("")
            lines.append("> " + " | ".join(badges))

    if custom_notes.strip():
        lines.append("")
        lines.append("### Заметки к выпуску")
        lines.append("")
        lines.append(custom_notes.strip())

    lines.append("")
    lines.append("### Как установить на устройство")
    lines.append("")
    lines.append("1. **Из браузера ([fw.ommesh.ru](https://fw.ommesh.ru))** — выберите плату, роль и нажмите «Прошить» (Web Serial для ESP32 / Pro Micro, готовый `.uf2` для остальных nRF52840).")
    lines.append("2. **ESP32-S3 / ESP32-C6 через USB (`esptool` или `tools/ommesh_flash.py`):**")
    lines.append("   - **Чистая установка (с разметкой):** `esptool --chip <esp32s3|esp32c6> write-flash 0x0 <board>-<role>-merged.bin`")
    lines.append("   - **Обновление с сохранением ключа и настроек:** `esptool --chip <esp32s3|esp32c6> write-flash 0x10000 <board>-<role>.bin`")
    lines.append("3. **nRF52840 (`promicro`, `t-echo`, `heltec-t114`, `heltec-t096`, `heltec-mesh-pocket`):**")
    lines.append("   - Переведите плату в UF2-загрузчик (двойное нажатие `RST` или `1200-baud touch`) и скопируйте `<board>-<role>.uf2` на USB-диск.")
    lines.append("   - Для `promicro-companion` также приложен пакет Serial DFU `promicro-companion.zip`.")
    if root_fp:
        lines.append(f"4. **OTA (Wi-Fi / BLE / LoRa / USB):** подписано корневым ключом `{root_fp}` (`set fw.root {root_fp}`).")
    lines.append("5. Контрольные суммы всех файлов — в `SHA256SUMS.txt`, матрица совместимости протокола — в `compat.json`.")

    if unchanged:
        lines.append("")
        lines.append(f"_Без изменений кода относительно прошлого выпуска: {', '.join(unchanged)}._")

    lines.append("")
    lines.append("### Состав сборки")
    lines.append("")
    lines.append("| Плата | Цель | Файлы | `.text` | `.bss` | Статус |")
    lines.append("|---|---|---|---:|---:|---|")

    bin_stats = {}
    if report:
        for entry in report.get("binaries", []):
            bin_stats[entry["image"]] = entry

    for board, cfg in toolchain.BOARDS.items():
        label = BOARD_LABELS.get(board, board)
        ota_board = OTA_SIGN_BOARDS[board]
        for role in cfg["roles"]:
            stem = f"{board}-{role}"
            canon = f"{ota_board}-{role}"
            files_desc = []
            cand_names = (
                [f"{canon}.uf2", f"{canon}.zip", f"{canon}.bin"]
                if cfg["pkg"] == "uf2"
                else [f"{canon}-merged.bin", f"{canon}.bin"]
            )
            for fname in cand_names:
                f = out_dir / fname
                if f.exists():
                    files_desc.append(f"`{f.name}` ({f.stat().st_size / 1024:.1f} KiB)")
            st = bin_stats.get(stem)
            text_s = f"{st['text']:,} B" if st else "—"
            bss_s = f"{st['bss']:,} B" if st else "—"
            status_s = st["status"] if st else "OK"
            lines.append(f"| {label} | `{canon}` | {', '.join(files_desc)} | {text_s} | {bss_s} | {status_s} |")

    for inst in INSTALLERS:
        stem = f"{inst}-installer"
        f = out_dir / f"{stem}.bin"
        label = f"{BOARD_LABELS.get(inst, inst)} installer"
        fdesc = f"`{f.name}` ({f.stat().st_size:,} B)" if f.exists() else "—"
        st = bin_stats.get(stem)
        text_s = f"{st['text']:,} B" if st else "—"
        bss_s = f"{st['bss']:,} B" if st else "—"
        status_s = st["status"] if st else "OK"
        lines.append(f"| {label} | `{stem}` | {fdesc} | {text_s} | {bss_s} | {status_s} |")

    recent = _git("log", "-n", "10", "--pretty=format:- `%h` %s")
    if recent:
        lines.append("")
        lines.append("### Последние изменения")
        lines.append("")
        lines.append(recent)

    lines.append("")
    return "\n".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser(description="Package verified ommesh-fw firmware files for release")
    ap.add_argument("--dist", type=Path, default=ROOT / "dist", help="Directory with built firmware files")
    ap.add_argument("--out", type=Path, required=True, help="Output directory for release assets")
    ap.add_argument("--elf-out", type=Path, help="Optional output directory for debug .elf files")
    ap.add_argument("--report", type=Path, help="Optional JSON report from tools/verify_all.py --json-out")
    ap.add_argument("--notes-out", type=Path, help="Optional Markdown file for release notes / CI summary")
    ap.add_argument("--tag", default="latest-test", help="Release tag (e.g. v2-dev.1-r301)")
    ap.add_argument("--version", default="", help="Human version string (default: --tag without leading 'v')")
    ap.add_argument("--commit", default="", help="Git commit short SHA (defaults to git rev-parse --short HEAD)")
    ap.add_argument("--ref-name", default="", help="Git branch or tag name")
    ap.add_argument("--custom-notes", default="", help="Optional extra release notes")
    ap.add_argument("--content-file", type=Path, default=None, help="Optional content.txt to include in release")
    ap.add_argument("--unchanged-file", type=Path, default=None, help="Optional list of unchanged board-role stems")
    ap.add_argument("--no-merged", action="store_true", help="Skip building ESP32 *-merged.bin factory images")
    ap.add_argument("--sign", action="store_true", help="Bundle & sign .mcfw (and .mcfd deltas)")
    ap.add_argument("--ota-sign", type=Path, default=None, help="Override signer binary (default: tools/ota_sign.py)")
    ap.add_argument("--counter", type=int, default=None, help="MCFW_COUNTER release number (default: env MCFW_COUNTER)")
    ap.add_argument("--channel", choices=("dev", "stable"), default="dev", help="MCFW release channel (default: dev)")
    ap.add_argument("--root-key", type=Path, default=None, help="Ed25519 root key file (or set MCFW_ROOT_KEY env)")
    ap.add_argument("--owner-key", type=Path, default=None, help="Optional owner co-signing key file (or MCFW_OWNER_KEY)")
    ap.add_argument("--expected-root", default=toolchain.DEFAULT_RELEASE_ROOT, help="Expected 64-hex root fingerprint")
    ap.add_argument("--allow-any-root", action="store_true", help="Skip expected-root fingerprint check (testing only)")
    ap.add_argument("--base-dir", type=Path, action="append", default=[], help="Dir with base .mcfw/.bin for .mcfd deltas")
    ap.add_argument("-j", "--jobs", type=int, default=min(6, os.cpu_count() or 2), help="Parallel delta workers")
    args = ap.parse_args()

    version = args.version.strip() or args.tag.lstrip("v")
    counter = args.counter if args.counter is not None else int(os.environ.get("MCFW_COUNTER", "0") or "0")

    release_items, elf_files = _collect_expected_files(args.dist)

    if args.out.exists():
        shutil.rmtree(args.out)
    args.out.mkdir(parents=True, exist_ok=True)

    staged: list[Path] = []
    for src, dst_name in sorted(release_items, key=lambda x: x[1]):
        dst = args.out / dst_name
        shutil.copy2(src, dst)
        staged.append(dst)

    # Build ESP32-S3 / ESP32-C6 factory merged images (0x0 bootloader + 0x8000 partitions + 0x10000 app)
    if not args.no_merged:
        for board, cfg in toolchain.BOARDS.items():
            if cfg["pkg"] == "uf2":
                continue
            ota_board = OTA_SIGN_BOARDS[board]
            for role in cfg["roles"]:
                app_bin = args.dist / f"{board}-{role}.bin"
                merged_path = args.out / f"{ota_board}-{role}-merged.bin"
                esp_factory.merge_esp_factory(ota_board, app_bin, merged_path)
                staged.append(merged_path)

    # Copy compat.json & optional content.txt
    compat_src = ROOT / "compat.json"
    if compat_src.is_file():
        compat_dst = args.out / "compat.json"
        shutil.copy2(compat_src, compat_dst)
        staged.append(compat_dst)
    if args.content_file and args.content_file.is_file():
        content_dst = args.out / "content.txt"
        shutil.copy2(args.content_file, content_dst)
        staged.append(content_dst)

    ota_rows: list[dict] = []
    root_fp = ""
    owner_fp = ""
    if args.sign:
        sign_cmd = _ota_sign_cmd(args.ota_sign)
        signed_files, ota_rows, root_fp, owner_fp = _stage_signed_ota(
            dist_dir=args.dist,
            out_dir=args.out,
            sign_cmd=sign_cmd,
            version=version,
            counter=counter,
            channel=args.channel,
            root_key=args.root_key,
            owner_key=args.owner_key,
            expected_root=args.expected_root,
            allow_any_root=args.allow_any_root,
            base_dirs=args.base_dir,
            jobs=args.jobs,
        )
        staged.extend(signed_files)

    # Write unified release manifest.json
    ota_by_key = {(r["ota_board"], r["role"]): r for r in ota_rows}
    manifest_targets = []
    for board, cfg in toolchain.BOARDS.items():
        ota_board = OTA_SIGN_BOARDS[board]
        for role in cfg["roles"]:
            canon = f"{ota_board}-{role}"
            t_files: dict[str, dict] = {}
            for key, fname in (
                ("app_bin", f"{canon}.bin"),
                ("merged_bin", f"{canon}-merged.bin"),
                ("uf2", f"{canon}.uf2"),
                ("dfu_zip", f"{canon}.zip"),
            ):
                p = args.out / fname
                if p.is_file():
                    t_files[key] = {"file": p.name, "size": p.stat().st_size, "sha256": _sha256_file(p)}
            ota_entry = ota_by_key.get((ota_board, role))
            if ota_entry:
                mp = args.out / ota_entry["mcfw"]
                t_files["mcfw"] = {"file": mp.name, "size": mp.stat().st_size, "sha256": _sha256_file(mp)}
            manifest_targets.append({
                "board": ota_board,
                "local_board": board,
                "label": BOARD_LABELS.get(board, ota_board),
                "arch": cfg["arch"],
                "mcu": cfg["mcu"],
                "radio": cfg["radio"],
                "role": role,
                "files": t_files,
                "deltas": ota_entry["deltas"] if ota_entry else [],
            })

    commit = args.commit or _git("rev-parse", "--short", "HEAD")
    ref_name = args.ref_name or _git("rev-parse", "--abbrev-ref", "HEAD")
    manifest = {
        "firmware": "ommesh-fw",
        "tag": args.tag,
        "version": version,
        "counter": counter,
        "channel": args.channel,
        "commit": commit,
        "built_utc": dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "root_fingerprint": root_fp or None,
        "owner_fingerprint": owner_fp or None,
        "targets": manifest_targets,
    }
    manifest_path = args.out / "manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8", newline="\n")
    staged.append(manifest_path)

    staged = sorted(set(staged), key=lambda p: p.name)

    if args.elf_out:
        if args.elf_out.exists():
            shutil.rmtree(args.elf_out)
        args.elf_out.mkdir(parents=True, exist_ok=True)
        for src in sorted(elf_files, key=lambda p: p.name):
            shutil.copy2(src, args.elf_out / src.name)

    checksum_lines = [f"{_sha256_file(p)}  {p.name}" for p in staged]
    checksums_path = args.out / "SHA256SUMS.txt"
    checksums_path.write_text("\n".join(checksum_lines) + "\n", encoding="utf-8", newline="\n")

    report = json.loads(args.report.read_text(encoding="utf-8")) if args.report and args.report.exists() else None
    unchanged: list[str] = []
    if args.unchanged_file and args.unchanged_file.is_file():
        unchanged = [ln.strip() for ln in args.unchanged_file.read_text(encoding="utf-8").splitlines() if ln.strip()]

    notes = _build_notes(
        args.tag, version, counter, args.channel, commit, ref_name,
        args.custom_notes, args.out, report, root_fp, unchanged,
    )
    if ota_rows and (args.out / "DELTAS.md").exists():
        notes = notes + "\n" + (args.out / "DELTAS.md").read_text(encoding="utf-8")

    if args.notes_out:
        args.notes_out.parent.mkdir(parents=True, exist_ok=True)
        args.notes_out.write_text(notes, encoding="utf-8", newline="\n")

    print(f"[OK] Staged {len(staged)} firmware/OTA files + SHA256SUMS.txt -> {args.out}")
    if ota_rows:
        n_mcfd = sum(len(r["deltas"]) for r in ota_rows)
        print(f"[OK] Signed {len(ota_rows)} .mcfw bundles + {n_mcfd} verified .mcfd deltas")
    if args.elf_out:
        print(f"[OK] Staged {len(elf_files)} debug ELF files -> {args.elf_out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
