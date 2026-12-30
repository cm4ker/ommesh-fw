#!/usr/bin/env python3
"""CI release operations for ommesh-fw (content hashes, counter guard, base fetch,
PR delta-report, and manual dev->stable promotion).

All commands work cleanly both in GitHub Actions (using `gh` CLI) and locally.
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
import struct
import subprocess
import sys
import tempfile
import time
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import elf2uf2  # noqa: E402
import esp_factory  # noqa: E402
import ota_sign  # noqa: E402
import package_release  # noqa: E402
import toolchain  # noqa: E402

COUNTER_TAG_RE = re.compile(r"(?:-r(\d+)|^[DSv]?(\d+))$")


def _parse_tag_counter(tag: str) -> int | None:
    m = COUNTER_TAG_RE.search(tag)
    if not m:
        return None
    raw = m.group(1) or m.group(2)
    return int(raw) if raw else None


def _sha256_file(p: Path) -> str:
    h = hashlib.sha256()
    with p.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def _gh_json(args: list[str], repo: str | None = None) -> object:
    cmd = ["gh", *args]
    if repo:
        cmd += ["-R", repo]
    res = subprocess.run(cmd, capture_output=True, text=True, check=True)
    return json.loads(res.stdout)


def _gh_download_retry(tag: str, pattern: str, out_dir: Path, repo: str | None = None) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    cmd = ["gh", "release", "download", tag, "-p", pattern, "-D", str(out_dir), "--clobber"]
    if repo:
        cmd += ["-R", repo]
    for attempt in range(1, 5):
        res = subprocess.run(cmd, capture_output=True, text=True)
        if res.returncode == 0:
            return
        print(f"::warning::gh release download {tag} {pattern} failed (try {attempt}): {res.stderr.strip()}", file=sys.stderr)
        time.sleep(attempt * 5)
    subprocess.run(cmd, check=True)


def _list_signed_releases(repo: str | None, limit: int = 30, strict: bool = False) -> list[dict]:
    try:
        rels = _gh_json(
            ["release", "list", "--limit", str(limit), "--exclude-drafts", "--json", "tagName,isPrerelease,publishedAt"],
            repo=repo,
        )
    except Exception as e:
        if strict:
            raise RuntimeError(f"Could not list published releases ({e}); refusing to continue without the counter guard") from e
        print(f"::warning::Could not list releases: {e}", file=sys.stderr)
        return []
    out = []
    for r in rels:
        ctr = _parse_tag_counter(r["tagName"])
        if ctr is not None:
            r["counter"] = ctr
            out.append(r)
    return out


# =============================================================================
# 1. content-build: deterministic content.txt (MCFW_COUNTER=0, fixed version/commit)
# =============================================================================
def cmd_content_build(args: argparse.Namespace) -> int:
    out_dir: Path = args.out
    if out_dir.exists():
        shutil.rmtree(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    env = {
        **os.environ,
        "MCFW_COUNTER": "0",
        "MCFW_VERSION": "0",
        "MCFW_ROOT": args.root,
        "OMMESH_BUILD_COMMIT": "content",
    }
    if args.no_cache:
        env["MESHCORE_NO_CACHE"] = "1"

    tasks = [(b, r) for b, cfg in toolchain.BOARDS.items() for r in cfg["roles"]]
    # Pre-build t-echo installer once to avoid race conditions
    toolchain.build_installer("t-echo", quiet=True)

    def _build_one(board: str, role: str) -> tuple[str, str]:
        cmd = [
            sys.executable, str(ROOT / "tools" / "toolchain.py"),
            *(["--no-cache"] if args.no_cache else []),
            "build", "--board", board, "--role", role,
            "--version", "0", "--counter", "0", "--root", args.root,
            "--dist-dir", str(out_dir),
        ]
        res = subprocess.run(cmd, env=env, capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError(f"Content build failed for {board}-{role}:\n{res.stdout}\n{res.stderr}")
        bin_p = out_dir / f"{board}-{role}.bin"
        canon = f"{package_release.OTA_SIGN_BOARDS[board]}-{role}"
        return canon, _sha256_file(bin_p)

    hashes: list[tuple[str, str]] = []
    with ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        futs = [pool.submit(_build_one, b, r) for b, r in tasks]
        for fut in as_completed(futs):
            hashes.append(fut.result())

    hashes.sort(key=lambda x: x[0])
    content_txt = args.content_out or (out_dir / "content.txt")
    content_txt.parent.mkdir(parents=True, exist_ok=True)
    content_txt.write_text(
        "\n".join(f"{h}  {name}" for name, h in hashes) + "\n",
        encoding="utf-8", newline="\n",
    )
    print(f"[OK] Wrote deterministic content hashes ({len(hashes)} targets) -> {content_txt}")

    # Optional comparison against previous release content.txt
    if args.compare_repo:
        rels = _list_signed_releases(args.compare_repo, limit=30)
        if args.channel == "stable":
            rels = [r for r in rels if not r.get("isPrerelease")]
        prev_tag = rels[0]["tagName"] if rels else ""
        unchanged: list[str] = []
        if prev_tag:
            with tempfile.TemporaryDirectory() as td:
                prev_dir = Path(td)
                res = subprocess.run(
                    ["gh", "release", "download", prev_tag, "-p", "content.txt", "-D", str(prev_dir), "--clobber",
                     "-R", args.compare_repo],
                    capture_output=True, text=True,
                )
                if res.returncode == 0 and (prev_dir / "content.txt").is_file():
                    prev_lines = set((prev_dir / "content.txt").read_text(encoding="utf-8").splitlines())
                    for name, h in hashes:
                        if f"{h}  {name}" in prev_lines:
                            unchanged.append(name)
        if args.unchanged_out:
            args.unchanged_out.write_text("\n".join(unchanged) + ("\n" if unchanged else ""), encoding="utf-8", newline="\n")
        if prev_tag and len(unchanged) == len(hashes):
            if not args.allow_unchanged:
                print(
                    f"::error::No board's code changed since {prev_tag} ({len(hashes)}/{len(hashes)} identical). "
                    "Pass allow_unchanged=true to force an update-path test release.",
                    file=sys.stderr,
                )
                return 1
            print(f"[WARN] All {len(hashes)} targets match {prev_tag}; proceeding due to --allow-unchanged")
        elif unchanged:
            print(f"[INFO] Unchanged since {prev_tag}: {', '.join(unchanged)}")
    return 0


# =============================================================================
# 2. check-counter: enforce monotonic release counter + typo guard
# =============================================================================
def _resolve_tag_commit_sha(repo: str, tag: str) -> str:
    """Resolve a GitHub tag to its exact 40-char commit SHA (dereferencing annotated tags)."""
    qtag = tag.replace("/", "%2F")
    ref = _gh_json(["api", f"repos/{repo}/git/ref/tags/{qtag}"], repo=None)
    obj = ref.get("object") if isinstance(ref, dict) else None
    if not isinstance(obj, dict) or not obj.get("sha"):
        raise RuntimeError(f"Could not resolve git ref for tag '{tag}' in {repo}")
    sha = str(obj["sha"]).lower()
    if obj.get("type") == "tag":
        tag_obj = _gh_json(["api", f"repos/{repo}/git/tags/{sha}"], repo=None)
        inner = tag_obj.get("object") if isinstance(tag_obj, dict) else None
        if not isinstance(inner, dict) or not inner.get("sha"):
            raise RuntimeError(f"Could not dereference annotated tag '{tag}' ({sha})")
        sha = str(inner["sha"]).lower()
    if not re.match(r"^[0-9a-f]{40}$", sha):
        raise RuntimeError(f"Unexpected commit SHA '{sha}' for tag '{tag}'")
    return sha


def cmd_check_counter(args: argparse.Namespace) -> int:
    rels = _list_signed_releases(args.repo, limit=100, strict=True)
    last = max((r["counter"] for r in rels), default=0)
    raw = (args.counter or "").strip()
    if raw:
        if not re.match(r"^[1-9][0-9]{0,8}$", raw):
            print(f"::error::Invalid counter '{raw}': expected positive integer (1..999999999)", file=sys.stderr)
            return 1
        ctr = int(raw)
    else:
        ctr = max(last + 1, args.min_default)

    if ctr <= last:
        print(f"::error::counter {ctr} <= last published release #{last}; devices would refuse it", file=sys.stderr)
        return 1
    cap = max(last, args.run_number, args.min_default) + 1000
    if ctr > cap:
        print(f"::error::counter {ctr} is far ahead of last #{last} (limit {cap}) — typo?", file=sys.stderr)
        return 1

    print(f"counter={ctr}")
    print(f"last_counter={last}")
    if args.github_output:
        with Path(args.github_output).open("a", encoding="utf-8") as f:
            f.write(f"counter={ctr}\nlast_counter={last}\n")
    return 0


# =============================================================================
# 3. fetch-bases: fetch previous ommesh-fw .mcfw releases for .mcfd delta generation
# =============================================================================
def _pick_base_tags(repo: str | None, channel: str, exclude_tag: str = "") -> list[str]:
    rels = [r for r in _list_signed_releases(repo, limit=30) if r["tagName"] != exclude_tag]
    chosen: list[str] = []
    # Last 3 releases of any channel
    for r in rels[:3]:
        chosen.append(r["tagName"])
    # Plus last 2 stable releases when releasing/promoting to stable
    if channel == "stable":
        stables = [r["tagName"] for r in rels if not r.get("isPrerelease")][:2]
        for t in stables:
            if t not in chosen:
                chosen.append(t)
    return chosen


def cmd_fetch_bases(args: argparse.Namespace) -> int:
    out_dir: Path = args.out
    out_dir.mkdir(parents=True, exist_ok=True)
    tags = _pick_base_tags(args.repo, args.channel, exclude_tag=args.exclude_tag or "")
    if not tags:
        print("[INFO] No previous signed ommesh-fw releases found — first release will have no .mcfd deltas.")
        return 0
    print(f"[INFO] Fetching base .mcfw assets from {len(tags)} previous ommesh-fw release(s): {', '.join(tags)}")
    for tag in tags:
        _gh_download_retry(tag, "*.mcfw", out_dir / tag, repo=args.repo)
    return 0


# =============================================================================
# 4. delta-report: PR / push forecast of .mcfd sizes vs latest dev & stable
# =============================================================================
def cmd_delta_report(args: argparse.Namespace) -> int:
    rels = _list_signed_releases(args.repo, limit=30)
    if not rels:
        msg = "### Delta Report\n\n_No prior signed `ommesh-fw` GitHub Releases yet — delta sizes will be reported after the first release._\n"
        print(msg)
        if args.out_md:
            args.out_md.write_text(msg, encoding="utf-8", newline="\n")
        return 0

    latest_any = rels[0]["tagName"]
    latest_stable = next((r["tagName"] for r in rels if not r.get("isPrerelease")), None)
    compare_tags = [latest_any]
    if latest_stable and latest_stable != latest_any:
        compare_tags.append(latest_stable)

    with tempfile.TemporaryDirectory() as td:
        td_p = Path(td)
        base_map: dict[str, Path] = {}
        for tag in compare_tags:
            sub = td_p / tag
            _gh_download_retry(tag, "*.mcfw", sub, repo=args.repo)
            base_map[tag] = sub

        # Compute raw patch + zlib/zopfli sizes in parallel
        jobs_list = []
        for board, cfg in toolchain.BOARDS.items():
            ota_board = package_release.OTA_SIGN_BOARDS[board]
            lora_limit = package_release.LORA_LIMIT_T096 if board in ("t096", "mesh-pocket") else package_release.LORA_LIMIT_DEFAULT
            for role in cfg["roles"]:
                new_bin = args.dist / f"{board}-{role}.bin"
                if not new_bin.is_file():
                    continue
                for tag in compare_tags:
                    matches = sorted(base_map[tag].glob(f"{ota_board}-{role}-*.mcfw"))
                    if matches:
                        jobs_list.append((board, role, f"{ota_board}-{role}", tag, matches[0], new_bin, lora_limit))

        def _calc(board: str, role: str, target: str, tag: str, base_mcfw: Path, new_bin: Path, lora_limit: int):
            benv, base_img = ota_sign._open_mcfw(base_mcfw)
            new_img = new_bin.read_bytes()
            patch = ota_sign.bsdiff_diff(base_img, new_img)
            zpatch = ota_sign.compress_zlib(patch, use_zopfli=not args.fast)
            est_size = len(zpatch) + 220  # envelope + 36B base header
            fits_stage = True
            stage_need = 0
            stage_cap = 0
            if board in package_release.INPLACE_NRF_BOARDS:
                cap_ovr = (
                    toolchain.NRF_T096_LEGACY_STAGE_CAP
                    if (board == "t096" and role == "companion" and benv.manifest.counter <= 363)
                    else None
                )
                fits_stage, stage_need, stage_cap = toolchain.check_nrf_delta_fits(
                    board, role, len(new_img), len(zpatch), stage_cap=cap_ovr
                )
            return target, tag, est_size, lora_limit, fits_stage, stage_need, stage_cap

        results = []
        with ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
            futs = [pool.submit(_calc, *j) for j in jobs_list]
            for fut in as_completed(futs):
                results.append(fut.result())

        results.sort(key=lambda x: (x[0], x[1]))
        lines = [
            "### Forecast `.mcfd` Delta Sizes",
            "",
            "| Target | From Release | Est. `.mcfd` | LoRa Budget | Status |",
            "|---|---|---:|---:|---|",
        ]
        for target, tag, est, lim, fits_stage, stage_need, stage_cap in results:
            if not fits_stage:
                st = f"OVER STAGING ({stage_need // 1024}K/{stage_cap // 1024}K)"
                print(
                    f"::warning title=Delta over nRF staging::{target} from {tag} needs "
                    f"{stage_need // 1024} KiB > {stage_cap // 1024} KiB staging"
                )
            elif est > lim:
                st = "OVER LORA LIMIT"
                print(
                    f"::warning title=Delta over LoRa limit::{target} from {tag} is {est / 1024:.1f} KiB "
                    f"(limit {lim / 1024:.1f} KiB)"
                )
            else:
                st = "OK"
            lines.append(f"| `{target}` | `{tag}` | {est / 1024:.1f} KiB | {lim / 1024:.1f} KiB | {st} |")
        lines.append("")
        md = "\n".join(lines)
        print(md)
        if args.out_md:
            args.out_md.write_text(md, encoding="utf-8", newline="\n")
    return 0


# =============================================================================
# 5. promote: manual dev -> stable re-sign without rebuilding firmware
# =============================================================================
def _expected_uf2(img: bytes) -> bytes:
    if len(img) < 64 or img[-64:-56] != elf2uf2.TRAILER_MAGIC:
        raise RuntimeError("signed nRF52840 image has no MCRS-NRF trailer")
    (start,) = struct.unpack_from("<I", img, len(img) - 64 + 12)
    return elf2uf2.to_uf2([(start, img)], elf2uf2.NRF52840_FAMILY)


def _zip_members(path: Path) -> dict[str, bytes]:
    with zipfile.ZipFile(path) as z:
        return {n: z.read(n) for n in z.namelist()}


def _verify_factory_files(dev_dir: Path, images: dict[tuple[str, str], bytes],
                          uf2_boards: set[str], build_installer=toolchain.build_installer) -> list[Path]:
    """Check every flashable file of a dev release against the signed .mcfw images.

    Only .mcfw files carry a signature, but users flash .uf2/.bin/.zip. Each of them is rebuilt
    from the signed image (or from source, for the standalone installer) and compared byte for
    byte, so a file replaced in the dev release cannot reach the stable one. Returns the
    verified files; raises on a mismatch or on a flashable file that cannot be verified.
    """
    expected: dict[str, object] = {}
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        for (bname, rname), img in images.items():
            stem = f"{bname}-{rname}"
            app = tmp / f"{stem}.bin"
            app.write_bytes(img)
            expected[app.name] = img
            if bname in uf2_boards:
                expected[f"{stem}.uf2"] = _expected_uf2(img)
                dfu = tmp / f"{stem}.zip"
                elf2uf2.dfu_zip(dfu, img)
                expected[dfu.name] = _zip_members(dfu)
            else:
                merged = esp_factory.merge_esp_factory(bname, app, tmp / f"{stem}-merged.bin")
                expected[merged.name] = merged.read_bytes()

    verified: list[Path] = []
    for p in sorted(dev_dir.iterdir()):
        if not p.is_file() or p.suffix not in (".uf2", ".zip", ".bin"):
            continue
        if p.name.endswith("-installer.bin"):
            inst = p.name[: -len("-installer.bin")]
            data = p.read_bytes()
            # The T-Echo images embed their installer; any other one is rebuilt from source.
            embedded = bool(data) and any(b == inst and data in img for (b, _), img in images.items())
            if not embedded:
                if inst not in package_release.INSTALLERS:
                    raise RuntimeError(f"{p.name}: unknown installer in dev release")
                built = build_installer(inst, quiet=True)
                if built is None or built.read_bytes() != data:
                    raise RuntimeError(f"{p.name}: differs from the installer built from this checkout")
        else:
            want = expected.get(p.name)
            if want is None:
                raise RuntimeError(f"{p.name}: no signed image to verify this file against")
            got = _zip_members(p) if p.suffix == ".zip" else p.read_bytes()
            if got != want:
                raise RuntimeError(f"{p.name}: does not match the signed .mcfw image")
        verified.append(p)
    return verified


def cmd_promote(args: argparse.Namespace) -> int:
    sign_cmd = [sys.executable, str(ROOT / "tools" / "ota_sign.py")]
    root_fp, root_txt = package_release._fingerprint(sign_cmd, args.root_key, "MCFW_ROOT_KEY")
    if not args.allow_any_root and args.expected_root and root_fp != args.expected_root.lower():
        raise RuntimeError(f"Root key fingerprint mismatch: got {root_fp}, expected {args.expected_root.lower()}")

    out_dir: Path = args.out
    if out_dir.exists():
        shutil.rmtree(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    with tempfile.TemporaryDirectory() as td:
        td_p = Path(td)
        dev_dir = td_p / "dev"
        base_dir = td_p / "bases"

        if args.local_dev_dir:
            shutil.copytree(args.local_dev_dir, dev_dir)
        else:
            dev_dir.mkdir(parents=True, exist_ok=True)
            _gh_download_retry(args.tag, "*", dev_dir, repo=args.repo)

        dev_mcfws = sorted(dev_dir.glob("*.mcfw"))
        if not dev_mcfws:
            raise FileNotFoundError(f"No .mcfw files found in dev release {args.tag}")

        # The promoted release must carry a machine-readable manifest.json (fw.ommesh.ru /
        # OTA catalog contract). It cannot be copied verbatim from the dev release: after
        # re-signing the assets are renamed/re-hashed for channel=stable, so the dev manifest
        # is only used as the schema source (commit) and the stable one is rebuilt below.
        source_manifest_path = dev_dir / "manifest.json"
        if not source_manifest_path.is_file():
            raise FileNotFoundError(
                f"Dev release {args.tag} has no manifest.json asset - refusing to promote a release "
                "without the machine-readable manifest; re-publish the dev release with tools/package_release.py"
            )
        source_manifest = json.loads(source_manifest_path.read_text(encoding="utf-8"))
        src_channel = source_manifest.get("channel")
        if src_channel is not None and src_channel != "dev":
            raise RuntimeError(
                f"Source {args.tag} manifest channel is {src_channel!r}, expected 'dev'; "
                "refusing to re-promote a non-dev release"
            )

        manifest_commit = str(source_manifest.get("commit", "") or "").strip().lower()
        if args.local_dev_dir:
            dev_sha = manifest_commit
        else:
            if not args.repo:
                raise RuntimeError("--repo is required to resolve the source dev tag commit SHA")
            dev_sha = _resolve_tag_commit_sha(args.repo, args.tag)
            if manifest_commit and re.match(r"^[0-9a-f]{7,40}$", manifest_commit):
                if not dev_sha.startswith(manifest_commit):
                    raise RuntimeError(
                        f"Dev tag '{args.tag}' resolves to {dev_sha}, which does not match "
                        f"manifest.json commit '{manifest_commit}'"
                    )

        # Inspect dev manifest to extract exact counter and dev version
        first_env, _ = ota_sign._open_mcfw(dev_mcfws[0])
        counter = first_env.manifest.counter
        dev_version = first_env.manifest.version

        # Counter guard: a stale dev tag must never become the newest --latest stable release.
        # Mirrors release.yml's check-counter rule (counter must be strictly greater than the
        # last published stable counter).
        if args.local_dev_dir:
            print("[WARN] --local-dev-dir: skipping published-stable counter guard (local dry run)")
        else:
            rels = _list_signed_releases(args.repo, limit=100, strict=True)
            last_stable = max((r["counter"] for r in rels if not r.get("isPrerelease")), default=0)
            if counter <= last_stable:
                raise RuntimeError(
                    f"Source {args.tag} has counter #{counter}, which is not greater than the last "
                    f"published stable counter #{last_stable}; refusing to publish an older build as "
                    "--latest stable"
                )
        if args.version and args.version.strip():
            stable_version = args.version.strip()
        elif re.match(r"^D(\d+)$", dev_version):
            stable_version = f"S{counter}"
        else:
            stable_version = re.sub(r"-dev\.\d+$", "", dev_version)
        if not stable_version or stable_version == dev_version:
            raise ValueError(
                f"Stable version '{stable_version}' matches dev version '{dev_version}' — pass --version explicitly"
            )
        if not re.match(r"^[A-Za-z0-9._+-]{1,31}$", stable_version):
            raise ValueError(f"Invalid stable version: '{stable_version}'")
        stable_tag = stable_version if re.match(r"^[SR]?\d+$", stable_version) else f"v{stable_version}-r{counter}"

        # Define completeness from the board matrix, not from either manifest:
        # both omit factory files that were absent when they were generated.
        expected_promoted: set[tuple[str, str]] = set()
        missing_factory = []
        for board, cfg in toolchain.BOARDS.items():
            bname = package_release.OTA_SIGN_BOARDS[board]
            factory_suffix = ".uf2" if cfg["pkg"] == "uf2" else "-merged.bin"
            for role in cfg["roles"]:
                expected_promoted.add((bname, role))
                stem = f"{bname}-{role}"
                for name in (stem + ".bin", stem + factory_suffix):
                    if not (dev_dir / name).is_file():
                        missing_factory.append(name)
        if missing_factory:
            raise RuntimeError("Missing required factory images in dev release: " + ", ".join(sorted(missing_factory)))

        # Re-sign every .mcfw for channel=stable with the exact same image bytes & counter
        staged: list[Path] = []
        root_txt_path = out_dir / "root.txt"
        root_txt_path.write_text(root_txt, encoding="utf-8", newline="\n")
        staged.append(root_txt_path)

        promoted_map: dict[tuple[str, str], Path] = {}
        signed_images: dict[tuple[str, str], bytes] = {}
        for dev_mcfw in dev_mcfws:
            # M4: Verify incoming dev .mcfw signature against expected root BEFORE re-signing!
            subprocess.run(
                [*sign_cmd, "verify", str(dev_mcfw), "--root", root_fp],
                check=True, capture_output=True, text=True,
            )
            env, dev_img = ota_sign._open_mcfw(dev_mcfw)
            if env.manifest.channel != "dev":
                raise RuntimeError(
                    f"{dev_mcfw.name}: channel is '{env.manifest.channel}', expected 'dev' - "
                    "refusing to re-promote a non-dev .mcfw"
                )
            if env.manifest.counter != counter:
                raise RuntimeError(f"Counter mismatch in {dev_mcfw.name}: {env.manifest.counter} != {counter}")
            bname = ota_sign.BOARD_ID_TO_NAME[env.manifest.board]
            rname = ota_sign.ROLE_ID_TO_NAME[env.manifest.role]
            out_mcfw = out_dir / f"{bname}-{rname}-{stable_version}-r{counter}.mcfw"
            subprocess.run(
                [*sign_cmd, "promote", str(dev_mcfw),
                 "--version", stable_version, "--channel", "stable",
                 *package_release._key_args(args.root_key, "MCFW_ROOT_KEY"),
                 "-o", str(out_mcfw)],
                check=True, capture_output=True, text=True,
            )
            subprocess.run(
                [*sign_cmd, "verify", str(out_mcfw), "--root", root_fp],
                check=True, capture_output=True, text=True,
            )
            promoted_map[(bname, rname)] = out_mcfw
            signed_images[(bname, rname)] = dev_img
            staged.append(out_mcfw)

        # Every release target (18 = all (board, role) pairs) must be present: a partial dev
        # release must not silently become a partial stable release.
        if set(promoted_map) != expected_promoted:
            missing = sorted(expected_promoted - set(promoted_map))
            extra = sorted(set(promoted_map) - expected_promoted)
            raise RuntimeError(
                f"Promoted .mcfw set is incomplete: {len(promoted_map)}/{len(expected_promoted)} targets "
                f"(missing={missing}, unexpected={extra}); refusing to publish a partial stable release"
            )

        # Carry over factory files (.uf2, .zip, *-merged.bin, app .bin, installers) that match
        # the signed images, plus content.txt and compat.json
        uf2_boards = {
            package_release.OTA_SIGN_BOARDS[b] for b, cfg in toolchain.BOARDS.items() if cfg["pkg"] == "uf2"
        }
        carry = _verify_factory_files(dev_dir, signed_images, uf2_boards)
        carry += [p for p in (dev_dir / "content.txt", dev_dir / "compat.json") if p.is_file()]
        for p in carry:
            dst = out_dir / p.name
            shutil.copy2(p, dst)
            staged.append(dst)

        # Fetch previous releases (last 3 + last 2 stable) and build .mcfd deltas
        base_dirs: list[Path] = list(args.base_dir or [])
        if not args.local_dev_dir and args.repo:
            tags = _pick_base_tags(args.repo, "stable", exclude_tag=args.tag)
            for t in tags:
                _gh_download_retry(t, "*.mcfw", base_dir / t, repo=args.repo)
            if base_dir.exists():
                base_dirs.append(base_dir)

        board_by_ota = {ota: board for board, ota in package_release.OTA_SIGN_BOARDS.items()}
        delta_jobs = []
        delta_rows: dict[tuple[str, str], list[dict]] = {k: [] for k in promoted_map}
        for (bname, rname), out_mcfw in sorted(promoted_map.items()):
            local_board = board_by_ota.get(bname, "")
            lora_limit = package_release.LORA_LIMIT_T096 if bname in ("heltec-t096", "heltec-mesh-pocket") else package_release.LORA_LIMIT_DEFAULT
            for base_lbl, base_path in package_release._find_base_files(base_dirs, bname, rname):
                mcfd_path = out_dir / f"{bname}-{rname}-{stable_version}-r{counter}.from-{base_lbl}.mcfd"
                delta_jobs.append(((bname, rname), local_board, rname, base_lbl, base_path, out_mcfw, mcfd_path, lora_limit))

        if delta_jobs:
            with ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
                futs = {
                    pool.submit(
                        package_release._build_one_delta,
                        sign_cmd, base_lbl, base_path, out_mcfw, mcfd_path, root_fp, "", lora_limit, local_board, rname,
                    ): (key, mcfd_path)
                    for (key, local_board, rname, base_lbl, base_path, out_mcfw, mcfd_path, lora_limit) in delta_jobs
                }
                for fut in as_completed(futs):
                    key, mcfd_path = futs[fut]
                    delta_rows[key].append(fut.result())
                    staged.append(mcfd_path)

        # Build the stable manifest.json (same schema as package_release.py) for the promoted
        # asset set. The dev manifest cannot be reused as-is: it still names dev-version .mcfw
        # files with dev hashes and channel=dev.
        manifest_targets = []
        for (bname, rname), out_mcfw in sorted(promoted_map.items()):
            local_board = board_by_ota.get(bname, "")
            cfg = toolchain.BOARDS.get(local_board, {})
            t_files: dict[str, dict] = {}
            for key, fname in (
                ("app_bin", f"{bname}-{rname}.bin"),
                ("merged_bin", f"{bname}-{rname}-merged.bin"),
                ("uf2", f"{bname}-{rname}.uf2"),
                ("dfu_zip", f"{bname}-{rname}.zip"),
            ):
                p = out_dir / fname
                if p.is_file():
                    t_files[key] = {"file": p.name, "size": p.stat().st_size, "sha256": _sha256_file(p)}
            t_files["mcfw"] = {
                "file": out_mcfw.name,
                "size": out_mcfw.stat().st_size,
                "sha256": _sha256_file(out_mcfw),
            }
            manifest_targets.append({
                "board": bname,
                "local_board": local_board,
                "label": package_release.BOARD_LABELS.get(local_board, bname),
                "arch": cfg.get("arch", ""),
                "mcu": cfg.get("mcu", ""),
                "radio": cfg.get("radio", ""),
                "role": rname,
                "files": t_files,
                "deltas": sorted(delta_rows[(bname, rname)], key=lambda d: d["base"]),
            })
        manifest = {
            "firmware": "ommesh-fw",
            "tag": stable_tag,
            "version": stable_version,
            "counter": counter,
            "channel": "stable",
            "commit": dev_sha or source_manifest.get("commit", ""),
            "built_utc": dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
            "root_fingerprint": root_fp,
            "owner_fingerprint": None,
            "targets": manifest_targets,
        }
        manifest_path = out_dir / "manifest.json"
        manifest_path.write_text(
            json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8", newline="\n"
        )
        staged.append(manifest_path)

        # Write DELTAS.md & SHA256SUMS.txt
        dlines = [
            f"### Подписанные OTA-пакеты и дельты (`{stable_version}` `r{counter}`, канал `stable`)",
            "",
            f"- **Промоушен из dev-выпуска:** `{args.tag}` (`{dev_version}`, без пересборки байтов прошивки)",
            f"- **Корневой ключ (`fw.root`):** `{root_fp}`",
            "",
            "| Цель | `.mcfw` | Дельты `.mcfd` |",
            "|---|---:|---|",
        ]
        for (bname, rname), out_mcfw in sorted(promoted_map.items()):
            dlist = sorted(delta_rows[(bname, rname)], key=lambda d: d["base"])
            ds = "<br>".join(
                f"`{d['base']}`: {d['size'] / 1024:.1f} KiB ({'OK LoRa' if d['fits_lora_auto'] else 'OVER LoRa limit'})"
                for d in dlist
            ) or "—"
            dlines.append(f"| `{bname}-{rname}` | {out_mcfw.stat().st_size / 1024:.1f} KiB | {ds} |")
        dlines.append("")
        deltas_md = out_dir / "DELTAS.md"
        deltas_md.write_text("\n".join(dlines), encoding="utf-8", newline="\n")
        staged.append(deltas_md)

        staged = sorted(set(staged), key=lambda p: p.name)

        # Completeness assertion: the staged asset names must cover every manifest-referenced
        # file and match exactly what was written to the staging directory, so a partial
        # promotion can never be published as a complete stable release.
        manifest_refs = {"root.txt", "DELTAS.md", "manifest.json"}
        for t in manifest_targets:
            manifest_refs.update(f["file"] for f in t["files"].values())
            manifest_refs.update(d["file"] for d in t["deltas"])
        staged_names = {p.name for p in staged}
        absent = sorted(manifest_refs - staged_names)
        if absent:
            raise RuntimeError(f"Staged release is missing manifest-referenced assets: {absent}")
        dir_names = {p.name for p in out_dir.iterdir() if p.is_file()}
        if dir_names != staged_names:
            raise RuntimeError(
                f"Staged file set ({len(staged_names)}) does not match the files written to {out_dir} "
                f"({len(dir_names)}): missing={sorted(dir_names - staged_names)}, "
                f"extra={sorted(staged_names - dir_names)}"
            )

        checksums = out_dir / "SHA256SUMS.txt"
        checksums.write_text(
            "\n".join(f"{_sha256_file(p)}  {p.name}" for p in staged) + "\n",
            encoding="utf-8", newline="\n",
        )

        notes = [
            f"## ommesh-fw `{stable_version}` (сборка `#{counter}`, `stable`)",
            "",
            f"Стабильный выпуск: побайтово идентичные образы из проверенного `dev`-выпуска `{args.tag}` (`{dev_version}`), "
            f"переподписанные для канала `stable` под тем же номером сборки `#{counter}`. "
            "Узлы на канале `dev` уже работают на этих же байтах и ничего не скачивают повторно.",
            "",
            f"- **Установка из браузера:** [fw.ommesh.ru](https://fw.ommesh.ru)",
            f"- **Корневой ключ (`fw.root`):** `{root_fp}`",
            f"- **Дата публикации:** {dt.datetime.now(dt.timezone.utc).strftime('%Y-%m-%d %H:%M UTC')}",
            "",
            deltas_md.read_text(encoding="utf-8"),
        ]
        if args.notes_out:
            args.notes_out.parent.mkdir(parents=True, exist_ok=True)
            args.notes_out.write_text("\n".join(notes), encoding="utf-8", newline="\n")

        if args.github_output:
            with Path(args.github_output).open("a", encoding="utf-8") as f:
                f.write(
                    f"stable_tag={stable_tag}\n"
                    f"stable_version={stable_version}\n"
                    f"counter={counter}\n"
                    f"dev_sha={dev_sha}\n"
                )

        print(f"[OK] Promoted {args.tag} -> {stable_tag} ({len(promoted_map)} .mcfw + {len(delta_jobs)} .mcfd)")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="ommesh-fw CI release helper")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("content-build", help="Build deterministic content hashes (content.txt)")
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--content-out", type=Path, default=None)
    p.add_argument("--root", default="nw")
    p.add_argument("--compare-repo", default="")
    p.add_argument("--channel", choices=("dev", "stable"), default="dev")
    p.add_argument("--allow-unchanged", action="store_true")
    p.add_argument("--unchanged-out", type=Path, default=None)
    p.add_argument("--no-cache", action="store_true")
    p.add_argument("-j", "--jobs", type=int, default=min(6, os.cpu_count() or 2))

    p = sub.add_parser("check-counter", help="Resolve & validate monotonic release counter")
    p.add_argument("--repo", default="")
    p.add_argument("--counter", default="")
    p.add_argument("--min-default", type=int, default=1)
    p.add_argument("--run-number", type=int, default=1)
    p.add_argument("--github-output", default="")

    p = sub.add_parser("fetch-bases", help="Download previous ommesh-fw .mcfw releases for delta generation")
    p.add_argument("--repo", default="")
    p.add_argument("--channel", choices=("dev", "stable"), default="dev")
    p.add_argument("--exclude-tag", default="")
    p.add_argument("--out", type=Path, required=True)

    p = sub.add_parser("delta-report", help="Forecast .mcfd delta sizes against latest releases")
    p.add_argument("--repo", default="")
    p.add_argument("--dist", type=Path, default=ROOT / "dist")
    p.add_argument("--out-md", type=Path, default=None)
    p.add_argument("--fast", action="store_true", help="Use zlib level 9 instead of zopfli for faster PR forecast")
    p.add_argument("-j", "--jobs", type=int, default=min(6, os.cpu_count() or 2))

    p = sub.add_parser("promote", help="Manually promote a dev release to stable without rebuilding")
    p.add_argument("--repo", default="")
    p.add_argument("--tag", required=True)
    p.add_argument("--version", default="")
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--notes-out", type=Path, default=None)
    p.add_argument("--root-key", type=Path, default=None)
    p.add_argument("--expected-root", default=toolchain.DEFAULT_RELEASE_ROOT)
    p.add_argument("--allow-any-root", action="store_true")
    p.add_argument("--local-dev-dir", type=Path, default=None, help="Local dir instead of downloading from GitHub (testing)")
    p.add_argument("--base-dir", type=Path, action="append", default=[])
    p.add_argument("--github-output", default="")
    p.add_argument("-j", "--jobs", type=int, default=min(6, os.cpu_count() or 2))

    args = ap.parse_args()
    handlers = {
        "content-build": cmd_content_build,
        "check-counter": cmd_check_counter,
        "fetch-bases": cmd_fetch_bases,
        "delta-report": cmd_delta_report,
        "promote": cmd_promote,
    }
    return handlers[args.cmd](args)


if __name__ == "__main__":
    raise SystemExit(main())
