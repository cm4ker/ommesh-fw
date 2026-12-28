"""Multi-analyzer static analysis & stack-usage gate for ommesh-fw freestanding C (`src/`).

Runs across representative multi-ISA / multi-board / multi-role profiles derived
directly from `tools/toolchain.py`, with dependency-aware deduplication and
content-addressed caching (`build/.objcache/sa/`) so generic modules are analyzed
once while board/role/capability-sensitive modules are analyzed under every
distinct configuration variant:

  1. `clang-sa`   — Clang Static Analyzer (`clang --analyze`, path-sensitive symbolic
                    execution: null deref, uninit values, array bounds, dead stores)
                    + strict frontend warnings across ARM/RV32/Xtensa configs.
  2. `gcc`        — GCC 15 `-fanalyzer` + `-Wduplicated-cond -Wduplicated-branches
                    -Wlogical-op -Wnull-dereference -Wshift-overflow=2
                    -Warray-bounds=2 -Wstringop-overflow=4` + `-fstack-usage` report.
  3. `clang-tidy` — Fast AST bug-finder (`bugprone-*`, `cert-*`, `performance-*`,
                    `misc-redundant-expression`, filtered for freestanding C idioms).

Also supports `--compile-commands` to export `build/compile_commands.json` for
IDEs (`clangd`) and external tools.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import toolchain  # noqa: E402

CLANG_TIDY = toolchain._resolve_tool(
    "clang-tidy", "LLVM_BIN", toolchain._WIN_LLVM_BIN, aliases=("clang-tidy-22",)
)
SA_CACHE_DIR = toolchain.CACHE_DIR / "sa"
SA_CACHE_VER = "sa-v1"

# Minimal covering matrix hitting every ISA, MCU, radio, display layout, alert & role branch.
DEFAULT_PROFILES: list[tuple[str, str]] = [
    ("promicro",     "companion"),  # ARM, nRF52840, no WiFi/SW-BLE, piezo+ext_led, OLED, promicro boot
    ("promicro",     "repeater"),   # ARM, repeater role
    ("t-echo",       "companion"),  # ARM, QSPI, 200x200 EPD (UI_HAS_LARGE=1, COLOR_TFT=0)
    ("t096",         "companion"),  # ARM, 160x80 color TFT (UI_HAS_TFT160=1, COLOR_TFT=1)
    ("xiao-c6",      "companion"),  # RV32, LR2021, WiFi + SW-BLE, headless (MC_HAS_DISPLAY=0)
    ("xiao-c6",      "repeater"),   # RV32, repeater + WiFi + SW-BLE
    ("heltec-v4",    "repeater"),   # Xtensa ESP32-S3, repeater + WiFi + SW-BLE + Display
    ("heltec-paper", "companion"),  # Xtensa ESP32-S3, WiFi + SW-BLE, 250x122 EPD, no piezo/ext_led
    ("m5stack-e22",  "companion"),  # Xtensa ESP32, no WiFi/SW-BLE, color TFT (UI_HAS_LARGE=1, COLOR_TFT=1)
]

CLANG_SA_CHECKERS = "core,deadcode,security,unix.cstring"
CLANG_SA_DISABLED = [
    # C11 Annex K (*_s functions) do not exist in freestanding bare-metal C.
    "security.insecureAPI.DeprecatedOrUnsafeBufferHandling",
    # Bare-metal MMIO registers (e.g. nRF52840 PWM/GPIO) intentionally dereference fixed addresses.
    "core.FixedAddressDereference",
]

CLANG_TIDY_CHECKS = ",".join([
    "-*",
    "bugprone-*",
    "-bugprone-assignment-in-if-condition",
    "-bugprone-branch-clone",
    "-bugprone-easily-swappable-parameters",
    "-bugprone-implicit-widening-of-multiplication-result",
    "-bugprone-narrowing-conversions",
    "-bugprone-not-null-terminated-result",
    "-bugprone-reserved-identifier",
    "cert-*",
    "-cert-dcl37-c",
    "-cert-dcl51-cpp",
    "-cert-err33-c",
    "-cert-err34-c",
    "misc-redundant-expression",
    "performance-*",
    "-performance-no-int-to-ptr",
])

_PP_DIR_RE = re.compile(r"^\s*#\s*(?:if|ifdef|ifndef|elif)\b(.*)$", re.MULTILINE)
_PP_IF_RE = re.compile(r"^\s*#\s*(?:if|elif)\b(.*)$", re.MULTILINE)
_ARCH_MACRO_RE = re.compile(r"\b(ARCH_(?:ARM|RV32|XTENSA))\b")
_BOARD_TOK_RE = re.compile(r"\b(TARGET_BOARD_[A-Z0-9_]+)\b")
_ROLE_TOK_RE = re.compile(r"\b(ROLE_(?:COMPANION|REPEATER))\b")
_CAP_TOK_RE = re.compile(r"\b(MC_HAS_[A-Z0-9_]+)\b")
_INC_DIRS = [ROOT / "src" / "include", ROOT / "include"]
_DIAG_RE = re.compile(r":\s*(?:warning|error|fatal error):")
_DEP_CACHE: dict[Path, tuple[list[tuple[str, str]], frozenset[str], frozenset[str], frozenset[str], frozenset[str]]] = {}


def _has_tool(p: Path) -> bool:
    if p.is_absolute():
        return p.is_file()
    return shutil.which(str(p)) is not None


def _pp_cond_text(txt: str, regex) -> str:
    # Join backslash-continued preprocessor lines so multi-line #if directives stay intact.
    joined = txt.replace("\\\r\n", " ").replace("\\\n", " ")
    return "\n".join(m.group(1) for m in regex.finditer(joined))


def _file_macro_deps(src: Path):
    """Return (deps, arch_macros, board_macros, role_macros, cap_macros) referenced in
    preprocessor conditions across `src` and its transitive headers.

    Skips `src/include/mc_types.h` because it only holds default `#ifndef MC_HAS_*`
    fallbacks and `ARCH_XTENSA` `mc_udiv32` inline routing.
    """
    rp = src.resolve()
    cached = _DEP_CACHE.get(rp)
    if cached is not None:
        return cached
    deps, _ub, _ur, _uc, _ucaps = toolchain._collect_deps(rp, _INC_DIRS)
    arches: set[str] = set()
    boards: set[str] = set()
    roles: set[str] = set()
    caps: set[str] = set()
    for rel, _dig in deps:
        if rel.endswith("src/include/mc_types.h"):
            continue
        p = ROOT / rel
        if not p.is_file():
            continue
        raw = p.read_text(encoding="utf-8", errors="ignore")
        cond = _pp_cond_text(raw, _PP_DIR_RE)
        if cond:
            arches.update(_ARCH_MACRO_RE.findall(cond))
            boards.update(_BOARD_TOK_RE.findall(cond))
            roles.update(_ROLE_TOK_RE.findall(cond))
        if_cond = _pp_cond_text(raw, _PP_IF_RE)
        if if_cond:
            caps.update(_CAP_TOK_RE.findall(if_cond))
    res = (deps, frozenset(arches), frozenset(boards), frozenset(roles), frozenset(caps))
    _DEP_CACHE[rp] = res
    return res


def _profile_defines(board: str, role: str) -> list[str]:
    cfg = toolchain.BOARDS[board]
    arch = cfg["arch"]
    return [
        f"ARCH_{arch.upper()}=1",
        f"ROLE_{role.upper()}=1",
        f"TARGET_BOARD_{board.upper().replace('-', '_')}=1",
        *toolchain.board_cap_defines(board),
        *toolchain.mcfw_defines(mcfw_counter=0, mcfw_root="", mcfw_version="1"),
        'OMMESH_BUILD_COMMIT="sa"',
    ]


def _clang_target_flags(arch: str) -> list[str]:
    if arch == "arm":
        return ["--target=thumbv7em-none-eabihf", "-mcpu=cortex-m4", "-mthumb"]
    # Clang does not ship an Xtensa backend; use ILP32 RV32 for both RV32 and Xtensa profiles.
    return ["--target=riscv32-unknown-none-elf", "-march=rv32imac", "-mabi=ilp32"]


def collect_tasks(
    profiles: list[tuple[str, str]],
    file_filter: str | None = None,
    for_gcc: bool = False,
) -> list[tuple[Path, str, str, str, list[str]]]:
    """Build deduplicated list of (src_path, label, arch, board, defines) tasks."""
    seen: set[tuple[Path, str, str, str, tuple[str, ...]]] = set()
    tasks: list[tuple[Path, str, str, str, list[str]]] = []
    covered_files: set[Path] = set()

    for board, role in profiles:
        cfg = toolchain.BOARDS[board]
        arch = cfg["arch"]
        if for_gcc and arch != "xtensa":
            continue
        defs = _profile_defines(board, role)
        for src in toolchain.collect_board_sources(board, role):
            if src.suffix.lower() != ".c":
                continue
            rp = src.resolve()
            rel = rp.relative_to(ROOT).as_posix()
            if file_filter and file_filter not in rel:
                continue
            covered_files.add(rp)
            _deps, ref_arches, ref_boards, ref_roles, ref_caps = _file_macro_deps(rp)
            arch_macro = f"ARCH_{arch.upper()}"
            board_macro = f"TARGET_BOARD_{board.upper().replace('-', '_')}"
            role_macro = f"ROLE_{role.upper()}"
            k_arch = arch_macro if arch_macro in ref_arches else ("*" if not ref_arches else "other_arch")
            k_board = board_macro if board_macro in ref_boards else ("*" if not ref_boards else "other_board")
            k_role = role_macro if role_macro in ref_roles else ("*" if not ref_roles else "other_role")
            cap_map = dict(d.split("=", 1) for d in toolchain.board_cap_defines(board))
            k_caps = tuple(sorted((c, cap_map.get(c, "")) for c in ref_caps))
            key = (rp, k_arch, k_board, k_role, k_caps)
            if key in seen:
                continue
            seen.add(key)
            is_variant = bool(ref_arches or ref_boards or ref_roles or ref_caps)
            label = f"{board}/{role}" if is_variant else "common"
            tasks.append((rp, label, arch, board, defs))

    # Ensure every C source in src/ (e.g. lr2021.c for GCC) is covered at least once.
    for p in sorted((ROOT / "src").rglob("*.c")):
        rp = p.resolve()
        rel = rp.relative_to(ROOT).as_posix()
        if file_filter and file_filter not in rel:
            continue
        if rp in covered_files:
            continue
        if for_gcc:
            if p.name == "alert_pwm.c":
                continue
            fb, fr = "heltec-paper", ("repeater" if p.name == "app_repeater.c" else "companion")
            tasks.append((rp, f"{fb}/{fr}", "xtensa", fb, _profile_defines(fb, fr)))
        else:
            fb = "xiao-c6" if p.name == "lr2021.c" else "promicro"
            fr = "repeater" if p.name == "app_repeater.c" else "companion"
            farch = toolchain.BOARDS[fb]["arch"]
            tasks.append((rp, f"{fb}/{fr}", farch, fb, _profile_defines(fb, fr)))

    tasks.sort(key=lambda t: (t[0].relative_to(ROOT).as_posix(), t[1]))
    return tasks


def _cache_key(tool_name: str, tool_path: Path, flags: list[str], defs: list[str], src: Path) -> str:
    deps, _ra, _rb, _rr, _rc = _file_macro_deps(src)
    h = hashlib.sha256()
    h.update(f"{SA_CACHE_VER}|{tool_name}|{toolchain._tool_signature(tool_path)}\n".encode("utf-8"))
    h.update(("F:" + "|".join(flags) + "\n").encode("utf-8"))
    h.update(("D:" + "|".join(sorted(defs)) + "\n").encode("utf-8"))
    for rel, dig in deps:
        h.update(f"{rel}={dig}\n".encode("utf-8"))
    return h.hexdigest()[:32]


def _cache_get(key: str, use_cache: bool) -> dict | None:
    if not use_cache:
        return None
    p = SA_CACHE_DIR / f"{key}.json"
    if not p.is_file():
        return None
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        return None


def _cache_put(key: str, data: dict, use_cache: bool) -> None:
    if not use_cache:
        return
    try:
        SA_CACHE_DIR.mkdir(parents=True, exist_ok=True)
        tmp = SA_CACHE_DIR / f".tmp_{os.getpid()}_{key}.json"
        tmp.write_text(json.dumps(data), encoding="utf-8")
        os.replace(tmp, SA_CACHE_DIR / f"{key}.json")
    except OSError:
        pass


def _extract_diag_lines(text: str) -> list[str]:
    return [ln for ln in text.splitlines() if _DIAG_RE.search(ln)]


def run_clang_sa(tasks, jobs: int, timeout: int, verbose: bool, use_cache: bool):
    t0 = time.monotonic()
    inc_flags = [f"-I{d}" for d in _INC_DIRS]
    disable_flags = []
    for chk in CLANG_SA_DISABLED:
        disable_flags += ["-Xanalyzer", f"-analyzer-disable-checker={chk}"]

    def one(task):
        src, label, arch, _board, defs = task
        rel = src.relative_to(ROOT).as_posix()
        flags = [
            "--analyze",
            "-Xanalyzer", "-analyzer-output=text",
            "-Xanalyzer", f"-analyzer-checker={CLANG_SA_CHECKERS}",
            *disable_flags,
            *_clang_target_flags(arch),
            "-ffreestanding", "-nostdlib", "-fno-builtin",
            "-Wall", "-Wextra", "-Wno-unused-parameter",
        ]
        ckey = _cache_key("clang-sa", toolchain.LLVM_CLANG, flags, defs, src)
        cached = _cache_get(ckey, use_cache)
        if cached is not None:
            return rel, label, cached["rc"], cached["out"], True
        cmd = [str(toolchain.LLVM_CLANG), *flags, *inc_flags, *[f"-D{d}" for d in defs], "-o", os.devnull, str(src)]
        try:
            res = subprocess.run(cmd, capture_output=True, text=True, cwd=str(ROOT), timeout=timeout)
            _cache_put(ckey, {"rc": res.returncode, "out": res.stderr}, use_cache)
            return rel, label, res.returncode, res.stderr, False
        except subprocess.TimeoutExpired:
            return rel, label, -1, f"{rel}:1:1: error: clang-sa timed out after {timeout}s\n", False

    results = []
    with ThreadPoolExecutor(max_workers=jobs) as ex:
        futs = [ex.submit(one, t) for t in tasks]
        for fut in as_completed(futs):
            results.append(fut.result())
    results.sort(key=lambda r: (r[0], r[1]))
    return _summarize("clang-sa", results, time.monotonic() - t0, verbose)


def run_gcc_analyzer(tasks, jobs: int, timeout: int, verbose: bool, use_cache: bool,
                     stack_top: int, max_stack: int | None):
    t0 = time.monotonic()
    inc_flags = [f"-I{d}" for d in _INC_DIRS]
    su_dir = ROOT / "build" / "static_analyze" / "su"
    if su_dir.exists():
        shutil.rmtree(su_dir)
    su_dir.mkdir(parents=True, exist_ok=True)
    base_flags = [
        "-ffreestanding", "-nostdlib", "-fno-builtin", "-fno-stack-protector",
        "-Os",
        "-fanalyzer",
        "-Wall", "-Wextra", "-Wno-unused-parameter",
        "-Wduplicated-cond", "-Wduplicated-branches", "-Wlogical-op",
        "-Wnull-dereference", "-Wshift-overflow=2", "-Warray-bounds=2",
        "-Wstringop-overflow=4",
        "-fstack-usage",
    ]

    def one(idx_task):
        idx, task = idx_task
        src, label, _arch, _board, defs = task
        rel = src.relative_to(ROOT).as_posix()
        ckey = _cache_key("gcc", toolchain.XTENSA_ESP32_GCC, base_flags, defs, src)
        cached = _cache_get(ckey, use_cache)
        if cached is not None:
            return rel, label, cached["rc"], cached["out"], True, cached.get("su", "")
        stem = f"{idx:03d}_{rel.replace('/', '_')}"
        out_o = su_dir / f"{stem}.o"
        out_su = su_dir / f"{stem}.su"
        cmd = [
            str(toolchain.XTENSA_ESP32_GCC), *base_flags,
            *inc_flags, *[f"-D{d}" for d in defs],
            "-c", str(src), "-o", str(out_o),
        ]
        try:
            res = subprocess.run(cmd, capture_output=True, text=True, cwd=str(ROOT), timeout=timeout)
            su_txt = out_su.read_text(encoding="utf-8", errors="ignore") if out_su.is_file() else ""
            _cache_put(ckey, {"rc": res.returncode, "out": res.stderr, "su": su_txt}, use_cache)
            return rel, label, res.returncode, res.stderr, False, su_txt
        except subprocess.TimeoutExpired:
            return rel, label, -1, f"{rel}:1:1: error: gcc -fanalyzer timed out after {timeout}s\n", False, ""

    raw_results = []
    with ThreadPoolExecutor(max_workers=jobs) as ex:
        futs = [ex.submit(one, pair) for pair in enumerate(tasks)]
        for fut in as_completed(futs):
            raw_results.append(fut.result())
    raw_results.sort(key=lambda r: (r[0], r[1]))
    results = [(r[0], r[1], r[2], r[3], r[4]) for r in raw_results]
    report = _summarize("gcc", results, time.monotonic() - t0, verbose)

    by_fn: dict[str, tuple[int, str]] = {}
    for r in raw_results:
        for ln in r[5].splitlines():
            parts = ln.split("\t")
            if len(parts) < 3:
                continue
            try:
                sz = int(parts[1])
            except ValueError:
                continue
            loc = parts[0]
            try:
                m = re.match(r"^(.*):(\d+):(\d+):(.*)$", loc)
                if m:
                    rel_p = Path(m.group(1)).resolve().relative_to(ROOT).as_posix()
                    loc = f"{rel_p}:{m.group(2)}:{m.group(4)}"
            except ValueError:
                pass
            prev = by_fn.get(loc)
            if prev is None or sz > prev[0]:
                by_fn[loc] = (sz, parts[2])

    stacks = sorted(((sz, kind, loc) for loc, (sz, kind) in by_fn.items()), reverse=True)
    report["stack_functions"] = len(stacks)
    report["stack_top"] = [{"bytes": sz, "kind": kind, "func": loc} for sz, kind, loc in stacks[:stack_top]]
    if stack_top > 0 and stacks:
        print(f"[INFO] gcc -fstack-usage: top {min(stack_top, len(stacks))} of {len(stacks)} functions:", flush=True)
        for sz, kind, loc in stacks[:stack_top]:
            flag = "  <-- EXCEEDS LIMIT" if (max_stack is not None and sz > max_stack) else ""
            print(f"       {sz:5d} B ({kind:16s}) {loc}{flag}", flush=True)

    if max_stack is not None:
        over = [(sz, kind, loc) for sz, kind, loc in stacks if sz > max_stack]
        if over:
            report["stack_violations"] = len(over)
            report["failed"] = True
            print(f"[FAIL] stack usage: {len(over)} function(s) exceed --max-stack {max_stack} B", flush=True)
    return report


def run_clang_tidy(tasks, jobs: int, timeout: int, verbose: bool, use_cache: bool):
    t0 = time.monotonic()
    inc_flags = [f"-I{d}" for d in _INC_DIRS]

    def one(task):
        src, label, arch, _board, defs = task
        rel = src.relative_to(ROOT).as_posix()
        tflags = [*_clang_target_flags(arch), "-ffreestanding", "-nostdlib", "-fno-builtin"]
        ckey = _cache_key("clang-tidy", CLANG_TIDY, [CLANG_TIDY_CHECKS, *tflags], defs, src)
        cached = _cache_get(ckey, use_cache)
        if cached is not None:
            return rel, label, cached["rc"], cached["out"], True
        cmd = [
            str(CLANG_TIDY),
            f"--checks={CLANG_TIDY_CHECKS}",
            "--quiet",
            str(src),
            "--",
            *tflags,
            *inc_flags,
            *[f"-D{d}" for d in defs],
        ]
        try:
            res = subprocess.run(cmd, capture_output=True, text=True, cwd=str(ROOT), timeout=timeout)
            _cache_put(ckey, {"rc": res.returncode, "out": res.stdout}, use_cache)
            return rel, label, res.returncode, res.stdout, False
        except subprocess.TimeoutExpired:
            return rel, label, -1, f"{rel}:1:1: error: clang-tidy timed out after {timeout}s\n", False

    results = []
    with ThreadPoolExecutor(max_workers=jobs) as ex:
        futs = [ex.submit(one, t) for t in tasks]
        for fut in as_completed(futs):
            results.append(fut.result())
    results.sort(key=lambda r: (r[0], r[1]))
    return _summarize("clang-tidy", results, time.monotonic() - t0, verbose)


def _summarize(name: str, results, dt: float, verbose: bool) -> dict:
    findings = []
    errors = 0
    hits = sum(1 for r in results if r[4])
    seen_diags: set[tuple[str, str]] = set()
    for rel, label, rc, out, _hit in results:
        diags = _extract_diag_lines(out)
        if rc != 0:
            errors += 1
        for d in diags:
            norm = d.replace(str(ROOT) + os.sep, "").replace("\\", "/")
            if (rel, norm) not in seen_diags:
                seen_diags.add((rel, norm))
                findings.append((rel, label, norm))
        if verbose and out.strip():
            print(f"--- [{name}] {rel} ({label}, rc={rc}) ---\n{out.rstrip()}", flush=True)

    failed = (errors > 0) or (len(findings) > 0)
    status = "FAIL" if failed else "PASS"
    cache_s = f" (cache {hits}/{len(results)})" if hits else ""
    print(f"[{status}] {name:10s}: {len(results)} unit(s) in {dt:.1f}s{cache_s} | errors={errors} warnings={len(findings)}", flush=True)
    if not verbose:
        for rel, label, msg in findings:
            print(f"       [{label}] {msg}", flush=True)
    return {
        "tool": name,
        "units": len(results),
        "cache_hits": hits,
        "seconds": round(dt, 2),
        "errors": errors,
        "warnings": len(findings),
        "findings": [{"file": rel, "profile": label, "message": msg} for rel, label, msg in findings],
        "failed": failed,
    }


def write_compile_commands(out_path: Path, profiles: list[tuple[str, str]]) -> int:
    """Export compile_commands.json covering every src/*.c file once (for clangd / IDEs)."""
    entries = []
    seen_files: set[Path] = set()
    inc_flags = [f"-I{d}" for d in _INC_DIRS]
    for board, role in profiles:
        arch = toolchain.BOARDS[board]["arch"]
        defs = _profile_defines(board, role)
        for src in toolchain.collect_board_sources(board, role):
            if src.suffix.lower() != ".c":
                continue
            rp = src.resolve()
            if rp in seen_files:
                continue
            seen_files.add(rp)
            args = [
                str(toolchain.LLVM_CLANG),
                *_clang_target_flags(arch),
                "-ffreestanding", "-nostdlib", "-fno-builtin",
                "-Wall", "-Wextra", "-Wno-unused-parameter",
                "-Oz",
                *inc_flags,
                *[f"-D{d}" for d in defs],
                "-c", str(rp),
                "-o", os.devnull,
            ]
            entries.append({"directory": str(ROOT), "file": str(rp), "arguments": args})
    entries.sort(key=lambda e: e["file"])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(entries, indent=2) + "\n", encoding="utf-8")
    print(f"[OK] Wrote {len(entries)} entries to {out_path}", flush=True)
    return len(entries)


def parse_args():
    ap = argparse.ArgumentParser(description="Static analysis & stack-usage gate for ommesh-fw src/")
    ap.add_argument(
        "--tools",
        default="auto",
        help="Comma-separated analyzers: auto, all, clang-sa, gcc, clang-tidy (default: auto = all available)",
    )
    ap.add_argument("--file", default=None, help="Filter to src/ files whose path contains this substring")
    ap.add_argument("--jobs", "-j", type=int, default=min(6, os.cpu_count() or 2), help="Parallel workers")
    ap.add_argument("--timeout", type=int, default=60, help="Per-file timeout in seconds (default: 60)")
    ap.add_argument("--no-cache", action="store_true", help="Ignore build/.objcache/sa/ cache")
    ap.add_argument("--stack-top", type=int, default=10, help="Show top N stack frames from gcc -fstack-usage (0=hide)")
    ap.add_argument("--max-stack", type=int, default=None, help="Fail if any function stack frame exceeds N bytes")
    ap.add_argument("--compile-commands", nargs="?", const="build/compile_commands.json", default=None,
                    help="Export compile_commands.json (default path: build/compile_commands.json)")
    ap.add_argument("--json-out", type=Path, default=None, help="Write machine-readable JSON report")
    ap.add_argument("--verbose", "-v", action="store_true", help="Print full analyzer traces")
    return ap.parse_args()


def main() -> int:
    args = parse_args()
    use_cache = not args.no_cache and toolchain.is_cache_enabled()
    if args.compile_commands:
        write_compile_commands(ROOT / args.compile_commands, DEFAULT_PROFILES)

    req = [t.strip() for t in args.tools.split(",") if t.strip()]
    if req == ["auto"] or req == ["all"]:
        wanted = ["clang-sa", "gcc", "clang-tidy"]
        explicit = req == ["all"]
    else:
        valid = {"clang-sa", "gcc", "clang-tidy"}
        bad = [t for t in req if t not in valid]
        if bad:
            print(f"[ERROR] Unknown tool(s): {', '.join(bad)} (valid: {', '.join(sorted(valid))})", file=sys.stderr)
            return 2
        wanted = req
        explicit = True

    clang_tasks = collect_tasks(DEFAULT_PROFILES, file_filter=args.file, for_gcc=False)
    gcc_tasks = collect_tasks(DEFAULT_PROFILES, file_filter=args.file, for_gcc=True)

    reports = []
    any_failed = False

    if "clang-sa" in wanted:
        if not _has_tool(toolchain.LLVM_CLANG):
            if explicit:
                print(f"[FAIL] clang-sa: clang not found ({toolchain.LLVM_CLANG})", file=sys.stderr)
                any_failed = True
            else:
                print(f"[SKIP] clang-sa: clang not found ({toolchain.LLVM_CLANG})", flush=True)
        else:
            r = run_clang_sa(clang_tasks, args.jobs, args.timeout, args.verbose, use_cache)
            reports.append(r)
            any_failed |= r["failed"]

    if "gcc" in wanted:
        if not _has_tool(toolchain.XTENSA_ESP32_GCC):
            if explicit:
                print(f"[FAIL] gcc: xtensa-esp32-elf-gcc not found ({toolchain.XTENSA_ESP32_GCC})", file=sys.stderr)
                any_failed = True
            else:
                print(f"[SKIP] gcc: xtensa-esp32-elf-gcc not found ({toolchain.XTENSA_ESP32_GCC})", flush=True)
        else:
            r = run_gcc_analyzer(gcc_tasks, args.jobs, args.timeout, args.verbose, use_cache,
                                 args.stack_top, args.max_stack)
            reports.append(r)
            any_failed |= r["failed"]

    if "clang-tidy" in wanted:
        if not _has_tool(CLANG_TIDY):
            if explicit:
                print(f"[FAIL] clang-tidy: clang-tidy not found ({CLANG_TIDY})", file=sys.stderr)
                any_failed = True
            else:
                print(f"[SKIP] clang-tidy: clang-tidy not found ({CLANG_TIDY})", flush=True)
        else:
            r = run_clang_tidy(clang_tasks, args.jobs, args.timeout, args.verbose, use_cache)
            reports.append(r)
            any_failed |= r["failed"]

    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps({"failed": any_failed, "reports": reports}, indent=2) + "\n", encoding="utf-8")

    return 1 if any_failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
