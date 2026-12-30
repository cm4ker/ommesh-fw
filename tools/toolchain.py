"""Unified assembler, linker, QEMU runner, and firmware packager for meshcore_asm.

Supports all 3 architectures (ARM Thumb-2, RISC-V RV32IMAC, Xtensa ESP32-S3) and all 10 boards.
"""
import argparse
import hashlib
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
IS_WINDOWS = os.name == "nt"
EXE = ".exe" if IS_WINDOWS else ""
CACHE_DIR = Path(os.environ.get("MESHCORE_OBJCACHE_DIR") or (ROOT / "build" / ".objcache"))
_CACHE_ENABLED = os.environ.get("MESHCORE_NO_CACHE", "").lower() not in ("1", "true", "yes")
_CACHE_VERSION = "v2"
_INC_RE = re.compile(r'^\s*(?:#\s*include|\.include|\.incbin)\s*["<]([^">]+)[">]', re.MULTILINE)
_BOARD_MACRO_RE = re.compile(r"\bTARGET_BOARD_[A-Z0-9_]+\b")
_ROLE_MACRO_RE = re.compile(r"\bROLE_(?:COMPANION|REPEATER)\b")
_COMMIT_MACRO_RE = re.compile(r"\bOMMESH_BUILD_COMMIT\b")
_CAP_IF_RE = re.compile(r"^\s*#\s*(?:if|elif)\b(.*)$", re.MULTILINE)
_CAP_TOK_RE = re.compile(r"\b(MC_HAS_[A-Z0-9_]+)\b")

_CACHE_LOCK = threading.Lock()
_INSTALLER_LOCK = threading.Lock()
_FILE_META_CACHE: dict[tuple[str, int, int], tuple[str, tuple[str, ...], bool, bool, bool, frozenset[str]]] = {}
_TOOL_SIG_CACHE: dict[str, str] = {}
_CACHE_STATS = {"hits": 0, "misses": 0}

# Production root key fingerprint pinned by nw.ommesh.ru / meshcore-rs releases.
DEFAULT_RELEASE_ROOT = "7da3cdc4aca52140a5e650646d58df737625536027bd16e78fa50f1b88a012ea"
_VER_RE = re.compile(r"^[0-9A-Za-z][0-9A-Za-z.+-]*$")


def default_firmware_version() -> str:
    """Read latest sequential version from compat.json (fallback '1')."""
    p = ROOT / "compat.json"
    if p.is_file():
        try:
            data = json.loads(p.read_text(encoding="utf-8"))
            vers = data.get("versions") or []
            if vers:
                return str(vers[-1]["version"])
        except Exception:
            pass
    return "1"


def resolve_mcfw_version(mcfw_version: str | None = None) -> str:
    ver = (mcfw_version if mcfw_version is not None else os.environ.get("MCFW_VERSION", "")).strip()
    if not ver:
        ver = default_firmware_version()
    if not _VER_RE.match(ver):
        raise ValueError(f"Invalid MCFW_VERSION '{ver}': only [0-9A-Za-z.+-] allowed")
    if len(f"ommesh-fw {ver}".encode("utf-8")) > 31:
        raise ValueError(f"MCFW_VERSION '{ver}' too long: 'ommesh-fw {ver}' exceeds 31 bytes")
    return ver


def mcfw_defines(
    mcfw_counter: int | None = None,
    mcfw_root: str | None = None,
    mcfw_version: str | None = None,
) -> list[str]:
    """Build preprocessor -D flags for MCFW_COUNTER, MCFW_VERSION_STR, and MCFW_ROOT."""
    if mcfw_counter is None:
        raw_ctr = os.environ.get("MCFW_COUNTER", "").strip()
        mcfw_counter = int(raw_ctr, 0) if raw_ctr else 0
    if mcfw_counter < 0 or mcfw_counter > 0xFFFFFFFF:
        raise ValueError(f"MCFW_COUNTER out of u32 range: {mcfw_counter}")

    if mcfw_root is None:
        mcfw_root = os.environ.get("MCFW_ROOT", "").strip()
    else:
        mcfw_root = mcfw_root.strip()
    if mcfw_root.lower() in ("nw", "default", "ommesh"):
        mcfw_root = DEFAULT_RELEASE_ROOT

    ver = resolve_mcfw_version(mcfw_version)
    defs = [f"MCFW_COUNTER={mcfw_counter}", f'MCFW_VERSION_STR="{ver}"']
    if mcfw_root:
        raw = bytes.fromhex(mcfw_root)
        if len(raw) != 32:
            raise ValueError(f"MCFW_ROOT must be 64 hex chars (32 bytes), got {len(raw)} bytes")
        words = struct.unpack("<8I", raw)
        defs.append("MCFW_DEFAULT_ROOT_EN=1")
        for i, w in enumerate(words):
            defs.append(f"MCFW_ROOT_W{i}=0x{w:08X}u")
    else:
        defs.append("MCFW_DEFAULT_ROOT_EN=0")
    return defs


def set_cache_enabled(enabled: bool):
    global _CACHE_ENABLED
    _CACHE_ENABLED = bool(enabled)


def is_cache_enabled() -> bool:
    return _CACHE_ENABLED


def reset_cache_stats():
    with _CACHE_LOCK:
        _CACHE_STATS["hits"] = 0
        _CACHE_STATS["misses"] = 0


def get_cache_stats() -> dict[str, int]:
    with _CACHE_LOCK:
        return dict(_CACHE_STATS)


def _resolve_tool(name: str, env_dir: str, win_fallback: Path | None = None, aliases=()) -> Path:
    custom_dir = os.environ.get(env_dir)
    candidates = (name, *aliases)
    if custom_dir:
        base = Path(custom_dir)
        for cand in candidates:
            p = base / f"{cand}{EXE}"
            if p.exists():
                return p
    if IS_WINDOWS and win_fallback is not None:
        for cand in candidates:
            p = win_fallback / f"{cand}{EXE}"
            if p.exists():
                return p
    for cand in candidates:
        found = shutil.which(cand)
        if found:
            return Path(found)
    if win_fallback is not None and IS_WINDOWS:
        return win_fallback / f"{name}{EXE}"
    return Path(name)


_WIN_LLVM_BIN = Path(r"C:\Program Files\LLVM\bin")
_WIN_XTENSA_BIN = Path(r"C:\Users\cmake\.rustup\toolchains\esp\xtensa-esp-elf\bin")

LLVM_CLANG = _resolve_tool("clang", "LLVM_BIN", _WIN_LLVM_BIN)
LLVM_BIN = Path(os.environ.get("LLVM_BIN") or (LLVM_CLANG.parent if LLVM_CLANG.is_absolute() else _WIN_LLVM_BIN))
LLVM_OBJCOPY = _resolve_tool("llvm-objcopy", "LLVM_BIN", _WIN_LLVM_BIN)
LLVM_SIZE = _resolve_tool("llvm-size", "LLVM_BIN", _WIN_LLVM_BIN)
LLVM_NM = _resolve_tool("llvm-nm", "LLVM_BIN", _WIN_LLVM_BIN)
LD_LLD = _resolve_tool("ld.lld", "LLVM_BIN", _WIN_LLVM_BIN)

XTENSA_GCC = _resolve_tool("xtensa-esp32s3-elf-gcc", "XTENSA_BIN", _WIN_XTENSA_BIN)
XTENSA_BIN = Path(os.environ.get("XTENSA_BIN") or (XTENSA_GCC.parent if XTENSA_GCC.is_absolute() else _WIN_XTENSA_BIN))
XTENSA_ESP32_GCC = _resolve_tool("xtensa-esp32-elf-gcc", "XTENSA_BIN", _WIN_XTENSA_BIN)
XTENSA_ESP32_LD = _resolve_tool("xtensa-esp32-elf-ld", "XTENSA_BIN", _WIN_XTENSA_BIN)
XTENSA_ESP32_OBJDUMP = _resolve_tool("xtensa-esp32-elf-objdump", "XTENSA_BIN", _WIN_XTENSA_BIN)
XTENSA_LD = _resolve_tool("xtensa-esp32s3-elf-ld", "XTENSA_BIN", _WIN_XTENSA_BIN)
XTENSA_OBJCOPY = _resolve_tool("xtensa-esp32s3-elf-objcopy", "XTENSA_BIN", _WIN_XTENSA_BIN)
XTENSA_OBJDUMP = _resolve_tool("xtensa-esp32s3-elf-objdump", "XTENSA_BIN", _WIN_XTENSA_BIN)
XTENSA_NM = _resolve_tool("xtensa-esp32s3-elf-nm", "XTENSA_BIN", _WIN_XTENSA_BIN)
XTENSA_SIZE = _resolve_tool("xtensa-esp32s3-elf-size", "XTENSA_BIN", _WIN_XTENSA_BIN)

ESPTOOL = (
    os.environ.get("ESPTOOL")
    or shutil.which("esptool")
    or shutil.which("esptool.py")
    or (r"C:\tools\reticulum\venv\Scripts\esptool.exe" if IS_WINDOWS else "esptool")
)


def run(cmd, cwd=None, check=True):
    res = subprocess.run([str(c) for c in cmd], cwd=cwd)
    if check and res.returncode != 0:
        raise SystemExit(res.returncode)
    return res.returncode


def win_to_wsl(p: Path) -> str:
    s = str(p.resolve())
    drive = s[0].lower()
    rest = s[2:].replace("\\", "/")
    return f"/mnt/{drive}{rest}"


def _tool_signature(tool: Path) -> str:
    key = str(tool)
    with _CACHE_LOCK:
        sig = _TOOL_SIG_CACHE.get(key)
    if sig is not None:
        return sig
    try:
        st = tool.stat()
        sig = f"{tool.resolve()}:{st.st_size}:{st.st_mtime_ns}"
    except OSError:
        sig = str(tool)
    with _CACHE_LOCK:
        _TOOL_SIG_CACHE[key] = sig
    return sig


def _file_meta(p: Path):
    """Return (sha256_hex, tuple_of_includes, uses_board, uses_role, uses_commit, used_caps) for a file."""
    rp = p.resolve()
    st = rp.stat()
    ckey = (str(rp), st.st_mtime_ns, st.st_size)
    with _CACHE_LOCK:
        cached = _FILE_META_CACHE.get(ckey)
    if cached is not None:
        return cached
    raw = rp.read_bytes()
    digest = hashlib.sha256(raw).hexdigest()
    text = raw.decode("utf-8", errors="ignore")
    incs = tuple(_INC_RE.findall(text))
    uses_board = bool(_BOARD_MACRO_RE.search(text))
    uses_role = bool(_ROLE_MACRO_RE.search(text))
    uses_commit = bool(_COMMIT_MACRO_RE.search(text))
    caps = set()
    for m in _CAP_IF_RE.finditer(text):
        caps.update(_CAP_TOK_RE.findall(m.group(1)))
    meta = (digest, incs, uses_board, uses_role, uses_commit, frozenset(caps))
    with _CACHE_LOCK:
        _FILE_META_CACHE[ckey] = meta
    return meta


def _collect_deps(src: Path, include_dirs: list[Path]):
    """Walk transitive #include / .include / .incbin dependencies of `src`.

    Returns (sorted_deps_list_of_(rel_or_abs, sha256), uses_board, uses_role, uses_commit, used_caps).
    """
    visited: dict[Path, str] = {}
    uses_board = False
    uses_role = False
    uses_commit = False
    used_caps: set[str] = set()
    stack = [src.resolve()]
    while stack:
        cur = stack.pop()
        if cur in visited:
            continue
        if not cur.exists():
            continue
        digest, incs, ub, ur, uc, ucaps = _file_meta(cur)
        visited[cur] = digest
        uses_board |= ub
        uses_role |= ur
        uses_commit |= uc
        if ucaps:
            used_caps.update(ucaps)
        search_dirs = [cur.parent, *include_dirs]
        for inc_name in incs:
            for d in search_dirs:
                cand = (d / inc_name).resolve()
                if cand.is_file():
                    if cand not in visited:
                        stack.append(cand)
                    break
    items = []
    for p, dig in visited.items():
        try:
            rel = p.relative_to(ROOT).as_posix()
        except ValueError:
            rel = str(p)
        items.append((rel, dig))
    items.sort()
    return items, uses_board, uses_role, uses_commit, frozenset(used_caps)


_KEY_LOCKS: dict[str, threading.Lock] = {}


def _get_key_lock(cache_key: str) -> threading.Lock:
    with _CACHE_LOCK:
        lk = _KEY_LOCKS.get(cache_key)
        if lk is None:
            lk = threading.Lock()
            _KEY_LOCKS[cache_key] = lk
        return lk


def _materialize_obj(cached_obj: Path, dst_obj: Path):
    dst_obj.parent.mkdir(parents=True, exist_ok=True)
    if dst_obj.exists():
        try:
            dst_obj.unlink()
        except OSError:
            pass
    try:
        os.link(cached_obj, dst_obj)
    except OSError:
        shutil.copyfile(cached_obj, dst_obj)


def _compute_obj_cache_key(
    kind: str,
    arch: str,
    tool: Path,
    flags: list[str],
    defines: list[str],
    src: Path,
    include_dirs: list[Path],
) -> str:
    deps, uses_board, uses_role, uses_commit, used_caps = _collect_deps(src, include_dirs)
    rel_defs = []
    for d in defines:
        name = d.split("=", 1)[0]
        if name == "OMMESH_BUILD_COMMIT":
            if uses_commit:
                rel_defs.append(d)
        elif name.startswith("TARGET_BOARD_"):
            if uses_board:
                rel_defs.append(d)
        elif name.startswith("ROLE_"):
            if uses_role:
                rel_defs.append(d)
        elif name.startswith("MC_HAS_"):
            if name in used_caps:
                rel_defs.append(d)
        else:
            rel_defs.append(d)
    rel_defs.sort()

    h = hashlib.sha256()
    h.update(f"{_CACHE_VERSION}|{kind}|{arch}|{_tool_signature(tool)}\n".encode("utf-8"))
    h.update(("F:" + "|".join(flags) + "\n").encode("utf-8"))
    h.update(("D:" + "|".join(rel_defs) + "\n").encode("utf-8"))
    for rel, dig in deps:
        h.update(f"{rel}={dig}\n".encode("utf-8"))
    return h.hexdigest()[:32]


def _cached_compile_or_asm(
    kind: str,
    arch: str,
    tool: Path,
    flags: list[str],
    defines: list[str],
    src: Path,
    obj: Path,
    include_dirs: list[Path],
    cmd_builder,
):
    obj.parent.mkdir(parents=True, exist_ok=True)
    if not _CACHE_ENABLED:
        run(cmd_builder(obj))
        return

    cache_key = _compute_obj_cache_key(kind, arch, tool, flags, defines, src, include_dirs)
    cached_obj = CACHE_DIR / f"{arch}_{kind}_{cache_key}.o"
    if cached_obj.is_file():
        with _CACHE_LOCK:
            _CACHE_STATS["hits"] += 1
        _materialize_obj(cached_obj, obj)
        return

    key_lock = _get_key_lock(cache_key)
    with key_lock:
        if cached_obj.is_file():
            with _CACHE_LOCK:
                _CACHE_STATS["hits"] += 1
            _materialize_obj(cached_obj, obj)
            return
        CACHE_DIR.mkdir(parents=True, exist_ok=True)
        tmp_obj = CACHE_DIR / f".tmp_{os.getpid()}_{threading.get_ident()}_{cache_key}.o"
        try:
            run(cmd_builder(tmp_obj))
            try:
                os.replace(tmp_obj, cached_obj)
            except OSError:
                if not cached_obj.is_file():
                    shutil.copyfile(tmp_obj, cached_obj)
                if tmp_obj.exists():
                    tmp_obj.unlink(missing_ok=True)
        except BaseException:
            if tmp_obj.exists():
                tmp_obj.unlink(missing_ok=True)
            raise
        with _CACHE_LOCK:
            _CACHE_STATS["misses"] += 1
        _materialize_obj(cached_obj, obj)


def compile_c(arch: str, src: Path, obj: Path, defines=None, firmware: bool = False, lto: bool = False):
    """Compile a freestanding C source (shared firmware in src/ or QEMU test harness)."""
    inc_dirs = (
        [ROOT / "src" / "include", ROOT / "include"]
        if firmware
        else [ROOT / "src" / "include", ROOT / "include", ROOT / "tests"]
    )
    inc = [f"-I{d}" for d in inc_dirs]
    def_list = [f"ARCH_{arch.upper()}=1", f'OMMESH_BUILD_COMMIT="{_get_build_commit()}"', *(defines or [])]
    opt_flag = "-Oz" if (firmware and arch in ("arm", "rv32")) else "-Os"
    common_flags = [
        "-ffreestanding",
        "-nostdlib",
        "-fno-builtin",
        "-fno-stack-protector",
        "-ffunction-sections",
        "-fdata-sections",
        "-Wall",
        "-Wextra",
        "-Wno-unused-parameter",
        opt_flag,
    ]
    if not firmware:
        # Keep existing test harnesses warning-quiet.
        common_flags = [f for f in common_flags if not f.startswith("-W")]
    # Keep src/runtime/*.c (memcpy/memset/__aeabi_*) native (non-LTO) so LTO never
    # internalizes/GCs runtime primitives before backend intrinsic lowering.
    is_runtime = "runtime" in src.parts
    use_lto = lto and not is_runtime
    if arch == "arm":
        tool = LLVM_CLANG
        arch_flags = ["--target=thumbv7em-none-eabihf", "-mcpu=cortex-m4", "-mthumb"]
        if use_lto:
            arch_flags += ["-flto", "-fmerge-all-constants"]
    elif arch == "rv32":
        tool = LLVM_CLANG
        arch_flags = ["--target=riscv32-unknown-none-elf", "-march=rv32imac", "-mabi=ilp32"]
        if lto:
            arch_flags += ["-msave-restore", "-fmerge-all-constants"]
        if use_lto:
            arch_flags += ["-flto"]
    elif arch == "xtensa":
        # Use LX6 (esp32) GCC so compiler never emits ESP32-S3-only opcodes
        # (e.g. salt/saltu) absent on qemu-xtensa dc232b.
        tool = XTENSA_ESP32_GCC
        arch_flags = []
        if use_lto:
            arch_flags += ["-flto", "-flto-partition=one", "-fconserve-stack", "-finline-limit=0"]
    else:
        raise ValueError(f"Unknown arch: {arch}")

    all_flags = [*arch_flags, *common_flags]
    def_args = [f"-D{d}" for d in def_list]
    cache_kind = "cc_lto" if use_lto else ("cc_fw" if firmware else "cc")
    _cached_compile_or_asm(
        cache_kind,
        arch,
        tool,
        all_flags,
        def_list,
        src,
        obj,
        inc_dirs,
        lambda out_o: [tool, *all_flags, *inc, *def_args, "-c", src, "-o", out_o],
    )


_BUILD_COMMIT = None


def _get_build_commit() -> str:
    env_commit = os.environ.get("OMMESH_BUILD_COMMIT", "").strip()
    if env_commit:
        return env_commit
    global _BUILD_COMMIT
    if _BUILD_COMMIT is None:
        try:
            sha = subprocess.check_output(
                ["git", "rev-parse", "--short=7", "HEAD"],
                cwd=str(ROOT),
                stderr=subprocess.DEVNULL,
                text=True,
            ).strip()
            _BUILD_COMMIT = sha if sha else "dev"
        except Exception:
            _BUILD_COMMIT = "dev"
    return _BUILD_COMMIT


def assemble(arch: str, src: Path, obj: Path, defines=None, mcu: str | None = None):
    inc_dirs = [ROOT / "include", src.parent, ROOT / "build" / "t-echo-installer"]
    inc = [f"-I{d}" for d in inc_dirs]
    def_list = [f'OMMESH_BUILD_COMMIT="{_get_build_commit()}"', *(defines or [])]
    if arch == "arm":
        tool = LLVM_CLANG
        arch_flags = ["--target=thumbv7em-none-eabihf", "-mcpu=cortex-m4", "-mthumb"]
    elif arch == "rv32":
        tool = LLVM_CLANG
        arch_flags = ["--target=riscv32-unknown-none-elf", "-march=rv32imac", "-mabi=ilp32"]
    elif arch == "xtensa":
        tool = XTENSA_ESP32_GCC if mcu == "esp32" else XTENSA_GCC
        arch_flags = []
    else:
        raise ValueError(f"Unknown arch: {arch}")

    def_args = [f"-D{d}" for d in def_list]
    cache_kind = f"asm_{mcu}" if (arch == "xtensa" and mcu == "esp32") else "asm"
    _cached_compile_or_asm(
        cache_kind,
        arch,
        tool,
        arch_flags,
        def_list,
        src,
        obj,
        inc_dirs,
        lambda out_o: [tool, *arch_flags, *inc, *def_args, "-c", src, "-o", out_o],
    )


def link_elf(
    arch: str,
    objs,
    elf: Path,
    ld_script: Path = None,
    entry: str = None,
    firmware: bool = False,
    lto: bool = False,
    ltrans_dir: Path = None,
    mcu: str | None = None,
):
    elf.parent.mkdir(parents=True, exist_ok=True)
    ld_common = ROOT / "boards" / "common"
    if arch in ("arm", "rv32"):
        cmd = [LD_LLD, "--gc-sections"]
        if lto:
            cmd += ["-O2", "--icf=safe"]
            if arch == "rv32" and firmware:
                # Firmware startup.S initializes gp to __global_pointer$; QEMU crt0_rv32.S does not.
                cmd += ["--relax-gp"]
        if ld_script:
            cmd += [f"-L{ld_common}", "-T", ld_script]
        if entry:
            cmd += ["-e", entry]
        cmd += [*objs, "-o", elf]
        run(cmd)
    elif arch == "xtensa":
        if lto:
            link_out = elf
            if ltrans_dir is not None:
                if ltrans_dir.exists():
                    shutil.rmtree(ltrans_dir)
                ltrans_dir.mkdir(parents=True, exist_ok=True)
                # Keep -save-temps=obj LTO artifacts (.ltrans*.o) inside build/<board>-<role>/ltrans/
                # so dist/ stays clean and verify_xtensa_disasm can inspect all LTO machine code.
                link_out = ltrans_dir / elf.name
            cmd = [
                XTENSA_ESP32_GCC,
                "-ffreestanding",
                "-nostdlib",
                "-nostartfiles",
                "-fno-builtin",
                "-fno-stack-protector",
                "-Os",
                "-flto",
                "-flto-partition=one",
                "-fconserve-stack",
                "-finline-limit=0",
            ]
            if ltrans_dir is not None:
                cmd += ["-save-temps=obj"]
            cmd += ["-Wl,--gc-sections", "-Wl,--sort-section=alignment"]
            if ld_script:
                cmd += [f"-Wl,-L{ld_common}", f"-Wl,-T{ld_script}"]
            if entry:
                cmd += [f"-Wl,-e,{entry}"]
            cmd += [*objs, "-o", link_out]
            run(cmd, cwd=ltrans_dir)
            if link_out != elf:
                shutil.copy2(link_out, elf)
        else:
            ld_tool = XTENSA_ESP32_LD if mcu == "esp32" else XTENSA_LD
            cmd = [ld_tool, "--gc-sections"]
            if ld_script:
                cmd += [f"-L{ld_common}", "-T", ld_script]
            if entry:
                cmd += ["-e", entry]
            cmd += [*objs, "-o", elf]
            run(cmd)
    else:
        raise ValueError(f"Unknown arch: {arch}")


def _qemu_bin(target: str) -> str:
    return shutil.which(f"qemu-{target}-static") or shutil.which(f"qemu-{target}") or f"qemu-{target}-static"


def qemu_cmd(arch: str, elf: Path) -> list[str]:
    if IS_WINDOWS:
        wsl_elf = win_to_wsl(elf)
        if arch == "arm":
            return ["wsl", "-d", "Ubuntu", "--", "qemu-arm-static", wsl_elf]
        elif arch == "rv32":
            return ["wsl", "-d", "Ubuntu", "--", "qemu-riscv32-static", wsl_elf]
        elif arch == "xtensa":
            return ["wsl", "-d", "Ubuntu", "--", "qemu-xtensa-static", "-cpu", "dc232b", wsl_elf]
        else:
            raise ValueError(f"Unknown arch: {arch}")
    else:
        elf_str = str(elf.resolve())
        if arch == "arm":
            return [_qemu_bin("arm"), elf_str]
        elif arch == "rv32":
            return [_qemu_bin("riscv32"), elf_str]
        elif arch == "xtensa":
            return [_qemu_bin("xtensa"), "-cpu", "dc232b", elf_str]
        else:
            raise ValueError(f"Unknown arch: {arch}")


def run_qemu(arch: str, elf: Path) -> int:
    return run(qemu_cmd(arch, elf), check=False)


_WSL_LAUNCH_LOCK = threading.Lock()
_WSL_SEM = threading.Semaphore(3)


def _is_wsl_transient_error(res: subprocess.CompletedProcess) -> bool:
    if not IS_WINDOWS or res.returncode == 0:
        return False
    raw = (res.stdout or "") + "\n" + (res.stderr or "")
    cleaned = raw.replace("\x00", "")
    return "Wsl/Service" in cleaned or "E_UNEXPECTED" in cleaned or res.returncode in (-1, 4294967295)


def run_qemu_capture(arch: str, elf: Path) -> subprocess.CompletedProcess:
    cmd = qemu_cmd(arch, elf)
    if not IS_WINDOWS:
        return subprocess.run(cmd, capture_output=True, text=True)
    # Windows WSL service can return transient E_UNEXPECTED if too many wsl.exe
    # instances cold-launch on the exact same millisecond. Limit concurrency & retry.
    import time
    last_res = None
    for attempt in range(3):
        with _WSL_SEM:
            with _WSL_LAUNCH_LOCK:
                time.sleep(0.03)
            res = subprocess.run(cmd, capture_output=True, text=True)
        last_res = res
        if not _is_wsl_transient_error(res):
            return res
        time.sleep(0.25 * (attempt + 1))
    return last_res


def build_qemu_elf(arch: str, sources, elf: Path, defines=None) -> Path:
    out_dir = elf.parent
    out_dir.mkdir(parents=True, exist_ok=True)
    objs = []
    for idx, s in enumerate(sources):
        src_path = Path(s)
        if not src_path.is_absolute():
            src_path = (ROOT / src_path).resolve()
        obj = out_dir / f"{idx}_{src_path.stem}.o"
        if src_path.suffix.lower() == ".c":
            is_fw = str(src_path).startswith(str((ROOT / "src").resolve()))
            compile_c(arch, src_path, obj, defines=defines, firmware=is_fw)
        else:
            assemble(arch, src_path, obj, defines=defines)
        objs.append(obj)
    link_elf(arch, objs, elf, entry="_start")
    return elf


def size_elf(arch: str, elf: Path) -> str:
    tool = XTENSA_SIZE if arch == "xtensa" else LLVM_SIZE
    res = subprocess.run([str(tool), str(elf)], capture_output=True, text=True, check=True)
    return res.stdout.strip()


def package_uf2(elf: Path, uf2_path: Path, bin_path: Path = None, zero_crc: bool = True, dfu_zip_path: Path = None):
    uf2_path.parent.mkdir(parents=True, exist_ok=True)
    cmd = [sys.executable, ROOT / "tools" / "elf2uf2.py", elf, uf2_path]
    if bin_path:
        cmd += ["--bin", bin_path]
    if dfu_zip_path:
        cmd += ["--dfu-zip", dfu_zip_path]
    if zero_crc:
        cmd += ["--zero-crc"]
    run(cmd)


def package_esp_bin(chip: str, elf: Path, bin_path: Path, flash_size: str = "4MB"):
    bin_path.parent.mkdir(parents=True, exist_ok=True)
    cmd = [
        ESPTOOL, "--chip", chip, "elf2image",
        "--flash_mode", "dio",
        "--flash_freq", "40m",
        "--flash_size", flash_size,
        "--output", bin_path, elf,
    ]
    run(cmd)


BOARDS = {
    "promicro":     {"arch": "arm",    "mcu": "nrf52840", "radio": "sx1262", "roles": ["repeater", "companion"], "pkg": "uf2",     "has_wifi": False, "has_display": True,  "has_sw_ble": False},
    "t-echo":       {"arch": "arm",    "mcu": "nrf52840", "radio": "sx1262", "roles": ["repeater", "companion"], "pkg": "uf2",     "has_wifi": False, "has_display": True,  "has_sw_ble": False},
    "t114":         {"arch": "arm",    "mcu": "nrf52840", "radio": "sx1262", "roles": ["repeater", "companion"], "pkg": "uf2",     "has_wifi": False, "has_display": True,  "has_sw_ble": False},
    "t096":         {"arch": "arm",    "mcu": "nrf52840", "radio": "sx1262", "roles": ["companion"],             "pkg": "uf2",     "has_wifi": False, "has_display": True,  "has_sw_ble": False},
    "mesh-pocket":  {"arch": "arm",    "mcu": "nrf52840", "radio": "sx1262", "roles": ["companion"],             "pkg": "uf2",     "has_wifi": False, "has_display": True,  "has_sw_ble": False},
    "xiao-c6":      {"arch": "rv32",   "mcu": "esp32c6",  "radio": "lr2021", "roles": ["repeater", "companion"], "pkg": "esp32c6", "has_wifi": True,  "has_display": False, "has_sw_ble": True,  "flash_size": "4MB"},
    "heltec-v4":    {"arch": "xtensa", "mcu": "esp32s3",  "radio": "sx1262", "roles": ["repeater", "companion"], "pkg": "esp32s3", "has_wifi": True,  "has_display": True,  "has_sw_ble": True,  "flash_size": "16MB"},
    "heltec-v4-r8": {"arch": "xtensa", "mcu": "esp32s3",  "radio": "sx1262", "roles": ["repeater", "companion"], "pkg": "esp32s3", "has_wifi": True,  "has_display": True,  "has_sw_ble": True,  "flash_size": "16MB"},
    "heltec-v3":    {"arch": "xtensa", "mcu": "esp32s3",  "radio": "sx1262", "roles": ["repeater", "companion"], "pkg": "esp32s3", "has_wifi": True,  "has_display": True,  "has_sw_ble": True,  "flash_size": "8MB"},
    "heltec-paper": {"arch": "xtensa", "mcu": "esp32s3",  "radio": "sx1262", "roles": ["repeater", "companion"], "pkg": "esp32s3", "has_wifi": True,  "has_display": True,  "has_sw_ble": True,  "flash_size": "8MB"},
    "t3s3":         {"arch": "xtensa", "mcu": "esp32s3",  "radio": "sx1262", "roles": ["repeater", "companion"], "pkg": "esp32s3", "has_wifi": True,  "has_display": True,  "has_sw_ble": True,  "flash_size": "4MB"},
    "m5stack-e22":  {"arch": "xtensa", "mcu": "esp32",    "radio": "sx1262", "roles": ["repeater", "companion"], "pkg": "esp32",   "has_wifi": False, "has_display": True,  "has_sw_ble": False, "flash_size": "4MB"},
}


def board_cap_defines(board: str) -> list[str]:
    """Return centralized board capability -D macros derived from BOARDS[board]."""
    cfg = BOARDS[board]
    return [
        f"MC_HAS_WIFI={1 if cfg['has_wifi'] else 0}",
        f"MC_HAS_DISPLAY={1 if cfg['has_display'] else 0}",
        f"MC_HAS_SW_BLE={1 if cfg['has_sw_ble'] else 0}",
    ]


def resolve_module_source(arch: str, sub: str, name: str) -> Path:
    """Resolve a module source: prefer shared src/<sub>/<name>.c, else arch/<arch>/<sub>/<name>.S."""
    c_path = ROOT / "src" / sub / f"{name}.c"
    if c_path.exists():
        return c_path
    return ROOT / "arch" / arch / sub / f"{name}.S"


def list_arch_sources(arch: str, sub: str, mcu: str | None = None):
    """Collect sources for subsystem `sub`: arch/<arch>/<sub>/*.S overlaid with shared src/<sub>/*.c."""
    by_stem: dict[str, Path] = {}
    arch_sub = f"hal_{mcu}" if (sub == "hal" and arch == "xtensa" and mcu == "esp32") else sub
    d_arch = ROOT / "arch" / arch / arch_sub
    if d_arch.exists():
        for p in sorted(d_arch.glob("*.S")):
            by_stem[p.stem] = p
    d_c = ROOT / "src" / sub
    if d_c.exists():
        for p in sorted(d_c.glob("*.c")):
            by_stem[p.stem] = p
    return [by_stem[k] for k in sorted(by_stem)]


def collect_board_sources(board: str, role: str):
    cfg = BOARDS[board]
    arch = cfg["arch"]
    mcu = cfg.get("mcu")
    srcs = []
    rt_dir = ROOT / "src" / "runtime"
    if rt_dir.exists():
        srcs.extend(sorted(rt_dir.glob("*.c")))
    subs = ("crypto", "core", "ota", "ble", "proto", "net", "hal") if cfg["has_wifi"] else ("crypto", "core", "ota", "ble", "proto", "hal")
    for sub in subs:
        for p in list_arch_sources(arch, sub, mcu=mcu):
            # Exclude companion-only core modules from repeater firmware so weak
            # guards never bind to comp_state.o (~56 KB dead BSS).
            if role == "repeater" and sub == "core" and (p.name == "companion.c" or p.name.startswith("comp_")):
                continue
            # Boards using SoftDevice S140 (has_sw_ble=False) keep arch/arm/ble/p256.S only.
            if not cfg["has_sw_ble"] and sub == "ble" and p.suffix.lower() == ".c":
                continue
            # Headless boards (has_display=False) exclude UI engine/canvas/resources.
            if not cfg["has_display"] and sub == "proto" and p.name.startswith("ui_"):
                continue
            srcs.append(p)
    radio_file = resolve_module_source(arch, "radio", cfg["radio"])
    if radio_file.exists():
        srcs.append(radio_file)
    app_common = resolve_module_source(arch, "app", "app_common")
    if app_common.exists():
        srcs.append(app_common)
    app_runtime = resolve_module_source(arch, "app", "app_runtime")
    if app_runtime.exists():
        srcs.append(app_runtime)
    app_file = resolve_module_source(arch, "app", f"app_{role}")
    if app_file.exists():
        srcs.append(app_file)
    board_dir = ROOT / "boards" / board
    if board_dir.exists():
        for f in sorted(board_dir.glob("*.S")):
            if f.name != "installer.S":
                srcs.append(f)
    return srcs


def build_installer(board: str, quiet: bool = False):
    """Build standalone pure-ASM nRF52840 OTA installer (promicro @ 0xEA000, t-echo @ 0xED000)."""
    inst_src = ROOT / "boards" / board / "installer.S"
    inst_ld = ROOT / "boards" / board / "installer.ld"
    if not inst_src.exists() or not inst_ld.exists():
        return None
    with _INSTALLER_LOCK:
        out_dir = ROOT / "build" / f"{board}-installer"
        out_dir.mkdir(parents=True, exist_ok=True)
        dist_dir = ROOT / "dist"
        dist_dir.mkdir(parents=True, exist_ok=True)
        tag = f"{os.getpid()}-{threading.get_ident()}"
        obj = out_dir / f"installer.{tag}.o"
        elf_tmp = out_dir / f"{board}-installer.{tag}.elf"
        bin_tmp = out_dir / f"{board}-installer.{tag}.bin"
        bin_tmp_dist = dist_dir / f"{board}-installer.{tag}.bin"
        try:
            assemble("arm", inst_src, obj, defines=[f"TARGET_BOARD_{board.upper().replace('-', '_')}=1"])
            link_elf("arm", [obj], elf_tmp, ld_script=inst_ld)
            run([LLVM_OBJCOPY, "-O", "binary", elf_tmp, bin_tmp])
            shutil.copy2(bin_tmp, bin_tmp_dist)
            elf = dist_dir / f"{board}-installer.elf"
            bin_path = dist_dir / f"{board}-installer.bin"
            os.replace(bin_tmp, out_dir / f"{board}-installer.bin")
            os.replace(bin_tmp_dist, bin_path)
            elf_tmp_dist = dist_dir / f"{board}-installer.{tag}.elf"
            shutil.copy2(elf_tmp, elf_tmp_dist)
            os.replace(elf_tmp_dist, elf)
            if not quiet:
                print(f"[OK] {board}-installer (arm):")
                print(size_elf("arm", elf))
            return bin_path
        finally:
            obj.unlink(missing_ok=True)
            elf_tmp.unlink(missing_ok=True)
            bin_tmp.unlink(missing_ok=True)
            bin_tmp_dist.unlink(missing_ok=True)


def nrf_max_app_size(board: str, role: str) -> int | None:
    """Largest image that does not overlap the OTA staging area in internal flash (None = external)."""
    if board == "t-echo":
        return None
    if board not in BOARDS or BOARDS[board]["mcu"] != "nrf52840":
        return None
    return (0x60000 if role == "repeater" else 0x57000) - 0x26000


def nrf_stage_cap(board: str, role: str) -> int | None:
    """In-place internal-flash OTA staging capacity in bytes (None = external QSPI / dual-slot)."""
    if board == "t-echo":
        return None
    if board not in BOARDS or BOARDS[board]["mcu"] != "nrf52840":
        return None
    if role == "repeater":
        return 0x38000 if board == "t096" else 0x78000
    return 0x33000


NRF_T096_LEGACY_STAGE_CAP = 0x31000  # T096 companion staging cap in releases <= r363


def check_nrf_delta_fits(
    board: str,
    role: str,
    new_bin_size: int,
    patch_size: int,
    stage_cap: int | None = None,
) -> tuple[bool, int, int]:
    """Verify exact in-place delta staging room: align4k(patch) + align4k(new_bin) <= cap."""
    cap = nrf_stage_cap(board, role) if stage_cap is None else stage_cap
    araw = (new_bin_size + 4095) & ~4095
    asize = (patch_size + 4095) & ~4095
    need = araw + asize
    if cap is None:
        return True, need, 0
    return need <= cap, need, cap


def check_nrf_staging_room(board: str, role: str, size: int) -> None:
    """An update is staged right behind the application: a larger image would erase itself."""
    limit = nrf_max_app_size(board, role)
    padded = (size + 255) & ~255
    if limit is not None and padded > limit:
        raise RuntimeError(
            f"{board}-{role}: image of {padded} B overlaps the OTA staging area (limit {limit} B)"
        )


def build_board(board: str, role: str, quiet: bool = False,
                mcfw_counter: int | None = None, mcfw_root: str | None = None,
                mcfw_version: str | None = None, dist_dir: Path | None = None):
    cfg = BOARDS[board]
    arch = cfg["arch"]
    if board == "t-echo":
        build_installer("t-echo", quiet=True)
    out_dir = ROOT / "build" / f"{board}-{role}"
    dist_dir = Path(dist_dir) if dist_dir is not None else (ROOT / "dist")
    dist_dir.mkdir(parents=True, exist_ok=True)

    srcs = collect_board_sources(board, role)
    if not srcs:
        raise RuntimeError(f"No assembly sources found for {board}-{role}")

    role_macro = f"ROLE_{role.upper()}=1"
    board_macro = f"TARGET_BOARD_{board.upper().replace('-', '_')}=1"
    cap_macros = board_cap_defines(board)
    rel_macros = mcfw_defines(mcfw_counter=mcfw_counter, mcfw_root=mcfw_root, mcfw_version=mcfw_version)
    asm_rel_macros = [
        d[:-1] if d.startswith("MCFW_ROOT_W") and d.endswith("u") else d
        for d in rel_macros
    ]
    use_lto = os.environ.get("MESHCORE_LTO", "").lower() in ("1", "true", "yes")
    obj_root = out_dir / "obj"
    if obj_root.exists():
        shutil.rmtree(obj_root)
    ltrans_dir = (out_dir / "ltrans") if arch == "xtensa" else None
    if ltrans_dir is not None and ltrans_dir.exists() and not use_lto:
        shutil.rmtree(ltrans_dir)
    objs = []
    for s in srcs:
        rel = s.relative_to(ROOT).with_suffix(".o")
        obj = obj_root / rel
        if s.suffix.lower() == ".c":
            compile_c(arch, s, obj, defines=[role_macro, board_macro, *cap_macros, *rel_macros], firmware=True, lto=use_lto)
        else:
            assemble(arch, s, obj, defines=[role_macro, board_macro, *cap_macros, *asm_rel_macros], mcu=cfg.get("mcu"))
        objs.append(obj)

    ld_script = ROOT / "boards" / board / "linker.ld"
    if not ld_script.exists():
        ld_script = ROOT / "arch" / arch / "hal" / "linker.ld"
    elf = dist_dir / f"{board}-{role}.elf"
    link_elf(arch, objs, elf, ld_script=ld_script, firmware=True, lto=use_lto, ltrans_dir=ltrans_dir if use_lto else None, mcu=cfg.get("mcu"))

    if cfg["pkg"] == "uf2":
        zip_path = (dist_dir / f"{board}-{role}.zip") if (board == "promicro" and role == "companion") else None
        package_uf2(elf, dist_dir / f"{board}-{role}.uf2", dist_dir / f"{board}-{role}.bin", dfu_zip_path=zip_path)
        check_nrf_staging_room(board, role, (dist_dir / f"{board}-{role}.bin").stat().st_size)
    else:
        package_esp_bin(cfg["pkg"], elf, dist_dir / f"{board}-{role}.bin", cfg.get("flash_size", "4MB"))

    if not quiet:
        print(f"[OK] {board}-{role} ({arch}):")
        print(size_elf(arch, elf))


def main():
    ap = argparse.ArgumentParser(description="ommesh-fw build & QEMU runner")
    ap.add_argument("--no-cache", action="store_true", help="Disable incremental .o object cache")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p_build = sub.add_parser("build", help="Build one or all board images")
    p_build.add_argument("--board", default="all", help="Board name or 'all'")
    p_build.add_argument("--role", default="all", help="repeater, companion, or 'all'")
    p_build.add_argument("--version", default=None,
                         help="Firmware version string (MCFW_VERSION, default env or compat.json)")
    p_build.add_argument("--counter", type=lambda s: int(s, 0), default=None,
                         help="Monotonic release build counter (MCFW_COUNTER, default env or 0)")
    p_build.add_argument("--root", default=None,
                         help="Compiled-in default root key fingerprint (64 hex or 'nw', default env or none)")
    p_build.add_argument("--dist-dir", type=Path, default=None,
                         help="Output directory for built .elf/.bin/.uf2 (default: dist/)")
    p_build.add_argument("--no-cache", action="store_true", help="Disable incremental .o object cache")

    p_qemu = sub.add_parser("qemu", help="Assemble, link and run a QEMU test ELF")
    p_qemu.add_argument("arch", choices=["arm", "rv32", "xtensa"])
    p_qemu.add_argument("sources", nargs="+", type=Path)
    p_qemu.add_argument("--out", type=Path, default=None)
    p_qemu.add_argument("--no-cache", action="store_true", help="Disable incremental .o object cache")

    args = ap.parse_args()
    if getattr(args, "no_cache", False):
        set_cache_enabled(False)
    if args.cmd == "build":
        targets = list(BOARDS.keys()) if args.board == "all" else [args.board]
        for b in targets:
            roles = BOARDS[b]["roles"] if args.role == "all" else [args.role]
            for r in roles:
                if r in BOARDS[b]["roles"]:
                    build_board(b, r, mcfw_counter=args.counter, mcfw_root=args.root,
                                mcfw_version=args.version, dist_dir=args.dist_dir)
        if args.board == "all":
            for inst_board in ("promicro", "t-echo"):
                build_installer(inst_board)
    elif args.cmd == "qemu":
        out_dir = args.out.parent if args.out else (ROOT / "build" / f"test_{args.arch}_{os.getpid()}")
        elf = args.out or (out_dir / "test.elf")
        build_qemu_elf(args.arch, args.sources, elf)
        rc = run_qemu(args.arch, elf)
        sys.exit(rc)


if __name__ == "__main__":
    main()
