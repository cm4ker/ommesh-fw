"""Extended ESP32-S3 coexistence checks. All optional ROM data stays in a
temporary QEMU test executable. No device, network, or firmware build needed.
"""
import argparse
import concurrent.futures
import hashlib
import re
import struct
import subprocess
import tempfile
from pathlib import Path

import toolchain as tc


ROOT = Path(__file__).resolve().parents[1]
S3_SHA256 = "c0ce0f338d1de1bdc6efbef1591779a2a42c1ab7d759d3c6ae8ae63a7dd34cfd"


def timer_object(path, work):
    """Relocate just the ROM timer instructions and their literals.

    Guest address space ends at 0x3fffffff. Shift the ROM from 0x40000000
    to 0x01000000 and the register array from 0x60000000 to 0x02000000.
    No instruction is edited. The pinned ELF is esp-rom-elfs-20241011.
    """
    elf = path.read_bytes()
    if hashlib.sha256(elf).hexdigest() != S3_SHA256:
        raise ValueError("Expected esp32s3_rev0_rom.elf from esp-rom-elfs-20241011")
    # PT_LOAD at file offset 0x1400 maps to 0x40000400 in this ELF.
    data = bytearray(0x394c8)
    for start, end in [(0x5be8, 0x5c0c), (0x34b48, 0x34b4c), (0x34bd0, 0x34bd4),
                       (0x34bf8, 0x34bfc), (0x35954, 0x35958), (0x3646c, 0x36470),
                       (0x387d8, 0x387dc), (0x38900, 0x38904), (0x393f8, 0x394c8)]:
        data[start:end] = elf[start + 0x1000:end + 0x1000]
    for offset, old, new in [(0x5be8, 0x400394a8, 0x010394a8),
                             (0x5bf4, 0x40039488, 0x01039488),
                             (0x5c00, 0x40039404, 0x01039404),
                             (0x387d8, 0x60035000, 0x02035000),
                             (0x393f8, 0x600350a8 >> 3, 0x020350a8 >> 3),
                             (0x39400, 0x600350ac, 0x020350ac)]:
        if struct.unpack_from("<I", data, offset)[0] != old:
            raise ValueError(f"Unexpected ROM literal at {offset:#x}")
        struct.pack_into("<I", data, offset, new)
    (work / "timer.bin").write_bytes(data)
    (work / "timer.S").write_text('.section .coex_rom,"ax"\n.globl timer_base\ntimer_base:\n.incbin "timer.bin"\n')
    # Compile directly so no ROM contents ever enter the project object cache.
    subprocess.run([tc.XTENSA_GCC, "-c", "timer.S", "-o", "timer.o"], cwd=work, check=True)
    return [work / "timer.o", "--section-start=.coex_rom=0x01000000",
            "--section-start=.coex_mmio=0x02000000", "-u", "timer_base"]


def build(work, rom, sweep):
    sources = [ROOT / s for s in ("arch/xtensa/core/xt_div.S", "tests/crt0_xtensa.S",
                                  "tests/test_runtime.c", "src/app/app_common.c", "src/ble/att.c",
                                  "tests/coex_xtensa_wrap.S", "tests/test_coex_xtensa.c")]
    sources.extend(sorted((ROOT / "src/runtime").glob("*.c")))
    flags = ["COEX_ROM_ELF=1"] if rom else []
    if sweep:
        flags.append("COEX_SWEEP=1")
    objects = []
    for src in sources:
        obj = work / (src.stem + ".o")
        if src.suffix == ".S":
            tc.assemble("xtensa", src, obj, defines=flags)
        else:
            tc.compile_c("xtensa", src, obj, defines=flags, firmware="src" in src.parts)
        objects.append(obj)
    if rom:
        objects.extend(timer_object(rom, work))
    files = []
    for i in range(1, 5 if sweep else 2):
        out = work / f"coex-{i}.elf"
        subprocess.run([tc.XTENSA_LD, "--gc-sections", "-e", "_start", *objects,
                        f"--defsym=coex_worker={i}", "-o", out], check=True)
        files.append(out)
    return files


def run_worker(elf):
    p = tc.run_qemu_capture("xtensa", elf)
    print(p.stdout, end="", flush=True)
    if p.returncode:
        raise RuntimeError(f"{elf.name} failed ({p.returncode}) {p.stderr}")
    return p.stdout


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rom-elf", type=Path, help="Local esp32s3_rev0_rom.elf")
    parser.add_argument("--billion", action="store_true", help="Run four 250-million-case shards")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        files = build(Path(tmp), args.rom_elf, args.billion)
        print("Timer backend:", "ESP32-S3 ROM" if args.rom_elf else "mock", flush=True)
        with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
            results = list(pool.map(run_worker, files))
        if args.billion:
            rows = [list(map(int, re.findall(r"\d+", s))) for s in results]
            if [r[0] for r in rows] != [4, 6, 9, 10] or any(len(r) != 5 for r in rows):
                raise RuntimeError("Missing or repeated worker")
            _, handovers, grants, cases, admitted = map(sum, zip(*rows))
            if cases != 10**9 or handovers != 10**7:
                raise RuntimeError("Incomplete matrix")
            print(f"[PASS] {handovers=} {grants=} {cases=} {admitted=} denied={cases-admitted}")


if __name__ == "__main__":
    main()
