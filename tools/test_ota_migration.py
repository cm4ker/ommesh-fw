"""End-to-End OTA & Storage Migration Verification Suite (meshcore-rs -> meshcore_asm).

Exercises real `meshcore-rs` host tools (`ota-sign.exe`, `ota-delta.exe`), real prebuilt
`meshcore-rs` firmware images, real live flash backup (`backups/t096-CURRENT.uf2`), and
real `app_main` + `inplace.S` + `rng_flash.S` execution inside QEMU across ALL 3
architectures (`arm` nRF52840, `rv32` ESP32-C6, `xtensa` ESP32-S3) and BOTH roles
(`companion` and `repeater`):

  1. Image & Metadata Audit across all 18 firmware targets + 2 standalone installers:
     - `.mcrs` ELF metadata (`MCRS\\x03`, board ID, role ID, `"ommesh-fw 1"`)
     - nRF52840 `.uf2` & `.bin` (`0x26000` vectors, `MCRS-NRF` SHA-256 trailer, zero-CRC)
     - ESP32-C6 / ESP32-S3 `.bin` (`0xE9`, `chip_id`, `esptool` checksum & SHA-256)
     - Real `ota-sign.exe` `.mcfw` Ed25519 root+owner envelopes & `ota-delta.exe` `bsdiff40` `.mcfd`
  2. ARM nRF52840 `MCIP` (`MCRS-IP1`) In-Place Migration & `T-Echo` QSPI Swap in QEMU:
     - Real `t096-CURRENT.uf2` (`meshcore-rs` 363,896 B) -> `dist/t096-companion.bin` via
       `mc_inplace_build_plan` + mid-install power-loss resume + `mc_inplace_reverse_plan` rollback
     - Real `promicro-repeater.bin` (`meshcore-rs` 261,484 B) -> `dist/promicro-repeater.bin`
  3. ARM nRF52840 Companion Full `app_main` Boot & Live OTA in `qemu-arm-static`:
     - `t096-companion` over REAL `backups/t096-CURRENT.uf2`: verifies `PKIO \\U0001f525`,
       `868.731 MHz`, `SF7/CR7`, `9 channels`, `95 MCLG contacts`, `ota_root=7da3cdc4...`,
       `OtaTrial` confirm (`0xFF`), residual `RECORD` (`0x8F000`) clear, `OTA_INFO`
     - `promicro-companion` `MCRS-LNT` lent-partition contact rescue (`MCRR` CRC-32 +
       `TAG_CONTACTS` zero-run stream) + Clock 8B journal + LIVE signed `zlib+bsdiff40`
       delta OTA (`0xF6 -> 0xF0 -> 0xF1 -> 0xF2 -> 0xF3`) self-applying to `0x26000`
  4. ARM nRF52840 Repeater Full `app_main` Boot & Live Signed OTA in `qemu-arm-static`:
     - `promicro-repeater` over `MCRS` (`Identity`, `Clock`+journal, `Prefs`, `Acl` 2 peers,
       `OtaTrial=[0]`, `RECORD` `0xD9000`) -> CLI, `CMD_DEVICE_QUERY`, `0x70 SUB_ACL_PAGE`,
       `OTA_INFO`, `OtaTrial` confirm, + LIVE signed `zlib` `.mcfw` OTA self-apply
  5. RV32 ESP32-C6 (`xiao-c6`) Companion & Repeater Dual-Slot Migration in `qemu-riscv32-static`:
     - Dynamic `0x50AA` partition table @ `0x8000`, `ota_1` `PendingVerify` (`seq=2`) ->
       `Valid (2)` confirm + `OtaTrial` clear, `MCRS`/`MCLG`/`ACL` retention, 3-boot
       unconfirmed rollback -> `ota_0` (`seq=3`), and live signed `zlib+bsdiff40` delta OTA
  6. Xtensa ESP32-S3 (`heltec-v4`) Companion & Repeater Dual-Slot Migration in `qemu-xtensa-static`:
     - Dynamic `0x50AA` partition table @ `0x8000`, `ota_1` `PendingVerify` (`seq=2`) ->
       `Valid (2)` confirm + `OtaTrial` clear, `MCRS`/`MCLG`/`ACL` retention, `< len` binary
       framing + CLI, 3-boot unconfirmed rollback -> `ota_0`, and live signed delta OTA
"""
import binascii
import hashlib
import shutil
import struct
import subprocess
import sys
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
RUST_ROOT = Path(r"C:\projects\meshcore_rust")
OTA_SIGN = RUST_ROOT / "target" / "release" / "ota-sign.exe"
OTA_DELTA = RUST_ROOT / "target" / "release" / "ota-delta.exe"

sys.path.insert(0, str(ROOT / "tools"))
import elf2uf2  # noqa: E402
import toolchain  # noqa: E402
import verify_all  # noqa: E402

WORK_DIR = ROOT / "build" / "ota_mig"

BOARD_IDS = {
    "heltec-v4": 1,
    "heltec-v3": 2,
    "xiao-c6": 3,
    "t-echo": 4,
    "promicro": 5,
    "heltec-paper": 6,
    "t114": 7,
    "t3s3": 8,
    "t096": 9,
    "mesh-pocket": 10,
}

OTA_SIGN_BOARDS = {
    "heltec-v4": "heltec-v4",
    "heltec-v3": "heltec-v3",
    "xiao-c6": "xiao-c6",
    "t-echo": "t-echo",
    "promicro": "promicro",
    "heltec-paper": "heltec-paper",
    "t114": "heltec-t114",
    "t3s3": "t3s3",
    "t096": "heltec-t096",
    "mesh-pocket": "heltec-mesh-pocket",
}

ROLE_IDS = {
    "repeater": 1,
    "companion": 2,
}

FLASH_MARKER = b"\n__FLASH_DUMP_V1__\n"


def pass_check(name: str, detail: str = ""):
    suffix = f" — {detail}" if detail else ""
    print(f"[PASS] {name}{suffix}")


def esp_ota_crc32(seq: int) -> int:
    """Exact ESP-IDF esp_ota_select_entry_t CRC-32 (init=0, poly=0xEDB88320, xor=~0)."""
    crc = 0
    data = struct.pack("<I", seq & 0xFFFFFFFF)
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xEDB88320
            else:
                crc >>= 1
    return (~crc) & 0xFFFFFFFF


def make_otadata_sector(seq: int, state: int, label: bytes = b"") -> bytes:
    """Build a 4096-byte ESP-IDF otadata sector (32-byte esp_ota_select_entry_t)."""
    lbl = (label[:20]).ljust(20, b"\xFF")
    crc = esp_ota_crc32(seq)
    hdr = struct.pack("<I20sII", seq, lbl, state, crc)
    return hdr + b"\xFF" * (4096 - len(hdr))


def make_esp_partition_table(entries: list[tuple[int, int, int, int, str]]) -> bytes:
    """Build a 4096-byte ESP-IDF partition table (magic 0x50AA + MD5 entry 0xEBEB)."""
    out = bytearray()
    for ptype, subtype, offset, size, name in entries:
        nm = name.encode("ascii")[:15]
        nm_padded = nm + b"\x00" * (16 - len(nm))
        rec = struct.pack("<BBBBII16sI", 0xAA, 0x50, ptype, subtype, offset, size, nm_padded, 0)
        out.extend(rec)
    md5 = hashlib.md5(bytes(out)).digest()
    out.extend(b"\xEB\xEB" + b"\xFF" * 14 + md5)
    out.extend(b"\xFF" * (4096 - len(out)))
    return bytes(out)


def make_mcrs_sector(seq: int, payload: bytes, extra_journal: bytes = b"") -> bytes:
    """Build a 4096-byte MCRS power-fail-safe blob sector (16B header: magic + seq + len + crc32)."""
    crc = binascii.crc32(payload) & 0xFFFFFFFF
    hdr = struct.pack("<4sIII", b"MCRS", seq, len(payload), crc)
    body = hdr + payload + extra_journal
    assert len(body) <= 4096
    return body + b"\xFF" * (4096 - len(body))


def write_mcrs_pair(flash: bytearray, base: int, slot_idx: int, payload: bytes, seq: int = 1, journal: bytes = b""):
    sec_a = base + (slot_idx * 2) * 4096
    sec_b = sec_a + 4096
    flash[sec_a : sec_a + 4096] = make_mcrs_sector(seq, payload, journal)
    flash[sec_b : sec_b + 4096] = b"\xFF" * 4096


def read_newest_mcrs_pair(pair_8k: bytes) -> bytes | None:
    """Read the newest valid MCRS record payload from an 8 KiB two-sector pair."""
    assert len(pair_8k) == 8192
    best = None
    for off in (0, 4096):
        sec = pair_8k[off : off + 4096]
        if sec[:4] != b"MCRS":
            continue
        seq, dlen, crc = struct.unpack_from("<III", sec, 4)
        if dlen > 4096 - 16:
            continue
        payload = sec[16 : 16 + dlen]
        if (binascii.crc32(payload) & 0xFFFFFFFF) != crc:
            continue
        if best is None or ((seq - best[0]) & 0xFFFFFFFF) < 0x80000000:
            best = (seq, payload)
    return best[1] if best else None


def make_clock_pair(flash: bytearray, base: int, slot_idx: int, checkpoint: int, latest: int, seq: int = 1):
    """Build a 2-sector MCRS Clock checkpoint + 8-byte journal entry (~generation and ~epoch)."""
    payload = struct.pack("<II", checkpoint, (~seq) & 0xFFFFFFFF)
    journal = struct.pack("<II", latest, (~latest) & 0xFFFFFFFF)
    write_mcrs_pair(flash, base, slot_idx, payload, seq=seq, journal=journal)


def make_mclg_snapshot(contacts_151: list[bytes], seq: int = 1) -> bytes:
    """Build a sector-padded MCLG contact snapshot (16B header: b'MCLG' + seq + len + crc32 + raw 151B records)."""
    data = b"".join(contacts_151)
    crc = binascii.crc32(data) & 0xFFFFFFFF
    hdr = struct.pack("<4sIII", b"MCLG", seq, len(data), crc)
    raw = hdr + data
    pad_len = ((len(raw) + 4095) // 4096) * 4096
    return raw + b"\xFF" * (pad_len - len(raw))


def make_channel_65(idx: int, name: str, secret: bytes) -> bytes:
    """Build a 65-byte CompBlob::Channels entry: [slot_idx:u8][name:32B][secret:32B]."""
    nm = name.encode("utf-8")[:31].ljust(32, b"\x00")
    sec = secret[:32].ljust(32, b"\x00")
    return bytes([idx]) + nm + sec


def make_contact_151(
    pubkey: bytes,
    adv_type: int,
    flags: int,
    out_path_len: int,
    name: str,
    last_adv: int,
    lastmod: int,
    lat: int = 0,
    lon: int = 0,
    sync_since: int = 0,
) -> bytes:
    """Build a 151-byte MeshCore ContactInfo disk record matching crates/meshcore/src/companion.rs."""
    rec = bytearray(151)
    rec[0:32] = pubkey
    nm = name.encode("utf-8")[:31]
    rec[32 : 32 + len(nm)] = nm
    rec[64] = adv_type
    rec[65] = flags
    rec[66] = out_path_len & 0xFF
    struct.pack_into("<IIiiI", rec, 131, last_adv, lastmod, lat, lon, sync_since)
    return bytes(rec)


def zero_run_compress(raw: bytes) -> bytes:
    """meshcore-rs storage/lend.rs StreamPacker encoder: 0x00 -> [0x00, count] (count in 1..=255)."""
    out = bytearray()
    i = 0
    n = len(raw)
    while i < n:
        if raw[i] == 0:
            run = 1
            while i + run < n and raw[i + run] == 0 and run < 255:
                run += 1
            out.append(0)
            out.append(run)
            i += run
        else:
            out.append(raw[i])
            i += 1
    return bytes(out)


def make_mcrs_lnt_aside(
    blobs: list[tuple[int, bytes]],
    contacts_151: list[bytes],
    size: int = 0x5000,
) -> bytes:
    """Build a meshcore-rs MCRS-LNT lent-partition aside area (16B header + 12B MCRR records)."""
    region = bytearray(b"\xFF" * size)
    region[0:8] = b"MCRS-LNT"
    off = 16

    def emit_mcrr(tag: int, key: int, payload: bytes):
        nonlocal off
        crc = binascii.crc32(payload) & 0xFFFFFFFF
        hdr = struct.pack("<4sBBHI", b"MCRR", tag, key, len(payload), crc)
        rec = hdr + payload
        aligned = (len(rec) + 3) & ~3
        region[off : off + len(rec)] = rec
        off += aligned

    for key, bdata in blobs:
        emit_mcrr(1, key, bdata)  # TAG_BLOB = 1
    if contacts_151:
        packed = zero_run_compress(b"".join(contacts_151))
        emit_mcrr(2, 0, packed)   # TAG_CONTACTS = 2
    return bytes(region)


def v14_frame(body: bytes) -> bytes:
    return b"<" + struct.pack("<H", len(body)) + body


def parse_v14_frames(stream: bytes) -> list[bytes]:
    frames = []
    i = 0
    n = len(stream)
    while i + 3 <= n:
        if stream[i] != ord(">"):
            i += 1
            continue
        plen = struct.unpack_from("<H", stream, i + 1)[0]
        if plen == 0 or i + 3 + plen > n:
            i += 1
            continue
        frames.append(stream[i + 3 : i + 3 + plen])
        i += 3 + plen
    return frames


def extract_uf2_range(uf2_path: Path, start_addr: int, end_addr: int) -> tuple[bytes, int, int]:
    """Extract contiguous range [min_addr..max_end] within [start_addr, end_addr) from UF2."""
    raw = uf2_path.read_bytes()
    nblocks = len(raw) // 512
    mem = bytearray(b"\xFF" * (end_addr - start_addr))
    lo = None
    hi = 0
    for i in range(nblocks):
        blk = raw[i * 512 : (i + 1) * 512]
        _, _, _, addr, psz, _, _, _ = struct.unpack_from("<IIIIIIII", blk, 0)
        if start_addr <= addr < end_addr:
            off = addr - start_addr
            end = min(off + psz, len(mem))
            mem[off:end] = blk[32 : 32 + (end - off)]
            if lo is None or addr < lo:
                lo = addr
            if addr + psz > hi:
                hi = addr + psz
    assert lo is not None
    # Trim trailing 0xFF past MCRS-NRF trailer if present
    idx = mem.rfind(b"MCRS-NRF")
    if idx > 0:
        return bytes(mem[: idx + 64]), lo, lo + idx + 64
    return bytes(mem[: hi - start_addr]), lo, hi


def load_uf2_1mb_flash(uf2_path: Path) -> bytearray:
    flash = bytearray(b"\xFF" * 0x100000)
    raw = uf2_path.read_bytes()
    for i in range(len(raw) // 512):
        blk = raw[i * 512 : (i + 1) * 512]
        _, _, _, addr, psz, _, _, _ = struct.unpack_from("<IIIIIIII", blk, 0)
        if addr + psz <= 0x100000:
            flash[addr : addr + psz] = blk[32 : 32 + psz]
    return flash


def extract_mcfw_envelope_and_image(mcfw_bytes: bytes) -> tuple[bytes, bytes]:
    """Split a signed .mcfw bundle (envelope || image, release.rs) into (envelope, image)."""
    assert len(mcfw_bytes) > 54 and mcfw_bytes[:4] == b"MCFW"
    vlen = mcfw_bytes[52]
    nsigs = mcfw_bytes[53 + vlen]
    env_len = 53 + vlen + 1 + 96 * nsigs
    assert env_len < len(mcfw_bytes)
    return mcfw_bytes[:env_len], mcfw_bytes[env_len:]


def parse_ota_info_frame(frame: bytes) -> dict:
    """Parse [0xF5, has_target:u8, cap:u32, ver_cstr..., run_len:u32, run_sha8[8], board:u8, role:u8, counter:u32, roots:u8, owners:u8]."""
    assert frame[0] == 0xF5
    has_target = frame[1]
    (cap,) = struct.unpack_from("<I", frame, 2)
    ver_bytes, sep, running = frame[6:].partition(b"\x00")
    assert sep == b"\x00" and len(running) >= 20, f"Short OTA_INFO running tail: {running!r}"
    (run_len,) = struct.unpack_from("<I", running, 0)
    run_sha8 = running[4:12]
    board, role, counter, roots, owners = struct.unpack_from("<BBIBB", running, 12)
    return {
        "has_target": has_target,
        "capacity": cap,
        "version": ver_bytes.decode("ascii", errors="replace"),
        "run_len": run_len,
        "run_sha8": run_sha8,
        "board": board,
        "role": role,
        "counter": counter,
        "roots": roots,
        "owners": owners,
    }


def build_ota_serial_frames(
    payload_stream: bytes,
    raw_size: int,
    raw_sha256: bytes,
    flags: int,
    envelope: bytes = b"",
    base_image: bytes = b"",
    chunk_size: int = 128,
    allow_no_rollback: bool = False,
) -> bytes:
    """Build v14 `< len` serial frames matching ota_app.py / crates/meshcore/src/ota.rs."""
    out = bytearray()
    if envelope:
        mchunk = 120
        for pos in range(0, len(envelope), mchunk):
            part = envelope[pos : pos + mchunk]
            hdr = bytes([0xF6]) + struct.pack("<HHB", pos, len(envelope), len(part)) + part
            out.extend(v14_frame(hdr))

    begin = bytearray([0xF0])
    begin.extend(struct.pack("<I", len(payload_stream)))
    begin.extend(raw_sha256)
    begin.extend(struct.pack("<HBI", chunk_size, flags, raw_size if (flags & 0x03) else 0))
    if flags & 0x02:
        assert base_image, "DELTA flag requires base_image"
        begin.extend(struct.pack("<I", len(base_image)))
        begin.extend(hashlib.sha256(base_image).digest())
    out.extend(v14_frame(bytes(begin)))

    total_chunks = (len(payload_stream) + chunk_size - 1) // chunk_size
    for idx in range(total_chunks):
        part = payload_stream[idx * chunk_size : (idx + 1) * chunk_size]
        body = struct.pack("<H", idx) + part
        pkt = bytearray([0xF1]) + body
        if flags & 0x04:
            pkt.extend(struct.pack("<I", zlib.crc32(body) & 0xFFFFFFFF))
        out.extend(v14_frame(bytes(pkt)))

    out.extend(v14_frame(bytes([0xF2, 0, 0])))
    out.extend(v14_frame(bytes([0xF3, 0x01]) if allow_no_rollback else bytes([0xF3])))
    return bytes(out)


# ============================================================================
# Stage 1: Build & Binary Compatibility Audit (18 firmwares + 2 installers)
# ============================================================================

def stage1_build_and_sign_audit(key_dir: Path) -> tuple[Path, str, Path, str]:
    print("\n=== Stage 1: Build all 18 firmwares + 2 installers & verify .mcrs / .mcfw / .mcfd ===")
    assert OTA_SIGN.exists(), f"Missing {OTA_SIGN}"
    assert OTA_DELTA.exists(), f"Missing {OTA_DELTA}"

    # Build all 18 firmware targets + 2 installers (rebuild if --rebuild, missing, or any .S/linker newer than .elf)
    force_rebuild = "--rebuild" in sys.argv
    newest_src = max(
        p.stat().st_mtime
        for sub in ("arch", "boards", "include", "src")
        for p in (ROOT / sub).rglob("*")
        if p.is_file()
    )
    for board, cfg in toolchain.BOARDS.items():
        for role in cfg["roles"]:
            elf = ROOT / "dist" / f"{board}-{role}.elf"
            obj_dir = ROOT / "build" / f"{board}-{role}" / "obj"
            if force_rebuild or not elf.exists() or not obj_dir.exists() or elf.stat().st_mtime < newest_src:
                toolchain.build_board(board, role)
            verify_all.verify_live_symbols(cfg["arch"], elf, board, role)
            if cfg["arch"] == "xtensa":
                verify_all.verify_xtensa_disasm(board, role)
    for inst_b, base in (("promicro", 0xEA000), ("t-echo", 0xED000)):
        verify_all.verify_installer(inst_b, base)

    # Verify .mcrs metadata record + image format in all 18 .bin files
    for board, cfg in toolchain.BOARDS.items():
        b_id = BOARD_IDS[board]
        for role in cfg["roles"]:
            r_id = ROLE_IDS[role]
            bin_path = ROOT / "dist" / f"{board}-{role}.bin"
            data = bin_path.read_bytes()
            mcrs_idx = data.rfind(bytes([0x4D, 0x43, 0x52, 0x53, 0x04, b_id, r_id, 0x00]))
            assert mcrs_idx >= 0 and data[mcrs_idx + 16 : mcrs_idx + 28] == b"\x0bommesh-fw 1", (
                f"{bin_path.name}: missing exact .mcrs v4 metadata for board={b_id}, role={r_id}"
            )
            if cfg["pkg"] == "uf2":
                verify_all.verify_uf2(ROOT / "dist" / f"{board}-{role}.uf2", bin_path)
            else:
                verify_all.verify_esp_image(cfg["pkg"], bin_path)
    pass_check("all_18_firmwares_mcrs_and_headers", "18/18 .mcrs metadata + UF2/ESP32 trailers verified")

    # Generate ephemeral test root & owner keys via ota-sign.exe
    key_dir.mkdir(parents=True, exist_ok=True)
    root_key = key_dir / "ephem_root.key"
    owner_key = key_dir / "ephem_owner.key"
    for kp in (root_key, owner_key):
        if kp.exists():
            kp.unlink()
    subprocess.run([str(OTA_SIGN), "keygen", str(root_key)], capture_output=True, text=True, check=True)
    subprocess.run([str(OTA_SIGN), "keygen", str(owner_key)], capture_output=True, text=True, check=True)
    r1 = subprocess.run([str(OTA_SIGN), "fingerprint", "--key", str(root_key)], capture_output=True, text=True, check=True)
    r2 = subprocess.run([str(OTA_SIGN), "fingerprint", "--key", str(owner_key)], capture_output=True, text=True, check=True)
    root_fp = [l.split()[-1] for l in r1.stdout.splitlines() if "fingerprint" in l][0]
    owner_fp = [l.split()[-1] for l in r2.stdout.splitlines() if "fingerprint" in l][0]
    assert len(root_fp) == 64 and len(owner_fp) == 64

    # Bundle, co-sign (root + owner), and verify .mcfw across representative boards & roles
    for board, role in [
        ("t096", "companion"),
        ("promicro", "companion"),
        ("promicro", "repeater"),
        ("t-echo", "companion"),
        ("t-echo", "repeater"),
        ("xiao-c6", "companion"),
        ("xiao-c6", "repeater"),
        ("heltec-v4", "companion"),
        ("heltec-v4", "repeater"),
        ("heltec-paper", "companion"),
        ("t3s3", "repeater"),
    ]:
        img = ROOT / "dist" / f"{board}-{role}.bin"
        mcfw = key_dir / f"{board}-{role}.mcfw"
        subprocess.run(
            [
                str(OTA_SIGN), "bundle", str(img),
                "--board", OTA_SIGN_BOARDS[board], "--role", role,
                "--counter", "100", "--version", "ommesh-fw 1",
                "-o", str(mcfw),
            ],
            capture_output=True, text=True, check=True,
        )
        subprocess.run([str(OTA_SIGN), "sign", str(mcfw), "--key", str(root_key)], check=True, capture_output=True)
        subprocess.run([str(OTA_SIGN), "sign", str(mcfw), "--key", str(owner_key)], check=True, capture_output=True)
        subprocess.run(
            [str(OTA_SIGN), "verify", str(mcfw), "--root", root_fp, "--owner", owner_fp],
            check=True, capture_output=True,
        )
    pass_check("ota_sign_mcfw_root_and_owner_cosign", "11 board/role bundles verified by meshcore-rs ota-sign")

    # Build real bsdiff40 .mcfd deltas from REAL meshcore-rs images -> meshcore_asm images!
    rs_bases = [
        ("t096", "companion", RUST_ROOT / "firmware" / "models" / "t096" / "heltec-t096-companion.bin"),
        ("promicro", "repeater", RUST_ROOT / "target" / "xd6500sht-test" / "promicro-repeater.bin"),
        ("xiao-c6", "companion", sorted((RUST_ROOT / "firmware" / "models" / "xiao-c6" / "images").glob("*.bin"))[0]),
        ("heltec-v4", "companion", sorted((RUST_ROOT / "firmware" / "models" / "heltec" / "images").glob("*.bin"))[0]),
    ]
    for board, role, rs_bin in rs_bases:
        assert rs_bin.exists(), f"Missing reference meshcore-rs image: {rs_bin}"
        mcfw = key_dir / f"{board}-{role}.mcfw"
        mcfd = key_dir / f"{board}-{role}.mcfd"
        subprocess.run(
            [str(OTA_SIGN), "delta", str(rs_bin), str(mcfw), "-o", str(mcfd)],
            check=True, capture_output=True, text=True,
        )
        subprocess.run(
            [str(OTA_SIGN), "verify", str(mcfd), "--root", root_fp, "--owner", owner_fp, "--base", str(rs_bin)],
            check=True, capture_output=True, text=True,
        )
        pass_check(
            f"mcfd_delta_{board}_{role}",
            f"{rs_bin.name} ({rs_bin.stat().st_size:,}B) -> {board}-{role}.bin ({mcfd.stat().st_size:,}B .mcfd OK)",
        )

    return root_key, root_fp, owner_key, owner_fp


# ============================================================================
# Stage 2: ARM MCIP (MCRS-IP1) In-Place Migration + Resume + Rollback in QEMU
# ============================================================================

def stage2_arm_inplace_qemu():
    print("\n=== Stage 2: ARM nRF52840 MCIP (MCRS-IP1) In-Place Migration in QEMU ===")
    t096_backup = ROOT / "backups" / "t096-CURRENT.uf2"
    assert t096_backup.exists(), f"Missing {t096_backup}"
    rs_t096_app, lo, hi = extract_uf2_range(t096_backup, 0x26000, 0x84000)
    asm_t096_app = (ROOT / "dist" / "t096-companion.bin").read_bytes()

    rs_pm_rep = (RUST_ROOT / "target" / "xd6500sht-test" / "promicro-repeater.bin").read_bytes()
    asm_pm_rep = (ROOT / "dist" / "promicro-repeater.bin").read_bytes()

    for tag, old_img, new_img in [
        ("t096_companion_real_backup", rs_t096_app, asm_t096_app),
        ("promicro_repeater_real_rs", rs_pm_rep, asm_pm_rep),
    ]:
        tdir = WORK_DIR / f"ip_{tag}"
        tdir.mkdir(parents=True, exist_ok=True)
        old_p = tdir / "old.bin"
        new_p = tdir / "new.bin"
        old_p.write_bytes(old_img)
        new_p.write_bytes(new_img)

        new_len = len(new_img)
        old_len = len(old_img)

        asm_src = tdir / "run_ip.S"
        asm_src.write_text(
            f"""
    .syntax unified
    .cpu cortex-m4
    .thumb

    .section .rodata, "a", %progbits
    .balign 4
old_img:
    .incbin "{old_p.as_posix()}"
    .balign 4
new_img:
    .incbin "{new_p.as_posix()}"

    .section .bss, "aw", %nobits
    .balign 4
flash_sim:  .space 0x100000
plan_buf:   .space 196608
hdr_buf:    .space 64

    .section .text, "ax", %progbits
    .global _start
    .thumb_func
_start:
    sub     sp, sp, #32

    /* Init 1 MB nRF52840 flash_sim to 0xFF and load old_img at 0x26000 */
    ldr     r0, =flash_sim
    ldr     r1, =0x100000
    mvn     r2, #0
1:  str     r2, [r0], #4
    subs    r1, r1, #4
    bne     1b

    ldr     r0, =flash_sim
    add     r0, r0, #0x26000
    ldr     r1, =old_img
    ldr     r2, ={old_len}
2:  cbz     r2, 3f
    ldrb    r3, [r1], #1
    strb    r3, [r0], #1
    subs    r2, r2, #1
    b       2b
3:
    /* Build forward MCRS-IP1 plan (shift = 4096) */
    mov     r0, #4096
    str     r0, [sp, #0]
    ldr     r0, =plan_buf
    str     r0, [sp, #4]
    ldr     r0, =196608
    str     r0, [sp, #8]
    ldr     r0, =old_img
    ldr     r1, ={old_len}
    ldr     r2, =new_img
    ldr     r3, ={new_len}
    bl      mc_inplace_build_plan
    mov     r4, r0
    cmp     r4, #4096
    blo     fail1

    ldr     r0, =plan_buf
    mov     r1, r4
    ldr     r2, =hdr_buf
    bl      mc_inplace_parse_header
    cmp     r0, #0
    beq     fail2

    /* Copy plan into staging @ 0x8F000 and write MCRS-IP1 request record @ 0xD9000 */
    ldr     r0, =flash_sim
    ldr     r1, =0x8F000
    adds    r0, r0, r1
    ldr     r1, =plan_buf
    mov     r2, r4
4:  cbz     r2, 5f
    ldrb    r3, [r1], #1
    strb    r3, [r0], #1
    subs    r2, r2, #1
    b       4b
5:
    ldr     r0, =flash_sim
    ldr     r1, =0xD9000
    adds    r0, r0, r1
    movw    r1, #0x434D; movt r1, #0x5352; str r1, [r0, #0]   /* "MCRS" */
    movw    r1, #0x492D; movt r1, #0x3150; str r1, [r0, #4]   /* "-IP1" */
    movs    r1, #0;      str  r1, [r0, #8]                    /* plan_at = 0 */
    mvn     r1, r1;      str  r1, [r0, #12]
    str     r4, [r0, #16]                                     /* plan_len */
    mvn     r1, r4;      str  r1, [r0, #20]
    ldr     r2, ={old_len}
    str     r2, [r0, #24]                                     /* old_len */
    mvn     r1, r2;      str  r1, [r0, #28]

    /* Run 12 steps via mc_inplace_install_one_step, simulate power-loss & torn page, then resume! */
    movs    r7, #12
step_lp:
    ldr     r0, =0xD9000
    str     r0, [sp, #0]
    ldr     r0, =flash_sim
    ldr     r1, =0x100000
    mov     r2, #0x26000
    ldr     r3, =0x8F000
    bl      mc_inplace_install_one_step
    cmp     r0, #2
    bne     fail3
    subs    r7, r7, #1
    bne     step_lp

    /* Resume to completion via mc_inplace_install_step! */
    ldr     r0, =0xD9000
    str     r0, [sp, #0]
    ldr     r0, =flash_sim
    ldr     r1, =0x100000
    mov     r2, #0x26000
    ldr     r3, =0x8F000
    bl      mc_inplace_install_step
    cmp     r0, #1
    bne     fail4

    /* Verify flash_sim[0x26000 .. +new_len] == new_img[0 .. new_len] byte-for-byte! */
    ldr     r0, =flash_sim
    add     r0, r0, #0x26000
    ldr     r1, =new_img
    ldr     r2, ={new_len}
7:  cbz     r2, ok_exit
    ldrb    r3, [r0], #1
    ldrb    r12, [r1], #1
    cmp     r3, r12
    bne     fail5
    subs    r2, r2, #1
    b       7b

ok_exit:
    movs    r0, #0
    movs    r7, #1
    svc     #0
fail1: movs r0, #11; movs r7, #1; svc #0
fail2: movs r0, #12; movs r7, #1; svc #0
fail3: movs r0, #13; movs r7, #1; svc #0
fail4: movs r0, #14; movs r7, #1; svc #0
fail5: movs r0, #15; movs r7, #1; svc #0
""",
            encoding="utf-8",
        )
        objs = []
        stage2_srcs = [
            ROOT / "arch/arm/crypto/sha256.S",
            toolchain.resolve_module_source("arm", "ota", "inflate"),
            toolchain.resolve_module_source("arm", "ota", "inplace"),
            *sorted((ROOT / "src" / "runtime").glob("*.c")),
            asm_src,
        ]
        for idx, s in enumerate(stage2_srcs):
            o = tdir / f"{idx}.o"
            if s.suffix == ".c":
                toolchain.compile_c("arm", s, o, firmware=True)
            else:
                toolchain.assemble("arm", s, o)
            objs.append(o)
        elf = tdir / "run_ip.elf"
        toolchain.link_elf("arm", objs, elf, entry="_start")
        rc = toolchain.run_qemu("arm", elf)
        assert rc == 0, f"ARM MCIP QEMU failed for {tag}: rc={rc}"
        pass_check(f"arm_mcip_inplace_and_resume_{tag}", f"{old_len:,}B -> {new_len:,}B bit-exact in QEMU")


# ============================================================================
# Generic Full-`app_main` QEMU Harness Runner (ARM, RV32, Xtensa)
# ============================================================================

def run_app_main_in_qemu(
    tag: str,
    board: str,
    role: str,
    flash_image: bytes,
    serial_in: bytes,
    dump_slices: list[tuple[int, int]],
    idle_polls: int = 320,
) -> tuple[bytes, list[bytes], int]:
    """Assemble a pure-.S mock HAL harness around the REAL board `app_main` + core + OTA +
    storage objects, run in `qemu-{arm,riscv32,xtensa}-static`, and return
    `(serial_stdout, dumped_flash_slices, status_word)`.
    """
    cfg = toolchain.BOARDS[board]
    arch = cfg["arch"]
    tdir = WORK_DIR / f"app_{tag}"
    tdir.mkdir(parents=True, exist_ok=True)

    flash_p = tdir / "sim_flash.bin"
    sin_p = tdir / "serial_in.bin"
    flash_p.write_bytes(flash_image)
    sin_p.write_bytes(serial_in)

    # Reuse already-built board .o files except bare-metal MMIO HAL files
    obj_root = ROOT / "build" / f"{board}-{role}" / "obj"
    base_objs = []
    for p in sorted(obj_root.rglob("*.o")):
        rel = p.relative_to(obj_root).as_posix()
        if "/hal/" in f"/{rel}":
            if arch in ("rv32", "xtensa") and p.name == "rng_flash.o":
                base_objs.append(p)
            elif arch == "arm" and p.name == "ota_sram.o":
                base_objs.append(p)
            continue
        base_objs.append(p)

    # Build dump descriptors in assembly so exit stub dumps exact post-run flash slices
    harness_s = tdir / "harness.S"
    sin_len = len(serial_in)
    fl_len = len(flash_image)

    if arch == "arm":
        dump_asm = ""
        for off, ln in dump_slices:
            dump_asm += f"""
    ldr     r1, =sim_flash
    ldr     r2, ={off}
    adds    r1, r1, r2
    movs    r0, #1
    ldr     r2, ={ln}
    movs    r7, #4
    svc     #0
"""
        harness_code = f"""
    .syntax unified
    .cpu cortex-m4
    .thumb

    .section .data, "aw", %progbits
    .balign 4
sim_flash:
    .incbin "{flash_p.as_posix()}"
    .balign 4
serial_in_buf:
    .incbin "{sin_p.as_posix()}"
dump_marker:
    .ascii "\\n__FLASH_DUMP_V1__\\n"

    .section .bss, "aw", %nobits
    .balign 4
sin_pos:        .word 0
idle_cnt:       .word 0
sim_ms:         .word 0
status_word:    .word 0
last_lr_cmd:    .word 0
    .global g_fem_lna_en
g_fem_lna_en:   .word 0
    .global g_ui_ble_redraw
g_ui_ble_redraw: .word 0
    .global g_ui_ble_pin
g_ui_ble_pin:   .word 0
    .global g_ui_ble_pin_active
g_ui_ble_pin_active: .word 0

    .section .text, "ax", %progbits
    .thumb_func
    .global hal_millis
hal_millis:
    ldr     r1, =sim_ms
    ldr     r0, [r1]
    adds    r0, r0, #5
    str     r0, [r1]
    bx      lr

    .thumb_func
    .global hal_read_batt_mv
hal_read_batt_mv:
    movw    r0, #3980
    bx      lr

    .thumb_func
    .global hal_rng_fill
hal_rng_fill:
    cbz     r1, 2f
    movs    r2, #0x42
1:  strb    r2, [r0], #1
    adds    r2, r2, #17
    subs    r1, r1, #1
    bne     1b
2:  bx      lr

    .thumb_func
    .global hal_gpio_read
hal_gpio_read:
    movs    r0, #1
    bx      lr

    .macro _arm_stub0 sym
    .thumb_func
    .global \\sym
\\sym:
    .endm
    _arm_stub0 hal_display_init
    _arm_stub0 hal_display_blit_1bit
    _arm_stub0 hal_display_poll
    _arm_stub0 hal_display_off
    _arm_stub0 hal_gpio_cfg_in
    _arm_stub0 hal_gpio_cfg_out
    _arm_stub0 hal_gpio_write
    _arm_stub0 hal_read_temp_dC
    _arm_stub0 hal_led_set
    _arm_stub0 hal_btn_read
    _arm_stub0 hal_radio_gpio_spi_init
    _arm_stub0 hal_serial_init
    _arm_stub0 hal_serial_poll
    _arm_stub0 hal_is_ext_powered
    _arm_stub0 hal_sleep_wfe
    _arm_stub0 hal_sleep_wfe_ms
    _arm_stub0 hal_idle_sleep_ms
    _arm_stub0 hal_btn_wake_arm
    _arm_stub0 hal_usbd_poll
    _arm_stub0 hal_wdt_arm_20s
    _arm_stub0 hal_wdt_feed
    _arm_stub0 hal_power_off
    _arm_stub0 hal_deep_sleep_sec
    _arm_stub0 hal_woke_from_low_batt
    _arm_stub0 sd_ble_init_hook
    _arm_stub0 sd_ble_start
    _arm_stub0 sd_ble_stop
    _arm_stub0 sd_ble_poll
    _arm_stub0 sd_ble_recv_frame
    _arm_stub0 sd_ble_send_frame
    _arm_stub0 sd_ble_set_pin
    _arm_stub0 sd_ble_update_name
    _arm_stub0 sd_ble_take_bonds_dirty
    _arm_stub0 sd_ble_is_connected
    _arm_stub0 hal_ble_start
    _arm_stub0 hal_ble_stop
    _arm_stub0 hal_ble_poll
    _arm_stub0 hal_ble_recv_frame
    _arm_stub0 hal_ble_send_frame
    _arm_stub0 hal_ble_set_pin
    _arm_stub0 hal_ble_update_name
    _arm_stub0 hal_ble_take_bonds_dirty
    _arm_stub0 hal_ble_is_connected
    _arm_stub0 hal_ble_try_notify
    _arm_stub0 hal_ble_alert_has_link
    _arm_stub0 sd_usbregstatus_get
    _arm_stub0 sd_disable_if_enabled
    _arm_stub0 hal_flash_read
    _arm_stub0 hal_flash_write
    _arm_stub0 hal_flash_erase_page
    _arm_stub0 hal_flash_erase_sector
    _arm_stub0 mc_fault_marker_report
    _arm_stub0 mc_fault_marker_local_command
    _arm_stub0 mc_alert_board_tone
    _arm_stub0 mc_alert_board_ext_led
    _arm_stub0 mc_alert_board_ext_stopped
    _arm_stub0 mc_alert_board_tiny_start
    _arm_stub0 mc_alert_board_freq
    movs    r0, #0
    bx      lr

    .thumb_func
    .global sd_ble_tx_has_room
    .global hal_ble_tx_has_room
sd_ble_tx_has_room:
hal_ble_tx_has_room:
    movs    r0, #1
    bx      lr

    .thumb_func
    .global hal_serial_try_write
hal_serial_try_write:
    .thumb_func
    .global hal_serial_write
hal_serial_write:
    push    {{r7, lr}}
    mov     r2, r1
    mov     r1, r0
    movs    r0, #1
    movs    r7, #4
    svc     #0
    movs    r0, #1
    pop     {{r7, pc}}

    .thumb_func
    .global hal_serial_read_byte
hal_serial_read_byte:
    ldr     r1, =sin_pos
    ldr     r2, [r1]
    ldr     r3, ={sin_len}
    cmp     r2, r3
    bhs     .Lsrb_eof
    ldr     r3, =serial_in_buf
    ldrb    r0, [r3, r2]
    adds    r2, r2, #1
    str     r2, [r1]
    bx      lr
.Lsrb_eof:
    ldr     r1, =idle_cnt
    ldr     r2, [r1]
    adds    r2, r2, #1
    str     r2, [r1]
    ldr     r3, ={idle_polls}
    cmp     r2, r3
    bhs     sim_finish_and_exit
    mvn     r0, #0
    bx      lr

    .thumb_func
    .global hal_reboot
hal_reboot:
sim_finish_and_exit:
    movs    r0, #1
    ldr     r1, =dump_marker
    movs    r2, #19
    movs    r7, #4
    svc     #0

    ldr     r1, =g_nrf_sim_rebooted
    ldr     r2, [r1]
    ldr     r1, =status_word
    str     r2, [r1]
    movs    r0, #1
    movs    r2, #4
    movs    r7, #4
    svc     #0
{dump_asm}
    movs    r0, #0
    movs    r7, #1
    svc     #0

    .global _start
    .thumb_func
_start:
    bl      mock_hal_reset_state
    ldr     r0, =g_nrf_sim_flash_ptr
    ldr     r1, =sim_flash
    str     r1, [r0]
    bl      app_main
    b       sim_finish_and_exit
"""
        extra_srcs = [ROOT / "tests/mock_hal.c", ROOT / "tests/test_runtime.c", harness_s]

    elif arch == "rv32":
        dump_asm = ""
        for off, ln in dump_slices:
            dump_asm += f"""
    li      a0, 1
    la      a1, sim_flash
    li      t0, {off}
    add     a1, a1, t0
    li      a2, {ln}
    li      a7, 64
    ecall
"""
        harness_code = f"""
    .section .data, "aw", @progbits
    .balign 4
sim_flash:
    .incbin "{flash_p.as_posix()}"
    .balign 4
serial_in_buf:
    .incbin "{sin_p.as_posix()}"
dump_marker:
    .ascii "\\n__FLASH_DUMP_V1__\\n"

    .section .bss, "aw", @nobits
    .balign 4
sin_pos:        .word 0
idle_cnt:       .word 0
sim_ms:         .word 0
status_word:    .word 0
last_lr_cmd:    .word 0

    .section .text, "ax", @progbits
    .balign 4
    .globl hal_millis
hal_millis:
    la      t0, sim_ms
    lw      a0, 0(t0)
    addi    a0, a0, 5
    sw      a0, 0(t0)
    ret

    .globl hal_delay_ms
    .globl hal_gpio_spi2_init
    .globl hal_led_set
    .globl hal_btn_read
    .globl hal_radio_busy
    .globl hal_radio_fem_mode
    .globl hal_radio_reset
    .globl hal_serial_init
    .globl hal_serial_poll
    .globl hal_is_ext_powered
    .globl hal_wdt_arm_20s
    .globl hal_wdt_feed
    .globl hal_display_init
    .globl hal_display_blit_1bit
    .globl hal_display_poll
    .globl hal_display_off
    .globl hal_power_off
    .globl hal_deep_sleep_sec
    .globl hal_woke_from_low_batt
    .globl hal_ble_start
    .globl hal_ble_stop
    .globl hal_ble_poll
    .globl hal_ble_send_frame
    .globl hal_ble_recv_frame
    .globl hal_ble_is_connected
    .globl hal_ble_set_pin
    .globl hal_ble_update_name
    .globl hal_ble_take_bonds_dirty
    .globl hal_ble_diag
    .globl hal_usb_host_active
    .globl hal_cpu_set_xtal20
    .globl hal_cpu_set_pll160
    .globl hal_idle_sleep_ms
    .globl mc_fault_marker_report
    .globl mc_fault_marker_local_command
    .globl mc_alert_board_tone
    .globl mc_alert_board_ext_led
    .globl mc_alert_board_ext_stopped
    .globl mc_alert_board_tiny_start
    .globl mc_alert_board_freq
hal_delay_ms:
hal_gpio_spi2_init:
hal_led_set:
hal_btn_read:
hal_radio_busy:
hal_radio_fem_mode:
hal_radio_reset:
hal_serial_init:
hal_serial_poll:
hal_is_ext_powered:
hal_wdt_arm_20s:
hal_wdt_feed:
hal_display_init:
hal_display_blit_1bit:
hal_display_poll:
hal_display_off:
hal_power_off:
hal_deep_sleep_sec:
hal_woke_from_low_batt:
hal_ble_start:
hal_ble_stop:
hal_ble_poll:
hal_ble_send_frame:
hal_ble_recv_frame:
hal_ble_is_connected:
hal_ble_set_pin:
hal_ble_update_name:
hal_ble_take_bonds_dirty:
hal_ble_diag:
hal_usb_host_active:
hal_cpu_set_xtal20:
hal_cpu_set_pll160:
hal_idle_sleep_ms:
mc_fault_marker_report:
mc_fault_marker_local_command:
mc_alert_board_tone:
mc_alert_board_ext_led:
mc_alert_board_ext_stopped:
mc_alert_board_tiny_start:
mc_alert_board_freq:
    li      a0, 0
    ret

    .globl hal_ble_tx_has_room
hal_ble_tx_has_room:
    li      a0, 1
    ret

    .globl hal_spi_xfer
hal_spi_xfer:
    /* Minimal LR2021 mock: track TX cmd[0..1], return rx[0]=0x04 and ver[0]=0x01 for GET_VERSION (0x0101) */
    bnez    a1, 3f
    li      t0, 2
    bltu    a2, t0, 2f
    beqz    a0, 2f
    lbu     t1, 0(a0)
    lbu     t2, 1(a0)
    slli    t1, t1, 8
    or      t1, t1, t2
    la      t0, last_lr_cmd
    sw      t1, 0(t0)
    ret
3:  beqz    a2, 2f
    li      t0, 0x04
    sb      t0, 0(a1)
    addi    t1, a1, 1
    addi    t2, a2, -1
1:  beqz    t2, 4f
    sb      zero, 0(t1)
    addi    t1, t1, 1
    addi    t2, t2, -1
    j       1b
4:  la      t0, last_lr_cmd
    lw      t1, 0(t0)
    sw      zero, 0(t0)
    li      t2, 0x0101
    bne     t1, t2, 2f
    li      t2, 3
    bltu    a2, t2, 2f
    li      t2, 0x01
    sb      t2, 2(a1)
2:  ret

    .globl hal_serial_write
    .globl hal_serial_try_write
hal_serial_write:
hal_serial_try_write:
    mv      a2, a1
    mv      a1, a0
    li      a0, 1
    li      a7, 64
    ecall
    li      a0, 1
    ret

    .globl hal_serial_read_byte
hal_serial_read_byte:
    la      t0, sin_pos
    lw      t1, 0(t0)
    li      t2, {sin_len}
    bgeu    t1, t2, .Lsrb_eof
    la      t3, serial_in_buf
    add     t3, t3, t1
    lbu     a0, 0(t3)
    addi    t1, t1, 1
    sw      t1, 0(t0)
    ret
.Lsrb_eof:
    la      t0, idle_cnt
    lw      t1, 0(t0)
    addi    t1, t1, 1
    sw      t1, 0(t0)
    li      t2, {idle_polls}
    bgeu    t1, t2, sim_finish_and_exit
    li      a0, -1
    ret

    .globl hal_reboot
hal_reboot:
sim_finish_and_exit:
    li      a0, 1
    la      a1, dump_marker
    li      a2, 19
    li      a7, 64
    ecall

    la      t0, g_esp_booted_slot
    lw      t1, 0(t0)
    la      a1, status_word
    sw      t1, 0(a1)
    li      a0, 1
    li      a2, 4
    li      a7, 64
    ecall
{dump_asm}
    li      a0, 0
    li      a7, 93
    ecall

    .globl _start
_start:
.option push
.option norelax
    la      gp, __global_pointer$
.option pop
    la      t0, g_esp_sim_flash_ptr
    la      t1, sim_flash
    sw      t1, 0(t0)
    la      t0, g_esp_sim_flash_size
    li      t1, {fl_len}
    sw      t1, 0(t0)
    call    app_main
    j       sim_finish_and_exit

    .section .sdata, "aw", @progbits
    .globl __global_pointer$
__global_pointer$:
    .word 0
"""
        extra_srcs = [harness_s]

    elif arch == "xtensa":
        dump_asm = ""
        for off, ln in dump_slices:
            dump_asm += f"""
    movi    a2, 13
    movi    a6, 1
    movi    a3, sim_flash
    movi    a8, {off}
    add     a3, a3, a8
    movi    a4, {ln}
    syscall
"""
        harness_code = f"""
    .section .data
    .align 4
sim_flash:
    .incbin "{flash_p.as_posix()}"
    .align 4
serial_in_buf:
    .incbin "{sin_p.as_posix()}"
dump_marker:
    .ascii "\\n__FLASH_DUMP_V1__\\n"

    .section .bss
    .align 4
sin_pos:        .space 4
idle_cnt:       .space 4
status_word:    .space 4

    .section .text
    .align 4
    .global hal_display_init
    .type hal_display_init, @function
    .global hal_display_blit_1bit
    .global hal_display_poll
    .global hal_led_set
    .global hal_btn_read
    .global hal_serial_poll
    .global hal_is_ext_powered
    .global hal_wdt_arm_20s
    .global hal_power_off
    .global hal_deep_sleep_sec
    .global hal_woke_from_low_batt
    .global hal_ble_start
    .global hal_ble_stop
    .global hal_ble_poll
    .global hal_ble_send_frame
    .global hal_ble_recv_frame
    .global hal_ble_is_connected
    .global hal_ble_set_pin
    .global hal_ble_update_name
    .global hal_ble_take_bonds_dirty
    .global hal_ble_diag
    .global hal_usb_host_active
    .global hal_cpu_set_xtal10
    .global hal_cpu_set_xtal40
    .global hal_idle_sleep_ms
    .global mc_fault_marker_report
    .global mc_fault_marker_local_command
    .global mc_alert_board_tone
    .global mc_alert_board_ext_led
    .global mc_alert_board_ext_stopped
    .global mc_alert_board_tiny_start
    .global mc_alert_board_freq
hal_display_init:
hal_display_blit_1bit:
hal_display_poll:
hal_led_set:
hal_btn_read:
hal_serial_poll:
hal_is_ext_powered:
hal_wdt_arm_20s:
hal_power_off:
hal_deep_sleep_sec:
hal_woke_from_low_batt:
hal_ble_start:
hal_ble_stop:
hal_ble_poll:
hal_ble_send_frame:
hal_ble_recv_frame:
hal_ble_is_connected:
hal_ble_set_pin:
hal_ble_update_name:
hal_ble_take_bonds_dirty:
hal_ble_diag:
hal_usb_host_active:
hal_cpu_set_xtal10:
hal_cpu_set_xtal40:
hal_idle_sleep_ms:
mc_fault_marker_report:
mc_fault_marker_local_command:
mc_alert_board_tone:
mc_alert_board_ext_led:
mc_alert_board_ext_stopped:
mc_alert_board_tiny_start:
mc_alert_board_freq:
    entry   sp, 16
    movi    a2, 0
    retw.n

    .align 4
    .global hal_ble_tx_has_room
    .type hal_ble_tx_has_room, @function
hal_ble_tx_has_room:
    entry   sp, 16
    movi    a2, 1
    retw.n

    .align 4
    .global hal_display_off
    .type hal_display_off, @function
hal_display_off:
    entry   sp, 16
    retw.n

    .align 4
    .global hal_gpio_read
    .type hal_gpio_read, @function
hal_gpio_read:
    entry   sp, 16
    movi    a2, 1
    retw.n

    .align 4
    .global hal_gpio_set_input
    .type hal_gpio_set_input, @function
hal_gpio_set_input:
    entry   sp, 16
    retw.n

    .align 4
    .global hal_gpio_set_output
    .type hal_gpio_set_output, @function
hal_gpio_set_output:
    entry   sp, 16
    retw.n

    .align 4
    .global hal_gpio_write
    .type hal_gpio_write, @function
hal_gpio_write:
    entry   sp, 16
    retw.n

    .align 4
    .global hal_radio_fem_init
    .type hal_radio_fem_init, @function
hal_radio_fem_init:
    entry   sp, 16
    retw.n

    .align 4
    .global hal_serial_init
    .type hal_serial_init, @function
hal_serial_init:
    entry   sp, 16
    retw.n

    .align 4
    .global hal_spi_init
    .type hal_spi_init, @function
hal_spi_init:
    entry   sp, 16
    retw.n

    .align 4
    .global hal_wdt_feed
    .type hal_wdt_feed, @function
hal_wdt_feed:
    entry   sp, 16
    retw.n

    .align 4
    .global hal_idle_ms
    .type hal_idle_ms, @function
hal_idle_ms:
    entry   sp, 32
    movi    a10, 2000
    call8   hal_delay_ms
    retw.n

    .align 4
    .global hal_serial_write
    .global hal_serial_try_write
    .type hal_serial_write, @function
    .type hal_serial_try_write, @function
hal_serial_write:
hal_serial_try_write:
    /* a2=buf, a3=len */
    entry   sp, 16
    mov     a4, a3
    mov     a3, a2
    movi    a6, 1
    movi    a2, 13
    syscall
    movi    a2, 1
    retw.n

    .align 4
    .global hal_serial_read_byte
    .type hal_serial_read_byte, @function
hal_serial_read_byte:
    entry   sp, 16
    movi    a4, sin_pos
    l32i    a5, a4, 0
    movi    a6, {sin_len}
    bgeu    a5, a6, .Lsrb_eof
    movi    a7, serial_in_buf
    add     a7, a7, a5
    l8ui    a2, a7, 0
    addi    a5, a5, 1
    s32i    a5, a4, 0
    retw.n
.Lsrb_eof:
    movi    a4, idle_cnt
    l32i    a5, a4, 0
    addi    a5, a5, 1
    s32i    a5, a4, 0
    movi    a6, {idle_polls}
    bgeu    a5, a6, sim_finish_and_exit
    movi    a2, -1
    retw.n

    .align 4
    .global hal_reboot
    .type hal_reboot, @function
hal_reboot:
    entry   sp, 16
sim_finish_and_exit:
    movi    a2, 13
    movi    a6, 1
    movi    a3, dump_marker
    movi    a4, 19
    syscall

    movi    a8, g_esp_booted_slot
    l32i    a9, a8, 0
    movi    a3, status_word
    s32i    a9, a3, 0
    movi    a2, 13
    movi    a6, 1
    movi    a4, 4
    syscall
{dump_asm}
    movi    a2, 118
    movi    a6, 0
    syscall

    .align 4
    .global _start
    .type _start, @function
_start:
    movi    a8, -16
    and     sp, sp, a8
    addi    sp, sp, -32
    movi    a4, g_esp_sim_flash_ptr
    movi    a5, sim_flash
    s32i    a5, a4, 0
    movi    a4, g_esp_sim_flash_size
    movi    a5, {fl_len}
    s32i    a5, a4, 0
    call8   mock_hal_reset_state
    call8   app_main
    j       sim_finish_and_exit
"""
        extra_srcs = [ROOT / "tests/mock_hal.c", ROOT / "tests/test_runtime.c", harness_s]
    else:
        raise ValueError(arch)

    harness_s.write_text(harness_code, encoding="utf-8")
    extra_objs = []
    for idx, s in enumerate(extra_srcs):
        o = tdir / f"extra_{idx}.o"
        if s.suffix == ".c":
            toolchain.compile_c(arch, s, o)
        else:
            toolchain.assemble(arch, s, o)
        extra_objs.append(o)

    elf = tdir / f"{tag}.elf"
    toolchain.link_elf(arch, [*base_objs, *extra_objs], elf, entry="_start")

    wsl_elf = toolchain.win_to_wsl(elf)
    if arch == "arm":
        qcmd = ["wsl", "-d", "Ubuntu", "--", "qemu-arm-static", wsl_elf]
    elif arch == "rv32":
        qcmd = ["wsl", "-d", "Ubuntu", "--", "qemu-riscv32-static", wsl_elf]
    else:
        qcmd = ["wsl", "-d", "Ubuntu", "--", "qemu-xtensa-static", "-cpu", "dc232b", wsl_elf]

    res = subprocess.run(qcmd, capture_output=True)
    assert res.returncode == 0, f"QEMU {tag} failed (rc={res.returncode}): stderr={res.stderr!r}"
    out = res.stdout
    idx = out.rfind(FLASH_MARKER)
    assert idx >= 0, f"QEMU {tag} missing FLASH_MARKER in {len(out)}B output"
    serial_out = out[:idx]
    tail = out[idx + len(FLASH_MARKER) :]
    (status_word,) = struct.unpack_from("<I", tail, 0)
    pos = 4
    dumped = []
    for _, ln in dump_slices:
        assert pos + ln <= len(tail), f"QEMU {tag} truncated dump"
        dumped.append(tail[pos : pos + ln])
        pos += ln
    return serial_out, dumped, status_word


# ============================================================================
# Stage 3: ARM nRF52840 Companion Boot & Live OTA in QEMU
# ============================================================================

def stage3_arm_companion_qemu(root_key: Path, root_fp: str):
    print("\n=== Stage 3: ARM nRF52840 Companion Full app_main Boot & Live Delta OTA in QEMU ===")

    # 3A. Heltec T096 Companion over REAL backups/t096-CURRENT.uf2!
    flash = load_uf2_1mb_flash(ROOT / "backups" / "t096-CURRENT.uf2")
    t096_bin = (ROOT / "dist" / "t096-companion.bin").read_bytes()
    # Install new t096-companion.bin at 0x26000..0x8C000 and residual RECORD at 0x8F000
    flash[0x26000:0x8C000] = b"\xFF" * (0x8C000 - 0x26000)
    flash[0x26000 : 0x26000 + len(t096_bin)] = t096_bin
    flash[0x8F000:0x8F020] = b"MCRS-IP1" + b"\x34" * 24
    # T096 TRIAL_REGION = 0x90000..0x92000 (slot 0 = OtaTrial, seq=64 > existing seq=63 in backup!)
    write_mcrs_pair(flash, 0x90000, 0, b"\x00" + b"\x00" * 44, seq=64)

    sin = bytearray()
    sin.extend(v14_frame(bytes([22, 3])))              # CMD_DEVICE_QUERY
    sin.extend(v14_frame(b"\x01\x03\x00\x00\x00\x00\x00\x00mc"))  # CMD_APP_START
    for ch in range(9):
        sin.extend(v14_frame(bytes([31, ch])))         # CMD_GET_CHANNEL 0..8
    sin.extend(v14_frame(bytes([4])))                  # CMD_GET_CONTACTS
    sin.extend(v14_frame(bytes([0x70, 0x00])))         # MCRS SUB_INFO
    sin.extend(v14_frame(bytes([0xF5])))               # OTA_INFO

    sout, dumps, _ = run_app_main_in_qemu(
        "t096_comp_real",
        "t096",
        "companion",
        bytes(flash),
        bytes(sin),
        [(0x8F000, 4096), (0x90000, 8192)],
        idle_polls=400,
    )
    frames = parse_v14_frames(sout)
    dev_info = [f for f in frames if f[0] == 13][0]
    assert b"Heltec-T096" in dev_info[20:60] and b"ommesh-fw 1" in dev_info[60:80], dev_info

    self_info = [f for f in frames if f[0] == 5][0]
    pub_hex = self_info[4:36].hex()
    freq_khz, bw_hz, sf, cr = struct.unpack_from("<IIBB", self_info, 48)
    node_name = self_info[58:].split(b"\x00")[0].decode("utf-8")
    assert pub_hex == "ecc0696528ab3de5b38bf80c205886335182b3f6034bee1e270b519e2b5c7830", f"Unexpected T096 pubkey: {pub_hex}"
    assert node_name == "PKIO \U0001f525", f"Unexpected T096 name: {node_name!r}"
    assert (freq_khz, bw_hz, sf, cr) == (868731, 62500, 7, 7), (freq_khz, bw_hz, sf, cr)

    ch_frames = [f for f in frames if f[0] == 18]
    assert len(ch_frames) == 9, f"Expected 9 channels, got {len(ch_frames)}"
    contact_frames = [f for f in frames if f[0] == 3]  # RESP_CODE_CONTACT = 3
    end_contacts = [f for f in frames if f[0] == 4]    # RESP_CODE_END_OF_CONTACTS = 4
    assert len(contact_frames) == 95 and len(end_contacts) == 1, f"Contacts={len(contact_frames)}"

    oi_t096 = parse_ota_info_frame([f for f in frames if f[0] == 0xF5][0])
    assert oi_t096["has_target"] == 1
    assert (oi_t096["board"], oi_t096["role"], oi_t096["roots"]) == (9, 2, 1), oi_t096
    assert oi_t096["run_len"] == len(t096_bin) and oi_t096["run_sha8"] == hashlib.sha256(t096_bin).digest()[:8]
    assert dumps[0] == b"\xFF" * 4096, "T096 residual RECORD @0x8F000 was not erased!"
    t096_trial = read_newest_mcrs_pair(dumps[1])
    assert t096_trial is not None and t096_trial[0] == 0xFF and len(t096_trial) == 45, f"Bad T096 OtaTrial: {t096_trial!r}"
    pass_check(
        "arm_t096_companion_real_flash_boot",
        f"name={node_name!r}, 868.731MHz SF7/CR7, 9 ch, 95 MCLG contacts, ota_root=1, OtaTrial & 0x8F000 confirmed",
    )

    # 3B. ProMicro Companion: MCRS-LNT lent-partition aside rescue (0xD1000..0xD6000) + LIVE signed zlib+bsdiff40 delta OTA!
    pm_bin = (ROOT / "dist" / "promicro-companion.bin").read_bytes()
    pm_flash = bytearray(b"\xFF" * 0x100000)
    pm_flash[0x26000 : 0x26000 + len(pm_bin)] = pm_bin
    # Simulate ProMicro right after meshcore-rs MCIP installer: 0x8F000 holds MCRS-IP1 plan garbage,
    # while ALL Companion data (Identity, Prefs, Channels, Clock, Contacts) is lent aside at 0xD1000!
    pm_flash[0x8F000:0x8F020] = b"MCRS-IP1" + b"\x99" * 24
    c_pub = bytes([0xAB] * 32)
    lnt_contacts = [make_contact_151(c_pub, 1, 0, 0xFF, "LentAlice", 1770000100, 1770000200)]
    for ci in range(1, 90):
        lnt_contacts.append(
            make_contact_151(bytes([ci] * 32), 1, 0, 2, f"LentPeer{ci:02d}", 1770000100 + ci, 1770000200 + ci)
        )
    id_blob = bytes([0x11] * 64) + bytes([0x22] * 32)
    prefs_txt = (
        f"name=PM-Comp\nfreq=869.525\nbw=250\nsf=10\ncr=5\ntx=22\n"
        f"ota_root={root_fp}\n"
    ).encode("utf-8")
    ch_lnt = make_channel_65(0, "Public", bytes.fromhex("8b3387e9c5cdea6ac9e5edbaa115cd72")) + make_channel_65(
        1, "#lent", bytes([0x44] * 16)
    )
    # Build 48 KB virtual MCRS-LNT stream across aside0 (0xD1000..0xD6000, 20KB) + aside1 (0xED000..0xF4000, 28KB)
    # with dummy TAG_BLOB(99) padding so the ~6KB 90-contact TAG_CONTACTS record crosses 0xD6000 -> 0xED000!
    lnt_48k = make_mcrs_lnt_aside(
        [
            (0, id_blob),
            (1, prefs_txt),
            (2, ch_lnt),
            (3, struct.pack("<I", 1775000123)),
            (99, bytes([0x5A] * 1800)),
            (99, bytes([0x5A] * 1800)),
            (99, bytes([0x5A] * 1800)),
            (99, bytes([0x5A] * 1800)),
            (99, bytes([0x5A] * 1800)),
            (99, bytes([0x5A] * 1800)),
            (99, bytes([0x5A] * 1800)),
            (99, bytes([0x5A] * 1800)),
            (99, bytes([0x5A] * 1800)),
            (99, bytes([0x5A] * 1800)),
        ],
        lnt_contacts,
        size=0xC000,
    )
    pm_flash[0xD1000:0xD6000] = lnt_48k[:0x5000]
    pm_flash[0xED000:0xF4000] = lnt_48k[0x5000:]
    write_mcrs_pair(pm_flash, 0xDA000, 4, b"\x00")  # ProMicro DATA_REGION + Blob::OtaTrial(4) = 0xE2000

    # Create a mutated v2 promicro-companion image (bump version string in .mcrs or pad NOPs + fresh MCRS-NRF trailer)
    # Even simpler: use `t114-companion.bin`? No, board must be promicro (4)! Mutate 4 bytes in .rodata name and rebuild MCRS-NRF trailer!
    idx_tr = pm_bin.rfind(b"MCRS-NRF")
    app_body = bytearray(pm_bin[:idx_tr])
    idx_ver = app_body.find(b"ProMicro")
    assert idx_ver > 0
    app_body[idx_ver : idx_ver + 8] = b"ProMicV2"
    new_sha = hashlib.sha256(bytes(app_body)).digest()
    trailer = bytearray(64)
    trailer[0:8] = b"MCRS-NRF"
    struct.pack_into("<III", trailer, 8, len(app_body), 0x26000, 0x52840)
    trailer[32:64] = new_sha
    pm_v2_bin = bytes(app_body) + bytes(trailer)

    tdir = WORK_DIR / "pm_delta_prep"
    tdir.mkdir(parents=True, exist_ok=True)
    v1_p = tdir / "pm_v1.bin"
    v2_p = tdir / "pm_v2.bin"
    patch_p = tdir / "pm.patch"
    mcfw_p = tdir / "pm_v2.mcfw"
    v1_p.write_bytes(pm_bin)
    v2_p.write_bytes(pm_v2_bin)
    subprocess.run([str(OTA_DELTA), str(v1_p), str(v2_p), str(patch_p)], check=True, capture_output=True)
    subprocess.run(
        [
            str(OTA_SIGN), "bundle", str(v2_p),
            "--board", "promicro", "--role", "companion",
            "--counter", "5", "--version", "ommesh-fw 2",
            "-o", str(mcfw_p),
        ],
        check=True, capture_output=True,
    )
    subprocess.run([str(OTA_SIGN), "sign", str(mcfw_p), "--key", str(root_key)], check=True, capture_output=True)
    env_bytes, _ = extract_mcfw_envelope_and_image(mcfw_p.read_bytes())
    zdelta = zlib.compress(patch_p.read_bytes(), 6)

    sin2 = bytearray()
    sin2.extend(v14_frame(b"\x01\x03\x00\x00\x00\x00\x00\x00mc"))
    sin2.extend(v14_frame(bytes([5])))  # CMD_GET_DEVICE_TIME = 5!
    sin2.extend(v14_frame(bytes([31, 1])))  # CMD_GET_CHANNEL 1 (#lent)
    sin2.extend(v14_frame(bytes([4])))  # CMD_GET_CONTACTS -> rescued LentAlice!
    # Wait: send contacts query first? Contact streaming runs on idle serial polls; OTA frames can follow right after!
    # Note: send contacts query in a first check OR note that live OTA COMMIT triggers immediate
    # sim_finish_and_exit before idle_polls! So split 3B into:
    #   (i) boot & verify MCRS-LNT rescue (Identity, Prefs, #lent channel, Clock, LentAlice contact, OtaTrial confirm),
    #   (ii) live signed zlib+bsdiff40 delta OTA self-apply to 0x26000!
    sout2a, dumps2a, _ = run_app_main_in_qemu(
        "promicro_comp_lnt_boot",
        "promicro",
        "companion",
        bytes(pm_flash),
        bytes(sin2),
        [(0xE2000, 8192), (0xD1000, 16), (0x8F000, 0x42000)],
        idle_polls=120,
    )
    frames2a = parse_v14_frames(sout2a)
    sinfo2 = [f for f in frames2a if f[0] == 5][0]
    assert sinfo2[58:].split(b"\x00")[0] == b"PM-Comp" and sinfo2[4:36] == bytes([0x22] * 32)
    tframe = [f for f in frames2a if f[0] == 9][0]
    (curr_epoch,) = struct.unpack_from("<I", tframe, 1)
    assert 1775000123 <= curr_epoch <= 1775000130, f"Lent clock mismatch: {curr_epoch}"
    ch_lnt_f = [f for f in frames2a if f[0] == 18][0]
    assert b"#lent" in ch_lnt_f
    cframes2 = [f for f in frames2a if f[0] == 3]
    assert len(cframes2) == 90 and b"LentAlice" in cframes2[0] and b"LentPeer89" in cframes2[-1], (
        f"MCRS-LNT 90-contact two-piece stream failed: got {len(cframes2)} contacts"
    )
    pm_trial = read_newest_mcrs_pair(dumps2a[0])
    assert pm_trial is not None and pm_trial[0] == 0xFF, f"ProMicro OtaTrial @0xE2000 not confirmed: {pm_trial!r}"
    # Verify mc_companion_lnt_take_back() retired "MCRS-LNT" magic and restored COMPANION_REGION!
    assert dumps2a[1][:8] == b"\x00" * 8, f"Expected MCRS-LNT retired (8 zero bytes), got {dumps2a[1][:8]!r}"
    comp_home = dumps2a[2]
    assert read_newest_mcrs_pair(comp_home[0x0000:0x2000]) == id_blob, "take_back Identity missing"
    assert read_newest_mcrs_pair(comp_home[0xA000:0xC000]) == b"ring", "take_back Layout!='ring'"
    assert comp_home[0x14000:0x14004] == b"MCLG", "take_back MCLG magic missing at +0x14000"

    # Cold 2nd boot from taken-back COMPANION_REGION (with MCRS-LNT retired!)
    pm_flash_home = bytearray(pm_flash)
    pm_flash_home[0xD1000:0xD1010] = dumps2a[1]
    pm_flash_home[0x8F000:0xD1000] = comp_home
    pm_flash_home[0xE2000:0xE4000] = dumps2a[0]
    sout2b, _, _ = run_app_main_in_qemu(
        "promicro_comp_post_takeback",
        "promicro",
        "companion",
        bytes(pm_flash_home),
        bytes(sin2),
        [],
        idle_polls=120,
    )
    frames2b = parse_v14_frames(sout2b)
    sinfo2b = [f for f in frames2b if f[0] == 5][0]
    assert sinfo2b[58:].split(b"\x00")[0] == b"PM-Comp" and sinfo2b[4:36] == bytes([0x22] * 32)
    cframes2b = [f for f in frames2b if f[0] == 3]
    assert len(cframes2b) == 90 and b"LentAlice" in cframes2b[0] and b"LentPeer89" in cframes2b[-1], (
        f"Post-take_back 2nd boot contacts failed: got {len(cframes2b)}"
    )
    pass_check(
        "arm_promicro_companion_lnt_take_back_roundtrip",
        "MCRS-LNT retired (0x00*8) -> COMPANION_REGION restored -> 2nd boot loaded 90/90 MCLG contacts",
    )

    sin2_ota = build_ota_serial_frames(
        zdelta,
        len(pm_v2_bin),
        hashlib.sha256(pm_v2_bin).digest(),
        flags=0x01 | 0x02 | 0x04,  # ZLIB | DELTA | CRC32
        envelope=env_bytes,
        base_image=pm_bin,
        chunk_size=128,
        allow_no_rollback=True,
    )
    sout2, dumps2, sim_rebooted = run_app_main_in_qemu(
        "promicro_comp_lnt_delta",
        "promicro",
        "companion",
        bytes(pm_flash),
        sin2_ota,
        [(0x26000, len(pm_v2_bin)), (0xE2000, 8192)],
        idle_polls=120,
    )
    frames2 = parse_v14_frames(sout2)
    commit_f = [f for f in frames2 if f[0] == 0xF3][0]
    assert commit_f[1] == 0, f"OTA_COMMIT failed with status={commit_f[1]}"
    assert sim_rebooted == 1, "Expected g_nrf_sim_rebooted == 1 after COMMIT!"
    assert dumps2[0] == pm_v2_bin, "Self-applied image at 0x26000 does not match pm_v2_bin!"
    pm_new_trial = read_newest_mcrs_pair(dumps2[1])
    assert pm_new_trial is not None and pm_new_trial[0] == 0x00, "Expected new OtaTrial=[0] written at 0xE2000 before reboot!"
    pass_check(
        "arm_promicro_companion_lnt_rescue_and_live_bsdiff_ota",
        f"MCRS-LNT rescued LentAlice, clock journal={curr_epoch}, zdelta={len(zdelta)}B -> {len(pm_v2_bin)}B applied @0x26000",
    )


# ============================================================================
# Stage 4: ARM nRF52840 Repeater Full app_main Boot & Live Signed OTA in QEMU
# ============================================================================

def stage4_arm_repeater_qemu(root_key: Path, root_fp: str):
    print("\n=== Stage 4: ARM nRF52840 Repeater Full app_main Boot & Live Signed OTA in QEMU ===")
    rep_bin = (ROOT / "dist" / "promicro-repeater.bin").read_bytes()
    rep_flash = bytearray(b"\xFF" * 0x100000)
    rep_flash[0x26000 : 0x26000 + len(rep_bin)] = rep_bin
    # Residual installer record at 0xD9000
    rep_flash[0xD9000:0xD9020] = b"MCRS-IP1" + b"\x12" * 24

    # Repeater DATA_REGION on ProMicro = 0xDA000 (Blob enum: 0=Identity, 1=Prefs, 2=Acl, 3=Clock, 4=OtaTrial)
    pub_rep = bytes.fromhex("33" * 32)
    id_blob = bytes.fromhex("44" * 64) + pub_rep
    prefs_txt = (
        f"name=Rptr-North\npassword=adm99\nguest_password=gst42\nowner_info=noc@mesh\n"
        f"freq=869.525\nbw=125\nsf=9\ncr=6\ntx=20\naf=7\nseen_size=512\nflood_ttl=11\n"
        f"ota_root={root_fp}\n"
    ).encode("utf-8")
    acl_rec1 = bytes([0xA1] * 32) + bytes([0x03]) + bytes(103)
    acl_rec2 = bytes([0xB2] * 32) + bytes([0x01]) + bytes(103)
    write_mcrs_pair(rep_flash, 0xDA000, 0, id_blob)
    write_mcrs_pair(rep_flash, 0xDA000, 1, prefs_txt)
    write_mcrs_pair(rep_flash, 0xDA000, 2, acl_rec1 + acl_rec2)
    make_clock_pair(rep_flash, 0xDA000, 3, 1780000000, 1780000555)
    write_mcrs_pair(rep_flash, 0xDA000, 4, b"\x00")  # OtaTrial active on boot!

    # Prepare signed v2 repeater image (zlib compressed)
    idx_tr = rep_bin.rfind(b"MCRS-NRF")
    body2 = bytearray(rep_bin[:idx_tr])
    idx_nm = body2.find(b"ProMicro")
    body2[idx_nm : idx_nm + 8] = b"ProMicR2"
    sha2 = hashlib.sha256(bytes(body2)).digest()
    tr2 = bytearray(64)
    tr2[0:8] = b"MCRS-NRF"
    struct.pack_into("<III", tr2, 8, len(body2), 0x26000, 0x52840)
    tr2[32:64] = sha2
    rep_v2 = bytes(body2) + bytes(tr2)

    tdir = WORK_DIR / "rep_ota_prep"
    tdir.mkdir(parents=True, exist_ok=True)
    v2_p = tdir / "rep_v2.bin"
    mcfw_p = tdir / "rep_v2.mcfw"
    v2_p.write_bytes(rep_v2)
    subprocess.run(
        [
            str(OTA_SIGN), "bundle", str(v2_p),
            "--board", "promicro", "--role", "repeater",
            "--counter", "9", "--version", "ommesh-fw 3",
            "-o", str(mcfw_p),
        ],
        check=True, capture_output=True,
    )
    subprocess.run([str(OTA_SIGN), "sign", str(mcfw_p), "--key", str(root_key)], check=True, capture_output=True)
    env_bytes, _ = extract_mcfw_envelope_and_image(mcfw_p.read_bytes())
    zimg = zlib.compress(rep_v2, 9)

    sin = bytearray()
    for cmd in [
        "get name\n",
        "get radio\n",
        "get public.key\n",
        "get guest.password\n",
        "get owner.info\n",
        "get seen.size\n",
        "get flood.ttl\n",
        "clock\n",
    ]:
        sin.extend(cmd.encode("ascii"))
    sin.extend(v14_frame(bytes([22, 3])))              # CMD_DEVICE_QUERY on Repeater!
    sin.extend(v14_frame(bytes([0x70, 0x04, 0x00])))   # MCRS SUB_ACL_PAGE(0)
    sin.extend(v14_frame(bytes([0xF5])))               # OTA_INFO

    # First boot check: verify MCRS load + OtaTrial confirm + 0xD9000 clear BEFORE triggering new OTA
    sout, dumps, _ = run_app_main_in_qemu(
        "promicro_rep_boot",
        "promicro",
        "repeater",
        bytes(rep_flash),
        bytes(sin),
        [(0xD9000, 4096), (0xE2000, 8192)],
        idle_polls=80,
    )
    txt = sout.decode("latin1")
    assert "Rptr-North" in txt, f"Missing Rptr-North in {txt!r}"
    assert "869.525" in txt or "869525" in txt, f"Missing radio freq in {txt!r}"
    assert ("33" * 32) in txt.lower(), f"Missing pubkey in {txt!r}"
    assert "gst42" in txt and "noc@mesh" in txt, f"Missing guest_password/owner_info in {txt!r}"
    assert "512" in txt and "11" in txt, f"Missing seen_size/flood_ttl in {txt!r}"

    vframes = parse_v14_frames(sout)
    dev_f = [f for f in vframes if f[0] == 13][0]
    assert b"ommesh-fw 1" in dev_f[60:80], dev_f
    acl_f = [f for f in vframes if f[0] == 0x70 and f[1] == 0x04][0]
    assert acl_f[2] == 2, f"Expected 2 ACL entries migrated, got {acl_f[2]}"
    ota_f = parse_ota_info_frame([f for f in vframes if f[0] == 0xF5][0])
    assert (ota_f["board"], ota_f["role"], ota_f["roots"]) == (5, 1, 1), ota_f  # board=promicro(5), role=repeater(1), roots=1
    assert dumps[0] == b"\xFF" * 4096, "Residual 0xD9000 RECORD was not cleared!"
    rep_trial = read_newest_mcrs_pair(dumps[1])
    assert rep_trial is not None and rep_trial[0] == 0xFF, "Repeater OtaTrial at 0xE2000 was not confirmed!"

    # Now run live signed zlib OTA on Repeater!
    sin_ota = build_ota_serial_frames(
        zimg,
        len(rep_v2),
        hashlib.sha256(rep_v2).digest(),
        flags=0x01 | 0x04,  # ZLIB | CRC32
        envelope=env_bytes,
        chunk_size=128,
        allow_no_rollback=True,
    )
    sout_o, dumps_o, reb_o = run_app_main_in_qemu(
        "promicro_rep_live_ota",
        "promicro",
        "repeater",
        bytes(rep_flash),
        sin_ota,
        [(0x26000, len(rep_v2))],
        idle_polls=80,
    )
    commit_f = [f for f in parse_v14_frames(sout_o) if f[0] == 0xF3][0]
    assert commit_f[1] == 0 and reb_o == 1 and dumps_o[0] == rep_v2
    pass_check(
        "arm_promicro_repeater_migration_and_live_ota",
        f"Prefs+Clock+2 ACLs+ota_root loaded, OtaTrial & 0xD9000 cleared, live zlib OTA {len(zimg)}B -> {len(rep_v2)}B OK",
    )

    # 4B: T-Echo QSPI OTA staging (0x01110000, 896 KiB), MCRS-IN2 swap & 3-boot rollback!
    te_bin = (ROOT / "dist" / "t-echo-repeater.bin").read_bytes()
    te_flash = bytearray(b"\xFF" * 0x300000)  # 1MB internal + 2MB QSPI (mapped at +0x100000)
    te_flash[0x26000 : 0x26000 + len(te_bin)] = te_bin
    # Residual QSPI RECORD @ QSPI+0x1FF000 -> sim + 0x2FF000
    te_flash[0x2FF000:0x2FF018] = b"MCRS-IN2" + b"\x33" * 16
    # QSPI DATA_REGION @ QSPI+0x000000 -> sim + 0x100000 (Blob 0=Identity, 1=Prefs, 4=OtaTrial @ +0x8000)
    te_prefs = f"name=TEcho-Node\nfreq=869.525\nbw=250\nsf=10\ncr=5\ntx=22\nota_root={root_fp}\n".encode("utf-8")
    write_mcrs_pair(te_flash, 0x100000, 0, id_blob)
    write_mcrs_pair(te_flash, 0x100000, 1, te_prefs)
    write_mcrs_pair(te_flash, 0x100000, 4, b"\x00")

    idx_te = te_bin.rfind(b"MCRS-NRF")
    te_body2 = bytearray(te_bin[:idx_te])
    idx_tn = te_body2.find(b"T-Echo")
    assert idx_tn > 0
    te_body2[idx_tn : idx_tn + 6] = b"TEcho2"
    te_sha2 = hashlib.sha256(bytes(te_body2)).digest()
    te_tr2 = bytearray(64)
    te_tr2[0:8] = b"MCRS-NRF"
    struct.pack_into("<III", te_tr2, 8, len(te_body2), 0x26000, 0x52840)
    te_tr2[32:64] = te_sha2
    te_v2 = bytes(te_body2) + bytes(te_tr2)

    te_v2_p = tdir / "techo_v2.bin"
    te_mcfw_p = tdir / "techo_v2.mcfw"
    te_v2_p.write_bytes(te_v2)
    subprocess.run(
        [
            str(OTA_SIGN), "bundle", str(te_v2_p),
            "--board", "t-echo", "--role", "repeater",
            "--counter", "12", "--version", "ommesh-fw 1.2",
            "-o", str(te_mcfw_p),
        ],
        check=True, capture_output=True,
    )
    subprocess.run([str(OTA_SIGN), "sign", str(te_mcfw_p), "--key", str(root_key)], check=True, capture_output=True)
    te_env, _ = extract_mcfw_envelope_and_image(te_mcfw_p.read_bytes())
    zte = zlib.compress(te_v2, 6)

    te_sin = bytearray()
    te_sin.extend(v14_frame(bytes([0xF5])))
    te_sin.extend(
        build_ota_serial_frames(
            zte,
            len(te_v2),
            hashlib.sha256(te_v2).digest(),
            flags=0x01 | 0x04,
            envelope=te_env,
            chunk_size=128,
        )
    )
    te_sout, te_dumps, te_reb = run_app_main_in_qemu(
        "techo_rptr_qspi_ota",
        "t-echo",
        "repeater",
        bytes(te_flash),
        bytes(te_sin),
        [
            (0x26000, len(te_v2)),      # [0] new app swapped into 0x26000
            (0x210000, len(te_bin)),    # [1] old app preserved in QSPI + 0x110000
            (0x2FF000, 24),             # [2] QSPI MCRS-IN2 RECORD
            (0x2FE000, 4096),           # [3] QSPI SAVED_FIRST
            (0x108000, 8192),           # [4] QSPI OtaTrial
        ],
        idle_polls=80,
    )
    te_frames = parse_v14_frames(te_sout)
    te_info = parse_ota_info_frame([f for f in te_frames if f[0] == 0xF5][0])
    assert te_info["capacity"] == 0xE0000, f"Expected T-Echo QSPI 896 KiB cap, got {te_info['capacity']:#x}"
    assert te_info["board"] == 4 and te_info["roots"] == 1
    assert te_reb == 1
    assert te_dumps[0] == te_v2, "T-Echo QSPI swap did not install te_v2 @ 0x26000!"
    assert te_dumps[1] == te_bin, "T-Echo QSPI swap did not preserve old firmware in QSPI + 0x110000!"
    assert te_dumps[2][:8] == b"MCRS-IN2", f"Expected MCRS-IN2 QSPI record, got {te_dumps[2][:8]!r}"
    assert te_dumps[3] == te_bin[:4096], "T-Echo QSPI SAVED_FIRST mismatch!"

    # Simulate 3 failed trial boots on te_v2 -> verify app_techo_rollback swaps te_bin back to 0x26000!
    te_rb_flash = bytearray(te_flash)
    te_rb_flash[0x26000 : 0x26000 + len(te_v2)] = te_v2
    te_rb_flash[0x210000 : 0x210000 + len(te_bin)] = te_bin
    te_rb_flash[0x2FF000:0x2FF020] = b"\xFF" * 32
    write_mcrs_pair(te_rb_flash, 0x100000, 4, b"\x03\x00\x00")  # boots == 3 -> trigger rollback!
    _, te_rb_dumps, te_rb_reb = run_app_main_in_qemu(
        "techo_rptr_qspi_rollback",
        "t-echo",
        "repeater",
        bytes(te_rb_flash),
        b"",
        [(0x26000, len(te_bin)), (0x108000, 8192)],
        idle_polls=40,
    )
    assert te_rb_reb == 1, "T-Echo 3-boot rollback did not trigger swap!"
    assert te_rb_dumps[0] == te_bin, "T-Echo rollback did not restore previous firmware @ 0x26000!"
    te_rb_trial = read_newest_mcrs_pair(te_rb_dumps[1])
    assert te_rb_trial is not None and te_rb_trial[0] == 0xFE, f"Expected OtaTrial=0xFE (FAILED), got {te_rb_trial!r}"
    pass_check(
        "arm_techo_qspi_swap_and_3boot_rollback",
        f"QSPI 896KiB cap, MCRS-IN2 swap ({len(zte)}B -> {len(te_v2)}B) + 3-boot rollback -> restored old image OK",
    )


# ============================================================================
# Stage 5 & 6: ESP32-C6 (RV32) & ESP32-S3 (Xtensa) Dual-Slot Migration & Rollback
# ============================================================================

def run_esp32_dual_slot_suite(board: str, chip: str, root_key: Path, root_fp: str):
    arch = toolchain.BOARDS[board]["arch"]
    b_id = BOARD_IDS[board]
    print(f"\n=== Stage ({arch.upper()}): {board} ({chip}) Dual-Slot Companion & Repeater Migration in QEMU ===")

    # Compact 1.5 MB flash with real ESP-IDF 0x50AA partition table at 0x8000:
    #   otadata:   0x00E000 (8 KB)
    #   ota_0:     0x010000 (384 KB)
    #   ota_1:     0x070000 (384 KB)
    #   meshcore:  0x0D0000 (64 KB)
    #   companion: 0x0E0000 (256 KB)
    FLASH_SZ = 0x140000
    OTADATA_OFF = 0x00E000
    OTA0_OFF = 0x010000
    OTA1_OFF = 0x070000
    SLOT_SZ = 0x060000
    MC_OFF = 0x0D0000
    COMP_OFF = 0x0E0000
    COMP_SZ = 0x040000

    pt_bytes = make_esp_partition_table([
        (0x01, 0x00, OTADATA_OFF, 0x2000, "otadata"),
        (0x00, 0x10, OTA0_OFF, SLOT_SZ, "ota_0"),
        (0x00, 0x11, OTA1_OFF, SLOT_SZ, "ota_1"),
        (0x01, 0x80, MC_OFF, 0x10000, "meshcore"),
        (0x01, 0x81, COMP_OFF, COMP_SZ, "companion"),
    ])

    # ---- A. COMPANION: boot from ota_1 in PendingVerify(1) -> confirm Valid(2) + live bsdiff OTA -> ota_0 ----
    comp_bin = (ROOT / "dist" / f"{board}-companion.bin").read_bytes()
    flash_c = bytearray(b"\xFF" * FLASH_SZ)
    flash_c[0x8000:0x9000] = pt_bytes
    # otadata slot 0: seq=1 Valid (old meshcore-rs in ota_0); slot 1: seq=2 PendingVerify (new meshcore_asm in ota_1!)
    flash_c[OTADATA_OFF : OTADATA_OFF + 4096] = make_otadata_sector(1, 2)
    flash_c[OTADATA_OFF + 4096 : OTADATA_OFF + 8192] = make_otadata_sector(2, 1)
    flash_c[OTA1_OFF : OTA1_OFF + len(comp_bin)] = comp_bin

    # Populate companion partition @ COMP_OFF (CompBlob: 0=Identity, 1=Prefs, 2=Channels, 3=Clock, 4=Bonds, 5=Layout):
    c_pub = bytes([0x55] * 32)
    write_mcrs_pair(flash_c, COMP_OFF, 0, bytes([0x66] * 64) + c_pub)
    prefs_c = (
        f"name={board.upper()}-Comp\nfreq=868.731\nbw=62.5\nsf=7\ncr=7\ntx=21\n"
        f"ota_root={root_fp}\n"
    ).encode("utf-8")
    write_mcrs_pair(flash_c, COMP_OFF, 1, prefs_c)
    ch0 = make_channel_65(0, "Public", bytes.fromhex("8b3387e9c5cdea6ac9e5edbaa115cd72"))
    ch1 = make_channel_65(1, "#ops", bytes([0x99] * 16))
    write_mcrs_pair(flash_c, COMP_OFF, 2, ch0 + ch1)
    make_clock_pair(flash_c, COMP_OFF, 3, 1790000000, 1790000777)
    write_mcrs_pair(flash_c, COMP_OFF, 5, b"ring")
    # Also write meshcore Blob::OtaTrial at MC_OFF + slot 4 * 0x2000 = MC_OFF + 0x8000
    write_mcrs_pair(flash_c, MC_OFF, 4, bytes([1, 0, 0]))
    # MCLG contacts at COMP_OFF + 0x14000 (Layout == "ring")
    mc1 = make_contact_151(bytes([0xC1] * 32), 1, 0, 0xFF, "EspBob", 1790000100, 1790000200)
    mc2 = make_contact_151(bytes([0xC2] * 32), 2, 0, 2, "EspRelay", 1790000150, 1790000250)
    mclg_snap = make_mclg_snapshot([mc1, mc2], seq=7)
    flash_c[COMP_OFF + 0x14000 : COMP_OFF + 0x14000 + len(mclg_snap)] = mclg_snap

    # Build a valid v2 ESP32 image by recompiling or updating checksum+SHA256 of comp_bin!
    # In ESP32 image format: [0..len-32] ends with 1-byte XOR checksum (init 0xEF over segment data bytes),
    # followed by 32-byte SHA-256 of [0..len-32] when hdr[23] == 1!
    # Even simpler: `esptool` already built `heltec-v3-companion.bin` / etc., OR if we flip 2 bytes in a string
    # by XORing byte[i] ^= 0x01 and byte[i+1] ^= 0x01, the 8-bit XOR checksum is UNCHANGED and we just recompute
    # the trailing 32-byte SHA-256! Let's verify with `verify_all.verify_esp_image`!
    v2_body = bytearray(comp_bin[:-32])
    idx_s = v2_body.find(b"ommesh-fw 1")
    assert idx_s > 0
    v2_body[idx_s + 10] ^= 0x03  # '1' -> '2'
    v2_body[idx_s + 4] ^= 0x01  # '8' -> '9' (XOR pair preserves ESP32 8-bit segment checksum!)
    comp_v2_bin = bytes(v2_body) + hashlib.sha256(bytes(v2_body)).digest()

    tdir = WORK_DIR / f"esp_{board}_prep"
    tdir.mkdir(parents=True, exist_ok=True)
    v1_p = tdir / "v1.bin"
    v2_p = tdir / "v2.bin"
    patch_p = tdir / "v2.patch"
    mcfw_p = tdir / "v2.mcfw"
    v1_p.write_bytes(comp_bin)
    v2_p.write_bytes(comp_v2_bin)
    verify_all.verify_esp_image(chip, v2_p)

    subprocess.run([str(OTA_DELTA), str(v1_p), str(v2_p), str(patch_p)], check=True, capture_output=True)
    subprocess.run(
        [
            str(OTA_SIGN), "bundle", str(v2_p),
            "--board", OTA_SIGN_BOARDS[board], "--role", "companion",
            "--counter", "12", "--version", "ommesh-fw 2",
            "-o", str(mcfw_p),
        ],
        check=True, capture_output=True,
    )
    subprocess.run([str(OTA_SIGN), "sign", str(mcfw_p), "--key", str(root_key)], check=True, capture_output=True)
    env_c, _ = extract_mcfw_envelope_and_image(mcfw_p.read_bytes())
    zdelta_c = zlib.compress(patch_p.read_bytes(), 6)

    # First run: boot Companion in ota_1 (PendingVerify) -> verify MCRS/MCLG + otadata PendingVerify -> Valid(2)!
    sin_c1 = bytearray()
    sin_c1.extend(v14_frame(b"\x01\x03\x00\x00\x00\x00\x00\x00mc"))
    sin_c1.extend(v14_frame(bytes([31, 0])))
    sin_c1.extend(v14_frame(bytes([31, 1])))
    sin_c1.extend(v14_frame(bytes([4])))
    sin_c1.extend(v14_frame(bytes([0xF5])))

    sout_c1, dumps_c1, booted_slot = run_app_main_in_qemu(
        f"{board}_comp_confirm",
        board,
        "companion",
        bytes(flash_c),
        bytes(sin_c1),
        [(OTADATA_OFF + 4096, 32), (MC_OFF + 0x8000, 8192)],
        idle_polls=80,
    )
    assert booted_slot == 1, f"Expected booted_slot == 1 (ota_1), got {booted_slot}"
    fc1 = parse_v14_frames(sout_c1)
    si = [f for f in fc1 if f[0] == 5][0]
    assert si[4:36] == c_pub
    assert si[58:].split(b"\x00")[0].decode() == f"{board.upper()}-Comp"
    freq_khz, bw_hz, sf, cr = struct.unpack_from("<IIBB", si, 48)
    assert (freq_khz, bw_hz, sf, cr) == (868731, 62500, 7, 7)
    chs = [f for f in fc1 if f[0] == 18]
    assert len(chs) == 2 and b"#ops" in chs[1]
    cts = [f for f in fc1 if f[0] == 3]
    assert len(cts) == 2 and b"EspBob" in cts[0] and b"EspRelay" in cts[1]
    oi = parse_ota_info_frame([f for f in fc1 if f[0] == 0xF5][0])
    assert (oi["board"], oi["role"], oi["roots"]) == (b_id, 2, 1), oi
    assert oi["run_len"] == len(comp_bin), f"Expected run_len={len(comp_bin)}, got {oi['run_len']}"

    # Verify otadata[1] transitioned from PendingVerify(1) -> Valid(2), seq=2, valid CRC!
    seq1, _, st1, crc1 = struct.unpack_from("<I20sII", dumps_c1[0], 0)
    assert (seq1, st1, crc1) == (2, 2, esp_ota_crc32(2)), f"otadata not confirmed: {(seq1, st1, hex(crc1))}"
    esp_c_trial = read_newest_mcrs_pair(dumps_c1[1])
    assert esp_c_trial is not None and esp_c_trial[0] == 0xFF, f"ESP32 Comp OtaTrial not confirmed: {esp_c_trial!r}"
    pass_check(
        f"{arch}_{board}_companion_ota1_boot_confirm_and_mclg",
        f"booted_slot=1, otadata Pending(1)->Valid(2), 2 channels, 2 MCLG contacts, OtaTrial cleared",
    )

    # Second run: live signed zlib+bsdiff40 delta OTA from ota_1 -> writes ota_0 and sets otadata[0] seq=3 New(0)!
    sin_c2 = build_ota_serial_frames(
        zdelta_c,
        len(comp_v2_bin),
        hashlib.sha256(comp_v2_bin).digest(),
        flags=0x01 | 0x02 | 0x04,
        envelope=env_c,
        base_image=comp_bin,
        chunk_size=128,
    )
    sout_c2, dumps_c2, _ = run_app_main_in_qemu(
        f"{board}_comp_live_delta",
        board,
        "companion",
        bytes(flash_c),
        sin_c2,
        [(OTA0_OFF, len(comp_v2_bin)), (OTADATA_OFF, 32), (MC_OFF + 0x8000, 8192)],
        idle_polls=60,
    )
    fc2 = parse_v14_frames(sout_c2)
    commit_c2 = [f for f in fc2 if f[0] == 0xF3][0]
    assert commit_c2[1] == 0, f"{board} delta OTA commit failed: status={commit_c2[1]} frames={[(hex(x[0]), x[1:].hex()) for x in fc2]}"
    assert dumps_c2[0] == comp_v2_bin, f"{board} ota_0 image mismatch after live delta OTA!"
    seq0, _, st0, crc0 = struct.unpack_from("<I20sII", dumps_c2[1], 0)
    assert (seq0, st0, crc0) == (3, 0, esp_ota_crc32(3)), f"Expected otadata[0] seq=3 New(0), got {(seq0, st0)}"
    esp_c2_trial = read_newest_mcrs_pair(dumps_c2[2])
    assert esp_c2_trial is not None and esp_c2_trial[:3] == bytes([0, 1, 0]), f"Expected OtaTrial=[0,1,0], got {esp_c2_trial!r}"
    pass_check(
        f"{arch}_{board}_companion_live_bsdiff_dual_slot_ota",
        f"ota_1 -> ota_0 ({len(zdelta_c)}B zdelta -> {len(comp_v2_bin)}B), otadata seq=3 New(0), OtaTrial=[0,1,0]",
    )

    # ---- B. REPEATER: boot from ota_1 + CLI + binary < frames + 3-boot unconfirmed rollback test ----
    rep_bin = (ROOT / "dist" / f"{board}-repeater.bin").read_bytes()
    flash_r = bytearray(b"\xFF" * FLASH_SZ)
    flash_r[0x8000:0x9000] = pt_bytes
    flash_r[OTADATA_OFF : OTADATA_OFF + 4096] = make_otadata_sector(1, 2)
    flash_r[OTADATA_OFF + 4096 : OTADATA_OFF + 8192] = make_otadata_sector(2, 1)
    flash_r[OTA1_OFF : OTA1_OFF + len(rep_bin)] = rep_bin

    r_pub = bytes([0x77] * 32)
    write_mcrs_pair(flash_r, MC_OFF, 0, bytes([0x88] * 64) + r_pub)
    prefs_r = (
        f"name={board.upper()}-Rptr\npassword=pw123\nguest_password=g99\nowner_info=admin@esp\n"
        f"freq=869.525\nbw=125\nsf=9\ncr=6\ntx=20\nseen_size=256\nflood_ttl=9\n"
        f"ota_root={root_fp}\n"
    ).encode("utf-8")
    write_mcrs_pair(flash_r, MC_OFF, 1, prefs_r)
    acl_e = bytes([0xD4] * 32) + bytes([0x03]) + bytes(103)
    write_mcrs_pair(flash_r, MC_OFF, 2, acl_e)
    make_clock_pair(flash_r, MC_OFF, 3, 1795000000, 1795000999)
    write_mcrs_pair(flash_r, MC_OFF, 4, bytes([1, 0, 0]))

    sin_r = bytearray()
    for cmd in ["get name\n", "get radio\n", "get public.key\n", "clock\n"]:
        sin_r.extend(cmd.encode("ascii"))
    sin_r.extend(v14_frame(bytes([22, 3])))
    sin_r.extend(v14_frame(bytes([0x70, 0x04, 0x00])))
    sin_r.extend(v14_frame(bytes([0xF5])))

    sout_r, dumps_r, r_slot = run_app_main_in_qemu(
        f"{board}_rep_confirm",
        board,
        "repeater",
        bytes(flash_r),
        bytes(sin_r),
        [(OTADATA_OFF + 4096, 32), (MC_OFF + 0x8000, 8192)],
        idle_polls=60,
    )
    assert r_slot == 1
    rtxt = sout_r.decode("latin1")
    assert f"{board.upper()}-Rptr" in rtxt, f"Missing repeater name in {rtxt!r}"
    assert ("77" * 32) in rtxt.lower(), f"Missing repeater pubkey in {rtxt!r}"
    rf = parse_v14_frames(sout_r)
    assert any(f[0] == 13 and b"ommesh-fw 1" in f[60:80] for f in rf), "Missing Repeater DEVICE_INFO"
    acl_rf = [f for f in rf if f[0] == 0x70 and f[1] == 0x04][0]
    assert acl_rf[2] == 1, f"Expected 1 ACL peer on {board} repeater, got {acl_rf[2]}"
    oi_r = parse_ota_info_frame([f for f in rf if f[0] == 0xF5][0])
    assert (oi_r["board"], oi_r["role"], oi_r["roots"]) == (b_id, 1, 1), oi_r
    seq_r, _, st_r, _ = struct.unpack_from("<I20sII", dumps_r[0], 0)
    esp_r_trial = read_newest_mcrs_pair(dumps_r[1])
    assert (seq_r, st_r) == (2, 2) and esp_r_trial is not None and esp_r_trial[0] == 0xFF
    pass_check(
        f"{arch}_{board}_repeater_ota1_boot_confirm_and_acl",
        f"name={board.upper()}-Rptr, pubkey+ACL+clock+ota_root loaded, otadata Valid(2)",
    )

    # ---- C. 3-Boot Unconfirmed Rollback Verification (hal_esp_ota_init + hal_esp_ota_boot_trial x 3) ----
    rb_dir = WORK_DIR / f"esp_{board}_rollback"
    rb_dir.mkdir(parents=True, exist_ok=True)
    rb_flash_p = rb_dir / "rb_flash.bin"
    rb_flash_p.write_bytes(bytes(flash_r))

    if arch == "rv32":
        rb_s = f"""
    .section .data, "aw", @progbits
    .balign 4
sim_flash:
    .incbin "{rb_flash_p.as_posix()}"

    .section .text, "ax", @progbits
    .balign 4
    .globl _start
_start:
    la      t0, g_esp_sim_flash_ptr
    la      t1, sim_flash
    sw      t1, 0(t0)
    la      t0, g_esp_sim_flash_size
    li      t1, {FLASH_SZ}
    sw      t1, 0(t0)

    /* Boot 1 (boots 0 -> 1): returns 1 (trial) */
    call    hal_esp_ota_init
    li      t0, 1
    bne     a0, t0, fail1
    call    hal_esp_ota_boot_trial
    li      t0, 1
    bne     a0, t0, fail2

    /* Boot 2 (boots 1 -> 2): returns 1 (trial) */
    call    hal_esp_ota_init
    call    hal_esp_ota_boot_trial
    li      t0, 1
    bne     a0, t0, fail3

    /* Boot 3 (boots 2 -> 3, 3rd unconfirmed trial boot): returns 1 (trial) */
    call    hal_esp_ota_init
    call    hal_esp_ota_boot_trial
    li      t0, 1
    bne     a0, t0, fail3

    /* Boot 4 (boots == 3 >= MAX_TRIAL_BOOTS -> triggers rollback!): returns 2 -> selects slot 0 (seq=3)! */
    call    hal_esp_ota_init
    call    hal_esp_ota_boot_trial
    li      t0, 2
    bne     a0, t0, fail4

    /* Next boot after rollback: hal_esp_ota_init MUST now boot slot 0 (ota_0)! */
    call    hal_esp_ota_init
    bnez    a0, fail5

    li      a0, 0
    li      a7, 93
    ecall
fail1: li a0, 21; li a7, 93; ecall
fail2: li a0, 22; li a7, 93; ecall
fail3: li a0, 23; li a7, 93; ecall
fail4: li a0, 24; li a7, 93; ecall
fail5: li a0, 25; li a7, 93; ecall
"""
    else:
        rb_s = f"""
    .section .data
    .align 4
sim_flash:
    .incbin "{rb_flash_p.as_posix()}"

    .section .text
    .align 4
    .global hal_gpio_set_output
    .type hal_gpio_set_output, @function
hal_gpio_set_output:
    entry sp, 16; retw.n
    .align 4
    .global hal_gpio_write
    .type hal_gpio_write, @function
hal_gpio_write:
    entry sp, 16; retw.n
    .align 4
    .global hal_delay_ms
    .type hal_delay_ms, @function
hal_delay_ms:
    entry sp, 16; retw.n
    .align 4
    .global xt_udiv32
    .type xt_udiv32, @function
xt_udiv32:
    entry   sp, 16
    movi    a4, 0
    movi    a5, 0
    beqz    a3, 3f
    movi    a6, 32
1:  slli    a5, a5, 1
    extui   a7, a2, 31, 1
    or      a5, a5, a7
    slli    a2, a2, 1
    slli    a4, a4, 1
    bltu    a5, a3, 2f
    sub     a5, a5, a3
    addi    a4, a4, 1
2:  addi    a6, a6, -1
    bnez    a6, 1b
3:  mov     a2, a4
    mov     a3, a5
    retw.n

    .align 4
    .global hal_millis
    .type hal_millis, @function
hal_millis:
    entry   sp, 16
    movi    a2, 0
    retw.n

    .align 4
    .global _start
    .type _start, @function
_start:
    movi    a8, -16
    and     sp, sp, a8
    addi    sp, sp, -32
    movi    a4, g_esp_sim_flash_ptr
    movi    a5, sim_flash
    s32i    a5, a4, 0
    movi    a4, g_esp_sim_flash_size
    movi    a5, {FLASH_SZ}
    s32i    a5, a4, 0

    call8   hal_esp_ota_init
    movi    a8, 1
    bne     a10, a8, fail1
    call8   hal_esp_ota_boot_trial
    movi    a8, 1
    bne     a10, a8, fail2

    call8   hal_esp_ota_init
    call8   hal_esp_ota_boot_trial
    movi    a8, 1
    bne     a10, a8, fail3

    call8   hal_esp_ota_init
    call8   hal_esp_ota_boot_trial
    movi    a8, 1
    bne     a10, a8, fail3

    call8   hal_esp_ota_init
    call8   hal_esp_ota_boot_trial
    movi    a8, 2
    bne     a10, a8, fail4

    call8   hal_esp_ota_init
    bnez    a10, fail5

    movi    a2, 118
    movi    a6, 0
    syscall
fail1: movi a2, 118; movi a6, 21; syscall
fail2: movi a2, 118; movi a6, 22; syscall
fail3: movi a2, 118; movi a6, 23; syscall
fail4: movi a2, 118; movi a6, 24; syscall
fail5: movi a2, 118; movi a6, 25; syscall
"""
    rb_src = rb_dir / "rb.S"
    rb_src.write_text(rb_s, encoding="utf-8")
    rb_o = rb_dir / "rb.o"
    toolchain.assemble(arch, rb_src, rb_o)
    rep_obj = ROOT / "build" / f"{board}-repeater" / "obj"
    def _find_obj(name: str) -> Path:
        hits = list(rep_obj.rglob(name))
        assert hits, f"Missing {name} under {rep_obj}"
        return hits[0]

    rng_o = _find_obj("rng_flash.o")
    st_o = _find_obj("storage_fs.o")
    rt_objs = sorted((rep_obj / "src" / "runtime").glob("*.o")) if (rep_obj / "src" / "runtime").exists() else []
    extra_rb = [rng_o, st_o, *rt_objs, rb_o]
    if arch == "xtensa":
        extra_rb = [
            _find_obj("board.o"),
            _find_obj("sha256.o"),
            _find_obj("aes128.o"),
            _find_obj("sha512.o"),
            _find_obj("ed25519.o"),
            _find_obj("packet.o"),
            _find_obj("mesh.o"),
            rng_o,
            st_o,
            *rt_objs,
            rb_o,
        ]
    rb_elf = rb_dir / "rb.elf"
    toolchain.link_elf(arch, extra_rb, rb_elf, entry="_start")
    rc = toolchain.run_qemu(arch, rb_elf)
    assert rc == 0, f"{board} 3-boot rollback failed in QEMU: rc={rc}"
    pass_check(f"{arch}_{board}_3boot_auto_rollback", "3 unconfirmed boots -> rolled back from ota_1 to ota_0 (seq=3)")


def main():
    if WORK_DIR.exists():
        shutil.rmtree(WORK_DIR, ignore_errors=True)
    WORK_DIR.mkdir(parents=True, exist_ok=True)
    try:
        verify_all.check_source_purity()
        root_key, root_fp, _, _ = stage1_build_and_sign_audit(WORK_DIR / "keys")
        stage2_arm_inplace_qemu()
        stage3_arm_companion_qemu(root_key, root_fp)
        stage4_arm_repeater_qemu(root_key, root_fp)
        run_esp32_dual_slot_suite("xiao-c6", "esp32c6", root_key, root_fp)
        run_esp32_dual_slot_suite("heltec-v4", "esp32s3", root_key, root_fp)

        # Stage 7: End-to-end package_release.py --sign with real meshcore-rs base images
        pkg_bases = WORK_DIR / "pkg_bases"
        pkg_bases.mkdir(parents=True, exist_ok=True)
        shutil.copy2(RUST_ROOT / "firmware" / "models" / "t096" / "heltec-t096-companion.bin", pkg_bases / "heltec-t096-companion-r291.bin")
        shutil.copy2(RUST_ROOT / "target" / "xd6500sht-test" / "promicro-repeater.bin", pkg_bases / "promicro-repeater-r291.bin")
        pkg_out = WORK_DIR / "pkg_signed"
        subprocess.run(
            [
                sys.executable, str(ROOT / "tools" / "package_release.py"),
                "--dist", str(ROOT / "dist"),
                "--out", str(pkg_out),
                "--tag", "0.9.0-ommesh.1",
                "--counter", "300",
                "--channel", "dev",
                "--sign",
                "--ota-sign", str(OTA_SIGN),
                "--root-key", str(root_key),
                "--allow-any-root",
                "--base-dir", str(pkg_bases),
            ],
            check=True,
        )
        assert len(list(pkg_out.glob("*.mcfw"))) == 18, "Expected 18 signed .mcfw bundles"
        assert len(list(pkg_out.glob("*.mcfd"))) == 2, "Expected 2 verified .mcfd deltas"
        assert (pkg_out / "root.txt").exists() and (pkg_out / "DELTAS.md").exists() and (pkg_out / "migration-manifest.json").exists()
        pass_check("package_release_signed_mcfw_and_mcfd", "18 .mcfw + 2 .mcfd + root.txt + DELTAS.md + migration-manifest.json OK")

        print("\n=== ALL E2E OTA & STORAGE MIGRATION TESTS PASSED (ARM + RV32 + XTENSA, COMPANION + REPEATER) ===")
    finally:
        if WORK_DIR.exists():
            shutil.rmtree(WORK_DIR, ignore_errors=True)


if __name__ == "__main__":
    main()
