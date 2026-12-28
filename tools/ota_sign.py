#!/usr/bin/env python3
"""Autonomous MCFW v1 / .mcfd firmware signing, verification, delta & promote tool.

100% wire-compatible with:
  - ommesh-fw (src/ota/release.c, src/ota/fwshare.c, src/ota/inflate.c)
  - meshcore-rs tools/ota-sign (crates/meshcore/src/release.rs, fwshare.rs)
  - fw.ommesh.ru / nw.ommesh.ru (meshmap/src/core/releases.ts)

Zero mandatory third-party dependencies (stdlib RFC 8032 Ed25519 + raw interleaved
bsdiff + zlib level 9). Automatically uses `cryptography` (faster Ed25519) and
`zopfli` (~8-10% smaller .mcfd deltas, matching Rust ota-sign) when installed.

Commands:
  ota_sign.py keygen <key-file>
  ota_sign.py fingerprint (--key <file> | --key-env VAR)
  ota_sign.py bundle <image> --board <slug> --role <role> --counter N --version V
                     [--channel stable|dev] [--issued UNIX] -o <out.mcfw>
  ota_sign.py sign <file.mcfw> (--key <file> | --key-env VAR)
  ota_sign.py verify <file.mcfw|file.mcfd> [--root FP]... [--owner FP]... [--base FILE]
  ota_sign.py show <file.mcfw|file.mcfd> [--root FP]... [--owner FP]... [--base FILE]
  ota_sign.py extract <file.mcfw> -o <image>
  ota_sign.py delta <base.mcfw|image> <new.mcfw> -o <out.mcfd>
  ota_sign.py promote <dev.mcfw> --version V [--channel stable|dev] [--issued UNIX]
                      (--key <file> | --key-env VAR) -o <out.mcfw>
"""
from __future__ import annotations

import argparse
import hashlib
import os
import secrets
import struct
import sys
import time
import zlib
from dataclasses import dataclass
from pathlib import Path

MCFW_MAGIC = b"MCFW"
MCFW_FORMAT = 1
MCFW_FIXED_LEN = 53
MCFW_VERSION_MAX = 31
MCFW_MAX_SIGNATURES = 8
MCFW_SIG_ENTRY_SIZE = 96
MCFW_SIGNED_PREFIX = b"MCFW-SIG"
MCFW_FLAG_DEV = 0x01

BOARD_ID_TO_NAME: dict[int, str] = {
    1: "heltec-v4",
    2: "heltec-v3",
    3: "xiao-c6",
    4: "t-echo",
    5: "promicro",
    6: "heltec-paper",
    7: "heltec-t114",
    8: "t3s3",
    9: "heltec-t096",
    10: "heltec-mesh-pocket",
    11: "m5stack-e22",
    12: "heltec-v4-r8",
}
BOARD_NAME_TO_ID: dict[str, int] = {v: k for k, v in BOARD_ID_TO_NAME.items()}

ROLE_ID_TO_NAME: dict[int, str] = {1: "repeater", 2: "companion"}
ROLE_NAME_TO_ID: dict[str, int] = {v: k for k, v in ROLE_ID_TO_NAME.items()}


# =============================================================================
# Ed25519 (RFC 8032): fast `cryptography` backend with pure-Python stdlib fallback
# =============================================================================
try:
    from cryptography.hazmat.primitives.asymmetric.ed25519 import (
        Ed25519PrivateKey as _CryptoPriv,
        Ed25519PublicKey as _CryptoPub,
    )
    from cryptography.hazmat.primitives import serialization as _crypto_ser

    _HAS_CRYPTO = True
except Exception:
    _HAS_CRYPTO = False

try:
    import zopfli.zlib as _zopfli_zlib

    _HAS_ZOPFLI = True
except Exception:
    _HAS_ZOPFLI = False

# Pure-Python RFC 8032 Ed25519 constants
_P = (1 << 255) - 19
_L = (1 << 252) + 27742317777372353535851937790883648493
_D = (-121665 * pow(121666, _P - 2, _P)) % _P
_D2 = (2 * _D) % _P
_I = pow(2, (_P - 1) // 4, _P)
_BY = (4 * pow(5, _P - 2, _P)) % _P


def _xrecover(y: int) -> int:
    xx = (y * y - 1) * pow(_D * y * y + 1, _P - 2, _P) % _P
    x = pow(xx, (_P + 3) // 8, _P)
    if (x * x - xx) % _P != 0:
        x = (x * _I) % _P
    if (x * x - xx) % _P != 0:
        raise ValueError("invalid Ed25519 point")
    if x & 1:
        x = _P - x
    return x


_BX = _xrecover(_BY)
_BASE = (_BX % _P, _BY % _P, 1, (_BX * _BY) % _P)
_NEUTRAL = (0, 1, 1, 0)


def _ed_add(p1: tuple[int, int, int, int], p2: tuple[int, int, int, int]) -> tuple[int, int, int, int]:
    x1, y1, z1, t1 = p1
    x2, y2, z2, t2 = p2
    a = ((y1 - x1) * (y2 - x2)) % _P
    b = ((y1 + x1) * (y2 + x2)) % _P
    c = (t1 * _D2 * t2) % _P
    d = (2 * z1 * z2) % _P
    e = (b - a) % _P
    f = (d - c) % _P
    g = (d + c) % _P
    h = (b + a) % _P
    return ((e * f) % _P, (g * h) % _P, (f * g) % _P, (e * h) % _P)


def _ed_double(p: tuple[int, int, int, int]) -> tuple[int, int, int, int]:
    x1, y1, z1, _ = p
    a = (x1 * x1) % _P
    b = (y1 * y1) % _P
    c = (2 * z1 * z1) % _P
    h = (a + b) % _P
    e = (h - ((x1 + y1) * (x1 + y1))) % _P
    g = (a - b) % _P
    f = (c + g) % _P
    return ((e * f) % _P, (g * h) % _P, (f * g) % _P, (e * h) % _P)


def _ed_scalarmult(pt: tuple[int, int, int, int], e: int) -> tuple[int, int, int, int]:
    e %= _L
    q = _NEUTRAL
    p = pt
    while e > 0:
        if e & 1:
            q = _ed_add(q, p)
        p = _ed_double(p)
        e >>= 1
    return q


def _ed_encode(pt: tuple[int, int, int, int]) -> bytes:
    x, y, z, _ = pt
    zi = pow(z, _P - 2, _P)
    x = (x * zi) % _P
    y = (y * zi) % _P
    return (y | ((x & 1) << 255)).to_bytes(32, "little")


def _ed_decode(b: bytes) -> tuple[int, int, int, int]:
    if len(b) != 32:
        raise ValueError("point must be 32 bytes")
    y_int = int.from_bytes(b, "little")
    sign = (y_int >> 255) & 1
    y = y_int & ((1 << 255) - 1)
    if y >= _P:
        raise ValueError("y >= p")
    x = _xrecover(y)
    if x == 0 and sign == 1:
        raise ValueError("non-canonical zero x")
    if (x & 1) != sign:
        x = _P - x
    return (x, y, 1, (x * y) % _P)


def ed25519_pubkey(seed: bytes) -> bytes:
    if len(seed) != 32:
        raise ValueError("Ed25519 seed must be 32 bytes")
    if _HAS_CRYPTO:
        return _CryptoPriv.from_private_bytes(seed).public_key().public_bytes(
            _crypto_ser.Encoding.Raw, _crypto_ser.PublicFormat.Raw
        )
    h = bytearray(hashlib.sha512(seed).digest())
    h[0] &= 248
    h[31] &= 127
    h[31] |= 64
    a = int.from_bytes(h[:32], "little")
    return _ed_encode(_ed_scalarmult(_BASE, a))


def ed25519_sign(seed: bytes, msg: bytes) -> bytes:
    if len(seed) != 32:
        raise ValueError("Ed25519 seed must be 32 bytes")
    if _HAS_CRYPTO:
        return _CryptoPriv.from_private_bytes(seed).sign(msg)
    h = bytearray(hashlib.sha512(seed).digest())
    h[0] &= 248
    h[31] &= 127
    h[31] |= 64
    a = int.from_bytes(h[:32], "little")
    prefix = bytes(h[32:])
    pub = _ed_encode(_ed_scalarmult(_BASE, a))
    r = int.from_bytes(hashlib.sha512(prefix + msg).digest(), "little") % _L
    r_bytes = _ed_encode(_ed_scalarmult(_BASE, r))
    k = int.from_bytes(hashlib.sha512(r_bytes + pub + msg).digest(), "little") % _L
    s = (r + k * a) % _L
    return r_bytes + s.to_bytes(32, "little")


def ed25519_verify(pub: bytes, msg: bytes, sig: bytes) -> bool:
    if len(pub) != 32 or len(sig) != 64:
        return False
    if _HAS_CRYPTO:
        try:
            _CryptoPub.from_public_bytes(pub).verify(sig, msg)
            return True
        except Exception:
            return False
    try:
        a_pt = _ed_decode(pub)
        r_pt = _ed_decode(sig[:32])
        s = int.from_bytes(sig[32:], "little")
        if s >= _L:
            return False
        k = int.from_bytes(hashlib.sha512(sig[:32] + pub + msg).digest(), "little") % _L
        lhs = _ed_scalarmult(_BASE, s)
        rhs = _ed_add(r_pt, _ed_scalarmult(a_pt, k))
        # Compare in projective coordinates: x1*z2 == x2*z1 and y1*z2 == y2*z1
        return (lhs[0] * rhs[2] - rhs[0] * lhs[2]) % _P == 0 and (
            lhs[1] * rhs[2] - rhs[1] * lhs[2]
        ) % _P == 0
    except Exception:
        return False


def sha256(data: bytes) -> bytes:
    return hashlib.sha256(data).digest()


def fingerprint(pub: bytes) -> bytes:
    return sha256(pub)


# =============================================================================
# MCFW v1 Manifest & Envelope
# =============================================================================
@dataclass
class Manifest:
    board: int
    role: int
    flags: int
    counter: int
    image_len: int
    image_sha256: bytes
    issued: int
    version: str

    def to_bytes(self) -> bytes:
        vb = self.version.encode("utf-8")
        if len(vb) > MCFW_VERSION_MAX:
            raise ValueError(f"version exceeds {MCFW_VERSION_MAX} UTF-8 bytes: {self.version!r}")
        if len(self.image_sha256) != 32:
            raise ValueError("image_sha256 must be 32 bytes")
        return (
            struct.pack(
                "<4sBBBBII32sIB",
                MCFW_MAGIC,
                MCFW_FORMAT,
                self.board,
                self.role,
                self.flags,
                self.counter,
                self.image_len,
                self.image_sha256,
                self.issued,
                len(vb),
            )
            + vb
        )

    @property
    def channel(self) -> str:
        return "dev" if (self.flags & MCFW_FLAG_DEV) else "stable"

    @classmethod
    def parse(cls, data: bytes) -> tuple["Manifest", int]:
        if len(data) < MCFW_FIXED_LEN:
            raise ValueError("truncated MCFW manifest")
        magic, fmt, board, role, flags, counter, image_len, img_sha, issued, vlen = struct.unpack_from(
            "<4sBBBBII32sIB", data, 0
        )
        if magic != MCFW_MAGIC or fmt != MCFW_FORMAT:
            raise ValueError("not an MCFW v1 manifest")
        if vlen > MCFW_VERSION_MAX or len(data) < MCFW_FIXED_LEN + vlen:
            raise ValueError("invalid MCFW version length")
        version = data[MCFW_FIXED_LEN : MCFW_FIXED_LEN + vlen].decode("utf-8")
        return (
            cls(board, role, flags, counter, image_len, img_sha, issued, version),
            MCFW_FIXED_LEN + vlen,
        )


@dataclass
class Envelope:
    manifest: Manifest
    signatures: list[tuple[bytes, bytes]]

    def signed_message(self) -> bytes:
        return MCFW_SIGNED_PREFIX + self.manifest.to_bytes()

    def add_signature(self, pub: bytes, sig: bytes) -> None:
        for i, (existing_pub, _) in enumerate(self.signatures):
            if existing_pub == pub:
                self.signatures[i] = (pub, sig)
                return
        if len(self.signatures) >= MCFW_MAX_SIGNATURES:
            raise ValueError(f"envelope already has {MCFW_MAX_SIGNATURES} signatures")
        self.signatures.append((pub, sig))

    def valid_signers(self) -> set[bytes]:
        msg = self.signed_message()
        out: set[bytes] = set()
        for pub, sig in self.signatures:
            if ed25519_verify(pub, msg, sig):
                out.add(fingerprint(pub))
        return out

    def to_bytes(self) -> bytes:
        mb = self.manifest.to_bytes()
        parts = [mb, bytes([len(self.signatures)])]
        for pub, sig in self.signatures:
            parts.append(pub)
            parts.append(sig)
        return b"".join(parts)

    @classmethod
    def parse(cls, data: bytes) -> tuple["Envelope", int]:
        manifest, mlen = Manifest.parse(data)
        if len(data) < mlen + 1:
            raise ValueError("truncated MCFW signature count")
        nsigs = data[mlen]
        if nsigs > MCFW_MAX_SIGNATURES:
            raise ValueError(f"too many signatures: {nsigs}")
        end = mlen + 1 + nsigs * MCFW_SIG_ENTRY_SIZE
        if len(data) < end:
            raise ValueError("truncated MCFW signatures")
        sigs: list[tuple[bytes, bytes]] = []
        off = mlen + 1
        for _ in range(nsigs):
            sigs.append((data[off : off + 32], data[off + 32 : off + 96]))
            off += 96
        return cls(manifest, sigs), end


# =============================================================================
# Raw Interleaved bsdiff (wire-compatible with Rust `bsdiff` crate & inflate.c)
# =============================================================================
def _offtout(x: int) -> bytes:
    if x < 0:
        y = (-x) | (1 << 63)
    else:
        y = x
    return struct.pack("<Q", y)


def _offtin(b: bytes, off: int = 0) -> int:
    (y,) = struct.unpack_from("<Q", b, off)
    if y & (1 << 63):
        return -(y & ((1 << 63) - 1))
    return y


def bsdiff_patch(old: bytes, patch: bytes) -> bytes:
    """Apply a raw interleaved bsdiff patch (same format as Rust bsdiff::patch)."""
    old_len = len(old)
    p_len = len(patch)
    oldpos = 0
    pos = 0
    out = bytearray()
    while pos < p_len:
        if pos + 24 > p_len:
            raise ValueError("truncated bsdiff control triple")
        add_len = _offtin(patch, pos)
        copy_len = _offtin(patch, pos + 8)
        seek_len = _offtin(patch, pos + 16)
        pos += 24
        if add_len < 0 or copy_len < 0:
            raise ValueError("negative bsdiff add/copy length")
        if pos + add_len + copy_len > p_len:
            raise ValueError("truncated bsdiff payload")
        if oldpos < 0 or oldpos + add_len > old_len:
            raise ValueError(f"bsdiff add out of old bounds: oldpos={oldpos} add={add_len} old_len={old_len}")
        if add_len:
            diff_slice = patch[pos : pos + add_len]
            old_slice = old[oldpos : oldpos + add_len]
            out.extend(((a + b) & 0xFF) for a, b in zip(diff_slice, old_slice))
            pos += add_len
            oldpos += add_len
        if copy_len:
            out.extend(patch[pos : pos + copy_len])
            pos += copy_len
        oldpos += seek_len
    return bytes(out)


def _match_len_fast(old: bytes, opos: int, new: bytes, npos: int, max_len: int) -> int:
    """Fast common prefix length using doubling binary search on C-speed bytes slices."""
    if max_len <= 0 or old[opos] != new[npos]:
        return 0
    step = 16
    lo = 0
    while lo + step <= max_len and old[opos + lo : opos + lo + step] == new[npos + lo : npos + lo + step]:
        lo += step
        if step < 4096:
            step <<= 1
    hi = min(lo + step, max_len)
    while lo < hi:
        mid = (lo + hi + 1) >> 1
        if old[opos + lo : opos + mid] == new[npos + lo : npos + mid]:
            lo = mid
        else:
            hi = mid - 1
    return lo


def bsdiff_diff(old: bytes, new: bytes) -> bytes:
    """Generate a compact raw interleaved bsdiff patch in pure Python.

    Uses an 8-byte anchor index + Colin Percival's fuzzy forward/backward extension
    (lenf/lenb) so shifted ARM/RV32/Xtensa branch targets emit mostly-zero diff bytes
    that compress tightly under zlib/zopfli.
    """
    oldsize = len(old)
    newsize = len(new)
    if newsize == 0:
        return b""
    if oldsize < 8:
        return _offtout(0) + _offtout(newsize) + _offtout(0) + new

    # Build 8-byte anchor index over `old` (stride 1, cap repeated padding buckets)
    index: dict[bytes, list[int]] = {}
    cap = 32
    mv_old = memoryview(old)
    mv_new = memoryview(new)
    for i in range(0, oldsize - 7):
        k = old[i : i + 8]
        lst = index.get(k)
        if lst is None:
            index[k] = [i]
        elif len(lst) < cap:
            lst.append(i)

    def search_best(npos: int, lastoffset: int) -> tuple[int, int]:
        if npos + 8 > newsize:
            return 0, 0
        cands = index.get(new[npos : npos + 8])
        if not cands:
            return 0, 0
        best_len = 0
        best_pos = 0
        rem_new = newsize - npos
        # Prefer candidate nearest to predicted offset when lengths tie
        want_pos = npos + lastoffset
        best_dist = 1 << 30
        for opos in cands:
            ml = _match_len_fast(old, opos, new, npos, min(rem_new, oldsize - opos))
            dist = abs(opos - want_pos)
            if ml > best_len or (ml == best_len and dist < best_dist):
                best_len = ml
                best_pos = opos
                best_dist = dist
        return best_len, best_pos

    out = bytearray()
    scan = 0
    length = 0
    pos = 0
    lastscan = 0
    lastpos = 0
    lastoffset = 0

    while scan < newsize:
        oldscore = 0
        scan += length
        scsc = scan
        while scan < newsize:
            length, pos = search_best(scan, lastoffset)
            while scsc < scan + length:
                if scsc + lastoffset < oldsize and old[scsc + lastoffset] == new[scsc]:
                    oldscore += 1
                scsc += 1
            if (length == oldscore and length != 0) or length > oldscore + 8:
                break
            if scan + lastoffset < oldsize and old[scan + lastoffset] == new[scan]:
                oldscore -= 1
            scan += 1

        if length != oldscore or scan == newsize:
            # Extend forward from lastscan / lastpos (fuzzy match)
            s = 0
            sf = 0
            lenf = 0
            i = 0
            while lastscan + i < scan and lastpos + i < oldsize:
                if old[lastpos + i] == new[lastscan + i]:
                    s += 1
                i += 1
                if s * 2 - i > sf * 2 - lenf:
                    sf = s
                    lenf = i

            # Extend backward from scan / pos (fuzzy match)
            lenb = 0
            if scan < newsize:
                s = 0
                sb = 0
                i = 1
                while scan >= lastscan + i and pos >= i:
                    if old[pos - i] == new[scan - i]:
                        s += 1
                    if s * 2 - i > sb * 2 - lenb:
                        sb = s
                        lenb = i
                    i += 1

            # Resolve overlap between forward and backward extensions
            if lastscan + lenf > scan - lenb:
                overlap = (lastscan + lenf) - (scan - lenb)
                s = 0
                ss = 0
                lens = 0
                for i in range(overlap):
                    if new[lastscan + lenf - overlap + i] == old[lastpos + lenf - overlap + i]:
                        s += 1
                    if new[scan - lenb + i] == old[pos - lenb + i]:
                        s -= 1
                    if s > ss:
                        ss = s
                        lens = i + 1
                lenf += lens - overlap
                lenb -= lens

            copy_len = (scan - lenb) - (lastscan + lenf)
            seek_len = (pos - lenb) - (lastpos + lenf)

            # Emit control triple + diff bytes + extra bytes
            out.extend(_offtout(lenf))
            out.extend(_offtout(copy_len))
            out.extend(_offtout(seek_len))
            if lenf:
                out.extend(
                    ((new[lastscan + i] - old[lastpos + i]) & 0xFF)
                    for i in range(lenf)
                )
            if copy_len:
                out.extend(mv_new[lastscan + lenf : lastscan + lenf + copy_len])

            lastscan = scan - lenb
            lastpos = pos - lenb
            lastoffset = pos - scan

    return bytes(out)


def compress_zlib(data: bytes, use_zopfli: bool = True) -> bytes:
    if use_zopfli and _HAS_ZOPFLI:
        return _zopfli_zlib.compress(data)
    return zlib.compress(data, level=9)


# =============================================================================
# CLI Helpers & Commands (compatible with meshcore-rs tools/ota-sign)
# =============================================================================
def _fail(msg: str) -> None:
    print(f"ota-sign: {msg}", file=sys.stderr)
    sys.exit(1)


def _seed_from_text(text: str) -> bytes:
    hx = "".join(text.split())
    if len(hx) != 64:
        _fail("a key is 64 hex digits (the 32-byte seed)")
    try:
        return bytes.fromhex(hx)
    except ValueError:
        _fail("a key is 64 hex digits (the 32-byte seed)")
        raise


def _load_seed(key_file: str | None, key_env: str | None) -> bytes:
    if key_file:
        return _seed_from_text(Path(key_file).read_text(encoding="utf-8"))
    if key_env:
        val = os.environ.get(key_env, "")
        if not val.strip():
            _fail(f"environment variable {key_env} is not set")
        return _seed_from_text(val)
    _fail("--key <file> or --key-env <VAR> is required")
    raise AssertionError


def _print_key(seed: bytes) -> None:
    pub = ed25519_pubkey(seed)
    print(f"public key  {pub.hex()}")
    print(f"fingerprint {fingerprint(pub).hex()}")


def _open_mcfw(path: Path) -> tuple[Envelope, bytes]:
    data = path.read_bytes()
    try:
        env, env_len = Envelope.parse(data)
    except ValueError as e:
        _fail(f"{path}: not a .mcfw file ({e})")
        raise
    return env, data[env_len:]


def _base_image(path: Path) -> bytes:
    if path.suffix.lower() == ".mcfw":
        _, img = _open_mcfw(path)
        return img
    return path.read_bytes()


def _parse_fps(items: list[str]) -> list[bytes]:
    out: list[bytes] = []
    for item in items:
        for tok in item.replace(",", " ").split():
            if len(tok) != 64:
                _fail(f"invalid fingerprint (expected 64 hex digits): {tok!r}")
            try:
                out.append(bytes.fromhex(tok))
            except ValueError:
                _fail(f"invalid fingerprint hex: {tok!r}")
    return out


def _show_signers(env: Envelope, roots: list[bytes], owners: list[bytes]) -> bool:
    valid = env.valid_signers()
    for pub, _ in env.signatures:
        fp = fingerprint(pub)
        if fp not in valid:
            state = "INVALID"
        elif fp in roots:
            state = "valid, pinned root"
        elif fp in owners:
            state = "valid, owner"
        else:
            state = "valid"
        print(f"  signed by {fp.hex()}  {state}")
    if not env.signatures:
        print("  not signed")
    owner_ok = (not owners) or any(fp in owners for fp in valid)
    if not owner_ok:
        print("  no signature by an owner key")
    root_ok = (not roots) or any(fp in roots for fp in valid)
    return root_ok and owner_ok


def _show_mcfw(env: Envelope, image: bytes, roots: list[bytes], owners: list[bytes]) -> bool:
    m = env.manifest
    bname = BOARD_ID_TO_NAME.get(m.board, f"board-{m.board}")
    rname = ROLE_ID_TO_NAME.get(m.role, f"role-{m.role}")
    print(
        f"{bname}/{rname} {m.version} #{m.counter} ({m.channel}) issued {m.issued}  "
        f"{m.image_len} bytes  sha256 {m.image_sha256.hex()}"
    )
    image_ok = len(image) == m.image_len and sha256(image) == m.image_sha256
    print(f"  image: {'matches the manifest' if image_ok else 'DOES NOT MATCH the manifest'}")
    return _show_signers(env, roots, owners) and image_ok


def _show_mcfd(data: bytes, base: bytes | None, roots: list[bytes], owners: list[bytes]) -> bool:
    try:
        env, env_len = Envelope.parse(data)
    except ValueError as e:
        _fail(f"not a delta file (.mcfd): {e}")
        raise
    if len(data) < env_len + 36:
        _fail("not a delta file (.mcfd): truncated base header")
    (base_len,) = struct.unpack_from("<I", data, env_len)
    base_sha = data[env_len + 4 : env_len + 36]
    zpatch = data[env_len + 36 :]
    m = env.manifest
    bname = BOARD_ID_TO_NAME.get(m.board, f"board-{m.board}")
    rname = ROLE_ID_TO_NAME.get(m.role, f"role-{m.role}")
    print(
        f"{bname}/{rname} {m.version} #{m.counter} as a delta from {base_len} bytes, "
        f"sha256 {base_sha.hex()}: {len(zpatch)} bytes of patch"
    )
    ok = _show_signers(env, roots, owners)
    if base is not None:
        image_ok = False
        if len(base) == base_len and sha256(base) == base_sha:
            try:
                raw_patch = zlib.decompress(zpatch)
                rebuilt = bsdiff_patch(base, raw_patch)
                image_ok = len(rebuilt) == m.image_len and sha256(rebuilt) == m.image_sha256
            except Exception:
                image_ok = False
        print(f"  applied to the base: {'the signed image' if image_ok else 'NOT the signed image'}")
        ok = ok and image_ok
    return ok


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(prog="ota_sign.py", description="MCFW v1 / .mcfd signer & delta tool")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("keygen", help="Generate a 32-byte Ed25519 seed file")
    p.add_argument("key_file", type=Path)

    p = sub.add_parser("fingerprint", help="Print public key and SHA-256 fingerprint")
    p.add_argument("--key", dest="key_file", default=None)
    p.add_argument("--key-env", dest="key_env", default=None)

    p = sub.add_parser("bundle", help="Wrap raw firmware image into unsigned .mcfw")
    p.add_argument("image", type=Path)
    p.add_argument("--board", required=True)
    p.add_argument("--role", required=True)
    p.add_argument("--counter", type=int, required=True)
    p.add_argument("--version", required=True)
    p.add_argument("--channel", choices=("stable", "dev"), default="stable")
    p.add_argument("--issued", type=int, default=None)
    p.add_argument("-o", "--out", type=Path, required=True)

    p = sub.add_parser("sign", help="Add an Ed25519 signature to a .mcfw file in place")
    p.add_argument("mcfw", type=Path)
    p.add_argument("--key", dest="key_file", default=None)
    p.add_argument("--key-env", dest="key_env", default=None)

    for cname in ("verify", "show"):
        p = sub.add_parser(cname, help="Inspect and verify a .mcfw or .mcfd file")
        p.add_argument("file", type=Path)
        p.add_argument("--root", action="append", default=[])
        p.add_argument("--owner", action="append", default=[])
        p.add_argument("--base", type=Path, default=None)

    p = sub.add_parser("extract", help="Extract raw firmware image from a .mcfw file")
    p.add_argument("mcfw", type=Path)
    p.add_argument("-o", "--out", type=Path, required=True)

    p = sub.add_parser("delta", help="Build a signed .mcfd delta from base to new .mcfw")
    p.add_argument("base", type=Path)
    p.add_argument("new_mcfw", type=Path)
    p.add_argument("-o", "--out", type=Path, required=True)
    p.add_argument("--no-zopfli", action="store_true", help="Force stdlib zlib level 9 instead of zopfli")

    p = sub.add_parser("promote", help="Re-sign a .mcfw image under a new channel/version with same counter")
    p.add_argument("in_mcfw", type=Path)
    p.add_argument("--version", required=True)
    p.add_argument("--channel", choices=("stable", "dev"), default="stable")
    p.add_argument("--issued", type=int, default=None)
    p.add_argument("--key", dest="key_file", default=None)
    p.add_argument("--key-env", dest="key_env", default=None)
    p.add_argument("-o", "--out", type=Path, required=True)

    return ap


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    cmd = args.cmd

    if cmd == "keygen":
        path: Path = args.key_file
        if path.exists():
            _fail(f"{path} exists, not overwriting a key")
        seed = secrets.token_bytes(32)
        path.parent.mkdir(parents=True, exist_ok=True)
        flags = os.O_WRONLY | os.O_CREAT | os.O_EXCL
        fd = os.open(str(path), flags, 0o600)
        try:
            os.write(fd, (seed.hex() + "\n").encode("ascii"))
        finally:
            os.close(fd)
        print(f"key written to {path}: keep it secret, devices pin the fingerprint")
        _print_key(seed)
        return 0

    if cmd == "fingerprint":
        seed = _load_seed(args.key_file, args.key_env)
        _print_key(seed)
        return 0

    if cmd == "bundle":
        board_id = BOARD_NAME_TO_ID.get(args.board)
        if board_id is None:
            _fail(f"--board: expected one of {', '.join(BOARD_NAME_TO_ID)}")
        role_id = ROLE_NAME_TO_ID.get(args.role)
        if role_id is None:
            _fail("--role: repeater or companion")
        if len(args.version.encode("utf-8")) > MCFW_VERSION_MAX:
            _fail(f"--version: at most {MCFW_VERSION_MAX} bytes")
        image = args.image.read_bytes()
        issued = args.issued if args.issued is not None else int(time.time())
        flags = MCFW_FLAG_DEV if args.channel == "dev" else 0
        manifest = Manifest(
            board=board_id,
            role=role_id,
            flags=flags,
            counter=args.counter,
            image_len=len(image),
            image_sha256=sha256(image),
            issued=issued,
            version=args.version,
        )
        env = Envelope(manifest, [])
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_bytes(env.to_bytes() + image)
        _show_mcfw(env, image, [], [])
        return 0

    if cmd == "sign":
        env, image = _open_mcfw(args.mcfw)
        if len(image) != env.manifest.image_len or sha256(image) != env.manifest.image_sha256:
            _fail(f"{args.mcfw}: the image does not match its manifest")
        seed = _load_seed(args.key_file, args.key_env)
        pub = ed25519_pubkey(seed)
        sig = ed25519_sign(seed, env.signed_message())
        env.add_signature(pub, sig)
        args.mcfw.write_bytes(env.to_bytes() + image)
        _show_mcfw(env, image, [], [])
        return 0

    if cmd in ("verify", "show"):
        roots = _parse_fps(args.root)
        owners = _parse_fps(args.owner)
        if args.file.suffix.lower() == ".mcfd":
            base = _base_image(args.base) if args.base is not None else None
            ok = _show_mcfd(args.file.read_bytes(), base, roots, owners)
            return 0 if ok else 1
        env, image = _open_mcfw(args.file)
        ok = _show_mcfw(env, image, roots, owners)
        return 0 if ok else 1

    if cmd == "extract":
        _, image = _open_mcfw(args.mcfw)
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_bytes(image)
        return 0

    if cmd == "delta":
        base = _base_image(args.base)
        env, image = _open_mcfw(args.new_mcfw)
        if len(image) != env.manifest.image_len or sha256(image) != env.manifest.image_sha256:
            _fail(f"{args.new_mcfw}: the image does not match its manifest")
        raw_patch = bsdiff_diff(base, image)
        rebuilt = bsdiff_patch(base, raw_patch)
        if rebuilt != image:
            _fail("internal error: generated patch does not reproduce the target image")
        zpatch = compress_zlib(raw_patch, use_zopfli=not args.no_zopfli)
        delta_blob = env.to_bytes() + struct.pack("<I", len(base)) + sha256(base) + zpatch
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_bytes(delta_blob)
        _show_mcfd(delta_blob, None, [], [])
        return 0

    if cmd == "promote":
        env, image = _open_mcfw(args.in_mcfw)
        if len(image) != env.manifest.image_len or sha256(image) != env.manifest.image_sha256:
            _fail(f"{args.in_mcfw}: the image does not match its manifest")
        if len(args.version.encode("utf-8")) > MCFW_VERSION_MAX:
            _fail(f"--version: at most {MCFW_VERSION_MAX} bytes")
        issued = args.issued if args.issued is not None else int(time.time())
        flags = MCFW_FLAG_DEV if args.channel == "dev" else 0
        new_manifest = Manifest(
            board=env.manifest.board,
            role=env.manifest.role,
            flags=flags,
            counter=env.manifest.counter,
            image_len=env.manifest.image_len,
            image_sha256=env.manifest.image_sha256,
            issued=issued,
            version=args.version,
        )
        new_env = Envelope(new_manifest, [])
        seed = _load_seed(args.key_file, args.key_env)
        pub = ed25519_pubkey(seed)
        sig = ed25519_sign(seed, new_env.signed_message())
        new_env.add_signature(pub, sig)
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_bytes(new_env.to_bytes() + image)
        _show_mcfw(new_env, image, [fingerprint(pub)], [])
        return 0

    return 2


if __name__ == "__main__":
    raise SystemExit(main())
