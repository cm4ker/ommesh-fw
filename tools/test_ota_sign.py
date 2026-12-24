#!/usr/bin/env python3
"""Signing, wire parity, and signed release-promotion tests."""
from __future__ import annotations

import json
import os
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import elf2uf2  # noqa: E402
import esp_factory  # noqa: E402
import ota_sign  # noqa: E402
import package_release  # noqa: E402
import release_ops  # noqa: E402
import toolchain  # noqa: E402


class OtaSignTests(unittest.TestCase):
    def test_ed25519_rfc8032_vector1(self):
        # RFC 8032 Section 7.1 TEST 1 (empty message)
        seed = bytes.fromhex(
            "9d61b19deffd5a60ba844af492ec2cc44449c5697b326919703bac031cae7f60"
        )
        want_pub = bytes.fromhex(
            "d75a980182b10ab7d54bfed3c964073a0ee172f3daa62325af021a68f707511a"
        )
        want_sig = bytes.fromhex(
            "e5564300c360ac729086e2cc806e828a84877f1eb8e5d974d873e06522490155"
            "5fb8821590a33bacc61e39701cf9b46bd25bf5f0595bbe24655141438e7a100b"
        )
        pub = ota_sign.ed25519_pubkey(seed)
        sig = ota_sign.ed25519_sign(seed, b"")
        self.assertEqual(pub, want_pub)
        self.assertEqual(sig, want_sig)
        self.assertTrue(ota_sign.ed25519_verify(pub, b"", sig))
        self.assertFalse(ota_sign.ed25519_verify(pub, b"x", sig))

    def test_ed25519_rfc8032_vector2(self):
        # RFC 8032 Section 7.1 TEST 2 (1-byte message 0x72)
        seed = bytes.fromhex(
            "4ccd089b28ff96da9db6c346ec114e0f5b8a319f35aba624da8cf6ed4fb8a6fb"
        )
        want_pub = bytes.fromhex(
            "3d4017c3e843895a92b70aa74d1b7ebc9c982ccf2ec4968cc0cd55f12af4660c"
        )
        want_sig = bytes.fromhex(
            "92a009a9f0d4cab8720e820b5f642540a2b27b5416503f8fb3762223ebdb69da"
            "085ac1e43e15996e458f3613d0f11d8c387b2eaeb4302aeeb00d291612bb0c00"
        )
        self.assertEqual(ota_sign.ed25519_pubkey(seed), want_pub)
        self.assertEqual(ota_sign.ed25519_sign(seed, b"\x72"), want_sig)
        self.assertTrue(ota_sign.ed25519_verify(want_pub, b"\x72", want_sig))

    def test_bsdiff_roundtrip_and_shifted_code(self):
        old = bytes((i * 37 + 13) & 0xFF for i in range(4096))
        # Simulate shifted code + modified middle bytes + length change
        new = old[:900] + b"\xAA\xBB\xCC\xDD" * 17 + old[900:2500] + b"\x11\x22" + old[2510:]
        patch = ota_sign.bsdiff_diff(old, new)
        self.assertEqual(ota_sign.bsdiff_patch(old, patch), new)
        self.assertLess(len(ota_sign.compress_zlib(patch, use_zopfli=False)), 500)

    def test_cli_bundle_sign_delta_promote_verify(self):
        cli = [sys.executable, str(ROOT / "tools" / "ota_sign.py")]
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            root_key = d / "root.key"
            owner_key = d / "owner.key"
            other_key = d / "other.key"
            subprocess.run([*cli, "keygen", str(root_key)], check=True, capture_output=True)
            subprocess.run([*cli, "keygen", str(owner_key)], check=True, capture_output=True)
            subprocess.run([*cli, "keygen", str(other_key)], check=True, capture_output=True)

            def get_fp(k: Path) -> str:
                out = subprocess.check_output([*cli, "fingerprint", "--key", str(k)], text=True)
                return [ln.split()[-1] for ln in out.splitlines() if "fingerprint" in ln][0]

            root_fp = get_fp(root_key)
            owner_fp = get_fp(owner_key)
            other_fp = get_fp(other_key)

            img1 = d / "a.bin"
            img2 = d / "b.bin"
            b1 = bytes((i * 17) & 0xFF for i in range(8192))
            b2 = b1[:2048] + b"\xDE\xAD\xBE\xEF" * 8 + b1[2048:]
            img1.write_bytes(b1)
            img2.write_bytes(b2)

            m1 = d / "r1.mcfw"
            m2 = d / "r2.mcfw"
            m2s = d / "r2-stable.mcfw"
            mcfd = d / "r1-to-r2.mcfd"
            ext = d / "extracted.bin"

            subprocess.run(
                [*cli, "bundle", str(img1), "--board", "heltec-t096", "--role", "companion",
                 "--counter", "10", "--version", "1", "--channel", "stable", "-o", str(m1)],
                check=True, capture_output=True,
            )
            subprocess.run([*cli, "sign", str(m1), "--key", str(root_key)], check=True, capture_output=True)
            subprocess.run([*cli, "verify", str(m1), "--root", root_fp], check=True, capture_output=True)

            # Wrong root must fail
            bad = subprocess.run([*cli, "verify", str(m1), "--root", other_fp], capture_output=True)
            self.assertNotEqual(bad.returncode, 0)

            # Dev release + owner co-sign via env var
            subprocess.run(
                [*cli, "bundle", str(img2), "--board", "heltec-t096", "--role", "companion",
                 "--counter", "11", "--version", "2-dev.1", "--channel", "dev", "-o", str(m2)],
                check=True, capture_output=True,
            )
            env = {**os.environ, "TEST_ROOT_KEY": root_key.read_text().strip()}
            subprocess.run([*cli, "sign", str(m2), "--key-env", "TEST_ROOT_KEY"], env=env, check=True, capture_output=True)
            subprocess.run([*cli, "sign", str(m2), "--key", str(owner_key)], check=True, capture_output=True)
            subprocess.run([*cli, "verify", str(m2), "--root", root_fp, "--owner", owner_fp], check=True, capture_output=True)

            # Delta + verify --base
            subprocess.run([*cli, "delta", str(m1), str(m2), "-o", str(mcfd)], check=True, capture_output=True)
            subprocess.run(
                [*cli, "verify", str(mcfd), "--root", root_fp, "--owner", owner_fp, "--base", str(m1)],
                check=True, capture_output=True,
            )
            # Wrong base must fail
            bad_base = subprocess.run(
                [*cli, "verify", str(mcfd), "--root", root_fp, "--base", str(m2)],
                capture_output=True,
            )
            self.assertNotEqual(bad_base.returncode, 0)

            # Promote dev -> stable preserves image & counter, changes channel & version
            subprocess.run(
                [*cli, "promote", str(m2), "--version", "2", "--channel", "stable",
                 "--key", str(root_key), "-o", str(m2s)],
                check=True, capture_output=True,
            )
            subprocess.run([*cli, "verify", str(m2s), "--root", root_fp], check=True, capture_output=True)
            subprocess.run([*cli, "extract", str(m2s), "-o", str(ext)], check=True, capture_output=True)
            self.assertEqual(ext.read_bytes(), b2)
            p_env, _ = ota_sign.Envelope.parse(m2s.read_bytes())
            self.assertEqual(p_env.manifest.channel, "stable")
            self.assertEqual(p_env.manifest.version, "2")
            self.assertEqual(p_env.manifest.counter, 11)

    def test_promote_requires_factory_images_for_every_target(self):
        # A partial dev manifest can omit the same file that disappeared from the
        # release. The board registry, not the input manifest, defines the minimum.
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            dev, out = d / "dev", d / "stable"
            dev.mkdir()
            (dev / "manifest.json").write_text('{"channel":"dev"}', encoding="utf-8")
            key = d / "test.key"
            key.write_text(os.urandom(32).hex(), encoding="ascii")
            sign = [sys.executable, str(ROOT / "tools" / "ota_sign.py")]
            expected = {}
            for board, cfg in toolchain.BOARDS.items():
                ota = package_release.OTA_SIGN_BOARDS[board]
                for role in cfg["roles"]:
                    stem = f"{ota}-{role}"
                    app = dev / f"{stem}.bin"
                    if cfg["pkg"] == "uf2":
                        trailer = struct.pack("<8sIIII", elf2uf2.TRAILER_MAGIC, 0, 0x26000, 0x52840, 0)
                        app.write_bytes(stem.encode("ascii").ljust(64, b"\0") + trailer.ljust(64, b"\0"))
                    else:
                        app.write_bytes(bytes([esp_factory.ESP_IMAGE_MAGIC]) + stem.encode("ascii"))
                    name = f"{stem}.uf2" if cfg["pkg"] == "uf2" else f"{stem}-merged.bin"
                    # Promotion compares these files with the signed image, so they must be real
                    if cfg["pkg"] == "uf2":
                        (dev / name).write_bytes(release_ops._expected_uf2(app.read_bytes()))
                    else:
                        esp_factory.merge_esp_factory(ota, app, dev / name)
                    expected[(ota, role)] = {app.name, name}
                    bundle = dev / f"{stem}.mcfw"
                    subprocess.run([*sign, "bundle", str(app), "--board", ota, "--role", role,
                                    "--counter", "1", "--version", "D1", "--channel", "dev",
                                    "-o", str(bundle)], check=True, capture_output=True)
                    subprocess.run([*sign, "sign", str(bundle), "--key", str(key)], check=True, capture_output=True)

            promote = [sys.executable, str(ROOT / "tools" / "release_ops.py"), "promote",
                       "--tag", "D1", "--local-dev-dir", str(dev), "--root-key", str(key),
                       "--allow-any-root", "--out", str(out)]
            for name in ("heltec-t096-companion.uf2", "xiao-c6-repeater-merged.bin", "promicro-companion.bin"):
                with self.subTest(missing=name):
                    p = dev / name
                    saved = p.read_bytes()
                    p.unlink()
                    try:
                        result = subprocess.run(promote, capture_output=True, text=True)
                        self.assertNotEqual(result.returncode, 0)
                        self.assertIn(name, result.stderr)
                        self.assertFalse((out / "manifest.json").exists())
                    finally:
                        p.write_bytes(saved)

            subprocess.run(promote, check=True, capture_output=True)
            stable = json.loads((out / "manifest.json").read_text(encoding="utf-8"))
            actual = {(t["board"], t["role"]): {r["file"] for k, r in t["files"].items() if k != "mcfw"}
                      for t in stable["targets"]}
            self.assertEqual(stable["channel"], "stable")
            self.assertEqual(actual, expected)


if __name__ == "__main__":
    unittest.main()
