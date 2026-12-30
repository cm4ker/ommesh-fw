#!/usr/bin/env python3
"""Unit tests for ommesh_flash.py, release_ops.py, and verify_all.py guards."""
from __future__ import annotations

import argparse
import hashlib
import io
import struct
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

TOOLS_DIR = Path(__file__).resolve().parent
ROOT_DIR = TOOLS_DIR.parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import elf2uf2
import esp_factory
import ommesh_flash
import release_ops
import toolchain
import verify_all


def _make_otadata_sector(seq: int, state: int) -> bytes:
    crc = ommesh_flash._esp_ota_crc32(seq)
    hdr = struct.pack("<I20sII", seq, b"\xFF" * 20, state, crc)
    return hdr + b"\xFF" * (4096 - len(hdr))


class TestOmmeshFlashP0(unittest.TestCase):
    def test_erase_plus_app_mode_rejected_before_network_or_esptool(self):
        args = argparse.Namespace(
            repo="cm4ker/ommesh-fw",
            board="heltec-v4",
            role="companion",
            channel="stable",
            tag=None,
            port="COM1",
            drive=None,
            mode="app",
            erase=True,
            baud=921600,
            download_only=None,
            force=False,
        )
        with mock.patch.object(ommesh_flash, "_pick_release") as m_rel, \
             mock.patch.object(ommesh_flash.subprocess, "run") as m_run:
            with self.assertRaises(SystemExit):
                ommesh_flash.cmd_install(args)
            m_rel.assert_not_called()
            m_run.assert_not_called()

    def test_pick_release_dev_filters_prerelease_and_tag_direct(self):
        rels = [
            {"tag_name": "S10", "prerelease": False, "draft": False},
            {"tag_name": "D11", "prerelease": True, "draft": False},
        ]
        with mock.patch.object(ommesh_flash, "_fetch_releases", return_value=rels):
            self.assertEqual(ommesh_flash._pick_release("org/repo", "dev", None)["tag_name"], "D11")
            self.assertEqual(ommesh_flash._pick_release("org/repo", "stable", None)["tag_name"], "S10")
            self.assertEqual(ommesh_flash._pick_release("org/repo", "auto", None)["tag_name"], "S10")

        with mock.patch.object(ommesh_flash, "_http_json", return_value={"tag_name": "D1", "draft": False}) as m_http:
            res = ommesh_flash._pick_release("org/repo", "stable", "D1")
            self.assertEqual(res["tag_name"], "D1")
            m_http.assert_called_once()
            self.assertIn("/releases/tags/D1", m_http.call_args[0][0])

    def test_pick_release_auto_falls_back_to_dev_when_no_stable(self):
        dev_only = [
            {"tag_name": "D22", "prerelease": True, "draft": False},
            {"tag_name": "D21", "prerelease": True, "draft": False},
        ]
        with mock.patch.object(ommesh_flash, "_fetch_releases", return_value=dev_only):
            stderr_buf = io.StringIO()
            with mock.patch.object(ommesh_flash.sys, "stderr", stderr_buf):
                picked = ommesh_flash._pick_release("org/repo", "auto", None)
            self.assertEqual(picked["tag_name"], "D22")
            self.assertIn("falling back to dev prerelease D22", stderr_buf.getvalue())

            with self.assertRaises(RuntimeError) as ctx:
                ommesh_flash._pick_release("org/repo", "stable", None)
            self.assertIn("No stable release found", str(ctx.exception))

    def test_uf2_two_ambiguous_drives_refused(self):
        with tempfile.TemporaryDirectory() as td:
            d1 = Path(td) / "vol1"
            d2 = Path(td) / "vol2"
            d1.mkdir()
            d2.mkdir()
            (d1 / "INFO_UF2.TXT").write_text("Model: Generic nRF52840\nBoard-ID: nRF52840-generic\n", encoding="utf-8")
            (d2 / "INFO_UF2.TXT").write_text("Model: Generic nRF52840\nBoard-ID: nRF52840-generic\n", encoding="utf-8")
            with mock.patch.object(ommesh_flash, "_find_uf2_drives", return_value=[d1, d2]):
                with self.assertRaises(RuntimeError) as ctx:
                    ommesh_flash._select_uf2_drive("heltec-t096", None, None)
                self.assertIn("Multiple UF2 drives", str(ctx.exception))

    def test_uf2_port_ignores_preexisting_mounted_volume(self):
        with tempfile.TemporaryDirectory() as td:
            old_vol = Path(td) / "existing_techo"
            new_vol = Path(td) / "new_t096"
            old_vol.mkdir()
            new_vol.mkdir()
            (old_vol / "INFO_UF2.TXT").write_text("Model: LilyGO T-Echo nRF52840\n", encoding="utf-8")
            (new_vol / "INFO_UF2.TXT").write_text("Model: Heltec HT-N5262 T096 nRF52840\n", encoding="utf-8")

            # Case 1: 1200-baud touch produces a new volume -> picks ONLY the new volume
            seq = [[old_vol], [old_vol, new_vol]]
            with mock.patch.object(ommesh_flash, "_find_uf2_drives", side_effect=seq), \
                 mock.patch.object(ommesh_flash, "_touch_1200_baud") as m_touch:
                picked = ommesh_flash._select_uf2_drive("heltec-t096", None, "COM9", timeout_s=2.0)
                self.assertEqual(picked, new_vol)
                m_touch.assert_called_once_with("COM9")

            # Case 2: no new volume appears -> MUST fail rather than flashing pre-existing volume
            with mock.patch.object(ommesh_flash, "_find_uf2_drives", return_value=[old_vol]), \
                 mock.patch.object(ommesh_flash, "_touch_1200_baud"), \
                 mock.patch.object(ommesh_flash.time, "sleep"):
                with self.assertRaises(RuntimeError) as ctx:
                    ommesh_flash._select_uf2_drive("heltec-t096", None, "COM9", timeout_s=0.01)
                self.assertIn("No new UF2 bootloader drive", str(ctx.exception))

    def test_uf2_heltec_bootloader_without_nrf_text(self):
        # The T114/T096 bootloaders report the module family (HT-n5262 / HT-n5262G) without CPU/display.
        for mod in ("HT-n5262", "HT-n5262G"):
            with tempfile.TemporaryDirectory() as td:
                drive = Path(td)
                info = f"UF2 Bootloader 0.9.2\r\nModel: {mod}\r\nBoard-ID: {mod}\r\n"
                (drive / "INFO_UF2.TXT").write_text(info, encoding="utf-8")
                for board in ("heltec-t114", "heltec-t096", "heltec-mesh-pocket"):
                    self.assertEqual(ommesh_flash._select_uf2_drive(board, str(drive), None), drive)
                    self.assertFalse(ommesh_flash._check_uf2_drive_board(drive, board)[0])
                    with mock.patch.object(ommesh_flash, "_find_uf2_drives", side_effect=[[], [drive]]), \
                         mock.patch.object(ommesh_flash, "_touch_1200_baud"):
                        self.assertEqual(ommesh_flash._select_uf2_drive(board, None, "COM9"), drive)
                    with mock.patch.object(ommesh_flash, "_find_uf2_drives", return_value=[drive]):
                        with self.assertRaisesRegex(RuntimeError, "--drive"):
                            ommesh_flash._select_uf2_drive(board, None, None)
                for board in ("t-echo", "promicro"):
                    with self.assertRaises(RuntimeError):
                        ommesh_flash._select_uf2_drive(board, str(drive), None)

    def test_uf2_shared_heltec_tokens_do_not_override_model_or_mcu(self):
        with tempfile.TemporaryDirectory() as td:
            drive = Path(td)
            info = drive / "INFO_UF2.TXT"
            for wanted, other in (
                ("heltec-t114", "T096"),
                ("heltec-t096", "T114"),
                ("heltec-mesh-pocket", "T114"),
                ("heltec-t114", "Mesh Pocket"),
            ):
                info.write_text(f"Model: Heltec HT-N5262 {other} nRF52840\n", encoding="utf-8")
                with self.assertRaises(RuntimeError):
                    ommesh_flash._select_uf2_drive(wanted, str(drive), None)
            for text in ("Model: HT-n5262\nBoard-ID: RP2040", "Model: HT-n5262-test", "Notes: HT-n5262"):
                info.write_text(text, encoding="utf-8")
                with self.assertRaises(RuntimeError):
                    ommesh_flash._select_uf2_drive("heltec-t114", str(drive), None)

    def test_uf2_heltec_family_is_not_a_unique_model_match(self):
        with tempfile.TemporaryDirectory() as td:
            generic, other = Path(td) / "generic", Path(td) / "other"
            generic.mkdir()
            other.mkdir()
            (generic / "INFO_UF2.TXT").write_text("Model: HT-n5262\nBoard-ID: HT-n5262\n", encoding="utf-8")
            info = other / "INFO_UF2.TXT"
            info.write_text("Model: Heltec T096 nRF52840\n", encoding="utf-8")
            with mock.patch.object(ommesh_flash, "_find_uf2_drives", return_value=[generic, other]):
                with self.assertRaisesRegex(RuntimeError, "Multiple UF2 drives"):
                    ommesh_flash._select_uf2_drive("heltec-t114", None, None)
                self.assertEqual(ommesh_flash._select_uf2_drive("heltec-t096", None, None), other)

    def test_uf2_rejects_wrong_board_or_foreign_mcu(self):
        with tempfile.TemporaryDirectory() as td:
            techo = Path(td) / "techo"
            rp2040 = Path(td) / "rp2040"
            techo.mkdir()
            rp2040.mkdir()
            (techo / "INFO_UF2.TXT").write_text("Model: LilyGO T-Echo nRF52840\n", encoding="utf-8")
            (rp2040 / "INFO_UF2.TXT").write_text("Model: Raspberry Pi RP2040\n", encoding="utf-8")
            with self.assertRaises(RuntimeError):
                ommesh_flash._select_uf2_drive("heltec-t096", str(techo), None)
            with self.assertRaises(RuntimeError):
                ommesh_flash._select_uf2_drive("promicro", str(rp2040), None)
            # Explicit --force overrides
            self.assertEqual(ommesh_flash._select_uf2_drive("heltec-t096", str(techo), None, force=True), techo)

    def test_esp_partition_table_and_active_slot_selection(self):
        factory_dir = ROOT_DIR / "tools" / "esp-factory"
        for slug in ("heltec-v4", "heltec-v4-r8", "heltec-v3", "heltec-paper", "t3s3", "m5stack-e22", "xiao-c6"):
            raw = (factory_dir / f"{slug}.bin").read_bytes()
            parts = ommesh_flash._parse_esp_partitions(raw[0x8000:0x9000])
            self.assertIn("__ota_0__", parts)
            self.assertIn("__ota_1__", parts)
            self.assertIn("__otadata__", parts)

            # Erased otadata -> ota_0 @ 0x10000
            slot, off, _sz = ommesh_flash._select_esp_active_slot(parts, b"\xFF" * 0x2000)
            self.assertEqual((slot, off), ("ota_0", 0x10000))

            # seq=1 valid (ota_0), seq=2 valid (ota_1) -> must choose ota_1!
            od = _make_otadata_sector(1, ommesh_flash.ESP_OTA_STATE_VALID) + \
                 _make_otadata_sector(2, ommesh_flash.ESP_OTA_STATE_VALID)
            slot, off, _sz = ommesh_flash._select_esp_active_slot(parts, od)
            self.assertEqual(slot, "ota_1")
            self.assertEqual(off, parts["__ota_1__"]["offset"])

            # Corrupt otadata -> must raise
            with self.assertRaises(RuntimeError):
                ommesh_flash._select_esp_active_slot(parts, b"\x00" * 0x2000)

        # Corrupt partition table -> must raise
        with self.assertRaises(RuntimeError):
            ommesh_flash._parse_esp_partitions(b"\xFF" * 0x1000)


class TestReleaseOpsAndVerifyAll(unittest.TestCase):
    def test_check_counter_fails_on_api_error_instead_of_resetting(self):
        args = argparse.Namespace(repo="cm4ker/ommesh-fw", counter="", min_default=1, run_number=1, github_output="")
        with mock.patch.object(release_ops, "_gh_json", side_effect=RuntimeError("API 503")):
            with self.assertRaises(RuntimeError):
                release_ops.cmd_check_counter(args)

    def test_verify_all_board_filter_aliases_and_rejects_unknown(self):
        self.assertEqual(verify_all._resolve_board_filter({"heltec-t096", "promicro"}), {"t096", "promicro"})
        self.assertEqual(verify_all._resolve_board_filter({"heltec-t114", "heltec-mesh-pocket"}), {"t114", "mesh-pocket"})
        with self.assertRaises(SystemExit) as ctx:
            verify_all._resolve_board_filter({"promicro", "nonexistent-board"})
        self.assertEqual(ctx.exception.code, 2)

    def _dev_release(self, d: Path):
        """A tiny dev release: one nRF52840 and one ESP32 image with their factory files."""
        app = bytes(range(256)) * 8
        trailer = (elf2uf2.TRAILER_MAGIC + struct.pack("<III", len(app), 0x26000, elf2uf2.NRF52840_CHIP)
                   + bytes(12) + hashlib.sha256(app).digest())
        nrf, esp = app + trailer, b"\xE9" + bytes(4095)
        (d / "promicro-companion.bin").write_bytes(nrf)
        (d / "promicro-companion.uf2").write_bytes(elf2uf2.to_uf2([(0x26000, nrf)], elf2uf2.NRF52840_FAMILY))
        elf2uf2.dfu_zip(d / "promicro-companion.zip", nrf)
        (d / "promicro-installer.bin").write_bytes(b"INST")
        (d / "xiao-c6-repeater.bin").write_bytes(esp)
        esp_factory.merge_esp_factory("xiao-c6", d / "xiao-c6-repeater.bin", d / "xiao-c6-repeater-merged.bin")
        return {("promicro", "companion"): nrf, ("xiao-c6", "repeater"): esp}

    def _verify(self, d: Path, images):
        inst = d.parent / "built-installer.bin"
        inst.write_bytes(b"INST")
        return release_ops._verify_factory_files(d, images, {"promicro"}, lambda b, quiet: inst)

    def test_promote_accepts_factory_files_that_match_signed_images(self):
        with tempfile.TemporaryDirectory() as td:
            d = Path(td) / "dev"
            d.mkdir()
            images = self._dev_release(d)
            self.assertEqual(len(self._verify(d, images)), 6)

    def test_promote_refuses_replaced_factory_files(self):
        for name in ("promicro-companion.uf2", "promicro-companion.bin", "promicro-installer.bin",
                     "xiao-c6-repeater.bin", "xiao-c6-repeater-merged.bin"):
            with self.subTest(name=name), tempfile.TemporaryDirectory() as td:
                d = Path(td) / "dev"
                d.mkdir()
                images = self._dev_release(d)
                data = bytearray((d / name).read_bytes())
                data[len(data) // 2] ^= 1
                (d / name).write_bytes(bytes(data))
                with self.assertRaises(RuntimeError) as ctx:
                    self._verify(d, images)
                self.assertIn(name, str(ctx.exception))

    def test_promote_refuses_replaced_dfu_zip_and_unknown_files(self):
        with tempfile.TemporaryDirectory() as td:
            d = Path(td) / "dev"
            d.mkdir()
            images = self._dev_release(d)
            elf2uf2.dfu_zip(d / "promicro-companion.zip", b"evil" * 64)
            with self.assertRaises(RuntimeError):
                self._verify(d, images)
        with tempfile.TemporaryDirectory() as td:
            d = Path(td) / "dev"
            d.mkdir()
            images = self._dev_release(d)
            (d / "t-echo-companion.uf2").write_bytes(b"no signed image for me")
            with self.assertRaises(RuntimeError):
                self._verify(d, images)

    def test_build_refuses_image_that_overlaps_staging(self):
        toolchain.check_nrf_staging_room("t114", "companion", 0x31000)
        with self.assertRaises(RuntimeError):
            toolchain.check_nrf_staging_room("t114", "companion", 0x31001)
        toolchain.check_nrf_staging_room("t114", "repeater", 0x3A000)
        toolchain.check_nrf_staging_room("t-echo", "companion", 0x90000)  # staged in QSPI

    def test_nrf_delta_staging_budget_catches_d363_t096_overflow(self):
        self.assertEqual(toolchain.nrf_stage_cap("t096", "companion"), 0x33000)
        self.assertIsNone(toolchain.nrf_stage_cap("t-echo", "companion"))
        self.assertIsNone(toolchain.nrf_stage_cap("heltec-v4", "repeater"))
        # D363 T096 regression: 184,340 B image + 19.0 KiB delta overflows legacy 196 KiB staging
        fits, need, cap = toolchain.check_nrf_delta_fits(
            "t096", "companion", 184340, 19456, stage_cap=toolchain.NRF_T096_LEGACY_STAGE_CAP
        )
        self.assertFalse(fits)
        self.assertEqual(need, 204 * 1024)
        self.assertEqual(cap, 196 * 1024)
        # Compact T096 build (<= 172 KiB) fits 24 KiB delta even on legacy D362 196 KiB staging
        fits_ok, need_ok, cap_ok = toolchain.check_nrf_delta_fits(
            "t096", "companion", 175980, 22400, stage_cap=toolchain.NRF_T096_LEGACY_STAGE_CAP
        )
        self.assertTrue(fits_ok)
        self.assertEqual(need_ok, 196 * 1024)
        self.assertEqual(cap_ok, 196 * 1024)
        # Raised 204 KiB staging fits 32 KiB delta alongside 172 KiB image
        fits_new, need_new, cap_new = toolchain.check_nrf_delta_fits("t096", "companion", 175980, 31000)
        self.assertTrue(fits_new)
        self.assertEqual(need_new, 204 * 1024)
        self.assertEqual(cap_new, 204 * 1024)

    def test_esp_factory_prefix_must_match_its_pinned_hash(self):
        for board in ("heltec-v4", "heltec-v4-r8", "heltec-v3", "heltec-paper", "t3s3", "m5stack-e22", "xiao-c6"):
            esp_factory.load_factory_prefix(board)
        with tempfile.TemporaryDirectory() as td:
            bad = bytearray((esp_factory.FACTORY_DIR / "xiao-c6.bin").read_bytes())
            bad[0x100] ^= 1
            (Path(td) / "xiao-c6.bin").write_bytes(bytes(bad))
            with mock.patch.object(esp_factory, "FACTORY_DIR", Path(td)):
                with self.assertRaises(ValueError):
                    esp_factory.load_factory_prefix("xiao-c6")

    def test_flash_tool_checks_the_signed_image(self):
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            images = self._dev_release(d)
            for fname, key in (("promicro-companion.uf2", ("promicro", "companion")),
                               ("xiao-c6-repeater.bin", ("xiao-c6", "repeater")),
                               ("xiao-c6-repeater-merged.bin", ("xiao-c6", "repeater"))):
                ommesh_flash._check_against_signed(d / fname, key[0], key[1], images[key])
                data = bytearray((d / fname).read_bytes())
                data[-600] ^= 1
                (d / fname).write_bytes(bytes(data))
                with self.assertRaises(RuntimeError):
                    ommesh_flash._check_against_signed(d / fname, key[0], key[1], images[key])

    def test_verify_all_count_qemu_pass_checks_excludes_summaries(self):
        sample = "\n".join([
            "=== Suite Start ===",
            "[PASS] case_a",
            "[PASS] case_b",
            "case_c PASS",
            "[PASS] QEMU arm-ble (3 checks PASS, 1.0s, rc=0)",
            "[PASS] ALL 1 LIVE QEMU SUITES PASSED (3 individual checks)",
            "SUMMARY: 3 PASS",
        ])
        self.assertEqual(verify_all._count_qemu_pass_checks(sample), 3)


if __name__ == "__main__":
    unittest.main()
