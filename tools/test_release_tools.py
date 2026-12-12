#!/usr/bin/env python3
"""Unit tests for ommesh_flash.py, release_ops.py, and verify_all.py guards."""
from __future__ import annotations

import argparse
import hashlib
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

import ommesh_flash
import release_ops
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

        with mock.patch.object(ommesh_flash, "_http_json", return_value={"tag_name": "D1", "draft": False}) as m_http:
            res = ommesh_flash._pick_release("org/repo", "stable", "D1")
            self.assertEqual(res["tag_name"], "D1")
            m_http.assert_called_once()
            self.assertIn("/releases/tags/D1", m_http.call_args[0][0])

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
        for slug in ("heltec-v4", "heltec-v3", "heltec-paper", "t3s3", "xiao-c6"):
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
