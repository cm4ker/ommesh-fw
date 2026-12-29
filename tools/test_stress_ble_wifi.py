"""Coexistence probe regression tests. No board, network or BLE adapter needed."""

import argparse
import asyncio
import io
import json
import subprocess
import threading
import unittest
from contextlib import redirect_stderr, redirect_stdout
from dataclasses import replace
from unittest.mock import AsyncMock, Mock, call, patch

from stress_ble_wifi import BoardSnap, LoadStats, SerialProbe, ble_load_task, check_links, main, ping_worker


class StressProbeTests(unittest.TestCase):
    def setUp(self):
        self.args = argparse.Namespace(no_tcp=False, no_ping=False, ble="")
        self.stats = LoadStats(tcp_ok=5, ping_ok=1)
        self.start = BoardSnap(ts=0, uptime_s=12, ble_conn=1, epoch=1,
                               wifi_st=6, wifi_ip="192.0.2.1", tx_full=2, ble_wedges=1)

    @patch("stress_ble_wifi.sys.platform", "win32")
    @patch("stress_ble_wifi.subprocess.run")
    def test_windows_ping_raw_bytes(self, run):
        run.side_effect = [
            Mock(returncode=0, stdout=b"\x8e\xe2\xa2\xa5\xe2 32 \xac\xe1 TTL=64\r\n"),
            Mock(returncode=0, stdout=b"Destination host unreachable.\r\n"),
            Mock(returncode=0, stdout=b"TTL expired in transit.\r\n"),
            Mock(returncode=1, stdout=b"TTL=255\r\n"),
            subprocess.TimeoutExpired("ping", 3),
            Mock(returncode=0, stdout=b"64 bytes from test: ttl=63 time=1 ms\n"),
        ]
        stop, stats = Mock(), LoadStats()
        stop.is_set.side_effect = [False] * 6 + [True]
        ping_worker("192.0.2.1", stop, stats)
        self.assertEqual((stats.ping_sent, stats.ping_ok), (6, 2))
        run.assert_called_with(["ping", "-n", "1", "-w", "1000", "192.0.2.1"],
                               capture_output=True, timeout=3)

    def test_serial_snapshot(self):
        probe = Mock(spec=SerialProbe)
        probe.dollar.side_effect = [
            "[REC] 2EE0 1 0 0 0 0 1388 0 12 23", "[LLCP] 0 2 0",
            "[COEX] 000004A6 00000019 0000000C 0000000F 00000001 00000001 00000000",
        ]
        probe.cli.side_effect = ["BLE 8 00010100 00010002 0",
                                 "WIFI MAC=00 st=6 ip=192.0.2.1 rx=57 ch=4"]
        snap = SerialProbe.snapshot(probe)
        self.assertEqual(snap.raw_err, "")
        self.assertEqual(snap.uptime_s, 12)
        self.assertEqual((snap.interval_ms, snap.tx_depth, snap.tx_queued, snap.tx_full,
                          snap.tx_aborts, snap.ble_wedges), (25, 12, 15, 1, 1, 0))
        self.assertEqual((snap.ble_conn, snap.ble_enc, snap.wifi_rx), (1, 1, 57))
        self.assertEqual(snap.timer_grants, -1)

    def test_timer_telemetry_and_rejection(self):
        probe = Mock(spec=SerialProbe)
        probe.dollar.side_effect = [
            "[REC] 2EE0 1 0 0 0 0 1388 0 12 23", "[LLCP] 0 2 0",
            "[COEX] 2EE0 19 C F 2 1 1 1A 0D 09 0",
        ]
        probe.cli.side_effect = ["BLE 8 00010100 00010002 0",
                                 "WIFI MAC=00 st=6 ip=192.0.2.1 rx=57 ch=4"]
        snap = SerialProbe.snapshot(probe)
        self.assertEqual((snap.timer_grants, snap.priority_grants, snap.beacon_grants,
                          snap.timer_fault), (26, 13, 9, 0))
        good = replace(snap, timer_grants=45, uptime_s=22)
        self.assertFalse(check_links([snap, good], self.stats, self.args))
        for field, value in (("timer_grants", 26), ("timer_grants", -1),
                             ("beacon_grants", 14), ("timer_fault", 1)):
            with self.subTest(field=field):
                self.assertTrue(check_links([snap, replace(good, **{field: value})],
                                            self.stats, self.args))

    def test_serial_formats(self):
        probe = SerialProbe.__new__(SerialProbe)
        probe.lock = threading.Lock()
        probe.ser = Mock(in_waiting=80)
        reply = b"BLE 8 00010100 00010002 0"
        probe.role = "repeater"
        probe.ser.read.return_value = b"noise\r\n  -> " + reply + b"\r\n"
        self.assertEqual(probe.cli("ble diag"), reply.decode())
        probe.ser.write.assert_called_with(b"ble diag\n")
        probe.role = "companion"
        probe.ser.read.return_value = b">" + bytes([len(reply) + 1, 0, 0x1D]) + reply
        self.assertEqual(probe.cli("ble diag"), reply.decode())
        probe.ser.write.assert_called_with(b"<\x09\x00\x42ble diag")

    def test_ble_push_before_reply(self):
        stop = threading.Event()
        bleak = Mock()
        dev = Mock()
        dev.name = "Heltec"
        bleak.BleakScanner.discover = AsyncMock(return_value=[dev])
        client = AsyncMock()
        bleak.BleakClient.return_value = AsyncMock()
        bleak.BleakClient.return_value.__aenter__.return_value = client

        async def send(uuid, payload, response):
            notify = client.start_notify.call_args.args[1]
            notify(None, b"\x80")
            notify(None, b"\x70\x00")
            stop.set()

        client.write_gatt_char.side_effect = send
        with patch.dict("sys.modules", {"bleak": bleak}):
            asyncio.run(ble_load_task("Heltec", stop, self.stats, "repeater"))
        self.assertEqual(client.write_gatt_char.call_args.args[1], b"\x70\x00")
        self.assertEqual((self.stats.ble_ok, self.stats.ble_err), (1, 0))

    def test_detects_transient_failures_even_after_recovery(self):
        for field, value in (("wifi_st", 1), ("wifi_ip", "0.0.0.0"), ("ble_conn", 0),
                             ("ble_wedges", 2), ("tx_full", 3), ("epoch", -1)):
            with self.subTest(field=field):
                samples = [self.start, replace(self.start, **{field: value}), self.start]
                self.assertTrue(check_links(samples, self.stats, self.args))

    def test_requires_requested_traffic(self):
        samples = [self.start, replace(self.start, tx_aborts=3)]
        self.assertFalse(check_links(samples, self.stats, self.args))
        self.args.ble = "Heltec"
        self.assertEqual(check_links(samples, LoadStats(), self.args),
                         ["no TCP replies", "no ICMP replies", "no BLE replies"])
        self.stats.ble_ok = 10
        for field in ("tcp_conn_err", "tcp_err", "ble_err"):
            self.assertTrue(check_links(samples, replace(self.stats, **{field: 1}), self.args))
        self.args.no_ping = self.args.no_tcp = True
        self.assertFalse(check_links(samples, LoadStats(ble_ok=1), self.args))

    def test_older_firmware_without_coex_counters(self):
        old = replace(self.start, tx_full=-1, ble_wedges=-1)
        self.assertFalse(check_links([old, old], self.stats, self.args))

    def test_single_radio_usb_commands(self):
        probe = Mock(spec=SerialProbe)
        messages = {
            "$OMMESH,RECOVERY": "[REC] 2EE0 1 0 0 0 0 1388 0 12 23",
            "$OMMESH,LLCP": "[LLCP] 2EE0 2 0",
            "$OMMESH,COEX": "[COEX] 2EE0 0 0 0 2 1 1 0 0 0 0",
        }
        probe.dollar.side_effect = lambda cmd, prefix: messages[cmd]
        probe.cli.return_value = "WIFI MAC=00 st=6 ip=192.0.2.1 rx=57 ch=4"
        wifi = SerialProbe.snapshot(probe, ble=False)
        probe.cli.assert_called_once_with("wifi status")
        self.assertNotIn(call("$OMMESH,LLCP", "[LLCP]"), probe.dollar.call_args_list)
        self.assertEqual((wifi.wifi_st, wifi.ble_conn, wifi.tx_full), (6, -1, 2))
        probe.cli.reset_mock()
        probe.cli.return_value = "BLE 8 00010100 00010002 0"
        ble = SerialProbe.snapshot(probe, wifi=False)
        probe.cli.assert_called_once_with("ble diag")
        self.assertEqual((ble.wifi_st, ble.ble_conn, ble.ble_wedges), (-1, 1, 1))

    def test_skipped_radio_and_coex_counters_do_not_fail_single_link(self):
        end = replace(self.start, uptime_s=30, timer_grants=0, timer_fault=1)
        self.args.only_wifi = True
        self.assertFalse(check_links([self.start, replace(end, ble_conn=-1, epoch=-1, ble_wedges=3)],
                                     self.stats, self.args))
        self.assertIn("Wi-Fi TX queue overflow",
                      check_links([self.start, replace(end, tx_full=3)], self.stats, self.args))
        self.args.only_wifi = False
        self.args.only_ble = True
        self.assertFalse(check_links([self.start, replace(end, wifi_st=-1, tx_full=3)],
                                     LoadStats(), self.args))
        self.assertIn("BLE controller self-restart",
                      check_links([self.start, replace(end, ble_wedges=3)], LoadStats(), self.args))

    def test_incomplete_status_is_not_a_reported_disconnect(self):
        self.args.only_wifi = True
        probe = Mock(spec=SerialProbe)
        probe.dollar.side_effect = lambda cmd, prefix: (
            "[REC] 2EE0 1 0 0 0 0 1388 0 12 23" if prefix == "[REC]" else "")
        for reply in ("", "WIFI MAC=00 st=6", "WIFI st=6 ip=10.0.5.999"):
            with self.subTest(reply=reply):
                probe.cli.return_value = reply
                snap = SerialProbe.snapshot(probe, ble=False)
                self.assertEqual(check_links([self.start, snap], self.stats, self.args),
                                 ["missing serial telemetry"])
        probe.cli.return_value = "WIFI MAC=00 st=1 ip=0.0.0.0"
        snap = SerialProbe.snapshot(probe, ble=False)
        self.assertEqual(check_links([self.start, snap], self.stats, self.args),
                         ["Wi-Fi lost or missing IP"])

    def run_cli(self, samples, *options):
        # Restrict the run to two snapshots. No real serial port, ping,
        # Bluetooth discovery, network, files or sleep.
        probe = Mock(spec=SerialProbe)
        probe.snapshot.side_effect = samples
        clock = Mock()
        clock.monotonic.side_effect = [0, 0, 3]
        output = io.StringIO()

        def tcp(ip, port, stop, stats):
            stats.tcp_ok = stats.tcp_reqs = 1

        def ping(ip, stop, stats):
            stats.ping_ok = stats.ping_sent = 1

        async def ble(target, stop, stats, role):
            stats.ble_ok = stats.ble_reqs = 1

        argv = ["stress_ble_wifi", "--port", "mock", "--duration", "2",
                "--json-out", "mock.json", *options]
        with patch("sys.argv", argv), patch("stress_ble_wifi.SerialProbe", return_value=probe), \
                patch("stress_ble_wifi.time", clock), patch("pathlib.Path.write_text") as saved, \
                patch("stress_ble_wifi.tcp_worker", side_effect=tcp) as tcp_mock, \
                patch("stress_ble_wifi.ping_worker", side_effect=ping) as ping_mock, \
                patch("stress_ble_wifi.ble_load_task", side_effect=ble) as ble_mock, \
                redirect_stdout(output):
            code = main()
        probe.close.assert_called_once()
        report = json.loads(saved.call_args.args[0])
        self.assertEqual(probe.snapshot.call_args_list,
                         [call(wifi="--only-ble" not in options, ble="--only-wifi" not in options)]
                         * len(samples))
        workers = (tcp_mock.called, ping_mock.called, ble_mock.called)
        return code, report, workers, output.getvalue()

    def test_cli_loads_only_requested_radios(self):
        cases = [
            ([], "dual", (True, True, False)),
            (["--role", "repeater"], "dual", (False, True, False)),
            (["--only-wifi"], "wifi", (True, True, False)),
            (["--only-wifi", "--role", "repeater"], "wifi", (False, True, False)),
            (["--only-wifi", "--no-tcp", "--no-ping"], "wifi", (False, False, False)),
            (["--only-ble"], "ble", (False, False, False)),
            (["--only-ble", "--role", "repeater", "--ble", "Heltec"], "ble", (False, False, True)),
        ]
        for options, mode, expected in cases:
            with self.subTest(mode=mode, options=options):
                start = self.start
                if mode == "wifi":
                    start = replace(start, ble_conn=-1, epoch=-1)
                if mode == "ble":
                    start = replace(start, wifi_st=-1, wifi_ip="0.0.0.0")
                end = replace(start, ts=2, uptime_s=14)
                code, report, workers, text = self.run_cli([start, end], *options)
                self.assertEqual((code, report["verdict"], report["mode"]), (0, "PASS", mode))
                self.assertTrue(report["passed"])
                self.assertEqual(workers, expected)
                if mode == "ble":
                    self.assertNotIn("Wi-Fi", text)
                if mode == "wifi":
                    self.assertNotIn("BLE", text)
                if not expected[0]:
                    self.assertNotIn(":5000", text)

    def test_empty_telemetry_neither_passes_nor_fails(self):
        for options in ([], ["--only-wifi"], ["--only-ble", "--ble", "Heltec"]):
            with self.subTest(options=options):
                code, report, workers, text = self.run_cli([BoardSnap(ts=0)], *options)
                self.assertEqual((code, report["verdict"]), (2, "INCONCLUSIVE"))
                self.assertIsNone(report["passed"])
                self.assertFalse(any(workers))
                self.assertNotIn("PASS", text)
                self.assertNotIn("FAIL", text)
        code, report, _, _ = self.run_cli([self.start, BoardSnap(ts=2)], "--only-ble")
        self.assertEqual((code, report["verdict"]), (2, "INCONCLUSIVE"))

    def test_bad_ble_status_and_partial_timer_telemetry(self):
        broken = replace(self.start, ble_conn=255)
        code, report, _, _ = self.run_cli([broken], "--only-ble")
        self.assertEqual((code, report["verdict"]), (2, "INCONCLUSIVE"))
        start = replace(self.start, timer_grants=7, priority_grants=2, beacon_grants=1)
        code, report, _, _ = self.run_cli([start, self.start])
        self.assertEqual((code, report["verdict"]), (2, "INCONCLUSIVE"))

    def test_unavailable_usb_is_inconclusive(self):
        argv = ["probe", "--port", "mock", "--only-wifi", "--json-out", "mock.json"]
        with patch("sys.argv", argv), patch("stress_ble_wifi.SerialProbe", side_effect=OSError("busy")), \
                patch("pathlib.Path.write_text") as saved, redirect_stderr(io.StringIO()):
            self.assertEqual(main(), 2)
        report = json.loads(saved.call_args.args[0])
        self.assertEqual(report["verdict"], "INCONCLUSIVE")
        self.assertEqual(report["samples"], [])
        self.assertIsNone(report["passed"])

    def test_cli_real_failures_and_initial_ble_connection(self):
        for mode, end in (("--only-wifi", replace(self.start, wifi_st=0)),
                          ("--only-ble", replace(self.start, ble_conn=0)),
                          ("--only-ble", replace(self.start, epoch=3)),
                          ("--only-wifi", replace(self.start, uptime_s=0))):
            with self.subTest(mode=mode, end=end):
                code, report, _, _ = self.run_cli([self.start, end], mode)
                self.assertEqual((code, report["verdict"], report["passed"]), (1, "FAIL", False))
        off = replace(self.start, ble_conn=0, epoch=0)
        code, report, _, _ = self.run_cli([off, self.start], "--only-ble", "--ble", "Heltec")
        self.assertEqual((code, report["epoch_delta"]), (0, 0))

    def test_conflicting_modes_rejected_before_usb(self):
        for options in (["--only-ble", "--only-wifi"], ["--only-wifi", "--ble", "Heltec"]):
            with patch("sys.argv", ["probe", "--port", "mock", *options]), \
                    patch("stress_ble_wifi.SerialProbe") as probe, redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as exc:
                    main()
                self.assertEqual(exc.exception.code, 2)
                probe.assert_not_called()

    def test_help_requires_no_usb_or_ble_adapter(self):
        out = io.StringIO()
        with patch("sys.argv", ["probe", "--help"]), patch("stress_ble_wifi.SerialProbe") as probe, \
                redirect_stdout(out), self.assertRaises(SystemExit) as exc:
            main()
        self.assertEqual(exc.exception.code, 0)
        probe.assert_not_called()
        for option in ("--only-wifi", "--only-ble", "--role", "--no-tcp", "--no-ping", "--ble"):
            self.assertIn(option, out.getvalue())


if __name__ == "__main__":
    unittest.main()
