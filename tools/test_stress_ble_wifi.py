"""Coexistence probe regression tests. No board, network or BLE adapter needed."""

import argparse
import asyncio
import threading
import unittest
from dataclasses import replace
from unittest.mock import AsyncMock, Mock, patch

from stress_ble_wifi import BoardSnap, LoadStats, SerialProbe, ble_load_task, check_links


class StressProbeTests(unittest.TestCase):
    def setUp(self):
        self.args = argparse.Namespace(no_tcp=False, no_ping=False, ble="")
        self.stats = LoadStats(tcp_ok=5, ping_ok=1)
        self.start = BoardSnap(ts=0, uptime_s=12, ble_conn=1, epoch=1,
                               wifi_st=6, wifi_ip="192.0.2.1", tx_full=2, ble_wedges=1)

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


if __name__ == "__main__":
    unittest.main()
