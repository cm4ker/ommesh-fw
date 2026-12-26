#!/usr/bin/env python3
"""BLE + Wi-Fi coexistence stress test for ESP32-S3 ommesh-fw boards.

Exercises concurrent 2.4 GHz BLE + Wi-Fi coexistence on live hardware and collects
exact firmware telemetry over USB serial (without toggling DTR/RTS to avoid chip reset):
  - $OMMESH,RECOVERY : link_epoch, ble_restarts, hard_ms[0], last_irq_ms, supervision_ms, irq, hci
  - $OMMESH,LLCP     : llcp_holds, llcp_hold_ms
  - $OMMESH,COEX     : BLE interval, Wi-Fi queue, TX aborts, controller restarts
  - ble diag         : conn_valid, encrypted, adv_active, last_disc_reason, hci_rx_cnt, irq_cnt
  - wifi status      : st, ip, rx, ch, ps, slp

Load phases:
  1. baseline  - Passive observation with existing BLE + Wi-Fi links
  2. wifi_tcp  - Read-only DEVICE_QUERY frames on TCP :5000
  3. wifi_ping - Concurrent ICMP echo bursts alongside TCP :5000
  4. ble_load  - Optional active PC BLE NUS burst traffic via bleak (--ble <name/addr>)

Examples:
  python tools/stress_ble_wifi.py --port COM27 --duration 60
  python tools/stress_ble_wifi.py --port COM27 --ble "MeshCore-Heltec V4" --duration 120
  python tools/stress_ble_wifi.py --port COM27 --role repeater --duration 600
"""
from __future__ import annotations

import argparse
import asyncio
import json
import re
import socket
import struct
import subprocess
import sys
import threading
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Optional

NUS_RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
NUS_TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

HCI_REASONS = {
    0x00: "NONE",
    0x05: "AUTH_FAIL",
    0x08: "CONN_TIMEOUT",
    0x13: "REMOTE_USER_TERM",
    0x16: "LOCAL_HOST_TERM",
    0x22: "LL_RESP_TIMEOUT",
    0x28: "INSTANT_PASSED",
    0x3D: "MIC_FAILURE",
    0x3E: "FAILED_TO_ESTABLISH",
}


def reason_str(code: int) -> str:
    return f"0x{code:02X}({HCI_REASONS.get(code, 'UNKNOWN')})"


@dataclass
class BoardSnap:
    ts: float
    uptime_s: int = -1
    epoch: int = -1
    restarts: int = -1
    hard_ms0: int = 0
    supervision_ms: int = 0
    rec_irq: int = 0
    rec_hci: int = 0
    llcp_holds: int = 0
    llcp_hold_ms: int = 0
    ble_adv: int = 0
    ble_conn: int = 0
    ble_enc: int = 0
    ble_adv_rc: int = 0
    ble_disc_reason: int = 0
    ble_hci_rx: int = 0
    ble_irq16: int = 0
    wifi_st: int = 0
    wifi_ip: str = "0.0.0.0"
    wifi_rx: int = 0
    wifi_ch: int = 0
    wifi_ps: int = 0
    wifi_slp: int = 0
    interval_ms: int = -1
    tx_depth: int = -1
    tx_queued: int = -1
    tx_full: int = -1
    tx_aborts: int = -1
    ble_wedges: int = -1
    timer_grants: int = -1
    priority_grants: int = -1
    beacon_grants: int = -1
    timer_fault: int = -1
    raw_err: str = ""


class SerialProbe:
    """Thread-safe USB probe for both serial CLI formats and $OMMESH lines."""

    def __init__(self, port: str, baud: int = 115200, role: str = "companion"):
        import serial

        self.role = role
        self.lock = threading.Lock()
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = baud
        self.ser.timeout = 0.08
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()
        self.ser.reset_input_buffer()

    def close(self) -> None:
        with self.lock:
            try:
                self.ser.close()
            except Exception:
                pass

    def _drain_frames(self, timeout: float = 0.5, want_op: Optional[int] = None) -> list[bytes]:
        t0 = time.monotonic()
        buf = bytearray()
        frames: list[bytes] = []
        while time.monotonic() - t0 < timeout:
            n = self.ser.in_waiting
            chunk = self.ser.read(n if n > 0 else 1)
            if chunk:
                buf.extend(chunk)
                while len(buf) >= 3:
                    if buf[0] != 0x3E:
                        idx = buf.find(b">")
                        if idx < 0:
                            buf.clear()
                            break
                        del buf[:idx]
                        if len(buf) < 3:
                            break
                    flen = struct.unpack_from("<H", buf, 1)[0]
                    if flen > 512:
                        del buf[:1]
                        continue
                    if len(buf) < 3 + flen:
                        break
                    f = bytes(buf[3 : 3 + flen])
                    del buf[: 3 + flen]
                    frames.append(f)
                    if want_op is not None and f and f[0] == want_op:
                        return frames
            elif frames and want_op is None:
                break
        return frames

    def cli(self, cmd: str, timeout: float = 0.6) -> str:
        if self.role == "repeater":
            # rep_serial_reply() wraps plain text with "  -> " and CRLF.
            return self.dollar(cmd, "  -> ", timeout).removeprefix("-> ")
        with self.lock:
            self.ser.reset_input_buffer()
            payload = bytes([66]) + cmd.encode("utf-8")
            self.ser.write(b"<" + struct.pack("<H", len(payload)) + payload)
            frames = self._drain_frames(timeout=timeout, want_op=0x1D)
            for f in frames:
                if f and f[0] == 0x1D:
                    return f[1:].decode("utf-8", "replace").strip()
            return ""

    def dollar(self, cmd: str, prefix: str, timeout: float = 0.45) -> str:
        with self.lock:
            self.ser.reset_input_buffer()
            self.ser.write((cmd + "\n").encode("ascii"))
            t0 = time.monotonic()
            buf = bytearray()
            while time.monotonic() - t0 < timeout:
                n = self.ser.in_waiting
                chunk = self.ser.read(n if n > 0 else 1)
                if chunk:
                    buf.extend(chunk)
                    txt = buf.decode("latin1", "replace")
                    idx = txt.find(prefix)
                    if idx >= 0:
                        end = txt.find("\n", idx)
                        if end >= 0:
                            return txt[idx:end].strip()
            txt = buf.decode("latin1", "replace")
            idx = txt.find(prefix)
            return txt[idx:].strip() if idx >= 0 else ""

    def snapshot(self) -> BoardSnap:
        s = BoardSnap(ts=time.monotonic())
        try:
            rec = self.dollar("$OMMESH,RECOVERY", "[REC]")
            if rec.startswith("[REC]"):
                parts = rec.split()[1:]
                if len(parts) >= 10:
                    vals = [int(x, 16) for x in parts[:10]]
                    s.uptime_s = vals[0] // 1000
                    s.epoch = vals[1]
                    s.restarts = vals[2]
                    s.hard_ms0 = vals[3]
                    s.supervision_ms = vals[6]
                    s.rec_irq = vals[8]
                    s.rec_hci = vals[9]
            llcp = self.dollar("$OMMESH,LLCP", "[LLCP]")
            if llcp.startswith("[LLCP]"):
                parts = llcp.split()[1:]
                if len(parts) >= 3:
                    s.llcp_holds = int(parts[1], 16)
                    s.llcp_hold_ms = int(parts[2], 16)
            coex = self.dollar("$OMMESH,COEX", "[COEX]").split()
            if len(coex) >= 8 and coex[0] == "[COEX]":
                (s.interval_ms, s.tx_depth, s.tx_queued, s.tx_full, s.tx_aborts,
                 s.ble_wedges) = (int(x, 16) for x in coex[2:8])
                if len(coex) >= 12:
                    (s.timer_grants, s.priority_grants, s.beacon_grants,
                     s.timer_fault) = (int(x, 16) for x in coex[8:12])
            bd = self.cli("ble diag")
            if bd.startswith("BLE "):
                parts = bd.split()[1:]
                if len(parts) >= 4:
                    w = [int(x, 16) for x in parts[:4]]
                    s.ble_adv = w[1] & 0xFF
                    s.ble_conn = (w[1] >> 8) & 0xFF
                    s.ble_enc = (w[1] >> 16) & 0x0F
                    s.ble_adv_rc = (w[1] >> 20) & 0x0F
                    s.ble_disc_reason = (w[1] >> 24) & 0xFF
                    s.ble_hci_rx = (w[2] >> 16) & 0xFFFF
                    s.ble_irq16 = w[2] & 0xFFFF
            ws = self.cli("wifi status")
            if ws.startswith("WIFI "):
                m_st = re.search(r"st=(\d+)", ws)
                m_ip = re.search(r"ip=([\d.]+)", ws)
                m_rx = re.search(r"rx=(\d+)", ws)
                m_ch = re.search(r"ch=(\d+)", ws)
                m_ps = re.search(r"ps=(\d+)", ws)
                m_slp = re.search(r"slp=(\d+)", ws)
                if m_st: s.wifi_st = int(m_st.group(1))
                if m_ip: s.wifi_ip = m_ip.group(1)
                if m_rx: s.wifi_rx = int(m_rx.group(1))
                if m_ch: s.wifi_ch = int(m_ch.group(1))
                if m_ps: s.wifi_ps = int(m_ps.group(1))
                if m_slp: s.wifi_slp = int(m_slp.group(1))
        except Exception as e:
            s.raw_err = str(e)
        return s


@dataclass
class LoadStats:
    tcp_reqs: int = 0
    tcp_ok: int = 0
    tcp_err: int = 0
    tcp_conn_ok: int = 0
    tcp_conn_err: int = 0
    tcp_rtts_ms: list[float] = field(default_factory=list)
    ping_sent: int = 0
    ping_ok: int = 0
    ble_reqs: int = 0
    ble_ok: int = 0
    ble_err: int = 0
    ble_drops: int = 0
    ble_rtts_ms: list[float] = field(default_factory=list)
    events: list[str] = field(default_factory=list)


def tcp_worker(ip: str, port: int, stop_ev: threading.Event, stats: LoadStats, reconnect_every: int = 20) -> None:
    """Hammer Companion TCP :5000 with DEVICE_QUERY frames and periodic reconnects."""
    req_frame = b"<" + struct.pack("<H", 2) + bytes([0x16, 3])
    sock: Optional[socket.socket] = None
    in_conn = 0
    while not stop_ev.is_set():
        if sock is None:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.settimeout(3.0)
            try:
                s.connect((ip, port))
                sock = s
                in_conn = 0
                stats.tcp_conn_ok += 1
            except Exception as e:
                s.close()
                stats.tcp_conn_err += 1
                time.sleep(0.25)
                continue
        t0 = time.monotonic()
        stats.tcp_reqs += 1
        try:
            sock.sendall(req_frame)
            hdr = b""
            while len(hdr) < 3:
                chunk = sock.recv(3 - len(hdr))
                if not chunk:
                    raise EOFError("peer closed")
                hdr += chunk
            if hdr[0] != 0x3E:
                raise ValueError(f"bad magic 0x{hdr[0]:02x}")
            flen = struct.unpack_from("<H", hdr, 1)[0]
            body = b""
            while len(body) < flen:
                chunk = sock.recv(flen - len(body))
                if not chunk:
                    raise EOFError("peer closed body")
                body += chunk
            if body and body[0] == 0x0D:
                stats.tcp_ok += 1
                stats.tcp_rtts_ms.append((time.monotonic() - t0) * 1000.0)
            else:
                stats.tcp_err += 1
            in_conn += 1
            if in_conn >= reconnect_every:
                sock.close()
                sock = None
        except Exception:
            stats.tcp_err += 1
            try:
                sock.close()
            except Exception:
                pass
            sock = None
            time.sleep(0.15)
        else:
            time.sleep(0.05)
    if sock is not None:
        try:
            sock.close()
        except Exception:
            pass


def ping_worker(ip: str, stop_ev: threading.Event, stats: LoadStats) -> None:
    """Send periodic ICMP pings in background."""
    opts = ["-n", "1", "-w", "1000"] if sys.platform == "win32" else ["-n", "-c", "1"]
    while not stop_ev.is_set():
        stats.ping_sent += 1
        try:
            r = subprocess.run(
                ["ping", *opts, ip],
                capture_output=True,
                text=True,
                timeout=3,
            )
            if r.returncode == 0 and "ttl=" in r.stdout.lower():
                stats.ping_ok += 1
        except Exception:
            pass
        stop_ev.wait(0.35)


async def ble_load_task(target: str, stop_ev: threading.Event, stats: LoadStats, role: str) -> None:
    """Actively connect via bleak and hammer BLE NUS concurrently with Wi-Fi."""
    from bleak import BleakClient, BleakScanner

    # MCEP_INFO works on both roles. DEVICE_QUERY and BATT are Companion NUS commands.
    cmds = [(b"\x70\x00", 0x70)]
    if role == "companion":
        cmds.extend([(b"\x16\x03", 0x0D), (b"\x14", 0x0C)])

    while not stop_ev.is_set():
        dev = None
        if re.fullmatch(r"([0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2}", target):
            dev = await BleakScanner.find_device_by_address(target, timeout=8.0)
        else:
            devs = await BleakScanner.discover(timeout=6.0)
            for d in devs:
                if d.name and target.lower() in d.name.lower():
                    dev = d
                    break
        if dev is None:
            stats.events.append(f"BLE scan did not find {target!r}")
            await asyncio.sleep(1.0)
            continue

        rx_q: asyncio.Queue[bytes] = asyncio.Queue()
        dropped = asyncio.Event()

        def on_disc(_client) -> None:
            dropped.set()

        def on_notify(_sender, data: bytearray) -> None:
            rx_q.put_nowait(bytes(data))

        try:
            async with BleakClient(dev, disconnected_callback=on_disc, timeout=15.0) as client:
                await client.start_notify(NUS_TX_UUID, on_notify)
                stats.events.append(f"BLE connected to {dev.name} ({dev.address})")
                seq = 0
                while not stop_ev.is_set() and not dropped.is_set():
                    payload, expect_op = cmds[seq % len(cmds)]
                    seq += 1
                    stats.ble_reqs += 1
                    t0 = time.monotonic()
                    try:
                        while not rx_q.empty():
                            rx_q.get_nowait()
                        await client.write_gatt_char(NUS_RX_UUID, payload, response=False)
                        # Unsolicited mesh notifications may precede the reply.
                        deadline = time.monotonic() + 3.0
                        while True:
                            resp = await asyncio.wait_for(rx_q.get(), deadline - time.monotonic())
                            if resp and resp[0] == expect_op:
                                stats.ble_ok += 1
                                stats.ble_rtts_ms.append((time.monotonic() - t0) * 1000.0)
                                break
                    except Exception:
                        stats.ble_err += 1
                        if dropped.is_set():
                            break
                    await asyncio.sleep(0.08)
                if dropped.is_set() and not stop_ev.is_set():
                    stats.ble_drops += 1
                    stats.events.append("BLE link DROPPED unexpectedly during load!")
        except Exception as e:
            if not stop_ev.is_set():
                stats.ble_drops += 1
                stats.events.append(f"BLE client error: {e}")
            await asyncio.sleep(1.0)


def pct(vals: list[float], p: float) -> float:
    if not vals:
        return 0.0
    s = sorted(vals)
    idx = min(len(s) - 1, int(len(s) * p / 100.0))
    return s[idx]


def check_links(snaps: list[BoardSnap], stats: LoadStats, args: argparse.Namespace) -> list[str]:
    """Only pass if the requested concurrent links were actually exercised."""
    errors = []
    if len(snaps) < 2 or any(s.raw_err or s.epoch < 0 or s.uptime_s < 0 for s in snaps):
        errors.append("missing serial telemetry")
    if any(s.wifi_st != 6 or s.wifi_ip == "0.0.0.0" for s in snaps):
        errors.append("Wi-Fi lost or missing IP")
    if not any(s.ble_conn for s in snaps):
        errors.append("no BLE connection observed")
    if any(a.ble_conn and not b.ble_conn for a, b in zip(snaps, snaps[1:])):
        errors.append("BLE disconnected")
    if any(s.ble_wedges > snaps[0].ble_wedges >= 0 for s in snaps):
        errors.append("BLE controller self-restart")
    if any(s.tx_full > snaps[0].tx_full >= 0 for s in snaps):
        errors.append("Wi-Fi TX queue overflow")
    if any(s.timer_fault > 0 for s in snaps):
        errors.append("ROM timer readback failed, software fallback active")
    if any(s.timer_grants >= 0 for s in snaps):
        if any(s.timer_grants < 0 for s in snaps):
            errors.append("missing coexistence timer telemetry")
        elif any(not (0 <= s.beacon_grants <= s.priority_grants <= s.timer_grants) for s in snaps):
            errors.append("inconsistent coexistence counters")
        elif snaps[-1].uptime_s - snaps[0].uptime_s >= 10 and snaps[-1].timer_grants == snaps[0].timer_grants:
            errors.append("no new Wi-Fi timer grants for the entire run")
    if not args.no_tcp and not stats.tcp_ok:
        errors.append("no TCP replies")
    elif not args.no_tcp and (stats.tcp_err or stats.tcp_conn_err):
        errors.append("TCP request or connection failed")
    if not args.no_ping and not stats.ping_ok:
        errors.append("no ICMP replies")
    if args.ble and not stats.ble_ok:
        errors.append("no BLE replies")
    elif args.ble and stats.ble_err:
        errors.append("BLE request failed")
    return errors


def main() -> int:
    ap = argparse.ArgumentParser(description="BLE + Wi-Fi coexistence stress test for ommesh-fw")
    ap.add_argument("--port", required=True, help="USB serial port (e.g. COM27)")
    ap.add_argument("--role", choices=("companion", "repeater"), default="companion")
    ap.add_argument("--duration", type=int, default=60, help="Stress duration in seconds (default 60)")
    ap.add_argument("--ble", default="", help="Optional BLE name/MAC to actively drive from this PC")
    ap.add_argument("--no-tcp", action="store_true", help="Skip TCP :5000 Wi-Fi load")
    ap.add_argument("--no-ping", action="store_true", help="Skip ICMP ping burst")
    ap.add_argument("--json-out", default="", help="Optional JSON report output path")
    args = ap.parse_args()

    probe = SerialProbe(args.port, role=args.role)
    stats = LoadStats()
    snaps: list[BoardSnap] = []
    stop_ev = threading.Event()
    threads: list[threading.Thread] = []

    try:
        s0 = probe.snapshot()
        snaps.append(s0)
        print(
            f"[INIT] up={s0.uptime_s}s epoch={s0.epoch} restarts={s0.restarts} "
            f"ble_conn={s0.ble_conn} enc={s0.ble_enc} disc={reason_str(s0.ble_disc_reason)} "
            f"llcp={s0.llcp_holds} | wifi st={s0.wifi_st} ip={s0.wifi_ip} ch={s0.wifi_ch} rx={s0.wifi_rx} ps={s0.wifi_ps}"
        )
        if s0.wifi_ip == "0.0.0.0":
            print("[WARN] No initial Wi-Fi IP, TCP/ping load skipped.")

        if not args.no_tcp and s0.wifi_ip != "0.0.0.0":
            # DEVICE_QUERY is always available. Keep the 15-minute OTA gate closed.
            t_tcp = threading.Thread(target=tcp_worker, args=(s0.wifi_ip, 5000, stop_ev, stats), daemon=True)
            t_tcp.start()
            threads.append(t_tcp)

        if not args.no_ping and s0.wifi_ip != "0.0.0.0":
            t_ping = threading.Thread(target=ping_worker, args=(s0.wifi_ip, stop_ev, stats), daemon=True)
            t_ping.start()
            threads.append(t_ping)

        ble_thread = None
        if args.ble:
            def _run_ble():
                asyncio.run(ble_load_task(args.ble, stop_ev, stats, args.role))
            ble_thread = threading.Thread(target=_run_ble, daemon=True)
            ble_thread.start()
            threads.append(ble_thread)

        t_start = time.monotonic()
        prev = s0
        epoch_changes = 0
        initial_connect = bool(args.ble and not s0.ble_conn)
        restart_changes = 0
        reboot_count = 0
        disc_reasons_seen: list[tuple[float, str]] = []

        while time.monotonic() - t_start < args.duration:
            time.sleep(2.0)
            cur = probe.snapshot()
            snaps.append(cur)
            dt = cur.ts - t_start
            flags = []
            if prev.uptime_s >= 0 and cur.uptime_s >= 0 and cur.uptime_s + 2 < prev.uptime_s:
                reboot_count += 1
                flags.append("REBOOT!")
            if initial_connect and cur.ble_conn and cur.epoch == prev.epoch + 1:
                # The requested Bleak connection also advances g_s3_link_epoch.
                initial_connect = False
            elif prev.epoch >= 0 and cur.epoch >= 0 and cur.epoch != prev.epoch:
                epoch_changes += abs(cur.epoch - prev.epoch)
                rstr = reason_str(cur.ble_disc_reason)
                disc_reasons_seen.append((round(dt, 1), rstr))
                flags.append(f"BLE_EPOCH {prev.epoch}->{cur.epoch} reason={rstr}")
            if prev.restarts >= 0 and cur.restarts > prev.restarts:
                restart_changes += cur.restarts - prev.restarts
                flags.append(f"BLE_HARD_RESTART {prev.restarts}->{cur.restarts} at {cur.hard_ms0}ms")
            if prev.ble_conn == 1 and cur.ble_conn == 0:
                flags.append(f"BLE_DISCONNECTED reason={reason_str(cur.ble_disc_reason)}")
            if prev.wifi_st == 6 and cur.wifi_st != 6:
                flags.append(f"WIFI_DROP st={cur.wifi_st}")

            flag_s = ("  <-- " + " | ".join(flags)) if flags else ""
            ble_s = f" ble_ok={stats.ble_ok}/{stats.ble_reqs}" if args.ble else ""
            if cur.tx_depth >= 0:
                ble_s += (f" intv={cur.interval_ms}ms queue={cur.tx_depth} full={cur.tx_full}"
                          f" abort={cur.tx_aborts} wedges={cur.ble_wedges}")
            print(
                f"t={dt:5.1f}s up={cur.uptime_s:4d}s ep={cur.epoch} rst={cur.restarts} "
                f"conn={cur.ble_conn} enc={cur.ble_enc} disc=0x{cur.ble_disc_reason:02X} "
                f"llcp={cur.llcp_holds} irq={cur.rec_irq} | "
                f"wifi st={cur.wifi_st} rx={cur.wifi_rx} tcp={stats.tcp_ok}/{stats.tcp_reqs}(e={stats.tcp_err}) "
                f"ping={stats.ping_ok}/{stats.ping_sent}{ble_s}{flag_s}",
                flush=True,
            )
            prev = cur

        stop_ev.set()
        for t in threads:
            t.join(timeout=4.0)

        s_end = snaps[-1]
        print("\n=== BLE + WI-FI COEXISTENCE STRESS SUMMARY ===")
        print(f"Duration          : {args.duration}s (uptime {s0.uptime_s}s -> {s_end.uptime_s}s, reboots={reboot_count})")
        print(f"BLE link epochs   : {s0.epoch} -> {s_end.epoch} (unexpected={epoch_changes})")
        print(f"BLE hard restarts : {s0.restarts} -> {s_end.restarts} (delta={restart_changes})")
        print(f"BLE LLCP holds    : {s0.llcp_holds} -> {s_end.llcp_holds} (delta={s_end.llcp_holds - s0.llcp_holds})")
        print(f"BLE disconnects   : {disc_reasons_seen if disc_reasons_seen else 'NONE'}")
        if s_end.timer_grants >= 0:
            print(f"Wi-Fi ROM grants    {s0.timer_grants} -> {s_end.timer_grants} "
                  f"(elevated={s_end.priority_grants}, beacon={s_end.beacon_grants}, fault={s_end.timer_fault})")
        if args.ble:
            print(
                f"BLE NUS traffic   : {stats.ble_ok}/{stats.ble_reqs} ok (err={stats.ble_err}, drops={stats.ble_drops}), "
                f"RTT p50={pct(stats.ble_rtts_ms, 50):.1f}ms p95={pct(stats.ble_rtts_ms, 95):.1f}ms max={pct(stats.ble_rtts_ms, 100):.1f}ms"
            )
        print(
            f"Wi-Fi TCP :5000   : {stats.tcp_ok}/{stats.tcp_reqs} ok (err={stats.tcp_err}, conns={stats.tcp_conn_ok}/{stats.tcp_conn_ok+stats.tcp_conn_err}), "
            f"RTT p50={pct(stats.tcp_rtts_ms, 50):.1f}ms p95={pct(stats.tcp_rtts_ms, 95):.1f}ms max={pct(stats.tcp_rtts_ms, 100):.1f}ms"
        )
        print(f"Wi-Fi ICMP ping   : {stats.ping_ok}/{stats.ping_sent} ok, rx_frames {s0.wifi_rx} -> {s_end.wifi_rx} (+{s_end.wifi_rx - s0.wifi_rx})")
        if stats.events:
            print("Events:")
            for ev in stats.events:
                print(f"  - {ev}")

        errors = check_links(snaps, stats, args)
        if reboot_count or epoch_changes or restart_changes or stats.ble_drops:
            errors.append("unexpected restart or BLE link change")
        for error in errors:
            print(f"[FAIL] {error}")
        passed = not errors
        print(f"VERDICT           : {'PASS' if passed else 'FAIL'}")

        if args.json_out:
            report = {
                "role": args.role,
                "duration_s": args.duration,
                "passed": passed,
                "errors": errors,
                "samples": [asdict(s) for s in snaps],
                "reboots": reboot_count,
                "epoch_start": s0.epoch,
                "epoch_end": s_end.epoch,
                "epoch_delta": epoch_changes,
                "restarts_start": s0.restarts,
                "restarts_end": s_end.restarts,
                "restarts_delta": restart_changes,
                "llcp_holds_delta": s_end.llcp_holds - s0.llcp_holds,
                "disc_reasons": disc_reasons_seen,
                "tcp_ok": stats.tcp_ok,
                "tcp_reqs": stats.tcp_reqs,
                "tcp_err": stats.tcp_err,
                "tcp_conn_err": stats.tcp_conn_err,
                "tcp_rtt_p50_ms": round(pct(stats.tcp_rtts_ms, 50), 1),
                "tcp_rtt_p95_ms": round(pct(stats.tcp_rtts_ms, 95), 1),
                "ping_ok": stats.ping_ok,
                "ping_sent": stats.ping_sent,
                "ble_ok": stats.ble_ok,
                "ble_reqs": stats.ble_reqs,
                "ble_err": stats.ble_err,
                "ble_drops": stats.ble_drops,
            }
            Path(args.json_out).write_text(json.dumps(report, indent=2), encoding="utf-8")
        return 0 if passed else 1
    finally:
        stop_ev.set()
        probe.close()


if __name__ == "__main__":
    sys.exit(main())
