"""End-to-End MeshCore-RS Protocol Conformance & Dev Verification CLI.

Implements the exact client-side wire decoders and handshake assertions from
`meshnet/crates/meshcore-protocol` (frames.rs, mcrs.rs, codes.rs) in pure
Python (stdlib only; optional `pyserial` for physical COM ports).

Targets:
  - QEMU Pure-ASM Emulator (single arch or all 3 ISAs):
      python tools/proto_conformance.py --emu arm
      python tools/proto_conformance.py --emu all
      python tools/proto_conformance.py --emu-mesh
  - Running Emulator TCP Bridge:
      python tools/proto_conformance.py --tcp 127.0.0.1:5555 --role companion
  - Live Physical Hardware over USB Serial:
      python tools/proto_conformance.py --port COM13
      python tools/proto_conformance.py --port auto
"""
import argparse
import json
import socket
import struct
import sys
import time
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import emu  # noqa: E402

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

# =============================================================================
# MeshCore Wire Protocol Constants (mirrors meshcore-protocol/src/codes.rs & mcrs.rs)
# =============================================================================
CMD_APP_START            = 0x01
CMD_ADD_UPDATE_CONTACT   = 0x09
CMD_SYNC_NEXT_MESSAGE    = 0x0A
CMD_GET_BATT_AND_STORAGE = 0x14
CMD_DEVICE_QUERY         = 0x16
CMD_SEND_LOGIN           = 0x1A
CMD_SEND_STATUS_REQ      = 0x1B
CMD_SEND_BINARY_REQ      = 0x32
CMD_MCRS                 = 0x70

RESP_OK                  = 0x00
RESP_ERR                 = 0x01
RESP_SELF_INFO           = 0x05
RESP_SENT                = 0x06
RESP_NO_MORE_MESSAGES    = 0x0A
RESP_BATT_AND_STORAGE    = 0x0C
RESP_DEVICE_INFO         = 0x0D
RESP_MCRS                = 0x70

PUSH_SEND_CONFIRMED      = 0x82
PUSH_LOGIN_SUCCESS       = 0x85
PUSH_STATUS_RESPONSE     = 0x87
PUSH_LOG_RX_DATA         = 0x88
PUSH_BINARY_RESPONSE     = 0x8C
PUSH_MCRS                = 0xE0

MCRS_SUB_INFO              = 0x00
MCRS_SUB_SEND_PEER_DATA    = 0x01
MCRS_SUB_SYNC_PEER_DATA    = 0x02
MCRS_SUB_PEER_DATA_WAITING = 0x03
MCRS_SUB_ACL_PAGE          = 0x04

REQ_TYPE_MCRS = 0x70

ERR_UNSUPPORTED_CMD = 1
ERR_NOT_FOUND       = 2
ERR_TABLE_FULL      = 3
ERR_BAD_STATE       = 4
ERR_FILE_IO_ERROR   = 5
ERR_ILLEGAL_ARG     = 6

CAP_SCREEN      = 1 << 0
CAP_LED         = 1 << 1
CAP_BUZZER      = 1 << 2
CAP_GPS         = 1 << 3
CAP_WIFI        = 1 << 4
CAP_FEM_LNA     = 1 << 5
CAP_ADC_MULT    = 1 << 6
CAP_OTA         = 1 << 7
CAP_ROLLBACK    = 1 << 8
CAP_TIME_SYNC   = 1 << 9
CAP_SENSORS     = 1 << 10
CAP_ROOM        = 1 << 11
CAP_BLE_OTA     = 1 << 12
CAP_WIFI_OTA    = 1 << 13
CAP_POWERSAVING = 1 << 14
CAP_MQTT        = 1 << 15
CAP_PEER_DATA   = 1 << 16
CAP_ACL_PAGES   = 1 << 17

MCRS_BOARDS = {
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
MCRS_ROLES = {1: "repeater", 2: "companion"}

KNOWN_VIDS = {0x303A, 0x239A, 0x1915, 0x10C4, 0x1A86, 0x0403}


# =============================================================================
# Exact meshcore-protocol Wire Parsers
# =============================================================================

def _fixed_str(data: bytes) -> str:
    nul = data.find(b"\x00")
    if nul >= 0:
        data = data[:nul]
    return data.decode("utf-8", errors="replace")


def is_meshcore_rs_version(firmware_version: str | None) -> bool:
    """Detect ommesh-fw / legacy meshcore-rs firmware version strings."""
    if not firmware_version:
        return False
    s = firmware_version.strip()
    return s.startswith("ommesh-fw") or s.endswith("-rs")


def path_hash_count(raw_path_len: int) -> int:
    return raw_path_len & 0x3F


@dataclass
class DeviceInfo:
    firmware_ver_code: int
    max_contacts: int
    max_channels: int
    ble_pin: int
    build_date: str
    manufacturer: str
    firmware_version: str
    repeat_enabled: bool | None
    path_hash_mode: int | None


def parse_device_info(body: bytes) -> DeviceInfo | None:
    if len(body) < 80 or body[0] != RESP_DEVICE_INFO:
        return None
    fw_ver_code = body[1]
    max_contacts = body[2] * 2
    max_channels = body[3]
    ble_pin = struct.unpack_from("<I", body, 4)[0]
    build_date = _fixed_str(body[8:20])
    manufacturer = _fixed_str(body[20:60])
    firmware_version = _fixed_str(body[60:80])
    repeat_enabled = (body[80] != 0) if len(body) >= 81 else None
    path_hash_mode = body[81] if len(body) >= 82 else None
    return DeviceInfo(
        firmware_ver_code=fw_ver_code,
        max_contacts=max_contacts,
        max_channels=max_channels,
        ble_pin=ble_pin,
        build_date=build_date,
        manufacturer=manufacturer,
        firmware_version=firmware_version,
        repeat_enabled=repeat_enabled,
        path_hash_mode=path_hash_mode,
    )


@dataclass
class SelfInfo:
    adv_type: int
    tx_power: int
    max_tx_power: int
    public_key: bytes
    lat: float
    lon: float
    frequency_khz: int
    bandwidth_hz: int
    spreading_factor: int
    coding_rate: int
    name: str


def parse_self_info(body: bytes) -> SelfInfo | None:
    if len(body) < 57 or body[0] != RESP_SELF_INFO:
        return None
    adv_type = body[1]
    tx_power, max_tx_power = struct.unpack_from("<bb", body, 2)
    pub = body[4:36]
    lat_i, lon_i = struct.unpack_from("<ii", body, 36)
    freq_khz, bw_hz = struct.unpack_from("<II", body, 48)
    sf = body[56]
    cr = body[57] if len(body) > 57 else 0
    name = _fixed_str(body[58:]) if len(body) > 58 else ""
    return SelfInfo(
        adv_type=adv_type,
        tx_power=tx_power,
        max_tx_power=max_tx_power,
        public_key=pub,
        lat=lat_i / 1e6,
        lon=lon_i / 1e6,
        frequency_khz=freq_khz,
        bandwidth_hz=bw_hz,
        spreading_factor=sf,
        coding_rate=cr,
        name=name,
    )


@dataclass
class McrsInfo:
    version: int
    board: int
    role: int
    counter: int
    caps: int
    product_version: str
    features: dict[int, int] | None = None


def parse_mcrs_info_body(data: bytes) -> McrsInfo | None:
    """Parse MCEP v4 (versioned feature list) or legacy MCRS v1..v3 SUB_INFO (NO leading 0x70)."""
    if len(data) < 10 or data[0] != MCRS_SUB_INFO:
        return None
    version, board, role = data[1], data[2], data[3]
    if version >= 4:
        counter, vlen = struct.unpack_from("<IB", data, 4)
        if vlen > 31 or len(data) < 10 + vlen:
            return None
        pver = data[9 : 9 + vlen].decode("utf-8", errors="replace")
        fcnt = data[9 + vlen]
        if len(data) < 10 + vlen + fcnt * 2:
            return None
        feats: dict[int, int] = {}
        caps = 0
        for i in range(fcnt):
            fid = data[10 + vlen + i * 2]
            fver = data[11 + vlen + i * 2]
            feats[fid] = fver
            if fid == 0x0E and fver >= 1:
                caps |= CAP_POWERSAVING
            elif fid == 0x10 and fver >= 1:
                caps |= CAP_PEER_DATA
        return McrsInfo(version=version, board=board, role=role, counter=counter, caps=caps, product_version=pver, features=feats)
    if len(data) < 13:
        return None
    counter, caps, vlen = struct.unpack_from("<IIB", data, 4)
    if vlen > 31 or len(data) < 13 + vlen:
        return None
    pver = data[13 : 13 + vlen].decode("utf-8", errors="replace")
    return McrsInfo(version=version, board=board, role=role, counter=counter, caps=caps, product_version=pver, features={})


def parse_mcrs_info(body: bytes) -> McrsInfo | None:
    """Parse Companion USB/BLE RESP_MCEP frame ([0x70, 0x00, ...])."""
    if len(body) < 11 or body[0] != RESP_MCRS:
        return None
    return parse_mcrs_info_body(body[1:])


@dataclass
class PeerDataFrame:
    snr: float
    sender_prefix: bytes
    hops: int | None
    timestamp: int
    app_id: int
    payload: bytes


def parse_peer_data_frame(body: bytes) -> tuple[bool, PeerDataFrame | None]:
    """Returns (valid_response, frame_or_None_if_empty)."""
    if len(body) < 2 or body[0] != RESP_MCRS or body[1] != MCRS_SUB_SYNC_PEER_DATA:
        return False, None
    if len(body) == 2:
        return True, None  # Empty queue [0x70, 0x02]
    if len(body) < 17:
        return False, None
    snr = struct.unpack_from("<b", body, 2)[0] / 4.0
    sender_prefix = body[3:9]
    raw_path_len = body[9]
    hops = None if raw_path_len == 0xFF else path_hash_count(raw_path_len)
    ts, app_id, plen = struct.unpack_from("<IHB", body, 10)
    if app_id == 0 or plen > 150 or len(body) < 17 + plen:
        return False, None
    return True, PeerDataFrame(
        snr=snr,
        sender_prefix=sender_prefix,
        hops=hops,
        timestamp=ts,
        app_id=app_id,
        payload=body[17 : 17 + plen],
    )


def format_caps(caps: int) -> str:
    names = []
    for bit, lbl in (
        (CAP_SCREEN, "SCREEN"), (CAP_LED, "LED"), (CAP_BUZZER, "BUZZER"),
        (CAP_GPS, "GPS"), (CAP_WIFI, "WIFI"), (CAP_FEM_LNA, "FEM"),
        (CAP_ADC_MULT, "ADC"), (CAP_OTA, "OTA"), (CAP_ROLLBACK, "RB"),
        (CAP_TIME_SYNC, "TIME"), (CAP_SENSORS, "SENS"), (CAP_ROOM, "ROOM"),
        (CAP_BLE_OTA, "BLE_OTA"), (CAP_WIFI_OTA, "WIFI_OTA"),
        (CAP_POWERSAVING, "PS"), (CAP_MQTT, "MQTT"),
        (CAP_PEER_DATA, "PEER_DATA"), (CAP_ACL_PAGES, "ACL"),
    ):
        if caps & bit:
            names.append(lbl)
    return "|".join(names) or "NONE"


# =============================================================================
# Unified Transport Layer (QEMU EmuNode / Serial COM / TCP Bridge)
# =============================================================================

class Transport:
    def send_raw(self, data: bytes):
        raise NotImplementedError

    def send_binary(self, payload: bytes, timeout: float = 2.0) -> bytes | None:
        raise NotImplementedError

    def send_cli(self, cmd: str, timeout: float = 2.0) -> str:
        raise NotImplementedError

    def close(self):
        pass


class EmuTransport(Transport):
    def __init__(self, node: emu.EmuNode, owned: bool = False):
        self.node = node
        self.owned = owned

    def send_raw(self, data: bytes):
        self.node.send_serial_raw(data)

    def send_binary(self, payload: bytes, timeout: float = 2.0) -> bytes | None:
        return self.node.send_binary_cmd(payload, timeout=timeout)

    def send_cli(self, cmd: str, timeout: float = 2.0) -> str:
        return self.node.send_cli(cmd, timeout=timeout)

    def close(self):
        if self.owned:
            self.node.stop()


class SerialTransport(Transport):
    def __init__(self, port: str, baud: int = 115200):
        if serial is None:
            raise RuntimeError("pyserial not installed (`pip install pyserial`)")
        port_vid = None
        for p in serial.tools.list_ports.comports():
            if p.device.upper() == port.upper():
                port_vid = p.vid
                break
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = baud
        self.ser.timeout = 0.12
        self.ser.write_timeout = 1.0
        self.ser.dtr = port_vid in (0x239A, 0x1915)
        self.ser.rts = False
        self.ser.open()
        time.sleep(0.2)
        self.ser.reset_input_buffer()

    def send_raw(self, data: bytes):
        self.ser.write(data)
        self.ser.flush()

    def send_binary(self, payload: bytes, timeout: float = 2.0) -> bytes | None:
        self.ser.reset_input_buffer()
        self.send_raw(b"<" + struct.pack("<H", len(payload)) + payload)
        deadline = time.monotonic() + timeout
        buf = bytearray()
        while time.monotonic() < deadline:
            chunk = self.ser.read(self.ser.in_waiting or 1)
            if chunk:
                buf.extend(chunk)
                while True:
                    idx = buf.find(b">")
                    if idx < 0:
                        buf.clear()
                        break
                    if idx > 0:
                        del buf[:idx]
                    if len(buf) < 3:
                        break
                    flen = struct.unpack_from("<H", buf, 1)[0]
                    if flen == 0 or flen > 512:
                        del buf[0]
                        continue
                    if len(buf) < 3 + flen:
                        break
                    body = bytes(buf[3 : 3 + flen])
                    del buf[: 3 + flen]
                    if body and body[0] >= 0x80:
                        continue  # skip unsolicited push while waiting for command response
                    return body
        return None

    def send_cli(self, cmd: str, timeout: float = 2.5, settle: float = 0.25) -> str:
        self.ser.reset_input_buffer()
        self.send_raw((cmd + "\r\n").encode("utf-8"))
        deadline = time.monotonic() + timeout
        last_rx = time.monotonic()
        buf = bytearray()
        while time.monotonic() < deadline:
            waiting = self.ser.in_waiting
            if waiting:
                buf.extend(self.ser.read(waiting))
                last_rx = time.monotonic()
            else:
                if buf and (time.monotonic() - last_rx) >= settle:
                    break
                time.sleep(0.02)
        return buf.decode("utf-8", errors="replace").strip()

    def close(self):
        self.ser.close()


class TcpTransport(Transport):
    def __init__(self, host: str, port: int):
        self.sock = socket.create_connection((host, port), timeout=3.0)
        self.sock.settimeout(0.15)
        self._buf = bytearray()

    def send_raw(self, data: bytes):
        self.sock.sendall(data)

    def send_binary(self, payload: bytes, timeout: float = 2.0) -> bytes | None:
        self._buf.clear()
        self.send_raw(b"<" + struct.pack("<H", len(payload)) + payload)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                chunk = self.sock.recv(1024)
                if chunk:
                    self._buf.extend(chunk)
            except socket.timeout:
                pass
            while True:
                idx = self._buf.find(b">")
                if idx < 0:
                    self._buf.clear()
                    break
                if idx > 0:
                    del self._buf[:idx]
                if len(self._buf) < 3:
                    break
                flen = struct.unpack_from("<H", self._buf, 1)[0]
                if flen == 0 or flen > 512:
                    del self._buf[0]
                    continue
                if len(self._buf) < 3 + flen:
                    break
                body = bytes(self._buf[3 : 3 + flen])
                del self._buf[: 3 + flen]
                if body and body[0] >= 0x80:
                    continue
                return body
        return None

    def send_cli(self, cmd: str, timeout: float = 2.0, settle: float = 0.15) -> str:
        self.send_raw((cmd + "\r\n").encode("utf-8"))
        deadline = time.monotonic() + timeout
        last_rx = time.monotonic()
        buf = bytearray()
        while time.monotonic() < deadline:
            try:
                chunk = self.sock.recv(1024)
                if chunk:
                    buf.extend(chunk)
                    last_rx = time.monotonic()
                    continue
            except socket.timeout:
                pass
            if buf and (time.monotonic() - last_rx) >= settle:
                break
        return buf.decode("utf-8", errors="replace").strip()

    def close(self):
        self.sock.close()


# =============================================================================
# Conformance Recorder & Suites
# =============================================================================

class ConformanceReport:
    def __init__(self):
        self.checks = []
        self.failed = 0

    def ok(self, name: str, detail: str = ""):
        self.checks.append({"status": "PASS", "name": name, "detail": detail})
        s = f" — {detail}" if detail else ""
        print(f"[PASS] {name}{s}")

    def fail(self, name: str, detail: str = ""):
        self.failed += 1
        self.checks.append({"status": "FAIL", "name": name, "detail": detail})
        s = f" — {detail}" if detail else ""
        print(f"[FAIL] {name}{s}")


def run_companion_conformance(tr: Transport, tag: str, rep: ConformanceReport):
    # 1. CMD_DEVICE_QUERY -> exact 80/82B layout + "-rs" suffix check
    resp = tr.send_binary(bytes([CMD_DEVICE_QUERY, 0x03]))
    info = parse_device_info(resp) if resp else None
    if info is None:
        rep.fail(f"{tag}:device_query_layout", f"invalid RESP_DEVICE_INFO: {resp!r}")
    else:
        if len(resp) in (80, 82):
            rep.ok(
                f"{tag}:device_query_layout",
                f"len={len(resp)} ver_code={info.firmware_ver_code} max_c={info.max_contacts} "
                f"mfr={info.manufacturer!r} fw={info.firmware_version!r}",
            )
        else:
            rep.fail(f"{tag}:device_query_layout", f"unexpected length {len(resp)} (expected 80 or 82)")

        if is_meshcore_rs_version(info.firmware_version):
            rep.ok(f"{tag}:device_query_rs_suffix", f"firmware_version={info.firmware_version!r} ends with '-rs'")
        else:
            rep.fail(
                f"{tag}:device_query_rs_suffix",
                f"firmware_version={info.firmware_version!r} MISSING '-rs' suffix (meshnet skips MCRS v2!)",
            )

    # 2. CMD_APP_START -> RESP_SELF_INFO
    app_start = bytes([CMD_APP_START, 0x03, 0, 0, 0, 0, 0, 0]) + b"proto_conf"
    resp = tr.send_binary(app_start)
    sinfo = parse_self_info(resp) if resp else None
    if sinfo is None:
        rep.fail(f"{tag}:app_start_self_info", f"invalid RESP_SELF_INFO: {resp!r}")
    else:
        rep.ok(
            f"{tag}:app_start_self_info",
            f"pub={sinfo.public_key[:6].hex()}... freq={sinfo.frequency_khz}kHz "
            f"bw={sinfo.bandwidth_hz}Hz SF{sinfo.spreading_factor}/CR{sinfo.coding_rate} name={sinfo.name!r}",
        )

    # 3. CMD_GET_BATT_AND_STORAGE
    resp = tr.send_binary(bytes([CMD_GET_BATT_AND_STORAGE]))
    if not resp or resp[0] != RESP_BATT_AND_STORAGE or len(resp) < 11:
        rep.fail(f"{tag}:batt_and_storage", f"bad response: {resp!r}")
    else:
        batt_mv, used_kb, total_kb = struct.unpack_from("<HII", resp, 1)
        if batt_mv > 6500:
            rep.fail(f"{tag}:batt_and_storage", f"out-of-range batt_mv={batt_mv}")
        else:
            rep.ok(f"{tag}:batt_and_storage", f"batt={batt_mv}mV storage={used_kb}/{total_kb}KB")

    # 4. CMD_MCRS SUB_INFO (0x70 0x00)
    resp = tr.send_binary(bytes([CMD_MCRS, MCRS_SUB_INFO]))
    mcrs = parse_mcrs_info(resp) if resp else None
    if mcrs is None:
        rep.fail(f"{tag}:mcrs_sub_info", f"invalid MCRS SUB_INFO: {resp!r}")
    else:
        bname = MCRS_BOARDS.get(mcrs.board, f"unknown({mcrs.board})")
        rname = MCRS_ROLES.get(mcrs.role, f"unknown({mcrs.role})")
        errs = []
        if mcrs.version < 2:
            errs.append(f"version={mcrs.version}<2")
        if mcrs.board not in MCRS_BOARDS:
            errs.append(f"invalid board={mcrs.board}")
        if mcrs.role != 2:
            errs.append(f"expected role=2(companion), got {mcrs.role}")
        if not (mcrs.caps & CAP_PEER_DATA):
            errs.append("missing CAP_PEER_DATA")
        if not (mcrs.caps & CAP_POWERSAVING):
            errs.append("missing CAP_POWERSAVING")
        if not mcrs.product_version:
            errs.append("empty product_version")
        if errs:
            rep.fail(
                f"{tag}:mcrs_sub_info",
                f"{', '.join(errs)} (v{mcrs.version} board={bname} role={rname} pver={mcrs.product_version!r} caps=0x{mcrs.caps:05X})",
            )
        else:
            rep.ok(
                f"{tag}:mcrs_sub_info",
                f"v{mcrs.version} board={bname} role={rname} pver={mcrs.product_version!r} caps=[{format_caps(mcrs.caps)}]",
            )

    # 5. CMD_MCRS SUB_SYNC_PEER_DATA empty queue -> [0x70, 0x02]
    resp = tr.send_binary(bytes([CMD_MCRS, MCRS_SUB_SYNC_PEER_DATA]))
    valid, frame = parse_peer_data_frame(resp) if resp else (False, None)
    if valid and frame is None:
        rep.ok(f"{tag}:mcrs_sync_peer_data_empty", "returned empty [0x70, 0x02]")
    else:
        rep.fail(f"{tag}:mcrs_sync_peer_data_empty", f"expected [0x70, 0x02], got {resp!r}")

    # 6. Invalid opcode error handling
    resp = tr.send_binary(bytes([0x7E]))
    if resp and len(resp) >= 2 and resp[0] == RESP_ERR:
        rep.ok(f"{tag}:error_unknown_cmd", f"RESP_ERR code={resp[1]}")
    else:
        rep.fail(f"{tag}:error_unknown_cmd", f"expected RESP_ERR, got {resp!r}")

    # 7. SUB_SEND_PEER_DATA with illegal app_id == 0 -> RESP_ERR(ERR_ILLEGAL_ARG)
    bad_pd = bytes([CMD_MCRS, MCRS_SUB_SEND_PEER_DATA, 0]) + struct.pack("<I", 1740000000) + bytes(6) + struct.pack("<H", 0) + b"x"
    resp = tr.send_binary(bad_pd)
    if resp and len(resp) >= 2 and resp[0] == RESP_ERR and resp[1] == ERR_ILLEGAL_ARG:
        rep.ok(f"{tag}:error_peer_data_app_id_zero", "rejected app_id=0 with ERR_ILLEGAL_ARG(6)")
    else:
        rep.fail(f"{tag}:error_peer_data_app_id_zero", f"expected RESP_ERR(6), got {resp!r}")

    # 8. Malformed oversized frame header recovery (wait past 400ms PR #56 discard timeout)
    tr.send_raw(b"<" + struct.pack("<H", 0xFFFF))
    time.sleep(0.50)
    resp = tr.send_binary(bytes([CMD_DEVICE_QUERY, 0x03]))
    if resp and resp[0] == RESP_DEVICE_INFO:
        rep.ok(f"{tag}:malformed_frame_recovery", "recovered cleanly after oversized '<' header")
    else:
        rep.fail(f"{tag}:malformed_frame_recovery", f"no recovery after bad frame: {resp!r}")


def run_repeater_conformance(tr: Transport, tag: str, rep: ConformanceReport):
    # 1. ver
    ver = tr.send_cli("ver")
    if ver and "unknown" not in ver.lower():
        rep.ok(f"{tag}:cli_ver", ver.splitlines()[-1][:80])
    else:
        rep.fail(f"{tag}:cli_ver", f"unexpected reply: {ver!r}")

    # 2. mcrs
    mcrs_txt = tr.send_cli("mcrs")
    if mcrs_txt and "unknown" not in mcrs_txt.lower():
        rep.ok(f"{tag}:cli_mcrs", mcrs_txt.splitlines()[-1][:90])
    else:
        rep.fail(f"{tag}:cli_mcrs", f"unexpected reply: {mcrs_txt!r}")

    # 3. get name & get radio & clock
    for cmd_name, cmd_str in (("cli_get_name", "get name"), ("cli_get_radio", "get radio"), ("cli_clock", "clock")):
        out = tr.send_cli(cmd_str)
        if out and "unknown" not in out.lower():
            rep.ok(f"{tag}:{cmd_name}", out.splitlines()[-1][:80])
        else:
            rep.fail(f"{tag}:{cmd_name}", f"bad reply: {out!r}")

    # 4. powersaving / on / stats / off
    ps_q = tr.send_cli("powersaving")
    if ps_q and "unknown" not in ps_q.lower():
        rep.ok(f"{tag}:cli_powersaving_query", ps_q.splitlines()[-1][:80])
        ps_on = tr.send_cli("powersaving on")
        ps_st = tr.send_cli("powersaving stats")
        ps_off = tr.send_cli("powersaving off")
        bad_ps = []
        if not ps_on or "unknown" in ps_on.lower() or "on" not in ps_on.lower():
            bad_ps.append(f"on={ps_on!r}")
        if not ps_st or "unknown" in ps_st.lower() or "sleep" not in ps_st.lower():
            bad_ps.append(f"stats={ps_st!r}")
        if not ps_off or "unknown" in ps_off.lower() or "off" not in ps_off.lower():
            bad_ps.append(f"off={ps_off!r}")
        if bad_ps:
            rep.fail(f"{tag}:cli_powersaving_ops", "; ".join(bad_ps))
        else:
            rep.ok(
                f"{tag}:cli_powersaving_ops",
                f"on={ps_on.splitlines()[-1][:24]} | stats={ps_st.splitlines()[-1][:32]} | off={ps_off.splitlines()[-1][:24]}",
            )
    else:
        rep.fail(f"{tag}:cli_powersaving_query", f"powersaving CLI missing/unsupported: {ps_q!r}")

    # 5. sensor scan & sensors
    scan = tr.send_cli("sensor scan")
    if not scan or "stuck" in scan.lower() or "unknown" in scan.lower():
        rep.fail(f"{tag}:cli_sensor_scan", f"bad scan: {scan!r}")
    else:
        rep.ok(f"{tag}:cli_sensor_scan", scan.splitlines()[-1][:90])

    rdg = tr.send_cli("sensors")
    if not rdg or "batt=" not in rdg.lower():
        rep.fail(f"{tag}:cli_sensors", f"missing batt= in readings: {rdg!r}")
    else:
        rep.ok(f"{tag}:cli_sensors", rdg.splitlines()[-1][:90])

    # 6. Binary CMD_DEVICE_QUERY over repeater serial
    resp = tr.send_binary(bytes([CMD_DEVICE_QUERY, 0x03]))
    info = parse_device_info(resp) if resp else None
    if info is None:
        rep.fail(f"{tag}:bin_device_query", f"invalid RESP_DEVICE_INFO: {resp!r}")
    else:
        rep.ok(f"{tag}:bin_device_query", f"len={len(resp)} fw={info.firmware_version!r} repeat={info.repeat_enabled}")
        if is_meshcore_rs_version(info.firmware_version):
            rep.ok(f"{tag}:bin_device_query_rs_suffix", f"firmware_version={info.firmware_version!r} ends with '-rs'")
        else:
            rep.fail(
                f"{tag}:bin_device_query_rs_suffix",
                f"firmware_version={info.firmware_version!r} MISSING '-rs' suffix",
            )


def run_emu_mesh_conformance(arches: tuple[str, str, str], rep: ConformanceReport):
    a_arch, r_arch, b_arch = arches
    tag = f"mesh:{a_arch}-{r_arch}-{b_arch}"
    bus = emu.VirtualLoRaBus(verbose=False)
    alice = emu.EmuNode(a_arch, "companion", name="Alice")
    relay = emu.EmuNode(r_arch, "repeater", name="Relay")
    bob   = emu.EmuNode(b_arch, "companion", name="Bob")
    bus.add_node(alice)
    bus.add_node(relay)
    bus.add_node(bob)
    bus.build_chain_topology(rssi_dbm=-75, snr_db=8.0)

    try:
        for n in (alice, relay, bob):
            n.start()

        # Run single-node conformance on Alice & Relay first
        run_companion_conformance(EmuTransport(alice), f"emu:{a_arch}:companion", rep)
        run_repeater_conformance(EmuTransport(relay), f"emu:{r_arch}:repeater", rep)

        # Register contacts across the mesh
        def add_contact(host: emu.EmuNode, peer: emu.EmuNode, adv_type: int):
            name_b = peer.name.encode("utf-8")[:31].ljust(32, b"\x00")
            body = (
                bytes([CMD_ADD_UPDATE_CONTACT])
                + peer.pub_key
                + bytes([adv_type, 0, 0xFF])
                + bytes(64)
                + name_b
                + struct.pack("<IiiI", 1740000000, 0, 0, 1740000000)
            )
            r = host.send_binary_cmd(body)
            assert r and r[0] == RESP_OK, f"ADD_CONTACT failed: {r!r}"

        add_contact(alice, bob, 1)
        add_contact(bob, alice, 1)
        add_contact(alice, relay, 2)

        # 1. Binary MCRS v2 PEER_DATA roundtrip with arbitrary binary bytes (incl. NUL & 0xFF)
        alice.drain_pushes()
        bob.drain_pushes()
        app_id = 0x1337
        test_payload = b"\x00\x01\xFE\xFFMCRS-v2-binary-payload!"
        send_cmd = (
            bytes([CMD_MCRS, MCRS_SUB_SEND_PEER_DATA, 0])
            + struct.pack("<I", 1740000200)
            + bob.pub_key[:6]
            + struct.pack("<H", app_id)
            + test_payload
        )
        sent = alice.send_binary_cmd(send_cmd)
        if not sent or len(sent) < 11 or sent[0] != RESP_MCRS or sent[1] != MCRS_SUB_SEND_PEER_DATA:
            rep.fail(f"{tag}:peer_data_send", f"bad reply: {sent!r}")
            return
        flood = sent[2] == 1
        ack_tag, est_ms = struct.unpack_from("<II", sent, 3)
        rep.ok(f"{tag}:peer_data_send", f"flood={flood} ack_tag=0x{ack_tag:08X} est={est_ms}ms")

        push = bob.wait_push(lambda p: len(p) >= 2 and p[0] == PUSH_MCRS and p[1] == MCRS_SUB_PEER_DATA_WAITING, timeout=3.0)
        if push is not None:
            rep.ok(f"{tag}:peer_data_push_mcrs", f"Bob({b_arch}) emitted PUSH_MCRS {push.hex()}")
        else:
            rep.fail(f"{tag}:peer_data_push_mcrs", "Bob did not emit PUSH_MCRS [0xE0, 0x03]")

        sync_resp = bob.send_binary_cmd(bytes([CMD_MCRS, MCRS_SUB_SYNC_PEER_DATA]))
        valid, frame = parse_peer_data_frame(sync_resp) if sync_resp else (False, None)
        if (
            valid
            and frame is not None
            and frame.sender_prefix == alice.pub_key[:6]
            and frame.app_id == app_id
            and frame.payload == test_payload
            and frame.hops is not None
            and frame.hops >= 1
        ):
            rep.ok(
                f"{tag}:peer_data_sync_roundtrip",
                f"from={frame.sender_prefix.hex()} hops={frame.hops} snr={frame.snr:.2f}dB "
                f"appId=0x{frame.app_id:04X} len={len(frame.payload)}B",
            )
        else:
            rep.fail(f"{tag}:peer_data_sync_roundtrip", f"mismatch: valid={valid} frame={frame!r} raw={sync_resp!r}")

        # Verify queue is now drained
        sync2 = bob.send_binary_cmd(bytes([CMD_MCRS, MCRS_SUB_SYNC_PEER_DATA]))
        v2, f2 = parse_peer_data_frame(sync2) if sync2 else (False, None)
        if v2 and f2 is None:
            rep.ok(f"{tag}:peer_data_queue_drained", "second SUB_SYNC_PEER_DATA returned empty [0x70, 0x02]")
        else:
            rep.fail(f"{tag}:peer_data_queue_drained", f"expected empty, got {sync2!r}")

        # Verify auto-ACK reached Alice through Repeater
        ack_push = alice.wait_push(lambda p: len(p) >= 9 and p[0] == PUSH_SEND_CONFIRMED, timeout=3.0)
        if ack_push is not None:
            got_tag, rtt_ms = struct.unpack_from("<II", ack_push, 1)
            if got_tag == ack_tag:
                rep.ok(f"{tag}:peer_data_ack_confirmed", f"ack_tag=0x{got_tag:08X} rtt={rtt_ms}ms")
            else:
                rep.fail(f"{tag}:peer_data_ack_confirmed", f"tag mismatch got=0x{got_tag:08X} exp=0x{ack_tag:08X}")
        else:
            rep.fail(f"{tag}:peer_data_ack_confirmed", "Alice did not receive PUSH_SEND_CONFIRMED (0x82)")

        # 2. Remote LoRa Admin Login + REQ_TYPE_MCRS (0x70) to Repeater
        alice.drain_pushes()
        lresp = alice.send_binary_cmd(bytes([CMD_SEND_LOGIN]) + relay.pub_key + b"meshcore")
        lpush = alice.wait_push(lambda p: len(p) >= 2 and p[0] == PUSH_LOGIN_SUCCESS, timeout=3.0) if lresp and lresp[0] == RESP_SENT else None
        if lpush is not None:
            rep.ok(f"{tag}:remote_lora_login", f"PUSH_LOGIN_SUCCESS ({len(lpush)}B) from Relay({r_arch})")
        else:
            rep.fail(f"{tag}:remote_lora_login", f"login failed: sent={lresp!r} push={lpush!r}")

        # Send CMD_SEND_BINARY_REQ (50): pub32 + REQ_TYPE_MCRS (0x70) + MCRS_SUB_INFO (0x00)
        bresp = alice.send_binary_cmd(bytes([CMD_SEND_BINARY_REQ]) + relay.pub_key + bytes([REQ_TYPE_MCRS, MCRS_SUB_INFO]))
        if bresp and bresp[0] == RESP_SENT:
            bpush = alice.wait_push(lambda p: len(p) >= 6 and p[0] == PUSH_BINARY_RESPONSE, timeout=3.0)
            if bpush is not None:
                # PUSH_BINARY_RESPONSE = [0x8C, reserved(1), tag(4), response_data...]
                # Per meshcore-protocol::mcrs::read_mcrs_info, LoRa reply MUST start with
                # SUB_INFO (0x00) with NO leading 0x70 opcode byte!
                rdata = bpush[6:]
                rmcrs = parse_mcrs_info_body(rdata)
                if rmcrs is not None and rmcrs.version >= 2 and rmcrs.role == 1:
                    bname = MCRS_BOARDS.get(rmcrs.board, str(rmcrs.board))
                    rep.ok(
                        f"{tag}:remote_lora_req_mcrs",
                        f"v{rmcrs.version} board={bname} role=repeater pver={rmcrs.product_version!r} caps=0x{rmcrs.caps:05X}",
                    )
                elif len(rdata) >= 2 and rdata[0] == RESP_MCRS and rdata[1] == MCRS_SUB_INFO:
                    rep.fail(
                        f"{tag}:remote_lora_req_mcrs",
                        f"extra leading 0x70 byte in LoRa REQ_TYPE_MCRS reply (breaks meshnet read_mcrs_info!): {rdata.hex()[:32]}",
                    )
                else:
                    rep.fail(f"{tag}:remote_lora_req_mcrs", f"bad remote MCRS payload: {rdata.hex()}")
            else:
                rep.fail(f"{tag}:remote_lora_req_mcrs", "no PUSH_BINARY_RESPONSE for remote LoRa REQ_TYPE_MCRS(0x70)")
        else:
            rep.fail(f"{tag}:remote_lora_req_mcrs", f"CMD_SEND_BINARY_REQ failed: {bresp!r}")

        # A second repeater is the destination, one hop beyond Relay. Its flood.max
        # limits forwarding, not requests addressed to itself. Virtual transport only.
        edge = emu.EmuNode(r_arch, "repeater", name="Edge")
        bus.add_node(edge)
        bus.set_link(relay.name, edge.name)
        try:
            edge.start()
            add_contact(alice, edge, 2)
            limit = edge.send_cli("set flood.max 1")
            start = len(bus.trace)
            alice.drain_pushes()
            sent = alice.send_binary_cmd(bytes([CMD_SEND_LOGIN]) + edge.pub_key + b"meshcore")
            reply = (alice.wait_push(lambda p: p[:1] == bytes([PUSH_LOGIN_SUCCESS]), timeout=3.0)
                     if sent and sent[0] == RESP_SENT else None)
            # A CLI round trip also drains the endpoint's synchronous RX/TX dispatch.
            readback = edge.send_cli("get flood.max")
            requests = [r for r in bus.trace[start:] if r["ptype"] == "ANON_REQ"]
            at_limit = any(r["src"] == relay.name and edge.name in r["dsts"] and
                           r["route"] == "FLOOD" and (r["path_len"] & 0x3f) == 1 for r in requests)
            forwarded = any(r["src"] == edge.name for r in requests)
            if "OK" in limit and "> 1" in readback and at_limit and reply and not forwarded:
                rep.ok(f"{tag}:flood_max_local_only", "1-hop addressed request reached Edge; reply received, original not retransmitted")
            else:
                rep.fail(f"{tag}:flood_max_local_only",
                         f"limit={readback!r}, reached hop 1={at_limit}, local reply={bool(reply)}, original forwarded={forwarded}")
        finally:
            edge.stop()
    finally:
        for n in (alice, relay, bob):
            n.stop()


def detect_serial_role(tr: SerialTransport) -> str:
    resp_q = tr.send_binary(bytes([CMD_DEVICE_QUERY, 0x03]), timeout=1.0)
    if resp_q and resp_q[0] == RESP_DEVICE_INFO:
        resp_b = tr.send_binary(bytes([CMD_GET_BATT_AND_STORAGE]), timeout=1.0)
        if resp_b and resp_b[0] == RESP_BATT_AND_STORAGE:
            return "companion"
    tr.send_raw(b"\r\n")
    time.sleep(0.15)
    ver = tr.send_cli("ver", timeout=1.5)
    if ver and ("ommesh" in ver.lower() or "meshcore" in ver.lower() or ">" in ver):
        return "repeater"
    if resp_q and resp_q[0] == RESP_DEVICE_INFO:
        return "companion"
    return "unknown"


def main():
    ap = argparse.ArgumentParser(description="MeshCore-RS End-to-End Protocol Conformance CLI")
    ap.add_argument("--emu", choices=("arm", "rv32", "xtensa", "all"), help="Run conformance against QEMU emulator(s)")
    ap.add_argument("--emu-mesh", action="store_true", help="Run full Tri-ISA Virtual LoRa Mesh conformance")
    ap.add_argument("--mesh-arches", default="arm,rv32,xtensa", help="Comma-separated 3 arches for --emu-mesh (Alice,Relay,Bob)")
    ap.add_argument("--tcp", help="Connect to running TCP bridge (host:port)")
    ap.add_argument("--port", action="append", default=[], help="Serial COM port (e.g. COM13 or 'auto')")
    ap.add_argument("--baud", type=int, default=115200, help="Serial baud rate (default 115200)")
    ap.add_argument("--role", choices=("auto", "companion", "repeater", "both"), default="both", help="Role(s) to test")
    ap.add_argument("--json-out", type=Path, help="Write JSON conformance report to path")
    args = ap.parse_args()

    if not args.emu and not args.emu_mesh and not args.tcp and not args.port:
        ap.error("Specify at least one target: --emu <arch|all>, --emu-mesh, --tcp <host:port>, or --port <COMx|auto>")

    rep = ConformanceReport()

    if args.emu:
        arches = ("arm", "rv32", "xtensa") if args.emu == "all" else (args.emu,)
        roles = ("companion", "repeater") if args.role in ("both", "auto") else (args.role,)
        for arch in arches:
            for role in roles:
                with emu.EmuNode(arch, role, name=f"conf-{role}-{arch}") as node:
                    tr = EmuTransport(node)
                    if role == "companion":
                        run_companion_conformance(tr, f"emu:{arch}:companion", rep)
                    else:
                        run_repeater_conformance(tr, f"emu:{arch}:repeater", rep)

    if args.emu_mesh:
        parts = [p.strip() for p in args.mesh_arches.split(",")]
        if len(parts) == 1:
            mesh_arches = (parts[0], parts[0], parts[0])
        elif len(parts) == 3:
            mesh_arches = (parts[0], parts[1], parts[2])
        else:
            ap.error("--mesh-arches must have 1 or 3 comma-separated architectures")
        run_emu_mesh_conformance(mesh_arches, rep)

    if args.tcp:
        host, port_s = args.tcp.rsplit(":", 1)
        tr = TcpTransport(host, int(port_s))
        try:
            role = args.role if args.role in ("companion", "repeater") else "companion"
            if role == "companion":
                run_companion_conformance(tr, f"tcp:{args.tcp}:companion", rep)
            else:
                run_repeater_conformance(tr, f"tcp:{args.tcp}:repeater", rep)
        finally:
            tr.close()

    if args.port:
        ports = []
        for p in args.port:
            if p.lower() == "auto":
                if serial is None:
                    rep.fail("usb:auto", "pyserial not installed")
                else:
                    auto_p = [c.device for c in serial.tools.list_ports.comports() if c.vid in KNOWN_VIDS]
                    if not auto_p:
                        rep.fail("usb:auto", "no known board serial ports detected")
                    ports.extend(auto_p)
            else:
                ports.append(p)
        for port in ports:
            try:
                tr = SerialTransport(port, args.baud)
            except Exception as e:
                rep.fail(f"usb:{port}:open", str(e))
                continue
            try:
                role = args.role if args.role in ("companion", "repeater") else detect_serial_role(tr)
                if role == "companion":
                    run_companion_conformance(tr, f"usb:{port}:companion", rep)
                elif role == "repeater":
                    run_repeater_conformance(tr, f"usb:{port}:repeater", rep)
                else:
                    rep.fail(f"usb:{port}:detect", "could not detect companion or repeater role")
            finally:
                tr.close()

    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps({"failed": rep.failed, "checks": rep.checks}, indent=2), encoding="utf-8")

    total = len(rep.checks)
    passed = total - rep.failed
    print(f"\n=== PROTOCOL CONFORMANCE SUMMARY: {passed}/{total} PASS, {rep.failed} FAIL ===")
    sys.exit(1 if rep.failed else 0)


if __name__ == "__main__":
    main()
