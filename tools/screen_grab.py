#!/usr/bin/env python3
"""Remote live screen & UI state inspector for ommesh-fw (USB / Wi-Fi TCP :5000 / BLE).

Examples:
    python tools/screen_grab.py --port COM13
    python tools/screen_grab.py --port COM13 --native --out t096_screen.png
    python tools/screen_grab.py --tcp 10.10.55.103:5000 --watch
    python tools/screen_grab.py --tcp 10.10.55.103:5000 --clear
    python tools/screen_grab.py --ble C9:A9:11:AF:7F:3C --next
"""
import argparse
import asyncio
import socket
import struct
import sys
import time
import zlib

MCEP_OPCODE = 0x70
MCEP_SUB_SCREEN = 0x05

OTA_STATE_NAMES = {
    0: "idle",
    1: "rx",
    2: "verify",
    3: "ready",
    4: "ERR",
    5: "prompt",
}

OTA_ERR_NAMES = {
    0: "ok", 1: "no_target", 2: "too_large", 3: "bad_params",
    4: "no_session", 5: "flash_err", 6: "incomplete", 7: "hash_mismatch",
    8: "bad_image", 9: "base_mismatch", 10: "unsigned", 11: "untrusted",
    12: "wrong_target", 13: "downgrade", 14: "bad_manifest", 15: "not_owner",
    16: "no_root", 17: "installed", 18: "no_rb_space", 19: "busy",
}

UI_MODE_NAMES = {0: "auto", 1: "man", 2: "off"}

SURF_GEOM = {
    0: (128, 64, 128, "oled_1bit"),
    1: (160, 80, 320, "rgb565"),
    2: (240, 135, 480, "rgb565"),
    3: (200, 200, 25, "epd_1bit"),
    4: (250, 122, 32, "epd_1bit"),
    5: (320, 240, 640, "rgb565"),
}


class SerialLink:
    @staticmethod
    def _norm_port(path: str) -> str:
        import os
        p = path.strip()
        if p.startswith("\\\\.\\"):
            p = p[4:]
        if os.name == "nt":
            return p.upper()
        try:
            p = os.path.realpath(p)
        except OSError:
            pass
        if p.startswith("/dev/tty."):
            p = "/dev/cu." + p[len("/dev/tty."):]
        return p

    def __init__(self, port: str, baud: int = 115200):
        import serial
        import serial.tools.list_ports
        want = self._norm_port(port)
        port_vid = None
        for p in serial.tools.list_ports.comports():
            if self._norm_port(p.device) == want:
                port_vid = p.vid
                break
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = baud
        self.ser.timeout = 0.2
        # Native nRF52840 USB CDC needs DTR=True; Espressif USB-Serial/JTAG (0x303A)
        # & UART bridges keep DTR=False, RTS=False so opening never reboots the board.
        self.ser.dtr = port_vid in (0x239A, 0x1915)
        self.ser.rts = False
        self.ser.open()
        time.sleep(0.15)
        self.ser.read_all()

    def xfer(self, payload: bytes, timeout: float = 2.0) -> bytes:
        self.ser.reset_input_buffer()
        self.ser.write(b"<" + struct.pack("<H", len(payload)) + payload)
        self.ser.flush()
        t0 = time.time()
        buf = bytearray()
        while time.time() - t0 < timeout:
            c = self.ser.read(512)
            if c:
                buf += c
            while len(buf) >= 3:
                idx = buf.find(b">")
                if idx < 0:
                    buf.clear()
                    break
                if idx > 0:
                    del buf[:idx]
                if len(buf) < 3:
                    break
                fl = struct.unpack_from("<H", buf, 1)[0]
                if len(buf) < 3 + fl:
                    break
                fr = bytes(buf[3 : 3 + fl])
                del buf[: 3 + fl]
                if fr and fr[0] == MCEP_OPCODE and len(fr) >= 2 and fr[1] == MCEP_SUB_SCREEN:
                    return fr
            time.sleep(0.005)
        raise TimeoutError("Serial timeout waiting for MCEP_SUB_SCREEN reply")

    def close(self):
        self.ser.close()


class TcpLink:
    def __init__(self, host_port: str):
        if ":" in host_port:
            host, p = host_port.rsplit(":", 1)
            port = int(p)
        else:
            host, port = host_port, 5000
        self.sock = socket.create_connection((host, port), timeout=5.0)
        self.sock.settimeout(3.0)
        self.buf = bytearray()

    def xfer(self, payload: bytes, timeout: float = 3.0) -> bytes:
        self.sock.sendall(b"<" + struct.pack("<H", len(payload)) + payload)
        t0 = time.time()
        while time.time() - t0 < timeout:
            while len(self.buf) >= 3:
                idx = self.buf.find(b">")
                if idx < 0:
                    self.buf.clear()
                    break
                if idx > 0:
                    del self.buf[:idx]
                if len(self.buf) < 3:
                    break
                fl = struct.unpack_from("<H", self.buf, 1)[0]
                if len(self.buf) < 3 + fl:
                    break
                fr = bytes(self.buf[3 : 3 + fl])
                del self.buf[: 3 + fl]
                if fr and fr[0] == MCEP_OPCODE and len(fr) >= 2 and fr[1] == MCEP_SUB_SCREEN:
                    return fr
            chunk = self.sock.recv(1024)
            if not chunk:
                raise EOFError("TCP closed")
            self.buf += chunk
        raise TimeoutError("TCP timeout waiting for MCEP_SUB_SCREEN reply")

    def close(self):
        self.sock.close()


class BleLink:
    RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
    TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

    def __init__(self, target: str):
        self.loop = asyncio.new_event_loop()
        self.q = asyncio.Queue()
        self.client = self.loop.run_until_complete(self._connect(target))

    async def _connect(self, target: str):
        from bleak import BleakClient, BleakScanner
        addr = target
        if ":" not in target:
            devs = await BleakScanner.discover(timeout=5.0, return_adv=True)
            for a, (d, adv) in devs.items():
                nm = d.name or adv.local_name or ""
                if target.lower() in nm.lower():
                    addr = a
                    break
        c = BleakClient(addr, timeout=15.0)
        await c.connect()
        await c.start_notify(self.TX_UUID, lambda _, d: self.q.put_nowait(bytes(d)))
        await asyncio.sleep(0.2)
        return c

    def xfer(self, payload: bytes, timeout: float = 4.0) -> bytes:
        async def _go():
            while not self.q.empty():
                self.q.get_nowait()
            await self.client.write_gatt_char(self.RX_UUID, payload, response=False)
            t0 = time.time()
            while time.time() - t0 < timeout:
                fr = await asyncio.wait_for(self.q.get(), timeout=timeout - (time.time() - t0))
                if fr and fr[0] == MCEP_OPCODE and len(fr) >= 2 and fr[1] == MCEP_SUB_SCREEN:
                    return fr
            raise TimeoutError("BLE timeout")
        return self.loop.run_until_complete(_go())

    def close(self):
        self.loop.run_until_complete(self.client.disconnect())
        self.loop.close()


def parse_meta(fr: bytes) -> dict:
    assert len(fr) >= 25 and fr[2] == 0, f"Unexpected meta frame: {fr.hex()}"
    tlen = fr[24]
    title = fr[25 : 25 + tlen].decode("utf-8", errors="replace")
    return {
        "screen_on": bool(fr[3]),
        "ui_mode": UI_MODE_NAMES.get(fr[4], str(fr[4])),
        "page": fr[5],
        "page_cnt": fr[6],
        "ota_state": fr[7],
        "ota_err": fr[8],
        "native_mode": fr[9],
        "native_w": struct.unpack_from("<H", fr, 10)[0],
        "native_h": struct.unpack_from("<H", fr, 12)[0],
        "ota_chk": fr[14],
        "pin_act": bool(fr[15] & 1),
        "is_comp": bool(fr[15] & 2),
        "ota_done": struct.unpack_from("<I", fr, 16)[0],
        "ota_total": struct.unpack_from("<I", fr, 20)[0],
        "title": title,
    }


def format_meta_line(m: dict) -> str:
    pg = {0x80: "OTA", 0x81: "OTA_PROMPT", 0x82: "BLE_PIN"}.get(m["page"], f"{m['page']}/{m['page_cnt']}")
    ota = OTA_STATE_NAMES.get(m["ota_state"], str(m["ota_state"]))
    if m["ota_state"] == 4 or m["ota_err"]:
        ota += f"({m['ota_err']}:{OTA_ERR_NAMES.get(m['ota_err'], 'err')})"
    if m["ota_total"]:
        ota += f" {m['ota_done']}/{m['ota_total']}"
    role = "Companion" if m["is_comp"] else "Repeater"
    return (
        f"[{role}] screen={'ON' if m['screen_on'] else 'OFF'} page={pg} ({m['title']}) "
        f"mode={m['ui_mode']} ota={ota} native={m['native_w']}x{m['native_h']}(m{m['native_mode']})"
    )


def grab_surface(link, mode: int) -> tuple[int, int, str, bytes]:
    w, h, stride, fmt = SURF_GEOM[mode]
    if mode == 0:
        out = bytearray()
        off = 0
        while off < 1024:
            req = struct.pack("<BBBBBBHB", MCEP_OPCODE, MCEP_SUB_SCREEN, 1, 0, 0, 64, off, 192)
            rsp = link.xfer(req)
            n = rsp[6]
            if n == 0:
                break
            out += rsp[8 : 8 + n]
            off += n
        return w, h, fmt, bytes(out[:1024]).ljust(1024, b"\x00")

    rows_per_band = max(1, min(8 if fmt == "epd_1bit" else 2, 1024 // stride))
    img = bytearray()
    y = 0
    while y < h:
        rows = min(rows_per_band, h - y)
        band_len = rows * stride
        off = 0
        while off < band_len:
            req = struct.pack("<BBBBBBHB", MCEP_OPCODE, MCEP_SUB_SCREEN, 1, mode, y, rows, off, 192)
            rsp = link.xfer(req)
            n = rsp[6]
            if n == 0:
                break
            img += rsp[8 : 8 + n]
            off += n
        y += rows
    return w, h, fmt, bytes(img)


def to_rgb_pixels(w: int, h: int, fmt: str, raw: bytes) -> list[tuple[int, int, int]]:
    px = [(0, 0, 0)] * (w * h)
    if fmt == "oled_1bit":
        for y in range(h):
            page = y >> 3
            bit = 1 << (y & 7)
            for x in range(w):
                on = (raw[page * w + x] & bit) != 0
                px[y * w + x] = (230, 245, 255) if on else (10, 14, 20)
    elif fmt == "epd_1bit":
        stride = (w + 7) // 8
        for y in range(h):
            for x in range(w):
                b = raw[y * stride + (x >> 3)]
                white = (b & (0x80 >> (x & 7))) != 0
                px[y * w + x] = (242, 242, 236) if white else (18, 20, 24)
    elif fmt == "rgb565":
        for i in range(w * h):
            v = struct.unpack_from(">H", raw, i * 2)[0]
            r = ((v >> 11) & 0x1F) * 255 // 31
            g = ((v >> 5) & 0x3F) * 255 // 63
            b = (v & 0x1F) * 255 // 31
            px[i] = (r, g, b)
    return px


def render_braille(w: int, h: int, fmt: str, px: list[tuple[int, int, int]]) -> str:
    # Braille 2x4 cells: crisp terminal preview (invert EPD so ink is lit)
    inv = fmt == "epd_1bit"
    lines = ["+" + "-" * ((w + 1) // 2) + "+"]
    dot_bits = (
        (0, 0, 0x01), (0, 1, 0x02), (0, 2, 0x04), (1, 0, 0x08),
        (1, 1, 0x10), (1, 2, 0x20), (0, 3, 0x40), (1, 3, 0x80),
    )
    for y in range(0, h, 4):
        row = ["|"]
        for x in range(0, w, 2):
            mask = 0
            for dx, dy, bit in dot_bits:
                xx, yy = x + dx, y + dy
                if xx < w and yy < h:
                    r, g, b = px[yy * w + xx]
                    lum = (r * 3 + g * 6 + b) // 10
                    lit = (lum < 128) if inv else (lum > 70)
                    if lit:
                        mask |= bit
            row.append(chr(0x2800 | mask))
        row.append("|")
        lines.append("".join(row))
    lines.append("+" + "-" * ((w + 1) // 2) + "+")
    return "\n".join(lines)


def write_png(path: str, w: int, h: int, px: list[tuple[int, int, int]], scale: int = 3):
    sw, sh = w * scale, h * scale
    raw = bytearray()
    for y in range(sh):
        raw.append(0)
        sy = y // scale
        for x in range(sw):
            r, g, b = px[sy * w + (x // scale)]
            raw.extend((r, g, b))

    def chunk(tag: bytes, data: bytes) -> bytes:
        crc = zlib.crc32(tag + data) & 0xFFFFFFFF
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", crc)

    ihdr = struct.pack(">IIBBBBB", sw, sh, 8, 2, 0, 0, 0)
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(bytes(raw), 6)) + chunk(b"IEND", b"")
    with open(path, "wb") as f:
        f.write(png)


def main():
    ap = argparse.ArgumentParser(description="Live screen & UI state inspector for ommesh-fw")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--port", help="USB serial COM port (e.g. COM13)")
    g.add_argument("--tcp", help="Wi-Fi TCP host[:port] (e.g. 10.10.55.103:5000)")
    g.add_argument("--ble", help="BLE MAC address or name substring")
    ap.add_argument("--native", action="store_true", help="Capture native display surface (RGB565/EPD) instead of fast 128x64")
    ap.add_argument("--meta-only", action="store_true", help="Print UI state metadata only (no pixels)")
    ap.add_argument("--out", help="Save PNG screenshot to path")
    ap.add_argument("--scale", type=int, default=3, help="PNG integer upscale factor (default 3)")
    ap.add_argument("--watch", action="store_true", help="Continuously refresh screen in terminal")
    ap.add_argument("--interval", type=float, default=1.0, help="Watch interval in seconds")
    ap.add_argument("--wake", action="store_true", help="Wake display before capture")
    ap.add_argument("--next", action="store_true", help="Advance to next UI page")
    ap.add_argument("--prev", action="store_true", help="Go to previous UI page")
    ap.add_argument("--clear", action="store_true", help="Clear OTA error/overlay")
    ap.add_argument("--page", type=int, default=None, help="Jump to specific UI page index")
    args = ap.parse_args()

    if args.port:
        link = SerialLink(args.port)
    elif args.tcp:
        link = TcpLink(args.tcp)
    else:
        link = BleLink(args.ble)

    try:
        # Optional remote control action first
        if args.clear:
            link.xfer(bytes([MCEP_OPCODE, MCEP_SUB_SCREEN, 3, 3, 0]))
        if args.wake:
            link.xfer(bytes([MCEP_OPCODE, MCEP_SUB_SCREEN, 3, 0, 0]))
        if args.next:
            link.xfer(bytes([MCEP_OPCODE, MCEP_SUB_SCREEN, 3, 1, 0]))
        if args.prev:
            link.xfer(bytes([MCEP_OPCODE, MCEP_SUB_SCREEN, 3, 2, 0]))
        if args.page is not None:
            link.xfer(bytes([MCEP_OPCODE, MCEP_SUB_SCREEN, 3, 4, args.page & 0xFF]))

        while True:
            meta = parse_meta(link.xfer(bytes([MCEP_OPCODE, MCEP_SUB_SCREEN])))
            hdr = format_meta_line(meta)
            if args.watch:
                sys.stdout.write("\x1b[2J\x1b[H")
            print(hdr, flush=True)
            if not args.meta_only:
                mode = meta["native_mode"] if args.native else 0
                w, h, fmt, raw = grab_surface(link, mode)
                px = to_rgb_pixels(w, h, fmt, raw)
                print(render_braille(w, h, fmt, px), flush=True)
                if args.out:
                    write_png(args.out, w, h, px, scale=args.scale)
                    print(f"Saved {args.out} ({w*args.scale}x{h*args.scale})", flush=True)
            if not args.watch:
                break
            time.sleep(args.interval)
    finally:
        link.close()


if __name__ == "__main__":
    main()
