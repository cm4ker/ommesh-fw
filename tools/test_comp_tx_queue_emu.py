"""Tracked channel text from real framed command to radio TX on each CPU."""
import struct

from emu import EmuNode

for arch in ("arm", "rv32", "xtensa"):
    with EmuNode(arch, "companion", "QueueBench") as node:
        node.tick(1000, 1760000000)
        tx = []
        node.on_radio_tx = lambda _, pkt: tx.append(pkt)
        info = node.send_binary_cmd(bytes((0x70, 0)))
        assert info and (int.from_bytes(info[9:13], "little") & (1 << 25))
        key = struct.pack("<I", 0x11223344)
        cmd = bytes((0x70, 0x0A)) + key + bytes((3, 0, 0)) + struct.pack("<I", 1760000000) + b"hello"
        assert node.send_binary_cmd(cmd) == b"\0"
        query = bytes((0x70, 0x09, 1, 0)) + key
        assert node.send_binary_cmd(query) == query + bytes((2,))
        assert len(tx) == 1
        assert node.send_binary_cmd(cmd) == bytes((1, 6))
        assert len(tx) == 1
        print(f"{arch}: tracked wire v1 -> exactly one radio TX, terminal status, duplicate rejected")
