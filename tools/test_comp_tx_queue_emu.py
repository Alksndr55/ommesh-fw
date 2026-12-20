"""Tracked channel text from real framed command to radio TX on each CPU."""
import struct

from emu import EmuNode


def has_tx_queue_feature(info: bytes) -> bool:
    if not info or len(info) < 11 or info[:3] != bytes((0x70, 0, 4)):
        return False
    vlen = info[9]
    foff = 10 + vlen
    if foff >= len(info):
        return False
    fcnt = info[foff]
    for i in range(fcnt):
        p = foff + 1 + i * 2
        if p + 1 < len(info) and info[p] == 0x17 and info[p + 1] == 1:
            return True
    return False


for arch in ("arm", "rv32", "xtensa"):
    with EmuNode(arch, "companion", "QueueBench") as node:
        node.tick(1000, 1760000000)
        tx = []
        node.on_radio_tx = lambda _, pkt: tx.append(pkt)
        info = node.send_binary_cmd(bytes((0x70, 0)))
        assert info and has_tx_queue_feature(info)
        # Keep the older four-byte mailbox probe unsupported on every profile.
        assert node.send_binary_cmd(bytes((0x70, 9, 1, 0))) == bytes((1, 1))
        assert node.send_binary_cmd(bytes((0x70, 9, 1, 0, 0, 0, 0, 0))) == bytes((1, 6))
        key = struct.pack("<I", 0x11223344)
        cmd = bytes((0x70, 0x0A)) + key + bytes((3, 0, 0)) + struct.pack("<I", 1760000000) + b"hello"
        assert node.send_binary_cmd(cmd) == b"\0"
        query = bytes((0x70, 0x09, 1, 0)) + key
        assert node.send_binary_cmd(query) == query + bytes((2,))
        assert len(tx) == 1
        assert node.send_binary_cmd(cmd) == bytes((1, 6))
        assert len(tx) == 1
        print(f"{arch}: tracked wire v1 -> exactly one radio TX, terminal status, duplicate rejected")
