# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The other station on the wire: checks what is sent and sends frames."""

import socket

HOST = bytes.fromhex("020000000001")
FACTORY = bytes.fromhex("525400123460")
SPARE = bytes.fromhex("525400abcdef")       # the guest takes it for a while
OTHER = bytes.fromhex("525400123499")
JOINED = bytes.fromhex("01005e000102")
FOREIGN = bytes.fromhex("01005e00007b")
BROADCAST = b"\xff" * 6
TYPE = b"\x88\xb5"                          # IEEE: for local experiments


class Wire:
    """QEMU's stream netdev: each frame follows its length."""

    def __init__(self, guest):
        self.guest, self.sock = guest, guest.connect("net")

    def exactly(self, count):
        data = b""
        while len(data) < count:
            part = self.sock.recv(count - len(data))
            if not part:
                raise RuntimeError("QEMU closed the network")
            data += part
        return data

    def receive(self, timeout=5):
        self.sock.settimeout(timeout)
        size = int.from_bytes(self.exactly(4), "big")
        return self.exactly(size)

    def quiet(self):
        try:
            frame = self.receive(0.1)
        except socket.timeout:
            return
        raise RuntimeError(f"unexpected frame of {len(frame)} bytes: {frame[:32].hex()}")

    def frame(self, to, seed, size):
        return to + HOST + TYPE + self.guest.pattern(seed, 0, size - 14)

    def send(self, frame):
        self.sock.settimeout(5)
        self.sock.sendall(len(frame).to_bytes(4, "big") + frame)


def drive(guest):
    wire = Wire(guest)
    while True:
        words = guest.request("(.*)", 60)[1].split()
        what, args = words[0], [int(w) for w in words[1:]]
        if what == "sent":              # source (0: factory), seed, lengths
            source = SPARE if args[0] else FACTORY
            for i, size in enumerate(args[2:]):
                want = HOST + source + TYPE + guest.pattern(args[1] + i, 0, size - 14)
                want = want.ljust(60, b"\0")
                got = wire.receive()
                guest.require(got == want, f"frame {i}: {len(got)} bytes "
                              f"{got[:24].hex()}, not {len(want)} bytes {want[:24].hex()}")
            wire.quiet()
            guest.passed(f"{len(args) - 2} frames on the wire, all bytes as expected")
        elif what == "send":            # seed, lengths
            for i, size in enumerate(args[1:]):
                frame = bytearray(wire.frame(FACTORY, args[0] + i, size))
                if guest.variant == "corrupt" and i == 1:
                    frame[77] ^= 0x10
                wire.send(frame)
        elif what == "flood":           # seed, frames, length
            for i in range(args[1]):
                wire.send(wire.frame(FACTORY, args[0] + i, args[2]))
        elif what == "filter":          # seed; the last frame ends the round
            for i, to in enumerate((FACTORY, SPARE, OTHER, BROADCAST, JOINED, FOREIGN,
                                    BROADCAST)):
                wire.send(wire.frame(to, args[0] + i, 100))
        elif what == "silence":
            wire.quiet()
        elif what == "done":
            guest.answer()
            return
        else:
            raise RuntimeError(f"unknown request {what}")
        guest.answer()
        if guest.variant == "corrupt" and what == "send":
            guest.wait_for(r"FAIL: receive.*")
            return
