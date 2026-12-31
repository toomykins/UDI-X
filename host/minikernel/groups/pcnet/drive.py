# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The other end of the cable of nic1 and nic2 (see test.c).

QEMU's stream netdev puts the length, 32 bits big-endian, before each frame.
"""

import socket
import time

OTHER = bytes.fromhex("525400999999")
GROUPS = [bytes.fromhex("01005e000001"), bytes.fromhex("01005e000002")]
ALL = b"\xff" * 6
MIN = 60


class Cable:
    def __init__(self, guest, n):
        self.guest, self.name = guest, f"nic{n}"
        self.sock = self._connect(f"net{n}")

    def _connect(self, name):
        """QEMU opens this kind of netdev in the background, perhaps not yet."""
        end = time.monotonic() + 10
        while True:
            try:
                return self.guest.connect(name)
            except (FileNotFoundError, ConnectionRefusedError):
                if time.monotonic() >= end:
                    raise
                time.sleep(0.05)

    def send(self, dst, seed, length, damage=0):
        frame = bytearray(dst + self.guest.pattern(seed, 6, length - 6))
        frame[-1] ^= damage
        self.sock.sendall(length.to_bytes(4, "big") + frame)

    def _bytes(self, count):
        data = b""
        while len(data) < count:
            part = self.sock.recv(count - len(data))
            self.guest.require(part, f"{self.name}: QEMU closed the connection")
            data += part
        return data

    def expect(self, seed, length):
        """The next frame is this one, padded with zeros."""
        got = self._bytes(int.from_bytes(self._bytes(4), "big"))
        want = self.guest.pattern(seed, 0, length).ljust(MIN, b"\0")
        self.guest.require(got == want, f"{self.name}: frame with seed {seed}: "
                           f"{len(got)} bytes, not the {len(want)} expected")

    def quiet(self):
        """No other frame arrives."""
        self.sock.settimeout(0.3)
        try:
            data = self.sock.recv(1)
        except socket.timeout:
            data = b""
        self.sock.settimeout(10)
        self.guest.require(not data, f"{self.name}: a frame too many")


def length(i):
    return 60 + i * 331 % 1455


def drive(guest):
    cables = {n: Cable(guest, n) for n in (1, 2)}
    for _ in cables:
        guest.event("NETDEV_STREAM_CONNECTED")
    # On a loaded host this alone can take longer than a request may.
    guest.wait_for("mk: UDI started in .*", 90)
    sent = 0
    while True:
        what, *args = guest.request(".*")[0].split()[1:]
        if what == "done":
            break
        n, dst, seed = int(args[0]), bytes.fromhex(args[1]), int(args[2])
        cable, rest = cables[n], args[3:]
        if what == "send":
            for i, size in enumerate(map(int, rest)):
                damage = guest.variant == "corrupt" and i == 1
                cable.send(dst, seed + i, size, damage)
        elif what == "many":
            for i in range(int(rest[0])):
                cable.send(dst, seed + i, 60)
        elif what == "filter":
            for i, to in enumerate([OTHER, *GROUPS, dst, ALL]):
                cable.send(to, seed + i, 60)
        elif what == "expect":
            for i, size in enumerate(map(int, rest)):
                cable.expect(seed + i, size)
                sent += 1
        elif what == "copies":
            for i in range(int(rest[0])):
                cable.expect(seed + i, 100)
                sent += 1
            cable.quiet()
        elif what == "swap":
            for i in range(int(rest[0])):
                cable.send(dst, seed + 50 + i, length(i))
            for i in range(int(rest[0])):
                cable.expect(seed + i, length(i))
                sent += 1
        elif what == "link":
            guest.monitor(f"set_link n{n} {rest[0]}")
        else:
            raise RuntimeError(f"unknown request {what}")
        guest.answer()
        if guest.variant == "corrupt":
            guest.wait_for("FAIL: nic1: .*")
            return
    for cable in cables.values():
        cable.quiet()
    guest.passed(f"{sent} frames from the guest as expected, no other ones")
    guest.answer()
