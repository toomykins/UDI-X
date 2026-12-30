# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The other end of the second adapter's wire."""

import fcntl
import struct
import termios
import time

HOST = bytes.fromhex("020000000001")
OTHER = bytes.fromhex("52540007b0ff")
SECOND = bytes.fromhex("0200000000aa")
GROUP_A = bytes.fromhex("01005e010203")
GROUP_B = bytes.fromhex("01005e010204")
EVERYONE = b"\xff" * 6
TYPE = b"\x88\xb5"  # for local experiments
HEADER = 16


class Wire:
    """QEMU's stream backend: a big-endian length before each frame."""

    def __init__(self, guest):
        self.guest = guest
        self.sock = guest.connect("wire")

    def send(self, frame):
        self.sock.sendall(struct.pack(">I", len(frame)) + frame)

    def flush(self):
        """Return when QEMU has given every frame to the device."""
        end = time.monotonic() + 10
        while struct.unpack("i", fcntl.ioctl(self.sock, termios.TIOCOUTQ, b"\0" * 4))[0]:
            self.guest.require(time.monotonic() < end, "QEMU does not read the wire")
            time.sleep(0.001)
        self.guest.command("query-status")  # one more turn of its main loop

    def _exactly(self, size):
        data = b""
        while len(data) < size:
            part = self.sock.recv(size - len(data))
            self.guest.require(part, "QEMU closed the wire")
            data += part
        return data

    def recv(self):
        return self._exactly(struct.unpack(">I", self._exactly(4))[0])

    def quiet(self, seconds=0.2):
        """Nothing arrives for a while."""
        self.sock.settimeout(seconds)
        try:
            return not self.sock.recv(1)
        except TimeoutError:
            return True
        finally:
            self.sock.settimeout(10)


def make(guest, number, size, dst, src=HOST):
    return dst + src + TYPE + struct.pack(">H", number) + guest.pattern(number, 0, size - HEADER)


def drive(guest):
    wire = Wire(guest)
    mac = bytes.fromhex(guest.request("own ([0-9a-f]{12})")[1])
    guest.answer()

    def check(first, count, sizes, src=mac):
        for k in range(count):
            size = sizes(k)
            frame, want = wire.recv(), make(guest, first + k, size, HOST, src)
            # the network layer may pad to the Ethernet minimum
            want += bytes(max(0, len(frame) - size)) if size < 60 and len(frame) == 60 else b""
            guest.require(frame == want, f"frame {first + k}, {size} bytes: got {len(frame)}: "
                                         f"{frame[:32].hex()}...")

    def ping(first=900):
        """A frame each way, to see that all is well again."""
        guest.request(f"ping {first}")
        check(first, 1, lambda k: 700)
        wire.send(make(guest, first + 1, 701, mac))
        guest.answer()

    guest.request("sent 40 from 0")
    check(0, 40, lambda k: 16 + k * 1498 // 39)
    guest.require(wire.quiet(), "more frames than the guest sent")
    guest.passed("40 frames of 16 to 1514 bytes arrived unchanged and in order")
    guest.answer()

    for k in range(90):
        if k % 30 == 0:
            guest.request("send 30 more")
        frame = make(guest, 100 + k, 60 + k * 1454 // 89, mac)
        if guest.variant == "corrupt" and k == 17:
            frame = frame[:200] + bytes([frame[200] ^ 0x10]) + frame[201:]
        wire.send(frame)
        if k % 30 == 29:
            guest.answer()
            if guest.variant == "corrupt":
                guest.wait_for("FAIL: vmxnet3 receive.*")
                return

    def link(state):
        guest.require(not guest.monitor(f"set_link nic1 {state}"), "set_link failed")

    def one_of_each():
        """A frame for each kind of address. The broadcast marks the end."""
        guest.request("one of each")
        for number, dst in enumerate((mac, SECOND, OTHER, GROUP_A, GROUP_B)):
            wire.send(make(guest, 200 + number, 100, dst))
        tagged = make(guest, 205, 1514, mac)
        wire.send(tagged[:12] + b"\x81\x00\x00\x2a" + tagged[12:])
        wire.send(make(guest, 206, 100, EVERYONE))
        guest.answer()

    for _ in range(9):
        one_of_each()
    guest.request("send from address 0200000000aa")
    check(300, 1, lambda k: 64, SECOND)
    guest.answer()
    one_of_each()

    # Frames that are too large for a buffer, then a good one.
    guest.request("bad frames")
    wire.send(make(guest, 310, 2049, mac))
    wire.send(make(guest, 311, 9000, mac))
    wire.send(make(guest, 312, 1600, mac))
    wire.send(make(guest, 313, 1514, mac))
    guest.answer()

    guest.request("flood 100 from 400")
    for k in range(100):
        wire.send(make(guest, 400 + k, 300, mac))
    wire.flush()
    guest.answer()
    ping(910)

    # What waits while the link is down arrives after it.
    guest.request("link down")
    link("off")
    guest.answer()
    guest.request("link up")
    guest.require(wire.quiet(), "a frame without a link")
    link("on")
    check(500, 3, lambda k: 200)
    guest.passed("three frames waited for the link")
    guest.answer()
    ping(920)

    guest.request("while disabled")
    wire.send(make(guest, 600, 100, mac))
    wire.flush()
    guest.answer()
    ping(930)
    one_of_each()
    one_of_each()

    ping(940)                           # without INTx

    for first in (950, 960, 970, 980):  # after each reset
        ping(first)

    guest.request("link down")
    link("off")
    guest.answer()
    guest.request("unbound")
    link("on")
    wire.send(make(guest, 700, 100, mac))
    wire.flush()
    guest.require(wire.quiet(), "a frame from an unbound driver")
    guest.passed("nothing on the wire after unbind")
    guest.answer()

