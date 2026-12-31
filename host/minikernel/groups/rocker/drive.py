# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The other ends of the wires, and QEMU's own view of the switches."""

import fcntl
import queue
import socket
import struct
import termios
import threading
import time

HOST = bytes.fromhex("020000000001")
EVERYONE = b"\xff" * 6
TYPE = b"\x88\xb5"  # for local experiments
HEADER = 16
# Where the frames of a filter test go, besides the port. test.c has the list.
FILTER = [bytes.fromhex(mac) for mac in (
    "0200000000aa", "5254001000ff", "01005e010203", "01005e010204")]


def size(number):
    """Of a numbered frame: 16 to 1514 bytes. test.c has the same."""
    return 16 + number * 397 % 1499


class Wire:
    """QEMU's stream backend: a big-endian length before each frame."""

    def __init__(self, guest, name):
        self.guest = guest
        self.sock = guest.connect(name)
        self.sock.settimeout(None)
        self.got = queue.Queue()
        threading.Thread(target=self._read, daemon=True).start()

    def _exactly(self, count):
        data = b""
        while len(data) < count:
            part = self.sock.recv(count - len(data))
            if not part:
                raise OSError("closed")
            data += part
        return data

    def _read(self):
        try:
            while True:
                self.got.put(self._exactly(struct.unpack(">I", self._exactly(4))[0]))
        except OSError:
            pass

    def send(self, frame):
        self.sock.sendall(struct.pack(">I", len(frame)) + frame)

    def flush(self):
        """Return when QEMU has given every frame to the switch."""
        end = time.monotonic() + 10
        while struct.unpack("i", fcntl.ioctl(self.sock, termios.TIOCOUTQ, b"\0" * 4))[0]:
            self.guest.require(time.monotonic() < end, "QEMU does not read the wire")
            time.sleep(0.001)
        self.guest.command("query-status")  # one more turn of its main loop

    def recv(self):
        try:
            return self.got.get(timeout=10)
        except queue.Empty:
            raise RuntimeError("no frame on the wire") from None

    def quiet(self, seconds=0.2):
        try:
            frame = self.got.get(timeout=seconds)
        except queue.Empty:
            return
        raise RuntimeError(f"an unexpected frame: {frame[:32].hex()}")


def drive(guest):
    wires = {name: Wire(guest, name) for name in "abc"}
    for wire in wires.values():
        wire.sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 20)

    def make(number, length, dst, src=HOST):
        body = guest.pattern(number, 0, length - HEADER)
        return dst + src + TYPE + struct.pack(">H", number) + body

    def table(what, switch, header):
        """The lines of QEMU's `info rocker-...' after the header."""
        lines = guest.monitor(f"info rocker-{what} {switch}").splitlines()
        guest.require(len(lines) >= header, f"no {what} of {switch}: {lines}")
        return lines[header:]

    while True:
        words = guest.request(r"(.*)", timeout=60)[1].split()
        what, args = words[0], words[1:]
        wire = wires.get(args[0]) if args else None

        if what == "sent":          # wire, first number, count, sender
            first, count, src = int(args[1]), int(args[2]), bytes.fromhex(args[3])
            for number in range(first, first + count):
                frame = wire.recv()
                want = make(number, size(number), HOST, src).ljust(60, b"\0")
                guest.require(frame == want, f"frame {number}, {len(want)} bytes: got "
                                             f"{len(frame)}: {frame[:32].hex()}...")
            if count > 1:
                guest.passed(f"{count} frames from number {first} on arrived on wire {args[0]}")
        elif what == "send":        # wire, first number, count, receiver
            first, count, dst = int(args[1]), int(args[2]), bytes.fromhex(args[3])
            for number in range(first, first + count):
                frame = bytearray(make(number, size(number), dst))
                if guest.variant == "corrupt" and number == 125:
                    frame[20] ^= 0x10
                wire.send(frame)
            wire.flush()
        elif what == "filter":      # wire, port's address
            own = bytes.fromhex(args[1])
            for number, dst in enumerate([own] + FILTER):
                wire.send(make(200 + number, 100, dst))
            tagged = make(205, 1514, own)
            wire.send(tagged[:12] + b"\x81\x00\x00\x2a" + tagged[12:])
            wire.send(make(206, 100, EVERYONE))
        elif what == "tags":        # wire, port's address
            for number, tag in ((210, 0x0000), (211, 0xe001), (212, 0x0ffe)):
                frame = make(number, 100, bytes.fromhex(args[1]))
                wire.send(frame[:12] + struct.pack(">HH", 0x8100, tag) + frame[12:])
        elif what == "large":       # wire, port's address
            for number, length in ((310, 1519), (311, 2049), (312, 9000), (313, 1518)):
                wire.send(make(number, length, bytes.fromhex(args[1])))
        elif what == "quiet":       # nothing has come out of any wire
            for each in wires.values():
                each.quiet()
        elif what == "link":        # QEMU's name of the port, on or off
            guest.require(not guest.monitor(f"set_link {args[0]} {args[1]}"), "set_link failed")
        elif what == "links":       # the same, for many changes that end with off
            for i in range(int(args[1])):
                guest.monitor(f"set_link {args[0]} {'off' if i % 2 == 0 else 'on'}")
        elif what == "ports":       # switch, for each port: - off, d no link, u up
            state = "".join({"up": "u", "down": "d", "!ena": "-"}[line.split()[1]]
                            for line in table("ports", args[0], 2))
            guest.require(state == args[1], f"ports of {args[0]}: {state}, not {args[1]}")
        elif what == "tables":      # switch, flows, groups
            flows = table("of-dpa-flows", args[0], 1)
            groups = table("of-dpa-groups", args[0], 1)
            guest.require([len(flows), len(groups)] == [int(args[1]), int(args[2])],
                          f"{len(flows)} flows and {len(groups)} groups in {args[0]}")
        elif what == "bye":
            guest.answer()
            return
        else:
            raise RuntimeError(f"unknown request {what}")
        guest.answer()
        if guest.variant == "corrupt" and what == "send":
            guest.wait_for("FAIL: rocker receive.*")
            return
