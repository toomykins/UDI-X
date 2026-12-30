# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The other end of the test NIC's cable."""

import queue
import threading

HOST = bytes.fromhex("02000000aa01")
NIC = bytes.fromhex("5254001b0082")
TYPE = b"\x88\xb5"
SIZES = (14, 15, 59, 60, 61, 64, 1513, 1514)
# Where the frames of a filter test go. test.c has the same list.
FILTER = [bytes.fromhex(mac) for mac in (
    "5254001b0082", "5254001b0099", "ffffffffffff", "01005e010203",
    "01005e445566", "020000008201")]


def size(number):
    return SIZES[number] if number < len(SIZES) else 14 + number * 397 % 1501


class Wire:
    """A stream netdev: every frame follows its length in four bytes."""

    def __init__(self, guest):
        self.sock = guest.connect("wire")
        self.sock.settimeout(None)
        self.pattern = guest.pattern
        self.got, self.out = queue.Queue(), queue.Queue()
        for work in (self._read, self._write):
            threading.Thread(target=work, daemon=True).start()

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
                self.got.put(self._exactly(int.from_bytes(self._exactly(4), "big")))
        except OSError:
            pass

    def _write(self):
        # In a thread, as the guest may take its time.
        try:
            while True:
                frame = self.out.get()
                self.sock.sendall(len(frame).to_bytes(4, "big") + frame)
        except OSError:
            pass

    def frame(self, number, dst=NIC, src=HOST):
        return dst + src + TYPE + self.pattern(number, 0, size(number) - 14)


def drive(guest):
    wire = Wire(guest)
    bar = int(guest.wait_for(r"pci 00:04\.0 8086:10c9 .*bar0 mem ([0-9a-f]+)\+20000.*")[1], 16)

    while True:
        words = guest.request(r"(.*)", timeout=60)[1].split()
        what, args = words[0], [int(word) for word in words[1:]]
        if what == "sent":
            first, count = args
            for number in range(first, first + count):
                try:
                    frame = wire.got.get(timeout=10)
                except queue.Empty:
                    raise RuntimeError(f"frame {number} did not arrive") from None
                want = wire.frame(number, HOST, NIC).ljust(60, b"\0")
                guest.require(frame == want, f"frame {number}: {len(frame)} bytes, "
                              f"{frame[:24].hex()}..., not {len(want)}")
            guest.passed(f"{count} frames from number {first} on arrived in order")
        elif what == "send":
            first, count = args
            for number in range(first, first + count):
                frame = bytearray(wire.frame(number))
                if guest.variant == "corrupt" and number == 25:
                    frame[14] ^= 0x10
                wire.out.put(bytes(frame))
        elif what == "filter":
            for number, dst in enumerate(FILTER + [b"\xff" * 6]):
                wire.out.put(dst + HOST + TYPE + bytes([number]) * 50)
        elif what == "long":
            for length in (1519, 1600, 2048, 9000):
                wire.out.put((NIC + HOST + TYPE).ljust(length, b"\x11"))
            wire.out.put((NIC + HOST + b"\x81\x00\x00\x05" + TYPE).ljust(1518, b"\x22"))
            wire.out.put((NIC + HOST + TYPE).ljust(100, b"\x33"))
        elif what in ("down", "up"):
            reply = guest.monitor(f"set_link nic {'on' if what == 'up' else 'off'}")
            guest.require(not reply, f"set_link: {reply}")
        elif what == "off":
            # behind the driver's back: RCTL, TCTL, IMS and both ring addresses
            rctl, tctl, *rest = (guest.words(bar + at)[0]
                                 for at in (0x100, 0x400, 0xD0, 0xC000, 0xE000))
            guest.require(not (rctl & 2 or tctl & 2 or any(rest)),
                          f"still on: {rctl:x} {tctl:x} {rest}")
            guest.passed("the chip is off")
        elif what == "bye":
            guest.require(wire.got.empty(), "more frames than the guest sent")
            guest.answer()
            return
        else:
            raise RuntimeError(f"unknown request {what}")
        guest.answer()
        if guest.variant == "corrupt" and what == "send" and first + count > 25:
            guest.wait_for("FAIL: igb receive: .*")
            return
