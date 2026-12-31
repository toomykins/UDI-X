# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The far end of the "wire" card: makes its frames and checks what it sends."""

import queue
import re
import struct
import threading
import time

GUEST = bytes.fromhex("52540081390b")
OTHER = bytes.fromhex("52540081390f")
HOST = bytes.fromhex("5254008139fe")
GROUP1 = bytes.fromhex("01005e000001")  # the one that the guest joins
GROUP2 = bytes.fromhex("333300000002")
FROM_GUEST = 0x8000


class Wire:
    """QEMU's stream netdev: each frame follows its length, 32 bits big-endian."""

    def __init__(self, guest):
        self.guest = guest
        self.sock = guest.connect("wire")
        self.sock.settimeout(None)
        self.frames = queue.Queue()
        threading.Thread(target=self._read, daemon=True).start()

    def _exactly(self, count):
        data = b""
        while len(data) < count:
            part = self.sock.recv(count - len(data))
            if not part:
                raise EOFError
            data += part
        return data

    def _read(self):
        try:
            while True:
                size, = struct.unpack(">I", self._exactly(4))
                self.frames.put(self._exactly(size))
        except (EOFError, OSError):
            pass

    def frame(self, seq, size, dst=GUEST, src=HOST):
        head = dst + src + b"\x88\xb5" + struct.pack(">H", seq)
        return head + self.guest.pattern(seq, 16, size - 16)

    def send(self, *frames):
        """In the background, as QEMU stops reading while the ring is full."""
        data = b"".join(struct.pack(">I", len(f)) + f for f in frames)

        def run():
            try:
                self.sock.sendall(data)
            except OSError:
                pass

        thread = threading.Thread(target=run, daemon=True)
        thread.start()
        return thread

    def expect(self, what, seq, size, padded=None):
        """The guest's next frame must have this number, length and content."""
        try:
            got = self.frames.get(timeout=10)
        except queue.Empty:
            raise RuntimeError(f"{what}: frame {seq} did not come") from None
        want = self.frame(seq | FROM_GUEST, size, HOST, GUEST)
        want += bytes((padded or size) - size)
        self.guest.require(got == want, f"{what}: frame {seq} of {size} bytes: got "
                           f"{len(got)} bytes, number {got[14:16].hex()}")

    def silent(self, what):
        self.guest.require(self.frames.empty(), f"{what}: unexpected frame")

    def drop(self):
        while not self.frames.empty():
            self.frames.get()


def random_sizes(state, count):
    """The same as rnd() in test.c."""
    for _ in range(count):
        state = (state * 1103515245 + 12345) & 0xFFFFFFFF
        yield 60 + (state >> 8) % 1455


def drive(guest):
    bar = int(guest.wait_for(r"pci 00:04\.0 10ec:8139 .* bar1 mem ([0-9a-f]+)\+100")[1], 16)
    wire = Wire(guest)

    guest.request("lengths")
    frames = [wire.frame(size, size) for size in range(60, 1515)]
    if guest.variant == "corrupt":
        bad = bytearray(frames[700 - 60])
        bad[321] ^= 0x10
        frames[700 - 60] = bytes(bad)
        wire.send(*frames)
        guest.answer()
        guest.wait_for(r"FAIL: lengths: .*")
        return
    wire.send(*frames)
    guest.answer()
    guest.request("lengths sent")
    for size in range(60, 1515):
        wire.expect("lengths", size, size)
    guest.passed("1455 frames from the guest, every length from 60 to 1514")
    guest.answer()

    guest.request("odd lengths")
    for i, size in enumerate((16, 17, 42, 59, 16)):
        wire.expect("odd lengths", 100 + i, size, 60)
    guest.passed("short frames arrive with 60 bytes, padded with zeros")
    wire.send(*(wire.frame(i + 1, size) for i, size in enumerate((42, 1518, 1519, 9000, 60))))
    guest.answer()

    guest.request("burst")
    wire.send(*(wire.frame(i, 1514) for i in range(64)))
    guest.answer()

    guest.request("duplex")
    wire.send(*(wire.frame(i, size) for i, size in enumerate(random_sizes(7, 600))))
    guest.answer()
    guest.request("duplex sent")
    for i, size in enumerate(random_sizes(8, 600)):
        wire.expect("duplex", i, size)
    guest.passed("600 frames from the guest during 600 to it")
    guest.answer()

    count = 0
    while True:
        request = guest.request("(.*)")[1]
        if request != "addresses":
            break
        wire.send(*(wire.frame(i, 100 + i, dst) for i, dst in enumerate(
            (GUEST, OTHER, b"\xff" * 6, GROUP1, GROUP2, GUEST))))
        guest.answer()
        count += 1
    guest.require(count == 6, f"{count} filter rounds")

    guest.require(request == "link down", request)
    guest.require(not guest.monitor("set_link wire off"), "set_link failed")
    guest.answer()
    guest.request("link up")
    wire.silent("link down")
    guest.require(not guest.monitor("set_link wire on"), "set_link failed")
    guest.answer()
    guest.request("link frames")
    for i in range(5):
        wire.expect("link", 200 + i, 300)
    guest.passed("five frames came after the link, none before")
    guest.answer()

    # Single exchanges, and frames that the guest damages or holds up itself.
    exchanges = 0
    while True:
        request = guest.request("(.*)")[1]
        if request == "flood":
            break
        if request == "late frame":  # UDI stands still: no answer
            wire.send(wire.frame(1, 60))
            continue
        guest.require(request == "exchange", request)
        wire.drop()
        guest.answer()
        got = wire.frames.get(timeout=20)
        seq, = struct.unpack(">H", got[14:16])
        # Good frames of the last test can still be on their way.
        while not 0xC000 <= seq < 0xF000 and got == wire.frame(seq, len(got), HOST, GUEST):
            got = wire.frames.get(timeout=20)
            seq, = struct.unpack(">H", got[14:16])
        guest.require(got == wire.frame(seq, 777, HOST, GUEST), "exchange: wrong frame")
        wire.send(wire.frame((seq & ~FROM_GUEST) + 1, 777))
        exchanges += 1
    guest.passed(f"{exchanges} exchanges, before and after each fault")

    stop = threading.Event()
    chunk = b"".join(struct.pack(">I", 1514) + wire.frame(i, 1514) for i in range(20))

    def flood():
        try:
            while not stop.is_set():
                wire.sock.sendall(chunk)
        except OSError:
            pass

    thread = threading.Thread(target=flood, daemon=True)
    thread.start()
    guest.answer()
    guest.request("unbound")
    # Command register (byte 3 of 0x34), interrupt mask (low half of 0x3c) and
    # write position (high half of 0x38), while frames keep coming.
    state = [guest.words(bar + at)[0] for at in (0x34, 0x3C, 0x38)]
    time.sleep(0.3)
    again = guest.words(bar + 0x38)[0]
    stop.set()
    guest.require(not state[0] >> 24 & 0x0C and not state[1] & 0xFFFF and state[2] == again,
                  f"after unbind: {[hex(v) for v in state]}, {again:#x}")
    guest.passed("receiver, transmitter and interrupts are off after unbind")
    guest.answer()
    guest.wait_for("PASS: user: still works .*")
