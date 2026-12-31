# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The far end of the "wire" card for nictest.c: makes its frames and checks
what it sends."""

import queue
import struct
import threading
import time

GROUP1 = bytes.fromhex("01005e000001")  # the one that the guest joins
GROUP2 = bytes.fromhex("333300000002")
FROM_GUEST = 0x8000
DUPLEX = 608
LENGTHS = range(60, 1515)


class Wire:
    """QEMU's stream netdev: each frame follows its length, 32 bits big-endian."""

    def __init__(self, guest, card, host, batch=32):
        self.batch = batch  # nic_batch in nictest.h
        self.guest, self.card, self.host = guest, bytes.fromhex(card), bytes.fromhex(host)
        self.other = self.card[:5] + b"\x77"
        self.sock = self._connect()
        self.sock.settimeout(None)
        self.frames = queue.Queue()
        threading.Thread(target=self._read, daemon=True).start()

    def _connect(self):
        # A stream netdev starts to listen in a thread, maybe after the guest runs.
        end = time.monotonic() + 10
        while True:
            try:
                return self.guest.connect("wire")
            except (FileNotFoundError, ConnectionRefusedError):
                if time.monotonic() > end:
                    raise
                time.sleep(0.02)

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

    def frame(self, seq, size, dst=None, src=None):
        head = (dst or self.card) + (src or self.host) + b"\x88\xb5" + struct.pack(">H", seq)
        return head + self.guest.pattern(seq, 16, size - 16)

    def send(self, *frames):
        """In the background, as QEMU stops reading while a card holds a frame."""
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
        want = self.frame(seq | FROM_GUEST, size, self.host, self.card)
        want += bytes((padded or size) - size)
        self.guest.require(got == want, f"{what}: frame {seq} of {size} bytes: got "
                           f"{len(got)} bytes, number {got[14:16].hex()}")

    def drop(self):
        while not self.frames.empty():
            self.frames.get()

    # ---- the host's half of nictest.c ----

    def lengths(self):
        """False after the corrupt variant, which ends with the first damage."""
        guest = self.guest
        for start in range(LENGTHS.start, LENGTHS.stop, self.batch):
            guest.request("lengths")
            frames = [self.frame(size, size)
                      for size in range(start, min(start + self.batch, LENGTHS.stop))]
            corrupt = guest.variant == "corrupt" and start <= 700 < start + self.batch
            if corrupt:
                bad = bytearray(frames[700 - start])
                bad[321] ^= 0x10
                frames[700 - start] = bytes(bad)
            self.send(*frames)
            guest.answer()
            if corrupt:
                guest.wait_for(r"FAIL: lengths: .*")
                return False
        guest.request("lengths sent")
        for size in LENGTHS:
            self.expect("lengths", size, size)
        guest.passed("1455 frames from the guest, every length from 60 to 1514")
        guest.answer()
        return True

    def duplex(self):
        guest = self.guest

        def sizes(state):               # rnd() in nictest.c
            while True:
                state = (state * 1103515245 + 12345) & 0xFFFFFFFF
                yield 60 + (state >> 8) % 1455

        size = sizes(7)
        for start in range(0, DUPLEX, self.batch):
            guest.request("duplex")
            self.send(*(self.frame(start + i, next(size)) for i in range(self.batch)))
            guest.answer()
        guest.request("duplex sent")
        size = sizes(8)
        for i in range(DUPLEX):
            self.expect("duplex", i, next(size))
        guest.passed("608 frames from the guest during 608 to it")
        guest.answer()

    def filters(self, rounds):
        """One frame to each kind of address, as often as the guest asks. Returns
        the first other request, which is not answered yet."""
        count = 0
        while (request := self.guest.request("(.*)")[1]) == "addresses":
            self.send(*(self.frame(i, 100 + i, dst) for i, dst in enumerate(
                (self.card, self.other, b"\xff" * 6, GROUP1, GROUP2, self.card))))
            self.guest.answer()
            count += 1
        self.guest.require(count == rounds, f"{count} filter rounds")
        return request

    def exchange(self):
        """Answer "exchange": the guest sends number n and gets n + 1 back."""
        self.drop()
        self.guest.answer()
        got = self.frames.get(timeout=20)
        seq, = struct.unpack(">H", got[14:16])
        # Good frames of the last test can still be on their way.
        while not 0xC000 <= seq < 0xF000 and got == self.frame(seq, len(got), self.host, self.card):
            got = self.frames.get(timeout=20)
            seq, = struct.unpack(">H", got[14:16])
        self.guest.require(got == self.frame(seq, 777, self.host, self.card),
                           "exchange: wrong frame")
        self.send(self.frame((seq & ~FROM_GUEST) + 1, 777))

    def faults(self, request):
        """The guest's faults, resets and reloads, up to the flood. The caller
        answers that."""
        exchanges = 0
        while request != "flood":
            if request == "one frame":
                # UDI stands still in the guest: no answer.
                self.send(self.frame(1, 60))
            else:
                self.guest.require(request == "exchange", request)
                self.exchange()
                exchanges += 1
            request = self.guest.request("(.*)")[1]
        self.guest.passed(f"{exchanges} exchanges, before and after each fault")

    def flood(self):
        """Frames without end. Set the returned event to stop."""
        stop = threading.Event()
        chunk = b"".join(struct.pack(">I", 1514) + self.frame(i, 1514) for i in range(20))

        def run():
            try:
                while not stop.is_set():
                    self.sock.sendall(chunk)
            except OSError:
                pass

        threading.Thread(target=run, daemon=True).start()
        return stop
