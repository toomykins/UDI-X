# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The other end of each NIC's cable.

A QEMU stream socket carries whole Ethernet frames, each after its length in
four bytes, most significant first. test.c makes and checks the same frames.
"""

import re
import struct
import threading
import time

IDS = {"82544gc": "100c", "82545em": "100f", "e1000e": "10d3"}
NUMBER = {"82544gc": 1, "82545em": 2, "e1000e": 3}
HOST = bytes.fromhex("02554d4b0000")
DATA, ECHO = b"\x88\xb5", b"\x88\xb6"       # the IEEE's experimental types
MIN, MAX = 60, 1514
MISSED = 0x4010                             # the MPC register, which QEMU does not clear


class Peer:
    def __init__(self, guest, name):
        self.guest, self.name = guest, name
        self.mac = bytes([0x52, 0x54, 0, 0x4D, 0x45, NUMBER[name]])
        self.frames = []                    # received, in order, without echoes
        self.arrived = threading.Condition()
        self.sending = threading.Lock()
        self.stop = threading.Event()
        self.sock = guest.connect(name)
        self.sock.settimeout(None)
        self.stream = self.sock.makefile("rb")
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        try:
            while len(head := self.stream.read(4)) == 4:
                frame = self.stream.read(struct.unpack(">I", head)[0])
                if frame[12:14] == ECHO:
                    self.send(frame[6:12] + frame[:6] + frame[12:])
                    continue
                with self.arrived:
                    self.frames.append(frame)
                    self.arrived.notify()
        except OSError:
            pass                            # QEMU has gone

    def send(self, *frames):
        with self.sending:
            self.sock.sendall(b"".join(struct.pack(">I", len(f)) + f for f in frames))

    def frame(self, seed, size, to=None):
        """As the guest has to receive it."""
        return (to or self.mac) + HOST + DATA + self.guest.pattern(seed, 0, size - 14)

    def expect(self, seed, count, low, step):
        """The guest's next frames are these, complete and in order."""
        with self.arrived:
            self.arrived.wait_for(lambda: len(self.frames) >= count, 20)
            got, self.frames = self.frames[:count], self.frames[count:]
        self.guest.require(len(got) == count, f"{self.name}: {len(got)} of {count} frames")
        for k, frame in enumerate(got):
            size = length(k, low, step)
            want = (HOST + self.mac + DATA + self.guest.pattern(seed + k, 0, size))[:size]
            self.guest.require(len(frame) == max(size, MIN) or len(frame) == size,
                               f"{self.name}: frame {k} has {len(frame)} bytes, not {size}")
            self.guest.require(frame == want.ljust(len(frame), b"\0"),
                               f"{self.name}: frame {k} of {size} bytes has wrong contents")

    def flood(self):
        """Frames without end or answer. QEMU stops reading when the NIC is off."""
        self.stop.clear()
        batch = [self.frame(k, 200) for k in range(16)]

        def run():
            try:
                while not self.stop.is_set():
                    self.send(*batch)
            except OSError:
                pass

        threading.Thread(target=run, daemon=True).start()


def length(k, low, step):
    return low + k * step % (MAX + 1 - low)


def drive(guest):
    names = list(IDS) if guest.variant in ("", "badmac", "mixed") else [guest.variant]
    if guest.variant == "corrupt":
        names = ["82545em"]
    peers = {name: Peer(guest, name) for name in names}
    bars = {}
    for _ in names:                         # in slot order, as in IDS
        found = guest.wait_for(r"pci 00:\w\w\.0 8086:(\w+) .* bar0 mem ([0-9a-f]+)\+20000.*")
        bars[found[1]] = int(found[2], 16)

    while True:
        line = guest.wait_for(r"HOST: (.*)|FAIL: 82545em receive: .*|MK GROUP RESULT: .*",
                              timeout=60)
        if not line[1]:
            break
        verb, name, *args = line[1].split()
        peer = peers[name]
        args = [int(arg) for arg in args]
        if verb == "sent":
            peer.expect(*args)
            guest.passed(f"{name}: {args[1]} frames from the guest intact and in order")
            guest.answer()
        elif verb == "send":
            seed, first, end, low, step = args
            frames = [bytearray(peer.frame(seed + k, length(k, low, step)))
                      for k in range(first, end)]
            if guest.variant == "corrupt" and low == 1451 and not first:
                frames[5][700] ^= 0x10
            guest.answer()
            peer.send(*frames)
        elif verb == "burst":
            seed, count, low, step = args
            missed = guest.words(bars[IDS[name]] + MISSED)[0]
            guest.answer()
            peer.send(*(peer.frame(seed + k, length(k, low, step)) for k in range(count)))
        elif verb == "missed":
            count, got = args
            missed = guest.words(bars[IDS[name]] + MISSED)[0] - missed
            guest.require(got + missed == count,
                          f"{name}: {got} frames received and {missed} missed of {count}")
            # QEMU's e1000 drops what does not fit. Its e1000e keeps the sender waiting.
            guest.require((missed > 0) == (name != "e1000e"), f"{name}: {missed} frames missed")
            guest.passed(f"{name}: {got} frames received and {missed} missed of {count}")
            guest.answer()
        elif verb == "filter":
            guest.answer()
            peer.send(peer.frame(1, 100, bytes.fromhex("52540099aabb")),    # someone else
                      peer.frame(2, 100, bytes.fromhex("01005e000001")),    # multicast
                      peer.frame(3, 100, b"\xff" * 6),                      # broadcast
                      peer.frame(4, 1519),                                  # too long
                      peer.frame(5, 2100),                                  # longer than a buffer
                      peer.frame(6, 1518),                                  # with a VLAN tag
                      peer.frame(7, 100))
        elif verb == "each":                # of each: sees() has the same list
            guest.answer()
            to = [None, "52540099aabb", "01005e5a9c63", "01005e7ffffa", "ff" * 6, None]
            peer.send(*(peer.frame(100 + k, 100 + k, a and bytes.fromhex(a))
                        for k, a in enumerate(to)))
        elif verb == "link":
            guest.monitor(f"set_link nic-{name} {'on' if args[0] else 'off'}")
            guest.answer()
        elif verb == "silent":
            time.sleep(0.3)
            guest.require(not peer.frames, f"{name}: {len(peer.frames)} unexpected frames")
            guest.passed(f"{name}: no frame on the cable")
            guest.answer()
        elif verb == "flood":
            guest.answer()
            peer.flood()
        elif verb == "stopped":
            bar = bars[IDS[name]]
            rctl, tctl, ims = (guest.words(bar + at)[0] for at in (0x100, 0x400, 0xD0))
            guest.require((rctl & 2, tctl & 2, ims) == (0, 0, 0),
                          f"{name} still runs: RCTL {rctl:x}, TCTL {tctl:x}, IMS {ims:x}")
            peer.stop.set()
            guest.passed(f"{name}: receiver, transmitter and interrupts are off")
            guest.answer()
        else:
            raise RuntimeError(f"unknown request {line[1]!r}")
