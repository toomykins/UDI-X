# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The host's half of draw.h. It keeps its own picture of the screen, compares
that with the screendumps, and reads the command FIFO from outside the guest."""

import re
import time

START = 16              # of the commands. The registers are in front of them
END = 0x10000
UPDATE = 1


class Screen:
    def __init__(self, guest, name, fifo):
        self.guest, self.name, self.fifo = guest, name, fifo
        self.width = self.height = 0
        self.frame = bytearray()
        self.wrong = self.last_rect = None

    # ---- DRAW: lines ----

    def mode(self, width, height):
        """A new picture, black where nothing is painted afterwards."""
        self.width, self.height = width, height
        self.frame = bytearray(width * height * 4)

    def rect(self, x, y, width, height, seed):
        row = width * 4
        data = self.guest.pattern(seed, 0, row * height)
        for n in range(height):
            at = ((y + n) * self.width + x) * 4
            self.frame[at:at + row] = data[n * row:(n + 1) * row]
        self.last_rect = [x, y, width, height]

    def mark(self, x, y):
        self.wrong = (x, y)

    # ---- HOST: lines about the picture ----

    def differences(self):
        """The screen against the picture: a size, or a list of pixels."""
        width, height, got = self.guest.screendump(self.name)
        if (width, height) != (self.width, self.height):
            return f"{width}x{height} instead of {self.width}x{self.height}"
        want = bytearray(width * height * 3)
        want[0::3], want[1::3], want[2::3] = (self.frame[n::4] for n in (2, 1, 0))
        if got == want:
            return []
        return [(i // 3 % width, i // 3 // width) for i in range(0, len(want), 3)
                if got[i:i + 3] != want[i:i + 3]]

    def expect(self, wanted, text):
        """The display refreshes on its own schedule: allow for five seconds."""
        end = time.monotonic() + 5
        while (found := self.differences()) != wanted:
            if time.monotonic() > end:
                if isinstance(found, list):
                    found = f"{len(found)} wrong pixels, first {found[:3]}"
                raise RuntimeError(f"{self.name}: {text}: {found}")
            time.sleep(0.05)
        self.guest.passed(f"{self.name}: {self.width}x{self.height}: {text}")

    def shows(self):
        self.expect([], "every pixel is right")

    def differs(self):
        self.expect([self.wrong], f"only pixel {self.wrong} is wrong")

    def blank(self):
        end = time.monotonic() + 5
        while any(self.guest.screendump(self.name)[2]):
            if time.monotonic() > end:
                raise RuntimeError(f"{self.name}: the screen is not black")
            time.sleep(0.05)
        self.guest.passed(f"{self.name}: the screen is black")

    def text(self):
        """The firmware's 80x25 text screen, with something on it."""
        width, height, pixels = self.guest.screendump(self.name)
        lit = len(pixels) - pixels.count(0)
        self.guest.require((width, height) == (720, 400) and 0 < lit < len(pixels) // 4,
                           f"{width}x{height}, {lit} bytes lit: no text screen")
        self.guest.passed(f"{self.name}: a VGA text screen")

    # ---- HOST: lines about the FIFO ----

    def offsets(self):
        """Where the driver writes and where the device reads next."""
        first, end, head, tail = self.guest.words(self.fifo, 4)
        self.guest.require((first, end) == (START, END), f"FIFO from {first:#x} to {end:#x}")
        self.guest.require(all(START <= at < end and at % 4 == 0 for at in (head, tail)),
                           f"FIFO offsets {head:#x} and {tail:#x}")
        return head, tail

    def updated(self):
        """The last command is an UPDATE of the last rectangle drawn."""
        head, _ = self.offsets()
        words = [self.guest.words(self.fifo + START + (head - START - 4 * k) % (END - START))[0]
                 for k in range(5, 0, -1)]
        want = [UPDATE, *self.last_rect]
        self.guest.require(words == want, f"last FIFO command {words}, expected {want}")
        self.guest.passed(f"the last command in the FIFO is an update of {self.last_rect}")

    def waiting(self):
        """Nobody has looked at the screen, so only a SYNC empties the FIFO."""
        head, tail = self.offsets()
        used = (head - tail) % (END - START)
        self.guest.require(used > 0 and used % 20 == 0, f"{used} bytes wait in the FIFO")
        self.guest.require(tail != START, "the driver has not made room in the FIFO")
        self.guest.passed(f"{used // 20} commands wait in the FIFO, at {tail:#x}")

    def empty(self):
        head, tail = self.offsets()
        self.guest.require(head == tail, f"FIFO offsets {head:#x} and {tail:#x}")
        self.guest.passed("the device has emptied the FIFO")


def drive(guest):
    line = guest.wait_for(r"pci 00:10\.0 15ad:0405 .* bar2 mem ([0-9a-f]+)\+10000.*")
    screen = Screen(guest, "svga", int(line[1], 16))
    drawing = {"mode": screen.mode, "rect": screen.rect, "wrong": screen.mark}
    asking = {"shows": screen.shows, "differs": screen.differs, "blank": screen.blank,
              "text": screen.text, "updated": screen.updated, "waiting": screen.waiting,
              "empty": screen.empty}
    while True:
        line = guest.wait_for(r"(DRAW|HOST): svga (\w+)([ \d]*)|MK GROUP RESULT.*", 60)
        if not line[1]:
            return
        kind, word, args = line.groups()
        if kind == "DRAW":
            drawing[word](*map(int, args.split()))
        else:
            asking[word]()
            guest.answer()
