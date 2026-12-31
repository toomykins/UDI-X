# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The host's half of the cirrus test: its own video memory and its own scanout.

The guest prints "DRAW: ..." for whatever should now be in the memory or on the
screen, and asks with "HOST: ...". Every answer compares all pixels of a
screendump, or all of the device's memory, with what is computed here.
"""

from array import array
import sys
import time

PERIOD = 65521      # of the test data: prime, so no two lines or banks are alike


def rgb(line, size):
    """A line of little-endian XRGB8888 or RGB565 as QEMU writes it to a PPM file."""
    out = bytearray(len(line) // size * 3)
    if size == 4:
        out[0::3], out[1::3], out[2::3] = line[2::4], line[1::4], line[0::4]
        return out
    words = array("H", bytes(line))
    if sys.byteorder == "big":
        words.byteswap()
    out[0::3] = bytes(p >> 8 & 0xF8 | p >> 13 for p in words)
    out[1::3] = bytes(p >> 3 & 0xFC | p >> 9 & 3 for p in words)
    out[2::3] = bytes(p << 3 & 0xF8 | p >> 2 & 7 for p in words)
    return out


class Card:
    def __init__(self, guest):
        self.guest = guest
        self.base = 0
        self.memory = bytearray()
        self.start = self.width = self.height = self.size = self.pitch = 0
        self.wrong = None
        self.tiles = {}

    def data(self, seed, count):
        """The guest's test data: PERIOD bytes of its pattern, repeated."""
        tile = self.tiles.setdefault(seed, self.guest.pattern(seed, 0, PERIOD))
        return (tile * (count // PERIOD + 1))[:count]

    # ---- DRAW ----

    def card(self, base, size):
        self.base, self.memory = base, bytearray(size)

    def fill(self, seed):
        self.memory[:] = self.data(seed, len(self.memory))

    def mode(self, width, height, size, pitch, start):
        self.width, self.height, self.size, self.pitch = width, height, size, pitch
        self.start = start

    def flip(self, start):
        self.start = start

    def rect(self, x, y, width, height, seed, skip):
        """Rows of data(seed) from byte skip on, at x, y of the screen."""
        row = width * self.size
        data = self.data(seed, skip + row * height)[skip:]
        for n in range(height):
            at = self.start + (y + n) * self.pitch + x * self.size
            self.memory[at:at + row] = data[n * row:(n + 1) * row]

    def mark(self, x, y):
        self.wrong = (x, y)

    # ---- HOST ----

    def differences(self):
        width, height, got = self.guest.screendump("screen")
        if (width, height) != (self.width, self.height):
            return f"{width}x{height} instead of {self.width}x{self.height}"
        want = bytearray()
        for y in range(height):
            at = self.start + y * self.pitch
            want += rgb(self.memory[at:at + width * self.size], self.size)
        if got == want:
            return []
        return [(i // 3 % width, i // 3 // width) for i in range(0, len(want), 3)
                if got[i:i + 3] != want[i:i + 3]]

    def expect(self, wanted, text):
        found = self.differences()
        if found != wanted:
            if isinstance(found, list):
                found = f"{len(found)} wrong pixels, first {found[:3]}"
            raise RuntimeError(f"{text}: {found}")
        self.guest.passed(f"{self.width}x{self.height}, {8 * self.size} bits, "
                          f"from byte {self.start}: {text}")

    def shows(self):
        self.expect([], "every pixel is right")

    def differs(self):
        self.expect([self.wrong], f"only pixel {self.wrong} is wrong")

    def dark(self):
        width, height, got = self.guest.screendump("screen")
        self.guest.require((width, height) == (self.width, self.height),
                           f"{width}x{height} instead of {self.width}x{self.height}")
        self.guest.require(not any(got), f"{width}x{height}: the screen is not black")
        self.guest.passed(f"{width}x{height}: the screen is black")

    def unspoilt(self):
        got = self.guest.memory(self.base, len(self.memory))
        if got != self.memory:
            wrong = [i for i in range(len(got)) if got[i] != self.memory[i]]
            raise RuntimeError(f"{len(wrong)} wrong bytes in the video memory, "
                               f"first at {wrong[0]:#x}")
        self.guest.passed(f"all {len(got)} bytes of the video memory are right")

    def text(self):
        """The firmware's text screen, with something on it."""
        width, height, got = self.guest.screendump("screen")
        lit = len(got) - got.count(0)
        self.guest.require((width, height) == (720, 400) and 0 < lit < len(got) // 4,
                           f"{width}x{height}, {lit} bytes lit: not a text screen")
        self.guest.passed("a VGA text screen")


def drive(guest):
    card = Card(guest)
    draw = {name: getattr(card, name) for name in ("card", "fill", "mode", "flip", "rect", "mark")}
    host = {name: getattr(card, name) for name in ("shows", "differs", "dark", "unspoilt", "text")}
    while line := guest.wait_for(r"(DRAW|HOST): (\w+)([ \d]*)|MK GROUP RESULT.*", 100):
        if line[1] == "DRAW":
            draw[line[2]](*map(int, line[3].split()))
        elif line[1]:
            host[line[2]]()
            guest.answer()
        else:
            return
