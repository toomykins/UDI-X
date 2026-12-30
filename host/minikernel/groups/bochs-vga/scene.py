# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The host's half of scene.h: its own picture of each screen, and the comparison."""

from array import array
import re
import sys
import time


def rgb888(frame, bytes_per_pixel):
    """What QEMU writes to a screendump for little-endian XRGB8888 or RGB565."""
    out = bytearray(len(frame) // bytes_per_pixel * 3)
    if bytes_per_pixel == 4:
        out[0::3], out[1::3], out[2::3] = frame[2::4], frame[1::4], frame[0::4]
        return out
    words = array("H", bytes(frame))
    if sys.byteorder == "big":
        words.byteswap()
    out[0::3] = bytes((p >> 11) << 3 | p >> 13 for p in words)
    out[1::3] = bytes((p >> 5 & 63) << 2 | p >> 9 & 3 for p in words)
    out[2::3] = bytes((p & 31) << 3 | p >> 2 & 7 for p in words)
    return out


class Screen:
    def __init__(self, guest, name):
        self.guest, self.name = guest, name
        self.width = self.height = 0
        self.frame = bytearray()
        self.wrong = None

    # ---- DRAW: lines ----

    def mode(self, width, height, size):
        """A new picture, black where nothing is painted afterwards."""
        self.width, self.height, self.size = width, height, size
        self.frame = bytearray(width * height * size)

    def rect(self, x, y, width, height, seed):
        row = width * self.size
        data = self.guest.pattern(seed, 0, row * height)
        for n in range(height):
            at = ((y + n) * self.width + x) * self.size
            self.frame[at:at + row] = data[n * row:(n + 1) * row]

    def mark(self, x, y):
        self.wrong = (x, y)

    # ---- requests ----

    def differences(self):
        """The screen against the picture: a size, or a list of pixels."""
        width, height, got = self.guest.screendump(self.name)
        if (width, height) != (self.width, self.height):
            return f"{width}x{height} instead of {self.width}x{self.height}"
        want = rgb888(self.frame, self.size)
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
        self.guest.passed(f"{self.name}: {self.width}x{self.height}, "
                          f"{8 * self.size} bits: {text}")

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
        if (width, height) != (720, 400) or not 0 < lit < len(pixels) // 4:
            raise RuntimeError(f"{self.name}: {width}x{height}, {lit} bytes lit: no text screen")
        self.guest.passed(f"{self.name}: a VGA text screen")


def drive(guest, extra=None):
    """Draw along and answer until the guest reports its result. extra maps
    more words to functions of a Screen."""
    screens = {}
    while True:
        line = guest.wait_for(r"(DRAW|HOST): (\S+) (\w+)([ \d]*)|MK GROUP RESULT.*", 60)
        if not line[1]:
            return
        kind, name, word, args = line.groups()
        screen = screens.setdefault(name, Screen(guest, name))
        args = [int(arg) for arg in re.findall(r"\d+", args)]
        if kind == "DRAW":
            {"mode": screen.mode, "rect": screen.rect, "wrong": screen.mark}[word](*args)
            continue
        if extra and word in extra:
            extra[word](screen)
        else:
            {"shows": screen.shows, "differs": screen.differs, "blank": screen.blank,
             "text": screen.text}[word]()
        guest.answer()
