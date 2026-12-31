# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The host's half of the qxl test: its own framebuffer and its own screen.

The guest prints "DRAW: ..." for whatever it changed, and asks with
"HOST: ...". Every answer compares all pixels of a screendump, or all of the
framebuffer in the adapter's memory, with what is computed here.
"""

from pathlib import Path
import re
import sys
import threading
import time

PERIOD = 65521      # of the test data: prime, so no two lines are alike


BPP = 4             # bytes per pixel


def rgb(line):
    """A line of little-endian XRGB8888 as QEMU writes it to a PPM file."""
    out = bytearray(len(line) // BPP * 3)
    out[0::3], out[1::3], out[2::3] = line[2::4], line[1::4], line[0::4]
    return out


class Card:
    def __init__(self, guest):
        self.guest = guest
        self.base = 0
        self.memory = bytearray()
        self.screen = bytearray()
        self.start = self.width = self.height = self.pitch = 0
        self.wrong = None
        self.tiles = {}
        self.client = None

    def data(self, seed, count):
        """The guest's test data: PERIOD bytes of its pattern, repeated."""
        tile = self.tiles.setdefault(seed, self.guest.pattern(seed, 0, PERIOD))
        return (tile * (count // PERIOD + 1))[:count]

    # ---- DRAW ----

    def card(self, base, size):
        self.base, self.memory = base, bytearray(size)

    def fill(self, seed):
        self.memory[:] = self.data(seed, len(self.memory))

    def mode(self, width, height, pitch, start):
        self.width, self.height, self.pitch = width, height, pitch
        self.screen = bytearray(3 * width * height)
        self.flip(start)

    def flip(self, start):
        self.start = start
        self.show(0, 0, self.width, self.height)

    def show(self, x, y, width, height):
        """The adapter copies this part of the framebuffer to the screen."""
        for row in range(y, y + height):
            at = self.start + row * self.pitch + x * BPP
            to = 3 * (row * self.width + x)
            self.screen[to:to + 3 * width] = rgb(self.memory[at:at + width * BPP])

    def rect(self, x, y, width, height, seed, skip):
        """Rows of data(seed) from byte skip on, at x, y of the screen."""
        row = width * BPP
        data = self.data(seed, skip + row * height)[skip:]
        for n in range(height):
            at = self.start + (y + n) * self.pitch + x * BPP
            self.memory[at:at + row] = data[n * row:(n + 1) * row]
        self.show(x, y, width, height)

    def mark(self, x, y):
        self.wrong = (x, y)

    # ---- HOST ----

    def dump(self):
        """The screen. QEMU pads the lines of its PPM files to 4 bytes."""
        path = self.guest.run / "screen.ppm"
        self.guest.command("screendump", filename=str(path), device="screen", head=0)
        data = path.read_bytes()
        header = re.match(rb"P6\s+(\d+)\s+(\d+)\s+255\s", data)
        width, height = map(int, header.groups())
        row, line = 3 * width, 3 * width + 3 & ~3
        self.guest.require(len(data) == header.end() + line * height, f"{path}: wrong size")
        if line == row:
            return width, height, data[header.end():]
        return width, height, b"".join(data[at:at + row] for at in
                                       range(header.end(), len(data), line))

    def expect(self, wanted, text):
        width, height, got = self.dump()
        if (width, height) != (self.width, self.height):
            raise RuntimeError(f"{text}: {width}x{height} instead of {self.width}x{self.height}")
        found = [] if got == self.screen else [
            (i // 3 % width, i // 3 // width) for i in range(0, len(got), 3)
            if got[i:i + 3] != self.screen[i:i + 3]]
        if found != wanted:
            raise RuntimeError(f"{text}: {len(found)} wrong pixels, first {found[:3]}")
        self.guest.passed(f"{width}x{height} from byte {self.start}: {text}")

    def shows(self):
        self.expect([], "every pixel is right")

    def differs(self):
        self.expect([self.wrong], f"only pixel {self.wrong} is wrong")

    def dark(self):
        width, height, got = self.dump()
        self.guest.require((width, height) == (self.width, self.height) and not any(got),
                           f"{width}x{height}: the screen is not black")
        self.guest.passed(f"{width}x{height}: the screen is black")

    def unspoilt(self):
        got = self.guest.memory(self.base, len(self.memory))
        if got != self.memory:
            wrong = [i for i in range(len(got)) if got[i] != self.memory[i]]
            raise RuntimeError(f"{len(wrong)} wrong bytes in the framebuffer, "
                               f"first at {wrong[0]:#x}")
        self.guest.passed(f"all {len(got)} bytes of the framebuffer are right")

    def text(self):
        """The firmware's text screen, with something on it."""
        width, height, got = self.dump()
        lit = len(got) - got.count(0)
        self.guest.require((width, height) == (720, 400) and 0 < lit < len(got) // 4,
                           f"{width}x{height}, {lit} bytes lit: not a text screen")
        self.guest.passed("a VGA text screen")

    # ---- the remote user ----

    def connect(self):
        sys.path.insert(0, str(Path(__file__).parent))
        import spice
        self.client = spice.Client("spice")

    def resize(self, width, height):
        self.client.resize(width, height)

    def later(self, width, height, seconds):
        threading.Timer(seconds, self.client.resize, (width, height)).start()

    def stall(self):
        """The client reads nothing for some seconds."""
        self.client.reading.clear()
        threading.Timer(6, self.client.reading.set).start()

    def remote(self):
        """The client gets there in its own time."""
        client, end = self.client, time.monotonic() + 20
        while True:
            with client.lock:
                same = ((client.width, client.height) == (self.width, self.height) and
                        client.screen == self.screen)
            if same or client.error or time.monotonic() > end:
                break
            time.sleep(0.05)
        self.guest.require(same, f"the remote client has another picture: "
                                 f"{client.width}x{client.height}, {client.error}")
        self.guest.passed(f"{self.width}x{self.height}: the remote client has the same "
                          f"picture after {client.copies} copies")


def drive(guest):
    card = Card(guest)
    draw = {name: getattr(card, name)
            for name in ("card", "fill", "mode", "flip", "show", "rect", "mark")}
    host = {name: getattr(card, name) for name in ("shows", "differs", "dark", "unspoilt", "text",
                                              "connect", "resize", "later", "stall", "remote")}
    while line := guest.wait_for(r"(DRAW|HOST): (\w+)([ \d]*)|MK GROUP RESULT.*", 90):
        if line[1] == "DRAW":
            draw[line[2]](*map(int, line[3].split()))
        elif line[1]:
            host[line[2]](*map(int, line[3].split()))
            guest.answer()
        else:
            return
