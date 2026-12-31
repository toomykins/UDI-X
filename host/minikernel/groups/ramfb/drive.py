# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Compare the display's screendumps with an independent copy of the picture."""

from pathlib import Path
import re
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "bochs-vga"))
from scene import drive as draw_along  # noqa: E402

FIRST = {}


def screendump(guest, device):
    """guest.screendump() for any width. QEMU 8.2.2 pads each line of a PPM file
    to a multiple of four bytes, which the format does not have."""
    path = guest.run / "screen.ppm"
    guest.command("screendump", filename=str(path), device=device, head=0)
    data = path.read_bytes()
    header = re.match(rb"P6\n(\d+) (\d+)\n255\n", data)
    guest.require(header, "not an 8-bit PPM")
    width, height = map(int, header.groups())
    row, line = width * 3, (width * 3 + 3) & ~3
    guest.require(len(data) == header.end() + line * height, "the PPM file has another size")
    return width, height, b"".join(data[at:at + row]
                                   for at in range(header.end(), len(data), line))


def until(screen, right, text):
    """The display refreshes on its own schedule: allow for five seconds."""
    end = time.monotonic() + 5
    while not right(dump := screen.guest.screendump(screen.name)):
        if time.monotonic() > end:
            lit = len(dump[2]) - dump[2].count(0)
            raise RuntimeError(f"{screen.name}: {dump[0]}x{dump[1]}, {lit} bytes lit: not {text}")
        time.sleep(0.05)
    screen.guest.passed(f"{screen.name}: {text}")


def first(screen):
    """What is there before the driver has done anything: a picture by the
    firmware on a PC, QEMU's own line of text elsewhere."""
    FIRST[screen.name] = dump = screen.guest.screendump(screen.name)
    lit = len(dump[2]) - dump[2].count(0)
    screen.guest.require(0 < lit < len(dump[2]) // 4, f"no text on the screen: {lit} bytes lit")
    screen.guest.passed(f"{screen.name}: {dump[0]}x{dump[1]} with some text")


def again(screen):
    until(screen, lambda dump: dump == FIRST[screen.name], "the first picture, every pixel")


def off(screen):
    until(screen, lambda dump: dump[:2] == (16, 16) and not any(dump[2]), "16x16, black")


def firmware(screen):
    """The picture of firmware_shows(320, 200)."""
    until(screen, lambda dump: dump[:2] == (320, 200) and set(dump[2]) == {0x55},
          "320x200, all of the firmware's gray")


def small(screen):
    """The size of the black picture. Its memory is free, so any content is right."""
    until(screen, lambda dump: dump[:2] == (16, 16), "16x16")


def drive(guest):
    guest.screendump = lambda device: screendump(guest, device)
    draw_along(guest, {"first": first, "again": again, "off": off, "small": small,
                       "firmware": firmware})
