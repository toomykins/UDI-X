# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The far end of the console, the user at the input devices, and the screen."""

from pathlib import Path
import re
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "bochs-vga"))
from scene import Screen  # noqa: E402

SERIAL_OUT, SERIAL_IN = 21, 22      # as in test.c
TAB, KEY, MOUSE = {}, {}, {"device": "gpu"}


def send(guest, where, *events):
    guest.command("input-send-event", **where,
                  events=[{"type": kind, "data": data} for kind, data in events])


def key(name, down):
    return "key", {"down": down, "key": {"type": "qcode", "data": name}}


def button(name, down):
    return "btn", {"down": down, "button": name}


def motion(kind, x, y):
    return (kind, {"axis": "x", "value": x}), (kind, {"axis": "y", "value": y})


INPUT = {
    "keys-down": lambda g: send(g, KEY, key("a", True), key("shift_r", True)),
    "keys-up": lambda g: send(g, KEY, key("a", False), key("shift_r", False)),
    "mouse": lambda g: send(g, MOUSE, *motion("rel", 17, -9), button("right", True)),
    "mouse-up": lambda g: send(g, MOUSE, button("right", False)),
    "tablet": lambda g: send(g, TAB, *motion("abs", 4660, 32767), button("left", True)),
    "tablet-up": lambda g: send(g, TAB, button("left", False)),
}


def notice(screen):
    """QEMU's own line of text on black: nothing is displayed."""
    pixels = screen.guest.screendump(screen.name)[2]
    lit = len(pixels) - pixels.count(0)
    screen.guest.require(0 < lit < len(pixels) // 10, f"{lit} of {len(pixels)} bytes lit")
    screen.guest.passed(f"{screen.name}: QEMU says that the display is not active")


def drive(guest):
    wire = guest.connect("wire")
    screen = Screen(guest, "gpu")
    at = 0
    while True:
        line = guest.wait_for(r"(DRAW|HOST): (\S+)(?: (\S+))?([ \d]*)|MK GROUP RESULT.*|FAIL: scsi: byte .*")
        if not line[1]:
            return
        _, name, word, rest = line.groups()
        numbers = [int(n) for n in re.findall(r"\d+", rest)]
        if line[1] == "DRAW":
            {"mode": screen.mode, "rect": screen.rect, "wrong": screen.mark}[word](*numbers)
            continue
        if name == "gpu":
            {"shows": screen.shows, "differs": screen.differs,
             "notice": lambda: notice(screen)}[word]()
        elif name == "serial":
            size = int(word)
            wire.sendall(guest.pattern(SERIAL_IN, at, size))
            guest.answer()
            got = b""
            while len(got) < size:
                part = wire.recv(size - len(got))
                guest.require(part, "the console was closed")
                got += part
            guest.require(got == guest.pattern(SERIAL_OUT, at, size), f"console: wrong data after {at}")
            at += size
            guest.passed(f"console: {size} bytes each way")
            continue
        elif name == "rest":
            # What left before the unbind, at least the bytes the guest was told of.
            wire.settimeout(1)
            got = b""
            try:
                while part := wire.recv(65536):
                    got += part
            except TimeoutError:
                pass
            guest.require(got == guest.pattern(SERIAL_OUT, at, len(got)) and len(got) >= int(word),
                          f"console: {len(got)} bytes instead of {word}, or wrong ones")
            guest.passed(f"console: {len(got)} more bytes, {word} of them acknowledged")
        elif name in INPUT:
            INPUT[name](guest)
        else:
            raise RuntimeError(f"unknown request {line[0]}")
        guest.answer()
