# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Compare the display's screendumps with an independent copy of the picture."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "bochs-vga"))
from scene import drive as draw_along  # noqa: E402


def notice(screen):
    """QEMU's own line of text on black: nothing is displayed."""
    pixels = screen.guest.screendump(screen.name)[2]
    lit = len(pixels) - pixels.count(0)
    screen.guest.require(0 < lit < len(pixels) // 10,
                         f"not QEMU's notice: {lit} of {len(pixels)} bytes lit")
    screen.guest.passed(f"{screen.name}: QEMU says that the display is not active")


def drive(guest):
    draw_along(guest, {"notice": notice})
