# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The far end of the "wire" card. See ../ne2k/drive.py and test.c."""

from pathlib import Path
import queue
import struct
import sys

GROUPS = Path(__file__).parent.parent
sys.path[:0] = [str(GROUPS / "ne2k"), str(GROUPS / "tulip")]
import drive as ne2k
from wire import Wire


ECHOES = 16000  # in test.c


class IsaWire(Wire):
    def filters(self, rounds):
        """edges() in test.c, before the filter: answer each frame at once."""
        self.guest.request("echo")
        self.drop()
        self.guest.answer()
        for i in range(ECHOES):
            size = 60 + i % 50
            try:
                got = self.frames.get(timeout=60)  # the guest gives up first
            except queue.Empty:
                raise RuntimeError(f"echo: frame {i} did not come") from None
            self.guest.require(got == self.frame(i | 0x8000, size, self.host, self.card),
                               f"echo: frame {i} differs")
            self.sock.sendall(struct.pack(">I", size) + self.frame(i, size))
        self.guest.passed(f"{ECHOES} frames sent back")
        return super().filters(rounds)


def drive(guest):
    if guest.variant != "wrongirq":
        ne2k.Wire = IsaWire
        ne2k.drive(guest)
        return
    wire = Wire(guest, "52540080290b", "5254008029fe")
    guest.request("exchange")
    wire.exchange()
