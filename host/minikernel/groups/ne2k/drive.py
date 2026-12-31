# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The far end of the "wire" card. See ../tulip/wire.py and test.c."""

from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).parent.parent / "tulip"))
from wire import Wire


def drive(guest):
    wire = Wire(guest, "52540080290b", "5254008029fe", batch=8)
    if not wire.lengths():
        return

    guest.request("odd lengths")
    for i, size in enumerate((16, 17, 42, 59, 16)):
        wire.expect("odd lengths", 100 + i, size, padded=60)
    guest.passed("frames of 16 to 59 bytes arrive with 60, padded with zeros")
    wire.send(*(wire.frame(i + 1, size) for i, size in enumerate((42, 1518, 1519, 2000, 60))))
    guest.answer()

    guest.request("burst")
    guest.answer()
    time.sleep(0.2)  # UDI runs in the guest until it has the answer
    wire.send(*(wire.frame(i, 1514) for i in range(20)))
    request = guest.request("(.*)")[1]
    guest.require(request == "exchange", request)
    wire.exchange()

    wire.duplex()
    wire.faults(wire.filters(7))

    stop = wire.flood()
    guest.answer()
    guest.request("unbound")
    guest.answer()
    guest.wait_for("PASS: user: still works .*")
    stop.set()
