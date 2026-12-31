# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The far end of the "wire" card. See wire.py and test.c."""

from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).parent))
from wire import Wire


def drive(guest):
    bar = int(guest.wait_for(r"pci 00:04\.0 1011:0019 .* bar1 mem ([0-9a-f]+)\+80")[1], 16)
    wire = Wire(guest, "52540021143b", "5254002114fe")
    if not wire.lengths():
        return

    guest.request("odd lengths")
    # The chip pads short frames. QEMU's model sends them as they are.
    for i, size in enumerate((16, 17, 42, 59, 16)):
        wire.expect("odd lengths", 100 + i, size)
    guest.passed("frames of 16 to 59 bytes from the guest")
    wire.send(*(wire.frame(i + 1, size) for i, size in enumerate((42, 1515, 1519, 2000, 60))))
    guest.answer()

    guest.request("burst")
    guest.answer()
    time.sleep(0.2)  # UDI runs in the guest until it has the answer
    wire.send(*(wire.frame(i, 1514) for i in range(80)))
    request = guest.request("(.*)")[1]
    guest.require(request == "exchange", request)
    wire.exchange()

    wire.duplex()

    request = wire.filters(10)
    guest.require(request == "other", request)
    wire.send(wire.frame(1, 60), wire.frame(2, 60, wire.other))
    guest.answer()
    wire.faults(wire.filters(1))
    stop = wire.flood()
    guest.answer()
    guest.request("unbound")
    # CSR6, and the receive descriptors: nothing moves while frames keep coming.
    mode = guest.words(bar + 0x30)[0]
    time.sleep(0.3)
    guest.require(not mode & 0x2002, f"after unbind: CSR6 {mode:#x}")
    guest.passed("receiver and transmitter are off after unbind")
    guest.answer()
    guest.wait_for("PASS: user: still works .*")
    stop.set()
