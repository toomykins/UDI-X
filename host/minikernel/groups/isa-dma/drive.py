# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Read the text window and the drivers' DMA buffers from outside the guest."""


def drive(guest):
    if guest.variant == "wrongdma":
        guest.wait_for(r"FAIL: isa floppy .*")
        return
    guest.request("screen")
    guest.require(guest.memory(0xB8000, 4000) == guest.pattern(6, 0, 4000),
                  "the text window differs")
    guest.passed("the text window holds what the driver wrote")
    guest.answer()
    address = int(guest.request("floppy read ([0-9a-f]+)")[1], 16)
    guest.require(guest.memory(address, 18432) == guest.pattern(3, 0, 18432),
                  f"no floppy data at {address:#x}")
    guest.passed("the 8237 put the cylinder where the driver said")
    guest.answer()
