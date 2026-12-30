# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Pull a disk out, and look at the adapter's registers from outside."""


def drive(guest):
    bar = int(guest.wait_for(r"pci 00:04\.0 1000:0054 .* bar1 mem ([0-9a-f]+)\+4000 .*")[1], 16)
    if guest.variant == "badimage":
        guest.wait_for(r"FAIL: queued read: LBA .*")
        return
    if guest.variant == "dead":
        guest.wait_for(r"MK GROUP RESULT: .*", timeout=100)
        return
    guest.request("pull", timeout=90)
    guest.require(guest.words(bar)[0] >> 28 == 2, "IOC operational")
    guest.command("device_del", id="MPPULL")
    guest.event("DEVICE_DELETED")
    guest.answer()
    guest.request("unbound")
    state = guest.words(bar)[0]
    guest.require(state >> 27 == 2, f"IOC ready and idle, not {state:#x}")
    guest.require(guest.words(bar + 0x34)[0] & 9 == 9, "interrupts masked")
    guest.passed("after the unbind the IOC is ready again, with interrupts masked")
    guest.answer()
