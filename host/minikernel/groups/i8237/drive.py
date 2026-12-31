# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""See from the monitor that the controllers' channels are open and closed."""


def masks(guest):
    """The mask registers as QEMU shows them: a set bit is a closed channel."""
    return tuple(int(guest.monitor(f"i /1xb {port:#x}").split("=")[1], 16) & 15
                 for port in (0x09, 0xD2))


def drive(guest):
    guest.request("bound")
    guest.require(masks(guest) == (0b1111, 0b1110), f"masks {masks(guest)}")
    guest.passed("only the cascade is open")
    guest.answer()
    guest.request("playing")
    guest.require(masks(guest) == (0b0100, 0b1110), f"masks {masks(guest)}")
    guest.passed("channels 0, 1 and 3 are open")
    guest.answer()
    guest.request("unbound")
    guest.require(masks(guest) == (0b1111, 0b1110), f"masks {masks(guest)}")
    guest.passed("the unbind closed them")
    guest.answer()
