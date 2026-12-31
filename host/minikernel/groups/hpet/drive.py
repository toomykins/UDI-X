# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Look at the HPET from outside, and measure it with the host's clock."""

import time

HPET = 0xFED00000
TICKS_PER_S = 100_000_000


def look(guest, address, count=1):
    """Registers, and the host's time before and after."""
    before = time.monotonic()
    words = guest.words(HPET + address, count)
    return words, before, time.monotonic()


def periodic(guest, timer, ticks):
    """A running periodic timer: its set-up, and how fast it goes."""
    registers = 0x100 + 0x20 * timer
    config = guest.words(HPET + registers)[0]
    guest.require(config & 0x410E == 0x010E, f"configuration {config:#x}")
    line = config >> 9 & 31
    routes = guest.words(HPET + registers + 4)[0]
    guest.require(routes >> line & 1, f"line {line}, but only {routes:#x} are possible")

    (count1,), a1, b1 = look(guest, 0xF0)
    value1 = guest.words(HPET + registers + 8)[0]
    time.sleep(1)
    (count2,), a2, b2 = look(guest, 0xF0)
    value2 = guest.words(HPET + registers + 8)[0]
    seconds = ((count2 - count1) & 0xFFFFFFFF) / TICKS_PER_S
    guest.require((a2 - b1) * 0.99 <= seconds <= (b2 - a1) * 1.01,
                  f"{seconds} s by the counter, {a2 - b1} to {b2 - a1} by the host")
    moved = (value2 - value1) & 0xFFFFFFFF
    guest.require(moved > 0 and moved % ticks == 0,
                  f"the comparator moved by {moved}, not by periods of {ticks}")
    guest.passed(f"line {line}, counter right by the host's clock, "
                 f"comparator {moved // ticks} periods on")


def drive(guest):
    if guest.variant not in ("", "eight", "pc"):
        return
    request = guest.request(r"periodic (\d+) (\d+)")
    periodic(guest, int(request[1]), int(request[2]))
    guest.answer()

    guest.request("unbound")
    timers = (guest.words(HPET)[0] >> 8 & 31) + 1
    armed = [n for n in range(timers) if guest.words(HPET + 0x100 + 0x20 * n)[0] & 0x4004]
    running = guest.words(HPET + 0x10)[0]
    guest.require(not armed and running == (guest.variant == "eight"),
                  f"after the unbind: timers {armed} armed, configuration {running}")
    guest.passed(f"{timers} timers off after the unbind")
    guest.answer()
