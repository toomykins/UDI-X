# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The host's half of clock_test.c."""

from calendar import timegm
from datetime import datetime

LATE = 60  # seconds that a busy host may cost


def seconds(guest):
    """Since 1970, from the registers of the clock on this virt board."""
    if guest.arch == "aarch64":
        return guest.words(0x09010000)[0]          # PL031: RTCDR
    low, high = guest.words(0x101000, 2)           # Goldfish: nanoseconds
    return (high << 32 | low) // 10**9


def drive(guest):
    count = 0
    n = r"(\d+)"
    fields = " ".join([n] * 7)
    near = " ".join([n] * 6)
    # A guest that is meant to fail says so before "end".
    last = "HOST: end|FAIL: .*" if guest.variant else "HOST: end"
    while match := guest.wait_for(rf"HOST: time {fields} from {n} to {n} near {near}|{last}"):
        if match[1] is None:
            break
        numbers = [int(x) for x in match.groups()]
        date, weekday = datetime(*numbers[:6]), numbers[6]
        low, high, close = numbers[7], numbers[8], datetime(*numbers[9:])
        read = timegm(date.timetuple())
        guest.require(low <= read <= high, f"{date} is {read}, not {low} to {high}")
        guest.require(date.isoweekday() % 7 == weekday, f"{date} is not day {weekday}")
        guest.require(0 <= (date - close).total_seconds() <= LATE, f"{date}, not {close}")
        now = seconds(guest)
        guest.require(high <= now <= high + LATE, f"the registers hold {now}, not {high}")
        count += 1
        guest.answer()
    guest.require(guest.variant or count == 7, f"{count} comparisons")
    if count:
        guest.passed(f"{count} times are those in the device's registers")
    if not match[0].startswith("HOST: end"):
        guest.request("end")
    guest.answer()
