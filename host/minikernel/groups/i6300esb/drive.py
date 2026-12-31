# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Count and time the watchdog's expiries by QEMU's WATCHDOG events."""

import time

DONE = "MK GROUP RESULT: .*"
FIRED = {"": 7, "unpatted": 2, "locked": 2}


def expiries(guest):
    """The times of the WATCHDOG events that have arrived since the last call."""
    guest.command("query-status")       # QEMU sends earlier events before the reply
    found = [e for e in guest.events if e.get("event") == "WATCHDOG"]
    guest.events = [e for e in guest.events if e.get("event") != "WATCHDOG"]
    for event in found:
        guest.require(event["data"] == {"action": "none"}, f"{event}")
    return [e["timestamp"]["seconds"] + e["timestamp"]["microseconds"] / 1e6 for e in found]


def drive(guest):
    if guest.variant == "reset":
        reset(guest)
        return
    armed = fired = 0
    while True:
        line = guest.wait_for(r"HOST: (.*)|FAIL: i6300esb patting: .*|" + DONE, timeout=60)
        if line[1] is None:
            if line[0].startswith("FAIL"):
                guest.require(guest.variant == "unpatted", line[0])
                continue
            break
        word, _, ms = line[1].partition(" ")
        if word == "arm":               # the guest starts the timer next
            guest.require(not expiries(guest), "an expiry before the start")
            armed = time.time()
        elif word == "quiet":
            guest.require(not expiries(guest), "the watchdog fired")
            guest.passed("no WATCHDOG event")
        elif word == "stopped":         # while the guest should have patted it
            guest.require(guest.variant == "unpatted", "the watchdog stopped by itself")
            guest.require(len(expiries(guest)) == 1, "stopped without an expiry")
            guest.passed("one WATCHDOG event without pings")
        else:
            guest.require(word == "fired", line[1])
            times = expiries(guest)
            guest.require(len(times) == 1, f"{len(times)} WATCHDOG events instead of one")
            after = (times[0] - armed) * 1000
            # The guest may be slow, but the timer must not be early.
            guest.require(int(ms) - 2 <= after < int(ms) + 2000,
                          f"expiry after {after:.0f} ms instead of {ms}")
            guest.passed(f"one WATCHDOG event, {after:.0f} ms after a start with {ms} ms")
            fired += 1
        guest.answer()
    guest.require(fired == FIRED[guest.variant], f"{fired} expiries")


def reset(guest):
    """Two resets by the watchdog, then one that it has not caused."""
    for boot, ms in ((1, 700), (2, 0)):
        guest.request("boot", timeout=60)
        guest.answer(str(boot))
        guest.request("arm")
        armed = time.time()
        guest.answer()
        event = guest.event("WATCHDOG")
        stamp = event["timestamp"]
        after = (stamp["seconds"] + stamp["microseconds"] / 1e6 - armed) * 1000
        guest.require(event["data"] == {"action": "reset"}, f"{event}")
        guest.require(ms - 2 <= after < ms + 2000, f"reset after {after:.0f} ms, not {ms}")
        guest.require(guest.event("RESET")["data"]["guest"], "not the guest's reset")
        guest.passed(f"the watchdog reset the machine after {after:.0f} ms")
    guest.request("boot", timeout=60)
    guest.answer("3")
    guest.request("system reset")
    guest.command("system_reset")
    guest.event("RESET")
    guest.request("boot", timeout=60)
    guest.answer("4")
    guest.wait_for(DONE)
    guest.require(not [e for e in guest.events if e.get("event") == "WATCHDOG"],
                  "a third expiry")
