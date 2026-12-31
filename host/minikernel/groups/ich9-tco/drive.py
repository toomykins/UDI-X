# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Read the TCO registers from outside and count the watchdog's expiries."""

import re
import time

HALT = 0x0800                   # TCO1_CNT
NO_REBOOT = 0x20                # General Control and Status

DONE = r"MK GROUP RESULT: .*"


class Watchdog:
    def __init__(self, guest):
        self.guest = guest
        # Where QEMU decodes the two windows, not where the guest thinks.
        tree = guest.monitor("info mtree -f")
        self.pm = self.base(tree, r"([0-9a-f]+)-[0-9a-f]+ .*: (?:ich9-pm|sm-tco)") & ~0x7F
        self.rcba = self.base(tree, r"([0-9a-f]+)-[0-9a-f]+ .*: lpc-rcrb-mmio")

    def base(self, tree, regex):
        match = re.search(regex, tree)
        self.guest.require(match, f"{regex} not in the memory map")
        return int(match[1], 16)

    def port(self, offset):
        reply = self.guest.monitor(f"i /1hx {self.pm + offset:#x}")
        return int(reply.split("=")[1], 16)

    def fired(self):
        """The number of WATCHDOG events since the last call."""
        self.guest.command("query-status")      # collects what has arrived
        events = self.guest.events
        found = [e for e in events if e.get("event") == "WATCHDOG"]
        self.guest.events = [e for e in events if e.get("event") != "WATCHDOG"]
        for event in found:
            self.guest.require(event["data"]["action"] == "none", f"action in {event}")
        return len(found)

    def state(self, want, ticks):
        count, timer = self.port(0x68), self.port(0x72) & 0x3FF
        gcs = self.guest.words(self.rcba + 0x3410)[0]
        ok = timer == ticks and bool(count & HALT) == (want != "running")
        if want != "halted":
            ok = ok and bool(gcs & NO_REBOOT) == (want == "stopped")
        self.guest.require(ok, f"not {want} {ticks}: TCO1_CNT {count:#06x}, "
                               f"TCO_TMR {timer}, GCS {gcs:#010x}")
        self.guest.passed(f"{want}, {ticks} ticks in the registers")


def drive(guest):
    if guest.variant == "reset":
        reset(guest)
        return
    watchdog = None
    fired = 0
    while True:
        line = guest.wait_for(r"HOST: (.*)|FAIL: tco expiry: .*|" + DONE, timeout=60)
        if line[1] is None:
            break
        watchdog = watchdog or Watchdog(guest)
        word, _, ticks = line[1].partition(" ")
        if word == "quiet":
            guest.require(watchdog.fired() == 0, "the watchdog fired")
            guest.passed("no WATCHDOG event")
            guest.answer()
        elif word == "fired":
            # The guest has seen the second timeout, so the event is close.
            end = time.monotonic() + 3
            while not (n := watchdog.fired()) and time.monotonic() < end:
                time.sleep(0.05)
            guest.require(n <= 1, f"{n} WATCHDOG events")
            if n:
                fired += 1
                guest.passed("one WATCHDOG event")
            guest.answer("yes" if n else "no")
        else:
            watchdog.state(word, int(ticks))
            guest.answer()
    guest.require(fired == (2 if guest.variant == "" else 0), f"fired {fired} times")


def reset(guest):
    guest.request("reset", timeout=60)
    started = time.monotonic()
    watchdog = Watchdog(guest)
    watchdog.state("running", 5)        # and the driver is gone
    guest.answer()
    event = guest.event("WATCHDOG")
    guest.require(event["data"]["action"] == "reset", f"action in {event}")
    guest.event("RESET")
    guest.passed(f"QEMU reset the machine, {time.monotonic() - started:.1f} s later")
    guest.request("stopped 5", timeout=60)
    Watchdog(guest).state("stopped", 5)
    guest.answer()
    guest.wait_for(DONE)
