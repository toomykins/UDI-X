# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Read the pins, press the power button, and watch the machine end."""

PL061 = 0x9030000
DATA, DIR = PL061 + 0x3FC, PL061 + 0x400


def ends(guest, what, event, reason):
    """The guest is about to end the machine. Nothing has, and then it does."""
    guest.request(what)
    guest.command("query-status")
    guest.require(not [e for e in guest.events if e["event"] in ("SHUTDOWN", "RESET")],
                  "the machine ended before the pin moved")
    guest.answer()
    data = guest.event(event)["data"]
    guest.require(data == {"guest": True, "reason": reason}, f"{event}: {data}")
    guest.passed(f"{what}: {event}, {reason}")


def secure(guest):
    # The machine has to survive its end: pause, and really reset.
    guest.command("set-action", shutdown="pause", reboot="reset")
    guest.request("boot")
    guest.answer("0")
    ends(guest, "power off", "SHUTDOWN", "guest-shutdown")
    guest.command("system_reset")
    guest.event("RESET")
    guest.command("cont")
    guest.request("boot")
    guest.answer("1")
    ends(guest, "reset", "RESET", "guest-reset")
    guest.request("boot")
    guest.command("set-action", shutdown="poweroff", reboot="shutdown")
    guest.answer("2")
    guest.request("press")
    guest.command("system_powerdown")
    guest.answer()


def drive(guest):
    if guest.variant == "secure":
        secure(guest)
        return
    last = None
    for name, value in (("levels", 0xF7), ("next", 0x55), ("next", 0xA2), ("next", 0x81)):
        guest.request(name)
        if last is not None:
            guest.require(guest.words(DATA)[0] == last, "GPIODATA")
        guest.answer(str(value))
        last = value
    guest.request("compare")
    guest.require(guest.words(DATA) == [last] and guest.words(DIR) == [0xF7], "GPIODATA or GPIODIR")
    guest.passed("the registers have the levels of the host, on 7 outputs")
    guest.answer()
    for _ in range(2):
        guest.request("press")
        guest.command("system_powerdown")
        guest.answer()
    guest.passed("the power button was pressed twice")
