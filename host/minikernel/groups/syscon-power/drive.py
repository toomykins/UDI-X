# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Watch each of the driver's operations end the machine, and start it again."""

ENDS = (("power off", "SHUTDOWN", "guest-shutdown"),
        ("reset", "RESET", "guest-reset"),
        ("fail", "SHUTDOWN", "guest-panic"))


def ended(guest):
    guest.command("query-status")
    return [e for e in guest.events if e["event"] in ("SHUTDOWN", "RESET")]


def drive(guest):
    # The machine has to survive its end: pause, and really reset.
    guest.command("set-action", shutdown="pause", reboot="reset", panic="none")
    for boot, (what, event, reason) in enumerate(ENDS):
        guest.request("boot")
        guest.answer(str(boot))
        guest.request(what)
        guest.require(not ended(guest), "the machine ended before the request")
        guest.answer()
        data = guest.event(event)["data"]
        guest.require(data == {"guest": True, "reason": reason}, f"{event}: {data}")
        guest.passed(f"{what}: {event}, {reason}")
        if event == "SHUTDOWN":
            guest.command("system_reset")
            guest.event("RESET")
            guest.command("cont")
    guest.request("boot")
    guest.answer("3")
    guest.request("still here")
    guest.require(not ended(guest), "the machine ended without a request")
    guest.command("set-action", shutdown="poweroff", reboot="shutdown")
    guest.answer()
