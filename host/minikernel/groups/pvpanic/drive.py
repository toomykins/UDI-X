# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Watch QEMU's side of pvpanic: the events and what they do to the machine."""

DEVICES = 3
NAMES = {1: "GUEST_PANICKED", 2: "GUEST_CRASHLOADED"}


def drive(guest):
    bars = [int(guest.wait_for(r"pci .* 1b36:0011 .* bar0 mem ([0-9a-f]+)\+10")[1], 16)
            for _ in range(DEVICES)]

    def status():
        return guest.command("query-status")["status"]

    def expect(values, action="run"):
        """These events have arrived, in this order, and no others."""
        # They were queued before the guest printed its line. The answer to a
        # command follows them.
        status()
        got = [(e["event"], e["data"].get("action")) for e in guest.events]
        guest.events.clear()
        want = [(NAMES[v], action) for v in values]
        guest.require(got == want, f"events {got}, expected {want}")

    def checked(request, values):
        guest.request(request)
        expect(values)
        guest.require(status() == "running", f"{request}: the machine is {status()}")
        guest.passed(f"{request}: {len(values)} events")
        guest.answer()

    def registers(request):
        said = guest.request(request + r" (\d+) (\d+) (\d+)")
        read = [int(guest.monitor(f"xp /1bx {bar:#x}").split(":")[1], 16) for bar in bars]
        guest.require(read == [int(v) for v in said.groups()], f"the registers read {read}")
        guest.passed(f"{request}: the registers read {read}")

    registers("events")
    # QEMU normally ends when the guest panics.
    guest.command("set-action", panic="none")
    guest.events.clear()                # RESUME from the start
    guest.answer()

    checked("crash loaded", [2, 2])
    checked("panicked", [1, 1])
    checked("refused", [])

    guest.request("pause")
    guest.command("set-action", panic="pause")
    guest.answer()
    event = guest.event("GUEST_PANICKED")
    guest.require(event["data"]["action"] == "pause", f"event {event}")
    guest.event("STOP")
    guest.require(status() == "guest-panicked", f"the machine is {status()}")
    guest.command("set-action", panic="none")
    guest.command("cont")
    guest.event("RESUME")
    guest.passed("the machine stopped as guest-panicked and went on")
    checked("resumed", [])

    # QEMU 9.1 and later end the machine here. With shutdown=pause they stop
    # it, but it cannot go on.
    guest.request("shutdown")
    version = guest.command("query-version")["qemu"]
    guest.answer("send" if (version["major"], version["minor"]) < (9, 1) else "skip")

    checked("burst", [2, 1] * 6)
    registers("rebound")
    expect([])
    guest.answer()
    told = int(guest.request(r"unbound (\d)")[1])
    expect([2] * told)
    guest.passed(f"unbind: {told} events, as many as the guest got answers for")
    guest.answer()
    checked("others", [2, 2])
