# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Press the power button, plug memory, and see what the guest does to QEMU."""

MODULE = 128 << 20


def ended(guest):
    guest.command("query-status")
    return [e for e in guest.events if e["event"] in ("SHUTDOWN", "RESET")]


def boots(guest):
    """microvm: the guest switches it off, then resets it."""
    # The machine has to survive its end: pause, and really reset.
    guest.command("set-action", shutdown="pause", reboot="reset", panic="none")
    for boot, (what, event, reason) in enumerate((("power off", "SHUTDOWN", "guest-shutdown"),
                                                  ("reset", "RESET", "guest-reset"))):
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
    # Before the last answer: the guest may exit right after that.
    guest.command("set-action", shutdown="poweroff", reboot="shutdown")
    guest.answer("2")


def buttons(guest):
    for _ in range(6):
        guest.request("press")
        if guest.variant != "silent":
            guest.command("system_powerdown")
        guest.answer()
        if guest.variant == "silent":
            return


def plug(guest, model, number):
    guest.command("object-add", qom_type="memory-backend-ram", id=f"mem{number}", size=MODULE)
    guest.command("device_add", driver=model, id=f"dimm{number}", memdev=f"mem{number}")
    guest.answer()


def memory(guest):
    guest.request("plug")
    plug(guest, "pc-dimm", 0)
    said = guest.request("slot 0 has ([0-9a-f]+) bytes at ([0-9a-f]+) in node ([0-9]+)")
    size, address = int(said[1], 16), int(said[2], 16)
    module, = (d["data"] for d in guest.command("query-memory-devices"))
    guest.require((module["slot"], module["size"], module["addr"], module["node"]) ==
                  (0, size, address, int(said[3])) and size == MODULE, f"QEMU has {module}")
    guest.passed(f"{size >> 20} MiB at {address:#x}, as QEMU says")
    guest.answer()

    guest.request("in use")
    info = guest.event("ACPI_DEVICE_OST")["data"]["info"]
    guest.require((info["device"], info["slot"], info["source"], info["status"]) == ("dimm0", "0", 1, 0),
                  f"_OST {info}")
    guest.answer()

    guest.request("unplug")
    guest.command("device_del", id="dimm0")
    guest.answer()
    guest.request("ejected")
    guest.require(guest.event("DEVICE_DELETED")["data"]["device"] == "dimm0", "another device went")
    guest.require(guest.command("query-memory-devices") == [], "the module is still there")
    guest.passed("the module is gone")
    guest.answer()

    guest.request("nvdimm")
    plug(guest, "nvdimm", 1)


def drive(guest):
    if guest.arch == "x86_64":
        boots(guest)
    buttons(guest)
    if guest.variant == "silent":
        pass
    elif guest.arch == "x86_64":
        guest.request("still here")
        guest.require(not ended(guest), "the machine ended without a request")
        guest.answer()
    else:
        memory(guest)
