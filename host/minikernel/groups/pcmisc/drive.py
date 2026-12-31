# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Read what reached QEMU's ports, move the A20 gate, and see the machine end."""

import re


def port(guest, addr):
    return int(guest.monitor(f"i /1xb {addr:#x}").split("=")[1], 16)


def a20(guest):
    return int(re.search(r"\bA20=(\d)", guest.monitor("info registers"))[1])


def ends(guest):
    guest.command("query-status")
    return [e for e in guest.events if e["event"] in ("SHUTDOWN", "RESET")]


def same(guest, name, want, text):
    data = (guest.run / name).read_bytes()
    guest.require(data == want, f"{name}: {len(data)} bytes, {data[:16].hex()}...")
    guest.passed(text)


def drive(guest):
    if guest.variant == "exit":
        guest.request("exit")
        same(guest, "debug.bin", b"goodbye\n", "the console at 0x403 got the text")
        guest.require(not ends(guest), "the machine ended too early")
        guest.answer()          # QEMU is gone before it can send an event
        return

    # A reset has to start the machine again, not end QEMU.
    guest.command("set-action", reboot="reset")
    guest.request("boot")
    guest.answer("0")
    size = int(guest.request(r"console (\d+)")[1])
    text = guest.pattern(1, 0, size)
    same(guest, "debug.bin", text, f"{size} bytes of five writes arrived in order")
    guest.answer()
    codes = bytes.fromhex(guest.request("exits ([0-9a-f]+)")[1])
    same(guest, "exits.bin", codes, "the exit port got the three codes")
    guest.answer()
    guest.request("no more")
    same(guest, "exits.bin", codes, "refused requests wrote nothing to the exit port")
    same(guest, "debug.bin", text, "nor to the console")
    guest.require(not ends(guest), "the machine ended")
    guest.answer()

    # Bits 6 and 7 are the disk light. The driver must keep them.
    guest.request("close the gate")
    guest.command("stop")
    guest.monitor("o /1xb 0x92 0xc0")
    guest.require(a20(guest) == 0, "port 0x92 does not control A20")
    guest.monitor("o /1xb 0x64 0xdf")
    guest.require(a20(guest) == 1 and port(guest, 0x92) == 0xC0, "A20 is not open")
    guest.monitor("trace-event port92_write on")
    guest.command("cont")
    guest.answer()
    guest.request("gate open")
    guest.require(port(guest, 0x92) == 0xC2 and a20(guest) == 1, "the gate is closed")
    guest.passed("the driver opened the A20 gate and left the other bits alone")
    guest.answer()

    guest.request("reset")
    guest.require(not ends(guest), "the machine ended before the request")
    guest.answer()
    reason = guest.event("RESET")["data"]
    guest.require(reason == {"guest": True, "reason": "guest-reset"}, f"{reason}")
    trace = re.findall(r"port92: write (0x\w+)", (guest.run / "trace.log").read_text())
    guest.require(trace[:3] == ["0xc2", "0xc2", "0xc3"], f"writes {trace}")
    guest.passed("two writes to port 0x92 reset the machine")

    guest.request("boot")
    ends(guest)             # the firmware resets once more by itself
    guest.events.clear()
    guest.answer("1")
    guest.request("unbound")
    data = (guest.run / "debug.bin").read_bytes()[size:]
    guest.require(1 < len(data) < 65536 and data == guest.pattern(2, 0, len(data)),
                  f"{len(data)} bytes on the console")
    guest.passed(f"the unbind cut a write of 65535 bytes after {len(data) - 1}")
    same(guest, "exits.bin", codes + b"\x05", "one of the two last codes arrived")
    guest.require(not ends(guest), "the machine ended")
    guest.answer()
