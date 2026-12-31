# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The host's side of fw_cfg: which registers are used, what a dump of the
machine has from vmcoreinfo, which ID vmgenid gave, and a move to another QEMU."""

import json
import re
import struct
import uuid

NAME = b"UDI-X\0"
RAM = {"x86_64": 0, "aarch64": 0x40000000, "riscv64": 0x80000000}
OTHER_ID = "a7c9e1f3-1b2d-4f60-9e8d-7c6b5a493827"
EVENTS = ("memory_region_ops_read", "memory_region_ops_write")


def trace(guest, on):
    for name in EVENTS:
        guest.monitor(f"trace-event {name} {'on' if on else 'off'}")


def notes(guest):
    """(name, type, content) of all ELF notes in a dump that QEMU makes."""
    path = guest.run / "dump.elf"
    # A page of memory will do. The notes always come along.
    guest.command("dump-guest-memory", paging=False, protocol=f"file:{path}",
                  begin=RAM[guest.arch], length=4096)
    elf = path.read_bytes()
    path.unlink()
    guest.require(elf[:6] == b"\x7fELF\x02\x01", "the dump is not a 64-bit ELF file")
    at, = struct.unpack_from("<Q", elf, 32)
    size, count = struct.unpack_from("<HH", elf, 54)
    found = []
    for i in range(count):
        kind, _, offset, _, _, length = struct.unpack_from("<IIQQQQ", elf, at + i * size)
        if kind != 4:                   # PT_NOTE
            continue
        end = offset + length
        while offset < end:
            name, content, note = struct.unpack_from("<III", elf, offset)
            offset += 12
            found.append((elf[offset:offset + name], note,
                          elf[offset + (name + 3 & ~3):][:content]))
            offset += (name + 3 & ~3) + (content + 3 & ~3)
    guest.require(any(n == b"CORE\0" for n, _, _ in found), "no processor in the dump")
    return found


def check_note(guest):
    seed, size = map(int, guest.request(r"note (\d+) (\d+)").groups())
    ours = [n for n in notes(guest) if n[0] == NAME]
    want = [(NAME, seed, guest.pattern(seed, 0, size))] if size else []
    guest.require(ours == want, f"{len(ours)} notes in the dump, or a wrong one")
    guest.passed(f"the dump has the note of {size} bytes" if size else
                 "the dump has no note from the guest")
    guest.answer()


def check_id(guest, expected):
    said = bytes.fromhex(guest.request("id ([0-9a-f]{32})")[1])
    told = guest.command("query-vm-generation-id")["guid"]
    guest.require(str(uuid.UUID(bytes_le=said)) == told == expected,
                  f"the guest has {uuid.UUID(bytes_le=said)}, QEMU {told}")
    guest.passed(f"the generation ID is {told}")
    guest.answer()


def move(guest):
    """Go on in a second QEMU, with another ID. Only its console and monitor are
    new for the launcher."""
    guest.request("move")
    state = guest.run / "state"
    guest.command("stop")
    guest.command("migrate", uri=f"exec:cat > {state.name}")
    while (now := guest.command("query-migrate")["status"]) != "completed":
        guest.require(now in ("setup", "active", "device"), f"migration {now}")
    args = [a for a in guest.vm.args]
    args = args[:args.index("-S")]
    guest.command("quit")
    guest.vm.wait(timeout=30)
    guest.reader.join(5)

    class Second(type(guest)):
        def _read(self):
            # The log goes on after what the first one wrote.
            before = (self.run / "boot.log").read_bytes()
            super()._read()
            path = self.run / "boot.log"
            path.write_bytes(before + path.read_bytes())

    args = [re.sub("(?<=^vmgenid,guid=).*", OTHER_ID, a) for a in args]
    # QEMU would empty the first one's log.
    args = ["qemu2.log" if a == "qemu.log" else a for a in args]
    second = Second(args + ["-incoming", "defer"], guest.run, guest.variant)
    guest.vm, guest.console, guest.reader = second.vm, second.console, second.reader
    second.text, second.at = guest.text, guest.at
    guest.require("QMP" in json.loads(guest.vm.stdout.readline() or "{}"), "no second QEMU")
    guest.command("qmp_capabilities")
    guest.command("migrate-incoming", uri=f"exec:cat {state.name}")
    while (now := guest.command("query-migrate").get("status", "setup")) != "completed":
        guest.require(now in ("setup", "active"), f"incoming migration {now}")
    state.unlink()
    trace(guest, False)
    guest.command("cont")
    guest.passed("the machine moved to another QEMU")
    return second


def drive(guest):
    trace(guest, False)
    dma = guest.variant != "nodma"
    genid = dma and guest.arch == "x86_64"
    first = next((a.partition("guid=")[2] for a in guest.vm.args
                  if a.startswith("vmgenid,")), None)

    log = guest.run / "qemu.log"
    guest.request("read 10000")
    before = log.stat().st_size
    trace(guest, True)
    guest.answer()
    guest.request("read done")
    trace(guest, False)
    (guest.run / "registers.log").write_bytes(log.read_bytes()[before:])
    guest.answer()

    if guest.variant == "damaged":
        return
    if guest.run.name == "run-fwcfg-move":
        check_note(guest)
        if genid:
            check_id(guest, first)
        guest = move(guest)
        guest.answer()
        check_note(guest)
        if genid:
            check_id(guest, OTHER_ID)
        return
    if not dma:
        return
    for _ in range(4):                  # set, replaced, spoilt, withdrawn
        check_note(guest)
    if genid:
        check_id(guest, first)
    for _ in range(2):                  # set, then the driver is unloaded
        check_note(guest)
