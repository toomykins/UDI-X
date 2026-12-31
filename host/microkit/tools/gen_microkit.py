#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Turn a board file into what Microkit and the protection domains (PDs) need.

    gen_microkit.py BOARD.toml OUTPUT_DIRECTORY [--wrong-irq]

It writes, into the output directory:

    system.xml      the system description, input of the microkit tool
    NAME.dtb        for each PD with devices: a device tree with these only
    NAME_board.c    for each PD with devices: where its registers are mapped and
                    on which channels its interrupts arrive (osdep/osdep.h)
    logs.json       the physical address and size of each PD's log

The board file has these entries:

    board           Microkit's name of the board
    logs            physical address of RAM for the logs
    [[pd]]          name, priority; stack, heap and dma in bytes; timer = true for a
                    channel to the PD "timer"; irq for a PD that has an interrupt
                    but no driver. The memory for dma is contiguous and uncached.
                    log is the size of its log, if LOG_SIZE is not enough. parent is
                    the PD that gets its faults and can restart it, and kept is the
                    size of memory for what it must still know after that.
    [[pd.device]]   a device for the PD's UDI drivers: name (node@address),
                    compatible, reg, irq (number at the interrupt controller and
                    "level" or "edge") and clock in Hz
    [[shared]]      name, size and two pds: memory that both can write, and a
                    channel between them. pds is a list, or a table that also says
                    by which name each program knows the memory. With writer = PD
                    only that one can write. With channel = false there is none, and
                    with calls = PD that one can also call the other. The programs
                    of the PDs in the list `sized' also get its size. The list
                    `readers' has more PDs, which only see the memory.

Microkit's tool sets variables of a PD's program to what it needs to know:

    pd_log_region, pd_log_size      every PD
    pd_stack, pd_heap, pd_kept, and _size    if the board file has them
    pd_dma, _size, _physical        the same, and the address that devices use
    pd_dt, pd_dt_size               with devices
    pd_ch_timer                     with timer = true
    pd_NAME_irq                     a PD with irq, NAME is the PD
    pd_NAME_child                   the parent of the PD NAME: Microkit's number for it
    pd_NAME, _size, _channel        shared memory, NAME is the memory

The tool takes no name that a program has twice, even if one is static.

--wrong-irq gives the first device the next interrupt, to see the test fail.
"""

import argparse
import json
from pathlib import Path
import struct
import sys
import tomllib
from xml.sax.saxutils import quoteattr

PAGE = 0x1000
LOG_SIZE = 0x10000
FIRST_ADDRESS = 0x10000000      # of a PD's regions, well above its program
GAP = 0x200000                  # so that running over the end of one is a fault
MAX_CHANNEL = 61


class BoardError(Exception):
    pass


# ---- the device tree -----------------------------------------------------------------

def cells(*values):
    return b"".join(struct.pack(">I", v) for v in values)


def strings(*values):
    return b"".join(v.encode("ascii") + b"\0" for v in values)


def flatten(tree):
    """A device tree blob, version 17. A node is (name, {property: bytes}, [nodes])."""
    names, offsets, body = bytearray(), {}, bytearray()

    def pad():
        body.extend(bytes(-len(body) % 4))

    def add(node):
        name, properties, children = node
        body.extend(cells(1) + strings(name))
        pad()
        for key, value in properties.items():
            if key not in offsets:
                offsets[key] = len(names)
                names.extend(strings(key))
            body.extend(cells(3, len(value), offsets[key]) + value)
            pad()
        for child in children:
            add(child)
        body.extend(cells(2))

    add(tree)
    body.extend(cells(9))
    reserved = 40
    structure = reserved + 16           # one empty entry ends the reserved memory
    total = structure + len(body) + len(names)
    header = cells(0xd00dfeed, total, structure, structure + len(body), reserved,
                   17, 16, 0, len(names), len(body))
    return header + bytes(16) + bytes(body) + bytes(names)


def device_tree(devices):
    interrupts, clocks, nodes = 1, 2, []
    for device in devices:
        properties = {"compatible": strings(*device["compatible"])}
        reg = b""
        for base, size in device["reg"]:
            reg += cells(base >> 32, base & 0xffffffff, size >> 32, size & 0xffffffff)
        properties["reg"] = reg
        irqs = b""
        for number, trigger in device.get("irq", []):
            kind = (0, number - 32) if number >= 32 else (1, number - 16)
            irqs += cells(*kind, {"level": 4, "edge": 1}[trigger])
        if irqs:
            properties["interrupts"] = irqs
        if "clock" in device:
            handle = clocks
            clocks += 1
            nodes.append((f"clock-{handle}", {
                "compatible": strings("fixed-clock"), "#clock-cells": cells(0),
                "clock-frequency": cells(device["clock"]), "phandle": cells(handle)}, []))
            properties["clocks"] = cells(handle)
        nodes.append((device["name"], properties, []))
    controller = ("interrupt-controller", {
        "interrupt-controller": b"", "#interrupt-cells": cells(3), "#address-cells": cells(0),
        "phandle": cells(interrupts)}, [])
    return flatten(("", {"#address-cells": cells(2), "#size-cells": cells(2),
                         "interrupt-parent": cells(interrupts)}, [controller, *nodes]))


# ---- the system description -------------------------------------------------------------

def tag(element, end="/", /, **attributes):
    text = "".join(f" {key}={quoteattr(hex(v) if isinstance(v, int) else str(v))}"
                   for key, v in attributes.items())
    return f"<{element}{text}{' /' if end else ''}>"


class Domain:
    """One PD: its free addresses, its channels, and its lines of the description."""

    def __init__(self, entry):
        self.name, self.priority = entry["name"], entry["priority"]
        self.children = []
        self.lines, self.registers, self.interrupts = [], [], []
        self.address, self.channel = FIRST_ADDRESS, 0

    def map(self, region, size, symbol=None, size_symbol=None, **options):
        address = self.address
        self.address += (size + 2 * GAP - 1) // GAP * GAP
        if symbol:
            options["setvar_vaddr"] = symbol
        if size_symbol:
            options["setvar_size"] = size_symbol
        self.lines.append(tag("map", mr=region, vaddr=address, **options))
        return address

    def new_channel(self):
        if self.channel > MAX_CHANNEL:
            raise BoardError(f"{self.name}: too many channels and interrupts")
        self.channel += 1
        return self.channel - 1

    def interrupt(self, number, trigger, **options):
        channel = self.new_channel()
        # The numbers are decimal here: Microkit's tool takes no others.
        self.lines.append(tag("irq", irq=str(number), id=str(channel), trigger=trigger, **options))
        self.interrupts.append((number, channel))

    def text(self, **options):
        """Its element of the description, with those of its children in it."""
        out = [tag("protection_domain", "", name=self.name, priority=str(self.priority), **options),
               f"  {tag('program_image', path=self.name + '.elf')}"]
        out += [f"  {line}" for line in self.lines]
        for number, child in enumerate(self.children):
            out += [f"  {line}" for line in
                    child.text(id=str(number), setvar_id=f"pd_{child.name}_child")]
        return out + ["</protection_domain>"]


def whole_pages(what, *values):
    for value in values:
        if value <= 0 or value % PAGE:
            raise BoardError(f"{what}: {value:#x} is not a multiple of {PAGE:#x}")


def board_table(domain):
    out = ["/* Written by tools/gen_microkit.py. */", '#include "osdep.h"', "",
           "const struct pd_registers pd_registers[] = {"]
    out += [f"\t{{ {physical:#x}UL, {size:#x}UL, {address:#x}UL }},"
            for physical, size, address in domain.registers]
    out += ["\t{ 0, 0, 0 }", "};", f"const unsigned pd_nregisters = {len(domain.registers)};", "",
            "const struct pd_interrupt pd_interrupts[] = {"]
    out += [f"\t{{ {number}, {channel} }}," for number, channel in domain.interrupts]
    out += ["\t{ 0, 0 }", "};", f"const unsigned pd_ninterrupts = {len(domain.interrupts)};"]
    return "\n".join(out) + "\n"


def generate(board, output):
    regions, channels, logs, domains = [], [], {}, {}

    def region(name, size, **options):
        regions.append(tag("memory_region", name=name, size=size, page_size=PAGE, **options))

    log_address = board["logs"]
    for entry in board["pd"]:
        domain = Domain(entry)
        name, log_size = domain.name, entry.get("log", LOG_SIZE)
        if name in domains:
            raise BoardError(f"two PDs have the name {name}")
        domains[name] = domain
        whole_pages(f"{name}: log", log_address, log_size)
        logs[name] = {"address": log_address, "size": log_size}
        log_address += log_size
        region(f"{name}_log", log_size, phys_addr=logs[name]["address"])
        domain.map(f"{name}_log", log_size, "pd_log_region", "pd_log_size", perms="rw")
        for kind in ("stack", "heap", "kept"):
            if kind in entry:
                whole_pages(f"{name}: {kind}", entry[kind])
                region(f"{name}_{kind}", entry[kind])
                domain.map(f"{name}_{kind}", entry[kind], f"pd_{kind}", f"pd_{kind}_size",
                           perms="rw")
        if "dma" in entry:
            whole_pages(f"{name}: dma", entry["dma"])
            region(f"{name}_dma", entry["dma"])
            domain.map(f"{name}_dma", entry["dma"], "pd_dma", "pd_dma_size", perms="rw",
                       cached="false")
            # Asking for the address also makes the region contiguous.
            domain.lines.append(tag("setvar", symbol="pd_dma_physical", region_paddr=f"{name}_dma"))
        if "irq" in entry:
            domain.interrupt(entry["irq"], "level", setvar_id=f"pd_{name}_irq")
        for device in entry.get("device", []):
            for i, (base, size) in enumerate(device["reg"]):
                # A mapping has whole pages. The driver's own is only what it asked for.
                start, end = base // PAGE * PAGE, (base + size + PAGE - 1) // PAGE * PAGE
                part = f"{name}_{device['name']}_{i}"
                region(part, end - start, phys_addr=start)
                address = domain.map(part, end - start, perms="rw", cached="false")
                domain.registers.append((start, end - start, address))
            for irq, trigger in device.get("irq", []):
                domain.interrupt(irq, trigger)
        if entry.get("device"):
            blob = device_tree(entry["device"])
            (output / f"{name}.dtb").write_bytes(blob)
            regions.append(tag("memory_region", name=f"{name}_dt", prefill_path=f"{name}.dtb",
                               page_size=PAGE))
            domain.map(f"{name}_dt", len(blob), "pd_dt", perms="r",
                       setvar_prefill_size="pd_dt_size")
            (output / f"{name}_board.c").write_text(board_table(domain))

    def connect(first, second):
        channels.append(tag("channel", ""))
        for domain, options in (first, second):
            channels.append("  " + tag("end", pd=domain.name, id=str(domain.new_channel()),
                                       **options))
        channels.append("</channel>")

    for entry in board["pd"]:
        if "parent" in entry:
            child, parent = domains[entry["name"]], domains[entry["parent"]]
            if child.priority >= parent.priority:
                raise BoardError(f"{child.name}: its priority must be below its parent's")
            parent.children.append(child)
        if entry.get("timer"):
            user, timer = domains[entry["name"]], domains["timer"]
            if user.priority >= timer.priority:
                raise BoardError(f"{user.name}: its priority must be below the timer's")
            # It calls the timer, and only the timer notifies.
            connect((user, {"pp": "true", "notify": "false", "setvar_id": "pd_ch_timer"}),
                    (timer, {}))
    for entry in board.get("shared", []):
        name, size = entry["name"], entry["size"]
        whole_pages(name, size)
        region(name, size)
        pds, writer, sized = entry["pds"], entry.get("writer"), entry.get("sized", [])
        calls = entry.get("calls")
        ends = [(domains[pd], f"pd_{pds[pd] if isinstance(pds, dict) else name}") for pd in pds]
        if len(ends) != 2 or writer not in (None, *pds) or calls not in (None, *pds):
            raise BoardError(f"{name}: it needs two pds, and its writer and calls must be of them")
        for domain, symbol in ends:
            domain.map(name, size, symbol, f"{symbol}_size" if domain.name in sized else None,
                       perms="rw" if writer in (None, domain.name) else "r")
        for pd in entry.get("readers", []):
            domains[pd].map(name, size, f"pd_{name}", perms="r")
        if entry.get("channel", True):
            connect(*((domain, {**({"pp": "true"} if domain.name == calls else {}),
                                "setvar_id": f"{symbol}_channel"}) for domain, symbol in ends))

    text = ['<?xml version="1.0" encoding="UTF-8"?>',
            "<!-- Written by host/microkit/tools/gen_microkit.py. -->", "<system>"]
    text += [f"  {line}" for line in regions]
    for entry in board["pd"]:
        if "parent" not in entry:
            text += [f"  {line}" for line in domains[entry["name"]].text()]
    text += [f"  {line}" for line in channels]
    (output / "system.xml").write_text("\n".join(text) + "\n</system>\n")
    (output / "logs.json").write_text(json.dumps(logs, indent=1) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("board", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--wrong-irq", action="store_true")
    args = parser.parse_args()
    board = tomllib.loads(args.board.read_text())
    try:
        if args.wrong_irq:
            next(pd["device"] for pd in board["pd"] if "device" in pd)[0]["irq"][0][0] += 1
        generate(board, args.output)
    except KeyError as missing:
        sys.exit(f"gen_microkit: {args.board}: {missing} is missing")
    except BoardError as problem:
        sys.exit(f"gen_microkit: {args.board}: {problem}")


if __name__ == "__main__":
    main()
