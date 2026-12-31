# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Add the Generic Event Device to the device tree of QEMU's Arm virt board.

    add_node.py IN OUT

QEMU describes it only in ACPI's tables, which the test kernel does not read.
The addresses are from "info mtree". The interrupt is shared interrupt 9,
rising edge.
"""

from pathlib import Path
import struct
import sys

SELECTOR, SLOTS, SPI = (0x9080000, 4), (0x9070000, 24), 9
END_NODE, END = struct.pack(">I", 2), struct.pack(">I", 9)


def main(source, target):
    data = Path(source).read_bytes()
    head = list(struct.unpack_from(">10I", data))
    magic, _, at_struct, at_strings, at_reserved, *_, strings_size, struct_size = head
    if magic != 0xD00DFEED:
        raise SystemExit(f"{source} is not a device tree")
    nodes = data[at_struct:at_struct + struct_size]
    strings = data[at_strings:at_strings + strings_size]
    reserved = data[at_reserved:at_reserved + 16]
    if any(reserved) or not nodes.endswith(END_NODE + END):
        raise SystemExit(f"{source} has a layout that this script does not know")

    def padded(raw):
        return raw + bytes(-len(raw) % 4)

    def prop(name, value):
        nonlocal strings
        offset = len(strings)
        strings += name.encode() + b"\0"
        return struct.pack(">3I", 3, len(value), offset) + padded(value)

    node = struct.pack(">I", 1) + padded(b"ged@%x\0" % SELECTOR[0])
    node += prop("compatible", b"qemu,acpi-ged\0")
    node += prop("reg", struct.pack(">4Q", *SELECTOR, *SLOTS))
    node += prop("interrupts", struct.pack(">3I", 0, SPI, 1))
    node += END_NODE
    nodes = nodes[:-8] + node + END_NODE + END

    head[2], head[4] = 56, 40
    head[3] = head[2] + len(nodes)
    head[1] = head[3] + len(strings)
    head[8], head[9] = len(strings), len(nodes)
    Path(target).write_bytes(struct.pack(">10I", *head) + reserved + nodes + strings)


if __name__ == "__main__":
    main(*sys.argv[1:])
