# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Read a controller's receive buffer from outside the guest."""

import re

# Where QEMU puts the PCI I/O ports in memory. A PC has real ones.
PORTS = {"riscv64": 0x03000000, "aarch64": 0x3EFF0000}

# The receive buffer by the SJA1000 data sheet: frame information, identifier
# left-aligned in two or four bytes, data.
FRAMES = {
    "standard": bytes.fromhex("03 54a0 112233"),                  # 0x2A5
    "extended": bytes.fromhex("88 91a2b3c0 0123456789abcdef"),    # 0x12345678
}


def port(guest, number):
    if guest.arch in PORTS:
        reply = guest.monitor(f"xp /1bx {PORTS[guest.arch] + number:#x}")
        return int(reply.split(":")[1], 16)
    reply = guest.monitor(f"i /1bx {number:#x}")
    return int(re.search(r"=\s*(0x[0-9a-f]+)", reply)[1], 16)


def drive(guest):
    if guest.variant == "apart":
        guest.wait_for(r"FAIL: can frames: .*")
        return
    for kind, want in FRAMES.items():
        request = guest.request(rf"{kind} frame at port ([0-9a-f]+) step (\d+)")
        base, step = int(request[1], 16), int(request[2])
        guest.require(port(guest, base + 2 * step) & 1, "the receive buffer is empty")
        got = bytes(port(guest, base + (16 + i) * step) for i in range(len(want)))
        guest.require(got == want, f"{kind} frame is {got.hex(' ')}, not {want.hex(' ')}")
        guest.passed(f"the receive buffer holds the {kind} frame {got.hex(' ')}")
        guest.answer()
