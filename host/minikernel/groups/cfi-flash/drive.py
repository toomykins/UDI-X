# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Compare the bank without an image with what the guest says it wrote."""


def drive(guest):
    base = int((guest.run / "base").read_text())
    asked = guest.request(r"bank 0 has pattern (\d+) at (\d+), (\d+) bytes")
    seed, at, size = (int(word) for word in asked.groups())
    data = guest.memory(base + at - 4096, size + 8192)
    guest.require(data[4096:-4096] == guest.pattern(seed, 0, size), "the pattern in bank 0")
    guest.require(not any(data[:4096] + data[-4096:]), "zeroes around it")
    guest.passed(f"bank 0 has {size} bytes as the guest wrote them")
    guest.answer()
