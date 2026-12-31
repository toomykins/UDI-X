# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Compare the file behind the first module with what the guest wrote."""

BLOCK = 512
# (first block, blocks), as in test.c. The seeds count from 10.
WRITES = ((0, 1), (1, 2), (7, 5), (100, 128), (1021, 7), (2048, 127), (4095, 1))


def compare(guest, expected, what):
    now = (guest.run / "rw.img").read_bytes()
    wrong = [i // BLOCK for i in range(0, len(now), BLOCK)
             if now[i:i + BLOCK] != expected[i:i + BLOCK]]
    guest.require(len(now) == len(expected) and not wrong, f"{what}: wrong blocks {wrong[:9]}")


def drive(guest):
    if guest.variant in ("bad-table", "unusable"):
        return
    expected = bytearray((guest.run / "rw.img.orig").read_bytes())
    guest.request("written")
    for i, (at, count) in enumerate(WRITES):
        expected[at * BLOCK:(at + count) * BLOCK] = guest.pattern(10 + i, 0, count * BLOCK)
    compare(guest, expected, "after the WRITEs")
    guest.passed(f"{len(WRITES)} WRITEs are in the file, and nothing else changed")
    guest.answer()
    if guest.variant == "deferred":
        # faults() in test.c: 2 of 32 chunks, and a WRITE whose sync failed
        expected[3200 * BLOCK:3208 * BLOCK] = guest.pattern(41, 0, 8 * BLOCK)
        expected[3400 * BLOCK:3528 * BLOCK] = guest.pattern(42, 0, 128 * BLOCK)
    done = int(guest.request("unbound ([0-9]+)").group(1))
    for i in range(5):
        if done >> i & 1:
            at = (2500 + 128 * i) * BLOCK
            expected[at:at + 128 * BLOCK] = guest.pattern(30 + i, 0, 128 * BLOCK)
    compare(guest, expected, "after unbind")
    guest.passed(f"the WRITEs reported done at unbind (mask {done}) are in the file")
    guest.answer()
    (guest.run / "expected.img").write_bytes(expected)
