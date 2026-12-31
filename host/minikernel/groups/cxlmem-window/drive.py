# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Compare the files behind CXL memory with what the guest stored in it. The
numbers are also in test.c."""

BLOCK = 256 << 20
SIZE = 65536
LAST = BLOCK - SIZE
STEP = 1024     # of the interleaving


def check(guest, name, pieces):
    """The file has these bytes at these offsets, and the first MiB after each
    of them is empty where nothing else belongs."""
    with open(guest.run / name, "rb") as file:
        for at, want in pieces.items():
            file.seek(at)
            guest.require(file.read(len(want)) == want, f"{name} differs at {at:#x}")
        end = max(at + len(want) for at, want in pieces.items() if at < LAST)
        file.seek(end)
        guest.require(not any(file.read(1 << 20)), f"{name} has data after {end:#x}")


def drive(guest):
    old = guest.pattern(1, 0, SIZE)
    if guest.variant == "interleave":
        guest.request("stored")
        data = guest.pattern(5, 0, 2 * SIZE)
        for way in (0, 1):
            part = b"".join(data[i:i + STEP] for i in range(way * STEP, len(data), 2 * STEP))
            last = data[way * STEP:way * STEP + STEP]
            check(guest, f"pmem{way}.img", {0: old, SIZE: part, BLOCK - STEP: last})
        guest.passed("each file has every other KiB")
        guest.answer()
    elif guest.variant == "switch":
        guest.request("stored")
        check(guest, "pmem0.img", {0: old, SIZE: guest.pattern(5, 0, SIZE)})
        guest.passed("the file behind port 1 has the data")
        guest.answer()
    else:
        want = {"vmem0.img": {0: old, SIZE: guest.pattern(5, 0, SIZE),
                              LAST: guest.pattern(6, 0, SIZE)},
                "pmem0.img": {0: old, SIZE: guest.pattern(7, 0, SIZE),
                              LAST: guest.pattern(8, 0, SIZE)}}
        # The second time after stores to a range that is no longer mapped
        for request in ("stored", "unmapped"):
            guest.request(request)
            for name, pieces in want.items():
                check(guest, name, pieces)
            guest.passed(f"{request}: both files as expected")
            guest.answer()
