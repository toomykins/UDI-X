# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Look at the edu device and guest memory from outside the guest."""

DEVICE_MEMORY = 0x40000


def drive(guest):
    bar = int(guest.wait_for(r"pci 00:05\.1 1234:11e8 .* bar0 mem ([0-9a-f]+)\+100000")[1], 16)
    if guest.variant == "narrow":
        for request in ("liveness .*", "written .*"):
            guest.request(request)
            guest.answer()
        guest.wait_for(r"FAIL: edu DMA.*")
        return

    guest.request("liveness 0f1e2d3c")
    guest.require(guest.words(bar + 4) == [0xFFFFFFFF ^ 0x0F1E2D3C], "liveness register")
    guest.passed("the liveness register holds the inverted value")
    guest.answer()

    # The last transfer was 4096 bytes. The page is the driver's, at the
    # address that the device was given.
    for request, source in (("written", True), ("read", False)):
        seeds = guest.request(request + r"((?: \d+)+)")[1].split()
        part = 4096 // len(seeds)
        want = b"".join(guest.pattern(int(seed), 0, part) for seed in seeds)
        # xp reads the 64-bit registers a word at a time: take the low halves.
        src, dst, count = (guest.words(bar + at)[0] for at in (0x80, 0x88, 0x90))
        page, inside = (src, dst) if source else (dst, src)
        guest.require((inside, count) == (DEVICE_MEMORY, 4096),
                      f"{request}: {count} bytes at {inside:#x} of the device")
        guest.require(guest.memory(page, count) == want,
                      f"{request}: wrong data in RAM at {page:#x}")
        guest.passed(f"{request}: all {count} bytes in RAM at {page:#x} as expected")
        guest.answer()
