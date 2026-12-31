# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Compare the file behind the memory with what the guest wrote to it."""

SIZE = 2 << 20
# (offset, bytes), as in test.c. The seeds count from 10.
PIECES = ((0, 1), (1, 2), (3, 1), (4094, 3), (5001, 2048), (8192, 2048),
          (10243, 2049), (20002, 6), (65535, 300001), (SIZE - 7, 7))


def drive(guest):
    guest.request("written")
    data = bytearray(guest.pattern(1, 0, SIZE))
    for i, (at, size) in enumerate(PIECES):
        data[at:at + size] = guest.pattern(10 + i, 0, size)
    (guest.run / "expected.img").write_bytes(data)
    now = (guest.run / "pmem.img").read_bytes()
    guest.require(now == data, "the file differs")
    done = (guest.run / "trace.log").read_text().split()
    guest.require(done == ["virtio_pmem_flush_done", "fsync", "return=0"],
                  f"flushes in QEMU: {done}")
    guest.passed(f"all {SIZE} bytes of the file as expected, after one flush")
    guest.answer()
