#!/usr/bin/env python3
"""host/minikernel/disk_image.py -- the test disks' contents (see kernel/test.c).

    disk_image.py make  IMAGE TAG [SECTORS]   fill IMAGE with the pattern
    disk_image.py check IMAGE TAG [SECTORS] [ROUNDS]   verify every sector

Copyright (c) 2026 the UDI-X port authors.
SPDX-License-Identifier: BSD-2-Clause
"""
import sys

SECTORS = 2048


def sector(tag, lba, written):
    hdr = (b"MK-UDI-WRITE %d LBA %d\n" if written else b"MK-UDI-DISK %d LBA %d\n") % (tag, lba)
    body = bytes((lba * 131 + i * 7 + tag * 17 + (0x5A if written else 0)) & 0xFF
                 for i in range(len(hdr), 512))
    return hdr + body


def written_sectors(tag, rounds):
    """Replay disk_stress() using its 32-bit arithmetic and per-disk seed."""
    writes = set(range(100, 104))
    for round_id in range(rounds):
        state = 12345 * tag + round_id
        for _ in range(64):
            state = (state * 1103515245 + 12345) & 0xFFFFFFFF
            count = 1 + (state >> 8) % 128
            state = (state * 1103515245 + 12345) & 0xFFFFFFFF
            lba = 200 + (state >> 8) % (1800 - count)
            writes.update(range(lba, lba + count))
    return writes


def main():
    op, img, tag = sys.argv[1], sys.argv[2], int(sys.argv[3])
    if op == "make":
        n = int(sys.argv[4]) if len(sys.argv) > 4 else SECTORS
        with open(img, "wb") as f:
            for lba in range(n):
                f.write(sector(tag, lba, False))
        return 0
    with open(img, "rb") as f:
        data = f.read()
    n = int(sys.argv[4]) if len(sys.argv) > 4 else SECTORS
    if len(data) != n * 512:
        print(f"{img}: expected {n * 512} bytes, got {len(data)}")
        return 1
    writes = written_sectors(tag, int(sys.argv[5]) if len(sys.argv) > 5 else 0)
    bad = [lba for lba in range(n)
           if data[512 * lba:512 * (lba + 1)] != sector(tag, lba, lba in writes)]
    print(f"{img}: tag {tag}: " + (f"OK: all {n} sectors match ({len(writes)} written)"
                                   if not bad else f"BAD sectors {bad[:8]}"))
    return 1 if bad else 0


sys.exit(main())
