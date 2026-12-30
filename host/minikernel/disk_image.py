#!/usr/bin/env python3
"""host/minikernel/disk_image.py -- the test disks' contents (see kernel/test.c).

    disk_image.py make  IMAGE TAG [SECTORS]   fill IMAGE with the pattern
    disk_image.py check IMAGE TAG             sectors 0-127 still original,
                                              100-103 hold the WRITE pattern

Copyright (c) 2026 the UDI-X port authors.
SPDX-License-Identifier: BSD-2-Clause
"""
import sys


def sector(tag, lba, written):
    hdr = (b"MK-UDI-WRITE %d LBA %d\n" if written else b"MK-UDI-DISK %d LBA %d\n") % (tag, lba)
    body = bytes((lba * 131 + i * 7 + tag * 17 + (0x5A if written else 0)) & 0xFF
                 for i in range(len(hdr), 512))
    return hdr + body


def main():
    op, img, tag = sys.argv[1], sys.argv[2], int(sys.argv[3])
    if op == "make":
        n = int(sys.argv[4]) if len(sys.argv) > 4 else 2048
        with open(img, "wb") as f:
            for lba in range(n):
                f.write(sector(tag, lba, False))
        return 0
    with open(img, "rb") as f:
        data = f.read()
    bad = [lba for lba in range(128)
           if data[512 * lba:512 * (lba + 1)] != sector(tag, lba, 100 <= lba <= 103)]
    print(f"{img}: tag {tag}: " + ("OK: LBA 100-103 hold the kernel's writes, the rest untouched"
                                   if not bad else f"BAD sectors {bad[:8]}"))
    return 1 if bad else 0


sys.exit(main())
