# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""check_writes.py IMAGE TAG FIRST+COUNT...: compare an image with the pattern
of disk_image.py, in which the guest has written the given sectors only."""
import sys


def sector(tag, lba, written):
    head = f"MK-UDI-{'WRITE' if written else 'DISK'} {tag} LBA {lba}\n".encode()
    add = lba * 131 + tag * 17 + (0x5A if written else 0)
    return head + bytes((add + i * 7) & 0xFF for i in range(len(head), 512))


image, tag = sys.argv[1], int(sys.argv[2])
written = set()
for part in sys.argv[3:]:
    first, count = map(int, part.split("+"))
    written.update(range(first, first + count))
data = open(image, "rb").read()
bad = [lba for lba in range(len(data) // 512)
       if data[512 * lba:512 * (lba + 1)] != sector(tag, lba, lba in written)]
print(f"disk {tag}: {len(written)} of {len(data) // 512} sectors written, "
      + (f"wrong: {bad[:8]}" if bad else "all as expected"))
sys.exit(1 if bad or not data else 0)
