#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""host/minikernel/sdcard_image.py -- sparse SD card images (see kernel/sdcard.c).

    sdcard_image.py make  IMAGE TAG BLOCKS   create IMAGE, pattern in three areas
    sdcard_image.py check IMAGE TAG BLOCKS   pattern intact, zeros everywhere else
"""
import errno
import os
import struct
import sys

BS = 512
CHUNK = 2048 * BS


def areas(blocks):
    """The start, the middle and the end of the card: (first LBA, count)."""
    return (0, 256), (blocks // 2 - 64, 128), (blocks - 130, 130)


def block(tag, lba):
    words = [0x44534B4D, tag, lba]
    for i in range(3, 128):
        x = (lba * 0x9E3779B1 + i * 0x85EBCA6B + tag * 0xC2B2AE35) & 0xFFFFFFFF
        x ^= x >> 15
        x = x * 0x85EBCA77 & 0xFFFFFFFF
        words.append(x ^ x >> 13)
    return struct.pack("<128I", *words)


def make(img, tag, blocks):
    if block(tag, 0)[510:] == b"\x55\xaa":
        sys.exit("block 0 looks like a partition table")
    with open(img, "xb") as f:
        f.truncate(blocks * BS)
        for first, count in areas(blocks):
            f.seek(first * BS)
            f.write(b"".join(block(tag, first + i) for i in range(count)))


def data_chunks(fd, size):
    """Offsets of the chunks with data in them. Holes read as zeros."""
    pos = 0
    while pos < size:
        try:
            pos = os.lseek(fd, pos, os.SEEK_DATA)
        except OSError as e:
            if e.errno == errno.ENXIO:
                return
            if e.errno in (errno.EINVAL, errno.ENOTSUP):
                yield from range(pos, size, CHUNK)
                return
            raise
        pos -= pos % CHUNK
        yield pos
        pos += CHUNK


def check(img, tag, blocks):
    want = {first + i: block(tag, first + i)
            for first, count in areas(blocks) for i in range(count)}
    zeros = bytes(BS)
    with open(img, "rb", buffering=0) as f:
        size = os.fstat(f.fileno()).st_size
        if size != blocks * BS:
            sys.exit(f"{img}: expected {blocks * BS} bytes, got {size}")
        for pos in data_chunks(f.fileno(), size):
            data = os.pread(f.fileno(), CHUNK, pos)
            for off in range(0, len(data), BS):
                lba = (pos + off) // BS
                if data[off:off + BS] != want.pop(lba, zeros):
                    sys.exit(f"{img}: tag {tag}: bad block {lba}")
    if want:
        sys.exit(f"{img}: tag {tag}: missing block {min(want)}")
    print(f"{img}: tag {tag}: OK: all {blocks} blocks unchanged")


{"make": make, "check": check}[sys.argv[1]](sys.argv[2], int(sys.argv[3]), int(sys.argv[4]))
