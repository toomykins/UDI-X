#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Patterned sparse SD, IDE and optical images for kernel/sdcard.c and ata.c.

    sparse_image.py make|check IMAGE sd|ata TAG:BLOCK_SIZE:BLOCKS
"""
import errno
import os
import struct
import sys

LBA28_END = 1 << 28
CHUNK = 1 << 20


def areas(kind, blocks):
    if kind == "sd":
        return (0, 256), (blocks // 2 - 64, 128), (blocks - 130, 130)
    """(first, count) of the blocks with contents."""
    if blocks <= LBA28_END:
        return ((0, blocks),)
    return (0, 256), (LBA28_END - 128, 256), (blocks - 130, 130)


def block(kind, tag, size, lba):
    words = [0x44534B4D if kind == "sd" else 0x41544B4D, tag, lba]
    for i in range(3, size // 4):
        x = (lba * 0x9E3779B1 + i * 0x85EBCA6B + tag * 0xC2B2AE35) & 0xFFFFFFFF
        x ^= x >> 15
        x = x * 0x85EBCA77 & 0xFFFFFFFF
        words.append(x ^ x >> 13)
    return struct.pack(f"<{size // 4}I", *words)


def make(img, kind, tag, size, blocks):
    if kind == "sd" and block(kind, tag, size, 0)[510:] == b"\x55\xaa":
        sys.exit("block 0 looks like a partition table")
    with open(img, "xb") as f:
        f.truncate(blocks * size)
        for first, count in areas(kind, blocks):
            f.seek(first * size)
            f.write(b"".join(block(kind, tag, size, first + i) for i in range(count)))


def data_chunks(fd, length):
    """Offsets of the chunks with data in them. Holes read as zeros."""
    pos = 0
    while pos < length:
        try:
            pos = os.lseek(fd, pos, os.SEEK_DATA)
        except OSError as e:
            if e.errno == errno.ENXIO:
                return
            if e.errno in (errno.EINVAL, errno.ENOTSUP):
                yield from range(pos, length, CHUNK)
                return
            raise
        pos -= pos % CHUNK
        yield pos
        pos += CHUNK


def check(img, kind, tag, size, blocks):
    want = {first + i for first, count in areas(kind, blocks) for i in range(count)}
    zeros = bytes(size)
    blank = bytes(CHUNK)
    with open(img, "rb", buffering=0) as f:
        length = os.fstat(f.fileno()).st_size
        if length != blocks * size:
            sys.exit(f"FAIL: {img}: expected {blocks * size} bytes, got {length}")
        for pos in data_chunks(f.fileno(), length):
            data = os.pread(f.fileno(), CHUNK, pos)
            if len(data) != min(CHUNK, length - pos):
                sys.exit(f"FAIL: {img}: short read at {pos}")
            if data == blank:
                continue
            for off in range(0, len(data), size):
                lba = (pos + off) // size
                good = block(kind, tag, size, lba) if lba in want else zeros
                want.discard(lba)
                if data[off:off + size] != good:
                    sys.exit(f"FAIL: {img}: block {lba} changed")
    if want:
        sys.exit(f"FAIL: {img}: block {min(want)} is missing")
    print(f"{img}: OK: all {blocks} blocks unchanged")


if __name__ == "__main__":
    if len(sys.argv) != 5 or sys.argv[1] not in ("make", "check") or sys.argv[3] not in ("sd", "ata"):
        sys.exit(__doc__)
    action, image, kind, geometry = sys.argv[1:]
    tag, size, blocks = map(int, geometry.split(":"))
    if size not in (512, 2048) or blocks < 1024:
        sys.exit("unsupported block size or image length")
    (make if action == "make" else check)(image, kind, tag, size, blocks)
