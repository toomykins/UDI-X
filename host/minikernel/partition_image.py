#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""host/minikernel/partition_image.py -- partitioned test disks.

    partition_image.py make mbr|gpt|gpt-backup IMAGE   write a new image
    partition_image.py crc IMAGE                       print its CRC-32

Every block outside the partition tables holds its disk's tag and its LBA.
Keep the layouts and sector() in step with kernel/partitions.c. gpt-backup
is the gpt disk with a primary header that only its CRC shows to be bad,
and with an empty primary entry array.
"""
import struct
import sys
import uuid
import zlib

BLOCK = 512
MBR_TAG, MBR_BLOCKS = 7, 1536
GPT_TAG, GPT_BLOCKS = 8, 2560
ENTRIES, ENTRY_SIZE = 128, 128
ENTRY_BLOCKS = ENTRIES * ENTRY_SIZE // BLOCK

# slot, type, first block, blocks; slot 3 is the extended partition
PRIMARIES = ((1, 0x83, 64, 301), (2, 0x0C, 400, 250), (3, 0x0F, 700, 500))
# EBR block, first block, blocks
LOGICALS = ((700, 732, 97), (900, 916, 203))
# GPT entry number, first block, blocks; the last one ends at LastUsableLBA
GPT_PARTS = ((1, 40, 333), (2, 512, 421), (5, 1100, 1427))

LINUX_FS = uuid.UUID("0fc63daf-8483-4772-8e79-3d69d8477de4")
DISK_GUID = uuid.UUID("5544492d-5800-4000-8000-000000000000")


def sector(tag, lba):
    hdr = b"MK-UDI-PART %d LBA %d\n" % (tag, lba)
    return hdr + bytes((lba * 131 + (lba >> 8) * 29 + i * 7 + tag * 17) & 0xFF
                       for i in range(len(hdr), BLOCK))


def put(img, lba, data):
    img[lba * BLOCK:lba * BLOCK + len(data)] = data


def mbr_block(entries):
    """entries: slot, type, relative start, blocks. CHS fields are unused."""
    b = bytearray(BLOCK)
    for slot, kind, start, blocks in entries:
        struct.pack_into("<B3sB3sII", b, 446 + 16 * (slot - 1), 0, b"\xfe\xff\xff",
                         kind, b"\xfe\xff\xff", start, blocks)
    b[510:] = b"\x55\xaa"
    return b


def make_mbr():
    img = bytearray(b"".join(sector(MBR_TAG, n) for n in range(MBR_BLOCKS)))
    put(img, 0, mbr_block(PRIMARIES))
    ext = PRIMARIES[2][2]
    for i, (ebr, start, blocks) in enumerate(LOGICALS):
        entries = [(1, 0x83, start - ebr, blocks)]
        if i + 1 < len(LOGICALS):
            nxt, nstart, nblocks = LOGICALS[i + 1]
            entries.append((2, 0x05, nxt - ext, nstart + nblocks - nxt))
        put(img, ebr, mbr_block(entries))
    return img


def gpt_header(my, alternate, entries_lba, entries_crc):
    def pack(crc):
        return struct.pack("<8sIIIIQQQQ16sQIII", b"EFI PART", 0x10000, 92, crc, 0,
                           my, alternate, 2 + ENTRY_BLOCKS,
                           GPT_BLOCKS - ENTRY_BLOCKS - 2, DISK_GUID.bytes_le,
                           entries_lba, ENTRIES, ENTRY_SIZE, entries_crc)
    return pack(zlib.crc32(pack(0))).ljust(BLOCK, b"\0")


def make_gpt(damaged):
    img = bytearray(b"".join(sector(GPT_TAG, n) for n in range(GPT_BLOCKS)))
    last = GPT_BLOCKS - 1
    array = bytearray(ENTRIES * ENTRY_SIZE)
    for number, start, blocks in GPT_PARTS:
        struct.pack_into("<16s16sQQQ72s", array, (number - 1) * ENTRY_SIZE,
                         LINUX_FS.bytes_le, uuid.UUID(int=DISK_GUID.int + number).bytes_le,
                         start, start + blocks - 1, 0,
                         ("mk part %d" % number).encode("utf-16-le"))
    crc = zlib.crc32(array)
    put(img, 0, mbr_block([(1, 0xEE, 1, last)]))
    put(img, 1, gpt_header(1, last, 2, crc))
    put(img, 2, array)
    put(img, last - ENTRY_BLOCKS, array)
    put(img, last, gpt_header(last, 1, last - ENTRY_BLOCKS, crc))
    if damaged:
        img[BLOCK + 56] ^= 0xFF         # DiskGUID: nothing but the CRC tells
        put(img, 2, bytes(len(array)))
    return img


def main():
    if len(sys.argv) == 4 and sys.argv[1] == "make":
        kind = sys.argv[2]
        if kind not in ("mbr", "gpt", "gpt-backup"):
            sys.exit(__doc__)
        img = make_mbr() if kind == "mbr" else make_gpt(kind == "gpt-backup")
        with open(sys.argv[3], "xb") as f:
            f.write(img)
    elif len(sys.argv) == 3 and sys.argv[1] == "crc":
        with open(sys.argv[2], "rb") as f:
            print("%08x" % zlib.crc32(f.read()))
    else:
        sys.exit(__doc__)


main()
