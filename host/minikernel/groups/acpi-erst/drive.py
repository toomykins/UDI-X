# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The files behind the acpi-erst devices, from QEMU's docs/specs/acpi_erst.rst.

    drive.py RUN VARIANT    make log.erst

Each Store repeats what the guest does. The guest stops at some points, and
then the whole file has to be equal, byte for byte.
"""

from pathlib import Path
import struct
import sys

HEADER = struct.Struct("<8sIIHHI")      # then the record ID of each slot
KIB = 1024


class Store:
    def __init__(self, name, size, record_size):
        self.name, self.size, self.record_size = name, size, record_size
        self.slots = size // record_size
        used = HEADER.size + 8 * self.slots
        self.first = -(-used // record_size)
        self.ids = [0] * self.slots
        self.data = bytearray(size)

    def image(self):
        HEADER.pack_into(self.data, 0, b"ERSTSTOR", self.record_size,
                         self.first * self.record_size, 0x0100, 0,
                         sum(i != 0 for i in self.ids))
        struct.pack_into(f"<{self.slots}Q", self.data, HEADER.size, *self.ids)
        return bytes(self.data)

    def put(self, slot, ident, record):
        self.ids[slot] = ident
        self.data[slot * self.record_size:(slot + 1) * self.record_size] = \
            record.ljust(self.record_size, b"\xff")

    def write(self, ident, record):
        slot = self.ids.index(ident if ident in self.ids else 0, self.first)
        self.put(slot, ident, record)

    def clear(self, ident):
        self.ids[self.ids.index(ident)] = 0


def log_id(n):
    """All four 16-bit parts matter, and one ID has two that are all ones."""
    return 0x0001FFFF8000FFFF if n == 7 else (n + 1) * 0x9E3779B97F4A7C15 % 2**64


def log_length(n):
    return 8192 if n == 99 else 128 + n * 797 % 8000


def record(pattern, ident, length, seed):
    """A header with the fields that count. All else is a pattern."""
    data = bytearray(pattern(seed, 0, length))
    data[0:4] = b"CPER"
    data[6:10] = b"\xff" * 4
    data[20:24] = struct.pack("<I", length)
    data[96:104] = struct.pack("<Q", ident)
    return bytes(data)


def stores(pattern):
    """The three stores as the guest finds them."""
    big = Store("big", 4 * 1024 * KIB, 256 * KIB)
    log = Store("log", 16 * 1024 * KIB, 8 * KIB)
    small = Store("small", 32 * KIB, 4 * KIB)
    for n in range(100):
        data = record(pattern, log_id(n), log_length(n), 1000 + n)
        if n == 40:     # a length that no record can have
            data = data[:20] + struct.pack("<I", 64) + data[24:]
        if n == 41:     # not the ID that the store's list has for it
            data = data[:96] + struct.pack("<Q", 0x4141) + data[104:]
        log.put(log.first + 2 * n, log_id(n), data)
    return big, log, small


def drive(guest):
    big, log, small = stores(guest.pattern)

    def same(what):
        for store in (big, log, small):
            image, got = store.image(), (guest.run / f"{store.name}.erst").read_bytes()
            at = next((i for i in range(0, store.size, KIB)
                       if image[i:i + KIB] != got[i:i + KIB]), None)
            guest.require(at is None and len(got) == store.size,
                          f"{what}: {store.name}.erst differs in the KiB at {at}")
        guest.passed(f"{what}: all three files are as expected")
        guest.answer()

    if guest.variant == "corrupt":
        guest.wait_for(r"FAIL: erst log: record 20 .*")
        return

    guest.request("log read")
    same("log read")

    def write(store, ident, length, seed):
        store.write(ident, record(guest.pattern, ident, length, seed))

    guest.request("log changed")
    write(log, log_id(3), 5001, 2)
    log.clear(log_id(5))
    write(log, log_id(100), 130, 3)
    guest.require(log.ids.index(log_id(100)) == log.first + 1, "slot of the new record")
    same("log changed")

    guest.request("small full")
    for n, length in enumerate((128, 129, 130, 131, 2048, 2049, 4096)):
        write(small, n + 1, length, 10 + n)
    guest.require(0 not in small.ids[small.first:], "small is not full")
    same("small full")

    guest.request("small reused")
    write(small, 4, 4095, 20)
    small.clear(3)
    write(small, 9, 777, 21)
    guest.require(small.ids[small.first:] == [1, 2, 9, 4, 5, 6, 7], "slots of small")
    same("small reused")

    guest.request("big written")
    for n, length in enumerate((262144, 65535, 2047, 6144)):
        write(big, 2**32 * (n + 1), length, 30 + n)
    same("big written")

    guest.request("refused")
    same("refused")
    guest.request("gone and back")
    same("gone and back")

    guest.request("unbound")
    for n in range(3):          # the other three were terminated
        write(big, 0x200 + n, 200, 50 + n)
    same("unbound")
    for store in (big, log, small):
        (guest.run / f"{store.name}.want").write_bytes(store.image())


def main():
    """Make log.erst. The other two files are QEMU's to create."""
    run, variant = Path(sys.argv[1]), sys.argv[2]
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    sys.dont_write_bytecode = True
    from drive_group import pattern
    log = stores(pattern)[1]
    image = bytearray(log.image())
    if variant == "corrupt":
        image[(log.first + 2 * 20) * log.record_size + 1000] ^= 0x10
    with open(run / "log.erst", "wb") as file:
        file.truncate(log.size)         # with holes, to save disk space
        for at in range(0, log.size, 4 * KIB):
            if any(image[at:at + 4 * KIB]):
                file.seek(at)
                file.write(image[at:at + 4 * KIB])


if __name__ == "__main__":
    main()
