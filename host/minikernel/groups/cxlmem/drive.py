# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Look at the files behind the devices, and make QEMU report events, errors and
poison. The numbers are also in test.c."""

M0 = "/machine/peripheral/m0"
LABELS = 128 << 10
# (offset, bytes), as in test.c. The seeds count from 10.
PIECES = ((0, 1), (5, 2039), (2047, 2041), (5000, 9001), (LABELS - 7, 7))


# The header log has 16 words. QEMU stores 32, and the last two hit the first two
# decoder registers, so these have to be what is there.
AFTER_LOG = [0] * 14 + [0x312, 0]


def media_event(guest, log, dpa, **more):
    guest.command("cxl-inject-general-media-event", path=M0, log=log, flags=1, dpa=dpa,
                  descriptor=3, type=2, transaction_type=4, **more)


def drive(guest):
    if guest.variant:
        return

    guest.request("labels")
    data = bytearray(guest.pattern(1, 0, LABELS))
    for i, (at, size) in enumerate(PIECES):
        data[at:at + size] = guest.pattern(10 + i, 0, size)
    now = (guest.run / "labels0.img").read_bytes()
    guest.require(now == data, "the label file differs")
    guest.require((guest.run / "labels1.img").read_bytes() == guest.pattern(2, 0, LABELS),
                  "the other device's labels changed")
    guest.passed(f"all {LABELS} bytes of the label file as expected")
    guest.answer()

    guest.request("events")
    media_event(guest, "failure", 0x12345678000, channel=7, rank=9, device=0xABCDEF,
                component_id="udi-x part 1")
    for i in range(11):
        media_event(guest, "warning", 0x1000 * i)
    guest.answer()

    guest.request("errors")
    guest.command("cxl-inject-uncorrectable-errors", path=M0, errors=[
        {"type": "mem-data-ecc", "header": [0xA0000000 + i for i in range(16)] + AFTER_LOG},
        {"type": "internal", "header": [0xB0000000 + i for i in range(16)] + AFTER_LOG}])
    guest.command("cxl-inject-correctable-error", path=M0, type="crc-threshold")
    guest.answer()

    guest.request("poison")
    guest.command("cxl-inject-poison", path=M0, start=(256 << 20) + 0x4000, length=0xC0)
    guest.answer()

    guest.request("cleared")
    with open(guest.run / "pmem.img", "rb") as file:
        data = file.read(1 << 20)
    line = data[0x4040:0x4080]
    guest.require(any(line), "the line with the poison was not written")
    guest.require(not any(data[:0x4040]) and not any(data[0x4080:]),
                  "the memory file differs elsewhere")
    if guest.command("query-version")["qemu"]["major"] >= 9:
        guest.require(line == guest.pattern(30, 0, 64), "the line has other data")
        guest.passed("the memory file has the 64 bytes that replaced the poison")
    else:
        # QEMU 8.2.2 writes 64 bytes from its own stack in place of the data.
        guest.passed("the right line of the memory file was written, its data not checked")
    guest.answer()

    guest.request("sanitized")
    guest.require((guest.run / "labels1.img").read_bytes() == bytes(LABELS),
                  "the label file is not empty")
    data = bytearray(guest.pattern(1, 0, LABELS))
    for i, (at, size) in enumerate(PIECES):
        data[at:at + size] = guest.pattern(10 + i, 0, size)
    guest.require((guest.run / "labels0.img").read_bytes() == data,
                  "the other device was sanitized too")
    guest.passed("only the sanitized device's label file is empty")
    guest.answer()
