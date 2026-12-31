# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Compare the file behind the memory, and QEMU's record of the flushes."""

SIZE = 2 << 20
# (offset, bytes, seed), as in test.c
STORES = ((0, 1, 2), (4093, 10, 3), (65536, 70000, 4), (SIZE - 5, 5, 5))


def drive(guest):
    # The ranges that the driver reports are those that QEMU mapped.
    ranges = [(int(m[1], 16), int(m[2], 16)) for m in
              (guest.request("range ([0-9a-f]+) ([0-9a-f]+)"),)]
    guest.answer()
    m = guest.request("range ([0-9a-f]+) ([0-9a-f]+)")
    ranges.append((int(m[1], 16), int(m[2], 16)))
    want = {d["data"]["id"]: (d["data"]["memaddr"], d["data"]["size"])
            for d in guest.command("query-memory-devices")}
    guest.require(ranges == [want["pmem0"], want["pmem1"]], f"{ranges} is not {want}")
    guest.passed("both ranges are where QEMU has them")
    guest.answer()
    if guest.variant == "dead":
        guest.wait_for("PASS: pmem gives up .*", timeout=60)
        return

    def flushes():
        text = (guest.run / "trace.log").read_text()
        return [line.split()[-1] for line in text.splitlines()
                if "virtio_pmem_flush_done" in line]

    guest.request("stored")
    data = bytearray(guest.pattern(1, 0, SIZE))
    for at, size, seed in STORES:
        data[at:at + size] = guest.pattern(seed, 0, size)
    (guest.run / "expected.img").write_bytes(data)
    now = (guest.run / "pmem.img").read_bytes()
    done = flushes()
    guest.require(done == ["return=0"], f"flushes in QEMU: {done}")
    guest.passed("QEMU has flushed once")
    if now != data:
        at = next(i for i in range(SIZE) if now[i] != data[i])
        guest.answer(f"differs at {at}")
        return
    guest.passed(f"all {SIZE} bytes of the file as expected")
    guest.answer("same")

    guest.request("failed")
    done = flushes()
    guest.require(done == ["return=0", "return=-1", "return=-1"], f"flushes in QEMU: {done}")
    guest.passed("QEMU could not flush the second device")
    guest.answer()
