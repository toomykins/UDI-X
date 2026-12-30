# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Compare the images with what the guest wrote, and slow the CF card down."""

# Keep in step with test.c: block, blocks, seed.
WRITES = [(0, 1, 11), (7, 13, 12), (100, 128, 13), (150, 3, 14), (1998, 5, 15)]
AFTER_ERROR = (1700, 1, 16)
LAST = (500, 9, 17)


def drive(guest):
    if guest.variant == "badimage":
        guest.wait_for("FAIL: CF card: block 1234, byte 300 is .*")
        return

    originals = {name: (guest.run / f"{name}.img.orig").read_bytes() for name in ("cf", "disk")}

    def compare(name, writes):
        want = bytearray(originals[name])
        for block, count, seed in writes:
            want[block * 512:(block + count) * 512] = guest.pattern(seed, block * 512, count * 512)
        guest.require((guest.run / f"{name}.img").read_bytes() == want, f"{name}.img is wrong")

    def limit(rate):
        reply = guest.monitor(f"block_set_io_throttle cf0 {rate} 0 0 0 0 0")
        guest.require(not reply, f"throttle: {reply}")

    def flushes():
        # A flush by the driver is one that the guest's device model made.
        for drive in guest.command("query-blockstats"):
            if drive.get("device") == "cf":
                return drive["stats"]["flush_operations"]
        raise RuntimeError("no statistics for the CF card")

    guest.request("written")
    compare("cf", WRITES)
    compare("disk", WRITES)
    guest.passed("both images hold the writes and nothing else")
    guest.answer()

    guest.request("stop the card")
    # The second read now takes 4 s. The driver gives up after 2 s. Longer
    # would not do: QEMU's AHCI blocks the guest until a cancelled read ends.
    limit(16 << 10)
    guest.answer()
    guest.request("restart the card")
    limit(0)
    guest.answer()

    guest.request("slow down the card")
    before = flushes()
    limit(128 << 10)
    guest.answer()
    guest.request("unbound")
    guest.require(flushes() == before + 1, "the unbind did not flush the CF card once")
    compare("cf", [*WRITES, AFTER_ERROR, LAST])
    compare("disk", WRITES)
    guest.passed("the last write was flushed at the unbind, both images are right")
    guest.answer()
