# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Read the disk images, and take a disk away from the running guest."""

import time

BLOCK = 512


def original(tag, lba):
    """A block as disk_image.py wrote it."""
    text = b"MK-UDI-DISK %d LBA %d\n" % (tag, lba)
    return text + bytes((lba * 131 + i * 7 + tag * 17) & 0xFF for i in range(len(text), BLOCK))


def check(guest, tag, writes, either=()):
    """Every block of a disk: the guest's data where it wrote, else the old."""
    data = (guest.run / f"disk{tag}.img").read_bytes()
    want = {}
    for lba, count, seed in writes:
        stream = guest.pattern(seed, 0, count * BLOCK)
        for i in range(count):
            want[lba + i] = stream[i * BLOCK:(i + 1) * BLOCK]
    blocks = len(data) // BLOCK
    guest.require(blocks == 2048, f"disk {tag} has {blocks} blocks")
    bad = [lba for lba in range(blocks) if lba not in either and
           data[lba * BLOCK:(lba + 1) * BLOCK] != want.get(lba, original(tag, lba))]
    guest.require(not bad, f"disk {tag}: wrong blocks {bad[:8]}")
    guest.passed(f"disk {tag}: all {blocks} blocks as expected, {len(want)} of them written")


def writes_of(match):
    """'lba+count=seed ...'"""
    out = []
    for item in match[1].split():
        place, seed = item.split("=")
        lba, count = place.split("+")
        out.append((int(lba), int(count), int(seed)))
    return out


def set_speed(guest):
    speed = int(guest.request(r"raw disk speed (\d+)", 60)[1])
    # total, read and write bytes, then the same for requests, per second
    reply = guest.monitor(f"block_set_io_throttle d5 {speed} 0 0 0 0 0")
    guest.require(not reply.strip(), f"throttling: {reply}")
    guest.answer()


def drive(guest):
    if guest.variant == "badimage":
        guest.wait_for("FAIL: lsi53c8xx DISK-A.*", 60)
        return
    for tag in (0, 1):
        check(guest, tag, writes_of(guest.request(f"written {tag}((?: \\S+)+)", 60)))
        guest.answer()
    set_speed(guest)
    set_speed(guest)
    # A write that timed out may have reached the disk or not.
    match = guest.request(r"written 5((?: \S+)+) maybe (\d+)", 60)
    check(guest, 5, writes_of(match), (int(match[2]),))
    guest.answer()
    guest.request("unplug", 60)
    guest.command("device_del", id="t6")
    # QEMU closes the image a little later. That lets throttled requests of the
    # other disks go early, so it must not happen in the next test.
    end = time.monotonic() + 20
    while any(drive["device"] == "d6" for drive in guest.command("query-block")):
        guest.require(time.monotonic() < end, "QEMU keeps the removed disk")
        time.sleep(0.05)
    guest.answer()
    set_speed(guest)
