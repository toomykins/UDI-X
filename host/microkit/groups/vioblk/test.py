# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The host's side of the disk test: it makes the two images, works out what must be in
them at the end, and asks QEMU what the disks were told to do. client.c is the other
side and has the same steps."""

QEMU_ARGS = ["-chardev", "socket,id=wire,path=wire,server=on,wait=off",
             "-serial", "chardev:wire", "-global", "virtio-mmio.force-legacy=false"]
TIMEOUT = 100

# What must go wrong with each fault. build.sh gives the name to the C code as
# FAULT_NAME, except for `irq' (another interrupt number), and `image' and `writable'
# (below). `offset' and `reread' take a check away, and then the client can stop the
# driver's PD. Only the debug kernel says that it has.
STOPPED = r"seL4 stopped disk after a fault"
FAULTS = {
    "irq": r"client did not say 'client: rw: serial",
    "image": r"client: FAIL: block 513 of the writable disk is wrong at byte 100",
    "stray": r"the writable image differs from block 300 on",
    "flush": r"QEMU counted \{.*'flush': 0.*\} for rw",
    "writable": r"client: FAIL: request \d+ of type 1: .* status 0 and 1 blocks, not 2 and 0",
    "range": r"client: FAIL: request \d+ of type \d: ",
    "offset": STOPPED + r"|client did not say 'client: \S+ bad requests refused",
    "index": r"client: FAIL: \d+ requests taken with an index of ",
    "reread": STOPPED + r"|client did not say 'client: a request changed",
}

BLOCK = 4096
SLOTS, AREA, SPARE, BUFFER, STEPS, ROUNDS = 8, 64, 3, 24, 24, 2      # as in client.c
BLOCKS = SLOTS * AREA + SPARE
RO_BLOCKS = 256
LEFT_OVER = 3 * 512             # bytes after the last whole block
STATUS = (0x0a000070, 0x0a001070)       # of the virtio devices in slots 0 and 8
IRQS = (48, 56)


def prepare(run, pattern, fault):
    """Make the images. The result is the rest of QEMU's arguments."""
    image = bytearray(pattern(1, 0, BLOCKS * BLOCK + LEFT_OVER))
    if fault == "image":
        image[513 * BLOCK + 100] ^= 1
    (run / "rw.img").write_bytes(image)
    (run / "ro.img").write_bytes(pattern(2, 0, RO_BLOCKS * BLOCK))
    protect = "off" if fault == "writable" else "on"
    return ["-drive", "if=none,id=rw,format=raw,file=rw.img",
            "-device", "virtio-blk-device,drive=rw,bus=virtio-mmio-bus.0,serial=UDI-X-0001",
            "-drive", f"if=none,id=ro,format=raw,file=ro.img,readonly={protect}",
            "-device", "virtio-blk-device,drive=ro,bus=virtio-mmio-bus.8,serial=UDI-X-0002"]


def expected(pattern):
    """What the client must have written: the image, and the number of blocks."""
    holds, written = [1] * BLOCKS, 0

    def write(seed, block, count):
        nonlocal written
        holds[block:block + count] = [seed] * count
        written += count

    for number in range(1, ROUNDS + 1):
        for slot in range(SLOTS):
            for step in range((number - 1) * STEPS, number * STEPS):
                if step % 4 == 1:
                    size, place = pattern(77 + slot, 2 * step, 2)
                    count = 1 + size % BUFFER
                    write(1000 + slot * 64 + step, slot * AREA + place % (AREA - count + 1), count)
        write(5000 + number, number, 16)        # before the unbind
    image = b"".join(pattern(seed, block * BLOCK, BLOCK) for block, seed in enumerate(holds))
    return image + pattern(1, BLOCKS * BLOCK, LEFT_OVER), written


def run(guest):
    wire = guest.start()
    guest.wait_log("client", rf"client: rw: serial UDI-X-0001, {BLOCKS} blocks, "
                             "sectors of 512 bytes")
    guest.wait_log("client", rf"client: ro: serial UDI-X-0002, {RO_BLOCKS} blocks, "
                             "sectors of 512 bytes")
    guest.passed(f"{len(wire.take_all())} bytes from the {guest.config} kernel, "
                 "and both disks are there")
    guest.wait_log("client", r"client: \d+ requests, up to 8 of them waiting, all as expected")
    guest.wait_log("client", r"client: \d+ bad requests refused, \d+ good ones .*")
    guest.wait_log("client", "client: 8 impossible indexes and a plug, and nothing was .*")
    guest.wait_log("client", "client: a request changed while it was carried out, without effect")
    guest.wait_log("client", "client: rubbish in the queues 200 times, .*")
    guest.wait_log("client", "client: the driver's PD works as before, .*")
    guest.wait_log("client", "client: the driver refused a write to the read-only disk, .*")
    guest.wait_log("client", "client: unbound with 8 requests open, .*")
    guest.wait_log("client", r"client: \d+ requests, up to 8 of them waiting, all as expected")
    guest.wait_log("client", "client: unbound with 8 requests open, .*")
    guest.wait_log("client", f"client: all {BLOCKS} blocks read back")
    totals = [guest.wait_log("client", rf"client: {name}: (\d+) blocks read, (\d+) written, "
                                       r"(\d+) flushes, (\d+) interrupts") for name in ("rw", "ro")]
    guest.wait_log("client", "client: done, .*")
    images(guest)
    counts(guest, [[int(n) for n in total.groups()] for total in totals])
    # 15: the driver runs. The second one also shows that we look in the right place.
    status = [guest.words(address)[0] for address in STATUS]
    guest.require(status == [0, 15], f"the status of the disks is {status} after the unbind")
    guest.passed("the driver has reset the disk that it was unbound from, and not the other")


def images(guest):
    image, _ = expected(guest.pattern)
    data = (guest.run / "rw.img").read_bytes()
    guest.require(len(data) == len(image), f"the writable image has {len(data)} bytes")
    if data != image:
        block = next(i for i in range(len(image)) if data[i] != image[i]) // BLOCK
        raise RuntimeError(f"the writable image differs from block {block} on")
    guest.passed(f"all {len(image)} bytes of the writable image are as expected")
    guest.require((guest.run / "ro.img").read_bytes() == guest.pattern(2, 0, RO_BLOCKS * BLOCK),
                  "the read-only image has changed")
    guest.passed("the read-only image is unchanged")


def counts(guest, totals):
    """The client's counts against QEMU's. A request that was refused before it came to
    the disk, or one too many, would show here."""
    _, written = expected(guest.pattern)
    guest.require(totals[0][1] == written, f"the client wrote {totals[0][1]} blocks, not {written}")
    stats = {drive["device"]: drive["stats"] for drive in guest.command("query-blockstats")}
    for name, irq, (read, wrote, flushes, interrupts) in zip(("rw", "ro"), IRQS, totals):
        seen = {"read": stats[name]["rd_bytes"], "written": stats[name]["wr_bytes"],
                "flush": stats[name]["flush_operations"],
                "bad": sum(stats[name][f"{kind}_{op}_operations"]
                           for kind in ("invalid", "failed") for op in ("rd", "wr", "flush"))}
        wanted = {"read": read * BLOCK, "written": wrote * BLOCK, "flush": flushes, "bad": 0}
        guest.require(seen == wanted, f"QEMU counted {seen} for {name}, the client {wanted}")
        taken = guest.acknowledged(irq)
        guest.require(interrupts == taken, f"{name}: {interrupts} interrupts, but QEMU had {taken}")
        guest.passed(f"{name}: QEMU also counted {read} blocks read, {wrote} written, "
                     f"{flushes} flushes and {interrupts} interrupts")
