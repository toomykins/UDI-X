# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The host's side of the restart test. It makes the image and works out what must be in
it at the end. All the time it sends bytes to the UART, and every one must come back,
also while the disk's driver is stopped. client.c, echo.c and ../../supervisor.c are the
other side."""

import re
import statistics
import time

QEMU_ARGS = ["-chardev", "socket,id=wire,path=wire,server=on,wait=off",
             "-serial", "chardev:wire", "-global", "virtio-mmio.force-legacy=false",
             "-trace", "virtio_mmio_write_offset", "-trace", "virtio_blk_handle_read",
             "-trace", "virtio_blk_handle_write", "-trace", "virtio_blk_req_complete"]
TIMEOUT = 110
SEEDED = True

# What must go wrong with each fault. build.sh gives the name to the C code as
# FAULT_NAME. With `reset' the disk goes on at its old place in the queue, which is in new
# memory now. QEMU then refuses to work, sooner or later. If the first stop comes before
# the client has begun, the client never sees a disk.
AGAIN = r"supervisor: FAIL: a fault that nobody ordered|disk: PANIC: "
FAULTS = {
    "list": r"client: FAIL: request \d+ was never answered, the next answer is for \d+",
    "twice": r"client: FAIL: request \d+ was answered twice",
    "data": AGAIN,
    "stack": AGAIN,
    "reset": r"client: FAIL: request \d+ of type \d: status 4 |no request and no stop for \d+ s|"
             r"client did not say 'client: serial",
    "echo": r"byte 1000 from the UART is wrong or missing",
    "stray": r"the image differs from block 300 on",
}

BLOCK = 4096
SLOTS, AREA, SPARE, BUFFER = 8, 64, 3, 24       # as in client.c
BLOCKS = SLOTS * AREA + SPARE
STOPS, FAST = 100, 40           # as in supervisor.c, and how many with a fast disk
QUIET = 30                      # s without a new line of the supervisor or the client
SPEED, CHUNK = 11520, 40        # bytes a second (115200 baud), and at a time: over two FIFOs
# As in osdep/pd.h
PLACES = ("any", "register read", "register write", "register written", "alloc", "free",
          "interrupt", "interrupt done", "idle", "taking", "taken", "answering", "answered",
          "shown")


def prepare(run, pattern, fault):
    """Make the image. The result is the rest of QEMU's arguments."""
    (run / "disk.img").write_bytes(pattern(1, 0, BLOCKS * BLOCK))
    return ["-drive", "if=none,id=disk,format=raw,file=disk.img",
            "-device", "virtio-blk-device,drive=disk,bus=virtio-mmio-bus.0,serial=UDI-X-0003"]


def expected(pattern, steps):
    """The image after so many steps of each slot"""
    holds = [1] * BLOCKS
    for slot, count in enumerate(steps):
        for step in range(1, count, 4):
            size, place = pattern(77 + slot, 2 * step, 2)
            size = 1 + size % BUFFER
            start = slot * AREA + place % (AREA - size + 1)
            holds[start:start + size] = [1000 + SLOTS * step + slot] * size
    return b"".join(pattern(seed, block * BLOCK, BLOCK) for block, seed in enumerate(holds))


class Echo:
    """Sends bytes, and compares what comes back. QEMU's UART has no speed of its own, and
    its PDs have a higher priority than the disk's. With bytes all the time they take the
    whole CPU, and the disk stands still. So this is no faster than a real line, and after
    each chunk there is a pause as long as the chunk took."""

    def __init__(self, guest, wire):
        self.guest, self.wire = guest, wire
        self.sent = self.back = 0
        self.start = self.next = 0.0        # of the last chunk and the next one
        once = guest.pattern(7, 0, 65521)
        self.period, self.data = len(once), once + once[:CHUNK]

    def part(self, at, count):
        at %= self.period
        return self.data[at:at + count]

    def step(self, more=True):
        came = len(self.wire.data) - self.wire.taken
        if came:
            count = min(came, CHUNK)
            got, wanted = self.wire.take(count), self.part(self.back, count)
            if got != wanted:
                bad = next(i for i in range(count) if got[i:i + 1] != wanted[i:i + 1])
                raise RuntimeError(f"byte {self.back + bad} from the UART is wrong or missing")
            self.back += count
            if self.back == self.sent:
                now = time.monotonic()
                self.next = max(self.start + CHUNK / SPEED, 2 * now - self.start)
        if more and self.back == self.sent and time.monotonic() >= self.next:
            self.start = time.monotonic()
            self.wire.send(self.part(self.sent, CHUNK))
            self.sent += CHUNK
        elif not came:
            time.sleep(0.0002)

    def finish(self, timeout=10):
        end = time.monotonic() + timeout
        while self.back < self.sent and time.monotonic() < end:
            self.step(more=False)
        time.sleep(0.2)
        self.guest.require(self.back == self.sent == self.back + len(self.wire.data) - self.wire.taken,
                           f"{self.back} of {self.sent} bytes came back from the UART")


def run(guest):
    wire = guest.start()
    guest.wait_log("supervisor", f"supervisor: {STOPS} stops, seed {guest.seed}")
    guest.wait_log("echo", "echo: ready")
    guest.wait_log("client", f"client: serial UDI-X-0003, {BLOCKS} blocks")
    kernel = len(wire.take_all(0.2))
    echo = Echo(guest, wire)
    fast = load(guest, echo)
    echo.finish()
    guest.passed(f"all {echo.sent} bytes came back from the UART, after {kernel} of the kernel")
    guest.wait_log("client", f"client: all {BLOCKS} blocks read back")
    steps = [int(guest.wait_log("client", rf"client: slot {slot}: (\d+) steps")[1])
             for slot in range(SLOTS)]
    image(guest, steps)
    count = guest.wait_log("client", r"client: (\d+) requests, (\d+) answers: (\d+) done, "
                                     r"(\d+) errors, all sent again")
    sent, answers, done, errors = (int(n) for n in count.groups())
    guest.require(sent == answers == done + errors, f"wrong counts: {count[0]}")
    guest.passed(f"{sent} requests, each answered once: {done} done, {errors} with an error and "
                 "sent again")
    stops(guest, fast)
    device(guest)


def load(guest, echo):
    """Go on until the client is done. QEMU's disk is so fast that it has nothing left to
    do when the driver starts again. So after FAST stops we make it slow, and DMA from
    before a stop goes on after it. The result is the supervisor's log until then."""
    # Reading a whole log takes QEMU some time. The client's grows only at the end, and the
    # supervisor's with each stop. After the last one the client needs a few seconds.
    look, looks, fast, sizes, end = 0, 0, None, None, 0
    while True:
        echo.step()
        if time.monotonic() < look:
            continue
        now = [guest.words(guest.logs[name]["address"])[0] for name in ("supervisor", "client")]
        if now != sizes:
            end = time.monotonic() + QUIET
        guest.require(time.monotonic() < end, f"no request and no stop for {QUIET} s")
        if fast is None and f"stop {FAST} " in (text := guest.log("supervisor")):
            # No limit of bytes, 50 requests a second
            reply = guest.monitor("block_set_io_throttle disk 0 0 0 50 0 0")
            guest.require(not reply, f"QEMU does not slow the disk: {reply}")
            fast = text
        if looks % 20 == 0 or sizes and now[1] != sizes[1]:
            guest.check()
            if guest.log("client").endswith("client: done\n"):
                return fast
        sizes, looks, look = now, looks + 1, time.monotonic() + 0.1


def image(guest, steps):
    wanted, data = expected(guest.pattern, steps), (guest.run / "disk.img").read_bytes()
    guest.require(len(data) == len(wanted), f"the image has {len(data)} bytes")
    if data != wanted:
        block = next(i for i in range(len(wanted)) if data[i] != wanted[i]) // BLOCK
        raise RuntimeError(f"the image differs from block {block} on")
    guest.passed(f"all {len(wanted)} bytes of the image are as expected after {sum(steps)} steps")


def stops(guest, fast):
    text = guest.log("supervisor")
    guest.require(fast and text.startswith(fast), "the disk was never made slow")
    places = [int(place) for place in re.findall(r"stop \d+ at place (\d+),", text)]
    guest.require(len(places) == STOPS, f"{len(places)} stops, not {STOPS}")
    guest.passed(f"{STOPS} stops with seed {guest.seed}, by place: " + ", ".join(
        f"{name} {places.count(place)}" for place, name in enumerate(PLACES) if place in places))
    echoed = 0
    for disk, part in (("fast", fast), ("slow", text[len(fast):])):
        found = re.findall(r"supervisor: (\d+) us from the fault until a request was done, "
                           r"(\d+) bytes echoed", part)
        guest.require(found, f"no request was done after a stop, with the {disk} disk")
        times = [int(us) / 1000 for us, _ in found]
        echoed += sum(int(count) for _, count in found)
        guest.passed(f"{disk} disk: from a fault until a request was done, {len(times)} times: "
                     f"least {min(times):.1f}, median {statistics.median(times):.1f}, most "
                     f"{max(times):.1f} ms, in QEMU and not on a board")
    guest.require(echoed > 0, "no byte was echoed while the disk's driver was down")
    guest.passed(f"{echoed} bytes were echoed in these times")


def device(guest):
    """QEMU's account: had the disk still a read or write when the driver reset it?"""
    is_open = runs = resets = busy = 0
    for line in (guest.run / "qemu.log").read_text().splitlines():
        if line.startswith("virtio_blk_handle_"):
            is_open = 1                         # one at a time
        elif line.startswith("virtio_blk_req_complete"):
            is_open = 0
        elif match := re.match(r"virtio_mmio_write_offset .* offset 0x70 value 0x(\w+)", line):
            if runs and match[1] == "0":
                resets += 1
                busy += is_open
            runs = int(match[1], 16) & 4        # DRIVER_OK in the status
    guest.passed(f"the disk was reset {resets} times while it ran, {busy} times with a read or "
                 "write open")
    stats, = (drive["stats"] for drive in guest.command("query-blockstats")
              if drive["device"] == "disk")
    bad = {key: stats[key] for key in stats if re.match("(invalid|failed)_", key) and stats[key]}
    guest.require(not bad, f"QEMU counted {bad}")
