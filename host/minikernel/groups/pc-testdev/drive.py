# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Read the device's register and memory, and QEMU's trace of the writes."""

import re

MEMORY = 0xFF000000
WRITE = re.compile(r"memory_region_ops_write cpu \d+ mr \S+ addr (0x[0-9a-f]+) "
                   r"value (0x[0-9a-f]+) size (\d+) name 'pc-testdev-(\S+)'")


class Trace:
    """The writes since the last look, as (region, address, value, size)."""

    def __init__(self, guest):
        self.guest, self.at = guest, 0

    def switch(self, state):
        self.guest.monitor(f"trace-event memory_region_ops_write {state}")

    def new(self):
        text = (self.guest.run / "trace.log").read_text()
        part, self.at = text[self.at:], len(text)
        return [(m[4], int(m[1], 16), int(m[2], 16), int(m[3]))
                for m in WRITE.finditer(part)]


def pieces(region, base, number, size):
    """A 32-bit number in writes of size bytes."""
    data = number.to_bytes(4, "little")
    return [(region, base + i, int.from_bytes(data[i:i + size], "little"), size)
            for i in range(0, 4, size)]


def port(guest, fmt, addr):
    return int(guest.monitor(f"i /{fmt} {addr:#x}").split("=")[1], 16)


def drive(guest):
    trace = Trace(guest)
    if guest.variant == "masked":
        guest.request("trace on")
        trace.switch("on")
        guest.answer()
        guest.request("timed out")
        trace.switch("off")
        seen = trace.new()
        guest.require(seen == [("irq-line", 0x2005, level, 1) for level in (1, 0)],
                      f"writes {seen}")
        guest.passed("the timeout lowered the interrupt line")
        guest.answer()

        guest.request("trace on")
        trace.switch("on")
        guest.answer()
        guest.request("line low")
        seen = trace.new()
        guest.require(seen[0] == ("irq-line", 0x2005, 1, 1) and len(seen) > 1 and
                      set(seen[1:]) == {("irq-line", 0x2005, 0, 1)}, f"writes {seen}")
        guest.passed("the unbind lowered the interrupt line")
        guest.answer()
        return

    guest.request("trace on")
    trace.switch("on")
    guest.answer()
    number = int(guest.request("latch ([0-9a-f]+)")[1], 16)
    trace.switch("off")
    want = (pieces("ioport", 0xE0, 0x12345678, 4) + pieces("ioport", 0xE0, 0xFEDCBA98, 2) +
            pieces("ioport", 0xE0, 0x80FF017F, 1) + pieces("ioport-byte", 0xE8, number, 1))
    seen = trace.new()
    guest.require(seen == want, f"writes {seen}, not {want}")
    guest.require(port(guest, "1xw", 0xE0) == number, "register at 0xe0")
    guest.require([port(guest, "1xb", 0xE8 + i) for i in range(4)] ==
                  list(number.to_bytes(4, "little")), "register at 0xe8")
    guest.passed("the register got 11 writes and holds the last number")
    guest.answer()

    seed = int(guest.request(r"memory (\d+)")[1])
    guest.require(guest.memory(MEMORY, 0x10000) == guest.pattern(seed, 0, 0x10000),
                  "device memory")
    guest.passed("the device memory holds 65536 bytes as expected")
    trace.switch("on")
    guest.answer()

    line, count = map(int, guest.request(r"line (\d+) (\d+)").groups())
    trace.switch("off")
    seen = [w for w in trace.new() if w[0] != "iomem"]
    flushed = [w for w in seen if w[0] == "flush-page"]
    guest.require(len(flushed) == 3 and len(set(flushed)) == 1 and
                  flushed[0][1] == 0xE4 and flushed[0][2] % 4096 == 0, f"flushes {flushed}")
    # The last request that used the page left its 100 bytes in front.
    guest.require(guest.memory(flushed[0][2], 100) == guest.pattern(32, 0, 100),
                  f"the page at {flushed[0][2]:#x} is not the driver's")
    guest.passed(f"the device flushed the driver's page at {flushed[0][2]:#x}")
    guest.require([w for w in seen if w[0] != "flush-page"] ==
                  [("irq-line", 0x2000 + line, level, 1) for level in (1, 0)] * count,
                  f"writes {seen}")
    guest.passed(f"line {line} went up and down {count} times")
    guest.answer()
