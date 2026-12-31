# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Compare what the devices got, and what they show, with the requests."""

from collections import Counter
from pathlib import Path
import re

NAMES = [f"{bar}-{kind}" for bar in ("mmio", "portio")
         for kind in ("no-eventfd", "wildcard-eventfd", "datamatch-eventfd")]
WRITE = re.compile(r"memory_region_ops_write cpu \d+ mr \S+ addr (0x[0-9a-f]+) "
                   r"value (0x[0-9a-f]+) size (\d+) name 'pci-testdev-(mmio|portio)'")


def description(test):
    """Offset and expected value of a test."""
    return (0x80 if test > 2 else 0x800) + test, 0xCE if test % 3 == 1 else 0xFA


def expected(unit):
    """The writes that reach the device model, for all_tests() in test.c."""
    seen = Counter()
    for test in range(6):
        bar = "portio" if test > 2 else "mmio"
        offset, value = description(test)
        seen[bar, 0, test % 3] += 2                 # two selections
        # An eventfd takes the matching writes away. The wildcard matches all.
        if test % 3 == 0:
            seen[bar, offset, value] += 5 + 20 * unit + test
        if test % 3 != 1:
            seen[bar, offset, value ^ 0xFF] += 40 + 20 * unit + test
    return seen


def eventfds(pid):
    """The counts of a process's eventfds."""
    counts = []
    for info in Path(f"/proc/{pid}/fdinfo").iterdir():
        try:
            text = info.read_text()
        except FileNotFoundError:                   # closed meanwhile
            continue
        counts += [int(n, 16) for n in re.findall(r"^eventfd-count:\s*([0-9a-f]+)$", text, re.M)]
    return counts


def drive(guest):
    bars = []
    for slot in ("05", "07"):
        line = guest.wait_for(rf"pci 00:{slot}\.0 1b36:0005 .*"
                              r"bar0 mem ([0-9a-f]+)\+1000 bar1 io ([0-9a-f]+)\+100\b.*")
        bars.append({"mmio": int(line[1], 16), "portio": int(line[2], 16)})

    guest.request("trace on")
    guest.monitor("trace-event memory_region_ops_write on")
    guest.answer()
    guest.request("trace off")
    guest.monitor("trace-event memory_region_ops_write off")
    seen = [Counter(), Counter()]
    for match in WRITE.finditer((guest.run / "trace.log").read_text()):
        addr, value, size, bar = int(match[1], 16), int(match[2], 16), match[3], match[4]
        if bar == "portio":
            addr &= 0xFFFF                          # behind a window on virt
        length = 0x100 if bar == "portio" else 0x1000
        unit = next(i for i in (0, 1) if 0 <= addr - bars[i][bar] < length)
        guest.require(size == "1", f"a write of {size} bytes")
        seen[unit][bar, addr - bars[unit][bar], value] += 1
    for unit in (0, 1):
        guest.require(seen[unit] == expected(unit),
                      f"device {unit}: writes {seen[unit]}, not {expected(unit)}")
        guest.passed(f"device {unit} got the {sum(seen[unit].values())} writes expected")
    guest.answer()

    for step in ("after the long runs", "after the refusals"):
        shown = list(map(int, guest.request(r"selected (\d+) (\d+) (\d+) (\d+)").groups()))
        for unit in (0, 1):
            test, count = shown[2 * unit:2 * unit + 2]
            offset, value = description(test)
            want = (bytes((test, 1, 0, 0)) + offset.to_bytes(4, "little") +
                    value.to_bytes(4, "little") + count.to_bytes(4, "little") +
                    NAMES[test].encode()).ljust(48, b"\0")
            got = guest.memory(bars[unit]["mmio"], 48)
            guest.require(got == want, f"device {unit} shows {got}, not {want}")
        guest.passed(f"both devices show their test and count {step}")
        guest.answer()

    guest.request("eventfd")
    counts = eventfds(guest.vm.pid)
    # The driver writes in pieces of 2048. QEMU's own eventfds hold 0 or 1.
    written = [n for n in counts if n > 1]
    guest.require(len(written) == 1 and written[0] < 100000 and written[0] % 2048 == 0,
                  f"eventfds hold {counts}")
    guest.passed(f"an eventfd got {written[0]} writes")
    guest.answer()
