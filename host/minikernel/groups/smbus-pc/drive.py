# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Use the SMBus controller behind the driver's back and watch the bus.

While the guest waits for an answer its driver is idle. Then this script can
run transfers of its own through QEMU's monitor. It fills an EEPROM before the
driver reads it and reads one that the driver has written.
"""

import re

STS, CNT, CMD, ADD, D0 = 0, 2, 3, 4, 5
BYTE_DATA, START = 0x08, 0x40
DONE = 0x02


class Controller:
    def __init__(self, guest, base):
        self.guest, self.base = guest, base

    def put(self, reg, value):
        self.guest.monitor(f"o /1xb {self.base + reg:#x} {value:#x}")

    def get(self, reg):
        return int(self.guest.monitor(f"i /1xb {self.base + reg:#x}").split("=")[1], 16)

    def byte(self, slave, offset, value=None):
        """Read Byte, or Write Byte if there is a value."""
        self.put(ADD, slave << 1 | (value is None))
        self.put(CMD, offset)
        if value is not None:
            self.put(D0, value)
        self.put(CNT, BYTE_DATA | START)
        status = [self.get(STS), self.get(STS)]  # the first read starts it
        self.guest.require(status[1] == DONE, f"host transfer: status {status}")
        self.put(STS, DONE)
        return self.get(D0)


def image(guest, pieces):
    """An EEPROM of zeroes with some patterns. A "c" piece has a count in front."""
    data = bytearray(256)
    for piece in pieces.split():
        kind, at, seed, count = piece[0], *(int(n) for n in piece[1:].split(":"))
        part = guest.pattern(seed, 0, count)
        if kind == "c":
            part = bytes([count]) + part
        data[at:at + len(part)] = part
    guest.require(len(data) == 256, "pieces fit in the EEPROM")
    return bytes(data)


def wire(guest, start):
    """The bus traffic since start, one string per START or repeated START."""
    out = []
    for line in (guest.run / "trace.log").read_text()[start:].splitlines():
        if m := re.search(r"i2c_event (start|start_async)\(addr:0x(..)\)", line):
            out.append(m[2] + (" w" if m[1] == "start" else " r"))
        elif m := re.search(r"i2c_(?:send|recv) .* data:0x(..)", line):
            out[-1] += " " + m[1]
        elif "finish(" in line:
            out[-1] += " P"
    return out


# What the guest's echo() must put on the bus. "P" is a STOP.
ECHO = ["42 w a1 b2 c3 P", "42 r a1 P", "42 w 5e", "42 r 5e b2 P", "42 w d4 P", "42 r d4 P"]
ECHO_ICH9 = ["42 w 77", "42 r 77 b2 c3 ff ff P"]


def drive(guest):
    bar = guest.wait_for(r"pci 00:(?:01|1f)\.3 8086:(?:7113|2930) .* bar4 io ([0-9a-f]+)\+.*")
    host = Controller(guest, int(bar[1], 16))
    ich9 = guest.variant in ("q35", "smi")
    trace = guest.run / "trace.log"

    guest.request("scanned")
    probed = re.findall(r"smbus_transaction addr=0x(..) prot=0x(..)", trace.read_text())
    guest.require(probed == [(f"{a:02x}", "00") for a in range(0x08, 0x78)],
                  "one Quick Command to each address")
    guest.passed("the scan sent one Quick Command to each address")
    # The interrupt preprocessing resets just the bit that it has found. The
    # driver's other writes to the status register have more bits.
    acks = re.findall(r"smbus_ioport_writeb \[0x0000\] <- val=0x(02|04)\b", trace.read_text())
    want = {"02": 10, "04": 102} if guest.variant == "q35" else {}
    guest.require({bit: acks.count(bit) for bit in acks} == want,
                  f"interrupts acknowledged: {len(acks)}")
    # ICH9's semaphore reads as free in QEMU. The driver has to give it back
    # each time: once at bind and in each interrupt.
    freed = len(re.findall(r"smbus_ioport_writeb \[0x0000\] <- val=0x40\b", trace.read_text()))
    want = {"q35": 1 + 112, "smi": 1}.get(guest.variant, 0)
    guest.require(freed == want, f"semaphore released {freed} times, not {want}")
    guest.answer()

    slave, seed = (int(n) for n in guest.request(r"fill (\d+) (\d+)").groups())
    data = bytearray(guest.pattern(seed, 0, 256))
    if guest.variant == "corrupt":
        data[200] ^= 0x10
    for offset, value in enumerate(data):
        host.byte(slave, offset, value)
    guest.answer()
    if guest.variant == "corrupt":
        guest.wait_for(r"FAIL: smbus: EEPROM.*")
        return

    slave, pieces = guest.request(r"compare (\d+) (.*)").groups()
    got = bytes(host.byte(int(slave), offset) for offset in range(256))
    guest.require(got == image(guest, pieces), f"EEPROM {slave}: {got.hex()}")
    guest.passed("the host reads what the driver wrote to the EEPROM")
    guest.answer()

    guest.request("watch")
    start = len(trace.read_text())
    guest.answer()
    guest.request("watched")
    seen, want = wire(guest, start), ECHO + (ECHO_ICH9 if ich9 else [])
    guest.require(seen == want, f"on the bus: {seen}")
    guest.passed(f"{len(want)} STARTs, the bytes and STOPs on the bus as expected")
    guest.answer()

    # A transfer that somebody else has started. QEMU reports it busy once.
    guest.request("occupy")
    host.put(ADD, 0x50 << 1 | 1)
    host.put(CNT, BYTE_DATA | START)
    guest.answer()
