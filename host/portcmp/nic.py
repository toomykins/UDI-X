# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

"""The scenarios of every network driver. The port's description supplies the device:
CHIPS, speeds, link_speeds, endpoints, usb_ids, device, link, received, FAILURES."""
import random

import bus_usb


def frame(rng, size, to="ffffffffffff"):
    return bytes.fromhex(to) + bytes.fromhex("020000000001") + b"\x08\x00" + rng.randbytes(size - 14)


class Script:
    """Everything before "start" describes the device, everything after is an operation."""

    def __init__(self, port, chip, speed, seed, **late):
        self.port, self.chip, self.rng = port, chip, random.Random(seed)
        self.lines = [f"seed {seed}", f"speed {speed}", *bus_usb.descriptors(port, chip, speed),
                      *port.device(chip, **late), "start"]

    def add(self, *lines):
        self.lines += lines
        return self

    def link(self, speed, full=True):
        return self.add(*self.port.link(self.chip, speed, full), "run 2500")

    def tx(self, *sizes):
        return self.add(*(f"tx {frame(self.rng, s).hex()}" for s in sizes))

    def rx(self, *sizes, short=0, bits=0):
        """One transfer with frames of these sizes."""
        frames = [(frame(self.rng, s), bits) if bits else frame(self.rng, s) for s in sizes]
        data = self.port.received(frames, short)
        return self.add(f"in {self.bulk_in:02x} ok {data.hex()}", "run 10")

    def unplugged(self):
        return self.add("unplug", "run 1500")

    @property
    def bulk_in(self):
        return next(e[0] for e in self.port.endpoints(1) if e[0] & 0x80 and e[1] == 2)

    @property
    def bulk_out(self):
        return next(e[0] for e in self.port.endpoints(1) if not e[0] & 0x80 and e[1] == 2)

    def text(self):
        return "\n".join([*self.lines, "taken"]) + "\n"


def life(port, chip, speed, seed):
    s = Script(port, chip, speed, seed)
    best = port.link_speeds(chip)
    s.add("attach", "run 3000").link(best[0])
    s.tx(60, 61, 1514, port_boundary(port, speed)).rx(60).rx(60, 61, 1514, 64).rx(1514, 1514)
    s.add("promisc 1", "promisc 0", "allmulti 1", "allmulti 0")
    addresses = [bytes([0x01, 0x00, 0x5E, *s.rng.randbytes(3)]).hex() for _ in range(6)]
    s.add(f"multicast {' '.join(addresses[:1])}", f"multicast {' '.join(addresses)}", "multicast")
    for index, rate in enumerate(best):
        s.link(0).link(rate, bool(index % 2))
    for rate in best:			# it changes between two looks at it
        s.link(rate)
    s.add("down", "run 1500", "up", "run 2500").tx(100).rx(100)
    return s.add("detach", "run 1500")


def port_boundary(port, speed):
    """A frame that fills whole packets, which needs a zero-length packet after it."""
    size = next(e[2] for e in port.endpoints(speed) if not e[0] & 0x80 and e[1] == 2)
    return -(-(60 + port.TX_HEADER) // size) * size - port.TX_HEADER


def scenarios(port):
    """Names and scripts. The first word of a name is the chip, the second the speed."""
    for chip in port.CHIPS:
        usual = port.speeds(chip)[0]
        for speed in port.speeds(chip):
            for seed in (0, 1, 2) if speed == usual else (3,):
                yield f"{chip} {speed} life seed {seed}", life(port, chip, speed, seed)
        for name, late in port.LATE.items():
            if port.applies(name, chip):
                s = Script(port, chip, usual, 4, **late).add("attach", "run 3000")
                s.link(port.link_speeds(chip)[0])
                if name in port.STAYS_DOWN:	# the driver gave up, so there is no common end
                    s.add("note uncompared")
                yield f"{chip} {usual} late {name}", s.add("detach")
        s = Script(port, chip, usual, 7).add(*port.link(chip, port.link_speeds(chip)[0], True), "attach", "run 3000")
        yield f"{chip} {usual} linked at attach", s.tx(60).rx(60).add("detach")
        up = Script(port, chip, usual, 5).add("attach").link(port.link_speeds(chip)[0])
        base = list(up.lines)

        def again():
            up.lines = list(base)
            return up
        yield f"{chip} {usual} unplug idle", again().unplugged()
        yield f"{chip} {usual} unplug down", again().add("down").unplugged()
        for result in ("stall", "error", "timeout"):
            s = again().add(f"in {up.bulk_in:02x} {result} -", "run 500").rx(60)
            s.add(f"fail {up.bulk_out:02x} 0 {result}").tx(60).add("run 6000").tx(61).add("run 6000")
            yield f"{chip} {usual} bulk {result}", s.add("detach")
        s = again()
        for bits in port.RX_ERRORS:
            s.rx(70, bits=bits).rx(71)
        yield f"{chip} {usual} rx errors", s.add("detach")
        s = again()
        for short in port.RX_SHORT:
            s.rx(60, 80, short=short).rx(62)
        yield f"{chip} {usual} rx short", s.add("detach")
        for number, access in enumerate(port.FAILURES["attach"]):
            s = Script(port, chip, usual, 6)
            yield f"{chip} {usual} fail attach {number}", s.add(
                f"failreg {access} 0 {('stall', 'timeout')[number % 2]}", "note uncompared", "attach", "run 1500", "detach")
        for operation, accesses in port.FAILURES.items():
            if operation == "attach":
                continue
            for number, access in enumerate(accesses):
                s = again().add("down") if operation == "up" else again()
                s.add(f"failreg {access} 0 {('stall', 'timeout')[number % 2]}", "note uncompared", operation, "run 1500",
                      "down", "reset", *port.link(chip, 0, False), "note compared", "up", "run 1500")
                yield f"{chip} {usual} fail {operation} {number}", s.link(port.link_speeds(chip)[-1]).add("detach")
