# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

"""The scenarios of every network driver. The port's description supplies the device:
CHIPS, REFUSED, speeds, link_speeds, endpoints, usb_ids, device, link, received, interrupt, FAILURES."""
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

    def tx_at_once(self, *sizes):
        """The stack has all of them before the driver has sent the first."""
        return self.add("tx " + " ".join(frame(self.rng, s).hex() for s in sizes))

    def arrives(self, *sizes, **how):
        """One transfer with frames of these sizes. how: see received() of the port."""
        data = self.port.received([frame(self.rng, s) for s in sizes], self.rng, **how)
        return self.add(f"in {self.bulk_in:02x} ok {data.hex() or '-'}")

    def rx(self, *sizes, **how):
        return self.arrives(*sizes, **how).add("run 10")

    def groups(self, count):
        return self.add(" ".join(["multicast", *(bytes([1, 0, 0x5E, *self.rng.randbytes(3)]).hex() for _ in range(count))]))

    def unplugged(self):
        return self.add("unplug", "run 1500")

    @property
    def bulk_in(self):
        return next(e[0] for e in self.port.endpoints(1) if e[0] & 0x80 and e[1] == 2)

    @property
    def bulk_out(self):
        return next(e[0] for e in self.port.endpoints(1) if not e[0] & 0x80 and e[1] == 2)

    @property
    def interrupt_in(self):
        return next((e[0] for e in self.port.endpoints(1) if e[1] == 3), None)

    def text(self):
        return "\n".join([*self.lines, "taken"]) + "\n"


def life(port, chip, speed, seed):
    s = Script(port, chip, speed, seed)
    best = port.link_speeds(chip)
    s.add("attach", "run 3000").link(best[0])
    s.tx(42, 60, 61, 1514, port_boundary(port, speed)).rx(60).rx(60, 61, 1514, 64).rx(1514, 1514)
    s.add("promisc 1", "promisc 0", "allmulti 1", "allmulti 0").groups(1).groups(6).groups(0)
    for index, rate in enumerate(best):
        s.link(0).link(rate, bool(index % 2)).tx(65).rx(66)
    for rate in best:			# it changes between two looks at it
        s.link(rate).tx(67).rx(68)
    s.add("down", "run 1500", "up", "run 2500").tx(100).rx(100)
    return s.add("detach", "run 1500")


def port_boundary(port, speed):
    """A frame that fills whole packets, which needs a zero-length packet after it."""
    size = next(e[2] for e in port.endpoints(speed) if not e[0] & 0x80 and e[1] == 2)
    return -(-(60 + port.TX_HEADER) // size) * size - port.TX_HEADER


def running(port, chip, speed):
    """What a running interface meets, each from the same start."""
    best = port.link_speeds(chip)[0]

    def up():
        return Script(port, chip, speed, 5).add("attach").link(best)
    yield "unplug idle", up().unplugged()
    yield "unplug down", up().add("down").unplugged()
    yield "detach down", up().add("down", "run 1500", "detach")
    for result in ("stall", "error", "timeout"):
        s = up()
        s.add(f"in {s.bulk_in:02x} {result} -", "run 500").rx(60)
        s.add(f"fail {s.bulk_out:02x} 0 {result}").tx(60).add("run 6000").tx(61).add("run 6000")
        yield f"bulk {result}", s.add("detach")
        s = up()
        for _ in range(36):			# more than any driver bears in a row, for all its transfers
            s.add(f"in {s.bulk_in:02x} {result} -", "run 300")
        yield f"bulk many {result}", s.rx(60).add("detach")
    # The filter is set while the interface is down, and has to be there after the start.
    s = up().add("down", "promisc 1").groups(3).add("up", "run 2500").link(best).tx(60).rx(60)
    s.add("down", "promisc 0", "up", "run 2500", "down", "allmulti 1", "up", "run 2500", "allmulti 0")
    yield "filter while down", s.add("detach")
    s = up().groups(32).add("allmulti 1", "promisc 1", "allmulti 0", "promisc 0").groups(2)
    yield "32 groups", s.add("detach")
    yield "many groups", up().groups(33).groups(40).groups(0).add("detach")
    # Frames wait for the link. What waited goes out with the next frame at the latest.
    s = Script(port, chip, speed, 5).add("attach", "run 3000").tx(60).add("run 1000").link(best).tx(61).rx(60)
    yield "no link", s.link(0).tx(62).add("run 1000").link(best).tx(63).add("detach")
    yield "tx at once", up().tx_at_once(60, 61, 62, 1514, 63, 1000, *range(70, 78)).tx(60).add("detach")
    s = up()
    for size in range(60, 72):
        s.arrives(size, 90 + size)
    yield "rx at once", s.add("run 10").rx(60).add("detach")
    for number, how in enumerate(port.RX_ODD):
        sizes = how.get("sizes", (60, 80))
        s = up()
        for _ in range(6):			# more than there are transfers
            s.rx(*sizes, **{k: v for k, v in how.items() if k not in ("name", "sizes")})
        yield f"rx {how['name']}", s.rx(62).add("detach")
    if s.interrupt_in:
        s = up()
        for text in port.interrupt(chip, True), port.interrupt(chip, False), "", port.interrupt(chip, True):
            s.add(f"in {s.interrupt_in:02x} ok {text or '-'}", "run 1500")
        for result in ("stall", "error", "timeout"):
            s.add(f"in {s.interrupt_in:02x} {result} -", "run 500")
        yield "interrupt endpoint", s.tx(60).rx(60).add("detach")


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
        for name, s in running(port, chip, usual):
            yield f"{chip} {usual} {name}", s
        for operation, accesses in port.FAILURES.items():
            for number, access in enumerate(accesses):
                failure = f"failreg {access} 0 {('stall', 'timeout')[number % 2]}"
                if operation == "attach":
                    s = Script(port, chip, usual, 6).add(failure, "note uncompared", "attach", "run 1500")
                else:
                    s = Script(port, chip, usual, 5).add("attach").link(port.link_speeds(chip)[0])
                    if operation == "up":
                        s.add("down")
                    s.add(failure, "note uncompared", operation, "run 1500", "down", "reset", *port.link(chip, 0, False),
                          "note compared", "up", "run 1500").link(port.link_speeds(chip)[-1])
                yield f"{chip} {usual} fail {operation} {number}", s.add("detach")


def refusals(port):
    """Chips that the port has to refuse without a write to them."""
    for chip in port.REFUSED:
        s = Script(port, chip, port.speeds(chip)[0], 1)
        yield f"{chip} refused", s.add("attach", "run 1500", "detach").text(), "UP attach failed"
