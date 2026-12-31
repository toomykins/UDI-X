# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

"""The scenarios of every wireless station driver whose MAC layer is in software.

Operations of the script beside those of README.md:

    firmware HEX                    the file that both drivers get
    attach, detach, unplug, up, down
    channel N                       the stack scans there
    join BSSID AID INTERVAL SLOT PREAMBLE   authentication, association and RUN, short slot 0|1,
                                    short preamble 0|1
    key pair|group ID HEX           CCMP, for a driver with ciphers in hardware
    tx RATE HEX                     an 802.11 frame, data at this rate in units of 500 kbit/s

The port's description supplies the device: usb_ids, endpoints, device, firmware, received, AIR, LATE,
REPORT (the read of a sent frame's outcome, if there is one)."""
import random
import struct

import bus_usb

STATION = bytes.fromhex("020000000002")
NETWORK = bytes.fromhex("020000000001")
EVERYBODY = b"\xff" * 6
RATES = (2, 4, 11, 22, 12, 18, 24, 36, 48, 72, 96, 108)


def data(rng, size, sequence=0, qos=False, to=NETWORK, protected=False):
    """From the station through the network. size: of the body."""
    control = 0x0108 | (0x80 if qos else 0) | (0x4000 if protected else 0)
    header = struct.pack("<HH6s6s6sH", control, 0, NETWORK, STATION, to, sequence << 4 & 0xFFFF)
    return header + (b"\0\0" if qos else b"") + rng.randbytes(size)


def management(rng, subtype, size, to=NETWORK, bssid=NETWORK, sequence=0):
    return struct.pack("<HH6s6s6sH", subtype << 4, 0, to, STATION, bssid, sequence << 4 & 0xFFFF) + rng.randbytes(size)


def from_network(rng, size, sequence=0, qos=False, to=STATION, protected=False):
    control = 0x0208 | (0x80 if qos else 0) | (0x4000 if protected else 0)
    header = struct.pack("<HH6s6s6sH", control, 0, to, NETWORK, NETWORK, sequence << 4 & 0xFFFF)
    return header + (b"\0\0" if qos else b"") + rng.randbytes(size)


def beacon(rng, sequence=0):
    return struct.pack("<HH6s6s6sH", 0x80, 0, EVERYBODY, NETWORK, NETWORK, sequence << 4 & 0xFFFF) + rng.randbytes(60)


class Script:
    def __init__(self, port, seed, **late):
        self.port, self.rng, self.sequence = port, random.Random(seed), 0
        self.lines = [f"seed {seed}", f"speed {port.SPEED}", *bus_usb.descriptors(port, port.CHIPS[0], port.SPEED),
                      *port.device(**late), f"firmware {port.firmware().hex()}", "start"]

    def add(self, *lines):
        self.lines += lines
        return self

    def mark(self, name):
        return self.add(f"mark {name}")

    def ready(self):
        """Attached and started."""
        return self.add("attach", "up")

    def joined(self, channel=6, slot=1, preamble=1):
        return self.ready().add(f"channel {channel}", f"join {NETWORK.hex()} 1 100 {slot} {preamble}")

    def tx(self, size=60, rate=22, **how):
        self.sequence += 1
        return self.add(f"tx {rate} {data(self.rng, size, self.sequence, **how).hex()}")

    def tx_management(self, subtype, size=30, **how):
        self.sequence += 1
        return self.add(f"tx 0 {management(self.rng, subtype, size, sequence=self.sequence, **how).hex()}")

    def arrives(self, frame, **how):
        return self.add(f"in {self.bulk_in:02x} ok {self.port.received(frame, self.rng, **how).hex() or '-'}", "run 5")

    def seconds(self, count, sends=True):
        """A quiet network: beacons, and a frame each way every second."""
        for second in range(count):
            for part in range(4):
                self.arrives(beacon(self.rng, second * 4 + part)).add("run 240")
            if sends:
                self.tx(84, 22).arrives(from_network(self.rng, 84, second))
        return self

    @property
    def bulk_in(self):
        return next(e[0] for e in self.port.endpoints(1) if e[0] & 0x80 and e[1] == 2)

    @property
    def bulk_out(self):
        return [e[0] for e in self.port.endpoints(1) if not e[0] & 0x80 and e[1] == 2]

    def text(self):
        return "\n".join([*self.lines, "taken"]) + "\n"


def life(port, seed):
    """All the points at which both drivers have to have reached the same state."""
    s = Script(port, seed).ready().mark("init")
    for channel in (1, 6, 11, 13, 3):
        s.add(f"channel {channel}").mark(f"channel {channel}")
    s.tx_management(4, to=EVERYBODY, bssid=EVERYBODY)			# probe request
    s.add("channel 6").arrives(beacon(s.rng))
    s.add(f"join {NETWORK.hex()} 1 100 1 1").mark("associated")
    s.tx_management(11, 6).tx_management(0)				# authentication, association
    s.add("key pair 0 " + s.rng.randbytes(16).hex(), "key group 1 " + s.rng.randbytes(16).hex()).mark("keys")
    s.tx().arrives(from_network(s.rng, 60)).mark("data")
    s.add("down").mark("down")
    s.add("up", "channel 6", f"join {NETWORK.hex()} 1 100 1 1").mark("associated again").tx()
    return s.add("detach")


def scenarios(port):
    for seed in (0, 1, 2):
        yield f"life seed {seed}", life(port, seed)
    for slot, preamble in ((0, 0), (0, 1), (1, 0)):
        s = Script(port, 0).joined(slot=slot, preamble=preamble).mark("associated").tx(60, 4).tx(60, 12)
        yield f"network slot {slot} preamble {preamble}", s.add("detach")
    s = Script(port, 0).joined()
    for rate in RATES:
        s.tx(100, rate)
    for size in (0, 1, 2, 3, 1500, 2000, *range(455, 465)):		# if_run.c has room for 2048 bytes
        s.tx(size)
    s.tx(60, 2, to=EVERYBODY).tx(60, 108, protected=True)
    yield "sending", s.add("detach")
    s = Script(port, 0).joined()
    for how in port.RECEIVED:
        for qos in (False, True):
            s.arrives(from_network(s.rng, 77, 5, qos=qos), **how)
    for size in (0, 1, 2, 3, 1500, 2300):
        s.arrives(from_network(s.rng, size))
    s.arrives(from_network(s.rng, 60, to=EVERYBODY)).arrives(beacon(s.rng)).arrives(from_network(s.rng, 60, protected=True))
    yield "receiving", s.add("detach")
    for name, lines in port.AIR.items():
        s = Script(port, 0).joined().add(*lines)
        for rate in (22, 108, 12, 2):
            s.tx(84, rate)
        yield f"air {name}", s.seconds(3).add("detach")
    # What matters only after some time.
    yield "idle for 150 s", Script(port, 0).joined().add("run 150000").mark("later").tx().add("detach")
    yield "quiet network for 150 s", Script(port, 0).joined().seconds(150).mark("later").add("detach")
    s = Script(port, 0).joined()
    for number in range(400):				# more than any counter of a frame holds
        s.tx(20 + number % 7, RATES[number % 12])
    yield "400 frames", s.mark("later").add("detach")
    # Transfers that fail while associated. What follows has to work.
    for result in ("stall", "error", "timeout"):
        s = Script(port, 0).joined().add(f"in {s.bulk_in:02x} {result} -", "run 100")
        yield f"receive {result}", s.arrives(from_network(s.rng, 60)).tx().mark("after").add("detach")
        s = Script(port, 0).joined()
        for endpoint in s.bulk_out:			# whichever the driver takes
            s.add(f"fail {endpoint:02x} 0 {result}")
        s.tx().tx(61).tx(62).arrives(from_network(s.rng, 60)).mark("after")
        yield f"send {result}", s.add("detach")
    for number in (0, 1, 2):
        s = Script(port, 0).joined()
        for result in ["error", "stall", "timeout"][:number + 1] * 4:
            s.add(f"in {s.bulk_in:02x} {result} -", "run 50")
        yield f"receive fails often {number}", s.arrives(from_network(s.rng, 60)).add("detach")
        s = Script(port, 0).joined()			# both directions stall at about the same time
        for endpoint in s.bulk_out:
            s.add(f"fail {endpoint:02x} {number} stall")
        s.add(f"in {s.bulk_in:02x} stall -")
        yield f"send and receive stall {number}", s.tx().tx(61).tx(62).tx(63).arrives(from_network(s.rng, 60)).add("detach")
    # More failures than any driver takes in a row, with a good transfer after each.
    s = Script(port, 0).joined()
    for number in range(40):
        s.add(f"in {s.bulk_in:02x} stall -", "run 50").arrives(from_network(s.rng, 60, number))
    yield "receive fails now and then", s.add("detach")
    s = Script(port, 0).joined()
    for number in range(20):
        s.add(*(f"fail {endpoint:02x} 0 stall" for endpoint in s.bulk_out)).tx().add("taken").tx(61)
    yield "send fails now and then", s.add("detach")
    # A driver may give up at some time, but then a new start has to help.
    for name in ("receive", "send"):
        s = Script(port, 0).joined().add("note uncompared")
        for _ in range(60 if name == "receive" else 20):
            if name == "receive":
                s.add(f"in {s.bulk_in:02x} error -", "run 50")
            else:
                s.add(*(f"fail {endpoint:02x} 0 stall" for endpoint in s.bulk_out)).tx().add("taken")
        s.add("taken", "down", "up", "note compared", "channel 6", f"join {NETWORK.hex()} 1 100 1 1").mark("associated")
        yield f"{name} fails for ever", s.tx().arrives(from_network(s.rng, 60)).add("detach")
    for name, access in port.LATER_READS.items():
        s = Script(port, 0).joined().add(f"failreg {access} 0 timeout").tx().add("run 1500").tx(61)
        yield f"control {name}", s.arrives(from_network(s.rng, 60)).tx(62).mark("after").add("detach")
    if hasattr(port, "REPORT"):			# after some without a report the outcomes have to be right again
        s = Script(port, 0).joined()
        for _ in range(3):
            s.add(f"failreg {port.REPORT} 0 timeout").tx().add("run 1500")
        for _ in range(20):
            s.tx()
        s.add("taken", "channel 6", f"join {NETWORK.hex()} 1 100 1 1", *port.AIR["silent"]).tx().tx().tx().tx()
        yield "reports again", s.add("detach")
    # A frame of more than one USB packet that ended in the middle.
    for result in ("timeout", "error", "stall"):
        s = Script(port, 0).joined().add(*(f"fail {endpoint:02x} 0 {result}" for endpoint in s.bulk_out)).tx(700)
        s.add("note uncompared", "taken", "down", "up", "note compared", "channel 6", f"join {NETWORK.hex()} 1 100 1 1")
        yield f"long frame {result}", s.mark("after").tx(700).add("detach")
    yield "unplug", Script(port, 0).joined().tx().add("unplug", "run 1500")
    yield "detach while down", Script(port, 0).ready().add("down", "detach")
    yield "two networks", Script(port, 0).joined().tx().add("channel 11", f"join {NETWORK.hex()} 2 200 0 0").mark(
        "associated").tx().add("detach")
    for name, late in port.LATE.items():
        yield f"device {name}", Script(port, 0, **late).ready().mark("init").add("channel 6").mark("channel 6").add("detach")


def refusals(port):
    return []
