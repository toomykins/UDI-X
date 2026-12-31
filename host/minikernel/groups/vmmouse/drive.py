# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Move QEMU's absolute pointer and tell the guest what its client must have
seen. The text is explained in test.c. It follows from what is done here and
from udi_x_input, not from the packets that the device made of it."""

import random

MAX = 0x7FFF                    # of QEMU's axes and of udi_x_input
EVENTS = 8                      # the driver's control blocks
QUEUE = 256                     # packets in the device
PIECE = 64                      # packets at a time, as in test.c
BUTTON = {"left": 1, "right": 2, "middle": 3}
# The packet has one wheel. QEMU makes two of its steps of one to the side.
WHEEL = {"wheel-up": 1, "wheel-down": -1, "wheel-right": 2, "wheel-left": -2}


def btn(name, down):
    return {"type": "btn", "data": {"down": down, "button": name}}


def axes(kind, **values):
    return [{"type": kind, "data": {"axis": axis, "value": value}}
            for axis, value in values.items()]


class Pointer:
    def __init__(self, guest):
        self.guest = guest
        self.place = {"x": 0, "y": 0}   # QEMU's
        self.seen = {}                  # the client's
        self.held, self.seen_held = set(), set()
        self.packets = 0
        self.random = random.Random(5658)

    def send(self, *events):
        self.guest.command("input-send-event", events=list(events))

    def forget(self):
        """The device starts again and the client is told that all is up."""
        self.place, self.seen = {"x": 0, "y": 0}, {}
        self.held, self.seen_held = set(), set()

    def batch(self, wheel=0):
        """What one packet with the present state tells the client."""
        self.packets += 1
        out = [f"{axis}={value}" for axis, value in self.place.items()
               if self.seen.get(axis) != value]
        out += [f"w={wheel}"] if wheel else []
        out += [f"b{n}=0" for n in sorted(self.seen_held - self.held)]
        out += [f"b{n}=1" for n in sorted(self.held - self.seen_held)]
        self.seen, self.seen_held = dict(self.place), set(self.held)
        return [" ".join(out) + "."] if out else []

    def do(self, down=(), up=(), wheel=(), **place):
        """One report. QEMU turns each wheel step into a packet of its own,
        before the one that ends the report."""
        self.send(*(btn(b, True) for b in down), *(btn(b, False) for b in up),
                  *axes("abs", **place), *(btn(b, True) for b in wheel))
        self.held |= {BUTTON[b] for b in down}
        self.held -= {BUTTON[b] for b in up}
        self.place.update(place)
        return [b for w in wheel for b in self.batch(WHEEL[w])] + self.batch()

    def anywhere(self):
        """A new place on both axes."""
        x, y = (self.random.choice([v for v in range(MAX + 1) if v != self.place[a]])
                for a in "xy")
        return {"x": x, "y": y}

    def step(self, name, *batches):
        self.guest.request(name)
        out = []
        for act in batches:
            out += act() if callable(act) else act
        self.guest.answer(" ".join(out))

    def moves(self, n):
        return lambda: [b for _ in range(n) for b in self.do(**self.anywhere())]

    def in_use(self, expected):
        """Does QEMU have a device that takes positions? It must be vmmouse."""
        mice = self.guest.command("query-mice")
        names = [m["name"] for m in mice if m["absolute"] and m["current"]]
        self.guest.require(names == (["vmmouse"] if expected else []), f"pointers: {mice}")
        if not expected:
            try:
                self.send(*axes("abs", x=1, y=1))
            except RuntimeError as error:
                self.guest.require("not found for event type abs" in str(error), str(error))
            else:
                raise RuntimeError("QEMU found a device for a position")


def drive(guest):
    p = Pointer(guest)
    if guest.variant == "wrong":
        guest.request("one unit off 0")
        p.send(*axes("abs", x=1001, y=2000))
        guest.answer("x=1000 y=2000.")
        guest.wait_for("FAIL: pointer one unit off 0: .*")
        return

    # Both ends of both axes, single axes, no change at all
    places = ({"x": 4660, "y": 25923}, {"x": 0, "y": 0}, {"x": MAX, "y": MAX},
              {"x": 1, "y": MAX - 1}, {"x": 16384}, {"y": 257}, {"y": 257}, {"x": 2, "y": 3})
    for i, place in enumerate(places):
        p.step(f"place {i}", lambda place=place: p.do(**place))
        if i == 0:
            p.in_use(True)

    changes = ({"down": ["left"]}, {"down": ["right", "middle"]}, {"up": ["right"]},
               {"up": ["left"], "down": ["right"], "x": 99}, {"x": 100, "y": 101},
               {"up": ["right", "middle"]}, {"down": ["left"], "up": ["left"]})
    for i, change in enumerate(changes):
        p.step(f"buttons {i}", lambda change=change: p.do(**change))

    turns = ({"wheel": ["wheel-up"]}, {"wheel": ["wheel-down"]},
             {"wheel": ["wheel-up"] * 3 + ["wheel-down"]},
             {"wheel": ["wheel-down"], "down": ["middle"], "y": 7},
             {"wheel": ["wheel-left", "wheel-right"]})
    for i, turn in enumerate(turns):
        p.step(f"wheel {i}", lambda turn=turn: p.do(**turn))

    # More reports at once than the driver has control blocks
    def anything():
        out = []
        for _ in range(40):
            name = p.random.choice(list(BUTTON))
            way = "up" if BUTTON[name] in p.held else "down"
            out += p.do(**{way: [name]}, **p.anywhere(),
                        wheel=p.random.choice(([], [], ["wheel-up"], ["wheel-down"])))
        return out
    for i in range(4):
        p.step(f"burst {i}", anything)

    def hold(first, second, n, lost=0):
        """The client keeps all its control blocks. Then come n more reports,
        and some that find the device's queue full."""
        out = []
        guest.request(first)
        out += p.moves(EVENTS)()
        guest.answer()
        for start in range(0, n, PIECE):
            guest.request(second)
            out += p.moves(min(PIECE, n - start))()
            if start + PIECE >= n:
                for _ in range(lost):
                    p.place = p.anywhere()
                    p.send(*axes("abs", **p.place))
            guest.answer()
        return out

    p.step("resumed", hold("slow", "slower", 12))

    out = hold("full", "fuller", QUEUE, lost=20)
    p.step("overflowed", out, [f"!x={p.seen['x']} y={p.seen['y']}."])
    p.step("after a gap 0", p.moves(1))

    for first, second, third, then, n in (
            ("shift", "shifted", "restarted", "after a shift", 4),
            ("stop", "stopped", "started", "after a stop", QUEUE)):
        out = hold(first, second, n)[:EVENTS]
        p.step(third, out, ["?."])
        p.forget()
        p.step(f"{then} 0", p.moves(1))
        p.step(f"{then} 1", lambda: p.do(down=["left"], x=5) + p.do(up=["left"]))

    def relative():
        p.send(btn("left", True), *axes("rel", x=5, y=6))
        p.packets += 1
        p.seen_held = {1}
        return ["b1=1."]
    p.step("relative", relative)
    # A change of the mode makes QEMU forget the buttons and the place.
    p.place = {"x": 0, "y": 0}
    p.step("absolute", p.moves(1))

    p.step("before suspend", lambda: p.do(down=["left"], x=1234, y=4321))
    guest.request("suspended")
    p.in_use(False)
    guest.answer()
    p.step("woken", ["?."])
    p.forget()
    p.step("after resume 0", p.moves(1))
    p.step("after resume 1", p.moves(3))

    guest.request("packets")
    guest.answer(str(p.packets))

    hold("leave", "left", 5)
    guest.request("after unbind")
    p.in_use(False)
    p.send(*axes("rel", x=7, y=-3))
    guest.answer()
    guest.passed(f"{p.packets} packets, and QEMU uses vmmouse only while it is bound")
