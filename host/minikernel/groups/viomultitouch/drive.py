# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Move fingers on QEMU's multitouch screen and tell the guest what its
client must have seen. The text is explained in test.c. It follows from the
fingers here, not from the events that the device made of them."""

SLOTS = 11
MAX = 32767
MAX_EVENTS = 32
# evdev and HID disagree with the order of QEMU's names
BUTTON = {"left": 1, "right": 2, "middle": 3, "side": 4, "extra": 5}


def mtt(kind, slot=0, ident=0, axis="x", value=0):
    return {"type": "mtt", "data": {"type": kind, "slot": slot, "tracking-id": ident,
                                    "axis": axis, "value": value}}


def at(x=None, y=None):
    """Positions go to the slot that the last begin, update or end named."""
    return [mtt("data", axis=axis, value=value)
            for axis, value in (("x", x), ("y", y)) if value is not None]


def clamp(value):
    return min(max(value, 0), MAX)


class Screen:
    def __init__(self, guest):
        self.guest = guest
        self.now, self.seen = {}, {}        # slot: [id, x, y]
        self.fresh = set()                  # slots with a new finger
        self.place = {i: (0, 0) for i in range(SLOTS)}  # last position in a slot
        self.held, self.seen_held = set(), set()        # buttons

    # Each of these changes the fingers and returns the events for it.
    def down(self, slot, ident, x=None, y=None):
        old = self.place[slot]
        new = [old[0] if x is None else clamp(x), old[1] if y is None else clamp(y)]
        self.now[slot], self.place[slot] = [ident, *new], tuple(new)
        self.fresh.add(slot)
        return [mtt("begin", slot, ident), *at(x, y)]

    def move(self, slot, x=None, y=None):
        finger = self.now[slot]
        for i, value in ((1, x), (2, y)):
            if value is not None:
                finger[i] = clamp(value)
        self.place[slot] = tuple(finger[1:])
        return [mtt("update", slot, finger[0]), *at(x, y)]

    def up(self, slot, kind="end", ident=-1):
        del self.now[slot]
        return [mtt(kind, slot, ident)]

    def button(self, name, down):
        if name in BUTTON:
            (self.held.add if down else self.held.discard)(BUTTON[name])
        return [{"type": "btn", "data": {"button": name, "down": down}}]

    def send(self, *actions):
        self.guest.command("input-send-event", events=[e for action in actions for e in action])

    def expected(self, dropped=False):
        """The frame that takes the client from what it saw to what is."""
        units = []
        for slot in sorted(self.now):
            if slot in self.seen and slot not in self.fresh:
                units += [[f"{slot}:{axis}={self.now[slot][i]}"]
                          for i, axis in ((1, "x"), (2, "y"))
                          if self.now[slot][i] != self.seen[slot][i]]
        units += [[f"0:button{b}=0"] for b in sorted(self.seen_held - self.held)]
        units += [[f"{slot}:tip=0", f"{slot}:id=-1"] for slot in sorted(self.seen)
                  if slot not in self.now or slot in self.fresh]
        units += [[f"0:button{b}=1"] for b in sorted(self.held - self.seen_held)]
        for slot in sorted(self.now):
            if slot in self.fresh or slot not in self.seen:
                ident, x, y = self.now[slot]
                units.append([f"{slot}:id={ident}", f"{slot}:tip=1", f"{slot}:x={x}", f"{slot}:y={y}"])
        self.seen = {slot: list(finger) for slot, finger in self.now.items()}
        self.seen_held = set(self.held)
        self.fresh.clear()
        batches = [[]]
        for unit in units:
            if len(batches[-1]) + len(unit) > MAX_EVENTS:
                batches.append([])
            batches[-1] += unit
        if not units:
            return ""
        return "!" * dropped + "+ ".join(" ".join(batch) for batch in batches) + "."

    def report(self, *actions):
        """One report and what comes of it."""
        self.send(*actions)
        return self.expected()


def finger(s, n):
    """One finger. Nothing is repeated and a change of finger is seen."""
    return s.report(*(
        lambda: [s.down(0, 7, 100, 200)],
        lambda: [s.move(0, x=101)],
        lambda: [s.move(0, 0, MAX)],
        lambda: [s.move(0, 0, MAX)],                    # no news
        lambda: [s.down(0, 8, 5, 6)],                   # another finger, no lift between
        lambda: [s.up(0), s.down(0, 8, 9, 6)],          # the same number, but lifted
        lambda: [s.up(0)],
    )[n]())


def hand(s, n):
    """All slots. The replacement makes 66 events, that is three batches."""
    every = range(SLOTS)
    text = s.report(*(
        lambda: [s.down(i, i, 1000 * i, MAX - 999 * i) for i in every],
        lambda: [s.move(i, 1000 * i + 1, MAX - 999 * i - 2) for i in every],
        lambda: [s.down(i, 100 + i, 11 * i, 13 * i) for i in every],
        lambda: [s.up(i, "cancel") if i in (3, 7) else s.move(i, 2 * i + 1, 3 * i + 1)
                 for i in every],
        lambda: [s.down(7, 200, 1, 2), s.up(0), s.down(3, 201, 3, 4), s.move(10, 5, 6)],
        lambda: [s.up(i) for i in every if i in s.now],
    )[n]())
    s.guest.require(text.count("+") == {0: 1, 2: 2}.get(n, 0), f"hand {n}: batches in {text}")
    return text


def buttons(s, n):
    """Buttons are reported. The touch button is not: contacts say it."""
    return s.report(*(
        lambda: [s.button("left", True)],
        lambda: [s.button("touch", True), s.button("right", True), s.button("extra", True),
                 s.down(2, 1, 50, 60)],
        lambda: [s.button("left", False), s.button("extra", False), s.button("middle", True),
                 s.move(2, 51, 61)],
        lambda: [s.button("touch", False), s.button("right", False),
                 s.button("middle", False), s.up(2)],
    )[n]())


def bad(s, n):
    """QEMU passes on whatever QMP says, also values outside its own ranges."""
    def stray(slot):
        return [mtt("begin", slot, 77), *at(1234, 4321)]
    return s.report(*(
        lambda: [s.down(0, 2**31 - 1, -5, 40000)],      # to the edges
        lambda: [stray(11)],
        lambda: [stray(16)],
        lambda: [stray(-1)],
        lambda: [stray(2**31 - 1)],
        lambda: [s.move(0, x=1), stray(200), s.down(1, 3, 10, 20)],
        lambda: [s.up(1, "update", -7)],                # any negative number is a lift
        lambda: [[mtt("end", 5, -1), *at(333, 444)]],   # a place, no finger
        lambda: [s.down(5, 4, 333, 444)[:1]],           # the finger, no new place
    )[n]())


def flood(s, n):
    """The device drops a report that needs more than its 64 buffers."""
    if n == 0:
        s.send(*[[mtt("update", 0, 2**31 - 1), *at(9000 + i, 9000)] for i in range(20)])
        return ""
    return s.report(s.move(0, 77, 78))


def random(s, n):
    """Any number of fingers do anything."""
    dice = s.guest.pattern(1000 + n, 0, 8 * SLOTS)
    actions = []
    for slot in range(SLOTS):
        what, reuse, *place = dice[8 * slot:8 * slot + 6]
        x, y = (int.from_bytes(bytes(place[i:i + 2]), "big") & MAX for i in (0, 2))
        if what < 90:
            continue
        if slot not in s.now:
            actions.append(s.down(slot, 1000 * reuse + n, x, y))
        elif what < 140:
            actions.append(s.up(slot, "end" if reuse & 1 else "cancel"))
        elif what < 160:
            actions.append(s.down(slot, 300000 + n, x, y))
        else:
            actions.append(s.move(slot, x if reuse & 1 else None, y if reuse & 2 else None))
    if n == 7 and s.guest.variant == "wrong":
        for event in next(a for a in actions if len(a) == 3):
            if event["data"]["type"] == "data" and event["data"]["axis"] == "x":
                event["data"]["value"] ^= 1
    if not actions:
        actions = [s.button("touch", True)]
    return s.report(*actions)


def late(s):
    """Four batches are with the client and the fifth report waits: no loss."""
    s.send(*[s.up(slot) for slot in list(s.now)])
    text = [s.expected()]
    for i in range(4):
        text.append(s.report(s.down(0, 50, 1, 1) if i == 0 else s.move(0, x=10 + i)))
    return " ".join(text)


def merged(s):
    """A finger is lifted and comes back under the same number, unseen."""
    text = [s.report(s.move(0, y=20 + i)) for i in range(4)]
    s.send(s.up(0))
    s.send(s.down(0, 50, 30, 31))
    return " ".join([*text, s.expected(dropped=True)])


def undone(s):
    """A frame has begun. What is left of it is gone before it can be sent."""
    text = [s.report(s.move(0, x=40 + i)) for i in range(3)]
    s.send(*[s.down(i, 60 + i, i, 2 * i) for i in range(1, SLOTS)])
    for i in (9, 10):
        s.now.pop(i)
        s.fresh.discard(i)
    begun = s.expected()
    s.send(*[[mtt("end", i, -1)] for i in (9, 10)])
    return " ".join([*text, begun[:-1] + "+", "!."])


def status(guest):
    """The device status register, as names."""
    state = guest.command("x-query-virtio-status",
                          path="/machine/peripheral/touch/virtio-backend")
    return " ".join(state["status"]["statuses"])


def drive(guest):
    s = Screen(guest)
    for step, n in ((finger, 7), (hand, 6), (buttons, 4), (bad, 9), (flood, 2), (random, 60)):
        for i in range(n):
            guest.request(f"{step.__name__} {i}")
            guest.answer(step(s, i))
            if guest.variant == "wrong" and (step, i) == (random, 7):
                guest.wait_for(r"FAIL: touch random 7: .*")
                return
    for step in (late, merged, undone):
        guest.request(step.__name__)
        guest.answer(step(s))

    guest.request("before unbind")
    guest.require("DRIVER_OK" in status(guest), f"status before unbind: {status(guest)}")
    s.send(*[s.up(slot) for slot in list(s.now)])
    s.send(s.down(4, 70, 1, 2), s.down(6, 71, 3, 4))
    guest.answer()
    guest.request("after unbind")
    guest.require("DRIVER" not in status(guest), f"status after unbind: {status(guest)}")
    guest.passed("the driver has reset the device")
    s.send(s.move(4, 9, 9))
    guest.answer()
