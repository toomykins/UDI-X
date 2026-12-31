# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Act on QEMU's input devices and tell the guest which events that must cause.

Expectations are in the notation of parse() in test.c. They are worked out from
the USB HID usage tables and udi_x_input, not from the driver.
"""

ABS_MAX = 0x7FFF
PEN = (5040, 3780)              # the PenPartner's own range
NAMES = {"M": "QEMU HID Mouse", "T": "QEMU HID Tablet", "P": "QEMU PenPartner tablet"}
IDS = {"K": "kbd", "M": "mouse", "T": "tablet", "P": "pen"}
MODELS = {"K": "usb-kbd", "M": "usb-mouse", "T": "usb-tablet", "P": "usb-wacom-tablet"}
WAIT = 90                       # seconds, for a host with many other jobs
KEYS = {**{chr(ord("a") + i): 4 + i for i in range(26)}, "shift": 0xE1, "alt_r": 0xE6}


def number(value):
    return f"{'-' if value < 0 else ''}{abs(value):x}"


def button(device, usage, down):
    return f"{device}9:{usage:02x}={down:d}"


def moved(device, **axes):
    """Relative motion, or an absolute position on the scale of udi_x_input."""
    kind = "r" if device == "M" else "a"
    usages = {"x": "30", "y": "31"}
    return [f"{device}1:{usages[axis]}{kind}{number(value)}" for axis, value in axes.items()]


def pen_scale(x, y):
    """QEMU rounds down to the pen's units, the driver rounds down to 0..7fff."""
    return {axis: value * top // ABS_MAX * ABS_MAX // top
            for axis, value, top in zip("xy", (x, y), PEN)}


class Input:
    def __init__(self, guest):
        self.guest = guest
        self.steps = 0

    def step(self, title, expected=(), act=lambda: None, pointer=None):
        """At the guest's request act, then say what the guest should see.

        The choice of a pointer has to wait for the request as well: QEMU
        prefers the device that was polled for the first time most recently.
        """
        self.guest.request("next", WAIT)
        if pointer:
            self.select(pointer)
        act()
        self.steps += 1
        self.guest.answer(f"{title}|{' '.join(expected)}")

    def tell(self, order):
        self.guest.request("next", WAIT)
        self.guest.answer(order)

    def send(self, *events):
        self.guest.command("input-send-event", events=list(events))

    def select(self, device):
        """Give buttons and motion to one pointer. QEMU never serves two."""
        index = [m["index"] for m in self.guest.command("query-mice")
                 if m["name"] == NAMES[device]]
        self.guest.require(len(index) == 1, f"QEMU has {len(index)} of {NAMES[device]}")
        reply = self.guest.monitor(f"mouse_set {index[0]}")
        self.guest.require(not reply.strip(), reply)

    @staticmethod
    def key(name, down):
        return {"type": "key", "data": {"down": down, "key": {"type": "qcode", "data": name}}}

    @staticmethod
    def btn(name, down):
        return {"type": "btn", "data": {"down": down, "button": name}}

    @staticmethod
    def move(kind, x, y):
        return [{"type": kind, "data": {"axis": axis, "value": value}}
                for axis, value in (("x", x), ("y", y))]


def keyboard(i):
    def keys(names, down):
        return lambda: i.send(*(i.key(name, down) for name in names))

    def events(names, down):
        return [f"K7:{KEYS[name]:02x}={down:d}" for name in names]

    i.step("keyboard: keys and modifiers down", events(("shift", "a", "alt_r", "z"), 1),
           keys(("shift", "a", "alt_r", "z"), True))
    i.step("keyboard: up", events(("a", "shift", "z", "alt_r"), 0),
           keys(("a", "shift", "z", "alt_r"), False))
    i.step("keyboard: six keys and no seventh", events("bcdefg", 1), keys("bcdefgh", True))
    # The device now lists b's successors, so the hidden h appears.
    i.step("keyboard: the seventh after a release", events("b", 0) + events("h", 1),
           keys("b", False))
    i.step("keyboard: all up", events("cdefgh", 0), keys("cdefgh", False))


def mouse(i):
    i.step("mouse: motion with a button", [button("M", 1, True), *moved("M", x=17, y=-9)],
           lambda: i.send(i.btn("left", True), *i.move("rel", 17, -9)), "M")
    i.step("mouse: other buttons", [button("M", 1, False), button("M", 2, True),
                                    button("M", 3, True)],
           lambda: i.send(i.btn("left", False), i.btn("right", True), i.btn("middle", True)))
    i.step("mouse: buttons up", [button("M", 2, False), button("M", 3, False)],
           lambda: i.send(i.btn("right", False), i.btn("middle", False)))
    # The device can only say -127..127 at a time.
    i.step("mouse: long way", [e for x in (127, 127, 46) for e in moved("M", x=x)],
           lambda: i.send(*i.move("rel", 300, 0)))
    for name, value in (("wheel-up", 1), ("wheel-down", -1)):
        i.step(f"mouse: {name}", [f"M1:38r{number(value)}"],
               lambda name=name: i.send(i.btn(name, True), i.btn(name, False)))


def tablet(i):
    places = ((4660, 25923), (0, 0), (ABS_MAX, ABS_MAX), (1, ABS_MAX - 1), (16384, 257))
    for x, y in places:
        i.step(f"tablet: at {x},{y}", moved("T", x=x, y=y),
               lambda x=x, y=y: i.send(*i.move("abs", x, y)), "T")
    i.step("tablet: at the same place", (), lambda: i.send(*i.move("abs", *places[-1])))
    i.step("tablet: only sideways, with a button", [*moved("T", x=300), button("T", 1, True)],
           lambda: i.send(i.btn("left", True), *i.move("abs", 300, places[-1][1])))
    i.step("tablet: other buttons", [button("T", 1, False), button("T", 2, True),
                                     button("T", 3, True)],
           lambda: i.send(i.btn("left", False), i.btn("right", True), i.btn("middle", True)))
    i.step("tablet: buttons up", [button("T", 2, False), button("T", 3, False)],
           lambda: i.send(i.btn("right", False), i.btn("middle", False)))
    for name, value in (("wheel-up", 1), ("wheel-down", -1)):
        i.step(f"tablet: {name}", [f"T1:38r{number(value)}"],
               lambda name=name: i.send(i.btn(name, True), i.btn(name, False)))


def pen(i):
    for x, y in ((4660, 25923), (ABS_MAX, ABS_MAX), (16384, 12345)):
        i.step(f"pen: at {x},{y}", moved("P", **pen_scale(x, y)),
               lambda x=x, y=y: i.send(*i.move("abs", x, y)), "P")
    i.step("pen: tip down", [button("P", 1, True)], lambda: i.send(i.btn("left", True)))
    # The barrel button does not lift the tip. The eraser takes its place.
    i.step("pen: barrel button", [button("P", 2, True)], lambda: i.send(i.btn("right", True)))
    i.step("pen: eraser", [button("P", 1, False), button("P", 2, False), button("P", 3, True)],
           lambda: i.send(i.btn("right", False), i.btn("middle", True)))
    i.step("pen: lifted", [button("P", 3, False)],
           lambda: i.send(i.btn("left", False), i.btn("middle", False)))


def attached():
    """A keyboard and three pointers, in any order. Only the pen reports at
    once: the driver asks where it is, and QEMU starts it in the top left."""
    return ["K+", "A+", "A+", "A+", *moved("P", x=0, y=0)]


def replug(i, guest):
    """Pull every device with something held down, twice, then use new ones.

    Both times the guest compares its heap: what a device used has to be free
    when it has gone.
    """
    def press():
        i.send(i.key("q", True))
        for device in "MTP":
            i.select(device)
            i.send(i.btn("left", True))

    def pull():
        for name in IDS.values():
            guest.command("device_del", id=name)

    def plug():     # as in run.sh; command() cannot spell usb_version
        for port, device in enumerate(IDS, 1):
            bus = "fs.0" if guest.variant == "ehci" and device == "P" else "hc.0"
            version = ",usb_version=1" if guest.variant == "ohci" and device != "P" else ""
            reply = guest.monitor(f"device_add {MODELS[device]},id={IDS[device]},bus={bus},"
                                  f"port={port}{version}")
            guest.require(not reply.strip(), reply)

    for _ in range(2):
        i.step("one key or button held on each",
               ["K7:14=1", *(button(d, 1, True) for d in "MTP")], press)
        i.step("all pulled", [f"{d}-" for d in IDS], pull)
        i.tell("heap")
        i.step("all plugged in again", attached(), plug)
        i.step("new keyboard", ["K7:04=1", "K7:04=0"],
               lambda: i.send(i.key("a", True), i.key("a", False)))
        i.step("new mouse", moved("M", x=-5, y=6), lambda: i.send(*i.move("rel", -5, 6)), "M")
        i.step("new tablet", moved("T", x=321, y=20000),
               lambda: i.send(*i.move("abs", 321, 20000)), "T")
        i.step("new pen", moved("P", **pen_scale(20000, 321)),
               lambda: i.send(*i.move("abs", 20000, 321)), "P")


def drive(guest):
    i = Input(guest)
    i.step("attached", attached())
    if guest.variant == "wrong":
        i.step("tablet: one unit off", moved("T", x=100, y=200),
               lambda: i.send(*i.move("abs", 101, 200)), "T")
        guest.wait_for("FAIL: tablet: one unit off: unexpected event: .* value 101")
        return
    keyboard(i)
    mouse(i)
    tablet(i)
    pen(i)
    replug(i, guest)
    i.tell("unbind")
    i.step("input clients gone", [f"{d}-" for d in IDS])
    i.step("input after unbind", (), lambda: i.send(i.key("b", True), *i.move("abs", 9, 9)))
    i.tell("end")
    guest.passed(f"{i.steps} steps with input from QMP")
