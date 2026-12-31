# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Set the balloon's target, and compare what the guest says with QEMU."""

import re

PAGE = 4096
RAM = 256 << 20
DEVICE = "/machine/peripheral/balloon0"
ALL_ONES = (1 << 64) - 1
STATS = {  # tag: name in QEMU. test.c sends these tags.
    2: "stat-major-faults", 3: "stat-minor-faults", 4: "stat-free-memory",
    5: "stat-total-memory", 6: "stat-available-memory", 7: "stat-disk-caches",
}


class Balloon:
    """The balloon according to QEMU's trace, not to the guest."""

    def __init__(self, guest):
        self.guest = guest
        self.at = 0
        self.pages = set()          # guest physical addresses

    def news(self):
        """The pages in new requests and the values written to `actual`."""
        text = (self.guest.run / "trace.log").read_text()
        self.guest.require("bad_addr" not in text, "QEMU got a page that is not RAM")
        new, self.at = text[self.at:], len(text)
        pages = [int(gpa, 16) for gpa in
                 re.findall(r"virtio_balloon_handle_output .* gpa: 0x([0-9a-f]+)", new)]
        actual = [int(n) for n in
                  re.findall(r"virtio_balloon_set_config actual: (\d+)", new)]
        self.guest.require(len(pages) == len(set(pages)), "a page was sent twice")
        return set(pages), actual

    def check(self, count, what):
        """Both sides must agree on the size."""
        said = RAM - self.guest.command("query-balloon")["actual"]
        self.guest.require((len(self.pages), said) == (count, count * PAGE),
                           f"{what}: {len(self.pages)} pages in the balloon, {said} bytes "
                           f"claimed, {count} pages expected")

    def grow(self, count, actual):
        pages, told = self.news()
        self.guest.require(not pages & self.pages, "a page is in the balloon twice")
        self.guest.require(told == actual, f"actual was {told}, not {actual}")
        self.pages |= pages
        self.check(count, "inflated")

    def shrink(self, count, actual):
        pages, told = self.news()
        self.guest.require(pages <= self.pages, "a page came back that was not in the balloon")
        self.guest.require(told == actual, f"actual was {told}, not {actual}")
        self.pages -= pages
        self.check(count, "deflated")

    def written(self):
        """The pages in the balloon that are not zero."""
        low = min(self.pages)
        ram = self.guest.memory(low, max(self.pages) - low + PAGE)
        return {p for p in self.pages if any(ram[p - low:p - low + PAGE])}


def target(guest, pages):
    guest.command("balloon", value=RAM - pages * PAGE)


def untouched(guest, balloon, seed):
    """The guest has filled all of its heap. None of that is in the balloon."""
    at = int(guest.request(r"filled ([0-9a-f]+)")[1], 16)
    size = 64 << 10
    guest.require(not balloon.pages & set(range(at, at + size, PAGE)), "memory in use was given away")
    guest.require(guest.memory(at, size) == guest.pattern(seed, 0, size), "memory in use has changed")
    guest.require(not balloon.written(), "the guest uses pages that are in the balloon")
    # The same check has to see a single byte that does change.
    victim = sorted(balloon.pages)[len(balloon.pages) // 2]
    guest.answer(f"{victim:x}")
    guest.request("poked")
    guest.require(balloon.written() == {victim}, "the check of the pages is blind")
    guest.answer()
    guest.passed(f"{len(balloon.pages)} pages in the balloon stay unused")


def stats(guest, which):
    guest.request(f"statistics {which}")
    reply = guest.command("qom-get", path=DEVICE, property="guest-stats")
    guest.require(reply["last-update"] > 0, "no statistics")
    for name, value in reply["stats"].items():
        tag = next((t for t, n in STATS.items() if n == name), None)
        want = ALL_ONES if tag is None else (tag << 33) + which * 1000 + tag
        guest.require(value == want, f"{name} is {value}, not {want}")


def unbound(guest, balloon, dead=False):
    guest.request("unbound")
    pages, told = balloon.news()
    left = guest.command("query-balloon")["actual"]
    guest.require((told, left) == ([0], RAM), f"unbind: actual {told}, {left} bytes of RAM")
    # A dead device sees no request. Its reset ends the balloon.
    want = set() if dead else balloon.pages
    guest.require(pages == want, f"unbind: {len(pages)} pages came back, not {len(want)}")
    guest.passed("the balloon is empty after unbind")
    guest.answer()


def rebind(guest, balloon):
    guest.request("unloaded")
    balloon.grow(0, [0])            # from the bind
    guest.answer()
    guest.request("target 100")
    balloon.grow(0, [0, 0])         # two binds. The odd devices were not this one.
    target(guest, 100)
    guest.answer()
    guest.request("inflated 100")
    balloon.grow(100, [100])
    guest.passed("the driver works after a new bind")
    guest.answer()
    unbound(guest, balloon)


def up_and_down(guest, balloon, last):
    """300 pages, 310 and 300 again."""
    guest.request("target 310")
    target(guest, 310)
    guest.answer()
    guest.request("inflated 310")
    balloon.grow(310, [310])
    guest.answer()
    guest.request(last)
    target(guest, 300)
    guest.answer()
    guest.request("deflated 300")
    balloon.shrink(300, [300])
    guest.answer()


def rogue(guest, balloon):
    guest.request("target 100")
    balloon.grow(0, [0])
    target(guest, 100)
    guest.answer()
    guest.request("inflated 50")
    balloon.grow(50, [50])
    guest.answer()
    unbound(guest, balloon, dead=True)


def drive(guest):
    balloon = Balloon(guest)
    if guest.variant == "rogue":
        rogue(guest, balloon)
        return
    if guest.variant == "rebind":
        rebind(guest, balloon)
        return
    below = guest.variant == "modern"

    guest.request("target 1000")
    balloon.grow(0, [0])
    target(guest, 1000)
    guest.answer()

    guest.request("inflated 1000")
    balloon.grow(1000, [1, 301, 1000])
    guest.event("BALLOON_CHANGE")
    guest.passed("QEMU has 1000 different pages of RAM")
    guest.answer()
    untouched(guest, balloon, 1)

    guest.request("target 300")
    target(guest, 300)
    guest.answer()
    guest.request("deflated 300")
    balloon.shrink(300, [300])
    guest.passed("700 of them came back")
    guest.answer()
    untouched(guest, balloon, 2)

    if below:
        guest.request("below 290")
        balloon.shrink(290, [290])
        guest.answer()
        guest.request("inflated 300")
        balloon.grow(300, [300])
        guest.answer()

    stats(guest, 1)
    guest.answer()
    guest.request("poll")
    guest.command("qom-set", path=DEVICE, property="guest-stats-polling-interval", value=1)
    guest.answer()
    stats(guest, 2)
    guest.command("qom-set", path=DEVICE, property="guest-stats-polling-interval", value=0)
    guest.passed("two sets of statistics arrived")
    guest.answer()

    up_and_down(guest, balloon, "target 300 unseen")
    up_and_down(guest, balloon, "target 300")

    if guest.variant:
        guest.request("target 400")
        target(guest, 400)
        guest.answer()
    unbound(guest, balloon, dead=bool(guest.variant))
