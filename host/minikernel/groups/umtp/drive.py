# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Look at the exported directory and at the recorded USB packets."""

import struct
import time


class Test:
    def __init__(self, guest):
        self.guest = guest
        self.files = guest.run / "files"
        self.device, self.count = "mtp", 1

    def _wire(self):
        name = "usb.pcap" if self.count == 1 else f"usb{self.count}.pcap"
        return list(packets(self.guest.run / name))

    def cancelled(self, count):
        wire = self._wire()
        n = cancels(wire)
        self.guest.require(n == int(count), f"{n} cancel requests")
        # Each one is followed by clearing both bulk endpoints. Bulk OUT is also
        # cleared when the device refuses data.
        n_in, n_out = clears(wire, 0x81), clears(wire, 0x02)
        self.guest.require(n_in == n and n_out >= n,
                           f"{n} cancel requests, but {n_in} and {n_out} endpoints cleared")

    def in_data(self, what):
        """Did the transaction that timed out last get as far as its data?"""
        code, endpoint = {"SEND": (0x100D, 0x02), "GET": (0x1009, 0x81)}[what]
        wire = self._wire()
        last = max(i for i in range(len(wire)) if containers(wire[i:i + 1]))
        reached = (containers(wire[last:last + 1])[0][:2] == (COMMAND, code) and
                   any(p[1] == 3 and p[2] == endpoint for p in wire[last + 1:]
                       if p[0] == "S"))
        return "yes" if reached else "no"

    # ---- what the guest did ----

    def written(self, name, seed, size):
        got = (self.files / name).read_bytes()
        self.guest.require(got == self.guest.pattern(int(seed), 0, int(size)),
                           f"{name} is wrong, {len(got)} bytes")

    def folder(self, name):
        self.guest.require((self.files / name).is_dir(), f"no folder {name}")

    def missing(self, name):
        self.guest.require(not (self.files / name).exists(), f"{name} exists")

    def names(self, first, last, *more):
        want = set(range(int(first), int(last) + 1)) | {int(n) for n in more}
        have = {p.name for p in self.files.iterdir() if p.name.startswith("nn")}
        self.guest.require(have == {"n" * n for n in want},
                           f"names of {sorted(len(n) for n in have)} characters")

    # ---- the events ----

    def events_sent(self, last):
        """Wait until QEMU has sent the event for the file's data, and has no more."""
        end = time.monotonic() + 25
        while time.monotonic() < end:
            wire = self._wire()
            if (CHANGED, int(last)) in events(wire):
                if [p[0] for p in wire if p[1:3] == (1, 0x83)][-1] == "S":
                    return
            time.sleep(0.1)
        raise RuntimeError(f"no event for object {last}")

    def events_read(self, lost, *read):
        """The driver has the last ones, and has counted the others."""
        sent = [f"{code:x}:{handle:x}" for code, handle in events(self._wire())]
        self.guest.require(len(read) == 16 and list(read) == sent[-16:] and
                           int(lost) == len(sent) - 16,
                           f"{lost} events lost, {len(read)} read: {read}, sent: {sent}")

    # ---- what the guest is to notice ----

    def create(self, name, seed, size):
        """The file appears complete: QEMU looks at its size only once."""
        path = self.guest.run / name
        path.write_bytes(self.guest.pattern(int(seed), 0, int(size)))
        path.rename(self.files / name)

    def change(self, name, seed, size):
        with open(self.files / name, "r+b") as file:
            file.write(self.guest.pattern(int(seed), 0, int(size)))

    def delete(self, name):
        (self.files / name).unlink()

    def unplug(self):
        self.guest.command("device_del", id=self.device)
        self.guest.event("DEVICE_DELETED")

    def plug(self):
        self.count += 1
        self.device = f"mtp{self.count}"
        self.guest.command("device_add", driver="usb-mtp", id=self.device, bus="usb.0",
                           rootdir=str(self.guest.run / "other"), readonly=False,
                           pcap=f"usb{self.count}.pcap")

    def closed(self):
        """The driver leaves no transaction and no session behind."""
        wire = self._wire()
        self.guest.require(cancels(wire) == 3, f"{cancels(wire)} cancel requests")
        kind, code, number = containers(wire)[-1]
        self.guest.require((kind, code) == (RESPONSE, OK) and
                           containers(wire)[-2] == (COMMAND, CLOSE_SESSION, number),
                           f"the last containers are {containers(wire)[-2:]}")

    def bye(self):
        self.guest.require(not list((self.guest.run / "other").glob("n*")), "stray files")


# ---- what went over the wire ----

COMMAND, DATA, RESPONSE = 1, 2, 3
CLOSE_SESSION, OK, CHANGED = 0x1003, 0x2001, 0x4007


def packets(path):
    """(type, transfer type, endpoint, length, setup, data) from a usbmon capture"""
    data = path.read_bytes()
    at = 24
    while at < len(data):
        size = int.from_bytes(data[at + 8:at + 12], "little")
        head = data[at + 16:at + 80]
        length = int.from_bytes(head[32:36], "little")
        yield chr(head[8]), head[9], head[10], length, head[40:48], data[at + 80:at + 16 + size]
        at += 16 + size


def cancels(wire):
    return sum(p[0] == "S" and p[1] == 2 and p[4][:2] == b"\x21\x64" for p in wire)


def clears(wire, endpoint):
    setup = bytes([2, 1, 0, 0, endpoint])
    return sum(p[0] == "S" and p[1] == 2 and p[4][:5] == setup for p in wire)


def events(wire):
    """(code, object) of what the interrupt endpoint has answered"""
    return [struct.unpack("<HI", p[5][6:8] + p[5][12:16]) for p in wire
            if p[0] == "C" and p[1:3] == (1, 0x83) and len(p[5]) == 16]


def containers(wire):
    """(type, code, transaction) of the commands and responses"""
    found = []
    for kind, transfer, endpoint, length, _, data in wire:
        if transfer != 3 or length < 12 or length > 32 or len(data) < 12:
            continue
        size, what, code, number = struct.unpack("<IHHI", data[:12])
        if size == length and what == (RESPONSE if endpoint & 0x80 else COMMAND):
            found.append((what, code, number))
    return found


def drive(guest):
    if guest.variant == "badfile":
        guest.wait_for(r"FAIL: umtp: large\.bin: .*", 60)
        return
    test = Test(guest)
    while True:
        name, *args = guest.request(r"(.*)", 60)[1].split()
        guest.answer(getattr(test, name)(*args) or "")
        if name == "bye":
            return
