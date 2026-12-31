# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Ask for memory, and compare what the guest did with QEMU's records."""

import re
import socket

EDGE = 8192
SINK = "migration.sock"     # drive() runs in the directory of the boot


class Device:
    """One virtio-mem-pci device according to QEMU, not to the guest."""

    def __init__(self, guest, number):
        self.guest, self.id = guest, f"mem{number}"
        self.info = self.query()
        self.addr, self.block = self.info["memaddr"], self.info["block-size"]

    def query(self):
        found = {d["data"]["id"]: d for d in self.guest.command("query-memory-devices")}
        self.guest.require(found[self.id]["type"] == "virtio-mem", "wrong device type")
        return found[self.id]["data"]

    def request(self, blocks):
        self.guest.command("qom-set", path=f"/machine/peripheral/{self.id}",
                           property="requested-size", value=blocks * self.block)

    def size(self, blocks, when):
        size = self.query()["size"]
        self.guest.require(size == blocks * self.block,
                           f"{when}: {size} bytes plugged, not {blocks} blocks")

    def contents(self, filled, zero=()):
        """The whole blocks, also where the guest did not write."""
        for n in (*filled, *zero):
            want = bytes(self.block)
            if n in filled:
                seed = n + 1
                want = (self.guest.pattern(seed, 0, EDGE) + bytes(self.block - 2 * EDGE) +
                        self.guest.pattern(seed, EDGE, EDGE))
            have = self.guest.memory(self.addr + n * self.block, self.block)
            if have != want:
                at = next(i for i in range(self.block) if have[i] != want[i])
                raise RuntimeError(f"{self.id} block {n} differs at {at:#x}")

    def present(self):
        return "Cannot access" not in self.guest.monitor(f"xp /1wx {self.addr:#x}")


class Trace:
    """The requests that reached QEMU."""

    def __init__(self, guest):
        self.guest, self.at = guest, 0

    def news(self, device):
        text = (self.guest.run / "trace.log").read_text()
        new, self.at = text[self.at:], len(text)
        out = []
        for line in new.splitlines():
            if "virtio_mem_unplug_all_request" in line:
                out.append("unplug all")
            elif m := re.search(r"virtio_mem_(plug|unplug)_request addr=0x([0-9a-f]+) "
                                r"nb_blocks=(\d+)", line):
                block, rest = divmod(int(m[2], 16) - device.addr, device.block)
                self.guest.require(rest == 0, f"odd address: {line}")
                out.append((m[1], block, int(m[3])))
        return out

    def check(self, device, want):
        have = self.news(device)
        self.guest.require(have == want, f"QEMU got {have}, not {want}")


def ranges(guest, devices):
    for device in reversed(devices):
        # The first one includes the guest's start, slow on a busy host.
        m = guest.request(r"range (\d+) ([0-9a-f]+) ([0-9a-f]+) (\d+) (\d+)", timeout=90)
        have = (f"mem{m[1]}", int(m[2], 16), int(m[3], 16), int(m[4]) * int(m[3], 16), int(m[5]))
        info = device.info
        want = (device.id, info["memaddr"], info["block-size"], info["max-size"], info["node"])
        guest.require(have == want, f"the guest says {have}, QEMU {want}")
        guest.answer()
    guest.passed("address, block size, range and node are QEMU's")


def resize(guest, devices, unit, blocks):
    guest.request(f"request {unit} {blocks}")
    devices[unit].request(blocks)
    guest.answer()


def plain(guest, devices, trace):
    device = devices[0]
    resize(guest, devices, 0, 32)

    guest.request("plugged")
    trace.check(device, [("plug", 0, 4), ("plug", 10, 6), ("plug", 100, 1)])
    device.size(11, "plugged")
    guest.event("MEMORY_DEVICE_SIZE_CHANGE")
    device.contents((0, 1, 2, 3, *range(10, 16), 100))
    guest.passed("11 blocks hold what the guest has written")
    guest.answer()

    guest.request("refused")
    device.size(11, "refused")
    guest.answer()

    guest.request("unplugged")
    device.size(8, "unplugged")
    device.contents((0, 1, *range(10, 16)), zero=(2, 3, 100))
    guest.passed("the contents of 3 blocks are gone, 8 are intact")
    guest.answer()

    guest.request("migrate")
    # Nobody reads from the socket. QEMU fills its buffer with a part of the
    # guest's memory and then waits, until the migration is cancelled. With a
    # limit on the bandwidth instead, the end would come after some time.
    with socket.socket(socket.AF_UNIX) as sink:
        sink.bind(SINK)
        sink.listen(1)
        guest.command("migrate", uri=f"unix:{SINK}")
        while (status := guest.command("query-migrate").get("status")) == "setup":
            pass
        guest.require(status == "active", f"migration: {status}")
        guest.answer()
        guest.request("cancel")
        guest.require(guest.command("query-migrate")["status"] == "active",
                      "migration has ended")
        device.size(8, "during the migration")
        guest.command("migrate_cancel")
        while (status := guest.command("query-migrate")["status"]) == "cancelling":
            pass
    guest.require(status == "cancelled", f"migration: {status}")
    trace.news(device)
    guest.answer()

    resize(guest, devices, 0, 4)
    guest.request("empty")
    trace.check(device, [("plug", 20, 1), ("plug", 30, 1), ("plug", 50, 1), "unplug all"])
    device.size(0, "empty")
    device.contents((), zero=(0, 1, 10, 20, 30))
    guest.passed("nothing is plugged, and the contents are gone")
    guest.answer()

    guest.request("unbound")
    # The first of three requests was in the device.
    trace.check(device, [("plug", 0, 2), ("plug", 2, 1)])
    device.size(3, "unbound")
    device.contents((0, 1), zero=(2,))
    guest.passed("the blocks outlive the driver")
    guest.answer()


def nodes(guest, devices, trace):
    def absent(*which):
        guest.request(" ".join(["absent", *map(str, which)]))
        have = tuple(n for n, d in enumerate(devices) if not d.present())
        guest.require(have == which, f"no memory for {have}, expected {which}")
        guest.answer()

    absent(0, 1)
    resize(guest, devices, 1, 8)
    resize(guest, devices, 0, 6)
    absent(0)
    guest.request("present")
    guest.require(all(d.present() for d in devices), "plugged memory is not there")
    devices[0].size(2, "first")
    devices[1].size(3, "second")
    guest.answer()
    guest.request("filled")
    devices[0].contents((1, 2))
    devices[1].contents((), zero=(5, 6, 7))
    guest.passed("each device has its own memory")
    guest.answer()
    absent(1)
    absent(0, 1)
    guest.passed("the memory comes and goes with the first and last block")


def rebind(guest, devices, trace):
    device = devices[0]
    resize(guest, devices, 0, 8)
    for _ in range(2):
        guest.request("unloaded")
        device.size(4, "unloaded")
        device.contents((4, 5, 6, 7))
        guest.answer()
    trace.check(device, [("plug", 4, 4)])
    guest.passed("4 blocks are intact without a driver")
    resize(guest, devices, 0, 0)
    guest.request("empty")
    trace.check(device, [("unplug", 4, 1), ("plug", 0, 1), ("plug", 10, 1),
                         ("plug", 12, 1), "unplug all"])
    device.size(0, "empty")
    guest.answer()


def drive(guest):
    devices = [Device(guest, n) for n in range(2 if guest.variant == "nodes" else 1)]
    trace = Trace(guest)
    ranges(guest, devices)
    steps = {"": plain, "nodes": nodes, "rebind": rebind}
    steps[guest.variant](guest, devices, trace)
