# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Do what the guest asks for: hold back, compare and plug disks, send input. Also for ehci."""

import re

# As in usb.c: sector, count
WRITES = ((512, 128), (700, 1), (703, 7), (1023, 1))


def throttle(guest, tag):
    """1 KiB a second from now on. The next request still passes at once."""
    reply = guest.monitor(f"block_set_io_throttle d{tag} 1024 0 0 0 0 0")
    guest.require(not reply.strip(), reply)


def check_writes(guest):
    images = sorted(guest.run.glob("disk*.img.orig"))
    for path in images:
        tag = int(re.search(r"\d+", path.name)[0])
        want = bytearray(path.read_bytes())
        if tag in guest.written:
            for k, (lba, count) in enumerate(WRITES):
                want[lba * 512:(lba + count) * 512] = guest.pattern(tag * 16 + k, 0, count * 512)
        have = path.with_suffix("").read_bytes()
        guest.require(have == want, f"{path.with_suffix('').name} has the wrong contents")
    guest.passed(f"{len(images)} images, {len(guest.written)} of them written, are as expected")


def input_events(guest, down):
    events = [{"type": "key", "data": {"down": down, "key": {"type": "qcode", "data": "a"}}},
              {"type": "btn", "data": {"down": down, "button": "left"}}]
    if down:
        events += [{"type": "rel", "data": {"axis": axis, "value": value}}
                   for axis, value in (("x", 17), ("y", -9))]
    guest.command("input-send-event", events=events)


def plug(guest, what, bus, port):
    """The backends are already there, by the names in run.sh."""
    if what == "net":
        device = {"driver": "usb-net", "netdev": "n1"}
    else:
        device = {"driver": "usb-storage", "drive": what.replace("disk", "d")}
    guest.command("device_add", id=what, bus=bus, port=port, **device)


def drive(guest):
    if guest.variant == "badimage":
        return
    guest.written = set()
    while True:
        action, *args = guest.request("(.*)")[1].split()
        if action == "throttle":
            throttle(guest, *args)
        elif action == "written":
            guest.written = {int(tag) for tag in args}
            check_writes(guest)
        elif action in ("press", "release"):
            input_events(guest, action == "press")
        elif action == "plug":
            plug(guest, *args)
        elif action == "unplug":
            guest.command("device_del", id=args[0])
            while guest.event("DEVICE_DELETED")["data"].get("device") != args[0]:
                pass
        elif action == "done":
            check_writes(guest)
        else:
            guest.require(False, f"unknown request {action!r}")
        guest.answer()
        if action == "done":
            return
