# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Change the discs and look at the tray from outside the guest."""

import json

DISCS = {"2": "cd2", "3": "dvd3", "4": "cd4"}
# (block, errno, once): ENODATA becomes MEDIUM ERROR, EIO ABORTED COMMAND,
# EREMOTEIO HARDWARE ERROR and EDOM the status TASK SET FULL.
FAULTS = ((40, 61, False), (60, 5, True), (80, 5, False), (100, 121, False), (120, 33, True))

REQUESTS = {
    "": ("tray open", "tray closed", "locked", "unlocked", "insert 2", "remove", "insert 3",
         "insert 4", "unlocked"),
    "empty": ("insert 2", "force 3", "locked", "unlocked"),
    "usb": ("usb locked", "insert 2", "unplug"),
    "usb-old": ("usb locked", "insert 2", "unplug"),
}


def drive_state(guest):
    return next(d for d in guest.command("query-block")
                if (d.get("qdev") or "").split("/")[-1] == "cd")


def insert(guest, disc, force=False):
    name = path = str(guest.run / f"{DISCS[disc]}.iso")
    if disc == "4":
        rules = [{"event": "read_aio", "sector": block * 4, "errno": errno, "once": once}
                 for block, errno, once in FAULTS]
        path = "json:" + json.dumps({
            "driver": "raw",
            "file": {"driver": "blkdebug", "inject-error": rules,
                     "image": {"driver": "file", "filename": name}}})
    guest.command("blockdev-change-medium", id="cd", filename=path, format="raw",
                  read_only_mode="read-only", force=force)


def act(guest, request):
    """Do or check what the guest asked for."""
    if request in ("tray open", "tray closed"):
        opened = request == "tray open"
        event = guest.event("DEVICE_TRAY_MOVED")["data"]
        guest.require(event["tray-open"] == opened == drive_state(guest)["tray_open"], request)
        guest.passed(f"QEMU reports the {request}")
    elif request in ("locked", "usb locked"):
        guest.require(drive_state(guest)["locked"], "the tray is not locked")
        try:
            guest.command("eject", id="cd")
        except RuntimeError as error:
            guest.require("locked" in str(error), f"eject: {error}")
        else:
            guest.require(False, "QEMU ejected a locked disc")
        guest.passed("QEMU cannot eject the locked disc")
    elif request == "unlocked":
        guest.require(not drive_state(guest)["locked"], "the tray is still locked")
        guest.passed("QEMU reports the tray unlocked")
    elif request == "remove":
        guest.command("eject", id="cd")
        guest.require("inserted" not in drive_state(guest), "the disc is still there")
    elif request == "unplug":
        guest.command("device_del", id="bot")
    else:
        verb, disc = request.split()
        insert(guest, disc, verb == "force")


def drive(guest):
    for request in REQUESTS[guest.variant]:
        guest.request(request)
        act(guest, request)
        if request != "unplug":		# the guest reads on instead of waiting
            guest.answer()
