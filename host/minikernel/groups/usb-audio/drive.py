# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Pull the sound card out while it plays, and plug it in again."""


def drive(guest):
    guest.request("unplug")
    guest.command("device_del", id="sound")
    guest.event("DEVICE_DELETED")
    guest.answer()
    guest.request("plug")
    guest.command("device_add", driver="usb-audio", id="sound", bus="hc.0", audiodev="snd")
    guest.answer()
