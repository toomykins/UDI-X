# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Plug a disk into the running adapter and pull it out again."""

# Everything before the first request takes a while on a busy host.
LONG = 100


def drive(guest):
    if guest.variant == "corrupt":
        guest.wait_for(r"FAIL: pvscsi read: LBA 1234 .*", LONG)
        return
    if guest.variant == "shared":
        guest.request("pull", LONG)
        guest.command("device_del", id="t5")
        guest.event("DEVICE_DELETED")
        guest.answer()
        return
    for _ in range(1 if guest.variant == "old" else 2):
        guest.request("plug", LONG)
        guest.command("device_add", driver="scsi-hd", id="plugged", bus="hba.0",
                      scsi_id=9, drive="plug", vendor="UDI-X", product="PVPLUG",
                      ver="1.0")
        guest.answer()
        guest.request("unplug")
        guest.command("device_del", id="plugged")
        guest.event("DEVICE_DELETED")
        guest.answer()
