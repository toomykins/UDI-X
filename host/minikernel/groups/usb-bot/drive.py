# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Pull the device out during I/O and plug it in again with three disks."""

DISKS = ((0, "BOTREAD", "read"), (1, "BOTWRITE", "write"), (2, "BOTSLOW", "slow"))


def drive(guest):
    if guest.variant == "corrupt":
        guest.wait_for(r"FAIL: bot read: LBA 1234 .*")
        return
    guest.request("unplug", timeout=100)  # the disk is slow
    guest.command("device_del", id="bot")
    guest.answer()
    guest.request("plug")
    guest.event("DEVICE_DELETED")
    # QEMU attaches a hot-plugged usb-bot only when its disks are there
    guest.command("device_add", driver="usb-bot", id="again", bus="hc.0", port="1")
    for lun, product, drive_id in DISKS:
        guest.command("device_add", driver="scsi-hd", id=f"again-{lun}", bus="again.0",
                      lun=lun, drive=drive_id, vendor="UDI-X", product=product, ver="1.0")
    guest.command("qom-set", path="/machine/peripheral/again", property="attached",
                  value=True)
    guest.answer()
