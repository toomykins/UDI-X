# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Replace the device each time the guest asks for it."""

DISKS = ((0, "FLTREAD", "read"), (1, "FLTSLOW", "slow"))


def drive(guest):
    port = "2" if guest.variant == "ehci" else "3"
    for n in range(2):
        guest.request("unplug", timeout=100)  # the disk is slow
        guest.command("device_del", id=f"uas{n}")
        guest.answer()
        guest.request("plug")
        while guest.event("DEVICE_DELETED")["data"].get("device") != f"uas{n}":
            pass
        # QEMU attaches a hot-plugged usb-uas only when its disks are there
        new = f"uas{n + 1}"
        guest.command("device_add", driver="usb-uas", id=new, bus="hc.0", port=port)
        for lun, product, node in DISKS:
            guest.command("device_add", driver="scsi-hd", id=f"{new}-{lun}",
                          bus=f"{new}.0", lun=lun, drive=node, vendor="UDI-X",
                          product=product, ver="1.0")
        guest.command("qom-set", path=f"/machine/peripheral/{new}", property="attached",
                      value=True)
        if n == 0:
            guest.wait_for(r"udi_uas: not bound: .*")
        guest.answer()
