# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Pull the device out twice, the second time with commands outstanding, plug it
in again, and offer another one at SuperSpeed."""

DISKS = ((0, "UASREAD", "read"), (1, "UASWRITE", "write"), (2, "UASSLOW", "slow"),
         (5, "UASBAD", "bad"))


def plug(guest, name, port, disks):
    """QEMU attaches a hot-plugged usb-uas only when its disks are there."""
    guest.command("device_add", driver="usb-uas", id=name, bus="hc.0", port=port)
    for lun, product, drive in disks:
        guest.command("device_add", driver="scsi-hd", id=f"{name}-{lun}",
                      bus=f"{name}.0", lun=lun, drive=drive, vendor="UDI-X",
                      product=product, ver="1.0")
    guest.command("qom-set", path=f"/machine/peripheral/{name}", property="attached",
                  value=True)


def limit(guest, rate):
    """Bytes a second from the slow disk, 0 for no such limit. With 1 the next read
    still works. The ones after it take an hour."""
    guest.command("qom-set", path="/objects/limit", property="limits",
                  value={"bps-total": rate})


def drive(guest):
    if guest.variant == "corrupt":
        guest.wait_for(r"FAIL: uas read: LBA 1234 .*")
        return
    port = "2" if guest.variant == "ehci" else "3"
    for old, new in (("uas", "second"), ("second", "third")):
        if old == "second":
            guest.request("stall")
            limit(guest, 1)
            guest.answer()
        guest.request("unplug", timeout=100)  # the disk is slow
        guest.command("device_del", id=old)
        guest.answer()
        guest.request("plug")
        while guest.event("DEVICE_DELETED")["data"].get("device") != old:
            pass
        limit(guest, 0)
        plug(guest, new, port, DISKS)
        guest.answer()
    if guest.variant != "ehci":
        guest.request("superspeed")
        plug(guest, "super", "1", ((0, "UASSUPER", "super"),))
        guest.wait_for(r"udi_uas: not bound: SuperSpeed .*")
        guest.answer()
