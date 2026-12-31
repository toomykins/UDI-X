# udi_sr

A UDI driver for CD, DVD and Blu-ray drives (SCSI device type 5) on any
`udi_scsi` host adapter. The disc is a read-only `udi_x_blk` device, the tray a
`udi_gio` device whose operations are in [sr_tray.h](sr_tray.h).

Written for this project from the T10 standards SPC-4 (INQUIRY, TEST UNIT READY,
sense data) and MMC-6 (READ CAPACITY, READ(10), READ TOC/PMA/ATIP, GET
CONFIGURATION, GET EVENT STATUS NOTIFICATION, START STOP UNIT, PREVENT ALLOW
MEDIUM REMOVAL). Linux `drivers/scsi/sr.c` and QEMU `hw/scsi/scsi-disk.c` and
`scsi-bus.c` were read for facts, such as which sense codes follow a medium
change. No code was copied from them.

## Limits

* Read-only, 2048-byte blocks as the drive reports them, one command at a time,
  at most 64 KiB each. No audio, raw or multi-session access, no burning.
* The driver looks for a new disc once a second. A read notices one at once.
* No power management, no READ CAPACITY(16).
* RECOVERED ERROR is retried, because the host adapters return no data with it.
* The host adapter must pass the MMC commands. [udi_umass](../udi_umass/) refuses
  START STOP UNIT, so there is no eject or load behind it.
* A drive or an adapter without media events, profiles or a table of contents is
  used without them. Medium changes then come from unit attentions. The test
  makes such a drive from QEMU's, by changing opcodes.

## Open questions

* `udi_x_blk` has no operations for a tray, hence the private `udi_gio`
  interface. It is a draft.
* The block device enumerates with the new `blk_kind` value `cdrom`, so
  partition and disk clients do not bind to it.

## Tested

QEMU 8.2.2, `scsi-cd` on `virtio-scsi-pci` (x86-64 `pc` and `q35`, RV64 and
AArch64 `virt`) and on `usb-bot` behind `qemu-xhci`. The test is
[host/minikernel/groups/sr](../../host/minikernel/groups/sr/README.md).

Not tested: real drives, the wait for a disc to spin up, command timeouts, bus
resets, a tray button, other host adapters. The USB drive is unplugged with
reads outstanding. An idle one may unbind without the GONE event.
