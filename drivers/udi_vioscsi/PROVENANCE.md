# udi_vioscsi provenance

Original UDI-X code under BSD-3-Clause.

The adapter follows [VIRTIO 1.2](https://docs.oasis-open.org/virtio/virtio/v1.2/virtio-v1.2.html)
section 5.6, the UDI 1.01 SCSI Driver Specification and the SCSI command
definitions in SPC-4 and SBC-3. It uses the shared virtio transport and
follows the queue and teardown conventions of [udi_vioblk](../udi_vioblk/).

## Limitations

* Read-only. Commands that write, and any command `cdb_check()` does not
  list (SYNCHRONIZE CACHE and REPORT LUNS among them), are refused with sense
  data and never reach the device.
* Target 0, LUN 0 only, a disk or a CD/DVD drive. There is no bus scan. A
  drive also gets the MMC commands that [udi_sr](../udi_sr/) uses.
* One command at a time, at most 64 KiB, or less if the device's `seg_max`
  or `max_sectors` says so. The driver refuses larger requests.
* No task management, aborts, hot-plug, capacity change events or
  protection information. A command that times out takes the adapter out of
  service until it is unbound.
* The device must use the default sense and CDB sizes
  (96 and 32), as it does after a reset.
* A READ needs a buffer of exactly the size its CDB asks for. With a larger
  one, QEMU reports an impossible (negative) residual, and the driver fails the
  command with `UDI_STAT_HW_PROBLEM`.

Tested with QEMU 8.2.2:

* `virtio-scsi-pci`, `scsi-hd` and `scsi-cd` on x86-64, RV64 and AArch64.
* `virtio-scsi-device` on virtio-MMIO, register versions 1 and 2: the group
  [`virtio-mmio-io`](../../host/minikernel/groups/virtio-mmio-io/README.md) on RV64 and
  AArch64, and `make check-qtest GROUP=virtio-mmio` without a guest on other boards.

The timeout and device removal paths have not been exercised.
