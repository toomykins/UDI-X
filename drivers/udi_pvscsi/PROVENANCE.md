# udi_pvscsi

A `udi_scsi` host adapter driver for VMware's paravirtual SCSI adapter
(PVSCSI, PCI ID 15ad:07c0), which QEMU offers as `pvscsi`.

## Sources

The code is original. VMware has no public specification of this adapter.
The registers, commands, ring and descriptor layouts and status values are
facts from two headers, `hw/scsi/vmw_pvscsi.h` in QEMU 9.2 and
`drivers/scsi/vmw_pvscsi.h` in Linux 6.17. The device's behaviour comes from
reading `hw/scsi/vmw_pvscsi.c` and from trying it. No code was copied. The
opcodes and parameter lists follow SPC, SBC and MMC.

## Interface

One `udi_scsi` child for each target that answers an INQUIRY at bind, up to
16, with the usual attributes. The adapter only has LUN 0 and 64 targets.
Later the adapter's hot-plug messages add and remove children.

* Eight commands are with the adapter at a time and 48 wait. The next one
  gets `UDI_STAT_BUSY`. A command moves up to 64 KiB through a bounce buffer.
  A longer one gets `UDI_STAT_NOT_SUPPORTED`.
* The adapter has to know the direction of a transfer. A command with the
  wrong one, or a READ or WRITE without a buffer, gets
  `UDI_STAT_NOT_UNDERSTOOD`: QEMU would never complete it, and the abort or
  reset that follows would stop or crash QEMU.
* Control requests: abort and clear task set, LUN, target and bus reset.
  The others get `UDI_STAT_NOT_SUPPORTED`. No events are sent.
* CDBs are not filtered. Access policy belongs to the peripheral driver.

## Behaviour

* A command past its deadline (30 seconds if the client gives none) is
  aborted. If the adapter does not return it within a second, the driver
  resets the adapter, ends all commands and sets up the rings again. An
  abort or control request that has no effect ends the same way.
* `udi_channel_op_abort()` returns a waiting command and aborts a running
  one, with `UDI_STAT_ABORTED`.
* Unbind of a client aborts its commands. Unbind of the device resets the
  adapter first. Both return the commands with `UDI_STAT_TERMINATED`. One
  that finishes before the abort succeeds.
* A timer finds completions that had no interrupt, within 200 ms.
* If a reset fails, the driver takes the adapter out of service and fails all
  commands.

QEMU's adapter reports that a transfer was short but not its length. For
commands with a parameter list the driver takes the length from the list's
header and the CDB. For others it reports `UDI_STAT_DATA_OVERRUN`.

## Tests

`make check-pvscsi`, `make check-pvscsi-rv64` and `make check-pvscsi-arm64`
with QEMU 8.2.2: the default device, and `use_msg=0` with
`x-old-pci-configuration=on` and `x-disable-pcie=on`. See the
[test](../../host/minikernel/groups/pvscsi/README.md).

## Limits

* Only tested with QEMU, never with a VMware product. VMware's adapter may
  report transfer lengths and errors that QEMU does not.
* QEMU's adapter moves the whole buffer of a READ or WRITE, even if the CDB
  has fewer blocks. The client has to keep them equal. The driver does not
  know the block size and cannot check.
* QEMU waits for the I/O of a command that it aborts, and the machine stops
  meanwhile. The driver aborts the oldest one first to keep that short.
* Interrupts use INTx. The adapter's MSI and its request call threshold are
  not used.
* More than 16 targets at a time: the rest is reported in the log and
  ignored.
* A target that is plugged in or removed in the instant of an adapter reset
  can go unnoticed: the adapter has no message ring then.
* Untested: a failed reset, broken ring indices, failed allocations, a
  shared interrupt, and removal of a target with commands outstanding.
