# udi_uas

A `udi_scsi` host adapter driver for USB Attached SCSI (interface class 08,
subclass 06, protocol 62) over `udi_usbdi`. QEMU offers such a device as
`usb-uas`.

## Sources

The code is original. The structure of the information units, pipe usage
descriptors, response codes and task management functions are facts from the
T10 USB Attached SCSI standard, taken from the definitions in
`hw/usb/dev-uas.c` in QEMU 9.2. The device's behaviour comes from reading that
file and from trying it. No code was copied. Command and sense formats follow
SPC and MMC. The binding and enumeration follow `udi_umass` in this tree.

## Interface

One `udi_scsi` child for each logical unit in the answer to REPORT LUNS that
also answers an INQUIRY, up to 16, with the usual attributes. `scsi_lun` is the
LUN as the device reports it, so the numbers may have gaps.

* 16 commands are with the device at a time, 12 of them for one unit, and 32
  wait. The next one gets `UDI_STAT_BUSY`. A command moves as much as the host
  controller driver takes, 1 MiB on EHCI and xHCI. A longer one gets
  `UDI_STAT_NOT_SUPPORTED`.
* A data phase that the client did not provide for ends the command with
  `UDI_STAT_DATA_OVERRUN`, or `UDI_SCSI_STAT_DEVICE_PHASE_ERROR` if the
  directions differ.
* Control requests: abort and clear task set, LUN, target and bus reset. The
  last two reset every unit. The others get `UDI_STAT_NOT_SUPPORTED`. No events
  are sent.
* CDBs are not filtered. Access policy belongs to the peripheral driver. This
  differs from `udi_umass`.

## Behaviour

* A command past its deadline (30 seconds if the client gives none) loses its
  data transfer and gets ABORT TASK. If the device refuses that or does not
  answer within three seconds, LOGICAL UNIT RESET follows, which ends the
  unit's other commands too. If that fails, the driver takes the device out of
  service: its commands fail until it is unplugged.
* `udi_channel_op_abort()` returns a waiting command and aborts a running one,
  with `UDI_STAT_ABORTED`, on the next tick of a 100 ms timer.
* Unbind of a client aborts its commands with `UDI_STAT_TERMINATED`. One that
  finishes before the abort succeeds. After an unplug commands end with
  `UDI_SCSI_STAT_NOT_PRESENT`.

## Tests

`make check-usb-uas`, `make check-usb-uas-rv64` and `make check-usb-uas-arm64`
with QEMU 8.2.2, behind xHCI and EHCI at high speed. See the
[test](../../host/minikernel/groups/usb-uas/README.md).

`make check-usb-uas-faults`, also with `-rv64` and `-arm64`, changes requests
and answers between the driver and the bus driver: unreadable answers, failed
transfers, task management that is refused or not answered, wrong descriptors.
See the [test](../../host/minikernel/groups/usb-uas-faults/README.md).

## Limits

* No SuperSpeed. A UAS device needs bulk streams there, which `udi_usbdi` does
  not have. The driver reports that and does not bind, so such a device
  does not work on a SuperSpeed port.
* Only alternate setting 0 is looked at. Most real enclosures have the
  bulk-only protocol there and UAS as setting 1. They bind to `udi_umass`.
* Only tested with QEMU, never with a real device.
* Units that appear or disappear later are not noticed. More than 16 units:
  the rest is reported in the log and ignored.
* A device that is out of service cannot be reset: `udi_usbdi` has no port
  reset.
* If the device has more data than the buffer, QEMU's never finishes the
  command. It ends at its deadline with `UDI_STAT_TIMEOUT`.
* The errors of pipes and answers were only tested by changing what the driver
  sees. QEMU's device refuses to clear a halted endpoint, so a successful clear
  is untested. So are errors of the data-out pipe, babble, a second READY for a
  command, and more than four errors in a row.
* An unplug during a data transfer is untested: QEMU 8.2.2 stops with an
  assertion.
