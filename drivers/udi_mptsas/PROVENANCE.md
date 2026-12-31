# udi_mptsas

A `udi_scsi` host driver for the LSI SAS1068 (PCI ID 1000:0054), a
Fusion-MPT host adapter, as QEMU's `mptsas1068` models it. Each logical unit
found at bind becomes one child.

## Sources

The code is original. The hardware facts (registers, the doorbell handshake,
the layout of the MPI 1.5 messages, status codes) come from reading QEMU 9.2:
`hw/scsi/mptsas.c` (GPL) and `hw/scsi/mpi.h` (LSI's message definitions, BSD).
No code was copied from either. The SCSI side follows the UDI 1.01 SCSI Driver
Specification, SPC-4 for REPORT LUNS and INQUIRY, and SAM for the task
management functions. The structure follows `udi_edu` and `udi_vioscsi`.

## Behaviour

* 16 commands are with the adapter at a time, and at most 12 of one unit if
  there are several. 64 more wait, 32 of one unit. The next one gets
  `UDI_STAT_RESOURCE_UNAVAIL`.
* A command moves up to 64 KiB, through the driver's own DMA pages. Longer
  requests get `UDI_STAT_NOT_SUPPORTED`.
* The time limit of a command starts when it gets a slot. After the limit
  (30 s if the client gives none) the driver sends ABORT TASK, and the command
  fails with `UDI_STAT_TIMEOUT`. If it has not come back 3 s later, the
  adapter is reset.
* An adapter reset ends all commands at the IOC. Those that were not the
  reason get `UDI_SCSI_STAT_ABORTED_HD_BUS_RESET`. Waiting commands go on
  afterwards. A fault of the IOC and an answer that makes no sense lead there
  too. If the reset does not work within 20 s, all commands fail and the
  driver has to be unbound.
* `udi_channel_op_abort()` and the control functions for task sets, units,
  targets and the bus are supported. CLEAR ACA is not.
* Unbind returns open commands with `UDI_STAT_TERMINATED`. It leaves the IOC
  in the ready state with interrupts masked. If that fails, the driver gives
  up its DMA pages instead of freeing them, as the IOC could still write there.
* The driver does not restrict writes. That is up to the SCSI client.
* A handshake polls the adapter within one PIO list, for 50 ms at most. Task
  management uses one, and starting the IOC uses four.

The driver checks the reply addresses, contexts and transfer lengths that the
adapter reports before it uses them.

## Tests

`make check-mptsas`, `make check-mptsas-rv64` and `make check-mptsas-arm64`
with QEMU 8.2.2, `scsi-hd` and `scsi-cd`, and two adapters, one of them with
`msi=off` and a `sas_address`. See the
[test](../../host/minikernel/groups/mptsas/README.md).

## Limits

* Only QEMU has been tested. The manifest therefore asks for the subsystem ID
  of QEMU's device, 1000:8000, and does not match physical boards.
* No firmware download, hot-plug or event messages. A disk that is plugged in
  later is not found. The commands of a removed one get
  `UDI_SCSI_STAT_NOT_PRESENT`.
* Bus 0, 16 units, and 8 units per target with flat or peripheral addresses.
* INTx only. MSI stays off.
* A unit that returns fewer than 36 bytes of INQUIRY data is not offered.
* A READ needs a buffer of exactly the size its CDB asks for. With a larger
  one, QEMU counts more bytes than the buffer has, and the driver fails the
  command with `UDI_STAT_HW_PROBLEM`.
* QEMU's IOC can lose a handshake if a command completes in the middle. The
  driver then tries again, up to five times. The tests do not provoke this.
* Untested: a message unit reset that fails while the IOC is alive, a second
  hard reset in a row, reply frames running out, more than 16 units, and
  adapters with fewer credits than 16.
* Tried by hand with a changed driver, on x86-64 only: a refused bus bind, a
  refused interrupt attachment, and a reset together with a reply to the scan.
  An error status from `udi_pio_trans()` is handled but has not been tried.
