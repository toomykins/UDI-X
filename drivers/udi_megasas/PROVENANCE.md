# udi_megasas provenance

Original UDI-X code under BSD-3-Clause, for LSI MegaRAID SAS controllers
with the MFI firmware interface: SAS1078 (PCI 1000:0060) and SAS2108
(1000:0079).

There is no public specification of MFI. The hardware facts (registers,
firmware states, frame and structure layouts, command and status codes, the
SAS2108 reset sequence) come from reading QEMU's `hw/scsi/megasas.c` and
`mfi.h` and Linux's `drivers/scsi/megaraid`, both GPL. No code was taken
from them. The SCSI parts follow SPC-4, SBC-3 and the UDI 1.01 SCSI Driver
Specification.

## Behaviour

* A child for each logical disk, for each physical disk that the firmware
  exposes to the host (JBOD), and for each CD drive or other physical device.
  Physical disks that belong to an array are not presented.
* Reads and writes to logical disks use LD READ and LD WRITE frames. All other
  commands, and all those to physical devices, are passed through as CDBs.
* Writes are refused, with sense data, unless the controller is QEMU's, the
  instance attribute `%megasas_writes` is nonzero or the driver is built with
  `-DMEGASAS_ALLOW_WRITES`. A build with `-DMEGASAS_READ_ONLY` never writes.
* Late commands are aborted. If that fails, or the firmware restarts or
  faults, the controller is initialized again and commands to disks are sent
  again, at most twice each. A SAS1078 has no reset for the host, so a
  firmware fault there ends its service.
* ABORT TASK SET and CLEAR TASK SET work. Resets and queue depth requests get
  `UDI_STAT_NOT_SUPPORTED`.
* Unbind ends requests with `UDI_STAT_TERMINATED`, flushes the caches and shuts
  the controller down. If the firmware does not do that, the driver asks it to
  become READY, waits up to 10 s and frees its memory in any case. Only the
  PCI bus driver could then stop a controller that still uses it.

## Limitations

* At most 32 devices, 32 commands on the controller, 64 waiting and 128 KiB per
  command. Larger commands are refused, not split. Data is copied.
* DMA below 4 GiB. INTx only, no MSI or MSI-X.
* MFI reports no residual counts. A short data-in transfer is returned at full
  length, with zeros at the end.
* The firmware's events are not used: disks that are added, removed or fail
  are noticed only by their commands. There is no RAID management.
* The skinny (SAS2008) and Fusion controllers have other registers and are not
  matched.

## QEMU

Tested with QEMU 8.2.2, `megasas` and `megasas-gen2` with `scsi-hd` and
`scsi-cd`, on x86-64, RV64 and AArch64, also with `use_jbod=on` and
`max_cmds=4,max_sge=16`. The [test group](../../host/minikernel/groups/megasas/README.md)
lists the checks. The driver recognizes QEMU by the firmware's package version
and then does three things differently:

* Physical device numbers are SCSI ID and LUN, a byte each.
* A pass-through frame without data gets a scatter list entry, as QEMU fails it
  otherwise.
* LD READ and LD WRITE frames have a CDB length. QEMU 8.2.2 answers them with
  INVALID COMMAND OPERATION CODE otherwise.

QEMU resets the firmware when all interrupts are masked, reports PDs as not
exposed in RAID mode and completes other commands while it aborts one.

## Not tested

* Any real controller.
* The path from a busy firmware to READY (handshake, boot messages, a
  controller left OPERATIONAL), as QEMU is READY at once.
* An abort that has no effect, INIT failures, the retry limits, limits that
  change at a reset, and the removal of a controller in use.
* `%megasas_writes`. The test of refused writes uses the read-only build, which
  shares all but the decision with the default for other controllers.
