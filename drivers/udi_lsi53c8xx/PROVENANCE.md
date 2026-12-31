# udi_lsi53c8xx

A `udi_scsi` host adapter driver for the Symbios/LSI 53C810 (PCI ID
1000:0001) and 53C895A (1000:0012), as emulated by QEMU's `lsi53c810` and
`lsi53c895a`.

## Sources

The code is original, including the program in [`script.c`](script.c) that
the chip runs. Hardware facts come from:

* *NCR 53C810 PCI-SCSI I/O Processor Data Manual*, May 1993, and *Symbios
  SYM53C895 PCI-Ultra2 SCSI I/O Processor Data Manual*, version 3.0,
  September 1998, both at
  [bitsavers](https://bitsavers.org/components/ncr_symbios/scsi/): registers,
  SCRIPTS instructions, interrupts and the byte count after a phase mismatch.
  No manual for the 53C895A itself was at hand. It is treated as a 53C895.
* `hw/scsi/lsi53c895a.c` in QEMU: which instructions, messages and phases
  the model knows, and where it differs from the manuals.
* `drivers/scsi/sym53c8xx_2/sym_defs.h` in Linux 6.17: register names and
  bits, to check the manuals' scans.
* SCSI-2 for messages, commands and sense data.

No code from QEMU or Linux was copied, and no SCRIPTS code from anywhere.

## Behaviour

* Up to 7 targets on the 53C810 and 15 on the 53C895A. The adapter has ID 7.
  Each target that answers INQUIRY becomes a child for its LUN 0.
* Each target runs one untagged command and queues four more. All targets
  can work at the same time: they disconnect and reselect.
* Transfers go through a 64 KiB DMA buffer per bound target. Larger requests
  get `UDI_STAT_NOT_SUPPORTED`.
* After CHECK CONDITION the driver fetches the sense data itself.
* Data that nobody asked for is dropped and reported as
  `UDI_STAT_DATA_OVERRUN`. If a target wants more data than there is, the
  driver aborts the command and never sends padding. A real target may insist
  on the byte that it has asked for. The driver then resets the bus.
* A command that times out (30 s if the client names no limit) gets an ABORT
  message. If that has no effect within two seconds, the driver resets the
  bus. The commands of all targets end then, with
  `UDI_SCSI_STAT_ABORTED_HD_BUS_RESET` for the bystanders.
* A 100 ms timer runs while commands are outstanding. It also notices a chip
  that has stopped without an interrupt.
* Control requests: abort and clear task set, target reset and bus reset.
  The others get `UDI_STAT_NOT_SUPPORTED`.
* Unbind ends all requests with `UDI_STAT_TERMINATED`.

QEMU 8.2.2 does not stop the program at a phase mismatch if a command ends
while the program waits for its data. `STOP_IF_SHORT` in `script.c` handles
that and does nothing on a real chip.

## Tests

`make check-lsi53c8xx`, `make check-lsi53c8xx-rv64` and
`make check-lsi53c8xx-arm64` with QEMU 8.2.2, `scsi-hd` and `scsi-cd`. See
the [test](../../host/minikernel/groups/lsi53c8xx/README.md).

## Limits

* Never tried on a real chip. The clock setting assumes 40 MHz, the usual
  crystal. Termination, cable modes and the serial EEPROM are not looked at.
* Asynchronous 8-bit transfers only, no negotiation of speed or width. This
  is slow on real hardware but always allowed.
* Other members of the family are not matched, as nothing here could test
  them.
* LUN 0 only, no tagged commands, no target mode, no asynchronous events.
* No hot-plug: the bus is scanned once, at bind. That takes 0.4 s for each
  unused ID. A disk that is removed later fails with
  `UDI_SCSI_STAT_SELECTION_TIMEOUT`.
* RESTORE POINTERS is only accepted before any data has moved. Otherwise it
  leads to a bus reset. A target that disconnects after data without SAVE
  DATA POINTER is assumed to continue where it stopped.
* Untested, because QEMU has no way to cause them: parity, bus and DMA
  errors, a reset by another initiator, and a data phase that is interrupted
  in the middle and resumed.
* Also untested: an unbind while the bus is being scanned, a refused
  interrupt, `UDI_SCSI_NO_DISCONNECT` (QEMU's targets ignore it), and a
  control request that arrives while an ABORT message is on its way. Failed
  DMA allocations were tried by hand with a changed driver, once for the
  program and once for a target's buffer. No test repeats that.
