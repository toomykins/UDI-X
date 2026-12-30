# udi_esp provenance

Original UDI-X code under BSD-3-Clause. No code was copied.

The driver has two parts:

* [`drivers/common/esp`](../common/esp/) is the udi_scsi host adapter for the
  NCR 53C9x ("ESP") core. It knows the command set and the bus phases.
* `esp_pci.c` is the front end for the AMD Am53C974: register spacing, clock,
  PCI DMA engine and the chip's own configuration bits. `esp.h` and
  `esp_pio.h` say what a front end supplies, for boards with the same core
  behind another DMA engine.

Hardware facts come from:

* the NCR 53C90 family hardware manual, a text copy named `NCR53C9X.txt`
* the register definitions in NetBSD's `ncr53c9xreg.h` and `pcscpreg.h`, and
  the order of the DMA commands and the odd last byte in its `pcscp.c` (BSD
  licence)
* the register definitions in Linux's `am53c974.c` and `esp_scsi.h`, and what
  `am53c974.c` says about the chip's flaws (GPL, read for facts only)
* the behaviour of QEMU 8.2.2's `esp.c` and `esp-pci.c` (read for facts only)

AMD's own data sheet was not available. SCSI-2 supplied the phases, messages
and command lengths, and the UDI 1.01 SCSI Driver Specification the interface.

## Tested

QEMU 8.2.2 on x86-64, RV64 and AArch64, `-device am53c974` and
`-device dc390`, both at once on one interrupt line, with `scsi-hd` and
`scsi-cd` drives. See [the group](../../host/minikernel/groups/esp/README.md).
Never tested on real hardware.

## Limits

* Asynchronous transfers only, no disconnection, no tagged queuing. One
  command at a time is on the bus and 32 can wait. A slow drive holds up the
  others.
* A target that starts a negotiation or sends any message other than COMMAND
  COMPLETE fails with a phase error and a bus reset.
* Commands are timed from when they get on the bus. A timeout, a write with
  too little data or an unbind during a command (after half a second) resets
  the bus, so other targets report a unit attention.
* Data passes through a 16 KiB buffer.
* Targets 0 to 6 and LUNs 0 to 7 are scanned once, at bind. No hot-plug. The
  adapter's own ID is 7. The settings EEPROM of the DC-390 is not read. A
  device with fewer than the 36 bytes of INQUIRY data that SCSI-2 requires is
  ignored.
* `udi_scsi_ctl_req` (aborts and resets by the client) is not supported.

## Not exercised

* QEMU accepts the DMA engine's BLAST command, which short input needs, but
  has nothing to do for it. That is not proof for a real chip.
* The odd last byte that a real chip can keep in its FIFO. The driver was
  tried with changes that imitate it. NetBSD and Linux disagree on whether the
  chip's counter includes that byte, and the driver accepts both.
* CDBs by DMA selection on a real chip. NetBSD's driver does the same. Linux
  loads the FIFO instead, because it sees spurious DMA completion interrupts.
  This driver only looks at the chip's own interrupt bit and never enables
  the engine's.
* Parity, gross and DMA errors, and resets by another initiator.
