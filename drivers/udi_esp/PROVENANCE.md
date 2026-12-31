# udi_esp provenance

Original UDI-X code under BSD-3-Clause. No code was copied.

[`drivers/common/esp`](../common/esp/) is the udi_scsi host adapter for the
NCR 53C9x ("ESP") core. It knows the command set and the bus phases. One front
end belongs to it. It knows the register spacing, the clock and what moves the
data. `esp.h` and `esp_pio.h` say what a front end supplies.

| Manifest | Front end | Hardware |
|---|---|---|
| `udiprops.txt` | `esp_pci.c` | AMD Am53C974 with its PCI DMA engine |
| `sbus.txt` | `esp_sbus.c` | Sun sun4m, behind the DMA2 engine (LSI 64854) |
| `jazz.txt` | `esp_jazz.c` | MIPS Jazz, little-endian, on a DMA channel of the R4030 |
| `mac.txt` | `esp_mac.c` | Macintosh Quadra 800, where the CPU moves the data |

The last three bind to a node of the platform bus. No standard names these
nodes for UDI. The `compatible` strings `SUNW,esp`, `jazz_esp` and `mac_esp`
are those that Linux uses, and register set 1 is the DMA engine. This is a
convention of this driver and open to review.

Hardware facts come from:

* the NCR 53C90 family hardware manual, a text copy named `NCR53C9X.txt`
* the register definitions in NetBSD's `ncr53c9xreg.h` and `pcscpreg.h`, and
  the order of the DMA commands and the odd last byte in its `pcscp.c` (BSD
  licence)
* the register definitions in Linux's `am53c974.c` and `esp_scsi.h`, and what
  `am53c974.c` says about the chip's flaws (GPL, read for facts only)
* for the other DMA engines, NetBSD's `lsi64854reg.h`, `lsi64854.c` and its
  `esp.c` for the Macintosh (BSD licence), and Linux's `sun_esp.c`, `dma.h`,
  `mac_esp.c`, `jazz_esp.c` and `jazzdma.h` (GPL, read for facts only)
* the behaviour of QEMU 8.2.2's `esp.c`, `esp-pci.c`, `sparc32_dma.c`,
  `sun4m_iommu.c`, `rc4030.c` and `q800.c` (read for facts only)

AMD's own data sheet was not available. SCSI-2 supplied the phases, messages
and command lengths, and the UDI 1.01 SCSI Driver Specification the interface.

## Tested

QEMU 8.2.2 on x86-64, RV64 and AArch64, `-device am53c974` and
`-device dc390`, both at once on one interrupt line, with `scsi-hd` and
`scsi-cd` drives. See [the group](../../host/minikernel/groups/esp/README.md).

QEMU 8.2.2 with qtest, `sysbus-esp` on `SS-5`, `SS-20`, `LX`, `SS-600MP`,
`magnum`, `pica61` and `q800`. See [the test](../../tests/qtest/esp/README.md).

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
* Data passes through a buffer of 16 KiB, on the Macintosh 2 KiB.
* Targets 0 to 6 and LUNs 0 to 7 are scanned once, at bind. No hot-plug. The
  adapter's own ID is 7. The settings EEPROM of the DC-390 is not read. A
  device with fewer than the 36 bytes of INQUIRY data that SCSI-2 requires is
  ignored.
* `udi_scsi_ctl_req` (aborts and resets by the client) is not supported.

* `sbus.txt` accepts only the DMA2 engine. Earlier ones and the one of the
  FAS366 need other steps. The clock is taken to be 40 MHz. With a slower one
  the chip only waits longer.
* An error of Sun's DMA engine raises an interrupt that the chip knows nothing
  of. The driver cannot claim it, as the interrupt handler has only the chip's
  registers. It ends with the command's timeout. On a real machine the line
  stays active until then, and a kernel may have to mask it.
* `jazz.txt` is for a machine in little-endian mode.
* `mac.txt` polls. It stops after 40 microseconds without progress and looks
  again after 1 to 16 ms. QEMU 8.2 does not end a transfer while a last single
  byte waits in the chip's FIFO, and the driver may not fetch it, as that is a
  bus error on the real machine. So a reply of odd length hangs there if the
  client offered more room. It ends with the command's timeout. The model also
  pads replies to requests of up to 16 bytes: 8 bytes of INQUIRY data come back
  as 16.
* The NeXTcube has this chip as well. QEMU 8.2.2 aborts when it is told to
  fetch anything from memory (`nextscsi_read`), so there is no front end.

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
* NetBSD and Linux keep transfers of Sun's engine within 16 MiB, so its address
  counter is taken to have 24 bits. The model's has 32. The test imitates the
  difference and read-ahead with injected values.
* On the PCI chip, parity and DMA errors. The qtest test injects them on the
  other boards. Gross errors and resets by another initiator on none.
* What makes real DMA engines different from QEMU's: FIFOs that have to drain,
  addresses read ahead, bus errors.
