# udi_ahci provenance

Original code for this port (BSD 3-clause, "Copyright (c) 2026 the UDI-X
port authors").  No code was copied from any other driver: not from
OpenBSD ahci(4) / atascsi(4), FreeBSD ahci(4), NetBSD ahcisata(4), or
Linux libahci / libata.  The split between the AHCI transport (this
directory) and the SCSI/ATA translation (`drivers/common/sat`, shared with
`drivers/udi_ata`) follows OpenBSD's ahci(4)/atascsi(4) design; the
NCQ-error fallback (COMRESET when the NCQ Command Error log cannot be
read) is the behaviour libata documents, re-derived here, not ported.
Everything else was written from these documents:

- Serial ATA AHCI 1.3.1: generic host control registers (CAP, GHC.AE /
  HR / IE, IS, PI, VS, CAP2, BOHC), port registers (PxCLB/FB, PxIS/IE,
  PxCMD ST/FRE/CR/FR/CLO/SUD/POD/ATAPI, PxTFD, PxSIG, PxSSTS/SCTL/SERR,
  PxSACT, PxCI), the command list / command header, command table (CFIS,
  ACMD, PRDT) and received-FIS layouts, section 10 (initialisation, port
  start/stop rules, COMRESET timing, BIOS/OS hand-off 10.6), section 6
  (error recovery: TFES, HBFS/HBDS/IFS, CLO, NCQ errors).
- SATA 2.6 / 3.x: H2D / D2H / Set Device Bits FIS layouts, device
  signatures (ATA, ATAPI, port multiplier 96690101h, SEMB C33C0101h),
  SStatus / SError bits.
- ATA8-ACS: READ/WRITE FPDMA QUEUED, READ LOG EXT, the NCQ Command Error
  log (page 10h), IDENTIFY DEVICE words 75/76 (queue depth, SATA
  capabilities), FLUSH CACHE (EXT).

The host-side test model was written by
a separate agent from the documents above without access to this driver
or to `drivers/udi_ata` / `drivers/common`; this driver's author wrote
only its interface header and did not read the model
before the first run against it.

## Controllers on the platform bus

`udiprops.txt` also matches three `compatible` names: `generic-ahci`,
`calxeda,hb-ahci` and `allwinner,sun4i-a10-ahci`. Clocks, resets, regulators and
PHYs outside the controller must be on already. The driver does not ask for them.

A controller here gets DMA memory anywhere if CAP.S64A is set. A PCI controller
still gets memory below 4 GiB, as some claim S64A wrongly.

References:

- Synopsys-based SATA: TI SPRUGJ8C, section 4.33, for PxDMACR.
- The Allwinner manuals leave out the PHY registers of the A10's controller. Linux
  6.17 `drivers/ata/ahci_sunxi.c` (GPL) was read for their offsets, values and
  order, for PxDMACR's value, and for the limit to 32-bit addresses. No code was
  copied: the driver has a table and its own steps with timers.
- Linux `ahci_platform.c`, `sata_highbank.c`, `ahci_ceva.c` and the device trees
  for the names, and QEMU's `hw/ide/ahci*.c` for what the models do.

Tested on QEMU 8.2.2 by [`tests/qtest/ahci-platform`](../../tests/qtest/ahci-platform/README.md)
on `cubieboard`, `highbank`, `midway`, `sbsa-ref` and `xlnx-zcu102`.

Not tested or not supported:

- Real hardware. The models have no PHY or bus settings that matter.
- The A10's limit to 32-bit addresses: its board has no RAM above them.
- `calxeda,hb-ahci`: the combined PHY stays as firmware left it. Linux overrides
  its receiver during a link reset and repeats the reset. This driver does not.
- `allwinner,sun8i-r40-ahci` is not matched. The R40 has the same registers, but
  `bpim2u` in QEMU 8.2.2 has no model of them.
- `ceva,ahci-1v84` (ZynqMP) is not matched. It needs PHY and bus settings from
  the device tree. QEMU's model has none of them, so the test describes it as
  `generic-ahci`.
- Only the first `compatible` name is looked at, and ACPI's class match (`_CLS`)
  is not there. The platform bus of an ACPI system has to say `generic-ahci`.
