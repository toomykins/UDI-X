# udi_ata provenance

Original code for this port (BSD 2-clause, "Copyright (c) 2026 the UDI-X
port authors").  No code was copied from any other driver: not from
OpenBSD/NetBSD wdc(4), pciide(4) or atascsi(4), FreeBSD ata(4), or Linux
libata.  The split between a channel engine (wdc/pciide) and a SCSI
translation layer (atascsi) follows OpenBSD's design; everything else was
written from these documents:

- T13 ATA/ATAPI-7 (1532D): register block, Status/Error bits, the PIO
  data-in, PIO data-out, non-data, DMA and PACKET protocols, device
  selection, software reset (SRST timing, signatures, BSY up to 31 s),
  IDENTIFY DEVICE / IDENTIFY PACKET DEVICE words (0, 10-19, 23-26, 27-46,
  49, 53, 60-61, 63, 83, 85-88, 100-103, 106, 117-118), LBA28/LBA48
  register use (the two-deep "previous content" registers), SET FEATURES
  03h (transfer mode).
- SFF-8038i, Bus Master Programming Interface for IDE ATA Controllers:
  BMIC/BMIS/BMIDTP, the PRD table format (64 KiB boundary, EOT), the
  active/interrupt/error end states.
- Intel I/O Controller Hub 7 (ICH7) datasheet, D31:F2 in IDE mode:
  programming interface (legacy 8Ah / native 8Fh), BAR4 bus master
  registers, PCI command Interrupt Disable / status Interrupt Status.
- T10 SAT (SCSI/ATA Translation): INQUIRY and READ CAPACITY from IDENTIFY,
  READ/WRITE/VERIFY/SYNCHRONIZE CACHE mappings, the ATA error to sense
  mapping (adapted: see error_sense in ata.c).  SPC-3/SBC-2 for the CDB
  layouts, fixed-format sense, MODE SENSE caching/control pages.

The read-only command allowlist (`cdb_allowed`) extends the one from
`udi_umass` with VERIFY and the MMC read commands for ATAPI devices.

The host-side test model was written by a
separate agent from the specifications above without access to this
driver; this driver's author did not read the model before the first
test run (only its interface header, which this author wrote).

The SCSI translation, read-only gate, ATAPI autosense and IDENTIFY
parsing were moved (unchanged in behaviour) to `drivers/common/sat/sat.c`,
shared with drivers/udi_ahci; ata.c keeps the channel engine and is the
transport for that layer (see sat.h).

## Tests in QEMU 8.2.2, x86-64

| Device | Test |
|---|---|
| PIIX3 IDE of the `pc` machine (8086:7010), `ide-hd`, `ide-cd` | `make check-ata`, read-only build |
| The same with `ide-cf` | `ata-pci.piix3`, writable build |
| `-M q35 -device piix4-ide` (8086:7111), `ide-cf`, `ide-hd`, `ide-cd` | `ata-pci`, writable build |

See [the group](../../host/minikernel/groups/ata-pci/README.md). A
CompactFlash card identifies itself with 848Ah in word 0 of IDENTIFY DEVICE
(ATA-7). `sat.c` rejects other devices with bit 15 set as no ATA disk.
QEMU's `hw/ide` was read to learn what its models do.

Not tested here:

- The ICH7 IDs and native PCI mode with its interrupt masking. QEMU's PIIX
  functions are always in compatibility mode.
- The change to PIO after bus master errors, and ATAPI DMA, which the driver
  does not use.
- PIO data transfers of disks are in no regular test. A build with
  `-DATA_NO_DMA`, which also polls, was run once by hand on PIIX3. Contents,
  writes and injected errors were right.
- CMD646 (1095:0646), VIA (1106:0571) and SiI3112 (1095:3112) are not
  supported. QEMU 8.2.2 has them only for Alpha, SPARC64, HP-PA, PowerPC and
  MIPS machines, where the minikernel does not run.
