# udi_ahci provenance

Original code for this port (BSD 2-clause, "Copyright (c) 2026 the UDI-X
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
