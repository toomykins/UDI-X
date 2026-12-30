# drivers/udi_nvme: provenance

Written for this project from public specifications only; no code was
ported from any other NVMe driver (OpenBSD, FreeBSD, Linux or other).

| File | Source |
|---|---|
| `nvme_hw.h` | NVM Express Base Specification 1.4 / 2.0, NVM Command Set Specification 1.0, NVMe over PCIe Transport Specification 1.0 |
| `nvme.c` | the same; the register-script engine (PIO transaction list and its runner) is this tree's `drivers/udi_ehci` / `drivers/udi_atl1e` engine |
| `nvme_scsi.c` | NVM Express SCSI Translation Reference 1.5; SPC-4 / SBC-3 for the SCSI data formats |
| `nvme.h`, `udiprops.txt` | ours |

Licence: BSD 2-clause, "Copyright (c) 2026 the UDI-X port authors."

The host-side test model was written by a
separate agent from the NVMe specifications only, without access to this
driver.
