# UDI-X license and attribution guide

The [project license](LICENSE) applies to new original UDI-X code and to
files marked `SPDX-License-Identifier: BSD-3-Clause`. Other files keep
their stated terms. The [two-clause notice](LICENSES/BSD-2-Clause.txt)
reproduces the UDI-X port authors’ notice from the shared SCSI/ATA translation
code. Other copyright holders may have their own notices, even when the
license names match.

## Both source archives

* The [UDI 1.01 reference notice](udiref-2001-09-30/tools/copyrights/msgs/udi_reference)
  includes the original redistribution conditions, the restriction on
  endorsement, and the statement about conformance. The reference utilities
  `udi_memchr.c`, `udi_memmove.c` and `udi_strrchr.c` retain Kevin Van Maren’s
  credit and the empty reference tags present in the 2001 distribution.
* The [Intel Ethernet driver](drivers/udi_em/PROVENANCE.md) documents the
  FreeBSD e1000 material and the original driver code separately. See the
  Intel notice in [em.c](drivers/udi_em/em.c).
* The [virtio SCSI](drivers/udi_vioscsi/PROVENANCE.md),
  [GPU](drivers/udi_viogpu/PROVENANCE.md) and
  [console](drivers/udi_vioserial/PROVENANCE.md) notes describe the
  specifications and shared transport used by these drivers.
* The [AHCI notes](drivers/udi_ahci/PROVENANCE.md) explain the origins of the
  transport and shared translation code.
* The [USB Ethernet core](drivers/usbnet/PROVENANCE.md) and
  [CDC Ethernet driver](drivers/udi_cdce/PROVENANCE.md) have separate notices.
* The [SDHCI controller](drivers/udi_sdhci/PROVENANCE.md) and
  [card driver](drivers/udi_sdmmc/PROVENANCE.md) list their specification
  references and the origins of the register definitions.

## Additional material in the full collection

* The Acess2 NE2000 driver retains John Hodge’s terms in
  `third_party/acess2/COPYING`. The adjacent `PROVENANCE.md` records local
  changes. The test model in `tests/models/ne2k.c` has separate QEMU credits.
* The UHCI and EHCI models and self-tests in `tests/models/usb/` refer to
  the UDI reference terms. The other model sources carry their own
  two-clause notices. Preserve the individual notices with each file.
* Driver directories include source notices and, where available,
  `PROVENANCE.md` files. For example, `drivers/udi_rt2800/` documents
  OpenBSD code under ISC terms, and `drivers/udi_dwc2/` records the BSD
  option selected for the dual-licensed Synopsys material.

Keep the notices for every component you redistribute. Consult the terms
in the source files and accompanying license texts when preparing binary
documentation.
