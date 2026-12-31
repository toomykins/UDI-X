# UDI-X license and attribution guide

UDI-X uses [BSD-3-Clause](LICENSE) for its own code. Such files have the tag
`SPDX-License-Identifier: BSD-3-Clause` or a BSD 3-clause notice of the UDI-X
port authors. Where the file also has other notices, or where its header or
`PROVENANCE.md` names code that it ports, that one covers only the part that the
port authors wrote. Imported material keeps its own terms: see this guide and
the notices in each file. This policy does not assign a license to unmarked
legacy files.

`boot.c`, `filter.h`, `queues.h` and `station.h` in `drivers/udi_rt3070usb` have
parts that follow OpenBSD's `if_run.c`. They carry its ISC notice. The rest of
them is BSD-3-Clause.

Other copyright holders may have their own notices, even when the license
names match.

## Both source archives

* The [UDI 1.01 reference notice](udiref-2001-09-30/tools/copyrights/msgs/udi_reference)
  includes the original redistribution conditions, the restriction on
  endorsement, and the statement about conformance. The reference utilities
  `udi_memchr.c`, `udi_memmove.c` and `udi_strrchr.c` retain Kevin Van Maren’s
  credit and the empty reference tags present in the 2001 distribution.
  The [EHCI driver](drivers/udi_ehci/ehci.c) refers to these terms too.
* The [OHCI](drivers/udi_ohci/PROVENANCE.md) and
  [UHCI](drivers/udi_uhci/PROVENANCE.md) drivers have the notice of The NetBSD
  Foundation.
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

* The Acess2 NE2000 driver retains John Hodge’s terms in
  `third_party/acess2/COPYING`. The adjacent `PROVENANCE.md` records local
  changes.

## Additional material in the full collection

* `third_party/sddf/` has three headers of the seL4 Device Driver Framework, unchanged,
  under BSD-2-Clause. The notices of UNSW and of Data61, CSIRO are in the files, and the
  text is in `third_party/sddf/LICENSES/BSD-2-Clause.txt`. See its
  [provenance](third_party/sddf/PROVENANCE.md).
* The test model in `tests/models/ne2k.c` has separate QEMU credits.
* The UHCI and EHCI models and self-tests in `tests/models/usb/` and the NIC
  models `ne2k.c`, `rtl8168.c` and `tulip.c` in `tests/models/` refer to
  the UDI reference terms. The other model sources are under BSD-3-Clause.
  Preserve the individual notices with each file.
* Driver directories include source notices and, where available,
  `PROVENANCE.md` files. For example, `drivers/udi_dwc2/` records the BSD
  option selected for the dual-licensed Synopsys material, from which the
  channel logic of `dwc2.c` is ported too.
* `drivers/udi_rt2800/` and `drivers/udi_uvc/` contain OpenBSD code under ISC
  terms. In `rt2800.c` and `uvc.c` these terms cover the port authors' part too.
* The mode-set code of `drivers/udi_gma950/` is translated from Linux's i915
  driver, which is under the MIT license. Its notice is in `PROVENANCE.md` there.

Keep the notices for every component you redistribute. Consult the terms
in the source files and accompanying license texts when preparing binary
documentation.
