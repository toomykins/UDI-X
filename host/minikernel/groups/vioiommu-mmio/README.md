# vioiommu-mmio

QEMU's `virtio-iommu-device` in a virtio-MMIO slot of the RV64 and AArch64
boards, through [`udi_vioiommu`](../../../../drivers/udi_vioiommu/PROVENANCE.md).
QEMU 8.2.2 refuses the PCI variant on its RV64 board.

`make check-group-rv64 GROUP=vioiommu-mmio` runs the twelve checks of the
first boot of [`vioiommu`](../vioiommu/README.md) with the same code. Three
things differ:

* No range is reserved, as only the PCI device gets one from the board.
* Interrupts are masked at the interrupt controller, not with INTx disable.
* There are no variants: `closed`, `narrow` and `dead` run with PCI only.
