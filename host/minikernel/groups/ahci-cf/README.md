# ahci-cf

QEMU's CompactFlash card (`ide-cf`), a disk and a CD drive on an ICH9 AHCI
controller, through [`udi_ahci`](../../../../drivers/udi_ahci/PROVENANCE.md),
on x86-64, RV64 and AArch64. This covers the card on machines without PCI IDE.

The checks and images are those of [`ata-pci`](../ata-pci/README.md), except
for the unbind and what follows. The card has a port of its own here, so both
reads complete. Then QEMU's `edu` device, which has no driver in this boot,
raises the interrupt line it shares with the controller. That interrupt must
not reach the kernel. The driver differs from the ordinary
build only in its timeout of 2 s. It allows writes to QEMU's disks by itself.
