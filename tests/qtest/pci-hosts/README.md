# pci-hosts

A test of the [qtest host](../../../host/qtest/README.md) itself: one PCI card, QEMU's
e1000 with [`udi_em`](../../../drivers/udi_em/PROVENANCE.md), behind four kinds of host
bridge.

| Case | Machine | Configuration space | Byte order |
|---|---|---|---|
| `arm_virt` | Arm `virt` | ECAM | little-endian |
| `sun4u` | UltraSPARC, behind a PCI bridge and an IOMMU | linear window | big-endian |
| `g3beige` | PowerPC | address and data register | big-endian |
| `pc` | x86-64 | x86 ports | little-endian |

    make check-qtest GROUP=pci-hosts

* Accesses of 1, 2, 4 and 8 bytes in both orders leave the right bytes in the shared
  RAM and read back.
* The common NIC checks pass: address, all frame sizes, address filter, bursts,
  a flood, and unbind with frames waiting.

`make check-qtest-faults GROUP=pci-hosts` changes a bit on the wire in each direction,
and withholds the interrupts. Each run must fail.
