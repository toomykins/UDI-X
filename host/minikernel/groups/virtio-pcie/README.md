# virtio-pcie

The devices, test code and checks of
[`virtio-transitional`](../virtio-transitional/README.md) behind the bridges
of a q35 machine, on x86-64:

* The plain boot puts each `virtio-*-pci-non-transitional` device into the
  slot of its own PCIe root port. They then have a PCI Express capability,
  which the guest checks.
* `conventional` puts the `virtio-*-pci-transitional` devices next to each
  other behind a PCIe-to-PCI bridge. QEMU makes these types conventional PCI
  devices only.

The RV64 and AArch64 kernels do not scan behind bridges. There the
non-transitional devices are tested on the root bus only.
