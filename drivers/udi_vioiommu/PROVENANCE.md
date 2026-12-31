# udi_vioiommu

A driver for the virtio IOMMU, over virtio-PCI (1af4:1057, QEMU's
`virtio-iommu-pci`) and virtio-MMIO (device type 23, `virtio-iommu-device`).
The device translates the DMA addresses of other devices.

## Sources

The code is original. The device type, configuration, requests, properties
and fault reports come from VIRTIO 1.2, section 5.13. QEMU 9.2's
`hw/virtio/virtio-iommu.c` and `virtio-iommu-pci.c` were read for facts, such
as which errors the device returns and when it reports a fault. No code was
copied. Transport and virtqueues are the project's
[`drivers/virtio`](../virtio/virtio.h).

## Interface

[`viommu_gio.h`](viommu_gio.h) defines a `udi_gio` provider with the `gio_type`
`iommu`, version 0.9. Its operations attach and detach endpoints, map and
unmap ranges, ask for the reserved ranges of an endpoint, set the bypass of
unattached endpoints and read faults. An event says that there are new ones.

Open questions, left for review:

* UDI hides address translation in the environment, behind the DMA
  constraints of a parent. So the real client of an IOMMU is the host's bus
  bridge mapper, which would map what `udi_dma_buf_map` and
  `udi_dma_mem_alloc` hand out. **No host in this tree does that.** The only
  client is the test.
* UDI 1.01 defines no status codes for custom `udi_gio` operations. The
  device's own codes are returned as `UDI_STAT_META_SPECIFIC` plus the code.

## Behaviour

* Up to eight requests and one `PROBE` run at once. Further ones get
  `UDI_STAT_BUSY`.
* Misaligned ranges, ranges and domains outside the device's limits, a
  physical range that wraps around and unknown flags do not reach the device.
  QEMU accepts misaligned mappings.
* The driver keeps the first 16 faults and counts the later ones. The device
  has 32 buffers for faults, and drops what does not fit.
* While requests run, a timer looks at the queue every second. After five
  seconds without an answer all requests fail, and new ones are refused until
  the driver is bound again. Faults alone do not start the timer. Without
  interrupts a client finds them when it asks.
* Unbind resets the device, which forgets all domains. What an endpoint can
  reach then depends on the bypass setting, which stays. A client that leaves
  while the driver stays bound leaves its domains behind.
* The driver accepts `VIRTIO_IOMMU_F_BYPASS` and `_BYPASS_CONFIG` and does not
  change the setting by itself. Binding it does not cut off other devices.

## Tests

QEMU 8.2.2:

* [`make check-vioiommu`](../../host/minikernel/groups/vioiommu/README.md), and
  with `-arm64`: the PCI device on `q35`, `pc` and the AArch64 `virt`.
* [`make check-vioiommu-mmio-rv64`](../../host/minikernel/groups/vioiommu-mmio/README.md)
  and `-arm64`: the MMIO device in guests on the RV64 and AArch64 `virt` boards.
* `make check-qtest GROUP=vioiommu` (`tests/qtest/vioiommu`, full source only): the
  MMIO device on the 32-bit Arm and the RISC-V `virt` boards, with odd
  configurations, a device that asks for a reset and one that disappears.

## Limits

* QEMU 8.2.2 does not accept `virtio-iommu-pci` on the RISC-V `virt` board
  ("Check your machine implements a hotplug handler"). RV64 is covered by the
  MMIO device.
* `virtio-iommu-device` needs `primary-bus=pcie.0` and
  `-global virtio-mmio.force-legacy=off`. The driver refuses the legacy
  registers, as the specification has no legacy interface for this device.
* Once QEMU's device has asked for a reset, it holds its interrupt line with
  an interrupt status of 0. The driver cannot claim that, so others on the
  line suffer until the driver is unbound.
* Untested: `VIRTIO_IOMMU_F_BYPASS`, more than one reserved range, a list of
  properties with errors, fault reports with reserved bits, the refusal of a
  configuration without page sizes or with a range that ends before it
  starts, too little device configuration, mappings of MMIO
  (`VIOMMU_MAP_MMIO`), physical devices behind the IOMMU, and big-endian CPUs.
