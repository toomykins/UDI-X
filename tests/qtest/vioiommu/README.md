# vioiommu

[`udi_vioiommu`](../../../drivers/udi_vioiommu/PROVENANCE.md) with
`virtio-iommu-device` in a virtio-MMIO slot of the Arm and RISC-V boards `virt`.
An `edu` card on the PCI bus is the endpoint, programmed by the test.

    make check-qtest GROUP=vioiommu

* The card reads one page and writes another through two mappings above 4 GiB.
  The neighbouring pages stay as they are. Each request has an interrupt.
* A write to the read-only page is stopped, and reported with an event.
* An impossible value in the configuration makes QEMU's device ask for a
  reset. The driver then refuses requests, and unbind resets the device.
* With changed values in the configuration the driver does without `PROBE`,
  uses pages of 4 GiB, and keeps to the lowest address and the highest domain.
* An interrupt status of all ones is taken for the removal of the device.
* The driver refuses the legacy registers and leaves nothing behind.

`make check-qtest-faults GROUP=vioiommu` withholds the interrupts and maps
another page. Each run must fail.

The minikernel groups [`vioiommu`](../../../host/minikernel/groups/vioiommu/README.md)
and [`vioiommu-mmio`](../../../host/minikernel/groups/vioiommu-mmio/README.md) have
many more cases, for the PCI device and for this one.
