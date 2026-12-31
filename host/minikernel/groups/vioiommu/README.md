# vioiommu

QEMU's `virtio-iommu-pci` through
[`udi_vioiommu`](../../../../drivers/udi_vioiommu/PROVENANCE.md), on x86-64 and
AArch64. QEMU 8.2.2 refuses the device on its RV64 board. The MMIO variant is in
[`vioiommu-mmio`](../vioiommu-mmio/README.md), which runs the same checks, and in
the [qtest group](../../../../tests/qtest/vioiommu/README.md).

Two `edu` cards are the endpoints. The test programs their DMA itself, with
addresses above 4 GiB, and compares the pages. `drive.py` compares them from
outside, and each mapping and fault with QEMU's trace.

`make check-vioiommu` boots four times. The first boot, on `q35` or `virt`, has
twelve checks:

* Page sizes, address and domain ranges, features and bypass are as expected.
* `PROBE` reports the MSI doorbell of the machine, also to a client without
  room for it, and refuses a missing endpoint.
* Four pages are mapped in another order. One transfer reads across two of
  them, another writes across the other two. Nothing lands next to it.
* A write to a read-only page, a read of a write-only one, an unmapped
  address and the physical address of a mapped page are all stopped. The
  driver reports each with reason, direction, endpoint and address, and with
  an event.
* The same address leads two endpoints in two domains to different pages.
  In one domain they share the pages.
* `UNMAP` takes away two pages and leaves a third. A mapping to a physical
  address above 4 GiB, where the guest has no RAM, reaches QEMU unchanged.
* The device refuses seven bad requests, the driver eighteen others. QEMU's
  trace shows that the latter never reach the device.
* Endpoints without a domain are free with bypass on and locked out with
  bypass off. A bypass domain frees one of them.
* A transfer of 4096 bytes faults more often than the device has buffers. The
  driver keeps the first 16 faults and counts the other 16 that it was told.
  A second transfer does the same, so the device got its buffers back.
* With INTx disabled, eight requests run, the ninth gets `UDI_STAT_BUSY` and
  the driver's timer completes the eight.
* Unbind returns three requests as terminated and resets the device. The
  endpoint can then use physical addresses again.

The `closed` boot starts with `boot-bypass=off`, on x86-64 with the `pc`
machine. An endpoint is locked out before it is attached and after the driver
is unbound. In between, one request maps 1 TiB onto itself.

The `narrow` boot shows that the comparison can fail. Its `edu` cards drop the
upper address bits, and the guest must report exactly the missing data.

The `dead` boot switches off bus mastering. The device cannot read its queue
any more. The driver gives up after five seconds, refuses the next requests and
unbinds.
