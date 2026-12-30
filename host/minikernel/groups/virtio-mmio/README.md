# virtio-mmio

Virtio devices in the `virtio,mmio` slots of the RV64 and AArch64 `virt`
boards, on the platform bus: three disks through
[`udi_vioblk`](../../../../drivers/udi_vioblk/PROVENANCE.md), a network card
through [`udi_vionet`](../../../../drivers/udi_vionet/PROVENANCE.md) and an
entropy source through
[`udi_viorng`](../../../../drivers/udi_viorng/PROVENANCE.md).

`make check-virtio-mmio-rv64` and `-arm64` boot twice. The first boot has
the legacy register layout, QEMU's default, the `modern` boot has version 2.
Both have seven checks:

* Each driver binds to its own devices. Empty slots are not on the bus.
* All sectors of a writable and a read-only disk hold their pattern.
  Interrupts arrived.
* 64 KiB are written and flushed. The launcher compares the whole image.
* The driver refuses a write to the read-only disk, which still reads
  correctly. Its image is unchanged.
* 60 Ethernet frames of 60 to 1476 bytes go out and as many come back.
  `drive.py` is the other end of the wire and compares each one. There is an
  interrupt for each frame.
* Two requests for entropy give different bytes, with interrupts.
* All drivers are unbound while a throttled disk still reads. The read ends
  first, with the right data, as `udi_vioblk` promises. Afterwards the
  status register of every device is 0.

On AArch64 the slots have edge-triggered interrupts, on RV64 level-triggered
ones.

With the interrupt number changed by one the devices do not start, and the
test fails. It also fails with one byte changed in the read-only image or in
the answers of `drive.py`.
