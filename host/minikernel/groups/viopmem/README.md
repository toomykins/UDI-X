# viopmem

QEMU's `virtio-pmem-pci` through
[`udi_viopmem`](../../../../drivers/udi_viopmem/PROVENANCE.md). x86-64 only:
the other QEMU targets do not have the device.

The driver reports where the memory is and flushes it. It does not touch the
memory. The test does that, as a file system with direct access would.

`make check-viopmem` boots three times. The first boot, on `q35`, has two
devices and eight checks:

* The driver reports both ranges. `drive.py` compares them with
  `query-memory-devices`.
* The first range holds the 2 MiB that the host put into the file.
* The guest stores four pieces, flushes and gets an interrupt. `drive.py`
  compares the whole file, and QEMU's trace shows one successful `fsync`.
  `run.sh` compares the file again after QEMU has ended.
* The second device has anonymous memory. QEMU's `fsync` fails, as its trace
  shows, and the driver reports `UDI_STAT_HW_PROBLEM`.
* `READ`, `WRITE`, unknown operations and wrong lengths are refused.
* With INTx disabled, eight flushes are sent and the ninth gets
  `UDI_STAT_BUSY`. The driver's timer completes the first, and then the other
  seven, which share a request. QEMU's trace has two `fsync`s for them. With
  INTx enabled again the interrupt that was held back arrives.
* Unbind with three flushes sent, one of them in the device, returns them as
  terminated, waits for the device and frees the memory.
* The second device still answers afterwards. Then it is unbound too.

The file alone does not prove a flush, because stores to a shared mapping
show up in it at once. The trace does.

The `private` boot shows that the comparison can fail. Its memory is a
private copy of the file, so the stores never reach the file, and the guest
must report exactly that failure.

The `dead` boot has two devices that fail. The test notifies the second one
without a request. QEMU then wants a reset and raises a configuration
interrupt, and the driver refuses the next flush. The test switches off bus
mastering of the first device, which then cannot read its queue. The driver
gives up after 30 seconds and refuses the next flush. Both unbind.
