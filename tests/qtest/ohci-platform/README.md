# ohci-platform

[`udi_ohci`](../../../drivers/udi_ohci/PROVENANCE.md) with QEMU's `sysbus-ohci` on
`orangepi-pc`, `spitz` (PXA270) and `r2d`. Above it are the drivers for the bus, a disk
and a keyboard.

    make check-qtest GROUP=ohci-platform

* Reads of 1 to 128 blocks equal the image, writes are found in it and the block
  before them is untouched. A medium error is reported and the next read works.
* One block takes less time than two of the driver's 10 ms polls, by interrupt.
* Keys pressed in QEMU arrive with the right usage.
* Unplugging the disk ends a read. The disk works after it is plugged in again.
* An unrecoverable error of the controller ends a read. The controller works after it
  is bound again. One that reads as all ones is refused.
* Unbind during a read leaves the controller stopped and nothing allocated.

`make check-qtest-faults GROUP=ohci-platform` withholds the interrupts, changes one bit
on the disk, changes one of what was written, and presses another key. Each run must
fail.

The SM501 of `r2d` has 8 MiB of its own, and its OHCI reaches only that. The host uses
it for all DMA. `versatilepb` has a PCI OHCI, which is not this device.
The OHCIs beside an EHCI are in [`ehci-platform`](../ehci-platform/README.md).
