# sun4m

[`udi_sun4m`](../../../drivers/udi_sun4m/PROVENANCE.md) on the system devices of nine
machines.

    make check-qtest GROUP=sun4m

* `iommu-ss5` and `iommu-ss20`: the test drives the ESP and `sparc32-espdma` with a disk
  behind them, through pages that the driver has mapped far apart. Data must
  arrive in these pages and in the disk image, and nowhere else. A write to a read-only
  page and accesses to unmapped ones are stopped and reported with their address.
  17 bad requests change nothing, and each change flushes the TLB. After an unbind the PROM's table is back.
* `lance`: the same with a LANCE and `sparc32-ledma`. A frame goes out and one comes in on a
  socket, with the rings and buffers behind the IOMMU.
* `counters-ss5` and `counters-ss20`, with one and four CPUs: periods are compared with
  QEMU's clock. Time read from a counter never goes back. An expiry counts once, whether
  READ or the interrupt sees it first. STOP, START, a single run and bad requests follow.
* `power-ss5` and `power-ss20`: OFF and RESET give QEMU's events, and nothing else does. On the
  SPARCstation 5 QEMU's power button raises the power failure event.
* `auxio-ss5` and `auxio-ss600mp`: each line changes alone. The LEDs of the 600MP light up
  one by one.
* `apc-ss5` and `apc-voyager`: QEMU's trace shows one write for each request, and the line that
  stops the CPU goes up.
* `ecc-ss10`, `ecc-ss20` and `ecc-ss600mp`: enable bits, counts, the registers of the last error,
  and 101 errors in a row.
* `refused`: missing registers and interrupts, wrong names, and chips that do not answer.
* `ss10`, `ss600mp`, `voyager`, `lx`, `ss4`, `sparcclassic` and `sparcbook`: four devices at once, each used
  a little, with a page read from the disk and the longest period of the counters.

`make check-qtest-faults GROUP=sun4m` moves mappings, withholds interrupts, and changes a
period, an operation, a pin and an error, among others. Each run must fail.

What the test makes up:

* The driver under test does not drive the DMA controllers. The test does, as firmware would.
* QEMU's memory controller never finds an error. The test supplies the status, the addresses
  and the interrupt. The enable bits are the model's.
* The density of a floppy disk is an injected read.

In QEMU the IOMMU and the power failure drive one interrupt line without an OR gate, and
a read of the IOMMU's status takes it down. So `power-ss5` lists power control first.
