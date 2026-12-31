# lance

[`udi_lance`](../../../drivers/udi_lance/PROVENANCE.md) on the Ethernet of two
SPARCstations: QEMU's `lance` behind `sparc32-ledma` and the IOMMU. The test is at
the other end of the wire.

    make check-qtest GROUP=lance

| Case | Board | What it checks |
|---|---|---|
| `ss5`, `ss20` | `SS-5`, `SS-20` | Frames of all sizes byte by byte both ways, bursts, interrupts, padding, a flood, unbind with frames waiting. The station address agrees with the machine's IDPROM |
| `filter` | `SS-5` | Groups, all groups, promiscuous mode, another station address, requests that make no sense, reset, disable and enable |
| `link` | `SS-5` | QEMU takes the link down. The driver notices by the frames that fail, tries by itself, and reports the link when it is back |
| `damage` | `SS-5` | Receive descriptors with wrong lengths, flags and errors, and a transmit underflow, written to guest RAM |
| `too-long` | `SS-5` | Frames of 1519 to 4000 bytes |
| `recovery` | `SS-5` | A shared interrupt line, a memory error of either chip, a transmitter that stops, one that does nothing (24 frames leave later, in order), an error that stays, an initialization that does not finish, a lost interrupt |
| `refused` | `SS-5` | No or a wrong address, no DMA2, another DMA controller, a LANCE that does not answer, no interrupt. The choice of the cable is kept |
| `split` | `SS-5` | DMA memory on both sides of a 16 MiB boundary of the bus, which the LANCE cannot reach |

The test maps the DMA memory through the IOMMU, at 0xff000000 on one board and
at 0xfd000000 on the other, and nothing else. At the end the IOMMU must have
seen no other address. This is in
[`boards/sun4m.h`](../../../host/qtest/boards/sun4m.h) and stands for the boot PROM and
the kernel.

`make check-qtest-faults GROUP=lance` changes a frame on the wire in each
direction, drops the interrupts, sets the wrong upper address bits, asks for
another group, leaves the link up, leaves a descriptor intact and passes a good
address where the driver should refuse a bad one. Each run must fail.

What the model does not do:

* Memory errors of the LANCE and the DMA2, and the initialization that does not
  finish, are injected register values. Underflow is a changed descriptor. A
  transmitter that stops is real: the test gives the LANCE half a frame.
* `lance` has the registers of a PCnet as well. The test uses CSR8 to see whether
  the driver has started the chip again. The driver uses CSR0 to CSR3 only.
* The DMA2 of the model does not buffer, so the order of register reads and
  memory that a real one needs is untested.
