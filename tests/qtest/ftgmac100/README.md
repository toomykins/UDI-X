# ftgmac100

[`udi_ftgmac100`](../../../drivers/udi_ftgmac100/PROVENANCE.md) on the Ethernet
MACs of three Aspeed boards. The test is at the other end of each wire.

    make check-qtest GROUP=ftgmac100

| Case | Board | Device |
|---|---|---|
| `ast2400` | `palmetto-bmc` | `ftgmac100`, PHY behind the MAC |
| `ast2500` | `ast2500-evb` | the same |
| `ast2600-eth1` to `-eth4`, `four` | `ast2600-evb` | `ftgmac100` with `aspeed-mmi`, each of the four pairs, and all at once |

* These cases compare frames of all sizes byte by byte in both directions, count
  the interrupts, flood the receiver and unbind with frames waiting. The MAC
  must be off afterwards and have its address back.
* `filter`: groups, all groups, promiscuous mode, another station address,
  requests that make no sense, reset, disable and enable.
* `link`, `link-mdio`: QEMU takes the link down and up. A frame waits
  meanwhile. Injected PHY registers then show 10 and 100 Mbit/s.
* `damage`: receive descriptors with wrong lengths, flags and errors, and a
  mark for a runt that is none. `too-long`: frames of 1515 bytes and more.
* `recovery`: a shared interrupt line, a receive overrun, DMA errors, a
  transmitter that stands still, a reset that takes too long.
* `refused`, `refused-mdio`: no station address, no PHY, an MDIO bus that hangs, a
  MAC that does not reset, an AST2600 without its MDIO controller. The driver
  binds again afterwards, also with a slow MDIO controller and with FIFO sizes
  that the model does not report.

`make check-qtest-faults GROUP=ftgmac100` changes a frame on the wire in each
direction, drops the interrupts, asks for another group, leaves a descriptor
intact and leaves the link up. Each run must fail.

The client is `netctl`, the network client with the control requests in
[`qt_nic.h`](../../../host/qtest/mapper/qt_nic.h).

What the model does not do:

* It has no register TM, which the driver must write on an AST2600, and reports
  the write. In a flood it reports each frame that it loses. The test
  checks that it reports nothing else.
* Speed and duplex have no effect, and the PHY only ever offers 1000 Mbit/s. DMA
  errors and overruns are injected as interrupt causes. Real ones do not
  occur.
* DMA is always coherent.
