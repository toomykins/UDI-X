# sungem

[`udi_gem`](../../../drivers/udi_gem/PROVENANCE.md) on QEMU's `sungem`, a PCI
card, in the machine it belongs to: the Power Macintosh `mac99`. The test is at
the other end of the wire.

    make check-qtest GROUP=sungem

| Case | What |
|---|---|
| `ppc`, `ppc64` | Frames of all sizes compared byte by byte in both directions, interrupts counted, a flood, unbind with frames waiting. The chip must be off afterwards and have its address back. `ppc64` has another PCI bridge |
| `dry` | The receive ring runs out of descriptors five times, and no frame is lost |
| `two` | Two cards on one interrupt line. Each refuses the interrupts of the other |
| `filter` | Groups, all groups, promiscuous mode, another station address, requests that make no sense, reset, disable and enable |
| `link` | QEMU takes the link down and up while a frame waits. Injected PHY registers show 10 Mbit/s, an unfinished negotiation, and 1000 Mbit/s full and half duplex. Unbind in the middle of a reset |
| `damage` | Receive descriptors with wrong lengths, owner and checksum mark |
| `too-long` | Frames of 1519 bytes and more |
| `recovery` | A PCI error, garbled tags, an overflow, an underrun, impossible ring indices, a transmitter that stands still, MACs that do not stop, a reset that takes too long |
| `refused` | No valid address, no PHY, a management bus that hangs, a chip that does not reset. Then the driver binds again, also to a chip without long bursts |
| `phy-address` | A PHY at address 1 (`phy_addr=1`) |

`make check-qtest-faults GROUP=sungem` changes a frame on the wire in each
direction, drops the interrupts, asks for another group, leaves a descriptor
intact and leaves the link up. Each run must fail.

The host takes the interrupts from the inputs of the machine's OpenPIC, so the
bridge's routing is part of the test. It uses configuration addresses in the PC's
format, which QEMU accepts on both bridges and real ones do not.

What the model does not do:

* Errors do not occur by themselves. The test injects the reads that report them.
  Writing the mask of a MAC raises its interrupt in the model, which mixes up
  mask and status. The test uses this for the overflow and the underrun.
* The PHY always reports 100 Mbit/s full duplex and ignores writes. Speed, duplex,
  timing and thresholds have no effect.
* A frame that finds no descriptor waits outside, however long it takes. A real
  chip drops it.
* It does not pad short frames, and delivers no FCS, only its length.
