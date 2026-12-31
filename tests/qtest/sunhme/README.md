# sunhme

[`udi_hme`](../../../drivers/udi_hme/PROVENANCE.md) on QEMU's `sunhme`, a PCI card,
in a big-endian `sun4u`. The test is at the other end of the wire.

    make check-qtest GROUP=sunhme

* `ethernet` compares frames of all sizes byte by byte in both directions, counts
  the interrupts and the driver's statistics, floods the receiver and unbinds
  with frames waiting. The card must be off afterwards and have its address
  back.
* `sun4v`: the same on the other machine with a PCI bus.
* `two`: two cards at once, as QEMU starts them, without an address. The driver
  makes up two different ones.
* `filter`: groups, each of 64 alone, all groups, promiscuous mode, another
  station address, requests that make no sense, reset, disable and enable.
* `link`: QEMU takes the link down and up. Twenty frames wait meanwhile. Injected
  PHY registers then show 10 and 100 Mbit/s, half and full duplex, a
  negotiation that goes on, a PHY that does not answer and an external
  transceiver.
* `damage`: receive descriptors with wrong lengths. `too-long`: frames of 1519 to
  4000 bytes.
* `recovery`: an interrupt that the driver has not asked for, overruns, the 12
  causes that need a reset, two of them in one second, a reset while a received
  frame waits, the error counters, a MAC that someone switches
  off, a transmitter that stands still, lost interrupts, a lost register
  write, a reset that takes too long.
* `refused`: a chip whose reset never ends, at bind and at enable, and an unbind
  right after a reset request.
* `no-interrupt`: the bridge has no interrupt for the card. Nothing may be left of
  the failed bind.

`make check-qtest-faults GROUP=sunhme` changes a frame on the wire in each
direction, drops the interrupts, asks for another group, leaves the link up
and leaves a descriptor intact. Each run must fail.

Except in `two`, the test writes a station address to the card's registers
before the driver binds, as firmware that has used the card would leave it.

What the model does not do:

* It has no register or ROM with its address. `mac=` has no effect on the guest.
* It joins frames that it finds on the transmit ring together: the second one is
  sent with the first in front of it. The driver therefore starts each
  frame by itself. With several at a time `link` and `recovery` fail.
* Speed and duplex have no effect. DMA errors, overruns of the FIFO, collisions
  and bad checksums do not occur, and no external transceiver exists. The
  test injects their register values.
* DMA is always coherent, and a reset does not clear the registers.
