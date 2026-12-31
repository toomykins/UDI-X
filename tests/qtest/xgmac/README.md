# xgmac

[`udi_xgmac`](../../../drivers/udi_xgmac/PROVENANCE.md) on the two Ethernet MACs of
`highbank` and `midway`. The test is at the other end of each wire.

    make check-qtest GROUP=xgmac

* `highbank-eth0`, `-eth1`, `midway-eth0`, `-eth1`: frames of all sizes are compared byte by
  byte in both directions, the interrupts counted, the receiver flooded, and the driver
  unbound with frames waiting. The MAC must be off afterwards and have its address back.
* `both`: two MACs at once, each frame on its own wire.
* `filter`: groups, all groups, promiscuous mode, another station address, requests that
  make no sense, reset, disable and enable. The filter registers are compared with a hash
  that the test calculates in another way.
* `damage`: receive descriptors with wrong lengths, flags and errors, a filter mark, and
  a transmit descriptor with an error. `too-long`: frames of 1519 to 2044 bytes.
* `recovery`: a shared interrupt line, a full receive ring, a FIFO overflow, a DMA error and
  a transmit jabber in short order, a transmitter that stands still, a reset that takes
  too long.
* `refused`: no station address, a group's address, no MAC, too few registers, a MAC that
  does not reset. Then the driver binds at 1 Gbit/s.

`make check-qtest-faults GROUP=xgmac` changes a frame on the wire in each direction, drops
the interrupts, asks for another group, leaves descriptors intact, leaves the
transmitter alone and leaves a bad address in place. Each run must fail.

What the model does not do:

* It has no address filter. The driver's own keeps the frames out here, and of the MAC's
  only the registers are checked.
* It writes frames of any length to the buffer, whatever its size. So the test
  sends none that are longer than 2 KiB, which would destroy the next buffer.
* It cannot fail. The overflow, the DMA error, the jabber and the slow reset are values that
  the driver reads instead of the register's, and the damaged descriptors are the test's
  work. For the transmitter that stands still, the test points the model to empty memory.
* Its reset changes no register. The speed bits, the bus, AXI and FIFO settings have no effect.
* It has no state of the link, as the driver.
* The wake-up and statistics interrupts are never raised.
