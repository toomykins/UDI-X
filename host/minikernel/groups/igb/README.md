# igb

Two Intel 82576 NICs through
[`udi_igb`](../../../../drivers/udi_igb/PROVENANCE.md), on x86-64, RV64 and
AArch64. Their slots share an interrupt line.

The first NIC is under test. Its cable is a socket, and `drive.py` holds the
other end. In the guest it has its own client, `nsr.c`, as the ordinary mapper
cannot change filters, reset or disable a NIC. The second NIC uses the ordinary
mapper and QEMU's user network.

`make check-igb` boots twice. The first boot has 19 checks:

* The second NIC gets an ARP reply and a 1200 byte echo: before the first NIC
  is on, next to it, and after it is gone.
* The link comes up with an interrupt, at 1000 Mb/s full duplex.
* 201 frames of 14 to 1514 bytes arrive at the host, in order, every byte
  right and short ones padded with zeros. The first one alone has to raise an
  interrupt.
* 251 frames from the host arrive in the guest in the same way.
* Seven frames for different addresses show what passes: by default, with a
  group, with all multicast, promiscuous, with 129 groups, with no group and
  with another Ethernet address.
* Frames of 1519 to 9000 bytes do not pass, one of 1518 bytes with a VLAN tag
  does.
* Frames of 0, 13 and 1515 bytes are not sent.
* A client keeps its control blocks. 63 frames wait in the ring and none is
  lost.
* 100 more frames than fit: those that arrive are right and in order, and
  reception goes on.
* The host cuts the link. Three frames wait and arrive when it is back.
* With INTx disabled in the PCI command register, frames still pass in both
  directions, by the driver's timer.
* The guest switches off the transmit queue behind the driver's back. The
  driver notices, resets the chip and keeps its filters.
* A reset on request.
* Ten times disabled and enabled, once before the last one had finished. The
  heap does not grow. `drive.py` reads the chip's registers while it is off.
* The guest claims the PHY for the firmware. The link comes up only after the
  guest gives it back. Before that, the client restarts the NIC while the
  driver waits for the PHY with three frames on a stopped ring. The driver has
  to reset the chip and return all control blocks.
* Unbind with three frames on a ring that does not move and four received
  frames that the client keeps. `drive.py` checks that the chip is off.
* Unbind from the ordinary mapper.

The `corrupt` boot shows that the comparison can fail. `drive.py` changes one
bit in a frame, and the guest must report exactly that byte.

`receive()` sends at most 50 frames at once. QEMU's stream backend keeps
frames that do not fit in the ring, but then hands over too many at a time, and
the model drops them.

The second NIC may take fewer than 100 interrupts, the first has to take more:
a driver that claims its neighbour's interrupts fails. Whether the kernel would
then have skipped the neighbour is not checked, as the minikernel calls every
handler on a line whatever they return.
