# smc91c111

[`udi_smc91x`](../../../drivers/udi_smc91x/PROVENANCE.md) on the seven Arm boards that
have this controller, with the test at the other end of the wire. It uses the
common NIC checks in [`checks/nic.h`](../../../host/qtest/checks/nic.h).

    make check-qtest GROUP=smc91c111

All boards, and `integratorcp` also with `qemu-system-aarch64`:

* The link comes up and the station address is that of the device.
* 23 frame sizes from 60 to 1514 bytes, and two shorter ones, pass and are compared
  byte by byte. So do a broadcast and 400 frames each way in bursts. Interrupts
  arrive.
* Of 600 frames that nobody takes some are lost. The others arrive whole and in
  order, and the next ones pass.
* Unbind with frames waiting leaves receiver, transmitter and interrupts off and
  no packet in the chip.
* The driver uses 16-bit accesses only.

`versatilepb`:

* 1515 to 1518 bytes are received. Eight lengths from 1519 to 9000 are dropped, and
  the next frame arrives each time.
* After a send error the transmitter is enabled again. Received packets with
  impossible lengths or bad status, and an overrun, do no harm. The
  counters are right. These errors are injected into register reads.
* The driver starts the chip again if the memory unit stays busy, once more
  if that start fails, and if nothing is sent.
* Frames that nobody takes fill the chip's memory, and sending goes on. A frame that
  has to wait for memory is sent when an interrupt tells that there is some.
* The link goes down and up, and a frame waits for it. This is injected as well.
  If the frame has got its memory meanwhile, the interrupt for that does not repeat.
* Promiscuous mode and all multicast set their bits and survive a reset. Disable
  while sending, enable, counters, address, multicast lists. Enable fails while the
  memory unit does not answer, and works after that.
* An interrupt that is not the driver's is not claimed.
* No bind to another chip or to nothing, then a new bind.

`phy`, `external-phy`: the same chip with a PHY that this test adds, [`phy.h`](phy.h). It
is not QEMU's. It decodes the management frames bit by bit, and none
may break the rules. The driver finds the internal PHY, or one at address 5 if
the chip is set to an external one, connects it and offers all modes. The
link goes down and comes back with five sets of abilities of the partner. Speed
and duplex mode follow, and frames pass each time. The multicast table is that of the
data sheet's four examples. A reset, which the PHY gets too, restores all this.

`firmware`: the receiver and all interrupts are on before the bind, and
later the chip has no address. `bytes-only`, `spread-out`, `big-endian`: no bind if the
registers cannot be used.

`make check-qtest-faults GROUP=smc91c111` changes a bit on the wire in each direction,
withholds the interrupts, sends legal frames where long ones are expected,
reports success where an error is expected, does not fill the chip's
memory, expects another address, and gives the PHY's partner other abilities. Each
run must fail.

What the model of QEMU 8.2.2 leaves out or does differently:

* It has no address filter, no multicast table, no PHY, no collisions and no overrun, and
  its link is always up. The full-duplex bit has no effect.
* It stores received frames below 64 bytes as 64. The test allows that.
* When a packet becomes free, QEMU offers all frames that wait, and the model refuses
  those that do not fit. So the flood loses most frames.
* It sends a frame within the register write that asks for it.
