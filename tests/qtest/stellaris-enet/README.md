# stellaris-enet

[`udi_stellaris_enet`](../../../drivers/udi_stellaris_enet/PROVENANCE.md) on `lm3s6965evb`,
with the test at the other end of the wire. It uses the common NIC checks in
[`checks/nic.h`](../../../host/qtest/checks/nic.h) and the control requests of
[`qt_nic.h`](../../../host/qtest/mapper/qt_nic.h).

    make check-qtest GROUP=stellaris-enet

| Case | What it does |
|---|---|
| `model` | The controller as QEMU has it, without a PHY. The registers have the expected values. 23 frame sizes from 60 to 1514 bytes, and two shorter ones, pass and are compared byte by byte, as do a broadcast and bursts each way. Of 600 frames that nobody takes the rest arrives whole and in order. Unbind with frames waiting in both directions switches everything off, and after another bind frames pass. Each interrupt has switched the interrupts off at once |
| `phy` | The same with the PHY of the test. The link comes up after its negotiation |
| `control` | Multicast addresses, up to 16 and more, all multicasts, promiscuous mode, another station address, also after a reset, four bad requests, link speed, counters, and 10 times disable and enable with work outstanding |
| `link` | The cable is pulled. 12 frames wait and follow in order. Then a partner with 10 Mbit/s and half duplex, which the MAC has to follow. The PHY was asked for nothing that it does not have, and told to negotiate once |
| `recovery` | The test takes words out of the receive FIFO, so that it is out of step. Impossible lengths, a receiver and a transmitter that someone else has switched off, a stuck transmitter with four more frames waiting, lost interrupts, a management port that hangs, a full FIFO at a reset, and a status of all ones. Frames pass after each. Of several errors in a row only the first restarts the MAC at once. A mark in `MACTHR`, which each start clears, shows that there was a restart, and that nothing else causes one |
| `frames` | Frames that are too long, one of 1518 bytes with a VLAN tag, one that the FIFO cannot hold, and frames that are too short. For these the test sends a frame that contains another one and takes the words before it out of the FIFO. Injected collisions and bad check sequences are counted |
| `bind` | The station address from each of its four sources and from none, other clocks, nothing at the address, no interrupt, a management port that is busy, for ever and for a while, and a bind after firmware has left the MAC running with frames received and the interrupt asserted |

`make check-qtest-faults GROUP=stellaris-enet` changes a bit on the wire in each direction,
withholds the interrupts, leaves the filter open, leaves the cable out, leaves the FIFO in
step and changes a bit of the station address. Each run must fail.

## What the model leaves out

* It has no PHY, and management accesses end at once. [`phy.h`](phy.h) answers in the
  place of a PHY, with the registers of the data sheet, and is no part of QEMU.
* It ignores the duplex bit, the threshold and the clock of the management port. Their
  registers are only read back.
* It sends at once, without collisions, and never reports a bad check sequence. These are
  injected.
* It receives all multicasts, as the hardware does. The driver's own comparison sorts
  them out.
