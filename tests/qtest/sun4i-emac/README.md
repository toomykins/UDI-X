# sun4i-emac

[`udi_sun4i_emac`](../../../drivers/udi_sun4i_emac/PROVENANCE.md) on `cubieboard` and
`bpim2u`, with the test at the other end of the wire. It uses the common NIC checks
in [`checks/nic.h`](../../../host/qtest/checks/nic.h) and the control requests of
[`qt_nic.h`](../../../host/qtest/mapper/qt_nic.h).

    make check-qtest GROUP=sun4i-emac

On both boards:

* The link comes up. The PHY is found at address 1 on one board and 0 on the other.
* 23 frame sizes from 60 to 1514 bytes, and two shorter ones, pass and are
  compared byte by byte. So does a broadcast, and 400 frames each way in
  bursts. A frame for another station does not arrive.
* Of 600 frames that nobody takes, most are lost. The others arrive whole and in
  order, and the next ones pass.
* Unbind with frames waiting in both directions stops the receiver, the
  transmitter and every interrupt. After another bind, frames pass.

The other cases run on `cubieboard`:

| Case | What it does |
|---|---|
| `control` | Multicast addresses, up to 16 and more, all multicasts, promiscuous mode, another station address, also after a reset, four bad requests, link speed, counters, and 10 times disable and enable with work outstanding |
| `link` | QEMU takes the link down and up. Frames wait and follow in order |
| `registers` | Reads in QEMU's trace what the driver has written to the PHY, which must negotiate, and to the MAC: station address, duplex mode, speed, gaps and greatest length, also after the PHY reports 10 Mbit/s, half duplex. The first station address is back after an unbind, and after a bind that fails for want of a PHY. Each interrupt must have switched the interrupts off at once |
| `recovery` | The test takes words out of the receive FIFO, so that it is out of step. An impossible length, a MAC that someone else has switched off, a stuck transmitter with both channels in use, also with the older frame in the second, lost interrupts, a management port that hangs, and a reset with frames that nobody has taken. Frames pass after each. Of several errors in a row, only the first resets the MAC at once. A mark in a register, which QEMU's reset clears, shows that there was a reset, and that nothing else causes one |
| `frames` | Frames that are too long, one of 1518 bytes with a VLAN tag, and frames with a bad status or less than 64 bytes. For these the test sends a frame that contains another one and takes the words before it out of the FIFO. The next frame arrives each time, without a reset. A frame of 2049 bytes with FCS leads to one |
| `aborted` | A frame that is aborted and ends, and one that does not end |
| `bind` | The PHY at the given address and found by itself, no PHY, a management port that is busy, for ever and for a while, no station address, one from firmware, and a bind after firmware has left the MAC running with frames received and the interrupt asserted |

`make check-qtest-faults GROUP=sun4i-emac` changes a bit on the wire in each direction,
withholds the interrupts, leaves the filter open, leaves the link down, and leaves the
FIFO in step. Each run must fail.

## What the model leaves out

* The model was derived from the driver in Linux. It cannot confirm what that
  driver assumes about the hardware.
* It receives frames for any station. The driver's own comparison sorts them out,
  so the EMAC's filter is untested, except for the value of its register.
* It ignores the MAC's registers and reads them as 0. So the station address comes
  from an attribute, and the settings are checked in the trace only.
* It sends at once and aborts nothing. The test injects the status of aborted
  frames, the 10 Mbit/s partner, the busy management port and the address from
  firmware.
* `RX_FLUSH` never clears. The driver waits 100 us for it and goes on. What it does
  on hardware is untested.
