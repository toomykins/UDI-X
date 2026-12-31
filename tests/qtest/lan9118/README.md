# lan9118

[`udi_lan9118`](../../../drivers/udi_lan9118/PROVENANCE.md) on ten 32-bit Arm
boards of QEMU, with the test at the other end of the wire: `vexpress-a9`,
`vexpress-a15`, `realview-pb-a8`, `realview-pbx-a9`, `kzm`, `smdkc210`,
`mps2-an385`, `mps2-an386`, `mps2-an500` and `mps2-an511`. It uses the common NIC
checks in [`checks/nic.h`](../../../host/qtest/checks/nic.h) and the control
requests of [`qt_nic.h`](../../../host/qtest/mapper/qt_nic.h).

    make check-qtest GROUP=lan9118

On every board:

* The link comes up and the station address is that of the device.
* 23 frame sizes from 60 to 1514 bytes, and two shorter ones, pass and are
  compared byte by byte. So does a broadcast, and 400 frames each way in
  bursts. A frame for another station does not arrive.
* Of 600 frames that nobody takes, most are lost. The others arrive whole and in
  order, and the next ones pass.
* Unbind with frames waiting in both directions stops the receiver, the
  transmitter and every interrupt. After another bind, frames pass.

`smdkc210` has the chip on a 16-bit bus, with an interrupt that is active low.
There the driver reads and writes halfwords. `smdkc210-32` is the same chip with
32-bit accesses.

| Case | What it does |
|---|---|
| `control`, `control-smdkc210` | Multicast hash, all multicasts, promiscuous mode, another station address, also after a reset, four bad requests, link speed, a damaged frame, counters, and 10 times disable and enable with work outstanding |
| `link` | QEMU takes the link down and up. Frames wait and follow in order. Then the PHY reports 10 Mbit/s, half duplex, and the MAC no longer receives its own frames |
| `recovery` | An underrun of the receive FIFO, a transmitter error, a receive status that does not fit the FIFO, the status of an unknown frame, a MAC that someone else has switched off, a stuck transmitter, lost interrupts, a reset that never ends, and a reset with frames that nobody has taken. Frames pass after each. A mark in a register shows that the chip was reset, and that nothing else resets it |
| `transmit-error` | A frame whose status has the error bit and three collisions |
| `oversize` | Frames of 1519 and 2000 bytes do not arrive and do not disturb the next ones. One of 1518 bytes does |
| `bind` | The driver refuses an 8-bit bus, shifted registers, a missing station address, another chip, another byte order, an empty bus, a MAC that does not answer, whose address must stay as it is, and a chip that does not wake up. It wakes one that sleeps, binds as a LAN9220, and binds after firmware has left the MAC running with frames received and the interrupt asserted |

`make check-qtest-faults GROUP=lan9118` changes a bit on the wire in each direction,
withholds the interrupts, leaves the filter open, and leaves the link down. Each
run must fail.

## What the model leaves out

* QEMU 8.2.2 never raises the interrupt for transmit statuses. The driver sees
  them because it looks right after it has written a frame. So the interrupt
  that ends a transmission on hardware is untested.
* It sends at once. The transmit FIFO never fills up.
* Its status bits for the FIFO levels are set by an event and not as long as the
  FIFO has something. So the test also passes if the preprocessing leaves the
  interrupts switched on, which would never end on hardware.
* It has no transmit errors, damaged frames, counter of lost frames, half
  duplex, sleep, EEPROM delay or resets that take time. The test injects these
  register values. Only the underrun of the receive FIFO is the model's own.
* It has no PHY power saving. That the driver switches it off, which a soft reset
  needs without a cable, is untested.
* It is always a LAN9118, also where the board has a LAN9215 or LAN9220.
* On `mps2-*` the chip takes 32-bit accesses only, and its interrupt has to be
  push-pull. The device tree of the AN385 in Linux says neither. The test's
  description of the board does.

`mps2-an505`, `mps2-an521`, `mps2-an524` and `mps2-an547` also have the chip, behind
a TrustZone gate that firmware would have to open. They are not tested.
