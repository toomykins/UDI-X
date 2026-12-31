# cadence-gem

[`udi_cadence_gem`](../../../drivers/udi_cadence_gem/PROVENANCE.md) on
`xilinx-zynq-a9` (in `qemu-system-arm` and `qemu-system-aarch64`), `xlnx-zcu102`,
`xlnx-versal-virt`, `sifive_u` (64 and 32 bits) and `microchip-icicle-kit`, with
the test at the other end of each wire. It uses the common NIC checks in
[`checks/nic.h`](../../../host/qtest/checks/nic.h) and the control requests of
[`qt_nic.h`](../../../host/qtest/mapper/qt_nic.h).

    make check-qtest GROUP=cadence-gem

On every board:

* The link comes up and the station address is that of the device.
* 23 frame sizes from 60 to 1514 bytes, and two shorter ones, pass and are
  compared byte by byte. So does a broadcast, and 400 frames each way in
  bursts that go round the rings many times. A frame for another station does
  not arrive.
* Of 600 frames that nobody takes, some are lost. The others arrive whole and in
  order, and the next ones pass.
* Unbind with frames waiting in both directions stops the receiver, the
  transmitter and every interrupt, and none stays pending. After another bind,
  frames pass.
* All controllers of a board work at the same time, each with its own wire,
  address and interrupt: two on Zynq, Versal and PolarFire SoC, four on the
  ZCU102.

On one or two boards:

| Case | What it does |
|---|---|
| `control` | Multicast hash, all multicasts, promiscuous mode, another station address, four bad requests, link speed, counters, and 10 times disable and enable with work outstanding |
| `link` | QEMU takes the link down and up. Frames wait and follow in order. Then the PHY reports 100 Mbit/s, half duplex |
| `recovery` | A bus error and two transmit errors, a MAC that someone else has switched off, a stuck transmitter, lost interrupts, and a reset with frames that nobody has taken. Frames pass after each. A sentinel in a register shows that each error starts the MAC again, and nothing else does. The stuck transmitter found a driver that started it over and over |
| `oversize` | Frames of 2000 bytes, which the model answers with an error and a guest error message, and one of 1518 bytes |
| `bind` | The driver refuses a missing station address, an older MAC and an empty bus. It binds after firmware has left the MAC running with interrupts on and pending in two queues, without a PHY, and to a core whose ISR is cleared by writing |

`make check-qtest-faults GROUP=cadence-gem` changes a bit on the wire in each direction,
withholds the interrupts, leaves the filter open, and leaves the link down. Each
run must fail.

Injected register values, not the model of QEMU 8.2.2, make the bus and transmit
errors, the counters, the half duplex link, the missing PHY, the other module
IDs and the other way to clear ISR. For the last this shows only that frames
pass, as the model clears ISR on reads in any case.
