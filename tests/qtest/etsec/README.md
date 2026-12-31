# etsec

[`udi_etsec`](../../../drivers/udi_etsec/PROVENANCE.md) on QEMU's `eTSEC`, which the
machine `ppce500` takes as `-device eTSEC`, with the test at the other end of the wire.
It uses the common NIC checks in [`checks/nic.h`](../../../host/qtest/checks/nic.h).

    make check-qtest GROUP=etsec

| Case | What is checked |
|---|---|
| `fixed` | 1000 Mbit/s without a PHY. Frames of 14 to 1514 bytes, a broadcast, and 400 frames each way in bursts arrive unchanged, with interrupts. 1000 frames come while the client takes none: the ring does not halt, and at least 192 arrive, whole, in order and with the last. The others are counted. Unbind with frames waiting. No bind without registers, to another controller, or if the reset never ends, and a new bind after that |
| `ppc64` | The same traffic and unbind with `qemu-system-ppc64` |
| `phy` | The link of a PHY that was switched off, at the address where the TBI is after a reset. The link goes down and up, and a frame waits for it. 1000, 100 and 10 Mbit/s when the PHY says so. A management frame that never ends |
| `halt` | 192 frames before the driver looks all arrive. 262 are too many: those that arrive are whole and in order, and the driver lifts the halt once. Sending goes on. Unbind, and a new bind after a reset of the machine |
| `long` | 1518 bytes are received. 13 lengths from 1519 to 9000 are dropped and counted, ten times, and the next frame arrives each time |
| `errors` | The driver starts the controller again after a bus error, an underrun, and when it was switched off behind its back. It goes on after collisions and a lost frame |
| `control` | Multicast hash, promiscuous mode, station address, reset, disable and enable, also both while a reset runs, by the contents of the registers |
| `second` | Two controllers at once, each on its own wire, the second at 100 Mbit/s |
| `no-address` | A local address if there is none, and the one that firmware set, at 10 Mbit/s |
| `no-link` | No bind if the node has neither a PHY nor a fixed link |
| `no-interrupt` | No bind if the bus refuses the third interrupt, and nothing is left behind |

The interrupts are those of the board's interrupt controller, except the error
interrupt in `errors`. The model never raises it, so the test does, and injects
the event into the register read.

`make check-qtest-faults GROUP=etsec` changes a bit on the wire in each direction,
withholds the interrupts, sends a burst that fits, legal frames where long ones
are expected, another group and no error events, leaves the link up, and
expects another address. Each run must fail.

What QEMU 8.2.2 does not allow to check:

* It has no address filter, so only its registers are compared.
* After an overflow of the receive ring it receives nothing more. The common check
  `nic_flood` overflows it, so `fixed` and `ppc64` have a flood that lets the driver run in
  between. PROVENANCE.md has the details.
* The model logs "frame length violation" for frames of more than 1531 bytes. Only
  the case `long` allows that.
