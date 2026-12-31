# udi_ctucan

A driver for the PCI card with CTU CAN FD cores (1760:ff00), the open CAN FD
controller of the Czech Technical University. Each core is a `udi_gio`
provider for the frames and operations of
[`can_gio.h`](../common/can/can_gio.h).

## Sources

The code is original. No QEMU or Linux code was copied.

| Fact | Source |
|---|---|
| Registers, buffers, frame layout, bit timing, order of reset and stop | *CTU CAN FD IP Core Datasheet*, version 2.7.0 of 2026-08-01, chapters 2 to 4 |
| The card: BAR 0 with the number of cores, cores every 0x4000 bytes in BAR 1, 100 MHz clock, interrupt enable of the PCI bridge at 0x4050 | reading `drivers/net/can/ctucanfd/ctucanfd_pci.c` in Linux 6.17 and `hw/net/can/ctucan_pci.c` in QEMU 9.2 |
| QEMU's deviations below | reading `hw/net/can/ctucan_core.c`, then tests on 8.2.2 |

## Interface

There is no CAN metalanguage. `can_gio.h` is a draft, version 0.9, shared with
[`udi_sja1000`](../udi_sja1000/PROVENANCE.md), which lists the open questions.

## Behaviour

* A core is off the bus until `CAN_OP_START` and after its client has gone.
* One frame is in the core, in TXT buffer 1, and eight wait. The core has at
  least one more buffer. Using it would need priorities to keep the order.
* 16 READs wait. Without a READ, 32 frames wait in the driver. Then it leaves
  frames in the core, whose own buffer overflows in the end. That counts as
  an overrun. `CAN_T_DROPPED` is always 0.
* Bit rates are those that divide 100 MHz exactly: up to 1 Mbit/s, and up to
  8 Mbit/s for the data of FD frames. The sample point is at 80 %. Above
  1 Mbit/s the secondary sample point is on. [`timing.c`](timing.c) has the
  calculation.
* Without a data bit rate the core works as "CAN FD tolerant". FD frames are
  not reported then.
* The filter works in the driver, on the whole identifier word. The core's
  own filters stay off.
* A frame that is not sent within a second is aborted and fails with
  `UDI_STAT_TIMEOUT`. A frame that the core returns unsent, as it does while
  it waits for an idle bus after START, is tried again every 10 ms.
* After bus-off, or if the core does not answer, writes fail with
  `UDI_STAT_HW_PROBLEM` until STOP and START.
* Two cores are used at most. The driver refuses a core with another major
  version than 2.

## Tests

QEMU 8.2.2, `-device ctucan_pci` on `can-bus` objects, on x86-64, RV64 and
AArch64. See the [test](../../host/minikernel/groups/ctucan/README.md).

QEMU's model differs from the data sheet:

* It has no bit timing, no filters, no errors and no acknowledge. Writes to
  those registers are lost and FAULT_STATE is always 0. Every frame is sent
  at once, even to an empty bus.
* **Both cores drive the interrupt without an OR gate.** A register write to
  one core can withdraw the other's interrupt. After every access the driver
  looks at the other core and, if needed, writes 0 to its INT_ENA_SET, which
  changes nothing in the core but raises the line again. On a real card this
  costs two register reads.
* A TXT buffer with priority 0 is never sent. Priority 0 is legal in the data
  sheet. The driver sets 1, and the test uses 0 to provoke a timeout.
* Remote frames arrive with data words after them. The driver skips them.

## Limits

* No real card was tried. The bit timing was only calculated back from the
  register values. The clock of 100 MHz is Linux's figure for this card.
* Never run, because QEMU cannot cause them: the error-warning state, an abort
  during a transmission, a parity error, a receive buffer out of step.
* Not in the committed test, for the same reason: bus-off and a card with one
  core. With a temporary change in the driver both did run: a WRITE failed
  until STOP and START, and two cards with one core each exchanged frames.
* Interrupts use INTx, not MSI.
* Not offered: time stamps, timed transmission, self test and loopback, error
  frames, a limit on repetitions.
