# udi_sja1000

A driver for PCI cards with SJA1000 CAN controllers. Every controller is a
`udi_gio` provider for the frames and operations of
[`can_gio.h`](../common/can/can_gio.h).

| Card | PCI ID | Controllers | Registers |
|---|---|---|---|
| Kvaser PCIcan | 10e8:8406 | 1 to 4 | BAR 1, one every 32 bytes; the PCI bridge in BAR 0 |
| Advantech PCM-3680I | 13fe:c002 | 2 | BAR 0 and 1 |
| Advantech MIOe-3680 | 13fe:c302 | 2 | BAR 0 and 1, registers 4 bytes apart |

## Sources

The code is original. No QEMU or Linux code was copied.

| Fact | Source |
|---|---|
| SJA1000 registers, reset mode, buffers, bit timing | NXP SJA1000 data sheet, PeliCAN mode |
| Card layouts and IDs | reading `hw/net/can/can_{kvaser,pcm3680,mioe3680}_pci.c` in QEMU |
| Kvaser: 16 MHz crystal, output control, bridge registers INTCSR and PTCR and the value for PTCR, the same ID for cards with more controllers | reading `drivers/net/can/sja1000/kvaser_pci.c` in Linux 6.17 |
| QEMU's deviations below | reading `hw/net/can/can_sja1000.c`, then tests on 8.2.2 |

The Advantech cards get the same crystal and output control as Kvaser's. That
is an **assumption**, which QEMU cannot check. Every controller's clock
output stays on, because on cards of unknown wiring it may drive the next
controller. Linux does the same.

## Interface

There is no CAN metalanguage. The driver uses `udi_gio` with a record for a
frame and three custom operations. `can_gio.h` is meant for all CAN drivers
and has room for CAN FD. It is a draft, version 0.9.

Open questions for its review: whether CAN deserves its own metalanguage,
whether changes of the bus state should be `udi_gio` events instead of
something to poll with `CAN_OP_STATUS`, and whether a client may choose the
bit timing itself.

## Behaviour

* A controller is off the bus until `CAN_OP_START` and after its client has
  gone.
* One frame is in the controller, eight wait. Eight READs wait, and 32 frames
  if there is no READ. Later frames are dropped and counted.
* Bit rates are those that divide 8 MHz exactly, from 5 kbit/s to 1 Mbit/s.
  The sample point is at 87.5 % of a bit or a little earlier. The usual rates
  have the register values of the CiA tables.
* The filter works in the driver, on the whole identifier word. The chip's
  own filter accepts everything.
* An interrupt handler can reach one BAR only. For the Advantech cards it uses
  the PCI Interrupt Status and Interrupt Disable bits instead of the chips. A
  card without the disable bit is refused. For Kvaser it uses the bridge.
* A frame that is not sent within 1.5 to 2 seconds fails with
  `UDI_STAT_TIMEOUT` and the controller is restarted.
* One interrupt is served for 256 passes over the controllers at most. A bus
  that is busier than that costs frames, which are counted, but does not stop
  the rest of the system.
* After bus-off, or when a controller does not answer or has left the bus by
  itself, writes fail with `UDI_STAT_HW_PROBLEM` until STOP and START.

## Tests

QEMU 8.2.2, `-device kvaser_pci`, `pcm3680_pci` and `mioe3680_pci` on
`can-bus` objects, on x86-64, RV64 and AArch64. See the
[test](../../host/minikernel/groups/can-sja1000/README.md).

QEMU's model differs from the chip:

* It has no bit timing, no errors and no acknowledge. Every frame is sent at
  once, even to an empty bus.
* **A remote frame with a length other than 0 breaks the receiving
  controller.** The model stores data for it that it does not remove again.
  The next frame was garbage in a trial. By the model's code this lasts until
  QEMU ends. The test sends remote frames with length 0.
* Reset mode does not empty the receive FIFO. START does it.
* Both controllers of an Advantech card drive the interrupt without an OR
  gate, so one can withdraw the other's interrupt. The driver looks at all
  status registers once more after every service.

## Limits

* No real card was tried.
* Never run in the committed test, because QEMU cannot cause them: a send
  timeout, bus-off, the error-warning state, a chip that is never done, more
  frames than one interrupt may serve, and Kvaser cards with several
  controllers. All but the warning state and those cards did run with a
  temporary change in the driver, as did a failed bind.
* Binding a second client to a controller after the first has gone was not
  tried.
* Self reception, single-shot transmission and bus error details are not
  offered.
