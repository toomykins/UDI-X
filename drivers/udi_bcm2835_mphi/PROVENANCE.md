# udi_bcm2835_mphi

The software interrupt in the MPHI block of the Raspberry Pi's chips.

## Sources

The code is original. The hardware facts come from QEMU's `hw/misc/bcm2835_mphi.c`, and for the
place and the interrupt from its `hw/arm/bcm2835_peripherals.c`. No public manual of Broadcom's
describes the block. Its one known user is the USB driver of the Raspberry Pi's own kernel,
which hands work from its fast interrupt to its normal one that way. Its code was not read.

No QEMU code was copied.

The name `brcm,bcm2835-mphi` is this driver's own. The mainline device trees have no node for
the block.

## Interface

A `udi_gio` child with the operations in [`swirq_gio.h`](swirq_gio.h), a draft of version 0.9:
raise signals, and get an event for each.
[`../common/platform/plat_dev.c`](../common/platform/plat_dev.h) and
[`../common/gio/gio_events.c`](../common/gio/gio_events.h) do the rest.

Open question: UDI has no metalanguage for a doorbell between processors, and this is the only
driver with these operations. They are meant for others too.

## Behaviour

* 16 signals. One that is raised twice before it is served is reported once.
* The interrupt handler clears just the signals that it has read, and looks again, so that one
  that is raised meanwhile is not lost.
* There is no identification register. The bind writes a pattern, and what was raised before is
  lost.

## Tests

`make check-qtest GROUP=bcm2835-soc` with QEMU 8.2.2: `raspi0` and `raspi2b`. See the
[test](../../tests/qtest/bcm2835-soc/README.md).

## Limits

* Never run on hardware, and not known to work there: that the BCM2835 itself, and not only
  later chips, has these two registers is known from QEMU alone.
* The block's real purpose, a parallel port with two DMA channels, is not driven.
* The USB driver above and this one cannot share the block.
