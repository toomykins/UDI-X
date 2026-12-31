# udi_bcm2835_systimer

The system timer of the BCM2835 and its successors (`brcm,bcm2835-system-timer`): a counter of
microseconds and four compare registers, of which this driver has two.

## Sources

The code is original. The hardware facts come from

* QEMU's `hw/timer/bcm2835_systmr.c`,
* Linux 6.17's `drivers/clocksource/bcm2835_timer.c` and `bcm283x.dtsi`, for the name, the
  clock, the order of the interrupts, and that the firmware on the graphics processor has
  compare registers 0 and 2.

No Linux or QEMU code was copied.

## Interface

A `udi_gio` child with the operations in
[`../common/timer/timer_gio.h`](../common/timer/timer_gio.h), a draft of version 0.9 that came
with the Coldfire timers. [`systimer_gio.h`](systimer_gio.h) adds one that reads the counter. An
expiry is an event. [`../common/gio/gio_events.c`](../common/gio/gio_events.h) handles the
events of a single child, with the shared `gio_children.c` below it.

Open question: these are general timers, and an operating system would rather have them as its
clock. UDI has no metalanguage for either.

## Behaviour

* Periods from 10 us to 2^31 - 1 us, 35 minutes.
* A compare register fires when the counter arrives at its value. After each write the driver
  looks whether the counter has passed it already, and then chooses a later one.
* The number of expiries follows from the counter. Those whose interrupt was held up are
  counted, and a repeating timer does not drift.
* A compare register cannot be switched off. One that is stopped still matches once in 2^32 us,
  71 minutes. The driver claims that interrupt and reports nothing.
* It binds only with four interrupts and a counter that runs. Bind and unbind stop both timers.

## Tests

`make check-qtest GROUP=bcm2835-soc` with QEMU 8.2.2: `raspi0` and `raspi2b`. See the
[test](../../tests/qtest/bcm2835-soc/README.md).

## Limits

* Never run on hardware.
* Not together with an operating system that uses compare register 1 or 3 itself. Linux uses
  number 3 on a BCM2835.
