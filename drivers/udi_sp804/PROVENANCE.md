# udi_sp804

A driver for the Arm Dual-Timer Module (SP804), two 32-bit down counters with one
interrupt (`arm,sp804`).

## Sources

The code is original. The part that is the same for all timers,
[`../common/timer/timer_core.c`](../common/timer/timer_core.h), was developed from
this project's `udi_mcf_timer`, which is under the same licence. The hardware facts
come from

* the "ARM Dual-Timer Module (SP804) Technical Reference Manual", ARM DDI 0271D,
* QEMU 9.2's `hw/timer/arm_timer.c`, for what the model does, and its boards for
  addresses, interrupts and clocks.

No QEMU or Linux code was copied.

## Interface

One `udi_gio` child for both timers, with the operations of
[`timer_gio.h`](../common/timer/timer_gio.h), a draft of version 0.9: start once or
repeatedly, stop, read, and an event for each expiry with the timer's number.

The platform node has the 4 KiB of registers, the combined interrupt TIMINTC and
`plat_clock_frequency`, the rate at which both timers count without the prescaler, from
1 MHz to 1 GHz. Periods go from 10 us, our limit, to 4294967295 * 256 clocks, 12 days
at 1 MHz.

## Behaviour

* TIMER_GIO_REPEAT is the periodic mode and TIMER_GIO_ONCE the one-shot mode, always
  with 32 bits. The prescaler is 1, 16 or 256, the smallest that lets the period fit.
* The free-running mode is only used at bind, to see whether the counters move.
  A repeating timer gives a client the same: READ has the number of periods and the
  time in the present one.
* The bind checks the ID registers before it writes anything. It then stops both timers
  and tests them. It fails without an interrupt. Do not describe the timer that the
  system itself uses.
* The period is TimerLoad ticks, as in the manual's table 2-1. Its text could also be
  read as one tick more. This was not measured on a chip.
* The number of expiries counts interrupts. If one is held up for more than a period,
  an expiry is lost.
* The driver relies on the environment to deliver an interrupt before the completion
  of a register access that came after it. UDI does not promise this order.
* `SUSPEND` does nothing. If the timer loses its registers, START is needed.

Open question, for `timer_gio.h`: one child for all timers of a device, as here, or one
for each, so that they can have different clients.

## Tests

`make check-qtest GROUP=sp804` with QEMU 8.2.2: `sp804` on `versatilepb`, `vexpress-a9` and
`highbank`. See the [test](../../tests/qtest/sp804/README.md).

## Limits

* Never run on hardware.
* Boards that connect the interrupts of the two timers separately, or give them
  different clocks, are not supported.
* HiSilicon's 64-bit variant (`hisilicon,sp804`) has other registers and is not matched.
* TimerBGLoad, the 16-bit mode and the test registers are not used.
* An interrupt that arrives while a START is under way is untested, as register accesses
  are over at once in the test host. A START stops the timer first: what arrives before
  that has completed is dropped, and what arrives after it counts for the new run.
