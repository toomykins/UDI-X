# udi_sh_tmu provenance

Original UDI-X code under BSD-3-Clause. The requests, the events and the order of the
bind follow this project's [udi_mcf_timer](../udi_mcf_timer/).

The hardware facts are from the
[SH7751 Group Hardware Manual, Rev. 4.01](https://www.renesas.com/en/document/mah/sh7751-group-sh7751r-group-users-manual-hardware),
chapter 12. `hw/timer/sh_timer.c` and `hw/core/ptimer.c` of QEMU were read to learn
what the model does, and Linux 6.17 (`drivers/clocksource/sh_tmu.c` and its device
tree binding) for the `compatible` name and the order of the interrupts. No code was
taken from either.

## Supported

`renesas,tmu` on the platform bus: a timer unit of the SH7750 or SH7751 with three
timers, or the second unit, which the SH7750 and SH7750S lack, with two. `plat_nirq`
tells how many: an interrupt for each, in their order, and a fourth, for input capture, is
ignored. `plat_clock_frequency` is the peripheral clock and `plat_big_endian` the byte
order.

Each timer runs once or again and again, and can be read. The operations are in
[timer_gio.h](../common/timer/timer_gio.h), a draft, with one child for all timers of
a unit. Periods go from 10 us, our limit, to 2^32 * 1024 clocks, 20 hours at 60 MHz.
Up to 286 s at 60 MHz they are exact to 4 clocks.

## Limitations

- The hardware cannot stop by itself. A timer that runs once is stopped by the
  driver, so one with a short period can expire more often. It is reported once.
- The number of expiries counts interrupts. If one is held up for longer than a
  period, an expiry is lost.
- The driver relies on the environment to deliver an interrupt before the
  completion of a register access that came after it. One that comes after the access
  may arrive before the completion too, so START has two accesses and READ is repeated
  if an interrupt crosses it, up to three times. In QEMU's qtest an access completes at
  once, so no test has an interrupt between the two.
- Newer chips have timer units under the same `compatible` name. None was tried.
- A client that keeps the event for long gets one for each timer that has expired
  meanwhile, in turns.
- Input capture, the external clocks, the clock of the real-time clock and the
  output pin are not used.
- SUSPEND does nothing. If a timer loses its registers, START is needed.
- Binding stops all timers of the unit. Do not describe one that the system itself
  uses.

## Tests

`make check-qtest GROUP=sh-tmu`, QEMU 8.2.2, `r2d` with either byte order. Its
[README](../../tests/qtest/sh-tmu/README.md) lists the checks and what the model does
differently.

Untested: real hardware, and a register access that fails.
