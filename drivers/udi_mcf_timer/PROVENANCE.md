# udi_mcf_timer provenance

Original UDI-X code under BSD-3-Clause. Bind, unbind and the interrupt set-up follow
this project's udi_pl061.

The hardware facts are from the
[MCF5206 User's Manual Rev 1.0](https://sca.uwaterloo.ca/coldfire/5206um.pdf), chapter
13, for the general-purpose timer, and from the MCF5216 User's Manual, chapter 18, for
the PIT. The MCF5208 manual could not be obtained. That its PIT is the same block, and
what clock it has, is taken from Linux 6.17 (`arch/m68k/include/asm/mcfpit.h`,
`m520xsim.h`, `arch/m68k/coldfire/pit.c`), which was read for facts, as were
`hw/m68k/mcf5208.c`, `hw/m68k/mcf5206.c` and `hw/core/ptimer.c` of QEMU 8.2.2 to learn
what the models do. No code was taken from any of them.

## Supported

- `fsl,mcf5208-pit`: one programmable interrupt timer. `plat_clock_frequency` is the
  rate that it counts at with the prescaler at 0, half the system clock (83.3 MHz on
  the MCF5208 board).
- `fsl,mcf5206-timer`: one of the two general-purpose timers. `plat_clock_frequency`
  is the system clock.

Both names are ours, as no device tree describes these devices. Each needs an
interrupt.

A timer runs once or again and again, and can be read. The operations are in
[timer_gio.h](../common/timer/timer_gio.h), a draft that other timer drivers can
share. Periods go from 10 us, our limit, to 65536 * 32768 clocks (PIT, 25.8 s at 83.3
MHz) or 65536 * 4096 (MCF5206, 4.07 s at 66 MHz), and are exact to 1/65536 for all but
the shortest.

## Limitations

- The hardware cannot stop by itself. A timer that runs once is stopped by the
  driver, so one with a short period can expire more often. It is reported once.
- The number of expiries counts interrupts. If one is held up for longer than a
  period, an expiry is lost.
- The driver relies on the environment to deliver an interrupt before the
  completion of a register access that came after it. Otherwise an interrupt could
  be counted for the run after its own. UDI does not promise this order. The case
  of an interrupt that arrives during a START is untested, as register accesses are
  over at once in the test host.
- Capture, the output pin, the external clock and the free-running mode are not used.
- SUSPEND does nothing. If the timer loses its registers, START is needed.
- Binding stops the timer. Do not describe the one that the system itself uses.

Open question for `timer_gio.h`: one child for all timers of a device, as here, or
one for each, so that they can have different clients.

## Tests

`make check-qtest GROUP=mcf-timer`, QEMU 8.2.2, `mcf5208evb` and `an5206`. Its
[README](../../tests/qtest/mcf-timer/README.md) lists the checks and what the models do
differently.

Untested: real hardware.
