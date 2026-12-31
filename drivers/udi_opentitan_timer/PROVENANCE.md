# udi_opentitan_timer provenance

Original code for this port (BSD-3-Clause): OpenTitan's `rv_timer` as a `udi_gio`
provider with the operations of `drivers/common/timer/timer_gio.h`. The structure is
that of this project's `drivers/udi_bcm2835_systimer`, and the conversion of times
that of `drivers/udi_integrator_timer`. The bus side is `drivers/common/platform`.

## Sources

- OpenTitan's register description `rv_timer.hjson` and its RTL (`timer_core.sv`,
  Apache-2.0): registers, prescaler and step, and that the interrupt lasts for as
  long as the counter is at or past the compare value. No code was taken.
- QEMU's `hw/timer/ibex_timer.c`, read for the register layout that it has and what
  it leaves out. No code was taken from it.

## What the platform has to provide

- Register set 0, at least 0x120 bytes, 32-bit accesses.
- `plat_clock_frequency`: the timer's input clock, 10 kHz to 1 GHz. The driver sets
  the prescaler for ticks of 1 us, or as close to that as it gets from below.
- Interrupt 0.
- `compatible` `lowrisc,rv-timer`. This is not an official binding: operating
  systems describe this device as `riscv,machine-timer`, because it gives the hart
  its timer interrupt. Do not give it to this driver if the OS uses it for that.

## Limits

- The registers are laid out as in QEMU 8.2: the interrupt registers at 0x114 to
  0x11c, after the counter. Newer hardware has them at 0x100, before it. The probe
  refuses that before it writes anything, because the register at 0x100 has no step.
  So it also refuses a timer whose step was set to 0, which does not count.
- One hart and one comparator.
- Periods up to 2^31 - 1 ticks. The tick is also the precision of an expiry.
- Unbind stops the timer and puts CTRL and CFG0 back to what they were. The
  counter's value is not restored.
- Nothing is saved for a suspend.

## Public test

`make check-qtest GROUP=ibex` runs this driver on QEMU 8.2's `opentitan`. See its
[README](../../tests/qtest/ibex/README.md).

The driver has not run on real hardware or on OpenTitan's own simulation.
