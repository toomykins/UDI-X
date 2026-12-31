# udi_nrf51_timer provenance

Original code for this port (BSD-3-Clause): the TIMER of Nordic's nRF51, as a front end
of the shared [`timer_core.c`](../common/timer/timer_core.h). It offers the operations of
[`timer_gio.h`](../common/timer/timer_gio.h).

## Sources

- Nordic, "nRF51 Series Reference Manual" v3.0, chapter 18: registers, tasks and events,
  the prescaler, and that the counter is only seen through a capture.
- Nordic, "nRF51822 Product Specification" v3.1, table 12: the width of each timer.
- Zephyr's `nrf51822.dtsi` and its binding `nordic,nrf-timer`: the name. No code was taken
  from Zephyr.
- QEMU's `hw/timer/nrf51_timer.c`, read for what the model leaves out. No code was taken
  from it.

## What the platform has to provide

- Register set 0, at least 0x548 bytes, 32-bit accesses, and interrupt 0.
- `plat_clock_frequency` may be absent. The timer always counts the chip's 16 MHz, and
  another value is refused.

## Behaviour

- CC[0] holds the period and CC[1] is for reading the counter. The hardware itself
  clears the counter at the end of a period, or stops it.
- A stopped timer is also shut down, which saves power.
- A bind runs the counter for 4.2 ms, in which the CPU waits. That tells whether there is a
  clock, and how wide the counter is.

## Limits

- Only a counter of 32 bits is accepted. On the nRF51822 that is TIMER0. TIMER1 and
  TIMER2 have 16 bits there, and the driver refuses them, because `timer_core.c` counts on
  32. The timers of QEMU's model all have 32 bits.
- No counter mode, and no use of CC[2] and CC[3].

## Public test

`make check-qtest GROUP=nrf51` runs this driver on QEMU's `microbit`. See its
[README](../../tests/qtest/nrf51/README.md).

The driver has not run on real hardware.
