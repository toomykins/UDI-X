# udi_cmsdk_timer provenance

Original code for this port (BSD-3-Clause): the APB timer and the APB dual timer of Arm's
Cortex-M System Design Kit (CMSDK), as `udi_gio` children with the operations of
[`timer_gio.h`](../common/timer/timer_gio.h) (0.9 draft). Only the registers are here. The
rest is this project's [`timer_core.c`](../common/timer/timer_core.h).

## Sources

- QEMU's `hw/timer/cmsdk-apb-timer.c`, `hw/timer/cmsdk-apb-dualtimer.c` and
  `hw/arm/mps2*.c`, read for the registers and for how the boards are wired.
- This project's `drivers/udi_sp804`, a relative of the dual timer.
- Zephyr's bindings and board descriptions, for the names `arm,cmsdk-timer` and
  `arm,cmsdk-dtimer`. Linux's `mps2.dtsi`, for `arm,mps2-timer`.

The manual, ARM DDI 0479, could not be downloaded. Nothing here has been compared with
it. No code was taken from QEMU, Zephyr or Linux.

## What the platform has to provide

- Register set 0, 4 KiB, 32-bit accesses, and one interrupt. That of a dual timer is the
  combined one.
- `plat_clock_frequency`: the rate of the timer's clock, 1 MHz to 1 GHz.

| Device | Timers | Prescaler | Longest period at 25 MHz |
|---|---|---|---|
| APB timer | 1 | none | 171 s |
| APB dual timer | 2 | 1, 16, 256 | 12 hours |

## Behaviour

- The bind checks the ID registers (parts 0x822 and 0x823) before it writes anything. Then
  it stops the timer, tests a register and lets the counter run for 20 us. Do not
  describe a timer that the system itself uses.
- Both counters stay at 0 for one tick before they start again, so the reload value is one
  less than the period.
- The APB timer has no mode for a single run. The driver stops it after the first expiry.

## Limits

- Timers with a clock below 1 MHz, like the 32 kHz one of SSE subsystems, are refused. That is
  a limit of `timer_core.c`.
- The external input of the APB timer, as clock or as gate, is not used.
- An expiry is lost if its interrupt is held up for longer than a period.
- `SUSPEND` does nothing. If the timer loses its registers, START is needed.

## Tests

`make check-qtest GROUP=cmsdk` with QEMU 8.2.2: `cmsdk-apb-timer` and `cmsdk-apb-dualtimer` on
`mps2-an385` and `mps2-an505`. See the [test](../../tests/qtest/cmsdk/README.md).

The driver has not run on real hardware.
