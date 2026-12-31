# udi_sse_timer provenance

Original code for this port (BSD-3-Clause): the system timer of Arm's SSE-300 and SSE-123
subsystems, as a `udi_gio` child with the operations of
[`timer_gio.h`](../common/timer/timer_gio.h) (0.9 draft). Only the registers are here. The
rest is this project's [`timer_core.c`](../common/timer/timer_core.h).

## Sources

QEMU's `hw/timer/sse-timer.c` and `hw/arm/armsse.c`, read for the registers and for how
the subsystem is wired. No code was taken from them. Arm's reference manuals of the
subsystems were not at hand, and nothing here has been compared with them.

The name `arm,sse-timer` is ours. No binding was found.

## What the platform has to provide

- Register set 0, 4 KiB, 32-bit accesses, and one interrupt.
- `plat_clock_frequency`: the rate of the system counter, 1 MHz to 1 GHz.
- The counter has to run. Firmware or [`udi_sse_counter`](../udi_sse_counter/PROVENANCE.md)
  starts it. If it stands still, the bind fails with "the timer has no clock", and somebody
  has to try again later: UDI has no dependency between two devices of a bus.

## Behaviour

- The timer runs with the automatic increment: after an expiry the hardware adds the
  period itself. So the period is at most 2^32 - 1 ticks, 134 s at 32 MHz.
- The bind checks the ID registers (part 0x0B7) and that the automatic increment exists
  before it writes anything. Do not describe a timer that the system itself uses.
- For a single run the driver stops the timer after the first expiry.

## Limits

- Who sets the counter or its scale moves the expiries. The driver goes on to reckon with
  `plat_clock_frequency`.
- `CVAL`, with 64 bits, would allow longer single runs. It is not used.
- An expiry is lost if its interrupt is held up for longer than a period.
- `SUSPEND` does nothing. If the timer loses its registers, START is needed.

## Tests

`make check-qtest GROUP=cmsdk` with QEMU 8.2.2: `sse-timer` on `mps3-an547`. See the
[test](../../tests/qtest/cmsdk/README.md).

The driver has not run on real hardware.
