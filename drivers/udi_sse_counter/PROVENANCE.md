# udi_sse_counter provenance

Original code for this port (BSD-3-Clause): the system counter of Arm's SSE-300 and SSE-123
subsystems, as a `udi_gio` child with the operations of
[`sse_counter_gio.h`](sse_counter_gio.h) (0.9 draft). The frame of the driver is that of this
project's `drivers/udi_bcm2835_thermal`.

## Sources

QEMU's `hw/timer/sse-counter.c` and `hw/arm/armsse.c`, read for the registers and for how
the subsystem is wired. No code was taken from them. Arm's reference manuals of the
subsystems were not at hand, and nothing here has been compared with them.

The name `arm,sse-counter` is ours. No binding was found.

## What the platform has to provide

- Register set 0: the control frame, 4 KiB, 32-bit accesses. On Arm's boards only secure
  software can reach it. The status frame, with nothing but the count, is not used.
- `plat_clock_frequency`: the rate of the counter without a scale, 100 kHz or more.

## Behaviour

- The bind starts the counter if it is off, and otherwise changes nothing. It fails if the
  count does not move within 20 us. So no scale may bring the rate below 100 kHz.
- Unbind leaves the counter running, because the system timers and maybe the operating
  system live by it. There is no operation to stop it.
- A new scale needs the counter to be off for a moment. The driver turns it on again
  in the same transaction.

## Open question

A counter that other devices depend on would be a service of the platform, not a child of
its own. UDI has no metalanguage for that. `udi_gio` with operations of this driver is a
stopgap, and its version is a draft.

## Limits

- The selection between two clocks, with a scale for each, is not used, nor is
  halt-on-debug.
- Nothing is saved for a suspend.

## Tests

`make check-qtest GROUP=cmsdk` with QEMU 8.2.2: `sse-counter` on `mps3-an547`, together with a
timer that depends on it. See the [test](../../tests/qtest/cmsdk/README.md).

The driver has not run on real hardware.
