# udi_integrator_timer

The three counter/timers of the Arm Integrator/CP (`arm,integrator-cp-timer`), an instance
for each.

## Sources

The code is original. The hardware facts come from

* QEMU 8.2.2's `hw/timer/arm_timer.c`, and Linux 6.17's `timer-sp.h` and
  `timer-integrator-ap.c`, for the registers,
* Linux 6.17's `integratorcp.dts`, for the name, the interrupts and the clocks.

Arm's manuals of the board and of the SP804, whose counters have the same registers, were
not at hand.

No Linux or QEMU code was copied.

## Interface

A `udi_gio` child with the operations in
[`../common/timer/timer_gio.h`](../common/timer/timer_gio.h), a draft of version 0.9 that
came with the Coldfire timers. An expiry is an event.
[`../common/gio/gio_events.c`](../common/gio/gio_events.h) handles the events of a single
child, with the shared `gio_children.c` below it.

Open question: these are general timers, and an operating system would rather have them as
its clock. UDI has no metalanguage for either.

## Behaviour

* 32 bits, no prescaler, and the clock from the node: periods from 10 us to
  2^32 - 1 clocks, 107 s at 40 MHz.
* A timer that runs once is stopped by the hardware.
* Interrupts that the client is too slow for become one event. READ has the whole count,
  except that two expiries without an interrupt between them count as one.
* Bind and unbind stop the timer. Without an interrupt or a clock the driver does not bind.
* There is no identification register. The bind writes a pattern to the load register.

## Tests

`make check-qtest GROUP=integrator-timer` with QEMU 8.2.2: `integratorcp`. See the
[test](../../tests/qtest/integrator-timer/README.md).

## Limits

* Never run on hardware, and not checked against Arm's documents.
* The SP804 has two such counters behind one interrupt and with an identification. It is
  not matched.
