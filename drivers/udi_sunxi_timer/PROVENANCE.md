# udi_sunxi_timer

A driver for the timers of Allwinner's processors: the A10 and the R40
(`allwinner,sun4i-a10-timer`), and the A23 and H3 (`allwinner,sun8i-a23-timer`).

## Sources

The code is original. Its frame, from bind to unbind, follows `udi_pl061`, by the same
authors. The hardware facts come from

* "A10 User Manual", Allwinner, V1.50, chapter "Timer Controller",
* "R40 User Manual", Allwinner, V1.0, chapter "Timer",
* "Allwinner H3 Datasheet", V1.2, chapter "Timer",
* the device trees of Linux, for the names, register sizes and interrupts,
* QEMU 8.2.2's `allwinner-a10-pit.c` and the three boards, for what the model does.

No Linux or QEMU code was copied.

## Interface

One `udi_gio` child for all timers, with the operations in
[`../common/timer/timer_gio.h`](../common/timer/timer_gio.h), a draft of version 0.9.

| Compatible | Timers of the client | In the manual |
|---|---|---|
| `allwinner,sun4i-a10-timer` | 0 to 4 | 0, 1, 2, 4, 5 |
| `allwinner,sun8i-a23-timer` | 0, 1 | 0, 1 |

Open question: whether timers deserve their own metalanguage. One child stands for all
of them, so two clients cannot share a device without a multiplexer.

## Behaviour

* The clock is the 24 MHz crystal. A period is 10 us to 22906 s. The driver takes the
  smallest prescaler with which it fits, as that rounds least.
* Each request is one PIO transaction in the scratch space of its control block.
* Each timer has its own interrupt line, which it may share. The preprocessing clears only
  the flag of its timer. If a timer expires while its last interrupt is still on the way to
  the region, the preprocessing turns its interrupt off and leaves the flag. The bridge arms
  it again, so one more expiry is counted late, and any after that are missed.
* A START waits 11 us between stopping the timer and starting it, as the manual asks for
  two ticks.
* Bind and unbind stop the offered timers and turn off the interrupts of all timers of the
  model. The A10's watchdog has bit 8 in the same register, which is kept.
* The count of expiries needs an environment that delivers interrupts and the completions of
  register accesses to the region in the order in which they happened. This one does.

## Limits

* Never run on hardware.
* Timer 3 of the A10 and R40 is not offered. It has only the 32 kHz clock, and its
  counter cannot be read. QEMU treats it like the others.
* Not offered: the 32 kHz and PLL clocks, the 64-bit counter, the AVS counters and the
  watchdog, which is `udi_sunxi_wdt`'s.
* The driver must not bind to a timer that the operating system uses as its own.
* Not tested: a client that keeps an event, a second client, which is refused, and a
  platform bus that refuses the bind or an interrupt.

The test is [`tests/qtest/sunxi-misc`](../../tests/qtest/sunxi-misc/README.md).
