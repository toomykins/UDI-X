# i6300esb

The Intel 6300ESB watchdog through
[`udi_i6300esb`](../../../../drivers/udi_i6300esb/PROVENANCE.md) and the shared
watchdog client [`mk_wdt.h`](../../mapper/mk_wdt.h), on x86-64, RV64 and
AArch64.

`drive.py` receives QEMU's `WATCHDOG` events. For each expected expiry it
requires exactly one, not more than 2 ms before the timeout and less than
2 s after it. The guest reads the enable bit in the lock register behind the
driver's back.

The plain boot has three timers and the watchdog action `none`. Before UDI
starts, the test leaves one of them running in free-running mode, with its
output off and the fast tick.

* Each driver instance controls its own timer. The one that is already
  running is reported so, stopped, and started in watchdog mode with the
  output on and the slow tick.
* Timeouts from 1 ms to the longest are accepted and returned. Bad timeouts
  and operations are refused.
* The timer fires after 600 ms and after 1700 ms.
* It does not fire during 6.5 s of pings with a timeout of 4 s, and fires 4 s
  after the last ping.
* A new timeout applies while the timer runs. A stopped timer does not fire.
* A reset request fires at once. The other timer goes on.
* Suspend stops the timer and holds requests, resume starts a full count.
* Eight requests are held in order and two more get `UDI_STAT_BUSY`.
* Unbind with a running timer disables it: the client sends a stop first.
* A client that leaves without a stop gets the expiry.
* Unbind terminates eight held requests.

| Variant | |
|---|---|
| `reset` | One timer that resets the machine, for four boots. The first ends by an expiry, the second by a reset request and the third by QEMU's `system_reset`. Only the second and third boot may name the watchdog as the reason |
| `locked` | One timer is locked while it runs: no stop, no suspend, and it fires after unbind, although its output was off before the driver came. Another expires once and is locked while it is stopped, so that its next start fails |
| `unpatted` | The guest sends status requests instead of pings. It must report one failure and QEMU one expiry, which shows that the ping check can fail |

The device model raises no interrupts and the driver uses none.
