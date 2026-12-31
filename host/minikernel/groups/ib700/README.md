# ib700

The iBASE IB700 watchdog through
[`udi_ib700`](../../../../drivers/udi_ib700/PROVENANCE.md) and the shared
watchdog client [`mk_wdt.h`](../../mapper/mk_wdt.h). The device has two fixed
ports on the PC's ISA bus, so the group runs on x86-64 only.

Both ports are write-only, and the guest cannot see an expiry. QEMU's trace
shows them instead, with the time: `memory_region_ops_write` for each write to
the device, `watchdog_perform_action` for each expiry. `drive.py` has its own
copy of the card's timeout table and compares

* the writes of a step: port, value, size, number and order. The steps that
  wait for an expiry, ping or change a running timeout are judged by the
  expiries alone,
* each expiry: exactly one, not more than 2 ms before the timeout after the
  last start, and less than 1.9 s after it, as the next timeout is 2 s longer.

The plain boot has the watchdog action `none`. Before UDI starts, the test
starts the timer with 28 s.

* The driver binds without a write and reports a timer that may run. Suspend
  stops it, and resume does not start it.
* Timeouts are rounded up to steps of 2 s. All 15 values are written.
* Bad timeouts and operations are refused without a write.
* The timer fires after 2 s and after 4 s.
* It does not fire during 6.5 s of pings with a timeout of 4 s, and fires 4 s
  after the last ping.
* A new timeout applies while the timer runs. A stopped timer does not fire,
  and a ping does not start it.
* A reset request fires at once.
* Suspend stops the timer and holds requests, resume starts a full count.
* Eight requests are held in order and two more get `UDI_STAT_BUSY`.
* Unbind with a running timer stops it: the client sends a stop first.

| Variant | |
|---|---|
| `reset` | The watchdog resets the machine. Four boots: the first ends by an expiry, the second by a reset request, the third by QEMU's `system_reset` with a timer of 2 s running, which must not fire in the fourth |
| `left` | A client that leaves without a stop gets the expiry |
| `held` | Unbind terminates eight held requests |
| `unpatted` | The guest sends status requests instead of pings. It must report one failure and QEMU one expiry, which shows that the ping check can fail |

The device has no interrupt. A second one cannot be tested, as the ports are
fixed.
