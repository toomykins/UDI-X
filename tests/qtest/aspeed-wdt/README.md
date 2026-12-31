# aspeed-wdt

[`udi_aspeed_wdt`](../../../drivers/udi_aspeed_wdt/PROVENANCE.md) on `palmetto-bmc`
(AST2400), `ast2500-evb`, `ast2600-evb` and `ast1030-evb`. QEMU reports an
expiry instead of resetting, except in one case, and it counts in virtual time.
The test reads the registers past the driver.

    make check-qtest GROUP=aspeed-wdt

On each chip, with all of its two to four watchdogs bound:

* `SET_TIMEOUT` before the first `START` starts nothing. On the AST2400 it selects
  the 1 MHz clock, and `START` without a timeout takes the longest one.
* Every watchdog expires after its own timeout, 1 to 2750 ms, not before it and
  at most 5.3 ms after it. The others stay stopped.
* Zero, too long timeouts and an unknown operation are refused.
* Pinged every 1.5 s, a watchdog of 2 s does not expire. It does 2 s after the
  last ping.
* `SET_TIMEOUT` works on a running and on a stopped watchdog, `STOP` prevents the
  expiry, and `RESET_NOW` expires after 1 ms.
* `SUSPEND` stops a running watchdog and holds requests. `RESUME` starts it again,
  also if the registers were lost.
* Unbind returns eight waiting requests, and leaves a running watchdog running.

| Case | |
|---|---|
| `long` | The longest timeout, 4294967 ms |
| `firmware` | The AST2400 has started a watchdog with its bus clock, and another without a reset. The driver leaves them alone, pings them and takes them over |
| `reset` | An expiry after unbind resets the machine. The driver binds again |
| `broken` | Writes that do not take, a watchdog that switches itself off, and registers that read as ones |

`make check-qtest-faults GROUP=aspeed-wdt` forgets the pings, switches the clock,
shortens the timeout or leaves out the situation under test, and must fail.

Not modelled by QEMU, so not checked: the interrupt before an expiry, the
external pin, the reset modes, the second flash and the running count.
