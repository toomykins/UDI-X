# imx-wdt

[`udi_imx2_wdt`](../../../drivers/udi_imx2_wdt/PROVENANCE.md) on `imx25-pdk`, `kzm`
(i.MX31), `sabrelite` (i.MX6), `mcimx6ul-evk` and `mcimx7d-sabre`. QEMU reports
an expiry instead of resetting, except in one case, and it counts in virtual
time. The test reads the registers past the driver.

    make check-qtest GROUP=imx-wdt

On each chip, with all of its one to four watchdogs bound:

* Bind turns off the power-down counter and changes nothing else.
* Zero, too long timeouts, `STOP` and an unknown operation are refused.
* A timeout that was set before `START` is rounded up and used. Pinged every
  1.5 s, the watchdog does not expire. It does after the last ping, not before
  its timeout and at most 5.3 ms after it.
* `SUSPEND` is refused while the timer counts. Otherwise it holds requests, and
  `RESUME` answers them.
* Unbind returns eight waiting requests, and leaves a running watchdog running.

The other cases run on `sabrelite`:

| Case | |
|---|---|
| `timeouts` | Six timeouts from 1 to 128 s, with a machine reset after each |
| `firmware` | A watchdog that already runs, and the causes of the last reset. Three of the four causes are injected |
| `writes` | The register writes of `START`, `PING`, `SET_TIMEOUT` and `RESET_NOW`, from the model's trace |
| `pin` | `RESET_NOW` if the firmware has chosen the external pin |
| `reset` | An expiry after unbind, and `RESET_NOW`, reset the machine |
| `broken` | Writes that do not take, also those of `RESET_NOW`, and registers that read as ones |

`make check-qtest-faults GROUP=imx-wdt` forgets the pings, asks for another
timeout or leaves out the situation under test, and must fail.

The model stops for good if the timeout of a running watchdog is changed. The
test checks that the driver writes what a chip needs and that it reports the
failure. So an expiry after such a change is not shown.

Not checked: the interrupt before an expiry, which the driver leaves off, the
effect of the external pin, and the power-down counter, which the model does not
have.
