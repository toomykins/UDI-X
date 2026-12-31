# udi_i6300esb

A driver for the watchdog timer of the Intel 6300ESB I/O controller hub
(PCI ID 8086:25ab, device 29 function 4) and for QEMU's `i6300esb`.

## Sources

The code is original. The hardware facts come from chapter 16 of the *Intel
6300ESB I/O Controller Hub Datasheet*, order number 300641-004US, November
2007: the registers, the unlocking sequence, the two stages, the prescaler
and the advice to reload the timer before disabling it.

`hw/watchdog/wdt_i6300esb.c` in QEMU 9.2 was read for the behaviour of the
emulated device. Its preload registers read as zero, its first stage raises
no interrupt, and an expiry that does not reset the machine resets the
timer's own registers. Linux's `i6300esb.c` was read to compare the register
use. No code was copied from either, both are GPL.

## Interface

`udi_x_wdt` 0.91 (draft), without interface changes.

* Timeouts are 1 ms to 2061582 ms, about 34 minutes, in steps of 1 ms. A
  tick is 0.98304 ms. The driver rounds up and gives each of the timer's two
  stages half. The interrupt between them is off, as the interface has no
  warning before the reset.
* The counter also counts its zero. The driver does not subtract this from
  the preload values, so by the datasheet a reset comes up to 2 ms late.
  QEMU has no such extra tick.
* Unbind leaves the watchdog as it is, as the interface demands. A client
  that wants it stopped sends `STOP` before it unbinds. The minikernel's
  client does so unless the test asks it not to.
* At bind the driver reports a timer that is already running. If the lock bit
  is set, it does not offer `STOP` and refuses to suspend while the timer
  runs.
* The timeout bit survives the reset. The driver reads it at bind, reports
  `UDI_X_WDT_BOOT_WATCHDOG` and clears it for the next boot. After an expiry
  that did not reset the machine, a new bind reports the same.
* A start succeeds if the enable bit reads back as set. A timeout of a few
  milliseconds can be over by then, so a set timeout bit also counts. Each
  start clears that bit first.

Open questions for `udi_x_wdt`:

* There is no value for "not caused by this watchdog", which is all that a
  clear timeout bit can say. The driver then reports `UNKNOWN` and leaves out
  `CAP_BOOT_STATUS`.
* `START` with the timeout 0 keeps the one in effect. If that is not known,
  the driver sets the longest one.

## Tests

`make check-i6300esb`, `make check-i6300esb-rv64` and
`make check-i6300esb-arm64` with QEMU 8.2.2, `-device i6300esb`, and
`-action watchdog=none` or `watchdog=reset`. See the
[test](../../host/minikernel/groups/i6300esb/README.md).

## Limits

* Never run on a real 6300ESB. There the timer only drives the pin
  WDT_TOUT#. A reset needs a board that connects it, and the pin is shared
  with GPIO 32. The driver cannot detect either.
* The driver compares the preload registers with what it wrote, unless they
  read as zero as in QEMU. So that comparison has not run. The tests time
  expiries of up to 4 s. A timeout of 140 s was timed by hand, on x86-64 and
  RV64 with `-icount shift=6,sleep=off`: 140023 and 140002 ms by the guest's
  clock. Longer ones are accepted but were not waited for.
* The refusal of a function that reads as all ones has not run.
