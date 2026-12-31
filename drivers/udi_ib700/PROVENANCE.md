# udi_ib700

A driver for the watchdog timer of iBASE's IB700 single board computer and for
QEMU's `ib700`. It has been tested with QEMU only, never on hardware.

## Sources

The code is original. Its structure follows this project's `udi_i6300esb`. The
hardware facts come from

* the comment in Linux 6.17's `drivers/watchdog/ib700wdt.c`, which repeats the
  board's manual: a write to port 0x443 starts the timer, a write of any value
  to 0x441 stops it, the values 0 to 15 stand for 30 s down to 0 s in steps of
  2 s, and the intervals have a tolerance of 20 %,
* `hw/watchdog/wdt_ib700.c` in QEMU 9.2 for the behaviour of the emulated
  device: each write to 0x443 starts a full count, and a reset stops it.

No code was copied from either, both are GPL. The manual of the board was not
at hand.

## Bus

UDI 1.01 has no binding for ISA. The driver uses this project's convention,
described in [`groups/README.md`](../../host/minikernel/groups/README.md):
`pci_vendor_id` 0x5043 and `pci_device_id` 0x1B70. The device number is our
own, as the card has no PnP ID. Register set 0 is port 0x441, set 1 is port
0x443.

The ports are write-only. The driver cannot tell whether the card is there,
and it binds wherever the host declares one. A host must not declare it by
default: on another machine these ports may belong to something else.

## Interface

`udi_x_wdt` 0.91 (draft), without interface changes.

* Timeouts are 2 s to 30 s in steps of 2 s, rounded up. They are the nominal
  ones: a real card may fire after 80 % of the time, so a client should ping
  at half the timeout or earlier.
* `RESET_NOW` writes the value for 0 s. The acknowledgement says 2000 ms, the
  next value's time, as an upper limit, since the card's delay is not
  documented. After a `STOP` the timeout is these 2 s, so that a start
  without a timeout does not reset the machine at once.
* What the driver reports as running and as the timeout is what it has
  written. After an expiry that did not reset the machine it still says
  running. A ping then starts a new count.
* At bind the timer's state is unknown. The driver writes nothing and reports
  it as running with an unknown timeout (0). The interface then demands that
  the client pings or stops it, and either makes the state known. A ping
  starts it with 30 s.
* Suspend always stops the timer. Resume starts it again only if this driver
  had started it.
* Unbind leaves the watchdog as it is, as the interface demands. A client that
  wants it stopped sends `STOP` before it unbinds.
* The reason of the last reset and the time left cannot be read, so
  `CAP_BOOT_STATUS` and `CAP_TIME_LEFT` are missing.

Open question for `udi_x_wdt`: it has no way to say that a watchdog's state is
not known. "Running" is the safe answer, but a client that only pings then
starts a timer that may have been off.

## Tests

`make check-ib700` with QEMU 8.2.2 on x86-64, `-M pc -device ib700`, and
`-action watchdog=none` or `watchdog=reset`. See the
[test](../../host/minikernel/groups/ib700/README.md).

## Limits

* Timeouts of 2 s and 4 s were waited for. For the others the test only
  compares the value written.
* A write that fails is reported as `UDI_STAT_HW_PROBLEM`. The emulated bus
  never does this, so it is not part of the test. For one run each, a failed
  write, a refused mapping and a refused bus bind were forced by hand: the
  first was reported, the others failed the bind. After a refusal of either
  mapping the heap was as large as after a bind that failed at its start. It
  was not measured for a refused bus bind.
