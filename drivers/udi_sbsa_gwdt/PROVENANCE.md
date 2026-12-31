# udi_sbsa_gwdt

A driver for the Generic Watchdog of Arm's Server Base System Architecture
(SBSA), which many Arm servers have.

## Sources

The code is original. The hardware facts come from these files. No code was
copied from them.

| Source | Licence | Used for |
|---|---|---|
| Arm DEN0029B, Server Base System Architecture 5.0, appendix A | Arm's document licence | registers, refreshes, both signals, revision 1, state after a reset |
| Linux 6.17 device tree binding `watchdog/arm,sbsa-gwdt.yaml` | GPL or BSD-2-Clause | name, order of the frames |
| Linux 6.17 `drivers/watchdog/sbsa_gwdt.c` | GPL | the revision field, half of the timeout as the offset |
| QEMU 9.2 `hw/watchdog/sbsa_gwdt.c`, `hw/arm/sbsa-ref.c` | GPL | behaviour of the model, addresses |

## Interface

`udi_x_wdt` 0.91 (draft), without interface changes. The driver binds to the
platform node `arm,sbsa-gwdt`. Register set 0 is the control frame and register
set 1 the refresh frame.

* The watchdog counts an offset twice. After the first time it raises the
  signal WS0, an interrupt, and after the second WS1, which resets the system.
  The timeout of the interface is the time to WS1.
* WS0 is not used. `udi_x_wdt` has no warning, and only a refresh takes the
  signal away, so a handler would have to restart the count.
* Timeouts have steps of 1 ms. The longest one depends on the rate of the system
  counter. With an offset of 48 bits (revision 1) it is 49.7 days at up to
  131 MHz, and 6.5 days at 1 GHz. With one of 32 bits (revision 0) it is 137 s at
  62.5 MHz, and 8.5 s at 1 GHz.
* `START` without a timeout, when none was ever set, takes a minute, or the
  longest timeout if that is shorter. A power-on does not clear the offset
  register (DEN0029B, A.2 and A.4.1), so the timeout of a watchdog that is off at
  bind is reported as not known.
* A running watchdog gets a new timeout without being stopped. Each write starts
  a count, so the upper half of the offset is at its largest while the lower
  half changes.
* A watchdog that already runs at bind is reported and left alone.
* The watchdog keeps its state through the reset that it causes. If WS1 is set at
  bind, `boot_status` is `WATCHDOG`, else `UNKNOWN`. Such a watchdog is still
  enabled but does not count. `SET_TIMEOUT` stops it. `START` and `PING` start it
  again.
* Unbind leaves the watchdog as it is, as the interface demands.

Open questions:

* The driver needs the rate of the system counter, which a CPU reads from
  CNTFRQ_EL0. The device tree node has no clock, so the platform bus has to put
  this rate into `plat_clock_frequency`. The driver does not bind without it.
* The time left is not offered. It is the difference to the system counter, which
  a UDI driver cannot read.
* A platform may route WS1 to its firmware as an interrupt. Then a reset, also
  that of `RESET_NOW`, depends on the firmware.

## Tests

`make check-qtest GROUP=sbsa-ref` with QEMU 8.2.2 on the machine `sbsa-ref`. See
the [test](../../tests/qtest/sbsa-ref/README.md).

## Limits

* Never run on a real chip.
* QEMU's model has revision 1. Revision 0 was tested by changing what the driver
  reads from the identification register.
* ACPI describes this watchdog in the table GTDT and not as a device, so an ACPI
  platform bus has to make up the node.
* Linux delays the refreshes of a MediaTek chip which ignores one that comes in
  the instant of WS0. This driver does not know about it.
* The machine's other device of this kind, the power control register `sbsa-ec`,
  has no driver. It is in secure memory, which only firmware reaches.
