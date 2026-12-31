# udi_aspeed_wdt

A driver for the watchdog timers in ASPEED's baseboard management controllers
AST2400, AST2500 and AST2600. The AST1030 has the AST2600's timers, and the
driver was tested on QEMU's model of it.

## Sources

The code is original. ASPEED's datasheets are not public. The hardware facts
come from these files, which were read for the register layout, the magic
restart value, the control bits and the clocks of each chip. No code was
copied from them.

| Source | Licence |
|---|---|
| Linux 6.17 `drivers/watchdog/aspeed_wdt.c` | GPL |
| Linux 6.17 device tree binding `watchdog/aspeed,ast2400-wdt.yaml` | GPL or BSD-2-Clause |
| U-Boot `arch/arm/include/asm/arch-aspeed/wdt.h` | GPL |
| QEMU 9.2 `hw/watchdog/wdt_aspeed.c`, for the behaviour of the model | GPL |

## Interface

`udi_x_wdt` 0.91 (draft), without interface changes. The driver binds to the
platform nodes `aspeed,ast2400-wdt`, `aspeed,ast2500-wdt` and
`aspeed,ast2600-wdt`. A chip has two to four of them, each an instance.

* Timeouts are 1 ms to 4294967 ms, about 71 minutes, in steps of 1 ms.
* The AST2400 starts with its bus clock. The driver switches it to 1 MHz at
  the first `START` or `SET_TIMEOUT`. Until then it reports the timeout as not
  known (0).
* A watchdog that already runs at bind is reported and left alone. `RESUME`
  restores it as it was.
* `START` resets the whole chip. If the firmware has set up another reset mode,
  a pulse on the external pin or a boot from the second flash, the driver keeps
  that. `RESET_NOW` boots from the first flash.
* Unbind leaves the watchdog as it is, as the interface demands.
* No interrupt is used. The AST2500 and later can raise one before the expiry,
  but `udi_x_wdt` has no such warning.

Open questions:

* The binding's properties for the reset mode, reset mask, external pin and
  second flash (`aspeed,reset-type` and others) are not among the attributes of
  `udi_x_platform.h`. A board whose firmware does not set the registers gets
  a reset of the whole chip.
* The reason of the last reset is in the system control unit, another node. So
  `boot_status` is always `UNKNOWN`.
* `START` with the timeout 0 keeps the one in effect. If that is not known,
  the driver sets the longest one.

## Tests

`make check-qtest GROUP=aspeed-wdt` with QEMU 8.2.2 on the machines
`palmetto-bmc`, `ast2500-evb`, `ast2600-evb` and `ast1030-evb`. See the
[test](../../tests/qtest/aspeed-wdt/README.md).

## Limits

* Never run on a real chip.
* There is no device tree binding for the AST1030. The test describes its
  timers as `aspeed,ast2600-wdt`.
* The first register seems to be the running count. In QEMU it does not
  move, so the driver does not offer the time left.
