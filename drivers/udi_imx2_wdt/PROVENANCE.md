# udi_imx2_wdt

A driver for the watchdog of NXP's (Freescale's) i.MX25, i.MX31, i.MX6, i.MX6UL
and i.MX7. QEMU calls it `imx2.wdt`, Linux `imx2_wdt`.

## Sources

The code is original. NXP's reference manuals need a registration and were not
read. The hardware facts come from these files. No code was copied from them.

| Source | Licence | Used for |
|---|---|---|
| FreeBSD `sys/arm/freescale/imx/imx_wdogreg.h`, `imx_wdog.c` | BSD-2-Clause | registers, bits, reset causes, external reset |
| OpenBSD `sys/dev/fdt/imxdog.c` | ISC | service sequence, reset |
| Linux 6.17 `drivers/watchdog/imx2_wdt.c` and its device tree binding | GPL | write-once bits, power-down counter, erratum ERR004346, chip names |
| QEMU 9.2 `hw/watchdog/wdt_imx2.c` | GPL | behaviour of the model |

## Interface

`udi_x_wdt` 0.91 (draft), without interface changes.

* Timeouts are 1 to 128 seconds in steps of half a second. The chip can also
  count half a second. This is the value after a reset, and QEMU resets at once
  if the timer is started with it.
* There is no `STOP`: once started, the timer runs until the chip is reset.
* `SUSPEND` fails with `UDI_STAT_NOT_SUPPORTED` while the timer counts. The
  chip can halt it in low-power modes (bit WDZST), but the driver cannot tell
  whether the system will enter one, and by Linux the i.MX7 does not do so.
* `SET_TIMEOUT` before `START` changes no register, because the first write to
  the control register fixes some of its bits.
* `RESET_NOW` asks for a software reset, or pulls the pin WDOG_B if the firmware
  has set the bit that lets an expiry do so. The timer follows with its
  shortest timeout. If the timer does not take this, the driver tries both and
  then fails with `UDI_STAT_HW_PROBLEM`, as nothing promises a reset.
* At bind the driver turns off the counter that pulls WDOG_B 16 seconds after a
  reset. It reports a watchdog that already runs, and the reason of the last
  reset.
* Unbind leaves the watchdog as it is, as the interface demands.
* No interrupt is used. The chip can raise one before the expiry, but
  `udi_x_wdt` has no such warning.

Open questions:

* The device tree property `fsl,ext-reset-output` is not among the attributes
  of `udi_x_platform.h`, so the driver relies on the firmware's setting.
* Refusing `SUSPEND` can keep a system awake. It needs a client that knows the
  platform's sleep states, or an attribute for them.

## Tests

`make check-qtest GROUP=imx-wdt` with QEMU 8.2.2 on the machines `imx25-pdk`,
`kzm`, `sabrelite`, `mcimx6ul-evk` and `mcimx7d-sabre`. See the
[test](../../tests/qtest/imx-wdt/README.md).

## Limits

* Never run on a real chip.
* QEMU clears the enable bit if the control register is written while the timer
  runs. There a new timeout for a running watchdog fails with
  `UDI_STAT_HW_PROBLEM`, and the watchdog is off until the machine is reset.
  By the BSD and Linux drivers, which do the same, a chip takes the new timeout.
  The test only compares the register writes.
* The other i.MX chips have the same block. They are not matched as nothing was
  tested on them. The Layerscape chips have it with big-endian registers, which
  the driver does not support.
