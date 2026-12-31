# drivers/udi_sunxi_wdt: provenance

`sxiwdt.c` is new code (BSD 3-clause, the UDI-X port authors), written
for UDI from the watchdog register descriptions of the Allwinner A31 and
H3 user manuals (WDOG0_IRQ_EN/IRQ_STA/CTRL/CFG/MODE, the 0xA57 restart
key, the interval table) and, for `allwinner,sun4i-a10-wdt`, of the A10
(User Manual V1.50, 10.3.24 and 10.3.25: WDOG_CTRL_REG, WDOG_MODE_REG).
These were read to confirm the register facts;
**no code was copied** from any of them:

| Source | Licence | Used for |
|---|---|---|
| OpenBSD `sys/dev/fdt/sxidog.c` (github.com/openbsd/src master) | ISC | register offsets of both layouts, key (0xA57 << 1), interval encoding (period > 6: 6 + (period - 5) / 2), using the watchdog for system reset |
| NetBSD `sys/arch/arm/sunxi/sunxi_wdt.c` (trunk) | BSD 2-clause | the same, cross-check |
| Linux `drivers/watchdog/sunxi_wdt.c` | GPL-2.0 | facts only: the 0.5 s .. 16 s table, the restart sequence (CFG = system reset, lowest interval, enable, reload) |
| QEMU v8.2.2 `hw/watchdog/allwinner-wdt.c` | GPL-2.0+ | the oracle's behaviour: a 2 Hz ptimer reloaded on an enable rising edge or a keyed restart; expiry with MODE.EN and CFG bit 0 calls watchdog_perform_action(); IRQ_EN/IRQ_STA are plain registers and the interrupt is not wired. sun4i: MODE bits 0 and 1 must both be set for an action, no key is needed, and offsets other than 0 and 4 are guest errors |

## Public test

`make check-qtest GROUP=sunxi-wdt` runs this driver against the model of QEMU 8.2.2.
Its [README](../../tests/qtest/sunxi-wdt/README.md) lists the checks and what the model
leaves out. The boards are `orangepi-pc` (sun6i layout) and `cubieboard` (sun4i
layout). The sun4i layout has not run on hardware, and SUSPEND/RESUME is not
tested with it.
