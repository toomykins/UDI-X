# drivers/udi_sunxi_rtc: provenance

`sxirtc.c` is new code (BSD 3-clause, the UDI-X port authors), written
for UDI from the register descriptions of the Allwinner A31 and H3 user
manuals (RTC chapter: LOSC_CTRL, RTC_YY_MM_DD, RTC_HH_MM_SS and the
*_ACC busy bits) and, for `allwinner,sun4i-a10-rtc`, of the A10 (User
Manual V1.50, 10.3.29 to 10.3.31).  These were read to confirm the register facts and the
base-year conventions; **no code was copied** from any of them:

| Source | Licence | Used for |
|---|---|---|
| OpenBSD `sys/dev/fdt/sxirtc.c` v1.9 (github.com/openbsd/src master) | ISC | field layout, leap bit 22, year mask 0x3f; OpenBSD's base year 2010 and its rule "year == base year means not set"; the A10's register offsets (YY_MM_DD 0x04, HH_MM_SS 0x08) and base year 2010 |
| NetBSD `sys/arch/arm/sunxi/sunxi_rtc.c` (trunk) | BSD 2-clause | LOSC_CTRL bit names; NetBSD's base year 2000 for sun6i |
| Linux `drivers/rtc/rtc-sun6i.c` (master) | GPL-2.0 | facts only: base year 1970 (range 1970..2033, "to match Allwinner's driver"), the busy-bit protocol (wait for ACC clear before writing, after HMS, after YMD; 50 ms) and the double read |
| QEMU v8.2.2 `hw/rtc/allwinner-rtc.c` | GPL-2.0+ | the oracle's behaviour: sun6i base-year 1970, ACC bits set on write and cleared by the next LOSC_CTRL read, weekday (wday + 6) % 7 (0 = Monday), registers loaded from the host clock at machine reset and **not counting** afterwards; sun4i base-year 2010 |

## Public test

`make check-qtest GROUP=sunxi-rtc` runs this driver against the model of QEMU 8.2.2.
Its [README](../../tests/qtest/sunxi-rtc/README.md) lists the checks and what the model
leaves out. The boards are `orangepi-pc` (sun6i layout) and `cubieboard` (sun4i
layout). The sun4i layout has not run on hardware.
