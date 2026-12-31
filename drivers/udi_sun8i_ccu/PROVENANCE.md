# udi_sun8i_ccu (shortname h3ccu) provenance

- `h3ccu.c`: original code for this port (BSD 3-clause, UDI-X port
  authors), written for the udi_x_clk / udi_x_reset 0.9 drafts
  (meta/clk, meta/reset).  Rate formulas from the
  Allwinner H3 datasheet register descriptions (PLL_CPUX/PLL_PERIPH0
  N/K/M/P fields and the PERIPH0 "/2", CPUX_AXI, AHB1_APB1 with the
  AHB1 pre-divider and the APB1 {2, 2, 4, 8} ratio, APB2 N/M, AHB2
  source, SDMMCn_CLK_REG source/N/M/gate), as also implemented in the
  BSD drivers named below.  The SD/MMC set-rate search (round down,
  parents hosc and PLL_PERIPH0, first best wins) is this driver's own.
  The rate formulas of the R40 and the A10 are from their user manuals
  (below).
- `h3ccu_tables.h`: the gate and reset tables (register, bit, parent)
  ported from NetBSD `sys/arch/arm/sunxi/sun8i_h3_ccu.c` revision 1.18
  (2021/04/24, Jared McNeill and Emmanuel Vadot, BSD 2-clause; header
  kept in the file), fetched from github.com/NetBSD/src trunk on
  2026-12-15.  Cross-checked against OpenBSD `sys/dev/fdt/sxiccmu_clocks.h`
  (public domain) and the clock/reset numbers of Linux
  `include/dt-bindings/{clock,reset}/sun8i-h3-ccu.h` (numbers only; no
  Linux code was used).  Deliberate differences from NetBSD:
  - CLK_BUS_THS's parent is APB1 (the H3 datasheet places
    BUS_CLK_GATING_REG2 on APB1, as OpenBSD and Linux do); NetBSD says
    APB2.
  - RST_MBUS (4) and RST_BUS_DRAM (11) are known but refused
    (UDI_STAT_NOT_SUPPORTED): asserting either stops the memory system.
  - Only gates, resets and the clocks this driver models are listed;
    the display, audio, CSI, CE and SPI module clocks are absent
    (requests for them answer NOT_SUPPORTED).
  - The CCU's two inputs get the provider-private numbers 253 (hosc)
    and 254 (losc), as OpenBSD's sxiccmu numbers them.
- `r40ccu_tables.h`: written from the Allwinner R40 User Manual V1.0
  (2016), sections 3.3.3 and 3.3.4; numbers from the binding headers
  `sun8i-r40-ccu.h`.  Checked against OpenBSD's `sxiccmu_clocks.h`
  (public domain, a subset) and the register and bit facts of Linux
  6.17's `ccu-sun8i-r40.c`: no difference in the entries listed.
  - The manual gives the double rate of PLL_PERIPH0/1 as the source of
    the SD/MMC clocks, and so do OpenBSD's tables.  Linux takes the
    single rate.  The driver follows the manual, which also is the safe
    side: if it is wrong, cards run at half the rate asked for.
  - CAN's gate and reset are left out: the manual calls the bits
    reserved.  DRAM, MBUS and BUS_DRAM resets are refused as on the H3.
- `a10ccu_tables.h`: ported from NetBSD
  `sys/arch/arm/sunxi/sun4i_a10_ccu.c` revision 1.16 (2021/01/27, Jared
  McNeill, BSD 2-clause; notice kept in the file).  Checked against the
  Allwinner A10 User Manual V1.50 (2013), chapter 6, and the gates of
  Linux 6.17's `ccu-sun4i-a10.c`: no difference in the entries listed.
  Left out are the A20's gates, which the manual does not have, the
  SDRAM's gate, and all resets of parts that are not driven.
  - The A10's PLL6 has no lock bit in the manual.  After turning it on,
    the driver waits 1 ms, twice the longest lock time that the R40's
    manual gives for its peripheral PLLs.  The A10's manual gives none.
  - For APB1 the manual says "PLL6 (set to 1.2GHz)", which could mean
    the rate before the division by 2.  The driver uses the divided rate
    (600 MHz), as NetBSD does.
- QEMU 8.2.2 `hw/misc/allwinner-{h3,r40}-ccu.c` and `allwinner-a10-ccm.c`
  (read only, as the test oracle's specification: the register reset
  values, that the first two keep every written value and set PLL lock
  bits on enable, and that the third reads most registers as 0).

## Public test

`make check-qtest GROUP=sunxi-ccu` runs this driver against the H3, R40 and
A10 models of QEMU 8.2.2.  Its
[README](../../tests/qtest/sunxi-ccu/README.md) lists the checks and what
the models leave out.  No R40 or A10 hardware has run the driver.
