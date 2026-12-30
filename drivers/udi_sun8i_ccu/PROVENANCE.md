# udi_sun8i_ccu (shortname h3ccu) provenance

- `h3ccu.c`: original code for this port (BSD 2-clause, UDI-X port
  authors), written for the udi_x_clk / udi_x_reset 0.9 drafts
  (meta/clk, meta/reset, CLK_RESET_DESIGN.md).  Rate formulas from the
  Allwinner H3 datasheet register descriptions (PLL_CPUX/PLL_PERIPH0
  N/K/M/P fields and the PERIPH0 "/2", CPUX_AXI, AHB1_APB1 with the
  AHB1 pre-divider and the APB1 {2, 2, 4, 8} ratio, APB2 N/M, AHB2
  source, SDMMCn_CLK_REG source/N/M/gate), as also implemented in the
  BSD drivers named below.  The SD/MMC set-rate search (round down,
  parents hosc and PLL_PERIPH0, first best wins) is this driver's own.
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
- QEMU 8.2.2 `hw/misc/allwinner-h3-ccu.c` (read only, as the test
  oracle's specification: its register reset values and that it keeps
  every written value and sets PLL lock bits on enable).
