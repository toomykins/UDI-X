# drivers/udi_sunxi_mmc: provenance

Allwinner SD/MMC host controller (A10/A13/A20/H3 generation, A64 and R40), a UDI
udi_bridge child on the platform bus and a udi_x_mmc (0.9 draft) provider.

## Upstream sources (BSD/ISC; no GPL code was used)

| upstream | file | revision | licence |
|---|---|---|---|
| NetBSD src (github.com/NetBSD/src, trunk) | sys/arch/arm/sunxi/sunxi_mmc.c | 1.50, 2026/03/18 | BSD 2-clause, (c) 2014-2017 Jared McNeill |
| NetBSD src | sys/arch/arm/sunxi/sunxi_mmc.h | 1.3, 2017/09/11 | BSD 2-clause, (c) 2017 Jared McNeill |
| OpenBSD src (github.com/openbsd/src, master) | sys/dev/fdt/sximmc.c | 1.15, 2024/05/13 (derived from NetBSD awin_mmc.c 1.23) | BSD 2-clause, (c) 2014 Jared D. McNeill |

Fetched 2026-12-15 from raw.githubusercontent.com.

## What was taken

- `sunxi_mmc_reg.h`: the register offsets and bit definitions of NetBSD's
  `sunxi_mmc.h`, rewritten as plain C90 constants; the FIFO offsets (0x100
  on A10/A13/A20, 0x200 on A31 and later) from OpenBSD `sximmc.c`. The
  NetBSD notice is kept in the file.
- `sunxi_mmc.c`, the controller programming, carried over as register
  scripts (the NetBSD notice is kept in the file header):
  - the host reset sequence (`sunxi_mmc_host_reset`);
  - the "update clock" command and the card clock gate/divider sequence
    (`sunxi_mmc_update_clock`, `sunxi_mmc_bus_clock`);
  - for the A64 and R40, the new timing mode, the delay register and the
    DATA0 mask around a clock update (`sunxi_mmc_bus_clock`, rev 1.52 of
    2026).  NetBSD tests the mask with the wrong constant
    (`flags & SUNXI_MMC_CLKCR_MASK_DATA0`), so it never sets it; this
    driver does what the configuration table there says;
  - the bus width values (`sunxi_mmc_bus_width`);
  - the CMD register flags per response type, SEND_INIT_SEQ for CMD0, the
    BLKSZ/BYTECNT, the interrupt mask (the auto-stop bit is not used:
    CMD12 is sent by the driver so that its response can be returned)
    (`sunxi_mmc_exec_command`);
  - the IDMAC set-up: descriptor flags, DLBA, FTRGLEVEL 0x20070008, GCTRL
    DMAEN + DMARESET, DMAC soft reset then IDMA_ON | FIX_BURST, IDIE
    RECEIVE_INT for reads (`sunxi_mmc_dma_prepare`), and waiting for that
    receive interrupt before a read counts as done (`sunxi_mmc_intr`);
  - the 136-bit response layout (RESP0 bits 7..0 are CRC and end bit);
  - the error recovery: DMA + FIFO reset, bounded wait, update clock; the
    FIFO reset after every command;
  - the OCR window (3.2-3.4 V), the 10 ms supply settle on power-up
    (OpenBSD `sximmc_bus_power`), the PIO FIFO loop and GCTRL
    ACCESS_BY_AHB (OpenBSD `sximmc_pio_transfer`, `sximmc_host_reset`).
- Card detect decision: neither driver uses the RINT card insert/remove
  bits (NetBSD defines them, never unmasks them); both use the board's
  `cd-gpios` (NetBSD falls back to the STATUS "card present" bit, the
  DAT3 level). So this driver reports no CAP_CD.

## Not from upstream

The UDI structure is this port's own (BSD 3-clause, the UDI-X port
authors): bind/unbind, the asynchronous register-script interpreter (the
one in drivers/udi_atl1e and drivers/udi_ehci, plus an RCLR read-and-clear
op), the bounce pages and copy in/out, the queue and state machine, the
interrupt preprocessing list that masks and hints instead of clearing, the
timers, the CMD23/CMD12 handling for the metalanguage, the busy wait on
STATUS bit 9, the validation and status mapping in `udi_x_mmc.h`.

The Allwinner H3 user manual's SD/MMC chapter is the specification the
BSD drivers implement. The A10 to H3 part was written without reading QEMU's
model (hw/sd/allwinner-sdhost.c), the test oracle. For the A64 part the
model's register list and Linux's `sunxi-mmc.c` and `sun8i-r40.dtsi` were
read for facts: that the DATA0 mask goes with the clock update, and that
the R40's MMC0, 1 and 3 are A64 controllers.

## Public test

`make check-qtest GROUP=sunxi-mmc` runs this driver against the model of QEMU 8.2.2.
Its [README](../../tests/qtest/sunxi-mmc/README.md) lists the checks and what the model
leaves out. The boards are `orangepi-pc` (`allwinner,sun7i-a20-mmc`), `cubieboard`
(`allwinner,sun4i-a10-mmc`) and `bpim2u` (`allwinner,sun8i-r40-mmc`). Not run on hardware
or in the public tests: the A13 and A64 strings, and `-DSUNXI_FORCE_PIO`.
