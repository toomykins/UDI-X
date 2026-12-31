# drivers/udi_sdhci: provenance

## Our own code

`sdhci.c`, `sdhci_reg.h` and `udiprops.txt` are new code, BSD 2-clause,
"Copyright (c) 2026 the UDI-X port authors."  They were written from
public specifications:

- SD Association, *SD Specifications Part A2: SD Host Controller
  Simplified Specification*, version 3.00 (register map, interrupt
  status/enable/signal registers, Present State, clock divider modes
  (10-bit divided clock in 3.00, 8-bit power of two before), software
  reset, SDMA buffer boundary, ADMA2 32-bit descriptor format, Auto
  CMD12 / Auto CMD23 and ARGUMENT2, the R2 response layout in the
  Response registers).
- SD Association, *SD Specifications Part 1: Physical Layer Simplified
  Specification* (74 clocks after power-up, OCR voltage windows,
  CMD12/CMD23 semantics).

The UDI plumbing (bridge binding, PIO register-script engine, interrupt
preprocessing, platform attributes) follows this repository's own
drivers: `drivers/udi_uart16550/uart.c` and `drivers/udi_nvme/nvme.c`,
both BSD 2-clause, same authors.

## Consulted, nothing copied

| upstream | file | revision | licence | used for |
|---|---|---|---|---|
| NetBSD `src` (github.com/NetBSD/src, trunk) | `sys/arch/arm/broadcom/bcm2835_emmc.c` | 1.44, 2025/09/25 | BSD-2-Clause | which quirks the BCM2835 SDHCI needs: 32-bit-only access, never power 0, host-provided capabilities (3.3 V, high speed, max block 1024), no HS bit, base clock from the DT clock (50 MHz default) |
| NetBSD `src` | `sys/dev/sdmmc/sdhc.c` | 1.127, 2026/10/22 | BSD-2-Clause | confirming the 32-bit-access technique (RMW of the containing word; Transfer Mode written with Command as one 32-bit write; Block Size with Block Count) |
| OpenBSD `src` (github.com/openbsd/src, master) | `sys/dev/sdmmc/sdhc.c`, `sdhcreg.h` | 1.78 (2024/10/19), 1.10 (2023/10/01) | ISC | cross-checking register bit positions against the specification |
| Linux | `drivers/mmc/host/sdhci-iproc.c` | (not fetched; facts known) | GPL-2.0 | hardware facts only: the BCM2835 loses back-to-back register writes at slow card clocks (hence the write delay while <= 400 kHz) and the Transfer Mode shadow.  No text or code taken. |

No source text from any of these was copied into this directory, so no
third-party notice is carried.  QEMU's `hw/sd` sources were not read for the
PCI, BCM2835 and Tegra20 support, where QEMU is an independent oracle. They
were read for the controllers of the next section.

## Other platform controllers

The manufacturers' manuals were not at hand. Hardware facts come from Linux
6.17.7 (GPL-2.0; `sdhci-esdhc-imx.c`, `sdhci-s3c.c`, `sdhci-of-aspeed.c`,
`sdhci-npcm.c`, `sdhci-cadence.c` and the device trees) and from QEMU
(GPL-2.0; `hw/sd` and the board files). No code or text was taken.

| `compatible` | QEMU device, board of the test | differences |
|---|---|---|
| `brcm,bcm2835-sdhci` | `generic-sdhci`, `raspi2b` | next section |
| `fsl,imx6q-usdhc`, `fsl,imx6ul-usdhc`, `fsl,imx7d-usdhc` | `imx-usdhc`, `sabrelite`, `mcimx6ul-evk`, `mcimx7d-sabre` | 32-bit accesses, Transfer Mode in MIX_CTRL, other Host Control bits and clock divider, no Power Control, busy ends without Transfer Complete |
| `samsung,exynos4210-sdhci` | `s3c-sdhci`, `smdkc210` | no high speed bit, busy as above |
| `aspeed,ast2400-sdhci`, `aspeed,ast2500-sdhci` | `aspeed.sdhci`, `palmetto-bmc`, `ast2500-evb` | 8-bit divider, at least 2 |
| `aspeed,ast2600-sdhci` | `aspeed.sdhci`, `ast2600-evb` (two SD slots, eMMC controller) | 10-bit divider |
| `nuvoton,npcm750-sdhci` | `npcm7xx.sdhci`, `npcm750-evb` | none |
| `microchip,mpfs-sd4hc` | `cadence.sdhci`, `microchip-icicle-kit` | the slot's registers start at 0x200, the PHY's card mode is in HRS06 |

`plat_clock_frequency` must give the input clock, except for the SD4HC, whose
capabilities tell it. Boot code or the platform sets up clocks, pins, the slot's
supply and the PHY's delays.

Tested with QEMU 8.2.2 by the qtest group
[`sdhci-platform`](../../tests/qtest/sdhci-platform/README.md) only, not on hardware.
Limits:

- At most 52 MHz: no UHS modes, 1.8 V signalling or tuning. Only SD cards on 4
  lines were tested, no eMMC. QEMU does not model the clock, bus timing or signal
  voltage.
- The i.MX6Q's ERR004536 bit is cleared as Linux does. The uSDHC's FIFO levels are
  set to what we believe is their reset value, which is lower than what Linux sets.
  The model ignores both.
- The Exynos 4210 is probably of no use on hardware yet. Linux treats its SDHCI
  divider as absent or not standard, and sets the card clock in the SoC's clock
  controller and in registers that the driver does not touch. The driver uses the
  standard divider, which the model accepts.
- On the uSDHC and the Exynos 4210 a Transfer Complete of an earlier command with
  busy could end the next transfer early. The driver therefore checks Present State.
  QEMU does not show such an interrupt, so the test only imitates one.
  Its Exynos model always reports the end of busy, so only the uSDHC cases test a
  command without that interrupt.
- Card detection is the controller's own. Boards that use a GPIO need a platform
  service. Write protection is not reported.
- The i.MX25's eSDHC is not matched. QEMU gives it the uSDHC model, but Linux
  handles it as another variant.
- QEMU 8.2.2 ignores a reset of the command and data lines in one write, so the
  driver resets them one after the other, for all controllers.

## BCM2835 notes (quirk flags in sdhci.c)

| flag | what | why |
|---|---|---|
| `QK_32BIT` (a) | 8/16-bit writes become a read-modify-write of the 32-bit word; Transfer Mode is held and written with Command as one 32-bit write to 0x0C; Block Size + Block Count one write to 0x04.  All reads are 32-bit for every controller. | the BCM2835's register bus takes only 32-bit accesses |
| `QK_WDELAY` (b) | a 6 us `UDI_PIO_DELAY` after each register write while the card clock is <= 400 kHz (or off) | consecutive writes within ~2 SD clocks are lost |
| `QK_HOSTCAPS` (c) | capabilities ignored: base clock = `plat_clock_frequency` (50 MHz if absent), 3.3 V, 4-bit, high speed, max block 512, PIO only | the capability registers are unreliable; no usable internal DMA |
| `QK_NO_HS_BIT` (d) | high-speed timing accepted, the HS enable bit never set | the bit breaks the controller |
| `QK_TMO_SDCLK` (e) | data timeout counter at its maximum (0xE) | it counts SD clocks, not TMCLK; the driver's timers bound every phase anyway |
| `QK_NO_CD` (f) | no CAP_CD / CAP_WP, ST_PRESENT always, insertion/removal interrupts off | card detect is GPIO 47 on the Pi 1, not wired to the controller |
| `QK_NO_PWR0` | Power Control is never written to 0 | NetBSD's SDHC_FLAG_NO_PWR0 for this controller |
| `QK_NO_WP` (all platform nodes) | no CAP_WP, ST_WP never reported | microSD slots often leave the WP pin unwired and read "protected"; DT disable-wp / wp-inverted would be the proper source |
| (g) note | GPIO 48-53 must be routed to ALT3 for this controller (they are shared with bcm2835-sdhost); firmware/DT does it, the driver does not touch pin muxing | |

Flags are selected by `compatible` (or `compatible1`) =
`brcm,bcm2835-sdhci`; `-DSDHCI_QUIRKS_ADD=<mask>` / `-DSDHCI_QUIRKS_DEL=<mask>`
add or remove individual bits for tests (bit values in sdhci.c).

## Tegra20 SDMMC1 on Toshiba AC100 (Paz00)

The board facts come from the AC100 Linux tree under
`arch/arm/boot/dts/nvidia/tegra20.dtsi`, `tegra20-paz00.dts` and
`include/dt-bindings/clock/tegra20-car.h`. The Tegra20 entries in
`drivers/mmc/host/sdhci-tegra.c` were consulted for hardware quirks.
The implementation uses the existing BSD UDI SDHCI engine. No Linux
driver code is included.

### Board contract

- Export the removable SDMMC1 platform node as `nvidia,tegra20-sdhci`.
  Register set 0 is 0xc8000000, length 0x200, little-endian. Supply
  `plat_reg0_base` (eight little-endian bytes) and `plat_reg0_size`.
  The binding checks both before PIO mapping because SDMMC4 (eMMC at
  0xc8000600) shares the compatible. Only the standard first 256 bytes
  are mapped. Interrupt 0 is SPI 14, level high.
  Route through ICTLR 0x60004000 bit 14 and GIC INTID 46. The platform
  owner enables both stages.
- The board enables the SDMMC1 clock, releases reset (CAR ID 14 for
  both), routes CLK, CMD and DAT0–3 and stabilizes 3.3 V slot power
  (PV1 high) before bind. Keep these resources live through unbind.
- Supply the actual fixed input in Hz via `plat_clock_frequency`
  (DT `clock-frequency` or a fixed clock). A 48 MHz source gives
  375 kHz at /128 and 24 MHz at /2. Zero and rates above 102.4 MHz
  fail bind because the v2 divider goes only to /256.
- Debounce active-low PV5 on the board. Bind only with media inserted,
  unbind on removal and rebind for the next card. The host ignores
  controller CD and WP. Until the board can supply live active-high
  PH1 write protection, the host reports every card write-protected.

### Controller policy and test limits

Force SDHCI 2.00 and use the platform clock. Limit transfers to 4-bit
standard speed (25 MHz maximum) and PIO. This avoids the broken ADMA
zero-length descriptor case. Power-on combines voltage and enable in
one write. The high-speed bit stays clear. Mask command timeout and
CRC signals while retaining status and software deadlines. The block
gap erratum concerns SDIO card interrupts, which this driver leaves
disabled.

The fixture redirects SDMMC1 accesses to
QEMU raspi0's SDHCI and uses its interrupt controller. It tests the
actual platform bind, divider policy, read-only block path and removal
timeouts. It cannot validate Tegra silicon, CAR, pins, GPIO or GIC
wiring. The rejection cases use fdtput from the device-tree compiler
package.

The external ARMv7 sdmmc-dt test profile includes partition discovery and
a serialized, read-only block client. Enumerate the available units,
skip failed INFO calls and pass the reported generation and a buffer
of at least count times 512 bytes to READ. The limit is the smaller
of 32 sectors and the provider maximum. Restart the stack after a
pump timeout. The permanent bounce buffer isolates late completions.

## Separate Paz00 internal eMMC profile

Only the tegra-emmc build defines TEGRA_EMMC_RO on the SDHCI and
SD/MMC modules. It accepts SDMMC4 at 0xc8000600 length 0x200, SPI 31
(INTID 63), CAR 15. The default Tegra binding still rejects SDMMC4.
Supply sole controller and media ownership, stable board power, compatible
legacy signaling, pin state and a measured input clock. No live voltage
or input clock is inferred from DT. Do not bind to mounted storage.

This profile starts MMC initialization directly on 1 bit and reads by
ADMA2, whose descriptors are never zero bytes long. SWITCH (CMD6) is
allowed with three whole arguments only: 0x03bb0300 (power class 3),
0x03b70200 (8-bit bus) and 0x03b90100 (high speed). All are volatile. The controller's
own high-speed bit stays clear, as Linux does for Tegra20. The
AC100's MMC08G asks for power class 3 at 3.3 V, on 4 and 8 lines and at
26 and 52 MHz (77 77 33 33 in bytes 200 to 203). The class is set
last, as in Linux. The chip refuses it on 1 line and on 8 lines at 24 MHz
with SWITCH_ERROR (seen on 2026-12-25). Linux goes on without it, and so
does this driver. If any other step after the first SWITCH fails, or a
later read reports a bus error, the driver
starts again at CMD0 and stays at 1 bit. The width is checked by reading
EXT_CSD over 8 lines and comparing fixed fields. BUS_WIDTH (byte 183) is
write-only; an earlier version compared it and refused a good read. A speed that asks for any other class is not used. EXT_CSD is read
once more at 48 MHz before any user data. No write, erase, partition selection, discard or CMD23 is
allowed. EXT_CSD must report the user area, legacy mode, a supported
revision and exactly 15630336 sectors as recorded for the reference
MMC08G. Other capacities need independent review. Identification and
user reads use the existing udi_x_mmc and udi_x_blk path and sdmap.h.
Boot area contents are never probed.

An earlier SDHCI model validated the allowed commands, user-area end, invalid
capacity, both boot selections, RPMB, invalid width, wrong host, a
refused or ignored SWITCH, the AC100's power classes, a refused class and other
classes.

AC100 hardware runs read the eMMC user area with 1-bit and 8-bit buses.
A separate host configuration also exercised writes. The supplied
[SDHCI](emmc.txt) and [SD/MMC](../udi_sdmmc/emmc.txt) eMMC profiles
both select `TEGRA_EMMC_RO` and expose read-only access.
