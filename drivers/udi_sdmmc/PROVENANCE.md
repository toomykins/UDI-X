# drivers/udi_sdmmc: provenance

All files here are original work of the UDI-X port authors, under
the BSD 2-clause licence ("Copyright (c) 2026 the UDI-X port
authors."). No code was ported from another project.

| file | source |
|---|---|
| `sdmmc.c` | Written for this project. The udi_x_blk provider side (child enumeration, bind/info/io/event handling, queueing, `media_gen`, unbind) follows `drivers/udi_sd/sd.c` in this repository. The udi_x_mmc client side follows `meta/mmc/UDI_X_MMC.md`. |
| `sdmmc_reg.h` | Command indices, OCR and card-status bits, CSD/SCR/CMD6/EXT_CSD field positions. Written from the public specifications below. |
| `udiprops.txt` | Written for this project, in the style of `drivers/udi_sd/udiprops.txt`. |

## Specifications used

- SD Association, *SD Specifications Part 1: Physical Layer Simplified
  Specification* (version 2.00 and later). It covers: the
  CMD0/CMD8/ACMD41/CMD2/CMD3/CMD9/CMD7 bring-up, HCS/CCS, CSD versions 1.0
  and 2.0, SCR, ACMD6, CMD6 high-speed switch, card status (R1) bits,
  and CMD32/33/38 erase.
- JEDEC JESD84 (MMC 4.x and eMMC). It covers: the CMD1 sector-mode
  bring-up, CSD SPEC_VERS, EXT_CSD (BUS_WIDTH 183, HS_TIMING 185, REV 192,
  CARD_TYPE 196, SEC_COUNT 212, SEC_FEATURE_SUPPORT 231), CMD6 SWITCH,
  and CMD35/36/38 with the TRIM argument.

OpenBSD's and NetBSD's `sys/dev/sdmmc` (ISC / BSD) were allowed sources
for porting, but none of their code was copied. No Linux (GPL) code was
consulted or copied.
