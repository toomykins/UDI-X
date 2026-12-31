# sdhci-platform

[`udi_sdhci`](../../../drivers/udi_sdhci/PROVENANCE.md) with `udi_sdmmc` on the SD
controllers of ten boards:

| case | board | QEMU device | card |
|---|---|---|---|
| `raspi2b` | `raspi2b` | `generic-sdhci` | 64 MiB |
| `sabrelite` | `sabrelite`, uSDHC4 | `imx-usdhc` | 4 GiB |
| `mcimx6ul`, `mcimx7d` | `mcimx6ul-evk`, `mcimx7d-sabre` | `imx-usdhc` | 64 MiB |
| `smdkc210` | `smdkc210` | `s3c-sdhci` | 64 MiB |
| `npcm750` | `npcm750-evb` | `npcm7xx.sdhci` | 4 GiB |
| `palmetto` | `palmetto-bmc` (AST2400), slot 1 | `aspeed.sdhci` | 64 MiB |
| `ast2500` | `ast2500-evb`, slot 0 | `aspeed.sdhci` | 4 GiB |
| `ast2600` | `ast2600-evb`, both SD slots on their shared interrupt, and the eMMC controller | `aspeed.sdhci` | 64, 128 and 256 MiB |
| `icicle` | `microchip-icicle-kit` | `cadence.sdhci` | 64 MiB |

    make check-qtest GROUP=sdhci-platform

* Reads of 1 to 128 blocks, and of the last block, equal the image file. Reads past
  the end are refused.
* Writes of the same sizes are found in the image file. The blocks before and after
  them are untouched.
* A read ends by interrupt, before the driver's 10 ms poll.
* The card clock that the registers select is above 12 and at most 50 MHz.
  Cards are identified at 100 to 400 kHz. `icicle` starts with the PHY in an eMMC
  mode, which the driver must undo.
* An injected data CRC error gives no wrong data, and no write that is reported as done
  but not in the image file. Repeated errors are reported, with the command or later,
  while data moves. A read whose completion
  stays hidden is given up and repeated.
* On the uSDHC and `smdkc210`, a Transfer Complete does not end a read while Present
  State, as injected, shows that the data lines are still in use.
* Removing the card ends a read, and a card of another size is then found, read and
  written. Not on `raspi2b`, where the driver does not use the card detection.
* Unbind ends a read that is under way.

`make check-qtest-faults GROUP=sdhci-platform` changes one bit on the card, changes one
of what was written, inserts the wrong card, and withholds the interrupts. Each run must
fail.

After an injected error the card is not in the state that the driver expects, and QEMU
logs the command that it refuses. The test allows this message only, and only from the
first injected error to the unbind.

The Aspeed eMMC controller has an SD card here, as QEMU 8.2 has no eMMC. The models
ignore clock, timing and voltage. The input clocks in `test.c` are plausible values,
not read from the boards.
