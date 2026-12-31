# udi_spisd provenance

Original UDI-X code under BSD-3-Clause. It offers an SD card slot on an SPI bus
through the draft `udi_x_mmc` interface. `udi_sdmmc` drives the card, unchanged.

The steps of `go()` and the way requests go to the SPI controller are those of
this project's `udi_spinor`. No other code was copied.

Hardware facts come from:

* the *SD Specifications Part 1, Physical Layer Simplified Specification*, chapter
  7 (SPI mode): commands, the responses R1, R2, R3 and R7, tokens, CRCs, the
  answer to a block, the clocks before the first command
* Linux's `mmc_spi.c` and the binding `mmc-spi-slot` (GPL, read for facts only):
  which responses are the same as on the native bus, how long to wait, what is
  between a command and its response
* the behaviour of QEMU 8.2.2's `ssi-sd` and `sd-card-spi` (GPL, their source was
  read for facts only)

## Supported

A device `mmc-spi-slot` on an SPI controller that follows
`../common/spi/spi_gio.h` and can hold the chip select between transfers, clock
without it, clock without gaps inside a transfer, and go down to 400 kHz. Here
these are `udi_pl022` and `udi_sifive_spi`. SDSC and SDHC cards at up to 25 MHz,
1 to 64 blocks in a command, block lengths of 1 to 512 bytes. CRCs of commands
and data are switched on in the card and checked.

## Tested

QEMU 8.2.2, `ssi-sd` with `sd-card-spi`, on `-M lm3s6965evb` (PL022) and
`-M sifive_u` (SiFive SPI), in the qtest host. See
[`spi-sd`](../../tests/qtest/spi-sd/README.md) and
[`spi-sd-slot`](../../tests/qtest/spi-sd-slot/README.md), also for what the model
leaves out. Never tested on real hardware.

## Limits

* No card detect and no write protect switch: those are GPIOs of the board. A
  slot always claims to hold a card. That a card was changed is noticed when the
  new one answers as an idle card. A card put into an empty slot is not noticed.
* The supply of the slot is not switched, and is taken to be 3.2 to 3.4 V.
* The clock that is reported is the one asked for. The controller may use a lower
  one, which `spi_gio.h` does not tell.
* No high speed, 1.8 V, SDIO, CMD23, or CMD18 and CMD25 without an end.
* CMD55 and CMD13 are repeated once when the card calls them illegal. QEMU's card
  says that of the command before.
* Responses that are not aligned to a byte, which some old MMC cards are said to
  give, are not understood.

## Not exercised

* Real bus timing and real cards.
* MMC cards. The test starts QEMU's SD card with CMD1, as they need, no more.
* A card that checks CRCs. QEMU accepts any, so a wrong CRC sent by the driver
    would not be seen. The two functions were compared by hand with published
  values (CMD0 0x95, CMD8 0x87, 512 bytes of 0xff 0x7fa1). CRCs that the driver
  receives are correct in the model and are checked.
