# spi-sd

[`udi_spisd`](../../../drivers/udi_spisd/PROVENANCE.md) between `udi_sdmmc` and an SPI
controller: `udi_pl022` on `lm3s6965evb`, `udi_sifive_spi` on `sifive_u`. The card is
QEMU's `ssi-sd` with `sd-card-spi`.

    make check-qtest GROUP=spi-sd

| Case | Checks |
|---|---|
| `lm3s-sdsc`, `sifive-sdsc` | A 64 MiB card. Reads and writes of 1 to 64 blocks equal the image file, and the blocks around them stay as they were. Reads past the end are refused, 24 blocks are erased. All by interrupt. Unbinding the controller with a read under way, and binding again |
| `lm3s-sdhc`, `sifive-sdhc` | 4 GiB, addressed by block: the same data checks and the unbind |
| `lm3s-2g` | 2 GiB, the largest SDSC card: the data checks |
| `lm3s-v1` | A card of version 1.10, which does not know CMD8: the data checks |
| `lm3s-errors` | Single injected errors are repaired by a repeat: a wrong CRC, an illegal command, a missing response, a parameter error, an error token, data with a wrong CRC, a block refused in two ways. A controller that stops for 8 ms |
| `lm3s-empty`, `sifive-empty` | No card |
| `lm3s-changed` | The card is pulled out: reads and writes fail. Then another card with another size is put in, noticed and read |

[`spi-sd-slot`](../spi-sd-slot/README.md) checks the driver without `udi_sdmmc`.

`make check-qtest-faults GROUP=spi-sd` changes one bit on the card, changes one of
what was written, and withholds the interrupts. Each run must fail.

The errors are injected into the data register of the PL022. The other controller
gets none: its receive register also says whether it is empty.

Three cases allow lines in QEMU's log of guest errors, with the reason in
`test.c`. The data and unbind cases allow none.

## What the model leaves out

* CRCs from the host are not checked, so nothing here shows that those the driver
  sends are right.
* The card is never busy. `spi-sd-slot` injects it.
* The bus has no time: at any clock the data is there at once.
* Card detect and write protect.
