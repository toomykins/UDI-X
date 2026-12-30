# sunxi-mmc

[`udi_sunxi_mmc`](../../../drivers/udi_sunxi_mmc/PROVENANCE.md) with `udi_sdmmc` on
`orangepi-pc`: a 64 MiB SDSC card and a 4 GiB SDHC card. The controller moves all
data by its own DMA from and to the RAM that QEMU and the test share.

    make check-qtest GROUP=sunxi-mmc

* Reads of 1 to 128 blocks, and of the last block, equal the image file. Reads past
  the end are refused.
* Writes of the same sizes are found in the image file. The block before them
  is untouched.
* A read whose completion the driver does not see at once ends by interrupt, before
  the driver's 10 ms poll.
* One injected data CRC error is repaired by a repeat. Repeated ones are
  reported, and the next read works.
* Unbind ends a read that never completes.

`make check-qtest-faults GROUP=sunxi-mmc` changes one bit on the card, changes one of
what was written, and withholds the interrupts. Each run must fail.

Card removal and write protection are not modelled. The clock and voltage settings
have no effect.
