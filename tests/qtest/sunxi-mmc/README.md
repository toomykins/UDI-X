# sunxi-mmc

[`udi_sunxi_mmc`](../../../drivers/udi_sunxi_mmc/PROVENANCE.md) with `udi_sdmmc`:

| Case | Board | Card |
|---|---|---|
| `sdsc`, `sdhc` | `orangepi-pc` (H3) | 64 MiB SDSC, 4 GiB SDHC |
| `a10` | `cubieboard` (A10) | 64 MiB SDSC |
| `r40` | `bpim2u` (R40, the A64's controller) | 4 GiB SDHC |
| `r40-slots` | `bpim2u`, the second and fourth controller at once | 64 MiB and 128 MiB SDSC |

The controller moves all data by its own DMA from and to the RAM that QEMU and the
test share.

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
* On the R40 the new timing mode is set. By QEMU's trace of register writes, DATA0
  is masked in each update of the card clock and in no other command.
* `r40-slots` reads and writes both cards. Each controller has its own card and
  interrupt.

`make check-qtest-faults GROUP=sunxi-mmc` changes one bit on the card or of what was
written, withholds the interrupts, and takes one card for the other. Each run must fail.

Card removal and write protection are not modelled. The clock and voltage settings
have no effect.
