# spi-sd-slot

[`udi_spisd`](../../../drivers/udi_spisd/PROVENANCE.md) without `udi_sdmmc`, on
`lm3s6965evb` and `sifive_u`. The test drives the card itself with single commands of
the native bus (`client mmc`) and sees what the driver makes of the answers of a
card in SPI mode.

    make check-qtest GROUP=spi-sd-slot

`lm3s` and `sifive`:

* The limits the driver offers, six refused bus settings, and the clocks a card
  needs to start (`lm3s`).
* All response types: OCR, CID bit by bit, the capacity in the CSD, the address and
  the selection that a card in SPI mode does not have.
* SCR, SD status, block lengths of 1 to 512 bytes, 1 and 64 blocks with CMD18 and
  CMD25, and the image file after a write.
* Eighteen malformed or unsupported requests get their status and do not reach the
  card.
* Four commands wait, more are refused.
* What the driver writes to the controller's data register: the frames, tokens and
  CRCs of the commands that start a card, of blocks written with CMD24 and CMD25, and
  of CMD18 with CMD12. QEMU's card does not check CRCs, the test does.

The other cases:

* `errors`: a status for each error that is injected, and after it the card works.
  Response errors, no response, an error token, a wrong CRC, data that never
  comes, a block refused alone and as the second of three, a card busy for a while
  and for too long.
* `cmd1`: the start of an MMC card, which QEMU's SD card takes too.
* `unbind`: the controller unbinds while one command waits for data and three behind
  it. All four return as terminated.
* `left`: another user left the card in the middle of a long read. Then only CMD12
  gets through, which the driver sends after CMD0 failed twice.
* `fast-clock`: a controller that cannot go down to 400 kHz is refused.
* `slow-card`: a slot for less than 400 kHz.

After `unbind`, and perhaps `left`, the first register that is read has a wrong CRC:
QEMU's card does not reset its CRC when CMD12 comes within a block. The test
expects that error once.

`make check-qtest-faults GROUP=spi-sd-slot` changes one bit on the card and withholds
the interrupts. Each run must fail.

The refusals of high speed timing and 1.8 V signalling are not tested: the client
cannot ask for them. The limits of the model are those listed for
[`spi-sd`](../spi-sd/README.md#what-the-model-leaves-out).
