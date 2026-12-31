# pl181-slot

[`udi_pl181`](../../../drivers/udi_pl181/PROVENANCE.md) alone on `versatilepb`. The
test drives the card itself with single commands (`client mmc`) and sees the
answers that `udi_sdmmc` hides from [`pl181`](../pl181/README.md).

    make check-qtest GROUP=pl181-slot

* The limits the driver offers, six refused bus settings, the divider for six
  clock rates, and the time given to supply and card.
* All response types, with the card's identification bit by bit.
* Block lengths of 1 to 512 bytes, 64 blocks with CMD12, and the image file after
  a write.
* Data that comes late, or a FIFO that takes it late, is waited for by interrupt.
* Thirteen malformed or unsupported requests get their status and do not reach the
  card.
* No response, a wrong CRC, a start bit error, a data timeout, data that ends too
  early and a controller that says nothing. After each the card and the next
  command work.
* Four commands wait, more are refused. Unbinding returns all four as
  terminated, and the card can be used again afterwards.

`make check-qtest-faults GROUP=pl181-slot` changes one bit on the card and withholds
the interrupts. Each run must fail.

The refusals of high speed timing and 1.8 V signalling are not tested: the client
cannot ask for them. The limits of the model are those listed for
[`pl181`](../pl181/README.md#what-the-model-leaves-out).
