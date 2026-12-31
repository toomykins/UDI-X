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
* Data that comes late, a FIFO that takes it late, and an end reported after the
  last word are waited for by interrupt.
* Thirteen malformed or unsupported requests get their status and do not reach the
  card.
* No response, a wrong CRC, a start bit error, a data timeout, data that ends too
  early and a controller that says nothing. After each the card and the next
  command work.
* Four commands wait, more are refused. Unbinding returns all four as
  terminated, and the card can be used again afterwards. The slot also goes off
  when only its client unbinds.

These are the checks of the case `slot`. The others:

* `slow`: the lowest clock with an MCLK of 2 MHz, where 74 clocks take 19 ms.
* `shared`: both controllers on one interrupt line. The handler masks its own
  interrupt, and refuses those of others without touching the mask.
* `odd`: no clock rate, one too low, one too high and too few registers. The
  driver refuses to bind and leaves nothing behind.

`make check-qtest-faults GROUP=pl181-slot` changes one bit on the card and withholds
the interrupts. Each run must fail.

The refusals of high speed timing and 1.8 V signalling are not tested: the client
cannot ask for them. The limits of the model are those listed for
[`pl181`](../pl181/README.md#what-the-model-leaves-out).
