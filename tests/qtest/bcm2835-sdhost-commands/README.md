# bcm2835-sdhost-commands

[`udi_bcm2835_sdhost`](../../../drivers/udi_bcm2835_sdhost/PROVENANCE.md) without
`udi_sdmmc` on `raspi2b`. The test is the card driver, through the client `mmc`
([`qt_mmc.h`](../../../host/qtest/mapper/qt_mmc.h)), and sends single commands.

    make check-qtest GROUP=bcm2835-sdhost-commands

* The card is initialized. The answers have the right layout, among them the 128 bits
  of the card's identity. The end of busy comes by interrupt.
* Reads and writes with CMD12, after a separate CMD23 and of a single block equal the
  image file, as do blocks of 4, 64 and 508 bytes. CMD12's answer is returned.
* Malformed and unsupported requests get the status that `udi_x_mmc.h` names, and
  nothing reaches the command register. The clock is rounded down.
* An unknown command times out. The next one works.
* `errors`: each error bit gives the status that `udi_x_mmc.h` names. After an error in a read
  or write the driver sends CMD12, and the card is in the transfer state again. Words that
  somebody left in the FIFO get neither into a read nor onto the card.
* Of six commands at once, four run in order and two are told BUSY.
* Unbind with a stuck read and three commands behind it: all four end as terminated
  within 200 ms, and the slot is off. Bound again, the driver works.
* `stuck`: an erase whose end of busy never shows, with another status bit stuck, times
  out as asked. This runs without an interrupt line.
* `registers` reads what was written from the model's trace, as the model ignores it:
  FIFO thresholds, clock divider, bus width, timeout, and the enabled interrupts. It lets
  registers return what a real controller would, to see that the interrupt handler
  disables the data interrupt, that the driver waits for the end of a slow write, and
  that it leads the controller out of the state in which a write of several blocks ends.

`make check-qtest-faults GROUP=bcm2835-sdhost-commands` changes one bit on the card,
changes one of what was written, leaves the card on the other controller, withholds
the interrupts, and expects another divider. Each run must fail.

The model's complaints about SDHCFG are allowed, as in
[`bcm2835-sdhost`](../bcm2835-sdhost/README.md).
