# bcm2835-sdhost

[`udi_bcm2835_sdhost`](../../../drivers/udi_bcm2835_sdhost/PROVENANCE.md) with
`udi_sdmmc` as a disk on three Raspberry Pis: `raspi2b` with a 64 MiB SDSC card,
`raspi0` and `raspi3b` with a 4 GiB SDHC card. All data goes through the FIFO.

    make check-qtest GROUP=bcm2835-sdhost

These machines give the card to their SDHCI controller first. The test sets pins 48
to 53 to alternate function 0, as the firmware does, and the GPIO model moves
the card over.

* Reads of 1 to 128 blocks, and of the last block, equal the image file. Reads
  past the end are refused.
* Writes of the same sizes are found in the image file. The blocks before and
  after them are untouched.
* Reads and writes take less than the millisecond after which the driver would look
  without an interrupt.
* Registers are made to return a CRC error, a command timeout, a FIFO error, a
  failed command, a command that never ends, all ones, a full FIFO and an empty
  one: first for a while and then always. A read never returns wrong data, a
  permanent error is reported for reads and writes, and both work afterwards.
* A read whose data never comes fails when the driver is unbound. Bound again, the
  driver reads the card.
* `polled`: without an interrupt line everything still works.
* `empty`: with the pins left alone, the slot has no disk.

`raspi3b` gives the driver no clock rate, so that it assumes one.

`make check-qtest-faults GROUP=bcm2835-sdhost` changes one bit on the card, changes one
of what was written, withholds the interrupts, and leaves the pins alone. Each run
must fail.

The model does not return SDHCFG, which the interrupt handler reads. The test
allows these complaints of the model. It checks that there are no others up to
the injected errors. After those the card is in states that the driver was not
told about, and the model complains about the commands that find this out.

The model finishes everything at once and ignores the clock, the bus width, the
timeout and the power. Card removal is not modelled.
