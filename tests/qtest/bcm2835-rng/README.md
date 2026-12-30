# bcm2835-rng

[`udi_bcm2835_rng`](../../../drivers/udi_bcm2835_rng/PROVENANCE.md) on `raspi0`. QEMU
runs with a fixed `-seed`. The test computes the same Mersenne Twister sequence,
so it knows every byte that the driver must deliver.

    make check-qtest GROUP=bcm2835-rng

* Requests of 1 to 8191 bytes return the next bytes of the sequence and write
  nothing behind them. The registers show the warm-up count and the enable
  bit. Unbind stops the generator.
* WRITE is refused. A device that reads all ones, a repeating source and one
  that never has data give the right errors. The last times out after 5 s.
* The driver works again afterwards. Unbind aborts a waiting request.

`make check-qtest-faults GROUP=bcm2835-rng` drops a word of the expected sequence, and
makes the source repeat one. Each run must fail.

The model always has one word and no warm-up time. The driver uses no interrupt.
