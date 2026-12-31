# i2c-expanders

[`udi_pca95xx`](../../../drivers/udi_pca95xx/PROVENANCE.md) with `max7310` and `pca9552`, and
[`udi_pca954x`](../../../drivers/udi_pca954x/PROVENANCE.md) with `pca9546` and `pca9548`. Bus 15
of `ast2600-evb` has the slaves, in one case R_TWI of `orangepi-pc`.

    make check-qtest GROUP=i2c-expanders

* `max7310`: the pins are lines of the QEMU device. The test sets each input and watches
  each output, and reads the registers past the driver. One change fails half-way. A second chip is described but not
  there.
* `pca9552`: the LEDs are properties of the QEMU device. Each is lit alone, two get a
  blinker, and the test reads the registers of the blinkers.
* `sunxi`: both on the other controller.
* `pca9548-low`, `pca9548-high`, `pca9546`: an EEPROM with the same address behind each
  channel, each with its own file as content, and 32 requests at once. The multiplexer
  refuses to disconnect a channel once, twice and three times.
* `nested`: a multiplexer behind another and one beside it, with EEPROMs and an expander
  behind them. While one is slow to disconnect, the other has to wait.

All but `sunxi` also check a chip that stops answering, or unbind with requests in the queue
and one on the wire, and a new bind. After each the multiplexer has no channel connected.

`make check-qtest-faults GROUP=i2c-expanders` changes a register behind the driver's back, a
bit in a file or a channel, and withholds the interrupts. Each run must fail.
