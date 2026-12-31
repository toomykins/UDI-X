# stellaris-i2c

[`udi_stellaris_i2c`](../../../drivers/udi_stellaris_i2c/PROVENANCE.md) on both Stellaris boards,
with an EEPROM from the command line whose content is a file. The test reads the
controller's registers itself to see that STOP was sent.

    make check-qtest GROUP=stellaris-i2c

* `eeprom` on `lm3s6965evb`:
  * reads against the file, a write that the file has afterwards, 1024 bytes at once,
    and an interrupt for each byte,
  * counted reads of 5 and 32 bytes, and wrong counts,
  * an absent slave and wrong requests,
  * a refused address, a refused byte, another master (with and without the error bit), a busy controller, for a while and
    for ever, a STOP that does not end, and a status of all ones. These come from false
    values for the driver's reads,
  * transfers without interrupts, when the driver looks each millisecond,
  * twelve requests at once, and an unbind with twelve waiting.
* `lm3s811` on `lm3s811evb`: the EEPROM, the board's display controller as a slave that
  answers, another clock, and the unbind.
* `probe`: too few registers, no interrupt, all ones and a dead register are refused. A
  transfer that firmware has left open is ended.

`make check-qtest-faults GROUP=stellaris-i2c` changes a bit in the EEPROM's file, on each board,
and withholds the interrupts. Each run must fail.

QEMU's model takes no time for a transfer, so the speed of SCL is only read back as the
divider. It ignores a repeated START: the EEPROM does not mind.
