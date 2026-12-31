# versatile-i2c

[`udi_versatile_i2c`](../../../drivers/udi_versatile_i2c/PROVENANCE.md) on three boards with
QEMU's `versatile_i2c`, two wires that software drives. The test has a master of its own
for the same wires.

    make check-qtest GROUP=versatile-i2c

* `vexpress` on `vexpress-a9`, with the board's HDMI transmitter and EDID, and an EEPROM and
  an I/O expander from the command line:
  * reads against the EEPROM's file, a write against the test's own master, 1024
    bytes at once, and the time for each clock, 10 to 12 us,
  * counted reads of 5 and 32 bytes, and wrong counts,
  * an absent slave, a refused byte, and wrong requests,
  * SCL held low for 25 us, 20 ms and for ever, before the START and in a byte, and SDA
    pulled by another master. These come from false values for the driver's reads,
  * a slave that keeps SDA low, since the test's own master has left it in the
    middle of a byte. The driver clocks it free. If SDA stays low the request fails,
  * twelve requests at once, and an unbind while the first of them waits for SCL.
* `versatile` on `versatilepb` and `realview` on `realview-eb`: date, time and memory
  of the DS1338.
* `probe`: too few registers, all ones, and an SCL that stays low are refused.

`make check-qtest-faults GROUP=versatile-i2c` changes the EEPROM's file, changes the date, and
leaves the slave alone that should be stuck. Each run must fail.

QEMU's slaves never hold SCL and there is no other master, hence the false values.
The timing of single edges is not checked.
