# i2c-clients

[`udi_hwmon_i2c`](../../../drivers/udi_hwmon_i2c/PROVENANCE.md) with each of its sensors in
QEMU, on bus 15 of `ast2600-evb`, and four at once on R_TWI of `orangepi-pc`.

    make check-qtest GROUP=i2c-clients

The test sets what a sensor feels as a property of the QEMU device, and compares it with
what a client gets.

* `tmp105`: the whole range, the limits, and the alert line of the device.
* `tmp42x`: TMP421, TMP422 and TMP423, each channel with both ranges, a missing diode and a
  low supply.
* `emc141x`: EMC1413 and EMC1414, each channel and limit, fractions and missing diodes.
* `dps310`: the model always feels the same. The test evaluates the datasheet's formulas in
  floating point, for this and for 16 other measurements.
* `lsm303`: each axis, one step below 0, and values beyond the range.
* `sunxi`: a sensor of each family, with 32 requests at once.
* `wrong`: chips with the wrong ID, and none at all. The driver refuses them.

What the models cannot do comes from bytes that the test puts in the place of those that the
controller receives. The cases with one kind of sensor also check a chip that does not
answer, a bus that another master wins, unbind with requests in the queue and one on the wire, that the configuration is
back afterwards, and a new bind.

`make check-qtest-faults GROUP=i2c-clients` sets another value than the test expects, or
withholds the interrupts. Each run must fail.
