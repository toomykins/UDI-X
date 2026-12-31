# udi_pca954x

NXP's I2C bus multiplexers PCA9546 with four channels and PCA9548 with eight (`nxp,pca9546`,
`nxp,pca9548`). A slave below [`udi_i2cbus`](../udi_i2cbus/PROVENANCE.md), which also binds
to each channel.

## Sources

The code is original. The hardware facts come from

* TI's datasheets of the same chips, PCA9546A and PCA9548A: the register, and that a channel
  becomes active after the STOP,
* QEMU 8.2.2's `hw/i2c/i2c_mux_pca954x.c`, for what the model does,
* Linux 6.17's device tree bindings: the names.

No Linux or QEMU code was copied.

## Behaviour

* For each request the driver connects one channel, passes the request on, and disconnects the
  channel, also when the request failed. That is three transfers for one. The bus is held for
  all three with `I2C_SLAVE_HOLD`, so slaves with the same address behind different channels
  or multiplexers never meet.
* A disconnect that fails is tried three times, with the bus still held. Then the channel
  stays connected until the next request, and the kernel log says so. Meanwhile it can
  disturb slaves with the same address behind other multiplexers.
* A slave must not have the same address as one above the multiplexer. No driver can tell
  them apart, and this one does not look for the mistake.
* If the multiplexer does not answer, its client gets `UDI_STAT_HW_PROBLEM`, not
  `UDI_STAT_NOT_RESPONDING`, which is for its slave.
* A client cannot reach the address of the multiplexer itself.
* The chip has no ID. The bind disconnects all channels and reads that back.
* A channel with no described slave gets no driver.

## Tests

`make check-qtest GROUP=i2c-expanders` with QEMU 8.2.2: `pca9548` and `pca9546` on
`ast2600-evb`, all channels of both, and three of them in a tree. See the
[test](../../tests/qtest/i2c-expanders/README.md).

## Limits

* Never run on hardware.
* The reset pin, and the interrupts of the PCA9544 and its kind, are not supported.
