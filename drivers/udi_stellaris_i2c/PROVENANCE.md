# udi_stellaris_i2c

The I2C master of the Stellaris LM3S microcontrollers of Luminary Micro, later TI. It
matches `compatible` `ti,lm3s-i2c`, a name of this project's: there is no device tree binding
for it. The slave half of the controller is not used.

## Sources

The code is original. The hardware facts come from

* "Stellaris LM3S6965 Microcontroller Data Sheet", TI, SPMS144I, revision of July 2014,
  chapter 14;
* the I2C part of `hw/arm/stellaris.c` in QEMU, read to learn what the model does and
  leaves out. No QEMU code was copied.

## Interface

A `udi_gio` child of type "i2c" with the operation in
[`../common/i2c/i2c_gio.h`](../common/i2c/i2c_gio.h), a draft of version 0.9, for up to 1024
bytes. [`udi_i2cbus`](../udi_i2cbus/PROVENANCE.md) shares it between slaves. The driver
is on the platform bus: register set 0, interrupt 0 and `plat_clock_frequency`, the system
clock. Without the last, 50 MHz are assumed, the highest, so that SCL is never too fast.

## Behaviour

* 100 kHz at most, and one interrupt for each byte. If none comes the driver looks at the
  controller after a millisecond, and again until 35 ms have passed. Then the request fails
  with `UDI_STAT_TIMEOUT` and the controller is reset.
* A slave that refuses its address or a byte is `UDI_STAT_NOT_RESPONDING`, and STOP follows.
* Arbitration that is lost while the bus is busy is `UDI_STAT_ABORTED`. If the bus is free
  then, it is taken as a missing slave: that is what QEMU reports for one.
* The controller always moves a byte after an address, so SMBus Quick Command is
  `UDI_STAT_NOT_SUPPORTED`.
* The bind ends a transfer that firmware has left open, and unbind switches the master off.

## Limits

* It has not run on hardware. Fast mode is not offered.
* Clock gating, reset and the pins (open drain, alternate function) are left to firmware.
  `udi_stellaris_sysctl` can switch the first two.
* QEMU's model ignores a repeated START, so a slave does not learn there that a read
  follows a write. Memories and other slaves that do not need to know work.
* The model is never busy, has no refused bytes and no other master. Those paths ran only
  with false values for the driver's reads.

## Tests

`make check-qtest GROUP=stellaris-i2c` with QEMU 8.2.2, device `stellaris-i2c` on
`lm3s6965evb` and `lm3s811evb`. See the [test](../../tests/qtest/stellaris-i2c/README.md).
