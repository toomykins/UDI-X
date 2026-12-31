# udi_versatile_i2c

The two-wire serial port of Arm's Versatile, RealView and Versatile Express boards
(`arm,versatile-i2c`): a register with a bit for SCL and one for SDA. The driver is the bus
master, bit by bit.

## Sources

The code is original. The hardware facts come from

* Linux 6.17's `i2c-versatile.c` and QEMU 8.2.2's `hw/i2c/versatile_i2c.c` and
  `bitbang_i2c.c`, for the register. Arm's manuals of the boards were not at hand,
* the I2C-bus specification (NXP's UM10204), for the times of standard mode, the arbitration
  and the way to clear a bus. Its values are given from general knowledge of it.

No Linux or QEMU code was copied.

## Interface

A `udi_gio` child of type "i2c" with the operation in
[`../common/i2c/i2c_gio.h`](../common/i2c/i2c_gio.h), a draft of version 0.9, for up to 1024
bytes. [`udi_i2cbus`](../udi_i2cbus/PROVENANCE.md) shares it between slaves. The driver
is on the platform bus and has no interrupt.

## Behaviour

* 100 kHz at most. A transaction list does one byte, 0.1 ms, and then other work has its
  turn.
* A slave may hold SCL low: 50 us are waited for in the list, and up to 35 ms more
  with a timer. Then the request fails with `UDI_STAT_TIMEOUT`.
* A one on SDA that reads as zero, in an address or a byte that is written, means that
  another master has the bus: `UDI_STAT_ABORTED`. The driver does not look for a START of
  others before its own.
* If SDA is low before the START, up to nine clocks and a STOP get it back from a
  slave that was left in the middle of a byte.
* The bind moves SCL only, which means nothing to a slave.

[`../common/platform/plat_dev.c`](../common/platform/plat_dev.h), the lower half, is written
for this driver, `udi_versatile_sysreg` and `udi_integrator_timer`, and is part of each.

## Tests

`make check-qtest GROUP=versatile-i2c` with QEMU 8.2.2: `vexpress-a9`, `versatilepb` and
`realview-eb`. See the [test](../../tests/qtest/versatile-i2c/README.md).

## Limits

* Never run on hardware, and not checked against Arm's documents. The times of the edges are from the code, not from a scope.
* Fast mode is not offered.
