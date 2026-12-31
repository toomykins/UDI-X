# udi_i2cbus

The slaves on an I2C bus. The driver binds to the bus of any controller driver with the
interface in [`../common/i2c/i2c_gio.h`](../common/i2c/i2c_gio.h), or to a channel of a bus
multiplexer, and has one `udi_gio` child for each slave. A chip driver binds to that child
([`../common/i2c/i2c_slave.h`](../common/i2c/i2c_slave.h)).

The code is original, and so are the parts that it shares with the chip drivers:
[`i2c_client.c`](../common/i2c/i2c_client.c), the lower half of a driver for a slave, and
[`gio_children.c`](../common/gio/gio_children.c), the upper half of a driver with `udi_gio`
children and queues. The names in the description are those of Linux's device tree
bindings.

## Interface

Both headers are drafts of version 0.9. Open questions:

* I2C may deserve its own metalanguage, as i2c_gio.h says. Then this driver becomes the
  bus driver of it.
* I2C cannot be enumerated, so the host has to describe the slaves. Here it does so with
  sibling group attributes (`^i2c_slave0` and so on) on the node of the controller, which
  the controller's driver does not see. `udi_x_platform.h` does not define them yet, and no
  host takes them from a device tree. On a PCI controller there is nobody to give them.
* An attribute has 64 bytes, for the name, the place and `,ro` together, and a controller
  16 entries.
* Other properties of a slave, such as its interrupt or supplies, have no way through.

## Behaviour

* One transfer at a time is with the controller. Each child has a queue of eight, and the
  children take turns. Buffers are passed on, not copied.
* An entry that is not understood, has a reserved address or one that is taken, or is behind
  a multiplexer that is not described, is reported and ignored. The driver refuses a bus
  with no usable entry.
* It does not look whether a slave is there. That is up to the chip's driver.
* A child can hold the bus over several transfers. Nothing limits the time but the good
  manners of its driver.
* Unbinding a child returns its queued requests with `UDI_STAT_TERMINATED` and waits for the
  one on the wire, which the controller's driver ends or times out.

## Tests

`make check-qtest GROUP=i2cbus` with QEMU 8.2.2 above `udi_aspeed_i2c` and
`udi_mv64xxx_i2c`. See the [test](../../tests/qtest/i2cbus/README.md). It has not run on
hardware.
