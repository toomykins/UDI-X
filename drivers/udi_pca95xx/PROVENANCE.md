# udi_pca95xx

Two chips with pins on an I2C bus, below [`udi_i2cbus`](../udi_i2cbus/PROVENANCE.md): the I/O
expander MAX7310 with 8 pins (`maxim,max7310`) and the LED driver PCA9552 with 16
(`nxp,pca9552`).

## Sources

The code is original. The hardware facts come from

* NXP's datasheet "PCA9552" of 2023,
* for the MAX7310, Linux 6.17's `gpio-pca953x.c`, QEMU 8.2.2's `hw/gpio/max7310.c`, and
  excerpts of the datasheet 19-2698. The whole datasheet was not at hand,
* QEMU 8.2.2's `hw/misc/pca9552.c`, for what the model does.

No Linux or QEMU code was copied.

## Interface

One `udi_gio` child for all pins, with the operations in
[`../common/gpio/gpio_gio.h`](../common/gpio/gpio_gio.h), a draft of version 0.9. A PCA9552
also has two blinkers: they are the functions `GPIO_GIO_ALT(0)` and `GPIO_GIO_ALT(1)` of a
pin, and [`pca9552_gio.h`](pca9552_gio.h) sets their rates.

Open question: LEDs may deserve a child each, with "on", "off" and "blink". The pins of an
LED driver as GPIO lets the client know that low means lit.

## Behaviour

* Neither bind nor unbind changes a pin. The bind reads what the pins do. An open pin of a
  PCA9552 is an input and a high output at once, and is taken for an input.
* The bind clears the polarity register of a MAX7310, so that a level is a level.
* A register is written as a whole, from what the driver knows. A request that failed leaves
  that as it was. The next request that changes a pin puts all others right too.
* Neither chip has pull resistors to switch. The timeout register of the MAX7310 is left
  alone.

## Tests

`make check-qtest GROUP=i2c-expanders` with QEMU 8.2.2: `max7310` and `pca9552` on
`ast2600-evb` and `orangepi-pc`. See the [test](../../tests/qtest/i2c-expanders/README.md).

## Limits

* Never run on hardware.
* QEMU 8.2.2 shows a lit LED as 1 in the input registers of a PCA9552. On the chip the pin
  is low then, and they show the pins. The driver goes by the chip, so with this QEMU
  `GPIO_GIO_OP_LEVELS` returns the complement.
* Inputs of a PCA9552 are not tested, as the model has none, and blinking only as registers.
* The bind cannot tell another chip at the address from the right one.
