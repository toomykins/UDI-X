# udi_bcm2835_gpio

A driver for the 54 GPIO pins of the BCM2835, BCM2836 and BCM2837, the chips of
the Raspberry Pi 1, 2, 3 and Zero (`brcm,bcm2835-gpio`): levels, functions and
pull resistors.

## Sources

The code is original. Its frame, from bind to unbind, follows
`udi_mv64xxx_i2c`, by the same authors. The hardware facts come from

* "BCM2835 ARM Peripherals", Broadcom, 6 February 2012, chapter 6,
* Linux 6.17's `pinctrl-bcm2835.c` and `bcm283x.dtsi`: the device tree name, the
  size of the block, and that a pin should pass through "input" between two
  other functions,
* QEMU 9.2's `hw/gpio/bcm2835_gpio.c`, for what the model does.

No Linux or QEMU code was copied.

## Interface

One `udi_gio` child for all pins, with the operations in
[`../common/gpio/gpio_gio.h`](../common/gpio/gpio_gio.h), a draft of version 0.9
that is meant for other GPIO controllers too. `GPIO_GIO_ALT(n)` is ALTn of the
manual, n from 0 to 5.

Open questions:

* Whether pins deserve their own metalanguage. One child stands for all pins, so
  the drivers of an LED and of a button cannot share it without a multiplexer
  above it. Nothing knows which pins are taken.
* Events. The controller can detect edges and levels and has an interrupt per
  bank. The interface has no operation for that yet, the driver does not attach
  the interrupts, and QEMU does not model them.

## Behaviour

* Each request is one PIO transaction in the scratch space of its control block.
  Transactions run one after the other, so two requests cannot mix up a function
  register, which ten pins share.
* The first level of an output is stored before the pin becomes one. A pin that
  already is an output does not become an input in between.
* Pull resistors follow the manual's sequence with two waits of "150 cycles",
  taken as 10 µs each. The setting cannot be read back.
* Neither bind nor unbind writes a register. Unbind waits for a running
  transaction, 20 µs at most, and refuses what comes later with
  `UDI_STAT_TERMINATED`.
* The bind fails if the two reserved bits of the first function register are set,
  as with a block that reads as all ones, or if the register set is too small.

## Tests

`make check-qtest GROUP=bcm2835-gpio` with QEMU 8.2.2: `bcm2835_gpio` on `raspi2b`
and `raspi0`. See the [test](../../tests/qtest/bcm2835-gpio/README.md).

## Limits

* Never run on hardware.
* Pull resistors are only tested as a sequence of register writes. The model
  ignores them.
* The model has no input lines, so the level of an input is only tested with
  injected values.
* Not tested: an unbind while a transaction runs, as the test host completes
  each at once, a transaction that fails, a second client, which is refused, and
  a platform bus that refuses the bind.
* The BCM2711 (Raspberry Pi 4) has 58 pins and other pull registers and is not
  matched.
