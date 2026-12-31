# udi_pl061

A driver for the GPIO controller ARM PrimeCell PL061 (`arm,pl061`) and its variant in
Luminary Micro's, later TI's, Stellaris microcontrollers (`ti,stellaris-gpio`): eight
pins with levels, functions and edges, and pull resistors on the Stellaris.

## Sources

The code is original. Its frame, from bind to unbind, follows `udi_bcm2835_gpio`
and `udi_mv64xxx_i2c`, by the same authors. The hardware facts come from

* "ARM PrimeCell General Purpose Input/Output (PL061) Technical Reference Manual",
  ARM DDI 0190B,
* "Stellaris LM3S6965 Microcontroller Data Sheet", Texas Instruments, SPMS144I, chapter
  "General-Purpose Input/Outputs (GPIOs)",
* Linux 6.17's `gpio-pl061.c`, for the order of direction and level,
* QEMU 9.2's `pl061.c`, `gpio_key.c`, `gpio_pwr.c`, `virt.c` and `stellaris.c`, for what
  the models do and what hangs on them.

No Linux or QEMU code was copied. The name `ti,stellaris-gpio` is Zephyr's. Linux has none.

## Interface

One `udi_gio` child for all pins, with the operations in
[`../common/gpio/gpio_gio.h`](../common/gpio/gpio_gio.h), a draft of version 0.9, and one more
for edges in [`pl061_gio.h`](pl061_gio.h).

Open questions:

* Edges belong into the shared operations. The one here, with `udi_gio_event_ind` and
  the pin as the event code, is a proposal. Its number is out of the way of theirs.
* Whether pins deserve their own metalanguage. One child stands for all pins, so the
  drivers of a button and of a power switch cannot share it without a multiplexer.

`gpio-key` and `gpio-pwr` are not controllers but what QEMU connects to the pins.
A power button is an edge on pin 3 of `virt`, and a power switch is an output. Nothing
here binds to the device tree's `gpio-keys`, `gpio-poweroff` and `gpio-restart`.

## Behaviour

* The identification registers tell the variants apart, not the name. A block
  with another identity is not written to.
* Each request is one PIO transaction in the scratch space of its control block.
  Transactions run one after the other, so no two requests mix up a register.
* The chip stores no level for an input. A pin that becomes an output therefore has
  its old level for the moment between two register writes. A pin that comes from the
  alternate function does not.
* Only edges raise interrupts, never levels. The preprocessing clears them and masks all
  pins until the region has taken them over. The controller keeps the edges of that
  time. Several of one pin may become one event.
* On the Stellaris, setting a function also makes the pin digital. The driver reads the
  alternate function back, as some pins are locked, and never unlocks one. The port's
  clock (RCGC2) has to run before the driver binds.
* Bind and unbind write only the interrupt mask and clear registers.

## Tests

With QEMU 8.2.2:

* `make check-pl061-arm64`: AArch64 `virt`, and with `secure=on`. See the
  [group](../../host/minikernel/groups/pl061/README.md).
* `make check-qtest GROUP=pl061`: Arm `virt` and `lm3s6965evb`. See the
  [test](../../tests/qtest/pl061/README.md).

## Limits

* Never run on hardware.
* The alternate function and digital enable are only tested as register writes. The models
  do nothing with them.
* Drive strength, open drain, slew rate and the analog function are not offered.
* Level interrupts are not offered.
* The secure controller's interrupt line is attached. No pin that could raise it moves.
* Not tested: a client that keeps an event, a register access that fails, a second
  client, which is refused, and a platform bus that refuses the bind or the interrupt.
