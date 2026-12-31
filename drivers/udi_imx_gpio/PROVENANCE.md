# udi_imx_gpio

A driver for the GPIO controller of the i.MX family from the i.MX31 on
(`fsl,imx31-gpio`, `fsl,imx35-gpio`): 32 pins with levels, directions and edges. A chip
has three to seven of them, and each is a device of its own.

## Sources

The code is original. Its frame, from bind to unbind, follows `udi_pl061` and
`udi_bcm2835_gpio`, by the same authors. The hardware facts come from

* Linux 6.17's `gpio-mxc.c`, its binding `fsl-imx-gpio.yaml` and the device trees of the
  i.MX25, 31, 6Q, 6UL and 7D: registers, the codes of ICR, which chips have EDGE_SEL
  and which have two interrupts, and how to see both edges without EDGE_SEL,
* QEMU 9.2's `hw/gpio/imx_gpio.c` and the `fsl-imx*.c` boards, for what the model does.

No Linux or QEMU code was copied. NXP's reference manuals were not at hand. What the
two sources do not say is therefore an assumption, such as that DR returns the latch of
an output and the pin of an input on every chip.

## Interface

One `udi_gio` child for all pins, with the operations in
[`../common/gpio/gpio_gio.h`](../common/gpio/gpio_gio.h), a draft of version 0.9, and one more
for edges in [`imx_gpio_gio.h`](imx_gpio_gio.h).

Open questions:

* Edges belong into the shared operations. The one here has the number and the meaning
  of `udi_pl061`'s.
* Whether pins deserve their own metalanguage. One child stands for all pins, so
  the drivers of a button and of a power switch cannot share it without a multiplexer.
* Which pins the multiplexer (IOMUXC) gives to the controller, and their resistors, are
  the platform's business. Nothing connects the two.

## Behaviour

* Each request is one PIO transaction in the scratch space of its control block.
  Transactions run one after the other, so no two requests mix up a register.
* The first level of an output is stored before the pin becomes one.
* Only edges are offered, never levels. EDGE_SEL reports both edges of a pin. The
  i.MX31 has none, so there the pin waits for the level that it does not have, and then
  for the other one.
* The interrupt preprocessing masks all pins. The region then takes the edges over and
  unmasks them. The controller keeps the edges of that time. Several of one pin may
  become one event.
* One interrupt or two, for pins 0 to 15 and 16 to 31, are handled alike. Without
  any there are pins and no edges.
* Bind and unbind write only the interrupt mask and status.

## Tests

`make check-qtest GROUP=imx-gpio` with QEMU 8.2.2: `imx.gpio` on `sabrelite`,
`mcimx6ul-evk`, `mcimx7d-sabre`, `imx25-pdk` and `kzm`. See the
[test](../../tests/qtest/imx-gpio/README.md).

## Limits

* Never run on hardware.
* QEMU looks for edges only on pins that are outputs, the opposite of what it means to
  do. The edge of an input is only tested with an injected status.
* LEVELS returns what an output was told to be. A short circuit or an open drain does not
  show.
* A suspend changes nothing, and a chip that loses the registers in it is not set up
  again. Wake-up is not offered.
* The clock gate of the controller has to be open before the driver binds.
* The i.MX35, 5x and 8 name `fsl,imx35-gpio` too and should work. They were not tried. The
  i.MX1, 21 and 27 have other registers and are not matched.
* Not tested: a client that keeps an event, a register access that fails, a second
  client, which is refused, and a platform bus that refuses the bind.
* The test environment runs a register list at once, so no unbind has met a request
  inside the driver yet. Those of the test were still on their way to it, or answered.
