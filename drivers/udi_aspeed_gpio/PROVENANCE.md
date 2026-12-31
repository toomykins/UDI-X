# udi_aspeed_gpio

A driver for the parallel GPIO controllers in ASPEED's management controllers: levels,
directions and edges of up to 228 pins.

| Device tree name | Pins | |
|---|---|---|
| `aspeed,ast2400-gpio` | 0 to 219 | W and X are only inputs, Z, AA and AB only outputs |
| `aspeed,ast2500-gpio` | 0 to 231 | W and X are only inputs |
| `aspeed,ast2600-gpio` | 0 to 207 | T and U are only inputs |
| the same, 1.8 V | 0 to 35 | |
| `aspeed,ast1030-gpio` | 0 to 167 | T and U are only inputs |

Some numbers have no pin.

## Sources

The code is original. Its frame, from bind to unbind, follows `udi_pl061`, by the same
authors. ASPEED's datasheets are not public. The hardware facts come from these files, and
no code was copied from them:

| Source | Licence | For |
|---|---|---|
| Linux 6.17 `gpio-aspeed.c`, device trees and binding | GPL, binding also BSD-2-Clause | registers, pins of each chip, command source |
| ASPEED's Zephyr 3.7 `ast10x0.dtsi` and `gpio_aspeed.c`, read in December 2026 | Apache-2.0 | the AST1030's gaps, clearing edges first |
| QEMU 9.2 `hw/gpio/aspeed_gpio.c` and the boards | GPL | what the models do |

Which pins of the AST1030 are only inputs is known from QEMU alone.

## Interface

One `udi_gio` child for all pins, with the operations in
[`../common/gpio/gpio_gio.h`](../common/gpio/gpio_gio.h), a draft of version 0.9, and one more
for edges in [`aspeed_gpio_gio.h`](aspeed_gpio_gio.h), the same as `udi_pl061`'s.

Open questions:

* Edges belong into the shared operations. Each GPIO driver now has a copy.
* The two controllers of an AST2600 have the same name. The binding demands `ngpios` for
  them. The driver wants it as the attribute `gpio_ngpios`, 208 or 36, which no host
  offers yet, and refuses an AST2600 without it.
* No device tree binding for the AST1030 was found. Zephyr's `aspeed,gpio` has another layout
  of nodes. The name here is made up after the others.
* One child stands for all pins, so two clients cannot share a controller.

## Behaviour

* Each request is one PIO transaction in the scratch space of its control block.
  Transactions run one after the other, so no two requests mix up a register.
* The driver changes outputs through the register that reads the latch. The data register
  reads the pins.
* An output gets its level before its direction, and once more after it. QEMU needs
  the second write, a chip should not.
* Pins may be under the control of the LPC bus or the coprocessor (command source). Linux
  takes them all for the CPU when it starts. This driver leaves them, reads back what it
  wrote, and answers `UDI_STAT_HW_PROBLEM`.
* An interrupt masks all pins, clears their status and notes their levels in the event
  buffer. The region unmasks them and compares the levels, as edges of masked pins may be
  lost. What is still missed is a pin that moves and is back within that time. If a request
  for edges comes in between, an edge of its pin may be reported twice.
* The bridge loses an event and its control block when that is the last one it has. Only
  several requests for edges that all come before an interrupt is served, each followed by
  an edge, get there. The driver has four and goes on with two. This was tried by hand
  with a test that enabled pins behind the driver's back: edges worked again after the first
  and the second time, and no longer after the third. The bridge needs the fix.
* Only edges raise interrupts, never levels. Several edges of a pin may become one event.
* Bind and unbind write only the interrupt enable and status registers.

## Tests

`make check-qtest GROUP=aspeed-gpio` with QEMU 8.2.2 on the machines `palmetto-bmc`,
`ast2500-evb`, `ast2600-evb` and `ast1030-evb`. See the
[test](../../tests/qtest/aspeed-gpio/README.md).

## Limits

* Never run on a real chip.
* The AST2700 has other registers and is not supported. Neither are the serial GPIO
  controllers (SGPIO).
* Debouncing, reset tolerance, level interrupts, pull resistors and the pin multiplexer
  are not offered. The last two are in the system control unit.
* Two edges of a pin before its interrupt is served leave QEMU's interrupt line up for
  good. This is a defect of the model.
* Edges are for inputs. QEMU's model has no interrupts for a pin that is an output. Whether
  a chip has is not known.
* Not tested: a register access that fails, an unbind while a register access waits for
  another one, a second client at the same time, which is refused, a new client while the
  driver stays, and, apart from the trial above, an interrupt for which the bridge has no
  control block.
