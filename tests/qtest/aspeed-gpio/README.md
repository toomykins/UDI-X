# aspeed-gpio

[`udi_aspeed_gpio`](../../../drivers/udi_aspeed_gpio/PROVENANCE.md) on QEMU's five models:
the AST2400 of `palmetto-bmc`, the AST2500 of `ast2500-evb`, both controllers of the
AST2600 on `ast2600-evb`, and the AST1030 of `ast1030-evb`. The models have a QOM
property for each pin. The test reads and sets these through QEMU's monitor, so it
sees the pins from outside.

    make check-qtest GROUP=aspeed-gpio

For each controller:

* `*-pins`: every input goes high and low alone. Every output starts high and goes low,
  as the property and the model's output line show. Requests for all pins from 0 to 255
  work exactly if the pin exists and can do it. After each of 800 random writes,
  changes of function and levels from outside, the levels, directions and latches
  of all banks are as the test's own record says. At the end the properties of all
  pins agree. Pins that do not exist read as low even if the register has them high.
  Unbinding and binding again change no pin.
* `*-edges`: every input with no, rising, falling and both edges reports exactly the
  right ones through the board's interrupt controller. A pin of each group that
  moves while the interrupt is held back gives one event each. No edge outlives a client.

The others:

* `both`: the two controllers of the AST2600 at once have their own pins, edges and
  interrupts.
* `window`: pins that move after an interrupt has masked them and before the driver has
  taken it over are reported all the same, in the right direction.
* `registers`: QEMU's trace of register writes shows the order. The level comes before the
  direction, a pin's interrupt is masked while it changes, and all pins are masked while an
  edge is taken. Interrupts of another device on the line are refused. Wrong requests
  write nothing, and neither do bind and unbind apart from the interrupts.
* `owner`: a group of pins that the LPC bus controls stays as it is, and the driver
  says so.
* `inflight`: an unbind overtakes twelve requests and an edge, or comes after them. One comes
  while the client has an event. An edge that waits is dropped when the client gives up its pin.
* `choice`, `refused`: of five descriptions, those with too few registers or a missing or wrong
  number of pins are refused. Without an interrupt there are pins and no edges. One that
  cannot be attached fails the bind.

`make check-qtest-faults GROUP=aspeed-gpio` keeps the interrupts back, changes a pin
behind the driver's back, moves a pin more or less than expected, expects another order
and leaves the pins to the CPU. Each run must fail.

What the models leave out or do differently:

* A pin that becomes an output keeps its level until its data register is written again.
  The driver does that for the models' sake, so nothing here shows that a chip starts
  with the right level. The order in `registers` is all there is.
* Edges of masked pins are lost. Whether a chip notes them is not known.
* A second edge of a pin before its interrupt is cleared keeps the interrupt line up for good.
  No driver can clear it, so the test moves each pin only once while it holds
  interrupts back.
* The pins that are only outputs on an AST2400 say so after the first write to their
  direction register.
* There is no pin multiplexer, no debouncing and no LPC bus or coprocessor behind the command
  source.
