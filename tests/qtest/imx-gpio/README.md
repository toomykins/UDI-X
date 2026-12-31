# imx-gpio

[`udi_imx_gpio`](../../../drivers/udi_imx_gpio/PROVENANCE.md) on QEMU's `imx.gpio` of five
boards: `sabrelite` (i.MX6Q), `mcimx6ul-evk`, `mcimx7d-sabre`, `imx25-pdk` and `kzm`
(i.MX31, without EDGE_SEL). qtest reports the level of each output line and drives the
inputs, so the test sees the pins from outside.

    make check-qtest GROUP=imx-gpio

* `pins*`, on each board: each of the 32 inputs goes high and low alone, and so does
  each output. After each of 500 random writes, changes of direction and input levels all
  lines and registers are as the test's own record of them says. Unbinding and binding again
  change no pin.
* `edges*`, on each board: all pins with no, rising, falling and both edges report exactly
  the right ones, with one interrupt each, whether the pin is low or high at first. Pins that move while the interrupt is held back
  are all reported. An edge does not outlive a client. On `sabrelite` pins 15 and 16 are on
  different interrupts.
* `ports`: four of the seven ports of `sabrelite` work side by side.
* `registers`: QEMU's trace of register writes shows the order. A pin has its level
  before it is an output, and its interrupt is masked while that changes. An interrupt
  masks all pins until the driver has taken the edge over. Interrupts of another
  device on the line are refused. Pins, banks, functions, sizes and operations that do not exist
  are refused and write nothing.
* `inflight*`: an unbind overtakes twelve requests and an edge, or comes right after them.
* `choice`, `refused`: a description with too few registers is refused, one of an i.MX27 is not
  matched, and one whose second interrupt cannot be attached fails cleanly. Without an
  interrupt there are pins and no edges.

`make check-qtest-faults GROUP=imx-gpio` keeps the interrupts back, changes a pin behind
the driver's back, moves a pin once more and expects another order. Each run must fail.

What is different in the model:

* It looks for edges only on pins that are outputs, and never on inputs, for which they
  are meant. So the edge cases make their pins outputs and still drive them from outside.
  The interrupt of an input is in `registers`, with an injected status.
* QEMU 8.2.2 does not connect the interrupts on `mcimx7d-sabre`. The test takes them from
  the controller itself. On `mcimx6ul-evk` all pins are on the first of its two.
* A pin that becomes an input keeps its last level on the output line.
