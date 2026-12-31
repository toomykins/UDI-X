# pl061

[`udi_pl061`](../../../drivers/udi_pl061/PROVENANCE.md) on QEMU's `pl061` of Arm
`virt` and `pl061_luminary` of the `lm3s6965evb`. qtest reports the level of each
output line and drives the inputs, so the test sees the pins from outside.

    make check-qtest GROUP=pl061

* `pins`, `stellaris-pins`: each input goes high and low alone, and so does each output.
  All 256 patterns are on the outputs. After each of 600 random writes, changes of
  function, and input levels or pull resistors, all lines and registers are as the test's
  own record of them says. Unbinding and binding again change no pin.
* `edges`, `stellaris-edges`: all eight pins with no, rising, falling and both edges
  report exactly the right ones. Pins that move while the interrupt is held back
  give one event each. An edge does not outlive a client. On `virt` the interrupt
  comes through the GIC, on the `lm3s6965evb` from the masked status register.
* `power-key`: `system_powerdown` moves pin 3 up through QEMU's `gpio-key`, and down
  again after 100 ms.
* `buttons`: the five buttons of the `lm3s6965evb`, pressed with QMP, are events of the
  right pin on the right one of two ports.
* `registers`: QEMU's trace of register writes shows the order. A pin has its direction
  and level before the alternate function lets go of it, never two resistors,
  and its interrupt is masked while that changes. An interrupt masks all pins until the
  driver has taken the edge over. Interrupts of another device on the line are refused, and
  edges that nobody asked for stay where they are. Pins, banks, functions, sizes and
  operations that do not exist are refused and write nothing. A block with another
  identity is refused and not written to.
* `lock`: a pin whose alternate function is locked keeps it, and the driver says so.
* `inflight`: an unbind overtakes twelve requests and an edge, or comes right after them.
* `choice`: of three descriptions, one with too few registers and one of a PL011 are
  refused. Without an interrupt there are pins and no edges.

`make check-qtest-faults GROUP=pl061` keeps the interrupts back, changes a pin behind the
driver's back, moves a pin once more, presses another button, expects another order
and does not lock the pin. Each run must fail.

What the models leave out: the alternate function does nothing, drive strength, slew
rate and digital enable are memory. The lock wants 0x0acce551 instead of the chip's
0x1acce551. A pin without a resistor keeps its last level. The buttons' idle level is lost
in the reset, so the test presses each once before it counts.
