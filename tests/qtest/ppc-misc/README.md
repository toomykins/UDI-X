# ppc-misc

[`udi_ppc_soc`](../../../drivers/udi_ppc_soc/PROVENANCE.md) on QEMU's `mpc8xxx_gpio`,
`ppc4xx-i2c`, `ppc405-gpt` and `ref405ep-fpga`, and
[`udi_syscon_power`](../../../drivers/udi_syscon_power/PROVENANCE.md) on `mpc8544-guts`.

    make check-qtest GROUP=ppc-misc

GPIO, on `ppce500`. qtest drives the inputs and reports the output lines.

* `pins`: each input and output (but pin 0) goes high and low alone. After each of 500 random
  steps all registers and lines are as the test's own record says. A pin has its level before
  it is an output. Unbinding and binding change no pin.
* `edges`: each pin reports exactly its own edges, with one interrupt each. 32 pins that
  move while the interrupt is held back are all reported. An interrupt without a cause is not
  claimed. An edge from before SET_EDGES or from before the client is not reported. Wrong
  requests change nothing.
* `power-pin`: pin 0 high switches the machine off.
* `gpio-inflight`, `gpio-no-irq`, `gpio-refused`: an unbind overtakes eight requests and two edges.
  A client that goes alone leaves no pin watched.
  Without an interrupt there are no edges. A node with too few registers and one of an ARM chip
  are refused.

I2C, on `ref405ep` and both buses of `sam460ex`:

* `iic-ref405ep`, `iic-sam460ex`: 1 to 1022 bytes are read from and written to two EEPROMs, whose
  image files are compared. A write and a read are one transfer. Blocks with their length in
  front.
* `iic-board`: the memory module's description and the clock that `sam460ex` has itself.
* `iic-errors`: an address without a slave, and with injected register values a byte that is not acknowledged, a
  part that ends early, a lost arbitration and a slave that never ends. After each the bus works. Lost
  interrupts only cost time. Wrong lengths and requests are refused.
* `iic-inflight`: an unbind with the bus standing still. The transfer that had begun is
  completed, and the others never start.
* `iic-refused`: no clock, or one that is too slow.

Timers, on `ref405ep`:

* `gpt-refused`: the driver refuses QEMU's model, whose counter stands still.
* `timers`, `timers-late`, `timers-inflight`: **not QEMU's model but a stand-in** in
  [`gpt.c`](gpt.c), written from the 405EP manual. All five timers run once and repeatedly, agree
  with the clock over a wrap of the counter and with late interrupts, expire although they
  are set too late, and are off after an unbind, also of the client alone.

Others:

* `fpga`, on `ref405ep`: register 1 takes all values, and updates change only their bits. Register 0 is
  constant in the model, so the test looks at what is written to it.
* `guts-mpc8544ds`, `guts-ppce500`: the reset register resets the machine, as QMP reports. Binding
  and wrong requests do not.

`make check-qtest-faults GROUP=ppc-misc` moves a pin once more, changes a register or an image file, keeps the
interrupts back, lets the counter run 1% faster and asks for another operation. Each run must fail.

What is different in the models:

* `mpc8xxx_gpio` does not drive the line of a pin that becomes an output until its level
  changes. It knows "falling edges only" for pins 27 to 31, and reports both edges of the
  others, for which the test only looks at the register.
* `ppc4xx-i2c` raises no interrupt when nobody acknowledges an address, and does not say why a
  transfer failed. It ends the transfer after each byte that it reads from the addresses 0x50 to
  0x57, so the test has an EEPROM outside of them too.
* `mpc8544-guts` ends QEMU 8.2.2 under qtest when some of its registers are read. The driver
  reads none.
