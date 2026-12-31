# aspeed-i2c

[`udi_aspeed_i2c`](../../../drivers/udi_aspeed_i2c/PROVENANCE.md) on four boards:
`palmetto-bmc` (AST2400), `ast2500-evb`, `ast2600-evb` and `ast1030-evb`. The last
two run with the old registers and with the new ones, which `.setup` switches on
as U-Boot does.

    make check-qtest GROUP=aspeed-i2c

The six cases `ast*` bind four buses each, always with the last one, and check

* **an EEPROM** whose content is a file that the test makes. All of it is read in
  pieces of 1 to 1022 bytes. After each write, of 1 to 1022 bytes, the whole file is
  compared. One transfer writes 38 bytes and reads the next 40. The number of
  interrupts is that of the commands: 105 with the old registers for what takes 5
  packets with the new ones,
* **counted reads** of 1, 31 and 32 bytes. Counts of 0, 33 and 255 are errors, and
  the bus works after them,
* **four buses**: the speed that each timing register gives, with clocks that lead to
  the largest divisors of the new registers, a scan that finds
  exactly the slaves of the bus, and transfers on all at once,
* **a temperature** that the test sets through QEMU's monitor, the clock and TMP423
  of the Palmetto and the TMP105 of the other boards,
* **requests**: an I/O expander refuses a byte, early and late in a transfer. Of
  twelve requests at once the driver serves those that it has room for. Wrong
  requests never reach the bus.

The others:

* `shared-line`: the four buses on the one interrupt line of an AST2500, used one
  after the other. Each claims only its own interrupts.
* `errors-old`, `errors-new`: injected status values and byte counts, a transfer
  without interrupts from the start or after its first step, and unbinding with one
  request on the bus and two in the queue. After each error the bus must be free
  and the next transfer good. A bus in reset is refused. One that was left in the
  middle of a transfer is bound and works.
* `commands-old`, `commands-new`: the commands that reach the controller, from
  QEMU's trace, for six short transfers. The last byte of a read must not be
  acknowledged, also when the slave gives the count or a wrong one. The slaves in
  QEMU would not notice. `commands-old` also checks that the driver keeps the
  firmware's times for START and STOP.
* `modes`: a bus described as in Linux's device tree is refused with the new
  registers and works with the old ones. New registers with old clocks are refused,
  and the reverse. The driver does not change the mode.

`make check-qtest-faults GROUP=aspeed-i2c` changes a bit in the file, in what is
written to it and in the temperature, makes a block one byte longer, withholds the
interrupts, and leaves the controller with its old registers. Each run must fail.

In the cases with several buses at once the interrupts of the AST2400 and AST2500
come from the controller's status register, not from the line, which the model
does not drive correctly for two buses (see the driver's PROVENANCE.md).

The model has no bus timing, no other master and no slave that stretches the
clock. It transfers everything at the moment of the command.
