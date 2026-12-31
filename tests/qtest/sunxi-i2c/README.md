# sunxi-i2c

[`udi_mv64xxx_i2c`](../../../drivers/udi_mv64xxx_i2c/PROVENANCE.md) on three
boards: `cubieboard` has the A10's controller (`allwinner.i2c`), `orangepi-pc` four
and `bpim2u` one of the A31's kind (`allwinner.i2c-sun6i`).

    make check-qtest GROUP=sunxi-i2c

* **EEPROM**, on each board. Its content is a file that the test makes. All of it
  is read in pieces of 1 to 1022 bytes. After each write, of 1 to 1022 bytes, the
  whole file is compared. Each step on the bus takes exactly one interrupt.
* **Counted reads** of 1 and 32 bytes. Counts of 0, 33 and 255 are errors, and the
  bus works after them.
* **Orange Pi PC**: four clock dividers. A scan finds the three slaves. Four buses
  work at the same time. A temperature that the test sets through QEMU's monitor
  is read. An I/O expander refuses a byte. Of twelve requests at once the driver
  serves those that it has room for. Wrong requests never reach the bus.
* **Errors**, with both generations: injected status values, a STOP that takes
  12 ms and one that does not end, a transfer
  without interrupts, which gives up after 50 ms, and unbinding with one request on
  the bus and two in the queue. A controller that does not keep its divider is
  refused, and works when it is bound again.
* **AXP209 and AXP221**, the power management chips of the Cubieboard and the
  Banana Pi. The test has a small I2C master of its own, which it uses while the
  driver is idle. A voltage set by the driver is read with it, and 64 voltages
  the other way round. All 255 registers agree.
* **As on a chip**: the driver recognizes QEMU and has an interrupt handler for its
  model. These two cases compare the writes to the control register, from QEMU's
  trace, with those that the manuals ask for, in QEMU and with the driver made to
  believe that it is on a chip.

`make check-qtest-faults GROUP=sunxi-i2c` changes a bit in the file, in what is
written to it and in a voltage, withholds the interrupts, and leaves the
driver in the belief that it is in QEMU. Each run must fail.

The model has no bus timing, no other master and no slave that stretches the
clock. It transfers a byte at the moment of the register access. The PMICs are
only registers: there is no voltage to measure, and no UDI driver for them.
