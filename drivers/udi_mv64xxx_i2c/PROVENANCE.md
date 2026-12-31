# udi_mv64xxx_i2c

A driver for the I2C controller (TWI) of Allwinner SoCs, in both generations:
A10 (`allwinner,sun4i-a10-i2c`, also A13 and A20) and A31
(`allwinner,sun6i-a31-i2c`, also H3, R40 and others that name it as a
fallback). Linux calls the family `mv64xxx`, after the Marvell bridges with the
same core. Marvell's register map is another one and not supported.

## Sources

The code is original. Its frame, from bind to unbind, follows `udi_i801`, by the
same authors. The hardware facts come from

* the Allwinner A20 user manual, revision 1.0, section 6.2, and the H3 datasheet,
  V1.2, section 8.1. They differ in how INT_FLAG is cleared: by writing 0 on the
  A20 and 1 on the H3. The A10 manual was not at hand,
* Linux 6.17's `i2c-mv64xxx.c` and device trees, for names, interrupts and which
  chip belongs to which generation,
* QEMU 9.2's `hw/i2c/allwinner-i2c.c` and `hw/misc/axp2xx.c`, for what the models
  do.

No Linux or QEMU code was copied.

## Interface

One `udi_gio` child per controller, with the operation in
[`../common/i2c/i2c_gio.h`](../common/i2c/i2c_gio.h), a draft of version 0.9. The
controller works byte by byte, so every shape of transfer is offered, up to
1024 bytes in all.

Open questions:

* Whether I2C deserves its own metalanguage. A child stands for the whole bus,
  so drivers for two slaves cannot share it without a multiplexer above it. For
  this reason there is no driver for the AXP power management chips either.
* A device tree gives the speed of the bus as `clock-frequency` of the node. The
  platform bus reports that as `plat_clock_frequency`, which is meant for the
  input clock. The driver takes a value of up to 1 MHz as the bus speed, and
  then assumes an input clock of 24 MHz.

## Behaviour

* The bus runs at 100 kHz or just below, or at the speed of the device tree up to
  400 kHz.
* Each step on the bus (START, address, byte) raises an interrupt. The
  preprocessing takes the status and masks the interrupt, and the region makes
  the next step. The end of a STOP raises none and is polled: for 0.1 ms, and then,
  as a slave may hold the clock before it, once in a millisecond for 50 to 100 ms.
* A step without an interrupt for 50 to 100 ms ends the transfer with
  `UDI_STAT_TIMEOUT` and resets the controller. So do a bus error or an
  unexpected status, with `UDI_STAT_HW_PROBLEM`.
* Unbind returns all requests with `UDI_STAT_TERMINATED`, lets the running
  transfer finish and switches the controller off.
* The bind fails if the registers do not keep the clock divider, as with a gated
  clock. Clocks, resets and pins are the platform bus's business.

## QEMU

The manuals say that the interrupt line is low while INT_EN is 0. QEMU's model
lowers it only when INT_FLAG is cleared, so a masked interrupt would come again
for ever. For the model the preprocessing clears INT_FLAG as well, which has no
other effect there. On a chip it would send the bus on with a wrong byte. The
driver therefore tells the two apart when it binds: it writes to the read-only
bits for the state of the wires in the line control register, and in the
model these are plain memory.

The model also reports a refused read address as a refused write address (20h,
not 48h), and does not clear the soft reset bit by itself.

## Tests

`make check-qtest GROUP=sunxi-i2c` with QEMU 8.2.2: `allwinner.i2c` on
`cubieboard`, `allwinner.i2c-sun6i` on `orangepi-pc` and `bpim2u`. See the
[test](../../tests/qtest/sunxi-i2c/README.md).

## Limits

* Never run on hardware.
* The handler for chips is only tested on the model, with interrupts by edge.
* A slave that holds SDA low is not clocked free. All requests time out then.
* Arbitration loss and bus errors are only tested by injected status values. After
  a lost arbitration nothing is retried.
* Not tested: a platform bus that refuses the bind, and an interrupt that comes
  just as the timer expires.
* No 10-bit addresses, slave mode, or PEC, and no use of the offload engine or
  FIFO that some relatives have.
