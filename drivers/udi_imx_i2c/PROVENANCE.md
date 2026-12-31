# udi_imx_i2c

A driver for Freescale's I2C controller, in two families of chips:

* i.MX: every chip whose device tree says `fsl,imx21-i2c`, from i.MX21 to i.MX8M,
* PowerPC: `fsl-i2c`, in MPC83xx, MPC85xx and QorIQ.

Both have the same five registers at the same offsets. The PowerPC family has a
sixth and divides the clock in another way.

## Sources

The code is original. Its frame, from bind to unbind, is that of
`udi_mv64xxx_i2c`, by the same authors. The hardware facts come from

* the i.MX25 reference manual, revision 2, chapter 29, and that of the MPC8544E,
  revision 1, chapter 11, for the registers and the order of the accesses,
* Linux 6.17's `i2c-imx.c`, `i2c-mpc.c` and device trees, for the clock dividers,
  erratum ERR007805, interrupts, and which chip belongs to which family,
* QEMU 9.2's `hw/i2c/imx_i2c.c` and `hw/i2c/mpc_i2c.c`, for what the models do.

Both manuals want TXAK set before the last but one byte is read, or before the
dummy read of a transfer of one byte, and the STOP before the last byte is read.
The driver does so. The manuals of the other chips were not looked at.

No Linux or QEMU code was copied. The dividers are hardware data: a table of 64
for the i.MX, which agrees with the i.MX25 manual, and a formula for PowerPC. The
formula leaves the filter for the wires out. It agrees with 50 of the 66 entries
that Linux has, those with the filter at its fastest, and with 48 of the 64 in the
MPC8544E manual, which has the filter as after a reset. The other 16, dividers of
1024 and less, are larger in the manual, so the bus is slower than intended there.

## Interface

One `udi_gio` child per controller, with the operation in
[`../common/i2c/i2c_gio.h`](../common/i2c/i2c_gio.h), a draft of version 0.9. The
controller works byte by byte, so every shape of transfer is offered, up to
1024 bytes in all.

Open questions, as for `udi_mv64xxx_i2c`:

* Whether I2C deserves its own metalanguage. A child stands for the whole bus, so
  drivers for two slaves cannot share it without a multiplexer above it.
* A device tree gives the speed of the bus as `clock-frequency` of the node. The
  platform bus reports that as `plat_clock_frequency`, which is meant for the
  input clock. The driver takes a value of up to 1 MHz as the bus speed. The
  input clock is then assumed to be 66.5 MHz (i.MX) or 333 MHz (PowerPC). These
  are high values, so the bus is rather too slow than too fast.

## Behaviour

* The bus runs at 100 kHz at most, or at the speed of the device tree up to 384 kHz
  (i.MX, because of ERR007805) or 400 kHz (PowerPC).
* Each byte raises an interrupt. The preprocessing takes the status and clears the
  flag, and the region makes the next step. The controller holds the clock until
  then.
* While a transfer runs, the driver looks at it every 5 ms. After 50 ms without an
  interrupt it gives up with `UDI_STAT_TIMEOUT` and resets the controller.
* A bus that another master uses is waited for, up to 50 ms. So is the end of a
  STOP, as a slave may hold the clock before it.
* After the count of a counted read, the next byte is on its way at once. If it
  must not be acknowledged, the driver has eight clocks, 80 us at 100 kHz, to say
  so. It does this in the same trans list. If the CPU is taken away in between,
  the slave sends one more byte, which is lost, and may keep SDA low.
* The MPC8544E makes the STOP by itself after a byte that is not acknowledged. The
  bus may then be free when the interrupt of the last byte comes.
* The controller always has an address as a slave. The driver sets the reserved
  address 0x7f, so that it does not answer to a general call, and refuses requests
  for this address with `UDI_STAT_NOT_SUPPORTED`: a controller must not call itself.
* Unbind returns all requests with `UDI_STAT_TERMINATED`, lets the running
  transfer finish and switches the controller off.
* The bind fails if the registers do not keep the clock divider, as with a gated
  clock, and for the MPC5200 and MPC5121. These also call themselves `fsl-i2c`, but
  have other dividers. Clocks, resets and pins are the platform bus's business.

## QEMU

Neither model raises an interrupt for a byte that nobody acknowledges, which a
chip does. The driver finds out when it looks after 5 ms. The rule holds for a chip
as well: no byte is on its way, the last one was refused, and there is no
interrupt.

QEMU 8.2.2 does not have the PowerPC family's sixth register, DFSRR, the filter
for the wires. Some chips lack it too. The driver does not touch it. With an unusual
value from the firmware the bus gets a little slower.

## Tests

`make check-qtest GROUP=imx-i2c` with QEMU 8.2.2: `imx.i2c` on `sabrelite`,
`mcimx6ul-evk`, `mcimx7d-sabre`, `kzm` and `imx25-pdk`, all 17 controllers, and
`mpc-i2c` on `mpc8544ds` and `ppce500`. See the
[test](../../tests/qtest/imx-i2c/README.md).

## Limits

* Never run on hardware.
* Arbitration loss, a busy bus and refused bytes with an interrupt are only tested
  by injected status values. After a lost arbitration nothing is retried.
* A slave that holds SDA low is not clocked free, although the MPC8544E manual has a
  procedure for it (11.5.6), and erratum A004447 of some QorIQ chips has no
  workaround. All requests fail then.
* i.MX1 and i.MX35 (`fsl,imx1-i2c`), Vybrid and Layerscape (`fsl,vf610-i2c`) and the
  LPI2C of later chips are not supported.
* Not tested: a platform bus that refuses the bind, and failed register accesses.
* No 10-bit addresses, slave mode, PEC or DMA.
