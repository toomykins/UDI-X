# udi_imx_spi

A driver for the enhanced configurable SPI controller (ECSPI) of Freescale/NXP
i.MX chips as an SPI master.

## Sources

The frame of the driver (bind, queues, unbind, `udi_gio` provider) is that of
[`udi_pl022`](../udi_pl022/pl022.c), by the same authors. The rest is original.
The hardware facts come from

* Linux 6.17's `drivers/spi/spi-imx.c` and the i.MX6, i.MX6UL and i.MX7 device
  trees: registers and bits, the order of the set-up, the two clocks that
  CONFIGREG needs, bursts longer than the FIFO, and the longest burst. Facts only,
* the register names and descriptions of the ECSPI chapter in NXP's i.MX
  6Dual/6Quad reference manual, as Linux and QEMU cite them. The manual itself was
  not at hand,
* QEMU 9.2's `hw/ssi/imx_spi.c`, `hw/arm/sabrelite.c`, `hw/gpio/imx_gpio.c` and
  `hw/block/m25p80.c`, for what the models do. The tests ran on QEMU 8.2.2.

No Linux or QEMU code was copied.

## Interface

One `udi_gio` child per chip select, with the operations in
[`../common/spi/spi_gio.h`](../common/spi/spi_gio.h), a draft shared by the SPI
controller drivers.

The parent is the platform bus: register set 0 and interrupt 0 of the node,
`plat_clock_frequency` for the "per" clock, and these attributes:

| Attribute | Meaning |
|---|---|
| `spi_num_cs`, `spi_cs<N>_compatible`, `spi_cs<N>_max_hz` | As in `spi_gio.h`. At most 4 chip selects |
| `spi_cs<N>_on`, `spi_cs<N>_off` | Chip select N is a pin: values for a 32-bit register, register set N + 1, that make it active and idle |
| `spi_cs<N>_mask` | The bits of that register that belong to the chip select. All if absent |

There are two kinds of chip select:

| | The controller's own output SS N | A pin with a register |
|---|---|---|
| Longest transfer | 512 bytes, one burst | 65535 bytes |
| `SPI_GIO_HOLD`, `SPI_GIO_NO_CS` | Refused: SS follows the burst | Yes |

Most boards use pins, also the Sabre Lite for its flash chip. The pin has to be
an output already. Words of 8, 16 and 32 bits are supported. `SPI_GIO_LOOP` is
refused, although the hardware has a loopback: the model does not, so it could
not be tested.

Open questions:

* As with `udi_pl022`, whether SPI deserves its own metalanguage, and that chip
  selects on pins should come from the GPIO controller's driver.
* The i.MX GPIO data register holds 32 pins and has no way to change one alone.
  The driver reads it, changes the bits of the mask and writes it back. **If
  another driver changes the same port at that moment, one change is lost.** So the
  port's other outputs must be static, until the GPIO driver offers a service.
* No device tree has `spi_cs<N>_on`, `_off` and `_mask`: a platform bus mapper has
  to derive them from `cs-gpios`. Only the test's board descriptions do so now.

## Behaviour

* At most 64 words are under way, so the receive FIFO cannot overflow. The driver
  sleeps until the transmit FIFO is empty, or for the last word until it has
  arrived. A timer covers missing interrupts and the end of the last clock.
* An interrupt that comes before the data, as with a single word that has just left
  the FIFO, brings another one with the data. It cannot repeat for nothing.
* A transfer that makes no progress in six looks of the timer ends with
  `UDI_STAT_TIMEOUT`, after about 7 ms at fast clocks.
* The controller is switched off after each transfer, except during a hold. This
  empties the FIFOs, so nothing is left over from a failure.
* There is no identification register. At bind the driver checks that the
  controller can be enabled, that its FIFOs are empty after that, and that
  PERIODREG holds a value.
* Unbind returns all requests with `UDI_STAT_TERMINATED`, deselects the device and
  switches the controller off.

## Tests

`make check-qtest GROUP=imx-spi`, see its
[README](../../tests/qtest/imx-spi/README.md).

## Limits

* Never run on hardware.
* The model has no bit rate, mode, SS timing, loopback, or thresholds, and
  transfers take no time. So only the register values for mode and clock are checked,
  and untested is: that a burst longer than the FIFO pauses without data and goes
  on (Linux relies on it), the wait for the transmit FIFO to become empty, and a
  receive overflow other than one injected by the test.
* The controller's own SS outputs are not connected to anything in QEMU, so nothing
  shows that they move.
* Below 50 kHz a device is deselected less than half a clock after the end of the
  last one.
* The test cannot unbind during `udi_buf_write`, as this host completes it at
  once. It was tried by hand, with a driver changed to delay the call.
* The i.MX51, i.MX53 and i.MX8 have the same controller and are not matched, because
  they were not tested. The CSPI of the i.MX1 to i.MX35 is a different one.
* No DMA, slave mode, SPI_RDY or active-high SS.
* The driver takes ones in STATREG's bits 8 to 31, which are reserved, for a
  controller that is gone.
* A client that keeps a chip select held stops all others. There is no
  time limit.
