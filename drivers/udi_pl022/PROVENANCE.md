# udi_pl022

A driver for the Arm PrimeCell Synchronous Serial Port (PL022) as an SPI master.

## Sources

The code is original. The hardware facts come from

* the ARM PrimeCell Synchronous Serial Port (PL022) Technical Reference Manual,
  revision r1p4, ARM DDI 0194H,
* Linux 6.17's `drivers/spi/spi-pl022.c`, for the identification of other
  makers' versions and for how boards use the port. Facts only,
* QEMU 9.2's `hw/ssi/pl022.c`, `hw/ssi/ssi.c`, `hw/sd/ssi-sd.c`,
  `hw/display/ssd0323.c`, `hw/arm/stellaris.c` and `hw/arm/highbank.c`, for what
  the models do. The tests ran on QEMU 8.2.2.

No Linux or QEMU code was copied.

## Interface

One `udi_gio` child per chip select, with the operations in
[`../common/spi/spi_gio.h`](../common/spi/spi_gio.h). That header is meant for all
SPI controller drivers and also says how a client finds its device. It is a
draft, version 0.9.

The parent is the platform bus: register set 0 and interrupt 0 of the node,
`plat_clock_frequency` for SSPCLK, and these attributes:

| Attribute | Meaning |
|---|---|
| `spi_num_cs`, `spi_cs<N>_compatible`, `spi_cs<N>_max_hz` | As in `spi_gio.h` |
| `spi_cs<N>_on`, `spi_cs<N>_off` | Values for a 32-bit register, register set N + 1, that make chip select N active and idle |
| `spi_cs<N>_dc_set`, `spi_cs<N>_command`, `spi_cs<N>_data` | A register set for the pin that tells the device commands from data, and its two values. With all three `SPI_GIO_DATA` works for this child |

There can be 5 chip selects, as the platform bus describes 6 register sets. The
registers have to be readable without side effects and must hold nothing else. A
GPIO port with a separate address for each pin, such as Arm's PL061, fits. The pin must
already be an output.

A single chip select may have no register. It is then the port's own output,
SSPFSSOUT. This goes idle between words in modes 0 and 2, and in the others
whenever the FIFO runs empty. So `SPI_GIO_HOLD` and `SPI_GIO_NO_CS` are refused
there and `SPI_LIM_F_GAPS` is set. With several chip selects each needs a
register, because SSPFSSOUT would select its device in every transfer.

Open questions:

* Whether SPI deserves its own metalanguage.
* Chip selects on GPIO pins should come from the GPIO controller's driver. The
  platform bus has no such service yet (section C of its header is a draft), so this
  driver writes the pin's register. No device tree has `spi_cs<N>_on`: a
  platform bus mapper has to derive it from `cs-gpios`, and the other
  attributes from the child nodes. Only the test's board descriptions do so now.

## Behaviour

* At most 8 words are under way, so the receive FIFO cannot overflow. The driver
  refills on the receive interrupt (4 words) and the receive timeout
  interrupt. A timer covers what has no interrupt.
* An interrupt that comes without data stays masked until the timer has looked.
* A transfer that makes no progress in six looks of the timer ends with
  `UDI_STAT_TIMEOUT`, after about 6 ms at fast clocks. The chip select goes idle
  first. The port cannot drop the words in its FIFO, so the driver waits until
  they are out. A later transfer waits about 5 ms for a port that is not idle
  and then fails with `UDI_STAT_HW_PROBLEM`, without being started.
* Words can stay in the FIFOs when the port is switched off, by firmware or by
  an unbind after a failure. The first transfer after the next bind sends them
  first, while the chip selects on pins are idle. A device on SSPFSSOUT receives them.
* Unbind returns all requests with `UDI_STAT_TERMINATED`, makes the chip selects
  idle, even in the middle of a word, and switches the port off.
* Other makers' versions, such as those of ST and LSI, have another
  identification and are refused.

## Tests

`make check-qtest GROUP=pl022`, see its
[README](../../tests/qtest/pl022/README.md).

The model differs from the hardware: transfers take no time, mode and clock have
no effect, and there is no SSPFSSOUT, receive timeout or overrun. QEMU's
`versatilepb` has no PL022.

`SPI_GIO_DATA` is tested with its user, in the
[`stellaris-oled`](../../tests/qtest/stellaris-oled/README.md) group.

## Limits

* Never run on hardware.
* Untested because the model has no such thing: that the bits on the wire
  follow the mode and clock (only the register values are checked), the receive
  timeout interrupt, and SSPFSSOUT.
* No other device has shared the interrupt line. The test only injects a masked
  status of 0, which the driver has to leave unclaimed.
* The test cannot unbind during `udi_buf_write`, as this host completes it at
  once. It was tried by hand, with a driver changed to delay the call.
* No DMA, slave mode, or Texas Instruments and Microwire frames.
* A client that keeps a chip select held stops all others. There is no
  time limit.
