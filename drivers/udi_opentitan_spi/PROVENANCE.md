# udi_opentitan_spi provenance

Original code for this port (BSD-3-Clause): OpenTitan's SPI host as a `udi_gio`
provider with the operations of `drivers/common/spi/spi_gio.h`. The checks of a
request and the clock divider come from this project's `drivers/udi_sifive_spi`. The
bus side is `drivers/common/platform`.

## Sources

- OpenTitan's register description `spi_host.hjson` and its RTL (`spi_host.sv`,
  `spi_host_fsm.sv`, `spi_host_data_fifos.sv`, Apache-2.0) at the revision that QEMU
  8.2 cites (`565e4af`): registers, FIFO depths, segment length less one, when the
  receive event comes, and what a reset does. No code was taken.
- Zephyr's device tree for OpenTitan: the name `lowrisc,opentitan-spi` and the clocks.
- QEMU's `hw/ssi/ibex_spi_host.c`, read for where the model differs. No code was
  taken from it.

## What the platform has to provide

- Register set 0, at least 0x38 bytes, 32-bit accesses.
- `plat_clock_frequency`: the core clock, 1 MHz to 1 GHz. On Earl Grey 96 MHz for host 0
  and 48 MHz for host 1.
- Interrupts 0 (`error`) and 1 (`spi_event`). The driver uses only the second and
  looks at the errors after each segment.
- The attributes of `spi_gio.h` for the device at chip select 0.
- The pins.

## Two ways to count

QEMU's model takes the length of a segment as the number of bytes, where the hardware
wants one less. It also drops the first word after a reset, always reports 0 received
words, and has no event for the receive level. At bind the driver sends a few bytes
with the outputs off and learns from STATUS which of the two it has. It refuses
anything else. In QEMU, which ignores "outputs off", 4 zero bytes may reach a
chip that is selected all the time.

## Limits

- One chip select, as Earl Grey has. More are refused.
- The first version of the block only. Later ones have another COMMAND register,
  with the length in bits 24:5. The probe is expected to refuse them, but that was
  not tried.
- Words of 8, 16 and 32 bits, one data line, highest bit first.
- No clocks without a chip select, no loop, and a hold has to begin with data:
  the controller moves the chip select only together with a clock.
- Reset is the only way to end a hold without data, or a transfer that failed or whose
  client left. The outputs are then off until the next transfer.
- Samples half a clock after the edge (FULLCYC is 0), which may be too early for a
  fast clock on a long line.
- Nothing is saved for a suspend.

## Public test

`make check-qtest GROUP=ibex` runs this driver on QEMU 8.2's `opentitan`. The path for
real hardware ran only with registers that the test changes to what the RTL does.
See the [README](../../tests/qtest/ibex/README.md).

The driver has not run on real hardware or on OpenTitan's own simulation.
