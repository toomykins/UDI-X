# udi_aspeed_smc

A driver for the flash memory controller (FMC) and the SPI controllers of ASPEED's
AST2400, AST2500, AST2600 and AST1030.

## Sources

The code is original. ASPEED's datasheets are not public, so the hardware facts come
from

* Linux 6.17's `drivers/spi/spi-aspeed-smc.c`, its binding
  `aspeed,ast2600-fmc.yaml` and the device trees `aspeed-g4.dtsi`, `-g5` and
  `-g6`: registers, clock divisors, windows and addresses,
* U-Boot 2023.10's `drivers/spi/spi-aspeed-smc.c`, for the same and DMA,
* ASPEED's Zephyr 2.6, `drivers/spi/spi_aspeed.c` and `ast10x0.dtsi`, for the
  AST1030,
* QEMU 8.2.2's `hw/ssi/aspeed_smc.c`, `hw/block/m25p80.c` and `hw/arm/aspeed*.c`,
  for what the models do.

Facts only. No Linux, U-Boot, Zephyr or QEMU code was copied.

## Interface

One `udi_gio` child per chip select, with the limits, settings and holds of
[`../common/spi/spi_gio.h`](../common/spi/spi_gio.h) and the operations in
[`../common/spi/spi_flash_gio.h`](../common/spi/spi_flash_gio.h):

* `SPI_GIO_OP_SEND` and `SPI_GIO_OP_RECEIVE`, because the controller has one
  direction at a time,
* `SPI_GIO_OP_READ_FLASH`, a whole read command by the controller itself,
  through its window onto the chip or by DMA.

Both headers are drafts, version 0.9.

The parent is the platform bus: register set 0 is the registers, 1 the memory
window, interrupt 0 the end of DMA (optional), `plat_clock_frequency` the AHB clock.
`spi_num_cs`, `spi_cs<N>_compatible` and `spi_cs<N>_max_hz` are as in
`spi_gio.h`. The driver needs `plat_reg1_base`, as the DMA engine and the
windows' registers take addresses.

`aspeed,ast1030-fmc` and `aspeed,ast1030-spi` are our names. Linux has no binding for
this chip, and Zephyr says `aspeed,spi-controller` for all of them.

Open questions:

* `spi_gio.h` says that every controller offers the same operations. This one
  cannot do `SPI_GIO_OP_XFER` with data. A client has to look at
  `SPI_LIM_F_HALF`.
* Whether SPI, or flash chips behind such a controller, deserve a metalanguage.

## Behaviour

* SEND and RECEIVE use user mode, 256 bytes in each trans list. READ_FLASH uses
  the window. From 256 bytes on it uses DMA if there is an engine, 16 KiB at a
  time. Reads beyond the chip select's window use user mode.
* The fastest clock is a sixth of the AHB clock. Above a fifth the controller
  needs a read delay that has to be found by experiment, which this driver does
  not do.
* On the AST2600 and AST1030 later chip selects may have no window after
  reset. If a needed one is closed, the driver gives each an equal power
  of two, and puts the registers back at unbind. Windows that are all open stay as they are.
* These chips share the DMA engine with others. The driver asks for it and
  waits about 1.6 ms. Without it, the processor does the rest of that request.
* A DMA transfer without an interrupt is found by a timer. One that does not end
  is stopped, the processor reads instead, and the driver does not use DMA again
  until the next bind. The same holds if the engine's address register does not
  keep the address of our memory. It may only leave out the bit that all of the
  RAM's addresses have.
* The length register means 4 bytes more than its value on the older chips,
  1 more on the newer, and none in QEMU 8.2. The driver rounds up and leaves
  room for a word.
* A controller that does not keep its settings is reported with
  `UDI_STAT_HW_PROBLEM`, one that reads as all ones with
  `UDI_STAT_NOT_RESPONDING`.
* Unbind returns all requests with `UDI_STAT_TERMINATED`, stops DMA and makes
  the chip selects idle.

## Tests

`make check-qtest GROUP=aspeed-smc`, see its
[README](../../tests/qtest/aspeed-smc/README.md).

## Limits

* Never run on hardware.
* Mode 0 on one data line only: no dual or quad reads, loopback, or clocks
  without a chip select. No writes through the window; programming uses SEND.
* The models ignore the clock, and their transfers take no time. Only the
  register values are checked.
* QEMU connects no interrupt for SPI1 and SPI2, so there the timer finds the end of DMA.
* In user mode QEMU 8.2 recognises fast read commands and generates the dummy
  bytes itself. It takes the number of address bytes from a register instead of
  from the command. READ_FLASH sets that register. A client that sends such a command
  with 4 address bytes with SEND gets wrong data in QEMU.
* The test cannot unbind in the middle of SEND or RECEIVE, only before and after,
  because nothing comes between their steps on this host. DMA reads are
  interrupted after each piece.
* That the hold ends when its client goes away while it waits for the limits was
  seen only with a driver changed to answer late.
* No other device has shared the interrupt line. The test only injects a
  status without the DMA bit.
* A client that keeps a chip select held stops all others. There is no
  time limit.
