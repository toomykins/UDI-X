# udi_sifive_spi provenance

Original code for this port (BSD-3-Clause): the SPI controller of SiFive's FE310,
FU540 and FU740 as a `udi_gio` provider with the shared operations of
[`spi_gio.h`](../common/spi/spi_gio.h). The skeleton comes from this project's
`drivers/udi_pl022`. The registers and PIO lists are new.

## Sources

- SiFive, "FU540-C000 Manual" v1.0, chapter 16, and "FE310-G000 Manual", chapter 18.
- Linux's binding `spi-sifive.yaml`, for the names, and `drivers/spi/spi-sifive.c`, for
  facts: which controllers show flash as memory, and the watermarks. No code was
  taken from it.
- QEMU's `hw/ssi/sifive_spi.c` and `hw/riscv/sifive_u.c`, read for what the model
  leaves out. No code was taken from them.

## What the platform has to provide

- Register set 0, at least 0x78 bytes, 32-bit accesses, and interrupt 0.
- `plat_clock_frequency`: tlclk, at least 1 MHz.
- `spi_num_cs`, `spi_cs<N>_compatible` and `spi_cs<N>_max_hz` as in `spi_gio.h`. The
  driver takes up to 8 chip selects, and refuses more than the controller has.

## Behaviour

- One data line, highest bit first. A frame has 1 to 8 bits. Words of 16 and 32 bits
  are sent as frames of 8, which look the same on the wire. Others are refused with
  UDI_STAT_NOT_SUPPORTED, as is SPI_GIO_LOOP, which the hardware does not have.
- The controller drives the chip select. The manual has it become active with the
  first frame, so an empty transfer with SPI_GIO_HOLD shows on real hardware only
  when data follows.
- At most 8 frames are under way, so the receive FIFO cannot overflow. A timer finishes
  transfers whose interrupts do not come.
- A transfer without progress for about 6 ms at fast clocks fails with
  UDI_STAT_TIMEOUT. The chip select goes idle first.
- While the driver is bound, a flash chip is not visible as memory (FCTRL is 0). Code
  that runs from there must not use this driver. Unbind restores FCTRL, the clock, the
  mode and the frame format that it found.

## Limits

- The delays between chip select and clock (DELAY0, DELAY1) stay as they are.
- No dual or quad transfers.
- An idle controller cannot be told from one that still shifts its last frame. That
  matters only right after bind, if firmware has not waited.

## Public test

`make check-qtest GROUP=sifive` runs this driver on both used controllers of QEMU's
`sifive_u`. See its [README](../../tests/qtest/sifive/README.md). The model has
no timing, ignores mode, clock and frame length, and has no flash window, so FCTRL
is not tested. Its `sifive_e` has no SPI controller behind the registers, so the
FE310's is untested.

The driver has not run on real hardware.
