# udi_samsung_uart provenance

A `udi_x_serial` provider for the UART of the Samsung Exynos 4210
(`samsung,exynos4210-uart`).

## Origin of the code

Original code of this project, BSD-3-Clause. The io engine, receive ring,
control-request state machine, suspend and the bridge and provider skeletons are
adapted from [`udi_cadence_uart`](../udi_cadence_uart/PROVENANCE.md),
[`udi_pl011`](../udi_pl011/PROVENANCE.md) and
[`udi_uart16550`](../udi_uart16550/PROVENANCE.md) by the same authors. The
register access, baud rate, error, break and modem line handling are new. No code
was taken from the sources below.

## Hardware facts

* Samsung S3C2416X user's manual, chapter 14 (UART), for the older relative with
  64-character FIFOs: line format, control, FIFO control, modem and error bits, the
  divisor and that its fraction has no effect with a divisor of 1, that the
  error bits belong to the character at the head of the FIFO, that a break lasts
  one frame and its bit clears itself, and byte access to UTXH and URXH.
* Linux 6.17.7 `drivers/tty/serial/samsung_tty.c` and
  `include/linux/serial_s3c.h` (GPL, read for facts), for what differs in
  the Exynos: the layout of UFSTAT, the trigger fields of UFCON, UINTP and UINTM,
  UFRACVAL, writing 1 to the timeout bit of UTRSTAT, and the FIFO sizes. Its device
  tree gave addresses, interrupts and names.
* QEMU `hw/char/exynos4210_uart.c` (GPL, read for the behaviour of the model):
  that trigger levels are eighths of the FIFO, and the timeout field of UCON.
* No copy of the Exynos 4210 manual was available. These are assumptions
  that nothing here checks: that the automatic flow control's RTS level scales
  with the FIFO as the S3C2416's does, that bits 31:25 of UFSTAT read as zero, and
  that the FIFOs keep their characters while UCON disables both directions, as it
  does for a change of the line settings.

## Tested

`make check-qtest GROUP=exynos-uart`, QEMU 8.2.2, UART 0 and 1 of `smdkc210`, 2 and
3 of `nuri`. The [README](../../tests/qtest/exynos-uart/README.md) lists the
checks and what the model leaves out. No real board has run this driver.

## Limits

* A BREAK request sends one break of one frame, whatever length is asked for. The
  driver then holds its output for that length. The controller cannot do more.
* RTS and CTS are the only modem lines, so `UDI_X_SERIAL_CAP_MODEM` is not
  offered. Channel 3 has neither on the S3C2416, and probably here. The driver
  cannot tell channels apart: do not ask for RTS/CTS there.
* The FIFO is reported as 16 characters, the least that a channel has.
* No DMA, infrared mode, loopback, 1.5 stop bits, RS-485, 9 bits or wake.
* A rate more than 3 % off is refused, and one more than 2 % off is logged.
  Below 32 clocks per bit only 16 is possible.
* CTS changes are seen by the 20 ms poll.
* What firmware still has in the transmit FIFO at bind is lost.
* The clocks, reset and pins must be set up already, as with any platform
  device here. The driver needs `plat_clock_frequency`, the rate of the UART's
  baud clock (`clk_uart_baud0` in the device tree, its second clock, not the first).
* Other SoCs with this block (`samsung,s5pv210-uart` with another fraction
  register, later Exynos with 32-bit data registers) are not matched.
* SUSPEND, RESUME and a register access that fails on the bus are untested.

QEMU 8.2.2 loses the content of a receive FIFO when the last entry is filled:
its count wraps to 0. A guest cannot prevent this.
