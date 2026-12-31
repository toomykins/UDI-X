# udi_imx_uart provenance

Original code for this port (BSD-3-Clause). No code was taken from Linux, any
BSD, QEMU or any other i.MX driver.

The structure comes from this project's `drivers/udi_pl011`: the io engine, the
receive ring, flow control, the control requests, and the bridge and provider
skeletons. The registers, the PIO lists, the baud rate, the flush and the probe
are new.

## Sources of the hardware facts

NXP's reference manuals could not be downloaded without an account, so they were
not read. The facts come from:

- Linux 6.17.7, `drivers/tty/serial/imx.c`, read for facts only: register
  offsets and bits; that UCR2_SRST resets the FIFOs, the status registers, UBIR
  and UBMR, which it quotes from the manual; that reading URXD with the receiver
  off fails on the bus; that the RTS and DSR names are those of the far end.
- FreeBSD, `sys/arm/freescale/imx/uart_dev_imx.{c,h}`, for the register names and
  bits. It sets UCR2_PROE for even parity and Linux sets it for odd parity. The
  driver does what Linux does. No test here can tell which is right.
- The device trees of the five boards: addresses, interrupts, `compatible`
  strings and clocks.
- QEMU, `hw/char/imx_serial.c` of a 9.2 development version, for what the model
  does and leaves out. The tests ran on 8.2.2.

The rate is clock / RFDIV x (UBIR + 1) / (UBMR + 1) / 16. The driver finds the two
16-bit numbers with a continued fraction.

## Limits

- The clock: the UART makes its rate from the "per" clock, the second entry of
  the node's `clocks`. `plat_clock_frequency` is defined as the rate of the first
  entry, which is "ipg" here. On chips where the two differ, such as the i.MX6
  with 66 and 80 MHz, the platform code must supply the "per" rate. Otherwise all
  rates are wrong.
- DCE mode only (no `fsl,dte-mode`), so DSR, DCD and RI are not reported.
- 7 or 8 data bits, no, odd or even parity, 1 or 2 stop bits.
- No DMA, no RS-485, no infrared, no wake-up. The i.MX1 is not matched.
- FLUSH of output resets the UART if characters are in the FIFO. The reset can
  lose a character that is being received.

## Tests

`make check-qtest GROUP=imx-uart` runs this driver against the models of QEMU
8.2.2. Its [README](../../tests/qtest/imx-uart/README.md) lists the checks and what
the model leaves out. The driver has not run on real hardware.
