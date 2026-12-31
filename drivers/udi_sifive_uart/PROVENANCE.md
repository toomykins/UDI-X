# udi_sifive_uart provenance

Original code for this port (BSD-3-Clause): the UART of SiFive's FE310, FU540 and
FU740 as a `udi_x_serial` provider. The io engine, the receive ring, flow control
and the bridge and provider skeletons come from this project's
`drivers/udi_bcm2835_aux`. The registers, the PIO lists, the baud rate, the probe and
the idle detection are new.

## Sources

- SiFive, "FU540-C000 Manual" v1.0, chapter 13, and "FE310-G000 Manual", chapter
  "UART": registers, FIFOs, watermarks, the rate clock / (div + 1), and that a
  receiver needs a divisor of at least 16.
- Linux's binding for `sifive,uart0`, and `drivers/tty/serial/sifive.c`, read for
  facts only: nothing reports overruns or errors, and a character may still be
  in the shift register when the FIFO is empty. No code was taken from Linux.
- QEMU's `hw/char/sifive_uart.c`, read for what the model leaves out. No code
  was taken from it.

## What the platform has to provide

- Register set 0, at least 0x1c bytes, 32-bit accesses.
- `plat_clock_frequency`: the rate of `tlclk`. The driver does not follow a change
  of it.
- Interrupt 0. Without it the driver polls every 20 ms, too slowly for more than 8
  bytes in that time.
- The pins. On the FE310 they are an IOF of the GPIO block, which this driver does
  not touch.

## Limits

- 8 data bits, no parity, 1 or 2 stop bits. With `tlclk` at 500 MHz the lowest
  rate is 7630 baud.
- XON/XOFF, but no RTS/CTS and no break: the hardware has neither.
- The hardware does not report overruns, framing errors or breaks, so the
  driver's counters for them stay 0.
- FLUSH cannot clear the transmit FIFO. Up to 8 bytes that were acknowledged
  still go out.
- DRAIN and SET_LINE find out in steps of 20 ms that the line is idle.
- Unbind stops the receiver but not the transmitter, whose FIFO may still hold
  bytes.
- Nothing is saved for a suspend. `udi_channel_op_abort` is not acted on.

## Public test

`make check-qtest GROUP=sifive` runs this driver on QEMU's `sifive_u` and
`sifive_e`. See its [README](../../tests/qtest/sifive/README.md).

The driver has not run on real hardware.
