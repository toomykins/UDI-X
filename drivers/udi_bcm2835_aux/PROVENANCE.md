# udi_bcm2835_aux provenance

Original code for this port (BSD 3-clause). The driver binds the mini UART
("UART1") of the BCM2835, BCM2836 and BCM2837 as a `udi_x_serial` provider.
The two SPI masters of the same block are not driven.

## Sources

- Broadcom, "BCM2835 ARM Peripherals" (2012), 2.1 and 2.2: the registers, the
  8-byte FIFOs, the baud rate, core clock / (8 x (register + 1)), and what the
  UART lacks.
- The errata at <https://elinux.org/BCM2835_datasheet_errata>. The driver
  follows them where the datasheet is wrong:
  - In IER bit 0 enables the receive and bit 1 the transmit interrupt, and bits
    3:2 must be set for receive interrupts.
  - 8 data bits take the value 3 in LCR, as on a 16550.
- Linux's binding for `brcm,bcm2835-aux-uart`: one register set, one interrupt
  and one clock. No code was taken from Linux.
- QEMU's `hw/char/bcm2835_aux.c`, read for what the model leaves out. No code was
  taken from it. One fact came from running it: with nothing pending, IIR reads
  0xC3 and not 0xC1, so the driver ignores the ID bits then.
- `drivers/udi_pl011` and `drivers/udi_vioserial` of this project: the shape of the
  provider, the bind sequence and the way one trans at a time is used.

## What the platform has to provide

- Register set 0: the UART's 0x40 bytes, from AUX_MU_IO_REG on.
- `plat_clock_frequency`: VideoCore's core clock, usually 250 MHz. It must not change
  while the driver is bound. On a real board that takes a fixed `core_freq`.
- Interrupt 0, which the UART shares with the SPI masters. Without it the driver keeps
  the UART's interrupts masked and polls every 20 ms, too slowly for more than 8 bytes
  in that time.
- Register set 1, if there is one: AUX_IRQ and AUX_ENABLES. The driver then sets the
  UART's enable bit and leaves it set at unbind. The device tree does not have this
  register set. Without it the platform must have enabled the UART.
- The pins. The driver does not touch the GPIO block.

## Limits

- 7 or 8 data bits, no parity, one stop bit. Rates more than 3% off are refused.
- XON/XOFF, but not RTS/CTS: few boards bring those pins out, and the driver cannot
  know. RTS is asserted while a client is bound. SET_MODEM, SEND_XCHAR, RS-485 and
  wake are not supported.
- The hardware does not report framing errors or breaks. Overruns are reported, but not
  for an exact byte.
- `udi_channel_op_abort` is not acted on. FLUSH and the timeout of DRAIN are.
- Nothing is saved for a suspend.
- FLUSH clears the transmit FIFO, so up to 8 bytes that were acknowledged can be lost.
  Unbind lets them go out: it stops neither the transmitter nor changes its rate.

## Public test

`make check-qtest GROUP=bcm2835-aux` runs this driver against the model of QEMU 8.2.2
on `raspi0` and `raspi2b`. Its [README](../../tests/qtest/bcm2835-aux/README.md) lists the
checks and what the model leaves out.

The driver has not run on real hardware.
