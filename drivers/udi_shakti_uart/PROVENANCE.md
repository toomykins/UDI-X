# udi_shakti_uart provenance

Original code for this port (BSD-3-Clause): the UART of IIT Madras' SHAKTI C and
E class SoCs as a `udi_x_serial` provider. `shuart.c` knows the registers. The rest
is `drivers/common/uart/uart_core.c`, which was made from this project's
`drivers/udi_sifive_uart`.

## Sources

- "Shakti SoC Device Registers" V1.3, chapter "UART": registers and their widths,
  the FIFOs of 16 bytes, and the rate clock / (16 * BAUD).
- The device tree names `shakti,uart0` (OpenSBI) and `shakti,uart` (Zephyr).
- QEMU's `hw/char/shakti_uart.c`, read for what the model leaves out. No code was
  taken from it.

## What the platform has to provide

- Register set 0, at least 0x24 bytes, with accesses of 8, 16 and 32 bits.
- `plat_clock_frequency`, 50 MHz on the C class. The driver does not follow a change
  of it.
- Interrupt 0. Without it the driver polls every 20 ms, too slowly for more than
  16 bytes in that time.

## Limits

- 5 to 8 data bits, 1, 1.5 or 2 stop bits, no, odd or even parity. A rate that the
  divisor misses by more than 1/32 is refused.
- XON/XOFF, but no RTS/CTS and no break: the manual has neither.
- The manual does not say what clears the error bits of STATUS. The driver counts one
  when it appears, so if it stays set further errors are not seen.
- STATUS should say when everything is sent, but QEMU never sets that bit. After the
  time that a full FIFO takes the driver believes that it is empty, unless STATUS
  says that it is full.
- FLUSH cannot clear the transmit FIFO. Up to 16 bytes that were acknowledged
  still go out.
- Nothing switches the receiver off at unbind. What comes in is thrown away when
  the next client binds.
- Nothing is saved for a suspend. `udi_channel_op_abort` is not acted on.

## Public test

`make check-qtest GROUP=ibex` runs this driver on QEMU 8.2's `shakti_c`. The model
has no interrupt. See the [README](../../tests/qtest/ibex/README.md).

The driver has not run on real hardware.
