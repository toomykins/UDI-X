# udi_opentitan_uart provenance

Original code for this port (BSD-3-Clause): the UART of lowRISC's OpenTitan as a
`udi_x_serial` provider. `otuart.c` knows the registers. The rest is
`drivers/common/uart/uart_core.c`, which was made from this project's
`drivers/udi_sifive_uart`. Two interrupts, breaks, receive errors and parity are
new in it.

## Sources

- OpenTitan's register description `uart.hjson` and its RTL (`uart_core.sv`,
  Apache-2.0), at the revision that QEMU 8.2 cites (`565e4af`) and at the newer
  `earlgrey_es_sival`: registers, FIFO depths, which events are edges, and that bytes
  with a frame or parity error are dropped. No code was taken.
- Zephyr's device tree for OpenTitan: the name `lowrisc,opentitan-uart`.
- QEMU's `hw/char/ibex_uart.c`, read for what the model leaves out or does in its
  own way. No code was taken from it.

## What the platform has to provide

- Register set 0, at least 0x34 bytes, 32-bit accesses.
- `plat_clock_frequency`: the UART's clock, 24 MHz on Earl Grey. The driver does
  not follow a change of it.
- The interrupts in the order of the hardware. The driver uses 1 (`rx_watermark`)
  and 2 (`tx_empty`, now called `tx_done`). Without them it polls every 20 ms.
- The pins, which belong to the pin multiplexer.

## Limits

- 8 data bits, 1 stop bit, no, odd or even parity: the hardware has no others. The
  rate is up to clock / 16.
- The hardware reports an overrun, a frame or parity error and a break, but not at
  which byte. A byte with an error is missing, and so is the 0 of a break.
- A break, DRAIN and SET_LINE end in steps of 20 ms.
- Received bytes are thrown away by reading them, not with RXRST: after that,
  QEMU's receiver never works again.
- No RTS/CTS: there are no pins for it. The loopback modes are not used.
- Nothing is saved for a suspend. `udi_channel_op_abort` is not acted on.

## Public test

`make check-qtest GROUP=ibex` runs this driver on QEMU 8.2's `opentitan`. See its
[README](../../tests/qtest/ibex/README.md), also for what the model does not have.

The driver has not run on real hardware or on OpenTitan's own simulation.
