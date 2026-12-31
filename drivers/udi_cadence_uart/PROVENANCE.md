# udi_cadence_uart provenance

A `udi_x_serial` provider for the Cadence UART of the Xilinx Zynq-7000
(`cdns,uart-r1p8`) and Zynq UltraScale+ (`cdns,uart-r1p12`).

## Origin of the code

Original code of this project, BSD-3-Clause. The io engine, receive ring,
control-request state machine, suspend and the bridge and provider skeletons are
adapted from [`udi_pl011`](../udi_pl011/PROVENANCE.md) and
[`udi_uart16550`](../udi_uart16550/PROVENANCE.md) by the same authors. The
register access, baud rate search, error reporting, hardware flow control and
failed-bind handling are new. No code was taken from the sources below.

## Hardware facts

* AMD's bare-metal driver `uartps` (`xuartps_hw.h`, `xuartps_options.c`,
  `xuartps_intr.c` in github.com/Xilinx/embeddedsw, MIT licence): register map
  and bits, the meaning of the flow delay register, that a break needs STPBRK
  clear, and that RXBS describes the next four characters of the FIFO and exists
  on the UltraScale+ only.
* Linux 6.17.7 `drivers/tty/serial/xilinx_uartps.c` (GPL, read for facts): the
  divisor formula and limits, self-clearing FIFO resets, that the status
  register is cleared by writing ones and that a disabled receiver does not
  release its characters. Its device tree files and
  `bindings/serial/cdns,uart.yaml` gave addresses, interrupts and names.
* QEMU `hw/char/cadence_uart.c` (GPL, read for the behaviour of the model).
* The Zynq-7000 manual, UG585, is the primary reference. AMD's site did not
  serve it when this was written, so no statement here was checked against it.

## Tested

`make check-qtest GROUP=cadence-uart`, QEMU 8.2.2, both UARTs of
`xilinx-zynq-a9` and of `xlnx-zcu102`. The
[README](../../tests/qtest/cadence-uart/README.md) lists the checks and what the
model leaves out. No real board has run this driver.

## Limits

* No 5 data bits, 1.5 stop bits, RS-485, 9 bits, wake or DTR/DSR flow control. The
  hardware has 1.5 stop bits, but `udi_x_serial` defines these for 5 data
  bits only.
* A rate more than 3 % off is refused, and one more than 2 % off is logged.
* r1p8 does not say which character had an error. The driver marks the last
  one it read in that pass, or the first zero one for a break, with
  `UDI_X_SERIAL_RX_ERR_IMPRECISE`. Several errors in one pass count as one.
* RTS/CTS is done by the controller, with RTS off at 48 characters in the FIFO.
  The driver's buffer fills to `xoff_limit` before that begins.
* What firmware still has in the transmit FIFO at bind is lost.
* The clocks, reset and pins must be set up already, as with any
  platform device here. The driver needs `plat_clock_frequency`, the
  `uart_clk` of the device tree.
* SUSPEND, RESUME and `udi_channel_op_abort` are carried over and untested.

QEMU 8.2.2 has 16-character FIFOs instead of 64, and aborts a guest's access to
RXBS. The driver relies on neither: it follows the full and empty bits, and
reads RXBS only after a framing, parity or break error, which this model never
reports.
