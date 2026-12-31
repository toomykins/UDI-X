# udi_mcf_uart provenance

Original UDI-X code under BSD-3-Clause.

The hardware facts are from the
[MCF5206 User's Manual Rev 1.0](https://sca.uwaterloo.ca/coldfire/5206um.pdf),
chapter 11, compared with the UART chapter of the MCF5216 User's Manual: the
registers, how each flag is set and cleared, the order in which the mode may be
changed, and the clock. The MCF5208 manual could not be obtained. That its UARTs
are the same block is taken from Linux 6.17 (`arch/m68k/include/asm/mcfuart.h`,
`m520xsim.h`, `drivers/tty/serial/mcf.c`), which was read for facts, as was
`hw/char/mcf_uart.c` of QEMU 8.2.2 to learn what the model does. No code was taken
from either. The `compatible` name `fsl,mcf-uart` is that of U-Boot 2024.01
(`arch/m68k/dts/mcf5208.dtsi`). Linux has no device tree for these processors.

The transmit queue, the receive ring, the deferred op_abort and the suspend rules
follow this project's [udi_pl011](../udi_pl011/),
[udi_uart16550](../udi_uart16550/), [udi_cadence_uart](../udi_cadence_uart/) and
udi_stm32_usart.

## Supported

`fsl,mcf-uart` on the platform bus, with registers of 8 bits four addresses apart.
The platform must have set up the pins and the interrupt controller, and give the
bus clock as `plat_clock_frequency`: half the processor's clock on the MCF5208, the
processor's clock on the MCF5206.

- Clock / 2097120 to clock / 64 baud. A rate more than 3 % off is refused, one more
  than 2 % off is logged. At 83.3 MHz that excludes 460800.
- 5 to 8 data bits, every parity, 1 or 2 stop bits, 1.5 with 5 data bits. One stop
  bit with 5 data bits is 17/16 bits long, the least that the hardware has.
- RTS/CTS by the hardware, XON/XOFF by the driver, BREAK of 1 ms to 10 s.
- Parity, framing and break exact to the character. An overrun is reported with the
  first character after the gap if the FIFO was full or had one character as the
  driver looked. With two it is reported one character too early, as the hardware
  does not tell one from two.

## Limitations

- RTS and CTS are the only modem lines, so `UDI_X_SERIAL_CAP_MODEM` is not offered.
  SET_MODEM and GET_MODEM work for these two.
- The interrupt mask cannot be read. On a line shared with another device the
  driver would claim that device's interrupts as well. The UARTs of these
  processors have a line each.
- One character of transmit buffer, three of receive buffer. No DMA, external
  clock, loopback, multidrop or RS-485.
- RESUME resets the UART, so up to three characters that arrived while it was
  suspended are lost. The client gets `UDI_X_SERIAL_RX_STATE_LOST`.
- DRAIN, BREAK and SET_LINE notice the end of the last character at a 20 ms tick.

## Tests

`make check-qtest GROUP=mcf-uart` runs this driver against the model of QEMU 8.2.2
on `mcf5208evb` and `an5206`. Its [README](../../tests/qtest/mcf-uart/README.md) lists
the checks and what the model leaves out.

Untested: real hardware, and a register access that fails.
