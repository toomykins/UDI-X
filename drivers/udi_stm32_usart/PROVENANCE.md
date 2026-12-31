# udi_stm32_usart provenance

Original UDI-X code under BSD-3-Clause.

The hardware facts are from the reference manual
[RM0090 Rev 23](https://www.st.com/resource/en/reference_manual/dm00031020.pdf)
(STM32F405 to F439), chapter 30: the registers, how each flag is set and
cleared, the frame formats and BRR. That a write to DR clears PE is also in the
errata sheet ES0182 Rev 19, 2.11.2. Linux 6.17
(`Documentation/devicetree/bindings/serial/st,stm32-uart.yaml` and
`drivers/tty/serial/stm32-usart.h`, `stm32f429.dtsi`) told which registers belong
to which `compatible` name. QEMU's `hw/char/stm32f2xx_usart.c` was read to learn
what the model does. No code was taken from either.

The transmit queue, the receive ring, the deferred op_abort and the suspend rules
follow this project's [udi_pl011](../udi_pl011/) and
[udi_uart16550](../udi_uart16550/).

## Supported

`st,stm32-uart` on the platform bus: USART and UART of the F4, and those of the F1
and F2, whose registers are the same as far as the driver uses them. For that
reason it leaves OVER8 and ONEBIT alone, which the F1 lacks. The manuals of the
F1 and F2 were not read. The later `st,stm32f7-uart` and `st,stm32h7-uart` have
other registers and are not matched.

The platform must have enabled the clock and the pins, and give the clock's rate
as `plat_clock_frequency`.

- Clock / 65535 to clock / 16 baud, 8 data bits with or without parity, 7 with, 1
  or 2 stop bits. Other formats do not exist in the hardware.
- RTS/CTS by the hardware, XON/XOFF by the driver.
- Parity, framing, break and overrun errors, exact to the byte.

## Limitations

- No BREAK: the hardware sends breaks of one frame only, and the interface asks
  for a duration.
- No modem lines: DTR and RTS cannot be set, and no register has the level of CTS.
  SET_MODEM and GET_MODEM return NOT_SUPPORTED.
- `udi_x_serial` has no flag for a byte received with noise (NF). It is delivered
  as the majority of the samples and not reported. This is an open question for
  the interface.
- RTS/CTS is offered if RTSE and CTSE can be written and read back. The manual
  calls them "not available" for UART4 and UART5 and does not say how they read.
  Whether the pins are routed is the platform's knowledge.
- DR is the only buffer. At high rates bytes are lost if an interrupt waits longer
  than one character. DMA, 9-bit, LIN, IrDA, smartcard, half-duplex and
  synchronous modes are not used.
- DRAIN and SET_LINE notice the end of the last byte at a 20 ms tick.

## Tests

`make check-qtest GROUP=stm32-usart` runs this driver against the model of QEMU
8.2.2 on three boards. Its [README](../../tests/qtest/stm32-usart/README.md) lists
the checks and what the model leaves out.

`udi_channel_op_abort` of a DRAIN and a SET_LINE, SUSPEND, RESUME and an unbind
while suspended were tried once by hand on `netduinoplus2`. No test repeats that.

Untested: real hardware.
