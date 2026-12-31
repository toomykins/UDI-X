# udi_sh_sci provenance

Original UDI-X code under BSD-3-Clause.

The hardware facts are from the
[SH7751 Group Hardware Manual, Rev. 4.01](https://www.renesas.com/en/document/mah/sh7751-group-sh7751r-group-users-manual-hardware),
chapter 16: the registers, how each flag is set and cleared, the order in which the
line may be changed, and the clock. The SH7750 Group Hardware Manual, Rev. 7.02, was
compared for the registers that differ. `hw/char/sh_serial.c` of QEMU was read to
learn what the model does, and Linux 6.17 (`drivers/tty/serial/sh-sci.c` and its
device tree binding) for the `compatible` name and the order of the interrupts. No
code was taken from either.

The transmit queue, the receive ring, the deferred op_abort, and the bind and power
handling are those of this project's [udi_mcf_uart](../udi_mcf_uart/).

## Supported

`renesas,scif` on the platform bus: the SCIF of the SH7750 and SH7751, with FIFOs of
16 characters. The platform must have set up the pins and the interrupt controller,
and give the peripheral clock as `plat_clock_frequency` and the byte order as
`plat_big_endian`. The interrupts are ERI, RXI, TXI and BRI in any order, or one
for all of them. Without any the driver polls every 20 ms.

- 1200 baud to clock / 32. A rate more than 3 % off is refused, one more than 2 %
  off is logged.
- 7 or 8 data bits, no, even or odd parity, 1 or 2 stop bits. That is all the hardware
  has.
- RTS/CTS by the hardware, XON/XOFF by the driver, BREAK of 1 ms to 10 s.
- Parity and framing errors exact to the character. An overrun is reported with the
  first character after the gap.

## Limitations

- Not the SCI, the port without FIFOs in the same chips (`renesas,sci`). QEMU's model
  of it has no status register and no receive data register, so a driver could not
  be tested. See the test's README.
- Newer chips have a SCIF under the same `compatible` name, some with more registers.
  Only the registers of the SH7751 are used. None of those chips was tried.
- The baud rate generator needs a bit time to settle, for which the driver waits in a
  register transaction. This is why it takes nothing below 1200 baud, 0.8 ms.
- RTS and CTS are the only modem lines, so `UDI_X_SERIAL_CAP_MODEM` is not offered.
  SET_MODEM and GET_MODEM work for these two. A change of CTS has no interrupt and is
  noticed at the 20 ms tick, as is the end of the last character for DRAIN, BREAK and
  SET_LINE.
- With RTS/CTS the hardware drops RTS at 15 characters. The SH7750S, SH7750R and
  SH7751 can do so earlier, which the driver does not use, as the SH7750 cannot.
- If the driver reads the zero of a break before the hardware has recognised the
  break, the client gets that zero as a framing error and another with the break.
- No DMA, external clock or loopback.
- RESUME resets the port, so characters that arrived while it was suspended may be
  lost. The client gets `UDI_X_SERIAL_RX_STATE_LOST`.

## Tests

`make check-qtest GROUP=sh-scif` runs this driver against the model of QEMU 8.2.2 on
`r2d`, with either byte order, and on `shix`. Its
[README](../../tests/qtest/sh-scif/README.md) lists the checks and what the model leaves
out.

Untested: real hardware, and a register access that fails.
