# udi_nrf51_uart provenance

Original code for this port (BSD-3-Clause): the UART of Nordic's nRF51, a `udi_x_serial`
provider. The queues, the receive ring and the order of the control requests come from
this project's `drivers/udi_sifive_uart`. The transactions, the interrupt handler, the
line settings and the error handling are new.

## Sources

- Nordic, "nRF51 Series Reference Manual" v3.0, chapter 29: registers, tasks and events,
  the order of RXDRDY and RXD, one byte at a time in TXD, RTS and CTS, and the value of
  BAUDRATE for each rate.
- Zephyr's `nrf51822.dtsi` and its binding `nordic,nrf-uart`: the name. No code was taken
  from Zephyr.
- QEMU's `hw/char/nrf51_uart.c`, read for what the model does. No code was taken from it.

## What the platform has to provide

- Register set 0, at least 0x570 bytes, 32-bit accesses, and interrupt 0. Without the
  interrupt the driver polls every 20 ms: that is one byte sent in that time, and on a
  fast line most of what is received is lost.
- `nrf51_pin_txd` and `nrf51_pin_rxd` (UBIT32), the numbers of the pins, and for
  RTS/CTS `nrf51_pin_rts` and `nrf51_pin_cts`. These attributes are new:
  `udi_x_platform.h` does not name them. Without any of them, the pins that the firmware
  has chosen are kept. If there are none the bind is refused.
- The direction of the pins in the GPIO block, as in chapter 29.2 of the manual.
- The later UARTE has other registers for the data. It must not be described with this name.

## Behaviour

- 8 data bits, one stop bit, no parity or even parity, and the 16 rates of the manual. The
  hardware has nothing else, and other settings are refused.
- Every byte sent takes one interrupt.
- With RTS/CTS the driver leaves bytes in the FIFO when its buffer has reached
  `xoff_limit`, and the hardware drops RTS. Without flow control the hardware reports an
  overrun when its FIFO of six bytes is full.
- Errors are reported with ERR_IMPRECISE: the hardware does not say which of the bytes in
  its FIFO one belongs to.
- SET_LINE waits for the end of the byte that is being sent, for 0.5 s at most.
- Before the first use the driver waits up to 1.2 ms for a byte of the firmware's.
- After unbinding the UART stays enabled, because its last byte may still be on its way.
  The receiver and the interrupts are off.

## Limits

- No break, no modem lines, no SEND_XCHAR and no wake. The hardware has nothing for
  the first two.
- `udi_channel_op_abort` is not acted on.
- Power management is not implemented.

## Public test

`make check-qtest GROUP=nrf51` runs this driver on QEMU's `microbit`, and on a model of the
test's own that takes time and has RTS, CTS and receive errors. See its
[README](../../tests/qtest/nrf51/README.md).

The driver has not run on real hardware.
