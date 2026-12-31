# stm32-usart

[`udi_stm32_usart`](../../../drivers/udi_stm32_usart/PROVENANCE.md) on
`netduinoplus2` (STM32F405, all seven ports of the model), `netduino2` (STM32F205,
the first and the last) and `stm32vldiscovery` (STM32F100, all three). The test
holds the other end of the line.

    make check-qtest GROUP=stm32-usart

On every port:

* 1 to 4096 bytes pass each way and are compared at the far end. The driver's
  counters agree. Interrupts arrive, and the time shows that nothing waited for
  the driver's 20 ms poll.
* Unbind frees everything.

On the first port of each board as well:

* Six line settings give the right registers and baud rate. Eleven impossible ones
  are refused and change nothing. BREAK and the modem lines are refused.
* With 7 data bits the parity bit is kept out of the data.
* Noise, parity, framing, break and overrun, injected into the status register,
  are reported with the right byte and counted. So is a parity error whose flag
  the transmitter sees before the byte is there.
* 12000 bytes for a client that reads none: with RTS/CTS the driver leaves a byte
  in the device and all arrive later. Without flow control the lost ones are
  counted and reported. RTS/CTS that begins with a full buffer loses nothing more.
* XOFF stops the transmitter, SEND_XCHAR passes it and XON starts it again. The
  driver sends both itself as its buffer fills and empties.
* DRAIN and SET_LINE wait for the end of the last byte. With the transmitter stuck,
  DRAIN times out and FLUSH returns every request. Two SEND_XCHAR both go out
  later, ahead of the data.
* The client binds again and does not get a byte that arrived in between. Unbind returns queued requests, a DRAIN and a SET_LINE.

Two more cases: `gone` loses the device during a request, binds it again and
refuses six wrong devices or descriptions. `polled` has no interrupt.

`make check-qtest-faults GROUP=stm32-usart` changes a byte in each direction,
withholds the interrupts and sends another character for XOFF. Each run must fail.

The model has no baud rate and no RTS and CTS pins. It computes no parity, always
has room to transmit, and raises errors only by injection here. Its F405 has a
UART7, which the real one lacks.
