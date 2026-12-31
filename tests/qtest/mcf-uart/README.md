# mcf-uart

[`udi_mcf_uart`](../../../drivers/udi_mcf_uart/PROVENANCE.md) on all three UARTs of
`mcf5208evb` (MCF5208) and both of `an5206` (MCF5206). The test holds the other end
of the line.

    make check-qtest GROUP=mcf-uart

On every port:

* 1 to 4096 bytes pass each way and are compared at the far end. The driver's
  counters agree. Interrupts arrive, the time shows that nothing waited for the
  driver's 20 ms poll, and an idle line gives none.
* Unbind frees everything.

On the first port of each board as well:

* Parity, framing, break and overrun, injected into the status register, are
  reported with the right character and counted.
* 12000 bytes for a client that reads none: with RTS/CTS the driver leaves the FIFO
  full and all arrive later. Without flow control the lost ones are counted and
  reported.
* SET_LINE keeps the characters that wait in the device, which it has to reset.
* A transmitter that takes 1 to 31 characters at a time, by injection, gets each
  once and in order. The model always has room.
* XOFF stops the transmitter, SEND_XCHAR passes it and XON starts it again. The
  driver sends both itself as its buffer fills and empties.
* DRAIN, SET_LINE and BREAK wait for the end of the last character. With the
  transmitter stuck, DRAIN times out and FLUSH returns every request.
* BREAK holds the output for its time. It and a DRAIN can be aborted.
* A change of CTS is reported.
* The client binds again and does not get a character that arrived in between.
  Unbind returns queued requests, a DRAIN and a SET_LINE.

More cases:

* `registers` and `an5206-registers` read the driver's register writes from QEMU's
  trace, as the model ignores the clock, RTS and breaks: eight line settings in full
  and in order, ten impossible ones that change nothing, RTS, both ends of a break,
  that an interrupt is masked while it is served, and that a client that leaves does
  not disturb what is still being sent.
* `suspend` and `an5206-suspend`: SUSPEND holds output, a DRAIN and input, and the
  device loses its registers meanwhile. RESUME writes them again, what waited goes
  on and the client is told. A break ends after RESUME. Unbind while suspended
  returns the requests.
* `gone` loses the device during a request, refuses seven wrong devices or
  descriptions and binds again.
* `polled` has no interrupt.

`make check-qtest-faults GROUP=mcf-uart` withholds the interrupts, changes a byte in
each direction, sends another character for XOFF, does not suspend and expects other
divisors. Each run must fail.

The model has no baud rate, computes no parity, always has room to transmit and
always has CTS on. Errors other than a break are raised only by injection here. A
break from its socket arrives as a zero character without the flag. On `an5206` the
model has UOP1 of the second UART at the wrong address and complains about the
right one, which that case allows.
