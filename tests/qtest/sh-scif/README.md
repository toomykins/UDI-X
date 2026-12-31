# sh-scif

[`udi_sh_sci`](../../../drivers/udi_sh_sci/PROVENANCE.md) on the SCIF, QEMU's `sh-serial`
with FIFOs, of the boards `r2d` (SH7751R, little- and big-endian) and `shix` (SH7750R).
The test holds the other end of the line.

    make check-qtest GROUP=sh-scif

`r2d`, `r2d-eb`, `shix`, `txi` and `combined`:

* 1 to 4096 bytes pass each way and are compared at the far end. The driver's
  counters agree. Interrupts arrive, the time shows that nothing waited for the
  driver's 20 ms poll, and an idle line gives none.
* Unbind frees everything.

`r2d`, `r2d-eb` and `combined`, which has one interrupt line for all four, as well:

* Parity, framing, break and overrun, injected into the registers, are reported with
  the right character and counted. ERI and BRI reach the driver.
  An interrupt of another device on the line is not claimed.
* 12000 bytes for a client that reads none: with RTS/CTS the driver fills its
  buffer up to the limit, leaves the rest in the FIFO, and all arrive later. Without flow control the lost ones are counted and
  reported.
* Characters that arrive as the driver clears the flags do not wait for the poll.
* SET_LINE keeps the characters that wait in the device, which it has to reset.
* A transmitter with room for 1 to 16 characters, by injection, gets each once and in
  order. The model always has room.
* XOFF stops the transmitter, SEND_XCHAR passes it and XON starts it again. The
  driver sends both itself as its buffer fills and empties.
* DRAIN, SET_LINE and BREAK wait for the end of the last character. With the FIFO
  stuck, DRAIN times out and FLUSH returns every request.
* BREAK holds the output for its time. It and a DRAIN can be aborted.
* A change of CTS is reported.
* The client binds again and does not get a character that arrived in between.
  Unbind returns queued requests, a DRAIN and a SET_LINE.

More cases:

* `txi` takes TXI from the device's own output. QEMU can intercept only one of its
  four, and the other cases do so with RXI. The host computes the one that is not
  intercepted from the registers, as the model does.
* `registers` reads the driver's register writes from QEMU's trace, as the model
  ignores the clock, the pins and the order: seven line settings in full and in order,
  thirteen impossible ones that change nothing, RTS, both ends of a break, that the
  interrupts are masked while one is served, and that a client that leaves does not
  disturb what is still being sent.
* `suspend`: SUSPEND holds output, a DRAIN and input, and the device loses its
  registers meanwhile. RESUME writes them again, what waited goes on and the client is
  told. A break ends after RESUME. Unbind while suspended returns the requests.
* `gone` loses the device during a request, refuses eight wrong devices or
  descriptions, and binds again once the firmware's output has had its time.
* `polled` has no interrupt.

`make check-qtest-faults GROUP=sh-scif` withholds the interrupts, changes a byte in
each direction, sends another character for XOFF, does not suspend and expects other
divisors. Each run must fail.

The model has no baud rate, computes no parity, always has room to transmit and has no
RTS or CTS. It never raises ERI, BRI or any error, and drops what its FIFO has no room
for without a flag, so the test sends at most 16 characters at a time and waits until
they are read, which with RTS/CTS is what the hardware's RTS would do.

## The SCI

`sh-serial` is also the SCI, the port without FIFOs, at 0xffe00000. In QEMU 8.2.2 a
read of any register of it but the port register at 0x1c gives 0 and the complaint
`sh_serial_read: unsupported read`: there is no status and no received data. No driver
that follows the manual can work with that, so it has none and no test.
