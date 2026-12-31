# exynos-uart

[`udi_samsung_uart`](../../../drivers/udi_samsung_uart/PROVENANCE.md) on the four
UARTs of an Exynos 4210: channel 0 (256-character FIFO) and 1 (64) of
`smdkc210`, 2 and 3 (16) of `nuri`, through the external interrupt controller. The
test holds the other end of the line.

    make check-qtest GROUP=exynos-uart

* Ten line settings give the right rate and format. As a second opinion, the
  model works out the length of a character and interrupts after one of them,
  which is checked within 3 % for six settings. Ten impossible settings are refused
  and change nothing.
* 1 to 4096 bytes pass each way and are compared. The driver's counters agree,
  interrupts arrive, and neither direction waits for the driver's 20 ms poll.
* A break from the far end is reported. Framing, parity and overrun errors are
  injected into the error register, reported and counted.
* Output that finds the transmit FIFO full, by injection, goes out without the
  poll. New line settings and DRAIN wait for a transmitter that is, by injection,
  still busy.
* A break of 100 ms sets the control bit once and clears it. A priority character
  waits for its end, and a change of RTS meanwhile does not send another break.
* A request to send, a DRAIN, a waiting BREAK and a running one are taken back one
  by one, and nothing else is.
* RTS reaches the register. CTS, by injection, reaches the client.
* With RTS/CTS and no reader, the driver leaves characters in the FIFO, also over a
  change of the rate, and all 16384 arrive later. FLUSH drops them. With XON/XOFF
  both directions stop and resume. A priority character passes a stopped
  transmitter. FLUSH ends a DRAIN that waits.
* The client unbinds, which cuts a break of 10 s short, input meanwhile is
  dropped, and it binds again.
* With the transmitter stuck, the interrupts stay few and DRAIN times out.
  Unbind then returns every queued request and masks the interrupts.
* `gone`: a device that reads as all ones is reported gone and requests fail.
* `refuse`: another device, a missing clock, too few registers and an unsupported
  access width are refused without a leak, and the good UART beside them works.

`make check-qtest-faults GROUP=exynos-uart` changes a byte in each direction,
expects another rate, sends a zero instead of a break and withholds the
interrupts. Each run must fail.

The model forgets the whole receive FIFO when its last entry is filled. The test
keeps one entry free, so a full FIFO and a real overrun are not covered.

Not covered, as the model leaves it out: characters take no time and the transmit
FIFO never holds any, RTS, CTS and the automatic flow control have no effect, a
break does not reach the far end, and the enable bits of the receiver and
transmitter are ignored. It knows three of the four bits of the baud rate's
fraction. Suspend and resume, which this host does not have, and a register access
that fails on the bus are not tested. Nor is that the interrupt handler masks the
UART: the host services it before the line could interrupt again.
