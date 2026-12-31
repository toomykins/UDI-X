# bcm2835-aux

[`udi_bcm2835_aux`](../../../drivers/udi_bcm2835_aux/PROVENANCE.md) on QEMU's
`bcm2835-aux`, the mini UART of `raspi0` and `raspi2b`. The test holds the other end of
the line.

    make check-qtest GROUP=bcm2835-aux

* `raspi0`, `raspi2b`: 1 to 4096 bytes pass each way and are compared at the far end. The
  driver's counters agree. Interrupts arrive, and nothing waits for the driver's 20 ms
  poll.
* A client that does not read loses nothing of 12000 bytes. With XON/XOFF the driver
  stops and restarts the far end, and the far end the driver. DRAIN times out while the
  output is stopped.
* Eleven impossible line settings and six other requests are refused.
* With a transmitter that never has room, FLUSH aborts what waits, and unbind returns
  every request. FLUSH also empties the receiver.
* An overrun is reported, an interrupt of another device is not claimed.
* Registers that read as all ones: the client learns that the device is gone, later
  requests fail at once, and the driver does not bind to it. It binds again afterwards.
* `registers`: the model ignores the line settings, so QEMU's trace of register writes
  shows them. Five settings give the right divisor. A break of 100 ms begins and ends,
  and unbind ends one that runs. Unbind does not stop the transmitter or change its
  rate, also when a SET_LINE still waits. The enable bits of the SPI masters stay.
* `polled`: a platform without the interrupt and without the enable register. The UART's
  interrupts stay masked.
* `choice`: three descriptions with a useless clock or too few registers are refused,
  the fourth is bound.

`make check-qtest-faults GROUP=bcm2835-aux` changes a byte in each direction, withholds
the interrupts and expects the divisors of another clock. Each run must fail.

The model has no baud rate, its transmitter always has room, it never overruns, and it
does not drive RTS. The states of the line status register above are injected. While the
transmitter seems full the interrupts are held back, as the model would assert its
"transmitter empty" without end.
