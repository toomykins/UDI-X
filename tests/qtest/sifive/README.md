# sifive

The devices of SiFive's FU540 and FE310 on QEMU's `sifive_u` and `sifive_e`.

    make check-qtest GROUP=sifive

## UART

[`udi_sifive_uart`](../../../drivers/udi_sifive_uart/PROVENANCE.md), both UARTs of both
boards. The test holds the other end of the line.

* 1 to 4096 bytes pass each way and are compared at the far end. The driver's
  counters agree. Interrupts arrive, and nothing waits for the driver's 20 ms poll.
* A client that does not read loses nothing of 12000 bytes. With XON/XOFF the driver
  stops and restarts the far end, and the far end the driver. DRAIN times out while
  the output is stopped.
* Nine impossible line settings and four other requests are refused. The divisor
  and stop bits of four possible ones are read back from the registers.
* SET_LINE waits while the transmitter is busy. If the client leaves meanwhile, the
  old rate stays.
* With a transmitter that never has room, FLUSH aborts what waits, and unbind
  returns every request. FLUSH also empties the receiver.
* An interrupt of another device is not claimed.
* A device whose registers read as all ones is reported as gone and not bound
  again, and one whose reserved bits are set is not bound either.
* `uart-polled` has no interrupt. `uart-choice` offers three descriptions with a
  useless clock or too few registers before a good one.

The model has no baud rate, its transmitter always has room, and it never
overruns. The states "full" and "not empty yet" are injected.
