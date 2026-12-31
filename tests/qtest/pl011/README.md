# pl011

[`udi_pl011`](../../../drivers/udi_pl011/PROVENANCE.md) on seven boards: `virt`,
`integratorcp`, `versatilepb`, `vexpress-a9`, `xlnx-versal-virt` and `lm3s6965evb`,
through their interrupt controllers, and `raspi0`, through the UART's own interrupt
output. `lm3s6965evb` has the `pl011_luminary` device, which differs in its ID
registers. The test holds the other end of the line.

    make check-qtest GROUP=pl011

* Five line settings give the right divisor and line control registers. Four
  impossible ones are refused and change nothing.
* 1 to 4096 bytes pass each way and are compared at the far end. The driver's
  counters agree. Interrupts arrive, and input does not wait for the driver's
  20 ms poll. That check found a driver that acknowledged a receive interrupt
  before it had emptied the FIFO.
* Framing, parity, break and overrun errors, injected into the data register,
  are reported and counted.
* A break of 100 ms sets and clears the line control bit.
* With the transmitter stuck, DRAIN times out. Unbind then returns every
  queued request and masks the interrupts.

`make check-qtest-faults GROUP=pl011` changes a byte in each direction and
withholds the interrupts, on several boards. Each run must fail.

The model has no baud rate, modem lines are not tested, and it raises errors only
by injection here.
