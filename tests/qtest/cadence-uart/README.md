# cadence-uart

[`udi_cadence_uart`](../../../drivers/udi_cadence_uart/PROVENANCE.md) on both UARTs
of a Zynq-7000 (`xilinx-zynq-a9`, revision r1p8) and of a Zynq UltraScale+
(`xlnx-zcu102`, r1p12), through the interrupt controller. The test holds the other
end of the line.

    make check-qtest GROUP=cadence-uart

* Eight line settings give the right rate and mode. As a second opinion, the model
  works out the length of a character and interrupts after four of them, which
  is checked within 3 %. Eight impossible settings are refused and change nothing.
* 1 to 4096 bytes pass each way and are compared. The driver's counters agree,
  interrupts arrive, and neither direction waits for the driver's 20 ms poll.
* Framing, parity and break errors, injected into the status registers, are
  reported and counted. An overrun of the full FIFO is real.
* Output that finds the transmit FIFO full, by injection, goes out without the
  poll.
* A break of 100 ms sets and clears the control bits. A priority character waits
  for its end.
* DTR and RTS reach the register, and changes of CTS and DCD the client.
* With RTS/CTS and no reader, the driver leaves characters in the FIFO, and all
  16384 arrive later. With XON/XOFF both directions stop and resume. A priority
  character passes a stopped transmitter. FLUSH ends a DRAIN that waits.
* The client unbinds, which cuts a break of 10 s short, input meanwhile is
  dropped, and it binds again.
* With the transmitter stuck, the interrupts stay few and DRAIN times out.
  Unbind then returns every queued request and masks the interrupts.
* `gone`: a device that reads as all ones is reported gone and requests fail.
* `refuse`: another device, a missing clock and too few registers are refused
  without a leak, and the good UART beside them works.

`make check-qtest-faults GROUP=cadence-uart` changes a byte in each direction,
expects another rate and withholds the interrupts. Each run must fail.

The Zynq UARTs run at the clock that the model's clock controller has at reset,
13.76 MHz, and the UltraScale+ ones at the model's 50 MHz.

Not covered, as the model leaves it out: characters take no time, FIFOs hold 16
instead of 64, RTS and CTS have no effect, modem lines are plain registers without
an interrupt, a break does not reach the far end, and a break from the far end
arrives as a plain zero. Suspend, resume and aborted requests are not tested.
