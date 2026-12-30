# isa-uart

A PC serial port at its fixed address, through
[`udi_uart16550`](../../../../drivers/udi_uart16550/PROVENANCE.md). It is also
the example for ISA devices, which `test.c` declares in a table.

`make check-isa-uart` boots twice. The first boot has seven checks on COM2,
ports 0x2F8 to 0x2FF and IRQ 3:

* The driver binds to the declared device through the ISA line of its
  manifest and finds a 16550A.
* 9600 7E1 and 115200 8N1 reach the divisor and the line control register.
  The guest reads both itself.
* A rate above the clock and nine data bits are refused, and the registers
  keep their values.
* 3161 bytes go out and as many come in, in pieces of 1 to 2048. The host
  compares one direction and the guest the other.
* Interrupts arrived on line 3, more than the driver's timer could explain.
* The host stops reading and the driver is unbound with requests
  outstanding. All of them return and the port's interrupts are off.
* The bytes that the driver counted are those on the wire, except for what
  the FIFO held.

The `wrongirq` boot shows that the interrupt check can fail. QEMU's port uses
IRQ 5, the declaration still says 3. The guest must report exactly one
failure.

The port's checks are in [`common`](../common/port_test.c) and shared with
the UARTs of the other boards.
