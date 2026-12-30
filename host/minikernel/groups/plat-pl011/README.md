# plat-pl011

The UART of QEMU's AArch64 `virt` board through
[`udi_pl011`](../../../../drivers/udi_pl011/PROVENANCE.md), found in the
device tree. The kernel's log is on a PCI serial card meanwhile (`LOG=pci`).

`make check-plat-pl011-arm64` boots once, with seven checks:

* The driver binds to `pl011@9000000` on the platform bus and takes the
  24 MHz clock from the device tree. No other node is on the bus.
* 9600 7E1 and 115200 8N1 reach the divisors and the line control register.
  The guest reads them itself.
* A rate above the clock and nine data bits are refused, and the registers
  keep their values.
* 3161 bytes go out and as many come in, in pieces of 1 to 2048. The host
  compares one direction and the guest the other.
* Interrupts arrived on the UART's line, more than the driver's timer could
  explain.
* The driver is unbound with requests outstanding. All of them return and
  the interrupts are off.
* The bytes that the driver counted are those on the wire, except for what
  the FIFO held.

QEMU's PL011 stops the whole guest while the host does not read. So the host
reads during the unbind, unlike in the 16550 tests, and the unbind comes in
the middle of the data.

The port's checks are in [`common`](../common/port_test.c). With the
interrupt number changed by one, the interrupt check fails.
