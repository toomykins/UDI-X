# plat-pl011-secure

Both UARTs of QEMU's AArch64 `virt` board with `secure=on`, through
[`udi_pl011`](../../../../drivers/udi_pl011/PROVENANCE.md). The second one, at
0x9040000, is visible in the secure world only, where the kernel then runs. The
kernel's log is on a PCI serial card (`LOG=pci`).

`make check-group-arm64 GROUP=plat-pl011-secure` boots twice. The plain boot has
six checks:

* The driver binds to both nodes of the device tree. Their interrupts differ.
* Different line settings reach the registers of the right port.
* A rate above the clock and nine data bits are refused, and both ports keep
  their settings.
* 8000 bytes go each way on both ports at once, each stream with its own
  contents. Interrupts arrive on both lines.
* One port is unbound in the middle of its data. Its requests end with
  `UDI_STAT_TERMINATED`, its interrupts are masked, and the driver's count agrees
  with the wire except for what the FIFO held.
* The other port sends everything it has, and is then unbound too.

The `crossed` boot swaps the two sockets. The guest must report wrong data.

`drive.py` always reads, as QEMU's PL011 stops the guest while a socket is full.
The group [`plat-pl011`](../plat-pl011/README.md) tests one port in more depth.
