# plat-ns16550

The UART of QEMU's RV64 `virt` board through
[`udi_uart16550`](../../../../drivers/udi_uart16550/PROVENANCE.md), found in
the device tree. The kernel's log is on a PCI serial card meanwhile
(`LOG=pci`).

`make check-plat-ns16550-rv64` boots once, with the seven checks that
[`isa-uart`](../isa-uart/README.md) lists. Here the driver binds to
`serial@10000000` on the platform bus, its registers are memory, its clock
of 3686400 Hz comes from the device tree and its interrupt is source 10 of
the PLIC. No other node is on the bus.

The port's checks are in [`common`](../common/port_test.c). With the
interrupt number changed by one, the interrupt check fails.
