# uart16550-multi

[`udi_uart16550`](../../../../drivers/udi_uart16550/PROVENANCE.md) with
[`pci-multi.txt`](../../../../drivers/udi_uart16550/pci-multi.txt) on QEMU's
`pci-serial-4x` and `pci-serial-2x`, on x86-64, RV64 and AArch64. A
single-port `pci-serial`, bound through `pci.txt`, is on the same interrupt
line. The group `uart` tests one port in more depth.

`drive.py` holds the other end of the seven ports, each a socket. Every port
has its own data stream in each direction, so bytes on a wrong port do not
match. `portsmap.c` is a client for several ports at once.

`make check-uart16550-multi` boots twice. The first boot has thirteen checks:

* The cards have 32, 16 and 8 I/O ports and one interrupt line. Each port is
  bound under its own number.
* Every port reports a 16550A, and its registers hold 9600 8N1.
* Seven different line settings are each in the right port's registers. A
  rate that is too high is refused on every port.
* DTR and RTS are set for each port alone.
* 600 bytes go each way on one port after the other. The host sees no byte
  on the other sockets, and the guest none on the other ports.
* 12288 bytes go each way on all ports at once, with interrupts. The driver's
  20 ms timer alone would take longer than the time limit. The driver's
  counters agree.
* With INTx disabled in the 4-port card's PCI command register, its ports
  still work by that timer. Afterwards interrupts arrive again.
* XOFF from the host stops one port while three others carry data. The host
  gets the held bytes after XON.
* A break from the guest shows in one port's LCR alone. A break from the host
  is reported by one port alone.
* The 4-port card suspends. The test clears its registers and queues data,
  which stays put while the other cards work. After the resume the registers
  are back, the data arrives, and only this card's ports report lost state.
* The host stops reading port 0. Its client unbinds with 32 requests queued,
  which all return `UDI_STAT_TERMINATED`. The other ports go on. The client
  binds again and the port works.
* The 4-port card unbinds with requests queued on two ports. All are
  terminated, the four ports are quiet, and the other cards go on.
* The other cards unbind and have their interrupts off.

The launcher adds up the interrupts that the three drivers claimed at their
unbind. If one card also claims those of the others, there are more than two
claims per interrupt of the line. Whether a kernel would then have skipped the
others is not checked, as the minikernel calls every handler.

The `crossed` boot swaps the sockets of two ports. The guest must report
exactly one failure, wrong data on port 1.

`MK_MACHINE=q35 make check-group GROUP=uart16550-multi` runs both boots on
that PC board.
