# ipoctal

[`udi_ipoctal`](../../../../drivers/udi_ipoctal/PROVENANCE.md) on QEMU's
`tpci200` and `ipoctal232`, on x86-64, RV64 and AArch64. The first carrier has
modules in slots 0, 1 and 3, the second one in slot 2, the third none. All
three are on one interrupt line. That makes 32 serial ports.

`drive.py` holds the other end of the ports, each a socket. Every port has its
own data stream in each direction, so bytes on a wrong port do not match.
`octmap.c` is a client for all ports at once.

`make check-ipoctal` boots twice. The first boot has fifteen checks:

* Before UDI starts, the test sets both byte order bits of each carrier
  wrong. The driver corrects them, and each port is bound under its slot and
  channel.
* Every port's mode registers hold 8N1. Interrupts are on for the slots with
  a module only.
* Each port gets one of 32 line settings, and its own mode registers hold it.
  Rates that the chip cannot do, 9 data bits and DTR/DSR flow control are
  refused. QEMU's rate register cannot be read, so the accepted rates are not
  checked.
* RTS is reported as set for each port. This is the driver's own word.
* 200 bytes go each way on one port after the other. The host sees no byte on
  the other sockets, and the guest none on the other ports.
* 4096 bytes go each way on all ports at once, with interrupts. The driver's
  counters agree.
* With INTx disabled in the first carrier's PCI command register, its ports
  still work by the driver's timer. Characters that wait in the receiver when
  the line settings change are not lost. Afterwards interrupts arrive again.
* XOFF from the host stops one port while others, one of them in the same
  UART block, carry data. The host gets the held bytes after XON.
* The guest does not read one port. The driver sends XOFF, and no byte is lost
  when the guest reads. It reads during a break, and flushes the output, so
  the XON has to survive that and follows after the break.
* A break from the host is reported by one port alone. A sent break takes its
  time, but QEMU does not pass it on.
* A drain of a held port ends by its limit, by an abort, and by a flush that
  also ends the queued requests.
* The first carrier suspends. The test overwrites its registers and queues
  data, and one client unbinds, while the other carrier works. After the
  resume the registers are back, the data arrives, and only this carrier's
  ports report lost state. The client binds again.
* A client unbinds with 32 requests queued, which all return
  `UDI_STAT_TERMINATED`. It binds again and the port works.
* The first carrier unbinds with requests queued on two ports. All are
  terminated and its slots have their interrupts off. The other one goes on.
* Memory decoding of the second carrier is switched off while a port holds
  data and a drain. The requests fail, all its ports report that the device
  has gone, and it unbinds. So does the empty carrier.

The `crossed` boot swaps the sockets of two ports. The guest must report
exactly one failure, wrong data on port 1.

`MK_MACHINE=q35 make check-group GROUP=ipoctal` runs both boots on that PC
board.
