# pc-testdev

QEMU's ISA device `pc-testdev` through
[`udi_qtestdev`](../../../../drivers/udi_qtestdev/PROVENANCE.md). It exists on
x86-64 only. `test.c` declares its ports, its memory at 0xFF000000 and line 5.

`make check-pc-testdev` boots four times. The plain boot and `q35` run seven
checks in the guest and four in `drive.py`:

* The 32-bit register is written in pieces of 4, 2 and 1 bytes and through
  its second port range, and read through both. `drive.py` compares QEMU's
  trace of the writes and reads both ranges.
* 64 KiB go to the device's memory and come back. `drive.py` reads the memory
  in between. Pieces of 1 to 4097 bytes change nothing next to them.
* Data in a page survives a flush of that page. `drive.py` takes the address
  that the device got from the trace and finds the driver's data there.
* Ten interrupts arrive on line 5. `drive.py` sees the line go up and down
  ten times.
* Bad ranges, widths, lengths and operations are refused and leave the memory
  unchanged.
* Unbind during a write of 64 KiB returns three requests. The start of the
  data has arrived and the end has not.

The other boots:

* `absent` has no such device. The driver must refuse to bind.
* `masked` masks line 5 at the interrupt controller. A request ends with
  `UDI_STAT_TIMEOUT` and the line low again, the late interrupt does no harm and the next request
  works. Unbind then ends a request that waits, and lowers the line.
