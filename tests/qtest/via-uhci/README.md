# via-uhci

[`udi_uhci`](../../../drivers/udi_uhci/PROVENANCE.md) on the two UHCI functions of the
VT82C686B south bridge, 1106:3038. QEMU has them only on MIPS and PowerPC boards. The
test uses `amigaone`, a big-endian PowerPC machine, with a USB disk on each function.

    make check-qtest GROUP=via-uhci
    make check-qtest-faults GROUP=via-uhci

* Both controllers and disks are bound. Every block of both disks is right.
* The function whose disk is read interrupts.
* `udi_umass` refuses a write, and both images are unchanged at the end.
* A disk is unplugged during a read. The read fails, the disk's driver is unbound
  and the other disk still works.
* After the unbind no interrupt handler, mapping, DMA memory or allocation is left.
* A controller whose reset does not end, and one that reads as halted after the start,
  are refused and stopped. The other function works then, and nothing is left either.

The faults are a changed bit on a disk and withheld interrupts.

Not checked here: writes, HID, network, hubs and unbind during a transfer. The
[`uhci` group](../../../host/minikernel/groups/uhci/README.md) does that with the Intel
functions. The setup code of the test chooses the interrupt line, as firmware would.
The boards `pegasos2` and `fuloong2e` have the same device and are not tested.
