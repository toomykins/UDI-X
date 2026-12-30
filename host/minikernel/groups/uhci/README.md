# uhci

Seven UHCI controllers at once through
[`udi_uhci`](../../../../drivers/udi_uhci/PROVENANCE.md), on x86-64, RV64 and
AArch64: QEMU's `piix4-usb-uhci` and `ich9-usb-uhci1` to `6`. Each has a USB
disk, and there is a keyboard, a mouse and later a network interface. The
group [`ehci`](../ehci/README.md) runs the ICH9 functions as companions.

`make check-uhci` boots twice. The first boot has 15 checks:

* Seven controllers are bound, with a disk behind each.
* For each controller: all sectors of its disk match the image, with
  interrupts. Then INTx is switched off for this controller alone. Commands
  that the disk accepts and refuses still end as they should, by the driver's
  timer, and no interrupt comes. So the disk is on that controller.
* All seven disks are read at the same time, on shared interrupt lines.
* Writes of 1 to 128 sectors read back. `drive.py` compares the whole images.
  This group builds `udi_umass` with writes enabled for that.
* `usb-net` is plugged in. Frames of 63 to 1514 bytes come back intact from
  QEMU's gateway.
* Key, button and motion reports arrive as sent.
* A disk is removed while a read is held back by QEMU's I/O throttle. The read
  fails, and a new disk works in the other port.
* A controller is stopped behind the driver's back during a read. The read
  fails, the other controllers go on.
* All controllers are unbound while their disks are read. Every read is
  answered, every controller has stopped. Then the test provokes an interrupt
  on each, and none may be taken. Without the detach in the driver this
  stopped the kernel.

The `badimage` boot shows that the comparison can fail. One byte of a disk is
wrong and the guest must report exactly that byte.

The storage driver finishes a command before it unbinds, so the reads end with
data there. The transfers aborted at unbind are those of the keyboard and the
network interface.

`usb.c`, `usb.h` and `drive.py` are shared with `ehci`.
