# fdc

The PC's floppy disk controller through
[`udi_fdc`](../../../../drivers/udi_fdc/PROVENANCE.md), on x86-64, with ISA DMA
channel 2 and interrupt 6. Drive 0 has a 1.44 MB disk, drive 1 a
write-protected one of 2.88 MB. The host fills them with patterns.

`make check-fdc` boots five times. The first boot has eleven checks:

* Both disks have the right size and flags, and every block the right contents.
* Requests past the end, of a wrong size, of another disk generation, unknown
  ones and a write to the protected disk are refused with the right status.
* Eight reads on two drives at once give the right data. A fifth request on a
  drive is refused.
* The controller's register shows the motor on during a read and off after a
  pause.
* Writes of 1 to 128 blocks, across tracks and cylinders, are read back, and
  interrupts have arrived. The host then compares the whole image.
* QEMU's `blkdebug` lets one sector fail. The write is reported as failed,
  and the next one works.
* `drive.py` ejects the second disk and inserts one of 720 KB. The driver
  reports each change once, refuses the old generation, and reads the new
  disk.
* The disk is ejected and inserted once more, and the interrupt that ends the
  driver's look at it is lost. The driver finds the disk at the next request.
* Unbind with eight reads waiting or under way returns them as terminated. The
  controller is in reset, the motors are off, the DMA channel is closed and
  memory is freed.

The other boots:

| Variant | |
|---|---|
| `pio` | The same without a DMA channel: all data goes through the FIFO |
| `5inch` | Disks of 1.2 MB and 360 KB, then 180 KB and 320 KB in the second drive |
| `noirq` | The declared interrupt line is the wrong one. The driver must not bind, and leaves the controller off |
| `badimage` | One byte of the first disk is wrong. The guest must report exactly that byte |

The host also checks that the write-protected images are unchanged.

`fdmap.c` is the block client. The shared one does not write to disks here and
has one request at a time.
