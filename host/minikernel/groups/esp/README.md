# esp

The AMD Am53C974 SCSI adapter through
[`udi_esp`](../../../../drivers/udi_esp/PROVENANCE.md), on x86-64, RV64 and
AArch64.

There are two adapters, `am53c974` and `dc390`, which share an interrupt line.
The first has four disks, one of them at LUN 5, and a CD. The second has one
disk. The host fills them all with patterns.

`make check-esp` boots three times. The first boot has ten checks:

* The seven drives appear with their names and sizes.
* Every readable block has the right contents, read in pieces of 512 bytes to
  64 KiB.
* 40 pairs of simultaneous reads, on one adapter and on both, do not mix.
* All blocks of one disk but the last are overwritten, flushed and read back.
  The host compares the image afterwards. READ(6) and READ(16) work.
* A short reply is reported with its length, also if that is odd: INQUIRY data
  of 17 to 35 bytes arrives to the last byte. Surplus data makes the command
  fail and does not get into the buffer or past it.
* A read past the end, an unknown command, a failing block and a write to a
  read-only disk bring the right sense data. A CDB of the wrong length is
  refused.
* Two reads take at least one interrupt per 16 KiB and three more each.
* A write command with too little data is stopped, and nothing gets into the
  block that had no data.
* `drive.py` slows a disk down so much that a read times out after 20 seconds.
  The adapter recovers, and other disks work.
* Unbind with one read on the bus and one waiting returns both as terminated
  and frees the memory. The other adapter still works, then is unbound too.

The `dc390` boot swaps the two models and leaves out the timeout.

The `badimage` boot shows that the comparison can fail: one byte of a disk is
wrong, and the guest must report exactly that byte.

The host also checks that the six read-only images are unchanged.

QEMU's `scsi-hd` pads INQUIRY data to the length asked for, so the short reply
is one to REPORT LUNS. After a reset, LUN 5 reports 05/25 and not 06/29: QEMU
answers REQUEST SENSE that way for every LUN but 0.
