# ufs

QEMU's UFS host controller (`ufs`) and logical units (`ufs-lu`) through
[`udi_ufs`](../../../../drivers/udi_ufs/PROVENANCE.md), on x86-64, RV64 and
AArch64.

One controller has five units: a read-only disk (0), a writable one (1), a slow
one limited to ten requests a second (5), one with a bad sector (6) and a small
one (31). A second controller on the same interrupt line has one unit (2). The
ordinary SCSI mapper has all but the slow disk. That one has a client of its
own, `pd.c`, which sends twelve commands at a time.

`make check-ufs` boots three times. The first boot has 15 checks:

* All units are found, with the right sizes, and are listed by REPORT LUNS.
* All 512 blocks of disk 0 match, in transfers of 1 to 16 blocks and with all
  four READ opcodes. There is an interrupt for each command.
* Both controllers read at the same time, without help from the driver's timer.
* Lengths that are odd or shorter than the buffer, a block past the end and an
  unknown opcode give the right lengths and sense data.
* 500 blocks are written to disk 1 with four WRITE opcodes, flushed and read
  back. After the run the host compares the whole image with what it expects.
* A write to disk 0 fails with DATA PROTECT.
* The bad sector gives a read error. The blocks next to it are fine.
* Twelve 64 KiB reads of the slow disk succeed while another disk is read.
* `udi_channel_op_abort()` for a running read, a waiting read and a running
  write. The reads end at once, the write finishes, and the other nine succeed.
  Late data of the aborted read gets to no other command.
* A command past its deadline makes the driver reset the controller. All units
  work afterwards.
* Abort task set, target reset and bus reset, each with twelve commands
  outstanding. LUN reset fails, as QEMU has none, and disturbs no command.
* With INTx disabled a command still finishes, by the driver's timer.
* Wrong directions and lengths and missing buffers are refused.
* The driver is unloaded and bound to both controllers again, twice. All units
  come back with the right data, and the second round does not leave more heap
  in use than the first.
* Unbind with eleven reads and a write outstanding. The write finishes, the
  reads are returned, the DMA memory is freed, and the second controller still
  works.

The host also checks the slow disk for the two writes, the read-only images for
changes, the bindings, and that there were exactly three resets.

The `single` boot has one controller with one request slot. It reads, writes and
queues twelve commands. Then the test takes bus mastering away for a moment.
QEMU never gives the slot back after that, so the driver has to take the
controller out of service and fail what waits. It is then loaded two more times
and must refuse the controller, without a leak.

The `corrupt` boot shows that the data comparison can fail. One byte of disk 0 is
wrong, and the guest must report that sector and nothing else.

QEMU may finish a few commands before an abort or reset gets to them, so for
those checks more than four of the twelve have to end with the expected status.
