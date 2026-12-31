# pvscsi

VMware's paravirtual SCSI adapter in QEMU through
[`udi_pvscsi`](../../../../drivers/udi_pvscsi/PROVENANCE.md), on x86-64, RV64
and AArch64.

One adapter has five targets: a read-only disk (0), a writable one (1), a slow
one limited to ten requests a second (5), one with a bad sector (6) and a CD
(63). The ordinary SCSI mapper has all but the slow disk. That one has a
client of its own, `pd.c`, which sends twelve commands at a time.

`make check-pvscsi` boots four times. The first boot has 16 checks:

* All targets are found, with the right sizes.
* All 4096 blocks of disk 0 match, in transfers of 1 to 128 blocks and with
  all four READ opcodes. There is an interrupt for each command.
* Short transfers have the right length. Too much data, a block past the end
  and an unknown opcode give the right errors and sense data.
* The CD's 512 blocks match.
* 2560 blocks are written to disk 1 with three WRITE opcodes, flushed and
  read back. After the run the host compares the whole image with what it
  expects.
* A write to disk 0 fails with DATA PROTECT.
* The bad sector gives a read error. The blocks next to it are fine.
* Twelve 64 KiB reads of the slow disk succeed while another disk is read.
* `udi_channel_op_abort()` for a running and a waiting command. The other
  ten succeed.
* A command past its deadline is aborted. The seven before it succeed.
* Abort task set, LUN reset and bus reset, each with twelve commands
  outstanding. The targets report the resets as unit attention.
* Without bus mastering the adapter ignores new commands. The driver has to
  reset it, and all targets work afterwards.
* With INTx disabled a command still finishes, by the driver's timer.
* Wrong directions and lengths, short CDBs and missing buffers are refused.
* `drive.py` plugs a sixth disk into the adapter and removes it, twice. The
  second round must leave as much heap in use as the first.
* Unbind with twelve commands outstanding returns all of them and frees the
  DMA memory.

The run also checks the bindings, that the driver reset the adapter once, and
that the read-only images did not change.

The `old` boot repeats this with an adapter that has no hot-plug messages,
the older subsystem ID and no PCI Express capability. The plugged disk must
not appear.

The `shared` boot has two adapters on one interrupt line. One reads a disk
while the other has commands outstanding. Then `drive.py` removes the slow
disk while it has twelve commands. More than four have to end as "not
present", the others may succeed, and the disk's client must go away. Last,
one adapter is unbound, the other still reads, and is unbound too.

The `corrupt` boot shows that the data comparison can fail. One byte of disk 0
is wrong, and the guest must report that block and nothing else.

QEMU may finish a few commands before an abort or reset gets to them, so for
those checks more than four of the twelve have to end with the expected
status. The log says how many were terminated at unbind.
