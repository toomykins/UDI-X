# mptsas

QEMU's `mptsas1068` through [`udi_mptsas`](../../../../drivers/udi_mptsas/PROVENANCE.md),
on x86-64, RV64 and AArch64.

There are two adapters on one interrupt line. The first has seven disks and a
CD at seven of its eight targets, among them a target with two units, a disk
that fails to read sector 100 and one that QEMU limits to two commands a
second. Six units belong to the test's own SCSI client, `pd.c`, which keeps up
to 64 commands outstanding on each. The ordinary mapper has the CD, a disk and
the second adapter's disk.

The plain boot has 22 checks in the guest:

* All units are found, at the right addresses. None is found twice.
* With 32 commands of 1 to 128 blocks outstanding, 4 MiB are read and
  compared with the image. Interrupts arrive.
* 2 MiB are written in the same way. After the run the host compares the image
  with the expected one, which also shows that no other block changed.
* Two units of a target have their own data, and the one with a read-only
  image refuses a write with sense 07/27/00.
* The CD and two disks are read completely through the ordinary mapper.
* Both adapters work at the same time.
* Sense data arrives for a bad address, an unknown command and a failed read.
  Too much data and an impossible length are errors. A short transfer is not,
  and its bytes are compared.
* Of 64 commands for one disk some are refused. Another disk still reads.
* With INTx disabled in the PCI command register a read finishes by the timer.
* Commands time out, first with an abort that works, then with one that takes
  too long, so the driver resets the adapter.
* `udi_channel_op_abort()` ends a waiting command and one at the adapter.
* Each control function ends the open commands with the right status. The
  resets are followed by the disk's unit attention, the others are not.
* The guest puts a request of an unknown kind into the request FIFO. The IOC
  faults, and the driver restarts it.
* `drive.py` removes a disk. Commands to it get `UDI_SCSI_STAT_NOT_PRESENT`.
* Unbind with eight reads outstanding returns all of them. `drive.py` finds the
  IOC ready and its interrupts masked. The memory is free again.
* The second adapter still reads, then unbinds too.

The host also checks that the other eight images are unchanged.

`badimage` has one wrong byte in the first disk. The guest must report exactly
one failure and name the block.

`dead` switches off the first adapter's memory space while reads are out. All
commands fail after the driver has tried a reset for 30 s, the driver unbinds
and the second adapter works on.
