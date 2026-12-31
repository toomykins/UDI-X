# lsi53c8xx

QEMU's `lsi53c895a` and `lsi53c810` through
[`udi_lsi53c8xx`](../../../../drivers/udi_lsi53c8xx/PROVENANCE.md), on
x86-64, RV64 and AArch64.

The adapter under test has four disks, a CD and one more disk that QEMU
throttles. Target 4 is absent. An adapter of the other model without devices
shares its interrupt line. The SCSI disk mapper has all devices except the
throttled disk. That one belongs to a small client in `rawmap.c`, which can
queue commands, choose timeouts and send control requests.

`make check-lsi53c8xx` boots three times. The plain boot tests the 53C895A
and `c810` the 53C810, with the same seventeen checks:

* Names, sizes and block sizes of all devices.
* Every byte of two disks, the CD and a read-only disk (four checks).
* 200 reads of 32 KiB, always five targets at once.
* 256 KiB written to each of two disks at the same time, read back and
  flushed. `drive.py` compares every block of both images.
* Sense data for a read past the end and for a write to the read-only disk.
* With INTx disabled in the PCI command register a read still finishes, by the
  driver's timer.
* Five commands to one target run in order. A sixth gets `UDI_STAT_BUSY`.
* A short INQUIRY shortens the buffer. Reads and writes that do not fit
  their buffer fail, and `drive.py` sees no made-up data on the disk.
* A slow read times out and gets an ABORT message. The next read works.
* A slow write times out. QEMU's target keeps the bus, so the driver resets
  it. All targets work again after a UNIT ATTENTION. Whether the block was
  written is left open.
* Abort, clear task set, target reset and bus reset each end a command.
* `drive.py` removes a disk. Its next command fails at once, and the other
  targets go on.
* Interrupts arrived, on a line that both adapters share.
* Unbind with one command in progress and four waiting returns all five and
  frees the buffers.

`run.sh` checks that the CD, the read-only disk and the removed disk are
unchanged. QEMU's trace must show at least 100 reselections, exactly four ABORT
messages, a CLEAR QUEUE and a BUS DEVICE RESET message, and as the last failed
selection that of the removed disk.

`badimage` shows that the comparison can fail. One byte of a disk image is
wrong, and the guest must report exactly that block.
