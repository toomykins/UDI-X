# megasas

QEMU's `megasas` (SAS1078) and `megasas-gen2` (SAS2108) through
[`udi_megasas`](../../../../drivers/udi_megasas/PROVENANCE.md), on x86-64, RV64
and AArch64. Both are present in every boot and share an interrupt line. Each
has four disks (512-byte blocks, one with 4096) and a CD drive. The disk in ID 0
is bound by the ordinary disk mapper, the others by `xscsi.c`, a client that
sends any CDB, up to 100 at a time, and shows the driver's exact answers.

`make check-megasas` boots seven times. The plain boot checks on each
controller:

* Every block of the mapper's disk, two raw disks and the CD drive has the
  host's data, with READ(6) to READ(16) and with FUA.
* Nine writes of 512 bytes to 128 KiB read back. Afterwards `check_writes.py`
  compares the images: those sectors and no others have changed. The images
  of the other disks are unchanged.
* Reads past the end, an unknown command, buffers that do not fit the CDB and a
  request that is too large get the right sense data or status.
* 96 requests at once complete with the right data, 4 more are refused.
* On a disk limited to 50 requests/s, five requests with a short timeout are
  aborted and the 20 before them complete. A host too busy to run the guest in
  time gets up to six attempts.
* ABORT TASK SET ends 96 requests.
* Each read has an interrupt. With INTx off in the PCI command register, reads
  still finish by the driver's timer.
* Unbind with 96 requests outstanding answers all of them, some with
  `UDI_STAT_TERMINATED`. The firmware is READY afterwards, and the other
  controller's 96 requests are not disturbed.

QEMU's trace shows from outside that the device executed LD READ, LD WRITE,
pass-through and ABORT frames, cache flushes and shutdowns.

| Variant | |
|---|---|
| `jbod` | The same with `use_jbod=on`. All disks are physical devices, one of them at LUN 3 |
| `faults` | The firmware restarts with requests outstanding, which then complete. A stopped SAS2108 works again after a chip reset. A stopped SAS1078 fails all requests and can be unbound |
| `small` | Controllers with four commands and 16 scatter list entries. This wraps the reply queue often and limits a command to 64 KiB |
| `readonly` | The driver built with `-DMEGASAS_READ_ONLY`. It refuses 24 commands that write or could, reports write protection and reads as before. No image changes |
| `badbind` | Two SAS1078, one with a firmware fault and one that reads all ones. Their binds fail, and the SAS2108 on the same line works. The guest makes these faults: it points the driver at the MSI-X table, which is memory, in place of the registers |
| `badimage` | One byte of a disk is wrong. The guest must report that sector and nothing else |
