# fdc

[`udi_fdc`](../../../drivers/udi_fdc/PROVENANCE.md) on controllers without a DMA
channel. All data goes through the FIFO.

| Case | Board | Controller | Disks |
|---|---|---|---|
| `sun` | `SS-5` (SPARCstation 5) | `sun-fdtwo` | 1.44 MB. There is no second drive |
| `jazz` | `magnum` (MIPS Magnum, little-endian) | `sysbus-fdc` | 1.44 MB, and 720 KB write-protected |

    make check-qtest GROUP=fdc

* Exactly the drives of the board appear, with the size of their disks.
* Reads across a track and a cylinder and at both ends of the disk equal the
  image. Reads past the end are refused. There is at least one interrupt for
  every four sectors.
* Seven blocks written across a cylinder boundary are read back. The image has
  them and is otherwise unchanged.
* `sun`: the status register reads 0 for a while, and the driver recovers. If
  it stays 0, the read fails, and the next one works. If it offers data during
  a seek, that is dropped.
* `jazz`: a write to the protected disk is refused. A 1.44 MB disk is put into
  the second drive. The next read reports the change, and then the new disk is
  read. Another one of the same format, put in during a read of 128 blocks,
  ends that read.
* Unbind ends a read that is under way, in `sun` one that waits for an
  interrupt. The controller is then in reset with the motors off.

`make check-qtest-faults GROUP=fdc` changes one bit on the disk or of what was
written, and withholds the interrupts. Each run must fail.

Only parts of the disks are read, as every byte takes several register
accesses. The [minikernel group](../../../host/minikernel/groups/fdc/README.md)
reads whole disks. The test does not show that the driver runs on a SPARC or
MIPS CPU. The Sun's auxiliary I/O register is not used.
