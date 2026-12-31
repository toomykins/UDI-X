# mmio-ide

[`udi_ata`](../../../drivers/udi_ata/PROVENANCE.md) on the memory-mapped IDE
channel of the SH-4 board `r2d`, QEMU's `mmio-ide`. Its registers are two bytes
apart. QEMU has the board for little- and big-endian CPUs, and the cases ending
in `eb` use the second. The board has a CompactFlash slot only. The test also
puts a disk or a CD drive on the channel.

    make check-qtest GROUP=mmio-ide

| Case | Checks |
|---|---|
| `sh4`, `sh4eb` | All sectors of a card and a disk in reads of 1 sector to 64 KiB. Reads past the end, READ(12), VERIFY. Both drives at a time. Writes arrive in the image files, nothing else changes there, and each ends with an interrupt. One read and one write fail in the image (blkdebug) and are reported. A card that hangs, with a command or before one, is reset after 2 s, and the request for the disk that waited succeeds. Unbinding with one request running and one waiting. No interrupt afterwards |
| `cd`, `cd-eb` | All blocks of a CD with interrupts, reads past the end, a read after the medium was ejected |
| `polled` | No interrupt |
| `shared` | Another device's interrupt is refused while the drive is busy, and does no harm when the drive is idle |
| `again` | Unbind. All registers read as FFh: refused, and nothing stays mapped. Bind again |
| `empty` | No drive |
| `refused` | One register set, too few registers, a shift that is too large, no registers |

`make check-qtest-faults GROUP=mmio-ide` withholds the interrupts, changes one
bit on the disk or the CD, and one of what was written. Each run must fail.

## Notes

* The node, `ata-generic` with `reg-shift` 1, is the test's: Linux describes
  this board in C.
* QEMU connects the channel's interrupt before a test could intercept it. The
  test takes the line from QEMU's trace of the interrupt controller, and lets it
  through in the board's FPGA, as a kernel would.
* While a list looks for the next sector, QEMU already has it ready. Reading
  Status takes the interrupt away, so reads of disks cause hardly any here. The
  group [ata-isa](../../../host/minikernel/groups/ata-isa/README.md) counts them.
* For the drive that hangs and for the unbind, the test holds the interrupt back
  and makes Status read as busy.
