# macio-ide

[`udi_macio_ide`](../../../drivers/udi_macio_ide/PROVENANCE.md) on the ATA cells
and DBDMA channels of `g3beige` (Heathrow) and `mac99` (KeyLargo): a disk and a
CompactFlash card on the first cell, a CD-ROM on the second. The test gives the
mac-io chip its PCI address, as the firmware would.

    make check-qtest GROUP=macio-ide

| Case | Checks |
|---|---|
| `g3beige`, `mac99` | All blocks of the three media in reads of 1 block to 64 KiB, with interrupts. The DBDMA command in memory is written back and the channel has stopped. DMA timing. Reads past the end, READ(12), VERIFY. Three drives at a time. Writes arrive in the image files, nothing else changes there. One read and one write fail in the image (blkdebug) and are reported. A drive that hangs is reset after 20 s, and the waiting request for the other drive succeeds. A CD is ejected. Unbinding with one request running and one waiting, which also flushes the drives |
| `pio` | No DBDMA registers: parts of both media, writes and failing blocks with PIO |
| `polled` | No interrupt |
| `ultra`, `unknown` | A KeyLargo cell called `ata-4` gets the timing for its faster clock, one with another name uses PIO |
| `trouble` | Injected values: a dead DBDMA channel, a DBDMA command in memory with a residue or without a status, a drive that stays busy for 12 s, a channel that does not stop, after which PIO works |
| `strange` | Injected register values, with PIO: an old Status for 400 ns after a command, a packet or a block of data, a CD drive that announces more bytes than it was asked for, and one that asks for data during a read |
| `shared` | An interrupt of another device on the line is not claimed |
| `again`, `ppc64` | Unbind and bind again, on `mac99` of both QEMU programs |
| `big` | Reads around sector 2^28 of a 128 GiB disk, and a write of the last sector |
| `empty` | No drive |
| `refused` | Too few registers, or another chip |

`make check-qtest-faults GROUP=macio-ide` withholds the interrupts, changes one
bit on the disk or the CD, and one of what was written. Each run must fail.

## What the models leave out

* Any effect of the timing register. The test only compares its value with one
  computed by hand from the ATA-7 times.
* Time: a transfer is over at once. For the hanging drive and the unbind, the
  test holds the interrupt back and makes Status read as busy.
* Stopping a DBDMA channel in the middle of a transfer. The stuck channel is a
  false value in its status register, while the real one has stopped.
* A failed DMA read has the error bits of a medium error, and one with PIO those
  of an aborted command. The test expects each.
* Packet commands that send data. QEMU's CD drive has none.
