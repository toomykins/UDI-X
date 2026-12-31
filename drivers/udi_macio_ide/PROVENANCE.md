# udi_macio_ide provenance

Original code for this port (BSD 3-clause). The structure of the command engine
follows this project's own `drivers/udi_ata`, and the translation between SCSI
and ATA is `drivers/common/sat`. No Linux or QEMU code was copied.

| Source | Used for |
|---|---|
| T13 ATA/ATAPI-7 | commands, protocols, software reset, signatures, times of the multiword DMA modes |
| Linux 6.17.7, `drivers/ata/pata_macio.c` and `asm/dbdma.h` (GPL) | hardware facts: register offsets, fields and clocks of the timing register, the interrupt register, `compatible` and node names, DBDMA registers and command format |
| QEMU, `hw/ide/macio.c` and `hw/misc/macio/` (GPL) | what the models do, their addresses and interrupt inputs |

## What it does

* One instance for each ATA cell of Heathrow, Paddington (`heathrow-ata`) and
  KeyLargo (`keylargo-ata`), with a `udi_scsi` child for each of its two drives.
* Multiword DMA through the cell's DBDMA channel for disks and for READ(10) and
  READ(12) of ATAPI drives. PIO for all else, and for everything if the node
  has no DBDMA registers, if a KeyLargo node is called neither `ata-3` nor
  `ata-4`, or once the channel does not stop any more.
* One DBDMA command for each ATA command of up to 32 KiB. With several, QEMU
  8.2.2 completes the ATA command without an error although a read in the middle
  failed.
* Without an interrupt, a 2 ms timer looks at the drive.
* Disks are writable. Unbind writes back the cache of a disk that was written.

## Tests

[`tests/qtest/macio-ide`](../../tests/qtest/macio-ide/README.md) with QEMU 8.2.2:
`macio-ide` and `mac-dbdma` in `g3beige` and `mac99` of qemu-system-ppc and
`mac99` of qemu-system-ppc64, with `ide-hd`, `ide-cf` and `ide-cd`.

## Limits

* Never run on a Macintosh, nor on a big-endian CPU: the qtest host is x86-64.
  No minikernel guest has a mac-io chip.
* The firmware must have enabled the cell and programmed its PIO timing. The
  driver does neither.
* The DMA timing follows ATA-7 and the clocks known from Linux. QEMU stores the
  value but ignores it.
* No Ultra DMA. Not supported: `ohare-ata`, `kauai-ata`, `K2-UATA`, `shasta-ata`,
  media bays and hot-plug.
* One command runs at a time for both drives of a cell. The client cannot abort
  one. A command that hangs ends with its timeout and a reset of both drives.
* On Heathrow nothing tells whether the drive raised the interrupt. The driver
  claims it whenever the drive is not busy. The line is not shared there.
* Packet commands that send data to the drive are not tested, as QEMU's has none.
* If the DBDMA channel is still active at unbind, its memory is never freed.
  This is not tested.
