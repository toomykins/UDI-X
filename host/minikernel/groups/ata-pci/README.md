# ata-pci

PCI IDE through [`udi_ata`](../../../../drivers/udi_ata/PROVENANCE.md), on
x86-64. QEMU 8.2.2 offers PIIX IDE to PCs only.

| Boot | Machine | Controller |
|---|---|---|
| `ata-pci` | `q35` | `piix4-ide`, 8086:7111. The `pc` machine cannot take one, as its own PIIX3 has the same ISA ports |
| `ata-pci.piix3` | `pc` | The machine's PIIX3 IDE, 8086:7010 |
| `ata-pci.badimage` | `q35` | One wrong byte on the card |

The primary channel has a CompactFlash card (`ide-cf`) and a disk (`ide-hd`),
the secondary a CD drive (`ide-cd`). [`media.sh`](media.sh) makes the images
from `mk_pattern()`. The first two boots have eleven checks:

* All three are found with the right name, size and removable flag. The card
  uses multiword DMA and LBA28, the disk Ultra DMA and LBA48.
* Every block of the three media matches, with at least one interrupt per read.
* Three reads run at the same time, 12 times over.
* Reads past the end fail with sense 05/21/00. VERIFY(10) works.
* Card and disk are written, read back in full and flushed. `drive.py`
  compares both image files completely.
* `blkdebug` fails one read and one write of the card. Both give sense
  0B/00/00, and the repeated command works.
* With the card slowed down, a read exceeds the driver's timeout. It fails,
  the channel is reset once, and everything can be read again.
* The driver is unbound during a read of the slowed-down disk, with a read of
  the card queued behind it. The first completes, the second comes back as
  failed. A write to the card that was not flushed is flushed, as QEMU's
  statistics show, and the memory is free again.
* A command given to the card by hand then interrupts nobody.

`badimage` must fail in the guest, at the wrong byte.

The driver here is built with `-DATA_ALLOW_WRITES` and a timeout of 2 s. The
ordinary build refuses writes. `make check-ata` tests that, and also LBA48
addresses and an empty CD drive.

[`ahci-cf`](../ahci-cf/README.md) runs the same `test.c` behind AHCI.
