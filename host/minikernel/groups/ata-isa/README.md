# ata-isa

IDE channels on the ISA bus, QEMU's `isa-ide`, through
[`udi_ata`](../../../../drivers/udi_ata/PROVENANCE.md). x86-64 only, as they
have fixed ports. Each channel is a device of its own, with the IDs 5043:0600,
and uses PIO.

| Boot | Machine | Channels |
|---|---|---|
| `ata-isa` | `isapc`, a PC without PCI | The machine's two: 1F0/3F6 line 14, 170/376 line 15 |
| `ata-isa.moved` | `q35` | `-device isa-ide`, 1E8/3EE line 5 and 168/36E line 7 |
| `ata-isa.mixed` | `pc` | The PCI function PIIX3 for card and disk, and `isa-ide` 168/36E line 7 for the CD |
| `ata-isa.absent` | `q35` | One without a drive, one that is declared and does not exist |
| `ata-isa.wrongirq` | `q35` | The usual two, but the first interrupts on line 5 |
| `ata-isa.badimage` | `q35` | The usual two, one wrong byte on the card |

The first three run the eleven checks of [ata-pci](../ata-pci/README.md), with
its images, `test.c` and `drive.py`: a CompactFlash card (`ide-cf`) and a disk
(`ide-hd`) on the first channel, a CD drive (`ide-cd`) on the second. The
differences are:

* The read that hangs is the first one after the card was slowed down. QEMU
  limits every sector by itself with PIO.
* Two instances are unbound. The first has requests outstanding, and the CD is
  read once more before the second goes.

`absent` checks that the empty channel is bound without a unit and unbound
again, and that the driver refuses the other one. `wrongirq` must fail because
no interrupt arrives, although the driver's timer keeps the data right, and
`badimage` at the wrong byte.
