# usb-bot-ro

The ordinary, read-only [`udi_umass`](../../../../drivers/udi_umass/PROVENANCE.md)
with a CD drive (LUN 0) and a disk (LUN 1) on QEMU's `usb-bot`, on x86-64, RV64
and AArch64.

`make check-usb-bot-ro` boots once, with xHCI, and has four checks:

* Blocks of the CD and the disk match.
* The driver lets a CD drive's own read-only commands through: table of
  contents, configuration, event status and disc information have the right
  contents. READ CD reaches the drive, which does not know it.
* It refuses an eject, a write to the disk, and two CD opcodes that are UNMAP and
  XPWRITE for a disk.
* Unbind.

The disk is writable in QEMU. After the run the host compares both images with
the originals.
