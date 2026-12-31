# sr

QEMU's `scsi-cd` through [`udi_sr`](../../../../drivers/udi_sr/PROVENANCE.md),
on x86-64, RV64 and AArch64. Every block of the disc images names its disc and
its number. `drive.py` changes the discs and looks at the tray through QMP. The
images must be unchanged afterwards.

`make check-sr` boots five times. The first boot uses `virtio-scsi-pci`:

* Identity, and every block of a CD, with 16 reads of 1 to 32 blocks in flight.
* Bad ranges, stale media generations, writes and unknown operations are
  refused. Of 20 reads at once, 17 finish and three get `UDI_STAT_BUSY`.
* The table of contents.
* Eject and load. QEMU reports the tray open, then closed.
* With the tray locked, neither the driver nor QEMU can eject. The driver
  passes on QEMU's request to eject.
* The host changes the disc, removes it and inserts a DVD. A read that names
  the old disc fails.
* A disc with injected errors: a bad block, a lasting and a passing aborted
  command, a drive failure, and one TASK SET FULL that is retried after 200 ms.
* Unbind with 12 reads and three tray requests outstanding. QEMU then reports
  the tray unlocked.

`empty` starts without a disc, on `q35` for x86-64. It counts the change
events, and checks that the lock is renewed when the host forces a disc out. It
unbinds the tray's client during a LOCK, and then the idle drive.

`usb` puts the drive on `usb-bot` behind `qemu-xhci`. The profile, the table of
contents, the lock and the host's request to eject work, and eject is refused.
The disc changes, then the drive is unplugged while eight reads are
outstanding.

`usb-old` is the same with a drive that has no table of contents, profile or
media events. No such drive is in QEMU: `old_drive.c` stands between `udi_sr`
and `udi_umass` and replaces the opcodes of these commands by an unknown one,
which `udi_umass` refuses. The driver has to notice the new disc from the unit
attention.

`badimage` shows that the comparison can fail. One byte of block 613 is wrong,
and the guest must report exactly that block.
