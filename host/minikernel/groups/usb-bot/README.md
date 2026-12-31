# usb-bot

QEMU's bulk-only USB storage device with all 16 logical units through
[`udi_umass`](../../../../drivers/udi_umass/PROVENANCE.md), on x86-64, RV64 and
AArch64. This `udi_umass` is built to allow writes, for the disposable images.
[`usb-bot-ro`](../usb-bot-ro/README.md) has the ordinary one.

The units are a read-only disk (LUN 0), a writable one (1), a CD (2), a disk with
a bad sector (3), eleven small disks (4 to 14) and a slow one limited to ten
requests a second (15). The ordinary SCSI mapper has room for LUNs 0 to 7 and
refuses 8 to 14. The last one has the test client of
[`usb-uas`](../usb-uas/README.md), whose checks of disks and CD are used here
too.

`make check-usb-bot` boots three times. The first boot uses xHCI at SuperSpeed
and has 14 checks:

* The units are found, with the right sizes.
* All 4096 blocks of disk 0 match, and there are interrupts.
* LUNs 4 to 7 each have their own data.
* Short transfers have the right length, although the device pads them. Errors
  give the right sense data.
* The CD's 512 blocks match.
* 2560 blocks are written to disk 1 and read back. After the run the host
  compares the whole image with what it expects.
* A write to disk 0 fails with DATA PROTECT.
* The bad sector gives a read error. The blocks next to it are fine. QEMU's
  answer to REQUEST SENSE is only useful for LUN 0, so the sense data is the
  one for a missing unit.
* 24 reads of 64 KiB from LUN 15 wait in the driver's queue, and a read of LUN 0
  gets its turn.
* 1 MiB in one command, then again with a deadline before its end. The driver
  does the reset recovery and both disks work.
* A reset request between two commands.
* `drive.py` removes the device while 24 commands are outstanding. All come
  back.
* It plugs the device in again. The written data is still there.
* Unbind with 24 commands outstanding returns all of them.

The `ehci` boot repeats this at high speed on an EHCI controller. The `corrupt`
boot has one wrong byte on disk 0, which the guest must report.
