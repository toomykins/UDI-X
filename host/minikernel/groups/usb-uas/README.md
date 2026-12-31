# usb-uas

QEMU's USB Attached SCSI device through
[`udi_uas`](../../../../drivers/udi_uas/PROVENANCE.md), on x86-64, RV64 and
AArch64.

One device has five logical units with gaps in their numbers: a read-only disk
(LUN 0), a writable one (1), a slow one limited to ten requests a second (2),
one with a bad sector (5) and a CD (100). The ordinary SCSI mapper has all but
the slow disk. That one has a client of its own, `pd.c`, which sends 24
commands at a time. `disks.h` has the checks that [`usb-bot`](../usb-bot/README.md)
shares.

`make check-usb-uas` boots three times. The first boot uses xHCI, on a port that
has high speed only, and has 19 checks:

* All units are found, with the right sizes.
* All 4096 blocks of disk 0 match, in transfers of 1 to 128 blocks and with
  all four READ opcodes. There is an interrupt for each command.
* Short transfers have the right length. A block past the end and an unknown
  opcode give the right sense data.
* The CD's 512 blocks match.
* 2560 blocks are written to disk 1 with three WRITE opcodes, flushed and
  read back. After the run the host compares the whole image with what it
  expects.
* A write to disk 0 fails with DATA PROTECT.
* The bad sector gives a read error. The blocks next to it are fine.
* 24 reads of 64 KiB from the slow disk succeed while another disk is read.
* `udi_channel_op_abort()` for a running and a waiting command. The other 22
  succeed.
* A command past its deadline is aborted. The seven before it succeed.
* Abort task set, LUN reset and target reset, each with 24 commands
  outstanding. The units report the resets as unit attention.
* 1 MiB in one command. Then eight more have a deadline while QEMU still reads,
  and the driver has to cut the transfer off before it aborts the command.
* Data phases that the client did not provide for, and wrong requests, end in
  errors. The next command works each time.
* `drive.py` removes the device. All children are unbound.
* It plugs the device in again, now without a CD. The written data is still
  there.
* It stalls the slow disk and removes the device while 24 commands are
  outstanding. All come back.
* It plugs the device in once more.
* It adds a second device at SuperSpeed. The driver has to refuse it.
* Unbind with 24 commands outstanding returns all of them.

The run also checks the bindings, that the driver aborted commands and reset
units, that it never took the device out of service, and that the read-only
images did not change.

The `ehci` boot repeats this on an EHCI controller, without the SuperSpeed
device.

The `corrupt` boot shows that the data comparison can fail. One byte of disk 0
is wrong, and the guest must report that block and nothing else.

QEMU may finish a few commands before an abort or reset gets to them, so for
those checks more than 12 of the 24 have to end with the expected status.

QEMU 8.2.2 stops with the assertion "canceled usb packet not found" if the
device is removed while the controller waits for data that the device has
announced. It announces the data of the next command when any command ends,
even if the disk has not delivered it. That is why the disk stalls and no CD is
being polled when the device is removed with commands outstanding. Removal
during a data transfer is therefore not tested.
