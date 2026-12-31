# umtp

QEMU's `usb-mtp` through [`udi_umtp`](../../../../drivers/udi_umtp/PROVENANCE.md),
on x86-64, RV64 and AArch64.

The device exports a directory that `run.sh` makes in the run's own directory,
with six files and a folder. `drive.py` looks at the directory while the guest
works, and at the USB packets that QEMU records.

`make check-umtp` boots seven times. The plain boot uses xHCI and has 16 checks:

* DeviceInfo and StorageInfo name QEMU and the directory.
* The listing has the right names, sizes and dates. A hidden file is missing.
* Six files of 0 to 300001 bytes and eight parts of one have the right bytes,
  with interrupts.
* Error responses reach the client. The driver refuses what would end the
  session, buffers of the wrong size and an object without an ObjectInfo.
* A file that does not fit into the buffer is cancelled, and the next
  transaction works. The recording shows the cancel requests and that both bulk
  endpoints were cleared after each.
* 27 files with sizes around packets, pages and 512 KiB: the host compares
  those that are written, and QEMU cannot take the others.
* The host finds 48 files with names of 3 to 250 characters.
* A second ObjectInfo replaces the first. An object of another size than
  announced is refused.
* All this caused more events than the driver keeps. When QEMU has sent them all,
  the guest reads the last 16. The host compares them with the recording, and the
  driver's count of the lost ones too.
* A folder and a file in it are made, read and deleted.
* The host makes, changes and deletes a file, and the guest gets the events
  and the new contents.
* Nine requests are served, the tenth is refused.
* The device is unplugged while the guest reads.
* Three more devices are plugged in and unbound: during a read with three
  requests waiting, during a write, and with an ObjectInfo but no object. All
  requests end as terminated, the recording ends with a closed session, and no
  memory is lost.

The `ehci`, `uhci` and `ohci` boots do the same with those controllers. At full
speed, eight of the 27 sizes are refused. `run.sh` checks that the driver
replaces waiting interrupt transfers behind xHCI and nowhere else.

In the `slow` boot a UHCI controller moves one packet per millisecond. Data in
each direction runs into a short timeout, and the next transactions work. On a
busy host the command itself can time out. The USB recording shows this, and the
transaction is tried again, up to 20 times.

In the `readonly` boot QEMU refuses to write, and the host checks that the
directory is unchanged.

The `badfile` boot shows that the comparison can fail: one byte of a file is
wrong, and the guest must report exactly that byte.
