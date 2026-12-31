# vio9p

Directories that QEMU shares, through
[`udi_vio9p`](../../../../drivers/udi_vio9p/PROVENANCE.md), on x86-64, RV64
and AArch64. [`p9.c`](p9.c) is a small 9P2000.L client for the test.

`make check-vio9p` boots three times. All shares are directories in `$RUN`.

The first boot has three devices: `virtio-9p-pci` with a read-write share,
`virtio-9p-pci-transitional` with a read-only one, and
`virtio-9p-pci-non-transitional` with security model `mapped-file`.

* Each share is found by its mount tag, and a 100000-byte file in it matches
  the host's pattern. Interrupts arrive from each device.
* The guest writes a file, makes a directory, renames a file and removes one.
  The launcher checks all four in the host's directory.
* 150 directory entries arrive once each, in several replies.
* Owner and mode of a file in the mapped share arrive in QEMU's metadata.
* `ENOENT`, `EROFS` and `EOPNOTSUPP` arrive from the server. The read-only
  directory is unchanged afterwards.
* The driver refuses 14 bad requests, and reports a reply that has no room.
* With INTx disabled in the PCI command register, eight requests complete by
  the driver's timer and a ninth gets `UDI_STAT_BUSY`. Interrupts work again
  afterwards.
* A malformed message makes QEMU stop one device. The driver reports it, and
  another share still works.
* Three drivers unbind, two of them with six requests outstanding each, and
  free their memory.

The `slow` boot limits a share to 300 bytes a second, so requests stay in the
device. It takes about a minute, and uses the q35 machine on x86-64.

* `Tflush` cancels a read in the device, which then has no reply.
* Another request works while a read hangs.
* Four reads in the device and one that waits time out after 20 seconds. The
  next request gets a slot only when the device returns one, and the four late
  replies are dropped.
* With all slots taken, `Tflush` still gets through and removes a request
  that waits in the driver.
* A second `Tflush`, for which there is no slot, goes before the reads that
  wait and cancels its read.
* The driver unbinds with four reads in the device and one that waits.

The `corrupt` boot shows that the comparison can fail. One byte of the
read-only file is wrong, and the guest must report exactly this byte.
