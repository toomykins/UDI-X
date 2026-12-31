# fwcfg

QEMU's firmware configuration device through
[`udi_fwcfg`](../../../../drivers/udi_fwcfg/PROVENANCE.md): the I/O ports of the
PC on x86-64, the memory-mapped device of the `virt` boards on RV64 and AArch64.
`vmcoreinfo` is present on all three, `vmgenid` on x86-64, the only one of
them for which QEMU has it.

The device is also how the launcher names the group. The kernel reads it for
that before UDI starts. The driver has it afterwards.

`make check-fwcfg` boots three times. The first boot has eleven checks on
x86-64 and ten elsewhere:

* Files are found by their names, one with the longest name that QEMU allows.
  Names that are a part of another, or longer, are not found. Bytes past the end
  of an item read as zero.
* A file of 100,000 bytes, made by the host, has the right contents, read as
  a whole and in eleven parts around the driver's block sizes and the end. For
  one read of 10,000 bytes [`run.sh`](run.sh) counts the register accesses in
  QEMU's trace: ten writes to the DMA address, none to the selector and no read
  of the data register.
* Requests still work after the kernel has selected another item.
* Bad requests get the documented status. QEMU itself refuses a write to a
  read-only file and to an absent item.
* The host dumps the machine twice with `dump-guest-memory`.
  [`drive.py`](drive.py) finds the guest's ELF note in it, first one of 5,001
  bytes, then its replacement of 64,000 bytes, and compares every byte.
* A write to a part of `etc/vmcoreinfo` changes that part. One past its end fails.
  The dump then has no note, as QEMU wants the record written as a whole.
* A withdrawn note is not in the dump.
* The generation ID is the one that `query-vm-generation-id` gives (x86-64).
* Of twelve requests at once, nine complete and three get `UDI_STAT_BUSY`.
* The driver is unloaded and bound again twice with the same heap in use, though
  it had two notes in between. The host sees the last note before that and none
  after it.
* Unbind during a read of 4 MiB terminates that request and three that wait.

On x86-64 the group also declares a second device where there is none. The driver
must refuse it.

The `nodma` boot turns the DMA interface off. The driver then uses the selector
and the data register, which the same count shows. Writes are refused, and there
is no vmcoreinfo or vmgenid, as QEMU does not start with them. On x86-64 this
is the board `pc-i440fx-2.4`, because QEMU loads the kernel with DMA on
newer ones.

The `damaged` boot changes byte 70,000 of the file. The guest must report
exactly that byte.

[`fwcfg-fault`](../fwcfg-fault/README.md) makes the device late or fail.
[`fwcfg-move`](../fwcfg-move/README.md) moves the machine to another QEMU, on q35
and AArch64.
