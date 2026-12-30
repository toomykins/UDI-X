# acpi-erst

QEMU's store for ACPI error records through
[`udi_erst`](../../../../drivers/udi_erst/PROVENANCE.md), on x86-64, RV64 and
AArch64. Three devices each have a file in the run directory: `big` with
records of up to 256 KiB, `log` with 8 KiB, the default, and `small` with
4 KiB. QEMU creates `big` and `small`. [`drive.py`](drive.py) makes `log`, with
100 records and a header of three slots, from the format in QEMU's
`acpi_erst.rst`.

`drive.py` repeats each step of the guest in its own copy of the stores. Eight
times the guest stops and the host compares all three files with these copies,
every byte. After QEMU has ended, [`run.sh`](run.sh) compares them once more.

`make check-acpi-erst` boots twice. The first boot has ten checks:

* Sizes and counts, and the IDs of all records in the order of the file. A list
  that is cut short starts from the first ID again.
* The guest reads 98 of the host's records of 128 to 8192 bytes. Two are
  damaged: one has an impossible length, one another ID than the store's list.
  Both are refused, as is a buffer that is too short.
* A record is replaced, one is cleared and a new one takes the first free slot.
* Seven records of 128 to 4096 bytes fill `small`. An eighth is refused.
* The full store still replaces a record, and a cleared slot is used again.
* Records of 2047 to 262144 bytes in `big`.
* Bad headers, lengths, IDs and operations are refused and change nothing.
* With memory decoding off in the PCI command register, all requests fail and
  nothing is stored. Afterwards the device works again.
* Three writes before an unbind are stored and three after it are terminated.
* The other two stores still work, then they are unbound too.

The `corrupt` boot shows that the comparison in the guest can fail. The host
changes one bit of a record. The guest must report exactly that byte. On x86-64
this boot uses the q35 board.

The device has no interrupt. It always finishes at once, so waiting, timeouts
and an unbind during an operation are in [`acpi-erst-busy`](../acpi-erst-busy/README.md).
