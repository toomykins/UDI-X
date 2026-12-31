# fwcfg-move

The generation ID of `vmgenid` exists to tell a guest that it goes on as a
copy or from an older state. This group does that to it. It has the devices,
the driver and most of the code of [`fwcfg`](../fwcfg/README.md), on x86-64 with
the q35 board and on AArch64.

The guest registers a note, which the host finds in a dump, and on x86-64 reads the
ID. Then [`drive.py`](../fwcfg/drive.py) saves the machine with QEMU's `migrate`, ends
that QEMU and loads the state into a second one, started with another ID. The
driver is not told. There:

* the host still finds the note in a dump;
* the driver reads a file of 100,000 bytes correctly;
* on x86-64 it returns the new ID, the one that QEMU gives over QMP.

QEMU has `vmgenid` for x86 only. RV64 is left out: QEMU 8.2 does not start the
timer of its interrupt controller again after a migration, so a guest that waits
for its next tick never wakes up. This was seen with `mtime` far past
`mtimecmp` and no pending interrupt.
