# pcmisc

Three PC devices of one port each through
[`udi_pcmisc`](../../../../drivers/udi_pcmisc/PROVENANCE.md). x86-64 only.
`make check-pcmisc` boots three times.

The plain boot has a debug console at 0xE9 and system control port A. In place
of the exit device it has a second debug console that reads as 0, which keeps
the codes and lets the machine go on.

* Five writes of 1 to 5000 bytes are outstanding at once. `drive.py` finds their
  bytes in order in QEMU's file.
* Three requests to end the machine write their codes. Each is answered with
  `UDI_STAT_NOT_RESPONDING` after a second.
* 15 bad requests are refused and write nothing.
* `drive.py` stops the machine, closes the A20 gate at port 0x92 and opens the
  line through the keyboard controller. The driver reports a closed gate, opens it, and
  leaves two other bits alone.
* The driver resets the machine through port 0x92. QEMU reports a reset by the guest, and
  the kernel starts again. QEMU's trace shows the writes.
* In this second start, unbind ends a write of 65535 bytes in the middle, an end that
  is being waited for, and two waiting requests. The host has the start of the
  write and only one of the two codes.

The other boots:

* `exit`, on `q35`: a console at 0x403 and `isa-debug-exit` at 0x501. The
  driver ends QEMU with code 42, so the exit status is 85. The kernel's own way
  out, port 0xF4, gives 1 or 3. The guest is gone before it can print a result,
  so this boot has no such line.
* `absent`: a console with another `readback` value, and two ports where nothing is.
  The driver refuses all three and writes nothing.

These changes to the driver made it fail: a wrong exit code, a changed byte in
the third block of a write, lost bits at port 0x92, and an unbind that waits for the
whole second.
