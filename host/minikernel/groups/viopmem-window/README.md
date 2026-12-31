# viopmem-window

`READ` and `WRITE` of
[`udi_viopmem`](../../../../drivers/udi_viopmem/PROVENANCE.md), in the build
that `window.txt` describes. x86-64 only, like [`viopmem`](../viopmem/README.md).

**This is not a configuration that works on its own.** The driver needs a
host that publishes the device's memory as a register set, and the
minikernel does not. `setup()` in `test.c` stands in for it: it enters the
range in the kernel's PCI table as BAR 0, which the device does not have.
The device, its memory and the driver's PIO are real.

`make check-viopmem-window` boots once, with six checks:

* One `READ` returns the 2 MiB that the host put into the file.
* Ten `WRITE`s of 1 to 300001 bytes at odd and even offsets, up to the last
  byte, and a flush. `drive.py` compares the whole file with its own
  calculation and finds one successful `fsync` in QEMU's trace. The guest
  reads everything back.
* `READ` of each piece alone returns the same bytes.
* Ranges outside the memory are refused and change nothing.
* Twelve `READ`s sent at once are answered with the right data.
* Unbind with four 2 MiB `READ`s sent returns all of them and frees the
  memory.
