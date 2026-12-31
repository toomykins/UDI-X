# ati-vga

QEMU's `ati-vga` and the `i2c-ddc` monitor behind it through
[`udi_ati`](../../../../drivers/udi_ati/PROVENANCE.md), on x86-64, RV64 and
AArch64.

`client.c` is a `udi_x_display` client for two displays that hands the raw
requests to `test.c`. `drive.py` keeps its own copy of the video memory,
computes every pixel of the expected screen from it, and compares that with a
screendump. It also compares all of the device's memory and the CRTC registers,
both read through QMP.

Four boots run all checks: the plain one (Rage 128 Pro, 16 MiB), `rv100` (32
MiB), `leftover` and `bare` (8 MiB, no VGA BIOS).

* What bind reports. The EDID is compared byte for byte with the one that
  `bochs-display` has in plain memory, and the mode list with what `drive.py`
  derives from it. The last two bytes are left out: they count and sum an
  extension block that only `bochs-display` has.
* What the client draws before the first modeset is there.
* All modes in 16 and 32 bits, each with its CRTC registers.
* Flushes: single pixels, four rectangles in one request, whole screens. One
  pixel with one wrong bit is drawn, and the host must find exactly that one.
* Flips to every start address bit and to the last possible address. Each takes
  a new frame and an interrupt. One asynchronous flip takes neither.
* Vertical blank events: no gap in 31, and the host's clock says that they are
  not faster than 60 a second. Events are dropped while the client keeps the
  control blocks, and none come after "off".
* Bad formats, timings, pitches, offsets, rectangles, buffers, connectors and
  control operations are refused and change nothing.
* The three DPMS levels and "mode off" are black. Pixels drawn and a flip made
  in the dark show up afterwards.
* With INTx off in the PCI command register, a flip waits for the driver's
  timer. Of eleven flushes behind it seven run in order and four get
  `UDI_STAT_BUSY`.
* Unbind while a flip waits, with five flushes behind it, and while the client
  has the event control blocks: the flip completes, the flushes get
  `UDI_STAT_TERMINATED`, unbind waits for the control blocks, the memory is
  returned and the picture stays.

The boots differ in what the driver finds:

* The plain one and `rv100` start from the VGA BIOS's text screen on x86-64,
  which the driver has to leave alone.
* In `leftover` the guest first turns on byte swapping, a cursor in the picture,
  a wrong start address and the interrupt, and stops in the middle of an EDID
  read, with the monitor holding the data line low.
* `bare` on AArch64 has an EEPROM with an EDID of our own as the monitor, with
  two modes that no other list has. The other two QEMUs have no such device.

The short boots:

* `badedid`: an `i2c-echo` answers instead of the monitor, with garbage. The
  driver falls back to its own modes and shows them all.
* `noirq`: 128 MiB and no interrupt line. Flips work and events are refused.
* `pair`: a Rage 128 Pro and an RV100 share an interrupt line, both with events
  and flips. After one is unbound, the other goes on.
* `nobar` has no address for the registers, `nofb` none for the video memory, and
  `tiny` 2 MiB. The driver refuses all three.
