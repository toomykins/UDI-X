# cirrus

QEMU's `cirrus-vga` through
[`udi_cirrus`](../../../../drivers/udi_cirrus/PROVENANCE.md), on x86-64, RV64
and AArch64.

`client.c` is a `udi_x_display` client that hands the raw requests to
`test.c`. `drive.py` keeps its own copy of the 4 MiB of video memory, computes
every pixel of the expected screen from it, and compares that with a
screendump. At the end of most checks it also compares all of the device's
memory, read through QMP, so a write to a wrong place is found.

Four boots run all checks, with `vgamem_mb` 4 (twice), 8 and 16:

* What bind reports: memory, limits, six modes. Flush, flip and DPMS are
  refused while no mode is set.
* What the client draws before the first modeset is there.
* All six modes in 16 bits, 640x480 and 800x600 in 32 bits. The larger modes
  are refused in 32 bits.
* Flushes: single pixels, four rectangles in one request, whole screens. One
  pixel with one wrong bit is drawn, and the host must find exactly that one.
* Flips to every start address bit and to the last possible address. Three
  pitches, among them the longest.
* Bad formats, timings, pitches, offsets, rectangles, buffers, connectors and
  control operations are refused and change nothing.
* DPMS off and "mode off" are black. Pixels drawn while the screen sleeps show
  up afterwards.
* Eight flushes to the same place at once end in order.
* While the card does not decode memory addresses, a modeset fails and the
  connector counts as dark. The next modeset works again.
* Unbind right after six flushes answers each of them once, frees the memory
  and leaves the picture.

The boots differ in what the driver finds:

* The plain one starts from the VGA BIOS's text screen on x86-64, which the
  driver has to leave alone until the first modeset.
* In `deferred` the driver's register scripts wait for a timer, because this
  host otherwise runs them at once. `late.c` does that: the driver's calls of
  `udi_pio_trans` go through it in every boot, and only wait in this one. Of
  twelve flushes sent while the first script is held up, eight are done and
  four get `UDI_STAT_BUSY`. An unbind lets the first of six flushes end and
  the other five get `UDI_STAT_TERMINATED`.
* In `leftover` the guest first leaves the chip in a bad state: a BitBLT that
  waits for data and swallows writes to the video memory, BitBLT registers
  inside the memory, extended write modes, a hardware cursor, a split screen
  and locked timing registers.
* `bare` has no VGA BIOS and no BitBLT engine.

Two more boots only check a refusal: `nobar` has no register BAR, and in
`second` a second adapter has the wrong part ID. When a bind fails, the
environment unloads the driver from all devices, so the first adapter of
`second` ends up without a driver as well.
