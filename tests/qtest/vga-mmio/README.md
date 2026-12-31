# vga-mmio

[`udi_vga`](../../../drivers/udi_vga/PROVENANCE.md) on QEMU's Acer PICA-61, whose
`vga-mmio` is a VGA without DISPI, big-endian (`mips64`) and little-endian
(`mips64el`).

    make check-qtest GROUP=vga-mmio

The test computes the nearest colour of each pixel on its own. It compares that
with all of the 640x400 dots of a screendump and with the video memory, which
this board also shows as a whole, outside the driver's window.

* The description, the one mode, and refusals before a mode is set.
* In 16 and 32 bits: a new mode is black, then a whole screen and four
  rectangles in one request, among them single pixels at the edges.
* Ramps through all levels of red, green and blue.
* Bad modes, flushes, connectors, control requests and flips are refused, and
  the picture stays.
* DPMS off and "mode off" are black. What is drawn meanwhile shows up later.
* Of twelve flushes at once eight are done in order and four are turned away. In
  an unbind with eight, the first one ends and seven are terminated. The picture
  stays. `qt_display_pause()` holds the driver up while they are sent, as it
  never waits for this device.
* The driver binds again and leaves the picture alone, until the client turns the
  screen off, also with the registers where a monochrome screen has them. A mode
  that does not arrive in the registers is an error, and the next one works.
  Registers that read as all ones or as zero are no VGA.
* `spread`: with `plat_reg_shift` 2, which this board does not have, there is no
  VGA to be found.

`make check-qtest-faults GROUP=vga-mmio` flips a bit of a flushed pixel, changes
one colour of the palette, and lights the screen that should be dark. Each run
must fail.

QEMU does not look at the timing. The test computes it from the registers and
compares it with that of the PC's 400 line modes. No monitor has seen it.

The device has no interrupt. Not covered: `plat_reg_shift` with a VGA behind it.
