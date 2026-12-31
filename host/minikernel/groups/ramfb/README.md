# ramfb

QEMU's `ramfb` through [`udi_ramfb`](../../../../drivers/udi_ramfb/PROVENANCE.md),
a client of `udi_fwcfg`, on x86-64 (q35), RV64 and AArch64.

The guest announces each drawing on the console. `scene.py` of
[`bochs-vga`](../bochs-vga/README.md) draws the same into its own picture and
compares every pixel with a screendump. The plain boot checks:

* The driver reports its memory, its limits and nine modes. A flush, flip or
  DPMS without a mode is refused, and the screen stays as it was: with the
  firmware's text on x86-64, and with QEMU's own line of text elsewhere.
* Full pictures, single pixels and four rectangles in one request. Three times
  one pixel gets a wrong bit, and the host must find that pixel and no other.
* The smallest and the largest sides that the device takes (16x16, 16000x16 and
  16x12000), an odd size (641x479) and 1920x1080.
* Bad modes, formats, pitches, offsets, rectangles, buffers, connectors and
  control requests get the right status. The picture stays.
* A new mode is black before anything is drawn.
* Two pictures with padded lines, one at the start and one at the very end of
  the memory. Flips show one or the other. Flips out of bounds are refused.
* DPMS off is black, and on shows the picture with what was drawn meanwhile.
* While the driver is suspended the screen is black and a flush waits.
  After the resume it is done and the picture is back.
* The guest's kernel writes a picture of its own to `etc/ramfb` during a suspend, as
  firmware may. The resume brings back the driver's: the picture, or black after
  DPMS off and after mode off.
* Mode off is black.
* The driver is unloaded and bound again twice, with the same heap in use. The
  screen has the firmware's picture again each time, pixel for pixel. RV64 and
  AArch64 have none. There only the size is checked, 16x16, as the driver has
  freed that memory and others write to it.
* The driver finds a picture that the device refuses, 20000 pixels wide. After
  its unbind the screen is 16x16 and not the driver's last picture.
* Of a flip and ten flushes at once eight are done in order and three are
  turned away.
* `udi_fwcfg` is unbound with a flip in progress and seven flushes behind it.
  The flip ends, the flushes are terminated, and the memory is free.

| Variant | |
|---|---|
| `absent` | A machine without `ramfb`. The driver refuses to bind |
| `size` | A file with the device's name and 27 bytes. The driver refuses to bind |
| `readonly` | A file with the right name and size that QEMU lets nobody write to. A mode fails twice with `UDI_STAT_HW_PROBLEM`, the display stays dark, and unbind works |

[`ramfb-fault`](../ramfb-fault/README.md) has the failures that QEMU's device
never shows. The device has no interrupts, so none are checked. `drive.py` reads the
screendumps itself, as QEMU 8.2.2 pads the lines of a PPM file whose width is
not a multiple of four.
