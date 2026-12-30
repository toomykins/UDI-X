# bochs-vga

QEMU's standard VGA through
[`udi_bochs_display`](../../../../drivers/udi_bochs_display/PROVENANCE.md),
on x86-64, RV64 and AArch64. The older `bochs` group covers `bochs-display`,
which has no VGA core.

`make check-bochs-vga` boots five times:

| Boot | Devices |
|---|---|
| plain | `VGA`, which prefers 1152x864 by its EDID |
| `secondary` | `secondary-vga` with 64 MiB, 3840x2160, and set to big-endian at start |
| `bare` | `VGA` with 4 MiB, no ROM, no EDID and no extended registers |
| `three` | `VGA`, `secondary-vga` and `bochs-display` together, on q35 on x86-64 |
| `nommio` | `VGA` without its register BAR |

The guest announces each drawing on the console. `scene.py` draws the same
into its own picture and compares every pixel with a screendump.

The first three boots check:

* The driver reports the device and its video memory. The EDID equals the
  registers, and the preferred mode comes first. On x86-64 the plain boot
  starts from the text screen of the VGA BIOS.
* Flush, flip and DPMS are refused without a mode.
* Full pictures in 32 and 16 bits, single pixels, and four rectangles in one
  request. In each mode one pixel gets a wrong bit, and the host must find
  that pixel and no other.
* `secondary` only: rows of 3840 pixels, longer than the driver copies at once.
* Bad modes, pitches, offsets, rectangles, buffers, connectors and control
  requests get the right status. The picture stays.
* Two buffers drawn through the mapped framebuffer, with padded lines. A flip
  shows the second one, which starts within a line.
* Flips out of bounds are refused, and the picture stays. With 64 MiB this
  includes offsets and pitches that the device would silently change.
* DPMS off is black, and on shows the old picture. Mode off is black.
* Eight flushes of one rectangle at once end in order.
* Unbind right after a burst of flushes answers each of them, frees the
  memory and leaves the picture on the screen.

`three` shows three modes at the same time. After one driver instance is
unbound, the others still draw. `nommio` checks that the driver refuses the
device and that the machine goes on.

Not checked: the device has no interrupts. Register access is synchronous in
this host, so the driver never has a flush outstanding when it is unbound, and
its queue never fills. The [`viogpu-vga`](../viogpu-vga/README.md) group does
both with the other driver.

`screenmap.c` is a display client for several displays and requests at a time.
`viogpu-vga` uses it too, along with `scene.h` and `scene.py`.
