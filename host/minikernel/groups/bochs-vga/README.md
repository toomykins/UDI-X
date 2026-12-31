# bochs-vga

QEMU's standard VGA through
[`udi_bochs_display`](../../../../drivers/udi_bochs_display/PROVENANCE.md),
on x86-64, RV64 and AArch64. The older `bochs` group covers `bochs-display`,
which has no VGA core.

`make check-bochs-vga` boots five times:

| Boot | Devices |
|---|---|
| plain | `VGA`, which prefers 1152x864 by its EDID |
| `secondary` | `secondary-vga` with 64 MiB and 3840x2160. The guest makes the framebuffer big-endian before the driver starts |
| `bare` | `VGA` with 4 MiB, no ROM, no EDID and no extended registers |
| `three` | `VGA`, `secondary-vga` and `bochs-display` together, on q35 on x86-64 |
| `nommio` | `VGA` without its register BAR |

The guest announces each drawing on the console. `scene.py` draws the same
into its own picture and compares every pixel with a screendump.

The first three boots check:

* The driver reports the device, its video memory and its largest mode. The
  EDID equals the registers, and the preferred mode comes first. On x86-64 the
  plain boot starts from the text screen of the VGA BIOS.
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
* Of eleven flushes at once eight are done in order and three are turned away.
* Unbind with eight flushes outstanding: the one in progress ends, the others
  are terminated, the memory is free and the picture stays on the screen.

`three` shows three modes at the same time. Before the driver starts, the
guest lights one screen as firmware would, and leaves the size of an earlier
mode in the registers of another. The driver must leave the first alone and
not take the second for the largest mode. After one driver instance is
unbound, the others still draw. `nommio` checks that the driver refuses the
device and that the machine goes on.

The device has no interrupts, so none are checked. Register access is
synchronous in this host, and the driver would finish each flush before it
sees the next. `screen_hold()` therefore keeps the driver from running while
requests, and the unbind, pile up in front of it.

`screenmap.c` is a display client for several displays and requests at a time.
`viogpu-vga` uses it too, along with `scene.h` and `scene.py`. The checks in
`checks.h` also serve [`vga-isa`](../vga-isa/README.md).
