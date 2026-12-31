# vga-isa

QEMU's `isa-vga` through
[`udi_bochs_display`](../../../../drivers/udi_bochs_display/PROVENANCE.md), on
x86-64. DISPI is at the I/O ports 0x1CE and 0x1D0, the VGA core at 0x3C0, and
the framebuffer at 0xE0000000. The guest declares them as a
[PC device](../README.md#pc-devices-at-fixed-addresses) with the number of
PNP0900.

`make check-vga-isa` boots five times:

| Boot | Machine and card |
|---|---|
| plain | `pc`, 8 MiB of video memory |
| `small` | `pc`, 4 MiB |
| `big` | `q35,smm=off`, 64 MiB |
| `isapc` | `isapc`, a PC without PCI, 8 MiB |
| `nodispi` | `pc` with `isa-cirrus-vga` instead: a VGA without DISPI |

The first four run the checks of [`bochs-vga`](../bochs-vga/README.md), which
are in its `checks.h`: full pictures in 32 and 16 bits, single pixels,
rectangles, refusals, two mapped buffers and flips, DPMS, a full queue, and
unbind with eight flushes outstanding. `scene.py` compares every pixel with a
screendump. They start from the text screen of the VGA BIOS. In addition the
guest reads the mode back from the DISPI ports. The card has no EDID, so the
driver prefers 1024x768. `big` includes the offsets and pitches that the device
would silently change.

`nodispi` checks that the driver refuses the card.

On `q35` the card's window at 0xA0000 covers the SMRAM. SeaBIOS then hangs in
its first system management interrupt, before it loads a kernel. `smm=off`
avoids that.

The device has no interrupts, so none are checked.
