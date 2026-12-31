# drivers/udi_vga: provenance

Our own code: BSD 3-clause, "Copyright (c) 2026 the UDI-X port authors." No
code was ported. The register script interpreter and the request queue follow
our own `drivers/udi_bochs_display`.

## What it drives

A plain VGA whose I/O registers and memory window are both memory-mapped, as
QEMU's `vga-mmio` on the Acer PICA-61. That device has no DISPI registers, so
`udi_bochs_display` cannot drive it. What is left is the original VGA: 320x200
in 256 colours is its only mode with more than 16 colours that fits the 64 KiB
window.

The display metalanguage has XRGB8888 and RGB565, and no format with a palette.
The driver therefore loads a palette of 8 reds, 8 greens and 4 blues, takes
either format in flushes, and rounds each pixel to the nearest colour. The
framebuffer cannot be mapped, and there is no second buffer to flip to.

## Hardware references

- IBM, "Personal System/2 Hardware Interface Technical Reference, Video
  Subsystem": the registers and their order of access, and the values of mode
  13h, which the BIOS of every VGA uses.
- QEMU's `hw/display/vga-mmio.c`, `vga.c` and `hw/mips/jazz.c` (GPL and MIT)
  were read for facts, and no code was taken: port N of the VGA is at N
  shifted by `it_shift` in the first region, the second region is the window of
  128 KiB, the third all of the video memory, and none of them reaches DISPI.
  QEMU darkens the screen for the attribute controller's address bit, and
  ignores the sequencer's "screen off".

## Open questions

- No device tree or other binding describes such a device. The compatible string
  `vga-mmio` and the order of the register sets are this project's, with
  `plat_reg_shift` for the distance of the ports. Review them before use
  elsewhere.
- Mode lists of `udi_x_display` 0.91 have no double-scanned modes, but that is
  what mode 13h is. The driver lists 320x200 without a timing.

## Tested

QEMU 8.2.2, [`tests/qtest/vga-mmio`](../../tests/qtest/vga-mmio/README.md):
`qemu-system-mips64` and `qemu-system-mips64el`, `-machine pica61`, without a
guest CPU.

## Limits

- Never run on a real VGA, in a guest kernel, or on a big-endian processor.
- A `plat_reg_shift` other than 0 is tested only for not finding a VGA:
  the one board with this device has 0.
- The connector's status is "unknown", as a VGA cannot ask the monitor without
  a load test, which the driver does not do.
- No other mode, no interrupt, no vertical blank and no events. QEMU's VGA has
  no interrupt.
- Suspend and resume are acknowledged but do nothing.
