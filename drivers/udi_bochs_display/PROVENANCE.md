# drivers/udi_bochs_display: provenance

Our own code: BSD 2-clause, "Copyright (c) 2026 the UDI-X port
authors."  No code was ported.

Written from public interface descriptions:

- Bochs VBE / DISPI register interface: index registers ID (0xB0C0..0xB0C5),
  XRES, YRES, BPP, ENABLE (ENABLED 0x01, GETCAPS 0x02, LFB_ENABLED 0x40,
  NOCLEARMEM 0x80), BANK, VIRT_WIDTH, VIRT_HEIGHT, X_OFFSET, Y_OFFSET,
  VIDEO_MEMORY_64K.  These are as documented for Bochs and QEMU.
- QEMU `docs/specs/standard-vga.rst`, which gives the PCI 1234:1111 BAR
  layout: BAR0 VRAM, and BAR2 MMIO with the EDID blob at 0x000, the VGA
  ports at 0x400, DISPI at 0x500 + 2 * index, and the QEMU extended
  registers at 0x600 (size, framebuffer endianness at 0x604).
- The driver was first written without reading QEMU or Linux source.  The
  one behaviour taken on trust, that enabling DISPI resets the virtual
  width and the offsets, was confirmed on QEMU 8.2: the driver writes them
  again after ENABLE.
- The support for the VGA core of `VGA` and `secondary-vga` came later.
  QEMU's `hw/display/vga.c`, `vga-pci.c` and `bochs-display.c` (GPL) were
  read for these facts, and no code was taken: which registers the BAR2
  window reaches, that offsets and the virtual width are clamped, that a
  scanout needs room for whole lines, and what blanking does.

The register-script interpreter pattern (one generic PIO trans list
running a script from movable memory) is our own, first written for
drivers/udi_atl1e.

## VGA core

`VGA`, `secondary-vga` and `bochs-display` are all 1234:1111, and the last
two are both class 03 80.  The driver looks for the VGA sequencer's index
register in BAR2.  If it is there, the driver

- sets the palette address source bit of the attribute controller at each
  modeset.  It is clear after a reset, and the screen stays black without
  it, in DISPI modes as well.
- goes dark (mode off, DPMS off) by scanning out in 8 bits with a black
  palette.  With DISPI off the core would show the video memory in a VGA
  mode.  Its own blanking makes QEMU 8.2.2 write zeros into the video
  memory, which later versions have fixed.

The device adjusts a mode or an offset that it does not like instead of
refusing it: lines after 12000 and lines longer than 16000 pixels.  The
driver reads the registers back, restores the previous scanout and
answers `UDI_STAT_NOT_SUPPORTED`.

## Tested

QEMU 8.2.2 on x86-64, RV64 and AArch64 guests of the minikernel:

- The `bochs` group of `make check-display`: `-device bochs-display`.
- [`make check-bochs-vga`](../../host/minikernel/groups/bochs-vga/README.md):
  `-device VGA` and `-device secondary-vga`, also with 4 and 64 MiB of
  video memory, a 3840x2160 mode, without EDID and extended registers,
  with a big-endian framebuffer at start, and three displays at once.

## Limits

- Only the first 128 bytes of the EDID are read.  QEMU puts large
  preferred modes, such as 3840x2160 at 75 Hz, into an extension block.
  The driver then offers what the first block and the DMT list have.
- bochs-display has no way to turn dark that QEMU shows: with DISPI off a
  screendump still has the last picture.  Its maximum size is not
  reported by the device, which has no GETCAPS, and is taken as 2560x1600.
- `VGA` with `mmio=off` has no BAR2 and is refused.  The driver does not
  use the legacy ports.
- No interrupts, no vblank and no events, as the device has none.
- Suspend and resume are acknowledged but do nothing.
- Register access completes at once in the minikernel.  Requests that wait
  in the queue, `UDI_STAT_BUSY` and the termination of waiting requests at
  unbind have therefore not been seen there.
- `isa-vga` and real hardware are untested.
