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
- QEMU source was not read.  Neither was Linux `drivers/gpu/drm/tiny/bochs.c`.
  The one behaviour taken on trust is that enabling DISPI resets the
  virtual width and the offsets, so the driver writes them again after
  ENABLE.  The independent model assumed the same, and real QEMU 8.2
  confirms it: the `bochs-qemu` profile passes.

The register-script interpreter pattern (one generic PIO trans list
running a script from movable memory) is our own, first written for
drivers/udi_atl1e.
