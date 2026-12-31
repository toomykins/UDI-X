# udi_fwfb provenance and status

A `udi_x_display` 0.91 (draft) driver for a linear framebuffer that firmware or a boot
loader has already set up. It is the display of a machine whose graphics chip has no
driver yet. It touches no register of any chip: it writes pixels into the memory that it was
told about, and nothing else.

Original code, BSD-3-Clause. Nothing was copied from Linux, QEMU, EDK II, GRUB or
another project.

## Sources

- UEFI Specification 2.10, 12.9 (Graphics Output Protocol).
- VESA BIOS Extension 3.0, the mode information block.
- Multiboot Specification 0.6.96, 3.3 (framebuffer fields).
- The device tree binding of `simple-framebuffer`, for the names of its properties and formats.
- QEMU's `docs/specs/standard-vga.rst` for the tests.

## The attributes

DRAFT, a convention of this project. The driver binds to a child of the
[platform bus](../../udiref-2001-09-30/meta/platform/udi_x_platform.h) with
`bus_type` = `platform` and `compatible` = `simple-framebuffer`. Register set 0 is the
memory, from the first pixel on. Seven attributes describe the picture. All are
`UDI_ATTR_UBIT32`, and all are required:

| Attribute | |
|---|---|
| `fb_width` | Pixels in a line |
| `fb_height` | Lines |
| `fb_stride` | Bytes from the start of a line to the start of the next |
| `fb_bpp` | Bits from one pixel to the next, unused ones included: 16, 24 or 32 |
| `fb_red_mask`, `fb_green_mask`, `fb_blue_mask` | The bits of each colour in a pixel, read from memory as a little-endian number |

The bus adds `plat_reg0_size`, which is required, and `plat_reg0_base`, which is used if it is there.
`plat_firmware` is `boot` for a description that did not come from a device tree. The draft of the
platform bus names only `dt` and `acpi`, so this third value is open to review. An OS that has
no platform bus can offer a `udi_bridge` child with these attributes and one register set. It
needs no interrupt and no DMA.

An OS gets the values from whatever started it:

| | UEFI GOP | VBE 3.0 mode information | Multiboot 1 and 2 | Device tree `simple-framebuffer` |
|---|---|---|---|---|
| address | `FrameBufferBase` | `PhysBasePtr` | `framebuffer_addr` | `reg` |
| size | `FrameBufferSize` | `LinBytesPerScanLine` * `YResolution` | `framebuffer_pitch` * `framebuffer_height` | `reg` |
| `fb_width` | `HorizontalResolution` | `XResolution` | `framebuffer_width` | `width` |
| `fb_height` | `VerticalResolution` | `YResolution` | `framebuffer_height` | `height` |
| `fb_stride` | `PixelsPerScanLine` * 4, or with masks times the bytes of a pixel | `LinBytesPerScanLine` | `framebuffer_pitch` | `stride` |
| `fb_bpp` | 32, or with masks up to the highest bit in any of the four | `BitsPerPixel`, but 16 for 5:5:5 | `framebuffer_bpp` | from `format` |
| masks | `RedGreenBlueReserved`: FF, FF00, FF0000. `BlueGreenRed`: FF0000, FF00, FF. `BitMask`: as they are | `LinRedMaskSize` bits from `LinRedFieldPosition` up, and so on | `framebuffer_red_mask_size` bits from `framebuffer_red_field_position` up, and so on | from `format` |

- GOP: with `PixelBltOnly` there is no memory to write to, so describe nothing. Read the
  values before `ExitBootServices`, as the protocol is gone afterwards. The memory stays.
- VBE before 3.0 has `BytesPerScanLine` and `RedMaskSize` without `Lin`. The mode must have
  been set with a linear framebuffer (bit 14).
- A VBE mode and multiboot do not tell the size of the memory, only what follows from the picture.
  VBE's controller information has the size of all video memory (`TotalMemory`, in units of 64 KiB). A
  host can check the product against that or against the size of the PCI BAR.
- Multiboot 1: only `framebuffer_type` 1 is a linear picture with colours. The specification's
  table puts the six colour bytes at offset 110. Its header file and GRUB put them at 112, with two
  unused bytes before them. A size of 0 at 111 tells the two apart.
- Device tree: `format` is a string of colours and bits from the highest bit down, such
  as `x8r8g8b8`, `a8b8g8r8`, `r8g8b8` or `r5g6b5`. The colour bits are the masks, and their sum
  with `x` or `a` is `fb_bpp`. A node may name its memory with `memory-region` instead of
  `reg`; the translator here does not support that.

[`plat_fb.c`](../../udiref-2001-09-30/mapper/common/platform/plat_fb.h) writes the attributes from a
structure or from a device tree node. It is OS-neutral and checks nothing, as the driver must do that
anyway.

The columns for multiboot 1, for the device tree and for GOP's `BlueGreenRed` are exercised by the tests. The
others were written without the documents at hand and nothing here runs them: check them
against the text before you rely on them.

## Checks

The numbers come from firmware, so [`fwfb_desc.h`](fwfb_desc.h) does not trust them. The driver
refuses to bind with `UDI_STAT_CANNOT_BIND`, one line with all values and one with the reason:

- an attribute is missing or is no 32-bit number,
- size, width, height or stride is 0,
- not 16, 24 or 32 bits, a colour mask that is 0, has a gap, overlaps another or is outside
  the pixel, or a layout that is not in the list below,
- more than 32767 pixels or lines, which a mode of `udi_x_display` cannot express,
- a stride shorter than a line, or not a whole number of 16- or 32-bit pixels,
- stride * height does not fit 32 bits, or the picture is larger than the memory. The last
  line only needs its pixels, not the whole stride,
- an address that is not aligned to a 16- or 32-bit pixel, or memory beyond the last address.

The driver then maps only from the first pixel to the last one. It cannot find out whether a
description that makes sense is true. A wrong stride gives a slanted picture. A height or size that
is too large makes it write to memory behind the picture; the host has to check the
range against the machine's memory map.

## Layouts

| In memory, lowest address first | Masks (red, green, blue) | Client's format |
|---|---|---|
| B G R x | FF0000, FF00, FF | XRGB8888, may be mapped |
| R G B x | FF, FF00, FF0000 | XRGB8888, converted |
| B G R | FF0000, FF00, FF with 24 bits | XRGB8888, converted |
| R G B | FF, FF00, FF0000 with 24 bits | XRGB8888, converted |
| 5:6:5 | F800, 7E0, 1F | RGB565, may be mapped |

The metalanguage knows only XRGB8888 and RGB565. For the layouts that are converted there is no
framebuffer register set, and a flush must bring its pixels.

## How it behaves

- One connector, always lit, of an unknown type and without an EDID. One mode.
- A modeset with that mode, format and pitch succeeds and leaves the picture alone. Another size, format
  or pitch, mode off, a flip, DPMS, backlight and vblank get `UDI_STAT_NOT_SUPPORTED`. An offset other
  than 0 gets `UDI_STAT_INVALID_STATE`. A rectangle outside the picture, a wrong connector
  or an unknown DPMS value gets `UDI_STAT_NOT_UNDERSTOOD`.
- Eight requests at a time, in order. More get `UDI_STAT_BUSY`.
- Suspend ends the request in progress and holds the others. After resume the client gets
  `UDI_X_DISPLAY_EVF_STATE_LOST`, as the memory may have lost its contents.
- Nothing clears the picture, at bind or at unbind. What firmware or a splash screen has
  drawn stays until a client draws.

## Handover to a driver for the graphics chip

This driver and the chip's own driver bind to different nodes, the platform bus's and the PCI
bus's, so nothing in UDI keeps them apart. The host has to, in this order:

1. Find that they are the same device: the framebuffer's address lies in a memory BAR of
   the PCI function, or the chip's driver is known to take over the firmware's display.
2. Unbind `udi_fwfb`. Its client may have requests outstanding. The one in progress ends after at most
   992 pixels, and the rest come back with `UDI_STAT_TERMINATED`.
3. Wait until the unbind is acknowledged. The memory is unmapped before that. From
   then on the driver does not touch it again.
4. Remove the framebuffer's node, so that nothing binds to it again. The description is no
   longer true once the chip is programmed.
5. Bind the chip's driver.

The picture stays on the screen in between. A client that has mapped the memory must have
unmapped it before step 5 too; that is a matter between the client and the host.

If step 5 fails and the chip still shows the old mode, the host may describe the framebuffer again. It must not
otherwise. The same goes for a machine that wakes up from a sleep in which the chip lost its power:
unless firmware sets the mode again and says so, the description is void. A driver cannot
detect that.

No metalanguage is needed for this: unbind, enumeration and bind are all there is to it.

## Tested

[`make check-fwfb`](../../host/minikernel/groups/fwfb/README.md) with QEMU 8.2.2, all with pixel by pixel
screendumps:

- Framebuffers that real firmware made, described by GRUB or our own UEFI program: OVMF on
  x86-64 with 1024x768 and 800x600 (BGRx), in video memory and in reserved RAM, SeaBIOS on x86-64 with 1280x1024 in 24 bits and 1024x768
  in 5:6:5, and AAVMF on AArch64 with 800x600 (BGRx).
- Framebuffers that the test kernel made, on x86-64, RV64 and AArch64: strides longer than the line, a picture in the
  middle of the memory, RGBx, both 24-bit orders and 5:6:5.
- 49 damaged descriptions, a guard area around the picture, suspend and resume, unbind and
  bind, and the handover to `udi_bochs_display` with eight flushes outstanding.

## Not tested, and limits

- **Real hardware.** The [USB image](../../host/minikernel/groups/fwfb/README.md#on-a-real-pc)
  has only run in QEMU.
- Real firmware with a stride longer than the line. No mode of OVMF or SeaBIOS in QEMU has one, so the test
  kernel makes them. Real firmware on RV64 is not covered either.
- RGBx and RGB from real firmware. QEMU has none. For 24 bits with red first QEMU has no display at all, so
  that test compares the memory only.
- Big-endian machines. A flush brings the bytes in the order of the memory, and the driver opens the
  memory in the processor's own byte order, so that none are swapped.
- Memory above 4 GiB: the driver does not care, but no test has it.
- Speed. PIO to a framebuffer that is mapped uncached is slow. The driver
  allows merged writes (`UDI_PIO_MERGING_OK`), but whether the environment uses that is its business.
- 10 bits for each colour and 5:5:5 are refused.
