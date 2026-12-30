# udi_cirrus

A display driver for the Cirrus Logic GD5446 as QEMU emulates it:
`-device cirrus-vga` or `-vga cirrus`, PCI ID 1013:00B8 with subsystem ID
1AF4:1100. It gives one `udi_x_display` connector with a linear framebuffer.

## Sources

The code is original. The register interpreter (one PIO trans list that runs
a script from movable memory) follows this project's `udi_bochs_display` and
`udi_atl1e`. Hardware facts come from:

* the Cirrus Logic chapter of Finn Thøgersen's VGADOC (`CIRRUS.TXT`) for the
  extended registers, the hidden DAC register and the BitBLT engine;
* the FreeVGA project's register descriptions for the standard VGA;
* QEMU 9.2 `hw/display/cirrus_vga.c` and `hw/display/vga.c` for the layout of
  the two BARs and for what QEMU does with the registers;
* Linux 6.17 `drivers/gpu/drm/tiny/cirrus-qemu.c` for the limits of QEMU's
  device.

QEMU and Linux are GPL. They were read for facts and nothing was copied.
The mode timings are those of `udi_x_display_edid.h`.

## Behaviour

* RGB565 up to 1440x900, XRGB8888 up to 800x600. A line has at most 4088
  bytes. 1280x1024 is not offered: its 1066 lines in total do not fit the
  vertical counter. 800x600 is preferred because it exists in both formats.
* The client can map the framebuffer (BAR0), send pixels with a flush, and
  flip to any address that is a multiple of 4. The pitch is a multiple of 8.
* Bind stops a BitBLT in progress and resets the extended write modes, so that
  the memory can be used before the first modeset. It leaves the screen alone.
* Each modeset reads back some of the registers and fails with
  `UDI_STAT_HW_PROBLEM` if one differs.
* "Off" and DPMS show the memory in 8 bits with a black palette. QEMU 8.2
  overwrites video memory with zeros when the attribute controller blanks the
  screen.
* Requests run one at a time, eight at most. A ninth gets `UDI_STAT_BUSY`.
* Bind refuses a chip with another part ID than the GD5446's, or without the
  register BAR.

## Open questions

* `udi_x_display` 0.91 has no fill or copy operation and only the formats
  XRGB8888 and RGB565. So the BitBLT engine is only reset, and 8-bit palette
  modes and 24-bit modes are not offered.

## Tests

`make check-group GROUP=cirrus`, and the same with `check-group-rv64` and
`check-group-arm64`, on QEMU 8.2.2. See the
[test](../../host/minikernel/groups/cirrus/README.md).

## Limits

* QEMU only. The driver does not program the pixel clock, which QEMU ignores,
  so a real board would show most modes at a wrong rate. The subsystem ID in
  `udiprops.txt` keeps it away from real boards.
* No EDID, no interrupt, no vertical blank event, no hardware cursor.
* A flip writes the start address in four steps. A screen refresh between them
  can show a wrong picture for one frame.
* Suspend and resume are acknowledged without saving anything.
* QEMU 8.2.2 sets up only the first `cirrus-vga` in a machine as a GD5446.
  The driver refuses the second one.
* Not tested: `isa-cirrus-vga`, which has no PCI ID to match; `UDI_STAT_BUSY`
  and requests that end with `UDI_STAT_TERMINATED`, because register access
  completes at once in the minikernel; a register that does not read back.
