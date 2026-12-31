# udi_ati

A display driver for the ATI Rage 128 Pro (1002:5046) and the Radeon VE
(RV100, 1002:5159) as QEMU emulates them: `-device ati-vga` and
`-device ati-vga,model=rv100`, both with subsystem ID 1AF4:1100. It gives one
`udi_x_display` connector with a linear framebuffer, the monitor's EDID and the
vertical blank interrupt.

## Sources

The code is original. The register interpreter (one PIO trans list that runs a
script from movable memory) and the request queue follow this project's
`udi_cirrus`. Hardware facts come from:

* QEMU 9.2 `hw/display/ati.c`, `ati_regs.h`, `vga.c`, `hw/i2c/bitbang_i2c.c`
  and `hw/display/i2c-ddc.c`: the registers, the GPIO lines of the two models,
  and what QEMU does with them. What the driver relies on was then tried on
  QEMU 8.2.2;
* the I2C bus specification and VESA E-DDC for reading the EDID;
* VESA DPMS for the sync signals of the three levels.

QEMU is GPL. It was read for facts and nothing was copied. The mode timings and
the EDID parser are those of `udi_x_display_edid.h`.

## Behaviour

* XRGB8888 and RGB565 up to 2048x2048. The modes are the EDID's, then the
  standard ones that fit in the video memory. Without a valid EDID, 1024x768 is
  preferred.
* The EDID is read over bit-banged I2C at bind and for each connector request:
  GPIO_MONID on the Rage 128, GPIO_DVI_DDC on the RV100. Three tries. A new EDID
  raises the connector's epoch. A monitor that does not answer has the status
  "unknown".
* A flip completes at the next vertical blank. The interrupt is enabled only
  while a flip waits or the client wants events. If it does not come within
  250 ms, the flip completes anyway. An asynchronous flip does not wait.
* If the interrupt cannot be attached, the driver works without it: flips
  complete at once and `UDI_X_DISPLAY_CAP_VBLANK` is not offered.
* The start address is a multiple of 8 and at most 12000 lines into the video
  memory. The pitch is a multiple of 64. At most 64 MiB of memory are used.
* Bind clears interrupts and aperture byte swapping that somebody left on. The
  screen stays as it is until the first modeset. Each modeset reads back some
  of the registers and fails with `UDI_STAT_HW_PROBLEM` if one differs.
* "Off" and DPMS show the memory in 8 bits with a black palette. QEMU 8.2.2
  overwrites video memory if the chip's own blanking bit is used.
* Requests run one at a time, eight at most. A ninth gets `UDI_STAT_BUSY`.
* Bind refuses a chip if one of its two BARs has no address or if it has less than
  4 MiB.

QEMU takes a new start address only when CRTC_EXT_CNTL is written, so a flip
also rewrites that register with its old value.

## Open questions

* `udi_x_display` 0.91 has no fill or copy operation, so the 2D engine is not
  used, and no cursor plane is offered.
* It has no way to say that a monitor went away between two connector requests.
  The chip's hot-plug signals are not in QEMU.

## Tests

`make check-group GROUP=ati-vga`, and the same with `check-group-rv64` and
`check-group-arm64`, on QEMU 8.2.2. See the
[test](../../host/minikernel/groups/ati-vga/README.md).

## Limits

* QEMU only. The driver does not program the PLL, the memory controller or the
  TMDS transmitter, so it would not light a real board. The subsystem ID in
  `udiprops.txt` keeps it away from them.
* Event and flip times are 0 and marked as estimated. The frame number counts
  the interrupts that the driver saw, not the chip's frames.
* Only the first 128 bytes of the EDID. No hardware cursor.
* While the client wants events, a blank just before a flip can be delivered to the
  driver just after it. The flip is then answered up to one frame early. The
  minikernel, with its single thread, cannot show this.
* Suspend and resume are acknowledged without saving anything.
* Not tested: a monitor that holds the clock or keeps the data line low, a
  register that does not read back, an EDID that changes while bound, a monitor
  that does not answer at all.
* Written to the specification, but no test here shows that it is needed: the
  nine clocks and the stop that free the I2C bus (QEMU's bus recovers at the
  next start), and `UDI_INTR_UNCLAIMED` (the minikernel calls every handler of
  a shared line whatever they return).
