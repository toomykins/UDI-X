# udi_sunfb provenance and status

A `udi_x_display` 0.91 (draft) driver for three frame buffers of Sun's SPARCstations, on
the platform bus: the TCX with 8 bits, its 24-bit version S24, and the cgthree. Original
code, BSD-3-Clause. The parts that serve the interface, such as the request queue and the
events, follow `udi_pl11x` of this project. Nothing was copied from Linux, NetBSD or QEMU.

## Sources

Sun published no manual for these cards that we know of. Hardware facts come from:

- NetBSD's `sys/dev/sbus/tcxreg.h` and `tcx.c` (1.69), `sys/dev/sun/btreg.h` and
  `cgthreereg.h`: register sets, bits of the THC and of the cgthree's control and status
  registers, control bits of an S24 pixel, the 64-bit stipple store, what differs between
  the TCX and the S24, and the position that puts the S24's cursor out of sight.
- Linux 6.17.7, `drivers/video/fbdev/tcx.c` and `cg3.c`: the PROM's properties, the byte
  order in the palette registers, and blanking.
- QEMU 9.2.50, `hw/display/tcx.c`, `hw/display/cg3.c` and `hw/sparc/sun4m.c`: addresses, the
  interrupt line, and what the models leave out.

## What it matches

`compatible` is the name of the PROM's node, as these have no property of that name.

| | `SUNW,tcx` | `cgthree` |
|---|---|---|
| Register sets | The node's `reg` property, in its order, at least the first ten | 0: the SBus slot, 16 MiB |
| Interrupt 0 | Not used | Vertical blank. Without it there are no such events |
| `width`, `height` | Required | Required |
| `linebytes` | Bytes in a line of the 8-bit memory. The width if absent. A multiple of 32 | The same |
| `tcx-8-bit` | Present and true: a TCX, otherwise an S24 | |

`cgRDI`, a variant that Linux knows, is not matched.

## How it works

- `udi_x_display` 0.91 has no format that is in these cards' memory, so a client cannot
  map it. Pixels come with flushes as XRGB8888 or RGB565, and the driver converts them.
- With 8 bits it loads a palette of its own at a modeset: six levels each of red, green and
  blue, and 40 greys. It takes the nearest colour and does not dither. An S24 shows direct
  colour and needs no palette.
- One mode, that of the PROM, whose timing stays. Its blanking intervals and refresh are not
  known. The mode list has made-up ones and a clock of 0. There is memory for one
  picture, so no flips.
- A modeset clears the picture. On a TCX or S24 the stippler does that, which also sets
  the S24's control bits.
- The control register is read back after each change. If the video or interrupt bit is not
  as written, the request fails with `UDI_STAT_HW_PROBLEM`.
- Until the first modeset the picture of the PROM stays, without its interrupts. The last
  picture stays when the driver is unbound.
- SUSPEND writes a mark behind the picture. If RESUME does not find it, the memory was
  without power: the picture is black, and the client gets an event with
  `UDI_X_DISPLAY_EVF_STATE_LOST`. The palette, the cgthree's timing registers and the control
  register are written again in any case.

## Tested

QEMU 8.2.2, `make check-qtest GROUP=sun-fb`: `SS-5` with `-vga tcx` and 8 and 24 bits, and with
`-vga cg3` at 1024x768 and 1152x900, and `SS-20` with a TCX. The
[README](../../tests/qtest/sun-fb/README.md) lists the checks. The driver compiles without
warnings for the targets of `tests/freestanding.sh`.

## Not tested, and limits

- No real hardware, and no run on a SPARC or another big-endian CPU.
- QEMU shows the picture also when the video is off, and has no video timing. Those are register
  values in the test.
- QEMU has the S24's pixels and control bits in separate memories. On the card they
  are one, which is why the driver sets the control bits first and then writes pixels
  through the register set that leaves them alone.
- QEMU's cgthree has a vertical blank when QEMU updates the screen, not 66 or 76 times a second.
- The TCX and the S24 can interrupt at a vertical blank too. QEMU's never do, so the driver
  does not offer it.
- The stippler gets 64-bit stores. An environment that has to split them has not been tried on a
  card. QEMU takes both halves separately.
- The masks and the command register of the RAMDAC stay as the PROM set them.
- After a loss of power, the timing registers of a TCX and the RAMDAC's control registers would
  need the PROM. The driver restores only what is listed above.
- A register access that fails outright, as opposed to one that returns a wrong value. The
  host cannot make one.
- A client that leaves during a flush: the driver then ends the flush early. The qtest host
  finishes a flush first, so this was not seen.

## `tcx_afx`

QEMU's `SS-5` also has a device `tcx_afx`, "TCX AFX register", one word at 0x6e000000. No driver
here uses it. In QEMU it is four bytes of RAM that keep what is written and do nothing. The
TCX drivers of Linux and NetBSD do not mention it, and we found no description of the
real register, so there is nothing to program or to check.

## Open questions

- `udi_x_display` has no 8-bit format and no palette, no big-endian or BGR format, and no way
  to offer a blitter. With them a client could map this memory.
- The attributes `width`, `height`, `linebytes` and `tcx-8-bit` carry the PROM's properties under
  their own names. This is a convention of this driver, as is `compatible` for the name of
  a node without that property.
- `udi_x_platform.h` describes the first six register sets with attributes. The driver uses sets 8
  and 9 of a TCX without knowing their sizes.
