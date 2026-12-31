# udi_vmsvga

A display driver for the VMware SVGA II, PCI 15ad:0405, as QEMU emulates it
with `-device vmware-svga` or `-vga vmware`. It is a `udi_x_display` provider
with one connector and 32-bit XRGB8888 modes.

## Sources

The code is original. The hardware facts come from:

* VMware's "SVGA Device Interface and Programming Model", revision 3, 2009
  (`doc/svga_interface.txt` in the SVGA device developer kit): register
  access, version negotiation, mode setting and the FIFO protocol.
* `svga_reg.h` in the Linux kernel (VMware, GPL-2.0 or MIT) for register and
  command numbers. The driver has its own short list in `svga_hw.h`.
* `hw/display/vmware_vga.c` in QEMU 9.2 (MIT) and experiments with QEMU
  8.2.2 for the behaviour described below.

No code was copied. The interpreter for register scripts follows
[udi_bochs_display](../udi_bochs_display/), which is also part of this
project. The modes are VESA DMT timings from `udi_x_display_edid.h`.

## Behaviour

* The value port is at offset 1 of the I/O BAR and 32 bits wide. The driver
  maps the BAR with `UDI_PIO_UNALIGNED`.
* The framebuffer can be mapped, but a change is only shown after a flush
  (`NEEDS_FLUSH`). Each flushed rectangle becomes one UPDATE command. Flushes
  can also carry the pixels.
* The device reads the FIFO when it wants to. If it is full, the driver
  writes SYNC and tries again every millisecond, 1000 times. After that the
  request fails with `UDI_STAT_TIMEOUT` and flushes are refused until the
  next modeset, which starts the FIFO anew.
* A modeset checks what the device made of the mode. Any width that is a
  multiple of 8 is accepted if the picture fits in the video memory.
* QEMU drops the updates that arrive before the first refresh after a
  modeset. If the screen had the same size before, for example 640x480 after
  a start without VGA BIOS, it keeps showing the old picture. The driver
  therefore watches the FIFO after a modeset with a timer (10 ms, growing to
  500 ms) and updates the whole screen once more after the first refresh.
* Mode off paints the screen black and leaves the device enabled. Disabling
  it brings the VGA back, which shows the client's pixels as text or leaves
  the old picture on the screen. So the picture is lost, and a client that
  draws before its next modeset can be seen.
* Unbind returns waiting requests with `UDI_STAT_TERMINATED` and leaves the
  picture on the screen. If QEMU has not refreshed the display since the
  modeset, and the screen had the same size before, the old picture remains.
  Only the driver's second update would change that.

## Tests

`make check-vmware-svga` with QEMU 8.2.2 on x86-64. See the
[test](../../host/minikernel/groups/vmware-svga/README.md). QEMU's RISC-V and
Arm targets do not have the device. The driver is only compiled for i686 and
AArch64.

## Limits

* No cursor, fill or copy, as `udi_x_display` 0.91 has no operations for them.
  QEMU 8.2.2 reports rectangle fill and copy (capabilities 3), and with a VNC
  display also a cursor (e3).
* No page flips, as the device always scans out from the start of its memory.
  No padded lines.
* No DPMS (`UDI_STAT_NOT_SUPPORTED`). The device cannot blank the screen, so
  the driver would have to keep a copy of the picture.
* No EDID, 3D, second display, palette modes or host-driven resizing.
* No interrupts. QEMU's device has none.
* Suspend and resume are acknowledged but do nothing.
* Untested: VMware's own products, big-endian hosts, a device that refuses a
  mode or reports a version other than 2.
* The older 15ad:0710, with fixed I/O ports, is not matched.
