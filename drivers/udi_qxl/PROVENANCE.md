# udi_qxl

A display driver for QEMU's QXL adapters, `-device qxl-vga` and `-device qxl`,
PCI ID 1B36:0100, revision 3 to 5. It gives one `udi_x_display` connector with
a framebuffer in the adapter's memory. What it shows also reaches a remote
SPICE client.

## Sources

The code is original. The register interpreter (one PIO trans list that runs
a script from movable memory) follows this project's `udi_bochs_display` and
`udi_atl1e`. Hardware facts come from:

* Linux 6.17 `drivers/gpu/drm/qxl`: its `qxl_dev.h`, a BSD-licensed header of
  the SPICE project, for the layout of the ROM, the RAM header, the rings and
  the commands, and the rest for the order of a mode set;
* QEMU 9.2 `hw/display/qxl.c` and `qxl-render.c` for what the device does with
  them, which commands exist in which revision, and what it reports as an
  error.

The other files are GPL. All were read for facts and nothing was copied.

## Behaviour

* XRGB8888 in the sizes of the adapter's ROM that fit its memory, and the size
  of the remote client's window, which is then the preferred mode. A change of
  it is a hot-plug event (revision 4 and later).
* QXL has no scanout registers. A mode set creates a surface and copies the
  framebuffer to it. A flush copies its rectangles, a flip copies everything.
  So a client has to flush what it draws through the mapping.
* The framebuffer is the ROM's "pages" area without its last 64 KiB, which
  hold the commands. All addresses in commands point into the adapter's own
  memory. The driver uses no DMA.
* A request is answered when an asynchronous UPDATE_AREA has carried out its
  commands. One request runs at a time and eight can wait.
* Every wait has a timer. It finds lost interrupts after a second, and gives
  up after 40 seconds, because the SPICE server waits up to 30 seconds for a
  client that does not read. While the driver needs a released command, it asks
  the adapter for one every 20 ms.
* If the adapter reports an error, returns impossible data or does not answer,
  the driver resets it, brings the last picture back and fails the request
  with `UDI_STAT_HW_PROBLEM`.
* "Off" and DPMS paint the surface black.
* Bind resets the adapter and leaves the VGA text screen alone. Unbind leaves
  the picture.
* Bind refuses revisions 1 and 2, which have no asynchronous commands, an
  adapter with a missing BAR or interrupt, and a ROM whose layout does not add up.

## Open questions

* The adapter needs the bus address of its BAR 0 in the memory slot. UDI has no
  call for that, so the driver reads it from configuration space. That is right
  only where the host bridge does not translate addresses.
* `udi_x_display` 0.91 has no fill, copy or cursor operation, so QXL's are not
  used.
* Interrupt preprocessing reaches only one register set, but QXL has its
  pending bits in BAR 0 and the port that clears the line in BAR 3. The driver
  switches INTx off in configuration space there and does the rest later.

## Tests

`make check-group GROUP=qxl` on QEMU 8.2.2, x86-64. See the
[test](../../host/minikernel/groups/qxl/README.md). The Ubuntu packages used
have QXL in the x86 QEMU only, so RV64 and AArch64 cannot run it. For AArch64
and i686 the driver is compiled but not run.

## Limits

* No RGB565: SPICE has such surfaces, but its 16-bit bitmaps have five bits of
  green, so the pixels would have to be converted.
* One monitor, no hardware cursor, no off-screen surfaces, no vertical blank.
  The VRAM BAR is not used.
* If the user changes the window twice while a command runs, the driver masks
  the event for a moment. The adapter throws away a size that comes just then.
* Suspend and resume are acknowledged without saving anything.
* Not tested: a big-endian processor; a ROM that makes no sense, since the
  guest cannot write to it; migration.
