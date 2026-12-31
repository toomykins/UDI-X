# qxl

QEMU's `qxl-vga` and `qxl` through
[`udi_qxl`](../../../../drivers/udi_qxl/PROVENANCE.md). x86-64 only: the other
two QEMU programs here (8.2.2) have no QXL device.

`client.c` is a `udi_x_display` client that hands the raw requests to
`test.c`. `drive.py` keeps its own copy of the framebuffer and of the screen,
and compares every pixel with a screendump. After most checks it also
compares the whole framebuffer, read through QMP.

These boots run all checks. They need no SPICE client.

| Boot | |
|---|---|
| (plain) | `qxl-vga`, revision 5, 16 MiB. The firmware's text screen has to survive the bind |
| `secondary` | `qxl`, which has no VGA part, on q35 with the default 64 MiB |
| `rev3`, `rev4` | Older revisions. The first has no monitor configuration |
| `leftover` | The guest first leaves an earlier driver's surface, monitor size and memory slot, pending interrupts and an error |
| `two` | A second adapter, with a driver, on the same interrupt line |

* What bind reports, the mode list, and refusals while no mode is set.
* All modes. What the client drew before the first one is there.
* Drawing through the mapping appears with a flush, and only inside its
  rectangles.
* Flush data: four rectangles in one request, whole screens, and one pixel
  with one wrong bit, where the host must find exactly that one.
* Flips to every address bit and to the last possible address.
* 150 flushes, more than the driver has memory for, so released commands are
  used again. Each has to raise an interrupt.
* Bad formats, timings, pitches, offsets, rectangles, buffers, connectors and
  control operations are refused and change nothing.
* DPMS off and "mode off" are black. Changes made in the dark show up later.
* Eight flushes at once end in order and a ninth is refused. The guest masks
  the adapter's interrupts for this, so the driver's timer has to help.
* The guest makes the adapter report an error, once while the driver is idle
  and once unnoticed before a flush, and spoils the list of released commands.
  Each time the driver restarts the adapter and the picture comes back.
* Unbind with six flushes outstanding: one is done, five are terminated.

The others check one thing each:

* `spice`: `spice.py`, a small SPICE client, connects through a Unix socket in
  the run's directory. It must end up with the same pixels as the screen. The
  size from QEMU's command line and then that of the client's window become the
  preferred mode. No size gets lost: not if the guest clears the event, not if
  the adapter reports an error at the same time, and not while a flush waits.
  A client that reads nothing for six seconds delays a flush but does not fail
  it, and later flushes are quick again.
* `hang`: the adapter ignores a command without reporting an error. The
  driver gives up after 40 seconds and restarts it.
* `old`, `noports` and `noirq`: revision 2, an adapter without its I/O BAR and
  one without an interrupt line are refused.
