# exynos-fimd

[`udi_exynos_fimd`](../../../drivers/udi_exynos_fimd/PROVENANCE.md) on QEMU's `exynos4210.fimd`:
`smdkc210`, with the interrupts through the interrupt combiner as on the board, and `nuri` in
`qemu-system-arm` and `qemu-system-aarch64`, with the controller's own lines.

    make check-qtest GROUP=exynos-fimd

The test computes every pixel itself and compares whole screens with QEMU's screendump.
It compares 18 registers with values worked out by hand.

* All five modes, in the selections that three clocks allow, with the clock undivided and
  divided by 2 to 32. In 32 or 16 bits: the whole screen, four rectangles at once of odd size
  and place, a second page, and back. On `smdkc210` also a timing that is not in the
  driver's list, and lines with a gap between them.
* Over 30 bad requests are refused and change no register and no pixel.
* Ten flips take ten frames and one interrupt each, and a flip after a pause ends with
  the next frame. Another interrupt of the combiner's group is left alone, also while a masked
  frame is pending.
* Twelve requests at once, of which the driver takes eight. Vertical blank events, also with a
  client that keeps them, and with a flip that overtakes the interrupt. An interrupt from before
  a flip that the driver hears of later does not end the flip.
* Off waits for the end of the frame. Display off and on, suspend and resume with lost registers.
* Errors: a lost interrupt, and a controller without frames in a flip, a modeset and a resume.
  Each time the driver works again afterwards. A client learns that a resume has lost its
  mode, also one that keeps all events at first.
* Unbind with a flip under way, three behind it and events with the client. Unbind without
  frames, or while the display goes off: the memory is freed only after the controller was stopped.
* A picture of the firmware in window 3 stays over a bind and unbind, until the first modeset.
  A controller that reads as all ones or zeroes is refused.
* A client that leaves with its events on: the picture stays and the interrupts end. One that
  leaves during a resume.
* `polled` has no interrupt, `fifo-only` only one that the driver does not use. `refused` has
  no clock, a clock that is too slow, too few registers, and the FIMD of a later chip.

`make check-qtest-faults GROUP=exynos-fimd` changes one bit of a pixel, keeps the controller on
the first page and withholds the interrupts. Each run must fail.

## What it leaves out

* QEMU draws a frame, and raises the interrupt, only when somebody looks at the screen. The model
  also draws one when a window's single-colour mode is switched. The test does that 60
  times a virtual second, with window 4, which is not visible. So the frames are the model's and
  their rate is the test's.
* QEMU cannot see that this process writes to the shared memory. The same switch makes it
  redraw everything before a screendump.
* The clock, porches, polarities, the channel enable bits, the protect bit's effect on a running
  frame and the end address of the picture are register values here. The model does not use them, or
  never draws while the registers change.
* A FIFO underrun, which neither the model nor the driver reports.

The client is [`rawdisplay`](../../../host/qtest/mapper/qt_display.h).
