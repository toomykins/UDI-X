# pl11x

[`udi_pl11x`](../../../drivers/udi_pl11x/PROVENANCE.md) on the three variants of the controller
in QEMU: `pl110_versatile` on `versatilepb`, `pl110` on `integratorcp` and `pl111`, twice, on
`vexpress-a9`.

    make check-qtest GROUP=pl11x

The test computes every pixel itself and compares whole screens with QEMU's screendump.
It compares the registers with values worked out by hand from the manuals.

* Every mode for the clock of the board, in 32 and, but for `pl110`, 16 bits: the whole screen,
  four rectangles at once of odd size and place, a second page, and back. On
  `versatilepb` also a timing that is not in the driver's list.
* Over 30 bad requests are refused and change no register and no pixel.
* Ten flips take ten frames and one interrupt each, and a flip after a pause ends with
  the next frame. An interrupt of another device on the line is left alone.
* Twelve requests at once, of which the driver takes eight. Vertical blank events, also with a
  client that keeps them.
* The order of the power sequence, display off and on, suspend and resume with lost
  registers.
* Errors: a bus error, a lost interrupt, and a controller without frames in a flip, a modeset and
  a resume. Each time the driver works again afterwards. A client learns that a resume
  has lost its mode, also one that keeps all events at first.
* Unbind with a flip under way, three behind it and events with the client. Bind again over
  a picture of the firmware, which stays until the first modeset.
* A client that leaves with its events on: the picture stays and the interrupts end. One that
  leaves during a resume.
* `vexpress-a9` flips on both controllers at once. `polled` has no interrupt. `refused` has
  no clock, a clock that is too slow, too few registers, and a UART.

`make check-qtest-faults GROUP=pl11x` changes one bit of a pixel, keeps the controller on the
first page and withholds the interrupts. Each run must fail.

## What it leaves out

* QMP dumps the screen of the first controller only. The registers and interrupts of the
  second one on `vexpress-a9` are checked, its pixels are not.
* QEMU cannot see that this process writes to the shared memory. The test writes a zero
  to the interrupt clear register before each screendump, which makes QEMU redraw.
* QEMU has 60 frames a second in every mode and does not model the panel's signals, so clock,
  porches and polarity are register values here. It keeps the last picture when the
  controller is off, where the test looks at the registers instead.
* Bus errors and missing frames are injected into the registers that the driver reads.

The client is [`rawdisplay`](../../../host/qtest/mapper/qt_display.h). It sends any request,
several at a time, where `display` sends valid ones only.
