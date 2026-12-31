# sun-fb

[`udi_sunfb`](../../../drivers/udi_sunfb/PROVENANCE.md) on QEMU's `sun-tcx`, with 8 and with 24
bits, and on `cgthree`.

    make check-qtest GROUP=sun-fb

| Case | Board | Device |
|---|---|---|
| `tcx` | `SS-5` | `sun-tcx` with 8 bits: everything below |
| `s24` | `SS-5` | `sun-tcx` with 24 bits: the same |
| `cg3` | `SS-5` | `cgthree`, 1024x768: the same, and vertical blanks |
| `cg3-1152` | `SS-5` | `cgthree`, 1152x900, without `linebytes`: pictures, refusals, suspend, unbind |
| `cg3-polled` | `SS-5` | `cgthree` without an interrupt: the same |
| `tcx-ss20` | `SS-20` | `sun-tcx` above 4 GiB: the same, and an unbind that starts during a flush |
| `refused` | `SS-5` | No size, a size larger than the memory, short lines, missing register sets, half a cgthree, and RAM in place of one |
| `short` | `SS-5` | One register set at a time that is four bytes too short for the picture |

The test works out every pixel itself, for 8 bits by a search for the nearest colour, and
compares whole screens with QEMU's screendump.

* Both formats: a black screen after the modeset, the whole screen, and eight rectangles of odd
  size and place, among them one of a pixel, one within a word and an empty one. All 256
  shades of grey, red, green and blue.
* Some 25 bad requests are refused and change neither the control register nor a pixel.
* Display off and on, with a flush in between. Suspend with cleared registers and
  palette. Of twelve requests the driver keeps eight for the resume.
* Suspend with lost memory: the screen is black and the client hears of it.
* A control register that does not keep its value, in a modeset, a display-on, a resume and at
  bind. The driver works again afterwards.
* The PROM's picture and its video bit stay until the first modeset. Its interrupts end, also one
  that is pending, and so does the S24's hardware cursor.
* Vertical blanks: one interrupt and event for each, also with a client that keeps the events,
  and none while the display is off. An interrupt of another device is left alone.
* Every access to the picture is aligned, as a SPARC needs it. QEMU would take others.
* Unbind right behind four flushes, with four that wait for a resume, and with events that the
  client keeps. The picture stays.

`make check-qtest-faults GROUP=sun-fb` changes one bit of a pixel, one colour of the palette,
the control bits of one pixel of the S24, and withholds the interrupts. Each run must fail.

## What it leaves out

* QEMU shows the picture whether the video is on or not. The test looks at the control register.
* QEMU's `cgthree` has a vertical blank when the screen is updated. Here that is at each
  screendump, so the test decides when. Its rate says nothing about the card.
* The PROM does not run. The test sets the registers that it would leave.
* The failing control register is injected.
* The driver would cut a flush short when its client leaves. The host finishes the flush before it
  tells the driver, so that does not happen here.
* `tcx_afx`, a word of RAM without a function. See
  [PROVENANCE.md](../../../drivers/udi_sunfb/PROVENANCE.md#tcx_afx).
