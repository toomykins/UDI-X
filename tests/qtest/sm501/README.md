# sm501

[`udi_sm501`](../../../drivers/udi_sm501/PROVENANCE.md) on the two variants of the Silicon Motion
SM501 in QEMU: `sysbus-sm501` on `r2d`, with a little-endian and a big-endian SH-4, and the PCI
function `sm501` on `sam460ex`, where it is built in, and as a card in `g3beige`.

    make check-qtest GROUP=sm501

The test computes every pixel itself and compares whole screens with QEMU's screendump. It
compares the registers with values worked out by hand from the databook.

* 32 and 16 bits: the whole screen, four rectangles at once of odd size and place, a second
  page, and back. Modes from the list up to 1024x768, and a small one that is not in it.
  Each pixel is a round trip to QEMU, so most pictures are the small one.
* The EDID is the one that the test reads from the monitor itself. The modes have clocks that
  the chip can make.
* Over 40 bad requests are refused and change no register and no pixel.
* Twelve requests at once, of which the driver takes eight, and a flip that waits for no frame.
* Display off in all its states, suspend and resume with lost registers, and both together.
* Errors, in `trouble` and on `sam460ex`: a flip that never ends, a register that does not take
  its value, a power mode that does not exist, a resume that fails, and a monitor that is slow,
  silent, hangs the bus, answers at the third try or sends an EDID with a wrong checksum. Each
  time the driver works again afterwards.
* Unbind during a modeset with three requests behind it, on PCI with a suspend as well, and
  during a resume. Bind again over a picture, and with a wrong ID or memory size.
* `panel`: a monitor and a panel with pictures of their own, and the order of the panel's power.
* `companions`: the display, a disk on the chip's USB host and its serial port at the same time, with
  a picture that ends where the memory of the USB host begins. This is also the first test
  of [`udi_uart16550`](../../../drivers/udi_uart16550/PROVENANCE.md) here: a line in each direction,
  polled.
* `g3beige` has the least memory, 2 MiB. `refused` has too few registers, too little memory,
  no chip, and a panel of an impossible size.

`make check-qtest-faults GROUP=sm501` changes one bit of a pixel, of the disk or of the serial
line and one byte of the EDID, keeps the chip on the first page, and keeps its old clock. Each
run must fail.

## What it leaves out

* QEMU has fixed clocks and flips at once. On `r2d` the test adds the clock registers and a delay
  of up to a frame to what the driver reads, and checks the databook's rules for a change of the
  clock and the pauses of the panel's power. This is the test's reading of the databook.
* QEMU has one screen for both connectors: the CRT's picture while that is selected. The other
  one is checked by its registers.
* Syncs, blanking, the DAC and the panel's power are register values here. The model ignores
  them, the length of a line and the gates.
* QEMU has one monitor, which cannot be unplugged. A missing one is injected.
* QEMU does not connect the interrupt of the serial port. The USB host has tests of its own in
  [`ohci-platform`](../ohci-platform/README.md).
* `companions` lays memory that this process shares over the last 256 KiB of the chip's, for the
  DMA of the USB host. QEMU's display does not see it.
* A suspend that fails is not tested. Only an error of a register access could cause it.
* On `sam460ex` the test opens the window to the PCI bus as firmware would.

The client is [`rawdisplay`](../../../host/qtest/mapper/qt_display.h).
