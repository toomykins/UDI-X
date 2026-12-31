# bcm2835-fb

[`udi_bcm2835_fb`](../../../drivers/udi_bcm2835_fb/PROVENANCE.md) on `raspi0`, with a
display of 320x200, and on `raspi2b`, with 1024x768. The driver talks to QEMU's mailbox
(`bcm2835-mbox`), property channel (`bcm2835-property`) and framebuffer (`bcm2835-fb`).

    make check-qtest GROUP=bcm2835-fb

The test computes every pixel itself and compares whole screens with QEMU's screendump.
It also asks the firmware for its state with messages of its own, which the driver's
interrupt handler has to put up with.

* `raspi0`, `raspi2b`: all modes that fit, in 32 and 16 bits. Pixels are drawn into the
  framebuffer as a client that maps it does, and written by the driver in rectangles of
  even and odd size. Each mode flips to a second page and back.
* Eleven bad requests are refused. None reaches the mailbox, and firmware and
  screen stay as they were.
* A flip takes one interrupt and does not wait for the driver's 5 ms poll.
* Off and on again. With a full mailbox a flip is tried again until there is room, or
  fails after two seconds; an unbind requested meanwhile then completes. The driver binds
  again, but not to a mailbox that reads as all ones.
* `firmware`: here the test answers the mailbox, for what QEMU never does. This is **not**
  a QEMU device. It has an EDID, pads lines, claims impossible line lengths and numbers of
  lines, moves the framebuffer, refuses a message, falls silent, has memory for one page
  or for none, and uses another bus alias. There is no interrupt, so the driver polls.

`make check-qtest-faults GROUP=bcm2835-fb` changes a pixel of either kind, breaks the
EDID and withholds the interrupts. Each run must fail.

QEMU does not model blanking, so nothing shows that the screen goes dark. It has no
vertical blank and no caches.
