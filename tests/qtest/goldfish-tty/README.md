# goldfish-tty

[`udi_goldfish_tty`](../../../drivers/udi_goldfish_tty/PROVENANCE.md) on the `virt` board of
m68k. The device's registers are big-endian. The test is at the far end of the line,
a socket.

    make check-qtest GROUP=goldfish-tty

* 1 to 4096 bytes go out and come in unchanged, with interrupts.
* 12000 bytes are sent while the client reads nothing. The device fills up with its
  interrupt off, and all bytes arrive later. FLUSH discards what is in the device.
* During a suspend requests wait and nothing interrupts. After it they are done.
  FLUSH ends requests that wait, and a DRAIN with them.
* The interrupt handler lowers the line, before the driver takes the bytes.
* An interrupt while no byte is ready, or while the device does not answer (both
  injected), is refused.
* Bytes that arrive while no client is bound go to the next one.
* Unbinding returns 16 requests, a DRAIN and a FLUSH that wait, and nothing is sent.
* A device that is lost (injected) ends all requests with an error.
* The driver does not bind if nothing answers, to version 0, to the wrong byte order,
  to an impossible count (all injected) or to a window that is too small.
* Without an interrupt the driver polls.

`make check-qtest-faults GROUP=goldfish-tty` changes a byte in each direction, and
withholds the interrupts. All must fail.

The device does each command at once, so requests are only outstanding at the
unbind because the driver is suspended then.
