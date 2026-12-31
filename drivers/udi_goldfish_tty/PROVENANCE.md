# udi_goldfish_tty provenance

Original UDI-X code under BSD-3-Clause. No code was copied.

The console of Google's Goldfish virtual platform. Hardware facts come from:

* Linux's `drivers/tty/goldfish.c` and device tree binding (GPL, read for facts
  only): the registers, the commands and the meaning of the version
* QEMU's `hw/char/goldfish_tty.c` (GPL, read for facts only): when the interrupt is
  raised, and that a command is over when its register write is

## Interface

The draft `udi_x_serial` 0.91, one port of KIND_VIRTUAL. It is a byte stream without
a line: there are no capabilities, baud rate, modem signals or errors. FLUSH and
DRAIN work, and every other control request is refused with NOT_SUPPORTED.

Nothing is dropped. Bytes that the client has no room for stay in the device with
its interrupt off, and QEMU holds its sender back. Bytes that arrive while no client
is bound go to the next one.

The device copies to and from memory, with a 32-bit bus address. Its version
register has to read 1. Version 0 takes virtual addresses of the CPU and is
refused.

The device binds with `compatible` "google,goldfish-tty". The attribute
`plat_big_endian`, the device tree's `big-endian`, selects the byte order of the
registers. QEMU's m68k `virt` board needs it and describes its devices without a
device tree, so an environment has to add it there. Without an interrupt the
driver polls every 20 ms.

## Tested

QEMU 8.2.2, `-M virt` of m68k: `make check-qtest GROUP=goldfish-tty`. In the full source,
`tests/qtest/goldfish-tty/README.md` has the checks. The driver runs on the
little-endian host there, not on an m68k CPU. The device exists only in emulators;
Google's own was not tried.

## Limits

* No register shows whether the interrupt is on. On a shared line the driver may
  claim another device's interrupt while bytes wait here with the interrupt off.
* An abort of a request is not acted on, and neither is the timeout of a DRAIN.
  The request ends normally, soon or after RESUME.
* `udi_pio_trans` calls back at once in the environments here. What the driver does
  about interrupts and requests that come before that is not tested.
* After RESUME the first bytes have the STATE_LOST flag, although the device
  normally loses nothing.
* A device with little-endian registers was not tried. No QEMU 8.2.2 board has one.
