# udi_pcspk

A driver for the speaker of a PC. Channel 2 of the 8254 timer makes a square
wave, and port 0x61 lets it through to the speaker.

## Sources

The code is original. These supplied facts, and no code was copied from them:

* The 8254 as generally described: the control word, mode 3, the two bytes of
  the count, and the read-back command. Its datasheet was not at hand.
* Linux 6.17 `drivers/input/misc/pcspkr.c`: the order of the register writes and
  the two bits of port 0x61.
* QEMU 9.2 `hw/audio/pcspk.c`, `hw/timer/i8254.c`, `i8254_common.c`: what the
  models `isa-pcspk` and `isa-pit` do.

## Interface

[`pcspk_gio.h`](pcspk_gio.h) defines a `udi_gio` provider, version 0.9, with one
operation: a tone with a frequency and an optional time.

Open questions:

* The draft `udi_x_audio` is about streams of samples, so it does not fit. A
  metalanguage for tones would also suit other beepers, such as one on a PWM
  output. That is a decision for the interfaces' owner.
* The speaker has no PCI function. The host presents it with vendor 0x5043 and
  device 0x0800, the number of its PnP ID, as the
  [drop-in groups](../../host/minikernel/groups/README.md) describe. Register
  set 0 is port 0x61, set 1 ports 0x42 and 0x43.
* Two of the registers are shared. Port 0x43 also controls channels 0 and 1.
  One write of a control word does not disturb them. Port 0x61 has two bits that
  mask NMIs. The driver reads and writes it back within one trans list and keeps
  these bits. UDI 1.01 has no lock between drivers of different devices for it.

## Behaviour

* The bind checks that port 0x61 keeps its two bits, that the timer reports mode
  3, and that its output then moves at port 0x61. The speaker stays off
  meanwhile. A tone that the firmware left on ends.
* A new request ends the tone before it. A tone with a time is ended by a UDI
  timer, so it can be longer by that timer's resolution.
* After each change the driver reads the mode or the two bits back. If they are
  wrong, it switches the speaker off and the request fails.

## Tests

QEMU 8.2.2, `make check-pcspk`: the speaker and timer of the `pc` and `q35`
machines, with `-machine pcspk-audiodev=` a WAV file and without, and devices that lack
the port, the timer or the connection between them. See the
[group](../../host/minikernel/groups/pcspk/README.md).

## Limits

* No real hardware was used.
* QEMU's speaker is silent above 15.9 kHz, although the timer runs. The driver
  accepts up to 20 kHz.
* QEMU does not show the NMI mask bits when port 0x61 is read. That they are kept
  was only seen with a serial port's scratch register in its place.
* KVM's in-kernel timer (`kvm-pit`) is untested.
* The error of a tone ran once, with a driver that was changed to see a wrong
  mode. A failed mapping or allocation, and a request that replaces a tone before
  it has started, have not run.
* Suspend and resume do nothing. A tone that sounds then is lost.
* No volume and no samples by pulse width.
