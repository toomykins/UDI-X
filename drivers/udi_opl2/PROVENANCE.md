# udi_opl2

A driver for the Yamaha YM3812 (OPL2), the FM synthesizer of the AdLib card and
of many sound cards after it.

## Sources

The code is original. These supplied facts, and no code was copied from them:

* The YM3812 as generally described: the register map, the frequency formula,
  the waiting times of 12 and 84 clocks, and the test with timer 1 that tells
  whether there is a chip. Its datasheet was not at hand.
* Linux 6.17 `sound/drivers/opl3/opl3_lib.c`: the same test, and that a YM3812
  has 0x06 in the low bits of its status where a YMF262 (OPL3) has 0.
* QEMU 9.2 `hw/audio/adlib.c` and `fmopl.c`: what the model does.

The queue for requests is `drivers/common/gio`.

## Interface

[`opl2_gio.h`](opl2_gio.h) defines a `udi_gio` provider, version 0.9: note on,
note off, a patch in the order of SBI files, register values, and reset.

Open questions:

* The draft `udi_x_audio` is about streams of samples. A synthesizer has none.
  Notes and patches could become a metalanguage of their own, perhaps with MIDI
  as its model. That is a decision for the interfaces' owner.
* The card has no PCI function. The host presents it with vendor 0x5043 and
  device 0xB005, the number of its PnP ID, as the
  [drop-in groups](../../host/minikernel/groups/README.md) describe.

## Behaviour

* The bind uses the chip's timers for the test and then resets all registers.
  The driver does not use the timers after that and does not offer them: the
  AdLib card connects no interrupt.
* Up to 16 registers go out in one trans list, which takes 450 us because of the
  waiting times. A reset has 120 registers, 3.4 ms.
* An unbind of the client ends its requests and resets the chip, so that no note
  outlives it.

## Tests

QEMU 8.2.2, `make check-adlib`: `-device adlib` at port 0x388, and with
`iobase=0x240,freq=48000` through port 0x248. See the
[group](../../host/minikernel/groups/adlib/README.md).

## Limits

* No real hardware was used. QEMU does not need the waiting times, and its timer
  flags appear at the next access, whatever the time.
* QEMU's status has 0 in the low bits, like an OPL3. The driver reports the
  value and works the same with both. It does not use what an OPL3 has in
  addition: 18 voices, stereo and four operators.
* Vibrato, tremolo, the split bit and the rhythm instruments are reached only by
  register values and were not tested.
* `UDI_STAT_BUSY` and the end of a request between two trans lists have not run.
  In the test host a trans list ends before the next request arrives. Failed
  register accesses are untested too.
* Suspend and resume do nothing. After a loss of power the client has to load
  its patches again.
