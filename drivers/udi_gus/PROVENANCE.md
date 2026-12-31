# udi_gus

A driver for playback on the Gravis UltraSound with the GF1 chip, on the ISA
bus. It has been tested with QEMU's `gus` device only, never on hardware.

## Sources

The code is original. The stream, the bind and the client are in
[`pcmring`](../common/pcmring/pcmring.h), which grew out of this project's
`udi_sb16`. The hardware facts come from

* reading `hw/audio/gus.c`, `gusemu_hal.c` and `gusemu_mixer.c` in QEMU 9.2:
  the registers, the DMA to the card and how a voice is mixed,
* `include/sound/gus.h` and `sound/isa/gus` of Linux 6.17: a check of the above,
  the codes for interrupt lines and DMA channels, which QEMU ignores, the
  delays, and the registers that have to be written twice because the GF1
  writes them too.

No code was copied from either. The UltraSound SDK was not at hand. Check the
driver against it before using it on a real card.

## Bus

UDI 1.01 has no binding for ISA and excludes the PC's shared DMA controllers.
The driver uses this project's convention for both, described in
[`groups/README.md`](../../host/minikernel/groups/README.md) and
[`isadma.h`](../common/isadma/isadma.h):

* The device is `pci_vendor_id` 0x5043 and `pci_device_id` 0x4746. The card has
  no PnP number, so the second one is made up. The driver does not search for a
  card.
* Register set 0 is the 16 ports at the base address, usually 0x240. Set 1 is
  the 8 ports 0x100 after it. Set 6 is the DMA controllers.
* `%isa_irq0` is line 3, 5, 7, 9, 11, 12 or 15 and `%isa_dma0` channel 1 or 3.
  The driver writes both to the board, which cannot confirm them.

## Interface

A `udi_x_audio` 0.91 provider with one child:

| | |
|---|---|
| Endpoint 0 | Playback at 5000 to 48000 Hz |
| Formats | U8 and S16, one or two channels |
| Ring | 2 to 8 periods of 512 to 1024 frames, 32 bytes or a multiple, on the card |
| Terminal 0 | Line out |
| Controls | Volume, 0 to -72 dB by 1.5 dB, and mute, both per channel |

* The card plays only from its own memory. The driver separates the channels,
  as each is a voice, and sends each period there by DMA. The GF1 interrupts at
  the end of a transfer. Without that interrupt the driver looks at the 8237's
  count every 3 ms.
* Two voices play the left and the right side. A third one is silent and goes
  round the first period only. It gives one interrupt per period.
* 14 voices are active, so the GF1 mixes at 44100 Hz. It interpolates other
  rates in steps of 86 Hz, so the real rate is up to 43 Hz off.
* After bind the volume is 0 dB, but muted. The client has to end that. 0 dB is
  the loudest a voice can be. A change is immediate, without a ramp.
* Underruns, `STOP`, the timer and errors are as in
  [`udi_cs4231`](../udi_cs4231/PROVENANCE.md). A transfer that does not end
  within 0.12 s stops the stream too.
* Stream flags, linked starts and suspend are not supported.

Open questions for the interface: `bus_type` has no value for ISA, so the driver
reports `UDI_X_AUDIO_BUS_UNKNOWN` with the two IDs as `function_id`. An endpoint
cannot say how exact its rates are.

## Tests

`make check-group GROUP=gus` on QEMU 8.2.2 with `-device gus`, x86-64 only. See
the [test](../../host/minikernel/groups/gus/README.md).

## Limits

* No DMA channels 5 to 7. With one of them, by its source, QEMU's card copies twice as many
  bytes as it was told to, so nothing correct could be tested.
* The card's right side is the first channel of QEMU's output, which is the left
  one. The driver follows the hardware, where 0 is left, and QEMU's sound has
  the sides exchanged.
* Never seen on hardware: whether the last frame before the end address of a
  loop is played, as in QEMU, and whether all voices start on the same sample.
* Boards from revision 3.7 have a mixer chip that the driver does not know. It
  may keep them silent. The driver does not read the revision, which is at a
  port that QEMU lacks.
* The driver tests three bytes of the card's memory and takes 256 KiB for
  granted.
* A period that arrives when the one before it is nearly over may be late by the
  length of a transfer, 1 to 3 ms on hardware, and QEMU moves it at once.
* The synthesizer beyond these three voices, recording, MIDI, the joystick port
  and the Sound Blaster emulation are not supported.
