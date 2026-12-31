# udi_aaci

A driver for the Arm PrimeCell Advanced Audio Codec Interface (PL041) and its
primary AC'97 codec. Playback only.

## Sources

The code is original. The hardware facts come from

* the ARM PrimeCell Advanced Audio CODEC Interface (PL041) Technical Reference
  Manual, ARM DDI 0173B, and Arm's Application Note 115,
* `sound/arm/aaci.c` and `aaci.h` of Linux 6.17, as a check of how boards use it,
* `hw/audio/pl041.c` and `lm4549.c` of QEMU 9.2, for what the models do. The tests ran
  on QEMU 8.2.2.

No code was copied from QEMU or Linux, which are GPL. The codec itself, from its reset
to the volume controls, is in [`common/ac97`](../common/ac97/ac97_codec.h).

## Interface

The parent is the platform bus: register set 0 and interrupt 0 of an `arm,pl041` node.
The driver checks the identification registers. It is a `udi_x_audio` 0.91 provider with
one child:

| | |
|---|---|
| Endpoint 0 | Playback, two channels of S16 |
| Rates | 8, 11.025, 16, 22.05, 32, 44.1 and 48 kHz, as far as the codec takes them. 48 kHz only without variable rate audio |
| Buffers | 2 to 32 periods of 64 to 4096 frames |
| Terminal | The output |
| Controls | Master volume and mute, PCM volume and mute |

Everything is muted at 0 dB after bind, as after a reset of the codec.

* There is no DMA. The CPU writes to the FIFO of channel 1, two samples in a word, when
  its interrupt says that it is half empty. The driver measures the FIFO when it binds:
  8 to 2048 samples.
* The position counts frames that have left the FIFO. The FIFO only tells whether it is
  half empty or empty, so the position is up to half a FIFO behind, or a whole one while it
  is more than half full. `transfer_frames` is the size of the FIFO.
* A late client hears silence in whole periods. If the driver is late, the codec plays
  silence for an unknown time. Both are counted, reported as an XRUN event and marked with
  `DF_DISCONT`.
* `STOP` empties the FIFO. Buffers that were not played to the end are kept, `START` plays them
  again from the start of the buffer, and the position restarts at 0.
* A timer looks at the FIFO every 11 ms, or every 3 ms without interrupts. A FIFO of
  256 frames lasts 5 ms, so real hardware will stutter then. A FIFO that stands still
  for two seconds ends the stream with `UDI_STAT_HW_PROBLEM` and a stream error event.
* Stream flags, linked starts and suspend are not supported. `hw_delay` is 0, as it is
  unknown, and there are no time stamps.

`bus_type` has no value for AC'97. The driver reports `UDI_X_AUDIO_BUS_UNKNOWN` with the
codec's vendor ID as `function_id`, as `udi_ac97` does.

## QEMU

QEMU's codec takes frames as fast as they come, in blocks of 512. The driver
notices this when it binds, as the FIFO is empty at once, and then

* ignores the underrun flag, and tells by the clock whether a client is late,
* ends a stream with up to 1152 frames of silence, to push out what does not fill a block,
* waits before it changes the rate. Otherwise a block that waits at that moment would
  block the codec for good. `OPEN` with another rate can take 0.3 s longer, and the
  bind takes 0.1 s.

The FIFO also drops the last frame that should fit, so the driver writes one frame less.

## Tests

`make check-qtest GROUP=pl041`, see its [README](../../tests/qtest/pl041/README.md).

## Limits

* Never run on hardware. The path for a FIFO that empties at the pace of the link was
  tested with a small model in the test, written from the manual by the same author.
* No capture. QEMU has no model of it, so nothing could show that it works.
* Channels 2 to 4, a secondary codec, mono, more than 16 bits, and the wake-up, GPIO and
  touch screen functions of the codec are not used.
* QEMU stores volumes and mutes but does not apply them. The test checks the codec's
  registers only.
