# udi_es1370

A driver for the Ensoniq ES1370, the "AudioPCI" sound controller (PCI ID
1274:5000), with its AK4531 codec. It has been tested with QEMU's `ES1370`
device only, never on hardware.

## Sources

The code is original. Its structure follows this project's `udi_ac97`. The
hardware facts come from

* reading `hw/audio/es1370.c` in QEMU 9.2: the register map, the paged frame
  registers, sample counts and interrupt behaviour,
* the register definitions in `sound/pci/ens1370.c` and
  `sound/pci/ak4531_codec.c` of Linux 6.17: the codec, its busy bit, the
  clock divider and the phantom frame, which QEMU leaves out.

No code was copied from QEMU or Linux, which are GPL. No data sheet was at
hand. Check the driver against one before using it on a real card.

## Interface

A `udi_x_audio` 0.91 provider with one child:

| | |
|---|---|
| Endpoint 0 | Playback on DAC1 at 11025, 22050 or 44100 Hz |
| Endpoint 1 | Playback on DAC2 at 4000 to 48000 Hz |
| Endpoint 2 | Capture from the ADC at 4000 to 48000 Hz |
| Formats | U8 and S16, one or two channels |
| Ring | 2 to 16 periods of 512 to 1024 frames, whole dwords |
| Terminals | Line out, microphone, line in, CD and aux |
| Controls | Volume and mute of the master, DAC1, DAC2 and the input, input selection |

Everything is muted at 0 dB after bind.

* DAC2 and the ADC share one clock, 1411200 Hz divided by a whole number.
  `OPEN` returns the rate that results: 48662 Hz for 48000. While one of the
  two is open, the other cannot have a different rate.
* DMA runs in periods that the driver owns. Client buffers are copied.
* The engines cannot be told where to stop. The driver silences what was
  played, so a late client hears silence. If the driver itself is late, the
  engine repeats its ring. The driver takes the number of laps that fits the
  time that passed best. With the shortest rings, two periods of 512 frames,
  QEMU's steps of 10 ms can make it wrong by one lap.
  Lost frames are counted, reported as an XRUN event and marked with
  `DF_DISCONT`.
* `STOP` keeps the buffers that were not played to the end. `START` plays
  them again from the start of the buffer, and the position restarts at 0.
* `START_LINKED` starts several streams with one register write.
* A timer looks at the engines twice per ring and keeps streams going without
  interrupts. An engine that stands still for two seconds is stopped. Its
  buffers return with `UDI_STAT_HW_PROBLEM` and the client gets a stream
  error event.

Open questions for the interface: `bus_type` has no value for PCI, so the
driver reports `UDI_X_AUDIO_BUS_UNKNOWN` with the PCI ID as `function_id`.
DAC1's fourth rate, 5512.5 Hz, cannot be expressed. A driver cannot tell which
inputs the board connects, so it lists them all as present.

## Tests

`make check-group GROUP=es1370`, also with `check-group-rv64` and
`check-group-arm64`, on QEMU 8.2.2 with `-device ES1370`. See the
[test](../../host/minikernel/groups/es1370/README.md).

## Limits

* Capture was tested with silence, the only input that QEMU's `none` backend
  offers. No test has seen a captured signal.
* QEMU ignores the codec. The test compares the register writes with the
  values expected from Linux's register definitions, but nothing shows that
  a volume, mute or input selection has the intended effect.
* Periods are at least 512 frames, because QEMU raises at most one interrupt
  per 10 ms of sound.
* Never run: a codec that stays busy, a failed allocation, a copy of captured
  frames that has to wait for memory. A failed bind was seen once, with the card's I/O region
  disabled. The minikernel stops when a driver fails to bind, so the group
  does not repeat this.
* The microphone's supply voltage, the MIDI port, the joystick port and
  suspend are not supported.
* The ES1371 and ES1373 have other registers and an AC'97 codec. They are not
  in the manifest.
