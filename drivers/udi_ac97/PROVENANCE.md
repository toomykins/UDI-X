# udi_ac97

A driver for the AC'97 audio controller in Intel's 82801AA I/O controller
hub (PCI ID 8086:2415) and its primary codec. It has been tested with
QEMU's `AC97` device only, never on hardware.

## Sources

The code is original. The hardware facts come from

* reading `hw/audio/ac97.c` and `ac97.h` in QEMU 9.2: the register map, the
  descriptor ring, interrupt behaviour and the emulated codec,
* the register definitions, the codec semaphore and the read time-out in
  `sound/pci/intel8x0.c` of Linux 6.17: a check of the map, and what QEMU
  leaves out,
* the public AC'97 interface: codec registers, volume steps, variable rate.

The codec itself, from its reset to the volume controls, is in
[`common/ac97`](../common/ac97/ac97_codec.h), which `udi_via82xx` uses as well.

No code was copied from QEMU or Linux, which are GPL. Intel's data sheet was
not at hand. Check the driver against it before using it on a real 82801AA.

## Interface

A `udi_x_audio` 0.91 provider with one child:

| | |
|---|---|
| Endpoint 0 | Playback, two channels of S16 |
| Endpoint 1 | Capture, two channels of S16 |
| Rates | 8, 11.025, 16, 22.05, 32, 44.1 and 48 kHz, as far as the codec takes them. 48 kHz only without variable rate audio |
| Ring | 2 to 16 periods of 64 to 1024 frames |
| Terminals | The output, microphone, CD, video, aux and line in |
| Controls | Master volume and mute, PCM volume and mute, record gain and mute, input selection |

Everything is muted at 0 dB after bind, as after a reset of the codec.

* DMA runs in periods that the driver owns. Client buffers are copied.
* The engine may use one round of the ring from the current period on. A
  late client hears silence, or loses the oldest input. If the driver
  itself is late, the engine halts and goes on later. All of this is
  counted, reported as an XRUN event and marked with `DF_DISCONT`.
* `STOP` keeps the buffers that were not played to the end. `START` plays
  them again from the start of the buffer, and the position restarts at 0.
* A timer looks at the engines twice per ring. It keeps streams going
  without interrupts, though a short ring may skip. An engine that stands
  still for two seconds is stopped. Its buffers return with
  `UDI_STAT_HW_PROBLEM` and the client gets a stream error event.
* Stream flags, linked starts and suspend are not supported. `hw_delay` and
  `transfer_frames` are 0, as they are unknown, and there are no time stamps.

Open questions for the interface: `bus_type` has no value for AC'97, so the
driver reports `UDI_X_AUDIO_BUS_UNKNOWN` with the codec's vendor ID as
`function_id`. A codec cannot tell which inputs the board connects. The
driver lists them all as present.

## Tests

`make check-ac97`, `make check-ac97-rv64` and `make check-ac97-arm64` with
QEMU 8.2.2 and `-device AC97`. See the
[test](../../host/minikernel/groups/ac97/README.md).

## Limits

* Capture was tested with silence, the only input that QEMU offers without a
  sound device of the host.
* The separate microphone engine is not used. QEMU gives it two channels,
  Linux drives it with one.
* Later hubs (82801BA and up) are similar, but need their own test and are
  not in the manifest. Surround and digital output, the secondary codec, the
  modem and jack detection are missing.
* Never run: codecs without variable rates or with a 31-step master volume, a
  codec that is slow or absent, a busy semaphore, a read time-out, FIFO
  errors, an engine that does not halt, an interrupt line shared with another
  active device.
* QEMU drops the interrupt line when one engine's status is cleared, even if
  another engine still has some, and does not raise it again. The interrupt
  code therefore looks twice. No test covers that second look. Stopping an
  engine can lose the line as well: the timer then clears the status of both
  engines when it finds progress without interrupts, which the test covers.
