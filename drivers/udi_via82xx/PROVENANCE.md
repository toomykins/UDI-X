# udi_via82xx

A driver for the AC'97 audio function (PCI ID 1106:3058) of the VIA south
bridges VT82C686A, VT82C686B and VT8231, and its primary codec. It has been
tested with QEMU's `via-ac97` device only, never on hardware.

## Sources

The code is original. The state machines follow this project's `udi_ac97`, and
both drivers share the codec code in
[`common/ac97`](../common/ac97/ac97_codec.h). The hardware facts come from

* reading `hw/audio/via-ac97.c` and `hw/isa/vt82c686.c` in QEMU 9.2: the
  registers, the table, when the channel pauses, and the interrupt routing,
* the register definitions, the start and reset of a channel, the codec
  access with its busy and valid bits, and the reset of the link in
  `sound/pci/via82xx.c` of Linux 6.17: what QEMU leaves out,
* the public AC'97 interface.

No code was copied from QEMU or Linux, which are GPL. VIA's data sheet was not
at hand. Check the driver against it before using it on hardware, above all
that the channel pauses at the end of a flagged entry until the flag is
cleared, as QEMU does. The driver counts periods by these flags.

## Interface

A `udi_x_audio` 0.91 provider with one child:

| | |
|---|---|
| Endpoint 0 | Playback, one or two channels of S16 |
| Rates | 8, 11.025, 16, 22.05, 32, 44.1 and 48 kHz, as far as the codec takes them. 48 kHz only without variable rate audio |
| Ring | 2 to 16 periods of 64 to 1024 frames |
| Terminals | The output |
| Controls | Master volume and mute, PCM volume and mute |

Everything is muted at 0 dB after bind.

* DMA runs in periods that the driver owns. Client buffers are copied.
* A late client hears silence. This is counted, reported as an XRUN event and
  marked with `DF_DISCONT`.
* If the driver itself is late, the channel stops after three periods and
  goes on later. Nothing is lost, and nothing reports the pause.
* `STOP` keeps the buffers that were not played to the end. `START` plays
  them again from the start of the buffer, and the position restarts at 0. If
  the interrupt of a period is still on its way when the channel stops, that
  period counts as not played.
* A timer looks at the channel twice per ring. Without interrupts it looks
  twice per period and keeps the stream going. A channel that stands still
  for two seconds, or is not where the driver expects it, is stopped. Its
  buffers return with `UDI_STAT_HW_PROBLEM` and the client gets a stream
  error event.
* Stream flags, linked starts and suspend are not supported. `hw_delay` and
  `transfer_frames` are 0, as they are unknown, and there are no time stamps.

Open question for the interface: `bus_type` has no value for AC'97, so the
driver reports `UDI_X_AUDIO_BUS_UNKNOWN` with the codec's vendor ID as
`function_id`, as `udi_ac97` does.

## Tests

`make check-qtest GROUP=via-ac97` with QEMU 8.2.2 and its machines `amigaone`,
`pegasos2` and `fuloong2e`. See the [test](../../tests/qtest/via-ac97/README.md).

## Limits

* No capture. The hardware has a capture channel, but QEMU has no model of it,
  so nothing could be tested. FM synthesis, the MIDI port, the game port, the
  Sound Blaster emulation, 8-bit formats and a secondary codec are not
  supported either. The driver takes their slots on the link away, and leaves
  what else the firmware set for them as it is.
* The modem function next to it (`via-mc97`, 1106:3068) has no driver. In QEMU
  it is a configuration space without any registers behind it.
* The VT8233 and later south bridges (1106:3059) have other registers.
* QEMU plays at most one period every 10 ms. Shorter ones play too slowly
  there. Its volume returns to the maximum when a stream starts. The driver
  therefore writes the master volume again at each start.
* QEMU takes the interrupt number from the Interrupt Line register, which the
  driver leaves to the firmware or bus code.
* If the channel does not halt, `STOP` fails and the stream cannot start again
  until the driver is bound again. If it still runs then, its DMA memory is
  given up.
* The cold reset of the link ran, but QEMU ignores it. A codec without variable
  rates and with a 63-step master volume, and a channel that does not halt, were
  only simulated, by register values that the test changed. Never run: refused
  DMA memory, and an event of a period that arrives after the channel was
  stopped or read out.
