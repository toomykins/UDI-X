# udi_sb16

A driver for Creative's Sound Blaster 16 on the ISA bus: DSP version 4.xx and
the CT1745 mixer. It has been tested with QEMU's `sb16` device only, never on
hardware.

## Sources

The code is original. Its structure follows this project's drivers for PCI
sound cards. The hardware facts come from

* reading `hw/audio/sb16.c` and `hw/dma/i8257.c` in QEMU 9.2: the ports, the
  DSP commands, the interrupt status and how the emulated DMA moves,
* the register definitions and command sequences in `include/sound/sb.h` and
  `sound/isa/sb` of Linux 6.17: a check of the above, the mixer, the bits for
  interrupt lines and DMA channels, the delays, and the busy bit, which QEMU
  never sets.

No code was copied from QEMU or Linux, which are GPL. Creative's hardware
programming guide was not at hand. Check the driver against it before using it
on a real card.

## Bus

UDI 1.01 has no binding for ISA and excludes the PC's shared DMA controllers.
The driver uses this project's convention for both, described in
[`groups/README.md`](../../host/minikernel/groups/README.md) and
[`isadma.h`](../common/isadma/isadma.h):

* The device is `pci_vendor_id` 0x5043 and `pci_device_id` 0xB003, after the
  PnP number PNPB003. The driver does not search for a card and does not
  configure Plug and Play cards.
* Register set 0 is the card's 16 ports. Register set 6 is the DMA controllers.
* `%isa_irq0` is line 5, 7, 9 or 10, `%isa_dma0` channel 0, 1 or 3 and
  `%isa_dma1` channel 5, 6 or 7. All three have to be there. The driver writes
  them to the mixer and does not bind if the card does not take them.

## Interface

A `udi_x_audio` 0.91 provider with one child:

| | |
|---|---|
| Endpoint 0 | Playback at 5000 to 45000 Hz |
| Formats | U8 on the 8-bit DMA channel, S16 on the 16-bit one, one or two channels |
| Ring | 2 to 8 periods of 512 to 1024 frames |
| Terminal 0 | Line out |
| Controls | Volume of the master and of the DAC, per channel, 0 to -62 dB by 2 dB |

* The card has no switch to mute the DAC, so there is no mute control. After
  bind both volumes are at -62 dB. The client has to raise them.
* The driver turns off the mixer's other sources (FM, CD, line, microphone,
  speaker), as the interface has no controls for them.
* DMA runs in periods that the driver owns. Client buffers are copied.
* DSP and DMA controller go round the ring by themselves. The driver silences
  what was played, so a late client hears silence. If the driver itself is
  late, the card repeats its ring. The driver takes the number of laps that
  fits the time that passed best. Lost frames are counted, reported as an XRUN
  event and marked with `DF_DISCONT`.
* `STOP` keeps the buffers that were not played to the end. `START` plays them
  again from the start of the buffer, and the position restarts at 0.
* A timer looks at the DMA count twice per ring. It keeps the stream going
  without interrupts and acknowledges an interrupt that got lost. A count that
  stands still for two seconds stops the stream. Its buffers return with
  `UDI_STAT_HW_PROBLEM` and the client gets a stream error event. After an
  error the DSP is reset, as it may be in the middle of a command.
* Stream flags, linked starts and suspend are not supported.

Open questions for the interface: `bus_type` has no value for ISA, so the
driver reports `UDI_X_AUDIO_BUS_UNKNOWN` with the two IDs as `function_id` and
the DSP's version as `function_rev`.

## Tests

`make check-group GROUP=sb16` on QEMU 8.2.2 with `-device sb16`, x86-64 only.
See the [test](../../host/minikernel/groups/sb16/README.md).

## Limits

* No capture. QEMU's card cannot record, so nothing could be tested.
* QEMU's mixer stores the volumes but does not apply them. The test sees the
  registers, not their effect.
* Older Sound Blasters (DSP 1.xx to 3.xx) are refused. A card with only one DMA
  channel for both formats is not supported.
* No test covers a DSP that stays busy, a card that refuses its line or
  channels, or DMA memory out of reach. They were only tried once each, with
  temporary changes to the driver that pretended them.
* Never run: a failed allocation, a request for the terminal, a volume request
  that starts with the second channel, a linked start.
* MIDI, FM synthesis, the joystick port and the signal processor of some cards
  (CSP) are not supported. An interrupt from the MIDI port is not acknowledged.
