# udi_cs4231

A driver for playback on Crystal's CS4231 and CS4231A codecs on the ISA bus, as
on boards for the Windows Sound System. It has been tested with QEMU's
`cs4231a` device only, never on hardware.

## Sources

The code is original. The stream, the bind and the client are in
[`pcmring`](../common/pcmring/pcmring.h), which grew out of this project's
`udi_sb16`. The hardware facts come from

* reading `hw/audio/cs4231a.c` and `hw/dma/i8257.c` in QEMU 9.2: the registers
  and how the emulated DMA moves,
* `include/sound/cs4231-regs.h` and `sound/isa/wss/wss_lib.c` of Linux 6.17:
  register names and bits, the version codes, and the waits after `MCE` is
  cleared.

No code was copied from either. Crystal's data sheet was not at hand. Check the
driver against it before using it on a real board.

## Bus

UDI 1.01 has no binding for ISA and excludes the PC's shared DMA controllers.
The driver uses this project's convention for both, described in
[`groups/README.md`](../../host/minikernel/groups/README.md) and
[`isadma.h`](../common/isadma/isadma.h):

* The device is `pci_vendor_id` 0x5043 and `pci_device_id` 0xB007, after the
  PnP number PNPB007. The driver does not search for a codec.
* Register set 0 is the codec's four ports, usually from 0x534. Register set 6
  is the DMA controllers.
* `%isa_irq0` is line 5, 7, 9, 10 or 11 and `%isa_dma0` channel 0, 1 or 3.
  The codec cannot tell which ones the board uses. Boards with four more ports
  before the codec, usually from 0x530, choose them there. The driver leaves
  that to whoever declares the device, as QEMU has no such ports.

## Interface

A `udi_x_audio` 0.91 provider with one child:

| | |
|---|---|
| Endpoint 0 | Playback at 8000, 11025, 16000, 22050, 32000, 44100 and 48000 Hz |
| Formats | U8, S16 and S16 big-endian, one or two channels |
| Ring | 2 to 8 periods of 512 to 1024 frames, in main memory |
| Terminal 0 | Line out |
| Controls | Volume, 0 to -94.5 dB by 1.5 dB, and mute, both per channel |

* After bind the volume is 0 dB, but muted. The client has to end that.
* The driver mutes the codec's other sources (AUX1, AUX2, line, mono), as the
  interface has no controls for them.
* The codec has seven more rates, from 5512 to 37800 Hz. The interface has no
  names for them, so they are refused.
* The codec calibrates once, at bind. The driver waits up to 0.3 s for it.
* DMA runs in periods that the driver owns. Client buffers are copied. The
  8237 goes round the ring by itself and its count is the position.
* What was played is silenced, so a late client hears silence. Lost frames are
  counted, reported as an XRUN event and marked with `DF_DISCONT`.
* `STOP` keeps the buffers that were not played to the end. `START` plays them
  again from the start of the buffer, and the position restarts at 0.
* A timer looks at the position just after the end of each period. It keeps the
  stream going without interrupts. QEMU's codec interrupts one frame early each
  time, so its interrupts drift through the period, which the timer hides.
* A position that stands still for two seconds, or is outside the ring, stops
  the stream. Its buffers return with `UDI_STAT_HW_PROBLEM` and the client gets
  a stream error event. It can start again.
* Stream flags, linked starts and suspend are not supported.

Open question for the interface: `bus_type` has no value for ISA, so the driver
reports `UDI_X_AUDIO_BUS_UNKNOWN` with the two IDs as `function_id`.

## Tests

`make check-group GROUP=cs4231` on QEMU 8.2.2 with `-device cs4231a`, x86-64
only. See the [test](../../host/minikernel/groups/cs4231/README.md).

## Limits

* No capture, no timer and no compressed formats. QEMU's codec cannot record,
  and the interface has no mu-law, A-law or ADPCM.
* QEMU stores the levels but does not apply them. The test sees the registers,
  not their effect.
* The CS4231 (version 0x80), a codec that is deaf after a rate change, and one
  that never ends its calibration do not exist in QEMU and were never seen.
  QEMU's codec reports a calibration for one look, which the driver waits out.
* The successors CS4232 to CS4239 and the older AD1848 are refused.
* `sun-cs4231` in QEMU's SPARC boards has registers and nothing else, no sound,
  no DMA and no interrupt. [`cs4231_reg.h`](cs4231_reg.h) would serve a driver
  for it.
