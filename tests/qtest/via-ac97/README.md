# via-ac97

[`udi_via82xx`](../../../drivers/udi_via82xx/PROVENANCE.md) on the AC'97 audio function of
the VIA south bridges, 1106:3058. QEMU has it on three boards without a UDI guest kernel:

| Case | Board | South bridge |
|---|---|---|
| `amigaone`, `errors`, `other-codec`, `no-interrupt` | AmigaOne, big-endian PowerPC | VT82C686B |
| `pegasos2` | Pegasos II, big-endian PowerPC | VT8231 |
| `fuloong2e` | Fuloong 2E, little-endian MIPS | VT82C686B |

    make check-qtest GROUP=via-ac97
    make check-qtest-faults GROUP=via-ac97

The driver plays into QEMU's WAV file backend. `wave.c` computes each signal again and
compares the whole file, up to its last frame.

On all three boards

* the endpoint and controls are right, and volumes and mutes reach the codec's registers
* noise at 48 kHz is right sample by sample: in stereo, in mono, with a different volume
  on each channel. Muted, it is silent
* triangle waves at 44.1 kHz are right against QEMU's interpolation
* each buffer comes back in order, in time and at its position, with one interrupt each
* a running stream is closed, and the driver is unbound while it plays with a drain waiting

`amigaone` adds

* 22.05 and 8 kHz, 7 periods of 999 frames and a ring of 2 periods
* 7 bad streams, a stream that is not open and a short buffer, all refused
* a client that is late: silence, then its buffers, with the gap marked
* 400 ms in which the interrupt handler runs and UDI does not. The channel waits after three
  periods. All buffers are played once
* noise without interrupts, then with interrupts again
* `STOP` and `START` with buffers queued

`errors` has no sound output. A channel that was stopped behind the driver's back, an
impossible position and a codec that stays busy are reported. A codec that answers at the
third request is not. If the channel does not halt, `STOP` fails, the buffers come back, the
interrupts are off and the memory is freed only after the channel has halted. The driver is
not bound, and leaves nothing behind, if the channel does not stop, the link finds no codec
or the codec stays busy. It is bound if the codec needs 50 ms. All but the first of these are
values that the test puts in place of the registers.

`other-codec` changes two answers of the codec, so that it has no variable rates and 63 volume
steps. The driver then offers 48 kHz only and the larger range. In `no-interrupt` the bus
refuses the interrupt: the driver is not bound and leaves nothing behind.

The faults are one sample changed by 1, one frame missing, a volume that is wrong by 1.5 dB
and withheld interrupts.

## Not checked

* Capture: QEMU has no model of it, and the driver does not offer it.
* The modem function, 1106:3068. In QEMU it has an ID and nothing else. The test only checks
  that it is there, without BARs and without a driver.
* The WAV backend writes nothing while the channel waits, so the file does not show the
  length of a pause. The times that the test measures do.

The interrupt line of `amigaone` and `fuloong2e` is chosen by the board's setup code, as
firmware would. On `pegasos2` QEMU does this itself.
