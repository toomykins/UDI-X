# ac97

QEMU's Intel 82801AA audio device through
[`udi_ac97`](../../../../drivers/udi_ac97/PROVENANCE.md) and the shared audio
client, on x86-64, RV64 and AArch64. `make check-ac97` boots twice. Guest and
sound card run from QEMU's instruction counter (`-icount shift=3,sleep=off`),
so a pause of the host cannot drain the ring.

## Playback

The first boot plays into QEMU's WAV file backend. `wave_check.py` computes
every signal again and compares the whole file:

* noise at 48 kHz, sample by sample, also with volume steps on both channels
  and muted
* triangle waves at 44.1, 22.05 and 8 kHz, against QEMU's interpolation
* an underrun: three periods, silence, then the late ones
* 7 periods of 999 frames, which do not divide the ring of 32 descriptors
* noise with INTx disabled in the PCI command register, and enabled again

The guest checks each buffer's order, length and position, the interrupts and
the time. It also reads the codec's registers after setting controls, has 8
bad streams and a short buffer refused, and closes a running stream. The WAV
backend has no input. The capture engine never moves there, which the driver
has to notice, report and survive.

`wave_check.py` runs twice more, on the same data with one sample changed by
1 and with one frame missing. It must object both times.

## Capture

The `capture` boot uses QEMU's null backend. It delivers silence at the right
pace, so there is no signal to compare. The guest fills the driver's ring with
other bytes before each period. All of the period, and nothing behind it, must
have been overwritten. The boot also checks

* an overrun, with the gap marked at the right buffer
* both directions after UDI has not run for longer than the ring, and a drain
  that was waiting meanwhile
* `STOP` and `START` with buffers queued
* playback and capture at once, with different rates and periods
* that playback gets its interrupts back when capture closes at a moment that
  makes QEMU drop the shared line

Both boots end with an unbind while both engines run and a drain waits. All
buffers come back and the engines are off.
