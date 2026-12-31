# es1370

QEMU's Ensoniq ES1370 through
[`udi_es1370`](../../../../drivers/udi_es1370/PROVENANCE.md) and a client of
this group, on x86-64, RV64 and AArch64. `make check-group GROUP=es1370` boots
twice. Guest and sound card run from QEMU's instruction counter (`-icount`),
so a pause of the host cannot drain the ring. The client is separate from the
shared `audiomap` because that one only plays.

## Playback

The first boot plays into QEMU's WAV file backend. `wave_check.py` computes
every signal again and compares the whole file:

* noise at 44.1 kHz, sample by sample, on both DACs in 8 and 16 bits, mono
  and stereo
* triangle waves at 22050, 11025, 48662 and 8018 Hz, against QEMU's
  interpolation
* both DACs at once after a linked start. QEMU adds them up, so the sum also
  shows that they began with the same frame
* an underrun: three periods, silence, then the late ones
* 7 periods of 999 frames
* noise with INTx disabled in the PCI command register, and enabled again

The guest checks each buffer's order, length and position, the interrupts and
the time. It has 16 bad stream requests and 2 bad buffers refused and closes a
running stream. The WAV backend has no input. The ADC never moves there, which
the driver has to notice, report and survive.

QEMU ignores what is written to the codec. `drive.py` reads the writes from
QEMU's trace of register accesses and compares them with a list, for the
set-up and for each control.

`wave_check.py` runs twice more, on the same data with one sample changed by
1 and with one frame missing. It must object both times.

## Capture

The `capture` boot uses QEMU's null backend. It delivers silence at the right
pace, so there is no signal to compare. The guest fills the driver's ring with
other bytes before each period. All of the period, and nothing behind the
ring, must have been overwritten. The boot also checks

* an overrun, with the gap marked at the right buffer
* playback and capture after UDI has not run for longer than the ring
* the position after UDI has been late 24 times by 0.7 to 1.4 rings, for two
  ring sizes
* an engine whose ring size was changed behind the driver's back: it is stopped
  and reported, and the stream starts again
* `STOP` and `START` with buffers queued
* all three engines at once, with different rates, formats and periods
* a second, idle card on the same interrupt line, which must not claim any
  interrupt

Both boots end with an unbind while all engines run and a drain waits. All
buffers come back and the engines are off. In the capture boot the idle card
is unbound next and must not release more memory than the busy one did.
