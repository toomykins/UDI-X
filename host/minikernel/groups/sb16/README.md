# sb16

QEMU's Sound Blaster 16 through
[`udi_sb16`](../../../../drivers/udi_sb16/PROVENANCE.md) and the shared audio
client, on the ISA bus of x86-64's `pc` machine. `make check-group GROUP=sb16`
boots five times. Guest and sound card run from QEMU's instruction counter
(`-icount`), so a pause of the host cannot drain the ring.

The first boot plays into QEMU's WAV file backend. `wave_check.py` computes
every signal again and compares the whole file:

* noise at 44.1 kHz, sample by sample, in 8 bits on DMA channel 1 and in 16
  bits on channel 5, mono and stereo
* rings of 7 periods of 999 frames, 2 of 512 frames and 5 of 777 bytes
* triangle waves at 45000, 22050 and 5000 Hz, against QEMU's interpolation
* an underrun: three periods, silence, then the late ones
* noise with the interrupt line masked at the 8259, and enabled again

QEMU does not clear what a stream leaves in its mixing buffer. After an 8-bit
stream that is silence one step above zero, and it raises up to 10 ms of the
next stream. `wave_check.py` accepts exactly this and says how many frames it
was.

The guest checks each buffer's order, length and position, the interrupts, the
time, which DMA channel is open, and the mixer's registers. It also covers

* 12 bad stream requests and a short buffer
* `FLUSH` and `CLOSE` of a running stream, `STOP` and `START`
* an interrupt whose edge is taken from the 8259. The card would never send
  another one, so the driver's timer has to acknowledge it
* the position after UDI has been late 16 times by 0.7 to 1.45 rings
* a DSP reset, and a changed DMA count with an unfinished DSP command, behind
  the driver's back. Both streams are stopped, reported and started again with
  noise, which the host compares
* the heap, which is as large after all streams as before
* unbind while a stream runs and a drain waits. All buffers come back and the
  DMA channel is closed

`wave_check.py` runs twice more, on the same data with one sample changed by 1
and with one frame missing. It must object both times.

The other boots:

| Variant | |
|---|---|
| `moved` | Port 0x240, line 7, channels 3 and 7, DSP 4.13. The driver learns them from the bus |
| `wrongdma` | The card uses channel 6, but channel 5 is declared. 8 bits play, 16 bits must fail with a report |
| `olddsp` | DSP 3.02, a Sound Blaster Pro. The driver must not bind |
| `absent` | No card. The driver must not bind |
