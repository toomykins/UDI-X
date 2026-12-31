# gus

QEMU's Gravis UltraSound through
[`udi_gus`](../../../../drivers/udi_gus/PROVENANCE.md) and the shared audio
client, on the ISA bus of x86-64's `pc` machine. `make check-group GROUP=gus`
boots four times. Guest and card run from QEMU's instruction counter
(`-icount`), so a pause of the host cannot drain the ring. Most of the test is in
[`pcm_test.c`](../common/pcm_test.c), which the [`cs4231`](../cs4231/README.md)
group shares.

The first boot plays into QEMU's WAV file backend. `wave_check.py` computes how a
GF1 voice reads its memory, interpolates and applies the volume. It compares the
whole file without any tolerance:

* noise at 44.1 kHz in U8 and S16, mono and stereo
* rings of 7 periods of 1000 frames, 2 of 512 frames and 5 of 800 bytes
* noise at 48000, 32000, 22050, 16000, 11025, 8000 and 5000 Hz
* noise at -7.5 dB on the left and -1.5 dB on the right, and with one side muted
* an underrun: three periods, silence, then the late ones
* noise with the interrupt line masked at the 8259, and enabled again

The sides are exchanged in the file. That is QEMU's card, see the driver's notes.

The guest checks each buffer's order, length and position, the interrupts, the
time, that the voices run and stop, and their volume registers. It also covers

* 14 bad stream requests and a short buffer
* `FLUSH` and `CLOSE` of a running stream, `STOP` and `START`
* an interrupt whose edge is taken from the 8259. The card would never send
  another one, so the driver has to acknowledge it. This is done to a voice's
  interrupt and to that of a transfer to the card
* the position after UDI has been late 16 times by 0.7 to 1.45 rings
* a voice that is stopped, and one that is sent elsewhere, behind the driver's
  back. Both streams are stopped, reported and started again with noise, which
  the host compares
* the heap, which is as large after all streams as before
* unbind while a stream runs and a drain waits. All buffers come back and the
  voices are stopped

`wave_check.py` runs twice more, on the same data with one sample changed by 1
and with one frame missing. It must object both times.

The other boots:

| Variant | |
|---|---|
| `moved` | Port 0x260, line 5, channel 1. The driver learns them from the bus. It is also unloaded and loaded again twice, plays each time, and must not leave memory behind |
| `wrongdma` | The card uses channel 1, but channel 3 is declared. The stream must not start, with a report, and the channel must be closed |
| `absent` | No card. The driver must not bind |
