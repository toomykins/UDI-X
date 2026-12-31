# cs4231

QEMU's CS4231A codec through
[`udi_cs4231`](../../../../drivers/udi_cs4231/PROVENANCE.md) and the shared audio
client, on the ISA bus of x86-64's `pc` machine. `make check-group GROUP=cs4231`
boots four times. Guest and codec run from QEMU's instruction counter
(`-icount`), so a pause of the host cannot drain the ring. Most of the test is in
[`pcm_test.c`](../common/pcm_test.c), which the [`gus`](../gus/README.md) group
shares.

The first boot has the codec's usual port 0x534, line 9 and channel 3. Line 9
belongs to the PC's ACPI device as well, so the machine has no ACPI. It plays
into QEMU's WAV file backend. `wave_check.py` computes every signal again and
compares the whole file:

* noise at 44.1 kHz, sample by sample, in U8, S16 and big-endian S16, mono and
  stereo
* rings of 7 periods of 999 frames, 2 of 512 frames and 5 of 777 bytes
* triangle waves at the other six rates, against QEMU's interpolation
* an underrun: three periods, silence, then the late ones
* noise with the interrupt line masked at the 8259, and enabled again

QEMU does not clear what a stream leaves in its mixing buffer. After an 8-bit
stream that is silence one step above zero, and it raises up to 10 ms of the
next stream. `wave_check.py` accepts exactly this and says how many frames it
was. Two steps are accepted in one place only, between silent 8-bit streams.

The guest checks each buffer's order, length and position, the interrupts, the
time, and the codec's registers for sources, levels, format and count. It also
covers

* 13 bad stream requests and a short buffer
* `FLUSH` and `CLOSE` of a running stream, `STOP` and `START`
* the position after UDI has been late 16 times by 0.7 to 1.45 rings
* a codec that is stopped, and a changed DMA count, behind the driver's back.
  Both streams are stopped, reported and started again with noise, which the
  host compares
* the heap, which is as large after all streams as before
* unbind while a stream runs and a drain waits. All buffers come back, the codec
  is muted and the DMA channel is closed

`wave_check.py` runs twice more, on the same data with one sample changed by 1
and with one frame missing. It must object both times.

The other boots:

| Variant | |
|---|---|
| `moved` | Port 0xE84, line 7, channel 1, with ACPI. The driver learns them from the bus. Also an interrupt whose edge is taken from the 8259: the codec would never send another one, so the driver has to acknowledge it. The driver is also unloaded and loaded again twice, plays each time, and must not leave memory behind |
| `wrongdma` | The codec uses channel 1, but channel 3 is declared. The stream must fail with a report, and close the channel |
| `absent` | No codec. The driver must not bind |
