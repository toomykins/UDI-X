# pl041

[`udi_aaci`](../../../drivers/udi_aaci/PROVENANCE.md) on the PL041 and LM4549 codec of five Arm
boards.

    make check-qtest GROUP=pl041
    make check-qtest-faults GROUP=pl041

| Case | FIFO, samples |
|---|---|
| `versatilepb`, `vexpress-a9` | 512 |
| `integratorcp` | 8 |
| `vexpress-a15`, `realview-eb` | 512 |
| `depth-32`, `depth-1024` | 32 and 1024, on `integratorcp` |
| `errors`, `no-interrupt` | 512, no sound output |
| `link`, `always-empty` | 128, the test's own model |

The driver plays into QEMU's WAV file backend. `wav.c` computes each signal again and
compares the whole file, up to its last frame: noise at 48 kHz sample by sample, and
triangle waves at other rates against QEMU's interpolation.

`versatilepb`, `vexpress-a9` and `integratorcp` check

* the endpoint and controls. Volumes and mutes reach the codec's registers, and a change
  behind the driver's back is read back
* bad streams, a stream that is not open and a short buffer, all refused
* sound at 48, 44.1, 22.05 and 8 kHz, periods of 64, 999, 1024 and 4096 frames, and a stream of
  100 frames. Each buffer comes back in order and at its position, and a stream takes as
  long as it should
* the end of a stream without `DRAIN`
* a client that is late: silence, then its buffers, with the gap marked
* `STOP` and `START` with buffers queued, `FLUSH` and `CLOSE` of a running stream
* noise without interrupts, then with interrupts again
* unbind with a drain and six buffers waiting

The next four are shorter, but bind the driver again at once after it was unbound while
it played, when the codec still holds frames.

`errors` puts values in place of registers. A codec that stays busy or does not answer, a FIFO
that stands still and an impossible status are reported. A late answer is not an error, and
an interrupt with no cause in this device is not claimed. The driver is not bound, and
leaves nothing behind, with another part number, a dead codec, and a FIFO that is never
full or too small. A codec that is full when the driver looks, twice, is still recognised as
QEMU's. In `no-interrupt` the bus refuses the interrupt, and the driver is not bound.

`link` is needed because QEMU's codec swallows frames at any speed. `link.c`, written from the
manual, sits between the driver and QEMU's device and has a FIFO that empties at 48 kHz, real
flags and interrupts, and codec accesses that take time. The test compares what the FIFO has sent.
It also stops UDI for 30 ms, so that the FIFO runs dry, with data waiting and with data that comes
only then, and counts accesses that the manual
forbids: a full FIFO, a change of TXCR while the FIFO has data, a slot register that is
still busy. This is a model by the author of the driver, so it shows that the driver does what
it is meant to do. It does not show that hardware agrees. In `always-empty` the status of this FIFO says so all the
time, and the driver must not write without end.

The faults are one sample changed by 1, one frame missing, and withheld interrupts.

## Not checked

* That volume and mute can be heard. QEMU's codec only stores them.
* Capture, which neither QEMU nor the driver has.
* QEMU's codec keeps up to 511 frames when a stream is stopped in the middle, and plays them with
  the next one. The tests that stop a stream take this into account or play silence.
