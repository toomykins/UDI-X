# virtio-sound

QEMU's `virtio-sound-pci` through
[`udi_viosnd`](../../../../drivers/udi_viosnd/PROVENANCE.md), on x86-64, RV64
and AArch64. `make check-virtio-sound` boots three times. Guest and sound card
run from QEMU's instruction counter (`-icount shift=3,sleep=off`), so a pause
of the host cannot drain the queues.

`client.c` is a `udi_x_audio` client of this group. Unlike the shared one it
shows terminals and raw status values, has two stream requests out, handles
four devices, and binds and unbinds when the test says so. `common.c` reads the
device's queues in memory, behind the driver's back.

## Playback

The first boot has three streams and plays into QEMU's WAV file backend.
`wave_check.py` computes every signal again and compares the whole file:

* noise at 48 kHz, sample by sample, as S16, S32, U8 and mono F32 (F32 within 1),
  also with 7 periods of 999 frames and on the second stream
* triangle waves at 44.1, 22.05 and 8 kHz, against QEMU's interpolation
* two streams at once, which must be the exact sum
* an underrun: three periods, silence, then the late ones
* `STOP` and `START` with buffers queued, and a signal after `FLUSH`
* noise with INTx disabled in the PCI command register

The guest checks each buffer's order, length and position, the interrupts, the
time and the heap. Twelve bad streams and four bad buffers are refused. The WAV
backend has no input. A capture stream stands still there, which the driver has
to report. The boot ends with an unbind while both directions run and a drain
waits. The device must be reset afterwards.

`wave_check.py` runs twice more, on the same data with one sample changed by 1
and with one frame missing. It must object both times.

## Capture

The `capture` boot uses QEMU's null backend. It delivers silence at the right
pace, so there is no real signal to compare:

* The guest fills the driver's pages with other bytes while the device has
  them. All of the period must then be silent, and nothing behind it changed.
* It writes patterns into pages that the device has finished and the driver
  has not seen yet. They must arrive at the client byte for byte.
* An overrun is counted, and the gap marked at the right buffer.
* Playback and capture run at once with different rates and periods.
* The client leaves with everything outstanding, binds again and records.

## Faults

The `faults` boot has four devices. QEMU itself gives these bad answers:

* `NOT_SUPP` for the jacks and channel maps, although the configuration
  promises two of each
* `BAD_MSG` for `PREPARE` and `START`, and `DEVICE_NEEDS_RESET`, after the
  guest has lowered the number of streams in the configuration space

The guest makes the others. With INTx off the driver does not see an answer at
once, and the test replaces it in memory:

* `BAD_MSG`, `NOT_SUPP`, `IO_ERR`, unknown and short replies to `PCM_INFO`,
  `SET_PARAMS` and `PREPARE`, one of them to `STOP` and `RELEASE`, and stream
  descriptions that make no sense
* replies with two jacks and two channel maps, checked down to colour and
  location
* bad status and length of played, recorded and silent periods
* a descriptor number in the used ring that does not exist
* a request without an answer, while another stream plays on

The last device has five streams in each direction. Three of them share all the
descriptors of a queue, 8, 8 and 5 periods, and a fourth gets none until one of
them closes.

It also takes the device's part on the event queue, for jack and XRUN events,
some of them newer than a `JACK_INFO` answer that the driver has yet to read.
QEMU never uses that queue. The test cannot raise its interrupt, so another
request does.
