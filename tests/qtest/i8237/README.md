# i8237

[`udi_i8237`](../../../drivers/udi_i8237/PROVENANCE.md) on the DMA controllers of
Intel's 82374 (QEMU's `i82374` with two `i8257`, inside its `i82378` bridge). The
PC's have a [minikernel group](../../../host/minikernel/groups/i8237/README.md).

    make check-qtest GROUP=i8237

| Case | Board | |
|---|---|---|
| `40p` | IBM 40p (PowerPC) | memory at 16 MiB |
| `clipper` | Alpha DP264 | memory at 80 MiB |
| `channel0` to `channel7` | `40p` | QEMU's floppy controller on this channel |
| `errors` | `40p` | injected register values |
| `no-controller` | `40p` | ports where nothing is. The driver does not bind |

* The buffers are above 16 MiB, so nothing works without the high page
  registers. The test also reads the one of the channel.
* The hardware clears a high page register when the low page or the address is
  written. QEMU does not, so the test follows the driver's accesses and checks
  that every channel is opened with the right high page.
* A cylinder comes from the disk and 4608 bytes go to it. The image is compared.
  The end of the transfer is not lost by a look at another channel.
* A Sound Blaster 16 plays 8000 bytes from channel 5. QEMU's recording has them.
* `40p` and `clipper`: unbind during a cyclic transfer on channel 1 with seven
  requests closes the channels. The driver binds again.
* The driver stops scatter/gather on seven channels. QEMU ignores that, so the test
  takes it from the driver's accesses.
* `errors`: a count that the controller does not keep, one that is impossible, counts
  that change while they are read, and the end of a cyclic transfer, twice.

`make check-qtest-faults GROUP=i8237` changes a bit on the disk, of what was
written, or of the sound. Each run must fail. So did these drivers: one that did
not write the high page registers, one that wrote them too early, one that forgot
the end of the other channels, and one that looked for an end only once.

The floppy controller and the sound card are added with `-device`, as the
boards leave out theirs without default devices. They are worked by their ports
through [`pcdma.h`](../../../host/minikernel/groups/i8237/pcdma.h). QEMU does
ISA DMA with addresses of the CPU. On the real boards the bridge translates
them. On `40p`, only the first 32 MiB of RAM can be shared with the test.
