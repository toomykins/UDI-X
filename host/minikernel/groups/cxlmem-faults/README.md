# cxlmem-faults

[`udi_cxlmem`](../../../../drivers/udi_cxlmem/PROVENANCE.md) with a device that is slow,
fails or goes away. QEMU's never does: it answers a command before the store to the
doorbell has ended. [`fault.c`](fault.c) stands between the unchanged driver and the
functions `udi_pio_map()` and `udi_pio_trans()`. It can delay a trans list, not run it, or
change what it read. The device behind it is QEMU's, as in [`cxlmem`](../cxlmem/README.md).

`make check-cxlmem-faults` and `make check-cxlmem-faults-arm64` have ten checks. After
each fault an ordinary read must work.

* Thirteen return codes of the mailbox become the right status.
* Answers that are too short, or longer than the mailbox, are refused.
* The driver is built to read 512 bytes of the mailbox's 2048. A list of 40 poisoned
  lines comes in two parts, and the first says that there are more.
* A slow command succeeds. One without an answer ends after two seconds, and while the
  doorbell stays set the driver is busy.
* If all registers read as ones, requests fail and no event is reported.
* A failure in each of the 41 trans lists of a label read and write, `ERRORS`, `MAP` and
  `UNMAP`. A decoder is never left on by a `MAP` that failed.
* A decoder that refuses, starts late, never starts, or does not stop.
* With slow PIO, nine of twelve reads are taken and three refused. This check also
  compares what `POISON_CLEAR` puts into the mailbox, as QEMU 8.2.2 loses it.
* The driver is unloaded in the middle of a write, and during a command that never
  ends. All requests come back and the decoder is off.
* A failure in each of the 26 trans lists of a bind. 22 of them stop it, and
  nothing leaks.
