# ctucan

QEMU's CTU CAN FD card through
[`udi_ctucan`](../../../../drivers/udi_ctucan/PROVENANCE.md), on x86-64, RV64
and AArch64. The cards share QEMU `can-bus` objects. No CAN interface of the
host is used.

| Boot | Cards |
|---|---|
| `ctucan` | two `ctucan_pci`, each with a core on either of two buses |
| `ctucan.sja1000` | `ctucan_pci` and `kvaser_pci` with [`udi_sja1000`](../../../../drivers/udi_sja1000/PROVENANCE.md) on one bus and one interrupt line |
| `ctucan.cut` | two `ctucan_pci` without a common bus |

The first boot has 20 checks:

* Two cards with two controllers each are bound.
* The register values for 14 bit rates give that rate, a sample point between
  75 and 88 % and legal fields. Impossible rates are refused.
* Malformed frames, bad settings, wrong states and unknown operations are
  refused, and nothing is sent.
* Every core sends 144 classic frames: standard, extended and remote, with 0
  to 8 bytes. Then 64 FD frames of all 16 lengths. The other end receives
  each one unchanged, and nobody on the other bus does.
* All four cores send 300 frames and receive 300 at the same time, in order.
  Interrupts arrive and the counters agree.
* A pending interrupt of one core survives when the other is stopped. This
  fails without the driver's workaround for QEMU's interrupt line.
* A frame that waits in the core is not acknowledged for the frame before it.
* A filter passes one of four frames. A core without FD ignores FD frames. A
  listen-only core receives and refuses to send.
* 150 frames without a READ: 134 stay in order, the overrun is counted and
  reception goes on.
* A frame that QEMU does not send fails after a second. One that the core
  returns unsent is repeated.
* STOP returns three waiting writes. START begins with empty queues.
* With INTx off a frame still completes, by the driver's timer.
* With the card's memory switched off the driver reports a fault. The card
  works again after STOP and START.
* Unbind returns three writes and eight READs and frees the memory.
* `drive.py` reads eight frames of the driver out of the other card's receive
  buffer, by QMP, and compares every word with the layout of the data sheet.
  Six frames that it makes itself go through that card to the driver.
* After the second unbind both cores are off the bus.

The `sja1000` boot has five: both drivers share an interrupt line, 216 classic
frames in both directions, FD frames that the SJA1000 must not see, 300 frames
each way at the same time, and unbind of one driver while the other goes on.

The `cut` boot shows that the comparison can fail: the guest must report
exactly one failure, the first frame that did not arrive.

Limits: QEMU sends frames without any delay and has no bus errors. Its SJA1000
loses its place in the receive buffer after a remote frame that asks for data,
so it only gets those of length 0.
