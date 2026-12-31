# can-sja1000

SJA1000 CAN controllers through
[`udi_sja1000`](../../../../drivers/udi_sja1000/PROVENANCE.md), on x86-64,
RV64 and AArch64. Two cards share QEMU `can-bus` objects. No CAN interface of
the host is used.

| Boot | Cards |
|---|---|
| `can-sja1000` | two `kvaser_pci` on one bus |
| `can-sja1000.pcm3680` | two `pcm3680_pci`, each with a controller on either of two buses |
| `can-sja1000.mioe3680` | the same with `mioe3680_pci` |
| `can-sja1000.mixed` | `kvaser_pci` and `mioe3680_pci`: three controllers on one bus, both cards on one interrupt line |
| `can-sja1000.apart` | two `kvaser_pci` on different buses |

All boots but the last make these checks:

* START and STOP reach the right chip. The guest reads the mode registers of
  all chips itself.
* Malformed frames, impossible settings and unknown operations are refused.
* Every controller sends 18 kinds of frame: standard, extended and remote, 0
  to 8 bytes. All others on its bus receive each one unchanged, by interrupt.
  Nobody on the other bus receives any.
* A frame from the driver lies in the other chip's receive buffer as the data
  sheet describes. `drive.py` reads the registers from the host. Frames that
  the test writes into a chip byte by byte reach the driver.
* 40 frames without a READ: 32 stay in order, 8 are counted as dropped.
* With the receiver's interrupts off nothing arrives and the chip's FIFO
  overflows. Afterwards the five frames in it arrive and one overrun is
  counted.
* Filters pass only their frames.
* A frame arrives although the card's other controller withdrew the
  interrupt. This check needs two controllers on a card and is missing in the
  first boot.
* A frame is sent without its interrupt, by the driver's timer.
* Nine writes and eight reads are queued and the next ones refused.
* A stopped controller receives nothing. A waiting READ survives.
* The card stops answering, and a chip falls back into reset mode while the
  card's interrupt enable is lost. Both are reported, and both chips work
  again, by interrupt, after STOP and START.
* Unbind returns three READs and two writes, one of them in the chip, and
  leaves the chips in reset mode with the interrupt as it was. The other card
  still sends.

The launcher also compares the bus timing that the driver prints for four bit
rates. QEMU does not have these registers.

The `apart` boot shows that the comparison can fail: the guest must report
exactly one failure, a frame that did not arrive.

Limits: QEMU sends frames without any delay and never fails to send one.
Remote frames have length 0, because others break QEMU's receive buffer.
