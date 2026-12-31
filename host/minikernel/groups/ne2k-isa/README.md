# ne2k-isa

Two NE2000 cards on the ISA bus, `ne2k_isa` in QEMU, through the
[Acess2 NE2000 driver](../../../../third_party/acess2/PROVENANCE.md) and the
network mapper, on x86-64. "user" has QEMU's default ports and line, 0x300 and
9, and is on QEMU's user network. "wire" has 0x320 and 5 and ends at
`drive.py`, which makes every frame it receives and compares every frame it
sends. A third card is declared at 0x340, where there is nothing.

`make check-group GROUP=ne2k-isa` boots four times. The first boot has 15
checks. Most are those of [`ne2k`](../ne2k/README.md), and its files
`chiptest.c` and `drive.py` have them:

* Both cards bind with their own address, on their own lines. The third is
  refused, now and at each load.
* ARP and 14 pings, every length from 60 to 1514 both ways, short and long
  frames, a full receive ring, and 608 frames each way at the same time.
* 16000 frames that the host sends back at once. ISA interrupts are edges, so
  one is lost for good if the card's line does not go low between two reasons.
  The card may not have a reason during 100 passes of the main loop in which no
  interrupt comes.
* The receive filter, seven kinds of bad receive header, masked interrupts,
  a reset with frames queued.
* Interface down and up, and the driver unloaded and loaded, six times each
  without a leak.
* Unbind of "wire" under load in both directions. "user" still answers a ping,
  then unbinds.

| Variant | |
|---|---|
| `corrupt` | The host flips one bit in one frame. The guest must report exactly that byte |
| `wrongirq` | QEMU's card has line 3, the declaration line 5. The driver's timer still moves a frame each way. The guest must report that there was no interrupt |
| `isapc` | All checks of the first boot on QEMU's `isapc` board, which has no PCI bus |

The boots on the `pc` board are without ACPI. With it, line 9 belongs to the
power management function, and the kernel refuses to give it to an ISA card.

ISA cards cannot be removed or moved in QEMU, so nothing here takes a card
away from a driver that has bound to it.
