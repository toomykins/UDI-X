# iommu-pc

[`udi_iommu`](../../../drivers/udi_iommu/PROVENANCE.md) with QEMU's `intel-iommu` and
`amd-iommu` (which brings `AMDVI-PCI`) on `q35`. Three `edu` cards are the
endpoints, one of them behind a root port. The test programs their DMA and
compares the pages. It also walks the unit's tables in RAM.

    make check-qtest GROUP=iommu-pc

| Case | Unit |
|---|---|
| `vtd` | `intel-iommu`, 39 bits |
| `vtd48` | `intel-iommu,aw-bits=48,caching-mode=on` |
| `vtd-silent` | without interrupts, then a queue with an error, then a unit left on |
| `vtd-no-pass` | `pt=off`: refused |
| `amd` | `amd-iommu` with `AMDVI-PCI` |

`vtd`, `vtd48` and `amd` check:

* An endpoint without a domain reaches memory, and none in an empty domain.
* Two mapped pages lead to the right memory and not next to it. A write to a
  read-only page is stopped. After `UNMAP` nothing arrives, although the unit
  had cached the page.
* Pages of 4 KiB, 2 MiB and 1 GiB, 65536 small ones, and the end of the memory
  for tables.
* The same address in two domains, a move between them, two cards in one
  domain, bypass domains, and bypass on and off.
* Requests that must be refused, eight at once, and 400 in a row.
* The queue is switched off: the driver gives up after a second. Unbind
  switches translation off, also with requests running.
* A bad command in the queue ends the request that waits. After an unbind the
  unit can be bound again.
* The model logs one rejection for each word that the test tried to write where
  it may not, and no other complaint.

VT-d's faults are read and compared, with their events, also when its only fault
register overflows. Its interrupt message is looked for in QEMU's local APIC.
AMD's message goes to a word of RAM.

Some hardware is played by the test, through the values that the driver reads:
VT-d without large pages and with two fault registers, and AMD without
`INVALIDATE_ALL`, which is refused.

What is weaker for AMD, all because of QEMU 8.2.2:

* The unit never writes its event log. The test checks that forbidden writes
  do not arrive, and that no fault is reported. It then writes events into the
  log itself, and injects the status, to run the code that reads them. The
  error in the command queue is such an event too.
* The unit ignores writes to its status register, so nothing shows that the
  driver acknowledges an interrupt there.
* The unit takes a card's bus number from before the buses had one, so the card
  behind the root port is endpoint 0.

`make check-qtest-faults GROUP=iommu-pc` withholds the interrupts, maps another
page, and leaves out an `UNMAP`. Each run must fail.
