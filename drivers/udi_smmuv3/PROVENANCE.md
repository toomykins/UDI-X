# udi_smmuv3

A driver for Arm's System MMU version 3 (`arm,smmu-v3` on the platform bus),
which translates the DMA addresses of PCI and other devices. QEMU's
`arm-smmuv3` is the IOMMU of the Arm boards `virt` and `sbsa-ref`.

## Sources

The code is original. Registers, tables, commands and events are facts of the
Arm System Memory Management Unit Architecture Specification, version 3
(Arm IHI 0070), and the page tables of the Arm Architecture Reference Manual.
QEMU 9.2's `hw/arm/smmuv3.c`, `smmu-common.c`, `virt.c` and `sbsa-ref.c` were
read for facts, such as the order in which the model does things and the
addresses and interrupts of the boards. No code was copied.

## Interface

The operations and structures of
[`viommu_gio.h`](../udi_vioiommu/viommu_gio.h), with the same `gio_type`
`iommu`. Differences from `udi_vioiommu`:

* `PROBE` is not supported: the SMMU does not know of reserved ranges.
* Requests run one at a time, eight more wait. Others get `UDI_STAT_BUSY`.
* Overlapping mappings, an `UNMAP` that would split a mapping, and unknown
  domains get the virtio status codes, here made by the driver.
* Stage 1 has no pages that can only be written. They can be read as well.
* When the SMMU loses events it does not say how many. The driver counts one.
* Faults from before a client was bound are kept. It gets the event with its
  first request.

Open questions, left for review:

* As with `udi_vioiommu`, the real client of an IOMMU is the host's bus bridge
  mapper. **No host in this tree is a client.** Only the test is, so binding
  this driver protects nobody by itself.
* The header belongs to `udi_vioiommu`, and two drivers use it now. It could
  move to `drivers/common`.

## Behaviour

* Stage 1 if the SMMU has it, else stage 2. Pages of 4 KiB, and blocks of
  2 MiB and 1 GiB where addresses and length allow.
* Bind leaves the DMA of other devices alone: endpoints that are not attached
  pass, unless the global bypass was set to abort. If the SMMU was already
  translating, nobody knows its tables, and all endpoints are stopped until
  they are attached or `BYPASS` is set. That includes a device which a boot
  loader left running.
* Unbind switches translation off. What endpoints reach then depends on the
  bypass setting. A client that leaves while the driver stays bound leaves its
  domains behind.
* Page tables that become empty are freed once the SMMU has forgotten them.
* An illegal command is replaced and its batch sent once more. Other command
  errors, service failure mode, and five seconds without an answer make the
  driver refuse requests until it is bound again. So does a client that leaves
  while a command has been waiting for 100 ms.
* If the SMMU does not acknowledge that it is off, the driver does not free the
  memory the SMMU may still use.
* Interrupts are edges, one to four of them in any order. Without them a timer
  finds the end of commands, and a client finds faults when it asks.

## Tests

[`make check-qtest GROUP=smmuv3`](../../tests/qtest/smmuv3/README.md) with QEMU
8.2.2: `virt,iommu=smmuv3` (AArch64, and AArch32 processors) and `sbsa-ref`,
each AArch64 board also with `-global arm-smmuv3.stage=2`.

## Limits

* 64 domains, 2048 page tables in all (16 MiB with the alignment the host
  needs), 16 bits of endpoint numbers: one PCI segment.
* Refused: no AArch64 or only big-endian page tables, no 4 KiB pages, forced
  stalls, preset table or queue addresses, more than 64 endpoints without a
  two-level stream table, room for less than 4 commands.
* Not supported: 16 and 64 KiB pages, both stages at once, substreams, PCI ATS
  and PRI, message-signalled interrupts, the secure half, suspend.
* Only the plain compatible name, first in the list. Chips with workarounds of
  their own are not matched. There is no ACPI match, which real SBSA machines
  need: `sbsa-ref` is tested with a description that the test provides.
* The model runs commands at once and does not model memory that is out of step
  with the caches. So the order of memory writes and an SMMU that does not
  snoop are untested, except that the driver binds and works when the register
  says so.
* The model does not cache page tables, only what they lead to. So nothing shows
  that the driver flushes them before it frees them.
* Memory that runs out was tried by hand only, at each page of a bind and at the
  first ones of `ATTACH` and `MAP`: refused, nothing leaked, the next try worked.
* Untested: physical SMMUs, invalid events and events other than translation,
  permission and stream table faults, big-endian CPUs. When an endpoint
  changes the driver sends `CMD_CFGI_STE` twice, once the entry is invalid and
  once it is new. The test fails without both, but passes with either one, so
  it does not show that both are needed.
