# udi_iommu

A driver for the DMA remapping units of PCs: Intel VT-d and AMD-Vi. It switches
the unit on, keeps domains and page tables, and reports faults.

## Sources

The code is original. Registers, table formats and commands come from Intel's
*Virtualization Technology for Directed I/O* specification (legacy mode) and
AMD's *I/O Virtualization Technology* specification, 48882. QEMU 9.2's
`hw/i386/intel_iommu.c` and `amd_iommu.c` and Linux 6.17's drivers were read
for facts. No code was copied from them.

## Interface

The driver offers the `udi_gio` interface of
[`viommu_gio.h`](../udi_vioiommu/viommu_gio.h) without a change, so that a client
need not know which IOMMU it has. An endpoint is a PCI function, bus << 8 |
device << 3 | function.

Open questions, left for review:

* DMA remapping belongs to the environment. UDI hides it behind the DMA
  constraints of a parent, and a driver never sees a bus address that it could
  map itself. The real client is the host's PCI bridge mapper. **No host in this
  tree does that.** The only client is the test. Until then a host that loads
  this driver gets all DMA passed through, as before.
* The driver itself needs DMA memory that no IOMMU translates. The host must
  not send its own requests through the unit it controls.
* The driver binds to a node of the platform bus, with the draft names
  `intel,vt-d` and `amd,iommu`. The host makes one node for each DRHD of the ACPI
  table DMAR, or each IVHD of IVRS. No host does yet. The AMD unit is also a PCI
  function (QEMU's `AMDVI-PCI`), but its registers are not behind a BAR, so a
  driver bound to the function could not reach them.
* VT-d units send interrupts as messages that are programmed in their own
  registers. UDI has no way to ask for the address and data of a message. The
  node has them as the draft attributes `msi_address` and `msi_data` (ubit32).
  Without them the driver polls. AMD's message is that of the PCI function's MSI
  capability, which the host sets up.

## Behaviour

* Bind stops what the firmware or an earlier system had running, and starts
  with bypass on: endpoints without a domain reach all memory. `BYPASS` 0 stops
  them. Unbind switches translation off.
* There can be 14 domains. Page tables use pages of 4 KiB, 2 MiB and 1 GiB as
  far as the unit has them. They take up to 2 MiB of memory, in steps of
  128 KiB. AMD's device table takes another 2 MiB in one piece.
* `UNMAP` does not split a large page (`VIOMMU_S_RANGE`).
* Physical ranges that touch 0xfee00000 to 0xfeefffff are refused.
  `VIOMMU_MAP_MMIO` is not supported.
* Each request ends with a number that the unit writes to memory. A timer finds
  it if the interrupt is lost. After one second the request fails and all later
  ones are refused until the next bind.
* If the unit does not stop at unbind, its memory is not freed: it may still
  read it.
* The first faults are kept and later ones counted. VT-d reports only the page
  of an address. Faults from before the bind are dropped.
* An error of the command queue also ends the service until the next bind. A
  VT-d queue with an error cannot be switched off, so unbind first replaces its
  commands and clears the error.

## Tests

`make check-qtest GROUP=iommu-pc` (`tests/qtest/iommu-pc`, full source only), with
QEMU 8.2.2's `intel-iommu`, `amd-iommu` and `AMDVI-PCI` on `q35`. See its README for
the options. There is no minikernel group.

## Limits

* Never run on hardware.
* VT-d needs queued invalidation and pass-through (`ECAP.QI`, `ECAP.PT`). AMD-Vi
  needs `INVALIDATE_ALL`. Other units are refused.
* Not implemented: interrupt remapping, scalable mode, PASID, device TLBs,
  page requests, nested tables, five levels, protected memory regions.
* The reserved regions of the ACPI tables (RMRR, IVMD) and the settings for
  single devices in IVRS are not applied. The host must map such regions
  before it attaches the device or switches bypass off.
* On a VT-d unit that does not snoop its page walks (`ECAP.C` clear) the driver
  relies on the host's `udi_dma_mem_barrier` to write the caches back.
* QEMU 8.2.2's AMD unit reports no faults: its event log stays empty, and so
  does the error bit in the PCI status of `AMDVI-PCI`. The code that reads the
  log was tested only with events that the test wrote.
* A unit whose queue is stuck when the driver binds cannot be stopped, and is
  refused.
* QEMU's VT-d unit has one fault register. A second one was played by the test,
  as were units without large pages or without `INVALIDATE_ALL`.
* QEMU's units ignore the domain in the command for a context entry. The test
  reads the commands in the ring instead.
* Untested: several units, and a unit that does not stop.
