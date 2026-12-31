# udi_qtestdev

A driver for the two devices with which QEMU tests hypervisors: `pci-testdev`
(PCI ID 1b36:0005) and `pc-testdev`, an ISA device of the PC. They have no
other use. The driver exercises register access of all widths, memory and I/O
BARs, and fixed ISA resources.

## Sources

The code is original. The registers of `pci-testdev` come from QEMU's
`docs/specs/pci-testdev.rst`. `pc-testdev` has no description, so its ports
come from reading `hw/misc/pc-testdev.c` in QEMU 9.2. `hw/misc/pci-testdev.c`
gave the numbering of the tests and showed that `membar` is an empty window.
No QEMU code was copied.

## Interface

[`qtestdev_gio.h`](qtestdev_gio.h) defines a `udi_gio` provider with one child.
Its `gio_type` attribute is `pci-testdev` or `pc-testdev`. The custom
operations are private to this driver, version 0.9.

| Device | Operation | |
|---|---|---|
| `pci-testdev` | `QTD_OP_RUN` | select a test, write to its address, read its count |
| `pc-testdev` | `READ`, `WRITE` | the 64 KiB of memory |
| | `QTD_OP_LATCH` | the 32-bit register behind ports 0xE0 and 0xE8 |
| | `QTD_OP_FLUSH` | port 0xE4, with a page that belongs to the driver |
| | `QTD_OP_INTERRUPT` | raise the interrupt line and wait |

Open question, as for `udi_edu`: UDI 1.01 leaves the meaning of custom
`udi_gio` operations to each pair of drivers.

UDI 1.01 has no ISA binding. The bus bridge has to present `pc-testdev` as a
PCI function with the IDs 5043:7e57. The number is our own, as the device has
no PnP ID. It needs these resources:

| Register set | |
|---|---|
| 0 | ports 0xE0 to 0xEB |
| 1 | ports 0x2000 to 0x2017, one for each interrupt line |
| 2 | memory 0xFF000000 to 0xFF00FFFF |

The interrupt line is a free one that the bridge chooses. The driver learns
its number from the attribute `%isa_irq0`.

## Behaviour

* One request runs and four wait. The next one gets `UDI_STAT_BUSY`.
* Requests go in pieces of 2048 writes or bytes, with a timer of one
  millisecond between them, so that others can run and an unbind is quick.
* The offset that `pci-testdev` gives for a test is checked against the BAR
  before the driver writes there.
* Only the port of the driver's own interrupt line is mapped. QEMU aborts if
  a guest sets a line above 15.
* An interrupt that does not arrive within a second ends the request with
  `UDI_STAT_TIMEOUT`.
* The driver refuses to bind if the first tests of `pci-testdev` do not have
  the known names, or if the register of `pc-testdev` does not hold a number.

## Tests

With QEMU 8.2.2 and TCG:

* [`make check-testdevs`](../../host/minikernel/groups/testdevs/README.md), also
  with `-rv64` and `-arm64`: two `pci-testdev`, one with `membar=64M`.
* [`make check-pc-testdev`](../../host/minikernel/groups/pc-testdev/README.md):
  `-device pc-testdev` on the machines `pc` and `q35`.

## Limits

* In four of the six tests of `pci-testdev`, an eventfd in the host takes the
  matching writes, and the device does not count them. A guest cannot see
  what became of those writes. The group `testdevs` finds those of one test in
  QEMU's eventfd.
* The driver reports that the memory window (`membar`) exists and leaves it
  alone. Nothing is behind it.
* The flush port makes QEMU unmap and map a page of its own memory. The guest
  can only see that the page keeps its contents.
* `pc-testdev` cannot tell whether its interrupt is pending. The driver claims
  each interrupt on its line, which must not be shared.
* Untested: KVM and a `pci-testdev` with an unexpected description. No test
  covers a refused interrupt or unsuitable DMA memory. Both were tried once by
  changing the driver: it refused to bind and unbound cleanly.
