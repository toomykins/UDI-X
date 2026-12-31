# udi_ivshmem

A driver for QEMU's inter-VM shared memory (PCI ID 1af4:1110, revision 1):
`ivshmem-plain`, which is shared memory only, and `ivshmem-doorbell`, where
peers can also interrupt each other.

## Sources

The code is original. Registers, BARs and the server's messages come from
QEMU's `docs/specs/ivshmem-spec.rst`, PCI capabilities and MSI-X from the
PCI Local Bus Specification 3.0. Reading `hw/misc/ivshmem-pci.c` in QEMU
9.2.50 supplied one more fact: the doorbell register ignores bits 8 to 15 of
the vector, so vector 256 would ring vector 0. The driver refuses vectors
above 255. No QEMU code was copied.

## Interface

[`ivshmem_gio.h`](ivshmem_gio.h) defines a `udi_gio` provider. `READ` and
`WRITE` copy from and to the shared memory. Two custom operations report the
device's ID and vectors and ring a peer. An event indication with the vector
as its code says that a peer has rung. They are private to this driver,
version 0.9.

Open questions:

* UDI 1.01 leaves the meaning of custom `udi_gio` operations and events to
  each pair of drivers. A client has to know the `gio_type` attribute, here
  `ivshmem`, and this header.
* `udi_gio` copies. A client that wants to map the memory needs another
  interface.
* UDI 1.01 does not tell a driver how large a BAR is. This driver writes all
  ones to the BARs and restores them, with memory decoding off meanwhile, in
  one trans list. In an environment that owns these registers, a bus
  attribute with the size would be better.

## Doorbells without interrupts

The doorbell variant has no interrupt pin, only MSI-X, and UDI 1.01 and this
tree's environments have no service for that. An MSI-X message is a 32-bit
memory write to an address of the driver's choice. The driver points each
vector at a word of its DMA page and checks the page every 10 ms while a
client is bound. **No processor interrupt is involved.** An event is up to
10 ms late, and there are 100 timer callbacks per second.

At bind the driver rings its own vectors and counts the messages that
arrive, since the device does not report which vectors are connected. If
some stay silent the bind takes two seconds, and `INFO` has the lower count.
Ringing others works in any case.

## Behaviour

* One request runs and eight wait. The next one gets `UDI_STAT_BUSY`.
* Words inside a request are copied with 32-bit accesses, the odd bytes at
  its ends one at a time. After each 56 KiB the driver pauses for a timer
  tick, so that a long copy does not keep the processor.
* Unbind returns all requests with `UDI_STAT_TERMINATED` and switches MSI-X
  off before it frees the page. If MSI-X stays on, it gives the page up for
  lost instead. A write that has begun stays half done.
* The driver uses the first 256 vectors of a larger table.

## Tests

`make check-ivshmem`, `make check-ivshmem-rv64` and `make check-ivshmem-arm64`
with QEMU 8.2.2 and both devices. A script is the ivshmem server and the
other peer. See the [test](../../host/minikernel/groups/ivshmem/README.md).

## Limits

* QEMU ran with software emulation. According to its source, with KVM and an
  in-kernel interrupt controller the kernel delivers the messages, and it
  does not write them to memory. Then the self-test should report 0 vectors
  and no events come. An IOMMU that remaps interrupts was not tested either.
* Revision 0 (QEMU before 2.6) is not supported. Its interrupts and its
  start differ.
* Shared memory of more than 2 GiB is refused. 16 MiB is the largest tested.
* Untested: two guests as peers, a big-endian processor, and the refusals of
  odd hardware at bind.
