# udi_viopmem

A driver for virtio persistent memory over virtio-PCI (PCI ID 1af4:105b,
QEMU's `virtio-pmem-pci`). The device is a range of physical memory that
lasts, and a queue for flush requests that make stores to it durable.

## Sources

The code is original. The device type, configuration, request and answer
come from VIRTIO 1.2, section 5.19. Linux's `drivers/nvdimm/virtio_pmem.c`
and `nd_virtio.c` and QEMU 9.2's `hw/virtio/virtio-pmem.c` and
`virtio-pmem-pci.c` were read for facts, such as which errors the device
reports. No code was copied from them. Transport and virtqueue are the
project's [`drivers/virtio`](../virtio/virtio.h).

## Interface

[`viopmem_gio.h`](viopmem_gio.h) defines a `udi_gio` provider with the
`gio_type` `pmem`, version 0.9. `GEOMETRY` returns the address and size of
the range and `FLUSH` makes earlier stores durable. A client that can map
physical memory, such as a file system with direct access, needs no more.

## The memory itself

The range is not in a BAR. The device only tells its physical address. UDI
1.01 gives a driver no way to map an address. It can only map register sets,
which the host defines. So there are two builds:

| Manifest | `READ` and `WRITE` |
|---|---|
| `udiprops.txt` | Refused with `UDI_STAT_NOT_SUPPORTED` |
| `window.txt` | Copy by PIO, from a host that publishes the range as register set 0 of the device |

**No host in this tree publishes the range.** The second build runs only in
its test, which enters the range in the kernel's PCI table as if it were
BAR 0. Do not load `window.txt` elsewhere: a driver cannot ask
whether a register set exists.

Open questions: how a host should publish such a range and tell the driver
about it, and whether the driver should then be a `udi_x_blk` provider, so
that partitions and file systems can use it. Both are left for review.

## Behaviour

* The driver holds up to eight flushes. The next one gets `UDI_STAT_BUSY`.
* The device gets one request at a time. Flushes that arrive meanwhile wait
  and share the next one. QEMU takes one request per notification, so two
  requests with one notification between them would stop the queue: a test
  that held one notification back lost every flush after it.
* While the device has a request, a timer looks at the queue every second. It
  completes a request whose interrupt was lost.
* After 30 seconds without an answer all flushes fail with
  `UDI_STAT_TIMEOUT`. The driver then refuses flushes until it is bound
  again, which resets the device. A host that needs longer for one flush
  also triggers this.
* A client that leaves gets its requests back with `UDI_STAT_TERMINATED`.
  Unbind waits for the request that the device has, or for the timeout.
* A device that asks for a reset fails all flushes with
  `UDI_STAT_HW_PROBLEM`, also until the driver is bound again.
* A range of zero bytes or one that wraps around is refused.

## Tests

QEMU 8.2.2, x86-64, `q35` and `pc`:
[`make check-viopmem`](../../host/minikernel/groups/viopmem/README.md) and
[`make check-viopmem-window`](../../host/minikernel/groups/viopmem-window/README.md).
Only the x86 builds of QEMU 8.2.2 have the device. The tests need
`-m maxmem=...` for its address space.

## Limits

* `virtio-pmem` without `-pci` is not supported. QEMU accepts it on a
  virtio-MMIO slot, for instance of `microvm`, but then gives it address 0
  and does not map its memory.
* `VIRTIO_PMEM_F_SHMEM_REGION`, a range inside a BAR, is not negotiated.
  QEMU 8.2.2 does not offer it.
* The window build refuses ranges of 4 GiB or more, because PIO offsets have
  32 bits.
* Untested: removal of the device, a device that asks for a reset through
  its configuration interrupt, impossible ranges, `UDI_STAT_BUSY` for
  copies, and big-endian CPUs.
