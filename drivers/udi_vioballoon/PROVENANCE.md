# udi_vioballoon

A driver for the traditional virtio memory balloon, through which a host asks
a guest to give up memory. It moves pages and carries statistics. How much
memory the system can spare is decided by the client.

## Sources

The code is original and uses the [virtio library](../virtio/virtio.h).

* [VIRTIO 1.2](https://docs.oasis-open.org/virtio/virtio/v1.2/virtio-v1.2.html)
  section 5.5 has the queues, feature bits, configuration and statistics.
* QEMU's `hw/virtio/virtio-balloon.c` (9.2) was read to learn when it returns
  the statistics buffer, that its copy of `actual` survives a reset, and that
  it acts on each write to `actual`. No QEMU code was copied.

## Interface

[`balloon_gio.h`](balloon_gio.h) defines a `udi_gio` provider, version 0.9.
`READ` returns the target, the size of the balloon and flags. Three custom
operations inflate, deflate and send statistics. Events report a new target
and a request for statistics.

Open question: memory ballooning may deserve a metalanguage of its own. A
UDI driver can only give away memory that it allocated. An OS that wants to
choose the pages itself needs an interface that hands them over.

## Behaviour

* Every page in the balloon is a separate, page-aligned DMA allocation of
  this driver. Nothing else can be in the balloon.
* A page is neither touched nor freed from the moment its number is queued
  until the device has acknowledged its return. This holds whether or not the
  host insists on it (`MUST_TELL_HOST`).
* The balloon never grows beyond the target. It shrinks below the target only
  if the device offers `DEFLATE_ON_OOM`, and at unbind.
* `actual` is written at the end of each request, in a single 32-bit access.
  A target that changes during a request can cause one more write.
* One request runs and eight wait. The next one gets `UDI_STAT_BUSY`.
* A request that the device has finished without an interrupt completes after
  two seconds. Without an answer it gets `UDI_STAT_TIMEOUT`, and the pages
  concerned stay out of use until the device answers or is reset.
* Unbind returns all requests with `UDI_STAT_TERMINATED`, takes every page
  back through the deflate queue, reports an empty balloon and resets the
  device. If the device has failed, the reset alone ends the balloon.
* The specification wants a first statistics buffer right after the
  initialisation. The driver has no statistics of its own, so it sends the
  first buffer when the client provides some.

## Tests

`make check-virtio-balloon`, `make check-virtio-balloon-rv64` and
`make check-virtio-balloon-arm64` with QEMU 8.2.2: `virtio-balloon-pci`,
`virtio-balloon-pci-transitional` and `virtio-balloon-pci-non-transitional`,
the last one with `deflate-on-oom=on`. See the
[test](../../host/minikernel/groups/virtio-balloon/README.md).

## Limits

* PCI only, 1af4:1002 and 1af4:1045. The manifest has no line for
  virtio-mmio, because no test host has a bus for it.
* No legacy PCI interface (`disable-modern=on`). INTx only.
* The device needs three queues. One without statistics is refused.
* The device gets bus addresses as page numbers. That is right as long as
  they are guest physical addresses. The driver does not accept
  `VIRTIO_F_ACCESS_PLATFORM`, so a device behind an IOMMU refuses it.
* Page poisoning, free page hinting and free page reporting are not
  negotiated. The last two need lists of free pages from the OS.
* Pages are moved one by one, up to 128 in a request to the device. Each
  costs the environment a DMA handle, and the minikernel's heap about 8 KiB.
* When memory runs out, an environment may stop instead of failing the
  allocation, as the minikernel does. The client has to stay clear of that.
* Tried once by hand: a device whose configuration is missing or too short.
* Untested: a failed allocation, a device that needs a reset or disappears, a
  new client on a balloon that is not empty, and hosts with pages larger than
  4 KiB. The test does not measure whether QEMU gives the memory back to its
  host.
