# udi_vio9p

A driver for the virtio 9P transport, through which QEMU shares directories
of the host (`-fsdev`). It carries 9P messages. The file system client on top
of it belongs to the operating system.

## Sources

The code is original and uses the [virtio library](../virtio/virtio.h).

* [VIRTIO 1.2](https://docs.oasis-open.org/virtio/virtio/v1.2/virtio-v1.2.html)
  assigns device type 9 and the PCI IDs, but does not describe the device.
* The mount tag's feature bit and configuration layout are in Linux's
  `include/uapi/linux/virtio_9p.h`, which is under a BSD licence.
* QEMU's `hw/9pfs/virtio-9p-device.c` and `9p.c` (9.2) and Linux's
  `net/9p/trans_virtio.c` were read for the order of the buffers, the message
  layouts, cancelled requests, and what makes the device fail. No code was
  copied from them.

## Interface

[`v9p_gio.h`](v9p_gio.h) defines a `udi_gio` provider, version 0.9. One custom
operation sends a T-message and returns the R-message. `READ` returns the
mount tag.

Open question: a 9P transport may deserve a metalanguage of its own, with
separate buffers for the message and the reply and a way to abort a request.

## Behaviour

* Messages have up to 16 KiB. The driver lowers `msize` in `Tversion`
  accordingly, and refuses reads and writes whose count does not fit. QEMU
  stops the device when a reply has no room.
* Four requests are in the device, four wait, and the next one gets
  `UDI_STAT_BUSY`. `Tflush` has a slot of its own and overtakes the queue.
* A request without a reply for 20 seconds gets `UDI_STAT_TIMEOUT`. The
  server may still execute it. Its slot is used again once the device has
  returned it. A request that waits for a slot for 20 seconds gets the same
  status and is never sent. The driver does not reset a device that keeps
  its slots.
* Replies whose interrupt is lost are found within a second.
* Unbind returns all requests with `UDI_STAT_TERMINATED` and resets the
  device before its memory is freed.
* A client can stop the device with a message that is too short for its type,
  because the driver checks only what is listed above. Then every request
  gets `UDI_STAT_HW_PROBLEM` until the driver is bound again.

## Tests

`make check-vio9p`, `make check-vio9p-rv64` and `make check-vio9p-arm64` with
QEMU 8.2.2: `virtio-9p-pci`, `virtio-9p-pci-transitional` and
`virtio-9p-pci-non-transitional` with `-fsdev local`, security models `none`
and `mapped-file`, on the i440FX and q35 machines and both `virt` machines.
See the [test](../../host/minikernel/groups/vio9p/README.md).

## Limits

* PCI only, 1af4:1009 and 1af4:1049. The manifest has no line for
  `virtio-9p-device` on virtio-mmio, because no test host has a bus for it.
  The library's MMIO transport should do.
* No legacy PCI interface (`disable-modern=on`). INTx only.
* Mount tags of up to 128 bytes. QEMU allows 31.
* All data is copied through DMA pages.
* A bind that fails after its pages were allocated was tried by hand once, by
  a change to the driver: it freed them and the other shares worked. No test
  repeats this.
* Untested: a new bind after a device failure or with requests still in the
  device, device removal, malformed replies, other 9P dialects
  than 9P2000.L, and real hardware, which does not exist.
