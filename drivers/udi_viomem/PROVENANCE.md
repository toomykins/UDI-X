# udi_viomem

A driver for the virtio memory device over virtio-PCI (PCI ID 1af4:1058,
QEMU's `virtio-mem-pci`). The device has a range of physical memory whose
blocks can be plugged and unplugged while the system runs. The driver passes
on what the host asks for and what the client decides.

## Sources

The code is original and uses the [virtio library](../virtio/virtio.h).

* [VIRTIO 1.2](https://docs.oasis-open.org/virtio/virtio/v1.2/virtio-v1.2.html)
  section 5.15 has the queue, feature bits, configuration and requests.
* QEMU's `hw/virtio/virtio-mem.c` and `virtio-mem-pci.c` (9.2) were read to
  learn when requests are refused, how far the usable part reaches beyond the
  requested size, and when plugged memory is in the address space. No QEMU
  code was copied.

## Interface

[`viomem_gio.h`](viomem_gio.h) defines a `udi_gio` provider with the
`gio_type` `memory`, version 0.9. `READ` returns the address, the block size
and the numbers of blocks. Custom operations plug, unplug and query blocks. An
event reports that the host asks for another size.

Open question: memory that comes and goes may deserve a metalanguage of its
own. Such an interface would also suit memory modules, and could hand plugged
blocks to the OS and ask for them back. Here a client has to know this
driver's header.

## Behaviour

* The driver never plugs or unplugs a block by itself. It does not know what
  the system can use, or what is in use. Its client has to follow the
  requested size.
* It does not touch the memory either. UDI gives a driver no way to map an
  address outside its register sets. The client maps the range.
* Blocks stay plugged when the driver is unbound or bound again. A reset of
  the device does not change them. The next client finds the number in the
  state, and can query blocks or unplug all of them.
* One request is in the device and eight wait. The next one gets
  `UDI_STAT_BUSY`.
* A request whose interrupt was lost completes after a second. Without an
  answer it gets `UDI_STAT_TIMEOUT` after 30 seconds. The driver then refuses
  requests until the device answers or is bound again.
* Unbind returns all requests with `UDI_STAT_TERMINATED` and resets the
  device. A request that the device already had may have taken effect.
* A block size that is no power of two, a range that is empty, not aligned or
  wraps around, and 2^32 blocks or more are refused at bind. Numbers of blocks
  beyond the range are cut to it.

## Tests

`make check-viomem` and `make check-viomem-arm64` with QEMU 8.2.2:
`virtio-mem-pci` on `q35`, `pc` and AArch64 `virt`. See the
[test](../../host/minikernel/groups/viomem/README.md). The tests need
`-m maxmem=...` for the address space.

## Limits

* No RV64 test: `qemu-system-riscv64` 8.2.2 does not have the device.
* `virtio-mem` without `-pci` is not supported. QEMU 8.2.2 accepts it on a
  virtio-MMIO slot of `virt` or `microvm`, but neither puts its memory into
  the address space nor lists it in `query-memory-devices`, even with a
  `memaddr`. So the manifest has no line for virtio-MMIO. Inside
  `virtio-mem-pci` it is the part that does the work.
* `VIRTIO_MEM_F_PERSISTENT_SUSPEND` is not in VIRTIO 1.2 and not negotiated.
* INTx only.
* At most 65535 blocks in one request, as in the device's own format.
* Untested: removal of the device, a device that asks for a reset by an
  interrupt, failed allocations, a new client on a driver that stays bound,
  and big-endian CPUs.
