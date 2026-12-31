# virtio transport

The PCI and MMIO transports and the split virtqueue library that every
`udi_vio*` driver compiles in. This page also covers `udi_vioblk`,
`udi_vionet` and `udi_viorng`, which have no notes of their own.

## Sources

Original code, written from
[VIRTIO 1.2](https://docs.oasis-open.org/virtio/virtio/v1.2/virtio-v1.2.html):
sections 2.7 (split virtqueues), 3.1.1 (initialization), 4.1 (PCI), 4.2
(MMIO), 5.1, 5.2 and 5.4 (network, block, entropy). QEMU's
`hw/virtio/virtio-pci.c` and `virtio-rng.c` were read to learn which IDs,
revisions and slots its device types have and when a request for entropy waits.
No QEMU code was copied.

## PCI devices

| QEMU type | IDs | Result |
|---|---|---|
| `virtio-*-pci-transitional` | 1af4:1000 to 1005 | driven through the modern capabilities |
| `virtio-*-pci-non-transitional` | 1af4:1040 + type | the same |
| `virtio-*-pci` | the first on a conventional or root bus, the second in a PCIe slot | the same |
| `virtio-*-pci,disable-modern=on` | 1af4:1000 to 1005 | refused with `UDI_STAT_NOT_SUPPORTED` |

`make check-virtio-transitional` (also `-rv64` and `-arm64`) and
`make check-virtio-pcie` test all of these but the plain types with block,
network, entropy, SCSI and console devices on QEMU 8.2.2. The plain types
have the [older groups](../../host/minikernel/README.md).

## Limits

* No legacy PCI interface (section 4.1.4.10). It needs rings of the size the
  device dictates, contiguous over several pages. The library's rings fit
  into one page. Legacy MMIO works on little-endian CPUs. QEMU's big-endian
  boards have register version 2, and `make check-qtest GROUP=virtio-mmio`
  runs the drivers on two of them. The specification defines the GPU, input and
  crypto devices for modern transports only. With register version 1 their
  drivers do what QEMU 8.2.2 does: the same little-endian structures.
* INTx only, no MSI-X. No packed rings, indirect descriptors or
  `VIRTIO_F_ACCESS_PLATFORM`.
* `udi_viorng` answers a read that waits in the device with
  `UDI_STAT_TERMINATED` when its client unbinds. If another client binds
  before the device is reset, its reads wait for the old request to finish.
  That second bind is untested.
* A device that sets `DEVICE_NEEDS_RESET` or breaks the queue rules is not
  reset by its driver. The three drivers above, `udi_vioscsi` and
  `udi_vioserial` fail what they have and all that follows until they are
  bound again.
* Untested on PCI: device removal. Tested with one kind of queue error only:
  a used entry for a request that was never sent.
