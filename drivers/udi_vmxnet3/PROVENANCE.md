# udi_vmxnet3

A `udi_nic` driver for VMware's vmxnet3 paravirtual network adapter
(PCI ID 15ad:07b0), revision 1 of its interface.

## Sources

The code is original. VMware publishes no manual for the device. The
interface was taken as facts from

* OpenBSD's `if_vmx.c` and `if_vmxreg.h` (ISC licence, version 1.97), for
  the registers, the shared structures and the order of the start;
* QEMU 9.2's `hw/net/vmxnet3.c` and `vmxnet3.h` (GPL), for the same and for
  what the emulation does with them.

No code was copied from either. `vmxnet3_hw.h` has its own names and gives
the structures as byte offsets.

## Behaviour

* One transmit and one receive queue, with 32 and 64 descriptors and a 2 KiB
  buffer for each. Frames are copied. One adapter uses 200 KiB of DMA memory
  below 4 GiB.
* INTx only. The interrupt may be shared. A timer looks at the rings twice a
  second, so a lost interrupt delays frames but does not stop them.
* Frames of 14 to 1514 bytes are sent and frames of up to 1518 bytes
  received, which leaves room for a VLAN tag. All VLANs pass, with their tag.
* Promiscuous mode, all multicast, up to 64 multicast addresses and another
  station address. A longer multicast list turns on all multicast.
* Frames wait in the driver while the link is down.
* The driver resets the adapter and starts it again after a queue error, a
  completion that names a descriptor the device does not have, or three
  seconds without transmit progress. Frames in the transmit ring are lost
  and counted. A start that fails is tried again every five seconds.
* A device that does not offer revision 1 is refused.

## Tests

`make check-vmxnet3`, `make check-vmxnet3-rv64` and `make check-vmxnet3-arm64`
with QEMU 8.2.2, `-device vmxnet3` with its default properties. See the
[test](../../host/minikernel/groups/vmxnet3/README.md).

## Limits

* No MSI or MSI-X, checksum or segmentation offload, jumbo frames, receive
  side scaling, wake on LAN, or features of later revisions.
* QEMU finishes a transmission inside the doorbell write, so the ring never
  fills up there. It never reports a queue error. The test writes one, and a
  bad completion, into the shared memory instead.
* QEMU never asks for the receive doorbell (`RQ_USE_PROD`) and always masks
  the interrupt automatically. The code for the other cases has not run.
* The test has no failed bind and no failed activation. Both were provoked
  once by temporary changes to the driver: a refused interrupt, a missing
  revision and failed DMA memory ended in a clean unbind, and an activation
  that QEMU refused succeeded five seconds later.
* No VMware product has been tried. This driver has only met QEMU.
* While the link state changes, QEMU writes an event to the shared area even
  if the device is stopped. The driver therefore leaves the area known to
  the device until unbind.
