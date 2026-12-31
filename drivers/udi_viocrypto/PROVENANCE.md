# udi_viocrypto

A driver for the virtio crypto device (PCI ID 1af4:1054). It encrypts and
decrypts with AES-CBC in sessions.

## Sources

Original UDI-X code under BSD-3-Clause, on the shared virtio transport in
`drivers/virtio`. The requests follow
[VIRTIO 1.2](https://docs.oasis-open.org/virtio/virtio/v1.2/virtio-v1.2.html)
section 5.9, in the format without `VIRTIO_CRYPTO_F_REVISION_1`. QEMU
(`hw/virtio/virtio-crypto.c`, `backends/cryptodev*.c` of a 9.2.50 tree, GPL and
LGPL) was read for the behaviour listed below. No code was taken from it.

## Interface

[`viocrypto_gio.h`](viocrypto_gio.h) defines a `udi_gio` provider with four
custom operations: information, open a session, close it, and run a session's
cipher over an IV and up to 16 KiB of whole blocks. They are private to this
driver, version 0.9.

Open question: UDI has no metalanguage for ciphers. A client has to know the
`gio_type` attribute, here `crypto`, and this header. Another crypto device
would need the same operations, which is an argument for a common interface.

## Behaviour

* Four cipher requests are in the device at once and eight wait. Session
  requests have a queue of their own. A request too many gets `UDI_STAT_BUSY`.
* Data is copied through the driver's DMA pages, which are cleared after use,
  as are keys.
* A request that has no answer after 5 seconds fails with `UDI_STAT_TIMEOUT`.
  Its DMA pages stay reserved until the device answers. Then they are used
  again. If all are reserved, new requests get `UDI_STAT_NOT_RESPONDING`.
* A timer looks for answers twice a second in case an interrupt got lost.
* The client's unbind returns all requests with `UDI_STAT_TERMINATED`. The
  driver's unbind lets the device finish and closes the sessions, for up to
  8 seconds. Then it resets the device. DMA pages that the device still has are
  given up, not freed.
* After `DEVICE_NEEDS_RESET` or a bad descriptor number, all requests fail with
  `UDI_STAT_HW_PROBLEM` until the driver is unbound.

## QEMU 8.2.2

* The built-in backend announces the services cipher, hash and MAC, but it
  implements only the cipher service. Of the ciphers it announces AES-CBC. The
  driver uses nothing else.
* The tested build (Debian 1:8.2.2+ds-0ubuntu1.17) offers no akcipher service
  (RSA). QEMU's built-in backend has it only in builds with nettle or libgcrypt.
  VIRTIO 1.2 does not describe it. The driver does not support it.
* A device reset neither closes sessions nor stops requests that the backend's
  throttle holds back. Their results are written to memory after the reset. That
  is why the driver closes sessions itself and gives up pages. According to the
  source, such an answer would also go into the queue of a driver that has bound
  to the device again. The new driver could take it for an answer to a request
  of its own. This was not tried.

## Limits

* AES-CBC with keys of 128, 192 and 256 bits, no padding. No hash, MAC, AEAD,
  chained or stateless requests.
* Devices with one data queue. Others are refused, because their control queue
  has another number. So are devices whose data queue has fewer than 64 entries.
* On PCI, INTx only. `virtio-crypto-device` on virtio-MMIO is tested without a
  guest only, by `make check-qtest GROUP=virtio-mmio`.

## Tested

QEMU 8.2.2, `virtio-crypto-pci` with `cryptodev-backend-builtin`, on x86-64,
RV64 and AArch64. See
[the test](../../host/minikernel/groups/virtio-crypto/README.md).

Untested: other backends and devices, a device that is not ready or changes its
status, a control request that times out, a smaller `max_size`, removal of the
device, failed allocations and big-endian hosts. The refusal of a small queue was
seen only with a driver changed to ask for one. An error status from the device
was seen only with a driver changed for the purpose, as the driver refuses
beforehand what QEMU would.
