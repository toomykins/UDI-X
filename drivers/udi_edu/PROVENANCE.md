# udi_edu

A driver for `edu`, the teaching device in QEMU (PCI ID 1234:11e8). It is
the worked example for a new driver with a
[drop-in test group](../../host/minikernel/groups/README.md) and exercises
register access, interrupts and DMA in both directions.

## Sources

The code is original. The register map comes from QEMU's
`docs/specs/edu.rst`. Reading `hw/misc/edu.c` in QEMU 9.2 supplied two more
facts: the DMA registers accept 32-bit writes, and a DMA range outside the
4 KiB buffer can abort QEMU. The driver checks every range before it
reaches the device. No QEMU code was copied.

## Interface

[`edu_gio.h`](edu_gio.h) defines a `udi_gio` provider. `READ` and `WRITE`
move data between the device's buffer and memory by DMA. Two custom
operations calculate a factorial and run the liveness check. They are
private to this driver, version 0.9.

Open question: UDI 1.01 leaves the meaning of custom `udi_gio` operations
to each pair of drivers. A client has to know the `gio_type` attribute,
here `edu`, and this header.

## Behaviour

* One request runs and eight wait. The next one gets `UDI_STAT_BUSY`.
* A one second timer covers each factorial and transfer. If the device has
  finished but no interrupt arrived, the request still succeeds. If the
  device is busy, the request fails with `UDI_STAT_TIMEOUT`. New ones are
  refused until the device has finished.
* Unbind returns all requests with `UDI_STAT_TERMINATED`. The device cannot
  cancel a transfer, so unbind waits for it, for about three seconds at
  most. After that the driver gives up the DMA page instead of freeing it.
* The driver refuses a device whose ID register shows another major version
  than 1.

## Tests

`make check-edu`, `make check-edu-rv64` and `make check-edu-arm64` with
QEMU 8.2.2. See the [test](../../host/minikernel/groups/edu/README.md).

## Limits

* The device needs `-device edu,dma_mask=0xffffffff`. By default QEMU gives
  it 28 address bits and drops the others. The minikernel's environment does
  not support DMA constraints below 32 bits, so the driver asks for 32. With
  a narrower mask, transfers go to the wrong address and the driver cannot
  detect it.
* Interrupts use INTx. The device also offers MSI, which the driver leaves
  off.
* Untested: a device that hangs. QEMU's never does, so neither the timeout
  with the device still busy nor the lost DMA page has run.
