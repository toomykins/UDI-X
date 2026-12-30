# udi_vioserial provenance

Original UDI-X code under BSD-3-Clause.

The console driver follows [VIRTIO 1.2](https://docs.oasis-open.org/virtio/virtio/v1.2/virtio-v1.2.html)
section 5.3 for queue numbers, features and single-port operation.
It uses the shared virtio transport and follows [udi_viorng](../udi_viorng/)
and [udi_uart16550](../udi_uart16550/) for virtio and serial operations.

## Limitations

- One port. MULTIPORT, the console size and emergency write are not
  negotiated. Other ports of the device cannot be reached, and the host
  opening or closing its end is not reported.
- PCI only (1af4:1003 and 1af4:1043). There is no virtio,mmio match line.
- No line settings, modem lines, break, flow characters or RS-485.
  These requests return NOT_SUPPORTED. The capabilities and the baud range
  are 0.
- FLUSH TX cannot recall up to 16 requests the device already holds. At an
  unbind these are answered TERMINATED with their full count, and the
  device may still send them.
- DRAIN waits for the device to return its buffers. What the host does with
  the bytes after that is unknown. QEMU's virtconsole returns a buffer and
  drops its bytes when the chardev backend does not take them.
- `udi_channel_op_abort` is not acted on. Give DRAIN a timeout, or use
  FLUSH TX.
- SUSPEND and RESUME are acknowledged without any action, as in the other
  virtio drivers.
- Tested on QEMU's virtio-serial-pci with a virtconsole only. The paths for
  a removed or misbehaving device are untested.
