# udi_vioserial provenance

Original UDI-X code under BSD-3-Clause.

The console driver follows [VIRTIO 1.2](https://docs.oasis-open.org/virtio/virtio/v1.2/virtio-v1.2.html)
section 5.3 for queue numbers, features, control messages and operation.
It uses the shared virtio transport and follows [udi_viorng](../udi_viorng/)
and [udi_uart16550](../udi_uart16550/) for virtio and serial operations.
QEMU's `hw/char/virtio-serial-bus.c` and `virtio-console.c` (GPL) were read
to learn when the device sends which message and what it does with data for
a closed port. No code was copied.

## Ports

With `VIRTIO_CONSOLE_F_MULTIPORT` each port is a child, enumerated with:

| Attribute | Value |
|---|---|
| `identifier` | `virtio-console` for a console port, otherwise `virtio-serial` |
| `address_locator` | The port number, `0` to `7` |
| `serial_name` | The name the host gave the port, if any, cut to 63 bytes |

Ports can be plugged in and unplugged. Without the feature there is port 0,
a console.

A port that is no console has `CAP_MODEM`. DCD is the host's end: on while
the host has the port open. DTR is ours. It is on from the bind to the
unbind, and SET_MODEM can change it. While it is off QEMU delivers nothing
and the bytes stay with the sender. RTS is stored and has no effect. There is
no CTS, DSR or RI.

## Tested

QEMU 8.2.2 on x86-64, RV64 and AArch64.

* [`vioserial-ports`](../../host/minikernel/groups/vioserial-ports/README.md)
  has `virtserialport` and `virtconsole` on `virtio-serial-pci` with 31 ports,
  with 2 ports (1af4:1043, no event index) and with 1 port (no MULTIPORT).
  One boot makes QEMU stop the device (DEVICE_NEEDS_RESET).
* The older `vioserial` boot has one `virtconsole`.

## Limitations

- Ports 0 to 7. The driver answers PORT_READY 0 for any other, and QEMU
  prints "Guest failure in adding port". QEMU numbers ports from 1 by
  default. The queues of all eight are set up at the bind, before any port
  is known: 72 KiB of rings.
- The console size and emergency write are not negotiated.
- On virtio-MMIO (`virtio-serial-device`, register versions 1 and 2) one port is
  tested, by the group [`virtio-mmio-io`](../../host/minikernel/groups/virtio-mmio-io/README.md)
  and `make check-qtest GROUP=virtio-mmio`.
- No line settings, break, flow characters or RS-485, and no modem lines on
  a console port. These requests return NOT_SUPPORTED. The baud range is 0.
- While the host has a port closed, requests wait in the driver, as QEMU
  would drop them. Give DRAIN a timeout, or use FLUSH TX.
- When the host closes a port, QEMU drops what it still has for it and
  returns those buffers as if they were sent. The one it was working on is
  never returned before the next reset. The driver answers that request with
  ABORTED and does not use the buffer again. A port has 64, of which 16 are
  in use at a time. It gets slower after 48 such losses and stops sending
  after 64, until the driver is bound again.
- The device does not order its queues against each other. If the host
  closes a port and opens it again before the driver has looked, the DCD
  change can be reported after the first bytes of the new connection. A
  request that the new reader has stalled is then answered ABORTED, although
  the device still sends it.
- A name that arrives after the device has returned PORT_READY is not in
  the attributes. QEMU sends it before.
- FLUSH TX cannot recall up to 16 requests the device already holds. At an
  unbind these are answered TERMINATED with their full count, and the
  device may still send them.
- DRAIN waits for the device to return its buffers. What the host does with
  the bytes after that is unknown. QEMU's virtconsole returns a buffer and
  drops its bytes when the chardev backend does not take them.
- `udi_channel_op_abort` is not acted on.
- SUSPEND and RESUME are acknowledged without any action, as in the other
  virtio drivers.
- After a device failure the driver answers NOT_RESPONDING until it is bound
  again. It does not reset the device by itself.
- Untested: removal of the whole device, bad IDs or lengths in a used ring,
  and a port that lost all its spare buffers. Failed allocations were tried
  only by hand, with a changed driver: the port is refused and the others
  work, or the bind of a one-port device fails.

## Open question

`serial_name` is an attribute of this driver only. The draft serial
metalanguage does not define enumeration attributes, and does not say how a
port without a line reports whether its peer is there. DCD and DTR are used
here as a USB CDC-ACM device uses them.
