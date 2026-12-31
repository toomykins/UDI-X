# udi_pvpanic

A driver for `pvpanic-pci` in QEMU (PCI ID 1b36:0011). With it a guest tells
the host that it has crashed, that a crash kernel takes over, or that it shuts
down. QEMU reports this as a QMP event and, for a crash, applies its
`-action panic=` setting.

## Sources

The code is original. The register and its bits come from QEMU's
`docs/specs/pvpanic.rst`. Reading `hw/misc/pvpanic.c` and `pvpanic-pci.c` in
QEMU 9.2 supplied three more facts: the device acts on only one event for each
write, it ignores events outside its set without a sign to the guest, and the
`events` property only changes what the register reads. No QEMU or Linux code
was copied.

## Interface

[`pvpanic_gio.h`](pvpanic_gio.h) defines a `udi_gio` provider with two custom
operations, version 0.9: read the set of events, and report one event.

Open questions:

* UDI 1.01 has no interface for this kind of device. The operations are
  private to this driver, and a client has to know the `gio_type` attribute
  `pvpanic` and this header.
* A kernel that has crashed may be unable to schedule UDI regions, but this
  request needs that. A host may want a way to write the register directly
  from its panic path. The driver offers none.

## Behaviour

* The driver refuses an event that the device does not list, because the
  device would silently drop it.
* It does not bind to a device that takes none of the three events, nor to one
  whose register reads all ones, as a missing device does.
* The device has no interrupt and does no DMA. Unbind waits for requests that
  have started. Later ones get `UDI_STAT_TERMINATED`.

## Tests

`make check-pvpanic`, `make check-pvpanic-rv64` and `make check-pvpanic-arm64`
with QEMU 8.2.2. See the [test](../../host/minikernel/groups/pvpanic/README.md).

## Limits

* The ISA device `pvpanic` (I/O port 0x505) has the same register, but is not
  supported: the manifest does not match it and no test covers it.
* QEMU 8.2 does not know the shutdown event. The write was seen to reach the
  device, but its effect in QEMU 9.1 and later is untested.
* Untested: a failing register access, and an unbind in the middle of one. The
  minikernel completes register accesses at once.
