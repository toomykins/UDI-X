# udi_erst

A driver for `acpi-erst` in QEMU (PCI ID 1b36:0012), a store for error records
that survives a crash or a restart of the guest. The records are Common
Platform Error Records (CPER). QEMU keeps them in a file on the host.

## Sources

The code is original. The actions, their order and the status codes are those
of ACPI 6.5, 18.5 "Error Serialization", and the record header that of UEFI
2.10, appendix N. The numbers were taken from QEMU's `hw/acpi/erst.c` and
checked against Linux 6.17's `actbl1.h` and `cper.h`. QEMU's
`docs/specs/acpi_erst.rst` describes the two BARs and the file. Reading
`erst.c` in QEMU 9.2 supplied four more facts: the value 0x9C that has to
accompany the execute action, the registers take 32-bit accesses, the device's
position in its list of IDs goes back to the start after the end, and a stored
record with an impossible length makes the read
fail. No QEMU or Linux code was copied.

## Interface

[`erst_gio.h`](erst_gio.h) defines a `udi_gio` provider with five custom
operations, version 0.9: get the numbers, list the IDs, and read, write and
clear a record by its 64-bit ID.

Open questions:

* UDI 1.01 has no interface for a store of records. The operations are private
  to this driver, and a client has to know the `gio_type` attribute `erst` and
  this header.
* The main use is to save the last messages of a kernel that has crashed. Such
  a kernel may be unable to schedule UDI regions, but these requests need that.
  The driver has no way around it.

## Behaviour

* ACPI firmware describes the register accesses in the ERST table. The driver
  knows them and does not read the table, so it needs no ACPI. It does not
  support a real machine's ERST, which has other registers.
* There is no interrupt, no DMA and no reset. The driver polls every 10 ms
  while the device is busy, for a second at most. QEMU's device is ready at
  once. After a timeout, requests fail until the device is ready.
* Before each request the driver checks that the registers hold what it writes
  to them. If not, the request fails and nothing is stored.
* The driver measures the BARs, and the record size that the device states has
  to fit. It checks the length and ID of each record that it reads, and of each
  that it writes. A request with a bad header never reaches the store.
* Unbind returns all requests with `UDI_STAT_TERMINATED`. If the device has
  already started a write it finishes that one.

## Tests

With QEMU 8.2.2, on x86-64, RV64 and AArch64:

* `make check-acpi-erst`: the device with records of up to 4, 8 and 256 KiB.
  See the [test](../../host/minikernel/groups/acpi-erst/README.md).
* `make check-acpi-erst-busy`: a device that stays busy, fails or has odd
  properties, by a change to what the driver reads. QEMU's device does none of
  this. Also repeated binds, without a leak. See the
  [test](../../host/minikernel/groups/acpi-erst-busy/README.md).

## Limits

* The device's other mode, with a store in directly mapped NVRAM, is refused.
  QEMU does not have it.
* LIST fails with `UDI_STAT_HW_PROBLEM` if the store has more than 65535
  records. This is how the driver recognises a list without an end. Not tested
  with a store of that size.
* If a client writes an ID that the store has, the old record is lost while
  the new one is copied. A crash of the host at that point can lose both.
* Registers and buffer are taken to be little-endian. QEMU's registers have the
  byte order of the guest, so a big-endian guest would not work.
* The driver checks for the device at the start of a request only. If it
  disappears while a record or a list is copied, the rest may read as ones and
  the request succeed. Not tested. QEMU cannot unplug the device.
