# udi_fwcfg

A driver for QEMU's firmware configuration device, fw_cfg. The host uses it
to pass numbered items and named files to the guest. It exists as I/O ports
(QEMU type `fw_cfg_io`, ACPI ID QEMU0002, ports 0x510 to 0x51B) and
memory-mapped (`fw_cfg_mem`, device tree `qemu,fw-cfg-mmio`). Two more devices
are files in it, and the driver serves them too:

* `vmcoreinfo`: the guest registers an ELF note for the dumps that the host makes.
* `vmgenid`: a generation ID that differs after the machine was copied or put back
  to an older state.

## Sources

The code is original. The registers, the descriptor, the directory and the file
formats come from QEMU's `docs/specs/fw_cfg.rst`, `vmcoreinfo.rst` and
`vmgenid.rst`. Reading `hw/nvram/fw_cfg.c`, `hw/misc/vmcoreinfo.c`,
`hw/acpi/vmgenid.c` and `dump/dump.c` in QEMU 9.2 supplied these facts: which
access sizes the registers take, that a skip can go past the end of an item, that
a write is done whole or not at all, that QEMU drops an incomplete note without a
sign to the guest, and that `etc/vmgenid_guid` always has the ID of the running
QEMU. No QEMU or Linux code was copied. The queue for the children is
`drivers/common/gio`.

## Interface

[`fwcfg_gio.h`](fwcfg_gio.h), version 0.9, defines up to three `udi_gio` children:
`fw_cfg` with read, write and a search by name, `vmcoreinfo` and `vmgenid`
with one operation each.

Open questions:

* UDI 1.01 has no interface for any of the three. A client has to know the
  `gio_type` attribute and this header.
* `vmcoreinfo` and `vmgenid` could be packages of their own above the `fw_cfg`
  child. The note needs memory that the device can address, which only a driver
  below a bus can get, so they are children of this one.
* The UDI bindings have no place for a device at fixed I/O ports. The IDs
  5145:0002 are a convention between the minikernel and this manifest, not PCI IDs.
  5145 is also an old vendor ID of Ensoniq, of which only device 3031 is known.
* QEMU raises an ACPI event when the generation ID changes. The driver has no
  access to that, so there is no event for the client. It has to ask.

## Behaviour

* It uses DMA if the device has it, with 32-bit addresses. Otherwise it reads the
  data register and refuses writes. It then reads no further than 16 MiB into an
  item, as it has to fetch all bytes before the wanted ones.
* Each request selects its item anew, with DMA even each block. So the kernel or
  the firmware may use the device between requests. While one runs they must not.
* After 64 blocks the driver pauses for a millisecond, so that a long read does
  not lock others out.
* There is no interrupt. QEMU finishes a DMA operation before the register write
  returns. The driver checks the control word anyway, and polls for up to a
  second. After that, or if the access that starts DMA fails, it refuses further
  requests and never frees the memory that the device may still use.
* A note is copied, and withdrawn when the driver is unloaded. The firmware's
  copy of the generation ID in guest memory is neither used nor touched.
* `vmgenid` returns the ID as of now from `etc/vmgenid_guid`. The driver does not
  write `etc/vmgenid_addr`, which belongs to the firmware.

## Tests

`make check-fwcfg` and `make check-fwcfg-fault` on x86-64, RV64 and AArch64 and
`make check-fwcfg-move` on x86-64 and AArch64, with QEMU 8.2.2. See
[`fwcfg`](../../host/minikernel/groups/fwcfg/README.md),
[`fwcfg-fault`](../../host/minikernel/groups/fwcfg-fault/README.md) and
[`fwcfg-move`](../../host/minikernel/groups/fwcfg-move/README.md).

## Limits

* QEMU is never late and its registers never fail. The polling, the timeout and
  the failures are tested with code around the driver that makes it look so.
* The boards `microvm` and `isapc` and those of other processors have the same
  device and were not tried.
* A dump for `crash` or `kdump` needs a note named VMCOREINFO with the contents
  that Linux defines. The client has to make that.
* A note must be contiguous in memory. UDI guarantees that for 4,000 bytes. For
  a longer one the driver asks all the same. The minikernel grants 64 KiB,
  although its `udi_dma_limits()` does not say so.
* Big-endian processors are untested.
