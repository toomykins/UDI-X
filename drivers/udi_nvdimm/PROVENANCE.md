# udi_nvdimm

A driver for NVDIMMs in persistent memory mode, as ACPI describes them. Each
range of persistent memory becomes a disk for `udi_x_blk` (draft 0.91).

## Sources

The code is original. `nvdimm.c` follows the structure of the project's own
`udi_ramdisk` and `udi_m48t59`. The table is that of ACPI 6.5, 5.2.25 "NVDIMM
Firmware Interface Table (NFIT)". The bits of the module state and the
platform capabilities were checked against Linux 6.17's `actbl2.h`. QEMU 9.2's
`hw/acpi/nvdimm.c` and `hw/mem/nvdimm.c` were read to learn which
structures QEMU builds and what `unarmed` and `label-size` do. No QEMU or Linux
code was copied.

## Binding

An NVDIMM is memory at a physical address, and UDI 1.01 lets a driver reach
only register sets that the host publishes. So the host has to look at
the table too. It gives the device `ACPI0012` these register sets:

| Set | |
|---|---|
| 0 | The NFIT |
| 1 to 5 | The memory of the first five persistent ranges in the NFIT, in its order |

On a platform bus the device has the `compatible` attribute `ACPI0012`. A host
that shows platform devices as PCI functions uses vendor 0x5043 and device
0x0012.

**This is a convention of this driver, and no host in the tree implements it.**
The test does so for its own boot. Left for review:

* Whether a host should publish the table or only the ranges. With the table,
  the driver can check it and learn the state of the modules. With the
  ranges alone (`pmem-region` in device trees) it could not see that a module is
  not armed.
* Whether `udi_viopmem` should get its memory in the same way.

## Behaviour

* The driver checks the table's length, checksum and every structure in it. It
  refuses all of a damaged table.
* It leaves out a range that is empty, wraps around, overlaps another one, has no
  index of its own, is not made of 4 KiB pages, has 4 GiB or more, or that the
  firmware could not map.
* If the bus states the address and size of a register set
  (`plat_reg1_base`, `plat_reg1_size`), they must agree with the table. If it
  states only that of the table, the range has no register set and is left out.
  The PCI form has no such attributes, and the driver has to trust the host.
* A disk is read-only if a module behind it is not armed, or failed to save,
  restore or flush, or if the table names no module for the range.
* Blocks have 512 bytes. The driver copies by PIO, in chunks of 2 KiB and up to
  64 KiB per request. Each disk takes eight requests and answers them in order.
* A write is not atomic. A block can be half old and half new after a power
  failure, as with any persistent memory without a translation table (BTT).
* After a write has begun it is finished, also during unbind. Requests that wait
  are returned with `UDI_STAT_TERMINATED`.
* A write that fails reports no blocks as done, although some may have changed.

### Making stores durable

UDI has no service to flush a processor cache. The driver relies on PIO: the
host maps register sets uncached, so that stores do not stay in a cache. Every
write ends with `UDI_PIO_BARRIER` and `UDI_PIO_SYNC`, after which the stores have
left the processor. A platform with NVDIMMs saves what its memory controller
holds when the power fails, or it lists flush hint addresses in the table. The
driver does not use those and says so in the log. A disk thus reports
no volatile cache, and FLUSH only repeats the barrier.

In QEMU a store reaches the host's page cache at once. Nothing the guest can do
makes it more durable than that. That is what virtio-pmem is for.

## Tests

`make check-nvdimm` and `make check-nvdimm-arm64` with QEMU 8.2.2: `q35` and `pc`
on x86-64, and `virt` on AArch64. See the
[test](../../host/minikernel/groups/nvdimm/README.md). QEMU's RV64 has no `nvdimm`.

## Limits

* Label areas and namespaces are not supported. They need the `_DSM` or `_LSR`
  methods of ACPI, and thus an interpreter. The driver offers the whole range.
  Do not use it on a module whose labels divide the range. QEMU keeps the label
  area out of the range.
* No hot-plug, which also needs ACPI methods. The disks never change.
* No block windows, no health data, no list of bad blocks. A read of memory with
  an error ends with `UDI_X_BLK_STAT_MEDIUM` only if the host survives it and
  reports it as a PIO failure. Tested only with failures that the test makes up.
* No direct access. A client gets copies, not a mapping.
* Untested: real NVDIMMs, interleaved ranges, more than two modules, cached
  mappings, loss of power, and big-endian CPUs.
