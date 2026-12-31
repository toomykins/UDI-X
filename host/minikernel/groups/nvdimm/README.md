# nvdimm

[`udi_nvdimm`](../../../../drivers/udi_nvdimm/PROVENANCE.md) with QEMU's `nvdimm`,
whose memory is a file on the host. x86-64 and AArch64: QEMU's RV64 does not have
the device. `make check-nvdimm` boots four times:

| Variant | Machine | Modules |
|---|---|---|
| | `q35`, or `virt` | 2 MiB, and one of 1 MiB that is `unarmed`, has 128 KiB of labels and a file that QEMU opens read-only |
| `single` | `pc`, or `virt` with 32 address bits | The first |
| `bad-table` | `q35`, or `virt` with 32 address bits | The first, and one bit of the table is wrong |
| `unusable` | the same | The first, with a sound table that makes the range unusable |

## The part of the host

Neither the minikernel nor its device trees know NVDIMMs. `firmware.c` does what a
host with ACPI would do. It finds the NFIT and publishes the table and the
memory as register sets of the device `ACPI0012`:

* x86-64: SeaBIOS has put the tables into memory. The register sets go into the
  entry that `test.c` declares in the kernel's table of PC devices. That table
  has only room for 32-bit addresses, so `firmware.c` changes the entry.
* AArch64: no firmware runs, so the tables are still in fw_cfg.
  `firmware.c` completes the checksum and adds a node to the device tree before
  the kernel reads it. QEMU accepts an NVDIMM on this board only with a
  firmware image. The test gives it an empty file, and the `loader` device
  starts the kernel.

The device, its memory and the table's contents are QEMU's.

## Checks

* The table code of the driver, with tables that QEMU does not make: structures in
  another order, interleaved modules, unknown types, twelve bad ranges, every
  byte of QEMU's table wrong once, and the table cut off at every length.
* Size, serial number and state of each disk. The unarmed one is read-only and
  does not include its labels.
* All of both files is read and compared.
* Seven writes, two with FUA and one with the last block, and a flush.
  `drive.py` compares the whole file while the guest runs, and the guest reads
  everything back.
* Twenty requests that must be refused, or do nothing, with the right status.
  Afterwards nothing has changed.
* Twelve reads at once.
* Unbind just after three of five writes were sent. The file must contain those
  that were reported done and no others. All memory is returned.
* A table with a bad checksum is refused.
* `unusable`: on x86-64 the module's state says that the firmware could not map
  it. On AArch64 the table's address is not that of the register set, which only
  the platform bus tells the driver.

The device has no interrupt, so there is none to check. PIO is synchronous in
this host. A request is therefore never half done when the unbind comes, and the
driver finishes requests faster than they pile up: none of the twelve reads is ever
refused with `UDI_STAT_BUSY`, so that answer is not tested.

What QEMU cannot show: whether the driver's barrier and sync are needed. The
test passes without them.
