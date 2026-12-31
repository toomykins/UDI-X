# udi_cxlmem

A driver for CXL memory expanders (type 3 devices) and for the mailbox through
which a CXL switch is managed. It reads and writes the label storage area,
reports events and errors, handles poison, erases the device, and sets the
decoders that give the memory a place in the host's address space.

| PCI ID | Device |
|---|---|
| 8086:0d93 | QEMU's `cxl-type3` |
| 19e5:a123 | QEMU's `cxl-switch-mailbox-cci`, an ID that only emulation uses |

The class code (0x050210 or 0x0c0b00) decides which of the two it is. The driver
uses nothing specific to QEMU, but only these two IDs have been tested.

## Sources

The code is original. Registers, commands and their order come from the CXL
specification, whose 3.1 section numbers are in `cxl_reg.h` and `cxlmem_gio.h`.
They were taken from the comments in QEMU 9.2's `hw/cxl`, `hw/mem/cxl_type3.c` and
`include/hw/cxl`, which were read to learn what the device model does, and in
Linux 6.17.7's `drivers/cxl`, read for facts such as the timeout of the mailbox. The
specification itself was not at hand. No QEMU or Linux code was copied.

## Interface

[`cxlmem_gio.h`](cxlmem_gio.h) defines a `udi_gio` provider, version 0.9, with the
`gio_type` `cxlmem` or `cxlswitch`. `READ` and `WRITE` copy labels. **This is a
draft.** Left for review:

* The memory itself is not behind this interface. `MAP` makes the device answer for
  a range of host addresses. The host bridge and the switches in between have to
  send that range to it, and somebody has to give the memory to the kernel. Both
  are the platform's work. UDI 1.01 has nothing for it, and nothing in this tree does
  it. The test sets the other decoders itself.
* For the same reason there is no `udi_x_blk` child. The driver could only copy by
  PIO through a register set that no host publishes, as with
  [`udi_viopmem`](../udi_viopmem/PROVENANCE.md).
* Whether custom `udi_gio` operations are right for management commands.

## What the host must offer

* Extended configuration space: `udi_pio_map()` of 4096 bytes of
  `UDI_PCI_CONFIG_SPACE`. The driver finds everything through it. If it reads as
  all ones, the driver refuses the device.
* PIO of 8 bytes as one access. The mailbox's command register needs it.

Both were added to the minikernel for this driver. The other hosts in this tree have
not been tried.

## Behaviour

* One request is served and eight wait. The next gets `UDI_STAT_BUSY`.
* A command has two seconds. After `UDI_STAT_TIMEOUT` the device may still have it.
  Requests then get `UDI_STAT_BUSY` until the device gives the doorbell back.
* The devices interrupt with MSI and MSI-X only, which UDI 1.01 cannot bind. While a
  client is bound, the driver looks once a second for events, errors and the end of
  a background command.
* Lengths from the device are checked before use. Capabilities that point outside
  their register block are ignored.
* Capacity is counted in units of 256 MiB, as the hardware does.
* The driver unmasks the errors in the RAS registers, and restores the masks when it
  leaves.
* Decoders that are on when the driver binds belong to the firmware and stay. If
  CXL.mem is on without decoders, the firmware uses the range registers of the DVSEC.
  Then `MAP` and `SANITIZE` are refused. The client's decoders are switched off when it leaves, and also if setting one fails half way.
* `SANITIZE` cannot be stopped and outlives the driver. The next bind finds it running.
* Unbind waits for the command that the device has, for two seconds at most.
* The device's clock is not set, as UDI has no time of day. A client can do it.

## Tests

With QEMU 8.2.2, on x86-64 and AArch64 but for the second. QEMU's RV64 has no CXL
devices.

| | |
|---|---|
| [`cxlmem`](../../host/minikernel/groups/cxlmem/README.md) | All operations, on three memory devices and a switch |
| [`cxlmem-window`](../../host/minikernel/groups/cxlmem-window/README.md) | Loads and stores to mapped memory, interleaved and behind a switch. x86-64 |
| [`cxlmem-faults`](../../host/minikernel/groups/cxlmem-faults/README.md) | Delays and failures that QEMU's device does not have |

Three faults of QEMU show in these tests:

* `Clear Poison` in 8.2.2 writes 64 bytes of QEMU's own stack to the memory and not the
  data. Version 9.2 has it right. The test can therefore not compare the contents
  of the memory. It compares what the driver puts into the mailbox.
* An injected error with a header log overwrites the first two decoder registers. The
  test injects what is there already.
* The flag for more event records is set although all of them were returned.

## Limits

* Not supported: firmware update, security (passphrases, secure erase), partitioning,
  dynamic capacity, media scans, features, logs, CDAT through DOE, interleaving of 3,
  6, 12 or 16 devices, and tunnelled commands and port control through a switch.
* Locks are respected, not set. If the firmware has locked CXL.mem in the off
  position, `MAP` fails.
* A list that the device itself splits (its flag for more) is passed on as it is. The
  driver does not ask for the rest.
* Untested: real devices, real firmware (`cxlmem-window` sets the registers in its
  place), a device that takes long to become ready, a component without RAS or
  decoder registers, a partitioned device, 8 ways, and big-endian CPUs.
