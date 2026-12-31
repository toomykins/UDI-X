# cxlmem

[`udi_cxlmem`](../../../../drivers/udi_cxlmem/PROVENANCE.md) with QEMU's `cxl-type3` and
`cxl-switch-mailbox-cci`, on x86-64 (`q35`) and AArch64. QEMU's RV64 does not have
them. `make check-cxlmem` boots twice.

The devices sit on the root bus, where both kernels find them. CXL does not provide
for that, and their memory cannot be reached there: the decoders are only
checked as registers. [`cxlmem-window`](../cxlmem-window/README.md) uses the memory.

## Memory devices

One device has 256 MiB of volatile and 256 MiB of persistent memory, the second
256 MiB, both with 128 KiB of labels in a file. The third has 1280 MiB and no labels.
Thirteen checks in the guest and three in [`drive.py`](drive.py):

* Capacity, labels, state and decoders of each, found by its serial number.
* The guest reads the label file that the host made. After five writes at odd offsets
  `drive.py` compares the whole file, and the guest reads it back.
* 28 bad requests are refused with the right status and change nothing. A write of no
  bytes succeeds.
* Twelve reads sent at once.
* The device's clock.
* QEMU reports one failure and eleven warnings, of which the device keeps eight. The
  guest gets an event, checks every field of the failure, then address and
  order of the warnings and the number lost, and clears them in two steps. A client that
  binds while there are records or errors gets the event too.
* QEMU reports two uncorrectable errors and a corrected one. They come back one by one,
  each with its own header log.
* Poison from the guest and from QEMU is listed from several addresses and cleared.
  The right 64 bytes of the memory file change and no others. **Their contents are
  only compared with QEMU 9 or later**, because 8.2.2 stores the wrong ones.
* Decoders: 19 impossible ranges, two ways, a skipped half, all four in use, release.
  The guest reads the registers behind the driver's back.
* The second device is erased. It refuses other work, the driver is unloaded and loaded
  meanwhile, and the event comes. Its label file is empty then, the other is not.
* Loading the driver again four times leaks nothing.
* Unbind with four reads sent and two decoders on. The decoders are off afterwards,
  and the errors are masked as before.

There is no interrupt to check. The devices only have MSI and MSI-X, and the driver
polls.

## `switch`

The mailbox of a switch with one device behind port 1 and nothing behind port 9. Four
checks: the serial number, which is that of the upstream port, the ports, the state of
each, and refusals. On x86-64 the kernel also finds the memory device behind the switch.
