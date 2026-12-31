# acpi-erst-busy

[`udi_erst`](../../../../drivers/udi_erst/PROVENANCE.md) with a device that
does not finish or does not work, on x86-64, RV64 and AArch64.

QEMU's `acpi-erst` is never busy when the guest looks, and has no faults to
switch on. So these are faults made in software. [`busy.c`](busy.c) includes
the unchanged driver and sits between it and the environment. While the test
asks for it, the busy bit is set in what the driver reads after it has started
an operation. [`fault.h`](fault.h) lists the other changes. All else comes from
the device.

`make check-acpi-erst-busy` has eight checks:

* A write that takes 300 ms succeeds after that time, and the record is there.
* One that takes longer than a second fails with `UDI_STAT_TIMEOUT`.
* Until the device is ready again a new write is refused at once and not
  stored. Then requests succeed.
* During an operation eight requests wait and three more get `UDI_STAT_BUSY`.
* Twelve requests fail with the right status: the register access fails at each
  step, the status is a failure or all ones, a stored record states a length
  that is too short or too long, the list has no end or an ID 0. A request
  after each of them works. A write that fails halfway is not stored.
* The bind is refused with each of 15 faults: no bus, no mapping, failed
  accesses, odd BARs, record sizes and registers, a store in NVRAM. The driver
  is loaded three times with each, and the last refusal must not leave more
  heap in use than the one before. `run.sh` counts the reasons.
* Then the driver binds again three times, with the same heap in use.
* Unbind during an operation is quick, returns four requests with
  `UDI_STAT_TERMINATED` and leaves no timer behind.

[`run.sh`](run.sh) reads the count and the IDs from the store's file: the
write that timed out and the one during the unbind are there, as the device
did get them. The refused ones are not.
