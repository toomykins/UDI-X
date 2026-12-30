# acpi-erst-busy

[`udi_erst`](../../../../drivers/udi_erst/PROVENANCE.md) with a device that
does not finish, on x86-64, RV64 and AArch64.

QEMU's `acpi-erst` is never busy when the guest looks. So this is a fault made
in software. [`busy.c`](busy.c) includes the unchanged driver and sits between
it and `udi_pio_trans()`. While the test asks for it, the busy bit is set in
what the driver reads after it has started an operation. All else comes from
the device.

`make check-acpi-erst-busy` has five checks:

* A write that takes 300 ms succeeds after that time, and the record is there.
* One that takes longer than a second fails with `UDI_STAT_TIMEOUT`.
* Until the device is ready again a new write is refused at once and not
  stored. Then requests succeed.
* During an operation eight requests wait and three more get `UDI_STAT_BUSY`.
* Unbind during an operation is quick, returns four requests with
  `UDI_STAT_TERMINATED` and leaves no timer behind.

[`run.sh`](run.sh) reads the count and the IDs from the store's file: the
write that timed out and the one during the unbind are there, as the device
did get them. The refused ones are not.
