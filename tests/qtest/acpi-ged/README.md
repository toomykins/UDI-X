# acpi-ged

[`udi_ged`](../../../drivers/udi_ged/PROVENANCE.md) on QEMU's `acpi-ged` of x86 `microvm`, AArch64 `virt` and
LoongArch `virt`. QMP presses the button and plugs memory, and its answers and events are what the
driver is compared with.

    make check-qtest GROUP=acpi-ged

* `button-*`: each press gives one event and one interrupt. Two presses while interrupts are held
  back give one. A press from before the bind is reported, and so is one that comes
  between the driver's first look at the selector and its interrupt. When interrupts have used up the
  bridge's control blocks, the next event stays in the selector until they are back. Two events in one read
  become two, and a selector of all ones none. `button-i386` is microvm in `qemu-system-i386`.
* `slots-*`: a module is plugged in, reported to be in use, asked for and ejected. Address, size and
  node agree with `query-memory-devices`, `_OST` arrives as `ACPI_DEVICE_OST`, and
  `DEVICE_DELETED` follows the eject and not the request. Slots that are empty or do not exist read as
  zeroes and cannot be ejected. A module that stays gives an error. An unbind comes after
  six requests and overtakes six more: those are ended. `slots-virt` has two NUMA nodes and also plugs an NVDIMM.
* `power-*`: reset and power off give `RESET` with `guest-reset` and `SHUTDOWN` with `guest-shutdown`. QEMU
  pauses, and after a second the driver answers that the machine still runs. A second request is refused, and
  an unbind ends an open one.
* `writes`: from QEMU's trace, all that the driver writes to the sleep registers.
* `refused`: descriptions without a selector or an interrupt, and a selector that reads as all ones. A
  register set of unknown size is skipped.

`make check-qtest-faults GROUP=acpi-ged` leaves the button alone, plugs a larger module, reports
another status and exchanges the operations. Each run must fail.

These values are put into register reads, because the model does not produce them here: the two events in one
read, all ones, the event without a control block, the press during the bind, the module that stays, and addresses above 4 GiB. The driver finds the
device by a description in the test: no device tree has it.
