# acpi-ged

[`udi_ged`](../../../../drivers/udi_ged/PROVENANCE.md) on QEMU's ACPI Generic Event Device.

    make check-group GROUP=acpi-ged
    make check-group-arm64 GROUP=acpi-ged

Both boards: `drive.py` presses the power button six times with `system_powerdown`. The guest gets one event
and one interrupt for each. At the end the driver is unbound.

x86-64 uses the board `microvm,acpi=on`. QEMU runs once and starts the machine three times:

* "power off" and "reset" end the first two. The host sees the QMP events `SHUTDOWN` with
  the reason `guest-shutdown` and `RESET` with `guest-reset`. QEMU pauses at the shutdown and the host
  resets the machine. The driver's reset starts the kernel by itself.
* The last one has the power button and refused requests, and the host confirms that none of this ended the
  machine.

Arm uses `virt` with one memory slot:

* The host plugs in 128 MiB. Address, size and node that the driver reads are those in
  `query-memory-devices`.
* The guest's `_OST` report arrives as `ACPI_DEVICE_OST`.
* The host asks for the removal. The guest sees the request, ejects the module, and QEMU
  reports `DEVICE_DELETED` and has no memory device left.
* An NVDIMM gives its own event.
* The unbind comes with twelve requests on their way, and all are answered.

In the variant `silent` nobody presses the button, and the guest has to fail.

## How the boards get there

* microvm has no PCI. The device is at its fixed address, from the table in `test.c`.
* QEMU's `virt` has the device only if there is firmware. `run.sh` gives it a page of zeroes, and
  the `loader` device starts the kernel instead, at EL1 as usual.
* No device tree mentions the device. `run.sh` lets QEMU write its own, `add_node.py` adds a
  node, and QEMU passes the result to the kernel.
* RV64 `virt` does not have the device.

The kernel does not use the module's memory. The [qtest test](../../../../tests/qtest/acpi-ged/README.md) has
LoongArch, several slots, events from before the bind and errors.
