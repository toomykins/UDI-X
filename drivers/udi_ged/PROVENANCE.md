# udi_ged

A driver for `acpi-ged`, QEMU's ACPI Generic Event Device. It stands in for the
usual ACPI hardware on these boards:

| Board | Events | Power-off and reset | Memory slots |
|---|---|---|---|
| x86 `microvm,acpi=on` | power button | yes | no |
| AArch64 `virt` with firmware and ACPI | power button, memory, NVDIMM | no, PSCI does this | with `-m slots=` |
| LoongArch `virt` | power button, memory | yes | with `-m slots=` |

## Sources

The code is original. Its frame follows `udi_pl061` and `udi_syscon_power`, by the same
authors. The hardware facts come from

* QEMU 9.2's `generic_event_device.c`, `memory_hotplug.c`, `microvm.c` and
  `virt.c` (GPL, read for facts only), and `docs/specs/acpi_mem_hotplug.rst`,
* `info mtree`, `info qtree` and the behaviour of QEMU 8.2.2,
* the ACPI specification: the Generic Event Device (5.6.9), the sleep control and
  status registers (4.8.3.7) and the numbers of `_OST` (6.3.5).

No QEMU code was copied.

## Description of the device

To ACPI every device of this kind is `ACPI0013`, with nothing but an interrupt. Where its
registers are and what they mean is in AML code of the board. So `ACPI0013` would be too wide
a match, and the driver takes the name `qemu,acpi-ged`, which is ours. A host has to
describe the device under this name: neither QEMU's device trees nor the resources in its
ACPI tables have the registers. [`udiprops.txt`](udiprops.txt) lists them.

On microvm the test kernel presents it as the PCI function 0x5043:0xAC13, as it does with other
devices of the PC at fixed addresses. The number is ours too.

## Interface

Two `udi_gio` children:

* `ged`: events and memory slots, in [`ged_gio.h`](ged_gio.h), a draft of version 0.9.
* `power`, on boards with sleep control: the operations OFF and RESET of
  [`syscon_power_gio.h`](../udi_syscon_power/syscon_power_gio.h), as in `udi_syscon_power`.

Open questions:

* Whether a power button deserves an interface. `udi_pl061` reports one as an edge on a
  pin, and this driver as an event. A system wants the same from both.
* Whether slots for memory, with insertion and removal, should have one.

## Behaviour

* Reading the event selector clears it. The driver keeps what it read until a client has
  taken it. Several presses of the button before that are one event, as in the device.
* An event from before the driver was bound is reported. The interrupt is a pulse, so the driver
  also looks at the selector when the interrupt is armed.
* A power request is answered with `UDI_STAT_NOT_RESPONDING` if the machine still runs
  after a second.
* S5 has sleep type 5, which the boards state in their ACPI tables.

## Tests

With QEMU 8.2.2:

* `make check-acpi-ged` and `make check-acpi-ged-arm64`, a guest on microvm and on Arm `virt`. See the
  [group](../../host/minikernel/groups/acpi-ged/README.md).
* `make check-qtest GROUP=acpi-ged`: all three boards. See the
  [test](../../tests/qtest/acpi-ged/README.md).

## Limits

* The device exists in emulators only.
* The driver only reports. It does not add memory to the system, read the
  tables of a new NVDIMM (`_FIT`), or find out which processor an event is about. QEMU 8.2.2
  raises no processor event, so only the event number was tested, with a value put into the
  selector.
* Sleep states other than S5 do not exist in the device.
* An event that was read and that no client has taken is lost when the driver is unbound.
* Bits 16 to 31 of the selector are taken for a sign that nothing is there. QEMU uses four.
* Not tested: a register access that fails, and a bus that refuses the bind. The test hosts
  finish a register list at once, so no unbind finds a request in work and has to wait for it.
  That was only tried once, with a copy of the driver that was slowed down.
