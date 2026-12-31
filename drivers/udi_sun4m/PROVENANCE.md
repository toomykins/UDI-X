# udi_sun4m

A driver for the system devices of Sun's sun4m workstations: the IOMMU of the SBus, the
counters, power and reset, the LEDs and lines of auxiliary I/O, the CPU standby register
of the SPARCstation 4 and 5, and the memory controller with ECC of the larger ones.

## Sources

The code is original. The hardware facts come from

* NCR, *NCR89C105 Chip Specification*: counters, auxiliary I/O, system control,
* NetBSD's `iommureg.h`, `iommu.c`, `memeccreg.h`, `memecc.c`, `timerreg.h`, `timer_sun4m.c`,
  `auxreg.h`, `power.c` and `apc.c`, for the registers of the chips without a public
  manual, the size of the window, the order of flushes and how to unlock an ECC error,
* QEMU's `sun4m.c`, `sun4m_iommu.c`, `slavio_timer.c`, `slavio_misc.c` and `eccmemctl.c`, for
  what the models do and where the devices are.

No NetBSD, Linux or QEMU code was copied.

## Devices

Open Firmware gives these nodes a name and no `compatible`. The names here are ours, and
whoever enumerates the platform bus has to make them.

| compatible | Register sets | Interrupts |
|---|---|---|
| `sun4m-iommu` | the IOMMU | error |
| `sun4m-counter` | one for each CPU, then the system's | the same |
| `sun4m-power` | auxiliary I/O 2, system control, configuration | power failure, if there is a configuration register |
| `sun4m-auxio` | auxiliary I/O 1, on a SPARCserver 600MP the diagnostic LEDs | none |
| `sun4m-apc` | the standby register | none |
| `sun4m-eccmemctl` | the memory controller | error |

The DMA controllers in front of the LANCE (`ledma`) and the ESP (`espdma`) are not
here. Their registers belong to the drivers of those chips, as in
[`udi_lance`](../udi_lance/PROVENANCE.md).

## Interface

Each device has one `udi_gio` child. The counters, auxiliary I/O and power use the draft
operations that other drivers have. The IOMMU, memory controller and standby have their
own in [`sun4m_gio.h`](sun4m_gio.h), a draft of version 0.9.

Open questions:

* An IOMMU belongs below the DMA services of the environment. Here it is a device with MAP
  and UNMAP, and **nothing in this tree calls them** when a driver maps a buffer. A host
  for sun4m has to do that. Binding the driver replaces the PROM's table, so DMA that
  uses it has to stop first.
* Whether power should have its event in the shared header.

## Behaviour

* One thing is done at a time: a request, the coming of a client or an unbind.
* The IOMMU has a table of its own for 64 MiB. MAP checks everything before it changes
  anything. An unbind puts the PROM's table and range back.
* All counters are timers for clients. The mode register is cleared, so none
  measures user time. A stopped counter runs free. On real hardware it then interrupts
  every two seconds, says NCR, and the driver ignores that.
* A counter restarts at 1, not 0, so its limit is one tick above the period.
* The floppy controller's terminal count is in auxiliary I/O 1. The driver never sets it.
* OFF and RESET answer after a second, if the machine still runs.
* The memory controller's interrupt for corrected errors is off until the driver
  has counted one. Other settings, such as the refresh rate, stay as they are.

## Tests

With QEMU 8.2.2, `make check-qtest GROUP=sun4m`, on nine machines. See the
[test](../../tests/qtest/sun4m/README.md).

## Limits

* Never run on hardware.
* No sun4m system uses this driver, so the IOMMU has only served the test's own DMA.
* The IOMMU's fault registers follow QEMU, which reports stopped DMA in them. On hardware they
  seem to be for late writes of the CPU to the SBus, so stopped DMA may go unreported.
* NetBSD lets some cycles pass after it writes to the IOMMU of a SPARCstation 4 or 5, as the
  CPU could lose registers otherwise. The driver does nothing about that.
* NCR does not say whether a power failure that lasts interrupts again after it was
  cleared. If so, the handler runs again and again, as the detection stays on.
* QEMU's IOMMU translates whether it is enabled or not, has no TLB, and keeps only
  addresses of its table below 2 GiB. If the table is elsewhere the bind fails there.
* In QEMU a read of the IOMMU's status also takes away a power failure that shares its
  interrupt. If the IOMMU's handler runs first the event is lost.
* QEMU's memory controller never finds an error. The test pretends some.
* Not offered: diagnostic messages, modem lines, the 64-bit user counters, SBus slot
  configuration, the ECC diagnostics of the 600MP, and the APC's fan and power registers.
* Suspend and resume are accepted and do nothing.
* Not tested: failed allocations and a bus that refuses the bind.
