# usb-uas-faults

[`udi_uas`](../../../../drivers/udi_uas/PROVENANCE.md) with a device that
misbehaves, on x86-64, RV64 and AArch64. The driver is compiled as it is, except
that two UDI services go through `faults.c`: requests for a transfer, and
`udi_buf_read()`, through which the driver sees the device's answers. QEMU's
`usb-uas` is behind that. A command sets off a fault with its control byte. The
ordinary behaviour is in [`usb-uas`](../usb-uas/README.md), from which this group
takes the test client `pd.c` and `disks.h`.

`make check-usb-uas-faults` boots twice, with xHCI and with EHCI, and has nine
checks:

* Both disks are there: LUN 0 and a slow one, LUN 1.
* An answer with an unknown tag is ignored, and the command ends at its
  deadline. Sense data that claims 65535 bytes is cut to what came. A command
  that the device refuses fails.
* The bus driver does not take a command, the device stalls the command pipe, a
  data transfer fails, and a status transfer times out. The command fails and is
  aborted before its tag is used again. The next one works.
* The device refuses ABORT TASK. The driver resets the unit. The other
  commands of that unit end, and the other unit is not touched.
* The same if ABORT TASK has no answer.
* The device refuses LOGICAL UNIT RESET as well and is out of service: all
  commands and resets fail. It can be unplugged.
* A device with two pipes on one endpoint is refused.
* A device that claims 536870910 units has those that are in its answer.
* Unbind.

`run.sh` checks that each fault happened once, by the driver's messages, and
that there were seven aborts and three resets. After each fault data of
both disks is compared.

QEMU's device has no halted endpoints and refuses to clear one, which it reports
on its console. A real device should not refuse.
