# udi_pcmisc

A driver for three PC devices that have a single I/O port each:

| Device | Port | |
|---|---|---|
| Debug console | 0xE9 by default | of Bochs and QEMU (`isa-debugcon`): each byte written goes to the host |
| Debug exit | 0x501 by default | of QEMU (`isa-debug-exit`): a write ends QEMU with an exit status |
| System control port A | 0x92 | address line 20 and fast reset, since the IBM PS/2 |

## Sources

The code is original. These supplied facts, and no code was copied from them:

* QEMU 9.2 `hw/char/debugcon.c`, `hw/misc/debugexit.c` and `hw/i386/port92.c`.
  The first two devices have no other description.
* Intel, "82420 PCIset ISA and EISA Bridges", March 1993, 3.5.3 and 4.5.3: port
  0x92 of the 82374EB and the 82378IB. Bit 0 resets the CPU when it changes from
  0 to 1, bit 1 lets address line 20 through, bit 3 locks a password, and bits 6
  and 7 are the disk light. A chip set may have to be told to decode the port,
  which is for the firmware or the host to do.

## Interface

[`pcmisc_gio.h`](pcmisc_gio.h) defines the `udi_gio` children, version 0.9:

| `gio_type` | Device | Operations |
|---|---|---|
| `debugcon` | debug console | `WRITE` |
| `power` | debug exit | `OFF` and `FAIL` of [`udi_syscon_power`](../udi_syscon_power/syscon_power_gio.h) |
| `power` | port A | `RESET` of the same interface |
| `a20` | port A | enable, status |

Open questions:

* UDI 1.01 leaves the meaning of custom `udi_gio` operations to each pair of
  drivers. A debug console could also be a draft serial port, but it has no
  line settings, no input and no flow control.
* None of the devices has a PCI function or a PnP ID. The host presents them as
  PCI functions with vendor 0x5043 and the numbers 0xDEB0, 0xDEB1 and 0x0092,
  which are our own. Register set 0 is the port. The
  [drop-in groups](../../host/minikernel/groups/README.md) do that.

## Behaviour

* A bind reads the port and writes nothing. The console must read as 0xE9, the
  exit device as 0, and port A as anything but 0xFF, which is what a port reads as
  if nothing is there.
* The console gets 512 bytes at a time with a pause of a millisecond, so that
  other requests and an unbind get their turn.
* After a request to end the machine the driver waits for a second. If it still
  runs, the answer is `UDI_STAT_NOT_RESPONDING`.
* The driver keeps the bits of port A that it does not know. It reads and writes
  the port within one trans list.
* Nothing closes the A20 gate. That would take away the memory in which the
  caller runs.

## Tests

QEMU 8.2.2, x86-64: [`make check-pcmisc`](../../host/minikernel/groups/pcmisc/README.md)
with two `isa-debugcon`, `isa-debug-exit`, and port 0x92 of the machines `pc` and
`q35`.

## Limits

* No real hardware was used.
* In the tests, address line 20 was open already when the driver opened its
  gate, as no code of the kernel can run otherwise. The test sees the port's bit
  change, and that this bit of QEMU's port moves the line.
* The exit device's size (`iosize`) does not matter, as the driver writes one
  byte. The device can never give exit status 0.
* The console port of a host with another `readback` value is refused.
* No test covers a port that could not be mapped or a failed transaction.
