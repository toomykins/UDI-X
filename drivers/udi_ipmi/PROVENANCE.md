# udi_ipmi

A driver for the system interfaces through which a host talks to its board
management controller (BMC): Keyboard Controller Style (KCS) and Block
Transfer (BT). It supports

* the two that QEMU offers on PCI, `pci-ipmi-kcs` and `pci-ipmi-bt`. Both are
  1234:1112 and differ in the programming interface, 1 and 2,
* the same registers at fixed ports of a PC, QEMU's `isa-ipmi-kcs` and
  `isa-ipmi-bt`.

[`udi_ssif`](../udi_ssif/PROVENANCE.md) is the driver for the third kind of
interface, on an SMBus.

## Sources

The code is original. The registers, the handshakes and the abort sequence
come from the IPMI 2.0 specification, revision 1.1, chapters 9 (KCS) and
11 (BT), and the App commands from its chapters on the BMC. Reading QEMU's
`hw/ipmi` (version 9.2: `ipmi_kcs.c`, `ipmi_bt.c`, the two PCI files and both
BMC back ends) supplied the behaviour of the device. Linux 6.17's
`ipmi_kcs_sm.c` was read for its timeouts and for boards that leave out the
last KCS byte. No QEMU or Linux code was copied.

UDI 1.01 has no binding for ISA. The driver expects such a device as a PCI
function with vendor 5043h, device 0001h and the class of a PCI interface, 0C07h
with programming interface 1 or 2. 0001h is the number in IPI0001, the ACPI ID
of an IPMI interface. This is a convention of the minikernel, where other
devices of the PC have such IDs too. Finding the ports and the interrupt in
ACPI or SMBIOS is up to the host. Registers have to follow each other without a
gap.

## Interface

[`ipmi_gio.h`](ipmi_gio.h) defines a `udi_gio` provider, version 0.9. One
custom operation sends a request to the BMC and returns the response. One
event reports the BMC's attention flag.

Open questions:

* UDI 1.01 has no interface for a BMC. The operation is private to this
  driver, and a client has to know the `gio_type` attribute `ipmi` and this
  header. A metalanguage could also carry IPMB addresses, message tags and
  events.
* Fetching queued messages and events after an attention is left to the
  client. With several clients, someone would have to own that.

## Behaviour

* One request runs and eight wait. The next one gets `UDI_STAT_BUSY`. Each
  has its own timeout, by default 5 seconds.
* The driver turns on the BMC's interrupts and restores the setting at unbind.
  KCS then takes one interrupt for each byte, BT one for each response. BT's
  own interrupt mask opens only when the handler is attached. KCS has no such
  mask, so if the firmware has left the BMC's interrupts on, the line can be
  active while the driver looks for the BMC.
* If only the timer notices progress, twice in 20 ms, the rest of the request is polled and
  the interrupts are turned on again, once. This covers a BMC that has been
  reset. Without an interrupt line, or if the BMC refuses, the driver polls.
* It looks for the attention flag once a second as well, because a BMC may
  set it without an interrupt.
* Registers that read as all ones are not believed, and an interrupt with them is
  not claimed. The request times out, and
  the driver goes on when the device is back.
* A request that fails is never repeated, as the BMC may have acted on it. The
  driver then aborts the transfer (KCS) or waits until the BMC is ready (BT).
  After a second without success it fails the waiting requests and refuses new
  ones, but keeps trying.
* At bind it asks for the device ID. A BMC that is still starting gets ten
  attempts in five seconds. If none succeeds, the driver refuses the device.
* Unbind returns all requests with `UDI_STAT_TERMINATED`. It waits two seconds
  at most for a silent BMC, and cannot restore the BMC's setting then.

## Tests

`make check-ipmi-pci` and `make check-ipmi-isa` with QEMU 8.2.2, x86-64 only:
QEMU's Arm and RISC-V programs do not have these devices. See the tests for
[PCI](../../host/minikernel/groups/ipmi-pci/README.md) and
[ISA](../../host/minikernel/groups/ipmi-isa/README.md).

## Limits

* KCS reports an attention that is already set again if another device on the
  same line interrupts. Its registers do not show whose interrupt it was.
* QEMU cannot return more than 254 bytes through BT. It cuts the length
  byte, so a longer response arrives short. A client has to ask for less.
* The driver does not send Get BT Interface Capabilities. It uses one request
  at a time and does not ask for the BMC's buffer sizes.
* Interrupts use INTx. The devices have no MSI.
* If the request that turns the interrupts on again fails, the driver polls
  until it is bound again.
* QEMU's KCS handles each byte at once. Real controllers take time for each,
  so polling there would need at least 5 ms a byte. Nothing was tested on
  hardware.
* SMIC (programming interface 0) is not supported, nor PCI IDs other than
  QEMU's. Other boards may space their registers differently.
* On an edge triggered line an attention that comes between the driver's
  reads of the KCS status and data makes no edge. The look once a second finds
  it.
* Untested: a KCS response that never ends, an interface that is still not
  idle after two restarts, and a failing register access.
