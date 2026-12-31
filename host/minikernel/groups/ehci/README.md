# ehci

EHCI controllers through [`udi_ehci`](../../../../drivers/udi_ehci/PROVENANCE.md),
without and with UHCI companions, on x86-64, RV64 and AArch64. The checks of
the USB devices are those of [`uhci`](../uhci/README.md).

`make check-ehci` boots three times. The plain boot has QEMU's `usb-ehci` and an
`ich9-usb-ehci2`, both without companions, and high-speed devices only. Its 9
checks are:

* Both controllers are bound, with a disk behind each.
* For each: all sectors match, with interrupts. With INTx off for this
  controller alone, commands still end and no interrupt comes.
* Parallel reads, writes compared by the host, and input reports.
* A disk removed during a read, and a new one in another port.
* A controller stopped behind the driver's back.
* Both unbound, one during a read. The registers show halted controllers with
  the ports given back. An interrupt provoked afterwards is not taken.

The `ich9` boot has the complete USB of an ICH9: two EHCIs with six ports, each
with three UHCI companions, in the functions of the real chipset. On x86-64 this
is the `q35` board, whose own `usb=on` makes the first half, and
SeaBIOS has already used the controllers. There are 17 checks:

* Eight controllers, and a disk behind each. Six disks sit behind
  full-speed hubs, which the EHCI driver has to hand to the companions.
* The checks per controller as above, for all eight.
* The port registers show high-speed ports with the EHCIs and full-speed ports
  with the UHCIs.
* Parallel reads, writes and input with full-speed keyboard and mouse.
* One port gets a full-speed network interface, a high-speed disk and the
  network interface again. It goes to the companion, the EHCI and back, and
  each device works.
* The first EHCI is stopped behind the driver's back. Then both are unbound.
  The companions go on in both cases.
* The companions are unbound and stopped.

The `badimage` boot shows that the comparison can fail. One byte of a disk is
wrong and the guest must report exactly that byte. With the interrupt detach
removed from the driver the group failed as well.
