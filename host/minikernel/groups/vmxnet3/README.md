# vmxnet3

Two of QEMU's `vmxnet3` adapters through
[`udi_vmxnet3`](../../../../drivers/udi_vmxnet3/PROVENANCE.md), on x86-64,
RV64 and AArch64. They share an interrupt line. The first one has QEMU's user
network. The wire of the second one is a Unix socket that `drive.py` holds,
so the host compares each frame from the guest byte for byte, and the guest
each frame from the host.

`make check-vmxnet3` boots twice. The first boot has 15 checks:

* ARP and 100 ICMP echoes of 0 to 1472 bytes with the gateway, with
  interrupts.
* 40 frames of 16 to 1514 bytes to the host, in order and unchanged. Nothing
  else appears on the wire.
* 90 frames of 60 to 1514 bytes from the host.
* Filters. The host sends to the adapter's own address, another one, two
  groups and a second address, and one VLAN frame of 1518 bytes. The guest
  gets exactly the expected ones with no group, one group, 64 groups, 65
  groups (which turn on all), all groups and in promiscuous mode, and after
  each is taken back.
* A new station address is used and the old one no longer accepted. A group
  address is refused.
* Frames of 1600, 2049 and 9000 bytes are dropped and counted. The next good
  one arrives.
* 100 frames arrive while the driver gets no time. The ring keeps 63, and
  the device's counter reports the other 37.
* Link down and up, through QMP. Three frames wait for the link, and the
  driver clears the event.
* Disable and enable. A frame sent in between does not arrive. Promiscuous
  mode, requested in between, is on afterwards. The count of lost frames
  survives this and a reset.
* With INTx disabled in the PCI command register, frames still pass, by the
  driver's timer.
* A reset on request.
* The guest stops the device behind the driver's back. The driver notices
  that transmission stands still, resets it and goes on.
* The guest writes a queue error into the shared memory, then a completion
  with a wrong index. After each, the driver resets the device and goes on.
* Unbind of both adapters, with two frames in the ring of the stopped device
  and five waiting for the link. The memory is freed. Then the host brings
  the link back and sends a frame, and the device leaves the freed memory
  alone.

The launcher compares the interrupts that the two drivers claimed with those
of the line: neither may claim the other's.

In the `corrupt` boot, `drive.py` changes one bit of a frame. The guest must
report exactly that byte.

`netmap.c` adds control requests and statistics to the shared NIC mapper for
this group only.
