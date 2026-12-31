# udi_rocker

A driver for Rocker, the Ethernet switch that QEMU emulates (PCI ID
1b36:0006). Each front-panel port is a network interface of its own: a
`udi_nic` child, with the port's number from 0 on as its ID.

## Sources

The code is original. The register map, the rings, the messages and the
OF-DPA tables come from QEMU's `docs/specs/rocker.rst`. QEMU's
`hw/net/rocker/*.c` and `rocker_hw.h` (GPL, version 9.2) were read for facts
that the specification lacks or has wrong:

* The length of an item in a message includes its header of 8 bytes.
* A write to the low half of a 64-bit register waits for the high half.
* A new ring size sets head and tail to 0, and a ring without an address
  ignores its head.
* A reset empties the tables and disables the ports. It does not stop a port
  from learning addresses.
* The switch ignores a new MAC address for a port.
* A frame for which the receive ring has no room is lost without a trace.

`drivers/net/ethernet/rocker` in Linux 6.17 (GPL) was read for the order of
a reset. No code was copied from either. The engine for register scripts and
the handling of `udi_nic` requests follow this project's own NIC drivers.

## How it works

The switch does not forward frames between its ports. Five entries in its
tables, and two more for each port, send each frame to the CPU, and so to
the ring of the port that it came in on. Inside the switch every frame needs
a VLAN: untagged ones get 4095, which 802.1Q reserves, and lose it on the way
out. Tagged frames keep their tag.

* **No interrupts.** The switch has only MSI-X, for which UDI 1.01 has no
  service. The driver leaves MSI-X off and looks at the rings with a timer:
  each millisecond for 100 looks after the last frame, each 10 ms otherwise,
  and not at all while no port is enabled. A frame can wait 10 ms, and more
  than 63 frames within that time are too many for the ring.
* **Filters are software.** The driver compares each frame with the port's
  address, up to 32 multicast addresses, and the all-multicast and
  promiscuous modes.
* **Recovery.** A command has 2 s and a frame that the switch does not
  take also has 2 s. After that the driver resets the switch and fills its
  tables again. It does the same if the ports are not enabled as it left
  them. The reset is for the whole switch: all ports lose their link for a
  moment. So does `UDI_NIC_HW_RESET` on any port. If the switch does not come
  back, the driver tries again each second.
* **Unbind** resets the switch before it frees memory. If the switch does
  not confirm the reset within 100 ms, the memory is not freed. That is also
  so if the switch has been unplugged.
* **Memory.** A port has 64 receive and 16 transmit buffers, 164 KiB in all.
  If the switch has more than 16 ports, each has half as many.

## Tests

`make check-group GROUP=rocker`, `check-group-rv64` and `check-group-arm64`
with QEMU 8.2.2: `-device rocker` with 1, 3 and 62 ports on the machines pc,
q35 (62 ports), riscv64 virt and aarch64 virt. See the
[test](../../host/minikernel/groups/rocker/README.md).

## Limits

* Forwarding in the switch, routing, tunnels and the other tables are not
  used. UDI 1.01 has no interface for a switch, and which draft would fit is
  an open question. A bridge above the driver works on frames in memory.
* `udi_nic` has no media type for 10 Gb/s. The driver says
  `UDI_NIC_GIGETHER` and gives the real speed, 10000 Mb/s, in the statistics.
* Speed, duplex and autonegotiation cannot be set. Frames have at most 1514
  bytes, or 1518 with a tag.
* Frames that the switch loses because a ring is full are not counted: it
  does not tell.
* Untested: a switch that refuses a command or frame, a switch that
  answers but does not finish a reset, unplugging, and an IOMMU.
  There is no real hardware.
