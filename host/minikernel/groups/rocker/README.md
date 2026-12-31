# rocker

Tests [`udi_rocker`](../../../../drivers/udi_rocker/PROVENANCE.md) on x86_64,
RISC-V and AArch64:

    make check-group GROUP=rocker
    make check-group-rv64 GROUP=rocker
    make check-group-arm64 GROUP=rocker

QEMU has two switches. The first has three ports: a and b end in Unix sockets
that [`drive.py`](drive.py) holds, the third in QEMU's user network. The only
port of the second switch is c, also a socket. `drive.py` makes and compares
every byte of the frames on the wires, checks that nothing else comes out of
them, and asks QEMU for the state of the ports and the number of table entries.

| Check | What it shows |
|---|---|
| Gateway | ARP and 100 ICMP echoes of up to 1472 bytes, answered by QEMU |
| Transmit, receive | 60 and 200 frames of 16 to 1514 bytes, more than the rings hold |
| Ports | Frames and broadcasts at three ports at once stay apart |
| Filters | Own address, 1, 32 and 33 multicast groups, all groups, promiscuous |
| Tags | VLAN tags 0, 1 with priority 7 and 4094 arrive as they were sent |
| Address | Another MAC address, and a multicast address refused |
| Large frames | 1519, 2049 and 9000 bytes: dropped and counted. 1518 with a tag passes |
| Overrun | 100 frames while the driver does not run: 63 arrive, the port goes on |
| Link | One port's cable out and in, with frames waiting. 24 changes while the event ring takes 15 |
| Disable | One port off and on, the other goes on |
| Reset | By request |
| Faults | A transmit ring taken away, the switch reset behind the driver's back, registers out of reach for some seconds. All ports work again each time |
| Load | The driver refuses one or both switches while their registers are elsewhere, gives all memory back, then loads and works |
| Unbind | With five frames waiting. The rings and tables are empty, the memory is free, and the other switch works |
| Unbind without registers | The switch goes on, so the driver keeps the memory that it writes to |

There are two more boots:

* `corrupt`: `drive.py` changes a byte of one frame, and the guest has to
  fail with the number of the frame and the byte.
* `wide`: 62 ports, the most that the switch can have, on q35 for x86_64. All
  get a link. Frames go through ports 1, 32 and 62, which use both halves of
  the 64-bit port registers. Port 33 has QEMU's user network. The others are in
  pairs on QEMU hubs: each one sends a frame to its neighbour and gets one.

The switch has no INTx interrupt, so there is none to count.

[`netmap.c`](netmap.c) adds control requests, statistics and loading to the
NIC mapper of the minikernel. It is built for this group only, with room for
64 interfaces.
