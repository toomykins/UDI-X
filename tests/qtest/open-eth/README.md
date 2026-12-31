# open-eth

[`udi_ethoc`](../../../drivers/udi_ethoc/PROVENANCE.md) on QEMU's `open_eth`. The test
is at the other end of the wire.

    make check-qtest GROUP=open-eth

| Case | Board | Processor | Frames in |
|---|---|---|---|
| `kc705` | `kc705` | little-endian | packet memory |
| `kc705-be` | `kc705` | big-endian | packet memory |
| `or1k-sim` | `or1k-sim` | big-endian | DMA memory |
| `ml605-dma` | `ml605` | little-endian | DMA memory |

* These four compare frames of all sizes byte by byte in both directions, check
  the descriptors, count interrupts, send frames that are too long, flood the receiver and
  unbind with frames waiting. The MAC must be off afterwards and have its address.
* `kc705-nommu`, `kc705-nommu-be`, `lx60`, `lx60-nommu`, `lx200`, `lx200-nommu`, `ml605`:
  frames in both directions and unbind.
* `filter`, `filter-ram`: groups, all groups, promiscuous mode, another station
  address, requests that make no sense, reset, disable and enable, also while a reset
  runs. Unbind during an enable and during a reset.
* `link`: QEMU takes the link down and up while a frame waits. The PHY is then set to
  the other speeds and duplex modes.
* `damage`, `damage-dma`: descriptors with wrong lengths and each error.
* `recovery`: a shared interrupt line, a transmitter that stands still, a management
  bus that hangs, unbind with 32 frames on the ring.
* `refused`: registers that keep nothing, too few of them, too little packet memory, no
  interrupt, no PHY. The driver also binds with an address from firmware, with none, and
  with the smallest packet memory.
* `absent`: a board without the MAC.

`make check-qtest-faults GROUP=open-eth` changes a frame on the wire in each direction, drops
the interrupts, asks for another group, leaves a descriptor intact and leaves the link up.
Each run must fail.

The client is `netctl`, the network client with the control requests in
[`qt_nic.h`](../../../host/qtest/mapper/qt_nic.h).

What the model does not do:

* It has no collisions, checksum errors or carrier loss. The test changes what the
  driver reads.
* Speed and duplex mode have no effect.
* `ml605-dma` leaves the packet memory out of the board's description. The model takes any
  address for its frames. The FPGA of such a board may not reach RAM.
* It sends one frame each time a descriptor is written, not the whole ring.
