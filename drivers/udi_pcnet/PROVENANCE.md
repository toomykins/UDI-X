# udi_pcnet

A `udi_nic` driver for AMD's PCnet-PCI II (Am79C970A), which QEMU emulates as
`pcnet`, and for the PCnet-FAST III (Am79C973). Both have the PCI ID
1022:2000, as do all PCnet PCI chips.

## Sources

The code is original. Facts about the hardware come from

* AMD, *Am79C970A PCnet-PCI II*, publication 19436 rev. E;
* AMD, *Am79C973/Am79C975 PCnet-FAST III*, publication 21510 rev. E;
* `hw/net/pcnet.c` and `hw/net/pcnet-pci.c` in QEMU, read to learn where the
  model differs from the data sheets. No QEMU code was copied, and no other
  driver was used.

| File | Contents |
|---|---|
| `lance.h`, `lance.c` | Initialization block, descriptor rings, frame buffers and hash filter in the two layouts of the LANCE family |
| `pcnet.c` | PCnet registers, interrupts, link state, recovery and `udi_nic` |

`lance.c` knows no registers and no UDI channels, so a driver for an Am7990
LANCE can use it with its 16-bit layout. A big-endian host of a LANCE, such as
a SPARCstation, sees the bytes of each 16-bit word exchanged. That is not
implemented. Nor has the core run on a LANCE.

## Behaviour

* The driver uses the memory BAR with 32-bit registers and software style 2:
  32-bit descriptors, 32 for receiving and 16 for sending. It copies all
  frames. Its 25 DMA pages may be anywhere below 4 GiB.
* It reads the chip ID and refuses other chips than the two above. It also
  refuses an address PROM without a unicast address.
* Frames of 14 to 1518 bytes without FCS are sent, short ones padded with
  zeros. Received frames with an error or a wrong length, and those that need
  more than one buffer, are dropped and counted once.
* A new address, filter or mode stops the chip and starts it with new rings.
  Frames not yet sent are sent afterwards, in their order. Received frames
  that the client has no buffer for at that time are dropped and counted.
* The chip has no interrupt for its link. Once a second the driver reads the
  link state and the counter of missed frames. It restarts the chip if the
  transmitter or receiver is off, or if frames wait in the ring and none has
  left it for three seconds. The same look finds frames whose interrupt was
  lost.
* Multicast requests give the full set of addresses, starting at index
  `indicator`. A 64-bit hash selects them, so others can pass.
* On unbind, frames in the queue are dropped. The chip is stopped and reset
  before its memory is freed.

`-DPCNET_LANCE_STYLE` builds the driver with software style 0, the LANCE's
layout. Its addresses have 24 bits, and the chip takes the upper 8 bits from
the address of the initialization block. The driver refuses to bind if its
memory is not in one 16 MiB window. This build exists to test `lance.c`.

## Tests

`make check-pcnet`, `make check-pcnet-rv64` and `make check-pcnet-arm64` with
QEMU 8.2.2 and `-device pcnet`. See the
[test](../../host/minikernel/groups/pcnet/README.md).

## Limits

* Never run on hardware. The Am79C973 part follows the data sheet only: QEMU
  has no such chip. Its PHY is left to negotiate by itself, and the driver
  reports 100 Mbit/s half duplex without asking it.
* QEMU cannot produce receive errors other than oversized frames, nor
  underflow, late collisions or a stuck transmitter. That code has not run.
* QEMU releases a receive descriptor before it marks the end of the frame. The
  driver waits for the next descriptor or that mark. The group's test cannot
  provoke this moment.
* An Am79C970A on a coaxial or AUI port has no link state and is reported as
  down. Frames are sent regardless.
* No checksum offload, bus bursts, wake-up, VLAN filter or full duplex
  setting. Interrupts use INTx, the only kind the chip has.
