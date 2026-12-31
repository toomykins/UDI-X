# udi_ftgmac100

A network driver for the Ethernet MACs of the Aspeed AST2400, AST2500 and
AST2600, which are builds of the Faraday FTGMAC100. On the AST2600 it also
drives the MDIO controller (QEMU's `aspeed-mmi`) in front of the PHY.

## Sources

The code is original. Hardware facts come from reading these GPL sources. No
code was copied.

| Source | Facts |
|---|---|
| Linux 6.17.7 `drivers/net/ethernet/faraday/ftgmac100.[ch]` | Registers, descriptors, the double reset, the FIFO setting, the transmit arbiter setting of the AST2600 (register TM) |
| Linux 6.17.7 `drivers/net/mdio/mdio-aspeed.c` | The MDIO controller |
| Linux 6.17.7 device trees of the three chips | Addresses, interrupts, `compatible` strings, which MDIO controller belongs to which MAC |
| QEMU `hw/net/ftgmac100.c` | What the model does, checked by running QEMU 8.2.2 |

The chips' data sheets are not public and were not available.

## Interface

`udi_nic`, on the platform bus (`udi_x_platform`). Register set 0 is the MAC and
interrupt 0 its interrupt. The clock and the reset line must be on already.
The MAC takes its station address from the registers, where the firmware
leaves it. Without a valid one the driver does not bind.

Open question: a device tree describes the AST2600's MDIO controller as a device
of its own, with the PHY below it and a reference from the MAC. The platform
bus has no way to say this. Here the environment passes the controller's
registers as register set 1 of the MAC. An MDIO metalanguage would be the
better solution.

## Behaviour

* Frames are copied. It sends up to 1514 bytes and receives up to 1514, or 1518
  with a VLAN tag. There are 32 descriptors each way. The hardware's checksums
  are not used.
* The MAC marks some short frames with a VLAN tag as runts, according to Linux.
  The driver ignores the mark from 64 bytes on.
* The driver finds the PHY by its ID, offers all speeds and no pause frames, and
  polls the link every 500 ms. A new speed resets the MAC, which may lose
  frames.
* Multicast addresses go through the MAC's hash of 64 bits, so that some other
  groups may pass, too. With more than 64 addresses all groups pass.
* A DMA error, or a transmitter that makes no progress for three seconds with a
  link, resets the MAC. Frames on the ring are lost and counted as discarded.
* Each client starts with no filters set and the firmware's address.
* The MAC is reset and off after unbind and has the firmware's address again.

## Tests

`make check-qtest GROUP=ftgmac100` with QEMU 8.2.2, on `palmetto-bmc`,
`ast2500-evb` and `ast2600-evb`. See the
[test](../../tests/qtest/ftgmac100/README.md).

## Limits

* Not run on hardware. In particular the distance of 64 bytes between
  descriptors, the burst and FIFO settings and register TM have no effect in
  QEMU, and DMA there is always coherent.
* Not reached by the test: a new client on a driver that stays bound, and a DMA
  error in the moment between starting the MAC and using its rings.
* Not matched: the MAC in other chips (`faraday,ftgmac100` alone), which mark the
  end of a ring in another way, and NC-SI, where no PHY is present.
* RGMII delays, pin multiplexing and clocks are left to the firmware. On the
  AST2600 the clock is also not changed for 10 and 100 Mbit/s.
* A PHY that is reached by its Clause 45 registers only is not found.
* The driver swaps descriptors if the environment asks for it, but has not run
  on a big-endian CPU.
