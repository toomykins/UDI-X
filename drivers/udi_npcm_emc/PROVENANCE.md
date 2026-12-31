# udi_npcm_emc

A network driver for the 10/100 Ethernet MAC controller (EMC) of Nuvoton's
NPCM7xx BMC chips, `nuvoton,npcm750-emc`. The NPCM750 and NPCM730 have two.

## Sources

The code is original. Its structure is that of `udi_ftgmac100` in this tree.
Hardware facts come from reading these GPL sources. No code was copied.

| Source | Facts |
|---|---|
| Nuvoton's `npcm7xx_emc.c` in OpenBMC's Linux, branch `dev-5.10` | Registers, descriptors, how a reset ends, FIFO setting, erratum 1.36 |
| `nuvoton-common-npcm7xx.dtsi` in the same tree, branch `dev-5.4` | Addresses, `compatible`, interrupt 0 is transmit and 1 receive |
| Linux 5.0 `w90p910_ether.c` | The same registers in an older chip |
| QEMU `hw/net/npcm7xx_emc.[ch]` | Reset values, which the PHY clock's divider keeps, and what the model does, checked by running QEMU 8.2.2 |

The chips' data sheet is not public and was not available.

## Interface

`udi_nic`, on the platform bus (`udi_x_platform`). Register set 0 is the EMC,
interrupt 0 its transmit and interrupt 1 its receive interrupt. The clock, the
module reset and the pins must be set up already. The EMC takes its station
address from entry 0 of its CAM, where the firmware leaves it. Without a valid
one the driver does not bind.

The driver reads one attribute of its own, which is optional:

| Attribute | Type | If absent |
|---|---|---|
| `emc_fixed_link_mbps` | 10 or 100: full duplex, no PHY is asked | the first PHY that answers is polled |

It is for boards with a switch or an NC-SI network controller at the EMC, and
for QEMU, which has no PHY there. Open question: common names for such attributes,
see `udi_fec`, which has the same one under another name.

## Behaviour

* Frames are copied. It sends up to 1514 bytes and receives up to 1514, or 1518
  with a VLAN tag. There are 32 descriptors each way.
* The driver offers 10 and 100 Mbit/s and no pause frames, and polls the link
  every 500 ms. A new speed resets the EMC, which may lose frames.
* One multicast address lets all groups pass. The chip's CAM could match a few
  exactly, but QEMU has only its entry 0.
* The driver pads short frames itself. QEMU's EMC would make them 64 bytes long
  and not 60.
* A DMA error, or a transmitter that makes no progress for three seconds with a
  link, resets the EMC. Frames on the ring are lost and counted as discarded.
* Erratum 1.36: the receiver can hang after it has run out of descriptors.
  After each such case the driver reads the diagnostic register RXFSM twice, a
  millisecond apart, and resets the EMC if both times it shows the hanging state.
* Each client starts with no filters set and the firmware's address.
* The EMC is reset and off after unbind and has the firmware's address again.

## Tests

`make check-qtest GROUP=npcm-emc` with QEMU 8.2.2, on `npcm750-evb` and
`quanta-gsj`. See the [test](../../tests/qtest/npcm-emc/README.md).

## Limits

* Not run on hardware. The FIFO setting, speed, duplex, the PHY clock and all
  waiting times have no effect in QEMU, and DMA there is always coherent: missing
  synchronization or barriers would not show.
* The PHY code has only met values that the test injects for PHY registers. What
  it writes was checked in QEMU's register trace, not with a PHY.
* Real collisions, FIFO errors and checksum errors do not occur in QEMU. The
  driver counts them, untested except for the marks in descriptors.
* Not reached by the test: a new client on a driver that stays bound, and a DMA
  error in the moment between starting the EMC and using its rings.
* NC-SI commands are not sent. A network controller that needs them does not
  pass frames.
* Not matched: older chips with this EMC, such as the W90P910 and NUC970.
* The driver swaps descriptors if the environment asks for it, but has not run
  on a big-endian CPU.
