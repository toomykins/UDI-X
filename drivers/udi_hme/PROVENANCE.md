# udi_hme

A `udi_nic` driver for Sun's "Happy Meal" 10/100 Ethernet (HME) as a PCI function,
108e:1001. It is part of the PCIO chip ("Cheerio", STP2003) of Ultra
workstations and of Sun's PCI cards. QEMU emulates it as `sunhme`.

## Sources

The code is original. Facts about the hardware come from

* `sunhme.h` and `sunhme.c` in Linux 6.17.7 (GPL): registers, descriptors, the order
  of the setup, which errors need a reset, and the writes that some revisions
  lose in the receive unit;
* `hw/net/sunhme.c` in QEMU, read to learn what the model does, and checked by
  running QEMU 8.2.2;
* IEEE 802.3 for the PHY's registers, the gaps and the limits.

No code was copied from them. Sun's *STP2002QFP User's Guide* was not at hand. The
control flow and the UDI side are those of this project's `udi_pcnet`.

## Behaviour

* The rings have 32 descriptors for receiving and 16 for sending. The driver
  copies all frames. Its 25 DMA pages may be anywhere below 4 GiB.
* Frames of 14 to 1518 bytes without FCS are sent, short ones padded with
  zeros. Received frames with an error or a wrong length are dropped and
  counted.
* Each frame is started by its own register write, because QEMU joins frames
  that it finds on the ring together.
* The station address is the one in the MAC's registers. If firmware has left
  none, the driver makes up a locally administered address, which differs with
  every bind. On unbind the registers get back what was in them.
* It negotiates with the internal transceiver, or with an external one if the chip
  sees it, and offers no pause frames. Once a second it reads the link state.
  Frames wait while the link is down.
* A new address, filter, duplex mode or transceiver resets the chip, as does
  every DMA error. Frames not yet sent are sent afterwards, in their order.
* The look every second also reads the error counters and finds a MAC that is
  off, frames that have not left for three seconds, and frames whose interrupt
  was lost.
* Multicast requests give the full set of addresses, starting at index
  `indicator`. A 64-bit hash selects them, so others can pass. The driver drops
  frames for other stations that the hash lets through.

## Open question

The card's real address is in the firmware's device tree (`local-mac-address`)
or, on PCI cards, in the expansion ROM. `udi_pci.h` has no register set for the
ROM, and no enumeration attribute for a station address is defined. An
environment that knows it can write it to the three address registers before the
driver binds, or a client can use `UDI_NIC_SET_CURR_MAC`.

## Tests

`make check-qtest GROUP=sunhme` with QEMU 8.2.2 and `-device sunhme,bus=pciB` on
`sun4u`, and the case `ethernet` also on `sun4v`. See the
[test](../../tests/qtest/sunhme/README.md). Of the QEMU 8.2.2 binaries only
`qemu-system-sparc64` has the device. Its third machine, `niagara`, has no PCI bus.

## Limits

* Never run on hardware. FIFO threshold, burst size, gaps, the size limits and
  the wait for the MAC to stop have no effect in QEMU.
* DMA errors, FIFO overruns, collisions, speeds below 100 Mbit/s, half duplex and
  the external transceiver were tested with injected register values only.
* A PHY that cannot negotiate is not supported. The internal transceiver is not
  isolated or switched off while an external one is in use.
* No checksum offload, wake-up or flow control. The parity error of the
  transmit DMA is ignored, as in Linux.
* The SBus version is not matched. Its registers and descriptors are big-endian.
