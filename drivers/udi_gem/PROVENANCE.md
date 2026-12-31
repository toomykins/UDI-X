# udi_gem

A network driver for Apple's GMAC, PCI ID 106b:0021. It is the Ethernet of the
first Power Macs with a Uni-N bridge and a Sun GEM MAC inside. QEMU has it as
`sungem`. The driver has only run on QEMU.

## Sources

The code is original. The operations, the bind and unbind steps and the client
side are taken from this project's
[`udi_ftgmac100`](../udi_ftgmac100/PROVENANCE.md).

Hardware facts come from reading these GPL sources. No code was copied.

| Source | Facts |
|---|---|
| Linux 6.17.7 `drivers/net/ethernet/sun/sungem.[ch]` | Registers, descriptors, groups of four receive descriptors, the multicast hash, values for the MAC's timing, waiting for the DMA before a reset, the bus settings and the fix bit of Apple's chips |
| QEMU `hw/net/sungem.c` | What the model does, checked by running QEMU 8.2.2 |

Sun's GEM specification was not available for this work.

## Interface

`udi_nic`, on the PCI bus, with INTx, which may be shared. The driver uses
BAR 0.

* The chip's clock must be on. On a Power Mac the bridge switches it, and the
  firmware may have left it off. The driver does not bind then.
* The station address must be in the chip's registers. Without a valid one the
  driver does not bind.

Open question: on a Power Mac the address is in the firmware's device tree
(`local-mac-address`), and the chip loses its registers with its clock. The PCI
bus mapper has no attribute for it. Until there is one, the environment has to
write the address to the chip before the bind. QEMU has it there after reset.

## Behaviour

* Frames are copied. The driver sends up to 1514 bytes and receives up to 1518,
  which leaves room for a VLAN tag. There are 32 descriptors each way. The chip's
  checksums are not used.
* The driver finds the PHY by its ID on the first management bus, always
  negotiates, offers all speeds and no pause frames, and polls the link every
  500 ms. A new speed or duplex mode resets the chip, which may lose frames.
* Multicast addresses go through the chip's hash of 256 bits, so that some other
  groups may pass, too. With more than 255 addresses all groups pass.
* A PCI error, a receive overflow, garbled receive tags, ring indices that cannot
  be right, or a transmitter without progress for three seconds with a link
  reset the chip. Frames on the ring are lost and counted as discarded. A MAC
  that does not stop within 50 ms does not keep the reset from being tried.
* After the receive ring was empty, the driver writes the receive configuration
  register again with the same value. QEMU does not go on with a kick alone.
  That this is harmless on a real chip is an assumption.
* The slot time is 512 bytes only at 1000 Mbit/s half duplex, as IEEE 802.3 has
  it. Linux sets 512 for half duplex at every speed.
* If the chip does not finish a reset at unbind, the driver does not free its
  DMA memory, as the chip may still write to it.
* After unbind the chip is reset, off, and has the firmware's address again.

## Tests

`make check-qtest GROUP=sungem` with QEMU 8.2.2 and `-device sungem` on the
`mac99` machine of `qemu-system-ppc` and `qemu-system-ppc64`. See the
[test](../../tests/qtest/sungem/README.md).

By hand, with a changed test: a chip that does not reset at unbind. The driver
unbinds and keeps its DMA memory.

## Limits

* Not run on hardware. The bus, timing, FIFO and duplex settings have no effect in
  QEMU.
* Not matched, because untested: the GMAC of later Apple bridges (106b:0024, 0032,
  004c, 0051, 006b) and Sun's own chips (108e:1101 and 108e:2bad). The last also
  has a SerDes port, which this driver does not know.
* Not reached by the test: a new client on a driver that stays bound, and an error
  in the moment between starting the chip and using its rings. Nor does it show
  that a reset waits for callbacks that still use the rings: under qtest they
  have always ended by then.
* A PHY that needs settings of its own, or a reset line of the machine, is not
  supported. Linux has such code for several PHYs in Power Macs.
* No Wake-on-LAN, pause frames, jumbo frames or checksum offload.
* The driver swaps descriptors if the environment asks for it, but has not run
  on a big-endian CPU.
