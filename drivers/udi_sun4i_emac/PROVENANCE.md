# udi_sun4i_emac

A `udi_nic` driver for the 10/100 Ethernet controller "EMAC" of the Allwinner
A10, A10s and A20, on the platform bus. Frames go through FIFOs, without DMA. It
matches `compatible` `allwinner,sun4i-a10-emac`. The EMAC of the H3 and later
chips is other hardware, for `udi_sun8i_emac`.

## Sources

The code is original. Allwinner has not published the registers, so facts about
them come from other drivers:

* `if_emac.c` and `if_emacreg.h` in FreeBSD (BSD licence);
* `sun4i-emac.c`, `sun4i-emac.h` and `mdio-sun4i.c` in Linux, the binding
  `allwinner,sun4i-a10-emac`, and the device tree of the A10 for the interrupt;
* `sunxi_emac.c` in U-Boot;
* `hw/net/allwinner_emac.c` in QEMU, read to learn where the model differs.

No code of these was copied. The state machine, the client side and the management
code follow this project's own `udi_lan9118`.

The MAC looks like the one in NXP's LPC17xx. This is an observation, not a source:
no value was taken from its manual.

## Attributes

| Attribute | Meaning |
|---|---|
| `sun4i_emac_mac_address` | ARRAY8, 6 bytes: the station address. If absent, the one that firmware has left in the MAC. Without either the driver does not bind |
| `sun4i_emac_phy_addr` | UBIT32: the PHY on the management bus. If absent, the first one that answers |

Both are this driver's own. Common names for such attributes are an open question,
as every NIC driver here has its own.

## Behaviour

* Every start of the MAC begins with a reset and ends any error. It happens after a
  frame in the receive FIFO that does not begin where it should or is longer
  than 2048 bytes with FCS, if someone has switched the MAC off, if the
  management port hangs, or if no frame has been sent for three seconds.
* Frames whose end was not seen are sent again after that, in order, so one may
  arrive twice. An aborted one is not.
* The preprocessing of an interrupt switches all of them off. The driver switches
  them on after it has emptied the receive FIFO.
* Frames for which the client has no buffer stay in the FIFO.
* The EMAC receives all multicasts, as with Linux. The driver compares them with up
  to 16 addresses and with more of them passes all. FreeBSD uses a hash of the
  EMAC, but nobody has described it. The driver also compares the station address.
* Frames wait while the link is down. The link is polled once a second.
* At unbind the MAC is in reset and has its first address.

## Limits

* It has not run on hardware.
* The EMAC's clock, its pins, the PHY's supply and the SRAM block that serves as
  its FIFO (`allwinner,sram` in the device tree) are left to firmware.
* Linux describes the management port as a device of its own, `sun4i-a10-mdio`. This
  driver uses it directly, so nothing else may.
* To write a PHY register, the other drivers also give the read command, before or
  after it. This one does not, and has only been tried on QEMU.
* It is not known whether an aborted frame also reports its end. The driver
  handles both, the second only after three seconds.
* Lost frames and collisions are not counted, as no register for them is known.
* No DMA, pause frames of its own, checksum offload, wake-up or power saving.

## Tests

`make check-qtest GROUP=sun4i-emac` with QEMU 8.2.2, device `allwinner-emac` on
`cubieboard` (A10) and `bpim2u`. QEMU gives the R40 of the second this EMAC. Linux has no
such node for it, so this says nothing about an R40. The
[test](../../tests/qtest/sun4i-emac/README.md) says what the model leaves out.
