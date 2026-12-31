# drivers/udi_etsec: provenance

| File | Origin | Licence |
|---|---|---|
| `etsec.c` | new; NIC interface, bind and unbind, and the flows of the data path are adapted from this project's [`udi_fec`](../udi_fec/PROVENANCE.md) | BSD 3-clause |
| `etsec_hw.h`, `udiprops.txt`, `PROVENANCE.md` | new | BSD 3-clause |

## Where the hardware facts come from

* Linux 6.17.7 `drivers/net/ethernet/freescale/gianfar.c`, `gianfar.h` and
  `fsl_pq_mdio.c`: registers, descriptors, the order of start and stop, the hash,
  errata eTSEC 74 and A-002.
* QEMU `hw/net/fsl_etsec/` and `hw/ppc/e500.c`: what the model does, and the
  device tree that the `ppce500` machine makes for it.

These GPL and MIT sources were read for facts, not copied. The reference manuals
(MPC8544E, P1020) need a login at NXP and could not be downloaded, so nothing here
has been compared with them.

## Attributes of the node

A device tree has the registers and interrupts in the `queue-group` below
the node `fsl,etsec2`. The platform bus must offer them as register set 0 and
interrupts 0 to 2 (sending, receiving, errors) of one device. The driver uses
the first group only. Besides, it reads these attributes. They are its own.

| Attribute | Type | Meaning |
|---|---|---|
| `etsec_mac_address` | 6 bytes | Without it the driver takes the address that firmware left in the MAC, or else makes a local one |
| `etsec_phy_addr` | number | The PHY, on the management bus of this same controller |
| `etsec_fixed_link_mbps` | 10, 100 or 1000 | Full duplex, no PHY is asked. It goes before `etsec_phy_addr` |

One of the last two is required, as in Linux.

Open question: boards have the PHYs of all controllers on the management bus of
the first, or on one with a node of its own. UDI-X has no interface between two
drivers for that. Such a controller needs `etsec_fixed_link_mbps`, and does not
see its link go down. Common names for these attributes are open as well.

With `etsec_phy_addr` the driver expects the management registers at 0x520 of
register set 0, where QEMU has them. Linux's device trees for `fsl,etsec2` chips
name another block for them (0x24000, with the queue group at 0xb0000) and only
TBIPA beside the group. Whether chips also have them in the group is not known
here. If not, the PHY cannot be reached there, and the node needs
`etsec_fixed_link_mbps`.

## What is different in QEMU 8.2.2

* **A receive ring that overflows is the end of receiving.** The model keeps the
  frame that did not fit and goes on with it only at the second write to RSTAT.
  It then computes the place in that frame wrongly (`rx_remaining_data` includes
  the checksum, the difference is an unsigned 32-bit number), reads 4 GiB past it
  and QEMU crashes. Without the second write it accepts no frame any more, also
  after a reset of the controller. So the driver writes RSTAT only if the ring
  has halted, has 256 descriptors, and drops the oldest frames of a slow client
  while 64 are still empty. A burst that fills all 256 before the driver runs
  still ends reception in QEMU. Hardware just goes on.
* If only checksum bytes are left for a descriptor, the model does not mark it as
  used (`rx_done` in the driver).
* The last descriptor of a frame has only its own length, and not the flag for the
  first descriptor. The driver needs neither.
* The PHY has a link but nobody at the other end to negotiate with. The driver
  uses 10 Mbit/s half duplex then, which makes no difference to the model.
* No address filter, no error events, no counters.

## Tested

`make check-qtest GROUP=etsec` against QEMU 8.2.2: `-device eTSEC` on the `ppce500`
machine of `qemu-system-ppc` and `qemu-system-ppc64`. The
[README](../../tests/qtest/etsec/README.md) lists the checks.

## Limits

* No real hardware has run this driver.
* One ring each way. No checksum offload, VLAN tagging, jumbo or pause frames,
  interrupt coalescing, wake-up or IEEE 1588.
* SGMII and TBI are left as firmware set them up.
* With erratum A-002 the receiver can hang when it is stopped. The driver waits
  20 ms and resets the MAC then. It does not check the undocumented register that
  Linux looks at.
* `gianfar`, the older name in device trees, and the TSEC are not matched.
* DMA memory must be below 4 GiB.
* Untested, as the model lacks it: that the filter filters, damaged and collided
  frames, promiscuous mode, SGMII, negotiation with a partner, DMA that is not
  coherent. Error events are only injected.
* Untested, as the test host cannot cause it: a bus that refuses the bind, and a
  disable while a received frame is being copied.
