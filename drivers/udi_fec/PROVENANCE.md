# drivers/udi_fec: provenance

| File | Origin | Licence |
|---|---|---|
| `fec.c`, `fec_hw.h`, `udiprops.txt`, `PROVENANCE.md` | new | BSD 3-clause |

The structure follows this project's other NIC drivers. No code was copied.

## Where the hardware facts come from

* Linux `drivers/net/ethernet/freescale/fec_main.c`, `fec.h` and the device
  trees of the boards: registers, descriptors, the MIIGSK block of the i.MX25,
  the i.MX7's trouble with the software reset, errata ERR006358 and ERR007885.
* QEMU `hw/net/imx_fec.c` and `hw/net/mcf_fec.c`: what the models do.
* IMX6DQCE revision 4, the errata of the i.MX 6Dual/6Quad: ERR006358.
* U-Boot 2024.01 `drivers/net/mcffec.c`: the name `fsl,mcf-fec`.
* The erratum of the MCF5208 that asks for a reset after a late collision, too
  many collisions or an underrun is known from a search engine's summary of
  MCF5208DE only.

GPL sources were read for facts, not copied. The reference manuals of the chips
could not be downloaded, so nothing here has been compared with them.

## Attributes of the node

Besides what the platform bus gives, the driver reads three optional attributes.
They are this driver's own.

| Attribute | Type | If absent |
|---|---|---|
| `fec_phy_mode` | string: `mii`, `rmii`, `rgmii`, `rgmii-id`, ... | what firmware left in RCR, on the i.MX25 in MIIGSK_CFGR |
| `fec_phy_addr` | number | the first PHY that answers |
| `fec_fixed_link_mbps` | 10 or 100: full duplex, no PHY is asked | the PHY is polled |

Open question: the i.MX6UL and i.MX7 boards have the PHYs of both controllers on
the management bus of one. UDI-X has no interface between two drivers for that.
The other controller needs `fec_fixed_link_mbps`, and does not see its link go down.
A common set of names for such attributes is open as well.

## Tested

`make check-qtest GROUP=fec` against QEMU 8.2.2. The
[README](../../tests/qtest/fec/README.md) lists the boards, the checks and what the
models leave out.

| QEMU device | Machine |
|---|---|
| `imx.enet` | `sabrelite`, `mcimx6ul-evk` (both), `mcimx7d-sabre` (both) |
| `imx.fec` | `imx25-pdk` |
| `mcf-fec` | `mcf5208evb` |

## Limits

* No real hardware has run this driver.
* 10 and 100 Mbit/s only. A gigabit PHY is told not to offer more.
* No pause frames, checksum offload, change of the station address, wake-up or
  IEEE 1588. ENET uses only the first of its rings on the i.MX7.
* Clocks, pins, PHY supply and PHY reset are left to firmware.
* Untested, as the models lack it or nothing uses it: the multicast hash,
  promiscuous mode, `UDI_NIC_HW_RESET`, real collisions (the test only reports
  them in EIR), the cure for lost doorbells, DMA that is not coherent.
* i.MX27, i.MX28, Vybrid, i.MX6SX, i.MX8 and MCF5272 are not matched.
