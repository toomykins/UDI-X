# udi_emaclite provenance

Original UDI-X code under BSD-3-Clause. The control flow, the PHY handling, bind and
unbind are those of this project's udi_ethoc. The registers, the PIO lists, both data
paths, the frame length and the probe are new.

The hardware facts are from the register header of Xilinx' bare-metal driver
(`xemaclite_l.h`, MIT) and from Linux
(`drivers/net/ethernet/xilinx/xilinx_emaclite.c`: the names, and the use of bit 31 of
the transmit status). `hw/net/xilinx_ethlite.c` of QEMU was read to learn what the
model does. No code was taken from any of them. Xilinx' data sheet (DS580) was not
available, so nothing here has been compared with it.

## Supported

`xlnx,opb-ethernetlite-1.01.a` and `.b`, `xlnx,xps-ethernetlite-1.00.a`, `-2.00.a`,
`-2.01.a` and `-3.00.a`: 10 and 100 Mbit/s with one or two buffers each way, and with
or without the management bus. The platform provides:

- Register set 0, at least 0x2000 bytes, 32-bit accesses. `plat_big_endian` if the bus
  is big-endian.
- Interrupt 0, which has to catch pulses. The driver does not bind without it.
- `emaclite_mac_address` (`local-mac-address`), 6 bytes. Without it the driver makes a
  local one from `plat_reg0_base`.
- `emaclite_tx_ping_pong` and `emaclite_rx_ping_pong` (`xlnx,tx-ping-pong`,
  `xlnx,rx-ping-pong`): there is a second buffer.
- `emaclite_half_duplex` if the core is built for that (`xlnx,duplex` is 0).
- `emaclite_phy_addr` (`phy-handle`). Without it the driver takes the first PHY that
  answers. If none does the link counts as up.

## Length of a received frame

The core does not tell it. IPv4, IPv6, ARP and IEEE 802.3 frames have it in their
headers, also with a VLAN tag. They are delivered with that length, at least 60 bytes. For
other types the driver looks for the place where the frame's checksum, which is in the
buffer, is right. If there is none it delivers 1514 bytes, of which the last ones may be
from an earlier frame.

## Limitations

- Unicast to the own address and broadcasts only. The core has neither multicast nor
  promiscuous mode, so ADD_MULTI, ALLMULTI_ON and PROMISC_ON are NOT_SUPPORTED.
- It cannot be switched off or reset. After an unbind it still fills its receive
  buffers once, without an interrupt.
- It does not tell of lost frames, collisions or errors, so there is no count of them.
- SUSPEND does nothing.

## Tests

`make check-qtest GROUP=xilinx-soft`, QEMU 8.2.2, `petalogix-s3adsp1800` in both byte orders.
Its [README](../../tests/qtest/xilinx-soft/README.md) lists the checks and what the model
does differently.

Untested: real hardware. The PHY and the second receive buffer are tested with registers
that the test fakes, as the model has neither.
