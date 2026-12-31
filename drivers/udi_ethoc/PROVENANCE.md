# udi_ethoc

A network driver for the OpenCores 10/100 Ethernet MAC (`opencores,ethoc`), as found
in OpenRISC systems and on the FPGA boards for Xtensa processors.

## Sources

The code is original. Its frame, from bind to unbind, and the lists of register
operations follow `udi_fec`, by the same authors. The hardware facts come from

* "Ethernet IP Core Specification", OpenCores, revision 1.19, 27 November 2002,
* Linux 6.17's `ethoc.c`, `xtfpga.dtsi` and `or1ksim.dts`: the device tree name, the
  packet memory as a second register set, and where the boards have both,
* QEMU's `hw/net/opencores_eth.c`, `hw/xtensa/xtfpga.c` and
  `hw/openrisc/openrisc_sim.c`, for what the models do.

No Linux or QEMU code was copied.

## Node

A child of the platform bus with register set 0, 2 KiB or more: registers from 0,
descriptors from 0x400. If there is a register set 1, it is a packet memory and the frames
go there. Otherwise they go to DMA memory.

| Attribute | |
|---|---|
| `plat_big_endian` | Byte order of registers and descriptors |
| `plat_clock_frequency` | Of the bus, for the management clock. Without it the divisor is the largest |
| `ethoc_mac_address` | 6 bytes. Without it the driver takes the address that firmware left in the MAC, or else makes a local one |
| `ethoc_phy_addr` | Without it the driver takes the first PHY that answers |

The last two names are this driver's own. Open question: the platform bus has no common
names for a station address and a PHY yet.

## Behaviour

* The MAC has no identification. The probe writes three registers and reads them back.
* The packet memory of 16 KiB makes 4 buffers to send and 6 to receive. With DMA memory
  there are 32 of each.
* The driver pads short frames itself. It drops received frames above 1522 bytes with
  checksum. The MAC's own limit is 2 bytes higher, because QEMU cuts such frames without
  a mark.
* The PHY is polled every 500 ms. Its interrupt is not used. The driver offers 10 and
  100 Mbit/s, and restarts the MAC when the duplex mode changes.
* A transmitter that sends nothing for two seconds is started again. The frames on the ring
  are lost.
* Bit 11 of MODER, a reset in some versions, is not used. The specification has it as
  reserved.
* Unbind switches the MAC off and leaves it with the address that the bind chose, not one
  that the client set later.

## Tests

`make check-qtest GROUP=open-eth` with QEMU 8.2.2: `open_eth` on `kc705`, `lx60`, `lx200`,
`ml605` and three of their `-nommu` versions with a little-endian processor, on `kc705`
and `kc705-nommu` with a big-endian one, and on `or1k-sim`. See the
[test](../../tests/qtest/open-eth/README.md).

## Limits

* Never run on hardware.
* The model has no collisions, checksum errors or speeds. The driver's handling of
  them is tested with changed descriptors and PHY registers.
* No flow control, no VLAN or checksum support beyond passing tagged frames on.
* No test covers failed register accesses, an environment without memory, and frames
  that arrive while the driver stops the MAC, for which it waits 2 ms. A build in which
  each ninth copy from or to the packet memory failed was run once by hand. It dropped
  and counted those frames, went on and unbound cleanly.
