# udi_axienet provenance

Original UDI-X code under BSD-3-Clause. The register scripts, the three frame flows,
the scheduler of operations, bind and unbind are those of this project's
udi_ftgmac100. The registers, the descriptors and their tail registers, the two
interrupts, the filter, the start and the reset are new.

The hardware facts are from the register headers of Xilinx' bare-metal drivers
(`xaxiethernet_hw.h` and `xaxidma_hw.h`, MIT) and from Linux
(`drivers/net/ethernet/xilinx/xilinx_axienet_main.c` and its binding: the names, the
order of the interrupts, the effect of a reset, the filter enable register, and where
the length of a received frame is). `hw/net/xilinx_axienet.c` and
`hw/dma/xilinx_axidma.c` of QEMU were read to learn what the models do. No code was
taken from any of them. Xilinx' product guides (PG138, PG021) were not available, so
nothing here has been compared with them.

## Supported

`xlnx,axi-ethernet-1.00.a`, `-1.01.a` and `-2.01.a` with an AXI DMA engine that has
scatter-gather and the status and control streams, at 10, 100 and 1000 Mbit/s full
duplex, with an external PHY. The platform provides:

- Register set 0, the MAC, at least 0x718 bytes. Register set 1, the DMA engine, at
  least 0x44 bytes. 32-bit accesses, little-endian.
- Interrupts 1 and 2, those of the engine for sending and receiving. Interrupt 0 is that
  of the MAC, which the driver leaves off. This is the order of the device tree binding.
- `axienet_mac_address` (`local-mac-address`), 6 bytes. Without it the driver takes the
  address that the firmware left in the MAC, and without that it does not bind.
- `axienet_phy_addr` (`phy-handle`). Without it the driver takes the first PHY that
  answers.

Open question: a device tree may describe the engine as a device of its own, to which
`axistream-connected` points. The platform bus has no way to say this. The environment
has to pass its registers and interrupts with the MAC, as the binding also allows. A DMA
metalanguage would be the better solution.

## Limitations

- Frames are copied. It sends up to 1514 bytes and receives up to 1518 with a VLAN tag.
  No jumbo frames, checksum offload, pause frames or interrupt coalescing.
- The MAC has four filters for groups. With more groups it receives everything, and the
  driver drops the frames for other stations but not those of other groups.
- The MAC's internal PCS/PMA (SGMII and 1000BASE-X) is not set up. It has an address on
  the management bus, so on such a core `axienet_phy_addr` is needed.
- The management bus runs at 1/128 of the bus clock, as the driver does not know that
  clock.
- The engine must reach the first 4 GiB. Its registers for higher addresses are not
  written.
- An enable or a restart resets the engine, which resets the MAC and, if it is wired to
  it, the PHY. The link may go down for that time.
- A receive overrun is seen every 500 ms, so that several count as one.
- An engine without scatter-gather is not recognised. Nothing would be sent or received.
- SUSPEND does nothing.

## Tests

`make check-qtest GROUP=xilinx-soft`, QEMU 8.2.2, `petalogix-ml605` with
`qemu-system-microblazeel`. Its [README](../../tests/qtest/xilinx-soft/README.md) lists
the checks and what the models do differently.

Not supported: the same machine in `qemu-system-microblaze`. There the DMA registers are
big-endian and those of the MAC are not. AXI is a little-endian bus, so hardware has no
such mixture.

Untested: real hardware, DMA that is not coherent, and a big-endian CPU.
