# udi_xgmac

A network driver for the XGMAC, the 10 Gbit/s Ethernet MAC of the Calxeda ECX-1000
("Highbank") and ECX-2000 ("Midway"), `compatible` `calxeda,hb-xgmac`.

## Sources

The code is original. Its frame, from bind to unbind and around the rings, is that of
`udi_ftgmac100`, by the same authors. Hardware facts come from reading these GPL
sources. No code was copied.

| Source | Facts |
|---|---|
| Linux 6.17.7 `drivers/net/ethernet/calxeda/xgmac.c` | Registers, descriptors, the address hash, the values for the bus and AXI mode |
| Linux 6.17.7 `arch/arm/boot/dts/calxeda` | Addresses, interrupts, `compatible`, that DMA can be coherent |
| Linux 6.17.7 `arch/arm/mach-highbank/highbank.c` | What makes it coherent |
| QEMU `hw/net/xgmac.c`, `hw/arm/highbank.c` | What the model does, checked by running QEMU 8.2.2 |

The chips' manuals are not public and were not available.

## Interface

`udi_nic`, on the platform bus (`udi_x_platform`). Register set 0 is the MAC and
interrupt 0 its main interrupt. The device tree has two more, for wake-up and
statistics, which are masked and not attached. The MAC takes its station address from
the registers, where the firmware leaves it. Without a valid one the driver does not
bind.

UDI 1.01 knows no medium faster than Gigabit Ethernet, so the driver reports
`UDI_NIC_GIGETHER`, and the true speed in `link_mbps`.

## Behaviour

* Frames are copied. It sends up to 1514 bytes and receives up to 1518, the length with
  a VLAN tag, which it does not look for. Jumbo frames, checksums, pause frames and wake-up are not used. There are
  64 descriptors each way.
* The link is always up: the MAC leads to the chip's own switch, and Linux knows no way
  to ask either. The speed is what the firmware has set.
* Groups go through the MAC's hash of 512 bits. The driver compares the address of each
  received frame again, with up to 64 groups. With more, all pass.
* A DMA error, a transmit jabber, or a transmitter that makes no progress for three
  seconds resets the MAC. Frames on the ring are lost and counted as discarded.
* Descriptors lie 32 bytes apart, so that two may share a cache line. This needs coherent
  DMA. The chips have it, but something must turn it on for each MAC: Linux sets the bits
  `0xff01` in the system registers at offset 0 (eth0) and 4 (eth1). Neither this driver nor
  `udi_highbank_regs` does that. The platform has to, before the driver binds.
* The MAC is reset and off after unbind and has the firmware's address and speed.

## Tests

`make check-qtest GROUP=xgmac` with QEMU 8.2.2, both MACs of `highbank` and `midway`. See
the [test](../../tests/qtest/xgmac/README.md).

## Limits

* Not run on hardware. The model has no bus or FIFO settings, no address filter, no
  speeds and no errors, so what the driver does about them follows Linux and is
  only checked at the registers, or by changing what the driver reads.
* Linux lets the MAC remove the FCS of frames with a length field and subtracts it from
  others by a bit in the descriptor. This driver does not use that and expects an FCS on
  each frame, as in the model. This has not been seen on hardware.
* The driver swaps descriptors if the environment asks for it, but has not run on a
  big-endian CPU.
