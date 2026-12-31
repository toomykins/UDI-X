# udi_cadence_gem

A `udi_nic` driver for the Cadence Gigabit Ethernet MAC, "GEM" or "MACB", on
the platform bus.

| `compatible` | SoC | Tested on QEMU's |
|---|---|---|
| `xlnx,zynq-gem`, `cdns,zynq-gem` | Zynq-7000 | `xilinx-zynq-a9` |
| `xlnx,zynqmp-gem`, `cdns,zynqmp-gem` | Zynq UltraScale+ | `xlnx-zcu102` |
| `xlnx,versal-gem` | Versal | `xlnx-versal-virt` |
| `sifive,fu540-c000-gem` | SiFive FU540 | `sifive_u` |
| `microchip,mpfs-macb` | PolarFire SoC | `microchip-icicle-kit` |

## Sources

The code is original. Facts about the hardware come from

* Xilinx, *Zynq-7000 SoC Technical Reference Manual*, UG585, for registers and
  descriptors;
* `macb.h` and `macb_main.c` in Linux, for the design configuration registers,
  the additional queues, and the differences between the SoCs;
* `hw/net/cadence_gem.c` in QEMU, read to learn where the model differs.

No code of Linux or QEMU was copied. The tables and the management code follow
this project's own `udi_pcnet`.

## Behaviour

* 32 receive and 16 transmit descriptors with 32-bit addresses, and a copy of
  each frame. The 25 DMA pages may be anywhere below 4 GiB.
* Only queue 0 is used. The others that the core has get descriptors that belong
  to the driver, so they stay idle.
* The station address is the one that firmware has set. Without one the driver
  does not bind.
* It looks for the PHY at all 32 addresses and takes the first that answers.
  Without a PHY it keeps the speed and duplex that firmware has set.
* Once a second it reads the PHY, the MAC's error counters and NWCTRL. It starts
  the MAC again after a bus or transmit error, if someone has switched it off, or
  if no frame has left the ring for three seconds. Frames not yet sent are sent
  afterwards, in order. The same look finds frames whose interrupt was lost.
* Frames wait while the link is down.
* Multicast requests give the full set of addresses, starting at index
  `indicator`. A 64-bit hash selects them, so others can pass.
* The attribute `plat_clock_frequency` is the clock of the register interface. It
  sets the management clock. Without it the slowest is used.

## Limits

* It has not run on hardware.
* The platform sets clocks, pins, resets and the interface to the PHY. That
  includes the transmit clock, which on most boards has to follow the speed.
  Nothing tells the platform about a new speed, so 10 and 100 Mbit/s need
  hardware or firmware that does this.
* The PCS for SGMII and 1000BASE-X stays as firmware has set it. Its link state is
  not read.
* Two controllers whose PHYs share one management bus, and a PHY that is not the
  first on its bus, are not supported.
* No jumbo frames, checksum offload, flow control or 64-bit DMA addresses.

## Tests

`make check-qtest GROUP=cadence-gem` with QEMU 8.2.2. See the
[test](../../tests/qtest/cadence-gem/README.md). The model has no bus errors,
collisions, half duplex or statistics of errors. These were tested only with
injected register values. The model always clears ISR on reads, so cores that
need a write are untested. The Zynq-7000 can hang when it runs out of
descriptors. The driver then switches the receiver off and on. These register
writes run in the tests, but the model never hangs.
