# drivers/udi_smc91x: provenance

| File | Origin | Licence |
|---|---|---|
| `smc91x.c`, `smc91x_hw.h`, `udiprops.txt`, `PROVENANCE.md` | new | BSD 3-clause |

The structure follows this project's other NIC drivers. No code was copied.

## Where the hardware facts come from

* The data sheet of the LAN91C111, Microchip DS00002276A: registers, packet
  format, order of operations, and the examples of the multicast hash.
  `hash()` was compared with all four.
* Linux `drivers/net/ethernet/smsc/smc91x.c` and `smc91x.h`: the name
  `smsc,lan91c111`, which widths boards support, and that the first revision of
  the chip does not flag odd lengths in the receive status.
* QEMU `hw/net/smc91c111.c`: what the model does.

GPL sources were read for facts, not copied.

## The node

Register set 0 is the window of 16 bytes, interrupt 0 the interrupt. The driver uses
16-bit accesses only. It does not bind if `plat_reg_io_width` excludes them,
`plat_reg_shift` is not 0 or `plat_big_endian` is set.

## Tested

`make check-qtest GROUP=smc91c111` against QEMU 8.2.2. The
[README](../../tests/qtest/smc91c111/README.md) lists the checks and what the
model leaves out. The machines are `versatilepb`, `versatileab`, `integratorcp`,
`mainstone`, `realview-eb`, `realview-eb-mpcore` and `verdex`.

The model has no PHY. In two of the cases the test adds one of its own, which
answers the management frames as the internal PHY or as an external one at
address 5. So identification, negotiation, link and duplex mode are tested against our
reading of the data sheet and not against QEMU or a real PHY.

## Limits

* No real hardware has run this driver.
* Untested, as the model lacks it: a real PHY, the effect of full duplex, of the
  address filter and of the multicast table (the test checks what the driver
  writes for these), and real collisions and other errors, changes of the
  nLNK pin and a chip without an address (the test only reports these in
  register reads). 8-bit and 32-bit buses are not supported.
* No change of the station address, power management, early receive or EEPROM
  access. The LEDs stay as firmware set them.
* A chip without a PHY that answers reports neither speed nor duplex mode, and
  the driver then sets half duplex.
* Clocks, power and the reset pin are left to firmware.
* Older chips of the family, such as `smsc,lan91c94`, are not matched.
