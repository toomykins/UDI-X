# udi_ppc_soc

A driver for small devices of embedded PowerPC chips and boards. An instance is one of them:

| Device | `compatible` | Interface | Where |
|---|---|---|---|
| GPIO controller of Freescale's QorIQ, 32 pins | `fsl,qoriq-gpio` | `gpio_gio.h`, `qoriq_gpio_gio.h` | QEMU's `ppce500` |
| I2C controller (IIC) of the PowerPC 4xx | `ibm,iic` | `i2c_gio.h` | `ref405ep`, `sam460ex` |
| General-purpose timers (GPT) of the 405EP | `udi,ppc405ep-gpt` | `timer_gio.h` | see below |
| FPGA of the 405EP evaluation board | `udi,bubinga-fpga` | `bubinga_fpga_gio.h` | `ref405ep` |

The reset register of the MPC8544 is in `udi_syscon_power`.

## Sources

The code is original. Bind, unbind, interrupts and requests are in
[`gio_platform.c`](../common/gio/gio_platform.c), which is new and shared with
`udi_macio_misc`. The arithmetic for times is from `udi_mcf_timer`, by the same authors. The
hardware facts come from

* IBM's *PowerPC 405EP Embedded Processor User's Manual* (version 1.08, 2003), for the IIC
  and the GPT,
* Linux 6.17's `gpio-mpc8xxx.c` and `i2c-ibm_iic.c`,
* U-Boot's configuration header of the "Bubinga" board, for the bits of the FPGA,
* QEMU 9.2's `hw/gpio/mpc8xxx.c`, `hw/i2c/ppc4xx_i2c.c`, `hw/ppc/ppc405_uc.c` and
  `ppc405_boards.c`, and QEMU 8.2.2 itself, for what the models do.

No Linux, U-Boot or QEMU code was copied. Freescale's manuals were not at hand.

## The GPT and QEMU

The driver follows the manual, and **does not work with QEMU 8.2.2's `ppc405-gpt`**. That
model's counter always reads 0, a write to it ends QEMU with a division by zero, nothing
is ever compared with it, and its interrupt is the status AND the mask where the
manual has the status AND the enable bit. So the driver finds a counter that stands still
and refuses the device. The other tests of the timers run against a stand-in in
the test, written from the same manual. They show that the driver agrees with that reading
of the manual, not that it works on a chip.

## Interface

The operations are drafts of version 0.9. Open questions:

* Edges belong into the shared GPIO operations. The one here has the number and the
  meaning of `udi_pl061`'s and `udi_imx_gpio`'s.
* The names that begin with `udi,` are ours, as no device tree describes these devices.
* The FPGA's registers are offered as they are. LEDs would deserve an interface of their own.

## Behaviour

* GPIO: only a node whose first name is `fsl,qoriq-gpio` is accepted, as the PowerPC chips have
  it. Nodes of Layerscape chips have another name before it. Some of those have little-endian
  registers, and the platform bus does not pass on the property that says so.
* GPIO: neither bind nor unbind changes a pin. Bind masks all interrupts, clears old edges
  and turns the input buffers on. An output has its level before it is one. The chip
  reports both edges or falling ones. The interrupt preprocessing masks all pins until
  the region has taken the edges over. Without an interrupt there are pins and no edges.
* IIC: needs the OPB clock, 20 to 150 MHz, and its interrupt. The bus runs at 100 kHz.
  A transfer has up to 1024 bytes and goes in parts of 1 to 4. The last part is always one
  byte, which QEMU's model needs and the chip allows. An address without data (SMBus
  "quick command") is refused with `UDI_STAT_NOT_SUPPORTED`. After an error the
  controller sends a STOP. A part that takes more than 50 ms is given up with
  `UDI_STAT_TIMEOUT` and a reset, in which a slave that holds SDA gets up to nine clocks.
  An unbind waits for the transfer on the bus and ends the others.
* GPT: five timers from 0.1 ms to 2^31 clocks. The free-running counter is never written. The
  number of expiries comes from it, not from the interrupts, so a late one loses nothing.
* FPGA: reads and writes, and an update of some bits. Not checked by reading back, as some
  bits are switches.

## Tests

`make check-qtest GROUP=ppc-misc` with QEMU 8.2.2. See the
[test](../../tests/qtest/ppc-misc/README.md).

## Limits

* Never run on hardware.
* GPIO: a write to one pin reads GPDAT and writes it back. If an open-drain output is
  held low from outside at that time it stays low. The MPC8572 and MPC8536 cannot read
  their outputs there at all (Linux has a workaround). Their own names are not matched.
* IIC: no 10-bit addresses, no 400 kHz, no slave mode. The reset for a slave that holds
  SDA was not tried, as no model does that. Errors other than an address without a slave
  were tested with injected register values.
* GPT: the compare outputs and capture inputs are not used.
* Not tested: a register access that fails, a second client, which is refused, a platform bus
  that refuses the bind, and a new client on a driver that stayed bound.
* The test environment runs a register list at once, so no unbind has met one inside the
  driver.
