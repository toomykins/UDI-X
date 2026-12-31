# udi_r2d_fpga

A driver for the board registers in the FPGA of the Renesas R2D-PLUS: an output port
with LEDs, and the register that switches the board off.

## Sources

The code is original. Its frame follows this project's
[udi_syscon_power](../udi_syscon_power/) and [udi_xtfpga](../udi_xtfpga/). The hardware
facts come from Linux 6.17's `arch/sh/boards/mach-r2d` and
`arch/sh/include/mach-common/mach/r2d.h`, and QEMU's `hw/sh4/r2d.c`. No Linux or QEMU
code was copied. There was no manual at hand.

## Interfaces

`udi,r2d-fpga` on the platform bus, with 16-bit registers. `plat_big_endian` gives the
byte order. It has two `udi_gio` children:

| `gio_type` | Operations |
|---|---|
| `gpio` | [`../common/gpio/gpio_gio.h`](../common/gpio/gpio_gio.h). The 16 bits of the output port, always outputs |
| `power` | `POWER_GIO_OP_OFF` of [`../udi_syscon_power/syscon_power_gio.h`](../udi_syscon_power/syscon_power_gio.h) |

Requests of both children run one at a time. So a second power-off waits for the
first, where udi_syscon_power refuses it as busy, and the pins wait as well for the
second after which a board that still runs is reported.

Open questions:

* No device tree describes the board. The `compatible` name is this driver's own.
* The FPGA also has the mask of the interrupts from PCI, the display chip, the card
  slots and the keys (offset 0). It is part of the interrupt routing, for which UDI-X
  has no interface for drivers. The platform has to set it, and this driver leaves it
  alone.
* Linux names more registers: a key input port, the real-time clock's serial lines,
  and controls for the card slots. QEMU has none of them, and without a manual the
  driver does not offer them.
* `bind_ack` reports 16 pins to the power child too, as the shared code for `udi_gio`
  children has one size for all.

## Behaviour

* A write to the pins is one PIO transaction that changes all of them in one step.
* Neither bind nor unbind changes a register.
* The bind fails if the version register reads as 0, or with a bit above bit 7, as
  where nothing is or the byte order is wrong.

## Tests

`make check-qtest GROUP=r2d-fpga` with QEMU 8.2.2, `r2d` with either byte order. See
the [test](../../tests/qtest/r2d-fpga/README.md).

## Limits

* Never run on hardware.
* Not tested: a register access that fails.
