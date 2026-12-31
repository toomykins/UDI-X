# udi_xtfpga

A driver for the board registers in the FPGA of the LX60, LX200, ML605 and KC705
with an Xtensa processor: 8 LEDs, 8 switches and the frequency of the clock.

## Sources

The code is original. Its frame follows `udi_bcm2835_gpio`, and the consumers' slots
`udi_resnull`, by the same authors. The hardware facts come from Linux 6.17's
`arch/xtensa/platforms/xtfpga` and `xtfpga.dtsi`, and QEMU's `hw/xtensa/xtfpga.c`. No
Linux or QEMU code was copied. There was no manual at hand.

## Interfaces

| Node | Interface |
|---|---|
| `udi,xtfpga-registers`, all registers from the date | One `udi_gio` child with the operations in [`../common/gpio/gpio_gio.h`](../common/gpio/gpio_gio.h). Pins 0 to 7 are the LEDs, 8 to 15 the switches |
| `cdns,xtfpga-clock`, the frequency register | Four `udi_x_clk` children, one per consumer. The clock has no specifier cells and cannot be changed |

`plat_big_endian` gives the byte order.

Open questions:

* Linux has a device tree node only for the clock. The name of the other one is
  this driver's own.
* The register after the switches resets the board. UDI-X has no interface for that, so
  the driver does not map it.

## Behaviour

* Each request for pins is one PIO transaction, so two of them cannot mix up the LEDs.
* An LED is always an output and a switch always an input. Other functions are refused.
* Neither bind nor unbind changes an LED.
* The bind fails if the date or the frequency reads as zero, as these boards do where
  nothing is, or as all ones.

## Tests

`make check-qtest GROUP=xtfpga` with QEMU 8.2.2: `kc705`, `lx60` and `lx200` with a
little-endian processor, `ml605` and `kc705-nommu` with a big-endian one. See the
[test](../../tests/qtest/xtfpga/README.md).

## Limits

* Never run on hardware.
* The model's switches are always off. Others are tested with injected values.
* Not tested: a register access that fails, and an unbind while a transaction runs, as
  the test host completes each at once.
