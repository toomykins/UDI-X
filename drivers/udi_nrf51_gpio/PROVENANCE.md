# udi_nrf51_gpio provenance

Original code for this port (BSD-3-Clause): the GPIO port of Nordic's nRF51 as a
`udi_gio` provider with the shared operations of
[`gpio_gio.h`](../common/gpio/gpio_gio.h). The skeleton comes from this project's
`drivers/udi_sifive_gpio`. The registers and PIO lists are new.

## Sources

- Nordic, "nRF51 Series Reference Manual" v3.0, chapter GPIO: registers, the pin
  configuration, and that a disconnected input reads as 0.
- Zephyr's `nrf51822.dtsi` and its binding `nordic,nrf-gpio`: the name, and `ngpios`.
  No code was taken from Zephyr.
- QEMU's `hw/gpio/nrf51_gpio.c`, read for what the model leaves out. No code was taken
  from it.

## What the platform has to provide

- Register set 0, at least 0x780 bytes, 32-bit accesses.
- `plat_ngpios` (UBIT32), the node's `ngpios`. 32 if absent.

## Behaviour

- SET_FUNCTION with INPUT or OUTPUT also connects the pin's input, so that LEVELS shows
  the pin. A pin whose input is disconnected, as after a reset, reads as 0, unless it
  is an output: then LEVELS tells what the driver drives.
- There are no alternate functions. On this chip a peripheral takes the pins that its
  own PSEL registers name, whatever this port says. The driver does not know which.
- A pin's drive strength and SENSE setting stay as they are.
- A reserved bit of a pin's configuration that is not 0 means that nothing answers. The
  request then fails with UDI_STAT_HW_PROBLEM and changes nothing. A bind is refused.

## Limits

- No interrupts: `gpio_gio.h` 0.9 has no events for edges. On this chip they come from
  another device, the GPIOTE.

## Public test

`make check-qtest GROUP=nrf51` runs this driver on QEMU's `microbit`. See its
[README](../../tests/qtest/nrf51/README.md).

The driver has not run on real hardware.
