# udi_sifive_gpio provenance

Original code for this port (BSD-3-Clause): the GPIO controller of SiFive's FE310,
FU540 and FU740 as a `udi_gio` provider with the shared operations of
[`gpio_gio.h`](../common/gpio/gpio_gio.h). The skeleton comes from this project's
`drivers/udi_bcm2835_gpio`. The registers and PIO lists are new.

## Sources

- SiFive, "FU540-C000 Manual" v1.0, chapter 17, and "FE310-G000 Manual", chapter 17:
  registers, the pull-ups, output inversion, and the FE310's two hardware functions
  (IOF) per pin.
- Linux's binding `sifive,gpio.yaml`: the names, and `ngpios` with 16 as its default.
  No code was taken from Linux.
- QEMU's `hw/gpio/sifive_gpio.c`, read for what the model leaves out. No code was
  taken from it.

## What the platform has to provide

- Register set 0, at least 0x44 bytes, 32-bit accesses.
- `plat_ngpios` (UBIT32), the node's `ngpios`: 32 on the FE310. 16 if absent. This
  attribute is new: `udi_x_platform.h` does not name it yet.
- `compatible`. On `sifive,fu540-c000-gpio` and `sifive,fu740-c000-gpio` pins have no
  alternate functions. On any other the driver uses the FE310's IOF registers.

## Behaviour

- SET_FUNCTION with INPUT or OUTPUT also turns the pin's input on, so that LEVELS
  shows the pin. A pin whose input is off, as after a reset, reads as 0, unless it is
  an output: then LEVELS tells what the driver drives.
- Levels are those on the pin, also if firmware set `out_xor`.
- GPIO_GIO_ALT(0) and ALT(1) are IOF0 and IOF1. The driver does not know which pins
  have one. A pin without it stays under software control.
- There is no pull-down. PULL_DOWN is refused with UDI_STAT_NOT_UNDERSTOOD.

## Limits

- No interrupts: `gpio_gio.h` 0.9 has no events for edges.
- The drive strength is not touched.

## Public test

`make check-qtest GROUP=sifive` runs this driver on QEMU's `sifive_u` and `sifive_e`.
See its [README](../../tests/qtest/sifive/README.md).

The driver has not run on real hardware.
