# udi_nrf51_twi provenance

Original code for this port (BSD-3-Clause): the two-wire interface (TWI) of Nordic's nRF51,
an I2C master, as a `udi_gio` provider with the shared operation of
[`i2c_gio.h`](../common/i2c/i2c_gio.h). The skeleton comes from this project's
`drivers/udi_versatile_i2c`.

## Sources

- Nordic, "nRF51 Series Reference Manual" v3.0, chapter 28: registers, tasks and events,
  the write, read and repeated START sequences, and the shortcuts that end a read.
- Nordic's published driver for the TWI (nrfx), for one fact: after an error a RESUME
  goes before the STOP, because the interface may be suspended. No code was taken from it.
- Zephyr's `nrf51822.dtsi` and its binding `nordic,nrf-twi`: the name. No code was taken
  from Zephyr.
- QEMU's `hw/i2c/microbit_i2c.c`, read for what the model does. No code was taken from it.

## What the platform has to provide

- Register set 0, at least 0x58C bytes, 32-bit accesses.
- `nrf51_pin_scl` and `nrf51_pin_sda` (UBIT32), the numbers of the pins. These attributes
  are new: `udi_x_platform.h` does not name them. Without both, the pins that the firmware
  has chosen are kept. If there are none the bind is refused.
- The pins themselves: inputs with the drive S0D1, and pull-ups on the chip or the board.
- SPI0 and the TWI share their registers. Only one of them may be described.

## Behaviour

- 100 kHz. The driver polls and uses no interrupt. A byte is one or two transactions of
  0.1 ms each, and other work gets its turn between them.
- A slave may hold SCL low for 35 ms in each byte. Then the request fails with
  UDI_STAT_TIMEOUT, and the interface is switched off and on.
- A request with an empty `data_buf`, SMBus Quick Command, is refused with
  UDI_STAT_NOT_SUPPORTED: after the address the interface always waits for a byte.
- Unbinding waits for the transfer under way and switches the interface off.

## Limits

- 250 and 400 kHz are not offered.
- The chip cannot share the bus with another master.
- A slave that keeps SDA low is not clocked free. That needs the pins as GPIOs.
- A slave that refuses a byte and one that is absent both give UDI_STAT_NOT_RESPONDING, as
  `i2c_gio.h` wants.

## Public test

`make check-qtest GROUP=nrf51` runs this driver on QEMU's `microbit`, whose model of the
interface is a stub, and on a model of the test's own. See its
[README](../../tests/qtest/nrf51/README.md).

The driver has not run on real hardware.
