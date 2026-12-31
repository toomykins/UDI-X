# nrf51

Six drivers for Nordic's nRF51 on QEMU's `microbit`:

| Driver | Device |
|---|---|
| [`udi_nrf51_gpio`](../../../drivers/udi_nrf51_gpio/PROVENANCE.md) | `nrf51_soc.gpio` |
| [`udi_nrf51_timer`](../../../drivers/udi_nrf51_timer/PROVENANCE.md) | `nrf51_soc.timer`, all three |
| [`udi_nrf51_rng`](../../../drivers/udi_nrf51_rng/PROVENANCE.md) | `nrf51_soc.rng` |
| [`udi_nrf51_twi`](../../../drivers/udi_nrf51_twi/PROVENANCE.md) | `microbit.i2c`, and a model in the test |
| [`udi_nrf51_nvmc`](../../../drivers/udi_nrf51_nvmc/PROVENANCE.md) | `nrf51_soc.nvm` |
| [`udi_nrf51_uart`](../../../drivers/udi_nrf51_uart/PROVENANCE.md) | `nrf51_soc.uart`, and a model in the test |

    make check-qtest GROUP=nrf51

**GPIO.** The test sees all 32 pins from outside, as qtest's interrupt lines, and drives
them. Outputs follow single and random writes. Inputs follow pulls and 40 patterns.
Binding and unbinding change no pin. Impossible requests are refused, and twelve
requests at once are served in order. A pin that becomes an output has its level first.

**Timer.** Repeating and single periods from 100 us on, the registers and the time of each
expiry, READ, STOP, late interrupts, unbinding with requests outstanding, a period
of days, two timers at once, and two timers on one interrupt line.

**Random numbers.** QEMU gets a seed, so the bytes are the generator's sequence and none may
be missing or appear twice. The generator only runs for a request. A stuck source, a
value that is no byte, silence, twelve requests at once, silence while others wait, and
unbinding during a request. The driver reads each value before it clears its flag.

**Flash.** The content comes from a file. All 256 KiB are read, pages are erased, 100 random
writes go in, some over others, and after each one the test reads the pages past the driver.
A write that needs an erase changes nothing, and neither do 17 impossible requests. Words that
are right already are not written. A slow
and a stuck controller, memory that does not take a write or an erase, unbinding in
the middle of a write, and wrong descriptions.

**UART.** 1 to 4096 bytes pass each way. All 16 rates with and without parity give the
manual's register values, and ten other settings are refused. A client that reads nothing,
XON/XOFF both ways, a transmitter that is stuck, DRAIN, FLUSH, a second client, unbinding
with requests outstanding, no interrupt, a device that disappears, and nine wrong
devices or descriptions.

## The test's own models

QEMU's I2C interface is a stub with nobody on the bus: every event reads as 1. The case `twi` runs
the driver on it. `twi-bus`, `twi-errors` and `twi-choice` run on a model in `twi.c`,
with an EEPROM as the slave.

QEMU's UART sends at once, loses nothing, and has no RTS, CTS or parity. `uart-line` runs on a
model in `uart.c` in which each byte takes its time. It checks the time that bytes take,
RTS and CTS, overruns, parity errors, framing errors and breaks, and that neither a new
rate nor a new client nor the driver's start cuts off a byte.

Both were written from the reference manual by the author of the drivers, and count what the manual
forbids. That the I2C interface needs a RESUME before the STOP after an error is not in the manual,
but in Nordic's driver. They show that the drivers do what the author read, not what the chip does.

## Faults

`make check-qtest-faults GROUP=nrf51` makes fifteen runs that must fail. Among other
things it changes pins, periods, received and sent bytes and the content of the memories, and
withholds interrupts.

## What QEMU leaves out

- All three timers have 32 bits. TIMER1 and TIMER2 of the chip have 16, and the driver
  refuses those.
- Writing and erasing the flash take no time and do not stop the CPU.
- The UART ignores all registers while it is disabled, so the case `uart` cannot see the
  driver's choice of pins. `uart-line` does.
- Standard and high drive of a pin are the same.
