# udi_ds1307

A driver for the real-time clocks DS1307, DS1338 and M41T80, below
[`udi_i2cbus`](../udi_i2cbus/PROVENANCE.md).

## Sources

The code is original. The hardware facts come from

* the DS1307's datasheet,
* ST's datasheet of the M41T80, document 9074, revision 5,
* Linux 6.17's `rtc-ds1307.c` for the DS1338, whose datasheet could not be
  fetched: it differs from the DS1307 in bit 5 of the control register, OSF,
* Linux's `rtc-m41t80.c` for the device tree name,
* QEMU's `hw/rtc/ds1338.c` and `hw/rtc/m41t80.c`, for what the models do.

No Linux or QEMU code was copied.

## Interface

A `udi_x_rtc` provider, draft 0.91, for the years 2000 to 2099, in whole seconds and
without capabilities. The weekday is computed from the date. It is written to the
chip, but not believed: QEMU's M41T80 counts from 0, and the chips do not check it.

## Behaviour

* The time is read in one transfer, for which the chips hold it still. 12-hour
  values are understood, and 24-hour ones are written.
* It is invalid if the oscillator is halted (CH, ST), was so (OSF of the DS1338), or
  if the registers hold no date.
* A setting writes all registers at once, starts the oscillator, and clears OSF
  and the M41T80's century bits. Other bits of the control register stay. It is read
  back, and has to be right to 2 seconds.
* Everything is tried three times, then the answer is `UDI_STAT_HW_PROBLEM`.
* Unbind lets the transfer on the bus finish.

## Tests

`make check-qtest GROUP=i2c-rtc` with QEMU 8.2.2: `ds1338` on `orangepi-pc` and
`cubieboard`, `m41t80` on `orangepi-pc`. A plain memory at the clock's address,
`at24c-eeprom`, shows register contents that these models never have, and what a
setting writes. See the [test](../../tests/qtest/i2c-rtc/README.md).

## Limits

* Never run on hardware.
* QEMU's M41T80 ignores writes. That a setting reaches the right registers and is
  accepted is only shown with the memory.
* QEMU has no DS1307. Its profile is tested with the DS1338.
* The DS1307 and the M41T80 have no flag for a stop in the past, such as an empty
  battery. If the registers hold a date then, it is taken as valid.
* The M41T80's alarm, the DS13xx's memory, and the outputs are not used.
* The chips' many relatives differ in registers or flags and are not listed.
* Nothing is done at a suspend. A transfer that runs then may time out, and is
  repeated.
