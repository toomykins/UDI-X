# udi_pmbus

Voltage regulators, supply sequencers and monitors with PMBus, below
[`udi_i2cbus`](../udi_i2cbus/PROVENANCE.md):

| Chip | Name | Channels |
|---|---|---|
| Renesas ISL69259, ISL69260, RAA229004 | `renesas,isl69259`, `isil,isl69260`, `renesas,raa229004` | Page 0: input voltage, output voltage, input current, output current, input power, output power, 3 temperatures. Page 1: the same without input voltage and second temperature |
| Renesas RAA228000 | `renesas,raa228000` | As page 0 above |
| Analog Devices ADM1266 | `adi,adm1266` | 17 voltages |
| Analog Devices ADM1272 | `adi,adm1272` | Input voltage, output voltage, current, power, temperature |
| Maxim MAX31785 | `maxim,max31785` | Up to 6 fans, 11 temperatures, 6 voltages |
| Maxim MAX34451 | `maxim,max34451` | Up to 16 voltages or currents, 5 temperatures |

[`pmbus.c`](pmbus.c) has what all share, [`number.c`](number.c) the number formats and
[`chips.c`](chips.c) a table and the identification for each chip.

## Sources

The code is original. The hardware facts come from

* Linux 6.17, `drivers/hwmon/pmbus`: the commands, number formats and status bits of PMBus
  (its specification, part II, was not at hand either), the names, the coefficients of each chip, the ranges of
  the ADM1272 and that it must stop to change them, the pauses that the Maxim chips need, the
  channel types of the MAX34451 and that its older revisions have two limits swapped,
* QEMU's models in `hw/sensor` (read in version 9.2, checked by running 8.2.2): the identification
  codes, and what they do.

No Linux or QEMU code was copied. The manufacturers' datasheets could not be fetched when
this was written, so nothing here was compared with them. That matters for these points:

* The Renesas chips are recognised by PMBus revision 1.3 and the number format only. They have
  an `IC_DEVICE_ID`, but of the four QEMU has it for the ISL69259 alone, and Linux does not check it.
* A Maxim temperature of 0x7FFF, 327.67 degrees, counts as a missing sensor.
* Voltages of the MAX31785 are taken as millivolts. Linux has other coefficients for them, which
  make volts of the same numbers. An example in the datasheet, quoted by a search engine, has
  0x0D89 for a voltage in mV. This is 3465, a usual limit for 3.3 V.

## Interface

One `udi_gio` child for a chip, with the operations in
[`../common/hwmon/hwmon_gio.h`](../common/hwmon/hwmon_gio.h) and those in
[`pmbus_gio.h`](pmbus_gio.h): page and command of a channel, status, clearing it, and fan
control. Both are drafts of version 0.9. Open questions: whether sensors and regulators deserve a
metalanguage, whether status and fans belong into `hwmon_gio.h`, and how a client learns what a
channel is for on a board.

## Behaviour

* Each request reads the chip. The page is sent every time, because a chip forgets it when it
  loses power.
* Only limits that warn can be read and set. Those for faults switch supplies off. A limit is
  read back, because a write protected chip accepts the write and ignores it. It stays when the
  driver goes.
* The driver never switches a supply, and does not change a voltage or store anything in a chip's
  permanent memory.
* ADM1272: all its measurements are switched on, unless the board wants the chip left alone.
  The old configuration comes back at unbind.
* MAX31785: a fan that the firmware has not enabled is no channel. What was set for a fan before
  the first request to change it comes back at unbind.
* MAX34451: inputs that are off or used for signals are no channels. If its revision cannot be
  read, currents have no limits.
* Before each transfer to a Maxim chip the driver waits for 1 ms. 0.25 ms are needed.
* The ADM1272 measures a current as the voltage over a resistor. The custom attribute
  `%shunt_micro_ohms` has its size, with 1000 as default like in Linux. No host in this tree can
  set it for a board yet, nor can the description of the slaves in `i2c_slave.h`.

## Tests

`make check-qtest GROUP=pmbus` with QEMU 8.2.2: `isl69259`, `isl69260`, `raa229004`, `raa228000`,
`adm1266`, `adm1272`, `max31785` and `max34451` on `ast2600-evb`, and four of them on
`orangepi-pc`. See the [test](../../tests/qtest/pmbus/README.md).

## Limits

* Never run on hardware.
* No packet error checking, and no use of the SMBALERT# line.
* Not supported: peak values, energy counters, the black boxes, the second tachometer of a
  MAX31785 fan, `READ_VMON` of the Renesas chips, and a voltage divider in front of these.
