# udi_hwmon_i2c

Sensors on an I2C bus, below [`udi_i2cbus`](../udi_i2cbus/PROVENANCE.md):

| Chip | Name | Channels |
|---|---|---|
| TI TMP105 | `ti,tmp105` | temperature |
| TI TMP421, TMP422, TMP423 | `ti,tmp421` and so on | 2, 3 or 4 temperatures, the first is the chip's own |
| Microchip EMC1413, EMC1414 | `microchip,emc1413`, `microchip,emc1414` | 3 or 4 temperatures, the first is the chip's own |
| Infineon DPS310 | `infineon,dps310` | temperature, air pressure |
| ST LSM303DLHC | `st,lsm303dlhc-magn` | magnetic flux density in X, Y and Z |

## Sources

The code is original. The hardware facts come from

* the datasheets: TMP105 (SLLS648D), TMP421/422/423 (2012), EMC1413/EMC1414 (DS20005274A),
  DPS310 (V1.0) and LSM303DLHC (DocID018771),
* Linux 6.17: the names, and register 0x32 of the DPS310 (`dps310.c`), which the datasheet
  leaves out,
* QEMU 8.2.2's models in `hw/sensor`, for what they do.

No Linux or QEMU code was copied.

## Interface

One `udi_gio` child for a chip, with the operations in
[`../common/hwmon/hwmon_gio.h`](../common/hwmon/hwmon_gio.h), a draft of version 0.9 that is
meant for other sensors too. Open questions: whether sensors deserve a metalanguage, how a
client learns what a channel is for on a board, and events for limits.

## Behaviour

* Each request reads the chip. The chips measure all the time, so a value is as old as one
  period of the chip, 0.25 s for most.
* The driver wakes up a chip that is shut down, enables all its channels and waits for the
  first results. Unbind writes the old configuration back. A DPS310 is reset at bind and
  stopped at unbind.
* The TMP105 is set to 12 bits. The range of the others stays as the firmware has it. In its
  standard range an EMC1413 cannot measure below 0 degrees.
* The TMP105 and the EMC1413 have limits. They stay when the driver goes. What their alert
  pins do is up to the firmware, and the driver takes no interrupts.
* The formulas of the DPS310 are evaluated with 32-bit integers, exact to 0.001 Pa and
  0.001 degrees.
* The TMP42x, EMC141x and LSM303DLHC are recognised by their IDs. The TMP105 has none. The
  DPS310 has one, but QEMU does not, so the driver checks that it gets ready, has a
  calibration and delivers results.

## Tests

`make check-qtest GROUP=i2c-clients` with QEMU 8.2.2: `tmp105`, `tmp421`, `tmp422`,
`tmp423`, `emc1413`, `emc1414`, `dps310` and `lsm303dlhc_mag` on `ast2600-evb`, and four of
them on `orangepi-pc`. See the [test](../../tests/qtest/i2c-clients/README.md).

## Limits

* Never run on hardware.
* A DPS310 without bit 1 in register 0x32 is refused. Linux corrects the temperature of
  such chips with a sequence that no document explains.
* Not tested, as the models do not have them: the extended range, standby and fractional
  limits of the EMC141x. A disabled or slow conversion rate is not changed.
* The accelerometer of the LSM303DLHC is another slave, and its temperature has no known
  offset. Neither is supported.
