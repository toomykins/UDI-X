# udi_bcm2835_thermal

The temperature sensor of the BCM2835, BCM2836 and BCM2837 (`brcm,bcm2835-thermal`,
`brcm,bcm2836-thermal`, `brcm,bcm2837-thermal`).

## Sources

The code is original. Broadcom's BCM2835 peripherals manual does not describe the sensor. The
hardware facts come from

* Linux 6.17's `drivers/thermal/broadcom/bcm2835_thermal.c`, for the registers, the usual values
  of the control register and the formula,
* Linux 6.17's device trees `bcm283x.dtsi`, `bcm2835.dtsi`, `bcm2836.dtsi` and `bcm2837.dtsi`,
  for the names and the offset of each chip,
* QEMU's `hw/misc/bcm2835_thermal.c`.

No Linux or QEMU code was copied.

## Interface

A `udi_gio` child with the operations of
[`../common/hwmon/hwmon_gio.h`](../common/hwmon/hwmon_gio.h), a draft: one temperature in 0.001
degrees, without limits. [`../common/platform/plat_dev.c`](../common/platform/plat_dev.h) and
`../common/gio/gio_children.c` do what has nothing to do with the sensor.

Open question: UDI has no metalanguage for sensors.

## Behaviour

* 407 - 0.538 * reading, or 412 - 0.538 * reading on the BCM2837.
* A sensor that runs is used as it is. One that is in reset is started at bind and put back at
  unbind.
* A reading that is not valid is tried again for 20 ms, then the answer has `HWMON_FAULT`.

## Tests

`make check-qtest GROUP=bcm2835-soc` with QEMU 8.2.2: `raspi0`, `raspi2b` and `raspi3b`. See the
[test](../../tests/qtest/bcm2835-soc/README.md).

## Limits

* Never run on hardware.
* The trip point and the interrupt of the sensor are not used.
* The BCM2711 has another sensor.
