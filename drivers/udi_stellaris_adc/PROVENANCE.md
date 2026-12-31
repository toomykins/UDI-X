# udi_stellaris_adc

The analog-to-digital converter of the Stellaris LM3S microcontrollers of Luminary Micro,
later TI. It matches `compatible` `ti,lm3s-adc`, a name of this project's: there is no
device tree binding for it.

## Sources

The code is original. The hardware facts come from

* "Stellaris LM3S6965 Microcontroller Data Sheet", TI, SPMS144I, revision of July 2014,
  chapter 11, and chapter 9 for the timer;
* the converter in `hw/arm/stellaris.c` in QEMU, read to learn what the model does and
  leaves out. No QEMU code was copied.

## Interface

A `udi_gio` child with the operations of [`hwmon_gio.h`](../common/hwmon/hwmon_gio.h), a draft of
version 0.9. Channels 0 to 3 are the voltages at the inputs, with the internal reference
of 3 V, and channel 4 is the temperature of the chip. `HWMON_VOLTAGE` was added to the
draft for this driver.

The driver is on the platform bus: register set 0 and interrupt 0, that of sequencer 0.
If there is a register set 1, it is a timer module (GPTM) that belongs to this driver and
starts the converter. `plat_clock_frequency` is then the system clock, 50 MHz if missing.
Without it the driver starts the converter with ADCPSSI, the usual way on hardware.

## Behaviour

* A request is one sample of sequencer 0, averaged by the hardware from 16. The interrupt
  ends it. Without one the driver looks after 5, 10 and 15 ms, and then answers
  `UDI_STAT_HW_PROBLEM`.
* The highest number, 1023, stands for 3 V and all above it. It is `HWMON_RANGE`.
* The converter is off between requests. The driver takes all of it.
* Clock gating, the sample rate and the PLL, which the converter needs, are left to
  firmware. [`udi_stellaris_sysctl`](../udi_stellaris_sysctl/PROVENANCE.md) can switch the clock.

## Limits

* Never run on hardware.
* QEMU's converter only starts by a timer and only with sequence control 6. It gives
  numbers from 512 to 519 for every input and also for the temperature. ADCPSSI has no
  effect there: that way ran only with a stand-in in the test.
* Differential inputs, sequences, continuous sampling and the comparators are not offered.
* Four inputs are assumed. Some parts have fewer or more.

Open question: whether general converters should get an interface of their own, with raw
numbers and sampling at a rate, instead of the one for sensors.

## Tests

`make check-qtest GROUP=stellaris-adc` with QEMU 8.2.2, device `stellaris-adc` on `lm3s6965evb` and
`lm3s811evb`. See the [test](../../tests/qtest/stellaris-adc/README.md).
