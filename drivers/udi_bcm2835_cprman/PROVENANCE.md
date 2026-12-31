# udi_bcm2835_cprman

The clock manager of the BCM2835, BCM2836 and BCM2837 (`brcm,bcm2835-cprman`): five PLLs, their
16 channels and the clock generators behind them.

## Sources

The code is original. The hardware facts come from

* Linux 6.17's `drivers/clk/bcm/clk-bcm2835.c` and `include/dt-bindings/clock/bcm2835.h`, for
  the registers, the size of each divider, the sources and the numbers of the clocks,
* QEMU's `hw/misc/bcm2835_cprman.c` and `bcm2835_cprman_internals.h`, for the same, and for the
  registers after a reset.

The table in [`cprman_clocks.h`](cprman_clocks.h) was compared with Linux's by a script, and no
register, divider, hold bit or number differed. No Linux or QEMU code was copied.

## Interface

A provider of [`udi_x_clk`](../../udiref-2001-09-30/meta/clk/udi_x_clk.h), a draft of version 0.9, with a child
for each of four consumers. The numbers in a grant are those of the device tree binding.
`plat_clock_frequency` is the rate of the oscillator, 19.2 MHz if it is missing. The driver has
the same shape as `udi_sun8i_ccu`.

## Behaviour

* Every rate is worked out from the registers when it is asked for, because the firmware on the
  graphics processor changes some of them.
* PLLs, channels and the generators for the bus (VPU), the SDRAM, the system timer and the OTP
  memory are only reported. ENABLE succeeds for one that runs, and its rate cannot be set.
* The other generators can be switched and set. SET_RATE takes the oscillator or PLL D's
  peripheral channel, which the firmware leaves alone, whichever comes closer from below. A
  whole divider may exceed the request by less than 1 Hz.
* A generator is only changed when it is off and no longer busy. The driver waits 20 ms for
  that, and leaves the clock as it was if it does not stop.
* The last consumer that leaves a clock switches it off, also if the firmware had started it.
  GP1 and GP2 are such clocks: on some boards the Ethernet or the wireless chip needs them.
* If a generator has not stopped 20 ms after its last consumer left, it stays switched off and
  ends when it does. DISABLE then reports `UDI_STAT_HW_PROBLEM`.

## Tests

`make check-qtest GROUP=bcm2835-soc` with QEMU 8.2.2: `raspi0` and `raspi2b`. See the
[test](../../tests/qtest/bcm2835-soc/README.md).

## Limits

* Never run on hardware.
* The byte clocks of the DSI ports are not supported, nor are PLLs that somebody would have to
  start or set. The clock of the second DSI port and the one called DFT are not in the model.
* The noise shaper is used with one stage, for jitter that matters for audio.
* The BCM2711 has more clocks and other limits, and is not matched.
* The resets in this block belong to its other half, the power manager.
