# udi_stellaris_gptm

A driver for a General-Purpose Timer Module of the Stellaris LM3S microcontrollers of
Luminary Micro, later TI. It matches `compatible` `ti,lm3s-timer`, a name of this
project's: there is no device tree binding for it.

## Sources

The code is original. [`../common/timer/timer_core.c`](../common/timer/timer_core.h) is this
project's core for timers. The hardware facts come from

* "Stellaris LM3S6965 Microcontroller Data Sheet", TI, SPMS144I, revision of July 2014,
  chapter 9;
* `hw/timer/stellaris-gptm.c` in QEMU, read to learn what the model does and leaves out.
  No QEMU code was copied.

## Interface

One `udi_gio` child with the operations of [`timer_gio.h`](../common/timer/timer_gio.h), a draft
of version 0.9: start once or repeatedly, stop, read, and an event for each expiry.

The platform node has the registers, the interrupt of timer A and `plat_clock_frequency`,
the system clock, which the timer counts. It is not optional. Periods go from 10 us, our
limit, to 2^32 clocks, 85 seconds at 50 MHz.

## Behaviour

* The two timers of 16 bits are joined into one of 32, in the one-shot or the periodic
  mode. The prescaler exists for 16 bits only.
* The period is GPTMTAILR + 1 clocks: down to 0, and one more for the reload.
* The bind stops the timer and tests its registers and its counter. There is no
  identification, so the node has to be right. Do not describe a timer that the system
  itself uses, or that starts the converter for
  [`udi_stellaris_adc`](../udi_stellaris_adc/PROVENANCE.md).
* Clock gating is left to firmware or to
  [`udi_stellaris_sysctl`](../udi_stellaris_sysctl/PROVENANCE.md).
* Capture, PWM, the real-time clock and the trigger outputs are not used.

## Limits

* Never run on hardware.
* QEMU has no GPTMTAR, the register with the counter. It reads as 0. The driver accepts
  that at bind, as everything else works, but READ then always reports the start or the
  end of a period instead of the time in it. The tests of that time use values from the
  test.
* In QEMU a period is one clock shorter than in the data sheet.

## Tests

`make check-qtest GROUP=stellaris-gptm` with QEMU 8.2.2, device `stellaris-gptm` on `lm3s6965evb`
(four) and `lm3s811evb` (three). See the [test](../../tests/qtest/stellaris-gptm/README.md).
