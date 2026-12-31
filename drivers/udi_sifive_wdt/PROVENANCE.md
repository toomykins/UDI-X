# udi_sifive_wdt provenance

Original code for this port (BSD-3-Clause): the watchdog in the always-on (AON) block of
SiFive's FE310, as a provider of the `udi_x_wdt` 0x091 draft. The skeleton comes from
this project's `drivers/udi_sifive_pwm`.

## Sources

- SiFive, "FE310-G000 Manual", chapters 12 to 14.
- SiFive's Freedom E SDK, for the name `sifive,aon0` in its device trees. Linux has no
  binding for this block.
- QEMU's `hw/misc/sifive_e_aon.c`, read for what the model leaves out. No code was taken
  from it.

## What the platform has to provide

- Register set 0, at least 0x148 bytes, 32-bit accesses.
- `plat_clock_frequency`, optional: the low-frequency clock, 1 kHz to 1 MHz. The default
  is 32768 Hz. The FE310's internal oscillator is not exact, and neither are the times
  then.

## Behaviour

- Times are 10 ms to 65535 s at 32768 Hz. The provider picks the shortest that is not
  below the request, in steps of one tick up to 2 s and 1 s at the end of the range.
- START makes the watchdog count while the CPU sleeps too.
- The registers are read back after each request. If they differ, the request fails with
  `UDI_STAT_HW_PROBLEM`.
- The driver does not use the interrupt, because it comes together with the reset.
- A watchdog that counts without being allowed to reset the chip is somebody's timer. The
  driver reports it as not running and leaves it alone until START, STOP or SET_TIMEOUT.
- The cause of the last reset comes from `pmucause`. After a wakeup from sleep it is
  unknown.
- Suspend stops the watchdog, and resume starts it again.

## Limits

- The real-time clock and the power management in the same block have no driver. They
  share the register set, so they would have to become part of this one.

## Public test

`make check-qtest GROUP=sifive` runs this driver on QEMU's `sifive_e`. See its
[README](../../tests/qtest/sifive/README.md). Suspend and resume are not tested. The model
has no `pmucause`, so the test supplies its values.

The driver has not run on real hardware.
