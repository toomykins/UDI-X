# udi_sifive_pwm provenance

Original code for this port (BSD-3-Clause): the pulse width modulator of SiFive's
FE310, FU540 and FU740 as a `udi_gio` provider with the operations of
[`pwm_gio.h`](../common/pwm/pwm_gio.h), which was written with it. The skeleton comes
from this project's `drivers/udi_sifive_gpio`.

## Sources

- SiFive, "FU540-C000 Manual" v1.0, chapter 14, and "FE310-G000 Manual".
- Linux's binding `pwm-sifive.yaml`, for the names. No code was taken from Linux.
- QEMU's `hw/timer/sifive_pwm.c`, read for what the model leaves out. No code was taken
  from it.

## What the platform has to provide

- Register set 0, at least 0x30 bytes, 32-bit accesses.
- `plat_clock_frequency`: tlclk, from 1 kHz to 1 GHz. The driver does not notice when it
  changes later.

## Behaviour

- Comparator 0 sets the period. The other three are outputs 1 to 3.
- The high part of an output is the end of the period, as the comparators give it. The
  GPIO controller can invert a pin if the board needs it otherwise.
- The period has up to 16 significant bits. Longer ones use the scaler and are rounded
  down.
- `pwmdeglitch` is set, so a new high time takes effect without an extra edge.
- A wave that runs once uses `pwmenoneshot`. A timer finds its end, so the answer can be
  some microseconds late.
- The driver does not use the interrupts. The interrupt lines are the outputs of the
  comparators and cannot be masked in the device, so one of them would interrupt
  in every period.

## Open questions

- Whether PWM deserves its own metalanguage. `drivers/udi_tegra_pwm` has a private use of
  `udi_gio` with 17 brightness levels. It could move to `pwm_gio.h`.

## Limits

- No centered or ganged waves. If firmware set one up, PWM_GIO_OP_STATE says so.
- The FE310's PWM 0 has comparators of 8 bits. The driver needs 16 and answers
  PWM_GIO_OP_RUN there with UDI_STAT_HW_PROBLEM. It cannot test this at bind without
  disturbing an output.

## Public test

`make check-qtest GROUP=sifive` runs this driver on both PWMs of QEMU's `sifive_u`. See
its [README](../../tests/qtest/sifive/README.md).

The driver has not run on real hardware.
