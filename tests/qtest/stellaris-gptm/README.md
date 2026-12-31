# stellaris-gptm

[`udi_stellaris_gptm`](../../../drivers/udi_stellaris_gptm/PROVENANCE.md) on the timers of both
Stellaris boards, with a system clock of 50 and of 12.5 MHz. The checks are in
[`checks/timer.h`](../../../host/qtest/checks/timer.h). Times are compared with QEMU's virtual
clock, and settings with the registers.

    make check-qtest GROUP=stellaris-gptm

QEMU has no register for the counter's value. Except in `model` the test gives the driver
a value, from the load that it wrote and the virtual clock. The periods, events and
interrupts are always QEMU's.

* `lm3s6965` and `lm3s811`, on each of the seven timers: the shortest and the longest
  period, registers and events for three periods, reading while it runs, an expiry whose
  interrupt is held up, running once, stop, 18 bad requests, and unbind with six requests.
  Then two timers together.
* `model`: without help. Everything but the time within a period works.
* `long`: periods up to the longest, 85 seconds.
* `shared`: the interrupts of another device are refused.
* `gone`: the device is lost, wrong ones are refused, and it binds again.

`make check-qtest-faults GROUP=stellaris-gptm` withholds the interrupts, starts another period and
starts a timer behind the driver's back. Each run must fail.
