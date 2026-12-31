# ls7a-rtc

[`udi_ls7a_rtc`](../../../drivers/udi_ls7a_rtc/PROVENANCE.md) on the `virt` board of
loongarch64.

    make check-qtest GROUP=ls7a-rtc

* The clock reads the time that QEMU was started with. Times from 1970 to 2099 are
  set: the test compares what the driver writes with the expected register
  values, and then the time that it reads. 2100 is refused.
* A year that ends between the reads of the two registers (injected) gives no
  wrong time. Impossible dates (injected) are not valid. A write that never ends
  (injected) only delays the request.
* An alarm comes at its time with one interrupt, also in the next year and
  where the six bits of the year begin again. An early interrupt is no alarm.
  The interrupt handler clears the match register, before the driver runs.
* An armed alarm stays when the clock is set, comes at once if its time is past,
  can be taken back and does not survive an unbind. One that the device lost during
  a suspend is armed again.
* An interrupt that is not the device's is refused, also with an alarm 31 years
  ahead. More than that is no valid alarm.
* A clock that stands still is started, and its time is not valid until it is set.
* The driver does not bind if nothing answers, the clock does not start or the
  window is too small. Without an interrupt there is a clock and no alarm.

`make check-qtest-faults GROUP=ls7a-rtc` expects another day, and withholds the
interrupts. Both must fail.

## What QEMU 8.2.2 does not do

* **The interrupt line is the test's, not QEMU's.** QEMU raises the line when the
  clock is started and never lowers it; `model-line` shows this. The other cases
  raise the line while the match register is set and its time has come, so
  they test the driver against the registers and not the model's interrupt.
* When a time is set, QEMU takes the difference to the host's clock, even with
  `-rtc clock=vm`. So a time read after that is off by the real time that has
  passed. The test allows 120 s for it, where it reads a time that the driver
  set. The written values are compared exactly.
