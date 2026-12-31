# goldfish-rtc

The clock of QEMU's RV64 `virt` board through
[`udi_goldfish_rtc`](../../../../drivers/udi_goldfish_rtc/PROVENANCE.md), found in the
device tree. It starts at 2026-07-04 17:06:05 and runs on the virtual clock.

`make check-goldfish-rtc-rv64` boots twice. The first boot has these checks:

* The clock has the time that QEMU was started with.
* Three seconds by the clock are three by the CPU's counter, to the millisecond.
* Five times from 1970 to 2106 are set and read back.
* The date changes at midnight, after 28 February with and without a leap day
  and into the year 2100.
* Eleven impossible times are refused, each as a time and as an alarm, and so is
  an alarm in the past.
* An alarm comes once, not before its time and with one interrupt. So does the
  next.
* An alarm that is taken back does not come.
* With an alarm armed, the clock is set to shortly before it, which brings it
  nearer, and past it, which makes it come at once.
* While the driver is suspended, eight requests wait, two more are refused as
  too many, and an alarm is not reported. The resume brings the answers and the
  alarm.
* The driver is unbound with an alarm armed and eight requests waiting. They are
  terminated, the interrupt is off and the alarm does not come.

For seven of the times, the host converts the date itself and compares it
with the device's registers, which it reads through QEMU's monitor. The guest reads
the registers just before and after the driver does, so the comparison is
exact, except for the time the driver takes.

In the variant `deaf` the guest masks the interrupt behind the driver's back. The
alarm must not come. This shows that no timer replaces the interrupt.

The checks are in [`clock_test.c`](../common/clock_test.c) and
[`clock.py`](../common/clock.py). Failures seen with a changed driver:
not looking at the alarm after setting the clock. With the PL031, also a leap
day in 2100.
