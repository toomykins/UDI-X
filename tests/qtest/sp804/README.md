# sp804

[`udi_sp804`](../../../drivers/udi_sp804/PROVENANCE.md) on the two SP804 of `versatilepb`, the
three of `vexpress-a9` and the one of `highbank`, which counts 150 MHz instead of 1 MHz.
The checks are in [`checks/timer.h`](../../../host/qtest/checks/timer.h). Times are
compared with QEMU's virtual clock, and settings with the registers.

    make check-qtest GROUP=sp804

`versatilepb`, `vexpress-a9` and `highbank`, on each of the twelve timers:

* The shortest and the longest period work, and no others.
* Periods of 100 us, 1 ms and 7.654321 ms have the right registers, are reported as
  the hardware rounds them, and give the right number of events in time. A single
  period is not over 10 us before its time and is over 10 us after it.
* Read every 37 to 86 us, number times period plus time never goes back and keeps up
  with the virtual clock. A counter value that cannot be is not believed.
* An expiry whose interrupt is held up is counted by READ, and only once. READ also
  gets the time right if the timer expires meanwhile.
* A timer that runs once gives one event and is off. START drops an old expiry.
* START begins from zero, STOP stops, and 18 bad requests change nothing.
* Unbind answers six requests and leaves all timers off.

`versatilepb` also runs two timers together, of one device and of two, and lets both timers
of a device expire during one interrupt. `versatilepb-long` and `highbank-long` have periods
on both sides of the point where the prescaler is needed, and up to the longest, of 12
days and 2 hours. `shared` refuses the interrupts of another device. `gone` loses the
device, refuses fifteen wrong ones and binds again.

`make check-qtest-faults GROUP=sp804` withholds the interrupts, starts another period and
starts a timer behind the driver's back. Each run must fail.

The model cuts the rate of the counter to whole hertz behind the prescaler, 3906 Hz
instead of 3906.25. The checks allow for just that.
