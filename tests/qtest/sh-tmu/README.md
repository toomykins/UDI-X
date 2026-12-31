# sh-tmu

[`udi_sh_tmu`](../../../drivers/udi_sh_tmu/PROVENANCE.md) on both timer units of the
SH7751R of `r2d`, with three and two timers. Times are compared with QEMU's virtual
clock, and settings with the registers.

    make check-qtest GROUP=sh-tmu

`r2d` and `r2d-eb`, the big-endian board, on each of the five timers:

* The shortest and the longest period (20 hours) are accepted, and no others.
* Nine long periods at the limits of the prescalers have the right prescaler and count.
* Periods of 100 us, 1 ms and 7.654321 ms are set right, are reported as the hardware
  rounds them, and give the right number of events, for the right timer and in time.
* A timer that runs once gives one event and is off. START drops an old expiry.

On one timer of each unit, as the code is the same:

* Read every 37 to 86 us, number times period plus time never goes back and keeps up
  with the virtual clock. A counter value that cannot be is not taken for a time.
* An expiry whose interrupt is held up is counted by READ, and only once.
  READ also gets the time right if the timer expires meanwhile.
* START begins from zero, STOP stops, and 17 bad requests change nothing.

An interrupt of another device on the line is not claimed. Then all five run together and expire as often as they should, one stops without
disturbing the others, and unbind answers six requests and leaves all of them off.

`long` has periods of 200 ms and 4 s. `lines` finds in the trace of QEMU's interrupt
controller that each timer raises its own interrupt there and no other. `gone` loses
the device, refuses eight wrong ones and binds again.

`make check-qtest-faults GROUP=sh-tmu` withholds the interrupts, starts another
period and starts a timer behind the driver's back. Each run must fail.

QEMU's timer unit is not a device of its own, so there is no output that qtest can
intercept. The host sees an interrupt by the timer's flag and enable, which is when the
model raises the line. In QEMU a period is one tick shorter than in the manual, and
the test allows for that. The long periods are set and read back but not waited for.
The model has no input capture.
