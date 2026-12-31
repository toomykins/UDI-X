# mcf-timer

[`udi_mcf_timer`](../../../drivers/udi_mcf_timer/PROVENANCE.md) on both PITs of
`mcf5208evb` and both general-purpose timers of `an5206`, which are inside the model
`mcf5206-mbar`. Times are compared with QEMU's virtual clock, and settings with the
registers.

    make check-qtest GROUP=mcf-timer

`mcf5208` and `an5206`, on each timer:

* The shortest and the longest period work, and no others.
* Periods of 100 us, 1 ms and 7.654321 ms have the right prescaler and reference, are
  reported as the hardware rounds them, and give the right number of events in time.
* Read every 37 to 86 us, number times period plus time never goes back and keeps up
  with the virtual clock. A counter value that cannot be is not taken for a time.
* An expiry whose interrupt is held up is counted by READ, and only once.
  READ also gets the time right if the timer expires meanwhile.
* A timer that runs once gives one event and is off. START drops an old expiry.
* START begins from zero, STOP stops, and 15 bad requests change nothing.

Then both timers run together, and unbind answers six requests and leaves both off.

`mcf5208-long` and `an5206-long` have periods of 200 ms, 4 s and, for the PIT, 25 s.
`mcf5208-gone` and `an5206-gone` lose the device, refuse seven wrong ones and bind
again.

`make check-qtest-faults GROUP=mcf-timer` withholds the interrupts, starts another
period and starts a timer behind the driver's back. Each run must fail.

The interrupts are seen at the pending register of the interrupt controller, as these
timers have no output that qtest can intercept. In QEMU a period is one tick shorter
than in the manuals, and the test allows for that. The model of the MCF5206 does not
clear its counter on a reset. The driver writes the counter register, which clears it
on real hardware and starts the model's in full.
