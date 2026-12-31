# cadence-ttc

[`udi_cadence_ttc`](../../../drivers/udi_cadence_ttc/PROVENANCE.md) on QEMU's `cadence_ttc`: the
two of `xilinx-zynq-a9` and the four of `xlnx-zcu102`. Times are compared with QEMU's virtual
clock, and settings with the registers.

    make check-qtest GROUP=cadence-ttc

`zynq`, `zynq-aarch64` on all six timers, `zcu102` on one or two of each TTC:

* Fourteen periods from 10 us to 32 s have the right prescaler and interval, and are reported
  as the hardware rounds them. The shortest and the longest work, and no others.
* Periods of 100 us, 1 ms, 3 ms and 16 ms give the right number of events, with one interrupt
  each, at the right time.
* Read every 37 to 86 us, number times period plus time never goes back and is never more
  than a tick off.
* An expiry whose interrupt is held up is counted by READ, and only once. READ also gets the
  time right if the timer expires meanwhile.
* A timer that runs once gives one event and is off. START drops an old expiry, and begins
  from zero. STOP stops.
* 17 bad requests change nothing.
* All timers run together. Interrupts outrun the driver's region: one expiry is missed, and
  the timer goes on. Unbind answers eight requests and leaves all timers off.

`zynq-long` has periods of 256 ms, 4 s and 16 s. `gone` loses the device, refuses seven wrong
ones and binds again. `shared` has another device on the interrupt line.

`make check-qtest-faults GROUP=cadence-ttc` starts another period, starts a timer behind
the driver's back, and withholds the interrupts. Each run must fail.

About the model:

* It counts at 133 MHz on every board.
* It has a defect. If a timer expires at a time that is not a whole nanosecond, it sets its
  alarm for the present again and again. A running guest does not notice, but here the clock
  stands still meanwhile, and QEMU hangs. So the periods that expire are whole numbers of
  microseconds, chosen to be a whole number of ticks. Past 131 ms the model rounds
  more, and the test lets time pass in steps of 64 ms.
* The counters have 16 bits on the ZynqMP too, where real ones have 32.
