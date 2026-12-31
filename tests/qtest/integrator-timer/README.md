# integrator-timer

[`udi_integrator_timer`](../../../drivers/udi_integrator_timer/PROVENANCE.md) on the three
timers of `integratorcp`, QEMU's `integrator_pit`. Times are compared with QEMU's virtual
clock and settings with the registers.

    make check-qtest GROUP=integrator-timer

* `timers`, for each of the three:
  * the shortest and the longest period, and that others are refused,
  * four periods from 0.1 to 7.65 ms: the load register, the time that several expiries
    take, and one interrupt for each,
  * time read 1000 times: it never goes back and is at most 5 us off. An expiry counts
    before its interrupt, also during a read, and only once,
  * a timer that runs once stops by itself. If its interrupt is held up and the timer
    started again, the old expiry is not counted,
  * START, STOP and 15 bad requests.

  Then all three run at once, reads of all ones make requests fail, an interrupt
  of another device is not claimed, and an unbind with twelve requests and running timers
  leaves them off.
* `slow`: 0.2, 4 and 100 seconds.
* `probe`: no interrupt, too few registers, no clock, one that is too fast, nothing at the
  address, and a register that keeps nothing are refused.

`make check-qtest-faults GROUP=integrator-timer` asks for another period, restarts a
stopped timer and withholds the interrupts. Each run must fail.

The first timer has 40 MHz in the model and 25 MHz in the device tree of the board. The
host completes a register access at once, so no request is ever in the hardware
when the unbind comes. The host sees an interrupt up to one step of its clock late, 0.1 ms in
`timers`.
