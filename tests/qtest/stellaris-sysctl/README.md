# stellaris-sysctl

[`udi_stellaris_sysctl`](../../../drivers/udi_stellaris_sysctl/PROVENANCE.md) on both Stellaris
boards, with four consumers of clocks and four of resets. The test reads the registers
itself.

    make check-qtest GROUP=stellaris-sysctl

* `lm3s6965` and `lm3s811`:
  * the rate of the system clock and of the PWM unit for 14 and 3 settings of the
    registers. Where QEMU follows them, a timer of the board has to count at that rate,
  * all 27 and 16 gates switch their own bit only, and the other numbers up to 95 are
    refused,
  * a clock with two holders, and wrong grants and requests.
* `resets`: QEMU does not have them, which the driver notices. Then the same checks for the
  27 resets with registers that the test puts in their place.
* `errors`: a gate that does not open, registers of all ones, unbind while two consumers
  hold eight clocks each and eight requests wait, and two devices that do not answer.
* `refused`: too few registers and another name.

`make check-qtest-faults GROUP=stellaris-sysctl` gives the consumer another clock than the test
looks at, or the system another divider. Each run must fail.
