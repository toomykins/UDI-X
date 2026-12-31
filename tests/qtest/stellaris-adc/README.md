# stellaris-adc

[`udi_stellaris_adc`](../../../drivers/udi_stellaris_adc/PROVENANCE.md) on both Stellaris boards.
The test sees each number that the driver takes from the converter and computes the
voltage or temperature itself.

    make check-qtest GROUP=stellaris-adc

* `lm3s811` and `lm3s6965`, with a timer that starts the converter: the five channels with
  QEMU's numbers, the settings of the sequencer, one interrupt for each and no waiting,
  25 numbers from the test over the whole range, one beyond it, unbind and another bind.
* `errors`: wrong requests, a lost interrupt, a sample that never comes, registers of all
  ones, unbind with four requests waiting, and three devices that do not answer.
* `software`: no timer. QEMU's converter does not start then, which the driver reports.
  After that the test plays the part of the converter.
* `refused`: too few registers, no interrupt and another name.

`make check-qtest-faults GROUP=stellaris-adc` withholds the interrupts, or expects another
reference voltage. Each run must fail.

QEMU has no real inputs: its numbers go from 512 to 519 for all of them. It takes two for
one trigger of the timer.
