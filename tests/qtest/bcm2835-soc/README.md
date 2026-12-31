# bcm2835-soc

Five small parts of the Raspberry Pi's chips, on `raspi2b` and, at their old addresses, on
`raspi0`:

* [`udi_bcm2835_systimer`](../../../drivers/udi_bcm2835_systimer/PROVENANCE.md)
* [`udi_bcm2835_thermal`](../../../drivers/udi_bcm2835_thermal/PROVENANCE.md), also on `raspi3b`
* [`udi_bcm2835_mphi`](../../../drivers/udi_bcm2835_mphi/PROVENANCE.md)
* [`udi_bcm2835_dma`](../../../drivers/udi_bcm2835_dma/PROVENANCE.md)
* [`udi_bcm2835_cprman`](../../../drivers/udi_bcm2835_cprman/PROVENANCE.md)

`make check-qtest GROUP=bcm2835-soc` runs all cases.

## Cases

* `timer`: both timers, once and repeating, against QEMU's clock and the device's counter.
  `timer-wrap` lets more than an hour pass, over the end of the low half. `timer-errors` has
  counters that pass the compare value too early.
* `thermal`: the temperature by the formula of each chip. QEMU's sensor always feels the same,
  so other readings are put in the place of what the driver reads.
* `swirq`: each of the 16 signals, raised by the client and by the test in the register.
* `dma`: four channels at the same time. The test fills and compares the memory itself.
  `dma-peripheral` has the registers of the system timer as its window. `dma-dead` is a channel
  that no reset stops.
* `clocks`: the rate of each clock, after a reset and with other registers, against the
  frequency in QEMU's trace. `clocks-control` sets nine rates on each of 23 clocks, and compares
  them with the best that a search of all dividers finds. `clocks-refused` has wrong grants and
  requests.

The cases that end in `-errors`, and `clocks-control`, also have registers that are gone, unbind
with work outstanding and a new bind. Those that end in `-choice` have nodes that the driver
must refuse next to a good one.

## What the models cannot do

* The DMA model finishes within the write that starts it, never fails, and moves whole words.
  Errors, a busy channel and its reset are bytes that the test puts in the place of those read.
* In QEMU 8.2.2 a write to a clock generator updates the frequency of another one, because an
  offset is counted in words where bytes are meant. The test makes it look at the right one
  afterwards. That is not possible for a few that run from the oscillator, so there only the
  registers are checked. The output says how many were seen.
* The model has other frequencies than hardware for clocks behind a divider of 0 (255 instead of
  256), for V3D (no divider), for DSI0E (another selector before it), and for VEC if it runs
  from PLL H. The test does not compare those.
* Generators stop at once. One that takes its time is put in the place of the register.

## Faults

`make check-qtest-faults GROUP=bcm2835-soc` withholds the interrupts, expects another period,
temperature or rate, raises another signal, or changes the memory. Each run must fail.
