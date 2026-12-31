# zynqmp-rtc

[`udi_zynqmp_rtc`](../../../drivers/udi_zynqmp_rtc/PROVENANCE.md) on QEMU's `xlnx-zynmp.rtc`
of `xlnx-zcu102` and `xlnx-versal-virt`.

    make check-qtest GROUP=zynqmp-rtc

With the model alone:

* `clock`, `versal-clock`, `leap-day`, `last-second`: the clock reads the time that QEMU was
  started with and goes on from there, over the end of a February and to the last second
  that the counter holds. The battery bit and the calibration are written at bind.
* `set`: a new time is refused, because the model ignores it. What the counter cannot hold
  and a day that does not exist are refused without a write.
* `no-alarm`, `small`: without an interrupt there is a clock and no alarm. A device with too
  few registers is refused.

The model has no alarm and never interrupts. **The test plays that part of the
controller**: it compares the model's real count with the real alarm register, calls the
driver's interrupt handler, and injects what the registers would then read. This shows that the
driver does what the vendor's driver and Linux expect of the hardware, and no more:

* `set`, `versal-set`: six times are written as the count of the next second, and read back
  before and after that second has come.
* `alarms`, `versal-alarms`: an alarm comes in its second with one interrupt, and not again. An
  early interrupt is no alarm. The alarm comes at once if the clock is set past it, or if its time
  passes while it is being armed. It can be taken back and does not survive an unbind.
* `shared`: interrupts of another device are refused, also if the status shows an alarm that is
  disabled or the end of a second.
* `registers`: QEMU's trace of register writes shows their order at bind, for a new time, an alarm
  and its interrupt, and at unbind. A status is cleared after the new time or alarm is written.
* `odd`: a device that reads as all ones is refused and not written to. A stopped
  clock is started, and its time is invalid until it is set.

`make check-qtest-faults GROUP=zynqmp-rtc` expects another day, returns another time than was
set, withholds the interrupts, and expects another order. Each run must fail.
