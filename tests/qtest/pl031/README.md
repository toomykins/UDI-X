# pl031

[`udi_pl031`](../../../drivers/udi_pl031/PROVENANCE.md) on three Arm boards: `versatilepb`,
`vexpress-a9` and `integratorcp`.

    make check-qtest GROUP=pl031

* The clock reads the time that QEMU was started with. Six times from 1970 to the
  last one that the counter holds are written as the expected count and read
  back. One second more is refused.
* The time of a clock that stood still (injected) is not valid until it is set.
* An alarm comes at its time with one interrupt. An interrupt that comes early
  is no alarm, and the device is armed again.
* An armed alarm follows when the clock is set, comes at once if its time is
  past, can be taken back and does not survive an unbind.
* If the alarm's time passes while it is being armed, it still comes, after the
  answer to the request. The old time for this is injected.
* An interrupt that is not the device's is refused.
* A device by another designer (injected) and one without identification registers
  are refused. Without an interrupt there is a clock and no alarm.

The model always runs, whatever RTCCR says, and takes a new time at once.

`make check-qtest-faults GROUP=pl031` expects another day, and withholds the
interrupts. Both must fail.

The checks that both clocks share are in
[`checks/clock.h`](../../../host/qtest/checks/clock.h). Suspend is tested in the
[guest](../../../host/minikernel/groups/pl031/README.md) only.
