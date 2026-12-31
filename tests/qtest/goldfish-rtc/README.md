# goldfish-rtc

[`udi_goldfish_rtc`](../../../drivers/udi_goldfish_rtc/PROVENANCE.md) on the `virt` boards of
m68k and OpenRISC. Both CPUs are big-endian. The device is big-endian on the first
and little-endian on the second.

    make check-qtest GROUP=goldfish-rtc

* The clock reads the time that QEMU was started with. Six times from 1970 to the
  last one that the counter holds are written as the expected count and read
  back. One second more is refused.
* It has milliseconds. A negative time (injected) is not valid.
* An alarm comes at its time with one interrupt. An interrupt that comes early
  is no alarm, and the device is armed again.
* An armed alarm follows when the clock is set, comes at once if its time is
  past, can be taken back and does not survive an unbind.
* If the alarm's time passes while it is being armed, it still comes, after the
  answer to the request. The old time for this is injected.
* An interrupt that is not the device's is refused.
* Without alarm registers (injected) or without an interrupt there is a clock and no
  alarm. If the time is 0 as well, the driver does not bind.

`make check-qtest-faults GROUP=goldfish-rtc` expects another day, and withholds the
interrupts. Both must fail.

The checks that both clocks share are in
[`checks/clock.h`](../../../host/qtest/checks/clock.h). Suspend is tested in the
[guest](../../../host/minikernel/groups/goldfish-rtc/README.md) only.
