# udi_pl031 provenance

Original UDI-X code under BSD-3-Clause. No code was copied.

`pl031.c` has the registers of the Arm PrimeCell Real Time Clock.
[`drivers/common/countrtc`](../common/countrtc/countrtc.h) is the rest of the
driver, shared with [`udi_goldfish_rtc`](../udi_goldfish_rtc/PROVENANCE.md).

Hardware facts come from:

* the PL031 technical reference manual, Arm DDI 0224C (public): registers,
  identification, the match by equality, that a second write to RTCCR resets
  the time, and that a new time takes two cycles of PCLK
* Linux's `rtc-pl031.c` (GPL, read for facts only): the variants by ST, which
  this driver refuses
* QEMU's `hw/rtc/pl031.c` (GPL, read for facts only)

The calendar is integer arithmetic on the rules of the Gregorian calendar, in
the well-known form with years that start in March.

## Interface

The draft `udi_x_rtc` 0.91. Times are whole seconds from 1970-01-01 00:00:00 to
2106-02-07 06:28:15 UTC, all that the counter holds. The last year is reported
as 2106 although it is not complete. An alarm can be any time ahead.

The draft does not say what becomes of an armed alarm when the clock is set.
Here it stays, and comes at once if the new time is past it.

The device binds with `compatible` "arm,pl031", if the identification registers
say part 0x031 by Arm. Without an interrupt in its description it is a clock
without alarm. If the clock stands still, the driver starts it and marks the
time as invalid until it is set.

## Tested

QEMU 8.2.2:

* `make check-pl031-arm64` runs a [guest](../../host/minikernel/groups/pl031/README.md)
  on the AArch64 `virt` board.
* `make check-qtest GROUP=pl031` uses `versatilepb`, `vexpress-a9` and
  `integratorcp`. In the full source, `tests/qtest/pl031/README.md` has the checks.

Never tested on real hardware.

## Limits

* SET_WAKE is not supported. An armed alarm stays armed during a suspend.
* A failed register access gives an error, or a STATE_LOST event if an alarm was
  armed. No test reaches this, because no host here can make an access fail.
* The other PL031 models of QEMU, on `highbank`, `midway` and `mps3-*`, are the
  same device. They were not tried.
