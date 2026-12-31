# udi_ls7a_rtc provenance

Original UDI-X code under BSD-3-Clause. No code was copied.

`ls7a_rtc.c` has the registers of the real-time clock in Loongson's LS7A
bridge. [`drivers/common/countrtc`](../common/countrtc/countrtc.h) is the rest of
the driver, shared with [`udi_pl031`](../udi_pl031/PROVENANCE.md) and
[`udi_goldfish_rtc`](../udi_goldfish_rtc/PROVENANCE.md).

Hardware facts come from:

* The [Loongson 7A1000 user manual](https://loongson.github.io/LoongArch-Documentation/Loongson-7A1000-usermanual-EN.html),
  chapter "RTC": the registers, their fields and the write status bits
* Linux's `rtc-loongson.c` and device tree binding (GPL, read for facts only):
  the year counts from 1900, and the match register has to be cleared to
  take back an interrupt
* QEMU's `hw/rtc/ls7a_rtc.c` (GPL, read for facts only)

## Interface

The draft `udi_x_rtc` 0.91. The device has a calendar ("TOY") with three match
registers, and a 32-bit counter. The driver uses the calendar and its first match
register. The rest is left alone, except that a stopped calendar is started and
its trim register set to 0.

Times are in whole seconds from 1970 to 2099. The manual does not say whether 2100
is a leap year for the device. The match register has six bits of the year. The
driver takes an alarm up to 31 years of 365 days ahead, less than half of those
64 years, so that an interrupt handler can tell whether its time has come.

The device binds with `compatible` "loongson,ls7a-rtc". It has no identification.
If its control register reads as ones, or the calendar does not start, the
driver does not bind. Without an interrupt it is a clock without alarm.

## Tested

QEMU 8.2.2, `-M virt` of loongarch64: `make check-qtest GROUP=ls7a-rtc`. In the full
source, `tests/qtest/ls7a-rtc/README.md` has the checks. No hardware was tried.

**The alarm was not tested with QEMU's interrupt.** QEMU's model raises its line
when the calendar is started, without an alarm, and never lowers it. The test
raises and lowers the line itself, from the device's registers. The device tree
of that QEMU gives the clock no interrupt, so there it is a clock without alarm.

## Limits

* No register shows a pending interrupt. The driver takes one for its own if an
  alarm is set and its time has come.
* Clearing the match also takes some periods of 32 kHz on hardware, and the
  interrupt handler does not wait for it. The line may stay up that long, and
  the driver refuses such an interrupt.
* The manual gives status bits for writes on their way to the 32 kHz side. The
  driver waits for them, for 1 ms at most, and then goes on. QEMU's are always 0.
  The test injects ones that never go off, but nothing shows that the wait is
  long enough for hardware.
* SET_WAKE is not supported. The bits for it are in the bridge's power management
  registers. An armed alarm stays armed during a suspend.
* Only `loongson,ls7a-rtc` is matched. Linux also knows variants in the LS2K
  and LS1 chips.
