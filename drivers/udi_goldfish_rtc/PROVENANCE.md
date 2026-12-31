# udi_goldfish_rtc provenance

Original UDI-X code under BSD-3-Clause. No code was copied.

`goldfish_rtc.c` has the registers of the clock of Google's Goldfish virtual
platform. [`drivers/common/countrtc`](../common/countrtc/countrtc.h) is the rest
of the driver, shared with [`udi_pl031`](../udi_pl031/PROVENANCE.md).

Hardware facts come from:

* `GOLDFISH-VIRTUAL-HARDWARE.TXT` of the Android emulator (public): the order of
  the accesses, the latch and the sign of the time. It describes the first
  version of the device, whose alarm does nothing
* Linux's `rtc-goldfish.c` and `timer-goldfish.h` (GPL, read for facts only):
  the registers from 0x10 on
* QEMU's `hw/rtc/goldfish_rtc.c` (GPL, read for facts only)

## Interface

The draft `udi_x_rtc` 0.91. Times are in milliseconds from 1970-01-01 00:00:00
to 2262-04-11 23:47:16 UTC, all that a signed 64-bit count of nanoseconds holds.
A negative time is reported as invalid. An alarm is set for a whole second and
can be any time ahead.

The draft does not say what becomes of an armed alarm when the clock is set.
Here it stays, and comes at once if the new time is past it. QEMU's device keeps
such an alarm for the old time, so the driver arms it again.

The device binds with `compatible` "google,goldfish-rtc". It has no
identification. If the alarm registers do not hold what is written, it is a clock
without alarm, and if the time reads as zeroes or ones as well, there is no
device. The attribute `plat_big_endian`, the device tree's `big-endian`, selects
the byte order. QEMU's m68k `virt` board needs it and describes its devices
without a device tree, so an environment has to add it there.

## Tested

QEMU 8.2.2:

* `make check-goldfish-rtc-rv64` runs a
  [guest](../../host/minikernel/groups/goldfish-rtc/README.md) on the RV64 `virt`
  board.
* `make check-qtest GROUP=goldfish-rtc` uses the `virt` boards of m68k and
  OpenRISC. In the full source, `tests/qtest/goldfish-rtc/README.md` has the checks.

The device exists only in emulators. Google's own was not tried.

## Limits

* No register shows a pending interrupt. The driver takes one for its own if the
  interrupt is enabled and the alarm no longer runs. It enables it only
  together with an alarm.
* SET_WAKE is not supported. An armed alarm stays armed during a suspend.
* A failed register access gives an error, or a STATE_LOST event if an alarm was
  armed. No test reaches this, because no host here can make an access fail.
* The same model on RV32 `virt` and MIPS `loongson3-virt`, and the second clock
  of m68k `virt`, were not tried.
