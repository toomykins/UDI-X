# udi_zynqmp_rtc provenance

Original UDI-X code under BSD-3-Clause. No code was copied.

`zynqmp_rtc.c` has the registers of the real-time clock in Xilinx's (AMD's) Zynq
UltraScale+ and Versal chips. [`drivers/common/countrtc`](../common/countrtc/countrtc.h) is the
rest of the driver, shared with [`udi_pl031`](../udi_pl031/PROVENANCE.md).

Hardware facts come from:

* Xilinx's bare-metal driver `rtcpsu` (MIT, embeddedsw on GitHub, read for facts only):
  registers, their reset values, that a new time is taken a second later, and the
  battery and oscillator bits
* Linux 6.17's `rtc-zynqmp.c` and its binding (GPL, read for facts only): the same, the
  default calibration, and that the status of the alarm lasts for its second
* QEMU 9.2's `hw/rtc/xlnx-zynqmp-rtc.c` (MIT, read for facts only)

The register reference UG1087 and the manual UG1085 were not at hand.

## Interface

The draft `udi_x_rtc` 0.91. Times are whole seconds from 1970-01-01 00:00:00 to
2106-02-07 06:28:15 UTC, all that the counter holds.

The device binds with `compatible` "xlnx,zynqmp-rtc", which Versal device trees name too.
Interrupt 0 is the alarm's. Interrupt 1, once a second, is not used. No register
identifies the device. The bind only fails if the control register reads as all ones.

## Behaviour

* The counter takes a new time when its current second ends. The driver writes the time
  of that moment, and answers with the time that was set until the seconds status shows
  that it has come.
* SET_TIME reads the new time back. If the device did not take it, the answer is
  `UDI_STAT_HW_PROBLEM`. That SET_TIME_READ shows it at once is an assumption: Linux and
  Xilinx read it there, but only for a GET_TIME that comes later.
* Bind switches the clock to the battery for when power fails, turns the interrupts off,
  and writes the default calibration of 0x7fff if there is none. A clock without a
  calibration probably has no useful time either. The driver does not report that,
  as QEMU's clock has none and a good time.
* If the oscillator is off, the driver starts it, and the time is invalid until it is set.

## Tested

QEMU 8.2.2: `make check-qtest GROUP=zynqmp-rtc` uses `xlnx-zcu102` and
`xlnx-versal-virt`. In the full source, `tests/qtest/zynqmp-rtc/README.md` has the checks.

QEMU's clock only counts. It takes no new time and has no alarm, so on QEMU SET_TIME
fails, and an alarm is accepted and never comes. The driver cannot tell. (SET_TIME_READ returns
the count there, so the time of one second ago passes as set, and goes on from there.) Both work only against
registers and interrupts that the test makes up.

Never tested on real hardware.

## Limits

* SET_WAKE and SET_OFFSET (the calibration) are not supported.
* Suspend and resume are only tested with `udi_pl031`, which has the same code for it.
* A time that other software set less than a second before the bind is not seen until its
  second ends.
* The device tree's `calibration` is ignored. It is deprecated.
