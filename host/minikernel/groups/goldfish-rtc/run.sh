# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
DEV="-rtc base=2026-07-04T17:06:05,clock=vm"
DRIVE=../common/clock.py
# The guest masks the interrupt behind the driver's back. No alarm may come.
[ "$VARIANT" != deaf ] || GUEST_FAILS=1

verify() {
  count "^plat " 1 "devices on the platform bus"
  bindings udi_goldfish_rtc 1
  bindings rtcmap 1
  want "^plat rtc@101000 google,goldfish-rtc reg0 101000\+1000 irq [0-9]+ \(level 11\)\$" "clock in the device tree"
  want "^udi: bound udi_goldfish_rtc +#0 to plat rtc@101000\$" "binding to the board's clock"
  want "^goldfish-rtc: clock with alarm\$" "message from the driver"
  if [ "$VARIANT" = deaf ]; then
    result 0
    want "^FAIL: alarm: it does not come\$" "report of the missing alarm"
  else
    result 11
  fi
}
