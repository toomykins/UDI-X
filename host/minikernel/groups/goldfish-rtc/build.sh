# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
meta rtc
mapper rtc "-I$T/meta/rtc"
drv goldfish_rtc "$D/udi_goldfish_rtc/goldfish_rtc.c $D/common/countrtc/countrtc.c" -std=c90 -pedantic -Wextra "-I$T/meta/rtc" \
  -Dudi_init_info=goldfish_rtc_init_info
module "$D/udi_goldfish_rtc/udiprops.txt:goldfish_rtc_init_info"
guest "test.c $HERE/groups/common/clock_test.c $HERE/groups/common/clock_power.c" "-I$HERE/groups/common"
